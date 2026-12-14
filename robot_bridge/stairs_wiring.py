"""main.py's wiring of the stairs controller (stairs_controller.py), kept out of
main so the seams stay testable and main's diff stays small.

STAIRS_ENABLED off (the default): nothing is built, the executor keeps
NoStairsTraversal, every Stairs step is refused as before, and no hook in
command_sender has anything to ask.
"""
from __future__ import annotations

import inspect
import logging
import math
from typing import Any, Callable, Optional

from stairs_controller import STAIRS_GAIT, Odometry, StairsConfig, StairsController
from stairs_drive import ChannelStairsDrive
from voice_lines import VoiceLines

logger = logging.getLogger("robot_bridge.stairs_wiring")

# The DDS IMU's pitch is preferred while it is this fresh (gRPC ori_body is
# 10 Hz, ~5 samples in the 0.5 s level window).
IMU_FRESH_S = 0.3


IMU_RATE_LOG_S = 60.0


class LatestImu:
    """The newest DDS IMU attitude. main's on_lower_state feeds it from the RAW
    DDS callback, before LowLevelReader decimates /lower_state to
    LOWER_STATE_PUBLISH_HZ (5 Hz) for publishing -- so the stairs level check
    sees every sample (checked 2026-12-12). With no DDS the pitch falls back
    to gRPC ori_body at the telemetry poll (10 Hz). The effective rate is
    logged every IMU_RATE_LOG_S (`rate_hz`)."""

    def __init__(self, clock: Callable[[], float]) -> None:
        self._clock = clock
        self.rpy: Optional[tuple] = None
        self.at: Optional[float] = None
        self.rate_hz: Optional[float] = None
        self._window_start: Optional[float] = None
        self._window_n = 0

    def update(self, imu: Any) -> None:
        try:
            self.rpy = tuple(float(v) for v in imu.rpy)
            self.at = self._clock()
        except Exception:  # noqa: BLE001 -- a malformed sample is no sample
            return
        if self._window_start is None:
            self._window_start, self._window_n = self.at, 0
        self._window_n += 1
        span = self.at - self._window_start
        if span >= IMU_RATE_LOG_S:
            self.rate_hz = self._window_n / span
            logger.info("stairs level check: IMU attitude at %.1f Hz (raw DDS callback)", self.rate_hz)
            self._window_start, self._window_n = self.at, 0

    def pitch(self) -> Optional[float]:
        if self.rpy is None or self.at is None or self._clock() - self.at > IMU_FRESH_S:
            return None
        return self.rpy[1]


def make_odometry(snapshot: Callable[[], Any], refreshed_at: Callable[[], Optional[float]],
                  clock: Callable[[], float], imu: Optional[LatestImu] = None) -> Callable[[], Optional[Odometry]]:
    """Odometry from the telemetry poll (pos_body, ori_body), its age from
    the poll's last success; pitch from the DDS IMU when it is fresh."""
    def read() -> Optional[Odometry]:
        snap = snapshot()
        at = refreshed_at()
        if snap is None or at is None:
            return None
        try:
            x, y, z = (float(v) for v in snap.pos_body[:3])
            _roll, pitch, yaw = (float(v) for v in snap.ori_body[:3])
        except Exception:  # noqa: BLE001
            return None
        imu_pitch = imu.pitch() if imu is not None else None
        if imu_pitch is not None and math.isfinite(imu_pitch):
            pitch = imu_pitch
        return Odometry(x=x, y=y, z=z, pitch=pitch, yaw=yaw, age_s=clock() - at)
    return read


class LazySwitchFloor:
    """SET_FLOOR's internal path (multi-floor map work), looked up when used:
    `owner.floor_switcher.switch_floor(floor_index, pose=None, *, internal=True)`
    (floor_switch.FloorSwitcher, which main builds after the sender) or an
    owner's own `switch_floor`. `available()`: one exists now."""

    def __init__(self, *owners: Any) -> None:
        self._owners = owners

    def _find(self) -> Optional[Callable]:
        for owner in self._owners:
            if owner is None:
                continue
            switcher = getattr(owner, "floor_switcher", None)
            fn = getattr(switcher, "switch_floor", None) if switcher is not None else None
            if not callable(fn):
                fn = getattr(owner, "switch_floor", None)
            if callable(fn):
                return fn
        return None

    def available(self) -> bool:
        return self._find() is not None

    def __call__(self, floor_index: int, pose=None, *, internal: bool = True, source_pose=None):
        fn = self._find()
        if fn is None:
            raise RuntimeError("this bridge cannot switch floor (no floor switcher)")
        if source_pose is not None and _takes(fn, "source_pose"):
            return fn(floor_index, pose, internal=internal, source_pose=source_pose)
        return fn(floor_index, pose, internal=internal)


def _takes(fn: Callable, name: str) -> bool:
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


def local_scan_source(nav_link: Any) -> Optional[Callable[[], Any]]:
    """The hybrid walk's `local_scan` (stairs_hybrid LIVE SCAN): the nav
    relay's newest local scan with its age (NavLink.local_scan), or None with
    no nav link -- a landing lost on the map then lines up without it."""
    fn = getattr(nav_link, "local_scan", None) if nav_link is not None else None
    return fn if callable(fn) else None


def resolve_switch_floor(*owners: Any) -> Optional[Callable]:
    """The stairs controller's switch_floor: a LazySwitchFloor over `owners`."""
    return LazySwitchFloor(*owners)


def build_stairs_controller(
    config, adapter, *, sender, safety, state_persister, publish_state: Callable[[], None],
    odometry: Callable[[], Optional[Odometry]], position, posture: Callable[[], str],
    clip_fetcher: Optional[Callable[[str], bytes]], switch_floor: Optional[Callable],
    nav=None, obstacle_ahead: Optional[Callable[[], Optional[bool]]] = None,
    active_floor: Optional[Callable[[], Optional[int]]] = None,
    avoidance_walking: Optional[Callable[[bool], None]] = None,
    drive=None, sdk_state: Optional[Callable[[], Optional[str]]] = None,
    robot_type: Optional[Callable[[], Optional[str]]] = None,
    aligner=None,
    local_scan: Optional[Callable[[], Any]] = None,
) -> Optional[StairsController]:
    """The controller, or None with STAIRS_ENABLED off.

    `drive`: the bridge's DriveChannel (main's, the one DRIVE and the nav
    supervisor drive through). The climb then goes out on the same channel --
    /joy under DRIVE_CHANNEL=joy -- instead of a gRPC stream of its own, which
    never moved the legs on rover-jetson (2026-12-11). `sdk_state` /
    `robot_type`: the bridge's latest readings, which /joy needs to start.
    `local_scan`: the nav relay's newest local scan (local_scan_source), read
    on a flight only with STAIRS_FLIGHT_CENTRING on."""
    if not getattr(config, "stairs_enabled", False):
        return None
    # Its own voice: the door lines' instance is stopped by every E-Stop and
    # cleared at every run end, exactly when the call for help must go on.
    voice = VoiceLines(adapter, clip_fetcher, estop_active=lambda: safety.estop_active,
                       volume=lambda: getattr(adapter, "speak_volume", 1.0))

    def suspend_nav():
        # Risers read as walls: no nav goal may run, and the supervisor only
        # judges an armed goal (scan stale, collision monitor, localisation
        # lost), so halting any goal suspends them. Restored by doing nothing:
        # the next leg arms its own goal.
        if nav is not None:
            try:
                nav.halt("canceled", "stairs")
            except Exception:  # noqa: BLE001
                logger.exception("stairs: halting the nav goal failed")
        # Dobot's own avoidance must stay OFF on the flight: with it on the
        # robot refuses to step towards the first riser (something close in
        # front). Halting the goal above ended the Nav2 walk, and the hold
        # (nav_avoidance.AvoidanceHold) turned it back on: on 2026-12-11 20:5x
        # (rover-jetson, PICT 2F) the climb stood at the foot of the flight
        # for 8 s and safe-stopped "no progress". So the climb is a walk too,
        # from here until it ends, however it ends.
        if avoidance_walking is None:
            return lambda: None
        try:
            avoidance_walking(True)
        except Exception:  # noqa: BLE001
            logger.exception("stairs: turning Dobot's obstacle avoidance off failed")

        def restore():
            try:
                avoidance_walking(False)
            except Exception:  # noqa: BLE001
                logger.exception("stairs: putting Dobot's obstacle avoidance back failed")
        return restore

    controller = StairsController(
        adapter,
        StairsConfig(enabled=True, speed_ratio=config.stairs_speed_ratio, vx=config.stairs_vx,
                     climb_speed_mps=config.stairs_climb_speed_mps, yaw_sign=config.stairs_yaw_sign,
                     level_pitch_deg=getattr(config, "stairs_level_pitch_deg", 4.0),
                     level_hold_s=getattr(config, "stairs_level_hold_s", 0.5),
                     clear_top_m=getattr(config, "stairs_clear_top_m", 0.4),
                     level_at_m=getattr(config, "stairs_level_at_m", 0.6),
                     descend_vx=getattr(config, "stairs_descend_vx", 0.2),
                     flight_burst_wz=getattr(config, "stairs_flight_burst_wz", 1.0),
                     flight_centring=bool(getattr(config, "stairs_flight_centring", False))),
        odometry=odometry, position=lambda: position.get_position() if position is not None else None,
        posture=posture, estop_active=lambda: safety.estop_active, switch_floor=switch_floor,
        publish=publish_state, persist=state_persister.set_stairs_state, voice=voice,
        obstacle_ahead=obstacle_ahead, suspend_nav=suspend_nav, active_floor=active_floor,
        driver=(ChannelStairsDrive(drive, sdk_state=sdk_state or (lambda: None),
                                   robot_type=robot_type or (lambda: "quad"))
                if drive is not None else None),
        aligner=aligner,
        local_scan=local_scan,
    )
    adapter.state_guard = controller.state_refusal
    if controller.config.flight_centring:
        logger.warning("STAIRS_FLIGHT_CENTRING: flights steered on the lidar's sides where seen (%s)",
                       "local scan wired" if local_scan is not None else "NO local scan wired: odometry only")
    logger.warning("STAIRS_ENABLED: the stairs controller is on (gait %s -- always, drive %s, speed ratio %s, vx %s, yaw sign %+g, "
                   "level %s deg of the entry baseline for %s s, walk-on %s m)",
                   STAIRS_GAIT,
                   f"channel {getattr(drive, 'mode', '?')}" if drive is not None else "own gRPC stream",
                   config.stairs_speed_ratio, config.stairs_vx, config.stairs_yaw_sign,
                   controller.config.level_pitch_deg, controller.config.level_hold_s,
                   controller.config.clear_top_m)
    refusal = controller.drive_refusal()
    if refusal is not None:
        # Every Stairs step is refused at the entry, before anything moves.
        logger.error("STAIRS_ENABLED, but every staircase will be refused: %s", refusal)
    return controller


__all__ = ["LatestImu", "build_stairs_controller", "local_scan_source", "make_odometry", "resolve_switch_floor"]
