"""Where the lidar sits on the robot: measured while it works, applied when asked.

WHY (2026-11-16)
----------------
The lidar's mount -- how far it sits ahead of and beside base_link, how high,
how it is tilted -- belongs to the backpack, and the backpack moves. On
2026-11-13 a lidar left at (0, 0) while it sat 0.234 m ahead threw
localisation off by up to 0.4 m after every turn on the spot. The fix was a
one-off fit (guide 16). The operator asked for the robot to keep measuring it
during normal work, to suggest -- or, if allowed, apply -- what it finds, and
to correct it by hand from Systems › Sensors (shared/schemas/sensors.py).

WHAT EACH PART DOES
-------------------
  * nav_relay_process.py / calib_relay.py (the ROS child) find turns on the
    spot and standing-still stretches, match the scans, and send up
    `calib_turn` / `calib_tilt` lines; nav_link.py hands them here
    (`attach`).
  * mount_estimator.py turns them into the estimate: the offset from the
    turns, the tilt from the lidar's IMU, each with a standard error and a
    count, and whether it is CONFIDENT.
  * This module keeps the mode, the mount in use, the history, and the
    status the console reads (retained, sensors/lidar_mount), and writes the
    mount for the nav stack: ~/.config/roverhub/lidar_mount.json, atomically.
    nav_stack's lidar_mount_tf and cloud_to_scan re-read it within a second
    (nav_stack/live_mount.py), so a new mount needs no restart -- including
    AMCL, through the versioned scan frame live_mount.py explains.

MODES (sensors.py)
------------------
  off      nothing measured or suggested; the estimate is cleared.
  suggest  (default) measured and shown; `differs` set when a confident
           estimate is more than DIFFERS_MIN_M / DIFFERS_MIN_DEG from the
           mount in use. Nothing changes until someone applies it.
  auto     as suggest, and when it differs the bridge applies it itself --
           only while `is_idle()` says nothing is running (Edge A's rule: no
           mission run -- running *or paused* -- no nav goal, no survey,
           nobody driving) AND the robot's measured body velocity is still,
           at most once every AUTO_MIN_INTERVAL_S, and by at most
           AUTO_MAX_STEP_M / AUTO_MAX_STEP_DEG per axis per change, so a bad
           estimate creeps rather than jumps. Height and yaw are never
           changed by auto (neither is measured).

           A paused run counts (2026-11-24). On rover-jetson an operator took
           over a paused mission and released control at 13:43:01.208; for
           that moment nobody held control, auto applied a new mount at
           .341 (roll -0.95), and the scan pipeline restarting under it made
           the run's pre-walk check refuse REJECTED_NOT_LOCALISED (fit 0.63)
           when it resumed at 13:43:03.8. Control being free is not the run
           being over, so the run itself is asked (`run_active`).

A typed mount (SET_LIDAR_MOUNT) is applied at once in every mode. Every
change, typed or auto, goes into `history`, newest first, MAX_MOUNT_HISTORY
deep; the first change also records the mount it replaced, so Revert (the
console sends SET_LIDAR_MOUNT with an older entry) can always get back to
the launch defaults.

WITH NO FILE
------------
Until the first change there is no mount file, the nav stack runs exactly as
before, and `in_use` is what it runs with: NAV_LIDAR_X/_Y/_Z from nav.env
(the launch arguments nav_service.sh passes), else nav.launch.py's defaults,
and the tilt from cloud_to_scan's floor_slope_x/_y in nav2_quad.yaml
(`default_mount`).

WHAT THE CONSOLE SEES OF THE TURNS (schema 0.0.25)
--------------------------------------------------
Besides the estimate itself, the status says how many turns were kept each
way and whether the offset and the tilt are confident, and carries the
newest turn the relay reported -- kept, or refused and why (mount_estimator's
add_turn reason) -- so the console can show its steps and say why a turn did
not count. A new turn, kept or refused, publishes at once (it is part of
`_key`), not on the estimate's 10 s cadence. The last turn is not persisted:
a restart starts with none. On a device whose shared/ predates 0.0.25 there
is no LidarMountTurn and the status simply goes without it.

PERSISTENCE
-----------
$XDG_STATE_HOME/roverhub/lidar_calibration.json (BRIDGE_STATE_DIR, as
bridge_state.py): the mode, the history and the estimator's windows, written
atomically on every change and every PERSIST_EVERY_S while the estimate
moves, so a restart keeps the turns already measured.
"""
from __future__ import annotations

import asyncio
import inspect
import logging
import math
import os
import re
import time
from pathlib import Path
from typing import Callable, Optional

from shared.schemas.sensors import (
    AUTO_MAX_STEP_DEG,
    AUTO_MAX_STEP_M,
    DIFFERS_MIN_DEG,
    DIFFERS_MIN_M,
    MAX_MOUNT_HISTORY,
    LidarMount,
    LidarMountChange,
    LidarMountEstimate,
    LidarMountStatus,
    SetCalibrationModeParams,
    SetLidarMountParams,
)

try:   # schema 0.0.25; an older shared/ still calibrates, without the last turn
    from shared.schemas.sensors import LidarMountTurn
except ImportError:  # pragma: no cover - exercised only on an old device
    LidarMountTurn = None

import bridge_state
from clock import utc_now
from mount_estimator import Estimate, MountEstimator

logger = logging.getLogger("robot_bridge.lidar_calibration")

STATE_FILE_NAME = "lidar_calibration.json"
MOUNT_FILE_ENV = "ROVERHUB_LIDAR_MOUNT_FILE"   # nav_stack/live_mount.py reads the same
LOOP_S = 1.0
PUBLISH_MIN_S = 10.0          # the estimate alone republishes at most this often
PERSIST_EVERY_S = 30.0
AUTO_MIN_INTERVAL_S = 60.0
STILL_V_MPS = 0.03            # "not walking": nav_relay_process.IDLE_STILL_*
STILL_W_RADPS = 0.05
VELOCITY_MAX_AGE_S = 1.0

REPO = Path(__file__).resolve().parents[1]
LAUNCH_FILE = REPO / "nav_stack" / "launch" / "nav.launch.py"
NAV_PARAMS = REPO / "nav_stack" / "config" / "nav2_quad.yaml"
# nav.launch.py's own defaults, should the file be missing (a bridge-only
# install); tests/test_lidar_calibration.py checks they match it.
LAUNCH_DEFAULTS = {"lidar_x": 0.234, "lidar_y": 0.015, "lidar_z": 0.25}


def _iso() -> str:
    return utc_now().isoformat()


# ---- where things live ---------------------------------------------------------

def default_mount_path() -> Path:
    env = os.environ.get(MOUNT_FILE_ENV, "").strip()
    if env:
        return Path(env).expanduser()
    return Path.home() / ".config" / "roverhub" / "lidar_mount.json"


def default_nav_env_path() -> Path:
    env = os.environ.get("NAV_ENV_FILE", "").strip()
    return Path(env).expanduser() if env else Path.home() / ".config" / "roverhub" / "nav.env"


def state_path(state_dir: str = "") -> Path:
    directory = Path(state_dir).expanduser() if state_dir else bridge_state.default_state_dir()
    return directory / STATE_FILE_NAME


# ---- the mount the nav stack runs with when there is no file --------------------

def _float(text) -> Optional[float]:
    try:
        v = float(str(text).strip().strip("'\""))
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def launch_defaults(launch_text: str) -> dict:
    """lidar_x/_y/_z's default_value in nav.launch.py's text."""
    out = {}
    for key in LAUNCH_DEFAULTS:
        m = re.search(rf'DeclareLaunchArgument\(\s*"{key}"\s*,\s*default_value="([^"]+)"', launch_text)
        v = _float(m.group(1)) if m else None
        if v is not None:
            out[key] = v
    return out


def nav_env_mount(env_text: str) -> dict:
    """NAV_LIDAR_X/_Y/_Z from nav.env's text, where set; nav_service.sh
    passes them as lidar_x/_y/_z, and an empty one means the launch default."""
    out = {}
    for key in LAUNCH_DEFAULTS:
        m = re.search(rf"^\s*(?:export\s+)?NAV_{key.upper()}=(.*)$", env_text, re.M)
        if m and m.group(1).split("#")[0].strip():
            v = _float(m.group(1).split("#")[0])
            if v is not None:
                out[key] = v
    return out


def configured_slopes(yaml_text: str) -> tuple[float, float]:
    """cloud_to_scan's (floor_slope_x, floor_slope_y) in nav2_quad.yaml, 0.0
    for a key it does not set (fit_lidar_offset.configured_slopes)."""
    m = re.search(r"^cloud_to_scan:[ \t]*\n(.*?)(?=^\S|\Z)", yaml_text, re.M | re.S)
    if not m:
        return 0.0, 0.0
    out = []
    for key in ("floor_slope_x", "floor_slope_y"):
        k = re.search(rf"^[ \t]+{key}:[ \t]*([-+0-9.eE]+)", m.group(1), re.M)
        out.append(float(k.group(1)) if k else 0.0)
    return out[0], out[1]


def tilt_from_slopes(slope_x: float, slope_y: float) -> tuple[float, float]:
    """(pitch_deg, roll_deg) for floor slopes (nav_stack/live_mount.py)."""
    return (math.degrees(math.atan2(slope_x, math.hypot(slope_y, 1.0))),
            math.degrees(math.atan2(-slope_y, 1.0)))


def _read(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except OSError:
        return ""


def default_mount(nav_env: Optional[Path] = None, launch_file: Path = LAUNCH_FILE,
                  params_file: Path = NAV_PARAMS) -> LidarMount:
    """The mount nav runs with when there is no mount file (module doc)."""
    values = dict(LAUNCH_DEFAULTS)
    values.update(launch_defaults(_read(launch_file)))
    values.update(nav_env_mount(_read(nav_env if nav_env is not None else default_nav_env_path())))
    pitch, roll = tilt_from_slopes(*configured_slopes(_read(params_file)))
    return _rounded(LidarMount(x_m=values["lidar_x"], y_m=values["lidar_y"], z_m=values["lidar_z"],
                               roll_deg=roll, pitch_deg=pitch, yaw_deg=0.0))


def _rounded(m: LidarMount) -> LidarMount:
    return LidarMount(x_m=round(m.x_m, 4), y_m=round(m.y_m, 4), z_m=round(m.z_m, 4),
                      roll_deg=round(m.roll_deg, 3), pitch_deg=round(m.pitch_deg, 3),
                      yaw_deg=round(m.yaw_deg, 3))


# ---- the rules -------------------------------------------------------------------

def differs(in_use: LidarMount, e: Optional[Estimate]) -> bool:
    """A confident estimate more than DIFFERS_MIN_* from the mount in use."""
    if e is None:
        return False
    if e.offset_confident and (abs(e.x_m - in_use.x_m) > DIFFERS_MIN_M
                               or abs(e.y_m - in_use.y_m) > DIFFERS_MIN_M):
        return True
    return bool(e.tilt_confident and (abs(e.pitch_deg - in_use.pitch_deg) > DIFFERS_MIN_DEG
                                      or abs(e.roll_deg - in_use.roll_deg) > DIFFERS_MIN_DEG))


def _step(current: float, target: float, min_diff: float, max_step: float) -> float:
    diff = target - current
    if abs(diff) <= min_diff:
        return current
    return current + max(-max_step, min(max_step, diff))


def auto_step(in_use: LidarMount, e: Estimate) -> Optional[LidarMount]:
    """The mount auto applies next: each confident, clearly different axis
    moved toward the estimate by at most AUTO_MAX_STEP_M / _DEG. None when
    nothing would change. Height and yaw stay."""
    x, y, pitch, roll = in_use.x_m, in_use.y_m, in_use.pitch_deg, in_use.roll_deg
    if e.offset_confident:
        x = _step(x, e.x_m, DIFFERS_MIN_M, AUTO_MAX_STEP_M)
        y = _step(y, e.y_m, DIFFERS_MIN_M, AUTO_MAX_STEP_M)
    if e.tilt_confident:
        pitch = _step(pitch, e.pitch_deg, DIFFERS_MIN_DEG, AUTO_MAX_STEP_DEG)
        roll = _step(roll, e.roll_deg, DIFFERS_MIN_DEG, AUTO_MAX_STEP_DEG)
    clamp = lambda v, lo, hi: max(lo, min(hi, v))  # noqa: E731
    new = _rounded(LidarMount(x_m=clamp(x, -1.0, 1.0), y_m=clamp(y, -1.0, 1.0), z_m=in_use.z_m,
                              roll_deg=clamp(roll, -45.0, 45.0),
                              pitch_deg=clamp(pitch, -45.0, 45.0), yaw_deg=in_use.yaw_deg))
    return None if new == _rounded(in_use) else new


def turn_record(at: str, body, why: Optional[str]) -> dict:
    """The last turn as the status carries it: when, kept or not and why not,
    and the odometry's turn in degrees (body["a"][2], radians) when the line
    has a finite one."""
    turned = None
    try:
        v = float(body["a"][2])
        if math.isfinite(v):
            turned = round(math.degrees(v), 1)
    except (KeyError, IndexError, TypeError, ValueError):
        pass
    return {"at": at, "kept": why is None, "reason": why, "turned_deg": turned}


def estimate_model(e: Estimate, last_turn: Optional[dict] = None) -> Optional[LidarMountEstimate]:
    """The estimate as published, or None when there is nothing to say: no
    offset, no tilt and no turn seen yet. A refused turn alone is enough, so
    the console can say why before any turn is kept."""
    turn = None
    if last_turn is not None and LidarMountTurn is not None:
        try:
            turn = LidarMountTurn.model_validate(last_turn)
        except ValueError as exc:   # a reason this schema does not know
            logger.warning("lidar calibration: last turn not published (%s)", exc)
    if e.x_m is None and e.pitch_deg is None and turn is None:
        return None

    def r(v, n):
        return None if v is None else round(v, n)

    return LidarMountEstimate(
        x_m=r(e.x_m, 4), y_m=r(e.y_m, 4), sd_x_m=r(e.sd_x_m, 4), sd_y_m=r(e.sd_y_m, 4),
        roll_deg=r(e.roll_deg, 3), pitch_deg=r(e.pitch_deg, 3), sd_tilt_deg=r(e.sd_tilt_deg, 3),
        turns=e.turns, still_samples=e.still_samples, since=e.since, updated_at=e.updated_at,
        turns_left=e.left, turns_right=e.right, offset_confident=e.offset_confident,
        tilt_confident=e.tilt_confident, last_turn=turn)


# ---- the calibration ---------------------------------------------------------------

class LidarCalibration:
    """See the module doc. One per bridge, on the bridge's event loop."""

    def __init__(self, publish_status: Callable[[LidarMountStatus], object], *,
                 robot_id: str, site_id: str, state_dir: str = "",
                 mount_path: Optional[Path] = None, default: Optional[LidarMount] = None,
                 is_idle: Optional[Callable[[], bool]] = None,
                 body_velocity: Optional[Callable[[], object]] = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._publish_cb = publish_status
        self.robot_id, self.site_id = robot_id, site_id
        self.state_file = state_path(state_dir)
        self.mount_file = Path(mount_path) if mount_path is not None else default_mount_path()
        self.default = default if default is not None else default_mount()
        self._is_idle = is_idle
        self._body_velocity = body_velocity
        self._clock = clock
        self.mode = "suggest"
        self.history: list[LidarMountChange] = []
        self.estimator = MountEstimator()
        self._load_state()
        self.in_use = self._read_mount_file() or self.default
        self._dirty = False             # the estimator moved since the last persist
        self._estimate_moved = False    # ... since the last publish
        self._last_publish: Optional[float] = None
        self._last_persist = clock()
        self._last_auto: Optional[float] = None
        self._published_key = None
        self.last_turn: Optional[dict] = None   # turn_record's; not persisted
        self._turns_seen = 0                    # every calib_turn, kept or not

    # ---- loading and saving ----------------------------------------------------
    def _load_state(self) -> None:
        try:
            data = bridge_state.read_state_file(self.state_file)
        except bridge_state.StateFileError as exc:
            logger.warning("lidar calibration state not used: %s", exc)
            return
        if not data:
            return
        if data.get("mode") in ("off", "suggest", "auto"):
            self.mode = data["mode"]
        for item in data.get("history") or []:
            try:
                self.history.append(LidarMountChange.model_validate(item))
            except ValueError:
                continue
        self.history = self.history[:MAX_MOUNT_HISTORY]
        self.estimator.load(data.get("estimator"))

    def _state_dict(self) -> dict:
        return {"version": 1, "mode": self.mode,
                "history": [h.model_dump(mode="json") for h in self.history],
                "estimator": self.estimator.to_dict()}

    def _read_mount_file(self) -> Optional[LidarMount]:
        try:
            data = bridge_state.read_state_file(self.mount_file)
        except bridge_state.StateFileError as exc:
            logger.warning("lidar mount file not used: %s", exc)
            return None
        if data is None:
            return None
        try:
            return LidarMount.model_validate(data)
        except ValueError as exc:
            logger.warning("lidar mount file %s not used: %s", self.mount_file, exc)
            return None

    async def _persist(self) -> None:
        data = self._state_dict()
        try:
            await asyncio.to_thread(bridge_state.write_state_file, self.state_file, data)
            self._dirty = False
            self._last_persist = self._clock()
        except OSError as exc:
            logger.error("cannot save the lidar calibration to %s: %s", self.state_file, exc)

    # ---- the relay's lines -------------------------------------------------------
    def attach(self, nav_link) -> None:
        """Hear the relay's calib_* lines, and read its measured body velocity
        for the not-walking rule."""
        nav_link.on_calibration = self.on_relay_line
        if self._body_velocity is None:
            self._body_velocity = nav_link.body_velocity

    def on_relay_line(self, key: str, body) -> None:
        if self.mode == "off" or not isinstance(body, dict):
            return
        at = _iso()
        if key == "calib_turn":
            why = self.estimator.add_turn(body, at, math.radians(self.in_use.yaw_deg))
            if why is None:
                logger.info("lidar calibration: turn of %.0f deg kept (%d so far)",
                            math.degrees(float(body["a"][2])), len(self.estimator.turns))
            else:
                logger.info("lidar calibration: turn not used (%s)", why)
            self.last_turn = turn_record(at, body, why)
            self._turns_seen += 1
        elif key == "calib_tilt":
            why = self.estimator.add_tilt(body, at)
            if why is not None:
                logger.debug("lidar calibration: still block not used (%s)", why)
        else:
            return
        self._dirty = self._estimate_moved = True

    # ---- the status ------------------------------------------------------------------
    def _estimate(self) -> Optional[Estimate]:
        if self.mode == "off":
            return None
        return self.estimator.estimate(math.radians(self.in_use.yaw_deg))

    def status(self) -> LidarMountStatus:
        e = self._estimate()
        return LidarMountStatus(
            robot_id=self.robot_id, site_id=self.site_id, mode=self.mode, in_use=self.in_use,
            measured=estimate_model(e, self.last_turn) if e is not None else None,
            differs=differs(self.in_use, e),
            history=list(self.history[:MAX_MOUNT_HISTORY]), updated_at=_iso())

    def _key(self, status: LidarMountStatus):
        """What makes a publish immediate: anything but the estimate itself --
        and a new turn, kept or refused (counted, so the same reason twice is
        still new), so the console hears about it within a tick."""
        return (status.mode, status.in_use, status.differs, len(status.history),
                status.history[0].at if status.history else None, self._turns_seen)

    async def _publish(self, status: Optional[LidarMountStatus] = None) -> LidarMountStatus:
        status = status or self.status()
        self._published_key = self._key(status)
        self._last_publish = self._clock()
        self._estimate_moved = False
        try:
            result = self._publish_cb(status)
            if inspect.isawaitable(result):
                await result
        except Exception:
            logger.exception("publishing the lidar mount status failed")
        return status

    # ---- changes -----------------------------------------------------------------------
    async def _apply(self, mount: LidarMount, source: str, by: Optional[str]) -> None:
        now = _iso()
        mount = _rounded(mount)
        if not self.history:
            # so Revert can get back to what ran before the first change
            first = "default" if self._read_mount_file() is None else "manual"
            self.history.insert(0, LidarMountChange(at=now, mount=self.in_use, source=first))
        record = {**mount.model_dump(mode="json"), "source": source, "by": by, "at": now}
        await asyncio.to_thread(bridge_state.write_state_file, self.mount_file, record)
        self.in_use = mount
        self.history.insert(0, LidarMountChange(at=now, mount=mount, source=source, by=by))
        del self.history[MAX_MOUNT_HISTORY:]
        logger.info("lidar mount now x %.3f y %.3f z %.3f pitch %.2f roll %.2f yaw %.2f (%s%s)",
                    mount.x_m, mount.y_m, mount.z_m, mount.pitch_deg, mount.roll_deg,
                    mount.yaw_deg, source, f" by {by}" if by else "")
        await self._persist()

    async def set_mount(self, params: SetLidarMountParams, by: Optional[str]) -> LidarMountStatus:
        """SET_LIDAR_MOUNT: use these values now, in any mode. Raises OSError
        when the mount file cannot be written (nothing changed then)."""
        await self._apply(params.mount, params.source, by)
        return await self._publish()

    async def set_mode(self, params: SetCalibrationModeParams, by: Optional[str]) -> LidarMountStatus:
        """SET_CALIBRATION_MODE. "off" clears the estimate."""
        if params.mode != self.mode:
            logger.info("lidar calibration mode %s -> %s%s", self.mode, params.mode,
                        f" by {by}" if by else "")
            self.mode = params.mode
            if self.mode == "off":
                self.estimator.clear()
                self.last_turn = None
            await self._persist()
        return await self._publish()

    # ---- auto -------------------------------------------------------------------------
    def _still(self) -> bool:
        """Not walking: no recent measured motion. No measurement at all
        (nav down) is still: nothing then reads the mount anyway."""
        source = self._body_velocity
        if source is None:
            return True
        try:
            v = source()
        except Exception:
            return False
        if v is None or getattr(v, "age_s", math.inf) > VELOCITY_MAX_AGE_S:
            return True
        return math.hypot(v.vx, v.vy) < STILL_V_MPS and abs(v.wz) < STILL_W_RADPS

    def auto_blocked(self) -> Optional[str]:
        """Why auto would not apply now, or None."""
        if self.mode != "auto":
            return "not_auto"
        if self._is_idle is None:
            return "no_idle_rule"
        try:
            idle = bool(self._is_idle())
        except Exception:
            idle = False
        if not idle:
            return "busy"
        if not self._still():
            return "walking"
        if self._last_auto is not None and self._clock() - self._last_auto < AUTO_MIN_INTERVAL_S:
            return "too_soon"
        return None

    async def _maybe_auto(self) -> bool:
        e = self._estimate()
        if e is None or not differs(self.in_use, e) or self.auto_blocked() is not None:
            return False
        new = auto_step(self.in_use, e)
        if new is None:
            return False
        self._last_auto = self._clock()
        try:
            await self._apply(new, "auto", None)
        except OSError as exc:
            logger.error("auto could not write the lidar mount: %s", exc)
            return False
        return True

    # ---- the loop ---------------------------------------------------------------------
    async def tick(self) -> None:
        """One pass of `run`: auto, then publish what changed, then persist."""
        await self._maybe_auto()
        status = self.status()
        now = self._clock()
        if self._published_key is None or self._key(status) != self._published_key:
            await self._publish(status)
        elif self._estimate_moved and now - self._last_publish >= PUBLISH_MIN_S:
            await self._publish(status)
        if self._dirty and now - self._last_persist >= PERSIST_EVERY_S:
            await self._persist()

    async def run(self, stop_event: asyncio.Event) -> None:
        if self._published_key is None:   # main.py may have published it already
            await self._publish()
        try:
            while not stop_event.is_set():
                try:
                    await asyncio.wait_for(stop_event.wait(), timeout=LOOP_S)
                except asyncio.TimeoutError:
                    pass
                if stop_event.is_set():
                    break
                try:
                    await self.tick()
                except Exception:
                    logger.exception("lidar calibration tick failed")
        finally:
            if self._dirty:
                await self._persist()


def build_lidar_calibration(config, publish_status, *, nav_link=None, safety=None,
                            robot_id: Optional[str] = None, site_id: Optional[str] = None,
                            survey_active: Optional[Callable[[], bool]] = None,
                            run_active: Optional[Callable[[], bool]] = None,
                            **_unused) -> LidarCalibration:
    """main.py's builder (build_lidar_calibration there looks for this one).

    Idle, for auto, is: nobody holds control -- an operator driving, a
    mission (`mission:<run>`) and a nav goal all hold it -- no E-Stop latched,
    no survey holding the lidar, and no mission run on the bridge, running or
    paused (`run_active`; MODES has the 2026-11-24 release that showed a
    paused run holding no control). Without a SafetyManager auto never
    applies. The relay's lines and its measured body velocity come through
    `nav_link` when there is one."""
    survey = survey_active or (lambda: False)
    run = run_active or (lambda: False)
    is_idle = None
    if safety is not None:
        def is_idle() -> bool:
            # A raise here is "busy" (auto_blocked), never idle.
            return (safety.control_owner is None and not safety.estop_active
                    and not bool(survey()) and not bool(run()))
    cal = LidarCalibration(
        publish_status, robot_id=robot_id or config.robot_id, site_id=site_id or config.site_id,
        state_dir=getattr(config, "bridge_state_dir", "") or "", is_idle=is_idle)
    if nav_link is not None:
        cal.attach(nav_link)
    return cal
