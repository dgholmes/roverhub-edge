"""Manual control over /joy: DRIVE velocities as stick frames at 22 Hz.

WHY
---
`velocity_driver.py` drives through gRPC velocity sequences, and every RPC
boundary costs the robot a settle. The handheld remote has no such boundaries:
it streams sensor_msgs/Joy on /joy at ~22 Hz and the robot's own locomotion
reads it. So this sibling turns the same DRIVE intent into stick frames and
hands them to the joy publisher child (`joy_link.py`) at the remote's rate.

Velocities map straight to sticks through the measured curves in
`joy_mapping.py`, with no speed_ratio scaling here. The ratio is the robot's own
speed % -- command_sender sets it with `set_speed_ratio` before every DRIVE --
and the robot scales the stick by it itself, exactly as it does for the
handheld remote. So the console's speed tier sets that %, a held key sends a
full-stick velocity, and pushing harder can never exceed the set speed.

SAFETY
------
  * Every frame comes from `joy_frame` -- only axes 0, 1 and 3 ever move, so no
    stray button or trigger can fire one of the remote's combos (LB+B is E-Stop).
  * A stop -- operator release, keepalive loss, E-Stop, RELEASE_CONTROL -- sends
    rest frames for `REST_S`, then goes silent. The robot stops on a centred
    stick; silence afterwards leaves /joy free for the remote.
  * A live remote silences the driver at once, with NO rest frames: two
    publishers on one topic fight, and the human holding the remote wins.
  * A lost link (publish refused, or stalled past two periods) silences it too.
    There is nobody reading, so the router must fall back rather than drive on.
  * /joy drives walk and run mode (flying_trot), the two gaits the handheld
    remote and Dobot's app drive with the sticks. The drive's gait must be the
    robot's own state; on the first stick from `balance_stand` the robot is
    switched into that gait first, and a failed switch fails the drive before
    any frame is sent. Nav2 (closed loop) drives every gait of the robot
    type's `nav_gaits` (mission gait control, 0.0.50, below).

CLOSED LOOP WHILE NAV2 DRIVES (2026-11-11)
------------------------------------------
A setpoint NavSupervisor forwards (`closed_loop=True`) gets its forward and
turn sticks from `joy_trim.ClosedLoop`: the curve's stick plus a trim learnt
from the robot's foot odometry, so a walk tracks the speeds Nav2 asks for the
way a person with the remote does by watching. Manual DRIVE stays open loop,
exactly as before -- the operator closes that loop with their eyes -- and so
does everything under JOY_CLOSED_LOOP=off or with no measurement wired.

The trim never touches a stop. STOPPED is checked before any trim is worked
out and rests at once, exactly as open loop; every rest, stop and silence
drops the trims; an axis asked for 0 gets stick 0. The measurement is a plain
attribute read (NavLink.body_velocity), never an await.

Nav2's sideways (2026-11-24) is not trimmed: its stick comes straight from the
per-side curves measured that day at Nav2's 80 % (joy_mapping.nav_strafe_stick,
with a dead band so MPPI's vy noise is no sidestep), closed loop or not.
STRAFE_CURVE stays manual DRIVE's: its low end is the console sweep's lookup
keys, not speeds -- through it Nav2's 0.1 m/s would have been stick 0.7, which
the robot walks at 0.25-0.32 m/s.

NAV IN TROT, RL AND WHEEL_LOCO (mission gait control, 0.0.50, 2026-12-14)
-------------------------------------------------------------------------
A Nav2 goal walks in its own gait (NavGotoParams.gait), any of the robot
type's `nav_gaits`: quad walk, flying_trot, rl; wheel wheel_loco (Nav2 drives a
wheel robot over /joy too; manual DRIVE on wheel stays gRPC). The stick curves
are walk's and the other gaits' are unmeasured, so outside walk: forward and
turn stay closed loop against the measured speed, NO sideways stick is sent
(walk straight, turn in place) -- closed loop or JOY_CLOSED_LOOP=off alike --
and commanded vs measured vx/wz is logged at most once a second, so the first
hardware walk shows how well it steers. The supervisor caps the linear speed
per gait (NAV_TROT/RL/WHEEL_MAX_SPEED_MPS). A closed-loop drive starts with
the robot in the goal's gait, or switches into it standing on the first stick
(from balance_stand or another quad nav gait), as manual drives do.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from typing import Callable, FrozenSet, Optional

from dobot_adapter import SdkExecutionError
from joy_mapping import (
    FORWARD_CURVE,
    JOY_HZ,
    REST_FRAME,
    STRAFE_CURVE,
    TURN_CURVE,
    joy_frame,
    nav_strafe_stick,
    stick_for,
)
from joy_trim import ClosedLoop, fresh
from shared.schemas.robot_capabilities import capabilities_for
from velocity_driver import STOPPED, Velocity

logger = logging.getLogger("robot_bridge.joy_driver")

Clock = Callable[[], float]
Frame = tuple

REST_S = 0.5
# The gaits /joy drives: walk, and run mode (flying_trot) -- the remote and
# Dobot's app drive trot with the sticks too (LT+RT "run"). wheel_loco drives
# over gRPC (drive_channel.py).
#
# Trot on /joy (2026-12-08): over gRPC every key change cancelled the trot
# sequence and the robot dropped to balance_stand in between, so each turn
# hitched (rover-jetson 2026-11-24). On /joy a key change is a new stick value.
# The stick curves in joy_mapping are walk's; manual DRIVE sends full-stick
# velocities and the robot scales the stick by its own speed %, exactly as for
# the remote, so trot runs at the trot speed that % gives. Trot's own
# stick-to-speed curve is unmeasured (scripts/probe_joy_gait.py): Nav2 drives
# it with no sideways stick (NAV IN TROT, RL AND WHEEL_LOCO above).
JOY_GAITS = ("walk", "flying_trot", "rl")
# RL (2026-12-13): the robot's own RL walking mode, set by SET_STATE rl. The
# sticks mean the same in it (the remote drives it), so a manual DRIVE -- whose
# gait resolves to walk, rl being no velocity gait of the SDK's -- is driven on
# /joy as it stands, never switched.
JOY_STICK_STATES = ("rl",)
# The gait Nav2's closed loop and its per-side strafe curves are measured in.
JOY_CLOSED_LOOP_GAIT = "walk"
# Every gait Nav2's closed loop drives on /joy (0.0.50): the union of the robot
# types' nav_gaits. Which of them a robot may use is its type's (unusable_reason).
JOY_NAV_GAITS = ("walk", "flying_trot", "rl", "wheel_loco")
# The quad states a closed-loop drive switches out of, standing, on its first
# stick: the stand, and the other nav gaits. A wheel robot never switches here
# (its stand state IS wheel_loco); command_sender switches drift first.
JOY_NAV_SWITCH_FROM = ("balance_stand", "walk", "flying_trot", "rl")
# How often a non-walk Nav2 drive logs commanded vs measured speed.
NAV_SPEED_LOG_S = 1.0
# A /joy drive starts from the robot already in the drive's gait, or from
# balance_stand, which set_velocity switches into that gait first.
JOY_START_STATE = "balance_stand"
WALK_SWITCH_TIMEOUT_S = 5.0

PUBLISH_TIMEOUT_S = 2 / JOY_HZ
REST_FRAMES = round(REST_S * JOY_HZ)
# EASE ON STAIRS (2026-12-13, PICT): the console's DRIVE refresh lapsed 4 s
# while the operator drove down a flight; the watchdog centred the stick at
# once -- feet on two steps, a dead stop -- and the robot fell. With the body
# pitched like a flight (|pitch| >= STAIRS_PITCH_DEG, the raw DDS IMU via
# `JoyDriver.pitch`), a lapse eases the sticks to rest over EASE_S instead. On
# level ground, or with no IMU, it still rests at once.
STAIRS_PITCH_DEG = 10.0
EASE_S = 1.0

# JOY_CLOSED_LOOP: "nav" trims Nav2's sticks against the measured speed (see
# CLOSED LOOP above); "off" drives Nav2 open loop through the curves, as
# manual DRIVE always is.
CLOSED_LOOP_MODES = ("nav", "off")


class JoyDriver:
    """Holds the current /joy frame for one robot and publishes it each period.

    Three states: idle (silent), driving (publishing the target frame) and
    resting (publishing REST_FRAME for `REST_FRAMES` periods). `active` covers
    the latter two.
    """

    def __init__(
        self, link, adapter, watchdog_timeout_s: float, clock: Clock = time.monotonic, *,
        measured_velocity: Optional[Callable[[], object]] = None, closed_loop: str = "nav",
    ):
        if closed_loop not in CLOSED_LOOP_MODES:
            raise ValueError(f"JOY_CLOSED_LOOP must be one of {CLOSED_LOOP_MODES}, got {closed_loop!r}")
        self._link = link
        self._adapter = adapter
        self.watchdog_timeout_s = watchdog_timeout_s
        self._clock = clock
        # The robot's measured body velocity (NavLink.body_velocity: vx, vy, wz
        # and its age), and the trims it feeds (vy only reported, not trimmed). None when JOY_CLOSED_LOOP=off or
        # nothing measures: closed-loop setpoints then go through the curves.
        self._measured = measured_velocity
        self._loop: Optional[ClosedLoop] = (
            ClosedLoop() if closed_loop == "nav" and measured_velocity is not None else None)
        # When the last closed-loop frame was worked out (self._clock), for the
        # integrator's dt; None after any rest, stop or silence.
        self._loop_at: Optional[float] = None
        # When a non-walk Nav2 drive last logged commanded vs measured.
        self._speed_log_at: Optional[float] = None

        # Body pitch (radians) or None: main wires LatestImu.pitch (EASE ON STAIRS).
        self.pitch: Optional[Callable[[], Optional[float]]] = None
        self._ease_from: Optional[Frame] = None
        self._ease_at = 0.0
        self._frame: Optional[Frame] = None
        self._driving = False
        self._rest_left = 0
        self._switching = False
        self._last_refresh_at = 0.0
        # True when the handheld remote took over a drive the operator was
        # still holding. DriveChannel reads it to latch that drive off until
        # the key is released (final review I3). Cleared by the next drive.
        self._silenced_by_remote = False
        # Bumped on every transition (drive start, rest, stop, silence). A
        # set_velocity parked on the walk switch checks it so it cannot resume a
        # drive stopped underneath it; tick checks it so an in-flight publish
        # is judged only against the state that sent it.
        self._epoch = 0
        self._lock = asyncio.Lock()

    # -- internals -------------------------------------------------------

    @staticmethod
    def _frame_for(velocity: Velocity, nav: bool = False, gait: str = JOY_CLOSED_LOOP_GAIT) -> Frame:
        """The open-loop frame. `nav`: a Nav2 setpoint with no closed loop
        (JOY_CLOSED_LOOP=off, nothing measured), whose sideways still goes
        through the measured per-side curves, never STRAFE_CURVE -- and in
        any gait but walk is not sent at all."""
        # No speed_ratio here: the robot applies its own speed % to the stick.
        vx, vy, vyaw = velocity
        if nav:
            strafe = nav_strafe_stick(vy) if gait == JOY_CLOSED_LOOP_GAIT else 0.0
        else:
            strafe = stick_for(vy, STRAFE_CURVE)
        axes, buttons = joy_frame(stick_for(vyaw, TURN_CURVE), stick_for(vx, FORWARD_CURVE), strafe)
        return axes, buttons

    def _closed_loop_frame(self, velocity: Velocity, gait: str = JOY_CLOSED_LOOP_GAIT) -> Frame:
        """The frame for a setpoint Nav2 sent: forward and turn trimmed against
        the measurement, strafe open loop through the measured per-side curves
        (nav_strafe_stick; vy is 0 under MPPI's DiffDrive, non-zero under Omni).
        ClosedLoop is told vy too, to reckon the strafe the same way: a sidestep
        is walking for the turn stick, and its response is in the summary.
        Outside walk no sideways stick is sent, and commanded vs measured is
        logged (NAV IN TROT, RL AND WHEEL_LOCO)."""
        vx, vy, vyaw = velocity
        walk = gait == JOY_CLOSED_LOOP_GAIT
        if not walk:
            vy = 0.0
        now = self._clock()
        dt = 0.0 if self._loop_at is None else now - self._loop_at
        self._loop_at = now
        try:
            measured = fresh(self._measured())
        except Exception:  # a broken measurement is a missing one: open loop
            logger.debug("measured velocity unreadable", exc_info=True)
            measured = None
        forward, turn = self._loop.sticks(vx, vyaw, measured, dt, vy=vy)
        if not walk:
            self._log_speeds(gait, vx, vyaw, measured, now)
        return joy_frame(turn, forward, nav_strafe_stick(vy) if walk else 0.0)

    def _log_speeds(self, gait: str, vx: float, vyaw: float, measured, now: float) -> None:
        """Commanded vs measured vx/wz during a non-walk Nav2 drive, at most
        once every NAV_SPEED_LOG_S. Never raises."""
        if self._speed_log_at is not None and now - self._speed_log_at < NAV_SPEED_LOG_S:
            return
        self._speed_log_at = now
        try:
            if measured is None:
                logger.info("nav %s: commanded vx=%.2f wz=%.2f, measured none", gait, vx, vyaw)
            else:
                logger.info("nav %s: commanded vx=%.2f wz=%.2f, measured vx=%.2f wz=%.2f",
                            gait, vx, vyaw, float(measured.vx), float(measured.wz))
        except Exception:  # noqa: BLE001 -- a log line never affects the drive
            logger.debug("nav speed log failed", exc_info=True)

    def _reset_trim(self) -> None:
        if self._loop is not None:
            self._loop.reset()
        self._loop_at = None

    @property
    def forward_dropped_total(self) -> int:
        """Forward asks dropped under joy_trim.NAV_FORWARD_MIN_MPS since the
        bridge started, across goals (0 with no closed loop). Read-only; the
        run log differences it per sample."""
        return self._loop.forward_dropped_total if self._loop is not None else 0

    def begin_closed_loop_goal(self) -> None:
        """A nav goal (or route leg) starts: no trim or number from the last
        one carries over (a goal nobody ended is summed up now). NavSupervisor.arm
        calls it."""
        self._close_goal()

    def end_closed_loop_goal(self) -> None:
        """A nav goal ended: log how well it tracked, once, and reset. Safe to
        call any number of times -- a goal with no closed-loop ticks logs
        nothing. NavSupervisor's disarm and refusals call it."""
        self._close_goal()

    def _close_goal(self) -> None:
        self._speed_log_at = None
        if self._loop is None:
            return
        summary = self._loop.end_goal()
        self._loop_at = None
        if summary is not None:
            logger.info("joy closed loop, last nav goal: %s", summary)

    def _on_stairs(self) -> bool:
        read = self.pitch
        try:
            p = read() if callable(read) else None
        except Exception:  # noqa: BLE001 -- no reading: not known to be on stairs
            p = None
        return p is not None and math.isfinite(p) and abs(math.degrees(p)) >= STAIRS_PITCH_DEG

    def _ease_or_rest(self) -> None:
        """A stale drive (EASE ON STAIRS): ease the sticks to rest over EASE_S
        on a flight, else rest at once."""
        now = self._clock()
        if self._ease_from is None:
            if self._frame is None or not self._on_stairs():
                logger.warning("joy watchdog resting: no DRIVE refresh for >%ss (operator uplink lost?)",
                               self.watchdog_timeout_s)
                self._begin_rest()
                return
            logger.warning("joy watchdog easing to rest over %gs: no DRIVE refresh for >%ss on a flight "
                           "(operator uplink lost?)", EASE_S, self.watchdog_timeout_s)
            self._ease_from = (list(self._frame[0]), list(self._frame[1]))
            self._ease_at = now
        k = 1.0 - (now - self._ease_at) / EASE_S
        if k <= 0.0:
            self._ease_from = None
            self._begin_rest()
            return
        axes0, buttons0 = self._ease_from
        rest_axes = REST_FRAME[0]
        self._frame = ([r + (a - r) * k for a, r in zip(axes0, rest_axes, strict=True)], list(buttons0))

    def _begin_rest(self) -> None:
        self._ease_from = None
        self._reset_trim()
        self._epoch += 1
        self._driving = False
        self._frame = (list(REST_FRAME[0]), list(REST_FRAME[1]))
        self._rest_left = REST_FRAMES

    def _refuse_mid_drive(self) -> None:
        """An invalid setpoint while driving rests before it raises: raising
        alone left the previous stick held (final review minor 3). Not under
        `_lock`, like stop(): it never yields."""
        if self._driving:
            self._begin_rest()

    def _silence(self, reason: str, by_remote: bool = False) -> None:
        if self.active:
            logger.info("joy driver silent: %s", reason)
        # Only a takeover of a held stick counts: during the rest after a
        # release the operator had already let go, so nothing was overridden.
        self._silenced_by_remote = by_remote and self._driving
        self._reset_trim()
        self._driving = False
        self._frame = None
        self._rest_left = 0
        self._epoch += 1

    # -- public ----------------------------------------------------------

    @property
    def active(self) -> bool:
        return self._driving or self._rest_left > 0

    @property
    def silenced_by_remote(self) -> bool:
        """True when this driver last went quiet because the handheld remote
        took over a drive still being held -- not for a lost link, a watchdog
        rest or a stop."""
        return self._silenced_by_remote

    def remote_active(self) -> bool:
        """Whether the handheld remote is publishing on /joy now. A plain read:
        nav checks it between its own ticks, which a walk switch can block."""
        return self._link.remote_active()

    @staticmethod
    def _switches_into(gait: str, sdk_state: Optional[str]) -> bool:
        """An RL drive (every staircase, a run's rl legs, the operator's RL
        drive) may start from walk or trot: the start
        switches the robot into rl first, as it does from balance_stand."""
        return gait in JOY_STICK_STATES and sdk_state in ("walk", "flying_trot")

    def usable(self, gait: str, robot_type: Optional[str], sdk_state: Optional[str]) -> bool:
        return self.unusable_reason(gait, robot_type, sdk_state) is None

    @staticmethod
    def nav_switch_from(gait: str) -> FrozenSet[str]:
        """The states a closed-loop drive in `gait` switches out of on its
        first stick: none for wheel_loco, else JOY_NAV_SWITCH_FROM."""
        if gait == "wheel_loco":
            return frozenset()
        return frozenset(JOY_NAV_SWITCH_FROM) - {gait}

    def _nav_unusable_reason(
        self, gait: str, robot_type: Optional[str], sdk_state: Optional[str]
    ) -> Optional[str]:
        """unusable_reason for a Nav2 (closed-loop) drive: the robot type's
        own nav gaits, and the robot in that gait or in a state the first
        stick switches out of standing -- never the manual rule that drives
        an RL robot as "walk"."""
        if robot_type not in ("quad", "wheel"):
            return f"robot type {robot_type or 'unknown'}"
        nav_gaits = capabilities_for(robot_type).nav_gaits
        if gait not in nav_gaits:
            return f"gait {gait} (a {robot_type} robot walks a goal in {', '.join(sorted(nav_gaits))})"
        if sdk_state != gait and sdk_state not in self.nav_switch_from(gait):
            return f"robot in {sdk_state or 'an unknown state'}"
        return None

    def unusable_reason(
        self, gait: str, robot_type: Optional[str], sdk_state: Optional[str], closed_loop: bool = False,
    ) -> Optional[str]:
        """Why a drive cannot start on /joy now, or None when it can.

        The robot's own `sdk_state` decides, not DRIVE's `gait`: the browser
        sends no gait, and a gait check alone once stick-drove a trotting robot
        as a walk (final review C1). The robot must be in the drive's own gait,
        or in `balance_stand`, which the start switches into that gait first;
        any other state is not /joy's to drive.

        `closed_loop` (Nav2's drives, 0.0.50): the robot type's nav gaits,
        wheel_loco on a wheel robot included (_nav_unusable_reason).
        """
        if closed_loop:
            reason = self._nav_unusable_reason(gait, robot_type, sdk_state)
            if reason is not None:
                return reason
            return self._link_unusable_reason()
        if robot_type != "quad":
            return "wheel robot" if robot_type == "wheel" else f"robot type {robot_type or 'unknown'}"
        if gait not in JOY_GAITS:
            return f"gait {gait}"
        if (sdk_state not in (gait, JOY_START_STATE) and not (sdk_state in JOY_STICK_STATES and gait == "walk")
                and not self._switches_into(gait, sdk_state)):
            return f"robot in {sdk_state or 'an unknown state'}"
        return self._link_unusable_reason()

    def _link_unusable_reason(self) -> Optional[str]:
        if not self._link.available:
            return f"link unavailable: {self._link.unavailable_reason()}"
        if self._link.readers < 1:
            return "robot not reading /joy"
        if self._link.remote_active():
            return "remote active"
        return None

    async def set_velocity(
        self,
        velocity: Velocity,
        gait: str,
        *,
        speed_ratio: Optional[int] = None,
        sdk_state: Optional[str] = None,
        closed_loop: bool = False,
    ) -> bool:
        """Set the held frame. Returns True when the frame changed.

        Re-sending the same velocity is the browser's keepalive: it refreshes
        the watchdog and changes nothing else. `closed_loop` is NavSupervisor's
        alone: the frame is trimmed against the measured speed (CLOSED LOOP).
        """
        velocity = tuple(float(component) for component in velocity)  # type: ignore[assignment]
        # stick_for maps NaN to the far end of the curve -- full reverse.
        if not all(math.isfinite(c) for c in velocity) or (
            speed_ratio is not None and not math.isfinite(speed_ratio)
        ):
            self._refuse_mid_drive()
            raise SdkExecutionError(f"non-finite DRIVE velocity {velocity} / ratio {speed_ratio}")
        # The ratio no longer shapes the frame -- the robot already holds it as
        # its speed % -- but a bad one still means a bad DRIVE: 0 would claim
        # to drive at no speed, and above 100 is no speed the robot has.
        if speed_ratio is not None and not 0 < speed_ratio <= 100:
            self._refuse_mid_drive()
            raise SdkExecutionError(f"DRIVE speed_ratio {speed_ratio} outside (0, 100]")
        if gait not in (JOY_NAV_GAITS if closed_loop else JOY_GAITS):
            self._refuse_mid_drive()
            raise SdkExecutionError(f"/joy does not drive gait {gait}"
                                    + (" for Nav2" if closed_loop else ""))

        async with self._lock:
            self._last_refresh_at = self._clock()

            # Before any trim is worked out: a stop is never delayed or
            # weakened by the closed loop, and _begin_rest drops the trims.
            if velocity == STOPPED:
                if not self._driving:
                    return False
                self._begin_rest()
                return True

            if closed_loop and self._loop is not None:
                frame = self._closed_loop_frame(velocity, gait)
            else:
                # An open-loop setpoint (manual DRIVE) carries no trim forward.
                self._reset_trim()
                frame = self._frame_for(velocity, nav=closed_loop, gait=gait)
                if closed_loop and gait != JOY_CLOSED_LOOP_GAIT:
                    self._log_speeds(gait, velocity[0], velocity[2], None, self._clock())
            if self._driving:
                changed = frame != self._frame
                self._frame = frame
                return changed

            switch = (sdk_state != gait and sdk_state in self.nav_switch_from(gait)) if closed_loop else (
                sdk_state == JOY_START_STATE or self._switches_into(gait, sdk_state))
            if switch:
                epoch = self._epoch
                self._switching = True
                try:
                    switched = await self._adapter.try_set_state(gait, WALK_SWITCH_TIMEOUT_S)
                finally:
                    self._switching = False
                if not switched:
                    self._silence(f"{gait} switch failed")
                    raise SdkExecutionError(
                        f"joy drive could not switch {sdk_state} → {gait} "
                        f"within {WALK_SWITCH_TIMEOUT_S}s"
                    )
                if epoch != self._epoch:
                    return False

            self._epoch += 1
            self._driving = True
            self._silenced_by_remote = False
            self._rest_left = 0
            self._last_refresh_at = self._clock()
            self._frame = frame
            return True

    async def stop(self) -> None:
        """Begin rest now (E-Stop, RELEASE_CONTROL). A no-op from idle.

        Deliberately not under `_lock`: an E-Stop must not queue behind a
        walk switch. The epoch bump makes that pending switch give up.
        """
        if self._driving:
            self._begin_rest()
        else:
            self._reset_trim()
            self._epoch += 1

    def stale(self) -> bool:
        """True when the operator has gone quiet while a drive is still held."""
        if not self._driving:
            return False
        return (self._clock() - self._last_refresh_at) > self.watchdog_timeout_s

    async def tick(self) -> None:
        """One period's work: watchdog, remote check, publish."""
        if not self.active or self._switching:
            return
        if self._link.remote_active():
            self._silence("handheld remote is publishing on /joy", by_remote=True)
            return
        if self.stale():
            self._ease_or_rest()
        elif self._ease_from is not None:
            self._ease_from = None   # a fresh DRIVE took over the ease

        # Snapshot: stop() and set_velocity can change state during the await,
        # and the outcome must be judged against the frame that was sent.
        was_driving, epoch = self._driving, self._epoch
        axes, buttons = self._frame
        try:
            ok = await asyncio.wait_for(
                self._link.publish(list(axes), list(buttons)), timeout=PUBLISH_TIMEOUT_S
            )
        except asyncio.TimeoutError:
            # The link's own drain bound sits inside this one, so this means a
            # stall it could not see. Give up on the child too: anything still
            # in its pipe must never reach the robot (final review minor 2).
            self._link.fail(f"joy publish stalled >{PUBLISH_TIMEOUT_S:.3f}s")
            ok = False
        except Exception:  # a broken pipe is a lost one
            logger.warning("joy publish failed", exc_info=True)
            ok = False
        if epoch != self._epoch:
            # A stop or a new drive landed mid-publish; the next tick publishes
            # its frame, and finds out about the link then.
            return
        if not ok:
            logger.warning("joy link lost mid-drive: %s", self._link.unavailable_reason())
            self._silence("joy link lost")
            return

        if not was_driving:
            self._rest_left -= 1
            if self._rest_left <= 0:
                self._silence("rest complete")

    async def run(self, stop_event: asyncio.Event) -> None:
        """Call `tick` every 1/JOY_HZ until `stop_event` is set."""
        while not stop_event.is_set():
            try:
                await self.tick()
            except Exception:
                # A driver fault must not kill the bridge's task group.
                logger.exception("joy driver tick failed")
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=1.0 / JOY_HZ)
            except asyncio.TimeoutError:
                pass
