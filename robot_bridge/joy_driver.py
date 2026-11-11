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
  * /joy only walks. On the first stick from `balance_stand` the robot is
    switched to `walk` first, and a failed switch fails the drive before any
    frame is sent.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from typing import Callable, Optional

from dobot_adapter import SdkExecutionError
from joy_mapping import (
    FORWARD_CURVE,
    JOY_HZ,
    REST_FRAME,
    STRAFE_CURVE,
    TURN_CURVE,
    joy_frame,
    stick_for,
)
from velocity_driver import STOPPED, Velocity

logger = logging.getLogger("robot_bridge.joy_driver")

Clock = Callable[[], float]
Frame = tuple

REST_S = 0.5
# The robot states a /joy drive may start from: walk itself, or balance_stand,
# which set_velocity switches to walk before the first stick.
JOY_SDK_STATES = ("walk", "balance_stand")
WALK_SWITCH_TIMEOUT_S = 5.0

PUBLISH_TIMEOUT_S = 2 / JOY_HZ
REST_FRAMES = round(REST_S * JOY_HZ)


class JoyDriver:
    """Holds the current /joy frame for one robot and publishes it each period.

    Three states: idle (silent), driving (publishing the target frame) and
    resting (publishing REST_FRAME for `REST_FRAMES` periods). `active` covers
    the latter two.
    """

    def __init__(self, link, adapter, watchdog_timeout_s: float, clock: Clock = time.monotonic):
        self._link = link
        self._adapter = adapter
        self.watchdog_timeout_s = watchdog_timeout_s
        self._clock = clock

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
    def _frame_for(velocity: Velocity) -> Frame:
        # No speed_ratio here: the robot applies its own speed % to the stick.
        vx, vy, vyaw = velocity
        axes, buttons = joy_frame(
            stick_for(vyaw, TURN_CURVE),
            stick_for(vx, FORWARD_CURVE),
            stick_for(vy, STRAFE_CURVE),
        )
        return axes, buttons

    def _begin_rest(self) -> None:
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

    def usable(self, gait: str, robot_type: Optional[str], sdk_state: Optional[str]) -> bool:
        return self.unusable_reason(gait, robot_type, sdk_state) is None

    def unusable_reason(
        self, gait: str, robot_type: Optional[str], sdk_state: Optional[str]
    ) -> Optional[str]:
        """Why a drive cannot start on /joy now, or None when it can.

        The robot's own `sdk_state` decides, not DRIVE's `gait`: the browser
        sends no gait, so safety_manager defaults every quad DRIVE to "walk",
        and after SET_GAIT flying_trot a gait check alone would stick-drive
        trot on walk curves (final review C1). From `balance_stand` the start
        switches to walk first; any other state is not /joy's to drive.
        """
        if robot_type != "quad":
            return "wheel robot" if robot_type == "wheel" else f"robot type {robot_type or 'unknown'}"
        if sdk_state not in JOY_SDK_STATES:
            return f"robot in {sdk_state or 'an unknown state'}"
        if gait != "walk":
            return f"gait {gait}"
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
    ) -> bool:
        """Set the held frame. Returns True when the frame changed.

        Re-sending the same velocity is the browser's keepalive: it refreshes
        the watchdog and changes nothing else.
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

        async with self._lock:
            self._last_refresh_at = self._clock()

            if velocity == STOPPED:
                if not self._driving:
                    return False
                self._begin_rest()
                return True

            frame = self._frame_for(velocity)
            if self._driving:
                changed = frame != self._frame
                self._frame = frame
                return changed

            if sdk_state == "balance_stand":
                epoch = self._epoch
                self._switching = True
                try:
                    switched = await self._adapter.try_set_state("walk", WALK_SWITCH_TIMEOUT_S)
                finally:
                    self._switching = False
                if not switched:
                    self._silence("walk switch failed")
                    raise SdkExecutionError(
                        "joy drive could not switch balance_stand → walk "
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
            logger.warning(
                "joy watchdog resting: %s",
                f"no DRIVE refresh for >{self.watchdog_timeout_s}s (operator uplink lost?)",
            )
            self._begin_rest()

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
