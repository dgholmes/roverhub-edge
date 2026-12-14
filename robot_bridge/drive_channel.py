"""DRIVE's router: each drive goes over /joy or gRPC, chosen when it starts.

WHY
---
`joy_driver.py` drives through the robot's own /joy input with no RPC settles,
but only on a quad whose own state is the drive's gait -- `walk` or run mode
`flying_trot` -- (or `balance_stand`, switched into that gait first), only
while the joy publisher child is up and the robot is reading it, and never
while the handheld remote is live. `velocity_driver.py`
drives everywhere. DRIVE_CHANNEL picks the policy: `grpc` (never /joy), `joy`
(/joy for every walk or trot drive -- one that cannot use it fails loudly), or `auto`
(/joy when usable, else gRPC).

/joy drives walk and flying_trot (run mode), as the handheld remote and
Dobot's app do; DRIVE follows the robot's own gait (safety_manager). Until
2026-12-08 trot went over gRPC, where every key change cancelled the sequence
and the robot dropped to balance_stand in between, so each turn hitched. A
drive in a gait /joy never drives -- wheel_loco -- goes over gRPC in either
mode, on that gait's own velocity motion. Under `joy` that is not /joy
failing: it was never /joy's to drive.

THE CHOICE IS PER DRIVE
-----------------------
A drive runs from its first non-zero setpoint until its driver goes inactive:
for gRPC after a zero setpoint or a stop, for /joy after its rest frames, or the
moment it silences itself (remote switched on, link lost). Setpoints inside a
drive stay on its channel -- flipping mid-drive would hand the robot from one
input to the other at speed. The next non-zero setpoint after that is a new
start and is judged afresh. Before the chosen channel moves, the other is
stopped, so a decaying gRPC sequence never overlaps the sticks.

A REMOTE TAKEOVER IS LATCHED
----------------------------
When the handheld remote silences a /joy drive the operator is still holding,
the browser keeps sending the same velocity as its 1 Hz keepalive. Treated as
a new start, that would restart the drive on gRPC against the person holding
the remote. So such a drive is latched: further non-zero setpoints are
ignored (False, nothing sent on either channel) until a zero setpoint -- the
key released -- arrives, or a stop (E-Stop, Release) ends the drive. The next press after that is a new start, re-judged
as usual. A lost link or a keepalive rest is not latched: nobody took over.

The DRIVE gate upstream (safety_manager: E-Stop latch, control owner) is
unchanged; this only decides where an approved setpoint goes.
"""
from __future__ import annotations

import asyncio
import logging
import time
from typing import Callable, Optional

from dobot_adapter import SdkExecutionError
from joy_driver import JOY_GAITS, REST_S
from joy_mapping import JOY_HZ
from velocity_driver import STOPPED, Velocity

logger = logging.getLogger("robot_bridge.drive_channel")

DRIVE_CHANNELS = ("auto", "joy", "grpc")

# How long shutdown lets /joy publish its rest frames before its loop exits.
SHUTDOWN_REST_S = REST_S + 2 / JOY_HZ


class DriveChannel:
    """Presents VelocityDriver's surface to CommandSender, routing each drive."""

    def __init__(
        self, grpc, joy, mode: str, robot_type: Callable[[], Optional[str]], *,
        fallen: Callable[[], bool],
    ):
        if mode not in DRIVE_CHANNELS:
            raise ValueError(f"DRIVE_CHANNEL must be one of {DRIVE_CHANNELS}, got {mode!r}")
        if mode != "grpc" and joy is None:
            raise ValueError(f"DRIVE_CHANNEL={mode} needs a joy driver")
        self.mode = mode
        self._grpc = grpc
        # grpc mode never involves /joy, not even to stop it.
        self._joy = joy if mode != "grpc" else None
        self._robot_type = robot_type
        self._channel: Optional[str] = None
        self._lock = asyncio.Lock()
        # Bumped by every stop(). A setpoint that saw an older value -- queued
        # on `_lock`, or parked in a start's awaits -- was issued before the
        # stop, and must not start a drive after it.
        self._stop_gen = 0
        # The remote took over the operator's held /joy drive: ignore non-zero
        # setpoints until a zero one (see the module docstring).
        self._remote_latched = False
        # Whether the robot is fallen (SafetyManager.robot_fallen in the
        # bridge). Required: there is no drive channel that drives on through a
        # fall. See stop_if_fallen.
        self._fallen = fallen

    @property
    def joy(self):
        """The /joy driver, or None in grpc mode. NavSupervisor consults the
        same one DRIVE uses, so nav and manual driving agree on when /joy can
        drive (Task 8)."""
        return self._joy

    def _driver(self, channel: str):
        return self._joy if channel == "joy" else self._grpc

    @property
    def channel(self) -> Optional[str]:
        """The channel of the drive in progress, or None between drives."""
        if self._channel is not None and self._driver(self._channel).active:
            return self._channel
        return None

    def _pick(self, gait: str, sdk_state: Optional[str], closed_loop: bool = False) -> str:
        if closed_loop:
            # Nav2's closed loop (0.0.50: every nav gait, wheel_loco on a wheel
            # robot included) is /joy's alone: a gRPC fallback would drive a
            # walk whose RPC settles make continuous control unusable, and a
            # closed-loop drive never quietly changes channel.
            reason = ("this bridge has no /joy channel" if self._joy is None
                      else self._joy.unusable_reason(gait, self._robot_type(), sdk_state, closed_loop=True))
            if reason is not None:
                raise SdkExecutionError(f"Nav2 drives on /joy only, and /joy is unusable: {reason}")
            logger.info("drive channel: joy (nav, %s)", gait)
            return "joy"
        if gait == "rl":
            # RL (0.0.48) is the stick's alone: the SDK's velocity_sequence()
            # refuses it, and a gRPC walk sequence would put the robot back in
            # walk. So no fallback -- the operator is told why.
            reason = ("this bridge has no /joy channel" if self._joy is None
                      else self._joy.unusable_reason(gait, self._robot_type(), sdk_state))
            if reason is not None:
                raise SdkExecutionError(f"RL is driven on /joy only, and /joy is unusable: {reason}")
            logger.info("drive channel: joy (rl)")
            return "joy"
        if self.mode == "grpc":
            logger.info("drive channel: grpc (DRIVE_CHANNEL=grpc)")
            return "grpc"
        reason = self._joy.unusable_reason(gait, self._robot_type(), sdk_state)
        if reason is None:
            logger.info("drive channel: joy")
            return "joy"
        if self.mode == "joy":
            if gait not in JOY_GAITS:
                # Not /joy failing: a gait it never drives (module docstring).
                logger.info("drive channel: grpc (gait %s: /joy drives %s only)",
                            gait, " and ".join(JOY_GAITS))
                return "grpc"
            raise SdkExecutionError(f"DRIVE_CHANNEL=joy but /joy is unusable: {reason}")
        logger.info("drive channel: grpc (%s)", reason)
        return "grpc"

    async def set_velocity(
        self,
        velocity: Velocity,
        gait: str,
        *,
        speed_ratio: Optional[int] = None,
        sdk_state: Optional[str] = None,
        closed_loop: bool = False,
    ) -> bool:
        """`closed_loop` (NavSupervisor's alone) asks /joy to trim the sticks
        against the measured speed; gRPC has no sticks, and ignores it."""
        gen = self._stop_gen  # before the lock: a stop while queued counts
        async with self._lock:
            if gen != self._stop_gen:
                return False
            channel = self.channel
            if channel is None:
                if self._channel == "joy" and self._joy.silenced_by_remote:
                    self._remote_latched = True
                    self._channel = None  # latch once; joy keeps its flag till its next drive
                    logger.info("drive latched off: the handheld remote took over; "
                                "waiting for the key to be released")
                if tuple(float(c) for c in velocity) == STOPPED:
                    self._remote_latched = False  # key up: the next press is a new drive
                    return False  # nothing is driving: neither a rest nor a brake
                if self._remote_latched:
                    return False
                channel = self._pick(gait, sdk_state, closed_loop)
                other = self._driver("grpc" if channel == "joy" else "joy")
                if other is not None:
                    await other.stop()
                if gen != self._stop_gen:
                    return False
                self._channel = channel
            # No await between the check above and the driver taking its own
            # lock, so a later stop() lands after the drive starts and stops it.
            # (A start's own walk switch is covered by JoyDriver's epoch.)
            extra = {"closed_loop": True} if closed_loop and channel == "joy" else {}
            return await self._driver(channel).set_velocity(
                velocity, gait, speed_ratio=speed_ratio, sdk_state=sdk_state, **extra
            )

    async def stop(self) -> None:
        """Stop both channels -- E-Stop, RELEASE_CONTROL, shutdown. Not under
        `_lock`: a stop must not queue behind a drive start's walk switch.

        /joy first: its stop never yields, while gRPC's awaits its stream's
        cancel (on the stop executor; it no longer waits for a start in
        flight -- VelocityDriver.stop)."""
        self._stop_gen += 1
        # A stop ends any remote takeover too: forget the drive, so neither the
        # latch nor joy's takeover flag swallows the first press after it.
        self._remote_latched = False
        self._channel = None
        if self._joy is not None:
            await self._joy.stop()
        await self._grpc.stop()

    async def stop_if_fallen(self) -> bool:
        """Stop the drive in progress if the robot has fallen; True if it did.

        A fallen robot does not start driving (safety_manager's
        REJECTED_ROBOT_FALLEN, the nav supervisor's `robot_fallen`), but a
        drive already held keeps going: gRPC's sequence runs to its 12 s
        horizon and /joy repeats its last stick until a watchdog notices the
        refreshes stopping. Checked from this channel's own loop at JOY_HZ --
        never from the DDS callback that feeds posture_detector, and with no
        gRPC call: `fallen` is the detector's committed answer, which is
        already debounced. A check that raises stops the drive (fail closed).
        """
        if self.channel is None:
            return False
        try:
            fallen = self._fallen()
        except Exception:
            logger.exception("the fall check failed; stopping the drive")
            fallen = True
        if not fallen:
            return False
        logger.warning("the robot has fallen: stopping the %s drive", self.channel)
        await self.stop()
        return True

    async def _watch_for_falls(self, stop_event: asyncio.Event) -> None:
        while not stop_event.is_set():
            try:
                await self.stop_if_fallen()
            except Exception:  # a stop that failed must not end the watch
                logger.exception("stopping the drive for a fall failed")
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=1 / JOY_HZ)
            except asyncio.TimeoutError:
                pass

    async def wait_until_rested(self, timeout_s: float = SHUTDOWN_REST_S) -> None:
        """Wait, bounded, for /joy's rest frames to go out after a stop. Needs
        the joy loop still running to send them."""
        deadline = time.monotonic() + timeout_s
        while self._joy is not None and self._joy.active and time.monotonic() < deadline:
            await asyncio.sleep(1 / JOY_HZ)

    async def run_watchdog(self, stop_event: asyncio.Event) -> None:
        """Run both drivers' loops until `stop_event`, stopping both first.

        /joy's loop is kept going a little past the stop so its rest frames go
        out; exiting at once would leave the robot on its last stick.
        """
        loops_stop = asyncio.Event()
        loops = [
            asyncio.ensure_future(self._grpc.run_watchdog(loops_stop)),
            asyncio.ensure_future(self._watch_for_falls(loops_stop)),
        ]
        if self._joy is not None:
            loops.append(asyncio.ensure_future(self._joy.run(loops_stop)))
        try:
            await stop_event.wait()
        finally:
            try:
                await self.stop()
                await self.wait_until_rested()
            finally:
                loops_stop.set()
                await asyncio.gather(*loops, return_exceptions=True)
