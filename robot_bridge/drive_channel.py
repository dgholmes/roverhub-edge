"""DRIVE's router: each drive goes over /joy or gRPC, chosen when it starts.

WHY
---
`joy_driver.py` drives through the robot's own /joy input with no RPC settles,
but only on a quad whose own state is `walk` (or `balance_stand`, switched to
walk first), only while the joy publisher child is up and the robot
is reading it, and never while the handheld remote is live. `velocity_driver.py`
drives everywhere. DRIVE_CHANNEL picks the policy: `grpc` (never /joy), `joy`
(only /joy -- a drive that cannot use it fails loudly), or `auto` (/joy when
usable, else gRPC).

THE CHOICE IS PER DRIVE
-----------------------
A drive runs from its first non-zero setpoint until its driver goes inactive:
for gRPC after a zero setpoint or a stop, for /joy after its rest frames, or the
moment it silences itself (remote switched on, link lost). Setpoints inside a
drive stay on its channel -- flipping mid-drive would hand the robot from one
input to the other at speed. The next non-zero setpoint after that is a new
start and is judged afresh, which is what moves a drive the remote interrupted
onto gRPC instead of back to /joy. Before the chosen channel moves, the other
is stopped, so a decaying gRPC sequence never overlaps the sticks.

The DRIVE gate upstream (safety_manager: E-Stop latch, control owner) is
unchanged; this only decides where an approved setpoint goes.
"""
from __future__ import annotations

import asyncio
import logging
import time
from typing import Callable, Optional

from dobot_adapter import SdkExecutionError
from joy_driver import REST_S
from joy_mapping import JOY_HZ
from velocity_driver import STOPPED, Velocity

logger = logging.getLogger("robot_bridge.drive_channel")

DRIVE_CHANNELS = ("auto", "joy", "grpc")

# How long shutdown lets /joy publish its rest frames before its loop exits.
SHUTDOWN_REST_S = REST_S + 2 / JOY_HZ


class DriveChannel:
    """Presents VelocityDriver's surface to CommandSender, routing each drive."""

    def __init__(self, grpc, joy, mode: str, robot_type: Callable[[], Optional[str]]):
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

    def _driver(self, channel: str):
        return self._joy if channel == "joy" else self._grpc

    @property
    def channel(self) -> Optional[str]:
        """The channel of the drive in progress, or None between drives."""
        if self._channel is not None and self._driver(self._channel).active:
            return self._channel
        return None

    def _pick(self, gait: str, sdk_state: Optional[str]) -> str:
        if self.mode == "grpc":
            logger.info("drive channel: grpc (DRIVE_CHANNEL=grpc)")
            return "grpc"
        reason = self._joy.unusable_reason(gait, self._robot_type(), sdk_state)
        if reason is None:
            logger.info("drive channel: joy")
            return "joy"
        if self.mode == "joy":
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
    ) -> bool:
        gen = self._stop_gen  # before the lock: a stop while queued counts
        async with self._lock:
            if gen != self._stop_gen:
                return False
            channel = self.channel
            if channel is None:
                if tuple(float(c) for c in velocity) == STOPPED:
                    return False  # nothing is driving: neither a rest nor a brake
                channel = self._pick(gait, sdk_state)
                other = self._driver("grpc" if channel == "joy" else "joy")
                if other is not None:
                    await other.stop()
                if gen != self._stop_gen:
                    return False
                self._channel = channel
            # No await between the check above and the driver taking its own
            # lock, so a later stop() lands after the drive starts and stops it.
            # (A start's own walk switch is covered by JoyDriver's epoch.)
            return await self._driver(channel).set_velocity(
                velocity, gait, speed_ratio=speed_ratio, sdk_state=sdk_state
            )

    async def stop(self) -> None:
        """Stop both channels -- E-Stop, RELEASE_CONTROL, shutdown. Not under
        `_lock`: a stop must not queue behind a drive start's walk switch.

        /joy first: its stop never yields, while gRPC's waits for any RPC in
        flight."""
        self._stop_gen += 1
        if self._joy is not None:
            await self._joy.stop()
        await self._grpc.stop()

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
        loops = [asyncio.ensure_future(self._grpc.run_watchdog(loops_stop))]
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
