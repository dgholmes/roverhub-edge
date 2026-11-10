"""Continuous manual control: holds one long velocity sequence per robot.

WHY
---
The SDK has no velocity-setpoint RPC -- `ExecuteSequence` is the only motion
call, and it takes a complete, self-terminating sequence. The obvious workaround
is to re-issue a short sequence per operator tick, which is what the frontend did
(`lib/teleop.ts`: one `VELOCITY_SEQUENCE` every 250 ms). Measured on real
hardware with `sdk_playground/velocity_continuity_experiment.py` (quad/walk):

    per-tick bursts     44-53% of samples stalled, 12-15 stalls, mean 0.09 m/s
    one long sequence     ~5% of samples stalled,   1-2 stalls, mean 0.186 m/s

Every RPC boundary costs a settle; step boundaries *inside* one sequence cost
nothing (24 in one RPC matched a single-step reference). So the fix is to stop
re-issuing: hold ONE long multi-step sequence and disturb it only when the
operator's velocity actually changes.

WHY THIS LIVES ON THE BRIDGE
----------------------------
Only the bridge can cancel an in-flight sequence, and cancelling is mandatory
here: a second concurrent request does not preempt (experiment F), and a request
queued behind one settles at the handoff just the same (experiment H). The
browser cannot hold the sequence -- it has no gRPC handle -- so it sends intent
(`DRIVE`, on change plus a keepalive) and this owns the sequence.

SAFETY
------
Three distinct stop paths, deliberately different:

  * Operator releases the keys -> `set_velocity(0,0,0)` commands a deceleration
    ramp. Cancelling alone stops us *commanding* motion but leaves the robot to
    coast, which reads as "it keeps going after I let go".
  * Keepalive stops arriving -> the watchdog brakes. A remote operator's uplink
    can drop while a multi-second sequence is committed.
  * E-Stop / release-control / shutdown -> `stop()` cuts motion outright, with no
    ramp. A ramp on an explicit stop request would keep the robot moving, which
    is exactly what a stop must not do.

Every issued sequence also carries a decaying tail, so if this *process* dies --
nothing robot-side cancels an in-flight sequence -- the robot runs down to a
standstill instead of continuing at full speed for the rest of the horizon.
"""
from __future__ import annotations

import asyncio
import logging
import time
from typing import Callable, Optional, Sequence, Tuple

from dobot_adapter import run_stop_call

logger = logging.getLogger("robot_bridge.velocity_driver")

Velocity = Tuple[float, float, float]
STOPPED: Velocity = (0.0, 0.0, 0.0)

Clock = Callable[[], float]

# Defaults mirror sdk_playground/teleop.py, where they were tuned on hardware.
DEFAULT_HORIZON_S = 12.0
DEFAULT_STEP_S = 0.25
DEFAULT_FAILSAFE_TAIL_S = 1.5
DEFAULT_LAUNCH_RAMP_S = 0.5
DEFAULT_BRAKE_S = 0.5

WATCHDOG_POLL_S = 0.25


class VelocityDriver:
    """Owns the in-flight velocity sequence for one robot.

    Not internally locked: every public coroutine is driven from the bridge's
    single event loop (command_sender's handler and the watchdog task), so calls
    are already serialised by the loop. `_issue` awaits the adapter, so two
    concurrent callers could interleave -- hence the `_lock`, which is cheap and
    removes that as a thing to reason about.

    stop() deliberately does NOT take the lock (2026-11-10 audit follow-up),
    as JoyDriver.stop() does not: a start holds it while its stream opens, and
    that open runs on the default executor, which a robot that stops
    answering can fill -- so an E-Stop's drive cut queued behind it. Instead
    stop() bumps `_epoch` synchronously; a start or top-up that sees the epoch
    move gives up, and one whose stream opens after the stop cancels that
    stream itself rather than leave the robot walking.
    """

    def __init__(
        self,
        adapter,
        *,
        horizon_s: float = DEFAULT_HORIZON_S,
        step_s: float = DEFAULT_STEP_S,
        failsafe_tail_s: float = DEFAULT_FAILSAFE_TAIL_S,
        launch_ramp_s: float = DEFAULT_LAUNCH_RAMP_S,
        brake_s: float = DEFAULT_BRAKE_S,
        watchdog_timeout_s: float = 2.0,
        clock: Clock = time.monotonic,
    ):
        self._adapter = adapter
        self.horizon_s = horizon_s
        self.step_s = step_s
        self.failsafe_tail_s = failsafe_tail_s
        self.launch_ramp_s = launch_ramp_s
        self.brake_s = brake_s
        self.watchdog_timeout_s = watchdog_timeout_s
        self._clock = clock

        self._call = None
        self._velocity: Velocity = STOPPED
        self._gait: Optional[str] = None
        self._expires_at = 0.0
        self._last_refresh_at = 0.0
        self._lock = asyncio.Lock()
        # Bumped by every stop(), synchronously. See the class docstring.
        self._epoch = 0
        self.rpc_count = 0

    # -- step construction (pure) ----------------------------------------

    def _count(self, seconds: float) -> int:
        return max(0, int(round(seconds / self.step_s)))

    @staticmethod
    def _scaled(velocity: Velocity, factor: float) -> Velocity:
        return tuple(component * factor for component in velocity)  # type: ignore[return-value]

    def drive_steps(self, velocity: Velocity, ramp_in: bool) -> list:
        """Optional launch ramp, the held velocity, then a decaying tail.

        The ramp exists because commanding full velocity at a stationary robot
        makes it lurch -- it shoves out a step, the balance controller catches up,
        then the gait settles. It is applied only from a standstill; a mid-drive
        course change is already moving, and ramping there would command a
        slow-down the operator never asked for.
        """
        steps: list = []
        ramp = self._count(self.launch_ramp_s) if ramp_in else 0
        for i in range(ramp):
            steps.append((*self._scaled(velocity, (i + 1) / (ramp + 1)), self.step_s))

        for _ in range(max(1, self._count(self.horizon_s))):
            steps.append((*velocity, self.step_s))

        tail = self._count(self.failsafe_tail_s)
        for i in range(tail):
            steps.append((*self._scaled(velocity, 1.0 - (i + 1) / tail), self.step_s))
        return steps

    def brake_steps(self, from_velocity: Velocity) -> list:
        count = max(1, self._count(self.brake_s))
        return [
            (*self._scaled(from_velocity, 1.0 - (i + 1) / count), self.step_s)
            for i in range(count)
        ]

    # -- internals -------------------------------------------------------

    async def _cancel(self) -> None:
        call, self._call = self._call, None
        await self._cancel_call(call)

    @staticmethod
    async def _cancel_call(call) -> None:
        if call is None:
            return
        try:
            # .cancel() is non-blocking on a gRPC call object, but keep it off the
            # loop for consistency with every other SDK touch (CLAUDE.md) -- on
            # the stop executor, so E-Stop's drive cut never waits for a worker
            # a robot that stopped answering is holding (dobot_adapter).
            await run_stop_call(call.cancel)
        except Exception:  # cancelling an already-dead call must never propagate
            logger.debug("velocity stream cancel raised; ignoring", exc_info=True)

    async def _issue(self, steps: Sequence, gait: str, expires_in: float, epoch: int) -> bool:
        """Open a sequence unless a stop landed since `epoch`; True if it is
        now the held one."""
        if epoch != self._epoch:
            return False
        call = await self._adapter.open_velocity_stream(steps, gait)
        self.rpc_count += 1
        if epoch != self._epoch:
            # A stop landed while it opened: it already cut what was held,
            # and this one must not outlive it.
            await self._cancel_call(call)
            return False
        self._call = call
        self._expires_at = self._clock() + expires_in
        return True

    # -- public ----------------------------------------------------------

    @property
    def velocity(self) -> Velocity:
        return self._velocity

    @property
    def active(self) -> bool:
        return self._velocity != STOPPED

    async def set_velocity(
        self,
        velocity: Velocity,
        gait: str,
        *,
        speed_ratio: Optional[int] = None,
        sdk_state: Optional[str] = None,
    ) -> bool:
        """Command a held velocity. Returns True if a sequence was issued.

        `speed_ratio` and `sdk_state` are accepted for joy_driver's sake and
        ignored: the robot applies its own speed ratio to a sequence, and any
        moving state accepts one.

        Re-commanding the same velocity is a no-op -- that is what makes this
        smooth, and it is why the browser's keepalive costs nothing but a
        watchdog refresh.
        """
        velocity = tuple(float(component) for component in velocity)  # type: ignore[assignment]
        epoch = self._epoch  # before the lock: a stop while queued counts
        async with self._lock:
            if epoch != self._epoch:
                return False
            self._last_refresh_at = self._clock()

            unchanged = velocity == self._velocity and gait == self._gait
            if unchanged and (self._call is not None or velocity == STOPPED):
                return False

            previous = self._velocity
            self._velocity = velocity
            self._gait = gait
            await self._cancel()

            if velocity == STOPPED:
                if previous != STOPPED and self.brake_s > 0:
                    return await self._issue(self.brake_steps(previous), gait, 0.0, epoch)
                return False

            ramp_in = previous == STOPPED
            return await self._issue(
                self.drive_steps(velocity, ramp_in=ramp_in),
                gait,
                self.horizon_s + (self.launch_ramp_s if ramp_in else 0.0),
                epoch,
            )

    async def top_up(self) -> bool:
        """Re-issue before the horizon decays into its failsafe tail."""
        async with self._lock:
            if self._call is None or self._velocity == STOPPED or self._gait is None:
                return False
            if self._clock() < self._expires_at - self.step_s * 2:
                return False
            epoch = self._epoch
            velocity, gait = self._velocity, self._gait
            await self._cancel()
            # No launch ramp: already at speed, so ramping would command a
            # slow-down mid-hold.
            return await self._issue(
                self.drive_steps(velocity, ramp_in=False), gait, self.horizon_s, epoch,
            )

    def stale(self) -> bool:
        """True when the operator has gone quiet while a drive is still held."""
        if not self.active:
            return False
        return (self._clock() - self._last_refresh_at) > self.watchdog_timeout_s

    async def brake(self, reason: str) -> None:
        """Commanded deceleration to a standstill. Used by the watchdog."""
        if not self.active:
            return
        logger.warning("velocity watchdog braking: %s", reason)
        await self.set_velocity(STOPPED, self._gait or "walk")

    async def stop(self) -> None:
        """Cut motion immediately, with NO braking ramp.

        E-Stop, release-control and shutdown. A ramp here would keep the robot
        moving after an explicit stop request.

        Not under `_lock` (see the class docstring): the epoch bump makes any
        start or top-up in flight give up, or cancel the stream it opens.
        """
        self._epoch += 1
        self._velocity = STOPPED
        await self._cancel()

    async def run_watchdog(self, stop_event: asyncio.Event) -> None:
        """Top up the horizon, and brake if the operator goes silent.

        Both jobs belong on one timer: they are the two reasons an in-flight
        sequence needs attention between commands.
        """
        while not stop_event.is_set():
            try:
                if self.stale():
                    await self.brake(
                        f"no DRIVE refresh for >{self.watchdog_timeout_s}s "
                        "(operator uplink lost?)"
                    )
                else:
                    await self.top_up()
            except Exception:
                # A driver fault must not kill the bridge's task group; the next
                # tick retries, and the sequence's own tail bounds the damage.
                logger.exception("velocity driver tick failed")
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=WATCHDOG_POLL_S)
            except asyncio.TimeoutError:
                pass
