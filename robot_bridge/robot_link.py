"""Keeps the gRPC link to the robot alive without a restart (tracker 2-02).

WHY
---
systemd restarts a bridge that died, and since 2026-11-11 its watchdog
restarts one whose event loop stalled. Neither can see a bridge that is
running perfectly well while its connection to the robot has rotted: every
SDK call is offloaded, so the loop keeps turning, the heartbeat keeps going
out and the console keeps showing the bridge online -- while every poll
fails after ~3.07 s (robot off, cable out, robot app restarted) or, on a TCP
path that died without a reset, never returns at all. gRPC's own channel
reconnects slowly (its backoff reaches two minutes) and does nothing for a
call already stuck on a dead connection.

WHAT HAPPENS
------------
The link is marked DOWN (DobotAdapter.mark_link_down) when

  * ROBOT_LINK_FAILURES reads in a row fail UNAVAILABLE / DEADLINE_EXCEEDED
    -- the read that reaches the count does it at once; or
  * one read has waited longer than ROBOT_READ_STUCK_S -- checked here every
    POLL_S, because a stuck read never fails.

From that moment every gRPC call is refused RobotLinkDown without touching
the robot, so a command is refused REJECTED_NO_CONNECTION in milliseconds
rather than after a 3 s wait. E-Stop is the exception: its `emergency` makes
one reconnect try of its own and goes out if the robot answers (the latch,
the motion cancels and the drive stop happen first, as always). Every
tracked motion in flight is cancelled, and the old client is closed, which
ends every RPC still open on its channel and gives back the worker threads a
stuck read was holding. Nothing is queued to be replayed.

Then this loop tries to come back: a FRESH client each time (new channel, new
TCP connection), at once and then after RECONNECT_BACKOFF_MIN_S doubling to
RECONNECT_BACKOFF_MAX_S, each try bounded by ROBOT_CONNECT_TIMEOUT_S. The
link is UP again when the new client's first get_state answers. Nothing
resumes: no motion was left in flight, a mission or nav goal that needed the
robot ended itself while the state went stale (mission_executor's
`unreachable`, nav_supervisor's `robot_state_stale`), and the robot's state is
read fresh by the next poll.

The bridge also starts with the robot unreachable (main.py): the link is then
simply down from the start, and this loop brings it up when the robot answers.
"""
from __future__ import annotations

import asyncio
import logging
from typing import Protocol

logger = logging.getLogger("robot_bridge.robot_link")

# How often an up link is checked for a stuck read.
POLL_S = 0.5
# One summary line per this many failed tries in a row (about every 2-3 min at
# the default 10 s cap with ~3 s tries).
_LOG_EVERY = 12


class SupervisedRobotLink(Protocol):
    link_retry_note: object

    @property
    def link_up(self) -> bool: ...

    @property
    def link_down_reason(self): ...

    def link_problem(self): ...

    async def mark_link_down(self, reason: str) -> bool: ...

    async def reconnect(self, timeout_s=None) -> bool: ...


async def _stopped_within(stop_event: asyncio.Event, timeout_s: float) -> bool:
    try:
        await asyncio.wait_for(stop_event.wait(), timeout=timeout_s)
    except asyncio.TimeoutError:
        return False
    return True


class RobotLinkSupervisor:
    def __init__(
        self, adapter: SupervisedRobotLink, *, backoff_min_s: float, backoff_max_s: float,
        connect_timeout_s: float, poll_s: float = POLL_S,
    ) -> None:
        self._adapter = adapter
        self._backoff_min_s = backoff_min_s
        self._backoff_max_s = backoff_max_s
        self._connect_timeout_s = connect_timeout_s
        self._poll_s = poll_s
        # Failed tries since the link went down, and drops in all.
        self.failures = 0
        self.drops = 0

    def backoff_s(self, failures: int) -> float:
        """The wait after failed try number `failures` in a row (1-based)."""
        return min(self._backoff_max_s, self._backoff_min_s * (2 ** max(0, failures - 1)))

    async def run(self, stop_event: asyncio.Event) -> None:
        """Until `stop_event`. Never raises."""
        while not stop_event.is_set():
            try:
                delay = await self._step()
            except Exception:
                logger.exception("robot link supervisor check failed")
                delay = self._poll_s
            if await _stopped_within(stop_event, delay):
                return

    async def _step(self) -> float:
        """One check or one try; returns how long to wait before the next."""
        adapter = self._adapter
        if adapter.link_up:
            self.failures = 0
            problem = adapter.link_problem()
            if problem is None:
                return self._poll_s
            if await adapter.mark_link_down(problem):
                self.drops += 1
            return 0.0  # the first try goes straight away
        adapter.link_retry_note = None
        if await adapter.reconnect(self._connect_timeout_s):
            if self.failures:
                logger.info("robot link: reconnected after %d failed tr%s", self.failures,
                            "y" if self.failures == 1 else "ies")
            self.failures = 0
            return self._poll_s
        self.failures += 1
        delay = self.backoff_s(self.failures)
        adapter.link_retry_note = f"next try in {delay:g}s (try {self.failures + 1})"
        if self.failures == 1 or self.failures % _LOG_EVERY == 0:
            logger.warning("robot link still down after %d tr%s: %s", self.failures,
                           "y" if self.failures == 1 else "ies", adapter.link_down_reason)
        return delay
