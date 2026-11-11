"""Restarts a dead child process -- the /joy publisher or the Nav2 relay -- with
backoff (tracker 2-07).

WHY
---
JoyLink and NavLink give up on a child for good the moment anything is wrong
with it, and they are right to: a child that stopped reading, or whose pipe
broke, must never be written to again. But until 2026-11-11 nothing started a
new one, so one segfault in the relay, or an OOM kill of the /joy publisher,
left tap-to-walk (or every DRIVE under DRIVE_CHANNEL=joy) refused until
somebody restarted the whole bridge. This watches a link and, when its child is
gone, starts a fresh one in its place: after `backoff_min_s`, doubling with each
death in a row up to `backoff_max_s`, and counting from the start again once a
child has stayed up for `stable_s`. Each death is logged with its reason and
exit code ("child died").

WHILE IT IS DOWN
----------------
Nothing new gates on it: every rule that matters already asks the link
(`unavailable_reason()`), and refuses while it is down --

  * DRIVE under DRIVE_CHANNEL=joy fails "DRIVE_CHANNEL=joy but /joy is
    unusable: link unavailable: ..." (drive_channel); under auto it drives on
    gRPC instead, as it always has for an unusable /joy;
  * NAV_GOTO and RESET_POSITION fail REJECTED_NAV_UNAVAILABLE (nav_goals), and
    NavSupervisor refuses `joy_unusable: ...` for a dead /joy.

What this adds to those reasons is when the child is coming back: the link's
`restart_note` ("restarting in 4s (restart 3)") is appended to each.

A WALK IN PROGRESS
------------------
`on_down` runs first, before the reap and before any wait: main hands it the
nav goal's stop (and, for /joy, the drive's), so the goal ends `refused` with
the link's reason, the drive is stopped, the Nav2 goal cancelled where the
child can still hear it and the `nav:` hold released. The existing rules would
stop it too -- NavGoalController.check_once on a dead relay, NavSupervisor's
stale /cmd_vel, scan and /joy rules -- but they must never race a restart that
has already made the link look healthy again. Stopping is idempotent, so both
happening is harmless.

A /joy child that dies mid-drive cannot send its rest frames, and the robot may
hold the last stick it was given. The fresh child's start rest
(joy_publisher_process.start_rest) is what rests it, so the first restart comes
quickly: `backoff_min_s` (1 s by default).
"""
from __future__ import annotations

import asyncio
import logging
import time
from typing import Awaitable, Callable, Optional, Protocol

logger = logging.getLogger("robot_bridge.child_supervisor")

# How often a live child is looked at. Its death is noticed within this; the
# gates above see it at once, since they ask the link directly.
POLL_S = 0.5
# A child up this long has recovered: the next death starts the backoff again.
STABLE_S = 60.0

OnDown = Callable[[str], Awaitable[None]]


class SupervisedLink(Protocol):
    restart_note: Optional[str]

    @property
    def closed(self) -> bool: ...

    @property
    def available(self) -> bool: ...

    def down_reason(self) -> Optional[str]: ...

    async def start(self) -> None: ...

    async def reap(self) -> Optional[int]: ...

    async def restart(self) -> None: ...


async def _stopped_within(stop_event: asyncio.Event, timeout_s: float) -> bool:
    """Wait up to `timeout_s`; True if `stop_event` was set meanwhile."""
    try:
        await asyncio.wait_for(stop_event.wait(), timeout=timeout_s)
    except asyncio.TimeoutError:
        return False
    return True


class ChildSupervisor:
    def __init__(
        self, name: str, link: SupervisedLink, *, backoff_min_s: float, backoff_max_s: float,
        on_down: Optional[OnDown] = None, stable_s: float = STABLE_S, poll_s: float = POLL_S,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.name = name
        self._link = link
        self._backoff_min_s = backoff_min_s
        self._backoff_max_s = backoff_max_s
        self._on_down = on_down
        self._stable_s = stable_s
        self._poll_s = poll_s
        self._clock = clock
        # Deaths in a row (reset by `stable_s` up), and in all.
        self.failures = 0
        self.deaths = 0
        self._up_since: Optional[float] = None
        self.last_exit_code: Optional[int] = None

    def backoff_s(self, failures: int) -> float:
        """The wait before restart number `failures` in a row (1-based)."""
        delay = self._backoff_min_s * (2 ** max(0, failures - 1))
        return min(self._backoff_max_s, delay)

    async def run(self, stop_event: asyncio.Event) -> None:
        """Watch the link until `stop_event` or until it is closed. Starts it
        first if nobody has (a no-op if they have). Never raises."""
        try:
            await self._link.start()
        except Exception:
            logger.exception("%s: start failed", self.name)
        while not stop_event.is_set() and not self._link.closed:
            try:
                reason = self._link.down_reason()
                if reason is None:
                    self._note_alive()
                    delay = None
                else:
                    delay = await self._died(reason)
            except Exception:
                logger.exception("%s: supervisor check failed", self.name)
                delay = None
            if delay is None:
                if await _stopped_within(stop_event, self._poll_s):
                    return
                continue
            if await _stopped_within(stop_event, delay) or self._link.closed:
                return
            self._link.restart_note = f"restart {self.failures} starting"
            logger.info("%s: starting a fresh child (restart %d in a row)", self.name, self.failures)
            try:
                await self._link.restart()
            except Exception:
                logger.exception("%s: restart failed", self.name)

    def _note_alive(self) -> None:
        if not self._link.available:
            return  # still coming up
        now = self._clock()
        if self._up_since is None:
            self._up_since = now
            if self._link.restart_note is not None:
                self._link.restart_note = None
                logger.info("%s: back up after restart %d", self.name, self.failures)
        elif self.failures and now - self._up_since >= self._stable_s:
            logger.info("%s: up %.0fs since its restart; the backoff starts again", self.name,
                        now - self._up_since)
            self.failures = 0

    async def _died(self, reason: str) -> float:
        """Stop what depended on the child, reap it, log the death and say how
        long to wait before the next one."""
        self._up_since = None
        self.failures += 1
        self.deaths += 1
        delay = self.backoff_s(self.failures)
        # Noted before anything is awaited, so a refusal in the meantime says
        # when the child is coming back.
        self._link.restart_note = f"restarting in {delay:g}s (restart {self.failures})"
        if self._on_down is not None:
            try:
                await self._on_down(reason)
            except Exception:
                logger.exception("%s: stopping what depended on the dead child failed", self.name)
        try:
            self.last_exit_code = await self._link.reap()
        except Exception:
            logger.exception("%s: reaping the dead child failed", self.name)
            self.last_exit_code = None
        logger.warning("%s child died: %s (exit code %s); restart %d in a row in %gs",
                       self.name, reason, self.last_exit_code, self.failures, delay)
        return delay
