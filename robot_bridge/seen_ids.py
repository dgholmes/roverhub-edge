"""The command ids this bridge has already taken, so a second delivery of one
is refused instead of run twice (command_intake.py, tracker 2-06).

Why a second delivery happens at all: commands travel at MQTT QoS 1, which is
at-least-once. A broker or client that reconnects mid-handshake sends the same
message again, and the backend's id (Command.command_id, a uuid4 per POST) is
the only thing that says it is the same command. A repeated walk is the danger.

Bounded both ways, so a bridge that runs for weeks holds a few hundred KB at
most: the newest `max_ids` ids, each for at most `max_age_s` seconds after it
was first seen. Both bounds are generous on purpose. A DRIVE keepalive at 1 Hz
is an id per second, so the count is what fills first while driving, and the
memory must still cover the types that never expire (ESTOP, RELEASE_CONTROL
...) -- for those, this is the only guard against a second run. The bridge's
MQTT session is clean (connection_manager: clean_session=True), so the broker
redelivers only within one connection; nothing replays across a bridge
restart, which is why this lives in memory and not on disk.

Time is monotonic: a clock step (NTP correcting a device that booted 37 min
slow) must not forget every id, or remember one forever.
"""
from __future__ import annotations

import threading
import time
from collections import OrderedDict
from typing import Callable, Optional

MAX_IDS = 4096
MAX_AGE_S = 30 * 60.0


class SeenIds:
    def __init__(
        self,
        max_ids: int = MAX_IDS,
        max_age_s: float = MAX_AGE_S,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        if max_ids < 1 or max_age_s <= 0:
            raise ValueError("SeenIds needs room for at least one id, for some time")
        self._max_ids = max_ids
        self._max_age_s = max_age_s
        self._monotonic = monotonic
        # id -> monotonic time first seen, oldest first.
        self._seen: "OrderedDict[str, float]" = OrderedDict()
        # paho's network thread is the only caller today; the lock keeps it
        # correct if commands ever arrive on a second thread.
        self._lock = threading.Lock()

    def __len__(self) -> int:
        with self._lock:
            return len(self._seen)

    def check_and_remember(self, command_id: str) -> Optional[float]:
        """None the first time `command_id` is offered (and it is remembered);
        on a repeat, how many seconds ago it was first seen (and it is NOT
        re-remembered, so a flood of repeats cannot keep an id alive)."""
        now = self._monotonic()
        with self._lock:
            self._forget_old(now)
            first = self._seen.get(command_id)
            if first is not None:
                return max(0.0, now - first)
            while len(self._seen) >= self._max_ids:
                self._seen.popitem(last=False)
            self._seen[command_id] = now
            return None

    def _forget_old(self, now: float) -> None:
        while self._seen:
            oldest = next(iter(self._seen.values()))
            if now - oldest <= self._max_age_s:
                return
            self._seen.popitem(last=False)
