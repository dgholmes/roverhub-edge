"""Dobot's own obstacle avoidance off while Nav2 walks, and back on after
(2026-12-08); and a slower walk with people near.

DOBOT'S AVOIDANCE. The robot has its own obstacle avoidance
(SetObstacleAvoidance; on by default, LiveOps' switch): with something close
in front it refuses to step forward. Under Nav2 that fights the planner, which
has already routed the body past the thing: on 2026-12-08 12:42 (office,
rover-jetson) Nav2 asked 0.05-0.14 m/s forward for 27 s at the dead end and the
robot stood rocking until the operator turned the avoidance off; the next walk
with it off, 13:05, was the day's best (166 s, nothing stuck). A walk with
people jumping in front of it, 13:12, showed our own layers stop the robot on
their own (nav_stack collision_monitor's footprint_approach, the speed cap,
MPPI's costmap): 0.1-0.2 s from seeing someone to the stop command, and it held
still while they stood there.

So while the supervisor is armed (a Nav2 walk: a tap goal or a mission leg)
AvoidanceHold turns Dobot's avoidance off, and turns it back on when the walk
ends -- however it ends: arrival, cancel, a refusal (E-Stop, take control,
battery, a lost pose ...). Only if it was on (or unknown) to begin with: one
already off is left off. Manual driving keeps it. A restart while it is owed
(the bridge died mid-walk) puts it back on at start: the owed flag is kept in
a file under the bridge's state directory. An operator's SET_OBSTACLE_AVOIDANCE
is their choice: the hold forgets what it owed, and leaves the setting alone
until the next walk starts. Failed calls are retried every RETRY_S.

PEOPLE NEAR (OFF by default since 2026-12-08 14:07: NAV_PEOPLE_SPEED_MPS
defaults to 0; config.py says why). What none of that can do is stop in less than the legs need:
from 0.5-0.57 m/s it took 1.0-1.2 s and 0.27-0.36 m (13:12, someone stepping
in 0.19-0.26 m ahead of the nose); from 0.38 m/s 0.12 m. So with a person seen
within PEOPLE_NEAR_M on the front camera (perception's people feed, the one
Greeter mode reads, with its distance estimate), the walk is capped at
PEOPLE_SPEED_MPS until PEOPLE_HOLD_S after the last such sighting. A person
whose distance cannot be estimated counts as near. No feed (perception off, or
detection switched off) is no slowdown -- the walk's log line says so.
"""
from __future__ import annotations

import asyncio
import logging
import time
from pathlib import Path
from typing import Awaitable, Callable, Optional, Sequence

from bridge_state import StateFileError, read_state_file, write_state_file

logger = logging.getLogger(__name__)

AVOIDANCE_FILE_NAME = "dobot_avoidance.json"
RETRY_S = 2.0
# The robot's reported setting comes from the 10 Hz state poll, so right
# after a switch it can still say the old value: for this long the hold
# trusts what it last set (a mission's next leg arms within ~1 s).
READBACK_S = 2.0

PEOPLE_SPEED_MPS = 0.3
PEOPLE_NEAR_M = 2.5
PEOPLE_HOLD_S = 2.0
# A people frame older than this is no frame (greeter.FEED_STALE_S).
PEOPLE_FRAME_MAX_AGE_S = 1.5


def avoidance_path(state_dir: str) -> Path:
    from bridge_state import default_state_dir
    directory = Path(state_dir).expanduser() if state_dir else default_state_dir()
    return directory / AVOIDANCE_FILE_NAME


class AvoidanceHold:
    """walking(True/False) from the supervisor; run() applies it."""

    def __init__(self, set_avoidance: Callable[[bool], Awaitable[None]],
                 read_avoidance: Callable[[], Optional[bool]], path: Optional[Path],
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._clock = clock
        self._last_set: Optional[bool] = None
        self._last_set_at = -float("inf")
        self._set = set_avoidance
        self._read = read_avoidance
        self._path = path
        self._walking = False
        # A staircase walked with Nav2 goals (stairs_nav2.py): off for the
        # whole staircase, across the supervisor's walking(False) between goals.
        self._pinned = False
        self._handled = False      # this walk's switch-off is done (or not needed)
        self._owed = self._load()  # it was switched off by us and must go back on
        self._wake: Optional[asyncio.Event] = None
        if self._owed:
            logger.warning("Dobot obstacle avoidance was left off by a walk before this start: "
                           "turning it back on")

    @property
    def owed(self) -> bool:
        return self._owed

    def _load(self) -> bool:
        if self._path is None:
            return False
        try:
            data = read_state_file(self._path)
        except StateFileError as exc:
            logger.error("Dobot avoidance file: %s; turning it back on to be safe", exc)
            return True
        return bool(data and data.get("restore_owed"))

    def _save(self) -> None:
        if self._path is None:
            return
        try:
            write_state_file(self._path, {"restore_owed": self._owed})
        except OSError as exc:
            logger.error("cannot save the Dobot avoidance flag to %s: %s", self._path, exc)

    def _poke(self) -> None:
        if self._wake is not None:
            self._wake.set()

    def _active(self) -> bool:
        return self._walking or self._pinned

    def walking(self, active: bool) -> None:
        """The supervisor armed (True) or ended (False) a walk. Synchronous."""
        was = self._active()
        self._walking = active
        if self._active() and not was:
            self._handled = False
        self._poke()

    def pin(self, active: bool) -> None:
        """Hold the avoidance off (True) for a whole staircase, whatever the
        supervisor says between its goals; False lets the walks decide again."""
        was = self._active()
        self._pinned = active
        if self._active() and not was:
            self._handled = False
        self._poke()

    def operator_set(self, enabled: bool) -> None:
        """An operator's SET_OBSTACLE_AVOIDANCE: theirs until the next walk."""
        if self._owed:
            logger.info("Dobot obstacle avoidance set %s by the operator: not restoring it after this walk",
                        "on" if enabled else "off")
        self._owed = False
        self._handled = True
        self._last_set, self._last_set_at = enabled, self._clock()
        self._save()

    def _current(self) -> Optional[bool]:
        if self._last_set is not None and self._clock() - self._last_set_at <= READBACK_S:
            return self._last_set
        return self._read()

    async def _switch(self, enabled: bool) -> None:
        await self._set(enabled)
        self._last_set, self._last_set_at = enabled, self._clock()

    async def step(self) -> None:
        """One reconciliation. Raises what the robot call raises."""
        if self._active() and not self._handled:
            if self._current() is False:
                self._handled = True        # already off: nothing of ours to undo
                return
            await self._switch(False)
            self._owed, self._handled = True, True
            self._save()
            logger.info("Dobot obstacle avoidance off for the Nav2 walk")
        elif not self._active() and self._owed:
            await self._switch(True)
            self._owed = False
            self._save()
            logger.info("Dobot obstacle avoidance back on: the Nav2 walk ended")

    def _pending(self) -> bool:
        return (self._active() and not self._handled) or (not self._active() and self._owed)

    async def run(self, stop: asyncio.Event) -> None:
        self._wake = asyncio.Event()
        while not stop.is_set():
            self._wake.clear()
            failed = False
            if self._pending():
                try:
                    await self.step()
                except Exception as exc:  # noqa: BLE001 -- retried; never out of the gather
                    failed = True
                    logger.warning("Dobot obstacle avoidance: could not switch it (%s); retrying in %.0f s",
                                   exc, RETRY_S)
            try:
                if failed:
                    await asyncio.wait_for(stop.wait(), RETRY_S)
                else:
                    waiter = asyncio.ensure_future(self._wake.wait())
                    stopper = asyncio.ensure_future(stop.wait())
                    try:
                        await asyncio.wait({waiter, stopper}, return_when=asyncio.FIRST_COMPLETED)
                    finally:
                        waiter.cancel()
                        stopper.cancel()
            except asyncio.TimeoutError:
                pass


class PeopleSlow:
    """cap(now) each supervisor tick: PEOPLE_SPEED_MPS while a person is
    near, or None. `distances()`: the latest people frame's per-person
    distance estimates (None for one with no estimate), or None when there
    is no fresh frame."""

    def __init__(self, distances: Callable[[], Optional[Sequence[Optional[float]]]],
                 speed_mps: float = PEOPLE_SPEED_MPS, near_m: float = PEOPLE_NEAR_M,
                 hold_s: float = PEOPLE_HOLD_S) -> None:
        self._distances = distances
        self.speed_mps = speed_mps
        self.near_m = near_m
        self.hold_s = hold_s
        self.reset()

    def reset(self) -> None:
        self._seen_at: Optional[float] = None
        self._last_at: Optional[float] = None
        self.frames = 0             # ticks with a fresh frame
        self.ticks = 0
        self.slowed_s = 0.0
        self.nearest: Optional[float] = None

    def cap(self, now: float) -> Optional[float]:
        if self.speed_mps <= 0.0:
            return None
        self.ticks += 1
        try:
            found = self._distances()
        except Exception:  # noqa: BLE001 -- a broken feed is no feed
            logger.exception("people feed read failed")
            found = None
        if found is not None:
            self.frames += 1
            near = [d for d in found if d is None or d <= self.near_m]
            if near:
                self._seen_at = now
                known = [d for d in near if d is not None]
                if known:
                    self.nearest = min(known) if self.nearest is None else min(self.nearest, min(known))
        slowing = self._seen_at is not None and now - self._seen_at <= self.hold_s
        if slowing and self._last_at is not None:
            self.slowed_s += now - self._last_at
        self._last_at = now if slowing else None
        return self.speed_mps if slowing else None

    def summary(self) -> Optional[str]:
        if self.speed_mps <= 0.0 or not self.ticks:
            return None
        if not self.frames:
            return "no people feed (perception off or detection off): not slowed for people"
        if self.slowed_s <= 0.0 and self._seen_at is None:
            return None
        near = "" if self.nearest is None else f", nearest {self.nearest:.1f} m"
        return (f"slowed to {self.speed_mps:.2f} m/s for {self.slowed_s:.1f} s with someone within "
                f"{self.near_m:.1f} m{near}")

