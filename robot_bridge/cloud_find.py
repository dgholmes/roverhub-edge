"""Find the robot on the survey's 3-D cloud when the 2-D side cannot place it.

"2D tracks, 3D finds" (operator's choice, 2026-12-10). AMCL keeps tracking
the robot exactly as before. What it cannot do is FIND it: Set position's 2-D
match and the saved-pose restore (pose_memory.py) search only near a guess,
on a slice 1.2-2.0 m above the floor, and fail when the robot was carried
while off, after "Use this map" or a survey (no saved pose), or where the
slice sees too little fixed structure -- the booth: one wall, visitors at
slice height. Whenever that happens and the map has a localisation cloud,
the bridge now has nav_stack's cloud_finder_node search the cloud, and an
answer it accepts seeds AMCL as an /initialpose, which AMCL then tracks
(nav_relay_process THE 3-D FINDER; NavLink.find).

WHEN
----
  1. After start, pose_memory cannot place the robot from its saved pose:
     the restore was published but the lidar could not confirm it
     ("restore": near the saved pose, then the whole map), or there is no
     usable saved pose at all -- none, another map, too old, cleared by a
     survey or Use this map ("no_saved_pose": the whole map).
  2. Set position whose 2-D match near the operator's drag is "unconfirmed":
     a search within PLACE_RADIUS_M of the drag only, inside the console's
     ack deadline (`place_near`, command_sender._reset_position). Never after
     a "confirmed" or "corrected" placement; when it fails too, the placement
     is reported exactly as before.
  3. The pre-walk check or the idle re-check finds the robot lost ("lost":
     near AMCL's pose, then the whole map). A local answer stands only if the
     whole map agrees, as in the cloud localiser's own lost logic: a robot
     that was carried may be outside the circle.

An answer the finder refuses (ambiguous, poor_fit, crowded, no_scan, ...) is
never applied: it is logged in plain words and the robot stays as it was --
unplaced, or at the restored pose nobody could confirm -- for Set position.

NEVER
-----
  * while a goal walks (and the child refuses one then too), while a survey
    holds the lidar, under the cloud localiser (it finds the robot itself),
    or without a finder: a map with no localisation cloud on the device is
    exactly as before, and says nothing new above DEBUG;
  * more than once per FIND_MIN_INTERVAL_S for the automatic ones (1, 3):
    each refusal doubles the wait, up to FIND_MAX_INTERVAL_S; a find that
    placed the robot, an operator placement, or the lidar vouching for the
    pose again (a placement, restore, pre-walk check or idle correction it
    matched) resets it. A wish that cannot run within PENDING_MAX_AGE_S is
    dropped. The newest wish replaces an older one;
  * an operator placement meanwhile cancels a wish, and the child drops an
    answer that arrives after any other /initialpose.

A find that placed the robot is logged at INFO in pose_memory's style --
"found the robot with the 3-D map at (x, y) facing d deg (fit f ...)" -- and
the robot counts as placed on its map (`on_found`, nav_localised). Nothing new
goes on the wire to the cloud: the robot's marker simply appears, and the log
reaches Systems > Logs.

The rules are `FindPolicy` and `CloudFinder.due`, which do no I/O; `run` is
the loop round them.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Callable, Optional

from nav_link import NavLinkError

if TYPE_CHECKING:
    from nav_link import FindResult, NavLink

logger = logging.getLogger("robot_bridge.cloud_find")

TICK_S = 1.0
# Automatic finds: at most one per this, doubling after each refusal.
FIND_MIN_INTERVAL_S = 30.0
FIND_MAX_INTERVAL_S = 600.0
# A wish that has not been able to run in this long is dropped.
PENDING_MAX_AGE_S = 300.0
# The relay child counts the finder from its own start, and the nav stack
# starts the finder beside AMCL: a wish made while none is up waits this long
# for one before it is dropped as "this map has no finder".
NO_FINDER_GRACE_S = 60.0
# An automatic find's wait for the finder: a second of lidar, loading the
# prepared map (~1 s), a local search and a whole-map one -- 11-14 s on
# rover-jetson at the booth (cloud_localiser.py) -- with room.
FIND_WAIT_S = 40.0
# Set position's: inside the console's 15 s ack deadline for RESET_POSITION
# (commandDeadline.ts), after the 2-D match (~1-3 s). A local search on the
# Jetson is ~1.5-2 s (nav_stack/localiser/README.md), plus the lidar and a
# map load.
PLACE_FIND_WAIT_S = 7.0
PLACE_RADIUS_M = 3.0

SOURCES = ("restore", "no_saved_pose", "lost")
# Verdicts (NavLink.last_localisation) that ask for a find, and those that say
# nothing about one (a placement's own refusal is reported as before; a
# restore's asks through pose_memory; the finder's own never resets it).
LOST_VERDICT_SOURCES = frozenset({"check", "idle"})

REASON_WORDS = {
    "ambiguous": "more than one place on the map fits the scan about as well",
    "poor_fit": "the scan does not fit the map anywhere it looked",
    "crowded": "most of the scan is people or things that are not on the map",
    "no_scan": "no lidar frame arrived",
    "no_map": "the survey's cloud could not be prepared (see the finder's log)",
    "no_tf": "TF has no base_link -> lidar transform yet",
    "busy": "another search was running",
    "error": "the finder failed (see its log)",
    "timeout": "no answer in time",
    "no_finder": "no 3-D finder is running for this map",
    "cloud_localiser": "the cloud localiser runs instead of AMCL",
    "goal_active": "a walk began",
    "superseded": "the robot was placed meanwhile",
}


def words(reason: Optional[str]) -> str:
    return REASON_WORDS.get(reason or "", reason or "no reason given")


@dataclass(frozen=True)
class Want:
    """A find asked for: why (SOURCES), round what (base_link's x, y, yaw in
    map, or None for the whole map alone), in words for the log, and when."""

    source: str
    hint: Optional[tuple[float, float, float]]
    why: str
    at: float


class FindPolicy:
    """The rate limit (module doc, NEVER). No I/O."""

    def __init__(self, min_interval_s: float = FIND_MIN_INTERVAL_S,
                 max_interval_s: float = FIND_MAX_INTERVAL_S) -> None:
        self._min = min_interval_s
        self._max = max_interval_s
        self.interval = min_interval_s
        self.next_at: Optional[float] = None

    def wait_left(self, now: float) -> float:
        return 0.0 if self.next_at is None else max(0.0, self.next_at - now)

    def ran(self, now: float, placed: bool) -> None:
        """An automatic find ran (answered, refused or not answered)."""
        if placed:
            self.interval = self._min
            self.next_at = now + self._min
        else:
            self.next_at = now + self.interval
            self.interval = min(self.interval * 2.0, self._max)

    def reset(self) -> None:
        self.interval = self._min
        self.next_at = None


def _hint_of(sample) -> Optional[tuple[float, float, float]]:
    if sample is None:
        return None
    return (sample.x_m, sample.y_m, sample.yaw_rad)


class CloudFinder:
    """Every rule in the module doc. `link` is the NavLink; `goal_active` and
    `survey_busy` say whether a goal walks and whether a survey holds the
    lidar; `on_found(result, source)` is told of each automatic find that
    placed the robot (never raises into here)."""

    def __init__(self, link: "NavLink", *, enabled: bool = True,
                 goal_active: Callable[[], bool] = lambda: False,
                 survey_busy: Callable[[], bool] = lambda: False,
                 on_found: Optional[Callable[["FindResult", str], None]] = None,
                 policy: Optional[FindPolicy] = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._link = link
        self.enabled = enabled
        self._goal_active = goal_active
        self._survey_busy = survey_busy
        self._on_found = on_found
        self.policy = policy if policy is not None else FindPolicy()
        self._clock = clock
        self.pending: Optional[Want] = None
        self._verdict_seen = link.last_localisation.captured_at if link.last_localisation else None
        self._placements_seen = link.placements
        self.finds = 0
        self.placed = 0
        self._said: set[str] = set()

    # -- asking ----------------------------------------------------------------

    def want(self, source: str, hint: Optional[tuple[float, float, float]], why: str,
             now: Optional[float] = None) -> None:
        """Ask for an automatic find (module doc, WHEN 1 and 3). Never raises."""
        if not self.enabled or source not in SOURCES:
            return
        now = self._clock() if now is None else now
        self.pending = Want(source, hint, why, now)
        self._said.clear()
        logger.debug("3-D find wanted (%s): %s", source, why)

    def _blocked(self, *, automatic: bool) -> Optional[str]:
        """Why no find may start now, or None. "no_finder" only once the
        child has said there is none: before it has said, a wish waits."""
        link = self._link
        if not self.enabled:
            return "off"
        if not link.available:
            return "nav relay down"
        if link.localiser_mode == "cloud":
            return "cloud_localiser"
        if link.finder_available is False:
            return "no_finder"
        if link.finder_available is None:
            return "finder unknown"
        if self._goal_active():
            return "goal_active"
        if self._survey_busy():
            return "a survey holds the lidar"
        if automatic and self.policy.wait_left(self._clock()) > 0:
            return "rate limit"
        return None

    def due(self, now: Optional[float] = None) -> Optional[Want]:
        """The wish to run now, taken off `pending`, or None. Reads the
        lidar's latest verdict and the operator placements first (WHEN 3,
        NEVER). No I/O."""
        now = self._clock() if now is None else now
        link = self._link
        if link.placements != self._placements_seen:
            self._placements_seen = link.placements
            if self.pending is not None:
                logger.info("not finding the robot with the 3-D map: somebody set its position")
            self.pending = None
            self.policy.reset()
        verdict = link.last_localisation
        if verdict is not None and verdict.captured_at != self._verdict_seen:
            self._verdict_seen = verdict.captured_at
            if verdict.good:
                if verdict.source != "find":
                    self.pending = None
                    self.policy.reset()
            elif verdict.source in LOST_VERDICT_SOURCES:
                self.want("lost", _hint_of(link.last_pose), verdict.what, now)
        want = self.pending
        if want is None:
            return None
        if now - want.at > PENDING_MAX_AGE_S:
            self.pending = None
            logger.info("not finding the robot with the 3-D map after all (%s): it could not run for %g s",
                        want.why, PENDING_MAX_AGE_S)
            return None
        why = self._blocked(automatic=True)
        if why == "no_finder" and now - want.at < NO_FINDER_GRACE_S:
            why = "no finder yet"
        if why == "no_finder" or why == "cloud_localiser":
            # A map with no cloud on this device, or a stack that finds the
            # robot itself: exactly as before, nothing to say above DEBUG.
            self.pending = None
            logger.debug("no 3-D find (%s): %s", want.why, why)
            return None
        if why is not None:
            if why not in self._said:
                self._said.add(why)
                logger.debug("3-D find (%s) waits: %s", want.why, why)
            return None
        self.pending = None
        return want

    # -- finding ---------------------------------------------------------------

    async def run_want(self, want: Want) -> Optional["FindResult"]:
        """Run one automatic find and log it. Never raises."""
        self.finds += 1
        whole = want.hint is not None
        try:
            result = await self._link.find(want.hint, whole_map=whole, wait_s=FIND_WAIT_S)
        except NavLinkError as exc:
            self.policy.ran(self._clock(), placed=False)
            logger.warning("could not ask the 3-D map to find the robot (%s): %s", want.why, exc)
            return None
        self.policy.ran(self._clock(), placed=result is not None and result.placed)
        self._log(result, want.why, unplaced_note=(
            "it stays at the restored position the lidar could not confirm" if want.source == "restore"
            else "it stays unplaced"))
        if result is not None and result.placed:
            self.placed += 1
            if self._on_found is not None:
                try:
                    self._on_found(result, want.source)
                except Exception:  # noqa: BLE001 -- telling must never break the finder
                    logger.exception("telling that the 3-D map found the robot failed")
        return result

    async def place_near(self, x: float, y: float, yaw: float,
                         wait_s: float = PLACE_FIND_WAIT_S) -> Optional["FindResult"]:
        """Set position the 2-D match could not confirm (WHEN 2): a search
        within PLACE_RADIUS_M of the operator's pose only, inside the console's
        deadline. Returns the answer (placed or not), or None when none was
        asked for or came. Not rate limited: an operator asked. `wait_s`
        is capped at PLACE_FIND_WAIT_S; the answer may take RESEED_SETTLE_S
        more. Never raises."""
        if self._blocked(automatic=False) is not None:
            return None
        self.finds += 1
        try:
            result = await self._link.find((x, y, yaw), radius_m=PLACE_RADIUS_M, whole_map=False,
                                           wait_s=min(wait_s, PLACE_FIND_WAIT_S))
        except NavLinkError as exc:
            logger.warning("could not ask the 3-D map to confirm Set position: %s", exc)
            return None
        self._log(result, "Set position: the 2-D scan could not confirm it",
                  unplaced_note="placed where the operator said, unconfirmed, as before")
        if result is not None and result.placed:
            self.placed += 1
        return result

    def _log(self, result: Optional["FindResult"], why: str, unplaced_note: str) -> None:
        if result is None:
            logger.warning("the 3-D map did not answer in time (%s) -- %s; set its position by hand if needed",
                           why, unplaced_note)
            return

        def num(value, fmt="{:.2f}"):
            return "?" if value is None else fmt.format(value)
        where = "?" if result.pose is None else "({:.2f}, {:.2f}) facing {:.1f} deg".format(
            result.pose[0], result.pose[1], math.degrees(result.pose[2]))
        detail = "fit {}, rival ratio {}, {}, {} s".format(
            num(result.fit), num(result.rival_ratio), result.searched.replace("+", " then "),
            num(result.seconds, "{:.1f}"))
        if result.whole_map is not None:
            detail += ", whole map " + result.whole_map
        if result.outcome == "placed":
            logger.info("found the robot with the 3-D map at %s (%s) -- %s%s", where, detail, why,
                        "" if result.settled else "; AMCL has not shown it yet")
        elif result.outcome == "refused":
            logger.warning("the 3-D map could not find the robot: %s (%s) -- %s; %s. Set its position by hand",
                           words(result.reason), detail, why, unplaced_note)
        elif result.outcome == "dropped":
            logger.info("the 3-D map found the robot at %s but it was not applied: %s (%s)", where,
                        words(result.reason), why)
        elif result.reason == "timeout":
            logger.warning("the 3-D map did not answer in time (%s) -- %s", why, unplaced_note)
        else:
            logger.debug("no 3-D find (%s): %s", why, words(result.reason))

    # -- the loop ----------------------------------------------------------------

    async def tick(self, now: Optional[float] = None) -> Optional["FindResult"]:
        want = self.due(now)
        if want is None:
            return None
        return await self.run_want(want)

    async def run(self, stop: asyncio.Event) -> None:
        """`tick` every TICK_S until `stop`. A fault in a tick is logged once
        and the loop carries on: it must never take the bridge's gather down."""
        failed = False
        while not stop.is_set():
            try:
                await self.tick()
            except Exception:  # noqa: BLE001
                if not failed:
                    failed = True
                    logger.exception("the 3-D finder failed a tick")
            try:
                await asyncio.wait_for(stop.wait(), timeout=TICK_S)
            except asyncio.TimeoutError:
                pass


def build_cloud_finder(config, link: Optional["NavLink"], goal_active: Callable[[], bool],
                       survey_busy: Callable[[], bool],
                       on_found: Optional[Callable[["FindResult", str], None]] = None) -> Optional[CloudFinder]:
    """CloudFinder over the relay link, or None with nav off or
    NAV_CLOUD_FIND=false."""
    if link is None or not getattr(config, "nav_cloud_find", True):
        return None
    return CloudFinder(link, goal_active=goal_active, survey_busy=survey_busy, on_found=on_found)
