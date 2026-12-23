"""Doors on a mission leg (door prompts, schema 0.0.43): pure geometry and the
wait's timeline. No I/O; NavGoalController (nav_goals.py DOOR PROMPTS) does
the asking, holding and speaking.

WHY. At the next sites (offices, labs) a mission leg runs into closed doors.
The robot cannot open one, but people nearby can: so it holds short of a door
drawn on the map, asks for it to be opened, waits, and thanks them once it is
through (docs/superpowers/specs/2026-12-08-door-prompts-design.md §6).

THE DOORS come with the run (START_MISSION `doors`, the run's map's
maps.MapDoor list as {"door_id", "label", "floor", "polygon"}), never with the
map files, so a door edit needs no re-sync and no hash change. `parse_doors`
is strict: one bad door drops them all, and logs why -- doors are a courtesy,
so a bad list never refuses the run.

ON THE LEG. `doors_on_route` finds the doors a leg's STATIC plan crosses (A*
on the planning grid with no live obstacles, from the relay's route_options
with `static`), in order along it. Nav2's own plan cannot be used: its global
costmap keeps obstacle marks, so a door seen shut goes round from the first
plan and would never be "on the leg". `DoorWatch` then answers, tick by tick,
which door is due (within DOOR_LOOKAHEAD_M along the plan, or in a straight
line), whether Nav2 has planned round one (`detour`: its plan misses the door
and is DOOR_DETOUR_M longer than the static one), which door a stuck spot is
at (`near_stuck`, DOOR_NEAR_M, the backstop), and whether the robot has got
through one (`passed`: inside it, then out on the far side).

THE WAIT (`DoorWait`, §6.2): ask at once, ask again at DOOR_REASK_S, give up at
DOOR_WAIT_S; DOOR_CLEAR_READS "clear" doorway answers in a row resume. An
"unknown" answer (no fresh local costmap) counts as clear: the robot walks on,
and the stuck detector -- the backstop -- catches a real block.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from nav_stuck import remaining_length

logger = logging.getLogger("robot_bridge.nav_doors")

Point = Tuple[float, float]

# shared.schemas.robot_state NAV_DOOR_* / the spec's numbers. The bridge's
# NAV_DOOR_* settings override the first three that have one.
DOOR_WAIT_S = 45.0
DOOR_REASK_S = 20.0
DOOR_CLEAR_READS = 2
DOOR_LOOKAHEAD_M = 1.5
DOOR_DETOUR_M = 3.0
DOOR_NEAR_M = 0.6
DOOR_THANKS_PROGRESS_M = 1.0
DOOR_THANKS_WINDOW_S = 30.0
EXCUSE_ME_MIN_GAP_S = 30.0
# "Excuse me" is for a person: said only with one seen this near (or too near
# for a distance). On 2026-12-23 every stuck goal said it, to an empty room.
EXCUSE_ME_PERSON_M = 3.0
# How often a doorway is asked about, approaching or waiting.
DOORWAY_POLL_S = 1.0
# maps.DOOR_MAX_AREA_M2: a bigger polygon is a room, not a doorway.
DOOR_MAX_AREA_M2 = 12.0
MAX_DOORS = 200
MAX_DOOR_POINTS = 64
# Crossings are found by sampling the route this finely.
_SAMPLE_M = 0.05


@dataclass(frozen=True)
class Door:
    door_id: str
    label: str
    floor: int
    polygon: Tuple[Point, ...]


@dataclass(frozen=True)
class DoorCrossing:
    """A door the static plan walks through: entering it `along_m` from the
    plan's start, leaving it at `exit_m`."""

    door: Door
    along_m: float
    exit_m: float


def _area(points: Sequence[Point]) -> float:
    n = len(points)
    return abs(sum(points[i][0] * points[(i + 1) % n][1] - points[(i + 1) % n][0] * points[i][1]
                   for i in range(n))) / 2.0


def _number(value) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _door(raw) -> Tuple[Optional[Door], str]:
    if not isinstance(raw, dict):
        return None, "a door is not an object"
    door_id = raw.get("door_id")
    if not isinstance(door_id, str) or not door_id or len(door_id) > 64:
        return None, f"bad door_id {door_id!r}"
    label = raw.get("label", "")
    if not isinstance(label, str):
        return None, f"door {door_id}: label is not text"
    floor = raw.get("floor", 0)
    if isinstance(floor, bool) or not isinstance(floor, int) or floor < 0:
        return None, f"door {door_id}: bad floor {floor!r}"
    polygon = raw.get("polygon")
    if not isinstance(polygon, list) or not 3 <= len(polygon) <= MAX_DOOR_POINTS:
        return None, f"door {door_id}: a polygon needs 3..{MAX_DOOR_POINTS} points"
    points = []
    for p in polygon:
        if not isinstance(p, (list, tuple)) or len(p) != 2:
            return None, f"door {door_id}: a point is not [x, y]"
        x, y = _number(p[0]), _number(p[1])
        if x is None or y is None:
            return None, f"door {door_id}: a point is not finite"
        points.append((x, y))
    area = _area(points)
    if area <= 1e-6:
        return None, f"door {door_id}: the polygon encloses no area"
    if area > DOOR_MAX_AREA_M2:
        return None, f"door {door_id}: {area:.1f} m² is a room, not a doorway"
    return Door(door_id, label.strip()[:80] or "the door", floor, tuple(points)), ""


def load_door_schema():
    """shared.schemas.robot_state when it has NavDoorWait (0.0.43), else None:
    a device whose shared/ is older keeps door prompts off and walks as today
    (the nav_stuck.load_stuck_schema pattern)."""
    try:
        from shared.schemas import robot_state
    except ImportError:
        return None
    if getattr(robot_state, "NavDoorWait", None) is None:
        return None
    if "door_wait" not in getattr(getattr(robot_state, "NavGoalStatus", None), "model_fields", {}):
        return None
    return robot_state


def parse_doors(raw, floor: Optional[int] = None) -> Tuple[Door, ...]:
    """START_MISSION's `doors`, strictly: any bad door drops them all (and is
    logged), as does a duplicate id. Missing is no doors. With `floor` (the
    floor "Use this map" chose), only that floor's doors."""
    if raw is None:
        return ()
    if not isinstance(raw, list) or len(raw) > MAX_DOORS:
        logger.warning("the run's doors are not a list of at most %d; door prompts are off for this run",
                       MAX_DOORS)
        return ()
    doors: List[Door] = []
    seen = set()
    for item in raw:
        door, why = _door(item)
        if door is None:
            logger.warning("the run's doors are dropped (%s); door prompts are off for this run", why)
            return ()
        if door.door_id in seen:
            logger.warning("the run's doors are dropped (door %s twice); door prompts are off for this run",
                           door.door_id)
            return ()
        seen.add(door.door_id)
        doors.append(door)
    if floor is not None:
        doors = [d for d in doors if d.floor == floor]
    return tuple(doors)


def inside(p: Point, polygon: Sequence[Point]) -> bool:
    """Ray casting; a point on an edge may land either way."""
    x, y = p
    hit = False
    n = len(polygon)
    for i in range(n):
        (x1, y1), (x2, y2) = polygon[i], polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                hit = not hit
    return hit


def _segment_distance(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    seg = dx * dx + dy * dy
    u = 0.0 if seg == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg))
    return math.hypot(a[0] + u * dx - p[0], a[1] + u * dy - p[1])


def distance_to(p: Point, polygon: Sequence[Point]) -> float:
    """0 inside, else the distance to the nearest edge."""
    if inside(p, polygon):
        return 0.0
    n = len(polygon)
    return min(_segment_distance(p, polygon[i], polygon[(i + 1) % n]) for i in range(n))


def _samples(points: Sequence[Point]) -> List[Tuple[float, Point]]:
    """(along, point) every _SAMPLE_M along the polyline, ends included."""
    out: List[Tuple[float, Point]] = []
    along = 0.0
    for a, b in zip(points, points[1:], strict=False):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(length / _SAMPLE_M)))
        for k in range(n):
            f = k / n
            out.append((along + f * length, (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))))
        along += length
    if points:
        out.append((along, (float(points[-1][0]), float(points[-1][1]))))
    return out


def crosses(points: Sequence[Point], polygon: Sequence[Point]) -> bool:
    return any(inside(p, polygon) for _, p in _samples(points))


def path_length(points: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:], strict=False))


def doors_on_route(points: Sequence[Point], doors: Sequence[Door]) -> List[DoorCrossing]:
    """Every door the route walks through, in order along it."""
    if len(points) < 2:
        return []
    samples = _samples(points)
    out = []
    for door in doors:
        entry = exit_ = None
        for along, p in samples:
            if inside(p, door.polygon):
                if entry is None:
                    entry = along
            elif entry is not None:
                exit_ = along
                break
        if entry is not None:
            out.append(DoorCrossing(door, entry, exit_ if exit_ is not None else samples[-1][0]))
    out.sort(key=lambda c: c.along_m)
    return out


def _along(points: Sequence[Point], p: Point) -> Optional[float]:
    """How far along the polyline the point on it nearest `p` is."""
    if len(points) < 2:
        return None
    total = path_length(points)
    left = remaining_length(points, p)
    return None if left is None else total - left


class DoorWatch:
    """One leg's doors (the module doc): plan() once with the static route,
    then ask each tick."""

    def __init__(self, doors: Sequence[Door], *, lookahead_m: float = DOOR_LOOKAHEAD_M,
                 near_m: float = DOOR_NEAR_M, detour_m: float = DOOR_DETOUR_M) -> None:
        self.doors: Tuple[Door, ...] = tuple(doors)
        self.lookahead_m = lookahead_m
        self.near_m = near_m
        self.detour_m = detour_m
        self.route: Tuple[Point, ...] = ()
        self.static_len: Optional[float] = None
        self.crossings: List[DoorCrossing] = []
        self.planned = False
        self._waited: set = set()
        self._was_inside: Dict[str, bool] = {}

    def plan(self, static_route: Optional[Sequence[Point]]) -> None:
        self.planned = True
        if not static_route or len(static_route) < 2:
            self.route, self.static_len, self.crossings = (), None, []
            return
        self.route = tuple((float(x), float(y)) for x, y in static_route)
        self.static_len = path_length(self.route)
        self.crossings = doors_on_route(self.route, self.doors)

    def crossing(self, door: Door) -> Optional[DoorCrossing]:
        return next((c for c in self.crossings if c.door == door), None)

    def remaining(self, robot: Optional[Point]) -> Optional[float]:
        """What is left of the static plan from the robot."""
        if robot is None or len(self.route) < 2:
            return None
        return remaining_length(self.route, robot)

    def waited(self, door: Door) -> bool:
        return door.door_id in self._waited

    def mark_waited(self, door: Door) -> None:
        self._waited.add(door.door_id)

    def next_due(self, robot: Optional[Point]) -> Optional[Door]:
        """The first door on the plan, not yet waited at or walked past, that
        the robot is within the lookahead of: along the plan, or in a straight
        line (the route may curve, or Nav2 swing wide of it)."""
        if robot is None or not self.crossings:
            return None
        along = _along(self.route, robot)
        if along is None:
            return None
        for c in self.crossings:
            if self.waited(c.door) or along > c.exit_m:
                continue
            if c.along_m - along <= self.lookahead_m or distance_to(robot, c.door.polygon) <= self.lookahead_m:
                return c.door
            return None  # the next door on the plan is not near yet
        return None

    def first_ahead(self, robot: Optional[Point]) -> Optional[Door]:
        """The first door on the plan not yet waited at or walked past."""
        along = _along(self.route, robot) if robot is not None else 0.0
        for c in self.crossings:
            if not self.waited(c.door) and (along is None or along <= c.exit_m):
                return c.door
        return None

    def detour(self, nav_plan: Sequence[Point], nav_plan_len: Optional[float], door: Door,
               static_len: Optional[float] = None) -> bool:
        """Nav2's plan misses `door` and is more than detour_m longer than the
        static plan (or `static_len`, what is left of it from where Nav2's
        plan starts): it has gone round a door it could not pass."""
        static_len = self.static_len if static_len is None else static_len
        if static_len is None or not nav_plan or len(nav_plan) < 2:
            return False
        length = nav_plan_len if nav_plan_len is not None else path_length(nav_plan)
        if length <= static_len + self.detour_m:
            return False
        return not crosses(nav_plan, door.polygon)

    def near_stuck(self, stuck_at: Optional[Point], include_waited: bool = False) -> Optional[Door]:
        """The door (on the plan, or any door without one) within near_m of
        the stuck spot that has not had its wait yet (or any, with
        `include_waited`)."""
        if stuck_at is None:
            return None
        pool = [c.door for c in self.crossings] if self.crossings else list(self.doors)
        best = None
        for door in pool:
            if self.waited(door) and not include_waited:
                continue
            d = distance_to(stuck_at, door.polygon)
            if d <= self.near_m and (best is None or d < best[0]):
                best = (d, door)
        return None if best is None else best[1]

    def passed(self, robot: Optional[Point], door: Door) -> bool:
        """True once the robot has been inside the door and then left it on
        the far side (further along the plan than the door's middle; without a
        plan, any side). Stateful: call it each tick."""
        if robot is None:
            return False
        now_inside = inside(robot, door.polygon)
        was = self._was_inside.get(door.door_id, False)
        if now_inside:
            self._was_inside[door.door_id] = True
            return False
        if not was:
            return False
        c = self.crossing(door)
        along = _along(self.route, robot)
        if c is None or along is None:
            return True
        if along > (c.along_m + c.exit_m) / 2.0:
            return True
        self._was_inside[door.door_id] = False  # back out the near side
        return False


class DoorWait:
    """The wait's timeline (§6.2). tick(now, doorway) with each new doorway
    answer ("clear" | "blocked" | "unknown"), or None when there is none new;
    returns "ask", "reask", "resume", "give_up" or None."""

    def __init__(self, started: float, *, wait_s: float = DOOR_WAIT_S, reask_s: float = DOOR_REASK_S,
                 clear_reads: int = DOOR_CLEAR_READS) -> None:
        self.started = started
        self.wait_s = wait_s
        self.reask_s = reask_s
        self.clear_reads = max(1, int(clear_reads))
        self.asks = 0
        self.clear_run = 0
        self.over = False

    def tick(self, now: float, doorway: Optional[str]) -> Optional[str]:
        if self.over:
            return None
        if self.asks == 0:
            self.asks = 1
            return "ask"
        if doorway is not None:
            # Only "clear" counts. "unknown" (no live costmap, a slow relay)
            # neither counts nor breaks the run: a wait never ends on a guess.
            # On the approach, unknown still walks on (nav_goals._watch_doors).
            if doorway == "clear":
                self.clear_run += 1
            elif doorway == "blocked":
                self.clear_run = 0
            if self.clear_run >= self.clear_reads:
                self.over = True
                return "resume"
        elapsed = now - self.started + 1e-6   # a tick that lands on the mark counts
        if elapsed >= self.wait_s:
            self.over = True
            return "give_up"
        if self.asks < 2 and 0 < self.reask_s <= elapsed:
            self.asks = 2
            return "reask"
        return None


__all__ = [
    "DOOR_CLEAR_READS", "DOOR_DETOUR_M", "DOOR_LOOKAHEAD_M", "DOOR_NEAR_M", "DOOR_REASK_S",
    "DOOR_THANKS_PROGRESS_M", "DOOR_THANKS_WINDOW_S", "DOOR_WAIT_S", "DOORWAY_POLL_S", "Door",
    "DoorCrossing", "DoorWait", "DoorWatch", "EXCUSE_ME_MIN_GAP_S", "crosses", "distance_to",
    "doors_on_route", "inside", "load_door_schema", "parse_doors", "path_length",
]
