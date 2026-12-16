"""The map's no-go zones and site boundary, enforced on the bridge.

WHY
---
The lidar cannot see a drop -- stairs going down, a ledge, a loading bay -- so
a no-go zone drawn on the map is the only protection there. The offline map
tool burns the zones into the planner's grid, but that is Nav2's view, and
Nav2 is not the safety authority: the bridge is. So the tool also writes
`zones.json` beside the grid, and the bridge loads it here and refuses to start
a goal into a zone (command_sender, NAV_GOTO) or to keep walking with the robot
in one (nav_supervisor.may_drive), whatever Nav2 thinks.

THE FILE (untrusted: written by another program, read at startup)
--------
    {"version": 1, "map_id": "<id> | null",
     "zones": [{"zone_id": "...", "kind": "no_go" | "geofence" | "stairs",
                "label": "...", "polygon": [[x, y], ...],
                "floor": n,                                    # 0.0.45, absent = 0
                "stairs": {"bottom_xy_m": [x, y], "top_xy_m": [x, y],     # stairs only
                           "length_m": n | null, "lower_floor": n | null,
                           "upper_floor": n | null}}]}

Polygons are in map-frame metres, >= 3 points, open or closed, either winding,
possibly concave. An empty `zones` list means the map has no zones. Loading is
strict and all-or-nothing: one bad zone refuses the whole file, because a file
that loads partly could drop exactly the zone that matters.

FLOORS (0.0.45, multi-floor maps). A device holds every floor of its map
(map_sync.py), and zones.json carries every floor's zones, each naming its
`floor` (absent: floor 0, so every file written before floors reads as it
did). The gate loads them all and enforces only the ACTIVE floor's: a zone
drawn on floor 1 is in floor 1's frame, and must never refuse a point on
floor 0. SET_FLOOR (floor_switch.py) moves the active floor with
`set_floor`, without reading the file again; `reload` keeps the floor it
had unless told another. `stairs_zone` and `staircase` look an id up on
every floor: a Stairs step names a flight that joins two floors. A zone id
used twice, on any floors, refuses the whole file.

The staircases (0.0.45, SiteMap.staircases) are a second file beside it,
staircases.json ({"version": 1, "map_id", "staircases": [...]}), each entry
the backend's Staircase as JSON. Read at every load; no file is no
staircases. A file that cannot be used never refuses a point -- a staircase
is only ever walked by a Stairs step, which then finds none and refuses --
and says why in `staircases_problem`.

A `stairs` zone (schema 0.0.21) is a flight of stairs: for walking it is a
no-go zone with its own reason, because only a Stairs mission step may cross
it (stairs_step.py), and that step reads the flight's landings from here --
this file, not anything a command carries, is the bridge's word on where a
staircase is. A bridge older than this refuses the whole file on a stairs zone
(unknown kind), which fails closed.

THE RULES (every tie goes to the conservative side)
---------
  * a no-go zone refuses a point inside it, on its edge, or within the margin
    of its edge; so does a stairs zone, with its own reason ("in_stairs_zone");
  * if there is any geofence, a point must be inside one AND at least the
    margin from that one's edge; on the edge is outside;
  * a point that is not a finite number is refused.
The margin (NAV_ZONE_MARGIN_M, default 0.4 m) is there because the body reaches
0.37 m from its centre, and the position is the centre.

NavZoneGate is what the rest of the bridge holds. It is built once and never
raises; if anything about the file is wrong -- not configured, unreadable,
invalid, for another map -- it refuses every point with the reason, the same
fail-closed shape as an empty NAV_MAP_ID. No ROS, no SDK; the only I/O is the
loader reading the file.
"""
from __future__ import annotations

import dataclasses
import json
import logging
import math
from dataclasses import dataclass
from typing import Optional

logger = logging.getLogger("robot_bridge.nav_zones")

ZONES_FILE_VERSION = 1
NO_GO = "no_go"
GEOFENCE = "geofence"
STAIRS = "stairs"
ZONE_KINDS = (NO_GO, GEOFENCE, STAIRS)
# A polygon smaller than this (m^2) is a line or a point: it encloses nothing,
# and a zone that encloses nothing is a mistake in the file, not a zone.
MIN_AREA_M2 = 1e-6
# A flight's landings closer than this are a slipped click; a length above the
# max a typo. Same numbers as shared/schemas/maps.py (not imported: this module
# reads only its file, and a device's shared/ may lag the bridge).
STAIRS_MIN_RUN_M = 0.3
STAIRS_MAX_LENGTH_M = 30.0
# 0.0.59, short flights a route leg crosses (split levels): the same numbers
# as shared/schemas/maps.py StairsGeometry.crossing_problem, mirrored for the
# same reason (tests/test_step_crossings.py pins the two together).
SHORT_FLIGHT_MAX_RISE_M = 2.5
SHORT_FLIGHT_MAX_LISTED_RISE_M = 6.0
STAIRS_MAX_RISER_M = 0.22
STAIRS_MAX_PITCH_DEG = 35.0
STAIRS_MAX_STEPS_PER_FLIGHT = 20
STAIRS_MAX_LISTED_STEPS = 60
# Why a flight may not be crossed (shared CrossingProblem). Not leg reasons:
# they never end a walk, they keep a zone a no-go.
CROSSING_NOT_ENABLED = "not_enabled"
CROSSING_BETWEEN_FLOORS = "between_floors"
CROSSING_RISE_UNKNOWN = "rise_unknown"
CROSSING_RISE_TOO_HIGH = "rise_too_high"
CROSSING_TOO_STEEP = "too_steep"
CROSSING_RISER_TOO_HIGH = "riser_too_high"
CROSSING_TOO_MANY_STEPS = "too_many_steps"

Point = tuple[float, float]


class NavZonesError(ValueError):
    """The zones file is not one the bridge can trust; the text says why."""


def _finite(value) -> bool:
    # bool is an int subclass; true/false where a coordinate belongs is a bug.
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float
        return False


# --- geometry ------------------------------------------------------------------


def point_in_polygon(x: float, y: float, polygon: tuple[Point, ...]) -> bool:
    """Even-odd ray casting: whether (x, y) is inside `polygon` (open ring,
    either winding, concave allowed).

    A point exactly on an edge may come out either way; callers that care
    decide the edge with boundary_distance() instead. Each edge counts on the
    half-open interval [low y, high y), so a ray through a vertex is counted
    once, not twice.
    """
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def segment_distance(px: float, py: float, a: Point, b: Point) -> float:
    """Distance from (px, py) to the segment a-b (a point, if a == b)."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def boundary_distance(x: float, y: float, polygon: tuple[Point, ...]) -> float:
    """Distance from (x, y) to the polygon's outline, closing edge included."""
    n = len(polygon)
    return min(segment_distance(x, y, polygon[i], polygon[(i + 1) % n]) for i in range(n))


def polygon_area(polygon: tuple[Point, ...]) -> float:
    """The enclosed area (shoelace), positive for either winding."""
    n = len(polygon)
    twice = sum(polygon[i][0] * polygon[(i + 1) % n][1] - polygon[(i + 1) % n][0] * polygon[i][1]
                for i in range(n))
    return abs(twice) / 2.0


# --- zones ---------------------------------------------------------------------


@dataclass(frozen=True)
class StairsLandings:
    """A stairs zone's flight: where a Stairs step starts and how far it walks.
    Map frame, metres; the landings lie outside the zone's polygon."""

    bottom: Point
    top: Point
    # Tape-measured, or None to use the landings' distance (walk_length_m).
    length_m: Optional[float]
    lower_floor: Optional[int]
    upper_floor: Optional[int]
    # 0.0.59: a route leg may cross it (crossing_problem() None). Defaults, so
    # every caller that builds landings without them gets a plain flight.
    nav_crossing: bool = False
    rise_m: Optional[float] = None
    steps: Optional[int] = None

    def crossing_problem(self) -> Optional[str]:
        """shared StairsGeometry.crossing_problem, mirrored: why a route leg
        may NOT cross this flight, or None."""
        if not self.nav_crossing:
            return CROSSING_NOT_ENABLED
        if (self.lower_floor is not None and self.upper_floor is not None
                and self.lower_floor != self.upper_floor):
            return CROSSING_BETWEEN_FLOORS
        if self.rise_m is None:
            return CROSSING_RISE_UNKNOWN
        if self.rise_m > SHORT_FLIGHT_MAX_RISE_M:
            return CROSSING_RISE_TOO_HIGH
        if math.degrees(math.atan2(self.rise_m, self.walk_length_m)) > STAIRS_MAX_PITCH_DEG:
            return CROSSING_TOO_STEEP
        if self.steps is not None and self.rise_m / self.steps > STAIRS_MAX_RISER_M:
            return CROSSING_RISER_TOO_HIGH
        if self.steps is not None and self.steps > STAIRS_MAX_STEPS_PER_FLIGHT:
            return CROSSING_TOO_MANY_STEPS
        return None

    @property
    def run_m(self) -> float:
        return math.hypot(self.top[0] - self.bottom[0], self.top[1] - self.bottom[1])

    @property
    def walk_length_m(self) -> float:
        return self.length_m if self.length_m is not None else self.run_m

    @property
    def ascent_heading_rad(self) -> float:
        """Bottom -> top, anticlockwise from map +x (RobotPosition's convention)."""
        return math.atan2(self.top[1] - self.bottom[1], self.top[0] - self.bottom[0])


@dataclass(frozen=True)
class Zone:
    zone_id: str
    kind: str  # NO_GO, GEOFENCE or STAIRS
    label: Optional[str]
    polygon: tuple[Point, ...]
    # STAIRS only.
    stairs: Optional[StairsLandings] = None
    # The floor whose frame the polygon is in (0.0.45; absent in the file: 0).
    floor: int = 0

    @property
    def name(self) -> str:
        """What the operator is told: the label, or the id when it has none."""
        return self.label or self.zone_id

    @property
    def crossable(self) -> bool:
        """A stairs zone a route leg may cross (0.0.59, split levels)."""
        return self.kind == STAIRS and self.stairs is not None and self.stairs.crossing_problem() is None


def _excludes(zone: Zone, x: float, y: float, margin_m: float) -> bool:
    # Distance first: on the edge, or within the margin, is in.
    return boundary_distance(x, y, zone.polygon) <= margin_m or point_in_polygon(x, y, zone.polygon)


@dataclass(frozen=True)
class ZoneSet:
    map_id: Optional[str]
    no_go: tuple[Zone, ...]
    geofences: tuple[Zone, ...]
    # 0.0.21. A default, so a set built without stairs (every older caller) has none.
    stairs: tuple[Zone, ...] = ()

    def violation(self, x, y, margin_m: float) -> Optional[str]:
        """None if (x, y) is allowed, else why not: "position_not_finite",
        "in_no_go_zone: <name>" (first in file order), "in_stairs_zone:
        <name>" or "outside_geofence"."""
        if not (_finite(margin_m) and margin_m >= 0):
            raise ValueError(f"zone margin must be a finite number >= 0, got {margin_m!r}")
        if not (_finite(x) and _finite(y)):
            return "position_not_finite"
        for zone in self.no_go:
            if _excludes(zone, x, y, margin_m):
                return f"in_no_go_zone: {zone.name}"
        for zone in self.stairs:
            # Walked onto only by a Stairs step, never by a goal or a drive.
            if _excludes(zone, x, y, margin_m):
                return f"in_stairs_zone: {zone.name}"
        if self.geofences and not any(self._well_inside(zone, x, y, margin_m) for zone in self.geofences):
            return "outside_geofence"
        return None

    def stairs_zone(self, zone_id: str) -> Optional[Zone]:
        """The stairs zone with this id, or None (unknown, or another kind)."""
        return next((zone for zone in self.stairs if zone.zone_id == zone_id
                     and zone.kind == STAIRS and zone.stairs is not None), None)

    def crossings(self) -> tuple[Zone, ...]:
        """The stairs zones a route leg may cross (0.0.59), in file order."""
        return tuple(zone for zone in self.stairs if zone.crossable)

    @property
    def floors(self) -> tuple[int, ...]:
        """The floors that have at least one zone, ascending."""
        return tuple(sorted({zone.floor for zone in (*self.no_go, *self.geofences, *self.stairs)}))

    def on_floor(self, floor: int) -> "ZoneSet":
        """Only floor `floor`'s zones (FLOORS): what the gate enforces."""
        return ZoneSet(
            map_id=self.map_id,
            no_go=tuple(z for z in self.no_go if z.floor == floor),
            geofences=tuple(z for z in self.geofences if z.floor == floor),
            stairs=tuple(z for z in self.stairs if z.floor == floor),
        )

    @staticmethod
    def _well_inside(zone: Zone, x: float, y: float, margin_m: float) -> bool:
        # On the edge (distance 0) is outside, whatever the ray cast says.
        distance = boundary_distance(x, y, zone.polygon)
        return distance > 0.0 and distance >= margin_m and point_in_polygon(x, y, zone.polygon)


# --- loading -------------------------------------------------------------------


def _zone_name(index: int, raw) -> str:
    zone_id = raw.get("zone_id") if isinstance(raw, dict) else None
    if isinstance(zone_id, str) and zone_id:
        return f"zone {zone_id!r} (#{index})"
    return f"zone #{index}"


def _parse_zone(index: int, raw) -> Zone:
    where = _zone_name(index, raw)
    if not isinstance(raw, dict):
        raise NavZonesError(f"{where}: not an object")
    zone_id = raw.get("zone_id")
    if not isinstance(zone_id, str) or not zone_id:
        raise NavZonesError(f"{where}: zone_id must be a non-empty string")
    kind = raw.get("kind")
    if kind not in ZONE_KINDS:
        raise NavZonesError(f"{where}: kind must be one of {', '.join(map(repr, ZONE_KINDS))}, got {kind!r}")
    if "label" not in raw:
        raise NavZonesError(f"{where}: label is missing")
    label = raw["label"]
    if label is not None and not isinstance(label, str):
        raise NavZonesError(f"{where}: label must be a string or null, got {label!r}")
    if "polygon" not in raw:
        raise NavZonesError(f"{where}: polygon is missing")
    points = raw["polygon"]
    if not isinstance(points, list):
        raise NavZonesError(f"{where}: polygon must be a list of [x, y] points")
    if len(points) < 3:
        raise NavZonesError(f"{where}: polygon has {len(points)} points, needs at least 3")
    polygon = []
    for n, point in enumerate(points, start=1):
        if not (isinstance(point, list) and len(point) == 2 and all(_finite(v) for v in point)):
            raise NavZonesError(f"{where}: point {n} must be [x, y] with finite numbers, got {point!r}")
        polygon.append((float(point[0]), float(point[1])))
    if polygon_area(tuple(polygon)) < MIN_AREA_M2:
        raise NavZonesError(f"{where}: polygon has zero area (its points are coincident or in a line)")
    stairs = None
    if kind == STAIRS:
        stairs = _parse_stairs(where, raw.get("stairs"), tuple(polygon))
    elif raw.get("stairs") is not None:
        raise NavZonesError(f"{where}: a {kind} zone may not carry stairs landings")
    floor = raw.get("floor", 0)
    if floor is None:
        floor = 0
    if not (type(floor) is int and floor >= 0):
        raise NavZonesError(f"{where}: floor must be a floor index (0, 1, ...), got {floor!r}")
    return Zone(zone_id=zone_id, kind=kind, label=label, polygon=tuple(polygon), stairs=stairs, floor=floor)


def _parse_stairs(where: str, raw, polygon: tuple[Point, ...]) -> StairsLandings:
    """A stairs zone's landings, as strictly as the rest of the file."""
    if not isinstance(raw, dict):
        raise NavZonesError(f"{where}: a stairs zone needs its landings (stairs.bottom_xy_m, stairs.top_xy_m)")
    points = {}
    for name in ("bottom_xy_m", "top_xy_m"):
        point = raw.get(name)
        if not (isinstance(point, list) and len(point) == 2 and all(_finite(v) for v in point)):
            raise NavZonesError(f"{where}: stairs.{name} must be [x, y] with finite numbers, got {point!r}")
        points[name] = (float(point[0]), float(point[1]))
        if point_in_polygon(*points[name], polygon):
            raise NavZonesError(f"{where}: stairs.{name} lies inside the zone; a landing is where the "
                                "robot stands before the flight, outside it")
    length = raw.get("length_m")
    if length is not None and not (_finite(length) and 0 < length <= STAIRS_MAX_LENGTH_M):
        raise NavZonesError(f"{where}: stairs.length_m must be in (0, {STAIRS_MAX_LENGTH_M:g}] m or null, "
                            f"got {length!r}")
    floors = {}
    for name in ("lower_floor", "upper_floor"):
        value = raw.get(name)
        if value is not None and not (type(value) is int and value >= 0):
            raise NavZonesError(f"{where}: stairs.{name} must be a floor index or null, got {value!r}")
        floors[name] = value
    landings = StairsLandings(points["bottom_xy_m"], points["top_xy_m"],
                              None if length is None else float(length),
                              floors["lower_floor"], floors["upper_floor"])
    if landings.run_m < STAIRS_MIN_RUN_M:
        raise NavZonesError(f"{where}: the stairs' landings are {landings.run_m:.2f} m apart, "
                            f"less than {STAIRS_MIN_RUN_M:g} m")
    if (landings.lower_floor is not None and landings.upper_floor is not None
            and landings.lower_floor > landings.upper_floor):
        raise NavZonesError(f"{where}: stairs.lower_floor is above stairs.upper_floor")
    # 0.0.59, a crossing. Absent: a plain flight, as every older file.
    crossing = raw.get("nav_crossing", False)
    if type(crossing) is not bool:
        raise NavZonesError(f"{where}: stairs.nav_crossing must be true or false, got {crossing!r}")
    rise = raw.get("rise_m")
    if rise is not None and not (_finite(rise) and 0 < rise <= SHORT_FLIGHT_MAX_LISTED_RISE_M):
        raise NavZonesError(f"{where}: stairs.rise_m must be in (0, {SHORT_FLIGHT_MAX_LISTED_RISE_M:g}] m "
                            f"or null, got {rise!r}")
    steps = raw.get("steps")
    if steps is not None and not (type(steps) is int and 1 <= steps <= STAIRS_MAX_LISTED_STEPS):
        raise NavZonesError(f"{where}: stairs.steps must be 1..{STAIRS_MAX_LISTED_STEPS} or null, got {steps!r}")
    if crossing or rise is not None or steps is not None:
        landings = dataclasses.replace(landings, nav_crossing=crossing,
                                       rise_m=None if rise is None else float(rise), steps=steps)
        problem = landings.crossing_problem()
        if crossing and problem is not None:
            # Not an error: the zone stays a plain flight (no-go), as on a
            # bridge that predates crossings. Said once, at load.
            logger.warning("%s: marked for crossing but it may not be crossed (%s); it stays a no-go",
                           where, problem)
    return landings


def parse_zones(document) -> ZoneSet:
    """A ZoneSet from the decoded file, or NavZonesError naming the problem."""
    if not isinstance(document, dict):
        raise NavZonesError("the zones file is not a JSON object")
    version = document.get("version")
    if type(version) is not int or version != ZONES_FILE_VERSION:
        raise NavZonesError(f"version must be {ZONES_FILE_VERSION}, got {version!r}")
    if "map_id" not in document:
        raise NavZonesError("map_id is missing")
    map_id = document["map_id"]
    if map_id is not None and not isinstance(map_id, str):
        raise NavZonesError(f"map_id must be a string or null, got {map_id!r}")
    if "zones" not in document:
        raise NavZonesError("zones is missing")
    raw_zones = document["zones"]
    if not isinstance(raw_zones, list):
        raise NavZonesError("zones must be a list")
    zones = [_parse_zone(i, raw) for i, raw in enumerate(raw_zones, start=1)]
    seen: set[str] = set()
    for zone in zones:
        if zone.zone_id in seen:
            # One id on two floors would make stairs_zone() pick either.
            raise NavZonesError(f"zone id {zone.zone_id!r} is used twice")
        seen.add(zone.zone_id)
    return ZoneSet(
        map_id=map_id,
        no_go=tuple(z for z in zones if z.kind == NO_GO),
        geofences=tuple(z for z in zones if z.kind == GEOFENCE),
        stairs=tuple(z for z in zones if z.kind == STAIRS),
    )


def load_zones(path: str) -> ZoneSet:
    """Read and validate the zones file. Raises NavZonesError for a file that
    is not valid, and OSError for one that cannot be read."""
    with open(path, "r", encoding="utf-8") as handle:
        text = handle.read()
    try:
        document = json.loads(text)
    except (ValueError, RecursionError) as exc:  # deep nesting is refused, not fatal
        raise NavZonesError(f"not valid JSON: {exc}") from None
    return parse_zones(document)


# --- the staircases (FLOORS) -----------------------------------------------------

STAIRCASES_FILE = "staircases.json"
STAIRCASES_FILE_VERSION = 1


def staircases_path(zones_file: str) -> str:
    """staircases.json beside the zones file."""
    import os

    return os.path.join(os.path.dirname(zones_file) or ".", STAIRCASES_FILE)


def parse_staircases(document, expected_map_id: str) -> dict[str, dict]:
    """{staircase_id: the entry as written}, or NavZonesError. Only what a
    lookup needs is checked here -- the id, both floors, and that the file is
    this map's; the geometry is the stairs step's to judge."""
    if not isinstance(document, dict):
        raise NavZonesError("the staircases file is not a JSON object")
    if document.get("version") != STAIRCASES_FILE_VERSION:
        raise NavZonesError(f"staircases version must be {STAIRCASES_FILE_VERSION}, got {document.get('version')!r}")
    if document.get("map_id") != expected_map_id:
        raise NavZonesError(f"the staircases are for map {document.get('map_id')!r}, not {expected_map_id!r}")
    raw = document.get("staircases")
    if not isinstance(raw, list):
        raise NavZonesError("staircases must be a list")
    out: dict[str, dict] = {}
    for n, entry in enumerate(raw, start=1):
        if not isinstance(entry, dict):
            raise NavZonesError(f"staircase #{n}: not an object")
        sid = entry.get("staircase_id")
        if not isinstance(sid, str) or not sid:
            raise NavZonesError(f"staircase #{n}: staircase_id must be a non-empty string")
        if sid in out:
            raise NavZonesError(f"staircase id {sid!r} is used twice")
        lower, upper = entry.get("lower_floor"), entry.get("upper_floor")
        if not (type(lower) is int and type(upper) is int and 0 <= lower < upper):
            raise NavZonesError(f"staircase {sid!r}: lower_floor and upper_floor must be floor indices, "
                                f"lower below upper, got {lower!r} and {upper!r}")
        out[sid] = entry
    return out


def load_staircases(zones_file: str, expected_map_id: str) -> tuple[dict[str, dict], Optional[str]]:
    """(staircases, None), or ({}, why not). No file: ({}, None). Never raises."""
    path = staircases_path(zones_file) if zones_file else ""
    if not path:
        return {}, None
    try:
        with open(path, "r", encoding="utf-8") as handle:
            text = handle.read()
    except FileNotFoundError:
        return {}, None
    except OSError as exc:
        return {}, f"cannot read {path}: {exc.strerror or exc}"
    try:
        return parse_staircases(json.loads(text), expected_map_id), None
    except (ValueError, RecursionError) as exc:  # NavZonesError is a ValueError
        return {}, f"{path}: {exc}"
    except Exception as exc:  # noqa: BLE001 -- untrusted input must never stop the bridge
        return {}, f"{path}: {exc!r}"


# --- the gate ------------------------------------------------------------------


class NavZoneGate:
    """The zones as the bridge uses them: `check(x, y)` for the supervisor,
    goal_zone_rejection() for NAV_GOTO. With `problem` set, every point is
    refused "zones_not_loaded: <problem>"."""

    def __init__(self, zones: Optional[ZoneSet], margin_m: float, problem: Optional[str] = None,
                 floor: int = 0, staircases: Optional[dict] = None,
                 staircases_problem: Optional[str] = None) -> None:
        if problem is None and zones is None:
            problem = "no zones were given"
        if problem is None and not (_finite(margin_m) and 0 <= margin_m):
            problem = f"zone margin must be a finite number >= 0, got {margin_m!r}"
        # Every floor's zones (FLOORS); `zones` is the active floor's only.
        self.all_zones = zones if problem is None else None
        self.floor = int(floor)
        self.zones = self.all_zones.on_floor(self.floor) if self.all_zones is not None else None
        self.margin_m = margin_m
        self.problem = problem
        self.staircases: dict[str, dict] = dict(staircases or {})
        self.staircases_problem = staircases_problem

    @property
    def loaded(self) -> bool:
        return self.problem is None

    def reload(self, path: str, expected_map_id: str, floor: Optional[int] = None) -> Optional[str]:
        """Read the zones file again, in place ("Send to robot", map_sync.py):
        everything holding this gate -- the supervisor's zone_check, NAV_GOTO,
        route checks, a Stairs step -- reads the new zones from its next check.
        Never raises. Returns the problem, or None once loaded. A file that
        fails leaves every point refused, the same fail-closed shape as at
        start. Synchronous: on the loop thread nothing checks a point between
        the two assignments. `floor` None keeps the active floor (FLOORS)."""
        zones, problem = _load_for_map(path, expected_map_id)
        if problem is None and not (_finite(self.margin_m) and 0 <= self.margin_m):
            problem = f"zone margin must be a finite number >= 0, got {self.margin_m!r}"
        if floor is not None:
            self.floor = int(floor)
        self.staircases, self.staircases_problem = load_staircases(path, expected_map_id)
        if self.staircases_problem is not None:
            logger.warning("nav staircases not loaded (a Stairs step on a staircase will be refused): %s",
                           self.staircases_problem)
        if problem is None:
            self.all_zones, self.zones, self.problem = zones, zones.on_floor(self.floor), None
            logger.info("nav zones reloaded: %s", self.summary)
        else:
            self.problem, self.zones, self.all_zones = problem, None, None
            logger.warning("nav zones reload failed, every nav goal will be refused: %s", problem)
        return problem

    def reload_staircases(self, zones_file: str, expected_map_id: str) -> Optional[str]:
        """Read staircases.json again (a sync rewrote it), leaving the zones
        as they are. Returns its problem, or None. Never raises."""
        self.staircases, self.staircases_problem = load_staircases(zones_file, expected_map_id)
        if self.staircases_problem is not None:
            logger.warning("nav staircases not loaded: %s", self.staircases_problem)
        return self.staircases_problem

    def set_floor(self, floor: int) -> None:
        """Enforce floor `floor`'s zones from the next check (SET_FLOOR). No
        I/O: every floor's zones are already loaded. A gate that refuses
        every point keeps refusing."""
        self.floor = int(floor)
        if self.all_zones is not None and self.problem is None:
            self.zones = self.all_zones.on_floor(self.floor)
        logger.info("nav zones: floor %d is active -- %s", self.floor, self.summary)

    def refuse_all(self, problem: str) -> None:
        """Refuse every point from now on, with `problem` as the reason, until
        a reload succeeds: what a failed restore of the map files leaves."""
        self.problem, self.zones, self.all_zones = problem, None, None
        logger.error("nav zones: every nav goal is refused: %s", problem)

    def check(self, x, y, floor: Optional[int] = None) -> Optional[str]:
        """None if the robot may be at (x, y), else the reason. No I/O.
        `floor`: the point is on that floor (FLOORS), in its frame -- a later
        leg of a route that climbs; None is the active floor."""
        if self.problem is not None:
            return f"zones_not_loaded: {self.problem}"
        if floor is not None and int(floor) != self.floor and self.all_zones is not None:
            return self.all_zones.on_floor(int(floor)).violation(x, y, self.margin_m)
        return self.zones.violation(x, y, self.margin_m)

    @property
    def summary(self) -> str:
        if self.problem is not None:
            return f"zones not loaded: {self.problem}"
        zones = self.zones
        floors = self.all_zones.floors if self.all_zones is not None else ()
        where = f" on floor {self.floor}" if len(floors) > 1 or self.floor != 0 else ""
        return (f"zones for map {zones.map_id}{where}: {len(zones.no_go)} no-go, "
                f"{len(zones.geofences)} geofence, {len(zones.stairs)} stairs, margin {self.margin_m:g} m")

    def stairs_zone(self, zone_id: str) -> Optional[Zone]:
        """The loaded stairs zone with this id, on any floor (FLOORS), or
        None: not loaded, unknown, or a zone of another kind. A Stairs step
        trusts only this answer."""
        if self.problem is not None or self.all_zones is None:
            return None
        return self.all_zones.stairs_zone(zone_id)

    def crossings(self) -> tuple[Zone, ...]:
        """The active floor's stairs zones a route leg may cross (0.0.59), or
        none at all when the zones are not loaded."""
        if self.problem is not None or self.zones is None:
            return ()
        return self.zones.crossings()

    def staircase(self, staircase_id: str) -> Optional[dict]:
        """The staircase with this id as staircases.json has it (FLOORS), or
        None: the zones are not loaded, it is unknown, or the file could not
        be used."""
        if self.problem is not None:
            return None
        return self.staircases.get(staircase_id)


def build_zone_gate(path: str, expected_map_id: str, margin_m: float, floor: int = 0) -> NavZoneGate:
    """The gate for NAV_ZONES_FILE on the map NAV_MAP_ID names. Never raises:
    whatever goes wrong becomes the gate's `problem`, and every point is then
    refused. Logs the outcome once."""
    zones, problem = _load_for_map(path, expected_map_id)
    staircases, staircases_problem = load_staircases(path, expected_map_id) if problem is None else ({}, None)
    gate = NavZoneGate(zones, margin_m, problem, floor=floor, staircases=staircases,
                       staircases_problem=staircases_problem)
    if staircases_problem is not None:
        logger.warning("nav staircases not loaded: %s", staircases_problem)
    if gate.loaded:
        logger.info("nav %s", gate.summary)
    else:
        logger.warning("nav zones not loaded, every nav goal will be refused: %s", gate.problem)
    return gate


def _load_for_map(path: str, expected_map_id: str) -> tuple[Optional[ZoneSet], Optional[str]]:
    """(zones, None), or (None, why not)."""
    if not path:
        return None, "NAV_ZONES_FILE is not set"
    try:
        zones = load_zones(path)
    except NavZonesError as exc:
        return None, f"{path}: {exc}"
    except OSError as exc:
        return None, f"cannot read {path}: {exc.strerror or exc}"
    except Exception as exc:  # noqa: BLE001 -- untrusted input must never stop the bridge
        return None, f"{path}: {exc!r}"
    # Zones drawn on another map are in another frame: refusing is the only
    # safe reading. A file naming no map never matches.
    if zones.map_id is None or zones.map_id != expected_map_id:
        file_map = "null" if zones.map_id is None else zones.map_id
        here = expected_map_id or "(no NAV_MAP_ID)"
        return None, f"zones are for map {file_map}, this robot is localised on {here}"
    return zones, None


def goal_zone_rejection(gate: Optional[NavZoneGate], x, y, floor: Optional[int] = None) -> Optional[str]:
    """NAV_GOTO's check of the goal point: None, or the command's rejection.

    No gate on a bridge running nav is refused like a gate that failed to load:
    there is no way to start a goal past the zones."""
    if gate is None:
        return "REJECTED_NAV_ZONES_NOT_LOADED: this bridge has no zone gate"
    reason = gate.check(x, y) if floor is None else gate.check(x, y, floor=floor)
    if reason is None:
        return None
    if reason.startswith("zones_not_loaded: "):
        return "REJECTED_NAV_ZONES_NOT_LOADED: " + reason[len("zones_not_loaded: "):]
    if reason.startswith("in_no_go_zone: "):
        return "REJECTED_NAV_GOAL_IN_NO_GO_ZONE: " + reason[len("in_no_go_zone: "):]
    if reason.startswith("in_stairs_zone: "):
        # Its own code: the operator's fix is a Stairs step, not moving the goal.
        return "REJECTED_NAV_GOAL_IN_STAIRS_ZONE: " + reason[len("in_stairs_zone: "):]
    if reason == "outside_geofence":
        return "REJECTED_NAV_GOAL_OUTSIDE_GEOFENCE"
    if reason == "position_not_finite":
        return "REJECTED_INVALID_PARAMS: the goal is not a finite map point"
    return f"REJECTED_NAV_GOAL_ZONE: {reason}"  # a reason added later: still a refusal
