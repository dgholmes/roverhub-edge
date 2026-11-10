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
     "zones": [{"zone_id": "...", "kind": "no_go" | "geofence",
                "label": "...", "polygon": [[x, y], ...]}]}

Polygons are in map-frame metres, >= 3 points, open or closed, either winding,
possibly concave. An empty `zones` list means the map has no zones. Loading is
strict and all-or-nothing: one bad zone refuses the whole file, because a file
that loads partly could drop exactly the zone that matters.

THE RULES (every tie goes to the conservative side)
---------
  * a no-go zone refuses a point inside it, on its edge, or within the margin
    of its edge;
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

import json
import logging
import math
from dataclasses import dataclass
from typing import Optional

logger = logging.getLogger("robot_bridge.nav_zones")

ZONES_FILE_VERSION = 1
NO_GO = "no_go"
GEOFENCE = "geofence"
# A polygon smaller than this (m^2) is a line or a point: it encloses nothing,
# and a zone that encloses nothing is a mistake in the file, not a zone.
MIN_AREA_M2 = 1e-6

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
class Zone:
    zone_id: str
    kind: str  # NO_GO or GEOFENCE
    label: Optional[str]
    polygon: tuple[Point, ...]

    @property
    def name(self) -> str:
        """What the operator is told: the label, or the id when it has none."""
        return self.label or self.zone_id


@dataclass(frozen=True)
class ZoneSet:
    map_id: Optional[str]
    no_go: tuple[Zone, ...]
    geofences: tuple[Zone, ...]

    def violation(self, x, y, margin_m: float) -> Optional[str]:
        """None if (x, y) is allowed, else why not: "position_not_finite",
        "in_no_go_zone: <name>" (first in file order) or "outside_geofence"."""
        if not (_finite(margin_m) and margin_m >= 0):
            raise ValueError(f"zone margin must be a finite number >= 0, got {margin_m!r}")
        if not (_finite(x) and _finite(y)):
            return "position_not_finite"
        for zone in self.no_go:
            # Distance first: on the edge, or within the margin, is in.
            if boundary_distance(x, y, zone.polygon) <= margin_m or point_in_polygon(x, y, zone.polygon):
                return f"in_no_go_zone: {zone.name}"
        if self.geofences and not any(self._well_inside(zone, x, y, margin_m) for zone in self.geofences):
            return "outside_geofence"
        return None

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
    if kind not in (NO_GO, GEOFENCE):
        raise NavZonesError(f"{where}: kind must be {NO_GO!r} or {GEOFENCE!r}, got {kind!r}")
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
    return Zone(zone_id=zone_id, kind=kind, label=label, polygon=tuple(polygon))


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
    return ZoneSet(
        map_id=map_id,
        no_go=tuple(z for z in zones if z.kind == NO_GO),
        geofences=tuple(z for z in zones if z.kind == GEOFENCE),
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


# --- the gate ------------------------------------------------------------------


class NavZoneGate:
    """The zones as the bridge uses them: `check(x, y)` for the supervisor,
    goal_zone_rejection() for NAV_GOTO. With `problem` set, every point is
    refused "zones_not_loaded: <problem>"."""

    def __init__(self, zones: Optional[ZoneSet], margin_m: float, problem: Optional[str] = None) -> None:
        if problem is None and zones is None:
            problem = "no zones were given"
        if problem is None and not (_finite(margin_m) and 0 <= margin_m):
            problem = f"zone margin must be a finite number >= 0, got {margin_m!r}"
        self.zones = zones if problem is None else None
        self.margin_m = margin_m
        self.problem = problem

    @property
    def loaded(self) -> bool:
        return self.problem is None

    def check(self, x, y) -> Optional[str]:
        """None if the robot may be at (x, y), else the reason. No I/O."""
        if self.problem is not None:
            return f"zones_not_loaded: {self.problem}"
        return self.zones.violation(x, y, self.margin_m)

    @property
    def summary(self) -> str:
        if self.problem is not None:
            return f"zones not loaded: {self.problem}"
        zones = self.zones
        return (f"zones for map {zones.map_id}: {len(zones.no_go)} no-go, "
                f"{len(zones.geofences)} geofence, margin {self.margin_m:g} m")


def build_zone_gate(path: str, expected_map_id: str, margin_m: float) -> NavZoneGate:
    """The gate for NAV_ZONES_FILE on the map NAV_MAP_ID names. Never raises:
    whatever goes wrong becomes the gate's `problem`, and every point is then
    refused. Logs the outcome once."""
    zones, problem = _load_for_map(path, expected_map_id)
    gate = NavZoneGate(zones, margin_m, problem)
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


def goal_zone_rejection(gate: Optional[NavZoneGate], x, y) -> Optional[str]:
    """NAV_GOTO's check of the goal point: None, or the command's rejection.

    No gate on a bridge running nav is refused like a gate that failed to load:
    there is no way to start a goal past the zones."""
    if gate is None:
        return "REJECTED_NAV_ZONES_NOT_LOADED: this bridge has no zone gate"
    reason = gate.check(x, y)
    if reason is None:
        return None
    if reason.startswith("zones_not_loaded: "):
        return "REJECTED_NAV_ZONES_NOT_LOADED: " + reason[len("zones_not_loaded: "):]
    if reason.startswith("in_no_go_zone: "):
        return "REJECTED_NAV_GOAL_IN_NO_GO_ZONE: " + reason[len("in_no_go_zone: "):]
    if reason == "outside_geofence":
        return "REJECTED_NAV_GOAL_OUTSIDE_GEOFENCE"
    if reason == "position_not_finite":
        return "REJECTED_INVALID_PARAMS: the goal is not a finite map point"
    return f"REJECTED_NAV_GOAL_ZONE: {reason}"  # a reason added later: still a refusal
