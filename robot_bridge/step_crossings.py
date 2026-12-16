"""Short flights on a route leg (0.0.59; spec docs/superpowers/specs/
2026-12-16-short-flights-in-nav-design.md).

WHY. A split level -- one floor, two levels joined by 2-10+ steps, as at COEX
-- is walked by Nav2 badly or not at all: every riser is an obstacle to the
live costmaps (the 12-16 COEX legs ended "opening too narrow (0.00 m)", and
"excuse me" with nobody in the way), and nothing squares the robot to the
steps or puts it in the stairs gait. So a leg whose plan crosses a reviewed
crossing flight (nav_zones Zone.crossable) is SPLIT there:

    approach   a Nav2 leg to the near landing, facing the flight;
    flight     a Stairs step on that zone, up or down (stairs_step.run_stairs:
               battery, legs, line-up square to the steps, the stairs gait,
               the level check, and every stairs safety rule);
    ... once per crossing, in path order, then
    the leg    itself, from the far landing (a drawn path trimmed from there).

This module is the geometry and the steps only: pure, no I/O but logging.
`crossings_on_path` finds the flights a path crosses, `split_leg` builds the
steps. The mission executor asks for the path (the leg's drawn path, else the
relay's static plan on the planning grid -- where the operator's walkable
paint over the flight is what lets a plan cross it at all) and the program
runner walks the steps with its own run_leg / run_flight, so retries, pauses,
redo and the run's end are exactly a leg's and a Stairs step's.

WHAT COUNTS AS A CROSSING. The path enters the flight's polygon and leaves it,
entering nearer one landing and leaving nearer the other. Nearer the bottom
going in is "up". A path that grazes a corner and leaves on the side it came
from is not a crossing: it is left to the supervisor, which stops a walk in a
stairs zone as before. Direction comes from the map, never from the tilt (the
lidar does not see a top edge from above).
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, List, Optional, Sequence, Tuple

from nav_zones import Zone, point_in_polygon

logger = logging.getLogger("robot_bridge.step_crossings")

Point = Tuple[float, float]

# The path is walked in steps no longer than this, looking for the polygon:
# a flight is at least STAIRS_MIN_RUN_M (0.3 m) between landings.
SAMPLE_M = 0.05
# The approach leg's arrival tolerance: the Stairs step lines the robot up
# from there (stairs_alignment), but must start near the landing.
APPROACH_TOLERANCE_M = 0.3
# Suffixes of the steps a leg is split into: "<leg blockId>~flight1-approach",
# "<leg blockId>~flight1". The console shows them with the leg's label.
APPROACH_SUFFIX = "-approach"
FLIGHT_SUFFIX = "~flight"


@dataclass(frozen=True)
class Crossing:
    zone_id: str
    name: str
    direction: str                         # "up" | "down"
    landing: Tuple[float, float, float]    # near landing: x, y, yaw facing the flight
    exit: Tuple[float, float, float]       # far landing: x, y, yaw facing on, away from the flight
    along_m: float                         # how far along the path it is entered


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _samples(path: Sequence[Point]) -> List[Tuple[float, float, float]]:
    """(x, y, distance along) every SAMPLE_M along the path, both ends kept."""
    out: List[Tuple[float, float, float]] = []
    along = 0.0
    for (x1, y1), (x2, y2) in zip(path[:-1], path[1:], strict=True):
        length = math.hypot(x2 - x1, y2 - y1)
        n = max(1, int(math.ceil(length / SAMPLE_M)))
        for i in range(n):
            t = i / n
            out.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1), along + t * length))
        along += length
    if path:
        out.append((float(path[-1][0]), float(path[-1][1]), along))
    return out


def _crossing(zone: Zone, samples: List[Tuple[float, float, float]]) -> Optional[Crossing]:
    stairs = zone.stairs
    if stairs is None:
        return None
    inside = [point_in_polygon(x, y, zone.polygon) for x, y, _ in samples]
    if True not in inside:
        return None
    first = inside.index(True)
    last = len(inside) - 1 - inside[::-1].index(True)
    if first == 0 or last == len(samples) - 1:
        # Starts or ends inside the flight: not a crossing to plan (the robot
        # on the steps, or a goal there, which the gate refuses anyway).
        return None
    ex, ey, along = samples[first - 1]
    ox, oy, _ = samples[last + 1]

    def nearer_bottom(x: float, y: float) -> bool:
        return (math.hypot(x - stairs.bottom[0], y - stairs.bottom[1])
                < math.hypot(x - stairs.top[0], y - stairs.top[1]))

    enters_bottom, leaves_bottom = nearer_bottom(ex, ey), nearer_bottom(ox, oy)
    if enters_bottom == leaves_bottom:
        logger.info("path grazes stairs zone %s and leaves on the side it came from: not a crossing", zone.name)
        return None
    up = stairs.ascent_heading_rad
    if enters_bottom:
        near, far, facing = stairs.bottom, stairs.top, up
    else:
        near, far, facing = stairs.top, stairs.bottom, _wrap(up + math.pi)
    return Crossing(zone_id=zone.zone_id, name=zone.name, direction="up" if enters_bottom else "down",
                    landing=(near[0], near[1], facing), exit=(far[0], far[1], facing), along_m=along)


def crossings_on_path(path: Optional[Sequence[Sequence[float]]], zones: Sequence[Zone]) -> List[Crossing]:
    """The crossing flights `path` (map frame, the robot first) crosses, in the
    order it reaches them. Only zones that are `crossable`; [] for no path."""
    if not path or len(path) < 2:
        return []
    pts = [(float(p[0]), float(p[1])) for p in path]
    if not all(math.isfinite(v) for p in pts for v in p):
        return []
    samples = _samples(pts)
    found = [c for c in (_crossing(zone, samples) for zone in zones if zone.crossable) if c is not None]
    return sorted(found, key=lambda c: c.along_m)


def robot_in_flight(xy: Optional[Point], zones: Sequence[Zone]) -> Optional[Zone]:
    """The crossing flight the robot stands in, or None."""
    if xy is None:
        return None
    return next((z for z in zones if z.crossable and point_in_polygon(xy[0], xy[1], z.polygon)), None)


def trim_after(path: Optional[Sequence[Sequence[float]]], point: Point) -> Optional[List[Point]]:
    """A drawn path from its point nearest `point` on (that point replaced by
    `point`), or None when there is no path."""
    if not path:
        return None
    pts = [(float(p[0]), float(p[1])) for p in path]
    i = min(range(len(pts)), key=lambda k: math.hypot(pts[k][0] - point[0], pts[k][1] - point[1]))
    rest = [point] + pts[i + 1:]
    return rest if len(rest) >= 2 else None


@dataclass(frozen=True)
class LegPart:
    """One piece of a split leg: a NavStep ("approach") or a StairsStep."""
    kind: str      # "approach" | "flight"
    step: Any


def split_leg(step: Any, crossings: Sequence[Crossing], stairs_speed_ratio: Optional[int] = None
              ) -> Tuple[List[LegPart], Any]:
    """The approach and flight steps for each crossing of `step` (a NavStep),
    in order, and the leg itself to walk after the last (its drawn path, if
    any, trimmed from the last far landing). No crossings: ([], step)."""
    from shared.schemas.missions import StairsStep  # lazily: a device's shared/ may lag

    if not crossings:
        return [], step
    parts: List[LegPart] = []
    goal = step.goal
    for n, c in enumerate(crossings, start=1):
        flight_id = f"{step.blockId}{FLIGHT_SUFFIX}{n}"
        approach_goal = goal.model_copy(update={"x_m": c.landing[0], "y_m": c.landing[1],
                                                "yaw_rad": c.landing[2], "path": None})
        approach = step.model_copy(update={
            "blockId": flight_id + APPROACH_SUFFIX,
            "label": f"{step.label} (to the {'bottom' if c.direction == 'up' else 'top'} of {c.name})",
            "goal": approach_goal,
            "toleranceM": APPROACH_TOLERANCE_M,
        })
        flight_kwargs = {"kind": "stairs", "blockId": flight_id,
                         "label": f"{step.label} ({c.name}, {c.direction})",
                         "zoneId": c.zone_id, "direction": c.direction}
        if stairs_speed_ratio is not None:
            flight_kwargs["speedRatio"] = stairs_speed_ratio
        parts.append(LegPart("approach", approach))
        parts.append(LegPart("flight", StairsStep(**flight_kwargs)))
    last = crossings[-1]
    rest_goal = goal
    if getattr(goal, "path", None):
        rest_goal = goal.model_copy(update={"path": trim_after(goal.path, (last.exit[0], last.exit[1]))})
    return parts, step.model_copy(update={"goal": rest_goal})


__all__ = ["APPROACH_TOLERANCE_M", "Crossing", "LegPart", "crossings_on_path", "robot_in_flight",
           "split_leg", "trim_after"]
