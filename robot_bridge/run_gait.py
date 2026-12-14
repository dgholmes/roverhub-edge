"""A mission run's gait override (SET_RUN_GAIT, schema 0.0.50) and the
polyline helper its mid-leg re-issue needs.

PRECEDENCE (spec 2026-12-14 section 5). Level ground: the operator's level
override, else the leg's own gait (the backend resolved it: leg, mission,
robot type). Stairs: the stairs override, else the step's gait, else the
bridge's STAIRS_GAIT (the traversal's fallback). `plan_level` is the plan's
current level gait -- the gait of the last NavStep the run started (None
before the first, or from an older backend) -- for the walks the bridge builds
itself: the walk home and a staircase's exit.

`pending`: a level change made while the robot is on a staircase, applied at
the next level ground (the stairs controller's exit), never on a flight.

Nothing here is persisted: a bridge restart fails the run (bridgeRestarted),
and a continued part of the same run takes the overrides over in memory
(MissionExecutor._carried_gait_for).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass
class RunGait:
    level_override: Optional[str] = None
    stairs_override: Optional[str] = None
    plan_level: Optional[str] = None
    pending: Optional[str] = None

    def level_for(self, step_gait: Optional[str]) -> Optional[str]:
        """The level gait a leg whose own gait is `step_gait` walks in. None:
        the leg names none (an older backend) and there is no override: the
        walk's own default (command_sender._walk_gait)."""
        return self.level_override or step_gait

    def stairs_for(self, step_gait: Optional[str]) -> Optional[str]:
        """The gait a staircase whose own gait is `step_gait` is walked in.
        None: the traversal's STAIRS_GAIT."""
        return self.stairs_override or step_gait

    def current_level(self) -> Optional[str]:
        """The level gait the run walks on now: the override, else the plan's."""
        return self.level_for(self.plan_level)

    def set(self, level: Optional[str], stairs: Optional[str], back_to_plan: bool) -> None:
        """SET_RUN_GAIT. back_to_plan clears both overrides; a gait given
        beside it is then applied on top (the console never sends both)."""
        if back_to_plan:
            self.level_override = None
            self.stairs_override = None
        if level is not None:
            self.level_override = level
        if stairs is not None:
            self.stairs_override = stairs

    def copy(self) -> "RunGait":
        """The overrides alone, for a continued part (its plan starts afresh)."""
        return RunGait(level_override=self.level_override, stairs_override=self.stairs_override)


def _nearest_on_segment(a: Point, b: Point, p: Point) -> Tuple[float, float, Point]:
    """(distance, t in [0, 1], the point) of the point on a-b nearest p."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    q = (a[0] + t * dx, a[1] + t * dy)
    return math.hypot(p[0] - q[0], p[1] - q[1]), t, q


def trim_path(path: Sequence[Point], at: Point) -> List[Point]:
    """`path` from its point nearest `at` onward: that point (on a segment),
    then the rest. A leg re-issued for a gait change walks on from where the
    robot stands, never back to the path's start. A single point, or `at`
    nearest the first point, keeps the whole path."""
    pts = [(float(x), float(y)) for x, y in path]
    if len(pts) < 2:
        return pts
    best = None
    for i in range(len(pts) - 1):
        d, t, q = _nearest_on_segment(pts[i], pts[i + 1], at)
        if best is None or d < best[0]:
            best = (d, i, t, q)
    _d, i, t, q = best
    if i == 0 and t == 0.0:
        return pts
    if t == 1.0:
        return pts[i + 1:]
    return [q] + pts[i + 1:]


__all__ = ["RunGait", "trim_path"]
