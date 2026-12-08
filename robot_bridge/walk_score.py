"""The walk scorecard: how natural one nav walk looked, in numbers.

WHY
---
On 2026-11-19 the operator described tap-to-walk as unnatural: whole new
routes round small things, turning on the spot, zig-zags. Each of those has a
number, and a change meant to fix one is only a fix if its number moves. So
every nav goal (a tapped goal or a mission leg) ends with one log line:

    walk score, last nav goal: 38 s; walked 5.9 m, first plan 5.1 m (x1.16),
    straight 4.6 m (x1.28); heading change 41 deg/m walking; turning in place
    12.0 s (32 %); plans 19, route changes over 0.5 m 3

What each number says, and the target it is held to (the 2026-11-19 plan,
"Natural Walking Plan"):

    walked / first plan   how much longer the walk was than the route the
                          planner first drew. Detours and wandering raise it.
                          Target <= 1.15 on an open route.
    walked / straight     against the straight line from start to the first
                          plan's end (the goal, to the planner's tolerance).
                          Shows the cost of the route itself.
    heading change        |change of heading| per metre, summed only over
                          intervals the robot actually moved (>= MOVED_M): a
                          straight walk scores near 0, a weave scores high.
    turning in place      time the command asked for a turn with no forward
                          speed (|vx| < IN_PLACE_VX, |wz| >= IN_PLACE_WZ).
                          Target < 10 % of the walk.
    route changes         new plans that leave the previous plan by more than
                          ROUTE_CHANGE_M somewhere: the "whole new route"
                          the operator saw. Target 0 unless something blocked
                          the way.
    tight controller      (2026-11-24; only when Nav2 has one, i.e. reverse or
                          sideways steps are on) how long the walk ran on
                          FollowPathTight, which may step sideways and
                          reverse, rather than the forward-only FollowPath
                          (tight_spot.py). Pictlab's run that day, with the
                          tight behaviour everywhere, went sideways on
                          33-68 % of every leg; the point of choosing is that
                          this share is small on an open route.

Pure Python, no clock and no I/O: NavSupervisor hands it what it already holds
on each tick (the pose may_drive judged, the velocity it sent, the relay's
latest plan) and logs `line()` when the goal ends. Everything is decimated to
SAMPLE_S, so 22 Hz of AMCL jitter does not count as walking or turning.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

# Pose samples closer together than this are skipped: distance and heading
# are summed over ~0.5 s steps, long enough that AMCL's centimetre jitter and
# the gait's yaw ripple (+-0.2 rad/s at stride rate, 2026-11-09) average out.
SAMPLE_S = 0.5
# A step shorter than this is standing still: it adds no distance, and the
# heading change across it is turning in place, not walking.
MOVED_M = 0.05
# The command counts as a turn in place below this forward speed (m/s) and at
# or above this turn rate (rad/s). 0.05 rad/s is RPP's min_theta threshold.
IN_PLACE_VX = 0.03
IN_PLACE_WZ = 0.05
# A new plan is a route change when some part of it is farther than this from
# the previous plan. 0.5 m is more than a bend round a chair beside the path
# (~0.3 m) and less than taking the next aisle (~1.5 m in the office).
ROUTE_CHANGE_M = 0.5
# "Near the goal" for the time-near-it count: nav_supervisor's APPROACH_DIST_M,
# where the approach cap starts slowing the robot.
NEAR_GOAL_M = 1.0
# Plans are compared at this spacing (the relay thins them to 3 cm).
PLAN_STEP_M = 0.25


Point = tuple[float, float]


def polyline_length(points: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:], strict=False))


def resample(points: Sequence[Point], step: float = PLAN_STEP_M) -> list[Point]:
    """`points` thinned to about one per `step` metres, ends kept."""
    if not points:
        return []
    out = [points[0]]
    for p in points[1:-1]:
        if math.dist(p, out[-1]) >= step:
            out.append(p)
    if len(points) > 1:
        out.append(points[-1])
    return out


def _segment_distance(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    seg = dx * dx + dy * dy
    if seg == 0.0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def distance_to_polyline(p: Point, line: Sequence[Point]) -> float:
    if len(line) == 1:
        return math.dist(p, line[0])
    return min(_segment_distance(p, a, b) for a, b in zip(line, line[1:], strict=False))


def route_departure(new: Sequence[Point], old: Sequence[Point]) -> float:
    """How far `new` strays from `old` at its worst: the largest distance from
    a point of `new` to the polyline `old`. Both are resampled first."""
    new_r, old_r = resample(new), resample(old)
    if not new_r or not old_r:
        return 0.0
    return max(distance_to_polyline(p, old_r) for p in new_r)


def _wrap_deg(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class WalkScore:
    duration_s: float
    walked_m: float
    first_plan_m: Optional[float]
    straight_m: Optional[float]
    heading_deg_per_m: Optional[float]
    turn_in_place_s: float
    plans: int
    route_changes: int
    # Seconds on the tight controller; None when there was none to choose.
    tight_s: Optional[float] = None
    # How far from the goal the walk ended, and the seconds spent within
    # NEAR_GOAL_M of it (2026-12-04: a robot twitching short of its goal
    # reads as time near it with the goal never reached). None: no goal or
    # no pose. Log line only -- not in as_dict, the run log's schema.
    goal_left_m: Optional[float] = None
    near_goal_s: Optional[float] = None

    @property
    def plan_ratio(self) -> Optional[float]:
        if not self.first_plan_m or self.first_plan_m < MOVED_M:
            return None
        return self.walked_m / self.first_plan_m

    @property
    def straight_ratio(self) -> Optional[float]:
        if not self.straight_m or self.straight_m < MOVED_M:
            return None
        return self.walked_m / self.straight_m

    @property
    def turn_in_place_share(self) -> Optional[float]:
        if self.duration_s <= 0:
            return None
        return self.turn_in_place_s / self.duration_s

    def as_dict(self) -> dict:
        """The numbers as the run log's TraceLeg names them
        (shared/schemas/run_trace.py); the tracer adds the times and goal."""
        return {
            "duration_s": self.duration_s,
            "walked_m": self.walked_m,
            "first_plan_m": self.first_plan_m,
            "straight_m": self.straight_m,
            "heading_change_deg_per_m": self.heading_deg_per_m,
            "turn_in_place_s": self.turn_in_place_s,
            "tight_s": self.tight_s,
            "plans": self.plans,
            "route_changes": self.route_changes,
        }

    def line(self) -> str:
        def ratio(r: Optional[float]) -> str:
            return f" (x{r:.2f})" if r is not None else ""

        parts = [f"{self.duration_s:.0f} s", f"walked {self.walked_m:.1f} m"]
        if self.first_plan_m is not None:
            parts[-1] += f", first plan {self.first_plan_m:.1f} m{ratio(self.plan_ratio)}"
        if self.straight_m is not None:
            parts[-1] += f", straight {self.straight_m:.1f} m{ratio(self.straight_ratio)}"
        if self.heading_deg_per_m is not None:
            parts.append(f"heading change {self.heading_deg_per_m:.0f} deg/m walking")
        share = self.turn_in_place_share
        parts.append(f"turning in place {self.turn_in_place_s:.1f} s"
                     + (f" ({100 * share:.0f} %)" if share is not None else ""))
        parts.append(f"plans {self.plans}, route changes over {ROUTE_CHANGE_M} m {self.route_changes}")
        if self.goal_left_m is not None:
            parts.append(f"ended {self.goal_left_m:.2f} m from the goal, "
                         f"{self.near_goal_s or 0.0:.1f} s within {NEAR_GOAL_M:g} m of it")
        if self.tight_s is not None:
            parts.append(f"tight controller {self.tight_s:.1f} s"
                         + (f" ({100 * self.tight_s / self.duration_s:.0f} %)" if self.duration_s > 0 else ""))
        return "; ".join(parts)


class WalkScorer:
    """Accumulates one goal's walk. begin() starts a goal (dropping anything
    from the last one), end() returns its WalkScore -- or None when nothing
    was recorded -- and resets."""

    def __init__(self) -> None:
        self._active = False
        self._reset()

    def _reset(self) -> None:
        self._t0: Optional[float] = None
        self._t_last: Optional[float] = None
        self._start: Optional[Point] = None
        self._sample: Optional[tuple[float, float, float, float]] = None  # t, x, y, heading
        self._walked = 0.0
        self._heading_walking = 0.0
        self._cmd: Optional[tuple[float, float, float]] = None  # t, vx, wz
        self._turn_in_place = 0.0
        self._first_plan: Optional[list[Point]] = None
        self._last_plan: Optional[list[Point]] = None
        self._plans = 0
        self._route_changes = 0
        self._controller: Optional[tuple[float, bool]] = None  # t, tight
        self._tight = 0.0
        self._tight_known = False
        self._goal: Optional[tuple[float, float]] = None  # t, distance
        self._near_goal = 0.0

    @property
    def active(self) -> bool:
        return self._active

    def begin(self, t: float) -> None:
        self._reset()
        self._active = True
        self._t0 = self._t_last = t

    def _touch(self, t: float) -> None:
        if self._t_last is None or t > self._t_last:
            self._t_last = t

    def add_pose(self, x: float, y: float, heading_deg: float, t: float) -> None:
        if not self._active or not all(math.isfinite(v) for v in (x, y, heading_deg, t)):
            return
        self._touch(t)
        if self._start is None:
            self._start = (x, y)
        if self._sample is None:
            self._sample = (t, x, y, heading_deg)
            return
        t0, x0, y0, h0 = self._sample
        if t - t0 < SAMPLE_S:
            return
        step = math.hypot(x - x0, y - y0)
        if step >= MOVED_M:
            self._walked += step
            self._heading_walking += abs(_wrap_deg(heading_deg - h0))
        self._sample = (t, x, y, heading_deg)

    def add_command(self, vx: float, wz: float, t: float) -> None:
        """The velocity sent to the robot from `t` on; (0, 0) when it stops."""
        if not self._active or not all(math.isfinite(v) for v in (vx, wz, t)):
            return
        self._touch(t)
        prev = self._cmd
        if prev is not None and t > prev[0]:
            _, pvx, pwz = prev
            if abs(pvx) < IN_PLACE_VX and abs(pwz) >= IN_PLACE_WZ:
                self._turn_in_place += t - prev[0]
        self._cmd = (t, vx, wz)

    def add_controller(self, tight: Optional[bool], t: float) -> None:
        """Which controller Nav2 walks with from `t` on: True the tight one,
        False the normal one, None when there is no tight one to choose (or
        no word yet), which counts as normal."""
        if not self._active or not math.isfinite(t):
            return
        self._touch(t)
        prev = self._controller
        if prev is not None and t > prev[0] and prev[1]:
            self._tight += t - prev[0]
        if tight is not None:
            self._tight_known = True
        self._controller = (t, bool(tight))

    def add_goal_distance(self, distance_m: float, t: float) -> None:
        """The robot's distance from the goal at `t`."""
        if not self._active or not (math.isfinite(distance_m) and math.isfinite(t)):
            return
        self._touch(t)
        prev = self._goal
        if prev is not None and t > prev[0] and prev[1] < NEAR_GOAL_M:
            self._near_goal += t - prev[0]
        self._goal = (t, distance_m)

    def add_plan(self, points: Sequence[Point], t: float) -> None:
        """A new plan from the planner (a successful one: a failed attempt
        carries the previous plan, and is not passed in)."""
        if not self._active or len(points) < 2:
            return
        self._touch(t)
        plan = [(float(x), float(y)) for x, y in points]
        self._plans += 1
        if self._first_plan is None:
            self._first_plan = plan
        elif self._last_plan is not None and route_departure(plan, self._last_plan) > ROUTE_CHANGE_M:
            self._route_changes += 1
        self._last_plan = plan

    def end(self) -> Optional[WalkScore]:
        if not self._active:
            return None
        self._active = False
        recorded = self._sample is not None or self._plans or self._cmd is not None
        if not recorded:
            self._reset()
            return None
        # The last command runs until the last thing heard.
        if self._cmd is not None and self._t_last is not None and self._t_last > self._cmd[0]:
            _, pvx, pwz = self._cmd
            if abs(pvx) < IN_PLACE_VX and abs(pwz) >= IN_PLACE_WZ:
                self._turn_in_place += self._t_last - self._cmd[0]
        # ...and so does the last controller.
        if (self._controller is not None and self._controller[1] and self._t_last is not None
                and self._t_last > self._controller[0]):
            self._tight += self._t_last - self._controller[0]
        # ...and the last distance from the goal.
        if (self._goal is not None and self._t_last is not None and self._t_last > self._goal[0]
                and self._goal[1] < NEAR_GOAL_M):
            self._near_goal += self._t_last - self._goal[0]
        first = self._first_plan
        straight = None
        if first is not None:
            origin = self._start if self._start is not None else first[0]
            straight = math.dist(origin, first[-1])
        walked = self._walked
        score = WalkScore(
            duration_s=max(0.0, (self._t_last or 0.0) - (self._t0 or 0.0)),
            walked_m=walked,
            first_plan_m=polyline_length(first) if first is not None else None,
            straight_m=straight,
            heading_deg_per_m=(self._heading_walking / walked) if walked >= 0.5 else None,
            turn_in_place_s=self._turn_in_place,
            plans=self._plans,
            route_changes=self._route_changes,
            tight_s=self._tight if self._tight_known else None,
            goal_left_m=self._goal[1] if self._goal is not None else None,
            near_goal_s=self._near_goal if self._goal is not None else None,
        )
        self._reset()
        return score
