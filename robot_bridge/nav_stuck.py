"""When a walk gets stuck: telling stuck from slow, and what to offer (0.0.27).

WHY. On 2026-11-17 a 5.7 m tap-to-walk turned on the spot for a minute -- Nav2
replanned 49 times and failed 12 -- and the operator had no way to steer it.
Nav2 replans about once a second, so one failed plan says nothing. A walk is
STUCK, while its goal is accepted and the supervisor armed, when:

  no_route      the planner has had no successful plan for NAV_STUCK_NO_ROUTE_S
                (10 s) in a row: every planned-path line in that time says
                planning_failed (nav_relay_process THE PLANNED PATH);
  no_progress   the distance still to go, along the path, improved by less than
                NAV_STUCK_MIN_PROGRESS_M (0.3 m) over the last
                NAV_STUCK_PROGRESS_WINDOW_S (30 s): the latest distance at or
                before the window's start against the best inside it. The
                distance is Nav2's plan length (robot to goal), or, walking a
                chosen route, what is left of that route from the robot. Not
                judged within NEAR_GOAL_M of the goal, where the controller
                turns to its heading and the distance cannot shrink;
                ALSO no_progress, sooner: for NAV_STUCK_STALL_S (8 s) the
                bridge has sent nothing the robot can act on -- Nav2 asking a
                crawl under the slowest step and a turn under the slowest turn
                in place (joy_trim.NAV_FORWARD_MIN_MPS, IN_PLACE_TURN_ON_RADPS),
                or nothing at all -- and the robot has not moved STALL_MOVE_M
                nor turned STALL_TURN_DEG. 2026-12-08, leg 3: MPPI met an
                obstacle 0.59 m ahead and asked ~0.01 m/s for 21 s; the robot
                stood, Nav2's progress checker gave up at 20 s, waited 5 s, and
                the 30 s window called it stuck at 28 s. Option A through the
                opening then took 10 s. Not judged within NEAR_GOAL_M either,
                nor while the planner is failing (that is no_route's);
  nav2_aborted  Nav2 itself gave up on the goal (until 0.0.27 that ended it,
                aborted / nav2_aborted).

The safety stops are NOT stuck and keep ending the walk as before: E-Stop,
localisation lost, low battery, someone taking control, the remote, a stale
scan or robot state, a zone. NavGoalController (nav_goals.py WHEN A WALK GETS
STUCK) holds the walk and decides; this module only judges and builds.

THE STUCK SPOT. What stopped the walk is usually just ahead of the robot on the
route it was walking: STUCK_AHEAD_M along the failed route from the robot's
place on it. That is the cross the console draws, and where the relay first
asks whether the robot fits through the opening that is actually there, from
the local costmap's obstacles (route_options.py THE OPENING; 2026-11-24). Only
with no fresh local costmap is it the centre of a BLOCK_M disc the
alternatives avoid. With no failed route at all, the robot's own position,
and no disc.

WHAT IS OFFERED. The relay's answer (NavLink.route_options), with every option
that would cross a no-go zone, a stairs zone or the site boundary -- checked
every ZONE_STEP_M along it with the zone gate's own rule and margin, the rule
the supervisor applies to the robot's pose on every tick -- left out. Routes
are named "A", "B" in the order kept. `est_s` is the length at the walk's speed
limit (or the stack's cruise): an optimistic figure, since the controller slows
for curves and the robot turns on the spot first. "auto" takes A: through the
opening when there is a way through it, which the operator showed was most
of the time (2026-11-24: the stuck logic took a 6.4 m detour round a box the
robot was then walked past by hand).
"""
from __future__ import annotations

import logging
import math
from collections import deque
from typing import Callable, Optional, Sequence

logger = logging.getLogger("robot_bridge.nav_stuck")

STUCK_REASONS = ("no_route", "no_progress", "nav2_aborted")
POLICIES = ("ask", "auto", "stop")
DEFAULT_POLICY = "ask"
# A mission leg's, whatever the setting: nobody is there to ask.
LEG_POLICY = "auto"

# The detector's defaults (shared.schemas.robot_state NAV_STUCK_*); the
# bridge's NAV_STUCK_* settings override them, and 0 turns a rule off.
NO_ROUTE_S = 10.0
PROGRESS_WINDOW_S = 30.0
MIN_PROGRESS_M = 0.3
DECIDE_S = 60.0
# The stall rule (module doc, no_progress sooner).
STALL_S = 8.0
STALL_MOVE_M = 0.15
STALL_TURN_DEG = 15.0

NEAR_GOAL_M = 0.5
STUCK_AHEAD_M = 0.7
# What the relay is asked for (route_options.py). BLOCK_M is used only when the
# relay has no fresh local costmap to read the obstacle from (2026-11-24).
BLOCK_M = 0.6
INFLATE_M = 0.21
OPTIONS_BUDGET_S = 1.5
ZONE_STEP_M = 0.25
# A chosen route's remaining length is measured this often.
ROUTE_SAMPLE_S = 1.0
# The end reasons a stuck walk can have besides its stuck reason.
TIMEOUT_REASON = "stuck_timeout"


def load_stuck_schema():
    """shared.schemas.robot_state when it has NavStuck (0.0.27), else None:
    a device whose shared/ is older keeps the walk ending as before."""
    try:
        from shared.schemas import robot_state
    except ImportError:
        return None
    if getattr(robot_state, "NavStuck", None) is None or getattr(robot_state, "NavRouteOption", None) is None:
        return None
    return robot_state


class StuckDetector:
    """no_route and no_progress for one accepted goal (the module doc).
    Feed it the planned-path lines (on_path) or route distances (distance)
    with this side's clock; ask reason(now)."""

    def __init__(self, no_route_s: float = NO_ROUTE_S, window_s: float = PROGRESS_WINDOW_S,
                 min_progress_m: float = MIN_PROGRESS_M, stall_s: float = STALL_S) -> None:
        self.no_route_s = no_route_s
        self.window_s = window_s
        self.min_progress_m = min_progress_m
        self.stall_s = stall_s
        self.reset(0.0)

    def reset(self, now: float) -> None:
        self._started = now
        self._failing_since: Optional[float] = None
        self._samples: deque = deque()
        self._last_path = None
        self._still_since: Optional[float] = None
        self._still_at = None

    def still(self, now: float, nothing_to_act_on: bool, pose) -> None:
        """The stall rule's feed, each tick: whether what the bridge sent the
        robot this tick is nothing it can act on, and the pose (x, y, yaw in
        radians) or None. Moving past STALL_MOVE_M or STALL_TURN_DEG from where
        the stall began, any real move sent, or no pose starts it over."""
        if not nothing_to_act_on or pose is None or not all(math.isfinite(v) for v in pose):
            self._still_since = None
            return
        at = self._still_at
        if self._still_since is not None and at is not None:
            turned = abs((math.degrees(pose[2] - at[2]) + 180.0) % 360.0 - 180.0)
            if math.hypot(pose[0] - at[0], pose[1] - at[1]) < STALL_MOVE_M and turned < STALL_TURN_DEG:
                return
        self._still_since, self._still_at = now, tuple(pose)

    def stalled_s(self, now: float) -> float:
        """How long the robot has stood with nothing it can act on (0 if not)."""
        return 0.0 if self._still_since is None else now - self._still_since

    def on_path(self, sample, now: float) -> None:
        """A planned-path line (NavLink.last_nav_path); the same object twice
        counts once. Only the planner's failures are judged here. The distance
        still to go is NOT the line's `length_m`: the tree plans once per goal
        (since 2026-11-19) and the relay re-sends that plan every 2 s with its
        original length, so a walk that never replans would read "no progress"
        however far it went (2026-11-26: 4.7 m and 5.0 m walked, both called
        stuck). `measure` takes what is left of the plan from the robot."""
        if sample is None or sample is self._last_path:
            return
        self._last_path = sample
        if sample.planning_failed:
            if self._failing_since is None:
                self._failing_since = now
            return
        self._failing_since = None

    def measure(self, sample, robot, now: float) -> None:
        """The distance still to go: what is left of the latest plan from the
        robot's place on it. Nothing is recorded without a plan or a position
        -- an unknown is not "no progress"."""
        if sample is None or robot is None or len(sample.points) < 2:
            return
        self.distance(now, remaining_length(sample.points, robot))

    def distance(self, now: float, distance_m: Optional[float]) -> None:
        if distance_m is None or not math.isfinite(distance_m):
            return
        self._samples.append((now, float(distance_m)))
        keep_from = now - self.window_s - 10.0
        while len(self._samples) > 2 and self._samples[1][0] < keep_from:
            self._samples.popleft()

    def reason(self, now: float) -> Optional[str]:
        if self.no_route_s > 0 and self._failing_since is not None and now - self._failing_since >= self.no_route_s:
            return "no_route"
        # While the planner fails, standing is no_route's to judge.
        if (self.stall_s > 0 and self._still_since is not None and now - self._still_since >= self.stall_s
                and self._failing_since is None and self._samples and self._samples[-1][1] > NEAR_GOAL_M):
            return "no_progress"
        if self.window_s > 0 and now - self._started >= self.window_s:
            start = now - self.window_s
            ref = None
            recent = []
            for t, d in self._samples:
                if t <= start:
                    ref = d
                else:
                    recent.append(d)
            if ref is not None and recent:
                best = min(recent)
                if best > NEAR_GOAL_M and ref - best < self.min_progress_m:
                    return "no_progress"
        return None


def _project(points: Sequence, p) -> Optional[tuple]:
    """(segment index, fraction along it, distance) of the point on the
    polyline nearest `p`."""
    best = None
    for i, (a, b) in enumerate(zip(points, points[1:], strict=False)):
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg = dx * dx + dy * dy
        u = 0.0 if seg == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg))
        d = math.hypot(a[0] + u * dx - p[0], a[1] + u * dy - p[1])
        if best is None or d < best[2]:
            best = (i, u, d)
    return best


def remaining_length(points: Sequence, p) -> Optional[float]:
    """What is left of the route through `points` from the place on it
    nearest `p`. None for a route of fewer than two points or no position."""
    if p is None or len(points) < 2:
        return None
    i, u, _ = _project(points, p)
    a, b = points[i], points[i + 1]
    left = (1.0 - u) * math.hypot(b[0] - a[0], b[1] - a[1])
    return left + sum(math.hypot(q[0] - o[0], q[1] - o[1]) for o, q in zip(points[i + 1:], points[i + 2:], strict=False))


def stuck_spot(failed_route: Sequence, robot, ahead_m: float = STUCK_AHEAD_M):
    """The spot on the failed route `ahead_m` past the robot's place on it
    (or its end); None with no route or no position."""
    if robot is None or len(failed_route) < 2:
        return None
    i, u, _ = _project(failed_route, robot)
    a, b = failed_route[i], failed_route[i + 1]
    here = (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
    left = ahead_m
    for q in [b, *failed_route[i + 2:]]:
        step = math.hypot(q[0] - here[0], q[1] - here[1])
        if step >= left and step > 0:
            f = left / step
            return (here[0] + f * (q[0] - here[0]), here[1] + f * (q[1] - here[1]))
        left -= step
        here = q
    return (float(here[0]), float(here[1]))


def route_zone_problem(points: Sequence, zone_check: Optional[Callable[[float, float], Optional[str]]],
                       step_m: float = ZONE_STEP_M) -> Optional[str]:
    """The zone gate's reason at the first place along the route it refuses,
    checked every `step_m` and at every point; None when it passes (or with
    no gate)."""
    if zone_check is None:
        return None
    for a, b in zip(points, points[1:], strict=False):
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step_m)))
        for k in range(n):
            why = zone_check(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
            if why is not None:
                return why
    if points:
        return zone_check(points[-1][0], points[-1][1])
    return None


def build_stuck(schema, reason: str, since: str, failed_route: Sequence, stuck_at, answer,
                speed_mps: Optional[float], zone_check=None) -> tuple:
    """(NavStuck, notes): the relay's answer (NavLink RouteOptions, or None
    when there was none) as the wire's NavStuck, zones applied."""
    notes: list[str] = []

    def option(line, option_id):
        problem = route_zone_problem(line.points, zone_check)
        if problem is not None:
            notes.append(f"{line.option_id}: crosses {problem}")
            return None
        est = None if not speed_mps or speed_mps <= 0 else round(line.length_m / speed_mps, 1)
        return schema.NavRouteOption(option_id=option_id, points=list(line.points), length_m=line.length_m,
                                     est_s=est, end=line.end)

    routes, nearest, back = [], None, None
    if answer is not None:
        for line in answer.routes:
            kept = option(line, "AB"[len(routes)]) if len(routes) < 2 else None
            if kept is not None:
                routes.append(kept)
        if not routes and answer.nearest is not None:
            nearest = option(answer.nearest, "nearest")
        if answer.back is not None:
            back = option(answer.back, "back")
        notes.extend(answer.notes)
        if answer.reason:
            notes.append(f"no route to the goal: {answer.reason}")
    at = stuck_at if stuck_at is not None else (failed_route[-1] if failed_route else (0.0, 0.0))
    stuck = schema.NavStuck(
        reason=reason, since=since, decide_by=None,
        failed_route=[(float(x), float(y)) for x, y in failed_route],
        stuck_at=(float(at[0]), float(at[1])), routes=routes, nearest=nearest, back=back)
    return stuck, notes


def auto_choice(stuck) -> Optional[str]:
    """What "auto" walks: A, else the nearest reachable point, else nothing.
    Never `back`. A, not the shortest (until 2026-11-24): A goes through the
    opening at the stuck spot whenever the robot fits (route_options THE
    ROUTES), and B is a way round that only differs from it."""
    if stuck.routes:
        return stuck.routes[0].option_id
    if stuck.nearest is not None:
        return stuck.nearest.option_id
    return None


def describe(stuck) -> str:
    parts = [f"{o.option_id} {o.length_m:.1f} m" for o in stuck.options()]
    return ", ".join(parts) or "no other way"


__all__ = [
    "DECIDE_S", "DEFAULT_POLICY", "MIN_PROGRESS_M", "NO_ROUTE_S", "POLICIES", "PROGRESS_WINDOW_S",
    "STUCK_REASONS", "StuckDetector", "TIMEOUT_REASON", "auto_choice", "build_stuck", "describe",
    "load_stuck_schema", "remaining_length", "route_zone_problem", "stuck_spot",
]
