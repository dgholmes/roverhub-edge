"""Whether a REAL obstacle now blocks the route ahead, and when to ask Nav2
for a new one.

WHY (2026-11-25, Pictlab 11:15, rover-jetson, edge a14690b). The robot ended
nose-to-nose with obstacles that had been on the global costmap 6-40 s
earlier, when it was still 1.5-2.5 m away. The behaviour tree
(nav_stack/behavior_trees/navigate_to_pose_no_backup.xml) plans once per goal
and plans again only after following has failed, so for 49 of 108 snapshots
the route ahead ran into a blocked cell, for 10-23 s, before anything
replanned. Humble's IsPathValid was tried on 2026-11-19 and replanned about
once a second: it counts the INSCRIBED band (0.211 m) along the WHOLE
remaining path, and the lidar's live marks of the desks always touched it.

THE CHECK (blocked_ahead). Along the route the robot follows, from the path
point nearest it, every SAMPLE_STEP_M of arc between LOOK_FROM_M and
LOOK_AHEAD_M: is there a LETHAL cell of the global costmap within
BODY_HALF_WIDTH_M of the path? The first such sample is the answer.
  * LOOK_FROM_M (0.3 m): what is at the robot's own feet is the controller's
    and the collision monitor's business, not a replan's.
  * LOOK_AHEAD_M (3.0 m): the 1.5-2.5 m at which the 2026-11-25 obstacles
    were already marked, with room to spare; past that, marks come and go
    before the robot gets there.
  * BODY_HALF_WIDTH_M (0.18 m), LETHAL only: the body's real half-width is
    0.186. The planner keeps the route's centre >= 0.211 m (inscribed) from
    lethal when it plans, so only a mark that is NEW since the plan can trip
    this, and marks brushing the inscribed band do not. That is the whole
    difference from IsPathValid.

THE HYSTERESIS (RouteWatch). Blocked must hold HOLD_S on every tick (one
clear tick restarts the timer); asks come at most once per MIN_GAP_S; and
after an ask, not again until a NEW plan has arrived -- or REASK_S has
passed without one. reset() on every new goal and when a goal ends.

THE ASK (nav_relay_process.py RE-PLANNING ROUND A NEW OBSTACLE). The relay
re-publishes the current NavigateToPose goal -- the very pose it sent, yaw
included -- with a fresh stamp on GOAL_UPDATE_TOPIC. The tree's GoalUpdater
takes a goal whose stamp is strictly newer than its input goal's, and
GoalUpdatedController sees the changed goal and plans again from where the
robot stands; FollowPath gets the new path as a preemption, without
stopping. GoalUpdater keeps the last update FOREVER, so every goal and
update must be stamped later than the one before it (GoalStamps).

Pure Python, no ROS and no numpy, like tight_spot.py: the relay child feeds
it, and the tests run it on any host.
"""
from __future__ import annotations

import threading
from typing import Optional, Sequence

from tight_spot import LocalGrid, points_along

# geometry_msgs/msg/PoseStamped, read by the tree's GoalUpdater. Its topic is
# the ROS parameter goal_updater_topic, default "goal_update"; the NAV tree
# leaves it unset, so it resolves to /goal_update. QoS: reliable, volatile,
# KeepLast 10 -- rclcpp::SystemDefaultsQoS(), what GoalUpdater subscribes
# with in Humble 1.1.20.
GOAL_UPDATE_TOPIC = "/goal_update"
GOAL_UPDATE_DEPTH = 10
# The global costmap (map frame; what NavFn plans on) and its incremental
# updates. costmap_2d publishes both reliable + transient local, depth 1.
GLOBAL_COSTMAP_TOPIC = "/global_costmap/costmap"
GLOBAL_COSTMAP_UPDATES_TOPIC = "/global_costmap/costmap_updates"
# smoother_server's output: the path FollowPath actually follows. When none
# has arrived since the last /plan, /plan stands in.
SMOOTHED_PATH_TOPIC = "/plan_smoothed"

# THE CHECK (the module doc).
LOOK_FROM_M = 0.3
LOOK_AHEAD_M = 3.0
BODY_HALF_WIDTH_M = 0.18
SAMPLE_STEP_M = 0.05

# THE HYSTERESIS (the module doc). HOLD_S: two ticks at ROUTE_CHECK_HZ, so one
# global costmap update with a passing person's mark in it is not a replan.
# MIN_GAP_S: a replan plus a smoothing takes well under a second here; 4 s
# keeps a mark that the new route cannot avoid from replanning in a loop.
# REASK_S: an ask with no new plan after it was lost, or the planner failed
# and the tree is waiting in recovery: ask again, but slowly.
HOLD_S = 1.0
MIN_GAP_S = 4.0
REASK_S = 8.0
ROUTE_CHECK_HZ = 2.0


def blocked_ahead(grid: LocalGrid, path_xy: "Sequence[Sequence[float]]", robot_xy: "Sequence[float]", *,
                  look_from_m: float = LOOK_FROM_M, look_ahead_m: float = LOOK_AHEAD_M,
                  body_half_width_m: float = BODY_HALF_WIDTH_M) -> "tuple[float, tuple[float, float]] | None":
    """(arc distance, sample (x, y)) of the first point of the route between
    `look_from_m` and `look_ahead_m` ahead of the path point nearest
    `robot_xy` with a LETHAL cell within `body_half_width_m`, or None. All in
    the grid's frame (map). Sampled every SAMPLE_STEP_M of arc."""
    if not path_xy:
        return None
    rx, ry = robot_xy[0], robot_xy[1]
    for arc, (x, y) in points_along(path_xy, rx, ry, look_from_m, look_ahead_m, SAMPLE_STEP_M):
        if grid.nearest_lethal(x, y, body_half_width_m) is not None:
            return arc, (x, y)
    return None


def route_blocked_note(hit: "tuple[float, tuple[float, float]]") -> str:
    """The journal note for an ask (after the relay's "nav relay: ")."""
    d, (x, y) = hit
    return f"route blocked {d:.1f} m ahead at ({x:.2f}, {y:.2f}): asking for a new route"


def route_blocked_line(hit: "tuple[float, tuple[float, float]]") -> dict:
    """The relay's `route_blocked` stdout line for an ask."""
    d, (x, y) = hit
    return {"route_blocked": {"ahead_m": round(d, 2), "at": [round(x, 2), round(y, 2)]}}


class RouteWatch:
    """THE HYSTERESIS in the module doc. update() is fed every check tick;
    it returns the journal note when the relay should ask for a new route
    now, else None. Not thread-safe: the route check tick alone uses it."""

    def __init__(self, hold_s: float = HOLD_S, min_gap_s: float = MIN_GAP_S, reask_s: float = REASK_S) -> None:
        self._hold_s = hold_s
        self._min_gap_s = min_gap_s
        self._reask_s = reask_s
        self.reset()

    def reset(self) -> None:
        """A new goal, or the goal ended: nothing carries over."""
        self._blocked_since: Optional[float] = None
        self._asked_at: Optional[float] = None
        self._asked_plan: object = None

    def update(self, now: float, hit: "tuple[float, tuple[float, float]] | None",
               plan_key: object) -> Optional[str]:
        """`hit`: blocked_ahead() this tick. `plan_key`: what identifies the
        path it was checked against; a different one is a new plan."""
        if hit is None:
            self._blocked_since = None
            return None
        if self._blocked_since is None:
            self._blocked_since = now
        if now - self._blocked_since < self._hold_s - 1e-9:
            return None
        if self._asked_at is not None:
            since = now - self._asked_at
            if since < self._min_gap_s - 1e-9:
                return None
            if plan_key == self._asked_plan and since < self._reask_s - 1e-9:
                return None
        self._asked_at, self._asked_plan = now, plan_key
        return route_blocked_note(hit)


class RoutePaths:
    """The current goal's newest path as the relay received it (an opaque
    payload: raw bytes on the device): /plan_smoothed when one has arrived
    since the last /plan, else /plan. Each arrival gets a key that is never
    reused, the plan_key RouteWatch compares. Thread-safe: the path
    subscriptions, the stdin thread (reset) and the ticks all call in."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._seq = 0
        self._plan: "tuple[int, object] | None" = None
        self._smoothed: "tuple[int, object] | None" = None
        self._since: Optional[float] = None

    def reset(self, since: Optional[float] = None) -> None:
        """A new goal: nothing received before is its path. `since` (ROS
        seconds) is when it began; a path stamped earlier is the previous
        goal's (current() hands it on for the caller to check)."""
        with self._lock:
            self._plan = self._smoothed = None
            self._since = since

    def on_plan(self, payload: object) -> None:
        with self._lock:
            self._seq += 1
            self._plan = (self._seq, payload)

    def on_smoothed(self, payload: object) -> None:
        with self._lock:
            self._seq += 1
            self._smoothed = (self._seq, payload)

    def current(self) -> "tuple[int, object, Optional[float]] | None":
        """(key, payload, since) of the path being followed, or None."""
        with self._lock:
            plan, smoothed = self._plan, self._smoothed
            if smoothed is not None and (plan is None or smoothed[0] > plan[0]):
                chosen = smoothed
            elif plan is not None:
                chosen = plan
            else:
                return None
            return chosen[0], chosen[1], self._since


class GoalStamps:
    """Stamps (nanoseconds) for NavigateToPose goals and goal updates,
    strictly increasing whatever the clock does.

    GoalUpdater keeps the last update it heard for as long as the navigator
    runs, and replaces the goal with it whenever its stamp is strictly newer
    than the goal's. A goal stamped `now` always beats every earlier update
    -- unless the clock steps back (an NTP correction after boot, which this
    Jetson has had), and then the NEW goal would be replaced by an OLD goal's
    pose and the robot would walk somewhere nobody asked for. So each stamp
    is max(now, previous + 1 ns): a later goal is always newer than any
    update before it, and an update always newer than its goal."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._last: Optional[int] = None

    def next(self, now_ns: int) -> int:
        with self._lock:
            ns = int(now_ns)
            if self._last is not None and ns <= self._last:
                ns = self._last + 1
            self._last = ns
            return ns
