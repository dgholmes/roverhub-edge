"""A speed CAP the controller plans under while something is in the body's path (2026-11-24).

    /front_scan_now, /back_scan_now ──speed_cap──▶ /speed_limit ──▶ controller_server (MPPI)

It replaces the collision monitor's `slow_zone`, which multiplied the velocity
by 0.4 AFTER the controller had chosen it. Measured 2026-11-24 13:41, Pictlab,
rover-jetson: with an object in a corridor MPPI asked ~0.1 m/s for 25 s, the
slow zone made that ~0.04, the bridge dropped 397 of 556 ticks as under
joy_trim.NAV_FORWARD_MIN_MPS (0.055 -- deliberately, that drop is how the
approach polygon stops the robot short), the robot stood still, and the
controller reported "Failed to make progress" where a person could have walked
it through. A multiplier after the controller cannot know the bridge has a
floor; a cap BEFORE it can: MPPI then plans under 40 % of its maximum (0.2 m/s
of 0.5) and whatever it asks inside that, ~0.1 m/s in that corridor, reaches
the bridge unscaled and above the floor.

GRADED since 2026-12-07. A flat 40 % for anything in the rectangle held MPPI
to 0.2 m/s on 75 % of the office walk of 2026-12-07 16:43 (a desk 1.4 m ahead
slowed it as much as one 0.3 m ahead), and with turning scaled alike (below)
it could not curve round a corner at walking speed, so it stopped and
pivoted. Now the cap follows the gap from the nose to the nearest thing in the
body's path: limit_percent within full_cap_gap_m (0.5 m), rising in a straight
line to no limit at the rectangle's front (1.12 m from the nose), in
step_percent steps. At every gap the capped speed still stops inside it, with
the collision monitor's approach looking 1.2 s ahead plus the worst coast
(tests/test_footprint_and_zones.py). The hold now covers every step up.

Same shape as the slow zone (nav2_quad.yaml `speed_cap.points`, the one copy):
the rectangle x -0.45 .. +1.50, y +-0.25 in base_link -- the body's own path,
not the corridor. Same trigger: at least `min_points` (4) scan points inside
it, summed over both scans, as the monitor counted them (its max_points 3).

  * Capped: SpeedLimit(percentage=True, speed_limit=speed_limit_percent).
  * Lifted: SpeedLimit(speed_limit=0.0) -- nav2_msgs/SpeedLimit.msg: "When
    no-limit it is set to 0.0" (Humble's NO_SPEED_LIMIT,
    nav2_costmap_2d/costmap_filters/filter_values.hpp) -- only after the
    rectangle has read clear for CLEAR_HOLD_S, so a corridor wall or a chair
    leg flickering at the edge does not flick MPPI between two speed ranges.
  * A scan that has not arrived within source_timeout_s (the monitor's own
    1.0 s), or arrives in a frame other than base_footprint/base_link, counts
    as NOT clear: the cap stays on. Unknown is not clear. (The stop for a dead
    scan is still the bridge's drive gate, nav_supervisor.py; this only keeps
    the robot slow meanwhile, and the node starts capped.)
  * Published on change and repeated every repeat_s, so a controller_server
    that starts (or restarts) after us has the current answer within a second:
    Humble's controller_server subscribes with a plain volatile QoS(10).

What Humble 1.1.20 does with it (read on rover-jetson, 2026-11-24):
controller_server's `speed_limit_topic` (default "speed_limit") ->
speedLimitCallback -> every controller's setSpeedLimit. MPPI's
Optimizer::setSpeedLimit (libmppi_controller.so, disassembled: the percentage
is multiplied by 0.01) scales vx_max, vx_min, vy_max AND wz_max of the base
constraints by the same ratio, and 0.0 restores them. So the cap slows turning
too (wz 1.0 -> 0.4 rad/s, still above the 0.18 turn floor), exactly as the
slow zone's x0.4 did. RPP (controller:=rpp) scales only desired_linear_vel.

Cheap by construction (the Jetson runs at load 6-7 on 6 cores): two ~161-beam
scans at the robot's rate, each one vectorised mask over at most a few hundred
points. The pure logic (rectangle_from_points, scan_xy, count_inside, CapState)
imports no ROS; tests/test_speed_cap.py runs it anywhere.
"""
from __future__ import annotations

import math
import time
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

# nav2_msgs/SpeedLimit: 0.0 means no limit (Humble's NO_SPEED_LIMIT).
NO_LIMIT = 0.0
# How long the body's path must read clear before the cap is lifted.
CLEAR_HOLD_S = 1.0
# Re-send the current answer at least this often, changed or not.
REPEAT_S = 1.0
# How often the node re-decides without a scan arriving (staleness, the hold,
# the repeat). A scan arriving re-decides at once.
TICK_S = 0.2

# Every parameter but `points` (typed, no default: the shape must come from
# nav2_quad.yaml's speed_cap section). rclpy types each by its default and
# refuses an override of another type at start, so tests/test_speed_cap.py
# checks the yaml's values against these.
DEFAULTS = {
    "scan_topics": ["/front_scan_now", "/back_scan_now"],
    "frames": ["base_footprint", "base_link"],
    "min_points": 4,
    "speed_limit_percent": 40.0,
    "body_front_m": 0.38,
    "full_cap_gap_m": 0.5,
    "step_percent": 10.0,
    "clear_hold_s": CLEAR_HOLD_S,
    "source_timeout_s": 1.0,
    "repeat_s": REPEAT_S,
    "speed_limit_topic": "/speed_limit",
    "polygon_pub_topic": "/slow_zone",
}

Rect = Tuple[float, float, float, float]   # x_min, x_max, y_min, y_max


def rectangle_from_points(points: Sequence[float]) -> Rect:
    """(x_min, x_max, y_min, y_max) of a Humble-style flat polygon
    [x1, y1, x2, y2, ...] that is an axis-aligned rectangle in base_link.

    Anything else -- a different count, a skew, a zero width -- is refused
    with ValueError: the node tests a rectangle, and a polygon it would
    silently square off is not the shape the config claims."""
    pts = [float(p) for p in points]
    if len(pts) != 8 or not all(math.isfinite(p) for p in pts):
        raise ValueError(f"speed_cap: points must be 4 finite corners [x1, y1, ..., x4, y4], "
                         f"got {list(points)}")
    xs, ys = pts[0::2], pts[1::2]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    corners = set(zip(xs, ys, strict=True))
    if x0 == x1 or y0 == y1 or corners != {(x0, y0), (x0, y1), (x1, y0), (x1, y1)}:
        raise ValueError(f"speed_cap: points must be an axis-aligned rectangle, got {pts}")
    return x0, x1, y0, y1


def scan_xy(ranges, angle_min: float, angle_increment: float,
            range_min: float, range_max: float) -> np.ndarray:
    """A LaserScan's returns as an (N, 2) array of x, y in the scan's frame.

    Keeps exactly what Humble's collision monitor keeps (Scan::getData):
    range_min <= r <= range_max. NaN and inf fail both comparisons and go."""
    r = np.asarray(ranges, dtype=np.float64)
    if r.size == 0:
        return np.empty((0, 2))
    a = angle_min + angle_increment * np.arange(r.size)
    with np.errstate(invalid="ignore"):
        ok = (r >= range_min) & (r <= range_max)
    r, a = r[ok], a[ok]
    return np.column_stack((r * np.cos(a), r * np.sin(a)))


def count_inside(xy: np.ndarray, rect: Rect) -> int:
    """How many of the points lie inside the rectangle, edges included."""
    if len(xy) == 0:
        return 0
    x0, x1, y0, y1 = rect
    x, y = xy[:, 0], xy[:, 1]
    return int(np.count_nonzero((x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)))


def gaps_inside(xy: np.ndarray, rect: Rect, body_front_m: float, keep: int) -> np.ndarray:
    """How far ahead of the nose each point inside the rectangle is, the
    `keep` nearest, ascending. A point level with the body or behind it (a
    turn in place sweeps the tail) is a gap of 0."""
    if len(xy) == 0 or keep < 1:
        return np.empty(0)
    x0, x1, y0, y1 = rect
    x, y = xy[:, 0], xy[:, 1]
    inside = x[(x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)]
    return np.sort(np.maximum(inside - body_front_m, 0.0))[:keep]


def graded_percent(gap: Optional[float], limit_percent: float, full_cap_gap_m: float,
                   free_gap_m: float, step_percent: float) -> float:
    """The speed limit for the nearest thing `gap` metres ahead of the nose.

    limit_percent at full_cap_gap_m or nearer, rising in a straight line to
    no limit at free_gap_m (the rectangle's front), rounded DOWN to
    step_percent so MPPI is not handed a new range on every scan. None (nothing
    in the path) is no limit."""
    if gap is None:
        return NO_LIMIT
    if gap <= full_cap_gap_m:
        return limit_percent
    if gap >= free_gap_m:
        return NO_LIMIT
    share = (gap - full_cap_gap_m) / (free_gap_m - full_cap_gap_m)
    percent = limit_percent + (100.0 - limit_percent) * share
    percent = max(limit_percent, math.floor(percent / step_percent + 1e-9) * step_percent)
    return NO_LIMIT if percent >= 100.0 else percent


def _as_percent(value: float) -> float:
    return 100.0 if value == NO_LIMIT else value


class CapState:
    """The cap's decision, its hold and its publishing, without ROS.

    Since 2026-12-07 the cap is GRADED by how far ahead the nearest thing in
    the body's path is (graded_percent), where it was 40 % for anything
    anywhere in the rectangle. The nearest is the min_points-th nearest scan
    point, summed over the fresh scans, so a few stray returns still do not
    slow the robot. A lower limit applies at once; a higher one only once
    every answer over the last clear_hold_s allows it (the old hold, now for
    every step up, not only the last).

    Times are seconds on one monotonic clock (the node passes
    time.monotonic()). Starts capped: nothing has been seen yet."""

    def __init__(self, sources: Sequence[str], limit_percent: float, min_points: int,
                 clear_hold_s: float = CLEAR_HOLD_S, source_timeout_s: float = 1.0,
                 repeat_s: float = REPEAT_S, full_cap_gap_m: float = 0.0,
                 free_gap_m: float = 0.0, step_percent: float = 10.0):
        if not sources:
            raise ValueError("speed_cap: no scan sources")
        if not 0.0 < limit_percent < 100.0:
            raise ValueError(f"speed_cap: speed_limit_percent must be in (0, 100), got {limit_percent}")
        if min_points < 1:
            raise ValueError(f"speed_cap: min_points must be >= 1, got {min_points}")
        if clear_hold_s < 0 or source_timeout_s <= 0 or repeat_s <= 0:
            raise ValueError("speed_cap: clear_hold_s >= 0, source_timeout_s > 0 and repeat_s > 0")
        if not (0.0 <= full_cap_gap_m <= free_gap_m) or not 0.0 < step_percent <= 100.0:
            raise ValueError("speed_cap: 0 <= full_cap_gap_m <= free_gap_m and 0 < step_percent <= 100")
        self.sources = tuple(sources)
        self.limit_percent = float(limit_percent)
        self.min_points = int(min_points)
        self.clear_hold_s = float(clear_hold_s)
        self.source_timeout_s = float(source_timeout_s)
        self.repeat_s = float(repeat_s)
        self.full_cap_gap_m = float(full_cap_gap_m)
        self.free_gap_m = float(free_gap_m)
        self.step_percent = float(step_percent)
        self._seen: Dict[str, Tuple[Tuple[float, ...], float]] = {}   # source -> (gaps, when)
        self._history: list = []          # (when, percent) over the last clear_hold_s
        self._published: Optional[float] = None
        self._published_at: Optional[float] = None

    def observe(self, source: str, gaps, now: float) -> None:
        """One scan from `source`: the gaps ahead of the nose of its points
        inside the rectangle (gaps_inside). An int is that many points level
        with the body (gap 0) -- the ungraded form."""
        if source not in self.sources:
            raise KeyError(source)
        if isinstance(gaps, (int, np.integer)):
            gaps = [0.0] * int(gaps)
        self._seen[source] = (tuple(sorted(float(g) for g in gaps))[:self.min_points], float(now))
        self.limit(now)     # a nearer read restarts the hold even if nobody asks

    def stale(self, now: float) -> Tuple[str, ...]:
        """Sources with no scan within source_timeout_s: they read NOT clear."""
        return tuple(s for s in self.sources
                     if s not in self._seen or now - self._seen[s][1] > self.source_timeout_s)

    def _fresh_gaps(self, now: float) -> list:
        return sorted(g for s, (gs, t) in self._seen.items()
                      if now - t <= self.source_timeout_s for g in gs)

    def points(self, now: float) -> int:
        """Points inside the rectangle, summed over the sources still fresh
        (at most min_points per source are kept)."""
        return len(self._fresh_gaps(now))

    def gap(self, now: float) -> Optional[float]:
        """How far ahead of the nose the min_points-th nearest point is, or
        None when fewer than min_points are in the path."""
        gaps = self._fresh_gaps(now)
        return gaps[self.min_points - 1] if len(gaps) >= self.min_points else None

    def blocked(self, now: float) -> bool:
        return bool(self.stale(now)) or self.points(now) >= self.min_points

    def target(self, now: float) -> float:
        """The limit the path asks for this instant, before the hold."""
        if self.stale(now):
            return self.limit_percent
        return graded_percent(self.gap(now), self.limit_percent, self.full_cap_gap_m,
                              self.free_gap_m, self.step_percent)

    def limit(self, now: float) -> float:
        """The speed limit now: the lowest target over the last clear_hold_s
        (as percent, NO_LIMIT counting as 100)."""
        target = _as_percent(self.target(now))
        self._history = [(t, v) for t, v in self._history if now - t < self.clear_hold_s]
        self._history.append((now, target))
        held = min(v for _, v in self._history)
        return NO_LIMIT if held >= 100.0 else held

    @property
    def published(self) -> Optional[float]:
        """The value last returned by to_publish, None before the first."""
        return self._published

    def to_publish(self, now: float) -> Optional[float]:
        """The value to publish now, or None: on a change, and every repeat_s."""
        value = self.limit(now)
        if (self._published is None or value != self._published
                or now - self._published_at >= self.repeat_s):
            self._published, self._published_at = value, now
            return value
        return None


def main(argv=None) -> None:
    import rclpy
    from geometry_msgs.msg import Point32, PolygonStamped
    from nav2_msgs.msg import SpeedLimit
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan

    rclpy.init(args=argv)
    node = Node("speed_cap")
    log = node.get_logger()
    # Every value comes from nav2_quad.yaml's speed_cap section; the shape has
    # no default here, so a launch without the file fails instead of guessing.
    p = {x.name: x.value for x in node.declare_parameters(
        "", [("points", Parameter.Type.DOUBLE_ARRAY), *DEFAULTS.items()])}
    if not p["points"]:
        raise SystemExit("speed_cap: no `points` parameter -- launch it with nav2_quad.yaml")
    rect = rectangle_from_points(p["points"])
    topics = list(p["scan_topics"])
    frames = set(p["frames"])
    nose = p["body_front_m"]
    if not 0.0 < nose < rect[1]:
        raise SystemExit(f"speed_cap: body_front_m {nose} must be inside the rectangle's front {rect[1]}")
    state = CapState(topics, p["speed_limit_percent"], p["min_points"], p["clear_hold_s"],
                     p["source_timeout_s"], p["repeat_s"], full_cap_gap_m=p["full_cap_gap_m"],
                     free_gap_m=rect[1] - nose, step_percent=p["step_percent"])

    # The robot's scans are best effort; a reliable reader would never match.
    sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST, depth=5)
    # controller_server subscribes with rclcpp::QoS(10): reliable, volatile.
    limit_pub = node.create_publisher(SpeedLimit, p["speed_limit_topic"],
                                      QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                                 history=HistoryPolicy.KEEP_LAST, depth=10))
    # The rectangle, drawn where the monitor used to draw the slow zone, so
    # RViz and scripts/nav_check.sh still find /slow_zone.
    polygon_pub = node.create_publisher(PolygonStamped, p["polygon_pub_topic"], 1)
    polygon = PolygonStamped()
    polygon.header.frame_id = "base_link"
    x0, x1, y0, y1 = rect
    polygon.polygon.points = [Point32(x=float(x), y=float(y), z=0.0)
                              for x, y in ((x1, y1), (x1, y0), (x0, y0), (x0, y1))]

    last_warned = {"stale": -math.inf, "frame": -math.inf}

    def tick() -> None:
        now = time.monotonic()
        before = state.published
        value = state.to_publish(now)
        if value is None:
            return
        stamp = node.get_clock().now().to_msg()
        msg = SpeedLimit()
        msg.header.stamp = stamp
        msg.percentage = True
        msg.speed_limit = float(value)
        limit_pub.publish(msg)
        polygon.header.stamp = stamp
        polygon_pub.publish(polygon)
        if value != before:
            stale = state.stale(now)
            if value != NO_LIMIT:
                gap = state.gap(now)
                why = (f"no scan from {', '.join(stale)}" if stale
                       else "held" if gap is None
                       else f"nearest in the body's path {gap:.2f} m ahead of the nose")
                log.info(f"speed cap: {value:g} % ({why})")
            else:
                log.info(f"speed cap OFF: the body's path clear for {state.clear_hold_s:g} s")
        stale = state.stale(now)
        if stale and now - last_warned["stale"] >= 5.0:
            last_warned["stale"] = now
            log.warning(f"speed cap held: no scan within {state.source_timeout_s:g} s "
                        f"from {', '.join(stale)}")

    def subscribe(topic: str) -> None:
        def on_scan(msg: LaserScan) -> None:
            now = time.monotonic()
            if msg.header.frame_id.lstrip("/") not in frames:
                # Not counted: the source goes stale and the cap stays on.
                if now - last_warned["frame"] >= 5.0:
                    last_warned["frame"] = now
                    log.warning(f"speed_cap: {topic} is in frame '{msg.header.frame_id}', "
                                f"not one of {sorted(frames)} -- ignored, cap held")
                return
            xy = scan_xy(msg.ranges, msg.angle_min, msg.angle_increment,
                         msg.range_min, msg.range_max)
            state.observe(topic, gaps_inside(xy, rect, nose, state.min_points), now)
            tick()

        node.create_subscription(LaserScan, topic, on_scan, sensor_qos)

    for topic in topics:
        subscribe(topic)
    node.create_timer(TICK_S, tick)
    log.info(f"speed_cap: {', '.join(topics)} -> {p['speed_limit_topic']}; "
             f"{p['speed_limit_percent']:g} % for something within {p['full_cap_gap_m']:g} m "
             f"of the nose, rising to no limit at {x1 - nose:g} m (x {x0:g}..{x1:g}, "
             f"y {y0:g}..{y1:g} in base_link, >= {p['min_points']} points); a step up "
             f"after {p['clear_hold_s']:g} s")
    tick()

    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # the normal way launch, systemd and Ctrl-C stop a node
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
