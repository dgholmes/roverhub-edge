"""The speed cap the controller plans under (2026-11-24), without ROS.

Measured 2026-11-24 13:41, Pictlab, rover-jetson: with an object in a corridor
MPPI asked ~0.1 m/s for 25 s, the collision monitor's slow zone (x0.4 AFTER the
controller) made that ~0.04, the bridge dropped 397 of 556 ticks as under
joy_trim.NAV_FORWARD_MIN_MPS (0.055), the robot stood still, and the controller
reported "Failed to make progress". The slow zone is now nav_stack/speed_cap.py:
the same rectangle, published as nav2_msgs/SpeedLimit, which controller_server
hands to MPPI's setSpeedLimit -- so MPPI plans under 0.2 m/s and its asks reach
the bridge unscaled.

These pin the node's pure logic (rectangle, scan points, the hold, publishing
on change), that its configuration and controller_server's agree, that it is
launched and installed, and the progress checker's arithmetic for a creep.
"""
import ast
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from nav_stack.speed_cap import (CLEAR_HOLD_S, DEFAULTS, NO_LIMIT, CapState, count_inside,
                                 gaps_inside, graded_percent, rectangle_from_points, scan_xy)

NAV_STACK = Path(__file__).resolve().parents[1]
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"
MPPI = NAV_STACK / "config" / "controller_mppi.yaml"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SETUP = NAV_STACK / "setup.py"
PACKAGE = NAV_STACK / "package.xml"
JOY_TRIM = NAV_STACK.parent / "robot_bridge" / "joy_trim.py"

SOURCES = ("/front_scan_now", "/back_scan_now")
# MPPI's ask in the Pictlab corridor, 2026-11-24 (the bag behind this change).
CORRIDOR_ASK_MPS = 0.1


def _joy_trim(name):
    # The literal from the bridge's source: importing joy_trim needs its path.
    tree = ast.parse(JOY_TRIM.read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == name
                                                for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f"robot_bridge/joy_trim.py has no {name}")


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def cap(params):
    return params["speed_cap"]["ros__parameters"]


@pytest.fixture(scope="module")
def controller(params):
    return params["controller_server"]["ros__parameters"]


def _state(**kw):
    args = dict(sources=SOURCES, limit_percent=40.0, min_points=4, clear_hold_s=1.0,
                source_timeout_s=1.0, repeat_s=1.0)
    args.update(kw)
    return CapState(**args)


def _both(state, count, now):
    # Both scans at once. Calls more than source_timeout_s apart read the
    # other scan as silent, as they should: the robot's scans come at ~10 Hz.
    state.observe(SOURCES[0], count, now)
    state.observe(SOURCES[1], 0, now)


# ---- the rectangle ---------------------------------------------------------------------

RECT = rectangle_from_points([1.50, 0.25, 1.50, -0.25, -0.45, -0.25, -0.45, 0.25])


def test_the_rectangle_is_read_from_humbles_flat_polygon_form():
    assert RECT == (-0.45, 1.50, -0.25, 0.25)
    # Corner order does not matter.
    assert rectangle_from_points([-0.45, 0.25, 1.5, -0.25, 1.5, 0.25, -0.45, -0.25]) == RECT


@pytest.mark.parametrize("points", [
    [1.0, 0.25, 1.0, -0.25, -0.45, -0.25],                        # three corners
    [1.5, 0.25, 1.5, -0.25, -0.45, -0.3, -0.45, 0.25],            # not axis-aligned
    [1.5, 0.25, 1.5, 0.25, -0.45, 0.25, -0.45, 0.25],             # zero width
    [1.5, 0.25, 1.5, -0.25, -0.45, -0.25, float("nan"), 0.25],
    [1.5, 0.25, 1.5, -0.25, 1.5, -0.25, -0.45, 0.25],             # a repeated corner
])
def test_anything_but_an_axis_aligned_rectangle_is_refused(points):
    with pytest.raises(ValueError):
        rectangle_from_points(points)


# ---- scan points ------------------------------------------------------------------------

def test_scan_points_are_polar_to_cartesian_in_the_scans_frame():
    xy = scan_xy([1.0, 2.0], angle_min=0.0, angle_increment=math.pi / 2,
                 range_min=0.1, range_max=5.0)
    assert xy == pytest.approx(np.array([[1.0, 0.0], [0.0, 2.0]]), abs=1e-12)


def test_scan_points_keep_what_the_collision_monitor_keeps():
    # Humble's Scan::getData: range_min <= r <= range_max. NaN and inf go.
    xy = scan_xy([0.05, 0.1, float("nan"), float("inf"), 3.5, 3.6], angle_min=0.0,
                 angle_increment=0.0, range_min=0.1, range_max=3.5)
    assert sorted(xy[:, 0].tolist()) == pytest.approx([0.1, 3.5])


def test_an_empty_scan_has_no_points():
    assert scan_xy([], 0.0, 0.01, 0.1, 3.5).shape == (0, 2)
    assert count_inside(np.empty((0, 2)), RECT) == 0


def test_counting_is_inside_the_rectangle_edges_included():
    pts = np.array([[0.0, 0.0],      # body centre
                    [1.50, 0.25],    # the far corner, on the edge
                    [1.51, 0.0],     # just past the front
                    [0.5, 0.26],     # just beside the path: a corridor wall
                    [-0.45, -0.25],  # the rear corner
                    [-0.46, 0.0]])   # just behind
    assert count_inside(pts, RECT) == 3


def test_a_corridor_wall_beside_the_path_is_not_counted():
    # Pictlab's corridors are 1-1.5 m: walls at +-0.5 m from the centre line.
    # A front scan of them -- 161 beams over 73.8 deg, as the robot's -- puts
    # nothing in a rectangle +-0.25 m wide.
    angles = np.linspace(-math.radians(36.9), math.radians(36.9), 161)
    ranges = np.minimum(0.5 / np.abs(np.sin(angles) + 1e-12), 3.5)
    xy = scan_xy(ranges, angles[0], angles[1] - angles[0], 0.05, 3.5)
    assert count_inside(xy, RECT) == 0


def test_a_box_in_the_path_is_counted():
    # A 0.3 m wide box 1.2 m ahead, seen by the same front scan.
    angles = np.linspace(-math.radians(36.9), math.radians(36.9), 161)
    ranges = np.where(np.abs(1.2 * np.tan(angles)) <= 0.15, 1.2 / np.cos(angles), np.inf)
    xy = scan_xy(ranges, angles[0], angles[1] - angles[0], 0.05, 3.5)
    assert count_inside(xy, RECT) >= 4


# ---- the decision and its hold ------------------------------------------------------------

def test_it_starts_capped_because_nothing_has_been_seen():
    s = _state()
    assert s.limit(0.0) == 40.0
    assert set(s.stale(0.0)) == set(SOURCES)


def test_points_in_the_path_cap_at_once():
    s = _state()
    _both(s, 0, 0.0)
    _both(s, 0, 1.0)
    assert s.limit(1.0) == NO_LIMIT
    _both(s, 4, 1.1)
    assert s.limit(1.1) == 40.0


def test_fewer_than_min_points_do_not_cap():
    # The slow zone acted on MORE than max_points 3: noise of a few returns
    # does not slow the robot.
    s = _state()
    _both(s, 0, 0.0)
    _both(s, 0, 0.8)
    _both(s, 3, 1.5)
    assert s.limit(1.5) == NO_LIMIT


def test_points_are_summed_over_both_scans():
    s = _state()
    s.observe(SOURCES[0], 2, 0.0)
    s.observe(SOURCES[1], 2, 0.0)
    assert s.points(0.0) == 4 and s.blocked(0.0)


def test_the_cap_is_lifted_only_after_the_path_has_read_clear_for_the_hold():
    s = _state()
    _both(s, 10, 0.0)
    assert s.limit(0.0) == 40.0
    _both(s, 0, 0.1)
    assert s.limit(0.1) == 40.0                     # just cleared
    _both(s, 0, 0.9)
    assert s.limit(0.9) == 40.0                     # 0.9 s since the last blocked read
    _both(s, 0, 1.0)
    assert s.limit(1.0) == NO_LIMIT                 # 1.0 s: lifted


def test_a_flicker_inside_the_hold_restarts_it():
    s = _state()
    _both(s, 10, 0.0)
    s.limit(0.0)
    _both(s, 0, 0.5)
    s.limit(0.5)
    _both(s, 5, 0.9)                                # the wall corner blinks back in
    assert s.limit(0.9) == 40.0
    _both(s, 0, 1.5)
    assert s.limit(1.5) == 40.0                     # 0.6 s after the blink
    _both(s, 0, 2.0)
    assert s.limit(2.0) == NO_LIMIT                 # 1.1 s after it


def test_a_silent_scan_holds_the_cap():
    # Unknown is not clear: a scan older than source_timeout_s (the monitor's
    # own 1.0 s) keeps the robot slow. The stop for a dead scan is the
    # bridge's drive gate; this keeps it slow meanwhile.
    s = _state()
    _both(s, 0, 0.0)
    assert s.limit(1.0) == NO_LIMIT
    s.observe(SOURCES[0], 0, 2.0)                   # the back scan last seen at 0.0
    assert s.stale(2.0) == (SOURCES[1],)
    assert s.limit(2.0) == 40.0
    # and its old count no longer counts
    s2 = _state()
    _both(s2, 0, 0.0)
    s2.observe(SOURCES[1], 9, 0.0)
    s2.observe(SOURCES[0], 0, 1.5)
    assert s2.points(1.5) == 0


def test_an_unknown_source_is_a_bug_not_data():
    with pytest.raises(KeyError):
        _state().observe("/scan", 1, 0.0)


@pytest.mark.parametrize("kw", [dict(limit_percent=0.0), dict(limit_percent=100.0),
                                dict(min_points=0), dict(sources=()),
                                dict(repeat_s=0.0), dict(source_timeout_s=0.0),
                                dict(clear_hold_s=-1.0)])
def test_a_meaningless_setting_is_refused(kw):
    with pytest.raises(ValueError):
        _state(**kw)


# ---- graded by the gap (2026-12-07) ---------------------------------------------------------

NOSE = 0.38
FREE = 1.50 - NOSE


def _graded(**kw):
    return _state(full_cap_gap_m=0.5, free_gap_m=FREE, step_percent=10.0, **kw)


def _ahead(state, gap, now, n=4):
    state.observe(SOURCES[0], [gap] * n, now)
    state.observe(SOURCES[1], [], now)


def test_the_gap_is_measured_from_the_nose_and_beside_the_body_is_zero():
    pts = np.array([[1.0, 0.0], [0.2, 0.1], [-0.4, 0.0], [1.3, 0.24], [1.6, 0.0], [0.9, 0.3]])
    assert gaps_inside(pts, RECT, NOSE, 10).tolist() == pytest.approx([0.0, 0.0, 0.62, 0.92])
    assert gaps_inside(pts, RECT, NOSE, 2).tolist() == [0.0, 0.0]
    assert gaps_inside(np.empty((0, 2)), RECT, NOSE, 4).size == 0


@pytest.mark.parametrize("gap, percent", [
    (None, NO_LIMIT), (0.0, 40.0), (0.5, 40.0), (0.6, 40.0), (0.65, 50.0), (0.81, 70.0),
    (1.0, 80.0), (1.11, 90.0), (FREE, NO_LIMIT), (3.0, NO_LIMIT),
])
def test_the_ramp(gap, percent):
    assert graded_percent(gap, 40.0, 0.5, FREE, 10.0) == percent


def test_the_ramp_rounds_down_and_never_below_the_floor():
    values = [graded_percent(0.5 + i * 0.001, 40.0, 0.5, FREE, 10.0) for i in range(621)]
    assert all(v == NO_LIMIT or (40.0 <= v < 100.0 and v % 10.0 == 0.0) for v in values)
    assert values == sorted(values, key=lambda v: 100.0 if v == NO_LIMIT else v)


def test_the_min_points_th_nearest_sets_the_gap():
    # Three stray returns close in do not cap; the fourth point decides.
    s = _graded()
    for now in (0.0, 1.0):                          # (it starts capped for the hold)
        s.observe(SOURCES[0], [0.1, 0.1, 0.1, 1.1], now)
        s.observe(SOURCES[1], [], now)
    assert s.gap(1.0) == pytest.approx(1.1)
    assert s.limit(1.0) == 90.0


def test_a_nearer_thing_slows_at_once_and_a_further_one_waits_the_hold():
    s = _graded()
    _ahead(s, 1.1, 0.0)
    _ahead(s, 1.1, 1.0)
    assert s.limit(1.0) == 90.0
    _ahead(s, 0.65, 1.1)
    assert s.limit(1.1) == 50.0                     # nearer: at once
    _ahead(s, 1.1, 1.5)
    assert s.limit(1.5) == 50.0                     # further: held
    _ahead(s, 1.1, 2.1)
    assert s.limit(2.1) == 90.0                     # 1.0 s after the 50 % read
    _ahead(s, 1.1, 2.2, n=0)                        # the path clears
    assert s.limit(2.2) == 90.0
    _ahead(s, 1.1, 3.15, n=0)
    assert s.limit(3.15) == NO_LIMIT


def test_graded_a_silent_scan_still_holds_the_full_cap():
    s = _graded()
    _ahead(s, 1.1, 0.0)
    assert s.limit(1.0) == 90.0
    s.observe(SOURCES[0], [1.1] * 4, 2.0)
    assert s.limit(2.0) == 40.0


@pytest.mark.parametrize("kw", [dict(full_cap_gap_m=1.0, free_gap_m=0.5),
                                dict(full_cap_gap_m=-0.1, free_gap_m=0.5),
                                dict(step_percent=0.0)])
def test_a_meaningless_ramp_is_refused(kw):
    with pytest.raises(ValueError):
        _state(**kw)


# ---- publishing ---------------------------------------------------------------------------

def test_it_publishes_on_change_and_repeats_once_a_second():
    s = _state()
    assert s.to_publish(0.0) == 40.0                # first answer, at once
    assert s.published == 40.0
    _both(s, 0, 0.1)
    assert s.to_publish(0.1) is None                # same answer (held), too soon
    assert s.to_publish(0.5) is None
    _both(s, 0, 0.6)
    assert s.to_publish(1.0) == 40.0                # the repeat
    _both(s, 0, 1.15)
    assert s.to_publish(1.15) == NO_LIMIT           # lifted: a change goes out at once
    assert s.to_publish(1.6) is None
    _both(s, 6, 1.7)
    assert s.to_publish(1.7) == 40.0                # capped again: at once
    assert s.to_publish(1.8) is None


def test_no_limit_is_nav2s_zero():
    # nav2_msgs/SpeedLimit.msg: "When no-limit it is set to 0.0"; Humble's
    # NO_SPEED_LIMIT (filter_values.hpp) is 0.0, and MPPI restores its base
    # constraints on exactly that value.
    assert NO_LIMIT == 0.0
    assert CLEAR_HOLD_S == 1.0


# ---- configuration, one source of truth ---------------------------------------------------

def test_the_controller_reads_the_topic_the_cap_publishes(cap, controller):
    assert controller["speed_limit_topic"] == cap["speed_limit_topic"] == "/speed_limit"


def test_the_cap_reads_the_scans_the_monitor_reads(params, cap):
    cm = params["collision_monitor"]["ros__parameters"]
    assert cap["scan_topics"] == [cm[s]["topic"] for s in cm["observation_sources"]]
    assert cap["source_timeout_s"] == cm["source_timeout"]
    # The robot's scans are in base_footprint, a zero static child of base_link
    # (nav.launch.py); the rectangle is in base_link.
    assert set(cap["frames"]) == {"base_footprint", "base_link"}


def test_the_shape_lives_only_in_the_cap(params, cap):
    cm = params["collision_monitor"]["ros__parameters"]
    assert "slow_zone" not in cm and cm["polygons"] == ["footprint_approach"]
    rectangle_from_points(cap["points"])            # a rectangle the node accepts


def test_every_yaml_value_has_the_type_the_node_declares(cap):
    # rclpy types a parameter by its default and refuses an override of
    # another type at start; the node would crash-loop under respawn.
    assert set(cap) == set(DEFAULTS) | {"points"}
    for name, default in DEFAULTS.items():
        assert type(cap[name]) is type(default), name
        if isinstance(default, list):
            assert all(isinstance(v, str) for v in cap[name]), name
    assert all(type(v) is float for v in cap["points"])     # DOUBLE_ARRAY


def test_the_cap_turns_the_corridor_ask_into_a_step(cap, controller):
    """The 2026-11-24 failure, as arithmetic: the old x0.4 put MPPI's ~0.1 m/s
    under the bridge's drop; under the cap the ask is inside MPPI's capped
    range, so it reaches the bridge as it is, above the drop and the resume."""
    ratio = cap["speed_limit_percent"] / 100.0
    vx_max = yaml.safe_load(MPPI.read_text(encoding="utf-8"))[
        "controller_server"]["ros__parameters"]["FollowPath"]["vx_max"]
    drop, resume = _joy_trim("NAV_FORWARD_MIN_MPS"), _joy_trim("NAV_FORWARD_RESUME_MPS")
    assert ratio * CORRIDOR_ASK_MPS < drop                # what the slow zone did
    assert CORRIDOR_ASK_MPS <= ratio * vx_max             # not clipped by the cap
    assert CORRIDOR_ASK_MPS >= resume >= drop             # steps, and restarts


# ---- patience: the progress checker -------------------------------------------------------

def test_a_creep_that_steps_is_progress(controller):
    """SimpleProgressChecker fails a robot that has not moved
    required_movement_radius within movement_time_allowance. Any speed the
    bridge actually steps at (>= NAV_FORWARD_MIN_MPS) covers the radius in a
    small fraction of the allowance; what fails it is a robot that stands."""
    pc = controller["progress_checker"]
    assert pc["plugin"] == "nav2_controller::SimpleProgressChecker"
    radius, allowance = pc["required_movement_radius"], pc["movement_time_allowance"]
    assert allowance >= 20.0
    assert 0.1 <= radius <= 0.3
    drop = _joy_trim("NAV_FORWARD_MIN_MPS")
    assert radius / allowance <= drop / 3                 # 0.015 m/s needed
    assert radius / CORRIDOR_ASK_MPS <= allowance / 5     # 3 s at the corridor ask


# ---- launched and installed ---------------------------------------------------------------

def _nodes():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    out = []
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "Node":
            kw = {}
            for k in call.keywords:
                try:
                    kw[k.arg] = ast.literal_eval(k.value)
                except (ValueError, TypeError):
                    kw[k.arg] = ast.unparse(k.value)
            out.append(kw)
    return out


def test_it_is_launched_with_the_nav2_servers_and_respawned():
    (node,) = [n for n in _nodes() if n.get("executable") == "speed_cap"]
    assert node["package"] == "nav_stack" and node["name"] == "speed_cap"
    assert node["parameters"] == "[params]"
    assert node["respawn"] is True and 0 < node["respawn_delay"] <= 2.0
    # Inside the nav2 group, beside controller_server: nothing else reads it.
    source = LAUNCH.read_text(encoding="utf-8")
    group = source[source.index("GroupAction("):]
    assert 'executable="speed_cap"' in group


def test_it_is_installed_as_a_console_script():
    assert '"speed_cap = nav_stack.speed_cap:main"' in SETUP.read_text(encoding="utf-8")
    xml = PACKAGE.read_text(encoding="utf-8")
    assert "<exec_depend>nav2_msgs</exec_depend>" in xml
    assert "<exec_depend>geometry_msgs</exec_depend>" in xml


def test_the_module_imports_without_ros():
    import nav_stack.speed_cap as m
    assert not any(name.startswith(("rclpy", "nav2_msgs")) for name in vars(m))
