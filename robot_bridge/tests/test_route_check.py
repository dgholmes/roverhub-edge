"""Re-planning round a new obstacle (route_check.py; nav_relay_process.py
RE-PLANNING ROUND A NEW OBSTACLE, 2026-11-25): the check along the route
ahead, the hysteresis, the followed path, the stamp rule, the line to the
bridge, its log and the walk scorecard's "re-routed N". The ROS half needs
Nav2; what can be is pinned in the source."""
import logging
import pathlib

import pytest

import nav_relay_process as relay
import route_check
from nav_link import RouteBlocked
from route_check import (
    BODY_HALF_WIDTH_M,
    HOLD_S,
    LOOK_AHEAD_M,
    LOOK_FROM_M,
    MIN_GAP_S,
    REASK_S,
    GoalStamps,
    RoutePaths,
    RouteWatch,
    blocked_ahead,
    route_blocked_line,
    route_blocked_note,
)
from test_nav_link import Clock, make, settle
from test_nav_supervisor import rig  # noqa: F401 -- the fixture
from tight_spot import LETHAL, LocalGrid
from walk_score import WalkScorer

SOURCE = pathlib.Path(relay.__file__).read_text(encoding="utf-8")

RES = 0.05


def grid_with(cells, values=None, size=200, origin=(-1.0, -5.0, 0.0)):
    """A size x size grid at 5 cm, free but for LETHAL (or `values`) at the
    given (x, y) points' cells. The default spans x -1..9, y -5..5, so
    x = 0.025 + 0.05 k (and y likewise) is a cell's centre."""
    data = [0] * (size * size)
    ox, oy, _ = origin
    for i, (x, y) in enumerate(cells):
        col, row = int((x - ox) // RES), int((y - oy) // RES)
        data[row * size + col] = LETHAL if values is None else values[i]
    return LocalGrid(data, size, size, RES, origin)


# A straight route along y = 0.025 (a row of cell centres) from x = 0.025.
Y0 = 0.025
ROUTE = [(0.025 + 0.05 * i, Y0) for i in range(121)]      # 6 m
ROBOT = (0.025, Y0)


# --- the check -------------------------------------------------------------------------


def test_the_numbers_are_the_specs():
    assert (LOOK_FROM_M, LOOK_AHEAD_M, BODY_HALF_WIDTH_M) == (0.3, 3.0, 0.18)
    assert (HOLD_S, MIN_GAP_S, REASK_S) == (1.0, 4.0, 8.0)
    assert route_check.SAMPLE_STEP_M <= 0.05
    assert route_check.ROUTE_CHECK_HZ == 2.0
    # The body's real half-width is 0.186; the planner keeps the route's
    # centre >= the inscribed 0.211 from lethal: only a NEW mark trips 0.18.
    assert BODY_HALF_WIDTH_M < 0.186 < 0.211


def test_a_new_mark_on_the_route_is_found_at_its_first_sample():
    hit = blocked_ahead(grid_with([(1.025, Y0)]), ROUTE, ROBOT)    # a cell's centre
    # Samples every 0.05 m from 0.3 m: the first within 0.18 m of the cell's
    # centre is 0.15 m short of it, 0.85 m along.
    assert hit is not None
    d, (hx, hy) = hit
    assert d == pytest.approx(0.85)
    assert (hx, hy) == pytest.approx((0.875, Y0))


def test_the_first_of_several_marks_is_the_answer():
    hit = blocked_ahead(grid_with([(2.525, Y0), (1.525, Y0)]), ROUTE, ROBOT)
    assert hit[0] == pytest.approx(1.35)


def test_what_is_at_the_robots_feet_is_the_controllers():
    # 0.1 m ahead: the nearest sample (0.3 m) is 0.2 m from it.
    assert blocked_ahead(grid_with([(0.125, Y0)]), ROUTE, ROBOT) is None
    # Behind the robot: the walk starts at the path point nearest it.
    assert blocked_ahead(grid_with([(1.025, Y0)]), ROUTE, (1.6, Y0 + 0.3)) is None


def test_past_3_m_is_not_looked_at():
    assert blocked_ahead(grid_with([(3.325, Y0)]), ROUTE, ROBOT) is None   # 0.25 past the last sample
    hit = blocked_ahead(grid_with([(3.175, Y0)]), ROUTE, ROBOT)
    assert hit is not None and hit[0] <= LOOK_AHEAD_M + 1e-9


def test_a_mark_beside_the_route_counts_within_018_m_only():
    # 0.15 m beside the route: in the body's way.
    assert blocked_ahead(grid_with([(1.025, Y0 + 0.15)]), ROUTE, ROBOT) is not None
    # 0.20 m beside: the planner left it there (inscribed 0.211): not new.
    assert blocked_ahead(grid_with([(1.025, Y0 + 0.20)]), ROUTE, ROBOT) is None
    assert blocked_ahead(grid_with([(1.025, Y0 - 0.20)]), ROUTE, ROBOT) is None


def test_only_lethal_counts_not_the_inscribed_band_or_inflation():
    for value in (99, 98, 50, -1):
        assert blocked_ahead(grid_with([(1.025, Y0)], values=[value]), ROUTE, ROBOT) is None, value


def test_a_bend_is_followed_along_its_arc():
    # 1 m along x, then up +y: a mark on the second leg 0.5 m up is ~1.35 m along.
    bend = [(0.025 + 0.05 * i, Y0) for i in range(21)] + [(1.025, Y0 + 0.05 * j) for j in range(1, 41)]
    hit = blocked_ahead(grid_with([(1.025, Y0 + 0.5)]), bend, ROBOT)
    assert hit is not None
    assert hit[0] == pytest.approx(1.35)
    assert hit[1] == pytest.approx((1.025, Y0 + 0.35))


def test_no_path_or_a_path_that_ends_before_the_window_is_not_blocked():
    grid = grid_with([(1.025, Y0)])
    assert blocked_ahead(grid, [], ROBOT) is None
    assert blocked_ahead(grid, [(0.025, Y0), (0.2, Y0)], ROBOT) is None


def test_a_mark_just_past_the_goal_is_found_before_the_paths_end():
    short = [(0.025, Y0), (1.0, Y0)]
    hit = blocked_ahead(grid_with([(1.125, Y0)]), short, ROBOT)
    assert hit is not None and hit[0] == pytest.approx(0.95)


# --- the hysteresis --------------------------------------------------------------------

HIT = (1.84, (3.2, -1.05))


def ticks(w, start, end, hit, key, dt=0.5):
    """update() every `dt` from `start` to `end` inclusive; the notes."""
    out = []
    n = int(round((end - start) / dt))
    for i in range(n + 1):
        note = w.update(start + i * dt, hit, key)
        if note is not None:
            out.append((start + i * dt, note))
    return out


def test_blocked_must_hold_1_s():
    w = RouteWatch()
    assert w.update(0.0, HIT, 1) is None
    assert w.update(0.5, HIT, 1) is None
    assert w.update(1.0, HIT, 1) == "route blocked 1.8 m ahead at (3.20, -1.05): asking for a new route"


def test_one_clear_tick_restarts_the_hold():
    w = RouteWatch()
    w.update(0.0, HIT, 1)
    w.update(0.5, None, 1)
    assert w.update(1.0, HIT, 1) is None
    assert w.update(1.5, HIT, 1) is None
    assert w.update(2.0, HIT, 1) is not None


def test_after_an_ask_a_new_plan_may_ask_again_but_not_within_4_s():
    w = RouteWatch()
    assert [t for t, _ in ticks(w, 0.0, 1.0, HIT, 1)] == [1.0]
    # A new plan at 1.5, still blocked: not before 5.0.
    assert [t for t, _ in ticks(w, 1.5, 6.0, HIT, 2)] == [5.0]


def test_without_a_new_plan_it_asks_again_only_after_8_s():
    w = RouteWatch()
    asks = [t for t, _ in ticks(w, 0.0, 20.0, HIT, 1)]
    assert asks == [1.0, 9.0, 17.0]


def test_a_new_plan_that_clears_the_route_asks_nothing_more():
    w = RouteWatch()
    ticks(w, 0.0, 1.0, HIT, 1)
    assert ticks(w, 1.5, 30.0, None, 2) == []


def test_reset_forgets_the_hold_and_the_last_ask():
    w = RouteWatch()
    ticks(w, 0.0, 1.0, HIT, 1)
    w.reset()                                   # a new goal
    assert w.update(1.5, HIT, 1) is None        # the hold starts again...
    assert w.update(2.5, HIT, 1) is not None    # ...and no gap or plan is owed


def test_the_note_and_the_line():
    hit = (1.8449, (3.2049, -1.0451))
    assert route_blocked_note(hit) == "route blocked 1.8 m ahead at (3.20, -1.05): asking for a new route"
    assert route_blocked_line(hit) == {"route_blocked": {"ahead_m": 1.84, "at": [3.2, -1.05]}}


# --- the followed path -----------------------------------------------------------------


def test_the_smoothed_path_wins_only_when_newer_than_the_plan():
    paths = RoutePaths()
    assert paths.current() is None
    paths.reset(10.0)
    paths.on_plan("plan-1")
    k1, payload, since = paths.current()
    assert (payload, since) == ("plan-1", 10.0)
    paths.on_smoothed("smooth-1")
    k2, payload, _ = paths.current()
    assert payload == "smooth-1" and k2 != k1
    paths.on_plan("plan-2")                    # a replan: its smoothing not here yet
    k3, payload, _ = paths.current()
    assert payload == "plan-2" and k3 not in (k1, k2)
    paths.on_smoothed("smooth-2")
    assert paths.current()[1] == "smooth-2"


def test_a_smoothed_path_alone_is_used_and_reset_forgets_both():
    paths = RoutePaths()
    paths.on_smoothed("s")
    assert paths.current()[1] == "s"
    key = paths.current()[0]
    paths.reset(5.0)
    assert paths.current() is None
    paths.on_plan("p")
    assert paths.current()[0] != key            # keys are never reused


# --- the stamp rule --------------------------------------------------------------------


def test_stamps_always_increase_even_if_the_clock_steps_back():
    stamps = GoalStamps()
    assert stamps.next(1_000) == 1_000
    assert stamps.next(5_000) == 5_000          # an update
    assert stamps.next(5_000) == 5_001          # a goal in the same nanosecond
    assert stamps.next(2_000) == 5_002          # the clock stepped back
    assert stamps.next(9_000) == 9_000


def test_every_goal_and_update_is_stamped_through_goal_stamps():
    # stamped() still stamps now; goal_stamped() is that, made strictly later
    # than the stamp before it.
    assert "msg.header.stamp = node.get_clock().now().to_msg()" in SOURCE
    assert "goal_stamps.next(node.get_clock().now().nanoseconds)" in SOURCE
    # The NavigateToPose goal, under the lock, recorded as sent...
    assert ("        with state_lock:\n"
            "            request.pose = goal_stamped(x, y, yaw)\n"
            "            state[\"nav_goal\"] = (token, x, y, yaw)\n") in SOURCE
    assert "request.pose = stamped(" not in SOURCE
    # ...and the update: under the same lock, only while that goal is the
    # current, accepted one, and nothing but its own pose.
    assert ("        with state_lock:\n"
            "            goal = current_nav_goal(active)\n"
            "            if goal is None:\n"
            "                return\n"
            "            goal_update_pub.publish(goal_stamped(*goal))\n") in SOURCE
    assert ('if goal is None or goal[0] != token or state["handle"] is None '
            'or not tracker.is_current(token):') in SOURCE
    assert SOURCE.count("goal_update_pub.publish(") == 1


def test_a_follow_walk_or_a_new_goal_line_clears_the_goal_the_update_may_repeat():
    # Both goal lines and follow lines set it None under the lock right
    # after superseding, so no update can name a goal that is not current.
    assert SOURCE.count('            state["nav_goal"] = None\n') == 2
    assert 'state["follow_token"] = token\n            state["nav_goal"] = None' in SOURCE


# --- pinned in the ROS half ------------------------------------------------------------


def test_the_topics_and_qos():
    assert route_check.GOAL_UPDATE_TOPIC == "/goal_update"
    assert route_check.GOAL_UPDATE_DEPTH == 10
    assert route_check.GLOBAL_COSTMAP_TOPIC == "/global_costmap/costmap"
    assert route_check.GLOBAL_COSTMAP_UPDATES_TOPIC == "/global_costmap/costmap_updates"
    assert route_check.SMOOTHED_PATH_TOPIC == "/plan_smoothed"
    assert ("goal_update_pub = node.create_publisher(PoseStamped, GOAL_UPDATE_TOPIC, QoSProfile(\n"
            "        depth=GOAL_UPDATE_DEPTH, reliability=ReliabilityPolicy.RELIABLE, "
            "durability=DurabilityPolicy.VOLATILE))") in SOURCE
    assert ("node.create_subscription(OccupancyGrid, GLOBAL_COSTMAP_TOPIC, on_global_costmap, map_qos,\n"
            "                             callback_group=global_costmap_group)") in SOURCE
    assert ("node.create_subscription(OccupancyGridUpdate, GLOBAL_COSTMAP_UPDATES_TOPIC, "
            "on_global_costmap_update,\n                             map_qos, "
            "callback_group=global_costmap_group)") in SOURCE
    assert "node.create_subscription(NavPath, SMOOTHED_PATH_TOPIC, on_smoothed_plan," in SOURCE
    assert ("node.create_timer(1.0 / ROUTE_CHECK_HZ, on_route_tick, "
            "callback_group=MutuallyExclusiveCallbackGroup())") in SOURCE


def test_one_global_grid_updated_in_place():
    assert "fits = grid.apply_update(msg.x, msg.y, msg.width, msg.height, msg.data)" in SOURCE
    assert "global_grid.update(grid=grid, frame=msg.header.frame_id.lstrip(\"/\"))" in SOURCE
    # The check reads the grid under the same lock the updates take.
    assert "            hit = blocked_ahead(grid, points, (robot[0], robot[1]))" in SOURCE


def test_the_plan_feeds_the_route_and_the_watch_is_reset_per_goal():
    assert "        path_feed.on_plan(raw)\n        route_paths.on_plan(raw)\n" in SOURCE
    assert SOURCE.count("route_paths.reset(began)") == 2
    assert "if route_goal[\"token\"] != active:\n            route_watch.reset()" in SOURCE
    assert "note = route_watch.update(time.monotonic(), hit, key)" in SOURCE
    assert "_emit(route_blocked_line(hit))\n        _note(note)" in SOURCE
    assert "check_route()" in SOURCE and 'route_error(f"tick failed: {exc!r}")' in SOURCE


def test_route_check_is_ros_free():
    tree_imports = [line for line in pathlib.Path(route_check.__file__).read_text(encoding="utf-8").splitlines()
                    if line.startswith(("import ", "from "))]
    assert all(not any(m in line for m in ("rclpy", "numpy", "_msgs")) for line in tree_imports)


# --- the bridge's side -----------------------------------------------------------------


async def test_the_link_logs_and_counts_route_blocked_lines(caplog):
    clock = Clock(7.0)
    link, proc = await make(clock=clock)
    assert link.route_blocks == 0 and link.last_route_blocked is None
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_link"):
        proc.say({"route_blocked": {"ahead_m": 1.84, "at": [3.2, -1.05]}})
        await settle()
    assert link.route_blocks == 1
    assert link.last_route_blocked == RouteBlocked(1.84, 3.2, -1.05, 7.0)
    assert any("route blocked 1.8 m ahead at (3.20, -1.05)" in r.getMessage() for r in caplog.records)
    for bad in ({"ahead_m": "far", "at": [0, 0]}, {"ahead_m": 1.0, "at": [0]}, {"ahead_m": -1, "at": [0, 0]},
                {"ahead_m": 1.0, "at": [0, float("nan")]}, [], None):
        proc.say({"route_blocked": bad})
    await settle()
    assert link.route_blocks == 1                       # all skipped
    proc.say({"route_blocked": {"ahead_m": 0.5, "at": [1, 2]}})
    await settle()
    assert link.route_blocks == 2
    await link.close()


def test_the_scorecard_says_re_routed_when_known():
    s = WalkScorer()
    s.begin(0.0)
    s.add_command(0.4, 0.0, 0.0)
    s.set_reroutes(2)
    line = s.end().line()
    assert "route changes over 0.5 m 0, re-routed 2" in line
    s.begin(0.0)
    s.add_command(0.4, 0.0, 0.0)
    assert "re-routed" not in s.end().line()


async def test_the_supervisor_counts_a_goals_re_routes(rig, caplog):  # noqa: F811
    from test_nav_supervisor_walk_score import score_lines, tick

    r = rig()
    r.link.route_blocks = 5                     # the goals before this one
    r.clock.t = 1.0
    r.sup.arm()
    for i in range(10):
        r.clock.t = 1.0 + i * 0.1
        if i in (3, 7):
            r.link.route_blocks += 1
        await tick(r)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_supervisor"):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "re-routed 2" in line


async def test_a_link_without_a_count_says_nothing(rig, caplog):  # noqa: F811
    from test_nav_supervisor_walk_score import score_lines, tick

    r = rig()
    r.sup.arm()
    await tick(r)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_supervisor"):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "re-routed" not in line
