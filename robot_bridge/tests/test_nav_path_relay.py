"""The planned path, relay side (nav_relay_process.py THE PLANNED PATH): only
its pure parts run here -- the thinning, the length, the frame change and
PathFeed's rate, latest-wins and planning_failed bookkeeping. The ROS half
(the /plan and status subscriptions, the timer) needs Nav2; what can be is
pinned in the source.
"""
import math
import pathlib

import pytest

import nav_relay_process
from nav_relay_process import (
    NAV_PATH_HZ,
    NAV_PATH_KEEPALIVE_S,
    NAV_PATH_MAX_POINTS,
    STATUS_ABORTED,
    STATUS_SUCCEEDED,
    PathFeed,
    douglas_peucker,
    nav_path_line,
    path_length,
    thin_path,
    transform_planar,
)

STATUS_EXECUTING = 2


# --- thinning, length, rounding --------------------------------------------------


def test_a_straight_dense_plan_thins_to_its_ends():
    plan = [(i * 0.05, 0.0) for i in range(101)]  # 5 m at the planner's 5 cm
    assert thin_path(plan) == [(0.0, 0.0), (5.0, 0.0)]


def test_a_corner_is_kept():
    plan = [(i * 0.05, 0.0) for i in range(41)] + [(2.0, j * 0.05) for j in range(1, 41)]
    assert thin_path(plan) == [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]


def test_a_wobble_under_the_tolerance_is_smoothed_and_one_over_it_kept():
    under = [(0.0, 0.0), (1.0, 0.02), (2.0, 0.0)]
    over = [(0.0, 0.0), (1.0, 0.05), (2.0, 0.0)]
    assert thin_path(under) == [(0.0, 0.0), (2.0, 0.0)]
    assert thin_path(over) == over


def test_a_route_that_doubles_back_keeps_its_turn():
    """Distance to the segment, not its line: the far end of an out-and-back
    lies ON the line through its ends, and must not be thinned away."""
    plan = [(0.0, 0.0), (3.0, 0.0), (1.0, 0.0)]
    assert douglas_peucker(plan, 0.03) == plan


def test_points_are_rounded_to_the_centimetre_and_duplicates_dropped():
    plan = [(0.004, -0.004), (1.23456, 2.34567), (1.2349, 2.3461), (3.0, 3.0)]
    thinned = thin_path(plan, tolerance_m=0.0001)
    assert thinned[0] == (0.0, -0.0)
    assert (1.23, 2.35) in thinned
    assert all(round(x, 2) == x and round(y, 2) == y for x, y in thinned)
    assert all(a != b for a, b in zip(thinned, thinned[1:], strict=False))


def test_a_long_twisting_plan_is_thinned_harder_never_cut():
    # A 900-point zigzag a 3 cm tolerance keeps whole: over the bound.
    plan = [(i * 0.05, 0.06 * (i % 2)) for i in range(900)]
    assert len(thin_path(plan, max_points=10_000)) == 900
    thinned = thin_path(plan)
    assert 2 <= len(thinned) <= NAV_PATH_MAX_POINTS
    assert thinned[0] == (0.0, 0.0) and thinned[-1] == (44.95, 0.06)


def test_the_bound_is_the_wire_schemas():
    nav_path = pytest.importorskip("shared.schemas.nav_path")
    assert NAV_PATH_MAX_POINTS == nav_path.MAX_NAV_PATH_POINTS
    assert NAV_PATH_HZ == nav_path.NAV_PATH_MAX_HZ
    assert NAV_PATH_KEEPALIVE_S < nav_path.NAV_PATH_STALE_S


def test_non_finite_points_never_leave_the_child():
    plan = [(0.0, 0.0), (math.nan, 1.0), (1.0, math.inf), (2.0, 0.0)]
    assert thin_path(plan) == [(0.0, 0.0), (2.0, 0.0)]
    assert path_length(plan) == pytest.approx(2.0)


def test_the_length_is_the_unthinned_plans():
    plan = [(0.0, 0.0), (3.0, 4.0), (3.0, 10.0)]
    assert path_length(plan) == pytest.approx(11.0)
    assert path_length([]) == 0.0 and path_length([(1.0, 1.0)]) == 0.0


def test_the_line_rounds_the_length_and_echoes_the_goal():
    line = nav_path_line(7, 1_794_300_000.5, [(0.0, 0.0), (1.0, 2.0)], 2.23607, False)
    assert line == {"nav_path": {"goal": 7, "t": 1_794_300_000.5, "points": [[0.0, 0.0], [1.0, 2.0]],
                                 "length_m": 2.24, "failed": False}}
    assert nav_path_line(None, 1.0, [], None, True)["nav_path"] == {
        "t": 1.0, "points": [], "length_m": None, "failed": True}


def test_a_plan_in_another_frame_is_moved_into_the_map():
    half_turn = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))  # 90 deg
    moved = transform_planar([(1.0, 0.0), (2.0, 0.0)], (10.0, 5.0, 0.3), half_turn)
    assert moved == [pytest.approx((10.0, 6.0)), pytest.approx((10.0, 7.0))]


@pytest.mark.parametrize("translation, rotation", [
    ((math.nan, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (0.0, 0.0, math.inf, 1.0)),
])
def test_a_broken_transform_moves_nothing(translation, rotation):
    assert transform_planar([(1.0, 0.0)], translation, rotation) is None


# --- PathFeed: latest wins, the rate, planning_failed -------------------------------

SENT_AT = 1_794_300_000.0  # ROS time the goal was sent


def _feed(goal=3):
    feed = PathFeed()
    feed.begin(goal, SENT_AT)
    return feed


def _send(feed, now, plan=((0.0, 0.0), (1.0, 0.0)), length=1.0, t=SENT_AT + 1):
    """What the relay's tick does: take what is due, and say the line."""
    due = feed.due(now)
    if due is None:
        return None
    gen, raw, _since = due
    return feed.line(gen, None if raw is None else (list(plan if raw is True else raw), length), t, now)


def test_nothing_is_sent_before_a_goal():
    feed = PathFeed()
    feed.on_plan(b"raw")
    assert feed.due(0.0) is None


def test_the_newest_plan_wins():
    feed = _feed()
    feed.on_plan([(0.0, 0.0), (1.0, 0.0)])
    feed.on_plan([(0.0, 0.0), (2.0, 0.0)])
    gen, raw, since = feed.due(10.0)
    assert raw == [(0.0, 0.0), (2.0, 0.0)] and since == SENT_AT
    assert feed.due(10.0) is None  # taken once


def test_never_more_than_one_line_per_half_second():
    feed = _feed()
    sent = []
    now = 10.0
    for _ in range(40):  # a plan every 50 ms for 2 s, ticks every 50 ms
        feed.on_plan(((0.0, 0.0), (now, 0.0)))
        line = _send(feed, now, plan=((0.0, 0.0), (now, 0.0)))
        if line is not None:
            sent.append(now)
        now = round(now + 0.05, 2)
    assert len(sent) == 4
    assert all(b - a >= 1.0 / NAV_PATH_HZ - 1e-9 for a, b in zip(sent, sent[1:], strict=False))


def test_the_line_carries_the_goal_and_the_plan():
    feed = _feed(goal=9)
    feed.on_plan(True)
    line = _send(feed, 10.0, plan=[(0.0, 0.0), (3.0, 4.0)], length=5.0)
    assert line == {"nav_path": {"goal": 9, "t": SENT_AT + 1, "points": [[0.0, 0.0], [3.0, 4.0]],
                                 "length_m": 5.0, "failed": False}}


def test_the_last_line_is_sent_again_when_nothing_new_comes():
    feed = _feed()
    feed.on_plan(True)
    assert _send(feed, 10.0) is not None
    assert _send(feed, 10.0 + NAV_PATH_KEEPALIVE_S - 0.1) is None
    again = _send(feed, 10.0 + NAV_PATH_KEEPALIVE_S)
    assert again["nav_path"]["points"] == [[0.0, 0.0], [1.0, 0.0]]


def test_a_new_goal_drops_the_last_goals_plan():
    feed = _feed(goal=1)
    feed.on_plan(True)
    stale = feed.due(10.0)
    feed.begin(2, SENT_AT + 5)
    # The tick that took the old goal's plan says nothing under the new goal.
    assert feed.line(stale[0], ([(0.0, 0.0), (1.0, 0.0)], 1.0), SENT_AT, 10.0) is None
    assert feed.due(20.0) is None  # nothing for goal 2 yet, and no keepalive of goal 1's


def _attempt(key, stamp, status):
    return (key, stamp, status)


def test_an_aborted_newest_attempt_marks_planning_failed_with_the_last_good_plan():
    feed = _feed()
    feed.on_plan(True)
    assert _send(feed, 10.0)["nav_path"]["failed"] is False
    feed.on_status([_attempt(b"a", SENT_AT + 1, STATUS_SUCCEEDED),
                    _attempt(b"b", SENT_AT + 2, STATUS_ABORTED)])
    line = _send(feed, 10.5)
    assert line["nav_path"]["failed"] is True
    assert line["nav_path"]["points"] == [[0.0, 0.0], [1.0, 0.0]]  # still the last good plan


def test_a_failure_with_no_plan_yet_sends_no_points():
    feed = _feed()
    feed.on_status([_attempt(b"a", SENT_AT + 1, STATUS_ABORTED)])
    line = _send(feed, 10.0)
    assert line["nav_path"]["points"] == [] and line["nav_path"]["failed"] is True
    assert line["nav_path"]["length_m"] is None


def test_the_next_plan_clears_planning_failed():
    feed = _feed()
    feed.on_status([_attempt(b"a", SENT_AT + 1, STATUS_ABORTED)])
    _send(feed, 10.0)
    feed.on_plan(True)
    assert _send(feed, 10.5)["nav_path"]["failed"] is False
    # The same aborted attempt, re-sent in a later array, does not set it again.
    feed.on_status([_attempt(b"a", SENT_AT + 1, STATUS_ABORTED),
                    _attempt(b"c", SENT_AT + 0.5, STATUS_SUCCEEDED)])
    assert feed.due(11.0) is None


def test_a_preempted_attempt_is_not_a_failure():
    """planner_server aborts an attempt a newer one preempts: only the
    newest attempt counts."""
    feed = _feed()
    feed.on_status([_attempt(b"a", SENT_AT + 1, STATUS_ABORTED),
                    _attempt(b"b", SENT_AT + 2, STATUS_EXECUTING)])
    assert feed.due(10.0) is None


def test_an_attempt_from_before_the_goal_is_not_its_failure():
    """The status topic is latched: the array a fresh subscriber is handed,
    or one about the previous goal, says nothing about this goal."""
    feed = _feed()
    feed.on_status([_attempt(b"old", SENT_AT - 3, STATUS_ABORTED)])
    assert feed.due(10.0) is None


def test_a_status_array_with_no_attempts_changes_nothing():
    feed = _feed()
    feed.on_status([])
    feed.on_status([(b"x", math.nan, STATUS_ABORTED)])
    assert feed.due(10.0) is None


# --- the ROS half, pinned in the source ---------------------------------------------

SOURCE = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")


def _main_body():
    return SOURCE[SOURCE.index("def main() -> int:"):]


def test_the_feed_runs_in_its_own_callback_groups():
    body = _main_body()
    feed = body[body.index("node.create_subscription(\n            NavPath"):body.index("except Exception as exc:  # noqa: BLE001 -- a picture")]
    assert feed.count("callback_group=MutuallyExclusiveCallbackGroup()") == 3
    assert "raw=True" in feed  # /plan is deserialised only by the tick, newest only
    assert "1.0 / (2.0 * NAV_PATH_HZ)" in feed


def test_every_goal_sent_begins_the_feed_afresh():
    body = _main_body()
    send_goal = body[body.index("def send_goal(goal: dict)"):body.index("def cancel_goal()")]
    assert "path_feed.begin(gid," in send_goal
    assert send_goal.index("supersede_previous_goal(") < send_goal.index("path_feed.begin(")


def test_nothing_is_sent_while_no_goal_is_held():
    body = _main_body()
    send = body[body.index("def send_nav_path()"):body.index("def on_nav_path_tick()")]
    assert send.index("tracker.active() is None") < send.index("path_feed.due(")


def test_the_feed_is_display_only():
    """It publishes nothing, sends no goal and cancels none."""
    body = _main_body()
    feed = body[body.index("# --- THE PLANNED PATH"):body.index("# AMCL publishes /amcl_pose")]
    for forbidden in ("create_publisher", "cancel_goal", "send_goal", "client."):
        assert forbidden not in feed
