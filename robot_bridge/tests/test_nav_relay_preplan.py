"""CHOOSING A NULL YAW in nav_relay_process: only its pure parts run here.

A null-yaw goal is pre-planned and faces along the path's end (arrival_yaw),
falling back to the bearing (choose_goal_yaw); the wait is settled once, and a
superseded or cancelled goal is never sent (PrePlanGate); and the pre-plan's
own planner attempts never count as the goal's (PathFeed.ignore). The ROS
half -- the ComputePathToPose request, the timer, the callbacks -- needs Nav2.
"""
import math
import pathlib
import threading

import pytest

import nav_relay_process
from nav_relay_process import (
    ARRIVAL_YAW_BACK_M,
    PREPLAN_IGNORE_MAX,
    STATUS_ABORTED,
    STATUS_SUCCEEDED,
    GoalTracker,
    PathFeed,
    PrePlanGate,
    angle_between_deg,
    arrival_yaw,
    choose_goal_yaw,
    supersede_previous_goal,
)

# ---- arrival_yaw -----------------------------------------------------------


def _line(x0, y0, x1, y1, step=0.05):
    """Points every `step` from (x0, y0) to (x1, y1), both ends included, the
    way NavFn's path comes at the grid's resolution."""
    n = max(1, round(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def test_the_defaults_read_the_last_half_metre():
    assert ARRIVAL_YAW_BACK_M == 0.5
    assert nav_relay_process.PREPLAN_TIMEOUT_S == 1.5
    assert nav_relay_process.PREPLAN_ACTION == "compute_path_to_pose"
    assert nav_relay_process.PREPLAN_PLANNER_ID == "GridBased"


def test_a_straight_path_arrives_along_itself():
    assert arrival_yaw(_line(0.0, 0.0, 3.0, 0.0)) == pytest.approx(0.0)
    assert arrival_yaw(_line(1.0, 1.0, -2.0, 4.0)) == pytest.approx(math.radians(135.0))


def test_an_l_shaped_end_arrives_along_its_last_leg():
    # Along x for 3 m, then 1 m up y: the last half-metre is all +y.
    path = _line(0.0, 0.0, 3.0, 0.0) + _line(3.0, 0.0, 3.0, 1.0)[1:]
    assert arrival_yaw(path) == pytest.approx(math.pi / 2)


def test_a_turn_inside_the_last_half_metre_is_measured_along_the_path():
    # 0.3 m up after the corner: the point 0.5 m back along the path is 0.2 m
    # before the corner, at (1.8, 0) -- interpolated, not the nearest vertex.
    path = [(0.0, 0.0), (2.0, 0.0), (2.0, 0.3)]
    assert arrival_yaw(path) == pytest.approx(math.atan2(0.3, 0.2))


def test_the_bearing_is_not_the_arrival_direction():
    # The measured case: the corridor-centre path ends ~30 deg off the
    # straight line from where the robot stands.
    path = _line(0.0, 0.0, 2.0, 1.5) + _line(2.0, 1.5, 4.0, 1.5)[1:]
    bearing = math.atan2(1.5, 4.0)
    assert arrival_yaw(path) == pytest.approx(0.0, abs=1e-9)
    assert angle_between_deg(arrival_yaw(path), bearing) == pytest.approx(math.degrees(bearing))


@pytest.mark.parametrize("points", [
    [],
    [(1.0, 1.0)],
    [(1.0, 1.0), (1.0, 1.0)],
    [(0.0, 0.0), (0.05, 0.0)],             # on the goal already
    [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0)],
])
def test_a_path_too_short_to_point_anywhere_says_nothing(points):
    assert arrival_yaw(points) is None


def test_a_path_shorter_than_back_m_is_read_from_its_first_point():
    path = [(0.0, 0.0), (0.2, 0.0), (0.3, 0.1)]
    assert arrival_yaw(path) == pytest.approx(math.atan2(0.1, 0.3))
    assert arrival_yaw(path, back_m=5.0) == pytest.approx(math.atan2(0.1, 0.3))


def test_a_corner_before_the_last_half_metre_reads_the_chord():
    # 0.3 m along +x then 0.4 m along +y: 0.5 m back is 0.1 m before the
    # corner, at (0.2, 0), so the chord is (0.1, 0.4).
    path = [(0.0, 0.0), (0.3, 0.0), (0.3, 0.4)]
    assert arrival_yaw(path) == pytest.approx(math.atan2(0.4, 0.1))


def test_non_finite_points_are_left_out():
    path = [(0.0, 0.0), (math.nan, 1.0), (1.0, 0.0), (2.0, math.inf), (2.0, 0.0)]
    assert arrival_yaw(path) == pytest.approx(0.0)


def test_repeated_points_do_not_divide_by_zero():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 0.0)]
    assert arrival_yaw(path) == pytest.approx(0.0)


def test_angle_between_wraps():
    assert angle_between_deg(math.radians(170), math.radians(-170)) == pytest.approx(20.0)
    assert angle_between_deg(0.0, math.pi) == pytest.approx(180.0)
    assert angle_between_deg(0.3, 0.3) == pytest.approx(0.0)


# ---- choose_goal_yaw: the plan, else the bearing ------------------------------

ROBOT = (0.0, 0.0)
GOAL = (4.0, 3.0)
BEARING = math.atan2(3.0, 4.0)


def test_a_usable_plan_sets_the_yaw_and_the_note_names_both():
    path = _line(0.0, 0.0, 0.0, 3.0) + _line(0.0, 3.0, 4.0, 3.0)[1:]
    yaw, source, note = choose_goal_yaw(*GOAL, ROBOT, path, "planned")
    assert source == "path"
    assert yaw == pytest.approx(0.0, abs=1e-9)
    assert "plan's end 0.0 deg" in note
    assert f"bearing {math.degrees(BEARING):.1f} deg" in note
    assert f"{math.degrees(BEARING):.1f} deg apart" in note


@pytest.mark.parametrize("why", ["timeout", "rejected", "aborted", "no_server", "canceled"])
def test_no_plan_falls_back_to_the_bearing(why):
    yaw, source, note = choose_goal_yaw(*GOAL, ROBOT, None, why)
    assert source == "bearing"
    assert yaw == pytest.approx(BEARING)
    assert why in note


def test_a_degenerate_plan_falls_back_to_the_bearing():
    yaw, source, note = choose_goal_yaw(*GOAL, ROBOT, [(4.0, 3.0)], "planned")
    assert source == "bearing" and yaw == pytest.approx(BEARING)
    assert "path too short" in note
    yaw, source, _note = choose_goal_yaw(*GOAL, ROBOT, [], "planned")
    assert source == "bearing" and yaw == pytest.approx(BEARING)


def test_no_plan_and_no_pose_is_zero_as_before():
    yaw, source, _note = choose_goal_yaw(*GOAL, None, None, "timeout")
    assert (yaw, source) == (0.0, "bearing")


def test_a_plan_is_used_even_before_a_pose_arrives():
    yaw, source, note = choose_goal_yaw(*GOAL, None, _line(4.0, 0.0, 4.0, 3.0), "planned")
    assert source == "path" and yaw == pytest.approx(math.pi / 2)
    assert "no pose" in note


# ---- PrePlanGate: settled once; a stale goal is never sent ---------------------


class _Handle:
    def __init__(self):
        self.cancelled = 0

    def cancel_goal_async(self):
        self.cancelled += 1


def _begun():
    tracker, state, lock = GoalTracker(), {"handle": None}, threading.RLock()
    token = supersede_previous_goal(tracker, state, lock)
    return tracker, state, lock, token


def test_a_current_goal_is_sent_once():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    assert gate.settle(planned=True) == "send"
    assert gate.settled()
    assert gate.settle() is None          # the timer firing after the plan
    assert gate.settle(planned=True) is None


def test_a_goal_superseded_while_planning_is_dropped():
    tracker, state, lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    supersede_previous_goal(tracker, state, lock)  # a newer goal line
    assert gate.settle(planned=True) == "drop"


def test_a_goal_superseded_by_the_same_line_that_ends_it_is_dropped():
    # send_goal supersedes first, then ends the pending pre-plan.
    tracker, state, lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    supersede_previous_goal(tracker, state, lock)
    assert gate.settle() == "drop"


def test_a_cancel_while_planning_cancels_it_and_it_is_never_sent():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    tracker.request_cancel()
    assert gate.settle(planned=True) == "cancel"
    assert gate.settle() is None


def test_a_goal_ended_meanwhile_is_dropped():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    tracker.end(token)
    assert gate.settle() == "drop"


def test_only_one_of_many_racing_settles_wins():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    results = []
    barrier = threading.Barrier(8)

    def race():
        barrier.wait()
        results.append(gate.settle())

    threads = [threading.Thread(target=race) for _ in range(8)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert results.count("send") == 1 and results.count(None) == 7


def test_an_unfinished_plan_is_cancelled_after_settling():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    handle = _Handle()
    assert gate.attach(handle)
    assert gate.handle_to_cancel() is None  # not settled yet: nothing to cancel
    assert gate.settle() == "send"          # the timeout
    assert gate.handle_to_cancel() is handle
    assert gate.handle_to_cancel() is None  # handed back once


def test_a_finished_plan_is_not_cancelled():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    assert gate.attach(_Handle())
    assert gate.settle(planned=True) == "send"
    assert gate.handle_to_cancel() is None


def test_a_handle_arriving_after_settling_is_refused_for_cancelling():
    tracker, _state, _lock, token = _begun()
    gate = PrePlanGate(tracker, token)
    assert gate.settle() == "send"   # timed out before the planner answered
    assert not gate.attach(_Handle())
    assert gate.handle_to_cancel() is None


# ---- THE PLANNED PATH: the pre-plan is not one of the goal's attempts ------------

SENT_AT = 1_794_300_000.0
PRE = b"pre-plan-uuid-00"
BT1 = b"bt-attempt-1-000"
BT2 = b"bt-attempt-2-000"


def _feed():
    feed = PathFeed()
    feed.begin(7, SENT_AT)
    return feed


def _failed(feed, now=10.0):
    due = feed.due(now)
    if due is None:
        return None
    gen, _raw, _since = due
    line = feed.line(gen, None, SENT_AT + 1, now)
    return None if line is None else line["nav_path"]["failed"]


def test_the_pre_plans_abort_is_not_a_failed_attempt():
    feed = _feed()
    feed.ignore(PRE)
    # Preempted by a cancelled goal's still-running tree: aborted, after the
    # goal began.
    feed.on_status([(PRE, SENT_AT + 0.1, STATUS_ABORTED)])
    assert _failed(feed) is None  # nothing to say: no plan, no failure


def test_without_ignore_the_same_array_would_read_as_failed():
    # The control: this is what the ignore prevents.
    feed = _feed()
    feed.on_status([(PRE, SENT_AT + 0.1, STATUS_ABORTED)])
    assert _failed(feed) is True


def test_an_ignored_newest_attempt_does_not_hide_the_goals_own_failure():
    feed = _feed()
    feed.ignore(PRE)
    # The tree's attempt failed; the pre-plan's entry is newer (still running,
    # then preempted) -- the newest of the goal's own is the tree's.
    feed.on_status([(BT1, SENT_AT + 0.5, STATUS_ABORTED), (PRE, SENT_AT + 0.6, 2)])
    assert _failed(feed) is True


def test_the_goals_own_attempts_after_the_pre_plan_still_count():
    feed = _feed()
    feed.ignore(PRE)
    feed.on_status([(PRE, SENT_AT + 0.1, STATUS_SUCCEEDED)])
    feed.on_status([(PRE, SENT_AT + 0.1, STATUS_SUCCEEDED), (BT1, SENT_AT + 0.4, STATUS_ABORTED)])
    assert _failed(feed) is True


def test_a_succeeded_pre_plan_does_not_clear_or_mask_anything():
    feed = _feed()
    feed.ignore(PRE)
    feed.on_status([(BT1, SENT_AT + 0.2, STATUS_ABORTED)])
    assert _failed(feed) is True
    feed.on_plan(b"raw")  # the next attempt planned: failed clears
    feed.on_status([(BT1, SENT_AT + 0.2, STATUS_ABORTED), (PRE, SENT_AT + 0.9, STATUS_SUCCEEDED),
                    (BT2, SENT_AT + 1.2, STATUS_ABORTED)])
    assert _failed(feed, now=11.0) is True


def test_ignores_outlive_begin():
    # A pre-plan registered for one goal is still not the next goal's attempt.
    feed = PathFeed()
    feed.ignore(PRE)
    feed.begin(8, SENT_AT)
    feed.on_status([(PRE, SENT_AT + 0.3, STATUS_ABORTED)])
    assert _failed(feed) is None


def test_the_ignore_list_is_bounded_and_keeps_the_newest():
    feed = _feed()
    keys = [f"pre-{i:04d}".encode() for i in range(PREPLAN_IGNORE_MAX + 5)]
    for key in keys:
        feed.ignore(key)
    feed.ignore(keys[-1])  # registering twice keeps one entry
    feed.on_status([(keys[-1], SENT_AT + 0.1, STATUS_ABORTED)])
    assert _failed(feed) is None
    # The oldest fell off: an attempt with that id counts again.
    feed.on_status([(keys[0], SENT_AT + 0.2, STATUS_ABORTED)])
    assert _failed(feed) is True


# ---- pinned in the ROS half -----------------------------------------------------

SOURCE = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")


def _body(name):
    """The source of main()'s nested function `name`, up to the next one."""
    start = SOURCE.index(f"    def {name}(")
    end = SOURCE.find("\n    def ", start + 1)
    return SOURCE[start:end]


def test_the_planner_id_is_the_one_planner_server_and_the_trees_use():
    root = pathlib.Path(nav_relay_process.__file__).resolve().parents[1] / "nav_stack"
    yaml_text = (root / "config" / "nav2_quad.yaml").read_text(encoding="utf-8")
    tree = (root / "behavior_trees" / "navigate_to_pose_no_backup.xml").read_text(encoding="utf-8")
    assert "planner_plugins: [GridBased]" in yaml_text
    assert 'planner_id="GridBased"' in tree
    # The planner's action is the one THE PLANNED PATH watches the status of.
    assert nav_relay_process.NAV_PATH_STATUS_TOPIC == f"/{nav_relay_process.PREPLAN_ACTION}/_action/status"


def test_only_a_null_yaw_goal_is_pre_planned():
    body = _body("send_goal")
    explicit = body.index('if goal["yaw"] is not None:')
    assert body.index('send_nav_goal(token, gid, goal["x"], goal["y"], goal["yaw"])') > explicit
    assert body.index("preplan_goal(token, gid, goal)") > explicit
    # A newer goal settles a pending pre-plan, after superseding it.
    assert body.index("supersede_previous_goal(") < body.index('end_preplan("superseded")')
    assert 'end_preplan("superseded")' in _body("follow_route")
    assert "preplan" not in _body("follow_route").replace('end_preplan("superseded")', "")


def test_the_pre_plan_is_hidden_from_the_feed_before_it_is_sent_and_never_blocks():
    body = _body("preplan_goal")
    assert "ActionClient(node, ComputePathToPose, PREPLAN_ACTION)" in SOURCE
    assert "request.planner_id = PREPLAN_PLANNER_ID" in body
    assert "request.use_start = False" in body
    assert body.index("path_feed.ignore(key)") < body.index("planner_client.send_goal_async(")
    assert "goal_uuid=UUID(uuid=list(key))" in body
    # The deadline is armed before the request goes, so nothing can hang.
    assert body.index("threading.Timer(PREPLAN_TIMEOUT_S") < body.index("planner_client.send_goal_async(")
    # Nothing on the stdin thread waits for the answer.
    assert ".result()" not in body.split("with state_lock:\n            state[\"preplan\"]")[1]


def test_the_verdict_and_the_send_share_the_supersede_lock():
    body = _body("finish_preplan")
    locked = body.index("with state_lock:")
    assert locked < body.index("gate.settle(") < body.index("send_nav_goal(gate.token")
    # still inside that block: the send is indented under it
    assert "\n                    send_nav_goal(gate.token" in body


def test_a_cancel_settles_a_pending_pre_plan():
    assert 'end_preplan("canceled")' in _body("cancel_goal")
    assert 'goal_state_line("canceled", gid)' in _body("finish_preplan")
