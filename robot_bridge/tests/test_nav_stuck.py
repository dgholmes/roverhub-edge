"""When a walk gets stuck (schema 0.0.27): nav_stuck.py's rules, and the goal
held, offered, resolved and ended (nav_goals.py WHEN A WALK GETS STUCK).

The rig is test_command_sender's -- a real NavLink over a fake child, the real
supervisor, controller, sender and safety manager -- on a fake clock. The fake
child answers route_options and clear_costmaps the moment it reads them.
"""
import asyncio
import json

import pytest

import nav_stuck
from nav_goals import STUCK_CHECKING_PREFIX
from nav_link import NavPathSample, RouteOptionLine, RouteOptions
from shared.schemas import robot_state
from shared.schemas.commands import NavGotoParams
from test_command_sender import CANCEL, DRIVE_STOP, NAV_MAP, _zone_gate, nav_rig
from test_nav_supervisor import Clock

T0 = 1000.0

A = {"id": "A", "points": [[0.0, 0.0], [0.0, 3.0], [4.0, 3.0], [4.0, 0.0]], "length_m": 10.0, "end": [4.0, 0.0]}
B = {"id": "B", "points": [[0.0, 0.0], [0.0, -3.0], [4.0, -3.0], [4.0, 0.0]], "length_m": 8.0, "end": [4.0, 0.0]}
NEAREST = {"id": "nearest", "points": [[0.0, 0.0], [1.0, 0.0]], "length_m": 1.0, "end": [1.0, 0.0]}
BACK = {"id": "back", "points": [[0.0, 0.0], [-2.0, 0.0]], "length_m": 2.0, "end": [-2.0, 0.0]}


def _options(routes=(A, B), nearest=None, back=BACK, reason=None):
    return {"routes": list(routes), "nearest": nearest, "back": back, "reason": reason, "notes": [], "ms": 12}


async def until(predicate, what="the condition"):
    for _ in range(400):
        if predicate():
            return
        await asyncio.sleep(0)
    raise AssertionError(f"{what} never happened")


async def _rig(make_config, policy="ask", options=None, **kwargs):
    clock = Clock(T0)
    kwargs.setdefault("silent_goal_s", 10_000.0)
    rig = await nav_rig(make_config, clock=clock, **kwargs)
    rig.clock = clock
    rig.nav.stuck_policy = lambda: policy
    rig.nav.on_auto_resolve = rig.sender.auto_resolve_nav
    rig.options_answer = _options() if options is None else options
    rig.clear_answer = {"ok": True, "reason": None}
    write = rig.proc.stdin.write

    def answering(data):
        write(data)
        sent = json.loads(data)
        if "route_options" in sent and rig.options_answer is not None:
            rig.proc.say({"route_options_result": {"id": sent["route_options"]["id"], **rig.options_answer}})
        elif "clear_costmaps" in sent:
            rig.proc.say({"clear_costmaps_result": {"id": sent["clear_costmaps"]["id"], **rig.clear_answer}})

    rig.proc.stdin.write = answering
    _pose(rig)
    await asyncio.sleep(0)
    return rig


def _pose(rig, x=0.0, y=0.0):
    rig.proc.say({"pose": {"x": x, "y": y, "yaw": 0.0, "cov_xy": 0.01, "cov_yaw": 0.01, "t": 0.0}})


async def _advance(rig, seconds):
    rig.clock.t += seconds
    rig.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
    _pose(rig)
    for _ in range(5):
        await asyncio.sleep(0)


def _sent(rig, key):
    return [entry[key] for entry in rig.proc.sent() if key in entry]


async def _stuck_by_abort(rig, goal_id="goal-1", **goto):
    await rig.goto(goal_id, x_m=4.0, y_m=0.0, **goto)
    await rig.answer("aborted")
    await until(lambda: rig.nav.status.state != "active" or rig.nav.status.reason is None, "the stuck goal")
    await until(lambda: not rig.nav.stuck or rig.nav._stuck.phase != "computing", "options")


async def _resolve(rig, choice, option_id=None, goal_id="goal-1", who="operator-1", command_id="res-1"):
    params = {"goal_id": goal_id, "choice": choice}
    if option_id is not None:
        params["option_id"] = option_id
    task = asyncio.ensure_future(rig.send("NAV_RESOLVE", who, params, command_id))
    return task


# --- nav_stuck: the rules --------------------------------------------------------------


def _path(failed=False, length=5.0, points=((0.0, 0.0), (5.0, 0.0))):
    return NavPathSample(1, 100.0, tuple(points) if not failed or points else (), length, failed)


def test_no_route_needs_ten_seconds_of_failed_plans_in_a_row():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    d.on_path(_path(failed=True), 1.0)
    assert d.reason(10.9) is None
    d.on_path(_path(), 5.0)  # one plan succeeded: the count starts again
    d.on_path(_path(failed=True), 6.0)
    assert d.reason(15.9) is None
    assert d.reason(16.0) == "no_route"


def test_failed_lines_kept_alive_do_not_restart_the_count():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    sample = _path(failed=True)
    d.on_path(sample, 1.0)
    d.on_path(sample, 4.0)                 # the same line read again: counts once
    d.on_path(_path(failed=True), 6.0)     # the relay's keepalive: still failing
    assert d.reason(10.9) is None
    assert d.reason(11.0) == "no_route"


def test_no_progress_over_the_window():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.distance(float(t), 5.0 - 0.005 * t)   # 0.15 m in 30 s
    assert d.reason(40.0) == "no_progress"


def test_a_plan_length_never_refreshed_is_not_the_distance_to_go():
    # 2026-11-26: the plan-once tree sends one 10.1 m plan and the relay repeats
    # it every 2 s with that same length. The robot walked 5 m of it in 30 s
    # and was called stuck. on_path alone must record no distance.
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.on_path(_path(length=10.1), float(t))        # a new object each time: the keepalive
    assert d.reason(40.0) is None


def test_measure_reads_what_is_left_of_the_plan_from_the_robot():
    plan = _path(length=10.0, points=((0.0, 0.0), (10.0, 0.0)))
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.measure(plan, (0.1 * t, 0.0), float(t))      # 4 m in 40 s, plan length unchanged
    assert d.reason(40.0) is None                      # 3 m inside the 30 s window


def test_a_robot_that_stays_put_on_the_plan_is_still_stuck():
    plan = _path(length=10.0, points=((0.0, 0.0), (10.0, 0.0)))
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.measure(plan, (0.2 + 0.001 * t, 0.0), float(t))   # 4 cm in 40 s: the 11:37 walk
    assert d.reason(40.0) == "no_progress"


def test_measure_records_nothing_without_a_plan_or_a_position():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.measure(None, (0.0, 0.0), float(t))
        d.measure(_path(), None, float(t))
        d.measure(_path(points=()), (0.0, 0.0), float(t))
    assert d.reason(40.0) is None                      # unknown is not "no progress"


def test_detect_stuck_samples_the_plan_each_second_from_the_robot():
    import types

    from nav_goals import NavGoalController
    plan = _path(length=10.0, points=((0.0, 0.0), (10.0, 0.0)))
    det = nav_stuck.StuckDetector()
    det.reset(0.0)
    me = types.SimpleNamespace(
        _stuck_schema=object(), _accepted=True, _supervisor=types.SimpleNamespace(armed=True),
        _clock=lambda: me.t, _route=None, _link=types.SimpleNamespace(last_nav_path=plan),
        _detector=det, _route_sampled_at=None, t=0.0, x=0.0, _robot_xy=lambda: (me.x, 0.0),
        _nothing_to_act_on=lambda: False, _robot_pose=lambda: None)
    reasons = set()
    for step in range(0, 801):                         # 40 s at 20 Hz, 0.15 m/s
        me.t = step * 0.05
        me.x = 0.15 * me.t
        reasons.add(NavGoalController._detect_stuck(me))
    assert reasons == {None}
    me.x_fixed = me.x
    me._robot_xy = lambda: (me.x_fixed, 0.0)
    for step in range(801, 1601):                      # now it stops walking
        me.t = step * 0.05
        reasons.add(NavGoalController._detect_stuck(me))
    assert reasons == {None, "no_progress"}


def test_progress_is_not_stuck_and_nothing_is_judged_before_the_window():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 29):
        d.distance(float(t), 5.0)
    assert d.reason(29.0) is None          # not 30 s yet
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.distance(float(t), 10.0 - 0.1 * t)
    assert d.reason(40.0) is None


def test_no_progress_is_not_judged_at_the_goal():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 41):
        d.distance(float(t), 0.3)          # turning to its heading at the goal
    assert d.reason(40.0) is None


def test_a_rule_set_to_zero_is_off():
    d = nav_stuck.StuckDetector(no_route_s=0, window_s=0)
    d.reset(0.0)
    d.on_path(_path(failed=True), 0.0)
    for t in range(0, 100):
        d.distance(float(t), 5.0)
    assert d.reason(100.0) is None


def test_stuck_spot_and_remaining_length():
    route = [(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)]
    assert nav_stuck.stuck_spot(route, (0.2, 0.1)) == pytest.approx((0.9, 0.0))
    assert nav_stuck.stuck_spot(route, (0.9, 0.0)) == pytest.approx((1.0, 0.6))
    assert nav_stuck.stuck_spot(route, (1.0, 1.9)) == pytest.approx((1.0, 2.0))  # past the end: the end
    assert nav_stuck.stuck_spot([], (0.0, 0.0)) is None
    assert nav_stuck.stuck_spot(route, None) is None
    assert nav_stuck.remaining_length(route, (0.5, 0.3)) == pytest.approx(2.5)
    assert nav_stuck.remaining_length(route, None) is None


def test_options_crossing_a_zone_are_left_out_and_routes_renamed():
    gate = _zone_gate(("z1", "no_go", "lab", [(-1.0, 2.5), (5.0, 2.5), (5.0, 3.5), (-1.0, 3.5)]), margin_m=0.0)
    line = lambda o: RouteOptionLine(o["id"], tuple(map(tuple, o["points"])), o["length_m"], tuple(o["end"]))  # noqa: E731
    answer = RouteOptions((line(A), line(B)), None, line(BACK), None, (), 5)
    stuck, notes = nav_stuck.build_stuck(robot_state, "no_progress", "2026-11-18T00:00:00+00:00",
                                         [(0.0, 0.0), (4.0, 0.0)], (0.7, 0.0), answer, 0.5, gate.check)
    assert [o.option_id for o in stuck.routes] == ["A"]          # B, renamed: A crossed the zone
    assert stuck.routes[0].length_m == 8.0 and stuck.routes[0].est_s == 16.0
    assert stuck.back.option_id == "back"
    assert any("crosses in_no_go_zone" in n for n in notes)


def test_auto_choice():
    def opt(i, n):
        return robot_state.NavRouteOption(option_id=i, points=[(0, 0), (1, 0)], length_m=n, end=(1, 0))
    base = dict(reason="no_route", since="t", stuck_at=(0, 0))
    # A, not the shorter B: A is through the opening when the robot fits (2026-11-24)
    assert nav_stuck.auto_choice(robot_state.NavStuck(**base, routes=[opt("A", 9), opt("B", 7)])) == "A"
    assert nav_stuck.auto_choice(robot_state.NavStuck(**base, nearest=opt("nearest", 1), back=opt("back", 1))) \
        == "nearest"
    assert nav_stuck.auto_choice(robot_state.NavStuck(**base, back=opt("back", 1))) is None


# --- held stuck: ask ----------------------------------------------------------------------


async def test_a_nav2_abort_holds_the_goal_and_offers_the_other_ways(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    status = rig.nav.status
    assert (status.state, status.reason) == ("stuck", "nav2_aborted")
    stuck = status.stuck
    assert [o.option_id for o in stuck.routes] == ["A", "B"] and stuck.back.option_id == "back"
    assert stuck.decide_by is not None and stuck.nearest is None
    # held: stopped, disarmed, still the goal's hold; Nav2 already gave up
    assert DRIVE_STOP in rig.log and not rig.sup.armed
    assert rig.safety.control_owner == "nav:goal-1"
    assert CANCEL not in rig.log
    # the request: from the robot to the goal, back to where the walk started
    request = _sent(rig, "route_options")[-1]
    assert request["robot"] == [0.0, 0.0] and request["goal"] == [4.0, 0.0] and request["start"] == [0.0, 0.0]
    states = [s.state for s in rig.statuses]
    assert states[-2:] == ["active", "stuck"]
    assert rig.statuses[-2].reason == STUCK_CHECKING_PREFIX + "nav2_aborted"
    assert rig.nav.active and rig.nav.stuck


async def test_nobody_choosing_ends_it_at_the_deadline_keeping_the_options(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    await _advance(rig, nav_stuck.DECIDE_S - 1)
    await rig.nav.check_once()
    assert rig.nav.status.state == "stuck"
    await _advance(rig, 1)
    await rig.nav.check_once()
    status = rig.nav.status
    assert (status.state, status.reason) == ("aborted", "stuck_timeout")
    assert status.stuck is not None and status.stuck.routes
    assert rig.safety.control_owner is None


async def test_no_route_for_ten_seconds_gets_stuck_and_cancels_the_nav2_goal(make_config):
    rig = await _rig(make_config)
    await rig.goto(x_m=4.0, y_m=0.0)
    seq = rig.link.goal_seq
    rig.proc.say({"nav_path": {"goal": seq, "t": 1.0, "points": [[0, 0], [2, 0], [4, 0]], "length_m": 4.0,
                               "failed": True}})
    await _advance(rig, 0)
    await rig.nav.check_once()
    await _advance(rig, 9.9)
    await rig.nav.check_once()
    assert rig.nav.status.state == "active" and not rig.nav.stuck
    await _advance(rig, 0.1)
    await rig.nav.check_once()
    await until(lambda: rig.nav.status.state == "stuck")
    assert rig.nav.status.stuck.reason == "no_route"
    assert rig.nav.status.stuck.failed_route == [(0, 0), (2, 0), (4, 0)]
    assert rig.nav.status.stuck.stuck_at == pytest.approx((0.7, 0.0))
    assert CANCEL in rig.log
    request = _sent(rig, "route_options")[-1]
    assert request["stuck_at"] == pytest.approx([0.7, 0.0]) and request["block_m"] == 0.6


async def test_no_progress_for_thirty_seconds_gets_stuck(make_config):
    rig = await _rig(make_config)
    await rig.goto(x_m=4.0, y_m=0.0)
    seq = rig.link.goal_seq
    for k in range(32):
        rig.proc.say({"nav_path": {"goal": seq, "t": 1.0 + k, "points": [[0, 0], [4, 0]], "length_m": 4.0 - 0.001 * k,
                                   "failed": False}})
        await _advance(rig, 1.0)
        await rig.nav.check_once()
        if rig.nav.stuck:
            break
    await until(lambda: rig.nav.status.state == "stuck")
    assert rig.nav.status.stuck.reason == "no_progress"


async def test_a_safety_stop_is_not_stuck(make_config):
    rig = await _rig(make_config)
    await rig.goto(x_m=4.0, y_m=0.0)
    rig.position.quality = "lost"
    await rig.sup.tick()
    await rig.nav._drain_tails()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", "localization_lost")
    assert _sent(rig, "route_options") == []


# --- stop and auto -------------------------------------------------------------------------


async def test_stop_ends_it_with_the_stuck_reason_and_keeps_the_options(make_config):
    rig = await _rig(make_config, policy="stop")
    await _stuck_by_abort(rig)
    await rig.nav._drain_tails()
    status = rig.nav.status
    assert (status.state, status.reason) == ("aborted", "nav2_aborted")
    assert [o.option_id for o in status.stuck.routes] == ["A", "B"]
    assert status.stuck.decide_by is None
    assert "stuck" in [s.state for s in rig.statuses]
    assert rig.safety.control_owner is None


async def test_auto_walks_a_with_follow_path(make_config):
    rig = await _rig(make_config, policy="auto")
    await _stuck_by_abort(rig)
    await until(lambda: _sent(rig, "follow"), "the route sent")
    follow = _sent(rig, "follow")[-1]
    # A, though B is shorter: A is through the opening when the robot fits (2026-11-24)
    assert follow["points"] == A["points"] and follow["yaw"] is None
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed, "armed")
    status = rig.nav.status
    assert (status.goal_id, status.state, status.stuck) == ("goal-1", "active", None)
    assert rig.safety.control_owner == "nav:goal-1"
    await rig.answer("succeeded")
    assert rig.nav.status.state == "succeeded"


async def test_auto_takes_one_other_way_per_goal(make_config):
    rig = await _rig(make_config, policy="auto")
    await _stuck_by_abort(rig)
    await until(lambda: _sent(rig, "follow"))
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed)
    await rig.answer("aborted")                        # the route failed too
    await until(lambda: rig.nav.status.state not in ("active", "stuck"), "the end")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "nav2_aborted")
    assert len(_sent(rig, "follow")) == 1


async def test_auto_with_no_route_walks_to_the_nearest_point_which_is_not_arriving(make_config):
    rig = await _rig(make_config, policy="auto", options=_options(routes=(), nearest=NEAREST, reason="no_route"))
    await _stuck_by_abort(rig)
    await until(lambda: _sent(rig, "follow"))
    assert _sent(rig, "follow")[-1]["points"] == NEAREST["points"]
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed)
    await rig.answer("succeeded")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "reached_nearest")


async def test_auto_with_nothing_to_take_ends_it(make_config):
    rig = await _rig(make_config, policy="auto", options=_options(routes=(), back=BACK, reason="no_route"))
    await _stuck_by_abort(rig)
    await rig.nav._drain_tails()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "nav2_aborted")
    assert _sent(rig, "follow") == []                  # never `back` on its own


async def test_auto_that_the_gate_refuses_ends_it(make_config):
    rig = await _rig(make_config, policy="auto")
    await rig.goto(x_m=4.0, y_m=0.0)
    rig.battery = 10.0                                  # under 15 %: new work refused
    await rig.answer("aborted")
    await until(lambda: rig.nav.status.state == "aborted", "the end")
    assert rig.nav.status.reason == "nav2_aborted" and _sent(rig, "follow") == []


async def test_a_mission_leg_is_auto_whatever_the_setting(make_config):
    rig = await _rig(make_config, policy="ask")
    rig.safety.acquire_control("mission:r1")

    class _Executor:  # the run is active and not paused
        active_run = None
        lying_down = False

        def step_may_dispatch(self, owner):
            return owner == "mission:r1"

    rig.sender.attach_mission_executor(_Executor())
    goal = NavGotoParams(x_m=4.0, y_m=0.0, map_id=NAV_MAP, floor_id="f1")
    task = asyncio.ensure_future(rig.nav.start("leg-1", goal, owner="mission:r1"))
    await until(lambda: rig.goals())
    await rig.answer("accepted")
    await task
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "follow"), "the leg's route")
    assert rig.safety.control_owner == "mission:r1"


# --- NAV_RESOLVE ------------------------------------------------------------------------------


async def test_resolve_route_walks_the_chosen_points_under_the_same_goal(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    task = await _resolve(rig, "route", "A")
    await until(lambda: _sent(rig, "follow"), "the route sent")
    follow = _sent(rig, "follow")[-1]
    assert follow["points"] == A["points"]
    assert rig.link.goal_seq == follow["id"]
    await rig.answer("accepted")
    cmd = await task
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.sup.armed and rig.nav.status.state == "active" and rig.nav.status.goal_id == "goal-1"
    assert _sent(rig, "locate_check"), "the pre-walk check ran"


async def test_resolve_route_keeps_the_goals_heading_for_a_and_b(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig, yaw_rad=1.0)
    task = await _resolve(rig, "route", "B")
    await until(lambda: _sent(rig, "follow"))
    assert _sent(rig, "follow")[-1]["yaw"] == 1.0
    await rig.answer("accepted")
    await task


async def test_resolve_back_ends_as_returned_to_start(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    task = await _resolve(rig, "route", "back")
    await until(lambda: _sent(rig, "follow"))
    await rig.answer("accepted")
    await task
    await rig.answer("succeeded")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "returned_to_start")


async def test_resolve_retry_clears_the_costmaps_then_sends_the_goal_again(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    before = len(rig.goals())
    task = await _resolve(rig, "retry")
    await until(lambda: len(rig.goals()) > before, "the goal resent")
    keys = [next(iter(entry)) for entry in rig.proc.sent()]
    assert keys.index("clear_costmaps") < len(keys) - 1 - keys[::-1].index("goal")
    assert rig.goals()[-1]["x"] == 4.0 and rig.goals()[-1]["y"] == 0.0
    await rig.answer("accepted")
    assert (await task).current_stage == "execution_completed"
    assert rig.nav.status.state == "active"


async def test_a_retry_goes_ahead_when_the_clear_fails(make_config):
    rig = await _rig(make_config)
    rig.clear_answer = {"ok": False, "reason": "local: not available"}
    await _stuck_by_abort(rig)
    before = len(rig.goals())
    task = await _resolve(rig, "retry")
    await until(lambda: len(rig.goals()) > before)
    await rig.answer("accepted")
    assert (await task).current_stage == "execution_completed"


async def test_resolve_cancel_ends_it_and_works_at_any_battery(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    rig.battery = 3.0
    cmd = await (await _resolve(rig, "cancel"))
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator")
    assert rig.nav.status.stuck is not None
    assert rig.safety.control_owner is None


@pytest.mark.parametrize("params,code", [
    ({"goal_id": "goal-9", "choice": "route", "option_id": "A"}, "REJECTED_NAV_NOT_STUCK"),
    ({"goal_id": "goal-1", "choice": "route", "option_id": "C"}, "REJECTED_NAV_UNKNOWN_OPTION"),
    ({"goal_id": "goal-1", "choice": "route", "option_id": "nearest"}, "REJECTED_NAV_UNKNOWN_OPTION"),
    ({"goal_id": "goal-1", "choice": "route"}, "REJECTED_INVALID_PARAMS"),
])
async def test_resolve_refusals_leave_it_stuck(make_config, params, code):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    cmd = await rig.send("NAV_RESOLVE", "operator-1", params, "res-1")
    assert cmd.current_stage == "execution_failed" and cmd.failure_reason.startswith(code), cmd.failure_reason
    assert rig.nav.status.state == "stuck" and _sent(rig, "follow") == []


async def test_resolve_for_a_goal_that_is_walking_is_refused(make_config):
    rig = await _rig(make_config)
    await rig.goto()
    cmd = await rig.send("NAV_RESOLVE", "operator-1", {"goal_id": "goal-1", "choice": "retry"}, "res-1")
    assert cmd.failure_reason.startswith("REJECTED_NAV_NOT_STUCK")
    assert rig.nav.status.state == "active"


async def test_resolve_meets_the_battery_gate_as_new_work(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    rig.battery = 10.0
    cmd = await (await _resolve(rig, "route", "A"))
    assert cmd.failure_reason == "REJECTED_LOW_BATTERY"
    assert rig.nav.status.state == "stuck"


async def test_resolve_meets_the_supervisors_checks(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    rig.position.quality = "lost"
    cmd = await (await _resolve(rig, "route", "A"))
    assert cmd.failure_reason == "REJECTED_NAV_REFUSED: localization_lost"
    assert rig.nav.status.state == "stuck" and not rig.sup.armed


async def test_resolve_meets_the_pre_walk_check(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    rig.check_answer = lambda r: {"outcome": "lost", "reason": "poor_fit", "x": None, "y": None, "yaw": None,
                                  "from": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "fit": 0.3, "settled": False}
    cmd = await (await _resolve(rig, "route", "A"))
    assert cmd.failure_reason.startswith("REJECTED_NOT_LOCALISED")
    assert rig.nav.status.state == "stuck"


async def test_resolve_under_the_e_stop_is_refused(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    rig.safety.trigger_estop()
    cmd = await (await _resolve(rig, "route", "A"))
    assert cmd.failure_reason == "REJECTED_ESTOP"


async def test_resolve_with_an_option_whose_end_is_in_a_zone_is_refused(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    rig.sender._nav_zone_gate = _zone_gate(("z", "no_go", "lab", [(3.5, -0.5), (4.5, -0.5), (4.5, 0.5), (3.5, 0.5)]))
    cmd = await (await _resolve(rig, "route", "A"))
    assert cmd.failure_reason.startswith("REJECTED_NAV_GOAL")
    assert rig.nav.status.state == "stuck"


# --- every stop still ends a stuck walk ------------------------------------------------------


async def test_nav_cancel_ends_a_stuck_walk(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    await rig.send("NAV_CANCEL", "operator-2", None, "c-1")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator")


async def test_e_stop_ends_a_stuck_walk(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    await rig.send("ESTOP", "operator-2", None, "e-1")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "estop")


async def test_a_new_goal_supersedes_a_stuck_one(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    await rig.goto("goal-2", x_m=1.0, y_m=1.0)
    states = [(s.goal_id, s.state, s.reason) for s in rig.statuses]
    assert ("goal-1", "canceled", "superseded") in states
    assert rig.nav.status.goal_id == "goal-2" and rig.nav.status.state == "active"
    assert not rig.nav.stuck


async def test_taking_control_ends_a_stuck_walk(make_config):
    rig = await _rig(make_config)
    await _stuck_by_abort(rig)
    await rig.send("TAKE_CONTROL", "operator-2", None, "t-1")
    assert rig.nav.status.state == "canceled"
    assert rig.safety.control_owner == "operator-2"


async def test_the_options_arriving_after_a_stop_change_nothing(make_config):
    rig = await _rig(make_config)
    rig.options_answer = None                          # the child does not answer yet
    await rig.goto(x_m=4.0, y_m=0.0)
    await rig.answer("aborted")
    await until(lambda: _sent(rig, "route_options"))
    await rig.send("NAV_CANCEL", "operator-2", None, "c-1")
    rid = _sent(rig, "route_options")[-1]["id"]
    rig.proc.say({"route_options_result": {"id": rid, **_options()}})
    for _ in range(20):
        await asyncio.sleep(0)
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator")


# --- SET_NAV_STUCK_POLICY ------------------------------------------------------------------------


class _Store:
    def __init__(self):
        self.policy = "ask"

    def set_policy(self, policy):
        self.policy = policy


async def test_set_nav_stuck_policy(make_config):
    rig = await _rig(make_config)
    store = _Store()
    rig.sender._nav_stuck_policy = store
    cmd = await rig.send("SET_NAV_STUCK_POLICY", "operator-9", {"policy": "auto"}, "p-1")
    assert cmd.current_stage == "execution_completed" and cmd.result == {"policy": "auto"}
    assert store.policy == "auto"
    bad = await rig.send("SET_NAV_STUCK_POLICY", "operator-9", {"policy": "maybe"}, "p-2")
    assert bad.failure_reason.startswith("REJECTED_INVALID_PARAMS") and store.policy == "auto"


async def test_set_nav_stuck_policy_without_nav_is_refused(make_config):
    rig = await _rig(make_config)
    cmd = await rig.send("SET_NAV_STUCK_POLICY", "operator-9", {"policy": "stop"}, "p-1")
    assert cmd.failure_reason.startswith("REJECTED_NAV_DISABLED")


async def test_auto_survives_its_resolve_running_in_a_task_of_its_own(make_config):
    """On Python 3.10 (the device) asyncio.wait_for runs the command in a new
    task, so the resolve that clears the stuck goal is not the stuck task."""
    rig = await _rig(make_config, policy="auto")

    async def in_its_own_task(*args):
        return await asyncio.ensure_future(rig.sender.auto_resolve_nav(*args))

    rig.nav.on_auto_resolve = in_its_own_task
    await _stuck_by_abort(rig)
    await until(lambda: _sent(rig, "follow"))
    await rig.answer("accepted")
    await until(lambda: rig.sup.armed, "armed")
    assert rig.nav.status.state == "active"


# --- the stall rule (2026-12-08) ------------------------------------------------------------


def _stalling(d, start, end, pose=(0.0, 0.0, 0.0), distance=3.0, acting=False, step=0.5):
    t = start
    while t <= end + 1e-9:
        d.distance(t, distance)
        d.still(t, not acting, pose)
        t += step


def test_standing_with_nothing_to_act_on_is_stuck_after_eight_seconds():
    # Run 20261208-060243 leg 3: MPPI asked ~0.01 m/s for 21 s at an obstacle
    # 0.59 m ahead and the robot stood; the 30 s window called it at 28 s.
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    _stalling(d, 0.0, 7.5)
    assert d.reason(7.5) is None
    _stalling(d, 8.0, 8.0)
    assert d.reason(8.0) == "no_progress" and d.stalled_s(8.0) == 8.0


def test_a_real_move_sent_or_the_robot_moving_starts_the_stall_over():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    _stalling(d, 0.0, 6.0)
    _stalling(d, 6.5, 6.5, acting=True)              # a turnaround or a step sent
    _stalling(d, 7.0, 14.0)
    assert d.reason(14.0) is None
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    _stalling(d, 0.0, 6.0)
    _stalling(d, 6.5, 14.0, pose=(0.2, 0.0, 0.0))    # it crept 0.2 m after all
    assert d.reason(14.0) is None
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    _stalling(d, 0.0, 6.0)
    _stalling(d, 6.5, 14.0, pose=(0.0, 0.0, 0.4))    # it turned 23 degrees
    assert d.reason(14.0) is None
    _stalling(d, 14.5, 14.5, pose=(0.05, 0.0, 0.45))  # small wobbles do not restart it
    assert d.stalled_s(14.5) == 8.0


def test_the_stall_is_not_judged_at_the_goal_without_a_distance_or_a_pose_or_when_off():
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    _stalling(d, 0.0, 20.0, distance=0.4)            # turning to its heading at the goal
    assert d.reason(20.0) is None
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 21):
        d.still(float(t), True, (0.0, 0.0, 0.0))     # no distance to go: unknown
    assert d.reason(20.0) is None
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    for t in range(0, 21):
        d.distance(float(t), 3.0)
        d.still(float(t), True, None)
    assert d.reason(20.0) is None
    d = nav_stuck.StuckDetector(stall_s=0)
    d.reset(0.0)
    _stalling(d, 0.0, 20.0)
    assert d.reason(20.0) is None
    d = nav_stuck.StuckDetector()
    d.reset(0.0)
    d.on_path(_path(failed=True), 0.0)
    _stalling(d, 0.0, 9.5)
    assert d.reason(9.5) is None                     # the planner failing: no_route's, at 10 s


def test_detect_stuck_feeds_the_stall_from_what_the_supervisor_sent():
    import types

    from nav_goals import NavGoalController
    from nav_link import PoseSample
    plan = _path(length=10.0, points=((0.0, 0.0), (10.0, 0.0)))
    det = nav_stuck.StuckDetector()
    det.reset(0.0)
    sup = types.SimpleNamespace(armed=True, last_sent=(0.3, 0.0, 0.0))
    link = types.SimpleNamespace(last_nav_path=plan, last_pose=None)
    me = types.SimpleNamespace(
        _stuck_schema=object(), _accepted=True, _supervisor=sup, _clock=lambda: me.t, _route=None,
        _link=link, _detector=det, _route_sampled_at=None, t=0.0, _robot_xy=lambda: (2.0, 0.0),
        _status=types.SimpleNamespace(goal_id="g"))
    me._nothing_to_act_on = lambda: NavGoalController._nothing_to_act_on(me)
    me._robot_pose = lambda: NavGoalController._robot_pose(me)
    reasons = []
    for step in range(0, 161):                       # 8 s at 20 Hz, sent a real walk
        me.t = step * 0.05
        link.last_pose = PoseSample(2.0, 0.0, 0.0, 0.01, 0.01, me.t)
        reasons.append(NavGoalController._detect_stuck(me))
    assert set(reasons) == {None}
    sup.last_sent = (0.01, 0.0, 0.02)                # MPPI's crawl, under the slowest step
    for step in range(161, 400):
        me.t = step * 0.05
        link.last_pose = PoseSample(2.0, 0.0, 0.0, 0.01, 0.01, me.t)
        reason = NavGoalController._detect_stuck(me)
        if reason is not None:
            break
    assert reason == "no_progress" and me.t == pytest.approx(8.05 + 8.0, abs=0.06)


@pytest.mark.parametrize("sent,nothing", [(None, True), ((0.0, 0.0, 0.0), True), ((0.05, 0.0, 0.08), True),
                                          ((0.06, 0.0, 0.0), False), ((0.0, 0.0, 0.6), False),
                                          ((-0.22, 0.0, 0.0), False), ((0.0, 0.12, 0.0), False)])
def test_what_the_robot_cannot_act_on(sent, nothing):
    import types

    from nav_goals import NavGoalController
    me = types.SimpleNamespace(_supervisor=types.SimpleNamespace(last_sent=sent))
    assert NavGoalController._nothing_to_act_on(me) is nothing
