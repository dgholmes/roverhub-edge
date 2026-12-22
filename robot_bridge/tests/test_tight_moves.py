"""Sideways and backward steps only to get out of a tight spot (2026-12-07):
tight_moves.TightMoves, the rear box, the `rear` line, and the supervisor and
joy_trim ends of it."""
import math

import pytest

import nav_relay_process as relay
from joy_mapping import REVERSE_STEP_STICK
from joy_trim import ClosedLoop
from nav_link import BodyVelocity, CmdVel, ControllerReport, RearReport
from test_nav_link import Clock, make, settle
from test_nav_supervisor import rig  # noqa: F401 -- the fixture
from tight_moves import (REAR_FRESH_S, REVERSE_ASK_MIN_MPS, REVERSE_PERSIST_S, REVERSE_STEP_MPS,
                         SIDESTEP_BUDGET_S, TightMoves)
from tight_spot import (FOLLOW_PATH, FOLLOW_PATH_TIGHT, LETHAL, REAR_BOX, REAR_CLEAR_M,
                        TIGHT_WALKING_MPS, LocalGrid, rear_line)

DT = 0.05


def _run(m, vx, vy, seconds, t0=0.0, tight=True, rear=True, cap=None):
    out, t = None, t0
    for _ in range(int(round(seconds / DT)) + 1):
        out = m.filter(vx, vy, t, tight, rear, cap)
        t += DT
    return out, t


# --- sideways ------------------------------------------------------------------------


def test_a_sidestep_in_a_tight_spot_goes_through():
    m = TightMoves()
    assert m.filter(0.0, 0.15, 0.0, True, False) == (0.0, 0.15)


def test_sideways_while_walking_forward_is_crabbing_and_held():
    m = TightMoves()
    assert m.filter(TIGHT_WALKING_MPS, 0.15, 0.0, True, False) == (TIGHT_WALKING_MPS, 0.0)
    assert m.filter(0.3, -0.1, 0.1, True, False) == (0.3, 0.0)


def test_sideways_outside_the_tight_controller_is_held():
    m = TightMoves()
    assert m.filter(0.0, 0.15, 0.0, False, True) == (0.0, 0.0)


def test_the_sidestep_budget_runs_out_and_a_new_tight_spot_renews_it():
    m = TightMoves()
    (_, vy), t = _run(m, 0.0, 0.15, SIDESTEP_BUDGET_S - 0.1)
    assert vy == 0.15
    (_, vy), t = _run(m, 0.0, 0.15, 0.5, t0=t)
    assert vy == 0.0                                          # spent: no crab down a corridor
    m.filter(0.3, 0.0, t, False, True)                        # back to the normal controller
    assert m.filter(0.0, 0.15, t + DT, True, True) == (0.0, 0.15)


# --- backward ------------------------------------------------------------------------


def test_a_held_backward_ask_with_a_clear_rear_is_the_real_step():
    m = TightMoves()
    (vx, _), t = _run(m, -0.05, 0.0, REVERSE_PERSIST_S - 0.1)
    assert vx == 0.0                                          # not held long enough yet
    (vx, _), _ = _run(m, -0.05, 0.0, 0.2, t0=t)
    assert vx == -REVERSE_STEP_MPS


@pytest.mark.parametrize("tight, rear, cap", [
    (False, True, None),       # the normal controller never backs up
    (True, False, None),       # something behind, or no fresh answer
    (True, True, 0.15),        # a leg cap under the step
])
def test_otherwise_a_backward_ask_is_held_at_zero(tight, rear, cap):
    m = TightMoves()
    (vx, _), _ = _run(m, -0.05, 0.0, 2.0, tight=tight, rear=rear, cap=cap)
    assert vx == 0.0
    assert m.reverse_held > 0 and m.reverse_steps == 0


def test_dither_round_zero_is_not_a_request_to_back_up():
    m = TightMoves()
    t = 0.0
    for i in range(60):                                       # 3 s of -0.01 .. +0.01
        vx, _ = m.filter(-0.01 if i % 2 else 0.01, 0.0, t, True, True)
        assert vx in (0.0, 0.01)
        t += DT
    assert REVERSE_ASK_MIN_MPS > 0.01


def test_a_forward_ask_restarts_the_backward_clock():
    m = TightMoves()
    _, t = _run(m, -0.05, 0.0, 0.4)
    m.filter(0.1, 0.0, t, True, True)
    (vx, _), _ = _run(m, -0.05, 0.0, 0.3, t0=t + DT)
    assert vx == 0.0


def test_the_summary_counts_both():
    m = TightMoves()
    assert m.summary() is None
    _run(m, -0.05, 0.12, 1.0)
    line = m.summary()
    assert "sidestep sent on" in line and "backward step (0.22 m/s) on" in line


# --- the rear box and the relay's `rear` line ------------------------------------------


def _grid(lethal_cells, res=0.05, size=60):
    data = [0] * (size * size)
    for col, row in lethal_cells:
        data[row * size + col] = LETHAL
    # origin so the grid's centre is (0, 0)
    return LocalGrid(data, size, size, res, (-size * res / 2, -size * res / 2, 0.0))


def _cell_at(x, y, res=0.05, size=60):
    return int((x + size * res / 2) / res), int((y + size * res / 2) / res)


def test_the_rear_box_is_behind_the_tail():
    x0, x1, y0, y1 = REAR_BOX
    assert x1 == pytest.approx(-0.38) and x0 == pytest.approx(-0.38 - REAR_CLEAR_M)
    assert y1 == pytest.approx(0.186 + 0.05) and y0 == -y1


def test_lethal_behind_is_seen_and_ahead_or_beside_is_not():
    behind = _grid([_cell_at(-0.55, 0.0)])
    assert behind.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)
    ahead = _grid([_cell_at(0.55, 0.0)])
    assert not ahead.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)
    beside = _grid([_cell_at(-0.55, 0.5)])
    assert not beside.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)


def test_the_rear_box_turns_with_the_body():
    # Facing +y, "behind" is -y.
    g = _grid([_cell_at(0.0, -0.55)])
    assert g.lethal_in_box(0.0, 0.0, math.pi / 2, REAR_BOX)
    assert not g.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)


def test_the_rear_line():
    assert rear_line(True) == {"rear": {"clear": True, "turn_room": False}}
    assert rear_line(False, True) == {"rear": {"clear": False, "turn_room": True}}
    assert relay.REAR_BOX == REAR_BOX


async def test_the_link_keeps_the_latest_rear_line():
    link, proc = await make(clock=Clock(3.0))
    assert link.last_rear is None
    proc.say({"rear": {"clear": True}})                      # an older relay: no turn room
    await settle()
    assert link.last_rear == RearReport(True, 3.0)
    assert link.last_rear.turn_room is False
    proc.say({"rear": {"clear": False, "turn_room": True}})
    await settle()
    assert link.last_rear == RearReport(False, 3.0, turn_room=True)
    proc.say({"rear": {"clear": "yes"}})                     # malformed: skipped
    proc.say({"rear": {"clear": True, "turn_room": 1}})
    await settle()
    assert link.last_rear == RearReport(False, 3.0, turn_room=True)


# --- the supervisor and joy_trim ends ----------------------------------------------------


async def _tick(r, vx, vy=0.0, wz=0.0):
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=vx, vy=vy, wz=wz, captured_at=r.clock())
    await r.sup.tick()
    return r.drive.sets[-1][0]


def _tight(r, tight=True):
    r.link.last_controller = ControllerReport(FOLLOW_PATH_TIGHT if tight else FOLLOW_PATH, True, None, r.clock())


async def test_the_supervisor_holds_sideways_outside_a_tight_spot(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))
    _tight(r, False)
    assert await _tick(r, 0.0, 0.15) == (0.0, 0.0, 0.0)
    _tight(r, True)
    assert await _tick(r, 0.0, 0.15) == (0.0, 0.15, 0.0)


async def test_the_supervisor_steps_back_only_with_a_clear_rear(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))
    _tight(r)
    for _ in range(int(REVERSE_PERSIST_S / 0.1) + 2):
        r.link.last_rear = RearReport(False, r.clock())
        vx, _, _ = await _tick(r, -0.05)
        assert vx == 0.0
        r.clock.t += 0.1
    r.link.last_rear = RearReport(True, r.clock())
    vx, _, _ = await _tick(r, -0.05)
    assert vx == -REVERSE_STEP_MPS
    r.clock.t += REAR_FRESH_S + 0.1                          # the clear answer goes old
    vx, _, _ = await _tick(r, -0.05)
    assert vx == 0.0


def test_joy_trim_sends_the_backward_step_open_loop():
    loop = ClosedLoop()
    for _ in range(40):
        forward, _ = loop.sticks(-REVERSE_STEP_MPS, 0.0, None, DT)
        assert forward == -REVERSE_STEP_STICK
    assert loop.forward.trim == 0.0
    forward, _ = loop.sticks(-0.1, 0.0, None, DT)            # anything less is no step
    assert forward == 0.0


# --- when the steering finds no move (2026-12-07 17:21) ----------------------------------

from nav_link import SteeringFailureReport  # noqa: E402
from tight_moves import (ESCAPE_S, FAILURE_FRESH_S, QUICK_RETRY_S, REPEAT_S, SKIP_GAP_S,  # noqa: E402
                         STEP_STILL_MPS, STEP_WAIT_S, Escape, standing_still)
from tight_spot import (SKIP_WAIT_MIN, SKIP_WAIT_PULSE_S, SkipWait, is_steering_failure,  # noqa: E402
                        steering_failed_line)


def _fail(at, boxed=True):
    return SteeringFailureReport(boxed_in=boxed, captured_at=at)


def test_the_failure_is_read_from_controller_servers_log():
    assert is_steering_failure("controller_server", "Optimizer fail to compute path")
    assert is_steering_failure("/controller_server", "Optimizer fail to compute path")
    assert not is_steering_failure("planner_server", "Optimizer fail to compute path")
    assert not is_steering_failure("controller_server", "Control loop missed its desired rate")
    assert steering_failed_line(True) == {"steering_failed": {"boxed_in": True}}


def test_the_skip_flag_is_a_pulse():
    s = SkipWait()
    assert s.value(0.0) == 1.0 > SKIP_WAIT_MIN               # nothing asked: no skip
    s.request(1.0)
    assert s.value(1.0) == 0.0 <= SKIP_WAIT_MIN
    assert s.value(1.0 + SKIP_WAIT_PULSE_S - 0.01) == 0.0
    assert s.value(1.0 + SKIP_WAIT_PULSE_S) == 1.0           # gone: the next wait is whole


def test_the_retry_starting_is_read_from_controller_servers_log():
    # 2026-12-22 16:55:08.688 "Received a goal ..." then .718 "Optimizer fail":
    # the pulse must be over before the failure, not at it.
    from tight_spot import is_follow_started
    assert is_follow_started("controller_server", "Received a goal, begin computing control effort.")
    assert not is_follow_started("planner_server", "Received a goal, begin computing control effort.")
    assert not is_follow_started("controller_server", "Passing new path to controller.")
    body = relay_source().split("def on_rosout")[1].split("node.create_subscription")[0]
    started, failed = body.index("is_follow_started("), body.index("is_steering_failure(")
    assert started < failed and body.count("skip_wait.cancel()") == 2


def relay_source():
    import pathlib
    return pathlib.Path(relay.__file__).read_text(encoding="utf-8")


def test_a_new_failure_ends_the_skip_pulse():
    # One ask, one wait: the retry that fails inside the pulse gets its wait.
    s = SkipWait()
    s.request(1.0)
    s.cancel()
    assert s.value(1.05) == 1.0
    s.request(2.0)
    assert s.value(2.05) == 0.0
    assert SKIP_WAIT_PULSE_S <= 0.5


def test_boxed_in_with_a_clear_rear_steps_back_then_skips():
    e = Escape()
    f = _fail(10.0)
    t = 10.0
    for i in range(int(ESCAPE_S / 0.1)):
        assert e.update(f, 10.0 + i * 0.1, True) == (-REVERSE_STEP_MPS, False)
    t = 10.0 + ESCAPE_S + 0.01
    assert e.update(f, t, True) == (None, True)
    assert e.update(f, t + 0.1, True) == (None, False)       # once
    assert (e.steps, e.skips, e.cut_short) == (1, 1, 0)
    assert ESCAPE_S * REVERSE_STEP_MPS + 0.17 < REAR_CLEAR_M  # step + worst coast fit the box


def test_boxed_in_with_something_behind_skips_at_once():
    e = Escape()
    assert e.update(_fail(5.0), 5.0, False) == (None, True)
    assert e.steps == 0 and e.skips == 1


def test_with_room_to_turn_the_wait_stays():
    e = Escape()                                     # NAV_QUICK_RETRY off, the default
    f = _fail(5.0, boxed=False)
    for i in range(60):
        assert e.update(f, 5.0 + i * 0.1, True) == (None, False)
    assert e.with_room == 1 and e.skips == 0
    assert "with room to turn" in e.summary()


def test_the_quick_retry_is_off_unless_asked_for(monkeypatch):
    import config as bridge_config
    assert bridge_config.BridgeConfig.__dataclass_fields__["nav_quick_retry"].default is False


def test_with_room_to_turn_the_first_failure_is_retried_quickly():
    # 2026-12-22 17:45: 7 of 11 stops were ONE failure and ~4.5 s of standing.
    e = Escape(quick_retry=True)
    f = _fail(5.0, boxed=False)
    assert e.update(f, 5.0, True) == (None, False)
    assert e.update(f, 5.0 + QUICK_RETRY_S - 0.05, True) == (None, False)   # the robot is still stopping
    assert e.update(f, 5.0 + QUICK_RETRY_S, True) == (None, True)
    assert e.update(f, 5.0 + QUICK_RETRY_S + 0.05, True) == (None, False)   # once
    assert (e.quick, e.skips, e.with_room, e.steps) == (1, 1, 0, 0)
    assert QUICK_RETRY_S >= 0.89 + 2 * 0.2          # the worst stop, then two local costmap updates


def test_with_room_to_turn_a_repeat_keeps_the_wait():
    e = Escape(quick_retry=True)
    first = _fail(5.0, boxed=False)
    e.update(first, 5.0, True)
    assert e.update(first, 5.0 + QUICK_RETRY_S, True) == (None, True)
    again = _fail(8.0, boxed=False)                 # the retry failed too: something is there
    for i in range(60):
        assert e.update(again, 8.0 + i * 0.1, True) == (None, False)
    assert e.with_room == 1 and e.skips == 1
    assert "with room to turn" in e.summary()
    later = _fail(8.0 + REPEAT_S + 0.1, boxed=False)   # a long clear walk later: the first again
    e.update(later, later.captured_at, True)
    assert e.update(later, later.captured_at + QUICK_RETRY_S, True) == (None, True)


def test_a_quick_retry_is_dropped_when_nav2_steers_again_by_itself():
    e = Escape(quick_retry=True)
    f = _fail(5.0, boxed=False)
    e.update(f, 5.0, True, nav_resumed_at=4.95)     # the sample from before the failure
    e.update(f, 5.4, True)                           # quiet
    e.update(f, 5.6, True, nav_resumed_at=5.55)     # a new goal: steering again
    assert e.update(f, 5.0 + QUICK_RETRY_S, True, nav_resumed_at=6.45) == (None, False)
    assert e.skips == 0


def test_a_new_goal_from_the_same_spot_is_still_a_repeat():
    e = Escape(quick_retry=True)
    f = _fail(5.0, boxed=False)
    e.update(f, 5.0, True)
    e.update(f, 5.0 + QUICK_RETRY_S, True)
    e.reset()
    again = _fail(9.0, boxed=False)
    for i in range(30):
        assert e.update(again, 9.0 + i * 0.1, True) == (None, False)


def test_skips_are_never_back_to_back():
    # 2026-12-22 16:55:08, boxed in with something behind: 7 failures in
    # 0.7 s, 7 waits skipped, the tree's six rounds and the goal gone in 1 s.
    e = Escape()
    asked = [e.update(_fail(5.0 + i * 0.1), 5.0 + i * 0.1, False)[1] for i in range(7)]
    assert asked == [True] + [False] * 6
    assert (e.failures, e.skips, e.kept) == (7, 1, 6)
    t = 5.0 + SKIP_GAP_S + 0.1
    assert e.update(_fail(t), t, False) == (None, True)     # a fresh failure after the gap


def test_the_step_stops_when_the_rear_closes_and_still_skips():
    e = Escape()
    f = _fail(1.0)
    assert e.update(f, 1.0, True)[0] == -REVERSE_STEP_MPS
    assert e.update(f, 1.2, False) == (None, True)
    assert e.cut_short == 1


def test_the_step_gives_way_when_nav2_steers_again():
    e = Escape()
    f = _fail(1.0)
    assert e.update(f, 1.0, True)[0] == -REVERSE_STEP_MPS
    assert e.update(f, 1.1, True)[0] == -REVERSE_STEP_MPS                 # Nav2 quiet: the abort
    assert e.update(f, 1.2, True, nav_resumed_at=1.15) == (None, False)   # no skip: it's planning
    assert e.update(f, 1.3, True, nav_resumed_at=0.9)[0] is None          # done either way


def test_the_step_waits_until_nav2s_ask_has_gone_quiet():
    # 2026-12-22 16:57:11.555, failed at 0.2 m/s and turning: the asks after
    # it were wz 0.241 (11.83) and 0.041 (12.03), the velocity smoother
    # ramping down. Before: the step was cut short on its first tick by that
    # tail (6 steps, 5 cut short, 1 wait skipped). Now the tail is neither
    # "Nav2 steering again" nor a moment to send a reversal into.
    e = Escape()
    f = _fail(1.0)
    t = 1.0
    while t < 1.4:                                                         # the falling tail
        assert e.update(f, t, True, nav_resumed_at=t - 0.02) == (None, False)
        assert not e.stepping
        t += 0.05
    start = t
    while t < start + ESCAPE_S:                                            # quiet: the step
        assert e.update(f, t, True) == (-REVERSE_STEP_MPS, False)
        t += 0.05
    assert e.update(f, start + ESCAPE_S + 0.01, True) == (None, True)
    assert (e.steps, e.cut_short, e.skips, e.no_step) == (1, 0, 1, 0)


def test_a_zero_ask_is_not_a_stop_the_step_waits_for_the_measured_speed():
    # 17:45 mission, 45.9 s in: the ask was 0.000 and the robot measured 0.454 m/s.
    e = Escape()
    f = _fail(1.0)
    t = 1.0
    while t < 1.8:                                                         # quiet, still coasting
        assert e.update(f, t, True, standing=False) == (None, False)
        t += 0.05
    assert e.update(f, t, True, standing=True) == (-REVERSE_STEP_MPS, False)
    assert e.steps == 1


def test_a_robot_that_never_reads_standing_gets_no_step_only_the_skip():
    e = Escape()
    f = _fail(1.0)
    t, out = 1.0, []
    while t <= 1.0 + STEP_WAIT_S + 0.1:
        out.append(e.update(f, t, True, standing=False))
        t += 0.05
    assert all(vx is None for vx, _ in out) and [skip for _, skip in out].count(True) == 1
    assert (e.steps, e.no_step) == (0, 1)
    assert STEP_WAIT_S >= 0.5 + 0.89 + 0.3      # the ask's tail, the worst measured stop, margin


def test_standing_is_a_fresh_small_measurement_and_nothing_else():
    from joy_trim import MEASUREMENT_STALE_S as stale
    assert standing_still(BodyVelocity(0.01, -0.01, 0.02, age_s=0.05), stale)
    assert not standing_still(BodyVelocity(0.454, 0.0, 0.0, age_s=0.05), stale)      # coasting
    assert not standing_still(BodyVelocity(0.0, 0.0, 0.3, age_s=0.05), stale)        # still turning
    assert not standing_still(BodyVelocity(0.0, STEP_STILL_MPS, 0.0, age_s=0.05), stale)
    assert not standing_still(None, stale)                                           # missing
    assert not standing_still(BodyVelocity(0.0, 0.0, 0.0, age_s=stale + 0.01), stale)  # stale
    assert not standing_still(BodyVelocity(0.0, 0.0, 0.0, age_s=float("nan")), stale)


async def test_the_supervisor_takes_no_step_without_a_measured_stop(rig):  # noqa: F811
    for velocity in (None, BodyVelocity(0.0, 0.0, 0.0, age_s=5.0), BodyVelocity(0.4, 0.0, 0.0, age_s=0.0)):
        r = rig()
        r.sup.arm(goal_xy=(10.0, 2.0))
        if velocity is not None:
            r.link.body_velocity = lambda now=None, v=velocity: v
        r.link.last_steering_failure = SteeringFailureReport(True, r.clock())
        for _ in range(int(ESCAPE_S / 0.1) + 3):
            r.state.mark_refreshed(r.clock())
            r.link.last_rear = RearReport(True, r.clock())
            await r.sup.tick()
            r.clock.t += 0.1
        assert not [s for s in r.drive.sets if s[0][0] < 0], velocity


def test_no_step_when_the_rear_closes_while_the_robot_slows():
    e = Escape()
    f = _fail(1.0)
    assert e.update(f, 1.0, True, nav_resumed_at=0.98) == (None, False)    # rear clear at the failure
    assert e.update(f, 1.3, False) == (None, True)                         # quiet, but not clear now
    assert e.steps == 0 and not e.stepping


def test_no_step_when_the_ask_never_goes_quiet():
    e = Escape()
    f = _fail(1.0)
    t, out = 1.0, []
    while t <= 1.0 + STEP_WAIT_S + 0.1:
        out.append(e.update(f, t, True, nav_resumed_at=t - 0.02))
        t += 0.05
    assert all(vx is None for vx, _ in out)                                # never a reversal
    skips = [i for i, (_, skip) in enumerate(out) if skip]
    assert len(skips) == 1 and skips[0] * 0.05 > STEP_WAIT_S - 0.06        # once, when the wait is up
    assert (e.steps, e.no_step, e.skips) == (0, 1, 1)


def test_an_old_failure_is_not_acted_on():
    e = Escape()
    assert e.update(_fail(1.0), 1.0 + FAILURE_FRESH_S + 0.1, True) == (None, False)
    assert e.failures == 0 and e.summary() is None


def test_the_relay_takes_skip_wait():
    assert relay.parse_command_line('{"skip_wait": true}') == {"skip_wait": True}
    assert isinstance(relay.parse_command_line('{"skip_wait": 1}'), str)


async def test_the_link_keeps_the_latest_steering_failure_and_sends_the_skip():
    link, proc = await make(clock=Clock(7.0))
    proc.say({"steering_failed": {"boxed_in": True}})
    await settle()
    assert link.last_steering_failure == SteeringFailureReport(True, 7.0)
    proc.say({"steering_failed": {"boxed_in": "yes"}})
    await settle()
    assert link.last_steering_failure == SteeringFailureReport(True, 7.0)
    assert await link.skip_wait() is True
    assert {"skip_wait": True} in proc.sent()


async def test_the_supervisor_steps_out_then_asks_for_the_skip(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))
    skips = []

    async def skip_wait():
        skips.append(r.clock())
        return True

    r.link.skip_wait = skip_wait
    r.link.body_velocity = lambda now=None: BodyVelocity(0.0, 0.0, 0.0, age_s=0.0)
    r.link.last_steering_failure = SteeringFailureReport(True, r.clock())
    for _ in range(int(ESCAPE_S / 0.1) + 3):
        r.state.mark_refreshed(r.clock())
        r.link.last_rear = RearReport(True, r.clock())
        await r.sup.tick()
        r.clock.t += 0.1
    steps = [s for s in r.drive.sets if s[0] == (-REVERSE_STEP_MPS, 0.0, 0.0)]
    assert 0 < len(steps) <= round(ESCAPE_S / 0.1) + 1
    assert len(r.drive.sets) == len(steps)                  # nothing else driven
    assert len(skips) == 1


async def test_the_zero_velocity_of_an_abort_does_not_cut_the_step_short(rig):  # noqa: F811
    # controller_server publishes a zero Twist when it aborts the follow.
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))

    async def skip_wait():
        return True

    r.link.skip_wait = skip_wait
    r.link.body_velocity = lambda now=None: BodyVelocity(0.0, 0.0, 0.0, age_s=0.0)
    r.link.last_steering_failure = SteeringFailureReport(True, r.clock())
    for i in range(3):
        r.clock.t += 0.1
        r.state.mark_refreshed(r.clock())
        r.link.last_rear = RearReport(True, r.clock())
        r.link.last_cmd_vel = CmdVel(0.0, 0.0, 0.0, captured_at=r.clock())
        await r.sup.tick()
        assert r.drive.sets[-1][0] == (-REVERSE_STEP_MPS, 0.0, 0.0), i
    # A moving sample is Nav2 steering again: the step gives way.
    r.clock.t += 0.1
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(0.2, 0.0, 0.0, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0][0] > 0
