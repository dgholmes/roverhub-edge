"""Three safety fixes from the review of the 2026-12-13 PICT 2F-3F runs:

  * TOP-OUT SETTLED (stairs_controller.TopOutWatch): a flight counts done --
    off the flight, level-ground rules -- only once the body is seen level
    and settled walking off its end, never on one pitch sample; until then a
    stop holds standing ON the flight.
  * A SLOW LAST TURN (stairs_controller.turn_progress_needed_deg): the
    progress a line-up turn must make is relative to what is left; a turn
    that does not move is still blocked.
  * CLOSE ENOUGH ONLY WHEN SEEN (stair_align.AlignmentLoop.update(seen=)):
    when the tries run out, close enough is taken only if a detector saw the
    flight after the last try.
"""
import csv
import math
import os

import pytest

import stair_align as sa
import stairs_controller as sc
from stairs_controller import (HIND_CLEAR_M, HOLD_STATE, LEVEL_AT_M, TOP_OUT_EXTRA_M, TOP_OUT_MARGIN_M, TopOutWatch,
                               turn_progress_needed_deg)
from stairs_step import StairsStopped
from test_stair_align import FreeSpace
from test_stairs_controller import BIAS, Rig, first, mark_phases, pitch_1129, release_any_hold, run, when

FIXTURE = os.path.join(os.path.dirname(__file__), "fixtures", "stairs_topout_rl_20261213.csv")
RUN_M = 3.30                       # PICT flight 1's run, as the controller had it
BOUND_M = RUN_M + HIND_CLEAR_M + TOP_OUT_MARGIN_M
LIE_OR_SIT = ("ready", "passive", "emergency", "stand_down", "sit", "sit_down")


def rl_topout_rows():
    with open(FIXTURE, newline="") as f:
        rows = [r for r in csv.reader(line for line in f if not line.startswith("#"))]
    head, body = rows[0], rows[1:]
    out = []
    for r in body:
        d = dict(zip(head, r, strict=True))
        out.append((float(d["t_s"]), float(d["along_m"]), float(d["pitch_deg"]),
                    float(d["z_m"]) if d["z_m"] else None))
    return out


# --- TOP-OUT SETTLED on the real RL top-out ----------------------------------------------


def test_the_real_rl_top_out_settles_after_the_height_stops_rising_and_before_the_bound():
    # 2026-12-13 23:13, flight 1 in RL: off the end the body read 2.0 deg at
    # 0.04 m past and 0.8 at 0.09 m -- level by one sample, the old rule's
    # "loose" -- while the height still rose (1.32 -> 1.36 -> 1.38 m). The
    # watch must not settle on those; it settles once pitch AND height held a
    # full window walking, and before the 0.48 m bound, so the stop there is
    # a confirmed one.
    watch = TopOutWatch()
    settled_at = None
    old_rule_level_at = None
    for t, along, pitch, z in rl_topout_rows():
        if along < RUN_M:
            watch.reset()
            continue
        if old_rule_level_at is None and pitch < sc.CLIMB_PITCH_DEG:
            old_rule_level_at = along
        if watch.update(t, along, 0.0, pitch, z) and settled_at is None:
            settled_at = along
    assert old_rule_level_at == pytest.approx(3.34)          # one sample, 0.04 m past the end
    assert settled_at is not None
    assert 3.53 <= settled_at <= 3.70, settled_at              # the height's rise done, level for a window
    assert settled_at < BOUND_M


def test_the_flight_part_of_the_real_climb_never_reads_settled():
    # Fed every reading on the flight (the controller feeds only those off
    # its end): the climb itself never reads settled.
    watch = TopOutWatch()
    for t, along, pitch, z in rl_topout_rows():
        if along >= RUN_M:
            break
        if along >= 0.0:
            assert not watch.update(t, along, 0.0, pitch, z)


def _feed(watch, pitch_of_t, z_of_t=lambda t: 1.38, speed=0.12, seconds=3.0, dt=0.1):
    """Whether the watch read settled at any time over `seconds` of walking
    off the end at `speed` (a bob's verdict changes with its phase)."""
    t, got = 0.0, False
    while t <= seconds + 1e-9:
        got = watch.update(t, speed * t, 0.0, pitch_of_t(t), z_of_t(t)) or got
        t += dt
    return got


def test_settled_needs_a_window_of_level_pitch_flat_height_and_motion():
    # RL: level pitch, but the height still rising (the hind feet coming up:
    # 0.04 m in the 0.5 s after the edge on 2026-12-13).
    assert not _feed(TopOutWatch(), lambda t: 0.5, z_of_t=lambda t: 1.30 + 0.08 * t)
    # The walk gait's bob off the top, 2..7 deg (2026-12-13): settled.
    assert _feed(TopOutWatch(), lambda t: 4.5 + 2.5 * math.sin(7 * t))
    # A straddle, the hind feet on the step: +8 (the simulator) or +13 (11-29).
    assert not _feed(TopOutWatch(), lambda t: 8.0)
    assert not _feed(TopOutWatch(), lambda t: 13.0)
    # A bob that crosses CLIMB_PITCH_DEG (the 21:44 run, 5 +- 6): never settled.
    assert not _feed(TopOutWatch(), lambda t: 5.0 + 6.0 * math.sin(7 * t))
    # Standing still reading level proves nothing (balance_stand levels the body on a step).
    assert not _feed(TopOutWatch(), lambda t: 0.2, speed=0.0)
    # One level sample is not a window.
    w = TopOutWatch()
    assert not w.update(0.0, 0.0, 0.0, 0.1, 1.38)


def test_settled_stands_through_a_stop_and_falls_to_a_deep_reading_or_a_height_change():
    w = TopOutWatch()
    assert _feed(w, lambda t: 0.3)
    # Stopped against the glass: no more motion, still level -- it stands.
    for k in range(30):
        assert w.update(4.0 + 0.1 * k, 0.36, 0.0, 0.4, 1.38)
    # A deep reading breaks it.
    assert not w.update(7.5, 0.36, 0.0, sc.CLIMB_PITCH_DEG + 0.5, 1.38)
    w2 = TopOutWatch()
    assert _feed(w2, lambda t: 0.3)
    assert not w2.update(4.0, 0.4, 0.0, 0.3, 1.38 + 0.05)


# --- TOP-OUT SETTLED in the controller ---------------------------------------------------


def _straddle_then(after_deg, straddle_until_m=1.5, direction="up"):
    """pitch_1129 with the top-out (up) or the walk-off (down) reading
    `after_deg` above the baseline -- under CLIMB_PITCH_DEG -- until the centre
    is `straddle_until_m` past the flight's end: the hind feet still on the
    last step, as far as the sensors say."""
    base = pitch_1129(direction)
    lane_y = 0.0 if direction == "up" else 1.2     # flight 1 up, or flight 2 down: both end at x = 2.7

    def pitch(world):
        if abs(world.y - lane_y) < 0.6:
            past = world.x - 2.7
            if 0.0 <= past < straddle_until_m:
                return BIAS + after_deg
        return base(world)
    return pitch


def _never_lay_down(rig):
    assert not [s for s in rig.adapter.states if s in LIE_OR_SIT], rig.adapter.states


async def test_a_top_out_still_reading_8_deg_holds_standing_on_the_flight():
    # Before: off the top and one reading under CLIMB_PITCH_DEG at 0.48 m was
    # "hind clear" -- the flight done, the robot on level-ground rules, so a
    # later give-up lay it down with the hind feet perhaps on the last step.
    # Now: it walks on to where level is expected (+ one window) to see it
    # settle, and still straddled there stops, held standing ON the flight,
    # calling for help.
    rig = Rig()
    rig.world.pitch_fn = _straddle_then(8.0)
    marks = mark_phases(rig)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "top_out_unconfirmed" in stopped.value.detail
    assert not any(m[0] == "landing" for m in marks)
    past = rig.world.x - 2.7
    assert LEVEL_AT_M + TOP_OUT_EXTRA_M <= past <= LEVEL_AT_M + TOP_OUT_EXTRA_M + 0.05
    assert rig.adapter.states[-1] == HOLD_STATE
    _never_lay_down(rig)
    # Still on the flight for whoever takes over: a lie-down is refused.
    assert rig.controller.left_on_flight
    assert rig.controller.state_refusal("ready")


async def test_a_take_over_of_an_unconfirmed_top_out_is_held_standing_never_laid_down():
    rig = Rig()
    rig.world.pitch_fn = _straddle_then(8.0)
    decisions = []

    def give_up_then_take_over():
        decisions.append(rig.controller.request_stop("low_battery"))
        rig.controller.request_stop("take_control")
    when(rig, lambda: rig.controller._phase == "safe_stopped", give_up_then_take_over)
    with pytest.raises(StairsStopped):
        await run(rig)
    assert decisions
    _never_lay_down(rig)
    assert rig.controller.left_on_flight


async def test_an_rl_like_top_out_level_at_once_but_still_rising_stops_confirmed_at_the_bound():
    # The RL body reads level as soon as its front is off the top; its height
    # rises another few cm as the hind feet come up. Level from the edge on,
    # the height rising for the first 0.25 m: the flight is done at the
    # bound, confirmed, and the landing is walked.
    rig = Rig()
    base = pitch_1129("up")

    def pitch(world):
        if abs(world.y) < 0.6 and 0.0 <= world.x - 2.7 < 1.5:
            return BIAS + 0.5 * math.sin(9 * world.clock.t)
        return base(world)
    rig.world.pitch_fn = pitch
    odometry = rig.world.odometry

    def rising():
        o = odometry()
        past = rig.world.x - 2.7
        if abs(rig.world.y) < 0.6 and 0.0 <= past < 0.25:
            return sc.Odometry(x=o.x, y=o.y, z=o.z - 0.06 + 0.24 * past, pitch=o.pitch, yaw=o.yaw, age_s=o.age_s)
        return o
    rig.controller._odometry = rising
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert 2.7 + HIND_CLEAR_M <= x_landing <= 2.7 + HIND_CLEAR_M + TOP_OUT_MARGIN_M + 0.08
    _never_lay_down(rig)


async def test_going_down_a_walk_off_still_pitched_at_the_bound_holds_standing():
    # Descending: past the foot by the bound and still reading nose-down
    # (under CLIMB_PITCH_DEG) -- the hind feet may be on the bottom step.
    rig = Rig("down")
    rig.world.pitch_fn = _straddle_then(-8.0, direction="down")
    marks = mark_phases(rig)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig, "down")
    assert stopped.value.where == "flight" and "top_out_unconfirmed" in stopped.value.detail
    assert not any(m[0] == "landing" for m in marks)
    _never_lay_down(rig)


async def test_going_down_a_settled_walk_off_still_ends_the_flight():
    rig = Rig("down")
    rig.world.pitch_fn = pitch_1129("down")
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig, "down")
    assert any(m[0] == "landing" for m in marks)
    _never_lay_down(rig)


# --- A SLOW LAST TURN --------------------------------------------------------------------


def test_the_progress_a_turn_needs_is_relative_to_what_is_left():
    assert turn_progress_needed_deg(90.0) == sc.ALIGN_NO_PROGRESS_DEG
    assert turn_progress_needed_deg(7.0) == sc.ALIGN_NO_PROGRESS_DEG
    assert turn_progress_needed_deg(4.0) == pytest.approx(1.5)
    assert turn_progress_needed_deg(1.5) == sc.ALIGN_MIN_TURN_PROGRESS_DEG
    assert turn_progress_needed_deg(-4.0) == pytest.approx(1.5)


async def test_a_slow_last_few_degrees_of_turn_are_not_blocked():
    # 4.5 deg to turn and a robot that answers at ~1 deg/s: under the old
    # 3 deg in 2 s it was "blocked" with the turn nearly made.
    from stair_align import TurnInPlace
    rig = Rig()
    rig.world.turn_gain = math.radians(1.0) / sc.MIN_TURN_RATE
    yaw0 = rig.world.yaw
    await rig.controller.run_primitives((TurnInPlace(math.radians(4.5), math.radians(4.5)),))
    assert abs(math.degrees(rig.world.yaw - yaw0) - 4.5) <= sc.ALIGN_TURN_DONE_DEG + 0.1


async def test_a_turn_that_stalls_with_a_few_degrees_left_is_still_blocked():
    # 2026-12-13 23:14: the robot stood still 11 s short of its last turn and
    # nothing caught it. A stall with a few degrees left is still blocked, in
    # the same window as any other.
    from stair_align import TurnInPlace
    rig = Rig()
    rig.world.turn_gain = 0.0
    t0 = rig.clock.t
    with pytest.raises(RuntimeError, match="blocked") as blocked:
        await rig.controller.run_primitives((TurnInPlace(math.radians(4.0), math.radians(4.0)),))
    assert blocked.value.move == "turn" and blocked.value.turn_sign == 1.0
    assert rig.clock.t - t0 <= sc.ALIGN_NO_PROGRESS_S + 1.0
    assert rig.world.v == (0.0, 0.0, 0.0)


async def test_a_turn_that_stalls_near_its_end_is_blocked_within_the_window():
    # Turning 30 deg normally, then nothing with ~3 deg to go.
    from stair_align import TurnInPlace
    rig = Rig()
    yaw0 = rig.world.yaw
    step = rig.world.step
    stalled = []

    def stalling(dt):
        if not stalled and math.degrees(rig.world.yaw - yaw0) >= 27.0:
            rig.world.turn_gain = 0.0
            stalled.append(rig.clock.t)
        step(dt)
    rig.world.step = stalling
    with pytest.raises(RuntimeError, match="blocked"):
        await rig.controller.run_primitives((TurnInPlace(math.radians(30.0), math.radians(30.0)),))
    assert stalled and rig.clock.t - stalled[0] <= sc.ALIGN_NO_PROGRESS_S + 1.0


# --- A WEAK LAST TURN (2026-12-23) --------------------------------------------------------


def _answers_only_above(rig, onset, gain=0.5):
    """RL in place on rover-jetson, 2026-12-23 20:20: asked 0.15-0.2 rad/s the
    robot stood (0.01 rad/s); asked 0.35-0.4 it turned at about half that."""
    step = rig.world.step

    def deadband(dt):
        rig.world.turn_gain = gain if abs(rig.world.v[2]) >= onset - 1e-6 else 0.0
        step(dt)
    rig.world.step = deadband


@pytest.mark.parametrize("degrees", [16.0, -16.0, 8.0, 4.0])
async def test_a_turn_the_robot_does_not_answer_is_asked_harder_before_it_is_blocked(degrees):
    # The 2F flight 1 line-up: +16 deg, stood with 8.3 deg to go on open
    # floor, "blocked", and the climb refused.
    from stair_align import TurnInPlace
    rig = Rig()
    _answers_only_above(rig, 0.30)
    asked = []
    real = rig.controller._driver.set_velocity

    async def noting(velocity, gait, *a, **kw):
        asked.append(abs(velocity[2]))
        return await real(velocity, gait, *a, **kw)
    rig.controller._driver.set_velocity = noting
    yaw0 = rig.world.yaw
    await rig.controller.run_primitives((TurnInPlace(math.radians(degrees), math.radians(degrees)),))
    assert abs(math.degrees(rig.world.yaw - yaw0) - degrees) <= sc.ALIGN_TURN_DONE_DEG + 0.5
    assert max(asked) <= sc.TURN_RATE + 1e-6      # never harder than any other line-up turn
    assert rig.world.v == (0.0, 0.0, 0.0)


async def test_a_turn_the_robot_answers_is_not_asked_harder():
    from stair_align import TurnInPlace
    rig = Rig()
    asked = []
    real = rig.controller._driver.set_velocity

    async def noting(velocity, gait, *a, **kw):
        asked.append(abs(velocity[2]))
        return await real(velocity, gait, *a, **kw)
    rig.controller._driver.set_velocity = noting
    await rig.controller.run_primitives((TurnInPlace(math.radians(8.0), math.radians(8.0)),))
    assert max(asked) <= math.radians(8.0) * sc.K_YAW + sc.YAW_QUANTUM


# --- CLOSE ENOUGH ONLY WHEN SEEN ---------------------------------------------------------


def _loop_out_of_tries(pose_off, seen):
    target = sa.StairTarget(0.0, 0.0, 0.0)
    space = FreeSpace.from_predicate(lambda x, y: x < 0.0, (-4.0, -2.0, 1.0, 2.0), resolution=0.02)
    loop = sa.AlignmentLoop(space, max_iterations=3)
    loop.standoff, loop.iteration = 0.55, 3
    along, lat, yaw = pose_off
    return loop.update((-0.55 - along, lat, math.radians(yaw)), target, seen=seen)


@pytest.mark.parametrize("seen", [None, False])
def test_close_enough_on_a_believed_error_is_refused_when_the_tries_run_out(seen):
    # 2026-12-13 23:14: lost, detect_stairs not_seen -- the line-up's error
    # was odometry's belief. Close enough by it is not taken.
    dec = _loop_out_of_tries((0.12, 0.02, 2.3), seen)
    assert dec.status == "refuse" and dec.refusal.reason == "iterations_exhausted"
    assert "no detector saw the flight" in dec.refusal.detail


def test_close_enough_seen_by_a_detector_still_goes():
    assert _loop_out_of_tries((0.12, 0.02, 2.3), True).status == "done"


@pytest.mark.parametrize("seen", [None, False])
def test_close_enough_with_no_further_plan_is_refused_unless_seen(seen):
    target = sa.StairTarget(0.0, 0.0, 0.0)
    nothing = FreeSpace.from_predicate(lambda x, y: x < -9.0, (-4.0, -2.0, 1.0, 2.0), resolution=0.02)
    loop = sa.AlignmentLoop(nothing)
    loop.standoff = 0.55
    dec = loop.update((-0.60, 0.10, math.radians(5.0)), target, seen=seen)
    assert dec.status == "refuse" and "no detector saw the flight" in dec.refusal.detail


# --- the simulator's ground truth: never off the flight with a foot on a step ------------


@pytest.mark.parametrize("mode", ["controller", "hybrid"])
@pytest.mark.parametrize("down", [False, True])
@pytest.mark.parametrize("straddle_m", [None, 0.3, 0.5])
async def test_the_controller_never_counts_itself_off_a_flight_with_a_foot_on_a_step(make_config, mode, down,
                                                                                       straddle_m):
    """On every tick of a whole staircase (PICT, up or down, a body that reads
    straddled `straddle_m` past a flight's end): whenever the controller is
    walking and says it is off the flight, the simulator's truth agrees --
    no nose or tail on a step. And it is never laid down on a step."""
    import stairs_sim as S
    from test_stairs_sim import _sim, _walk
    sim = _sim(make_config, mode, down=down, straddle_m=straddle_m)
    c, w = sim.controller, sim.world
    wrong = []
    move = w.move
    climbing = {"on": False}     # on this flight since its entry (the first ENTRY_LEVEL_M is the foot, level)

    def checking(dx_body, dyaw):
        move(dx_body, dyaw)
        if not c.engaged or c._phase == "landing":
            climbing["on"] = False
        climbing["on"] = climbing["on"] or (c.engaged and c._on_flight)
        if (c.engaged and not c._on_flight and w.on_flight()
                and (c._phase == "landing" or (c._phase in ("flight", "finishing") and climbing["on"]))):
            wrong.append((round(w.t, 2), c._phase, round(w.x, 3), round(w.y, 3)))
    w.move = checking
    task = await _walk(sim, S.plan_down() if down else S.plan_up())
    if task.exception() is None:
        assert w.floor == (S.LOWER if down else S.UPPER)
    assert not wrong, wrong[:5]
    sim.never_cut_on_a_flight()
