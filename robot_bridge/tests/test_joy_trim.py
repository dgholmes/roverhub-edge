"""joy_trim: the closed loop that trims Nav2's /joy sticks against the robot's
measured speed.

Pure functions against a simulated plant, so nothing here needs ROS or a
robot. The plant is the curve itself read backwards -- the speed a stick gives
-- times a factor, with the curve's dead zone: a stick under the first point
does nothing. Factor 1.0 is the robot the curves were measured on; 0.15 is the
one the robot was on 2026-11-11 at a 10 % speed setting, where a 0.1 rad/s
rotate-to-heading barely turned it. The measurement reaches the loop one tick
late, as /odom does.
"""
import math

import pytest

from joy_mapping import FORWARD_CURVE, JOY_HZ, TURN_CURVE, stick_for
from joy_trim import (
    HELD_FRACTION,
    HELD_S,
    MAX_STEP_S,
    MEASUREMENT_STALE_S,
    TRIM_CAP,
    TRIM_DECAY_S,
    TRIM_HOLD_S,
    AxisTrim,
    ClosedLoop,
    Measured,
    fresh,
)

DT = 1.0 / JOY_HZ


def plant(stick, curve, factor):
    """The speed `stick` gives on a robot doing `factor` x `curve`: 0 in the
    dead zone under the curve's first stick, the top speed past its last."""
    sign = 1.0 if stick > 0 else -1.0
    mag = abs(stick)
    if mag < curve[0][0]:
        return 0.0
    for (s0, v0), (s1, v1) in zip(curve, curve[1:], strict=False):
        if mag <= s1:
            return sign * factor * (v0 + (v1 - v0) * (mag - s0) / (s1 - s0))
    return sign * factor * curve[-1][1]


def run_turn(target, factor, seconds=4.0, loop=None):
    """Turn at `target` rad/s against the plant; [(t, measured, trim, stick)]."""
    loop = loop or ClosedLoop()
    measured, t, out = None, 0.0, []
    while t < seconds:
        _forward, stick = loop.sticks(0.0, target, measured, DT)
        speed = plant(stick, TURN_CURVE, factor) if stick else 0.0
        measured = Measured(vx=0.0, wz=speed, age_s=0.0)
        t += DT
        out.append((t, speed, loop.turn.trim, stick))
    return out


def run_forward(target, factor, seconds=4.0):
    loop = ClosedLoop()
    measured, t, out = None, 0.0, []
    while t < seconds:
        stick, _turn = loop.sticks(target, 0.0, measured, DT)
        speed = plant(stick, FORWARD_CURVE, factor) if stick else 0.0
        measured = Measured(vx=speed, wz=0.0, age_s=0.0)
        t += DT
        out.append((t, speed, loop.forward.trim, stick))
    return out


# --- the acceptance cases --------------------------------------------------------


def test_a_weak_robot_is_brought_to_a_slow_turn_within_a_second_and_a_half():
    """0.15 x the curve plus its dead zone: open loop, 0.1 rad/s gets the
    floor stick and 0.027 rad/s. The loop must reach 20 % of the target in
    ~1.5 s and stay there."""
    out = run_turn(0.1, 0.15)
    open_loop = plant(stick_for(0.1, TURN_CURVE), TURN_CURVE, 0.15)
    assert open_loop < 0.03
    within = [i for i, (_t, speed, _trim, _s) in enumerate(out) if abs(speed - 0.1) <= 0.02]
    first = within[0]
    assert out[first][0] <= 1.5
    assert all(abs(speed - 0.1) <= 0.02 for _t, speed, _trim, _s in out[first:])
    assert abs(out[-1][2]) <= TRIM_CAP


@pytest.mark.parametrize("target", [0.2, 0.4, 0.63, 0.8, -0.4])
def test_on_the_robot_the_turn_curve_was_measured_on_the_trim_stays_near_zero(target):
    out = run_turn(target, 1.0)
    assert max(abs(trim) for _t, _v, trim, _s in out) < 0.01
    assert out[-1][1] == pytest.approx(target, abs=0.01)


@pytest.mark.parametrize("target", [0.1, 0.3, 0.45, -0.2])
def test_on_the_robot_the_forward_curve_was_measured_on_the_trim_stays_near_zero(target):
    out = run_forward(target, 1.0)
    assert max(abs(trim) for _t, _v, trim, _s in out) < 0.01


def test_a_target_under_the_floor_keeps_the_floor_stick_and_does_not_hunt():
    """0.1 rad/s on the curve's own robot: the floor stick gives 0.18, too
    fast, but under the floor the robot stops. The stick stays at the floor --
    the dead zone is not a place to look for a slower speed."""
    out = run_turn(0.1, 1.0)
    assert {stick for _t, _v, _trim, stick in out} == {TURN_CURVE[0][0]}
    assert all(trim == 0.0 for _t, _v, trim, _s in out)


def test_a_robot_faster_than_the_curve_is_trimmed_down_but_never_reversed():
    out = run_turn(0.5, 2.0)
    assert out[-1][1] == pytest.approx(0.5, rel=0.2)
    assert all(stick >= TURN_CURVE[0][0] for _t, _v, _trim, stick in out)
    assert min(trim for _t, _v, trim, _s in out) < -0.05


# --- stops and zero ----------------------------------------------------------------


def test_a_zero_target_gives_zero_stick_and_drops_the_trim():
    loop = ClosedLoop()
    run_turn(0.1, 0.15, loop=loop)
    assert loop.turn.trim > 0.1
    # The robot is still turning, and the measurement says so: nothing may
    # push an axis that was asked to stand still.
    forward, turn = loop.sticks(0.0, 0.0, Measured(vx=0.2, wz=0.1, age_s=0.0), DT)
    assert (forward, turn) == (0.0, 0.0)
    assert loop.turn.trim == 0.0 and loop.forward.trim == 0.0


def test_an_axis_asked_for_zero_moves_nothing_while_the_other_is_trimmed():
    """A rotate-to-heading: vx 0, wz non-zero. The forward axis stays at 0
    however much the body sways forward and back."""
    loop = ClosedLoop()
    for i in range(100):
        forward, _turn = loop.sticks(0.0, 0.3, Measured(vx=0.05 * (-1) ** i, wz=0.1, age_s=0.0), DT)
        assert forward == 0.0
    assert loop.forward.trim == 0.0 and loop.turn.trim > 0.0


def test_reset_drops_both_trims():
    loop = ClosedLoop()
    run_turn(0.1, 0.15, loop=loop)
    loop.reset()
    assert loop.turn.trim == 0.0
    assert loop.sticks(0.0, 0.1, None, DT)[1] == TURN_CURVE[0][0]


def test_a_sign_change_resets_that_axis():
    loop = ClosedLoop()
    run_turn(0.1, 0.15, loop=loop)
    assert loop.turn.trim > 0.1
    _f, stick = loop.sticks(0.0, -0.1, Measured(0.0, 0.0, 0.0), 0.0)
    assert loop.turn.trim == 0.0 and stick == -TURN_CURVE[0][0]


# --- stale measurements ---------------------------------------------------------------


@pytest.mark.parametrize("measured", [
    None,
    Measured(vx=0.0, wz=0.0, age_s=MEASUREMENT_STALE_S + 0.01),
    Measured(vx=0.0, wz=0.0, age_s=-0.01),            # dated in the future
    Measured(vx=float("nan"), wz=0.0, age_s=0.0),
    Measured(vx=0.0, wz=0.0, age_s=float("nan")),
    object(),                                          # not a measurement at all
])
def test_a_missing_old_or_broken_measurement_is_not_fresh(measured):
    assert fresh(measured) is None


def test_a_recent_measurement_is_fresh():
    assert fresh(Measured(vx=0.1, wz=-0.2, age_s=MEASUREMENT_STALE_S)) == Measured(0.1, -0.2, MEASUREMENT_STALE_S)


def test_without_a_measurement_the_trim_is_frozen_then_decays_and_never_integrates():
    axis = AxisTrim("turn", TURN_CURVE, 0.45)
    axis.sign, axis.trim = 1, 0.2
    held = int(TRIM_HOLD_S / DT) - 1
    for _ in range(held):
        axis.step(0.1, None, DT)
    assert axis.trim == 0.2  # frozen: a dropout of a report or two keeps it
    for _ in range(int(3 * TRIM_DECAY_S / DT)):
        axis.step(0.1, None, DT)
    assert 0.0 < axis.trim < 0.2 * math.exp(-2.0)  # decayed, toward open loop
    # Fresh again: integration resumes from where the decay left it.
    before = axis.trim
    axis.step(0.1, 0.0, DT)
    assert axis.trim > before


def test_a_late_tick_integrates_at_most_one_bounded_step():
    axis = AxisTrim("turn", TURN_CURVE, 0.45)
    axis.step(0.1, 0.0, 30.0)
    bounded = AxisTrim("turn", TURN_CURVE, 0.45)
    bounded.step(0.1, 0.0, MAX_STEP_S)
    assert axis.trim == pytest.approx(bounded.trim) and axis.trim > 0.0


# --- anti-windup ------------------------------------------------------------------------


def test_the_trim_is_bounded_and_the_stick_never_passes_the_curves_top():
    """A turn near the top of the curve on a half-speed robot: more stick past
    0.8 is unmeasured, so the trim stops where the stick meets it."""
    out = run_turn(1.0, 0.5)
    assert all(abs(stick) <= TURN_CURVE[-1][0] for _t, _v, _trim, stick in out)
    assert max(trim for _t, _v, trim, _s in out) <= TURN_CURVE[-1][0] - stick_for(1.0, TURN_CURVE) + 1e-9
    assert out[-1][3] == pytest.approx(TURN_CURVE[-1][0])  # it does get all of the top


def test_a_robot_that_needs_more_than_the_cap_keeps_the_cap():
    """Moving, but short even at the cap: the most it can do, not held back."""
    out = run_forward(0.3, 0.5)
    assert out[-1][2] == pytest.approx(TRIM_CAP)
    assert out[-1][1] > HELD_FRACTION * 0.3


def test_a_robot_held_back_lets_its_trim_decay_and_takes_it_up_again_once_free():
    """Something it cannot overcome: the trim reaches the cap, the robot does
    not move, and after HELD_S the trim decays rather than pushing on."""
    axis = AxisTrim("forward", FORWARD_CURVE, 0.3)
    t = 0.0
    while axis.trim < TRIM_CAP:
        axis.step(0.2, 0.0, DT)
        t += DT
        assert t < 10.0
    for _ in range(int(HELD_S / DT) + 1):
        axis.step(0.2, 0.0, DT)
    assert axis.held
    for _ in range(int(2 * TRIM_DECAY_S / DT)):
        axis.step(0.2, 0.0, DT)
    assert axis.trim < 0.5 * TRIM_CAP
    # Free again: it moves, and the loop works on it again.
    before = axis.trim
    axis.step(0.2, 0.1, DT)
    assert not axis.held and axis.trim > before


# --- the per-goal numbers ------------------------------------------------------------------


def test_the_goal_summary_has_each_axis_error_and_max_trim_and_then_resets():
    loop = ClosedLoop()
    assert loop.end_goal() is None  # never ran: nothing to say
    run_turn(0.1, 0.15, loop=loop)
    loop.sticks(0.0, 0.1, None, DT)
    summary = loop.end_goal()
    assert "forward mean |error| not asked to move" in summary
    assert "turn mean |error| 0.0" in summary and "rad/s over" in summary
    assert "max |trim| 0.2" in summary  # the turn's, about 0.21; forward's is 0.00
    assert "stale on 2 of" in summary  # the first tick has no measurement yet, and the last
    assert loop.end_goal() is None and loop.turn.trim == 0.0
