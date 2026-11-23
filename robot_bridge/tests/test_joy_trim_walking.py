"""joy_trim while Nav2 walks the robot forward: no lifted micro-turns.

On 2026-11-23 the Pictlab route walked straight lines as a left-right zigzag
(48-87 deg of heading change per metre on near-straight legs, under RPP and
MPPI alike), and the bridge's own summary read a turn tracking error of
0.39-0.43 rad/s with the turn trim pinned at its 0.30 cap on every walk. The
mechanism: Nav2's controller corrects heading with small, sign-changing yaw
rates (a few hundredths of a rad/s); stick_for lifts every one of them to the
dead-zone floor, stick 0.3 = 0.18 rad/s, and the trim -- dividing its error by
that floor -- pushes the stick further while the robot's yaw lags a reversal.
Each tiny correction became a full turn, the robot overshot, and the next
correction went the other way.

So while walking (a forward target), a turn under WALK_TURN_ON_RADPS is no
turn; once turning it carries on until under WALK_TURN_OFF_RADPS (hysteresis,
so a request hovering at the threshold does not flicker), and it is the
curve's open-loop stick with no trim: the yaw rate odometry reports while
walking is mostly the gait's own sway. A turn in place (no forward target)
keeps the floor lift and the trim: rotating to a heading needs them.
"""
import pytest

from joy_mapping import JOY_HZ, TURN_CURVE, stick_for
from joy_trim import WALK_TURN_OFF_RADPS, WALK_TURN_ON_RADPS, ClosedLoop, Measured

DT = 1.0 / JOY_HZ


def _measured(vx=0.3, wz=0.0):
    return Measured(vx=vx, wz=wz, age_s=0.05)


def test_the_thresholds_sit_under_the_floor_and_off_under_on():
    floor_speed = TURN_CURVE[0][1]
    assert 0 < WALK_TURN_OFF_RADPS < WALK_TURN_ON_RADPS <= floor_speed / 2


def test_small_sign_changing_corrections_while_walking_give_no_turn():
    loop = ClosedLoop()
    for i in range(200):
        wz = 0.03 if i % 3 else -0.04
        _, turn = loop.sticks(0.3, wz, _measured(wz=0.4 if i % 2 else -0.4), DT)
        assert turn == 0.0
    assert loop.turn.trim == 0.0


def test_a_real_turn_while_walking_uses_the_curve_and_no_trim():
    loop = ClosedLoop()
    for _ in range(100):
        # the robot apparently far short of the target: an untrimmed stick anyway
        _, turn = loop.sticks(0.3, 0.12, _measured(wz=0.0), DT)
        assert turn == pytest.approx(stick_for(0.12, TURN_CURVE))
    assert loop.turn.trim == 0.0
    _, turn = loop.sticks(0.3, -0.5, _measured(wz=0.0), DT)
    assert turn == pytest.approx(stick_for(-0.5, TURN_CURVE))


def test_hysteresis_keeps_a_walking_turn_until_it_falls_under_the_off_threshold():
    loop = ClosedLoop()
    between = (WALK_TURN_ON_RADPS + WALK_TURN_OFF_RADPS) / 2
    assert loop.sticks(0.3, between, _measured(), DT)[1] == 0.0       # not started yet
    assert loop.sticks(0.3, WALK_TURN_ON_RADPS + 0.01, _measured(), DT)[1] > 0
    assert loop.sticks(0.3, between, _measured(), DT)[1] > 0          # still turning
    assert loop.sticks(0.3, WALK_TURN_OFF_RADPS - 0.01, _measured(), DT)[1] == 0.0
    assert loop.sticks(0.3, between, _measured(), DT)[1] == 0.0       # stopped again


def test_a_walking_turn_that_reverses_must_clear_the_on_threshold_again():
    loop = ClosedLoop()
    assert loop.sticks(0.3, 0.15, _measured(), DT)[1] > 0
    between = (WALK_TURN_ON_RADPS + WALK_TURN_OFF_RADPS) / 2
    assert loop.sticks(0.3, -between, _measured(), DT)[1] == 0.0
    assert loop.sticks(0.3, -0.15, _measured(), DT)[1] < 0


def test_a_turn_in_place_still_gets_the_floor_and_the_trim():
    loop = ClosedLoop()
    _, turn = loop.sticks(0.0, 0.05, _measured(vx=0.0, wz=0.0), DT)
    assert turn >= TURN_CURVE[0][0]                                   # lifted to the floor (or past it)
    for _ in range(40):
        loop.sticks(0.0, 0.3, _measured(vx=0.0, wz=0.05), DT)
    assert loop.turn.trim > 0                                         # trimmed up


def test_the_summary_counts_the_walking_turns_held_at_zero():
    loop = ClosedLoop()
    for _ in range(10):
        loop.sticks(0.3, 0.02, _measured(), DT)
    assert "turn held at 0 while walking on 10 ticks" in loop.summary()


# -- the last centimetres: Nav2's smallest forward asks are no step ------------

from joy_mapping import FORWARD_CURVE  # noqa: E402
from joy_trim import NAV_FORWARD_MIN_MPS  # noqa: E402


def test_a_forward_ask_under_the_minimum_is_no_step():
    loop = ClosedLoop()
    for vx in (0.01, 0.03, NAV_FORWARD_MIN_MPS - 0.001, -0.04):
        forward, _ = loop.sticks(vx, 0.0, _measured(vx=0.0), DT)
        assert forward == 0.0
    assert loop.forward.trim == 0.0


def test_a_forward_ask_at_or_over_the_minimum_while_stepping_still_gets_at_least_the_floor():
    loop = ClosedLoop()
    loop.sticks(0.3, 0.0, _measured(), DT)
    forward, _ = loop.sticks(NAV_FORWARD_MIN_MPS, 0.0, _measured(), DT)
    assert forward >= FORWARD_CURVE[0][0]


def test_with_its_forward_ask_dropped_a_turn_is_a_turn_in_place():
    # The approach scales both axes down together near an obstacle; what is
    # left of the turn is turned in place, with the floor and the trim.
    loop = ClosedLoop()
    _, turn = loop.sticks(0.02, 0.05, _measured(vx=0.0), DT)
    assert turn >= TURN_CURVE[0][0]


def test_the_summary_counts_the_dropped_forward_asks():
    loop = ClosedLoop()
    for _ in range(4):
        loop.sticks(0.02, 0.0, _measured(vx=0.0), DT)
    assert f"forward under {NAV_FORWARD_MIN_MPS} m/s dropped on 4 ticks" in loop.summary()


# -- no flicker between standing and the floor speed ---------------------------

from joy_trim import NAV_FORWARD_RESUME_MPS  # noqa: E402


def test_resuming_needs_the_floor_speed_so_an_ask_hovering_at_the_minimum_does_not_flicker():
    # Pictlab, 2026-11-23: inside the slow zone (x0.4) MPPI's ~0.1-0.15 m/s
    # asks landed either side of the minimum, and the speed flicked between 0
    # and the floor -- up to 113 dropped ticks in one walk.
    assert NAV_FORWARD_MIN_MPS < NAV_FORWARD_RESUME_MPS <= FORWARD_CURVE[0][1]
    loop = ClosedLoop()
    hover = (NAV_FORWARD_MIN_MPS + NAV_FORWARD_RESUME_MPS) / 2
    assert loop.sticks(hover, 0.0, _measured(vx=0.0), DT)[0] == 0.0      # standing: not yet
    assert loop.sticks(NAV_FORWARD_RESUME_MPS, 0.0, _measured(vx=0.0), DT)[0] > 0
    assert loop.sticks(hover, 0.0, _measured(), DT)[0] > 0               # stepping: carries on
    assert loop.sticks(NAV_FORWARD_MIN_MPS - 0.001, 0.0, _measured(), DT)[0] == 0.0
    assert loop.sticks(hover, 0.0, _measured(vx=0.0), DT)[0] == 0.0      # stopped again


def test_a_stop_or_a_reset_means_the_next_start_needs_the_resume_speed():
    loop = ClosedLoop()
    hover = (NAV_FORWARD_MIN_MPS + NAV_FORWARD_RESUME_MPS) / 2
    assert loop.sticks(0.3, 0.0, _measured(), DT)[0] > 0
    loop.sticks(0.0, 0.0, _measured(vx=0.0), DT)
    assert loop.sticks(hover, 0.0, _measured(vx=0.0), DT)[0] == 0.0
    assert loop.sticks(0.3, 0.0, _measured(), DT)[0] > 0
    loop.reset()
    assert loop.sticks(hover, 0.0, _measured(vx=0.0), DT)[0] == 0.0
