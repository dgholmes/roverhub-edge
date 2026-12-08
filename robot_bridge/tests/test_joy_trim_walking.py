"""joy_trim while Nav2 walks the robot forward: a proportional, open-loop turn.

On 2026-11-23 the Pictlab route walked straight lines as a left-right zigzag:
every small heading correction was lifted to the in-place floor (stick 0.3)
and trimmed against the gait's own sway. The trim went and a hysteresis came
in, but the turns it let through were still lifted to stick 0.3 -- and a
rosbag of the 2026-11-24 mission showed stick 0.3 turns the robot 0.37 rad/s
while walking, not the 0.18 it does in place: Nav2's 0.14 became 0.36-0.41,
~2.5x the ask, and MPPI corrected back and forth at 0.28 Hz.

So while walking (a forward target) a turn under WALK_TURN_DEADBAND_RADPS is
no turn, one under WALK_TURN_CURVE's first speed scales linearly from the
stick where the robot starts to turn (WALK_TURN_ONSET_STICK, measured
2026-12-07; no lift to a floor), and above it the curve; open loop, no trim. A turn in place (no
forward target) keeps TURN_CURVE's floor and the trim. Each goal's summary
reports the walking turn response by stick band, measured WALK_TURN_LAG_S
after the stick, to calibrate the unmeasured low end.
"""
import math

import pytest

from joy_mapping import JOY_HZ, TURN_CURVE, WALK_TURN_CURVE, WALK_TURN_ONSET_STICK, stick_for
from joy_trim import (
    WALK_TURN_BANDS,
    WALK_TURN_DEADBAND_RADPS,
    WALK_TURN_LAG_S,
    ClosedLoop,
    Measured,
    walk_turn_stick,
)

DT = 1.0 / JOY_HZ


def _measured(vx=0.3, wz=0.0, age_s=0.05):
    return Measured(vx=vx, wz=wz, age_s=age_s)


def test_a_turn_in_the_deadband_while_walking_is_no_turn_and_is_counted():
    loop = ClosedLoop()
    for i in range(200):
        wz = 0.02 if i % 3 else -0.025
        _, turn = loop.sticks(0.3, wz, _measured(wz=0.4 if i % 2 else -0.4), DT)
        assert turn == 0.0
    assert loop.turn.trim == 0.0
    assert "turn held at 0 while walking on 200 ticks" in loop.summary()


def test_the_deadband_edge():
    assert walk_turn_stick(0.0) == 0.0
    assert walk_turn_stick(WALK_TURN_DEADBAND_RADPS - 1e-6) == 0.0
    assert walk_turn_stick(WALK_TURN_DEADBAND_RADPS) > 0.0


def test_under_the_curve_the_stick_starts_where_the_robot_starts_to_turn():
    """2026-12-07: walking, sticks under ~0.15 turned the robot not at all, so
    scaling from stick 0 lost every correction under ~0.2 rad/s and the robot
    drifted up to 0.5 m off its plan."""
    floor_stick, floor_speed = WALK_TURN_CURVE[0]
    onset = WALK_TURN_ONSET_STICK
    assert walk_turn_stick(0.08) == pytest.approx(onset + (floor_stick - onset) * 0.08 / floor_speed)
    for wz in (0.03, 0.05, 0.1, 0.14, 0.15):
        stick = walk_turn_stick(wz)
        assert onset < stick < floor_stick
        assert stick == pytest.approx(onset + (floor_stick - onset) * wz / floor_speed)
    loop = ClosedLoop()
    for _ in range(50):
        _, turn = loop.sticks(0.3, 0.08, _measured(wz=0.0), DT)
        assert turn == pytest.approx(walk_turn_stick(0.08))               # never trimmed
    assert loop.turn.trim == 0.0


def test_a_turn_is_never_lifted_past_what_it_asked():
    # The 2026-11-23 zigzag: every small turn lifted to stick 0.3 (0.37 rad/s
    # walking). On the measured response, the stick for an ask never produces
    # more than the ask: under the first point the response from the onset
    # is linear up to it.
    floor_stick, floor_speed = WALK_TURN_CURVE[0]
    for wz in (0.03, 0.08, 0.12, 0.159):
        stick = walk_turn_stick(wz)
        expected = floor_speed * (stick - WALK_TURN_ONSET_STICK) / (floor_stick - WALK_TURN_ONSET_STICK)
        assert expected == pytest.approx(wz)
        assert stick < WALK_TURN_CURVE[1][0]


def test_on_the_curve_the_walking_curve_gives_the_stick():
    assert walk_turn_stick(0.16) == pytest.approx(0.24)                   # continuous at the joint
    assert walk_turn_stick(0.37) == pytest.approx(0.30)
    assert walk_turn_stick(0.46) == pytest.approx(0.35)
    assert walk_turn_stick(0.63) == pytest.approx(0.45)
    assert walk_turn_stick(5.0) == pytest.approx(WALK_TURN_CURVE[-1][0])  # saturates
    loop = ClosedLoop()
    for _ in range(20):
        _, turn = loop.sticks(0.3, 0.46, _measured(wz=0.0), DT)
        assert turn == pytest.approx(0.35)


def test_the_walking_stick_rises_with_the_asked_rate():
    sticks = [walk_turn_stick(v / 100) for v in range(0, 120)]
    assert sticks == sorted(sticks)


def test_left_and_right_are_mirror_images():
    for wz in (0.02, 0.03, 0.1, 0.14, 0.37, 0.46, 0.7, 2.0):
        assert walk_turn_stick(-wz) == -walk_turn_stick(wz)
        left, right = ClosedLoop(), ClosedLoop()
        assert left.sticks(0.3, wz, _measured(), DT)[1] == -right.sticks(0.3, -wz, _measured(), DT)[1]


def test_a_turn_in_place_is_unchanged_the_turn_curve_with_its_floor_and_trim():
    loop = ClosedLoop()
    _, turn = loop.sticks(0.0, 0.1, None, DT)
    assert turn == TURN_CURVE[0][0]                                       # lifted to the floor
    _, turn = loop.sticks(0.0, -0.5, None, DT)
    assert turn == pytest.approx(stick_for(-0.5, TURN_CURVE))
    for _ in range(40):
        loop.sticks(0.0, 0.3, _measured(vx=0.0, wz=0.05), DT)
    assert loop.turn.trim > 0                                             # trimmed up


def test_walking_drops_an_in_place_trim():
    loop = ClosedLoop()
    for _ in range(40):
        loop.sticks(0.0, 0.3, _measured(vx=0.0, wz=0.05), DT)
    assert loop.turn.trim > 0
    _, turn = loop.sticks(0.3, 0.3, _measured(wz=0.05), DT)
    assert loop.turn.trim == 0.0 and turn == pytest.approx(walk_turn_stick(0.3))


# -- the walking turn response, by stick band ----------------------------------


def _walk(loop, wz_ask, wz_measured, ticks, age_s=0.0):
    for _ in range(ticks):
        loop.sticks(0.3, wz_ask, _measured(wz=wz_measured, age_s=age_s), DT)


def _counts(loop):
    return [n for _stick_sum, _wz_sum, n in loop._walk_response]


def test_the_response_pairs_a_measurement_with_the_stick_sent_the_lag_before():
    # 30 ticks asking 0.03 (stick ~0.167, band 0.1-0.2), then 20 asking 0.46
    # (stick 0.35, band 0.3-0.4), the robot measured turning 0.12 then 0.50.
    loop = ClosedLoop()
    _walk(loop, 0.03, 0.12, 30)
    _walk(loop, 0.46, 0.50, 20)
    # Tick k (from 1) is at time (k-1)*DT; a fresh measurement pairs with the
    # stick in force WALK_TURN_LAG_S earlier, so the first ticks -- no history
    # that far back -- count nowhere, and the first ticks after the switch
    # still count for the old stick.
    lag_ticks = math.ceil(WALK_TURN_LAG_S / DT)                           # 4 at 22 Hz
    counts = _counts(loop)
    assert counts[1] == 30                                                # 30 - lag_ticks + lag_ticks
    assert counts[3] == 20 - lag_ticks
    assert sum(counts) == 50 - lag_ticks
    response = loop.walk_response()
    # The 0.1-0.2 band saw 26 x 0.12 and 4 x 0.50 (the old stick, measured after the switch).
    old = (26 * 0.12 + 4 * 0.50) / 30
    assert f"stick 0.1-0.2 (mean 0.17) -> {old:.2f} rad/s (n 30)" in response
    assert f"stick 0.3-0.4 (mean 0.35) -> 0.50 rad/s (n {20 - lag_ticks})" in response
    for omitted in ("0.02-0.1", "0.2-0.3", "0.4+"):
        assert omitted not in response
    assert response in loop.summary()


def test_the_pairing_also_allows_for_the_measurement_age():
    # A measurement 0.3 s old shows the robot as it was 0.3 s ago, turning
    # under the stick sent 0.45 s ago.
    loop = ClosedLoop()
    _walk(loop, 0.03, 0.12, 30)
    before = _counts(loop)
    _walk(loop, 0.46, 0.50, 6, age_s=0.3)                                 # 6 ticks = 0.27 s
    after = _counts(loop)
    assert after[3] == before[3] == 0
    assert after[1] == before[1] + 6


def test_the_response_is_signed_so_turning_as_asked_is_positive():
    loop = ClosedLoop()
    _walk(loop, -0.03, -0.10, 30)
    assert "stick 0.1-0.2 (mean 0.17) -> 0.10 rad/s" in loop.walk_response()
    loop = ClosedLoop()
    _walk(loop, -0.03, 0.05, 30)                                          # turned the wrong way
    assert "stick 0.1-0.2 (mean 0.17) -> -0.05 rad/s" in loop.walk_response()


def test_only_walking_ticks_with_a_fresh_measurement_and_a_turn_count():
    loop = ClosedLoop()
    for _ in range(30):
        loop.sticks(0.3, 0.14, None, DT)                                  # no measurement
    for _ in range(30):
        loop.sticks(0.0, 0.3, _measured(vx=0.0, wz=0.3), DT)              # turning in place
    for _ in range(30):
        loop.sticks(0.3, 0.0, _measured(wz=0.02), DT)                     # walking, no turn
    assert loop.walk_response() == "walking turn response: none measured"
    assert "walking turn response: none measured" in loop.summary()


@pytest.mark.parametrize("ask, band", [
    (0.03, "0.1-0.2"), (0.1, "0.2-0.3"), (0.14, "0.2-0.3"), (0.3, "0.2-0.3"),
    (0.46, "0.3-0.4"), (0.48, "0.3-0.4"), (0.63, "0.4+"), (2.0, "0.4+"),
])
def test_each_ask_lands_in_its_stick_band(ask, band):
    loop = ClosedLoop()
    _walk(loop, ask, 0.1, 20)
    labels = [f"{lo:g}+" if hi is None else f"{lo:g}-{hi:g}" for lo, hi in WALK_TURN_BANDS]
    counts = dict(zip(labels, _counts(loop), strict=True))
    assert counts[band] > 0 and sum(counts.values()) == counts[band], counts


def test_a_reset_clears_the_history_and_a_goal_end_the_response():
    loop = ClosedLoop()
    _walk(loop, 0.03, 0.12, 30)
    counted = sum(_counts(loop))
    loop.reset()                                                          # JoyDriver's next dt is 0
    loop.sticks(0.3, 0.03, _measured(wz=0.12), 0.0)
    assert sum(_counts(loop)) == counted                                  # nothing that far back yet
    summary = loop.end_goal()
    assert "walking turn response: stick 0.1-0.2" in summary
    assert loop.walk_response() == "walking turn response: none measured"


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
    # left of the turn is turned in place, with the floor and the trim --
    # when it is a turn: a leftover under half the floor's speed is held at 0
    # (test_joy_trim_small_turns.py, 2026-12-04).
    loop = ClosedLoop()
    _, turn = loop.sticks(0.02, 0.1, _measured(vx=0.0), DT)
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



# -- sideways: Nav2's vy through the per-side curves (2026-11-24) --------------

from joy_trim import SIDEWAYS_BANDS, SIDEWAYS_LAG_S, fresh  # noqa: E402


def _side(loop, vy_ask, vy_measured, ticks, vx=0.0, wz=0.0, age_s=0.0):
    for _ in range(ticks):
        loop.sticks(vx, wz, Measured(vx=0.0, wz=0.0, age_s=age_s, vy=vy_measured), DT, vy=vy_ask)


def test_no_strafe_sent_is_none_measured():
    loop = ClosedLoop()
    _walk(loop, 0.14, 0.12, 30)
    assert loop.sideways_response() == "sideways response: none measured"
    assert "sideways response: none measured" in loop.summary()


def test_the_sideways_response_by_side_and_band_after_the_lag():
    loop = ClosedLoop()
    _side(loop, 0.26, 0.24, 30)                                           # left, stick ~0.6
    _side(loop, -0.18, -0.16, 30)                                         # right, stick ~0.64
    lag_ticks = math.ceil(SIDEWAYS_LAG_S / DT)
    response = loop.sideways_response()
    # The first lag_ticks of the goal pair with nothing; the first lag_ticks
    # after the switch still pair with the left stick (and measure -0.16 m/s
    # left, i.e. moving the other way).
    n_left = 30
    left_mean = ((30 - lag_ticks) * 0.24 + lag_ticks * -0.16) / n_left
    assert f"left stick 0.5-0.6 (mean 0.60, curve 0.26) -> {left_mean:.2f} m/s (n {n_left})" in response
    assert f"right stick 0.6-0.7 (mean 0.64, curve 0.18) -> 0.16 m/s (n {30 - lag_ticks})" in response
    assert response in loop.summary()


def test_a_strafe_in_the_dead_band_is_not_counted_and_a_lifted_one_is():
    loop = ClosedLoop()
    _side(loop, 0.03, 0.0, 20)
    assert loop.sideways_response() == "sideways response: none measured"
    _side(loop, -0.06, -0.05, 20)
    assert "right stick 0.5-0.6 (mean 0.50, curve 0.09) -> 0.05 m/s" in loop.sideways_response()


def test_a_measurement_without_vy_counts_nowhere():
    loop = ClosedLoop()
    for _ in range(20):
        loop.sticks(0.0, 0.0, Measured(vx=0.0, wz=0.0, age_s=0.0), DT, vy=0.3)
    assert loop.sideways_response() == "sideways response: none measured"
    assert fresh(Measured(vx=0.1, wz=0.0, age_s=0.0, vy=float("nan"))) == Measured(0.1, 0.0, 0.0)
    assert fresh(Measured(vx=0.1, wz=0.0, age_s=0.0, vy=0.2)).vy == 0.2


@pytest.mark.parametrize("vy, label", [
    (0.06, "left stick 0.5-0.6"), (0.27, "left stick 0.6-0.7"), (0.35, "left stick 0.7-0.8"),
    (0.40, "left stick 0.8-0.9"), (0.48, "left stick 0.9+"), (-0.2, "right stick 0.6-0.7"),
    (-0.436, "right stick 0.9+"),
])
def test_each_strafe_lands_in_its_side_and_band(vy, label):
    loop = ClosedLoop()
    _side(loop, vy, vy, 20)
    response = loop.sideways_response()
    assert label in response and response.count(" stick ") == 1, response
    assert len(SIDEWAYS_BANDS) == 5


def test_a_sidestep_turns_like_a_walk_never_lifted_to_the_in_place_floor():
    # MPPI's Omni mode corrects heading while stepping sideways: lifting its
    # 0.02-0.14 rad/s to stick 0.3 and trimming on gait sway is the 2026-11-23
    # zigzag.
    loop = ClosedLoop()
    _, turn = loop.sticks(0.0, 0.02, _measured(vx=0.0, wz=0.3), DT, vy=0.2)
    assert turn == 0.0                                                    # the walking deadband
    for _ in range(40):
        _, turn = loop.sticks(0.0, 0.14, _measured(vx=0.0, wz=0.0), DT, vy=0.2)
        assert turn == pytest.approx(walk_turn_stick(0.14))               # never 0.3, never trimmed
    assert loop.turn.trim == 0.0
    # ...but a vy in the strafe dead band is no sidestep: an in-place turn.
    _, turn = loop.sticks(0.0, 0.1, None, DT, vy=0.03)
    assert turn == TURN_CURVE[0][0]


def test_a_sidestep_does_not_feed_the_walking_turn_response():
    loop = ClosedLoop()
    for _ in range(30):
        loop.sticks(0.0, 0.14, Measured(vx=0.0, wz=0.12, age_s=0.0, vy=0.2), DT, vy=0.2)
    assert loop.walk_response() == "walking turn response: none measured"
    assert "left stick" in loop.sideways_response()


def test_a_goal_end_clears_the_sideways_response():
    loop = ClosedLoop()
    _side(loop, 0.26, 0.24, 20)
    summary = loop.end_goal()
    assert "sideways response: left stick 0.5-0.6" in summary
    assert loop.sideways_response() == "sideways response: none measured"
