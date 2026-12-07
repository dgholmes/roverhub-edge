"""The /joy stick mapping and the one frame builder.

A stray button or trigger on /joy can fire a remote-control combo on a real
robot, so these pin that nothing but axes 0, 1 and 3 ever moves.
"""
import pytest

from joy_mapping import (
    FORWARD_CURVE,
    REST_FRAME,
    STRAFE_CURVE,
    TURN_CURVE,
    WALK_TURN_CURVE,
    WALK_TURN_ONSET_STICK,
    is_safe_frame,
    joy_frame,
    stick_for,
)


def test_zero_speed_is_exactly_zero_stick():
    assert stick_for(0.0, FORWARD_CURVE) == 0.0


def test_a_tiny_request_jumps_the_dead_zone():
    assert stick_for(0.01, FORWARD_CURVE) == 0.3
    assert stick_for(-0.05, TURN_CURVE) == -0.3
    assert stick_for(0.02, STRAFE_CURVE) == 0.5   # floor 0.5 since 2026-11-24


def test_measured_points_map_back_to_their_stick():
    assert stick_for(0.38, FORWARD_CURVE) == pytest.approx(0.6)
    assert stick_for(0.63, TURN_CURVE) == pytest.approx(0.5)


def test_between_points_interpolates_and_is_monotonic():
    sticks = [stick_for(v / 100, FORWARD_CURVE) for v in range(1, 70)]
    assert sticks == sorted(sticks)


def test_every_curve_rises_in_both_stick_and_speed():
    for curve in (FORWARD_CURVE, TURN_CURVE, WALK_TURN_CURVE, STRAFE_CURVE):
        sticks = [s for s, _ in curve]
        speeds = [v for _, v in curve]
        assert sticks == sorted(set(sticks)) and speeds == sorted(set(speeds))


def test_the_walking_turn_curve_starts_at_its_measured_low_end_and_tops_out_with_the_turn_curve():
    # 2026-12-07: stick 0.2-0.3 (mean 0.24) turned the walking robot 0.16 rad/s,
    # 0.1-0.2 not at all; the 2026-11-24 rosbag's 0.30 -> 0.37 follows.
    assert WALK_TURN_CURVE[0] == (0.24, 0.16)
    assert WALK_TURN_CURVE[1] == (0.30, 0.37)
    assert WALK_TURN_CURVE[-1] == TURN_CURVE[-1]
    assert 0.0 < WALK_TURN_ONSET_STICK < WALK_TURN_CURVE[0][0]


def test_above_the_curve_saturates():
    assert stick_for(1.0, FORWARD_CURVE) == 1.0
    assert stick_for(2.0, TURN_CURVE) == 0.8


def test_negative_speed_mirrors_positive():
    assert stick_for(-0.38, FORWARD_CURVE) == pytest.approx(-0.6)
    assert stick_for(-2.0, TURN_CURVE) == -0.8


def test_frame_sets_only_axes_0_1_3_and_rests_the_triggers():
    axes, buttons = joy_frame(turn=0.5, forward=-0.4, strafe=0.7)
    assert axes == [0.5, -0.4, 1.0, 0.7, 0.0, 1.0, 0.0, 0.0]
    assert buttons == [0] * 11


def test_frame_clamps_out_of_range_input():
    axes, _ = joy_frame(turn=3.0, forward=-9.0, strafe=0.0)
    assert axes[0] == 1.0 and axes[1] == -1.0


def test_rest_frame_is_safe_and_centred():
    assert REST_FRAME == ([0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0], [0] * 11)
    assert is_safe_frame(*REST_FRAME)


def test_is_safe_frame_rejects_any_button_trigger_or_stray_axis():
    axes, buttons = joy_frame(0.2, 0.3, 0.0)
    assert is_safe_frame(axes, buttons)
    assert not is_safe_frame(axes, [1] + [0] * 10)
    assert not is_safe_frame([0.2, 0.3, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0], buttons)  # LT half-pressed
    assert not is_safe_frame([0.2, 0.3, 1.0, 0.0, 0.5, 1.0, 0.0, 0.0], buttons)  # axes[4]
    assert not is_safe_frame(axes[:7], buttons)


def test_the_slow_end_sweep_keys_reach_their_sticks_exactly():
    # The console's sideways sweep (strafeSweep.ts) sends these vy to measure
    # sticks 0.5-0.65; full stick (0.32) must still reach 1.0 for manual drive.
    for vy, stick in ((0.025, 0.5), (0.05, 0.55), (0.07, 0.6), (0.085, 0.65), (0.10, 0.7), (0.32, 1.0)):
        assert stick_for(vy, STRAFE_CURVE) == pytest.approx(stick)
        assert stick_for(-vy, STRAFE_CURVE) == pytest.approx(-stick)


# -- Nav2's sideways: the per-side curves measured 2026-11-24 at 80 % ----------

from joy_mapping import (  # noqa: E402
    NAV_STRAFE_MIN_MPS,
    STRAFE_LEFT_CURVE,
    STRAFE_RIGHT_CURVE,
    nav_strafe_stick,
    speed_on,
)

# docs/research-notes/_inbox/2026-11-24-sideways-curve-both-sides-80pct.log
MEASURED = (
    (0.50, 0.090, 0.087), (0.55, 0.187, 0.106), (0.60, 0.261, 0.155), (0.65, 0.278, 0.185),
    (0.70, 0.320, 0.245), (0.80, 0.372, 0.312), (0.90, 0.424, 0.383), (1.00, 0.480, 0.436),
)


def test_the_per_side_curves_are_the_measured_table():
    assert STRAFE_LEFT_CURVE == tuple((s, left) for s, left, _right in MEASURED)
    assert STRAFE_RIGHT_CURVE == tuple((s, right) for s, _left, right in MEASURED)


def test_the_per_side_curves_rise_in_both_stick_and_speed():
    for curve in (STRAFE_LEFT_CURVE, STRAFE_RIGHT_CURVE):
        sticks = [s for s, _ in curve]
        speeds = [v for _, v in curve]
        assert sticks == sorted(set(sticks)) and speeds == sorted(set(speeds))
    sticks = [nav_strafe_stick(v / 1000) for v in range(-600, 601)]
    assert sticks == sorted(sticks)


@pytest.mark.parametrize("stick, left, right", MEASURED)
def test_each_measured_point_maps_back_to_its_stick_on_its_own_side(stick, left, right):
    assert nav_strafe_stick(left) == pytest.approx(stick)
    assert nav_strafe_stick(-right) == pytest.approx(-stick)
    assert speed_on(stick, STRAFE_LEFT_CURVE) == pytest.approx(left)
    assert speed_on(stick, STRAFE_RIGHT_CURVE) == pytest.approx(right)


def test_the_same_speed_needs_more_stick_to_the_right():
    # 0.155 m/s is stick 0.6 to the right, ~0.53 to the left.
    assert nav_strafe_stick(-0.155) == pytest.approx(-0.6)
    assert nav_strafe_stick(0.155) == pytest.approx(0.55 - 0.05 * (0.187 - 0.155) / (0.187 - 0.090))
    assert nav_strafe_stick(0.26) == pytest.approx(0.6, abs=0.001)


def test_a_nav_vy_in_the_dead_band_is_no_sidestep():
    assert NAV_STRAFE_MIN_MPS == pytest.approx(0.06)    # the stop-short rule's minimum, 0.059
    for vy in (0.0, 0.03, -0.03, 0.045, -0.045, 0.0599, -0.0599):
        assert nav_strafe_stick(vy) == 0.0
    for vy in (float("nan"), float("inf"), float("-inf")):
        assert nav_strafe_stick(vy) == 0.0


def test_a_nav_vy_between_the_dead_band_and_the_floor_is_lifted_to_the_floor_stick():
    for vy in (NAV_STRAFE_MIN_MPS, 0.07, 0.087, 0.09):                   # left floor 0.090
        assert nav_strafe_stick(vy) == 0.5
    for vy in (NAV_STRAFE_MIN_MPS, 0.07, 0.087):                         # right floor 0.087
        assert nav_strafe_stick(-vy) == -0.5
    assert nav_strafe_stick(-0.09) < -0.5


def test_a_nav_vy_above_the_top_saturates_at_full_stick():
    for vy in (0.48, 0.6, 5.0):
        assert nav_strafe_stick(vy) == 1.0
    for vy in (0.436, 0.47, 5.0):
        assert nav_strafe_stick(-vy) == -1.0


def test_the_manual_strafe_curve_is_unchanged():
    # Manual DRIVE and the console keep STRAFE_CURVE: full stick at 0.32.
    assert STRAFE_CURVE == ((0.5, 0.025), (0.55, 0.05), (0.6, 0.07), (0.65, 0.085),
                            (0.7, 0.10), (0.9, 0.27), (1.0, 0.32))
