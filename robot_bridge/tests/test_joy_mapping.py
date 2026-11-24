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


def test_the_walking_turn_curve_starts_at_the_turn_floor_stick_and_tops_out_with_it():
    assert WALK_TURN_CURVE[0] == (0.30, 0.37)
    assert WALK_TURN_CURVE[-1] == TURN_CURVE[-1]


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
