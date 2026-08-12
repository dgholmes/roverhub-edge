"""Unit tests for the velocity-continuity harness's measurement logic.

The simulator returns from velocity_sequence() instantly and reports zero body
velocity, so it cannot exercise analyse() at all. These drive it with synthetic
traces instead — which is what actually matters, because a bug here silently
produces confident wrong conclusions about the robot.

The 2026-08-05 first hardware run is the motivating case: robot_bridge was live
alongside the experiment and took the robot to PASSIVE mid-run, while the
reference row spent its whole window standing up. Both were reported as ordinary
data. test_leaving_locomotion_state_invalidates_run and
test_bring_up_samples_are_excluded pin the fixes.
"""
import pytest

from velocity_continuity_experiment import (
    AXES,
    TEST_VYAW,
    _hex_peer,
    analyse,
    locomotion_states,
)

LOCO = {"wheel_loco", "wheel_loco_velocity_seq"}


def _trace(values, state="WHEEL_LOCO", hz=20.0):
    """Build a sample trace: [(t, vx, state), ...]"""
    return [(i / hz, v, state) for i, v in enumerate(values)]


def test_locomotion_states_includes_gait_and_motion_id():
    assert locomotion_states("wheel_loco") == LOCO
    assert locomotion_states("walk") == {"walk", "walk_velocity_seq"}


def test_steady_velocity_has_no_stalls():
    m = analyse(_trace([0.4] * 60), 0.4, LOCO)
    assert m["valid"]
    assert m["dropout_pct"] == 0.0
    assert m["dropout_episodes"] == 0
    assert m["mean"] == pytest.approx(0.4)


def test_sawtooth_counts_one_episode_per_dip():
    # Three dips to zero: the signature of settling at every segment boundary.
    values = ([0.4] * 10 + [0.0] * 5) * 3
    m = analyse(_trace(values), 0.4, LOCO)
    assert m["valid"]
    assert m["dropout_episodes"] == 3


def test_leading_stall_is_not_counted_as_an_episode():
    # Every run starts from rest; that initial ramp must not inflate the count.
    m = analyse(_trace([0.0] * 5 + [0.4] * 40), 0.4, LOCO)
    assert m["dropout_episodes"] == 0


def test_case_is_normalised_between_hardware_and_simulator():
    # Hardware reports "WHEEL_LOCO", the simulator "wheel_loco".
    upper = analyse(_trace([0.4] * 40, state="WHEEL_LOCO"), 0.4, LOCO)
    lower = analyse(_trace([0.4] * 40, state="wheel_loco"), 0.4, LOCO)
    assert upper["valid"] and lower["valid"]
    assert upper["driving_samples"] == lower["driving_samples"] == 40


def test_leaving_locomotion_state_invalidates_run():
    """A drop to PASSIVE means another actor took the robot — not a data point."""
    samples = _trace([0.4] * 30) + [(1.5 + i / 20.0, 0.0, "PASSIVE") for i in range(10)]
    m = analyse(samples, 0.4, LOCO)
    assert not m["valid"]
    assert "PASSIVE" in m["invalid_reason"]


def test_bring_up_samples_are_excluded_from_metrics():
    """Stand-up produces large spurious velocities; they must not reach the stats.

    This is the exact failure that made the first run's reference row read
    mean=+0.007 min=-0.836 while the robot never actually drove.
    """
    bring_up = [(i / 20.0, -0.8, "STAND_UP") for i in range(20)]
    driving = [(1.0 + i / 20.0, 0.4, "WHEEL_LOCO") for i in range(40)]
    m = analyse(bring_up + driving, 0.4, LOCO)
    assert not m["valid"]  # it left the locomotion state, so still flagged
    assert m["driving_samples"] == 40
    assert m["mean"] == pytest.approx(0.4)  # stand-up velocities excluded
    assert m["min"] == pytest.approx(0.4)


def test_too_few_driving_samples_reports_truncation_not_a_takeover():
    m = analyse(_trace([0.4] * 3), 0.4, LOCO)
    assert not m["valid"]
    assert "too few samples" in m["invalid_reason"]
    assert "PASSIVE" not in m["invalid_reason"]


def test_empty_trace_is_invalid():
    m = analyse([], 0.4, LOCO)
    assert not m["valid"]
    assert m["samples"] == 0


def test_wall_clock_and_rate_are_measured_not_inferred_from_count():
    # Sample count is not a clock: 40 samples at 10 Hz is 3.9s, not 2s.
    m = analyse(_trace([0.4] * 40, hz=10.0), 0.4, LOCO)
    assert m["wall_s"] == pytest.approx(3.9)
    assert m["rate_hz"] == pytest.approx(10.0)


def test_default_axis_is_forward_driving():
    """Forward is the default by explicit choice: it is what MANUAL teleop
    actually feels like, so it is what the harness should measure by default.
    `yaw` stays available via --axis for confined or tethered spaces.
    """
    import inspect

    from velocity_continuity_experiment import main, run

    assert inspect.signature(run).parameters["axis"].default is None
    src = inspect.getsource(run)
    assert 'axis = axis or AXES["x"]' in src
    assert 'default="x"' in inspect.getsource(main)


def test_forward_burst_distance_is_stated_accurately():
    """The pre-run warning quotes a travel distance; keep it honest."""
    from velocity_continuity_experiment import BURST_SECONDS, TEST_VX

    assert TEST_VX * BURST_SECONDS == pytest.approx(2.4)


def test_yaw_axis_commands_no_translation():
    """The whole point of the yaw axis is zero net travel — the robot under test
    is tethered by its Ethernet cable in a confined space. Any vx/vy here would
    make it drive, which is exactly what this axis exists to avoid.
    """
    vx, vy, vyaw, dur = AXES["yaw"].steps(0.25)
    assert vx == 0.0
    assert vy == 0.0
    assert vyaw == pytest.approx(TEST_VYAW)
    assert dur == 0.25


def test_yaw_axis_reversal_stays_translation_free():
    # exp_f preempts by reversing the axis; that must not introduce translation.
    vx, vy, vyaw, _ = AXES["yaw"].steps(3.0, scale=-1.0)
    assert (vx, vy) == (0.0, 0.0)
    assert vyaw == pytest.approx(-TEST_VYAW)


def test_yaw_burst_stays_under_one_revolution():
    """6 s at the wheel yaw limit must not wind the tether past a full turn."""
    from velocity_continuity_experiment import BURST_SECONDS

    assert abs(TEST_VYAW * BURST_SECONDS) < 2 * 3.14159


def test_yaw_axis_reads_omega_not_linear_velocity():
    assert AXES["yaw"].field == "omega_body"
    assert AXES["yaw"].index == 2
    assert AXES["x"].field == "vel_body"
    assert AXES["x"].index == 0


def test_hex_peer_matches_proc_net_tcp_encoding():
    # 192.168.5.2:50051 -> little-endian octets, big-endian port (50051 == 0xC383).
    assert _hex_peer("192.168.5.2", 50051) == "0205A8C0:C383"
    assert _hex_peer("10.0.12.116", 1883) == "740C000A:075B"
