import pytest

from fake_robot_client import FakeRobotClient


def test_defaults_to_quad_stand_down():
    client = FakeRobotClient()
    assert client.is_quad_wheel() is False
    assert client.get_current_state_name() == "stand_down"


def test_wheel_type_reports_is_quad_wheel():
    client = FakeRobotClient(robot_type="wheel")
    assert client.is_quad_wheel() is True


def test_set_target_state_updates_state():
    client = FakeRobotClient()
    result = client.set_target_state("balance_stand")
    assert result.success is True
    assert client.get_current_state_name() == "balance_stand"


def test_set_target_state_rejects_unknown_state():
    client = FakeRobotClient()
    with pytest.raises(ValueError):
        client.set_target_state("moonwalk")


def test_obstacle_avoidance_toggle_round_trips():
    client = FakeRobotClient()
    client.set_obstacle_avoidance(False)
    assert client.get_obstacle_avoidance() is False


def test_get_state_reports_battery_and_position():
    client = FakeRobotClient(battery_percent=42.0)
    state = client.get_state()
    assert state.robot_state.pos_body == (0.0, 0.0, 0.0)
    assert client.battery_percent == 42.0


# --- per-robot-type enforcement -----------------------------------------
#
# The fake used to accept any state from one flat set, so a test could send
# `balance_stand` to a wheel robot and pass. These make the fixture reject
# what the real robot rejects.


def test_wheel_client_rejects_balance_stand():
    client = FakeRobotClient(robot_type="wheel")
    with pytest.raises(ValueError, match="not valid for wheel"):
        client.set_target_state("balance_stand")


def test_wheel_client_rejects_walk():
    client = FakeRobotClient(robot_type="wheel")
    with pytest.raises(ValueError, match="not valid for wheel"):
        client.set_target_state("walk")


def test_quad_client_rejects_wheel_loco():
    client = FakeRobotClient(robot_type="quad")
    with pytest.raises(ValueError, match="not valid for quad"):
        client.set_target_state("wheel_loco")


def test_wheel_client_accepts_ready_and_wheel_loco():
    client = FakeRobotClient(robot_type="wheel")
    client.set_target_state("ready")
    client.set_target_state("wheel_loco")
    assert client.get_current_state_name() == "wheel_loco"


def test_emergency_aliases_to_passive_on_both_types():
    """Matches the SDK's STATE_ALIASES = {"emergency": "passive"}."""
    for robot_type in ("quad", "wheel"):
        client = FakeRobotClient(robot_type=robot_type)
        client.set_target_state("emergency")
        assert client.get_current_state_name() == "passive"


def test_wheel_motions_match_real_hardware():
    """The exact 12 motions the real miniQuadW reported on 2026-08-04."""
    client = FakeRobotClient(robot_type="wheel")
    assert sorted(client.get_motions().motion_ids) == [
        "change_mode", "climb", "drift", "handstand", "kill_robot",
        "line_walk", "passive", "ready", "rotation", "stand_down",
        "wheel_loco", "wheel_loco_velocity_seq",
    ]


def test_wheel_client_rejects_walk_gait_on_velocity_sequence():
    client = FakeRobotClient(robot_type="wheel")
    with pytest.raises(ValueError, match="not valid for wheel"):
        client.velocity_sequence([(0.5, 0.0, 0.0, 0.25)], gait="walk")


def test_wheel_client_accepts_wheel_loco_gait():
    client = FakeRobotClient(robot_type="wheel")
    client.velocity_sequence([(0.5, 0.0, 0.0, 0.25)], gait="wheel_loco")
    assert client.last_velocity_sequence["gait"] == "wheel_loco"


def test_change_mode_does_not_flip_robot_type():
    client = FakeRobotClient(robot_type="wheel")
    client.change_mode()
    assert client.robot_type == "wheel"
    assert client.is_quad_wheel() is True
