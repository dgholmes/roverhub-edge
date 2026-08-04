import pytest

from safety_manager import SafetyManager


def test_estop_command_is_always_approved(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("ESTOP", sdk_connected=False, battery_percent=0.0)
    assert result.approved is True


def test_estop_active_blocks_other_commands(make_config):
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    result = safety.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=True, battery_percent=80.0)
    assert result.approved is False
    assert result.rejection_code == "REJECTED_ESTOP"


def test_estop_active_still_allows_reset_estop(make_config):
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    result = safety.check("RESET_ESTOP", sdk_connected=True, battery_percent=80.0)
    assert result.approved is True


def test_clear_estop_unblocks_commands(make_config):
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    safety.clear_estop()
    result = safety.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=True, battery_percent=80.0)
    assert result.approved is True


def test_take_control_ignores_connection_state(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("TAKE_CONTROL", sdk_connected=False, battery_percent=0.0)
    assert result.approved is True


def test_no_connection_rejects_sdk_backed_command(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=False, battery_percent=80.0)
    assert result.approved is False
    assert result.rejection_code == "REJECTED_NO_CONNECTION"


def test_low_battery_rejects_sdk_backed_command(make_config):
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))
    result = safety.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=True, battery_percent=10.0)
    assert result.approved is False
    assert result.rejection_code == "REJECTED_LOW_BATTERY"


def test_balance_command_rejected_on_wheel_robot(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("BALANCE_AXIS", sdk_connected=True, battery_percent=80.0, robot_type="wheel")
    assert result.approved is False
    assert result.rejection_code == "REJECTED_UNSUPPORTED_ON_WHEEL"


def test_balance_command_approved_on_quad_robot(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("BALANCE_AXIS", sdk_connected=True, battery_percent=80.0, robot_type="quad")
    assert result.approved is True


def test_non_balance_command_ignores_robot_type(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0, robot_type="wheel")
    assert result.approved is True


def test_speed_ratio_clamped_to_config_max(make_config):
    safety = SafetyManager(make_config(safety_max_speed_ratio=80))
    result = safety.check("VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0, speed_ratio=95)
    assert result.approved is True
    assert result.clamped_speed_ratio == 80


def test_speed_ratio_under_max_is_unchanged(make_config):
    safety = SafetyManager(make_config(safety_max_speed_ratio=80))
    result = safety.check("VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0, speed_ratio=40)
    assert result.clamped_speed_ratio == 40


def test_no_speed_ratio_param_leaves_clamped_speed_ratio_none(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0)
    assert result.clamped_speed_ratio is None


# --- per-robot-type state and gait validation ---------------------------
#
# The edge is the sole safety authority (CLAUDE.md), so it must not relay a
# state or gait the connected hardware cannot perform just because the
# frontend asked for it. Validation lives here rather than in
# command_sender._execute so every approve/reject decision stays in one place.


def test_rejects_balance_stand_on_wheel(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "SET_STATE", sdk_connected=True, battery_percent=80.0,
        robot_type="wheel", state="balance_stand",
    )
    assert result.approved is False
    assert result.rejection_code == "REJECTED_STATE_UNSUPPORTED"


def test_allows_wheel_loco_on_wheel(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "SET_STATE", sdk_connected=True, battery_percent=80.0,
        robot_type="wheel", state="wheel_loco",
    )
    assert result.approved is True


def test_rejects_wheel_loco_on_quad(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "SET_STATE", sdk_connected=True, battery_percent=80.0,
        robot_type="quad", state="wheel_loco",
    )
    assert result.approved is False
    assert result.rejection_code == "REJECTED_STATE_UNSUPPORTED"


def test_rejects_walk_gait_on_wheel(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0,
        robot_type="wheel", gait="walk",
    )
    assert result.approved is False
    assert result.rejection_code == "REJECTED_GAIT_UNSUPPORTED"


def test_resolves_default_gait_when_client_sends_none(make_config):
    """A client that omits gait gets the type-correct default. This used to
    fall back to 'walk' in command_sender, which no wheel robot can perform."""
    safety = SafetyManager(make_config())
    result = safety.check(
        "VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0,
        robot_type="wheel", gait=None,
    )
    assert result.approved is True
    assert result.resolved_gait == "wheel_loco"


def test_resolves_default_gait_for_quad(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0,
        robot_type="quad", gait=None,
    )
    assert result.resolved_gait == "walk"


def test_set_gait_validated_the_same_way(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "SET_GAIT", sdk_connected=True, battery_percent=80.0,
        robot_type="wheel", gait="flying_trot",
    )
    assert result.rejection_code == "REJECTED_GAIT_UNSUPPORTED"


def test_unknown_robot_type_falls_back_to_quad_states(make_config):
    """robot_type is None when get_robot_config() failed. Degrade to quad
    (the historical default) rather than rejecting everything."""
    safety = SafetyManager(make_config())
    result = safety.check(
        "SET_STATE", sdk_connected=True, battery_percent=80.0,
        robot_type=None, state="balance_stand",
    )
    assert result.approved is True


def test_estop_bypasses_state_validation(make_config):
    """ESTOP short-circuits before any validation -- it must never be
    refusable, whatever params ride along."""
    safety = SafetyManager(make_config())
    result = safety.check(
        "ESTOP", sdk_connected=False, battery_percent=0.0,
        robot_type="wheel", state="nonsense",
    )
    assert result.approved is True


def test_non_velocity_command_has_no_resolved_gait(make_config):
    safety = SafetyManager(make_config())
    result = safety.check(
        "LINE_WALK", sdk_connected=True, battery_percent=80.0, robot_type="wheel",
    )
    assert result.approved is True
    assert result.resolved_gait is None
