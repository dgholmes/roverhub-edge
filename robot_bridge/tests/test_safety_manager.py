import pytest

from safety_manager import MISSION_FORBIDDEN_STEP_TYPES, SafetyManager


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


@pytest.mark.parametrize("robot_type,approved", [("quad", True), ("wheel", False)])
def test_atomic_actions_are_quad_set_state_targets(make_config, robot_type, approved):
    """The gesture menu sends groove & co. as SET_STATE. Refusing them because
    they are not FSM states made all eight menu entries fail (2026-10-29)."""
    result = SafetyManager(make_config()).check(
        "SET_STATE", sdk_connected=True, battery_percent=80.0,
        robot_type=robot_type, state="groove",
    )
    assert result.approved is approved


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


# --- unknown battery (2026-08-12 audit F1) ------------------------------------


def test_unknown_battery_is_rejected_distinctly_from_a_flat_one(make_config):
    """A gRPC-only host cannot read battery at all. That must not be reported as
    REJECTED_LOW_BATTERY -- an operator who sees "low battery" on a fully
    charged robot learns to distrust the interlock, whereas "battery unknown"
    tells them what to actually go and fix."""
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=None)

    assert result.approved is False
    assert result.rejection_code == "REJECTED_BATTERY_UNKNOWN"


def test_a_zero_threshold_opts_out_of_battery_gating_entirely(make_config):
    """Setting the threshold to 0 is the explicit way to run without a battery
    gate (what a gRPC-only deployment must do). It must then accept an unknown
    reading rather than blocking every command."""
    safety = SafetyManager(make_config(safety_min_battery_pct=0.0))

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=None)

    assert result.approved is True


def test_a_real_reading_below_the_threshold_still_rejects(make_config):
    """The regression that matters: the deployed Jetson zeroed the threshold to
    work around unknown battery, which also defeated the gate for REAL readings.
    The test robot measured 13% -- that must be rejected at a 15% threshold."""
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=13.0)

    assert result.approved is False
    assert result.rejection_code == "REJECTED_LOW_BATTERY"


def test_unknown_battery_never_blocks_releasing_the_estop(make_config):
    """Measured on the Pi 2026-10-16: E-Stop was accepted (it is exempt at the
    top of check) and RESET_ESTOP was then rejected REJECTED_BATTERY_UNKNOWN,
    because the release fell through to the battery gate. That makes E_STOP a
    one-way trip on any host whose battery reading is absent -- the exact hosts
    the F1 split was written to support. Releasing the latch commands
    `passive`; it expends no energy worth gating."""
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))
    safety.trigger_estop()

    result = safety.check("RESET_ESTOP", sdk_connected=True, battery_percent=None)

    assert result.approved is True


def test_a_real_low_reading_also_never_blocks_releasing_the_estop(make_config):
    """Same reasoning for a genuinely flat battery: a robot that is both
    E-Stopped and low is precisely the one an operator must be able to stand
    down and recover."""
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))
    safety.trigger_estop()

    result = safety.check("RESET_ESTOP", sdk_connected=True, battery_percent=3.0)

    assert result.approved is True


# --- control ownership (2026-08-12 audit F5) ----------------------------------


def test_commands_are_unrestricted_until_someone_takes_control(make_config):
    """Ownership is only enforced once claimed. A bridge nobody has taken
    control of stays commandable, which is how every non-teleop path (idle
    power-down, a lone operator issuing a posture command) keeps working."""
    safety = SafetyManager(make_config())

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0, initiated_by="operator-a")

    assert result.approved is True


def test_a_non_owner_cannot_command_the_robot(make_config):
    """The interlock the browser cannot provide: control ownership was enforced
    only in the UI, so a second tab -- or any MQTT publisher on the broker --
    could drive a robot another operator was holding."""
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0, initiated_by="operator-b")

    assert result.approved is False
    assert result.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_the_owner_can_command_the_robot(make_config):
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0, initiated_by="operator-a")

    assert result.approved is True


def test_control_cannot_be_stolen_while_another_operator_holds_it(make_config):
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")

    result = safety.check("TAKE_CONTROL", sdk_connected=True, battery_percent=80.0, initiated_by="operator-b")

    assert result.approved is False
    assert result.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_estop_is_never_blocked_by_ownership(make_config):
    """Anyone must be able to stop the robot, owner or not -- an E-Stop that
    only its owner may press is not a safety control."""
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")

    result = safety.check("ESTOP", sdk_connected=True, battery_percent=80.0, initiated_by="operator-b")

    assert result.approved is True


def test_releasing_control_reopens_the_robot_to_others(make_config):
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")
    safety.release_control()

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0, initiated_by="operator-b")

    assert result.approved is True


def test_an_unattributed_command_is_refused_while_control_is_held(make_config):
    """`initiated_by` is required to prove ownership. A command arriving without
    one cannot be the owner's, so it must not inherit the owner's authority."""
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")

    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=80.0, initiated_by=None)

    assert result.approved is False
    assert result.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


# --- `passive` is the robot's E-Stop state (2026-10-26) -----------------------


def test_nothing_but_estop_may_send_the_robot_to_passive(make_config):
    """A SET_STATE to `passive` strands the robot: the SDK cannot leave it."""
    safety = SafetyManager(make_config())
    result = safety.check("SET_STATE", sdk_connected=True, battery_percent=80.0, state="passive")
    assert result.approved is False
    assert result.rejection_code == "REJECTED_PASSIVE_IS_ESTOP"


def test_transitions_are_refused_while_the_robot_is_in_passive(make_config):
    safety = SafetyManager(make_config())
    for command_type, extra in (
        ("SET_STATE", {"state": "stand_down"}), ("TAKE_CONTROL", {}), ("LINE_WALK", {}), ("DRIVE", {}),
    ):
        result = safety.check(command_type, sdk_connected=True, battery_percent=80.0, sdk_state="passive", **extra)
        assert result.approved is False, command_type
        assert result.rejection_code == "REJECTED_ROBOT_IN_PASSIVE", command_type


def test_commands_that_move_nothing_still_work_in_passive(make_config):
    safety = SafetyManager(make_config())
    for command_type in ("LED_SIGNAL", "SPEAK", "SNAPSHOT", "SET_OBSTACLE_AVOIDANCE", "RELEASE_CONTROL", "RESET_ESTOP"):
        result = safety.check(command_type, sdk_connected=True, battery_percent=80.0, sdk_state="passive")
        assert result.approved is True, command_type


def test_the_same_transitions_are_allowed_from_any_other_down_state(make_config):
    safety = SafetyManager(make_config())
    for sdk_state in ("ready", "stand_down"):
        result = safety.check("SET_STATE", sdk_connected=True, battery_percent=80.0, state="balance_stand", sdk_state=sdk_state)
        assert result.approved is True, sdk_state


# --- Mission ownership (spec 2026-10-29 section 6.3) ---------------------------


def _mission_safety(make_config, owner):
    safety = SafetyManager(make_config(safety_min_battery_pct=0))
    safety.acquire_control(owner)
    return safety


def test_operator_can_take_control_from_a_mission(make_config):
    s = _mission_safety(make_config, "mission:r1")
    assert s.mission_holds_control is True
    r = s.check("TAKE_CONTROL", True, None, "quad", initiated_by="operator-dev", sdk_state="walk")
    assert r.approved


def test_mission_cannot_take_control_from_an_operator(make_config):
    s = _mission_safety(make_config, "operator-dev")
    assert s.mission_holds_control is False
    r = s.check("TAKE_CONTROL", True, None, "quad", initiated_by="mission:r1", sdk_state="walk")
    # Refused before the owner check: no mission may send TAKE_CONTROL at all.
    assert r.rejection_code == "REJECTED_NOT_ALLOWED_IN_MISSION"


def test_release_control_refused_while_mission_holds_control(make_config):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check("RELEASE_CONTROL", True, None, "quad", initiated_by="operator-dev")
    assert r.rejection_code == "REJECTED_MISSION_HOLDS_CONTROL"


def test_release_control_still_allowed_for_an_operator_owner(make_config):
    s = _mission_safety(make_config, "operator-dev")
    assert s.check("RELEASE_CONTROL", True, None, "quad", initiated_by="someone-else").approved


@pytest.mark.parametrize("t", ["LED_SIGNAL", "SPEAK", "STOP_SPEAK", "SET_OBSTACLE_AVOIDANCE", "SNAPSHOT"])
def test_shared_commands_pass_while_mission_holds_control(make_config, t):
    s = _mission_safety(make_config, "mission:r1")
    assert s.check(t, True, None, "quad", initiated_by="operator-dev", sdk_state="walk").approved


@pytest.mark.parametrize("t", ["SET_STATE", "LINE_WALK", "DRIVE", "CHANGE_MODE"])
def test_motion_commands_from_operator_rejected_while_mission_holds_control(make_config, t):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check(t, True, None, "quad", initiated_by="operator-dev", sdk_state="walk")
    assert r.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_stop_mission_always_approved_even_under_estop_and_any_owner(make_config):
    s = _mission_safety(make_config, "operator-dev")
    s.trigger_estop()
    assert s.check("STOP_MISSION", False, None, "quad", initiated_by="anyone").approved


def test_start_mission_refused_in_passive(make_config):
    s = SafetyManager(make_config(safety_min_battery_pct=0))
    r = s.check("START_MISSION", True, None, "quad", initiated_by="x", sdk_state="passive")
    assert r.rejection_code == "REJECTED_ROBOT_IN_PASSIVE"


def test_another_mission_cannot_take_control_from_a_mission(make_config):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check("TAKE_CONTROL", True, None, "quad", initiated_by="mission:r2", sdk_state="walk")
    # Refused before the owner check: no mission may send TAKE_CONTROL at all.
    assert r.rejection_code == "REJECTED_NOT_ALLOWED_IN_MISSION"


def test_anonymous_cannot_take_control_from_a_mission(make_config):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check("TAKE_CONTROL", True, None, "quad", initiated_by=None, sdk_state="walk")
    assert r.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_operator_take_control_from_mission_refused_in_passive(make_config):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check("TAKE_CONTROL", True, None, "quad", initiated_by="operator-dev", sdk_state="passive")
    assert r.rejection_code == "REJECTED_ROBOT_IN_PASSIVE"


def test_shared_command_still_refused_under_estop_while_mission_holds_control(make_config):
    s = _mission_safety(make_config, "mission:r1")
    s.trigger_estop()
    r = s.check("LED_SIGNAL", True, None, "quad", initiated_by="operator-dev")
    assert r.rejection_code == "REJECTED_ESTOP"


def test_battery_gate_applies_to_shared_command_while_mission_holds_control(make_config):
    s = SafetyManager(make_config(safety_min_battery_pct=15.0))
    s.acquire_control("mission:r1")
    r = s.check("LED_SIGNAL", True, 5.0, "quad", initiated_by="operator-dev")
    assert r.rejection_code == "REJECTED_LOW_BATTERY"


def test_stop_mission_approved_in_passive(make_config):
    s = _mission_safety(make_config, "mission:r1")
    assert s.check("STOP_MISSION", True, None, "quad", initiated_by="x", sdk_state="passive").approved


# --- What a mission program may send (Task 8 review, 2026-10-29) ---------------
# A program's steps arrive over an unauthenticated API. The control plane --
# E-Stop and its release, taking and releasing control, starting and stopping
# runs -- and DRIVE's held setpoint belong to people, never to automation.
# command_sender refuses such a program at START_MISSION; this is the second
# layer, so a step that got past that is still refused at the gate.


@pytest.mark.parametrize("t", ["RESET_ESTOP", "TAKE_CONTROL", "RELEASE_CONTROL",
                               "START_MISSION", "STOP_MISSION", "DRIVE", "RESET_POSITION"])
def test_control_plane_commands_from_a_mission_are_refused(make_config, t):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check(t, True, None, "quad", initiated_by="mission:r1", sdk_state="walk")
    assert r.rejection_code == "REJECTED_NOT_ALLOWED_IN_MISSION"


def test_estop_claiming_to_come_from_a_mission_is_still_approved(make_config):
    """initiated_by is unauthenticated: a spoofed "mission:" label must never
    block an E-Stop. A program still cannot carry one -- START_MISSION's
    program check refuses it (MISSION_FORBIDDEN_STEP_TYPES) -- but the gate
    itself never refuses ESTOP."""
    s = _mission_safety(make_config, "mission:r1")
    assert s.check("ESTOP", True, None, "quad", initiated_by="mission:x", sdk_state="walk").approved
    s.trigger_estop()
    assert s.check("ESTOP", False, None, "quad", initiated_by="mission:x", sdk_state="passive").approved


def test_estop_stays_forbidden_as_a_program_step():
    from safety_manager import mission_step_allowed
    assert "ESTOP" in MISSION_FORBIDDEN_STEP_TYPES
    assert mission_step_allowed("ESTOP") is False


def test_reset_estop_from_a_mission_is_refused_even_under_the_latch(make_config):
    """The exemption that lets an operator's Release through the E-Stop latch
    must not open for automation: that is how a program would wake a robot
    the handheld remote had just put in passive."""
    s = _mission_safety(make_config, "mission:r1")
    s.trigger_estop()
    r = s.check("RESET_ESTOP", True, None, "quad", initiated_by="mission:r1", sdk_state="passive")
    assert r.rejection_code == "REJECTED_NOT_ALLOWED_IN_MISSION"


@pytest.mark.parametrize("t", ["RESET_ESTOP", "TAKE_CONTROL", "ESTOP"])
def test_the_same_commands_from_an_operator_are_unchanged(make_config, t):
    s = SafetyManager(make_config(safety_min_battery_pct=0))
    if t == "RESET_ESTOP":
        s.trigger_estop()
    assert s.check(t, True, None, "quad", initiated_by="operator-dev", sdk_state="walk").approved


@pytest.mark.parametrize("t", ["LINE_WALK", "SET_STATE", "LED_SIGNAL", "SPEAK"])
def test_ordinary_steps_from_the_mission_owner_still_pass(make_config, t):
    s = _mission_safety(make_config, "mission:r1")
    params = {"state": "balance_stand"} if t == "SET_STATE" else {}
    assert s.check(t, True, None, "quad", initiated_by="mission:r1", sdk_state="walk",
                   state=params.get("state")).approved


# --- Final review M6: an owner change is published at once -------------------
def test_on_control_change_fires_only_when_the_owner_changes(make_config):
    safety = SafetyManager(make_config())
    changes = []
    safety.on_control_change = lambda: changes.append(safety.control_owner)

    safety.acquire_control("operator-1")
    safety.acquire_control("operator-1")  # no change
    safety.release_control()
    safety.release_control()  # no change
    safety.acquire_control("mission:r1")

    assert changes == ["operator-1", None, "mission:r1"]


def test_a_failing_control_change_listener_never_breaks_the_hold(make_config):
    safety = SafetyManager(make_config())

    def boom():
        raise RuntimeError("publish failed")

    safety.on_control_change = boom
    safety.acquire_control("operator-1")
    assert safety.control_owner == "operator-1"
    safety.release_control()
    assert safety.control_owner is None
