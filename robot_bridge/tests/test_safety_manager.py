import pytest

from safety_manager import MISSION_FORBIDDEN_STEP_TYPES, NAV_OWNER_PREFIX, SafetyManager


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
    # 80%, not 0%: TAKE_CONTROL is gated by the battery floor since 2026-10-30
    # (see the battery tiers below); this test is about the connection.
    result = safety.check("TAKE_CONTROL", sdk_connected=False, battery_percent=80.0)
    assert result.approved is True


def test_no_connection_rejects_sdk_backed_command(make_config):
    safety = SafetyManager(make_config())
    result = safety.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=False, battery_percent=80.0)
    assert result.approved is False
    assert result.rejection_code == "REJECTED_NO_CONNECTION"


def test_low_battery_rejects_sdk_backed_command(make_config):
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))
    # LINE_WALK, not SET_OBSTACLE_AVOIDANCE: since 2026-10-30 avoidance is in
    # the drive-home tier, allowed down to the floor.
    result = safety.check("LINE_WALK", sdk_connected=True, battery_percent=10.0)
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


# DRIVE without a gait drives in the gait the robot is in (2026-11-24). The
# browser sends none, and the old default of "walk" made every DRIVE after
# SET_GAIT flying_trot a walk drive: on DRIVE_CHANNEL=joy it was refused
# outright ("robot in flying_trot"), and over gRPC it would have opened
# walk_velocity_seq on a trotting robot.
@pytest.mark.parametrize("sdk_state, robot_type, expected", [
    ("flying_trot", "quad", "flying_trot"),
    ("flying_trot_velocity_seq", "quad", "flying_trot"),
    ("walk", "quad", "walk"),
    ("walk_velocity_seq", "quad", "walk"),
    ("balance_stand", "quad", "walk"),
    (None, "quad", "walk"),
    ("wheel_loco", "wheel", "wheel_loco"),
])
def test_drive_without_a_gait_drives_in_the_robots_current_gait(
    make_config, sdk_state, robot_type, expected,
):
    result = SafetyManager(make_config()).check(
        "DRIVE", sdk_connected=True, battery_percent=80.0,
        robot_type=robot_type, gait=None, sdk_state=sdk_state,
    )
    assert result.approved is True
    assert result.resolved_gait == expected


def test_drive_with_a_gait_keeps_it_whatever_the_robot_is_in(make_config):
    """Only an omitted gait follows the robot: a named one is the caller's."""
    result = SafetyManager(make_config()).check(
        "DRIVE", sdk_connected=True, battery_percent=80.0,
        robot_type="quad", gait="walk", sdk_state="flying_trot",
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
    # SET_OBSTACLE_AVOIDANCE, not LED_SIGNAL: lights are battery tier 1 since
    # 2026-10-30 (never gated); avoidance is drive-home, gated at the floor.
    r = s.check("SET_OBSTACLE_AVOIDANCE", True, 3.0, "quad", initiated_by="operator-dev")
    assert r.rejection_code == "REJECTED_BATTERY_CRITICAL"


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
                               "START_MISSION", "STOP_MISSION", "DRIVE", "RESET_POSITION",
                               "NAV_CANCEL", "RESUME"])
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


# --- Battery tiers (operator ruling 2026-10-30) --------------------------------
# The battery gate guards NEW work. It must never stop an operator making the
# robot safe, and below the threshold it must still let them take over and walk
# the robot home, down to a hard floor.

def _battery_safety(make_config, **over):
    cfg = dict(safety_min_battery_pct=15.0, safety_drive_floor_battery_pct=5.0)
    cfg.update(over)
    return SafetyManager(make_config(**cfg))


def _check(safety, t, battery, state=None, robot_type="quad"):
    return safety.check(t, sdk_connected=True, battery_percent=battery, robot_type=robot_type,
                        state=state, initiated_by="operator-dev", sdk_state="balance_stand")


# Tier 1: making the robot safe, or doing nothing that moves it.
ALWAYS = [
    ("ESTOP", None), ("RESET_ESTOP", None), ("STOP_SPEAK", None), ("SET_SPEAK_VOLUME", None),
    ("STOP_MISSION", None), ("RELEASE_CONTROL", None), ("LED_SIGNAL", None),
    ("SNAPSHOT", None), ("SPEAK", None),
    ("SET_STATE", "stand_down"), ("SET_STATE", "ready"),
]
# Tier 2: taking over and driving home.
DRIVE_HOME = [
    ("TAKE_CONTROL", None), ("DRIVE", None), ("SET_GAIT", None), ("SET_SPEED_RATIO", None),
    ("SET_OBSTACLE_AVOIDANCE", None),
    ("SET_STATE", "balance_stand"), ("SET_STATE", "walk"), ("SET_STATE", "flying_trot"),
]
# Tier 3: new work.
NEW_WORK = [
    ("START_MISSION", None), ("LINE_WALK", None), ("ROTATE", None), ("CIRCLE", None),
    ("VELOCITY_SEQUENCE", None), ("CHANGE_MODE", None), ("BALANCE_AXIS", None),
    ("BALANCE_NEUTRAL", None), ("BALANCE_SEQUENCE", None), ("DYNAMIC_POSE", None),
    ("STATIC_POSE", None), ("SET_STATE", "wave"), ("SET_STATE", "dance0"),
    ("SET_STATE", "groove"), ("SET_STATE", None),
]


def _id(case):
    t, state = case
    return t if state is None else f"{t}:{state}"


@pytest.mark.parametrize("battery", [80.0, 10.0, 3.0, 1.0, 0.0, None])
@pytest.mark.parametrize("case", ALWAYS, ids=_id)
def test_making_the_robot_safe_is_allowed_at_any_battery(make_config, case, battery):
    t, state = case
    s = _battery_safety(make_config)
    if t == "RESET_ESTOP":
        s.trigger_estop()
    result = _check(s, t, battery, state)
    assert result.approved, result.rejection_code


@pytest.mark.parametrize("case", DRIVE_HOME, ids=_id)
def test_drive_home_commands_are_allowed_above_the_threshold(make_config, case):
    t, state = case
    assert _check(_battery_safety(make_config), t, 80.0, state).approved


@pytest.mark.parametrize("case", DRIVE_HOME, ids=_id)
def test_drive_home_commands_are_allowed_between_floor_and_threshold(make_config, case):
    t, state = case
    result = _check(_battery_safety(make_config), t, 10.0, state)
    assert result.approved, result.rejection_code


@pytest.mark.parametrize("case", DRIVE_HOME, ids=_id)
def test_drive_home_commands_are_refused_below_the_floor(make_config, case):
    t, state = case
    result = _check(_battery_safety(make_config), t, 3.0, state)
    assert not result.approved
    assert result.rejection_code == "REJECTED_BATTERY_CRITICAL"


@pytest.mark.parametrize("case", DRIVE_HOME, ids=_id)
def test_drive_home_commands_are_refused_on_unknown_battery(make_config, case):
    """Unknown, not critical: the console has distinct text for each, and a
    missing reading is a telemetry problem, not a flat battery."""
    t, state = case
    result = _check(_battery_safety(make_config), t, None, state)
    assert not result.approved
    assert result.rejection_code == "REJECTED_BATTERY_UNKNOWN"


@pytest.mark.parametrize("case", NEW_WORK, ids=_id)
def test_new_work_is_allowed_above_the_threshold(make_config, case):
    t, state = case
    result = _check(_battery_safety(make_config), t, 80.0, state)
    assert result.approved, result.rejection_code


@pytest.mark.parametrize("battery", [10.0, 3.0])
@pytest.mark.parametrize("case", NEW_WORK, ids=_id)
def test_new_work_is_refused_below_the_threshold(make_config, case, battery):
    t, state = case
    result = _check(_battery_safety(make_config), t, battery, state)
    assert not result.approved
    assert result.rejection_code == "REJECTED_LOW_BATTERY"


@pytest.mark.parametrize("case", NEW_WORK, ids=_id)
def test_new_work_is_refused_on_unknown_battery(make_config, case):
    t, state = case
    result = _check(_battery_safety(make_config), t, None, state)
    assert not result.approved
    assert result.rejection_code == "REJECTED_BATTERY_UNKNOWN"


def test_sit_and_safe_stop_are_allowed_at_one_percent(make_config):
    s = _battery_safety(make_config)
    assert _check(s, "SET_STATE", 1.0, "stand_down").approved
    assert _check(s, "SET_STATE", 1.0, "ready").approved


def test_stand_is_allowed_at_ten_percent_and_refused_at_three(make_config):
    s = _battery_safety(make_config)
    assert _check(s, "SET_STATE", 10.0, "balance_stand").approved
    refused = _check(s, "SET_STATE", 3.0, "balance_stand")
    assert (refused.approved, refused.rejection_code) == (False, "REJECTED_BATTERY_CRITICAL")


def test_a_gesture_is_refused_at_ten_percent(make_config):
    result = _check(_battery_safety(make_config), "SET_STATE", 10.0, "wave")
    assert (result.approved, result.rejection_code) == (False, "REJECTED_LOW_BATTERY")


def test_start_mission_is_refused_at_ten_percent(make_config):
    result = _check(_battery_safety(make_config), "START_MISSION", 10.0)
    assert (result.approved, result.rejection_code) == (False, "REJECTED_LOW_BATTERY")


def test_wheel_tiers_follow_the_wheel_capability_table(make_config):
    """wheel_loco is the wheel robot's stand AND its velocity gait; ready and
    stand_down are its safe-stop and sit targets."""
    s = _battery_safety(make_config)
    assert _check(s, "SET_STATE", 1.0, "ready", robot_type="wheel").approved
    assert _check(s, "SET_STATE", 1.0, "stand_down", robot_type="wheel").approved
    assert _check(s, "SET_STATE", 10.0, "wheel_loco", robot_type="wheel").approved
    refused = _check(s, "SET_STATE", 3.0, "wheel_loco", robot_type="wheel")
    assert refused.rejection_code == "REJECTED_BATTERY_CRITICAL"


def test_passive_is_never_a_safe_stop_target(make_config):
    """`passive` is the robot's own E-Stop; no battery tier lets SET_STATE reach it."""
    result = _check(_battery_safety(make_config), "SET_STATE", 1.0, "passive")
    assert result.rejection_code == "REJECTED_PASSIVE_IS_ESTOP"


def test_a_zero_floor_disables_the_floor(make_config):
    s = _battery_safety(make_config, safety_drive_floor_battery_pct=0.0)
    assert _check(s, "DRIVE", 1.0).approved
    assert _check(s, "TAKE_CONTROL", None).approved
    # ...but new work is still refused below the threshold.
    assert _check(s, "LINE_WALK", 10.0).rejection_code == "REJECTED_LOW_BATTERY"


@pytest.mark.parametrize("case", ALWAYS + DRIVE_HOME + NEW_WORK, ids=_id)
def test_a_zero_threshold_still_disables_all_battery_gating(make_config, case):
    t, state = case
    s = _battery_safety(make_config, safety_min_battery_pct=0.0)
    for battery in (0.0, None):
        if t == "RESET_ESTOP":
            s.trigger_estop()
        result = _check(s, t, battery, state)
        assert result.approved, (battery, result.rejection_code)


def test_the_battery_tiers_never_bypass_the_estop_latch(make_config):
    s = _battery_safety(make_config)
    s.trigger_estop()
    for t, state in [("SET_STATE", "ready"), ("SET_STATE", "stand_down"), ("LED_SIGNAL", None),
                     ("TAKE_CONTROL", None)]:
        assert _check(s, t, 1.0, state).rejection_code == "REJECTED_ESTOP"


def test_the_battery_tiers_never_bypass_the_owner_check(make_config):
    s = _battery_safety(make_config)
    s.acquire_control("operator-a")
    result = s.check("SET_STATE", True, 1.0, "quad", state="ready",
                     initiated_by="operator-b", sdk_state="balance_stand")
    assert result.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_a_mission_safe_stop_step_is_allowed_at_any_battery(make_config):
    s = _battery_safety(make_config)
    s.acquire_control("mission:r1")
    result = s.check("SET_STATE", True, 1.0, "quad", state="ready",
                     initiated_by="mission:r1", sdk_state="walk")
    assert result.approved
    gesture = s.check("SET_STATE", True, 10.0, "quad", state="wave",
                      initiated_by="mission:r1", sdk_state="walk")
    assert gesture.rejection_code == "REJECTED_LOW_BATTERY"


# Review 2026-10-30: stopping a held gesture is re-sending it, so it must work
# at any battery, like sit and safe stop.
def test_resending_the_current_gesture_to_stop_it_is_allowed_at_any_battery(make_config):
    s = _battery_safety(make_config)
    for battery in (1.0, None):
        r = s.check("SET_STATE", True, battery, "quad", state="wave",
                    initiated_by="operator-dev", sdk_state="wave")
        assert r.approved, (battery, r.rejection_code)


def test_a_different_gesture_while_one_runs_is_still_new_work(make_config):
    s = _battery_safety(make_config)
    r = s.check("SET_STATE", True, 10.0, "quad", state="dance0",
                initiated_by="operator-dev", sdk_state="wave")
    assert r.rejection_code == "REJECTED_LOW_BATTERY"


def test_resending_a_non_gesture_state_gets_no_exemption(make_config):
    """balance_stand == balance_stand is a stand, not a gesture stop."""
    s = _battery_safety(make_config)
    r = s.check("SET_STATE", True, 3.0, "quad", state="balance_stand",
                initiated_by="operator-dev", sdk_state="balance_stand")
    assert r.rejection_code == "REJECTED_BATTERY_CRITICAL"


# --- Nav goals (tap-to-walk, Task 8) -------------------------------------------
# A nav goal holds control as "nav:<goal_id>" while it walks. Unlike a mission
# it is ended by anyone who wants it stopped: NAV_CANCEL needs no ownership, an
# operator's TAKE_CONTROL wins (Review Focus #4), and E-Stop is never gated.


def test_nav_goals_and_position_resets_are_mission_forbidden():
    assert {"NAV_GOTO", "NAV_CANCEL", "RESET_POSITION"} <= MISSION_FORBIDDEN_STEP_TYPES


def _nav_safety(make_config, **over):
    s = _battery_safety(make_config, **over)
    s.acquire_control(f"{NAV_OWNER_PREFIX}goal-1")
    return s


def test_nav_holds_control_only_for_a_nav_owner(make_config):
    s = _battery_safety(make_config)
    assert s.nav_holds_control is False
    s.acquire_control("operator-dev")
    assert s.nav_holds_control is False
    s.acquire_control(f"{NAV_OWNER_PREFIX}goal-1")
    assert s.nav_holds_control is True and s.mission_holds_control is False


def test_an_operator_takes_control_from_a_nav_goal(make_config):
    s = _nav_safety(make_config)
    assert s.check("TAKE_CONTROL", True, 80.0, "quad", initiated_by="operator-dev",
                   sdk_state="walk").approved


@pytest.mark.parametrize("who", ["mission:r1", "nav:goal-2", None])
def test_only_an_operator_takes_control_from_a_nav_goal(make_config, who):
    s = _nav_safety(make_config)
    r = s.check("TAKE_CONTROL", True, 80.0, "quad", initiated_by=who, sdk_state="walk")
    assert not r.approved


def test_estop_is_approved_while_nav_holds_control(make_config):
    s = _nav_safety(make_config)
    assert s.check("ESTOP", False, None, "quad", initiated_by="anyone").approved


@pytest.mark.parametrize("owner", [None, "operator-dev", "mission:r1", "nav:goal-1"])
def test_nav_cancel_needs_no_ownership_battery_or_release_of_the_latch(make_config, owner):
    """Stopping must never be harder than moving."""
    s = _battery_safety(make_config)
    if owner:
        s.acquire_control(owner)
    s.trigger_estop()
    r = s.check("NAV_CANCEL", False, None, "quad", initiated_by="someone-else", sdk_state="passive")
    assert r.approved


@pytest.mark.parametrize("t", ["NAV_GOTO", "RESET_POSITION", "RELEASE_CONTROL", "LED_SIGNAL", "SNAPSHOT"])
def test_what_anyone_may_send_while_a_nav_goal_holds_control(make_config, t):
    """A new goal replaces the one walking; RESET_POSITION reaches the bridge,
    which refuses it with a reason while a goal runs; release ends the goal;
    the commands that move nothing keep working, as under a mission."""
    s = _nav_safety(make_config)
    r = s.check(t, True, 80.0, "quad", initiated_by="operator-dev", sdk_state="walk")
    assert r.approved, r.rejection_code


@pytest.mark.parametrize("t", ["DRIVE", "SET_STATE", "LINE_WALK", "START_MISSION"])
def test_motion_from_anyone_else_is_refused_while_a_nav_goal_holds_control(make_config, t):
    s = _nav_safety(make_config)
    r = s.check(t, True, 80.0, "quad", state="stand_down" if t == "SET_STATE" else None,
                initiated_by="operator-dev", sdk_state="walk")
    assert r.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_a_nav_goal_is_new_work_for_the_battery(make_config):
    s = _battery_safety(make_config)
    assert s.check("NAV_GOTO", True, 10.0, "quad", sdk_state="walk").rejection_code == "REJECTED_LOW_BATTERY"
    assert s.check("NAV_GOTO", True, None, "quad", sdk_state="walk").rejection_code == "REJECTED_BATTERY_UNKNOWN"
    assert s.check("NAV_GOTO", True, 80.0, "quad", sdk_state="walk").approved


@pytest.mark.parametrize("t", ["NAV_CANCEL", "RESET_POSITION"])
@pytest.mark.parametrize("battery", [1.0, None])
def test_cancelling_a_goal_and_placing_the_robot_are_never_battery_gated(make_config, t, battery):
    s = _battery_safety(make_config)
    r = s.check(t, True, battery, "quad", sdk_state="walk")
    assert r.approved, r.rejection_code


def test_a_nav_goal_is_refused_while_the_robot_is_in_passive(make_config):
    s = _battery_safety(make_config)
    r = s.check("NAV_GOTO", True, 80.0, "quad", sdk_state="passive")
    assert r.rejection_code == "REJECTED_ROBOT_IN_PASSIVE"


def test_battery_rejection_is_public(make_config):
    """nav_supervisor asks the gate for DRIVE's tier rather than re-deriving it."""
    s = _battery_safety(make_config)
    assert s.battery_rejection("drive_home", 3.0) == "REJECTED_BATTERY_CRITICAL"
    assert s.battery_rejection("drive_home", None) == "REJECTED_BATTERY_UNKNOWN"
    assert s.battery_rejection("new_work", 10.0) == "REJECTED_LOW_BATTERY"
    assert s.battery_rejection("always", None) is None



# --- a fallen robot does not start driving (2026-11-10 audit) -----------------


def _fallen(make_config, posture="fallen", **config):
    safety = SafetyManager(make_config(**config))
    safety.posture_source = lambda: posture
    return safety


def test_posture_is_unknown_until_the_bridge_wires_it(make_config):
    # The detector's own starting value, and a gRPC-only host's forever.
    safety = SafetyManager(make_config())
    assert safety.posture_source() == "unknown"
    assert safety.robot_fallen is False


@pytest.mark.parametrize("params", [{"vx": 0.3}, {"vy": -0.1}, {"vyaw": 0.5}, {"vx": "0.2"}])
def test_a_moving_drive_is_refused_while_fallen(make_config, params):
    result = _fallen(make_config).check(
        "DRIVE", sdk_connected=True, battery_percent=80.0, params=params)
    assert result.approved is False
    assert result.rejection_code == "REJECTED_ROBOT_FALLEN"


@pytest.mark.parametrize("params", [{"vx": "fast"}, {"vx": float("nan")}, {"vx": None}])
def test_an_unreadable_drive_is_not_a_stop(make_config, params):
    # Fail closed: only a drive that is plainly zero counts as letting go.
    result = _fallen(make_config).check(
        "DRIVE", sdk_connected=True, battery_percent=80.0, params=params)
    assert result.rejection_code == "REJECTED_ROBOT_FALLEN"


def test_a_drive_with_no_params_given_to_the_gate_is_refused_while_fallen(make_config):
    result = _fallen(make_config).check("DRIVE", sdk_connected=True, battery_percent=80.0)
    assert result.rejection_code == "REJECTED_ROBOT_FALLEN"


@pytest.mark.parametrize("params", [{}, {"vx": 0, "vy": 0.0, "vyaw": "0"}, {"vx": -0.0}])
def test_a_zero_drive_is_allowed_while_fallen(make_config, params):
    # The key released: stopping is never refused.
    result = _fallen(make_config).check(
        "DRIVE", sdk_connected=True, battery_percent=80.0, params=params)
    assert result.approved is True


@pytest.mark.parametrize("posture", ["unknown", "upright"])
def test_unknown_or_upright_never_refuses_a_drive(make_config, posture):
    result = _fallen(make_config, posture).check(
        "DRIVE", sdk_connected=True, battery_percent=80.0, params={"vx": 0.3})
    assert result.approved is True


@pytest.mark.parametrize("command_type, state", [
    ("ESTOP", None), ("RESET_ESTOP", None), ("RELEASE_CONTROL", None), ("STOP_MISSION", None),
    ("NAV_CANCEL", None), ("STOP_SPEAK", None), ("TAKE_CONTROL", None),
    ("SET_STATE", "stand_down"), ("SET_STATE", "ready"), ("SET_STATE", "balance_stand"),
    ("SET_STATE", "recovery"), ("SET_STATE", "walk"),
])
def test_stop_class_commands_are_never_refused_for_a_fall(make_config, command_type, state):
    # An operator must be able to recover a fallen robot.
    result = _fallen(make_config).check(
        command_type, sdk_connected=True, battery_percent=80.0, state=state)
    assert result.approved is True


def test_the_fall_rule_meets_the_estop_latch_and_owner_first(make_config):
    safety = _fallen(make_config)
    safety.acquire_control("operator-1")
    result = safety.check("DRIVE", sdk_connected=True, battery_percent=80.0,
                          initiated_by="operator-2", params={"vx": 0.3})
    assert result.rejection_code == "REJECTED_NOT_CONTROL_OWNER"
    safety.trigger_estop()
    result = safety.check("DRIVE", sdk_connected=True, battery_percent=80.0,
                          initiated_by="operator-1", params={"vx": 0.3})
    assert result.rejection_code == "REJECTED_ESTOP"


# --- the fall lock covers every command that walks the robot (follow-up) -----

MOVING = {
    "LINE_WALK": {"direction": "forward", "distance": 0.3},
    "ROTATE": {"direction": "left", "angle": 30.0},
    "CIRCLE": {"direction": "left", "turns": 1},
    "VELOCITY_SEQUENCE": {"steps": [[0.0, 0.0, 0.0, 0.5], [0.2, 0.0, 0.0, 1.0]]},
    # Switches the leg configuration (parallel <-> X): it moves the legs.
    "CHANGE_MODE": {},
    # Every balance and pose wrapper in the vendored SDK leads its sequence
    # with a `balance_stand` motion and then moves the body on the legs.
    "BALANCE_AXIS": {"axis": "pitch", "value": 5.0, "duration": 2.0, "mode": "dynamic"},
    "BALANCE_NEUTRAL": {},
    "BALANCE_SEQUENCE": {"steps": [["balance_pitch", 5.0, 1.0, "dynamic"]]},
    "DYNAMIC_POSE": {"duration": 2.0, "pitch_deg": 5.0},
    "STATIC_POSE": {"duration": 2.0, "pitch_deg": 5.0},
    # A greeting (0.0.36) waves and may dance.
    "GREET": {},
}


def test_the_fall_lock_is_exactly_the_commands_that_move_the_legs():
    from safety_manager import FALLEN_LOCKED_COMMAND_TYPES
    assert FALLEN_LOCKED_COMMAND_TYPES == frozenset({"DRIVE", *MOVING})


@pytest.mark.parametrize("command_type", sorted(MOVING))
def test_every_walking_and_leg_command_is_refused_while_fallen(make_config, command_type):
    result = _fallen(make_config).check(
        command_type, sdk_connected=True, battery_percent=80.0, params=MOVING[command_type])
    assert result.approved is False
    assert result.rejection_code == "REJECTED_ROBOT_FALLEN"


@pytest.mark.parametrize("command_type", sorted(MOVING))
@pytest.mark.parametrize("posture", ["unknown", "upright"])
def test_unknown_or_upright_never_refuses_them(make_config, command_type, posture):
    result = _fallen(make_config, posture).check(
        command_type, sdk_connected=True, battery_percent=80.0, params=MOVING[command_type])
    assert result.rejection_code != "REJECTED_ROBOT_FALLEN"


@pytest.mark.parametrize("steps", [[], [[0, 0, 0, 1.0]], [[0.0, -0.0, "0", 2.0], [0, 0, 0, 0.5]]])
def test_a_zero_velocity_sequence_is_allowed_while_fallen(make_config, steps):
    result = _fallen(make_config).check(
        "VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0, params={"steps": steps})
    assert result.approved is True


@pytest.mark.parametrize("params", [
    None, {}, {"steps": "fast"}, {"steps": [[0.1]]}, {"steps": [["x", 0, 0, 1.0]]},
    {"steps": [[float("nan"), 0, 0, 1.0]]},
])
def test_an_unreadable_velocity_sequence_is_not_a_stop(make_config, params):
    result = _fallen(make_config).check(
        "VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0, params=params)
    assert result.rejection_code == "REJECTED_ROBOT_FALLEN"



# --- route missions on the nav path (0.0.16) ------------------------------------


def test_a_mission_may_send_nav_goto_at_the_gate_but_not_carry_one_as_a_program_step(make_config):
    """A NavStep goes to the robot as the mission's own NAV_GOTO, so the gate
    lets it through; a program CommandStep(NAV_GOTO) is still refused at
    START_MISSION (mission_step_allowed)."""
    from safety_manager import (
        MISSION_FORBIDDEN_COMMAND_TYPES, mission_command_allowed, mission_step_allowed,
    )
    s = _mission_safety(make_config, "mission:r1")
    r = s.check("NAV_GOTO", True, 80.0, "quad", initiated_by="mission:r1", sdk_state="walk")
    assert r.approved, r.rejection_code
    assert mission_command_allowed("NAV_GOTO") is True
    assert mission_step_allowed("NAV_GOTO") is False
    # and NAV_RESOLVE (0.0.27): a stuck leg's own "auto" answer
    assert MISSION_FORBIDDEN_COMMAND_TYPES == MISSION_FORBIDDEN_STEP_TYPES - {"NAV_GOTO", "NAV_RESOLVE", "RETURN"}


def test_another_missions_nav_goto_is_still_not_the_owner(make_config):
    s = _mission_safety(make_config, "mission:r1")
    r = s.check("NAV_GOTO", True, 80.0, "quad", initiated_by="mission:r2", sdk_state="walk")
    assert r.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


def test_resume_is_a_forbidden_program_step():
    from safety_manager import mission_step_allowed
    assert "RESUME" in MISSION_FORBIDDEN_STEP_TYPES
    assert mission_step_allowed("RESUME") is False


def test_resume_is_locked_while_the_robot_is_in_passive(make_config):
    from safety_manager import PASSIVE_LOCKED_COMMAND_TYPES
    assert "RESUME" in PASSIVE_LOCKED_COMMAND_TYPES
    r = SafetyManager(make_config()).check("RESUME", True, 80.0, "quad", sdk_state="passive")
    assert r.rejection_code == "REJECTED_ROBOT_IN_PASSIVE"


def test_resume_is_new_work_for_the_battery(make_config):
    r = SafetyManager(make_config()).check("RESUME", True, 10.0, "quad", sdk_state="balance_stand")
    assert r.rejection_code == "REJECTED_LOW_BATTERY"


# --- RETURN: Return home (0.0.33) -------------------------------------------------
# Wherever NAV_GOTO is: a walk on the nav path, new work for the battery, and a
# person's command that a program may not carry.


def test_return_is_in_every_set_nav_goto_is_in():
    import safety_manager as sm
    for name in ("PASSIVE_LOCKED_COMMAND_TYPES", "MISSION_FORBIDDEN_STEP_TYPES", "NAV_SHARED_COMMAND_TYPES",
                 "SURVEY_LOCKED_COMMAND_TYPES", "MAP_SYNC_LOCKED_COMMAND_TYPES"):
        assert "RETURN" in getattr(sm, name), name
    # The gate lets a mission's own RETURN through (battery return, 0.0.46);
    # command_sender allows it only while that run walks home.
    assert "RETURN" not in sm.MISSION_FORBIDDEN_COMMAND_TYPES


def test_program_with_return_step_refused(make_config):
    """A program may never carry RETURN; only the executor's battery return
    sends one, and the gate's mission check lets that through."""
    from safety_manager import mission_command_allowed, mission_step_allowed
    assert mission_step_allowed("RETURN") is False
    assert mission_command_allowed("RETURN") is True
    s = _mission_safety(make_config, "mission:r1")
    assert s.check("RETURN", True, 80.0, "quad", initiated_by="mission:r1", sdk_state="walk").approved


def test_return_command_allowed_down_to_drive_floor(make_config):
    """Battery return (0.0.46): RETURN is drive-home, as the 2026-11-26 call
    anticipated -- allowed down to the floor, NAV_GOTO stays new work."""
    from safety_manager import battery_tier
    from shared.schemas.robot_capabilities import capabilities_for
    caps = capabilities_for("quad")
    assert battery_tier("RETURN", None, caps) == "drive_home"
    assert battery_tier("NAV_GOTO", None, caps) == "new_work"
    s = SafetyManager(make_config(safety_min_battery_pct=15.0, safety_drive_floor_battery_pct=5.0))
    assert s.check("NAV_GOTO", True, 10.0, "quad", sdk_state="walk").rejection_code == "REJECTED_LOW_BATTERY"
    assert s.check("RETURN", True, 10.0, "quad", sdk_state="walk").approved
    assert s.check("RETURN", True, 4.0, "quad", sdk_state="walk").rejection_code == "REJECTED_BATTERY_CRITICAL"
    assert s.check("RETURN", True, None, "quad", sdk_state="walk").rejection_code == "REJECTED_BATTERY_UNKNOWN"
    assert s.check("RETURN", True, 80.0, "quad", sdk_state="walk").approved
    off = SafetyManager(make_config(safety_min_battery_pct=0.0))
    assert off.check("RETURN", True, None, "quad", sdk_state="walk").approved


def test_return_refused_under_the_latch_and_in_passive(make_config):
    s = SafetyManager(make_config())
    assert s.check("RETURN", True, 80.0, "quad", sdk_state="passive").rejection_code == "REJECTED_ROBOT_IN_PASSIVE"
    s.trigger_estop()
    assert s.check("RETURN", True, 80.0, "quad", sdk_state="walk").rejection_code == "REJECTED_ESTOP"


def test_anyone_may_send_return_while_a_nav_goal_walks_but_not_over_a_person(make_config):
    s = SafetyManager(make_config())
    s.acquire_control(NAV_OWNER_PREFIX + "goal-1")
    assert s.check("RETURN", True, 80.0, "quad", initiated_by="operator-2", sdk_state="walk").approved
    s.acquire_control("operator-1")
    r = s.check("RETURN", True, 80.0, "quad", initiated_by="operator-2", sdk_state="walk")
    assert r.rejection_code == "REJECTED_NOT_CONTROL_OWNER"


@pytest.mark.parametrize("command_type", ["SET_GAIT", "DRIVE"])
def test_rl_is_an_operators_gait_on_quad(make_config, command_type):
    # 0.0.48: RL is the third gait button; the console drives it on /joy.
    safety = SafetyManager(make_config())
    result = safety.check(command_type, sdk_connected=True, battery_percent=80.0,
                          robot_type="quad", gait="rl", sdk_state="balance_stand")
    assert result.approved and result.resolved_gait == "rl"


def test_rl_is_never_a_velocity_sequence_or_wheel_gait(make_config):
    # The SDK's velocity_sequence() refuses rl; a wheel robot has no rl.
    safety = SafetyManager(make_config())
    seq = safety.check("VELOCITY_SEQUENCE", sdk_connected=True, battery_percent=80.0,
                       robot_type="quad", gait="rl")
    wheel = safety.check("SET_GAIT", sdk_connected=True, battery_percent=80.0,
                         robot_type="wheel", gait="rl")
    assert seq.rejection_code == wheel.rejection_code == "REJECTED_GAIT_UNSUPPORTED"


QUEUE_COMMANDS = ("PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE")


@pytest.mark.parametrize("t", QUEUE_COMMANDS)
def test_queue_commands_are_allowed_under_the_estop_latch(make_config, t):
    """They move nothing (like SKIP_MOVING_SEARCH): from anyone, at any battery."""
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    safety.trigger_estop()
    for battery in (None, 1.0):
        assert safety.check(t, False, battery, initiated_by="someone-else").approved


@pytest.mark.parametrize("t", QUEUE_COMMANDS)
def test_queue_commands_are_refused_from_a_mission_program(make_config, t):
    r = SafetyManager(make_config()).check(t, True, 80.0, initiated_by="mission:run-1")
    assert r.rejection_code == "REJECTED_NOT_ALLOWED_IN_MISSION"
