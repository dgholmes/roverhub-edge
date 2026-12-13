import pytest

from state_machine import DriveGait, compute_abstract_state, gait_for_sdk_state, is_listed_sdk_state


def test_estop_takes_priority_over_everything():
    assert compute_abstract_state("walk", estop_active=True, obstacle_avoidance_enabled=True) == "E_STOP"


def test_stand_down_maps_to_passive():
    assert compute_abstract_state("stand_down", estop_active=False, obstacle_avoidance_enabled=False) == "PASSIVE"


def test_balance_stand_maps_to_stand():
    assert compute_abstract_state("balance_stand", estop_active=False, obstacle_avoidance_enabled=False) == "STAND"


def test_walk_without_obstacle_avoidance_is_manual():
    assert compute_abstract_state("walk", estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_walk_with_obstacle_avoidance_is_assisted():
    assert compute_abstract_state("walk", estop_active=False, obstacle_avoidance_enabled=True) == "ASSISTED"


def test_wheel_loco_without_obstacle_avoidance_is_manual():
    assert compute_abstract_state("wheel_loco", estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_unknown_sdk_state_defaults_to_fault():
    assert compute_abstract_state("some-future-sdk-state-not-yet-mapped", estop_active=False, obstacle_avoidance_enabled=False) == "FAULT"


def test_wave_quick_action_is_manual_not_fault():
    """Regression test: wave/jump/dance0/etc. (canned gesture quick actions)
    were previously unrecognized and fell through to the FAULT default,
    even though they're real, valid SDK states -- reported live via a wave
    quick action making the UI show the robot as faulty while it waved."""
    assert compute_abstract_state("wave", estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_wave_quick_action_is_assisted_with_obstacle_avoidance():
    assert compute_abstract_state("wave", estop_active=False, obstacle_avoidance_enabled=True) == "ASSISTED"


def test_change_mode_is_active_not_fault():
    assert compute_abstract_state("change_mode", estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_balance_axis_states_are_active_not_fault():
    for sdk_state in ("balance_pitch", "balance_yaw", "balance_roll", "balance_height"):
        assert compute_abstract_state(sdk_state, estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_pose_states_are_active_not_fault():
    assert compute_abstract_state("dynamic_pose", estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"
    assert compute_abstract_state("static_pose", estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_fine_movement_states_are_active_not_fault():
    for sdk_state in ("line_walk", "rotation", "walk_velocity_seq", "flying_trot_velocity_seq", "rl_velocity_seq"):
        assert compute_abstract_state(sdk_state, estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_canned_gesture_states_are_active_not_fault():
    for sdk_state in ("backflip", "choreo", "dance0", "jump", "rl"):
        assert compute_abstract_state(sdk_state, estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_active_motion_state_respects_mission_phase():
    assert compute_abstract_state("wave", estop_active=False, obstacle_avoidance_enabled=False, mission_active=True) == "AUTO_MISSION"
    assert compute_abstract_state(
        "wave", estop_active=False, obstacle_avoidance_enabled=False, mission_active=True, mission_phase="returning",
    ) == "RETURNING"


def test_estop_still_takes_priority_over_active_motion_states():
    assert compute_abstract_state("wave", estop_active=True, obstacle_avoidance_enabled=False) == "E_STOP"


# --- wheel-variant corrections (2026-08-04) -----------------------------


def test_ready_is_passive_not_stand():
    """`ready` is the SDK's 缓慢趴下 -- a slow lie-down / safe stop. It was
    previously mapped to STAND on the strength of docs/03-sdk-integration.md
    SS7.2 calling it "controller active, wheels down", which is wrong."""
    assert compute_abstract_state("ready", estop_active=False, obstacle_avoidance_enabled=False) == "PASSIVE"


def test_passive_is_passive_not_fault():
    """`passive` (被动模式, motors de-energised) had no mapping at all and
    fell through to the FAULT default."""
    assert compute_abstract_state("passive", estop_active=False, obstacle_avoidance_enabled=False) == "PASSIVE"


def test_wheel_velocity_sequence_is_manual_not_fault():
    """Driving a wheel robot puts the SDK in wheel_loco_velocity_seq, which
    was absent from every set and so resolved to FAULT -- and commandPolicy.ts
    then blocked every command, locking the operator out mid-drive."""
    assert compute_abstract_state(
        "wheel_loco_velocity_seq", estop_active=False, obstacle_avoidance_enabled=False,
    ) == "MANUAL"


def test_wheel_velocity_sequence_is_assisted_with_obstacle_avoidance():
    assert compute_abstract_state(
        "wheel_loco_velocity_seq", estop_active=False, obstacle_avoidance_enabled=True,
    ) == "ASSISTED"


@pytest.mark.parametrize("motion", ["drift", "climb", "handstand"])
def test_wheel_only_motions_are_active_not_fault(motion):
    assert compute_abstract_state(motion, estop_active=False, obstacle_avoidance_enabled=False) == "MANUAL"


def test_kill_robot_is_still_fault():
    """Deliberately excluded from the active-motion set: reaching it means the
    controller terminated, which really is a fault."""
    assert compute_abstract_state("kill_robot", estop_active=False, obstacle_avoidance_enabled=False) == "FAULT"


def test_estop_still_wins_over_passive():
    assert compute_abstract_state("passive", estop_active=True, obstacle_avoidance_enabled=False) == "E_STOP"


def test_ready_during_a_mission_is_auto_mission_not_passive():
    """Superseded 2026-10-30: this used to assert PASSIVE. A program lies the
    robot down in `ready` on purpose, and the run is still executing; only
    `passive` itself (the robot's own E-Stop) reads PASSIVE under a mission."""
    assert compute_abstract_state(
        "ready", estop_active=False, obstacle_avoidance_enabled=False, mission_active=True,
    ) == "AUTO_MISSION"


# --- gait derivation ----------------------------------------------------


def test_gait_reflects_the_active_drive_state():
    assert gait_for_sdk_state("walk", "quad") == "walk"
    assert gait_for_sdk_state("flying_trot", "quad") == "flying_trot"
    assert gait_for_sdk_state("wheel_loco", "wheel") == "wheel_loco"


def test_gait_maps_velocity_sequence_states_to_their_gait():
    assert gait_for_sdk_state("walk_velocity_seq", "quad") == "walk"
    assert gait_for_sdk_state("flying_trot_velocity_seq", "quad") == "flying_trot"
    assert gait_for_sdk_state("wheel_loco_velocity_seq", "wheel") == "wheel_loco"


def test_gait_falls_back_to_the_type_default_when_not_moving():
    """A sitting or standing robot has no active gait, so report the gait a
    drive command would use -- never 'walk' for a wheel robot."""
    assert gait_for_sdk_state("stand_down", "wheel") == "wheel_loco"
    assert gait_for_sdk_state("passive", "wheel") == "wheel_loco"
    assert gait_for_sdk_state("drift", "wheel") == "wheel_loco"
    assert gait_for_sdk_state("balance_stand", "quad") == "walk"


def test_gait_never_returns_a_gait_the_type_cannot_perform():
    """Guards the cross-type case: a wheel robot somehow reporting a quad
    drive state must still yield a wheel-performable gait."""
    assert gait_for_sdk_state("walk", "wheel") == "wheel_loco"
    assert gait_for_sdk_state("wheel_loco", "quad") == "walk"


def test_gait_defaults_to_quad_walk_for_unknown_robot_type():
    assert gait_for_sdk_state("stand_down", None) == "walk"


def test_recovery_is_an_active_motion_not_a_fault():
    """Getting up is a commanded motion. Mapping it to FAULT made the UI lock
    itself while the robot was successfully recovering."""
    assert compute_abstract_state("recovery", estop_active=False,
                                  obstacle_avoidance_enabled=False) == "MANUAL"
    assert compute_abstract_state("recovery", estop_active=False,
                                  obstacle_avoidance_enabled=True) == "ASSISTED"


def test_recovery_still_yields_to_estop():
    assert compute_abstract_state("recovery", estop_active=True,
                                  obstacle_avoidance_enabled=False) == "E_STOP"


def test_unmapped_state_is_still_a_fault():
    """Emptying FAULT_SDK_STATES must not lose the fall-through."""
    assert compute_abstract_state("some_future_sdk_state", estop_active=False,
                                  obstacle_avoidance_enabled=False) == "FAULT"


# Firmware on robot-dev-02 gained nine gesture motions by 2026-10-16, found by
# diffing its live get_motions() against this module. They are listed here
# explicitly so the regression is visible: before this, triggering any of them
# made the robot report a state we did not recognise, which fell through to
# FAULT -- and commandPolicy.ts blocks almost everything in FAULT. QuickActionsMenu
# is driven from available_motions, so the UI offered all nine and then locked
# the operator out of its own controls the moment one ran.
FIRMWARE_2026_10_GESTURES = [
    "body_wave", "bounce", "diag_step", "gongxi", "groove",
    "head_circle", "hip_circle", "hop_step", "twirl_jump",
]


@pytest.mark.parametrize("sdk_state", FIRMWARE_2026_10_GESTURES)
def test_new_firmware_gestures_are_active_motions_not_faults(sdk_state):
    assert compute_abstract_state(
        sdk_state, estop_active=False, obstacle_avoidance_enabled=False
    ) == "MANUAL"


@pytest.mark.parametrize("sdk_state", FIRMWARE_2026_10_GESTURES)
def test_new_firmware_gestures_still_yield_to_estop(sdk_state):
    assert compute_abstract_state(
        sdk_state, estop_active=True, obstacle_avoidance_enabled=False
    ) == "E_STOP"


def test_motion_reported_by_robot_is_active_even_if_unlisted():
    """Firmware adds motions silently. The robot's own get_motions() list is
    what the UI offers, so it is what the state machine must accept."""
    assert compute_abstract_state(
        "moonwalk", estop_active=False, obstacle_avoidance_enabled=False,
        reported_motions=frozenset({"moonwalk"}),
    ) == "MANUAL"


def test_kill_robot_stays_fault_even_when_reported():
    assert compute_abstract_state(
        "kill_robot", estop_active=False, obstacle_avoidance_enabled=False,
        reported_motions=frozenset({"kill_robot"}),
    ) == "FAULT"


def test_reported_motions_do_not_override_passive_or_stand():
    reported = frozenset({"passive", "balance_stand"})
    assert compute_abstract_state("passive", False, False, reported_motions=reported) == "PASSIVE"
    assert compute_abstract_state("balance_stand", False, False, reported_motions=reported) == "STAND"


# --- mission_active: AUTO_MISSION whatever the posture (2026-10-30) -----------

_MISSION_POSTURES = [
    "balance_stand", "stand_down", "ready", "walk", "wheel_loco",
    "wave", "groove", "line_walk", "walk_velocity_seq",
]


@pytest.mark.parametrize("sdk_state", _MISSION_POSTURES)
@pytest.mark.parametrize("avoidance", [True, False])
def test_a_running_mission_is_auto_mission_in_every_posture(sdk_state, avoidance):
    assert compute_abstract_state(
        sdk_state, estop_active=False, obstacle_avoidance_enabled=avoidance, mission_active=True,
    ) == "AUTO_MISSION"


def test_without_a_running_mission_postures_read_as_before():
    expect = {
        "balance_stand": "STAND", "stand_down": "PASSIVE", "ready": "PASSIVE",
        "walk": "ASSISTED", "wave": "ASSISTED",
    }
    for sdk_state, want in expect.items():
        assert compute_abstract_state(
            sdk_state, estop_active=False, obstacle_avoidance_enabled=True, mission_active=False,
        ) == want


def test_estop_beats_a_running_mission():
    assert compute_abstract_state(
        "walk", estop_active=True, obstacle_avoidance_enabled=False, mission_active=True,
    ) == "E_STOP"


def test_the_robots_own_estop_state_is_passive_even_in_a_mission():
    # `passive` is the robot's own E-Stop and ends the run.
    assert compute_abstract_state(
        "passive", estop_active=False, obstacle_avoidance_enabled=False, mission_active=True,
    ) == "PASSIVE"


def test_an_unrecognised_state_is_still_fault_in_a_mission():
    assert compute_abstract_state(
        "some-future-sdk-state", estop_active=False, obstacle_avoidance_enabled=False,
        mission_active=True,
    ) == "FAULT"


def test_fault_states_beat_a_running_mission(monkeypatch):
    import state_machine
    monkeypatch.setattr(state_machine, "FAULT_SDK_STATES", {"broken"})
    assert state_machine.compute_abstract_state(
        "broken", estop_active=False, obstacle_avoidance_enabled=False, mission_active=True,
    ) == "FAULT"


@pytest.mark.parametrize("phase,want", [("returning", "RETURNING"), ("docking", "DOCKING")])
def test_return_and_dock_phases_keep_their_handling(phase, want):
    assert compute_abstract_state(
        "walk", estop_active=False, obstacle_avoidance_enabled=False,
        mission_active=True, mission_phase=phase,
    ) == want


# --- stand_up (2026-11-24) ---------------------------------------------------
# The robot reports `stand_up` while it gets up: between stand_down and walk on
# every SET_GAIT flying_trot from walk, and on a Stand from lying. It was in no
# set, so it read FAULT for ~2.5 s and the console blocked most controls.


def test_stand_up_is_stand_not_fault():
    assert compute_abstract_state("stand_up", estop_active=False,
                                  obstacle_avoidance_enabled=True) == "STAND"
    assert is_listed_sdk_state("stand_up")


def test_stand_up_still_yields_to_estop():
    assert compute_abstract_state("stand_up", estop_active=True,
                                  obstacle_avoidance_enabled=False) == "E_STOP"


# --- DriveGait (2026-11-24) --------------------------------------------------
# Cancelling a held trot sequence to change velocity (a turn key) drops the
# robot into balance_stand for a moment. Read off the state alone, the next
# setpoint was "walk" -- the drive switched to walk and the trot stopped.


def test_drive_gait_follows_the_gait_the_robot_is_in():
    gait = DriveGait()
    assert gait.observe("walk", "quad") == "walk"
    assert gait.observe("flying_trot", "quad") == "flying_trot"
    assert gait.observe("flying_trot_velocity_seq", "quad") == "flying_trot"
    assert gait.observe("walk_velocity_seq", "quad") == "walk"


def test_drive_gait_keeps_trot_while_the_robot_stands_between_sequences():
    gait = DriveGait()
    gait.observe("flying_trot", "quad")
    for between in ("balance_stand", "stand_up", "wave", "some-future-state", None):
        assert gait.observe(between, "quad") == "flying_trot", between
    assert gait.current("quad") == "flying_trot"


def test_drive_gait_forgets_trot_once_the_robot_lies_down():
    for lying in ("stand_down", "ready", "passive"):
        gait = DriveGait()
        gait.observe("flying_trot", "quad")
        assert gait.observe(lying, "quad") == "walk", lying
        assert gait.observe("balance_stand", "quad") == "walk", lying


def test_drive_gait_defaults_to_the_types_gait():
    assert DriveGait().current("quad") == "walk"
    assert DriveGait().current(None) == "walk"
    assert DriveGait().observe("stand_down", "wheel") == "wheel_loco"
    assert DriveGait().observe("wheel_loco", "wheel") == "wheel_loco"


def test_drive_gait_never_offers_a_gait_the_type_lacks():
    gait = DriveGait()
    gait.observe("flying_trot", "quad")
    assert gait.current("wheel") == "wheel_loco"


def test_drive_gait_remembers_rl_through_a_stand_and_reports_it():
    gait = DriveGait()
    assert gait.observe("rl", "quad") == "rl"
    assert gait.observe("balance_stand", "quad") == "rl"
    assert gait.observe("walk", "quad") == "walk"
    assert gait_for_sdk_state("rl", "quad") == "rl"
    assert gait_for_sdk_state("rl", "wheel") == "wheel_loco"
