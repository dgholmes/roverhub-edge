import pytest

from sim_robot_client import SimulatedRobotClient
from teleop import (
    GAIT_VELOCITY_LIMITS,
    KeyState,
    MouseBalanceAccumulator,
    RollingHorizonDriver,
    TeleopController,
    compute_velocity,
)


# ---------------------------------------------------------------------------
# RollingHorizonDriver
#
# The measured fix (see the class docstring and docs/03-sdk-integration.md
# §10.6): RPC boundaries cost a settle, step boundaries inside one sequence are
# free. So the driver must issue an RPC ONLY when the velocity changes or the
# horizon nears expiry. These pin exactly that.
# ---------------------------------------------------------------------------


def _driver(**kwargs):
    client = SimulatedRobotClient(verbose=False)
    kwargs.setdefault("horizon_seconds", 4.0)
    kwargs.setdefault("step_seconds", 0.25)
    return RollingHorizonDriver(client, "walk", **kwargs), client


def test_driver_issues_one_rpc_for_a_new_velocity():
    driver, _ = _driver()
    assert driver.set_velocity((0.8, 0.0, 0.0)) is True
    assert driver.rpc_count == 1


def test_driver_does_not_reissue_an_unchanged_velocity():
    """THE fix. The old loop re-issued every 0.25s and paid a settle each time;
    holding a key must now cost exactly one RPC no matter how often it ticks.
    """
    driver, _ = _driver()
    driver.set_velocity((0.8, 0.0, 0.0))
    for _ in range(50):
        assert driver.set_velocity((0.8, 0.0, 0.0)) is False
    assert driver.rpc_count == 1


def test_driver_reissues_and_cancels_on_a_changed_velocity():
    driver, _ = _driver()
    driver.set_velocity((0.8, 0.0, 0.0))
    first = driver._call
    assert driver.set_velocity((0.0, 0.8, 0.0)) is True
    assert driver.rpc_count == 2
    assert first.cancelled is True  # a second request does not preempt (exp F)


def test_driver_release_cancels_and_commands_a_braking_ramp():
    """Cancelling alone stops us commanding motion but leaves the robot to coast
    to rest, which reads as "it keeps going after I release". The stop is
    commanded instead.
    """
    driver, _ = _driver(brake_seconds=0.5)
    driver.set_velocity((0.8, 0.0, 0.0))
    call = driver._call

    assert driver.set_velocity((0.0, 0.0, 0.0)) is True
    assert call.cancelled is True
    assert driver.rpc_count == 2

    brake = _steps(driver._call.vel_string)
    speeds = [s[0] for s in brake]
    assert speeds == sorted(speeds, reverse=True)
    assert speeds[-1] == pytest.approx(0.0)


def test_driver_release_without_braking_just_cancels():
    driver, _ = _driver(brake_seconds=0.0)
    driver.set_velocity((0.8, 0.0, 0.0))
    call = driver._call
    assert driver.set_velocity((0.0, 0.0, 0.0)) is False
    assert call.cancelled is True
    assert driver._call is None
    assert driver.rpc_count == 1


def test_driver_does_not_brake_when_it_was_already_stopped():
    driver, _ = _driver(brake_seconds=0.5)
    assert driver.set_velocity((0.0, 0.0, 0.0)) is False
    assert driver.rpc_count == 0


def test_driver_top_up_is_a_noop_well_before_expiry():
    driver, _ = _driver(horizon_seconds=4.0)
    driver.set_velocity((0.8, 0.0, 0.0))
    assert driver.top_up() is False
    assert driver.rpc_count == 1


def test_driver_top_up_reissues_near_expiry():
    driver, _ = _driver(horizon_seconds=4.0)
    driver.set_velocity((0.8, 0.0, 0.0))
    driver._expires_at = 0.0  # pretend the horizon has run out
    assert driver.top_up() is True
    assert driver.rpc_count == 2


def test_driver_top_up_does_nothing_when_idle():
    driver, _ = _driver()
    assert driver.top_up() is False
    assert driver.rpc_count == 0


def _steps(vel_string):
    """Parse a velocity string back into (vx, vy, vz, dur) tuples."""
    return [
        tuple(float(f) for f in chunk.split(","))
        for chunk in vel_string.split(";")
        if chunk
    ]


def test_driver_packs_the_horizon_into_one_multistep_sequence():
    """One RPC carrying many steps is the whole mechanism: 4s live at 0.25s is
    16 steps, plus the failsafe tail."""
    driver, _ = _driver(horizon_seconds=4.0, step_seconds=0.25, failsafe_tail_seconds=1.0)
    steps = driver._drive_steps((0.8, 0.0, 0.0), ramp_in=False)
    assert len(steps) == 16 + 4
    assert steps[0] == (0.8, 0.0, 0.0)
    assert all(s[0] == pytest.approx(0.8) for s in steps[:16])


def test_driver_appends_a_tail_that_decays_to_a_standstill():
    """The tail is the dead-man's switch: nothing cancels an in-flight sequence
    if this process dies, so the motion itself must run down to zero.
    """
    driver, _ = _driver(horizon_seconds=4.0, step_seconds=0.25, failsafe_tail_seconds=1.0)
    tail = driver._drive_steps((0.8, 0.0, 0.0), ramp_in=False)[16:]

    assert len(tail) == 4
    speeds = [s[0] for s in tail]
    assert speeds == sorted(speeds, reverse=True)  # monotonically decreasing
    assert speeds[-1] == pytest.approx(0.0)  # ends stopped, not merely slow


def test_driver_tail_decays_every_commanded_axis():
    driver, _ = _driver(horizon_seconds=1.0, step_seconds=0.25, failsafe_tail_seconds=1.0)
    tail = driver._drive_steps((0.4, -0.3, 0.6), ramp_in=False)[4:]
    assert tail[-1] == (pytest.approx(0.0), pytest.approx(0.0), pytest.approx(0.0))


def test_driver_tail_can_be_disabled():
    driver, _ = _driver(horizon_seconds=1.0, step_seconds=0.25, failsafe_tail_seconds=0.0)
    steps = driver._drive_steps((0.8, 0.0, 0.0), ramp_in=False)
    assert len(steps) == 4
    assert all(s[0] == pytest.approx(0.8) for s in steps)


def test_driver_ramps_in_from_a_standstill():
    """Commanding full velocity against a stationary robot makes it lurch: it
    shoves out a step, the balance controller catches up, then the gait settles.
    Reported as "it nudges before going into full move".
    """
    driver, _ = _driver(horizon_seconds=1.0, step_seconds=0.25, launch_ramp_seconds=0.5)
    steps = driver._drive_steps((0.8, 0.0, 0.0), ramp_in=True)

    ramp = steps[:2]
    speeds = [s[0] for s in ramp]
    assert speeds == sorted(speeds)  # increasing
    assert all(0.0 < s < 0.8 for s in speeds)  # never zero, never full
    assert steps[2][0] == pytest.approx(0.8)  # then full velocity


def test_driver_does_not_ramp_in_on_a_course_change():
    """The robot is already moving; ramping would command a slow-down nobody
    asked for."""
    driver, _ = _driver(launch_ramp_seconds=0.5)
    driver.set_velocity((0.8, 0.0, 0.0))
    driver.set_velocity((0.0, 0.8, 0.0))
    assert _steps(driver._call.vel_string)[0][1] == pytest.approx(0.8)


def test_driver_ramp_applies_on_the_first_press_via_set_velocity():
    driver, _ = _driver(launch_ramp_seconds=0.5, step_seconds=0.25)
    driver.set_velocity((0.8, 0.0, 0.0))
    first = _steps(driver._call.vel_string)[0]
    assert first[0] < 0.8


def test_driver_top_up_never_ramps():
    """A top-up mid-hold must not dip the speed the operator is holding."""
    driver, _ = _driver(horizon_seconds=4.0, launch_ramp_seconds=0.5)
    driver.set_velocity((0.8, 0.0, 0.0))
    import time as _time

    driver._expires_at = _time.monotonic()
    driver.top_up()
    assert _steps(driver._call.vel_string)[0][0] == pytest.approx(0.8)


def test_driver_tops_up_before_reaching_the_tail():
    """Top-up must fire while still at commanded velocity — if it waited until
    the tail began, a sustained hold would visibly slow down every horizon.
    """
    driver, _ = _driver(horizon_seconds=4.0, step_seconds=0.25)
    driver.set_velocity((0.8, 0.0, 0.0))
    # _expires_at marks the START of the tail, not the end of the sequence.
    import time as _time

    assert driver._expires_at > _time.monotonic()
    driver._expires_at = _time.monotonic() + driver.step_seconds  # inside the margin
    assert driver.top_up() is True


def test_driver_stop_cancels_in_flight_motion():
    driver, _ = _driver()
    driver.set_velocity((0.8, 0.0, 0.0))
    call = driver._call
    driver.stop()
    assert call.cancelled is True
    assert driver._call is None


def test_compute_velocity_forward_walk():
    assert compute_velocity(frozenset({"w"}), "walk") == (0.8, 0.0, 0.0)


def test_compute_velocity_backward_walk():
    assert compute_velocity(frozenset({"s"}), "walk") == (-0.8, 0.0, 0.0)


def test_compute_velocity_backward_blocked_on_flying_trot():
    # docs/03-sdk-integration.md §4.5: flying_trot vx is 0-0.8 only, no backward
    assert compute_velocity(frozenset({"s"}), "flying_trot") == (0.0, 0.0, 0.0)


def test_compute_velocity_strafe_left_is_positive_vy():
    assert compute_velocity(frozenset({"a"}), "walk") == (0.0, 0.8, 0.0)


def test_compute_velocity_strafe_right_is_negative_vy():
    assert compute_velocity(frozenset({"d"}), "walk") == (0.0, -0.8, 0.0)


def test_compute_velocity_turn_left_is_positive_vz():
    assert compute_velocity(frozenset({"q"}), "walk") == (0.0, 0.0, 0.8)


def test_compute_velocity_turn_right_is_negative_vz():
    assert compute_velocity(frozenset({"e"}), "walk") == (0.0, 0.0, -0.8)


def test_compute_velocity_no_keys_is_zero():
    assert compute_velocity(frozenset(), "walk") == (0.0, 0.0, 0.0)


def test_compute_velocity_yaw_coupling_adds_forward_creep():
    # Turning without W/S injects a forward creep = coupling * max vx.
    vx, vy, vz = compute_velocity(frozenset({"q"}), "walk", 0.3)
    assert vx == pytest.approx(0.24)  # 0.3 * 0.8
    assert vy == 0.0
    assert vz == pytest.approx(0.8)


def test_compute_velocity_yaw_coupling_zero_is_pure_in_place_yaw():
    assert compute_velocity(frozenset({"q"}), "walk", 0.0) == (0.0, 0.0, 0.8)


def test_compute_velocity_yaw_coupling_yields_to_explicit_forward():
    # An explicit W overrides the coupling creep entirely.
    vx, vy, vz = compute_velocity(frozenset({"q", "w"}), "walk", 0.3)
    assert vx == pytest.approx(0.8)
    assert vz == pytest.approx(0.8)


def test_compute_velocity_yaw_coupling_not_applied_without_turn():
    # No yaw key -> no creep regardless of coupling.
    assert compute_velocity(frozenset({"a"}), "walk", 0.3) == (0.0, 0.8, 0.0)


def test_compute_velocity_opposite_keys_cancel():
    assert compute_velocity(frozenset({"w", "s"}), "walk") == (0.0, 0.0, 0.0)


def test_compute_velocity_respects_wheel_loco_limits():
    vx, vy, vz = compute_velocity(frozenset({"w", "a", "q"}), "wheel_loco")
    assert vx == pytest.approx(0.8)
    assert vy == pytest.approx(0.3)
    assert vz == pytest.approx(0.4)


def test_gait_velocity_limits_has_all_three_gaits():
    assert set(GAIT_VELOCITY_LIMITS.keys()) == {"walk", "flying_trot", "wheel_loco"}


def test_key_state_press_and_release():
    ks = KeyState()
    ks.press("w")
    ks.press("a")
    assert ks.snapshot() == frozenset({"w", "a"})
    ks.release("w")
    assert ks.snapshot() == frozenset({"a"})


def test_key_state_ignores_non_movement_keys():
    ks = KeyState()
    ks.press("z")
    assert ks.snapshot() == frozenset()


def test_mouse_accumulator_deadzone():
    acc = MouseBalanceAccumulator()
    acc.add_delta(1, 1)
    assert acc.flush() is None


def test_mouse_accumulator_flush_resets():
    acc = MouseBalanceAccumulator()
    acc.add_delta(50, 0)
    result = acc.flush()
    assert result is not None
    yaw_deg, pitch_deg = result
    assert yaw_deg > 0
    assert pitch_deg == 0
    acc.add_delta(1, 1)
    assert acc.flush() is None  # accumulator was reset by the previous flush


def test_teleop_controller_tick_walk_calls_velocity_sequence():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    vx, vy, vz = controller.tick_walk()
    assert vx == pytest.approx(0.8)
    assert client.get_current_state_name() in ("walk", "flying_trot")


def test_teleop_controller_tick_walk_issues_no_speed_ratio_rpcs():
    """A walk tick must be exactly one ExecuteSequence and nothing else.

    Passing speed_ratio= to velocity_sequence makes the SDK call SetSpeedRatio
    immediately before execute() and again in a finally immediately after
    (vendor robot_client.py velocity_sequence) — two synchronous round trips per
    tick, one of which lands squarely in the gap between motion segments, all to
    set the ratio to the value it already had. The ratio is set once on mode
    entry and by adjust_speed() instead.
    """

    class SpyClient(SimulatedRobotClient):
        def __init__(self):
            super().__init__(verbose=False)
            self.speed_ratio_calls = 0

        def set_speed_ratio(self, ratio):
            self.speed_ratio_calls += 1
            return super().set_speed_ratio(ratio)

    client = SpyClient()
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    baseline = client.speed_ratio_calls

    controller.key_state.press("w")
    controller.tick_walk()
    controller.tick_walk()

    assert client.speed_ratio_calls == baseline


def test_yaw_alone_turns_in_place_by_default():
    """Q/E with no W/S must be pure yaw. The old default injected 30% forward
    velocity to work around in-place yaw twisting without stepping -- a symptom
    of the per-tick loop restarting the gait 4x/second, not of the robot being
    unable to turn on the spot. It surfaced as "yaw moves the robot forward
    instead of in place".
    """
    from teleop import DEFAULT_YAW_FORWARD_COUPLING

    assert DEFAULT_YAW_FORWARD_COUPLING == 0.0

    vx, vy, vz = compute_velocity(
        frozenset({"q"}), "walk", yaw_forward_coupling=DEFAULT_YAW_FORWARD_COUPLING
    )
    assert vx == 0.0
    assert vy == 0.0
    assert vz > 0.0


def test_yaw_forward_coupling_still_works_when_asked_for():
    """Kept configurable in case a unit really will not step-turn on the spot."""
    vx, _vy, vz = compute_velocity(frozenset({"q"}), "walk", yaw_forward_coupling=0.3)
    assert vx == pytest.approx(0.8 * 0.3)
    assert vz > 0.0


def test_explicit_forward_key_still_wins_over_coupling():
    vx, _vy, vz = compute_velocity(frozenset({"q", "w"}), "walk", yaw_forward_coupling=0.3)
    assert vx == pytest.approx(0.8)
    assert vz > 0.0


def test_emergency_stop_cuts_motion_without_a_braking_ramp():
    """E-Stop must not ramp. A brake ramp keeps the robot moving after an
    explicit stop request, which is exactly what a stop must not do -- unlike an
    ordinary key release, which does ramp.
    """
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client, tick_seconds=0.1, brake_seconds=0.5)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    controller.tick_walk()
    rpcs_before = controller.driver.rpc_count

    controller.emergency_stop()
    assert controller.driver.rpc_count == rpcs_before  # no ramp sequence issued
    assert controller.driver._call is None


def test_emergency_stop_cancels_the_horizon_before_going_passive():
    """A horizon carries seconds of committed motion. Space must cancel it, or
    the robot drives on against an explicit stop.
    """
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    controller.tick_walk()
    call = controller.driver._call
    assert call is not None

    controller.emergency_stop()
    assert call.cancelled is True
    assert client.get_current_state_name() == "passive"


def test_entering_posture_mode_cancels_the_horizon():
    """Otherwise the robot keeps driving underneath the posture gestures until
    the horizon expires."""
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    controller.tick_walk()
    call = controller.driver._call

    controller.enter_posture_mode()
    assert call.cancelled is True


def test_cycle_gait_drops_the_sequence_from_the_old_gait():
    """The in-flight sequence belongs to the previous gait's motion id."""
    client = SimulatedRobotClient(robot_type="quad", verbose=False)
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    controller.tick_walk()
    call = controller.driver._call

    controller.cycle_gait()
    assert call.cancelled is True
    assert controller.driver.gait == controller.gait == "flying_trot"


def test_holding_a_key_across_many_ticks_costs_one_rpc():
    """End-to-end version of the fix: the old loop issued one RPC per tick and
    settled on each; 40 ticks of a held key must now cost a single RPC."""
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client, tick_seconds=0.25, horizon_seconds=4.0)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    for _ in range(40):
        controller.tick_walk()
    assert controller.driver.rpc_count == 1


def test_releasing_all_keys_stops_commanding():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    controller.key_state.press("w")
    controller.tick_walk()
    call = controller.driver._call

    controller.key_state.release("w")
    assert controller.tick_walk() == (0.0, 0.0, 0.0)
    assert call.cancelled is True


def test_teleop_controller_cycle_gait_quad():
    client = SimulatedRobotClient(robot_type="quad", verbose=False)
    controller = TeleopController(client)
    assert controller.gait == "walk"
    assert controller.cycle_gait() == "flying_trot"
    assert controller.cycle_gait() == "walk"


def test_teleop_controller_cycle_gait_wheel_is_single_option():
    client = SimulatedRobotClient(robot_type="wheel", verbose=False)
    controller = TeleopController(client)
    assert controller.gait == "wheel_loco"
    assert controller.cycle_gait() == "wheel_loco"


def test_teleop_controller_toggle_mode_enters_posture():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    controller.enter_walk_mode()
    assert controller.toggle_mode() == "POSTURE"
    assert client.get_current_state_name() == "balance_stand"


def test_teleop_controller_toggle_mode_back_to_walk():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    controller.enter_walk_mode()
    controller.toggle_mode()  # -> POSTURE
    assert controller.toggle_mode() == "WALK"
    assert client.get_current_state_name() == controller.gait


def test_teleop_controller_emergency_stop_sets_passive():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    controller.emergency_stop()
    assert client.get_current_state_name() == "passive"


def test_teleop_controller_adjust_speed():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    new_speed = controller.adjust_speed(20)
    assert new_speed == 70  # sim default speed_ratio is 50


def test_teleop_controller_toggle_obstacle_avoidance():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    assert controller.toggle_obstacle_avoidance() is False
    assert controller.toggle_obstacle_avoidance() is True


def test_teleop_controller_tick_posture_calls_balance():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    controller.enter_posture_mode()
    result = controller.tick_posture(dx=50, dy=0)
    assert result is not None
    state = client.get_state()
    assert state.robot_state.ori_body[2] != 0.0  # yaw was nudged


def test_teleop_controller_tick_posture_below_deadzone_returns_none():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    controller.enter_posture_mode()
    result = controller.tick_posture(dx=1, dy=1)
    assert result is None


def test_teleop_controller_adjust_height():
    client = SimulatedRobotClient(verbose=False)
    controller = TeleopController(client)
    controller.enter_posture_mode()
    controller.adjust_height(-0.05)
    state = client.get_state()
    assert state.robot_state.ori_body is not None  # height isn't tracked in ori_body; call must not raise


def test_teleop_controller_enter_walk_mode_skips_balance_stand_on_wheel():
    client = SimulatedRobotClient(robot_type="wheel", verbose=False)

    def _fail(*a, **kw):
        raise AssertionError("balance_stand must not be called for wheel robots")

    client.balance_stand = _fail
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    assert client.get_current_state_name() == "wheel_loco"


def test_teleop_controller_posture_mode_unavailable_on_wheel():
    client = SimulatedRobotClient(robot_type="wheel", verbose=False)

    def _fail(*a, **kw):
        raise AssertionError("balance_stand must not be called for wheel robots")

    client.balance_stand = _fail
    controller = TeleopController(client, tick_seconds=0.1)
    controller.enter_walk_mode()
    assert controller.toggle_mode() == "WALK"
