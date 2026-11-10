import asyncio

import pytest

from command_sender import CommandSender, expected_duration_s
from dobot_adapter import SdkExecutionError
from safety_manager import SafetyManager
from shared.schemas.commands import Command


class _StubAdapter:
    # Down but energised. The stub used to start in `passive`, which since
    # 2026-10-26 refuses every transition (safety_manager.PASSIVE_LOCKED_COMMAND_TYPES).
    def __init__(self, sdk_state="stand_down", raise_on_get_state=False):
        self._sdk_state = sdk_state
        self._raise_on_get_state = raise_on_get_state
        self.set_state_calls = []
        self.obstacle_avoidance_calls = []
        self.robot_type = "quad"
        self.change_mode_called = False
        self.set_speed_ratio_calls = []
        self.velocity_sequence_calls = []
        self.line_walk_calls = []
        self.rotate_calls = []
        self.circle_calls = []
        self.balance_axis_calls = []
        self.balance_neutral_called = False
        self.balance_sequence_calls = []
        self.dynamic_pose_calls = []
        self.static_pose_calls = []
        self.set_led_calls = []
        self.speak_pcm_calls = []
        self.speak_volumes = []
        self.stop_speaking_calls = 0
        # Mirrors DobotAdapter's in-flight motion registry (audit F3).
        self.motion_epoch = 0
        self.cancel_motions_calls = []
        # Every adapter call in order, so tests can assert cancel-before-state.
        self.call_log = []

    async def cancel_motions(self, reason):
        self.motion_epoch += 1
        self.cancel_motions_calls.append(reason)
        self.call_log.append(("cancel_motions", reason))
        return 0

    async def get_sdk_state(self):
        if self._raise_on_get_state:
            raise RuntimeError("not connected")
        return self._sdk_state

    async def set_state(self, target):
        self.call_log.append(("set_state", target))
        self.set_state_calls.append(target)

    # True: the robot answers a bounded transition. False: it never does, as
    # `passive -> ready` on the firmware our robots run since 2026-10-16.
    try_set_state_answers = True

    async def try_set_state(self, target, timeout_s):
        self.call_log.append(("try_set_state", target))
        if not self.try_set_state_answers:
            return False
        self.set_state_calls.append(target)
        return True
        self._sdk_state = target

    async def enable_obstacle_avoidance(self, enabled):
        self.obstacle_avoidance_calls.append(enabled)

    async def get_robot_config(self):
        return self.robot_type

    async def change_mode(self):
        self.change_mode_called = True

    async def set_speed_ratio(self, ratio):
        self.set_speed_ratio_calls.append(ratio)

    async def send_velocity_sequence(self, steps, gait, speed_ratio):
        self.velocity_sequence_calls.append((steps, gait, speed_ratio))

    async def line_walk(self, direction, distance):
        self.line_walk_calls.append((direction, distance))

    async def rotate(self, direction, angle):
        self.rotate_calls.append((direction, angle))

    async def circle(self, direction, turns):
        self.circle_calls.append((direction, turns))

    async def balance_axis(self, axis, value, duration, mode):
        self.balance_axis_calls.append((axis, value, duration, mode))

    async def balance_neutral(self):
        self.balance_neutral_called = True

    async def balance_sequence(self, steps):
        self.balance_sequence_calls.append(steps)

    async def dynamic_pose(self, duration, roll_deg, pitch_deg, yaw_deg, height_m):
        self.dynamic_pose_calls.append((duration, roll_deg, pitch_deg, yaw_deg, height_m))

    async def static_pose(self, duration, roll_deg, pitch_deg, yaw_deg, height_m):
        self.static_pose_calls.append((duration, roll_deg, pitch_deg, yaw_deg, height_m))

    async def set_led(self, pattern):
        self.set_led_calls.append(pattern)

    async def stop_speaking(self):
        self.stop_speaking_calls += 1
        return True

    def set_speak_volume(self, volume):
        self.speak_volumes.append(volume)

    async def speak_pcm(self, pcm, volume=1.0):
        self.speak_pcm_calls.append(pcm)
        self.speak_volumes.append(volume)
        return 1


def _command(command_type, params=None):
    return Command(
        command_id="cmd-1", robot_id="robot-dev-01", type=command_type,
        label=command_type, params=params, initiated_by="operator-1",
    )


@pytest.mark.asyncio
async def test_estop_command_completes_and_sets_estop_state(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("ESTOP"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["emergency"]
    assert safety.estop_active is True


@pytest.mark.asyncio
async def test_reset_estop_from_an_upright_state_releases_without_moving(make_config):
    """Release is available from any state; it only moves a robot that is down."""
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RESET_ESTOP"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == []
    assert safety.estop_active is False


@pytest.mark.asyncio
async def test_reset_estop_succeeds_from_ready(make_config):
    """2026-10-22: E-Stop pressed while the robot was unreachable never reached
    it, and it came back in `ready`. Release refused anything but `passive`, and
    nothing else is allowed under the latch, so the robot was locked out."""
    acks = []
    adapter = _StubAdapter(sdk_state="ready")
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RESET_ESTOP"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == []  # released, and left lying down
    assert safety.estop_active is False


@pytest.mark.asyncio
async def test_reset_estop_from_passive_reasserts_passive_then_stops_at_ready(make_config):
    """Re-assert `passive` first: that is what clears the robot's own E-Stop
    lock (2026-10-28, 3/3 on rover-pi). Then `ready`, and no further: Release
    never stands the robot up (operator's call, 2026-10-28)."""
    acks = []
    adapter = _StubAdapter(sdk_state="passive")
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RESET_ESTOP"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.call_log == [("try_set_state", "passive"), ("try_set_state", "ready")]
    assert safety.estop_active is False


@pytest.mark.asyncio
async def test_reset_estop_from_passive_fails_fast_when_the_robot_never_wakes(make_config):
    """2026-10-26: on current firmware `ready` from `passive` is accepted and
    never reached. Release must clear the latch anyway, give up quickly, and
    say what to do -- never stand the robot up blind or hang."""
    acks = []
    adapter = _StubAdapter(sdk_state="passive")
    adapter.try_set_state_answers = False
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RESET_ESTOP"))

    assert acks[-1].current_stage == "execution_failed"
    assert "remote" in acks[-1].failure_reason
    assert adapter.set_state_calls == []
    assert safety.estop_active is False


@pytest.mark.asyncio
async def test_wheel_reset_estop_from_passive_stops_at_ready(make_config):
    adapter, safety, sender = _wheel_sender(make_config, sdk_state="passive")
    safety.trigger_estop()

    await sender.handle_command(_command("RESET_ESTOP"))

    assert adapter.call_log == [("try_set_state", "passive"), ("try_set_state", "ready")]
    assert safety.estop_active is False


@pytest.mark.asyncio
async def test_set_obstacle_avoidance_toggles_adapter(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="balance_stand")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("SET_OBSTACLE_AVOIDANCE", params={"enabled": False}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.obstacle_avoidance_calls == [False]


@pytest.mark.asyncio
async def test_take_control_transitions_quad_through_balance_stand_to_walk(make_config):
    """Regression test: TAKE_CONTROL used to be a no-op ("backend-only
    concept -- no SDK call"), so the robot stayed at balance_stand even
    though abstract_state flipped to MANUAL/ASSISTED -- every subsequent
    VELOCITY_SEQUENCE drive burst had nothing to move from. Runs the SDK's
    own documented warm-up chain (balance_stand() then walk(), high_level.md
    E9) rather than assuming the robot is already standing -- commandPolicy.ts
    now allows TAKE_CONTROL from PASSIVE (stand_down) too, not just STAND, so
    the operator doesn't have to separately click Stand first."""
    acks = []
    adapter = _StubAdapter(sdk_state="balance_stand")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["balance_stand", "walk"]


@pytest.mark.asyncio
async def test_take_control_transitions_quad_from_stand_down(make_config):
    """The whole point of the two-step chain: starting from stand_down
    (PASSIVE) must reach walk without the operator clicking Stand first."""
    acks = []
    adapter = _StubAdapter(sdk_state="stand_down")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["balance_stand", "walk"]


@pytest.mark.asyncio
async def test_take_control_from_passive_is_refused_at_once(make_config):
    """The chain used to start with `ready` when the robot was in `passive`.
    That step hung every time (2026-10-26): the SDK cannot leave `passive`.
    Refusing up front, with a code, beats a 30 s silence and a leaked thread."""
    acks = []
    adapter = _StubAdapter(sdk_state="passive")
    adapter.robot_type = "wheel"
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_ROBOT_IN_PASSIVE"
    assert adapter.set_state_calls == []
    assert safety.control_owner is None


@pytest.mark.asyncio
async def test_take_control_from_stand_down_goes_straight_to_wheel_loco(make_config):
    """No redundant lie-down: `ready` is only for re-energising from passive.
    The vendor's e3_auto_state_switch.py calls set_target_state() directly from
    whatever state the robot is in, so a direct jump is supported."""
    acks = []
    adapter = _StubAdapter(sdk_state="stand_down")
    adapter.robot_type = "wheel"
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert adapter.set_state_calls == ["wheel_loco"]


@pytest.mark.asyncio
async def test_set_state_passive_is_refused(make_config):
    """Only ESTOP may put the robot into `passive`; a posture button must not."""
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("SET_STATE", {"state": "passive"}))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_PASSIVE_IS_ESTOP"
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_release_control_from_passive_releases_without_moving(make_config):
    """Nobody may be left holding a robot that cannot be moved over the SDK."""
    acks = []
    adapter = _StubAdapter(sdk_state="passive")
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RELEASE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == []
    assert safety.control_owner is None


@pytest.mark.asyncio
async def test_take_control_completes_even_if_sdk_state_query_fails(make_config):
    """TAKE_CONTROL's walk transition depends only on robot_type, not
    sdk_state -- it must still succeed if get_sdk_state() itself fails."""
    acks = []
    adapter = _StubAdapter(raise_on_get_state=True)
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["balance_stand", "walk"]


@pytest.mark.asyncio
async def test_release_control_transitions_back_to_balance_stand(make_config):
    """Regression test: RELEASE_CONTROL used to be a no-op, so sdk_state
    stayed "walk" forever -- state_machine.compute_abstract_state derives
    abstract_state purely from sdk_state, so the frontend's abstract_state
    never left MANUAL/ASSISTED, ManualControlOverlay never unmounted, and
    its auto-release timer kept re-firing RELEASE_CONTROL every timeout
    period forever (observed live as a growing stack of stuck "Release
    Control (auto-timeout)" toasts)."""
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RELEASE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["balance_stand"]


@pytest.mark.asyncio
async def test_low_battery_rejects_and_reports_failure_reason(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="balance_stand")
    safety = SafetyManager(make_config(safety_min_battery_pct=15.0))
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 5.0)

    # CHANGE_MODE, not SET_OBSTACLE_AVOIDANCE: avoidance is a drive-home
    # command since 2026-10-30, allowed down to the 5% floor.
    await sender.handle_command(_command("CHANGE_MODE"))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_LOW_BATTERY"
    assert adapter.change_mode_called is False


@pytest.mark.asyncio
async def test_unwired_command_type_fails_cleanly_instead_of_no_op(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="balance_stand")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("PAUSE"))

    assert acks[-1].current_stage == "execution_failed"
    assert "PAUSE" in acks[-1].failure_reason
    assert adapter.set_state_calls == []
    assert adapter.obstacle_avoidance_calls == []


@pytest.mark.asyncio
async def test_set_state_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="stand_down")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("SET_STATE", params={"state": "balance_stand"}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["balance_stand"]


@pytest.mark.asyncio
async def test_set_gait_command_calls_adapter_set_state(make_config):
    """Regression test: SET_GAIT was previously excluded from
    WIRED_COMMAND_TYPES on the mistaken assumption it needed continuous
    velocity control like DRIVE. Gait names are just SDK target-state names
    (walk/flying_trot/wheel_loco/...), so it reuses set_state()."""
    acks = []
    adapter = _StubAdapter(sdk_state="balance_stand")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("SET_GAIT", params={"gait": "flying_trot"}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["flying_trot"]


@pytest.mark.asyncio
async def test_change_mode_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("CHANGE_MODE"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.change_mode_called is True


@pytest.mark.asyncio
async def test_set_speed_ratio_command_clamps_via_safety(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config(safety_max_speed_ratio=70))
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("SET_SPEED_RATIO", params={"ratio": 95}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_speed_ratio_calls == [70]


@pytest.mark.asyncio
async def test_velocity_sequence_command_calls_adapter_with_clamped_speed(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config(safety_max_speed_ratio=60))
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("VELOCITY_SEQUENCE", params={
        "steps": [[0.5, 0.0, 0.0, 0.25]], "gait": "walk", "speed_ratio": 90,
    }))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.velocity_sequence_calls == [([[0.5, 0.0, 0.0, 0.25]], "walk", 60)]


@pytest.mark.asyncio
async def test_line_walk_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("LINE_WALK", params={"direction": "forward", "distance": 1.5}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.line_walk_calls == [("forward", 1.5)]


@pytest.mark.asyncio
async def test_rotate_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("ROTATE", params={"direction": "left", "angle": 45.0}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.rotate_calls == [("left", 45.0)]


@pytest.mark.asyncio
async def test_circle_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("CIRCLE", params={"direction": "right", "turns": 2}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.circle_calls == [("right", 2)]


@pytest.mark.asyncio
async def test_balance_axis_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    adapter.robot_type = "quad"
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("BALANCE_AXIS", params={
        "axis": "pitch", "value": 10.0, "duration": 0.5, "mode": "dynamic",
    }))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.balance_axis_calls == [("pitch", 10.0, 0.5, "dynamic")]


@pytest.mark.asyncio
async def test_balance_axis_command_rejected_on_wheel_robot(make_config):
    acks = []
    adapter = _StubAdapter()
    adapter.robot_type = "wheel"
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("BALANCE_AXIS", params={
        "axis": "pitch", "value": 10.0, "duration": 0.5, "mode": "dynamic",
    }))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_UNSUPPORTED_ON_WHEEL"
    assert adapter.balance_axis_calls == []


@pytest.mark.asyncio
async def test_balance_neutral_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("BALANCE_NEUTRAL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.balance_neutral_called is True


@pytest.mark.asyncio
async def test_balance_sequence_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)
    steps = [["balance_pitch", 10.0, 0.5, "dynamic"]]

    await sender.handle_command(_command("BALANCE_SEQUENCE", params={"steps": steps}))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.balance_sequence_calls == [steps]


@pytest.mark.asyncio
async def test_dynamic_pose_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("DYNAMIC_POSE", params={
        "duration": 2.0, "roll_deg": 10.0, "pitch_deg": 5.0, "yaw_deg": 0.0, "height_m": -0.05,
    }))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.dynamic_pose_calls == [(2.0, 10.0, 5.0, 0.0, -0.05)]


@pytest.mark.asyncio
async def test_static_pose_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("STATIC_POSE", params={
        "duration": 3.0, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 5.0, "height_m": 0.0,
    }))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.static_pose_calls == [(3.0, 0.0, 0.0, 5.0, 0.0)]


@pytest.mark.asyncio
async def test_led_signal_command_calls_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("LED_SIGNAL", params={
        "name": "leg_light1", "r": 255, "g": 0, "b": 0, "brightness": 255, "priority": 0,
    }))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_led_calls == [{"name": "leg_light1", "r": 255, "g": 0, "b": 0, "brightness": 255, "priority": 0}]


@pytest.mark.asyncio
async def test_speak_fetches_the_clip_and_streams_its_pcm(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    fetched = []

    def _fetch(clip_id):
        fetched.append(clip_id)
        return b"PCMDATA"

    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        clip_fetcher=_fetch,
    )

    await sender.handle_command(_command("SPEAK", params={"clip_id": "robot-dev-02-x.pcm"}))

    assert acks[-1].current_stage == "execution_completed"
    assert fetched == ["robot-dev-02-x.pcm"]
    assert adapter.speak_pcm_calls == [b"PCMDATA"]


@pytest.mark.asyncio
async def test_speak_passes_volume_through_as_a_fraction(make_config):
    adapter = _StubAdapter()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), [].append,
        battery_percent_provider=lambda: 80.0, clip_fetcher=lambda _c: b"PCM",
    )

    await sender.handle_command(
        _command("SPEAK", params={"clip_id": "robot-dev-02-x.pcm", "volume": 40})
    )

    assert adapter.speak_volumes == [0.4]


@pytest.mark.asyncio
@pytest.mark.parametrize("given,expected", [
    (None, 1.0),        # omitted -> full volume
    (150, 1.0),         # above range -> clamped, never boosted into clipping here
    (-20, 0.0),         # negative would invert every sample
    ("loud", 1.0),      # non-numeric -> safe default rather than a crash
    (0, 0.0),
])
async def test_speak_clamps_out_of_range_volumes(make_config, given, expected):
    adapter = _StubAdapter()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), [].append,
        battery_percent_provider=lambda: 80.0, clip_fetcher=lambda _c: b"PCM",
    )
    params = {"clip_id": "robot-dev-02-x.pcm"}
    if given is not None:
        params["volume"] = given

    await sender.handle_command(_command("SPEAK", params=params))

    assert adapter.speak_volumes == [expected]


@pytest.mark.asyncio
async def test_speak_rejects_a_bare_file_path(make_config):
    """A file_path names a file on the cloud backend, which neither the bridge
    nor the robot can read. Accepting it is what made uploaded clips report
    success while playing nothing."""
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        clip_fetcher=lambda _cid: b"unused",
    )

    await sender.handle_command(_command("SPEAK", params={"file_path": "/tmp/clip.wav"}))

    assert acks[-1].current_stage == "execution_failed"
    assert adapter.speak_pcm_calls == []


@pytest.mark.asyncio
async def test_speak_fails_visibly_when_the_clip_cannot_be_fetched(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())

    def _boom(_clip_id):
        raise RuntimeError("cloud unreachable")

    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        clip_fetcher=_boom,
    )

    await sender.handle_command(_command("SPEAK", params={"clip_id": "robot-dev-02-x.pcm"}))

    assert acks[-1].current_stage == "execution_failed"
    assert adapter.speak_pcm_calls == []


# --- wheel-variant command targets (2026-08-04) -------------------------


def _wheel_sender(make_config, sdk_state="wheel_loco"):
    adapter = _StubAdapter(sdk_state=sdk_state)
    adapter.robot_type = "wheel"
    safety = SafetyManager(make_config())
    return adapter, safety, CommandSender(
        adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0,
    )


@pytest.mark.asyncio
async def test_wheel_velocity_sequence_uses_wheel_loco_gait(make_config):
    """The core drive bug: gait defaulted to "walk", which the SDK maps to
    motion walk_velocity_seq -- a motion a wheel robot does not have, so every
    drive burst failed and manual control appeared dead."""
    adapter, _, sender = _wheel_sender(make_config)

    await sender.handle_command(_command(
        "VELOCITY_SEQUENCE", params={"steps": [[0.5, 0.0, 0.0, 0.25]], "speed_ratio": 60},
    ))

    steps, gait, ratio = adapter.velocity_sequence_calls[-1]
    assert gait == "wheel_loco"


@pytest.mark.asyncio
async def test_wheel_velocity_sequence_rejects_a_walk_gait_from_the_client(make_config):
    """The edge must not relay a quad gait to a wheel robot on the frontend's
    word -- it is the sole safety authority."""
    adapter, _, sender = _wheel_sender(make_config)
    command = _command(
        "VELOCITY_SEQUENCE",
        params={"steps": [[0.5, 0.0, 0.0, 0.25]], "gait": "walk", "speed_ratio": 60},
    )

    await sender.handle_command(command)

    assert command.current_stage == "execution_failed"
    assert command.failure_reason == "REJECTED_GAIT_UNSUPPORTED"
    assert adapter.velocity_sequence_calls == []


@pytest.mark.asyncio
async def test_quad_velocity_sequence_still_defaults_to_walk(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command(
        "VELOCITY_SEQUENCE", params={"steps": [[0.5, 0.0, 0.0, 0.25]], "speed_ratio": 60},
    ))

    assert adapter.velocity_sequence_calls[-1][1] == "walk"


@pytest.mark.asyncio
async def test_wheel_release_control_targets_ready(make_config):
    """Wheel mode has no upright-idle state to return to, so releasing control
    safely lowers the robot via `ready`. balance_stand isn't a wheel state at
    all, so this previously failed outright."""
    adapter, _, sender = _wheel_sender(make_config)

    await sender.handle_command(_command("RELEASE_CONTROL"))

    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_quad_release_control_still_targets_balance_stand(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("RELEASE_CONTROL"))

    assert adapter.set_state_calls == ["balance_stand"]


@pytest.mark.asyncio
async def test_wheel_reset_estop_from_stand_down_does_not_move(make_config):
    adapter, safety, sender = _wheel_sender(make_config, sdk_state="stand_down")
    safety.trigger_estop()

    await sender.handle_command(_command("RESET_ESTOP"))

    assert adapter.set_state_calls == []
    assert safety.estop_active is False


@pytest.mark.asyncio
async def test_wheel_set_state_rejects_a_quad_only_state(make_config):
    adapter, _, sender = _wheel_sender(make_config)
    command = _command("SET_STATE", params={"state": "balance_stand"})

    await sender.handle_command(command)

    assert command.current_stage == "execution_failed"
    assert command.failure_reason == "REJECTED_STATE_UNSUPPORTED"
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_wheel_set_state_allows_wheel_only_motions(make_config):
    adapter, _, sender = _wheel_sender(make_config)

    for motion in ("drift", "climb", "handstand"):
        await sender.handle_command(_command("SET_STATE", params={"state": motion}))

    assert adapter.set_state_calls == ["drift", "climb", "handstand"]


@pytest.mark.asyncio
async def test_wheel_set_gait_uses_the_resolved_gait(make_config):
    adapter, _, sender = _wheel_sender(make_config)

    await sender.handle_command(_command("SET_GAIT", params={"gait": "wheel_loco"}))

    assert adapter.set_state_calls == ["wheel_loco"]


@pytest.mark.asyncio
async def test_wheel_set_gait_rejects_a_quad_gait(make_config):
    adapter, _, sender = _wheel_sender(make_config)
    command = _command("SET_GAIT", params={"gait": "flying_trot"})

    await sender.handle_command(command)

    assert command.current_stage == "execution_failed"
    assert command.failure_reason == "REJECTED_GAIT_UNSUPPORTED"
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
async def test_stop_speak_reaches_the_adapter(make_config):
    acks = []
    adapter = _StubAdapter()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command("STOP_SPEAK"))

    assert adapter.stop_speaking_calls == 1
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_set_speak_volume_reaches_the_adapter_even_on_a_flat_battery(make_config):
    """Turning a playing clip down is as safe as stopping it, so it is gated by
    nothing either."""
    acks = []
    adapter = _StubAdapter()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 0.0,
    )

    await sender.handle_command(_command("SET_SPEAK_VOLUME", params={"volume": 140}))

    assert adapter.speak_volumes == [1.0]
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_stop_speak_is_allowed_on_a_flat_battery(make_config):
    """Silencing the robot must never be refused. Gating it behind the battery
    threshold would block stopping a blaring announcement exactly when things
    have gone wrong."""
    acks = []
    adapter = _StubAdapter()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 0.0,
    )

    await sender.handle_command(_command("STOP_SPEAK"))

    assert adapter.stop_speaking_calls == 1
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_stop_speak_is_allowed_while_estopped(make_config):
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command("STOP_SPEAK"))

    assert adapter.stop_speaking_calls == 1


# --- command timeout (2026-08-12 audit F4) ------------------------------------


class _HangingAdapter(_StubAdapter):
    """An adapter whose motion call never returns, standing in for the real
    failure mode: `execute()` blocks until the robot reports the sequence
    finished, so a robot that stops answering mid-motion hangs the command
    forever."""

    async def line_walk(self, direction, distance):
        await asyncio.sleep(3600)


@pytest.mark.asyncio
async def test_command_that_outlives_its_timeout_is_stamped_timed_out(make_config):
    acks = []
    adapter = _HangingAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        cmd_timeout_s=0.05,
    )

    await sender.handle_command(_command("LINE_WALK", params={"direction": "forward", "distance": 1.0}))

    assert acks[-1].current_stage == "timed_out"
    assert "0.05" in acks[-1].failure_reason


@pytest.mark.asyncio
async def test_a_command_within_its_timeout_still_completes(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        cmd_timeout_s=5.0,
    )

    await sender.handle_command(_command("LINE_WALK", params={"direction": "forward", "distance": 1.0}))

    assert acks[-1].current_stage == "execution_completed"


def test_velocity_sequence_timeout_budget_includes_its_own_step_durations():
    """The timeout is a grace margin on top of the motion's own runtime, not an
    absolute cap -- a 30s velocity sequence must not be killed by a 10s grace."""
    command = _command("VELOCITY_SEQUENCE", params={
        "steps": [(0.2, 0.0, 0.0, 10.0), (0.0, 0.0, 0.5, 20.0)],
    })

    assert expected_duration_s(command) == 30.0


def test_balance_and_pose_timeout_budgets_use_their_declared_duration():
    assert expected_duration_s(_command("BALANCE_AXIS", params={"duration": 4.0})) == 4.0
    assert expected_duration_s(_command("DYNAMIC_POSE", params={"duration": 5.0})) == 5.0


def test_commands_that_declare_no_duration_get_no_extra_budget():
    assert expected_duration_s(_command("ESTOP")) == 0.0
    assert expected_duration_s(_command("LINE_WALK", params={"direction": "forward"})) == 0.0


def test_balance_sequence_timeout_budget_sums_its_step_durations():
    command = _command("BALANCE_SEQUENCE", params={"steps": [
        ("balance_pitch", 5.0, 3.0, "dynamic"),
        ("balance_roll", -5.0, 2.5, "dynamic"),
    ]})

    assert expected_duration_s(command) == 5.5


# --- control ownership wiring (2026-08-12 audit F5) ---------------------------


def _command_from(command_type, initiated_by, params=None):
    return Command(
        command_id="cmd-1", robot_id="robot-dev-01", type=command_type,
        label=command_type, params=params, initiated_by=initiated_by,
    )


@pytest.mark.asyncio
async def test_take_control_claims_ownership_on_the_bridge(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="stand_down")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command_from("TAKE_CONTROL", "operator-a"))

    assert acks[-1].current_stage == "execution_completed"
    assert safety.control_owner == "operator-a"


@pytest.mark.asyncio
async def test_release_control_clears_ownership_on_the_bridge(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-a")
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command_from("RELEASE_CONTROL", "operator-a"))

    assert acks[-1].current_stage == "execution_completed"
    assert safety.control_owner is None


@pytest.mark.asyncio
async def test_a_second_operator_cannot_drive_a_robot_someone_else_holds(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)
    await sender.handle_command(_command_from("TAKE_CONTROL", "operator-a"))

    await sender.handle_command(_command_from(
        "VELOCITY_SEQUENCE", "operator-b", params={"steps": [(0.2, 0.0, 0.0, 0.25)]},
    ))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert adapter.velocity_sequence_calls == []


# --- honest ACK stage timing (2026-08-12 audit F6) ----------------------------


@pytest.mark.asyncio
async def test_dispatch_stages_are_stamped_before_the_motion_runs(make_config):
    """`sdk_sent` and `execution_started` must be stamped when they actually
    happen -- before the blocking SDK call -- not replayed afterwards.

    `execute()` blocks until the robot reports the sequence finished, so all
    four post-safety stages used to be stamped consecutively after the motion
    was already over. They carried the same timestamp and described nothing:
    the operator's toast jumped from "checking" to "done" with no dispatch
    moment, and the elapsed time of the motion was unrecoverable.
    """
    acks = []
    observed = []

    class _RecordingAdapter(_StubAdapter):
        async def line_walk(self, direction, distance):
            # The live Command object, mid-flight: whatever stage it is in right
            # now is what the operator would be seeing while the robot moves.
            observed.append(acks[-1].current_stage)

    adapter = _RecordingAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("LINE_WALK", params={"direction": "forward", "distance": 1.0}))

    assert observed == ["execution_started"]
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_a_failed_motion_reports_the_stage_it_reached(make_config):
    """LVO-019: a failure must identify the last successful stage. With dispatch
    stages stamped up front, a mid-motion failure now leaves a real trail
    ending at execution_started rather than jumping straight from
    local_safety_check to execution_failed."""
    acks = []

    class _FailingAdapter(_StubAdapter):
        async def line_walk(self, direction, distance):
            raise RuntimeError("robot refused: joint limit exceeded")

    adapter = _FailingAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("LINE_WALK", params={"direction": "forward", "distance": 1.0}))

    reached = [a.stage for a in acks[-1].stages]
    assert "sdk_sent" in reached
    assert "execution_started" in reached
    assert reached[-1] == "execution_failed"
    assert "execution_completed" not in reached


# ---------------------------------------------------------------------------
# DRIVE -- continuous manual control.
#
# DRIVE is a held setpoint ("drive at this until told otherwise"), not a motion.
# The bridge owns the resulting sequence because only it can cancel one, which a
# new setpoint and E-Stop both require. See velocity_driver.py.
# ---------------------------------------------------------------------------


class _StubVelocityDriver:
    def __init__(self):
        self.setpoints = []
        self.extras = []
        self.stop_calls = 0

    async def set_velocity(self, velocity, gait, *, speed_ratio=None, sdk_state=None):
        self.setpoints.append((velocity, gait))
        self.extras.append({"speed_ratio": speed_ratio, "sdk_state": sdk_state})
        return True

    async def stop(self):
        self.stop_calls += 1


@pytest.mark.asyncio
async def test_drive_forwards_the_setpoint_to_the_driver(make_config):
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(
        _command("DRIVE", {"vx": 0.8, "vy": 0.0, "vyaw": 0.0, "gait": "walk"})
    )

    assert acks[-1].current_stage == "execution_completed"
    assert driver.setpoints == [((0.8, 0.0, 0.0), "walk")]


@pytest.mark.asyncio
async def test_drive_passes_speed_ratio_and_sdk_state_to_the_driver(make_config):
    """/joy needs both: the ratio to undo the browser's pre-scaling, and the SDK
    state to switch balance_stand -> walk before the first stick."""
    adapter = _StubAdapter(sdk_state="balance_stand")
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config(safety_max_speed_ratio=70)), lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.4, "gait": "walk", "speed_ratio": 90}))
    await sender.handle_command(_command("DRIVE", {"vx": 0.4, "gait": "walk"}))

    assert driver.extras == [
        {"speed_ratio": 70, "sdk_state": "balance_stand"},
        {"speed_ratio": None, "sdk_state": "balance_stand"},
    ]


@pytest.mark.asyncio
async def test_drive_defaults_missing_axes_to_zero(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("DRIVE", {"vyaw": 0.4, "gait": "walk"}))
    assert driver.setpoints == [((0.0, 0.0, 0.4), "walk")]


@pytest.mark.asyncio
async def test_drive_without_a_gait_resolves_to_the_robots_default(make_config):
    """A wheel robot has no walk_velocity_seq. Omitting the gait lets the edge
    pick the right one, which is what the browser should do -- trusting a
    browser-supplied gait is how every wheel drive burst failed silently."""
    adapter = _StubAdapter(sdk_state="wheel_loco")
    adapter.robot_type = "wheel"
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.4}))

    _velocity, gait = driver.setpoints[-1]
    assert gait == "wheel_loco"


@pytest.mark.asyncio
async def test_drive_with_a_gait_the_hardware_lacks_is_rejected(make_config):
    """safety_manager validates rather than substitutes ("validate, never
    select"), so a quad gait aimed at a wheel robot must be refused, not quietly
    rewritten -- the operator should learn the request was wrong."""
    acks = []
    adapter = _StubAdapter(sdk_state="wheel_loco")
    adapter.robot_type = "wheel"
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.4, "gait": "walk"}))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_GAIT_UNSUPPORTED"
    assert driver.setpoints == []  # never reached the robot


@pytest.mark.asyncio
async def test_drive_zero_velocity_is_forwarded_as_a_stop_request(make_config):
    """Release goes through the driver so it can command a braking ramp, rather
    than being dropped here."""
    adapter = _StubAdapter(sdk_state="walk")
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.0, "vy": 0.0, "vyaw": 0.0}))
    assert driver.setpoints[-1][0] == (0.0, 0.0, 0.0)
    assert driver.stop_calls == 0  # a ramp, not a cut


@pytest.mark.asyncio
async def test_drive_fails_loudly_without_a_driver_configured(make_config):
    """Better a failed ack than a command that silently does nothing."""
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.8}))
    assert acks[-1].current_stage == "execution_failed"


@pytest.mark.asyncio
async def test_estop_cuts_a_held_drive_before_changing_state(make_config):
    """A held sequence is committed motion. Left in flight, the robot would keep
    driving through an E-Stop."""
    adapter = _StubAdapter(sdk_state="walk")
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("ESTOP"))
    assert driver.stop_calls == 1
    assert adapter.set_state_calls == ["emergency"]


@pytest.mark.asyncio
async def test_release_control_cuts_a_held_drive(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    driver = _StubVelocityDriver()
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    sender = CommandSender(
        adapter, safety, lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command_from("RELEASE_CONTROL", "operator-1"))
    assert driver.stop_calls == 1


# --- discrete motions are cancelled by ESTOP / RELEASE_CONTROL (audit F3) -----


@pytest.mark.asyncio
async def test_estop_cancels_in_flight_motions_before_changing_state(make_config):
    """Cancel first, so `emergency` is never a second concurrent stream beside a
    still-running LINE_WALK / ROTATE / balance / pose motion."""
    adapter = _StubAdapter(sdk_state="walk")
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _a: None,
        battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command("ESTOP"))

    assert adapter.call_log == [("cancel_motions", "E-Stop"), ("set_state", "emergency")]


@pytest.mark.asyncio
async def test_release_control_cancels_in_flight_motions_before_changing_state(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    sender = CommandSender(
        adapter, safety, lambda _a: None, battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command_from("RELEASE_CONTROL", "operator-1"))

    assert adapter.call_log == [
        ("cancel_motions", "release of control"), ("set_state", "balance_stand"),
    ]


@pytest.mark.asyncio
async def test_estop_still_changes_state_if_cancelling_motions_fails(make_config):
    """The cancel is belt-and-braces; it must never be what stops an E-Stop
    reaching the robot."""
    acks = []

    class _BrokenCancelAdapter(_StubAdapter):
        async def cancel_motions(self, reason):
            raise RuntimeError("boom")

    adapter = _BrokenCancelAdapter(sdk_state="walk")
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("ESTOP"))

    assert driver.stop_calls == 1
    assert adapter.set_state_calls == ["emergency"]
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_other_commands_do_not_cancel_motions(make_config):
    """Only ESTOP and RELEASE_CONTROL cancel. A new motion arriving while another
    runs is not a preemption -- that rule is unchanged."""
    adapter = _StubAdapter(sdk_state="walk")
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _a: None,
        battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command("LINE_WALK", params={"direction": "forward", "distance": 1.0}))
    await sender.handle_command(_command("SET_STATE", params={"state": "balance_stand"}))

    assert adapter.cancel_motions_calls == []


@pytest.mark.asyncio
async def test_snapshot_captures_and_reports_the_result(make_config):
    """SNAPSHOT makes no robot call at all -- the frame is already in
    stream_manager's buffer. What matters is that whatever the capturer produces
    reaches the operator, which means landing in Command.result on the ack."""
    acks = []
    adapter = _StubAdapter()
    safety = SafetyManager(make_config())
    cameras = []

    def _capture(camera):
        cameras.append(camera)
        return {"snapshot_id": "robot-dev-01-abc.jpg", "camera": camera}

    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        snapshot_capturer=_capture,
    )

    await sender.handle_command(_command("SNAPSHOT", params={"camera": "back"}))

    assert acks[-1].current_stage == "execution_completed"
    assert cameras == ["back"]
    assert acks[-1].result == {"snapshot_id": "robot-dev-01-abc.jpg", "camera": "back"}


@pytest.mark.asyncio
async def test_snapshot_defaults_to_the_front_camera(make_config):
    acks = []
    safety = SafetyManager(make_config())
    cameras = []

    sender = CommandSender(
        _StubAdapter(), safety, acks.append, battery_percent_provider=lambda: 80.0,
        snapshot_capturer=lambda camera: cameras.append(camera) or {"snapshot_id": "x.jpg", "camera": camera},
    )

    await sender.handle_command(_command("SNAPSHOT"))

    assert cameras == ["front"]


@pytest.mark.asyncio
async def test_snapshot_fails_with_a_reason_when_the_camera_path_is_off(make_config):
    """A gRPC-only host has no camera subscription, so there is no frame to
    capture. Saying so names the fix (LOW_LEVEL_DDS_ENABLED); reporting success
    would hand the operator a snapshot id that resolves to nothing."""
    acks = []
    safety = SafetyManager(make_config())

    sender = CommandSender(
        _StubAdapter(), safety, acks.append, battery_percent_provider=lambda: 80.0,
    )

    await sender.handle_command(_command("SNAPSHOT"))

    assert acks[-1].current_stage == "execution_failed"
    assert "LOW_LEVEL_DDS_ENABLED" in (acks[-1].failure_reason or "")
    assert acks[-1].result is None


def test_set_state_timeout_budget_covers_the_gesture():
    """dance0 runs for 126.5 s inside the adapter's settle; the bare 30 s grace
    would report a healthy dance as timed out."""
    assert expected_duration_s(_command("SET_STATE", params={"state": "dance0"})) == 126.5
    assert expected_duration_s(_command("SET_STATE", params={"state": "ready"})) == 0.0
    assert expected_duration_s(_command("SET_STATE", params={"state": "groove"})) == 9.0


# --- missions (spec 2026-10-29 section 6) ------------------------------------
# The executor's own lifecycle is covered in test_mission_executor.py against a
# FakeHost, and end to end in test_mission_integration.py. These pin only what
# command_sender adds: which executor call each command makes, and in what order.


class _FakeExecutor:
    """Records what CommandSender asks of the mission executor."""

    def __init__(self, adapter=None, paused=False):
        self._adapter = adapter
        self.calls = []
        self.paused = paused
        self.reject = None
        self.started = []

    @property
    def executing(self):
        return False

    @property
    def active_run(self):
        if not self.paused:
            return None
        from shared.schemas.bridge_status import ActiveRun
        return ActiveRun(run_id="r1", status="paused", started_at="2026-10-29T00:00:00Z")

    def _log(self, entry):
        self.calls.append(entry)
        if self._adapter is not None:
            self._adapter.call_log.append(("executor", entry))

    async def start(self, run_id, steps, max_duration_s):
        self._log(f"start:{run_id}")
        if self.reject is not None:
            raise self.reject
        self.started.append((run_id, steps, max_duration_s))

    async def stop(self, run_id):
        self._log(f"stop:{run_id}")

    def abort(self, reason, result="aborted"):
        self._log(f"abort:{reason}")

    async def pause_for_operator(self, operator=None):
        self._log("pause")
        self.paused_by = operator

    def resume_after_release(self, released_by):
        self._log(f"resume:{released_by}")


def _start_params(steps=None, run_id="r1", **extra):
    if steps is None:
        steps = [{"kind": "command", "blockId": "b1", "label": "Walk", "type": "LINE_WALK",
                  "params": {"direction": "forward", "distance": 1.0}}]
    return {"run_id": run_id, "steps": steps, **extra}


@pytest.mark.asyncio
async def test_handle_command_returns_the_command_and_uses_override_ack(make_config):
    """Mission steps pass a no-op ack so they never reach the ack topic, and
    read the outcome off the returned command instead."""
    default_acks, override_acks = [], []
    sender = CommandSender(
        _StubAdapter(), SafetyManager(make_config()), default_acks.append,
        battery_percent_provider=lambda: 80.0,
    )
    command = _command("SET_OBSTACLE_AVOIDANCE", params={"enabled": True})

    returned = await sender.handle_command(command, on_ack=override_acks.append)

    assert returned is command
    assert returned.current_stage == "execution_completed"
    assert default_acks == []
    assert override_acks[-1].current_stage == "execution_completed"
    # Without an override the constructor's handler is used, as before.
    assert await sender.handle_command(_command("STOP_SPEAK")) is not None
    assert default_acks and default_acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
@pytest.mark.parametrize("robot_type,chain", [
    ("quad", ["balance_stand", "walk"]),
    (None, ["balance_stand", "walk"]),
    ("wheel", ["wheel_loco"]),
])
async def test_warm_up_is_the_take_control_chain(make_config, robot_type, chain):
    adapter = _StubAdapter()
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: 80.0)

    await sender.warm_up(robot_type)

    assert adapter.set_state_calls == chain


@pytest.mark.asyncio
async def test_stop_all_motion_is_public_and_cancels_motions(make_config):
    adapter = _StubAdapter()
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: 80.0)

    await sender.stop_all_motion("Stop mission")

    assert adapter.cancel_motions_calls == ["Stop mission"]


@pytest.mark.asyncio
@pytest.mark.parametrize("command_type,params", [
    ("START_MISSION", _start_params()),
    ("STOP_MISSION", {"run_id": "r1"}),
])
async def test_start_mission_without_executor_fails_with_reason(make_config, command_type, params):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command(command_type, params=params))

    assert acks[-1].current_stage == "execution_failed"
    assert "mission" in (acks[-1].failure_reason or "").lower()


@pytest.mark.asyncio
async def test_start_mission_validates_steps_and_hands_them_to_the_executor(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=_start_params(max_duration_s=600)))

    assert acks[-1].current_stage == "execution_completed"
    (run_id, steps, cap), = executor.started
    assert run_id == "r1" and cap == 600
    assert steps[0].type == "LINE_WALK" and steps[0].blockId == "b1"


@pytest.mark.asyncio
@pytest.mark.parametrize("params", [
    _start_params(steps=[{"kind": "teleport", "blockId": "b1", "label": "?"}]),
    _start_params(steps="not a list"),
    {"steps": []},  # no run_id
])
async def test_start_mission_with_invalid_params_fails_with_a_readable_reason(make_config, params):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=params))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason.startswith("REJECTED_INVALID_PROGRAM: ")
    assert executor.calls == []


@pytest.mark.asyncio
async def test_start_mission_rejection_carries_the_code(make_config):
    """runs/dispatch.py fails the run with the ack's failure_reason; the code
    leads it so the operator's client can translate it."""
    from mission_executor import MissionRejected
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    executor.reject = MissionRejected("REJECTED_RUN_ACTIVE", "a mission run is already active")
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=_start_params()))

    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_RUN_ACTIVE: a mission run is already active"


@pytest.mark.asyncio
async def test_stop_mission_calls_executor_stop(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("STOP_MISSION", params={"run_id": "r1"}))

    assert acks[-1].current_stage == "execution_completed"
    assert executor.calls == ["stop:r1"]


@pytest.mark.asyncio
async def test_estop_aborts_the_run_before_stopping_motion(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: 80.0)
    sender.attach_mission_executor(_FakeExecutor(adapter))

    await sender.handle_command(_command("ESTOP"))

    assert adapter.call_log == [
        ("executor", "abort:estop"), ("cancel_motions", "E-Stop"), ("set_state", "emergency"),
    ]


@pytest.mark.asyncio
async def test_reset_estop_does_not_touch_the_executor(make_config):
    adapter = _StubAdapter(sdk_state="ready")
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor(adapter, paused=True)
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("RESET_ESTOP"))

    assert executor.calls == []


@pytest.mark.asyncio
async def test_take_control_pauses_the_executor_before_the_warm_up(make_config):
    """Unconditionally: a start still in its warm-up is not `executing`, and its
    take-over guard only works if it sees every TAKE_CONTROL."""
    acks = []
    adapter = _StubAdapter()
    sender = CommandSender(adapter, SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    sender.attach_mission_executor(_FakeExecutor(adapter))

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.call_log == [
        ("executor", "pause"), ("set_state", "balance_stand"), ("set_state", "walk"),
    ]


class _FailingWarmUpAdapter(_StubAdapter):
    async def set_state(self, target):
        await super().set_state(target)
        if target == "walk":
            raise RuntimeError("walk refused")


@pytest.mark.asyncio
async def test_take_control_whose_warm_up_fails_ends_a_paused_run(make_config):
    """The run paused for an operator who never got control: nobody would ever
    release to resume it, so it ends controlLost rather than hanging paused."""
    acks = []
    adapter = _FailingWarmUpAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor(adapter, paused=True)
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_failed"
    assert executor.calls == ["pause", "abort:controlLost"]
    assert safety.control_owner is None


@pytest.mark.asyncio
async def test_take_control_whose_warm_up_fails_without_a_run_aborts_nothing(make_config):
    acks = []
    adapter = _FailingWarmUpAdapter()
    sender = CommandSender(adapter, SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor(adapter)
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_failed"
    assert executor.calls == ["pause"]


@pytest.mark.asyncio
async def test_release_control_with_resume_run_resumes_the_run_after_releasing(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)
    sender.attach_mission_executor(_FakeExecutor(adapter, paused=True))

    await sender.handle_command(_command("RELEASE_CONTROL", {"resume_run": True}))

    assert adapter.call_log == [
        ("cancel_motions", "release of control"), ("set_state", "balance_stand"),
        ("executor", "resume:operator-1"),
    ]
    assert safety.control_owner is None


@pytest.mark.asyncio
@pytest.mark.parametrize("params", [None, {}, {"resume_run": False}, {"resume_run": "true"}, {"resume_run": 1}])
async def test_release_control_without_resume_run_never_resumes(make_config, params):
    """Final review C2: the console's deadman auto-release sends no flag, and
    must not resume a paused run on a robot nobody is watching."""
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)
    sender.attach_mission_executor(_FakeExecutor(adapter, paused=True))

    await sender.handle_command(_command("RELEASE_CONTROL", params))

    assert ("executor", "resume:operator-1") not in adapter.call_log
    assert not any(e[0] == "executor" for e in adapter.call_log)
    assert safety.control_owner is None


# --- Fix round 1 (Task 8 review) ---------------------------------------------


def _step(type_, block="s1", **params):
    return {"kind": "command", "blockId": block, "label": type_, "type": type_, "params": params}


@pytest.mark.asyncio
@pytest.mark.parametrize("steps,bad_type,bad_block", [
    ([_step("RESET_ESTOP")], "RESET_ESTOP", "s1"),
    ([_step("LINE_WALK", "w"), _step("TAKE_CONTROL", "tc")], "TAKE_CONTROL", "tc"),
    ([{"kind": "repeat", "blockId": "r", "label": "r", "times": 2,
       "body": [_step("ESTOP", "deep")]}], "ESTOP", "deep"),
    ([{"kind": "if", "blockId": "i", "label": "i", "condition": {"kind": "standing"},
       "then": [_step("LED_SIGNAL", "ok")],
       "else": [{"kind": "repeatUntil", "blockId": "ru", "label": "ru",
                 "condition": {"kind": "fallen"}, "body": [_step("DRIVE", "d")]}]}], "DRIVE", "d"),
    ([_step("RELEASE_CONTROL", "rc")], "RELEASE_CONTROL", "rc"),
    ([_step("STOP_MISSION", "sm")], "STOP_MISSION", "sm"),
    ([_step("START_MISSION", "st")], "START_MISSION", "st"),
    # Wired since 2026-11-10 (tap-to-walk), and forbidden in a program: a nav
    # goal outlives its step, and placing the robot moves every later goal.
    ([_step("RESET_POSITION", "rp")], "RESET_POSITION", "rp"),
    ([_step("NAV_GOTO", "ng")], "NAV_GOTO", "ng"),
    ([_step("NAV_CANCEL", "nc")], "NAV_CANCEL", "nc"),
])
async def test_start_mission_refuses_a_program_with_a_forbidden_step(make_config, steps, bad_type, bad_block):
    acks = []
    adapter = _StubAdapter()
    sender = CommandSender(adapter, SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("START_MISSION", params=_start_params(steps=steps)))

    reason = acks[-1].failure_reason
    assert acks[-1].current_stage == "execution_failed"
    assert reason.startswith("REJECTED_INVALID_PROGRAM: ")
    assert bad_type in reason and bad_block in reason
    assert executor.calls == []
    assert adapter.call_log == []


class _EstopMidChainAdapter(_StubAdapter):
    """An E-Stop lands while the first step of the stand-up chain is running."""

    def __init__(self, safety):
        super().__init__()
        self._safety = safety

    async def set_state(self, target):
        await super().set_state(target)
        if target == "balance_stand":
            self._safety.trigger_estop()


@pytest.mark.asyncio
async def test_warm_up_stops_when_estop_latches_mid_chain(make_config):
    safety = SafetyManager(make_config())
    adapter = _EstopMidChainAdapter(safety)
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)

    with pytest.raises(SdkExecutionError, match="REJECTED_ESTOP"):
        await sender.warm_up("quad")

    assert adapter.set_state_calls == ["balance_stand"]  # never on to `walk`


@pytest.mark.asyncio
async def test_take_control_with_estop_mid_chain_fails_and_claims_nothing(make_config):
    acks = []
    safety = SafetyManager(make_config())
    adapter = _EstopMidChainAdapter(safety)
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_failed"
    assert adapter.set_state_calls == ["balance_stand"]
    assert safety.control_owner is None


# --- Review 2026-10-30: RELEASE_CONTROL and the battery ----------------------
# Release is battery tier 1, so it must never stand the robot up when the
# battery could not carry it: a robot that is down stays down, and a standing
# one below the drive floor (or with no reading) goes to its safe-stop state.

async def _release(make_config, sdk_state, battery, robot_type="quad", **cfg):
    adapter = _StubAdapter(sdk_state=sdk_state)
    adapter.robot_type = robot_type
    safety = SafetyManager(make_config(**cfg))
    safety.acquire_control("operator-1")
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: battery)
    command = await sender.handle_command(_command("RELEASE_CONTROL"))
    assert command.current_stage == "execution_completed", command.failure_reason
    assert safety.control_owner is None
    return adapter


@pytest.mark.asyncio
@pytest.mark.parametrize("down", ["stand_down", "ready"])
@pytest.mark.parametrize("battery", [80.0, 3.0, None])
async def test_release_from_a_lying_down_state_does_not_change_state(make_config, down, battery):
    adapter = await _release(make_config, down, battery)
    assert adapter.set_state_calls == []


@pytest.mark.asyncio
@pytest.mark.parametrize("battery", [3.0, None])
async def test_release_below_the_floor_or_unknown_lies_down_instead_of_standing(make_config, battery):
    adapter = await _release(make_config, "walk", battery)
    assert adapter.set_state_calls == ["ready"]


@pytest.mark.asyncio
async def test_release_between_floor_and_threshold_still_stands(make_config):
    adapter = await _release(make_config, "walk", 10.0)
    assert adapter.set_state_calls == ["balance_stand"]


@pytest.mark.asyncio
async def test_release_with_battery_gating_off_still_stands(make_config):
    adapter = await _release(make_config, "walk", 3.0, safety_min_battery_pct=0.0)
    assert adapter.set_state_calls == ["balance_stand"]


@pytest.mark.asyncio
async def test_wheel_release_below_the_floor_lies_down(make_config):
    adapter = await _release(make_config, "wheel_loco", 3.0, robot_type="wheel")
    assert adapter.set_state_calls == ["ready"]


# --- final review I1/I2: no drive outlives a stop or a state change ----------


class _GatedRatioAdapter(_StubAdapter):
    """set_speed_ratio parks on `gate`: a slow robot taking ~3 s to answer."""

    def __init__(self, sdk_state="walk"):
        super().__init__(sdk_state=sdk_state)
        self.gate = asyncio.Event()
        self.entered = asyncio.Event()

    async def set_speed_ratio(self, ratio):
        self.entered.set()
        await self.gate.wait()
        await super().set_speed_ratio(ratio)


@pytest.mark.asyncio
async def test_a_drive_approved_before_a_stop_does_not_start_after_it(make_config):
    """DRIVE awaits set_speed_ratio between approval and the driver. An E-Stop
    or RELEASE_CONTROL landing there must not be followed by the drive."""
    acks = []
    adapter = _GatedRatioAdapter()
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config(safety_max_speed_ratio=70)), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    pending = asyncio.ensure_future(
        sender.handle_command(_command("DRIVE", {"vx": 0.4, "speed_ratio": 90}))
    )
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    await sender.stop_all_motion("E-Stop")
    adapter.gate.set()
    await pending

    assert driver.setpoints == []
    assert acks[-1].current_stage == "execution_failed"
    assert "stop request" in acks[-1].failure_reason


@pytest.mark.asyncio
async def test_a_drive_with_no_stop_in_the_gap_still_starts(make_config):
    adapter = _GatedRatioAdapter()
    driver = _StubVelocityDriver()
    sender = CommandSender(
        adapter, SafetyManager(make_config(safety_max_speed_ratio=70)), lambda _a: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )
    adapter.gate.set()
    await sender.handle_command(_command("DRIVE", {"vx": 0.4, "speed_ratio": 90}))
    assert driver.setpoints == [((0.4, 0.0, 0.0), "walk")]


class _LoggingVelocityDriver(_StubVelocityDriver):
    def __init__(self, call_log):
        super().__init__()
        self._call_log = call_log

    async def stop(self):
        self._call_log.append(("drive stop",))
        await super().stop()


@pytest.mark.asyncio
@pytest.mark.parametrize("command_type, params, first_robot_call", [
    ("SET_STATE", {"state": "balance_stand"}, ("set_state", "balance_stand")),
    ("SET_STATE", {"state": "wave"}, ("set_state", "wave")),
    ("SET_GAIT", {"gait": "flying_trot"}, ("set_state", "flying_trot")),
    ("CHANGE_MODE", {}, None),
])
async def test_state_gait_and_mode_changes_stop_a_held_drive_first(
    make_config, command_type, params, first_robot_call,
):
    """The drive channel is picked once per drive, so a /joy stick would keep
    being held through a gesture, Sit, Safe stop, a gait or leg change."""
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    driver = _LoggingVelocityDriver(adapter.call_log)
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command(command_type, params))

    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason
    assert driver.stop_calls == 1
    assert adapter.call_log[0] == ("drive stop",)
    if first_robot_call is not None:
        assert adapter.call_log[1] == first_robot_call
    else:
        assert adapter.change_mode_called


@pytest.mark.asyncio
async def test_take_control_stops_a_held_drive_before_standing_up(make_config):
    """A second tab of the same operator re-taking control runs the stand-up
    chain; a /joy stick held from the first tab must not ride through it
    (parked after the joy driver's final review)."""
    acks = []
    adapter = _StubAdapter(sdk_state="walk")
    driver = _LoggingVelocityDriver(adapter.call_log)
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason
    assert driver.stop_calls == 1
    assert adapter.call_log[0] == ("drive stop",)
    assert adapter.call_log[1][0] == "set_state"
