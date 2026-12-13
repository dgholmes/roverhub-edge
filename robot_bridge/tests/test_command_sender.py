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

    async def set_state(self, target, **_settle):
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
    the operator doesn't have to separately click Stand first. Already at
    balance_stand, only `walk` is sent (warm_up_chain, 2026-12-09)."""
    acks = []
    adapter = _StubAdapter(sdk_state="balance_stand")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls == ["walk"]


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
    """/joy needs both: the ratio to refuse a bad one (the robot already holds
    it as its speed %), and the SDK state to switch balance_stand -> walk
    before the first stick."""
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
async def test_drive_in_flying_trot_on_a_joy_bridge_drives_trot_over_joy(make_config):
    """The rover-jetson failure of 2026-11-24, end to end: DRIVE_CHANNEL=joy,
    the operator picks Flying trot, and every DRIVE (no gait, as the browser
    sends it) failed "DRIVE_CHANNEL=joy but /joy is unusable: robot in
    flying_trot". It went to gRPC, which hitched on every key change; since
    2026-12-08 it drives on /joy, as the remote and Dobot's app do."""
    from drive_channel import DriveChannel
    from joy_driver import JoyDriver
    from test_drive_channel import UPRIGHT, FakeGrpc
    from test_joy_driver import FakeAdapter as FakeJoyAdapter
    from test_joy_driver import FakeLink as FakeJoyLink

    acks = []
    adapter = _StubAdapter(sdk_state="flying_trot")
    grpc = FakeGrpc()
    link = FakeJoyLink([])
    channel = DriveChannel(
        grpc, JoyDriver(link, FakeJoyAdapter([]), 2.0), "joy", lambda: "quad", fallen=UPRIGHT,
    )
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=channel,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.64, "speed_ratio": 10}))

    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason
    assert grpc.setpoints == []
    assert channel.channel == "joy"


def _joy_bridge(make_config, sdk_state, drive_gait=None):
    """A DRIVE_CHANNEL=joy bridge as on rover-jetson: the real DriveChannel
    over a recording gRPC fake and a real JoyDriver."""
    from drive_channel import DriveChannel
    from joy_driver import JoyDriver
    from test_drive_channel import UPRIGHT, FakeGrpc
    from test_joy_driver import FakeAdapter as FakeJoyAdapter
    from test_joy_driver import FakeLink as FakeJoyLink

    acks = []
    adapter = _StubAdapter(sdk_state=sdk_state)
    grpc = FakeGrpc()
    link = FakeJoyLink([])
    channel = DriveChannel(
        grpc, JoyDriver(link, FakeJoyAdapter([]), 2.0), "joy", lambda: "quad", fallen=UPRIGHT,
    )
    sender = CommandSender(
        adapter, SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=channel, drive_gait=drive_gait,
    )
    return sender, adapter, grpc, link, acks


@pytest.mark.asyncio
async def test_turning_mid_trot_keeps_the_drive_in_trot(make_config):
    """rover-jetson 2026-11-24 16:27:08: trotting forward, the operator pressed
    e. The velocity change cancels the held sequence, the robot reads
    balance_stand for a moment, and the next setpoints resolved to walk -- the
    turn and the brake went out as walk_velocity_seq and the trot stopped.
    On /joy the turn is only a new stick value: no new start, no gait switch."""
    from state_machine import DriveGait

    sender, adapter, grpc, link, acks = _joy_bridge(make_config, "flying_trot", DriveGait())
    await sender.handle_command(_command("DRIVE", {"vx": 0.64, "speed_ratio": 60}))
    await sender.handle_command(_command("DRIVE", {"vx": 0.64, "vyaw": -1.04, "speed_ratio": 60}))
    adapter._sdk_state = "balance_stand"  # between the cancelled and the new sequence
    await sender.handle_command(_command("DRIVE", {"vyaw": -1.04, "speed_ratio": 60}))
    await sender.handle_command(_command("DRIVE", {"speed_ratio": 60}))

    finals = [a.failure_reason for a in acks if a.current_stage == "execution_failed"]
    assert finals == []
    assert grpc.setpoints == []
    assert sender._velocity_driver.joy._adapter.calls == []  # never switched to walk


@pytest.mark.asyncio
async def test_the_drive_after_a_trot_drive_is_still_trot(make_config):
    """A trot drive can leave the robot in balance_stand. The next press must
    trot again: /joy switches the robot to flying_trot, never walk."""
    from state_machine import DriveGait

    drive_gait = DriveGait()
    drive_gait.observe("flying_trot", "quad")
    sender, adapter, grpc, link, acks = _joy_bridge(make_config, "balance_stand", drive_gait)
    await sender.handle_command(_command("DRIVE", {"vyaw": 1.04, "speed_ratio": 10}))

    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason
    assert grpc.setpoints == []
    switches = sender._velocity_driver.joy._adapter.calls
    assert [target for target, _timeout in switches] == ["flying_trot"]


@pytest.mark.asyncio
async def test_a_standing_robot_that_never_trotted_drives_walk_on_joy(make_config):
    from state_machine import DriveGait

    sender, adapter, grpc, link, acks = _joy_bridge(make_config, "balance_stand", DriveGait())
    await sender.handle_command(_command("DRIVE", {"vx": 0.3}))

    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason
    assert grpc.setpoints == []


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
    # Twice since fix round 2 (Task 8): once before the robot is asked
    # anything, and again with every other motion right before `emergency`.
    assert driver.stop_calls == 2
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

    # Twice: once before the robot is asked its state (2026-11-10 audit), and
    # again with every other motion right before `emergency`.
    assert adapter.call_log == [
        ("cancel_motions", "E-Stop"), ("cancel_motions", "E-Stop"), ("set_state", "emergency"),
    ]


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

    assert driver.stop_calls == 2  # the early stop, and the one with every motion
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

    @property
    def has_run(self):
        return self.paused

    def abort(self, reason, result="aborted"):
        self._log(f"abort:{reason}")

    def pause_for_estop(self):
        self._log("pause_for_estop")

    async def resume_paused(self, run_id, by):
        self._log(f"resume_paused:{run_id}:{by}")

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
async def test_estop_pauses_the_run_before_stopping_motion(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: 80.0)
    sender.attach_mission_executor(_FakeExecutor(adapter))

    await sender.handle_command(_command("ESTOP"))

    # The run is paused (2026-11-26; it used to be ended) before the robot is
    # asked anything (fix round 2), and before its motion is cut, both times;
    # the branch's own pause is an idempotent no-op.
    assert adapter.call_log == [
        ("executor", "pause_for_estop"), ("cancel_motions", "E-Stop"),
        ("executor", "pause_for_estop"), ("cancel_motions", "E-Stop"), ("set_state", "emergency"),
    ]


@pytest.mark.asyncio
async def test_resume_goes_to_the_executors_resume_paused(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(sdk_state="ready"), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)

    await sender.handle_command(_command("RESUME", params={"run_id": "r1"}))

    assert acks[-1].current_stage == "execution_completed"
    assert executor.calls == ["resume_paused:r1:operator-1"]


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
    async def set_state(self, target, **_settle):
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

    async def set_state(self, target, **_settle):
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
    # From stand_down: the chain runs (from walk nothing is sent at all).
    adapter = _StubAdapter(sdk_state="stand_down")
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


# =============================================================================
# Tap-to-walk: NAV_GOTO / NAV_CANCEL / RESET_POSITION (Task 8)
#
# Real NavLink over test_nav_link's fake child, real NavSupervisor and
# NavGoalController, real SafetyManager, real JoyDriver over test_joy_driver's
# FakeLink. The drive is a recorder sharing one log with the child's stdin and
# the robot, so the order a stop path does things in is visible.
# =============================================================================

import math  # noqa: E402
import time  # noqa: E402

import logging as _logging  # noqa: E402
import re as _re  # noqa: E402

import estop_marks  # noqa: E402
import nav_link  # noqa: E402

from joy_driver import JoyDriver  # noqa: E402
from nav_goals import NavGoalController  # noqa: E402
from nav_link import CmdVel, NavLink  # noqa: E402
from nav_supervisor import NavSupervisor  # noqa: E402
from position_provider import DeadReckoningPositionProvider  # noqa: E402
from test_joy_driver import FakeLink as FakeJoyLink  # noqa: E402
from test_nav_link import FakeProcess  # noqa: E402
from test_nav_supervisor import FakePosition, LiveState  # noqa: E402
from nav_zones import NavZoneGate, Zone, ZoneSet, build_zone_gate  # noqa: E402

NAV_MAP = "map-venue"


def _zone_gate(*zones, margin_m=0.4):
    """A loaded gate for NAV_MAP; each zone is (zone_id, kind, label, polygon).
    No zones: every point passes."""
    built = [Zone(zone_id=z, kind=k, label=label, polygon=tuple(p)) for z, k, label, p in zones]
    return NavZoneGate(ZoneSet(
        map_id=NAV_MAP,
        no_go=tuple(z for z in built if z.kind == "no_go"),
        geofences=tuple(z for z in built if z.kind == "geofence"),
    ), margin_m)


_NO_GATE = object()
CANCEL = ("write", {"cancel": True})
DRIVE_STOP = ("drive_stop",)


async def _nav_settle():
    for _ in range(10):
        await asyncio.sleep(0)


class _NavDrive:
    """The DriveChannel surface, in joy mode."""

    mode = "joy"

    def __init__(self, log):
        self.log = log
        self.sets = []
        self.stops = 0

    async def set_velocity(self, velocity, gait, *, speed_ratio=None, sdk_state=None, closed_loop=False):
        self.sets.append(tuple(velocity))
        self.log.append(("set", tuple(velocity)))
        return True

    async def stop(self):
        self.stops += 1
        self.log.append(DRIVE_STOP)


def _ok_check(request):
    """A modern relay's answer to a localisation check: AMCL's pose agrees."""
    return {"outcome": "ok", "reason": None, "x": 0.0, "y": 0.0, "yaw": 0.0,
            "from": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "fit": 0.8, "settled": False}


def _unmatched_placement(request):
    """A relay with no scan yet: the operator's pose, published as given."""
    return {"matched": False, "reason": "no_scan", "x": request["x"], "y": request["y"],
            "yaw": request["yaw"], "fit": None}


class _NavRig:
    def __init__(self, make_config, *, map_id=NAV_MAP, sdk_state="balance_stand",
                 battery=80.0, accept_timeout_s=1.0, adapter=None, cmd_timeout_s=10.0,
                 clock=None, silent_goal_s=45.0, zone_gate=None, locate_check=True, nav_speed_ratio=None,
                 result_timeout_s=1.0):
        # One zone gate for the supervisor and the sender, as main builds it.
        # Default: loaded with no zones. _NO_GATE: the sender is given none.
        self.zone_gate = _zone_gate() if zone_gate is None else zone_gate
        self.proc = FakeProcess()
        # The fake child answers placements and checks the moment it reads
        # them, as the real one does once its worker is done. Replace either
        # to answer differently; one returning None never answers.
        self.check_answer = _ok_check
        self.place_answer = _unmatched_placement
        self._answer_requests()
        # One log: what the child is sent, drive stops, and robot calls.
        self.log = self.proc.log
        self.adapter = adapter or _StubAdapter(sdk_state=sdk_state)
        self.adapter.call_log = self.log
        self.battery = battery
        self.safety = SafetyManager(make_config(
            safety_min_battery_pct=15.0, safety_drive_floor_battery_pct=5.0))
        # Refreshed on every read: some of these tests jump the clock 45 s
        # for the silent-goal rule. The staleness rule has its own tests.
        self.state = LiveState(clock or time.monotonic)
        self.state.update(sdk_state, "STAND", "walk", "quad")
        self.joy_link = FakeJoyLink()
        self.joy = JoyDriver(self.joy_link, self.adapter, 2.0)
        self.position = FakePosition()
        self.drive = _NavDrive(self.log)

        async def spawn():
            return self.proc

        clock = clock or time.monotonic
        self.link = NavLink(spawn, clock=clock, ready_timeout_s=1.0, result_timeout_s=result_timeout_s)
        self.sup = NavSupervisor(
            self.link, self.drive, self.safety, self.position, self.joy, self.state,
            lambda: self.battery, period_s=0.001, clock=clock,
            zone_check=_zone_gate().check if self.zone_gate is _NO_GATE else self.zone_gate.check)
        self.statuses = []
        self.nav = NavGoalController(
            self.link, self.sup, self.drive, self.safety, self.joy, self.statuses.append,
            accept_timeout_s=accept_timeout_s, clock=clock, silent_goal_s=silent_goal_s)
        self.acks = []
        self.sender = CommandSender(
            self.adapter, self.safety, self.acks.append,
            battery_percent_provider=lambda: self.battery, velocity_driver=self.drive,
            nav=self.nav, nav_map_id=map_id, cmd_timeout_s=cmd_timeout_s, nav_locate_check=locate_check,
            nav_speed_ratio=nav_speed_ratio,
            **({} if self.zone_gate is _NO_GATE else {"nav_zone_gate": self.zone_gate}))

    def _answer_requests(self):
        import json

        write = self.proc.stdin.write

        def answering_write(data):
            write(data)
            sent = json.loads(data)
            if "locate_check" in sent:
                answer = self.check_answer(sent["locate_check"])
                if answer is not None:
                    self.proc.say({"locate_result": {"id": sent["locate_check"]["id"], **answer}})
            elif "initial_pose" in sent:
                answer = self.place_answer(sent["initial_pose"])
                if answer is not None:
                    self.proc.say({"initial_pose_result": {"id": sent["initial_pose"]["id"], **answer}})

        self.proc.stdin.write = answering_write

    def checks(self):
        return [entry["locate_check"] for entry in self.proc.sent() if "locate_check" in entry]

    async def start(self):
        # The real child reports scan ages from the start; without one every
        # goal is refused scan_stale (nav_supervisor's scan rule). Said before
        # ready, so it has landed by the time start() returns.
        self.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
        self.proc.say({"ready": True})
        await self.link.start()
        return self

    def goals(self):
        return [entry["goal"] for entry in self.proc.sent() if "goal" in entry]

    def initial_poses(self):
        return [entry["initial_pose"] for entry in self.proc.sent() if "initial_pose" in entry]

    async def answer(self, word, goal=None):
        self.proc.say({"goal_state": word, "goal": self.link.goal_seq if goal is None else goal})
        await _nav_settle()

    async def send(self, command_type, who="operator-1", params=None, command_id="cmd-1"):
        return await self.sender.handle_command(Command(
            command_id=command_id, robot_id="robot-dev-01", type=command_type,
            label=command_type, params=params, initiated_by=who))

    def goto_task(self, goal_id="goal-1", who="operator-1", **params):
        p = {"x_m": 1.5, "y_m": -2.0, "yaw_rad": None, "map_id": NAV_MAP, "floor_id": "f1"}
        p.update(params)
        return asyncio.ensure_future(self.send("NAV_GOTO", who, p, goal_id))

    async def until_goal_sent(self, count, task=None):
        for _ in range(200):
            if len(self.goals()) >= count or (task is not None and task.done()):
                return
            await asyncio.sleep(0)
        raise AssertionError("the goal never reached the child")

    async def goto(self, goal_id="goal-1", who="operator-1", accept=True, **params):
        """NAV_GOTO, with Nav2 accepting it unless accept=False."""
        before = len(self.goals())
        task = self.goto_task(goal_id, who, **params)
        if accept:
            await self.until_goal_sent(before + 1, task)
            if not task.done():
                await self.answer("accepted")
        return await task


def _reset_params(**over):
    p = {"x_m": 3.0, "y_m": 4.0, "heading_deg": 90.0, "map_id": NAV_MAP, "floor_id": "f1"}
    p.update(over)
    return p


async def nav_rig(make_config, **kwargs):
    return await _NavRig(make_config, **kwargs).start()


# --- starting a goal ------------------------------------------------------------


async def test_nav_goto_sends_the_goal_and_acquires_nav_ownership(make_config):
    rig = await nav_rig(make_config)
    cmd = await rig.goto(yaw_rad=0.5)

    # The ack completes once Nav2 accepts -- never held open for the walk.
    assert cmd.current_stage == "execution_completed"
    assert rig.goals() == [{"x": 1.5, "y": -2.0, "yaw": 0.5, "id": 1}]
    assert rig.safety.control_owner == "nav:goal-1"
    assert rig.sup.armed
    status = rig.nav.status
    assert (status.goal_id, status.state, status.map_id) == ("goal-1", "active", NAV_MAP)
    assert (status.x_m, status.y_m, status.yaw_rad, status.reason) == (1.5, -2.0, 0.5, None)
    assert rig.statuses[-1] == status


async def test_nav_goto_arms_the_supervisor_only_once_nav2_has_accepted(make_config):
    rig = await nav_rig(make_config)
    task = rig.goto_task()
    await rig.until_goal_sent(1, task)
    assert not rig.sup.armed and not task.done()
    await rig.answer("accepted")
    assert (await task).current_stage == "execution_completed"
    assert rig.sup.armed


@pytest.mark.parametrize("setup,reason", [
    (lambda r: setattr(r.position, "quality", "lost"), "localization_lost"),
    (lambda r: setattr(r.joy_link, "remote", True), "joy_unusable: remote active"),
    (lambda r: r.state.update("stand_down", "STAND", "walk", "quad"), "joy_unusable: robot in stand_down"),
    # The sender's own hold while a run exists (without a run it is handed
    # over; another person's hold is refused by the gate first).
    (lambda r: (r.sender.attach_mission_executor(_RunExecutor("paused")),
                r.safety.acquire_control("operator-1")), "operator_has_control"),
])
async def test_nav_goto_is_refused_when_the_supervisor_refuses(make_config, setup, reason):
    rig = await nav_rig(make_config)
    setup(rig)
    owner = rig.safety.control_owner
    cmd = await rig.goto(accept=False)

    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason == f"REJECTED_NAV_REFUSED: {reason}"
    assert rig.goals() == []
    assert rig.safety.control_owner == owner and not rig.sup.armed
    assert rig.statuses == []


async def test_nav_goto_is_new_work_for_the_battery(make_config):
    """Above the drive floor the supervisor alone would let it walk; a goal is
    new work, so the 15 % threshold refuses it first."""
    rig = await nav_rig(make_config, battery=10.0)
    cmd = await rig.goto(accept=False)
    assert cmd.failure_reason == "REJECTED_LOW_BATTERY"
    assert rig.goals() == []


async def test_nav_goto_is_refused_when_the_map_id_does_not_match(make_config):
    """The console holds a stale map: refuse rather than walk in the wrong frame."""
    rig = await nav_rig(make_config)
    cmd = await rig.goto(accept=False, map_id="map-old")
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH: ")
    assert "map-old" in cmd.failure_reason and NAV_MAP in cmd.failure_reason
    assert rig.goals() == [] and rig.safety.control_owner is None


async def test_nav_without_a_configured_map_fails_closed(make_config):
    rig = await nav_rig(make_config, map_id="")
    goto = await rig.goto(accept=False)
    reset = await rig.send("RESET_POSITION", params=_reset_params())
    for cmd in (goto, reset):
        assert cmd.failure_reason.startswith("REJECTED_NAV_NO_MAP: "), cmd.failure_reason
        assert "NAV_MAP_ID" in cmd.failure_reason
    assert rig.proc.sent() == []


# --- NAV_GOTO and the map's zones (nav_zones.py) -----------------------------------
#
# The lidar cannot see a drop: a goal point in a no-go zone, outside the site
# boundary, or with no zones loaded is refused before anything reaches Nav2.

# The default goal is (1.5, -2.0).
AROUND_GOAL = ((1.0, -3.0), (2.0, -3.0), (2.0, -1.0), (1.0, -1.0))
WEST_OF_GOAL = ((-1.0, -3.0), (1.0, -3.0), (1.0, -1.0), (-1.0, -1.0))   # edge 0.5 m from it
SITE = ((-9.0, -9.0), (9.0, -9.0), (9.0, 9.0), (-9.0, 9.0))


def _assert_nothing_started(rig):
    assert rig.goals() == [] and rig.safety.control_owner is None
    assert rig.statuses == [] and not rig.sup.armed


async def test_nav_goto_into_a_no_go_zone_is_refused(make_config):
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("stairs", "no_go", "Stairs down", AROUND_GOAL)))
    cmd = await rig.goto(accept=False)
    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason == "REJECTED_NAV_GOAL_IN_NO_GO_ZONE: Stairs down"
    _assert_nothing_started(rig)


async def test_nav_goto_within_the_margin_of_a_no_go_zone_is_refused(make_config):
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("ledge", "no_go", "", WEST_OF_GOAL)))
    cmd = await rig.goto(accept=False, x_m=1.35)   # 0.35 m from the edge
    assert cmd.failure_reason == "REJECTED_NAV_GOAL_IN_NO_GO_ZONE: ledge"
    _assert_nothing_started(rig)


async def test_nav_goto_just_beyond_the_margin_is_accepted(make_config):
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("ledge", "no_go", "", WEST_OF_GOAL),
                                                          ("site", "geofence", "Site", SITE)))
    cmd = await rig.goto()   # 0.5 m from the ledge, well inside the site
    assert cmd.current_stage == "execution_completed"
    assert rig.goals() == [{"x": 1.5, "y": -2.0, "yaw": None, "id": 1}]


async def test_nav_goto_outside_the_geofence_is_refused(make_config):
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("site", "geofence", "Site", SITE)))
    cmd = await rig.goto(accept=False, x_m=8.8)   # inside, but 0.2 m from the boundary
    assert cmd.failure_reason == "REJECTED_NAV_GOAL_OUTSIDE_GEOFENCE"
    _assert_nothing_started(rig)


async def test_nav_goto_with_the_zones_not_loaded_is_refused(make_config):
    rig = await nav_rig(make_config, zone_gate=build_zone_gate("", NAV_MAP, 0.4))
    cmd = await rig.goto(accept=False)
    assert cmd.failure_reason == "REJECTED_NAV_ZONES_NOT_LOADED: NAV_ZONES_FILE is not set"
    _assert_nothing_started(rig)


async def test_nav_goto_on_a_bridge_given_no_zone_gate_is_refused(make_config):
    # Fail closed: nav running without a gate cannot start a goal past the zones.
    rig = await nav_rig(make_config, zone_gate=_NO_GATE)
    cmd = await rig.goto(accept=False)
    assert cmd.failure_reason.startswith("REJECTED_NAV_ZONES_NOT_LOADED: ")
    _assert_nothing_started(rig)


async def test_the_map_is_checked_before_the_zones(make_config):
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("stairs", "no_go", "Stairs", AROUND_GOAL)))
    cmd = await rig.goto(accept=False, map_id="map-old")
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH: ")


async def test_reset_position_inside_a_no_go_zone_is_accepted_and_then_nav_refuses_to_walk(make_config):
    """Placing the robot's estimate where it really stands must always work,
    even in a zone; walking out is then for a person, not for Nav2."""
    around_reset = ((2.0, 3.0), (4.0, 3.0), (4.0, 5.0), (2.0, 5.0))   # RESET's point is (3, 4)
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("dock", "no_go", "Loading dock", around_reset)))
    cmd = await rig.send("RESET_POSITION", params=_reset_params())
    assert cmd.current_stage == "execution_completed"
    assert len(rig.initial_poses()) == 1

    rig.position.x_m, rig.position.y_m = 3.0, 4.0   # AMCL now has the robot there
    goto = await rig.goto(accept=False)              # the goal itself is clear
    assert goto.failure_reason == "REJECTED_NAV_REFUSED: in_no_go_zone: Loading dock"
    _assert_nothing_started(rig)


async def test_a_bridge_with_nav_off_is_unaffected_by_zones(make_config):
    from test_position_provider import _frame
    position = DeadReckoningPositionProvider()
    position.update(_frame(x=1.0, y=1.0, yaw_rad=0.0))
    refusing = build_zone_gate("", NAV_MAP, 0.4)
    sender, acks = _plain_sender(make_config, position=position, nav_zone_gate=refusing)
    await sender.handle_command(_command(
        "NAV_GOTO", {"x_m": 1.0, "y_m": 2.0, "map_id": NAV_MAP, "floor_id": "f1"}))
    assert acks[-1].failure_reason.startswith("REJECTED_NAV_DISABLED: ")
    await sender.handle_command(_command("RESET_POSITION", _reset_params()))
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.parametrize("params", [
    {"x_m": "NaN"}, {"x_m": True}, {"y_m": None}, {"yaw_rad": float("inf")}, {"map_id": None},
])
async def test_nav_goto_revalidates_its_params_on_the_bridge(make_config, params):
    """The backend publishes the raw dict; the bridge is the boundary."""
    rig = await nav_rig(make_config)
    cmd = await rig.goto(accept=False, **params)
    assert cmd.failure_reason.startswith("REJECTED_INVALID_PARAMS: "), cmd.failure_reason
    assert rig.goals() == []


async def test_nav_goto_sends_numbers_even_when_the_console_sent_strings(make_config):
    rig = await nav_rig(make_config)
    cmd = await rig.goto(x_m="1.25", y_m="-0.5")
    assert cmd.current_stage == "execution_completed"
    assert rig.goals()[0]["x"] == 1.25 and rig.goals()[0]["y"] == -0.5


async def test_a_mission_nav_goto_with_no_run_behind_it_is_refused(make_config):
    """Since 0.0.16 the gate lets a mission's NAV_GOTO through (a route's
    NavStep is sent as one), but only its active, unpaused run may dispatch it.
    A program CommandStep(NAV_GOTO) is still refused at START_MISSION."""
    rig = await nav_rig(make_config)
    cmd = await rig.goto(who="mission:run-1", accept=False)
    assert cmd.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert rig.goals() == []


async def test_nav_goto_while_an_operator_takes_control_is_refused(make_config):
    """Between the cancel and the claim of TAKE_CONTROL nobody owns the robot;
    a goal must not slip into that window and walk off under the operator."""

    class GatedStand(_StubAdapter):
        def __init__(self):
            super().__init__(sdk_state="balance_stand")
            self.gate = asyncio.Event()
            self.entered = asyncio.Event()

        async def set_state(self, target, **_settle):
            self.entered.set()
            await self.gate.wait()
            await super().set_state(target)

    adapter = GatedStand()
    rig = await nav_rig(make_config, adapter=adapter)
    take = asyncio.ensure_future(rig.send("TAKE_CONTROL", "operator-2"))
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    cmd = await rig.goto(accept=False)
    adapter.gate.set()
    await take

    assert cmd.failure_reason.startswith("REJECTED_NOT_CONTROL_OWNER: ")
    assert rig.goals() == []
    assert rig.safety.control_owner == "operator-2"


async def test_nav2_rejecting_the_goal_fails_the_command_and_releases_control(make_config):
    rig = await nav_rig(make_config)
    task = rig.goto_task()
    await rig.until_goal_sent(1, task)
    await rig.answer("rejected")
    cmd = await task

    assert cmd.failure_reason.startswith("REJECTED_NAV2_REJECTED: ")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", "nav2_rejected")
    await _nav_settle()
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_no_answer_from_nav2_fails_closed_and_cancels_the_goal(make_config):
    rig = await nav_rig(make_config, accept_timeout_s=0.05)
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason.startswith("REJECTED_NAV2_NO_RESPONSE: ")
    assert CANCEL in rig.log
    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", "nav2_no_response")
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_a_goal_whose_command_times_out_waiting_for_nav2_lets_go(make_config):
    """The command budget can end the wait before Nav2 answers: the goal must
    not be left holding control, or running in Nav2, with nobody waiting."""
    rig = await nav_rig(make_config, cmd_timeout_s=0.05, accept_timeout_s=5.0)
    cmd = await rig.goto(accept=False)
    await _nav_settle()

    assert cmd.current_stage == "timed_out"
    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", "nav_start_cancelled")
    assert CANCEL in rig.log
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_a_dead_nav_child_refuses_the_goal_with_its_reason(make_config):
    rig = await nav_rig(make_config)
    rig.proc.die(1)
    await _nav_settle()
    cmd = await rig.goto(accept=False)
    assert cmd.failure_reason.startswith("REJECTED_NAV_UNAVAILABLE: nav relay exited")
    assert rig.safety.control_owner is None


# --- how a goal ends ---------------------------------------------------------------


async def test_nav_goal_is_published_active_then_succeeded(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    await rig.answer("succeeded")
    await _nav_settle()

    assert [s.state for s in rig.statuses] == ["active", "succeeded"]
    assert rig.nav.status.reason is None and rig.nav.status.goal_id == "goal-1"
    assert DRIVE_STOP in rig.log
    assert CANCEL not in rig.log  # the goal is over; nothing to cancel
    assert rig.safety.control_owner is None and not rig.sup.armed and not rig.nav.active


async def test_a_nav2_abort_is_published_with_its_reason(make_config):
    # Held stuck first (0.0.27); the "stop" policy then ends it as before.
    rig = await nav_rig(make_config)
    rig.nav.stuck_policy = lambda: "stop"
    await rig.goto()
    await rig.answer("aborted")
    await _nav_settle()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "nav2_aborted")
    assert rig.safety.control_owner is None


async def test_nav_goal_is_published_refused_with_the_supervisors_reason(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    rig.position.quality = "lost"
    await rig.sup.tick()
    await _nav_settle()

    assert [s.state for s in rig.statuses] == ["active", "refused"]
    assert rig.nav.status.reason == "localization_lost"
    assert DRIVE_STOP in rig.log and CANCEL in rig.log  # the supervisor's own stop
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_a_stale_terminal_word_never_ends_the_next_goal(make_config):
    """Decision 5: the "succeeded" of goal 1, already in the pipe when goal 2
    was sent, must not read as goal 2 arriving."""
    rig = await nav_rig(make_config)
    await rig.goto("goal-1")
    task = rig.goto_task("goal-2", x_m=5.0)
    await rig.until_goal_sent(2, task)
    await rig.answer("succeeded", goal=1)  # the old goal's word, late

    assert not task.done()
    assert rig.nav.status.goal_id == "goal-2" and rig.nav.status.state == "active"
    assert rig.safety.control_owner == "nav:goal-2"
    await rig.answer("accepted")
    assert (await task).current_stage == "execution_completed"
    assert rig.nav.status.state == "active"


async def test_a_new_goal_replaces_the_one_walking(make_config):
    rig = await nav_rig(make_config)
    await rig.goto("goal-1")
    task = rig.goto_task("goal-2", x_m=5.0)
    await rig.until_goal_sent(2, task)
    # Nav2 is still steering the OLD goal until it accepts the new one: nothing
    # it sends may be forwarded meanwhile.
    assert not rig.sup.armed
    await rig.answer("accepted")
    cmd = await task

    assert cmd.current_stage == "execution_completed"
    assert rig.safety.control_owner == "nav:goal-2" and rig.sup.armed
    assert [(s.goal_id, s.state, s.reason) for s in rig.statuses] == [
        ("goal-1", "active", None), ("goal-1", "canceled", "superseded"), ("goal-2", "active", None)]
    assert CANCEL not in rig.log  # Nav2 preempts; no cancel may chase the new goal


async def test_a_rejected_replacement_leaves_the_robot_undriven(make_config):
    rig = await nav_rig(make_config)
    await rig.goto("goal-1")
    task = rig.goto_task("goal-2", x_m=5.0)
    await rig.until_goal_sent(2, task)
    await rig.answer("rejected")
    cmd = await task
    await _nav_settle()

    assert cmd.failure_reason.startswith("REJECTED_NAV2_REJECTED: ")
    assert (rig.nav.status.goal_id, rig.nav.status.state) == ("goal-2", "refused")
    assert rig.statuses[-1] == rig.nav.status  # the console reads the refusal last
    assert not rig.sup.armed and rig.safety.control_owner is None
    # Nav2 may still steer the old goal; nothing it sends reaches the robot.
    rig.link.last_cmd_vel = CmdVel(0.3, 0.0, 0.0, captured_at=rig.link._clock())
    sets = list(rig.drive.sets)
    await rig.sup.tick()
    assert rig.drive.sets == sets


async def test_a_terminal_word_before_accepted_is_never_read_as_arrival(make_config):
    rig = await nav_rig(make_config)
    task = rig.goto_task()
    await rig.until_goal_sent(1, task)
    await rig.answer("succeeded")
    cmd = await task
    assert cmd.current_stage == "execution_failed"
    assert rig.nav.status.state == "aborted"
    assert rig.nav.status.reason == "nav2_unexpected_succeeded"
    assert CANCEL in rig.log


# --- stopping: each stop path cancels the goal and stops the drive itself ----------


async def test_estop_cancels_an_active_goal_and_stops_the_drive(make_config):
    """Review Focus #3: the stop cuts the drive and cancels the Nav2 goal inside
    the E-Stop handler -- not on the next supervisor tick, which a walk switch
    can block for seconds."""
    rig = await nav_rig(make_config)
    await rig.goto()
    rig.log.clear()
    cmd = await rig.send("ESTOP", "operator-9")

    assert cmd.current_stage == "execution_completed"
    # Already done when the handler returns, in this order: the drive, the
    # robot, then the Nav2 goal -- emergency never waits on the relay child.
    assert rig.log.index(DRIVE_STOP) < rig.log.index(("set_state", "emergency")) < rig.log.index(CANCEL)
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "estop")
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_estop_disarms_nav_and_latches_before_it_awaits_anything(make_config):
    """Nothing may be forwarded while the E-Stop is on its way to the robot:
    at E-Stop's first await (the early drive stop) nav is already disarmed
    and the latch set, and the robot has not yet been asked anything."""
    seen_at_first_await = []

    class ProbedDrive(_NavDrive):
        async def stop(self):
            if not seen_at_first_await:
                seen_at_first_await.append(
                    (rig.sup.armed, rig.safety.estop_active, ("get_sdk_state",) in rig.log))
            await super().stop()

    class LoggedState(_StubAdapter):
        async def get_sdk_state(self):
            self.call_log.append(("get_sdk_state",))
            return await super().get_sdk_state()

    rig = await nav_rig(make_config, adapter=LoggedState(sdk_state="balance_stand"))
    rig.drive.__class__ = ProbedDrive
    await rig.goto()
    assert rig.sup.armed
    rig.log.clear()
    await rig.send("ESTOP", "operator-9")
    assert seen_at_first_await == [(False, True, False)]


async def test_estop_pauses_a_mission_run_before_it_asks_the_robot_anything(make_config):
    """The latch is set before get_sdk_state now, so a step dispatched while
    the robot is slow to answer is refused REJECTED_ESTOP. The run is paused
    first (2026-11-26; it used to be ended `estop`), so that refusal is read
    as a step to redo, never as a failed step."""

    class LoggedState(_StubAdapter):
        async def get_sdk_state(self):
            self.call_log.append(("get_sdk_state",))
            return await super().get_sdk_state()

    adapter = LoggedState(sdk_state="walk")
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda _a: None,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor(adapter)
    sender.attach_mission_executor(executor)
    await sender.handle_command(_command("ESTOP"))
    assert adapter.call_log[0] == ("executor", "pause_for_estop")
    # Then the motion is cut, and the robot is never asked its state at all:
    # nothing on the E-Stop path reads it (2026-11-10 audit follow-up).
    assert adapter.call_log[1] == ("cancel_motions", "E-Stop")
    assert ("get_sdk_state",) not in adapter.call_log
    assert adapter.call_log[-1] == ("set_state", "emergency")


async def test_estop_stops_nav_while_the_robot_is_slow_to_answer(make_config):
    """Review Focus #3. A state query is a gRPC round trip measured at 3 s when
    the robot does not answer, and /joy is DDS, independent of gRPC, so a
    still-armed supervisor would keep driving through it. Since the 2026-11-10
    follow-up E-Stop does not ask at all: with every state query stuck, nav
    is stopped and `emergency` reaches the robot anyway."""

    class SlowState(_StubAdapter):
        def __init__(self):
            super().__init__(sdk_state="balance_stand")
            self.gate = asyncio.Event()
            self.gate.set()
            self.entered = asyncio.Event()

        async def get_sdk_state(self):
            self.entered.set()
            await self.gate.wait()
            return await super().get_sdk_state()

    adapter = SlowState()
    rig = await nav_rig(make_config, adapter=adapter)
    await rig.goto()
    assert rig.sup.armed
    adapter.gate.clear()  # from here no state query is ever answered
    adapter.entered.clear()
    rig.log.clear()
    cmd = await asyncio.wait_for(rig.send("ESTOP", "operator-9"), 1.0)

    assert not adapter.entered.is_set()  # never asked
    assert not rig.sup.armed
    assert rig.safety.estop_active
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "estop")
    rig.link.last_cmd_vel = CmdVel(0.3, 0.0, 0.0, captured_at=rig.link._clock())
    sets = list(rig.drive.sets)
    await rig.sup.tick()
    assert rig.drive.sets == sets  # not one more sample goes out
    adapter.gate.set()
    assert cmd.current_stage == "execution_completed"
    assert rig.log.index(DRIVE_STOP) < rig.log.index(("set_state", "emergency")) < rig.log.index(CANCEL)
    assert rig.safety.control_owner is None


async def test_estop_reaches_the_robot_promptly_when_the_nav_child_is_wedged(make_config, monkeypatch):
    """A relay child that stops reading must not hold back `emergency`."""
    monkeypatch.setattr(nav_link, "WRITE_TIMEOUT_S", 0.3)
    rig = await nav_rig(make_config)
    await rig.goto()
    rig.proc.stdin.stall = True  # every drain now hangs until the link gives up
    loop = asyncio.get_running_loop()
    started = loop.time()
    estop = asyncio.ensure_future(rig.send("ESTOP", "operator-9"))
    while ("set_state", "emergency") not in rig.log:
        assert loop.time() - started < 0.5, "emergency waited on the nav cancel"
        await asyncio.sleep(0.005)
    assert not estop.done()  # still waiting on the wedged child -- after emergency
    cmd = await estop
    assert cmd.current_stage == "execution_completed"
    assert rig.log.index(("set_state", "emergency")) < rig.log.index(CANCEL)
    assert not rig.link.available  # the link gave up on the child and killed it


async def test_estop_with_no_goal_still_sends_a_defensive_nav2_cancel_after_emergency(make_config):
    """Final review M2: the child can hold a Nav2 goal this side has let go of
    (a replacement that was refused or never sent). E-Stop cancels it anyway,
    as NAV_CANCEL does -- after `emergency`, never before it."""
    rig = await nav_rig(make_config)
    cmd = await rig.send("ESTOP", "operator-9")
    assert cmd.current_stage == "execution_completed"
    assert CANCEL in rig.log
    assert rig.log.index(("set_state", "emergency")) < rig.log.index(CANCEL)


estop_logger = _logging.getLogger("robot_bridge.dobot_adapter")
# estop_marks.ESTOP_MARK_FORMAT, as scripts/estop_stop_time.py reads it.
MARK_RE = _re.compile(r"estop timing: (\w+) mono=")


class _SettlingEmergency(_StubAdapter):
    """set_state as the real adapter does it for `emergency`: the
    sdk_emergency_sent mark, the call handed to the stop executor (a real
    suspension), then the settle the SDK budgets after every switch -- held
    here until the test lets it go -- and sdk_emergency_returned."""

    def __init__(self):
        super().__init__(sdk_state="balance_stand")
        self.settle = asyncio.Event()
        self.settle.set()

    async def set_state(self, target, **_settle):
        if target != "emergency":
            return await super().set_state(target)
        estop_marks.mark(estop_logger, estop_marks.SDK_EMERGENCY_SENT)
        self.call_log.append(("set_state", target))
        self.set_state_calls.append(target)
        await asyncio.sleep(0)  # the stop executor runs the call
        estop_marks.mark(estop_logger, estop_marks.SDK_EMERGENCY_RETURNED)
        await self.settle.wait()  # set_state's 2 s settle
        self.call_log.append(("settled", target))


def _marks(caplog):
    return [m.group(1) for m in (MARK_RE.search(r.getMessage()) for r in caplog.records) if m]


async def test_estop_sends_the_nav2_cancel_right_after_emergency_not_after_the_settle(make_config, caplog):
    """2026-12-10, rover-jetson 20:21:42: nav2_cancel_done came 2.28 s after
    the ESTOP because it waited for set_state's settle. Nothing Nav2 computes
    reaches the robot once nav is disarmed at `handled`, but the goal itself
    should end with the E-Stop. Now the cancel goes as soon as `emergency` has
    gone out -- never before it, and never holding it up -- and the marks run
    handled, early_cuts_done, sdk_emergency_sent, then the cancel, all while
    the settle is still going."""
    adapter = _SettlingEmergency()
    rig = await nav_rig(make_config, adapter=adapter)
    await rig.goto()
    rig.log.clear()
    adapter.settle.clear()
    caplog.set_level(_logging.INFO)

    estop = asyncio.ensure_future(rig.send("ESTOP", "operator-9"))
    # Wait for the cancel to have gone out AND finished (its done mark): on
    # Python 3.10 the mark lands a loop turn after the cancel is logged.
    for _ in range(2000):
        if CANCEL in rig.log and estop_marks.NAV2_CANCEL_DONE in _marks(caplog):
            break
        await asyncio.sleep(0.001)
    # The cancel is out while the settle has not ended.
    assert CANCEL in rig.log and ("settled", "emergency") not in rig.log
    assert not estop.done()
    assert rig.log.index(DRIVE_STOP) < rig.log.index(("set_state", "emergency")) < rig.log.index(CANCEL)
    marks = _marks(caplog)
    assert marks[:3] == [estop_marks.HANDLED, estop_marks.EARLY_CUTS_DONE, estop_marks.SDK_EMERGENCY_SENT]
    assert estop_marks.NAV2_CANCEL_DONE in marks
    assert marks.index(estop_marks.SDK_EMERGENCY_SENT) < marks.index(estop_marks.NAV2_CANCEL_DONE)

    adapter.settle.set()
    cmd = await estop
    assert cmd.current_stage == "execution_completed"
    assert rig.log.count(CANCEL) == 1  # once, not again after the settle
    assert _marks(caplog).count(estop_marks.NAV2_CANCEL_DONE) == 1
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "estop")


async def test_estop_whose_emergency_fails_still_cancels_the_nav2_goal(make_config):
    class FailingEmergency(_StubAdapter):
        async def set_state(self, target, **_settle):
            await super().set_state(target)
            if target == "emergency":
                raise SdkExecutionError("set_state(emergency) failed")

    rig = await nav_rig(make_config, adapter=FailingEmergency(sdk_state="balance_stand"))
    await rig.goto()
    rig.log.clear()
    await rig.send("ESTOP", "operator-9")
    assert rig.log.index(("set_state", "emergency")) < rig.log.index(CANCEL)
    assert rig.log.count(CANCEL) == 1


async def test_estop_with_the_nav_child_down_still_reaches_the_robot(make_config):
    rig = await nav_rig(make_config)
    rig.proc.die(1)
    await _nav_settle()
    cmd = await rig.send("ESTOP", "operator-9")
    assert cmd.current_stage == "execution_completed"
    assert ("set_state", "emergency") in rig.log
    assert CANCEL not in rig.log


async def test_estop_is_accepted_while_nav_owns_control(make_config):
    """E-Stop is never gated by ownership."""
    rig = await nav_rig(make_config)
    await rig.goto()
    assert rig.safety.control_owner == "nav:goal-1"
    cmd = await rig.send("ESTOP", "someone-else")
    assert cmd.current_stage == "execution_completed"
    assert rig.adapter.set_state_calls[-1] == "emergency"


async def test_estop_while_nav2_has_not_answered_ends_the_goal(make_config):
    rig = await nav_rig(make_config)
    task = rig.goto_task()
    await rig.until_goal_sent(1, task)
    await rig.send("ESTOP", "operator-9")
    cmd = await task
    assert cmd.current_stage == "execution_failed"
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "estop")
    assert CANCEL in rig.log and not rig.sup.armed


async def test_take_control_cancels_an_active_goal(make_config):
    """Review Focus #4: the operator wins -- goal cancelled, nav ownership
    dropped, and DRIVE takes the channel."""
    rig = await nav_rig(make_config)
    await rig.goto()
    rig.log.clear()
    cmd = await rig.send("TAKE_CONTROL", "operator-2")

    assert cmd.current_stage == "execution_completed"
    assert rig.safety.control_owner == "operator-2"
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator_took_control")
    # The rig's robot is at balance_stand, so only the gait is sent.
    assert rig.log.index(DRIVE_STOP) < rig.log.index(CANCEL) < rig.log.index(("set_state", "walk"))
    assert not rig.sup.armed
    # The operator now drives: DRIVE is theirs.
    drive = await rig.send("DRIVE", "operator-2", {"vx": 0.3})
    assert drive.current_stage == "execution_completed"
    assert rig.drive.sets[-1] == (0.3, 0.0, 0.0)


async def test_release_control_ends_an_active_goal(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    cmd = await rig.send("RELEASE_CONTROL", "operator-2")
    assert cmd.current_stage == "execution_completed"
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "release_control")
    assert DRIVE_STOP in rig.log and CANCEL in rig.log
    assert rig.safety.control_owner is None


async def test_nav_cancel_ends_the_goal_for_anyone(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    cmd = await rig.send("NAV_CANCEL", "operator-9")
    assert cmd.current_stage == "execution_completed"
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator")
    assert rig.log.index(DRIVE_STOP) < rig.log.index(CANCEL)
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_nav_cancel_is_accepted_while_an_operator_holds_control(make_config):
    """Stopping must never need ownership -- and with no goal walking it must
    not stop the operator's own drive either."""
    rig = await nav_rig(make_config)
    rig.safety.acquire_control("operator-1")
    cmd = await rig.send("NAV_CANCEL", "operator-2")
    assert cmd.current_stage == "execution_completed"
    assert rig.safety.control_owner == "operator-1"
    assert rig.drive.stops == 0


async def test_nav_cancel_is_accepted_under_the_estop_latch(make_config):
    rig = await nav_rig(make_config)
    await rig.send("ESTOP")
    cmd = await rig.send("NAV_CANCEL", "operator-2")
    assert cmd.current_stage == "execution_completed"


async def test_stop_all_motion_cancels_the_nav_goal(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    await rig.sender.stop_all_motion("mission pause")
    assert rig.nav.status.state == "canceled"
    assert DRIVE_STOP in rig.log and CANCEL in rig.log
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_the_handheld_remote_mid_goal_ends_it_without_waiting_for_a_tick(make_config):
    """The remote wins: the goal is cancelled, not paused, by the controller's
    own check -- which runs even while a supervisor tick is stuck in a walk switch."""
    rig = await nav_rig(make_config)
    await rig.goto()
    rig.joy_link.remote = True
    await rig.nav.check_once()

    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", "joy_unusable: remote active")
    assert rig.log.index(DRIVE_STOP) < rig.log.index(CANCEL)
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_losing_the_nav_child_mid_goal_ends_the_goal(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    rig.proc.die(1)
    await _nav_settle()
    await rig.nav.check_once()
    assert rig.nav.status.state == "refused"
    assert rig.nav.status.reason.startswith("nav_link: nav relay exited")
    assert DRIVE_STOP in rig.log
    assert rig.safety.control_owner is None


class _Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


async def test_a_goal_nav2_has_gone_silent_on_ends_and_lets_go(make_config):
    """No /cmd_vel and no terminal word for NAV_SILENT_GOAL_S: the goal ends
    aborted, control is released and idle power-down can run again."""
    clock = _Clock()
    rig = await nav_rig(make_config, clock=clock, silent_goal_s=45.0)
    await rig.goto()
    clock.t += 44.0
    await rig.nav.check_once()
    assert rig.nav.active
    clock.t += 2.0
    await rig.nav.check_once()

    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "nav2_silent")
    assert rig.log.index(DRIVE_STOP) < rig.log.index(CANCEL)
    assert rig.safety.control_owner is None and not rig.sup.armed and not rig.nav.active


async def test_fresh_cmd_vel_keeps_a_long_goal_alive(make_config):
    clock = _Clock()
    rig = await nav_rig(make_config, clock=clock, silent_goal_s=45.0)
    await rig.goto()
    clock.t += 40.0
    rig.proc.say({"cmd_vel": {"vx": 0.2, "vy": 0.0, "wz": 0.0, "t": 1.0}})
    await _nav_settle()
    clock.t += 40.0  # 80 s into the walk, 40 s since Nav2 last spoke
    await rig.nav.check_once()
    assert rig.nav.active
    clock.t += 6.0
    await rig.nav.check_once()
    assert rig.nav.status.reason == "nav2_silent"


async def test_the_silence_limit_does_not_apply_before_nav2_accepts(make_config):
    """Before acceptance the accept timeout governs; the silence limit is for
    a goal that is walking."""
    clock = _Clock()
    rig = await nav_rig(make_config, clock=clock, silent_goal_s=45.0)
    task = rig.goto_task()
    await rig.until_goal_sent(1, task)
    clock.t += 100.0
    await rig.nav.check_once()
    assert rig.nav.active and not task.done()
    await rig.answer("accepted")
    assert (await task).current_stage == "execution_completed"
    await rig.nav.check_once()
    assert rig.nav.active  # the walk's silence counts from acceptance


async def test_while_a_goal_walks_only_its_stoppers_may_move_the_robot(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    drive = await rig.send("DRIVE", "operator-1", {"vx": 0.3})
    lights = await rig.send("LED_SIGNAL", "operator-1", {"pattern": "blink"})
    assert drive.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert lights.current_stage == "execution_completed"
    assert rig.nav.active


# --- RESET_POSITION: the operator places the robot ---------------------------------


async def test_reset_position_seeds_amcl_on_the_nav_map(make_config):
    rig = await nav_rig(make_config)
    cmd = await rig.send("RESET_POSITION", params=_reset_params(heading_deg=90.0))
    assert cmd.current_stage == "execution_completed"
    pose, = rig.initial_poses()
    assert (pose["x"], pose["y"]) == (3.0, 4.0)
    assert pose["yaw"] == pytest.approx(math.pi / 2)


async def test_reset_position_on_a_stale_map_is_refused(make_config):
    rig = await nav_rig(make_config)
    cmd = await rig.send("RESET_POSITION", params=_reset_params(map_id="map-old"))
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH: ")
    assert rig.initial_poses() == []


async def test_reset_position_while_a_goal_walks_is_refused(make_config):
    """Moving the believed position mid-walk would redirect the walk silently;
    the operator cancels first."""
    rig = await nav_rig(make_config)
    await rig.goto()
    cmd = await rig.send("RESET_POSITION", "operator-9", _reset_params())
    assert cmd.failure_reason.startswith("REJECTED_NAV_GOAL_ACTIVE: ")
    assert rig.initial_poses() == [] and rig.nav.active


async def test_reset_position_needs_control_when_an_operator_holds_it(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control("operator-1")
    other = await rig.send("RESET_POSITION", "operator-2", _reset_params())
    mine = await rig.send("RESET_POSITION", "operator-1", _reset_params())
    assert other.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert mine.current_stage == "execution_completed"


# --- nav disabled: an un-updated device -------------------------------------------


def _plain_sender(make_config, position=None, **kwargs):
    acks = []
    sender = CommandSender(
        _StubAdapter(sdk_state="balance_stand"), SafetyManager(make_config()), acks.append,
        battery_percent_provider=lambda: 80.0, velocity_driver=_StubVelocityDriver(),
        position_provider=position, **kwargs)
    return sender, acks


@pytest.mark.parametrize("command_type,params", [
    ("NAV_GOTO", {"x_m": 1.0, "y_m": 2.0, "map_id": NAV_MAP, "floor_id": "f1"}),
    ("NAV_CANCEL", None),
])
async def test_nav_commands_are_refused_with_a_reason_when_nav_is_off(make_config, command_type, params):
    sender, acks = _plain_sender(make_config)
    await sender.handle_command(_command(command_type, params))
    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason.startswith("REJECTED_NAV_DISABLED: ")
    assert "NAV_ENABLED" in acks[-1].failure_reason


async def test_nav_commands_say_why_when_nav_is_on_but_cannot_run(make_config):
    sender, acks = _plain_sender(
        make_config, nav_unavailable_reason="nav needs DRIVE_CHANNEL=joy, not 'auto'")
    await sender.handle_command(_command(
        "NAV_GOTO", {"x_m": 1.0, "y_m": 2.0, "map_id": NAV_MAP, "floor_id": "f1"}))
    assert acks[-1].failure_reason == "REJECTED_NAV_UNAVAILABLE: nav needs DRIVE_CHANNEL=joy, not 'auto'"


async def test_reset_position_without_nav_places_the_dead_reckoning_estimate(make_config):
    from test_position_provider import _frame
    position = DeadReckoningPositionProvider()
    position.update(_frame(x=1.0, y=1.0, yaw_rad=0.0))
    sender, acks = _plain_sender(make_config, position=position)
    await sender.handle_command(_command("RESET_POSITION", _reset_params(heading_deg=180.0)))

    assert acks[-1].current_stage == "execution_completed"
    pos = position.get_position()
    assert (round(pos.x_m, 6), round(pos.y_m, 6), round(pos.heading_deg, 6)) == (3.0, 4.0, 180.0)


async def test_reset_position_without_nav_before_any_odometry_is_refused(make_config):
    sender, acks = _plain_sender(make_config, position=DeadReckoningPositionProvider())
    await sender.handle_command(_command("RESET_POSITION", _reset_params()))
    assert acks[-1].failure_reason.startswith("REJECTED_NO_ODOMETRY: ")


async def test_reset_position_without_nav_or_a_position_provider_is_refused(make_config):
    sender, acks = _plain_sender(make_config)
    await sender.handle_command(_command("RESET_POSITION", _reset_params()))
    assert acks[-1].failure_reason.startswith("REJECTED_POSITION_UNAVAILABLE: ")



# --- a fallen robot does not start driving (2026-11-10 audit) -----------------


@pytest.mark.asyncio
async def test_a_moving_drive_is_refused_while_the_robot_is_fallen(make_config):
    acks = []
    safety = SafetyManager(make_config())
    safety.posture_source = lambda: "fallen"
    driver = _StubVelocityDriver()
    sender = CommandSender(_StubAdapter(sdk_state="walk"), safety, acks.append,
                           battery_percent_provider=lambda: 80.0, velocity_driver=driver)

    await sender.handle_command(_command("DRIVE", params={"vx": 0.3, "gait": "walk"}))
    assert acks[-1].current_stage == "execution_failed"
    assert acks[-1].failure_reason == "REJECTED_ROBOT_FALLEN"

    await sender.handle_command(_command("DRIVE", params={"vx": 0.0, "gait": "walk"}))
    assert acks[-1].current_stage == "execution_completed"
    assert driver.setpoints == [((0.0, 0.0, 0.0), "walk")]  # only the stop reached it
    await sender.handle_command(_command("ESTOP"))
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_an_unknown_posture_drives_as_before(make_config):
    acks = []
    driver = _StubVelocityDriver()
    sender = CommandSender(_StubAdapter(sdk_state="walk"), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0, velocity_driver=driver)
    await sender.handle_command(_command("DRIVE", params={"vx": 0.3, "gait": "walk"}))
    assert acks[-1].current_stage == "execution_completed"


@pytest.mark.asyncio
@pytest.mark.parametrize("command_type, params", [
    ("LINE_WALK", {"direction": "forward", "distance": 0.3}),
    ("ROTATE", {"direction": "left", "angle": 30.0}),
    ("CIRCLE", {"direction": "left", "turns": 1}),
    ("VELOCITY_SEQUENCE", {"steps": [[0.2, 0.0, 0.0, 1.0]], "gait": "walk"}),
    ("DYNAMIC_POSE", {"duration": 2.0, "pitch_deg": 5.0}),
])
async def test_a_fallen_robot_is_never_sent_a_walk_or_a_leg_motion(make_config, command_type, params):
    acks = []
    safety = SafetyManager(make_config())
    safety.posture_source = lambda: "fallen"
    adapter = _StubAdapter(sdk_state="balance_stand")
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command(command_type, params=params))

    assert acks[-1].failure_reason == "REJECTED_ROBOT_FALLEN"
    assert adapter.line_walk_calls == adapter.rotate_calls == adapter.circle_calls == []
    assert adapter.velocity_sequence_calls == adapter.dynamic_pose_calls == []


@pytest.mark.asyncio
async def test_a_fallen_robot_can_still_be_taken_over_and_stood_up(make_config):
    acks = []
    safety = SafetyManager(make_config())
    safety.posture_source = lambda: "fallen"
    adapter = _StubAdapter(sdk_state="stand_down")
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))
    assert acks[-1].current_stage == "execution_completed"
    safety.release_control()
    await sender.handle_command(_command("SET_STATE", params={"state": "recovery"}))
    assert acks[-1].current_stage == "execution_completed"
    assert adapter.set_state_calls[-1] == "recovery"


# --- route missions (0.0.16): what START_MISSION refuses, and RESUME -----------


def _start(steps):
    return _command("START_MISSION", params={"run_id": "r1", "steps": steps})


LINE_WALK_STEP = {"kind": "command", "blockId": "w", "label": "w", "type": "LINE_WALK",
                  "params": {"direction": "forward", "distance": 1.0}}


@pytest.mark.asyncio
async def test_blind_motion_is_allowed_on_a_bridge_without_nav(make_config):
    """REJECTED_BLIND_MOTION is a nav bridge's rule only (Decision 8)."""
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)
    await sender.handle_command(_start([LINE_WALK_STEP]))
    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason


@pytest.mark.asyncio
async def test_an_unknown_step_kind_is_refused_before_anything_moves(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)
    await sender.handle_command(_start([{"kind": "teleport", "blockId": "t", "label": "t"}]))
    assert acks[-1].failure_reason.startswith("REJECTED_INVALID_PROGRAM: ")
    assert executor.calls == []


@pytest.mark.asyncio
async def test_a_route_on_a_bridge_without_nav_is_refused(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)
    leg = {"kind": "navigate", "blockId": "wp:a:go", "label": "a", "waypointId": "a",
           "goal": {"x_m": 1.0, "y_m": 0.0, "yaw_rad": None, "map_id": "m", "floor_id": "0"}}
    await sender.handle_command(_start([leg]))
    assert acks[-1].failure_reason.startswith("REJECTED_NAV_DISABLED: ")
    assert executor.calls == []


@pytest.mark.asyncio
async def test_resume_without_a_mission_executor_fails_with_a_reason(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    await sender.handle_command(_command("RESUME", params={"run_id": "r1"}))
    assert acks[-1].current_stage == "execution_failed"
    assert "mission runs are not available" in acks[-1].failure_reason


# =============================================================================
# Scan-match localisation (2026-11-11): what Set position reports, and the
# pre-walk check NAV_GOTO must pass. The relay child's matching itself is in
# test_scan_locate.py; here its answers are scripted.
# =============================================================================

import logging  # noqa: E402

from command_sender import placement_result  # noqa: E402
from nav_link import PlacedPose  # noqa: E402

# The console is written against exactly this (brief, 2026-11-11). The
# operator dragged the robot to (-0.37, -0.79) facing 23.1 deg; the scan
# found it at (1.43, -0.79) facing -52.5 deg -- the 1.8 m / 75 deg case.
CONSOLE_EXAMPLE = {"locate": {"outcome": "corrected", "reason": None, "x_m": 1.43, "y_m": -0.79,
                              "heading_deg": -52.5, "moved_m": 1.8, "turned_deg": -75.6, "fit": 0.85}}


def _matched(x, y, heading_deg, fit):
    return lambda request: {"matched": True, "reason": None, "x": x, "y": y,
                            "yaw": math.radians(heading_deg), "fit": fit}


def test_the_placement_result_is_exactly_what_the_console_reads():
    placed = PlacedPose(True, None, 1.4312, -0.7896, math.radians(-52.47), 0.8512)
    result = placement_result(-0.37, -0.79, 23.1, placed)
    assert result == CONSOLE_EXAMPLE
    assert list(result) == ["locate"]
    assert list(result["locate"]) == list(CONSOLE_EXAMPLE["locate"])


async def test_reset_position_reports_a_correction_in_the_ack(make_config):
    rig = await nav_rig(make_config)
    rig.place_answer = _matched(1.4312, -0.7896, -52.47, 0.8512)
    cmd = await rig.send("RESET_POSITION", params=_reset_params(x_m=-0.37, y_m=-0.79, heading_deg=23.1))
    assert cmd.current_stage == "execution_completed"
    assert cmd.result == CONSOLE_EXAMPLE
    # The operator's pose is what was sent; the relay placed the match.
    pose, = rig.initial_poses()
    assert (pose["x"], pose["y"]) == (-0.37, -0.79)


async def test_a_match_close_to_the_operators_pose_is_confirmed_and_snapped(make_config):
    rig = await nav_rig(make_config)
    rig.place_answer = _matched(3.1, 3.95, 95.0, 0.9)        # 0.11 m and 5 deg off
    cmd = await rig.send("RESET_POSITION", params=_reset_params(heading_deg=90.0))
    assert cmd.result == {"locate": {"outcome": "confirmed", "reason": None, "x_m": 3.1, "y_m": 3.95,
                                     "heading_deg": 95.0, "moved_m": 0.11, "turned_deg": 5.0, "fit": 0.9}}


@pytest.mark.parametrize("reason", ["no_scan", "no_map", "poor_fit", "ambiguous"])
async def test_an_unmatched_placement_is_unconfirmed_with_its_reason(make_config, reason):
    rig = await nav_rig(make_config)
    fit = None if reason in ("no_scan", "no_map") else 0.31
    rig.place_answer = lambda r: {"matched": False, "reason": reason, "x": r["x"], "y": r["y"],
                                  "yaw": r["yaw"], "fit": fit}
    cmd = await rig.send("RESET_POSITION", params=_reset_params(heading_deg=270.0))
    assert cmd.current_stage == "execution_completed"
    assert cmd.result == {"locate": {"outcome": "unconfirmed", "reason": reason, "x_m": 3.0, "y_m": 4.0,
                                     "heading_deg": -90.0, "moved_m": 0.0, "turned_deg": 0.0, "fit": fit}}


async def test_a_placement_the_relay_never_answers_is_unconfirmed_not_failed(make_config):
    rig = await nav_rig(make_config, result_timeout_s=0.05)
    rig.place_answer = lambda request: None
    cmd = await rig.send("RESET_POSITION", params=_reset_params())
    assert cmd.current_stage == "execution_completed"
    assert cmd.result["locate"]["outcome"] == "unconfirmed"
    assert cmd.result["locate"]["reason"] == "unavailable"
    assert cmd.result["locate"]["fit"] is None


async def test_reset_position_without_nav_has_no_locate_result(make_config):
    from test_position_provider import _frame
    position = DeadReckoningPositionProvider()
    position.update(_frame(x=1.0, y=1.0, yaw_rad=0.0))
    sender, acks = _plain_sender(make_config, position=position)
    await sender.handle_command(_command("RESET_POSITION", _reset_params()))
    assert acks[-1].current_stage == "execution_completed"
    assert acks[-1].result is None


@pytest.mark.parametrize("operator,match,turned", [
    (170.0, -170.0, 20.0),      # across +-180: the short way round
    (-170.0, 170.0, -20.0),
    (0.0, 180.0, 180.0),        # (-180, 180]: never -180
])
def test_turned_deg_is_signed_and_wrapped(operator, match, turned):
    result = placement_result(0.0, 0.0, operator, PlacedPose(True, None, 0.0, 0.0, math.radians(match), 0.9))
    assert result["locate"]["turned_deg"] == turned
    assert -180.0 < result["locate"]["heading_deg"] <= 180.0


# --- the pre-walk check ---------------------------------------------------------------


async def test_nav_goto_checks_localisation_before_the_goal_reaches_nav2(make_config):
    rig = await nav_rig(make_config)
    cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed"
    sent = rig.proc.sent()
    check = next(i for i, entry in enumerate(sent) if "locate_check" in entry)
    goal = next(i for i, entry in enumerate(sent) if "goal" in entry)
    assert check < goal


async def test_a_lost_robot_is_refused_and_nothing_starts(make_config):
    rig = await nav_rig(make_config)
    rig.check_answer = lambda r: {"outcome": "lost", "reason": "poor_fit", "x": 0.0, "y": 0.0, "yaw": 0.0,
                                  "from": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "fit": 0.21, "settled": False}
    cmd = await rig.goto(accept=False)
    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith("REJECTED_NOT_LOCALISED: the lidar scan does not match the map")
    assert "set its position again" in cmd.failure_reason
    _assert_nothing_started(rig)


@pytest.mark.parametrize("answer", [
    {"outcome": "unavailable", "reason": "no_scan", "x": 0.0, "y": 0.0, "yaw": 0.0,
     "from": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "fit": None, "settled": False},
    {"outcome": "unavailable", "reason": "no_pose", "x": None, "y": None, "yaw": None,
     "from": None, "fit": None, "settled": False},
    None,   # never answered
])
async def test_a_check_that_could_not_run_refuses_the_walk(make_config, answer):
    rig = await nav_rig(make_config, result_timeout_s=0.05)
    rig.check_answer = lambda r: answer
    cmd = await rig.goto(accept=False)
    assert cmd.failure_reason.startswith("REJECTED_NOT_LOCALISED: the robot's position could not be checked")
    _assert_nothing_started(rig)


async def test_a_reseeded_robot_walks_from_the_corrected_pose(make_config, caplog):
    rig = await nav_rig(make_config)
    rig.check_answer = lambda r: {"outcome": "reseeded", "reason": None, "x": 4.05, "y": -4.74,
                                  "yaw": math.radians(-107.5), "from": {"x": 3.844, "y": -4.698,
                                  "yaw": math.radians(-107.2)}, "fit": 0.68, "settled": True}
    with caplog.at_level(logging.INFO, logger="robot_bridge.command_sender"):
        cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed"
    assert rig.nav.active and len(rig.goals()) == 1
    assert any("0.21 m" in r.getMessage() and "corrected pose" in r.getMessage() for r in caplog.records)


async def test_a_replacement_goal_never_checks_while_the_first_walks(make_config):
    """A check could reseed AMCL, and moving AMCL's pose under a walk
    redirects it. The walk was checked when it started."""
    rig = await nav_rig(make_config)
    await rig.goto("goal-1")
    assert len(rig.checks()) == 1
    rig.check_answer = lambda r: pytest.fail("checked while a goal walked")
    await rig.goto("goal-2")
    assert len(rig.checks()) == 1 and len(rig.goals()) == 2


async def test_a_stop_landing_during_the_check_is_honoured(make_config):
    """The check awaits the child. A stop that lands meanwhile moves the
    motion epoch, and the goal must not go out after it."""
    rig = await nav_rig(make_config)
    rig.check_answer = lambda r: None   # answered by hand below
    task = rig.goto_task()
    for _ in range(50):
        if rig.checks():
            break
        await asyncio.sleep(0)
    request, = rig.checks()
    await rig.sender.stop_all_motion("test stop")
    rig.proc.say({"locate_result": {"id": request["id"], **_ok_check(request)}})
    cmd = await task
    assert cmd.failure_reason.startswith("REJECTED_NAV_CANCELLED: ")
    _assert_nothing_started(rig)


@pytest.mark.parametrize("setup", [
    # Not the sender: their own hold is handed over, and checked
    # (test_the_holders_tap_goal_takes_control_from_them).
    lambda r: r.safety.acquire_control("operator-2"),
    lambda r: r.safety.trigger_estop(),
])
async def test_no_check_runs_while_someone_else_has_the_robot(make_config, setup):
    """The robot may be moving under an operator, and the walk is refused
    anyway: a reseed then would be from a scan and a pose of different moments."""
    rig = await nav_rig(make_config)
    setup(rig)
    cmd = await rig.goto(accept=False)
    assert cmd.current_stage == "execution_failed"
    assert rig.checks() == [] and rig.goals() == []


@pytest.mark.parametrize("owner, checked", [
    (None, True),
    ("mission:run-1", True),     # a route leg: the unattended walk it exists for
    ("operator-1", False),       # the robot may be moving under them
])
async def test_a_route_leg_under_its_mission_is_checked_and_an_operators_hold_is_not(
        make_config, owner, checked):
    """A route leg reaches _nav_goto as a NAV_GOTO under its run's hold. When
    the gate skipped every owner but nav's, every leg walked unchecked."""
    rig = await nav_rig(make_config)
    if owner is not None:
        rig.safety.acquire_control(owner)
    await rig.sender._localisation_gate(rig.nav)
    assert len(rig.checks()) == (1 if checked else 0)


async def test_a_walk_sets_the_robots_walking_speed_before_the_goal_goes_out(make_config):
    """/joy carries Nav2's sticks and the robot scales them by its own speed %,
    which manual DRIVE leaves wherever the operator's tier put it. On
    2026-11-11 it sat at 10 %, and a rotate-to-heading at 0.1 rad/s barely
    turned the robot: "Failed to make progress" after 20 s."""
    rig = await nav_rig(make_config, nav_speed_ratio=80)
    cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed"
    assert rig.adapter.set_speed_ratio_calls == [80] and len(rig.goals()) == 1


async def test_without_a_walking_speed_a_walk_leaves_the_speed_alone(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    assert rig.adapter.set_speed_ratio_calls == []


async def test_nav_locate_check_off_walks_without_asking(make_config):
    rig = await nav_rig(make_config, locate_check=False)
    rig.check_answer = lambda r: pytest.fail("checked with NAV_LOCATE_CHECK off")
    cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed"
    assert rig.checks() == [] and rig.nav.active


# --- a walk's top speed (NavGotoParams.max_speed_mps, 0.0.18) -------------------


async def test_an_operators_goal_walks_at_its_own_top_speed(make_config):
    """A tapped goal carries the operator's Speed tier. Before 0.0.18 only a
    route leg's cap was used, and a tapped goal walked at the stack's cruise."""
    rig = await nav_rig(make_config)
    cmd = await rig.goto(max_speed_mps=0.2)
    assert cmd.current_stage == "execution_completed"
    assert rig.sup.armed and rig.sup.speed_cap == 0.2 and rig.sup.owner is None


async def test_an_operators_goal_with_no_top_speed_has_no_cap(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    assert rig.sup.armed and rig.sup.speed_cap is None


async def test_an_operators_top_speed_is_validated_like_the_rest(make_config):
    rig = await nav_rig(make_config)
    cmd = await rig.goto(accept=False, max_speed_mps=1.5)
    assert cmd.failure_reason.startswith("REJECTED_INVALID_PARAMS: max_speed_mps"), cmd.failure_reason
    assert rig.goals() == [] and not rig.sup.armed


async def test_a_route_leg_still_walks_at_its_steps_cap(make_config):
    """A leg reaches _nav_goto as a NAV_GOTO under its run's hold (the run's
    own dispatch is test_route_missions'); its cap is unchanged."""
    rig = await nav_rig(make_config)
    rig.safety.acquire_control("mission:run-1")
    params = {"x_m": 1.5, "y_m": -2.0, "yaw_rad": None, "map_id": NAV_MAP, "floor_id": "f1",
              "max_speed_mps": 0.3}
    task = asyncio.ensure_future(rig.sender._nav_goto(params, "leg-1", None, "mission:run-1"))
    await rig.until_goal_sent(1, task)
    await rig.answer("accepted")
    await task
    assert rig.sup.armed and rig.sup.speed_cap == 0.3 and rig.sup.owner == "mission:run-1"


# =============================================================================
# RETURN: Return home (0.0.33). The NAV_GOTO path with purpose "return": the
# pose comes from the command (the floor's home, checked against the stored
# one by the backend), and the bridge refuses it while any run exists.
# docs/superpowers/specs/2026-11-26-resume-after-estop-and-return-home-design.md
# Part 2.
# =============================================================================

HOME = {"x_m": 0.5, "y_m": 1.0, "yaw_rad": 1.57, "map_id": NAV_MAP, "floor_id": "f1"}


def _return_task(rig, goal_id="ret-1", who="operator-1", **over):
    params = dict(HOME)
    params.update(over)
    return asyncio.ensure_future(rig.send("RETURN", who, params, goal_id))


async def _return(rig, goal_id="ret-1", accept=True, **over):
    before = len(rig.goals())
    task = _return_task(rig, goal_id, **over)
    if accept:
        await rig.until_goal_sent(before + 1, task)
        if not task.done():
            await rig.answer("accepted")
    return await task


class _RunExecutor:
    """The executor surface RETURN reads: a run exists, running or paused."""

    def __init__(self, status):
        from shared.schemas.bridge_status import ActiveRun
        self.active_run = ActiveRun(run_id="r1", status=status, started_at="2026-11-26T00:00:00Z")
        self.executing = status == "running"
        self.has_run = True
        self.lying_down = False

    def pause_for_estop(self):
        pass

    def step_may_dispatch(self, owner):
        return False


async def test_return_walks_with_purpose_return(make_config):
    rig = await nav_rig(make_config)
    cmd = await _return(rig)

    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.goals() == [{"x": 0.5, "y": 1.0, "yaw": 1.57, "id": 1}]
    assert rig.safety.control_owner == "nav:ret-1" and rig.sup.armed
    status = rig.nav.status
    assert (status.goal_id, status.state, status.purpose) == ("ret-1", "active", "return")
    assert (status.x_m, status.y_m, status.yaw_rad, status.map_id) == (0.5, 1.0, 1.57, NAV_MAP)
    # The pre-walk check ran, as for a tapped goal.
    assert len(rig.checks()) == 1

    await rig.answer("succeeded")
    status = rig.nav.status
    assert (status.state, status.purpose) == ("succeeded", "return")  # "Home"
    assert rig.statuses[-1].purpose == "return"


async def test_nav_goto_status_purpose_goto(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    assert rig.nav.status.purpose == "goto"
    # A RETURN replacing it is told apart; the goal it supersedes keeps "goto".
    await _return(rig)
    assert [(s.goal_id, s.state, s.purpose) for s in rig.statuses if s.state == "canceled"] == [
        ("goal-1", "canceled", "goto")]
    assert rig.nav.status.purpose == "return"


async def test_return_needs_a_heading(make_config):
    rig = await nav_rig(make_config)
    cmd = await _return(rig, accept=False, yaw_rad=None)
    assert cmd.failure_reason.startswith("REJECTED_INVALID_PARAMS: yaw_rad"), cmd.failure_reason
    assert rig.goals() == []


@pytest.mark.parametrize("status", ["running", "paused"])
async def test_return_refused_while_a_run_exists(make_config, status):
    """test_return_refused_while_run_running / _while_run_paused. A paused run
    -- an E-Stop pause lets go of the mission's hold -- would otherwise leave
    nothing on the bridge between Return home and the run."""
    rig = await nav_rig(make_config)
    rig.sender.attach_mission_executor(_RunExecutor(status))
    if status == "running":
        rig.safety.acquire_control("mission:r1")
    cmd = await _return(rig, accept=False)
    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith("REJECTED_RUN_ACTIVE"), cmd.failure_reason
    assert rig.goals() == [] and rig.statuses == []


async def test_return_refused_while_a_start_is_warming_up(make_config):
    """A run started across the RETURN's awaits: refused at the hand-over."""
    rig = await nav_rig(make_config)
    executor = _RunExecutor("running")
    executor.has_run = False
    rig.sender.attach_mission_executor(executor)
    real_check = rig.check_answer

    def check_then_start(request):
        executor.has_run = True  # START_MISSION's warm-up began meanwhile
        return real_check(request)

    rig.check_answer = check_then_start
    cmd = await _return(rig, accept=False)
    assert cmd.failure_reason.startswith("REJECTED_RUN_ACTIVE"), cmd.failure_reason
    assert rig.goals() == []


async def test_return_refused_under_estop_latch(make_config):
    rig = await nav_rig(make_config)
    rig.safety.trigger_estop()
    cmd = await _return(rig, accept=False)
    assert cmd.failure_reason == "REJECTED_ESTOP"
    assert rig.goals() == []


async def test_return_refused_on_map_hash_mismatch(make_config):
    from map_integrity import DeviceMapHash
    rig = await nav_rig(make_config)
    rig.sender._nav_map_hash = DeviceMapHash("a" * 64)
    cmd = await _return(rig, accept=False, map_hash="b" * 64)
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_HASH_MISMATCH: "), cmd.failure_reason
    cmd = await _return(rig, accept=False, map_id="map-old")
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH: ")
    assert rig.goals() == []
    ok = await _return(rig, map_hash="a" * 64)
    assert ok.current_stage == "execution_completed", ok.failure_reason


async def test_return_refused_in_no_go_zone(make_config):
    around_home = ((0.0, 0.5), (1.0, 0.5), (1.0, 1.5), (0.0, 1.5))
    rig = await nav_rig(make_config, zone_gate=_zone_gate(("dock", "no_go", "Loading dock", around_home)))
    cmd = await _return(rig, accept=False)
    assert cmd.failure_reason == "REJECTED_NAV_GOAL_IN_NO_GO_ZONE: Loading dock"
    _assert_nothing_started(rig)


async def test_return_refused_in_passive_and_at_low_battery(make_config):
    rig = await nav_rig(make_config, sdk_state="passive")
    assert (await _return(rig, accept=False)).failure_reason == "REJECTED_ROBOT_IN_PASSIVE"
    # Return home is drive-home work (0.0.46): refused only under the floor.
    rig = await nav_rig(make_config, battery=4.0)
    assert (await _return(rig, accept=False)).failure_reason == "REJECTED_BATTERY_CRITICAL"
    assert rig.goals() == []


async def test_return_replaces_a_walking_goal_like_nav_goto(make_config):
    """Anyone may send a new goal while a tapped one walks (NAV_SHARED)."""
    rig = await nav_rig(make_config)
    await rig.goto(who="operator-1")
    cmd = await _return(rig, who="operator-2")
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.safety.control_owner == "nav:ret-1"


async def test_a_program_with_a_return_step_is_refused(make_config):
    """test_program_with_return_step_refused: Return home inside a mission
    program is a follow-up, not this change."""
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)
    step = {"kind": "command", "blockId": "home", "label": "Home", "type": "RETURN", "params": dict(HOME)}
    await sender.handle_command(_start([LINE_WALK_STEP, step]))
    assert acks[-1].failure_reason.startswith("REJECTED_INVALID_PROGRAM: a mission may not send RETURN")
    assert executor.calls == []


async def test_a_mission_may_not_send_return(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control("mission:r1")
    cmd = await _return(rig, accept=False, who="mission:r1")
    assert cmd.failure_reason == "REJECTED_NOT_ALLOWED_IN_MISSION"
    assert rig.goals() == []


def test_return_ends_a_goal_waiting_for_its_position_like_nav_goto():
    from command_sender import RECHECK_ENDED_BY, SITE_MOVE_LOCKED_COMMAND_TYPES
    assert RECHECK_ENDED_BY["RETURN"] == RECHECK_ENDED_BY["NAV_GOTO"]
    assert "RETURN" in SITE_MOVE_LOCKED_COMMAND_TYPES


# =============================================================================
# Walk takes over (2026-12-09): a tap goal or Return home from the person who
# holds control takes their hold (nav:<goal_id>) instead of being refused
# operator_has_control. Their drive is cut first, every check runs while they
# still hold the robot, and a refused walk leaves it theirs.
# =============================================================================


async def test_the_holders_tap_goal_takes_control_from_them(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-1")
    rig.log.clear()
    cmd = await rig.goto(who="operator-1")

    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.safety.control_owner == "nav:goal-1" and rig.sup.armed
    # The operator's drive was cut before anything reached Nav2 -- and before
    # the localisation check -- with no state change (no stand-up, no Release).
    first_child_write = next(i for i, e in enumerate(rig.log) if e[0] == "write")
    assert rig.log.index(DRIVE_STOP) < first_child_write
    assert rig.adapter.set_state_calls == []
    assert len(rig.checks()) == 1

    # Ends like any tap walk: control is nobody's.
    await rig.answer("succeeded")
    await rig.nav._drain_tails()
    assert rig.safety.control_owner is None


async def test_the_holders_return_home_takes_control_from_them(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-1")
    rig.log.clear()
    cmd = await _return(rig)

    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.safety.control_owner == "nav:ret-1"
    assert rig.nav.status.purpose == "return"
    assert DRIVE_STOP in rig.log and rig.adapter.set_state_calls == []


@pytest.mark.parametrize("setup,reason", [
    (lambda r: setattr(r.position, "quality", "lost"), "REJECTED_NAV_REFUSED: localization_lost"),
    (lambda r: setattr(r.joy_link, "remote", True), "REJECTED_NAV_REFUSED: joy_unusable: remote active"),
    (lambda r: setattr(r, "check_answer", lambda req: {"outcome": "lost", "reason": None}),
     "REJECTED_NOT_LOCALISED"),
    (lambda r: setattr(r, "battery", 10.0), "REJECTED_LOW_BATTERY"),
])
async def test_a_refused_hand_over_leaves_the_holder_in_control(make_config, setup, reason):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-1")
    setup(rig)
    cmd = await rig.goto(who="operator-1", accept=False)

    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith(reason), cmd.failure_reason
    assert rig.safety.control_owner == "operator-1"
    assert rig.goals() == [] and not rig.sup.armed and rig.statuses == []


async def test_a_hand_over_nav2_rejects_gives_control_back(make_config):
    """Nothing moved: the person gets their hold back, not nobody."""
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-1")
    task = rig.goto_task(who="operator-1")
    await rig.until_goal_sent(1, task)
    assert rig.safety.control_owner == "nav:goal-1"
    await rig.answer("rejected")
    cmd = await task
    await rig.nav._drain_tails()

    assert cmd.failure_reason.startswith("REJECTED_NAV2_REJECTED"), cmd.failure_reason
    assert rig.safety.control_owner == "operator-1"


async def test_another_persons_hold_still_refuses_the_walk(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-2")
    cmd = await rig.goto(who="operator-1", accept=False)

    # The gate's owner check refuses it before nav is asked anything.
    assert cmd.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert rig.safety.control_owner == "operator-2"
    assert DRIVE_STOP not in rig.log and rig.goals() == []


@pytest.mark.parametrize("status", ["running", "paused"])
async def test_no_hand_over_while_a_run_exists(make_config, status):
    """An operator who took over a run holds it paused: a tap walk does not
    walk away from it (the run is resumed or stopped)."""
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.sender.attach_mission_executor(_RunExecutor(status))
    rig.safety.acquire_control("operator-1")
    cmd = await rig.goto(who="operator-1", accept=False)

    assert cmd.failure_reason == "REJECTED_NAV_REFUSED: operator_has_control", cmd.failure_reason
    assert rig.safety.control_owner == "operator-1"
    assert DRIVE_STOP not in rig.log and rig.goals() == []


async def test_a_run_started_during_the_hand_over_refuses_it(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    executor = _RunExecutor("running")
    executor.has_run = False
    rig.sender.attach_mission_executor(executor)
    rig.safety.acquire_control("operator-1")
    real_check = rig.check_answer

    def check_then_start(request):
        executor.has_run = True
        return real_check(request)

    rig.check_answer = check_then_start
    cmd = await rig.goto(who="operator-1", accept=False)
    assert cmd.failure_reason.startswith("REJECTED_NAV_REFUSED: operator_has_control"), cmd.failure_reason
    assert rig.safety.control_owner == "operator-1" and rig.goals() == []


async def test_driving_again_before_the_walk_starts_refuses_the_hand_over(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-1")
    rig.drive.channel = "joy"  # a drive is held (the fake's stop leaves it set)
    cmd = await rig.goto(who="operator-1", accept=False)
    assert cmd.failure_reason.startswith("REJECTED_NAV_CANCELLED"), cmd.failure_reason
    assert rig.safety.control_owner == "operator-1" and rig.goals() == []


async def test_take_control_cancels_a_handed_over_walk(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.safety.acquire_control("operator-1")
    await rig.goto(who="operator-1")
    assert rig.safety.control_owner == "nav:goal-1"

    cmd = await rig.send("TAKE_CONTROL", "operator-1")
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.safety.control_owner == "operator-1"
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator_took_control")
    assert not rig.sup.armed


# =============================================================================
# Take control sends only the warm-up steps the robot is not already past
# (CommandSender.warm_up_chain, 2026-12-09).
# =============================================================================


@pytest.mark.parametrize("robot_type,sdk_state,sent", [
    ("quad", "walk", []),
    ("quad", "flying_trot", []),  # the operator's gait is kept
    ("quad", "balance_stand", ["walk"]),
    ("quad", "stand_down", ["balance_stand", "walk"]),
    ("quad", "ready", ["balance_stand", "walk"]),
    ("wheel", "wheel_loco", []),
    ("wheel", "ready", ["wheel_loco"]),
])
async def test_take_control_skips_steps_the_robot_is_past(make_config, robot_type, sdk_state, sent):
    acks = []
    adapter = _StubAdapter(sdk_state=sdk_state)
    adapter.robot_type = robot_type
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: 80.0)

    await sender.handle_command(_command("TAKE_CONTROL"))

    assert acks[-1].current_stage == "execution_completed", acks[-1].failure_reason
    assert adapter.set_state_calls == sent
    assert safety.control_owner is not None


def test_the_mission_warm_up_still_sends_the_whole_chain():
    assert CommandSender.warm_up_chain("quad") == ("balance_stand", "walk")
    assert CommandSender.warm_up_chain("wheel") == ("wheel_loco",)


def test_take_control_keeps_the_robots_rl_mode():
    # The chain would have put an RL robot back in walk (2026-12-13).
    assert CommandSender.warm_up_chain("quad", "rl") == ()
    assert CommandSender.warm_up_chain("quad") == ("balance_stand", "walk")


async def test_take_control_of_a_walking_robot_under_a_new_estop_is_refused(make_config):
    """Nothing to send, but an E-Stop that landed after the gate still wins."""
    adapter = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(adapter, safety, lambda c: None, battery_percent_provider=lambda: 80.0)
    real = adapter.get_sdk_state
    reads = []

    async def read_then_estop():
        reads.append(1)
        if len(reads) == 2:  # the handler's re-read, after the gate
            safety.trigger_estop()
        return await real()

    adapter.get_sdk_state = read_then_estop
    cmd = await sender.handle_command(_command("TAKE_CONTROL"))
    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith("REJECTED_ESTOP"), cmd.failure_reason
    assert safety.control_owner is None and adapter.set_state_calls == []


# --- Set position the 2-D match could not confirm: the 3-D finder (2026-12-10) ------


class _FakeCloudFinder:
    def __init__(self, answer):
        self.answer = answer
        self.asked = []

    async def place_near(self, x, y, yaw, wait_s=7.0):
        self.asked.append((x, y, round(math.degrees(yaw), 3), wait_s))
        return self.answer


def _find(outcome="placed", reason=None, pose=(3.2, 4.1, 1.3963), fit=0.66):
    from nav_link import FindResult
    return FindResult(outcome, reason, "near", pose, fit, 0.3, 1.8, None, True)


def _unmatched(reason="ambiguous"):
    return lambda r: {"matched": False, "reason": reason, "x": r["x"], "y": r["y"], "yaw": r["yaw"],
                      "fit": 0.31}


async def test_an_unconfirmed_set_position_is_confirmed_by_the_3d_map(make_config):
    rig = await nav_rig(make_config)
    rig.place_answer = _unmatched()
    rig.sender.cloud_finder = finder = _FakeCloudFinder(_find())
    told = []
    rig.sender._nav_localised_changed = told.append
    cmd = await rig.send("RESET_POSITION", params=_reset_params(heading_deg=90.0))
    assert cmd.current_stage == "execution_completed"
    assert cmd.result["locate"]["outcome"] == "confirmed"
    assert (cmd.result["locate"]["x_m"], cmd.result["locate"]["y_m"]) == (3.2, 4.1)
    assert cmd.result["locate"]["fit"] == 0.66
    x, y, heading, wait_s = finder.asked[0]
    assert (x, y, heading) == (3.0, 4.0, 90.0) and 2.5 <= wait_s <= 11.0
    assert told == [True]


async def test_a_far_3d_answer_is_a_correction(make_config):
    rig = await nav_rig(make_config)
    rig.place_answer = _unmatched()
    rig.sender.cloud_finder = _FakeCloudFinder(_find(pose=(5.0, 4.0, math.radians(90.0))))
    cmd = await rig.send("RESET_POSITION", params=_reset_params(heading_deg=90.0))
    assert cmd.result["locate"]["outcome"] == "corrected" and cmd.result["locate"]["moved_m"] == 2.0


@pytest.mark.parametrize("answer", [None, "refused", "dropped", "unavailable"])
async def test_when_the_3d_map_cannot_either_it_is_reported_as_before(make_config, answer):
    rig = await nav_rig(make_config)
    rig.place_answer = _unmatched("poor_fit")
    reasons = {"refused": "ambiguous", "dropped": "superseded", "unavailable": "timeout"}
    rig.sender.cloud_finder = _FakeCloudFinder(None if answer is None else _find(answer, reasons[answer]))
    told = []
    rig.sender._nav_localised_changed = told.append
    cmd = await rig.send("RESET_POSITION", params=_reset_params(heading_deg=270.0))
    assert cmd.result == {"locate": {"outcome": "unconfirmed", "reason": "poor_fit", "x_m": 3.0, "y_m": 4.0,
                                     "heading_deg": -90.0, "moved_m": 0.0, "turned_deg": 0.0, "fit": 0.31}}
    assert told == [False]


async def test_a_confirmed_or_corrected_2d_match_is_never_searched_again(make_config):
    rig = await nav_rig(make_config)
    rig.sender.cloud_finder = finder = _FakeCloudFinder(_find(pose=(9.0, 9.0, 0.0)))
    rig.place_answer = _matched(3.1, 3.95, 95.0, 0.9)
    assert (await rig.send("RESET_POSITION", params=_reset_params(heading_deg=90.0))
            ).result["locate"]["outcome"] == "confirmed"
    rig.place_answer = _matched(1.4312, -0.7896, -52.47, 0.8512)
    cmd = await rig.send("RESET_POSITION", params=_reset_params(x_m=-0.37, y_m=-0.79, heading_deg=23.1))
    assert cmd.result == CONSOLE_EXAMPLE
    assert finder.asked == []


async def test_a_placement_the_relay_never_answered_is_not_searched(make_config):
    rig = await nav_rig(make_config, result_timeout_s=0.05)
    rig.place_answer = lambda request: None
    rig.sender.cloud_finder = finder = _FakeCloudFinder(_find())
    cmd = await rig.send("RESET_POSITION", params=_reset_params())
    assert cmd.result["locate"]["reason"] == "unavailable" and finder.asked == []


# =============================================================================
# Battery return (0.0.46): a run walking home for its battery sends RETURN as
# itself, with purpose "battery_return"; START_MISSION's part params.
# =============================================================================


class _WalkingHomeExecutor(_RunExecutor):
    def __init__(self, walking=True):
        super().__init__("running")
        self.walking = walking

    def walks_home(self, owner):
        return self.walking and owner == "mission:r1"

    def nav_purpose(self, owner):
        return "battery_return" if self.walks_home(owner) else None

    def step_may_dispatch(self, owner):
        return owner == "mission:r1"


async def test_a_run_walking_home_sends_return_as_itself(make_config):
    rig = await nav_rig(make_config)
    rig.sender.attach_mission_executor(_WalkingHomeExecutor())
    rig.safety.acquire_control("mission:r1")
    cmd = await _return(rig, who="mission:r1")
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.nav.status.purpose == "battery_return"
    assert rig.safety.control_owner == "mission:r1"


async def test_a_run_not_walking_home_may_not_send_return(make_config):
    rig = await nav_rig(make_config)
    rig.sender.attach_mission_executor(_WalkingHomeExecutor(walking=False))
    rig.safety.acquire_control("mission:r1")
    cmd = await _return(rig, accept=False, who="mission:r1")
    assert cmd.failure_reason == "REJECTED_NOT_ALLOWED_IN_MISSION"
    assert rig.goals() == []


async def test_a_run_walking_home_does_not_let_a_person_send_return(make_config):
    rig = await nav_rig(make_config)
    rig.sender.attach_mission_executor(_WalkingHomeExecutor())
    rig.safety.acquire_control("mission:r1")
    cmd = await _return(rig, accept=False, who="operator-1")
    assert cmd.current_stage == "execution_failed"
    assert rig.goals() == []


@pytest.mark.asyncio
async def test_old_backend_params_start_as_today(make_config):
    """START_MISSION without part params calls the executor exactly as before."""
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()   # start(run_id, steps, max_duration_s): no part kwarg
    sender.attach_mission_executor(executor)
    await sender.handle_command(_start([LINE_WALK_STEP]))
    assert executor.calls == ["start:r1"], acks[-1].failure_reason


@pytest.mark.asyncio
async def test_part_two_without_resume_from_is_invalid(make_config):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: 80.0)
    executor = _FakeExecutor()
    sender.attach_mission_executor(executor)
    command = _command("START_MISSION", params={"run_id": "r1", "steps": [LINE_WALK_STEP], "part": 2})
    await sender.handle_command(command)
    assert acks[-1].failure_reason.startswith("REJECTED_INVALID_PROGRAM: the run's part is not valid")
    assert executor.calls == []


# --- review fixes (2026-12-10) --------------------------------------------------

from pydantic import TypeAdapter as _TypeAdapter  # noqa: E402

from shared.schemas.missions import ProgramStep as _ProgramStep  # noqa: E402

_PROGRAM_STEPS_TEST = _TypeAdapter(list[_ProgramStep])


class _ResumeHomeExecutor(_FakeExecutor):
    def __init__(self, drives_home):
        super().__init__(paused=True)
        self.drives_home = drives_home

    def resume_drives_home(self, run_id):
        return self.drives_home and run_id == "r1"


@pytest.mark.asyncio
@pytest.mark.parametrize("drives_home,battery,expected", [
    (True, 10.0, "execution_completed"),       # the walk home: drive-home tier
    (False, 10.0, "REJECTED_LOW_BATTERY"),     # any other RESUME: new work
    (True, 4.0, "REJECTED_BATTERY_CRITICAL"),  # never under the drive floor
])
async def test_s3_resume_of_a_walk_home_is_drive_home_at_the_gate(make_config, drives_home, battery, expected):
    acks = []
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config()), acks.append,
                           battery_percent_provider=lambda: battery)
    executor = _ResumeHomeExecutor(drives_home)
    sender.attach_mission_executor(executor)
    await sender.handle_command(_command("RESUME", params={"run_id": "r1"}))
    if expected == "execution_completed":
        assert acks[-1].current_stage == expected, acks[-1].failure_reason
        assert executor.calls == ["resume_paused:r1:operator-1"]
    else:
        assert acks[-1].failure_reason == expected
        assert executor.calls == []


async def test_s1_the_sender_asks_with_the_command(make_config):
    """_mission_step_may_dispatch hands the executor the command itself, so
    the walk home can let only its own goal through."""
    rig = await nav_rig(make_config)
    asked = []

    class Executor(_WalkingHomeExecutor):
        def step_may_dispatch(self, owner, command=None):
            asked.append((owner, command.type if command is not None else None))
            return False

    rig.sender.attach_mission_executor(Executor())
    rig.safety.acquire_control("mission:r1")
    cmd = await _return(rig, accept=False, who="mission:r1")
    assert cmd.current_stage != "execution_completed"
    assert ("mission:r1", "RETURN") in asked
    assert rig.goals() == []


def _battery_start(steps, **over):
    params = {"run_id": "r1", "steps": steps,
              "home": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "map_id": NAV_MAP, "floor_id": "0",
                       "map_hash": "0" * 64},
              "battery": {"enabled": True}}
    params.update(over)
    return params


def _leg_on_floor(floor):
    return {"kind": "navigate", "blockId": "wp:1:go", "label": "One", "waypointId": "1",
            "goal": {"x_m": 1.0, "y_m": 0.0, "yaw_rad": None, "map_id": NAV_MAP, "floor_id": floor}}


async def test_multifloor_route_off_the_home_floor_runs_without_battery_return(make_config, caplog):
    """The home floor's version is not checked (it would be refused here: the
    hash is wrong) when the route is on another floor: the run simply has no
    battery return, and says so once."""
    rig = await nav_rig(make_config)
    from shared.schemas.runs import StartMissionPartParams
    part = StartMissionPartParams.model_validate(_battery_start([]))
    steps = _PROGRAM_STEPS_TEST.validate_python([_leg_on_floor("1")])
    with caplog.at_level("WARNING"):
        assert rig.sender._mission_part_params(_battery_start([]), steps, "r1") is None
    assert "battery return is off" in caplog.text and "floor 1" in caplog.text
    assert part.battery_return_on


async def test_same_floor_route_still_checks_the_home(make_config):
    rig = await nav_rig(make_config)
    from map_integrity import DeviceMapHash
    rig.sender.set_nav_map_hash(DeviceMapHash("1" * 64))   # this device runs another version
    steps = _PROGRAM_STEPS_TEST.validate_python([_leg_on_floor("0")])
    with pytest.raises(SdkExecutionError) as err:
        rig.sender._mission_part_params(_battery_start([]), steps, "r1")
    assert "REJECTED_" in str(err.value)


async def test_no_battery_gating_runs_without_battery_return(make_config, caplog):
    sender = CommandSender(_StubAdapter(), SafetyManager(make_config(safety_min_battery_pct=0.0)), lambda a: None,
                           battery_percent_provider=lambda: None)
    steps = _PROGRAM_STEPS_TEST.validate_python([_leg_on_floor("0")])
    with caplog.at_level("WARNING"):
        assert sender._mission_part_params(_battery_start([]), steps, "r1") is None
    assert "SAFETY_MIN_BATTERY_PCT is 0" in caplog.text


async def test_stairs_route_logs_that_battery_return_is_off(make_config, caplog):
    rig = await nav_rig(make_config)
    stairs = {"kind": "stairs", "blockId": "s1", "label": "Stairs", "zoneId": "z1", "direction": "up"}
    steps = _PROGRAM_STEPS_TEST.validate_python([_leg_on_floor("0"), stairs])
    with caplog.at_level("WARNING"):
        assert rig.sender._mission_part_params(_battery_start([]), steps, "r1") is None
    assert "has stairs" in caplog.text
