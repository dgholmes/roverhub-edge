"""The Greet button (GREET, schema 0.0.36; greet.py).

The routine: speech, `wave`, `wave` again after wave_seconds, the dance, then
the stand it started from. E-Stop and Take control end it at every phase --
the routine then sends nothing more, the canceller's own state ends the
gesture. Stop (STOP_SPEAK) ends it and the routine ends its own gesture. The
gate refuses it with a reason for each case the spec lists.

Everything runs through the real CommandSender and SafetyManager against a
fake adapter that records every robot call in order and can hold any one of
them, so a cancel can land exactly in a given phase.
"""
from __future__ import annotations

import asyncio
import threading

import pytest

from command_sender import CommandSender, expected_duration_s
from greet import GREET_ENDED_BY_STATE_COMMAND, GREET_REFUSED_WHILE_GREETING
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    FALLEN_LOCKED_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    PASSIVE_LOCKED_COMMAND_TYPES,
    SETTING_COMMAND_TYPES,
    SafetyManager,
    mission_step_allowed,
)
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command

PCM = b"\x01\x00" * 2400


class GreetAdapter:
    """Records robot calls in order. `hold` names set_state targets that
    block until `release()`; each blocks once (the n-th hold of the target)."""

    def __init__(self, sdk_state: str = "balance_stand", robot_type: str = "quad") -> None:
        self.sdk_state = sdk_state
        self.robot_type = robot_type
        self.calls: list = []
        self.motion_epoch = 0
        self.hold: set = set()
        self.held = asyncio.Event()
        self._release = asyncio.Event()
        self.speech_started = asyncio.Event()
        self.speech_stopped = 0
        self.link_up = True

    def release(self) -> None:
        self._release.set()

    async def get_sdk_state(self):
        return self.sdk_state

    async def get_robot_config(self):
        return self.robot_type

    def state_settle_s(self, target):
        return 0.0

    async def set_state(self, target, **_settle):
        self.calls.append(target)
        if target in self.hold:
            self.hold.discard(target)
            self.held.set()
            await self._release.wait()
        self.sdk_state = target

    async def try_set_state(self, target, timeout_s):
        self.calls.append(target)
        return True

    async def cancel_motions(self, reason):
        self.motion_epoch += 1
        self.calls.append(f"cancel_motions:{reason}")
        return 0

    async def speak_pcm(self, pcm, volume=1.0):
        self.calls.append(f"speak:{volume:g}")
        self.speech_started.set()
        await asyncio.sleep(0.5)

    async def stop_speaking(self):
        self.speech_stopped += 1
        return True

    async def stop_drive(self):
        pass


class Sleeps:
    """The routine's sleep: records, and blocks until released when held."""

    def __init__(self) -> None:
        self.calls: list = []
        self.holding = False
        self.started = asyncio.Event()
        self._release = asyncio.Event()

    async def __call__(self, seconds):
        self.calls.append(seconds)
        self.started.set()
        if self.holding:
            await self._release.wait()

    def release(self) -> None:
        self._release.set()


def _cmd(kind, params=None, by="operator-1", cid=None):
    return Command(command_id=cid or f"c-{kind}-{id(params)}", robot_id="robot-dev-01", type=kind, label=kind,
                   params=params, initiated_by=by)


class FakeExecutor:
    def __init__(self, has_run=False):
        self.has_run = has_run
        self.active_run = object() if has_run else None
        self.executing = has_run
        self.lying_down = False

    def step_may_dispatch(self, initiated_by):
        return True

    def pause_for_estop(self):
        pass

    async def pause_for_operator(self, by):
        pass


def _rig(make_config, adapter=None, battery=80.0, fetcher=None, executor=None, **config):
    adapter = adapter or GreetAdapter()
    safety = SafetyManager(make_config(**config))
    acks: list = []
    sender = CommandSender(adapter, safety, acks.append, battery_percent_provider=lambda: battery,
                           clip_fetcher=fetcher or (lambda clip_id: PCM))
    sleeps = Sleeps()
    sender.greeting._sleep = sleeps
    if executor is not None:
        sender.attach_mission_executor(executor)
    return sender, safety, adapter, sleeps


async def _until(predicate, timeout=2.0):
    for _ in range(int(timeout / 0.005)):
        if predicate():
            return
        await asyncio.sleep(0.005)
    raise AssertionError("condition never became true")


# ---- the contract ----------------------------------------------------------------


def test_greet_is_wired_and_never_in_a_program():
    assert {"GREET", "SET_GREETER"} <= WIRED_COMMAND_TYPES
    assert {"GREET", "SET_GREETER"} <= MISSION_FORBIDDEN_STEP_TYPES
    assert not mission_step_allowed("GREET") and not mission_step_allowed("SET_GREETER")
    assert "GREET" in PASSIVE_LOCKED_COMMAND_TYPES and "GREET" in FALLEN_LOCKED_COMMAND_TYPES
    # A setting that moves nothing; a greeting is new work.
    assert "SET_GREETER" in SETTING_COMMAND_TYPES and "SET_GREETER" in BATTERY_ALWAYS_COMMAND_TYPES
    assert "GREET" not in SETTING_COMMAND_TYPES and "GREET" not in BATTERY_ALWAYS_COMMAND_TYPES
    # The stops are not refused while greeting, they end it.
    assert {"ESTOP", "TAKE_CONTROL", "RELEASE_CONTROL"} <= GREET_ENDED_BY_STATE_COMMAND
    assert not GREET_ENDED_BY_STATE_COMMAND & GREET_REFUSED_WHILE_GREETING


def test_the_budget_covers_the_wave_and_the_dance():
    assert expected_duration_s(_cmd("GREET", {"wave_seconds": 3.0, "dance": "groove"})) >= 3.0 + 9.0
    assert expected_duration_s(_cmd("GREET", {"wave_seconds": 5.0})) >= 5.0


# ---- the routine's order ----------------------------------------------------------


async def test_greets_in_order_and_stands_as_before(make_config):
    sender, _safety, adapter, sleeps = _rig(make_config, adapter=GreetAdapter("walk"))
    done = await sender.handle_command(_cmd("GREET", {"clip_id": "hello-ko", "dance": "groove",
                                                      "wave_seconds": 4.0, "volume": 50}))
    assert done.current_stage == "execution_completed", done.failure_reason
    # Speech starts first, then wave, wave again, the dance, the stand it was in.
    assert adapter.calls == ["speak:0.5", "wave", "wave", "groove", "walk"]
    assert sleeps.calls == [4.0]
    assert done.result == {"waved_s": 4.0, "spoke": True, "danced": "groove", "stood": "walk"}


async def test_no_clip_and_no_dance_is_just_the_wave(make_config):
    sender, _safety, adapter, _sleeps = _rig(make_config)
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert adapter.calls == ["wave", "wave", "balance_stand"]


async def test_a_clip_that_cannot_be_had_fails_before_anything_moves(make_config):
    def broken(_clip_id):
        raise OSError("backend unreachable")

    sender, _safety, adapter, _sleeps = _rig(make_config, fetcher=broken)
    done = await sender.handle_command(_cmd("GREET", {"clip_id": "hello"}))
    assert done.current_stage == "execution_failed"
    assert "fetching the greeting" in done.failure_reason
    assert adapter.calls == []


async def test_the_clip_is_kept_on_the_device_and_used_without_the_cloud(make_config):
    fetched = []

    def fetch(clip_id):
        fetched.append(clip_id)
        return PCM

    sender, _safety, adapter, _sleeps = _rig(make_config, fetcher=fetch)
    assert (await sender.handle_command(_cmd("GREET", {"clip_id": "hi"}))).current_stage == "execution_completed"
    # A new sender (a restart) with the cloud gone still has it.
    sender2, _s, adapter2, _sl = _rig(make_config, fetcher=lambda _c: (_ for _ in ()).throw(OSError("down")))
    done = await sender2.handle_command(_cmd("GREET", {"clip_id": "hi"}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert fetched == ["hi"]


async def test_a_robot_refusal_mid_way_ends_the_wave(make_config):
    adapter = GreetAdapter()

    async def refuse_dance(target, _orig=adapter.set_state):
        await _orig(target)
        if target == "groove":
            raise RuntimeError("robot refused groove")

    adapter.set_state = refuse_dance
    sender, _safety, _adapter, _sleeps = _rig(make_config, adapter=adapter)
    done = await sender.handle_command(_cmd("GREET", {"dance": "groove"}))
    assert done.current_stage == "execution_failed"
    # The wave had ended; the routine stands the robot as it was.
    assert adapter.calls == ["wave", "wave", "groove", "balance_stand"]


# ---- cancelled at each phase -----------------------------------------------------


PHASES = {
    # phase -> how to hold the routine there
    "loading_speech": "fetch",
    "waving_call": "wave",
    "waving": "sleep",
    "dancing": "groove",
    "restoring": "balance_stand",
}


async def _start_held(make_config, phase):
    gate = threading.Event()

    def slow_fetch(_clip_id):
        gate.wait(5)
        return PCM

    sender, safety, adapter, sleeps = _rig(make_config, fetcher=slow_fetch)
    how = PHASES[phase]
    if how == "sleep":
        sleeps.holding = True
    elif how != "fetch":
        adapter.hold.add(how)
    params = {"dance": "groove"}
    if how == "fetch":
        params["clip_id"] = "slow"
    else:
        gate.set()
    task = asyncio.ensure_future(sender.handle_command(_cmd("GREET", params, cid="greet-1")))
    if how == "fetch":
        await _until(lambda: sender.greeting.phase == "loading_speech")
    elif how == "sleep":
        await asyncio.wait_for(sleeps.started.wait(), 2)
    else:
        await asyncio.wait_for(adapter.held.wait(), 2)
    assert sender.greeting.active
    return sender, safety, adapter, sleeps, task, gate


def _unblock(adapter, sleeps, gate):
    adapter.release()
    sleeps.release()
    gate.set()


@pytest.mark.parametrize("phase", list(PHASES))
async def test_estop_ends_the_greeting_at_every_phase(make_config, phase):
    sender, safety, adapter, sleeps, task, gate = await _start_held(make_config, phase)
    before = list(adapter.calls)
    estop = await sender.handle_command(_cmd("ESTOP", {}))
    assert estop.current_stage == "execution_completed"
    _unblock(adapter, sleeps, gate)
    greet = await asyncio.wait_for(task, 2)
    assert greet.current_stage == "execution_failed"
    assert "E-Stop" in greet.failure_reason
    after = [c for c in adapter.calls[len(before):] if not c.startswith("cancel_motions")]
    # The E-Stop's `emergency` is the only state after the cancel: no wave, no
    # dance, no stand from the routine.
    assert after == ["emergency"]
    assert safety.estop_active
    assert not sender.greeting.active


@pytest.mark.parametrize("phase", list(PHASES))
async def test_take_control_ends_the_greeting_at_every_phase(make_config, phase):
    sender, safety, adapter, sleeps, task, gate = await _start_held(make_config, phase)
    before = list(adapter.calls)
    taken = await sender.handle_command(_cmd("TAKE_CONTROL", {}, by="operator-2"))
    assert taken.current_stage == "execution_completed", taken.failure_reason
    _unblock(adapter, sleeps, gate)
    greet = await asyncio.wait_for(task, 2)
    assert greet.current_stage == "execution_failed"
    assert "take control" in greet.failure_reason
    # Only the take-over's own stand-up chain follows.
    assert adapter.calls[len(before):] == ["balance_stand", "walk"]
    assert safety.control_owner == "operator-2"


async def test_release_ends_the_greeting(make_config):
    sender, safety, adapter, sleeps, task, gate = await _start_held(make_config, "waving")
    safety.acquire_control("operator-1")
    before = list(adapter.calls)
    released = await sender.handle_command(_cmd("RELEASE_CONTROL", {}))
    assert released.current_stage == "execution_completed"
    _unblock(adapter, sleeps, gate)
    greet = await asyncio.wait_for(task, 2)
    assert greet.current_stage == "execution_failed"
    assert [c for c in adapter.calls[len(before):] if not c.startswith("cancel")] == ["balance_stand"]


async def test_a_refused_take_control_does_not_end_the_greeting(make_config):
    sender, safety, adapter, sleeps, task, gate = await _start_held(make_config, "waving")
    safety.acquire_control("operator-1")
    refused = await sender.handle_command(_cmd("TAKE_CONTROL", {}, by="stranger"))
    assert refused.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert sender.greeting.active
    _unblock(adapter, sleeps, gate)
    greet = await asyncio.wait_for(task, 2)
    assert greet.current_stage == "execution_completed", greet.failure_reason


async def test_stop_ends_the_greeting_and_its_wave(make_config):
    sender, _safety, adapter, sleeps, task, gate = await _start_held(make_config, "waving")
    before = list(adapter.calls)
    stop = await sender.handle_command(_cmd("STOP_SPEAK", {}))
    assert stop.current_stage == "execution_completed"
    _unblock(adapter, sleeps, gate)
    greet = await asyncio.wait_for(task, 2)
    assert greet.current_stage == "execution_failed"
    assert "Stop" in greet.failure_reason
    # Nothing else will end the held wave: the routine does, then stands.
    assert adapter.calls[len(before):] == ["wave", "balance_stand"]


async def test_stop_during_the_dance_does_not_restart_the_wave(make_config):
    sender, _safety, adapter, sleeps, task, gate = await _start_held(make_config, "dancing")
    before = list(adapter.calls)
    await sender.handle_command(_cmd("STOP_SPEAK", {}))
    _unblock(adapter, sleeps, gate)
    await asyncio.wait_for(task, 2)
    assert adapter.calls[len(before):] == ["balance_stand"]


async def test_stop_stops_the_speech(make_config):
    sender, _safety, adapter, sleeps, task, gate = await _start_held(make_config, "waving")
    # A clip this time: start a fresh one with speech.
    _unblock(adapter, sleeps, gate)
    await asyncio.wait_for(task, 2)
    sleeps2 = Sleeps()
    sleeps2.holding = True
    sender.greeting._sleep = sleeps2
    task = asyncio.ensure_future(sender.handle_command(_cmd("GREET", {"clip_id": "hi"}, cid="g2")))
    await asyncio.wait_for(sleeps2.started.wait(), 2)
    await asyncio.wait_for(adapter.speech_started.wait(), 2)
    await sender.handle_command(_cmd("STOP_SPEAK", {}))
    sleeps2.release()
    await asyncio.wait_for(task, 2)
    assert adapter.speech_stopped >= 1


async def test_motion_commands_are_refused_while_greeting(make_config):
    sender, _safety, adapter, sleeps, task, gate = await _start_held(make_config, "waving")
    for kind, params in (("DRIVE", {"vx": 0.2}), ("LINE_WALK", {"direction": "forward"}), ("GREET", {})):
        refused = await sender.handle_command(_cmd(kind, params))
        assert refused.failure_reason.startswith("REJECTED_GREETING_IN_PROGRESS"), kind
    assert sender.greeting.active
    _unblock(adapter, sleeps, gate)
    assert (await asyncio.wait_for(task, 2)).current_stage == "execution_completed"


async def test_a_greet_approved_before_an_estop_never_starts(make_config):
    """An E-Stop landing between GREET's approval and its dispatch."""
    sender, safety, adapter, _sleeps = _rig(make_config)
    original = sender._stop_drive

    async def estop_meanwhile():
        safety.trigger_estop()
        sender._end_greeting("E-Stop")
        await original()

    sender._stop_drive = estop_meanwhile
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.current_stage == "execution_failed"
    assert adapter.calls == []


# ---- refusals ----------------------------------------------------------------------


@pytest.mark.parametrize("sdk_state,code", [
    ("ready", "REJECTED_ROBOT_LYING_DOWN"),
    ("stand_down", "REJECTED_ROBOT_LYING_DOWN"),
    ("passive", "REJECTED_ROBOT_IN_PASSIVE"),
    ("walk_velocity_seq", "REJECTED_NOT_STANDING"),
    ("stand_up", "REJECTED_NOT_STANDING"),
    ("wave", "REJECTED_NOT_STANDING"),
])
async def test_refused_unless_standing(make_config, sdk_state, code):
    sender, _safety, adapter, _sleeps = _rig(make_config, adapter=GreetAdapter(sdk_state))
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith(code + ":"), done.failure_reason
    assert adapter.calls == []


async def test_refused_under_the_estop_latch(make_config):
    sender, safety, adapter, _sleeps = _rig(make_config)
    safety.trigger_estop()
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.failure_reason.startswith("REJECTED_ESTOP:")
    assert adapter.calls == []


async def test_refused_while_a_mission_run_exists(make_config):
    sender, _safety, adapter, _sleeps = _rig(make_config, executor=FakeExecutor(has_run=True))
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.failure_reason.startswith("REJECTED_RUN_ACTIVE:")
    assert adapter.calls == []


@pytest.mark.parametrize("battery,code", [(10.0, "REJECTED_LOW_BATTERY"), (None, "REJECTED_BATTERY_UNKNOWN")])
async def test_refused_below_the_new_work_line(make_config, battery, code):
    sender, _safety, adapter, _sleeps = _rig(make_config, battery=battery)
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.failure_reason.startswith(code + ":")
    assert adapter.calls == []


async def test_at_the_line_it_greets(make_config):
    sender, _safety, _adapter, _sleeps = _rig(make_config, battery=15.0)
    assert (await sender.handle_command(_cmd("GREET", {}))).current_stage == "execution_completed"


async def test_only_the_holder_or_anyone_when_nobody_holds(make_config):
    sender, safety, adapter, _sleeps = _rig(make_config)
    safety.acquire_control("operator-1")
    refused = await sender.handle_command(_cmd("GREET", {}, by="operator-2"))
    assert refused.failure_reason.startswith("REJECTED_NOT_CONTROL_OWNER:")
    assert adapter.calls == []
    assert (await sender.handle_command(_cmd("GREET", {}, by="operator-1"))).current_stage == "execution_completed"
    safety.release_control()
    assert (await sender.handle_command(_cmd("GREET", {}, by="operator-2"))).current_stage == "execution_completed"


async def test_refused_when_fallen(make_config):
    sender, safety, adapter, _sleeps = _rig(make_config)
    safety.posture_source = lambda: "fallen"
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.failure_reason.startswith("REJECTED_ROBOT_FALLEN:")


async def test_refused_on_a_wheel_robot(make_config):
    sender, _safety, adapter, _sleeps = _rig(make_config, adapter=GreetAdapter("wheel_loco", robot_type="wheel"))
    done = await sender.handle_command(_cmd("GREET", {}))
    assert done.failure_reason.startswith("REJECTED_UNSUPPORTED_ON_WHEEL:")


async def test_refused_from_a_mission(make_config):
    sender, _safety, adapter, _sleeps = _rig(make_config)
    done = await sender.handle_command(_cmd("GREET", {}, by="mission:run-1"))
    assert done.failure_reason.startswith("REJECTED_NOT_ALLOWED_IN_MISSION")


@pytest.mark.parametrize("params", [{"wave_seconds": 20}, {"dance": "twirl_jump"}, {"dance": "dance0"},
                                    {"volume": True}, {"clip_id": "../etc/passwd"}])
async def test_refuses_bad_params(make_config, params):
    sender, _safety, adapter, _sleeps = _rig(make_config)
    done = await sender.handle_command(_cmd("GREET", params))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_INVALID_PARAMS"), done.failure_reason
    assert adapter.calls == []
