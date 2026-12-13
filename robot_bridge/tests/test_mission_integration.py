"""A mission run through the bridge's real command path (spec 2026-10-29 §6).

Real CommandSender, SafetyManager and MissionExecutor, wired with
BridgeExecutorHost exactly as main.py does; only the robot is a stub. Where
test_mission_executor.py proves the run lifecycle against a FakeHost, this
proves the pieces line up: that every step meets the same safety gate as a
console command, and that the console's own commands (Take control, Release,
E-Stop, Stop mission, lights) do to a run what §6.3-§6.5 say.

`LINE_WALK` stands in for any motion. `_MotionAdapter` holds it open until the
test finishes it, or until `cancel_motions()` cuts it -- which is what the real
DobotAdapter does to a tracked motion (audit F3).
"""
import asyncio

import pytest

from command_sender import CommandSender
from dobot_adapter import SdkExecutionError
from mission_executor import BridgeExecutorHost, MissionExecutor
from program_runner import RobotView
from run_reporter import RunReporter
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from test_command_sender import _StubAdapter

RUN = "r1"
OWNER = f"mission:{RUN}"
OPERATOR = "operator-dev"


class _MotionAdapter(_StubAdapter):
    def __init__(self, **kw):
        super().__init__(**kw)
        self._walks = []

    async def line_walk(self, direction, distance):
        self.line_walk_calls.append((direction, distance))
        self.call_log.append(("line_walk", direction))
        fut = asyncio.get_running_loop().create_future()
        self._walks.append(fut)
        await fut

    async def cancel_motions(self, reason):
        await super().cancel_motions(reason)
        for fut in self._walks:
            if not fut.done():
                fut.set_exception(SdkExecutionError(f"motion cancelled ({reason})"))
        self._walks.clear()

    def finish_walk(self):
        for fut in self._walks:
            if not fut.done():
                fut.set_result(None)
        self._walks.clear()


async def settle(n: int = 50) -> None:
    for _ in range(n):
        await asyncio.sleep(0)


def walk(label):
    return {"kind": "command", "blockId": label, "label": label, "type": "LINE_WALK",
            "params": {"direction": "forward", "distance": 1.0}}


class Bridge:
    def __init__(self, make_config, watch_battery=False):
        self.adapter = _MotionAdapter(sdk_state="balance_stand")
        self.config = make_config()
        self.safety = SafetyManager(self.config)
        self.acks = []
        self.events = []
        # One reading, seen by the safety gate and by the run's battery watch,
        # as main.py feeds both from latest_battery.
        self.battery = 80.0
        self.sender = CommandSender(
            self.adapter, self.safety, self.acks.append,
            battery_percent_provider=lambda: self.battery,
        )

        def robot_view():
            return RobotView(
                sdk_connected=True, abstract_state="STAND", sdk_state=self.adapter._sdk_state,
                posture="upright", battery_percent=self.battery, obstacle_avoidance=False,
                state_age_s=0.0,
            )

        self.host = BridgeExecutorHost(self.sender, self.safety, robot_view, self.adapter,
                                       robot_id="robot-dev-01")
        extra = {"min_battery_pct": self.config.safety_min_battery_pct} if watch_battery else {}
        self.executor = MissionExecutor(
            self.host,
            lambda run_id: RunReporter(run_id, self.events.append, lambda rid, evs: None,
                                       lambda: "2026-10-29T00:00:00Z"),
            on_change=lambda: None,
            **extra,
        )
        self.sender.attach_mission_executor(self.executor)

    async def send(self, type_, initiated_by=OPERATOR, params=None) -> Command:
        command = Command(command_id=f"c-{len(self.acks)}", robot_id="robot-dev-01", type=type_,
                          label=type_, params=params, initiated_by=initiated_by)
        returned = await self.sender.handle_command(command)
        await settle()
        return returned

    async def start(self, *steps, initiated_by=OPERATOR):
        return await self.send("START_MISSION", initiated_by,
                               {"run_id": RUN, "steps": list(steps), "max_duration_s": None})

    def kinds(self):
        return [e.kind for e in self.events]

    def ended(self):
        ends = [e for e in self.events if e.kind == "run_ended"]
        assert len(ends) == 1, self.kinds()
        return ends[0].result, ends[0].reason


async def test_start_mission_returns_once_the_run_is_running(make_config):
    b = Bridge(make_config)
    command = await b.start(walk("a"))
    # The ack means "started", not "finished": the walk is still in flight.
    assert command.current_stage == "execution_completed"
    assert b.executor.active_run is not None and b.executor.executing
    assert b.safety.control_owner == OWNER
    assert b.adapter.set_state_calls == ["balance_stand", "walk"]  # the warm-up
    assert len(b.adapter.line_walk_calls) == 1
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)
    assert b.safety.control_owner is None


async def test_mission_runs_steps_through_the_safety_gate(make_config):
    """A step the console would be refused is refused for the mission too."""
    b = Bridge(make_config)
    bad = {"kind": "command", "blockId": "s", "label": "Become a wheel", "type": "SET_STATE",
           "params": {"state": "wheel_loco"}}
    acks_before = len(b.acks)
    await b.start(bad, walk("never"))
    await b.executor.wait_idle()
    assert b.ended() == ("failed", "commandFailed")
    assert "wheel_loco" not in b.adapter.set_state_calls
    assert b.adapter.line_walk_calls == []
    # Internal steps publish no acks: only START_MISSION's own stages reached
    # the ack handler.
    assert {c.type for c in b.acks[acks_before:]} == {"START_MISSION"}


async def test_take_control_pauses_and_release_resumes_with_redo(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    assert len(b.adapter.line_walk_calls) == 1

    take = await b.send("TAKE_CONTROL")
    assert take.current_stage == "execution_completed"
    assert b.executor.active_run.status == "paused"
    assert b.safety.control_owner == OPERATOR
    assert "paused" in b.kinds()
    assert len(b.adapter.line_walk_calls) == 1  # nothing sent while paused

    release = await b.send("RELEASE_CONTROL", params={"resume_run": True})
    assert release.current_stage == "execution_completed"
    await settle()
    assert b.executor.active_run.status == "running"
    assert b.safety.control_owner == OWNER
    assert len(b.adapter.line_walk_calls) == 2  # "a" redone in full
    assert "resumed" in b.kinds()

    b.adapter.finish_walk()  # a
    await settle()
    b.adapter.finish_walk()  # b
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)
    assert len(b.adapter.line_walk_calls) == 3
    assert b.safety.control_owner is None


async def test_release_control_during_run_is_rejected_and_run_continues(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    cancels = list(b.adapter.cancel_motions_calls)

    release = await b.send("RELEASE_CONTROL", initiated_by="operator-other-tab")

    assert release.current_stage == "execution_failed"
    assert release.failure_reason == "REJECTED_MISSION_HOLDS_CONTROL"
    assert b.adapter.cancel_motions_calls == cancels  # the walk was not cut
    assert b.safety.control_owner == OWNER
    assert b.executor.executing
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


async def test_estop_pauses_the_run_and_resume_redoes_the_step(make_config):
    """E-Stop pauses the run (2026-11-26): the walk is cut, the run waits.
    Resume is refused while latched and while the robot is still in
    `passive`, and neither refusal ends the run; once Release E-Stop has the
    robot at `ready`, Resume stands it up and redoes the walk."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))

    estop = await b.send("ESTOP", initiated_by="anyone")

    assert estop.current_stage == "execution_completed"
    assert b.adapter.set_state_calls[-1] == "emergency"
    active = b.executor.active_run
    assert (active.status, active.paused_for) == ("paused", "estop")
    assert b.safety.control_owner is None  # the mission's hold, let go
    assert "run_ended" not in b.kinds() and "step_failed" not in b.kinds()
    assert len(b.adapter.line_walk_calls) == 1
    b.adapter._sdk_state = "passive"  # where `emergency` leaves the robot

    # test_resume_refused_while_latched_keeps_run_paused
    resume = await b.send("RESUME", params={"run_id": RUN})
    assert resume.failure_reason == "REJECTED_ESTOP"
    assert b.executor.active_run.paused_for == "estop"

    # test_resume_refused_in_passive_keeps_run_paused: the latch is clear, but
    # the robot never came out of `passive` (the remote is the fallback).
    b.adapter.try_set_state_answers = False
    reset = await b.send("RESET_ESTOP")
    assert reset.current_stage == "execution_failed" and not b.safety.estop_active
    resume = await b.send("RESUME", params={"run_id": RUN})
    assert resume.failure_reason == "REJECTED_ROBOT_IN_PASSIVE"
    assert b.executor.active_run.paused_for == "estop"
    assert "run_ended" not in b.kinds()

    b.adapter._sdk_state = "ready"  # woken with the remote: lying, energised
    states = len(b.adapter.set_state_calls)
    resume = await b.send("RESUME", params={"run_id": RUN})
    assert resume.current_stage == "execution_completed", resume.failure_reason

    assert b.adapter.set_state_calls[states:] == ["balance_stand", "walk"]  # the warm-up
    assert b.safety.control_owner == OWNER
    assert len(b.adapter.line_walk_calls) == 2  # "a" redone
    b.adapter.finish_walk()
    await settle()
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)
    assert len(b.adapter.line_walk_calls) == 3
    assert [e.actor for e in b.events if e.kind == "resumed"] == [OPERATOR]


async def test_estop_while_paused_makes_it_an_estop_pause_and_no_release_resumes_it(make_config):
    """E-Stop pressed while an operator holds a paused run, then Release
    E-Stop and a plain release of control: the run stays paused, as an E-Stop
    pause, and nothing is sent to the robot on its behalf."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL")
    assert b.executor.active_run.status == "paused"

    await b.send("ESTOP")
    assert b.executor.active_run.paused_for == "estop"
    assert b.safety.control_owner == OPERATOR  # never someone else's hold
    walks = len(b.adapter.line_walk_calls)
    states = list(b.adapter.set_state_calls)

    reset = await b.send("RESET_ESTOP")
    assert reset.current_stage == "execution_completed"
    # Not even with the flag: whoever paused it no longer decides alone.
    await b.send("RELEASE_CONTROL", params={"resume_run": True})
    await settle()

    assert b.executor.active_run.status == "paused"
    assert len(b.adapter.line_walk_calls) == walks == 1
    # RELEASE_CONTROL's own recovery only, never the mission's warm-up.
    assert b.adapter.set_state_calls == states + ["balance_stand"]
    assert "run_ended" not in b.kinds() and "resumed" not in b.kinds()
    await b.send("STOP_MISSION", params={"run_id": RUN})
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", "stopped")


async def test_stop_mission_from_any_operator_ends_the_run(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))

    stop = await b.send("STOP_MISSION", initiated_by="operator-elsewhere", params={"run_id": RUN})

    assert stop.current_stage == "execution_completed"
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", "stopped")
    assert "Stop mission" in b.adapter.cancel_motions_calls
    assert len(b.adapter.line_walk_calls) == 1
    assert b.safety.control_owner is None


async def test_operator_lights_work_during_a_run(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))

    led = await b.send("LED_SIGNAL", initiated_by="operator-elsewhere", params={"pattern": "blink"})
    drive = await b.send("SET_STATE", initiated_by="operator-elsewhere", params={"state": "walk"})

    assert led.current_stage == "execution_completed"
    assert b.adapter.set_led_calls == [{"pattern": "blink"}]
    # Anything that moves the robot is still the mission's alone.
    assert drive.current_stage == "execution_failed"
    assert drive.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert b.executor.executing
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


async def test_a_second_start_is_refused_with_its_code(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    second = await b.send("START_MISSION", params={"run_id": "r2", "steps": [walk("x")]})
    assert second.current_stage == "execution_failed"
    # The safety gate refuses it before the executor sees it: the mission holds control.
    assert second.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert b.executor.active_run.run_id == RUN
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


# --- Fix round 1 (Task 8 review) ---------------------------------------------


async def test_start_mission_with_a_nested_reset_estop_step_is_refused(make_config):
    """A program is not a way into the control plane. Release E-Stop's passive
    re-assert must stay reachable from an operator's RESET_ESTOP alone."""
    b = Bridge(make_config)
    program = [walk("a"), {"kind": "repeat", "blockId": "loop", "label": "loop", "times": 3,
                           "body": [{"kind": "command", "blockId": "sneaky", "label": "Release",
                                     "type": "RESET_ESTOP", "params": {}}]}]

    start = await b.start(*program)

    assert start.current_stage == "execution_failed"
    assert start.failure_reason.startswith("REJECTED_INVALID_PROGRAM: ")
    assert "RESET_ESTOP" in start.failure_reason and "sneaky" in start.failure_reason
    assert b.adapter.call_log == []  # nothing reached the robot, not even the warm-up
    assert b.executor.active_run is None and b.events == []
    assert b.safety.control_owner is None


async def test_stop_mission_for_an_unknown_run_is_a_noop(make_config):
    b = Bridge(make_config)
    stop = await b.send("STOP_MISSION", params={"run_id": "no-such-run"})
    assert stop.current_stage == "execution_completed"
    assert b.adapter.call_log == []

    await b.start(walk("a"))
    stop = await b.send("STOP_MISSION", params={"run_id": "no-such-run"})
    assert stop.current_stage == "execution_completed"
    assert b.executor.executing  # the run that is going was not touched
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


class _HeldWalkAdapter(_MotionAdapter):
    """Holds `set_state("walk")` open while `hold_walk` is set: the resume's
    warm-up then sits in its second step, as a real 2 s settle would."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.hold_walk = False
        self.walk_held = asyncio.Event()
        self._release = asyncio.Event()

    async def set_state(self, target, **_settle):
        await super().set_state(target)
        if target == "walk" and self.hold_walk:
            self.walk_held.set()
            await self._release.wait()


async def test_estop_during_resume_warm_up_keeps_the_run_paused_as_estop(make_config):
    """Review Focus 1 (2026-11-26): until then this ended the run `estop`.
    The resume never reclaims control nor reopens the gate, and the run waits
    for a Resume as an E-Stop pause."""
    b = Bridge(make_config)
    b.adapter = _HeldWalkAdapter(sdk_state="balance_stand")
    b.sender._adapter = b.adapter
    b.executor._host._adapter = b.adapter
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL")
    assert b.executor.active_run.status == "paused"

    b.adapter.hold_walk = True
    await b.send("RELEASE_CONTROL", params={"resume_run": True})
    await asyncio.wait_for(b.adapter.walk_held.wait(), 1.0)  # the resume is mid-warm-up

    estop = await b.send("ESTOP")
    assert estop.current_stage == "execution_completed"
    b.adapter._release.set()
    await settle()

    active = b.executor.active_run
    assert (active.status, active.paused_for) == ("paused", "estop")
    assert "resumed" not in b.kinds() and "run_ended" not in b.kinds()
    assert len(b.adapter.line_walk_calls) == 1  # "a" not redone yet
    assert b.safety.control_owner is None

    b.adapter.hold_walk = False
    await b.send("RESET_ESTOP")
    resume = await b.send("RESUME", params={"run_id": RUN})
    assert resume.current_stage == "execution_completed", resume.failure_reason
    assert len(b.adapter.line_walk_calls) == 2
    b.adapter.finish_walk()
    await settle()
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


# --- Final review C1: a step's pre-check must not outlive a Stop or take-over --


async def _block_next_precheck(b):
    """Make the NEXT handle_command block in get_sdk_state until the returned
    event is set: a mission step then sits in its pre-check, before the safety
    gate, as it would while a real robot answers slowly."""
    gate = asyncio.Event()
    orig = b.adapter.get_sdk_state
    holder = {"block_next": True}

    async def slow():
        if holder["block_next"]:
            holder["block_next"] = False
            await gate.wait()
        return await orig()

    b.adapter.get_sdk_state = slow
    return gate


async def test_stop_mission_during_a_steps_precheck_sends_no_motion(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    assert len(b.adapter.line_walk_calls) == 1
    gate = await _block_next_precheck(b)
    b.adapter.finish_walk()  # "b" starts, and blocks in its pre-check
    await settle()

    await b.send("STOP_MISSION", OPERATOR, {"run_id": RUN})
    gate.set()
    await settle(200)
    await b.executor.wait_idle()

    assert len(b.adapter.line_walk_calls) == 1, "second walk dispatched after Stop mission"
    assert b.ended() == ("aborted", "stopped")
    assert b.safety.control_owner is None


async def test_take_control_during_a_steps_precheck_sends_no_motion(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    gate = await _block_next_precheck(b)
    b.adapter.finish_walk()
    await settle()

    await b.send("TAKE_CONTROL", OPERATOR)
    gate.set()
    await settle(200)

    assert len(b.adapter.line_walk_calls) == 1, "mission walk dispatched after operator took control"
    assert b.safety.control_owner == OPERATOR
    assert b.executor.active_run.status == "paused"
    await b.send("STOP_MISSION", OPERATOR, {"run_id": RUN})
    await b.executor.wait_idle()


async def test_take_control_whose_warm_up_outlasts_a_steps_precheck(make_config):
    """The operator's warm-up takes real time on a robot, and the owner is
    still mission:<id> throughout it. A step whose pre-check finishes then
    must still be refused: the run is already paused."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    gate = await _block_next_precheck(b)
    b.adapter.finish_walk()
    await settle()
    warm = asyncio.Event()
    orig_set = b.adapter.set_state

    async def slow_set(target, **_settle):
        await warm.wait()
        return await orig_set(target)

    b.adapter.set_state = slow_set
    take = asyncio.create_task(b.send("TAKE_CONTROL", OPERATOR))
    await settle()
    assert b.safety.control_owner == OWNER  # mid warm-up: still the mission's
    gate.set()  # the step's pre-check finishes during the warm-up
    await settle(200)
    warm.set()
    await take
    await settle(200)

    assert len(b.adapter.line_walk_calls) == 1, "mission walk dispatched while operator was taking control"
    assert b.safety.control_owner == OPERATOR
    assert b.executor.active_run.status == "paused"
    await b.send("STOP_MISSION", OPERATOR, {"run_id": RUN})
    await b.executor.wait_idle()


async def test_time_cap_during_a_steps_precheck_sends_no_motion(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    gate = await _block_next_precheck(b)
    b.adapter.finish_walk()
    await settle()

    # What the watchdog does when the cap passes.
    b.executor._run.gate.stop("timeLimit", "failed")
    await b.executor._host.stop_motion("time limit")
    gate.set()
    await settle(200)
    await b.executor.wait_idle()

    assert len(b.adapter.line_walk_calls) == 1
    assert b.ended() == ("failed", "timeLimit")


async def test_a_mission_step_for_a_run_that_is_not_active_is_refused(make_config):
    """A command claiming mission:<id> for a run the executor does not have is
    refused at the gate, even with that label holding control."""
    b = Bridge(make_config)
    b.safety.acquire_control("mission:ghost")
    step = await b.send("LINE_WALK", "mission:ghost", {"direction": "forward", "distance": 1.0})
    assert step.current_stage == "execution_failed"
    assert step.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
    assert b.adapter.line_walk_calls == []


# --- Final review C2: only the pausing operator's explicit release resumes ---


async def test_a_release_without_resume_run_hands_control_back_and_leaves_the_run_paused(make_config):
    """The console's 60 s deadman auto-release sends no flag. It must not
    resume a mission on a robot nobody is watching any more."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL")
    walks = len(b.adapter.line_walk_calls)

    release = await b.send("RELEASE_CONTROL")
    await settle()

    assert release.current_stage == "execution_completed"
    assert b.safety.control_owner is None
    assert b.executor.active_run.status == "paused"
    assert "resumed" not in b.kinds()
    assert len(b.adapter.line_walk_calls) == walks
    assert b.executor.executing is False
    await b.send("STOP_MISSION", params={"run_id": RUN})
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", "stopped")


async def test_resume_run_from_another_operator_does_not_resume(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL", OPERATOR)

    # RELEASE_CONTROL from a non-owner passes the gate (a stuck hold can always
    # be handed back), but it is not the pausing operator's to resume.
    release = await b.send("RELEASE_CONTROL", "operator-other", {"resume_run": True})
    await settle()

    assert release.current_stage == "execution_completed"
    assert b.safety.control_owner is None
    assert b.executor.active_run.status == "paused"
    assert "resumed" not in b.kinds()
    assert len(b.adapter.line_walk_calls) == 1


async def test_the_pausing_operator_can_resume_after_a_deadman_release(make_config):
    """A deadman release leaves the run paused; the same operator can take
    control again and release with resume_run to carry on."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL", OPERATOR)
    await b.send("RELEASE_CONTROL", OPERATOR)  # deadman: no flag
    assert b.executor.active_run.status == "paused"

    await b.send("TAKE_CONTROL", OPERATOR)
    await b.send("RELEASE_CONTROL", OPERATOR, {"resume_run": True})
    await settle()

    assert b.executor.active_run.status == "running"
    assert b.safety.control_owner == OWNER
    assert len(b.adapter.line_walk_calls) == 2  # "a" redone
    b.adapter.finish_walk()
    await settle()
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)


# --- Final review I1: passive by the handheld remote mid-run ----------------


async def test_remote_passive_during_a_wait_ends_the_run_and_nothing_moves(make_config):
    """E-Stop from the handheld remote (or the robot's protective passive)
    while the program waits. Even if the robot is recovered before the wait
    would have ended, the run is over: the next walk is never sent."""
    b = Bridge(make_config)
    await b.start({"kind": "wait", "blockId": "w", "label": "w", "seconds": 30}, walk("a"))
    await settle()
    b.adapter._sdk_state = "passive"  # the remote; the bridge did not send it
    await asyncio.sleep(0.7)  # more than one guard poll
    b.adapter._sdk_state = "balance_stand"  # ... and recovered by the remote
    await asyncio.wait_for(b.executor.wait_idle(), 2.0)

    assert b.ended() == ("aborted", "poweredDown")
    assert b.adapter.line_walk_calls == []
    assert b.safety.control_owner is None
    assert "passive" not in b.adapter.set_state_calls


# --- Battery tiers through the real command path (ruling 2026-10-30) ---------
async def test_start_mission_is_refused_below_the_battery_threshold(make_config):
    b = Bridge(make_config, watch_battery=True)
    b.battery = 10.0
    command = await b.start(walk("a"))
    assert command.current_stage == "execution_failed"
    assert command.failure_reason == "REJECTED_LOW_BATTERY"
    assert b.executor.active_run is None
    assert b.adapter.set_state_calls == []


async def test_an_operator_can_take_over_and_drive_home_between_floor_and_threshold(make_config):
    b = Bridge(make_config)
    b.battery = 10.0
    assert (await b.send("TAKE_CONTROL")).current_stage == "execution_completed"
    assert (await b.send("SET_STATE", params={"state": "balance_stand"})).current_stage == \
        "execution_completed"
    walk_cmd = await b.send("LINE_WALK", params={"direction": "forward", "distance": 1.0})
    assert walk_cmd.failure_reason == "REJECTED_LOW_BATTERY"  # new work stays refused
    b.battery = 1.0
    sit = await b.send("SET_STATE", params={"state": "stand_down"})
    assert sit.current_stage == "execution_completed"
    stand = await b.send("SET_STATE", params={"state": "balance_stand"})
    assert stand.failure_reason == "REJECTED_BATTERY_CRITICAL"
    release = await b.send("RELEASE_CONTROL")
    assert release.current_stage == "execution_completed"


async def test_a_running_mission_crossing_the_threshold_lies_down_and_releases(make_config):
    b = Bridge(make_config, watch_battery=True)
    await b.start(walk("a"), walk("b"))
    assert len(b.adapter.line_walk_calls) == 1
    b.battery = 14.0
    await asyncio.wait_for(b.executor.wait_idle(), 3.0)

    assert b.ended() == ("aborted", "lowBattery")
    assert len(b.adapter.line_walk_calls) == 1  # "a" cut, "b" never sent
    assert b.adapter.set_state_calls[-1] == "ready"  # the quad's safe-stop state
    assert "passive" not in b.adapter.set_state_calls
    log = b.adapter.call_log
    assert log.index(("cancel_motions", "low battery")) < log.index(("set_state", "ready"))
    assert b.safety.control_owner is None


async def test_a_paused_mission_crossing_the_threshold_ends_without_moving(make_config):
    b = Bridge(make_config, watch_battery=True)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL")
    assert b.executor.active_run.status == "paused"
    states = list(b.adapter.set_state_calls)
    b.battery = 12.0
    await asyncio.wait_for(b.executor.wait_idle(), 3.0)

    assert b.ended() == ("aborted", "lowBattery")
    assert b.adapter.set_state_calls == states  # no SET_STATE on the run's behalf
    assert b.safety.control_owner == OPERATOR


async def test_lie_down_never_fights_an_estop(make_config):
    b = Bridge(make_config)
    b.safety.trigger_estop()
    await b.host.lie_down("low battery")
    assert b.adapter.set_state_calls == []


async def test_lie_down_never_wakes_a_passive_robot(make_config):
    b = Bridge(make_config)
    b.adapter._sdk_state = "passive"
    await b.host.lie_down("low battery")
    assert b.adapter.set_state_calls == []


async def test_lie_down_uses_the_wheel_safe_stop_state(make_config):
    b = Bridge(make_config)
    b.adapter.robot_type = "wheel"
    await b.host.lie_down("low battery")
    assert b.adapter.set_state_calls == ["ready"]


@pytest.mark.parametrize("seen", ["ready", "stand_down"])
async def test_lie_down_always_sends_the_safe_stop_target(make_config, seen):
    """Review 2026-10-30: a resume's warm-up can be passing through `ready`
    when the lie-down reads the state, so it is never skipped on that reading.
    Only `passive` (and the E-Stop latch) leave the robot alone."""
    b = Bridge(make_config)
    b.adapter._sdk_state = seen
    await b.host.lie_down("low battery")
    assert b.adapter.set_state_calls == ["ready"]


async def test_take_control_is_refused_while_the_low_battery_lie_down_runs(make_config):
    b = Bridge(make_config, watch_battery=True)
    release_lie_down = asyncio.Event()
    plain_set_state = b.adapter.set_state

    async def slow_set_state(target, **_settle):
        await plain_set_state(target)
        if target == "ready":
            await release_lie_down.wait()

    b.adapter.set_state = slow_set_state
    await b.start(walk("a"))
    b.battery = 12.0
    for _ in range(100):
        if b.executor.lying_down:
            break
        await asyncio.sleep(0.02)
    assert b.executor.lying_down

    take = await b.send("TAKE_CONTROL")
    assert take.current_stage == "execution_failed"
    assert take.failure_reason == "REJECTED_ROBOT_LYING_DOWN"
    assert b.safety.control_owner == OWNER  # the mission still holds it, lying down

    release_lie_down.set()
    await asyncio.wait_for(b.executor.wait_idle(), 3.0)
    assert b.ended() == ("aborted", "lowBattery")
    assert b.safety.control_owner is None
    # Once it is down, the operator can take over (10%: drive-home tier).
    again = await b.send("TAKE_CONTROL")
    assert again.current_stage == "execution_completed"


async def test_an_unattended_run_estopped_and_never_released_is_ended_estop_by_idle(make_config):
    """2026-12-10: a scheduled run E-Stopped with nobody there. The robot is
    left in `passive` (motors off) -- nothing stands it up, nothing resumes
    the run -- and once the idle timeout passes, the bridge ends the run
    aborted/estop while the latch is still set, sending the robot nothing.
    Before, idle did nothing under the latch and the run stayed paused for
    good, holding the robot busy for every later patrol."""
    from idle_monitor import IdleMonitor
    from main import make_idle_mission_active, make_idle_release, make_idle_while_down

    b = Bridge(make_config)
    now = [1000.0]
    idle = IdleMonitor(
        b.adapter, make_config(idle_passive_timeout_s=300.0), clock=lambda: now[0],
        estop_active_provider=lambda: b.safety.estop_active,
        mission_active_provider=make_idle_mission_active(b.safety, b.executor),
        on_release_control=make_idle_release(b.safety, b.executor),
        on_idle_while_down=make_idle_while_down(b.executor),
    )
    await b.start(walk("a"), walk("b"))
    await b.send("ESTOP", initiated_by="operator-remote")
    idle.record_command()  # the ESTOP, as main.py records every command
    b.adapter._sdk_state = "passive"
    after_estop = list(b.adapter.set_state_calls)
    assert after_estop[-1] == "emergency"
    assert b.executor.active_run.paused_for == "estop"

    now[0] += 299.0
    await idle.check_once()
    assert b.executor.active_run is not None and "run_ended" not in b.kinds()

    now[0] += 2.0
    await idle.check_once()
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", "estop")
    assert b.safety.estop_active           # still latched: only a person releases it
    assert b.adapter.set_state_calls == after_estop  # nothing sent to the robot
    assert len(b.adapter.line_walk_calls) == 1 and "resumed" not in b.kinds()


async def test_the_operator_in_control_starts_a_mission_and_it_takes_their_control(make_config):
    """Operator's ruling 2026-12-11: "if I start a mission and I have control
    we just start the mission"."""
    b = Bridge(make_config)
    await b.send("TAKE_CONTROL", OPERATOR)
    assert b.safety.control_owner == OPERATOR
    command = await b.start(walk("a"))
    assert command.current_stage == "execution_completed"
    assert b.safety.control_owner == OWNER and b.executor.executing


async def test_the_run_gives_its_starters_control_back_when_it_ends(make_config):
    """Operator, 2026-12-13: "when mission over lets release the control so I
    don't have to press release control and take control just to have it back"."""
    b = Bridge(make_config)
    await b.send("TAKE_CONTROL", OPERATOR)
    await b.start(walk("a"))
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.ended() == ("completed", None)
    assert b.safety.control_owner == OPERATOR


async def test_a_run_started_without_control_leaves_nobody_holding_it(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    assert b.safety.control_owner is None


async def test_a_stopped_run_also_gives_its_starters_control_back(make_config):
    b = Bridge(make_config)
    await b.send("TAKE_CONTROL", OPERATOR)
    await b.start(walk("a"))
    await b.send("STOP_MISSION", OPERATOR, {"run_id": RUN})
    await b.executor.wait_idle()
    assert b.safety.control_owner == OPERATOR


async def test_control_held_by_someone_else_still_refuses_the_start(make_config):
    b = Bridge(make_config)
    await b.send("TAKE_CONTROL", "operator-other")
    command = await b.start(walk("a"))
    assert command.current_stage != "execution_completed"
    assert b.safety.control_owner == "operator-other" and b.executor.active_run is None


async def test_a_refused_program_leaves_the_operators_control_alone(make_config):
    b = Bridge(make_config)
    await b.send("TAKE_CONTROL", OPERATOR)
    command = await b.send("START_MISSION", OPERATOR, {"run_id": RUN, "steps": [], "max_duration_s": None})
    assert command.current_stage != "execution_completed"
    assert b.safety.control_owner == OPERATOR
