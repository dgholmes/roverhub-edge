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
    def __init__(self, make_config):
        self.adapter = _MotionAdapter(sdk_state="balance_stand")
        self.safety = SafetyManager(make_config())
        self.acks = []
        self.events = []
        self.sender = CommandSender(
            self.adapter, self.safety, self.acks.append, battery_percent_provider=lambda: 80.0,
        )

        def robot_view():
            return RobotView(
                sdk_connected=True, abstract_state="STAND", sdk_state=self.adapter._sdk_state,
                posture="upright", battery_percent=80.0, obstacle_avoidance=False,
            )

        host = BridgeExecutorHost(self.sender, self.safety, robot_view, self.adapter,
                                  robot_id="robot-dev-01")
        self.executor = MissionExecutor(
            host,
            lambda run_id: RunReporter(run_id, self.events.append, lambda rid, evs: None,
                                       lambda: "2026-10-29T00:00:00Z"),
            on_change=lambda: None,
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


async def test_estop_ends_the_run_as_estop(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))

    estop = await b.send("ESTOP", initiated_by="anyone")

    assert estop.current_stage == "execution_completed"
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", "estop")
    assert b.adapter.set_state_calls[-1] == "emergency"
    assert len(b.adapter.line_walk_calls) == 1
    assert b.executor.active_run is None
    assert b.safety.control_owner is None


async def test_estop_while_paused_ends_run_and_release_estop_does_not_resume(make_config):
    """Review focus: E-Stop pressed while paused, then Release E-Stop. The run
    stays ended and nothing is sent to the robot on its behalf again."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL")
    assert b.executor.active_run.status == "paused"

    await b.send("ESTOP")
    await b.executor.wait_idle()
    assert b.ended() == ("aborted", "estop")
    walks = len(b.adapter.line_walk_calls)
    states = list(b.adapter.set_state_calls)

    reset = await b.send("RESET_ESTOP")
    assert reset.current_stage == "execution_completed"
    # And a release of control, the other way a paused run would resume.
    await b.send("RELEASE_CONTROL")
    await settle()

    assert b.executor.active_run is None
    assert len(b.adapter.line_walk_calls) == walks == 1
    # RELEASE_CONTROL's own recovery only, never the mission's warm-up.
    assert b.adapter.set_state_calls == states + ["balance_stand"]
    assert b.kinds().count("run_ended") == 1 and "resumed" not in b.kinds()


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

    async def set_state(self, target):
        await super().set_state(target)
        if target == "walk" and self.hold_walk:
            self.walk_held.set()
            await self._release.wait()


async def test_estop_during_resume_warm_up_ends_the_run_as_estop(make_config):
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
    await b.executor.wait_idle()

    assert b.ended() == ("aborted", "estop")
    assert "resumed" not in b.kinds()
    assert len(b.adapter.line_walk_calls) == 1  # "a" never redone
    assert b.safety.control_owner is None
    assert b.executor.active_run is None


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

    async def slow_set(target):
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
