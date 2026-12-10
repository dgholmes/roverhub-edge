"""mission_executor: the run lifecycle around program_runner (spec §6).

Everything runs against a FakeHost, so no CommandSender, SafetyManager or SDK is
involved; Task 8's integration tests cover those. Time is virtual: the gate's
waits and the watchdog's tick both go through `VirtualClock.sleep`, and only
`advance()` moves the clock, so the time-cap case covers 71 s without waiting.
"""
import asyncio

import pytest

from mission_executor import UNREACHABLE_AFTER_S, MissionExecutor, MissionRejected
from program_runner import RobotView, SendResult, guard_failure
from run_reporter import RunReporter
from shared.schemas.missions import CommandStep, SpeechSpec, WaitStep

RUN = "r1"
OWNER = f"mission:{RUN}"


def view(**over) -> RobotView:
    base = dict(
        sdk_connected=True,
        abstract_state="STAND",
        sdk_state="balance_stand",
        posture="upright",
        battery_percent=80.0,
        obstacle_avoidance=False,
        state_age_s=0.0,
    )
    base.update(over)
    return RobotView(**base)


def cmd(label: str, type_: str = "LINE_WALK", **kw) -> CommandStep:
    return CommandStep(kind="command", blockId=label, label=label, type=type_, **kw)


def wait(label: str, seconds: float) -> WaitStep:
    return WaitStep(kind="wait", blockId=label, label=label, seconds=seconds)


async def settle(n: int = 30) -> None:
    for _ in range(n):
        await asyncio.sleep(0)


class VirtualClock:
    """A clock that only moves on `advance()`; `sleep` waits for virtual time."""

    def __init__(self):
        self.t = 0.0
        self._waiters = []

    def __call__(self) -> float:
        return self.t

    async def sleep(self, seconds: float) -> None:
        if seconds <= 0:
            await asyncio.sleep(0)
            return
        fut = asyncio.get_running_loop().create_future()
        entry = (self.t + seconds, fut)
        self._waiters.append(entry)
        try:
            await fut
        finally:
            if entry in self._waiters:
                self._waiters.remove(entry)

    async def advance(self, dt: float) -> None:
        target = self.t + dt
        while True:
            due = [w for w in self._waiters if w[0] <= target and not w[1].done()]
            if not due:
                break
            nxt = min(w[0] for w in due)
            self.t = nxt
            for when, fut in list(self._waiters):
                if when <= nxt and not fut.done():
                    fut.set_result(None)
            await settle()
        self.t = target
        await settle()


class FakeHost:
    def __init__(self):
        self.owner = None
        self.estop = False
        self.view = view()
        self.calls = []  # ordered record of lifecycle calls
        self.steps = []  # (type, label, initiated_by)
        self.stops = []
        self.lie_downs = []
        self.warm_ups = 0
        self.releases = 0
        self.blocking = set()  # labels whose run_step waits for finish() or stop_motion()
        self.outcomes = {}  # label -> outcome for non-blocking steps
        self._pending = []  # (label, future)
        # Route legs (0.0.16): `legs` answers navigate() in order, then every
        # leg arrives; a waypoint in `blocking` waits like a blocking step
        # (finish("leg:<wp>", answer) or stop_motion()).
        self.legs = []
        self.navigations = []  # (waypoint_id, owner)
        self.hand_backs = []

    async def navigate(self, step, owner):
        self.navigations.append((step.waypointId, owner))
        self.calls.append(f"navigate:{step.waypointId}")
        if step.waypointId in self.blocking:
            fut = asyncio.get_running_loop().create_future()
            self._pending.append((f"leg:{step.waypointId}", fut))
            answer = await fut
        elif self.legs:
            answer = self.legs.pop(0)
        else:
            answer = ("arrived", None, None)
        # stop_motion() answers a cut leg with a bare word, as for a command.
        return answer if isinstance(answer, tuple) else ("failed", answer, None)

    async def hand_back(self, reason, owner):
        self.hand_backs.append(reason)
        self.calls.append(f"hand_back:{reason}")
        if self.owner == owner:
            self.release_control()

    async def run_step(self, type, params, label, initiated_by):
        self.steps.append((type, label, initiated_by))
        if label in self.blocking:
            fut = asyncio.get_running_loop().create_future()
            self._pending.append((label, fut))
            return SendResult(await fut)
        return SendResult(self.outcomes.get(label, "completed"))

    def finish(self, label, outcome="completed"):
        for lbl, fut in list(self._pending):
            if lbl == label and not fut.done():
                fut.set_result(outcome)
                self._pending.remove((lbl, fut))

    async def warm_up(self):
        self.warm_ups += 1
        self.calls.append("warm_up")

    def acquire_control(self, owner):
        self.owner = owner
        self.calls.append(f"acquire:{owner}")

    def release_control(self):
        self.releases += 1
        self.owner = None
        self.calls.append("release")

    def control_owner(self):
        return self.owner

    async def stop_motion(self, reason):
        self.stops.append(reason)
        self.calls.append(f"stop_motion:{reason}")
        # cancel_motions(): an in-flight motion comes back cancelled.
        for _lbl, fut in list(self._pending):
            if not fut.done():
                fut.set_result("cancelled")
        self._pending.clear()

    async def lie_down(self, reason):
        """BridgeExecutorHost.lie_down: cut the mission's motion and lie the
        robot down in its safe-stop state."""
        self.lie_downs.append(reason)
        self.calls.append(f"lie_down:{reason}")
        for _lbl, fut in list(self._pending):
            if not fut.done():
                fut.set_result("cancelled")
        self._pending.clear()

    def robot(self):
        return self.view

    def estop_active(self):
        return self.estop

    async def stairs(self, step, owner, may_continue):
        """One attempt at a Stairs step: waits like a blocking step
        (finish("stairs:<block>", answer) or stop_motion())."""
        self.calls.append(f"stairs:{step.blockId}")
        fut = asyncio.get_running_loop().create_future()
        self._pending.append((f"stairs:{step.blockId}", fut))
        answer = await fut
        return answer if isinstance(answer, tuple) else ("cancelled", answer)


class Harness:
    def __init__(self, upload_fails=False, min_battery_pct=0.0):
        self.host = FakeHost()
        self.clock = VirtualClock()
        self.events = []
        self.uploaded = []
        self.changes = 0
        self.reporters = {}

        def upload(run_id, events):
            if upload_fails:
                raise OSError("cloud unreachable")
            self.uploaded.extend(events)

        def factory(run_id):
            r = RunReporter(run_id, self.events.append, upload, lambda: "2026-10-29T00:00:00Z")
            self.reporters[run_id] = r
            return r

        def on_change():
            self.changes += 1

        self.ex = MissionExecutor(
            self.host, factory, on_change,
            clock=self.clock, clock_iso=lambda: "2026-10-29T00:00:00Z", sleep=self.clock.sleep,
            **({"min_battery_pct": min_battery_pct} if min_battery_pct else {}),
        )

    def kinds(self):
        return [e.kind for e in self.events]

    def ended(self):
        ends = [e for e in self.events if e.kind == "run_ended"]
        assert len(ends) == 1, self.kinds()
        return ends[0].result, ends[0].reason

    async def take_control(self, operator="operator-dev"):
        """What command_sender does on TAKE_CONTROL: pause, then hand control over."""
        await self.ex.pause_for_operator(operator)
        self.host.owner = operator
        await settle()

    async def release(self, operator="operator-dev"):
        """What command_sender does on RELEASE_CONTROL with resume_run: clear
        the owner, then resume."""
        self.host.owner = None
        self.ex.resume_after_release(operator)
        await settle()

    async def estop(self):
        """What command_sender does on ESTOP: latch, pause the run
        (synchronously, before any await), then cut every motion."""
        self.host.estop = True
        self.ex.pause_for_estop()
        await self.host.stop_motion("E-Stop")
        await settle()

    def release_estop(self, sdk_state="ready"):
        """RESET_ESTOP: the latch clears and the robot lies, energised, at
        `ready`. It is never stood up."""
        self.host.estop = False
        self.host.view = view(abstract_state="STAND", sdk_state=sdk_state)


# --- start -------------------------------------------------------------------
async def test_start_rejects_when_a_run_is_active():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    with pytest.raises(MissionRejected) as e:
        await h.ex.start("r2", [cmd("x")], None)
    assert e.value.code == "REJECTED_RUN_ACTIVE"
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


@pytest.mark.parametrize("holder", ["operator-dev", "mission:other"])
async def test_start_rejects_when_someone_holds_control(holder):
    h = Harness()
    h.host.owner = holder
    with pytest.raises(MissionRejected) as e:
        await h.ex.start(RUN, [cmd("a")], None)
    assert e.value.code == "REJECTED_CONTROL_HELD"
    assert e.value.message
    assert h.host.owner == holder
    assert h.host.warm_ups == 0 and h.events == [] and h.ex.active_run is None


@pytest.mark.parametrize(
    "setup, steps, code",
    [
        (lambda host: setattr(host, "view", view(posture="fallen")), [cmd("a")], "REJECTED_ROBOT_FALLEN"),
        (lambda host: setattr(host, "view", view(state_age_s=1.6)), [cmd("a")],
         "REJECTED_ROBOT_STATE_STALE"),
        (lambda host: setattr(host, "view", view(state_age_s=None)), [cmd("a")],
         "REJECTED_ROBOT_STATE_STALE"),
        (lambda host: setattr(host, "view", view(abstract_state="FAULT")), [cmd("a")], "REJECTED_ROBOT_FAULT"),
        (lambda host: setattr(host, "estop", True), [cmd("a")], "REJECTED_ESTOP"),
        (lambda host: setattr(host, "view", view(abstract_state="E_STOP")), [cmd("a")], "REJECTED_ESTOP"),
        (lambda host: None, [], "REJECTED_NO_STEPS"),
    ],
)
async def test_start_rejects_fallen_fault_estop_and_empty_steps(setup, steps, code):
    h = Harness()
    setup(h.host)
    with pytest.raises(MissionRejected) as e:
        await h.ex.start(RUN, steps, None)
    assert e.value.code == code
    assert h.host.warm_ups == 0 and h.host.owner is None and h.events == []
    assert h.ex.active_run is None and h.ex.executing is False


async def test_start_warms_up_claims_control_and_emits_run_started():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    assert h.host.calls[:2] == ["warm_up", f"acquire:{OWNER}"]
    assert h.events[0].kind == "run_started" and h.events[0].run_id == RUN
    run = h.ex.active_run
    assert run.run_id == RUN and run.status == "running"
    assert run.started_at == "2026-10-29T00:00:00Z"
    assert h.ex.executing is True
    await settle()
    assert h.host.steps == [("LINE_WALK", "a", OWNER)]
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_completed_run_releases_its_own_control_and_emits_run_ended_completed():
    h = Harness()
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await h.ex.wait_idle()
    assert [s[1] for s in h.host.steps] == ["a", "b"]
    assert h.ended() == ("completed", None)
    assert h.kinds() == [
        "run_started",
        "step_started", "step_done",
        "step_started", "step_done",
        "run_ended",
    ]
    assert [e.block_id for e in h.events if e.kind.startswith("step_")] == ["a", "a", "b", "b"]
    assert [e.message for e in h.events if e.kind == "step_started"] == ["a", "b"]
    assert h.host.owner is None and h.host.releases == 1
    assert h.ex.active_run is None and h.ex.executing is False


async def test_failed_step_ends_failed_with_reason_and_step_failed_event():
    h = Harness()
    h.host.outcomes["a"] = "failed"
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await h.ex.wait_idle()
    assert h.ended() == ("failed", "commandFailed")
    failed = [e for e in h.events if e.kind == "step_failed"]
    assert len(failed) == 1 and failed[0].reason == "commandFailed"
    assert [s[1] for s in h.host.steps] == ["a"]


# --- pause / resume ----------------------------------------------------------
async def test_pause_then_resume_redoes_the_step_and_reclaims_control():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.take_control()
    # Pause before cancel: the cancelled step is a pause, not a failure.
    assert h.host.stops == ["operator took control"]
    assert h.ex.executing is False and h.ex.active_run.status == "paused"
    assert "paused" in h.kinds() and "run_ended" not in h.kinds()
    assert len(h.host.steps) == 1  # nothing resent while paused

    await h.release()
    assert h.host.warm_ups == 2  # start, and resume (robot was up)
    assert h.host.owner == OWNER
    assert h.ex.executing is True and h.ex.active_run.status == "running"
    # Reclaim and warm up before the runner wakes: resumed comes after the claim.
    i_warm = len(h.host.calls) - 1 - h.host.calls[::-1].index("warm_up")
    assert h.host.calls[i_warm + 1] == f"acquire:{OWNER}"
    assert h.kinds().index("resumed") > h.kinds().index("paused")

    assert [s[1] for s in h.host.steps] == ["a", "a"]  # redone in full
    h.host.finish("a")
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)
    assert [s[1] for s in h.host.steps] == ["a", "a", "b"]
    assert h.host.owner is None


async def test_resume_does_not_stand_a_robot_the_program_laid_down():
    h = Harness()
    h.host.blocking.add("b")
    steps = [cmd("down", "SET_STATE", params={"state": "ready"}), cmd("b", "SPEAK", params={"clip_id": "c"})]
    await h.ex.start(RUN, steps, None)
    await settle()
    await h.take_control()
    await h.release()
    assert h.host.warm_ups == 1  # only the start's
    assert h.host.owner == OWNER
    assert "resumed" in h.kinds()
    h.host.finish("b")
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)


async def test_resume_stands_the_robot_up_again_after_a_later_set_state_up():
    h = Harness()
    h.host.blocking.add("b")
    steps = [
        cmd("down", "SET_STATE", params={"state": "stand_down"}),
        cmd("up", "SET_STATE", params={"state": "balance_stand"}),
        cmd("b"),
    ]
    await h.ex.start(RUN, steps, None)
    await settle()
    await h.take_control()
    await h.release()
    assert h.host.warm_ups == 2
    h.host.finish("b")
    await h.ex.wait_idle()


@pytest.mark.parametrize(
    "robot, reason",
    [
        (view(posture="fallen"), "fallen"),
        (view(abstract_state="FAULT"), "fault"),
        (view(abstract_state="E_STOP"), "estop"),
        (view(sdk_connected=False), "unreachable"),
        (view(abstract_state="PASSIVE", sdk_state="passive"), "poweredDown"),
    ],
)
async def test_resume_aborts_when_robot_is_fallen(robot, reason):
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control()
    h.host.view = robot
    await h.release()
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", reason)
    assert "resumed" not in h.kinds()
    assert h.host.warm_ups == 1
    assert len(h.host.steps) == 1
    assert h.host.owner is None


async def test_resume_is_a_noop_when_not_paused():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    h.ex.resume_after_release("operator-dev")
    await settle()
    assert h.host.warm_ups == 1 and "resumed" not in h.kinds()
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_take_control_again_during_resume_keeps_the_run_paused():
    h = Harness()
    h.host.blocking.add("a")
    gate_open = asyncio.Event()

    async def slow_warm_up():
        h.host.warm_ups += 1
        if h.host.warm_ups == 2:
            await gate_open.wait()

    h.host.warm_up = slow_warm_up
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control()
    await h.release()  # resume now blocked in its warm-up
    await h.take_control("operator-2")  # a second take-over lands mid-resume
    gate_open.set()
    await settle()
    assert h.host.owner == "operator-2"  # never taken from a person
    assert h.ex.active_run.status == "paused"
    assert "resumed" not in h.kinds()
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    assert h.host.owner == "operator-2"


# --- ending ------------------------------------------------------------------
async def test_stop_ends_aborted_stopped_and_stops_motion():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.ex.stop("some-other-run")  # unknown run: no-op
    assert h.host.stops == [] and h.ex.active_run is not None
    await h.ex.stop(RUN)
    assert h.host.stops == ["Stop mission"]
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "stopped")
    assert [s[1] for s in h.host.steps] == ["a"]
    assert h.host.owner is None
    await h.ex.stop(RUN)  # ended run: no-op
    assert h.host.stops == ["Stop mission"]


async def test_time_limit_counts_running_time_only():
    h = Harness()
    await h.ex.start(RUN, [wait("w", 1000)], 10)
    await settle()
    await h.clock.advance(6)
    await h.take_control()
    await h.clock.advance(60)  # paused: none of this counts
    assert "run_ended" not in h.kinds()
    await h.release()
    await h.clock.advance(4)  # 10 s of running time: not past the cap yet
    assert "run_ended" not in h.kinds()
    await h.clock.advance(1)  # 11 s
    await h.ex.wait_idle()
    assert h.ended() == ("failed", "timeLimit")
    assert h.host.stops[-1] == "time limit"
    assert h.clock.t == 71


async def test_no_cap_means_no_time_limit():
    h = Harness()
    await h.ex.start(RUN, [wait("w", 500)], None)
    await settle()
    await h.clock.advance(500)
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)


async def test_abort_while_paused_ends_run_without_resuming():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control()
    stops_before = list(h.host.stops)
    h.ex.abort("estop")
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "estop")
    assert h.host.stops == stops_before  # abort never moves the robot
    h.host.owner = None
    h.ex.resume_after_release("operator-dev")
    await settle()
    assert "resumed" not in h.kinds()
    assert h.host.warm_ups == 1 and len(h.host.steps) == 1
    assert h.ex.active_run is None


async def test_abort_with_failed_result():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    h.ex.abort("poweredDown", "failed")
    h.host.finish("a", "failed")
    await h.ex.wait_idle()
    assert h.ended() == ("failed", "poweredDown")


async def test_run_completes_with_uploads_failing():
    h = Harness(upload_fails=True)
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    # wait_idle must not wait for the upload queue to drain, which never happens.
    await asyncio.wait_for(h.ex.wait_idle(), timeout=2)
    assert h.ended() == ("completed", None)  # published live all the same
    reporter = h.reporters[RUN]
    assert reporter.pending > 0
    assert any(e.kind == "run_ended" for e in reporter._queue)
    for t in list(h.ex._flush_tasks):
        t.cancel()
    await settle()


async def test_active_run_tracks_step_label_and_paused_redo_label():
    h = Harness()
    h.host.blocking.add("Walk 2 m")
    await h.ex.start(RUN, [cmd("Say hi", "SPEAK", params={"clip_id": "c"}), cmd("Walk 2 m")], None)
    await settle()
    run = h.ex.active_run
    assert run.step_label == "Walk 2 m" and run.block_id == "Walk 2 m"
    assert run.status == "running" and run.redo_step_label is None
    changes = h.changes
    await h.take_control()
    run = h.ex.active_run
    assert run.status == "paused" and run.redo_step_label == "Walk 2 m"
    assert h.changes > changes
    paused = [e for e in h.events if e.kind == "paused"]
    assert paused[0].block_id == "Walk 2 m"
    await h.release()
    run = h.ex.active_run
    assert run.status == "running" and run.redo_step_label is None
    h.host.finish("Walk 2 m")
    await h.ex.wait_idle()
    assert h.ex.active_run is None


async def test_end_does_not_release_control_an_operator_holds():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control()
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "stopped")
    assert h.host.owner == "operator-dev"
    assert h.host.releases == 0


async def test_stop_while_paused_leaves_the_operators_motion_alone():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control()
    assert h.host.stops == ["operator took control"]
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "stopped")
    assert h.host.stops == ["operator took control"]  # no "Stop mission"


async def test_stop_during_resume_warm_up_cancels_it_and_stops_motion():
    """The resume's stand-up is the mission's motion, not the operator's: the
    operator released, so a Stop then must cut it (unlike a Stop while paused)."""
    h = Harness()
    h.host.blocking.add("a")
    warm_up_open = asyncio.Event()

    async def slow_warm_up():
        h.host.warm_ups += 1
        if h.host.warm_ups == 2:
            await warm_up_open.wait()

    h.host.warm_up = slow_warm_up
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control()
    await h.release()  # resume now blocked in its warm-up
    resume = h.ex._run.resume_task
    await h.ex.stop(RUN)
    assert h.host.stops == ["operator took control", "Stop mission"]
    await settle()
    assert resume.cancelled()
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "stopped")
    assert "resumed" not in h.kinds()
    assert [s[1] for s in h.host.steps] == ["a"]  # never redone


# --- the start's warm-up window ------------------------------------------------
class SlowWarmUp:
    """Holds the first warm-up open until `release()`."""

    def __init__(self, h: "Harness"):
        self.h = h
        self.open = asyncio.Event()
        h.host.warm_up = self

    async def __call__(self):
        self.h.host.warm_ups += 1
        self.h.host.calls.append("warm_up")
        await self.open.wait()

    def release(self):
        self.open.set()


async def _start_in_background(h, run_id=RUN, steps=None):
    task = asyncio.create_task(h.ex.start(run_id, steps or [cmd("a")], None))
    await settle()
    return task


async def test_take_control_during_start_warm_up_refuses_the_start():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    await h.take_control()  # operator-dev now holds control
    slow.release()
    with pytest.raises(MissionRejected) as e:
        await task
    assert e.value.code == "REJECTED_CONTROL_HELD"
    assert h.host.owner == "operator-dev"  # never taken from a person
    assert f"acquire:{OWNER}" not in h.host.calls
    assert h.ex.active_run is None and h.events == [] and h.host.steps == []


async def test_stop_during_start_warm_up_refuses_the_start():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    await h.ex.stop(RUN)
    slow.release()
    with pytest.raises(MissionRejected) as e:
        await task
    assert e.value.code == "REJECTED_STOPPED"
    assert h.host.owner is None and h.ex.active_run is None
    assert h.events == [] and h.host.steps == []


async def test_stop_during_start_warm_up_cuts_the_warm_up():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    await h.ex.stop(RUN)
    assert h.host.stops == ["Stop mission"]
    slow.release()
    with pytest.raises(MissionRejected):
        await task


async def test_stop_for_another_run_during_warm_up_moves_nothing():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    await h.ex.stop("other")
    assert h.host.stops == []
    slow.release()
    await task
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_stop_for_another_run_during_warm_up_is_ignored():
    h = Harness()
    slow = SlowWarmUp(h)
    h.host.blocking.add("a")
    task = await _start_in_background(h)
    await h.ex.stop("other")
    slow.release()
    await task
    assert h.host.owner == OWNER
    h.host.finish("a")
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)


async def test_estop_abort_during_start_warm_up_refuses_the_start():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    h.ex.abort("estop")
    slow.release()
    with pytest.raises(MissionRejected) as e:
        await task
    assert e.value.code == "REJECTED_ESTOP"
    assert h.host.owner is None and h.ex.active_run is None
    assert h.events == [] and h.host.steps == []


async def test_other_abort_during_start_warm_up_is_stopped():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    h.ex.abort("poweredDown")
    slow.release()
    with pytest.raises(MissionRejected) as e:
        await task
    assert e.value.code == "REJECTED_STOPPED"
    assert h.host.owner is None


async def test_second_start_during_warm_up_is_rejected_run_active():
    h = Harness()
    slow = SlowWarmUp(h)
    h.host.blocking.add("a")
    task = await _start_in_background(h)
    with pytest.raises(MissionRejected) as e:
        await h.ex.start("r2", [cmd("x")], None)
    assert e.value.code == "REJECTED_RUN_ACTIVE"
    slow.release()
    await task
    assert h.host.owner == OWNER
    h.host.finish("a")
    await h.ex.wait_idle()
    assert [s[1] for s in h.host.steps] == ["a"]


async def test_reporter_factory_failure_leaves_no_control_held():
    h = Harness()
    real_factory = h.ex._reporter_factory

    def broken(run_id):
        raise RuntimeError("no reporter")

    h.ex._reporter_factory = broken
    with pytest.raises(RuntimeError):
        await h.ex.start(RUN, [cmd("a")], None)
    assert h.host.owner is None and h.ex.active_run is None
    assert h.host.steps == []
    # And the executor is usable again.
    h.ex._reporter_factory = real_factory
    await h.ex.start("r2", [cmd("a")], None)
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)


async def test_failure_after_claiming_control_releases_it():
    h = Harness()

    def factory(run_id):
        r = RunReporter(run_id, h.events.append, lambda *_: None, lambda: "t")

        def broken_emit(*a, **kw):
            raise RuntimeError("emit failed")

        r.emit = broken_emit
        return r

    h.ex._reporter_factory = factory
    with pytest.raises(RuntimeError):
        await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    assert h.host.owner is None and h.host.releases == 1
    assert h.ex.active_run is None and h.host.steps == []


# --- the paused event names the interrupted step -------------------------------
async def test_paused_event_names_the_interrupted_step():
    h = Harness()
    h.host.blocking.add("b")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.take_control()
    paused = [e for e in h.events if e.kind == "paused"][0]
    assert (paused.block_id, paused.message) == ("b", "b")
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


def _run_now(coro):
    """Drive a coroutine that never suspends (FakeHost.stop_motion doesn't) to
    the end, synchronously. Lets a test land a take-over at an exact point."""
    try:
        coro.send(None)
    except StopIteration:
        return
    raise AssertionError("coroutine suspended")


async def test_paused_event_between_steps_names_no_step():
    h = Harness()
    h.host.blocking.add("b")
    fired = False

    def publish(event):
        nonlocal fired
        h.events.append(event)
        # "a" is reported done and the runner has not yet moved to "b": the
        # moment between two steps.
        if not fired and event.kind == "step_done" and event.block_id == "a":
            fired = True
            _run_now(h.ex.pause_for_operator("operator-dev"))

    factory = h.ex._reporter_factory

    def reporter_with_hook(run_id):
        r = factory(run_id)
        r._publish = publish
        return r

    h.ex._reporter_factory = reporter_with_hook
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    assert fired
    paused = [e for e in h.events if e.kind == "paused"][0]
    assert paused.block_id is None and paused.message is None
    assert [s[1] for s in h.host.steps] == ["a"]  # "b" held, not sent
    await h.release()
    h.host.finish("b")
    await h.ex.wait_idle()
    assert [s[1] for s in h.host.steps] == ["a", "b"]  # nothing redone


# --- effects -----------------------------------------------------------------
async def test_speak_without_until_done_runs_in_background_and_failure_alerts():
    h = Harness()
    h.host.blocking.update({"say", "b"})
    speak = cmd("say", "SPEAK", params={"clip_id": "c"}, speech=SpeechSpec(text="hi", untilDone=False))
    await h.ex.start(RUN, [speak, cmd("b")], None)
    await settle()
    # The run moved on while the clip is still playing.
    assert [s[1] for s in h.host.steps] == ["say", "b"]
    h.host.finish("say", "failed")
    await settle()
    alerts = [e for e in h.events if e.kind == "alert"]
    assert len(alerts) == 1 and "say" in alerts[0].message
    h.host.finish("b")
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)


async def test_background_speak_failing_after_run_ended_emits_nothing():
    h = Harness()
    h.host.blocking.add("say")
    speak = cmd("say", "SPEAK", params={"clip_id": "c"}, speech=SpeechSpec(text="hi", untilDone=False))
    await h.ex.start(RUN, [speak, cmd("b")], None)
    await h.ex.wait_idle()
    assert h.ended() == ("completed", None)
    h.host.finish("say", "failed")  # the audio was never cancelled; it fails late
    await settle()
    assert "alert" not in h.kinds()
    assert h.kinds()[-1] == "run_ended"


async def test_speak_with_until_done_blocks_the_run():
    h = Harness()
    h.host.blocking.add("say")
    speak = cmd("say", "SPEAK", params={"clip_id": "c"}, speech=SpeechSpec(text="hi", untilDone=True))
    await h.ex.start(RUN, [speak, cmd("b")], None)
    await settle()
    assert [s[1] for s in h.host.steps] == ["say"]
    h.host.finish("say")
    await h.ex.wait_idle()
    assert [s[1] for s in h.host.steps] == ["say", "b"]


async def test_a_new_run_can_start_after_the_last_ended():
    h = Harness()
    await h.ex.start(RUN, [cmd("a")], None)
    await h.ex.wait_idle()
    await h.ex.start("r2", [cmd("b")], None)
    await h.ex.wait_idle()
    assert [s[2] for s in h.host.steps] == [OWNER, "mission:r2"]


# --- Final review C2 ---------------------------------------------------------
async def test_only_the_operator_who_paused_may_resume():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control("operator-a")

    await h.release("operator-b")
    assert h.ex.active_run.status == "paused" and "resumed" not in h.kinds()
    h.ex.resume_after_release(None)
    await settle()
    assert h.ex.active_run.status == "paused" and "resumed" not in h.kinds()
    assert h.host.warm_ups == 1

    await h.release("operator-a")
    assert h.ex.active_run.status == "running" and "resumed" in h.kinds()
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


# --- Final review M3: the time cap never cuts the operator's motion ----------
async def test_time_cap_passing_while_paused_ends_the_run_without_stopping_motion():
    """The cap is counted in running time, but a pause can land between two
    watchdog ticks with the cap already passed. The next tick then ends the
    run failed/timeLimit, and must not cut motion: the operator who took
    control is driving, and that motion is theirs."""
    h = Harness()
    await h.ex.start(RUN, [wait("w", 1000)], 10.2)
    await settle()
    await h.clock.advance(10)  # tick at t=10: 10 <= 10.2
    await h.clock.advance(0.5)  # t=10.5, between ticks: past the cap
    await h.take_control()
    stops = list(h.host.stops)
    await h.clock.advance(0.5)  # tick at t=11
    await h.ex.wait_idle()
    assert h.ended() == ("failed", "timeLimit")
    assert h.host.stops == stops  # nothing cut on the operator's behalf
    assert "time limit" not in h.host.stops
    assert h.host.owner == "operator-dev"


async def test_time_cap_during_a_resume_warm_up_cuts_the_warm_up():
    """The resume's stand-up is the mission's motion, as for Stop mission."""
    h = Harness()
    gate_open = asyncio.Event()

    async def slow_warm_up():
        h.host.warm_ups += 1
        if h.host.warm_ups == 2:
            await gate_open.wait()

    h.host.warm_up = slow_warm_up
    await h.ex.start(RUN, [wait("w", 1000)], 10.2)
    await settle()
    await h.clock.advance(10.5)
    await h.take_control()
    await h.release()  # resume now blocked in its warm-up, gate still paused
    await h.clock.advance(0.5)
    await h.ex.wait_idle()
    assert h.ended() == ("failed", "timeLimit")
    assert h.host.stops[-1] == "time limit"
    assert "resumed" not in h.kinds()


# --- Low battery ends a run (operator ruling 2026-10-30) ----------------------
# A run whose battery falls below SAFETY_MIN_BATTERY_PCT ends itself
# aborted/lowBattery: running, it lies the robot down (the type's safe-stop
# state, never `passive`) and releases control; paused, the robot is the
# operator's and is not moved.

def battery_harness(pct=15.0):
    h = Harness(min_battery_pct=pct)
    return h


async def test_battery_below_threshold_before_a_step_ends_the_run_and_lies_down():
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=14.0)
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "lowBattery")
    assert [s[1] for s in h.host.steps] == ["a"]  # "b" never sent
    assert h.host.lie_downs == ["low battery"]
    # Lie down first, then hand control back.
    assert h.host.calls.index("lie_down:low battery") < h.host.calls.index("release")
    assert h.host.owner is None


async def test_battery_below_threshold_mid_step_cuts_it_and_lies_down():
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=12.0)
    await h.clock.advance(1.0)  # the battery watch ticks
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == ["low battery"]
    assert [s[1] for s in h.host.steps] == ["a"]
    assert h.host.calls.index("lie_down:low battery") < h.host.calls.index("release")
    assert h.host.owner is None


async def test_battery_below_threshold_during_a_wait_ends_the_run():
    h = battery_harness()
    await h.ex.start(RUN, [wait("w", 60), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=14.9)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.steps == []
    assert h.host.lie_downs == ["low battery"]
    assert h.host.owner is None


async def test_battery_low_while_paused_ends_the_run_without_moving_the_robot():
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.take_control("operator-dev")
    stops = list(h.host.stops)
    h.host.view = view(battery_percent=10.0)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == []  # the robot is the operator's
    assert h.host.stops == stops  # and nothing of theirs is cut
    assert h.host.owner == "operator-dev"


async def test_estop_latched_means_no_lie_down():
    h = battery_harness()
    await h.ex.start(RUN, [wait("w", 60), cmd("b")], None)
    await settle()
    h.host.estop = True
    h.host.view = view(battery_percent=5.0)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == []


async def test_unknown_battery_during_a_run_ends_it_and_lies_down():
    """Review ruling 2026-10-30: a run whose reading goes unknown (threshold
    > 0) cannot be watched any more, so it ends like a low one."""
    h = battery_harness()
    await h.ex.start(RUN, [wait("w", 3), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=None)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "batteryUnknown")
    assert h.host.lie_downs == ["battery unknown"]
    assert h.host.steps == []
    assert h.host.owner is None


async def test_unknown_battery_before_a_step_ends_the_run():
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=None)
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "batteryUnknown")
    assert [s[1] for s in h.host.steps] == ["a"]


async def test_unknown_battery_while_paused_ends_without_moving():
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.take_control("operator-dev")
    h.host.view = view(battery_percent=None)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "batteryUnknown")
    assert h.host.lie_downs == []
    assert h.host.owner == "operator-dev"


async def test_unknown_battery_with_gating_off_never_ends_a_run():
    h = battery_harness(0.0)
    await h.ex.start(RUN, [wait("w", 3), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=None)
    await h.clock.advance(5.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("completed", None)


async def test_lying_down_is_reported_while_the_lie_down_runs():
    h = battery_harness()
    gate = asyncio.Event()
    original = h.host.lie_down

    async def slow_lie_down(reason):
        await original(reason)
        await gate.wait()

    h.host.lie_down = slow_lie_down
    await h.ex.start(RUN, [wait("w", 60)], None)
    await settle()
    assert h.ex.lying_down is False
    h.host.view = view(battery_percent=10.0)
    await h.clock.advance(1.0)
    assert h.ex.lying_down is True
    gate.set()
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ex.lying_down is False
    assert h.ended() == ("aborted", "lowBattery")


async def test_a_zero_threshold_never_ends_a_run_for_battery():
    h = battery_harness(0.0)
    await h.ex.start(RUN, [wait("w", 3), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=1.0)
    await h.clock.advance(5.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("completed", None)
    assert h.host.lie_downs == []


async def test_battery_above_threshold_lets_the_run_complete():
    h = battery_harness()
    await h.ex.start(RUN, [wait("w", 3), cmd("b")], None)
    await settle()
    h.host.view = view(battery_percent=15.0)  # not below
    await h.clock.advance(5.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("completed", None)
    assert h.host.lie_downs == []



# --- A stale picture of the robot, and a fall (2026-11-10 audit) --------------


async def test_start_refuses_a_stale_state_before_it_reads_fault_or_fallen():
    # A frozen snapshot says nothing about FAULT; E-Stop (the bridge's own
    # latch) still comes first.
    h = Harness()
    h.host.view = view(state_age_s=2.0, abstract_state="FAULT", posture="fallen")
    with pytest.raises(MissionRejected) as e:
        await h.ex.start(RUN, [cmd("a")], None)
    assert e.value.code == "REJECTED_ROBOT_STATE_STALE"
    h.host.estop = True
    with pytest.raises(MissionRejected) as e:
        await h.ex.start(RUN, [cmd("a")], None)
    assert e.value.code == "REJECTED_ESTOP"
    assert h.host.warm_ups == 0 and h.host.owner is None and h.events == []


async def test_a_fall_mid_step_cuts_the_motion_and_ends_the_run_fallen():
    # With battery gating off: the fall watch does not depend on it.
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    h.host.view = view(posture="fallen")
    await h.clock.advance(1.0)  # the watch ticks
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "fallen")
    assert h.host.stops == ["fallen"]
    assert h.host.lie_downs == []  # a fallen robot is not laid down
    assert [s[1] for s in h.host.steps] == ["a"]
    assert h.host.calls.index("stop_motion:fallen") < h.host.calls.index("release")
    assert h.host.owner is None


async def test_a_fall_during_a_wait_ends_the_run_fallen():
    h = Harness()
    await h.ex.start(RUN, [wait("w", 60), cmd("b")], None)
    await settle()
    h.host.view = view(posture="fallen")
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "fallen")
    assert h.host.steps == []
    assert h.host.owner is None


async def test_a_fall_while_paused_ends_the_run_without_cutting_the_operators_motion():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.take_control("operator-dev")
    stops = list(h.host.stops)
    h.host.view = view(posture="fallen")
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "fallen")
    assert h.host.stops == stops  # the drive channel's own fall watch stops theirs
    assert h.host.owner == "operator-dev"


async def test_an_unknown_posture_never_ends_a_run():
    # A gRPC-only host reads "unknown" forever and must run missions as before.
    h = Harness()
    h.host.view = view(posture="unknown")
    await h.ex.start(RUN, [wait("w", 3), cmd("b")], None)
    await settle()
    await h.clock.advance(5.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("completed", None)
    assert [s[1] for s in h.host.steps] == ["b"]


async def test_a_fall_watch_never_overrides_an_earlier_end():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.ex.stop(RUN)
    h.host.view = view(posture="fallen")
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "stopped")


async def test_start_accepts_a_state_at_the_stale_limit():
    h = Harness()
    h.host.view = view(state_age_s=1.5)
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    assert h.ex.active_run is not None
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


# --- A robot that stops answering ends a running run (audit follow-up) -------


def test_the_unreachable_limit_is_five_seconds():
    assert UNREACHABLE_AFTER_S == 5.0


def test_the_watch_reuses_the_runners_own_unreachable_reason():
    assert guard_failure(view(sdk_connected=False), True, False) == "unreachable"


async def test_a_robot_unanswered_past_the_limit_mid_step_ends_the_run_unreachable():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    h.host.view = view(state_age_s=UNREACHABLE_AFTER_S + 0.1)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "unreachable")
    assert h.host.stops == ["unreachable"]  # the in-flight step is cut
    assert h.host.lie_downs == []
    assert [s[1] for s in h.host.steps] == ["a"]
    assert h.host.owner is None


async def test_a_robot_unanswered_during_a_wait_ends_the_run_unreachable():
    h = Harness()
    await h.ex.start(RUN, [wait("w", 60), cmd("b")], None)
    await settle()
    h.host.view = view(state_age_s=None)  # never refreshed reads the same
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "unreachable")
    assert h.host.steps == []


@pytest.mark.parametrize("age", [3.0, UNREACHABLE_AFTER_S])
async def test_one_failed_poll_is_not_unreachable(age):
    h = Harness()
    await h.ex.start(RUN, [wait("w", 3), cmd("b")], None)
    await settle()
    h.host.view = view(state_age_s=age)
    await h.clock.advance(1.0)
    h.host.view = view()
    await h.clock.advance(3.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_unreachable_while_paused_ends_the_run_without_cutting_the_operators_motion():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    await h.take_control("operator-dev")
    stops = list(h.host.stops)
    h.host.view = view(state_age_s=9.0)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "unreachable")
    assert h.host.stops == stops
    assert h.host.owner == "operator-dev"


async def test_unreachable_wins_over_a_fall_and_the_battery():
    # A frozen picture: its posture and battery mean nothing, and the battery
    # rule's lie-down would only be sent to a robot that is not answering.
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    h.host.view = view(state_age_s=9.0, posture="fallen", battery_percent=None)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "unreachable")
    assert h.host.lie_downs == []


async def test_unreachable_is_also_checked_before_a_step_is_sent():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()
    h.host.view = view(state_age_s=9.0)
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "unreachable")
    assert [s[1] for s in h.host.steps] == ["a"]


# --- Route legs: walk, retry, pause as blocked, resume (0.0.16) ---------------
from shared.schemas.commands import NavGotoParams  # noqa: E402
from shared.schemas.missions import NavStep  # noqa: E402


def leg(waypoint: str, **kw) -> NavStep:
    return NavStep(
        kind="navigate", blockId=f"wp:{waypoint}:go", label=waypoint, waypointId=waypoint,
        goal=NavGotoParams(x_m=1.0, y_m=2.0, yaw_rad=None, map_id="map-1", floor_id="0"), **kw,
    )


def events(h, *kinds):
    return [(e.kind, e.waypoint_id, e.reason) for e in h.events if not kinds or e.kind in kinds]


async def test_a_leg_runs_under_the_missions_owner_and_reports_its_arrival():
    h = Harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1"), cmd("photo", "SNAPSHOT")], None)
    await settle()
    run = h.ex.active_run
    assert (run.waypoint_id, run.step_kind, run.block_id) == ("wp-1", "navigate", "wp:wp-1:go")
    assert h.host.navigations == [("wp-1", OWNER)]

    from shared.schemas.robot_state import RobotPosition
    here = RobotPosition(x_m=1.0, y_m=2.0, heading_deg=0.0, provider="slam", quality="localized",
                         freshness="live", updated_at="2026-11-11T00:00:00+00:00")
    h.host.finish("leg:wp-1", ("arrived", None, here))
    await settle()
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    arrived = [e for e in h.events if e.kind == "arrived"]
    assert len(arrived) == 1 and arrived[0].waypoint_id == "wp-1" and arrived[0].position == here
    assert events(h, "step_started", "step_done", "arrived")[:3] == [
        ("step_started", "wp-1", None), ("step_done", "wp-1", None), ("arrived", "wp-1", None)]
    # The waypoint's actions report it too.
    assert ("step_done", "wp-1", None) in events(h, "step_done")[1:]


async def test_a_retry_is_an_alert_naming_the_leg_and_its_reason():
    h = Harness()
    h.host.legs = [("failed", "scan_stale: lidar", None)]
    await h.ex.start(RUN, [leg("wp-1", retryWaitS=1.0)], None)
    await settle()
    await h.clock.advance(2.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert ("alert", "wp-1", "scan_stale: lidar") in events(h, "alert")


async def _blocked(h, reason="nav2_aborted", retries=0):
    h.host.legs = [("failed", reason, None)] * (retries + 1)
    await h.ex.start(RUN, [leg("wp-1", retries=retries), cmd("photo", "SNAPSHOT")], None)
    await settle()
    await h.clock.advance(1.0)


async def test_a_blocked_leg_pauses_the_run_and_hands_control_back():
    h = Harness()
    await _blocked(h, "localization_lost")

    run = h.ex.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("paused", "blocked", "localization_lost")
    assert (run.waypoint_id, run.redo_step_label) == ("wp-1", "wp-1")
    assert h.host.hand_backs == ["blocked"] and h.host.owner is None
    paused = [e for e in h.events if e.kind == "paused"]
    assert [(e.waypoint_id, e.reason, e.block_id) for e in paused] == [
        ("wp-1", "localization_lost", "wp:wp-1:go")]
    assert h.ex.executing is False  # idle may now count


async def test_retry_resumes_a_blocked_run_and_redoes_the_leg():
    h = Harness()
    await _blocked(h)
    await h.ex.resume_blocked(RUN, "operator-9")
    await settle()
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("completed", None)
    assert [w for w, _ in h.host.navigations] == ["wp-1", "wp-1"]
    resumed = [e for e in h.events if e.kind == "resumed"]
    assert [e.actor for e in resumed] == ["operator-9"]
    assert h.host.calls.index("warm_up", 1) < h.host.calls.index(f"acquire:{OWNER}", 2)


async def test_retry_clears_the_blocked_fields():
    h = Harness()
    await _blocked(h)
    h.host.blocking.add("wp-1")  # the redo walks until the test stops it
    await h.ex.resume_blocked(RUN, "operator-9")
    await settle()
    run = h.ex.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("running", None, None)
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


@pytest.mark.parametrize("setup, run_id, code", [
    (lambda h: None, "other-run", "REJECTED_NOT_BLOCKED"),
    (lambda h: setattr(h.host, "owner", "operator-1"), RUN, "REJECTED_CONTROL_HELD"),
    (lambda h: setattr(h.host, "estop", True), RUN, "REJECTED_ESTOP"),
])
async def test_retry_is_refused_unless_the_run_is_blocked_and_nobody_holds_the_robot(setup, run_id, code):
    h = Harness()
    await _blocked(h)
    setup(h)
    with pytest.raises(MissionRejected) as e:
        await h.ex.resume_blocked(run_id, "operator-9")
    assert e.value.code == code
    assert h.ex.active_run.paused_for == "blocked"
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_retry_is_refused_for_an_operator_pause_and_a_running_run():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    with pytest.raises(MissionRejected) as e:
        await h.ex.resume_blocked(RUN, "operator-9")
    assert e.value.code == "REJECTED_NOT_BLOCKED"
    await h.take_control("operator-1")
    assert h.ex.active_run.paused_for == "operator"
    h.host.owner = None  # even with the robot let go: only Release & resume resumes it
    with pytest.raises(MissionRejected) as e:
        await h.ex.resume_blocked(RUN, "operator-9")
    assert e.value.code == "REJECTED_NOT_BLOCKED"
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_take_control_turns_a_blocked_pause_into_an_operator_pause():
    h = Harness()
    await _blocked(h)
    stops = list(h.host.stops)
    await h.take_control("operator-2")

    run = h.ex.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("paused", "operator", None)
    assert h.host.stops == stops  # nothing is cut twice
    await h.release("operator-2")
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert [w for w, _ in h.host.navigations] == ["wp-1", "wp-1"]


async def test_take_control_waits_for_the_hand_back_to_finish():
    h = Harness()
    gate = asyncio.Event()
    real = h.host.hand_back

    async def slow_hand_back(reason, owner):
        await gate.wait()
        await real(reason, owner)

    h.host.hand_back = slow_hand_back
    await _blocked(h)
    taking = asyncio.ensure_future(h.ex.pause_for_operator("operator-2"))
    await settle()
    assert not taking.done()
    gate.set()
    await asyncio.wait_for(taking, 1.0)
    assert h.ex.active_run.paused_for == "operator"
    assert h.host.owner is None  # the mission's hold was handed back first
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_low_battery_lies_a_blocked_robot_down_when_nobody_holds_it():
    h = battery_harness()
    await _blocked(h)
    h.host.view = view(battery_percent=10.0)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == ["low battery"]


async def test_low_battery_never_moves_a_blocked_robot_an_operator_holds():
    h = battery_harness()
    await _blocked(h)
    h.host.owner = "operator-1"
    h.host.view = view(battery_percent=10.0)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == []


@pytest.mark.parametrize("change, reason", [
    (dict(state_age_s=9.0), "unreachable"),
    (dict(posture="fallen"), "fallen"),
])
async def test_the_watch_cuts_a_leg_in_progress_when_it_ends_the_run(change, reason):
    h = Harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1")], None)
    await settle()
    h.host.view = view(**change)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", reason)
    assert h.host.stops == [reason]  # stop_motion: the nav goal is halted too
    assert len(h.host.navigations) == 1  # never retried


async def test_an_estop_during_a_leg_ends_the_run_and_nothing_retries():
    h = Harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", retries=5)], None)
    await settle()
    h.host.estop = True
    h.ex.abort("estop")
    h.host.finish("leg:wp-1", ("failed", "estop", None))
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "estop")
    assert len(h.host.navigations) == 1 and h.host.hand_backs == []


# --- E-Stop pauses the run (2026-11-26) ----------------------------------------
# docs/superpowers/specs/2026-11-26-resume-after-estop-and-return-home-design.md
# Part 1. command_sender calls pause_for_estop() where it used to call
# abort("estop"): synchronously, after the latch and before any motion is cut.
from shared.schemas.missions import StairsStep  # noqa: E402


def _paused_events(h):
    return [e for e in h.events if e.kind == "paused"]


async def test_estop_pauses_running_route_run():
    h = Harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1"), cmd("photo", "SNAPSHOT")], None)
    await settle()
    assert h.host.owner == OWNER

    await h.estop()

    run = h.ex.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("paused", "estop", None)
    assert h.ex.executing is False
    # The mission's own hold is let go, so a Resume's "nobody holds the
    # robot" rule can be met once the E-Stop is released.
    assert h.host.owner is None
    assert [(e.block_id, e.message, e.waypoint_id) for e in _paused_events(h)] == [
        ("wp:wp-1:go", "wp-1", "wp-1")]
    # The cut leg is a step to redo, not a failure, and the run goes on.
    assert "step_failed" not in h.kinds() and "run_ended" not in h.kinds()
    assert [(e.kind, e.block_id) for e in h.events if e.kind == "step_skipped"] == [
        ("step_skipped", "wp:wp-1:go")]
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "stopped")


async def test_estop_does_not_release_someone_elses_control():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control("operator-1")
    releases = h.host.releases

    await h.estop()

    assert h.host.owner == "operator-1" and h.host.releases == releases
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    assert h.host.owner == "operator-1"


async def test_resume_after_release_redoes_leg_and_completes():
    h = Harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1")], None)
    await settle()
    await h.estop()
    h.release_estop()
    warm_ups = h.host.warm_ups

    await h.ex.resume_paused(RUN, "operator-9")
    await settle()

    assert h.host.warm_ups == warm_ups + 1
    # Warm up, reclaim, then the runner wakes: nothing walks before the hold.
    i_warm = len(h.host.calls) - 1 - h.host.calls[::-1].index("warm_up")
    assert h.host.calls[i_warm + 1] == f"acquire:{OWNER}"
    run = h.ex.active_run
    assert (run.status, run.paused_for) == ("running", None)
    assert [w for w, _ in h.host.navigations] == ["wp-1", "wp-1"]  # redone from where it stands
    assert [e.actor for e in h.events if e.kind == "resumed"] == ["operator-9"]
    h.host.finish("leg:wp-1", ("arrived", None, None))
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert h.host.owner is None


async def test_resume_blocked_is_kept_as_an_alias():
    assert MissionExecutor.resume_blocked is MissionExecutor.resume_paused


async def test_estop_during_command_step_pauses_and_redoes_step():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], None)
    await settle()

    await h.estop()

    run = h.ex.active_run
    assert (run.status, run.paused_for) == ("paused", "estop")
    assert [(e.block_id, e.message) for e in _paused_events(h)] == [("a", "a")]
    assert [s[1] for s in h.host.steps] == ["a"]  # nothing resent while paused
    h.release_estop()
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    assert [s[1] for s in h.host.steps] == ["a", "a"]
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert [s[1] for s in h.host.steps] == ["a", "a", "b"]


async def test_estop_during_wait_pauses():
    h = Harness()
    await h.ex.start(RUN, [wait("w", 10.0), cmd("b")], None)
    await settle()
    await h.clock.advance(4.0)

    await h.estop()

    assert (h.ex.active_run.status, h.ex.active_run.paused_for) == ("paused", "estop")
    await h.clock.advance(30.0)  # paused: the wait does not run out
    assert h.host.steps == [] and "run_ended" not in h.kinds()
    h.release_estop()
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    await h.clock.advance(9.0)
    assert h.host.steps == []  # the wait restarts with its full 10 s
    await h.clock.advance(1.5)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert [s[1] for s in h.host.steps] == ["b"]


async def test_estop_during_stairs_ends_run_estop():
    """Designer's call: an E-Stop during a Stairs step ends the run, as before
    -- Resume would stand a dropped robot up mid-staircase."""
    h = Harness()
    step = StairsStep(kind="stairs", blockId="st", label="Stairs", zoneId="s1", direction="up")
    await h.ex.start(RUN, [step, cmd("never")], None)
    await settle()
    assert h.ex.active_run.step_kind == "stairs"

    await h.estop()
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)

    assert h.ended() == ("aborted", "estop")
    assert _paused_events(h) == [] and "resumed" not in h.kinds()
    assert h.host.steps == [] and h.host.owner is None


async def test_estop_turns_operator_pause_into_estop_pause():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.take_control("operator-1")
    assert h.ex.active_run.paused_for == "operator"
    stops = list(h.host.stops)

    await h.estop()

    run = h.ex.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("paused", "estop", None)
    assert len(_paused_events(h)) == 1  # the same pause; no second event
    assert h.host.stops == stops + ["E-Stop"]
    # Whoever paused it no longer decides alone: their Release & resume does
    # not resume it any more.
    h.release_estop()
    await h.release("operator-1")
    assert h.ex.active_run.status == "paused" and "resumed" not in h.kinds()
    await h.ex.resume_paused(RUN, "operator-2")
    await settle()
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_estop_turns_blocked_pause_into_estop_pause():
    h = Harness()
    await _blocked(h, "localization_lost")
    assert h.ex.active_run.paused_for == "blocked"

    await h.estop()

    run = h.ex.active_run
    assert (run.status, run.paused_for, run.pause_reason) == ("paused", "estop", None)
    assert len(_paused_events(h)) == 1
    h.release_estop()
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert [w for w, _ in h.host.navigations] == ["wp-1", "wp-1"]


async def test_take_control_on_estop_pause_then_release_and_resume_resumes():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    h.release_estop()
    stops = list(h.host.stops)

    await h.take_control("operator-2")

    run = h.ex.active_run
    assert (run.status, run.paused_for) == ("paused", "operator")
    assert h.host.stops == stops  # nothing is cut twice
    await h.release("operator-2")
    assert h.ex.active_run.status == "running"
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)
    assert [s[1] for s in h.host.steps] == ["a", "a"]


async def test_estop_during_resume_warmup_stays_paused_and_resumable():
    """Review Focus 1: the robot is standing up after Resume when E-Stop is
    pressed again. The stand-up is cut (the resume never reclaims control nor
    reopens the gate), the run is paused as estop, and a second Resume works."""
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    h.release_estop()
    slow = SlowWarmUp(h)
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    assert h.host.calls[-1] == "warm_up"  # mid-warm-up

    await h.estop()
    slow.release()
    await settle()

    run = h.ex.active_run
    assert (run.status, run.paused_for) == ("paused", "estop")
    assert h.host.owner is None and "resumed" not in h.kinds()
    assert len(_paused_events(h)) == 1
    assert [s[1] for s in h.host.steps] == ["a"]

    h.release_estop()
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    assert h.ex.active_run.status == "running"
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_second_estop_is_noop():
    """Review Focus 2."""
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    changes = h.changes
    events = len(h.events)

    await h.estop()
    h.ex.pause_for_estop()

    assert h.changes == changes and len(h.events) == events
    assert (h.ex.active_run.status, h.ex.active_run.paused_for) == ("paused", "estop")
    h.release_estop()
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_concurrent_resume_is_noop():
    """Review Focus 3: Resume from two console tabs at once. The second one
    finds the first still warming up and does nothing."""
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    h.release_estop()
    slow = SlowWarmUp(h)
    warm_ups = h.host.warm_ups

    await h.ex.resume_paused(RUN, "operator-1")
    await settle()
    await h.ex.resume_paused(RUN, "operator-2")
    await settle()
    assert h.host.warm_ups == warm_ups + 1

    slow.release()
    await settle()
    assert [e.actor for e in h.events if e.kind == "resumed"] == ["operator-1"]
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_plain_release_does_not_resume_estop_pause():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    h.release_estop()

    for who in ("operator-dev", None):
        h.ex.resume_after_release(who)
        await settle()

    assert h.ex.active_run.status == "paused" and "resumed" not in h.kinds()
    assert h.host.warm_ups == 1
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


def _held_by_someone(h):
    h.release_estop()
    h.host.owner = "operator-1"


def _not_caught_up(h):
    # The latch is clear but the robot's state has not caught up yet.
    h.release_estop()
    h.host.view = view(abstract_state="E_STOP")


@pytest.mark.parametrize("setup, code", [
    (lambda h: None, "REJECTED_ESTOP"),  # still latched
    (_held_by_someone, "REJECTED_CONTROL_HELD"),
    (lambda h: h.release_estop(sdk_state="passive"), "REJECTED_ROBOT_IN_PASSIVE"),
    (_not_caught_up, "REJECTED_ESTOP"),
])
async def test_a_refused_resume_never_ends_an_estop_pause(setup, code):
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    setup(h)

    with pytest.raises(MissionRejected) as e:
        await h.ex.resume_paused(RUN, "operator-9")

    assert e.value.code == code
    await settle()
    assert (h.ex.active_run.status, h.ex.active_run.paused_for) == ("paused", "estop")
    assert "run_ended" not in h.kinds() and h.host.warm_ups == 1
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_estop_on_a_start_still_warming_up_refuses_it():
    h = Harness()
    slow = SlowWarmUp(h)
    task = await _start_in_background(h)
    h.host.estop = True
    h.ex.pause_for_estop()
    slow.release()
    with pytest.raises(MissionRejected) as e:
        await task
    assert e.value.code == "REJECTED_ESTOP"
    assert h.ex.active_run is None and h.events == []


async def test_has_run_counts_a_paused_run_and_a_start_warming_up():
    h = Harness()
    assert h.ex.has_run is False
    slow = SlowWarmUp(h)
    h.host.blocking.add("a")
    task = await _start_in_background(h)
    assert h.ex.has_run is True
    slow.release()
    await task
    await settle()
    await h.estop()
    assert h.ex.active_run.status == "paused" and h.ex.has_run is True
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    assert h.ex.has_run is False


async def test_low_battery_ends_an_estop_pause_and_lies_down_only_once_released():
    """As for a blocked pause nobody holds: under the latch nothing is laid
    down (E-Stop wins); once released the robot is lowered to `ready`."""
    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    h.host.view = view(battery_percent=10.0)
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == []

    h = battery_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a")], None)
    await settle()
    await h.estop()
    h.release_estop()
    h.host.view = view(battery_percent=10.0, sdk_state="ready")
    await h.clock.advance(1.0)
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("aborted", "lowBattery")
    assert h.host.lie_downs == ["low battery"]


# --- An unattended run after an E-Stop (2026-12-10) ---------------------------
# A scheduled run has nobody watching. After an E-Stop it must stay paused:
# never stand the robot up, never resume, never claim control -- not when the
# running-time cap would have passed, not after an hour. What ends it is idle
# power-down (abort("estop"), IdleMonitor under the latch since 2026-12-10),
# low battery, the cloud-loss policy or a person; never by moving the robot.

async def test_an_estopped_unattended_run_stays_paused_past_its_cap_and_never_moves():
    h = Harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), cmd("b")], 10)
    await settle()
    assert h.host.warm_ups == 1
    await h.clock.advance(3)

    await h.estop()
    calls = list(h.host.calls)
    await h.clock.advance(3600)  # an hour, far past the 10 s cap: paused time

    active = h.ex.active_run
    assert (active.status, active.paused_for) == ("paused", "estop")
    assert "run_ended" not in h.kinds() and "resumed" not in h.kinds()
    assert h.host.warm_ups == 1           # never stood up again
    assert h.host.owner is None           # the mission's hold let go, never retaken
    assert h.host.calls == calls          # not one call on the robot's behalf
    assert [s[1] for s in h.host.steps] == ["a"]

    # Idle power-down under the latch (IdleMonitor -> make_idle_while_down).
    h.ex.abort("estop")
    await h.ex.wait_idle()
    assert h.ended() == ("aborted", "estop")
    assert h.host.calls == calls and h.host.lie_downs == []
