"""program_runner: the edge port of the browser's run.ts.

Every case here has a counterpart in roverhub-frontend/src/missions/program/
run.test.ts; the docstring of each names it. Time is driven by a fake clock, so
nothing here really waits.
"""
import asyncio
import dataclasses

import pytest

from program_runner import (
    LIMITS,
    RobotView,
    RunGate,
    RunOutcome,
    SendResult,
    evaluate,
    guard_failure,
    run_program,
)
from shared.schemas.missions import (
    CommandStep,
    Condition,
    IfStep,
    RepeatStep,
    RepeatUntilStep,
    WaitStep,
    WaitUntilStep,
)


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


def cmd(block_id: str, type_: str = "SET_STATE", **kw) -> CommandStep:
    return CommandStep(kind="command", blockId=block_id, label=block_id, type=type_, **kw)


def wait(block_id: str = "w", seconds: float = 0) -> WaitStep:
    return WaitStep(kind="wait", blockId=block_id, label=block_id, seconds=seconds)


def cond(kind: str, **kw) -> Condition:
    return Condition(kind=kind, **kw)


def repeat(block_id: str, times: int, body) -> RepeatStep:
    return RepeatStep(kind="repeat", blockId=block_id, label=block_id, times=times, body=body)


class FakeClock:
    """Time that only moves when something sleeps."""

    def __init__(self):
        self.t = 0.0

    def __call__(self) -> float:
        return self.t

    async def sleep(self, seconds: float) -> None:
        self.t += seconds
        await asyncio.sleep(0)  # a real suspension point, like a real sleep


class FakeEffects:
    def __init__(self, results=None, robot=None, owns=None, estop=None, on_send=None):
        self.sent = []
        self.log_entries = []
        self.highlights = []
        self.redos = []
        self._results = list(results or [])
        self._robot = robot or (lambda: view())
        self._owns = owns or (lambda: True)
        self._estop = estop or (lambda: False)
        self._on_send = on_send

    async def send(self, step):
        self.sent.append(step.blockId)
        if self._on_send:
            r = self._on_send(step, len(self.sent))
            if asyncio.iscoroutine(r):
                await r
        return SendResult(self._results.pop(0) if self._results else "completed")

    def robot(self):
        return self._robot()

    def owns_control(self):
        return self._owns()

    def estop_active(self):
        return self._estop()

    def log(self, entry):
        self.log_entries.append(entry)

    def highlight(self, block_id):
        self.highlights.append(block_id)

    def on_redo(self, step):
        self.redos.append(step.blockId)


def make_gate():
    clock = FakeClock()
    return RunGate(clock, sleep=clock.sleep), clock


# --- run.test.ts 'runs commands in order, one at a time...' -----------------
async def test_runs_commands_in_order_one_at_a_time_and_clears_highlight():
    in_flight = 0
    overlap = False

    async def on_send(step, n):
        nonlocal in_flight, overlap
        in_flight += 1
        if in_flight > 1:
            overlap = True
        await asyncio.sleep(0)
        in_flight -= 1

    fx = FakeEffects(on_send=on_send)
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b"), cmd("c")], fx, gate)
    assert out == RunOutcome("completed", None, 3)
    assert fx.sent == ["a", "b", "c"]
    assert overlap is False
    assert [e.label for e in fx.log_entries if e.result == "done"] == ["a", "b", "c"]
    assert fx.highlights[-1] is None


# --- run.test.ts '%s stops the run and sends nothing more' ------------------
@pytest.mark.parametrize(
    "r,result,reason",
    [
        ("failed", "failed", "commandFailed"),
        ("cancelled", "aborted", "commandCancelled"),
        ("unknown", "failed", "noAnswer"),
    ],
)
async def test_bad_outcome_stops_the_run_and_sends_nothing_more(r, result, reason):
    fx = FakeEffects(results=["completed", r])
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b"), cmd("c")], fx, gate)
    assert out == RunOutcome(result, reason, 2)
    assert fx.sent == ["a", "b"]


# --- 'lets a slow send finish on Stop, then stops' --------------------------
async def test_slow_send_finishes_on_stop_then_stops():
    gate, _ = make_gate()

    async def on_send(step, n):
        if n == 1:
            gate.stop("stopped")
            await asyncio.sleep(0)

    fx = FakeEffects(on_send=on_send)
    out = await run_program([cmd("a"), cmd("b")], fx, gate)
    assert fx.sent == ["a"]
    assert out == RunOutcome("aborted", "stopped", 1)


# --- 'ends a wait promptly on Stop' -----------------------------------------
async def test_stop_ends_a_wait_promptly():
    # Real sleep primitive, a 60 s wait: only the stop can end it in time.
    gate = RunGate()
    fx = FakeEffects()
    task = asyncio.ensure_future(run_program([wait(seconds=60), cmd("a")], fx, gate))
    await asyncio.sleep(0)
    gate.stop("stopped")
    out = await asyncio.wait_for(task, timeout=1)
    assert out == RunOutcome("aborted", "stopped", 0)
    assert fx.sent == []


async def test_stop_with_failed_result_ends_the_run_failed():
    gate, _ = make_gate()
    gate.stop("timeLimit", "failed")
    assert gate.stopped == ("timeLimit", "failed")
    out = await run_program([cmd("a")], FakeEffects(), gate)
    assert out == RunOutcome("failed", "timeLimit", 0)


async def test_first_stop_wins():
    gate, _ = make_gate()
    gate.stop("stopped")
    gate.stop("timeLimit", "failed")
    assert gate.stopped == ("stopped", "aborted")


async def test_gate_sleep_returns_done_and_advances_the_fake_clock():
    gate, clock = make_gate()
    assert await gate.sleep(2.5) == "done"
    assert clock.t == 2.5


# --- 'guards: fallen, E_STOP, FAULT, unreachable, control lost' -------------
@pytest.mark.parametrize(
    "robot,owns,estop,reason",
    [
        (view(posture="fallen"), True, False, "fallen"),
        (view(abstract_state="E_STOP"), True, False, "estop"),
        (view(abstract_state="FAULT"), True, False, "fault"),
        (view(sdk_connected=False), True, False, "unreachable"),
        (view(), False, False, "controlLost"),
        # The bridge's latch is set before the state poll notices.
        (view(), True, True, "estop"),
    ],
)
async def test_guards_send_nothing(robot, owns, estop, reason):
    fx = FakeEffects(robot=lambda: robot, owns=lambda: owns, estop=lambda: estop)
    gate, _ = make_gate()
    out = await run_program([cmd("a")], fx, gate)
    assert out == RunOutcome("aborted", reason, 0)
    assert fx.sent == []


# --- 'treats unknown posture as neither fallen nor standing-blocking' -------
def test_unknown_posture_is_not_fallen():
    assert guard_failure(view(posture="unknown"), True, False) is None


# --- 'aborts mid-run when control is lost after the first command' ----------
async def test_aborts_mid_run_when_control_is_lost():
    owns = True

    def on_send(step, n):
        nonlocal owns
        owns = False

    fx = FakeEffects(owns=lambda: owns, on_send=on_send)
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b")], fx, gate)
    assert fx.sent == ["a"]
    assert out.reason == "controlLost"


# --- 'a rejected send halts as no answer...' --------------------------------
async def test_a_raising_send_halts_as_no_answer():
    fx = FakeEffects()

    async def boom(step):
        fx.sent.append(step.blockId)
        raise RuntimeError("publish failed")

    fx.send = boom
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b")], fx, gate)
    assert out == RunOutcome("failed", "noAnswer", 1)
    assert fx.sent == ["a"]
    assert fx.log_entries[-1].result == "unknown"
    assert fx.highlights[-1] is None


# --- 'a failure inside a nested body stops later sends' ---------------------
async def test_failure_in_nested_body_stops_later_sends():
    fx = FakeEffects(results=["completed", "failed"])
    steps = [
        repeat(
            "r", 3,
            [IfStep(kind="if", blockId="i", label="i", condition=cond("standing"),
                    then=[cmd("a"), cmd("b")], **{"else": []})],
        ),
        cmd("c"),
    ]
    gate, _ = make_gate()
    out = await run_program(steps, fx, gate)
    assert out.result == "failed"
    assert fx.sent == ["a", "b"]


# --- 'clamps repeat times and still yields so Stop works in long loops' -----
async def test_repeat_is_clamped_and_stop_works_in_long_loops():
    gate, _ = make_gate()

    def on_send(step, n):
        if n == 50:
            gate.stop("stopped")

    fx = FakeEffects(on_send=on_send)
    out = await run_program([repeat("r", 10**9, [cmd("x")])], fx, gate)
    assert out.result == "aborted"
    assert len(fx.sent) == 50


# --- 'repeat and if' --------------------------------------------------------
async def test_repeat_and_if():
    fx = FakeEffects()
    steps = [
        repeat("r", 3, [cmd("x")]),
        IfStep(kind="if", blockId="i", label="i", condition=cond("fallen"),
               then=[cmd("t")], **{"else": [cmd("e")]}),
    ]
    gate, _ = make_gate()
    await run_program(steps, fx, gate)
    assert fx.sent == ["x", "x", "x", "e"]


# --- 'repeatUntil stops when the condition turns true' ----------------------
async def test_repeat_until_stops_when_condition_turns_true():
    n = 0

    def on_send(step, count):
        nonlocal n
        n += 1

    fx = FakeEffects(on_send=on_send, robot=lambda: view(battery_percent=10.0 if n >= 2 else 80.0))
    step = RepeatUntilStep(kind="repeatUntil", blockId="u", label="u",
                           condition=cond("batteryBelow", pct=20), body=[cmd("x")])
    gate, _ = make_gate()
    out = await run_program([step], fx, gate)
    assert out.result == "completed"
    assert fx.sent == ["x", "x"]


# --- 'repeatUntil fails after 100 iterations' -------------------------------
async def test_repeatuntil_fails_after_100_iterations():
    step = RepeatUntilStep(kind="repeatUntil", blockId="u", label="u",
                           condition=cond("fallen"), body=[cmd("x")])
    gate, _ = make_gate()
    out = await run_program([step], FakeEffects(), gate)
    assert out == RunOutcome("failed", "repeatUntilLimit", 100)


# --- 'waitUntil passes when true, and times out at 120 s' -------------------
async def test_waituntil_passes_when_true():
    step = WaitUntilStep(kind="waitUntil", blockId="w", label="w", condition=cond("standing"))
    gate, _ = make_gate()
    out = await run_program([step], FakeEffects(), gate)
    assert out.result == "completed"


async def test_waituntil_times_out_at_120_s_on_the_fake_clock():
    step = WaitUntilStep(kind="waitUntil", blockId="w", label="w", condition=cond("fallen"))
    fx = FakeEffects()
    gate, clock = make_gate()
    out = await run_program([step, cmd("a")], fx, gate)
    assert out == RunOutcome("failed", "waitUntilTimeout", 0)
    assert clock.t == 120.0


async def test_waituntil_stops_promptly():
    step = WaitUntilStep(kind="waitUntil", blockId="w", label="w", condition=cond("fallen"))
    gate = RunGate()
    task = asyncio.ensure_future(run_program([step], FakeEffects(), gate))
    await asyncio.sleep(0)
    gate.stop("stopped")
    out = await asyncio.wait_for(task, timeout=1)
    assert out == RunOutcome("aborted", "stopped", 0)


# --- 'stops after 500 commands' ---------------------------------------------
async def test_stops_after_500_commands():
    steps = [repeat("o", 100, [repeat("r", 100, [cmd("x")])])]
    gate, _ = make_gate()
    out = await run_program(steps, FakeEffects(), gate)
    assert out == RunOutcome("failed", "commandLimit", 500)


# --- 'stops after 5 000 steps, waits and loop iterations included' ----------
async def test_stops_after_5000_steps():
    steps = [repeat("o", 100, [repeat("r", 100, [wait()])])]
    gate, _ = make_gate()
    out = await run_program(steps, FakeEffects(), gate)
    assert out == RunOutcome("failed", "stepLimit", 0)


# --- 'a failure while the robot is in E_STOP ends the run as an E-Stop abort'
async def test_failure_with_estop_latched_is_an_estop_abort():
    latched = False

    def on_send(step, n):
        nonlocal latched
        latched = True

    fx = FakeEffects(results=["failed"], estop=lambda: latched, on_send=on_send)
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b")], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)
    last = fx.log_entries[-1]
    assert (last.result, last.reason) == ("failed", "estop")


async def test_failure_with_robot_state_e_stop_is_also_an_estop_abort():
    state = "STAND"

    def on_send(step, n):
        nonlocal state
        state = "E_STOP"

    fx = FakeEffects(results=["failed"], robot=lambda: view(abstract_state=state), on_send=on_send)
    gate, _ = make_gate()
    out = await run_program([cmd("a")], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)


# --- 'a missing condition is a failure' -------------------------------------
async def test_a_missing_condition_is_a_failure():
    step = IfStep(kind="if", blockId="i", label="i", condition=cond("missing"),
                  then=[cmd("t")], **{"else": []})
    gate, _ = make_gate()
    out = await run_program([step], FakeEffects(), gate)
    assert out == RunOutcome("failed", "conditionMissing", 0)


# --- deviation: a SPEAK step arrives with its clip resolved -----------------
async def test_speak_without_clip_fails_without_sending():
    from shared.schemas.missions import SpeechSpec

    step = cmd("s", "SPEAK", speech=SpeechSpec(text="hello", untilDone=True))
    fx = FakeEffects()
    gate, _ = make_gate()
    out = await run_program([step], fx, gate)
    assert out == RunOutcome("failed", "commandFailed", 0)
    assert fx.sent == []


async def test_speak_with_clip_is_sent():
    from shared.schemas.missions import SpeechSpec

    step = cmd("s", "SPEAK", params={"clip_id": "c1"}, speech=SpeechSpec(text="hello", untilDone=True))
    fx = FakeEffects()
    gate, _ = make_gate()
    out = await run_program([step], fx, gate)
    assert out == RunOutcome("completed", None, 1)


# --- log shape: started on entry, then done or the halt's logAs -------------
async def test_log_entries_started_then_done_and_reason_on_halt():
    fx = FakeEffects(results=["failed"])
    gate, _ = make_gate()
    await run_program([cmd("a")], fx, gate)
    assert [(e.block_id, e.result, e.reason) for e in fx.log_entries] == [
        ("a", "started", None),
        ("a", "failed", "commandFailed"),
    ]


def test_limits_are_the_contract_values_and_frozen():
    assert (LIMITS.max_repeat, LIMITS.max_repeat_until, LIMITS.wait_until_seconds,
            LIMITS.max_commands_per_run, LIMITS.max_steps_per_run) == (100, 100, 120, 500, 5000)
    with pytest.raises(dataclasses.FrozenInstanceError):
        LIMITS.max_repeat = 1  # type: ignore[misc]


# --- evaluate ---------------------------------------------------------------
def test_unknown_battery_is_false_never_compared():
    assert evaluate(cond("batteryBelow", pct=30), view(battery_percent=None)) is False
    assert evaluate(cond("batteryBelow", pct=50), view(battery_percent=20.0)) is True


def test_batterybelow_without_pct_is_false():
    assert evaluate(cond("batteryBelow"), view()) is False


@pytest.mark.parametrize("state", ["STAND", "MANUAL", "ASSISTED", "AUTO_MISSION", "RETURNING"])
def test_standing_in_a_standing_state(state):
    assert evaluate(cond("standing"), view(abstract_state=state)) is True


def test_standing_is_not_fallen_and_in_a_standing_state():
    assert evaluate(cond("standing"), view(abstract_state="PASSIVE")) is False
    assert evaluate(cond("standing"), view(posture="fallen")) is False
    assert evaluate(cond("standing"), view(abstract_state=None)) is False


def test_fallen_is_true_only_for_posture_fallen():
    assert evaluate(cond("fallen"), view(posture="unknown")) is False
    assert evaluate(cond("fallen"), view(posture="fallen")) is True


def test_avoidance_on_and_no_robot():
    assert evaluate(cond("avoidanceOn"), view(obstacle_avoidance=True)) is True
    assert evaluate(cond("avoidanceOn"), view(obstacle_avoidance=None)) is False
    assert evaluate(cond("avoidanceOn"), None) is False
    assert evaluate(cond("missing"), view()) is False


# --- Task 5: pause and redo-on-resume (spec §6.3-6.4) ------------------------
class ManualClock:
    """Time that only moves when the test moves it; sleeps wake at their deadline."""

    def __init__(self):
        self.t = 0.0
        self._sleepers = []

    def __call__(self) -> float:
        return self.t

    async def sleep(self, seconds: float) -> None:
        fut = asyncio.get_running_loop().create_future()
        self._sleepers.append((self.t + seconds, fut))
        await fut

    async def advance_to(self, t: float) -> None:
        self.t = t
        for deadline, fut in list(self._sleepers):
            if deadline <= t and not fut.done():
                fut.set_result(None)
        self._sleepers = [(d, f) for d, f in self._sleepers if not f.done()]
        await settle()


async def settle():
    for _ in range(10):
        await asyncio.sleep(0)


async def test_pause_mid_command_redoes_it_after_resume():
    gate, _ = make_gate()
    release = asyncio.Event()

    async def on_send(step, n):
        if n == 2:
            await release.wait()

    fx = FakeEffects(results=["completed", "cancelled"], on_send=on_send)
    task = asyncio.ensure_future(run_program([cmd("b1"), cmd("b2"), cmd("b3")], fx, gate))
    await settle()
    assert fx.sent == ["b1", "b2"]
    gate.pause()
    release.set()  # the take-over cancelled the motion
    await settle()
    assert not task.done()
    assert fx.redos == ["b2"]
    assert fx.sent == ["b1", "b2"]  # nothing is resent while paused
    gate.resume()
    out = await asyncio.wait_for(task, timeout=1)
    assert fx.sent == ["b1", "b2", "b2", "b3"]
    assert out == RunOutcome("completed", None, 3)
    b2 = [e.result for e in fx.log_entries if e.block_id == "b2"]
    assert b2 == ["started", "cancelled", "started", "done"]


async def test_pause_between_steps_redoes_nothing():
    gate, _ = make_gate()
    fx = FakeEffects()
    orig_log = fx.log

    def log(entry):
        orig_log(entry)
        if entry.block_id == "b1" and entry.result == "done":
            gate.pause()

    fx.log = log
    task = asyncio.ensure_future(run_program([cmd("b1"), cmd("b2")], fx, gate))
    await settle()
    assert fx.sent == ["b1"]
    assert not task.done()
    gate.resume()
    out = await asyncio.wait_for(task, timeout=1)
    assert fx.sent == ["b1", "b2"]
    assert fx.redos == []
    assert out == RunOutcome("completed", None, 2)


async def test_pause_during_wait_restarts_full_duration():
    clock = ManualClock()
    gate = RunGate(clock, sleep=clock.sleep)
    fx = FakeEffects()
    task = asyncio.ensure_future(run_program([wait("w", 10), cmd("a")], fx, gate))
    await settle()
    await clock.advance_to(6)
    gate.pause()
    await settle()
    assert fx.redos == ["w"]
    await clock.advance_to(100)
    gate.resume()
    await settle()
    await clock.advance_to(109.9)
    assert not task.done() and fx.sent == []
    await clock.advance_to(110)
    out = await asyncio.wait_for(task, timeout=1)
    assert out == RunOutcome("completed", None, 1)
    assert fx.sent == ["a"]


async def test_pause_inside_third_repeat_iteration_keeps_the_counter():
    gate, _ = make_gate()

    def on_send(step, n):
        if n == 3:
            gate.pause()
            asyncio.get_running_loop().call_soon(gate.resume)

    fx = FakeEffects(results=["completed", "completed", "cancelled"], on_send=on_send)
    out = await run_program([repeat("r", 4, [cmd("b5")])], fx, gate)
    assert fx.sent == ["b5"] * 5
    assert fx.redos == ["b5"]
    assert out == RunOutcome("completed", None, 4)


async def test_completed_step_racing_a_pause_is_not_redone():
    gate, _ = make_gate()

    def on_send(step, n):
        if n == 2:
            gate.pause()
            asyncio.get_running_loop().call_soon(gate.resume)

    fx = FakeEffects(on_send=on_send)  # every send completes
    out = await run_program([cmd("b1"), cmd("b2"), cmd("b3")], fx, gate)
    assert fx.sent == ["b1", "b2", "b3"]
    assert fx.redos == []
    assert out == RunOutcome("completed", None, 3)


async def test_stop_while_paused_ends_aborted_with_stop_reason():
    gate, _ = make_gate()

    def on_send(step, n):
        gate.pause()

    fx = FakeEffects(on_send=on_send)
    task = asyncio.ensure_future(run_program([cmd("b1"), cmd("b2")], fx, gate))
    await settle()
    assert not task.done()
    gate.stop("estop")
    out = await asyncio.wait_for(task, timeout=1)
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.sent == ["b1"]


async def test_stop_while_paused_mid_command_ends_with_stop_reason():
    gate, _ = make_gate()

    def on_send(step, n):
        gate.pause()
        gate.stop("stopped")

    fx = FakeEffects(results=["cancelled"], on_send=on_send)
    out = await run_program([cmd("b1"), cmd("b2")], fx, gate)
    assert out == RunOutcome("aborted", "stopped", 1)
    assert fx.sent == ["b1"]
    assert fx.redos == []  # a run that is ending announces no redo


async def test_pause_time_is_excluded_from_waituntil_limit():
    gate, clock = make_gate()
    paused_once = False
    loop = asyncio.get_running_loop()

    def resume():
        clock.t = 1100.0  # a long take-over
        gate.resume()

    def robot():
        nonlocal paused_once
        if clock.t >= 100 and not paused_once:
            paused_once = True
            gate.pause()
            loop.call_soon(resume)
        return view(posture="fallen" if clock.t >= 1150 else "upright")

    step = WaitUntilStep(kind="waitUntil", blockId="w", label="w", condition=cond("fallen"))
    fx = FakeEffects(robot=robot)
    out = await run_program([step], fx, gate)
    assert out == RunOutcome("completed", None, 0)
    assert fx.redos == ["w"]


def test_active_seconds_excludes_paused_time():
    clock = FakeClock()
    gate = RunGate(clock, sleep=clock.sleep)
    clock.t = 10
    assert gate.active_seconds() == 10
    gate.pause()
    assert gate.paused is True and gate.pause_epoch == 1
    clock.t = 40
    assert gate.active_seconds() == 10
    gate.resume()
    assert gate.paused is False
    clock.t = 45
    assert gate.active_seconds() == 15
    gate.pause()
    gate.pause()  # a second pause while paused is the same interruption
    assert gate.pause_epoch == 2
    clock.t = 50
    gate.resume()
    assert gate.active_seconds() == 15


async def test_wait_resumed_returns_at_once_when_not_paused():
    gate, _ = make_gate()
    assert await gate.wait_resumed() is True


async def test_gate_sleep_reports_paused():
    gate, _ = make_gate()
    gate.pause()
    assert await gate.sleep(1) == "paused"


async def test_redo_does_not_count_against_command_limit():
    gate, _ = make_gate()

    def on_send(step, n):
        if n == 1:
            gate.pause()
            asyncio.get_running_loop().call_soon(gate.resume)

    fx = FakeEffects(results=["cancelled"], on_send=on_send)
    out = await run_program([repeat("o", 5, [repeat("r", 100, [cmd("x")])])], fx, gate)
    assert len(fx.sent) == 501
    assert out == RunOutcome("completed", None, 500)


async def test_failed_send_with_no_robot_view_is_command_failed():
    fx = FakeEffects(results=["failed"])
    calls = 0

    def robot():
        nonlocal calls
        calls += 1
        return view() if calls == 1 else None  # the guard sees a robot; afterwards none

    fx._robot = robot
    gate, _ = make_gate()
    out = await run_program([cmd("a")], fx, gate)
    assert out == RunOutcome("failed", "commandFailed", 1)


async def test_a_raising_send_is_logged(caplog):
    fx = FakeEffects()

    async def boom(step):
        raise RuntimeError("publish failed")

    fx.send = boom
    gate, _ = make_gate()
    with caplog.at_level("ERROR"):
        await run_program([cmd("a")], fx, gate)
    assert any(r.exc_info and "publish failed" in str(r.exc_info[1]) for r in caplog.records)


# --- Task 5 fix round 1 -----------------------------------------------------
async def test_resume_then_repause_in_one_tick_keeps_the_run_paused():
    gate, _ = make_gate()
    fx = FakeEffects()
    orig_log = fx.log

    def log(entry):
        orig_log(entry)
        if entry.block_id == "b1" and entry.result == "done":
            gate.pause()

    fx.log = log
    task = asyncio.ensure_future(run_program([cmd("b1"), cmd("b2")], fx, gate))
    await settle()
    assert fx.sent == ["b1"]
    gate.resume()
    gate.pause()  # a second take-over before the waiter ran
    await settle()
    assert fx.sent == ["b1"]
    assert not task.done()
    gate.resume()
    out = await asyncio.wait_for(task, timeout=1)
    assert fx.sent == ["b1", "b2"]
    assert out == RunOutcome("completed", None, 2)


@pytest.mark.parametrize("outcome", ["failed", "cancelled", "unknown"])
async def test_estop_during_command_step_pauses_and_redoes_step(outcome):
    """E-Stop pauses the run (2026-11-26): the executor pauses the gate
    before the motion is cut (pause_for_estop), so a moved pause epoch wins
    over the latch. The step waits, then is redone after Resume. Until then
    the same send ended the run `estop` and was never redone."""
    gate, _ = make_gate()
    latch = {"on": False}

    def on_send(step, n):
        if n == 1:
            latch["on"] = True
            gate.pause()

    fx = FakeEffects(results=[outcome], estop=lambda: latch["on"], on_send=on_send)
    task = asyncio.ensure_future(run_program([cmd("b1"), cmd("b2")], fx, gate))
    await settle()
    assert not task.done()
    assert fx.sent == ["b1"] and fx.redos == ["b1"]
    latch["on"] = False  # Release E-Stop, then Resume
    gate.resume()
    out = await asyncio.wait_for(task, timeout=1)
    assert out == RunOutcome("completed", None, 2)
    assert fx.sent == ["b1", "b1", "b2"]
    b1 = [e.result for e in fx.log_entries if e.block_id == "b1"]
    assert b1 == ["started", "cancelled", "started", "done"]


async def test_a_stop_while_estop_paused_ends_with_the_stops_reason():
    gate, _ = make_gate()
    latch = {"on": False}

    def on_send(step, n):
        latch["on"] = True
        gate.pause()

    fx = FakeEffects(results=["cancelled"], estop=lambda: latch["on"], on_send=on_send)
    task = asyncio.ensure_future(run_program([cmd("b1")], fx, gate))
    await settle()
    assert fx.redos == ["b1"] and not task.done()
    gate.stop("stopped")  # Stop mission, the E-Stop still latched
    out = await asyncio.wait_for(task, timeout=1)
    assert out == RunOutcome("aborted", "stopped", 1)
    assert fx.sent == ["b1"]


@pytest.mark.parametrize("outcome", ["failed", "unknown"])
async def test_failed_or_unknown_during_pause_is_redone(outcome):
    gate, _ = make_gate()

    def on_send(step, n):
        if n == 1:
            gate.pause()
            asyncio.get_running_loop().call_soon(gate.resume)

    fx = FakeEffects(results=[outcome], on_send=on_send)
    out = await run_program([cmd("b1"), cmd("b2")], fx, gate)
    assert fx.sent == ["b1", "b1", "b2"]
    assert fx.redos == ["b1"]
    assert out == RunOutcome("completed", None, 2)


async def test_estop_latched_while_paused_ends_the_run_without_resending():
    gate, _ = make_gate()
    latched = False

    def latch_and_resume():
        nonlocal latched
        latched = True  # E-Stop pressed during the take-over, then control released
        gate.resume()

    def on_send(step, n):
        if n == 1:
            gate.pause()
            asyncio.get_running_loop().call_soon(latch_and_resume)

    fx = FakeEffects(results=["cancelled"], estop=lambda: latched, on_send=on_send)
    out = await run_program([cmd("b1"), cmd("b2")], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.sent == ["b1"]


async def test_stop_during_a_send_ends_with_the_stop_reason():
    gate, _ = make_gate()

    def on_send(step, n):
        gate.stop("stopped")

    fx = FakeEffects(results=["cancelled"], on_send=on_send)
    out = await run_program([cmd("b1"), cmd("b2")], fx, gate)
    assert out == RunOutcome("aborted", "stopped", 1)
    assert fx.sent == ["b1"]


# --- Final review I1: a robot put into `passive` mid-run ends the run --------
# No run.ts counterpart any more than run.ts's own PASSIVE inference had a
# bridge one: `passive` is the robot's E-Stop (handheld remote, or the robot's
# own protective passive), and a run must not carry on past it.
@pytest.mark.parametrize("sdk_state,expected", [
    ("passive", "poweredDown"), ("ready", None), ("stand_down", None), ("balance_stand", None),
])
def test_guard_reads_passive_as_powered_down_and_only_passive(sdk_state, expected):
    assert guard_failure(view(sdk_state=sdk_state), True, False) == expected


def test_guard_still_names_estop_before_passive():
    assert guard_failure(view(sdk_state="passive"), True, True) == "estop"


async def test_a_command_is_not_sent_once_the_robot_is_in_passive():
    robot = view()

    def on_send(step, n):
        nonlocal robot
        robot = view(sdk_state="passive")  # the handheld remote, mid-step

    fx = FakeEffects(robot=lambda: robot, on_send=on_send)
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b")], fx, gate)
    assert out == RunOutcome("aborted", "poweredDown", 1)
    assert fx.sent == ["a"]


async def test_a_wait_polls_for_passive_and_ends_the_run():
    """A long wait must not sleep blind: a robot E-Stopped by the remote and
    recovered before the wait ends would otherwise be moved by the next step."""
    gate, clock = make_gate()
    fx = FakeEffects(robot=lambda: view(sdk_state="passive") if clock.t >= 2.0 else view())
    out = await run_program([wait("w", 60), cmd("a")], fx, gate)
    assert out == RunOutcome("aborted", "poweredDown", 0)
    assert fx.sent == []
    assert 2.0 <= clock.t <= 2.5  # within one poll of the robot going down
    assert fx.log_entries[-1].block_id == "w" and fx.log_entries[-1].reason == "poweredDown"


async def test_a_wait_polls_at_least_every_half_second():
    gate, clock = make_gate()
    polls = []

    def robot():
        polls.append(clock.t)
        return view()

    fx = FakeEffects(robot=robot)
    out = await run_program([wait("w", 3)], fx, gate)
    assert out.result == "completed"
    assert clock.t == 3.0
    gaps = [b - a for a, b in zip([0.0] + polls, polls, strict=False)]
    assert polls and max(gaps) <= 0.5


async def test_a_wait_until_ends_the_run_on_passive():
    step = WaitUntilStep(kind="waitUntil", blockId="w", label="w", condition=cond("fallen"))
    gate, clock = make_gate()
    fx = FakeEffects(robot=lambda: view(sdk_state="passive") if clock.t >= 5.0 else view())
    out = await run_program([step, cmd("a")], fx, gate)
    assert out == RunOutcome("aborted", "poweredDown", 0)
    assert fx.sent == [] and clock.t <= 5.5


async def test_a_wait_until_fallen_still_sees_the_fall():
    """Waits poll for `passive` only; the rest of the guard waits for the next
    command, so a program can still wait for the robot to fall."""
    step = WaitUntilStep(kind="waitUntil", blockId="w", label="w", condition=cond("fallen"))
    gate, clock = make_gate()
    fx = FakeEffects(robot=lambda: view(posture="fallen") if clock.t >= 3 else view())
    out = await run_program([step], fx, gate)
    assert out == RunOutcome("completed", None, 0)


def test_standing_is_false_while_lying_down_even_when_a_run_reads_auto_mission():
    # A run reports AUTO_MISSION in every posture (2026-10-30), so the abstract
    # state no longer says upright by itself.
    for sdk_state in ("ready", "stand_down", "passive"):
        assert evaluate(
            cond("standing"), view(abstract_state="AUTO_MISSION", sdk_state=sdk_state)) is False
    assert evaluate(
        cond("standing"), view(abstract_state="AUTO_MISSION", sdk_state="balance_stand")) is True


# --- route legs (0.0.16) ------------------------------------------------------
import ast  # noqa: E402
import typing  # noqa: E402
from pathlib import Path  # noqa: E402

from shared.schemas.commands import NavGotoParams  # noqa: E402
from shared.schemas.missions import NavStep, ProgramStep  # noqa: E402


def leg(waypoint: str = "wp-1", **kw) -> NavStep:
    return NavStep(
        kind="navigate", blockId=f"wp:{waypoint}:go", label=waypoint, waypointId=waypoint,
        goal=NavGotoParams(x_m=1.0, y_m=2.0, yaw_rad=None, map_id="map-1", floor_id="0"), **kw,
    )


class LegEffects(FakeEffects):
    """FakeEffects plus the route-leg effects. `legs` answers navigate() in
    order (a tuple, or a callable taking the step); past its end every leg
    arrives. block() pauses the gate, as the executor's does."""

    def __init__(self, gate, legs=(), on_block=None, **kw):
        super().__init__(**kw)
        self.gate = gate
        self._legs = list(legs)
        self._on_block = on_block
        self.navigated = []
        self.blocked = []
        self.warm_ups = 0

    async def navigate(self, step):
        self.navigated.append(step.waypointId)
        await asyncio.sleep(0)
        if self._legs:
            answer = self._legs.pop(0)
            return answer(step) if callable(answer) else answer
        return ("arrived", None, {"x": 1.0})

    def block(self, step, reason):
        self.blocked.append((step.waypointId, reason))
        self.gate.pause()
        if self._on_block is not None:
            self._on_block()

    async def warm_up(self):
        self.warm_ups += 1


def results(fx):
    return [(e.block_id, e.result, e.reason) for e in fx.log_entries]


async def test_a_leg_that_arrives_is_done_with_its_waypoint_and_position():
    gate, _ = make_gate()
    fx = LegEffects(gate)
    out = await run_program([leg("wp-1"), cmd("snap", "SNAPSHOT")], fx, gate)
    assert out == RunOutcome("completed", None, 2)
    done = [e for e in fx.log_entries if e.result == "done"][0]
    assert (done.block_id, done.step_kind, done.waypoint_id, done.position) == (
        "wp:wp-1:go", "navigate", "wp-1", {"x": 1.0})


async def test_a_failed_leg_is_retried_with_a_growing_wait_then_arrives():
    gate, clock = make_gate()
    fx = LegEffects(gate, legs=[("failed", "nav2_aborted", None), ("failed", "scan_stale: lidar", None)])
    out = await run_program([leg(retryWaitS=5.0)], fx, gate)
    assert out.result == "completed"
    assert fx.navigated == ["wp-1"] * 3
    assert clock.t == pytest.approx(5.0 + 10.0)
    assert [r for r in results(fx) if r[1] == "retry"] == [
        ("wp:wp-1:go", "retry", "nav2_aborted"), ("wp:wp-1:go", "retry", "scan_stale: lidar")]
    assert fx.blocked == []


async def test_a_leg_that_stays_blocked_pauses_the_run_then_is_redone_on_resume():
    gate, _ = make_gate()

    def resume_soon():
        asyncio.get_running_loop().call_soon(gate.resume)

    fx = LegEffects(gate, legs=[("failed", "nav2_aborted", None)] * 3, on_block=resume_soon)
    out = await run_program([leg(retries=2)], fx, gate)
    assert out.result == "completed"
    assert fx.blocked == [("wp-1", "nav2_aborted")]
    assert fx.navigated == ["wp-1"] * 4  # three tries, then the redo after resume
    assert fx.redos == ["wp:wp-1:go"]


@pytest.mark.parametrize("reason", [
    "in_no_go_zone: Stairs", "outside_geofence", "joy_unusable: remote active", "operator",
    "REJECTED_NAV_REFUSED: in_no_go_zone: Stairs", "something nobody has heard of", None,
])
async def test_what_only_a_person_can_fix_blocks_at_once(reason):
    gate, _ = make_gate()
    fx = LegEffects(gate, legs=[("failed", reason, None)], on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg(retries=5)], fx, gate)
    assert fx.navigated == ["wp-1"] and len(fx.blocked) == 1
    assert out == RunOutcome("aborted", "blocked", 1)


@pytest.mark.parametrize("reason, run_reason", [
    ("REJECTED_NAV_MAP_MISMATCH: the point is on map 'a'", "navUnavailable"),
    ("REJECTED_NAV_REFUSED: zones_not_loaded: no file", "navUnavailable"),
    ("zones_not_loaded: no file", "navUnavailable"),
    ("REJECTED_NAV_GOAL_IN_NO_GO_ZONE: Stairs", "navGoalForbidden"),
    ("REJECTED_NAV_REFUSED: robot_fallen", "fallen"),
    ("robot_fallen", "fallen"),
    ("REJECTED_BATTERY_UNKNOWN", "batteryUnknown"),
    ("REJECTED_NAV_REFUSED: battery_critical", "lowBattery"),
    ("REJECTED_ROBOT_IN_PASSIVE", "poweredDown"),
    ("REJECTED_NAV_REFUSED: operator_has_control", "controlLost"),
])
async def test_what_cannot_be_retried_ends_the_run_after_one_try(reason, run_reason):
    gate, _ = make_gate()
    fx = LegEffects(gate, legs=[("failed", reason, None)])
    out = await run_program([leg(retries=5), cmd("after")], fx, gate)
    assert out == RunOutcome("aborted", run_reason, 1)
    assert fx.navigated == ["wp-1"] and fx.blocked == [] and fx.sent == []


async def test_a_stale_robot_state_is_retried_then_pauses():
    gate, _ = make_gate()
    fx = LegEffects(gate, legs=[("failed", "REJECTED_NAV_REFUSED: robot_state_stale", None)] * 2,
                    on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg(retries=1)], fx, gate)
    assert fx.navigated == ["wp-1"] * 2 and len(fx.blocked) == 1
    assert out.reason == "blocked"


async def test_a_joy_unusable_leg_warms_the_robot_up_before_its_retry():
    gate, _ = make_gate()
    fx = LegEffects(gate, legs=[("failed", "REJECTED_NAV_REFUSED: joy_unusable: robot in ready", None)])
    out = await run_program([leg()], fx, gate)
    assert out.result == "completed" and fx.warm_ups == 1


async def test_an_estop_mid_leg_ends_the_run_and_is_never_retried():
    gate, _ = make_gate()
    latch = {"on": False}

    def estopped(step):
        latch["on"] = True
        gate.stop("estop")
        return ("failed", "estop", None)

    fx = LegEffects(gate, legs=[estopped], estop=lambda: latch["on"])
    out = await run_program([leg(retries=5)], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.navigated == ["wp-1"] and fx.blocked == []


async def test_an_estop_pause_mid_leg_redoes_the_leg_after_resume():
    """E-Stop pauses the run (2026-11-26): the leg's goal ends `estop`, but
    the pause epoch moved, so the leg is redone after Resume and never
    counted as a retry."""
    gate, _ = make_gate()
    latch = {"on": False}

    def estopped(step):
        latch["on"] = True
        gate.pause()
        return ("failed", "estop", None)

    fx = LegEffects(gate, legs=[estopped], estop=lambda: latch["on"])
    task = asyncio.ensure_future(run_program([leg(retries=5)], fx, gate))
    await settle()
    assert not task.done()
    assert fx.navigated == ["wp-1"] and fx.redos == ["wp:wp-1:go"]
    latch["on"] = False
    gate.resume()
    out = await asyncio.wait_for(task, 1.0)
    assert out == RunOutcome("completed", None, 1)
    assert fx.navigated == ["wp-1", "wp-1"] and fx.blocked == []
    assert [r for r in results(fx) if r[1] == "retry"] == []
    assert ("wp:wp-1:go", "cancelled", "estop") in results(fx)


async def test_estop_seen_only_in_robot_state_still_ends_run():
    """An E-Stop nobody paused the run for (the pause epoch did not move):
    the run ends `estop` as before, and the leg is never retried."""
    gate, _ = make_gate()
    state = {"s": "STAND"}

    def estopped(step):
        state["s"] = "E_STOP"
        return ("failed", "estop", None)

    fx = LegEffects(gate, legs=[estopped], robot=lambda: view(abstract_state=state["s"]))
    out = await run_program([leg(retries=5)], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.navigated == ["wp-1"] and fx.redos == []


async def test_a_pause_during_a_warm_retrys_warm_up_redoes_the_leg_after_resume():
    """A warm retry's warm-up is awaited between two attempts. A pause landing
    in it (an E-Stop) must hold the leg, not let the next attempt go out on a
    paused run and be read as an E-Stop that ends it."""
    gate, _ = make_gate()
    latch = {"on": False}
    fx = LegEffects(gate, legs=[("failed", "joy_unusable: robot in stand_down", None)],
                    estop=lambda: latch["on"])

    async def warm_up():
        fx.warm_ups += 1
        latch["on"] = True
        gate.pause()

    fx.warm_up = warm_up
    task = asyncio.ensure_future(run_program([leg(retries=2, retryWaitS=1.0)], fx, gate))
    await settle()
    assert not task.done()
    assert fx.navigated == ["wp-1"] and fx.warm_ups == 1
    latch["on"] = False
    gate.resume()
    out = await asyncio.wait_for(task, 1.0)
    assert out == RunOutcome("completed", None, 1)
    assert fx.navigated == ["wp-1", "wp-1"]


async def test_a_stop_during_the_retry_wait_ends_the_run_at_once():
    gate = RunGate()  # a real 30 s wait: only the stop can end it in time
    fx = LegEffects(gate, legs=[("failed", "nav2_aborted", None)])
    task = asyncio.ensure_future(run_program([leg(retryWaitS=30.0)], fx, gate))
    while not any(e.result == "retry" for e in fx.log_entries):
        await asyncio.sleep(0)
    gate.stop("stopped")
    out = await asyncio.wait_for(task, 1.0)
    assert out == RunOutcome("aborted", "stopped", 1)
    assert fx.navigated == ["wp-1"]


async def test_a_take_over_mid_leg_redoes_it_with_its_attempts_reset():
    gate, _ = make_gate()

    def cut_by_take_over(step):
        gate.pause()
        asyncio.get_running_loop().call_soon(gate.resume)
        return ("failed", "operator took control", None)

    # One failure first, so the retry count would be spent without the reset.
    fx = LegEffects(gate, legs=[("failed", "nav2_aborted", None), cut_by_take_over,
                                ("failed", "nav2_aborted", None)])
    out = await run_program([leg(retries=1)], fx, gate)
    assert out.result == "completed"
    assert fx.navigated == ["wp-1"] * 4 and fx.blocked == []
    assert fx.redos == ["wp:wp-1:go"]


async def test_a_navigate_that_raises_is_never_an_arrival():
    gate, _ = make_gate()

    def boom(step):
        raise RuntimeError("executor bug")

    fx = LegEffects(gate, legs=[boom], on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg()], fx, gate)
    assert out.reason == "blocked" and len(fx.blocked) == 1


async def test_a_leg_never_starts_on_a_fallen_robot():
    gate, _ = make_gate()
    fx = LegEffects(gate, robot=lambda: view(posture="fallen"))
    out = await run_program([leg()], fx, gate)
    assert out == RunOutcome("aborted", "fallen", 0) and fx.navigated == []


# --- not localised: wait for the lidar, then retry (2026-11-24) -----------------

from program_runner import LOCALISE_WAIT_S, WAITING_TO_RELOCALISE  # noqa: E402

NOT_LOCALISED = ("REJECTED_NOT_LOCALISED: the lidar scan does not match the map where the robot "
                 "believes it is -- set its position again before walking")


class LocaliseEffects(LegEffects):
    """LegEffects plus wait_localised: each wait plays the next of `waits`, an
    async callable taking (timeout_s, may_continue) -- or a bool, answered
    at once. Past their end a wait answers True."""

    def __init__(self, gate, waits=(), **kw):
        super().__init__(gate, **kw)
        self._waits = list(waits)
        self.waited = []  # (waypoint, timeout_s) per wait
        self.wait_ended = []  # "returned" or "cancelled", per wait

    async def wait_localised(self, step, timeout_s, may_continue):
        self.waited.append((step.waypointId, timeout_s))
        answer = self._waits.pop(0) if self._waits else True
        try:
            result = await answer(timeout_s, may_continue) if callable(answer) else answer
        except asyncio.CancelledError:
            self.wait_ended.append("cancelled")
            raise
        self.wait_ended.append("returned")
        return result


async def test_not_localised_waits_for_the_lidar_then_retries_at_once():
    """Pictlab 2026-11-24: refused REJECTED_NOT_LOCALISED, then the idle
    re-localisation fixed the pose with the robot standing. The leg waits
    for that, then retries without its retryWaitS, counting one retry."""
    gate, clock = make_gate()
    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], waits=[True])
    out = await run_program([leg(retries=1, retryWaitS=20.0)], fx, gate)
    assert out == RunOutcome("completed", None, 1)
    assert fx.navigated == ["wp-1"] * 2
    assert fx.waited == [("wp-1", LOCALISE_WAIT_S)] and LOCALISE_WAIT_S == 90.0
    assert clock.t == 0.0  # no retryWaitS sleep: the wait was the wait
    assert [r for r in results(fx) if r[1] == "retry"] == [("wp:wp-1:go", "retry", WAITING_TO_RELOCALISE)]
    assert fx.blocked == []


async def test_not_localised_that_the_lidar_never_confirms_pauses_as_blocked():
    gate, _ = make_gate()
    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], waits=[False],
                         on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg(retries=2)], fx, gate)
    assert out == RunOutcome("aborted", "blocked", 1)
    assert fx.navigated == ["wp-1"] and len(fx.waited) == 1
    # Blocked with the refusal's own words, as before this wait existed.
    assert fx.blocked == [("wp-1", NOT_LOCALISED)]


async def test_not_localised_waits_count_against_the_steps_retries():
    gate, _ = make_gate()
    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)] * 3, waits=[True, True],
                         on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg(retries=2)], fx, gate)
    assert out.reason == "blocked"
    assert fx.navigated == ["wp-1"] * 3 and len(fx.waited) == 2
    assert fx.blocked == [("wp-1", NOT_LOCALISED)]


async def test_not_localised_with_no_retries_blocks_without_waiting():
    gate, _ = make_gate()
    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg(retries=0)], fx, gate)
    assert out.reason == "blocked" and fx.waited == []


async def test_the_waits_may_continue_follows_the_guards():
    """The runner hands the wait its guards: false once the E-Stop latches,
    and the run then ends estop, never retried or blocked."""
    gate, _ = make_gate()
    latch = {"on": False}
    seen = []

    async def estop_mid_wait(timeout_s, may_continue):
        seen.append(may_continue())
        latch["on"] = True
        seen.append(may_continue())
        return False

    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], waits=[estop_mid_wait],
                         estop=lambda: latch["on"])
    out = await run_program([leg(retries=2)], fx, gate)
    assert seen == [True, False]
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.navigated == ["wp-1"] and fx.blocked == []


async def test_a_take_over_during_the_wait_ends_it_and_redoes_the_leg_after_resume():
    gate, _ = make_gate()

    async def taken_over(timeout_s, may_continue):
        gate.pause()  # the operator's TAKE_CONTROL
        await asyncio.Event().wait()  # never confirms by itself

    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], waits=[taken_over])
    task = asyncio.ensure_future(run_program([leg(retries=1)], fx, gate))
    await settle()
    assert fx.wait_ended == ["cancelled"]  # the wait ended at the pause
    assert fx.redos == ["wp:wp-1:go"] and fx.navigated == ["wp-1"]
    gate.resume()
    out = await asyncio.wait_for(task, 1.0)
    assert out == RunOutcome("completed", None, 1)
    assert fx.navigated == ["wp-1"] * 2 and fx.blocked == []


async def test_a_stop_during_the_wait_ends_the_run_at_once():
    gate, _ = make_gate()

    async def forever(timeout_s, may_continue):
        await asyncio.Event().wait()

    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], waits=[forever])
    task = asyncio.ensure_future(run_program([leg(retries=1)], fx, gate))
    await settle()
    gate.stop("stopped")
    out = await asyncio.wait_for(task, 1.0)
    assert out == RunOutcome("aborted", "stopped", 1)
    assert fx.wait_ended == ["cancelled"] and fx.navigated == ["wp-1"]


async def test_a_wait_that_raises_never_confirms_the_position():
    gate, _ = make_gate()

    async def broken(timeout_s, may_continue):
        raise RuntimeError("host bug")

    fx = LocaliseEffects(gate, legs=[("failed", NOT_LOCALISED, None)], waits=[broken],
                         on_block=lambda: gate.stop("blocked"))
    out = await run_program([leg(retries=1)], fx, gate)
    assert out.reason == "blocked" and fx.navigated == ["wp-1"]


async def test_gate_wait_for_answers_paused_or_stopped_without_starting():
    gate, _ = make_gate()
    started = []

    async def never():
        started.append(True)

    gate.pause()
    assert await gate.wait_for(never()) == ("paused", None)
    gate.stop("stopped")
    assert await gate.wait_for(never()) == ("stopped", None)
    assert started == []
    gate2, _ = make_gate()

    async def answer():
        return 42

    assert await gate2.wait_for(answer()) == ("done", 42)


# --- the disposition table ------------------------------------------------------

from program_runner import (  # noqa: E402
    LEG_DISPOSITION, STEP_KINDS, UnknownStepKind, iter_steps, leg_disposition, leg_reason_key,
)


def _reason_literals(path: Path):
    """The leg reasons a module can produce, read from its source: string
    arguments to the calls that end a goal or refuse, string returns, and
    every REJECTED_* code in a string. A JoinedStr counts by its leading text."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    found = set()

    def leading(node):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return node.value
        if isinstance(node, ast.JoinedStr) and node.values and isinstance(node.values[0], ast.Constant):
            return node.values[0].value
        return None

    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in (
                "_end", "_end_and_wait", "stop", "_refuse", "halt"):
            for arg in node.args:
                text = leading(arg)
                if text and text not in ("refused", "aborted", "canceled", "succeeded"):
                    found.add(text)
        elif isinstance(node, ast.Return):
            text = leading(node.value) if node.value is not None else None
            if text and text[:1].isalpha() and " " not in text.split(":", 1)[0]:
                found.add(text)
        if isinstance(node, (ast.Constant, ast.JoinedStr)):
            text = leading(node)
            if text:
                for word in text.replace(":", " ").split():
                    if word.startswith("REJECTED_"):
                        found.add(word)
    return found


BRIDGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("module", ["nav_supervisor.py", "nav_goals.py", "nav_zones.py"])
def test_every_reason_the_nav_modules_produce_has_a_row(module):
    import nav_supervisor
    found = _reason_literals(BRIDGE / module)
    if module == "nav_supervisor.py":
        found |= set(nav_supervisor._BATTERY_REASONS.values())
    assert found, "the reader found nothing: it is broken, not the table"
    missing = sorted(r for r in found if leg_reason_key(r) not in LEG_DISPOSITION)
    # zone labels inside reasons ("zone %r (#n)") are names, not reasons
    missing = [r for r in missing if not r.startswith("zone ")]
    assert missing == []


def test_the_reader_sees_the_reasons_it_must():
    found = _reason_literals(BRIDGE / "nav_supervisor.py") | _reason_literals(BRIDGE / "nav_goals.py")
    for reason in ("robot_state_stale", "robot_fallen", "scan_stale: ", "nav2_silent",
                   "REJECTED_NAV2_NO_RESPONSE", "joy_unusable: remote active"):
        assert reason in found


@pytest.mark.parametrize("reason, row", [
    ("robot_state_stale", ("retry", None)),
    ("robot_fallen", ("abort", "fallen")),
    ("zones_not_loaded: missing", ("abort", "navUnavailable")),
    ("nav2_unexpected_succeeded", ("retry", None)),
    ("joy_unusable: robot in ready", ("warm_retry", None)),
    ("joy_unusable: remote active", ("block", None)),
    ("REJECTED_NAV_REFUSED: scan_stale: back", ("retry", None)),
    ("leg_timeout", ("retry", None)),
    ("off_target", ("retry", None)),
    ("", ("block", None)),
    (None, ("block", None)),
    ("brand_new_reason: x", ("block", None)),
    # The pre-walk check's refusal (2026-11-24): its text has a ":" after the code.
    ("REJECTED_NOT_LOCALISED: the lidar scan does not match the map where the robot believes it is "
     "-- set its position again before walking", ("relocalise", None)),
    ("REJECTED_NOT_LOCALISED: the robot's position could not be checked against the lidar (no answer)",
     ("relocalise", None)),
])
def test_leg_disposition_rows(reason, row):
    assert leg_disposition(reason) == row


def test_no_row_ever_reads_as_arrival_and_every_abort_names_a_run_reason():
    for key, (action, run_reason) in LEG_DISPOSITION.items():
        assert action in ("retry", "warm_retry", "relocalise", "block", "abort"), key
        assert (run_reason is not None) == (action == "abort"), key


# --- step kinds: an unknown one is never guessed at ------------------------------


def test_the_runner_knows_every_kind_in_the_program_step_union():
    union = typing.get_args(typing.get_args(ProgramStep)[0])
    kinds = {typing.get_args(model.model_fields["kind"].annotation)[0] for model in union}
    assert kinds == STEP_KINDS


async def test_an_unknown_step_kind_raises_rather_than_falling_through():
    gate, _ = make_gate()
    stranger = dataclasses.make_dataclass("Stranger", [("kind", str), ("blockId", str), ("label", str)])
    with pytest.raises(UnknownStepKind, match="'teleport'"):
        await run_program([stranger("teleport", "b1", "b1")], FakeEffects(), gate)


def test_iter_steps_looks_inside_every_kind_and_refuses_an_unknown_one():
    from shared.schemas.missions import IfStep
    program = [repeat("r", 2, [leg("wp-1"), IfStep(kind="if", blockId="i", label="i",
                                                    condition=cond("fallen"), then=[cmd("t")],
                                                    **{"else": [leg("wp-2")]})])]
    assert [s.blockId for s in iter_steps(program)] == ["r", "wp:wp-1:go", "i", "t", "wp:wp-2:go"]
    stranger = dataclasses.make_dataclass("Stranger", [("kind", str), ("blockId", str)])
    with pytest.raises(UnknownStepKind):
        list(iter_steps([stranger("teleport", "x")]))


# --- Stairs steps (0.0.21) ----------------------------------------------------------

from shared.schemas.missions import StairsStep  # noqa: E402
from stairs_step import StairsOutcome  # noqa: E402


def flight(block_id: str = "st", direction: str = "up") -> StairsStep:
    return StairsStep(kind="stairs", blockId=block_id, label=block_id, zoneId="s1", direction=direction)


class StairsEffects(FakeEffects):
    """FakeEffects that answers Stairs steps from a script of StairsOutcome
    tuples (or callables, run as the attempt)."""

    def __init__(self, answers, **kw):
        super().__init__(**kw)
        self.answers = list(answers)
        self.flights = []

    async def stairs(self, step):
        self.flights.append(step.blockId)
        answer = self.answers.pop(0) if self.answers else ("done", None)
        if callable(answer):
            answer = await answer()
        return answer


def _logged(fx):
    return [(e.block_id, e.result, e.reason, e.step_kind) for e in fx.log_entries]


async def test_a_stairs_step_that_walks_is_one_command_and_carries_on():
    fx = StairsEffects([("done", None)])
    gate, _ = make_gate()
    out = await run_program([flight(), cmd("after")], fx, gate)
    assert out == RunOutcome("completed", None, 2)
    assert fx.flights == ["st"] and fx.sent == ["after"]
    assert _logged(fx)[:2] == [("st", "started", None, "stairs"), ("st", "done", None, "stairs")]


async def test_a_refused_flight_ends_the_run_with_the_consoles_reason_and_logs_its_own():
    fx = StairsEffects([StairsOutcome("refused", "stairs_not_supported_by_sdk")])
    gate, _ = make_gate()
    out = await run_program([flight(), cmd("never")], fx, gate)
    assert out == RunOutcome("failed", "stairsNotSupported", 1)
    assert fx.sent == []
    assert _logged(fx)[-1] == ("st", "failed", "stairs_not_supported_by_sdk", "stairs")


@pytest.mark.parametrize("reason, ended", [
    ("leg_config_unknown", ("failed", "legConfigUnknown")),
    ("leg_config_unchanged: legs read x 10 s after the switch", ("failed", "legConfigUnchanged")),
    ("not_at_stairs_entry: 1.20 m and 4 deg from the bottom landing of Main stairs",
     ("failed", "notAtStairsEntry")),
    ("not_localised: position is estimated/live", ("failed", "notLocalised")),
    ("stairs_zone_unknown: s1", ("failed", "stairsZoneUnknown")),
    ("low_battery", ("aborted", "lowBattery")),
    ("battery_unknown", ("aborted", "batteryUnknown")),
])
async def test_each_refusal_ends_the_run_as_the_table_says(reason, ended):
    fx = StairsEffects([StairsOutcome("refused", reason)])
    gate, _ = make_gate()
    out = await run_program([flight()], fx, gate)
    assert (out.result, out.reason) == ended


async def test_a_take_over_mid_flight_redoes_the_whole_step_after_resume():
    gate, _ = make_gate()

    async def taken_over():
        gate.pause()
        asyncio.get_running_loop().call_soon(gate.resume)
        return StairsOutcome("cancelled", None)

    fx = StairsEffects([taken_over, ("done", None)])
    out = await run_program([flight()], fx, gate)
    assert out == RunOutcome("completed", None, 1)        # a redo is not a new command
    assert fx.flights == ["st", "st"] and fx.redos == ["st"]
    assert [r for _, r, _, _ in _logged(fx)] == ["started", "cancelled", "started", "done"]


async def test_an_estop_mid_flight_aborts_and_is_never_redone():
    latched = False

    async def estopped():
        nonlocal latched
        latched = True
        return StairsOutcome("cancelled", None)

    fx = StairsEffects([estopped], estop=lambda: latched)
    gate, _ = make_gate()
    out = await run_program([flight(), cmd("never")], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.flights == ["st"] and fx.sent == []


async def test_an_estop_pause_mid_flight_still_ends_the_run():
    """Designer's call (2026-11-26): an E-Stop during a Stairs step ends the
    run, even with the gate paused for it. Resume would stand a dropped robot
    up mid-staircase."""
    gate, _ = make_gate()
    latched = False

    async def estopped():
        nonlocal latched
        latched = True
        gate.pause()
        return StairsOutcome("cancelled", None)

    fx = StairsEffects([estopped], estop=lambda: latched)
    out = await run_program([flight(), cmd("never")], fx, gate)
    assert out == RunOutcome("aborted", "estop", 1)
    assert fx.flights == ["st"] and fx.redos == [] and fx.sent == []


async def test_a_stop_mid_flight_ends_with_the_stops_reason():
    gate, _ = make_gate()

    async def stopped():
        gate.stop("stopped")
        return StairsOutcome("cancelled", None)

    fx = StairsEffects([stopped])
    out = await run_program([flight()], fx, gate)
    assert out == RunOutcome("aborted", "stopped", 1)


async def test_a_flight_is_not_tried_on_a_robot_the_guards_refuse():
    fx = StairsEffects([], owns=lambda: False)
    gate, _ = make_gate()
    out = await run_program([flight()], fx, gate)
    assert out == RunOutcome("aborted", "controlLost", 0) and fx.flights == []


async def test_an_effects_fault_is_never_a_climb():
    async def broken():
        raise RuntimeError("boom")

    fx = StairsEffects([broken])
    gate, _ = make_gate()
    out = await run_program([flight()], fx, gate)
    assert out == RunOutcome("failed", "commandFailed", 1)


def test_the_stairs_step_kind_is_a_leaf():
    from program_runner import LEAF_STEP_KINDS
    assert "stairs" in STEP_KINDS and "stairs" in LEAF_STEP_KINDS


def test_a_robot_view_reads_unknown_legs_unless_told():
    assert view().leg_config == "unknown"


# --- battery return (0.0.46): start at a step, report each finished step ------
async def test_start_at_skips_the_steps_before_it_silently():
    fx = FakeEffects()
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b"), cmd("c")], fx, gate, start_at="b")
    assert out == RunOutcome("completed", None, 2)
    assert fx.sent == ["b", "c"]
    assert {e.block_id for e in fx.log_entries} == {"b", "c"}


async def test_start_at_an_unknown_step_raises_before_anything_runs():
    fx = FakeEffects()
    gate, _ = make_gate()
    with pytest.raises(ValueError):
        await run_program([cmd("a")], fx, gate, start_at="zz")
    assert fx.sent == []


async def test_each_finished_top_level_step_is_reported_with_the_next():
    fx = FakeEffects()
    gate, _ = make_gate()
    done = []
    await run_program([cmd("a"), wait("w"), cmd("c")], fx, gate,
                      on_step_done=lambda step, nxt: done.append((step.blockId, nxt)))
    assert done == [("a", "w"), ("w", "c"), ("c", None)]


async def test_a_failed_step_is_not_reported_done():
    fx = FakeEffects(results=["failed"])
    gate, _ = make_gate()
    done = []
    await run_program([cmd("a"), cmd("b")], fx, gate, on_step_done=lambda s, n: done.append(s.blockId))
    assert done == []


async def test_a_suspended_stop_ends_the_run_suspended():
    async def on_send(step, n):
        gate.stop("batteryReturn", "suspended")

    fx = FakeEffects(on_send=on_send, results=["cancelled"])
    gate, _ = make_gate()
    out = await run_program([cmd("a"), cmd("b")], fx, gate)
    assert (out.result, out.reason) == ("suspended", "batteryReturn")
