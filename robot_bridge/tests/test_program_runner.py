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
    RunLogEntry,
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
