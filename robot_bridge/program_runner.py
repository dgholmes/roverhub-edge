"""Runs a compiled block program on the bridge, with no browser involved.

This is a port of the browser's interpreter, roverhub-frontend/src/missions/
program/run.ts. It exists on the edge because the bridge is the sole safety
authority and a mission that only runs while a browser tab stays open is not an
autonomous mission. Every step still goes back out through `RunnerEffects.send`,
which the executor wires to `CommandSender`, so each one gets the same safety
checks as a console command; this module decides *which* step runs next and when
the run must halt, never whether a command is safe.

Where it differs from run.ts, on purpose:

- No `prepare`. The cloud resolves a SPEAK step's clip before the run starts, so
  it arrives in `params["clip_id"]`. A SPEAK step with `speech` but no clip is a
  failed step, not something to synthesise here.
- No `poweredDown` inference from PASSIVE (run.ts:122-141). The browser could not
  see the bridge's idle power-down; the bridge can, and the executor handles it.
- No `yieldOften` (run.ts:175). asyncio has no frozen UI to keep clickable. The
  step budget still bounds a run.
- `guard_failure` also consults the bridge's E-Stop latch, which is set before the
  state poll notices.
- Waits go through `RunGate.sleep`, which wakes the moment the gate is stopped,
  rather than through an AbortSignal.

`CommandStep.quadOnly` is deliberately ignored here, as it is in run.ts: the
compiler already picked the quad or wheel step list for the robot's type.
"""
from __future__ import annotations

import asyncio
import time
from dataclasses import dataclass
from typing import (
    Awaitable,
    Callable,
    List,
    Literal,
    Optional,
    Protocol,
    Tuple,
)

from shared.schemas.missions import CommandStep, Condition, ProgramStep


@dataclass(frozen=True)
class _Limits:
    """Copied from roverhub-frontend/src/missions/program/types.ts:40. Keep equal."""

    max_repeat: int = 100
    max_repeat_until: int = 100
    wait_until_seconds: int = 120
    max_commands_per_run: int = 500
    max_steps_per_run: int = 5000


LIMITS = _Limits()

StepOutcome = Literal["completed", "failed", "cancelled", "unknown"]
RunResult = Literal["completed", "failed", "aborted"]
LogResult = Literal["started", "done", "failed", "cancelled", "unknown", "skipped"]

# run.ts:64
STANDING_STATES = frozenset({"STAND", "MANUAL", "ASSISTED", "AUTO_MISSION", "RETURNING"})
# run.ts:65
POLL_S = 0.5


@dataclass(frozen=True)
class RobotView:
    sdk_connected: bool
    abstract_state: Optional[str]
    sdk_state: Optional[str]
    posture: str
    battery_percent: Optional[float]
    obstacle_avoidance: Optional[bool]


@dataclass
class RunLogEntry:
    block_id: str
    label: str
    result: LogResult
    reason: Optional[str] = None
    snapshot_id: Optional[str] = None


@dataclass
class SendResult:
    outcome: StepOutcome
    snapshot_id: Optional[str] = None


@dataclass
class RunOutcome:
    result: RunResult
    reason: Optional[str]
    commands_sent: int


class RunnerEffects(Protocol):
    async def send(self, step: CommandStep) -> SendResult: ...

    def robot(self) -> RobotView: ...

    def owns_control(self) -> bool: ...

    def estop_active(self) -> bool: ...

    def log(self, entry: RunLogEntry) -> None: ...

    def highlight(self, block_id: Optional[str]) -> None: ...


class RunGate:
    """Owns stop for one run (Task 5 adds pause).

    The clock and the sleep primitive are both injectable so a test can drive time
    without waiting. The first `stop()` wins; later ones are ignored, so a stop for
    one reason cannot be rewritten into another.
    """

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ) -> None:
        self._clock = clock
        self._sleep = sleep
        self._stopped: Optional[Tuple[str, str]] = None
        self._stop_event = asyncio.Event()

    def now(self) -> float:
        return self._clock()

    def stop(self, reason: str, result: Literal["aborted", "failed"] = "aborted") -> None:
        if self._stopped is None:
            self._stopped = (reason, result)
        self._stop_event.set()

    @property
    def stopped(self) -> Optional[Tuple[str, str]]:
        return self._stopped

    async def sleep(self, seconds: float) -> Literal["done", "stopped"]:
        """Sleep, waking at once if the gate is stopped (run.ts `nap`)."""
        if self._stopped is not None:
            return "stopped"
        sleeper = asyncio.ensure_future(self._sleep(seconds))
        stopper = asyncio.ensure_future(self._stop_event.wait())
        try:
            await asyncio.wait({sleeper, stopper}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for t in (sleeper, stopper):
                if not t.done():
                    t.cancel()
        return "stopped" if self._stopped is not None else "done"


def evaluate(c: Condition, robot: Optional[RobotView]) -> bool:
    """Whether a condition holds now. Unknown readings are False, never compared (run.ts:70)."""
    if robot is None:
        return False
    if c.kind == "batteryBelow":
        # None means unknown, not empty; `None < x` must never be reached.
        return robot.battery_percent is not None and c.pct is not None and robot.battery_percent < c.pct
    if c.kind == "fallen":
        return robot.posture == "fallen"
    if c.kind == "standing":
        return robot.posture != "fallen" and robot.abstract_state in STANDING_STATES
    if c.kind == "avoidanceOn":
        return robot.obstacle_avoidance is True
    return False  # "missing"


def guard_failure(robot: Optional[RobotView], owns_control: bool, estop_active: bool) -> Optional[str]:
    """The reason a command must not be sent right now, or None (run.ts:89).

    Posture "unknown" is not "fallen". The latch is checked next to the state
    because the bridge sets it before the state poll catches up.
    """
    if robot is None or not robot.sdk_connected:
        return "unreachable"
    if estop_active or robot.abstract_state == "E_STOP":
        return "estop"
    if robot.abstract_state == "FAULT":
        return "fault"
    if robot.posture == "fallen":
        return "fallen"
    if not owns_control:
        return "controlLost"
    return None


@dataclass
class _Halt:
    result: Literal["failed", "aborted"]
    reason: str


async def run_program(steps: List[ProgramStep], fx: RunnerEffects, gate: RunGate) -> RunOutcome:
    commands_sent = 0
    steps_run = 0

    def note(s, result: LogResult, reason: Optional[str] = None) -> None:
        fx.log(RunLogEntry(block_id=s.blockId, label=s.label, result=result, reason=reason))

    def halt(s, result, reason: str, log_as: LogResult) -> _Halt:
        note(s, log_as, reason)
        return _Halt(result, reason)

    def stop_halt(s) -> Optional[_Halt]:
        """A halt for the gate's stop, if it has fired. The gate chooses reason and result."""
        stopped = gate.stopped
        if stopped is None:
            return None
        reason, result = stopped
        return halt(s, result, reason, "skipped")

    def over_budget() -> bool:
        nonlocal steps_run
        steps_run += 1
        return steps_run > LIMITS.max_steps_per_run

    async def run_list(lst: List[ProgramStep]) -> Optional[_Halt]:
        for step in lst:
            h = await run_step(step)
            if h:
                return h
        return None

    async def run_step(step: ProgramStep) -> Optional[_Halt]:
        nonlocal commands_sent
        # run.ts checks stop through yieldOften on every step; so do we.
        h = stop_halt(step)
        if h:
            return h
        if over_budget():
            return halt(step, "failed", "stepLimit", "skipped")
        fx.highlight(step.blockId)

        if step.kind == "command":
            guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
            if guard:
                return halt(step, "aborted", guard, "skipped")
            if commands_sent >= LIMITS.max_commands_per_run:
                return halt(step, "failed", "commandLimit", "skipped")
            note(step, "started")
            if step.type == "SPEAK" and step.speech is not None and not step.params.get("clip_id"):
                # The cloud should have resolved the clip; nothing to send without it.
                return halt(step, "failed", "commandFailed", "failed")
            commands_sent += 1
            try:
                r = await fx.send(step)
            except Exception:
                # A send that raised leaves us not knowing whether the robot got it (run.ts:203).
                r = SendResult("unknown")
            if r.outcome == "completed":
                # A completed take-photo step carries the snapshot it stored.
                fx.log(RunLogEntry(step.blockId, step.label, "done", snapshot_id=r.snapshot_id))
                return None
            # run.ts:214 — the bridge reports a motion cut short by E-Stop as a plain failure.
            if r.outcome == "failed" and (fx.estop_active() or fx.robot().abstract_state == "E_STOP"):
                return halt(step, "aborted", "estop", "failed")
            if r.outcome == "failed":
                return halt(step, "failed", "commandFailed", "failed")
            if r.outcome == "cancelled":
                return halt(step, "aborted", "commandCancelled", "cancelled")
            return halt(step, "failed", "noAnswer", "unknown")

        if step.kind == "wait":
            note(step, "started")
            if await gate.sleep(step.seconds) == "stopped":
                return stop_halt(step)
            note(step, "done")
            return None

        if step.kind == "waitUntil":
            if step.condition.kind == "missing":
                return halt(step, "failed", "conditionMissing", "failed")
            note(step, "started")
            t0 = gate.now()
            while not evaluate(step.condition, fx.robot()):
                if gate.now() - t0 >= LIMITS.wait_until_seconds:
                    return halt(step, "failed", "waitUntilTimeout", "failed")
                if await gate.sleep(POLL_S) == "stopped":
                    return stop_halt(step)
            note(step, "done")
            return None

        if step.kind == "if":
            if step.condition.kind == "missing":
                return halt(step, "failed", "conditionMissing", "failed")
            note(step, "started")
            h = await run_list(step.then if evaluate(step.condition, fx.robot()) else step.else_)
            if h:
                return h
            note(step, "done")
            return None

        if step.kind == "repeat":
            note(step, "started")
            for _ in range(min(step.times, LIMITS.max_repeat)):
                h = stop_halt(step)
                if h:
                    return h
                if over_budget():
                    return halt(step, "failed", "stepLimit", "failed")
                h = await run_list(step.body)
                if h:
                    return h
            note(step, "done")
            return None

        # repeatUntil
        if step.condition.kind == "missing":
            return halt(step, "failed", "conditionMissing", "failed")
        note(step, "started")
        n = 0
        while not evaluate(step.condition, fx.robot()):
            if n >= LIMITS.max_repeat_until:
                return halt(step, "failed", "repeatUntilLimit", "failed")
            h = stop_halt(step)
            if h:
                return h
            if over_budget():
                return halt(step, "failed", "stepLimit", "failed")
            h = await run_list(step.body)
            if h:
                return h
            n += 1
        note(step, "done")
        return None

    try:
        h = await run_list(steps)
        if h:
            return RunOutcome(h.result, h.reason, commands_sent)
        return RunOutcome("completed", None, commands_sent)
    finally:
        fx.highlight(None)
