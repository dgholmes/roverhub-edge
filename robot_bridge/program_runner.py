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
- The `poweredDown` inference from PASSIVE (run.ts:122-141) is kept, in a
  narrower form: `guard_failure` reads `sdk_state == "passive"` as
  `poweredDown`, so a robot put into `passive` by something other than the
  bridge (the handheld remote's E-Stop, the robot's own protective passive)
  ends the run aborted/poweredDown (final review I1, ruling 2026-10-29). Only
  `passive`: `ready` and `stand_down` are postures a program may choose. The
  bridge's own idle power-down is handled by the executor, as before.
- Waits are not blind to `passive`: `wait` and `waitUntil` check for it at
  least every `POLL_S` (`passive_seen`), so a robot stopped by the remote and
  recovered before the wait ends is not moved by the next step. Only that: the
  rest of the guard is still checked before each command, as in run.ts, so a
  `waitUntil fallen` can still see the robot fall.
- No `yieldOften` (run.ts:175). asyncio has no frozen UI to keep clickable. The
  step budget still bounds a run.
- `guard_failure` also consults the bridge's E-Stop latch, which is set before the
  state poll notices.
- Waits go through `RunGate.sleep`, which wakes the moment the gate is stopped
  or paused, rather than through an AbortSignal.
- Pause and redo-on-resume (spec §6.3-6.4) have no run.ts counterpart: the
  browser runner could only stop. A step interrupted by a pause is redone in
  full after resume; a step that completed as the pause landed is not.

`CommandStep.quadOnly` is deliberately ignored here, as it is in run.ts: the
compiler already picked the quad or wheel step list for the robot's type.
"""
from __future__ import annotations

import asyncio
import logging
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
    Union,
)

from shared.schemas.missions import CommandStep, Condition, ProgramStep, WaitStep, WaitUntilStep
from state_machine import PASSIVE_SDK_STATES

logger = logging.getLogger("robot_bridge.program_runner")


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
    # Seconds since the telemetry loop last had an answer from the robot, or
    # None if it never has. The gRPC fields above are a frozen picture once it
    # grows: START_MISSION is refused past nav_supervisor.STATE_STALE_S, and a
    # run ends `unreachable` past mission_executor.UNREACHABLE_AFTER_S. No
    # default, so every builder has to say.
    state_age_s: Optional[float]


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

    def on_redo(self, step: Union[CommandStep, WaitStep, WaitUntilStep]) -> None:
        """The step was interrupted by a pause and will be redone on resume.

        Called once per interruption, so the executor can publish the step it
        will redo (`redo_step_label`).
        """
        ...


class RunGate:
    """Owns stop and pause for one run.

    The clock and the sleep primitive are both injectable so a test can drive time
    without waiting. The first `stop()` wins; later ones are ignored, so a stop for
    one reason cannot be rewritten into another.

    Pause (spec §6.3-6.4): an operator taking control calls `pause()`, releasing it
    calls `resume()`. Every `pause()` from running bumps `pause_epoch`, which is how
    the runner tells that a step's send overlapped an interruption even when the
    pause and the resume both landed while it was in flight. A stop always wins
    over a pause: `wait_resumed()` and `sleep()` wake on it.

    Resume ordering: whoever calls `resume()` must already have reclaimed
    control and warmed the robot up, because the runner re-checks the guards,
    `owns_control()` included, as soon as it wakes.

    `active_seconds()` is time since the gate was made, minus time spent paused,
    on the injected clock. It is what a run's time cap counts.

    ⚠️ Not thread-safe. Every method must be called on the event loop's thread; a
    caller on another thread (paho's, say) must go through
    `loop.call_soon_threadsafe`.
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
        self._started_at = clock()
        self._paused = False
        self._pause_epoch = 0
        self._paused_since: Optional[float] = None
        self._paused_total = 0.0
        self._pause_event = asyncio.Event()  # set while paused
        self._resume_event = asyncio.Event()  # set while not paused
        self._resume_event.set()

    def now(self) -> float:
        return self._clock()

    def stop(self, reason: str, result: Literal["aborted", "failed"] = "aborted") -> None:
        if self._stopped is None:
            self._stopped = (reason, result)
        self._stop_event.set()

    @property
    def stopped(self) -> Optional[Tuple[str, str]]:
        return self._stopped

    def pause(self) -> None:
        """Pause the run. A pause while already paused is the same interruption."""
        if self._paused:
            return
        self._paused = True
        self._pause_epoch += 1
        self._paused_since = self._clock()
        self._resume_event.clear()
        self._pause_event.set()

    def resume(self) -> None:
        """Let a paused run carry on.

        ⚠️ The caller must reclaim control (and run the warm-up) *before* calling
        this: the runner re-checks `guard_failure`, `owns_control()` included,
        before a redo and before the next step, so resuming first ends the run
        as `controlLost`.
        """
        if not self._paused:
            return
        if self._paused_since is not None:
            self._paused_total += self._clock() - self._paused_since
        self._paused_since = None
        self._paused = False
        self._pause_event.clear()
        self._resume_event.set()

    @property
    def paused(self) -> bool:
        return self._paused

    @property
    def pause_epoch(self) -> int:
        return self._pause_epoch

    def active_seconds(self) -> float:
        """Run time so far, excluding time spent paused."""
        now = self._clock()
        paused = self._paused_total
        if self._paused_since is not None:
            paused += now - self._paused_since
        return now - self._started_at - paused

    async def wait_resumed(self) -> bool:
        """Return once not paused: True to carry on, False if the run was stopped."""
        # Loop: a resume() and a fresh pause() can both land before this waiter
        # runs, and returning then would send a step during the new take-over.
        while self._paused:
            if self._stopped is not None:
                return False
            await self._race(self._resume_event.wait())
        return self._stopped is None

    async def sleep(self, seconds: float) -> Literal["done", "paused", "stopped"]:
        """Sleep, waking at once if the gate is stopped (run.ts `nap`) or paused.

        "paused" means a pause happened during the sleep, even if a resume
        followed it before this returned: the wait was interrupted either way.
        """
        if self._stopped is not None:
            return "stopped"
        if self._paused:
            return "paused"
        epoch = self._pause_epoch
        await self._race(self._sleep(seconds), self._pause_event.wait())
        if self._stopped is not None:
            return "stopped"
        return "paused" if self._pause_epoch != epoch else "done"

    async def _race(self, *aws: Awaitable) -> None:
        """Await the first of `aws` or the stop event, cancelling the rest."""
        tasks = [asyncio.ensure_future(a) for a in aws]
        tasks.append(asyncio.ensure_future(self._stop_event.wait()))
        try:
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for t in tasks:
                if not t.done():
                    t.cancel()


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
        # A run reads AUTO_MISSION whatever its posture, so the abstract state
        # alone no longer says "upright": a robot lying in `ready` mid-run is
        # not standing.
        return (
            robot.posture != "fallen"
            and robot.abstract_state in STANDING_STATES
            and robot.sdk_state not in PASSIVE_SDK_STATES
        )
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
    if robot.sdk_state == "passive":
        # The robot's own E-Stop state. The bridge never sends it during a run
        # (ESTOP sets the latch first, and is named above), so this is the
        # handheld remote or the robot itself. Never `ready` / `stand_down`.
        return "poweredDown"
    if not owns_control:
        return "controlLost"
    return None


def passive_seen(robot: Optional[RobotView]) -> bool:
    """The robot reports `passive`, its own E-Stop state (see guard_failure)."""
    return robot is not None and robot.sdk_state == "passive"


def _estop_seen(fx: RunnerEffects) -> bool:
    """The latch, or the robot's state, says E-Stop. No robot view means only the latch counts."""
    if fx.estop_active():
        return True
    robot = fx.robot()
    return robot is not None and robot.abstract_state == "E_STOP"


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

    async def guarded_sleep(seconds: float) -> Tuple[str, Optional[str]]:
        """gate.sleep(seconds) in slices of at most POLL_S, checking for
        `passive` after each one (final review I1). Returns (gate.sleep's
        answer, None), or ("guard", "poweredDown") once the robot is in it."""
        if seconds <= 0:
            return await gate.sleep(seconds), None
        deadline = gate.now() + seconds
        while True:
            remaining = deadline - gate.now()
            if remaining <= 0:
                return "done", None
            slept = await gate.sleep(min(remaining, POLL_S))
            if slept != "done":
                return slept, None
            if passive_seen(fx.robot()):
                return "guard", "poweredDown"

    async def run_list(lst: List[ProgramStep]) -> Optional[_Halt]:
        for step in lst:
            h = await run_step(step)
            if h:
                return h
        return None

    async def run_step(step: ProgramStep) -> Optional[_Halt]:
        nonlocal commands_sent
        # run.ts checks stop through yieldOften on every step; so do we. A pause that
        # landed between steps holds here, and nothing is redone (spec §6.3).
        if not await gate.wait_resumed():
            return stop_halt(step)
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
            # A redo is not a new command: only the first send counts against the
            # budget, so a take-over can never exhaust it.
            commands_sent += 1
            while True:
                epoch = gate.pause_epoch
                try:
                    r = await fx.send(step)
                except Exception:
                    # A send that raised leaves us not knowing whether the robot got it
                    # (run.ts:203). Faithful to run.ts, but an executor bug must not
                    # hide as a plain noAnswer, so it goes to the log.
                    logger.exception("send for step %s raised; treating it as no answer", step.blockId)
                    r = SendResult("unknown")
                if r.outcome == "completed":
                    # A completed take-photo step carries the snapshot it stored. A
                    # step that finished as a pause landed is done, not redone.
                    fx.log(RunLogEntry(step.blockId, step.label, "done", snapshot_id=r.snapshot_id))
                    return None
                log_as: LogResult = r.outcome
                if _estop_seen(fx):
                    # run.ts:214 — the bridge reports a motion cut short by E-Stop as a
                    # plain failure. Checked for every outcome and before redo: an
                    # E-Stop is never redone.
                    return halt(step, "aborted", "estop", log_as)
                if gate.stopped is not None:
                    # Stopped during the send (spec §6.5): the run ends with the
                    # stop's own reason, not commandCancelled, and announces no redo.
                    reason, result = gate.stopped
                    return halt(step, result, reason, log_as)
                if gate.pause_epoch == epoch:
                    break
                # A take-over interrupted this step (spec §6.4): redo it in full.
                note(step, "cancelled")
                fx.on_redo(step)
                if not await gate.wait_resumed():
                    return stop_halt(step)
                guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
                if guard:
                    return halt(step, "aborted", guard, "skipped")
                note(step, "started")
            if r.outcome == "failed":
                return halt(step, "failed", "commandFailed", "failed")
            if r.outcome == "cancelled":
                return halt(step, "aborted", "commandCancelled", "cancelled")
            return halt(step, "failed", "noAnswer", "unknown")

        if step.kind == "wait":
            note(step, "started")
            while True:
                slept, guard = await guarded_sleep(step.seconds)
                if slept == "guard":
                    return halt(step, "aborted", guard, "cancelled")
                if slept == "stopped":
                    return stop_halt(step)
                if slept == "done":
                    break
                # Paused: the wait restarts with its full duration on resume.
                note(step, "cancelled")
                fx.on_redo(step)
                if not await gate.wait_resumed():
                    return stop_halt(step)
                note(step, "started")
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
                slept, guard = await guarded_sleep(POLL_S)
                if slept == "guard":
                    return halt(step, "aborted", guard, "cancelled")
                if slept == "stopped":
                    return stop_halt(step)
                if slept == "paused":
                    # The 120 s limit restarts after resume; paused time never counts.
                    note(step, "cancelled")
                    fx.on_redo(step)
                    if not await gate.wait_resumed():
                        return stop_halt(step)
                    note(step, "started")
                    t0 = gate.now()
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
