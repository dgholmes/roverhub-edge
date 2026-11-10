"""The lifecycle of one block-program mission run on the bridge (spec §6).

Why this exists: an autonomous mission cannot depend on a browser tab staying
open, and the bridge is the sole safety authority, so the run itself lives here.
`program_runner.run_program` decides which step runs next and when a run must
halt; this module owns everything around it:

- §6.1 starting: refuse what must be refused (`MissionRejected`), warm the robot
  up, claim control as `mission:<run_id>`, publish `run_started`, spawn the run.
  The running-time cap is a watchdog on `RunGate.active_seconds()`, which
  excludes paused time.
- §6.2 running: every command step goes back through the host
  (`ExecutorHost.run_step`, which Task 8 wires to `CommandSender`), so each one
  gets a console command's safety checks. Every runner log entry becomes a
  `step_*` run event, reported through `RunReporter`.
- §6.3 take control → pause (`pause_for_operator`).
- §6.4 release → resume with redo (`resume_after_release`), and only when the
  operator who paused the run asks for it (final review C2): any other release
  hands control back and leaves the run paused, for idle power-down to end.
- §6.5 how a run ends: `stop()` → aborted/stopped, the cap → failed/timeLimit,
  `abort()` for E-Stop and idle power-down, otherwise whatever the runner says.
- Battery (operator ruling 2026-10-30): a run whose reading falls below
  SAFETY_MIN_BATTERY_PCT ends aborted/lowBattery, and one whose reading goes
  missing ends aborted/batteryUnknown (review ruling: a run nobody can watch
  the battery of must not go on). Checked before every command step and, by a
  watch task, every `BATTERY_POLL_S` (so waits and long steps too). A running
  run is cut and the robot laid down in its type's safe-stop state (`ready`)
  through `ExecutorHost.lie_down`, then control is released; while that runs
  `lying_down` is True and command_sender refuses TAKE_CONTROL. A paused run's
  robot belongs to the operator and is not moved. Nothing is laid down under
  the E-Stop latch. With the threshold at 0 none of this happens.
- A robot that stops answering, and a fall (2026-11-10 audit): a run whose
  picture of the robot is older than `UNREACHABLE_AFTER_S` ends
  aborted/unreachable, and one whose robot reads `fallen` ends aborted/fallen
  -- the runner guard's own reasons, which it gives only before a command
  step; these end the run mid-step and mid-wait too. One watch every
  `BATTERY_POLL_S`, whatever the battery setting, checks in this order:
  unreachable (a frozen picture's posture and battery mean nothing), fallen,
  battery; the same check runs before every command step. For the first two
  a running run's motion is cut (as stop() cuts it) and nothing is laid down;
  a paused run's robot is the operator's, and only the run ends. "unknown"
  is not fallen.

What it never does: send `passive`, or take control from a person. A resume
that finds the robot in `passive` ends the run instead (§6.4), and a resume that
finds someone else holding control stays paused.

⚠️ Not thread-safe, like RunGate: call every method on the event loop's thread.
"""
from __future__ import annotations

import asyncio
import logging
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import (
    TYPE_CHECKING, Awaitable, Callable, Dict, List, Literal, Optional, Protocol, Set, Tuple, Union,
)

from nav_supervisor import STATE_STALE_S
from program_runner import (
    RobotView,
    RunGate,
    RunLogEntry,
    SendResult,
    StepOutcome,
    guard_failure,
    run_program,
)
from run_reporter import RunReporter
from shared.schemas.bridge_status import ActiveRun
from shared.schemas.commands import MISSION_OWNER_PREFIX, Command
from shared.schemas.missions import CommandStep, ProgramStep, WaitStep, WaitUntilStep
from shared.schemas.robot_capabilities import capabilities_for

if TYPE_CHECKING:
    # Type-only: command_sender imports this module to hand START_MISSION to the
    # executor, so a runtime import back would be a cycle.
    from command_sender import CommandSender
    from safety_manager import SafetyManager

logger = logging.getLogger("robot_bridge.mission_executor")

# run.ts LIE_DOWN_STATES: a completed SET_STATE to one of these leaves the robot
# down, and a resume must not stand it back up.
LIE_DOWN_STATES = frozenset({"ready", "stand_down"})

# How often the time-cap watchdog looks at the gate.
WATCHDOG_TICK_S = 1.0

# How often a running (or paused) run's battery is looked at, besides before
# every command step. program_runner.POLL_S, the passive check's cadence.
BATTERY_POLL_S = 0.5

# How long a running mission goes on without an answer from the robot
# (RobotView.state_age_s) before it ends `unreachable`. One failed poll blocks
# ~3 s (get_state() on a robot that does not answer); two in a row is not a
# blip. Longer than nav's STATE_STALE_S on purpose: nav drives continuously
# over /joy, while a run's steps each go through the gate, which asks the
# robot itself.
UNREACHABLE_AFTER_S = 5.0

_LOG_TO_EVENT = {
    "started": "step_started",
    "done": "step_done",
    "failed": "step_failed",
    "unknown": "step_failed",
    "skipped": "step_skipped",
    # A step interrupted by a pause (to be redone), or cut short as the run
    # halted. It did not fail; it did not finish.
    "cancelled": "step_skipped",
}


class MissionRejected(Exception):
    """A START_MISSION the executor refuses (§6.6). `code` is a REJECTED_* code:
    REJECTED_RUN_ACTIVE, REJECTED_CONTROL_HELD, REJECTED_ROBOT_FALLEN,
    REJECTED_ROBOT_FAULT, REJECTED_ROBOT_STATE_STALE, REJECTED_ESTOP,
    REJECTED_NO_STEPS, and
    REJECTED_STOPPED (a Stop or abort arrived while the start was warming up)."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code = code
        self.message = message


class ExecutorHost(Protocol):
    """What the executor needs from the bridge. Task 8's BridgeExecutorHost
    implements it over CommandSender and SafetyManager."""

    async def run_step(self, type: str, params: dict, label: str, initiated_by: str) -> SendResult: ...

    async def warm_up(self) -> None:
        """The stand-and-walk chain for the robot's type (TAKE_CONTROL's)."""
        ...

    def acquire_control(self, owner: str) -> None: ...

    def release_control(self) -> None: ...

    def control_owner(self) -> Optional[str]: ...

    async def stop_motion(self, reason: str) -> None: ...

    async def lie_down(self, reason: str) -> None:
        """Cut the mission's motion and lie the robot down in its type's
        safe-stop state (`ready`). Never `passive`, and nothing at all under the
        E-Stop latch: E-Stop always wins."""
        ...

    def robot(self) -> RobotView: ...

    def estop_active(self) -> bool: ...


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class _PendingStart:
    """A start that is still in its warm-up, before it holds control.

    Stop, abort and a take-over that land in that window are recorded here and
    honoured once the warm-up returns: the start is refused rather than going
    on to claim control (§6.3: never take control from a person).
    """

    run_id: str
    stop_reason: Optional[str] = None
    taken_over: bool = False


@dataclass
class _Run:
    run_id: str
    owner: str
    gate: RunGate
    reporter: RunReporter
    flush_stop: asyncio.Event
    active: ActiveRun
    task: Optional[asyncio.Task] = None
    watchdog: Optional[asyncio.Task] = None
    resume_task: Optional[asyncio.Task] = None
    # Unreachable, fallen and battery (see _watch_problem).
    watch: Optional[asyncio.Task] = None
    # The low-battery lie-down, once started. The run's task awaits it before
    # releasing control, so the robot is down before anyone else can have it.
    lie_down: Optional[asyncio.Future] = None
    # run.ts `liedDown`: the program's last completed SET_STATE put the robot down.
    program_lay_down: bool = False
    # The step that has started and not yet finished: what a pause interrupts.
    in_flight: Optional[Tuple[str, str]] = None  # (block_id, label)
    # The operator whose take-over paused the run: the only one whose release
    # may resume it (final review C2).
    paused_by: Optional[str] = None
    background: Set[asyncio.Task] = field(default_factory=set)


class _Effects:
    """RunnerEffects for one run: program_runner's view of the bridge."""

    def __init__(self, ex: "MissionExecutor", run: _Run) -> None:
        self._ex = ex
        self._run = run

    async def send(self, step: CommandStep) -> SendResult:
        ex, run = self._ex, self._run
        problem = ex._watch_problem()
        if problem is not None:
            # Before every step, whatever it is: a stand or a gait change is
            # still allowed at the gate below the threshold (an operator's
            # drive home), but a run must not go on -- nor on a picture of the
            # robot nobody has refreshed. Ending the gate first makes the
            # runner read this "cancelled" as the stop's own reason.
            await ex._end_for(run, problem)
            return SendResult("cancelled")
        if step.type == "SPEAK" and step.speech is not None and not step.speech.untilDone:
            # Speak without waiting: the program moves on while the clip plays.
            task = asyncio.create_task(ex._background_step(run, step))
            run.background.add(task)
            task.add_done_callback(run.background.discard)
            # Give it one turn of the loop so it is usually sent before the next
            # step. Not a guarantee: it only runs up to its first await.
            await asyncio.sleep(0)
            return SendResult("completed")
        result = await ex._host.run_step(step.type, dict(step.params), step.label, run.owner)
        if result.outcome == "completed" and step.type == "SET_STATE":
            run.program_lay_down = str(step.params.get("state")) in LIE_DOWN_STATES
        return result

    def robot(self) -> RobotView:
        return self._ex._host.robot()

    def owns_control(self) -> bool:
        return self._ex._host.control_owner() == self._run.owner

    def estop_active(self) -> bool:
        return self._ex._host.estop_active()

    def log(self, entry: RunLogEntry) -> None:
        run = self._run
        # Track the step in flight before reporting, so whatever reacts to the
        # event already sees the step as started, or as finished.
        if entry.result == "started":
            run.in_flight = (entry.block_id, entry.label)
        elif run.in_flight is not None and run.in_flight[0] == entry.block_id:
            run.in_flight = None
        run.reporter.emit(
            _LOG_TO_EVENT[entry.result],
            block_id=entry.block_id,
            message=entry.label,
            reason=entry.reason,
            snapshot_id=entry.snapshot_id,
        )
        if entry.result == "started":
            # A (re)started step is no longer the one waiting to be redone.
            self._ex._update(run, step_label=entry.label, block_id=entry.block_id, redo_step_label=None)

    def highlight(self, block_id: Optional[str]) -> None:
        if block_id is not None:
            self._ex._update(self._run, block_id=block_id)

    def on_redo(self, step: Union[CommandStep, WaitStep, WaitUntilStep]) -> None:
        self._ex._update(self._run, redo_step_label=step.label)


class MissionExecutor:
    def __init__(
        self,
        host: ExecutorHost,
        reporter_factory: Callable[[str], RunReporter],
        on_change: Callable[[], None],
        clock: Callable[[], float] = time.monotonic,
        clock_iso: Callable[[], str] = _utc_now_iso,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
        min_battery_pct: float = 0.0,
    ) -> None:
        self._host = host
        # SAFETY_MIN_BATTERY_PCT. 0 (the default) never ends a run for battery,
        # as 0 turns off the safety gate's battery tiers too.
        self._min_battery_pct = min_battery_pct
        self._reporter_factory = reporter_factory
        self._on_change = on_change
        self._clock = clock
        self._clock_iso = clock_iso
        self._sleep = sleep
        self._run: Optional[_Run] = None
        self._pending: Optional[_PendingStart] = None
        # A reporter keeps flushing after its run ends, until the cloud has every
        # event (run_ended included). Held here so the task is not collected.
        self._flush_tasks: Set[asyncio.Task] = set()
        self._last_task: Optional[asyncio.Task] = None

    # --- state ---------------------------------------------------------------
    @property
    def active_run(self) -> Optional[ActiveRun]:
        return self._run.active if self._run is not None else None

    @property
    def lying_down(self) -> bool:
        """The active run is laying the robot down for its battery. command_sender
        refuses TAKE_CONTROL until it settles (REJECTED_ROBOT_LYING_DOWN)."""
        run = self._run
        return run is not None and run.lie_down is not None and not run.lie_down.done()

    @property
    def executing(self) -> bool:
        """A run exists and is not paused. Feeds heartbeat's `mission_active`."""
        return self._run is not None and not self._run.gate.paused

    def step_may_dispatch(self, owner: str) -> bool:
        """Whether a step sent as `owner` (mission:<run_id>) may still reach
        the robot: its run is the active one, not paused and not stopped.

        command_sender asks this synchronously next to the safety approval and
        the motion-epoch capture (final review C1). It is sound because
        pause_for_operator(), stop() and the time-cap watchdog all flip the
        gate (pause / stop) BEFORE they cut motion: a step that passes this
        check captures the epoch before the cut, and is then cancelled by it.
        """
        run = self._run
        return (
            self._pending is None
            and run is not None
            and run.owner == owner
            and not run.gate.paused
            and run.gate.stopped is None
        )

    def _update(self, run: _Run, **fields) -> None:
        """Replace `run.active` with these fields changed; on_change() if anything did."""
        if all(getattr(run.active, k) == v for k, v in fields.items()):
            return
        # A copy, not a mutation: a caller holding the old ActiveRun keeps a
        # consistent snapshot.
        run.active = run.active.model_copy(update=fields)
        if run is self._run:
            self._on_change()

    # --- start ---------------------------------------------------------------
    async def start(self, run_id: str, steps: List[ProgramStep], max_duration_s: Optional[float]) -> None:
        if self._run is not None or self._pending is not None:
            raise MissionRejected("REJECTED_RUN_ACTIVE", "a mission run is already active on this robot")
        if not steps:
            raise MissionRejected("REJECTED_NO_STEPS", "the program has no steps for this robot")
        robot = self._host.robot()
        if self._host.estop_active() or (robot is not None and robot.abstract_state == "E_STOP"):
            raise MissionRejected("REJECTED_ESTOP", "the robot is in E-Stop")
        if robot is not None and (robot.state_age_s is None or not robot.state_age_s <= STATE_STALE_S):
            # Before FAULT: a frozen snapshot says nothing about it (2026-11-10 audit).
            raise MissionRejected(
                "REJECTED_ROBOT_STATE_STALE",
                "the bridge has had no answer from the robot recently, so its state is not known")
        if robot is not None and robot.abstract_state == "FAULT":
            raise MissionRejected("REJECTED_ROBOT_FAULT", "the robot is faulted")
        if robot is not None and robot.posture == "fallen":
            raise MissionRejected("REJECTED_ROBOT_FALLEN", "the robot has fallen")
        holder = self._host.control_owner()
        if holder is not None:
            # Never take control away from anyone implicitly (§6.6).
            raise MissionRejected("REJECTED_CONTROL_HELD", f"control is held by {holder}")

        owner = f"{MISSION_OWNER_PREFIX}{run_id}"
        # The warm-up awaits the robot, and stop(), abort() and a take-over can
        # all land meanwhile. They mark this pending start, which is checked
        # below, before control is claimed.
        pending = _PendingStart(run_id)
        self._pending = pending
        try:
            await self._host.warm_up()
        finally:
            self._pending = None
        if pending.stop_reason == "estop" or self._host.estop_active():
            raise MissionRejected("REJECTED_ESTOP", "E-Stop was pressed while the run was starting")
        if pending.stop_reason is not None:
            raise MissionRejected(
                "REJECTED_STOPPED", f"the run was stopped while starting ({pending.stop_reason})")
        holder = self._host.control_owner()
        if pending.taken_over or holder is not None:
            raise MissionRejected(
                "REJECTED_CONTROL_HELD", f"control was taken while the run was starting ({holder})")

        # Everything that can fail is made before control is claimed, so a
        # failure here leaves no mission holding the robot.
        reporter = self._reporter_factory(run_id)
        # The gate is made now because active_seconds() counts from construction.
        gate = RunGate(self._clock, sleep=self._sleep)
        run = _Run(
            run_id=run_id,
            owner=owner,
            gate=gate,
            reporter=reporter,
            flush_stop=asyncio.Event(),
            active=ActiveRun(run_id=run_id, status="running", started_at=self._clock_iso()),
        )
        flush = asyncio.create_task(reporter.flush_forever(run.flush_stop))
        self._flush_tasks.add(flush)
        flush.add_done_callback(self._flush_tasks.discard)

        self._host.acquire_control(owner)
        try:
            self._run = run
            reporter.emit("run_started")
            run.task = asyncio.create_task(self._execute(run, steps))
            self._last_task = run.task
            if max_duration_s is not None:
                run.watchdog = asyncio.create_task(self._watchdog(run, max_duration_s))
            run.watch = asyncio.create_task(self._watch(run))
        except BaseException:
            # Never leave the mission holding control with no run to give it back.
            if run.task is not None:
                run.task.cancel()
            if self._host.control_owner() == owner:
                self._host.release_control()
            self._run = None
            run.flush_stop.set()
            raise
        self._on_change()

    async def _execute(self, run: _Run, steps: List[ProgramStep]) -> None:
        result: str = "failed"
        reason: Optional[str] = None
        try:
            outcome = await run_program(steps, _Effects(self, run), run.gate)
            result, reason = outcome.result, outcome.reason
            if run.lie_down is not None:
                # Lie down, then release (in _finish): never hand back a robot
                # that is still on its way down.
                try:
                    await asyncio.shield(run.lie_down)
                except asyncio.CancelledError:
                    raise
                except Exception:
                    pass  # logged and reported by _end_for_low_battery
        except asyncio.CancelledError:
            # The bridge is shutting down mid-run.
            result, reason = "failed", "bridgeRestarted"
            raise
        except Exception as exc:
            logger.exception("mission run %s crashed", run.run_id)
            run.reporter.emit("alert", message=f"executor error: {exc}")
        finally:
            self._finish(run, result, reason)

    def _finish(self, run: _Run, result: str, reason: Optional[str]) -> None:
        for t in (run.watchdog, run.resume_task, run.watch):
            if t is not None and not t.done():
                t.cancel()
        run.reporter.emit("run_ended", result=result, reason=reason)
        # Only our own hold: if an operator took over (paused, then stopped),
        # the robot stays theirs.
        if self._host.control_owner() == run.owner:
            self._host.release_control()
        if self._run is run:
            self._run = None
        self._on_change()
        # Let the flush loop drain and stop. It is not awaited: with the cloud
        # down it keeps retrying until run_ended is delivered.
        run.flush_stop.set()

    async def _watchdog(self, run: _Run, max_duration_s: float) -> None:
        while run.gate.stopped is None:
            await self._sleep(WATCHDOG_TICK_S)
            if run.gate.stopped is not None:
                return
            if run.gate.active_seconds() > max_duration_s:
                # As stop(): a resume still warming up is the mission's motion
                # and is cut; while genuinely paused the operator is driving,
                # and that motion is theirs (final review M3). The cap counts
                # running time only, but a pause can land between two ticks
                # with the cap already passed.
                resume = run.resume_task
                resuming = resume is not None and not resume.done()
                paused = run.gate.paused
                if resuming:
                    resume.cancel()
                run.gate.stop("timeLimit", "failed")
                if resuming or not paused:
                    # Shielded: stopping the gate ends the run, and _finish
                    # cancels this watchdog task, possibly mid-stop.
                    await asyncio.shield(self._host.stop_motion("time limit"))
                return

    # --- low battery ---------------------------------------------------------
    def _battery_problem(self) -> Optional[str]:
        """The run-end reason the battery calls for, or None: `lowBattery`
        below SAFETY_MIN_BATTERY_PCT, `batteryUnknown` with no reading (the
        run started with one -- the gate refuses START_MISSION without -- so
        losing it means nobody can see the battery any more). No robot view at
        all is the guards' business (`unreachable`), not this one's."""
        if self._min_battery_pct <= 0:
            return None
        robot = self._host.robot()
        if robot is None:
            return None
        pct = robot.battery_percent
        if pct is None:
            return "batteryUnknown"
        if pct < self._min_battery_pct:
            return "lowBattery"
        return None

    async def _watch(self, run: _Run) -> None:
        while run.gate.stopped is None:
            await self._sleep(BATTERY_POLL_S)
            if run.gate.stopped is not None or self._run is not run:
                return
            problem = self._watch_problem()
            if problem is not None:
                await self._end_for(run, problem)
                return

    def _watch_problem(self) -> Optional[str]:
        """The run-end reason the robot's state calls for, or None, in this
        order: `unreachable`, `fallen`, then the battery's. No robot view at
        all is the guards' business, as for the battery."""
        robot = self._host.robot()
        if robot is not None:
            age = robot.state_age_s
            if age is None or not age <= UNREACHABLE_AFTER_S:  # NaN too
                return "unreachable"
            if robot.posture == "fallen":
                return "fallen"
        return self._battery_problem()

    async def _end_for(self, run: _Run, reason: str) -> None:
        if reason in ("lowBattery", "batteryUnknown"):
            await self._end_for_battery(run, reason)
        else:
            await self._end_cutting_motion(run, reason)

    async def _end_for_battery(self, run: _Run, reason: str) -> None:
        """End `run` aborted/`reason` (lowBattery or batteryUnknown; operator
        ruling 2026-10-30).

        Running: cut its motion and lie the robot down in the safe-stop state,
        then (in _finish) release control -- a run must not leave a robot
        standing with nobody in control. Paused: an operator is driving, so the
        robot is theirs and is not moved; only the run ends. As stop(), a
        resume still warming up is the mission's motion and counts as running.
        """
        if self._run is not run or run.gate.stopped is not None:
            return
        robot = self._host.robot()
        logger.warning("run %s: battery %s%% (threshold %s%%); ending it %s",
                       run.run_id, robot.battery_percent if robot else None,
                       self._min_battery_pct, reason)
        resume = run.resume_task
        resuming = resume is not None and not resume.done() and resume is not asyncio.current_task()
        paused = run.gate.paused
        if resuming:
            resume.cancel()
        # Stop first, synchronously with starting the lie-down below: the
        # runner wakes on the stop and its task then waits for run.lie_down.
        run.gate.stop(reason, "aborted")
        if not (resuming or not paused):
            return
        if self._host.estop_active():
            return  # E-Stop wins; it has already cut and stopped everything
        why = "low battery" if reason == "lowBattery" else "battery unknown"
        run.lie_down = asyncio.ensure_future(self._host.lie_down(why))
        try:
            # Shielded: _finish cancels the watch task this may run in.
            await asyncio.shield(run.lie_down)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            logger.exception("lie-down for %s on run %s failed", why, run.run_id)
            run.reporter.emit("alert", message=f"{why}: lying down failed: {exc}")

    # --- unreachable, or fallen -----------------------------------------------
    async def _end_cutting_motion(self, run: _Run, reason: str) -> None:
        """End `run` aborted/`reason` (unreachable or fallen). As stop() does
        with its own reason: a running run's motion (or a resume still warming
        up) is cut; while genuinely paused the operator is driving, and only
        the run ends. Nothing is laid down."""
        if self._run is not run or run.gate.stopped is not None:
            return
        logger.warning("run %s: ending it %s", run.run_id, reason)
        resume = run.resume_task
        resuming = resume is not None and not resume.done() and resume is not asyncio.current_task()
        paused = run.gate.paused
        if resuming:
            resume.cancel()
        run.gate.stop(reason, "aborted")
        if resuming or not paused:
            # Shielded: _finish cancels the watch task this runs in.
            await asyncio.shield(self._host.stop_motion(reason))

    # --- stop / abort --------------------------------------------------------
    async def stop(self, run_id: str) -> None:
        pending = self._pending
        if pending is not None and pending.run_id == run_id:
            if pending.stop_reason is None:
                pending.stop_reason = "stopped"
            # The start's stand-up is the mission's motion: cut it. The start is
            # then refused REJECTED_STOPPED once the warm-up returns. (A set_state
            # already in flight is untracked by cancel_motions and still lands;
            # what this cuts is anything the adapter does track.)
            await self._host.stop_motion("Stop mission")
            return
        run = self._run
        if run is None or run.run_id != run_id:
            return
        resume = run.resume_task
        resuming = resume is not None and not resume.done()
        paused = run.gate.paused
        if resuming:
            # The operator released and the resume is standing the robot back
            # up: that motion is the mission's, not the operator's, so it is cut
            # like any other mission motion. Cancel first, so the resume cannot
            # reclaim control or reopen the gate after the stop.
            resume.cancel()
        run.gate.stop("stopped")
        # While genuinely paused the operator is driving, and any motion is
        # theirs: there is no mission motion to cancel.
        if resuming or not paused:
            await self._host.stop_motion("Stop mission")

    def abort(self, reason: str, result: Literal["aborted", "failed"] = "aborted") -> None:
        """End the run with `reason`. Does not move the robot: the caller already has."""
        pending = self._pending
        if pending is not None and pending.stop_reason is None:
            pending.stop_reason = reason
        run = self._run
        if run is None:
            return
        resume = run.resume_task
        if resume is not None and not resume.done() and resume is not asyncio.current_task():
            resume.cancel()
        run.gate.stop(reason, result)

    # --- pause / resume ------------------------------------------------------
    async def pause_for_operator(self, operator: Optional[str] = None) -> None:
        """An operator (`operator`, TAKE_CONTROL's initiated_by) is taking
        control: pause the run and cut its in-flight step, to be redone. The
        operator is recorded; only their release may resume the run."""
        if self._pending is not None:
            # A take-over during the start's warm-up: the start is refused once
            # the warm-up returns, rather than claiming control from a person.
            self._pending.taken_over = True
            return
        run = self._run
        if run is None:
            return
        if run.resume_task is not None and not run.resume_task.done():
            # A take-over landed while a resume was still warming up: the run
            # never got going again, so it simply stays paused.
            run.resume_task.cancel()
            return
        if run.gate.paused:
            return
        # Pause BEFORE cancelling the motion: the runner then sees the cancelled
        # send as a pause and redoes the step, rather than failing the run.
        run.gate.pause()
        run.paused_by = operator
        # Name the step the pause interrupted (it will be redone), as it stood
        # when the pause landed. Between steps the next one is not known yet,
        # so block and message are left out.
        current = run.in_flight
        await self._host.stop_motion("operator took control")
        run.reporter.emit(
            "paused",
            block_id=current[0] if current else None,
            message=current[1] if current else None,
        )
        self._update(run, status="paused")

    def resume_after_release(self, released_by: Optional[str]) -> None:
        """Resume a paused run after its operator released control with
        `resume_run` (command_sender only calls this for that release).

        Only the operator who paused the run may resume it. Ruling 2026-10-29
        (final review C2): a release without the flag -- the console's 60 s
        deadman auto-release among them -- or from anyone else hands control
        back and leaves the run paused, and idle power-down then ends it
        aborted/poweredDown (§6.4). Without this, a deadman release resumed a
        mission on a robot nobody was watching any more.
        """
        run = self._run
        if run is None or not run.gate.paused or run.gate.stopped is not None:
            return
        if released_by is None or released_by != run.paused_by:
            logger.info("run %s stays paused: released by %r, paused by %r",
                        run.run_id, released_by, run.paused_by)
            return
        if run.resume_task is not None and not run.resume_task.done():
            return
        run.resume_task = asyncio.create_task(self._resume(run))

    async def _resume(self, run: _Run) -> None:
        # §6.4 step 1: ownership is not required here; the operator just released.
        robot = self._host.robot()
        # guard_failure reads `passive` as poweredDown: idle power-down, a
        # latched E-Stop or the handheld remote left it de-energised. Never
        # wake it from passive here; that is Release E-Stop's job alone.
        reason = guard_failure(robot, True, self._host.estop_active())
        if reason is not None:
            self.abort(reason)
            return
        holder = self._host.control_owner()
        if holder is not None and holder != run.owner:
            return  # someone else holds it; never take it from them
        # §6.4 step 2: restore the posture the program had.
        if not run.program_lay_down:
            try:
                await self._host.warm_up()
            except asyncio.CancelledError:
                raise
            except Exception:
                logger.exception("warm-up on resume of %s failed", run.run_id)
                self.abort("commandFailed", "failed")
                return
        if self._run is not run or run.gate.stopped is not None:
            return
        holder = self._host.control_owner()
        if holder is not None and holder != run.owner:
            return
        # Reclaim control BEFORE resuming the gate: the runner re-checks
        # owns_control() as soon as it wakes, and would end the run controlLost.
        self._host.acquire_control(run.owner)
        run.reporter.emit("resumed", block_id=run.active.block_id, message=run.active.redo_step_label)
        run.gate.resume()
        self._update(run, status="running")

    async def _background_step(self, run: _Run, step: CommandStep) -> None:
        """A SPEAK that does not wait: a failure is an alert, not the run's end."""
        try:
            r = await self._host.run_step(step.type, dict(step.params), step.label, run.owner)
            # After run_ended the run's record is closed, so a late alert is dropped.
            if r.outcome != "completed" and self._run is run:
                run.reporter.emit("alert", block_id=step.blockId, message=f"{step.label}: {r.outcome}")
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            logger.exception("background step %s raised", step.blockId)
            if self._run is run:
                run.reporter.emit("alert", block_id=step.blockId, message=f"{step.label}: {exc}")

    # --- bridge shutdown -----------------------------------------------------
    async def shutdown(self, timeout_s: float = 5.0) -> None:
        """The bridge is exiting (spec §6.7): end an active run, running or
        paused, as failed/bridgeRestarted, and stop every flush loop.

        Bounded by `timeout_s`, and never waits for the cloud: a flush loop
        retries until the cloud has run_ended, which with the link down is
        never, so the loops are cancelled rather than awaited. run_ended still
        goes out live on MQTT; whatever the HTTP queue held is lost with the
        process, and the backend reconciles by the changed boot id (§6.7).
        Does not move the robot.
        """
        pending = self._pending
        if pending is not None and pending.stop_reason is None:
            pending.stop_reason = "bridgeRestarted"
        run = self._run
        if run is not None:
            resume = run.resume_task
            if resume is not None and not resume.done():
                resume.cancel()
            # Stop the gate first, so however the runner wakes (a paused run,
            # a send that swallows the cancellation) it ends with this reason.
            run.gate.stop("bridgeRestarted", "failed")
            task = run.task
            if task is not None and not task.done():
                task.cancel()
                await asyncio.wait({task}, timeout=timeout_s)
        for flush in list(self._flush_tasks):
            flush.cancel()

    # --- tests ---------------------------------------------------------------
    async def wait_idle(self) -> None:
        """Await the current (or last) run task. Not the reporter's drain."""
        task = self._run.task if self._run is not None else self._last_task
        if task is not None:
            await asyncio.wait({task})


# How a step command's final stage reads to the runner. `timed_out` is
# "unknown", not "failed": the bridge stopped waiting, but the motion may still
# be running (command_sender's timeout bounds the command, not the robot), and
# run.ts halts on an unknown answer as `noAnswer` rather than `commandFailed`.
_STAGE_OUTCOME: Dict[str, StepOutcome] = {
    "execution_completed": "completed",
    "execution_failed": "failed",
    "cancelled": "cancelled",
    "timed_out": "unknown",
}


def _ignore_ack(command: Command) -> None:
    """Internal steps publish no acks. The run's own events (step_started,
    step_done, ...) already say what each step did, and a stream of mission
    commands on the ack topic would land in every operator's Logs panel as if
    someone at a console had sent them."""


class BridgeExecutorHost(ExecutorHost):
    """ExecutorHost over the bridge's real command path (spec §6.2).

    Every step goes through `CommandSender.handle_command` as
    `initiated_by=mission:<run_id>`, so it meets the same safety gate as a
    console command (E-Stop latch, owner check, passive lock, battery, state
    validation) and every motion stays cancellable by cancel_motions().

    CommandSender and SafetyManager are duck-typed at runtime: command_sender
    imports this module, so importing it back would be a cycle.
    """

    def __init__(
        self,
        sender: "CommandSender",
        safety: "SafetyManager",
        robot_view: Callable[[], RobotView],
        adapter,
        robot_id: str = "",
    ) -> None:
        self._sender = sender
        self._safety = safety
        self._robot_view = robot_view
        self._adapter = adapter
        # Stamped on each step's Command (a required field). The steps never
        # leave the bridge, so this is for logs and parity only.
        self._robot_id = robot_id

    async def run_step(self, type: str, params: dict, label: str, initiated_by: str) -> SendResult:
        command = Command(
            command_id=f"{initiated_by}-{uuid.uuid4().hex[:8]}",
            robot_id=self._robot_id,
            type=type,
            label=label,
            params=params,
            initiated_by=initiated_by,
        )
        await self._sender.handle_command(command, on_ack=_ignore_ack)
        outcome = _STAGE_OUTCOME.get(command.current_stage, "failed")
        if outcome != "completed":
            # The runner records only the outcome; keep the reason (a REJECTED_*
            # code, or the SDK's error) somewhere a person can find it.
            logger.warning("mission step %s (%s) ended %s: %s",
                           command.command_id, type, command.current_stage, command.failure_reason)
        snapshot_id = (command.result or {}).get("snapshot_id")
        return SendResult(outcome, snapshot_id)

    async def warm_up(self) -> None:
        # As handle_command does: a robot type that cannot be read falls back to
        # the capability table's default rather than failing the warm-up.
        try:
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            robot_type = None
        await self._sender.warm_up(robot_type)

    def acquire_control(self, owner: str) -> None:
        self._safety.acquire_control(owner)

    def release_control(self) -> None:
        self._safety.release_control()

    def control_owner(self) -> Optional[str]:
        return self._safety.control_owner

    async def stop_motion(self, reason: str) -> None:
        await self._sender.stop_all_motion(reason)

    async def lie_down(self, reason: str) -> None:
        # As idle power-down does, straight to the adapter: the run's gate is
        # already stopped, so a step through handle_command would be refused
        # (step_may_dispatch), and this is the bridge's own decision, not a
        # program's. The latch is re-read before each robot call, so an E-Stop
        # that lands meanwhile is never followed by a `ready`. (A set_state
        # already in flight still lands; ESTOP's `emergency` follows it.)
        if self._safety.estop_active:
            return
        await self._sender.stop_all_motion(reason)
        try:
            sdk_state = await self._adapter.get_sdk_state()
        except Exception:
            sdk_state = None
        if sdk_state == "passive":
            # Never try to bring a robot out of `passive`: that is Release
            # E-Stop's job alone. Any other reading gets the safe-stop target,
            # `ready` and `stand_down` included: a resume's warm-up can be
            # passing through `ready` when this reads the state (review
            # 2026-10-30), and re-sending the target to a robot already there
            # moves nothing.
            return
        try:
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            robot_type = None
        if self._safety.estop_active:
            return
        await self._adapter.set_state(capabilities_for(robot_type).safe_stop_state)

    def robot(self) -> RobotView:
        return self._robot_view()

    def estop_active(self) -> bool:
        return self._safety.estop_active
