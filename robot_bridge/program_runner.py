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
  Since 2026-11-26 an E-Stop pauses the run too (the executor's
  pause_for_estop, before the motion is cut), so a moved pause epoch is
  checked before the E-Stop latch: the step waits for Resume and is redone.
  An E-Stop the run was not paused for (the epoch did not move) still ends
  it `estop`, and so does one during a Stairs step, whose loop keeps the
  latch check first.
- `navigate` (route missions, 0.0.16) has no run.ts counterpart either: the
  backend compiles routes, never the browser. A leg is walked through
  `RunnerEffects.navigate`, which answers `LegResult(outcome, reason,
  position)`. What a failed leg does next is `leg_disposition(reason)`, a pure
  table (`LEG_DISPOSITION`): retry it (waiting `retryWaitS` x attempt), pause
  the run as blocked (`RunnerEffects.block`) and redo the leg once someone
  resumes it, or end the run. Unknown reasons pause -- never retry forever,
  never read as arrived. A leg the pre-walk check refused
  (REJECTED_NOT_LOCALISED) first waits, standing, for the lidar to confirm
  or correct the position (`RunnerEffects.wait_localised`, up to
  LOCALISE_WAIT_S), then retries; see LOCALISE_WAIT_S.
- `stairs` (0.0.21) has no run.ts counterpart: a Stairs step is one attempt
  through `RunnerEffects.stairs` (stairs_step.run_stairs on the bridge), which
  answers `StairsOutcome(outcome, reason)`. A take-over redoes it whole after
  resume (which re-reads the legs); a refusal or failure ends the run with
  `stairs_step.stairs_run_end(reason)`, the step's own reason in its log.
  A step that stops on a landing mid-staircase answers "paused" with a
  `StairsResume` (stairs_step RESUME ON A LANDING): the run pauses as blocked
  (unless a take-over already paused it) and, once resumed, the step is
  called again with that resume and goes on at the flight it stopped before.
- An unknown step kind is never guessed at: `run_step` raises
  `UnknownStepKind`, and START_MISSION refuses a program whose kinds are not
  all in `STEP_KINDS` before anything moves.

`CommandStep.quadOnly` is deliberately ignored here, as it is in run.ts: the
compiler already picked the quad or wheel step list for the robot's type.
"""
from __future__ import annotations

import asyncio
import logging
import time
from dataclasses import dataclass
from typing import (
    Any,
    Awaitable,
    Callable,
    Dict,
    Iterator,
    List,
    Literal,
    NamedTuple,
    Optional,
    Protocol,
    Tuple,
    Union,
)

from shared.schemas.missions import (
    CommandStep,
    Condition,
    IfStep,
    NavStep,
    ProgramStep,
    RepeatStep,
    RepeatUntilStep,
    WaitStep,
    WaitUntilStep,
)
from stairs_step import NOT_REDOABLE as STAIRS_NOT_REDOABLE
from stairs_step import StairsOutcome, as_outcome, stairs_run_end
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
# "suspended" (0.0.46): the executor ended a battery-return part, its progress
# saved; the runner itself never chooses it, only reads it off the gate.
RunResult = Literal["completed", "failed", "aborted", "suspended"]
# "retry": a route leg failed and is about to be tried again (an `alert` event).
LogResult = Literal["started", "done", "failed", "cancelled", "unknown", "skipped", "retry"]

# Every step kind this runner executes. START_MISSION refuses any other
# (command_sender), and run_step raises on one (UnknownStepKind), so a newer
# shared/ with a kind this runner predates can never be half-run. A test pins
# it to missions.ProgramStep's union.
STEP_KINDS = frozenset({"command", "wait", "waitUntil", "repeat", "repeatUntil", "if", "navigate", "stairs"})
# The ones that are "executing" themselves (bridge_status.ActiveStepKind); a
# repeat or an if is never executing, its body is.
LEAF_STEP_KINDS = frozenset({"command", "wait", "waitUntil", "navigate", "stairs"})


class UnknownStepKind(RuntimeError):
    """A step whose kind this runner does not know. Never guessed at."""


def iter_steps(steps: List[ProgramStep]) -> Iterator[ProgramStep]:
    """Every step, depth first, nested bodies included. Raises UnknownStepKind
    on a kind it cannot look inside, so a check written over it fails closed."""
    for step in steps:
        kind = getattr(step, "kind", None)
        if kind not in STEP_KINDS:
            raise UnknownStepKind(f"this bridge cannot run a {kind!r} step (block {getattr(step, 'blockId', '?')})")
        yield step
        if isinstance(step, (RepeatStep, RepeatUntilStep)):
            yield from iter_steps(step.body)
        elif isinstance(step, IfStep):
            yield from iter_steps(step.then)
            yield from iter_steps(step.else_)


# --- route legs (0.0.16) ------------------------------------------------------


class LegResult(NamedTuple):
    """What one attempt at a leg came to. A tuple, so effects may answer
    `(outcome, reason, position)`."""

    outcome: Literal["arrived", "failed"]
    # The leg reason as the bridge words it: a NavGoalStatus.reason
    # ("scan_stale: lidar"), the host's own ("leg_timeout", "off_target"), or
    # the NAV_GOTO's rejection ("REJECTED_NAV_MAP_MISMATCH: ...",
    # "REJECTED_NAV_REFUSED: localization_lost"). None when it arrived.
    reason: Optional[str] = None
    # Where the robot was when the attempt ended (a RobotPosition), if known.
    position: Any = None


LegAction = Literal["retry", "warm_retry", "relocalise", "block", "abort"]

# A leg refused by the pre-walk check ("relocalise" below) waits this long
# for the lidar to confirm or correct the robot's position before it pauses
# as blocked. Measured 2026-11-24 at Pictlab (rover-jetson): after an
# operator's drive the resumed leg was refused REJECTED_NOT_LOCALISED and the
# run paused blocked for 4.5 minutes until stopped by hand, while the relay's
# idle re-localisation fixed the pose by itself 75 s after the refusal (0.18 m,
# fit 0.76 -> 0.93) with the robot standing still. 90 s covers that with a
# margin; an idle re-check runs at most every 30 s in one still spell
# (nav_relay_process.IDLE_SAME_STILL_RECHECK_S), so this is three of them.
LOCALISE_WAIT_S = 90.0
# The `alert` reason the console sees while a leg waits for its position.
WAITING_TO_RELOCALISE = "waiting_to_relocalise"

# What a failed leg does next, by leg_reason_key(reason). "retry": try again,
# up to the step's `retries`, then pause as blocked. "warm_retry": the same,
# with the walk warm-up first (the robot is not in a state /joy can drive).
# "relocalise": the same, but instead of `retryWaitS` the robot stands, with
# no goal held, until the lidar confirms or corrects its position
# (`RunnerEffects.wait_localised`); then the retry goes at once, and a wait
# that runs out LOCALISE_WAIT_S pauses as blocked.
# "block": pause as blocked at once -- only a person can fix it. "abort": end
# the run aborted with the second value as its reason. A reason with no row
# blocks: never retried forever, never read as arrived. Every reason the nav
# supervisor, the goal controller, the zone gate and Nav2 can produce has a
# row; test_program_runner pins that by reading those modules.
LEG_DISPOSITION: Dict[str, Tuple[LegAction, Optional[str]]] = {
    # Nav2 itself: no path, an abort, silence, an end before accepting.
    "nav2_aborted": ("retry", None),
    "nav2_rejected": ("retry", None),
    "nav2_canceled": ("retry", None),
    "nav2_silent": ("retry", None),
    "nav2_no_response": ("retry", None),
    "nav2_unexpected_": ("retry", None),
    "REJECTED_NAV2_REJECTED": ("retry", None),
    "REJECTED_NAV2_NO_RESPONSE": ("retry", None),
    "REJECTED_NAV_ENDED": ("retry", None),
    "REJECTED_NAV_SUPERSEDED": ("retry", None),
    "superseded": ("retry", None),
    "nav_start_cancelled": ("retry", None),
    # A stop that landed while the goal was being sent: the runner reads the
    # stop itself first; on its own it is worth one more try.
    "REJECTED_NAV_CANCELLED": ("retry", None),
    # A stuck walk (0.0.27, nav_stuck.py). A leg is always "auto": it took
    # its one other way, or there was none, and ended with the stuck reason.
    # Worth another try from where it stands; then blocked.
    "no_route": ("retry", None),
    "no_progress": ("retry", None),
    "reached_nearest": ("retry", None),
    "stuck_checking": ("retry", None),
    # A door wait (0.0.43, nav_doors.py). The door opened but the walk could
    # not go on (the link, the supervisor): worth another try. The wait ended
    # by an E-Stop or a take-over: the runner reads that stop first; on its
    # own, only a person knows why.
    "door_resume": ("retry", None),
    "door_wait_ended": ("block", None),
    # Never a leg's ("ask" and "back" are a person's), listed for the table.
    "stuck_timeout": ("block", None),
    "returned_to_start": ("block", None),
    "REJECTED_NAV_NOT_STUCK": ("block", None),
    "REJECTED_NAV_UNKNOWN_OPTION": ("block", None),
    # The leg's own judgement (BridgeExecutorHost.navigate).
    "leg_timeout": ("retry", None),
    "off_target": ("retry", None),
    "nav_goal_unknown": ("retry", None),
    # The supervisor and the link: often transient.
    "robot_state_stale": ("retry", None),
    "scan_stale": ("retry", None),
    "localization_lost": ("retry", None),
    "position_not_finite": ("retry", None),
    "supervisor_error": ("retry", None),
    "drive_failed": ("retry", None),
    "nav_link": ("retry", None),
    "REJECTED_NAV_UNAVAILABLE": ("retry", None),
    "REJECTED_NO_CONNECTION": ("retry", None),
    "timed_out": ("retry", None),
    "joy_unusable": ("warm_retry", None),
    # The pre-walk check (command_sender): the scan does not match the map
    # where AMCL has the robot, or the check could not run. Standing still is
    # what lets the relay's idle re-localisation fix it (LOCALISE_WAIT_S).
    "REJECTED_NOT_LOCALISED": ("relocalise", None),
    # Only a person can fix these.
    "joy_unusable: remote active": ("block", None),
    "in_no_go_zone": ("block", None),
    # A flight of stairs (0.0.21): walking never enters one, only a Stairs step.
    "in_stairs_zone": ("block", None),
    "outside_geofence": ("block", None),
    "operator": ("block", None),
    "operator_took_control": ("block", None),
    "release_control": ("block", None),
    # Never a leg's own: RESET_POSITION's refusal, and a refusal that names
    # no supervisor reason. Listed so the table covers every code there is.
    "REJECTED_NAV_GOAL_ACTIVE": ("block", None),
    "REJECTED_NAV_REFUSED": ("block", None),
    # The run is over.
    "estop": ("abort", "estop"),
    "REJECTED_ESTOP": ("abort", "estop"),
    "robot_fallen": ("abort", "fallen"),
    "REJECTED_ROBOT_FALLEN": ("abort", "fallen"),
    "battery_critical": ("abort", "lowBattery"),
    "battery_unknown": ("abort", "batteryUnknown"),
    "REJECTED_BATTERY_CRITICAL": ("abort", "lowBattery"),
    "REJECTED_LOW_BATTERY": ("abort", "lowBattery"),
    "REJECTED_BATTERY_UNKNOWN": ("abort", "batteryUnknown"),
    "REJECTED_ROBOT_IN_PASSIVE": ("abort", "poweredDown"),
    "operator_has_control": ("abort", "controlLost"),
    "REJECTED_NOT_CONTROL_OWNER": ("abort", "controlLost"),
    "zones_not_loaded": ("abort", "navUnavailable"),
    "REJECTED_NAV_DISABLED": ("abort", "navUnavailable"),
    "REJECTED_NAV_NO_MAP": ("abort", "navUnavailable"),
    "REJECTED_NAV_MAP_MISMATCH": ("abort", "navUnavailable"),
    "REJECTED_NAV_MAP_HASH_MISMATCH": ("abort", "navUnavailable"),
    "REJECTED_NAV_ZONES_NOT_LOADED": ("abort", "navUnavailable"),
    "REJECTED_NAV_GOAL_IN_NO_GO_ZONE": ("abort", "navGoalForbidden"),
    "REJECTED_NAV_GOAL_OUTSIDE_GEOFENCE": ("abort", "navGoalForbidden"),
    "REJECTED_NAV_GOAL_IN_STAIRS_ZONE": ("abort", "navGoalForbidden"),
    "REJECTED_NAV_GOAL_ZONE": ("abort", "navGoalForbidden"),
    "REJECTED_INVALID_PARAMS": ("abort", "navGoalForbidden"),
    "REJECTED_NOT_ALLOWED_IN_MISSION": ("abort", "commandFailed"),
}

_DEFAULT_LEG_ACTION: Tuple[LegAction, Optional[str]] = ("block", None)
_NAV_REFUSED = "REJECTED_NAV_REFUSED: "


def leg_reason_key(reason: Optional[str]) -> str:
    """The LEG_DISPOSITION row a leg reason falls under: the text before its
    first ":" ("scan_stale: lidar" -> "scan_stale", "REJECTED_NAV_MAP_MISMATCH:
    ..." -> its code), after unwrapping NAV_GOTO's "REJECTED_NAV_REFUSED: <the
    supervisor's reason>". Two exceptions: the remote taking over has its own
    row, and nav2_unexpected_<word> is one family."""
    text = (reason or "").strip()
    if text.startswith(_NAV_REFUSED):
        text = text[len(_NAV_REFUSED):].strip()
    if text == "joy_unusable: remote active":
        return text
    if text.startswith("nav2_unexpected_"):
        return "nav2_unexpected_"
    return text.split(":", 1)[0].strip()


def leg_disposition(reason: Optional[str]) -> Tuple[LegAction, Optional[str]]:
    """(action, run-end reason) for a failed leg. Pure; unknown -> block."""
    return LEG_DISPOSITION.get(leg_reason_key(reason), _DEFAULT_LEG_ACTION)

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
    # leg_config_detector's reading: "normal" | "x" | "unknown" (0.0.21, for
    # the Stairs step). Defaults to "unknown", which is never normal.
    leg_config: str = "unknown"


@dataclass
class RunLogEntry:
    block_id: str
    label: str
    result: LogResult
    reason: Optional[str] = None
    snapshot_id: Optional[str] = None
    # The step's kind (ActiveRun.step_kind), and for a route leg its waypoint
    # and, once it arrived, where the robot stood (0.0.16).
    step_kind: Optional[str] = None
    waypoint_id: Optional[str] = None
    position: Any = None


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

    def on_redo(self, step: Union[CommandStep, WaitStep, WaitUntilStep, NavStep, Any]) -> None:
        """The step was interrupted by a pause and will be redone on resume.

        Called once per interruption, so the executor can publish the step it
        will redo (`redo_step_label`).
        """
        ...

    async def navigate(self, step: NavStep) -> LegResult:
        """Walk one leg through the bridge's nav path and wait for its end."""
        ...

    def block(self, step: NavStep, reason: str) -> None:
        """Pause the run as blocked at `step`, synchronously (the gate is
        paused before this returns), and hand control back."""
        ...

    async def warm_up(self) -> None:
        """Stand the robot up and into walk before a leg is retried."""
        ...

    async def wait_localised(self, step: NavStep, timeout_s: float, may_continue: Callable[[], bool]) -> bool:
        """After the leg's NAV_GOTO was refused REJECTED_NOT_LOCALISED: wait,
        the robot standing with no goal held, for the lidar to confirm or
        correct its position since that refusal. True once it has; False when
        `timeout_s` passes or `may_continue()` turns False. The runner races
        it against the gate, and cancels it on a pause or a stop."""
        ...

    async def stairs(self, step: Any, resume: Any = None) -> StairsOutcome:
        """One attempt at a Stairs step (0.0.21): its checks, the leg switch if
        needed, the flight. See stairs_step.run_stairs. `resume`: go on from a
        landing (stairs_step RESUME ON A LANDING); only passed when set."""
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
        # A hold at the next step boundary (hold_before_next_step).
        self._on_hold: Optional[Callable[[], None]] = None

    def now(self) -> float:
        return self._clock()

    def stop(self, reason: str, result: Literal["aborted", "failed", "suspended"] = "aborted") -> None:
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
        # Any pause wins over a cloud-loss hold that has not fired: it is
        # dropped here, not left to fire at the first boundary after Resume.
        self._on_hold = None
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

    def hold_before_next_step(self, on_hold: Callable[[], None]) -> None:
        """Let the step in flight run to its end, then call `on_hold()` --
        synchronously, at the next step boundary (the top of run_program's
        run_step), before that step starts. `on_hold` is expected to pause
        the gate, so the step waits in wait_resumed() and is not redone (it
        never started). The cloud-loss policy's hold (2026-12-14). A stop or
        a pause that lands first wins; the hold is then dropped unused."""
        self._on_hold = on_hold

    def cancel_hold(self) -> bool:
        """Drop a hold that has not fired yet. True if one was pending."""
        pending = self._on_hold is not None
        self._on_hold = None
        return pending

    @property
    def hold_pending(self) -> bool:
        return self._on_hold is not None

    def at_step_boundary(self) -> None:
        """Fire a pending hold (hold_before_next_step). Called by the runner
        before every step; a no-op otherwise."""
        on_hold, self._on_hold = self._on_hold, None
        if on_hold is not None and self._stopped is None and not self._paused:
            on_hold()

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

    async def wait_for(self, aw: Awaitable[Any]) -> Tuple[Literal["done", "paused", "stopped"], Any]:
        """Await `aw` the way `sleep` sleeps: a stop or a pause ends the wait
        at once, cancelling `aw`. ("done", its result) -- raising what it
        raised -- or ("paused" | "stopped", None)."""
        if self._stopped is not None or self._paused:
            if asyncio.iscoroutine(aw):
                aw.close()  # never started: no "never awaited" warning
            return ("stopped" if self._stopped is not None else "paused"), None
        epoch = self._pause_epoch
        task = asyncio.ensure_future(aw)
        await self._race(task, self._pause_event.wait())
        if self._stopped is not None:
            return "stopped", None
        if self._pause_epoch != epoch:
            return "paused", None
        return "done", task.result()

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
    result: Literal["failed", "aborted", "suspended"]
    reason: str


async def run_program(
    steps: List[ProgramStep], fx: RunnerEffects, gate: RunGate, *,
    start_at: Optional[str] = None,
    on_step_done: Optional[Callable[[ProgramStep, Optional[str]], None]] = None,
) -> RunOutcome:
    """Run `steps`. Battery return (0.0.46): `start_at`, a top-level step's
    blockId, starts a continued part there -- the steps before it are not
    run and report nothing; `on_step_done(step, next_block_id)` hears each
    top-level step that finished (next None after the last), from which the
    executor saves the run's checkpoint. A `start_at` that is not a
    top-level step raises ValueError before anything runs."""
    top = steps
    if start_at is not None:
        index = next((i for i, s in enumerate(steps) if s.blockId == start_at), None)
        if index is None:
            raise ValueError(f"start_at {start_at!r} is not a top-level step of the program")
        top = steps[index:]
    commands_sent = 0
    steps_run = 0

    def note(s, result: LogResult, reason: Optional[str] = None, position: Any = None) -> None:
        fx.log(RunLogEntry(
            block_id=s.blockId, label=s.label, result=result, reason=reason,
            step_kind=s.kind if s.kind in LEAF_STEP_KINDS else None,
            waypoint_id=getattr(s, "waypointId", None), position=position,
        ))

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

    async def redo_after_pause(step: NavStep) -> Optional[_Halt]:
        """Wait out a pause (an operator's, or a blocked one), then check the
        guards again before the leg is redone. A halt, or None to redo."""
        fx.on_redo(step)
        if not await gate.wait_resumed():
            return stop_halt(step)
        guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
        if guard:
            return halt(step, "aborted", guard, "skipped")
        note(step, "started")
        return None

    async def run_leg(step: NavStep) -> Optional[_Halt]:
        """One route leg: walk, then retry, pause as blocked, or end the run
        as leg_disposition() says. A leg is one command against the budget,
        however often it is retried or redone."""
        nonlocal commands_sent
        guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
        if guard:
            return halt(step, "aborted", guard, "skipped")
        if commands_sent >= LIMITS.max_commands_per_run:
            return halt(step, "failed", "commandLimit", "skipped")
        commands_sent += 1
        note(step, "started")
        attempt = 0  # failed attempts since the leg was last (re)started
        while True:
            if gate.paused and gate.stopped is None:
                # A pause that landed between two attempts -- in a warm
                # retry's warm-up, the one await not raced against the gate.
                # The next attempt would go out on a paused run, be refused
                # (an E-Stop's latch), and read as the run's end (2026-11-26).
                note(step, "cancelled")
                h = await redo_after_pause(step)
                if h:
                    return h
                attempt = 0
            epoch = gate.pause_epoch
            try:
                leg = LegResult(*await fx.navigate(step))
            except Exception as exc:
                # An executor fault is never an arrival; an unknown reason blocks.
                logger.exception("navigate for step %s raised", step.blockId)
                leg = LegResult("failed", f"leg_error: {exc!r}")
            if leg.outcome == "arrived":
                note(step, "done", position=leg.position)
                return None
            if gate.pause_epoch != epoch and gate.stopped is None:
                # A pause cut the leg -- a take-over, or an E-Stop, which the
                # executor pauses for before the cut (pause_for_estop,
                # 2026-11-26): redo it in full after resume, attempts reset.
                # Before the E-Stop check below, or an E-Stop pause would end
                # the run.
                note(step, "cancelled", leg.reason)
                h = await redo_after_pause(step)
                if h:
                    return h
                attempt = 0
                continue
            if _estop_seen(fx):
                # An E-Stop nobody paused the run for: never retried, whatever
                # the leg reported.
                return halt(step, "aborted", "estop", "cancelled")
            if gate.stopped is not None:
                reason, result = gate.stopped
                return halt(step, result, reason, "cancelled")
            action, run_reason = leg_disposition(leg.reason)
            if action == "abort":
                return halt(step, "aborted", run_reason or "commandFailed", "failed")
            if action == "relocalise" and attempt < step.retries:
                attempt += 1
                logger.info("leg %s refused (%s); waiting up to %.0f s for the lidar to confirm "
                            "the robot's position", step.blockId, leg.reason, LOCALISE_WAIT_S)
                note(step, "retry", WAITING_TO_RELOCALISE)

                def may_continue() -> bool:
                    return guard_failure(fx.robot(), fx.owns_control(), fx.estop_active()) is None

                try:
                    waited, localised = await gate.wait_for(
                        fx.wait_localised(step, LOCALISE_WAIT_S, may_continue))
                except Exception:
                    # A fault in the wait never confirms the position: block.
                    logger.exception("waiting for %s's position failed", step.blockId)
                    waited, localised = "done", False
                if waited == "stopped":
                    return stop_halt(step)
                if waited == "paused":
                    h = await redo_after_pause(step)
                    if h:
                        return h
                    attempt = 0
                    continue
                if _estop_seen(fx):
                    return halt(step, "aborted", "estop", "cancelled")
                guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
                if guard:
                    return halt(step, "aborted", guard, "cancelled")
                if localised:
                    continue
                logger.warning("leg %s: the lidar did not confirm the robot's position within %.0f s; "
                               "pausing as blocked", step.blockId, LOCALISE_WAIT_S)
                # Not confirmed in time: blocked, below, with the refusal's reason.
            elif action in ("retry", "warm_retry") and attempt < step.retries:
                attempt += 1
                note(step, "retry", leg.reason)
                slept, guard = await guarded_sleep(step.retryWaitS * attempt)
                if slept == "stopped":
                    return stop_halt(step)
                if slept == "guard":
                    return halt(step, "aborted", guard, "cancelled")
                if slept == "paused":
                    h = await redo_after_pause(step)
                    if h:
                        return h
                    attempt = 0
                    continue
                guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
                if guard:
                    return halt(step, "aborted", guard, "skipped")
                if action == "warm_retry":
                    try:
                        await fx.warm_up()
                    except Exception:
                        # The next attempt says why, and counts against the budget.
                        logger.exception("warm-up before retrying %s failed", step.blockId)
                continue
            # Retries spent, or only a person can fix it: pause as blocked and
            # redo the leg from wherever the robot stands once resumed.
            note(step, "cancelled", leg.reason)
            fx.block(step, leg.reason or "unknown")
            h = await redo_after_pause(step)
            if h:
                return h
            attempt = 0

    async def run_flight(step) -> Optional[_Halt]:
        """One Stairs step (0.0.21): an attempt through fx.stairs, redone whole
        after a take-over. Counts as one command against the budget."""
        nonlocal commands_sent
        guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
        if guard:
            return halt(step, "aborted", guard, "skipped")
        if commands_sent >= LIMITS.max_commands_per_run:
            return halt(step, "failed", "commandLimit", "skipped")
        commands_sent += 1
        note(step, "started")
        # RESUME ON A LANDING: where the last attempt stopped mid-staircase.
        # Bound to this run and this step: it lives here and nowhere else.
        resume = None
        while True:
            epoch = gate.pause_epoch
            try:
                r = as_outcome(await (fx.stairs(step) if resume is None else fx.stairs(step, resume)))
            except Exception as exc:
                # An executor fault is never a climb.
                logger.exception("stairs for step %s raised", step.blockId)
                r = StairsOutcome("failed", f"stairs_failed: {exc!r}")
            if r.outcome == "done":
                note(step, "done")
                return None
            if _estop_seen(fx):
                # Before the pause check, unlike a leg or a command step
                # (designer's call, 2026-11-26): an E-Stop during a Stairs step
                # ends the run even when the run was paused for it. Resume
                # would stand a stopped robot up mid-staircase. Since the
                # stairs controller (2026-12-10) this answer only comes once the
                # controller has finished to level ground (or safe-stopped):
                # the E-Stop no longer ends the run the moment it lands
                # (mission_executor.pause_for_estop leaves a flight alone).
                return halt(step, "aborted", "estop", "cancelled")
            if gate.stopped is not None:
                reason, result = gate.stopped
                return halt(step, result, reason, "cancelled")
            if r.outcome == "paused" and getattr(r, "resume", None) is not None:
                # Stopped on a landing mid-staircase, standing on level ground
                # (2026-12-14): the run pauses rather than ends, and goes on
                # from there. A take-over already paused it (its operator's
                # Release & resume); otherwise the robot pauses it as blocked
                # and hands it back (RESUME).
                resume = r.resume
                note(step, "cancelled", r.reason)
                if gate.pause_epoch == epoch and not gate.paused:
                    fx.block(step, r.reason or "stairs")
                else:
                    fx.on_redo(step)
                if not await gate.wait_resumed():
                    return stop_halt(step)
                guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
                if guard:
                    return halt(step, "aborted", guard, "skipped")
                note(step, "started")
                continue
            if r.reason and r.reason.split(":", 1)[0].strip() in STAIRS_NOT_REDOABLE:
                # Stopped mid-staircase (an intermediate landing, or a safe
                # stop on a flight): a redo would be refused at the entry, so
                # the run ends here with the step's own reason, paused or not.
                result, run_reason = stairs_run_end(r.reason)
                note(step, "failed", r.reason)
                return _Halt(result, run_reason)  # type: ignore[arg-type]
            if gate.pause_epoch != epoch:
                # A take-over cut the attempt: redo it whole, legs re-read.
                # Never from a landing: an attempt that went on from one and
                # was not stopped there (it would have answered "paused") has
                # left it.
                resume = None
                note(step, "cancelled", r.reason)
                fx.on_redo(step)
                if not await gate.wait_resumed():
                    return stop_halt(step)
                guard = guard_failure(fx.robot(), fx.owns_control(), fx.estop_active())
                if guard:
                    return halt(step, "aborted", guard, "skipped")
                note(step, "started")
                continue
            if r.outcome == "cancelled":
                return halt(step, "aborted", "commandCancelled", "cancelled")
            # Refused or failed: the step's log keeps its own reason
            # ("stairs_not_supported_by_sdk"), the run ends with the console's.
            result, run_reason = stairs_run_end(r.reason)
            note(step, "failed", r.reason)
            return _Halt(result, run_reason)  # type: ignore[arg-type]

    async def run_split_leg(step: NavStep) -> Optional[_Halt]:
        """A route leg, split at the short flights its plan crosses (0.0.59;
        step_crossings): for each, a leg to the near landing and the flight as
        a Stairs step; then the leg itself from the far landing. Each piece is
        an ordinary run_leg / run_flight, so its retries, pauses, redo and the
        run's end are exactly a leg's and a Stairs step's. An effects object
        without leg_crossings, or no crossings: the leg as before."""
        ask = getattr(fx, "leg_crossings", None)
        crossings = await ask(step) if ask is not None else []
        if not crossings:
            return await run_leg(step)
        import step_crossings  # the runner's only use of it
        parts, rest = step_crossings.split_leg(step, crossings)
        for part in parts:
            h = await (run_leg(part.step) if part.kind == "approach" else run_flight(part.step))
            if h:
                return h
        return await run_leg(rest)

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
        # So does a hold placed while the last step was in flight (the
        # cloud-loss policy's: the step finished, the link is still down).
        gate.at_step_boundary()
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
                if gate.pause_epoch == epoch or gate.stopped is not None:
                    if _estop_seen(fx):
                        # run.ts:214 — the bridge reports a motion cut short by E-Stop
                        # as a plain failure. An E-Stop nobody paused the run for is
                        # never redone.
                        return halt(step, "aborted", "estop", log_as)
                    if gate.stopped is not None:
                        # Stopped during the send (spec §6.5): the run ends with the
                        # stop's own reason, not commandCancelled, and announces no redo.
                        reason, result = gate.stopped
                        return halt(step, result, reason, log_as)
                    break
                # A pause interrupted this step (spec §6.4): a take-over, or an
                # E-Stop, which the executor pauses for before the motion is cut
                # (pause_for_estop, 2026-11-26). Checked before the E-Stop latch,
                # which is still set: redo it in full once resumed.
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

        if step.kind == "navigate":
            return await run_split_leg(step)

        if step.kind == "stairs":
            return await run_flight(step)

        if step.kind != "repeatUntil":
            # Never fall through to a branch for another kind (it crashed on an
            # attribute it did not have). START_MISSION refuses these first.
            raise UnknownStepKind(f"this bridge cannot run a {step.kind!r} step (block {step.blockId})")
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
        for i, step in enumerate(top):
            h = await run_step(step)
            if h:
                return RunOutcome(h.result, h.reason, commands_sent)
            if on_step_done is not None:
                on_step_done(step, top[i + 1].blockId if i + 1 < len(top) else None)
        return RunOutcome("completed", None, commands_sent)
    finally:
        fx.highlight(None)
