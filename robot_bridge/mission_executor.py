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
  `abort()` for idle power-down, otherwise whatever the runner says.
- E-Stop pauses the run (0.0.33, 2026-11-26; until then `abort("estop")`
  ended it): `pause_for_estop`, synchronous, before the motion is cut. The
  run waits as `estop` -- the mission's hold let go -- and continues on RESUME
  (`resume_paused`) once Release E-Stop has the robot at `ready`, the
  interrupted step redone; or on Take control then Release & resume. Nothing
  resumes it by itself. Never resumed, idle power-down ends it `estop`
  (main._idle_end_reason), as before. An E-Stop during a Stairs step still
  ends the run.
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

- Route legs (0.0.16): a NavStep is walked through `ExecutorHost.navigate`
  (the bridge's one nav path, under the mission's own hold). A leg that stays
  blocked pauses the run as blocked (`_Effects.block`): the gate pauses at
  once, a `paused` event names the reason and waypoint, and
  `ExecutorHost.hand_back` stands the robot down to its release posture and
  hands control back. It continues on RESUME (`resume_paused`, from anyone,
  while nobody holds the robot), or on Take control then Release & resume
  (`pause_for_operator` turns the blocked pause into that operator's pause).
  Idle power-down ends it `blocked`; low battery lies the robot down if nobody
  holds it.
- Stairs (0.0.21): a StairsStep is one attempt through `ExecutorHost.stairs`
  (stairs_step.run_stairs on the bridge), after the same watch check a command
  step gets. Every check it makes comes before anything moves, and today it
  refuses every flight (stairs_not_supported_by_sdk) -- the SDK has no stair
  motion. START_MISSION refuses such a program up front for the same reason
  (`stairs_unsupported_reason`).

- Battery return (0.0.46, spec 2026-12-10, routes only -- stage 1a): with
  START_MISSION's `battery` and `home` (StartMissionPartParams.battery_return_on)
  and SAFETY_MIN_BATTERY_PCT above 0, the run keeps a BatteryWatch. Before
  every leg it asks "the leg, then home, with ARRIVE_MIN left?", and every
  WALK_CHECK_S while walking "home from here?" (shared.schemas.energy, path
  lengths from the relay's plan_length, the backend's home_paths_m, else a
  straight line x 1.5). After every finished top-level step it reports a
  `checkpoint` event. When the answer is "no" it saves a checkpoint, pauses
  the program as a take-over does (the step cut, to be redone) and walks home
  under the mission's hold on RETURN's path (purpose "battery_return", the
  drive-home battery tier): lying down (`ready`) and releasing on arrival, the
  part ends `suspended / batteryReturn`. A walk home that fails lies down
  where it is (`batteryReturnBlocked`, `batteryCritical`, `batteryUnknown`);
  Take control ends it `takenOver`; an E-Stop pauses it, and RESUME walks home
  again, never the mission. Crossing SAFETY_MIN_BATTERY_PCT walks home too
  when home is affordable above the drive floor, else lies down where it is
  (`suspended / lowBattery`); a missing reading lies down (`suspended /
  batteryUnknown`) -- a checkpoint saved either way. A later part (`part` > 1,
  `resume_from`) starts at the checkpoint's step, first walking back to its
  pose (purpose "approach") when it has one. With battery return off nothing
  here changes: the run ends `aborted / lowBattery | batteryUnknown` as before.

What it never does: send `passive`, or take control from a person. A resume
that finds the robot in `passive` ends the run instead (§6.4), and a resume that
finds someone else holding control stays paused.

⚠️ Not thread-safe, like RunGate: call every method on the event loop's thread.
"""
from __future__ import annotations

import asyncio
import inspect
import logging
import math
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from typing import (
    TYPE_CHECKING, Awaitable, Callable, Dict, List, Literal, Optional, Protocol, Set, Tuple, Union,
)

from clock import utc_now
from nav_supervisor import STATE_STALE_S
from program_runner import (
    LEAF_STEP_KINDS,
    LegResult,
    leg_disposition,
    RobotView,
    RunGate,
    RunLogEntry,
    SendResult,
    StepOutcome,
    guard_failure,
    iter_steps,
    leg_reason_key,
    run_program,
)
from run_gait import RunGait, trim_path
from run_reporter import RunReporter
from stairs_controller import STAIRS_GAIT
from stairs_step import NoStairsTraversal, StairsOutcome, StairsTraversal, as_outcome, run_stairs
import step_crossings
from shared.schemas.bridge_status import ActiveRun
from shared.schemas.commands import MISSION_OWNER_PREFIX, Command, NavGotoParams
from shared.schemas.missions import CommandStep, NavStep, ProgramStep, WaitStep, WaitUntilStep

try:  # battery return (0.0.46): a device whose shared/ is older runs as before
    import route_checkpoint as _rc
    from battery_watch import BatteryWatch
    from shared.schemas.energy import rough_length_m
except ImportError:  # pragma: no cover -- shared/ older than 0.0.46
    _rc = None
    BatteryWatch = None
    rough_length_m = None
from shared.schemas.robot_capabilities import capabilities_for
from state_machine import PASSIVE_SDK_STATES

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

# -- battery return (0.0.46) ----------------------------------------------------
# While walking a leg, how often "can I still get home?" is asked (plan E4),
# and how often the walk-home length is planned again for it.
WALK_CHECK_S = 5.0
HOME_PLAN_EVERY_S = 10.0
# ActiveRun.battery: on a change of decision, else at most this often.
ESTIMATE_PUBLISH_S = 10.0
# The walk home: a goal within this of home has arrived; failed walks are tried
# again this many times, waiting RETURN_RETRY_WAIT_S x attempt between, before
# the part ends batteryReturnBlocked; each walk gets at least RETURN_MIN_S and
# RETURN_TIME_FACTOR times its walking time at the profile's speed.
HOME_TOLERANCE_M = 0.5
RETURN_RETRIES = 2
RETURN_RETRY_WAIT_S = 5.0
RETURN_MIN_S = 180.0
RETURN_TIME_FACTOR = 3.0
RETURN_MAX_S = 1800.0
# A continued part's walk back to its checkpoint.
APPROACH_RETRIES = 2
APPROACH_TOLERANCE_M = 0.5
# How long the arrival line may hold up the part's end.
ARRIVAL_LINE_MAX_S = 20.0
# How long a battery line waits for other speech to finish (voice_lines.SPEECH_WAIT_S).
VOICE_WAIT_S = 3.0
# What "upright" excludes for the decision's battery reading (plan §1.1).
LYING_SDK_STATES = frozenset({"ready", "stand_down", "passive"})
# Leg reasons that mean the battery, not the way, ended a walk home.
# Walk-home endings after which nothing may be sent to the robot (S4): it has
# fallen, someone else holds it, or the remote is in use.
_NO_MOTION_REASONS = frozenset({"robot_fallen", "REJECTED_ROBOT_FALLEN", "operator_has_control",
                                "REJECTED_NOT_CONTROL_OWNER"})


def _no_motion_reason(reason: Optional[str]) -> bool:
    key = leg_reason_key(reason) if reason else ""
    return key in _NO_MOTION_REASONS or (reason or "").startswith("joy_unusable") or key.startswith("joy_unusable")


_RETURN_BATTERY_REASONS = {
    "battery_critical": "batteryCritical", "REJECTED_BATTERY_CRITICAL": "batteryCritical",
    "battery_unknown": "batteryUnknown", "REJECTED_BATTERY_UNKNOWN": "batteryUnknown",
}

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

# How resume_paused words a guard_failure() reason, so a Resume pressed too
# early is refused -- the run stays paused -- rather than ended by _resume
# (2026-11-26). The gate's own codes, so the console reads one refusal either
# way. "controlLost" never arises: the guard is asked as the owner-to-be.
_RESUME_GUARD_REFUSALS: Dict[str, Tuple[str, str]] = {
    "estop": ("REJECTED_ESTOP", "the robot's state still shows E-Stop"),
    "poweredDown": ("REJECTED_ROBOT_IN_PASSIVE",
                    "the robot is powered down (passive) -- Release E-Stop again, or use the remote"),
    "fault": ("REJECTED_ROBOT_FAULT", "the robot is faulted"),
    "fallen": ("REJECTED_ROBOT_FALLEN", "the robot has fallen"),
    "unreachable": ("REJECTED_NO_CONNECTION", "the robot is not answering"),
}

# -- arriving inside the leg's own tolerance (2026-12-07) ---------------------
# A leg is done within its waypoint's `toleranceM` (0.5 m unless the author
# set another), but Nav2 only reports success inside its own goal checker's
# xy_goal_tolerance, 0.25 m. Where the robot cannot get that close -- a
# waypoint beside new furniture, a spot too tight to turn -- it stood inside the
# author's tolerance until the leg timed out: 2026-12-07, Pictlab route 6,
# waypoint 2, 84 s then 55 s at 0.42-0.46 m, walking 0.0 m, then the run
# blocked. So a leg whose waypoint asks no heading counts as arrived once the
# robot has stood inside `toleranceM` for ARRIVAL_SETTLE_S without getting
# ARRIVAL_PROGRESS_M closer; and a leg that ends for want of progress (one of
# ARRIVAL_STALL_REASONS) with the robot inside it counts as arrived too.
# Nothing here is site-specific: the tolerance is the mission author's, and
# the settle only asks whether the robot is still closing in. Never for a
# safety ending (E-Stop, control lost, localisation, scans): those stay what
# they are, and the leg's own retry/block policy answers them.
#   A waypoint with a heading is left to Nav2, whose goal checker also holds
#   the yaw: the author asked the robot to face somewhere.
ARRIVAL_SETTLE_S = 5.0
ARRIVAL_PROGRESS_M = 0.05
ARRIVAL_POLL_S = 0.25
# A leg stopped for a gait change that has not ended after this long is
# stopped again (a stop that landed before its goal was registered).
LEG_STOP_RECHECK_S = 1.0
ARRIVAL_STALL_REASONS = frozenset({"leg_timeout", "nav2_aborted", "no_progress", "no_route", "reached_nearest"})

# -- a leg's drawn path (0.0.42) -----------------------------------------------
# The leg reasons (program_runner.leg_reason_key) that mean the drawn line
# could not be walked -- Nav2 gave up on it or refused it, the walk got stuck
# and found no other way, or it ended away from the waypoint -- after which the
# leg is walked again by a planned route. Never a safety ending, a stop or a
# refusal of the leg itself: those answer the attempt as they would a planned
# leg.
FOLLOW_FALLBACK_REASONS = frozenset({
    "nav2_aborted", "nav2_rejected", "REJECTED_NAV2_REJECTED", "nav2_unexpected_",
    "no_route", "no_progress", "reached_nearest", "stuck_checking", "off_target",
})
# A fallback needs at least this much of the leg's time left to be worth sending.
FOLLOW_FALLBACK_MIN_S = 10.0


_LOG_TO_EVENT = {
    "started": "step_started",
    "done": "step_done",
    "failed": "step_failed",
    "unknown": "step_failed",
    "skipped": "step_skipped",
    # A step interrupted by a pause (to be redone), or cut short as the run
    # halted. It did not fail; it did not finish.
    "cancelled": "step_skipped",
    # A route leg failed and will be tried again. No new event kind: an older
    # backend answers one with 422 and the reporter then abandons the run.
    "retry": "alert",
}


class MissionRejected(Exception):
    """A START_MISSION the executor refuses (§6.6). `code` is a REJECTED_* code:
    REJECTED_RUN_ACTIVE, REJECTED_CONTROL_HELD, REJECTED_ROBOT_FALLEN,
    REJECTED_ROBOT_FAULT, REJECTED_ROBOT_STATE_STALE, REJECTED_ESTOP,
    REJECTED_NO_STEPS, and
    REJECTED_STOPPED (a Stop or abort arrived while the start was warming up).
    resume_paused raises it too: REJECTED_NOT_BLOCKED, REJECTED_CONTROL_HELD,
    REJECTED_ESTOP, and the guard's refusals (_RESUME_GUARD_REFUSALS)."""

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

    async def navigate(self, step: NavStep, owner: str) -> LegResult:
        """Walk one route leg as `owner` and wait for its end (0.0.16)."""
        ...

    async def wait_localised(self, owner: str, timeout_s: float, may_continue: Callable[[], bool]) -> bool:
        """After a leg refused REJECTED_NOT_LOCALISED: wait for the lidar to
        confirm or correct the position since that refusal (2026-11-24,
        program_runner.LOCALISE_WAIT_S). False on timeout or once
        `may_continue()` is False."""
        ...

    async def hand_back(self, reason: str, owner: str) -> None:
        """A blocked run lets go: cut the mission's motion, bring the robot to
        its release posture, then release `owner`'s hold (0.0.16)."""
        ...

    async def stairs(self, step, owner: str, may_continue: Callable[[], bool], resume=None) -> StairsOutcome:
        """One attempt at a Stairs step as `owner` (0.0.21). `may_continue()`
        is False once the run is paused or stopped."""
        ...

    async def leg_crossings(self, step: NavStep) -> list:
        """The reviewed short flights (step_crossings.Crossing) the leg's plan
        crosses, in order (0.0.59). Optional: a host without it splits no leg."""
        ...


def _utc_now_iso() -> str:
    return utc_now().isoformat()


def _iso_plus(iso: str, seconds: float) -> Optional[str]:
    """`iso` moved on by `seconds`, in the same form; None if unreadable."""
    try:
        at = datetime.fromisoformat(iso.replace("Z", "+00:00"))
    except ValueError:
        return None
    return (at + timedelta(seconds=seconds)).isoformat()


def _is_home_command(command, home_id: Optional[str]) -> bool:
    """`command` is the walk home's own goal: its RETURN (`home_id`), the goal
    resumed as NAV_GOTO under the same id, or an auto-resolve of it."""
    if command is None or home_id is None:
        return False
    cid, kind = getattr(command, "command_id", None), getattr(command, "type", None)
    if cid == home_id and kind in ("RETURN", "NAV_GOTO"):
        return True
    return kind == "NAV_RESOLVE" and isinstance(cid, str) and cid.startswith(f"{home_id}-auto-")


def _flat(steps: List[ProgramStep]) -> List[ProgramStep]:
    try:
        return list(iter_steps(steps))
    except Exception:  # noqa: BLE001 -- an unknown kind: START_MISSION refuses it anyway
        return list(steps)


def _next_leg_gait(cp, steps: List[ProgramStep]) -> Optional[str]:
    """The gait of the leg a continued part walks back into (0.0.50): the
    first NavStep at or after the checkpoint's step, else the first leg to
    its waypoint; None without one (the walk's own default then)."""
    flat = _flat(steps)
    block = getattr(cp, "block_id", None)
    at = next((i for i, s in enumerate(flat) if getattr(s, "blockId", None) == block), None)
    if at is not None:
        nxt = next((s for s in flat[at:] if isinstance(s, NavStep)), None)
        if nxt is not None:
            return nxt.goal.gait
    waypoint = getattr(cp, "waypoint_id", None)
    nxt = next((s for s in flat if isinstance(s, NavStep) and s.waypointId == waypoint), None)
    return nxt.goal.gait if nxt is not None else None


def _approach_step(cp, steps: List[ProgramStep]) -> NavStep:
    """A continued part's walk back to its checkpoint's pose (0.0.46), as a
    route leg: the floor's version taken from the route's own legs there."""
    pose = cp.pose
    floor_id = str(pose.floor_index)
    map_hash = next((s.goal.map_hash for s in steps if isinstance(s, NavStep)
                     and s.goal.map_id == pose.map_id and s.goal.floor_id == floor_id), None)
    goal = NavGotoParams(x_m=pose.x_m, y_m=pose.y_m, yaw_rad=pose.yaw_rad, map_id=pose.map_id,
                         floor_id=floor_id, map_hash=map_hash, gait=_next_leg_gait(cp, steps))
    return NavStep(kind="navigate", blockId="approach", label=f"Walking back to {cp.label or cp.block_id}",
                   waypointId=cp.waypoint_id or cp.block_id, goal=goal, toleranceM=APPROACH_TOLERANCE_M,
                   maxSeconds=RETURN_MAX_S / 3.0, retries=APPROACH_RETRIES)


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


_DOOR_EVENT_MESSAGES = {
    "asked": "Asked at {label}",
    "through": "Through {label}",
    "gave_up": "{label} stayed shut, rerouting",
}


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
    # Why it is paused (ActiveRun.paused_for): "operator" or "blocked" (0.0.16),
    # or "estop" (0.0.33, pause_for_estop).
    paused_for: Optional[str] = None
    # A blocked pause's hand-back (ExecutorHost.hand_back), while it runs.
    hand_back: Optional[asyncio.Task] = None
    # The waypoint the run walked to last: its actions report it too.
    current_waypoint: Optional[str] = None
    background: Set[asyncio.Task] = field(default_factory=set)
    # The host was given the run's door prompts (run_extras): end_run_extras at the end.
    has_extras: bool = False
    # Battery return (0.0.46): None when the run has none.
    battery: Optional["_Battery"] = None
    # Walking home for the battery (ActiveRun.phase "battery_return"), the
    # walk's task, and whether it has arrived (then the part is ending).
    returning: bool = False
    return_task: Optional[asyncio.Task] = None
    arrived_home: bool = False
    # The command id of the walk home's RETURN in flight: on the walk home it
    # is the only mission command that may reach the robot (step_may_dispatch).
    home_command_id: Optional[str] = None
    # The walk home counts as running time for the cap, though the program's
    # gate is paused behind it: seconds walked so far, and since when.
    home_walk_s: float = 0.0
    home_walk_since: Optional[float] = None
    # The line said once the part has ended at home (battery_swap).
    after_end_line: Optional[Callable[[], Awaitable[object]]] = None
    # A continued part: where its program starts, and the walk back first.
    start_at: Optional[str] = None
    approach: Optional[NavStep] = None
    # The top-level steps, for the checkpoint after a skipped approach.
    steps: List[ProgramStep] = field(default_factory=list)
    # A continued part's checkpoint (runs.RunCheckpoint).
    resume_from: Optional[object] = None
    # Mission gait control (0.0.50): the run's overrides and the plan's
    # current level gait (run_gait.RunGait), the leg walking now, and whether
    # a Stairs step is under way (a level change then waits for level ground).
    gait: RunGait = field(default_factory=RunGait)
    leg: Optional["_LegInFlight"] = None
    on_stairs: bool = False
    # A route (any NavStep): SET_RUN_GAIT's level choice is for routes only.
    has_legs: bool = False


@dataclass
class _LegInFlight:
    """A leg attempt under way, for a mid-leg level change (0.0.50): the gait
    it walks in, and the event SET_RUN_GAIT sets to have it re-issued."""

    step: NavStep
    gait: Optional[str]
    change: asyncio.Event = field(default_factory=asyncio.Event)


@dataclass
class _PartPlan:
    """What START_MISSION's part params decided before the warm-up."""

    battery: Optional["_Battery"] = None
    start_at: Optional[str] = None
    approach: Optional[NavStep] = None
    skipped: List[Tuple[str, str]] = field(default_factory=list)


@dataclass
class _Battery:
    """A run's battery return: its START_MISSION params, its watch, and the
    route's picture (0.0.46)."""

    params: object  # runs.StartMissionPartParams
    watch: "BatteryWatch"
    steps: List[ProgramStep]
    home_xy: Tuple[float, float]
    # The first top-level step not yet finished (the checkpoint's step).
    cursor_block: Optional[str] = None
    published_decision: Optional[str] = None
    published_at: Optional[float] = None
    # What the legs finished in this part were predicted to cost, for k.
    predicted_pct: float = 0.0
    leg_cost: Dict[str, float] = field(default_factory=dict)
    # The walk-home length while walking: (when, metres or None, source).
    home_plan: Optional[Tuple[float, Optional[float], str]] = None
    home_plan_task: Optional[asyncio.Task] = None
    walk_checked_at: Optional[float] = None


class _Effects:
    """RunnerEffects for one run: program_runner's view of the bridge."""

    def __init__(self, ex: "MissionExecutor", run: _Run) -> None:
        self._ex = ex
        self._run = run
        # The last leg attempt's failure reason, for the wait that may follow
        # it (ActiveRun.waiting_reason, 0.0.58).
        self._last_leg_reason: Optional[str] = None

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

    async def navigate(self, step: NavStep) -> LegResult:
        ex, run = self._ex, self._run
        problem = ex._watch_problem()
        if problem is not None:
            # As send(): the watch's check runs before every leg too.
            await ex._end_for(run, problem)
            return LegResult("failed", problem)
        if run.battery is not None and not run.returning:
            # Battery return (0.0.46): the leg and then home must fit.
            verdict = await ex._before_leg(run, step)
            if verdict == "return":
                # The gate is paused for the walk home: the runner reads
                # this as a pause, and the leg is the checkpoint's step.
                return LegResult("failed", "battery_return")
            if verdict == "away":
                # No path home from the leg's end, and it leads further
                # from home: not started -- blocked, for a person to see.
                return LegResult("failed", "battery_no_path_home")
            if run.gate.paused or run.gate.stopped is not None:
                return LegResult("failed", "battery_check")
        result = await ex._navigate_in_gait(run, step)
        self._last_leg_reason = result.reason
        return result

    def block(self, step: NavStep, reason: str) -> None:
        """Pause the run as blocked at `step` -- synchronously, so the runner's
        wait_resumed() that follows waits -- then hand control back."""
        # A Stairs step has no waypointId (its landing pause, 2026-12-14).
        self._ex._pause_blocked(self._run, reason, block_id=step.blockId, label=step.label,
                                waypoint_id=getattr(step, "waypointId", None), redo_label=step.label)

    async def warm_up(self) -> None:
        await self._ex._host.warm_up()

    async def wait_localised(self, step: NavStep, timeout_s: float, may_continue: Callable[[], bool]) -> bool:
        """The host's wait, which also ends once a step of this run could no
        longer reach the robot (paused, stopped, or no longer the active run)."""
        ex, run = self._ex, self._run
        # Published while it lasts (0.0.58): the robot stands still, and the
        # console says what for and until when, instead of only "Running".
        ex._update(run, waiting_for="position", waiting_reason=self._last_leg_reason,
                   waiting_until=_iso_plus(ex._clock_iso(), timeout_s))
        try:
            return await ex._host.wait_localised(
                run.owner, timeout_s, lambda: may_continue() and ex.step_may_dispatch(run.owner))
        finally:
            # However it ends -- confirmed, timed out, paused, stopped, raised.
            ex._update(run, waiting_for=None, waiting_reason=None, waiting_until=None)

    async def leg_crossings(self, step: NavStep) -> list:
        """The leg split at the short flights its plan crosses (0.0.59;
        step_crossings): [] for a leg walked whole -- the run's approach, a
        host without crossings, or anything that goes wrong working it out
        (the leg then walks as before, and the supervisor still stops a walk
        that enters a stairs zone)."""
        ask = getattr(self._ex._host, "leg_crossings", None)
        if ask is None or step.blockId == "approach":
            return []
        try:
            return list(await ask(step))
        except Exception:
            logger.exception("working out the flights leg %s crosses failed; walking it whole", step.blockId)
            return []

    async def stairs(self, step, resume=None) -> StairsOutcome:
        ex, run = self._ex, self._run
        problem = ex._watch_problem()
        if problem is not None:
            # As send(): the watch's check runs before a flight too.
            await ex._end_for(run, problem)
            return StairsOutcome("cancelled", problem)
        return await ex._stairs_in_gait(run, step, resume)

    def log(self, entry: RunLogEntry) -> None:
        run = self._run
        # Track the step in flight before reporting, so whatever reacts to the
        # event already sees the step as started, or as finished.
        if entry.result == "started":
            run.in_flight = (entry.block_id, entry.label)
            if entry.waypoint_id is not None:
                run.current_waypoint = entry.waypoint_id
        elif run.in_flight is not None and run.in_flight[0] == entry.block_id:
            run.in_flight = None
        waypoint_id = entry.waypoint_id or run.current_waypoint
        run.reporter.emit(
            _LOG_TO_EVENT[entry.result],
            block_id=entry.block_id,
            message=entry.label,
            reason=entry.reason,
            snapshot_id=entry.snapshot_id,
            waypoint_id=waypoint_id,
        )
        if entry.result == "done" and entry.step_kind == "navigate":
            run.reporter.emit("arrived", block_id=entry.block_id, message=entry.label,
                              waypoint_id=entry.waypoint_id, position=entry.position)
        if entry.result == "started":
            # A (re)started step is no longer the one waiting to be redone.
            fields = dict(step_label=entry.label, block_id=entry.block_id, redo_step_label=None,
                          waypoint_id=waypoint_id)
            if entry.step_kind in LEAF_STEP_KINDS:
                fields["step_kind"] = entry.step_kind
            self._ex._update(run, **fields)

    def highlight(self, block_id: Optional[str]) -> None:
        if block_id is not None:
            self._ex._update(self._run, block_id=block_id)

    def on_redo(self, step: Union[CommandStep, WaitStep, WaitUntilStep, NavStep]) -> None:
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
        drive_floor_battery_pct: float = 5.0,
    ) -> None:
        self._host = host
        # SAFETY_DRIVE_FLOOR_BATTERY_PCT (0.0.46): the walk home for a battery
        # swap is drive-home work, allowed down to it.
        self._drive_floor_pct = drive_floor_battery_pct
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
        # The last run's gait overrides (0.0.50), for a continued part of it.
        self._carried_gait: Optional[Tuple[str, RunGait]] = None
        # Whether the host's stairs() takes the gaits (an older fake does not).
        self._stairs_takes_gaits: Optional[bool] = None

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
        """A run exists and is not paused -- or is walking home for its
        battery (0.0.46). Feeds heartbeat's `mission_active`."""
        run = self._run
        return run is not None and (not run.gate.paused or self._walking_home(run))

    @staticmethod
    def _walking_home(run: _Run) -> bool:
        """`run` walks home for its battery now: not paused for an E-Stop or a
        person, not arrived, not ended (0.0.46)."""
        return (run.returning and run.paused_for is None and not run.arrived_home
                and run.gate.stopped is None)

    def walks_home(self, owner: str) -> bool:
        """`owner` (mission:<run_id>) is the active run walking home for its
        battery: command_sender lets its RETURN through (0.0.46)."""
        run = self._run
        return run is not None and run.owner == owner and self._walking_home(run)

    def resume_drives_home(self, run_id: str) -> bool:
        """RESUME {run_id} would continue a walk home for the battery that an
        E-Stop paused (0.0.46): the gate judges it drive-home work."""
        run = self._run
        return (run is not None and run.run_id == run_id and run.returning and not run.arrived_home
                and run.paused_for == "estop" and run.gate.stopped is None)

    def nav_purpose(self, owner: str) -> Optional[str]:
        """NavGoalStatus.purpose for `owner`'s goal (0.0.46):
        "battery_return" walking home, "approach" walking back to a
        checkpoint, else None (the command's own)."""
        run = self._run
        if run is None or run.owner != owner:
            return None
        if run.returning:
            return "battery_return"
        if run.active.phase == "approach":
            return "approach"
        return None

    @property
    def has_run(self) -> bool:
        """A run exists, running or paused, or a start is still warming up.
        RETURN is refused REJECTED_RUN_ACTIVE while this is True (0.0.33): a
        paused run -- an E-Stop pause lets go of the mission's hold -- would
        otherwise leave nothing on the bridge stopping a walk home under it."""
        return self._run is not None or self._pending is not None

    def step_may_dispatch(self, owner: str, command=None) -> bool:
        """Whether a step sent as `owner` (mission:<run_id>) may still reach
        the robot: its run is the active one, not paused and not stopped.

        command_sender asks this synchronously next to the safety approval and
        the motion-epoch capture (final review C1). It is sound because
        pause_for_operator(), pause_for_estop(), stop() and the time-cap
        watchdog all flip the gate (pause / stop) BEFORE motion is cut: a step that passes this
        check captures the epoch before the cut, and is then cancelled by it.
        """
        run = self._run
        if self._pending is not None or run is None or run.owner != owner or run.gate.stopped is not None:
            return False
        if self._walking_home(run):
            # The walk home for the battery (0.0.46): only its own goal -- the
            # RETURN, and that goal resumed or resolved by the nav stack under
            # the same id. Every program step waits, as on a paused run.
            return _is_home_command(command, run.home_command_id)
        return not run.gate.paused

    def stairs_unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        """Why this bridge cannot walk a flight (START_MISSION refuses a program
        with a Stairs step on it), or None. A host without stairs cannot."""
        ask = getattr(self._host, "stairs_unsupported_reason", None)
        if ask is None:
            return NoStairsTraversal().unsupported_reason(robot_type)
        return ask(robot_type)

    def _update(self, run: _Run, **fields) -> None:
        """Replace `run.active` with these fields changed; on_change() if anything did."""
        if all(getattr(run.active, k) == v for k, v in fields.items()):
            return
        # A copy, not a mutation: a caller holding the old ActiveRun keeps a
        # consistent snapshot.
        run.active = run.active.model_copy(update=fields)
        if run is self._run:
            self._on_change()

    # --- mission gait control (0.0.50) -----------------------------------------
    def walk_gait(self, owner: str) -> Optional[str]:
        """The level gait of a walk the bridge builds for `owner`'s run itself
        -- the walk home (RETURN) -- or of a leg naming none: the override,
        else the plan's current level gait. None for anyone else, or before
        the run has a level gait (the walk's own default then)."""
        run = self._run
        if run is None or run.owner != owner:
            return None
        return run.gait.current_level()

    def _carried_gait_for(self, run_id: str, part: int) -> RunGait:
        """The overrides a part starts with: a continued part (part > 1) of
        the run that ended last keeps them; anything else starts clean."""
        carried = self._carried_gait
        if part > 1 and carried is not None and carried[0] == run_id:
            return carried[1].copy()
        return RunGait()

    def _may_apply_gait(self, run: _Run) -> bool:
        """A gait change may be applied now: the run walks (not paused, not
        stopped), the E-Stop is not latched and the mission holds control.
        Otherwise it is only stored, for the next walking step -- the redo
        after a resume included."""
        return (run is self._run and not run.gate.paused and run.gate.stopped is None
                and not self._host.estop_active() and self._host.control_owner() == run.owner
                and callable(getattr(self._host, "stop_leg", None)))

    def set_run_gait(self, params) -> None:
        """SET_RUN_GAIT (commands.SetRunGaitParams: `level`, `back_to_plan`):
        store the level override on the active run and publish it. A level
        change during a leg re-issues the leg in the new gait
        (_navigate_in_gait) when it may be applied now; during a Stairs step
        it waits for the level ground past the staircase (gait_pending) --
        never applied on a flight or a landing. Stairs are always RL: there
        is no stairs gait to change.
        Never a set_state from here. Raises MissionRejected for another run
        (nothing stored) and for a level change on a program run."""
        run = self._run
        if run is None or run.run_id != params.run_id:
            raise MissionRejected("REJECTED_RUN_UNKNOWN",
                                  f"run {params.run_id} is not the active run on this robot; nothing was changed")
        if params.level is not None and not run.has_legs:
            raise MissionRejected("REJECTED_PROGRAM_RUN_GAIT",
                                  "a program has no walking legs; its gait comes from its own steps")
        level_changed = params.level is not None or params.back_to_plan
        run.gait.set(params.level, params.back_to_plan)
        if run.on_stairs and level_changed:
            run.gait.pending = run.gait.current_level()
        leg = run.leg
        if (leg is not None and level_changed and run.gait.level_for(leg.step.goal.gait) != leg.gait
                and self._may_apply_gait(run)):
            leg.change.set()
        logger.info("run %s: gait override level=%s%s", run.run_id, run.gait.level_override,
                    " (waiting for level ground)" if run.gait.pending else "")
        self._publish_gait(run)

    def _publish_gait(self, run: _Run, **fields) -> None:
        self._update(run, gait_override=run.gait.level_override, gait_pending=run.gait.pending, **fields)

    async def _navigate_in_gait(self, run: _Run, step: NavStep) -> LegResult:
        """One attempt at a leg in the run's gait for it (override, else the
        leg's own). A level change mid-leg (set_run_gait) ends the attempt --
        the robot stands, the host's stop_leg -- and walks the same leg again
        in the new gait, from where the robot stands (a drawn path trimmed),
        within what is left of the leg's maxSeconds. The runner never sees
        it: no retry counted, no pause. If the run was paused, stopped or
        E-Stopped meanwhile the ended attempt is the answer, for the runner
        to redo after the resume, in the gait stored by then."""
        loop = asyncio.get_running_loop()
        deadline = loop.time() + step.maxSeconds
        if step.blockId != "approach":
            run.gait.plan_level = step.goal.gait
        self._publish_gait(run, planned_gait=step.goal.gait)
        current = step
        try:
            while True:
                gait = run.gait.level_for(step.goal.gait)
                leg = _LegInFlight(current, gait)
                run.leg = leg
                walk = current.model_copy(update={"goal": current.goal.model_copy(update={"gait": gait})})
                task = asyncio.ensure_future(self._host.navigate(walk, run.owner))
                while True:
                    changed = asyncio.ensure_future(leg.change.wait())
                    try:
                        await asyncio.wait({task, changed}, return_when=asyncio.FIRST_COMPLETED)
                    except asyncio.CancelledError:
                        task.cancel()
                        changed.cancel()
                        raise
                    if task.done():
                        changed.cancel()
                        return LegResult(*task.result())
                    leg.change.clear()
                    if not self._may_apply_gait(run):
                        # Paused or E-Stopped since: the cut is theirs.
                        return LegResult(*await self._leg_end(task, stop=False))
                    if run.gait.level_for(step.goal.gait) != gait:
                        break
                    # Changed back before this woke: the walk goes on.
                await self._host.stop_leg("gait_change")
                ended = await self._leg_end(task)
                if ended.outcome == "arrived" or not self._may_apply_gait(run):
                    return ended
                left = deadline - loop.time()
                if left <= 0:
                    return LegResult("failed", "leg_timeout", ended.position)
                goal = current.goal
                path = getattr(goal, "path", None)
                here = self._here()
                if path and here is not None:
                    goal = goal.model_copy(update={"path": trim_path(path, here) or None})
                current = current.model_copy(update={"goal": goal, "maxSeconds": left})
                logger.warning("run %s: %s re-issued in %s (gait changed mid-leg), %.0f s left", run.run_id,
                               step.label, run.gait.level_for(step.goal.gait), left)
        finally:
            run.leg = None

    async def _leg_end(self, task: asyncio.Future, stop: bool = True) -> LegResult:
        """The attempt's answer. `stop`: it was stopped for a gait change, and
        is stopped again every LEG_STOP_RECHECK_S while it has not ended -- a
        stop that landed before the goal was registered (the walk still
        standing up or switching) is ended by the next. Cancelled (the run's
        task): the attempt is cancelled too."""
        try:
            while True:
                done, _pending = await asyncio.wait({task}, timeout=LEG_STOP_RECHECK_S if stop else None)
                if done:
                    return LegResult(*task.result())
                await self._host.stop_leg("gait_change")
        except asyncio.CancelledError:
            task.cancel()
            raise

    async def _stairs_in_gait(self, run: _Run, step, resume=None) -> StairsOutcome:
        """One attempt at a Stairs step -- walked in RL, always (the traversal's
        own STAIRS_GAIT; nothing here chooses it) -- left in the run's level
        gait, read live at the exit (pending_level_gait), so a level change
        made on the stairs is applied on the level ground past them.
        `resume` (stairs_step RESUME ON A LANDING) only when set: a host that
        predates it still takes (step, owner, may_continue)."""
        run.on_stairs = True
        kwargs = {} if resume is None else {"resume": resume}
        if self._stairs_takes_gaits is None:
            try:
                params = inspect.signature(self._host.stairs).parameters
                self._stairs_takes_gaits = "pending_level_gait" in params or any(
                    p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values())
            except (TypeError, ValueError):
                self._stairs_takes_gaits = False
        if self._stairs_takes_gaits:
            kwargs.update(level_gait=run.gait.current_level(), pending_level_gait=run.gait.current_level)
        try:
            return as_outcome(await self._host.stairs(
                step, run.owner, lambda: self.step_may_dispatch(run.owner), **kwargs))
        finally:
            run.on_stairs = False
            run.gait.pending = None
            self._publish_gait(run)

    # --- start ---------------------------------------------------------------
    async def start(self, run_id: str, steps: List[ProgramStep], max_duration_s: Optional[float],
                    doors=(), voice_lines=None, part=None) -> None:
        """`doors` (nav_doors.Door, parsed) and `voice_lines` ({key: clip_id})
        are the run's door prompts (0.0.43): handed to the host's run_extras
        once the run holds control, let go by end_run_extras at its end. A host
        without them (tests, older fakes) runs the program without prompts.

        `part` (runs.StartMissionPartParams, 0.0.46): the run's battery return
        and, for a part after the first, where it continues. None: as before.
        Its checks -- the cursor, whether the checkpoint can be walked to, the
        battery for the first leg and home -- all come before the warm-up, so
        a refusal never stands the robot up."""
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
        # The part's checks (several path lengths from the relay) and the
        # warm-up both await, and stop(), abort() and a take-over can all land
        # meanwhile. They mark this pending start, which is checked after
        # each -- before anything stands up, and before control is claimed.
        pending = _PendingStart(run_id)
        self._pending = pending
        try:
            plan = await self._plan_part(part, steps) if part is not None else None
            self._refuse_if_interrupted(pending)
            await self._host.warm_up()
        finally:
            self._pending = None
        self._refuse_if_interrupted(pending)

        # Everything that can fail is made before control is claimed, so a
        # failure here leaves no mission holding the robot.
        reporter = self._reporter_factory(run_id)
        number = part.part if part is not None else 1
        if part is not None and (part.part > 1 or part.seq_start > 0):
            reporter.start_part(part.part, part.seq_start)
        # The gate is made now because active_seconds() counts from construction.
        gate = RunGate(self._clock, sleep=self._sleep)
        active = ActiveRun(run_id=run_id, status="running", started_at=self._clock_iso())
        if number > 1:
            active = active.model_copy(update={"part": number})
        run = _Run(
            run_id=run_id,
            owner=owner,
            gate=gate,
            reporter=reporter,
            flush_stop=asyncio.Event(),
            active=active,
            steps=list(steps),
        )
        run.gait = self._carried_gait_for(run_id, number)
        run.has_legs = any(isinstance(s, NavStep) for s in _flat(steps))
        first_leg = next((s for s in _flat(steps) if isinstance(s, NavStep)), None)
        run.active = run.active.model_copy(update={
            "planned_gait": first_leg.goal.gait if first_leg is not None else None,
            "gait_override": run.gait.level_override})
        if plan is not None:
            run.battery, run.start_at, run.approach = plan.battery, plan.start_at, plan.approach
            run.resume_from = part.resume_from
            if run.approach is not None:
                run.active = run.active.model_copy(update={
                    "phase": "approach", "step_label": run.approach.label, "step_kind": "navigate",
                    "waypoint_id": part.resume_from.waypoint_id})
        flush = asyncio.create_task(reporter.flush_forever(run.flush_stop))
        self._flush_tasks.add(flush)
        flush.add_done_callback(self._flush_tasks.discard)

        self._host.acquire_control(owner)
        try:
            self._run = run
            if number > 1:
                # A continued part (0.0.46): never a second run_started.
                reporter.emit("part_started", message=f"from {part.resume_from.label or part.resume_from.block_id}",
                              block_id=run.start_at, waypoint_id=part.resume_from.waypoint_id)
                for waypoint_id, label in plan.skipped:
                    reporter.emit("task_skipped", waypoint_id=waypoint_id, message=label,
                                  reason="checkpointUnreachable")
            else:
                reporter.emit("run_started")
            extras = getattr(self._host, "run_extras", None)
            if extras is not None:
                run.has_extras = True
                try:
                    extras(tuple(doors or ()), voice_lines)
                except Exception:
                    # Door prompts are never a reason not to run the program.
                    logger.exception("mission run %s: its door prompts could not be set up", run_id)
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
            halted = None
            if run.approach is not None:
                halted = await self._approach(run, steps)
            if halted is not None:
                result, reason = halted
            else:
                kwargs = {}
                if run.start_at is not None:
                    kwargs["start_at"] = run.start_at
                if run.battery is not None:
                    kwargs["on_step_done"] = lambda step, nxt: self._step_done(run, step, nxt)
                outcome = await run_program(steps, _Effects(self, run), run.gate, **kwargs)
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
        self._carried_gait = (run.run_id, run.gait.copy())
        plan_task = run.battery.home_plan_task if run.battery is not None else None
        for t in (run.watchdog, run.resume_task, run.watch, run.return_task, plan_task):
            if t is not None and not t.done() and t is not asyncio.current_task():
                t.cancel()
        run.reporter.emit("run_ended", result=result, reason=reason)
        end_extras = getattr(self._host, "end_run_extras", None)
        if run.has_extras and end_extras is not None:
            try:
                end_extras()
            except Exception:
                logger.exception("mission run %s: letting go of its door prompts failed", run.run_id)
        # Only our own hold: if an operator took over (paused, then stopped),
        # the robot stays theirs.
        if self._host.control_owner() == run.owner:
            self._host.release_control()
            # The operator whose control the run took at its start gets it
            # back (operator, 2026-12-13): no Take control after every run.
            hand_back = getattr(self._host, "after_run_released", None)
            if hand_back is not None:
                try:
                    hand_back(run.run_id)
                except Exception:
                    logger.exception("mission run %s: handing control back failed", run.run_id)
        if self._run is run:
            self._run = None
        self._on_change()
        if run.after_end_line is not None:
            # Said after the part has ended, never cancelled with it.
            self._speak_detached(run.after_end_line)
        # Let the flush loop drain and stop. It is not awaited: with the cloud
        # down it keeps retrying until run_ended is delivered.
        run.flush_stop.set()

    # --- door prompts (0.0.43) -------------------------------------------------
    def door_event(self, kind: str, label: str) -> None:
        """NavGoalController.on_door_event: a line in the run's log. Outside a
        run (a tap-to-walk goal) there is no log, and nothing is written."""
        run = self._run
        if run is None:
            return
        message = _DOOR_EVENT_MESSAGES.get(kind)
        if message is None:
            return
        run.reporter.emit("alert", message=message.format(label=label))

    async def _watchdog(self, run: _Run, max_duration_s: float) -> None:
        while run.gate.stopped is None:
            await self._sleep(WATCHDOG_TICK_S)
            if run.gate.stopped is not None:
                return
            if run.gate.active_seconds() + self._home_walk_seconds(run) > max_duration_s:
                # As stop(): a resume still warming up is the mission's motion
                # and is cut; while genuinely paused the operator is driving,
                # and that motion is theirs (final review M3). The cap counts
                # running time only, but a pause can land between two ticks
                # with the cap already passed.
                resume = run.resume_task
                resuming = resume is not None and not resume.done()
                # The walk home for the battery is the mission's motion too.
                paused = run.gate.paused and not self._walking_home(run)
                if resuming:
                    resume.cancel()
                self._cancel_return(run)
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
            if run.battery is not None:
                self._record_battery(run.battery)
            problem = self._watch_problem()
            if problem is not None:
                if run.returning:
                    # On the walk home (0.0.46): under 15 % is expected there.
                    if await self._return_problem(run, problem):
                        return
                    continue
                await self._end_for(run, problem)
                if run.returning and run.gate.stopped is None and self._run is run:
                    continue  # a low battery sent it home: keep watching the walk
                return
            if run.battery is not None and not run.returning:
                await self._walking_check(run)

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
        b = run.battery
        if b is not None:
            # Battery return (0.0.46, Part F decision 5): under 15 % it walks
            # home when home is affordable above the drive floor; otherwise,
            # and for an unknown reading, it lies down where it is -- the
            # checkpoint saved either way. An operator's pause is theirs:
            # only the run ends, with its checkpoint.
            if run.returning:
                return
            if reason == "lowBattery" and run.paused_for != "operator":
                affordable, est = await self._home_affordable(run)
                if self._run is not run or run.gate.stopped is not None or run.returning:
                    return
                if affordable:
                    await self._return_for_battery(run, "lowBattery", est)
                    return
            if b.cursor_block is not None:
                self._emit_checkpoint(run, b.cursor_block, reason)
        result = "suspended" if b is not None else "aborted"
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
        run.gate.stop(reason, result)
        if not (resuming or not paused):
            # Paused: the robot is the operator's -- unless the robot paused
            # it as blocked, or an E-Stop did (2026-11-26), and nobody holds
            # it, when nobody would lie it down. Under the latch nothing is
            # laid down (below); after its release the robot is already
            # lying at `ready`, and the safe-stop target moves nothing.
            if not (run.paused_for in ("blocked", "estop") and self._host.control_owner() is None):
                return
            if run.hand_back is not None and not run.hand_back.done():
                await asyncio.shield(run.hand_back)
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
        paused = run.gate.paused and not self._walking_home(run)
        if resuming:
            resume.cancel()
        self._cancel_return(run)
        run.gate.stop(reason, "aborted")
        if resuming or not paused:
            # Shielded: _finish cancels the watch task this runs in.
            await asyncio.shield(self._host.stop_motion(reason))

    def _refuse_if_interrupted(self, pending: _PendingStart) -> None:
        """A stop, an E-Stop or a take-over landed while the start awaited."""
        if pending.stop_reason == "estop" or self._host.estop_active():
            raise MissionRejected("REJECTED_ESTOP", "E-Stop was pressed while the run was starting")
        if pending.stop_reason is not None:
            raise MissionRejected(
                "REJECTED_STOPPED", f"the run was stopped while starting ({pending.stop_reason})")
        holder = self._host.control_owner()
        if pending.taken_over or holder is not None:
            raise MissionRejected(
                "REJECTED_CONTROL_HELD", f"control was taken while the run was starting ({holder})")

    # --- battery return (0.0.46) ---------------------------------------------
    async def _plan_part(self, part, steps: List[ProgramStep]) -> _PartPlan:
        """START_MISSION's part params, checked before the warm-up: a
        continued part's cursor and whether its checkpoint can be walked to
        (else the next waypoint that can), and -- with battery return on --
        whether the battery covers the first leg and the walk home."""
        plan = _PartPlan()
        if part.part > 1:
            cp = part.resume_from
            frames = cp.cursor.frames
            if _rc is None or len(frames) != 1 or _rc.index_of(steps, frames[0].block_id) is None:
                raise MissionRejected("REJECTED_INVALID_PROGRAM", "resume_from needs a program cursor (stage 1b)")
            plan.start_at = frames[0].block_id
            if cp.pose is not None:
                if await self._reachable((cp.pose.x_m, cp.pose.y_m)):
                    plan.approach = _approach_step(cp, steps)
                else:
                    found = await self._next_reachable(steps, plan.start_at, cp)
                    if found is None:
                        raise MissionRejected(
                            "REJECTED_CHECKPOINT_UNREACHABLE",
                            f"no path to {cp.label or cp.block_id} or to any later waypoint")
                    plan.start_at, plan.skipped = found
        on = (part.battery_return_on and self._min_battery_pct > 0 and _rc is not None
              and BatteryWatch is not None and _rc.is_route(steps))
        if not on:
            return plan
        home = part.home
        watch = BatteryWatch(part.energy_profile, part.battery, self._clock, self._clock_iso)
        b = _Battery(params=part, watch=watch, steps=list(steps), home_xy=(home.x_m, home.y_m),
                     cursor_block=plan.start_at or steps[0].blockId)
        self._record_battery(b)
        pct = watch.pct()
        if pct is not None:
            est = await self._first_leg_estimate(b, plan)
            if est is not None and est.decision == "return_now":
                raise MissionRejected(
                    "REJECTED_BATTERY_RETURN", f"{pct:.0f}% cannot cover the first leg and the walk home")
        plan.battery = b
        return plan

    async def _first_leg_estimate(self, b: _Battery, plan: _PartPlan):
        """The before-leg estimate for a part's first leg: the walk back to
        the checkpoint (when there is one) plus the leg, then home."""
        steps = b.steps
        start = _rc.index_of(steps, plan.start_at) if plan.start_at is not None else 0
        legs = _rc.legs_from(steps, start or 0)
        if not legs:
            return None
        nav = steps[legs[0]]
        origin = None
        approach_m: Optional[float] = 0.0
        if plan.approach is not None:
            origin = (plan.approach.goal.x_m, plan.approach.goal.y_m)
            approach_m, _ = await self._path_m(origin, None)
        leg_m, _ = await self._path_m((nav.goal.x_m, nav.goal.y_m), origin)
        home_m, source = await self._home_after(b, nav)
        next_m = None if approach_m is None or leg_m is None else approach_m + leg_m
        return b.watch.before_leg(next_m, _rc.action_seconds(steps, legs[0]), home_m, source)

    async def _reachable(self, goal: Tuple[float, float]) -> bool:
        """False only when the planner and the grid both found no way."""
        answer = await self._plan(goal, None)
        return not (answer is not None and getattr(answer, "unreachable", False))

    async def _next_reachable(self, steps: List[ProgramStep], block: str, cp):
        """(the first later step that can be walked to, the waypoints passed
        over) or None: the legs from the checkpoint's own on, in order. A
        checkpoint at a waypoint's actions skips that waypoint first."""
        start = _rc.index_of(steps, block)
        if start is None:
            return None
        skipped: List[Tuple[str, str]] = []
        if not _rc.is_leg_group(steps, block):
            skipped.append((cp.waypoint_id or block, cp.label or block))
        for index in _rc.legs_from(steps, start):
            nav = steps[index]
            if await self._reachable((nav.goal.x_m, nav.goal.y_m)):
                return _rc.leg_group_head(steps, index), skipped
            skipped.append((nav.waypointId, nav.label))
        return None

    async def _plan(self, goal: Tuple[float, float], start: Optional[Tuple[float, float]]):
        ask = getattr(self._host, "plan_length", None)
        if ask is None:
            return None
        try:
            return await ask(goal, start)
        except asyncio.CancelledError:
            raise
        except Exception:  # noqa: BLE001 -- a length not known, never a refusal
            logger.exception("planning a path length failed")
            return None

    async def _path_m(self, goal: Tuple[float, float], start: Optional[Tuple[float, float]]):
        """(metres, PathSource) from `start` (None: the robot) to `goal`: the
        relay's planner or grid, else a straight line x 1.5; (None, "none")
        when no way exists or nothing is known of where the robot is."""
        answer = await self._plan(goal, start)
        if answer is not None:
            if answer.length_m is not None:
                return float(answer.length_m), answer.source
            if getattr(answer, "unreachable", False):
                return None, "none"
        origin = start if start is not None else self._here()
        if origin is None or rough_length_m is None:
            return None, "none"
        return rough_length_m(goal[0] - origin[0], goal[1] - origin[1]), "straight_line"

    async def _home_after(self, b: _Battery, nav: NavStep):
        """From a leg's end to home: the backend's grid length, else planned."""
        known = b.params.home_paths_m.get(nav.waypointId)
        if known is not None:
            return float(known), "backend_grid"
        return await self._path_m(b.home_xy, (nav.goal.x_m, nav.goal.y_m))

    def _here(self) -> Optional[Tuple[float, float]]:
        where = getattr(self._host, "position_xy", None)
        try:
            return where() if where is not None else None
        except Exception:  # noqa: BLE001 -- not known
            return None

    def _record_battery(self, b: _Battery) -> None:
        robot = self._host.robot()
        if robot is not None:
            b.watch.record(robot.battery_percent, robot.sdk_state not in LYING_SDK_STATES)

    def _battery_pct(self, run: _Run) -> Optional[float]:
        pct = run.battery.watch.pct() if run.battery is not None else None
        if pct is None:
            robot = self._host.robot()
            pct = robot.battery_percent if robot is not None else None
        return pct

    def _publish_estimate(self, run: _Run, est) -> None:
        """ActiveRun.battery: on a change of decision, else at most every
        ESTIMATE_PUBLISH_S."""
        b = run.battery
        now = self._clock()
        if (est.decision != b.published_decision or b.published_at is None
                or now - b.published_at >= ESTIMATE_PUBLISH_S):
            b.published_decision, b.published_at = est.decision, now
            self._update(run, battery=est)

    def _emit_checkpoint(self, run: _Run, block: str, reason: str):
        """A `checkpoint` event: `block` is the first step not yet finished."""
        b = run.battery
        seq = getattr(run.reporter, "next_seq", 0)
        cp = _rc.checkpoint_for(b.steps, block, seq=seq, at=self._clock_iso(), part=run.active.part,
                                reason=reason, battery_pct=self._battery_pct(run))
        if cp is not None:
            run.reporter.emit("checkpoint", checkpoint=cp, block_id=cp.block_id, waypoint_id=cp.waypoint_id,
                              battery_pct=cp.battery_pct)
        return cp

    def _step_done(self, run: _Run, step: ProgramStep, next_block: Optional[str]) -> None:
        """A top-level step finished: k learns what its leg cost, and the
        next step becomes the checkpoint."""
        b = run.battery
        if b is None or self._run is not run:
            return
        if isinstance(step, NavStep):
            cost = b.leg_cost.pop(step.blockId, None)
            if cost is not None:
                b.predicted_pct += cost
                b.watch.note_used(b.predicted_pct)
        b.cursor_block = next_block
        if next_block is not None:
            self._emit_checkpoint(run, next_block, "step")

    async def _before_leg(self, run: _Run, step: NavStep) -> str:
        """Before a leg: "go", "return" (walking home now), or "away" (no
        path home from the leg's end, and it leads further from home)."""
        b = run.battery
        self._record_battery(b)
        here = self._here()
        goal = (step.goal.x_m, step.goal.y_m)
        next_m, _ = await self._path_m(goal, None)
        index = _rc.index_of(b.steps, step.blockId)
        action_s = _rc.action_seconds(b.steps, index) if index is not None else 0.0
        home_m, source = await self._home_after(b, step)
        if self._run is not run or run.gate.stopped is not None or run.gate.paused:
            return "go"
        est = b.watch.before_leg(next_m, action_s, home_m, source)
        self._publish_estimate(run, est)
        if est.decision == "return_now":
            await self._return_for_battery(run, "battery", est)
            return "return"
        if home_m is None and here is not None:
            hx, hy = b.home_xy
            if math.hypot(goal[0] - hx, goal[1] - hy) > math.hypot(here[0] - hx, here[1] - hy):
                logger.warning("run %s: no path home from %s, which is further from home; not starting it",
                               run.run_id, step.label)
                return "away"
        if next_m is not None:
            b.leg_cost[step.blockId] = b.watch.cost(next_m, action_s)
        return "go"

    async def _walking_check(self, run: _Run) -> None:
        """Every WALK_CHECK_S while a leg walks: is home still affordable?"""
        b = run.battery
        if run.gate.paused or run.in_flight is None or run.active.step_kind != "navigate":
            return
        now = self._clock()
        if b.walk_checked_at is not None and now - b.walk_checked_at < WALK_CHECK_S:
            return
        b.walk_checked_at = now
        self._refresh_home_plan(run)
        if b.home_plan is None:
            return
        _, home_m, source = b.home_plan
        est = b.watch.walking(home_m, source)
        self._publish_estimate(run, est)
        if est.decision == "return_now":
            await self._return_for_battery(run, "battery", est)

    def _refresh_home_plan(self, run: _Run) -> None:
        """Plan here -> home in the background, at most every
        HOME_PLAN_EVERY_S: the watch never waits for the relay."""
        b = run.battery
        if b.home_plan_task is not None and not b.home_plan_task.done():
            return
        if b.home_plan is not None and self._clock() - b.home_plan[0] < HOME_PLAN_EVERY_S:
            return

        async def plan() -> None:
            metres, source = await self._path_m(b.home_xy, None)
            b.home_plan = (self._clock(), metres, source)

        b.home_plan_task = asyncio.ensure_future(plan())

    async def _home_affordable(self, run: _Run):
        """(home is reachable above the drive floor from here, the estimate)."""
        b = run.battery
        robot = self._host.robot()
        pct = robot.battery_percent if robot is not None else None
        metres, source = await self._path_m(b.home_xy, None)
        est = b.watch.walking(metres, source)
        if pct is None or metres is None:
            return False, est
        need = max(1.0, b.params.battery.margin) * b.watch.cost(metres)
        return pct - need >= self._drive_floor_pct, est

    async def _return_for_battery(self, run: _Run, reason: str, est=None) -> None:
        """Save the checkpoint and walk home (spec §C.4). Running: the program
        is paused as a take-over pauses it (its step cut, to be redone from
        the checkpoint), then the walk goes on RETURN's path under the
        mission's hold. Paused by an E-Stop: only stored -- nothing moves
        under the latch; RESUME walks home. Blocked: once the hand-back has
        let go, the mission takes the robot back and walks home."""
        if self._run is not run or run.gate.stopped is not None or run.returning:
            return
        b = run.battery
        if est is None:
            plan = b.home_plan
            est = b.watch.walking(plan[1], plan[2]) if plan is not None else b.watch.walking(None, "none")
        cp = self._emit_checkpoint(run, b.cursor_block, reason) if b.cursor_block is not None else None
        run.returning = True
        run.reporter.emit("battery_return_started", battery_pct=self._battery_pct(run), estimate=est,
                          waypoint_id=cp.waypoint_id if cp is not None else None,
                          message=cp.label if cp is not None else None)
        b.published_decision, b.published_at = est.decision, self._clock()
        logger.warning("run %s: walking home for the battery (%s, %s%%)", run.run_id, reason,
                       self._battery_pct(run))
        if run.paused_for == "estop":
            self._update(run, phase="battery_return", battery=est)
            return
        resume = run.resume_task
        if resume is not None and not resume.done() and resume is not asyncio.current_task():
            resume.cancel()
        blocked = run.paused_for == "blocked"
        run.gate.pause()
        run.paused_by = run.paused_for = None
        self._update(run, status="running", paused_for=None, pause_reason=None, phase="battery_return",
                     battery=est, step_label="Home", step_kind="navigate", waypoint_id=None,
                     redo_step_label=cp.label if cp is not None else None)
        self._say(run, "battery_return")
        if blocked:
            await self._await_hand_back(run)
            if self._host.control_owner() is None:
                self._host.acquire_control(run.owner)
        else:
            await self._host.stop_motion("battery return")
        if self._run is not run or not self._walking_home(run):
            return
        run.home_walk_since = self._clock()
        run.return_task = asyncio.create_task(self._walk_home(run))

    def _return_seconds(self, b: _Battery) -> float:
        metres = b.home_plan[1] if b.home_plan is not None else None
        if metres is None:
            here = self._here()
            if here is not None and rough_length_m is not None:
                metres = rough_length_m(here[0] - b.home_xy[0], here[1] - b.home_xy[1])
        if metres is None:
            return RETURN_MAX_S / 3.0
        walk = metres / b.watch.profile.return_speed_mps * RETURN_TIME_FACTOR + 60.0
        return min(RETURN_MAX_S, max(RETURN_MIN_S, walk))

    async def _walk_home(self, run: _Run) -> None:
        """The walk home, tried again RETURN_RETRIES times; then the part
        ends batteryReturnBlocked, lying down where it is."""
        b = run.battery
        walk = getattr(self._host, "walk_home", None)
        attempt = 0
        while self._run is run and self._walking_home(run):
            if walk is None:
                await self._return_failed(run, "batteryReturnBlocked", "this bridge cannot walk home")
                return
            run.home_command_id = f"{run.owner}-home-{uuid.uuid4().hex[:8]}"
            try:
                leg = LegResult(*await walk(b.params.home, run.owner, self._return_seconds(b),
                                            command_id=run.home_command_id))
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # noqa: BLE001 -- never an arrival
                logger.exception("run %s: the walk home raised", run.run_id)
                leg = LegResult("failed", f"walk_home_error: {exc!r}")
            if self._run is not run or not self._walking_home(run):
                return
            if leg.outcome == "arrived":
                await self._arrive_home(run)
                return
            if self._host.estop_active():
                return  # pause_for_estop holds the walk; RESUME walks again
            if _no_motion_reason(leg.reason):
                # Fallen, someone else's hold, the remote in use: nothing is
                # sent to the robot, as _end_cutting_motion does not.
                await self._return_failed(run, "batteryReturnBlocked", leg.reason, lie_down=False)
                return
            ended_by_battery = _RETURN_BATTERY_REASONS.get(leg_reason_key(leg.reason))
            if ended_by_battery is not None:
                await self._return_failed(run, ended_by_battery, leg.reason)
                return
            action, _ = leg_disposition(leg.reason)
            attempt += 1
            if action == "abort" or attempt > RETURN_RETRIES:
                await self._return_failed(run, "batteryReturnBlocked", leg.reason or "unknown")
                return
            run.reporter.emit("alert", message="Walking home for battery: trying again", reason=leg.reason)
            await self._sleep(RETURN_RETRY_WAIT_S * attempt)

    async def _arrive_home(self, run: _Run) -> None:
        """Home: lie down (`ready`, never `passive`), let go, ask for a swap,
        and end the part suspended / batteryReturn."""
        run.arrived_home = True
        if not self._host.estop_active():
            run.lie_down = asyncio.ensure_future(self._host.lie_down("battery return: home"))
            try:
                await asyncio.shield(run.lie_down)
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # noqa: BLE001
                logger.exception("lying down at home on run %s failed", run.run_id)
                run.reporter.emit("alert", message=f"battery return: lying down failed: {exc}")
        self._release_own_hold(run)
        # The events first: a battery pulled during the line must not lose
        # them. The line is said once the part has ended (_finish).
        run.reporter.emit("battery_return_arrived", battery_pct=self._battery_pct(run))
        run.after_end_line = self._line("battery_swap")
        run.gate.stop("batteryReturn", "suspended")

    async def _return_failed(self, run: _Run, reason: str, message: Optional[str],
                             lie_down: bool = True) -> None:
        """The walk home ended short of home: lie down where it is (unless the
        E-Stop latch holds -- E-Stop wins) and end the part suspended."""
        if self._run is not run or run.gate.stopped is not None:
            return
        self._cancel_return(run)
        run.reporter.emit("battery_return_failed", message=message, reason=reason,
                          battery_pct=self._battery_pct(run))
        run.gate.stop(reason, "suspended")
        if not lie_down or self._host.estop_active():
            return
        run.lie_down = asyncio.ensure_future(self._host.lie_down(f"battery return: {reason}"))
        try:
            await asyncio.shield(run.lie_down)
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # noqa: BLE001
            logger.exception("lying down after a failed walk home on run %s failed", run.run_id)
            run.reporter.emit("alert", message=f"battery return: lying down failed: {exc}")

    async def _return_problem(self, run: _Run, problem: str) -> bool:
        """The watch's problem on the walk home. True when it ended the part."""
        if problem == "lowBattery":
            robot = self._host.robot()
            pct = robot.battery_percent if robot is not None else None
            if pct is not None and pct < self._drive_floor_pct:
                await self._return_failed(run, "batteryCritical", "battery below the drive floor")
                return True
            return False  # the walk home is drive-home work: on it goes
        if problem == "batteryUnknown":
            await self._return_failed(run, "batteryUnknown", "the battery reading was lost")
            return True
        await self._end_cutting_motion(run, problem)
        return True

    def _speak_detached(self, line: Callable[[], Awaitable[object]]) -> None:
        async def speak() -> None:
            try:
                await asyncio.wait_for(line(), ARRIVAL_LINE_MAX_S)
            except asyncio.CancelledError:
                raise
            except Exception:  # noqa: BLE001 -- a line never matters more than the end
                logger.warning("the battery swap line was not said", exc_info=True)

        task = asyncio.ensure_future(speak())
        self._flush_tasks.add(task)
        task.add_done_callback(self._flush_tasks.discard)

    def _home_walk_seconds(self, run: _Run) -> float:
        since = run.home_walk_since if self._walking_home(run) else None
        return run.home_walk_s + (self._clock() - since if since is not None else 0.0)

    def _cancel_return(self, run: _Run) -> None:
        task = run.return_task
        if task is not None and not task.done() and task is not asyncio.current_task():
            task.cancel()

    def _line(self, key: str) -> Callable[[], Awaitable[object]]:
        """Line `key`, its clip taken now (before the run's clips are let go):
        the host's line(), else a plain say()."""
        make = getattr(self._host, "line", None)
        if make is not None:
            try:
                return make(key)
            except Exception:  # noqa: BLE001 -- a line never breaks the return
                logger.warning("voice line %s could not be prepared", key, exc_info=True)
        say = getattr(self._host, "say", None)

        async def speak():
            if say is not None:
                await say(key)
        return speak

    def _say(self, run: _Run, key: str, wait: bool = False):
        """A voice line (battery_return, battery_swap): in the background, or
        awaited (bounded) when `wait`. Never raises, never moves anything."""
        say = getattr(self._host, "say", None)

        async def speak() -> None:
            if say is None:
                return
            try:
                await asyncio.wait_for(say(key), ARRIVAL_LINE_MAX_S)
            except asyncio.CancelledError:
                raise
            except Exception:  # noqa: BLE001 -- a line never breaks the return
                logger.warning("voice line %s was not said", key, exc_info=True)

        if wait:
            return speak()
        task = asyncio.ensure_future(speak())
        run.background.add(task)
        task.add_done_callback(run.background.discard)
        return None

    async def _approach(self, run: _Run, steps: List[ProgramStep]) -> Optional[Tuple[str, str]]:
        """A continued part's walk back to its checkpoint (spec §C.5), before
        its program. None to go on (arrived, or skipped on to the next
        waypoint that can be reached); else the run's (result, reason)."""
        step = run.approach
        gate = run.gate
        attempt = 0
        while True:
            if not await gate.wait_resumed():
                reason, result = gate.stopped
                return result, reason
            guard = guard_failure(self._host.robot(), self._host.control_owner() == run.owner,
                                  self._host.estop_active())
            if guard:
                return "aborted", guard
            epoch = gate.pause_epoch
            try:
                leg = await self._navigate_in_gait(run, step)
            except asyncio.CancelledError:
                raise
            except Exception as exc:  # noqa: BLE001 -- never an arrival
                logger.exception("the walk back on run %s raised", run.run_id)
                leg = LegResult("failed", f"leg_error: {exc!r}")
            if gate.stopped is not None:
                reason, result = gate.stopped
                return result, reason
            if leg.outcome == "arrived":
                self._update(run, phase="mission")
                return None
            if gate.pause_epoch != epoch:
                attempt = 0
                continue  # paused (a take-over, an E-Stop): walk back again once resumed
            if self._host.estop_active():
                return "aborted", "estop"
            action, run_reason = leg_disposition(leg.reason)
            if action == "abort":
                return "aborted", run_reason or "commandFailed"
            attempt += 1
            if action in ("retry", "warm_retry", "relocalise") and attempt <= step.retries:
                run.reporter.emit("alert", message=step.label, reason=leg.reason)
                slept = await gate.sleep(step.retryWaitS * attempt)
                if slept == "stopped":
                    reason, result = gate.stopped
                    return result, reason
                if action == "warm_retry":
                    try:
                        await self._host.warm_up()
                    except Exception:  # noqa: BLE001 -- the next attempt says why
                        logger.exception("warm-up before walking back again failed")
                continue
            logger.warning("run %s: the walk back to %s failed (%s); skipping on", run.run_id, step.label,
                           leg.reason)
            found = await self._next_reachable(steps, run.start_at, run.resume_from)
            if found is None:
                return "failed", "checkpointUnreachable"
            run.start_at, skipped = found
            for waypoint_id, label in skipped:
                run.reporter.emit("task_skipped", waypoint_id=waypoint_id, message=label,
                                  reason="checkpointUnreachable")
            if run.battery is not None:
                run.battery.cursor_block = run.start_at
            self._update(run, phase="mission")
            return None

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
        # The walk home for the battery (0.0.46) is the mission's motion too.
        paused = run.gate.paused and not self._walking_home(run)
        if resuming:
            # The operator released and the resume is standing the robot back
            # up: that motion is the mission's, not the operator's, so it is cut
            # like any other mission motion. Cancel first, so the resume cannot
            # reclaim control or reopen the gate after the stop.
            resume.cancel()
        self._cancel_return(run)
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
        walking_home = self._walking_home(run)
        self._cancel_return(run)
        run.gate.stop(reason, result)
        if walking_home:
            # The walk home is the mission's own goal: it must not walk on
            # with nobody's run behind it.
            task = asyncio.ensure_future(self._host.stop_motion(reason))
            run.background.add(task)
            task.add_done_callback(run.background.discard)

    def pause_for_estop(self) -> None:
        """E-Stop: pause the run instead of ending it (0.0.33, 2026-11-26).

        Until then E-Stop ended the run `estop`, and after Release E-Stop
        there was nothing to resume: the patrol started again from its first
        leg (rover-jetson, 11:41 KST that day). E-Stop is the button an
        operator should press freely when unsure, so it must not throw the
        patrol away.

        Synchronous, with no await, and idempotent: command_sender calls it
        where it called abort("estop") -- right after the latch, before any
        motion is cut, and again in the ESTOP branch. Pausing the gate first
        is what makes the runner read the cut step as a pause and redo it,
        as pause_for_operator does. It never moves the robot: the caller
        does that, and E-Stop's own path is unchanged.

        - A start still warming up is refused REJECTED_ESTOP, as before:
          there is no run to pause yet.
        - A running run is paused as `estop`, nobody's pause (`paused_by`
          None: Release & resume never resumes it, only RESUME does), and the
          mission's own hold is released so RESUME's "nobody holds the robot"
          can be met. Never anyone else's hold.
        - A run already paused -- by an operator, or blocked -- becomes an
          E-Stop pause (designer's call 2): whoever paused it is no longer the
          right person to decide alone. A blocked hand-back still running is
          left to finish; RESUME refuses while it does (it holds control).
        - A resume still warming up is cancelled (its stand-up is cut by the
          E-Stop itself); the run stays paused, now as `estop`.
        - A Stairs step in flight is left to the stairs controller
          (2026-12-10, spec section 7): on a flight the robot finishes to
          level ground before the motors are cut, so nothing here may pause
          or end the run the moment the E-Stop lands. The step's own outcome
          then ends the run `estop` (program_runner.run_flight; designer's
          call 7 still stands: Resume would stand a stopped robot up
          mid-staircase).
        """
        pending = self._pending
        if pending is not None:
            if pending.stop_reason is None:
                pending.stop_reason = "estop"
            return
        run = self._run
        if run is None or run.gate.stopped is not None:
            return
        if run.returning:
            # On the walk home (0.0.46): an E-Stop pause like any other, the
            # phase kept, so RESUME walks home again -- never the mission.
            if run.arrived_home or run.paused_for == "estop":
                return
            if run.home_walk_since is not None:
                run.home_walk_s += self._clock() - run.home_walk_since
                run.home_walk_since = None
            self._cancel_return(run)
            run.paused_by = None
            run.paused_for = "estop"
            self._release_own_hold(run)
            run.reporter.emit("paused", message="Returning home for battery")
            self._update(run, status="paused", paused_for="estop", pause_reason=None)
            return
        if run.in_flight is not None and run.active.step_kind == "stairs":
            return
        resume = run.resume_task
        if resume is not None and not resume.done() and resume is not asyncio.current_task():
            # Before anything else: the resume must not reclaim control or
            # reopen the gate once its warm-up returns.
            resume.cancel()
        if run.gate.paused:
            if run.paused_for == "estop":
                return  # E-Stop pressed again: the same pause, no second event
            run.paused_by = None
            run.paused_for = "estop"
            self._release_own_hold(run)
            self._update(run, paused_for="estop", pause_reason=None)
            return
        # Pause BEFORE the motion is cut (by the caller): the runner then
        # reads the cancelled step as a pause and redoes it on resume.
        run.gate.pause()
        run.paused_by = None
        run.paused_for = "estop"
        current = run.in_flight
        self._release_own_hold(run)
        run.reporter.emit(
            "paused",
            block_id=current[0] if current else None,
            message=current[1] if current else None,
            waypoint_id=run.current_waypoint,
        )
        self._update(run, status="paused", paused_for="estop", pause_reason=None)

    def _release_own_hold(self, run: _Run) -> None:
        """Let go of the mission's own hold, and only that one."""
        if self._host.control_owner() == run.owner:
            self._host.release_control()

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
        if run.returning:
            # Take control on the walk home (0.0.46): the walk is cancelled
            # and the part ends suspended / takenOver, its checkpoint already
            # saved. The person has the robot; Return home is theirs to send.
            if run.arrived_home or run.gate.stopped is not None:
                return
            resume = run.resume_task
            if resume is not None and not resume.done():
                resume.cancel()
            self._cancel_return(run)
            run.reporter.emit("battery_return_failed", message="takenOver", reason="takenOver",
                              battery_pct=self._battery_pct(run))
            run.gate.stop("takenOver", "suspended")
            await self._host.stop_motion("operator took control")
            return
        if run.resume_task is not None and not run.resume_task.done():
            # A take-over landed while a resume was still warming up: the run
            # never got going again, so it simply stays paused.
            run.resume_task.cancel()
            return
        if run.gate.paused:
            if run.paused_for in ("blocked", "estop"):
                # The robot paused it and is handing control back: let that
                # finish (it releases the mission's hold), then the run is this
                # operator's pause, resumed by their Release & resume. Nothing
                # is moving, so nothing is cut again. An E-Stop pause the same
                # way (2026-11-26; TAKE_CONTROL is refused under the latch, so
                # this is after Release E-Stop): a second, deliberate way to
                # resume -- look first, then hand back.
                await self._await_hand_back(run)
                run.paused_by = operator
                run.paused_for = "operator"
                self._update(run, paused_for="operator", pause_reason=None)
            return
        # Pause BEFORE cancelling the motion: the runner then sees the cancelled
        # send as a pause and redoes the step, rather than failing the run.
        run.gate.pause()
        run.paused_by = operator
        run.paused_for = "operator"
        # Name the step the pause interrupted (it will be redone), as it stood
        # when the pause landed. Between steps the next one is not known yet,
        # so block and message are left out.
        current = run.in_flight
        await self._host.stop_motion("operator took control")
        run.reporter.emit(
            "paused",
            block_id=current[0] if current else None,
            message=current[1] if current else None,
            waypoint_id=run.current_waypoint,
        )
        self._update(run, status="paused", paused_for="operator", pause_reason=None)

    def _pause_blocked(self, run: _Run, reason: str, *, block_id: Optional[str] = None,
                       label: Optional[str] = None, waypoint_id: Optional[str] = None,
                       redo_label: Optional[str] = None) -> None:
        """Pause `run` as blocked -- synchronously, so a runner waiting next
        waits -- then hand control back (_hand_back). RESUME continues it."""
        run.gate.pause()
        run.paused_by = None
        run.paused_for = "blocked"
        run.reporter.emit("paused", block_id=block_id, message=label, reason=reason, waypoint_id=waypoint_id)
        self._update(run, status="paused", paused_for="blocked", pause_reason=reason, redo_step_label=redo_label)
        run.hand_back = asyncio.ensure_future(self._hand_back(run))

    # --- the cloud-loss policy's hold (cloud_loss.py, 2026-12-14) ------------
    def hold_for_cloud_loss(self, reason: str) -> Optional[str]:
        """The broker link is down past the grace: the step in flight runs to
        its end and no new step starts -- at the next step boundary the run is
        paused as blocked with `reason` (RunGate.hold_before_next_step), the
        robot handed back standing, for an operator to Resume. Only a running
        run (not paused, not walking home for its battery, not ending, not
        still starting). Returns the run's owner when the hold was placed."""
        run = self._run
        if (run is None or self._pending is not None or run.gate.stopped is not None or run.gate.paused
                or run.returning):
            return None

        def on_hold() -> None:
            if self._run is run:
                logger.warning("run %s paused: %s (the step in flight finished with the link still down)",
                               run.run_id, reason)
                self._pause_blocked(run, reason, waypoint_id=run.current_waypoint)
        run.gate.hold_before_next_step(on_hold)
        return run.owner

    def cloud_hold_in_flight(self) -> Optional[str]:
        """The step a cloud-loss hold waits on is still running: its kind
        (ActiveRun.step_kind: "stairs", "navigate" ...), or None -- the hold
        fired (the run paused), the run paused or ended for another reason,
        or there is no hold."""
        run = self._run
        if run is None or not run.gate.hold_pending or run.gate.paused or run.gate.stopped is not None:
            return None
        return run.active.step_kind or "step"

    def release_cloud_hold(self) -> bool:
        """The link is back: drop a hold that has not fired, and the run
        carries on. True if one was pending."""
        run = self._run
        return run is not None and run.gate.cancel_hold()

    async def pause_for_cloud_loss_cut(self, reason: str) -> bool:
        """A step that ran past CLOUD_LOSS_STEP_MAX_S with the link down is
        about to be cut: pause the run as blocked FIRST (as pause_for_operator
        pauses before its cut), so the runner reads the cut step as
        interrupted and redoes it on Resume, and wait for the hand-back.
        True if the run was paused."""
        run = self._run
        if run is None or run.gate.stopped is not None or run.gate.paused or run.returning:
            return False
        run.gate.cancel_hold()
        current = run.in_flight
        self._pause_blocked(run, reason, block_id=current[0] if current else None,
                            label=current[1] if current else None, waypoint_id=run.current_waypoint,
                            redo_label=current[1] if current else None)
        await self._await_hand_back(run)
        return True

    async def _hand_back(self, run: _Run) -> None:
        """The blocked pause's hand-back. Never raises: a failure is an alert,
        and the run stays paused for a person either way."""
        try:
            await self._host.hand_back("blocked", run.owner)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            logger.exception("hand-back of blocked run %s failed", run.run_id)
            run.reporter.emit("alert", message=f"handing control back failed: {exc}")

    async def _await_hand_back(self, run: _Run) -> None:
        task = run.hand_back
        if task is not None and not task.done():
            try:
                await asyncio.shield(task)
            except Exception:
                pass  # _hand_back logs its own

    async def resume_paused(self, run_id: str, by: Optional[str]) -> None:
        """RESUME {run_id}: continue a run the robot paused as blocked (0.0.16,
        Retry) or that an E-Stop paused (0.0.33, Resume).

        Only while it is paused as one of those (REJECTED_NOT_BLOCKED otherwise
        -- an operator's pause resumes only through that operator's Release &
        resume), no E-Stop is latched (REJECTED_ESTOP), and nobody holds the
        robot (REJECTED_CONTROL_HELD; the hand-back still running counts).
        A robot the guards would not let a step reach is refused here too,
        rather than in the resume, where it would end the run: a refused
        Resume never ends it (2026-11-26) -- `passive` (REJECTED_ROBOT_IN_PASSIVE;
        Resume never wakes a robot from it, that is Release E-Stop's job), an
        E-Stop the robot's state still shows, a fault, a fall, no connection.
        Then the ordinary resume: warm-up, the mission's hold, the interrupted
        step redone -- a leg from wherever the robot stands. Returns once the
        resume has started; a second RESUME while it warms up is a no-op."""
        run = self._run
        if (run is None or run.run_id != run_id or not run.gate.paused
                or run.gate.stopped is not None or run.paused_for not in ("blocked", "estop")):
            raise MissionRejected(
                "REJECTED_NOT_BLOCKED", f"run {run_id} is not paused as blocked or by E-Stop")
        if self._host.estop_active():
            raise MissionRejected("REJECTED_ESTOP", "the robot is in E-Stop")
        holder = self._host.control_owner()
        if holder is not None:
            raise MissionRejected("REJECTED_CONTROL_HELD", f"control is held by {holder}")
        if run.resume_task is not None and not run.resume_task.done():
            return
        guard = guard_failure(self._host.robot(), True, False)
        if guard is not None:
            code, why = _RESUME_GUARD_REFUSALS.get(guard, ("REJECTED_NOT_BLOCKED", guard))
            raise MissionRejected(code, why)
        run.resume_task = asyncio.create_task(self._resume(run, actor=by))

    # The name RESUME had while it retried blocked runs only (0.0.16).
    resume_blocked = resume_paused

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

    async def _resume(self, run: _Run, actor: Optional[str] = None) -> None:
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
        run.reporter.emit("resumed", block_id=run.active.block_id, message=run.active.redo_step_label,
                          waypoint_id=run.current_waypoint, actor=actor)
        run.paused_by = run.paused_for = None
        if run.returning:
            # An E-Stop paused the walk home (0.0.46): walk home again. The
            # program stays paused behind it.
            self._update(run, status="running", paused_for=None, pause_reason=None)
            run.home_walk_since = self._clock()
            run.return_task = asyncio.create_task(self._walk_home(run))
            return
        run.gate.resume()
        self._update(run, status="running", paused_for=None, pause_reason=None)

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
        nav=None,
        position=None,
        zone_gate=None,
        stairs_traversal: Optional[StairsTraversal] = None,
        arrival_settle_s: float = ARRIVAL_SETTLE_S,
        staircase_lookup: Optional[Callable[[str], object]] = None,
        building_placements: Optional[Callable[[], object]] = None,
        step_crossing_enabled: bool = False,
    ) -> None:
        # Short flights on a route leg (0.0.59): STEP_CROSSING_ENABLED and
        # STAIRS_ENABLED both, decided in main.
        self._step_crossing_enabled = step_crossing_enabled
        # A whole staircase (StairsStep.staircaseId, 0.0.45): this bridge's own
        # staircases file (staircases.py), never the step's word.
        self._staircase_lookup = staircase_lookup
        # The running map's floor placements (building.json): a descent's
        # anchor on the lower floor (stairs_step.plan_for_staircase).
        self._building_placements = building_placements
        self._sender = sender
        # How long a heading-free leg stands inside its tolerance, not closing
        # in, before it counts as arrived (ARRIVAL_SETTLE_S; tests shorten it).
        self._arrival_settle_s = arrival_settle_s
        self._safety = safety
        self._robot_view = robot_view
        self._adapter = adapter
        # Route legs (0.0.16): the NavGoalController the leg's NAV_GOTO starts
        # a goal on, and the position provider arrival is judged against.
        # None on a bridge without nav, which START_MISSION refuses routes on.
        self._nav = nav
        self._position = position
        # Stairs (0.0.21): the nav_zones.NavZoneGate a Stairs step reads its
        # flight from (None without nav: every flight is then unknown), and the
        # hook that walks one (stairs_step.StairsTraversal; today it refuses).
        self._zone_gate = zone_gate
        self._stairs_traversal: StairsTraversal = stairs_traversal or NoStairsTraversal()
        # Stamped on each step's Command (a required field). The steps never
        # leave the bridge, so this is for logs and parity only.
        self._robot_id = robot_id
        # When (the nav controller's clock) the latest leg was refused
        # REJECTED_NOT_LOCALISED: wait_localised counts only what the lidar
        # said after it.
        self._not_localised_at: Optional[float] = None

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

    def run_extras(self, doors, voice_lines) -> None:
        """The run's door prompts (0.0.43): the doors to the nav controller's
        door watch, the line clips fetched in the background."""
        if self._nav is not None and hasattr(self._nav, "set_run_doors"):
            self._nav.set_run_doors(doors)
        voice = getattr(self._sender, "voice_lines", None)
        if voice is not None:
            voice.prefetch(voice_lines)
        # The site's call for help on the stairs (stairs_help), into the
        # stairs controller's own voice (it must speak under an E-Stop).
        stairs_voice = getattr(self._stairs_traversal, "voice", None)
        if stairs_voice is not None:
            stairs_voice.prefetch(voice_lines)

    def end_run_extras(self) -> None:
        """The run is over: no doors for later goals, the door line being said
        (only that one) stopped, and the run's clips dropped."""
        if self._nav is not None and hasattr(self._nav, "set_run_doors"):
            self._nav.set_run_doors(())
        voice = getattr(self._sender, "voice_lines", None)
        if voice is not None:
            voice.stop()
            voice.clear()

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

    def after_run_released(self, run_id: str) -> None:
        give_back = getattr(self._sender, "hand_control_back", None)
        if give_back is not None:
            give_back(run_id)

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
        on_flight = getattr(self._sender, "stairs_on_flight", None)
        if (on_flight is not None and on_flight()) or getattr(self._stairs_traversal, "on_flight", False):
            # Safe-stopped on a flight of stairs: the stairs controller already
            # sent the safe stop there and calls for help (section 7). Nothing
            # more is sent to a robot on a flight from here.
            logger.warning("not lying down for %s: the robot is holding on a flight of stairs", reason)
            return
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

    async def navigate(self, step: NavStep, owner: str) -> LegResult:
        """One attempt at a route leg. A leg with a drawn path (0.0.42,
        `step.goal.path`) follows it first; if that walk fails because the
        drawn line is blocked (FOLLOW_FALLBACK_REASONS), the same attempt goes
        on as a planned walk to the waypoint for what is left of the leg's
        `maxSeconds`, and says so in the log. Everything else a follow ends
        with -- a stop, a refusal, a safety ending -- is the attempt's answer,
        exactly as for a planned leg."""
        path = getattr(step.goal, "path", None)
        if not path:
            return await self._walk_leg(step, owner)
        loop = asyncio.get_running_loop()
        started = loop.time()
        leg = LegResult(*await self._walk_leg(step, owner))
        if leg.outcome == "arrived" or leg_reason_key(leg.reason) not in FOLLOW_FALLBACK_REASONS:
            return leg
        left = step.maxSeconds - (loop.time() - started)
        if left < FOLLOW_FALLBACK_MIN_S:
            logger.warning("leg %s: the drawn path was blocked (%s) and too little of the leg's time is "
                           "left to plan around it", step.waypointId, leg.reason)
            return leg
        if not self._may_fall_back(owner):
            return leg
        logger.warning("leg %s: the drawn path was blocked (%s); walking to the waypoint by a planned "
                       "route instead", step.waypointId, leg.reason)
        planned = step.model_copy(update={
            "goal": step.goal.model_copy(update={"path": None}), "maxSeconds": left})
        return await self._walk_leg(planned, owner)

    def _may_fall_back(self, owner: str) -> bool:
        """Whether a leg's fallback may still be sent as `owner`: the mission
        holds control and the E-Stop is not latched. The sender's gate checks
        it all again; this only keeps a stopped leg from trying."""
        return self._safety.control_owner == owner and not self._safety.estop_active

    async def leg_crossings(self, step: NavStep) -> list:
        """The crossing flights on the active floor that the leg crosses, in
        order (step_crossings.crossings_on_path): along its drawn path, else
        the relay's static plan from where the robot stands. [] when off, with
        no zones, no crossing flights, no position, no plan, or with the robot
        already standing in a flight (it is not split from there)."""
        gate = self._zone_gate
        if not self._step_crossing_enabled or gate is None:
            return []
        zones = gate.crossings()
        if not zones:
            return []
        here = self.position_xy()
        if here is None:
            return []
        inside = step_crossings.robot_in_flight(here, zones)
        if inside is not None:
            logger.warning("leg %s starts with the robot in flight %s: not split", step.blockId, inside.name)
            return []
        path = getattr(step.goal, "path", None)
        if path:
            route = [here] + [tuple(p) for p in path]
        else:
            ask = getattr(self._nav, "static_route", None) if self._nav is not None else None
            route = await ask((step.goal.x_m, step.goal.y_m), here) if ask is not None else None
        found = step_crossings.crossings_on_path(route, zones)
        if found:
            logger.warning("leg %s crosses %s", step.blockId,
                           ", ".join(f"{c.name} ({c.direction})" for c in found))
        return found

    async def plan_length(self, goal, start=None):
        """The relay's path length to `goal` (nav_link.PlanLength), or None
        on a bridge without nav or whose relay is not answering (0.0.46)."""
        ask = getattr(self._nav, "plan_length", None) if self._nav is not None else None
        if ask is None:
            return None
        try:
            return await ask(goal, start)
        except Exception as exc:  # noqa: BLE001 -- NavLinkError, a relay away: not known
            logger.info("no path length from the relay: %r", exc)
            return None

    def position_xy(self) -> Optional[Tuple[float, float]]:
        """Where the robot is on the map, or None when that is not known."""
        position = self._where()
        if position is None or getattr(position, "quality", "lost") == "lost":
            return None
        x, y = getattr(position, "x_m", None), getattr(position, "y_m", None)
        if type(x) not in (int, float) or type(y) not in (int, float):
            return None
        return float(x), float(y)

    async def walk_home(self, home, owner: str, max_s: float, command_id: Optional[str] = None) -> LegResult:
        """One walk home for a battery swap (0.0.46): RETURN through the
        sender as the mission (purpose "battery_return", the drive-home
        battery tier), judged as a leg to `home` within HOME_TOLERANCE_M."""
        goal = NavGotoParams(**home.model_dump())
        step = NavStep(kind="navigate", blockId="battery-return", label="Home", waypointId="home",
                       goal=goal, toleranceM=HOME_TOLERANCE_M, maxSeconds=max(1.0, min(RETURN_MAX_S, max_s)))
        return await self._walk_leg(step, owner, command_type="RETURN", params=home.model_dump(),
                                    command_id=command_id)

    async def say(self, key: str) -> bool:
        """A voice line through the sender's VoiceLines (battery_return,
        battery_swap); False when there is none or it was not said."""
        voice = getattr(self._sender, "voice_lines", None)
        if voice is None:
            return False
        return await voice.say(key, wait_s=VOICE_WAIT_S)

    def line(self, key: str) -> Callable[[], Awaitable[bool]]:
        """Line `key` with its clip taken now -- the run's own clip, before
        the run's end lets the clips go -- to be said later."""
        voice = getattr(self._sender, "voice_lines", None)
        pcm = voice.clip_for(key) if voice is not None else b""

        async def speak() -> bool:
            if voice is None or not pcm:
                return False
            return await voice.say(key, wait_s=VOICE_WAIT_S, pcm=pcm)
        return speak

    async def _walk_leg(self, step: NavStep, owner: str, command_type: str = "NAV_GOTO",
                        params: Optional[dict] = None, command_id: Optional[str] = None) -> LegResult:
        """One walk of a route leg: the leg's NAV_GOTO through the sender's
        own handler (so it meets the gate, the map and zone checks and the
        supervisor exactly as a tapped goal does), then wait for the goal's
        end. `maxSeconds` bounds the attempt, from the send: past it the goal
        is cancelled ("leg_timeout"). Nav2's success counts only within
        `toleranceM` of the goal, by the position the bridge itself reads
        ("off_target" otherwise)."""
        if self._nav is None:
            return LegResult("failed", "REJECTED_NAV_DISABLED: this bridge does not run nav")
        loop = asyncio.get_running_loop()
        deadline = loop.time() + step.maxSeconds
        if params is None:
            params = step.goal.model_dump()
            if step.maxSpeedMps is not None:
                params["max_speed_mps"] = step.maxSpeedMps
        command = Command(
            command_id=command_id or f"{owner}-leg-{uuid.uuid4().hex[:8]}",
            robot_id=self._robot_id,
            type=command_type,
            label=step.label,
            params=params,
            initiated_by=owner,
        )
        await self._sender.handle_command(command, on_ack=_ignore_ack)
        if command.current_stage != "execution_completed":
            reason = command.failure_reason or command.current_stage
            # The supervisor's own words, as a goal it ends mid-walk reports them,
            # so pause_reason reads "localization_lost" either way.
            if reason.startswith("REJECTED_NAV_REFUSED: "):
                reason = reason[len("REJECTED_NAV_REFUSED: "):]
            if reason.startswith("REJECTED_NOT_LOCALISED"):
                self._not_localised_at = self._nav.now()
            return LegResult("failed", reason)
        end = asyncio.ensure_future(self._nav.wait_for_end(command.command_id))
        settle = _Settle(step, self._arrival_settle_s)
        try:
            while not end.done():
                left = deadline - loop.time()
                if left <= 0:
                    await self._nav.stop("canceled", "leg_timeout")
                    position = self._where()
                    if settle.inside(position):
                        _log_arrival(step, position, "leg_timeout")
                        return LegResult("arrived", None, position)
                    return LegResult("failed", "leg_timeout", position)
                await asyncio.wait({end}, timeout=min(ARRIVAL_POLL_S, left))
                if end.done():
                    break
                position = self._where()
                if settle.settled(position, loop.time()):
                    await self._nav.stop("canceled", "within_tolerance")
                    _log_arrival(step, position, "settled")
                    return LegResult("arrived", None, position)
            status = end.result()
        except LookupError:
            return LegResult("failed", "nav_goal_unknown")
        finally:
            if not end.done():
                end.cancel()
        position = self._where()
        if status.state != "succeeded":
            reason = status.reason or status.state
            if reason in ARRIVAL_STALL_REASONS and settle.inside(position):
                _log_arrival(step, position, reason)
                return LegResult("arrived", None, position)
            return LegResult("failed", reason, position)
        if not _within(position, step.goal.x_m, step.goal.y_m, step.toleranceM):
            return LegResult("failed", "off_target", position)
        return LegResult("arrived", None, position)

    async def wait_localised(self, owner: str, timeout_s: float, may_continue: Callable[[], bool]) -> bool:
        """Wait for the lidar to confirm or correct the robot's position after
        the leg's refusal (NavGoalController.wait_localised: an idle
        "reseeded", a good verdict, or its own check once the robot is still).
        Only while `owner` still holds control and the E-Stop is not latched:
        its own checks must never run under a person's drive."""
        if self._nav is None:
            return False
        after = self._not_localised_at if self._not_localised_at is not None else self._nav.now()
        return await self._nav.wait_localised(
            after, timeout_s,
            lambda: may_continue() and self._safety.control_owner == owner and not self._safety.estop_active)

    def stairs_unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        return self._stairs_traversal.unsupported_reason(robot_type)

    async def stop_leg(self, reason: str) -> None:
        """End the mission's leg attempt now, the robot left standing: a level
        gait change mid-leg (0.0.50). As NAV_CANCEL, also a walk still
        standing up or switching gait (CommandSender.stop_walk)."""
        await self._sender.stop_walk(reason)

    async def stairs(self, step, owner: str, may_continue: Callable[[], bool],
                     level_gait: Optional[str] = None,
                     pending_level_gait: Optional[Callable[[], Optional[str]]] = None,
                     resume=None) -> StairsOutcome:
        """One attempt at a Stairs step (stairs_step.run_stairs): the flight
        from this bridge's own zones file, the battery's new-work tier, the
        legs, the position; the leg switch and the flight go through
        run_step, so the gate sees them as the mission's commands."""
        try:
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            robot_type = None
        gate = self._zone_gate
        self._set_pending_level_gait(pending_level_gait)
        try:
            return await self._run_stairs(step, owner, may_continue, robot_type, gate, level_gait, resume)
        finally:
            self._set_pending_level_gait(None)

    def _set_pending_level_gait(self, source: Optional[Callable[[], Optional[str]]]) -> None:
        """Point the stairs controller's exit at the run's live level gait
        (StairsController.pending_level_gait), or back at nothing."""
        traversal = self._stairs_traversal
        for walker in (traversal, getattr(traversal, "controller", None)):
            if walker is not None and hasattr(walker, "pending_level_gait"):
                walker.pending_level_gait = source or (lambda: None)

    async def _run_stairs(self, step, owner, may_continue, robot_type, gate, level_gait,
                          resume=None) -> StairsOutcome:
        return await run_stairs(
            step,
            zone_lookup=gate.stairs_zone if gate is not None else (lambda _zone_id: None),
            robot=self._robot_view,
            position=self._where,
            battery_rejection=lambda pct: self._safety.battery_rejection("new_work", pct),
            send=lambda type, params, label: self.run_step(type, params, label, owner),
            may_continue=lambda: may_continue() and not self._safety.estop_active,
            traversal=self._stairs_traversal,
            robot_type=robot_type,
            staircase_lookup=self._staircase_lookup,
            walk=lambda goal: self._stairs_walk(goal, owner),
            placements=self._building_placements,
            level_gait=level_gait,
            resume=resume,
        )

    async def _stairs_walk(self, goal, owner: str) -> LegResult:
        """One Nav2 goal of a staircase (stairs_nav2.StairsGoal) as `owner`,
        through the leg path every route leg takes (_walk_leg): the gate, the
        map and zone checks, the supervisor, the time cap and the tolerance."""
        map_id = getattr(self._sender, "nav_map_id", None)
        if not map_id:
            return LegResult("failed", "REJECTED_NAV_NO_MAP: this robot runs no map")
        floor = goal.floor
        if floor is None:
            floor = getattr(self._sender, "nav_floor_index", None)
        # Always STAIRS_GAIT (rl, 0.0.50), whatever the goal says: a stairs
        # goal is never walked in the run's level gait
        # (command_sender._walk_gait would give it that), nor in walk.
        params = NavGotoParams(x_m=goal.x, y_m=goal.y, yaw_rad=goal.yaw, map_id=map_id,
                               floor_id=str(floor if floor is not None else 0),
                               gait=STAIRS_GAIT)
        step = NavStep(kind="navigate", blockId="stairs", label=goal.label, waypointId="stairs", goal=params,
                       toleranceM=goal.tolerance_m, maxSeconds=goal.max_s, retries=0,
                       maxSpeedMps=goal.max_speed_mps)
        # A goal of a deferred E-Stop's finish carries the command id the
        # latch was told to let through (SafetyManager.admit_stairs_finish_goal).
        command_id = getattr(goal, "command_id", None)
        if command_id is None:
            return LegResult(*await self._walk_leg(step, owner))
        return LegResult(*await self._walk_leg(step, owner, command_id=command_id))

    def _where(self):
        try:
            return self._position.get_position() if self._position is not None else None
        except Exception:  # noqa: BLE001 -- a position fault is "not known", never an arrival
            logger.exception("position provider failed")
            return None

    async def hand_back(self, reason: str, owner: str) -> None:
        """A blocked run lets the robot go: cut the mission's motion, bring the
        robot to RELEASE_CONTROL's posture -- standing (`balance_stand`), or
        lying in its safe-stop state if the battery is under the drive floor
        or unknown; a robot in `passive` is left there -- then release the
        mission's hold, whatever came before. The release body is repeated
        here rather than shared with command_sender's RELEASE_CONTROL, which
        also resumes runs and serves operators; the decision is the same
        two calls (release_lies_down, the capability table)."""
        try:
            await self._sender.stop_all_motion(reason)
            try:
                sdk_state = await self._adapter.get_sdk_state()
            except Exception:
                sdk_state = None
            try:
                robot_type = await self._adapter.get_robot_config()
            except Exception:
                robot_type = None
            caps = capabilities_for(robot_type)
            on_flight = getattr(self._sender, "stairs_on_flight", None)
            if (on_flight is not None and on_flight()) or getattr(self._stairs_traversal, "on_flight", False):
                # Holding on a flight of stairs: standing is the posture there.
                logger.warning("releasing a blocked run with the robot on a flight of stairs: no posture change")
            elif sdk_state not in PASSIVE_SDK_STATES and not self._safety.estop_active:
                robot = self._robot_view()
                battery = robot.battery_percent if robot is not None else None
                if self._safety.release_lies_down(battery):
                    await self._adapter.set_state(caps.safe_stop_state)
                else:
                    await self._adapter.set_state(self._sender._recovery_state(caps, robot_type))
        finally:
            if self._safety.control_owner == owner:
                self._safety.release_control()


def _distance(position, x: float, y: float) -> Optional[float]:
    """How far `position` (a RobotPosition) is from (x, y), or None for a
    lost, missing or non-finite fix."""
    if position is None or getattr(position, "quality", "lost") == "lost":
        return None
    px, py = getattr(position, "x_m", None), getattr(position, "y_m", None)
    if type(px) not in (int, float) or type(py) not in (int, float):
        return None
    if not (math.isfinite(px) and math.isfinite(py)):
        return None
    return math.hypot(px - x, py - y)


class _Settle:
    """Whether a heading-free leg has stood inside its tolerance, no longer
    closing in, for `settle_s` (see ARRIVAL_SETTLE_S). A leg with a heading
    never settles here: inside() and settled() are always False for it."""

    def __init__(self, step: NavStep, settle_s: float) -> None:
        self._step = step
        self._settle_s = settle_s
        self._eligible = step.goal.yaw_rad is None
        self._best: Optional[float] = None
        self._since: Optional[float] = None

    def inside(self, position) -> bool:
        if not self._eligible:
            return False
        d = _distance(position, self._step.goal.x_m, self._step.goal.y_m)
        return d is not None and d <= self._step.toleranceM

    def settled(self, position, now: float) -> bool:
        if not self.inside(position):
            self._best = self._since = None
            return False
        d = _distance(position, self._step.goal.x_m, self._step.goal.y_m)
        if self._best is None or d < self._best - ARRIVAL_PROGRESS_M:
            # Still closing in: the settle clock starts again from here.
            self._best, self._since = d, now
            return False
        return now - self._since >= self._settle_s


def _log_arrival(step: NavStep, position, why: str) -> None:
    d = _distance(position, step.goal.x_m, step.goal.y_m)
    logger.info("leg %s: arrived %.2f m from the waypoint, inside its %.2f m tolerance "
                "though Nav2 did not call it reached (%s)", step.waypointId,
                d if d is not None else float("nan"), step.toleranceM, why)


def _within(position, x: float, y: float, tolerance_m: float) -> bool:
    """Whether `position` (a RobotPosition) is a real fix within `tolerance_m`
    of (x, y). Lost, missing or non-finite is never within."""
    if position is None or getattr(position, "quality", "lost") == "lost":
        return False
    px, py = getattr(position, "x_m", None), getattr(position, "y_m", None)
    if type(px) not in (int, float) or type(py) not in (int, float):
        return False
    if not (math.isfinite(px) and math.isfinite(py)):
        return False
    return math.hypot(px - x, py - y) <= tolerance_m
