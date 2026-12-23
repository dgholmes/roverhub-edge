"""One Nav2 goal at a time, from NAV_GOTO to its end (tap-to-walk, Task 8).

WHAT IT OWNS
------------
The goal's lifecycle on the bridge: who holds control while it walks
(`nav:<goal_id>`), whether NavSupervisor may forward Nav2's /cmd_vel (armed),
and the NavGoalStatus the console reads off /state. Nav2 itself plans and
steers; NavSupervisor gates every velocity; this decides when a goal starts
and makes sure every way it can end ends it the same way.

STARTING
--------
`start()` is NAV_GOTO's body. Synchronously -- no await between the checks and
the registration, so no stop can land in between -- it refuses a goal the
supervisor would refuse (`may_drive()`: E-Stop, an operator holding control
-- unless it is the sender's own hold, WALK TAKES OVER below --
the drive floor, localisation lost, the robot in a no-go zone or outside the
site boundary or the zones not loaded, a scan stale or never heard, /joy
unusable or the remote live) or that the caller's own check refuses; then
takes control as `nav:<goal_id>`,
publishes the goal `active` and hands it to the relay child. It returns once
Nav2 has ACCEPTED it, so the command's ack means "walking", never "arrived":
a walk can far outlast the command timeout, and its outcome travels on
`StateUpdate.nav_goal` instead. The supervisor is armed only after the
acceptance, so nothing drives a goal Nav2 has not taken. No answer within
`accept_timeout_s` fails closed: the goal is cancelled and refused.

A NAV_GOTO while a goal walks replaces it -- Nav2 preempts the old goal. The
supervisor is disarmed at once, because until Nav2 accepts the new goal its
/cmd_vel still steers toward the OLD one; it re-arms on the new goal's
acceptance. The old goal is published `canceled` ("superseded") and then the
new one `active`, so the new goal is what stays on the wire.

WALK TAKES OVER (2026-12-09). A tap goal (no mission `owner`) from the person
who holds control is not refused as "operator_has_control": the caller names
that person as `takes_over_from`, may_drive() judges the goal as theirs, and
the same synchronous `acquire_control(nav:<goal_id>)` replaces their hold. So
every check still runs while the person holds the robot, and a refused walk
leaves them holding it. The caller (CommandSender._nav_goto) decides when it
applies -- the holder is the sender, a person, and no mission run exists --
and has already cut the person's drive. If Nav2 itself then refuses the goal
(nav2_rejected, no answer, the link failing), nothing has moved and the hold
goes back to that person rather than to nobody. Once the walk runs it is an
ordinary tap goal: it ends with control held by nobody, and Take control
cancels it.

RETURN (Return home, 0.0.33) is the same goal with `purpose="return"`, which
NavGoalStatus carries so the console can say "Returning home" and "Home".
Nothing else differs; the later tag alignment hooks into `_arrived()`.
Battery return (0.0.46) adds two more, both a mission's own goals under its
hold: "battery_return" (the walk home for a battery swap, sent as the
mission's RETURN) and "approach" (a continued part's walk back to where the
patrol stopped, sent as the mission's NAV_GOTO). Only the label differs.

ENDING
------
Every end goes through `_end()`, which does the bookkeeping synchronously --
disarm first, so the supervisor forwards nothing more, then the terminal
status -- and then, in order, stops the drive, cancels the Nav2 goal where
Nav2 is not already done with it, and releases `nav:` control if it still
holds it. The ends:

  * Nav2 says succeeded / aborted / canceled   -> succeeded / aborted
    ("nav2_aborted") / canceled ("nav2_canceled"); no cancel is sent.
  * Nav2 rejects it, or does not answer         -> refused.
  * the supervisor refuses (it has already stopped and cancelled)
                                                -> refused, with its reason --
    among them the walk check's `localization_lost: ...`, when the lidar
    stops agreeing with AMCL mid-walk (nav_supervisor.WalkLocalisationGate).
    A tap goal stopped that way first waits for its position, and may be
    resumed once (RE-CHECKING THE POSITION below).
  * E-Stop, RELEASE_CONTROL, an operator's TAKE_CONTROL, NAV_CANCEL -- each
    handler calls `stop()`/`halt()` itself and awaits the drive stop and the
    cancel, rather than waiting for the supervisor's next tick, which a
    balance_stand -> walk switch can block for WALK_SWITCH_TIMEOUT_S.
  * the handheld remote going live, or the relay child dying -- `check_once()`
    on this module's own loop, again independent of the supervisor's tick.
  * Nav2 going silent: an accepted goal with no /cmd_vel and no outcome for
    `silent_goal_s` ends aborted ("nav2_silent"), so a hung Nav2 cannot hold
    control -- and keep idle power-down suspended -- forever.

E-Stop is the one stop that does not wait for the Nav2 cancel: `emergency`
must never queue behind a pipe write to the relay child, so it halts here
with `cancel=False`, reaches the robot, and only then sends the cancel
(`cancel_nav2_goal()`). Disarming is synchronous, so nothing is forwarded in
between.

The last terminal status stays on the wire until the next goal starts, so an
operator can read why the robot stopped after the fact.

RE-CHECKING THE POSITION AFTER A WALK-CHECK STOP (2026-11-13)
-------------------------------------------------------------
On 2026-11-12 (rover-jetson, the office) two tap goals into a desk cluster
were stopped by the walk check -- `localization_lost: the scan fits 0.36 m /
3 deg from where AMCL has the robot`, `... (fit 0.38 for 4 s)` -- and seconds
later the relay's idle re-localisation corrected the pose by 0.26 m and
0.15 m. The goals were already over. The operator's ruling: after such a stop
the robot re-checks its position and resumes the same goal ONCE by itself.

Only a TAP goal (it holds `nav:<goal_id>`; a mission leg has program_runner's
own retries), only after Nav2 accepted it, only for a supervisor refusal under
`localization_lost: ` -- the walk check's family; AMCL's own bare
`localization_lost` and every other end are not resumed -- and only when the
goal has not been resumed before and `on_resume` is wired (main does) with
`resume_wait_s` > 0 (NAV_RESUME_WAIT_S).

Instead of ending, the goal waits (`rechecking`). The supervisor has already
stopped the drive and cancelled the Nav2 goal and stays disarmed, so nothing
moves; the goal keeps its `nav:` hold, so nobody but a person taking over,
releasing, cancelling or E-Stopping can act on the robot meanwhile. On the
wire the goal stays `active`, its reason `rechecking_position: <the stop's
reason>`: the console keeps showing it walking -- it ignores `reason` while a
goal is active -- and never sees it end and come back. Nav2's own word on the
cancelled goal is ignored.

The position counts as good again, within `resume_wait_s` of the stop, on:
  * an `idle_relocalise` line READ AFTER THE STOP saying "reseeded" (the
    relay's own idle check moved AMCL onto the scan), or
  * this side's own check (NavLink.check_localisation -- the pre-walk check's
    question, same matcher, same rules), asked once the robot's odometry has
    been still for RESUME_STILL_S and again RESUME_CHECK_GAP_S after each
    answer that was not good, answering "ok" or "reseeded". This exists
    because the relay never SENDS an idle "ok" -- it only counts them
    (nav_relay_process IDLE_OUTCOMES) -- so "the pose already fits" would
    otherwise be invisible until the window closed.
"lost", "unavailable", "dropped", no answer, or nothing at all: keep waiting.

Good again: the same goal (same id, point, map id and hash, speed) is sent
once more through `on_resume` -- CommandSender.resend_nav_goal, which runs it
through handle_command like any NAV_GOTO, so the safety gate, the map and hash
check, the zones, the pre-walk check and start()'s own checks all apply again.
A resend refused before start() takes the goal ends it refused with the
original reason. A goal that was resumed is never resumed again.

The wait ends with nothing resent on: the window passing (refused, with the
stop's own reason, exactly as without this, plus a warning that the re-check
did not confirm the position); NAV_CANCEL, a new NAV_GOTO, START_MISSION,
TAKE_CONTROL or RELEASE_CONTROL arriving (CommandSender ends it the moment the
command is received, before any await) and ESTOP (its existing synchronous
halt); the cloud-loss policy, the relay child going down and the handheld
remote going live (their existing stop paths, which see the goal active); and,
checked here on every tick, the relay child having been restarted, the E-Stop
latched, control held by anyone but this goal, or the robot's state gone stale
(the robot link down).

MISSION LEGS (route missions, 0.0.16)
-------------------------------------
A route's NavStep runs as a goal under the mission's own hold:
`start(..., owner="mission:<run_id>")` requires that hold to be the current
one, never takes or releases a hold itself, and arms the supervisor for that
owner (and the leg's speed cap). Handing control to `nav:<goal_id>` per leg
would leave nobody owning the robot between legs, and let anyone's tap replace
the leg. `_tail` releases only a hold the goal itself acquired, so a leg cut by
a take-over never releases the mission's (or the operator's) hold.
`wait_for_end(goal_id)` is how a leg learns its outcome: resolved by `_end()`
and on supersede, with the goal's terminal status.

A leg refused by the pre-walk check (REJECTED_NOT_LOCALISED) waits for its
position through `wait_localised()` before program_runner retries it
(2026-11-24). On 2026-11-24 at Pictlab (rover-jetson) the resumed leg after an
operator's drive was refused "the lidar scan does not match the map where the
robot believes it is", and the run paused blocked -- while 75 s later the
relay's idle re-localisation moved the pose 0.18 m (fit 0.76 -> 0.93) with
the robot standing still, and nobody was there to resume it. The rule is the
re-check's below, with no goal held: good on an `idle_relocalise` "reseeded"
read after the refusal, on any good LocalisationVerdict after it (an
operator's matched placement, say), or on this side's own check answering
"ok" or "reseeded" once odometry has read still for RESUME_STILL_S -- the
relay never sends an idle "ok", so without the own check a pose that already
fits would be invisible. Own checks are LOCALISE_CHECK_GAP_S apart (the
relay's own IDLE_RECHECK_S): the wait is 90 s, not the re-check's 15, and a
check costs the Jetson up to a few seconds. Nothing is asked while a goal is
active or once `may_continue()` turns False (the run paused, stopped, or lost
its hold, or the E-Stop latched); the caller ends the wait on a take-over by
cancelling it.

WHEN A WALK GETS STUCK (2026-11-18, schema 0.0.27)
--------------------------------------------------
On 2026-11-17 a 5.7 m tap-to-walk turned on the spot for a minute and the
operator had no way to steer it. Now an accepted, armed goal that nav_stuck.py
judges stuck -- no_route, no_progress, or Nav2's own abort (nav2_aborted) --
is HELD instead of ended (or left to spin):

  1. At once, synchronously: the supervisor is disarmed, and the goal stays
     `active` with reason `stuck_checking: <reason>` while the next steps run.
  2. The drive is stopped and the Nav2 goal cancelled (not for nav2_aborted:
     Nav2 is done with it), so the robot stands where it is.
  3. The relay works out the other ways (NavLink.route_options: up to two
     routes to the goal, the nearest reachable point, the way back to where
     this walk started), with the stuck spot (nav_stuck.stuck_spot) blocked.
  4. The goal goes `stuck`, its status carrying NavStuck, and is published.
     Then, by the robot's stuck policy (`stuck_policy`, stored on the bridge,
     bridge_state.py; a mission leg always "auto"):
       ask   wait for NAV_RESOLVE until `decide_by` (NAV_STUCK_DECIDE_S, 60 s),
             then end aborted / "stuck_timeout";
       auto  take route A (through the opening when the robot fits past
             the obstacle, 2026-11-24), else the nearest point, through
             `on_auto_resolve` -- CommandSender's NAV_RESOLVE path, so every
             gate applies -- once per goal: a second stuck, or nothing to
             take, ends it aborted with the stuck reason;
       stop  end it aborted with the stuck reason.
     A terminal status after a stuck keeps `stuck`, so the console can still
     draw what was considered.

While stuck the goal keeps its hold and counts as active (`active`), so every
stop that ends a walk ends it too: E-Stop, NAV_CANCEL, a new NAV_GOTO
(superseded), TAKE_CONTROL, RELEASE_CONTROL, the remote, the relay going down,
the cloud-loss policy, idle power-down's suspension. Nothing moves while it is
stuck: the supervisor is disarmed and nothing is sent to Nav2.

`resolve()` is NAV_RESOLVE's body. It refuses a goal that is not stuck
(REJECTED_NAV_NOT_STUCK) and an option that was not offered
(REJECTED_NAV_UNKNOWN_OPTION), and then makes start()'s checks -- the caller's
own, the relay, the hold for a leg, and the supervisor's may_drive (E-Stop,
control, battery, state, localisation, zones, scans, /joy) -- synchronously
before it takes the goal back up. A refusal leaves the goal stuck, so the
operator may choose again before the deadline. Then:
  route   the goal goes `active` again under the same goal_id (stuck cleared),
          and the option's points are walked with Nav2's FollowPath
          (NavLink.send_route): the line chosen, not a new plan that could go
          back to the blocked spot. Its end: Nav2 succeeded -> succeeded for
          "A"/"B"; aborted / "reached_nearest" for "nearest" (it is not the
          goal); canceled / "returned_to_start" for "back". A FollowPath that
          fails is stuck again (nav2_aborted).
  retry   both costmaps are cleared first (NavLink.clear_costmaps, while the
          goal is still stuck), then the original goal is sent again with
          NavigateToPose from where the robot stands.
  cancel  ends it canceled ("operator"); the robot stays standing.
Nothing starts motion without a NAV_RESOLVE or the "auto" policy.

DOOR PROMPTS (2026-12-08, schema 0.0.43)
----------------------------------------
On a mission leg, a door drawn on the map (the run's doors, set_run_doors)
that is shut when the robot reaches it: the robot holds short of it, asks for
it to be opened, waits, walks through and thanks (nav_doors.py; spec
docs/superpowers/specs/2026-12-08-door-prompts-design.md §6). Off for tap
goals, with no doors, with NAV_DOOR_WAIT_S 0, and on a shared/ older than
0.0.43 (no NavDoorWait: the walk goes as before).

  * At the leg's start the relay works out its STATIC plan (route_options
    with `static`: the planning grid alone), and the doors it crosses are the
    doors on this leg (DoorWatch).
  * Each tick (`_watch_doors`, beside -- never inside -- the stuck detector):
    with the next door within DOOR_LOOKAHEAD_M, the relay is asked once a
    second whether the doorway is open (NavLink.doorway); "blocked" starts the
    wait. So does Nav2's own plan missing the door and running DOOR_DETOUR_M
    longer than the static plan (it went round a door it could not pass).
  * The backstop: a stuck leg (`_begin_stuck`) whose stuck spot is within
    DOOR_NEAR_M of a door on the leg that has had no wait yet waits there
    instead of taking `auto`. Stuck away from a door, it says "excuse me"
    (at most once per EXCUSE_ME_MIN_GAP_S per robot) and goes on as before.
  * The wait (`_begin_door_wait`, `_check_door`): disarmed at once, the drive
    stopped and the Nav2 goal cancelled, as a stuck walk is held -- but the
    goal stays `active`, with `door_wait` set. The stuck detector is
    suspended: nothing it watches runs while disarmed, Nav2's words are
    ignored, and it is reset on resume. Then nav_doors.DoorWait: "door_ask" at
    once and again at DOOR_REASK_S; two "clear" answers in a row resume
    (the same goal sent again, the alternative count untouched); at
    DOOR_WAIT_S it gives up into the stuck path (`no_progress` -> auto). One
    wait per door per leg.
  * After a resume, "door_thanks" once: when the robot has been inside the
    door and left it on the far side, or has DOOR_THANKS_PROGRESS_M less to go,
    within DOOR_THANKS_WINDOW_S.
  * Every end (`_end`: E-Stop, a take-over, Release, Stop mission, the cloud-
    loss policy, a new goal) ends the wait and stops the line being said --
    only that line (VoiceLines.stop). Nothing is resent. `door_wait` stays on
    the terminal status, as `stuck` does; only walking on clears it. An
    E-Stop also stops a door line still playing after its leg ended
    (command_sender).
  * During a wait only "clear" counts towards resuming; "unknown" neither
    counts nor breaks the run. On the approach, "unknown" walks on. A detour
    starts a wait only for the door within the lookahead (next_due).
  * `on_door_event(kind, label)`: "asked", "through", "gave_up", for the run
    log (MissionExecutor.door_event).

WHICH WORDS COUNT
-----------------
NavLink numbers goals and drops any goal_state word that names an earlier one,
so a terminal word already in the pipe when a new goal was sent can never end
the new goal (the stale-terminal-word gap the Task 5 review found). On top of
that, a terminal word for the current goal that arrives before Nav2 said
`accepted` is not trusted as an arrival: the relay never sends one, so it is
treated as an abort.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from collections import OrderedDict
from dataclasses import dataclass
from datetime import timedelta
from typing import TYPE_CHECKING, Awaitable, Callable, Optional

from clock import utc_now
from dobot_adapter import SdkExecutionError
from joy_mapping import JOY_HZ
from joy_trim import IN_PLACE_TURN_ON_RADPS, NAV_FORWARD_MIN_MPS
import nav_doors
import nav_stuck
from nav_link import NavLinkError
from nav_relay_process import IDLE_STILL_V_MPS, IDLE_STILL_W_RADPS
from safety_manager import NAV_OWNER_PREFIX
from shared.schemas.commands import MISSION_OWNER_PREFIX, NavGotoParams
from shared.schemas.robot_state import NavGoalState, NavGoalStatus

if TYPE_CHECKING:
    from drive_channel import DriveChannel
    from joy_driver import JoyDriver
    from nav_link import LocalisationCheck, NavLink, PlacedPose
    from nav_supervisor import NavSupervisor
    from safety_manager import SafetyManager

logger = logging.getLogger("robot_bridge.nav_goals")

# The relay child waits up to SERVER_WAIT_S (1 s) for the action server, then
# Nav2 answers in well under a second. Inside cmd_timeout_s's 30 s grace.
ACCEPT_TIMEOUT_S = 5.0

# An armed goal with no /cmd_vel and no terminal word for this long ends
# aborted ("nav2_silent"). Longer than Nav2's own wait and recovery behaviours,
# which can legitimately go quiet for tens of seconds. NAV_SILENT_GOAL_S.
SILENT_GOAL_S = 45.0

# Ended goals whose wait_for_end() futures are kept for a late waiter. A tap
# goal's is never awaited, so the oldest are dropped past this.
_KEPT_END_FUTURES = 16

# Re-checking after a walk-check stop (RE-CHECKING THE POSITION in the module
# doc). How long a stopped tap goal waits for the lidar to confirm or correct
# its position before it ends as it would have. NAV_RESUME_WAIT_S; 0 turns the
# wait off. On 2026-11-12 the idle correction came 2-15 s after the stops.
RESUME_WAIT_S = 15.0
# The refusals that may be re-checked: the walk check's
# (nav_supervisor.WalkLocalisationGate). AMCL's own bare "localization_lost"
# (the pose stale) has no colon and is not one of them.
WALK_CHECK_REASON_PREFIX = "localization_lost: "
# The reason an active goal carries while it waits, before the stop's own.
RECHECK_REASON_PREFIX = "rechecking_position: "
# How long the robot's odometry must have read still before this side asks
# the relay to check the position itself: the relay's idle check needs 1 s
# (nav_relay_process.IDLE_STILL_S) and ticks at 2 Hz, so it gets the first go.
# Still is the idle check's own rule (IDLE_STILL_V_MPS / IDLE_STILL_W_RADPS).
RESUME_STILL_S = 1.5
# An odom report older than this says nothing about stillness now (the relay
# sends ~22 a second).
RESUME_ODOM_MAX_AGE_S = 0.5
# After an answer that is not good ("lost", "unavailable", none), the next
# own check waits this long: a check costs the Jetson up to a few seconds.
RESUME_CHECK_GAP_S = 2.0

# A mission leg waiting for its position (wait_localised, MISSION LEGS in the
# module doc). How often the wait looks at the relay's latest word, and the
# least time between two of its own checks: the relay's own idle re-check
# spacing (nav_relay_process.IDLE_RECHECK_S), since over a 90 s wait the
# re-check's 2 s would be ~40 matches of up to a few seconds each on the Jetson.
LOCALISE_POLL_S = 0.5
LOCALISE_CHECK_GAP_S = 5.0

# A walk the supervisor drove is "stuck" while held (WHEN A WALK GETS STUCK).
LIVE_STATES = ("active", "stuck")
# The reason an active goal carries while its options are worked out.
STUCK_CHECKING_PREFIX = "stuck_checking: "
# How far back a pose may be and still say where the robot stands.
POSE_MAX_AGE_S = 2.0

StatusListener = Callable[[NavGoalStatus], None]
StartCheck = Callable[[], Optional[str]]
# on_resume: (goal_id, goal, initiated_by) -> None once the goal walks again,
# else why it did not (CommandSender.resend_nav_goal).
ResendGoal = Callable[[str, NavGotoParams, Optional[str]], Awaitable[Optional[str]]]
# on_auto_resolve: (goal_id, option_id, initiated_by) -> None once the goal
# walks the option, else why not (CommandSender.auto_resolve_nav).
AutoResolve = Callable[[str, str, Optional[str]], Awaitable[Optional[str]]]


def walk_end_xy(goal, route) -> Optional[tuple]:
    """Where a walk ends, in the map frame, for NavSupervisor's approach cap:
    the chosen route's last point when walking a NavRouteOption, else the
    goal's (x, y). None when neither is a finite pair."""
    try:
        if route is not None and getattr(route, "points", None):
            x, y = route.points[-1][0], route.points[-1][1]
        else:
            x, y = goal.x_m, goal.y_m
        x, y = float(x), float(y)
    except (AttributeError, TypeError, ValueError, IndexError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


# A route leg's drawn path (0.0.42) is walked as a route of this id: the
# goal's own heading at the end, an arrival like the goal's own.
DRAWN_OPTION_ID = "drawn"


@dataclass(frozen=True)
class DrawnRoute:
    """The line a route leg was drawn along, walked with FollowPath. Shaped
    like the NavRouteOption a stuck walk takes (option_id, points, length_m),
    which is all the walk reads of one."""

    option_id: str
    points: tuple
    length_m: float


def drawn_route(start, path, goal) -> Optional[DrawnRoute]:
    """The route a leg with a drawn `path` walks: from `start` (where the robot
    stands, if known), through the path's points, to the goal. None for no
    path, or for one with a point that is not a finite pair -- the leg then
    plans as before."""
    if not path:
        return None
    points = []
    try:
        for x, y in ([start] if start is not None else []) + list(path) + [(goal.x_m, goal.y_m)]:
            x, y = float(x), float(y)
            if not (math.isfinite(x) and math.isfinite(y)):
                return None
            if not points or points[-1] != (x, y):
                points.append((x, y))
    except (TypeError, ValueError):
        return None
    if len(points) < 2:
        return None
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:], strict=False))
    return DrawnRoute(DRAWN_OPTION_ID, tuple(points), length)


@dataclass
class _Stuck:
    """A goal held stuck (WHEN A WALK GETS STUCK)."""

    goal_id: str
    reason: str
    since: float           # self._clock()
    since_iso: str
    gen: int
    policy: str
    initiated_by: Optional[str]
    robot: Optional[tuple]
    failed_route: list
    # "computing" (options being worked out), "waiting" (published, waiting
    # for an answer), "resolving" (auto's answer in flight).
    phase: str = "computing"
    deadline: Optional[float] = None
    task: Optional[asyncio.Task] = None


@dataclass
class _DoorHold:
    """A leg held short of a shut door (DOOR PROMPTS)."""

    door: "nav_doors.Door"
    wait: "nav_doors.DoorWait"
    started: float          # self._clock()
    cause: str              # "blocked", "detour", or the stuck reason
    robot: Optional[tuple]
    model: object           # the NavDoorWait on the wire


@dataclass
class _Thanks:
    """After a resume: "door_thanks" once the robot is through."""

    door: "nav_doors.Door"
    since: float
    start_left: Optional[float]


@dataclass
class _Recheck:
    """A tap goal stopped by the walk check, waiting for its position."""

    goal_id: str
    goal: NavGotoParams
    initiated_by: Optional[str]
    reason: str  # the walk check's refusal: the goal's end reason if it does not resume
    hold: str  # nav:<goal_id>, which the goal keeps while it waits
    stopped_at: float  # self._clock()
    deadline: float
    restarts: int  # NavLink.restarts at the stop
    resending: bool = False
    still_since: Optional[float] = None
    check_task: Optional[asyncio.Task] = None
    last_check_at: Optional[float] = None
    # A good answer to this side's own check: (moved_m, turned_deg).
    confirmed: Optional[tuple] = None


def voice_lines_wait_s() -> float:
    """How long a door line waits for other speech (voice_lines.SPEECH_WAIT_S)."""
    return 3.0


def _utc_now_iso() -> str:
    return utc_now().isoformat()


def nav_stuck_now():
    """utc_now, by a name tests can replace for decide_by."""
    return utc_now()


def _walking_a_flight(supervisor) -> bool:
    """Is the supervisor walking a flight itself (tilt_flight.py)?"""
    walk = getattr(supervisor, "tilt_walk", None)
    return walk is not None and walk.active is True


class NavGoalController:
    def __init__(
        self,
        link: "NavLink",
        supervisor: "NavSupervisor",
        drive: "DriveChannel",
        safety: "SafetyManager",
        joy: "JoyDriver",
        on_status: StatusListener,
        *,
        accept_timeout_s: float = ACCEPT_TIMEOUT_S,
        period_s: float = 1.0 / JOY_HZ,
        wall_clock: Callable[[], str] = _utc_now_iso,
        clock: Callable[[], float] = time.monotonic,
        silent_goal_s: float = SILENT_GOAL_S,
        resume_wait_s: float = RESUME_WAIT_S,
        stuck_no_route_s: float = nav_stuck.NO_ROUTE_S,
        stuck_progress_window_s: float = nav_stuck.PROGRESS_WINDOW_S,
        stuck_min_progress_m: float = nav_stuck.MIN_PROGRESS_M,
        stuck_decide_s: float = nav_stuck.DECIDE_S,
        stuck_stall_s: float = nav_stuck.STALL_S,
        cruise_mps: float = 0.5,
        zone_check: Optional[Callable[[float, float], Optional[str]]] = None,
        stuck_schema=None,
        door_wait_s: float = nav_doors.DOOR_WAIT_S,
        door_reask_s: float = nav_doors.DOOR_REASK_S,
        door_lookahead_m: float = nav_doors.DOOR_LOOKAHEAD_M,
        door_schema=None,
    ) -> None:
        self._clock = clock
        # DOOR PROMPTS (0.0.43). The schema (robot_state with NavDoorWait):
        # None turns them off -- a device whose shared/ is older walks as before.
        self._door_schema = door_schema if door_schema is not None else nav_doors.load_door_schema()
        self._door_wait_s = door_wait_s
        self._door_reask_s = door_reask_s
        self._door_lookahead_m = door_lookahead_m
        # The run's doors (set_run_doors) and its lines (set_voice: VoiceLines).
        self._run_doors: tuple = ()
        self._voice = None
        # (kind, label) -> None: "asked" / "through" / "gave_up" (the run log).
        self.on_door_event: Optional[Callable[[str, str], None]] = None
        # The current leg's doors, the wait, and the thanks watch.
        self._door_watch: Optional[nav_doors.DoorWatch] = None
        self._door: Optional[_DoorHold] = None
        self._thanks: Optional[_Thanks] = None
        self._door_tasks: set[asyncio.Task] = set()
        # The doorway question in flight, its latest answer (door_id, state,
        # asked_at) and when it was last asked.
        self._doorway_task: Optional[asyncio.Task] = None
        self._doorway_answer: Optional[tuple] = None
        self._doorway_asked_at: Optional[float] = None
        self._last_excuse_me_at: Optional[float] = None
        # WHEN A WALK GETS STUCK. The schema (shared.schemas.robot_state with
        # NavStuck, 0.0.27): None turns stuck handling off -- a device whose
        # shared/ is older ends walks as before.
        self._stuck_schema = stuck_schema if stuck_schema is not None else nav_stuck.load_stuck_schema()
        self._detector = nav_stuck.StuckDetector(stuck_no_route_s, stuck_progress_window_s, stuck_min_progress_m,
                                                 stuck_stall_s)
        self._decide_s = stuck_decide_s
        self._cruise_mps = cruise_mps
        self._zone_check = zone_check
        # "ask" | "auto" | "stop", read when a goal gets stuck (main: the
        # bridge state's stored setting). A mission leg is always "auto".
        self.stuck_policy: Callable[[], str] = lambda: nav_stuck.DEFAULT_POLICY
        # Set by a staircase walked with Nav2 goals (stairs_nav2.py): "stop",
        # so a stuck goal on the stairs ends rather than detours off the
        # centre line. None: the policy above.
        self.stuck_policy_override: Optional[str] = None
        # Walks the option "auto" chose (CommandSender.auto_resolve_nav, wired
        # by main). None: "auto" ends the goal instead.
        self.on_auto_resolve: Optional[AutoResolve] = None
        # Greeter.people_distances: each person perception sees now, in
        # metres (None: too near for one); None when it is not looking.
        self.people_distances: Optional[Callable[[], Optional[list]]] = None
        self._stuck: Optional[_Stuck] = None
        self._stuck_tasks: set[asyncio.Task] = set()
        # The goal as sent, who sent it, where its walk started, and the
        # hold / speed cap it is armed with -- for a retry, the options and
        # taking it back up. Kept across a resolve, reset by a new goal.
        self._goal: Optional[NavGotoParams] = None
        self._initiated_by: Optional[str] = None
        self._origin: Optional[tuple] = None
        self._arm_owner: Optional[str] = None
        self._speed_cap: Optional[float] = None
        # The gait the goal walks in (0.0.50, nav_supervisor.nav_goal_gait),
        # for every arm: the start, a stuck resolve and a door's walk-on.
        self._gait: Optional[str] = None
        # What the goal is for (NavGoalStatus.purpose, 0.0.33): "return" for a
        # RETURN (Return home), "battery_return" / "approach" for a mission's
        # battery return and walk back (0.0.46), "goto" otherwise. Kept across
        # a resend.
        self._purpose = "goto"
        # The option being walked (NavRouteOption), None for the goal itself;
        # how many options this goal has taken.
        self._route = None
        self._alternatives = 0
        self._route_sampled_at: Optional[float] = None
        self._silent_goal_s = silent_goal_s
        self._resume_wait_s = resume_wait_s
        # Sends a stopped goal again (CommandSender.resend_nav_goal, wired by
        # main). None: no goal is ever re-checked or resumed.
        self.on_resume: Optional[ResendGoal] = None
        # The goal waiting for its position, or None.
        self._recheck: Optional[_Recheck] = None
        # The current tap goal's own NAV_GOTO, for a resend: (goal,
        # initiated_by); None for a mission leg.
        self._tap: Optional[tuple] = None
        # Whether the current goal has been resumed once already.
        self._resumed = False
        # The goal id a resend is in flight for, until it returns: a start()
        # for it once its wait has ended (a stop landed) is refused.
        self._resend_goal_id: Optional[str] = None
        self._resends: set[asyncio.Task] = set()
        self._link = link
        self._supervisor = supervisor
        self._drive = drive
        self._safety = safety
        self._joy = joy
        self._on_status = on_status
        self._accept_timeout_s = accept_timeout_s
        self._period_s = period_s
        self._wall_clock = wall_clock
        # The current goal's status, or the last terminal one; None before any.
        self._status: Optional[NavGoalStatus] = None
        # Bumped on every start and every end: a start that finds it moved
        # across an await knows its goal ended (or was replaced) meanwhile.
        self._gen = 0
        # Whether Nav2 has accepted the current goal, and when (self._clock).
        self._accepted = False
        self._accepted_at = 0.0
        # Set when the current goal is accepted or ends; start() waits on it.
        self._settled: Optional[asyncio.Event] = None
        # The async half of each end in flight (drive stop, cancel, release).
        self._tails: set[asyncio.Task] = set()
        # The hold the current goal runs under (mission leg: the mission's; tap
        # goal: nav:<goal_id>), and the one it acquired itself -- None for a
        # mission leg, which never takes or releases a hold.
        self._owner: Optional[str] = None
        self._acquired: Optional[str] = None
        # goal_id -> future resolved with the goal's terminal status.
        self._end_futures: "OrderedDict[str, asyncio.Future]" = OrderedDict()
        supervisor.on_refusal = self._on_refusal
        # The flight walk (tilt_flight.py): while the bridge walks a flight,
        # Nav2's word on the goal and the stuck rules wait; at level ground
        # the goal goes back to Nav2 if Nav2 dropped it meanwhile.
        self._nav2_dropped_on_flight: Optional[str] = None
        self._flight_tasks: set = set()
        if hasattr(supervisor, "on_flight_walk"):
            supervisor.on_flight_walk = self._on_flight_walk
        link.on_goal_state = self._on_goal_state

    # -- state -----------------------------------------------------------

    @property
    def supervisor(self) -> "NavSupervisor":
        return self._supervisor

    @property
    def status(self) -> Optional[NavGoalStatus]:
        return self._status

    @property
    def active(self) -> bool:
        """A goal is walking (or waiting for Nav2 to accept it), or held
        stuck: everything that ends a walk ends either."""
        return self._status is not None and self._status.state in LIVE_STATES

    @property
    def stuck(self) -> bool:
        """A goal is held stuck, or its options are being worked out."""
        return self._stuck is not None

    def stuck_option(self, goal_id: str, option_id: Optional[str]):
        """Why NAV_RESOLVE for (goal_id, option_id) is refused now, or None.
        option_id None asks about the goal only."""
        status = self._status
        if status is None or status.goal_id != goal_id or status.state != "stuck" or self._stuck is None:
            return (f"REJECTED_NAV_NOT_STUCK: goal {goal_id!r} is not waiting for a decision"
                    + ("" if status is None else f" (the robot's goal is {status.goal_id!r}, {status.state})"))
        if option_id is not None and (status.stuck is None or status.stuck.option(option_id) is None):
            offered = ", ".join(o.option_id for o in status.stuck.options()) if status.stuck else ""
            return f"REJECTED_NAV_UNKNOWN_OPTION: {option_id!r} was not offered (offered: {offered or 'none'})"
        return None

    @property
    def door_waiting(self) -> bool:
        """A leg is held at a shut door (DOOR PROMPTS); it reads `active`."""
        return self._door is not None

    def set_run_doors(self, doors) -> None:
        """The run's doors (nav_doors.Door, parsed), for the legs that start
        from now on; () at the run's end."""
        self._run_doors = tuple(doors or ())

    def set_voice(self, voice) -> None:
        """The voice_lines.VoiceLines the door prompts speak through."""
        self._voice = voice

    @property
    def rechecking(self) -> bool:
        """A goal stopped by the walk check is waiting for its position, or
        being sent again (it still reads `active`)."""
        return self._recheck is not None

    def is_resend(self, goal_id: str) -> bool:
        """Whether a NAV_GOTO for `goal_id` is this controller's own resend of
        the goal waiting now."""
        recheck = self._recheck
        return recheck is not None and recheck.resending and recheck.goal_id == goal_id

    def end_recheck(self, reason: str) -> Optional[asyncio.Task]:
        """End a goal waiting for its position now, `canceled` with `reason`,
        and resend nothing: a command that overrides it has arrived. No-op
        (None) when no goal waits. Synchronous like halt()."""
        if self._recheck is None:
            return None
        logger.info("nav goal %s: position re-check ended (%s); it will not resume",
                    self._recheck.goal_id, reason)
        return self.halt("canceled", reason)

    @property
    def owner(self) -> Optional[str]:
        """The hold the current (or last) goal runs under."""
        return self._owner

    def unavailable_reason(self) -> Optional[str]:
        """Why no goal can start now (the relay child), or None."""
        return self._link.unavailable_reason()

    # -- starting ----------------------------------------------------------

    async def start(
        self, goal_id: str, goal: NavGotoParams, may_start: StartCheck = lambda: None, *,
        owner: Optional[str] = None, speed_cap: Optional[float] = None,
        initiated_by: Optional[str] = None, purpose: str = "goto", path=None,
        takes_over_from: Optional[str] = None, gait: Optional[str] = None,
    ) -> None:
        """NAV_GOTO: returns once Nav2 has accepted the goal. Raises
        SdkExecutionError("<CODE>: <why>") if it is refused or ends first.
        `goal` has been validated (and its map checked) by the caller;
        `may_start` is the caller's own last-moment check, run with the rest.

        `owner` (a mission leg): the goal runs under that hold, which must be
        the current one, and no hold is taken or released. `speed_cap` caps
        the linear speed forwarded, in m/s (the supervisor scales the turn
        rate with it). `initiated_by`: who sent a tap goal, kept so the goal
        can be sent again as them after a position re-check. `purpose`
        (0.0.33): "return" for RETURN, published on NavGoalStatus so the
        console can say "Returning home" / "Home". `path` (0.0.42, a route
        leg's drawn line): map-frame (x, y) points between here and the
        goal; the walk follows them with FollowPath (drawn_route) instead of
        letting Nav2 plan, and a stuck walk is handled exactly as a planned
        one -- its other ways are worked out to the goal.
        `takes_over_from` (a tap goal only): the person holding control who
        sent it, whose hold the walk takes (WALK TAKES OVER in the module
        doc). Applies only if they still hold control at the checks.
        `gait` (0.0.50): the gait the walk goes in, already switched into by
        the caller (command_sender._switch_for_walk); None: the robot type's
        default. Judged by may_drive and kept for every re-arm of this goal.

        The resend of a goal waiting for its position (is_resend) takes the
        goal back up under the same id and hold, with no `superseded` in
        between; one whose wait has ended meanwhile is refused."""
        # An earlier goal's end must finish first: its cancel has to reach the
        # child BEFORE this goal does, or it would cancel this one.
        await self._drain_tails()

        # --- synchronous from here until the goal is handed over ---
        resuming = self.is_resend(goal_id)
        if not resuming and goal_id == self._resend_goal_id:
            raise SdkExecutionError(
                "REJECTED_NAV_CANCELLED: the goal's position re-check ended before it could resume")
        unavailable = self._link.unavailable_reason()
        if unavailable is not None:
            raise SdkExecutionError(f"REJECTED_NAV_UNAVAILABLE: {unavailable}")
        blocked = may_start()
        if blocked is not None:
            raise SdkExecutionError(blocked)
        if owner is not None and self._safety.control_owner != owner:
            raise SdkExecutionError(
                f"REJECTED_NOT_CONTROL_OWNER: the leg runs under {owner}, but control is held by "
                f"{self._safety.control_owner or 'nobody'}")
        handover = None
        if (owner is None and takes_over_from is not None
                and not takes_over_from.startswith((NAV_OWNER_PREFIX, MISSION_OWNER_PREFIX))
                and self._safety.control_owner == takes_over_from):
            handover = takes_over_from
        # A hand-over is judged as the person's own goal: their hold is no
        # rival. Every other rule still applies, before they lose it.
        refusal = self._supervisor.may_drive(owner if owner is not None else handover, gait=gait)
        if refusal is not None:
            raise SdkExecutionError(f"REJECTED_NAV_REFUSED: {refusal}")

        if resuming:
            # The same goal walks again: its wait is over, and it was never
            # reported ended. Resumed once, never again. Its resend comes as
            # a NAV_GOTO (resend_nav_goal), so a Return home keeps its own
            # purpose here.
            purpose = self._purpose
            self._clear_recheck()
            self._resumed = True
            self._route = None
        elif self.active:
            # Replacing a goal. Until Nav2 accepts the new one, its /cmd_vel
            # still steers toward the old goal: stop forwarding it now. The
            # old goal is told it was superseded; the new one's `active`,
            # published below, is what stays on the wire.
            self._clear_recheck()
            self._clear_stuck()
            self._clear_doors()
            self._supervisor.disarm()
            self._status = self._status.model_copy(update={
                "state": "canceled", "reason": "superseded", "updated_at": self._wall_clock()})
            self._publish()
            self._resolve_end()
            self._resumed = False
        else:
            self._resumed = False
        self._gen += 1
        gen = self._gen
        if self._settled is not None:
            self._settled.set()  # wakes a start this one replaces
        settled = self._settled = asyncio.Event()
        self._accepted = False
        self._purpose = purpose
        self._status = NavGoalStatus(
            goal_id=goal_id, x_m=goal.x_m, y_m=goal.y_m, yaw_rad=goal.yaw_rad,
            map_id=goal.map_id, state="active", updated_at=self._wall_clock(),
            # Ignored by a shared/ older than 0.0.33, which has no such field.
            purpose=purpose,
        )
        kept = self._end_futures.get(goal_id)
        if kept is None or kept.done():
            self._end_futures[goal_id] = asyncio.get_running_loop().create_future()
        while len(self._end_futures) > _KEPT_END_FUTURES:
            self._end_futures.popitem(last=False)
        if owner is None:
            self._owner = self._acquired = NAV_OWNER_PREFIX + goal_id
            if handover is not None:
                logger.info("nav goal %s: the walk takes control from %s", goal_id, handover)
            # Replaces a hand-over's person in the same step: no moment with
            # nobody holding the robot.
            self._safety.acquire_control(self._acquired)
            self._tap = (goal, initiated_by)
        else:
            self._owner, self._acquired = owner, None
            self._tap = None
        if not resuming:
            # A new walk: its own start point, its own one alternative.
            self._origin = self._robot_xy()
            self._alternatives = 0
            self._route = drawn_route(self._origin, path, goal)
            if self._route is not None:
                logger.info("nav goal %s: following the drawn path (%d points, %.1f m)",
                            goal_id, len(self._route.points), self._route.length_m)
            self._clear_doors()
        self._goal, self._initiated_by = goal, initiated_by
        self._arm_owner, self._speed_cap = owner, speed_cap
        self._gait = gait
        self._publish()
        try:
            await self._hand_over(gen, goal, settled, route=self._route)
        except asyncio.CancelledError:
            # The command's own budget ran out, or the bridge is stopping: a
            # goal registered but never armed must not hold control, or sit in
            # Nav2, with nobody waiting on it.
            self._end(gen, "refused", "nav_start_cancelled", stop=True, cancel=True)
            raise
        except SdkExecutionError:
            self._give_back(handover, goal_id)
            raise
        # No await between this check and arming: a stop cannot slip in.
        if gen != self._gen or not self._accepted:
            self._give_back(handover, goal_id)
            raise SdkExecutionError(self._why_not_started(goal_id))
        self._supervisor.arm(owner, speed_cap, goal_xy=walk_end_xy(goal, self._route), gait=gait)
        if not resuming:
            self._plan_doors(goal)

    # Nav2's own refusals of a goal that never moved the robot (_hand_over).
    _NAV2_REFUSALS = ("nav2_rejected", "nav2_no_response")

    def _give_back(self, handover: Optional[str], goal_id: str) -> None:
        """A hand-over (WALK TAKES OVER) that Nav2 refused: the person gets
        their hold back. Only for Nav2's own refusal of THIS goal (rejected,
        no answer, the link failing) -- never after a stop, a newer goal or
        anyone else taking control -- and only while our own hold, or nobody,
        has the robot. The goal's tail, if still to run, then leaves the hold
        alone (it releases only its own)."""
        if handover is None or self._safety.estop_active:
            return
        status = self._status
        if status is None or status.goal_id != goal_id or status.state != "refused":
            return
        reason = status.reason or ""
        if reason not in self._NAV2_REFUSALS and not reason.startswith("nav_link: "):
            return
        if self._safety.control_owner not in (None, NAV_OWNER_PREFIX + goal_id):
            return
        logger.info("nav goal %s: Nav2 refused it (%s); control goes back to %s", goal_id, reason, handover)
        self._safety.acquire_control(handover)

    async def _hand_over(self, gen: int, goal: NavGotoParams, settled: asyncio.Event, route=None) -> None:
        """Send the goal -- or the chosen `route` (a NavRouteOption), walked
        with FollowPath -- and wait for Nav2 to accept it, or for it to end."""
        try:
            if route is None:
                await self._link.send_goal(goal.x_m, goal.y_m, goal.yaw_rad)
            else:
                # The goal's own heading at the goal; anywhere else, along the line.
                yaw = goal.yaw_rad if route.option_id in ("A", "B", DRAWN_OPTION_ID) else None
                await self._link.send_route(route.points, yaw)
        except NavLinkError as exc:
            await self._end_and_wait(gen, "refused", f"nav_link: {exc}", stop=True, cancel=False)
            raise SdkExecutionError(f"REJECTED_NAV_UNAVAILABLE: {exc}") from None
        if gen != self._gen:
            return
        try:
            await asyncio.wait_for(settled.wait(), timeout=self._accept_timeout_s)
        except asyncio.TimeoutError:
            await self._end_and_wait(gen, "refused", "nav2_no_response", stop=True, cancel=True)
            raise SdkExecutionError(
                "REJECTED_NAV2_NO_RESPONSE: Nav2 did not accept the goal within "
                f"{self._accept_timeout_s:g}s -- it has been cancelled"
            ) from None

    def _why_not_started(self, goal_id: str) -> str:
        status = self._status
        if status is None or status.goal_id != goal_id:
            return "REJECTED_NAV_SUPERSEDED: a newer goal replaced this one before Nav2 accepted it"
        if status.reason == "nav2_rejected":
            return ("REJECTED_NAV2_REJECTED: Nav2 refused the goal (no path to it, or it is "
                    "inside an obstacle)")
        return f"REJECTED_NAV_ENDED: the goal ended before Nav2 accepted it ({status.state}: {status.reason})"

    # -- a stuck walk (WHEN A WALK GETS STUCK in the module doc) -----------------

    async def resolve(self, goal_id: str, choice: str, option_id: Optional[str] = None,
                      may_start: StartCheck = lambda: None) -> None:
        """NAV_RESOLVE: answer a stuck goal. Returns once Nav2 has accepted
        the route or the retried goal (or at once for cancel). Raises
        SdkExecutionError("<CODE>: <why>") when refused -- the goal then
        stays stuck -- or when it ends before Nav2 accepts it."""
        refused = self.stuck_option(goal_id, option_id if choice == "route" else None)
        if refused is not None:
            raise SdkExecutionError(refused)
        if choice == "cancel":
            await self.stop("canceled", "operator")
            return
        if choice not in ("route", "retry"):
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: no such choice {choice!r}")
        await self._drain_tails()
        if choice == "retry":
            # While still stuck: nothing is walking, and a clear that fails
            # still lets the retry go (Nav2 may plan anyway).
            why = await self._link.clear_costmaps()
            if why is not None:
                logger.warning("nav goal %s: the costmaps were not cleared before the retry (%s); "
                               "retrying anyway", goal_id, why)

        # --- synchronous from here until the goal is handed over ---
        refused = self.stuck_option(goal_id, option_id if choice == "route" else None)
        if refused is not None:
            raise SdkExecutionError(refused)
        unavailable = self._link.unavailable_reason()
        if unavailable is not None:
            raise SdkExecutionError(f"REJECTED_NAV_UNAVAILABLE: {unavailable}")
        blocked = may_start()
        if blocked is not None:
            raise SdkExecutionError(blocked)
        owner = self._arm_owner
        holder = self._safety.control_owner
        expected = owner if owner is not None else self._acquired
        if holder != expected:
            raise SdkExecutionError(
                f"REJECTED_NOT_CONTROL_OWNER: the walk runs under {expected}, but control is held by "
                f"{holder or 'nobody'}")
        refusal = self._supervisor.may_drive(owner, gait=self._gait)
        if refusal is not None:
            raise SdkExecutionError(f"REJECTED_NAV_REFUSED: {refusal}")

        option = self._status.stuck.option(option_id) if choice == "route" else None
        self._clear_stuck()
        if option is not None:
            self._alternatives += 1
        self._route = option
        self._gen += 1
        gen = self._gen
        if self._settled is not None:
            self._settled.set()
        settled = self._settled = asyncio.Event()
        self._accepted = False
        self._status = self._status.model_copy(update={
            "state": "active", "reason": None, "stuck": None, "updated_at": self._wall_clock()})
        logger.info("nav goal %s: %s", goal_id,
                    f"walking option {option.option_id} ({option.length_m:.1f} m)" if option is not None
                    else "retrying the goal after clearing the costmaps")
        self._publish()
        try:
            await self._hand_over(gen, self._goal, settled, route=option)
        except asyncio.CancelledError:
            self._end(gen, "refused", "nav_start_cancelled", stop=True, cancel=True)
            raise
        if gen != self._gen or not self._accepted:
            raise SdkExecutionError(self._why_not_started(goal_id))
        self._supervisor.arm(owner, self._speed_cap, goal_xy=walk_end_xy(self._goal, option), gait=self._gait)

    def _robot_xy(self) -> Optional[tuple]:
        """Where AMCL has the robot now, from the relay's pose report; None
        when there is none fresh."""
        pose = self._link.last_pose
        if pose is None or self._clock() - pose.captured_at > POSE_MAX_AGE_S:
            return None
        if not (math.isfinite(pose.x_m) and math.isfinite(pose.y_m)):
            return None
        return (pose.x_m, pose.y_m)

    def _policy(self) -> str:
        if self.stuck_policy_override in nav_stuck.POLICIES:
            return self.stuck_policy_override
        if self._acquired is None:
            return nav_stuck.LEG_POLICY  # a mission leg: nobody is there to ask
        try:
            policy = self.stuck_policy()
        except Exception:
            logger.exception("reading the stuck policy failed; asking")
            return nav_stuck.DEFAULT_POLICY
        return policy if policy in nav_stuck.POLICIES else nav_stuck.DEFAULT_POLICY

    def _flight_walking(self) -> bool:
        return _walking_a_flight(self._supervisor)

    def _on_flight_walk(self, active: bool) -> None:
        """The supervisor's flight walk began (True) or handed back (False)."""
        now = self._clock()
        self._detector.reset(now)
        self._route_sampled_at = None
        if active:
            self._nav2_dropped_on_flight = None
            return
        if self._accepted_at is not None:
            self._accepted_at = now   # Nav2's silence is judged from the landing
        dropped, self._nav2_dropped_on_flight = self._nav2_dropped_on_flight, None
        if dropped is None or not self.active or self._goal is None or not self._supervisor.armed:
            return
        logger.warning("nav goal %s: level ground after the flight; sending it to Nav2 again (it said %s on "
                       "the flight)", self._status.goal_id if self._status else "?", dropped)
        gen = self._gen
        self._accepted = False
        settled = self._settled = asyncio.Event()
        task = asyncio.ensure_future(self._hand_back(gen, settled))
        self._flight_tasks.add(task)
        task.add_done_callback(self._flight_tasks.discard)

    async def _hand_back(self, gen: int, settled: asyncio.Event) -> None:
        # Scheduled, not run: the goal may have ended or been replaced since.
        if gen != self._gen or self._goal is None or not self._supervisor.armed:
            return
        try:
            await self._hand_over(gen, self._goal, settled, route=self._route)  # type: ignore[arg-type]
        except SdkExecutionError as exc:
            logger.warning("nav goal: sending it again after the flight failed: %s", exc)
        except Exception:  # noqa: BLE001 -- never the loop
            logger.exception("nav goal: sending it again after the flight failed")

    def _detect_stuck(self) -> Optional[str]:
        """no_route / no_progress for the armed, accepted goal, or None."""
        if self._stuck_schema is None or not self._accepted or not self._supervisor.armed:
            return None
        if _walking_a_flight(self._supervisor):
            return None     # the bridge walks the flight; judged again at level ground
        now = self._clock()
        route = self._route
        sample = None
        if route is None:
            sample = self._link.last_nav_path
            self._detector.on_path(sample, now)
        if self._route_sampled_at is None or now - self._route_sampled_at >= nav_stuck.ROUTE_SAMPLE_S:
            self._route_sampled_at = now
            if route is not None:
                self._detector.distance(now, nav_stuck.remaining_length(route.points, self._robot_xy()))
            else:
                self._detector.measure(sample, self._robot_xy(), now)
        self._detector.still(now, self._nothing_to_act_on(), self._robot_pose())
        reason = self._detector.reason(now)
        stalled = self._detector.stalled_s(now)
        if reason == "no_progress" and self._detector.stall_s > 0 and stalled >= self._detector.stall_s:
            logger.info("nav goal %s: the robot has stood %.1f s with nothing it can act on (Nav2 asking "
                        "under %.3f m/s and %.2f rad/s, or nothing)", self._status.goal_id, stalled,
                        NAV_FORWARD_MIN_MPS, IN_PLACE_TURN_ON_RADPS)
        return reason

    def _nothing_to_act_on(self) -> bool:
        """Whether the supervisor's last drive is one the robot cannot act on:
        none, or a crawl and a turn under the slowest the robot steps
        (joy_trim drops those). The stall rule's input (nav_stuck)."""
        sent = getattr(self._supervisor, "last_sent", None)
        if sent is None:
            return True
        try:
            vx, vy, wz = (float(v) for v in sent)
        except (TypeError, ValueError):
            return False
        return abs(vx) < NAV_FORWARD_MIN_MPS and abs(vy) < NAV_FORWARD_MIN_MPS and abs(wz) < IN_PLACE_TURN_ON_RADPS

    def _robot_pose(self) -> Optional[tuple]:
        """(x, y, yaw in radians) from a fresh pose report, or None."""
        pose = getattr(self._link, "last_pose", None)
        if pose is None or self._clock() - pose.captured_at > POSE_MAX_AGE_S:
            return None
        return (pose.x_m, pose.y_m, pose.yaw_rad)

    def _begin_stuck(self, reason: str, *, door_checked: bool = False) -> None:
        """Hold the goal: disarm now, then stop, cancel, work out the options
        and publish them (_enter_stuck). On a mission leg, a stuck spot at a
        door that has had no wait yet waits there instead (DOOR PROMPTS);
        `door_checked`: that wait has just given up."""
        self._supervisor.disarm()
        if self._route is not None:
            failed = list(self._route.points)
        else:
            sample = self._link.last_nav_path
            failed = list(sample.points) if sample is not None else []
        if not door_checked and self._stuck_at_door(reason, failed):
            return
        stuck = _Stuck(
            goal_id=self._status.goal_id, reason=reason, since=self._clock(), since_iso=self._wall_clock(),
            # A leg answers as its mission, whatever sent the leg.
            gen=self._gen, policy=self._policy(), initiated_by=self._arm_owner or self._initiated_by,
            robot=self._robot_xy(), failed_route=failed,
        )
        self._stuck = stuck
        self._status = self._status.model_copy(update={
            "reason": STUCK_CHECKING_PREFIX + reason, "updated_at": self._wall_clock()})
        logger.warning("nav goal %s is stuck (%s); stopping and working out other ways (policy %s)",
                       stuck.goal_id, reason, stuck.policy)
        self._publish()
        task = asyncio.ensure_future(self._enter_stuck(stuck))
        stuck.task = task
        self._stuck_tasks.add(task)
        task.add_done_callback(self._stuck_tasks.discard)

    async def _enter_stuck(self, stuck: _Stuck) -> None:
        try:
            try:
                await self._drive.stop()
            except Exception:
                logger.exception("nav drive stop failed while holding a stuck goal")
            if stuck.reason != "nav2_aborted":
                await self._link.cancel_goal()  # never raises
            if self._stuck is not stuck:
                return
            built = await self._stuck_options(stuck)
        except asyncio.CancelledError:
            raise
        except Exception:
            logger.exception("working out a stuck goal's options failed")
            built = None
        if self._stuck is not stuck:
            return
        if built is None:
            self._end(stuck.gen, "aborted", stuck.reason, stop=False, cancel=False)
            return
        model, notes = built
        deadline = None
        if stuck.policy == "ask":
            deadline = self._clock() + self._decide_s
            decide_by = (nav_stuck_now() + timedelta(seconds=self._decide_s)).isoformat()
            model = model.model_copy(update={"decide_by": decide_by})
        stuck.phase, stuck.deadline = "waiting", deadline
        self._status = self._status.model_copy(update={
            "state": "stuck", "reason": stuck.reason, "stuck": model, "updated_at": self._wall_clock()})
        logger.warning("nav goal %s held stuck (%s): %s%s", stuck.goal_id, stuck.reason, nav_stuck.describe(model),
                       ("; " + "; ".join(notes)) if notes else "")
        self._publish()
        if stuck.policy == "stop":
            self._end(stuck.gen, "aborted", stuck.reason, stop=False, cancel=False)
        elif stuck.policy == "auto":
            await self._auto(stuck, model)

    async def _stuck_options(self, stuck: _Stuck):
        """(NavStuck, notes), or None without the schema."""
        schema = self._stuck_schema
        if schema is None:
            return None
        goal = self._goal
        stuck_at = nav_stuck.stuck_spot(stuck.failed_route, stuck.robot)
        answer = None
        if stuck.robot is None:
            logger.warning("nav goal %s: no fresh position, so no other ways are offered", stuck.goal_id)
        else:
            try:
                answer = await self._link.route_options(
                    stuck.robot, (goal.x_m, goal.y_m), start=self._origin, stuck_at=stuck_at,
                    block_m=nav_stuck.BLOCK_M if stuck_at is not None else 0.0,
                    inflate_m=nav_stuck.INFLATE_M, budget_s=nav_stuck.OPTIONS_BUDGET_S)
            except NavLinkError as exc:
                logger.warning("nav goal %s: the other ways could not be worked out (%s)", stuck.goal_id, exc)
        speed = goal.max_speed_mps or self._cruise_mps
        return nav_stuck.build_stuck(
            schema, stuck.reason, stuck.since_iso, stuck.failed_route,
            stuck_at if stuck_at is not None else stuck.robot, answer, speed, self._zone_check)

    async def _auto(self, stuck: _Stuck, model) -> None:
        """"auto": walk option A once per goal -- through the opening when the
        robot fits past what blocked it, else the other way (route_options,
        2026-11-24)."""
        option_id = nav_stuck.auto_choice(model)
        if self._alternatives >= 1:
            logger.warning("nav goal %s stuck again after taking an alternative; ending it", stuck.goal_id)
            self._end(stuck.gen, "aborted", stuck.reason, stop=False, cancel=False)
            return
        if option_id is None or self.on_auto_resolve is None:
            logger.warning("nav goal %s: nothing to take on its own; ending it", stuck.goal_id)
            self._end(stuck.gen, "aborted", stuck.reason, stop=False, cancel=False)
            return
        stuck.phase = "resolving"
        logger.info("nav goal %s: taking option %s by itself (auto)", stuck.goal_id, option_id)
        try:
            failure = await self.on_auto_resolve(stuck.goal_id, option_id, stuck.initiated_by)
        except Exception as exc:  # noqa: BLE001 -- a failed resolve ends the goal, never the loop
            logger.exception("auto-resolving nav goal %s failed", stuck.goal_id)
            failure = repr(exc)
        if self._stuck is stuck:
            logger.warning("nav goal %s: option %s did not start (%s); ending it", stuck.goal_id, option_id,
                           failure or "refused")
            self._end(stuck.gen, "aborted", stuck.reason, stop=False, cancel=False)

    async def _check_stuck(self, stuck: _Stuck) -> None:
        if stuck.phase == "waiting" and stuck.deadline is not None and not self._clock() < stuck.deadline:
            logger.warning("nav goal %s: nobody chose within %.0f s; ending it", stuck.goal_id, self._decide_s)
            await self._end_and_wait(stuck.gen, "aborted", "stuck_timeout", stop=True, cancel=False)

    def _clear_stuck(self) -> None:
        """Forget the stuck goal. Its task is cancelled only while it is
        still working out the options. In "resolving" it is the auto path,
        awaiting the very NAV_RESOLVE that clears it: cancelling it would
        cancel that resolve's hand-over (asyncio.wait_for runs it in a task
        of its own on Python 3.10, the device's), and it looks for itself
        once that returns."""
        stuck, self._stuck = self._stuck, None
        if (stuck is not None and stuck.phase == "computing" and stuck.task is not None
                and not stuck.task.done() and stuck.task is not asyncio.current_task()):
            stuck.task.cancel()

    # -- door prompts (DOOR PROMPTS in the module doc) ---------------------------

    def _is_leg(self) -> bool:
        return self._acquired is None and self._arm_owner is not None

    def _doors_on(self) -> bool:
        """Door waits for the current goal: a leg, doors, the schema, and
        NAV_DOOR_WAIT_S above 0."""
        return (self._door_schema is not None and self._door_wait_s > 0 and bool(self._run_doors)
                and self._is_leg())

    def _clear_doors(self, stop_speech: bool = False) -> None:
        """Forget the leg's doors, the wait and the thanks. Synchronous. The
        line being said stops with a wait, or with `stop_speech` (every end
        but an arrival). A static plan still being worked out lands nowhere:
        it checks the watch is still this one."""
        hold, self._door = self._door, None
        self._thanks = None
        self._door_watch = None
        self._doorway_answer = None
        self._doorway_asked_at = None
        task, self._doorway_task = self._doorway_task, None
        if task is not None and not task.done():
            task.cancel()
        if (hold is not None or stop_speech) and self._voice is not None:
            self._voice.stop()

    def _door_event(self, kind: str, door) -> None:
        listener = self.on_door_event
        if listener is None:
            return
        try:
            listener(kind, door.label)
        except Exception:  # noqa: BLE001 -- the run log never stops a walk
            logger.exception("door event listener failed")

    def _speak(self, key: str, wait_s: float = 0.0) -> None:
        """Say a line in the background (VoiceLines: never under the E-Stop,
        never over other speech). The walk never waits for it."""
        voice = self._voice
        if voice is None:
            return
        task = asyncio.ensure_future(voice.say(key, wait_s=wait_s))
        self._door_tasks.add(task)
        task.add_done_callback(self._door_tasks.discard)

    def _plan_doors(self, goal: NavGotoParams) -> None:
        """At a leg's start: its static plan, and the doors on it."""
        if not self._doors_on():
            return
        watch = nav_doors.DoorWatch(self._run_doors, lookahead_m=self._door_lookahead_m)
        self._door_watch = watch
        task = asyncio.ensure_future(self._plan_doors_now(watch, goal))
        self._door_tasks.add(task)
        task.add_done_callback(self._door_tasks.discard)

    async def _plan_doors_now(self, watch: "nav_doors.DoorWatch", goal: NavGotoParams) -> None:
        robot = self._robot_xy() or self._origin
        route = None
        if self._route is not None and self._route.option_id == DRAWN_OPTION_ID:
            # A leg with a drawn path (0.0.42) walks that line, not Nav2's
            # plan, so its doors are the ones on the drawn line.
            route = list(self._route.points)
        elif robot is not None:
            try:
                answer = await self._link.route_options(
                    robot, (goal.x_m, goal.y_m), block_m=0.0, inflate_m=nav_stuck.INFLATE_M,
                    budget_s=nav_stuck.OPTIONS_BUDGET_S, static=True)
                if answer.routes:
                    route = list(answer.routes[0].points)
            except NavLinkError as exc:
                logger.info("nav goal %s: no static plan for its doors (%s)",
                            self._status.goal_id if self._status else "?", exc)
        # Keyed on the watch, not the generation: a door wait's resume moves
        # _gen within the same leg, and the leg still needs its plan. A new
        # leg, or the leg's end, replaces or drops the watch.
        if self._door_watch is not watch:
            return
        watch.plan(route)
        if watch.crossings:
            logger.info("nav goal %s crosses %s", self._status.goal_id,
                        ", ".join(f"{c.door.label} at {c.along_m:.1f} m" for c in watch.crossings))

    def _ask_doorway(self, door, robot) -> None:
        """Ask the relay about `door`, at most once per DOORWAY_POLL_S."""
        if robot is None or (self._doorway_task is not None and not self._doorway_task.done()):
            return
        now = self._clock()
        if self._doorway_asked_at is not None and now - self._doorway_asked_at < nav_doors.DOORWAY_POLL_S:
            return
        self._doorway_asked_at = now
        self._doorway_task = asyncio.ensure_future(self._doorway_query(door, robot, now))

    async def _doorway_query(self, door, robot, asked_at: float) -> None:
        state = await self._link.doorway(door.polygon, robot, nav_stuck.INFLATE_M)
        self._doorway_answer = (door.door_id, state, asked_at)

    def _take_doorway(self, door, since: float) -> Optional[str]:
        answer = self._doorway_answer
        if answer is None or answer[0] != door.door_id or answer[2] < since:
            return None
        self._doorway_answer = None
        return answer[1]

    def _watch_doors(self) -> bool:
        """The tick's door check on a walking leg. True when it has started a
        wait (the tick then judges nothing else)."""
        watch = self._door_watch
        if (watch is None or not watch.planned or not self._accepted or not self._supervisor.armed
                or self._route is not None or self._door is not None or not self._doors_on()):
            return False
        robot = self._robot_xy()
        # Only the door within the lookahead: a detour round one farther off
        # is looked at again as the robot comes up to it.
        due = watch.next_due(robot)
        if due is None:
            return False
        sample = self._link.last_nav_path
        if sample is not None and not sample.planning_failed and len(sample.points) >= 2:
            static_left = watch.remaining(tuple(sample.points[0]))
            if watch.detour(sample.points, sample.length_m, due, static_left):
                logger.warning("nav goal %s: Nav2 planned round %s (%.1f m against %.1f m through it)",
                               self._status.goal_id, due.label, sample.length_m or 0.0, static_left or 0.0)
                self._begin_door_wait(due, "detour")
                return True
        state = self._take_doorway(due, 0.0)
        if state == "blocked":
            self._begin_door_wait(due, "blocked")
            return True
        self._ask_doorway(due, robot)
        return False

    def _stuck_at_door(self, reason: str, failed: list) -> bool:
        """The backstop (and "excuse me"): on a leg, True when the stuck spot
        is at a door with no wait yet, which then waits."""
        if self._door_schema is None or not self._is_leg():
            return False
        robot = self._robot_xy()
        watch = self._door_watch
        if watch is None and self._doors_on():
            watch = self._door_watch = nav_doors.DoorWatch(self._run_doors, lookahead_m=self._door_lookahead_m)
            watch.plan(None)
        if watch is not None and self._doors_on():
            spot = nav_stuck.stuck_spot(failed, robot) or robot
            door = watch.near_stuck(spot)
            if door is not None:
                self._begin_door_wait(door, reason)
                return True
            if watch.near_stuck(spot, include_waited=True) is not None:
                return False  # stuck again at a door it has waited at: straight on
        self._excuse_me()
        return False

    def _person_near(self) -> bool:
        """Does perception see a person near, now? Not looking (detection
        off, feed silent, no reader) is no: it asks nobody it cannot see."""
        if self.people_distances is None:
            return False
        try:
            seen = self.people_distances()
        except Exception:  # noqa: BLE001 -- a courtesy never breaks the walk
            logger.exception("people reading unavailable")
            return False
        return any(d is None or d <= nav_doors.EXCUSE_ME_PERSON_M for d in seen or ())

    def _excuse_me(self) -> None:
        if self._voice is None or self._door_wait_s <= 0:
            return
        if not self._person_near():
            logger.info("nav goal %s: stuck with nobody seen near, so no \"excuse me\"", self._status.goal_id)
            return
        now = self._clock()
        if self._last_excuse_me_at is not None and now - self._last_excuse_me_at < nav_doors.EXCUSE_ME_MIN_GAP_S:
            return
        self._last_excuse_me_at = now
        self._speak("excuse_me")

    def _begin_door_wait(self, door, cause: str) -> None:
        """Hold short of `door`: disarm now; stop and cancel; ask."""
        self._supervisor.disarm()
        watch = self._door_watch
        if watch is not None:
            watch.mark_waited(door)
        now = self._clock()
        wait = nav_doors.DoorWait(now, wait_s=self._door_wait_s, reask_s=self._door_reask_s)
        since = nav_stuck_now()
        model = self._door_schema.NavDoorWait(
            door_id=door.door_id, label=door.label, since=since.isoformat(),
            give_up_by=(since + timedelta(seconds=self._door_wait_s)).isoformat(), asks=1)
        hold = _DoorHold(door=door, wait=wait, started=now, cause=cause, robot=self._robot_xy(), model=model)
        self._door = hold
        self._thanks = None
        self._doorway_answer = None
        self._status = self._status.model_copy(update={
            "state": "active", "reason": None, "door_wait": model, "updated_at": self._wall_clock()})
        logger.warning("nav goal %s: %s is shut (%s); holding and asking for it to be opened "
                       "(up to %.0f s)", self._status.goal_id, door.label, cause, self._door_wait_s)
        self._publish()
        task = asyncio.ensure_future(self._hold_at_door(hold))
        self._door_tasks.add(task)
        task.add_done_callback(self._door_tasks.discard)
        if wait.tick(now, None) == "ask":
            self._speak("door_ask", voice_lines_wait_s())
            self._door_event("asked", door)

    async def _hold_at_door(self, hold: _DoorHold) -> None:
        try:
            await self._drive.stop()
        except Exception:
            logger.exception("nav drive stop failed while holding at a door")
        if hold.cause != "nav2_aborted" and self._door is hold:
            await self._link.cancel_goal()  # never raises

    async def _check_door(self, hold: _DoorHold) -> None:
        """One look at a leg held at a door: re-ask, resume or give up."""
        holder = self._safety.control_owner
        if self._safety.estop_active or holder != self._arm_owner:
            why = "the E-Stop is latched" if self._safety.estop_active else f"control is held by {holder or 'nobody'}"
            logger.warning("nav goal %s: the wait at %s ended (%s)", self._status.goal_id, hold.door.label, why)
            await self._end_and_wait(self._gen, "canceled", "door_wait_ended", stop=True, cancel=False)
            return
        now = self._clock()
        action = hold.wait.tick(now, self._take_doorway(hold.door, hold.started))
        if action == "reask":
            hold.model = hold.model.model_copy(update={"asks": hold.wait.asks})
            self._status = self._status.model_copy(update={"door_wait": hold.model,
                                                           "updated_at": self._wall_clock()})
            self._publish()
            self._speak("door_ask", voice_lines_wait_s())
        elif action == "resume":
            self._door_resume(hold)
        elif action == "give_up":
            self._door_give_up(hold)
        else:
            self._ask_doorway(hold.door, self._robot_xy() or hold.robot)

    def _door_resume(self, hold: _DoorHold) -> None:
        """The door is open: the same goal again, under the same id."""
        self._door = None
        if self._voice is not None:
            self._voice.stop()  # the ask, if it is still playing
        now = self._clock()
        robot = self._robot_xy()
        watch = self._door_watch
        left = watch.remaining(robot) if watch is not None else None
        if left is None and robot is not None and self._goal is not None:
            left = math.hypot(self._goal.x_m - robot[0], self._goal.y_m - robot[1])
        self._thanks = _Thanks(door=hold.door, since=now, start_left=left)
        self._detector.reset(now)
        self._route_sampled_at = None
        logger.info("nav goal %s: %s is open; walking on", self._status.goal_id, hold.door.label)
        why = self._link.unavailable_reason()
        if why is None and self._safety.control_owner != self._arm_owner:
            why = f"control is held by {self._safety.control_owner or 'nobody'}"
        if why is None:
            why = self._supervisor.may_drive(self._arm_owner, gait=self._gait)
        if why is not None:
            self._end(self._gen, "refused", f"door_resume: {why}", stop=True, cancel=False)
            return
        self._gen += 1
        gen = self._gen
        if self._settled is not None:
            self._settled.set()
        settled = self._settled = asyncio.Event()
        self._accepted = False
        self._status = self._status.model_copy(update={
            "state": "active", "reason": None, "door_wait": None, "updated_at": self._wall_clock()})
        self._publish()
        task = asyncio.ensure_future(self._door_hand_over(gen, settled))
        self._door_tasks.add(task)
        task.add_done_callback(self._door_tasks.discard)

    async def _door_hand_over(self, gen: int, settled: asyncio.Event) -> None:
        if gen != self._gen:
            return  # ended (an E-Stop, a take-over) before this task first ran
        try:
            await self._hand_over(gen, self._goal, settled)
        except SdkExecutionError as exc:
            logger.warning("nav goal %s did not walk on after the door: %s",
                           self._status.goal_id if self._status else "?", exc)
            return
        if gen != self._gen or not self._accepted:
            return
        self._supervisor.arm(self._arm_owner, self._speed_cap, goal_xy=walk_end_xy(self._goal, None),
                             gait=self._gait)

    def _door_give_up(self, hold: _DoorHold) -> None:
        """Nobody opened it: the leg's usual way on (`no_progress` -> auto)."""
        self._door = None
        if self._voice is not None:
            self._voice.stop()
        logger.warning("nav goal %s: %s stayed shut for %.0f s; rerouting", self._status.goal_id,
                       hold.door.label, self._door_wait_s)
        self._door_event("gave_up", hold.door)
        self._status = self._status.model_copy(update={"door_wait": None})
        if self._stuck_schema is None:
            self._end(self._gen, "aborted", "no_progress", stop=True, cancel=False)
            return
        self._begin_stuck("no_progress", door_checked=True)

    def _watch_thanks(self) -> None:
        thanks = self._thanks
        if thanks is None or self._door is not None:
            return
        now = self._clock()
        if now - thanks.since > nav_doors.DOOR_THANKS_WINDOW_S:
            self._thanks = None
            return
        if not self._accepted:
            return
        robot = self._robot_xy()
        watch = self._door_watch
        through = watch is not None and watch.passed(robot, thanks.door)
        if not through and thanks.start_left is not None and robot is not None:
            left = watch.remaining(robot) if watch is not None else None
            if left is None and self._goal is not None:
                left = math.hypot(self._goal.x_m - robot[0], self._goal.y_m - robot[1])
            through = left is not None and thanks.start_left - left >= nav_doors.DOOR_THANKS_PROGRESS_M
        if through:
            self._thanks = None
            logger.info("nav goal %s: through %s", self._status.goal_id, thanks.door.label)
            self._speak("door_thanks", voice_lines_wait_s())
            self._door_event("through", thanks.door)

    # -- placing the robot -------------------------------------------------

    async def set_initial_pose(self, x_m: float, y_m: float, heading_deg: float) -> Optional["PlacedPose"]:
        """RESET_POSITION: seed AMCL, from the scan's match where it finds a
        clear one (NavLink.set_initial_pose). Returns what was published, or
        None when the child did not say. Refused while a goal walks -- moving
        the robot's believed position mid-walk would redirect the walk
        silently; the operator cancels first (ruling 2026-11-10)."""
        if self.active:
            raise SdkExecutionError(
                "REJECTED_NAV_GOAL_ACTIVE: a nav goal is walking -- cancel it before "
                "placing the robot, or the walk would be silently redirected"
            )
        try:
            return await self._link.set_initial_pose(x_m, y_m, math.radians(heading_deg))
        except NavLinkError as exc:
            raise SdkExecutionError(f"REJECTED_NAV_UNAVAILABLE: {exc}") from None

    def link_unavailable_reason(self) -> Optional[str]:
        """Why the relay child cannot be used, or None. No I/O."""
        return self._link.unavailable_reason()

    def stand_up_refusal(self, owner: Optional[str] = None, gait: Optional[str] = None) -> Optional[str]:
        """Why a walk that would first stand the robot up is refused now, as
        "<CODE>: <why>", or None (NavSupervisor.stand_up_refusal, after the
        relay child's own availability). `owner` is the walk's: a route leg's
        mission, or the person a tap walk takes over from. No I/O."""
        unavailable = self._link.unavailable_reason()
        if unavailable is not None:
            return f"REJECTED_NAV_UNAVAILABLE: {unavailable}"
        refusal = self._supervisor.stand_up_refusal(owner, gait)
        if refusal is not None:
            return f"REJECTED_NAV_REFUSED: {refusal}"
        return None

    async def check_localisation(self) -> "LocalisationCheck":
        """The pre-walk check (NavLink.check_localisation). Raises NavLinkError
        when it cannot run. The caller never asks while a goal walks."""
        return await self._link.check_localisation()

    async def plan_length(self, goal, start=None, timeout_s: Optional[float] = None):
        """How far it is to walk to `goal` (x, y) from `start` or the robot
        (NavLink.plan_length; battery return, 0.0.46). Raises NavLinkError
        when the relay does not answer in time."""
        kwargs = {} if timeout_s is None else {"timeout_s": timeout_s}
        return await self._link.plan_length(goal, start=start, **kwargs)

    async def static_route(self, goal, start=None) -> Optional[list]:
        """The leg's static plan to `goal` (x, y) from `start` or the robot:
        the planning grid alone, no live obstacles (route_options static, as
        the door prompts use). A list of (x, y) map points, or None when there
        is none or the relay does not answer (step_crossings, 0.0.59)."""
        robot = start if start is not None else (self._robot_xy() or self._origin)
        if robot is None:
            return None
        try:
            answer = await self._link.route_options(
                robot, (goal[0], goal[1]), block_m=0.0, inflate_m=nav_stuck.INFLATE_M,
                budget_s=nav_stuck.OPTIONS_BUDGET_S, static=True)
        except NavLinkError as exc:
            logger.info("no static plan to (%.2f, %.2f): %s", goal[0], goal[1], exc)
            return None
        if not answer.routes:
            return None
        return [tuple(p) for p in answer.routes[0].points]

    def now(self) -> float:
        """This controller's clock: the one NavLink stamps its samples with."""
        return self._clock()

    async def wait_localised(
        self,
        after: float,
        timeout_s: float,
        may_continue: Callable[[], bool],
        *,
        poll_s: float = LOCALISE_POLL_S,
        check_gap_s: float = LOCALISE_CHECK_GAP_S,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ) -> bool:
        """Wait, with no goal held, for the lidar to confirm or correct the
        robot's position after `after` (this clock): True once it has, False
        when `timeout_s` passes or `may_continue()` turns False first. See
        MISSION LEGS in the module doc. Cancel it to end it at once."""
        deadline = self._clock() + timeout_s
        still_since: Optional[float] = None
        last_check_at: Optional[float] = None
        while True:
            if not may_continue():
                return False
            source = self._localised_since(after)
            if source is not None:
                logger.info("the robot's position is confirmed again (%s, %.1f s after the refusal)",
                            source, self._clock() - after)
                return True
            now = self._clock()
            if not now < deadline:
                return False
            if not self._still(now):
                still_since = None
            else:
                if still_since is None:
                    still_since = now
                if (now - still_since >= RESUME_STILL_S and not self.active
                        and self._link.unavailable_reason() is None
                        and (last_check_at is None or now - last_check_at >= check_gap_s)):
                    try:
                        check = await self._link.check_localisation()
                    except NavLinkError as exc:
                        logger.info("position check while waiting could not run (%s); still waiting", exc)
                        check = None
                    finally:
                        last_check_at = self._clock()
                    if check is not None and check.outcome in ("ok", "reseeded"):
                        if not may_continue():
                            return False
                        logger.info("the robot's position is confirmed again (position check %s, "
                                    "%.1f s after the refusal)", check.outcome, self._clock() - after)
                        return True
                    if check is not None:
                        logger.info("position check while waiting says %s (%s); still waiting",
                                    check.outcome, check.reason)
            await sleep(poll_s)

    def _localised_since(self, after: float) -> Optional[str]:
        """What has confirmed or corrected the position since `after`, or
        None: an idle "reseeded", or any good verdict (a matched placement, a
        check that passed)."""
        idle = self._link.last_idle_relocalise
        if idle is not None and idle.captured_at > after and idle.outcome == "reseeded":
            return "idle re-localisation"
        verdict = self._link.last_localisation
        if verdict is not None and verdict.good and verdict.captured_at > after:
            return verdict.what
        return None

    # -- ending -------------------------------------------------------------

    def halt(self, state: NavGoalState, reason: str, *, cancel: bool = True) -> Optional[asyncio.Task]:
        """End the goal now, if one is active: the synchronous part happens
        before this returns (disarmed, status published), and the returned
        task stops the drive, cancels the Nav2 goal (unless `cancel=False`)
        and releases control. For stop paths that must not await before their
        own first step. With `cancel=False` the caller sends the cancel itself
        with cancel_nav2_goal() -- E-Stop does, after `emergency`."""
        return self._end(self._gen, state, reason, stop=True, cancel=cancel)

    async def wait_for_end(self, goal_id: str) -> NavGoalStatus:
        """The terminal status of goal `goal_id`, once it has one. Raises
        LookupError for a goal this controller never registered (or forgot)."""
        future = self._end_futures.get(goal_id)
        if future is None:
            raise LookupError(f"no nav goal {goal_id!r}")
        # Shielded: a waiter's own timeout must not cancel the future others
        # (and the end itself) rely on.
        return await asyncio.shield(future)

    def _resolve_end(self) -> None:
        status = self._status
        if status is None:
            return
        future = self._end_futures.get(status.goal_id)
        if future is not None and not future.done():
            future.set_result(status)

    async def cancel_nav2_goal(self) -> None:
        """Tell the relay child to cancel its goal. Never raises."""
        await self._link.cancel_goal()

    async def stop(self, state: NavGoalState, reason: str) -> None:
        """End the goal, if one is active, and wait for the drive stop and the
        cancel. Never raises."""
        tail = self.halt(state, reason)
        if tail is not None:
            await tail

    async def cancel(self) -> None:
        """NAV_CANCEL. With a goal walking: canceled ("operator"). Without
        one, the child is still told to cancel, in case it holds a goal this
        side has already let go of -- but the drive is left alone, so a cancel
        nobody needed never stops an operator's own driving. Never raises."""
        if self.active:
            await self.stop("canceled", "operator")
        elif self._link.available:
            await self._link.cancel_goal()

    async def check_once(self) -> None:
        """What a supervisor tick may be too blocked to see: the handheld
        remote going live, or the relay child gone. Either ends the goal.
        A goal waiting for its position is looked after here too."""
        if not self.active:
            return
        unavailable = self._link.unavailable_reason()
        if unavailable is not None:
            await self.stop("refused", f"nav_link: {unavailable}")
        elif self._joy.remote_active():
            # Cancelled, not paused: the person holding the remote wins, and
            # nav does not resume behind them -- nor after a re-check.
            await self.stop("refused", "joy_unusable: remote active")
        elif self._recheck is not None:
            await self._check_recheck(self._recheck)
        elif self._door is not None:
            await self._check_door(self._door)
        elif self._stuck is not None:
            await self._check_stuck(self._stuck)
        else:
            self._watch_thanks()
            if self._watch_doors():
                return
            reason = self._detect_stuck()
            if reason is not None:
                self._begin_stuck(reason)
            elif self._silent_for() > self._silent_goal_s and not self._flight_walking():
                await self.stop("aborted", "nav2_silent")

    # -- re-checking the position (RE-CHECKING THE POSITION in the module doc) --

    def _may_recheck(self, reason: str) -> bool:
        """Whether the supervisor's refusal `reason` sends the current goal to
        wait for its position rather than end."""
        return (
            self.active
            and self._recheck is None
            and self.on_resume is not None
            and self._resume_wait_s > 0
            and self._tap is not None            # a tap goal, never a mission leg
            and self._acquired is not None
            and self._accepted                   # it was walking
            and not self._resumed                # once
            and reason.startswith(WALK_CHECK_REASON_PREFIX)
        )

    def _begin_recheck(self, reason: str) -> None:
        """The supervisor has stopped the drive and cancelled the Nav2 goal;
        keep the goal (and its hold), report it still active, and wait."""
        goal, initiated_by = self._tap
        now = self._clock()
        self._recheck = _Recheck(
            goal_id=self._status.goal_id, goal=goal, initiated_by=initiated_by, reason=reason,
            hold=self._acquired, stopped_at=now, deadline=now + self._resume_wait_s,
            restarts=self._link.restarts,
        )
        self._status = self._status.model_copy(update={
            "reason": RECHECK_REASON_PREFIX + reason, "updated_at": self._wall_clock()})
        logger.warning(
            "nav goal %s stopped (%s); re-checking its position against the lidar for up to "
            "%.0f s, then resuming it once", self._status.goal_id, reason, self._resume_wait_s)
        self._publish()

    def _clear_recheck(self) -> None:
        recheck, self._recheck = self._recheck, None
        if recheck is not None and recheck.check_task is not None and not recheck.check_task.done():
            recheck.check_task.cancel()

    def _recheck_abandoned(self, recheck: _Recheck) -> Optional[str]:
        """Why a waiting goal must end now with nothing resent, or None."""
        if self._link.restarts != recheck.restarts:
            return "the nav relay restarted"
        if self._safety.estop_active:
            return "the E-Stop is latched"
        holder = self._safety.control_owner
        if holder != recheck.hold:
            return f"control is now held by {holder or 'nobody'}"
        if self._supervisor.state_stale():
            return "the robot's state is stale (robot link down?)"
        return None

    async def _check_recheck(self, recheck: _Recheck) -> None:
        """One look at a goal waiting for its position: end it, resume it, or
        (when the robot is still) ask the relay to check the position."""
        why = self._recheck_abandoned(recheck)
        if why is not None:
            logger.warning("nav goal %s: position re-check abandoned (%s); not resuming it",
                           recheck.goal_id, why)
            await self._end_and_wait(self._gen, "refused", recheck.reason, stop=True, cancel=False)
            return
        if recheck.resending:
            return  # the resend decides; a stop path still ends it
        now = self._clock()
        good = self._position_good(recheck)
        if good is not None:
            self._resume(recheck, *good)
            return
        if not now < recheck.deadline:
            logger.warning(
                "nav goal %s: the position re-check did not confirm the robot's position within "
                "%.0f s of the stop; ending it (%s)", recheck.goal_id, self._resume_wait_s, recheck.reason)
            await self._end_and_wait(self._gen, "refused", recheck.reason, stop=True, cancel=False)
            return
        self._maybe_check_position(recheck, now)

    def _position_good(self, recheck: _Recheck) -> Optional[tuple]:
        """(moved_m, turned_deg, source) when the position counts as good
        again since the stop, else None."""
        idle = self._link.last_idle_relocalise
        if idle is not None and idle.captured_at > recheck.stopped_at and idle.outcome == "reseeded":
            return idle.moved_m or 0.0, idle.turned_deg or 0.0, "idle re-localisation"
        if recheck.confirmed is not None:
            return (*recheck.confirmed, "position check")
        return None

    def _still(self, now: float) -> bool:
        """The robot's odometry says it stands still now (the idle check's rule)."""
        velocity = self._link.body_velocity(now)
        if velocity is None or not (0.0 <= velocity.age_s <= RESUME_ODOM_MAX_AGE_S):
            return False
        return (math.hypot(velocity.vx, velocity.vy) <= IDLE_STILL_V_MPS
                and abs(velocity.wz) <= IDLE_STILL_W_RADPS)

    def _maybe_check_position(self, recheck: _Recheck, now: float) -> None:
        if recheck.check_task is not None and not recheck.check_task.done():
            return
        if not self._still(now):
            recheck.still_since = None
            return
        if recheck.still_since is None:
            recheck.still_since = now
        if now - recheck.still_since < RESUME_STILL_S:
            return
        if recheck.last_check_at is not None and now - recheck.last_check_at < RESUME_CHECK_GAP_S:
            return
        recheck.last_check_at = now
        recheck.check_task = asyncio.ensure_future(self._check_position(recheck))

    async def _check_position(self, recheck: _Recheck) -> None:
        """Ask the relay whether the scan fits AMCL's pose (reseeding it when
        it clearly fits elsewhere). A good answer is kept for the next tick."""
        try:
            check = await self._link.check_localisation()
        except NavLinkError as exc:
            logger.info("nav goal %s: position re-check could not run (%s); still waiting",
                        recheck.goal_id, exc)
            return
        finally:
            recheck.last_check_at = self._clock()
        if self._recheck is not recheck:
            return
        if check.outcome in ("ok", "reseeded"):
            moved_m = turned_deg = 0.0
            if check.pose is not None and check.previous is not None:
                moved_m = math.hypot(check.pose[0] - check.previous[0], check.pose[1] - check.previous[1])
                turned_deg = math.degrees(math.remainder(check.pose[2] - check.previous[2], math.tau))
            recheck.confirmed = (moved_m, turned_deg)
        else:
            logger.info("nav goal %s: position re-check says %s (%s); still waiting",
                        recheck.goal_id, check.outcome, check.reason)

    def _resume(self, recheck: _Recheck, moved_m: float, turned_deg: float, source: str) -> None:
        """Send the waiting goal again, once, through on_resume."""
        recheck.resending = True
        self._resend_goal_id = recheck.goal_id
        if recheck.check_task is not None and not recheck.check_task.done():
            recheck.check_task.cancel()
        logger.info(
            "resuming nav goal %s after the lidar corrected the position by %.2f m / %.1f deg (%s, "
            "%.1f s after it stopped: %s)", recheck.goal_id, moved_m, turned_deg, source,
            self._clock() - recheck.stopped_at, recheck.reason)
        task = asyncio.ensure_future(self._resend(recheck))
        self._resends.add(task)
        task.add_done_callback(self._resends.discard)

    async def _resend(self, recheck: _Recheck) -> None:
        failure: Optional[str]
        try:
            failure = await self.on_resume(recheck.goal_id, recheck.goal, recheck.initiated_by)
        except Exception as exc:  # noqa: BLE001 -- a failed resend ends the goal, never the loop
            logger.exception("resending nav goal %s failed", recheck.goal_id)
            failure = f"resend failed: {exc!r}"
        finally:
            if self._resend_goal_id == recheck.goal_id:
                self._resend_goal_id = None
        if self._recheck is recheck:
            # Refused before start() took it back up: it ends as it would have.
            logger.warning("nav goal %s not resumed: %s; ending it (%s)", recheck.goal_id,
                           failure or "the resend did not start it", recheck.reason)
            self._end(self._gen, "refused", recheck.reason, stop=True, cancel=False)
        elif failure is not None:
            logger.warning("nav goal %s resumed but did not walk again: %s", recheck.goal_id, failure)

    def _silent_for(self) -> float:
        """Seconds since Nav2 last showed this accepted goal is alive: its
        acceptance or the newest /cmd_vel, whichever is later. 0 before
        acceptance -- the accept timeout governs that. send_goal cleared
        last_cmd_vel, so an older goal's sample cannot count."""
        if not self._accepted:
            return 0.0
        last = self._accepted_at
        sample = self._link.last_cmd_vel
        if sample is not None:
            last = max(last, sample.captured_at)
        return self._clock() - last

    async def run(self, stop_event: asyncio.Event) -> None:
        """check_once() every `period_s` until `stop_event`. Never raises."""
        while not stop_event.is_set():
            try:
                await self.check_once()
            except Exception:
                logger.exception("nav goal check failed")
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=self._period_s)
            except asyncio.TimeoutError:
                pass

    # -- internals -----------------------------------------------------------

    def _publish(self) -> None:
        try:
            self._on_status(self._status)
        except Exception:
            logger.exception("nav goal status listener failed")

    def _on_goal_state(self, seq: int, word: str) -> None:
        """NavLink's listener: only words about the latest goal sent reach here."""
        if not self.active:
            return
        if self._recheck is not None:
            # The goal Nav2 was walking was cancelled at the stop; its word on
            # that (normally "canceled") is not this goal's end while it waits.
            logger.debug("nav goal %d said %s while its position is re-checked; ignored", seq, word)
            return
        if self._stuck is not None:
            # The goal Nav2 was walking was cancelled when it got stuck.
            logger.debug("nav goal %d said %s while it is held stuck; ignored", seq, word)
            return
        if self._door is not None:
            # Cancelled when it was held at the door (DOOR PROMPTS).
            logger.debug("nav goal %d said %s while it is held at a door; ignored", seq, word)
            return
        gen = self._gen
        if word == "accepted":
            self._accepted = True
            self._accepted_at = self._clock()
            self._detector.reset(self._accepted_at)
            self._route_sampled_at = None
            if self._settled is not None:
                self._settled.set()
        elif word == "rejected":
            self._end(gen, "refused", "nav2_rejected", stop=True, cancel=False)
        elif not self._accepted:
            # Never trusted as an arrival: the relay says `accepted` before
            # any outcome, so this is not a walk that finished.
            logger.warning("nav goal %d said %s before accepted; ending it", seq, word)
            self._end(gen, "aborted", f"nav2_unexpected_{word}", stop=True, cancel=True)
        elif word in ("succeeded", "aborted") and self._flight_walking():
            # Nav2 gave up on the flight (its obstacle view sees the steps
            # around the tilted body), or thinks it arrived on a pose AMCL
            # cannot hold there: neither is the goal's end. Sent again at
            # the landing, where it judges afresh.
            self._nav2_dropped_on_flight = word
            logger.warning("nav goal %d: Nav2 said %s on the flight; the bridge walks on to level ground and "
                           "sends the goal again there", seq, word)
        elif word == "succeeded":
            option_id = self._route.option_id if self._route is not None else None
            if option_id == "nearest":
                # As near as it could get: not the goal.
                self._end(gen, "aborted", "reached_nearest", stop=True, cancel=False)
            elif option_id == "back":
                self._end(gen, "canceled", "returned_to_start", stop=True, cancel=False)
            else:
                self._arrived(gen)
        elif word == "aborted":
            if self._stuck_schema is not None and self._supervisor.armed:
                self._begin_stuck("nav2_aborted")
            else:
                self._end(gen, "aborted", "nav2_aborted", stop=True, cancel=False)
        elif word == "canceled":
            self._end(gen, "canceled", "nav2_canceled", stop=True, cancel=False)

    def _arrived(self, gen: int) -> None:
        """Nav2 reached the goal itself: the one place that decides a goal
        has arrived. The seam for Return home's later tag alignment (spec
        2026-11-26 Part 2): a `purpose == "return"` goal will run a docking
        phase here before it reads succeeded. Nothing for it yet."""
        self._end(gen, "succeeded", None, stop=True, cancel=False)

    def _on_refusal(self, reason: str) -> None:
        """NavSupervisor's listener: it has already stopped the drive and
        cancelled the goal, so only the status and control are left -- unless
        it is a walk-check stop of a tap goal, which waits for its position."""
        if self._may_recheck(reason):
            self._begin_recheck(reason)
            return
        self._end(self._gen, "refused", reason, stop=False, cancel=False)

    def _end(
        self, gen: int, state: NavGoalState, reason: Optional[str], *, stop: bool, cancel: bool,
    ) -> Optional[asyncio.Task]:
        if gen != self._gen or not self.active:
            return None
        self._gen += 1
        # First, before anything can be awaited: the supervisor forwards nothing more.
        self._supervisor.disarm()
        # A goal waiting for its position ends here too, and is never resent;
        # a stuck one ends here too, keeping `stuck` on its terminal status.
        self._clear_recheck()
        self._clear_stuck()
        # A door wait ends here too, and is never resumed. Its line -- any
        # door-prompt line -- stops, unless the walk simply arrived (a
        # "thank you" said on the way in plays out).
        self._clear_doors(stop_speech=state != "succeeded")
        owner = self._acquired  # only a hold this goal took itself is released
        # `door_wait` stays on the terminal status, as `stuck` does (spec
        # 4.5): it says the walk ended while it waited at that door.
        update = {"state": state, "reason": reason, "updated_at": self._wall_clock()}
        self._status = self._status.model_copy(update=update)
        if self._settled is not None:
            self._settled.set()
        logger.info("nav goal %s %s%s", self._status.goal_id, state, f" ({reason})" if reason else "")
        self._publish()
        self._resolve_end()
        task = asyncio.ensure_future(self._tail(owner, stop, cancel))
        self._tails.add(task)
        task.add_done_callback(self._tails.discard)
        return task

    async def _tail(self, owner: Optional[str], stop: bool, cancel: bool) -> None:
        """The drive first, then the goal, then control -- each attempted
        whatever the one before did. Never raises."""
        try:
            if stop:
                await self._drive.stop()
        except Exception:
            logger.exception("nav drive stop failed")
        try:
            if cancel:
                await self._link.cancel_goal()  # never raises; logs its own failure
        except Exception:
            logger.exception("nav goal cancel failed")
        # Only our own hold: an operator who has taken over keeps theirs, and
        # a goal that replaced this one keeps its own.
        if owner is not None and self._safety.control_owner == owner:
            self._safety.release_control()

    async def _end_and_wait(self, gen: int, state: NavGoalState, reason: str, *, stop: bool, cancel: bool) -> None:
        tail = self._end(gen, state, reason, stop=stop, cancel=cancel)
        if tail is not None:
            await tail

    async def _drain_tails(self) -> None:
        # Only the tails still running. A finished tail stays in the set until
        # its done-callback runs on the next loop pass, and awaiting gather()
        # over finished tasks does not yield (CPython 3.13): looping on the set
        # itself spun the event loop forever in that window -- the whole
        # bridge, E-Stop included. Found 2026-11-11 by a leg started right
        # after a halt.
        while True:
            running = [tail for tail in self._tails if not tail.done()]
            if not running:
                return
            await asyncio.gather(*running, return_exceptions=True)
