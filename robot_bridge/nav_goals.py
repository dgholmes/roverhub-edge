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
supervisor would refuse (`may_drive()`: E-Stop, an operator holding control,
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
from typing import TYPE_CHECKING, Awaitable, Callable, Optional

from clock import utc_now
from dobot_adapter import SdkExecutionError
from joy_mapping import JOY_HZ
from nav_link import NavLinkError
from nav_relay_process import IDLE_STILL_V_MPS, IDLE_STILL_W_RADPS
from safety_manager import NAV_OWNER_PREFIX
from shared.schemas.commands import NavGotoParams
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

StatusListener = Callable[[NavGoalStatus], None]
StartCheck = Callable[[], Optional[str]]
# on_resume: (goal_id, goal, initiated_by) -> None once the goal walks again,
# else why it did not (CommandSender.resend_nav_goal).
ResendGoal = Callable[[str, NavGotoParams, Optional[str]], Awaitable[Optional[str]]]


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


def _utc_now_iso() -> str:
    return utc_now().isoformat()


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
    ) -> None:
        self._clock = clock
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
        """A goal is walking (or waiting for Nav2 to accept it)."""
        return self._status is not None and self._status.state == "active"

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
        initiated_by: Optional[str] = None,
    ) -> None:
        """NAV_GOTO: returns once Nav2 has accepted the goal. Raises
        SdkExecutionError("<CODE>: <why>") if it is refused or ends first.
        `goal` has been validated (and its map checked) by the caller;
        `may_start` is the caller's own last-moment check, run with the rest.

        `owner` (a mission leg): the goal runs under that hold, which must be
        the current one, and no hold is taken or released. `speed_cap` caps
        the linear speed forwarded, in m/s (the supervisor scales the turn
        rate with it). `initiated_by`: who sent a tap goal, kept so the goal
        can be sent again as them after a position re-check.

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
        refusal = self._supervisor.may_drive(owner)
        if refusal is not None:
            raise SdkExecutionError(f"REJECTED_NAV_REFUSED: {refusal}")

        if resuming:
            # The same goal walks again: its wait is over, and it was never
            # reported ended. Resumed once, never again.
            self._clear_recheck()
            self._resumed = True
        elif self.active:
            # Replacing a goal. Until Nav2 accepts the new one, its /cmd_vel
            # still steers toward the old goal: stop forwarding it now. The
            # old goal is told it was superseded; the new one's `active`,
            # published below, is what stays on the wire.
            self._clear_recheck()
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
        self._status = NavGoalStatus(
            goal_id=goal_id, x_m=goal.x_m, y_m=goal.y_m, yaw_rad=goal.yaw_rad,
            map_id=goal.map_id, state="active", updated_at=self._wall_clock(),
        )
        kept = self._end_futures.get(goal_id)
        if kept is None or kept.done():
            self._end_futures[goal_id] = asyncio.get_running_loop().create_future()
        while len(self._end_futures) > _KEPT_END_FUTURES:
            self._end_futures.popitem(last=False)
        if owner is None:
            self._owner = self._acquired = NAV_OWNER_PREFIX + goal_id
            self._safety.acquire_control(self._acquired)
            self._tap = (goal, initiated_by)
        else:
            self._owner, self._acquired = owner, None
            self._tap = None
        self._publish()
        try:
            await self._hand_over(gen, goal, settled)
        except asyncio.CancelledError:
            # The command's own budget ran out, or the bridge is stopping: a
            # goal registered but never armed must not hold control, or sit in
            # Nav2, with nobody waiting on it.
            self._end(gen, "refused", "nav_start_cancelled", stop=True, cancel=True)
            raise
        # No await between this check and arming: a stop cannot slip in.
        if gen != self._gen or not self._accepted:
            raise SdkExecutionError(self._why_not_started(goal_id))
        self._supervisor.arm(owner, speed_cap)

    async def _hand_over(self, gen: int, goal: NavGotoParams, settled: asyncio.Event) -> None:
        """Send the goal and wait for Nav2 to accept it, or for it to end."""
        try:
            await self._link.send_goal(goal.x_m, goal.y_m, goal.yaw_rad)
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

    async def check_localisation(self) -> "LocalisationCheck":
        """The pre-walk check (NavLink.check_localisation). Raises NavLinkError
        when it cannot run. The caller never asks while a goal walks."""
        return await self._link.check_localisation()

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
        elif self._silent_for() > self._silent_goal_s:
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
        gen = self._gen
        if word == "accepted":
            self._accepted = True
            self._accepted_at = self._clock()
            if self._settled is not None:
                self._settled.set()
        elif word == "rejected":
            self._end(gen, "refused", "nav2_rejected", stop=True, cancel=False)
        elif not self._accepted:
            # Never trusted as an arrival: the relay says `accepted` before
            # any outcome, so this is not a walk that finished.
            logger.warning("nav goal %d said %s before accepted; ending it", seq, word)
            self._end(gen, "aborted", f"nav2_unexpected_{word}", stop=True, cancel=True)
        elif word == "succeeded":
            self._end(gen, "succeeded", None, stop=True, cancel=False)
        elif word == "aborted":
            self._end(gen, "aborted", "nav2_aborted", stop=True, cancel=False)
        elif word == "canceled":
            self._end(gen, "canceled", "nav2_canceled", stop=True, cancel=False)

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
        # A goal waiting for its position ends here too, and is never resent.
        self._clear_recheck()
        owner = self._acquired  # only a hold this goal took itself is released
        self._status = self._status.model_copy(
            update={"state": state, "reason": reason, "updated_at": self._wall_clock()})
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
