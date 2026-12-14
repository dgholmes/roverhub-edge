"""Walking a staircase with ordinary Nav2 goals (STAIRS_MODE=nav2, 2026-12-11).

WHY. On 2026-12-11 the stairs controller (stairs_controller.py, its own gRPC
velocity stream) never moved the legs on rover-jetson, whose drive channel is
/joy (DRIVE_CHANNEL=joy). Nav2 walks fine there, and the robot had walked down
the same stairs the day before with one go-to-point. The operator's call: walk
the stairs the way mission legs walk, with Nav2 goals. The controller is still
here as STAIRS_MODE=controller.

WHAT IT DOES. The plan's staircase path (stairs_step.StairsPlan.path: flights
and landings in travel order, in the LOWER floor's frame) becomes a list of
goals ON THE CENTRE LINE, walked one at a time, each through the mission's own
leg path (BridgeExecutorHost._walk_leg: NAV_GOTO through the sender's gate, map
and zone checks, the supervisor, the leg's time cap and arrival tolerance):

  * STEP_OFF_M before the first flight's start (level ground at the foot, or
    at the top going down), facing along the flight -- lines the robot up on
    the centre line with every foot still on level ground. With an aligner,
    at the standoff the line-up will aim for (0.55 m, or 0.43-0.90 m when
    0.55 does not fit: StairsAligner.entry_standoff), so Nav2 is never sent
    to a pose the body does not fit in;
  * every GOAL_SPACING_M (about 1 m) along each flight, the last at its end,
    each facing along the flight, so it walks straight and stays centred;
  * on each landing, STEP_OFF_M straight on past the flight it came off, then
    STEP_OFF_M in front of the next flight facing it, so every turn happens
    with the whole body on the landing (a short straight landing: its middle).
    WALK-ON (2026-12-12): onto a TURNING landing the step-off goal is sized to
    the landing's free depth (stairs_alignment.landing_walk_on: the map's
    landing cut by the planning grid) -- 0.68 m past the edge, so Nav2
    stopping its 0.25 m tolerance short still leaves the hind feet off, never
    past free depth - 0.53 m; the drive tops up to 0.43 m and makes any
    extension; level not seen by the limit: hold standing. A window that
    ends before the hind-clear minimum or before where level is confirmed
    (STAIRS_LEVEL_AT_M) is refused at the entry, the same rule as every mode
    (stairs_alignment.walk_on_problem, 2026-12-12). With an aligner
    the second goal (the line-up point) is not walked: the line-up plans from
    where the robot stands;
  * STAIRS_CLEAR_TOP_M past the last flight's end along it, on level ground,
    and never less than STEP_OFF_M.

  Why off the edges (2026-12-12): the first version put the align goal ON the
  first riser and the landing goal ON the next flight's first riser, so the
  robot turned with its feet on the stairs; and on PICT's 2F-3F map the
  landing goal sat 0.11 m from the wall's end, inside the robot's footprint
  (Nav2 refuses such a goal), so flight 2 could never start.

Every goal is built from the plan's own segment endpoints: none can be off the
centre line. Every one is checked against the zone gate (and the line between
them sampled every ZONE_STEP_M) before the first is sent, so a staircase under
a stairs or no-go zone is refused at the entry, never at the first riser.

FLOORS. Going up, Nav2 stays on the lower floor's map for the whole walk (the
flights lie in its grid); on level ground past the top the active floor is
switched to the upper floor through the same internal SET_FLOOR path the
controller uses (floor_switch.FloorSwitcher.switch_floor, internal=True, with
the robot's own pose as `source_pose`), then one last goal walks to the
staircase's exit_pose, which is in the upper floor's frame. Going down the
flights are in the LOWER floor's grid too, so the floor is switched to the
lower floor FIRST, standing on level ground at the top, and the descent is
walked on the lower floor's map. A failed switch fails the step before
anything moves down (unverified on hardware: the 3-D confirmation of the lower
floor from the top of the stairs).

GOALS. Each must end succeeded within GOAL_TOLERANCE_M (or end stalled within
it: a heading goal never "settles" in the leg path). Anything else fails the
step with the goal and its reason. A stop other than an E-Stop on a flight
(Stop mission, a take-over, the battery, an E-Stop on level ground) cancels
the active goal through the sender's own stop path, as it does a leg; this
ends with StairsStopped: "entry" before the robot left the entry, else
"flight" or "landing" by where the goal was taking it -- both end the run
rather than redo a step whose entry the robot has left. Nothing here ever
lies or sits the robot down on a flight (the adapter's state guard is this
walk's `state_refusal`: only `balance_stand` and `walk` while on one).

NEVER CUT ON A FLIGHT (spec 2026-12-12 section 1; the fall of 2026-12-11).
The walk is attached to the sender (command_sender.attach_stairs) with the
controller's protocol. An E-Stop while the robot is on a flight is latched at
once but DEFERRED: the active goal is not halted, its drive not stopped and
its Nav2 goal not cancelled; the robot walks straight on to the next level
ground (the step-off goal, level confirmed), and only there is the goal
stopped and `emergency` sent -- if the latch is still set (a Release meanwhile
owes nothing). The goals of that finish pass the latch through ONE narrow
exemption: SafetyManager.begin_stairs_finish(owner) /
admit_stairs_finish_goal(command_id) -- exactly the admitted NAV_GOTO, from the
run's owner, under the latch, and the supervisor keeps driving a goal armed
under that owner (stairs_finish_drives). Cleared at level ground, by any
hold, by Release E-Stop, when the walk ends, and never restored after a
restart. A SECOND E-Stop stops the walk there and HOLDS it standing
(`balance_stand`), motors on; so does a finish past its deadline, a finish
goal that fails, stuck, the flight watchdog, and no level ground after the
extensions. A hold calls for help until someone takes control or stops the
run (STOP_MISSION is approved under the latch: the console's way out).

LEVEL GROUND (spec 2026-12-12 section 3; stairs_level). The baseline is taken
standing at the entry before anything moves (none: refused). The first goal
off a flight (the step-off) counts only if level was seen -- two-sided:
after FLIGHT_MIN_S on the flight and a deep pitch excursion -- while walking
it; else it walks on straight in EXTEND_STEP_M steps up to EXTEND_MAX_M (each
placed NAV2_XY_TOLERANCE_M beyond the step from where it stands, and only if
the zones allow it), else holds on the flight. Turns, line-ups and the floor
switch come only after. No attitude source wired: arrival counts, as before.

FLIGHT LOCK. While a goal is on a flight the supervisor's flight_lock is set:
forward only, no sideways step, no turnaround, the yaw rate capped at
STAIRS_FLIGHT_YAW_RATE_MAX and no yaw further off the flight's heading than
nav_supervisor.FLIGHT_HEADING_MAX_DEG. Turns happen on level ground only.

LIVE OBSTACLES OFF (2026-12-11). Facing up a flight the risers sit 0.15-0.9 m
above the floor 0.2-1 m ahead: the costmaps' live layers mark them lethal and
Nav2 refuses the goal or stops at the foot, and the collision monitor slows to
a stop at the first riser. So before the first goal the live obstacle layers
of both costmaps are switched off and the collision monitor bypassed
(`link.stairs_obstacles(False)`, nav_relay_process STAIRS OBSTACLES), then
both costmaps are cleared; ALWAYS switched back on and cleared again when the
walk ends, however it ends (and before the exit goal on the upper floor, which
is level ground). If they cannot be switched off, nothing moves. The static
planning grid is the backend's to open over the staircase.

HELD THROUGHOUT. Dobot's own obstacle avoidance stays OFF for the whole walk
(`pin_avoidance`: nav_avoidance.AvoidanceHold.pin -- the supervisor's per-goal
on_walk(False) would otherwise turn it back on between goals, and with it on
the robot refuses to step towards a riser). A goal that gets stuck stops
rather than taking a detour route off the centre line (`nav.stuck_policy_override`).

TOP OF THE STAIRS (2026-12-12). A deferred E-Stop that finishes past the
last flight going up cuts there and THEN switches the floor, as the
controller does (the swap moves nothing; its failure is in the stop's reason,
never a hold). STAIRS_CLEAR_TOP_M never removes the step-off past the top: the
clear goal is at least STEP_OFF_M, because it is the level gate before the
switch. An ordinary goal failure on a flight with no stop pending holds the
robot standing there and calls for help (it no longer just fails the step).

LINE-UP (2026-12-12, stairs_alignment): with an aligner, the robot is lined
up with each flight on level ground before it (after the align goal, after
each landing's line-up goal; going down, at the top BEFORE the floor switch,
in the upper floor's frame, and the align goal is then skipped). Nav2 brings
the robot to the line-up point; Nav2's goal checker ends a goal within 0.35
rad of its yaw (nav2_quad.yaml), so the line-up's turns and short straights
go through the bridge's own drive channel (`mover`: the stairs controller's
run_primitives over /joy or gRPC -- turn in place, straight, no crab) and the
loop's re-check on the localised pose decides; only a straight longer than
MOVER_STRAIGHT_MAX_M is a Nav2 goal. Without a mover every move is a Nav2
goal, and a 3 deg line-up then refuses. A landing too small to line up on
refuses at the entry.

HYBRID (stairs_hybrid.py) subclasses this walk: `_walk_flight_segment`,
`_level_goal_fallback` and `_execute_alignment` are its seams.

WHAT IT DOES NOT DO: it never cuts the motors on a flight (nothing does). On
its own it does not persist where it is across a bridge restart (the hybrid
and the controller do). The height cue (stairs_level.HEIGHT_TOL_M) is not
fed: the 3-D localiser's z does not reach the bridge. Stuck guard, watchdog
and extensions are unverified on hardware.

Imports nothing from shared.schemas directly (the host builds the NavStep);
StopDecision comes from stairs_controller.
"""
from __future__ import annotations

import asyncio
import dataclasses
import inspect
import logging
import math
import time
import uuid
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Dict, List, Optional, Tuple

import stairs_level
from stairs_alignment import (DETECT_DOWN_FROM_M, LEVEL_AT_M, AlignmentRefused, AlignmentStopped, LineUpBlocked, WalkOn,
                               carry_polygon, carry_prior, descent_anchor, landing_far_side, landing_fit_problem,
                               landing_space,
                               plan_flights, plan_masks, reanchor_descent, walk_on_problem, walk_on_windows)
from stairs_controller import STAIRS_GAIT, StopDecision
from stairs_level import LevelWatch, NoLevelBaseline, fresh_odometry, level_baseline
from stairs_step import (ENTRY_TOLERANCE_M, STAIRS_NOT_SUPPORTED_BY_SDK, StairsLandingStop, StairsPlan,
                         StairsResume, StairsStopped)

logger = logging.getLogger("robot_bridge.stairs_nav2")

# About every metre along a flight (operator, 2026-12-11).
GOAL_SPACING_M = 1.0
# Turn points sit this far off a flight's end (its first or last riser): the
# body is 0.76 x 0.37 m, so turning in place sweeps 0.42 m round its centre.
STEP_OFF_M = 0.55
# Past the last flight: at least the same, on level ground. STAIRS_CLEAR_TOP_M
# (0.4 m, the operator's) is the controller's walk-on from where the pitch
# reads level, the hind legs already near the top; here the distance runs
# from the top riser's edge, so it never goes below STEP_OFF_M.
CLEAR_M = STEP_OFF_M
# A goal counts as reached within this of its point (NavStep's own minimum).
GOAL_TOLERANCE_M = 0.3
# Each goal's time cap: at least this, or 3x its length at the stairs speed + 10 s.
GOAL_MIN_S = 30.0
# The zone pre-check samples the walked line this often.
ZONE_STEP_M = 0.25
# A walk that ended on a flight keeps the robot "on the flight" (nothing may
# lie it down) until its live position is this far from every flight's centre
# line, or past either end.
LEFT_ON_FLIGHT_M = 1.0
# Left held on a flight with no level ground seen: off it once the pitch reads
# level, held LEVEL_HOLD_S, while moving this far (the controller's rule).
LEFT_MOVED_M = 0.5
# A failed switch of the obstacle layers back on is tried this many times.
RESTORE_TRIES = 2
# Ends a goal that stalled, if the robot stands within GOAL_TOLERANCE_M.
STALL_REASONS = frozenset({"leg_timeout", "nav2_aborted", "no_progress", "no_route", "reached_nearest"})

# --- safety on a flight (spec 2026-12-12 sections 1 and 3) -------------------------
# Not level after the step-off goal: walk on straight in steps this long, up
# to EXTEND_MAX_M in all, each only if the zones allow it; still not level:
# hold standing on the flight.
EXTEND_STEP_M = 0.15
EXTEND_MAX_M = 0.3
# Nav2's own goal checker ends a goal within this (nav_stack/config/nav2_quad.yaml
# xy_goal_tolerance): an extension goal is placed this much beyond the step
# from where the robot stands, so it really walks the step.
NAV2_XY_TOLERANCE_M = 0.25
# A line-up straight up to this long goes through the mover (the drive
# channel); a longer one is a Nav2 goal (LINE-UP). On a landing every move
# goes through the mover.
MOVER_STRAIGHT_MAX_M = 0.5
# Stepping off onto a turning landing short of the hind-clear minimum, the
# drive walks on to it plus this.
TOP_UP_MARGIN_M = 0.02
# A step-off goal reaches this far past itself looking for level: Nav2 may
# stop its tolerance short, then the extension walks EXTEND_MAX_M.
LEVEL_REACH_M = EXTEND_MAX_M - NAV2_XY_TOLERANCE_M
# The level sampler's tick.
TICK_S = 0.1
# A deferred E-Stop's finish to level ground: the remaining distance at the
# stairs speed x this + this, from the press.
DEADLINE_FACTOR = 2.0
DEADLINE_MARGIN_S = 5.0
DEFAULT_SPEED_MPS = 0.2
# Stuck on a flight: under STUCK_M travelled in STUCK_S -> stop and hold.
# Judged only once a goal has walked STUCK_GRACE_S (Nav2 ramps up).
STUCK_S = 1.2
STUCK_M = 0.05
STUCK_GRACE_S = 2.0
# A hold calls for help this often until someone takes over or stops the run.
HELP_EVERY_S = 30.0
HELP_LINE = "stairs_help"
HOLD_STATE = "balance_stand"
ESTOP_STATE = "emergency"
# Only the stand and RL (0.0.50): every flight is walked in RL, and a gait is
# never switched on the stairs (operator, 2026-12-14) -- not to walk, not by a
# take-over. An operator on a flight drives in RL.
STATES_ALLOWED_ON_FLIGHT = frozenset({HOLD_STATE, "rl"})
HELD_REASON = "estop_hold: E-Stop pressed again on the flight -- stopped, holding standing, motors on"
RELEASES_HOLD = ("take_control", "stop_mission")
FLIGHT_YAW_RATE_MAX = 0.15
# StairsState.phase (shared/schemas/robot_state.py) for each of this walk's phases.
_PHASE_OUT = {"entering": "entering", "align": "entering", "flight": "flight", "landing": "landing",
              "switching floor": "exiting", "clear": "exiting", "exit": "exiting", "done": "exiting"}


def _already_nearer_than(here, prior, look: Optional[float]) -> Optional[float]:
    """How far before `prior`'s edge the robot at `here` (x, y, yaw) stands,
    when it is in front of the flight (within its width plus 0.3 m of the
    centre line) and nearer than `look`; else None (no look, no pose, past
    the edge, off to the side or farther out)."""
    if look is None or here is None:
        return None
    heading = prior.face_heading
    dx, dy = prior.edge_xy[0] - here[0], prior.edge_xy[1] - here[1]
    along = dx * math.cos(heading) + dy * math.sin(heading)
    lateral = abs(-dx * math.sin(heading) + dy * math.cos(heading))
    half = 0.5 * float(getattr(prior, "width_m", 1.0) or 1.0) + 0.3
    if 0.0 < along < look and lateral <= half:
        return along
    return None


class _Hold(Exception):
    """Stop walking HERE, on the flight, and hold standing (never cut)."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


@dataclass(frozen=True)
class StairsGoal:
    """One goal of the walk, in the frame of floor `floor` (None: the active one)."""

    x: float
    y: float
    yaw: float
    floor: Optional[int]
    label: str
    # "align" (the first flight's start), "flight", "landing", "clear" (past
    # the last flight, level), "exit" (exit_pose on the upper floor).
    kind: str
    tolerance_m: float = GOAL_TOLERANCE_M
    max_s: float = GOAL_MIN_S
    max_speed_mps: Optional[float] = None
    # The plan segment (travel order) the goal belongs to; -1: not known.
    segment: int = -1
    # The NAV_GOTO's command id, when the walk must know it in advance: a goal
    # sent under a deferred E-Stop's finish (SafetyManager.admit_stairs_finish_goal).
    command_id: Optional[str] = None
    # The gait the goal is walked in (0.0.50): STAIRS_GAIT (rl), the same on
    # every goal of a staircase (_with_gait), so nothing switches between them.
    # None: walk (the host's _stairs_walk never lets a stairs goal take the
    # run's level gait).
    gait: Optional[str] = None


WalkFn = Callable[[StairsGoal], Awaitable[Any]]  # -> LegResult (outcome, reason, position)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _segments(plan: StairsPlan) -> List[Tuple[str, Tuple[float, float], Tuple[float, float]]]:
    """(kind, start_xy, end_xy) in travel order; a zone's single flight becomes one."""
    if plan.path:
        return [(str(kind), (float(s[0]), float(s[1])), (float(e[0]), float(e[1]))) for kind, s, e in plan.path]
    sx, sy = plan.entry_xy
    return [("flight", (sx, sy), (sx + plan.length_m * math.cos(plan.heading_rad),
                                  sy + plan.length_m * math.sin(plan.heading_rad)))]


def _heading(start, end) -> float:
    return math.atan2(end[1] - start[1], end[0] - start[0])


def centreline_goals(plan: StairsPlan, spacing_m: float = GOAL_SPACING_M, clear_m: float = CLEAR_M,
                     floor: Optional[int] = None, step_off_m: float = STEP_OFF_M,
                     step_off_for: Optional[Dict[int, float]] = None,
                     align_off_m: Optional[float] = None) -> List[StairsGoal]:
    """The walk's goals on the staircase's centre line, in travel order, in
    the frame of the plan's path (the lower floor's, for a staircase). See the
    module docstring. `step_off_for`: {landing segment index: how far past
    the flight the step-off goal goes} (WALK-ON; default `step_off_m`).
    `align_off_m`: the align goal's distance before the first flight (the
    line-up's chosen standoff; default `step_off_m`).
    Raises ValueError on a plan with no flight or a degenerate segment."""
    segs = _segments(plan)
    if not any(kind == "flight" for kind, _s, _e in segs):
        raise ValueError("the staircase has no flight")
    if not (spacing_m > 0):
        raise ValueError("goal spacing must be positive")
    goals: List[StairsGoal] = []
    flights = [i for i, (kind, _s, _e) in enumerate(segs) if kind == "flight"]
    first, last = flights[0], flights[-1]

    def off(point, heading, d):
        return point[0] + d * math.cos(heading), point[1] + d * math.sin(heading)

    for i, (kind, s, e) in enumerate(segs):
        run = math.hypot(e[0] - s[0], e[1] - s[1])
        if not math.isfinite(run) or run < 1e-3:
            raise ValueError(f"segment {i + 1} ({kind}) has no length")
        h = _heading(s, e)
        if kind == "flight":
            n_flight = flights.index(i) + 1
            if i == first and (not segs[:i]):
                ax, ay = off(s, h, -(step_off_m if align_off_m is None else align_off_m))
                goals.append(StairsGoal(ax, ay, h, floor, f"Stairs: line up on flight {n_flight}", "align",
                                        segment=i))
            n = max(1, math.ceil(run / spacing_m - 1e-9))
            for k in range(1, n + 1):
                f = k / n
                goals.append(StairsGoal(s[0] + (e[0] - s[0]) * f, s[1] + (e[1] - s[1]) * f, h, floor,
                                        f"Stairs: flight {n_flight}, {k}/{n}", "flight", segment=i))
        else:
            before = segs[i - 1] if i > 0 and segs[i - 1][0] == "flight" else None
            nxt_i = next((j for j in range(i + 1, len(segs)) if segs[j][0] == "flight"), None)
            nxt = segs[nxt_i] if nxt_i is not None else None
            if nxt is None:
                goals.append(StairsGoal(e[0], e[1], h, floor, f"Stairs: landing {i + 1}", "landing", segment=i))
                continue
            h_next = _heading(nxt[1], nxt[2])
            n_next = flights.index(nxt_i) + 1
            line_up = off(nxt[1], h_next, -step_off_m)
            if before is None:
                goals.append(StairsGoal(line_up[0], line_up[1], h_next, floor,
                                        f"Stairs: line up on flight {n_next}", "landing", segment=i))
                continue
            h_before = _heading(before[1], before[2])
            step_off = off(s, h_before, (step_off_for or {}).get(i, step_off_m))
            ahead = ((line_up[0] - step_off[0]) * math.cos(h_before)
                     + (line_up[1] - step_off[1]) * math.sin(h_before))
            straight = abs(_wrap(h_next - h_before)) < math.radians(45.0)
            if straight and ahead <= 0.0:
                # A landing too short to stand on whole: walk through its middle.
                goals.append(StairsGoal((s[0] + e[0]) / 2, (s[1] + e[1]) / 2, h_next, floor,
                                        f"Stairs: landing {i + 1}", "landing", segment=i))
                continue
            goals.append(StairsGoal(step_off[0], step_off[1], h_before, floor,
                                    f"Stairs: onto landing {i + 1}", "landing", segment=i))
            goals.append(StairsGoal(line_up[0], line_up[1], h_next, floor,
                                    f"Stairs: line up on flight {n_next}", "landing", segment=i))
    _kind, ls, le = segs[last]
    h = _heading(ls, le)
    if last == len(segs) - 1 and clear_m > 0:
        goals.append(StairsGoal(le[0] + clear_m * math.cos(h), le[1] + clear_m * math.sin(h), h, floor,
                                "Stairs: off the last flight", "clear", segment=last))
    return goals


def _carry(pose: Tuple[float, float, float], src: Tuple[float, float, float],
           dst: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """`pose`'s offset from anchor `src`, re-applied at anchor `dst` (another frame)."""
    dx, dy = pose[0] - src[0], pose[1] - src[1]
    c, s = math.cos(-src[2]), math.sin(-src[2])
    fx, fy = c * dx - s * dy, s * dx + c * dy
    c2, s2 = math.cos(dst[2]), math.sin(dst[2])
    return (dst[0] + c2 * fx - s2 * fy, dst[1] + s2 * fx + c2 * fy, _wrap(dst[2] + _wrap(pose[2] - src[2])))


class Nav2StairsTraversal:
    """stairs_step.StairsTraversal over Nav2 goals (module docstring).

    `walk` is bound per attempt by the host (run_stairs passes it, with
    `may_continue`), because a goal must be sent as the run's owner."""

    wants_walk = True

    def __init__(
        self,
        *,
        position: Callable[[], Any],
        switch_floor: Optional[Callable[..., Any]] = None,
        active_floor: Optional[Callable[[], Optional[int]]] = None,
        zone_check: Optional[Callable[..., Optional[str]]] = None,
        pin_avoidance: Optional[Callable[[bool], None]] = None,
        nav: Any = None,
        link: Any = None,
        enabled: bool = True,
        spacing_m: float = GOAL_SPACING_M,
        clear_m: float = CLEAR_M,
        speed_mps: Optional[float] = None,
        safety: Any = None,
        odometry: Optional[Callable[[], Any]] = None,
        set_state: Optional[Callable[[str], Awaitable[Any]]] = None,
        voice: Any = None,
        publish: Optional[Callable[[], None]] = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], Awaitable[Any]] = asyncio.sleep,
        level_pitch_deg: float = stairs_level.LEVEL_PITCH_DEG,
        level_hold_s: float = stairs_level.LEVEL_HOLD_S,
        flight_yaw_rate_max: float = FLIGHT_YAW_RATE_MAX,
        aligner: Any = None,
        persist: Optional[Callable[[Optional[dict]], None]] = None,
        mover: Any = None,
        level_at_m: float = LEVEL_AT_M,
    ) -> None:
        self._position = position
        # Where level is confirmed coming off a flight (STAIRS_LEVEL_AT_M):
        # the entry rule for turning landings every mode shares.
        self.level_at_m = level_at_m
        # stairs_alignment.StairsAligner (2026-12-12): line up with every
        # flight before stepping on it. None: the goals' own line-up only.
        self.aligner = aligner
        # Level-ground primitives through the bridge's drive channel (an
        # object with the stairs controller's `run_primitives`): the line-up's
        # turns and short straights, which Nav2's 0.35 rad yaw tolerance
        # cannot make (LINE-UP). None: Nav2 goals only.
        self.mover = mover
        # MISSION GAIT CONTROL (0.0.50): every staircase is walked in
        # STAIRS_GAIT (rl); the level gait to leave it in, and the run's live
        # level wish read at the exit (the mission host sets it).
        self._level_gait: Optional[str] = None
        self.pending_level_gait: Callable[[], Optional[str]] = lambda: None
        # Where the walk is, for a restart (the hybrid's; plain nav2: None).
        self._persist = persist
        self._switch_floor = switch_floor
        self._active_floor = active_floor
        self._zone_check = zone_check
        self._pin_avoidance = pin_avoidance
        self._nav = nav
        # NavLink: stairs_obstacles(on) and clear_costmaps(), each None or why not.
        self._link = link
        self._obstacles_off = False
        self._obstacles_tried = False
        self.enabled = enabled
        self.spacing_m = spacing_m
        # Never below STEP_OFF_M, 0 included (2026-12-12): the clear goal IS
        # the level gate at the top -- without it the floor switch (or the
        # end of a descent) would follow the last flight goal on the risers.
        # And far enough that Nav2 stopping its tolerance short, then the
        # extension (EXTEND_MAX_M), still reaches where level is confirmed
        # (STAIRS_LEVEL_AT_M, 2026-12-12): a goal at 0.55 m reaches 0.60 m,
        # and the simulator held standing at the top of every staircase from
        # STAIRS_LEVEL_AT_M 0.65 up.
        self.clear_m = max(clear_m, STEP_OFF_M, level_at_m - LEVEL_REACH_M)
        self.speed_mps = speed_mps
        self._engaged = False
        self._keep_persisted = False
        self._on_flight = False
        # Flights (start, end) of a walk that ENDED with the robot on one.
        self._left_flights: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        self._left_unlevel: Optional[LevelWatch] = None
        self.phase: Optional[str] = None
        # Safety on a flight (spec 2026-12-12; module docstring). `safety`:
        # SafetyManager (the latch, the run's hold, the finish exemption).
        # `odometry`: stairs_level.Odometry readings for the level check (None:
        # level check off -- arrival at the step-off goal counts, as before).
        # `set_state`: adapter.set_state, for the hold's stand and the
        # deferred E-Stop's `emergency` on level ground.
        self._safety = safety
        self._odometry = odometry
        self._set_state = set_state
        self._voice = voice
        self._publish = publish
        self._clock = clock
        self._sleep = sleep
        self.level_pitch_deg = level_pitch_deg
        self.level_hold_s = level_hold_s
        self.flight_yaw_rate_max = flight_yaw_rate_max
        self._reset_stop_state()

    def _reset_stop_state(self) -> None:
        self._windows: Dict[int, WalkOn] = {}
        self._align_landing = False
        self._owner: Optional[str] = None
        self._plan: Optional[StairsPlan] = None
        self._goal: Optional[StairsGoal] = None
        self._goal_count = 0
        self._baseline_deg: Optional[float] = None
        self._deferred_estop = False
        self._finish_deadline: Optional[float] = None
        self._finish_from: Optional[Tuple[List[StairsGoal], int]] = None
        self._held_by_estop = False
        self._flight_deadline: Optional[float] = None
        self._holding: Optional[str] = None
        self._released: Optional[str] = None
        self._release_pending: Optional[str] = None
        self._stop_why: Optional[str] = None
        self._own_target: Optional[str] = None
        self.finishing_reason: Optional[str] = None
        # StairsState.fallbacks / .alignment (2026-12-12): what the walk fell
        # back to (hybrid) and the last line-up with a flight.
        self.fallbacks: List[str] = []
        self._mover_failed = False
        self.alignment_note: Optional[str] = None
        self._aligned: Optional[Tuple[Any, Any]] = None
        self._wake: Optional[asyncio.Event] = None
        self._settled: Optional[asyncio.Event] = None
        self._hold_started: Optional[asyncio.Event] = None

    # --- the sender's protocol (command_sender.attach_stairs) --------------------
    #
    # The same calls the stairs controller answers: E-Stop, take-overs and
    # every stop ask this first while a staircase is walked.

    def request_stop(self, trigger: str) -> StopDecision:
        """Synchronous. An E-Stop with the robot on a flight is DEFERRED: the
        walk goes on straight to the next level ground (the active goal is
        not halted, the remaining goals of the flight pass the latch through
        SafetyManager.begin_stairs_finish), and `emergency` is sent there.
        Every other trigger is not deferred (the sender stops the goal as it
        does a leg; the robot stands where it is -- nothing lies it down on a
        flight). A hold on the flight is released by a take-over or a stop."""
        if not self._engaged:
            if trigger == "estop" and self.left_on_flight:
                return StopDecision(True, None, holding=True)
            return StopDecision(False)
        if trigger in RELEASES_HOLD and self._release_pending is None:
            self._release_pending = trigger
        if self._holding is not None:
            if trigger in RELEASES_HOLD and self._released is None:
                self._released = trigger
                self._wake_up()
            if trigger == "estop":
                return StopDecision(True, None, holding=True)
            return StopDecision(False)
        if trigger == "estop" and self._on_flight:
            if not self._deferred_estop:
                self._deferred_estop = True
                self.finishing_reason = "estop"
                self._finish_deadline = self._clock() + self._finish_budget_s()
                if self._safety is not None and self._owner:
                    self._safety.begin_stairs_finish(self._owner)
                logger.error("STAIRS (nav2): E-Stop on the flight -- latched; walking straight on to level "
                             "ground, `emergency` there (deadline %.1f s)", self._finish_deadline - self._clock())
                self._changed()
            return StopDecision(True, max(0.0, (self._finish_deadline or self._clock()) - self._clock()))
        return StopDecision(False)

    @property
    def estop_deferred(self) -> bool:
        """An E-Stop is latched on a flight and waits for level ground: a
        SECOND E-Stop now stops the walk and holds the robot standing there."""
        return (self._engaged and self._deferred_estop and self._holding is None
                and bool(self._safety is not None and self._safety.estop_active))

    @property
    def held_on_flight(self) -> bool:
        return self._held_by_estop

    async def hold_now(self) -> None:
        """The second E-Stop while one is deferred: stop walking HERE and hold
        standing -- motors on, never `emergency`, `ready` or a sit. The latch
        stays. The walk then calls for help until someone takes over or stops
        the run. Raises when the walk could not be stopped."""
        if not self._engaged:
            raise RuntimeError("not on a staircase")
        logger.error("STAIRS (nav2): a second E-Stop on the flight -- stopping and holding standing, motors on")
        self._held_by_estop = True
        self._deferred_estop = False
        self.finishing_reason = HELD_REASON
        self._end_finish()
        try:
            await self._stop_goal("estop_hold")
            await self._stand()
        finally:
            self._wake_up()
            self._changed()

    async def cut_motors_now(self) -> None:
        """The controller's old name; it never cuts the motors."""
        await self.hold_now()

    async def cut(self) -> None:
        """No stream of its own: the sender stops the nav goal itself."""
        return None

    async def stop_and_settle(self, trigger: str, timeout_s: Optional[float] = None) -> bool:
        """request_stop(trigger), then: finishing a deferred E-Stop, wait until
        the robot is on level ground (True) or holds on the flight (False);
        holding, False; otherwise True at once (the caller stops the goal)."""
        if not self._engaged:
            return True
        self.request_stop(trigger)
        if self._holding is not None:
            return not self._on_flight
        if not self._deferred_estop or self._settled is None or self._hold_started is None:
            return True
        settled, holding = self._settled, self._hold_started

        async def either() -> None:
            waits = [asyncio.ensure_future(settled.wait()), asyncio.ensure_future(holding.wait())]
            try:
                await asyncio.wait(waits, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for w in waits:
                    w.cancel()
        try:
            if timeout_s is None:
                await either()
            else:
                await asyncio.wait_for(either(), timeout_s)
        except asyncio.TimeoutError:
            return not self._on_flight
        return not self._on_flight

    def budget_s(self) -> float:
        """How long a command waiting on a finish may take."""
        if not self._engaged or not self._deferred_estop or self._finish_deadline is None:
            return 0.0
        return max(0.0, self._finish_deadline - self._clock()) + 2.0

    def publish_state(self) -> None:
        if self._engaged:
            self._changed()

    def state_refusal(self, target: str) -> Optional[str]:
        """dobot_adapter's state guard: why `target` must not be sent now."""
        if self._own_target is not None and target == self._own_target:
            return None
        if self.on_flight and target not in STATES_ALLOWED_ON_FLIGHT:
            return (f"REJECTED_ON_STAIRS: the robot is on a flight of stairs; `{target}` is not sent "
                    "until it is on level ground (a gait is never switched on the stairs: drive in rl)")
        return None

    def state_dict(self) -> Optional[dict]:
        """StairsState (schema 0.0.45) as a dict, or None when not on stairs."""
        plan = self._plan
        if not self._engaged or plan is None:
            return None
        segs = _segments(plan)
        count = max(1, len(segs))
        goal = self._goal
        i = goal.segment if goal is not None and goal.segment >= 0 else 0
        i = max(0, min(count - 1, i))
        index = i if plan.direction == "up" else count - 1 - i
        if self._holding is not None:
            phase = "safe_stopped"
        elif self._deferred_estop:
            phase = "finishing"
        else:
            phase = _PHASE_OUT.get(self.phase or "", "entering")
        deadline = None
        if self._deferred_estop and self._finish_deadline is not None:
            deadline = round(max(0.0, self._finish_deadline - self._clock()), 1)
        return {
            "staircase_id": plan.staircase_id or plan.zone_id,
            "direction": plan.direction,
            "segment_index": index,
            "segment_count": count,
            "segment_kind": segs[i][0] if segs else "flight",
            "phase": phase,
            "finishing_reason": self.finishing_reason,
            "deadline_s": deadline,
            "estop_deferred": self.estop_deferred,
            # 2026-12-12 (additive): a hold here always stands, wherever it is.
            "held_standing": True if self._holding is not None else None,
            "walker": self._walker_now(),
            "fallbacks": list(self.fallbacks),
            "alignment": self.alignment_note,
        }

    def _walker_now(self) -> str:
        return "nav2"

    @property
    def voice(self):
        """The walk's VoiceLines (the executor prefetches the help line)."""
        return self._voice

    # --- internals: stops ------------------------------------------------------------

    def _changed(self) -> None:
        if self._persist is not None and not (self._keep_persisted and not self._engaged):
            try:
                self._persist(self.state_dict() if self._engaged else None)
            except Exception:  # noqa: BLE001
                logger.exception("stairs (nav2): persisting the stairs state failed")
        if self._publish is None:
            return
        try:
            self._publish()
        except Exception:  # noqa: BLE001 -- the console's picture never breaks a stop
            logger.exception("stairs (nav2): publishing the stairs state failed")

    def _wake_up(self) -> None:
        if self._wake is not None:
            self._wake.set()

    def _end_finish(self) -> None:
        if self._safety is not None:
            try:
                self._safety.end_stairs_finish()
            except Exception:  # noqa: BLE001
                logger.exception("stairs (nav2): ending the E-Stop finish exemption failed")

    def _finish_budget_s(self) -> float:
        """The remaining walk to level ground at the stairs speed x 2 + 5 s."""
        speed = self.speed_mps or DEFAULT_SPEED_MPS
        remaining = EXTEND_MAX_M
        here = self._pose()
        frm = self._finish_from
        if frm is not None:
            goals, i = frm
            prev = (here[0], here[1]) if here is not None else None
            for g in goals[i:]:
                if prev is not None:
                    remaining += math.hypot(g.x - prev[0], g.y - prev[1])
                prev = (g.x, g.y)
                if g.kind != "flight":
                    break
        return remaining / max(speed, 0.05) * DEADLINE_FACTOR + DEADLINE_MARGIN_S

    async def _stop_goal(self, reason: str) -> None:
        """Stop the active nav goal and its drive (never raises)."""
        if self._nav is None:
            return
        try:
            await self._nav.stop("canceled", reason)
        except Exception:  # noqa: BLE001
            logger.exception("stairs (nav2): stopping the goal failed")

    async def _stand(self) -> None:
        """Stand where it is: `balance_stand`, motors on. A failure is logged:
        the walk is stopped and it stands in its gait."""
        if self._set_state is None:
            return
        self._own_target = HOLD_STATE
        try:
            await self._set_state(HOLD_STATE)
        except Exception:  # noqa: BLE001
            logger.exception("stairs (nav2): `%s` for the hold on the flight failed", HOLD_STATE)
        finally:
            self._own_target = None

    async def _say(self, key: str) -> bool:
        if self._voice is None:
            return False
        try:
            return bool(await self._voice.say(key, ignore_estop=True))
        except TypeError:
            return bool(await self._voice.say(key))
        except Exception:  # noqa: BLE001 -- a line never breaks the hold
            logger.exception("stairs (nav2): saying %s failed", key)
            return False

    async def _hold_and_call(self, reason: str) -> None:
        """Stopped on the flight: hold standing (motors on) and call for help
        until someone takes control or stops the run. Never `emergency`,
        `ready` or a sit here, whatever is latched."""
        logger.error("STAIRS (nav2) HOLD: %s -- holding standing on the flight and calling for help", reason)
        self._holding = reason
        self._deferred_estop = False
        self._end_finish()
        if not reason.startswith("estop_hold"):
            self.finishing_reason = reason
        await self._stop_goal("stairs_hold")
        if not self._held_by_estop:
            await self._stand()
        if self._hold_started is not None:
            self._hold_started.set()
        self._changed()
        if self._released is None and self._release_pending is not None:
            self._released = self._release_pending
        while self._released is None:
            await self._say(HELP_LINE)
            waited = 0.0
            while self._released is None and waited < HELP_EVERY_S:
                await self._sleep(min(1.0, HELP_EVERY_S - waited))
                waited += 1.0
        logger.warning("stairs (nav2): hold released -- %s", self._released)

    async def _at_level_after_estop(self, where: str, at_top: bool = False) -> None:
        """A deferred E-Stop reached level ground: stop the goal, then
        `emergency` -- only if the latch is still set (a Release meanwhile
        owes nothing). Ends the walk there.

        `at_top`: this level ground is past the LAST flight going up (the
        clear goal). The floor then follows the robot, as the controller does
        (2026-12-12): the motors are cut first, then the swap, which moves
        nothing (map servers, zones, /initialpose, a 3-D locate) and is the
        one floor change an E-Stop does not refuse. Its failure is in the
        reason, never a hold: the robot is on level ground."""
        self._on_flight = False
        self._deferred_estop = False
        self._end_finish()
        await self._stop_goal("estop")
        latched = self._safety is not None and self._safety.estop_active
        if latched:
            logger.error("STAIRS (nav2): level ground after a deferred E-Stop -- `emergency` now")
            if self._set_state is not None:
                self._own_target = ESTOP_STATE
                try:
                    await self._set_state(ESTOP_STATE)
                finally:
                    self._own_target = None
            if self._nav is not None:
                try:
                    await self._nav.cancel_nav2_goal()
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): the Nav2 cancel after `emergency` failed")
        else:
            logger.warning("stairs (nav2): level ground; the deferred E-Stop was released meanwhile -- "
                           "nothing sent")
        detail = "finished to level ground after an E-Stop on the flight" + ("" if latched else
                                                                             " (released before arrival)")
        plan = self._plan
        if at_top and plan is not None and self._needs_switch(plan) and plan.direction == "up":
            why = await self._switch_after_estop(plan)
            detail += ("; floor switched" if why is None else
                       f"; floor NOT switched ({why}) -- the robot is on floor {plan.end_floor}: set its floor and "
                       "position (SET_FLOOR with its position) before it walks")
        raise StairsStopped("estop", where, detail)

    async def _switch_after_estop(self, plan: StairsPlan) -> Optional[str]:
        """The floor swap at the top after a deferred E-Stop: None, or why not."""
        if self._switch_floor is None:
            return "this bridge cannot switch floor"
        here = self._pose()
        last = next(((k, s, e) for k, s, e in reversed(_segments(plan)) if k == "flight"))
        top = (last[2][0], last[2][1], _heading(last[1], last[2]))
        guess = _carry(here, top, plan.exit_pose) if here is not None and plan.exit_pose else None
        try:
            await self._switch(plan.end_floor, guess, here)
        except Exception as exc:  # noqa: BLE001 -- reported, never a hold on level ground
            logger.error("stairs (nav2): under E-Stop at the top, the floor switch failed: %s", exc)
            return str(exc) or type(exc).__name__
        logger.warning("stairs (nav2): E-Stop at the top; the motors are cut and the device is on floor %s",
                       plan.end_floor)
        return None

    # --- what the host and the sender read --------------------------------------

    @property
    def engaged(self) -> bool:
        return self._engaged

    @property
    def on_flight(self) -> bool:
        """The robot was last sent onto (or is on) a flight, or a walk ended
        with it there and it has not been seen off every flight since
        (left_on_flight): nothing may lie it down."""
        return self._on_flight or self.left_on_flight

    @property
    def left_on_flight(self) -> bool:
        watch = getattr(self, "_left_unlevel", None)
        if watch is not None:
            # Left held on the flight by the level check: on it until the
            # pitch has read level again, held, while moving LEFT_MOVED_M.
            odom = fresh_odometry(self._odometry) if self._odometry is not None else None
            if not watch.update(odom, self._clock()):
                return True
            self._left_unlevel = None
        if not self._left_flights:
            return False
        here = self._pose()
        if here is None:
            return True     # unknown is not "off the stairs"
        for s, e in self._left_flights:
            dx, dy = e[0] - s[0], e[1] - s[1]
            run = math.hypot(dx, dy)
            if run <= 0:
                continue
            along = ((here[0] - s[0]) * dx + (here[1] - s[1]) * dy) / run
            across = abs((here[1] - s[1]) * dx - (here[0] - s[0]) * dy) / run
            if -0.3 <= along <= run + 0.3 and across <= LEFT_ON_FLIGHT_M:
                return True
        self._left_flights = []
        return False

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        if not self.enabled:
            return STAIRS_NOT_SUPPORTED_BY_SDK
        if robot_type != "quad":
            # Wheel: unmeasured. Unknown: cannot tell it is point-foot.
            return STAIRS_NOT_SUPPORTED_BY_SDK
        return None

    # --- the walk -----------------------------------------------------------------

    def plan_goals(self, plan: StairsPlan, windows: Optional[Dict[int, WalkOn]] = None,
                   align_off_m: Optional[float] = None) -> List[StairsGoal]:
        """Every goal of `plan`, in order, with its floor, time cap and speed.
        The exit_pose goal (going up a staircase) is last, on the upper floor.
        `windows`: the turning landings' walk-on windows (the step-off goal
        is sized to each, WALK-ON). `align_off_m`: the align goal's distance
        before the first flight (default STEP_OFF_M)."""
        staircase = bool(plan.path)
        floor = plan.lower_floor if staircase else None
        step_offs = {}
        for i, window in (windows or {}).items():
            g = self._step_off_for(window)
            if not isinstance(g, str):
                step_offs[i] = g
        goals = centreline_goals(plan, self.spacing_m, self.clear_m, floor, step_off_for=step_offs,
                                 align_off_m=align_off_m)
        if staircase and plan.direction == "up" and plan.exit_pose is not None and self._needs_switch(plan):
            ex, ey, eyaw = plan.exit_pose
            goals.append(StairsGoal(ex, ey, eyaw, plan.upper_floor, "Stairs: exit at the top", "exit",
                                    segment=len(_segments(plan)) - 1))
        out = []
        prev: Optional[Tuple[float, float]] = None
        for g in goals:
            d = math.hypot(g.x - prev[0], g.y - prev[1]) if prev is not None and g.kind != "exit" else 1.5
            speed = self.speed_mps
            budget = max(GOAL_MIN_S, 3.0 * d / speed + 10.0) if speed else GOAL_MIN_S
            out.append(dataclasses.replace(g, tolerance_m=GOAL_TOLERANCE_M, max_s=budget, max_speed_mps=speed))
            prev = (g.x, g.y)
        return out

    @staticmethod
    def _needs_switch(plan: StairsPlan) -> bool:
        return bool(plan.path) and plan.start_floor is not None and plan.end_floor is not None \
            and plan.start_floor != plan.end_floor

    def _floor_now(self) -> Optional[int]:
        if self._active_floor is None:
            return None
        try:
            floor = self._active_floor()
        except Exception:  # noqa: BLE001 -- unknown
            return None
        return floor if isinstance(floor, int) and not isinstance(floor, bool) else None

    def _zone_problem(self, goals: List[StairsGoal], start: Optional[Tuple[float, float]]) -> Optional[str]:
        """The first zone refusal along the goals (and the lines between
        them, on one floor), or None. No zone check wired: None."""
        if self._zone_check is None:
            return None
        prev = start
        prev_floor = goals[0].floor if goals else None
        for g in goals:
            points = [(g.x, g.y)]
            if prev is not None and g.floor == prev_floor and g.kind != "exit":
                d = math.hypot(g.x - prev[0], g.y - prev[1])
                n = int(d // ZONE_STEP_M)
                points = [(prev[0] + (g.x - prev[0]) * k / (n + 1), prev[1] + (g.y - prev[1]) * k / (n + 1))
                          for k in range(1, n + 1)] + points
            for x, y in points:
                try:
                    reason = (self._zone_check(x, y, floor=g.floor) if g.floor is not None
                              else self._zone_check(x, y))
                except Exception as exc:  # noqa: BLE001 -- a check that cannot run refuses
                    reason = f"zone check failed: {exc}"
                if reason is not None:
                    return f"{g.label} at ({x:.2f}, {y:.2f}): {reason}"
            prev, prev_floor = (g.x, g.y), g.floor
        return None

    def _pose(self) -> Optional[Tuple[float, float, float]]:
        """The robot's live, localised pose (x, y, yaw rad), or None."""
        try:
            p = self._position()
        except Exception:  # noqa: BLE001
            return None
        if p is None or getattr(p, "quality", None) != "localized" or getattr(p, "freshness", None) != "live":
            return None
        values = [getattr(p, n, None) for n in ("x_m", "y_m", "heading_deg")]
        if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
            return None
        return (float(values[0]), float(values[1]), math.radians(float(values[2])))

    async def _switch(self, floor: int, pose, source_pose) -> None:
        kwargs = {"internal": True}
        if source_pose is not None and _takes(self._switch_floor, "source_pose"):
            kwargs["source_pose"] = source_pose
        logger.warning("stairs (nav2): switching the active floor to %s (pose %s, source pose %s)",
                       floor, pose, source_pose)
        try:
            ok = self._switch_floor(floor, pose, **kwargs)
            if inspect.isawaitable(ok):
                ok = await ok
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"floor_switch_failed: floor {floor}: {exc}") from exc
        if ok is False:
            raise RuntimeError(f"floor_switch_failed: floor {floor}: the switch said no")

    async def _obstacles(self, on: bool) -> Optional[str]:
        """Live obstacle layers + collision monitor to `on`, then clear both
        costmaps. None, or why not. No link: nothing to switch (None)."""
        if self._link is None:
            return None
        try:
            why = await self._link.stairs_obstacles(on)
        except Exception as exc:  # noqa: BLE001 -- NavLinkError: the relay is away
            why = f"{exc}"
        if why is None:
            self._obstacles_off = not on
        try:
            cleared = await self._link.clear_costmaps()
        except Exception as exc:  # noqa: BLE001
            cleared = f"{exc}"
        if why is None and cleared is not None:
            why = f"costmaps not cleared: {cleared}"
        return why

    async def _obstacles_back_on(self) -> Optional[str]:
        # Only after an attempt to switch them off (which may have half done it).
        if self._link is None or not self._obstacles_tried:
            return None
        why = None
        for _ in range(RESTORE_TRIES):
            why = await self._obstacles(True)
            if why is None:
                break
        if why is not None:
            # Left "tried": the finally tries again.
            logger.error("stairs (nav2): putting the costmaps' live obstacle layers and the collision monitor "
                         "back on FAILED: %s -- restart the nav relay (it restores them at start)", why)
            return why
        self._obstacles_tried = False
        logger.warning("stairs (nav2): live obstacle layers and the collision monitor back on")
        return None

    def _with_gait(self, goal: StairsGoal) -> StairsGoal:
        """`goal` in STAIRS_GAIT (MISSION GAIT CONTROL, 0.0.50): every goal
        of a staircase -- the line-up, the flights, the landings, the
        step-offs and the exit -- is walked in RL, whatever gait it came
        with. The level gait the run walks on is put back on the level ground
        past a staircase walked to its end (_exit_into_level_gait), or by the
        next walk's own start."""
        if goal.gait == STAIRS_GAIT:
            return goal
        return dataclasses.replace(goal, gait=STAIRS_GAIT)

    async def traverse(self, plan: StairsPlan, *, walk: Optional[WalkFn] = None,
                       may_continue: Callable[[], bool] = lambda: True,
                       level_gait: Optional[str] = None, resume: Optional[StairsResume] = None) -> None:
        """Every goal and flight of the staircase in STAIRS_GAIT (rl, 0.0.50).
        `level_gait`: the gait the robot is put in on the level ground past a
        staircase walked to its end (None: walk), unless pending_level_gait()
        names another by then (_exit_into_level_gait). `resume` (stairs_step
        RESUME ON A LANDING): go on from the landing it stopped on."""
        if walk is None:
            raise RuntimeError("the nav2 stairs walk needs the host's leg path (no walker bound)")
        if self._engaged:
            raise RuntimeError("a staircase is already being walked")
        self._level_gait = level_gait
        drive_in = getattr(self.mover, "drive_in", None) if self.mover is not None else None
        if callable(drive_in):
            # The line-up's turns and straights drive in STAIRS_GAIT (the
            # first Nav2 goal switches the robot into it, standing).
            await drive_in(STAIRS_GAIT, switch=False)
        outer_walk = walk

        async def walk(goal: StairsGoal):  # noqa: F811 -- every goal in the staircase's gait
            return await outer_walk(self._with_gait(goal))
        if resume is not None:
            # RESUME ON A LANDING (stairs_step): the same plan and goals, from
            # the landing it stopped on. Nothing at the entry again -- the
            # start floor, the anchor, the descent's line-up and floor switch
            # (done: the robot is on the floor the flights are in), the fits.
            plan = resume.plan
            needs_switch = self._needs_switch(plan)
            goals = list(resume.state["goals"])
            windows = dict(resume.state["windows"])
            down_switch_first = False
            logger.warning("stairs (nav2): going on from landing %d of %s (goal %d/%d)", resume.landing,
                           plan.zone_name, int(resume.state["goal_index"]) + 1, len(goals))
        else:
            needs_switch = self._needs_switch(plan)
            available = getattr(self._switch_floor, "available", None)
            if needs_switch and (self._switch_floor is None or (callable(available) and not available())):
                raise RuntimeError("this bridge cannot switch floor (SET_FLOOR is not available)")
            floor_now = self._floor_now()
            if floor_now is not None and plan.start_floor is not None and plan.path and floor_now != plan.start_floor:
                raise RuntimeError(f"the robot is on floor {floor_now}, not this staircase's start floor "
                                   f"{plan.start_floor}")
            try:
                windows = await self._walk_on_windows(plan)
                goals = self.plan_goals(plan, windows, await self._align_goal_standoff(plan, needs_switch))
            except ValueError as exc:
                raise RuntimeError(f"the staircase cannot be walked: {exc}") from None
            for window in windows.values():
                why = self._landing_arrive_m()(window)
                if isinstance(why, str):
                    raise RuntimeError(f"alignment refused: landing_too_small: {why}")
            down_switch_first = needs_switch and plan.direction == "down"
            if down_switch_first and plan.entry_in_geometry is None:
                raise RuntimeError("the descent has no top-of-flight pose in the lower floor's frame")
            if down_switch_first and getattr(plan, "anchor_source", "") == "assumed" and (
                    self.aligner is None or not self.aligner.can_detect):
                # No usable placement and nothing to see the drop with: the gap
                # between exit_pose and the top riser is unknown, and every lower-
                # floor goal would be that far off. Refused before anything moves.
                raise RuntimeError("alignment refused: the descent's anchor is unknown -- the floors have no usable "
                                   "placement and there is no stairs detector to find the top edge")
            start_xy = None if down_switch_first else plan.entry_xy
            problem = self._zone_problem(goals, start_xy)
            if problem is not None:
                raise RuntimeError(f"a stairs goal is refused by the zones: {problem}")
            logger.warning("stairs (nav2): %s %s in %d goals on the centre line%s", plan.direction, plan.zone_name,
                           len(goals), " (floor switch first)" if down_switch_first else
                           (" (floor switch at the top)" if needs_switch else ""))

            if self.aligner is not None:
                problem = await asyncio.to_thread(landing_fit_problem, plan, self._landing_arrive_m(),
                                                  lambda i: self._landing_space(plan, i))
                if problem is not None:
                    raise RuntimeError(f"alignment refused: {problem}")
        try:
            baseline = await self._capture_baseline(plan)
        except RuntimeError as exc:
            if resume is None:
                raise
            # Still standing on the landing: go on from it later.
            raise StairsLandingStop("refused", str(exc), resume) from exc

        self._reset_stop_state()
        self._windows = windows
        # RESUME ON A LANDING: where this walk could go on from, now.
        self._resume_here = resume
        self._engaged = True
        self._keep_persisted = False
        self._on_flight = False
        self._left_flights = []
        self._left_unlevel = None
        self.phase = "entering"
        self._plan = plan
        self._goal_count = len(goals)
        self._baseline_deg = baseline
        self._owner = getattr(self._safety, "control_owner", None) if self._safety is not None else None
        self._wake = asyncio.Event()
        self._settled = asyncio.Event()
        self._hold_started = asyncio.Event()
        roles = _roles(goals)
        supervisor = getattr(self._nav, "_supervisor", None)
        self._changed()
        pinned = False
        previous_override = getattr(self._nav, "stuck_policy_override", None) if self._nav is not None else None
        # The 2-D walk check (nav_supervisor.WalkLocalisationGate) matches the
        # level lidar scan against the flat floor map: on a flight the body
        # pitches and the scan sees risers, so it stops the walk as
        # `localization_lost` while the 3-D localiser is fine (rover-jetson,
        # 2026-12-11 23:43: "the scan fits 0.32 m / 1 deg" on flight 1, cloud
        # fit 0.95). Off for the staircase only; restored however it ends.
        gate = getattr(getattr(self._nav, "_supervisor", None), "walk_gate", None)
        gate_was = getattr(gate, "enabled", None)
        sent_any = resume is not None
        completed = False
        exit_ok = False
        try:
            if self._pin_avoidance is not None:
                try:
                    self._pin_avoidance(True)
                    pinned = True
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): holding Dobot's obstacle avoidance off failed")
            if self._nav is not None:
                try:
                    self._nav.stuck_policy_override = "stop"
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): setting the stuck policy failed")
            if gate is not None and gate_was:
                gate.enabled = False
                logger.warning("stairs (nav2): the 2-D walk check is off for the staircase")

            if self._link is not None:
                # Before anything moves (and before the descent's floor
                # switch): a refusal here leaves the robot where it stands.
                self._obstacles_tried = True
                why = await self._obstacles(False)
                if why is not None:
                    raise RuntimeError(f"the costmaps' live obstacle layers could not be switched off: {why}")
                logger.warning("stairs (nav2): live obstacle layers OFF and the collision monitor bypassed, "
                               "costmaps cleared, for %s", plan.zone_name)
                if not may_continue():
                    raise StairsStopped("stop", "entry", "stopped while switching the obstacle layers off")

            aligned_before_switch = False
            if down_switch_first and self.aligner is not None:
                # Line up at the top BEFORE the switch, in the upper floor's
                # frame and grid (the lower floor's grid has nothing at the
                # top landing's height); the align goal is then skipped. An
                # assumed anchor is first replaced by the detector's drop edge.
                plan = await self._align_top_of_descent(plan, walk, may_continue)
                self._plan = plan
                aligned_before_switch = True
            if down_switch_first:
                if not may_continue():
                    raise StairsStopped("stop", "entry", "stopped before the floor switch")
                here = self._pose()
                guess = (_carry(here, (plan.entry_xy[0], plan.entry_xy[1], plan.heading_rad), plan.entry_in_geometry)
                         if here is not None else None)
                self.phase = "switching floor"
                await self._switch(plan.end_floor, guess, here)
                if self._link is not None:
                    # Marks from the upper floor's frame must not stand in the lower's.
                    try:
                        why = await self._link.clear_costmaps()
                    except Exception as exc:  # noqa: BLE001
                        why = f"{exc}"
                    if why is not None:
                        raise RuntimeError(f"costmaps not cleared after the floor switch: {why}")

            watch: Optional[LevelWatch] = None
            skip_to = int(resume.state["goal_index"]) if resume is not None else 0
            for i, goal in enumerate(goals):
                if i < skip_to:
                    continue
                role = roles[i]
                if goal.kind == "align" and aligned_before_switch:
                    continue
                if goal.kind == "flight" and (i == 0 or roles[i - 1] != "flight"):
                    # A new flight: the hybrid walks it with the controller.
                    nxt = await self._walk_flight_segment(plan, goals, roles, i, may_continue)
                    if nxt is not None:
                        skip_to = nxt
                        watch = None
                        sent_any = True
                        self._mark_landing(goals, roles, nxt)
                        continue
                if self._deferred_estop and role == "level":
                    # Never past level ground after a deferred E-Stop (the
                    # step-off ends it); a guard, should a plan get here.
                    await self._at_level_after_estop("landing")
                if (self.aligner is not None and role == "level" and goal.kind == "landing" and i > 0
                        and roles[i - 1] == "step_off" and i + 1 < len(goals) and goals[i + 1].kind == "flight"):
                    # A landing line-up: planned from where the robot came off
                    # the flight -- the pose landing_fit_problem checked at
                    # the entry -- inside the landing's free space, never a
                    # blind Nav2 walk to an approach point first (on a small
                    # landing that could sweep the far side or end where no
                    # plan starts).
                    if not may_continue():
                        raise StairsStopped("stop", "landing", f"before {goal.label}")
                    self.phase = "landing"
                    self._on_flight = False
                    watch = None
                    self._changed()
                    await self._align_on_level(plan, goals[i + 1].segment, walk, may_continue, landing=goal.segment)
                    continue
                if not self._deferred_estop and not may_continue():
                    raise StairsStopped("stop", self._where(goal, sent_any, plan), f"before {goal.label}")
                if goal.kind == "exit" and needs_switch:
                    # Level ground past the top: the floor follows the robot.
                    if not may_continue():
                        raise StairsStopped("stop", "landing", "before the floor switch at the top")
                    here = self._pose()
                    last = next(((k, s, e) for k, s, e in reversed(_segments(plan)) if k == "flight"))
                    top = (last[2][0], last[2][1], _heading(last[1], last[2]))
                    guess = None
                    if here is not None and getattr(plan, "upper_from_lower", None) is not None:
                        guess = plan.lower_to_upper(here)
                    elif here is not None and plan.exit_pose:
                        # No usable placement: exit_pose taken to stand at
                        # the top riser (the switch prefers the placements
                        # when it has them; it has not).
                        logger.warning("stairs (nav2): no usable placement -- the switch's pose on floor %s assumes "
                                       "exit_pose stands at the top riser", plan.end_floor)
                        guess = _carry(here, top, plan.exit_pose)
                    self.phase = "switching floor"
                    self._on_flight = False
                    self._changed()
                    await self._switch(plan.end_floor, guess, here)
                    # Level ground on the upper floor: obstacles back on
                    # for the exit goal.
                    why = await self._obstacles_back_on()
                    if why is not None:
                        raise RuntimeError(f"on the upper floor, but the live obstacle layers could not be put "
                                           f"back on: {why}")
                    if not may_continue():
                        raise StairsStopped("stop", "landing", "stopped after the floor switch at the top")
                self.phase = goal.kind
                if goal.kind == "flight":
                    if not self._on_flight or watch is None:
                        # Onto the stairs: the level watch (two-sided).
                        watch = self._new_watch()
                    if i == 0 or roles[i - 1] != "flight":
                        # A new flight: its own watchdog.
                        self._flight_deadline = self._clock() + self._flight_budget_s(goals, i)
                    self._on_flight = True
                    self._resume_here = None
                self._goal = goal
                self._finish_from = (goals, i)
                self._changed()
                logger.info("stairs (nav2): goal %d/%d %s -> (%.2f, %.2f) heading %.0f deg, floor %s",
                            i + 1, len(goals), goal.label, goal.x, goal.y, math.degrees(goal.yaw), goal.floor)
                where_if_stopped = self._where(goal, sent_any, plan)
                sent_any = True
                self._lock(supervisor, goal, role, goals, i)
                result, level_seen = await self._walk_watched(goal, walk, watch, role)
                arrived, reason, position = self._judge(result, goal)
                if not arrived:
                    if self._on_flight and (self._deferred_estop or self._stop_why is not None):
                        raise _Hold(self._stop_why or f"the walk to level ground after an E-Stop ended: "
                                                      f"{goal.label}: {reason}")
                    if not may_continue():
                        raise StairsStopped("stop", where_if_stopped, f"{goal.label}: {reason}")
                    if self._on_flight:
                        # Never just fail the step on a flight (2026-12-12): the
                        # robot stands on the risers; hold there and call.
                        raise _Hold(f"goal_failed: {goal.label} ended {reason} on the flight")
                    if not (role == "level" and await self._level_goal_fallback(goal, reason, may_continue)):
                        raise RuntimeError(f"goal {i + 1}/{len(goals)} ({goal.label}) ended {reason}")
                if role == "step_off":
                    window = self._windows.get(goal.segment) if goal.kind == "landing" else None
                    if not level_seen:
                        level_seen = await self._extend(goal, walk, watch, may_continue, plan, window)
                    if not level_seen:
                        raise _Hold(f"not level after {goal.label} and "
                                    + (f"the landing's limit ({window.describe()})" if window is not None
                                       else f"{EXTEND_MAX_M:.2f} m on")
                                    + ": holding standing")
                    if window is not None:
                        await self._clear_the_step(goal, plan, window, may_continue)
                    self._on_flight = False
                    watch = None
                    self._lock(supervisor, None, "level", goals, i)
                    self._mark_landing(goals, roles, i + 1)
                    if self._deferred_estop:
                        await self._at_level_after_estop("landing", at_top=goal.kind == "clear")
                elif role == "level" and goal.kind in ("landing", "clear", "exit", "align"):
                    self._on_flight = False
                    watch = None
                if (role == "level" and goal.kind in ("align", "landing") and i + 1 < len(goals)
                        and goals[i + 1].kind == "flight" and self.aligner is not None):
                    # Level ground in front of a flight: line up with it.
                    await self._align_on_level(plan, goals[i + 1].segment, walk, may_continue,
                                               landing=goal.segment if goal.kind == "landing" else None)
            self.phase = "done"
            completed = True
            # The level gait is owed only to a staircase walked to its end
            # with nothing pending: no stop, no E-Stop, no hold.
            exit_ok = not (self._deferred_estop or self._holding is not None or self._stop_why
                           or self._on_flight or self._held_by_estop)
        except _Hold as hold:
            # Stopped on the flight: hold standing and call for help until
            # someone takes over or stops the run (never cut, lie or sit).
            await self._hold_and_call(hold.reason)
            raise StairsStopped(self._released or "stop", "flight", hold.reason) from None
        except StairsLandingStop:
            raise
        except Exception as exc:
            # Standing on a landing, a flight still ahead: go on from here
            # later rather than end (RESUME ON A LANDING).
            landing = self._landing_stop(exc)
            if landing is None:
                raise
            raise landing from exc
        except asyncio.CancelledError:
            # A bridge shutting down (SIGTERM) mid-staircase: the next bridge
            # must find where the robot is, so what was persisted is kept
            # (the controller's rule; recover_after_restart reads it).
            if self.on_flight or self.phase not in (None, "entering", "done"):
                self._keep_persisted = True
            raise
        finally:
            self._lock(supervisor, None, "level", [], 0)
            if self._deferred_estop or self._holding is not None:
                self._end_finish()
            restore_failed = None
            try:
                restore_failed = await self._obstacles_back_on()
            except BaseException as exc:  # noqa: BLE001 -- the rest of the cleanup must still run
                logger.exception("stairs (nav2): putting the obstacle layers back on raised")
                restore_failed = repr(exc)
            if self._on_flight:
                self._left_flights = [(s, e) for k, s, e in _segments(plan) if k == "flight"]
                if self._holding is not None and self._baseline_deg is not None and self._odometry is not None:
                    self._left_unlevel = LevelWatch(self._baseline_deg, level_pitch_deg=self.level_pitch_deg,
                                                    hold_s=self.level_hold_s, min_move_m=LEFT_MOVED_M)
            if gate is not None and gate_was:
                gate.enabled = gate_was
                logger.warning("stairs (nav2): the 2-D walk check is back on")
            if self._nav is not None:
                try:
                    self._nav.stuck_policy_override = previous_override
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): restoring the stuck policy failed")
            if pinned:
                try:
                    self._pin_avoidance(False)
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): releasing the obstacle-avoidance hold failed")
            self._engaged = False
            self._on_flight = False
            self.phase = None
            self._deferred_estop = False
            self._end_finish()
            if self._settled is not None:
                self._settled.set()
            self._changed()
        if completed and restore_failed is not None:
            # Walked, but every later goal would run blind: never a success.
            raise RuntimeError(f"the live obstacle layers could not be put back on: {restore_failed}")
        if completed and exit_ok:
            await self._exit_into_level_gait()

    async def _exit_into_level_gait(self) -> None:
        """On the level ground past a staircase walked to its end: the robot
        put in the run's level gait (its live wish, pending_level_gait, else
        the traverse's level_gait, else walk) when the staircase was walked
        in another. Never under the E-Stop latch; a refusal is logged, never
        raised -- the next walk's own start switches standing."""
        stairs = STAIRS_GAIT
        try:
            wanted = self.pending_level_gait()
        except Exception:  # noqa: BLE001 -- no wish readable: the traverse's own
            logger.exception("stairs (nav2): reading the run's level gait failed")
            wanted = None
        target = wanted or self._level_gait or "walk"
        latched = bool(getattr(self._safety, "estop_active", False)) if self._safety is not None else False
        if target == stairs or self._set_state is None or latched:
            return
        try:
            await self._set_state(target)
        except Exception:  # noqa: BLE001
            logger.warning("stairs (nav2): could not put the robot in %s after a %s staircase", target, stairs)

    # --- RESUME ON A LANDING (stairs_step, 2026-12-14) --------------------------------

    def _mark_landing(self, goals: List[StairsGoal], roles: List[str], j: int) -> None:
        """The robot has come off a flight onto a landing, level ground
        confirmed, and goals[j] is the next goal (its line-up): this walk
        could go on from here. Anything else -- past the last flight, a
        landing too short to stand on -- marks nothing."""
        self._resume_here = None
        if not (0 < j < len(goals) and roles[j - 1] == "step_off" and goals[j - 1].kind == "landing"
                and self._plan is not None):
            return
        nxt = next((g for g in goals[j:] if g.kind == "flight"), None)
        if nxt is None:
            return
        self._resume_here = StairsResume(plan=self._plan, flight_segment=nxt.segment, landing=goals[j].segment + 1,
                                         state={"goal_index": j, "goals": tuple(goals), "windows": dict(self._windows)},
                                         walker=self)

    def _landing_stop(self, exc: BaseException) -> Optional[StairsLandingStop]:
        """`exc` ending the walk on a landing this walk could go on from, as
        a StairsLandingStop; None for anything else -- on (or left on) a
        flight, an E-Stop, a hold, no landing marked."""
        token = getattr(self, "_resume_here", None)
        if token is None or self.on_flight or self._deferred_estop or self._holding is not None:
            return None
        if isinstance(exc, StairsStopped):
            if exc.trigger == "estop" or exc.where == "flight":
                return None
            trigger, detail = exc.trigger, f"stopped ({exc.trigger}){': ' + exc.detail if exc.detail else ''}"
        else:
            trigger, detail = "refused", str(exc)
        if self._safety is not None and getattr(self._safety, "estop_active", False):
            return None
        return StairsLandingStop(trigger, detail, token)

    # --- alignment (spec 2026-12-12 section 5; stairs_alignment.py) -----------------

    def _landing_arrive_m(self):
        """landing_fit_problem's `arrive_m` for this walk (_landing_arrivals)."""
        return self._landing_arrivals

    def _landing_arrivals(self, window: Optional[WalkOn]):
        """Where this walk's body stops coming off a flight: the step-off goal
        (Nav2 stops within its tolerance short of it). A turning landing:
        between the goal less that tolerance (topped up to the hind-clear
        minimum by the drive) and the goal; or why it cannot stop on it."""
        if window is None:
            return (STEP_OFF_M,)
        why = walk_on_problem(window, self.level_at_m)
        if why is not None:
            return why
        g = self._step_off_for(window)
        if isinstance(g, str):
            return g
        return (max(window.min_m, g - NAV2_XY_TOLERANCE_M), g)

    def _step_off_for(self, window: WalkOn):
        """How far past the flight the step-off goal goes onto a turning
        landing (WALK-ON): far enough that Nav2, stopping up to its xy
        tolerance short, still leaves the hind feet off the step -- cut to the
        window. A goal Nav2 may stop short of the hind-clear minimum needs the
        drive (`mover`) to make up the rest. A string: why it cannot."""
        g = min(max(STEP_OFF_M, window.min_m + NAV2_XY_TOLERANCE_M, self.level_at_m - LEVEL_REACH_M), window.max_m)
        if g - NAV2_XY_TOLERANCE_M >= window.min_m - 1e-9:
            return g
        if self.mover is not None and g >= window.min_m + TOP_UP_MARGIN_M:
            return g
        return (f"{window.describe()}; a Nav2 step-off goal stops up to {NAV2_XY_TOLERANCE_M:.2f} m short"
                + ("" if self.mover is not None else ", and there is no drive to make up the rest"))

    def _level_space(self, plan: StairsPlan, goal: StairsGoal):
        """The free space for reaching level goal `goal` some other way than
        Nav2 (the hybrid's fallback): the landing's (landing_space, cut by the
        grid) for a landing goal; else the planning grid of the goal's floor
        round the robot and the goal, with every flight masked, carried into
        that floor's frame. A string: why there is none -- the fallback is
        then refused, never walked blind."""
        if goal.kind == "landing" and goal.segment >= 0:
            return self._landing_space(plan, goal.segment)
        if self.aligner is None or getattr(self.aligner, "_free_space", None) is None:
            return "no planning grid to check the walk against"
        here = self._pose()
        if here is None:
            return "no live pose"
        masks = plan_masks(plan)
        upper = plan.upper_floor if plan.path else None
        if goal.floor is not None and upper is not None and goal.floor == upper and upper != plan.lower_floor:
            if getattr(plan, "upper_from_lower", None) is not None:
                masks = [[plan.lower_to_upper((x, y, 0.0))[:2] for x, y in m] for m in masks]
            elif plan.exit_pose is not None:
                last = next(((k, s_, e) for k, s_, e in reversed(_segments(plan)) if k == "flight"))
                top = (last[2][0], last[2][1], _heading(last[1], last[2]))
                masks = [carry_polygon(m, top, plan.exit_pose) for m in masks]
            else:
                return "no transform into the upper floor's frame for the flights' masks"
        centre = ((here[0] + goal.x) / 2, (here[1] + goal.y) / 2)
        try:
            return self.aligner._free_space(goal.floor, centre, masks)
        except ImportError as exc:
            return f"the alignment planner cannot load ({exc})"

    async def _walk_on_windows(self, plan: StairsPlan):
        """walk_on_windows over this walk's landing spaces; the planning grid
        (an aligner) is read off the event loop."""
        if self.aligner is None:
            return walk_on_windows(plan, lambda i: landing_space(plan, i))
        return await asyncio.to_thread(walk_on_windows, plan, lambda i: self._landing_space(plan, i))

    def _landing_space(self, plan: StairsPlan, i: int):
        if self.aligner is not None:
            return self.aligner.landing_space(plan, i)
        return landing_space(plan, i)

    async def _walk_flight_segment(self, plan: StairsPlan, goals: List[StairsGoal], roles: List[str], i: int,
                                   may_continue: Callable[[], bool]) -> Optional[int]:
        """The hybrid's seam: walk the flight starting at goals[i] some other
        way and return the index of the goal to go on from; None: walk its
        goals here."""
        return None

    async def _level_goal_fallback(self, goal: StairsGoal, reason: Optional[str],
                                   may_continue: Callable[[], bool]) -> bool:
        """The hybrid's seam: reach a level goal Nav2 could not; True: reached."""
        return False

    async def _run_alignment_primitives(self, prims, walk: WalkFn, may_continue: Callable[[], bool]) -> None:
        """Alignment's primitives. With a `mover` (the bridge's drive channel,
        nav2 mode): every turn in place and every straight up to
        MOVER_STRAIGHT_MAX_M through it, closed loop on odometry, while the
        alignment loop's re-check closes the loop on the localised pose; a
        longer straight goes to Nav2. Without one (or when its drive will not
        move the robot): Nav2 goals -- a turn is a goal at the same xy with
        the new yaw, a straight a goal that far along the heading (placed
        NAV2_XY_TOLERANCE_M beyond, so the leg's arrival tolerance does not
        cut it short). Nav2's own yaw tolerance (0.35 rad, nav2_quad.yaml)
        bounds what goals reach: a 3 deg line-up is never met by goals alone,
        and the loop then refuses."""
        for p in prims:
            if not may_continue():
                raise AlignmentStopped("stop")
            delta = getattr(p, "delta_rad", None)
            if (self.mover is not None and not self._mover_failed
                    and (delta is not None or self._align_landing
                         or abs(float(p.distance_m)) <= MOVER_STRAIGHT_MAX_M)):
                try:
                    await self.mover.run_primitives((p,), should_stop=self._move_stop(may_continue))
                    continue
                except (AlignmentStopped, LineUpBlocked):
                    # Blocked: something in the way, not a dead drive -- the
                    # alignment loop re-plans from where the robot stands.
                    raise
                except RuntimeError as exc:
                    if not may_continue() or self._deferred_estop:
                        raise AlignmentStopped("stop") from None
                    # Not again this walk: every later move goes to Nav2.
                    self._mover_failed = True
                    line = f"line-up: the drive did not move the robot ({exc}) -- its moves as Nav2 goals"
                    logger.error("stairs (nav2): %s", line)
                    self.fallbacks.append(line)
                    self._changed()
            here = self._pose()
            if here is None:
                raise AlignmentRefused("no live pose while lining up")
            if delta is not None:
                g = StairsGoal(here[0], here[1], _wrap(here[2] + float(delta)), None,
                               f"Stairs: line up, turn {math.degrees(float(delta)):+.0f} deg", "align",
                               tolerance_m=GOAL_TOLERANCE_M)
            else:
                d = float(p.distance_m)
                reach = d + math.copysign(NAV2_XY_TOLERANCE_M, d)
                g = StairsGoal(here[0] + reach * math.cos(here[2]), here[1] + reach * math.sin(here[2]), here[2],
                               None, f"Stairs: line up, {'forward' if d >= 0 else 'back'} {abs(d):.2f} m", "align",
                               tolerance_m=GOAL_TOLERANCE_M + NAV2_XY_TOLERANCE_M)
            result = await walk(g)
            arrived, why, _pos = self._judge(result, g)
            if not arrived:
                if not may_continue():
                    raise AlignmentStopped("stop")
                raise AlignmentRefused(f"a line-up goal ended {why}")

    async def _walk_back_to_see(self, prior, space, walk: WalkFn, may_continue: Callable[[], bool]) -> None:
        """Going down: back to DETECT_DOWN_FROM_M from the top edge, so the
        detector can see the drop (best effort: no room or no plan detects
        from here)."""
        here = self._pose()
        if here is None or math.hypot(here[0] - prior.edge_xy[0],
                                      here[1] - prior.edge_xy[1]) >= DETECT_DOWN_FROM_M - 0.05:
            return
        prims = await self.aligner.plan_to_detect_point(prior, space=space, pose=here)
        if not prims:
            return
        try:
            await self._execute_alignment(prims, walk, may_continue)
        except AlignmentStopped:
            raise StairsStopped("stop", "entry", "stopped walking back to see the drop") from None
        except (AlignmentRefused, RuntimeError) as exc:
            logger.warning("stairs: walking back to see the drop failed (%s): detecting from here", exc)

    async def _align_goal_standoff(self, plan: StairsPlan, needs_switch: bool) -> Optional[float]:
        """Where the align goal goes: going up, the look pose's distance when
        it fits (StairsAligner.look_goal_m: the robot arrives where it can see
        the flight, detects once and closes to the standoff, instead of
        stepping back to look -- stairs_alignment THE ALIGN GOAL AT THE LOOK
        DISTANCE); else the standoff the entry line-up will aim for
        (StairsAligner.entry_standoff, in the same free space as
        _align_on_level); or None (STEP_OFF_M): no aligner, the descent's
        line-up happens at the top before the switch (its align goal is
        skipped), or nothing fits (the line-up refuses, with its reason,
        before any step)."""
        if (self.aligner is None or (needs_switch and plan.direction == "down")
                or not callable(getattr(self.aligner, "entry_standoff", None))):
            return None
        flights = plan_flights(plan)
        if not flights or flights[0][0] != 0:
            return None
        prior = flights[0][1]
        space = self.aligner.entry_space(plan.lower_floor if plan.direction == "up" else plan.end_floor,
                                         prior, plan_masks(plan))
        look_goal = getattr(self.aligner, "look_goal_m", None)
        if callable(look_goal):
            look = await asyncio.to_thread(look_goal, prior, space)
            pose = getattr(self, "_pose", None)
            nearer = _already_nearer_than(pose() if callable(pose) else None, prior, look)
            if look is not None and nearer is not None:
                # 2026-12-13 22:51: the mission's waypoint left the robot 0.41 m
                # before flight 1; a goal 1.0 m out sat behind it, and Nav2 (no
                # reversing) spun on the spot for 16 s and gave up. Never send
                # the robot back to look: line up from where it is.
                logger.info("stairs: the robot is already %.2f m before %s, nearer than the look distance "
                            "(%.2f m): the align goal stays at the standoff", nearer, prior.label, look)
            elif look is not None:
                logger.info("stairs: the align goal goes %.2f m before %s, at the look distance", look, prior.label)
                return look
        return await asyncio.to_thread(self.aligner.entry_standoff, prior, space)

    async def _align_with(self, prior, space, walk: WalkFn, may_continue: Callable[[], bool],
                          detect: bool = True, approach_down: bool = False, entry: bool = False, far_side=None):
        """One line-up; a refusal raises RuntimeError before stepping on."""
        self.phase = "align"
        self._changed()
        if approach_down:
            await self._walk_back_to_see(prior, space, walk, may_continue)
        try:
            result = await self.aligner.align(
                prior, space=space, pose=self._alignment_pose, detect=detect,
                execute=lambda prims: self._execute_alignment(prims, walk, may_continue),
                should_stop=self._move_stop(may_continue), entry=entry, detect_frame=self._detect_frame,
                **({"far_side": far_side} if far_side is not None else {}))
        except AlignmentStopped:
            raise StairsStopped("stop", "entry" if prior.label == "flight 1" else "landing",
                                f"stopped lining up with {prior.label}") from None
        except AlignmentRefused as refused:
            self.alignment_note = f"{prior.label}: refused -- {refused.reason}"
            self._changed()
            logger.error("stairs: %s", self.alignment_note)
            raise RuntimeError(str(refused)) from None
        self.alignment_note = result.note(prior.label)
        self._aligned = (result, prior)
        self._changed()
        return result

    def _landing_line_up_space(self, plan: StairsPlan, landing: int):
        """A landing's free space for its line-up (the hybrid's seam)."""
        return self._landing_space(plan, landing)

    def _alignment_pose(self) -> Optional[Tuple[float, float, float]]:
        """Where a line-up plans from (the hybrid's seam): the live, localised pose."""
        return self._pose()

    def _detect_frame(self):
        """The frame a line-up's detection runs in (the hybrid's seam;
        stairs_alignment DETECTING WHILE LOST): None, the map."""
        return None

    async def _execute_alignment(self, prims, walk: WalkFn, may_continue: Callable[[], bool]) -> None:
        await self._run_alignment_primitives(prims, walk, may_continue)

    async def _align_on_level(self, plan: StairsPlan, flight_seg: int, walk: WalkFn,
                              may_continue: Callable[[], bool], landing: Optional[int]) -> None:
        """Line up with the flight at `flight_seg` (geometry frame: the
        robot is localised in it here -- below the switch going up, after it
        going down)."""
        prior = next((p for k, p in plan_flights(plan) if k == flight_seg), None)
        if prior is None:
            return
        if landing is not None:
            space = self._landing_line_up_space(plan, landing)
        else:
            space = self.aligner.entry_space(plan.lower_floor if plan.direction == "up" else plan.end_floor,
                                             prior, plan_masks(plan))
        self._align_landing = landing is not None
        try:
            await self._align_with(prior, space, walk, may_continue, entry=landing is None,
                                   far_side=landing_far_side(plan, landing) if landing is not None else None)
        finally:
            self._align_landing = False

    async def _align_top_of_descent(self, plan: StairsPlan, walk: WalkFn,
                                    may_continue: Callable[[], bool]) -> StairsPlan:
        """Going down: back to DETECT_DOWN_FROM_M from the top edge, detect,
        line up -- all on the upper floor, before the switch. An ASSUMED
        anchor (no usable placement) is first replaced by the detector's drop
        edge, or the descent is refused here. Returns the plan walked."""
        flights = plan_flights(plan)
        anchor = descent_anchor(plan)
        if not flights or anchor is None:
            return plan
        if getattr(plan, "anchor_source", "") == "assumed":
            plan = await self._resolve_descent(plan, walk, may_continue)
            anchor = descent_anchor(plan)
        prior = carry_prior(flights[0][1], anchor[0], anchor[1])
        masks = [carry_polygon(m, anchor[0], anchor[1]) for m in plan_masks(plan)]
        space = self.aligner.entry_space(plan.start_floor, prior, masks)
        await self._align_with(prior, space, walk, may_continue, approach_down=True, entry=True)
        return plan

    async def _resolve_descent(self, plan: StairsPlan, walk: WalkFn, may_continue: Callable[[], bool]) -> StairsPlan:
        """The descent's anchor from the detector's confirmed drop edge
        (stairs_alignment.reanchor_descent), or RuntimeError: refused at the
        top, nothing sent down."""
        self.phase = "align"
        self._changed()
        anchor = descent_anchor(plan)
        prior = carry_prior(plan_flights(plan)[0][1], anchor[0], anchor[1])
        masks = [carry_polygon(m, anchor[0], anchor[1]) for m in plan_masks(plan)]
        space = self.aligner.entry_space(plan.start_floor, prior, masks)
        await self._walk_back_to_see(prior, space, walk, may_continue)
        if not may_continue():
            raise StairsStopped("stop", "entry", "stopped looking for the top edge")
        det, why = await self.aligner.detect_drop_edge(prior)
        if det is None:
            self.alignment_note = f"descent refused: no usable floor placement, and {why}"
            self._changed()
            raise RuntimeError(f"alignment refused: the descent's anchor is unknown -- no usable floor placement, "
                               f"and {why}")
        new = reanchor_descent(plan, det)
        top = plan_flights(new)[0][1].edge_xy
        gap = math.hypot(new.entry_in_geometry[0] - top[0], new.entry_in_geometry[1] - top[1])
        line = (f"descent anchored on the detector's drop edge (no usable floor placement): exit_pose is "
                f"{gap:.2f} m from the top riser")
        logger.error("stairs: %s", line)
        self.fallbacks.append(line)
        self._changed()
        return new

    # --- internals: the level check, the flight lock, the walk ---------------------

    async def _capture_baseline(self, plan: StairsPlan) -> Optional[float]:
        """The level baseline (stairs_level), standing still at the entry,
        before anything moves. No odometry wired: None, and the level check
        is off (logged). No baseline: the staircase is refused."""
        if self._odometry is None:
            logger.warning("stairs (nav2): no attitude source wired -- the level check is OFF; arriving at the "
                           "step-off goal counts as level ground")
            return None
        samples: List[float] = []
        end = self._clock() + stairs_level.BASELINE_S
        while True:
            odom = fresh_odometry(self._odometry)
            if odom is not None:
                samples.append(math.degrees(odom.pitch))
            if self._clock() >= end:
                break
            await self._sleep(TICK_S)
        where = "the top" if plan.direction == "down" else "the entry"
        try:
            baseline, spread = level_baseline(samples, self.level_pitch_deg, where=where)
        except NoLevelBaseline as exc:
            raise RuntimeError(f"no level baseline at {where}: {exc}") from None
        logger.warning("stairs (nav2): level baseline %.1f deg at %s (spread %.1f deg, %d readings)",
                       baseline, where, spread, len(samples))
        return baseline

    def _new_watch(self) -> Optional[LevelWatch]:
        if self._odometry is None or self._baseline_deg is None:
            return None
        return LevelWatch(self._baseline_deg, level_pitch_deg=self.level_pitch_deg, hold_s=self.level_hold_s,
                          min_flight_s=stairs_level.FLIGHT_MIN_S, excursion_deg=stairs_level.EXCURSION_DEG)

    def _flight_budget_s(self, goals: List[StairsGoal], i: int) -> float:
        """A flight's own watchdog, from its first goal: its goals' length at
        the stairs speed x 2 + 5 s, and never less than the sum of their own
        time caps (each goal may dwell at its point: a heading goal never
        settles) plus the extensions'. Unverified on hardware."""
        length, prev, caps = EXTEND_MAX_M, self._pose(), 0.0
        for g in goals[i:]:
            if prev is not None:
                length += math.hypot(g.x - prev[0], g.y - prev[1])
            prev = (g.x, g.y)
            caps += g.max_s
            if g.kind != "flight":
                break
        by_speed = length / max(self.speed_mps or DEFAULT_SPEED_MPS, 0.05) * DEADLINE_FACTOR + DEADLINE_MARGIN_S
        return max(by_speed, caps + 2 * GOAL_MIN_S)

    def _lock(self, supervisor: Any, goal: Optional[StairsGoal], role: str, goals: List[StairsGoal],
              i: int) -> None:
        """The supervisor's flight lock (nav_supervisor.flight_lock): on a
        flight, forward only and the yaw a capped trim -- turns only on level
        ground."""
        if supervisor is None or not hasattr(supervisor, "flight_lock"):
            return
        lock = None
        if goal is not None and role in ("flight", "through", "step_off"):
            heading = goal.yaw
            if role == "step_off":
                prev = next((g for g in reversed(goals[:i]) if g.kind == "flight"), None)
                heading = prev.yaw if prev is not None else goal.yaw
                if abs(_wrap(goal.yaw - heading)) > math.radians(10.0):
                    logger.warning("stairs (nav2): %s turns off the flight's heading: no flight lock for it",
                                   goal.label)
                    heading = None
            if heading is not None:
                lock = (heading, self.flight_yaw_rate_max)
        try:
            supervisor.flight_lock = lock
        except Exception:  # noqa: BLE001
            logger.exception("stairs (nav2): setting the flight lock failed")

    async def _walk_watched(self, goal: StairsGoal, walk: WalkFn, watch: Optional[LevelWatch],
                            role: str) -> Tuple[Any, bool]:
        """walk(goal) with the level sampler beside it: (result, level held at
        some point while it walked). On a flight the sampler also stops the
        goal (`_stop_why`) when stuck, past the flight's watchdog or past a
        deferred E-Stop's deadline."""
        self._stop_why = None
        on_flight_role = role in ("flight", "through", "step_off")
        if self._deferred_estop:
            # A goal of the finish: only this one passes the latch.
            goal = dataclasses.replace(goal, command_id=f"{self._owner}-stairs-{uuid.uuid4().hex[:8]}")
            if self._safety is not None:
                self._safety.admit_stairs_finish_goal(goal.command_id)
        seen = False
        started = self._clock()
        progress: Dict[str, Any] = {"xy": None, "at": started}

        def sample() -> Optional[str]:
            nonlocal seen
            now = self._clock()
            odom = fresh_odometry(self._odometry) if self._odometry is not None else None
            if watch is not None and watch.update(odom, now) and role == "step_off":
                seen = True
            if not on_flight_role or not self._on_flight:
                return None
            if self._deferred_estop and self._finish_deadline is not None and now > self._finish_deadline:
                return "deadline: the E-Stop's walk to level ground did not reach it in time"
            if getattr(self, "_flight_deadline", None) is not None and now > self._flight_deadline:
                return "flight watchdog: the flight was not done in time"
            if odom is not None:
                try:
                    at_goal = self._within(self._position(), goal)
                except Exception:  # noqa: BLE001 -- unknown: not at the goal
                    at_goal = False
                if (at_goal or progress["xy"] is None
                        or math.hypot(odom.x - progress["xy"][0], odom.y - progress["xy"][1]) >= STUCK_M):
                    # Standing at the goal's point (a heading goal dwells
                    # there) is arrival, not stuck.
                    progress["xy"], progress["at"] = (odom.x, odom.y), now
                elif now - started >= STUCK_GRACE_S and now - progress["at"] > STUCK_S:
                    return f"stuck: under {STUCK_M * 100:.0f} cm travelled in {STUCK_S:g} s on the flight"
            return None

        async def sampler() -> None:
            while True:
                await self._sleep(TICK_S)
                why = sample()
                if why is not None and self._stop_why is None:
                    self._stop_why = why
                    logger.error("STAIRS (nav2): %s -- stopping %s", why, goal.label)
                    await self._stop_goal("stairs_stop")
                    return

        sample()
        task = asyncio.ensure_future(sampler())
        try:
            self._goal = goal
            result = await walk(goal)
        finally:
            task.cancel()
            try:
                await task
            except (asyncio.CancelledError, Exception):  # noqa: BLE001
                pass
        if self._stop_why is None:
            sample()
        if self._held_by_estop:
            raise _Hold(HELD_REASON)
        if self._stop_why is not None and self._on_flight:
            raise _Hold(self._stop_why)
        if role == "step_off" and (watch is None):
            # No level check wired: arrival counts, as before 2026-12-12.
            seen = True
        return result, seen

    def _judge(self, result: Any, goal: StairsGoal) -> Tuple[bool, Optional[str], Any]:
        outcome = getattr(result, "outcome", None) if not isinstance(result, tuple) else result[0]
        reason = getattr(result, "reason", None) if not isinstance(result, tuple) else result[1]
        position = (result[2] if isinstance(result, tuple) and len(result) > 2
                    else getattr(result, "position", None))
        if outcome == "arrived":
            return True, None, position
        if (reason or "").split(":", 1)[0] in STALL_REASONS and self._within(position, goal):
            logger.info("stairs (nav2): %s ended %s but within %.2f m: reached", goal.label, reason,
                        goal.tolerance_m)
            return True, None, position
        return False, reason or outcome, position

    def _mover_walk(self, distance: float) -> WalkFn:
        """A WalkFn that walks `distance` straight on through the drive
        (`mover`), whatever goal it is given: for steps Nav2 cannot make
        (closer than its xy tolerance). Stopped only by the level sampler's
        own stop (`_stop_why`): a deferred E-Stop still finishes to level."""
        async def walk(_goal: StairsGoal):
            from stair_align import Straight
            try:
                await self.mover.run_primitives(
                    (Straight(distance),), should_stop=lambda: "held" if self._held_by_estop else self._stop_why)
            except AlignmentStopped as exc:
                return ("failed", f"stopped: {exc}", self._position())
            except RuntimeError as exc:
                return ("failed", f"drive_failed: {exc}", self._position())
            return ("arrived", None, self._position())
        return walk

    def _past_edge(self, goal: StairsGoal, plan: StairsPlan) -> Optional[float]:
        """How far past the last edge of the flight it steps off the body's
        centre stands (geometry frame), for a step-off goal; None: no pose."""
        here = self._pose()
        if here is None:
            return None
        edge = _segments(plan)[goal.segment][1]
        return (here[0] - edge[0]) * math.cos(goal.yaw) + (here[1] - edge[1]) * math.sin(goal.yaw)

    def _move_stop(self, may_continue: Callable[[], bool], *,
                   finishing: bool = False) -> Callable[[], Optional[str]]:
        """The drive's stop check for every move it makes for this walk. A
        second E-Stop (held_on_flight) stops it at once, always: the robot
        holds standing where it is. `finishing`: the move is part of reaching
        level ground, so a deferred (first) E-Stop does not stop it."""
        def check() -> Optional[str]:
            if self._held_by_estop:
                return "held"
            if finishing and self._deferred_estop:
                return None
            return None if may_continue() else "stop"
        return check

    async def _clear_the_step(self, goal: StairsGoal, plan: StairsPlan, window: WalkOn,
                              may_continue: Callable[[], bool]) -> None:
        """Level, stepped off onto a turning landing (WALK-ON): the centre must
        stand window.min_m past the edge. Short of it (Nav2 stopped within its
        tolerance): the drive walks on, never past window.max_m; it cannot:
        hold standing."""
        past = self._past_edge(goal, plan)
        if past is None or past >= window.min_m - 1e-3:
            return
        need = window.min_m + TOP_UP_MARGIN_M - past
        if self.mover is None or past + need > window.max_m + 1e-9 or self._mover_failed:
            raise _Hold(f"{goal.label}: level, but the body's centre is {past:.2f} m past the edge, not "
                        f"{window.min_m:.2f} (the hind feet may be on the step) and the drive cannot walk on: "
                        "holding standing")
        from stair_align import Straight
        logger.warning("stairs (nav2): %s -- %.2f m past the edge, walking %.2f m on to clear the step", goal.label,
                       past, need)
        try:
            # Part of reaching level ground: a deferred E-Stop (whose finish
            # ends here, on level ground) does not stop it; a second E-Stop does.
            await self.mover.run_primitives(
                (Straight(need),),
                should_stop=self._move_stop(may_continue, finishing=True))
        except AlignmentStopped as exc:
            # The hind feet may still be on the step: never a level-ground
            # stop (which may lie the robot down) -- hold standing.
            raise _Hold(f"{goal.label}: stopped ({exc}) while clearing the step, {past:.2f} m past the edge: "
                        "holding standing") from None
        except RuntimeError as exc:
            raise _Hold(f"{goal.label}: the drive did not walk on to clear the step ({exc}): holding standing") from None
        past = self._past_edge(goal, plan)
        if past is not None and past < window.min_m - 0.05:
            raise _Hold(f"{goal.label}: still only {past:.2f} m past the edge after walking on: holding standing")

    async def _extend(self, goal: StairsGoal, walk: WalkFn, watch: Optional[LevelWatch],
                      may_continue: Callable[[], bool], plan: Optional[StairsPlan] = None,
                      window: Optional[WalkOn] = None) -> bool:
        """Not level yet at the step-off goal: walk straight on in
        EXTEND_STEP_M steps, up to EXTEND_MAX_M, each only if the zones allow
        it. True once level is seen while walking one. Onto a turning landing
        (`window`): no goal past window.max_m -- the body's front stays
        FRONT_CLEAR_M off the far side -- and none at all once there."""
        ext = 0.0
        while ext < EXTEND_MAX_M - 1e-9:
            ext = min(EXTEND_MAX_M, ext + EXTEND_STEP_M)
            here = self._pose()
            fx, fy = (here[0], here[1]) if here is not None else (goal.x, goal.y)
            reach = EXTEND_STEP_M + NAV2_XY_TOLERANCE_M
            step_walk = walk
            if window is not None and plan is not None:
                past = self._past_edge(goal, plan)
                if past is None:
                    return False
                room = window.max_m - past
                if self.mover is not None and not self._mover_failed:
                    # The drive walks exactly the step (Nav2 would stop its
                    # tolerance short of a goal this close), never past the
                    # window.
                    reach = min(EXTEND_STEP_M, room)
                    if reach < 0.03:
                        logger.error("stairs (nav2): not level %.2f m past the edge -- the landing's limit is "
                                     "%.2f m", past, window.max_m)
                        return False
                    step_walk = self._mover_walk(reach)
                else:
                    reach = min(reach, room)
                    if reach <= NAV2_XY_TOLERANCE_M + 0.02:
                        # Nav2 would not move (inside its tolerance) or the
                        # far side is too close: hold standing here.
                        logger.error("stairs (nav2): not level %.2f m past the edge -- the landing's limit is "
                                     "%.2f m", past, window.max_m)
                        return False
            g = dataclasses.replace(goal, x=fx + reach * math.cos(goal.yaw), y=fy + reach * math.sin(goal.yaw),
                                    label=f"{goal.label} (+{ext:.2f} m, to level ground)")
            problem = self._zone_problem([g], (fx, fy))
            if problem is not None:
                logger.error("stairs (nav2): not level at %s, and walking on is refused by the zones: %s",
                             goal.label, problem)
                return False
            if not self._deferred_estop and not may_continue():
                raise StairsStopped("stop", "flight", f"before {g.label}")
            logger.warning("stairs (nav2): not level at %s yet -- walking %.2f m straight on", goal.label, ext)
            result, seen = await self._walk_watched(g, step_walk, watch, "step_off")
            arrived, reason, _position = self._judge(result, g)
            if not arrived:
                if not self._deferred_estop and not may_continue():
                    raise StairsStopped("stop", "flight", f"{g.label}: {reason}")
                raise _Hold(f"{g.label} ended {reason}, not level")
            if seen:
                return True
        return False

    def _where(self, goal: StairsGoal, sent_any: bool, plan: StairsPlan) -> str:
        """Where a stop while walking towards `goal` leaves the robot (StairsStopped.where)."""
        if not sent_any:
            return "entry"
        if goal.kind == "align":
            here = self._pose()
            if here is not None and math.hypot(here[0] - plan.entry_xy[0],
                                               here[1] - plan.entry_xy[1]) <= ENTRY_TOLERANCE_M:
                return "entry"
            return "landing"
        if goal.kind == "flight" or self._on_flight:
            return "flight"
        return "landing"

    @staticmethod
    def _within(position, goal: StairsGoal) -> bool:
        if position is None or getattr(position, "quality", "lost") == "lost":
            return False
        x, y = getattr(position, "x_m", None), getattr(position, "y_m", None)
        if type(x) not in (int, float) or type(y) not in (int, float) or not (math.isfinite(x) and math.isfinite(y)):
            return False
        return math.hypot(x - goal.x, y - goal.y) <= goal.tolerance_m


def _roles(goals: List[StairsGoal]) -> List[str]:
    """Each goal's part in the walk: "flight" (on a flight), "step_off" (the
    first goal off a flight: level ground is confirmed while walking it),
    "through" (the middle of a landing too short to stand on, with a flight
    right after: still on the stairs, no level gate) or "level" (level ground:
    the align, a line-up, the exit). The last flight's goal before the exit,
    with no clear goal between (STAIRS_CLEAR_TOP_M=0), stays "flight"."""
    roles: List[str] = []
    for i, g in enumerate(goals):
        if g.kind == "flight":
            roles.append("flight")
            continue
        after_flight = i > 0 and roles[i - 1] in ("flight", "through")
        nxt = goals[i + 1] if i + 1 < len(goals) else None
        if after_flight and g.kind != "exit" and nxt is not None and nxt.kind == "flight":
            roles.append("through")
        elif after_flight and g.kind != "exit":
            roles.append("step_off")
        else:
            roles.append("level")
    return roles


def _takes(fn: Any, name: str) -> bool:
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


def build_nav2_stairs(config, *, position, switch_floor, active_floor, zone_check, pin_avoidance,
                      nav, link=None, safety=None, odometry=None, adapter=None, voice=None,
                      publish=None, aligner=None, mover=None) -> Optional[Nav2StairsTraversal]:
    """The nav2 stairs walk, or None with STAIRS_ENABLED off.

    `safety`, `odometry` (stairs_wiring.make_odometry), `adapter` (its
    set_state; its state guard is set to the walk's), `voice` and `publish`
    give it the stairs safety of spec 2026-12-12: the level check, the
    deferred E-Stop and the hold. main attaches it to the sender."""
    if not getattr(config, "stairs_enabled", False):
        return None
    speed = getattr(config, "stairs_climb_speed_mps", None)
    traversal = Nav2StairsTraversal(
        position=lambda: position.get_position() if position is not None else None,
        switch_floor=switch_floor, active_floor=active_floor, zone_check=zone_check,
        pin_avoidance=pin_avoidance, nav=nav, link=link, enabled=True,
        clear_m=getattr(config, "stairs_clear_top_m", CLEAR_M), speed_mps=speed,
        safety=safety, odometry=odometry,
        set_state=getattr(adapter, "set_state", None) if adapter is not None else None,
        voice=voice, publish=publish,
        level_pitch_deg=getattr(config, "stairs_level_pitch_deg", stairs_level.LEVEL_PITCH_DEG),
        level_hold_s=getattr(config, "stairs_level_hold_s", stairs_level.LEVEL_HOLD_S),
        flight_yaw_rate_max=getattr(config, "stairs_flight_yaw_rate_max", FLIGHT_YAW_RATE_MAX),
        aligner=aligner, mover=mover,
        level_at_m=getattr(config, "stairs_level_at_m", LEVEL_AT_M),
    )
    if adapter is not None:
        adapter.state_guard = traversal.state_refusal
    logger.warning("STAIRS_ENABLED with STAIRS_MODE=nav2: staircases are walked with Nav2 goals on the centre "
                   "line every %.1f m, capped at %s m/s (STAIRS_CLIMB_SPEED_MPS), %.2f m past the end; "
                   "level check %s, yaw on a flight capped at %.2f rad/s",
                   traversal.spacing_m, speed, traversal.clear_m, "on" if odometry is not None else "OFF",
                   traversal.flight_yaw_rate_max)
    return traversal


def choose_stairs(config, *, controller: Callable[[], Any], nav2: Callable[[], Any],
                  hybrid: Optional[Callable[[Any], Any]] = None) -> Tuple[Any, Any]:
    """(stairs controller, walk the host drives) by STAIRS_MODE. "controller":
    (controller, None). "nav2": (None, nav2 walk). "hybrid" (the default):
    (controller, hybrid walk over it) -- the controller is returned for its
    restart recovery; the hybrid is what the sender and the executor use.
    Either is None with STAIRS_ENABLED off."""
    mode = getattr(config, "stairs_mode", "hybrid")
    if mode == "controller":
        return controller(), None
    if mode == "hybrid" and hybrid is not None:
        c = controller()
        return c, (hybrid(c) if c is not None else None)
    # nav2: the controller is built only as the line-up's mover (its
    # run_primitives over the bridge's drive channel, LINE-UP) -- it never
    # walks a flight here, and the walk's own state guard is the adapter's.
    mover = controller()
    walk = nav2()
    if walk is not None and walk.mover is None and mover is not None:
        walk.mover = mover
    return None, walk


__all__ = ["Nav2StairsTraversal", "StairsGoal", "build_nav2_stairs", "centreline_goals", "choose_stairs"]
