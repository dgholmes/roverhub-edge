"""The Stairs mission step (schema 0.0.21): everything the bridge checks before
a flight of stairs, and the one place a flight would be walked.

Hand-off: docs/superpowers/specs/2026-11-06-stairs-climbing-handoff.md.

WHAT THE SDK OFFERS (vendored dobot_quad_sdk v1.3.0, read 2026-11-12)
----------------------------------------------------------------------
No stair primitive for a point-foot quad. The quad's states (VALID_STATES,
docs/docs/api/high_level.md §2.5.1) have no stairs mode; the only motion that
covers ground is line_walk / velocity_sequence (3 m per call since v1.0.6). The
wheel robot has a `climb` state (high_level/python/dobot_quad/robot_client.py
`climb()`, VALID_WHEEL_STATES), which the API reference does not even list and
nobody has measured; both of our robots are point-foot.

What the operator showed on 2026-11-29 is that plain `walk` climbs these
stairs when someone steers: the robot was driven up and down PICT Square's
2F-3F switchback from the console (speed ratio 10, forward 0.64, ~170 yaw
corrections). So the hook (`StairsTraversal`) now has a real filling for a
point-foot quad: `stairs_controller.StairsController` (spec 2026-12-10
multi-floor and stairs, §7 and §8.3) holds one velocity sequence per flight,
steers on the robot's yaw, ends a flight on the IMU, turns only on landings,
switches floor at the end, and owns the operator's stairs safety rules
(finish to level ground, then stop; else safe stop -- `ready` -- and call for help).
It is used only with STAIRS_ENABLED=true (default false); otherwise
`NoStairsTraversal` refuses every flight as `stairs_not_supported_by_sdk`, as
before, and wheel robots are refused either way. Unverified on hardware: see
roverhub-edge/docs/guides/23-stairs-missions.md before anyone turns it on.

A step names either a stairs zone (`zoneId`, a single same-floor flight, 0.0.21)
or a whole staircase between two floors (`staircaseId`, 0.0.45: the bridge's
own staircases.json, `plan_for_staircase`; descent = the path reversed). A
staircase outside the site's limits (`climbable_reason()`) is refused as
`stairs_not_climbable` before anything moves.

THE STEP, IN ORDER (`run_stairs`)
--------------------------------
Nothing moves until every check that can fail without moving has passed:

  1. the zone is one of this bridge's stairs zones (nav_zones, its own file --
     never the step's word);                              stairs_zone_unknown
  2. the battery allows new work (SafetyManager.battery_rejection, tier
     "new_work", as any new work);                low_battery / battery_unknown
  3. the legs read `normal` or `x`. On `unknown` the step is refused: a toggle
     on an unknown configuration is a coin flip.            leg_config_unknown
  4. the robot is localised (quality "localized", freshness "live") and stands
     at the entry landing, facing the flight, within ENTRY_TOLERANCE_M and
     ENTRY_HEADING_TOLERANCE_DEG;             not_localised / not_at_stairs_entry
  5. this bridge can walk a flight at all (the traversal hook). Checked last
     among the still checks and BEFORE any leg switch, so a flight that will be
     refused never switches the legs first.          stairs_not_supported_by_sdk
Then the steps that move, each through the mission's own command path (so the
safety gate, the owner check and E-Stop apply to them like any step):
  6. legs `x`: stand (balance_stand, where the switch was measured) if not
     already, CHANGE_MODE once, and wait up to LEG_SWITCH_TIMEOUT_S for the
     detector to read `normal`; otherwise the step fails and the run does not
     go on to the stairs.                  leg_switch_failed / leg_config_unchanged
     Then check 4 again: the switch lies down and stands up in place.
  7. walk the flight or staircase (the hook).

A take-over or a stop before the hook ends the attempt "cancelled"; the runner
redoes the whole step after a resume, which re-reads the legs -- so a resumed
step switches only on a fresh `x` reading, never on what it decided before.
E-Stop is the runner's to see (the latch), and a CHANGE_MODE already sent is
not cancellable (dobot_adapter tracks motions, not change_mode); the wait for
the detector wakes on the stop.

Once the hook is walking, a stop is the controller's: on a flight it finishes
to level ground first. It ends the traversal with `StairsStopped(trigger,
where)`, which becomes the step's outcome:
  where "entry"    still within 0.3 m of the first flight: "cancelled", and
                   the runner may redo the step from the entry as before;
  where "landing"  on an intermediate landing: "failed" stairs_interrupted --
                   level ground but mid-staircase; a redo would fail check 4,
                   so the run ends (aborted/stairsInterrupted) rather than
                   pretend to resume (program_runner NOT_REDOABLE) -- unless
                   the walker can go on from there (RESUME ON A LANDING);
  where "flight"   a safe stop, released by a take-over or a stop: "failed"
                   stairs_safe_stopped (failed/stairsSafeStopped).
A stop that meets the last flight's end completes the staircase: the step is
"done" and the pause or stop applies before the next step. An E-Stop during a
Stairs step still ends the run `estop` (program_runner.run_flight), but only
once the controller has reached level ground.

RESUME ON A LANDING (2026-12-14, PICT 2F<->3F: a descent walked flight 1 to
the mid landing, the line-up for flight 2 refused goal_does_not_fit, the run
ended and the robot had to be carried down). A walker that stops or fails
standing on level ground on a landing of the staircase, past a flight it
finished and before the next one -- a line-up refused, a goal Nav2 could not
reach, a take-over or a stop there -- raises `StairsLandingStop` carrying a
`StairsResume`: the plan it walked (the SAME object: a descent re-anchored on
its drop edge, the odometry carry from where the last flight ended), the
flight it stopped before, and its own state (the goals and where it was in
them; the controller's odometry frame). Never on a flight, never for an
E-Stop, never past the last flight. The step answers "paused" with that
resume (`StairsPaused.resume`); program_runner pauses the run as blocked
(pause_reason "stairs: landing N: ..."), the robot handed back standing, and
on Resume calls the step again with it: run_stairs then skips every entry
check and the walker goes on AT THE FLIGHT IT STOPPED BEFORE -- the landing's
line-up re-run from wherever the robot stands now (a person may have moved
it), no entry check, no flight walked again, no floor switched again. All
three STAIRS_MODEs (controller, nav2, hybrid). Stop mission while paused ends
the run as before.

Imports nothing from shared.schemas, so a device whose shared/ predates 0.0.21
still imports the bridge (it just never sees a Stairs step); a staircase is
read duck-typed, so one older than 0.0.45 imports it too.
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Dict, NamedTuple, Optional, Protocol, Tuple

logger = logging.getLogger("robot_bridge.stairs_step")

# --- reasons ---------------------------------------------------------------------
#
# The step's own reason (snake_case, like a route leg's), logged on the step, and
# what the run ends with (camelCase, as the console's runReasons.ts words it).

STAIRS_NOT_SUPPORTED_BY_SDK = "stairs_not_supported_by_sdk"
STAIRS_ZONE_UNKNOWN = "stairs_zone_unknown"
LEG_CONFIG_UNKNOWN = "leg_config_unknown"
LEG_CONFIG_UNCHANGED = "leg_config_unchanged"
LEG_SWITCH_FAILED = "leg_switch_failed"
NOT_LOCALISED = "not_localised"
NOT_AT_STAIRS_ENTRY = "not_at_stairs_entry"
LOW_BATTERY = "low_battery"
BATTERY_UNKNOWN = "battery_unknown"
STAIRS_FAILED = "stairs_failed"
# The staircase controller (stairs_controller.py, multi-floor stairs 2026-12-10):
STAIRCASE_UNKNOWN = "staircase_unknown"
STAIRS_NOT_CLIMBABLE = "stairs_not_climbable"
# Stopped on an intermediate landing of a staircase (a take-over, a pause): the
# robot is on level ground but mid-staircase, and a redo would fail the entry
# check, so the run ends rather than pretend it can resume.
STAIRS_INTERRUPTED = "stairs_interrupted"
# Safe stop on a flight (spec 2026-12-10 section 7): holding standing, calling
# for help, until someone takes control or the run is stopped.
STAIRS_SAFE_STOPPED = "stairs_safe_stopped"
# Paused on a landing mid-staircase, to go on from there (RESUME ON A LANDING):
# the step's reason reads "stairs: landing N: ...". The run pauses; were it to
# end on it, it ends as an interruption.
STAIRS_LANDING_PAUSED = "stairs"

# step reason -> (run result, run end reason). Battery aborts, as a low battery
# ends any run; the rest fail the run. An unknown reason fails it commandFailed.
STAIRS_RUN_END: Dict[str, Tuple[str, str]] = {
    STAIRS_NOT_SUPPORTED_BY_SDK: ("failed", "stairsNotSupported"),
    STAIRS_ZONE_UNKNOWN: ("failed", "stairsZoneUnknown"),
    LEG_CONFIG_UNKNOWN: ("failed", "legConfigUnknown"),
    LEG_CONFIG_UNCHANGED: ("failed", "legConfigUnchanged"),
    # Standing or CHANGE_MODE itself failed (the gate refused it, the SDK
    # said no): a command failed, the legs were never shown not to move.
    LEG_SWITCH_FAILED: ("failed", "commandFailed"),
    NOT_LOCALISED: ("failed", "notLocalised"),
    NOT_AT_STAIRS_ENTRY: ("failed", "notAtStairsEntry"),
    LOW_BATTERY: ("aborted", "lowBattery"),
    BATTERY_UNKNOWN: ("aborted", "batteryUnknown"),
    STAIRS_FAILED: ("failed", "commandFailed"),
    STAIRCASE_UNKNOWN: ("failed", "stairsZoneUnknown"),
    STAIRS_NOT_CLIMBABLE: ("failed", "stairsNotSupported"),
    STAIRS_INTERRUPTED: ("aborted", "stairsInterrupted"),
    STAIRS_SAFE_STOPPED: ("failed", "stairsSafeStopped"),
    STAIRS_LANDING_PAUSED: ("aborted", "stairsInterrupted"),
}

# A redo of the step after a pause cannot work from these: the robot is not at
# the entry any more (program_runner.run_flight ends the run instead).
NOT_REDOABLE = (STAIRS_INTERRUPTED, STAIRS_SAFE_STOPPED)
_DEFAULT_RUN_END = ("failed", "commandFailed")

# What START_MISSION refuses a program with, before anything moves.
REJECTED_STAIRS_ZONE_UNKNOWN = "REJECTED_STAIRS_ZONE_UNKNOWN"
REJECTED_STAIRS_NOT_SUPPORTED = "REJECTED_STAIRS_NOT_SUPPORTED"

# The safety gate's battery codes, as this step's reasons.
_BATTERY_REASON = {
    "REJECTED_LOW_BATTERY": LOW_BATTERY,
    "REJECTED_BATTERY_CRITICAL": LOW_BATTERY,
    "REJECTED_BATTERY_UNKNOWN": BATTERY_UNKNOWN,
}


def stairs_run_end(reason: Optional[str]) -> Tuple[str, str]:
    """(run result, run end reason) for a step that did not finish. The text
    before a ":" picks the row ("stairs_failed: <sdk error>" -> stairs_failed)."""
    key = (reason or "").split(":", 1)[0].strip()
    return STAIRS_RUN_END.get(key, _DEFAULT_RUN_END)


# --- tolerances ------------------------------------------------------------------

# How close to the entry landing, and how square to the flight, the robot must
# stand. Tighter than a route leg's 0.5 m: a straight walk up a flight from
# 0.3 m to one side already meets the banister on a narrow stair. Policy, not
# measurement -- revisit with the first tethered climb.
ENTRY_TOLERANCE_M = 0.3
ENTRY_HEADING_TOLERANCE_DEG = 10.0
# Hand-off item 5: a switch takes ~6 s on rover-pi; no reading after 10 s is a
# failed switch, and the run does not go on to the stairs.
LEG_SWITCH_TIMEOUT_S = 10.0
LEG_POLL_S = 0.25
# Facing the flight (2026-12-11): Nav2 parks the robot at the foot at whatever
# heading its path ended on -- rover-jetson stood 0.25 m from the entry but 17
# deg off, and the step was refused notAtStairsEntry. At the entry (within
# ENTRY_TOLERANCE_M) but turned more than ENTRY_HEADING_TOLERANCE_DEG, the step
# turns on the spot to face the flight (ROTATE, through the run's own gate),
# at most FACE_TRIES times, waiting FACE_SETTLE_S for the position to follow.
# More than FACE_MAX_DEG off is not "at the entry facing the wrong way": it is
# refused as before.
FACE_TRIES = 2
# Walked with Nav2 (2026-12-11, the operator's call): the first goal is the foot
# of the flight, facing up it, so Nav2 itself brings the robot there and turns
# it. The step then only asks for a live fix within NAV2_ENTRY_TOLERANCE_M of
# the entry -- no heading rule, no turn on the spot. On 23:18 it was refused
# 0.33 m and 4 deg from the entry, 3 cm outside the controller's 0.30 m.
NAV2_ENTRY_TOLERANCE_M = 3.0
FACE_SETTLE_S = 1.0
FACE_MAX_DEG = 120.0
FACE_MIN_TURN_DEG = 3.0
# Where a switch was measured to work from (hand-off: "works from balance_stand").
SWITCH_FROM_STATE = "balance_stand"


# --- the plan --------------------------------------------------------------------


@dataclass(frozen=True)
class StairsPlan:
    """One flight as the bridge will walk it, from its own zones file."""

    zone_id: str
    zone_name: str
    direction: str  # "up" | "down"
    entry_xy: Tuple[float, float]
    # Which way the robot faces to walk it, anticlockwise from map +x.
    heading_rad: float
    length_m: float
    speed_ratio: int
    lower_floor: Optional[int]
    upper_floor: Optional[int]
    # A whole staircase (StairsStep.staircaseId, schema 0.0.45): the segments
    # in TRAVEL order, each (kind, start_xyz, end_xyz) with start and end in
    # travel order too (descent = the path reversed), in the LOWER floor's
    # frame. Empty for a zone's single flight (the controller makes one).
    path: Tuple[Tuple[str, Tuple[float, float, float], Tuple[float, float, float]], ...] = ()
    staircase_id: Optional[str] = None
    # Where the robot stands at the entry, in the GEOMETRY (lower) frame, when
    # that is not the frame it is localised in -- a descent starts on the
    # upper floor. None: the robot's own map frame is the geometry frame.
    entry_in_geometry: Optional[Tuple[float, float, float]] = None
    # Going up: the staircase's exit_pose (UPPER floor frame), where the
    # robot is placed on the upper floor's map after the last flight.
    exit_pose: Optional[Tuple[float, float, float]] = None
    # Each segment's (width_m, steps) in TRAVEL order, as `path` (2026-12-12:
    # the alignment's prior and the flights' masks). Empty: unknown.
    segment_meta: Tuple[Tuple[Optional[float], Optional[int]], ...] = ()
    # The lower floor's frame in the upper floor's: (x, y, yaw) of the lower
    # origin there, from the building's placements when BOTH floors' are
    # usable (floors.usable_for_pose); None: unknown (lower_to_upper).
    upper_from_lower: Optional[Tuple[float, float, float]] = None
    # How a descent's entry_in_geometry was found (DESCENT ANCHOR in
    # plan_for_staircase): "placement" (exact), "detector" (the drop edge
    # the stairs detector confirmed, stairs_alignment.resolve_descent_anchor),
    # "assumed" (exit_pose taken to stand AT the top riser -- the gap is
    # unknown; every walker refuses to walk down on it). "" for a plan built
    # by hand: its anchor is what it says.
    anchor_source: str = ""

    @property
    def start_floor(self) -> Optional[int]:
        return self.lower_floor if self.direction == "up" else self.upper_floor

    @property
    def end_floor(self) -> Optional[int]:
        return self.upper_floor if self.direction == "up" else self.lower_floor

    def lower_to_upper(self, pose: Tuple[float, float, float]) -> Optional[Tuple[float, float, float]]:
        """A lower-floor (geometry) pose in the upper floor's frame, through
        the placements; None when they are not known."""
        if self.upper_from_lower is None:
            return None
        return compose(self.upper_from_lower, pose)


def _xyz(value: Any) -> Tuple[float, float, float]:
    """A StairSegment's start_xyz / end_xyz: a sequence, or an object with x/y/z."""
    if isinstance(value, (list, tuple)):
        x, y = float(value[0]), float(value[1])
        z = float(value[2]) if len(value) > 2 else 0.0
        return (x, y, z)
    return (float(getattr(value, "x", getattr(value, "x_m", 0.0))),
            float(getattr(value, "y", getattr(value, "y_m", 0.0))),
            float(getattr(value, "z", getattr(value, "z_m", 0.0))))


def _pose(value: Any) -> Tuple[float, float, float]:
    """A Pose2D {x_m, y_m, yaw_rad} (or a dict of it) as (x, y, yaw)."""
    get = value.get if isinstance(value, dict) else (lambda k, d=None: getattr(value, k, d))
    return (float(get("x_m", get("x", 0.0))), float(get("y_m", get("y", 0.0))),
            float(get("yaw_rad", get("yaw", 0.0))))


def _reverse(angle: float) -> float:
    return math.atan2(-math.sin(angle), -math.cos(angle))


def compose(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Pose `b` (in a's frame) in the frame `a` is expressed in."""
    c, s = math.cos(a[2]), math.sin(a[2])
    yaw = a[2] + b[2]
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(yaw), math.cos(yaw)))


def invert(a: Tuple[float, float, float]) -> Tuple[float, float, float]:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), math.atan2(math.sin(-a[2]), math.cos(-a[2])))


def upper_from_lower(placements: Any, lower: Optional[int], upper: Optional[int]
                     ) -> Tuple[Optional[Tuple[float, float, float]], str]:
    """(the lower floor's frame in the upper's, None) from the building's
    `placements` ({floor index: floors.Placement or a FloorPlacement dict}),
    or (None, why not): no placements, a floor missing, or one not usable for
    a pose (floors.usable_for_pose: confirmed, or proposed with method
    same_source; never stale)."""
    if placements is None or lower is None or upper is None:
        return None, "no building placements"
    try:
        from floors import Placement, floor_to_floor, placement_of, usable_for_pose
    except ImportError as exc:  # pragma: no cover
        return None, f"floors cannot load ({exc})"
    got = {}
    for index in (lower, upper):
        raw = placements.get(index) if hasattr(placements, "get") else None
        try:
            placement = raw if isinstance(raw, Placement) else placement_of(index, raw)
        except Exception as exc:  # noqa: BLE001 -- a bad record is not usable
            return None, f"floor {index}'s placement cannot be read ({exc})"
        if placement is None and index == 0:
            placement = Placement.identity()
        why = usable_for_pose(index, placement)
        if why is not None:
            return None, why
        got[index] = placement
    return floor_to_floor(got[lower], got[upper], 0.0, 0.0, 0.0), "placement"


def plan_for_staircase(step: Any, staircase: Any, placements: Any = None) -> StairsPlan:
    """The plan for `step` over a whole `staircase` (schema 0.0.45 Staircase:
    lower_floor, upper_floor, path [StairSegment...] bottom -> top in the lower
    floor's frame, entry_pose in the lower frame, exit_pose in the upper).
    Duck-typed, so a bridge whose shared/ predates 0.0.45 still imports this.

    Up: entry at entry_pose, facing its yaw; the geometry frame is the frame
    the robot is localised in. Down: the path reversed; entry at exit_pose
    facing back down the stairs (its yaw + pi), localised in the UPPER frame,
    so the robot's pose in the geometry frame is anchored at the top of the
    last flight facing down it (call, 2026-12-10: exit_pose is "level, past the
    last riser").

    DESCENT ANCHOR (2026-12-12). exit_pose is NOT at the top riser: on PICT
    it stands 0.6 m past it. With the building's `placements` usable for
    both floors, the entry pose is carried from the upper floor's frame into
    the lower's exactly (`entry_in_geometry`, anchor_source "placement").
    Without, the top riser is ASSUMED (anchor_source "assumed", logged), and
    each walker must confirm the drop edge with the stairs detector before it
    walks down (stairs_alignment.resolve_descent_anchor), or refuse at the
    top -- dead reckoning from a guessed anchor would put a landing's turns
    that far off. `upper_from_lower` (going up: the floor switch's guess at
    the top, and the exit) comes from the same placements."""
    segments = []
    meta = []
    for seg in getattr(staircase, "path", None) or ():
        kind = str(getattr(seg, "kind", "flight"))
        segments.append((kind, _xyz(seg.start_xyz), _xyz(seg.end_xyz)))
        width, steps = getattr(seg, "width_m", None), getattr(seg, "steps", None)
        meta.append((float(width) if isinstance(width, (int, float)) else None,
                     int(steps) if isinstance(steps, int) and not isinstance(steps, bool) else None))
    if not segments:
        raise ValueError("the staircase has no segments")
    up = step.direction == "up"
    if up:
        entry = _pose(staircase.entry_pose)
        path = tuple(segments)
        meta_travel = tuple(meta)
        geometry_entry = None
        upper_exit = _pose(staircase.exit_pose)
    else:
        exit_pose = _pose(staircase.exit_pose)
        entry = (exit_pose[0], exit_pose[1], _reverse(exit_pose[2]))
        path = tuple((kind, end, start) for kind, start, end in reversed(segments))
        meta_travel = tuple(reversed(meta))
        upper_exit = None
    lower, upper = getattr(staircase, "lower_floor", None), getattr(staircase, "upper_floor", None)
    frame, frame_why = upper_from_lower(placements, lower, upper)
    anchor_source = ""
    if not up:
        first = path[0]
        top = (first[1][0], first[1][1], math.atan2(first[2][1] - first[1][1], first[2][0] - first[1][0]))
        if frame is not None:
            geometry_entry = compose(invert(frame), entry)
            anchor_source = "placement"
            gap = math.hypot(geometry_entry[0] - top[0], geometry_entry[1] - top[1])
            logger.info("stairs: descent of %s anchored through the placements: exit_pose is %.2f m from the top "
                        "riser", staircase.staircase_id, gap)
        else:
            geometry_entry = top
            anchor_source = "assumed"
            logger.error("stairs: descent of %s: no usable placement (%s) -- exit_pose ASSUMED to stand at the top "
                         "riser until the stairs detector confirms the drop edge", staircase.staircase_id, frame_why)
    length = sum(math.hypot(e[0] - s[0], e[1] - s[1]) for _k, s, e in path)
    label = getattr(staircase, "label", None) or staircase.staircase_id
    return StairsPlan(
        zone_id=staircase.staircase_id, zone_name=label, direction=step.direction,
        entry_xy=(entry[0], entry[1]), heading_rad=entry[2], length_m=length,
        speed_ratio=int(getattr(step, "speedRatio", 30) or 30),
        lower_floor=getattr(staircase, "lower_floor", None), upper_floor=getattr(staircase, "upper_floor", None),
        path=path, staircase_id=staircase.staircase_id, entry_in_geometry=geometry_entry,
        exit_pose=upper_exit, segment_meta=meta_travel, upper_from_lower=frame, anchor_source=anchor_source,
    )


def plan_for(step: Any, zone: Any) -> StairsPlan:
    """The plan for `step` over `zone` (a nav_zones.Zone with `stairs`)."""
    s = zone.stairs
    up = step.direction == "up"
    heading = s.ascent_heading_rad if up else math.atan2(-math.sin(s.ascent_heading_rad),
                                                         -math.cos(s.ascent_heading_rad))
    return StairsPlan(
        zone_id=zone.zone_id, zone_name=zone.name, direction=step.direction,
        entry_xy=s.bottom if up else s.top, heading_rad=heading,
        length_m=s.walk_length_m, speed_ratio=int(step.speedRatio),
        lower_floor=s.lower_floor, upper_floor=s.upper_floor,
    )


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def entry_problem(plan: StairsPlan, position: Any, *, tolerance_m: Optional[float] = None,
                  check_heading: bool = True) -> Optional[str]:
    """None when `position` (a RobotPosition) is a live, localised fix at the
    plan's entry landing, facing the flight; else the reason, with what was
    measured after a ":"."""
    if position is None:
        return f"{NOT_LOCALISED}: no position"
    quality = getattr(position, "quality", None)
    freshness = getattr(position, "freshness", None)
    if quality != "localized" or freshness != "live":
        return f"{NOT_LOCALISED}: position is {quality}/{freshness}"
    values = [getattr(position, name, None) for name in ("x_m", "y_m", "heading_deg")]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        return f"{NOT_LOCALISED}: position is not a finite pose"
    x, y, heading_deg = values
    off_m = math.hypot(x - plan.entry_xy[0], y - plan.entry_xy[1])
    off_deg = abs(_wrap_deg(heading_deg - math.degrees(plan.heading_rad)))
    limit_m = ENTRY_TOLERANCE_M if tolerance_m is None else tolerance_m
    if off_m > limit_m or (check_heading and off_deg > ENTRY_HEADING_TOLERANCE_DEG):
        return (f"{NOT_AT_STAIRS_ENTRY}: {off_m:.2f} m and {off_deg:.0f} deg from the "
                f"{'bottom' if plan.direction == 'up' else 'top'} landing of {plan.zone_name}")
    return None


# --- the hook --------------------------------------------------------------------


class StairsTraversal(Protocol):
    """How this bridge walks a flight. The one hook a real stair motion fills."""

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        """None when this robot type can walk a flight, else the reason."""
        ...

    async def traverse(self, plan: StairsPlan) -> None:
        """Walk the flight, legs already normal and the robot at the entry.
        Must go through the adapter's TRACKED motions (dobot_adapter
        _run_motion) so E-Stop and a take-over cancel it; split anything over
        the SDK's 3 m per call; restore the speed % it changed. Raises on
        failure (SdkExecutionError)."""
        ...


class NoStairsTraversal:
    """The SDK has no stair motion for a point-foot robot (module docstring), so
    every flight is refused. Replace this, not run_stairs, when one exists."""

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        return STAIRS_NOT_SUPPORTED_BY_SDK

    async def traverse(self, plan: StairsPlan) -> None:
        raise RuntimeError(STAIRS_NOT_SUPPORTED_BY_SDK)


class StairsStopped(Exception):
    """A traversal that ended on a stop request rather than at the top or
    bottom (stairs_controller.py). `where`:

      "entry"    stopped where it stood, within ENTRY_LEVEL_M of the first
                 flight: the step can be redone from the entry
      "landing"  on an intermediate landing (or just off it): level ground,
                 but mid-staircase -- the run cannot redo the step from here
      "flight"   a safe stop on a flight, released by a take-over or a stop
    """

    def __init__(self, trigger: str, where: str, detail: str = "") -> None:
        super().__init__(f"{trigger} ({where}){': ' + detail if detail else ''}")
        self.trigger = trigger
        self.where = where
        self.detail = detail


# --- the step --------------------------------------------------------------------


@dataclass(frozen=True)
class StairsResume:
    """Where a Stairs step stopped on a landing, to go on from (RESUME ON A
    LANDING). Opaque to everything but the walker that made it."""

    plan: StairsPlan
    # The plan segment (travel order) of the flight the robot stopped before,
    # and the landing's (its segment index + 1, as the logs number landings).
    flight_segment: int
    landing: int
    # The walker's own: where it was and what it had (goals, odometry frame).
    state: Dict[str, Any]
    # The traversal that made it: only it can go on from it.
    walker: Any = None


class StairsLandingStop(StairsStopped):
    """A walker stopped (or failed) standing on level ground on a landing,
    with a flight still ahead, and can go on from there: `resume`."""

    def __init__(self, trigger: str, detail: str, resume: StairsResume) -> None:
        super().__init__(trigger, "landing", detail)
        self.resume = resume


def landing_pause_reason(stop: StairsLandingStop) -> str:
    """The step's (and the paused run's) reason: "stairs: landing N: ...",
    a line-up's refusal read as one."""
    detail = (stop.detail or stop.trigger).strip()
    if detail.startswith("alignment refused: "):
        detail = "line-up refused: " + detail[len("alignment refused: "):]
    return f"{STAIRS_LANDING_PAUSED}: landing {stop.resume.landing}: {detail}"


class StairsOutcome(NamedTuple):
    # "done": walked. "refused": a check failed before anything moved.
    # "failed": something that moved went wrong. "cancelled": a stop or a
    # take-over ended the attempt (the runner decides which). "paused":
    # stopped on a landing mid-staircase, to go on from (a StairsPaused, with
    # its `resume`: RESUME ON A LANDING).
    outcome: str
    reason: Optional[str] = None


class StairsPaused(StairsOutcome):
    """("paused", reason), with the `resume` to go on from (RESUME ON A
    LANDING). Still the 2-tuple StairsOutcome to everything else."""

    resume: Optional[StairsResume] = None


def paused_outcome(reason: str, resume: StairsResume) -> StairsOutcome:
    out = StairsPaused("paused", reason)
    out.resume = resume
    return out


def as_outcome(value: Any) -> StairsOutcome:
    """A host's answer as a StairsOutcome, a StairsPaused kept as it is."""
    return value if isinstance(value, StairsOutcome) else StairsOutcome(*value)


SendFn = Callable[[str, dict, str], Awaitable[Any]]  # -> SendResult (.outcome)


async def run_stairs(
    step: Any,
    *,
    zone_lookup: Callable[[str], Any],
    robot: Callable[[], Any],
    position: Callable[[], Any],
    battery_rejection: Callable[[Optional[float]], Optional[str]],
    send: SendFn,
    may_continue: Callable[[], bool],
    traversal: StairsTraversal,
    robot_type: Optional[str],
    sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    clock: Callable[[], float] = time.monotonic,
    staircase_lookup: Optional[Callable[[str], Any]] = None,
    walk: Optional[Callable[[Any], Awaitable[Any]]] = None,
    placements: Optional[Callable[[], Any]] = None,
    level_gait: Optional[str] = None,
    resume: Optional[StairsResume] = None,
) -> StairsOutcome:
    """One attempt at a Stairs step, in the order the module docstring gives.

    `send(type, params, label)` sends a command as the mission (the executor's
    run_step); `may_continue()` is False once the run is paused, stopped or
    E-Stopped. A step naming a `staircaseId` (0.0.45) is looked up through
    `staircase_lookup` (this bridge's own staircases file), never the step.
    `walk(goal)`: one Nav2 goal as the run (the host's leg path), for a
    traversal that walks with Nav2 (`wants_walk`, stairs_nav2.py).
    `placements()`: the building's floor placements ({index: Placement},
    floors.read_building), which anchor a descent exactly (DESCENT ANCHOR in
    plan_for_staircase); None or a failing call: no placements.
    `level_gait` (mission gait control, 0.0.50): the level gait the run walks
    on past the staircase; handed to traverse() only when given, so a
    traversal (or a fake) that takes none is called as before. The flights
    themselves are always walked in RL (stairs_controller.STAIRS_GAIT): no
    step, run or setting chooses their gait. `resume`: go on from a landing
    (RESUME ON A LANDING) -- no entry check, the same plan."""
    if resume is not None:
        return await _resume_stairs(step, resume, robot=robot, battery_rejection=battery_rejection,
                                    may_continue=may_continue, traversal=traversal, robot_type=robot_type,
                                    walk=walk, level_gait=level_gait)
    staircase_id = getattr(step, "staircaseId", None)
    if staircase_id:
        staircase = staircase_lookup(staircase_id) if staircase_lookup is not None else None
        if staircase is None:
            return StairsOutcome("refused", f"{STAIRCASE_UNKNOWN}: {staircase_id}")
        climbable = getattr(staircase, "climbable_reason", None)
        reason = climbable() if callable(climbable) else None
        if reason:
            # Outside the site's limits (too steep, too narrow, no room to
            # turn on a landing, too many steps): saved, never climbed.
            return StairsOutcome("refused", f"{STAIRS_NOT_CLIMBABLE}: {staircase_id}: {reason}")
        known = None
        if placements is not None:
            try:
                known = placements()
            except Exception as exc:  # noqa: BLE001 -- no placements: the walker must see the drop
                logger.warning("stairs: the building's placements cannot be read (%s)", exc)
        try:
            plan = plan_for_staircase(step, staircase, known)
        except Exception as exc:  # noqa: BLE001 -- a bad file is refused, never walked
            return StairsOutcome("refused", f"{STAIRCASE_UNKNOWN}: {staircase_id}: {exc}")
    else:
        zone = zone_lookup(step.zoneId)
        if zone is None or getattr(zone, "stairs", None) is None:
            return StairsOutcome("refused", f"{STAIRS_ZONE_UNKNOWN}: {step.zoneId}")
        plan = plan_for(step, zone)

    view = robot()
    rejection = battery_rejection(view.battery_percent if view is not None else None)
    if rejection is not None:
        return StairsOutcome("refused", _BATTERY_REASON.get(rejection.split(":", 1)[0], LOW_BATTERY))

    legs = getattr(view, "leg_config", "unknown") if view is not None else "unknown"
    if legs not in ("normal", "x"):
        # Never toggle blind.
        return StairsOutcome("refused", LEG_CONFIG_UNKNOWN)

    by_nav2 = bool(getattr(traversal, "wants_walk", False))
    entry = dict(tolerance_m=NAV2_ENTRY_TOLERANCE_M, check_heading=False) if by_nav2 else {}
    unsupported = traversal.unsupported_reason(robot_type)
    if unsupported is None and not by_nav2:
        turned = await _face_the_flight(plan, position, send, may_continue, sleep)
        if turned is not None:
            return turned
    problem = entry_problem(plan, position(), **entry)
    if problem is not None:
        return StairsOutcome("refused", problem)

    if unsupported is not None:
        logger.info("stairs step %s refused: %s", getattr(step, "blockId", "?"), unsupported)
        return StairsOutcome("refused", unsupported)

    if legs == "x":
        switched = await _switch_to_normal(robot, send, may_continue, sleep, clock)
        if switched is not None:
            return switched
        problem = entry_problem(plan, position(), **entry)
        if problem is not None:
            return StairsOutcome("refused", problem)

    if not may_continue():
        return StairsOutcome("cancelled")
    return await _walk(step, plan, traversal, walk, may_continue, level_gait=level_gait)


async def _walk(step: Any, plan: StairsPlan, traversal: StairsTraversal, walk, may_continue,
                resume: Optional[StairsResume] = None, level_gait: Optional[str] = None) -> StairsOutcome:
    """The hook, and what its ending means for the step. `level_gait` (0.0.50)
    and `resume` are handed to traverse() only when given, so a traversal (or
    a fake) that takes neither is called as before."""
    extra = {} if resume is None else {"resume": resume}
    if level_gait is not None:
        extra["level_gait"] = level_gait
    try:
        if getattr(traversal, "wants_walk", False):
            await traversal.traverse(plan, walk=walk, may_continue=may_continue, **extra)  # type: ignore[call-arg]
        else:
            await traversal.traverse(plan, **extra)  # type: ignore[call-arg]
    except asyncio.CancelledError:
        raise
    except StairsLandingStop as stopped:
        # Level ground on a landing, a flight still ahead: pause, go on from here.
        reason = landing_pause_reason(stopped)
        logger.warning("stairs step %s paused on landing %d: %s", getattr(step, "blockId", "?"),
                       stopped.resume.landing, reason)
        return paused_outcome(reason, stopped.resume)
    except StairsStopped as stopped:
        # The controller finished to level ground first (or safe-stopped).
        if stopped.where == "entry":
            return StairsOutcome("cancelled", f"stopped at the entry: {stopped.trigger}")
        if stopped.where == "landing":
            return StairsOutcome("failed", f"{STAIRS_INTERRUPTED}: {stopped}")
        return StairsOutcome("failed", f"{STAIRS_SAFE_STOPPED}: {stopped}")
    except Exception as exc:  # noqa: BLE001 -- the run reports it; never a success
        if not may_continue():
            return StairsOutcome("cancelled")
        logger.warning("stairs step %s failed: %s", getattr(step, "blockId", "?"), exc)
        return StairsOutcome("failed", f"{STAIRS_FAILED}: {exc}")
    return StairsOutcome("done")


async def _resume_stairs(step: Any, resume: StairsResume, *, robot, battery_rejection, may_continue,
                         traversal: StairsTraversal, robot_type: Optional[str], walk,
                         level_gait: Optional[str] = None) -> StairsOutcome:
    """RESUME ON A LANDING: the walker goes on from `resume` -- the same plan,
    no entry check (the robot is mid-staircase), no leg switch. The battery's
    new-work tier still applies, as to any step."""
    if resume.walker is not None and resume.walker is not traversal:
        return StairsOutcome("failed", f"{STAIRS_FAILED}: the walker that stopped on landing {resume.landing} "
                                       "is gone (the bridge's stairs mode changed)")
    view = robot()
    rejection = battery_rejection(view.battery_percent if view is not None else None)
    if rejection is not None:
        return StairsOutcome("refused", _BATTERY_REASON.get(rejection.split(":", 1)[0], LOW_BATTERY))
    unsupported = traversal.unsupported_reason(robot_type)
    if unsupported is not None:
        return StairsOutcome("refused", unsupported)
    if not may_continue():
        return paused_outcome(f"{STAIRS_LANDING_PAUSED}: landing {resume.landing}: not resumed", resume)
    logger.warning("stairs step %s: going on from landing %d (flight segment %d)", getattr(step, "blockId", "?"),
                   resume.landing, resume.flight_segment + 1)
    return await _walk(step, resume.plan, traversal, walk, may_continue, resume, level_gait=level_gait)


def _heading_off_deg(plan: StairsPlan, position: Any) -> Optional[float]:
    """How far to turn (deg, + = left) to face the flight, when `position`
    is a live fix at the entry that is facing it no more than FACE_MAX_DEG
    off; else None (not at the entry, not localised: entry_problem says why)."""
    if position is None or getattr(position, "quality", None) != "localized" \
            or getattr(position, "freshness", None) != "live":
        return None
    values = [getattr(position, name, None) for name in ("x_m", "y_m", "heading_deg")]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        return None
    x, y, heading_deg = values
    if math.hypot(x - plan.entry_xy[0], y - plan.entry_xy[1]) > ENTRY_TOLERANCE_M:
        return None
    off = _wrap_deg(math.degrees(plan.heading_rad) - heading_deg)
    return off if abs(off) <= FACE_MAX_DEG else None


async def _face_the_flight(plan: StairsPlan, position, send: SendFn, may_continue, sleep) -> Optional[StairsOutcome]:
    """Turn on the spot until the robot faces the flight (FACE_TRIES at
    most). None to go on to the entry check; an outcome when a turn was
    stopped or did not complete."""
    for _ in range(FACE_TRIES):
        off = _heading_off_deg(plan, position())
        if off is None or abs(off) <= ENTRY_HEADING_TOLERANCE_DEG:
            return None
        if not may_continue():
            return StairsOutcome("cancelled")
        if abs(off) < FACE_MIN_TURN_DEG:
            return None
        logger.info("stairs: at the %s of %s but %.0f deg off; turning %s to face the flight",
                    "bottom" if plan.direction == "up" else "top", plan.zone_name, abs(off),
                    "left" if off > 0 else "right")
        r = await send("ROTATE", {"direction": "left" if off > 0 else "right", "angle": round(abs(off), 1)},
                       "Face the stairs")
        if getattr(r, "outcome", None) != "completed":
            return StairsOutcome("cancelled") if not may_continue() else StairsOutcome(
                "failed", f"{NOT_AT_STAIRS_ENTRY}: turning to face the flight ended {getattr(r, 'outcome', r)}")
        await sleep(FACE_SETTLE_S)
    return None


async def _switch_to_normal(robot, send: SendFn, may_continue, sleep, clock) -> Optional[StairsOutcome]:
    """Legs read `x`: stand if needed, CHANGE_MODE once, and wait for the
    detector to read `normal`. None when it does; else the outcome."""
    view = robot()
    if getattr(view, "sdk_state", None) != SWITCH_FROM_STATE:
        r = await send("SET_STATE", {"state": SWITCH_FROM_STATE}, "Stand to switch the legs")
        if getattr(r, "outcome", None) != "completed":
            return StairsOutcome("cancelled") if not may_continue() else StairsOutcome(
                "failed", f"{LEG_SWITCH_FAILED}: standing first ended {getattr(r, 'outcome', r)}")
    if not may_continue():
        return StairsOutcome("cancelled")
    r = await send("CHANGE_MODE", {}, "Switch the legs to normal")
    if getattr(r, "outcome", None) != "completed":
        return StairsOutcome("cancelled") if not may_continue() else StairsOutcome(
            "failed", f"{LEG_SWITCH_FAILED}: CHANGE_MODE ended {getattr(r, 'outcome', r)}")
    deadline = clock() + LEG_SWITCH_TIMEOUT_S
    while True:
        if not may_continue():
            return StairsOutcome("cancelled")
        view = robot()
        legs = getattr(view, "leg_config", "unknown") if view is not None else "unknown"
        if legs == "normal":
            return None
        if clock() >= deadline:
            # Never toggled again: a second toggle on a reading that did not
            # move is as blind as the first would be on "unknown".
            return StairsOutcome("failed", f"{LEG_CONFIG_UNCHANGED}: legs read {legs} "
                                           f"{LEG_SWITCH_TIMEOUT_S:g} s after the switch")
        await sleep(LEG_POLL_S)
