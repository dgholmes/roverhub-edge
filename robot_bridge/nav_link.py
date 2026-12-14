"""The bridge's handle on the Nav2 relay child (nav_relay_process.py).

The child is a ROS 2 subscriber and action client and publishes nothing the
robot reads. This side keeps the latest of what it reports -- `last_cmd_vel`,
`last_pose`, `last_scans`, `last_odom`, `goal_state` -- and writes goals, cancels and initial poses to it,
and map reloads (`load_map`, "Send to robot").
It never drives: NavSupervisor reads `last_cmd_vel` and alone decides whether
it reaches DriveChannel.

Like JoyLink, anything wrong with the child -- it never said ready, its stdout
closed, it exited, a write to it failed -- reads as unavailable, with a reason.
A child that dies mid-goal stops sending cmd_vel, and NavSupervisor's stale
rule stops the drive; nothing here has to.

Like JoyLink too, a dead child is replaced rather than mourned (tracker 2-07):
`down_reason()` says it is gone and `restart()` spawns a fresh one, keeping
every listener and the goal numbering. ChildSupervisor decides when. The last
pose, scan report and measured speed are kept and age as before -- Nav2 and
AMCL run on, only the relay died -- while the last /cmd_vel is dropped, so
nothing the dead child relayed can be forwarded under a later goal.

Goals are numbered. `send_goal` returns the number and the child echoes it on
every goal_state line, so a word about an earlier goal -- already in the pipe
when the next goal was sent -- is dropped rather than read as the new goal's
outcome (Task 8; the gap the Task 5 review found). `on_goal_state(seq, word)`
hears only the latest goal's words.

`captured_at` on a sample is this process's clock when the line was read, not
the child's `t`. The two are both time.monotonic() and agree on Linux, but the
stale rule asks how long since the bridge last heard Nav2, and receipt time
answers that without trusting another process's clock.

Scan ages (`last_scans`, `scan_age_s`) work the same way: the child says how
old each scan was when it wrote the line, and this side adds the time since it
read it. So a child that stops reporting -- hung, dead, or its stdout stuck --
makes every scan read older by the second, and the supervisor's scan rule
refuses as if the scans themselves had stopped. Nothing here has to notice.

Placing the robot and checking its pose (2026-11-11) are requests with an
answer: the child matches the newest /scan against the map and says what it
did (nav_relay_process.py, LOCALISING). Each request carries a number the
child echoes, and an answer for no request still waiting is dropped. Neither
waits forever: `set_initial_pose` gives up after RESULT_TIMEOUT_S and returns
None -- the pose may well have been published, it just went unconfirmed --
while `check_localisation` raises, because a check nobody answered is not a
pass.

The measured speed (2026-11-11, nav_relay_process.py THE MEASURED SPEED) is
the robot's foot-odometry twist, body frame, about 22 times a second.
`body_velocity()` hands it to JoyDriver's closed loop with its age by this
process's clock -- the same receipt-time rule as cmd_vel, so a child that
stops reporting makes the measurement read stale, and the loop opens.

The scan feed (2026-11-11, nav_relay_process.py THE SCAN FEED) is the lidar
in the map frame, about twice a second while the robot is placed. Each line
becomes a ScanSample handed to `on_scan` and nothing is kept: it is for the
console to draw, and no rule here reads it. A malformed one is skipped like
any other bad line, warned about once.

The local scan (2026-12-14, nav_relay_process.py THE LOCAL SCAN) is the
lidar in the ODOM frame, about twice a second whether the robot is
localised or not. Unlike the scan feed it is for the bridge alone: the newest
line is kept as a LocalScanSample, and `local_scan()` hands it out with its
age (since it was read, plus how old the child said it already was), for the
stairs line-up on a landing while the map is lost (stairs_alignment LIVE
SCAN). `on_scan` and the console never see it.

The planned path (2026-11-17, nav_relay_process.py THE PLANNED PATH) is Nav2's
global plan, thinned, at most twice a second while a goal walks. Each line
about the latest goal sent becomes a NavPathSample handed to `on_nav_path`
(nav_path_feed.py) and nothing is kept: like the scan feed it is for the
console to draw, and no rule here reads it. A line naming an earlier goal is
dropped, like a goal_state word.

Idle re-localising (2026-11-11, nav_relay_process.py IDLE RE-LOCALISING) is
the child's own: while the robot stands still and no goal walks, it matches
the scan against AMCL's pose and corrects AMCL when a clear better fit is
nearby. Nothing here asks for it or waits on it. Each `idle_relocalise` line
is kept as `last_idle_relocalise` and logged -- a correction at INFO, a scan
that matches nothing at WARNING at most once every IDLE_LOST_LOG_EVERY_S --
and the quiet "ok" checks it counts add up in `idle_relocalise_oks`.

The walk check (2026-11-11, nav_relay_process.py WALK CHECK) is the child's
too: while it holds a goal it matches the scan against the map round AMCL's
pose about once a second. Each `walk_check` line about the latest goal sent
becomes a WalkCheckSample, kept as `last_walk_check` and handed to
`on_walk_check` -- NavSupervisor's WalkLocalisationGate, which alone judges
it. A line naming an earlier goal is dropped, like a goal_state word.

When a walk gets stuck (2026-11-18, schema 0.0.27, nav_relay_process.py WHEN
A WALK GETS STUCK): `route_options` asks the child for other ways to the goal
(an answer, or NavLinkError -- an unanswered search offers nothing),
`send_route` walks a chosen one with FollowPath -- a goal like send_goal's,
numbered the same way and answered by the same goal_state words -- and
`clear_costmaps` clears both costmaps before a retry. The latest planned-path
line about the latest goal is also kept, as `last_nav_path` (with
`last_nav_path_at`), because the stuck detector (nav_stuck.py) reads whether
the planner keeps failing and how far the plan says the goal still is.

Choosing the controller (2026-11-24, nav_relay_process.py CHOOSING THE
CONTROLLER, tight_spot.py) is the child's alone: with reverse or sideways on
it switches Nav2 between the forward-only FollowPath and FollowPathTight. Each
`controller` line is kept as `last_controller`, for the walk scorecard's
"tight controller 4.2 s (12 %)"; no rule here reads it.

Restoring a saved pose (2026-11-16, pose_memory.py): `restore_pose` sends the
pose the bridge saved as an initial_pose marked `restore`, placed like an
operator's but never published without a scan to match it against. Every
placement, restore, pre-walk check and idle check that judged AMCL's pose
leaves its verdict in `last_localisation`, which pose_memory reads to decide
whether the pose is worth saving; `placements` counts operator placements, so
a restore stands down for one.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import time
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Optional

from nav_relay_process import (
    CANCEL_WAIT_S,
    CLOUD_PLACE_WAIT_S,
    CLOUD_TIMEOUT_REASON,
    FIND_DEFAULT_WAIT_S,
    FIND_DROPPED_REASONS,
    FIND_OUTCOMES,
    FIND_SEARCHES,
    FIND_UNAVAILABLE_REASONS,
    FINDER_REASONS,
    IDLE_OUTCOMES,
    LOCATE_OUTCOMES,
    SCAN_FEED_HZ,
    SCAN_TOPICS,
    STAIR_DETECT_MAX_TIMEOUT_S,
    STAIR_DIRECTIONS,
    WALK_OUTCOMES,
    WALK_POSE_SOURCES,
    WALK_REASONS,
    _parse_detect_stairs,
    parse_cloud_status,
)
from tight_spot import CONTROLLER_NAMES, FOLLOW_PATH_TIGHT

logger = logging.getLogger("robot_bridge.nav_link")

ProcessLike = Any  # .stdin.write/drain/close, .stdout.readline, .returncode, .wait(), .terminate(), .kill()

# rclpy init, the action client and the subscriptions on a Jetson: seconds, not
# tens of them. A child that has said nothing by then is not coming up.
READY_TIMEOUT_S = 15.0
# Goals and cancels are a few lines a minute; a drain that takes this long
# means the child has stopped reading its stdin.
WRITE_TIMEOUT_S = 1.0
# On EOF the child cancels its goal and waits up to CANCEL_WAIT_S for Nav2 to
# confirm before it exits; give it that, plus a little, before terminating.
CLOSE_WAIT_S = CANCEL_WAIT_S + 1.0
TERMINATE_WAIT_S = 1.0
# How long reap() waits for a killed child to be gone.
REAP_TIMEOUT_S = 2.0

# How long a placement or a check may take to be answered. The child's
# worst case on the Jetson: building the map's distance field if /map has
# only just arrived (~1 s), a near and a wide search (~0.5 s and up to 3 s,
# the budget scan_locate is written to), then RESEED_SETTLE_S for TF.
RESULT_TIMEOUT_S = 8.0
# How long a map reload (load_map, "Send to robot") may take to be answered:
# the child's own bounds on the map server (LOAD_MAP_WAIT_S + LOAD_MAP_CALL_S,
# 20 s), plus serving the planning grid with unknown as occupied, plus a margin.
LOAD_MAP_TIMEOUT_S = 30.0
# A set_floor (nav_relay_process FLOORS): how long the child waits for the
# cloud localiser, and how much longer the bridge waits for its answer.
SET_FLOOR_WAIT_S = 4.0
SET_FLOOR_ANSWER_MARGIN_S = 0.5
MAP_KINDS = frozenset({"planning", "localisation"})

GOAL_STATES = frozenset({"accepted", "succeeded", "aborted", "canceled", "rejected"})
# Why a placement was not matched (nav_relay_process.Localiser.place).
# "crowded" and "timeout" come only from the cloud localiser (nav_relay_process
# THE CLOUD LOCALISER). The console's LocateReason (navLocate.ts) does not know
# them yet and reads them as the plain "could not confirm" -- nothing in
# shared/ types the reason (the ack's `result` is a free dict), so no schema
# refuses them. TODO(frontend): wording for "crowded" and "timeout".
PLACE_REASONS = frozenset({"no_scan", "no_map", "poor_fit", "ambiguous", "unavailable",
                           "crowded", CLOUD_TIMEOUT_REASON})
# Under the cloud localiser a placement waits for the node's own locate (the
# child's CLOUD_PLACE_WAIT_S) before it is answered; this is that plus a margin.
CLOUD_RESULT_TIMEOUT_S = CLOUD_PLACE_WAIT_S + 3.0
LOCALISER_MODES = frozenset({"cloud", "amcl"})
# The cloud localiser's fit and dynamic share are logged at most this often:
# nothing in shared/ carries them yet (TODO(shared): a place on the robot's
# state for `localiser`, `fit` and `dynamic_share`).
CLOUD_STATUS_LOG_EVERY_S = 60.0

# A stuck walk's other ways: the child's own budget (at most
# nav_relay_process.ROUTE_OPTIONS_MAX_BUDGET_S) plus building the grid from a
# fresh /planning_map, plus a margin. A clear: the child waits up to 2 + 5 s
# on each of the two costmaps.
ROUTE_OPTIONS_TIMEOUT_S = 10.0
CLEAR_COSTMAPS_TIMEOUT_S = 16.0
# A doorway answer (door prompts, 0.0.43) is asked for once a second while a
# leg approaches or waits at a door: one that takes longer is "unknown".
DOORWAY_TIMEOUT_S = 1.5
# PLAN LENGTH (battery return, 0.0.46): the mission's battery check waits this
# long for a path length, then falls back to the straight line.
PLAN_LENGTH_TIMEOUT_S = 2.0
DOORWAY_STATES = ("clear", "blocked", "unknown")
# STAIRS DETECTION: the child answers within its timeout_s plus one frame
# (half a second at 2 Hz) and the detector's own time; this much more and
# the answer is taken as not coming.
DETECT_STAIRS_MARGIN_S = 3.0
STAIR_SOURCES = ("lidar", "depth", "rgb")
STAIR_CAMERAS = ("front", "rear")
# A find's answer may come this long after its own wait (the child waits up to
# wait_s, then up to RESEED_SETTLE_S for TF).
FIND_ANSWER_MARGIN_S = 3.0
# Most points a route option may carry (shared.schemas.nav_path's bound).
MAX_OPTION_POINTS = 400

# The scan sources the child reports, in the order the supervisor checks them.
SCAN_SOURCES: tuple[str, ...] = tuple(SCAN_TOPICS)

# A robot whose scan matches nothing keeps matching nothing: the child says so
# on every idle check (every 30 s while it stands), and the journal is shared.
IDLE_LOST_LOG_EVERY_S = 60.0


class NavLinkError(RuntimeError):
    """A goal or an initial pose could not be handed to the child."""


@dataclass(frozen=True)
class PoseSample:
    """One pose from the relay child, in the map frame: an /amcl_pose, or
    map -> base_link from TF while AMCL is alive (nav_relay_process.py, C1)."""

    x_m: float
    y_m: float
    yaw_rad: float
    cov_xy: float
    cov_yaw: float
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class CmdVel:
    """One /cmd_vel sample, already clamped to the child's --max-speed."""

    vx: float
    vy: float
    wz: float
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class OdomTwist:
    """The child's latest `odom` line: the robot's foot-odometry twist in its
    body frame (vx forward, vy left, wz yaw rate), averaged over a report."""

    vx: float
    vy: float
    wz: float
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class BodyVelocity:
    """The measured body velocity and how old it is now, in seconds."""

    vx: float
    vy: float
    wz: float
    age_s: float


@dataclass(frozen=True)
class ScanReport:
    """The child's latest `scans` line: each SCAN_SOURCES source's age in
    seconds when the child wrote it, None for one it has never heard."""

    ages: dict[str, Optional[float]]
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class RearReport:
    """The child's latest `rear` line: whether the box behind the body is
    free of lethal local-costmap cells (tight_spot.REAR_BOX), and whether the
    turn-room circle is (tight_spot.TURN_ROOM_RADIUS_M). Unknown is sent as
    not clear, and a line without `turn_room` (an older relay) as no room."""

    clear: bool
    captured_at: float  # monotonic, this process's clock
    turn_room: bool = False


@dataclass(frozen=True)
class SteeringFailureReport:
    """The child's latest `steering_failed` line: MPPI found no move
    ("Optimizer fail to compute path"), and whether the robot was boxed in
    (something inside its turn circle). tight_spot.py, "when the steering
    finds no move"."""

    boxed_in: bool
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class SpeedLimitReport:
    """The child's latest `speed_limit` line: nav_stack speed_cap's answer on
    /speed_limit -- 40 % for something within 0.5 m of the nose, rising to 0
    (no limit) at 1.12 m (graded, 2026-12-07); a step up only after 1 s;
    re-sent every second."""

    value: float
    percentage: bool
    captured_at: float  # monotonic, this process's clock

    @property
    def limited(self) -> bool:
        """Whether this caps the speed at all (Nav2: 0, or 100 %, is none)."""
        if self.value <= 0.0:
            return False
        return not (self.percentage and self.value >= 100.0)


@dataclass(frozen=True)
class ControllerReport:
    """The child's latest `controller` line (nav_relay_process.py CHOOSING THE
    CONTROLLER): the controller Nav2's tree was told to walk with, whether
    the tight one exists at all, and why."""

    name: str
    available: bool
    why: Optional[str]
    captured_at: float  # monotonic, this process's clock

    @property
    def tight(self) -> Optional[bool]:
        """True walking with the tight controller, False with the normal one,
        None when there is no tight controller to choose."""
        if not self.available:
            return None
        return self.name == FOLLOW_PATH_TIGHT


@dataclass(frozen=True)
class ScanSample:
    """One `scan` line from the child: the lidar's points in the map frame.
    `t` is the scan's stamp in Unix seconds on this host's system clock (ROS
    time); clock.utc_from_system puts it on the bridge's anchored clock.
    `pose` is the lidar's (x_m, y_m, yaw_rad) in the map. The points are
    checked finite here and nothing more: how many a frame may carry is the
    wire schema's rule (shared.schemas.scan), applied where the frame is built."""

    t: float
    pose: tuple[float, float, float]
    points: tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class LocalScanSample:
    """One `local_scan` line from the child (nav_relay_process THE LOCAL
    SCAN): the lidar's points in the ODOM frame, sent whether the robot is
    localised or not, for the bridge alone (the stairs line-up while the map
    is lost) -- never the console. `pose` is the lidar's (x_m, y_m, yaw_rad)
    in odom and `base` base_link's, both at the scan's stamp `t` (Unix
    seconds, this host's ROS time). `age_s` is how old the scan already was
    when the child sent it; `captured_at` when this process read the line
    (its clock), so NavLink.local_scan's age is both."""

    t: float
    frame: str
    pose: tuple[float, float, float]
    base: tuple[float, float, float]
    points: tuple[tuple[float, float], ...]
    age_s: float
    captured_at: float


# A local_scan line carrying more points than this is malformed: the child
# sends at most nav_relay_process.LOCAL_SCAN_MAX_POINTS.
LOCAL_SCAN_MAX_POINTS = 2000


@dataclass(frozen=True)
class NavPathSample:
    """One `nav_path` line from the child: Nav2's plan for goal `goal` (the
    link's goal number), thinned, in the map frame. `t` is the plan's stamp in
    Unix seconds on this host's system clock (ROS time), like ScanSample's.
    `planning_failed`: the planner's latest attempt failed and `points` are
    the last plan that succeeded, or none. How many points a frame may carry
    is the wire schema's rule (shared.schemas.nav_path), applied where the
    frame is built."""

    goal: int
    t: float
    points: tuple[tuple[float, float], ...]
    length_m: Optional[float]
    planning_failed: bool


@dataclass(frozen=True)
class RouteOptionLine:
    """One option in a `route_options_result`: map-frame points from the
    robot to `end`."""

    option_id: str
    points: tuple[tuple[float, float], ...]
    length_m: float
    end: tuple[float, float]


@dataclass(frozen=True)
class PlanLength:
    """The child's answer to plan_length (nav_relay_process PLAN LENGTH):
    `length_m` and where it came from ("planner" or "grid"), or None and
    why -- "no_route" when neither found a way, anything else when the
    length is simply not known."""

    length_m: Optional[float]
    source: Optional[str]
    reason: Optional[str]

    @property
    def unreachable(self) -> bool:
        return self.length_m is None and self.reason == "no_route"


@dataclass(frozen=True)
class RouteOptions:
    """The child's answer to route_options (nav_relay_process OTHER WAYS)."""

    routes: tuple[RouteOptionLine, ...]
    nearest: Optional[RouteOptionLine]
    back: Optional[RouteOptionLine]
    reason: Optional[str]
    notes: tuple[str, ...]
    ms: int


@dataclass(frozen=True)
class PlacedPose:
    """The child's answer to an initial pose: what it published. `matched`
    means the scan found the pose; otherwise it is the operator's, and
    `reason` (PLACE_REASONS) says why. `fit` is the share of scan points on
    the map at that pose, None without a scan or a map."""

    matched: bool
    reason: Optional[str]
    x_m: float
    y_m: float
    yaw_rad: float
    fit: Optional[float]
    # False only for a restore the child published nothing for (no scan, no
    # map, no lidar transform): AMCL was left without a pose. The pose is
    # then the saved one it did not publish.
    published: bool = True


@dataclass(frozen=True)
class CloudLocate:
    """The cloud localiser's latest finished locate (its status's `locate`).
    Poses are (x_m, y_m, yaw_rad) of base_link in map, or None."""

    seq: int
    source: str
    accepted: bool
    reason: Optional[str]
    fit: Optional[float]
    rival_ratio: Optional[float]
    seconds: Optional[float]
    pose: Optional[tuple[float, float, float]]
    hint: Optional[tuple[float, float, float]]


@dataclass(frozen=True)
class CloudLocaliserStatus:
    """One /cloud_localiser/status, as the relay forwarded it (nav_relay_process
    THE CLOUD LOCALISER). `state` is "starting" | "localised" |
    "not_localised" | "locating"; `reason` the node's why, None when
    localised. `t` is the node's ROS time."""

    state: str
    reason: Optional[str]
    fit: Optional[float]
    dynamic_share: Optional[float]
    matched: Optional[int]
    pose: Optional[tuple[float, float, float]]
    t: float
    locate: Optional[CloudLocate]
    captured_at: float  # monotonic, this process's clock

    @property
    def localised(self) -> bool:
        return self.state == "localised"


@dataclass(frozen=True)
class MapLoad:
    """The child's answer to a load_map: whether the map server took the map,
    the yaml it was given (`url`: for the planning grid, the served copy with
    unknown as occupied when the obstacle cloud is on), and why not."""

    kind: str
    ok: bool
    url: Optional[str]
    result: Optional[int]
    reason: Optional[str]
    converted: Optional[int] = None


@dataclass(frozen=True)
class LocalisationVerdict:
    """The latest thing the lidar said about AMCL's pose (pose_memory.py
    saves a pose only while this is not against it). `good` is True for a
    matched placement or restore, a pre-walk check that passed or reseeded,
    and an idle correction; False for an unmatched placement or restore that
    was published, a pre-walk check or an idle check that found the robot
    lost. `what` says which, for the log. Answers that published nothing and
    checks that could not run say nothing about the pose and are not kept."""

    good: bool
    what: str
    captured_at: float  # monotonic, this process's clock
    # Which kind of judgement it was: "placement", "restore", "check" (the
    # pre-walk check), "idle", "cloud" (the cloud localiser's status) or
    # "find" (the 3-D finder). cloud_find.py acts on "check" and "idle".
    source: Optional[str] = None


@dataclass(frozen=True)
class FindResult:
    """The child's answer to a find (nav_relay_process THE 3-D FINDER).
    `outcome` is FIND_OUTCOMES': "placed" (seeded AMCL at `pose`), "refused"
    (the finder's own reason, FINDER_REASONS), "dropped" (found, but not
    applied: FIND_DROPPED_REASONS) or "unavailable" (nothing searched, or no
    answer: FIND_UNAVAILABLE_REASONS). `pose` is base_link's (x_m, y_m,
    yaw_rad): the one placed, or the best candidate that was not; None
    without an answer. `whole_map` says whether the whole map agreed with a
    local answer ("agrees" | "disagrees"), None when it was not asked."""

    outcome: str
    reason: Optional[str]
    searched: str
    pose: Optional[tuple[float, float, float]]
    fit: Optional[float]
    rival_ratio: Optional[float]
    seconds: Optional[float]
    whole_map: Optional[str]
    settled: bool

    @property
    def placed(self) -> bool:
        return self.outcome == "placed"


@dataclass(frozen=True)
class LocalisationCheck:
    """The child's answer to a localisation check (LOCATE_OUTCOMES). `pose`
    is where the robot is now believed to be and `previous` where AMCL had it
    before, each (x_m, y_m, yaw_rad) or None when there was no pose. `settled`
    is whether TF showed a reseed before the child answered."""

    outcome: str
    reason: Optional[str]
    pose: Optional[tuple[float, float, float]]
    previous: Optional[tuple[float, float, float]]
    fit: Optional[float]
    settled: bool


@dataclass(frozen=True)
class IdleRelocalisation:
    """One `idle_relocalise` line (IDLE_OUTCOMES). `pose` is the reseed's
    (x_m, y_m, yaw_rad), None otherwise; moved_m / turned_deg its distance
    and turn from where AMCL had the robot. `fit` / `fit_before` are the
    share of scan points on the map at the new pose and the old. `oks` is
    the quiet "ok" checks since the child's previous line."""

    outcome: str
    reason: Optional[str]
    moved_m: Optional[float]
    turned_deg: Optional[float]
    fit: Optional[float]
    fit_before: Optional[float]
    oks: int
    pose: Optional[tuple[float, float, float]]
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class WalkCheckSample:
    """One `walk_check` line (nav_relay_process.WALK_OUTCOMES). `fit` and
    `score` are the scan's at AMCL's pose; `best_fit`, `best_score` the best
    pose's within the narrow search, `offset_m` / `offset_deg` the gap to it
    -- all six None unless `outcome` is "checked". `jump_m` / `jump_deg` is
    how far AMCL moved the robot's pose beyond odometry over `jump_s`
    seconds, None when unmeasured. `goal` is the goal's number. `pose_from`
    is where the scan's pose came from -- "stamped" (TF at the scan's stamp)
    or "latest" (the latest transform, within 0.15 s of it) -- and None when
    no pose was read; every checked line has one."""

    goal: int
    outcome: str
    reason: Optional[str]
    fit: Optional[float]
    best_fit: Optional[float]
    score: Optional[float]
    best_score: Optional[float]
    offset_m: Optional[float]
    offset_deg: Optional[float]
    jump_m: Optional[float]
    jump_deg: Optional[float]
    jump_s: Optional[float]
    scan_age_s: Optional[float]
    captured_at: float  # monotonic, this process's clock
    pose_from: Optional[str] = None


def _finite(value) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float: malformed, not fatal
        return False


def _share(value) -> Optional[float] | bool:
    """A fit: None, or a finite number in [0, 1]. False when malformed."""
    if value is None:
        return None
    if _finite(value) and 0.0 <= value <= 1.0:
        return float(value)
    return False


def _reason(value) -> Optional[str] | bool:
    if value is None or (isinstance(value, str) and len(value) <= 64):
        return value
    return False


def _placed_pose(obj) -> Optional[PlacedPose]:
    """An initial_pose_result body, or None if it is malformed."""
    if not isinstance(obj, dict) or type(obj.get("matched")) is not bool:
        return None
    xyz = _fields(obj, ("x", "y", "yaw"))
    fit, reason = _share(obj.get("fit")), obj.get("reason")
    if xyz is None or fit is False:
        return None
    if obj["matched"] and reason is not None:
        return None
    if not obj["matched"] and reason not in PLACE_REASONS:
        return None
    # Absent on every line but a restore that published nothing (and on
    # every line from a child that predates restores).
    published = obj.get("published", True)
    if type(published) is not bool or (obj["matched"] and not published):
        return None
    return PlacedPose(obj["matched"], reason, *xyz, fit=fit, published=published)


def _optional_pose(obj) -> Optional[tuple[float, float, float]] | bool:
    if obj is None:
        return None
    xyz = _fields(obj, ("x", "y", "yaw"))
    return False if xyz is None else xyz


def _localisation_check(obj) -> Optional[LocalisationCheck]:
    """A locate_result body, or None if it is malformed."""
    if not isinstance(obj, dict) or obj.get("outcome") not in LOCATE_OUTCOMES:
        return None
    if all(obj.get(name) is None for name in ("x", "y", "yaw")):
        pose = None
    else:
        pose = _optional_pose({name: obj.get(name) for name in ("x", "y", "yaw")})
    previous = _optional_pose(obj.get("from"))
    fit, reason = _share(obj.get("fit")), _reason(obj.get("reason"))
    if pose is False or previous is False or fit is False or reason is False:
        return None
    if type(obj.get("settled")) is not bool:
        return None
    if obj["outcome"] in ("ok", "reseeded") and pose is None:
        return None  # a check that passed must say where the robot is
    return LocalisationCheck(obj["outcome"], reason, pose, previous, fit, obj["settled"])


_FIND_REASONS = {
    "placed": (None,),
    "refused": FINDER_REASONS,
    "dropped": FIND_DROPPED_REASONS,
    "unavailable": FIND_UNAVAILABLE_REASONS,
}


def _find_result(obj) -> Optional[FindResult]:
    """A find_result body, or None if it is malformed."""
    if not isinstance(obj, dict) or obj.get("outcome") not in FIND_OUTCOMES:
        return None
    outcome = obj["outcome"]
    if obj.get("reason") not in _FIND_REASONS[outcome] or obj.get("searched") not in FIND_SEARCHES:
        return None
    if all(obj.get(name) is None for name in ("x", "y", "yaw")):
        pose = None
    else:
        pose = _optional_pose({name: obj.get(name) for name in ("x", "y", "yaw")})
        if pose is False:
            return None
    if outcome == "placed" and pose is None:
        return None
    fit = _share(obj.get("fit"))
    numbers = [_optional_number(obj.get(name)) for name in ("rival_ratio", "seconds")]
    if fit is False or any(n is False for n in numbers):
        return None
    if obj.get("whole_map") not in (None, "agrees", "disagrees") or type(obj.get("settled")) is not bool:
        return None
    return FindResult(outcome, obj.get("reason"), obj["searched"], pose, fit, *numbers,
                      whole_map=obj.get("whole_map"), settled=obj["settled"])


def _xyz_or_none(pose) -> Optional[tuple[float, float, float]]:
    return None if pose is None else (pose["x"], pose["y"], pose["yaw"])


def _localiser_line(obj, captured_at: float) -> Optional[tuple[str, Optional[CloudLocaliserStatus]]]:
    """A `localiser` body as (mode, status), or None if it is malformed. The
    status is checked again with the child's own parser, so the two cannot
    disagree about the contract."""
    if not isinstance(obj, dict) or obj.get("mode") not in LOCALISER_MODES:
        return None
    raw = obj.get("status")
    if raw is None:
        return obj["mode"], None
    if obj["mode"] != "cloud":
        return None  # only the cloud localiser has a status
    try:
        status = parse_cloud_status(json.dumps(raw, allow_nan=False))
    except ValueError:
        return None
    if isinstance(status, str):
        return None
    locate = status["locate"]
    if locate is not None:
        locate = CloudLocate(locate["seq"], locate["source"], locate["accepted"], locate["reason"],
                             locate["fit"], locate["rival_ratio"], locate["seconds"],
                             _xyz_or_none(locate["pose"]), _xyz_or_none(locate["hint"]))
    return "cloud", CloudLocaliserStatus(
        status["state"], status["reason"], status["fit"], status["dynamic_share"], status["matched"],
        _xyz_or_none(status["pose"]), status["t"], locate, captured_at)


def _map_load(obj) -> Optional[MapLoad]:
    """A load_map_result body, or None if it is malformed. An answer that says
    ok must say the map server's own success (result 0)."""
    if not isinstance(obj, dict) or obj.get("map") not in MAP_KINDS or type(obj.get("ok")) is not bool:
        return None
    url, result, reason, converted = obj.get("url"), obj.get("result"), obj.get("reason"), obj.get("converted")
    if url is not None and not isinstance(url, str):
        return None
    if result is not None and type(result) is not int:
        return None
    if reason is not None and not isinstance(reason, str):
        return None
    if converted is not None and type(converted) is not int:
        return None
    if obj["ok"] and (result != 0 or url is None):
        return None
    return MapLoad(obj["map"], obj["ok"], url, result, reason, converted)


def _pair(value) -> Optional[tuple[float, float]]:
    if isinstance(value, list) and len(value) == 2 and all(_finite(v) for v in value):
        return float(value[0]), float(value[1])
    return None


def _route_option(obj) -> Optional[RouteOptionLine] | bool:
    """One option, None for null, False if it is malformed."""
    if obj is None:
        return None
    if not isinstance(obj, dict):
        return False
    oid, points, length, end = obj.get("id"), obj.get("points"), obj.get("length_m"), _pair(obj.get("end"))
    if not isinstance(oid, str) or not oid or not _finite(length) or length < 0 or end is None:
        return False
    if not isinstance(points, list) or not 2 <= len(points) <= MAX_OPTION_POINTS:
        return False
    parsed = [_pair(p) for p in points]
    if any(p is None for p in parsed):
        return False
    return RouteOptionLine(oid, tuple(parsed), float(length), end)


def _stair_detection(obj) -> Optional[dict] | bool:
    """A detect_stairs_result's `detection`: the dict (numbers checked), None
    for a null one, False for a malformed one."""
    if obj is None:
        return None
    if not isinstance(obj, dict):
        return False
    edge = _pair(obj.get("edge_mid_map"))
    if (type(obj.get("confirmed")) is not bool or obj.get("direction") not in STAIR_DIRECTIONS
            or edge is None or obj.get("source") not in STAIR_SOURCES
            or type(obj.get("steps_seen")) is not int):
        return False
    for key in ("heading_map_rad", "riser_m", "tread_m", "confidence", "age_s"):
        if not _finite(obj.get(key)):
            return False
    width = obj.get("width_m")
    if width is not None and not _finite(width):
        return False
    camera = obj.get("camera")       # which robot camera, when source is "depth" (2026-12-13); optional
    if camera is not None and camera not in STAIR_CAMERAS:
        return False
    offset = obj.get("prior_offset")
    if offset is not None:
        if not isinstance(offset, dict) or type(offset.get("agrees")) is not bool:
            return False
        if not all(_finite(offset.get(k)) for k in ("along_m", "lateral_m", "heading_deg")):
            return False
        reason = offset.get("reason")
        if reason is not None and not isinstance(reason, str):
            return False
        offset = {"along_m": float(offset["along_m"]), "lateral_m": float(offset["lateral_m"]),
                  "heading_deg": float(offset["heading_deg"]), "agrees": offset["agrees"], "reason": reason}
    return {"confirmed": obj["confirmed"], "direction": obj["direction"], "edge_mid_map": [edge[0], edge[1]],
            "heading_map_rad": float(obj["heading_map_rad"]), "width_m": None if width is None else float(width),
            "riser_m": float(obj["riser_m"]), "tread_m": float(obj["tread_m"]), "steps_seen": obj["steps_seen"],
            "confidence": float(obj["confidence"]), "source": obj["source"], "camera": camera,
            "prior_offset": offset, "age_s": float(obj["age_s"])}


def _plan_length(body) -> Optional[PlanLength]:
    """A plan_length_result body, or None if it is malformed."""
    if not isinstance(body, dict):
        return None
    length, source, reason = body.get("length_m"), body.get("source"), body.get("reason")
    if length is not None:
        if type(length) not in (int, float) or not math.isfinite(length) or length < 0:
            return None
        if source not in ("planner", "grid"):
            return None
        return PlanLength(float(length), source, None)
    return PlanLength(None, None, reason if isinstance(reason, str) else None)


def _route_options(obj) -> Optional[RouteOptions]:
    """A route_options_result body, or None if it is malformed."""
    if not isinstance(obj, dict) or not isinstance(obj.get("routes"), list):
        return None
    routes = [_route_option(r) for r in obj["routes"]]
    if any(r is None or r is False for r in routes) or len(routes) > 2:
        return None
    nearest, back = _route_option(obj.get("nearest")), _route_option(obj.get("back"))
    if nearest is False or back is False:
        return None
    reason, notes, ms = obj.get("reason"), obj.get("notes", []), obj.get("ms", 0)
    if reason is not None and not isinstance(reason, str):
        return None
    if not isinstance(notes, list) or not all(isinstance(n, str) for n in notes) or type(ms) is not int:
        return None
    return RouteOptions(tuple(routes), nearest, back, reason, tuple(notes), ms)


def _optional_number(value) -> Optional[float] | bool:
    if value is None:
        return None
    return float(value) if _finite(value) else False


def _idle_relocalisation(obj, captured_at: float) -> Optional[IdleRelocalisation]:
    """An idle_relocalise body, or None if it is malformed."""
    if not isinstance(obj, dict) or obj.get("outcome") not in IDLE_OUTCOMES:
        return None
    oks = obj.get("oks")
    if type(oks) is not int or oks < 0:
        return None
    moved, turned = _optional_number(obj.get("moved_m")), _optional_number(obj.get("turned_deg"))
    fit, fit_before = _share(obj.get("fit")), _share(obj.get("fit_before"))
    reason = _reason(obj.get("reason"))
    # `is`, never `in`: 0.0 == False, and a fit of 0.0 is a real answer.
    if any(value is False for value in (moved, turned, fit, fit_before, reason)):
        return None
    if all(obj.get(name) is None for name in ("x", "y", "yaw")):
        pose = None
    else:
        pose = _fields(obj, ("x", "y", "yaw"))
        if pose is None:
            return None
    if obj["outcome"] == "reseeded" and (pose is None or moved is None or turned is None):
        return None  # a correction must say where it put the robot
    return IdleRelocalisation(obj["outcome"], reason, moved, turned, fit, fit_before, oks, pose,
                              captured_at)


_WALK_SHARES = ("fit", "best_fit", "score", "best_score")
_WALK_NUMBERS = ("offset_m", "offset_deg", "jump_m", "jump_deg", "jump_s", "scan_age_s")


def _walk_check(obj, captured_at: float) -> Optional[WalkCheckSample]:
    """A walk_check body, or None if it is malformed. Shares are in [0, 1],
    distances, angles and times finite and >= 0; a checked line carries all
    six match numbers, any other none of them."""
    if not isinstance(obj, dict) or obj.get("outcome") not in WALK_OUTCOMES:
        return None
    goal = obj.get("goal")
    if type(goal) is not int or goal < 0:
        return None
    reason = obj.get("reason")
    if obj["outcome"] == "checked":
        if reason is not None:
            return None
    elif reason not in WALK_REASONS:
        return None
    values = {}
    for name in _WALK_SHARES:
        share = _share(obj.get(name))
        if share is False:
            return None
        values[name] = share
    for name in _WALK_NUMBERS:
        number = _optional_number(obj.get(name))
        if number is False or (number is not None and number < 0):
            return None
        values[name] = number
    match = [values[name] for name in (*_WALK_SHARES, "offset_m", "offset_deg")]
    if obj["outcome"] == "checked" and any(value is None for value in match):
        return None
    if obj["outcome"] != "checked" and any(value is not None for value in match):
        return None
    pose_from = obj.get("pose_from")
    if pose_from is not None and pose_from not in WALK_POSE_SOURCES:
        return None
    if obj["outcome"] == "checked" and pose_from is None:
        return None  # a match was made at some pose: the line must say which
    return WalkCheckSample(goal, obj["outcome"], reason, captured_at=captured_at, pose_from=pose_from,
                           **values)


def _scan_sample(obj) -> Optional[ScanSample]:
    """A `scan` body, or None if it is malformed."""
    if not isinstance(obj, dict):
        return None
    t, pose, points = obj.get("t"), obj.get("pose"), obj.get("points")
    if not _finite(t) or t <= 0:
        return None
    if not isinstance(pose, list) or len(pose) != 3 or not all(_finite(v) for v in pose):
        return None
    if not isinstance(points, list):
        return None
    parsed = []
    for point in points:
        if not isinstance(point, list) or len(point) != 2 or not all(_finite(v) for v in point):
            return None
        parsed.append((float(point[0]), float(point[1])))
    return ScanSample(float(t), (float(pose[0]), float(pose[1]), float(pose[2])), tuple(parsed))


def _local_scan_sample(obj, captured_at: float) -> Optional[LocalScanSample]:
    """A `local_scan` body, or None if it is malformed."""
    if not isinstance(obj, dict):
        return None
    t, frame, age = obj.get("t"), obj.get("frame"), obj.get("age_s", 0.0)
    if not _finite(t) or t <= 0 or not isinstance(frame, str) or not frame or not _finite(age) or age < 0:
        return None
    poses = []
    for key in ("pose", "base"):
        pose = obj.get(key)
        if not isinstance(pose, list) or len(pose) != 3 or not all(_finite(v) for v in pose):
            return None
        poses.append((float(pose[0]), float(pose[1]), float(pose[2])))
    points = obj.get("points")
    if not isinstance(points, list) or len(points) > LOCAL_SCAN_MAX_POINTS:
        return None
    parsed = []
    for point in points:
        if not isinstance(point, list) or len(point) != 2 or not all(_finite(v) for v in point):
            return None
        parsed.append((float(point[0]), float(point[1])))
    return LocalScanSample(float(t), frame, poses[0], poses[1], tuple(parsed), float(age), captured_at)


def _nav_path_sample(obj) -> Optional[NavPathSample]:
    """A `nav_path` body, or None if it is malformed."""
    if not isinstance(obj, dict):
        return None
    goal, t, points = obj.get("goal"), obj.get("t"), obj.get("points")
    length, failed = obj.get("length_m"), obj.get("failed", False)
    if type(goal) is not int or not _finite(t) or t <= 0 or not isinstance(failed, bool):
        return None
    if length is not None and (not _finite(length) or length < 0):
        return None
    if not isinstance(points, list):
        return None
    parsed = []
    for point in points:
        if not isinstance(point, list) or len(point) != 2 or not all(_finite(v) for v in point):
            return None
        parsed.append((float(point[0]), float(point[1])))
    return NavPathSample(goal, float(t), tuple(parsed),
                         None if length is None else float(length), failed)


def _scan_ages(obj) -> Optional[dict[str, Optional[float]]]:
    """The known sources' ages, or None if the line is malformed.

    An age is a finite number >= 0, or null. A known source left out reads as
    never heard; a name the child did not mean (`t` among them) is ignored.
    """
    if not isinstance(obj, dict):
        return None
    ages: dict[str, Optional[float]] = {}
    for source in SCAN_SOURCES:
        age = obj.get(source)
        if age is None:
            ages[source] = None
        elif _finite(age) and age >= 0:
            ages[source] = float(age)
        else:
            return None
    return ages


def _fields(obj, names: tuple[str, ...]) -> Optional[tuple[float, ...]]:
    """The named fields as floats, or None if any is missing or not finite."""
    if not isinstance(obj, dict):
        return None
    values = tuple(obj.get(name) for name in names)
    if not all(_finite(v) for v in values):
        return None
    return tuple(float(v) for v in values)


class NavLink:
    def __init__(
        self,
        spawn: Callable[[], Awaitable[ProcessLike]],
        clock: Callable[[], float] = time.monotonic,
        ready_timeout_s: float = READY_TIMEOUT_S,
        result_timeout_s: float = RESULT_TIMEOUT_S,
    ) -> None:
        self._spawn = spawn
        self._clock = clock
        self._ready_timeout_s = ready_timeout_s
        self._result_timeout_s = result_timeout_s
        # Placements and checks waiting for the child's answer, by (the
        # answer's line key, the request's number).
        self._request_seq = 0
        self._pending: dict[tuple[str, int], asyncio.Future] = {}
        self._proc: Optional[ProcessLike] = None
        self._task: Optional[asyncio.Task] = None
        self._ready = asyncio.Event()
        self._write_lock = asyncio.Lock()
        self._started = False
        self._closed = False
        self._stdout_closed = False
        self._failure: Optional[str] = None
        self._skipped_lines = 0
        self.last_cmd_vel: Optional[CmdVel] = None
        self.last_pose: Optional[PoseSample] = None
        # None until the child's first `odom` line: no measurement, open loop.
        self.last_odom: Optional[OdomTwist] = None
        # None until the child's first `scans` line: every scan reads unheard.
        self.last_scans: Optional[ScanReport] = None
        # The child's latest `controller` line; None until the first (and
        # after a restart, until the fresh child has asked controller_server).
        # The walk scorecard reads it; nothing decides on it.
        self.last_controller: Optional[ControllerReport] = None
        self.last_speed_limit: Optional[SpeedLimitReport] = None
        self.last_rear: Optional[RearReport] = None
        self.last_steering_failure: Optional[SteeringFailureReport] = None
        # The number of the latest goal sent (0: none yet). The child echoes
        # it, and a goal_state line naming any other number is dropped.
        self.goal_seq = 0
        # The child's word on the latest goal; None from send_goal until it
        # answers about that goal.
        self.goal_state: Optional[str] = None
        # Called on the loop thread with (goal_seq, word) for each word about
        # the latest goal. A failure in it never affects the link.
        self.on_goal_state: Optional[Callable[[int, str], None]] = None
        # Called on the loop thread with each scan feed line. A failure in it
        # never affects the link.
        self.on_scan: Optional[Callable[[ScanSample], None]] = None
        self._scan_listener_failures = 0
        # The child's newest `local_scan` line (THE LOCAL SCAN), kept for the
        # stairs line-up (local_scan()); None until the first. No listener:
        # nothing is published from it.
        self.last_local_scan: Optional[LocalScanSample] = None
        # Called on the loop thread with each planned-path line about the
        # latest goal (nav_path_feed.py). A failure in it never affects the link.
        self.on_nav_path: Optional[Callable[[NavPathSample], None]] = None
        self._nav_path_listener_failures = 0
        # The latest planned-path line about the latest goal, and when it was
        # read (this process's clock); None from each send until one arrives.
        # The stuck detector reads it (nav_stuck.py).
        self.last_nav_path: Optional[NavPathSample] = None
        self.last_nav_path_at: Optional[float] = None
        # The child's idle re-localising: its latest line, and the quiet "ok"
        # checks it has counted in all.
        self.last_idle_relocalise: Optional[IdleRelocalisation] = None
        self.idle_relocalise_oks = 0
        # The child's walk check: its latest line about the latest goal, and
        # the listener that judges each (NavSupervisor's). A failure in the
        # listener never affects the link.
        self.last_walk_check: Optional[WalkCheckSample] = None
        self.on_walk_check: Optional[Callable[[WalkCheckSample], None]] = None
        # When a "lost" was last logged, and how many have gone unlogged since.
        self._idle_lost_logged_at: Optional[float] = None
        self._idle_lost_unlogged = 0
        # The lidar's latest word on AMCL's pose (LocalisationVerdict), from
        # any placement, restore, pre-walk check or idle check -- answered in
        # time or not. None until the first. Kept across a restart: AMCL runs
        # on while only the relay is replaced.
        self.last_localisation: Optional[LocalisationVerdict] = None
        # Operator placements handed to the child (set_initial_pose), so the
        # pose restore can tell that somebody placed the robot meanwhile.
        self.placements = 0
        # Request numbers of restores still waiting, so their answers are
        # named as restores in the verdict.
        self._restores: set[int] = set()
        # Set by ChildSupervisor while a dead child waits for its restart, and
        # appended to every unavailable reason, so a refused NAV_GOTO says when
        # nav is coming back. None otherwise.
        self.restart_note: Optional[str] = None
        # Fresh children started by restart().
        self.restarts = 0
        # The child's lidar-mount measurements (calib_relay.py): called on the
        # loop thread with ("calib_turn" | "calib_tilt", the line's body) --
        # lidar_calibration.LidarCalibration.attach sets it. A failure in it
        # never affects the link.
        self.on_calibration: Optional[Callable[[str, dict], None]] = None
        self._calibration_failures = 0
        # Which localiser the nav stack runs ("cloud" | "amcl"), from the
        # child's `localiser` lines; None until the first. Kept across a
        # restart: the fresh child says it again.
        self.localiser_mode: Optional[str] = None
        # The cloud localiser's latest status (None under AMCL), and the
        # listener told (mode, status) on every `localiser` line --
        # nav_localised.NavLocalised.localiser. A failure in it never affects
        # the link.
        self.last_localiser: Optional[CloudLocaliserStatus] = None
        self.on_localiser: Optional[Callable[[str, Optional[CloudLocaliserStatus]], None]] = None
        self._cloud_logged_at: Optional[float] = None
        # Whether the child sees a 3-D finder (its `finder` lines); None until
        # the first. Kept across a restart: the fresh child says it again.
        self.finder_available: Optional[bool] = None
        # The floor a SET_FLOOR made active (floor_switch.py), or None: the
        # floor the nav stack started on. A find that names no floor searches
        # this one, so Set position and the auto-find follow a swap; None keeps
        # every single-floor request as before.
        self.active_floor: Optional[int] = None

    @property
    def available(self) -> bool:
        return self.unavailable_reason() is None

    def unavailable_reason(self) -> Optional[str]:
        reason = self._unavailable_reason()
        if reason is not None and self.restart_note:
            return f"{reason} -- {self.restart_note}"
        return reason

    def _unavailable_reason(self) -> Optional[str]:
        if self._failure:
            return self._failure
        if self._proc is None:
            return "nav relay not started"
        if self._stdout_closed or self._proc.returncode is not None:
            return f"nav relay exited (code {self._proc.returncode})"
        if not self._ready.is_set():
            return "nav relay not ready yet"
        return None

    def scan_age_s(self, source: str, now: Optional[float] = None) -> Optional[float]:
        """How old `source`'s latest scan is at `now` (this process's clock;
        default: now), in seconds: the age the child reported plus the time
        since that report was read. None when no report has arrived yet or the
        child has never heard that source. No I/O."""
        report = self.last_scans
        if report is None:
            return None
        age = report.ages.get(source)
        if age is None:
            return None
        now = self._clock() if now is None else now
        elapsed = now - report.captured_at
        if not math.isfinite(elapsed):
            # A broken clock reading says nothing about the scan: infinitely
            # old, so the gate refuses.
            return math.inf
        # A `now` from before the report must not make a scan look fresher
        # than the child said it was.
        return age + max(0.0, elapsed)

    def body_velocity(self, now: Optional[float] = None) -> Optional[BodyVelocity]:
        """The robot's measured body velocity with its age, or None if the
        child has never reported one. No I/O: JoyDriver reads it on every
        closed-loop frame."""
        sample = self.last_odom
        if sample is None:
            return None
        now = self._clock() if now is None else now
        return BodyVelocity(sample.vx, sample.vy, sample.wz, age_s=now - sample.captured_at)

    def local_scan(self, now: Optional[float] = None) -> Optional[tuple[LocalScanSample, float]]:
        """(the newest local scan, its age in seconds -- since this process
        read it plus how old it was when the child sent it), or None if the
        child has sent none. No I/O. Whether it is fresh enough is the
        caller's rule (stairs_alignment.LOCAL_SCAN_MAX_AGE_S)."""
        sample = self.last_local_scan
        if sample is None:
            return None
        now = self._clock() if now is None else now
        return sample, max(0.0, now - sample.captured_at) + sample.age_s

    @property
    def closed(self) -> bool:
        return self._closed

    def down_reason(self) -> Optional[str]:
        """Why the child is gone and wants restarting, or None while it runs,
        is still coming up, was never started, or the link is closed."""
        if self._closed or not self._started:
            return None
        if self._failure:
            return self._failure
        if self._proc is None:
            return None  # the spawn is still in flight
        if self._stdout_closed or self._proc.returncode is not None:
            return f"nav relay exited (code {self._proc.returncode})"
        return None

    async def reap(self, timeout_s: float = REAP_TIMEOUT_S) -> Optional[int]:
        """Make sure the child is gone -- killed if it lingers -- and return its
        exit code (None if it could not be seen to exit). Never raises."""
        proc = self._proc
        if proc is None:
            return None
        if proc.returncode is None:
            self._signal(proc, "kill")
            try:
                await self._wait_exit(proc, timeout_s)
            except Exception:  # noqa: BLE001 -- reaping must not fail a restart
                logger.debug("waiting for the nav relay to exit failed", exc_info=True)
        return proc.returncode

    async def restart(self) -> None:
        """Replace a dead child with a fresh one and wait for it to say ready,
        as start() does. Never raises; a fresh child that fails reads as down
        again. A no-op once closed."""
        if self._closed:
            return
        await self.reap()
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
        if self._closed:
            return
        self._fail_pending("nav relay restarting")
        self._proc = None
        self._ready = asyncio.Event()
        self._started = False
        self._stdout_closed = False
        self._failure = None
        self._skipped_lines = 0
        self.last_cmd_vel = None
        self.goal_state = None
        # The fresh child asks controller_server again and says what it chose.
        self.last_controller = None
        self.last_speed_limit = None
        self.last_rear = None
        self.last_steering_failure = None
        self.restarts += 1
        await self.start()

    async def start(self) -> None:
        """Spawn the child and wait for its `{"ready": true}`. Never raises:
        a child that fails to spawn, dies or stays silent leaves the link
        unavailable with the reason."""
        if self._started or self._closed:
            return
        self._started = True
        try:
            self._proc = await self._spawn()
        except Exception as exc:
            self._failure = f"nav relay failed to start: {exc}"
            logger.warning(self._failure)
            return
        if self._closed:  # closed while it spawned
            self._signal(self._proc, "kill")
            return
        self._task = asyncio.create_task(self._read_stdout())
        ready = asyncio.create_task(self._ready.wait())
        await asyncio.wait({ready, self._task}, timeout=self._ready_timeout_s,
                           return_when=asyncio.FIRST_COMPLETED)
        ready.cancel()
        await asyncio.gather(ready, return_exceptions=True)
        if self._ready.is_set():
            return
        if self._task.done():  # stdout closed or failed: the child is gone
            logger.warning("nav relay did not come up: %s", self.unavailable_reason())
            return
        self._fail(f"nav relay not ready within {self._ready_timeout_s:g}s")

    async def send_goal(self, x: float, y: float, yaw: Optional[float]) -> int:
        """NavigateToPose to (x, y) in the map frame; a None yaw faces the
        direction of travel. Returns the goal's number. Raises NavLinkError if
        it cannot be handed over.

        Everything before the write is synchronous, so from the moment this is
        called no word about an earlier goal counts, and no /cmd_vel sample
        that steered toward it can be forwarded under this one."""
        seq = self._next_goal()
        await self._send({"goal": {"x": x, "y": y, "yaw": yaw, "id": seq}})
        return seq

    async def send_route(self, points, yaw: Optional[float]) -> int:
        """Walk exactly these map-frame points with Nav2's FollowPath
        (nav_relay_process WALKING A CHOSEN ROUTE); a None yaw ends facing
        along the last segment. A goal like send_goal's: numbered, and
        answered by goal_state words. Raises NavLinkError if it cannot be
        handed over."""
        seq = self._next_goal()
        await self._send({"follow": {"points": [[float(x), float(y)] for x, y in points], "yaw": yaw,
                                     "id": seq}})
        return seq

    def _next_goal(self) -> int:
        """Synchronous, before any write: from here no word, sample or path
        about an earlier goal counts."""
        self.goal_seq += 1
        self.goal_state = None
        self.last_cmd_vel = None
        self.last_walk_check = None
        self.last_nav_path = None
        self.last_nav_path_at = None
        return self.goal_seq

    async def route_options(
        self, robot, goal, *, start=None, stuck_at=None, block_m: float, inflate_m: float,
        budget_s: float, timeout_s: float = ROUTE_OPTIONS_TIMEOUT_S, static: bool = False,
    ) -> RouteOptions:
        """Other ways to `goal` from `robot` on the planning grid (nav_relay_
        process OTHER WAYS). `static` (door prompts, 0.0.43): the grid alone,
        no live obstacles -- a leg's static plan. Raises NavLinkError when it
        cannot be sent or is not answered in time."""
        def xy(p):
            return None if p is None else [float(p[0]), float(p[1])]

        body = {"robot": xy(robot), "goal": xy(goal), "start": xy(start), "stuck_at": xy(stuck_at),
                "block_m": block_m, "inflate_m": inflate_m, "budget_s": budget_s}
        if static:
            body["static"] = True
        answer = await self._request("route_options", body, "route_options_result", timeout_s=timeout_s)
        if isinstance(answer, NavLinkError):
            raise answer
        return answer

    async def plan_length(self, goal, *, start=None, timeout_s: float = PLAN_LENGTH_TIMEOUT_S) -> PlanLength:
        """How far it is to walk to `goal` (x, y), from `start` or the robot
        (nav_relay_process PLAN LENGTH; battery return, 0.0.46). Raises
        NavLinkError when it cannot be sent or is not answered in time."""
        body = {"goal": [float(goal[0]), float(goal[1])],
                "start": None if start is None else [float(start[0]), float(start[1])]}
        answer = await self._request("plan_length", body, "plan_length_result", timeout_s=timeout_s)
        if isinstance(answer, NavLinkError):
            raise answer
        return answer

    async def doorway(self, polygon, robot, inflate_m: float = 0.21,
                      timeout_s: float = DOORWAY_TIMEOUT_S) -> str:
        """Is the door polygon open? (nav_relay_process THE DOORWAY): "clear",
        "blocked", or "unknown" -- also for no answer in time, a malformed one,
        or a link that is down. Never raises: an unknown doorway walks on."""
        try:
            answer = await self._request(
                "doorway", {"polygon": [[float(x), float(y)] for x, y in polygon],
                            "robot": [float(robot[0]), float(robot[1])], "inflate_m": float(inflate_m)},
                "doorway_result", timeout_s=timeout_s)
        except NavLinkError as exc:
            logger.debug("doorway not asked: %s", exc)
            return "unknown"
        if isinstance(answer, NavLinkError):
            logger.debug("doorway: %s", answer)
            return "unknown"
        return answer

    async def detect_stairs(self, *, prior: Optional[dict], floor_z_m: Optional[float], direction: str,
                            timeout_s: float, frame: str = "map", pose: Optional[Any] = None) -> Optional[dict]:
        """Where is the staircase? (nav_relay_process STAIRS DETECTION.) The
        child runs the stairs detector (the lidar, and the robot's depth
        camera when NAV_CAMERA_SOURCES names robot) at up to 2 Hz for up to
        `timeout_s` and answers as soon as 3 frames agree.

        prior      the map's flight, map frame, or None: {"edge_mid_map": [x, y]
                   (the first riser's foot going up, the top edge going
                   down), "heading_map_rad" (ascent), "riser_m", "width_m",
                   "steps"} (the last three may be None), and optionally
                   "tread_m". Going DOWN from the top floor the lidar sees
                   the drop edge only, and the step is the prior's: without
                   riser_m AND tread_m nothing is returned
        floor_z_m  the map height of the floor the robot stands on; logged by
                   the child, NOT used for the ground (AMCL has no z: the
                   ground is the lidar's measured mount height)
        direction  "up" | "down"
        frame      "map" (the default) or "odom" (nav_relay_process THE
                   ODOMETRY FRAME: the map localiser is lost); then `pose` is
                   [x, y, yaw], the robot in the prior's own frame, and the
                   answer comes back in that frame. Without a pose: None

        Returns None (not seen, no lidar, a bad request, no answer in time,
        a link that is down -- never raises) or {"confirmed": bool,
        "direction", "edge_mid_map": [x, y], "heading_map_rad", "width_m" |
        None, "riser_m", "tread_m", "steps_seen", "confidence", "source":
        "lidar" | "depth", "camera": "front" | "rear" | None (the robot
        camera, when depth was used), "prior_offset": {"along_m", "lateral_m",
        "heading_deg", "agrees", "reason"} | None, "age_s"}, in the map frame
        at capture time. Not confirmed means fewer than 3 frames agreed by
        the timeout: treat it as a hint."""
        body = {"direction": direction, "floor_z_m": floor_z_m, "prior": prior,
                "timeout_s": min(float(timeout_s), STAIR_DETECT_MAX_TIMEOUT_S) if _finite(timeout_s) else timeout_s}
        if frame != "map":
            body["frame"] = frame
            body["pose"] = None if pose is None else list(pose)
        try:
            checked = _parse_detect_stairs({**body, "id": 1})   # the child's own rule, before it is sent
        except Exception as exc:  # noqa: BLE001 -- a request built from odd types is refused, not raised
            checked = repr(exc)
        if isinstance(checked, str):
            logger.warning("detect_stairs not asked: %s", checked)
            return None
        sent = checked["detect_stairs"]
        sent.pop("id")
        try:
            answer = await self._request("detect_stairs", sent, "detect_stairs_result",
                                         timeout_s=sent["timeout_s"] + DETECT_STAIRS_MARGIN_S)
        except NavLinkError as exc:
            logger.info("detect_stairs not asked: %s", exc)
            return None
        if isinstance(answer, NavLinkError):
            logger.info("detect_stairs: %s", answer)
            return None
        detection, reason, frames = answer
        if detection is None:
            logger.info("detect_stairs (%s): nothing after %d frames: %s", direction, frames, reason)
        return detection

    async def stairs_obstacles(self, on: bool, timeout_s: float = CLEAR_COSTMAPS_TIMEOUT_S) -> Optional[str]:
        """The live obstacle layers of both costmaps and the collision
        monitor off (`on` False) or back on, for a staircase walked with Nav2
        goals (nav_relay_process STAIRS OBSTACLES). None when done, else why
        not -- including no answer in time. Raises NavLinkError only if it
        cannot be sent."""
        answer = await self._request("stairs_obstacles", {"on": bool(on)}, "stairs_obstacles_result",
                                     timeout_s=timeout_s)
        if isinstance(answer, NavLinkError):
            return str(answer)
        return answer

    async def clear_costmaps(self, timeout_s: float = CLEAR_COSTMAPS_TIMEOUT_S) -> Optional[str]:
        """Clear both costmaps. None when both cleared, else why not --
        including no answer in time. Raises NavLinkError only if it cannot be
        sent."""
        answer = await self._request("clear_costmaps", {}, "clear_costmaps_result", timeout_s=timeout_s)
        if isinstance(answer, NavLinkError):
            return str(answer)
        return answer

    async def set_initial_pose(self, x: float, y: float, yaw: float) -> Optional[PlacedPose]:
        """Place the robot at (x, y, yaw) in the map frame: the child matches
        the scan from there and seeds AMCL with the match, or with this pose.
        Returns what it published, or None when no answer came within the
        result timeout (an older child, or one that died after reading it):
        the pose was handed over, it just went unconfirmed. Raises
        NavLinkError only if it cannot be handed over."""
        # Counted before the send: the restore must stand down for a
        # placement in flight, not only for one that has been answered.
        self.placements += 1
        answer = await self._request("initial_pose", {"x": x, "y": y, "yaw": yaw},
                                     "initial_pose_result", timeout_s=self._placement_timeout_s())
        if isinstance(answer, NavLinkError):
            logger.warning("initial pose sent, but %s", answer)
            return None
        return answer

    async def restore_pose(self, x: float, y: float, yaw: float) -> Optional[PlacedPose]:
        """Put back a saved pose (pose_memory.py): placed like
        set_initial_pose -- the scan matched from it, the match seeded when
        clear, the saved pose otherwise -- except that with no scan, map or
        lidar transform to match against the child publishes nothing and
        answers `published` False. Returns its answer, or None when none came
        in time (the pose may have been published). Raises NavLinkError if it
        cannot be handed over. Not counted in `placements`."""
        answer = await self._request("initial_pose", {"x": x, "y": y, "yaw": yaw, "restore": True},
                                     "initial_pose_result", restore=True,
                                     timeout_s=self._placement_timeout_s())
        if isinstance(answer, NavLinkError):
            logger.warning("saved pose sent for restoring, but %s", answer)
            return None
        return answer

    def _placement_timeout_s(self) -> Optional[float]:
        """None (the link's own) under AMCL; under the cloud localiser long
        enough for the child to wait out the node's locate."""
        if self.localiser_mode == "cloud":
            return max(self._result_timeout_s, CLOUD_RESULT_TIMEOUT_S)
        return None

    async def check_localisation(self) -> LocalisationCheck:
        """Ask the child whether the scan agrees with AMCL's pose, letting it
        reseed AMCL when the scan clearly says otherwise. Raises NavLinkError
        when the check cannot be sent or is not answered in time: a check
        nobody answered must never read as a pass."""
        answer = await self._request("locate_check", {}, "locate_result")
        if isinstance(answer, NavLinkError):
            raise answer
        return answer

    async def find(self, hint: Optional[tuple[float, float, float]], *, radius_m: Optional[float] = None,
                   whole_map: bool = False, wait_s: float = FIND_DEFAULT_WAIT_S,
                   floor: Optional[int] = None) -> Optional[FindResult]:
        """Have the 3-D finder find the robot (nav_relay_process THE 3-D
        FINDER): near `hint` (base_link's x, y, yaw in map; within `radius_m`,
        the finder's default when None), then the whole map when `whole_map`;
        the whole map alone with no hint. An accepted answer is published as
        /initialpose by the child. Returns the child's answer, or None when
        none came within `wait_s` plus a margin (it may still have placed the
        robot; the child never does after `wait_s`). Raises NavLinkError only
        if it cannot be sent."""
        body = {"hint": None if hint is None else {"x": hint[0], "y": hint[1], "yaw": hint[2]},
                "radius_m": radius_m, "whole_map": whole_map, "wait_s": wait_s}
        if floor is None:
            floor = self.active_floor
        if floor is not None:
            # FLOORS: search that floor's cloud; the child refuses an answer
            # that did not (nav_relay_process FLOORS).
            body["floor"] = int(floor)
        answer = await self._request("find", body, "find_result", timeout_s=wait_s + FIND_ANSWER_MARGIN_S)
        if isinstance(answer, NavLinkError):
            logger.warning("3-D find sent, but %s", answer)
            return None
        return answer

    async def set_floor(self, map_id: str, floor: int, wait_s: float = SET_FLOOR_WAIT_S) -> Optional[str]:
        """Make floor `floor` of `map_id` the cloud localiser's (nav_relay_process
        FLOORS); the child waits up to `wait_s` for it. Returns None once the
        child says it is done, else why not. Raises NavLinkError when it cannot
        be sent or is not answered in time."""
        answer = await self._request("set_floor", {"floor": int(floor), "map_id": map_id, "wait_s": wait_s},
                                     "set_floor_result", timeout_s=wait_s + SET_FLOOR_ANSWER_MARGIN_S)
        if isinstance(answer, NavLinkError):
            raise answer
        return answer

    async def load_map(self, kind: str, yaml_path: str, nav2: str = "", obstacle_cloud: str = "",
                       timeout_s: float = LOAD_MAP_TIMEOUT_S) -> MapLoad:
        """Have a map server reload its map from `yaml_path` (nav_relay_process
        LOADING A MAP): "localisation" (/map_server, AMCL's /map) or "planning"
        (/planning_map_server, served the way the nav stack's launch serves it,
        by its `nav2` / `obstacle_cloud` settings). Returns the child's answer,
        ok or not. Raises NavLinkError when it cannot be sent or is not
        answered in time: a reload nobody confirmed never reads as done."""
        if kind not in MAP_KINDS:
            raise ValueError(f"no such map: {kind!r}")
        answer = await self._request(
            "load_map", {"map": kind, "yaml": yaml_path, "nav2": nav2, "obstacle_cloud": obstacle_cloud},
            "load_map_result", timeout_s=timeout_s)
        if isinstance(answer, NavLinkError):
            raise answer
        return answer

    async def _request(self, key: str, body: dict, answer_key: str, restore: bool = False,
                       timeout_s: Optional[float] = None):
        """Send one numbered request and wait for its answer. Returns the
        parsed answer, or a NavLinkError (returned, not raised) when none came;
        raises NavLinkError if the request could not be sent."""
        timeout_s = self._result_timeout_s if timeout_s is None else timeout_s
        self._request_seq += 1
        seq = self._request_seq
        # Registered before the write, so an answer read straight after it
        # always finds its waiter.
        future = asyncio.get_running_loop().create_future()
        self._pending[(answer_key, seq)] = future
        if restore:
            self._restores.add(seq)
        try:
            await self._send({key: {**body, "id": seq}})
            try:
                return await asyncio.wait_for(future, timeout=timeout_s)
            except asyncio.TimeoutError:
                return NavLinkError(f"no {key} answer from the nav relay within {timeout_s:g}s")
            except NavLinkError as exc:  # the child went away while we waited
                return exc
        finally:
            self._pending.pop((answer_key, seq), None)
            self._restores.discard(seq)
            if not future.done():
                future.cancel()

    def _fail_pending(self, reason: str) -> None:
        for future in self._pending.values():
            if not future.done():
                future.set_exception(NavLinkError(reason))

    async def cancel_goal(self) -> bool:
        """Ask the child to cancel the active goal. Never raises: it is called
        on the stop path, after the drive is already stopped. False when it
        could not be sent."""
        try:
            await self._send({"cancel": True})
        except NavLinkError as exc:
            logger.warning("nav goal cancel not sent: %s", exc)
            return False
        return True

    async def skip_wait(self) -> bool:
        """Ask the child to cut the tree's recovery wait short. Never raises;
        False when it could not be sent (the wait then runs its 5 s)."""
        try:
            await self._send({"skip_wait": True})
        except NavLinkError as exc:
            logger.warning("nav skip_wait not sent: %s", exc)
            return False
        return True

    async def close(self) -> None:
        """Cancel any goal, then end the child: EOF first (it cancels again and
        exits cleanly), terminate if it lingers, kill if that fails. Never
        raises, safe twice."""
        if self._closed:
            return
        self._closed = True
        self.restart_note = None
        proc = self._proc
        if proc is not None and proc.returncode is None:
            if self.available:
                await self.cancel_goal()
            try:
                proc.stdin.close()
            except Exception:  # noqa: BLE001 -- closing a dead pipe
                pass
            if not await self._wait_exit(proc, CLOSE_WAIT_S):
                self._signal(proc, "terminate")
                if not await self._wait_exit(proc, TERMINATE_WAIT_S):
                    self._signal(proc, "kill")
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
        if self._failure is None:
            self._failure = "nav relay closed"

    # -- internals -------------------------------------------------------

    async def _send(self, obj: dict) -> None:
        reason = self.unavailable_reason()
        if reason is not None:
            raise NavLinkError(reason)
        line = (json.dumps(obj) + "\n").encode()
        stdin = self._proc.stdin
        async with self._write_lock:
            try:
                stdin.write(line)
                await asyncio.wait_for(stdin.drain(), timeout=WRITE_TIMEOUT_S)
            except asyncio.TimeoutError:
                reason = self._fail(f"nav relay not reading (drain >{WRITE_TIMEOUT_S:g}s)")
                raise NavLinkError(reason) from None
            except (BrokenPipeError, ConnectionResetError, OSError) as exc:
                raise NavLinkError(self._fail(f"nav relay write failed: {exc!r}")) from exc

    def _fail(self, reason: str) -> str:
        """Sticky, and kills the child: a child we have given up on must not
        keep a goal running behind our back."""
        self._failure = reason
        logger.warning(reason)
        self._fail_pending(reason)
        if self._proc is not None and self._proc.returncode is None:
            self._signal(self._proc, "kill")
        return reason

    @staticmethod
    def _signal(proc: ProcessLike, how: str) -> None:
        try:
            getattr(proc, how)()
        except ProcessLookupError:
            pass

    @staticmethod
    async def _wait_exit(proc: ProcessLike, timeout_s: float) -> bool:
        try:
            await asyncio.wait_for(proc.wait(), timeout=timeout_s)
        except asyncio.TimeoutError:
            return False
        return True

    async def _read_stdout(self) -> None:
        try:
            while True:
                raw = await self._proc.stdout.readline()
                if not raw:
                    self._stdout_closed = True
                    logger.warning("nav relay stdout closed (exit code %s)", self._proc.returncode)
                    # Nothing more will be answered: say so now, not at the timeout.
                    self._fail_pending("nav relay stdout closed")
                    return
                self._handle(raw)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            # _fail, not just the reason: a child we can no longer hear must
            # not keep a goal running behind our back.
            self._fail(f"nav relay stdout failed: {exc!r}")

    def _log_idle_relocalisation(self, sample: IdleRelocalisation) -> None:
        def share(value: Optional[float]) -> str:
            return "?" if value is None else f"{value:.2f}"

        if sample.outcome == "reseeded":
            logger.info(
                "idle re-localisation: the lidar moved the robot's pose %.2f m and %.1f deg "
                "(fit %s -> %s; %d idle check(s) had agreed before it)",
                sample.moved_m, sample.turned_deg, share(sample.fit_before), share(sample.fit),
                sample.oks)
        elif sample.outcome == "lost":
            now = sample.captured_at
            last = self._idle_lost_logged_at
            if last is not None and now - last < IDLE_LOST_LOG_EVERY_S:
                self._idle_lost_unlogged += 1
                logger.debug("idle re-localisation: still lost (%s)", sample.reason)
                return
            unlogged, self._idle_lost_unlogged = self._idle_lost_unlogged, 0
            self._idle_lost_logged_at = now
            logger.warning(
                "idle re-localisation: the lidar scan does not clearly match the map where AMCL "
                "has the robot (%s, fit %s) -- its position on the console may be wrong, and the "
                "pre-walk check would refuse a walk from here; set its position again%s", sample.reason,
                share(sample.fit), f" ({unlogged} more since the last warning)" if unlogged else "")
        else:
            # "dropped" (the robot moved or a goal began while matching) and
            # "unavailable" (too few scan points) are routine.
            logger.debug("idle re-localisation %s (%s)", sample.outcome, sample.reason)

    def _on_localiser(self, mode: str, status: Optional[CloudLocaliserStatus]) -> None:
        """Keep and log a `localiser` line, and tell the listener."""
        previous_mode, previous = self.localiser_mode, self.last_localiser
        self.localiser_mode = mode
        self.last_localiser = status
        if mode != previous_mode:
            logger.info("nav localiser: %s", "the cloud localiser (3D)" if mode == "cloud" else "AMCL")
        if status is not None:
            changed = previous is None or (previous.state, previous.reason) != (status.state, status.reason)
            if changed:
                # The lidar's word on the pose, as a placement's is
                # (LocalisationVerdict): pose_memory saves only while it is good.
                if status.localised:
                    self._verdict(True, "the cloud localiser is localised", "cloud")
                elif status.state == "not_localised":
                    self._verdict(False, f"the cloud localiser is not localised ({status.reason})", "cloud")
            now = status.captured_at
            if changed or self._cloud_logged_at is None or now - self._cloud_logged_at >= CLOUD_STATUS_LOG_EVERY_S:
                self._cloud_logged_at = now

                def num(value: Optional[float]) -> str:
                    return "?" if value is None else f"{value:.2f}"

                (logger.info if status.localised or not changed else logger.warning)(
                    "cloud localiser %s%s (fit %s, dynamic %s, matched %s)", status.state,
                    f" ({status.reason})" if status.reason else "", num(status.fit),
                    num(status.dynamic_share), "?" if status.matched is None else status.matched)
            if previous is not None and status.locate is not None and (
                    previous.locate is None or previous.locate.seq != status.locate.seq):
                loc = status.locate
                (logger.info if loc.accepted else logger.warning)(
                    "cloud localiser locate %d (%s): %s in %s s (fit %s, rival ratio %s)", loc.seq, loc.source,
                    "accepted" if loc.accepted else f"refused, {loc.reason}",
                    "?" if loc.seconds is None else f"{loc.seconds:.1f}",
                    "?" if loc.fit is None else f"{loc.fit:.2f}",
                    "?" if loc.rival_ratio is None else f"{loc.rival_ratio:.2f}")
        listener = self.on_localiser
        if listener is not None:
            try:
                listener(mode, status)
            except Exception:
                logger.exception("nav localiser listener failed")

    def _verdict(self, good: bool, what: str, source: Optional[str] = None) -> None:
        self.last_localisation = LocalisationVerdict(good, what, self._clock(), source)

    def _note_verdict(self, answer, restore: bool) -> None:
        """Keep what a placement, restore or pre-walk check said about the
        pose AMCL now has (LocalisationVerdict)."""
        if isinstance(answer, PlacedPose):
            name = "the restored pose" if restore else "a placement"
            source = "restore" if restore else "placement"
            if not answer.published:
                return  # AMCL was given nothing: nothing was judged
            if answer.matched:
                self._verdict(True, f"the lidar matched {name}", source)
            else:
                self._verdict(False, f"the lidar could not confirm {name} ({answer.reason})", source)
        elif answer.outcome in ("ok", "reseeded"):
            self._verdict(True, f"the pre-walk check {'passed' if answer.outcome == 'ok' else 'corrected it'}",
                          "check")
        elif answer.outcome == "lost":
            self._verdict(False, f"the pre-walk check found it lost ({answer.reason})", "check")

    def _skip(self, raw) -> None:
        self._skipped_lines += 1
        # Warn once, then quietly count: a child gone wrong at 20 Hz must not
        # flood the journal.
        log = logger.warning if self._skipped_lines == 1 else logger.debug
        log("skipping malformed nav relay line (%d so far): %r", self._skipped_lines, raw[:200])

    def _handle(self, raw) -> None:
        try:
            msg = json.loads(raw)
        except ValueError:  # includes undecodable bytes
            msg = None
        if not isinstance(msg, dict):
            self._skip(raw)
            return
        if msg.get("ready") is True:
            self._ready.set()
        elif "cmd_vel" in msg:
            values = _fields(msg["cmd_vel"], ("vx", "vy", "wz"))
            if values is None:
                self._skip(raw)
                return
            self.last_cmd_vel = CmdVel(*values, captured_at=self._clock())
        elif "odom" in msg:
            values = _fields(msg["odom"], ("vx", "vy", "wz"))
            if values is None:
                # Skipped, not cleared: the last good one ages into stale.
                self._skip(raw)
                return
            self.last_odom = OdomTwist(*values, captured_at=self._clock())
        elif "pose" in msg:
            values = _fields(msg["pose"], ("x", "y", "yaw", "cov_xy", "cov_yaw"))
            if values is None:
                self._skip(raw)
                return
            self.last_pose = PoseSample(*values, captured_at=self._clock())
        elif "scan" in msg:
            sample = _scan_sample(msg["scan"])
            if sample is None:
                self._skip(raw)
                return
            listener = self.on_scan
            if listener is not None:
                try:
                    listener(sample)
                except Exception:
                    # Twice a second: say it once, then count quietly.
                    self._scan_listener_failures += 1
                    if self._scan_listener_failures == 1:
                        logger.exception("nav scan listener failed")
        elif "local_scan" in msg:
            local = _local_scan_sample(msg["local_scan"], self._clock())
            if local is None:
                # Skipped, not cleared: the last good one ages into stale.
                self._skip(raw)
                return
            self.last_local_scan = local
        elif "nav_path" in msg:
            path = _nav_path_sample(msg["nav_path"])
            if path is None:
                self._skip(raw)
                return
            if path.goal != self.goal_seq:
                logger.debug("nav path for goal %d ignored: the latest goal is %d",
                             path.goal, self.goal_seq)
                return
            self.last_nav_path = path
            self.last_nav_path_at = self._clock()
            listener = self.on_nav_path
            if listener is not None:
                try:
                    listener(path)
                except Exception:
                    # Twice a second: say it once, then count quietly.
                    self._nav_path_listener_failures += 1
                    if self._nav_path_listener_failures == 1:
                        logger.exception("nav path listener failed")
        elif "scans" in msg:
            ages = _scan_ages(msg["scans"])
            if ages is None:
                # Skipped, not cleared: the last good report keeps ageing, so
                # a child that only ever writes garbage still reads as stale.
                self._skip(raw)
                return
            self.last_scans = ScanReport(ages=ages, captured_at=self._clock())
        elif "rear" in msg:
            body = msg["rear"]
            room = body.get("turn_room", False) if isinstance(body, dict) else None
            if not isinstance(body, dict) or type(body.get("clear")) is not bool or type(room) is not bool:
                self._skip(raw)
                return
            self.last_rear = RearReport(clear=body["clear"], captured_at=self._clock(), turn_room=room)
        elif "steering_failed" in msg:
            body = msg["steering_failed"]
            if not isinstance(body, dict) or type(body.get("boxed_in")) is not bool:
                self._skip(raw)
                return
            self.last_steering_failure = SteeringFailureReport(
                boxed_in=body["boxed_in"], captured_at=self._clock())
        elif "speed_limit" in msg:
            body = msg["speed_limit"]
            value = body.get("value") if isinstance(body, dict) else None
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or type(body.get("percentage")) is not bool):
                self._skip(raw)
                return
            self.last_speed_limit = SpeedLimitReport(
                value=float(value), percentage=body["percentage"], captured_at=self._clock())
        elif "controller" in msg:
            body = msg["controller"]
            if (not isinstance(body, dict) or body.get("name") not in CONTROLLER_NAMES
                    or type(body.get("available")) is not bool
                    or not (body.get("why") is None or isinstance(body.get("why"), str))):
                self._skip(raw)
                return
            # Not logged here: the child has written it to the journal already.
            self.last_controller = ControllerReport(
                name=body["name"], available=body["available"], why=body.get("why"),
                captured_at=self._clock())
        elif "goal_state" in msg:
            word = msg["goal_state"]
            if word not in GOAL_STATES:
                self._skip(raw)
                return
            seq = msg.get("goal")
            if type(seq) is not int or seq != self.goal_seq:
                logger.info("nav goal %s for goal %r ignored: the latest goal is %d",
                            word, seq, self.goal_seq)
                return
            self.goal_state = word
            logger.info("nav goal %d %s", seq, word)
            listener = self.on_goal_state
            if listener is not None:
                try:
                    listener(seq, word)
                except Exception:
                    logger.exception("nav goal_state listener failed")
        elif "initial_pose_result" in msg or "locate_result" in msg:
            key = "initial_pose_result" if "initial_pose_result" in msg else "locate_result"
            body = msg[key]
            parse = _placed_pose if key == "initial_pose_result" else _localisation_check
            answer = parse(body)
            seq = body.get("id") if isinstance(body, dict) else None
            if answer is None or type(seq) is not int:
                # Skipped: the waiter times out, and for a check that is a
                # refusal -- never a pass read from a line we cannot parse.
                self._skip(raw)
                return
            # Kept whether or not anyone still waits: a late answer is still
            # the lidar's word on the pose AMCL now has.
            self._note_verdict(answer, key == "initial_pose_result" and seq in self._restores)
            future = self._pending.get((key, seq))
            if future is None or future.done():
                logger.info("nav relay %s for request %d ignored: nothing is waiting for it", key, seq)
                return
            future.set_result(answer)
        elif "load_map_result" in msg:
            body = msg["load_map_result"]
            answer = _map_load(body)
            seq = body.get("id") if isinstance(body, dict) else None
            if answer is None or type(seq) is not int:
                # Skipped: the waiter times out, which fails the reload.
                self._skip(raw)
                return
            (logger.info if answer.ok else logger.warning)(
                "nav relay load_map %d (%s): %s", seq, answer.kind,
                f"loaded {answer.url}" if answer.ok else answer.reason)
            future = self._pending.get(("load_map_result", seq))
            if future is None or future.done():
                logger.info("nav relay load_map_result for request %d ignored: nothing is waiting for it", seq)
                return
            future.set_result(answer)
        elif "set_floor_result" in msg:
            body = msg["set_floor_result"]
            seq = body.get("id") if isinstance(body, dict) else None
            ok = body.get("ok") if isinstance(body, dict) else None
            reason = body.get("reason") if isinstance(body, dict) else None
            if type(seq) is not int or type(ok) is not bool or (reason is not None and not isinstance(reason, str)):
                self._skip(raw)
                return
            answer = None if ok else (reason or "the floor was not selected")
            (logger.info if ok else logger.warning)("nav relay set_floor %d: %s", seq, "done" if ok else answer)
            future = self._pending.get(("set_floor_result", seq))
            if future is not None and not future.done():
                future.set_result(answer)
        elif "stairs_obstacles_result" in msg:
            body = msg["stairs_obstacles_result"]
            seq = body.get("id") if isinstance(body, dict) else None
            ok = body.get("ok") if isinstance(body, dict) else None
            reason = body.get("reason") if isinstance(body, dict) else None
            if type(seq) is not int or type(ok) is not bool or (reason is not None and not isinstance(reason, str)):
                self._skip(raw)
                return
            answer = None if ok else (reason or "the obstacle layers were not switched")
            (logger.warning if ok else logger.error)(
                "nav relay stairs_obstacles %d (%s): %s; layers it does not have: %s", seq,
                "on" if body.get("on") else "OFF", "done" if ok else answer, body.get("absent") or "none")
            future = self._pending.get(("stairs_obstacles_result", seq))
            if future is not None and not future.done():
                future.set_result(answer)
        elif "clear_costmaps_result" in msg:
            body = msg["clear_costmaps_result"]
            seq = body.get("id") if isinstance(body, dict) else None
            ok = body.get("ok") if isinstance(body, dict) else None
            reason = body.get("reason") if isinstance(body, dict) else None
            if type(seq) is not int or type(ok) is not bool or (reason is not None and not isinstance(reason, str)):
                self._skip(raw)
                return
            answer = None if ok else (reason or "the costmaps were not cleared")
            (logger.info if ok else logger.warning)(
                "nav relay clear_costmaps %d: %s", seq, "cleared" if ok else answer)
            future = self._pending.get(("clear_costmaps_result", seq))
            if future is not None and not future.done():
                future.set_result(answer)
        elif "route_options_result" in msg:
            body = msg["route_options_result"]
            answer = _route_options(body)
            seq = body.get("id") if isinstance(body, dict) else None
            if answer is None or type(seq) is not int:
                # Skipped: the waiter times out, and no option is offered.
                self._skip(raw)
                return
            logger.info(
                "nav relay route options %d in %d ms: %d route(s)%s%s%s%s", seq, answer.ms, len(answer.routes),
                ", nearest" if answer.nearest else "", ", back" if answer.back else "",
                f" ({answer.reason})" if answer.reason else "",
                ("; " + "; ".join(answer.notes)) if answer.notes else "")
            future = self._pending.get(("route_options_result", seq))
            if future is not None and not future.done():
                future.set_result(answer)
        elif "idle_relocalise" in msg:
            sample = _idle_relocalisation(msg["idle_relocalise"], self._clock())
            if sample is None:
                self._skip(raw)
                return
            self.last_idle_relocalise = sample
            self.idle_relocalise_oks += sample.oks
            self._log_idle_relocalisation(sample)
            if sample.outcome == "reseeded":
                self._verdict(True, "an idle check corrected it", "idle")
            elif sample.outcome == "lost":
                self._verdict(False, f"an idle check found it lost ({sample.reason})", "idle")
        elif "walk_check" in msg:
            sample = _walk_check(msg["walk_check"], self._clock())
            if sample is None:
                self._skip(raw)
                return
            if sample.goal != self.goal_seq:
                logger.debug("nav walk check for goal %d ignored: the latest goal is %d",
                             sample.goal, self.goal_seq)
                return
            self.last_walk_check = sample
            listener = self.on_walk_check
            if listener is not None:
                try:
                    listener(sample)
                except Exception:
                    logger.exception("nav walk check listener failed")
        elif "localiser" in msg:
            parsed = _localiser_line(msg["localiser"], self._clock())
            if parsed is None:
                self._skip(raw)
                return
            self._on_localiser(*parsed)
        elif "calib_turn" in msg or "calib_tilt" in msg:
            key = "calib_turn" if "calib_turn" in msg else "calib_tilt"
            body = msg[key]
            if not isinstance(body, dict):
                self._skip(raw)
                return
            listener = self.on_calibration
            if listener is not None:
                try:
                    listener(key, body)
                except Exception:
                    self._calibration_failures += 1
                    if self._calibration_failures == 1:
                        logger.exception("nav calibration listener failed")
        elif "find_result" in msg:
            body = msg["find_result"]
            answer = _find_result(body)
            seq = body.get("id") if isinstance(body, dict) else None
            if answer is None or type(seq) is not int:
                # Skipped: the waiter times out, and nothing is said placed.
                self._skip(raw)
                return
            if answer.placed:
                # Kept whether or not anyone still waits, as a placement's is.
                self._verdict(True, "the 3-D map found it", "find")
            future = self._pending.get(("find_result", seq))
            if future is None or future.done():
                logger.info("nav relay find_result for request %d ignored: nothing is waiting for it", seq)
                return
            future.set_result(answer)
        elif "finder" in msg:
            body = msg["finder"]
            if not isinstance(body, dict) or type(body.get("available")) is not bool:
                self._skip(raw)
                return
            if body["available"] != self.finder_available:
                logger.info("nav 3-D finder: %s", "up (beside AMCL)" if body["available"] else "not running")
            self.finder_available = body["available"]
        elif "plan_length_result" in msg:
            body = msg["plan_length_result"]
            answer = _plan_length(body)
            seq = body.get("id") if isinstance(body, dict) else None
            if answer is None or type(seq) is not int:
                self._skip(raw)  # the waiter times out: the length is not known
                return
            future = self._pending.get(("plan_length_result", seq))
            if future is not None and not future.done():
                future.set_result(answer)
        elif "doorway_result" in msg:
            body = msg["doorway_result"]
            seq = body.get("id") if isinstance(body, dict) else None
            if type(seq) is not int:
                self._skip(raw)
                return
            state = body.get("state")
            if state not in DOORWAY_STATES:
                self._skip(raw)
                state = "unknown"
            future = self._pending.get(("doorway_result", seq))
            if future is not None and not future.done():
                future.set_result(state)
        elif "detect_stairs_result" in msg:
            body = msg["detect_stairs_result"]
            seq = body.get("id") if isinstance(body, dict) else None
            if type(seq) is not int:
                self._skip(raw)
                return
            detection = _stair_detection(body.get("detection"))
            if detection is False:
                self._skip(raw)  # answered, but unusable: not seen
                detection = None
            reason = body.get("reason") if isinstance(body.get("reason"), str) else None
            frames = body.get("frames") if type(body.get("frames")) is int else 0
            future = self._pending.get(("detect_stairs_result", seq))
            if future is not None and not future.done():
                future.set_result((detection, reason, frames))
        elif "error" in msg:
            logger.warning("nav relay: %s", msg["error"])
        else:
            self._skip(raw)


def spawn_nav_relay(
    python: str, domain_id: int, max_speed_mps: float, scan_hz: float = SCAN_FEED_HZ,
    idle_relocalise: bool = True, walk_check: bool = True,
) -> Callable[[], Awaitable[ProcessLike]]:
    """The real spawner. The child inherits the bridge's environment, and
    `python` (NAV_PYTHON) must be one that can import rclpy: on a device,
    scripts/ros2_python.sh, which loads ROS 2 for the child alone. `scan_hz`
    (NAV_SCAN_HZ) is the scan feed's rate; 0 turns it off in the child.
    `idle_relocalise` False (NAV_IDLE_RELOCALISE=false) passes
    --no-idle-relocalise, and the child then never re-checks on its own.
    `walk_check` False (NAV_WALK_CHECK=false) passes --no-walk-check, and
    the child then sends no walk_check lines."""
    bridge_dir = os.path.dirname(os.path.abspath(__file__))
    extra = (() if idle_relocalise else ("--no-idle-relocalise",)) + (
        () if walk_check else ("--no-walk-check",))

    async def spawn() -> ProcessLike:
        return await asyncio.create_subprocess_exec(
            python,
            os.path.join(bridge_dir, "nav_relay_process.py"),
            "--domain",
            str(int(domain_id)),
            "--max-speed",
            str(float(max_speed_mps)),
            "--scan-hz",
            str(float(scan_hz)),
            *extra,
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            cwd=bridge_dir,
        )

    return spawn
