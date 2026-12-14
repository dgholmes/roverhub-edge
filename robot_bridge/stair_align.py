"""Line the robot up with a flight, on any landing (2026-12-12; design section 5).

GOAL
----
On the flight's centre line, facing up (or down) the flight, with base_link
`standoff` before the first riser (going down: before the drop edge), within
0.08 m laterally and 3 deg in yaw. Standoff is BODY CENTRE TO RISER LINE:
0.55 m by default, shrinking on a small landing to half the body length plus
0.05 m (0.43 m: the nose 5 cm off the riser) and no further. Only when
nothing from 0.55 down to 0.43 m fits (or no plan reaches it) are LARGER
standoffs tried, 0.60 m up to MAX_STANDOFF_M (0.90 m) in 0.05 m steps
(2026-12-12): standing further back on level floor and walking straight onto
the flight is safe, and on PICT's 3F the stored grid plus the backend's
stairwell burn (BURN_MARGIN_M, 0.15 m past the top flight's end) block the
last 0.13-0.18 m before the top edge, so no standoff up to 0.55 m fits there.
Whoever walks onto the flight afterwards walks from the standoff CHOSEN
(AlignmentPlan.standoff_m), never the constant.

THE APPROACH (2026-12-12, opt-in: `approach`). With a larger standoff more
level floor lies between the goal and the edge, and the robot walks it
straight. A standoff counts only if that straight -- from the goal until the
body's front reaches the edge -- is free, except the last
APPROACH_EXEMPT_BACK_M (0.20 m: the backend's 0.15 m burn plus a 0.05 m grid
cell) before the edge, across the flight's width plus the same margin either
side: that strip is the stairwell itself on an upper floor. Entry line-ups
pass it (StairsAligner); landings do not (their free space is the landing's
polygons, which end at the next flight).

PRIMITIVES
----------
Only what the controller does well: TurnInPlace and Straight (forward, or a
short way back). Never crab, never arc onto a step. Every pose the body
sweeps -- the rectangle rotating through each turn, translating through each
straight -- is checked against the free space it may use.

PLANS
-----
Tried in this order, the cheapest valid plan of each kind kept:

  square-up  P -> S -> G: walk to a staging point S on the centre line
             further back, turn in place to face the flight there, walk
             straight in to the standoff. Preferred: the robot is square
             before it nears the edge (what Spot does with its 1.12 m clear
             patch), and the last straight is along the centre line.
  direct     P -> G, then turn to face the flight at G.
  via        P -> R -> S -> G with one waypoint R anywhere free: a landing
             corner, the far side of a switchback.
  lattice    a bounded search over turn / straight / back moves for what the
             families cannot do: shuffles and three-point turns in a space
             barely larger than the body's 0.845 m turning diagonal.

The three families are tried at every standoff (largest first) before the
lattice, which runs only at the lattice_standoffs (2) smallest -- the most
room behind the goal, and it is slow when it fails. The larger standoffs are
a second round, only after the first (0.55 -> 0.43 m) found nothing, with the
same rule (families at each, smallest first; the lattice at the 2 smallest),
so every line-up that passed at 0.55 m or less keeps its plan. Back moves: at most
max_back_m (0.4 m) each and max_total_back_m (1.2 m) in all. A plan's
consecutive moves are merged (simplify): fewer stops and starts, each merged
move sweeping a subset of what it replaces.

If nothing fits it refuses BEFORE anything moves, with the reason (the
standoff goal does not fit, or no plan reaches it).

`AlignmentLoop` is the closed loop: after the primitives run, a fresh
detection gives the error; within tolerance it is done, otherwise it
replans, a bounded number of times, then refuses.

numpy only; pure: no ROS, no robot.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field, replace
from typing import Callable, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

BODY_LENGTH_M = 0.76
BODY_WIDTH_M = 0.37
DEFAULT_STANDOFF_M = 0.55
MIN_STANDOFF_M = BODY_LENGTH_M / 2 + 0.05     # 0.43: the nose 5 cm off the riser
# Only when nothing from DEFAULT down to MIN fits: further back, up to this.
MAX_STANDOFF_M = 0.90
EXTEND_STEP_M = 0.05
# The approach's exempt strip before the edge: the backend's stairwell burn
# (roverhub-backend maps/stair_burn.py BURN_MARGIN_M, 0.15 m past each flight
# end and side) plus one 0.05 m planning-grid cell.
STAIRWELL_BURN_M = 0.15
APPROACH_EXEMPT_BACK_M = STAIRWELL_BURN_M + 0.05
LATERAL_TOL_M = 0.08
YAW_TOL_DEG = 3.0

Pose = Tuple[float, float, float]


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------
# Free space.

@dataclass
class FreeSpace:
    """Where the body may be: a boolean grid (True = free), row = y, col = x,
    cell (0, 0)'s lower-left corner at `origin`. Outside the grid is not
    free. Treat unknown as not free when building one."""

    grid: np.ndarray
    resolution: float
    origin: Tuple[float, float]

    def free(self, xy: np.ndarray) -> np.ndarray:
        xy = np.asarray(xy, dtype=float)
        col = np.floor((xy[..., 0] - self.origin[0]) / self.resolution).astype(np.int64)
        row = np.floor((xy[..., 1] - self.origin[1]) / self.resolution).astype(np.int64)
        h, w = self.grid.shape
        inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
        out = np.zeros(col.shape, bool)
        out[inside] = self.grid[row[inside], col[inside]]
        return out

    @classmethod
    def from_predicate(cls, predicate: Callable[[np.ndarray, np.ndarray], np.ndarray],
                       bounds: Tuple[float, float, float, float], resolution: float = 0.025) -> "FreeSpace":
        """Rasterise `predicate(x, y) -> bool array` over bounds (x0, y0, x1, y1)."""
        x0, y0, x1, y1 = bounds
        xs = x0 + (np.arange(int(math.ceil((x1 - x0) / resolution))) + 0.5) * resolution
        ys = y0 + (np.arange(int(math.ceil((y1 - y0) / resolution))) + 0.5) * resolution
        xx, yy = np.meshgrid(xs, ys)
        return cls(np.asarray(predicate(xx, yy), bool), resolution, (x0, y0))

    @classmethod
    def from_polygons(cls, polygons: Sequence[Sequence[Tuple[float, float]]],
                      resolution: float = 0.025, pad: float = 0.1) -> "FreeSpace":
        """The union of free polygons (a landing, a corridor), everything else
        blocked."""
        pts = np.array([p for poly in polygons for p in poly], float)
        x0, y0 = pts.min(axis=0) - pad
        x1, y1 = pts.max(axis=0) + pad

        def inside(xx, yy):
            out = np.zeros(xx.shape, bool)
            for poly in polygons:
                out |= _point_in_polygon(xx, yy, np.asarray(poly, float))
            return out

        return cls.from_predicate(inside, (x0, y0, x1, y1), resolution)


def _point_in_polygon(xx: np.ndarray, yy: np.ndarray, poly: np.ndarray) -> np.ndarray:
    inside = np.zeros(xx.shape, bool)
    n = len(poly)
    for i in range(n):
        xa, ya = poly[i]
        xb, yb = poly[(i + 1) % n]
        crosses = ((ya > yy) != (yb > yy))
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = xa + (yy - ya) * (xb - xa) / (yb - ya)
        inside ^= crosses & (xx < xint)
    return inside


# ---------------------------------------------------------------------------
# The body.

@dataclass(frozen=True)
class Footprint:
    length: float = BODY_LENGTH_M
    width: float = BODY_WIDTH_M
    margin: float = 0.02
    spacing: float = 0.02

    def samples(self) -> np.ndarray:
        """Points covering the inflated rectangle (perimeter at `spacing`,
        interior at 2x), in the body frame."""
        hl = self.length / 2 + self.margin
        hw = self.width / 2 + self.margin
        nx = max(2, int(math.ceil(2 * hl / self.spacing)) + 1)
        ny = max(2, int(math.ceil(2 * hw / self.spacing)) + 1)
        xs = np.linspace(-hl, hl, nx)
        ys = np.linspace(-hw, hw, ny)
        per = np.concatenate([np.column_stack([xs, np.full(nx, -hw)]), np.column_stack([xs, np.full(nx, hw)]),
                              np.column_stack([np.full(ny, -hl), ys]), np.column_stack([np.full(ny, hl), ys])])
        ix = np.linspace(-hl, hl, max(2, nx // 2))
        iy = np.linspace(-hw, hw, max(2, ny // 2))
        gx, gy = np.meshgrid(ix, iy)
        return np.concatenate([per, np.column_stack([gx.ravel(), gy.ravel()])])

    @property
    def turn_radius(self) -> float:
        return math.hypot(self.length / 2 + self.margin, self.width / 2 + self.margin)

_DEFAULT_FOOTPRINT = Footprint()  # frozen: one shared default is safe


class _Checker:
    """Pose and sweep checks against a FreeSpace, cached."""

    def __init__(self, space: FreeSpace, footprint: Footprint) -> None:
        self.space = space
        self.fp = footprint
        self.samples = footprint.samples()
        self.cache: Dict[Tuple[int, int, int], bool] = {}

    def poses_free(self, poses: np.ndarray) -> bool:
        poses = np.asarray(poses, float).reshape(-1, 3)
        keys = [(int(round(x * 200)), int(round(y * 200)), int(round(math.degrees(t) * 4)) % 1440)
                for x, y, t in poses]
        todo = [i for i, k in enumerate(keys) if k not in self.cache]
        if todo:
            pp = poses[todo]
            c, s = np.cos(pp[:, 2])[:, None], np.sin(pp[:, 2])[:, None]
            sx, sy = self.samples[:, 0][None, :], self.samples[:, 1][None, :]
            xy = np.stack([pp[:, 0:1] + c * sx - s * sy, pp[:, 1:2] + s * sx + c * sy], axis=-1)
            ok = self.space.free(xy).all(axis=1)
            for i, v in zip(todo, ok, strict=True):
                self.cache[keys[i]] = bool(v)
        return all(self.cache[k] for k in keys)

    def turn_free(self, x: float, y: float, yaw_from: float, delta: float, step_deg: float = 2.0) -> bool:
        n = max(1, int(math.ceil(abs(math.degrees(delta)) / step_deg)))
        yaws = yaw_from + np.linspace(0.0, delta, n + 1)
        return self.poses_free(np.column_stack([np.full(n + 1, x), np.full(n + 1, y), yaws]))

    def straight_free(self, x: float, y: float, yaw: float, dist: float) -> bool:
        step = self.space.resolution / 2
        n = max(1, int(math.ceil(abs(dist) / step)))
        ds = np.linspace(0.0, dist, n + 1)
        return self.poses_free(np.column_stack([x + ds * math.cos(yaw), y + ds * math.sin(yaw),
                                                np.full(n + 1, yaw)]))


# ---------------------------------------------------------------------------
# Plans.

@dataclass(frozen=True)
class TurnInPlace:
    delta_rad: float          # + anticlockwise
    to_yaw_rad: float


@dataclass(frozen=True)
class Straight:
    distance_m: float         # + forward, - back


Primitive = Union[TurnInPlace, Straight]


@dataclass(frozen=True)
class StairTarget:
    """The flight's start line: its midpoint and the heading the robot must
    face (ascent going up; descent going down), in the same frame as the
    robot pose and the free space."""

    x: float
    y: float
    heading_rad: float

    @classmethod
    def from_detection(cls, det, robot_pose: Pose = (0.0, 0.0, 0.0), *, going_down: bool = False) -> "StairTarget":
        """From a StairDetection (body frame) of a robot at `robot_pose`. Going
        up, face the ascent; going down, face the descent (detection heading
        + pi)."""
        c, s = math.cos(robot_pose[2]), math.sin(robot_pose[2])
        ex, ey = det.edge_xy
        heading = robot_pose[2] + det.heading_rad + (math.pi if going_down else 0.0)
        return cls(robot_pose[0] + c * ex - s * ey, robot_pose[1] + s * ex + c * ey, _wrap(heading))


@dataclass(frozen=True)
class AlignmentPlan:
    primitives: Tuple[Primitive, ...]
    goal: Pose
    standoff_m: float
    kind: str                       # square-up | direct | via | lattice | none (already aligned)
    cost: float
    forward_m: float
    back_m: float
    turn_rad: float
    poses: Tuple[Pose, ...] = field(default=(), compare=False)   # after each primitive


@dataclass(frozen=True)
class AlignmentRefusal:
    reason: str      # goal_does_not_fit | approach_blocked | no_plan | iterations_exhausted | start_not_free
    detail: str


@dataclass(frozen=True)
class AlignParams:
    standoff_m: float = DEFAULT_STANDOFF_M
    min_standoff_m: float = MIN_STANDOFF_M
    standoff_step_m: float = 0.02
    max_standoff_m: float = MAX_STANDOFF_M     # the second round's limit (<= standoff_m: no second round)
    extend_step_m: float = EXTEND_STEP_M
    max_back_m: float = 0.40              # one back move
    max_total_back_m: float = 1.2         # all back moves of one plan together
    lattice_standoffs: int = 2            # the lattice runs at this many standoffs (smallest first)
    stage_extra_m: Tuple[float, ...] = (0.25, 0.15, 0.35, 0.5, 0.1, 0.7, 0.05, 1.0)
    waypoint_step_m: float = 0.1
    turn_cost_m_per_rad: float = 0.25
    back_cost_factor: float = 1.5
    primitive_cost_m: float = 0.05
    direct_penalty_m: float = 0.3        # prefer squaring up on the centre line
    lattice_expansions: int = 40000
    lateral_tol_m: float = LATERAL_TOL_M
    yaw_tol_deg: float = YAW_TOL_DEG
    along_tol_m: float = 0.05

_DEFAULT_ALIGN_PARAMS = AlignParams()  # frozen: one shared default is safe


@dataclass(frozen=True)
class Approach:
    """Check the straight walk from the standoff to the edge (module
    docstring, THE APPROACH): free except `exempt_back_m` before the edge,
    `exempt_half_width_m` either side of the centre line."""

    exempt_half_width_m: float
    exempt_back_m: float = APPROACH_EXEMPT_BACK_M
    # False (a climb UP, 2026-12-13): a blocked straight-in is planned without
    # the check rather than refused -- the grid reads the bottom steps as
    # blocked. True (going DOWN, a drop ahead): refused, as before.
    required: bool = True

    @classmethod
    def for_flight(cls, width_m: Optional[float], required: bool = True) -> "Approach":
        """The flight's width (None: 1.1 m, PICT's) plus the burn and a cell either side."""
        w = float(width_m) if width_m else 1.1
        return cls(w / 2 + APPROACH_EXEMPT_BACK_M, required=required)


def standoff_rounds(prm: AlignParams) -> Tuple[Tuple[float, ...], Tuple[float, ...]]:
    """(preferred: standoff_m down to min_standoff_m; larger: from one step
    past standoff_m up to max_standoff_m), each in the order tried."""
    first = []
    s = prm.standoff_m
    while s >= prm.min_standoff_m - 1e-9:
        first.append(round(s, 4))
        s -= prm.standoff_step_m
    second = []
    k = 1
    while prm.extend_step_m > 0 and prm.standoff_m + k * prm.extend_step_m <= prm.max_standoff_m + 1e-9:
        second.append(round(prm.standoff_m + k * prm.extend_step_m, 4))
        k += 1
    return tuple(first), tuple(second)


class _ExemptSpace:
    """`space` with the strip before a flight's edge counted free (THE APPROACH)."""

    def __init__(self, space: FreeSpace, target: "StairTarget", approach: Approach) -> None:
        self.space, self.target, self.approach = space, target, approach
        self.resolution = space.resolution

    def free(self, xy: np.ndarray) -> np.ndarray:
        xy = np.asarray(xy, dtype=float)
        c, s = math.cos(self.target.heading_rad), math.sin(self.target.heading_rad)
        dx, dy = xy[..., 0] - self.target.x, xy[..., 1] - self.target.y
        along = dx * c + dy * s
        lateral = -dx * s + dy * c
        exempt = (along >= -self.approach.exempt_back_m) & (np.abs(lateral) <= self.approach.exempt_half_width_m)
        return self.space.free(xy) | exempt


class _StandingSpace:
    """`space` with the robot's own footprint, where it stands, counted free.
    The robot IS there, so those cells are free whatever the grid says
    (2026-12-13, PICT: 0.25 m into a line-up the planning grid put the first
    riser under the body's front and the second try refused start_not_free)."""

    def __init__(self, space, pose: Pose, footprint: "Footprint") -> None:
        self.space, self.pose = space, pose
        self.resolution = space.resolution
        self.hl = footprint.length / 2 + footprint.margin + space.resolution
        self.hw = footprint.width / 2 + footprint.margin + space.resolution

    # The via-waypoint search reads these too: the wrapped space's.
    @property
    def origin(self):
        return self.space.origin

    @property
    def grid(self):
        return self.space.grid

    def free(self, xy: np.ndarray) -> np.ndarray:
        xy = np.asarray(xy, dtype=float)
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        dx, dy = xy[..., 0] - self.pose[0], xy[..., 1] - self.pose[1]
        own = (np.abs(dx * c + dy * s) <= self.hl) & (np.abs(-dx * s + dy * c) <= self.hw)
        return self.space.free(xy) | own


def _approach_clear(chk: "_Checker", target: "StairTarget", standoff: float) -> bool:
    """The straight from the goal at `standoff` until the body's front is at
    the edge, swept against the exempting space."""
    gx, gy, gyaw = _goal(target, standoff)
    dist = standoff - (chk.fp.length / 2 + chk.fp.margin)
    if dist <= 1e-3:
        return True
    return chk.straight_free(gx, gy, gyaw, dist)


def first_fitting_standoff(target: "StairTarget", free_space: FreeSpace, *,
                           footprint: Optional[Footprint] = None, params: AlignParams = _DEFAULT_ALIGN_PARAMS,
                           approach: Optional[Approach] = None) -> Optional[float]:
    """The standoff plan_alignment would aim for first (the goal fits, and
    with `approach` its straight in is clear), or None: none does. For a walk
    that places a goal before the line-up (Nav2's align goal)."""
    fp = footprint or _DEFAULT_FOOTPRINT
    chk = _Checker(free_space, fp)
    achk = _Checker(_ExemptSpace(free_space, target, approach), fp) if approach is not None else None
    for group in standoff_rounds(params):
        for s in group:
            if chk.poses_free(np.array([_goal(target, s)])) and (achk is None or _approach_clear(achk, target, s)):
                return s
    if approach is not None and not approach.required:
        # Up: as plan_alignment, the goal alone counts when no straight-in is clear.
        return first_fitting_standoff(target, free_space, footprint=footprint, params=params)
    return None


def _goal(target: StairTarget, standoff: float) -> Pose:
    return (target.x - standoff * math.cos(target.heading_rad),
            target.y - standoff * math.sin(target.heading_rad), target.heading_rad)


class _Builder:
    """Accumulates primitives from a pose, checking each sweep."""

    def __init__(self, chk: _Checker, pose: Pose, prm: AlignParams) -> None:
        self.chk, self.prm = chk, prm
        self.pose = pose
        self.prims: List[Primitive] = []
        self.poses: List[Pose] = []
        self.fwd = self.back = self.turn = 0.0

    def copy(self) -> "_Builder":
        b = _Builder(self.chk, self.pose, self.prm)
        b.prims, b.poses = list(self.prims), list(self.poses)
        b.fwd, b.back, b.turn = self.fwd, self.back, self.turn
        return b

    def turn_to(self, yaw: float) -> bool:
        x, y, t = self.pose
        d = _wrap(yaw - t)
        if abs(d) < math.radians(0.5):
            self.pose = (x, y, yaw)
            return True
        # the short way round first, the long way if that sweeps into something
        for delta in (d, d - math.copysign(2 * math.pi, d)):
            if self.chk.turn_free(x, y, t, delta):
                self.prims.append(TurnInPlace(delta, _wrap(yaw)))
                self.turn += abs(delta)
                self.pose = (x, y, _wrap(yaw))
                self.poses.append(self.pose)
                return True
        return False

    def go(self, dist: float) -> bool:
        if abs(dist) < 1e-3:
            return True
        if dist < 0 and (-dist > self.prm.max_back_m + 1e-9
                         or self.back - dist > self.prm.max_total_back_m + 1e-9):
            return False
        x, y, t = self.pose
        if not self.chk.straight_free(x, y, t, dist):
            return False
        self.prims.append(Straight(dist))
        if dist > 0:
            self.fwd += dist
        else:
            self.back -= dist
        self.pose = (x + dist * math.cos(t), y + dist * math.sin(t), t)
        self.poses.append(self.pose)
        return True

    def leg_to(self, x: float, y: float) -> List["_Builder"]:
        """Both ways of getting to (x, y): facing it, or backing onto it."""
        dx, dy = x - self.pose[0], y - self.pose[1]
        dist = math.hypot(dx, dy)
        if dist < 0.01:
            return [self.copy()]
        out = []
        face = math.atan2(dy, dx)
        b = self.copy()
        if b.turn_to(face) and b.go(dist):
            out.append(b)
        if dist <= self.prm.max_back_m:
            b = self.copy()
            if b.turn_to(_wrap(face + math.pi)) and b.go(-dist):
                out.append(b)
        return out

    def cost(self) -> float:
        p = self.prm
        return (self.fwd + p.back_cost_factor * self.back + p.turn_cost_m_per_rad * self.turn
                + p.primitive_cost_m * len(self.prims))

    def plan(self, goal: Pose, standoff: float, kind: str, extra: float = 0.0) -> AlignmentPlan:
        return AlignmentPlan(tuple(self.prims), goal, standoff, kind, self.cost() + extra, self.fwd, self.back,
                             self.turn, tuple(self.poses))


def alignment_error(robot_pose: Pose, target: StairTarget, standoff: float) -> Tuple[float, float, float]:
    """(along, lateral, yaw) of the robot against the goal at `standoff`:
    along + = too far from the riser, lateral + = left of the centre line
    (facing the flight), yaw in radians."""
    gx, gy, gyaw = _goal(target, standoff)
    dx, dy = robot_pose[0] - gx, robot_pose[1] - gy
    c, s = math.cos(gyaw), math.sin(gyaw)
    return -(dx * c + dy * s), -dx * s + dy * c, _wrap(robot_pose[2] - gyaw)


def plan_alignment(robot_pose: Pose, target: StairTarget, free_space: FreeSpace, *,
                   footprint: Footprint = _DEFAULT_FOOTPRINT, params: AlignParams = _DEFAULT_ALIGN_PARAMS,
                   approach: Optional[Approach] = None) -> Union[AlignmentPlan, AlignmentRefusal]:
    """Primitives that put the robot square on the flight's centre line at the
    largest standoff from 0.55 down to 0.43 m that fits, else the smallest
    larger one (up to max_standoff_m), or a refusal with the reason. With
    `approach`, a standoff whose straight walk to the edge is not free does
    not count (module docstring)."""
    prm = params
    chk = _Checker(free_space, footprint)
    if not chk.poses_free(np.array([robot_pose])):
        # Where the robot stands is free (_StandingSpace): plan from there.
        free_space = _StandingSpace(free_space, robot_pose, footprint)
        chk = _Checker(free_space, footprint)
    achk = _Checker(_ExemptSpace(free_space, target, approach), footprint) if approach is not None else None
    rounds = standoff_rounds(prm)
    tried = [s for group in rounds for s in group]
    fitted: List[float] = []
    blocked: List[float] = []
    for group in rounds:
        fitting = []
        for s in group:
            if not chk.poses_free(np.array([_goal(target, s)])):
                continue
            if achk is not None and not _approach_clear(achk, target, s):
                blocked.append(s)
                continue
            fitting.append(s)
        if not fitting:
            continue
        fitted.extend(fitting)
        # already there?
        for s in fitting:
            along, lat, dyaw = alignment_error(robot_pose, target, s)
            if abs(lat) <= prm.lateral_tol_m / 2 and abs(math.degrees(dyaw)) <= prm.yaw_tol_deg / 2 \
                    and abs(along) <= prm.along_tol_m:
                return AlignmentPlan((), robot_pose, s, "none", 0.0, 0.0, 0.0, 0.0, ())
        # The cheap families at every standoff of the round first (in its
        # order), then the lattice -- which is slow when it fails -- at the
        # round's smallest standoffs only (the most room behind the goal,
        # where a multi-point turn needs it).
        for s in fitting:
            plan = _plan_for_standoff(chk, robot_pose, target, s, prm, lattice=False)
            if plan is not None:
                return _merged(plan)
        for s in sorted(fitting)[:max(0, prm.lattice_standoffs)]:
            plan = _lattice(chk, robot_pose, _goal(target, s), s, prm)
            if plan is not None:
                return _merged(plan)
    lo, hi = (min(tried), max(tried)) if tried else (prm.min_standoff_m, prm.standoff_m)
    if not fitted and blocked and approach is not None and not approach.required:
        # The body fits, only the grid's cells between it and the first step
        # read blocked -- the stairs themselves, seen by the floor's grid
        # (2026-12-13, PICT). Operator's ruling: the grid must not stop a
        # climb. Plan without the approach check; the walk itself is the
        # controller's, on the flight's own line.
        res = plan_alignment(robot_pose, target, free_space, footprint=footprint, params=params, approach=None)
        if not isinstance(res, AlignmentRefusal):
            return res
    if not fitted and blocked:
        return AlignmentRefusal(
            "approach_blocked",
            f"the body fits on the centre line at {min(blocked):.2f}-{max(blocked):.2f} m before the edge, but the "
            f"straight walk from there to the edge is not free (beyond the last "
            f"{approach.exempt_back_m:.2f} m, the stairwell's own strip); tried {lo:.2f}-{hi:.2f} m "
            f"({prm.standoff_m:.2f} m preferred)")
    if not fitted:
        return AlignmentRefusal(
            "goal_does_not_fit",
            f"the body ({footprint.length:.2f} x {footprint.width:.2f} m + {footprint.margin:.2f} m margin) does not "
            f"fit on the centre line anywhere between {lo:.2f} and {hi:.2f} m before the riser "
            f"({prm.standoff_m:.2f} m preferred)")
    return AlignmentRefusal(
        "no_plan",
        f"no turn-in-place / straight sequence fits from ({robot_pose[0]:.2f}, {robot_pose[1]:.2f}, "
        f"{math.degrees(robot_pose[2]):.0f} deg) to the flight at standoffs {min(fitted):.2f}-{max(fitted):.2f} m "
        f"(tried {lo:.2f}-{hi:.2f} m): turning in place needs a {2 * footprint.turn_radius:.2f} m clear disc")


def _merged(plan: AlignmentPlan) -> AlignmentPlan:
    """The plan with consecutive turns, and consecutive straights one way,
    merged (simplify): the robot stops and starts less. Every merged move
    sweeps a subset of what the moves it replaces swept, so it stays free."""
    prims = simplify(plan.primitives)
    if len(prims) == len(plan.primitives):
        return plan
    return AlignmentPlan(prims, plan.goal, plan.standoff_m, plan.kind, plan.cost, plan.forward_m, plan.back_m,
                         plan.turn_rad, ())


def _finish(b: _Builder, goal: Pose, stage_d: float, standoff: float) -> Optional[_Builder]:
    """From a staging pose on the centre line: turn to face the flight, walk
    in to the standoff."""
    b = b.copy()
    if not b.turn_to(goal[2]):
        return None
    if not b.go(stage_d - standoff):
        return None
    return b


def _plan_for_standoff(chk: _Checker, start: Pose, target: StairTarget, standoff: float,
                       prm: AlignParams, lattice: bool = True) -> Optional[AlignmentPlan]:
    goal = _goal(target, standoff)
    h = target.heading_rad
    root = _Builder(chk, start, prm)
    stages = [standoff + e for e in prm.stage_extra_m]
    stage_pts = [(d, target.x - d * math.cos(h), target.y - d * math.sin(h)) for d in stages]
    stage_pts = [(d, x, y) for d, x, y in stage_pts if chk.poses_free(np.array([(x, y, h)]))]

    best: Optional[AlignmentPlan] = None

    def consider(b: Optional[_Builder], kind: str, extra: float = 0.0) -> None:
        nonlocal best
        if b is None:
            return
        p = b.plan(goal, standoff, kind, extra)
        if best is None or p.cost < best.cost:
            best = p

    # square-up: P -> S -> turn -> straight in
    for d, sx, sy in stage_pts:
        for b in root.leg_to(sx, sy):
            consider(_finish(b, goal, d, standoff), "square-up")
    # direct: P -> G -> turn
    for b in root.leg_to(goal[0], goal[1]):
        consider(_finish(b, goal, standoff, standoff), "direct", prm.direct_penalty_m)
    if best is not None:
        return best
    # via one waypoint
    space = chk.space
    xs = np.arange(space.origin[0], space.origin[0] + space.grid.shape[1] * space.resolution, prm.waypoint_step_m)
    ys = np.arange(space.origin[1], space.origin[1] + space.grid.shape[0] * space.resolution, prm.waypoint_step_m)
    wx, wy = np.meshgrid(xs, ys)
    wps = np.column_stack([wx.ravel(), wy.ravel()])
    # a waypoint needs at least the body's half-width clear round it
    r = chk.fp.width / 2
    ring = np.array([[0, 0], [r, 0], [-r, 0], [0, r], [0, -r]])
    ok = np.all(space.free(wps[:, None, :] + ring[None, :, :]), axis=1)
    wps = wps[ok]
    # plus pivots: where a full turn in place fits, on a fine grid -- on a
    # landing barely deeper than the turning diagonal there is only a thin
    # band of them, and a coarse grid would miss it
    wps = np.concatenate([wps, _pivots(chk)])
    finals = [(d, sx, sy) for d, sx, sy in stage_pts] + [(standoff, goal[0], goal[1])]
    first_legs = []
    for wx_, wy_ in wps:
        first_legs.extend((b, wx_, wy_) for b in root.leg_to(float(wx_), float(wy_)))
    first_legs.sort(key=lambda t: t[0].cost())
    for b, _, _ in first_legs[:400]:
        if best is not None and b.cost() >= best.cost:
            break
        for d, sx, sy in finals:
            for b2 in b.leg_to(sx, sy):
                consider(_finish(b2, goal, d, standoff), "via")
    if best is not None or not lattice:
        return best
    return _lattice(chk, start, goal, standoff, prm)


def _pivots(chk: _Checker, step: float = 0.0125, max_points: int = 300) -> np.ndarray:
    """Points where the body can turn all the way round: its turning disc is
    free (ring + interior samples)."""
    space = chk.space
    r = chk.fp.turn_radius
    xs = np.arange(space.origin[0] + r, space.origin[0] + space.grid.shape[1] * space.resolution - r, step)
    ys = np.arange(space.origin[1] + r, space.origin[1] + space.grid.shape[0] * space.resolution - r, step)
    if len(xs) == 0 or len(ys) == 0:
        return np.zeros((0, 2))
    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    pts = pts[space.free(pts)]
    ang = np.linspace(0, 2 * math.pi, 72, endpoint=False)
    disc = np.concatenate([np.column_stack([r * np.cos(ang), r * np.sin(ang)]),
                           np.column_stack([0.6 * r * np.cos(ang[::3]), 0.6 * r * np.sin(ang[::3])])])
    ok = np.zeros(len(pts), bool)
    for i in range(0, len(pts), 2000):
        chunk = pts[i:i + 2000]
        ok[i:i + 2000] = space.free(chunk[:, None, :] + disc[None, :, :]).all(axis=1)
    pts = pts[ok]
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(int)]
    return pts


def _lattice(chk: _Checker, start: Pose, goal: Pose, standoff: float, prm: AlignParams) -> Optional[AlignmentPlan]:
    """Bounded search over moves (turn 10 / 30 deg, forward or back 0.05 /
    0.15 m) with a turn-straight-turn shot at the goal from every pose: the
    shuffles and three-point turns of a landing barely bigger than the body."""
    turns = [math.radians(a) for a in (10, -10, 30, -30)]
    moves = [0.05, 0.15, -0.05, -0.15]
    root = _Builder(chk, start, prm)
    counter = 0
    heap: List[Tuple[float, int, _Builder]] = [(0.0, counter, root)]
    seen: Dict[Tuple[int, int, int], float] = {}

    def key(p: Pose) -> Tuple[int, int, int]:
        return (int(round(p[0] / 0.05)), int(round(p[1] / 0.05)), int(round(math.degrees(p[2]) / 10)) % 36)

    def heuristic(p: Pose) -> float:
        return math.hypot(goal[0] - p[0], goal[1] - p[1])

    expansions = 0
    while heap and expansions < prm.lattice_expansions:
        _, _, b = heapq.heappop(heap)
        k = key(b.pose)
        if k in seen and seen[k] <= b.cost() + 1e-9:
            continue
        seen[k] = b.cost()
        expansions += 1
        # the shot: face the goal (or back onto it), walk, turn to face the flight
        for b2 in b.leg_to(goal[0], goal[1]):
            done = _finish(b2, goal, standoff, standoff)
            if done is not None:
                return done.plan(goal, standoff, "lattice")
        for d in turns:
            b2 = b.copy()
            if b2.turn_to(_wrap(b.pose[2] + d)):
                counter += 1
                heapq.heappush(heap, (b2.cost() + heuristic(b2.pose), counter, b2))
        for m in moves:
            b2 = b.copy()
            if b2.go(m):    # go() keeps every back move within max_total_back_m
                counter += 1
                heapq.heappush(heap, (b2.cost() + heuristic(b2.pose), counter, b2))
    return None


def simplify(primitives: Sequence[Primitive]) -> Tuple[Primitive, ...]:
    """Merge consecutive turns and consecutive straights in one direction."""
    out: List[Primitive] = []
    for p in primitives:
        if out and isinstance(p, TurnInPlace) and isinstance(out[-1], TurnInPlace):
            out[-1] = TurnInPlace(out[-1].delta_rad + p.delta_rad, p.to_yaw_rad)
        elif (out and isinstance(p, Straight) and isinstance(out[-1], Straight)
              and (p.distance_m > 0) == (out[-1].distance_m > 0)):
            out[-1] = Straight(out[-1].distance_m + p.distance_m)
        else:
            out.append(p)
    return tuple(p for p in out if not (isinstance(p, TurnInPlace) and abs(p.delta_rad) < 1e-9))


# ---------------------------------------------------------------------------
# Closed loop.

@dataclass(frozen=True)
class AlignmentDecision:
    status: str                    # done | replan | refuse
    plan: Optional[AlignmentPlan]
    along_m: float
    lateral_m: float
    yaw_deg: float
    iteration: int
    refusal: Optional[AlignmentRefusal] = None


# After a line-up has been walked and no further plan is found: close enough
# to step on (operator's ruling 2026-12-13: a refusal must not stop a climb
# the robot is placed for). Inside the stairs controller's own entry
# tolerance (0.3 m, 10 deg).
CLOSE_ENOUGH_LATERAL_M = 0.15
CLOSE_ENOUGH_YAW_DEG = 8.0
CLOSE_ENOUGH_ALONG_M = 0.25
# NEARER THE CENTRE (2026-12-13, PICT 2F-3F): inside a widened lateral
# tolerance (stairs_alignment LINE-UP WIDTH, 0.24 m on a 1.25 m flight) but
# outside `preferred_lateral_tol_m`, with a try left, one more is made if
# its plan is cheap -- at most this cost (stair_align's metres: distance,
# 0.25 m a radian of turn, 0.05 m a move; 1.3 is a 0.24 m side-step on the
# PICT flight: two 67 deg turns and 0.36 m walked) -- so the robot steps on nearer
# the centre line, away from the rail. Otherwise it is done as before.
CHEAP_TRY_COST_M = 1.3
# CLOSE ENOUGH ONLY WHEN SEEN (2026-12-14): the close-enough ruling above
# judges the error against the target; when no detector (lidar, camera,
# depth) saw the flight in the try just made, that error is only believed --
# from the map, or odometry while the localiser is lost (2026-12-13 23:14,
# PICT flight 2: lost, detect_stairs not_seen) -- and may be anything. So
# close enough is taken only with `seen=True` from the caller (a detection of
# the flight after the last try); otherwise refused, standing, saying why.


_UNSEEN_CLOSE = (" -- close enough by the believed pose, but no detector saw the flight after the last try "
                 "(the error is from the map or odometry, not measured): refused, standing")


def _along_words(along: float) -> str:
    """alignment_error's along (+ = too far from the riser) in words."""
    if abs(along) < 0.005:
        return "at the standoff"
    return f"{abs(along):.2f} m {'short of' if along > 0 else 'past'} the standoff"


class AlignmentLoop:
    """Execute a plan, re-detect, call `update` with the robot's pose and the
    fresh target (in the same frame; for a body-frame detection, robot_pose =
    (0, 0, 0)). Done within tolerance; otherwise a new plan, at most
    `max_iterations` times, then a refusal -- before any step is taken onto
    the flight."""

    def __init__(self, free_space: FreeSpace, *, footprint: Footprint = _DEFAULT_FOOTPRINT,
                 params: AlignParams = _DEFAULT_ALIGN_PARAMS, max_iterations: int = 3,
                 approach: Optional[Approach] = None, preferred_lateral_tol_m: Optional[float] = None) -> None:
        self.free_space = free_space
        self.preferred_lateral_tol_m = preferred_lateral_tol_m
        self.approach = approach
        self.footprint = footprint
        self.params = params
        self.max_iterations = max_iterations
        self.iteration = 0
        self.standoff: Optional[float] = None

    def update(self, robot_pose: Pose, target: StairTarget,
               free_space: Optional[FreeSpace] = None, seen: Optional[bool] = None) -> AlignmentDecision:
        """`seen`: whether a detector saw the flight (the target) after the
        try just made -- True only for a detection there; None (the caller
        does not say) and False are "not seen": the error is believed, not
        measured, and close enough is refused (CLOSE ENOUGH ONLY WHEN SEEN)."""
        space = free_space if free_space is not None else self.free_space
        prm = self.params
        if self.standoff is not None:
            along, lat, dyaw = alignment_error(robot_pose, target, self.standoff)
            if (abs(lat) <= prm.lateral_tol_m and abs(math.degrees(dyaw)) <= prm.yaw_tol_deg
                    and abs(along) <= max(prm.along_tol_m, 0.08)):
                nearer = self._cheap_try_nearer(robot_pose, target, space, lat)
                if nearer is not None:
                    return nearer
                return AlignmentDecision("done", None, along, lat, math.degrees(dyaw), self.iteration)
        if self.iteration >= self.max_iterations:
            along, lat, dyaw = alignment_error(robot_pose, target, self.standoff or prm.standoff_m)
            close = self._close_enough(along, lat, dyaw)
            if close and seen is True:
                # The tries ran out, but a line-up was walked and the robot
                # is inside what the walkers accept at a flight's foot, as a
                # detector saw it: go (2026-12-13 22:23, PICT flight 2:
                # refused +0.02 m / +2.3 deg off, only the along error past
                # its 0.08 m).
                return AlignmentDecision("done", None, along, lat, math.degrees(dyaw), self.iteration)
            ref = AlignmentRefusal("iterations_exhausted",
                                   f"still {lat:+.2f} m off the centre line, {math.degrees(dyaw):+.1f} deg and "
                                   f"{_along_words(along)} after {self.iteration} tries"
                                   + (_UNSEEN_CLOSE if close else ""))
            return AlignmentDecision("refuse", None, along, lat, math.degrees(dyaw), self.iteration, ref)
        res = plan_alignment(robot_pose, target, space, footprint=self.footprint, params=prm,
                             approach=self.approach)
        self.iteration += 1
        if isinstance(res, AlignmentRefusal):
            along, lat, dyaw = alignment_error(robot_pose, target, self.standoff or prm.standoff_m)
            close = self._close_enough(along, lat, dyaw)
            if close and seen is True:
                # A line-up already walked, no further plan, and the robot is
                # inside what the walkers accept at a flight's foot, as a
                # detector saw it: go.
                return AlignmentDecision("done", None, along, lat, math.degrees(dyaw), self.iteration)
            if close:
                res = AlignmentRefusal(res.reason, res.detail + _UNSEEN_CLOSE)
            return AlignmentDecision("refuse", None, along, lat, math.degrees(dyaw), self.iteration, res)
        self.standoff = res.standoff_m
        along, lat, dyaw = alignment_error(robot_pose, target, res.standoff_m)
        if not res.primitives:
            return AlignmentDecision("done", res, along, lat, math.degrees(dyaw), self.iteration)
        return AlignmentDecision("replan", res, along, lat, math.degrees(dyaw), self.iteration)

    def _close_enough(self, along: float, lat: float, dyaw: float) -> bool:
        """A line-up already walked (standoff set) and the robot inside the
        CLOSE_ENOUGH tolerances."""
        return (self.standoff is not None and abs(lat) <= CLOSE_ENOUGH_LATERAL_M
                and abs(math.degrees(dyaw)) <= CLOSE_ENOUGH_YAW_DEG and abs(along) <= CLOSE_ENOUGH_ALONG_M)

    def _cheap_try_nearer(self, robot_pose: Pose, target: StairTarget, space,
                          lat: float) -> Optional[AlignmentDecision]:
        """NEARER THE CENTRE: a cheap extra try towards the preferred lateral
        tolerance, or None (done as it stands)."""
        pref = self.preferred_lateral_tol_m
        if pref is None or abs(lat) <= pref or self.iteration >= self.max_iterations:
            return None
        prm = replace(self.params, lateral_tol_m=pref)
        res = plan_alignment(robot_pose, target, space, footprint=self.footprint, params=prm,
                             approach=self.approach)
        if isinstance(res, AlignmentRefusal) or not res.primitives or res.cost > CHEAP_TRY_COST_M:
            return None
        self.iteration += 1
        self.standoff = res.standoff_m
        along, lat2, dyaw = alignment_error(robot_pose, target, res.standoff_m)
        return AlignmentDecision("replan", res, along, lat2, math.degrees(dyaw), self.iteration)


def execute(pose: Pose, primitives: Sequence[Primitive], *, turn_error: float = 0.0,
            straight_error: float = 0.0, drift_rad: float = 0.0) -> Pose:
    """Where a robot ends up after `primitives`, with proportional errors
    (turns overshoot by `turn_error`, straights by `straight_error`, and each
    straight drifts by `drift_rad`). For tests and the replay; the robot runs
    the real thing."""
    x, y, t = pose
    for p in primitives:
        if isinstance(p, TurnInPlace):
            t = _wrap(t + p.delta_rad * (1.0 + turn_error))
        else:
            d = p.distance_m * (1.0 + straight_error)
            heading = t + drift_rad
            x, y = x + d * math.cos(heading), y + d * math.sin(heading)
    return (x, y, t)
