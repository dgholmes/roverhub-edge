"""Other ways to the goal when a walk is stuck (schema 0.0.27).

WHY. On 2026-11-17 a 5.7 m tap-to-walk turned on the spot for a minute -- Nav2
replanned 49 times and failed 12 -- and the operator had no way to steer it.
When the bridge decides a walk is stuck (nav_stuck.py), the relay child works
out up to two other routes to the goal, the nearest reachable point when there
is none, and the way back to where the walk started. The console draws every
one of them and the operator picks one (NAV_RESOLVE), or the robot takes the
shortest itself ("auto").

WHERE IT RUNS. In the relay child (nav_relay_process.py), which has numpy and
the planning grid; the bridge never imports this module. Pure numpy and
Python, so it is tested on synthetic grids with no ROS.

THE GRID. Exactly what Nav2's global costmap plans on: the planning grid as
planning_map_server serves it on /planning_map -- with the obstacle cloud on,
a copy with every unknown cell occupied. Unknown (-1) counts as occupied here
in any case, and so does anything at or above scan_locate.OCCUPIED_MIN. The
robot's centre must stay more than `inflate_m` (0.21 m: the footprint's padded
half-width, nav2_quad.yaml, guide 15 §8) from every occupied cell -- Nav2's
inscribed radius -- and cells nearer a wall than WALL_COST_M cost more, so a
route keeps to the middle of a corridor when it can.

THE STUCK SPOT. What blocked the walk is usually not on the grid (a box in a
corridor, a person). Since 2026-11-24 it is read, not guessed: the relay hands
in Nav2's local costmap (`live`, a LiveObstacles: /local_costmap/costmap and its
_updates, odom frame, 6 x 6 m at 0.05 m round the robot, ~1.7 Hz measured on
rover-jetson), and its LETHAL cells -- the obstacle itself, 100 on the wire;
99 is the inscribed ring and below that inflation, neither of which is a thing
-- are overlaid on the crop as occupied before the distance field is taken.
Until then a disc of `block_m` (0.6 m) round `stuck_at` was marked blocked
whatever was there, and in a corridor 1.2 m across that disc closed the
corridor: on 2026-11-24 13:41 (Pictlab, a mission leg) the only route offered
was a 6.4 m detour, Nav2 aborted it 4 s later, and the operator then walked
the robot past the box by hand -- the gap had been wide enough all along. The
disc is now the fallback only, when the relay has no local costmap younger
than its limit (obstacle_source "guessed", with why). Either way the robot
may always leave the START_FREE_M round itself that is not a real wall (it
may be standing inside the inflation, or touching the obstacle).

THE OPENING (live obstacles and a stuck spot only). First: does the robot fit
past the stuck spot? The widest way from the robot past it -- to the cells
PAST_M..ASSESS_M beyond `stuck_at` along robot -> stuck_at, staying within
ASSESS_M of the robot or the spot -- is found by a max-min search on the
distance field, and its narrowest clearance x 2 is the opening's width
(`Opening.width_m`; centre-to-centre of cells, so within a cell of the gap,
and capped at 2 x WALL_COST_M = 1.6 m). It fits when that clearance is more
than `inflate_m` -- the very rule A* walks by, so "fits" and "there is a way
through" agree. The robot's own START_FREE_M is not counted: it may be
standing right against the box. When it fits, A goes through it (below);
when it does not, the answer says so and A is the other way. The width is the
opening's, not A's: on open floor A may take a tighter way past than the
widest, and a robot stopped against the box squeezes past its corner on the
way out, so A's own narrowest place is reported beside it (`narrowest_m`).

THE ROUTES.
  * A: A* (8-connected, no corner cutting, octile heuristic) from the robot to
    the goal. A goal inside the inflation is reached within GOAL_TOL_M (Nav2's
    xy_goal_tolerance, 0.25 m) at the nearest clear cell. With live obstacles
    and an opening that fits, A goes through the opening: the cheapest route
    when it does (it reaches the cells past the spot without leaving the
    assessed area), else A* to the far side inside that area and on from
    there to the goal -- refused if that second part comes back through the
    opening, which means the far side leads nowhere. For A the answer also
    carries the narrowest opening along it (2 x its least clearance, outside
    START_FREE_M) and whether the robot can turn on the spot there and where
    it stands: clearance >= TURN_RADIUS_M, the footprint's circumscribed
    radius (0.423 m) plus the global costmap's footprint_padding (0.025 m;
    the local costmap's is Humble's 0.01).
  * B: as before 2026-11-24 -- so a way that leaves the corridor is still
    offered beside an A through the opening, never instead of it.
    A* again with every cell within CORRIDOR_M (0.8 m) of A costing x5 --
    kept only if it shares less than half its length with A (cells within
    OVERLAP_M of A count as shared), is less than 2.5x A's length, AND passes
    something on the other side from A: the area between the two lines must
    hold a wall cell or the stuck spot. The penalty alone pushes B 0.8 m off
    A even across open floor, so without that last rule a B through the same
    door with a loop in the room before it would pass. So two lines that are
    the same with a wiggle are never both offered.
  * nearest: only when there is no A. The cell the search from the robot
    reached that lies nearest the goal, offered when it is within NEAREST_MAX_M
    (3 m) of it and somewhere the robot is not already.
  * back: A* to where the walk started, when that is more than BACK_MIN_M away.
Each is thinned for the wire with nav_relay_process.thin_path (3 cm,
<= 400 points) -- the walk follows these thinned points (FollowPath), so the
thinning error stays well inside the clearance.

BOUNDS. The search works on a crop round the robot, the goal, the start and the
stuck spot -- CROP_MARGIN_M on every side, or the robot-to-goal distance when
that is more, so a detour through a door as far away as the goal is still
inside it -- at the grid's resolution or a coarser
multiple of it (a cell clear only when every cell it covers is clear) so it
never searches more than MAX_SEARCH_CELLS. Every search has a deadline inside
`budget_s` (1.5 s by default); a search that runs out is omitted, never
guessed. What it cannot see: anything outside the crop (a detour longer than
the margin); live obstacles outside the local costmap's 6 x 6 m window (the
global costmap's live layers are not read), or anywhere with the disc
fallback; something the lidar does not see at all (glass, a low step), which
leaves A through the same spot -- a walk stuck again after taking an option is
ended (nav_goals.py); and gaps narrower than 2 x 0.21 m between cell centres.
A localisation error of e also narrows an opening beside a mapped wall by up
to e, since the costmap's copy of that wall lands e off the map's.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field, replace
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from nav_relay_process import path_length, thin_path
from scan_locate import OCCUPIED_MIN, distance_field

Point = Tuple[float, float]

BLOCK_M = 0.6
INFLATE_M = 0.21
WALL_COST_M = 0.8
WALL_WEIGHT = 2.0
START_FREE_M = 0.3
GOAL_TOL_M = 0.25
CORRIDOR_M = 0.8
CORRIDOR_PENALTY = 5.0
OVERLAP_M = 0.4
MAX_SHARED = 0.5
MAX_B_RATIO = 2.5
NEAREST_MAX_M = 3.0
NEAREST_MIN_MOVE_M = 0.5
BACK_MIN_M = 0.5
CROP_MARGIN_M = 6.0
MAX_SEARCH_CELLS = 80_000
BUDGET_S = 1.5
# How often a search looks at the clock, in cells taken off the heap.
_CLOCK_EVERY = 512
# THE OPENING (2026-11-24). Nav2 writes its costmap to an OccupancyGrid with
# lethal (254) -> 100 and inscribed (253) -> 99; only 100 is the obstacle.
LETHAL = 100
# How far round the robot and the stuck spot the opening is looked for, and how
# far past the spot (along robot -> spot) counts as through it. The spot is
# nav_stuck.STUCK_AHEAD_M (0.7 m) ahead of the robot, which the collision
# monitor stops ~0.5 m short of what it saw, so the spot is about at the
# obstacle's near face; 0.8 m past it clears a box half a metre deep.
ASSESS_M = 1.5
PAST_M = 0.8
# Turning on the spot sweeps the footprint's circumscribed circle: corners at
# (+-0.38, +-0.186) (nav2_quad.yaml) -> 0.423 m, plus the global costmap's
# footprint_padding 0.025 m.
TURN_RADIUS_M = round(math.hypot(0.38, 0.186) + 0.025, 3)

_SQRT2 = math.sqrt(2.0)
_STEPS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
          (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2))


@dataclass(frozen=True)
class PlanGrid:
    """The planning grid: `blocked` H x W, row 0 = lowest y, True for
    occupied or unknown; `origin` is the lower-left corner of cell (0, 0)."""

    blocked: np.ndarray
    resolution: float
    origin: Point

    @classmethod
    def from_occupancy(cls, data, width: int, height: int, resolution: float, origin_xy: Sequence[float]) -> "PlanGrid":
        cells = np.asarray(data, dtype=np.int16).reshape(height, width)
        return cls((cells < 0) | (cells >= OCCUPIED_MIN), float(resolution),
                   (float(origin_xy[0]), float(origin_xy[1])))


@dataclass(frozen=True)
class LiveObstacles:
    """Nav2's local costmap's lethal cells (THE STUCK SPOT): their centres in
    the map frame, as an N x 2 array, from a costmap `age_s` old."""

    points: np.ndarray
    age_s: float
    # Updates that did not fit the full grid they followed, and were skipped.
    skipped_updates: int = 0

    @classmethod
    def from_costmap(cls, data, width: int, height: int, resolution: float, origin: Sequence[float],
                     updates: Sequence, to_map: Sequence[float], age_s: float) -> "LiveObstacles":
        """From a full OccupancyGrid (`data`, row 0 = lowest y; `origin` the
        (x, y, yaw) of cell (0, 0)'s lower-left corner in its own frame), the
        OccupancyGridUpdates since it as (x, y, width, height, data) in its
        cells, oldest first, and `to_map`: the (x, y, yaw) of that frame in
        map."""
        cells = np.asarray(data, dtype=np.int16).reshape(height, width).copy()
        skipped = 0
        for ux, uy, uw, uh, udata in updates:
            if ux < 0 or uy < 0 or uw <= 0 or uh <= 0 or ux + uw > width or uy + uh > height or len(udata) != uw * uh:
                skipped += 1
                continue
            cells[uy:uy + uh, ux:ux + uw] = np.asarray(udata, dtype=np.int16).reshape(uh, uw)
        rows, cols = np.nonzero(cells == LETHAL)
        lx, ly = (cols + 0.5) * resolution, (rows + 0.5) * resolution
        ox, oy, oyaw = (float(v) for v in origin)
        fx = ox + lx * math.cos(oyaw) - ly * math.sin(oyaw)
        fy = oy + lx * math.sin(oyaw) + ly * math.cos(oyaw)
        tx, ty, tyaw = (float(v) for v in to_map)
        mx = tx + fx * math.cos(tyaw) - fy * math.sin(tyaw)
        my = ty + fx * math.sin(tyaw) + fy * math.cos(tyaw)
        return cls(np.column_stack([mx, my]).astype(np.float64), float(age_s), skipped)


@dataclass(frozen=True)
class RouteOption:
    option_id: str
    points: List[Point]
    length_m: float
    end: Point


@dataclass(frozen=True)
class Opening:
    """THE OPENING, and A's narrowest place. `width_m`, `fits` and `through`
    are None without live obstacles and a stuck spot; the rest None with no A."""

    body_m: float
    width_m: Optional[float] = None
    fits: Optional[bool] = None
    through: Optional[bool] = None
    narrowest_m: Optional[float] = None
    narrowest_at: Optional[Point] = None
    turn_at_start: Optional[bool] = None
    turn_at_narrowest: Optional[bool] = None


@dataclass
class OptionsResult:
    routes: List[RouteOption] = field(default_factory=list)
    nearest: Optional[RouteOption] = None
    back: Optional[RouteOption] = None
    # Why there are no routes to the goal (or None): "no_map", "robot_off_map",
    # "no_route", "timed_out", "goal_off_map".
    reason: Optional[str] = None
    # Options not offered and why, for the log. With a map, the first is the
    # summary (`summary`): which obstacles, and the opening.
    notes: List[str] = field(default_factory=list)
    elapsed_s: float = 0.0
    # "live" (the local costmap's lethal cells), "guessed" (the BLOCK_M disc),
    # or "none" (no stuck spot and no costmap: the grid alone).
    obstacle_source: str = "none"
    opening: Optional[Opening] = None


class _Search:
    """The crop as the searches see it: flat Python lists, for speed."""

    def __init__(self, grid: PlanGrid, interest: Sequence[Point], inflate_m: float,
                 live: Optional[LiveObstacles] = None) -> None:
        r = grid.resolution
        h, w = grid.blocked.shape
        xs = [p[0] for p in interest]
        ys = [p[1] for p in interest]
        # interest[0] is the robot, interest[1] the goal.
        margin = max(CROP_MARGIN_M, math.hypot(xs[1] - xs[0], ys[1] - ys[0]))
        c0 = max(0, int(math.floor((min(xs) - margin - grid.origin[0]) / r)))
        c1 = min(w, int(math.ceil((max(xs) + margin - grid.origin[0]) / r)))
        r0 = max(0, int(math.floor((min(ys) - margin - grid.origin[1]) / r)))
        r1 = min(h, int(math.ceil((max(ys) + margin - grid.origin[1]) / r)))
        if c1 <= c0 or r1 <= r0:
            raise ValueError("off_map")
        # The distance to walls is measured with a border round the crop, so
        # a wall just outside it still counts.
        pad = int(math.ceil(WALL_COST_M / r)) + 1
        pr0, pr1, pc0, pc1 = max(0, r0 - pad), min(h, r1 + pad), max(0, c0 - pad), min(w, c1 + pad)
        hard_big = grid.blocked[pr0:pr1, pc0:pc1]
        if live is not None and len(live.points):
            # Each lethal centre marks the planning cell it falls in. Rotated
            # by map -> odom, two may fall in one cell and leave a pinhole, but
            # a pinhole is 0.05 m from its neighbours: never clear at 0.21 m.
            cols = np.floor((live.points[:, 0] - grid.origin[0]) / r).astype(np.int64) - pc0
            rows = np.floor((live.points[:, 1] - grid.origin[1]) / r).astype(np.int64) - pr0
            inside = (rows >= 0) & (rows < pr1 - pr0) & (cols >= 0) & (cols < pc1 - pc0)
            hard_big = hard_big.copy()
            hard_big[rows[inside], cols[inside]] = True
        dist_big = distance_field(hard_big, r, cap_m=WALL_COST_M)
        hard = hard_big[r0 - pr0:r1 - pr0, c0 - pc0:c1 - pc0]
        dist = dist_big[r0 - pr0:r1 - pr0, c0 - pc0:c1 - pc0]
        clear = (dist > inflate_m) & ~hard

        hh, ww = hard.shape
        f = 1
        while math.ceil(hh / f) * math.ceil(ww / f) > MAX_SEARCH_CELLS:
            f += 1
        if f > 1:
            ph, pw = math.ceil(hh / f) * f - hh, math.ceil(ww / f) * f - ww
            clear = np.pad(clear, ((0, ph), (0, pw)), constant_values=False)
            hard = np.pad(hard, ((0, ph), (0, pw)), constant_values=True)
            dist = np.pad(dist, ((0, ph), (0, pw)), constant_values=0.0)
            hs, ws = clear.shape[0] // f, clear.shape[1] // f
            clear = clear.reshape(hs, f, ws, f).all(axis=(1, 3))
            hard = hard.reshape(hs, f, ws, f).any(axis=(1, 3))
            dist = dist.reshape(hs, f, ws, f).min(axis=(1, 3))
        self.cell = r * f
        self.h, self.w = clear.shape
        self.x0 = grid.origin[0] + c0 * r
        self.y0 = grid.origin[1] + r0 * r
        span = max(WALL_COST_M - inflate_m, 1e-6)
        mult = 1.0 + WALL_WEIGHT * np.clip((WALL_COST_M - dist) / span, 0.0, 1.0)
        self.clear = clear
        self.hard = hard
        self.dist = dist
        self.mult = mult.astype(np.float64)

    def index(self, p: Point) -> Optional[int]:
        col = int(math.floor((p[0] - self.x0) / self.cell))
        row = int(math.floor((p[1] - self.y0) / self.cell))
        if 0 <= col < self.w and 0 <= row < self.h:
            return row * self.w + col
        return None

    def centre(self, i: int) -> Point:
        row, col = divmod(i, self.w)
        return (self.x0 + (col + 0.5) * self.cell, self.y0 + (row + 0.5) * self.cell)

    def _centres(self):
        cols = self.x0 + (np.arange(self.w) + 0.5) * self.cell
        rows = self.y0 + (np.arange(self.h) + 0.5) * self.cell
        return np.meshgrid(cols, rows)

    def free_mask(self, robot: Point, stuck_at: Optional[Point], block_m: float) -> np.ndarray:
        """Where the robot's centre may go: clear, minus the stuck disc, plus
        the START_FREE_M round the robot that is not a real wall."""
        gx, gy = self._centres()
        free = self.clear.copy()
        if stuck_at is not None and block_m > 0:
            free &= np.hypot(gx - stuck_at[0], gy - stuck_at[1]) > block_m
        free |= (np.hypot(gx - robot[0], gy - robot[1]) <= START_FREE_M) & ~self.hard
        return free

    def near(self, p: Point, radius_m: float, free: np.ndarray) -> List[int]:
        gx, gy = self._centres()
        rows, cols = np.nonzero((np.hypot(gx - p[0], gy - p[1]) <= radius_m) & free)
        return [int(r) * self.w + int(c) for r, c in zip(rows, cols, strict=True)]


@dataclass
class _Found:
    path: Optional[List[int]]
    best: Optional[int]      # the reached cell nearest the target (for `nearest`)
    exhausted: bool          # every reachable cell was searched
    timed_out: bool


def _astar(s: _Search, free: List[bool], mult: List[float], start: int, goal_cell: int,
           targets: set, deadline: float, clock: Callable[[], float],
           tol_cells: float = 0.0) -> _Found:
    w, h = s.w, s.h
    gr, gc = divmod(goal_cell, w)

    def heur(i: int) -> float:
        r, c = divmod(i, w)
        dr, dc = abs(r - gr), abs(c - gc)
        octile = max(dr, dc) + (_SQRT2 - 1.0) * min(dr, dc)
        return max(0.0, octile - tol_cells)

    inf = float("inf")
    g = {start: 0.0}
    came = {start: -1}
    closed = set()
    heap = [(heur(start), 0.0, start)]
    best, best_d = start, inf
    pops = 0
    while heap:
        _, cost, i = heapq.heappop(heap)
        if i in closed:
            continue
        closed.add(i)
        r, c = divmod(i, w)
        d_goal = math.hypot(r - gr, c - gc)
        if d_goal < best_d:
            best, best_d = i, d_goal
        if i in targets:
            path = [i]
            while came[path[-1]] >= 0:
                path.append(came[path[-1]])
            path.reverse()
            return _Found(path, i, False, False)
        pops += 1
        if pops % _CLOCK_EVERY == 0 and clock() > deadline:
            return _Found(None, best, False, True)
        for dr, dc, step in _STEPS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w):
                continue
            j = nr * w + nc
            if not free[j] or j in closed:
                continue
            if dr and dc and not (free[r * w + nc] and free[nr * w + c]):
                continue  # no corner cutting
            ng = cost + step * mult[j]
            if ng < g.get(j, inf):
                g[j] = ng
                came[j] = i
                heapq.heappush(heap, (ng + heur(j), ng, j))
    return _Found(None, best, True, False)


def _route(s: _Search, cells: List[int], start: Point, end: Optional[Point], option_id: str) -> RouteOption:
    points = [s.centre(i) for i in cells]
    points[0] = (float(start[0]), float(start[1]))
    if end is not None:
        points[-1] = (float(end[0]), float(end[1]))
    if len(points) == 1:
        points.append(points[0])
    thinned = [(float(x), float(y)) for x, y in thin_path(points)]
    if len(thinned) < 2:
        thinned = [thinned[0], thinned[0]] if thinned else [points[0], points[-1]]
    return RouteOption(option_id, thinned, round(path_length(points), 2), thinned[-1])


def _targets(s: _Search, p: Point, free: np.ndarray, flat_free: List[bool]) -> Tuple[Optional[int], set, bool]:
    """(the cell the heuristic aims at, the cells that count as arrived, and
    whether arriving means arriving exactly at `p`)."""
    i = s.index(p)
    if i is None:
        return None, set(), False
    if flat_free[i]:
        return i, {i}, True
    return i, set(s.near(p, GOAL_TOL_M, free)), False


def _encloses_obstacle(s: _Search, a: List[Point], b: List[Point], obstacle: np.ndarray) -> bool:
    """Whether the area between routes `a` and `b` (the polygon a, then b
    backwards; even-odd) holds an obstacle cell: B passes something on the
    other side from A."""
    poly = list(a) + list(reversed(b))
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    c0 = max(0, int((min(xs) - s.x0) / s.cell))
    c1 = min(s.w, int((max(xs) - s.x0) / s.cell) + 1)
    r0 = max(0, int((min(ys) - s.y0) / s.cell))
    r1 = min(s.h, int((max(ys) - s.y0) / s.cell) + 1)
    if c1 <= c0 or r1 <= r0:
        return False
    sub = obstacle[r0:r1, c0:c1]
    if not sub.any():
        return False
    px, py = np.meshgrid(s.x0 + (np.arange(c0, c1) + 0.5) * s.cell, s.y0 + (np.arange(r0, r1) + 0.5) * s.cell)
    inside = np.zeros(px.shape, dtype=bool)
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1], strict=True):
        if y1 == y2:
            continue
        crosses = (y1 > py) != (y2 > py)
        x_at = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (px < x_at)
    return bool((inside & sub).any())


def _shared_fraction(s: _Search, a_cells: List[int], b_cells: List[int]) -> float:
    mask = np.zeros((s.h, s.w), dtype=bool)
    for i in a_cells:
        mask[divmod(i, s.w)] = True
    near_a = distance_field(mask, s.cell, cap_m=OVERLAP_M + s.cell) <= OVERLAP_M
    flat = near_a.ravel().tolist()
    total = shared = 0.0
    for p, q in zip(b_cells, b_cells[1:], strict=False):
        pr, pc = divmod(p, s.w)
        qr, qc = divmod(q, s.w)
        step = math.hypot(pr - qr, pc - qc)
        total += step
        if flat[q]:
            shared += step
    return shared / total if total > 0 else 1.0


@dataclass
class _Area:
    """THE OPENING's search area: `region` where the robot may go looking,
    `past` the cells beyond the stuck spot, `behind` those short of it."""

    region: List[bool]
    past: set
    behind: List[bool]


def _area(s: _Search, robot: Point, goal: Point, stuck_at: Point, passable: np.ndarray) -> _Area:
    dx, dy = stuck_at[0] - robot[0], stuck_at[1] - robot[1]
    if math.hypot(dx, dy) < s.cell:
        # The robot is on the spot (no route was walking): towards the goal.
        dx, dy = goal[0] - robot[0], goal[1] - robot[1]
    n = math.hypot(dx, dy) or 1.0
    ux, uy = dx / n, dy / n
    gx, gy = s._centres()
    from_spot = np.hypot(gx - stuck_at[0], gy - stuck_at[1])
    region = (from_spot <= ASSESS_M) | (np.hypot(gx - robot[0], gy - robot[1]) <= ASSESS_M)
    along = (gx - stuck_at[0]) * ux + (gy - stuck_at[1]) * uy
    past = region & (from_spot <= ASSESS_M) & (along >= PAST_M) & passable
    rows, cols = np.nonzero(past)
    return _Area(region.ravel().tolist(), {int(r) * s.w + int(c) for r, c in zip(rows, cols, strict=True)},
                 ((along < 0) & (from_spot <= ASSESS_M)).ravel().tolist())


def _widest(s: _Search, passable: List[bool], clearance: List[float], area: _Area, start: int,
            deadline: float, clock: Callable[[], float]) -> Tuple[float, Optional[int]]:
    """(the narrowest clearance on the widest way from `start` to a cell past
    the spot inside the area, that cell); (0.0, None) when none is reachable.
    Max-min Dijkstra, the shorter of equally wide ways first."""
    w, h = s.w, s.h
    best = {start: (math.inf, 0.0)}
    closed = set()
    heap = [(-math.inf, 0.0, start)]
    pops = 0
    while heap:
        nb, length, i = heapq.heappop(heap)
        if i in closed:
            continue
        closed.add(i)
        if i in area.past:
            return -nb, i
        pops += 1
        if pops % _CLOCK_EVERY == 0 and clock() > deadline:
            return 0.0, None
        r, c = divmod(i, w)
        for dr, dc, step in _STEPS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w):
                continue
            j = nr * w + nc
            if j in closed or not passable[j] or not area.region[j]:
                continue
            if dr and dc and not (passable[r * w + nc] and passable[nr * w + c]):
                continue
            b, gl = min(-nb, clearance[j]), length + step
            old = best.get(j)
            if old is None or b > old[0] or (b == old[0] and gl < old[1]):
                best[j] = (b, gl)
                heapq.heappush(heap, (-b, gl, j))
    return 0.0, None


def _goes_through(path: List[int], area: _Area) -> bool:
    """Whether `path` reaches the far side of the spot before it first leaves
    the area: through the opening, not round by another way."""
    for i in path:
        if i in area.past:
            return True
        if not area.region[i]:
            return False
    return False


def _through(s: _Search, flat_free: List[bool], mult: List[float], start: int, past_cell: int, goal_cell: int,
             goal_targets: set, exact: bool, tol_cells: float, area: _Area, deadline: float,
             clock: Callable[[], float]) -> Optional[List[int]]:
    """A through the opening (THE ROUTES): A* to `past_cell` inside the area,
    then on to the goal; None when either part is not found or the second
    comes back through the opening (the far side leads nowhere)."""
    inside = [f and r for f, r in zip(flat_free, area.region, strict=True)]
    first = _astar(s, inside, mult, start, past_cell, {past_cell}, deadline, clock)
    if first.path is None:
        return None
    second = _astar(s, flat_free, mult, past_cell, goal_cell, goal_targets, deadline, clock,
                    0.0 if exact else tol_cells)
    if second.path is None or any(area.behind[i] for i in second.path):
        return None
    return first.path + second.path[1:]


def _narrowest(s: _Search, path: List[int], robot: Point) -> Tuple[float, Point]:
    """(least clearance, where) along `path`, leaving out the START_FREE_M
    round the robot: it may be standing against the very box it is to pass."""
    flat = s.dist.ravel()
    best, at = math.inf, None
    for i in path:
        p = s.centre(i)
        if math.hypot(p[0] - robot[0], p[1] - robot[1]) <= START_FREE_M:
            continue
        if flat[i] < best:
            best, at = float(flat[i]), p
    if at is None:
        i = path[0]
        best, at = float(flat[i]), s.centre(i)
    return best, at


def _yes(flag: Optional[bool]) -> str:
    return "yes" if flag else "no"


def summary(result: "OptionsResult", no_live_reason: Optional[str] = None) -> str:
    """The first note: which obstacles, and the opening (THE OPENING)."""
    o = result.opening
    if result.obstacle_source == "guessed":
        why = f" ({no_live_reason})" if no_live_reason else ""
        return f"obstacles guessed{why}: a {BLOCK_M:g} m disc round the stuck spot"
    head = "obstacles live" if result.obstacle_source == "live" else "obstacles: the grid alone"
    if o is None:
        return head
    turning = ""
    if o.turn_at_narrowest is not None:
        turning = f"; turning room {_yes(o.turn_at_narrowest)}"
        if o.turn_at_start != o.turn_at_narrowest:
            turning += f", {_yes(o.turn_at_start)} where it stands"
    if o.width_m is None:
        return head + (f": narrowest on A {o.narrowest_m:.2f} m (body {o.body_m:.2f} m{turning})"
                       if o.narrowest_m is not None else "")
    if o.through:
        narrow = (f", {o.narrowest_m:.2f} m at the narrowest on the way"
                  if o.narrowest_m is not None and o.narrowest_m < o.width_m - 0.05 else "")
        return f"{head}: through the opening ({o.width_m:.2f} m wide, body {o.body_m:.2f} m{narrow}{turning})"
    other = "another way" if result.routes else "no other way"
    if o.fits:
        return f"{head}: the opening ({o.width_m:.2f} m) fits the body but leads nowhere -> {other}"
    return f"{head}: opening too narrow ({o.width_m:.2f} m, body {o.body_m:.2f} m) -> {other}"


def compute_options(
    grid: Optional[PlanGrid], robot: Point, goal: Point, *, start: Optional[Point] = None,
    stuck_at: Optional[Point] = None, block_m: float = BLOCK_M, inflate_m: float = INFLATE_M,
    budget_s: float = BUDGET_S, clock: Callable[[], float] = time.monotonic,
    live: Optional[LiveObstacles] = None, no_live_reason: Optional[str] = None,
) -> OptionsResult:
    """The other ways on from a stuck walk (the module doc). Never raises for a
    bad situation: what cannot be found is left out, with a note. With `live`
    the stuck spot is what the local costmap holds and `block_m` is unused;
    without it, `no_live_reason` says why, for the summary note."""
    began = clock()
    deadline = began + max(0.05, budget_s)
    result = OptionsResult()

    def done() -> OptionsResult:
        if grid is not None:
            result.notes.insert(0, summary(result, no_live_reason))
        result.elapsed_s = clock() - began
        return result

    if grid is None:
        result.reason = "no_map"
        return done()
    if live is not None:
        result.obstacle_source = "live"
        block_m = 0.0
    elif stuck_at is not None and block_m > 0:
        result.obstacle_source = "guessed"
    interest = [robot, goal] + [p for p in (start, stuck_at) if p is not None]
    try:
        s = _Search(grid, interest, inflate_m, live)
    except ValueError:
        result.reason = "robot_off_map"
        return done()
    start_cell = s.index(robot)
    if start_cell is None:
        result.reason = "robot_off_map"
        return done()
    free = s.free_mask(robot, stuck_at, block_m)
    flat_free = free.ravel().tolist()
    if not flat_free[start_cell]:
        result.reason = "no_route"
        result.notes.append("the robot stands on a wall cell of the planning grid")
        return done()
    mult = s.mult.ravel().tolist()
    tol_cells = GOAL_TOL_M / s.cell
    body_m = round(2 * inflate_m, 2)

    # THE OPENING: does the robot fit past the stuck spot?
    area: Optional[_Area] = None
    width = past_cell = None
    if live is not None and stuck_at is not None:
        passable = ~s.hard
        area = _area(s, robot, goal, stuck_at, passable)
        gx, gy = s._centres()
        clearance = np.where(np.hypot(gx - robot[0], gy - robot[1]) <= START_FREE_M, math.inf, s.dist)
        b, past_cell = _widest(s, passable.ravel().tolist(), clearance.ravel().tolist(), area, start_cell,
                               min(deadline, clock() + 0.2 * budget_s), clock)
        b = min(b, WALL_COST_M)
        width = round(2 * b, 2)
        result.opening = Opening(body_m, width_m=width, fits=b > inflate_m, through=False)

    goal_cell, goal_targets, exact = _targets(s, goal, free, flat_free)
    a_found: Optional[_Found] = None
    if goal_cell is None:
        result.reason = "goal_off_map"
    elif not goal_targets:
        # Nothing to arrive at, but the search still finds how near it gets.
        result.reason = "no_route"
        result.notes.append("the goal is inside a wall or the stuck spot")
        a_found = _astar(s, flat_free, mult, start_cell, goal_cell, set(),
                         min(deadline, clock() + 0.5 * budget_s), clock)
    else:
        a_deadline = min(deadline, clock() + 0.5 * budget_s)
        a_found = _astar(s, flat_free, mult, start_cell, goal_cell, goal_targets, a_deadline, clock,
                         0.0 if exact else tol_cells)
        a_path = a_found.path
        opening = result.opening
        if opening is not None and opening.fits:
            if a_path is not None and _goes_through(a_path, area):
                opening = replace(opening, through=True)
            elif past_cell is not None and flat_free[past_cell]:
                # The cheapest way goes round, or none was found in time: through
                # the opening to its far side, then on to the goal.
                via = _through(s, flat_free, mult, start_cell, past_cell, goal_cell, goal_targets, exact,
                               tol_cells, area, min(deadline, clock() + 0.5 * max(0.0, deadline - clock())),
                               clock)
                if via is not None:
                    a_path, opening = via, replace(opening, through=True)
            result.opening = opening
        if a_path is None:
            result.reason = "timed_out" if a_found.timed_out else "no_route"
        else:
            a = _route(s, a_path, robot, goal if exact else None, "A")
            result.routes.append(a)
            clear_m, at = _narrowest(s, a_path, robot)
            flat_dist = s.dist.ravel()
            result.opening = replace(
                result.opening or Opening(body_m),
                narrowest_m=round(2 * clear_m, 2), narrowest_at=(round(at[0], 3), round(at[1], 3)),
                turn_at_start=bool(flat_dist[start_cell] >= TURN_RADIUS_M),
                turn_at_narrowest=clear_m >= TURN_RADIUS_M)
            # B: away from A.
            mask = np.zeros((s.h, s.w), dtype=bool)
            for i in a_path:
                mask[divmod(i, s.w)] = True
            corridor = distance_field(mask, s.cell, cap_m=CORRIDOR_M + s.cell) < CORRIDOR_M
            b_mult = (s.mult * np.where(corridor, CORRIDOR_PENALTY, 1.0)).ravel().tolist()
            b_deadline = min(deadline, clock() + 0.5 * max(0.0, deadline - clock()))
            b_found = _astar(s, flat_free, b_mult, start_cell, goal_cell, goal_targets, b_deadline, clock,
                             0.0 if exact else tol_cells)
            if b_found.path is None:
                result.notes.append("B: " + ("timed out" if b_found.timed_out else "no second way"))
            else:
                b = _route(s, b_found.path, robot, goal if exact else None, "B")
                shared = _shared_fraction(s, a_path, b_found.path)
                obstacle = s.hard.copy()
                if stuck_at is not None and block_m > 0:
                    gx, gy = s._centres()
                    obstacle |= np.hypot(gx - stuck_at[0], gy - stuck_at[1]) <= block_m
                if shared >= MAX_SHARED:
                    result.notes.append(f"B: shares {shared:.0%} of its length with A")
                elif b.length_m >= MAX_B_RATIO * max(a.length_m, 1e-6):
                    result.notes.append(f"B: {b.length_m:.1f} m is not under {MAX_B_RATIO:g}x A's {a.length_m:.1f} m")
                elif not _encloses_obstacle(s, a.points, b.points, obstacle):
                    result.notes.append("B: passes nothing A does not -- the same way with a detour")
                else:
                    result.routes.append(b)

    # nearest: only with no route to the goal, from what the search reached.
    if not result.routes and a_found is not None and a_found.best is not None:
        best = a_found.best
        end = s.centre(best)
        to_goal = math.hypot(end[0] - goal[0], end[1] - goal[1])
        moved = math.hypot(end[0] - robot[0], end[1] - robot[1])
        if to_goal > NEAREST_MAX_M:
            result.notes.append(f"nearest: the nearest reachable point is {to_goal:.1f} m from the goal")
        elif moved < NEAREST_MIN_MOVE_M:
            result.notes.append("nearest: the robot is already as near as it can get")
        else:
            n_found = _astar(s, flat_free, mult, start_cell, best, {best}, deadline, clock)
            if n_found.path is not None:
                result.nearest = _route(s, n_found.path, robot, None, "nearest")

    # back: to where the walk started.
    if start is not None and math.hypot(start[0] - robot[0], start[1] - robot[1]) > BACK_MIN_M:
        back_cell, back_targets, back_exact = _targets(s, start, free, flat_free)
        if back_cell is None or not back_targets:
            result.notes.append("back: the start is not reachable on the grid")
        elif clock() >= deadline:
            result.notes.append("back: out of time")
        else:
            k_found = _astar(s, flat_free, mult, start_cell, back_cell, back_targets, deadline, clock,
                             0.0 if back_exact else tol_cells)
            if k_found.path is not None:
                result.back = _route(s, k_found.path, robot, start if back_exact else None, "back")
            else:
                result.notes.append("back: " + ("timed out" if k_found.timed_out else "no way back"))
    return done()


# THE DOORWAY (door prompts, 0.0.43). The local costmap is 6 x 6 m round the
# robot: a door polygon reaching further than this from it is not all in view.
DOORWAY_WINDOW_M = 3.0
DOORWAY_RES_M = 0.05


def _inside_mask(gx: np.ndarray, gy: np.ndarray, polygon: Sequence[Point]) -> np.ndarray:
    """Ray casting over arrays of cell centres."""
    hit = np.zeros(gx.shape, dtype=bool)
    n = len(polygon)
    for i in range(n):
        (x1, y1), (x2, y2) = polygon[i], polygon[(i + 1) % n]
        if y1 == y2:
            continue
        crosses = (y1 > gy) != (y2 > gy)
        x_at = x1 + (gy - y1) * (x2 - x1) / (y2 - y1)
        hit ^= crosses & (gx < x_at)
    return hit


def doorway_state(live: Optional[LiveObstacles], polygon: Sequence[Point], robot: Point,
                  inflate_m: float = INFLATE_M, no_live_reason: Optional[str] = None,
                  resolution: float = DOORWAY_RES_M) -> Tuple[str, Optional[str]]:
    """("clear" | "blocked" | "unknown", why): is there a way through the door
    polygon, from its side nearer the robot to the far side, keeping the
    robot's centre more than `inflate_m` from every lethal cell of the local
    costmap (THE OPENING's rule, lethal cells only)? "unknown" without a fresh
    local costmap, or for a door not wholly inside its window.

    The sides are along robot -> the polygon's centre: the quarter of the
    polygon nearest the robot along that line, and the quarter furthest."""
    if live is None:
        return "unknown", no_live_reason or "no local costmap"
    poly = [(float(x), float(y)) for x, y in polygon]
    if len(poly) < 3:
        return "unknown", "not a polygon"
    if max(max(abs(x - robot[0]), abs(y - robot[1])) for x, y in poly) > DOORWAY_WINDOW_M:
        return "unknown", "the door is not all inside the local costmap"
    r = resolution
    margin = inflate_m + 2 * r
    x0 = min(x for x, _ in poly) - margin
    y0 = min(y for _, y in poly) - margin
    w = int(math.ceil((max(x for x, _ in poly) + margin - x0) / r))
    h = int(math.ceil((max(y for _, y in poly) + margin - y0) / r))
    hard = np.zeros((h, w), dtype=bool)
    if len(live.points):
        cols = np.floor((live.points[:, 0] - x0) / r).astype(np.int64)
        rows = np.floor((live.points[:, 1] - y0) / r).astype(np.int64)
        keep = (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
        hard[rows[keep], cols[keep]] = True
    dist = distance_field(hard, r, cap_m=inflate_m + r)
    gx, gy = np.meshgrid(x0 + (np.arange(w) + 0.5) * r, y0 + (np.arange(h) + 0.5) * r)
    door = _inside_mask(gx, gy, poly)
    if not door.any():
        return "unknown", "the door polygon covers no cell"
    passable = door & ~hard & (dist > inflate_m)
    cx = sum(x for x, _ in poly) / len(poly)
    cy = sum(y for _, y in poly) / len(poly)
    dx, dy = cx - robot[0], cy - robot[1]
    n = math.hypot(dx, dy)
    ux, uy = (dx / n, dy / n) if n > 1e-6 else (1.0, 0.0)
    t = gx * ux + gy * uy
    tmin, tmax = float(t[door].min()), float(t[door].max())
    band = max(2 * r, 0.25 * (tmax - tmin))
    near = passable & (t <= tmin + band)
    far = passable & (t >= tmax - band)
    if not near.any() or not far.any():
        return "blocked", "no room for the robot on one side of the door"
    reach = near
    while True:
        grown = reach.copy()
        grown[1:, :] |= reach[:-1, :]
        grown[:-1, :] |= reach[1:, :]
        grown[:, 1:] |= reach[:, :-1]
        grown[:, :-1] |= reach[:, 1:]
        grown &= passable
        if (grown & far).any():
            return "clear", None
        if (grown == reach).all():
            return "blocked", f"no way through with more than {inflate_m:g} m clearance"
        reach = grown


def option_body(option: Optional[RouteOption]) -> Optional[dict]:
    """A RouteOption as the relay's `route_options_result` line carries it."""
    if option is None:
        return None
    return {"id": option.option_id, "points": [[x, y] for x, y in option.points],
            "length_m": option.length_m, "end": [option.end[0], option.end[1]]}


def opening_body(opening: Optional[Opening]) -> Optional[dict]:
    """An Opening as the relay's `route_options_result` line carries it."""
    if opening is None:
        return None
    at = opening.narrowest_at
    return {"body_m": opening.body_m, "width_m": opening.width_m, "fits": opening.fits,
            "through": opening.through, "narrowest_m": opening.narrowest_m,
            "narrowest_at": None if at is None else [at[0], at[1]],
            "turn_at_start": opening.turn_at_start, "turn_at_narrowest": opening.turn_at_narrowest}


__all__ = ["BLOCK_M", "INFLATE_M", "LiveObstacles", "Opening", "OptionsResult", "PlanGrid", "RouteOption",
           "TURN_RADIUS_M", "compute_options", "doorway_state", "opening_body", "option_body", "summary"]
