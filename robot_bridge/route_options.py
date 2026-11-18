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
doorway, a person). So a disc of `block_m` (0.6 m) round `stuck_at` -- the spot
on the failed route just ahead of the robot, nav_stuck.stuck_spot -- is marked
blocked, except that the robot may always leave the START_FREE_M round itself
that is not a real wall (it may be standing inside the inflation, or touching
the disc's edge).

THE ROUTES.
  * A: A* (8-connected, no corner cutting, octile heuristic) from the robot to
    the goal. A goal inside the inflation is reached within GOAL_TOL_M (Nav2's
    xy_goal_tolerance, 0.25 m) at the nearest clear cell.
  * B: A* again with every cell within CORRIDOR_M (0.8 m) of A costing x5 --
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
the margin), a live obstacle elsewhere than the stuck spot (the global costmap's
live layers are not read), and doors narrower than the robot plus 2 x 0.21 m.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field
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
class RouteOption:
    option_id: str
    points: List[Point]
    length_m: float
    end: Point


@dataclass
class OptionsResult:
    routes: List[RouteOption] = field(default_factory=list)
    nearest: Optional[RouteOption] = None
    back: Optional[RouteOption] = None
    # Why there are no routes to the goal (or None): "no_map", "robot_off_map",
    # "no_route", "timed_out", "goal_off_map".
    reason: Optional[str] = None
    # Options not offered and why, for the log.
    notes: List[str] = field(default_factory=list)
    elapsed_s: float = 0.0


class _Search:
    """The crop as the searches see it: flat Python lists, for speed."""

    def __init__(self, grid: PlanGrid, interest: Sequence[Point], inflate_m: float) -> None:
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


def compute_options(
    grid: Optional[PlanGrid], robot: Point, goal: Point, *, start: Optional[Point] = None,
    stuck_at: Optional[Point] = None, block_m: float = BLOCK_M, inflate_m: float = INFLATE_M,
    budget_s: float = BUDGET_S, clock: Callable[[], float] = time.monotonic,
) -> OptionsResult:
    """The other ways on from a stuck walk (the module doc). Never raises for a
    bad situation: what cannot be found is left out, with a note."""
    began = clock()
    deadline = began + max(0.05, budget_s)
    result = OptionsResult()

    def done() -> OptionsResult:
        result.elapsed_s = clock() - began
        return result

    if grid is None:
        result.reason = "no_map"
        return done()
    interest = [robot, goal] + [p for p in (start, stuck_at) if p is not None]
    try:
        s = _Search(grid, interest, inflate_m)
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
        if a_found.path is None:
            result.reason = "timed_out" if a_found.timed_out else "no_route"
        else:
            a = _route(s, a_found.path, robot, goal if exact else None, "A")
            result.routes.append(a)
            # B: away from A.
            mask = np.zeros((s.h, s.w), dtype=bool)
            for i in a_found.path:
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
                shared = _shared_fraction(s, a_found.path, b_found.path)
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


def option_body(option: Optional[RouteOption]) -> Optional[dict]:
    """A RouteOption as the relay's `route_options_result` line carries it."""
    if option is None:
        return None
    return {"id": option.option_id, "points": [[x, y] for x, y in option.points],
            "length_m": option.length_m, "end": [option.end[0], option.end[1]]}


__all__ = ["BLOCK_M", "INFLATE_M", "OptionsResult", "PlanGrid", "RouteOption", "compute_options", "option_body"]
