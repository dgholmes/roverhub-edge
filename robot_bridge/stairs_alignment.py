"""Lining the robot up with a flight before it steps on it, in every
STAIRS_MODE (spec 2026-12-12 section 5; the planner is stair_align.py).

WHEN. Before the first flight (at the bottom going up, at the top going
down) and at every landing line-up: the robot is on level ground, and nothing
is sent past the first riser until the robot is on the flight's centre line,
facing it, within LATERAL_TOL_M (0.08 m) and YAW_TOL_DEG (3 deg), at a
standoff that fits: 0.55 m preferred, down to 0.43 m, and only then further
back, up to 0.90 m (stair_align). An ENTRY line-up (the foot going up, the
top going down) also needs the straight walk from that standoff to the edge
free (stair_align THE APPROACH). AlignResult.standoff_m is the one chosen,
and the walks start the flight from there. If it cannot be done, the
staircase is REFUSED there, before stepping on, with the planner's reason
(`AlignmentRefused`).

THE TARGET. The map's staircase is the prior: the flight's first riser
midpoint going up, its top edge going down, and its ascent heading, in the
frame the robot is localised in. The staircase detector (the nav relay's
`detect_stairs`, lidar, StairTracker-confirmed over several frames) refines
it when it is available and AGREES with the prior; a confirmed detection that
DISAGREES refuses (the map or the robot is wrong, and only a person can say
which). No detection (an older relay, nothing confirmed, cameras off): the
prior alone. Going down, the detector cannot see a down flight from the
line-up's standoff (0.43-0.90 m: the drop edge is below its field of view),
so the caller first brings the robot DETECT_DOWN_FROM_M (1.5 m) back from the
top edge (`detect_pose`); the detector itself takes no standoff (it looks
for the map's edge wherever the robot stands).

THE LOOK POSE (2026-12-13). Going up, neither sensor sees a flight from
the standoff: the lidar's view of the floor starts ~1.4 m ahead of base_link,
and the front depth camera's minimum range and field of view need the first
riser 0.65 m or more ahead of base_link to see three risers face-on (guide
23 section 000). So when nothing is confirmed where the line-up starts, or
it starts closer than LOOK_IF_CLOSER_M (0.9 m) to the edge, the robot first
goes to a LOOK POSE on the flight's centre line LOOK_FROM_M (1.0 m) before
the edge, facing it (0.9-1.2 m, whichever fits first), detects there, and
the target fixed from that detection is KEPT for the rest of the line-up: a
later "not seen", or a later detection that differs, does not replace it,
and the final error is judged against it (a later detection that DISAGREES
WITH THE MAP still refuses). Best effort: no room for the look pose (a small
landing), no plan to it, a move to it that fails, or nothing seen there --
the line-up carries on as before (from the map, or what was seen), never
refused for this. Going down the callers already detect from
DETECT_DOWN_FROM_M back, so no look pose. AlignResult.seen_from says where
the target was seen ("start pose", "look pose", "line-up try N", or "" for
the map), and the log says it too.

THE ALIGN GOAL AT THE LOOK DISTANCE (2026-12-13). The nav2 and hybrid
walkers' align goal (their Nav2 stop before flight 1) used to sit at the
line-up's standoff, 0.55-0.8 m out -- under LOOK_IF_CLOSER_M, so every
upward line-up first stepped BACK to the look pose. Going up, with a
detector and the look pose on, the goal now goes to look_goal_m: the look
band (1.0 m, then down to 0.9 m, then up to 1.2 m, whichever fits the
entry's free space first, its straight in preferred clear as for the
standoff). The robot
arrives there, detects once, and closes to the standoff. A detection
confirmed on arrival (LOOK_IF_CLOSER_M to LOOK_KEEP_MAX_M out) counts as
the look: kept to the end like one from the look pose (seen from the "start
pose"). No room for it (a small space): the goal falls back to the
standoff, as before.

DETECTING WHILE LOST (2026-12-14, PICT 2F-3F 12-13 23:11: the map
localiser lost the robot on flight 1; the landing's line-up planned on
odometry, and the detector confirmed nothing in 8 tries for flight 2). The
nav relay places what it sees by the robot's MAP pose, which while lost is
held and wrong, or missing at the cloud's time -- so the prior landed off
the flight and nothing matched. A walker that plans on odometry says so
through `detect_frame` (align's argument, asked before every detection):
("odom", pose) -- the line-up's own pose in the prior's frame -- and the
request goes in the odometry frame (nav_relay_process THE ODOMETRY FRAME):
the relay pins that pose to the robot's odom pose, looks in odom, and
answers in the prior's frame, so the target is placed where the line-up
plans and corrects its drift. ("odom", None): nothing can place the prior,
so nothing is asked and nothing is seen -- never asked in the map frame. No
`detect_frame`, or it answers None: the map frame, as before.

THE LANDING PLACED BY THE DETECTION (2026-12-14). Lost, the landing's free
space is the map's, placed by the same drifted odometry as the prior (PICT,
a pure +10 deg yaw: the detector placed flight 2 right, but the map's
landing sat ~0.4 m and 12 deg off it, and with the live scan's true walls
no 0.43-0.90 m standoff could be reached). The flight just climbed, the
landing and the next flight are rigidly related by the map's staircase, so
when a detection asked in the odometry frame is used as the target, what
the MAP placed in the line-up's space -- the landing's polygons, every
flight's mask, the planning grid -- is carried from the prior's edge to the
detected one (replaced_space; always from the map's own placement, never
compounded), and the landing's far side with it. What the robot MEASURED
where it stands stays where it was measured: the live scan's points (cut
again on the moved landing, so the scan still only ever removes free
space) and the walls blocked moves met. In the map frame nothing moves.

STRAIGHT LANDINGS (2026-12-14, COEX). A straight-through landing was
planned only as wide as the flights, so a long flight that drifted 0.3-0.4
m sideways left no room to shift back and the line-up was refused on the
landing. A straight landing is usually as wide as the stairwell: it is
widened to its own measured width_m (the backend measures it across the
segment from the scan) where the floor's planning grid is free too -- both
must say so -- and the live scan cuts it as before. No grid or no measured
width: the flights' width, as before (landing_space, landing_wide_polygon).

THE FREE SPACE. The floor's planning grid (planning.pgm + yaml, the grid
Nav2 plans on; unknown counts as blocked), with every flight of the
staircase masked out beyond its first riser -- the backend opens the stairs in
the planning grid so Nav2 can plan across them, and the line-up must never
put a foot on a step. No grid: refused ("no planning grid"), never guessed.

THE LOOP (stair_align.AlignmentLoop): plan -> execute (the mode's own
primitives: the controller's turn in place / straight walk, or Nav2 goals) ->
re-detect -> within tolerance, done; else replan, at most MAX_ITERATIONS (3)
plans, then refuse.

numpy is needed (stair_align); it is in requirements.txt. Imported lazily, so
a bridge that never aligns (STAIRS_ENABLED off) never loads it.
"""
from __future__ import annotations

import asyncio
import dataclasses
import logging
import math
import os
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Dict, List, Optional, Sequence, Tuple

logger = logging.getLogger("robot_bridge.stairs_alignment")

Pose = Tuple[float, float, float]
Polygon = List[Tuple[float, float]]

MAX_ITERATIONS = 3
# Not shortened (looked at 2026-12-22): on 2026-12-13 the detections that
# CONFIRMED flight 1 took about 3 s each on rover-jetson (16:08:25, 16:18:12,
# 16:49:43), so a 3 s limit would turn hits into misses.
DETECT_TIMEOUT_S = 4.0
# Going down, detect from at least this far back from the top edge.
DETECT_DOWN_FROM_M = 1.5
# Going up: THE LOOK POSE (module docstring).
LOOK_FROM_M = 1.0
LOOK_MIN_M = 0.9
LOOK_MAX_M = 1.2
LOOK_IF_CLOSER_M = 0.9
# A detection confirmed where the line-up starts, this far out or less (and
# at least LOOK_IF_CLOSER_M), counts as the look: the walkers' align goal is
# placed at the look distance (StairsAligner.look_goal_m) and Nav2 stops up
# to 0.25-0.3 m short of a goal, so the robot arrives 1.0-1.3 m out.
LOOK_KEEP_MAX_M = LOOK_MAX_M + 0.3
# The free space is cut out of the grid this far round a point WINDOW_BACK_M
# behind the flight's edge (StairsAligner.entry_space).
WINDOW_M = 2.5
WINDOW_BACK_M = 0.8
# A flight's mask: its width plus this either side, from its first riser on.
MASK_SIDE_MARGIN_M = 0.05
# The lidar's height above the floor standing (measured 2026-12-11 on
# rover-jetson: the floor 0.567 m below the lidar). Config
# STAIRS_LIDAR_STANDING_HEIGHT_M.
LIDAR_STANDING_HEIGHT_M = 0.567
# A planning grid cell is free at or above this value (254 free, 205
# unknown, 0 occupied: roverhub-backend maps/cloud_clean.py).
PGM_FREE_MIN = 250


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class AlignmentRefused(RuntimeError):
    """The robot could not be lined up: nothing has been sent onto the flight."""

    def __init__(self, reason: str) -> None:
        super().__init__(f"alignment refused: {reason}")
        self.reason = reason


class LineUpMoveFailed(RuntimeError):
    """A line-up move ended short on level ground, the drive stopped and the
    robot standing where it got to (2026-12-13, PICT 2F-3F landing). The
    alignment loop re-plans from there, within its tries; a walker that
    would hand the moves to Nav2 instead decides for itself."""


class LineUpBlocked(LineUpMoveFailed):
    """A line-up move commanded and not moving: something in the way (the
    landing's side, its glass). `move`: "forward", "back" or "turn" (`turn_sign`
    +1 anticlockwise, -1 clockwise). The loop re-plans with what the move
    would have swept next taken as blocked (`blocked_space`)."""

    def __init__(self, reason: str, move: str, turn_sign: float = 0.0) -> None:
        super().__init__(reason)
        self.move = move
        self.turn_sign = turn_sign


class CutSpace:
    """`space` with the cells more than `beyond_m` along `heading` from
    `point` blocked -- within `half_band_m` either side of that line (None:
    all of them, a half-plane). For the landing's measured depth (a wall
    across it) and a wall found by a blocked line-up move. Reads like a
    stair_align.FreeSpace (the planner reads origin, grid, resolution)."""

    def __init__(self, space: Any, point: Tuple[float, float], heading: float, beyond_m: float,
                 half_band_m: Optional[float] = None) -> None:
        self.space = space
        self.point, self.heading, self.beyond_m, self.half_band_m = point, heading, beyond_m, half_band_m
        self.resolution = space.resolution

    @property
    def origin(self):
        return self.space.origin

    @property
    def grid(self):
        return self.space.grid

    def free(self, xy):
        import numpy as np
        xy = np.asarray(xy, dtype=float)
        c, s = math.cos(self.heading), math.sin(self.heading)
        dx, dy = xy[..., 0] - self.point[0], xy[..., 1] - self.point[1]
        cut = (dx * c + dy * s) > self.beyond_m
        if self.half_band_m is not None:
            cut &= np.abs(-dx * s + dy * c) <= self.half_band_m
        return self.space.free(xy) & ~cut

    def replaced(self, src: Pose, dst: Pose) -> "CutSpace":
        """THE LANDING PLACED BY THE DETECTION: the space under it re-placed;
        this cut -- where the robot met something -- stays where it was met."""
        return CutSpace(replaced_space(self.space, src, dst), self.point, self.heading, self.beyond_m,
                        self.half_band_m)


class SweepBlock:
    """`space` with the sliver a blocked turn would have swept next blocked:
    the body's rectangle turned from `pose` by up to `sweep_rad` (signed),
    outside the rectangle where it stands. A wall a corner met is in there
    somewhere; which corner is not known, so every corner's sliver goes."""

    def __init__(self, space: Any, pose: Pose, sweep_rad: float, half_length_m: float,
                 half_width_m: float, steps: int = 6) -> None:
        self.space, self.pose, self.sweep = space, pose, sweep_rad
        self.hl, self.hw, self.steps = half_length_m, half_width_m, steps
        self.resolution = space.resolution

    @property
    def origin(self):
        return self.space.origin

    @property
    def grid(self):
        return self.space.grid

    def _inside(self, xy, yaw: float, shrink: float = 0.0):
        import numpy as np
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = xy[..., 0] - self.pose[0], xy[..., 1] - self.pose[1]
        return ((np.abs(dx * c + dy * s) <= self.hl - shrink) & (np.abs(-dx * s + dy * c) <= self.hw - shrink))

    def free(self, xy):
        import numpy as np
        xy = np.asarray(xy, dtype=float)
        swept = np.zeros(xy.shape[:-1], bool)
        for k in range(1, self.steps + 1):
            swept |= self._inside(xy, self.pose[2] + self.sweep * k / self.steps)
        return self.space.free(xy) & ~(swept & ~self._inside(xy, self.pose[2], 0.01))

    def replaced(self, src: Pose, dst: Pose) -> "SweepBlock":
        """As CutSpace.replaced: the sliver stays where the turn met it."""
        return SweepBlock(replaced_space(self.space, src, dst), self.pose, self.sweep, self.hl, self.hw, self.steps)


def replaced_space(space: Any, src: Pose, dst: Pose) -> Any:
    """`space` with what the MAP placed in it (a landing's polygons, the
    flights' masks, the planning grid) carried rigidly from anchor `src` to
    `dst` (THE LANDING PLACED BY THE DETECTION), and what the robot measured
    where it stands (a live scan, a blocked move) left where it was measured.
    Always from the map's own placement, never compounded. A space that
    cannot be re-placed (an entry's planning grid) is returned as it is."""
    replace = getattr(space, "replaced", None)
    return replace(src, dst) if callable(replace) else space


# A blocked line-up move: the space beyond the body's end, this far on and
# this wide either side of its line, is taken as the wall; a blocked turn,
# the sliver its next BLOCKED_TURN_DEG would have swept.
BLOCKED_BEYOND_M = 0.03
BLOCKED_HALF_BAND_M = 0.6
BLOCKED_TURN_DEG = 15.0


def body_extent(pose: Pose, point: Tuple[float, float], heading: float) -> float:
    """How far the body at `pose` reaches past `point` along `heading` (its
    furthest corner)."""
    from stair_align import BODY_WIDTH_M
    off = _wrap(pose[2] - heading)
    along = (pose[0] - point[0]) * math.cos(heading) + (pose[1] - point[1]) * math.sin(heading)
    return along + HALF_LENGTH_M * abs(math.cos(off)) + BODY_WIDTH_M / 2 * abs(math.sin(off))


def blocked_space(space: Any, pose: Pose, move: str, turn_sign: float = 0.0,
                  far_side: Optional[Tuple[Tuple[float, float], float]] = None) -> Any:
    """`space` with what stopped a `move` from `pose` (where the robot stands,
    blocked) taken as blocked: a wall just past the body's end that way; for
    a turn on a landing whose far side runs across `far_side` (the flight's
    top edge midpoint and heading it came off), that far side where the
    body's furthest corner is now (a corner turning into it is what stops a
    turn there: 2026-12-13, PICT's glass); elsewhere the sliver the turn
    would have swept next."""
    if space is None or isinstance(space, str):
        return space
    if move == "turn" and far_side is not None:
        point, heading = far_side
        return CutSpace(space, point, heading, body_extent(pose, point, heading) + BLOCKED_BEYOND_M / 3)
    if move == "turn" and turn_sign:
        from stair_align import BODY_WIDTH_M
        return SweepBlock(space, pose, math.copysign(math.radians(BLOCKED_TURN_DEG), turn_sign),
                          HALF_LENGTH_M + 0.02, BODY_WIDTH_M / 2 + 0.02)
    if move not in ("forward", "back"):
        return space
    heading = pose[2] if move == "forward" else _wrap(pose[2] + math.pi)
    return CutSpace(space, (pose[0], pose[1]), heading, HALF_LENGTH_M + BLOCKED_BEYOND_M, BLOCKED_HALF_BAND_M)


@dataclass(frozen=True)
class FlightPrior:
    """One flight as the map has it, in the frame of the robot's pose.
    `edge_xy`: first riser midpoint (up) or top edge midpoint (down);
    `ascent_heading`: up the flight."""

    edge_xy: Tuple[float, float]
    ascent_heading: float
    direction: str
    run_m: float
    width_m: Optional[float] = None
    riser_m: Optional[float] = None
    steps: Optional[int] = None
    label: str = "flight"
    # Run per tread (flight run / (steps - 1)): the detector needs riser AND
    # tread to confirm a down flight from the top (it cannot measure them there).
    tread_m: Optional[float] = None

    @property
    def face_heading(self) -> float:
        """The heading the robot faces to walk it."""
        return self.ascent_heading if self.direction == "up" else _wrap(self.ascent_heading + math.pi)

    def link_prior(self) -> Dict[str, Any]:
        return {"edge_mid_map": [self.edge_xy[0], self.edge_xy[1]], "heading_map_rad": self.ascent_heading,
                "riser_m": self.riser_m, "tread_m": self.tread_m, "width_m": self.width_m, "steps": self.steps}

    def detect_pose(self, distance_m: float = DETECT_DOWN_FROM_M) -> Pose:
        """On the centre line `distance_m` back from the edge, facing the flight."""
        h = self.face_heading
        return (self.edge_xy[0] - distance_m * math.cos(h), self.edge_xy[1] - distance_m * math.sin(h), h)


def flight_prior(start_xyz, end_xyz, *, direction: str, width_m: Optional[float] = None,
                 steps: Optional[int] = None, label: str = "flight") -> FlightPrior:
    """A flight in TRAVEL order (start = where the robot steps on: the bottom
    going up, the top going down), as a prior in the same frame."""
    sx, sy, sz = (float(v) for v in start_xyz)
    ex, ey, ez = (float(v) for v in end_xyz)
    travel = math.atan2(ey - sy, ex - sx)
    ascent = travel if direction == "up" else _wrap(travel + math.pi)
    rise = abs(ez - sz)
    run = math.hypot(ex - sx, ey - sy)
    riser = rise / steps if steps else None
    tread = run / (steps - 1) if steps and steps > 1 else None
    return FlightPrior(edge_xy=(sx, sy), ascent_heading=ascent, direction=direction, run_m=run, width_m=width_m,
                       riser_m=riser, steps=steps, label=label, tread_m=tread)


def carry(pose: Pose, src: Pose, dst: Pose) -> Pose:
    """`pose`'s offset from anchor `src`, re-applied at anchor `dst` (another frame)."""
    dx, dy = pose[0] - src[0], pose[1] - src[1]
    c, s = math.cos(-src[2]), math.sin(-src[2])
    fx, fy = c * dx - s * dy, s * dx + c * dy
    c2, s2 = math.cos(dst[2]), math.sin(dst[2])
    return (dst[0] + c2 * fx - s2 * fy, dst[1] + s2 * fx + c2 * fy, _wrap(dst[2] + _wrap(pose[2] - src[2])))


def carry_prior(prior: FlightPrior, src: Pose, dst: Pose) -> FlightPrior:
    x, y, h = carry((prior.edge_xy[0], prior.edge_xy[1], prior.ascent_heading), src, dst)
    return dataclasses.replace(prior, edge_xy=(x, y), ascent_heading=h)


def flight_mask(start_xy, end_xy, width_m: Optional[float], default_width_m: float = 1.2) -> Polygon:
    """The flight's footprint from its first riser (travel order) to its far end."""
    w = (width_m or default_width_m) / 2 + MASK_SIDE_MARGIN_M
    h = math.atan2(end_xy[1] - start_xy[1], end_xy[0] - start_xy[0])
    nx, ny = -math.sin(h) * w, math.cos(h) * w
    return [(start_xy[0] + nx, start_xy[1] + ny), (end_xy[0] + nx, end_xy[1] + ny),
            (end_xy[0] - nx, end_xy[1] - ny), (start_xy[0] - nx, start_xy[1] - ny)]


def carry_polygon(poly: Polygon, src: Pose, dst: Pose) -> Polygon:
    return [carry((x, y, 0.0), src, dst)[:2] for x, y in poly]


def plan_segments(plan) -> List[Tuple[str, Tuple[float, float, float], Tuple[float, float, float]]]:
    """A StairsPlan's segments in travel order (a zone's flight becomes one)."""
    if plan.path:
        return [(str(k), tuple(float(v) for v in s), tuple(float(v) for v in e)) for k, s, e in plan.path]
    sx, sy = plan.entry_xy
    return [("flight", (sx, sy, 0.0), (sx + plan.length_m * math.cos(plan.heading_rad),
                                       sy + plan.length_m * math.sin(plan.heading_rad), 0.0))]


def plan_flights(plan) -> List[Tuple[int, FlightPrior]]:
    """(segment index, prior) for every flight of a StairsPlan, in travel
    order, in the plan's GEOMETRY frame (the lower floor's)."""
    meta = tuple(getattr(plan, "segment_meta", ()) or ())
    out = []
    n = 0
    for i, (kind, start, end) in enumerate(plan_segments(plan)):
        if kind != "flight":
            continue
        n += 1
        width, steps = meta[i] if i < len(meta) else (None, None)
        out.append((i, flight_prior(start, end, direction=plan.direction, width_m=width, steps=steps,
                                    label=f"flight {n}")))
    return out


def plan_masks(plan) -> List[Polygon]:
    """Every flight's footprint (geometry frame), from its first riser on."""
    meta = tuple(getattr(plan, "segment_meta", ()) or ())
    return [flight_mask(s[:2], e[:2], meta[i][0] if i < len(meta) else None)
            for i, (k, s, e) in enumerate(plan_segments(plan)) if k == "flight"]


def _rect(start, heading: float, length: float, half_width: float) -> Polygon:
    ux, uy = math.cos(heading), math.sin(heading)
    nx, ny = -uy * half_width, ux * half_width
    ex, ey = start[0] + ux * length, start[1] + uy * length
    return [(start[0] + nx, start[1] + ny), (ex + nx, ey + ny), (ex - nx, ey - ny), (start[0] - nx, start[1] - ny)]


def landing_polygons(plan, seg_index: int, default_width_m: float = 1.2) -> Optional[List[Polygon]]:
    """The landing at `seg_index` (travel order), geometry frame, as polygons
    whose union is where the body may stand. Its path segment runs from the
    flight it comes off (that flight's end) to the next flight's first riser.
    A straight-on landing (the flights within 45 deg): one rectangle along
    the segment, the flights' width across. A turning one (a switchback, an
    L): `width_m` deep beyond the flight it comes off and before the next --
    the flights' continuation and approach, and the band between. None: not
    a landing."""
    segs = plan_segments(plan)
    if not (0 <= seg_index < len(segs)) or segs[seg_index][0] == "flight":
        return None
    meta = tuple(getattr(plan, "segment_meta", ()) or ())

    def width(j):
        return (meta[j][0] if 0 <= j < len(meta) and meta[j][0] else None)
    _k, s, e = segs[seg_index]
    prev = segs[seg_index - 1] if seg_index > 0 and segs[seg_index - 1][0] == "flight" else None
    nxt = segs[seg_index + 1] if seg_index + 1 < len(segs) and segs[seg_index + 1][0] == "flight" else None
    fw = max([w for w in (width(seg_index - 1) if prev else None, width(seg_index + 1) if nxt else None)
              if w] or [default_width_m])
    length = math.hypot(e[0] - s[0], e[1] - s[1])
    h_seg = math.atan2(e[1] - s[1], e[0] - s[0]) if length > 1e-6 else 0.0
    h1 = math.atan2(prev[2][1] - prev[1][1], prev[2][0] - prev[1][0]) if prev else h_seg
    h2 = math.atan2(nxt[2][1] - nxt[1][1], nxt[2][0] - nxt[1][0]) if nxt else h_seg
    if abs(_wrap(h2 - h1)) < math.radians(45.0) or length < 1e-6 and prev is None:
        return [_rect(s, h_seg, max(length, 1e-3), fw / 2)]
    depth = width(seg_index) or default_width_m
    polys = [_rect(s, h1, depth, fw / 2), _rect((e[0] - math.cos(h2) * depth, e[1] - math.sin(h2) * depth),
                                               h2, depth, fw / 2)]
    if length > 1e-6:
        ux, uy = math.cos(h1) * depth, math.sin(h1) * depth
        polys.append([(s[0], s[1]), (e[0], e[1]), (e[0] + ux, e[1] + uy), (s[0] + ux, s[1] + uy)])
    return polys


def landing_wide_polygon(plan, seg_index: int, default_width_m: float = 1.2) -> Optional[Polygon]:
    """A STRAIGHT-ON landing's full width (STRAIGHT LANDINGS): the rectangle
    along its segment, as wide as the landing's own `width_m` -- the backend
    measures it across the segment from the scan (maps/storeys.py, the
    landing blob's lateral extent), which on a straight landing is across
    the stairwell -- when that is wider than the flights. None: a turning
    landing, no measured width, or none wider than the flights."""
    segs = plan_segments(plan)
    if not (0 <= seg_index < len(segs)) or segs[seg_index][0] == "flight" or turning_landing(plan, seg_index):
        return None
    meta = tuple(getattr(plan, "segment_meta", ()) or ())

    def width(j):
        return (meta[j][0] if 0 <= j < len(meta) and meta[j][0] else None)
    own = width(seg_index)
    flights = [width(j) for j in (seg_index - 1, seg_index + 1)
               if 0 <= j < len(segs) and segs[j][0] == "flight" and width(j)]
    fw = max(flights or [default_width_m])
    if own is None or own <= fw + 1e-9:
        return None
    _k, s, e = segs[seg_index]
    length = math.hypot(e[0] - s[0], e[1] - s[1])
    if length < 1e-6:
        return None
    return _rect(s, math.atan2(e[1] - s[1], e[0] - s[0]), length, own / 2)


def _carry_xy(xy, src: Pose, dst: Pose):
    """(..., 2) points carried from anchor `src` to `dst` (carry, vectorised)."""
    import numpy as np
    xy = np.asarray(xy, dtype=float)
    dx, dy = xy[..., 0] - src[0], xy[..., 1] - src[1]
    c, s = math.cos(-src[2]), math.sin(-src[2])
    fx, fy = c * dx - s * dy, s * dx + c * dy
    c2, s2 = math.cos(dst[2]), math.sin(dst[2])
    return np.stack([dst[0] + c2 * fx - s2 * fy, dst[1] + s2 * fx + c2 * fy], axis=-1)


class PlacedLanding:
    """A landing's free space (landing_space) that knows how the map placed
    it, so it can be placed again by the detected edge (`replaced`, THE
    LANDING PLACED BY THE DETECTION). Reads like a stair_align.FreeSpace."""

    def __init__(self, build: Callable[[Optional[Tuple[Pose, Pose]]], Any],
                 moved: Optional[Tuple[Pose, Pose]] = None) -> None:
        self._build, self.moved = build, moved
        self.space = build(moved)
        self.resolution = self.space.resolution

    @property
    def origin(self):
        return self.space.origin

    @property
    def grid(self):
        return self.space.grid

    def free(self, xy):
        return self.space.free(xy)

    def replaced(self, src: Pose, dst: Pose) -> "PlacedLanding":
        """The same landing carried rigidly from anchor `src` to `dst` (both
        in this space's frame) -- from the map's placement, never from a
        previous re-placement."""
        return PlacedLanding(self._build, (tuple(src), tuple(dst)))


def landing_space(plan, seg_index: int, grid: Any = None, room: Any = None):
    """stair_align.FreeSpace-like space of the landing at `seg_index` with
    the flights masked (a PlacedLanding), or why there is none. The
    landing's polygons (landing_polygons: its map depth) are only what the
    map SAYS; `grid` -- a FreeSpace of the LOWER floor's planning grid round
    the landing, in the geometry frame (StairsAligner.landing_space) -- is
    what the lidar saw: walls round a stairwell stand through every floor,
    so a cell blocked there is blocked on the landing too, and the landing
    is their intersection. (PICT: the map gives 1.80 m, the grid 1.45 m.)

    STRAIGHT LANDINGS (2026-12-14, COEX): a straight-through landing is
    usually as wide as the stairwell, not the flights. `room` (the same
    planning grid, read whether or not `grid` cuts) widens one to its own
    measured width (landing_wide_polygon) where the grid is free too -- the
    map's width and the grid must both say so; the flights' band itself is
    never cut by `room`. No `room` or no measured width: the flights' width,
    as before."""
    polys = landing_polygons(plan, seg_index)
    if polys is None:
        return f"segment {seg_index + 1} is not a landing"
    try:
        import numpy as np
        from stair_align import FreeSpace, _point_in_polygon
    except ImportError as exc:
        return f"the alignment planner cannot load ({exc})"
    wide = landing_wide_polygon(plan, seg_index) if room is not None else None
    masks = plan_masks(plan)

    def build(moved: Optional[Tuple[Pose, Pose]]):
        ps, ws, ms = polys, wide, masks
        if moved is not None:
            ps = [carry_polygon(p, *moved) for p in ps]
            ws = carry_polygon(ws, *moved) if ws is not None else None
            ms = [carry_polygon(m, *moved) for m in ms]
        space = FreeSpace.from_polygons(ps + ([ws] if ws is not None else []))
        res = space.resolution
        xs = space.origin[0] + (np.arange(space.grid.shape[1]) + 0.5) * res
        ys = space.origin[1] + (np.arange(space.grid.shape[0]) + 0.5) * res
        xx, yy = np.meshgrid(xs, ys)
        xy = np.stack([xx, yy], axis=-1)
        # The grids are the map's: read where each cell was before it moved.
        at_map = _carry_xy(xy, moved[1], moved[0]) if moved is not None else xy
        cells = np.zeros(xx.shape, bool)
        for p in ps:
            cells |= _point_in_polygon(xx, yy, np.asarray(p, float))
        if grid is not None:
            cells &= grid.free(at_map)
        if ws is not None:
            cells |= _point_in_polygon(xx, yy, np.asarray(ws, float)) & room.free(at_map)
        for m in ms:
            cells &= ~_point_in_polygon(xx, yy, np.asarray(m, float))
        return FreeSpace(cells, res, space.origin)
    return PlacedLanding(build)


# Where the robot stands coming off a flight onto a landing: its body just
# clear of the last step (half its length plus the footprint margin).
ARRIVE_M = 0.42
# THE WALK-ON WINDOW (2026-12-12, the operator's rule for tight landings).
# Coming off a flight onto a TURNING landing, the body's centre stops at
# least HIND_CLEAR_M past the flight's last edge (half the body + 5 cm: the
# hind feet off the step), and its front never comes within FRONT_CLEAR_M of
# the far side of the landing's free space; level not confirmed by then:
# HOLD STANDING there. Both ends come from the landing's FREE depth straight
# ahead (landing_walk_on), which is the map's landing cut by the planning grid.
HIND_CLEAR_M = 0.43
FRONT_CLEAR_M = 0.15
HALF_LENGTH_M = 0.38
# The body's band across, for the free depth ahead: half its width + the
# footprint margin, plus a little for where it comes off the flight.
WALK_ON_BAND_M = 0.37 / 2 + 0.02 + 0.05
# Where level is CONFIRMED coming off a flight: the body's centre this far
# past its last edge, the level hold (and its creep) included. A property of
# the robot on the steps, not of any walker (STAIRS_LEVEL_AT_M; 0.6 assumed
# from the 2026-11-29 straddle until measured). ONE entry rule for every
# mode (walk_on_problem, 2026-12-12): before this, only the controller used
# it, so nav2 "walked" 1.05 m landings that, with level at 0.6 m, it could
# only have held standing on.
LEVEL_AT_M = 0.6
# The walker stops this far inside the window's far end.
WALK_ON_MARGIN_M = 0.03


def landing_far_side(plan, seg_index: int) -> Optional[Tuple[Tuple[float, float], float]]:
    """(the top edge midpoint, heading) of the flight before landing
    `seg_index`: its far side runs across that heading. None: no such flight."""
    segs = plan_segments(plan)
    if not (0 < seg_index < len(segs)) or segs[seg_index - 1][0] != "flight":
        return None
    _k, ps, pe = segs[seg_index - 1]
    return (pe[0], pe[1]), math.atan2(pe[1] - ps[1], pe[0] - ps[0])


def landing_depth_cut(plan, seg_index: int, space: Any, pose: Pose) -> Tuple[Any, Optional[float]]:
    """A landing whose far side stopped the robot coming off the flight
    before it (2026-12-13, PICT: the map's 1.75-1.80 m landing was ~1.0 m to
    the glass): (`space` no deeper past that flight's last edge than the
    body's front where it stands at `pose`, that depth), or (`space`, None)
    when there is nothing to cut (no flight before it, no free space)."""
    far = landing_far_side(plan, seg_index)
    if space is None or isinstance(space, str) or far is None:
        return space, None
    front = body_extent(pose, far[0], far[1])
    return CutSpace(space, far[0], far[1], front), front


# LIVE SCAN (2026-12-14). While the map localiser is lost on a landing (PICT
# 2F-3F, 2026-12-13 23:11: lost from mid-flight-1, the landing's line-up
# planned "turn +92 deg, forward 1.42 m, turn +90 deg" on the map's landing,
# walked ~1.5 m and stood 12 s against the glass), the line-up plans on
# odometry and the map's landing, which can be ~0.35 m wrong about its depth.
# The nav relay's local scan (nav_relay_process THE LOCAL SCAN: /scan in the
# odom frame, whether localised or not; nav_link.NavLink.local_scan) is what
# the lidar sees NOW, so the landing's free space is cut by it before the
# line-up plans (live_scan_space). The cut only ever REMOVES free space: a
# sample older than LOCAL_SCAN_MAX_AGE_S, or none, leaves the space as it was.
#
# Frames: each point is placed relative to the scan's `base` (base_link in
# odom at the scan's stamp) and carried to where the line-up says the robot
# stands (`here`, its geometry frame -- odometry from the flight's end while
# lost). The two odometries (ROS odom, the gRPC poll) never have to agree;
# what it assumes is that the robot has not moved between the scan and
# `here`, so the caller takes only a scan that arrived after the robot
# stopped (stairs_hybrid waits up to LOCAL_SCAN_WAIT_S for one).
#
# What is blocked: every cell within LOCAL_SCAN_CLEAR_M of a point (a thinned
# wall's neighbouring points are a few cm apart at a few metres), and every
# cell BEHIND a point as the lidar looks (further along the bearing than the
# nearest return in that LOCAL_SCAN_BIN_DEG bin or the one either side,
# plus LOCAL_SCAN_CLEAR_M) -- what is behind a wall is not free. A bearing
# with no return (open, or glass the lidar does not see) is left to the map.
# Points left out: further than LOCAL_SCAN_REACH_M from the lidar; inside the
# robot's own body (+ LOCAL_SCAN_SELF_MARGIN_M); and inside or within
# LOCAL_SCAN_MASK_MARGIN_M of a flight's mask -- /scan sees the next flight's
# risers as a wall at its foot (the costmaps' reason for STAIRS OBSTACLES),
# and the line-up's standoff is in front of them; the flights are blocked in
# the free space already.
LOCAL_SCAN_MAX_AGE_S = 0.5
LOCAL_SCAN_WAIT_S = 1.0
LOCAL_SCAN_POLL_S = 0.05
LOCAL_SCAN_REACH_M = 3.0
LOCAL_SCAN_CLEAR_M = 0.05
LOCAL_SCAN_BIN_DEG = 1.0
LOCAL_SCAN_SELF_MARGIN_M = 0.1
LOCAL_SCAN_MASK_MARGIN_M = 0.2


def local_scan_in_frame(sample: Any, here: Pose) -> Tuple[List[Tuple[float, float]], Tuple[float, float]]:
    """(the sample's points, the lidar's position), carried from the scan's
    odom frame into the frame `here` is in: each point's offset from the
    scan's `base` re-applied at `here` (LIVE SCAN)."""
    base = tuple(sample.base)
    points = [carry((px, py, 0.0), base, here)[:2] for px, py in sample.points]
    lidar = carry(tuple(sample.pose), base, here)
    return points, (lidar[0], lidar[1])


def _near_polygon(xy, poly, margin: float):
    """Which of the (N, 2) points `xy` are inside polygon `poly` or within
    `margin` of its edges."""
    import numpy as np
    from stair_align import _point_in_polygon
    p = np.asarray(poly, float)
    out = _point_in_polygon(xy[:, 0], xy[:, 1], p)
    for i in range(len(p)):
        a, b = p[i], p[(i + 1) % len(p)]
        d = b - a
        t = np.clip(((xy - a) @ d) / max(float(d @ d), 1e-12), 0.0, 1.0)
        out |= np.hypot(*(xy - (a + t[:, None] * d)).T) <= margin
    return out


def live_scan_space(space: Any, points: Sequence[Tuple[float, float]], lidar_xy: Tuple[float, float], here: Pose,
                    masks: Sequence[Polygon] = (), *, reach_m: float = LOCAL_SCAN_REACH_M,
                    clear_m: float = LOCAL_SCAN_CLEAR_M, bin_deg: float = LOCAL_SCAN_BIN_DEG,
                    self_margin_m: float = LOCAL_SCAN_SELF_MARGIN_M,
                    mask_margin_m: float = LOCAL_SCAN_MASK_MARGIN_M) -> Tuple[Any, int, int]:
    """(`space` cut by the live scan, the points used, the cells that were
    free and now are not) -- LIVE SCAN. `points` and `lidar_xy` are in
    `space`'s frame (local_scan_in_frame), `here` the robot there, `masks`
    the plan's flights (plan_masks). A materialised stair_align.FreeSpace on
    `space`'s own grid: every cell's verdict is `space.free` at its centre
    AND not blocked by the scan, so wrappers (CutSpace) are honoured and
    nothing is ever freed. No usable point, or no space: `space` itself."""
    if space is None or isinstance(space, str) or not points:
        return space, 0, 0
    import numpy as np
    from stair_align import BODY_WIDTH_M, FreeSpace

    pts = np.asarray(points, float).reshape(-1, 2)
    lx, ly = float(lidar_xy[0]), float(lidar_xy[1])
    keep = np.all(np.isfinite(pts), axis=1)
    keep &= np.hypot(pts[:, 0] - lx, pts[:, 1] - ly) <= reach_m
    c, s = math.cos(here[2]), math.sin(here[2])
    dx, dy = pts[:, 0] - here[0], pts[:, 1] - here[1]
    keep &= ~((np.abs(dx * c + dy * s) <= HALF_LENGTH_M + self_margin_m)
              & (np.abs(-dx * s + dy * c) <= BODY_WIDTH_M / 2 + self_margin_m))
    for m in masks:
        keep &= ~_near_polygon(pts, m, mask_margin_m)
    pts = pts[keep]
    if not len(pts):
        return space, 0, 0
    res = float(space.resolution)
    ox, oy = float(space.origin[0]), float(space.origin[1])
    h, w = space.grid.shape
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (np.arange(h) + 0.5) * res
    xx, yy = np.meshgrid(xs, ys)
    free = np.asarray(space.free(np.stack([xx, yy], axis=-1)), bool)
    # Near a point: each point's cell, grown by clear_m (+ half a cell).
    near = np.zeros((h, w), bool)
    k = int(math.ceil(clear_m / res + 0.5))
    col = np.floor((pts[:, 0] - ox) / res).astype(np.int64)
    row = np.floor((pts[:, 1] - oy) / res).astype(np.int64)
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if math.hypot(di, dj) * res > clear_m + res:
                continue
            r, q = row + di, col + dj
            ok = (r >= 0) & (r < h) & (q >= 0) & (q < w)
            near[r[ok], q[ok]] = True
    # Behind a point: the nearest return per bearing bin, either neighbour too.
    nb = max(1, int(round(360.0 / bin_deg)))
    width = 2.0 * math.pi / nb

    def bins(x, y):
        return np.floor((np.arctan2(y - ly, x - lx) + math.pi) / width).astype(np.int64) % nb
    hit = np.full(nb, np.inf)
    np.minimum.at(hit, bins(pts[:, 0], pts[:, 1]), np.hypot(pts[:, 0] - lx, pts[:, 1] - ly))
    hit = np.minimum(hit, np.minimum(np.roll(hit, 1), np.roll(hit, -1)))
    behind = np.hypot(xx - lx, yy - ly) > hit[bins(xx, yy)] + clear_m
    cells = free & ~near & ~behind
    recipe = (tuple(map(tuple, np.asarray(points, float).reshape(-1, 2))), (lx, ly), tuple(here), tuple(masks),
              dict(reach_m=reach_m, clear_m=clear_m, bin_deg=bin_deg, self_margin_m=self_margin_m,
                   mask_margin_m=mask_margin_m))
    return (ScanCut(space, FreeSpace(cells, res, (ox, oy)), recipe), int(len(pts)),
            int(np.count_nonzero(free & ~cells)))


class ScanCut:
    """live_scan_space's answer: the cut space (`space`, materialised) and
    how it was made, so a landing re-placed by the detection (`replaced`)
    is cut again by the same scan where the scan saw it -- the scan's
    points stay put, the map's flights (whose risers the scan's points
    near them are) move with the map. Reads like a stair_align.FreeSpace."""

    def __init__(self, base: Any, space: Any, recipe: tuple) -> None:
        self.base, self.space, self._recipe = base, space, recipe
        self.resolution = space.resolution

    @property
    def origin(self):
        return self.space.origin

    @property
    def grid(self):
        return self.space.grid

    def free(self, xy):
        return self.space.free(xy)

    def replaced(self, src: Pose, dst: Pose) -> Any:
        points, lidar, here, masks, kw = self._recipe
        moved_masks = [carry_polygon(list(m), src, dst) for m in masks]
        return live_scan_space(replaced_space(self.base, src, dst), points, lidar, here, moved_masks, **kw)[0]


def walk_on_problem(window: "WalkOn", level_at_m: float = LEVEL_AT_M) -> Optional[str]:
    """Why no walker can stop on this turning landing coming off the flight,
    or None: the window must reach past both the hind-clear minimum and the
    point where level is confirmed (`level_at_m`), plus WALK_ON_MARGIN_M.
    The physical floor (level confirmed by HIND_CLEAR_M): HIND_CLEAR_M +
    margin + HALF_LENGTH_M + FRONT_CLEAR_M = 0.99 m free ahead."""
    need = max(window.min_m, level_at_m) + WALK_ON_MARGIN_M
    if window.max_m >= need - 1e-9:
        return None
    why = (f"level is confirmed about {level_at_m:.2f} m past the edge (STAIRS_LEVEL_AT_M)"
           if level_at_m > window.min_m else
           f"the hind feet are off the step {window.min_m:.2f} m past the edge")
    return (f"{window.describe()}; {why}, so it needs "
            f"{need + FRONT_CLEAR_M + HALF_LENGTH_M:.2f} m free ahead")


@dataclass(frozen=True)
class WalkOn:
    """Where the body's centre may stop coming off flight `flight` onto
    landing `landing` (travel-order segment indices), measured past the
    flight's last edge along it: [min_m, max_m]; `depth_m` the free depth
    straight ahead of the edge."""
    landing: int
    flight: int
    depth_m: float
    min_m: float
    max_m: float

    @property
    def fits(self) -> bool:
        return self.max_m >= self.min_m

    def describe(self) -> str:
        return (f"landing {self.landing + 1}: {self.depth_m:.2f} m free ahead of the flight's top edge; the body may "
                f"stop {self.min_m:.2f}-{self.max_m:.2f} m past it (hind feet {HIND_CLEAR_M - HALF_LENGTH_M:.2f} m "
                f"off the step, front {FRONT_CLEAR_M:.2f} m off the far side)")


def turning_landing(plan, seg_index: int) -> bool:
    """A landing between two flights that turns 45 deg or more (an L, a
    switchback): the body must stop on it and turn. A straight one is walked
    through (its far side is the next flight)."""
    segs = plan_segments(plan)
    if not (0 < seg_index < len(segs) - 1) or segs[seg_index][0] == "flight":
        return False
    prev = segs[seg_index - 1]
    nxt = next((segs[j] for j in range(seg_index + 1, len(segs)) if segs[j][0] == "flight"), None)
    if prev[0] != "flight" or nxt is None:
        return False
    h1 = math.atan2(prev[2][1] - prev[1][1], prev[2][0] - prev[1][0])
    h2 = math.atan2(nxt[2][1] - nxt[1][1], nxt[2][0] - nxt[1][0])
    return abs(_wrap(h2 - h1)) >= math.radians(45.0)


def landing_walk_on(plan, seg_index: int, space: Any) -> Optional[WalkOn]:
    """The walk-on window coming off the flight before a TURNING landing
    (else None): the free depth straight ahead of that flight's last edge,
    over the body's band, in `space` (landing_space). A string `space`: None
    (the line-up refuses on it anyway)."""
    if isinstance(space, str) or space is None or not turning_landing(plan, seg_index):
        return None
    import numpy as np
    segs = plan_segments(plan)
    _k, ps, pe = segs[seg_index - 1]
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])
    ux, uy = math.cos(h), math.sin(h)
    step = space.resolution / 2
    across = np.linspace(-WALK_ON_BAND_M, WALK_ON_BAND_M, 13)
    # From just past the edge: the flight's own mask (and its rasterised
    # cell) reaches the edge line itself.
    d = depth = 2 * space.resolution
    limit = 6.0
    while d < limit:
        pts = np.array([(pe[0] + d * ux - a * uy, pe[1] + d * uy + a * ux) for a in across])
        if not bool(space.free(pts).all()):
            break
        depth = d
        d += step
    return WalkOn(seg_index, seg_index - 1, depth, HIND_CLEAR_M, depth - FRONT_CLEAR_M - HALF_LENGTH_M)


def walk_on_windows(plan, space_for: Callable[[int], Any]) -> Dict[int, WalkOn]:
    """{landing segment index: WalkOn} for every turning landing of `plan`
    (travel order), each from `space_for(i)`'s free depth."""
    out: Dict[int, WalkOn] = {}
    for i, (kind, _s, _e) in enumerate(plan_segments(plan)):
        if kind != "flight" and turning_landing(plan, i):
            window = landing_walk_on(plan, i, space_for(i))
            if window is not None:
                out[i] = window
    return out


def landing_fit_problem(plan, arrive_m: Any = (ARRIVE_M,), space_for: Optional[Callable[[int], Any]] = None
                        ) -> Optional[str]:
    """Why a landing between two flights cannot be lined up on, or None: the
    planner itself, from where the robot arrives (just off the flight it
    comes off, facing along it) to square on the next flight's centre line,
    inside the landing. Checked before the first step: such a staircase is
    refused at its entry, never on the landing.

    `arrive_m`: how far past the flight's end the walker's body centre may
    stop coming off it -- a sequence, or a callable taking the landing's
    WalkOn (None on a straight landing) and returning a sequence or a string
    (why that walker cannot stop on it: refused). Each must plan.
    `space_for(i)`: the landing's free space (default: the map's polygons
    alone). A planner that cannot load: None (each line-up then refuses)."""
    try:
        from stair_align import AlignmentRefusal, StairTarget, plan_alignment
    except ImportError:
        return None
    segs = plan_segments(plan)
    flights = dict(plan_flights(plan))
    for i, (kind, _start, _end) in enumerate(segs):
        if kind == "flight" or i == 0 or segs[i - 1][0] != "flight":
            continue
        nxt = next((j for j in range(i + 1, len(segs)) if segs[j][0] == "flight"), None)
        if nxt is None:
            continue
        space = space_for(i) if space_for is not None else landing_space(plan, i)
        if isinstance(space, str):
            return space
        window = landing_walk_on(plan, i, space)
        prior = flights[nxt]
        if callable(arrive_m):
            arrivals = arrive_m(window)
            if isinstance(arrivals, str):
                return f"landing_too_small: {arrivals} -- cannot line up on {prior.label}"
        else:
            arrivals = arrive_m
            if window is not None and not window.fits:
                return (f"landing_too_small: {window.describe()} -- no room to stop, so no line-up on "
                        f"{prior.label}")
        _k, ps, pe = segs[i - 1]
        h1 = math.atan2(pe[1] - ps[1], pe[0] - ps[0])
        res = None
        for d in sorted(set(arrivals)):
            arrive = (pe[0] + d * math.cos(h1), pe[1] + d * math.sin(h1), h1)
            res = plan_alignment(arrive, StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading), space)
            if isinstance(res, AlignmentRefusal):
                break
        if isinstance(res, AlignmentRefusal):
            meta = tuple(getattr(plan, "segment_meta", ()) or ())
            depth = window.depth_m if window is not None else (meta[i][0] if i < len(meta) and meta[i][0] else None)
            return (f"{res.reason}: landing {i + 1}" + (f" ({depth:.2f} m free)" if depth else "")
                    + f" is too small to line up on {prior.label} from {d:.2f} m past the flight: {res.detail}")
    return None


def descent_anchor(plan) -> Optional[Tuple[Pose, Pose]]:
    """Going down a staircase, (geometry anchor, start-floor anchor): the
    descent's entry pose (exit_pose facing down) in the LOWER floor's frame,
    and the same pose in the UPPER floor's. Exact when the plan's
    anchor_source is "placement" or "detector"; "assumed" puts it at the top
    riser (stairs_step DESCENT ANCHOR) and must be resolved first
    (resolve_descent_anchor). None: the plan's frame is the robot's."""
    if getattr(plan, "entry_in_geometry", None) is None:
        return None
    return (tuple(plan.entry_in_geometry), (plan.entry_xy[0], plan.entry_xy[1], plan.heading_rad))


# Going down with no usable placement, the detector's drop edge anchors the
# descent: its edge may lie up to this far in front of the assumed top riser
# (exit_pose is "level, past the last riser"; the detector's own search window
# is 1.2 m round the prior), or this far behind it, and must agree across and
# in heading as the detector's own rule does (stair_detector._prior_offset).
MAX_EXIT_GAP_M = 1.2
DROP_ALONG_BEHIND_M = 0.3
DROP_LATERAL_TOL_M = 0.2
DROP_HEADING_TOL_DEG = 8.0


def drop_edge_offset(prior: "FlightPrior", det: dict) -> Tuple[float, float, float]:
    """(along, lateral, heading deg) of a detection against `prior`, in the
    prior's ascent axes (+ along = further up the flight)."""
    x, y = float(det["edge_mid_map"][0]), float(det["edge_mid_map"][1])
    h = prior.ascent_heading
    dx, dy = x - prior.edge_xy[0], y - prior.edge_xy[1]
    along = dx * math.cos(h) + dy * math.sin(h)
    lateral = -dx * math.sin(h) + dy * math.cos(h)
    return along, lateral, math.degrees(_wrap(float(det["heading_map_rad"]) - h))


def drop_edge_problem(prior: "FlightPrior", det: dict) -> Optional[str]:
    """Why a confirmed drop edge cannot anchor a descent whose gap is
    unknown, or None."""
    along, lateral, dh = drop_edge_offset(prior, det)
    if not (-MAX_EXIT_GAP_M <= along <= DROP_ALONG_BEHIND_M):
        return f"its edge is {along:+.2f} m along the flight from the assumed top riser"
    if abs(lateral) > DROP_LATERAL_TOL_M:
        return f"its edge is {lateral:+.2f} m across the map's flight"
    if abs(dh) > DROP_HEADING_TOL_DEG:
        return f"its heading is {dh:+.1f} deg off the map's flight"
    return None


def reanchor_descent(plan, det: dict):
    """`plan` with its descent anchored on a confirmed drop edge `det` (upper
    floor's map frame): the entry pose's offset from the detected edge is
    carried onto the map's top riser in the lower frame."""
    flights = plan_flights(plan)
    if not flights:
        return plan
    prior = flights[0][1]           # geometry frame: the top riser, ascent heading
    upper_edge = (float(det["edge_mid_map"][0]), float(det["edge_mid_map"][1]),
                  _wrap(float(det["heading_map_rad"]) + math.pi))
    geom_edge = (prior.edge_xy[0], prior.edge_xy[1], prior.face_heading)
    entry = (plan.entry_xy[0], plan.entry_xy[1], plan.heading_rad)
    return dataclasses.replace(plan, entry_in_geometry=carry(entry, upper_edge, geom_edge), anchor_source="detector")


# --- the planning grid --------------------------------------------------------------


@dataclass(frozen=True)
class Grid:
    free: Any            # numpy bool array, row 0 = the LOWEST y (flipped from the image)
    resolution: float
    origin: Tuple[float, float]


def _read_yaml_values(path: str) -> Dict[str, str]:
    values: Dict[str, str] = {}
    with open(path, encoding="utf-8") as handle:
        for line in handle.read().splitlines():
            key, sep, value = line.split("#", 1)[0].partition(":")
            if sep:
                values[key.strip()] = value.strip().strip("\"'")
    return values


def read_planning_grid(yaml_path: str) -> Grid:
    """A Nav2 map yaml + its 8-bit P5 image as a free/blocked grid. Image row
    0 is the TOP (max y); the grid here is flipped so row 0 is origin y.
    Unknown (205) and occupied are blocked. Raises OSError / ValueError."""
    import numpy as np

    values = _read_yaml_values(yaml_path)
    image = values.get("image")
    if not image:
        raise ValueError(f"{yaml_path} names no image")
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(yaml_path), image)
    resolution = float(values["resolution"])
    ox, oy, oyaw = (float(v) for v in values["origin"].strip("[] ").split(","))
    if oyaw != 0.0:
        raise ValueError(f"{yaml_path}: a rotated origin is not handled")
    if float(values.get("negate", "0")) != 0.0:
        raise ValueError(f"{yaml_path}: negate is not handled")
    with open(image, "rb") as handle:
        data = handle.read()
    width, height, pixels = _pgm(data, image)
    img = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width)
    return Grid(free=np.flipud(img >= PGM_FREE_MIN).copy(), resolution=resolution, origin=(ox, oy))


def _pgm(data: bytes, where: str) -> Tuple[int, int, bytes]:
    try:
        from shared.schemas.map_hash import pgm_pixels
        return pgm_pixels(data, where)
    except ImportError:  # pragma: no cover -- an older shared/
        import re
        m = re.match(rb"P5\s+(?:#[^\n]*\s+)*(\d+)\s+(\d+)\s+(\d+)\s", data)
        if m is None:
            raise ValueError(f"{where} is not a binary PGM") from None
        w, h = int(m.group(1)), int(m.group(2))
        return w, h, data[m.end():m.end() + w * h]


def free_space_from_grid(grid: Grid, centre: Tuple[float, float], masks: Sequence[Polygon],
                         window_m: float = WINDOW_M):
    """stair_align.FreeSpace cut out of `grid` round `centre`, with `masks`
    (flight footprints) blocked."""
    import numpy as np
    from stair_align import FreeSpace, _point_in_polygon

    res = grid.resolution
    h, w = grid.free.shape
    c0 = max(0, int(math.floor((centre[0] - window_m - grid.origin[0]) / res)))
    c1 = min(w, int(math.ceil((centre[0] + window_m - grid.origin[0]) / res)))
    r0 = max(0, int(math.floor((centre[1] - window_m - grid.origin[1]) / res)))
    r1 = min(h, int(math.ceil((centre[1] + window_m - grid.origin[1]) / res)))
    if c1 <= c0 or r1 <= r0:
        raise ValueError("the staircase is outside the planning grid")
    free = grid.free[r0:r1, c0:c1].copy()
    origin = (grid.origin[0] + c0 * res, grid.origin[1] + r0 * res)
    if masks:
        xs = origin[0] + (np.arange(free.shape[1]) + 0.5) * res
        ys = origin[1] + (np.arange(free.shape[0]) + 0.5) * res
        xx, yy = np.meshgrid(xs, ys)
        for poly in masks:
            free &= ~_point_in_polygon(xx, yy, np.asarray(poly, float))
    return FreeSpace(free, res, origin)


class PlanningGridFreeSpace:
    """The aligners' free space: `yaml_for_floor(floor)` names the planning
    yaml of a floor (None: the active map's), read once per file version."""

    def __init__(self, yaml_for_floor: Callable[[Optional[int]], Optional[str]], window_m: float = WINDOW_M) -> None:
        self._yaml_for_floor = yaml_for_floor
        self._window_m = window_m
        self._cache: Dict[str, Tuple[float, Grid]] = {}

    def grid(self, floor: Optional[int]) -> Grid:
        try:
            path = self._yaml_for_floor(floor)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"cannot find the planning grid: {exc}") from None
        if not path or not os.path.isfile(path):
            raise ValueError(f"no planning grid for floor {floor} ({path or 'none set'})")
        mtime = os.path.getmtime(path)
        cached = self._cache.get(path)
        if cached is None or cached[0] != mtime:
            cached = (mtime, read_planning_grid(path))
            self._cache[path] = cached
        return cached[1]

    def __call__(self, floor: Optional[int], centre: Tuple[float, float], masks: Sequence[Polygon]):
        try:
            return free_space_from_grid(self.grid(floor), centre, masks, self._window_m)
        except (OSError, ValueError, KeyError) as exc:
            return f"no planning grid to line up against: {exc}"


def planning_yaml_finder(nav_env_file: str = "") -> Callable[[Optional[int]], Optional[str]]:
    """main's yaml_for_floor: floor N of the map the console chose
    (nav_map_choice, floors.floor_paths), else NAV_PLANNING_YAML from the nav
    stack's env file (a single-floor device)."""
    def find(floor: Optional[int]) -> Optional[str]:
        try:
            import nav_map_choice
            from floors import floor_paths
            choice = nav_map_choice.read()
        except Exception:  # noqa: BLE001
            choice = None
        if choice is not None and floor is not None:
            _loc, planning = floor_paths(os.path.dirname(choice.map_yaml), floor)
            if os.path.isfile(planning):
                return planning
        try:
            from map_integrity import read_nav_env_with_choice
            env = read_nav_env_with_choice(nav_env_file)
        except Exception:  # noqa: BLE001
            return None
        path = env.get("NAV_PLANNING_YAML")
        return os.path.realpath(os.path.expanduser(path)) if path else None
    return find


# --- the loop -------------------------------------------------------------------------


@dataclass(frozen=True)
class AlignResult:
    iterations: int
    along_m: float
    lateral_m: float
    yaw_deg: float
    standoff_m: float
    source: str           # "map" or the detector's source ("lidar" ...)
    target: Pose          # the flight edge and the heading to face, in the pose frame
    seen_from: str = ""   # where the detection was taken: "start pose", "look pose", "line-up try N"; "" (map)

    def note(self, label: str) -> str:
        return (f"{label}: aligned in {self.iterations} plan{'s' if self.iterations != 1 else ''}, "
                f"{abs(self.lateral_m):.2f} m / {abs(self.yaw_deg):.1f} deg off, {self.standoff_m:.2f} m before "
                f"the edge, target from {self.source}" + (f" seen from the {self.seen_from}" if self.seen_from
                                                          else ""))


DetectFn = Callable[..., Awaitable[Optional[dict]]]


class StairsAligner:
    """One per walk. `link`: the nav link (its `detect_stairs`, if it has one).
    `free_space(floor, centre, masks)`: a stair_align.FreeSpace or why not."""

    def __init__(self, *, link: Any = None, free_space: Optional[Callable[..., Any]] = None,
                 lidar_height_m: float = LIDAR_STANDING_HEIGHT_M, max_iterations: int = MAX_ITERATIONS,
                 detect_timeout_s: float = DETECT_TIMEOUT_S, params: Any = None, in_thread: bool = True,
                 landing_grid: bool = True, look: bool = True) -> None:
        self._link = link
        self.look = look          # THE LOOK POSE (module docstring); False only in tests
        self._free_space = free_space
        # False (STAIRS_LANDING_GRID, the bridge's default since 2026-12-13):
        # a landing is the map's alone. The lower floor's planning grid cut
        # PICT's 1.75 m landing to 0.05 m and the climb was refused at the
        # foot; the operator's ruling: the landing's size must not stop it.
        self.landing_grid = landing_grid
        self._landing_grid_logged = False
        self.lidar_height_m = lidar_height_m
        self.max_iterations = max_iterations
        self.detect_timeout_s = detect_timeout_s
        self._params = params
        self._in_thread = in_thread
        self._detect_frame: Optional[Callable[[], Optional[Tuple[str, Optional[Pose]]]]] = None
        # The frame the last detection was asked in ("odom" while lost, else "map").
        self._last_detect_frame = "map"
        # How the "nothing confirmed" warning names the pose a line-up plans on.
        self._pose_words = "the localised pose"

    @property
    def can_detect(self) -> bool:
        return self._link is not None and callable(getattr(self._link, "detect_stairs", None))

    async def detect(self, prior: FlightPrior) -> Tuple[Optional[dict], Optional[str]]:
        """(a confirmed detection that agrees with `prior`, or None; why it
        disagrees, or None). An older relay or a failing call: (None, None)."""
        if not self.can_detect:
            return None, None
        frame = self._frame_for_detection(prior)
        if frame is False:
            return None, None
        self._last_detect_frame = frame.get("frame", "map")
        try:
            det = await self._link.detect_stairs(prior=prior.link_prior(), floor_z_m=-self.lidar_height_m,
                                                 direction=prior.direction, timeout_s=self.detect_timeout_s,
                                                 **frame)
        except Exception as exc:  # noqa: BLE001 -- no detection, the prior stands
            logger.warning("stairs alignment: detect_stairs failed (%s) -- the map's staircase alone", exc)
            return None, None
        if not isinstance(det, dict) or not det.get("confirmed"):
            return None, None
        offset = det.get("prior_offset")
        if isinstance(offset, dict) and offset.get("agrees") is False:
            return None, (f"{det.get('source', 'detector')} sees the flight {offset.get('along_m', 0):+.2f} m along, "
                          f"{offset.get('lateral_m', 0):+.2f} m across and {offset.get('heading_deg', 0):+.0f} deg off "
                          f"the map ({offset.get('reason') or 'outside tolerance'})")
        try:
            float(det["edge_mid_map"][0]), float(det["edge_mid_map"][1]), float(det["heading_map_rad"])
        except (KeyError, TypeError, ValueError, IndexError):
            return None, None
        return det, None

    def _frame_for_detection(self, prior: FlightPrior):
        """DETECTING WHILE LOST: the extra detect_stairs arguments ({} for the
        map frame), or False -- the prior cannot be placed, nothing is asked."""
        ask = self._detect_frame
        try:
            frame = ask() if callable(ask) else None
        except Exception:  # noqa: BLE001 -- no frame known: nothing placed, nothing asked
            logger.exception("stairs alignment: reading the detection frame failed")
            return False
        if frame is None:
            return {}
        name, here = frame
        if name != "odom":
            return {}
        if here is None or not all(math.isfinite(float(v)) for v in here):
            logger.warning("stairs alignment: %s: not localised on the map and no odometry pose to place the "
                           "flight by -- nothing asked of the detector", prior.label)
            return False
        logger.info("stairs alignment: %s: not localised on the map -- detecting in the odometry frame from "
                    "(%.2f, %.2f, %.0f deg)", prior.label, here[0], here[1], math.degrees(here[2]))
        return {"frame": "odom", "pose": [float(here[0]), float(here[1]), float(here[2])]}

    def _placed(self, prior: FlightPrior, det: Optional[dict], space: Any, far_side):
        """THE LANDING PLACED BY THE DETECTION: (space, far_side) carried from
        the prior's edge to the detected one when the detection was made in
        the odometry frame (the line-up plans on drifted odometry); else as
        they are."""
        if det is None or self._last_detect_frame != "odom" or space is None or isinstance(space, str):
            return space, far_side
        src = (prior.edge_xy[0], prior.edge_xy[1], prior.ascent_heading)
        dst = (float(det["edge_mid_map"][0]), float(det["edge_mid_map"][1]), float(det["heading_map_rad"]))
        moved = replaced_space(space, src, dst)
        if moved is space:
            return space, far_side
        if far_side is not None:
            x, y, h = carry((far_side[0][0], far_side[0][1], far_side[1]), src, dst)
            far_side = ((x, y), h)
        logger.warning("stairs alignment: %s: not localised -- the landing placed by the detected edge, %.2f m and "
                       "%.1f deg off where odometry put the map's", prior.label, math.hypot(dst[0] - src[0],
                                                                                           dst[1] - src[1]),
                       math.degrees(_wrap(dst[2] - src[2])))
        return moved, far_side

    def _target(self, prior: FlightPrior, det: Optional[dict]):
        from stair_align import StairTarget
        if det is None:
            return StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading), "map"
        ascent = float(det["heading_map_rad"])
        face = ascent if prior.direction == "up" else _wrap(ascent + math.pi)
        x, y = float(det["edge_mid_map"][0]), float(det["edge_mid_map"][1])
        return StairTarget(x, y, face), str(det.get("source") or "detector")

    async def _run(self, fn, *args):
        if self._in_thread:
            return await asyncio.to_thread(fn, *args)
        return fn(*args)

    async def plan_to_detect_point(self, prior: FlightPrior, *, space: Any, pose: Pose,
                                   distance_m: float = DETECT_DOWN_FROM_M, min_m: Optional[float] = None,
                                   max_m: Optional[float] = None) -> Optional[tuple]:
        """Primitives from `pose` to the centre line `distance_m` back from
        the flight's edge (going down: the top edge; the look pose going up:
        the first riser), facing the flight, through the free space (the
        planner's own moves): `distance_m` down to `min_m` (default
        max(0.6, distance_m - 0.6)), then up to `max_m` (default distance_m);
        None when there is no room or no plan -- the caller then detects from
        where it stands."""
        try:
            from stair_align import AlignmentPlan, AlignParams, StairTarget, plan_alignment, simplify
        except ImportError:
            return None
        if space is None or isinstance(space, str):
            return None
        target = StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading)
        params = AlignParams(standoff_m=distance_m,
                             min_standoff_m=max(0.6, distance_m - 0.6) if min_m is None else min_m,
                             max_standoff_m=distance_m if max_m is None else max_m, lattice_expansions=4000)
        res = await self._run(lambda: plan_alignment(pose, target, space, params=params))
        if not isinstance(res, AlignmentPlan):
            return None
        return simplify(res.primitives)

    async def detect_drop_edge(self, prior: FlightPrior) -> Tuple[Optional[dict], str]:
        """Going down when the descent's anchor is ASSUMED (no usable
        placement): the detector's confirmed drop edge near `prior` (carried
        through the assumed anchor), judged by drop_edge_problem -- the gap
        along the flight is what is being measured, so the detector's own
        along tolerance does not apply. (detection, "") or (None, why not)."""
        if not self.can_detect:
            return None, "this nav relay has no stairs detector"
        try:
            det = await self._link.detect_stairs(prior=prior.link_prior(), floor_z_m=-self.lidar_height_m,
                                                 direction=prior.direction, timeout_s=self.detect_timeout_s)
        except Exception as exc:  # noqa: BLE001
            return None, f"detect_stairs failed ({exc})"
        if not isinstance(det, dict) or not det.get("confirmed"):
            return None, "the detector confirmed no drop edge"
        try:
            why = drop_edge_problem(prior, det)
        except (KeyError, TypeError, ValueError, IndexError):
            return None, "the detection is malformed"
        if why is not None:
            return None, f"the detector's drop edge does not match the map's flight: {why}"
        return det, ""

    def look_goal_m(self, prior: FlightPrior, space: Any) -> Optional[float]:
        """Going up, with a detector and the look pose on: how far before
        the edge a goal placed before the line-up (the walkers' align goal)
        goes so the robot arrives at the look pose (module docstring, THE
        ALIGN GOAL AT THE LOOK DISTANCE): LOOK_FROM_M, then down to
        LOOK_MIN_M, then up to LOOK_MAX_M, the first whose pose fits `space`
        (its straight in preferred clear). None: no look (down, no detector,
        off), no space or planner, or none fits -- the caller then uses
        entry_standoff."""
        if not (self.look and self.can_detect and prior.direction == "up"):
            return None
        if space is None or isinstance(space, str):
            return None
        try:
            from stair_align import AlignParams, Approach, StairTarget, first_fitting_standoff
        except ImportError:
            return None
        base = self._params or AlignParams()
        params = dataclasses.replace(base, standoff_m=LOOK_FROM_M, min_standoff_m=LOOK_MIN_M,
                                     max_standoff_m=LOOK_MAX_M)
        target = StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading)
        return first_fitting_standoff(target, space, params=params,
                                      approach=Approach.for_flight(prior.width_m, required=False))

    def entry_standoff(self, prior: FlightPrior, space: Any) -> Optional[float]:
        """The standoff an entry line-up with `prior` in `space` aims for
        first (the goal fits and its straight in is clear), or None (no
        space, no planner, or none fits: the line-up itself says why). For
        a goal placed before the line-up runs (nav2's align goal)."""
        if space is None or isinstance(space, str):
            return None
        try:
            from stair_align import AlignParams, Approach, StairTarget, first_fitting_standoff
        except ImportError:
            return None
        target = StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading)
        return first_fitting_standoff(target, space, params=self._params or AlignParams(),
                                      approach=Approach.for_flight(prior.width_m, required=prior.direction != "up"))

    def entry_space(self, floor: Optional[int], prior: FlightPrior, masks: Sequence[Polygon]):
        """Free space at the foot (or the top) of a staircase: that floor's
        planning grid with the flights masked, or why there is none."""
        if self._free_space is None:
            return "no planning grid wired to line up against"
        # The window's centre sits WINDOW_BACK_M back from the edge, facing
        # the flight: the line-up and the walk back to see a drop
        # (DETECT_DOWN_FROM_M, plus the body) happen behind the edge, and
        # beyond it is the flight, masked anyway.
        h = prior.face_heading
        centre = (prior.edge_xy[0] - WINDOW_BACK_M * math.cos(h), prior.edge_xy[1] - WINDOW_BACK_M * math.sin(h))
        try:
            return self._free_space(floor, centre, masks)
        except ImportError as exc:
            return f"the alignment planner cannot load ({exc})"

    def landing_space(self, plan, seg_index: int):
        """The landing at `seg_index` (landing_space): the map's polygons cut
        by the LOWER floor's planning grid (the plan's geometry frame). No
        grid: the polygons alone, logged -- the map's depth is then trusted.
        A straight landing is widened to its measured width where that grid
        is free (STRAIGHT LANDINGS), with STAIRS_LANDING_GRID off too: off,
        the grid never cuts the flights' band, it only bounds the widening."""
        floor = plan.start_floor if plan.direction == "up" else plan.end_floor
        polys = landing_polygons(plan, seg_index)
        if not self.landing_grid and not self._landing_grid_logged:
            logger.warning("stairs alignment: landings are the map's alone (STAIRS_LANDING_GRID off) -- the "
                           "planning grid does not cut them")
            self._landing_grid_logged = True
        room = None
        wants_room = polys and landing_wide_polygon(plan, seg_index) is not None
        if self._free_space is not None and polys and (self.landing_grid or wants_room):
            pts = [p for poly in polys for p in poly]
            centre = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
            try:
                got = self._free_space(floor, centre, [])
            except ImportError as exc:
                return f"the alignment planner cannot load ({exc})"
            if isinstance(got, str):
                logger.warning("stairs alignment: landing %d not checked against a planning grid (%s) -- %s",
                               seg_index + 1, got, "the map's landing depth is trusted" if self.landing_grid
                               else "a straight landing stays the flights' width")
            else:
                room = got
        return landing_space(plan, seg_index, room if self.landing_grid else None, room if wants_room else None)

    async def align(self, prior: FlightPrior, *, space: Any, pose: Callable[[], Optional[Pose]],
                    execute: Callable[[tuple], Awaitable[None]], detect: bool = True,
                    should_stop: Callable[[], Optional[str]] = lambda: None,
                    entry: bool = False,
                    far_side: Optional[Tuple[Tuple[float, float], float]] = None,
                    detect_frame: Optional[Callable[[], Optional[Tuple[str, Optional[Pose]]]]] = None
                    ) -> AlignResult:
        """Line up with `prior` in `space` (a stair_align.FreeSpace, or a
        string: why there is none -- refused). Module docstring. `entry`: the
        foot (up) or the top (down) of the staircase, where the straight walk
        from the standoff to the edge is checked too (stair_align THE
        APPROACH); a landing's is not. `far_side`: a landing's
        (landing_far_side), for a turn blocked there. `detect_frame`:
        DETECTING WHILE LOST. Raises AlignmentRefused; a stop
        (`should_stop()` says why) raises AlignmentStopped."""
        self._detect_frame = detect_frame
        try:
            frame = detect_frame() if callable(detect_frame) else None
        except Exception:  # noqa: BLE001 -- only for the log's wording
            frame = None
        self._pose_words = ("the odometry pose it plans on (not localised on the map)"
                            if frame is not None and frame[0] == "odom" else "the localised pose")
        try:
            return await self._align(prior, space=space, pose=pose, execute=execute, detect=detect,
                                     should_stop=should_stop, entry=entry, far_side=far_side)
        finally:
            self._detect_frame = None

    async def _align(self, prior: FlightPrior, *, space: Any, pose: Callable[[], Optional[Pose]],
                     execute: Callable[[tuple], Awaitable[None]], detect: bool,
                     should_stop: Callable[[], Optional[str]], entry: bool,
                     far_side: Optional[Tuple[Tuple[float, float], float]]) -> AlignResult:
        try:
            from stair_align import AlignmentLoop, AlignParams, Approach, simplify
        except ImportError as exc:  # numpy missing on the device
            raise AlignmentRefused(f"the alignment planner cannot load ({exc})") from None
        if space is None or isinstance(space, str):
            raise AlignmentRefused(space or "no free space to line up in")
        det, disagree = (await self.detect(prior)) if detect else (None, None)
        if disagree is not None:
            raise AlignmentRefused(f"the detector disagrees with the map: {disagree}")
        space, far_side = self._placed(prior, det, space, far_side)
        seen_from = "start pose" if det is not None else ""
        kept = False      # the target came from the look pose (or look range): kept to the end
        looking = detect and self.look and self.can_detect and prior.direction == "up"
        if looking and det is not None:
            here = pose()
            dist = (math.hypot(here[0] - prior.edge_xy[0], here[1] - prior.edge_xy[1]) if here is not None
                    else None)
            if dist is not None and LOOK_IF_CLOSER_M <= dist <= LOOK_KEEP_MAX_M:
                # Confirmed on arrival at the look distance (the align goal's,
                # THE ALIGN GOAL AT THE LOOK DISTANCE): that is the look.
                kept = True
                logger.info("stairs alignment: %s: confirmed %.2f m from the edge, at the look distance -- this "
                            "target is kept", prior.label, dist)
        if looking:
            look = await self._look(prior, space, pose, execute, should_stop, det)
            if look is not None:
                det, seen_from, kept = look, "look pose", True
                space, far_side = self._placed(prior, det, space, far_side)
        if detect and det is None:
            logger.warning("stairs alignment: %s: nothing confirmed by the detector (%s) -- lining up on the map's "
                           "staircase from %s%s", prior.label,
                           "no detector on this relay" if not self.can_detect else "unavailable or not seen",
                           self._pose_words, _down_view_note(prior, pose()))
        # CLOSE ENOUGH ONLY WHEN SEEN (stair_align): a detector saw the flight
        # for the coming check -- the look pose's kept target counts.
        seen = det is not None or kept
        target, source = self._target(prior, det)
        if det is not None:
            logger.warning("stairs alignment: %s: target from %s, seen from the %s (edge %.2f, %.2f)", prior.label,
                           source, seen_from, target.x, target.y)
        params = self._params or AlignParams()
        tol = flight_lateral_tol_m(prior.width_m, params.lateral_tol_m)
        preferred = params.lateral_tol_m if tol > params.lateral_tol_m else None
        if tol != params.lateral_tol_m:
            params = dataclasses.replace(params, lateral_tol_m=tol)
            logger.info("stairs alignment: %s: lateral tolerance %.2f m for a %.2f m wide flight", prior.label, tol,
                        prior.width_m)
        loop = AlignmentLoop(space, params=params, max_iterations=self.max_iterations,
                             approach=Approach.for_flight(prior.width_m, required=prior.direction != "up") if entry
                             else None,
                             preferred_lateral_tol_m=preferred)
        failed: Optional[str] = None
        blocked_turn = 0.0    # the sign of the turn the last try was blocked on, if one was
        while True:
            why = should_stop()
            if why:
                raise AlignmentStopped(why)
            here = pose()
            if here is None:
                raise AlignmentRefused("no live pose to line up from")
            decision = await self._run(loop.update, here, target, space, seen)
            if decision.status == "done":
                result = AlignResult(decision.iteration, decision.along_m, decision.lateral_m, decision.yaw_deg,
                                     loop.standoff or 0.0, source, (target.x, target.y, target.heading_rad),
                                     seen_from)
                logger.warning("stairs alignment: %s", result.note(prior.label))
                return result
            if decision.status == "refuse":
                ref = decision.refusal
                last = f" (the last move ended short: {failed})" if failed else ""
                raise AlignmentRefused((f"{prior.label}: {ref.reason}: {ref.detail}" if ref is not None
                                        else f"{prior.label}: refused") + last)
            prims = simplify(decision.plan.primitives)
            first = getattr(prims[0], "delta_rad", None) if prims else None
            if blocked_turn and first is not None and first * blocked_turn > 0:
                # A re-plan that opens by turning the way the last turn was
                # blocked presses the same wall again (2026-12-14: three tries
                # into PICT's glass, ~6 s pressed). Refused standing instead.
                raise AlignmentRefused(f"{prior.label}: blocked: the turn {'left' if blocked_turn > 0 else 'right'} "
                                       f"met something, and the only plan turns that way again ({failed})")
            blocked_turn = 0.0
            logger.info("stairs alignment: %s try %d (%s): %s", prior.label, decision.iteration, decision.plan.kind,
                        ", ".join(_describe(p) for p in prims))
            try:
                await execute(prims)
                failed = None
            except LineUpMoveFailed as short:
                # BLOCKED (2026-12-13, PICT): the drive stopped where the
                # robot got to, on level ground. Re-plan from there (the loop's
                # tries bound it), with what stopped it taken as a wall.
                failed = str(short)
                move = getattr(short, "move", None)
                if move == "turn" and isinstance(short, LineUpBlocked):
                    blocked_turn = math.copysign(1.0, getattr(short, "turn_sign", 0.0) or 0.0) \
                        if getattr(short, "turn_sign", 0.0) else 0.0
                at = pose()
                if at is not None and move is not None:
                    space = blocked_space(space, at, move, getattr(short, "turn_sign", 0.0), far_side)
                logger.warning("stairs alignment: %s try %d ended short (%s) -- re-planning from where the robot "
                               "stands", prior.label, decision.iteration, short)
            if detect and not kept:
                # A KEPT target is not detected again (2026-12-22): it stands
                # whatever a nearer look says (THE LOOK POSE), so the answer
                # was only ever logged -- and from the standoff, inside the
                # lidar's blind patch, there was usually none: each try stood
                # for the whole detect timeout (2026-12-13: 4-5 s a try).
                # What goes with it: the "detector disagrees with the map"
                # refusal after a move. A kept target passed that check where
                # it was confirmed, at the look distance.
                det, disagree = await self.detect(prior)
                if disagree is not None:
                    raise AlignmentRefused(f"the detector disagrees with the map: {disagree}")
                if det is not None:
                    target, source = self._target(prior, det)
                    seen_from = f"line-up try {decision.iteration}"
                    space, far_side = self._placed(prior, det, space, far_side)
                seen = det is not None or kept

    async def _look(self, prior: FlightPrior, space: Any, pose: Callable[[], Optional[Pose]],
                    execute: Callable[[tuple], Awaitable[None]], should_stop: Callable[[], Optional[str]],
                    det: Optional[dict]) -> Optional[dict]:
        """THE LOOK POSE: go there and detect when nothing was confirmed at
        the start or the start is too close to see, and return what was
        confirmed there (agreeing with the map), or None -- best effort,
        never a refusal, except a detection there that disagrees with the
        map (refused, as anywhere). A stop raises AlignmentStopped."""
        here = pose()
        if here is None:
            return None
        dist = math.hypot(here[0] - prior.edge_xy[0], here[1] - prior.edge_xy[1])
        if det is not None and dist >= LOOK_IF_CLOSER_M:
            return None
        why = "nothing confirmed here" if det is None else f"{dist:.2f} m from the edge is too close to see it"
        plan = await self.plan_to_detect_point(prior, space=space, pose=here, distance_m=LOOK_FROM_M,
                                               min_m=LOOK_MIN_M, max_m=LOOK_MAX_M)
        if not plan:
            logger.warning("stairs alignment: %s: %s, and no room for a look pose %.1f-%.1f m before the edge (or no "
                           "plan to one) -- carrying on from here", prior.label, why, LOOK_MIN_M, LOOK_MAX_M)
            return None
        logger.warning("stairs alignment: %s: %s -- to the look pose first: %s", prior.label, why,
                       ", ".join(_describe(p) for p in plan))
        stop = should_stop()
        if stop:
            raise AlignmentStopped(stop)
        try:
            await execute(plan)
        except AlignmentStopped:
            raise
        except (AlignmentRefused, RuntimeError) as exc:
            logger.warning("stairs alignment: %s: the move to the look pose failed (%s) -- carrying on from where "
                           "the robot is", prior.label, exc)
            return None
        seen, disagree = await self.detect(prior)
        if disagree is not None:
            raise AlignmentRefused(f"the detector disagrees with the map: {disagree}")
        if seen is None:
            logger.warning("stairs alignment: %s: nothing confirmed from the look pose either -- %s", prior.label,
                           "the start's detection stands" if det is not None else "the map's staircase")
        return seen


# LINE-UP WIDTH (2026-12-13, PICT 2F-3F flight 2): from the landing, with
# nothing seen by the detector, three tries ended 0.18 m off the centre line
# against the fixed 0.08 m and the climb was refused -- on a 1.25 m flight
# where the 0.37 m body still had 0.26 m each side, and the flight's own
# steering pulls it back past 0.15 m. The tolerance is the flight's spare
# width each side less WIDTH_MARGIN_M, never under the base, never over
# LATERAL_TOL_MAX_M.
WIDTH_MARGIN_M = 0.20
LATERAL_TOL_MAX_M = 0.25


def flight_lateral_tol_m(width_m: Optional[float], base_m: float) -> float:
    """How far off a flight's centre line a line-up may end (LINE-UP WIDTH)."""
    if width_m is None or not math.isfinite(width_m) or width_m <= 0.0:
        return base_m
    from stair_align import BODY_WIDTH_M
    spare = (width_m - BODY_WIDTH_M) / 2 - WIDTH_MARGIN_M
    return max(base_m, min(LATERAL_TOL_MAX_M, spare))


# SEEING A DOWN FLIGHT (2026-12-14 18:31-18:32, PICT 3F -> 2F: 0 frames of
# 6, 7 and 7). The lidar (tilted 20 deg nose-down) first sees the floor
# ~1.3 m ahead of base_link and sees no floor behind or beside the robot at
# all, so a drop edge is found only facing it from about this far back
# (stair_detector.detect_drop_edge; tests/test_stair_detector.py). Nearer, or
# off the nose, "not seen" is the sensor, not the staircase.
DOWN_SEEN_FROM_M = 1.4
DOWN_SEEN_WITHIN_DEG = 45.0


def _down_view_note(prior: "FlightPrior", here: Optional[Pose]) -> str:
    """For a down flight, why the lidar could not have seen its edge from
    `here` (SEEING A DOWN FLIGHT), or ""."""
    if prior.direction != "down" or here is None:
        return ""
    dx, dy = prior.edge_xy[0] - here[0], prior.edge_xy[1] - here[1]
    dist = math.hypot(dx, dy)
    off = abs(math.degrees(_wrap(math.atan2(dy, dx) - here[2]))) if dist > 1e-6 else 0.0
    if dist >= DOWN_SEEN_FROM_M and off <= DOWN_SEEN_WITHIN_DEG:
        return ""
    return (f" (the lidar sees a drop edge only facing it from {DOWN_SEEN_FROM_M:.1f} m or more; this one is "
            f"{dist:.2f} m away, {off:.0f} deg off the nose)")


def landing_room_m(space: Any, prior: "FlightPrior", reach_m: float = 3.0) -> Optional[float]:
    """How much free floor `space` has behind `prior`'s edge on its centre
    line, over the body's band: where a line-up's standoff must fit. None:
    no space."""
    if space is None or isinstance(space, str):
        return None
    import numpy as np
    from stair_align import BODY_WIDTH_M
    h = prior.face_heading
    ux, uy = math.cos(h), math.sin(h)
    band = np.linspace(-(BODY_WIDTH_M / 2 + 0.02), BODY_WIDTH_M / 2 + 0.02, 9)
    step = float(space.resolution) / 2
    # From just behind the edge: the flight's mask (and its rasterised cell)
    # reaches the edge line itself.
    d = room = 2 * float(space.resolution)
    while d < reach_m:
        pts = np.array([(prior.edge_xy[0] - d * ux - a * uy, prior.edge_xy[1] - d * uy + a * ux) for a in band])
        if not bool(np.asarray(space.free(pts)).all()):
            break
        room = d
        d += step
    return room


def scan_ahead_m(sample: Any, band_m: float = 0.37 / 2 + 0.05) -> Optional[float]:
    """The nearest return of a local scan straight ahead of the body's nose
    (body frame, from the scan's own `base`), or None: nothing ahead."""
    try:
        base = tuple(sample.base)
        pts = [carry((px, py, 0.0), base, (0.0, 0.0, 0.0))[:2] for px, py in sample.points]
    except (AttributeError, TypeError, ValueError):
        return None
    ahead = [x - HALF_LENGTH_M for x, y in pts if x > HALF_LENGTH_M - 0.05 and abs(y) <= band_m]
    return min(ahead) if ahead else None


class AlignmentStopped(Exception):
    """A stop request while lining up (on level ground)."""


def _describe(p) -> str:
    d = getattr(p, "delta_rad", None)
    if d is not None:
        return f"turn {math.degrees(d):+.0f} deg"
    return f"{'forward' if p.distance_m >= 0 else 'back'} {abs(p.distance_m):.2f} m"


def primitives_to(start: Pose, goal: Pose, free_space=None) -> Optional[tuple]:
    """Turn to face `goal`, walk straight to it, turn to its heading: the
    controller's way to a level goal Nav2 could not reach. Each sweep is
    checked against `free_space` when given. None: it does not fit."""
    from stair_align import Footprint, Straight, TurnInPlace, _Checker

    chk = _Checker(free_space, Footprint()) if free_space is not None else None
    x, y, t = start
    prims = []
    dist = math.hypot(goal[0] - x, goal[1] - y)
    if dist > 0.05:
        face = math.atan2(goal[1] - y, goal[0] - x)
        d = _wrap(face - t)
        if chk is not None and not chk.turn_free(x, y, t, d):
            return None
        if abs(d) > 1e-3:
            prims.append(TurnInPlace(d, face))
        t = face
        if chk is not None and not chk.straight_free(x, y, t, dist):
            return None
        prims.append(Straight(dist))
        x, y = goal[0], goal[1]
    d = _wrap(goal[2] - t)
    if chk is not None and not chk.turn_free(x, y, t, d):
        return None
    if abs(d) > 1e-3:
        prims.append(TurnInPlace(d, goal[2]))
    return tuple(prims)


__all__ = ["FRONT_CLEAR_M", "HIND_CLEAR_M", "LEVEL_AT_M", "WALK_ON_MARGIN_M", "WalkOn", "landing_walk_on",
           "CutSpace", "LineUpBlocked", "LineUpMoveFailed", "blocked_space", "body_extent", "landing_depth_cut",
           "landing_far_side", "LOCAL_SCAN_MAX_AGE_S", "LOCAL_SCAN_WAIT_S", "live_scan_space",
           "PlacedLanding", "ScanCut", "landing_wide_polygon", "replaced_space",
           "local_scan_in_frame", "DOWN_SEEN_FROM_M", "landing_room_m", "scan_ahead_m",
           "turning_landing", "walk_on_problem", "walk_on_windows",
           "AlignResult", "AlignmentRefused", "AlignmentStopped", "FlightPrior", "PlanningGridFreeSpace",
           "StairsAligner", "carry", "carry_polygon", "carry_prior", "flight_mask", "flight_prior",
           "free_space_from_grid", "planning_yaml_finder", "primitives_to", "read_planning_grid"]
