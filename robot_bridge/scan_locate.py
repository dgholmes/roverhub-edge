"""Where the lidar says the robot is: /scan matched against the localisation map.

WHY THIS EXISTS
---------------
"Set position" is dragged by eye on a mostly blank floorplan. On 2026-11-11
(rover-jetson, PICT office survey 2) one placement left AMCL 1.8 m and 75 deg
from the truth, and AMCL went on reporting itself localised: its particles
were all around the wrong pose, so its covariance was small and confident.
Nothing downstream can tell. No-go zones are enforced in the map frame, so a
walk that starts from a wrong pose walks through them.

The lidar can tell. A brute-force match of one /scan against the localisation
map found the true pose decisively in every case recorded that day: 62-89 %
of scan points within 0.10 m of an occupied cell at the true pose, against
13-44 % at AMCL's wrong poses, and the best pose scored 1.16-1.42x the best
rival anywhere else. That match is what this module does, cheaply enough to
run before every walk.

WHAT IT DOES
------------
Pure functions over numpy, no ROS: the relay child (nav_relay_process.py)
feeds it the /scans taken since the robot stopped and /map, and acts on the
answer; the tests feed it the recorded office scans
(tests/fixtures/office_survey2_*).

  * `build_locate_map` turns the occupied cells into a distance field, capped
    at DIST_CAP_M, once per map.
  * `score_pose` scores one pose: `fit` is the share of scan points within
    FIT_TOL_M of an occupied cell, `score` the mean of exp(-d^2 / 2 sigma^2)
    with sigma = SCORE_SIGMA_M. `fit` is the number a person can reason about
    ("85 % of what the lidar sees is a wall on the map"); `score` is smooth,
    so it is what the search climbs and what rivals are compared on.
  * `locate_wide` searches +-WIDE_RADIUS_M around a hint at every heading,
    coarse to fine. For "Set position", where the hint is a person's drag.
  * `locate_near` searches +-NEAR_RADIUS_M and +-NEAR_YAW_DEG around AMCL's
    own pose. The pre-walk check uses it to judge AMCL's pose, never to move
    it: its rivals are all local, so it cannot tell a wrong pose from a right
    one (decide_check says how that was found).
  * `decide_placement` and `decide_check` turn those into what the relay does.
  * `combine_scans` merges the scans taken while the robot stood still into
    one point set, one point per MERGE_CELL_M cell (COMBINING SCANS below).

COMBINING SCANS (2026-11-11)
----------------------------
One scan is sometimes not enough evidence. On rover-jetson, lying still at
one spot in the PICT office, a scan at ~20:50 matched clearly (85 % of points
on a wall at the best pose, rivals far behind); a scan from the same spot at
~21:07 gave 57 % at the same pose with rivals at 56, 55 and 53 % -- refused as
"ambiguous", so the idle re-check left a 1.8 m error alone. The structure
slice is sparse there, and glass and people make returns come and go: each
360-bin scan catches a different few of the things that tell the spot from
its neighbours. Fewer points also make the rivals noisier: a rival is the
best of thousands of poses, and that best rises as the evidence thins. On the
recorded creep scan with 40 % of points dropped at random (12 seeds), single
scans' rival ratio spread 1.09-1.33 and one was refused; the union of five
such scans spread 1.14-1.24 and none was. At 60 % dropped: singles 1.04-1.37,
two refused; unions 1.17-1.25, none.

So the relay hands the matcher every scan from the current still spell,
combined (nav_relay_process.py says which scans, and when it falls back to
one). The rules here are unchanged, and that is the decision, measured:

  * The combined set is gridded: one point per MERGE_CELL_M cell, the map's
    own resolution, at the centroid of the points in it. Two points in one
    cell read the same distance-field cells, so they are one piece of
    evidence. Without the grid, a wall seen in all of ten scans counts ten
    times while the one corner seen once counts once: on the two-room
    flicker case (tests), where no scan alone reaches a rival ratio of
    1.07, eight scans concatenated raw were refused at 1.05 and the same
    scans gridded accepted at 1.22-1.24 (four seeds).
  * A single scan is gridded too, so combining N copies of one scan IS that
    scan, and every number below means one thing whichever path made the
    set. On the recorded office scans gridding moved fit by -0.006 to +0.018
    and the rival ratio by -0.04 to +0.02; all three still pass.
  * MIN_FIT and MIN_RIVAL_RATIO are shares and ratios, so they carry over:
    ten noisy (1.5 cm), 40 %-dropped copies of each office scan, combined,
    fit 0.70-0.92 against 0.68-0.92 for the raw scans alone, and rival
    ratios 1.22-1.36 against 1.22-1.40.
  * MIN_SCAN_POINTS now counts distinct 5 cm cells of surface -- "enough
    evidence" more honestly than bins did: 60 bins on half a metre of wall
    a step away are a dozen cells, and a dozen cells locate nothing. The
    office scans hold 213-228 cells (226-272 bins), so 60 is still under a
    third of a normal scan.
  * MERGE_MAX_POINTS caps the set so the refinement's cost stays bounded:
    the coarse pass already scores at most COARSE_MAX_POINTS; refinement
    scores all of them.

EVERY POSE HERE IS THE SCAN FRAME'S, NOT BASE_LINK'S (2026-11-13)
-----------------------------------------------------------------
The scan's points are in the lidar's level frame (livox_level), x forward,
y left, origin at the lidar. So every pose this module is handed or answers
-- a hint, a believed pose, a match, a climb's peak, a walk check's best fit
-- is the pose of THAT frame in the map, and the thresholds (OK_DIST_M,
CLIMB_MAX_M, ...) are measured there. It is not base_link's: livox_level
shares base_link's yaw, but sits 0.234 m ahead of and 0.015 m left of it
(nav.launch.py's base_link -> livox_level, measured 2026-11-13). The caller
converts at its edge with lidar_mount.py: scan pose = base pose . mount,
base pose = scan pose . mount^-1, the mount read from TF. The relay does
(nav_relay_process.py, THE LIDAR'S MOUNT).

This module said the opposite until 2026-11-13: "a pose of base_link in the
map is a pose of the scan, with no correction", on the evidence that
odometry's step direction and the lidar frame's agreed to 1 deg over a
straight 4.5 m drive. A straight drive cannot see a forward offset; it shows
only in rotation, as the chord 2 d sin(theta/2) the lidar sweeps round
base_link in an on-the-spot turn -- up to ~0.4 m, which is what stopped
walks after turns.

Numpy only, and only what numpy 1.21 has: the relay runs on the Jetson's ROS 2
Python (Humble, numpy 1.21), and scipy is not there. Nothing in the bridge
process imports this module.
"""
import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

Pose = Tuple[float, float, float]  # (x m, y m, yaw rad) in the map frame

# --- scoring ---------------------------------------------------------------------

# A scan point counts as "on the map" within this of an occupied cell. Two
# cells of the 0.05 m map: the structure slice is drawn from a cloud with a few
# centimetres of noise, and AMCL's own sigma_hit is 0.1 (nav2_quad.yaml).
FIT_TOL_M = 0.10
# The width of the smooth score. Same 0.10 m, for the same reason.
SCORE_SIGMA_M = 0.10
# Distances beyond this all score as misses, so the field stops here. At
# SCORE_SIGMA_M a point 0.5 m off scores exp(-12.5), nothing.
DIST_CAP_M = 0.5
# An OccupancyGrid cell at or above this is occupied: map_server's
# occupied_thresh of 0.65, which writes 100 for occupied, 0 free, -1 unknown.
OCCUPIED_MIN = 65
# Fewer points than this is not a scan to judge a pose by. The office scans
# held 226-272 of 360 bins; a lidar that sees under a sixth of that is
# blocked, starting up, or looking at open space. The relay's sets are
# gridded (combine_scans), so there it counts 5 cm cells: 213-228 of them
# in the office scans.
MIN_SCAN_POINTS = 60

# --- accepting a match -----------------------------------------------------------

# A pose is accepted only if at least half the scan lands on the map. The
# true poses measured 0.62-0.89; AMCL's wrong ones 0.13-0.44.
MIN_FIT = 0.50
# ...and only if it beats every rival by this much. The true pose scored
# 1.16-1.42x the best rival on 2026-11-11; 1.12 keeps a margin under the
# weakest of those, and a symmetric corridor (a rival at ~1.0x) is refused.
MIN_RIVAL_RATIO = 1.12
# A rival is a pose this far from the best, in position or heading: anything
# nearer is the same answer, a little off.
RIVAL_DIST_M = 0.6
RIVAL_YAW_DEG = 20.0

# --- the searches ----------------------------------------------------------------

# Set position: the drag can be metres and any angle off (1.8 m and 75 deg
# measured), so every heading within 3 m.
WIDE_RADIUS_M = 3.0
WIDE_STEP_M = 0.15
WIDE_STEP_DEG = 6.0
# The pre-walk check's look at AMCL's own pose, for the scenes the wide search
# cannot settle. Odometry creeps ~4 cm/min while the robot lies still, so
# +-0.6 m covers a quarter of an hour of creep.
NEAR_RADIUS_M = 0.6
NEAR_YAW_DEG = 25.0
NEAR_STEP_M = 0.05
NEAR_STEP_DEG = 2.0
# Where the refinement ends: a quarter cell, half a degree.
FINE_STEP_M = 0.0125
FINE_STEP_DEG = 0.5
# The coarse grid scores with a wider sigma, so a true pose that falls between
# two grid points still stands out: at the wide grid's worst case (half a
# step, 3 deg, at 5 m range) a wall point is 0.27 m off.
COARSE_SIGMA_M = 0.25
# The coarse pass scores at most this many points (evenly spaced along the
# scan); refinement scores all of them.
COARSE_MAX_POINTS = 180
# How many distinct coarse peaks are refined. The best of them is the answer
# and the rest are its rivals.
REFINE_CANDIDATES = 8

# --- what the relay does with the answer -----------------------------------------

# The pre-walk check leaves AMCL's pose alone when the scan's clear answer is
# this close to it: AMCL's own estimate is as fine as this search, and
# reseeding over a few centimetres would only shake it. The lying creep
# (0.2 m measured) is outside it, and is corrected.
OK_DIST_M = 0.15
OK_YAW_DEG = 5.0

# When the wide search is ambiguous but AMCL's pose fits, the check still
# climbs from that pose to the nearest local peak and moves AMCL there if the
# peak is beyond OK_DIST_M / OK_YAW_DEG and scores at least this much better.
# On 2026-11-12 an ambiguous check between desks left AMCL 0.27 m off its own
# peak; in an aisle barely wider than the robot plus its margin, the planner
# then saw the robot inside an obstacle and refused every path. Climbing, not
# jumping to the near search's best, keeps a corridor from sliding the robot
# along it: no step along the corridor improves the fit, so none is taken.
CLIMB_MIN_GAIN = 1.05
CLIMB_START_M = 0.10
CLIMB_START_DEG = 2.0
CLIMB_END_M = 0.0125
CLIMB_END_DEG = 0.5
CLIMB_MAX_STEPS = 400
# The climb never leaves this neighbourhood of where it started. It refines
# AMCL's own answer; it is not a search. Unbounded, it walked 2.96 m along a
# slowly rising score on rover-jetson (2026-11-12) and put the robot in the
# wrong place. The creep it is for is a few tenths of a metre (0.27 m).
CLIMB_MAX_M = 0.4
CLIMB_MAX_DEG = 12.0

# --- combining scans (COMBINING SCANS in the module doc) ---------------------------

# Two scans are combined only if the scan frame stood within this of the
# newest scan's pose (odometry, between their stamps). The robot is still,
# so they should coincide; 5 cm and 2 deg are where they visibly would not:
# 2 deg is 17 cm of smear at 5 m, beyond FIT_TOL_M.
MERGE_MAX_DIST_M = 0.05
MERGE_MAX_YAW_DEG = 2.0
# One point per cell of this: the localisation map's own 0.05 m.
MERGE_CELL_M = 0.05
# The most points a combined set keeps. Ten office scans gridded hold
# ~380-410; the cap is for a big open space seen many times. At the cap the
# wide search over the office map takes ~2x one scan's.
MERGE_MAX_POINTS = 1500


@dataclass(frozen=True)
class LocateMap:
    """The localisation map, ready to score against. Built once per map."""

    resolution: float
    origin_x: float
    origin_y: float
    width: int   # cells, without the padding
    height: int
    # Padded by one cell of "miss" on every side, so an index clipped into
    # range lands on a miss: points outside the grid count as misses.
    # Flattened row-major, row 0 = lowest y (as nav_msgs/OccupancyGrid).
    dist_m: np.ndarray       # float32, capped at DIST_CAP_M
    fit_table: np.ndarray    # float32, 1.0 within FIT_TOL_M
    score_table: np.ndarray  # float32, exp(-d^2 / 2 SCORE_SIGMA_M^2)
    coarse_table: np.ndarray  # float32, the same at COARSE_SIGMA_M


@dataclass(frozen=True)
class LocateResult:
    """One search's answer. `reason` is None when accepted, else "no_scan",
    "no_map", "poor_fit" or "ambiguous". The pose is the best found (None
    when no search ran), with its fit and score; `rival_score` is the best
    score more than RIVAL_DIST_M or RIVAL_YAW_DEG away (0.0 if none)."""

    accepted: bool
    reason: Optional[str]
    pose: Optional[Pose]
    fit: Optional[float]
    score: Optional[float]
    rival_score: float = 0.0

    @property
    def rival_ratio(self) -> float:
        if not self.score:
            return 0.0
        return math.inf if self.rival_score <= 0.0 else self.score / self.rival_score


@dataclass(frozen=True)
class Placement:
    """Set position's answer: the pose to publish. `matched` means the scan
    found it; otherwise it is the operator's, and `reason` says why."""

    matched: bool
    reason: Optional[str]
    pose: Pose
    fit: Optional[float]  # at `pose`; None without a scan or a map


@dataclass(frozen=True)
class Check:
    """The pre-walk check's answer. `outcome` is "ok" (leave the pose),
    "reseeded" (publish `pose`), "lost" (nothing fits) or "unavailable" (no
    map or scan to judge by; `reason` says which)."""

    outcome: str
    reason: Optional[str]
    pose: Pose            # the pose the robot should now be believed at
    fit: Optional[float]  # at `pose`


# --- the map ---------------------------------------------------------------------


def occupied_from_grid(data, width: int, height: int) -> np.ndarray:
    """An OccupancyGrid's `data` (row-major, row 0 = lowest y) as a boolean
    HxW array of occupied cells."""
    cells = np.asarray(data, dtype=np.int16).reshape(height, width)
    return cells >= OCCUPIED_MIN


def distance_field(occupied: np.ndarray, resolution: float, cap_m: float = DIST_CAP_M) -> np.ndarray:
    """Metres from each cell's centre to the nearest occupied cell's centre,
    capped at `cap_m`. Exact within the cap.

    Two passes, as an exact Euclidean distance transform is usually done, but
    bounded by the cap so each is a few dozen whole-array numpy operations
    (scipy is not on the device): first each cell's distance along its row to
    an occupied cell, then the minimum over nearby rows of that plus the row
    offset, squared. An 880 x 1020 map takes well under a second.
    """
    occ = np.asarray(occupied, dtype=bool)
    h, w = occ.shape
    r = int(math.ceil(cap_m / resolution))
    far = np.float32((r + 1) ** 2 * 2)
    # Pass 1: cells along the row to the nearest occupied cell, r+1 beyond r.
    g = np.where(occ, 0, r + 1).astype(np.float32)
    for dx in range(1, r + 1):
        if dx >= w:
            break
        np.minimum(g[:, : w - dx], np.where(occ[:, dx:], dx, r + 1), out=g[:, : w - dx])
        np.minimum(g[:, dx:], np.where(occ[:, : w - dx], dx, r + 1), out=g[:, dx:])
    g2 = np.where(g > r, far, g * g).astype(np.float32)
    # Pass 2: the nearest over rows within r.
    d2 = g2.copy()
    for dy in range(1, r + 1):
        if dy >= h:
            break
        off = np.float32(dy * dy)
        np.minimum(d2[: h - dy], g2[dy:] + off, out=d2[: h - dy])
        np.minimum(d2[dy:], g2[: h - dy] + off, out=d2[dy:])
    return np.minimum(np.sqrt(d2) * np.float32(resolution), np.float32(cap_m)).astype(np.float32)


def build_locate_map(occupied: np.ndarray, resolution: float, origin_xy: Sequence[float]) -> LocateMap:
    """The map, ready to score: the distance field and its lookup tables."""
    dist = distance_field(occupied, resolution)
    padded = np.pad(dist, 1, mode="constant", constant_values=np.float32(DIST_CAP_M))
    cap = padded >= np.float32(DIST_CAP_M)
    d2 = padded.astype(np.float32) ** 2

    def bell(sigma: float) -> np.ndarray:
        table = np.exp(-d2 / np.float32(2.0 * sigma * sigma)).astype(np.float32)
        table[cap] = 0.0  # beyond the field, a miss, whatever the sigma
        return table.ravel()

    h, w = dist.shape
    return LocateMap(
        resolution=float(resolution),
        origin_x=float(origin_xy[0]),
        origin_y=float(origin_xy[1]),
        width=w,
        height=h,
        dist_m=padded.ravel(),
        fit_table=(padded <= np.float32(FIT_TOL_M)).astype(np.float32).ravel(),
        score_table=bell(SCORE_SIGMA_M),
        coarse_table=bell(COARSE_SIGMA_M),
    )


# --- the scan --------------------------------------------------------------------


def scan_points(ranges, angle_min: float, angle_increment: float,
                range_min: float, range_max: float) -> np.ndarray:
    """A LaserScan's valid returns as an (N, 2) array of (x, y) in the scan
    frame. Non-finite ranges and ones outside [range_min, range_max] are
    dropped: cloud_to_scan writes inf for an empty bin."""
    r = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + angle_increment * np.arange(r.size, dtype=np.float64)
    keep = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    r, angles = r[keep], angles[keep]
    return np.stack([r * np.cos(angles), r * np.sin(angles)], axis=1)


def _as_points(points) -> Optional[np.ndarray]:
    if points is None:
        return None
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    return pts if len(pts) >= MIN_SCAN_POINTS else None


def _subsample(points: np.ndarray, most: int) -> np.ndarray:
    if len(points) <= most:
        return points
    return points[np.linspace(0, len(points) - 1, most).astype(np.int64)]


# --- combining scans ---------------------------------------------------------------


@dataclass(frozen=True)
class Combined:
    """combine_scans's answer: the points, in the newest scan's frame, and
    how many scans went into them (0 when there was no scan)."""

    points: np.ndarray  # (N, 2), one per MERGE_CELL_M cell, in bearing order
    used: int


def to_frame(points, src: Pose, dst: Pose) -> np.ndarray:
    """Points given in frame `src` as seen from frame `dst`, both frames'
    poses in one fixed frame (the relay uses odom)."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    turn = src[2] - dst[2]
    c, s = math.cos(turn), math.sin(turn)
    # src's origin in dst: the offset between them, rotated into dst.
    dx, dy = src[0] - dst[0], src[1] - dst[1]
    cd, sd = math.cos(dst[2]), math.sin(dst[2])
    tx, ty = cd * dx + sd * dy, -sd * dx + cd * dy
    return np.stack([c * pts[:, 0] - s * pts[:, 1] + tx, s * pts[:, 0] + c * pts[:, 1] + ty], axis=1)


def grid_points(points, cell_m: float = MERGE_CELL_M, most: int = MERGE_MAX_POINTS) -> np.ndarray:
    """One point per `cell_m` cell -- the centroid of the points in it -- in
    bearing order (as a scan's are, so the coarse pass's even subsample
    still spreads round the robot), at most `most` of them, evenly spaced
    in that order. Non-finite points are dropped."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) == 0:
        return pts
    cells = np.floor(pts / cell_m).astype(np.int64)
    cells -= cells.min(axis=0)
    # One integer per cell, so np.unique works on a flat array (its axis=
    # form changed shape between numpy releases; the Jetson has 1.21).
    keys = cells[:, 0] * (int(cells[:, 1].max()) + 1) + cells[:, 1]
    _, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
    inverse = inverse.ravel()
    centroids = np.stack([np.bincount(inverse, weights=pts[:, 0]),
                          np.bincount(inverse, weights=pts[:, 1])], axis=1) / counts[:, None]
    order = np.argsort(np.arctan2(centroids[:, 1], centroids[:, 0]), kind="stable")
    return _subsample(centroids[order], most)


def _same_spot(a: Pose, b: Pose) -> bool:
    dist, dyaw = pose_gap(a, b)
    return dist <= MERGE_MAX_DIST_M and dyaw <= math.radians(MERGE_MAX_YAW_DEG)


def combine_scans(scans: Sequence[Tuple[object, Optional[Pose]]]) -> Combined:
    """The scans as one gridded point set in the newest scan's frame.

    `scans` is oldest first, newest last: each its points in its own scan
    frame and the pose that frame had in a fixed frame when the scan was
    taken (None when TF could not say). The newest is always used. An older
    scan is used only if its pose is known and within MERGE_MAX_DIST_M /
    MERGE_MAX_YAW_DEG of the newest's: one taken somewhere else would smear
    every wall. Without the newest's pose, nothing can be related to it,
    and it is used alone. Gridded (grid_points) even when alone -- see
    COMBINING SCANS in the module doc for why.
    """
    if not scans:
        return Combined(np.zeros((0, 2)), 0)
    newest_points, newest_pose = scans[-1]
    parts = [np.asarray(newest_points, dtype=np.float64).reshape(-1, 2)]
    if newest_pose is not None:
        for points, pose in scans[:-1]:
            if pose is not None and _same_spot(pose, newest_pose):
                parts.append(to_frame(points, pose, newest_pose))
    return Combined(grid_points(np.concatenate(parts)), len(parts))


# --- scoring poses -----------------------------------------------------------------


def _wrap(angle: float) -> float:
    """An angle in radians, wrapped to (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped == -math.pi else wrapped


def pose_gap(a: Pose, b: Pose) -> Tuple[float, float]:
    """(metres, |radians|) between two poses."""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(_wrap(a[2] - b[2]))


def _grid_sums(lmap: LocateMap, table: np.ndarray, points: np.ndarray, yaw: float,
               xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Sum of `table` over the scan placed at every (x, y) of the grid xs x ys,
    heading `yaw`: an array (len(ys), len(xs)).

    Rotating once per heading and splitting the cell index into a row part
    and a column part makes the whole position grid one gather.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    px = points[:, 0] * c - points[:, 1] * s
    py = points[:, 0] * s + points[:, 1] * c
    inv = 1.0 / lmap.resolution
    # +1: the padding. floor, not int(): -0.5 must land in the padding.
    col = np.floor((px[:, None] + xs[None, :] - lmap.origin_x) * inv).astype(np.int64) + 1
    row = np.floor((py[:, None] + ys[None, :] - lmap.origin_y) * inv).astype(np.int64) + 1
    np.clip(col, 0, lmap.width + 1, out=col)
    np.clip(row, 0, lmap.height + 1, out=row)
    flat = row[:, :, None] * (lmap.width + 2) + col[:, None, :]  # (N, len(ys), len(xs))
    return table.take(flat).sum(axis=0)


def score_pose(lmap: LocateMap, points, pose: Pose) -> Tuple[float, float]:
    """(fit, score) of one pose. Points outside the map are misses."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    if len(pts) == 0:
        return 0.0, 0.0
    xs, ys = np.array([pose[0]]), np.array([pose[1]])
    n = float(len(pts))
    fit = float(_grid_sums(lmap, lmap.fit_table, pts, pose[2], xs, ys)[0, 0]) / n
    score = float(_grid_sums(lmap, lmap.score_table, pts, pose[2], xs, ys)[0, 0]) / n
    return fit, score


def _axis(centre: float, radius: float, step: float) -> np.ndarray:
    k = int(round(radius / step))
    return centre + step * np.arange(-k, k + 1, dtype=np.float64)


def _search(lmap: LocateMap, table: np.ndarray, points: np.ndarray, centre: Pose,
            radius_m: float, step_m: float, yaws: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Every pose on a grid around `centre`: (scores (yaw, y, x), xs, ys).
    Scores are means over the points."""
    xs = _axis(centre[0], radius_m, step_m)
    ys = _axis(centre[1], radius_m, step_m)
    sums = np.empty((len(yaws), len(ys), len(xs)), dtype=np.float64)
    for i, yaw in enumerate(yaws):
        sums[i] = _grid_sums(lmap, table, points, float(yaw), xs, ys)
    return sums / float(len(points)), xs, ys


def _is_rival(a: Pose, b: Pose) -> bool:
    dist, dyaw = pose_gap(a, b)
    return dist > RIVAL_DIST_M or dyaw > math.radians(RIVAL_YAW_DEG)


def _peaks(scores: np.ndarray, xs: np.ndarray, ys: np.ndarray, yaws: np.ndarray, most: int) -> list:
    """Up to `most` distinct coarse peaks, best first: each a rival of every
    one picked before it, so the refined set holds the best answer AND the
    answers it has to beat."""
    flat = scores.ravel()
    pool = min(flat.size, max(most * 60, 400))
    top = np.argpartition(-flat, pool - 1)[:pool]
    top = top[np.argsort(-flat[top], kind="stable")]
    picked: list = []
    for index in top:
        k, j, i = np.unravel_index(index, scores.shape)
        pose = (float(xs[i]), float(ys[j]), float(yaws[k]))
        if all(_is_rival(pose, other) for other in picked):
            picked.append(pose)
            if len(picked) >= most:
                break
    return picked


def _refine(lmap: LocateMap, points: np.ndarray, start: Pose, radius_m: float, radius_deg: float) -> Tuple[Pose, float]:
    """The best pose near `start` and its score, climbing in two grids: one
    step of the previous search at a third of it, then the last of that at
    FINE_STEP_M / FINE_STEP_DEG."""
    pose = start
    best = 0.0
    stages = (
        (radius_m, radius_m / 3.0, radius_deg, radius_deg / 3.0),
        (radius_m / 3.0, FINE_STEP_M, radius_deg / 3.0, FINE_STEP_DEG),
    )
    for r_m, s_m, r_deg, s_deg in stages:
        k = int(round(r_deg / s_deg))
        yaws = pose[2] + np.radians(s_deg * np.arange(-k, k + 1, dtype=np.float64))
        scores, xs, ys = _search(lmap, lmap.score_table, points, pose, r_m, s_m, yaws)
        k_i, j_i, i_i = np.unravel_index(int(np.argmax(scores)), scores.shape)
        pose = (float(xs[i_i]), float(ys[j_i]), _wrap(float(yaws[k_i])))
        best = float(scores[k_i, j_i, i_i])
    return pose, best


def _locate(lmap: Optional[LocateMap], points, hint: Pose, radius_m: float, step_m: float,
            yaws: np.ndarray, step_deg: float, table_name: str) -> LocateResult:
    if lmap is None:
        return LocateResult(False, "no_map", None, None, None)
    pts = _as_points(points)
    if pts is None:
        return LocateResult(False, "no_scan", None, None, None)
    coarse_pts = _subsample(pts, COARSE_MAX_POINTS)
    table = getattr(lmap, table_name)
    scores, xs, ys = _search(lmap, table, coarse_pts, hint, radius_m, step_m, yaws)
    refined = [_refine(lmap, pts, peak, step_m, step_deg)
               for peak in _peaks(scores, xs, ys, yaws, REFINE_CANDIDATES)]
    refined.sort(key=lambda pair: -pair[1])
    best_pose, best_score = refined[0]
    rival = max((score for pose, score in refined[1:] if _is_rival(pose, best_pose)), default=0.0)
    fit, score = score_pose(lmap, pts, best_pose)
    if fit < MIN_FIT:
        return LocateResult(False, "poor_fit", best_pose, fit, score, rival)
    if rival > 0.0 and score < MIN_RIVAL_RATIO * rival:
        return LocateResult(False, "ambiguous", best_pose, fit, score, rival)
    return LocateResult(True, None, best_pose, fit, score, rival)


def locate_wide(lmap: Optional[LocateMap], points, hint: Pose) -> LocateResult:
    """The pose the scan fits best within WIDE_RADIUS_M of `hint`, at any
    heading. Accepted only with fit >= MIN_FIT and a score MIN_RIVAL_RATIO
    times the best rival's.

    Every heading, because a dragged arrow can be anything off (75 deg
    measured). The coarse grid scores with COARSE_SIGMA_M so the true pose
    still stands out between grid points; each distinct peak is then refined
    with the real score.
    """
    yaws = np.radians(np.arange(0.0, 360.0, WIDE_STEP_DEG))
    return _locate(lmap, points, hint, WIDE_RADIUS_M, WIDE_STEP_M, yaws, WIDE_STEP_DEG, "coarse_table")


def locate_near(lmap: Optional[LocateMap], points, believed: Pose) -> LocateResult:
    """The pose the scan fits best within NEAR_RADIUS_M and NEAR_YAW_DEG of
    `believed`, judged as locate_wide judges. The pre-walk check: AMCL is
    either close, or wrong in a way the wide search is for. The grid here is
    already fine, so it scores with the real sigma throughout."""
    k = int(round(NEAR_YAW_DEG / NEAR_STEP_DEG))
    yaws = believed[2] + np.radians(NEAR_STEP_DEG * np.arange(-k, k + 1, dtype=np.float64))
    return _locate(lmap, points, believed, NEAR_RADIUS_M, NEAR_STEP_M, yaws, NEAR_STEP_DEG, "score_table")


# --- what the relay does -------------------------------------------------------------


def _missing(lmap: Optional[LocateMap], points) -> Optional[str]:
    if lmap is None:
        return "no_map"
    if _as_points(points) is None:
        return "no_scan"
    return None


def decide_placement(lmap: Optional[LocateMap], points, operator: Pose) -> Placement:
    """Set position: search from where the operator put the robot. A clear
    match is placed instead; anything else places the operator's pose, as
    before this module existed, with the reason."""
    missing = _missing(lmap, points)
    if missing is not None:
        return Placement(False, missing, operator, None)
    found = locate_wide(lmap, points, operator)
    if found.accepted:
        return Placement(True, None, found.pose, found.fit)
    fit, _ = score_pose(lmap, _as_points(points), operator)
    return Placement(False, found.reason, operator, fit)


def _close(a: Optional[Pose], b: Pose) -> bool:
    if a is None:
        return False
    dist, dyaw = pose_gap(a, b)
    return dist <= OK_DIST_M and dyaw <= math.radians(OK_YAW_DEG)


def climb(lmap: LocateMap, points, start: Pose) -> Tuple[Pose, float]:
    """The nearest local peak of the score from `start`, and its score: move
    by one step in x, y or heading while that improves the score, halving the
    steps when none does, from CLIMB_START_* down to CLIMB_END_*. Never more
    than CLIMB_MAX_M / CLIMB_MAX_DEG from `start`."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    pose = (float(start[0]), float(start[1]), float(start[2]))
    best = score_pose(lmap, pts, pose)[1]
    max_rad = math.radians(CLIMB_MAX_DEG)

    def inside(cand: Pose) -> bool:
        dist, dyaw = pose_gap(cand, start)
        return dist <= CLIMB_MAX_M and dyaw <= max_rad

    step_m, step_rad = CLIMB_START_M, math.radians(CLIMB_START_DEG)
    for _ in range(CLIMB_MAX_STEPS):
        moved = False
        for dx, dy, dyaw in ((step_m, 0, 0), (-step_m, 0, 0), (0, step_m, 0), (0, -step_m, 0),
                             (0, 0, step_rad), (0, 0, -step_rad)):
            cand = (pose[0] + dx, pose[1] + dy, pose[2] + dyaw)
            if not inside(cand):
                continue
            score = score_pose(lmap, pts, cand)[1]
            if score > best * (1.0 + 1e-6):
                pose, best, moved = cand, score, True
        if not moved:
            if step_m <= CLIMB_END_M and step_rad <= math.radians(CLIMB_END_DEG) + 1e-12:
                break
            step_m = max(step_m / 2.0, CLIMB_END_M)
            step_rad = max(step_rad / 2.0, math.radians(CLIMB_END_DEG))
    return (pose[0], pose[1], _wrap(pose[2])), best


def decide_check(lmap: Optional[LocateMap], points, believed: Pose) -> Check:
    """The pre-walk check of AMCL's pose `believed`.

    The wide search runs every time, not only when nothing nearby fits. A
    near search cannot tell a wrong pose from a right one: its rivals are all
    within NEAR_RADIUS_M, and AMCL settles on exactly the kind of local best
    that wins there. Measured on the recorded scans: from AMCL's pose 1.8 m
    and 75 deg off, the near search found a pose 1.7 m from the truth with
    fit 0.53 and accepted it against its local rivals. The wide search
    compares against everything within WIDE_RADIUS_M at every heading.

      * the wide search is clear (accepted): "ok" if its answer is within
        OK_DIST_M / OK_YAW_DEG of `believed`, otherwise "reseeded" there --
        the lying creep's 0.2 m included;
      * it is not clear, but `believed` fits (fit >= MIN_FIT) and is itself
        one of the answers it could not choose between -- its score, or the
        best near it, within MIN_RIVAL_RATIO of the wide search's best: "ok".
        A corridor or a symmetric room has several equally good answers and
        the scan cannot say AMCL picked the wrong one; moving it would be a
        guess. "Set position" reports the same scene as "ambiguous", so the
        operator has been told. Unless AMCL's pose is off its own local peak
        (CLIMB_MIN_GAIN): then "reseeded" onto that peak, which is the same
        answer refined, not a pick between rivals;
      * otherwise "lost": nothing fits clearly, or something fits clearly
        better than `believed` but not clearly enough to move it there. The
        robot must not walk.
    """
    missing = _missing(lmap, points)
    if missing is not None:
        return Check("unavailable", missing, believed, None)
    pts = _as_points(points)
    believed_fit, believed_score = score_pose(lmap, pts, believed)
    wide = locate_wide(lmap, pts, believed)
    if wide.accepted:
        if _close(wide.pose, believed):
            return Check("ok", None, believed, believed_fit)
        return Check("reseeded", None, wide.pose, wide.fit)
    # AMCL's pose is a few centimetres off its own local peak at best, so it
    # is judged by that peak (the near search's, if it is the same answer).
    near = locate_near(lmap, pts, believed)
    local = believed_score
    if near.pose is not None and not _is_rival(near.pose, believed):
        local = max(local, near.score or 0.0)
    if believed_fit >= MIN_FIT and local * MIN_RIVAL_RATIO >= (wide.score or 0.0):
        peak, peak_score = climb(lmap, pts, believed)
        if not _close(peak, believed) and peak_score >= CLIMB_MIN_GAIN * believed_score:
            return Check("reseeded", None, peak, score_pose(lmap, pts, peak)[0])
        return Check("ok", None, believed, believed_fit)
    return Check("lost", wide.reason, believed, believed_fit)


# --- the walking check (WALK CHECK in nav_relay_process.py) ---------------------------

# How far round AMCL's pose the walking check looks. It is a consistency check,
# not a relocalisation: it asks "is the best fit near here where AMCL says?",
# so it only has to reach past the offset the bridge stops at
# (nav_supervisor.WALK_MAX_OFFSET_M, 0.3 m) with room to find the peak beyond
# it. Smaller than NEAR_RADIUS_M (0.6 m) and NEAR_YAW_DEG (25), which cover a
# quarter of an hour of creep: the walk began from a checked pose a moment ago.
WALK_RADIUS_M = 0.5
WALK_YAW_DEG = 16.0


@dataclass(frozen=True)
class WalkCheck:
    """The walking check's answer for AMCL's pose `believed`: the fit and
    score there, and the best pose within WALK_RADIUS_M / WALK_YAW_DEG with
    its fit and score. `offset_m` / `offset_deg` are the gap from `believed`
    to that best pose; both 0 when nothing nearby beats `believed` itself."""

    fit: float
    score: float
    best_pose: Pose
    best_fit: float
    best_score: float
    offset_m: float
    offset_deg: float

    @property
    def gain(self) -> float:
        """How much better the best nearby pose scores than `believed`."""
        if self.score <= 0.0:
            return math.inf if self.best_score > 0.0 else 1.0
        return self.best_score / self.score


def walk_check(lmap: Optional[LocateMap], points, believed: Pose) -> Optional[WalkCheck]:
    """While a goal walks: how well the scan fits AMCL's pose, and how far
    the best fit nearby is from it. None without a map or enough points
    (`_missing` says which).

    One coarse pass over the near grid (NEAR_STEP_M, NEAR_STEP_DEG) within
    WALK_RADIUS_M / WALK_YAW_DEG, then the best peak refined as the other
    searches refine -- no rivals: nothing here decides where the robot is,
    only whether AMCL's pose still agrees with the lidar. About a third of
    locate_near's work (one refinement, not eight).
    """
    if _missing(lmap, points) is not None:
        return None
    pts = _as_points(points)
    fit, score = score_pose(lmap, pts, believed)
    k = int(round(WALK_YAW_DEG / NEAR_STEP_DEG))
    yaws = believed[2] + np.radians(NEAR_STEP_DEG * np.arange(-k, k + 1, dtype=np.float64))
    scores, xs, ys = _search(lmap, lmap.score_table, _subsample(pts, COARSE_MAX_POINTS), believed,
                             WALK_RADIUS_M, NEAR_STEP_M, yaws)
    k_i, j_i, i_i = np.unravel_index(int(np.argmax(scores)), scores.shape)
    peak = (float(xs[i_i]), float(ys[j_i]), _wrap(float(yaws[k_i])))
    best_pose, _ = _refine(lmap, pts, peak, NEAR_STEP_M, NEAR_STEP_DEG)
    best_fit, best_score = score_pose(lmap, pts, best_pose)
    if best_score <= score:
        return WalkCheck(fit, score, believed, fit, score, 0.0, 0.0)
    dist, dyaw = pose_gap(best_pose, believed)
    return WalkCheck(fit, score, best_pose, best_fit, best_score, dist, math.degrees(dyaw))
