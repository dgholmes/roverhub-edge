"""Where the 3-D lidar says the robot is: one Mid-360S frame against the survey cloud.

PROTOTYPE (tracker 1-4-02, 2026-11-12). Evaluated offline on recorded bags
(nav_stack/localiser/evaluate.py, findings in nav_stack/localiser/README.md);
NOT wired into the running stack. Nothing imports it yet.

WHY
---
AMCL localises a 2-D slice (/scan, 1.2-2.0 m above the floor) against a 2-D
structure map. It drifts after manual driving, and some office spots are
ambiguous in 2-D: scan_locate (robot_bridge/scan_locate.py) once scored the
right pose 57 % against rivals at 56, 55 and 53 %. The survey cloud has the
whole room -- desks, ceiling, door frames -- so matching the live 3-D cloud
against it should tell those places apart.

METHOD
------
Pure numpy (numpy 1.21 is all the Jetson's ROS 2 Python has; no scipy):

  * The live frame is LEVELLED first (roll and pitch from the IMU, or the
    fixed mount tilt), so only x, y, z and yaw are estimated. Roll/pitch are
    observable from gravity far better than from a cloud match, and holding
    them fixed keeps the search 4-D.
  * `CloudMap` holds the survey cloud as NDT cells (mean + covariance per
    voxel) on two half-shifted grids per resolution, looked up by sorted
    voxel keys (`np.searchsorted`): no k-d tree. The cells are the smooth
    surface model the refinement climbs.
  * `refine` is a Gauss-Newton fit of (x, y, z, yaw) to the NDT cells, each
    point weighted exp(-m^2/2) by its Mahalanobis distance m (a robust
    point-to-distribution fit, Magnusson's P2D-NDT cost). Coarse-to-fine over
    the resolutions.
  * `locate` is global initialisation: a likelihood field (the cloud blurred
    onto a 3-D grid) scores every candidate (x, y) x every heading at once,
    the distinct best peaks are refined, and the answer is judged as
    scan_locate judges: an inlier share (`fit`) and the ratio of the best
    score to the best RIVAL more than RIVAL_DIST_M / RIVAL_YAW_DEG away.
  * `track` is tracking: refine from (previous pose composed with the
    odometry step), and report the same fit plus how far the match moved
    the prediction.

Frames: the map frame is the levelled survey cloud's (the same x, y, yaw as
the structure map's /map). The scan is in a level frame at the lidar
(livox_level): x forward, y left, z up, origin at the lidar. A pose
(x, y, z, yaw) is the lidar's in the map frame -- NOT base_link's: the lidar
sits 0.234 m ahead of base_link (nav.launch.py, measured 2026-11-13). A body
step such as foot odometry's must be moved into the lidar's frame before it
is composed with one (`step_in_sensor_frame`), and a pose handed to anything
that speaks base_link (AMCL, /initialpose) converted first, as the bridge's
relay does (robot_bridge/lidar_mount.py).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import NamedTuple, Optional, Sequence

import numpy as np

Pose4 = tuple  # (x m, y m, z m, yaw rad) of the lidar's level frame in the map frame

# --- map --------------------------------------------------------------------------

# NDT cell sizes, coarsest first. 1.0 m pulls a 0.5-1 m error in; 0.5 m is
# what the answer comes from. Below ~0.4 m an office survey's cells hold too
# few points for a covariance.
NDT_RESOLUTIONS = (1.0, 0.5)
# A cell needs this many map points for a covariance worth trusting.
NDT_MIN_POINTS = 6
# Eigenvalue floor of a cell covariance, as a share of its largest and as an
# absolute (m^2). Keeps planes thin (that is what makes them informative) but
# never singular; 0.02 m is about the Mid-360's range noise.
COV_MIN_RATIO = 0.01
COV_MIN_ABS = 0.02 ** 2
# The map is thinned to one point per cell of this size before anything else.
MAP_VOXEL_M = 0.05
# The fit test: a scan point is "on the map" if a map point lies in its
# FIT_CELL_M cell or one of the 26 around it -- within FIT_CELL_M of a map
# point always, and never further than ~2.5 FIT_CELL_M. scan_locate's 2-D
# tolerance is 0.10 m; this is the same evidence in 3-D.
FIT_CELL_M = 0.05
# Map points outside this band of heights above the floor are dropped: glass
# and mirrors throw returns tens of metres "through" walls and the floor
# (the office survey reaches z = +41 m), and they only cost memory.
MAP_Z_BAND = (-0.3, 4.0)
# The coarse likelihood field: cell size and blur (cells either side).
FIELD_CELL_M = 0.2
FIELD_BLUR_CELLS = 1

# --- scan -------------------------------------------------------------------------

SCAN_VOXEL_M = 0.1          # one point per cell of the live frame
SCAN_MAX_POINTS = 2000      # cap after voxelising (refinement cost is linear in it)
COARSE_MAX_POINTS = 400     # the global search scores this many
BLIND_M = 0.5               # FAST-LIO2's `blind`: closer returns are the robot itself
# The global search scores and ranks only points between these heights above
# the floor. The floor and a flat ceiling fit at every candidate pose: they add
# the same to every score and push the rival ratio towards 1. Measured on
# office survey 2 (2.8 m ceiling), cutting at 2.2 m raised the weakest ratios
# from 1.20-1.24 to 1.45-1.55 (2026-11-12, README). Refinement uses every point.
RANK_BAND_M = (0.15, 2.2)

# --- search / judgement -------------------------------------------------------------

GLOBAL_STEP_M = 0.25
GLOBAL_STEP_DEG = 10.0
PEAKS = 10                  # distinct coarse peaks refined
PEAK_SEP_M = 0.75
PEAK_SEP_DEG = 30.0
# scan_locate's rival rule: a rival is a refined answer this far from the best.
RIVAL_DIST_M = 0.6
RIVAL_YAW_DEG = 20.0
# Acceptance. On office survey 2 and an independent recording (README), right
# answers had rival ratios >= 1.22 (p5 >= 1.52) and fit >= 0.71; the only
# wrong best answer with its true square among the candidates had ratio 1.05.
# fit alone does not separate right from wrong; the ratio does.
# Since 2026-12-03 `fit` is judged over the scan WITHOUT its occluders
# (`judge_points`), which raises it for right answers (a moved chair or a person
# no longer counts against them). Right answers on the office recordings had
# fit >= 0.71 over every point (README), so 0.7 over the kept points refuses
# none of them; on the synthetic room, tracks that converged to a wrong pose
# from 0.4 m / 8 deg out had kept-point fits 0.46-0.67 and right ones 0.84-1.0.
# To be measured on the booth's recording.
MIN_FIT = 0.7
MIN_RIVAL_RATIO = 1.25
# Tracking: a match that moves the odometry prediction further than this is
# not believed (it is reported, and the caller keeps the prediction).
TRACK_MAX_JUMP_M = 0.5
TRACK_MAX_JUMP_DEG = 10.0
TRACK_MIN_FIT = 0.7
# Tracking's bar for the structure fit (judge_points), lower than locate's
# MIN_FIT: tracking starts from where the robot was and may move it at most
# TRACK_MAX_JUMP_M, so the floor-only wrong place structure_fit guards
# locate against is not reachable here. At the booth hall (2026-12-04) the
# structure fit of right poses sat at 0.7-0.8, and holding tracking to 0.7
# declared the robot lost every few seconds while it stood still (fit 0.75-0.85,
# jump 0.00 m) -- each costing an 11-14 s whole-map re-locate with Nav2 stopped.
TRACK_MIN_STRUCTURE_FIT = 0.5

# --- crowds (2026-12-03) ------------------------------------------------------------------
# At an exhibition booth visitors stand at exactly the height the 2-D slice
# looks at, and AMCL lost the robot whenever they hid the one wall. People are
# not on the map, so they lower `fit` for a reason that says nothing about the
# pose. A scan point between these heights above the floor with no map point
# within about DYNAMIC_NEAR_M is an OCCLUDER (a person, a moved chair): it is
# dropped before the match and `fit` is judged on what is left.
DYNAMIC_BAND_M = (0.15, 2.1)
DYNAMIC_NEAR_M = 0.3
# The near test's cell: a point is "near the map" if a map point lies in a
# NEAR_CELL_M cell within round(DYNAMIC_NEAR_M / NEAR_CELL_M) cells (a ball),
# i.e. within ~0.2-0.45 m. A dense boolean grid over the map's band: 1 byte
# per 0.1 m cell (a 30 x 20 x 3 m site is 1.8 MB).
NEAR_CELL_M = 0.1
# Map points that count for the near test: the band, widened by the reach --
# but never the floor itself (a person's feet would be "near" it).
# Since 2026-12-12 (stairs) the band reaches the top of the map's band: on a
# landing or a flight the robot's own body height lies 2-4 m above the map's
# floor, and the walls beside it must count as "near" there too (else every
# one of them is an occluder and the robot is "crowded" on an empty stairwell).
NEAR_MAP_BAND_M = (0.1, MAP_Z_BAND[1])

# --- off the map's floor: stairs and landings (2026-12-12) ------------------------
# Every band above (RANK_BAND_M, DYNAMIC_BAND_M) is a height above the ground
# the ROBOT stands on, which is the map's floor everywhere but on a staircase.
# Replayed on the 2026-12-11 stairs recording (rover-jetson, PICT 2F, flight 1
# to the landing and back), judging them against the map's floor declared the
# robot lost on the landing at fit 0.99 -- the walls 0.15-2.2 m above the 2F
# floor lie BELOW a lidar standing 2 m up, which sees 7 deg down at most -- and
# the whole-map re-locate that followed accepted a place on the 2F floor 4 m
# away facing the other way. `ground_under` is that ground, from the lidar's
# tracked height: the map's floor until the lidar is LEVEL_DEADBAND_M above
# its standing height there, then that much lower than the lidar.
LIDAR_HEIGHT_M = 0.45       # _scan_height_offset's fallback; the survey track's mean
LEVEL_DEADBAND_M = 0.3      # the lidar's own height varies 0.45-0.6 m on level floor
# A robot whose lidar is this far above its level-floor height is OFF the
# map's floor (on a staircase): no whole-map search (it only knows the floor)
# may place it, and a re-locate keeps its height.
ELEVATED_M = 0.5
# A match must rest on at least this many scan points that land on the map
# (SCAN_MAX_POINTS is 2000; a clear office frame matches ~1,400-1,900).
# A START, to be measured on the booth's recordings.
MIN_MATCHED = 300
# ... and never fewer than this share of the whole scan. With 70 % of a frame
# people, at most 30 % of it can land on the map: the match then rests on what
# a wrong pose could also explain, and tracking holds odometry ("crowded")
# rather than trust it. At 50 % people, a right match keeps ~45 % of the frame.
MIN_MATCHED_SHARE = 0.35
# More than this share of the scan dropped as occluders: the view is mostly
# people, and what is left cannot be told from a wrong pose whose static points
# were dropped for missing the map. Tracking holds odometry ("crowded").
MAX_DYNAMIC_SHARE = 0.6
# Degeneracy: a direction whose information (from the NDT Hessian at the
# finest level) is below this share of the best-constrained translation
# direction's is WEAK -- along the only wall in view, for instance. The match
# is applied only in the strong directions; odometry is kept in the weak one,
# instead of sliding along the wall or refusing the whole update.
# A plane is never quite zero along itself in NDT: each cell pulls points
# towards its mean, worth ~5 % of the across-plane information (measured on a
# synthetic floor + single wall, 20 m and 60 m long, 1-4 m from it: 0.053-
# 0.058). The furnished synthetic room's weakest direction was 0.45 of its
# strongest over 15 poses. 0.15 sits between.
DEGENERATE_RATIO = 0.15
# Yaw's information is compared with translation's at this lever arm (m).
YAW_LEVER_M = 1.0

_KEY_BITS = 21
_KEY_OFF = 1 << (_KEY_BITS - 1)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _pack(idx: np.ndarray) -> np.ndarray:
    """(N, 3) integer voxel indices -> (N,) int64 keys, 21 bits per axis."""
    i = idx.astype(np.int64) + _KEY_OFF
    return (i[:, 0] << (2 * _KEY_BITS)) | (i[:, 1] << _KEY_BITS) | i[:, 2]


def voxel_downsample(points: np.ndarray, cell: float) -> np.ndarray:
    """One point per `cell` voxel, at the centroid of the points in it."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) == 0:
        return pts
    keys = _pack(np.floor(pts / cell))
    _, inv, counts = np.unique(keys, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    out = np.zeros((len(counts), 3))
    for d in range(3):
        out[:, d] = np.bincount(inv, weights=pts[:, d], minlength=len(counts))
    return out / counts[:, None]


def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def transform(points: np.ndarray, pose: Sequence[float]) -> np.ndarray:
    x, y, z, yaw = pose
    return points @ rot_z(yaw).T + np.array([x, y, z])


def level_from_gravity(accel: Sequence[float]) -> np.ndarray:
    """Rotation (apply as `p @ R.T`) that turns the sensor frame level, from a
    gravity reading (the accelerometer at rest points UP, along +z when level).
    Heading is untouched: x stays as close to the sensor's x as levelling allows."""
    g = np.asarray(accel, dtype=np.float64)
    g = g / np.linalg.norm(g)
    roll = math.atan2(g[1], g[2])
    pitch = math.atan2(-g[0], math.hypot(g[1], g[2]))
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    r_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    r_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return r_y @ r_x


# --- the map ------------------------------------------------------------------------


@dataclass
class _NdtGrid:
    res: float
    offset: float
    keys: np.ndarray        # (K,) sorted
    means: np.ndarray       # (K, 3)
    icovs: np.ndarray       # (K, 3, 3)

    def lookup(self, pts: np.ndarray):
        """Index into the cells for each point, and which points have a cell."""
        keys = _pack(np.floor((pts - self.offset) / self.res))
        idx = np.searchsorted(self.keys, keys)
        idx = np.minimum(idx, len(self.keys) - 1)
        ok = self.keys[idx] == keys
        return idx, ok


def _build_ndt_grid(pts: np.ndarray, res: float, offset: float) -> Optional[_NdtGrid]:
    keys = _pack(np.floor((pts - offset) / res))
    order = np.argsort(keys, kind="stable")
    keys, p = keys[order], pts[order]
    uniq, start, counts = np.unique(keys, return_index=True, return_counts=True)
    keep = counts >= NDT_MIN_POINTS
    if not np.any(keep):
        return None
    n = counts.astype(np.float64)
    seg = np.repeat(np.arange(len(uniq)), counts)
    s1 = np.zeros((len(uniq), 3))
    for d in range(3):
        s1[:, d] = np.bincount(seg, weights=p[:, d], minlength=len(uniq))
    mean = s1 / n[:, None]
    q = p - mean[seg]
    cov = np.zeros((len(uniq), 3, 3))
    for a in range(3):
        for b in range(a, 3):
            v = np.bincount(seg, weights=q[:, a] * q[:, b], minlength=len(uniq)) / np.maximum(n - 1, 1)
            cov[:, a, b] = v
            cov[:, b, a] = v
    mean, cov, uniq = mean[keep], cov[keep], uniq[keep]
    w, v = np.linalg.eigh(cov)
    w = np.maximum(w, np.maximum(w[:, 2:3] * COV_MIN_RATIO, COV_MIN_ABS))
    icov = np.einsum("kij,kj,klj->kil", v, 1.0 / w, v)
    return _NdtGrid(res, offset, uniq, mean, icov)


@dataclass
class CloudMap:
    """The survey cloud, prepared once: NDT cells per resolution, an occupancy
    key set for `fit`, and a blurred likelihood field for the global search."""

    points: np.ndarray                      # (N, 3) the thinned map
    grids: dict                             # res -> [_NdtGrid, _NdtGrid]
    fit_keys: np.ndarray                    # sorted keys of FIT_CELL_M cells, dilated by one
    field: np.ndarray                       # (X, Y, Z) float32 in [0, 1]
    field_origin: np.ndarray                # (3,) map coordinates of field[0, 0, 0]
    floor_z: float                          # the map's floor height
    walkable_xy: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    near: np.ndarray = field(default_factory=lambda: np.zeros((0, 0, 0), dtype=bool))
    near_origin: np.ndarray = field(default_factory=lambda: np.zeros(3))
    # STAIRWELL COLUMNS (2026-12-12): rows (xmin, ymin, xmax, ymax, zlo, zhi),
    # heights above `floor_z`, where the map holds points outside MAP_Z_BAND
    # -- the staircase to the next floor and that floor round its top
    # (floor_clouds.stairwell_extension). Inside one, a height in [zlo, zhi]
    # is on the map's volume; everywhere else MAP_Z_BAND alone decides.
    tall: np.ndarray = field(default_factory=lambda: np.zeros((0, 6)))

    @property
    def bounds(self):
        return self.points.min(axis=0), self.points.max(axis=0)


def _dilate_keys(idx: np.ndarray) -> np.ndarray:
    offs = np.array([(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)])
    return np.unique(_pack((idx[:, None, :] + offs[None, :, :]).reshape(-1, 3)))


def _blur_axis(a: np.ndarray, axis: int, k: int) -> np.ndarray:
    out = a.copy()
    for s in range(1, k + 1):
        w = math.exp(-0.5 * s * s)   # sigma = one cell
        out += w * (np.roll(a, s, axis=axis) + np.roll(a, -s, axis=axis))
    return out


def estimate_floor(points: np.ndarray, below: float = 0.0, bin_m: float = 0.02) -> Optional[float]:
    """The height of the most populated horizontal layer below `below`: the
    floor, in a levelled cloud. None if nothing lies below."""
    z = points[:, 2]
    z = z[z < below]
    if len(z) < 20:
        return None
    lo = float(z.min())
    hist = np.bincount(((z - lo) / bin_m).astype(int))
    k = int(np.argmax(hist))
    return lo + (k + 0.5) * bin_m


def _grow(mask: np.ndarray, k: int) -> np.ndarray:
    """A 2-D boolean mask dilated by a (2k+1)-square."""
    out = mask.copy()
    for s in range(1, k + 1):
        out[s:, :] |= mask[:-s, :]
        out[:-s, :] |= mask[s:, :]
    rows = out.copy()
    for s in range(1, k + 1):
        out[:, s:] |= rows[:, :-s]
        out[:, :-s] |= rows[:, s:]
    return out


def walkable_cells(points: np.ndarray, floor_z: float, cell: float = GLOBAL_STEP_M,
                   clear_lo: float = 0.15, clear_hi: float = 1.0, floor_reach_m: float = 1.0,
                   min_block: int = 20) -> np.ndarray:
    """(M, 2) centres of `cell` squares where a robot could stand: fewer than
    `min_block` map points between `clear_lo` and `clear_hi` above the floor in
    the square, and floor returns within `floor_reach_m` of it. The global
    search's candidate positions when no hint and no planning grid is given.

    A count, not "any point": the survey's operator walks beside the robot,
    and FAST-LIO2 keeps them as a sparse ghost trail along the very path the
    robot walked (office survey 2: ~9,000 points 0.3-1.6 m up in the path's
    own squares).

    Within reach, not in the square itself: a lidar on a walking robot sees
    the floor only from ~1.7 m out (its lowest beam at the mount's tilt), so
    the squares the survey actually walked are the ones with the fewest floor
    returns. Requiring floor in the square itself left 37 % of office survey 2's
    own path more than 0.25 m from any candidate (2026-11-12). A site's
    planning grid, where it exists, is the better source."""
    rel = points[:, 2] - floor_z
    lo = np.floor(points[:, :2].min(axis=0) / cell).astype(np.int64) - 1
    ij = np.floor(points[:, :2] / cell).astype(np.int64) - lo
    shape = tuple(ij.max(axis=0) + 2)
    floor = np.zeros(shape, dtype=bool)
    f = ij[np.abs(rel) < 0.08]
    floor[f[:, 0], f[:, 1]] = True
    b = ij[(rel > clear_lo) & (rel < clear_hi)]
    counts = np.zeros(shape, dtype=np.int64)
    np.add.at(counts, (b[:, 0], b[:, 1]), 1)
    blocked = counts >= min_block
    reach = _grow(floor, max(int(round(floor_reach_m / cell)), 0))
    i, j = np.nonzero(reach & ~blocked)
    return np.column_stack([(i + lo[0] + 0.5) * cell, (j + lo[1] + 0.5) * cell])


def cells_near(xy: np.ndarray, reach_m: float = 1.0, cell: float = GLOBAL_STEP_M) -> np.ndarray:
    """Candidate positions from where the robot is known to have walked (the
    survey trajectory, or a planning grid's free cells): every `cell` square
    within `reach_m` of one of `xy`."""
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    lo = np.floor(xy.min(axis=0) / cell).astype(np.int64) - int(reach_m / cell) - 1
    ij = np.floor(xy / cell).astype(np.int64) - lo
    m = np.zeros(tuple(ij.max(axis=0) + int(reach_m / cell) + 2), dtype=bool)
    m[ij[:, 0], ij[:, 1]] = True
    i, j = np.nonzero(_grow(m, int(round(reach_m / cell))))
    return np.column_stack([(i + lo[0] + 0.5) * cell, (j + lo[1] + 0.5) * cell])


def in_volume(points: np.ndarray, floor_z: float, tall: Optional[np.ndarray] = None) -> np.ndarray:
    """Which map-frame points lie in the map's volume of heights: MAP_Z_BAND
    above `floor_z`, or inside a stairwell column (CloudMap.tall) its range."""
    rel = points[:, 2] - floor_z
    ok = (rel >= MAP_Z_BAND[0]) & (rel <= MAP_Z_BAND[1])
    if tall is not None and len(tall):
        for x0, y0, x1, y1, z0, z1 in np.asarray(tall, dtype=np.float64):
            ok |= ((points[:, 0] >= x0) & (points[:, 0] <= x1) & (points[:, 1] >= y0) & (points[:, 1] <= y1)
                   & (rel >= z0) & (rel <= z1))
    return ok


def build_map(points: np.ndarray, resolutions: Sequence[float] = NDT_RESOLUTIONS,
              floor_z: Optional[float] = None, walkable_xy: Optional[np.ndarray] = None,
              tall: Optional[np.ndarray] = None) -> CloudMap:
    """Prepare a levelled survey cloud (N x 3, map frame) for matching.
    `walkable_xy` (M x 2): where the global search may put the robot (see
    `cells_near`); default, a guess from the cloud (`walkable_cells`)."""
    pts = voxel_downsample(points, MAP_VOXEL_M)
    if floor_z is None and len(pts):
        floor_z = estimate_floor(pts, below=float(np.median(pts[:, 2])))
    tall = np.zeros((0, 6)) if tall is None else np.asarray(tall, dtype=np.float64).reshape(-1, 6)
    if floor_z is not None:
        pts = pts[in_volume(pts, floor_z, tall)]
    if len(pts) < 100:
        raise ValueError("the map cloud has fewer than 100 points")
    grids = {}
    for r in resolutions:
        gs = [g for g in (_build_ndt_grid(pts, r, 0.0), _build_ndt_grid(pts, r, r / 2)) if g is not None]
        if not gs:
            raise ValueError(f"no NDT cell at {r} m has {NDT_MIN_POINTS} points")
        grids[r] = gs
    fit_keys = _dilate_keys(np.unique(np.floor(pts / FIT_CELL_M).astype(np.int64), axis=0))
    lo = pts.min(axis=0) - 2 * FIELD_CELL_M
    shape = np.floor((pts.max(axis=0) - lo) / FIELD_CELL_M).astype(int) + 3
    fld = np.zeros(shape, dtype=np.float32)
    ii = np.floor((pts - lo) / FIELD_CELL_M).astype(int)
    fld[ii[:, 0], ii[:, 1], ii[:, 2]] = 1.0
    for ax in range(3):
        fld = _blur_axis(fld, ax, FIELD_BLUR_CELLS)
    fld = np.minimum(fld, 1.0).astype(np.float32)
    if floor_z is None:
        floor_z = estimate_floor(pts, below=float(np.median(pts[:, 2])))
        if floor_z is None:
            floor_z = float(pts[:, 2].min())
    walk = walkable_cells(pts, floor_z) if walkable_xy is None else np.asarray(walkable_xy, dtype=np.float64)
    near, near_lo = _near_grid(pts, float(floor_z))
    return CloudMap(pts, grids, fit_keys, fld, lo, float(floor_z), walk, near, near_lo, tall)


def _ball(k: int) -> np.ndarray:
    r = np.arange(-k, k + 1)
    off = np.array([(a, b, c) for a in r for b in r for c in r])
    return off[np.sum(off * off, axis=1) <= k * k]


def _near_grid(pts: np.ndarray, floor_z: float):
    """A boolean grid of NEAR_CELL_M cells: True within ~DYNAMIC_NEAR_M of a
    map point in NEAR_MAP_BAND_M. See `occluders`."""
    k = max(int(round(DYNAMIC_NEAR_M / NEAR_CELL_M)), 1)
    rel = pts[:, 2] - floor_z
    # Never the floor's own surface (MAP_Z_BAND[0] .. NEAR_MAP_BAND_M[0]); a
    # stairwell column's points above or below the band all count.
    band = pts[(rel >= NEAR_MAP_BAND_M[0]) | (rel < MAP_Z_BAND[0])]
    if len(band) == 0:
        return np.zeros((1, 1, 1), dtype=bool), np.zeros(3)
    lo = band.min(axis=0) - (k + 1) * NEAR_CELL_M
    ii = np.floor((band - lo) / NEAR_CELL_M).astype(np.int64)
    shape = tuple(int(v) for v in ii.max(axis=0) + k + 2)
    occ = np.zeros(shape, dtype=bool)
    occ[ii[:, 0], ii[:, 1], ii[:, 2]] = True
    out = occ.copy()
    X, Y, Z = shape
    for a, b, c in _ball(k):
        # out[i + a] |= occ[i] for every i that stays inside
        out[max(a, 0):X + min(a, 0), max(b, 0):Y + min(b, 0), max(c, 0):Z + min(c, 0)] |= \
            occ[max(-a, 0):X - max(a, 0), max(-b, 0):Y - max(b, 0), max(-c, 0):Z - max(c, 0)]
    return out, lo


def ground_under(cmap: CloudMap, lidar_z: Optional[float]) -> float:
    """The height of the ground under a lidar at `lidar_z` (map frame): the
    map's floor, or on a staircase the step it stands on (module constants)."""
    if lidar_z is None or not math.isfinite(float(lidar_z)):
        return cmap.floor_z
    return cmap.floor_z + max(0.0, float(lidar_z) - cmap.floor_z - LIDAR_HEIGHT_M - LEVEL_DEADBAND_M)


def elevated(cmap: CloudMap, lidar_z: Optional[float]) -> bool:
    """Whether a lidar at `lidar_z` is off the map's floor (ELEVATED_M)."""
    return (lidar_z is not None and math.isfinite(float(lidar_z))
            and float(lidar_z) - cmap.floor_z - LIDAR_HEIGHT_M > ELEVATED_M)


def occluders(cmap: CloudMap, pts_map: np.ndarray, ground: Optional[float] = None) -> np.ndarray:
    """Which map-frame scan points are occluders: between DYNAMIC_BAND_M above
    the floor with no map point within ~DYNAMIC_NEAR_M. A map built without
    the near grid (an old cache) reports none."""
    out = np.zeros(len(pts_map), dtype=bool)
    if cmap.near.size == 0 or len(pts_map) == 0:
        return out
    rel = pts_map[:, 2] - (cmap.floor_z if ground is None else ground)
    band = (rel > DYNAMIC_BAND_M[0]) & (rel < DYNAMIC_BAND_M[1])
    ii = np.floor((pts_map - cmap.near_origin) / NEAR_CELL_M).astype(np.int64)
    inside = np.all((ii >= 0) & (ii < np.array(cmap.near.shape)), axis=1)
    near = np.zeros(len(pts_map), dtype=bool)
    j = ii[inside]
    near[inside] = cmap.near[j[:, 0], j[:, 1], j[:, 2]]
    out[band] = ~near[band]
    return out


# --- caching a prepared map ---------------------------------------------------------------

MAP_FORMAT = 4  # bump when CloudMap or how it is built changes


def save_map(cmap: CloudMap, path) -> None:
    """Everything `load_map` needs, as one .npz (uncompressed: loading is
    what a restart waits for)."""
    arrays = {"format": np.array(MAP_FORMAT), "points": cmap.points, "fit_keys": cmap.fit_keys,
              "field": cmap.field, "field_origin": cmap.field_origin, "floor_z": np.array(cmap.floor_z),
              "walkable_xy": cmap.walkable_xy, "near": cmap.near, "near_origin": cmap.near_origin,
              "tall": np.asarray(cmap.tall, dtype=np.float64).reshape(-1, 6),
              "resolutions": np.array(sorted(cmap.grids))}
    for res, gs in cmap.grids.items():
        for k, g in enumerate(gs):
            tag = "g{}_{}".format(repr(float(res)), k)
            arrays[tag + "_offset"] = np.array(g.offset)
            arrays[tag + "_keys"], arrays[tag + "_means"], arrays[tag + "_icovs"] = g.keys, g.means, g.icovs
    with open(path, "wb") as f:
        np.savez(f, **arrays)


def load_map(path) -> CloudMap:
    """A map `save_map` wrote. ValueError if it is another format."""
    with np.load(path) as z:
        if int(z["format"]) != MAP_FORMAT:
            raise ValueError("map cache format {} is not {}".format(int(z["format"]), MAP_FORMAT))
        grids = {}
        for res in z["resolutions"]:
            gs, k = [], 0
            while "g{}_{}_keys".format(repr(float(res)), k) in z.files:
                tag = "g{}_{}".format(repr(float(res)), k)
                gs.append(_NdtGrid(float(res), float(z[tag + "_offset"]), z[tag + "_keys"],
                                   z[tag + "_means"], z[tag + "_icovs"]))
                k += 1
            grids[float(res)] = gs
        return CloudMap(z["points"], grids, z["fit_keys"], z["field"], z["field_origin"],
                        float(z["floor_z"]), z["walkable_xy"], z["near"], z["near_origin"], z["tall"])


# --- the scan -----------------------------------------------------------------------


def prepare_scan(points: np.ndarray, level: Optional[np.ndarray] = None,
                 blind: float = BLIND_M, voxel: float = SCAN_VOXEL_M,
                 most: int = SCAN_MAX_POINTS, seed: int = 0) -> np.ndarray:
    """Sensor-frame points -> the level-frame set the matcher uses: finite,
    beyond `blind`, levelled by `level` (3x3, applied as p @ R.T), one per
    voxel, at most `most` (a fixed-seed random subset, so runs repeat)."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    p = p[np.all(np.isfinite(p), axis=1)]
    p = p[np.einsum("ij,ij->i", p, p) > blind * blind]
    if level is not None:
        p = p @ np.asarray(level).T
    p = voxel_downsample(p, voxel)
    if len(p) > most:
        p = p[np.random.default_rng(seed).choice(len(p), most, replace=False)]
    return p


# --- scoring and refinement ----------------------------------------------------------


def fit_share(cmap: CloudMap, pts_map: np.ndarray) -> float:
    """Share of map-frame points with a map point within about FIT_CELL_M."""
    if len(pts_map) == 0:
        return 0.0
    keys = _pack(np.floor(pts_map / FIT_CELL_M))
    idx = np.minimum(np.searchsorted(cmap.fit_keys, keys), len(cmap.fit_keys) - 1)
    return float(np.mean(cmap.fit_keys[idx] == keys))


def _rodrigues(w: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(th) * K + (1.0 - math.cos(th)) * (K @ K)


def _split_yaw(R: np.ndarray):
    """R = Rz(yaw) @ tilt, with tilt free of heading (ZYX)."""
    yaw = math.atan2(R[1, 0], R[0, 0])
    return yaw, rot_z(-yaw) @ R


def apply(scan: np.ndarray, pose: Sequence[float], tilt: Optional[np.ndarray] = None) -> np.ndarray:
    """Map-frame points of a level-frame scan at `pose`, after an optional tilt
    correction (the small roll/pitch the refinement found)."""
    return transform(scan if tilt is None else scan @ tilt.T, pose)


def ndt_score(cmap: CloudMap, scan: np.ndarray, pose: Sequence[float], res: Optional[float] = None,
              tilt: Optional[np.ndarray] = None) -> float:
    """Mean NDT likelihood of the scan at `pose`, 0..1, at resolution `res`
    (default the finest): the number rivals are compared on."""
    res = min(cmap.grids) if res is None else res
    q = apply(scan, pose, tilt)
    total = 0.0
    for g in cmap.grids[res]:
        idx, ok = g.lookup(q)
        r = q[ok] - g.means[idx[ok]]
        m2 = np.sum(r * np.matmul(g.icovs[idx[ok]], r[:, :, None])[:, :, 0], axis=1)
        total += float(np.exp(-0.5 * np.minimum(m2, 50.0)).sum())
    return total / (len(scan) * len(cmap.grids[res]))


def _normal_equations(cmap: CloudMap, q: np.ndarray, t: np.ndarray, res: float):
    """The Gauss-Newton system (H, b) of the NDT cost at resolution `res` for
    map-frame points `q` of a scan whose sensor sits at `t`: parameters
    (tx, ty, tz, wx, wy, wz), a translation and a rotation vector about the
    sensor. H is also the information the match carries per direction
    (`constrained_directions`)."""
    H = np.zeros((6, 6))
    b = np.zeros(6)
    for g in cmap.grids[res]:
        idx, ok = g.lookup(q)
        if not np.any(ok):
            continue
        qo = q[ok]
        r = qo - g.means[idx[ok]]
        ic = g.icovs[idx[ok]]
        icr = np.matmul(ic, r[:, :, None])[:, :, 0]
        m2 = np.sum(r * icr, axis=1)
        w = np.exp(-0.5 * np.minimum(m2, 50.0))
        d = qo - t
        J = np.zeros((len(qo), 3, 6))
        J[:, 0, 0] = J[:, 1, 1] = J[:, 2, 2] = 1.0
        # d(q)/d(w) = -[d]x : columns for wx, wy, wz
        J[:, 1, 3], J[:, 2, 3] = -d[:, 2], d[:, 1]
        J[:, 0, 4], J[:, 2, 4] = d[:, 2], -d[:, 0]
        J[:, 0, 5], J[:, 1, 5] = -d[:, 1], d[:, 0]
        # Plain matmuls (BLAS), not einsum: 30x faster here, and numpy 1.21's
        # einsum has no better path.
        Jw = (J * w[:, None, None]).reshape(-1, 6)
        H += Jw.T @ np.matmul(ic, J).reshape(-1, 6)
        b += Jw.T @ icr.reshape(-1)
    return H, b


def _refine_at(cmap: CloudMap, scan: np.ndarray, R: np.ndarray, t: np.ndarray, res: float,
               iters: int, free_tilt: bool, z_fixed: bool):
    """Gauss-Newton on (tx, ty, tz, wx, wy, wz): a translation and a rotation
    vector applied in the map frame about the sensor. wx, wy (roll/pitch) only
    when `free_tilt`; tz not when `z_fixed`."""
    R, t = R.copy(), t.copy()
    lam = 1e-3
    active = np.array([True, True, not z_fixed, free_tilt, free_tilt, True])
    for _ in range(iters):
        H, b = _normal_equations(cmap, scan @ R.T + t, t, res)
        if not np.any(H):
            break
        H = H[np.ix_(active, active)]
        b = b[active]
        H += lam * np.diag(np.maximum(np.diag(H), 1e-6))
        try:
            sol = -np.linalg.solve(H, b)
        except np.linalg.LinAlgError:
            break
        step = np.zeros(6)
        step[active] = sol
        # Never jump more than a cell, or 0.2 rad, in one step: Gauss-Newton on
        # a robust cost can overshoot from far away.
        n = np.linalg.norm(step[:3])
        if n > res:
            step[:3] *= res / n
        step[3:] = np.clip(step[3:], -0.2, 0.2)
        R = _rodrigues(step[3:]) @ R
        t = t + step[:3]
        if np.linalg.norm(step[:3]) < 1e-4 and np.linalg.norm(step[3:]) < 1e-4:
            break
    return R, t


# The refinement may tilt the IMU-levelled scan by at most this much: the
# levelling is good to ~1 deg (sd) while walking; more than a few degrees is the
# match going wrong, not the IMU.
MAX_TILT_FIX_DEG = 5.0


def refine(cmap: CloudMap, scan: np.ndarray, pose: Sequence[float],
           resolutions: Optional[Sequence[float]] = None, iters: int = 12,
           free_tilt: bool = True, z_fixed: bool = False):
    """NDT fit from `pose` (x, y, z, yaw), coarse to fine: x, y, z and yaw at
    every resolution, plus roll and pitch at the finest when `free_tilt`.

    Returns (pose, tilt): the pose (x, y, z, yaw) and the 3x3 roll/pitch
    correction to apply to the scan before it (`apply`). Walking sways the
    lidar ~2 deg (sd) and the IMU's gravity reading is off by ~1 deg (sd)
    against the survey's own attitude: a degree at 2.5 m (the ceiling) is
    4 cm of horizontal shift, so the finest pass frees roll and pitch."""
    x, y, z, yaw = (float(v) for v in pose)
    R, t = rot_z(yaw), np.array([x, y, z])
    levels = sorted(cmap.grids, reverse=True) if resolutions is None else list(resolutions)
    for k, res in enumerate(levels):
        R, t = _refine_at(cmap, scan, R, t, res, iters, free_tilt and k == len(levels) - 1, z_fixed)
    yaw, tilt = _split_yaw(R)
    ang = math.degrees(math.acos(float(np.clip((np.trace(tilt) - 1.0) / 2.0, -1.0, 1.0))))
    if ang > MAX_TILT_FIX_DEG:
        # Throw the tilt away and redo the last level without it.
        R, t = _refine_at(cmap, scan, rot_z(yaw), t, levels[-1], iters, False, z_fixed)
        yaw, tilt = _split_yaw(R)
    return (float(t[0]), float(t[1]), float(t[2]), float(yaw)), tilt


# --- global initialisation ------------------------------------------------------------


@dataclass
class LocateResult:
    """`accepted` with the pose, or the reason not: "no_scan", "poor_fit",
    "ambiguous", "crowded" (most of the scan is occluders, `occluders`). `rival_ratio` is score / best rival's score (inf: no rival)."""

    accepted: bool
    reason: Optional[str]
    pose: Optional[tuple]
    fit: float
    score: float
    rival_score: float
    candidates: list
    seconds: float
    dynamic_share: float = 0.0
    matched_points: int = 0

    @property
    def rival_ratio(self) -> float:
        return self.score / self.rival_score if self.rival_score > 0 else math.inf


def _scan_height_offset(cmap: CloudMap, scan: np.ndarray) -> float:
    """The lidar's z in the map, from the floor under it in the scan and in the map."""
    f = estimate_floor(scan, below=-0.15)
    return cmap.floor_z - f if f is not None else cmap.floor_z + 0.45


def coarse_scores(cmap: CloudMap, scan: np.ndarray, xy: np.ndarray, yaws: np.ndarray, z: float,
                  chunk: int = 256) -> np.ndarray:
    """(len(xy), len(yaws)) mean likelihood-field value of `scan` at each pose.
    A point off the field scores 0 (the field is padded with a zero border and
    indices are clipped onto it). Flat int32 indices, in chunks of candidates:
    this is the whole-map search's inner loop."""
    fld = np.pad(cmap.field, 1)
    flat_field = fld.ravel()
    hi = np.array(fld.shape, dtype=np.int32) - 1
    out = np.zeros((len(xy), len(yaws)), dtype=np.float32)
    base = ((np.column_stack([xy, np.full(len(xy), z)]) - cmap.field_origin) / FIELD_CELL_M + 1.0).astype(np.float32)
    for k, yaw in enumerate(yaws):
        rp = (scan @ rot_z(float(yaw)).T / FIELD_CELL_M).astype(np.float32)
        for c in range(0, len(xy), chunk):
            f = np.floor(base[c:c + chunk, None, :] + rp[None, :, :]).astype(np.int32)
            np.clip(f, 0, hi, out=f)
            flat = (f[..., 0] * fld.shape[1] + f[..., 1]) * fld.shape[2] + f[..., 2]
            out[c:c + chunk, k] = flat_field[flat].mean(axis=1)
    return out


def _peaks(scores: np.ndarray, xy: np.ndarray, yaws: np.ndarray, most: int) -> list:
    order = np.argsort(scores, axis=None)[::-1]
    picked: list = []
    sep_yaw = math.radians(PEAK_SEP_DEG)
    for flat in order[: 50 * most]:
        i, k = np.unravel_index(flat, scores.shape)
        cand = (float(xy[i, 0]), float(xy[i, 1]), float(yaws[k]))
        if all(math.hypot(cand[0] - p[0], cand[1] - p[1]) > PEAK_SEP_M
               or abs(_wrap(cand[2] - p[2])) > sep_yaw for p in picked):
            picked.append(cand)
            if len(picked) == most:
                break
    return picked


def _is_rival(a, b) -> bool:
    return (math.hypot(a[0] - b[0], a[1] - b[1]) > RIVAL_DIST_M
            or abs(_wrap(a[3] - b[3])) > math.radians(RIVAL_YAW_DEG))


def locate(cmap: CloudMap, scan: np.ndarray, hint_xy: Optional[Sequence[float]] = None,
           radius_m: float = 3.0, step_m: float = GLOBAL_STEP_M,
           step_deg: float = GLOBAL_STEP_DEG, peaks: int = PEAKS,
           z_hint: Optional[float] = None) -> LocateResult:
    """Global initialisation at any heading: within `radius_m` of `hint_xy`
    (Set position's drag), or anywhere walkable on the map when no hint."""
    t0 = time.perf_counter()
    if len(scan) < 50:
        return LocateResult(False, "no_scan", None, 0.0, 0.0, 0.0, [], time.perf_counter() - t0)
    if hint_xy is None:
        xy = cmap.walkable_xy
    else:
        n = int(math.ceil(radius_m / step_m))
        g = np.arange(-n, n + 1) * step_m
        gx, gy = np.meshgrid(g, g, indexing="ij")
        keep = gx ** 2 + gy ** 2 <= radius_m ** 2
        xy = np.column_stack([gx[keep] + hint_xy[0], gy[keep] + hint_xy[1]])
    # `z_hint`: the lidar's height when it is known (a re-locate on a
    # staircase, where the floor under the scan is a step, not the map's floor).
    z0 = float(z_hint) if z_hint is not None else _scan_height_offset(cmap, scan)
    rel = scan[:, 2] + z0 - ground_under(cmap, z0)
    # See RANK_BAND_M: the search, and the ranking, leave out floor and ceiling.
    above = scan[(rel > RANK_BAND_M[0]) & (rel < RANK_BAND_M[1])]
    if len(above) < 50:
        above = scan
    coarse = above
    if len(coarse) > COARSE_MAX_POINTS:
        coarse = coarse[np.random.default_rng(1).choice(len(coarse), COARSE_MAX_POINTS, replace=False)]
    yaws = np.radians(np.arange(0.0, 360.0, step_deg))
    scores = coarse_scores(cmap, coarse, xy, yaws, z0)
    cands = []
    for cx, cy, cyaw in _peaks(scores, xy, yaws, peaks):
        p, tl = refine(cmap, scan, (cx, cy, z0, cyaw))
        cands.append((p, ndt_score(cmap, above, p, tilt=tl), tl))
    cands.sort(key=lambda c: -c[1])
    best, score, best_tilt = cands[0]
    rival = max((s for p, s, _ in cands[1:] if _is_rival(p, best)), default=0.0)
    # Judged without the occluders (crowds, 2026-12-03): `fit` over the kept
    # points, at least MIN_MATCHED of them on the map, and never with most of
    # the scan dropped -- a wrong place drops the static points that miss it.
    _, fit, n, share, seen, sfit = judge_points(cmap, scan, best, best_tilt)
    dt = time.perf_counter() - t0

    def res(ok, reason):
        return LocateResult(ok, reason, best, fit, score, rival, cands, dt, share, n)
    if share > MAX_DYNAMIC_SHARE:
        return res(False, "crowded")
    if n < max(MIN_MATCHED, int(math.ceil(MIN_MATCHED_SHARE * seen))):
        return res(False, "crowded" if share > 0.3 else "poor_fit")
    if fit < MIN_FIT or sfit < MIN_FIT:
        return res(False, "poor_fit")
    if rival > 0 and score < MIN_RIVAL_RATIO * rival:
        return res(False, "ambiguous")
    return res(True, None)


# --- tracking ---------------------------------------------------------------------------


def compose(pose: Sequence[float], step: Sequence[float]) -> tuple:
    """pose (x, y, z, yaw) followed by a step (dx, dy, dz, dyaw) in its own frame."""
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * step[0] - s * step[1], y + s * step[0] + c * step[1], z + step[2], _wrap(yaw + step[3]))


def relative(a: Sequence[float], b: Sequence[float]) -> tuple:
    """The step that takes pose a to pose b, in a's frame (inverse of compose)."""
    c, s = math.cos(a[3]), math.sin(a[3])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, b[2] - a[2], _wrap(b[3] - a[3]))


def step_in_sensor_frame(step: Sequence[float], mount: Sequence[float]) -> tuple:
    """A body step (dx, dy, dz, dyaw) -- base_link's, e.g. foot odometry's
    between two frames -- as the step of a sensor mounted at `mount` (x, y,
    yaw in base_link): mount^-1 . step . mount. A turn in place moves a
    sensor ahead of base_link along a chord; composing the body step with the
    sensor's pose as it is would put it that far off."""
    m = (float(mount[0]), float(mount[1]), 0.0, float(mount[2]))
    return relative(m, compose(step, m))


def beyond_map(cmap: CloudMap, pts_map: np.ndarray) -> np.ndarray:
    """Which map-frame points the map cannot contain whatever the pose: higher
    or lower than MAP_Z_BAND above its floor, or outside its extent (the
    likelihood field's box, the cloud's bounds plus ~0.5 m). They are not
    evidence either way: an exhibition hall's 8 m ceiling and the hall seen
    past the surveyed booth miss the map at the right pose too (2026-12-04:
    on rover-jetson they held every fit under 0.35 and nothing could be
    accepted)."""
    if len(pts_map) == 0:
        return np.zeros(0, dtype=bool)
    lo = cmap.field_origin[:2]
    hi = lo + np.array(cmap.field.shape[:2]) * FIELD_CELL_M
    out_xy = np.any((pts_map[:, :2] < lo) | (pts_map[:, :2] > hi), axis=1)
    return out_xy | ~in_volume(pts_map, cmap.floor_z, cmap.tall)


class Judged(NamedTuple):
    keep: np.ndarray
    fit: float
    matched: int
    dynamic_share: float
    seen: int
    structure_fit: float


# Fewer kept points than this between RANK_BAND_M: no structure to judge by.
MIN_STRUCTURE_POINTS = 50


def judge_points(cmap: CloudMap, scan: np.ndarray, pose: Sequence[float],
                 tilt: Optional[np.ndarray] = None):
    """(keep, fit, matched, dynamic_share) of a scan placed at `pose`: `keep`
    the points judged (inside the map's volume, `beyond_map`, and not
    occluders, `occluders`), `fit` the share of them on the map, `matched` how
    many that is, `dynamic_share` the share of the in-volume points dropped as
    occluders, and `seen` how many points were inside the volume: callers hold
    `matched` against MIN_MATCHED_SHARE of `seen`, not of the whole scan (65 %
    of the scan was beyond the booth map at the right pose on 2026-12-04), and
    against MIN_MATCHED absolute, so a pose that pushes most of the scan off
    the map cannot pass on a handful of points.

    `structure_fit` is the fit of the kept points between RANK_BAND_M above
    the floor -- walls and furniture, not floor and ceiling, which fit at any
    pose. Callers require it too: without the hall's misses a scan of
    somewhere else can reach MIN_FIT on its floor alone (0.70 overall, 0.48 on
    structure, test_locate_refuses_a_scan_of_somewhere_else). Under
    MIN_STRUCTURE_POINTS structure points it is 0: no evidence of where."""
    q = apply(scan, pose, tilt)
    ground = ground_under(cmap, pose[2])
    inside = ~beyond_map(cmap, q)
    keep = inside & ~occluders(cmap, q, ground)
    m = int(inside.sum())
    n = int(keep.sum())
    if n == 0:
        return Judged(keep, 0.0, 0, 1.0 if m else 0.0, m, 0.0)
    fit = fit_share(cmap, q[keep])
    rel = q[:, 2] - ground
    structure = keep & (rel > RANK_BAND_M[0]) & (rel < RANK_BAND_M[1])
    sfit = fit_share(cmap, q[structure]) if int(structure.sum()) >= MIN_STRUCTURE_POINTS else 0.0
    return Judged(keep, fit, int(round(fit * n)), 1.0 - n / m, m, sfit)


def constrained_directions(H: np.ndarray, ratio: float = DEGENERATE_RATIO,
                           lever_m: float = YAW_LEVER_M):
    """From the 6x6 NDT information H (tx, ty, tz, wx, wy, wz): the x/y/yaw
    marginal covariance C (3x3), the unit x/y directions (2x2, columns, as
    from eigh), which of them are strong, and whether yaw is.

    A translation direction is weak when its information is below `ratio` of
    the best-constrained one's -- along a single wall the scan carries none.
    Yaw is weak when its information times lever_m^2 is."""
    H = np.asarray(H, dtype=np.float64)
    scale = max(float(np.trace(H)), 1e-12)
    C6 = np.linalg.inv(H + np.eye(6) * scale * 1e-9)
    C = C6[np.ix_([0, 1, 5], [0, 1, 5])]
    info_xy = np.linalg.inv(C[:2, :2] + np.eye(2) * 1e-15)
    w, V = np.linalg.eigh(info_xy)
    top = max(float(w[-1]), 1e-12)
    strong = w >= ratio * top
    yaw_info = 1.0 / max(float(C[2, 2]), 1e-15)
    yaw_strong = yaw_info * lever_m * lever_m >= ratio * top
    return C, V, strong, bool(yaw_strong)


@dataclass
class TrackResult:
    """`accepted` with the pose to use, or `reason` (crowded, poor_fit, jump)
    and the prediction. `matched` is the raw match, before the weak directions
    were put back to the prediction; `weak` names them ("along" a unit vector,
    "yaw")."""

    accepted: bool
    pose: tuple            # the match (strong directions) if accepted, else the prediction
    predicted: tuple
    matched: tuple
    fit: float             # over the kept points
    jump_m: float
    jump_deg: float
    seconds: float
    tilt: np.ndarray = field(default_factory=lambda: np.eye(3))
    reason: Optional[str] = None
    dynamic_share: float = 0.0
    matched_points: int = 0
    weak: list = field(default_factory=list)
    cov: Optional[np.ndarray] = None   # x, y, yaw marginal (unitless NDT scale; see pose_covariance)
    axes: Optional[np.ndarray] = None  # (2, 2) unit x/y directions, columns
    strong: tuple = (True, True, True)  # per axis, and yaw


def _refused(reason, pred, matched, fit, jm, jd, t0, tilt, share, n, weak=None, cov=None):
    return TrackResult(False, pred, pred, matched, fit, jm, jd, time.perf_counter() - t0, tilt,
                       reason, share, n, weak or [], cov)


def _with_axes(tr: TrackResult, V, strong, yaw_strong) -> TrackResult:
    tr.axes = V
    tr.strong = (bool(strong[0]), bool(strong[1]), bool(yaw_strong))
    return tr


def track(cmap: CloudMap, scan: np.ndarray, predicted: Sequence[float],
          resolutions: Optional[Sequence[float]] = None, min_matched: int = MIN_MATCHED) -> TrackResult:
    """Refine the odometry prediction against the map, without the occluders.

    1. Occluders are found where the prediction puts the scan, and dropped;
       more than MAX_DYNAMIC_SHARE of them -> "crowded", prediction kept.
    2. The rest is refined; the occluders are judged again where the match
       puts the scan, and if that changed more than a few points, the finest
       level is refined again on the new set.
    3. Judged on the kept points: fewer than `min_matched` on the map ->
       "crowded" (or "poor_fit" when the scan is not mostly occluders), a fit
       below TRACK_MIN_FIT -> "poor_fit".
    4. Weak directions (`constrained_directions`) keep the prediction; the
       strong ones take the match. A correction that then moves the
       prediction more than TRACK_MAX_JUMP_M / _DEG -> "jump".
    A tracker that follows a wrong peak is how AMCL ends up confidently wrong,
    so every refusal keeps the prediction and says why."""
    t0 = time.perf_counter()
    pred = tuple(float(v) for v in predicted)
    eye = np.eye(3)
    floor_matched = int(min_matched)
    # Where to judge the occluders from: the prediction can be 0.3-0.5 m out,
    # and at that distance every wall point misses the map by more than
    # DYNAMIC_NEAR_M and would be dropped -- the very evidence of the error.
    # So one coarse pass on every point first (the 1 m cells and the robust
    # weights already shrug off most people), and the occluders from there.
    coarse = max(cmap.grids) if resolutions is None else max(resolutions)
    p0, _ = refine(cmap, scan, pred, resolutions=[coarse], iters=10, free_tilt=False)
    if math.hypot(p0[0] - pred[0], p0[1] - pred[1]) > TRACK_MAX_JUMP_M + coarse:
        p0 = pred
    q0 = apply(scan, p0)
    inside0 = ~beyond_map(cmap, q0)
    keep0 = inside0 & ~occluders(cmap, q0, ground_under(cmap, p0[2]))
    share0 = 1.0 - float(keep0.sum()) / max(int(inside0.sum()), 1) if len(scan) else 1.0
    min_matched = max(floor_matched, int(math.ceil(MIN_MATCHED_SHARE * int(inside0.sum()))))
    if share0 > MAX_DYNAMIC_SHARE:
        return _refused("crowded", pred, pred, 0.0, 0.0, 0.0, t0, eye, share0, 0)
    kept = scan[keep0]
    if len(kept) < min_matched:
        return _refused("crowded" if share0 > 0.3 else "poor_fit", pred, pred, 0.0, 0.0, 0.0, t0, eye,
                        share0, len(kept))
    p, tilt = refine(cmap, kept, p0, resolutions=resolutions, iters=10)
    keep, fit, n, share, seen, sfit = judge_points(cmap, scan, p, tilt)
    if np.count_nonzero(keep != keep0) > 0.05 * len(scan) and np.count_nonzero(keep) >= min_matched:
        finest = min(cmap.grids) if resolutions is None else min(resolutions)
        p, tilt = refine(cmap, scan[keep], p, resolutions=[finest], iters=6)
        keep, fit, n, share, seen, sfit = judge_points(cmap, scan, p, tilt)
    min_matched = max(floor_matched, int(math.ceil(MIN_MATCHED_SHARE * seen)))
    finest = min(cmap.grids) if resolutions is None else min(resolutions)
    q = apply(scan[keep], p, tilt)
    H, _ = _normal_equations(cmap, q, np.array(p[:3]), finest)
    if not np.any(H):
        return _refused("poor_fit", pred, p, fit, 0.0, 0.0, t0, tilt, share, n)
    C, V, strong, yaw_strong = constrained_directions(H)
    weak = ["along({:.2f},{:.2f})".format(V[0, k], V[1, k]) for k in range(2) if not strong[k]]
    if not yaw_strong:
        weak.append("yaw")
    d = np.array([p[0] - pred[0], p[1] - pred[1]])
    c = V.T @ d
    c[~strong] = 0.0
    d = V @ c
    dyaw = _wrap(p[3] - pred[3]) if yaw_strong else 0.0
    applied = (pred[0] + float(d[0]), pred[1] + float(d[1]), float(p[2]), _wrap(pred[3] + dyaw))
    jm = math.hypot(d[0], d[1])
    jd = abs(math.degrees(dyaw))
    share = float(share)
    reason = None
    if share > MAX_DYNAMIC_SHARE:
        reason = "crowded"
    elif n < min_matched:
        reason = "crowded" if share > 0.3 else "poor_fit"
    elif fit < TRACK_MIN_FIT or sfit < TRACK_MIN_STRUCTURE_FIT:
        reason = "poor_fit"
    elif jm > TRACK_MAX_JUMP_M or jd > TRACK_MAX_JUMP_DEG:
        reason = "jump"
    if reason is not None:
        tr = _refused(reason, pred, p, fit, jm, jd, t0, tilt, share, n, weak, C)
    else:
        tr = TrackResult(True, applied, pred, p, fit, jm, jd, time.perf_counter() - t0, tilt,
                         None, share, n, weak, C)
    return _with_axes(tr, V, strong, yaw_strong)


# What the published covariance may never go below (the accuracy measured on
# the office recordings, README: xy p95 3.9 cm, yaw p95 0.67 deg), and what a
# weak direction is given (odometry alone drifts ~0.5 m over a walk).
COV_FLOOR_M = 0.03
COV_FLOOR_DEG = 0.7
COV_WEAK_M = 0.5
COV_WEAK_DEG = 10.0


def pose_covariance(tr: TrackResult) -> np.ndarray:
    """x/y/yaw covariance (m^2, rad^2) to publish with an accepted track: the
    NDT marginal's shape along its axes (the information is unitless -- unit
    residual noise -- so the best axis is put at COV_FLOOR_M and the other
    scaled from it), floored at the measured accuracy, inflated as 1/fit^2 as
    `fit` drops, and COV_WEAK_* along a weak axis or yaw."""
    floor_xy, floor_yaw = COV_FLOOR_M ** 2, math.radians(COV_FLOOR_DEG) ** 2
    inflate = 1.0 / max(tr.fit, 0.2) ** 2
    big_xy, big_yaw = COV_WEAK_M ** 2, math.radians(COV_WEAK_DEG) ** 2
    if tr.cov is None or tr.axes is None:
        return np.diag([floor_xy * inflate, floor_xy * inflate, floor_yaw * inflate])
    C, V = np.asarray(tr.cov), np.asarray(tr.axes)
    var = np.array([float(V[:, k] @ C[:2, :2] @ V[:, k]) for k in range(2)])
    strong = np.array(tr.strong[:2])
    best = float(var[strong].min()) if np.any(strong) else 1.0
    out_v = np.where(strong, np.clip(var / max(best, 1e-30) * floor_xy, floor_xy, big_xy) * inflate, big_xy)
    out = np.zeros((3, 3))
    out[:2, :2] = V @ np.diag(out_v) @ V.T
    out[2, 2] = floor_yaw * inflate if tr.strong[2] else big_yaw
    return out
