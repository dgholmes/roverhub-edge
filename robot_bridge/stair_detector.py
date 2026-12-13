"""Find a staircase in a point cloud: the first riser, its heading, its steps (2026-12-12).

WHAT IT ANSWERS
---------------
Given one cloud in a GRAVITY-ALIGNED BODY FRAME (x forward, y left, z up,
z = 0 at base_link, the floor at `ground_z`), is there a flight of stairs in
it, and if so where does it start, which way does it climb, and how big are
its steps? Design: docs/superpowers/specs/2026-12-12-stairs-modes-detector-
alignment-design.md section 4.

The same core runs on a lidar frame (`lidar_cloud_to_body`) and on a depth
camera's cloud (`depth_to_points` + `camera_cloud_to_body`): only how the
points reach the body frame differs.

    up    stairs rising ahead. `edge_xy` is the bottom of the FIRST riser,
          on the floor the robot stands on.
    down  stairs falling away ahead, seen from the top. `edge_xy` is the
          drop edge: the nose of the TOP riser, at the robot's floor level.

`heading_rad` is always the ASCENT direction (the way z rises), so for "down"
it points back towards the robot.

HOW
---
1. A flight is, seen from the side, a sawtooth riding on a line of slope
   rise/run (25-45 deg). Floors, walls, people and handrails are not. A Hough
   vote over (heading, slope, intercept) of z - slope*u (u = along the
   heading) finds slabs of that slope; every heading is tried unless a prior
   narrows it, so stairs behind or beside the robot are found as well.
2. Each candidate slab is fitted with an explicit staircase profile (riser
   h, tread t, phase): a point counts if it lies within `tol_m` of a tread or
   a riser. A smooth ramp, a soffit or a handrail (parallel to the pitch but
   with no steps) explains few points this way and is rejected.
3. Steps are only "seen" where their points spread across (>= `min_step
   span`), so a wall cut by the slab, which is one line across, never counts.
4. The tread lattice z = z0 + k*h is tied to the ground: the first riser is
   where the lattice leaves the robot's floor. When the lowest step itself is
   out of view (a tilted lidar cannot see the floor at the robot's feet) the
   riser is extrapolated down the lattice, flagged, and the confidence cut.

5. Riser and tread are read off the lattice, not grid-searched: the tread
   from the repeat of riser faces along the heading (which also refines the
   heading to 0.25 deg), the riser from the median step between per-tread
   levels (a residual levelling tilt then costs ~tilt*t per step instead of
   accumulating over the flight). Harmonics fall outside the search ranges.
6. Gates: walls / people / poles (tall vertical runs per xy cell) and floors
   (big horizontal levels) are removed before the vote; >= 75 % of the slab
   must lie ON the profile and each step's points must be sharp (median
   distance <= 1.5 cm), which a ramp or a soffit at the same pitch is not.
7. No lattice but the floor ends with data below it: `detect_drop_edge`
   reports the top edge of a down flight as a robust (absolute-loss) line,
   confidence capped at 0.6.
8. `StairTracker` confirms a staircase only after 3 consistent frames in the
   odometry frame (rise / run within 5 cm, heading within 10 deg) and keeps
   it against a single rival frame.

Checked against the published best-fit lidar method (arXiv 2211.00610: step
= rise 0.11-0.30, run 0.15-0.45, slope 25-60 deg, >= 4 lines): this one is
narrower on purpose (riser 0.11-0.21, tread 0.20-0.38, pitch 20-50 deg,
>= 3 steps with >= 0.30 m across). Width from tread extent alone is poor in
that paper too; prefer the map prior's width when there is one.

WHAT IT CANNOT DO (be honest with whoever wires it in)
------------------------------------------------------
* One cloud, one staircase: the strongest flight in view. A second flight is
  found by calling again with a prior that points at it.
* A flight needs at least `min_steps` steps visible with real across-extent.
  Two or fewer steps (a kerb, a single step) are refused on purpose.
* Spiral and curved stairs, and open-riser stairs whose treads the sensor
  sees edge-on only, are out of scope.
* Seen from the top with a sensor pitched nose-down, the lower treads are at
  grazing incidence; "down" works when the treads are lit, and is otherwise
  found only with a prior.
* The ground height comes from the caller (mount z + body height) or from
  floor points near the robot. An error larger than half a riser moves the
  answer by a whole tread; `ground_observed` says which was used.

numpy only. NOT imported by the bridge at start-up: requirements.txt notes the
bridge imports no numpy at runtime, so whoever wires this in should import it
lazily (the stairs step), or accept numpy as a bridge dependency.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import List, Optional, Sequence, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Geometry bounds (spec section 4: risers 0.12-0.20 m, treads 0.22-0.35 m,
# 25-45 deg). The search runs a little wider so a flight at the edge of the
# range is measured, then judged against these.
RISER_RANGE_M = (0.12, 0.20)
TREAD_RANGE_M = (0.22, 0.35)
PITCH_RANGE_DEG = (25.0, 45.0)
# DetectorParams.min_riser_faces: a riser counts as seen face-on with at least
# this share of the best-seen riser's points (see _riser_face_run)
RISER_FACE_SHARE = 0.15
# detect_drop_edge(sensor_z=...): a return under the floor must be in sight
# past the floor's end, its ray crossing floor level at most this far before it
LOS_TOL_M = 0.15

# Body: Dobot X1 quad, 0.76 x 0.37 m.
BODY_LENGTH_M = 0.76
BODY_WIDTH_M = 0.37

Xy = Tuple[float, float]


# ---------------------------------------------------------------------------
# Getting a cloud into the gravity-aligned body frame.

def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotation_rpy(roll: float, pitch: float, yaw: float = 0.0) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(roll), the ROS convention (positive pitch is
    nose DOWN)."""
    return _rz(yaw) @ _ry(pitch) @ _rx(roll)


def roll_pitch_from_accel(accel: Sequence[float]) -> Tuple[float, float]:
    """(roll, pitch) in radians of a frame whose accelerometer reads `accel`
    at rest (any unit: g or m/s^2). An accelerometer reads the reaction to
    gravity, +z when level, so with R = Ry(pitch) Rx(roll) the reading is
    R^T (0, 0, 1) = (-sin p, cos p sin r, cos p cos r).

    Average over 0.5-1 s and drop samples far from 1 g (`average_accel`):
    one sample taken while walking is a footfall, not gravity."""
    ax, ay, az = (float(v) for v in accel)
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.hypot(ay, az))
    return roll, pitch


def average_accel(samples: np.ndarray, *, g: float = 1.0, max_dev: float = 0.15) -> Optional[np.ndarray]:
    """Mean of the accelerometer samples (rows of ax, ay, az) whose norm is
    within `max_dev` (fraction) of `g`; None when none qualify."""
    a = np.asarray(samples, dtype=float).reshape(-1, 3)
    if len(a) == 0:
        return None
    n = np.linalg.norm(a, axis=1)
    keep = np.abs(n - g) <= max_dev * g
    if not keep.any():
        return None
    return a[keep].mean(axis=0)


@dataclass(frozen=True)
class SensorMount:
    """A sensor's pose in base_link: translation (m) and roll/pitch/yaw (rad).

    lidar_mount.py is planar (x, y, yaw) because Nav2 is; a staircase needs
    the third dimension. On the X1 backpack the Mid-360S sits about 0.234 m
    ahead, 0.015 m left, pitched nose-down (about 20 deg in the 2026-12-11
    bag, measured from its own accelerometer -- the 5 deg in nav2_quad.yaml
    is from an earlier mount). Keep the tilt a measured config value."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def rotation(self) -> np.ndarray:
        return rotation_rpy(self.roll, self.pitch, self.yaw)

    def translation(self) -> np.ndarray:
        return np.array([self.x, self.y, self.z], dtype=float)


def _level_body_rotation(r_world_body: np.ndarray) -> np.ndarray:
    """Strip the yaw from a body attitude, keeping roll and pitch: the
    gravity-aligned frame that faces where the body faces."""
    yaw = math.atan2(r_world_body[1, 0], r_world_body[0, 0])
    return _rz(-yaw) @ r_world_body


def lidar_cloud_to_body(points: np.ndarray, mount: SensorMount, *,
                        sensor_accel: Optional[Sequence[float]] = None,
                        body_roll_pitch: Optional[Tuple[float, float]] = None) -> np.ndarray:
    """A raw sensor cloud (N x 3, the sensor's own frame) in the gravity-
    aligned body frame.

    The tilt comes from ONE of:
      sensor_accel     the sensor's own accelerometer (the Livox IMU), which
                       already includes the body's pitch AND the mount's
                       tilt; the mount's roll/pitch are then not used for
                       levelling, only to recover the body's heading.
      body_roll_pitch  the robot's IMU (DDS, or gRPC ori_body); the mount's
                       measured roll/pitch carry it to the sensor.
    Neither: the body is assumed level (stationary on a flat floor)."""
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    r_body_sensor = mount.rotation()
    if sensor_accel is not None:
        roll, pitch = roll_pitch_from_accel(sensor_accel)
        r_world_sensor = rotation_rpy(roll, pitch)  # yaw arbitrary (0)
        r_world_body = r_world_sensor @ r_body_sensor.T
    else:
        roll, pitch = body_roll_pitch if body_roll_pitch is not None else (0.0, 0.0)
        r_world_body = rotation_rpy(roll, pitch)
    r_level_body = _level_body_rotation(r_world_body)
    in_body = p @ r_body_sensor.T + mount.translation()
    return in_body @ r_level_body.T


def depth_to_points(depth: np.ndarray, fx: float, fy: float, cx: float, cy: float, *,
                    stride: int = 4, depth_scale: float = 1.0,
                    min_depth: float = 0.15, max_depth: float = 6.0) -> np.ndarray:
    """A depth image (H x W, metres after `depth_scale`) as points in the
    camera's OPTICAL frame (z forward, x right, y down), every `stride`-th
    pixel."""
    d = np.asarray(depth, dtype=float)[::stride, ::stride] * depth_scale
    h, w = d.shape
    vs, us = np.mgrid[0:h, 0:w]
    us = us * stride
    vs = vs * stride
    ok = np.isfinite(d) & (d >= min_depth) & (d <= max_depth)
    z = d[ok]
    x = (us[ok] - cx) / fx * z
    y = (vs[ok] - cy) / fy * z
    return np.column_stack([x, y, z])


# optical (z fwd, x right, y down) -> camera link (x fwd, y left, z up)
OPTICAL_TO_LINK = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def camera_cloud_to_body(points_optical: np.ndarray, mount: SensorMount, *,
                         body_roll_pitch: Optional[Tuple[float, float]] = None) -> np.ndarray:
    """A depth camera's optical-frame cloud in the gravity-aligned body frame.
    `mount` is the camera LINK's pose in base_link (x forward)."""
    p = np.asarray(points_optical, dtype=float).reshape(-1, 3) @ OPTICAL_TO_LINK.T
    return lidar_cloud_to_body(p, mount, body_roll_pitch=body_roll_pitch)


def remove_body(points: np.ndarray, *, length: float = BODY_LENGTH_M, width: float = BODY_WIDTH_M,
                margin: float = 0.12, z_range: Tuple[float, float] = (-1.0, 1.0)) -> np.ndarray:
    """Drop the robot's own returns (legs, backpack, head): a box round
    base_link."""
    p = np.asarray(points, dtype=float)
    inside = ((np.abs(p[:, 0]) <= length / 2 + margin) & (np.abs(p[:, 1]) <= width / 2 + margin)
              & (p[:, 2] >= z_range[0]) & (p[:, 2] <= z_range[1]))
    return p[~inside]


# ---------------------------------------------------------------------------
# Results.

@dataclass(frozen=True)
class StairPrior:
    """What the map expects, in the SAME body frame as the cloud.

    edge_xy      first riser midpoint (up) or top edge midpoint (down)
    heading_rad  ascent heading
    """

    edge_xy: Xy
    heading_rad: float
    riser_m: Optional[float] = None
    tread_m: Optional[float] = None
    width_m: Optional[float] = None
    direction: Optional[str] = None
    heading_window_deg: float = 20.0
    position_window_m: float = 1.2


@dataclass(frozen=True)
class PriorOffset:
    """Detection minus prior, in the prior's own axes."""

    along_m: float      # + = the detected edge is further up the flight
    lateral_m: float    # + = to the left of the prior's ascent direction
    heading_deg: float  # detected - prior, wrapped
    riser_m: Optional[float]
    agrees: bool
    reason: Optional[str]  # why not, when it does not


@dataclass(frozen=True)
class StairDetection:
    direction: str               # "up" | "down"
    edge_xy: Xy                  # see module doc
    edge_line: Tuple[Xy, Xy]     # the riser/edge line across the flight, left to right
    heading_rad: float           # ascent
    width_m: float
    riser_m: float
    tread_m: float
    steps_seen: int
    confidence: float            # 0..1
    residual_m: float            # RMS distance of the explained points to the profile
    ground_z: float
    ground_observed: bool
    edge_extrapolated_steps: int  # steps between the edge and the first one seen
    inlier_fraction: float
    support: float               # weighted count of points the profile explains (ranking only)
    points: np.ndarray = field(repr=False, compare=False)
    prior_offset: Optional[PriorOffset] = None

    @property
    def pitch_deg(self) -> float:
        return math.degrees(math.atan2(self.riser_m, self.tread_m))

    @property
    def bearing_rad(self) -> float:
        """Where the edge is, seen from base_link."""
        return math.atan2(self.edge_xy[1], self.edge_xy[0])

    @property
    def distance_m(self) -> float:
        return math.hypot(*self.edge_xy)


@dataclass(frozen=True)
class DetectorParams:
    max_range_m: float = 6.0
    min_range_m: float = 0.25
    voxel_m: float = 0.03
    max_points: int = 12000
    fit_points: int = 1000
    yaw_step_deg: float = 6.0      # the Hough's heading step (the lattice refines to 0.25 deg)
    hough_points: int = 3500       # points voted with (a random subset of the masked cloud)
    slope_deg: Tuple[float, float] = (20.0, 50.0)
    slope_step_deg: float = 2.0
    riser_search_m: Tuple[float, float] = (0.11, 0.21)
    tread_search_m: Tuple[float, float] = (0.20, 0.38)
    tol_m: float = 0.035
    sharp_m: float = 0.015         # median distance to the profile of a real step's points
    min_inlier_fraction: float = 0.75  # real flights 0.86-0.99 (2026-12-11 bag, synthetic); a ramp 0.64
    max_tread_tilt: float = 0.4    # tread points' climb along the tread / the flight's pitch (_tread_tilt)
    band_m: float = 0.13          # half-height of the slab round the midline
    candidates: int = 16
    refine: int = 3
    min_steps: int = 3
    min_step_span_m: float = 0.30  # across-extent for a step to count
    min_step_points: int = 6
    min_width_m: float = 0.45
    min_confidence: float = 0.25
    ground_search_m: float = 2.0
    ground_window_m: float = 0.06   # +0.03 slack: under the lowest riser (0.12), so tread 1 is never taken for the floor
    window_ahead_m: float = 4.5    # a prior's corridor reaches this far up (or down) the flight
    remove_body: bool = True
    drop_edge: bool = True
    drop_max_floor_m: float = 4.0  # the floor must be seen to end within this of the sensor
    drop_clear_m: float = 1.0      # nothing at or above floor level this far past the end
    drop_max_range_m: float = 15.0  # far returns count as "below": a stairwell's bottom is metres off
    # An UP flight must show this many consecutive risers with points on
    # their faces (mid-height, on the riser line); 0: off. The depth camera's
    # path (stair_camera.DEPTH_DETECTOR_PARAMS) sets it: on the 2026-11-20
    # PICT survey two upright faces a couch's height apart (its base and its
    # back, 0.65 m deep) fitted a 0.137 / 0.315 m lattice with 4 "steps",
    # every level explained by a face spanning two riser heights or a tread
    # corner. A camera looking at a real flight from its foot sees every
    # riser (the 11-20 terrace stair: 6 of 6). Off for the lidar: its sparse,
    # non-repetitive scan can miss a riser on a real flight.
    min_riser_faces: int = 0


# ---------------------------------------------------------------------------
# Small helpers.

_DEFAULT_DETECTOR_PARAMS = DetectorParams()  # frozen: one shared default is safe


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _voxel(points: np.ndarray, size: float) -> np.ndarray:
    if size <= 0 or len(points) == 0:
        return points
    keys = np.floor(points / size).astype(np.int64)
    keys -= keys.min(axis=0)
    span = keys.max(axis=0) + 1
    flat = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return points[np.sort(idx)]


def _subsample(points: np.ndarray, n: int, seed: int = 0) -> np.ndarray:
    if len(points) <= n:
        return points
    rng = np.random.default_rng(seed)
    return points[np.sort(rng.choice(len(points), n, replace=False))]


def tall_structure_mask(points: np.ndarray, *, cell_m: float = 0.10, gap_m: float = 0.15,
                        tall_m: float = 0.45) -> np.ndarray:
    """True for points on something tall and vertical: walls, people, poles,
    the legs of a table. Per xy cell, the points are split into runs at z gaps
    over `gap_m`; a run taller than `tall_m` is a vertical structure. A riser
    is at most ~0.2 m tall and a cell holds at most one, so steps survive."""
    p = np.asarray(points, dtype=float)
    if len(p) == 0:
        return np.zeros(0, bool)
    keys = np.floor(p[:, :2] / cell_m).astype(np.int64)
    cell = keys[:, 0] * 1_000_003 + keys[:, 1]
    order = np.lexsort((p[:, 2], cell))
    cs, zs = cell[order], p[order, 2]
    new_run = np.ones(len(cs), bool)
    new_run[1:] = (cs[1:] != cs[:-1]) | (np.diff(zs) > gap_m)
    run_id = np.cumsum(new_run) - 1
    starts = np.nonzero(new_run)[0]
    lo = zs[starts]
    hi = np.maximum.reduceat(zs, starts)
    tall_run = (hi - lo) > tall_m
    out = np.zeros(len(p), bool)
    out[order] = tall_run[run_id]
    return out


def large_plane_mask(points: np.ndarray, *, bin_m: float = 0.02, window_bins: int = 3,
                     cell_m: float = 0.2, min_cells: int = 40) -> np.ndarray:
    """True for points on a big horizontal surface: a floor or a landing
    (>= `min_cells` cells of `cell_m`, i.e. 1.6 m^2 by default). A tread is
    0.22-0.35 m deep, so a flight up to ~2.5 m wide keeps its treads; a floor
    stretched across the whole view would otherwise outvote the stairs in
    every slab that cuts it."""
    p = np.asarray(points, dtype=float)
    if len(p) == 0:
        return np.zeros(0, bool)
    zb = np.floor(p[:, 2] / bin_m).astype(np.int64)
    zb0 = zb.min()
    zb = zb - zb0
    cells = np.floor(p[:, :2] / cell_m).astype(np.int64)
    cell_id = cells[:, 0] * 1_000_003 + cells[:, 1]
    out = np.zeros(len(p), bool)
    nb = int(zb.max()) + 1
    flagged = np.zeros(nb, bool)
    for b in range(nb):
        lo, hi = b - window_bins // 2, b + window_bins // 2
        sel = (zb >= lo) & (zb <= hi)
        if sel.sum() < min_cells:
            continue
        if len(np.unique(cell_id[sel])) >= min_cells:
            flagged[b] = True
    out = flagged[zb]
    # a flagged level's own neighbours in z belong to it too
    near = np.zeros(nb, bool)
    for b in np.nonzero(flagged)[0]:
        near[max(0, b - 1):b + 2] = True
    return near[zb] | out


def estimate_ground_z(points: np.ndarray, *, guess: Optional[float] = None, radius_m: float = 2.0,
                      window_m: float = 0.10, min_points: int = 25) -> Optional[float]:
    """The floor's height near the robot: the densest horizontal level among
    points within `radius_m` (horizontally). With a `guess` (mount z + body
    height) only levels within `window_m` of it are considered; without, the
    lowest well-supported level below base_link. None when nothing qualifies:
    a tilted lidar sees no floor at its feet, and a robot at the top of a
    flight may see only the drop. Walls are left out: their feet would
    otherwise make a "floor" anywhere in the window when the real floor is
    out of view (a corridor, a stairwell)."""
    p = np.asarray(points, dtype=float)
    r = np.hypot(p[:, 0], p[:, 1])
    near = p[(r <= radius_m) & (r >= 0.3)]
    if len(near):
        near = near[~tall_structure_mask(near)]
    if guess is not None:
        near = near[np.abs(near[:, 2] - guess) <= window_m + 0.03]
    else:
        near = near[near[:, 2] < 0.0]
    if len(near) < min_points:
        return None
    bins = np.arange(near[:, 2].min() - 0.01, near[:, 2].max() + 0.02, 0.01)
    # fewer than 3 histogram bins (a noise-free floor): np.convolve "same"
    # would return 3 values for 2 bins and index past the edges
    if len(bins) < 4:
        return float(np.median(near[:, 2]))
    hist, edges = np.histogram(near[:, 2], bins=bins)
    smooth = np.convolve(hist, np.ones(3), mode="same")
    if guess is None:
        # the lowest level carrying at least 30 % of the best one
        ok = np.nonzero(smooth >= max(min_points, 0.3 * smooth.max()))[0]
        if len(ok) == 0:
            return None
        i = ok[0]
        while i + 1 < len(smooth) and smooth[i + 1] >= smooth[i]:
            i += 1
    else:
        # the supported level NEAREST the guess, not the densest: a riser
        # face right in front (its points spread evenly up the window) can
        # outnumber a floor seen only in a strip
        ok = np.nonzero(smooth >= min_points)[0]
        if len(ok) == 0:
            return None
        centres = (edges[:-1] + edges[1:]) / 2
        i = int(ok[np.argmin(np.abs(centres[ok] - guess))])
    lo, hi = edges[i] - 0.015, edges[i + 1] + 0.015
    sel = near[(near[:, 2] >= lo) & (near[:, 2] <= hi), 2]
    return float(np.median(sel)) if len(sel) else None


def _profile_distance(u: np.ndarray, z: np.ndarray, h: float, t: float, u0: float, z0: float):
    """Distance of each (u, z) to the staircase profile whose riser k stands at
    u0 + (k-1) t, from z0 + (k-1) h to z0 + k h, and whose tread k is level at
    z0 + k h between risers k and k+1. Also returns the column index k and
    whether the point is nearest a tread."""
    k = np.floor((u - u0) / t) + 1.0
    zt = z0 + k * h
    d_tread = np.abs(z - zt)
    ul = u0 + (k - 1.0) * t
    d_rl = np.hypot(u - ul, np.clip(z, zt - h, zt) - z)
    d_rr = np.hypot(u - (ul + t), np.clip(z, zt, zt + h) - z)
    d_riser = np.minimum(d_rl, d_rr)
    # a point nearest riser k+1 belongs to step k+1
    k_riser = np.where(d_rl <= d_rr, k, k + 1.0)
    is_tread = d_tread <= d_riser
    return np.minimum(d_tread, d_riser), np.where(is_tread, k, k_riser), is_tread


def _score(d: np.ndarray, w: np.ndarray, tol: float) -> float:
    return float(np.sum(w * np.clip(1.0 - (d / tol) ** 2, 0.0, None)))


@dataclass
class _Fit:
    h: float
    t: float
    u0: float
    z0: float
    score: float


def _hough(points: np.ndarray, weights: np.ndarray, yaws: np.ndarray, slopes: np.ndarray,
           band: float, cbin: float = 0.02):
    """Score every (yaw, slope, intercept) slab: summed weight of the points
    whose z - slope*u falls inside a window `2*band` high. Returns a list of
    (score, yaw, slope, c): per (yaw, slope) the two best windows at least
    two window-heights apart (a soffit or a second flight can sit at the same
    slope as the stairs). All slopes of one heading are binned in one go."""
    pts = np.asarray(points, dtype=np.float32)
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    slopes32 = np.asarray(slopes, dtype=np.float32)
    win = max(1, int(round(2 * band / cbin)))
    n_s = len(slopes)
    rows = np.arange(n_s)
    w_tiled = np.tile(weights, n_s)
    out = []
    for yaw in yaws:
        u = x * np.float32(math.cos(yaw)) + y * np.float32(math.sin(yaw))
        c = z[None, :] - slopes32[:, None] * u[None, :]
        lo = c.min(axis=1)
        idx = ((c - lo[:, None]) * np.float32(1.0 / cbin)).astype(np.int64)
        nb = int(idx.max()) + 1
        if nb < win:
            continue
        hist = np.bincount((idx + rows[:, None] * nb).ravel(), weights=w_tiled,
                           minlength=n_s * nb).reshape(n_s, nb)
        cs = np.zeros((n_s, nb + 1))
        np.cumsum(hist, axis=1, out=cs[:, 1:])
        sums = cs[:, win:] - cs[:, :-win]
        first = np.argmax(sums, axis=1)
        cols = np.arange(sums.shape[1])
        masked = np.where(np.abs(cols[None, :] - first[:, None]) > win * 2, sums, -1.0)
        second = np.argmax(masked, axis=1)
        for i_s in range(n_s):
            for j, val in ((first[i_s], sums[i_s, first[i_s]]), (second[i_s], masked[i_s, second[i_s]])):
                if val > 0:
                    out.append((float(val), float(yaw), float(slopes[i_s]),
                                float(lo[i_s]) + (j + win / 2) * cbin))
    return out


def _pick_candidates(votes, n: int, yaw_sep: float, slope_sep: float, c_sep: float):
    """The `n` best slabs, no two alike in heading, slope AND intercept."""
    votes = sorted(votes, key=lambda v: -v[0])
    chosen = []
    for v in votes:
        if all(abs(_wrap(v[1] - c[1])) > yaw_sep or abs(math.atan(v[2]) - math.atan(c[2])) > slope_sep
               or abs(v[3] - c[3]) > c_sep for c in chosen):
            chosen.append(v)
        if len(chosen) >= n:
            break
    return chosen


def _across_extent(v: np.ndarray, *, bin_m: float = 0.05, gap_m: float = 0.20) -> Tuple[float, float]:
    """The contiguous run of `v` (gaps up to `gap_m`) holding the most points."""
    if len(v) == 0:
        return 0.0, 0.0
    vs = np.sort(v)
    breaks = np.nonzero(np.diff(vs) > gap_m)[0]
    starts = np.concatenate([[0], breaks + 1])
    ends = np.concatenate([breaks + 1, [len(vs)]])
    sizes = ends - starts
    i = int(np.argmax(sizes))
    run = vs[starts[i]:ends[i]]
    lo, hi = np.percentile(run, [2, 98]) if len(run) >= 10 else (run[0], run[-1])
    return float(lo), float(hi)


# ---------------------------------------------------------------------------
# The detector.

def detect_stairs(points: np.ndarray, *, ground_z: Optional[float] = None,
                  prior: Optional[StairPrior] = None,
                  params: DetectorParams = _DEFAULT_DETECTOR_PARAMS,
                  sensor_xy: Xy = (0.0, 0.0), sensor_z: Optional[float] = None) -> Optional[StairDetection]:
    """The strongest staircase in `points` (N x 3, gravity-aligned body
    frame), or None.

    ground_z   the floor's height in this frame (-(base_link height)); refined
               from floor points near the robot when they are seen, and
               estimated from them when None.
    prior      the map's staircase in this frame: narrows the heading and
               riser search, limits where the edge may be, and fills
               `prior_offset` (confirm / disagree).
    sensor_xy  where the sensor is, for the range limits (the lidar is ahead
               of base_link).
    sensor_z   its height in this frame, or None: the drop edge's line-of-sight
               check (detect_drop_edge)."""
    prm = params
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    p = p[np.all(np.isfinite(p), axis=1)]
    if prm.remove_body:
        p = remove_body(p)
    p_drop = p
    r = np.hypot(p[:, 0] - sensor_xy[0], p[:, 1] - sensor_xy[1])
    p = p[(r >= prm.min_range_m) & (r <= prm.max_range_m)]
    if len(p) < 50:
        return None

    observed = estimate_ground_z(p, guess=ground_z, radius_m=prm.ground_search_m,
                                 window_m=prm.ground_window_m)
    g = observed if observed is not None else ground_z
    if g is None:
        return None
    ground_observed = observed is not None
    # without a ground height from the mount, the "floor" may be the first
    # tread: a nose-down lidar cannot see the floor at its feet, and the
    # lowest level in view at the foot of a flight IS tread 1 (2026-12-11 bag:
    # 0.15 m above the floor the same robot stood on later). Trust it less.
    ground_given = ground_z is not None

    p = p[(p[:, 2] >= g - 3.0) & (p[:, 2] <= g + 3.0)]
    p = _voxel(p, prm.voxel_m)
    # walls, people and poles carry no steps; they only blur the vote
    p = p[~tall_structure_mask(p)]
    p = p[~large_plane_mask(p)]
    if prior is not None:
        # only the prior's corridor: from behind its edge to past the top of
        # a long flight, a margin either side. After the masks, which need
        # the surroundings to tell a wall or a floor.
        p = p[prior_window_mask(p, prior, prm)]
    p = _subsample(p, prm.max_points)
    if len(p) < 50:
        return None
    # weight by range so the near floor and walls do not outvote a distant
    # flight just by being closer (lidar density falls with range squared)
    rr = np.hypot(p[:, 0] - sensor_xy[0], p[:, 1] - sensor_xy[1])
    w = np.clip(rr, 0.5, 4.0) ** 2
    w = w / w.mean()

    slopes = np.tan(np.radians(np.arange(prm.slope_deg[0], prm.slope_deg[1] + 1e-9, prm.slope_step_deg)))
    if prior is not None:
        half = math.radians(prior.heading_window_deg)
        yaws = prior.heading_rad + np.arange(-half, half + 1e-9, math.radians(prm.yaw_step_deg / 2))
    else:
        yaws = np.radians(np.arange(0.0, 360.0, prm.yaw_step_deg))
    hp = _subsample(np.column_stack([p, w]), prm.hough_points, seed=4)
    votes = _hough(hp[:, :3], hp[:, 3], yaws, slopes, prm.band_m * 0.75)
    cands = _pick_candidates(votes, prm.candidates, math.radians(8.0), math.radians(5.0), 0.3)

    # rank the slabs by periodic structure: levels repeating in z (treads)
    # and faces repeating along the heading (risers), times their mass
    riser_hint = prior.riser_m if prior is not None else None
    ranked = []
    for _, yaw, slope, c in cands:
        u, v, z, ww = _slab(p, w, yaw, slope, c, prm.band_m)
        if len(u) < 40:
            continue
        sub = _subsample(np.column_stack([u, z, ww]), 800, seed=2)
        rz, _, _ = _best_period(sub[:, 1], sub[:, 2], _riser_grid(prm, riser_hint), coarse=2, binned=True)
        ru, _, _ = _best_period(sub[:, 0], sub[:, 2], _tread_grid(prm, None), coarse=4, binned=True)
        ranked.append((float(ww.sum()) * rz * ru, yaw, slope, c, None))
    ranked.sort(key=lambda r: -r[0])

    best: Optional[StairDetection] = None
    for _, yaw, slope, c, _ in ranked[:prm.refine]:
        det = _evaluate(p, w, yaw, slope, c, g, ground_observed, prm, prior)
        if det is not None and not ground_given:
            det = replace(det, confidence=det.confidence * 0.7)
        if det is not None and (best is None or _rank(det) > _rank(best)):
            best = det
    lattice_ok = best is not None and best.confidence >= prm.min_confidence
    if lattice_ok and best.direction == "up":
        return best
    drop = None
    if prm.drop_edge:
        far = np.hypot(p_drop[:, 0] - sensor_xy[0], p_drop[:, 1] - sensor_xy[1])
        p_drop = _voxel(p_drop[(far >= prm.min_range_m) & (far <= prm.drop_max_range_m)], prm.voxel_m)
        drop = detect_drop_edge(p_drop, g, ground_observed=ground_observed, prior=prior, params=prm,
                                sensor_xy=sensor_xy, sensor_z=sensor_z)
    if lattice_ok:
        # going down the lattice measures the steps well but places the top
        # edge less well (the top riser faces away from the sensor, synthetic
        # 0-0.2 m off); where the floor's end is seen too, it places the edge
        if (drop is not None and abs(_wrap(drop.heading_rad - best.heading_rad)) <= math.radians(10.0)
                and math.hypot(drop.edge_xy[0] - best.edge_xy[0], drop.edge_xy[1] - best.edge_xy[1]) <= 0.4):
            offset = None if prior is None else _prior_offset(drop.edge_xy, best.heading_rad, best.riser_m, prior)
            return replace(best, edge_xy=drop.edge_xy, edge_line=drop.edge_line, prior_offset=offset)
        return best
    # no step lattice: a drop edge seen from the top is still worth reporting
    if drop is not None and drop.confidence >= prm.min_confidence:
        return drop
    return None


def prior_window_mask(points: np.ndarray, prior: StairPrior, prm: DetectorParams = _DEFAULT_DETECTOR_PARAMS) -> np.ndarray:
    """True for points in the prior's search corridor: along its ascent
    heading from `position_window_m` before its edge to `window_ahead_m`
    past it (behind it, for a flight going down), and across, half its width
    (or 0.7 m) plus `position_window_m`."""
    p = np.asarray(points, dtype=float)
    ch, sh = math.cos(prior.heading_rad), math.sin(prior.heading_rad)
    dx, dy = p[:, 0] - prior.edge_xy[0], p[:, 1] - prior.edge_xy[1]
    along = dx * ch + dy * sh
    across = -dx * sh + dy * ch
    half = (prior.width_m or 1.4) / 2 + prior.position_window_m
    reach = prm.window_ahead_m + prior.position_window_m
    if prior.direction == "down":
        ok_along = (along >= -reach) & (along <= prior.position_window_m)
    elif prior.direction == "up":
        ok_along = (along >= -prior.position_window_m) & (along <= reach)
    else:
        ok_along = np.abs(along) <= reach
    return ok_along & (np.abs(across) <= half)


def _robust_line(xy: np.ndarray, tol: float = 0.05, iters: int = 200, seed: int = 0):
    """A line through 2-D points: RANSAC on pairs, then least absolute
    deviations by reweighting. Returns (point, unit direction, inlier mask)."""
    rng = np.random.default_rng(seed)
    n = len(xy)
    best_inl = None
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        d = xy[j] - xy[i]
        norm = float(np.hypot(*d))
        if norm < 0.1:
            continue
        nrm = np.array([-d[1], d[0]]) / norm
        inl = np.abs((xy - xy[i]) @ nrm) <= tol
        if best_inl is None or inl.sum() > best_inl.sum():
            best_inl = inl
    if best_inl is None or best_inl.sum() < 2:
        return None
    q = xy[best_inl]
    wts = np.ones(len(q))
    centre, direction = q.mean(axis=0), np.array([1.0, 0.0])
    for _ in range(10):
        centre = (q * wts[:, None]).sum(0) / wts.sum()
        cov = ((q - centre) * wts[:, None]).T @ (q - centre)
        evals, evecs = np.linalg.eigh(cov)
        direction = evecs[:, 1]
        resid = np.abs((q - centre) @ np.array([-direction[1], direction[0]]))
        wts = 1.0 / np.maximum(resid, 0.005)   # IRLS towards an L1 fit
    nrm = np.array([-direction[1], direction[0]])
    inl = np.abs((xy - centre) @ nrm) <= tol
    return centre, direction, inl


def detect_drop_edge(points: np.ndarray, ground_z: float, *, ground_observed: bool = True,
                     prior: Optional[StairPrior] = None, params: DetectorParams = _DEFAULT_DETECTOR_PARAMS,
                     sensor_xy: Xy = (0.0, 0.0), az_bin_deg: float = 2.0,
                     sensor_z: Optional[float] = None) -> Optional[StairDetection]:
    """Where the robot's floor ends with nothing at or above floor level
    after it: the top edge of a flight going down, as a line.

    WHY NOT THE TREADS. Seen from the floor above, a nose-down Mid-360S
    (20 deg on the X1 backpack: lowest forward ray ~-25..-27 deg levelled)
    never lands on a flight steeper than its lowest ray: a ray that clears the
    top nose descends more slowly than the noses do, so it passes over every
    tread and ends on the floor at the bottom or the stairwell's far wall,
    metres away (tests/stair_synth.py sweep, 2026-12-12 round 2; the PICT
    flights are 29 deg). The step lattice is therefore not available going
    down until the body pitches onto the flight, and the edge is all there is.

    Per azimuth bin round the sensor: the last floor return (`r_f`) is an edge
    sample when, beyond it in that bin, nothing lies at floor level or above
    within `clear_m` (a wall, a railing, a person, or the floor carrying on
    after a dark patch), and there IS evidence of a drop: a return below the
    floor (any range: the bottom of a stairwell is 3-10 m off) or no return at
    all. The floor must be seen to end inside `max_floor_m`; a floor the lidar
    loses at grazing range is not an edge. A robust (absolute-loss) line
    through the samples is the edge.

    With `sensor_z` (the sensor's height in this frame) a return below the
    floor counts only when the sensor could SEE it past the floor's end: its
    ray crosses floor level no nearer than LOS_TOL_M before the last floor
    return in that bin. A shiny floor or a window shows the depth camera
    points metres "under" a floor it is still seeing beyond them (2026-11-20
    PICT survey: 202 returns 0.4-0.7 m under the office floor 1.6-1.9 m
    ahead, with floor carrying on to 2.3 m: a 2.2 m wide drop edge that is
    not there). Line of sight rules that out for any sensor; None skips it.

    Its nearest observable distance is set by the lidar's blind patch: the
    floor is first seen ~1.3 m ahead of base_link (20 deg mount, 0.57 m up),
    so the edge is found from 1.5 m back or more, not from closer.

    Riser and tread are measured only when lower treads repeat in z right
    below the edge (a body pitched onto the flight); otherwise they are the
    prior's, or NaN without one, and `steps_seen` is 0. Confidence: at most
    0.6, at most 0.45 with no prior to agree with."""
    prm = params
    p = np.asarray(points, dtype=float)
    if len(p) < 50:
        return None
    dx, dy = p[:, 0] - sensor_xy[0], p[:, 1] - sensor_xy[1]
    r = np.hypot(dx, dy)
    az = np.arctan2(dy, dx)
    # a wall crossing floor height (a stairwell's side wall runs from the
    # bottom of the flight to the ceiling) is not floor
    on_floor = (np.abs(p[:, 2] - ground_z) <= 0.04) & ~tall_structure_mask(p)
    above = p[:, 2] > ground_z + 0.04
    below = p[:, 2] < ground_z - 0.10
    # a drop, not a dip or one step down: two risers or more under the floor
    deep = p[:, 2] < ground_z - 0.30
    if on_floor.sum() < 20:
        return None
    n_bins = int(round(360.0 / az_bin_deg))
    ab = np.floor((az + math.pi) / math.radians(az_bin_deg)).astype(int) % n_bins
    # per bin: the farthest floor return within max_floor_m
    floor_sel = on_floor & (r <= prm.drop_max_floor_m)
    r_f = np.full(n_bins, -1.0)
    np.maximum.at(r_f, ab[floor_sel], r[floor_sel])
    n_f = np.bincount(ab[floor_sel], minlength=n_bins)
    i_f = np.full(n_bins, -1, dtype=np.int64)
    hit = floor_sel & (r >= r_f[ab] - 1e-9)
    i_f[ab[hit]] = np.nonzero(hit)[0]
    edge, evidence = [], []
    for b in np.nonzero((n_f >= 3) & (r_f > 0))[0]:
        in_b = ab == b
        beyond = in_b & (r > r_f[b] + 0.03)
        # something at or above floor level just past the end, or standing at
        # or just before it (a wall the floor is glimpsed past), with nothing
        # below the floor there: a wall, a step up, a person -- not a drop. A
        # stairwell's side wall seen past the edge carries on below the floor,
        # so it does not count.
        blocked = np.any(beyond & ~below & (r <= r_f[b] + prm.drop_clear_m)) or np.any(
            in_b & above & (r >= r_f[b] - 0.3) & (r <= r_f[b] + 0.15))
        if blocked and not np.any(beyond & below & (r <= r_f[b] + prm.drop_clear_m + 1.0)):
            continue
        # the floor coming back a little further on (a dark tile, a mat)
        if np.any(beyond & on_floor & (r <= r_f[b] + 2.0)):
            continue
        deep_b = beyond & deep
        if sensor_z is not None and np.any(deep_b):
            h = sensor_z - ground_z
            if h > 0.05:
                # where the ray to each deep return crosses floor level
                cross = r * h / np.maximum(h + (ground_z - p[:, 2]), 1e-6)
                deep_b &= cross >= r_f[b] - LOS_TOL_M
        n_below = int(np.sum(deep_b))
        if n_below == 0 and np.any(beyond):
            continue  # far returns at floor level, above it, or only just under it: not a drop
        edge.append(p[i_f[b], :2])
        evidence.append(1.0 if n_below else 0.5)
    if len(edge) < 5:
        return None
    exy = np.array(edge)
    ev = np.array(evidence)
    if prior is not None:
        near = np.hypot(exy[:, 0] - prior.edge_xy[0], exy[:, 1] - prior.edge_xy[1]) <= prior.position_window_m
        exy, ev = exy[near], ev[near]
        if len(exy) < 5:
            return None
    fitted = _robust_line(exy)
    if fitted is None:
        return None
    centre, direction, inl = fitted
    if inl.sum() < 5:
        return None
    # with no map to say a flight is here, "nothing came back" alone is not
    # a drop (a black floor, glass, a far doorway): most of the edge must
    # have returns well below the floor past it
    if prior is None and float(np.mean(ev[inl])) < 0.75:
        return None
    along = (exy[inl] - centre) @ direction
    lo, hi = float(np.percentile(along, 2)), float(np.percentile(along, 98))
    width = hi - lo
    if width < prm.min_width_m * 0.8:
        return None
    mid = centre + direction * (lo + hi) / 2
    nrm = np.array([-direction[1], direction[0]])
    if float((mid - np.asarray(sensor_xy)) @ nrm) < 0:
        nrm = -nrm                        # points away from the robot: the descent
    descent = math.atan2(nrm[1], nrm[0])
    heading = _wrap(descent + math.pi)  # ascent points back at the robot
    if prior is not None and abs(_wrap(heading - prior.heading_rad)) > math.radians(prior.heading_window_deg):
        return None
    # lower treads right under the edge (seen only with the body pitched
    # onto the flight): measure the step if they repeat in z
    rel = p[:, :2] - mid
    dist = rel @ nrm
    lat = rel @ direction
    corridor = below & (dist > 0.0) & (dist < 1.5) & (np.abs(lat) <= width / 2)
    riser, tread, steps = math.nan, math.nan, 0
    if corridor.sum() >= 15:
        dd, zz = dist[corridor], p[corridor, 2] - ground_z
        s = float(np.median(-zz / np.maximum(dd, 0.05)))
        pitch = math.degrees(math.atan(s)) if s > 0 else 0.0
        if prm.slope_deg[0] - 5 <= pitch <= prm.slope_deg[1] + 10:
            rz, h, _ = _best_period(zz, np.ones(len(zz)), _riser_grid(prm, prior.riser_m if prior else None))
            if rz >= 0.5:
                riser, tread = h, h / s
                steps = int(round(float(-zz.min()) / h))
    if not steps and prior is not None and prior.riser_m is not None:
        riser = prior.riser_m
        tread = prior.tread_m if prior.tread_m is not None else math.nan
    n_in = int(inl.sum())
    conf = 0.2 + 0.02 * n_in + (0.15 if steps else 0.0)
    conf *= 0.5 + 0.5 * float(np.mean(ev[inl]))   # "nothing came back" is weaker than "it came back below"
    conf = min(0.6 if prior is not None else 0.45, conf)
    if not ground_observed:
        conf *= 0.85
    a = mid + direction * hi
    b = mid + direction * lo
    # left / right as seen climbing (ascent heading)
    left, right = (a, b) if float((a - b) @ np.array([-math.sin(heading), math.cos(heading)])) > 0 else (b, a)
    offset = None
    if prior is not None:
        offset = _prior_offset((float(mid[0]), float(mid[1])), heading, riser, prior)
        if prior.direction is not None and prior.direction != "down":
            conf *= 0.5
    return StairDetection(
        direction="down", edge_xy=(float(mid[0]), float(mid[1])),
        edge_line=((float(left[0]), float(left[1])), (float(right[0]), float(right[1]))),
        heading_rad=float(heading), width_m=float(width), riser_m=float(riser), tread_m=float(tread),
        steps_seen=steps, confidence=float(conf),
        residual_m=float(np.mean(np.abs((exy[inl] - centre) @ nrm))), ground_z=float(ground_z),
        ground_observed=ground_observed, edge_extrapolated_steps=0, inlier_fraction=float(inl.mean()),
        support=float(n_in), points=np.column_stack([exy[inl], np.full(n_in, ground_z)]), prior_offset=offset)


def _rank(det: "StairDetection") -> Tuple[float, float]:
    """Confidence first (to a tenth), then how much of the cloud the profile
    explains: a harmonic alias (2/3 of the true riser, same pitch) can score
    as confident as the truth but explains less."""
    return round(det.confidence, 1), det.support


def _slab(p: np.ndarray, w: np.ndarray, yaw: float, slope: float, c: float, band: float):
    cy, sy = math.cos(yaw), math.sin(yaw)
    u = p[:, 0] * cy + p[:, 1] * sy
    sel = np.abs(p[:, 2] - slope * u - c) <= band
    v = -p[sel, 0] * sy + p[sel, 1] * cy
    return u[sel], v, p[sel, 2], w[sel]


def _riser_grid(prm: DetectorParams, hint: Optional[float]) -> np.ndarray:
    lo, hi = prm.riser_search_m
    if hint is not None:
        lo, hi = max(lo, hint - 0.03), min(hi, hint + 0.03)
    return np.arange(lo, hi + 1e-9, 0.0025)


def _tread_grid(prm: DetectorParams, hint: Optional[float]) -> np.ndarray:
    lo, hi = prm.tread_search_m
    if hint is not None:
        lo, hi = max(lo, hint - 0.05), min(hi, hint + 0.05)
    return np.arange(lo, hi + 1e-9, 0.0025)


def _coherence(values: np.ndarray, w: np.ndarray, periods: np.ndarray):
    """How strongly `values` repeat with each period (0..1: the weighted mean
    resultant length of values/period on the circle), and where: the phase
    as a fraction of the period."""
    ang = (2.0 * math.pi) * values[None, :] / periods[:, None]
    cs = np.cos(ang) @ w
    sn = np.sin(ang) @ w
    total = float(w.sum()) or 1.0
    return np.hypot(cs, sn) / total, (np.arctan2(sn, cs) / (2.0 * math.pi)) % 1.0


def _binned(values: np.ndarray, w: np.ndarray, bin_m: float = 0.004) -> Tuple[np.ndarray, np.ndarray]:
    """The weighted values pooled into `bin_m` bins (centre, summed weight):
    a coherence over a few hundred bins instead of every point costs a
    fraction and moves a phase by at most bin_m / 2."""
    if len(values) == 0:
        return values, w
    lo = float(values.min())
    idx = ((values - lo) / bin_m).astype(np.int64)
    sums = np.bincount(idx, weights=w)
    keep = np.nonzero(sums)[0]
    return lo + (keep + 0.5) * bin_m, sums[keep]


def _best_period(values: np.ndarray, w: np.ndarray, periods: np.ndarray, *,
                 coarse: int = 1, binned: bool = False) -> Tuple[float, float, float]:
    """(coherence, period, phase) of the most coherent period. Harmonics of a
    period in range fall out of range (a riser of 0.11-0.21 m has its half
    below 0.11), so the argmax is not an alias of the truth.

    coarse > 1 searches every `coarse`-th period first, then the fine grid
    round the best; `binned` pools the values first (_binned)."""
    if binned:
        values, w = _binned(values, w)
    if coarse > 1 and len(periods) > 3 * coarse:
        r, _ = _coherence(values, w, periods[::coarse])
        i = int(np.argmax(r)) * coarse
        periods = periods[max(0, i - coarse):i + coarse + 1]
    r, ph = _coherence(values, w, periods)
    i = int(np.argmax(r))
    return float(r[i]), float(periods[i]), float(ph[i])


def _estimate_lattice(u, v, z, w, yaw: float, slope: float, prm: DetectorParams,
                      riser_hint: Optional[float]) -> Optional[Tuple["_Fit", float]]:
    """Riser from the repeat of levels in z, tread and the exact heading from
    the repeat of faces along the heading, phases from both: the staircase
    lattice, read off the slab without a grid search over profiles."""
    sub = _subsample(np.column_stack([u, v, z, w]), prm.fit_points, seed=3)
    su, sv, sz, sw = sub[:, 0], sub[:, 1], sub[:, 2], sub[:, 3]
    rz, h, phz = _best_period(sz, sw, _riser_grid(prm, riser_hint), binned=True)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x = su * cy - sv * sy
    y = su * sy + sv * cy
    ts = _tread_grid(prm, None)
    # only treads that make a plausible pitch with this riser
    pitch = np.degrees(np.arctan2(h, ts))
    ts = ts[(pitch >= prm.slope_deg[0] - 2) & (pitch <= prm.slope_deg[1] + 2)]
    if len(ts) == 0:
        return None
    # the heading to 0.25 deg, coarse to fine: 1 deg steps over +-4, then
    # the quarter degrees round the best (a 1 deg error shifts the faces of a
    # 1.2 m wide flight by 1 cm, well inside the coherence peak)
    best = None
    for grid in (np.arange(-4.0, 4.01, 1.0), None):
        if grid is None:
            grid = best[3] + np.arange(-0.75, 0.76, 0.25)
        for dyaw_deg in grid:
            dyaw = math.radians(float(dyaw_deg))
            uu = x * math.cos(yaw + dyaw) + y * math.sin(yaw + dyaw)
            ru, t, phu = _best_period(uu, sw, ts, coarse=4, binned=True)
            if best is None or ru > best[0]:
                best = (ru, t, phu, float(dyaw_deg))
    ru, t, phu, dyaw_deg = best
    yaw_b = float(yaw + math.radians(dyaw_deg))
    uu = x * math.cos(yaw_b) + y * math.sin(yaw_b)
    u0 = phu * t
    # the riser from the levels themselves: per tread, its height (where the
    # tread is lit, else the top of the riser below it, which is all a sensor
    # under the nose line sees), then the median step between neighbours. A
    # residual tilt of the levelling moves each level by ~tilt * t only, where
    # a fit of z over the whole flight would accumulate it.
    levels = _tread_levels(uu, sz, t, u0)
    if len(levels) >= 3:
        js = np.array([j for j, _ in levels], dtype=float)
        ls = np.array([lv for _, lv in levels])
        slopes_ = [(ls[b] - ls[a]) / (js[b] - js[a]) for a in range(len(js)) for b in range(a + 1, len(js))]
        h_lv = float(np.median(slopes_))
        if prm.riser_search_m[0] <= h_lv <= prm.riser_search_m[1]:
            h = h_lv
            z0 = float(np.median(ls - (js + 1) * h))
            # the riser phase can lock half a tread off (onto the shadow edge
            # of a lit tread): try both, and the neighbouring pairings
            fits = []
            for du in (0.0, t / 2):
                for dz in (-h, 0.0, h):
                    d, _, _ = _profile_distance(uu, sz, h, t, u0 + du, z0 + dz)
                    fits.append(_Fit(h, t, u0 + du, z0 + dz, _score(d, sw, prm.tol_m)))
            fit = max(fits, key=lambda f: f.score)
            return _polish(uu, sz, sw, fit, prm), yaw_b
    z0 = phz * h
    # pair risers with levels: shift z0 by whole risers until the profile's
    # midline sits where the points are
    s = h / t
    cmed = float(np.median(sz - s * uu))
    m = round((cmed - (z0 + h / 2 - s * u0)) / h)
    z0 += m * h
    d, _, _ = _profile_distance(uu, sz, h, t, u0, z0)
    fit = _Fit(h, t, u0, z0, _score(d, sw, prm.tol_m))
    return _polish(uu, sz, sw, fit, prm), yaw_b


def _tread_levels(u: np.ndarray, z: np.ndarray, t: float, u0: float, *, face_m: float = 0.04,
                  min_points: int = 4) -> List[Tuple[int, float]]:
    """(j, height) of the tread right of riser j (at u0 + j t), for every
    column with enough points: the median of lit tread points when they are
    flat, else the top of the riser face."""
    j = np.floor((u - u0) / t).astype(int)
    off = (u - u0) - j * t           # 0..t from riser j
    out = []
    for jj in np.unique(j):
        sel = j == jj
        if sel.sum() < min_points:
            continue
        zz, oo = z[sel], off[sel]
        interior = zz[(oo > face_m) & (oo < t - face_m)]
        face = zz[(oo <= face_m)]
        level = None
        if len(interior) >= min_points:
            med = float(np.median(interior))
            if np.percentile(np.abs(interior - med), 75) <= 0.025:
                level = med
        if level is None and len(face) >= min_points:
            level = float(np.percentile(face, 95))
        if level is not None:
            out.append((int(jj), level))
    return out


def _polish(u: np.ndarray, z: np.ndarray, w: np.ndarray, fit: "_Fit", prm: DetectorParams) -> "_Fit":
    """Coordinate descent on (riser, tread, phase u, phase z) against the
    explicit profile."""
    d, _, _ = _profile_distance(u, z, fit.h, fit.t, fit.u0, fit.z0)
    best = _Fit(fit.h, fit.t, fit.u0, fit.z0, _score(d, w, prm.tol_m))
    steps = {"h": 0.002, "t": 0.004, "u0": 0.006, "z0": 0.006}
    for _ in range(4):
        improved = False
        for name, step in steps.items():
            for delta in (-2 * step, -step, step, 2 * step):
                trial = _Fit(best.h, best.t, best.u0, best.z0, 0.0)
                setattr(trial, name, getattr(trial, name) + delta)
                if not (prm.riser_search_m[0] <= trial.h <= prm.riser_search_m[1]):
                    continue
                d, _, _ = _profile_distance(u, z, trial.h, trial.t, trial.u0, trial.z0)
                trial.score = _score(d, w, prm.tol_m)
                if trial.score > best.score:
                    best, improved = trial, True
        if not improved:
            break
    return best


def _tread_tilt(u: np.ndarray, z: np.ndarray, w: np.ndarray, k: np.ndarray, sel: np.ndarray,
                fit: "_Fit") -> float:
    """How much the points on the treads climb ALONG each tread, as a
    fraction of the flight's own pitch: ~0 for real (level) treads, ~1 for a
    ramp or a soffit that a fine sawtooth merely gets near."""
    if sel.sum() < 20:
        return 0.0
    kk = k[sel]
    du = u[sel] - (fit.u0 + (kk - 1.0) * fit.t + fit.t / 2)
    dz = z[sel] - (fit.z0 + kk * fit.h)
    ww = w[sel]
    du_m = np.average(du, weights=ww)
    dz_m = np.average(dz, weights=ww)
    var = float(np.average((du - du_m) ** 2, weights=ww))
    if var < 1e-6:
        return 0.0
    slope = float(np.average((du - du_m) * (dz - dz_m), weights=ww)) / var
    return slope / (fit.h / fit.t)


def _evaluate(p: np.ndarray, w: np.ndarray, yaw: float, slope: float, c: float, g: float,
              ground_observed: bool, prm: DetectorParams,
              prior: Optional[StairPrior]) -> Optional[StairDetection]:
    riser_hint = prior.riser_m if prior is not None else None
    u, v, z, ww = _slab(p, w, yaw, slope, c, prm.band_m)
    if len(u) < 40:
        return None
    est = _estimate_lattice(u, v, z, ww, yaw, slope, prm, riser_hint)
    if est is None:
        return None
    fit, yaw = est
    # re-cut the slab on the measured pitch, heading and midline, then polish
    s_fit = fit.h / fit.t
    c = fit.z0 + fit.h / 2 - s_fit * fit.u0
    u, v, z, ww = _slab(p, w, yaw, s_fit, c, prm.band_m)
    if len(u) < 40:
        return None
    sub = _subsample(np.column_stack([u, z, ww]), prm.fit_points, seed=1)
    fit = _polish(sub[:, 0], sub[:, 1], sub[:, 2], fit, prm)
    cy, sy = math.cos(yaw), math.sin(yaw)
    d, k, is_tread = _profile_distance(u, z, fit.h, fit.t, fit.u0, fit.z0)
    inl = d <= prm.tol_m
    if inl.sum() < 30:
        return None
    inlier_fraction = float(inl.mean())
    # treads are LEVEL: the explained points' heights pile up on the tread
    # levels, which a ramp's (or a soffit's) never do, however fine a
    # sawtooth gets near them
    if inlier_fraction < prm.min_inlier_fraction:
        # a ramp, soffit or handrail at a stair's pitch: a fine sawtooth gets
        # near most of it, a real flight puts nearly all its slab ON the profile
        return None
    # treads are LEVEL: on a ramp the points a sawtooth calls "tread" climb
    # along it at the ramp's own pitch (synthetic ramp 0.56-0.74 of it; real
    # flights, synthetic and the 2026-12-11 bag, within +-0.25)
    if abs(_tread_tilt(u, z, ww, k, is_tread & inl, fit)) > prm.max_tread_tilt:
        return None

    # tie the lattice to the ground: level index of the floor
    kg_f = (g - fit.z0) / fit.h
    kg = int(round(kg_f))
    ground_frac = abs(kg_f - kg)  # 0 = a tread level sits exactly on the floor

    # which steps are really there: points across, not a line
    ki = k[inl].astype(int)
    vi = v[inl]
    di = d[inl]
    steps = {}
    for kk in np.unique(ki):
        sel = ki == kk
        if sel.sum() < prm.min_step_points:
            continue
        # sharp: a real tread is flat and a real riser upright, so their points
        # sit ON the profile; a ramp or soffit at the same pitch is only ever
        # near it (a fine sawtooth fits a slope to within ~h/2)
        if float(np.median(di[sel])) > prm.sharp_m:
            continue
        lo, hi = _across_extent(vi[sel])
        if hi - lo >= prm.min_step_span_m:
            steps[int(kk) - kg] = (lo, hi, int(sel.sum()))
    steps.pop(0, None)  # level 0 is the robot's own floor, not a step
    above = sorted(s for s in steps if s > 0)
    below = sorted(s for s in steps if s < 0)
    if len(above) >= len(below):
        direction, seen = "up", above
    else:
        direction, seen = "down", below
    if len(seen) < prm.min_steps:
        return None
    if prm.min_riser_faces > 0 and direction == "up" and \
            _riser_face_run(u, z, fit, kg, seen, prm) < prm.min_riser_faces:
        return None
    # level j's riser (from level j-1 to j) stands at u0 + (j + kg - 1) t
    if direction == "up":
        first = seen[0]
        extrap = first - 1
        u_edge = fit.u0 + (kg + 1 - 1) * fit.t          # riser from the floor to level 1
    else:
        first = seen[-1]
        extrap = -first - 1
        u_edge = fit.u0 + (kg - 1) * fit.t              # riser from level -1 up to the floor
    spans = [steps[s] for s in seen]
    lo = float(np.median([s[0] for s in spans]))
    hi = float(np.median([s[1] for s in spans]))
    width = hi - lo
    v_mid = (lo + hi) / 2
    # the robot must be on the floor side of the edge
    if direction == "up" and u_edge < -0.3:
        return None
    if direction == "down" and u_edge > 0.3:
        return None

    ex, ey = u_edge * cy - v_mid * sy, u_edge * sy + v_mid * cy
    left = (u_edge * cy - hi * sy, u_edge * sy + hi * cy)
    right = (u_edge * cy - lo * sy, u_edge * sy + lo * cy)
    residual = float(np.sqrt(np.mean(d[inl] ** 2)))

    # confidence
    s_struct = min(1.0, max(0.0, (inlier_fraction - prm.min_inlier_fraction) / 0.15))
    s_steps = min(1.0, len(seen) / 5.0)
    s_ground = max(0.0, 1.0 - max(0.0, ground_frac * fit.h - 0.02) / 0.05)
    s_extrap = 0.8 ** max(0, extrap)
    s_width = min(1.0, max(0.0, (width - prm.min_width_m) / 0.4))
    s_geom = 1.0
    if not (RISER_RANGE_M[0] - 0.01 <= fit.h <= RISER_RANGE_M[1] + 0.01):
        s_geom *= 0.5
    if not (TREAD_RANGE_M[0] - 0.02 <= fit.t <= TREAD_RANGE_M[1] + 0.02):
        s_geom *= 0.5
    pitch = math.degrees(math.atan2(fit.h, fit.t))
    if not (PITCH_RANGE_DEG[0] - 3 <= pitch <= PITCH_RANGE_DEG[1] + 3):
        s_geom *= 0.5
    conf = (math.sqrt(s_struct) * s_steps * (0.4 + 0.6 * s_ground) * s_extrap
            * (0.5 + 0.5 * s_width) * s_geom * (1.0 if ground_observed else 0.85))
    if width < prm.min_width_m:
        conf *= 0.3

    used = np.column_stack([u[inl] * cy - v[inl] * sy, u[inl] * sy + v[inl] * cy, z[inl]])
    offset = None
    if prior is not None:
        offset = _prior_offset((ex, ey), yaw, fit.h, prior)
        if math.hypot(ex - prior.edge_xy[0], ey - prior.edge_xy[1]) > prior.position_window_m:
            return None
        if prior.direction is not None and prior.direction != direction:
            conf *= 0.5
    return StairDetection(
        direction=direction, edge_xy=(float(ex), float(ey)),
        edge_line=((float(left[0]), float(left[1])), (float(right[0]), float(right[1]))),
        heading_rad=float(_wrap(yaw)), width_m=float(width), riser_m=float(fit.h),
        tread_m=float(fit.t), steps_seen=len(seen), confidence=float(min(1.0, conf)),
        residual_m=residual, ground_z=float(g), ground_observed=ground_observed,
        edge_extrapolated_steps=int(max(0, extrap)), inlier_fraction=inlier_fraction,
        support=float(np.sum(ww[inl] * np.clip(1.0 - (d[inl] / prm.tol_m) ** 2, 0.0, None))),
        points=used, prior_offset=offset)


def _riser_face_run(u: np.ndarray, z: np.ndarray, fit: "_Fit", kg: int, seen: Sequence[int],
                    prm: DetectorParams) -> int:
    """The longest run of consecutive levels (relative to the floor, up to the
    last in `seen`) whose RISER shows its face: points within tol_m of its
    line in the middle half of its height, at least min_step_points and at
    least RISER_FACE_SHARE of the best-seen riser's. A face spanning two riser
    heights (a couch's back) supports the riser it stands on; the one between
    gets a few stray points (2-6 on the 11-20 survey, against 80-160), where a
    real flight's weakest face kept 24 of 79."""
    if not seen:
        return 0
    counts = []
    for j in range(1, max(seen) + 1):
        k = j + kg
        ul = fit.u0 + (k - 1) * fit.t
        z_lo = fit.z0 + (k - 1) * fit.h + 0.25 * fit.h
        z_hi = fit.z0 + k * fit.h - 0.25 * fit.h
        counts.append(int(np.sum((np.abs(u - ul) <= prm.tol_m) & (z >= z_lo) & (z <= z_hi))))
    need = max(prm.min_step_points, RISER_FACE_SHARE * max(counts))
    best = run = 0
    for n in counts:
        run = run + 1 if n >= need else 0
        best = max(best, run)
    return best


def _prior_offset(edge: Xy, heading: float, riser: float, prior: StairPrior, *,
                  along_tol: float = 0.30, lateral_tol: float = 0.20, heading_tol_deg: float = 8.0,
                  riser_tol: float = 0.04) -> PriorOffset:
    # riser_tol: 0.02 refused PICT 2F-3F on 2026-12-13 at +0.021 m (0.186
    # measured vs the map's 0.165) with the edge 9 cm and 3 deg from the map's:
    # a measured riser's noise, not another staircase.
    dx, dy = edge[0] - prior.edge_xy[0], edge[1] - prior.edge_xy[1]
    ch, sh = math.cos(prior.heading_rad), math.sin(prior.heading_rad)
    along = dx * ch + dy * sh
    lateral = -dx * sh + dy * ch
    dh = math.degrees(_wrap(heading - prior.heading_rad))
    dr = None if prior.riser_m is None else riser - prior.riser_m
    reasons = []
    if abs(along) > along_tol:
        reasons.append(f"edge {along:+.2f} m along the flight")
    if abs(lateral) > lateral_tol:
        reasons.append(f"edge {lateral:+.2f} m across")
    if abs(dh) > heading_tol_deg:
        reasons.append(f"heading {dh:+.1f} deg")
    if dr is not None and abs(dr) > riser_tol:
        reasons.append(f"riser {dr:+.3f} m")
    return PriorOffset(along_m=along, lateral_m=lateral, heading_deg=dh, riser_m=dr,
                       agrees=not reasons, reason="; ".join(reasons) or None)


def prior_from_segment(start_xyz: Sequence[float], end_xyz: Sequence[float], robot_pose: Sequence[float], *,
                       direction: str = "up", steps: Optional[int] = None,
                       width_m: Optional[float] = None) -> StairPrior:
    """A map flight (shared.schemas.maps.StairSegment start/end, bottom ->
    top, map frame) as a prior in the body frame of a robot at `robot_pose`
    (x, y, yaw in the map). Going up the edge is the flight's start; going
    down, its end."""
    sx, sy, sz = (float(v) for v in start_xyz)
    ex, ey, ez = (float(v) for v in end_xyz)
    heading = math.atan2(ey - sy, ex - sx)
    rise = ez - sz
    run = math.hypot(ex - sx, ey - sy)
    riser = rise / steps if steps else None
    tread = run / (steps - 1) if steps and steps > 1 else None
    px, py = (sx, sy) if direction == "up" else (ex, ey)
    rx, ry, ryaw = (float(v) for v in robot_pose)
    c, s = math.cos(ryaw), math.sin(ryaw)
    dx, dy = px - rx, py - ry
    return StairPrior(edge_xy=(c * dx + s * dy, -s * dx + c * dy), heading_rad=_wrap(heading - ryaw),
                      riser_m=riser, tread_m=tread, width_m=width_m, direction=direction)


# ---------------------------------------------------------------------------
# Temporal confirmation. One frame is not enough: per-frame RGB-D stair
# detectors show 23-40 % false positives (arXiv 2405.01918), and Spot's stair
# tracking (US12077229) confirms over several frames. A detection here becomes
# `confirmed` only after `confirm_after` consistent frames.

@dataclass
class TrackedStairs:
    direction: str
    edge_xy: Xy          # in the tracker's fixed (odometry) frame
    heading_rad: float
    riser_m: float
    tread_m: float
    width_m: float
    confidence: float    # mean of the frames merged
    hits: int = 1
    misses: int = 0

    @property
    def confirmed(self) -> bool:  # set by the tracker's threshold
        return self._confirmed

    _confirmed: bool = False


def _to_frame(pose: Sequence[float], xy: Xy) -> Xy:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * xy[0] - s * xy[1], pose[1] + s * xy[0] + c * xy[1])


def _from_frame(pose: Sequence[float], xy: Xy) -> Xy:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = xy[0] - pose[0], xy[1] - pose[1]
    return (c * dx + s * dy, -s * dx + c * dy)


class StairTracker:
    """Fuse per-frame detections (body frame) into one staircase hypothesis in
    a fixed frame, given the robot's odometry pose (x, y, yaw) at each frame.

    A frame agrees with the hypothesis when direction matches, the edge is
    within `position_tol_m`, the heading within `heading_tol_deg`, and the
    riser / tread within `rise_tol_m` / `run_tol_m` (NaN, from a bare drop
    edge, is not compared). Agreeing frames are averaged (confidence-
    weighted). A disagreeing frame feeds a single rival; the rival replaces
    the hypothesis only once it is itself confirmed AND its mean confidence
    beats the current one by `replace_margin`, or the current one has missed
    `max_misses` frames in a row."""

    def __init__(self, *, confirm_after: int = 3, max_misses: int = 4, position_tol_m: float = 0.25,
                 heading_tol_deg: float = 10.0, rise_tol_m: float = 0.05, run_tol_m: float = 0.05,
                 replace_margin: float = 0.15) -> None:
        self.confirm_after = confirm_after
        self.max_misses = max_misses
        self.position_tol_m = position_tol_m
        self.heading_tol = math.radians(heading_tol_deg)
        self.rise_tol_m = rise_tol_m
        self.run_tol_m = run_tol_m
        self.replace_margin = replace_margin
        self.current: Optional[TrackedStairs] = None
        self.rival: Optional[TrackedStairs] = None

    def _agrees(self, track: TrackedStairs, obs: TrackedStairs) -> bool:
        if track.direction != obs.direction:
            return False
        if math.hypot(track.edge_xy[0] - obs.edge_xy[0], track.edge_xy[1] - obs.edge_xy[1]) > self.position_tol_m:
            return False
        if abs(_wrap(track.heading_rad - obs.heading_rad)) > self.heading_tol:
            return False
        for a, b, tol in ((track.riser_m, obs.riser_m, self.rise_tol_m), (track.tread_m, obs.tread_m, self.run_tol_m)):
            if math.isfinite(a) and math.isfinite(b) and abs(a - b) > tol:
                return False
        return True

    def _merge(self, track: TrackedStairs, obs: TrackedStairs) -> None:
        wa, wb = track.confidence * track.hits, obs.confidence
        tot = wa + wb if wa + wb > 0 else 1.0

        def avg(a: float, b: float) -> float:
            if not math.isfinite(a):
                return b
            if not math.isfinite(b):
                return a
            return (a * wa + b * wb) / tot

        track.edge_xy = (avg(track.edge_xy[0], obs.edge_xy[0]), avg(track.edge_xy[1], obs.edge_xy[1]))
        track.heading_rad = math.atan2(avg(math.sin(track.heading_rad), math.sin(obs.heading_rad)),
                                       avg(math.cos(track.heading_rad), math.cos(obs.heading_rad)))
        track.riser_m = avg(track.riser_m, obs.riser_m)
        track.tread_m = avg(track.tread_m, obs.tread_m)
        track.width_m = avg(track.width_m, obs.width_m)
        track.confidence = (track.confidence * track.hits + obs.confidence) / (track.hits + 1)
        track.hits += 1
        track.misses = 0
        track._confirmed = track.hits >= self.confirm_after

    def update(self, detection: Optional[StairDetection], odom_pose: Sequence[float]) -> Optional[TrackedStairs]:
        """Feed one frame (None = nothing seen). Returns the current hypothesis
        (check `.confirmed`)."""
        if detection is None:
            if self.current is not None:
                self.current.misses += 1
                if self.current.misses > self.max_misses:
                    self.current = None
            return self.current
        obs = TrackedStairs(direction=detection.direction, edge_xy=_to_frame(odom_pose, detection.edge_xy),
                            heading_rad=_wrap(odom_pose[2] + detection.heading_rad), riser_m=detection.riser_m,
                            tread_m=detection.tread_m, width_m=detection.width_m,
                            confidence=detection.confidence)
        if self.current is None:
            self.current, self.rival = obs, None
            obs._confirmed = obs.hits >= self.confirm_after
            return self.current
        if self._agrees(self.current, obs):
            self._merge(self.current, obs)
            return self.current
        self.current.misses += 1
        if self.rival is not None and self._agrees(self.rival, obs):
            self._merge(self.rival, obs)
        else:
            self.rival = obs
        rival = self.rival
        if rival is not None and rival.confirmed and (
                rival.confidence >= self.current.confidence + self.replace_margin
                or self.current.misses > self.max_misses):
            self.current, self.rival = rival, None
        elif self.current.misses > self.max_misses:
            self.current, self.rival = rival, None
        return self.current

    def in_body(self, odom_pose: Sequence[float]) -> Optional[Tuple[Xy, float]]:
        """The confirmed staircase's edge and ascent heading in the body frame
        of a robot now at `odom_pose`, or None until confirmed."""
        if self.current is None or not self.current.confirmed:
            return None
        return _from_frame(odom_pose, self.current.edge_xy), _wrap(self.current.heading_rad - odom_pose[2])
