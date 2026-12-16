"""Flatten the Mid-360S cloud into a 360 degree LaserScan for AMCL.

WHY THIS EXISTS
---------------
AMCL's likelihood-field model matches a planar scan against the occupancy grid
`tools/map_prep/pcd_to_floorgrid.py` produces. The robot already publishes two
`LaserScan`s of its own -- `/front_scan` and `/back_scan` -- and they look like
exactly the right input. They are not.

    ⚠️ /front_scan is 73.8 degrees wide and reaches 3.5 m (measured
    2026-11-09, docs/research-notes/_inbox/2026-11-09-robot-ros2-graph-is-
    natively-usable.md). Two such scans leave large blind sides. AMCL would
    accept them, lock on, and localise CONFIDENTLY WRONG -- which is worse
    than not localising, because every interlock downstream believes the pose.

So localisation uses the lidar, which sees all the way round. This module is
the conversion, kept as a pure function over an (N, 3) array so the arithmetic
can be tested without a lidar, a robot, or ROS 2 installed.

THREE WAYS TO GET THIS SUBTLY WRONG
-----------------------------------
Each produces a scan that looks plausible in RViz and localises badly:

  * An empty bin reading 0.0. To AMCL that is an obstacle AT the sensor, not an
    absent reading. Empty bins must be infinity.
  * Clamping a point beyond range_max to range_max. That invents a wall at the
    sensor's horizon, all the way round, and AMCL will happily match the robot
    to the middle of any room.
  * Keeping points nearer than range_min. The lidar sees the robot's own back,
    so those are the backpack, not the room.

A fourth, from the data rather than the design: Livox emits NaN and inf for
returnless shots. Every NaN comparison is False, so an unguarded reduction
propagates one into a bin and that bin becomes NaN forever.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

TWO_PI = 2.0 * math.pi
FLOAT32 = 7  # sensor_msgs/PointField.FLOAT32


def xyz_from_pointcloud2(fields, data, point_step: int, n_points: int,
                         is_bigendian: bool) -> np.ndarray:
    """Pull x/y/z out of a PointCloud2 buffer as an (N, 3) float array.

    ⚠️ Not `sensor_msgs_py.point_cloud2.read_points_numpy`. That asserts every
    field in the cloud shares one datatype -- including fields nobody asked
    for -- and the Livox driver's PointXYZRTL mixes float32 x/y/z/intensity,
    uint8 tag and line, and a float64 timestamp. It crashed this node on the
    very first real frame (2026-11-09). A strided view over just the three
    fields needed is also the fastest way to read them.

    Takes the message's pieces rather than the message, so it is testable
    with no ROS 2 installed.
    """
    by_name = {f.name: f for f in fields}
    for axis in ("x", "y", "z"):
        if axis not in by_name:
            raise ValueError(f"cloud has no {axis!r} field")
        if by_name[axis].datatype != FLOAT32:
            raise ValueError(f"field {axis!r} is datatype {by_name[axis].datatype}; "
                             f"only float32 ({FLOAT32}) is supported")
    if n_points == 0:
        return np.zeros((0, 3))
    if len(data) < point_step * n_points:
        raise ValueError(f"buffer holds {len(data)} bytes, need {point_step * n_points} "
                         f"for {n_points} points of {point_step}")
    order = ">" if is_bigendian else "<"
    view = np.frombuffer(data, count=n_points, dtype=np.dtype({
        "names": ["x", "y", "z"],
        "formats": [order + "f4"] * 3,
        "offsets": [by_name[a].offset for a in ("x", "y", "z")],
        "itemsize": point_step,
    }))
    return np.column_stack([view["x"], view["y"], view["z"]]).astype(float)


def level_rotation(slope_x: float, slope_y: float) -> np.ndarray:
    """Rotation that levels a floor lying on z = slope_x*x + slope_y*y in the
    lidar's frame. Apply as `points @ R.T`.

    ⚠️ WHY: the lidar is mounted pitched ~5 degrees on the backpack. Measured
    2026-11-09 by fitting a plane to the sensor's own path on a flat floor:
    two surveys came out rigidly tilted about y by 4.7 and 5.6 degrees with a
    3 cm residual (docs/research-notes/_inbox/2026-11-09-survey2-clean-map-
    and-the-5-degree-tilt.md). Banding in the lidar's own frame then reads the
    floor a few metres ahead as a wall, and floats over real walls behind.

    Slopes rather than angles because they are what that measurement produces
    directly, which removes every sign convention from the hand-off: the floor
    normal is (-slope_x, -slope_y, 1), and this rotates it onto +z.
    """
    n = np.array([-slope_x, -slope_y, 1.0])
    n /= np.linalg.norm(n)
    axis = np.cross(n, np.array([0.0, 0.0, 1.0]))
    s = float(np.linalg.norm(axis))
    if s < 1e-12:
        return np.eye(3)
    k = axis / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    theta = math.atan2(s, float(n[2]))
    return np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


@dataclass(frozen=True)
class ScanArray:
    """The numbers a sensor_msgs/LaserScan needs, without depending on ROS 2."""

    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: tuple[float, ...]


def cloud_to_scan(
    points: Sequence[Sequence[float]] | np.ndarray,
    band_lo: float,
    band_hi: float,
    bins: int,
    range_max: float,
    range_min: float = 0.1,
    rotation: np.ndarray | None = None,
) -> ScanArray:
    """Project `points` (N x 3, sensor frame, metres) onto a full-turn scan.

    `rotation` (3 x 3, from `level_rotation`) is applied before anything else
    is decided, so the band is a slice parallel to the FLOOR rather than to a
    pitched sensor. The scan is then in a level frame at the lidar's position.

    Points are kept when `band_lo <= z <= band_hi` and their horizontal range
    falls within [`range_min`, `range_max`]; each angular bin reports the
    NEAREST surviving point, and bins with none report infinity.

    The band is how a 3-D lidar becomes a 2-D scan: take a horizontal slice at
    roughly the height the map was built from. Too thin and sparse returns
    leave gaps; too thick and the floor or a table top folds into the walls.
    """
    if bins <= 0:
        raise ValueError(f"bins must be positive, got {bins}")
    if band_hi < band_lo:
        raise ValueError(f"band_hi {band_hi} is below band_lo {band_lo}")
    if not (0.0 <= range_min < range_max):
        raise ValueError(f"need 0 <= range_min < range_max, got {range_min}, {range_max}")

    increment = TWO_PI / bins
    ranges = np.full(bins, math.inf, dtype=float)

    pts = np.asarray(points, dtype=float)
    if pts.size:
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError(f"points must be N x 3, got shape {pts.shape}")

        # NaN/inf first: every later comparison against a NaN is False, so a
        # survivor would sail through the range filter and poison its bin.
        pts = pts[np.isfinite(pts).all(axis=1)]
        if rotation is not None:
            pts = pts @ np.asarray(rotation, dtype=float).T

    if pts.size:
        z = pts[:, 2]
        pts = pts[(z >= band_lo) & (z <= band_hi)]

    if pts.size:
        r = np.hypot(pts[:, 0], pts[:, 1])
        keep = (r >= range_min) & (r <= range_max)   # dropped, never clamped
        pts, r = pts[keep], r[keep]

    if pts.size:
        theta = np.arctan2(pts[:, 1], pts[:, 0])
        idx = ((theta + math.pi) / increment).astype(np.intp)
        # atan2 returns exactly +pi for a point on the -x axis, which indexes
        # one past the end. Clip rather than wrap: the two are the same bin
        # edge, and wrapping hides an out-of-range index that is a real bug.
        np.clip(idx, 0, bins - 1, out=idx)

        # Nearest-wins per bin. Sorting by (bin, range) and taking each bin's
        # first entry is the vectorised form of a scatter-min: np.minimum.at
        # is the obvious spelling and is an order of magnitude slower, which
        # matters at ~20k points and 10 Hz on a Jetson that is also running
        # Nav2, AMCL and the bridge.
        order = np.lexsort((r, idx))
        idx_s, r_s = idx[order], r[order]
        first = np.empty(idx_s.shape, dtype=bool)
        first[0] = True
        np.not_equal(idx_s[1:], idx_s[:-1], out=first[1:])
        ranges[idx_s[first]] = r_s[first]

    return ScanArray(
        angle_min=-math.pi,
        angle_max=-math.pi + bins * increment,
        angle_increment=increment,
        range_min=range_min,
        range_max=range_max,
        ranges=tuple(ranges.tolist()),
    )


def level_points(points: Sequence[Sequence[float]] | np.ndarray,
                 rotation: np.ndarray | None) -> np.ndarray:
    """Finite rows of `points`, rotated into the level frame: exactly the first
    two steps `cloud_to_scan` takes, done once so the obstacle cloud can reuse
    them. `cloud_to_scan(level_points(p, R), ..., rotation=None)` equals
    `cloud_to_scan(p, ..., rotation=R)` (pinned by tests/test_obstacle_cloud.py).
    """
    pts = np.asarray(points, dtype=float)
    if pts.size == 0:
        return np.zeros((0, 3))
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"points must be N x 3, got shape {pts.shape}")
    pts = pts[np.isfinite(pts).all(axis=1)]
    if rotation is not None:
        pts = pts @ np.asarray(rotation, dtype=float).T
    return pts


# ---------------------------------------------------------------------------
# The obstacle cloud: a thinned, host-stamped low band for both costmaps.
# OFF in the node by default (parameter `obstacle_cloud`); nav.launch.py turns
# it on whenever Nav2 runs (launch argument obstacle_cloud, default auto).
# nav_stack/README.md "The obstacle cloud" has the what, the why and the checks.
# ---------------------------------------------------------------------------

# The Mid-360's lowest beam, below the sensor's own horizon (datasheet FOV
# -7 .. +52 deg). A property of the sensor, not of the mount.
LOWER_FOV_DEG = 7.0


def lidar_height_above_floor(base_link_height: float, lidar_z: float) -> float:
    """The lidar's height above the floor, from the two numbers the rest of the
    stack already uses, so the node and the TF tree cannot disagree:
    base_link's height above the floor, and the base_link -> livox_level z
    the launch file's static transform publishes (launch argument lidar_z)."""
    return base_link_height + lidar_z


def band_in_level_frame(lo_above_floor: float, hi_above_floor: float,
                        base_link_height: float, lidar_z: float) -> tuple[float, float]:
    """The obstacle band as z limits in the LEVEL frame at the lidar
    (livox_level), whose origin is the lidar and in which the floor is at
    z = -(lidar height above the floor)."""
    h = lidar_height_above_floor(base_link_height, lidar_z)
    return lo_above_floor - h, hi_above_floor - h


def band_in_odom(lo_above_floor: float, hi_above_floor: float,
                 base_link_height: float) -> tuple[float, float]:
    """The same band as z limits in `odom`, the local costmap's global frame,
    where the costmap compares heights (min/max_obstacle_height).

    odom_tf publishes odom -> base_link with z = 0 and no roll or pitch, so in
    `odom` base_link sits at z = 0 and the floor at z = -base_link_height:
    a height h above the floor is z = h - base_link_height."""
    return lo_above_floor - base_link_height, hi_above_floor - base_link_height


def floor_visible_from(lidar_height: float, floor_slope_x: float,
                       floor_slope_y: float = 0.0,
                       lower_fov_deg: float = LOWER_FOV_DEG) -> float:
    """Horizontal distance at which the lidar's lowest beam first reaches the
    floor, in the direction it is tilted down most. Inf if it never does.

    ⚠️ Why it matters: a floor return inside the obstacle band is a phantom
    obstacle. The mount is tilted nose-DOWN (floor_slope_x > 0: the floor
    rises ahead in the lidar's frame), which brings the floor ahead much
    nearer than a level -7 deg beam would (0.75 m / tan(7 deg) = 6.1 m level;
    ~3.3 m at 5.9 deg nose-down). A larger tilt on the final case brings it
    nearer still, so obstacle_range_max must stay inside this distance.
    """
    tilt_down = math.atan(math.hypot(floor_slope_x, floor_slope_y))
    angle = math.radians(lower_fov_deg) + tilt_down
    if angle <= 0.0 or lidar_height <= 0.0:
        return math.inf
    return lidar_height / math.tan(angle)


def body_box_in_level_frame(cfg: dict) -> tuple[float, float, float, float]:
    """The robot's body, padded, as (x_lo, x_hi, y_lo, y_hi) in the LEVEL frame
    at the lidar (livox_level), for the obstacle cloud's self-filter.

    ⚠️ WHY A BOX IN base_link AND NOT A CIRCLE ROUND THE LIDAR: since the
    lidar's mount was measured (2026-11-13, x 0.234, y 0.015 m) the lidar sits
    well forward of the body centre: the nose is 0.15 m ahead of it, the tail
    corners 0.65 m behind. A circle round the lidar that covered the tail
    (0.66 m) would blind ~0.5 m ahead of the nose; one that does not (the old
    0.45 m) let the tail through, marked INSIDE the footprint. So the body is
    cropped where it is: the footprint's bounding box in base_link
    (cfg body_x_min/_max, body_y_min/_max, rendered by obstacle_overlay.py
    from the local costmap's footprint -- never written by hand), grown by
    body_padding, then moved into livox_level by the mount (lidar_x, lidar_y:
    the launch arguments the static base_link -> livox_level transform is
    built from, so the crop and the TF tree cannot disagree).

    livox_level has no rotation relative to base_link (nav.launch.py: the
    levelling removes the mount's tilt, its yaw is 0), so moving the box is a
    translation. Heights are not limited: nothing inside the body's outline
    is an obstacle at any height, and the band already bounds z.
    """
    pad = float(cfg["body_padding"])
    lx, ly = float(cfg["lidar_x"]), float(cfg["lidar_y"])
    return (float(cfg["body_x_min"]) - pad - lx, float(cfg["body_x_max"]) + pad - lx,
            float(cfg["body_y_min"]) - pad - ly, float(cfg["body_y_max"]) + pad - ly)


def obstacle_points(levelled: np.ndarray, z_lo: float, z_hi: float,
                    range_min: float, range_max: float, cell: float,
                    max_points: int,
                    body: tuple[float, float, float, float] | None = None,
                    body_yaw: float = 0.0) -> np.ndarray:
    """The obstacle cloud: levelled points in the band, thinned and capped.

    `levelled` is `level_points(...)`'s output (finite, level frame). Kept:
    z_lo <= z <= z_hi and range_min <= horizontal range <= range_max, and --
    when `body` (x_lo, x_hi, y_lo, y_hi, `body_box_in_level_frame`) is given --
    outside that box: the robot's own body. The box is in a frame at the
    lidar ALIGNED WITH base_link; `body_yaw` (rad) is the level frame's yaw in
    base_link (the mount's yaw, 0 at launch), so each point is turned by it
    before the test. Then one point per `cell`-sized voxel (the costmap cannot resolve
    two in one cell, and each costs a raytrace), then at most `max_points`,
    evenly strided. Returns float32 (M, 3), M <= max_points.

    The cost is bounded by the input: one mask over N points, then a sort of
    the in-band survivors only.
    """
    if z_hi < z_lo:
        raise ValueError(f"z_hi {z_hi} is below z_lo {z_lo}")
    if not (0.0 <= range_min < range_max):
        raise ValueError(f"need 0 <= range_min < range_max, got {range_min}, {range_max}")
    if cell <= 0.0:
        raise ValueError(f"cell must be positive, got {cell}")
    if max_points <= 0:
        raise ValueError(f"max_points must be positive, got {max_points}")

    pts = np.asarray(levelled, dtype=float).reshape(-1, 3)
    if pts.size:
        z = pts[:, 2]
        pts = pts[(z >= z_lo) & (z <= z_hi)]
    if pts.size:
        r = np.hypot(pts[:, 0], pts[:, 1])
        pts = pts[(r >= range_min) & (r <= range_max)]
    if pts.size and body is not None:
        x_lo, x_hi, y_lo, y_hi = body
        bx, by = pts[:, 0], pts[:, 1]
        if body_yaw:
            c, s = math.cos(body_yaw), math.sin(body_yaw)
            bx, by = c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]
        inside = (bx >= x_lo) & (bx <= x_hi) & (by >= y_lo) & (by <= y_hi)
        pts = pts[~inside]
    if pts.size:
        # One per voxel. Coordinates are bounded (|x|, |y| <= range_max, z in
        # the band), so 21 bits per axis is ample at any sane cell size.
        ijk = np.floor(pts / cell).astype(np.int64) + (1 << 20)
        key = (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]
        _, first = np.unique(key, return_index=True)
        pts = pts[np.sort(first)]
    if len(pts) > max_points:
        pts = pts[np.linspace(0, len(pts) - 1, max_points).astype(np.intp)]
    return np.ascontiguousarray(pts, dtype=np.float32).reshape(-1, 3)


# ---------------------------------------------------------------------------
# The floor, found in each cloud.
#
# ⚠️ WHY: the band is "0.05-0.9 m above the FLOOR", and the floor's height
# below the lidar is not a constant. The survey of 2026-11-11 put the lidar
# 0.445 m above the floor on average over 134 m of walking, and 0.59 m at the
# start -- not the 0.75 m these files first assumed -- and the body pitches
# with every step. Cut at a fixed height, a lidar 0.15 m lower than configured
# puts the floor itself inside the band; with the mount's ~5 deg nose-down
# tilt the lowest beam (7 deg) reaches it from ~2 m, and every floor return
# becomes an obstacle in BOTH costmaps. So each cloud's floor is fitted as a
# plane from the lowest returns in a ring around the robot, and the band is
# cut relative to it. Only when no floor can be fitted does the configured
# height stand in (and obstacle_range_max is held inside where the floor
# appears for that configured height, so the fallback cannot see floor
# either).
#
# The published points are then re-expressed as if the floor were exactly
# where the configuration puts it (z = -lidar height in livox_level): x and
# y are as measured, z is height above the fitted floor minus the configured
# lidar height. The costmaps' height windows and voxel columns are rendered
# from the configured heights (obstacle_overlay.py), so they then agree with
# the cloud whatever the lidar's true height or pitch was in that cloud.
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class FloorPlane:
    """z = a*x + b*y + c in the level frame (livox_level, origin at the lidar)."""

    a: float
    b: float
    c: float
    inliers: int

    def z_at(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        return self.a * x + self.b * y + self.c

    @property
    def slope(self) -> float:
        return math.hypot(self.a, self.b)


def _fit_shape(xy: np.ndarray, min_spread_m: float) -> np.ndarray | None:
    """How much tilt these horizontal positions can fix. Returns the
    directions the slope may be fitted along: both axes (a full plane), the
    one axis they spread along (a corridor seen ahead: slope along it, none
    across), or None (too bunched: a level plane). Decided on the column
    PATCHES, one vote per column, never on raw points, whose density is
    dominated by the floor just ahead (found by the sweep: a dense strip at
    1.2-1.9 m out-voted the side floor and erased a 6 deg pitch)."""
    if len(xy) < 3:
        return None
    evals, evecs = np.linalg.eigh(np.cov(xy.T))
    if float(evals[0]) >= min_spread_m ** 2:
        return np.eye(2)
    if float(evals[1]) >= min_spread_m ** 2:
        return evecs[:, 1:2]
    return None


def _fit_plane(pts: np.ndarray, shape: np.ndarray | None) -> tuple[float, float, float]:
    """Least-squares z = a x + b y + c, with the slope only along `shape`'s
    directions (see _fit_shape)."""
    if shape is None:
        return 0.0, 0.0, float(pts[:, 2].mean())
    u = pts[:, :2] @ shape
    A = np.column_stack([u, np.ones(len(pts))])
    sol, *_ = np.linalg.lstsq(A, pts[:, 2], rcond=None)
    a, b = shape @ sol[:-1]
    return float(a), float(b), float(sol[-1])


def _column_patches(cand: np.ndarray, cell: float, inlier: float,
                    min_patch: float) -> np.ndarray:
    """(M, 3) one row per `cell`-sized column whose lowest patch is flat in two
    directions: the centroid of the column's points within `inlier` of its
    lowest point."""
    ij = np.floor(cand[:, :2] / cell).astype(np.int64) + (1 << 20)
    key = (ij[:, 0] << 21) | ij[:, 1]
    order = np.lexsort((cand[:, 2], key))        # by column, lowest first
    k, pts = key[order], cand[order]
    start = np.empty(len(k), dtype=bool)
    start[0] = True
    np.not_equal(k[1:], k[:-1], out=start[1:])
    col = np.cumsum(start) - 1
    zmin = pts[start, 2]
    near = pts[:, 2] - zmin[col] <= inlier
    c, q = col[near], pts[near]
    ncol = len(zmin)
    n = np.bincount(c, minlength=ncol).astype(float)
    with np.errstate(invalid="ignore", divide="ignore"):
        mx = np.bincount(c, q[:, 0], ncol) / n
        my = np.bincount(c, q[:, 1], ncol) / n
        mz = np.bincount(c, q[:, 2], ncol) / n
        vxx = np.bincount(c, q[:, 0] ** 2, ncol) / n - mx ** 2
        vyy = np.bincount(c, q[:, 1] ** 2, ncol) / n - my ** 2
        vxy = np.bincount(c, q[:, 0] * q[:, 1], ncol) / n - mx * my
        thin = (vxx + vyy) / 2 - np.sqrt(((vxx - vyy) / 2) ** 2 + vxy ** 2)
    # ⚠️ A column counts only if that patch is FLAT IN TWO DIRECTIONS. Where
    # no floor is in view, a column's lowest returns are where the lowest
    # beam meets a wall -- a horizontal LINE along the wall, at a height set
    # by the beam, not the floor -- and those lines around a room can fit a
    # plausible "floor" (found by tests/test_floor_estimate.py: a walls-only
    # cloud gave a floor 0.27 m below the lidar). Floor returns cover the
    # column's area instead.
    flat = (n >= 4) & (thin >= min_patch ** 2)
    return np.column_stack([mx[flat], my[flat], mz[flat]])


def estimate_floor(levelled: np.ndarray, floor_z: float, window: float = 0.25,
                   ring_min: float = 1.0, ring_max: float = 8.0, cell: float = 0.5,
                   inlier: float = 0.04, min_cells: int = 8, max_slope: float = 0.2,
                   tries: int = 60, min_spread: float = 0.15,
                   min_patch: float = 0.05, min_agree: float = 0.5,
                   max_below: float = 0.2) -> FloorPlane | None:
    """The floor in this cloud, or None when it cannot be told apart.

    `floor_z` is where the configuration puts the floor in the level frame
    (-lidar height). Candidates: points `ring_min`..`ring_max` m out
    horizontally, within `window` of floor_z (a lidar 0.45-0.6 m up, a table
    top or a seat never qualifies). Each `cell`-sized column contributes its
    lowest PATCH -- its points within `inlier` of its lowest, averaged -- and
    only if that patch is flat in two directions (the smaller horizontal
    standard deviation >= `min_patch`), which tells floor from the line where
    the lowest beam meets a wall. A plane is found among the patches by RANSAC
    (deterministic: seeded), keeping the one with the most patches within
    `inlier` m (ties: the lower), then refitted to every candidate point
    within `inlier` of it.

    Refused (None) -- and the configured floor stands in -- when:
      * fewer than `min_cells` patches, or fewer than `min_agree` of them,
        agree with the plane: a plane through a strip of a pitched floor, or
        through box tops, agrees with a minority;
      * more than `max_below` of the patches lie below it: the floor is the
        lowest surface, so a plane with floor beneath it is not the floor (a
        stairwell going down is refused the same way);
      * its slope exceeds `max_slope` (the levelling removed the mount's tilt;
        what is left is the body's pitch and roll -- 0.2 is 11 deg of it), or
        its height is outside `window`.
    """
    pts = np.asarray(levelled, dtype=float).reshape(-1, 3)
    if len(pts) == 0:
        return None
    r = np.hypot(pts[:, 0], pts[:, 1])
    cand = pts[(r >= ring_min) & (r <= ring_max) & (np.abs(pts[:, 2] - floor_z) <= window)]
    if len(cand) < min_cells:
        return None
    lows = _column_patches(cand, cell, inlier, min_patch)
    if len(lows) < min_cells:
        return None

    A = np.column_stack([lows[:, 0], lows[:, 1], np.ones(len(lows))])
    z = lows[:, 2]
    rng = np.random.default_rng(0)
    # All triples at once (a Python loop of small solves cost ~3 ms a cloud).
    # Level planes through a few low quantiles join them, so a ring whose
    # patches all lie along one line still gets a candidate.
    idx = np.argsort(rng.random((tries, len(lows))), axis=1)[:, :3]
    M = A[idx]                                              # (tries, 3, 3)
    ok = np.abs(np.linalg.det(M)) >= 1e-6
    planes = np.linalg.solve(M[ok], z[idx[ok]][..., None])[..., 0] if ok.any() \
        else np.zeros((0, 3))
    level = np.column_stack([np.zeros((3, 2)), np.quantile(z, [0.1, 0.25, 0.5])])
    planes = np.vstack([level, planes])
    planes = planes[np.hypot(planes[:, 0], planes[:, 1]) <= max_slope]
    if len(planes) == 0:
        return None
    counts = (np.abs(planes @ A.T - z) <= inlier).sum(axis=1)
    # most agreeing patches; among equals, the LOWER plane (the floor is lowest)
    best_i = np.lexsort((planes[:, 2], -counts))[0]
    if counts[best_i] < min_cells:
        return None

    plane = planes[best_i]
    for _ in range(2):   # refit on the patches near it, twice
        agree = np.abs(A @ plane - z) <= inlier
        if agree.sum() < min_cells:
            return None
        shape = _fit_shape(lows[agree, :2], min_spread)
        plane = np.array(_fit_plane(lows[agree], shape))
    resid = cand[:, 2] - (cand[:, 0] * plane[0] + cand[:, 1] * plane[1] + plane[2])
    near = cand[np.abs(resid) <= inlier]
    if len(near) < min_cells:
        return None
    a, b, c = _fit_plane(near, shape)
    final = A @ np.array([a, b, c]) - z
    if (np.abs(final) <= inlier).sum() < max(min_cells, min_agree * len(lows)):
        return None
    if (final > 2 * inlier).sum() > max_below * len(lows):     # patches BELOW the plane
        return None
    if math.hypot(a, b) > max_slope or abs(c - floor_z) > window:
        return None
    return FloorPlane(a, b, c, int(len(near)))


def normalise_to_floor(levelled: np.ndarray, plane: FloorPlane | None,
                       floor_z: float) -> np.ndarray:
    """Points with z replaced by (height above `plane`) + floor_z: as if the
    floor were level and exactly where the configuration puts it. No plane:
    the points unchanged (the configured floor stands in)."""
    pts = np.asarray(levelled, dtype=float).reshape(-1, 3)
    if plane is None or len(pts) == 0:
        return pts
    out = pts.copy()
    out[:, 2] = pts[:, 2] - plane.z_at(pts[:, 0], pts[:, 1]) + floor_z
    return out


# Defaults of the floor estimate (estimate_floor's arguments); the node
# exposes each as a parameter `floor_<name>`.
FLOOR_PARAMS: dict[str, object] = {
    "floor_estimate": True,
    "floor_window": 0.25,       # m either side of the configured floor
    "floor_ring_min": 1.0,      # m, horizontal
    "floor_ring_max": 8.0,      # m, horizontal
    "floor_cell": 0.5,          # m, one lowest point per column this size
    "floor_inlier": 0.04,       # m
    "floor_min_cells": 8,
    "floor_max_slope": 0.2,     # residual pitch/roll after levelling, ~11 deg
    # A cloud with no fittable floor reuses the last one fitted this recently
    # (s) before the configured height stands in: a step or two of occlusion
    # should not drop to the fallback. Short, because the body's pitch moves.
    "floor_hold_s": 0.5,
}


def floor_from_cloud(levelled: np.ndarray, floor_z: float, cfg: dict) -> FloorPlane | None:
    """estimate_floor with the node's parameters (FLOOR_PARAMS keys; any
    missing one takes its default)."""
    cfg = {**FLOOR_PARAMS, **{k: cfg[k] for k in FLOOR_PARAMS if k in cfg}}
    if not cfg["floor_estimate"]:
        return None
    return estimate_floor(
        levelled, floor_z, window=float(cfg["floor_window"]),
        ring_min=float(cfg["floor_ring_min"]), ring_max=float(cfg["floor_ring_max"]),
        cell=float(cfg["floor_cell"]), inlier=float(cfg["floor_inlier"]),
        min_cells=int(cfg["floor_min_cells"]), max_slope=float(cfg["floor_max_slope"]))


# The robot's body for the obstacle cloud's self-filter (body_box_in_level_frame):
# its outline in base_link, RENDERED from the local costmap's footprint by
# obstacle_overlay.py and never written by hand. NaN here, so a node started
# without the rendered overlay refuses rather than cropping nothing.
BODY_KEYS = ("body_x_min", "body_x_max", "body_y_min", "body_y_max")

# The node's obstacle-cloud parameters and their defaults. `obstacle_cloud` is
# False: with it False the node does exactly what it did before the obstacle
# cloud existed. The heights, the mount and the body default to NaN, so turning
# it on without the overlay (config/obstacle_cloud.yaml, rendered) and the
# launch's lidar_x/_y/_z refuses rather than slicing at a height nobody chose
# or cropping a body nobody placed.
OBSTACLE_PARAMS: dict[str, object] = {
    "obstacle_cloud": False,
    "obstacle_topic": "/obstacle_cloud",
    "obstacle_lo": 0.05,               # m above the floor
    "obstacle_hi": 0.9,                # m above the floor
    "base_link_height": math.nan,      # m, base_link above the floor (overlay)
    "lidar_x": math.nan,               # m, base_link -> livox_level x (launch)
    "lidar_y": math.nan,               # m, base_link -> livox_level y (launch)
    "lidar_z": math.nan,               # m, base_link -> livox_level z (launch)
    # Horizontal, from the lidar: the lidar's own housing. The body is cut by
    # the box below, not by this circle (body_box_in_level_frame says why).
    "obstacle_range_min": 0.15,
    "obstacle_range_max": 1.7,         # m, horizontal from the lidar
    "obstacle_cell": 0.05,             # m, one point per voxel this size
    "obstacle_max_points": 3000,
    **{k: math.nan for k in BODY_KEYS},  # m, in base_link (rendered)
    "body_padding": 0.05,              # m, added to the body box on every side
    **FLOOR_PARAMS,
}


def obstacle_cloud_from(levelled: np.ndarray, cfg: dict,
                        recent: FloorPlane | None = None) -> tuple[np.ndarray, FloorPlane | None]:
    """The whole obstacle-cloud step for one levelled cloud, as the node runs
    it: find the floor, re-express heights against it, cut the band, drop the
    robot's own body, thin and cap. `cfg` is the node's parameters plus
    lidar_x/_y/_z (obstacle_config_problem must have accepted it). `recent` is
    the last floor fitted within floor_hold_s, used when this cloud's floor
    cannot be fitted; only without either does the configured floor stand in.
    Returns (float32 points to publish, the floor fitted in THIS cloud or
    None)."""
    h_link, lidar_z = float(cfg["base_link_height"]), float(cfg["lidar_z"])
    floor_z = -lidar_height_above_floor(h_link, lidar_z)
    z_lo, z_hi = band_in_level_frame(float(cfg["obstacle_lo"]), float(cfg["obstacle_hi"]),
                                     h_link, lidar_z)
    plane = floor_from_cloud(levelled, floor_z, cfg)
    pts = normalise_to_floor(levelled, plane if plane is not None else recent, floor_z)
    low = obstacle_points(pts, z_lo, z_hi, float(cfg["obstacle_range_min"]),
                          float(cfg["obstacle_range_max"]), float(cfg["obstacle_cell"]),
                          int(cfg["obstacle_max_points"]),
                          body=body_box_in_level_frame(cfg),
                          body_yaw=float(cfg.get("lidar_yaw", 0.0)))
    return low, plane


def live_settings(cfg: dict, mount) -> dict:
    """What the node levels, crops, cuts and stamps by, for the live mount
    (nav_stack/live_mount.py): `mount` is the file's Mount, or None when there
    is no usable file -- and then every value is the node's own parameter,
    exactly as before the file existed:

      rotation   level_rotation(floor_slope_x, floor_slope_y), None when both 0
      slopes     (floor_slope_x, floor_slope_y)
      frame_id   cfg frame_id
      lidar_x/_y/_z, lidar_yaw (rad, 0)

    With a mount: the slopes from its pitch and roll (live_mount.
    slopes_from_tilt), x/y/z and yaw from it, and the scan frame versioned
    (live_mount.scan_frame_for: AMCL caches a frame's pose)."""
    from nav_stack.live_mount import scan_frame_for, slopes_from_tilt

    if mount is None:
        slopes = (float(cfg["floor_slope_x"]), float(cfg["floor_slope_y"]))
        return {"slopes": slopes,
                "rotation": None if slopes == (0.0, 0.0) else level_rotation(*slopes),
                "frame_id": cfg["frame_id"],
                "lidar_x": cfg.get("lidar_x", math.nan), "lidar_y": cfg.get("lidar_y", math.nan),
                "lidar_z": cfg.get("lidar_z", math.nan), "lidar_yaw": 0.0}
    slopes = slopes_from_tilt(mount.pitch_deg, mount.roll_deg)
    return {"slopes": slopes,
            "rotation": None if slopes == (0.0, 0.0) else level_rotation(*slopes),
            "frame_id": scan_frame_for(cfg["frame_id"], mount),
            "lidar_x": mount.x_m, "lidar_y": mount.y_m, "lidar_z": mount.z_m,
            "lidar_yaw": mount.yaw_rad}


def obstacle_config_problem(cfg: dict) -> str | None:
    """Why the obstacle cloud cannot run with this configuration, or None.

    The band is only meaningful in a LEVEL frame placed in the TF tree
    (nav.launch.py's livox_level), at heights somebody set."""
    if not cfg.get("frame_id"):
        return ("frame_id is empty: the obstacle band is cut in the level frame and "
                "must be stamped with it (livox_level)")
    for name in ("base_link_height", "lidar_x", "lidar_y", "lidar_z"):
        v = float(cfg[name])
        if not math.isfinite(v):
            return f"{name} is not set (it comes from config/obstacle_cloud.yaml / nav.launch.py)"
    for name in BODY_KEYS:
        if not math.isfinite(float(cfg[name])):
            return (f"{name} is not set: the body box is rendered from the local costmap's "
                    "footprint by nav.launch.py (obstacle_overlay.py)")
    if not (float(cfg["body_x_min"]) < 0.0 < float(cfg["body_x_max"])
            and float(cfg["body_y_min"]) < 0.0 < float(cfg["body_y_max"])):
        return ("the body box must contain base_link (body_x_min < 0 < body_x_max, "
                "body_y_min < 0 < body_y_max)")
    if not 0.0 <= float(cfg["body_padding"]) < 0.5:
        return f"body_padding must be 0 to 0.5 m, not {cfg['body_padding']}"
    if float(cfg["obstacle_hi"]) <= float(cfg["obstacle_lo"]):
        return f"obstacle_hi {cfg['obstacle_hi']} is not above obstacle_lo {cfg['obstacle_lo']}"
    if lidar_height_above_floor(float(cfg["base_link_height"]), float(cfg["lidar_z"])) <= 0.0:
        return "base_link_height + lidar_z puts the lidar at or below the floor"
    try:  # the slicer's own argument checks, on no points
        obstacle_points(np.zeros((0, 3)), 0.0, 1.0, float(cfg["obstacle_range_min"]),
                        float(cfg["obstacle_range_max"]), float(cfg["obstacle_cell"]),
                        int(cfg["obstacle_max_points"]))
    except ValueError as e:
        return str(e)
    f = dict(FLOOR_PARAMS)
    f.update({k: cfg[k] for k in FLOOR_PARAMS if k in cfg})
    if f["floor_estimate"]:
        if not 0.0 < float(f["floor_window"]) < lidar_height_above_floor(
                float(cfg["base_link_height"]), float(cfg["lidar_z"])):
            return "floor_window must be positive and less than the lidar's height"
        if not 0.0 <= float(f["floor_ring_min"]) < float(f["floor_ring_max"]):
            return "need 0 <= floor_ring_min < floor_ring_max"
        if float(f["floor_cell"]) <= 0.0 or float(f["floor_inlier"]) <= 0.0 \
                or int(f["floor_min_cells"]) < 3:
            return "floor_cell and floor_inlier must be positive, floor_min_cells >= 3"
    return None


XYZ_POINT_STEP = 12  # three float32s


def xyz_pointcloud2_data(points: np.ndarray) -> bytes:
    """The PointCloud2 `data` buffer for (M, 3) points laid out as x, y, z
    float32 at offsets 0, 4, 8 (point_step 12), little-endian."""
    return np.ascontiguousarray(points, dtype="<f4").reshape(-1, 3).tobytes()


def input_is_silent(last_rx: float, now: float, timeout_s: float) -> bool:
    """Whether no cloud has arrived for longer than `timeout_s`.

    `last_rx` is the time of the last cloud, or the node's start before the
    first one, so a driver still coming up gets the whole timeout. Both on one
    monotonic clock.
    """
    return now - last_rx > timeout_s


def main(argv=None) -> None:
    """ROS 2 entry point: /livox/lidar (PointCloud2) -> /scan (LaserScan).

    rclpy is imported HERE, not at module scope, so the pure function above
    stays importable -- and testable -- on a machine with no ROS 2 installed.

    ⚠️ Expects the driver's PointCloud2 output, i.e. `xfer_format: 0`. The
    MID360s launch file used for surveying publishes livox_ros_driver2/CustomMsg
    instead, because that is what FAST-LIO2 consumes. FAST-LIO2 is not running
    during navigation, so the nav launch file sets the PointCloud2 format; if
    this node reports no input, that parameter is the first thing to check.
    """
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan, PointCloud2

    rclpy.init(args=argv)
    node = Node("cloud_to_scan")
    p = node.declare_parameters("", [
        ("input_topic", "/livox/lidar"),
        ("output_topic", "/scan"),
        ("band_lo", 0.2),
        ("band_hi", 0.8),
        ("bins", 360),
        ("range_min", 0.3),
        ("range_max", 40.0),
        ("frame_id", ""),          # empty: keep the cloud's own frame
        # How the floor slopes in the LIDAR's frame, z = x*floor_slope_x +
        # y*floor_slope_y, as tilt.py measures it from a survey. 0, 0 = mounted
        # level. Non-zero levels every frame before banding, which puts the
        # scan in a frame that is NOT the lidar's -- so set frame_id to a level
        # frame at the lidar (nav.launch.py's livox_level) whenever these are.
        ("floor_slope_x", 0.0),
        ("floor_slope_y", 0.0),
        # The obstacle cloud (OFF unless config/obstacle_cloud.yaml is loaded,
        # i.e. nav.launch.py obstacle_cloud:=true). OBSTACLE_PARAMS above.
        *OBSTACLE_PARAMS.items(),
        # Short flights (0.0.59, crossing_mask.py): the map's zones.json and
        # the floor it is on. Empty: no point is ever dropped for a flight.
        ("crossings_file", ""),
        ("crossings_floor", 0),
    ])
    cfg = {x.name: x.value for x in p}
    # The mount, live (nav_stack/live_mount.py): the bridge's
    # ~/.config/roverhub/lidar_mount.json when it exists, these parameters
    # when it does not. `live` is replaced whole on a change, so a cloud
    # being processed sees one mount or the other, never a mix.
    from nav_stack.live_mount import POLL_S, MountWatcher
    watcher = MountWatcher()
    mount, _ = watcher.poll()
    live = {"s": live_settings(cfg, mount)}
    if watcher.problem:
        node.get_logger().error(f"mount file NOT used: {watcher.problem}; using parameters")
    if live["s"]["rotation"] is not None and not cfg["frame_id"]:
        node.get_logger().warn(
            "levelling is on but frame_id is empty, so the level scan will be "
            "stamped with the PITCHED lidar frame -- set frame_id to a level frame")

    # ---- the obstacle cloud, only when asked for ----------------------------
    # With obstacle_cloud False nothing below is created and on_cloud takes
    # exactly the path it always took. A configuration that cannot work logs
    # an error and leaves the node as it was without the obstacle cloud: /scan,
    # and so localisation, never depends on it.
    obstacle = None

    def obstacle_settings(s: dict) -> "dict | None":
        """The band, floor and crop for live settings `s`, logged; None with
        an error logged when they cannot work."""
        ocfg = {**cfg, "lidar_x": s["lidar_x"], "lidar_y": s["lidar_y"],
                "lidar_z": s["lidar_z"], "lidar_yaw": s["lidar_yaw"], "frame_id": s["frame_id"]}
        problem = obstacle_config_problem(ocfg)
        if problem:
            node.get_logger().error(f"obstacle cloud NOT published: {problem}")
            return None
        h_link, lidar_z = float(ocfg["base_link_height"]), float(ocfg["lidar_z"])
        z_lo, z_hi = band_in_level_frame(ocfg["obstacle_lo"], ocfg["obstacle_hi"], h_link, lidar_z)
        o_lo, o_hi = band_in_odom(ocfg["obstacle_lo"], ocfg["obstacle_hi"], h_link)
        floor_at = floor_visible_from(lidar_height_above_floor(h_link, lidar_z), *s["slopes"])
        if ocfg["obstacle_range_max"] >= floor_at:
            node.get_logger().warn(
                f"obstacle_range_max {ocfg['obstacle_range_max']} m reaches the floor, "
                f"which this mount sees from {floor_at:.2f} m: floor returns in the "
                f"band will be marked as obstacles")
        bx_lo, bx_hi, by_lo, by_hi = body_box_in_level_frame(ocfg)
        node.get_logger().info(
            f"obstacle cloud ON: {ocfg['obstacle_topic']}, "
            f"{ocfg['obstacle_lo']}-{ocfg['obstacle_hi']} m above the floor = "
            f"z {z_lo:.3f}..{z_hi:.3f} in {ocfg['frame_id']}, {o_lo:.3f}..{o_hi:.3f} in odom; "
            f"range {ocfg['obstacle_range_min']}-{ocfg['obstacle_range_max']} m; "
            f"body cropped: x {ocfg['body_x_min']}..{ocfg['body_x_max']}, "
            f"y {ocfg['body_y_min']}..{ocfg['body_y_max']} in base_link + "
            f"{ocfg['body_padding']} m = x {bx_lo:.3f}..{bx_hi:.3f}, "
            f"y {by_lo:.3f}..{by_hi:.3f} at the lidar, turned by yaw "
            f"{math.degrees(ocfg['lidar_yaw']):.2f} deg "
            f"(lidar at {ocfg['lidar_x']}, {ocfg['lidar_y']}); "
            f"cell {ocfg['obstacle_cell']} m, cap {ocfg['obstacle_max_points']} points; "
            f"floor visible from {floor_at:.2f} m at the configured height; "
            f"floor fitted per cloud: "
            f"{'ON' if ocfg['floor_estimate'] else 'OFF (configured height only)'}")
        return {"cfg": ocfg, "z_lo": z_lo, "z_hi": z_hi,
                "floor_z": -lidar_height_above_floor(h_link, lidar_z)}

    if cfg["obstacle_cloud"]:
        settings = obstacle_settings(live["s"])
        if settings is not None:
            obstacle = {"capped": 0, "warned": 0.0, "clouds": 0, "floors": 0, "held": 0,
                        "last_floor": None, "last_floor_at": -math.inf, "reported": 0.0,
                        "settings": settings}

    def on_mount_tick() -> None:
        """Re-read the mount file; on a change, swap in the new settings. The
        obstacle cloud keeps its last good settings if the new ones cannot
        work (the error says why). Never raises: an exception out of a timer
        would end the node's spin."""
        try:
            new_mount, changed = watcher.poll()
            if not changed:
                return
            if watcher.problem:
                node.get_logger().error(f"mount file NOT used: {watcher.problem}; using parameters")
            s = live_settings(cfg, new_mount)
            if obstacle is not None:
                settings = obstacle_settings(s)
                if settings is not None:
                    obstacle["settings"] = settings
                    obstacle["last_floor"] = None   # fitted under the old levelling
            live["s"] = s
            node.get_logger().info(
                f"mount {'from ' + str(watcher.path) if new_mount else 'from parameters'}: "
                f"floor_slope {s['slopes'][0]:.4f}, {s['slopes'][1]:.4f}; "
                f"frame {s['frame_id']}; lidar at {s['lidar_x']}, {s['lidar_y']}, {s['lidar_z']}")
        except Exception as exc:  # noqa: BLE001
            node.get_logger().error(f"mount re-read failed: {exc!r}")

    node.create_timer(POLL_S, on_mount_tick)

    # A scan is a sensor stream: best effort, keep the newest. A reliable
    # reader here would also fail to match a best-effort driver, which is the
    # silent no-match that costs an afternoon every time.
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    pub = node.create_publisher(LaserScan, cfg["output_topic"], qos)
    if obstacle is not None:
        from sensor_msgs.msg import PointField
        obstacle["pub"] = node.create_publisher(PointCloud2, cfg["obstacle_topic"], qos)
        obstacle["fields"] = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32,
                                         count=1) for i, n in enumerate("xyz")]

    import array
    import time

    # ---- short flights: the obstacle cloud drops a reviewed flight's steps ----
    crossing = None
    if obstacle is not None and cfg["crossings_file"]:
        import tf2_ros
        from rclpy.time import Time

        from nav_stack import crossing_mask
        tf_buffer = tf2_ros.Buffer()
        crossing = {"file": crossing_mask.CrossingFile(cfg["crossings_file"], int(cfg["crossings_floor"])),
                    "tf": tf_buffer, "listener": tf2_ros.TransformListener(tf_buffer, node, spin_thread=True),
                    "dropped": 0, "reported": 0.0, "Time": Time, "mask": crossing_mask}
        node.get_logger().info(f"obstacle cloud: short flights from {cfg['crossings_file']} "
                               f"(floor {cfg['crossings_floor']}) are kept out of it")

    def drop_flight_steps(low, frame_id, floor_z):
        """The obstacle cloud without a crossable flight's steps (crossing_mask).
        Any failure -- no map pose yet, no file -- drops nothing."""
        flights = crossing["file"].flights()
        if not flights or len(low) == 0:
            return low
        m = crossing["mask"]
        try:
            t = crossing["tf"].lookup_transform("map", frame_id, crossing["Time"]())
        except Exception:  # noqa: BLE001 -- no pose: keep every point
            return low
        tr, q = t.transform.translation, t.transform.rotation
        yaw = m.yaw_of((q.x, q.y, q.z, q.w))
        xy = m.transform_xy(low[:, :2], tr.x, tr.y, yaw)
        keep = m.keep_points(xy, low[:, 2] - floor_z, (tr.x, tr.y), flights)
        dropped = int((~keep).sum())
        if dropped:
            crossing["dropped"] += dropped
            now = time.monotonic()
            if now - crossing["reported"] > 30.0:
                crossing["reported"] = now
                node.get_logger().info(f"obstacle cloud: {crossing['dropped']} points on short flights "
                                       "dropped so far")
        return low[keep]

    rx = {"last": time.monotonic(), "seen": False}

    def on_cloud(msg: PointCloud2) -> None:
        rx["last"] = time.monotonic()
        rx["seen"] = True
        pts = xyz_from_pointcloud2(msg.fields, msg.data, msg.point_step,
                                   msg.width * msg.height, msg.is_bigendian)
        s = live["s"]   # one mount for this whole cloud
        rotation = s["rotation"]
        if obstacle is None:
            scan = cloud_to_scan(
                pts, band_lo=cfg["band_lo"], band_hi=cfg["band_hi"], bins=int(cfg["bins"]),
                range_max=cfg["range_max"], range_min=cfg["range_min"], rotation=rotation,
            )
        else:
            # Level once, reuse for both. Same scan as the branch above.
            pts = level_points(pts, rotation)
            scan = cloud_to_scan(
                pts, band_lo=cfg["band_lo"], band_hi=cfg["band_hi"], bins=int(cfg["bins"]),
                range_max=cfg["range_max"], range_min=cfg["range_min"], rotation=None,
            )
        out = LaserScan()
        out.header = msg.header
        # Stamped with THIS host's clock, as odom_tf stamps odometry: the
        # lidar's stamps are not this host's (~7 s ahead on 2026-11-10), and a
        # scan from the future makes AMCL's transform lookups fail.
        out.header.stamp = node.get_clock().now().to_msg()
        if s["frame_id"]:
            out.header.frame_id = s["frame_id"]
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        # scan_time/time_increment stay 0.0: the Mid-360 is non-repetitive, so
        # a per-beam time would be a fiction. AMCL does not use them.
        out.ranges = [float(r) for r in scan.ranges]
        pub.publish(out)
        if obstacle is not None:
            publish_obstacles(pts, out.header.stamp, s["frame_id"])

    def publish_obstacles(levelled, stamp, frame_id) -> None:
        """After /scan, so AMCL's input is never delayed by this. Same stamp
        (this host's clock, on receipt) and the level frame, so the costmap's
        TF lookup resolves exactly as it does for /scan."""
        now = time.monotonic()
        recent = obstacle["last_floor"] \
            if now - obstacle["last_floor_at"] <= float(cfg["floor_hold_s"]) else None
        settings = obstacle["settings"]
        low, plane = obstacle_cloud_from(levelled, settings["cfg"], recent)
        if crossing is not None:
            low = drop_flight_steps(low, frame_id, settings["floor_z"])
        # How often the floor was found, and where, every 30 s: the first
        # thing to read when the band misbehaves (README, "Before trusting it").
        obstacle["clouds"] += 1
        if plane is not None:
            obstacle["floors"] += 1
            obstacle["last_floor"] = plane
            obstacle["last_floor_at"] = now
        elif recent is not None:
            obstacle["held"] += 1
        if now - obstacle["reported"] > 30.0:
            obstacle["reported"] = now
            f = obstacle["last_floor"]
            seen = (f"last floor {-f.c:.3f} m below the lidar, slope {f.slope:.3f}, "
                    f"{f.inliers} points" if f is not None else "no floor fitted yet")
            node.get_logger().info(
                f"obstacle cloud: floor fitted in {obstacle['floors']} of "
                f"{obstacle['clouds']} clouds, the last one held in {obstacle['held']}, "
                f"the rest at the configured {-settings['floor_z']:.3f} m; {seen}")
        if len(low) >= int(cfg["obstacle_max_points"]):
            obstacle["capped"] += 1
            now = time.monotonic()
            if now - obstacle["warned"] > 10.0:
                obstacle["warned"] = now
                node.get_logger().warn(
                    f"obstacle cloud hit its {cfg['obstacle_max_points']}-point cap "
                    f"({obstacle['capped']} frames so far): points are being thinned "
                    f"evenly, so small things may be missed")
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = frame_id
        cloud.height = 1
        cloud.width = len(low)
        cloud.fields = obstacle["fields"]
        cloud.is_bigendian = False
        cloud.point_step = XYZ_POINT_STEP
        cloud.row_step = XYZ_POINT_STEP * len(low)
        # An array('B') is taken as is; plain bytes would be checked element
        # by element in Python by the generated setter.
        cloud.data = array.array("B", xyz_pointcloud2_data(low))
        cloud.is_dense = True
        obstacle["pub"].publish(cloud)

    node.create_subscription(PointCloud2, cfg["input_topic"], on_cloud, qos)

    # Input watchdog. Several times on 2026-11-10 this node went deaf: alive at
    # 1-3% CPU, receiving nothing, while the driver kept publishing and a NEW
    # PROCESS got every cloud. Recreating the subscription inside this process
    # did not help (31 attempts, nothing) -- the whole participant goes deaf --
    # so the node exits and nav.launch.py respawns it. AMCL meanwhile reads
    # nothing and the robot goes lost, which fails safe. Cause not yet known.
    timeout_s = 3.0
    # Until the first cloud, discovery on a busy host can take several seconds;
    # a 3 s limit there respawned healthy nodes in a loop on 2026-11-10.
    startup_s = 15.0

    def watchdog() -> None:
        limit = timeout_s if rx["seen"] else startup_s
        if input_is_silent(rx["last"], time.monotonic(), limit):
            node.get_logger().error(
                f"no {cfg['input_topic']} for {limit:.0f} s -- exiting so the "
                f"launch file respawns this node")
            raise SystemExit(1)

    node.create_timer(1.0, watchdog)
    node.get_logger().info(
        f"cloud_to_scan: {cfg['input_topic']} -> {cfg['output_topic']}, "
        f"band {cfg['band_lo']}-{cfg['band_hi']} m, {cfg['bins']} bins, "
        f"range {cfg['range_min']}-{cfg['range_max']} m")
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGINT / SIGTERM: launch, systemd and Ctrl-C all stop a node this
        # way, and Humble reports it by raising out of spin(). It is the
        # normal end of the node's life, not a fault.
        pass
    finally:
        node.destroy_node()
        # rclpy installs its own SIGINT/SIGTERM handler that already shuts the
        # context down; a second shutdown raises RCLError and makes a clean stop
        # read as a crash in every launch log.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
