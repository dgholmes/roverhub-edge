"""The lidar-mount measurements the nav relay child makes while the robot works.

The relay (nav_relay_process.py, LIDAR CALIBRATION) has the scan, odometry,
TF and the lidar's IMU; the bridge has none of them. So the relay finds the
moments worth measuring and does the scan matching -- numpy, which the bridge
does not have -- and sends up two kinds of line, each a handful of numbers.
mount_estimator.py on the bridge side turns them into the estimate.

  {"calib_turn": {"a": [dx, dy, dyaw], "b": [dx, dy, dyaw] | null,
                  "fit": f | null, "rms": f | null, "reason": null | str,
                  "dt": s, "t": monotonic}}
        one turn on the spot. `a` the body's motion by odometry, `b` the
        lidar's by matching the end scan against the start scan, both in the
        frame at the start (mount_estimator's module doc). `b` null with a
        `reason` when the match failed: "few_points", "poor_fit",
        "ambiguous", "no_map" (never: the map is the start scan).
  {"calib_tilt": {"ax", "ay", "az": f, "n": count, "t": monotonic}}
        the mean of /livox/imu's linear acceleration over one block of
        TILT_BLOCK_S standing still.

TURNS ON THE SPOT (TurnDetector)
--------------------------------
Fed every new /scan with base_link's pose in odom at the scan's stamp and
whether the robot was QUIET then -- still by odometry (StillWindow) for at
least QUIET_MIN_S, so the scan is not smeared by motion. It keeps an anchor:
the latest quiet scan. Each quiet scan after it either
  * has turned at least MIN_TURN_DEG from the anchor (yaw accumulated scan to
    scan, so more than half a turn counts): a window (anchor, this scan),
    and this scan becomes the anchor;
  * has turned less than REFRESH_DEG: it becomes the anchor (nothing
    happened);
  * is in between: kept waiting -- a turn made in two pushes still counts.
The anchor is dropped when the body strays more than MAX_BODY_TRANS_M from
it (that was a walk, not a turn on the spot) or after MAX_WINDOW_S.

Normal work makes these: Nav2 turning to face a goal before it walks, an
operator turning the robot round with the remote or the console. The robot
has to stop between them; a turn flowing straight into a walk gives none.

MATCHING TWO SCANS (match_scans)
--------------------------------
The start scan becomes a little map -- its points gridded at MATCH_CELL_M,
scan_locate's distance field over them -- and scan_locate's own search finds
the end scan in it: +-MATCH_RADIUS_M, odometry's turn +-MATCH_YAW_DEG, the
same fit and rival rules as Set position (MIN_FIT, MIN_RIVAL_RATIO), so a
corridor that slides along itself is refused as "ambiguous". A point-to-line
ICP then refines it below the grid's 1.25 cm step. Odometry gives only the
search's centre heading; the answer is the scans'.

STANDING STILL (TiltAccumulator)
--------------------------------
Fed /livox/imu (one message in IMU_DECIMATE) with whether odometry says the
robot is still. A block is TILT_BLOCK_S of consecutive samples with the gyro
under STILL_GYRO_RAD_S, the body still, no gap over MAX_IMU_GAP_S; any other
sample starts again. The rules are fit_lidar_offset.still_mask's.

Pure functions and classes; numpy only inside match_scans and icp_refine,
imported there, so the detector and the accumulator test without it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional, Tuple

Pose = Tuple[float, float, float]

# ---- the rules ----------------------------------------------------------------
QUIET_MIN_S = 0.5          # still by odometry this long before a scan counts as quiet
MIN_TURN_DEG = 30.0        # mount_estimator.MIN_TURN_DEG
REFRESH_DEG = 5.0
MAX_BODY_TRANS_M = 0.30
MAX_WINDOW_S = 30.0
CALIB_TICK_HZ = 5.0
MATCH_CELL_M = 0.05
MATCH_RADIUS_M = 0.8       # the lidar's chord: 2 d sin(theta/2), 0.47 m at d 0.234, 180 deg
MATCH_STEP_M = 0.05
MATCH_YAW_DEG = 6.0
MATCH_STEP_DEG = 1.5
MATCH_MAX_RANGE_M = 12.0
ICP_POINTS = 600
ICP_ITERS = 25
STILL_GYRO_RAD_S = 0.1     # fit_lidar_offset.STILL_GYRO_RAD_S
TILT_BLOCK_S = 2.0         # fit_lidar_offset.STILL_MIN_S
MAX_IMU_GAP_S = 0.5
MIN_BLOCK_SAMPLES = 10
IMU_TOPIC = "/livox/imu"
IMU_DECIMATE = 10          # one /livox/imu message in this many: ~20 Hz of its 200


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def rel(p0: Pose, p1: Pose) -> Pose:
    """p1 in p0's frame (fit_lidar_offset.rel)."""
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return c * dx + s * dy, -s * dx + c * dy, _wrap(p1[2] - p0[2])


# ---- turns on the spot ------------------------------------------------------------

@dataclass(frozen=True)
class Key:
    t: float
    pose: Pose
    payload: Any


@dataclass(frozen=True)
class TurnWindow:
    start: Key
    end: Key
    turned: float   # radians, accumulated (may exceed pi)

    @property
    def body_motion(self) -> Pose:
        """`a`: the body's motion in base_link at the start, with the
        accumulated turn as its angle."""
        dx, dy, _ = rel(self.start.pose, self.end.pose)
        return dx, dy, self.turned


class TurnDetector:
    def __init__(self, min_turn_deg: float = MIN_TURN_DEG, refresh_deg: float = REFRESH_DEG,
                 max_trans_m: float = MAX_BODY_TRANS_M, max_window_s: float = MAX_WINDOW_S) -> None:
        self._min = math.radians(min_turn_deg)
        self._refresh = math.radians(refresh_deg)
        self._max_trans = max_trans_m
        self._max_s = max_window_s
        self.anchor: Optional[Key] = None
        self._last: Optional[Pose] = None
        self._turned = 0.0
        self._strayed = 0.0

    def _anchor(self, key: Optional[Key]) -> None:
        self.anchor = key
        self._last = key.pose if key else None
        self._turned = 0.0
        self._strayed = 0.0

    def add(self, t: float, pose: Optional[Pose], quiet: bool, payload: Any = None) -> Optional[TurnWindow]:
        if pose is None or not all(math.isfinite(v) for v in pose):
            return None
        key = Key(t, tuple(float(v) for v in pose), payload)
        if self.anchor is None:
            if quiet:
                self._anchor(key)
            return None
        self._turned += _wrap(key.pose[2] - self._last[2])
        self._last = key.pose
        a = self.anchor.pose
        self._strayed = max(self._strayed, math.hypot(key.pose[0] - a[0], key.pose[1] - a[1]))
        if self._strayed > self._max_trans or t - self.anchor.t > self._max_s:
            self._anchor(key if quiet else None)
            return None
        if not quiet:
            return None
        if abs(self._turned) >= self._min:
            window = TurnWindow(self.anchor, key, self._turned)
            self._anchor(key)
            return window
        if abs(self._turned) <= self._refresh:
            self._anchor(key)
        return None


# ---- standing still -----------------------------------------------------------------

class TiltAccumulator:
    def __init__(self, block_s: float = TILT_BLOCK_S, max_gyro: float = STILL_GYRO_RAD_S,
                 max_gap_s: float = MAX_IMU_GAP_S, min_samples: int = MIN_BLOCK_SAMPLES) -> None:
        self._block_s, self._max_gyro = block_s, max_gyro
        self._max_gap_s, self._min_samples = max_gap_s, min_samples
        self._reset()
        self._last_t: Optional[float] = None

    def _reset(self) -> None:
        self._start: Optional[float] = None
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0

    def add(self, t: float, acc, gyro, body_still: bool) -> Optional[dict]:
        """One IMU sample. Returns a calib_tilt body when a block completes."""
        gap = self._last_t is not None and t - self._last_t > self._max_gap_s
        self._last_t = t
        values = (*acc, *gyro)
        ok = (body_still and all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
              and math.sqrt(sum(g * g for g in gyro)) < self._max_gyro)
        if not ok or gap:
            self._reset()
            if not ok:
                return None
        if self._start is None:
            self._start = t
        for i in range(3):
            self._sum[i] += float(acc[i])
        self._n += 1
        if t - self._start >= self._block_s and self._n >= self._min_samples:
            n = self._n
            mean = [v / n for v in self._sum]
            self._reset()
            return {"ax": mean[0], "ay": mean[1], "az": mean[2], "n": n, "t": t}
        return None


# ---- matching two scans ----------------------------------------------------------------

@dataclass(frozen=True)
class Match:
    pose: Optional[Pose]       # the end scan's frame in the start scan's frame
    fit: Optional[float]
    rms: Optional[float]
    reason: Optional[str]      # None when accepted


def scan_map(points, cell: float = MATCH_CELL_M):
    """scan_locate.LocateMap of one scan's points: each point's cell occupied."""
    import numpy as np

    import scan_locate

    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    margin = scan_locate.DIST_CAP_M + 2 * cell
    lo = pts.min(axis=0) - margin
    size = np.ceil((pts.max(axis=0) + margin - lo) / cell).astype(int) + 1
    occ = np.zeros((int(size[1]), int(size[0])), dtype=bool)
    ij = np.floor((pts - lo) / cell).astype(int)
    occ[ij[:, 1], ij[:, 0]] = True
    return scan_locate.build_locate_map(occ, cell, lo)


def _normals(ref, k: int = 6):
    """Unit normal of each reference point from its k nearest neighbours, and
    whether the neighbourhood is a line (smallest/largest spread < 0.1)."""
    import numpy as np

    d2 = ((ref[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2)
    nn = np.argsort(d2, axis=1)[:, :k]
    nb = ref[nn]                                   # (N, k, 2)
    c = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", c, c) / k
    evals, evecs = np.linalg.eigh(cov)
    normal = evecs[:, :, 0]                       # smallest eigenvalue's vector
    line = evals[:, 0] < 0.1 * np.maximum(evals[:, 1], 1e-12)
    return normal, line


def icp_refine(ref, pts, start: Pose, iters: int = ICP_ITERS, max_pair_m: float = 0.10):
    """Point-to-line ICP of `pts` onto `ref` (both (N, 2)) from `start`.
    Returns (pose, inlier share, inlier RMS m)."""
    import numpy as np

    ref = np.asarray(ref, dtype=float)
    pts = np.asarray(pts, dtype=float)
    normal, line = _normals(ref)
    x, y, th = start
    share, rms = 0.0, math.inf
    for i in range(iters):
        tol = max(0.05, max_pair_m * (1.0 - i / max(1, iters - 1)))
        c, s = math.cos(th), math.sin(th)
        rot = np.column_stack([c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]])
        moved = rot + (x, y)
        d2 = ((moved[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2)
        j = np.argmin(d2, axis=1)
        dist = np.sqrt(d2[np.arange(len(pts)), j])
        use = (dist <= tol) & line[j]
        if use.sum() < 10:
            return (x, y, th), 0.0, math.inf
        n = normal[j[use]]
        r = ((moved[use] - ref[j[use]]) * n).sum(axis=1)
        perp = np.column_stack([-rot[use, 1], rot[use, 0]])
        J = np.column_stack([(perp * n).sum(axis=1), n[:, 0], n[:, 1]])
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        th, x, y = th + float(step[0]), x + float(step[1]), y + float(step[2])
        share = float(use.mean())
        rms = float(np.sqrt(np.mean(r * r)))
        if np.max(np.abs(step)) < 1e-6:
            break
    return (x, y, _wrap(th)), share, rms


def match_scans(start_points, end_points, yaw_seed: float) -> Match:
    """The end scan's frame in the start scan's frame (module doc)."""
    import numpy as np

    import scan_locate

    def clean(p):
        p = np.asarray(p, dtype=float).reshape(-1, 2)
        p = p[np.all(np.isfinite(p), axis=1)]
        p = p[np.hypot(p[:, 0], p[:, 1]) <= MATCH_MAX_RANGE_M]
        return scan_locate.grid_points(p, MATCH_CELL_M)

    p0, p1 = clean(start_points), clean(end_points)
    if len(p0) < scan_locate.MIN_SCAN_POINTS or len(p1) < scan_locate.MIN_SCAN_POINTS:
        return Match(None, None, None, "few_points")
    lmap = scan_map(p0)
    k = int(round(MATCH_YAW_DEG / MATCH_STEP_DEG))
    yaws = yaw_seed + np.radians(MATCH_STEP_DEG * np.arange(-k, k + 1, dtype=float))
    found = scan_locate._locate(lmap, p1, (0.0, 0.0, yaw_seed), MATCH_RADIUS_M, MATCH_STEP_M,
                                yaws, MATCH_STEP_DEG, "coarse_table")
    if not found.accepted:
        return Match(found.pose, found.fit, None, found.reason)
    sub = p1[np.linspace(0, len(p1) - 1, min(len(p1), ICP_POINTS)).astype(int)]
    ref = p0[np.linspace(0, len(p0) - 1, min(len(p0), 2 * ICP_POINTS)).astype(int)]
    pose, share, rms = icp_refine(ref, sub, found.pose)
    if math.hypot(pose[0] - found.pose[0], pose[1] - found.pose[1]) > 0.1 \
            or abs(_wrap(pose[2] - found.pose[2])) > math.radians(2.0) or not math.isfinite(rms):
        # ICP wandered off the search's answer: trust neither
        return Match(found.pose, found.fit, None, "poor_fit")
    return Match(pose, float(found.fit), rms, None)


def turn_line(window: TurnWindow, match: Match) -> dict:
    """The calib_turn body for one window and its match."""
    a = window.body_motion
    body = {"a": [round(v, 5) for v in a], "b": None, "fit": None, "rms": None,
            "reason": match.reason, "dt": round(window.end.t - window.start.t, 3)}
    if match.reason is None and match.pose is not None:
        dx, dy, dyaw = match.pose
        # the scan's angle unwrapped next to the body's, so a >180 deg turn
        # compares as the same turn
        dyaw = a[2] + _wrap(dyaw - a[2])
        body["b"] = [round(dx, 5), round(dy, 5), round(dyaw, 5)]
        body["fit"] = round(float(match.fit), 4)
        body["rms"] = round(float(match.rms), 5)
    elif match.fit is not None:
        body["fit"] = round(float(match.fit), 4)
    return body
