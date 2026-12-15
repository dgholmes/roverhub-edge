"""Survey replay: a take's path judged against the robot's own leg odometry.

A *take* is one FAST-LIO2 trajectory for a survey (the live one is "original";
a re-run of the bag makes another). The *legs* are /foot_odom/data, the robot's
leg odometry, from the original bag. This module is the pure maths underneath
(design: docs/superpowers/specs/2026-11-19-survey-replay-design.md, 5.2-5.3):

  Track          stamps, positions, yaw and receive times of one stream;
  thin           the 200 Hz legs down to 10 Hz, by stamp;
  level_matrix   the rotation that takes measured gravity to +z;
  fit_rigid_2d   the legs fitted to a take (x, y, yaw and a z offset, NO
                 scale: the legs read ~0.88x short, 2026-11-11, and a scale
                 fit would hide exactly the drift this is here to show);
  fit_window     how long that fit looks: the first 30 s, or the first 3 m the
                 legs walk if that comes later;
  lateness_s     how late each pose arrived, relative to a steady stream;
  judge_segments the take cut into SEGMENT_S slices, each judged good / watch /
                 bad / standing / no_data against the legs.

Clocks (global rule): FAST-LIO2 poses are placed by their header stamps, the
legs by the bag's RECEIVE time -- their header stamps are on the robot's own
uptime-like clock and are never compared with anything. A Track's stamp_ns is
therefore already "the Jetson clock" for both; the caller picks which field of
the bag goes there.

The judgement is local and relative. Each segment compares path LENGTHS and
CHANGES of heading, which do not depend on how well the legs were fitted, so a
fit that is a little off cannot make a good segment bad. The leg odometry is
not ground truth; it is a second opinion that does not drift the way a lidar
odometry does.

On top of the maths, reading a bag into takes (5.2, 5.6 "Frames", 7a):

  read_track     /Odometry or /foot_odom/data as a Track (non-finite poses
                 dropped, sorted by the clock it is placed on);
  read_gravity   the mean /livox/imu acceleration over a couple of seconds;
  lidar_stamps   every /livox/lidar header stamp, cached as .npy;
  original_take  the live take, levelled by the IMU, with the legs fitted to
                 it -> pipeline/replay/original/{take,paths,segments}.json;
  import_take    a hand-run replay's /Odometry, levelled at its own first pose
                 and placed in the original take's frame (fitted to the
                 original over its first 30 s, or to the legs where the
                 original drifted) -> pipeline/replay/manual-<slug>/...
  rebuild_take   the same for the rebuild's /Odometry (rebuild.py), when the
                 map was made from it -> pipeline/replay/rerun-<stamp>/...

And handing a take to the backend (5.5):

  survey_record  the survey's SurveyRecord, from params and survey.json (this
                 device's robot and site, always);
  upload         PUT the record, then the take, then paths.json and
                 segments.json -- the backend's order.

Every take's `t` (paths) and segment start_s/end_s count from the ORIGINAL
take's first pose, so all takes of a survey share one time axis.

stdlib + numpy only: survey_pipeline never imports `shared` or ROS. The
segment dicts carry exactly shared.schemas.survey_replay.TakeSegment's fields,
take.json exactly ReplayTake's, with every float finite.
"""
from __future__ import annotations

import json
import math
import os
import re
import struct
from array import array
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from . import mcap_lite
from .backend import BackendError
from .map_prep import load

# One judged slice of a take, in seconds (shared.schemas.survey_replay.SEGMENT_S).
SEGMENT_S = 20.0

_NS = 1_000_000_000


@dataclass(frozen=True)
class Thresholds:
    """First guesses, tuned on 2026-11-18, where the good stretch read 0.9-1.2."""

    segment_s: float = SEGMENT_S
    # The legs' fit to a take: the later of fit_s seconds and fit_m metres walked.
    fit_s: float = 30.0
    fit_m: float = 3.0
    # take_m / legs_m: inside ratio_good is good, inside ratio_watch is watch,
    # anything else bad. Both ends inclusive.
    ratio_good: Tuple[float, float] = (0.8, 1.25)
    ratio_watch: Tuple[float, float] = (0.6, 2.0)
    # |heading difference|: <= good is good, <= watch is watch, above is bad.
    heading_good_deg: float = 5.0
    heading_watch_deg: float = 15.0
    # Bad outright: the take's z range in a segment, or one step between poses.
    z_range_bad_m: float = 0.5
    step_bad_m: float = 1.0
    # The legs moved less than this: the segment is "standing", and its ratio
    # and heading are not judged...
    standing_m: float = 0.3
    # ...but it is still bad when the take moved more than this from where the
    # segment started (xy), or broke the z range or step rule (ruling R5).
    standing_take_bad_m: float = 1.0
    # p95 lateness above this flags the segment "late" (the verdict is unchanged).
    late_p95_s: float = 0.2


THRESHOLDS = Thresholds()

_RANK = {"good": 0, "watch": 1, "bad": 2}


@dataclass
class Track:
    """One stream of poses. stamp_ns (N,) int64 on the Jetson clock (see the
    module docstring); pos (N, 3) metres; yaw (N,) radians, as the source
    reports it (wrapped or not); recv_ns (N,) int64, when the bag received it."""

    stamp_ns: np.ndarray
    pos: np.ndarray
    yaw: np.ndarray
    recv_ns: np.ndarray

    def __post_init__(self) -> None:
        self.stamp_ns = np.asarray(self.stamp_ns, dtype=np.int64).reshape(-1)
        self.pos = np.asarray(self.pos, dtype=np.float64).reshape(-1, 3)
        self.yaw = np.asarray(self.yaw, dtype=np.float64).reshape(-1)
        self.recv_ns = np.asarray(self.recv_ns, dtype=np.int64).reshape(-1)
        n = len(self.stamp_ns)
        if not (len(self.pos) == len(self.yaw) == len(self.recv_ns) == n):
            raise ValueError("stamp_ns, pos, yaw and recv_ns must have the same length")

    def __len__(self) -> int:
        return len(self.stamp_ns)

    def _take(self, index) -> "Track":
        return Track(self.stamp_ns[index], self.pos[index], self.yaw[index], self.recv_ns[index])

    def slice(self, t0_ns: int, t1_ns: int) -> "Track":
        """The samples with t0 <= stamp <= t1 (both ends inclusive)."""
        return self._take((self.stamp_ns >= t0_ns) & (self.stamp_ns <= t1_ns))

    def at(self, t_ns) -> Tuple[np.ndarray, np.ndarray]:
        """(pos (M, 3), yaw (M,)) at times t_ns, linearly interpolated, clamped
        to the first/last sample outside the track. Yaw is unwrapped first, so
        it interpolates through +-pi the short way and comes back unwrapped."""
        if len(self) == 0:
            raise ValueError("empty track")
        t = np.atleast_1d(np.asarray(t_ns, dtype=np.int64))
        yaw = np.unwrap(self.yaw)
        if len(self) == 1:
            return np.repeat(self.pos, len(t), axis=0), np.repeat(yaw, len(t))
        t = np.clip(t, self.stamp_ns[0], self.stamp_ns[-1])
        hi = np.clip(np.searchsorted(self.stamp_ns, t, side="right"), 1, len(self) - 1)
        lo = hi - 1
        span = (self.stamp_ns[hi] - self.stamp_ns[lo]).astype(np.float64)
        s = np.where(span > 0, (t - self.stamp_ns[lo]) / np.where(span > 0, span, 1.0), 0.0)
        pos = self.pos[lo] + s[:, None] * (self.pos[hi] - self.pos[lo])
        return pos, yaw[lo] + s * (yaw[hi] - yaw[lo])


def thin(track: Track, hz: float = 10.0) -> Track:
    """The first sample in each 1/hz bucket of stamp_ns, buckets counted from
    the first stamp. Stamps are assumed sorted."""
    if len(track) == 0:
        return track
    period = int(round(_NS / hz))
    bucket = (track.stamp_ns - track.stamp_ns[0]) // period
    keep = np.concatenate([[True], bucket[1:] != bucket[:-1]])
    return track._take(keep)


def level_matrix(accel: np.ndarray) -> np.ndarray:
    """The 3x3 rotation taking accel's direction to +z (the smallest such
    rotation). A stationary accelerometer reads +g "up", so this levels a frame
    from its own IMU. Identity for an already-vertical vector."""
    a = np.asarray(accel, dtype=np.float64).reshape(3)
    norm = np.linalg.norm(a)
    if not norm > 0:
        raise ValueError("accel has no direction")
    a = a / norm
    z = np.array([0.0, 0.0, 1.0])
    c = float(a @ z)
    v = np.cross(a, z)
    s = float(np.linalg.norm(v))
    if s < 1e-12:
        # Already vertical, or upside down: half a turn about x.
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    k = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + k + k @ k * ((1.0 - c) / (s * s))


@dataclass
class Rigid2D:
    """x' = R(yaw) x + (tx, ty) in the plane; z' = z + tz; yaw' = yaw + yaw.
    residual_m is the fit's RMS xy error (0 for a transform not from a fit)."""

    yaw: float
    tx: float
    ty: float
    tz: float
    residual_m: float

    def apply(self, track: Track) -> Track:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = track.pos[:, 0], track.pos[:, 1]
        pos = np.stack([c * x - s * y + self.tx, s * x + c * y + self.ty, track.pos[:, 2] + self.tz],
                       axis=1)
        return Track(track.stamp_ns.copy(), pos, track.yaw + self.yaw, track.recv_ns.copy())


def fit_rigid_2d(src: Track, dst: Track, t0_ns: int, t1_ns: int) -> Rigid2D:
    """The rigid 2-D transform (no scale) taking src onto dst: pairs are src's
    samples with stamps in [t0, t1] that dst also covers, against dst
    interpolated at those stamps. Kabsch in the plane, in closed form (exact for
    a straight walk, where the points are collinear); tz is the median z
    difference. Raises ValueError with fewer than 2 pairs."""
    if len(dst) == 0:
        raise ValueError("need at least 2 pairs to fit, got 0")
    lo = max(int(t0_ns), int(dst.stamp_ns[0]))
    hi = min(int(t1_ns), int(dst.stamp_ns[-1]))
    part = src.slice(lo, hi)
    if len(part) < 2:
        raise ValueError(f"need at least 2 pairs to fit, got {len(part)}")
    p = part.pos
    q, _ = dst.at(part.stamp_ns)
    pc, qc = p[:, :2].mean(axis=0), q[:, :2].mean(axis=0)
    a, b = p[:, :2] - pc, q[:, :2] - qc
    yaw = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])),
                     float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])))
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    t = qc - rot @ pc
    err = (p[:, :2] @ rot.T + t) - q[:, :2]
    residual = float(np.sqrt(np.mean(np.sum(err * err, axis=1))))
    return Rigid2D(yaw, float(t[0]), float(t[1]), float(np.median(q[:, 2] - p[:, 2])), residual)


def fit_window(legs: Track, t0_ns: int, fit_s: float = THRESHOLDS.fit_s,
               fit_m: float = THRESHOLDS.fit_m) -> int:
    """The end (ns) of the window the legs are fitted over, from t0: whichever
    comes later of fit_s seconds and the legs having walked fit_m metres (in
    xy), capped at the legs' last stamp. Legs that never walk fit_m run to
    their end."""
    if len(legs) == 0:
        raise ValueError("no legs to fit")
    end = int(legs.stamp_ns[-1])
    by_time = int(t0_ns) + int(round(fit_s * _NS))
    part = legs.slice(t0_ns, end)
    by_distance = end
    if len(part) >= 2:
        walked = np.concatenate([[0.0], np.cumsum(_xy_steps(part.pos))])
        reached = np.nonzero(walked >= fit_m)[0]
        if len(reached):
            by_distance = int(part.stamp_ns[reached[0]])
    return min(max(by_time, by_distance), end)


def lateness_s(stamp_ns, recv_ns) -> np.ndarray:
    """Per sample, seconds late: the residuals of the least-squares line
    recv = a + b * stamp, minus their 10th percentile, clipped at >= 0.

    Fitting the line rather than assuming b = 1 makes this work both for a
    live take (received as produced) and for a replay played at any rate,
    where header stamps run at bag speed and receive times at wall speed. A
    constant transport delay disappears into a; a stall shows as a bump."""
    stamp = np.asarray(stamp_ns, dtype=np.int64).reshape(-1)
    recv = np.asarray(recv_ns, dtype=np.int64).reshape(-1)
    if len(stamp) != len(recv):
        raise ValueError("stamp_ns and recv_ns must have the same length")
    if len(stamp) < 2:
        return np.zeros(len(stamp))
    # Subtract in int64 first: 1e18 ns in float64 would lose the milliseconds.
    x = (stamp - stamp[0]) / _NS
    y = (recv - recv[0]) / _NS
    design = np.stack([np.ones_like(x), x], axis=1)
    coef, *_ = np.linalg.lstsq(design, y, rcond=None)
    resid = y - design @ coef
    return np.clip(resid - np.percentile(resid, 10), 0.0, None)


def _xy_steps(pos: np.ndarray) -> np.ndarray:
    return np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1)


def _xy_length(pos: np.ndarray) -> float:
    return float(_xy_steps(pos).sum()) if len(pos) >= 2 else 0.0


def _xy_excursion(pos: np.ndarray) -> float:
    """The farthest the path got (xy) from its first sample. Unlike a path
    length, millimetres of jitter do not add up to metres over a long stand."""
    if len(pos) < 2:
        return 0.0
    return float(np.linalg.norm(pos[:, :2] - pos[0, :2], axis=1).max())


def _yaw_change(track: Track) -> float:
    """First-to-last change in heading, radians, counting full turns."""
    if len(track) < 2:
        return 0.0
    yaw = np.unwrap(track.yaw)
    return float(yaw[-1] - yaw[0])


def _ratio_verdict(ratio: float, th: Thresholds) -> str:
    if th.ratio_good[0] <= ratio <= th.ratio_good[1]:
        return "good"
    if th.ratio_watch[0] <= ratio <= th.ratio_watch[1]:
        return "watch"
    return "bad"


def _heading_verdict(diff_deg: float, th: Thresholds) -> str:
    if abs(diff_deg) <= th.heading_good_deg:
        return "good"
    if abs(diff_deg) <= th.heading_watch_deg:
        return "watch"
    return "bad"


def judge_segments(take: Track, legs: Optional[Track], late: Optional[np.ndarray],
                   seg_s: float = SEGMENT_S, th: Thresholds = THRESHOLDS,
                   check_z: bool = True) -> List[dict]:
    """The take cut into seg_s slices from its first stamp (the last may be
    partial), each a dict with exactly TakeSegment's fields.

    A segment holds the take's samples with start <= stamp <= end; a sample on
    a boundary belongs to both neighbours, so no step is lost between them.
    take_m / legs_m are xy path lengths; the take's z range and largest (3-D)
    step are over the whole segment.

    The legs are compared over the part of the segment they cover (the take is
    cut to the same span), so legs that end mid-segment do not read as drift:
      - fewer than 2 leg samples in the segment (or no legs) -> no_data;
      - the legs moved < standing_m -> standing, unless the take itself moved
        > standing_take_bad_m from the segment's start or broke the z range or
        step rule, which is bad (ruling R5: FAST-LIO2 jumping while the robot
        stands must not hide as "standing");
      - otherwise the worst of ratio, heading, z range and largest step,
        good < watch < bad.
    late is per take sample (seconds, from lateness_s) or None; its p50/p95
    are reported, and p95 > late_p95_s sets `late`, which leaves the verdict
    alone -- a late take is untrustworthy, not drifting.
    check_z=False drops the z range rule (z_range_m is still reported): for a
    take that could not be levelled, whose z climbs with any tilt of
    FAST-LIO2's frame, so a pitched flat walk would read bad from 0:00. The
    step, ratio and heading checks stay."""
    n = len(take)
    if n == 0:
        return []
    if late is not None:
        late = np.asarray(late, dtype=np.float64).reshape(-1)
        if len(late) != n:
            raise ValueError("late must have one value per take sample")
    first = int(take.stamp_ns[0])
    last = int(take.stamp_ns[-1])
    seg_ns = int(round(seg_s * _NS))
    segments: List[dict] = []
    start = first
    while True:
        end = min(start + seg_ns, last)
        segments.append(_judge_one(take, legs, late, start, end, first, th, check_z))
        start += seg_ns
        if start >= last:
            break
    return segments


def _judge_one(take: Track, legs: Optional[Track], late: Optional[np.ndarray],
               start: int, end: int, first: int, th: Thresholds, check_z: bool = True) -> dict:
    mask = (take.stamp_ns >= start) & (take.stamp_ns <= end)
    seg = take._take(mask)
    pos = seg.pos
    z_range = float(pos[:, 2].max() - pos[:, 2].min()) if len(pos) else 0.0
    max_step = float(np.linalg.norm(np.diff(pos, axis=0), axis=1).max()) if len(pos) >= 2 else 0.0
    late_p50 = late_p95 = None
    if late is not None and mask.any():
        late_p50 = float(np.percentile(late[mask], 50))
        late_p95 = float(np.percentile(late[mask], 95))
    out = {
        "start_s": (start - first) / _NS,
        "end_s": (end - first) / _NS,
        "legs_m": 0.0,
        "take_m": _xy_length(pos),
        "ratio": None,
        "heading_diff_deg": None,
        "z_range_m": z_range,
        "max_step_m": max_step,
        "late_p50_s": late_p50,
        "late_p95_s": late_p95,
        "verdict": "no_data",
        "late": late_p95 is not None and late_p95 > th.late_p95_s,
    }
    leg = legs.slice(start, end) if legs is not None else None
    if leg is None or len(leg) < 2:
        return out
    # Compare over the span the legs cover; the take is cut to match.
    both = seg.slice(int(leg.stamp_ns[0]), int(leg.stamp_ns[-1]))
    legs_m = _xy_length(leg.pos)
    take_m = _xy_length(both.pos)
    heading = math.degrees(_yaw_change(both) - _yaw_change(leg))
    out.update(legs_m=legs_m, take_m=take_m, heading_diff_deg=heading)
    climbed = check_z and z_range > th.z_range_bad_m
    if legs_m < th.standing_m:
        # Standing replaces the ratio and heading checks, not the take's own
        # shape: FAST-LIO2 sliding or jumping while the robot stands still is
        # exactly the failure to show (ruling R5). The ratio stays None.
        moved = _xy_excursion(both.pos)
        if moved > th.standing_take_bad_m or climbed or max_step > th.step_bad_m:
            out["verdict"] = "bad"
        else:
            out["verdict"] = "standing"
        return out
    ratio = take_m / legs_m
    checks = [_ratio_verdict(ratio, th), _heading_verdict(heading, th)]
    if climbed or max_step > th.step_bad_m:
        checks.append("bad")
    out.update(ratio=ratio, verdict=max(checks, key=_RANK.__getitem__))
    return out


def first_bad_s(segments: List[dict]) -> Optional[float]:
    """The start of the first segment judged bad, or None: the take's summary."""
    for s in segments:
        if s["verdict"] == "bad":
            return s["start_s"]
    return None


# --------------------------------------------------------------------------
# reading a survey bag
# --------------------------------------------------------------------------

ODOM_TOPIC = "/Odometry"
LEGS_TOPIC = "/foot_odom/data"
IMU_TOPIC = "/livox/imu"
LIDAR_TOPIC = "/livox/lidar"

# paths.json, and the 200 Hz legs before anything else, are thinned to this.
PATH_HZ = 10.0
# Seconds of IMU averaged for gravity.
GRAVITY_S = 2.0
# An imported take is placed by a fit over its own first TAKE_FIT_S, or its first
# TAKE_FIT_M walked if that comes later (fit_window over the take itself).
TAKE_FIT_S = 30.0
TAKE_FIT_M = 3.0
# A take's first pose comes up to this long after the first scan it used.
SCAN_LEAD_S = 0.15
# Poses / scans at or above this: FAST-LIO2 kept up.
KEPT_UP = 0.99
# An import whose first pose is further than this from window_start_s is warned about.
WINDOW_SLACK_S = 5.0
# A manual take id is "manual-" + a slug of at most this many characters (TAKE_ID_RE).
SLUG_MAX = 40
LABEL_MAX = 80

REPLAY_DIR = Path("pipeline") / "replay"
ORIGINAL = "original"
LIDAR_CACHE = "lidar_stamps.npy"


def _align(off: int, n: int) -> int:
    return (off + n - 1) // n * n


def parse_imu(data: bytes) -> Tuple[int, np.ndarray]:
    """(header stamp ns, linear_acceleration (3,)) from sensor_msgs/Imu CDR.
    After the header: orientation (4 doubles) and its covariance (9), angular
    velocity (3) and its covariance (9), then linear acceleration (3)."""
    if len(data) < 4 or data[1] != 0x01:
        raise ValueError("not little-endian CDR")
    body = memoryview(data)[4:]
    sec, nsec = struct.unpack_from("<iI", body, 0)
    (strlen,) = struct.unpack_from("<I", body, 8)                 # header.frame_id
    off = _align(12 + strlen, 8) + 25 * 8
    return sec * _NS + nsec, np.array(struct.unpack_from("<3d", body, off))


class _Poses:
    """Odometry as read: header stamps, receive times, position + quaternion.
    Unreadable and non-finite messages are counted in `bad` and left out."""

    def __init__(self) -> None:
        self.stamp = array("q")
        self.recv = array("q")
        self.values = array("d")
        self.seen = 0
        self.bad = 0

    def __len__(self) -> int:
        return len(self.stamp)

    def add(self, parse: Callable, message) -> None:
        self.seen += 1
        try:
            stamp, pos, quat = parse(message.data)
            values = [float(v) for v in pos] + [float(v) for v in quat]
        except (struct.error, ValueError, IndexError, TypeError):
            self.bad += 1
            return
        if (len(values) != 7 or not all(math.isfinite(v) for v in values)
                or sum(v * v for v in values[3:]) < 1e-12):
            self.bad += 1
            return
        self.stamp.append(int(stamp))
        self.recv.append(int(message.log_time))
        self.values.extend(values)

    def track(self, by_receive: bool, level: Optional[np.ndarray] = None) -> Track:
        """A Track placed by receive time (the legs) or by header stamp
        (FAST-LIO2), sorted on that clock; positions and heading rotated by
        `level` when given. Yaw is the heading of the body's x axis."""
        stamp = np.array(self.stamp, dtype=np.int64)
        recv = np.array(self.recv, dtype=np.int64)
        values = np.array(self.values, dtype=np.float64).reshape(-1, 7)
        placed = recv if by_receive else stamp
        order = np.argsort(placed, kind="stable")
        rot = np.eye(3) if level is None else np.asarray(level, dtype=np.float64)
        pos = values[order, :3] @ rot.T
        heading = _x_axis(values[order, 3:]) @ rot.T
        yaw = np.arctan2(heading[:, 1], heading[:, 0])
        return Track(placed[order], pos, yaw, recv[order])


def _x_axis(quat: np.ndarray) -> np.ndarray:
    """The first column of each quaternion's (x y z w) rotation matrix."""
    q = quat / np.linalg.norm(quat, axis=1, keepdims=True)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)], axis=1)


class _Imu:
    def __init__(self) -> None:
        self.stamp = array("q")
        self.accel = array("d")
        self.seen = 0

    def add(self, message) -> None:
        self.seen += 1
        try:
            stamp, accel = parse_imu(message.data)
        except (struct.error, ValueError):
            return
        if np.isfinite(accel).all():
            self.stamp.append(int(stamp))
            self.accel.extend(float(a) for a in accel)

    def gravity(self, start_ns: Optional[int], seconds: float) -> Optional[np.ndarray]:
        """Mean acceleration over [start, start + seconds] by header stamp
        (from the first reading when start is None); None when there is none."""
        if not len(self.stamp):
            return None
        stamp = np.array(self.stamp, dtype=np.int64)
        accel = np.array(self.accel, dtype=np.float64).reshape(-1, 3)
        start = int(stamp.min()) if start_ns is None else int(start_ns)
        mask = (stamp >= start) & (stamp <= start + int(round(seconds * _NS)))
        if not mask.any():
            return None
        mean = accel[mask].mean(axis=0)
        return mean if np.linalg.norm(mean) > 0 else None


class _Contents:
    """What one pass over a bag collected (None: that topic was not asked for)."""

    def __init__(self) -> None:
        self.odom: Optional[_Poses] = None
        self.legs: Optional[_Poses] = None
        self.imu: Optional[_Imu] = None
        self.lidar: Optional[array] = None
        self.lidar_stamps: Optional[np.ndarray] = None
        # bag_clock(): the bag's start (where a window's seconds count from) and
        # the lidar's median receive-minus-header lag, which together put the
        # survey's time axis on the bag's clock (path_t0_bag_s).
        self.first_log_ns: Optional[int] = None
        self.lidar_offset_ns: Optional[int] = None


def _lidar_stamp(into: array, message) -> None:
    data = message.data
    if len(data) >= 12 and data[1] == 0x01:
        sec, nsec = struct.unpack_from("<iI", data, 4)
        into.append(sec * _NS + nsec)


def _read_bag(files: Sequence[Path], odom: Optional[str] = None, legs: Optional[str] = None,
              imu: Optional[str] = None, lidar: Optional[str] = None) -> _Contents:
    """One pass over the bag's files, collecting the topics asked for. A
    survey bag is gigabytes of lidar, so every topic is read in the same pass."""
    out = _Contents()
    handlers = {}
    parse = load()["sb"].parse_odometry if (odom or legs) else None
    if odom:
        out.odom = _Poses()
        handlers[odom] = lambda m: out.odom.add(parse, m)
    if legs:
        out.legs = _Poses()
        handlers[legs] = lambda m: out.legs.add(parse, m)
    if imu:
        out.imu = _Imu()
        handlers[imu] = out.imu.add
    if lidar:
        out.lidar = array("q")
        handlers[lidar] = lambda m: _lidar_stamp(out.lidar, m)
    for path in files:
        with open(path, "rb") as handle:
            for _schema, channel, message in mcap_lite.make_reader(handle).iter_messages(
                    topics=list(handlers)):
                handlers[channel.topic](message)
    return out


# How many lidar headers the receive lag is taken over, and how many messages
# (any topic) the bag's start is looked for in when metadata.yaml has none.
# Both passes stop early: a survey bag is gigabytes, and these sit at its head.
LAG_SCANS = 100
START_MESSAGES = 2000


def bag_clock(bag_file: Path, start_ns: Optional[int] = None
              ) -> Tuple[Optional[int], Optional[int]]:
    """(the bag's start ns, the lidar's median receive-minus-header lag ns).
    The start is `start_ns` when given (a window's rebuild.json bag_start_ns,
    exactly what the rebuild cut on), else metadata.yaml's starting_time, else
    the earliest receive time among the bag's first START_MESSAGES messages
    (rosbag2 writes in time order). Either is None when it cannot be told."""
    bag_file = Path(bag_file)
    if start_ns is None:
        start_ns = _metadata_times(bag_file)[0]
    lags: List[int] = []
    first: Optional[int] = None
    try:
        if start_ns is None:
            with open(bag_file, "rb") as handle:
                for n, (_s, _c, message) in enumerate(mcap_lite.make_reader(handle).iter_messages()):
                    first = message.log_time if first is None else min(first, message.log_time)
                    if n + 1 >= START_MESSAGES:
                        break
            start_ns = first
        with open(bag_file, "rb") as handle:
            stamps = array("q")
            for _s, _c, message in mcap_lite.make_reader(handle).iter_messages(topics=[LIDAR_TOPIC]):
                before = len(stamps)
                _lidar_stamp(stamps, message)
                if len(stamps) > before:
                    lags.append(int(message.log_time) - stamps[-1])
                if len(lags) >= LAG_SCANS:
                    break
    except (OSError, ValueError):
        pass
    lag = int(np.median(np.array(lags, dtype=np.int64))) if lags else None
    return (None if start_ns is None else int(start_ns)), lag


def path_t0_bag_s(contents: _Contents, origin_ns: int) -> Optional[float]:
    """Where the survey's time axis starts (`origin_ns`, the original take's
    first FAST-LIO2 pose, a lidar-header stamp) in seconds from the bag's
    start: the clock a window is given on. A time `s` on the axis is
    `s + path_t0_bag_s` seconds into the bag. None when the bag's start or
    the lidar's lag is unknown."""
    if contents.first_log_ns is None or contents.lidar_offset_ns is None:
        return None
    return round((int(origin_ns) + int(contents.lidar_offset_ns) - int(contents.first_log_ns)) / _NS, 3)


def read_track(bag_file: Path, topic: str, by_receive: Optional[bool] = None,
               level: Optional[np.ndarray] = None) -> Optional[Track]:
    """The odometry on `topic` as a Track; None when the bag has no message
    on it. Placed by receive time for the legs (LEGS_TOPIC) and by header
    stamp otherwise, unless by_receive says. Non-finite poses are dropped."""
    contents = _read_bag([Path(bag_file)], odom=topic)
    if contents.odom.seen == 0:
        return None
    return contents.odom.track(topic == LEGS_TOPIC if by_receive is None else by_receive, level)


def read_gravity(bag_file: Path, start_ns: Optional[int] = None, seconds: float = GRAVITY_S,
                 topic: str = IMU_TOPIC) -> Optional[np.ndarray]:
    """The mean linear_acceleration on `topic` over [start, start + seconds]
    (header stamps; from the first reading when start_ns is None). A still
    IMU reads +g "up", so level_matrix() of this levels its frame. None when
    there is no reading in that window."""
    return _read_bag([Path(bag_file)], imu=topic).imu.gravity(start_ns, seconds)


def _cached_stamps(bag_file: Path, cache: Optional[Path]) -> Optional[np.ndarray]:
    if cache is None:
        return None
    try:
        if Path(cache).stat().st_mtime_ns < Path(bag_file).stat().st_mtime_ns:
            return None
        stamps = np.load(cache, allow_pickle=False)
    except (OSError, ValueError):
        return None
    if stamps.ndim != 1 or stamps.dtype != np.int64:
        return None
    return stamps


def _store_stamps(stamps: array, cache: Optional[Path]) -> np.ndarray:
    out = np.sort(np.array(stamps, dtype=np.int64))
    if cache is not None:
        cache = Path(cache)
        try:
            cache.parent.mkdir(parents=True, exist_ok=True)
            tmp = cache.with_name(cache.name + ".tmp.npy")
            np.save(tmp, out)
            os.replace(tmp, cache)
        except OSError:
            pass                    # no cache costs a re-read next time, nothing more
    return out


def lidar_stamps(bag_file: Path, cache: Optional[Path]) -> np.ndarray:
    """Every LIDAR_TOPIC header stamp (ns, sorted). Only the first 8 bytes
    after the CDR header are read, not the points. Cached as .npy at `cache`,
    which is used while it is no older than the bag."""
    stamps = _cached_stamps(bag_file, cache)
    if stamps is not None:
        return stamps
    return _store_stamps(_read_bag([Path(bag_file)], lidar=LIDAR_TOPIC).lidar, cache)


def _read_survey(bag_file: Path, cache: Optional[Path]) -> _Contents:
    stamps = _cached_stamps(bag_file, cache)
    contents = _read_bag([bag_file], odom=ODOM_TOPIC, legs=LEGS_TOPIC, imu=IMU_TOPIC,
                         lidar=None if stamps is not None else LIDAR_TOPIC)
    contents.lidar_stamps = stamps if stamps is not None else _store_stamps(contents.lidar, cache)
    contents.first_log_ns, contents.lidar_offset_ns = bag_clock(bag_file)
    return contents


def survey_bag_file(survey_dir: Path) -> Path:
    """The survey's lidar recording, found as pipeline.Inputs finds it (but
    without needing a map: a failed survey may have none)."""
    survey_dir = Path(survey_dir)
    if (survey_dir / "bag").exists():
        candidates = [survey_dir / "bag"]
    else:
        found = set()
        for path in sorted(survey_dir.rglob("*.mcap")):
            rel = path.relative_to(survey_dir).parts
            if rel[0] in ("pipeline", "cameras") or "cameras" in path.parent.name:
                continue
            found.add(path.parent if path.parent != survey_dir else path)
        candidates = sorted(found)
    if not candidates:
        raise ValueError("the survey's recording (bag/) is missing from {}".format(survey_dir))
    if len(candidates) > 1:
        raise ValueError("more than one recording in {}: {}".format(
            survey_dir, ", ".join(str(c.relative_to(survey_dir)) for c in candidates)))
    files = mcap_lite.bag_files(candidates[0])
    if len(files) != 1:
        raise ValueError("the survey's recording is split into {} files; the replay reads "
                         "one".format(len(files)))
    return files[0]


# --------------------------------------------------------------------------
# takes
# --------------------------------------------------------------------------

@dataclass
class TakeFiles:
    """One take's three files: take.json (ReplayTake's fields), paths.json
    ({take_id, take, legs}, rows of t x y z yaw) and segments.json (a list of
    TakeSegment). write() puts them in `directory`."""

    directory: Path
    take: dict
    paths: dict
    segments: List[dict]

    def write(self) -> None:
        self.directory.mkdir(parents=True, exist_ok=True)
        _write_json(self.directory / "paths.json", self.paths)
        _write_json(self.directory / "segments.json", self.segments)
        _write_json(self.directory / "take.json", self.take, indent=2)


def _write_json(path: Path, data, indent: Optional[int] = None) -> None:
    # allow_nan=False: a NaN or inf anywhere fails here, not at the backend.
    text = json.dumps(data, allow_nan=False, indent=indent,
                      separators=None if indent else (",", ":"))
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text + "\n", encoding="utf-8")
    os.replace(tmp, path)


def take_slug(label: str) -> str:
    """The label as a take-id slug: lowercase a-z 0-9 runs joined by single
    dashes, at most SLUG_MAX characters, no dash at either end. ValueError
    when nothing of the label survives."""
    slug = re.sub(r"[^a-z0-9]+", "-", str(label).lower()).strip("-")
    slug = slug[:SLUG_MAX].rstrip("-")
    if not slug:
        raise ValueError("the label {!r} needs a letter or a digit (a-z, 0-9) to name the "
                         "take".format(label))
    return slug


def _dropped(poses: _Poses, topic: str, warnings: List[str]) -> None:
    if poses.bad:
        warnings.append("{} of the {} {} messages were unreadable or not finite and were left "
                        "out".format(poses.bad, poses.seen, topic))


def _need_poses(poses: _Poses, what: str) -> None:
    if len(poses) < 2:
        raise ValueError("{} has fewer than 2 FAST-LIO2 poses on {} ({} readable): was "
                         "FAST-LIO2 running?".format(what, ODOM_TOPIC, len(poses)))


def _level(contents: _Contents, start_ns: Optional[int], warnings: List[str],
           what: str) -> Optional[np.ndarray]:
    gravity = contents.imu.gravity(start_ns, GRAVITY_S) if contents.imu is not None else None
    if gravity is None:
        warnings.append("{} is not levelled: the recording has no {} readings in the {:.0f} s "
                        "it is levelled from, so its heights are in FAST-LIO2's own frame, "
                        "which may be tilted, and its segments are not judged on their z "
                        "range".format(what, IMU_TOPIC, GRAVITY_S))
        return None
    return level_matrix(gravity)


def _original(contents: _Contents, warnings: List[str]
              ) -> Tuple[Track, Optional[Track], bool]:
    """The live take, levelled by the IMU from the survey's first seconds, the
    legs (thinned to PATH_HZ, placed by receive time) or None, and whether the
    take could be levelled."""
    _need_poses(contents.odom, "the survey's recording")
    _dropped(contents.odom, ODOM_TOPIC, warnings)
    level = _level(contents, None, warnings, "the take")
    take = contents.odom.track(by_receive=False, level=level)
    legs = None
    if contents.legs is not None and contents.legs.seen:
        _dropped(contents.legs, LEGS_TOPIC, warnings)
        if len(contents.legs) >= 2:
            legs = thin(contents.legs.track(by_receive=True), PATH_HZ)
        else:
            warnings.append("the recording's leg odometry ({}) has fewer than 2 readable "
                            "messages, so the take is not judged against it".format(LEGS_TOPIC))
    return take, legs, level is not None


def _fit_legs(take: Track, legs: Optional[Track], warnings: List[str]) -> Optional[Track]:
    """The legs fitted to the take (2-D rigid, no scale) over fit_window()
    from where both start; None when there are no legs or no overlap."""
    if legs is None:
        return None
    lo = max(int(take.stamp_ns[0]), int(legs.stamp_ns[0]))
    hi = min(int(take.stamp_ns[-1]), int(legs.stamp_ns[-1]))
    if hi <= lo:
        warnings.append("the leg odometry ({}, placed by receive time) does not overlap this "
                        "take in time, so the take is not judged against it".format(LEGS_TOPIC))
        return None
    end = fit_window(legs, lo)
    if _xy_length(legs.slice(lo, end).pos) < THRESHOLDS.standing_m:
        warnings.append("the legs walked less than {:.1f} m while they were fitted to this take, "
                        "so the legs' heading against the take is a guess (the segment "
                        "verdicts do not depend on it)".format(THRESHOLDS.standing_m))
    try:
        rigid = fit_rigid_2d(legs, take, lo, end)
    except ValueError as error:
        warnings.append("the legs could not be fitted to this take: {}".format(error))
        return None
    return rigid.apply(legs)


def _round_segment(segment: dict, offset_s: float) -> dict:
    out = {}
    for key, value in segment.items():
        if key in ("start_s", "end_s"):
            value = value + offset_s
        if isinstance(value, float):
            value = round(value, 3)
        out[key] = value
    return out


def _segments(take: Track, legs: Optional[Track], offset_s: float,
              levelled: bool = True) -> List[dict]:
    late = lateness_s(take.stamp_ns, take.recv_ns)
    return [_round_segment(s, offset_s)
            for s in judge_segments(take, legs, late, check_z=levelled)]


def _judged(legs: Optional[Track], segments: List[dict]) -> bool:
    """has_legs: the legs were fitted to the take AND at least one segment was
    judged against them. Legs read from the bag that never overlap the take,
    or could not be fitted, judge nothing, and a take with every segment
    no_data must not read as "no drift found" with legs present."""
    return legs is not None and any(s["verdict"] != "no_data" for s in segments)


def _rows(track: Optional[Track], origin_ns: int) -> List[List[float]]:
    """[t, x, y, z, yaw] at PATH_HZ, t in s from origin_ns, yaw wrapped to
    [-pi, pi], all rounded to 3 decimals."""
    if track is None or len(track) == 0:
        return []
    thinned = thin(track, PATH_HZ)
    t = (thinned.stamp_ns - origin_ns) / _NS
    yaw = np.arctan2(np.sin(thinned.yaw), np.cos(thinned.yaw))
    table = np.column_stack([t, thinned.pos, yaw])
    return [[round(float(v), 3) for v in row] for row in table]


def _span(legs: Optional[Track], take: Track) -> Optional[Track]:
    return None if legs is None else legs.slice(int(take.stamp_ns[0]), int(take.stamp_ns[-1]))


def _kept_up(poses: int, scans: int) -> Optional[bool]:
    return None if scans <= 0 else poses >= KEPT_UP * scans


def _take_files(directory: Path, meta: dict, take: Track, legs: Optional[Track],
                segments: List[dict], origin_ns: int, has_legs: bool, warnings: List[str],
                contents: Optional[_Contents] = None) -> TakeFiles:
    """take.json's fields (meta supplies the rest), paths.json and the
    segments, written to directory. legs are the fitted legs, or None; the
    legs written are those inside the take's time span."""
    shown = _span(legs, take)
    offset = path_t0_bag_s(contents, origin_ns) if contents is not None else None
    warnings = list(warnings)
    if offset is None:
        warnings.append(NO_BAG_CLOCK)
    record = {
        "take_id": meta["take_id"],
        "survey_id": meta["survey_id"],
        "source": meta["source"],
        "label": meta["label"],
        "preset": meta["preset"],
        "window_start_s": float(meta["window_start_s"]),
        "window_duration_s": meta["window_duration_s"],
        "rate": meta["rate"],
        "status": "done",
        "progress": None,
        "error": None,
        "poses": len(take),
        "scans_in_window": meta["scans_in_window"],
        "kept_up": meta["kept_up"],
        "first_bad_s": first_bad_s(segments),
        "late_segments": sum(1 for s in segments if s["late"]),
        "take_m": round(_xy_length(take.pos), 3),
        "legs_m": round(_xy_length(shown.pos), 3) if shown is not None else 0.0,
        "has_legs": has_legs,
        "fit": meta["fit"],
        "fit_residual_m": meta["fit_residual_m"],
        "created_at": meta["created_at"],
        "warnings": list(warnings),
        # 0.0.57: a tail window's take says so; every take says where the
        # survey's time axis starts on the bag's clock (None: not known).
        "kind": meta.get("kind"),
        "path_t0_bag_s": offset,
    }
    paths = {"take_id": meta["take_id"], "take": _rows(take, origin_ns),
             "legs": _rows(shown, origin_ns)}
    files = TakeFiles(Path(directory), record, paths, segments)
    files.write()
    return files


def survey_contents(survey_dir: Path) -> _Contents:
    """One pass over the survey's bag: /Odometry, the legs, the IMU and the
    lidar stamps (cached), for original_take and rebuild_take to share -- a
    survey bag is gigabytes, read once."""
    survey_dir = Path(survey_dir)
    return _read_survey(survey_bag_file(survey_dir), survey_dir / REPLAY_DIR / LIDAR_CACHE)


def original_take(survey_dir: Path, survey_id: str, now: Callable[[], str],
                  contents: Optional[_Contents] = None) -> TakeFiles:
    """The take FAST-LIO2 recorded live, from the survey's bag: levelled with
    the IMU's gravity over the survey's first GRAVITY_S, the legs fitted to
    it, judged per segment. Written to survey_dir/pipeline/replay/original/.
    ValueError (plain words) when the bag has fewer than 2 poses. `contents`:
    the bag as survey_contents read it, or None to read it here."""
    survey_dir = Path(survey_dir)
    root = survey_dir / REPLAY_DIR
    if contents is None:
        contents = survey_contents(survey_dir)
    warnings: List[str] = []
    take, legs, levelled = _original(contents, warnings)
    fitted = _fit_legs(take, legs, warnings)
    segments = _segments(take, fitted, 0.0, levelled)
    scans = len(contents.lidar_stamps)
    if scans == 0:
        warnings.append("the recording has no lidar scans ({}), so whether FAST-LIO2 kept up "
                        "cannot be told".format(LIDAR_TOPIC))
    meta = dict(take_id=ORIGINAL, survey_id=survey_id, source="live", label="Original",
                preset=None, window_start_s=0.0, window_duration_s=None, rate=None,
                scans_in_window=scans, kept_up=_kept_up(len(take), scans), fit="none",
                fit_residual_m=None, created_at=now())
    origin = int(take.stamp_ns[0])
    return _take_files(root / ORIGINAL, meta, take, fitted, segments, origin,
                       _judged(fitted, segments), warnings, contents)


def _check_import(label: str, window_start_s: float, window_duration_s: Optional[float],
                  rate: Optional[float]) -> str:
    label = str(label).strip()
    if not label:
        raise ValueError("a take needs a label")
    if len(label) > LABEL_MAX:
        raise ValueError("the label is longer than {} characters".format(LABEL_MAX))
    if not (math.isfinite(window_start_s) and window_start_s >= 0):
        raise ValueError("the window start must be 0 s or later, got {}".format(window_start_s))
    if window_duration_s is not None and not (math.isfinite(window_duration_s)
                                              and window_duration_s > 0):
        raise ValueError("the window duration must be more than 0 s, got {}".format(
            window_duration_s))
    if rate is not None and not (math.isfinite(rate) and 0.1 <= rate <= 2.0):
        raise ValueError("the playback rate must be between 0.1 and 2.0, got {}".format(rate))
    return label


def _place(take: Track, original: Track, original_legs: Optional[Track],
           original_segments: List[dict], origin_ns: int, warnings: List[str]
           ) -> Tuple[Track, str, Optional[float]]:
    """The take moved into the original take's frame: fitted (2-D rigid + z
    offset) to the original, or to the legs (as fitted to the original) where
    the original was judged bad in that span. Returns (take, fit, residual).

    The window is the TAKE's own, as fit_window() makes it for the legs: its
    first TAKE_FIT_S or until it has moved TAKE_FIT_M (xy path), whichever is
    later (ruling R10). The fit's yaw comes from how the positions spread, so
    a take standing still through a fixed 30 s would get an arbitrary heading
    with a perfect residual -- and a recording usually starts standing."""
    t0 = int(take.stamp_ns[0])
    t1 = fit_window(take, t0, fit_s=TAKE_FIT_S, fit_m=TAKE_FIT_M)
    if _xy_length(take.slice(t0, t1).pos) < THRESHOLDS.standing_m:
        warnings.append("this take moved less than {:.1f} m in its first {:.0f} s, so its "
                        "heading could not be determined from the fit window: it may be drawn "
                        "turned against the original".format(THRESHOLDS.standing_m,
                                                             (t1 - t0) / _NS))
    w0, w1 = (t0 - origin_ns) / _NS, (t1 - origin_ns) / _NS
    drifted = any(s["verdict"] == "bad" and s["start_s"] < w1 and s["end_s"] > w0
                  for s in original_segments)
    order = [("original", original), ("legs", original_legs)]
    if drifted:
        if original_legs is not None:
            order.reverse()
        else:
            warnings.append("the original take drifted in this take's first {:.0f} s and there "
                            "are no legs to fit to instead, so this take is fitted to the "
                            "drifted original".format((t1 - t0) / _NS))
    errors: List[str] = []
    for name, target in order:
        if target is None:
            continue
        try:
            rigid = fit_rigid_2d(take, target, t0, t1)
        except ValueError as error:
            errors.append("to the {}: {}".format(name, error))
            continue
        if errors:
            warnings.append("this take could not be fitted {}; it was fitted to the {} "
                            "instead".format("; ".join(errors), name))
        return rigid.apply(take), name, round(rigid.residual_m, 4)
    warnings.append("this take could not be placed in the original take's frame ({}): is the "
                    "replay from this survey's recording? It is drawn in its own frame".format(
                        "; ".join(errors) or "nothing to fit to"))
    return take, "none", None


def import_take(survey_dir: Path, survey_id: str, odometry_bag: Path, label: str,
                preset: Optional[str], window_start_s: float, window_duration_s: Optional[float],
                rate: Optional[float], now: Callable[[], str]) -> TakeFiles:
    """A replay run by hand (its recorded /Odometry, a bag dir or .mcap) as
    take "manual-<slug(label)>": levelled with the IMU's gravity at its own
    first pose (from the survey's bag: the replay records /Odometry only),
    placed in the original take's frame (see _place: over its first 30 s or 3 m
    walked, whichever is later), judged against the same
    legs. Lateness is from the replay bag's own receive vs header times;
    scans_in_window counts the survey's scans in [first pose - SCAN_LEAD_S,
    last pose]. Written to survey_dir/pipeline/replay/manual-<slug>/.
    ValueError (plain words) when either bag has fewer than 2 poses."""
    label = _check_import(label, window_start_s, window_duration_s, rate)
    return _placed_take(survey_dir, survey_id, odometry_bag, "manual-" + take_slug(label), "manual",
                        label, preset, window_start_s, window_duration_s, rate, now, None, [])


# The rebuild's take (rebuild.py re-runs FAST-LIO2 on the whole bag after Stop
# & save): its label in the console.
REBUILD_LABEL = "Rebuilt from the recording"


def rerun_take_id(started_at: Optional[str], now: Callable[[], str]) -> str:
    """"rerun-YYYYMMDDTHHMMSSZ" from the rebuild's start (rebuild.json's
    started_at, any ISO offset), so processing the same rebuild again names
    the same take and a fresh rebuild a new one; from now() when the start is
    missing or unreadable. Always matches the schema's TAKE_ID_RE."""
    for text in (started_at, now()):
        try:
            when = datetime.fromisoformat(str(text))
        except (TypeError, ValueError):
            continue
        if when.tzinfo is None:
            when = when.replace(tzinfo=timezone.utc)
        return "rerun-" + when.astimezone(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return "rerun-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def rebuild_take(survey_dir: Path, survey_id: str, odometry_bag: Path, take_id: str,
                 rate: Optional[float], now: Callable[[], str],
                 contents: Optional[_Contents] = None) -> TakeFiles:
    """The rebuild's path (its recorded /Odometry: pipeline/rebuild/odometry/)
    as take `take_id` ("rerun-<stamp>", rerun_take_id), source "replay", over
    the whole recording, at the rebuild's `rate` -- placed and judged exactly
    as import_take places and judges a hand-run replay. A rate outside the
    take's 0.1..2.0 is left out, with a warning. Written to
    survey_dir/pipeline/replay/<take_id>/. ValueError (plain words) when
    either bag has fewer than 2 poses, or the id is not a re-run's."""
    if not re.fullmatch(r"rerun-[0-9]{8}T[0-9]{6}Z", str(take_id)):
        raise ValueError("{!r} is not a re-run's take id (rerun-YYYYMMDDTHHMMSSZ)".format(take_id))
    warnings: List[str] = []
    try:
        rate = float(rate) if rate is not None else None
    except (TypeError, ValueError):
        rate = float("nan")
    if rate is not None and not (math.isfinite(rate) and 0.1 <= rate <= 2.0):
        warnings.append("the rebuild's playback rate ({}) is outside 0.1-2.0, so it is not "
                        "recorded with the take".format(rate))
        rate = None
    return _placed_take(survey_dir, survey_id, odometry_bag, take_id, "replay", REBUILD_LABEL, None,
                        0.0, None, rate, now, contents, warnings)


# A tail window's take (tail recovery, 2026-12-15): take ids are a closed set
# of shapes (shared TAKE_ID_RE), so it is "manual-tail-<start>-<end|end>" with
# the window's bag seconds ("." as "p"), and ReplayTake.kind is "tail" -- what
# a reader counts windows by, so ordinary replays are never counted.
TAIL_TAKE_PREFIX = "manual-tail-"
TAIL_KIND = "tail"
NO_BAG_CLOCK = ("where the survey's time axis starts on the recording's clock could not be "
                "told (path_t0_bag_s), so a window cannot be given from this take's times")


def window_take_id(window) -> str:
    def text(v: float) -> str:
        return ("%.1f" % float(v)).rstrip("0").rstrip(".").replace(".", "p")
    start, end = window
    return "{}{}-{}".format(TAIL_TAKE_PREFIX, text(start or 0.0), "end" if end is None else text(end))


def window_take(survey_dir: Path, survey_id: str, odometry_bag: Path, window,
                now: Callable[[], str], contents: Optional[_Contents] = None,
                bag_start_ns: Optional[int] = None) -> TakeFiles:
    """A window's rebuilt path (its own pipeline/rebuild-<window>/odometry/) as
    a take (kind "tail") on the survey's ONE time axis, placed and judged as
    rebuild_take's -- so its first_bad_s compares with the parent's
    divergence. `window` is in bag seconds from `bag_start_ns` (the rebuild's
    own, from rebuild.json); window_start_s is the same instant on the axis,
    window - path_t0_bag_s. ValueError when path_t0_bag_s cannot be told:
    the two clocks are never mixed."""
    survey_dir = Path(survey_dir)
    if contents is None:
        contents = survey_contents(survey_dir)
    if bag_start_ns is not None:
        contents.first_log_ns = int(bag_start_ns)
    original, _legs, _levelled = _original(contents, [])
    offset = path_t0_bag_s(contents, int(original.stamp_ns[0]))
    if offset is None:
        raise ValueError(NO_BAG_CLOCK)
    start_bag = float(window[0] or 0.0)
    end_bag = None if window[1] is None else float(window[1])
    start_s = max(0.0, start_bag - offset)
    duration = None if end_bag is None else max(end_bag - start_bag, 0.1)
    label = "Tail window from {}".format(_mmss(start_s))
    return _placed_take(survey_dir, survey_id, odometry_bag, window_take_id(window), "replay",
                        label, None, start_s, duration, None, now, contents, [], kind=TAIL_KIND)


def _mmss(seconds: float) -> str:
    seconds = max(0, int(round(seconds)))
    return "{}:{:02d}".format(seconds // 60, seconds % 60)


def _placed_take(survey_dir: Path, survey_id: str, odometry_bag: Path, take_id: str, source: str,
                 label: str, preset: Optional[str], window_start_s: float,
                 window_duration_s: Optional[float], rate: Optional[float],
                 now: Callable[[], str], contents: Optional[_Contents],
                 warnings: List[str], kind: Optional[str] = None) -> TakeFiles:
    """A replay's /Odometry as a take placed in the original take's frame
    (import_take, rebuild_take). `warnings` start the take's own."""
    survey_dir = Path(survey_dir)
    root = survey_dir / REPLAY_DIR
    if contents is None:
        contents = survey_contents(survey_dir)
    original_warnings: List[str] = []                  # the original take's, not this one's
    original, legs, original_levelled = _original(contents, original_warnings)
    original_legs = _fit_legs(original, legs, original_warnings)
    original_segments = _segments(original, original_legs, 0.0, original_levelled)
    origin = int(original.stamp_ns[0])

    replay = _read_bag(mcap_lite.bag_files(Path(odometry_bag)), odom=ODOM_TOPIC)
    warnings = list(warnings)
    _need_poses(replay.odom, "the replay's recording {}".format(Path(odometry_bag).name))
    _dropped(replay.odom, ODOM_TOPIC, warnings)
    first = int(min(replay.odom.stamp))
    level = _level(contents, first, warnings, "this take")
    take = replay.odom.track(by_receive=False, level=level)
    take, fit, residual = _place(take, original, original_legs, original_segments, origin,
                                 warnings)
    fitted = _fit_legs(take, legs, warnings)
    offset_s = (int(take.stamp_ns[0]) - origin) / _NS
    if abs(offset_s - window_start_s) > WINDOW_SLACK_S:
        warnings.append("this take's first pose is {:.1f} s into the survey, not at the window "
                        "start given for it ({:.1f} s)".format(offset_s, window_start_s))
    segments = _segments(take, fitted, offset_s, level is not None)
    stamps = contents.lidar_stamps
    lead = int(round(SCAN_LEAD_S * _NS))
    scans = int(np.count_nonzero((stamps >= int(take.stamp_ns[0]) - lead)
                                 & (stamps <= int(take.stamp_ns[-1]))))
    meta = dict(take_id=take_id, survey_id=survey_id, source=source, label=label,
                preset=preset, window_start_s=window_start_s,
                window_duration_s=None if window_duration_s is None else float(window_duration_s),
                rate=None if rate is None else float(rate), scans_in_window=scans,
                kept_up=_kept_up(len(take), scans), fit=fit, fit_residual_m=residual,
                created_at=now(), kind=kind)
    return _take_files(root / take_id, meta, take, fitted, segments, origin,
                       _judged(fitted, segments), warnings, contents)


# --------------------------------------------------------------------------
# the survey's record, and the upload
# --------------------------------------------------------------------------

SURVEY_JSON = "survey.json"
CAMERA_SETS = ("off", "front", "front+depth")
TAKE_FILES = ("paths.json", "segments.json")


def _survey_json(survey_dir: Path) -> dict:
    """The survey controller's survey.json (robot_bridge/survey_controller.py),
    or {} when a hand-run survey has none (or it cannot be read)."""
    try:
        doc = json.loads((Path(survey_dir) / SURVEY_JSON).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    if not isinstance(doc, dict):
        return {}
    return doc["params"] if isinstance(doc.get("params"), dict) else doc


def _recording(survey_dir: Path) -> Optional[Path]:
    """The survey's bag file, or None when retention has deleted it (or there
    never was one)."""
    try:
        return survey_bag_file(survey_dir)
    except (ValueError, OSError):
        return None


def _metadata_times(bag_file: Path) -> Tuple[Optional[int], Optional[int]]:
    """(starting_time ns since the epoch, duration ns) from the bag's
    metadata.yaml, which rosbag2 writes when it stops cleanly; None for either
    it does not hold. Hand-parsed like mcap_lite.metadata_counts: the first
    `nanoseconds_since_epoch:` under `starting_time:` and the first
    `nanoseconds:` under `duration:` -- the bag's own, which rosbag2 writes
    above the per-file ones."""
    meta = Path(bag_file).parent / "metadata.yaml"
    try:
        lines = meta.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None, None
    start = duration = None
    under = None
    for line in lines:
        key, _, value = line.strip().partition(":")
        value = value.strip()
        if not value:
            under = key
            continue
        try:
            if under == "starting_time" and key == "nanoseconds_since_epoch" and start is None:
                start = int(value)
            elif under == "duration" and key == "nanoseconds" and duration is None:
                duration = int(value)
        except ValueError:
            pass
        under = None
    return start, duration


def _iso(ns: int) -> str:
    sec, rem = divmod(int(ns), _NS)
    return (datetime.fromtimestamp(sec, timezone.utc)
            + timedelta(microseconds=rem // 1000)).isoformat()


def _take_span_s(take: Optional[TakeFiles], survey_dir: Path) -> Optional[float]:
    """How long the original take ran, from its paths (given, or as written to
    pipeline/replay/original/paths.json); None when there is none."""
    if take is not None:
        rows = take.paths.get("take")
    else:
        try:
            rows = json.loads((Path(survey_dir) / REPLAY_DIR / ORIGINAL / "paths.json")
                              .read_text(encoding="utf-8")).get("take")
        except (OSError, ValueError, AttributeError):
            rows = None
    if not rows or len(rows) < 2:
        return None
    span = float(rows[-1][0]) - float(rows[0][0])
    return span if math.isfinite(span) and span >= 0 else None


def _given(*values):
    """The first value that is not None, or None."""
    return next((v for v in values if v is not None), None)


def _duration_s(doc: dict, meta_duration: Optional[int], take: Optional[TakeFiles],
                survey_dir: Path, guessed: List[str]) -> float:
    elapsed = doc.get("elapsed_s")
    if (isinstance(elapsed, (int, float)) and not isinstance(elapsed, bool)
            and math.isfinite(elapsed) and elapsed >= 0):
        return float(elapsed)
    if meta_duration is not None and meta_duration >= 0:
        guessed.append("duration_s from the recording's metadata")
        return meta_duration / _NS
    span = _take_span_s(take, survey_dir)
    if span is not None:
        guessed.append("duration_s = the original take's span")
        return span
    guessed.append("duration_s = 0 (nothing says how long it ran)")
    return 0.0


def survey_record(survey_dir: Path, params: dict, config, warnings: Optional[List[str]] = None,
                  take: Optional[TakeFiles] = None) -> dict:
    """The survey's SurveyRecord (shared.schemas.survey_replay's fields,
    copied), from params (the controller's StartSurveyParams, or the CLI's)
    and the survey's survey.json, params first. robot_id and site_id are
    always THIS device's (config.robot_id, config.site_id): the backend lets a
    device key write only its own robot's surveys, at its own site.
    recording_kept: the bag is still on disk.

    A hand-run survey may have no survey.json. Then the name is the
    directory's, the floor 0, the cameras "off" (or "front" when a camera
    recording is there); the duration comes from the bag's metadata.yaml,
    else the original take's span (`take`, or the one written to
    pipeline/replay/original/); the start from the metadata, else the bag
    file's mtime less the duration. Every guess is said, in one line appended
    to `warnings`."""
    survey_dir = Path(survey_dir)
    notes = warnings if warnings is not None else []
    # A run again from the console (REPROCESS_SURVEY) says its map outright:
    # None there is a new map, not "not said".
    again = bool((params or {}).get("reprocess"))
    asked_map = (params or {}).get("map_id")
    params = {k: v for k, v in (params or {}).items() if v is not None}
    doc = _survey_json(survey_dir)
    guessed: List[str] = []

    for key, mine in (("robot_id", config.robot_id), ("site_id", config.site_id)):
        if doc.get(key) not in (None, mine):
            notes.append("survey.json names {} {}, but this device is {}: the survey's record "
                         "names {} (a device key may only write its own robot's surveys)".format(
                             key, doc.get(key), mine, mine))

    survey_id = _given(params.get("survey_id"), doc.get("survey_id"))
    if survey_id is None:
        survey_id = survey_dir.name
        guessed.append("survey_id = the directory's name")
    name = _given(params.get("name"), doc.get("name"))
    if name is None:
        name = survey_dir.name
        guessed.append("name = the directory's name")
    floor = _given(params.get("floor_index"), doc.get("floor_index"))
    if floor is None:
        floor = 0
        guessed.append("floor_index = 0")
    cameras = _given(params.get("cameras"), doc.get("cameras"))
    if cameras not in CAMERA_SETS:
        filmed = (survey_dir / "cameras").exists() or any(survey_dir.glob("*_cameras"))
        guessed.append("cameras = {}{}".format("front" if filmed else "off", "" if cameras is None
                                               else " ({!r} is not a camera set)".format(cameras)))
        cameras = "front" if filmed else "off"

    bag = _recording(survey_dir)
    meta_start, meta_duration = _metadata_times(bag) if bag is not None else (None, None)
    duration = _duration_s(doc, meta_duration, take, survey_dir, guessed)
    started_at = doc.get("started_at") if isinstance(doc.get("started_at"), str) else None
    stopped_at = doc.get("stopped_at") if isinstance(doc.get("stopped_at"), str) else None
    if started_at is None:
        if meta_start is not None:
            start_ns = meta_start
            guessed.append("started_at from the recording's metadata")
        else:
            source = bag if bag is not None else survey_dir
            start_ns = source.stat().st_mtime_ns - int(round(duration * _NS))
            guessed.append("started_at = the {}'s modification time less the duration".format(
                "recording" if bag is not None else "directory"))
        started_at = _iso(start_ns)
        if stopped_at is None:
            stopped_at = _iso(start_ns + int(round(duration * _NS)))
            guessed.append("stopped_at = started_at plus the duration")
    if guessed:
        notes.append("the survey's record is partly guessed ({}): {}".format(
            "no survey.json" if not doc else "survey.json does not say", "; ".join(guessed)))
    return {
        "survey_id": str(survey_id),
        "name": str(name),
        "site_id": config.site_id,
        "robot_id": config.robot_id,
        "started_at": started_at,
        "stopped_at": stopped_at,
        "duration_s": round(float(duration), 3),
        "floor_index": int(floor),
        "map_id": asked_map if again else _given(params.get("map_id"), doc.get("map_id")),
        "cameras": cameras,
        "recording_kept": (survey_dir / "bag").exists() or bag is not None,
    }


def upload(client, record: dict, files: TakeFiles, replace_record: bool = True) -> None:
    """The record, then the take, then paths.json, then segments.json: the
    backend refuses a take before its survey's record and a file before its
    take (404). All PUTs, so a repeat replaces rather than duplicates.

    replace_record=False (an import): the backend's record, if it has one, is
    kept -- the take goes first, and the record is PUT only when the backend
    answers that the survey is not found. A device key cannot GET a survey to
    ask beforehand (auth/policy.py), and an import must not overwrite the
    record the pipeline or a backfill made with a hand-run directory's guesses."""
    survey_id = record["survey_id"]
    if files.take.get("survey_id") != survey_id:
        raise ValueError("take {} belongs to survey {}, not {}".format(
            files.take.get("take_id"), files.take.get("survey_id"), survey_id))
    if replace_record:
        client.put_survey(record)
        client.put_take(survey_id, files.take)
    else:
        try:
            client.put_take(survey_id, files.take)
        except BackendError as error:
            if error.status != 404:
                raise
            client.put_survey(record)
            client.put_take(survey_id, files.take)
    for name in TAKE_FILES:
        client.put_take_file(survey_id, files.take["take_id"], name, files.directory / name)
