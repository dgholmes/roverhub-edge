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

stdlib + numpy only: survey_pipeline never imports `shared` or ROS. The
segment dicts carry exactly shared.schemas.survey_replay.TakeSegment's fields,
with every float finite.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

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
    # The legs moved less than this: the segment is "standing", not judged.
    standing_m: float = 0.3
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
                   seg_s: float = SEGMENT_S, th: Thresholds = THRESHOLDS) -> List[dict]:
    """The take cut into seg_s slices from its first stamp (the last may be
    partial), each a dict with exactly TakeSegment's fields.

    A segment holds the take's samples with start <= stamp <= end; a sample on
    a boundary belongs to both neighbours, so no step is lost between them.
    take_m / legs_m are xy path lengths; the take's z range and largest (3-D)
    step are over the whole segment.

    The legs are compared over the part of the segment they cover (the take is
    cut to the same span), so legs that end mid-segment do not read as drift:
      - fewer than 2 leg samples in the segment (or no legs) -> no_data;
      - the legs moved < standing_m -> standing;
      - otherwise the worst of ratio, heading, z range and largest step,
        good < watch < bad.
    late is per take sample (seconds, from lateness_s) or None; its p50/p95
    are reported, and p95 > late_p95_s sets `late`, which leaves the verdict
    alone -- a late take is untrustworthy, not drifting."""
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
        segments.append(_judge_one(take, legs, late, start, end, first, th))
        start += seg_ns
        if start >= last:
            break
    return segments


def _judge_one(take: Track, legs: Optional[Track], late: Optional[np.ndarray],
               start: int, end: int, first: int, th: Thresholds) -> dict:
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
    if legs_m < th.standing_m:
        out["verdict"] = "standing"
        return out
    ratio = take_m / legs_m
    checks = [_ratio_verdict(ratio, th), _heading_verdict(heading, th)]
    if z_range > th.z_range_bad_m or max_step > th.step_bad_m:
        checks.append("bad")
    out.update(ratio=ratio, verdict=max(checks, key=_RANK.__getitem__))
    return out


def first_bad_s(segments: List[dict]) -> Optional[float]:
    """The start of the first segment judged bad, or None: the take's summary."""
    for s in segments:
        if s["verdict"] == "bad":
            return s["start_s"]
    return None
