"""Where the lidar sits, measured while the robot works: the arithmetic.

The online counterpart of nav_stack/localiser/fit_lidar_offset.py (guide 16),
the same two measurements made from what the nav relay sees during normal
operation instead of from a recorded calibration bag:

THE OFFSET, FROM TURNS ON THE SPOT
----------------------------------
A forward offset is invisible on a straight walk and shows only in rotation:
turning on the spot by theta, the lidar sweeps a chord of 2 d sin(theta/2)
round base_link. The relay (calib_relay.py) finds each turn on the spot -- the
robot quiet, then turned by at least MIN_TURN_DEG while staying within
calib_relay.MAX_BODY_TRANS_M, then quiet again -- and reports one window:

    a  the body's motion, by odometry (/odom, odom -> base_link at the two
       scans' stamps), in base_link at the start: (dx, dy, dyaw)
    b  the lidar's motion, by matching the two scans to each other: the end
       scan's frame in the start scan's frame, (dx, dy, dyaw). No odometry in
       it -- odometry's turn only seeds the search.

and this solves the fit's planar hand-eye equation for that one window:

    (R_A - I) d + s t_A = R_x t_B           (fit_lidar_offset.residual)

with R_x the lidar's yaw in base_link (the mount in use; 0 at launch) and
s = 1: /odom is odom_tf's output, already scaled by odom_distance_scale, and a
turn on the spot moves the body only centimetres anyway. One window, two
unknowns: d = (R_A - I)^-1 (R_x t_B - t_A), well conditioned as long as the
turn is big -- det(R_A - I) = 2 - 2 cos theta, which is why MIN_TURN_DEG.

Each window is one noisy measurement of d. The estimate is their robust,
weighted mean (robust_mean): median and MAD, windows more than 3 MADs out
dropped, the rest weighted by 2 - 2 cos theta (a bigger turn is a longer
chord, so its error in d is smaller), over the newest MAX_WINDOWS. Its
`sd_x_m` / `sd_y_m` are the standard error of that mean, not the spread of
single turns: they shrink as turns add up.

A window is refused (`add_turn` says why) when the scan and the odometry
disagree about how far it turned by more than MAX_ROT_DISAGREE_DEG (something
slipped, or the match is wrong), when the match was poor, or when its answer
is outside the schema's +-1 m.

THE TILT, FROM THE LIDAR'S ACCELEROMETER STANDING STILL
-------------------------------------------------------
The relay averages /livox/imu over each stretch of calib_relay.TILT_BLOCK_S in
which the robot is still by odometry AND the IMU's gyro stays under
calib_relay.STILL_GYRO_RAD_S, and reports the mean specific force. Pitch and
roll follow exactly as fit_lidar_offset.tilt_from_gravity: pitch + = nose
down, roll + = left side up. The estimate is the robust mean of the blocks'
pitch and roll over the newest MAX_TILT_BLOCKS; `sd_tilt_deg` the larger of
the two standard errors. Valid only on a level floor, as the offline fit is.

CONFIDENT
---------
The offset is confident with at least CONFIDENT_TURNS windows kept, at
least CONFIDENT_EACH_WAY of them each way (a direction-dependent bias, a scan
smeared one way by the turn, cancels only if both are there), and both
standard errors under CONFIDENT_SD_M. The tilt with at least CONFIDENT_BLOCKS
blocks (CONFIDENT_BLOCKS x TILT_BLOCK_S seconds standing still) and its
standard error under CONFIDENT_SD_DEG. Only a confident value can set
`differs` or be applied by auto (lidar_calibration.py).

Pure Python: the bridge imports it, and the bridge has no numpy.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Optional, Sequence

# ---- the rules ----------------------------------------------------------------
MIN_TURN_DEG = 30.0           # a window must turn at least this much
MAX_ROT_DISAGREE_DEG = 3.0    # scan turn vs odometry turn
MIN_MATCH_FIT = 0.6           # share of the end scan's points on the start scan
MAX_MATCH_RMS_M = 0.05        # the match's inlier RMS
MAX_OFFSET_M = 1.0            # the schema's bound on x_m / y_m
MAX_WINDOWS = 40              # the newest this many windows make the estimate
MAX_TILT_BLOCKS = 60          # ... and this many still blocks the tilt
OUTLIER_MADS = 3.0            # robust_mean drops values this many MADs out
OUTLIER_FLOOR_M = 0.02        # ... but never closer than this (offset)
OUTLIER_FLOOR_DEG = 0.3       # ... (tilt)
CONFIDENT_TURNS = 8
CONFIDENT_EACH_WAY = 3
CONFIDENT_SD_M = 0.015
CONFIDENT_BLOCKS = 5
CONFIDENT_SD_DEG = 0.3


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
               for v in values)


# ---- one window ----------------------------------------------------------------

def window_offset(a: Sequence[float], b: Sequence[float], yaw_rad: float = 0.0,
                  scale: float = 1.0) -> Optional[tuple[float, float]]:
    """d = (x, y) of the lidar in base_link from one window: the fit's
    equation (R_A - I) d + s t_A = R_x t_B solved for d alone. `a` is the
    body's motion (dx, dy, dyaw), `b` the lidar's, `yaw_rad` R_x's angle.
    None when the turn is too small to say (det under 1e-9)."""
    ax, ay, ath = a[0], a[1], a[2]
    bx, by = b[0], b[1]
    ca, sa = math.cos(ath), math.sin(ath)
    cx, sx = math.cos(yaw_rad), math.sin(yaw_rad)
    rx = cx * bx - sx * by - scale * ax
    ry = sx * bx + cx * by - scale * ay
    det = (ca - 1.0) ** 2 + sa * sa      # = 2 - 2 cos theta
    if det < 1e-9:
        return None
    # (R_A - I)^-1 = 1/det [[ca-1, sa], [-sa, ca-1]]
    return ((ca - 1.0) * rx + sa * ry) / det, (-sa * rx + (ca - 1.0) * ry) / det


def tilt_of(ax: float, ay: float, az: float) -> tuple[float, float]:
    """(pitch_deg, roll_deg) from a mean specific force -- which points UP at
    rest -- as fit_lidar_offset.tilt_from_gravity: pitch + = nose down
    (about y), roll + = left side up (about x)."""
    return (math.degrees(math.atan2(-ax, math.hypot(ay, az))),
            math.degrees(math.atan2(ay, az)))


# ---- robust averaging ------------------------------------------------------------

def _median(values: Sequence[float]) -> float:
    s = sorted(values)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


@dataclass(frozen=True)
class Robust:
    mean: float
    se: float          # standard error of the mean; inf with one value
    kept: list         # indices kept


def robust_mean(columns: Sequence[Sequence[float]], weights: Sequence[float],
                floor: float) -> list[Robust]:
    """The weighted mean of each column over the rows that are within
    OUTLIER_MADS MADs (at least `floor`) of the median in EVERY column --
    one row is one measurement, kept or dropped whole -- with its standard
    error from the weighted spread and the effective sample size."""
    n = len(weights)
    keep = set(range(n))
    for col in columns:
        med = _median(col)
        mad = 1.4826 * _median([abs(v - med) for v in col])
        tol = max(OUTLIER_MADS * mad, floor)
        keep &= {i for i, v in enumerate(col) if abs(v - med) <= tol}
    kept = sorted(keep)
    out = []
    w = [weights[i] for i in kept]
    sw = sum(w)
    sw2 = sum(x * x for x in w)
    n_eff = (sw * sw / sw2) if sw2 > 0 else 0.0
    for col in columns:
        if not kept or sw <= 0:
            out.append(Robust(math.nan, math.inf, kept))
            continue
        mean = sum(wi * col[i] for wi, i in zip(w, kept, strict=True)) / sw
        var = sum(wi * (col[i] - mean) ** 2 for wi, i in zip(w, kept, strict=True)) / sw
        se = math.sqrt(var / (n_eff - 1.0)) if n_eff > 1.0 + 1e-9 else math.inf
        out.append(Robust(mean, se, kept))
    return out


# ---- the estimator -----------------------------------------------------------------

@dataclass(frozen=True)
class Turn:
    at: str                         # ISO time it was received
    a: tuple[float, float, float]   # body (dx, dy, dyaw)
    b: tuple[float, float, float]   # scan (dx, dy, dyaw)


@dataclass(frozen=True)
class Still:
    at: str
    ax: float
    ay: float
    az: float
    n: int                          # IMU samples averaged


@dataclass
class Estimate:
    """What the windows and blocks say now. x/y None without any window,
    pitch/roll None without any block."""

    x_m: Optional[float] = None
    y_m: Optional[float] = None
    sd_x_m: Optional[float] = None
    sd_y_m: Optional[float] = None
    turns: int = 0                  # windows kept
    left: int = 0
    right: int = 0
    pitch_deg: Optional[float] = None
    roll_deg: Optional[float] = None
    sd_tilt_deg: Optional[float] = None
    blocks: int = 0
    still_samples: int = 0
    since: Optional[str] = None
    updated_at: Optional[str] = None
    offset_confident: bool = False
    tilt_confident: bool = False
    rejected: dict = field(default_factory=dict)


def _sd(se: float) -> Optional[float]:
    return se if math.isfinite(se) else None


class MountEstimator:
    """The running estimate. Feed it `add_turn` / `add_tilt`, read
    `estimate(yaw_rad)`. `to_dict` / `from_dict` persist it."""

    def __init__(self, max_windows: int = MAX_WINDOWS, max_blocks: int = MAX_TILT_BLOCKS) -> None:
        self.turns: deque[Turn] = deque(maxlen=max_windows)
        self.stills: deque[Still] = deque(maxlen=max_blocks)
        self.rejected: dict[str, int] = {}

    def clear(self) -> None:
        self.turns.clear()
        self.stills.clear()
        self.rejected.clear()

    def _reject(self, reason: str) -> str:
        self.rejected[reason] = self.rejected.get(reason, 0) + 1
        return reason

    def add_turn(self, body: dict, at: str, yaw_rad: float = 0.0) -> Optional[str]:
        """One `calib_turn` line from the relay. None when kept, else why not."""
        if isinstance(body, dict) and "b" in body and body["b"] is None:
            reason = body.get("reason")
            known = ("few_points", "poor_fit", "ambiguous", "no_map", "no_scan")
            return self._reject(f"match_{reason if reason in known else 'failed'}")
        try:
            a = tuple(float(v) for v in body["a"])
            b = tuple(float(v) for v in body["b"])
            fit = float(body.get("fit", 1.0))
            rms = float(body.get("rms", 0.0))
        except (KeyError, TypeError, ValueError):
            return self._reject("malformed")
        if len(a) != 3 or len(b) != 3 or not _finite(*a, *b, fit, rms):
            return self._reject("malformed")
        if abs(a[2]) < math.radians(MIN_TURN_DEG):
            return self._reject("small_turn")
        if abs(math.degrees(_wrap(a[2] - b[2]))) > MAX_ROT_DISAGREE_DEG:
            return self._reject("turn_disagrees")
        if fit < MIN_MATCH_FIT or rms > MAX_MATCH_RMS_M:
            return self._reject("poor_match")
        d = window_offset(a, b, yaw_rad)
        if d is None or abs(d[0]) > MAX_OFFSET_M or abs(d[1]) > MAX_OFFSET_M:
            return self._reject("out_of_range")
        self.turns.append(Turn(at, a, b))
        return None

    def add_tilt(self, body: dict, at: str) -> Optional[str]:
        """One `calib_tilt` line from the relay. None when kept, else why not."""
        try:
            ax, ay, az = (float(body[k]) for k in ("ax", "ay", "az"))
            n = int(body.get("n", 1))
        except (KeyError, TypeError, ValueError):
            return self._reject("malformed")
        if not _finite(ax, ay, az) or n <= 0:
            return self._reject("malformed")
        g = math.sqrt(ax * ax + ay * ay + az * az)
        if g <= 0 or az <= 0 or abs(math.degrees(math.acos(min(1.0, az / g)))) > 45.0:
            return self._reject("not_upright")
        self.stills.append(Still(at, ax, ay, az, n))
        return None

    def estimate(self, yaw_rad: float = 0.0) -> Estimate:
        e = Estimate(rejected=dict(self.rejected))
        rows = []
        for t in self.turns:
            d = window_offset(t.a, t.b, yaw_rad)
            if d is not None:
                rows.append((d, 2.0 - 2.0 * math.cos(t.a[2]), t))
        if rows:
            rx, ry = robust_mean([[r[0][0] for r in rows], [r[0][1] for r in rows]],
                                 [r[1] for r in rows], OUTLIER_FLOOR_M)
            kept = [rows[i][2] for i in rx.kept]
            e.x_m, e.y_m = rx.mean, ry.mean
            e.sd_x_m, e.sd_y_m = _sd(rx.se), _sd(ry.se)
            e.turns = len(kept)
            e.left = sum(1 for t in kept if t.a[2] > 0)
            e.right = e.turns - e.left
            e.offset_confident = (e.turns >= CONFIDENT_TURNS and e.left >= CONFIDENT_EACH_WAY
                                  and e.right >= CONFIDENT_EACH_WAY
                                  and rx.se <= CONFIDENT_SD_M and ry.se <= CONFIDENT_SD_M)
        if self.stills:
            tilts = [tilt_of(s.ax, s.ay, s.az) for s in self.stills]
            rp, rr = robust_mean([[t[0] for t in tilts], [t[1] for t in tilts]],
                                 [1.0] * len(tilts), OUTLIER_FLOOR_DEG)
            e.pitch_deg, e.roll_deg = rp.mean, rr.mean
            se = max(rp.se, rr.se)
            e.sd_tilt_deg = _sd(se)
            e.blocks = len(rp.kept)
            e.still_samples = sum(self.stills[i].n for i in rp.kept)
            e.tilt_confident = e.blocks >= CONFIDENT_BLOCKS and se <= CONFIDENT_SD_DEG
        times = [t.at for t in self.turns] + [s.at for s in self.stills]
        if times:
            e.since, e.updated_at = min(times), max(times)
        return e

    # ---- persistence -----------------------------------------------------------
    def to_dict(self) -> dict:
        return {"turns": [{"at": t.at, "a": list(t.a), "b": list(t.b)} for t in self.turns],
                "stills": [{"at": s.at, "ax": s.ax, "ay": s.ay, "az": s.az, "n": s.n}
                           for s in self.stills]}

    def load(self, data) -> None:
        """Restore from `to_dict`'s output; anything malformed is skipped."""
        self.clear()
        if not isinstance(data, dict):
            return
        for t in data.get("turns") or []:
            try:
                a, b = tuple(float(v) for v in t["a"]), tuple(float(v) for v in t["b"])
                if len(a) == 3 and len(b) == 3 and _finite(*a, *b):
                    self.turns.append(Turn(str(t["at"]), a, b))
            except (KeyError, TypeError, ValueError):
                continue
        for s in data.get("stills") or []:
            try:
                v = (float(s["ax"]), float(s["ay"]), float(s["az"]))
                if _finite(*v):
                    self.stills.append(Still(str(s["at"]), *v, int(s.get("n", 1))))
            except (KeyError, TypeError, ValueError):
                continue
