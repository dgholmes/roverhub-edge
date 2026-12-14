"""FLIGHT CENTRING (2026-12-14, STAIRS_FLIGHT_CENTRING, default OFF): the
stairs controller steers a flight on odometry alone (stairs_controller
FLIGHT DRIVE: no localiser fix on a flight), and odometry drifts -- in the
simulator's model (3 % distance, 0.5 deg/m yaw) a 34-step flight puts a
body corner past the side of a 1.1 m flight before the top. The flight's
two sides (walls or balustrades) bound it, and the nav relay's local scan
(nav_link.NavLink.local_scan, 2 Hz, the lidar in the ODOM frame whether
localised or not) sees them. So, with the switch on, each fresh scan on a
flight is turned into the robot's offset from the flight's centre line and
its heading against the flight, and the steering is fed those instead of
odometry's -- through the controller's own burst and bend, so the limits
are the ones it already has.

What counts as a side: in the robot's body frame (the scan's `base`, so the
ROS odom frame and the gRPC odometry never have to agree), points beside the
robot (WINDOW_BACK_M behind to WINDOW_AHEAD_M ahead, out to SIDE_MAX_M
across), not on its own body, that line up along a straight run roughly
parallel to the flight (within SEARCH_DEG of where odometry believes the
flight runs): at least MIN_POINTS of them, spanning MIN_SPAN_M along, with
a residual under MAX_RMS_M. The scan is 2-D, so nothing can be dropped by
height: the steps are rejected by shape -- a riser runs ACROSS the flight,
its points spread over the across-axis, never a long run along it -- and so
is a person (a short cluster: under MIN_SPAN_M).

What is used: both sides seen, their separation within WIDTH_TOL_M of the
map's flight width (or plausible when the map has none); or one side and the
map's width. The estimate must put the robot on the flight, agree with
odometry within the plan's bound (lateral: max(LIMIT_FLOOR_M, LIMIT_FRACTION
x the distance up the flight) -- odometry's error grows with the walk;
heading: SEARCH_DEG), and agree with the previous fresh estimate
(CONSECUTIVE of them in a row, within AGREE_LATERAL_M / AGREE_HEADING_DEG).
Only a sample no older than MAX_AGE_S counts, and each sample once.

How it is used: as an OFFSET from odometry (scan minus odometry at the
scan's time), slewed (SLEW_M_PER_S, SLEW_DEG_PER_S) and carried between
scans. Evidence lost after an offset was accepted keeps the last offset
(snapping back to raw odometry would steer towards the side it had drifted
to); never accepted on a flight, the steering is odometry's, as before.
Every stop and progress check stays on raw odometry. Why it is not used is
logged once per flight.
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, Callable, List, Optional, Sequence, Tuple, Union

logger = logging.getLogger("robot_bridge.stairs_flight_centring")

MAX_AGE_S = 0.5
WINDOW_BACK_M = 0.8
WINDOW_AHEAD_M = 1.2
SIDE_MAX_M = 1.5
# The body (stair_align.BODY_WIDTH_M, stairs_alignment.HALF_LENGTH_M) plus a
# small margin: a robot drifted 0.3 m off centre has the near side ~0.07 m
# from its flank.
BODY_HALF_LENGTH_M = 0.38
BODY_HALF_WIDTH_M = 0.185
SELF_MARGIN_M = 0.03
SEARCH_DEG = 10.0
SEARCH_STEP_DEG = 1.0
BIN_M = 0.04
INLIER_M = 0.05
MIN_POINTS = 8
MIN_SPAN_M = 0.8
MAX_RMS_M = 0.03
WIDTH_TOL_M = 0.12
WIDTH_RANGE_M = (0.6, 2.5)          # both sides with no map width: a flight's plausible width
DEFAULT_HALF_WIDTH_M = 0.6          # on the flight, with no map width
LIMIT_FLOOR_M = 0.15
LIMIT_FRACTION = 0.07
CONSECUTIVE = 2
AGREE_LATERAL_M = 0.08
AGREE_HEADING_DEG = 3.0
SLEW_M_PER_S = 0.15
SLEW_DEG_PER_S = 4.0
HISTORY_S = 2.0


@dataclass(frozen=True)
class SideFix:
    """One scan's answer: the robot's offset left of the flight's centre line
    (m, + left) and its yaw minus the flight's heading (rad), with what it
    rests on."""

    lateral: float
    off: float
    sides: str                       # "both" | "left" | "right"
    width_m: Optional[float]         # the measured separation (both sides)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _body_points(sample: Any) -> List[Tuple[float, float]]:
    """The sample's points in base_link's frame at the scan's stamp."""
    bx, by, byaw = (float(v) for v in sample.base)
    c, s = math.cos(-byaw), math.sin(-byaw)
    out = []
    for px, py in sample.points:
        dx, dy = float(px) - bx, float(py) - by
        out.append((c * dx - s * dy, s * dx + c * dy))
    return out


def _beside(points: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    out = []
    for x, y in points:
        if not (-WINDOW_BACK_M <= x <= WINDOW_AHEAD_M) or abs(y) > SIDE_MAX_M:
            continue
        if abs(x) <= BODY_HALF_LENGTH_M + SELF_MARGIN_M and abs(y) <= BODY_HALF_WIDTH_M + SELF_MARGIN_M:
            continue
        out.append((x, y))
    return out


def _best_run(us, cs, side: int):
    """The best straight run along u on one side (side +1: c > 0), as
    (count, centre c, inlier mask), or None."""
    import numpy as np
    sel = (cs > 0) if side > 0 else (cs < 0)
    if int(sel.sum()) < MIN_POINTS:
        return None
    bins = np.round(cs[sel] / BIN_M).astype(int)
    best = None
    for b in sorted(set(bins.tolist()), key=lambda v: -int((bins == v).sum())):
        centre = b * BIN_M
        mask = sel & (np.abs(cs - centre) <= INLIER_M)
        n = int(mask.sum())
        if n < MIN_POINTS or (best is not None and n <= best[0]):
            continue
        if float(us[mask].max() - us[mask].min()) < MIN_SPAN_M:
            continue                  # a short cluster (a person) or a riser's slice
        best = (n, centre, mask)
    return best


def estimate(sample: Any, *, odom_off: float, width_m: Optional[float]) -> Union[SideFix, str]:
    """One scan's SideFix, or why not (a short reason). `odom_off`: the
    robot's yaw minus the flight's heading as odometry has it (where to look
    for the sides); `width_m`: the map's flight width, or None."""
    import numpy as np
    pts = _beside(_body_points(sample))
    if len(pts) < MIN_POINTS:
        return "no side seen (no lidar returns beside the robot -- glass?)"
    xy = np.asarray(pts, float)
    best = None
    steps = int(round(SEARCH_DEG / SEARCH_STEP_DEG))
    for k in range(-steps, steps + 1):
        # The sides' direction in the body frame: -odom_off, give or take.
        phi = -odom_off + math.radians(k * SEARCH_STEP_DEG)
        c, s = math.cos(phi), math.sin(phi)
        us = xy[:, 0] * c + xy[:, 1] * s
        cs = -xy[:, 0] * s + xy[:, 1] * c
        left, right = _best_run(us, cs, +1), _best_run(us, cs, -1)
        score = (left[0] if left else 0) + (right[0] if right else 0)
        if score and (best is None or score > best[0]):
            best = (score, phi, us, cs, left, right)
    if best is None:
        return "no side seen (no straight run along the flight beside the robot)"
    _score, phi, us, cs, left, right = best
    # Refine: both sides parallel, one slope; c = a_side + b u.
    rows, rhs = [], []
    runs = [(r, j) for j, r in enumerate((left, right)) if r is not None]
    for run, j in runs:
        m = run[2]
        for u, cval in zip(us[m], cs[m], strict=True):
            row = [0.0, 0.0, float(u)]
            row[j] = 1.0
            rows.append(row)
            rhs.append(float(cval))
    a_mat = np.asarray(rows)
    used = [j for _r, j in runs]
    a_mat = a_mat[:, used + [2]]
    sol, *_ = np.linalg.lstsq(a_mat, np.asarray(rhs), rcond=None)
    resid = np.asarray(rhs) - a_mat @ sol
    rms = float(np.sqrt(np.mean(resid ** 2)))
    if rms > MAX_RMS_M:
        return f"the sides are not straight (residual {rms * 100:.1f} cm)"
    slope = float(sol[-1])
    angle = math.atan(slope)
    cos_a = math.cos(angle)
    intercepts = dict(zip(used, (float(v) * cos_a for v in sol[:-1]), strict=True))
    off = _wrap(-(phi + angle))
    if 0 in intercepts and 1 in intercepts:
        sep = intercepts[0] - intercepts[1]
        if width_m is not None:
            if abs(sep - width_m) > WIDTH_TOL_M:
                return f"the sides are {sep:.2f} m apart, the map says {width_m:.2f} m"
        elif not (WIDTH_RANGE_M[0] <= sep <= WIDTH_RANGE_M[1]):
            return f"the sides are {sep:.2f} m apart: not a flight"
        centre = (intercepts[0] + intercepts[1]) / 2
        return SideFix(lateral=-centre, off=off, sides="both", width_m=sep)
    if width_m is None:
        return "one side seen and the map has no flight width"
    if 0 in intercepts:
        return SideFix(lateral=-(intercepts[0] - width_m / 2), off=off, sides="left", width_m=None)
    return SideFix(lateral=-(intercepts[1] + width_m / 2), off=off, sides="right", width_m=None)


class FlightCentring:
    """One flight's centring: fed every controller tick (`steer`), it reads
    the local scan, gates it, and returns the (lateral, off) to steer on."""

    def __init__(self, source: Callable[[], Any], *, flight: int, width_m: Optional[float],
                 clock: Callable[[], float]) -> None:
        self._source = source
        self._flight = flight
        self._width = width_m if isinstance(width_m, (int, float)) and width_m > 0 else None
        self._clock = clock
        self._history: List[Tuple[float, float, float]] = []   # (t, lateral, off) from odometry
        self._last_sample: Any = None
        self._run: List[Tuple[float, float]] = []               # consecutive offsets (dlat, doff)
        self._target: Optional[Tuple[float, float]] = None
        self._offset: Optional[Tuple[float, float]] = None
        self._offset_at: Optional[float] = None
        self._said_why = False
        self._said_used = False
        self.accepted = 0
        self.last_fix: Optional[SideFix] = None

    def _why(self, reason: str) -> None:
        if self._offset is not None:
            reason += " -- keeping the last lidar offset"
        if not self._said_why:
            self._said_why = True
            logger.warning("stairs flight %d: lidar centring not used (%s)%s (said once a flight)", self._flight + 1,
                           reason, "" if self._offset is not None else " -- odometry steering")
        self._run.clear()

    def _odom_at(self, t: float) -> Optional[Tuple[float, float]]:
        if not self._history:
            return None
        best = min(self._history, key=lambda h: abs(h[0] - t))
        return best[1], best[2]

    def _read(self, now: float, along: float) -> None:
        try:
            got = self._source()
        except Exception:  # noqa: BLE001 -- no scan: odometry, as before
            logger.exception("stairs flight %d: reading the local scan failed", self._flight + 1)
            got = None
        if got is None:
            self._why("no local scan")
            return
        sample, age = got
        if sample is self._last_sample:
            return
        self._last_sample = sample
        if age > MAX_AGE_S:
            self._why(f"the local scan is {age:.2f} s old")
            return
        then = self._odom_at(now - age)
        if then is None:
            return
        odom_lat, odom_off = then
        fix = estimate(sample, odom_off=odom_off, width_m=self._width)
        if isinstance(fix, str):
            self._why(fix)
            return
        half = self._width / 2 if self._width is not None else DEFAULT_HALF_WIDTH_M
        if abs(fix.lateral) > half:
            self._why(f"it puts the robot {fix.lateral:+.2f} m off centre, off the flight")
            return
        limit = max(LIMIT_FLOOR_M, LIMIT_FRACTION * max(0.0, along))
        dlat, doff = fix.lateral - odom_lat, _wrap(fix.off - odom_off)
        if abs(dlat) > limit or abs(math.degrees(doff)) > SEARCH_DEG:
            self._why(f"it disagrees with odometry by {dlat:+.2f} m, {math.degrees(doff):+.1f} deg "
                      f"(bound {limit:.2f} m, {SEARCH_DEG:g} deg)")
            return
        if self._run and (abs(dlat - self._run[-1][0]) > AGREE_LATERAL_M
                          or abs(math.degrees(_wrap(doff - self._run[-1][1]))) > AGREE_HEADING_DEG):
            self._why("two scans in a row disagree")
            self._run.append((dlat, doff))
            return
        self._run.append((dlat, doff))
        self._run = self._run[-CONSECUTIVE:]
        if len(self._run) < CONSECUTIVE:
            return
        self._target = (sum(r[0] for r in self._run) / len(self._run),
                        sum(r[1] for r in self._run) / len(self._run))
        self.accepted += 1
        self.last_fix = fix
        if not self._said_used:
            self._said_used = True
            logger.warning("stairs flight %d: centring on the lidar (%s side%s%s): %+.2f m off centre, %+.1f deg "
                           "against the flight; odometry said %+.2f m, %+.1f deg", self._flight + 1, fix.sides,
                           "s" if fix.sides == "both" else " and the map's width",
                           f", {fix.width_m:.2f} m apart" if fix.width_m is not None else "",
                           fix.lateral, math.degrees(fix.off), odom_lat, math.degrees(odom_off))

    def steer(self, lateral: float, off: float, along: float, read: bool = True) -> Tuple[float, float]:
        """(lateral, off) to steer on this tick, from odometry's. `read`:
        look at the scan this tick (beside the flight proper); otherwise the
        offset already accepted is carried."""
        now = self._clock()
        self._history.append((now, lateral, off))
        while self._history and now - self._history[0][0] > HISTORY_S:
            self._history.pop(0)
        if read:
            self._read(now, along)
        if self._target is None:
            return lateral, off
        if self._offset is None:
            self._offset, self._offset_at = (0.0, 0.0), now
        dt = max(0.0, now - (self._offset_at or now))
        self._offset_at = now
        step_m, step_r = SLEW_M_PER_S * dt, math.radians(SLEW_DEG_PER_S) * dt
        ol, oo = self._offset
        tl, to = self._target
        ol += max(-step_m, min(step_m, tl - ol))
        oo += max(-step_r, min(step_r, _wrap(to - oo)))
        self._offset = (ol, oo)
        return lateral + ol, _wrap(off + oo)


__all__ = ["FlightCentring", "SideFix", "estimate"]
