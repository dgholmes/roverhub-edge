"""Is the survey's map going bad, while the robot still walks (schema 0.0.56).

WHY. On 2026-12-15 (COEX, a 60 min survey, FAST-LIO2 with no loop closure)
the path drifted in height by metres across one hall, and its tracking broke
for good 49:30 in. Nobody knew: the console showed the map growing, and the
build failed two hours after Stop & save. The post-survey checks
(survey_pipeline/legs_check.py: compare, find_break) see both, but only from
the recording, afterwards. This is the same judgement, live, so the operator
hears "tracking broke: stop and save now" at 49:30, not at 3 pm.

WHERE. survey_map.py (the live map child, which already hears /Odometry and
the IMU) feeds a SurveyHealthMonitor and puts `report()` in its stats line;
the bridge's survey controller turns its times into survey seconds
(shift_times), adds the words (describe) and publishes it as
SurveyStatus.health. Stdlib only (the bridge imports it too); the thresholds
are legs_check's own wherever there is one, so the live check and the one
after the survey never disagree about what a slip or a break is.

WHAT IT WATCHES
---------------
FAST-LIO2's /Odometry is in its own start frame, which is NOT level: the
lidar's mount pitches it (~19.8 deg on rover-jetson's backpack), so its raw z
is mostly distance walked. Every pose is levelled first with the rotation the
child takes from the IMU at rest (SurveyMap.set_level). Without it heights
are not judged at all (`levelled` False).

  tracking broken  legs_check.find_break's rule, one second at a time: the
                   path moves faster than BREAK_SPEED_MPS for BREAK_MIN_S (or a
                   pose is not a number). FAST-LIO2 does not come back from
                   that, so it is latched, and later poses are ignored. Dated
                   like find_break: where the legs first disagreed, or
                   BREAK_NO_LEGS_MARGIN_S earlier without legs; the map Stop &
                   save makes keeps BREAK_MARGIN_S less (rebuild.py cuts there).
  slips            legs_check.compare's 2 s windows, against the robot's own
                   leg odometry (/foot_odom/data): travel in each one's own
                   body frame, legs divided by the leg scale (fitted live by
                   compare's rule), flagged over max(FLAG_M, FLAG_FRACTION of
                   the legs' travel); flagged windows MERGE_GAP_S apart are one
                   slip. And its 30 s windows on straight-line distance
                   ("distance drift": a corridor stretched or shortened).
  height drift     the floor under the robot (levelled sensor height less its
                   measured height above the floor, so standing up or sitting
                   does not count) at a spot walked REVISIT_MIN_AGE_S or more
                   before, against what it was then. Measured at the same spot
                   on purpose: a level a degree off tilts the whole floor (100 m
                   of hall reads 1.7 m), and a ramp is a real height change;
                   both give a spot the same height every time it is walked,
                   and only drift does not. Latched at its worst: the parts
                   mapped before and after it do not line up, whatever comes
                   next -- once it has held for HEIGHT_PERSIST samples, so a
                   floor-tracker glitch is not latched. Plus a coarse fallback with no revisit: the floor
                   HEIGHT_CHANGE_WARN_M from where the survey began.

Times are seconds since `origin` (the child's start); the controller moves
them onto the survey's clock. Leg poses are timed by arrival; lidar poses by
the time the child gives (header stamp mapped onto arrival, survey_map.py).
"""
from __future__ import annotations

import math
import sys
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

_EDGE_ROOT = str(Path(__file__).resolve().parent.parent)
if _EDGE_ROOT not in sys.path:
    sys.path.append(_EDGE_ROOT)        # appended, as survey_controller does: never shadows a bridge module
try:
    from survey_pipeline import legs_check as lc
except ImportError:  # pragma: no cover -- survey_pipeline ships with the bridge
    lc = None  # type: ignore[assignment]

# The slip warning stays up this long after the last slip, so an operator who
# looked away for a minute still sees it; the count and the worst stay for the
# whole survey (that part of the map is shifted whatever happens next).
SLIP_RECENT_S = 120.0
# Leg odometry not heard for this long: slips can no longer be checked. It
# runs at ~200 Hz, so a few seconds of nothing is a lost topic, not a pause.
LEGS_STALE_S = 5.0
# Kept per stream: the longest window (legs_check.DRIFT_WINDOW_S, 30 s) with
# room for the windows to lag behind the newest pose.
BUFFER_S = 90.0
# Leg poses kept per second (legs_check.FOOT_HZ's rule: the topic is ~200 Hz).
LEGS_KEEP_HZ = 20.0
# "The same spot": the floor is sampled once a second into cells this big.
# A ramp of 1:12 (the steepest a building usually has) rises 0.13 m across
# one, far under HEIGHT_WARN_M.
REVISIT_CELL_M = 1.5
# A cell counts as revisited only this long after it was first walked:
# sooner is the same pass (standing still, turning on the spot), which says
# nothing about drift.
REVISIT_MIN_AGE_S = 60.0
# Revisit differences (and floor heights) are the median of this many
# one-second samples, so one bad pose or floor reading moves nothing.
HEIGHT_SMOOTH = 5
# Height drift is latched only after this many revisit samples in a row (one a
# second while walking ground walked before) at HEIGHT_WARN_M or more. Real
# drift only grows, so it passes; a floor-tracker glitch (a table top taken for
# the floor for ~10 s) does not.
HEIGHT_PERSIST = 15
# The floor at a revisited spot this far off is drift worth stopping for. The
# floor estimate is good to a few cm (survey_map.FloorTracker, 2.5 cm bins);
# at 0.5 m the map holds two floors there, and the planning grid's floor
# search (FLOOR_TOL_M 0.08) sees only one of them.
HEIGHT_WARN_M = 0.5
# Past this, the rest of the survey will not line up with its start at all:
# the console says stop now, not "finish this area".
HEIGHT_STOP_M = 1.5
# The fallback with no revisit: the floor this far above or below the start
# floor. A survey is one floor (StartSurveyParams.floor_index), and a level a
# degree off reads 1.7 m over 100 m, so it is set above that; the words say
# "if the robot did not take stairs or a ramp".
HEIGHT_CHANGE_WARN_M = 2.0
# Before the floor under the sensor is measured: its walking height (2026-11-11).
DEFAULT_LIDAR_HEIGHT_M = 0.45

Mat = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
IDENTITY: Mat = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _median(values: Sequence[float]) -> float:
    s = sorted(values)
    m = len(s) // 2
    return s[m] if len(s) % 2 else (s[m - 1] + s[m]) / 2


def _finite(*values: float) -> bool:
    return all(math.isfinite(v) for v in values)


def _r(value: Optional[float], digits: int = 2) -> Optional[float]:
    if value is None or not math.isfinite(value):
        return None
    return round(value, digits) + 0.0     # never -0.0


@dataclass
class _Slip:
    start: float          # the first flagged window's start
    last: float           # the last flagged window's start
    max_m: float

    @property
    def end(self) -> float:
        return self.last + lc.WINDOW_S


class SurveyHealthMonitor:
    """Feed it poses; ask it for a SurveyHealth-shaped dict once a second."""

    def __init__(self, origin: float = 0.0) -> None:
        self.origin = origin
        self._level: Mat = IDENTITY
        self.levelled = False
        # (t, x, y, z, yaw) levelled; (t, x, y, yaw) in the legs' own frame.
        self._lio: Deque[Tuple[float, float, float, float, float]] = deque()
        self._legs: Deque[Tuple[float, float, float, float]] = deque()
        self._legs_heard: Optional[float] = None
        self._legs_kept: Optional[float] = None
        # One mark a second: (t, (x, y, z)).
        self._mark: Optional[Tuple[float, Tuple[float, float, float]]] = None
        self._next_mark: Optional[float] = None
        self._run_start: Optional[float] = None
        self._fastest = 0.0
        self.speed: Optional[float] = None
        self._began: Optional[float] = None       # the runaway's first second
        self._broken_seen: Optional[float] = None  # when it was found
        # The windows.
        self._next_window: Optional[float] = None
        self._next_drift: Optional[float] = None
        self._ratios: Deque[float] = deque(maxlen=600)
        self.scale = lc.LEG_SCALE if lc else 0.88
        self._slips: List[_Slip] = []
        self._drift_pct: Optional[float] = None
        self._drift_at: Optional[float] = None
        # Height.
        self._cells: Dict[Tuple[int, int], Tuple[float, float]] = {}
        self._floor_start: List[float] = []
        self._floor_recent: Deque[float] = deque(maxlen=HEIGHT_SMOOTH)
        self._revisits: Deque[Tuple[float, float]] = deque(maxlen=HEIGHT_SMOOTH)
        self._height_drift: Optional[float] = None     # latched (HEIGHT_PERSIST)
        self._height_now: Optional[float] = None
        self._height_over = 0
        self._height_drift_at: Optional[float] = None
        self._height_measured = False

    # -- input --
    def set_level(self, rotation: Sequence[Sequence[float]]) -> None:
        """The rotation taking FAST-LIO2's frame to gravity-up (the IMU at rest)."""
        self._level = tuple(tuple(float(c) for c in row) for row in rotation)  # type: ignore[assignment]
        self.levelled = True

    @property
    def broken(self) -> bool:
        return self._began is not None

    def add_lidar(self, t: float, position: Sequence[float], quaternion: Sequence[float],
                  lidar_height_m: Optional[float] = None) -> None:
        """One FAST-LIO2 pose (its raw frame) at `t`; `lidar_height_m` the
        sensor's measured height above the floor, None before it is measured."""
        if self.broken or lc is None:
            return
        if not _finite(t, *position, *quaternion):
            self._break(t, math.inf)
            return
        if self._lio and t <= self._lio[-1][0]:
            return
        p = lc._apply(self._level, position)
        f = lc._apply(self._level, lc.x_axis(quaternion))
        if not _finite(*p, *f):            # finite in, overflowed levelling it: kilometres past any building
            self._break(t, math.inf)
            return
        yaw = math.atan2(f[1], f[0])
        if self._lio:
            prev = self._lio[-1][4]
            yaw = prev + (yaw - prev + math.pi) % (2 * math.pi) - math.pi
        self._lio.append((t, p[0], p[1], p[2], yaw))
        self._trim(self._lio, t)
        if self._next_mark is None:
            self._next_mark = t
        if t >= self._next_mark:
            self._next_mark += 1.0
            if self._next_mark <= t:
                self._next_mark = t + 1.0
            self._second(t, p, lidar_height_m)

    def add_legs(self, t: float, position: Sequence[float], quaternion: Sequence[float]) -> None:
        """One /foot_odom/data pose at its arrival time `t`."""
        if lc is None or not _finite(t, *position, *quaternion):
            return
        self._legs_heard = t
        if self._legs_kept is not None and t - self._legs_kept < 1.0 / LEGS_KEEP_HZ:
            return
        if self._legs and t <= self._legs[-1][0]:
            return
        self._legs_kept = t
        f = lc.x_axis(quaternion)
        yaw = math.atan2(f[1], f[0])
        if self._legs:
            prev = self._legs[-1][3]
            yaw = prev + (yaw - prev + math.pi) % (2 * math.pi) - math.pi
        self._legs.append((t, float(position[0]), float(position[1]), yaw))
        self._trim(self._legs, t)

    @staticmethod
    def _trim(buf: Deque, t: float) -> None:
        while buf and buf[0][0] < t - BUFFER_S:
            buf.popleft()

    # -- one second of path --
    def _second(self, t: float, p: Tuple[float, float, float], lidar_height_m: Optional[float]) -> None:
        prev, self._mark = self._mark, (t, p)
        if prev is None:
            return
        dt = t - prev[0]
        speed = math.dist(p, prev[1]) / dt if dt > 0 else 0.0
        self.speed = speed if math.isfinite(speed) else None
        if speed > lc.BREAK_SPEED_MPS or not math.isfinite(speed):
            if self._run_start is None:
                self._run_start, self._fastest = prev[0], 0.0
            self._fastest = max(self._fastest, speed) if math.isfinite(speed) else math.inf
            if t - self._run_start >= lc.BREAK_MIN_S:
                self._break(self._run_start, self._fastest, seen=t)
            return
        self._run_start, self._fastest = None, 0.0
        if self.levelled:
            self._height(t, p, lidar_height_m)

    def _break(self, began: float, fastest: float, seen: Optional[float] = None) -> None:
        self._began = began
        self._broken_seen = began if seen is None else seen
        self._fastest = fastest
        self.speed = None if not math.isfinite(fastest) else fastest

    def _height(self, t: float, p: Tuple[float, float, float], lidar_height_m: Optional[float]) -> None:
        if lidar_height_m is not None:
            self._height_measured = True
        raw = p[2] - (DEFAULT_LIDAR_HEIGHT_M if lidar_height_m is None else lidar_height_m)
        if len(self._floor_start) < HEIGHT_SMOOTH:
            self._floor_start.append(raw)
        self._floor_recent.append(raw)
        floor = _median(self._floor_recent)
        cell = (math.floor(p[0] / REVISIT_CELL_M), math.floor(p[1] / REVISIT_CELL_M))
        first = self._cells.get(cell)
        if first is None:
            self._cells[cell] = (t, floor)
            return
        if t - first[0] < REVISIT_MIN_AGE_S:
            return
        self._revisits.append((t, floor - first[1]))
        if len(self._revisits) < 3:
            return
        now = _median([d for _t, d in self._revisits])
        self._height_now = now
        self._height_over = self._height_over + 1 if abs(now) >= HEIGHT_WARN_M else 0
        if self._height_over >= HEIGHT_PERSIST and (
                self._height_drift is None or abs(now) > abs(self._height_drift)):
            self._height_drift, self._height_drift_at = now, t

    # -- the windows (legs_check.compare, a window at a time) --
    def _legs_live(self, now: float) -> bool:
        return self._legs_heard is not None and now - self._legs_heard <= LEGS_STALE_S and len(self._legs) >= 2

    def _windows(self, now: float) -> None:
        if len(self._lio) < 2 or len(self._legs) < 2:
            return
        lio = lc.Path2D([r[0] for r in self._lio], [r[1] for r in self._lio], [r[2] for r in self._lio],
                        [r[4] for r in self._lio])
        legs = lc.Path2D([r[0] for r in self._legs], [r[1] for r in self._legs], [r[2] for r in self._legs],
                         [r[3] for r in self._legs])
        first = max(lio.t[0], legs.t[0])
        end = min(lio.t[-1], legs.t[-1])
        if self._broken_seen is not None:
            end = min(end, self._broken_seen)
        if self._next_window is None or self._next_window < first:
            self._next_window = first if self._next_window is None else (
                self._next_window + math.ceil((first - self._next_window) / lc.STEP_S) * lc.STEP_S)
        if self._next_drift is None or self._next_drift < first:
            self._next_drift = first if self._next_drift is None else (
                self._next_drift + math.ceil((first - self._next_drift) / lc.DRIFT_STEP_S) * lc.DRIFT_STEP_S)
        while self._next_window + lc.WINDOW_S <= end:
            self._window(lio, legs, self._next_window)
            self._next_window += lc.STEP_S
        while self._next_drift + lc.DRIFT_WINDOW_S <= end:
            self._drift(lio, legs, self._next_drift)
            self._next_drift += lc.DRIFT_STEP_S

    def _window(self, lio: Any, legs: Any, a: float) -> None:
        b = a + lc.WINDOW_S
        lf, ll = lio.travel(a, b)
        gf, gl = legs.travel(a, b)
        lm, gm = math.hypot(lf, ll), math.hypot(gf, gl)
        if gm > lc.MOVING_M and lm > lc.MOVING_M:
            ratio = gm / lm
            if 0.5 * lc.LEG_SCALE <= ratio <= 1.5 * lc.LEG_SCALE:
                self._ratios.append(ratio)
                if len(self._ratios) >= lc.MIN_SCALE_WINDOWS:
                    fit = _median(self._ratios)
                    if lc.SCALE_RANGE[0] <= fit <= lc.SCALE_RANGE[1]:
                        self.scale = fit
        gf, gl = gf / self.scale, gl / self.scale
        d = math.hypot(lf - gf, ll - gl)
        if not d > max(lc.FLAG_M, lc.FLAG_FRACTION * math.hypot(gf, gl)):
            return
        last = self._slips[-1] if self._slips else None
        if last is not None and a - last.last <= lc.MERGE_GAP_S:
            last.last, last.max_m = a, max(last.max_m, d)
        else:
            self._slips.append(_Slip(a, a, d))

    def _drift(self, lio: Any, legs: Any, a: float) -> None:
        b = a + lc.DRIFT_WINDOW_S
        if any(s.start < b and a < s.end for s in self._slips):
            return
        dl = lio.distance(a, b)
        dg = legs.distance(a, b) / self.scale
        if abs(dl - dg) > max(lc.DRIFT_M, lc.DRIFT_FRACTION * dg) and dg > 0:
            pct = 100.0 * (dl - dg) / dg
            if self._drift_pct is None or abs(pct) > abs(self._drift_pct):
                self._drift_pct = pct
            self._drift_at = b

    # -- output --
    def _broke_at(self, legs_checked: bool) -> float:
        began = self._began if self._began is not None else 0.0
        if not legs_checked and not self._slips:
            at = began - lc.BREAK_NO_LEGS_MARGIN_S
        else:
            slips = [s for s in self._slips
                     if s.start <= began + lc.WINDOW_S and s.end >= began - lc.MERGE_GAP_S]
            at = min(began, min(s.start for s in slips)) if slips else began - lc.WINDOW_S
        return max(at, self.origin)

    def report(self, now: float) -> Dict[str, Any]:
        """SurveyHealth's fields, but `message` (describe) and with times in
        seconds since `origin` (shift_times)."""
        if lc is None:
            return {"level": "unknown", "reason": "waiting"}
        legs_live = self._legs_live(now)
        if legs_live or self.broken:
            self._windows(now)
        legs_checked = legs_live and (self._next_window is not None)
        o = self.origin
        out: Dict[str, Any] = {
            "levelled": self.levelled, "legs_checked": bool(legs_checked),
            "speed_mps": _r(min(self.speed, 1e6) if self.speed is not None else None, 2),
            "slips": len(self._slips),
            "worst_slip_m": _r(max(s.max_m for s in self._slips)) if self._slips else None,
            "last_slip_at_s": _r(max(self._slips[-1].end - o, 0.0), 1) if self._slips else None,
            "distance_drift_pct": _r(self._drift_pct, 1),
        }
        if self.levelled and self._floor_start and self._mark is not None:
            out["height_change_m"] = _r(_median(self._floor_recent) - _median(self._floor_start))
            if self._height_drift is not None:
                out["height_drift_m"] = _r(self._height_drift)
                out["height_drift_at_s"] = _r(max(self._height_drift_at - o, 0.0), 1)
            elif self._height_now is not None:
                out["height_drift_m"] = _r(self._height_now)
        if self.broken:
            at = self._broke_at(legs_checked or bool(self._slips))
            out["broke_at_s"] = _r(at - o, 1)
            cut = at - o - lc.BREAK_MARGIN_S
            out["kept_until_s"] = _r(cut, 1) if cut >= lc.BREAK_MIN_KEEP_S else None
            out["speed_mps"] = _r(min(self._fastest, 1e6), 1) if math.isfinite(self._fastest) else None
            out.update(level="broken", reason="tracking_broken")
            return out
        if self._mark is None:
            out.update(level="unknown", reason="waiting")
            return out
        reason = None
        drift = self._height_drift if self.levelled else None
        change = out.get("height_change_m")
        if drift is not None and abs(drift) >= HEIGHT_WARN_M:
            reason = "height_drift"
        elif self._slips and now - self._slips[-1].end <= SLIP_RECENT_S:
            reason = "slipping"
        elif change is not None and abs(change) >= HEIGHT_CHANGE_WARN_M:
            reason = "height_change"
        elif self._drift_at is not None and now - self._drift_at <= SLIP_RECENT_S:
            reason = "distance_drift"
        out.update(level="warning" if reason else "ok", reason=reason)
        return out


# ---- for the controller -------------------------------------------------------------

TIME_FIELDS = ("broke_at_s", "kept_until_s", "height_drift_at_s", "last_slip_at_s")


def shift_times(health: Dict[str, Any], offset_s: float) -> Dict[str, Any]:
    """`health` with its times moved by `offset_s` (the child's clock onto the
    survey's), never below zero."""
    out = dict(health)
    for k in TIME_FIELDS:
        if out.get(k) is not None:
            out[k] = round(max(float(out[k]) + offset_s, 0.0), 1)
    return out


def _clock(seconds: Optional[float]) -> str:
    s = max(0, int(round(seconds or 0.0)))
    if s >= 3600:
        return "{}:{:02d}:{:02d}".format(s // 3600, s % 3600 // 60, s % 60)
    return "{}:{:02d}".format(s // 60, s % 60)


def describe(health: Dict[str, Any]) -> Optional[str]:
    """The operator's words for `health` (English; the console has its own
    in the operator's language), or None when all is well."""
    reason = health.get("reason")
    if reason == "tracking_broken":
        head = "The lidar tracking broke at {} and will not recover: nothing mapped since then is usable".format(
            _clock(health.get("broke_at_s")))
        if health.get("kept_until_s") is None:
            return head + ". Too little came before it to keep: stop, and start a new survey."
        return head + ". Stop & save now: the map keeps the survey up to {}.".format(
            _clock(health.get("kept_until_s")))
    if reason == "height_drift":
        d = float(health.get("height_drift_m") or 0.0)
        head = "A spot walked before now reads {:.1f} m {} than it did (at {}): the map's height is drifting".format(
            abs(d), "higher" if d > 0 else "lower", _clock(health.get("height_drift_at_s")))
        if abs(d) >= HEIGHT_STOP_M:
            return head + ". Stop & save now, and survey the rest as a new survey."
        return head + ". Finish this area, Stop & save, and survey the rest as a new survey."
    if reason == "slipping":
        n = int(health.get("slips") or 0)
        return ("The lidar and the robot's legs disagreed by up to {:.1f} m ({} at {}): that part of the "
                "map may be shifted or doubled. Walk slowly past walls and features, and do not stand "
                "still facing down a long, bare corridor.".format(
                    float(health.get("worst_slip_m") or 0.0),
                    "once" if n == 1 else "{} times, the last".format(n),
                    _clock(health.get("last_slip_at_s"))))
    if reason == "height_change":
        d = float(health.get("height_change_m") or 0.0)
        return ("The floor reads {:.1f} m {} where the survey began. If the robot did not take stairs or "
                "a ramp, the map's height is drifting: finish this area, Stop & save, and survey the "
                "rest as a new survey.".format(abs(d), "above" if d > 0 else "below"))
    if reason == "distance_drift":
        pct = float(health.get("distance_drift_pct") or 0.0)
        return ("Over 30 s the lidar measured {:.0f} % {} than the legs walked: a long corridor may be "
                "{} in the map. Walk past walls and features where you can.".format(
                    abs(pct), "more" if pct > 0 else "less", "stretched" if pct > 0 else "shortened"))
    if reason == "waiting":
        return "The map check starts once the lidar is levelled and the path begins."
    if reason == "stale":
        return "The map check has stopped reporting: watch the map yourself."
    return None


__all__ = [
    "HEIGHT_CHANGE_WARN_M", "HEIGHT_STOP_M", "HEIGHT_WARN_M", "LEGS_STALE_S", "REVISIT_CELL_M",
    "REVISIT_MIN_AGE_S", "SLIP_RECENT_S", "SurveyHealthMonitor", "describe", "shift_times",
]
