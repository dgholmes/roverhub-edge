"""Check a survey's FAST-LIO2 path against the robot's own legs.

WHY. On rover-jetson both live surveys of 2026-11-18 and 11-19 were ruined the
same way: with the robot standing near the end of a corridor, FAST-LIO2 slid
several metres along it (2-4 m/s while the legs read 1 cm/s and the IMU a flat
1 g), then kept mapping in the wrong place -- 11-19's map grew a ghost copy of
the office 19 m away. Clean replays of the same bags never slid, so the
rebuild (rebuild.py) usually fixes it; but only a check says whether it did.
The legs (/foot_odom/data, the robot's leg odometry, ~200 Hz, recorded in
every survey bag) are independent of the lidar and good to ~2 cm per 2 s: in
the clean runs FAST-LIO2 and the legs never differed by more than 0.18 m in a
2 s window, and every slide went over 0.3 m in one. Evidence:
docs/research-notes/_inbox/2026-11-19-corridor-slides-degeneracy.log (root).

WHAT. Every second, the travel of the next 2 s in each one's OWN body frame
(forward and sideways), so the two frames never have to be aligned:

  * FAST-LIO2: /Odometry poses on their header stamps (the lidar clock),
    levelled with gravity (the IMU's first second at rest: camera_init is the
    IMU's own frame at start, pitched with the lidar mount), heading = the
    IMU x axis projected onto the floor;
  * legs: /foot_odom/data on the bag's RECEIVE time (its header is the
    robot's clock, which is not the lidar's), moved onto the lidar clock by
    the median (receive time - header) of /livox/lidar, and divided by the
    leg scale: fitted per survey from the windows where both walked (the
    legs read short, 0.88 measured 2026-11-11), else LEG_SCALE.

A window disagrees when the two travels differ by more than FLAG_M, or by
FLAG_FRACTION of the legs' travel when that is more. Disagreeing windows
less than MERGE_GAP_S apart make one stretch ("slip").

That catches a slide, not slow drift. In a long corridor with no loop (a
shopping mall, a tunnel) FAST-LIO2 can under- or over-read the distance along
the corridor by a few per cent, which no 2 s window shows and no loop closure
can correct. So the same comparison also runs over DRIFT_WINDOW_S windows, on
the straight-line distance each one covered (frame-free, so the legs' own
heading drift does not count): a window disagrees when the distances differ
by more than DRIFT_M, or DRIFT_FRACTION of the legs' distance when that is
more ("drift"). The leg scale is fitted per survey, so a FAST-LIO2 that reads
every distance short by the same factor is not seen; one that reads ONE
corridor short is.

Numpy-free (stdlib only): rebuild.py runs in the bridge, whose venv has no
numpy. Reading the bag is one front-to-back pass with mcap_lite, so call it
in a thread.
"""
from __future__ import annotations

import bisect
import json
import math
import os
import struct
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from . import mcap_lite

FOOT_TOPIC = "/foot_odom/data"
LIDAR_TOPIC = "/livox/lidar"
IMU_TOPIC = "/livox/imu"
ODOM_TOPIC = "/Odometry"

WINDOW_S = 2.0
STEP_S = 1.0
FLAG_M = 0.3
FLAG_FRACTION = 0.25
MERGE_GAP_S = 3.0
DRIFT_WINDOW_S = 30.0
DRIFT_STEP_S = 5.0
DRIFT_M = 0.75
DRIFT_FRACTION = 0.10
MOVING_M = 0.15            # legs travel in a window, to count as walking (scale fit)
LEG_SCALE = 0.88           # legs distance / true distance, measured 2026-11-11
SCALE_RANGE = (0.80, 0.96)       # fitted 0.85-0.91 on four 2026-11 runs
MIN_SCALE_WINDOWS = 20
FOOT_HZ = 20.0             # keep this many leg poses a second (the topic runs ~200 Hz)
IMU_REST_S = 1.0
MIN_WINDOWS = 10
# A break: the path runs away and the map after it is lost (see find_break).
BREAK_SPEED_MPS = 8.0      # the robot's top speed is under 4 m/s; the corridor slides were 2-4 m/s
BREAK_MIN_S = 5.0          # this fast for this long: 40 m and more, no slide does that
BREAK_MARGIN_S = 10.0      # the map is cut this long before the break began
BREAK_NO_LEGS_MARGIN_S = 20.0   # more, when the legs cannot say when it began
BREAK_MIN_KEEP_S = 30.0    # a break in the first seconds leaves nothing worth a map


# --------------------------------------------------------------------------
# CDR (little-endian only, as mcap_lite and survey_bag.py read it)
# --------------------------------------------------------------------------

def _align(offset: int, n: int) -> int:
    return (offset + n - 1) // n * n


def _header(data: bytes) -> Tuple[int, int]:
    """(header stamp ns, offset just past header.frame_id) of a CDR message."""
    if len(data) < 12 or data[1] != 0x01:
        raise ValueError("not little-endian CDR")
    sec, nsec = struct.unpack_from("<iI", data, 4)
    (n,) = struct.unpack_from("<I", data, 12)
    return sec * 1_000_000_000 + nsec, 16 + n


def header_stamp(data: bytes) -> int:
    """A CDR message's header stamp, ns (its first 16 bytes are enough)."""
    return _header(data)[0]


def parse_odometry(data: bytes) -> Tuple[int, Tuple[float, float, float], Tuple[float, float, float, float]]:
    """(stamp ns, position, quaternion x y z w) of a nav_msgs/Odometry."""
    stamp, off = _header(data)
    off = 4 + _align(off - 4, 4)
    (n,) = struct.unpack_from("<I", data, off)          # child_frame_id
    off = 4 + _align(off + 4 + n - 4, 8)
    v = struct.unpack_from("<7d", data, off)
    return stamp, (v[0], v[1], v[2]), (v[3], v[4], v[5], v[6])


def parse_imu_acc(data: bytes) -> Tuple[int, Tuple[float, float, float]]:
    """(stamp ns, linear acceleration) of a sensor_msgs/Imu."""
    stamp, off = _header(data)
    off = 4 + _align(off - 4, 8)
    off += 4 * 8 + 9 * 8 + 3 * 8 + 9 * 8                # orientation, cov, angular velocity, cov
    return stamp, struct.unpack_from("<3d", data, off)


# --------------------------------------------------------------------------
# geometry, by hand
# --------------------------------------------------------------------------

Mat = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
IDENTITY: Mat = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def level_from_up(up: Sequence[float]) -> Mat:
    """The rotation taking `up` onto +z (Rodrigues about up x ez)."""
    norm = math.sqrt(sum(c * c for c in up))
    if norm == 0:
        return IDENTITY
    ux, uy, uz = (c / norm for c in up)
    ax, ay = uy, -ux                                    # up x ez, z component 0
    s = math.hypot(ax, ay)
    if s < 1e-12:
        return IDENTITY
    kx, ky = ax / s, ay / s
    theta = math.atan2(s, uz)
    c, sn, t = math.cos(theta), math.sin(theta), 1 - math.cos(theta)
    return ((c + kx * kx * t, kx * ky * t, ky * sn),
            (kx * ky * t, c + ky * ky * t, -kx * sn),
            (-ky * sn, kx * sn, c))


def _apply(m: Mat, v: Sequence[float]) -> Tuple[float, float, float]:
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))  # type: ignore


def x_axis(q: Sequence[float]) -> Tuple[float, float, float]:
    """The first column of a quaternion's rotation matrix (x y z w)."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return (1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w))


def _unwrap(angles: List[float]) -> List[float]:
    out: List[float] = []
    for a in angles:
        if out:
            d = a - out[-1]
            a = out[-1] + (d + math.pi) % (2 * math.pi) - math.pi
        out.append(a)
    return out


@dataclass
class Path2D:
    """A path on the floor: times (s, one clock), x, y, heading (unwrapped)."""
    t: List[float]
    x: List[float]
    y: List[float]
    yaw: List[float]
    raw: Optional[List[Tuple[float, float]]] = None   # unlevelled x, y: the track.csv frame

    def __len__(self) -> int:
        return len(self.t)

    def at(self, when: float) -> Tuple[float, float, float]:
        i = bisect.bisect_right(self.t, when)
        i = min(max(i, 1), len(self.t) - 1)
        t0, t1 = self.t[i - 1], self.t[i]
        s = 0.0 if t1 == t0 else min(max((when - t0) / (t1 - t0), 0.0), 1.0)
        return (self.x[i - 1] + s * (self.x[i] - self.x[i - 1]),
                self.y[i - 1] + s * (self.y[i] - self.y[i - 1]),
                self.yaw[i - 1] + s * (self.yaw[i] - self.yaw[i - 1]))

    def raw_at(self, when: float) -> Tuple[float, float]:
        """Unlevelled x, y at `when` (the frame track.csv and the map are in)."""
        if not self.raw:
            x, y, _ = self.at(when)
            return x, y
        i = bisect.bisect_right(self.t, when)
        i = min(max(i, 1), len(self.t) - 1)
        t0, t1 = self.t[i - 1], self.t[i]
        s = 0.0 if t1 == t0 else min(max((when - t0) / (t1 - t0), 0.0), 1.0)
        (x0, y0), (x1, y1) = self.raw[i - 1], self.raw[i]
        return x0 + s * (x1 - x0), y0 + s * (y1 - y0)

    def distance(self, a: float, b: float) -> float:
        """Straight-line distance on the floor from a to b."""
        x0, y0, _ = self.at(a)
        x1, y1, _ = self.at(b)
        return math.hypot(x1 - x0, y1 - y0)

    def travel(self, a: float, b: float) -> Tuple[float, float]:
        """(forward, sideways) from a to b, in the body frame at the middle."""
        x0, y0, _ = self.at(a)
        x1, y1, _ = self.at(b)
        _, _, yaw = self.at((a + b) / 2)
        dx, dy = x1 - x0, y1 - y0
        c, s = math.cos(yaw), math.sin(yaw)
        return dx * c + dy * s, -dx * s + dy * c


def path_from_poses(poses: Sequence[Tuple[int, Tuple[float, float, float], Tuple[float, float, float, float]]],
                    level: Mat = IDENTITY, t_offset_ns: int = 0) -> Path2D:
    """Levelled floor path from (stamp ns, position, quaternion) poses, sorted."""
    rows = sorted(poses, key=lambda p: p[0])
    t, x, y, yaw, raw = [], [], [], [], []
    for stamp, pos, q in rows:
        p = _apply(level, pos)
        f = _apply(level, x_axis(q))
        t.append((stamp - t_offset_ns) / 1e9)
        x.append(p[0])
        y.append(p[1])
        raw.append((pos[0], pos[1]))
        yaw.append(math.atan2(f[1], f[0]))
    return Path2D(t, x, y, _unwrap(yaw), raw)


# --------------------------------------------------------------------------
# reading a survey bag once
# --------------------------------------------------------------------------

@dataclass
class Recording:
    """What one pass over the survey's bag gives the check."""
    legs: Optional[Path2D]                    # on the lidar clock, seconds since `epoch_ns`
    live: List[tuple]                         # the live /Odometry poses (header stamps)
    level: Mat
    levelled: bool
    clock_offset_s: float                     # median(receive - header) of /livox/lidar
    epoch_ns: int                             # the first lidar header stamp
    foot_messages: int = 0
    why_not: Optional[str] = None             # why there are no legs to check against


def read_recording(bag_file: Path) -> Recording:
    """One front-to-back pass: the legs (thinned to FOOT_HZ), the lidar clock
    offset, gravity at rest, and the live /Odometry."""
    foot_raw: List[Tuple[int, Tuple[float, float, float], Tuple[float, float, float, float]]] = []
    live: List[tuple] = []
    offsets: List[int] = []
    accs: List[Tuple[float, float, float]] = []
    imu_first: Optional[int] = None
    epoch: Optional[int] = None
    foot_count = 0
    last_kept = None
    keep_every_ns = int(1e9 / FOOT_HZ)
    lidar_seen = 0
    with open(bag_file, "rb") as handle:
        reader = mcap_lite.Reader(handle)
        for _schema, channel, message in reader.iter_messages(
                topics=[FOOT_TOPIC, LIDAR_TOPIC, IMU_TOPIC, ODOM_TOPIC]):
            topic, data = channel.topic, message.data
            try:
                if topic == FOOT_TOPIC:
                    foot_count += 1
                    t = message.log_time
                    if last_kept is None or t - last_kept >= keep_every_ns:
                        _stamp, pos, q = parse_odometry(data)
                        foot_raw.append((t, pos, q))
                        last_kept = t
                elif topic == LIDAR_TOPIC:
                    stamp, _ = _header(data)
                    epoch = stamp if epoch is None else min(epoch, stamp)
                    if lidar_seen % 10 == 0:
                        offsets.append(message.log_time - stamp)
                    lidar_seen += 1
                elif topic == IMU_TOPIC:
                    if imu_first is None or len(accs) < 4000:
                        stamp, acc = parse_imu_acc(data)
                        imu_first = stamp if imu_first is None else imu_first
                        if stamp - imu_first <= IMU_REST_S * 1e9:
                            accs.append(acc)
                elif topic == ODOM_TOPIC:
                    live.append(parse_odometry(data))
            except (ValueError, struct.error):
                continue
    offsets.sort()
    offset = offsets[len(offsets) // 2] if offsets else 0
    level, levelled = IDENTITY, False
    if len(accs) >= 20:
        up = [sum(a[i] for a in accs) / len(accs) for i in range(3)]
        level, levelled = level_from_up(up), True
    epoch = epoch if epoch is not None else (live[0][0] if live else 0)
    why = None
    legs = None
    if foot_count == 0:
        why = "the recording has no leg odometry ({})".format(FOOT_TOPIC)
    elif not offsets:
        why = "the recording has no lidar scans to put the legs on the lidar's clock"
    else:
        # The legs' own frame is level (the robot's odometry): heading from the quaternion.
        legs = path_from_poses([(t - offset, pos, q) for t, pos, q in foot_raw], IDENTITY, epoch)
    return Recording(legs=legs, live=live, level=level, levelled=levelled,
                     clock_offset_s=round(offset / 1e9, 4), epoch_ns=epoch,
                     foot_messages=foot_count, why_not=why)


def read_odometry(path: Path) -> List[tuple]:
    """(stamp, position, quaternion) of every /Odometry in an .mcap (the rebuild's)."""
    out = []
    for f in mcap_lite.bag_files(path):
        with open(f, "rb") as handle:
            for _s, _c, message in mcap_lite.Reader(handle).iter_messages(topics=[ODOM_TOPIC]):
                try:
                    out.append(parse_odometry(message.data))
                except (ValueError, struct.error):
                    continue
    return out


# --------------------------------------------------------------------------
# the check
# --------------------------------------------------------------------------

def _median(values: List[float]) -> float:
    s = sorted(values)
    if not s:
        return 0.0
    m = len(s) // 2
    return s[m] if len(s) % 2 else (s[m - 1] + s[m]) / 2


def _pct(values: List[float], p: float) -> float:
    s = sorted(values)
    if not s:
        return 0.0
    return s[min(len(s) - 1, int(round(p / 100.0 * (len(s) - 1))))]


@dataclass
class Check:
    available: bool
    why: str
    source: str = ""
    scale: float = LEG_SCALE
    scale_fitted: bool = False
    windows: int = 0
    median_m: float = 0.0
    p99_m: float = 0.0
    max_m: float = 0.0
    flagged_s: float = 0.0
    stretches: List[Dict[str, Any]] = field(default_factory=list)
    series: List[List[float]] = field(default_factory=list)   # [t, FAST-LIO2 m, legs m, difference m]
    clock_offset_s: float = 0.0
    levelled: bool = False
    path_t0: float = 0.0          # this path's first pose, s since the recording's epoch

    @property
    def agrees(self) -> bool:
        return self.available and not self.stretches

    def to_json(self, series: bool = True) -> Dict[str, Any]:
        out = {k: getattr(self, k) for k in (
            "available", "why", "source", "scale", "scale_fitted", "windows", "median_m", "p99_m",
            "max_m", "flagged_s", "stretches", "clock_offset_s", "levelled")}
        out["agrees"] = self.agrees
        if series:
            out["series"] = self.series
        return out

    def summary(self) -> Dict[str, Any]:
        return self.to_json(series=False)


def from_json(data: Dict[str, Any]) -> Check:
    """A Check back from its to_json() (legs-*.json)."""
    known = {k: data[k] for k in Check.__dataclass_fields__ if k in data}
    known.setdefault("available", False)
    known.setdefault("why", "")
    return Check(**known)


def unavailable(why: str, source: str = "") -> Check:
    return Check(available=False, why=why, source=source)


def compare(poses: Sequence[tuple], recording: Recording, source: str = "",
            scale: Optional[float] = None) -> Check:
    """FAST-LIO2's `poses` against the recording's legs."""
    if recording.legs is None:
        return unavailable(recording.why_not or "no leg odometry", source)
    if len(poses) < 2:
        return unavailable("the path has fewer than two poses", source)
    lio = path_from_poses(poses, recording.level, recording.epoch_ns)
    legs = recording.legs
    start = max(lio.t[0], legs.t[0])
    end = min(lio.t[-1], legs.t[-1]) - WINDOW_S
    if end - start < MIN_WINDOWS * STEP_S:
        return unavailable("the path and the legs overlap for under {:.0f} s".format(
            MIN_WINDOWS * STEP_S + WINDOW_S), source)
    rows = []
    t = start
    while t <= end:
        lf, ll = lio.travel(t, t + WINDOW_S)
        gf, gl = legs.travel(t, t + WINDOW_S)
        rows.append((t, lf, ll, gf, gl))
        t += STEP_S
    fitted = False
    if scale is None:
        ratios = [math.hypot(gf, gl) / math.hypot(lf, ll) for _t, lf, ll, gf, gl in rows
                  if math.hypot(gf, gl) > MOVING_M and math.hypot(lf, ll) > MOVING_M]
        ratios = [r for r in ratios if 0.5 * LEG_SCALE <= r <= 1.5 * LEG_SCALE]
        scale = LEG_SCALE
        if len(ratios) >= MIN_SCALE_WINDOWS:
            fit = _median(ratios)
            if SCALE_RANGE[0] <= fit <= SCALE_RANGE[1]:
                scale, fitted = fit, True
    diffs, series, flagged = [], [], []
    for t, lf, ll, gf, gl in rows:
        gf, gl = gf / scale, gl / scale
        d = math.hypot(lf - gf, ll - gl)
        legs_m = math.hypot(gf, gl)
        diffs.append(d)
        series.append([round(t - lio.t[0], 1), round(math.hypot(lf, ll), 3), round(legs_m, 3),
                       round(d, 3)])
        flagged.append(d > max(FLAG_M, FLAG_FRACTION * legs_m))
    stretches = _stretches(rows, diffs, flagged, lio, scale, recording.epoch_ns)
    stretches += _drift(lio, legs, scale, start, end + WINDOW_S, recording.epoch_ns, stretches)
    stretches.sort(key=lambda s: s["start_s"])
    check = Check(available=True, why="checked against {:,} leg poses".format(len(legs)),
                  source=source, scale=round(scale, 3), scale_fitted=fitted, windows=len(rows),
                  median_m=round(_median(diffs), 3), p99_m=round(_pct(diffs, 99), 3),
                  max_m=round(max(diffs), 3), stretches=stretches,
                  flagged_s=round(sum(s["seconds"] for s in stretches), 1), series=series,
                  clock_offset_s=recording.clock_offset_s, levelled=recording.levelled,
                  path_t0=round(lio.t[0], 3))
    return check


def _stretches(rows, diffs, flagged, lio: Path2D, scale: float, epoch_ns: int) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    idx = [i for i, f in enumerate(flagged) if f]
    groups: List[List[int]] = []
    for i in idx:
        if groups and rows[i][0] - rows[groups[-1][-1]][0] <= MERGE_GAP_S:
            groups[-1].append(i)
        else:
            groups.append([i])
    for g in groups:
        a, b = rows[g[0]][0], rows[g[-1]][0] + WINDOW_S
        x, y = lio.raw_at(a)
        x1, y1 = lio.raw_at(b)
        legs_m = sum(math.hypot(rows[i][3], rows[i][4]) for i in range(g[0], g[-1] + 1)) / (
            WINDOW_S / STEP_S) / scale
        lio_m = sum(math.hypot(rows[i][1], rows[i][2]) for i in range(g[0], g[-1] + 1)) / (
            WINDOW_S / STEP_S)
        wall = (epoch_ns / 1e9) + a
        out.append({
            "kind": "slip", "start_s": round(a - lio.t[0], 1), "end_s": round(b - lio.t[0], 1),
            "seconds": round(b - a, 1),
            "clock": time.strftime("%H:%M:%S", time.localtime(wall)),
            "at": [round(x, 2), round(y, 2)], "to": [round(x1, 2), round(y1, 2)],
            "max_m": round(max(diffs[i] for i in g), 2),
            "lio_m": round(lio_m, 1), "legs_m": round(legs_m, 1),
        })
    return out


def _drift(lio: Path2D, legs: Path2D, scale: float, start: float, end: float, epoch_ns: int,
           slips: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Long windows whose straight-line distances disagree; windows that
    overlap a slip are left to the slip."""
    slip_spans = [(s["start_s"] + lio.t[0], s["end_s"] + lio.t[0]) for s in slips]
    flagged = []
    t = start
    while t + DRIFT_WINDOW_S <= end:
        b = t + DRIFT_WINDOW_S
        if not any(a < b and t < z for a, z in slip_spans):
            dl = lio.distance(t, b)
            dg = legs.distance(t, b) / scale
            if abs(dl - dg) > max(DRIFT_M, DRIFT_FRACTION * dg):
                flagged.append((t, b, dl, dg))
        t += DRIFT_STEP_S
    out: List[Dict[str, Any]] = []
    groups: List[List[tuple]] = []
    for w in flagged:
        if groups and w[0] <= groups[-1][-1][1]:
            groups[-1].append(w)
        else:
            groups.append([w])
    for g in groups:
        a, b = g[0][0], g[-1][1]
        worst = max(g, key=lambda w: abs(w[2] - w[3]))
        x, y = lio.raw_at(a)
        x1, y1 = lio.raw_at(b)
        out.append({
            "kind": "drift", "start_s": round(a - lio.t[0], 1), "end_s": round(b - lio.t[0], 1),
            "seconds": round(b - a, 1),
            "clock": time.strftime("%H:%M:%S", time.localtime(epoch_ns / 1e9 + a)),
            "at": [round(x, 2), round(y, 2)], "to": [round(x1, 2), round(y1, 2)],
            "max_m": round(abs(worst[2] - worst[3]), 2),
            "lio_m": round(worst[2], 1), "legs_m": round(worst[3], 1),
            "percent": round(100.0 * (worst[2] - worst[3]) / worst[3], 1) if worst[3] > 0 else None,
        })
    return out


# --------------------------------------------------------------------------
# words and files
# --------------------------------------------------------------------------

def _mmss(seconds: float) -> str:
    seconds = max(0, int(round(seconds)))
    return "{}:{:02d}".format(seconds // 60, seconds % 60)


def describe(check: Check, what: str = "the map's path") -> Optional[str]:
    """The operator's warning, or None when there is nothing to say."""
    if not check.available or not check.stretches:
        return None
    parts = []
    slips = [s for s in check.stretches if s.get("kind", "slip") == "slip"]
    drifts = [s for s in check.stretches if s.get("kind") == "drift"]
    if slips:
        worst = max(slips, key=lambda s: s["max_m"])
        if len(slips) == 1:
            head = "for {:.0f} s from {} into the survey ({})".format(
                worst["seconds"], _mmss(worst["start_s"]), worst["clock"])
        else:
            head = "in {} places (the worst {:.0f} s from {} into the survey, {})".format(
                len(slips), worst["seconds"], _mmss(worst["start_s"]), worst["clock"])
        parts.append("{} and the robot's legs disagree by up to {:.1f} m {}: the lidar odometry "
                     "slipped there, so that part of the map may be shifted or doubled".format(
                         what[0].upper() + what[1:], worst["max_m"], head))
    if drifts:
        worst = max(drifts, key=lambda s: s["max_m"])
        longer = (worst["lio_m"] or 0) > (worst["legs_m"] or 0)
        parts.append("{} {} {:.0f} s from {} into the survey ({}), {} measured {:.1f} m {} than "
                     "the legs walked ({:+.0f} %): a long corridor there may be {} in the map".format(
                         "In {} places, the worst".format(len(drifts)) if len(drifts) > 1 else "Over",
                         "over" if len(drifts) > 1 else "",
                         worst["seconds"], _mmss(worst["start_s"]), worst["clock"], what,
                         worst["max_m"], "longer" if longer else "shorter", worst["percent"] or 0,
                         "stretched" if longer else "shortened").replace("  ", " "))
    return ". ".join(parts) + ". Check the map there before you activate it"


def find_break(poses: Sequence[tuple], check: Optional[Check] = None) -> Optional[Dict[str, Any]]:
    """Where FAST-LIO2's path ran away, or None.

    WHY. A slip (above) leaves part of the map shifted; a break loses
    everything after it. On 2026-12-15 (COEX, a 60 min survey) the path left
    the building 49:30 in and was 600 km away at the end: FAST-LIO2 does not
    come back from that, live or replayed, and every scan after it is drawn
    kilometres from the building. Nothing stopped for it: the rebuild replayed
    the whole hour twice, and the cloud refused the result for its "floor".

    WHAT. The first time the path moves faster than BREAK_SPEED_MPS for
    BREAK_MIN_S in a row (1 s steps, straight-line, in 3-D so a path leaving
    through the floor counts). When `check` (the same path against the legs)
    has a slip running into that moment, the break began where the slip did;
    without the legs it is put BREAK_NO_LEGS_MARGIN_S earlier. Times are
    seconds since the path's first pose:

      at_s       when it began          at        the same, as m:ss
      cut_s      at_s - BREAK_MARGIN_S: a map of the recording up to here is sound
      speed_mps  the fastest second of the run that gave it away
      of_s       the path's length
    None too when cut_s would leave under BREAK_MIN_KEEP_S: there is no map to save.
    """
    rows = sorted(poses, key=lambda p: p[0])
    if len(rows) < 2:
        return None
    t0 = rows[0][0]
    times = [(r[0] - t0) / 1e9 for r in rows]
    end = times[-1]
    # One position a second (the pose at or after each whole second).
    marks: List[Tuple[float, Tuple[float, float, float]]] = []
    i, second = 0, 0.0
    while second <= end:
        while times[i] < second:
            i += 1
        marks.append((times[i], rows[i][1]))
        second += 1.0
    run_start: Optional[int] = None
    fastest = 0.0
    found: Optional[Tuple[float, float]] = None
    for k in range(1, len(marks)):
        dt = marks[k][0] - marks[k - 1][0]
        speed = math.dist(marks[k][1], marks[k - 1][1]) / dt if dt > 0 else 0.0
        if not speed > BREAK_SPEED_MPS and math.isfinite(speed):
            run_start, fastest = None, 0.0
            continue
        if run_start is None:
            run_start = k - 1
        fastest = max(fastest, speed) if math.isfinite(speed) else float("inf")
        if marks[k][0] - marks[run_start][0] >= BREAK_MIN_S:
            found = (marks[run_start][0], fastest)
            break
    if found is None:
        return None
    began, fastest = found
    at = began - BREAK_NO_LEGS_MARGIN_S
    if check is not None and check.available:
        slips = [s for s in check.stretches if s.get("kind", "slip") == "slip"
                 and s["start_s"] <= began + WINDOW_S and s["end_s"] >= began - MERGE_GAP_S]
        if slips:
            at = min(began, min(float(s["start_s"]) for s in slips))
        else:
            at = began - WINDOW_S
    at = max(at, 0.0)
    cut = at - BREAK_MARGIN_S
    if cut < BREAK_MIN_KEEP_S:
        return None
    return {"at_s": round(at, 1), "at": _mmss(at), "cut_s": round(cut, 1),
            "speed_mps": round(min(fastest, 1e9), 1), "of_s": round(end, 1)}


def describe_break(found: Dict[str, Any], kept: bool) -> str:
    """The operator's words for a break. `kept`: a map of the part before it was made."""
    lost_min = max((float(found["of_s"]) - float(found["cut_s"])) / 60.0, 0.0)
    if kept:
        return ("The lidar tracking broke {} into the survey and did not recover, so the map "
                "holds only the first {} of it: the last {:.0f} min of walking are not in the "
                "map. Survey the rest again as its own survey".format(
                    found["at"], _mmss(found["cut_s"]), lost_min))
    return ("the lidar tracking broke {} into the survey and did not recover (the path left at "
            "{:.0f} m/s), so what was mapped after that is not where it is drawn and no map can "
            "be made from the whole recording".format(found["at"], found["speed_mps"]))


def save(path: Path, check: Check) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(check.to_json(), indent=1) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def load(path: Path) -> Optional[Dict[str, Any]]:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def check_files(bag_file: Path, odometry_file: Optional[Path] = None, source: str = "") -> Check:
    """The whole check for one path: the bag's live /Odometry, or
    `odometry_file`'s (a rebuild). Reads the bag once."""
    recording = read_recording(bag_file)
    poses = recording.live if odometry_file is None else read_odometry(odometry_file)
    return compare(poses, recording, source or ("live" if odometry_file is None else "rebuild"))
