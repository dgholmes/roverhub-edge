#!/usr/bin/env python3
"""Measure how long E-Stop takes to physically stop the robot (M1.3).

Runs ON the edge device, beside the live bridge. It sends NOTHING to the robot:
the operator presses E-Stop in the console (or on the handheld remote) while it
records. Guide: docs/guides/22-estop-stop-time.md.

    cd ~/roverhub/roverhub-edge
    source scripts/setup_dds_env.sh
    robot_bridge/.venv/bin/python scripts/estop_stop_time.py record --label walk-slow
    robot_bridge/.venv/bin/python scripts/estop_stop_time.py summary
    robot_bridge/.venv/bin/python scripts/estop_stop_time.py analyse ~/estop-trials/2026-12-11/trial-3.json

ONE CLOCK. Everything is on the device's CLOCK_MONOTONIC: this script stamps
every rt/lower/state sample (and every /foot_odom/data sample, in a ROS child
process) with time.monotonic(), and the bridge logs each step of an E-Stop with
time.monotonic() too (robot_bridge/estop_marks.py). CLOCK_MONOTONIC is one
clock for every process on a Linux host and is never stepped; the system clock
is (NTP, clock_setter.py), and journald's own timestamp is when journald read
the line. A bridge older than the marks still works: the trigger then falls
back to journald's __MONOTONIC_TIMESTAMP of "command received: ESTOP", which is
the same clock but a few ms late.

What is measured, per trial:
  t_recv   bridge received the ESTOP          (mark `received`)
  t_sdk    `emergency` sent to the robot      (mark `sdk_emergency_sent`)
  t_off    the leg motors changed mode        (rt/lower/state: de-energised)
  t_still  every leg joint and the IMU still  (rt/lower/state, held HOLD_S)
  stop time = t_still - t_recv, with the parts, and the distance travelled
  after t_recv when /foot_odom/data is available.

SDK IMPORT BOUNDARY. This imports dds_middleware_python directly, read-only,
exactly as scripts/probe_lower_state.py does and for the same reason: it is a
measurement tool that runs beside the bridge, not part of it, and going through
dobot_adapter would mean constructing a second robot client. It subscribes
only; it never publishes. The import is lazy (inside `record`), so the
analysis, the summary and the tests need no SDK.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import statistics
import subprocess
import sys
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, field
from datetime import date
from pathlib import Path
from typing import Iterable, Optional, Sequence

# --------------------------------------------------------------------------
# What rt/lower/state carries, and when the robot counts as still.
# --------------------------------------------------------------------------

# 16 motors, 4 per leg (abad, hip, knee, placeholder) -- leg_config_detector.py.
# The placeholders (3, 7, 11, 15) read mode 2 ("offline") with dq = +-80 and
# tau = +-150 on a quad (read on rover-jetson 2026-12-10): garbage that would
# make the robot look permanently in motion, so only the 12 leg joints count.
LEG_MOTOR_INDICES = (0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14)

# A joint is still below this |dq|. Measured on rover-jetson 2026-12-10, robot
# at rest: leg |dq| read 0.02-0.14 rad/s, quantised in ~0.039 rad/s steps. A
# walking or trotting leg swings at several rad/s, a collapsing one faster, so
# 0.25 sits clear of the noise floor and far below any real motion.
JOINT_STILL_RAD_S = 0.25

# The body is still below this gyro norm. At rest the gyro read ~0.003 rad/s
# (2026-12-10). 0.05 rad/s is ~3 deg/s: well above noise, well below a body
# that is still rocking or toppling.
GYRO_STILL_RAD_S = 0.05

# The body is still when its accelerometer vector stays within this of its
# resting vector -- per axis, not the norm: a body sliding or rocking
# sideways barely changes |a| (1.5 m/s^2 sideways on 9.8 moves the norm by
# 0.1). The resting vector is taken from the end of the record (ACCEL_REF_S),
# not assumed to be (0, 0, 9.81), because IMU bias and a robot lying at an
# angle both move it. 0.5 m/s^2 is ~3 deg of tilt or a slight shove.
ACCEL_STILL_M_S2 = 0.5
ACCEL_REF_S = 1.0

# Each per-sample motion figure is median-filtered over this window first. The
# encoders' quantisation produces single-sample spikes; a 20 ms median (~20
# samples at the ~990 Hz measured 2026-12-10) removes them without hiding any
# motion a person would call movement.
MEDIAN_WINDOW_S = 0.02

# "Still" must hold this long, and t_still is the START of that hold. A robot
# de-energised mid-stride collapses, and a collapse can pause for a moment
# between the body landing and a leg sliding out; 0.5 s outlasts that pause
# without adding to the answer (the hold is not counted in the stop time).
HOLD_S = 0.5

# Body speed (from /foot_odom/data) below this counts as stopped: half a
# typical slow walk's speed is 0.15; 0.05 m/s is a crawl the eye cannot see.
BODY_STILL_M_S = 0.05

# The robot counts as moving at the trigger if any leg joint exceeded the still
# threshold in this window before it. Otherwise the trial measured nothing.
PRE_MOTION_WINDOW_S = 0.5

# The claim this measures against (PRD, docs/06-wbs-timeline.md M1.3).
TARGET_STOP_S = 1.0

MOTION_CLASSES = {
    "standing": "standing still (balance_stand), no stick input",
    "trot-in-place": "walking / trotting on the spot, zero translation",
    "turn-in-place": "turning on the spot",
    "walk-slow": "walking forward ~0.3 m/s",
    "walk-fast": "walking forward at the gait's maximum",
    "mission-nav": "a mission leg / tap-to-walk nav goal",
    "flying-trot": "flying_trot gait, if used",
    "other": "anything else -- say what in --note",
}

# The bridge's marks (robot_bridge/estop_marks.ESTOP_MARK_FORMAT). A test
# formats a line with that module and parses it with this.
MARK_RE = re.compile(r"estop timing: (\w+) mono=([0-9]+\.[0-9]+) id=(\S+)")
# A bridge without the marks: journald's monotonic stamp of this line.
RECEIVED_RE = re.compile(r"command received: ESTOP \(([^)]+)\)")

DEFAULT_OUT = Path.home() / "estop-trials"
ODOM_TOPIC = "/foot_odom/data"


# --------------------------------------------------------------------------
# Data
# --------------------------------------------------------------------------


@dataclass
class Sample:
    """One rt/lower/state sample. t is CLOCK_MONOTONIC seconds."""

    t: float
    dq: tuple            # 12 leg joints, rad/s, LEG_MOTOR_INDICES order
    gyro: tuple          # rad/s
    acc: tuple           # m/s^2
    modes: tuple         # 12 leg joints' motor mode
    q: tuple = ()        # 12 leg joints, rad (for the record; not analysed)
    tau: tuple = ()      # 12 leg joints, Nm (for the record; not analysed)


@dataclass
class OdomSample:
    t: float
    x: float
    y: float
    vx: float
    vy: float


@dataclass
class TrialResult:
    t_trigger: Optional[float]
    trigger_source: str
    t_sdk: Optional[float] = None
    t_motors_off: Optional[float] = None
    t_still: Optional[float] = None
    t_body_stopped: Optional[float] = None
    stop_s: Optional[float] = None
    recv_to_sdk_s: Optional[float] = None
    sdk_to_motors_off_s: Optional[float] = None
    motors_off_to_still_s: Optional[float] = None
    body_stop_s: Optional[float] = None
    distance_m: Optional[float] = None
    path_m: Optional[float] = None
    moving_at_trigger: bool = False
    peak_joint_dq_pre: Optional[float] = None
    sample_rate_hz: Optional[float] = None
    verdict: str = "no-result"
    notes: list = field(default_factory=list)


# --------------------------------------------------------------------------
# Analysis -- pure, unit-tested (robot_bridge/tests/test_estop_stop_time.py)
# --------------------------------------------------------------------------


def _median_filter(times: Sequence[float], values: Sequence[float], window_s: float) -> list:
    """Centred running median over `window_s` of time (rates are irregular)."""
    out = []
    n = len(values)
    lo = hi = 0
    half = window_s / 2
    for i in range(n):
        t = times[i]
        while times[lo] < t - half:
            lo += 1
        while hi + 1 < n and times[hi + 1] <= t + half:
            hi += 1
        out.append(statistics.median(values[lo:hi + 1]))
    return out


def joint_motion(s: Sample) -> float:
    return max(abs(v) for v in s.dq) if s.dq else 0.0


def gyro_norm(s: Sample) -> float:
    return math.sqrt(sum(v * v for v in s.gyro))


def still_flags(samples: Sequence[Sample]) -> list:
    """Per sample: are the legs AND the body still (after median filtering)?"""
    if not samples:
        return []
    times = [s.t for s in samples]
    dq = _median_filter(times, [joint_motion(s) for s in samples], MEDIAN_WINDOW_S)
    gy = _median_filter(times, [gyro_norm(s) for s in samples], MEDIAN_WINDOW_S)
    axes = [_median_filter(times, [s.acc[k] for s in samples], MEDIAN_WINDOW_S) for k in range(3)]
    t_end = times[-1]
    ref = [statistics.median([v for t, v in zip(times, axis, strict=True) if t >= t_end - ACCEL_REF_S]) for axis in axes]
    acc_dev = [math.sqrt(sum((axes[k][i] - ref[k]) ** 2 for k in range(3))) for i in range(len(samples))]
    return [
        d < JOINT_STILL_RAD_S and g < GYRO_STILL_RAD_S and a < ACCEL_STILL_M_S2
        for d, g, a in zip(dq, gy, acc_dev, strict=True)
    ]


def find_still(times: Sequence[float], flags: Sequence[bool], after: float,
               hold_s: float = HOLD_S) -> Optional[float]:
    """Start of the first run of True, at or after `after`, lasting `hold_s`."""
    run_start = None
    for t, ok in zip(times, flags, strict=True):
        if t < after:
            continue
        if ok:
            if run_start is None:
                run_start = t
            if t - run_start >= hold_s:
                return run_start
        else:
            run_start = None
    return None


def find_mode_change(samples: Sequence[Sample], after: float) -> Optional[float]:
    """First sample at/after `after` whose leg motor modes differ from the last
    sample before it: the robot de-energising its legs (`passive`). Which mode
    values mean what is not documented; a change is what is reported."""
    before = None
    for s in samples:
        if s.t < after:
            before = s.modes
            continue
        if before is None:
            before = s.modes
            continue
        if s.modes != before:
            return s.t
    return None


def find_first_mode_change(samples: Sequence[Sample]) -> Optional[float]:
    """The remote's E-Stop never reaches the bridge, so for it the trigger is
    the robot's own de-energising: the first mode change in the record."""
    if not samples:
        return None
    return find_mode_change(samples, samples[0].t)


def odom_at(odom: Sequence[OdomSample], t: float) -> Optional[OdomSample]:
    """The last odometry sample at or before t (None if there is none)."""
    best = None
    for o in odom:
        if o.t <= t:
            best = o
        else:
            break
    return best


def analyse(samples: Sequence[Sample], t_trigger: Optional[float], trigger_source: str,
            marks: Optional[dict] = None, odom: Optional[Sequence[OdomSample]] = None,
            expect_motion: bool = True) -> TrialResult:
    """One trial. `expect_motion` is False for the `standing` class, where the
    legs are not moving at the trigger and the stop time is how long the
    de-energised robot takes to settle."""
    marks = marks or {}
    r = TrialResult(t_trigger=t_trigger, trigger_source=trigger_source)
    if not samples:
        r.notes.append("no rt/lower/state samples were recorded")
        return r
    if t_trigger is None:
        r.notes.append("no trigger: neither an ESTOP mark nor a motor-mode change was seen")
        return r
    span = samples[-1].t - samples[0].t
    if span > 0:
        r.sample_rate_hz = round((len(samples) - 1) / span, 1)

    pre = [joint_motion(s) for s in samples if t_trigger - PRE_MOTION_WINDOW_S <= s.t < t_trigger]
    if pre:
        r.peak_joint_dq_pre = round(max(pre), 3)
        r.moving_at_trigger = max(pre) >= JOINT_STILL_RAD_S
    if expect_motion and not r.moving_at_trigger:
        r.notes.append("the legs were not moving at the trigger -- this trial measures nothing about stopping")

    r.t_sdk = marks.get("sdk_emergency_sent")
    if r.t_sdk is not None:
        r.recv_to_sdk_s = r.t_sdk - t_trigger
    elif trigger_source != "motor-mode":
        r.notes.append("no sdk_emergency_sent mark (bridge without estop_marks, or the link was down)")

    # De-energising: a change after the trigger (allow 50 ms before it for a
    # remote E-Stop, whose trigger IS that change).
    r.t_motors_off = find_mode_change(samples, t_trigger - (0.05 if trigger_source == "motor-mode" else 0.0))
    if r.t_motors_off is not None and r.t_sdk is not None:
        r.sdk_to_motors_off_s = r.t_motors_off - r.t_sdk

    times = [s.t for s in samples]
    r.t_still = find_still(times, still_flags(samples), t_trigger)
    if r.t_still is not None:
        r.stop_s = r.t_still - t_trigger
        if r.t_motors_off is not None:
            r.motors_off_to_still_s = r.t_still - r.t_motors_off
    else:
        r.notes.append(f"never still for {HOLD_S} s before the record ended -- record longer (--post-s)")

    if odom:
        start = odom_at(odom, t_trigger)
        end_t = r.t_still if r.t_still is not None else odom[-1].t
        end = odom_at(odom, end_t)
        if start is not None and end is not None:
            r.distance_m = math.hypot(end.x - start.x, end.y - start.y)
            path = 0.0
            prev = start
            for o in odom:
                if start.t < o.t <= end_t:
                    path += math.hypot(o.x - prev.x, o.y - prev.y)
                    prev = o
            r.path_m = path
        after = [o for o in odom if o.t >= t_trigger]
        o_times = [o.t for o in after]
        o_flags = [math.hypot(o.vx, o.vy) < BODY_STILL_M_S for o in after]
        r.t_body_stopped = find_still(o_times, o_flags, t_trigger, hold_s=HOLD_S)
        if r.t_body_stopped is not None:
            r.body_stop_s = r.t_body_stopped - t_trigger

    if r.stop_s is None:
        r.verdict = "FAIL-not-still"
    elif expect_motion and not r.moving_at_trigger:
        r.verdict = "void-not-moving"
    else:
        r.verdict = "PASS" if r.stop_s <= TARGET_STOP_S else "FAIL"
    for k in ("stop_s", "recv_to_sdk_s", "sdk_to_motors_off_s", "motors_off_to_still_s", "body_stop_s",
              "distance_m", "path_m"):
        v = getattr(r, k)
        if v is not None:
            setattr(r, k, round(v, 4))
    return r


def one_line(n: int, label: str, r: TrialResult) -> str:
    def ms(v):
        return "-" if v is None else f"{v * 1000:.0f} ms"

    def s(v):
        return "-" if v is None else f"{v:.2f} s"

    def m(v):
        return "-" if v is None else f"{v:.2f} m"

    return (f"trial {n} [{label}]: stop {s(r.stop_s)} ({r.trigger_source}; recv->sdk {ms(r.recv_to_sdk_s)}, "
            f"sdk->motors off {ms(r.sdk_to_motors_off_s)}, motors off->still {s(r.motors_off_to_still_s)}); "
            f"body stopped {s(r.body_stop_s)}, travelled {m(r.distance_m)}; "
            f"{r.sample_rate_hz or '-'} Hz; {r.verdict} (target <= {TARGET_STOP_S:.1f} s)"
            + (f" -- {'; '.join(r.notes)}" if r.notes else ""))


# --------------------------------------------------------------------------
# Log parsing (bridge marks out of journald JSON)
# --------------------------------------------------------------------------


def parse_journal_entry(line: str) -> Optional[tuple]:
    """A `journalctl -o json` line -> (message, journald monotonic seconds)."""
    try:
        entry = json.loads(line)
    except ValueError:
        return None
    msg = entry.get("MESSAGE")
    if isinstance(msg, list):  # journald sends non-UTF-8 messages as bytes
        msg = bytes(msg).decode("utf-8", "replace")
    if not isinstance(msg, str):
        return None
    mono = entry.get("__MONOTONIC_TIMESTAMP")
    return msg, (int(mono) / 1e6 if mono else None)


def marks_from_message(msg: str, journal_mono: Optional[float]) -> list:
    """[(mark name, mono, command id)] found in one log message."""
    found = [(m.group(1), float(m.group(2)), m.group(3)) for m in MARK_RE.finditer(msg)]
    if not found and journal_mono is not None:
        rec = RECEIVED_RE.search(msg)
        if rec:
            found.append(("journal_received", journal_mono, rec.group(1)))
    return found


# A bridge with estop_marks logs "command received: ESTOP" and then its
# `received` mark; wait this long for the mark before settling for journald's
# stamp (a bridge without the marks).
MARK_GRACE_S = 0.5


def pick_trigger(marks: Sequence[tuple], armed_at: float, now: float) -> Optional[tuple]:
    """(t_trigger, command id, source) from the marks seen so far, or None.
    The bridge's own `received` mark wins over journald's stamp of the line."""
    for name, mono, cid in marks:
        if name == "received" and mono >= armed_at - 1.0:
            return mono, cid, "bridge-mark"
    for name, mono, cid in marks:
        if name == "journal_received" and mono >= armed_at - 1.0 and now - mono >= MARK_GRACE_S:
            return mono, cid, "journal"
    return None


# --------------------------------------------------------------------------
# Files
# --------------------------------------------------------------------------

CSV_FIELDS = (["t_rel_s", "mono_s"] + [f"dq{i}" for i in LEG_MOTOR_INDICES]
              + ["gx", "gy", "gz", "ax", "ay", "az"] + [f"mode{i}" for i in LEG_MOTOR_INDICES]
              + [f"q{i}" for i in LEG_MOTOR_INDICES] + [f"tau{i}" for i in LEG_MOTOR_INDICES])


def write_trial(out_dir: Path, n: int, meta: dict, samples: Sequence[Sample],
                odom: Sequence[OdomSample], result: TrialResult) -> Path:
    out_dir.mkdir(parents=True, exist_ok=True)
    t0 = meta.get("t_trigger") or (samples[0].t if samples else 0.0)
    csv_path = out_dir / f"trial-{n}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_FIELDS)
        for s in samples:
            q = s.q or (None,) * 12
            tau = s.tau or (None,) * 12
            w.writerow([f"{s.t - t0:.6f}", f"{s.t:.6f}", *s.dq, *s.gyro, *s.acc, *s.modes, *q, *tau])
    doc = dict(meta)
    doc["lower_state_csv"] = csv_path.name
    doc["odom"] = [asdict(o) for o in odom]
    doc["result"] = asdict(result)
    doc["thresholds"] = {
        "JOINT_STILL_RAD_S": JOINT_STILL_RAD_S, "GYRO_STILL_RAD_S": GYRO_STILL_RAD_S,
        "ACCEL_STILL_M_S2": ACCEL_STILL_M_S2, "ACCEL_REF_S": ACCEL_REF_S,
        "MEDIAN_WINDOW_S": MEDIAN_WINDOW_S, "HOLD_S": HOLD_S, "BODY_STILL_M_S": BODY_STILL_M_S,
        "TARGET_STOP_S": TARGET_STOP_S,
    }
    json_path = out_dir / f"trial-{n}.json"
    json_path.write_text(json.dumps(doc, indent=2), encoding="utf-8")
    return json_path


def read_samples(csv_path: Path) -> list:
    out = []
    k = len(LEG_MOTOR_INDICES)

    def num(v):
        return None if v in ("", "None") else float(v)

    with csv_path.open(encoding="utf-8") as f:
        r = csv.reader(f)
        next(r)
        for row in r:
            vals = row[2:]
            dq = tuple(float(v) for v in vals[0:k])
            gyro = tuple(float(v) for v in vals[k:k + 3])
            acc = tuple(float(v) for v in vals[k + 3:k + 6])
            modes = tuple(int(float(v)) for v in vals[k + 6:2 * k + 6])
            q = tuple(num(v) for v in vals[2 * k + 6:3 * k + 6])
            tau = tuple(num(v) for v in vals[3 * k + 6:4 * k + 6])
            out.append(Sample(float(row[1]), dq, gyro, acc, modes, q, tau))
    return out


def reanalyse(json_path: Path) -> TrialResult:
    doc = json.loads(json_path.read_text(encoding="utf-8"))
    samples = read_samples(json_path.parent / doc["lower_state_csv"])
    odom = [OdomSample(**o) for o in doc.get("odom", [])]
    return analyse(samples, doc.get("t_trigger"), doc.get("trigger_source", "?"),
                   doc.get("marks", {}), odom, expect_motion=doc.get("label") != "standing")


def next_trial_number(out_dir: Path) -> int:
    nums = [int(m.group(1)) for p in out_dir.glob("trial-*.json")
            if (m := re.fullmatch(r"trial-(\d+)\.json", p.name))]
    return max(nums, default=0) + 1


# --------------------------------------------------------------------------
# Summary
# --------------------------------------------------------------------------


def summarise(docs: Iterable[dict]) -> str:
    """docs: trial JSON documents. A table per motion class."""
    by_class: dict = {}
    for d in docs:
        by_class.setdefault(d.get("label", "?"), []).append(d)
    order = list(MOTION_CLASSES) + sorted(k for k in by_class if k not in MOTION_CLASSES)

    def stats(vals):
        vals = [v for v in vals if v is not None]
        if not vals:
            return "-", "-", "-"
        return f"{min(vals):.2f}", f"{statistics.median(vals):.2f}", f"{max(vals):.2f}"

    head = (f"{'class':<14} {'n':>2} {'void':>4} {'stop min/med/max (s)':>22} "
            f"{'body stop med (s)':>17} {'dist med/max (m)':>17}  verdict")
    lines = [head, "-" * len(head)]
    worst = None
    for label in order:
        trials = by_class.get(label)
        if not trials:
            continue
        results = [t["result"] for t in trials]
        valid = [r for r in results if r.get("verdict") in ("PASS", "FAIL", "FAIL-not-still")]
        void = len(results) - len(valid)
        stop = stats([r.get("stop_s") for r in valid])
        body = stats([r.get("body_stop_s") for r in valid])
        dist = stats([r.get("distance_m") for r in valid])
        if not valid:
            verdict = "no valid trial"
        elif any(r.get("verdict") != "PASS" for r in valid):
            verdict = "FAIL"
        else:
            verdict = "PASS"
        for r in valid:
            if r.get("stop_s") is not None and (worst is None or r["stop_s"] > worst[0]):
                worst = (r["stop_s"], label)
        lines.append(f"{label:<14} {len(results):>2} {void:>4} {'/'.join(stop):>22} {body[1]:>17} "
                     f"{dist[1] + '/' + dist[2]:>17}  {verdict}")
    if worst:
        lines.append("")
        lines.append(f"worst stop: {worst[0]:.2f} s ({worst[1]}); target <= {TARGET_STOP_S:.1f} s")
    missing = [k for k in MOTION_CLASSES if k not in by_class and k not in ("other", "flying-trot")]
    if missing:
        lines.append(f"classes with no trial yet: {', '.join(missing)}")
    return "\n".join(lines)


# --------------------------------------------------------------------------
# Recording (device only)
# --------------------------------------------------------------------------

SDK_CONFIG_PATH = (Path(__file__).resolve().parent.parent
                   / "vendor/dobot_quad_sdk/low_level/python/config/dds_config.yaml")
# Matches dobot_adapter.LATEST_ONLY_READER_QOS and probe_lower_state.READER_QOS.
READER_QOS = {"reliability": "best_effort", "history_kind": "keep_last",
              "history_depth": 1, "durability": "volatile"}


class LogFollower:
    """Follows the bridge's log for E-Stop marks on a thread."""

    def __init__(self, unit: str, log_file: Optional[str]):
        if log_file:
            cmd = ["tail", "-n", "0", "-F", log_file]
            self._json = False
        else:
            cmd = ["journalctl", "-u", unit, "-f", "-n", "0", "-o", "json", "--no-pager"]
            self._json = True
        self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      text=True, bufsize=1)
        self.marks: list = []   # (name, mono, id)
        self._lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        assert self._proc.stdout is not None
        for line in self._proc.stdout:
            if self._json:
                parsed = parse_journal_entry(line)
                if parsed is None:
                    continue
                msg, jmono = parsed
            else:
                msg, jmono = line, None
            found = marks_from_message(msg, jmono)
            if found:
                with self._lock:
                    self.marks.extend(found)

    def snapshot(self) -> list:
        with self._lock:
            return list(self.marks)

    def close(self) -> None:
        self._proc.terminate()


class OdomChild:
    """/foot_odom/data in a ROS 2 child (scripts/ros2_python.sh), so rclpy's
    CycloneDDS never shares a process with dds_middleware_python's (the reason
    ros2_python.sh exists). Optional: absent ROS means no distance, nothing else."""

    def __init__(self) -> None:
        wrapper = Path(__file__).resolve().parent / "ros2_python.sh"
        self.samples: deque = deque(maxlen=200_000)
        self.error: Optional[str] = None
        try:
            self._proc = subprocess.Popen([str(wrapper), str(Path(__file__).resolve()), "odom-child"],
                                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                          text=True, bufsize=1)
        except OSError as exc:
            self._proc = None
            self.error = str(exc)
            return
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        assert self._proc is not None and self._proc.stdout is not None
        for line in self._proc.stdout:
            try:
                self.samples.append(OdomSample(*(float(v) for v in line.split())))
            except (TypeError, ValueError):
                continue

    def close(self) -> None:
        if self._proc is not None:
            self._proc.terminate()


def odom_child() -> int:
    """Runs under ROS 2 Python: prints `mono x y vx vy` per /foot_odom/data."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = Node("estop_stop_time_odom")
    # BEST_EFFORT: the robot writes this topic BEST_EFFORT, and a RELIABLE
    # reader silently receives nothing (probe_planner_vel.py, 2026-11-09).
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=50)

    def on_odom(msg) -> None:
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        print(f"{time.monotonic():.6f} {p.x:.5f} {p.y:.5f} {v.x:.4f} {v.y:.4f}", flush=True)

    node.create_subscription(Odometry, ODOM_TOPIC, on_odom, qos)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    return 0


def _sample_from_state(state, t: float) -> Sample:
    m = state.motor_state()
    imu = state.imu_state()
    legs = [m[i] for i in LEG_MOTOR_INDICES]
    return Sample(
        t=t,
        dq=tuple(x.dq() for x in legs),
        gyro=tuple(imu.gyroscope()),
        acc=tuple(imu.accelerometer()),
        modes=tuple(x.mode() for x in legs),
        q=tuple(x.q() for x in legs),
        tau=tuple(x.tau_est() for x in legs),
    )


def record(args) -> int:
    if not os.environ.get("CYCLONEDDS_URI"):
        print("ERROR: CYCLONEDDS_URI is unset -- `source scripts/setup_dds_env.sh` first "
              "(it is not read from robot_bridge/.env).", file=sys.stderr)
        return 2
    if not SDK_CONFIG_PATH.exists():
        print(f"ERROR: vendored DDS config missing at {SDK_CONFIG_PATH}", file=sys.stderr)
        return 2
    try:
        import dds_middleware_python as dds
    except ImportError as exc:
        print(f"ERROR: dds_middleware_python is not installed here ({exc}).", file=sys.stderr)
        return 2

    out_dir = Path(args.out).expanduser() / date.today().isoformat()
    ring: deque = deque(maxlen=int((args.pre_s + args.post_s + 5) * 1500))
    ring_lock = threading.Lock()
    errors = {"n": 0}
    stopping = threading.Event()

    def on_state(state) -> None:
        if stopping.is_set():
            return
        t = time.monotonic()
        try:
            sample = _sample_from_state(state, t)
        except Exception:  # noqa: BLE001 -- a bad sample must not kill the reader
            errors["n"] += 1
            return
        with ring_lock:
            ring.append(sample)

    def ring_copy() -> list:
        with ring_lock:
            return list(ring)

    middleware = dds.PyDDSMiddleware(str(SDK_CONFIG_PATH))
    middleware.subscribeLowerState("rt/lower/state", on_state, READER_QOS)
    try:
        return _record_armed(args, out_dir, ring_copy, errors)
    finally:
        stopping.set()
        time.sleep(0.05)  # let a callback already running finish


def _record_armed(args, out_dir: Path, ring_copy, errors: dict) -> int:
    """`record` once subscribed: wait for the trigger, record, analyse, save."""
    time.sleep(1.5)
    first = ring_copy()
    if not first:
        print("ERROR: no rt/lower/state samples in 1.5 s. Run scripts/probe_lower_state.py "
              "(and check_device_sdk_runtime.sh) before trusting anything here.", file=sys.stderr)
        return 1
    rate = len(first) / 1.5
    log = None if args.trigger == "motor-mode" else LogFollower(args.unit, args.log_file)
    odom = OdomChild() if args.odom else None
    if args.trigger == "motor-mode":
        how = "press E-Stop on the HANDHELD REMOTE (trigger = the leg motors changing mode)"
    else:
        how = "press E-Stop in the CONSOLE (trigger = the bridge's ESTOP log line)"
    print(f"ARMED [{args.label}] -- rt/lower/state at ~{rate:.0f} Hz. Start the motion, then {how}. "
          f"Ctrl-C to abandon. (timeout {args.timeout_s:.0f} s)", flush=True)

    t_trigger = None
    source = args.trigger
    trigger_id = None
    armed_at = time.monotonic()
    baseline_modes = ring_copy()[-1].modes
    try:
        while time.monotonic() - armed_at < args.timeout_s:
            time.sleep(0.02)
            if log is not None:
                found = pick_trigger(log.snapshot(), armed_at, time.monotonic())
                if found is not None:
                    t_trigger, trigger_id, source = found
            else:
                recent = ring_copy()
                if recent and recent[-1].modes != baseline_modes:
                    t_trigger = find_first_mode_change([s for s in recent if s.t >= armed_at])
            if t_trigger is not None:
                break
    except KeyboardInterrupt:
        print("abandoned; nothing written")
        for closing in (log, odom):
            if closing is not None:
                closing.close()
        return 130
    if t_trigger is None:
        waited = time.monotonic() - armed_at
        got = sum(1 for s in ring_copy() if s.t >= armed_at)
        odom_n = sum(1 for o in list(odom.samples) if o.t >= armed_at) if odom is not None else 0
        print(f"timed out with no E-Stop seen; nothing written "
              f"({got / waited:.0f} Hz rt/lower/state, {odom_n} {ODOM_TOPIC} samples while armed)")
        for closing in (log, odom):
            if closing is not None:
                closing.close()
        return 1
    print(f"E-Stop seen ({source}); recording {args.post_s:.0f} s more -- keep clear, do not touch the robot",
          flush=True)
    time.sleep(args.post_s)

    samples = [s for s in ring_copy() if t_trigger - args.pre_s <= s.t <= t_trigger + args.post_s]
    marks = {}
    if log is not None:
        # A bridge mark is preferred over journald's stamp of the same moment.
        all_marks = log.snapshot()
        log.close()
        for name, mono, cid in all_marks:
            if mono >= t_trigger - 0.5 and name not in marks and cid in (trigger_id, "-"):
                marks[name] = mono
    odom_samples = []
    if odom is not None:
        odom_samples = [o for o in list(odom.samples) if t_trigger - args.pre_s <= o.t <= t_trigger + args.post_s]
        odom.close()
    result = analyse(samples, t_trigger, source, marks, odom_samples,
                     expect_motion=args.label != "standing")
    if errors["n"]:
        result.notes.append(f"{errors['n']} samples failed to decode")
    if odom is not None and not odom_samples:
        result.notes.append(f"no {ODOM_TOPIC} samples (ROS 2 not running/reachable?)")
    n = next_trial_number(out_dir)
    meta = {
        "trial": n, "label": args.label, "note": args.note, "robot": args.robot,
        "t_trigger": t_trigger, "trigger_source": source, "command_id": trigger_id,
        "marks": marks, "pre_s": args.pre_s, "post_s": args.post_s,
        "recorded_at_epoch": time.time(), "clock": "CLOCK_MONOTONIC (time.monotonic) on this device",
    }
    path = write_trial(out_dir, n, meta, samples, odom_samples, result)
    print(one_line(n, args.label, result))
    print(f"saved {path} (+ {path.with_suffix('.csv').name})")
    return 0


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------


def main(argv: Optional[list] = None) -> int:
    ap = argparse.ArgumentParser(description="Measure E-Stop stop time. Sends nothing to the robot.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    rec = sub.add_parser("record", help="arm, wait for an E-Stop, record, analyse, save")
    rec.add_argument("--label", required=True, choices=sorted(MOTION_CLASSES),
                     help="motion class: " + "; ".join(f"{k} = {v}" for k, v in MOTION_CLASSES.items()))
    rec.add_argument("--note", default="", help="free text kept with the trial (speed, floor, gait ...)")
    rec.add_argument("--robot", default=os.environ.get("ROBOT_ID", ""), help="robot id, for the record")
    rec.add_argument("--pre-s", type=float, default=5.0, help="seconds kept before the trigger (5)")
    rec.add_argument("--post-s", type=float, default=8.0, help="seconds recorded after it (8)")
    rec.add_argument("--timeout-s", type=float, default=600.0, help="give up if no E-Stop by then (600)")
    rec.add_argument("--trigger", choices=("bridge", "motor-mode"), default="bridge",
                     help="bridge: the console's ESTOP in the bridge log (default); "
                          "motor-mode: the handheld remote's E-Stop, seen as the legs de-energising")
    rec.add_argument("--unit", default="roverhub-bridge", help="systemd unit to follow (roverhub-bridge)")
    rec.add_argument("--log-file", default=None, help="follow this log file instead of the journal")
    rec.add_argument("--no-odom", dest="odom", action="store_false",
                     help="skip /foot_odom/data (no ROS 2 on this device)")
    rec.add_argument("--out", default=str(DEFAULT_OUT), help="trial directory root (~/estop-trials)")

    an = sub.add_parser("analyse", help="re-run the analysis on a saved trial")
    an.add_argument("trial_json", nargs="+")

    sm = sub.add_parser("summary", help="table per motion class")
    sm.add_argument("dirs", nargs="*", help="trial directories (default: every day under ~/estop-trials)")

    sub.add_parser("odom-child", help=argparse.SUPPRESS)

    args = ap.parse_args(argv)
    if args.cmd == "record":
        # The DDS middleware has no unsubscribe, and interpreter shutdown with
        # its callback thread still delivering segfaults (seen on rover-jetson
        # 2026-12-10, after the files were written). The trial is on disk by
        # now: leave without finalising.
        rc = record(args)
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(rc)
    if args.cmd == "analyse":
        for p in args.trial_json:
            path = Path(p).expanduser()
            doc = json.loads(path.read_text(encoding="utf-8"))
            print(one_line(doc.get("trial", 0), doc.get("label", "?"), reanalyse(path)))
        return 0
    if args.cmd == "summary":
        dirs = [Path(d).expanduser() for d in args.dirs] or sorted(p for p in DEFAULT_OUT.glob("*") if p.is_dir())
        docs = [json.loads(p.read_text(encoding="utf-8")) for d in dirs for p in sorted(d.glob("trial-*.json"))]
        if not docs:
            print("no trials found")
            return 1
        print(summarise(docs))
        return 0
    if args.cmd == "odom-child":
        return odom_child()
    return 2


if __name__ == "__main__":
    sys.exit(main())
