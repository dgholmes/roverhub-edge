"""survey_health.py: is the map going bad while the robot still walks.

Synthetic walks, as the child sees them: FAST-LIO2's /Odometry in a frame
pitched by the lidar mount (19.8 deg, rover-jetson's backpack) and levelled
with the true gravity; the legs' /foot_odom/data in their own level frame,
somewhere else and turned, reading LEG_SCALE short. Nothing here needs ROS.
"""
import json
import math

import pytest

import survey_health as sh
from shared.schemas.survey import SurveyHealth
from survey_pipeline import legs_check as lc

MOUNT_PITCH_DEG = 19.8
LIDAR_HZ = 10.0
LEGS_HZ = 20.0
HEIGHT = 0.45


def _rot_y(deg):
    a = math.radians(deg)
    return ((math.cos(a), 0.0, math.sin(a)), (0.0, 1.0, 0.0), (-math.sin(a), 0.0, math.cos(a)))


def _mul(m, v):
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


def _transpose(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def _quat_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def _quat_from_matrix(m):
    """Shepperd's method: stable at any angle (x y z w)."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return ((m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s, s / 4)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        return (s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        return ((m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
    return ((m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4, (m[1][0] - m[0][1]) / s)


def _yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _matmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


# The level rotation the child gets from the IMU at rest: raw FAST-LIO frame
# -> gravity-up. The raw frame is the levelled one pitched by the mount.
LEVEL = _rot_y(MOUNT_PITCH_DEG)
RAW_FROM_LEVEL = _transpose(LEVEL)


def lidar_pose(x, y, z, yaw):
    """A levelled (x, y, z, yaw) as FAST-LIO2 publishes it: in the raw frame."""
    p = _mul(RAW_FROM_LEVEL, (x, y, z))
    q = _quat_from_matrix(_matmul(RAW_FROM_LEVEL, _yaw_matrix(yaw)))
    return p, q


class Walk:
    """Feeds a monitor: `path(t) -> (x, y, z, yaw)` the robot's true pose;
    `lidar(t, true) -> (x, y, z, yaw)` what FAST-LIO2 says (default: the
    truth); legs in their own frame (offset, turned 0.7 rad, LEG_SCALE short)."""

    def __init__(self, monitor, path, lidar=None, legs=True, origin=1000.0, floor_tracker=None):
        self.m = monitor
        self.path = path
        # The live map's FloorTracker: the sensor's height above the floor it reports.
        self.floor_tracker = floor_tracker or (lambda t, true: HEIGHT)
        self.lidar = lidar or (lambda t, p: p)
        self.legs = legs
        self.origin = origin
        self.t = 0.0

    def run_to(self, end_s, report_every=1.0):
        dt = 1.0 / LEGS_HZ
        reports = []
        next_report = self.t + report_every
        step = 0
        while self.t < end_s:
            self.t = round(self.t + dt, 6)
            step += 1
            true = self.path(self.t)
            now = self.origin + self.t
            if self.legs:
                x, y, _z, yaw = true
                c, s = math.cos(0.7), math.sin(0.7)
                lx = (c * x - s * y) * lc.LEG_SCALE + 3.0
                ly = (s * x + c * y) * lc.LEG_SCALE - 2.0
                self.m.add_legs(now, (lx, ly, 0.1), _quat_yaw(yaw + 0.7))
            if step % int(LEGS_HZ / LIDAR_HZ) == 0:
                p, q = lidar_pose(*self.lidar(self.t, true))
                self.m.add_lidar(now, p, q, self.floor_tracker(self.t, true))
            if self.t >= next_report:
                next_report += report_every
                reports.append(self.m.report(now))
        return reports


def square_loop(side=10.0, speed=1.0, z=HEIGHT):
    """Round a square, again and again, at `speed`."""
    perimeter = 4 * side

    def path(t):
        d = (t * speed) % perimeter
        leg, along = int(d // side), d % side
        corners = [(0, 0), (side, 0), (side, side), (0, side)]
        heading = [0.0, math.pi / 2, math.pi, -math.pi / 2][leg]
        x0, y0 = corners[leg]
        return (x0 + along * math.cos(heading), y0 + along * math.sin(heading), z, heading)
    return path


def monitor():
    m = sh.SurveyHealthMonitor(origin=1000.0)
    m.set_level(LEVEL)
    return m


def _valid(report):
    json.dumps(report, allow_nan=False)
    return SurveyHealth.model_validate(report)


# ---- before anything is known ------------------------------------------------

def test_nothing_heard_is_unknown_not_ok():
    m = sh.SurveyHealthMonitor(origin=1000.0)
    h = _valid(m.report(1005.0))
    assert (h.level, h.reason) == ("unknown", "waiting")
    assert h.legs_checked is False and h.levelled is False


def test_a_clean_walk_is_ok():
    m = monitor()
    reports = Walk(m, square_loop()).run_to(180)
    h = _valid(reports[-1])
    assert (h.level, h.reason) == ("ok", None)
    assert h.levelled and h.legs_checked
    assert h.slips == 0 and h.broke_at_s is None
    assert abs(h.height_change_m) < 0.05
    assert h.height_drift_m is not None and abs(h.height_drift_m) < 0.05   # it went round: revisits
    assert h.speed_mps == pytest.approx(1.0, abs=0.15)


def test_raw_z_is_never_used_the_mount_pitch_is_levelled_away():
    # Walking 30 m straight in the raw frame pitched 19.8 deg is 10 m of raw z.
    m = monitor()
    Walk(m, lambda t: (t * 1.0, 0.0, HEIGHT, 0.0)).run_to(30)
    h = _valid(m.report(1030.0))
    assert h.level == "ok" and abs(h.height_change_m) < 0.05


def test_without_the_level_heights_are_not_judged():
    m = sh.SurveyHealthMonitor(origin=1000.0)     # no IMU level: the raw frame as it is
    Walk(m, lambda t: (t * 1.0, 0.0, HEIGHT, 0.0)).run_to(40)
    h = _valid(m.report(1040.0))
    assert h.levelled is False and h.height_change_m is None and h.height_drift_m is None
    assert h.level == "ok"


# ---- tracking broken ---------------------------------------------------------

def runaway_after(start_s, speed=40.0):
    def lidar(t, true):
        if t < start_s:
            return true
        x, y, z, yaw = true
        return (x + (t - start_s) * speed, y, z + (t - start_s) * 3.0, yaw)
    return lidar


def test_the_coex_break_is_broken_and_stays_broken():
    m = monitor()
    walk = Walk(m, square_loop(), lidar=runaway_after(120.0))
    walk.run_to(119)
    assert _valid(m.report(1119.0)).level == "ok"
    walk.run_to(140)
    h = _valid(m.report(1140.0))
    assert (h.level, h.reason) == ("broken", "tracking_broken")
    # The legs disagreed from the first runaway second: dated there, and the
    # map Stop & save makes keeps BREAK_MARGIN_S less.
    assert h.broke_at_s == pytest.approx(119.0, abs=1.5)
    assert h.kept_until_s == pytest.approx(h.broke_at_s - lc.BREAK_MARGIN_S, abs=0.01)
    assert m.broken
    # It never comes back, whatever FAST-LIO2 says next.
    Walk(m, square_loop(), origin=1140.0).run_to(10)
    m.add_lidar(1200.0, *lidar_pose(0, 0, HEIGHT, 0))
    assert _valid(m.report(1200.0)).level == "broken"


def test_a_path_that_goes_nan_is_broken_and_still_reportable():
    m = monitor()
    Walk(m, square_loop()).run_to(90)
    m.add_lidar(1090.5, (float("nan"), 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), HEIGHT)
    m.add_lidar(1090.6, (6.0e5, 1.0e5, 9.0e4), (0.0, 0.0, 0.0, 1.0), HEIGHT)
    h = _valid(m.report(1091.0))
    assert (h.level, h.reason) == ("broken", "tracking_broken")


def test_a_pose_too_big_to_level_is_broken_and_still_reportable():
    m = monitor()
    Walk(m, square_loop()).run_to(90)
    m.add_lidar(1090.5, (1.0e308, 1.0e308, 1.0e308), (0.0, 0.0, 0.0, 1.0), HEIGHT)
    _valid(m.report(1090.6))                  # one absurd pose: still a line the child can send
    for i in range(70):                       # and it stays out there
        m.add_lidar(1090.6 + i * 0.1, (1.0e308 - i * 1e300, 1.0e308, 1.0e308), (0.0, 0.0, 0.0, 1.0), HEIGHT)
    h = _valid(m.report(1098.0))
    assert h.level == "broken"


def test_a_break_in_the_first_seconds_keeps_nothing():
    m = monitor()
    Walk(m, square_loop(), lidar=runaway_after(15.0)).run_to(30)
    h = _valid(m.report(1030.0))
    assert h.level == "broken" and h.kept_until_s is None


def test_without_legs_a_break_is_dated_earlier():
    m = monitor()
    Walk(m, square_loop(), lidar=runaway_after(120.0), legs=False).run_to(140)
    h = _valid(m.report(1140.0))
    assert h.level == "broken" and h.legs_checked is False
    assert h.broke_at_s == pytest.approx(120.0 - lc.BREAK_NO_LEGS_MARGIN_S, abs=1.5)


def test_a_fast_but_short_jump_is_a_slip_not_a_break():
    # 3 s at 10 m/s: under BREAK_MIN_S.
    def lidar(t, true):
        x, y, z, yaw = true
        return (x + min(max(t - 60.0, 0.0), 3.0) * 10.0, y, z, yaw)
    m = monitor()
    Walk(m, square_loop(), lidar=lidar).run_to(80)
    h = _valid(m.report(1080.0))
    assert h.level == "warning" and h.reason == "slipping" and h.broke_at_s is None


# ---- slips against the legs ----------------------------------------------------

def slide_at(start_s, metres=2.0, seconds=2.0):
    def lidar(t, true):
        x, y, z, yaw = true
        k = min(max(t - start_s, 0.0), seconds) / seconds
        return (x + k * metres, y, z, yaw)
    return lidar


def test_a_corridor_slide_is_a_slip_and_is_remembered():
    m = monitor()
    walk = Walk(m, square_loop(), lidar=slide_at(60.0))
    walk.run_to(70)
    h = _valid(m.report(1070.0))
    assert (h.level, h.reason) == ("warning", "slipping")
    assert h.slips == 1 and h.worst_slip_m > lc.FLAG_M
    assert h.last_slip_at_s == pytest.approx(62.0, abs=2.5)
    # Long after, the warning is down but the slip is still reported.
    walk.run_to(60 + sh.SLIP_RECENT_S + 10)
    h = _valid(m.report(1000.0 + walk.t))
    assert h.level == "ok" and h.slips == 1 and h.worst_slip_m > lc.FLAG_M


def test_no_legs_no_slip_check():
    m = monitor()
    Walk(m, square_loop(), lidar=slide_at(60.0), legs=False).run_to(80)
    h = _valid(m.report(1080.0))
    assert h.legs_checked is False and h.slips == 0 and h.level == "ok"


def test_legs_that_stop_are_no_longer_checked():
    m = monitor()
    walk = Walk(m, square_loop())
    walk.run_to(60)
    walk.legs = False
    walk.run_to(60 + sh.LEGS_STALE_S + 2)
    assert _valid(m.report(1000.0 + walk.t)).legs_checked is False


def test_a_stretched_corridor_is_distance_drift():
    # A straight corridor where FAST-LIO2 reads 20 % long from 60 s on,
    # smoothly (no 2 s window shows it).
    def path(t):
        return (t * 1.0, 0.0, HEIGHT, 0.0)

    def lidar(t, true):
        x, y, z, yaw = true
        return ((x if t < 60 else 60 + (t - 60) * 1.2), y, z, yaw)
    m = monitor()
    Walk(m, path, lidar=lidar).run_to(110)
    h = _valid(m.report(1110.0))
    assert (h.level, h.reason) == ("warning", "distance_drift")
    assert h.distance_drift_pct == pytest.approx(20.0, abs=4.0)


# ---- height ------------------------------------------------------------------

def test_a_slightly_wrong_level_on_a_flat_loop_is_not_drift():
    # The IMU's rest level off by 1 deg: the floor reads tilted, but the same
    # spot keeps its height, so nothing is said.
    m = sh.SurveyHealthMonitor(origin=1000.0)
    m.set_level(_rot_y(MOUNT_PITCH_DEG + 1.0))
    Walk(m, square_loop(side=20.0)).run_to(400)
    h = _valid(m.report(1400.0))
    assert h.level == "ok"
    assert abs(h.height_drift_m) < 0.1


def test_a_ramp_is_not_drift():
    # Up a 1:12 ramp for 24 m (2 m up), and back down, twice.
    def path(t):
        d = (t * 1.0) % 48.0
        along = d if d < 24 else 48 - d
        return (along, 0.0, HEIGHT + along / 12.0, 0.0 if d < 24 else math.pi)
    m = monitor()
    Walk(m, path).run_to(200)
    h = _valid(m.report(1200.0))
    assert h.level in ("ok", "warning") and h.reason != "height_drift"
    assert abs(h.height_drift_m) < 0.15


def test_standing_up_and_lying_down_is_not_drift():
    # The sensor rides 0.45 m up walking and 0.59 m standing (2026-11-11); the
    # floor tracker follows it, so the floor under the robot does not move.
    def height(t):
        return HEIGHT + (0.14 if int(t // 20) % 2 else 0.0)

    base = square_loop()

    def path(t):
        x, y, _z, yaw = base(t)
        return (x, y, height(t), yaw)
    m = monitor()
    Walk(m, path, floor_tracker=lambda t, true: height(t)).run_to(240)
    h = _valid(m.report(1240.0))
    assert h.level == "ok"
    assert abs(h.height_drift_m) < 0.05


def test_a_floor_tracker_glitch_is_not_latched_as_drift():
    # For 10 s the tracker takes a table top for the floor (1.0 m under the
    # sensor, not 0.45) while the robot walks ground it walked before.
    def tracker(t, true):
        return 1.0 if 150 <= t < 160 else HEIGHT
    m = monitor()
    walk = Walk(m, square_loop(), floor_tracker=tracker)
    walk.run_to(240)
    h = _valid(m.report(1240.0))
    assert h.level == "ok" and h.reason is None


def drifting_up(rate_m_per_s, start_s=0.0):
    def lidar(t, true):
        x, y, z, yaw = true
        return (x, y, z + max(t - start_s, 0.0) * rate_m_per_s, yaw)
    return lidar


def test_height_drift_at_a_revisited_spot_warns_and_is_kept():
    m = monitor()
    walk = Walk(m, square_loop(), lidar=drifting_up(0.01))     # 0.4 m a lap of 40 s
    walk.run_to(200)
    h = _valid(m.report(1200.0))
    assert (h.level, h.reason) == ("warning", "height_drift")
    assert h.height_drift_m >= sh.HEIGHT_WARN_M
    assert h.height_drift_at_s is not None


def test_height_drift_is_not_a_slip_the_legs_do_not_see_height():
    m = monitor()
    Walk(m, square_loop(), lidar=drifting_up(0.01)).run_to(200)
    assert _valid(m.report(1200.0)).slips == 0


def test_far_from_the_start_floor_with_no_revisit_is_height_change():
    m = monitor()
    Walk(m, lambda t: (t * 1.0, 0.0, HEIGHT, 0.0), lidar=drifting_up(0.04, 20.0)).run_to(90)
    h = _valid(m.report(1090.0))
    assert (h.level, h.reason) == ("warning", "height_change")
    assert h.height_change_m >= sh.HEIGHT_CHANGE_WARN_M


# ---- the words -----------------------------------------------------------------

def test_describe_says_what_to_do():
    broken = {"level": "broken", "reason": "tracking_broken", "broke_at_s": 2970.0, "kept_until_s": 2960.0}
    words = sh.describe(broken)
    assert "49:30" in words and "49:20" in words and "Stop & save now" in words
    assert "start a new survey" in sh.describe({**broken, "kept_until_s": None}).lower()
    drift = sh.describe({"level": "warning", "reason": "height_drift", "height_drift_m": 0.8,
                         "height_drift_at_s": 600.0})
    assert "0.8 m" in drift and "new survey" in drift
    assert "now" in sh.describe({"level": "warning", "reason": "height_drift",
                                 "height_drift_m": -sh.HEIGHT_STOP_M, "height_drift_at_s": 600.0})
    assert sh.describe({"level": "ok", "reason": None}) is None
    for reason in ("slipping", "height_change", "distance_drift", "waiting", "stale"):
        h = {"level": "warning", "reason": reason, "slips": 2, "worst_slip_m": 1.2,
             "last_slip_at_s": 300.0, "height_change_m": 2.1, "distance_drift_pct": -12.0}
        assert len(sh.describe(h)) <= 400


def test_shift_times_moves_every_survey_time():
    h = {"broke_at_s": 10.0, "kept_until_s": 0.0, "height_drift_at_s": 5.0, "last_slip_at_s": None,
         "slips": 1}
    out = sh.shift_times(h, 2.5)
    assert out == {"broke_at_s": 12.5, "kept_until_s": 2.5, "height_drift_at_s": 7.5,
                   "last_slip_at_s": None, "slips": 1}
    assert sh.shift_times({"broke_at_s": 1.0}, -3.0)["broke_at_s"] == 0.0


def test_thresholds_are_the_offline_checks():
    # The live check and the post-survey one (legs_check) must not disagree
    # about what a slip or a break is.
    assert sh.lc is lc
    assert (lc.BREAK_SPEED_MPS, lc.BREAK_MIN_S, lc.FLAG_M, lc.WINDOW_S) == (8.0, 5.0, 0.3, 2.0)
