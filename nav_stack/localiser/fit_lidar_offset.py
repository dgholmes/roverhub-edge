"""Where is the lidar relative to base_link? A hand-eye fit from a survey bag.

WHAT IT MEASURES
----------------
nav.launch.py's base_link -> livox_level x and y (launch arguments lidar_x /
lidar_y): where the lidar sits relative to the origin of the robot's foot
odometry, which is base_link. Those two numbers were placeholders (0, 0) until
2026-11-13; this script measured them (x 0.234, y 0.015, guide 15 §4.2).

A forward offset is invisible on a straight walk -- the lidar and the body
move alike -- and shows only in rotation: turning on the spot, the lidar
sweeps a chord of 2 d sin(theta/2) round base_link. So the script compares
the two odometries over short windows, turns included:

  * A, the body's motion over a window: /foot_odom/data (the robot's foot
    odometry), in the body frame at the window's start;
  * B, the lidar's motion over the same window: FAST-LIO2's /Odometry, in its
    own frame at the window's start;

and solves the planar hand-eye equation A X = X B by least squares (soft-L1,
so a few bad windows do not drag it):

    (R_A - I) d + s * t_A = R_x * t_B

    d    the lidar's position in base_link -- lidar_x, lidar_y
    R_x  the lidar's heading relative to the body (launch: yaw 0)
    s    foot odometry's distance scale (1.0 if it were exact)

It prints the fit over all windows and over the turning ones only (more than
15 deg in the window), its residual, how well the two odometries agree on the
turns themselves, and what a lidar left at 0, 0 costs: how far odometry and
the scan disagree after turns of 15-45, 45-90 and 90-180 deg.

On 2026-11-13, on rover-jetson, the two office-survey bags of 2026-11-09 gave:

    room_20261109_1810 (352 windows): x +0.236, y +0.014, heading -1.3 deg,
                                      scale 1.104, residual 0.022 m
    room_20261109_1739 (537 windows): x +0.232, y +0.023, heading -1.0 deg,
                                      scale 1.091, residual 0.017 m

with foot odometry's turn angle within 0.5 % of the lidar's. The launch file
uses x 0.234, y 0.015 and yaw 0 (the -1 deg is within the fit's noise).

Two things to know reading its answer:

  * /Odometry is FAST-LIO2's BODY frame, the Mid-360's IMU, not the lidar's
    optical centre. mid360.yaml's extrinsic_T puts the lidar at
    (-0.011, -0.023, 0.044) m in that frame (localiser/evaluate.py,
    LIDAR_IN_IMU), so the optical centre is ~2.5 cm from `d` -- within the
    fit's residual and the two bags' disagreement.
  * `s` is not part of the mount. Foot odometry measuring ~10 % short is a
    separate finding, and a separate change (odom_tf's distance scale, if
    anywhere). The bag holds the raw /foot_odom/data either way, so this fit
    always sees the uncorrected scale.

THE TILT (added 2026-11-16)
---------------------------
If the bag also holds /livox/imu, the script measures the lidar's pitch and
roll against gravity from its own accelerometer -- the same arithmetic as
scripts/survey/imu_tilt.py -- and sets them beside the levelling the nav
stack is configured with: cloud_to_scan's floor_slope_x / floor_slope_y in
nav_stack/config/nav2_quad.yaml. Two readings:

  * STANDING STILL: the stretches where the IMU's gyro stays under 0.1 rad/s
    for at least 2 s (calibrate_lidar_mount.sh opens and closes the
    recording with one). This is the mount itself with no gait in it, and it
    is what the verdict compares: more than 1 deg from the configured value
    in pitch or roll and the levelling must change.
  * MOVING: every other sample, averaged over whole gait cycles. On
    2026-11-09 the mount read 4.2 deg lying, 5.3 standing and 5.9 walking;
    the configured 0.1035 (5.9 deg) is the walking reading, so this is the
    line it prints to paste when the setting must change.

Valid only on a LEVEL floor, and in the lidar's frame only because the IMU's
axes are the lidar's (mid360.yaml: extrinsic_R = identity).

THE VERDICT
-----------
The last block is what scripts/calibrate_lidar_mount.sh shows the operator:
ready-to-paste NAV_LIDAR_X= / NAV_LIDAR_Y= from the turning-window fit, and
PASS or FAIL. FAIL when that fit's median residual is over 0.05 m or fewer
than 20 windows turned (offset_verdict); the exit status is then 1. The
offset and tilt lines above it are unchanged from before.

RE-MEASURE whenever the backpack mount moves (the final case tilts the
lidar): scripts/calibrate_lidar_mount.sh on the Jetson does the whole job --
records the bag, runs this, prints the lines (guide 16). Any survey bag with
/foot_odom/data and FAST-LIO2's /Odometry and plenty of on-the-spot turns
both ways works too.

HOW TO RUN IT
-------------
On the Jetson, with ROS 2 Humble's own Python (rosbag2_py, rclpy, nav_msgs)
and scipy; the bag is the .mcap directory:

    source /opt/ros/humble/setup.bash
    python3 fit_lidar_offset.py ~/bags/<bag> 3.0
    python3 fit_lidar_offset.py ~/bags/<bag> --config <path to nav2_quad.yaml>

The second argument is the window in seconds (default 3.0). --config names the
nav2_quad.yaml whose levelling the tilt is compared with (default: the one in
this repo). Read-only: it opens the bag and prints; it publishes nothing and
touches no robot. Times are the bag's receive times (all topics were recorded
on this host).

Everything below `read_bag` is pure numpy, tested offline in
tests/test_fit_lidar_offset.py. Without scipy (CI, a desktop) the same
soft-L1 objective is minimised by a numpy Gauss-Newton instead.
"""
from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np

# ---- the rules ----------------------------------------------------------------
TURN_DEG = 15.0            # a window "turns" when foot odometry turns more than this
SOFT_L1_SCALE = 0.05       # m: residuals beyond this are down-weighted
MAX_RESIDUAL_M = 0.05      # FAIL above this median residual (turning-window fit)
MIN_TURNING_WINDOWS = 20   # FAIL with fewer turning windows than this
STILL_GYRO_RAD_S = 0.1     # IMU still: |gyro| under this ...
STILL_MIN_S = 2.0          # ... for at least this long
STILL_BIN_S = 0.25         # stillness is judged per bin of this length
TILT_TOLERANCE_DEG = 1.0   # standing-still tilt this far from the configured one: change it
DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "nav2_quad.yaml"


def yaw_of(q):
    # heading about the frame's own z after removing roll/pitch (ZYX)
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(path):
    """(foot, lio, imu) from a survey bag. foot and lio: rows (t, x, y, yaw);
    imu: rows (t, ax, ay, az, gx, gy, gz), empty if the bag has no /livox/imu.
    t is the bag's receive time in seconds. Needs ROS 2 (on the Jetson)."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/foot_odom/data", "/Odometry", "/livox/imu"]))
    foot, lio, imu = [], [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == "/livox/imu":
            m = deserialize_message(data, Imu)
            a, g = m.linear_acceleration, m.angular_velocity
            imu.append((t * 1e-9, a.x, a.y, a.z, g.x, g.y, g.z))
            continue
        m = deserialize_message(data, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        row = (t * 1e-9, p.x, p.y, yaw_of(q))
        (foot if topic == "/foot_odom/data" else lio).append(row)
    return (np.array(foot).reshape(-1, 4), np.array(lio).reshape(-1, 4),
            np.array(imu).reshape(-1, 7))


# ---- the planar hand-eye fit ----------------------------------------------------

def interp_pose(arr, t):
    x = np.interp(t, arr[:, 0], arr[:, 1])
    y = np.interp(t, arr[:, 0], arr[:, 2])
    yaw = np.interp(t, arr[:, 0], np.unwrap(arr[:, 3]))
    return x, y, yaw


def rel(p0, p1):
    """p1 expressed in p0's frame: (dx, dy, dyaw)."""
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return c * dx + s * dy, -s * dx + c * dy, p1[2] - p0[2]


def windows(foot, lio, win):
    """Rows (t, A_dx, A_dy, A_dyaw, B_dx, B_dy, B_dyaw): each window's motion
    by foot odometry (A) and by the lidar (B), every win/2 seconds over the
    span both cover, a second in from each end."""
    t0 = max(foot[0, 0], lio[0, 0]) + 1.0
    t1 = min(foot[-1, 0], lio[-1, 0]) - 1.0
    rows = []
    for ts in np.arange(t0, t1 - win, win / 2):
        a0, a1 = interp_pose(foot, ts), interp_pose(foot, ts + win)
        b0, b1 = interp_pose(lio, ts), interp_pose(lio, ts + win)
        A, B = rel(a0, a1), rel(b0, b1)
        rows.append((ts, *A, *B))
    return np.array(rows).reshape(-1, 7)


def turning_mask(W, turn_deg=TURN_DEG):
    return np.abs(W[:, 3]) > math.radians(turn_deg)


def residual(v, W):
    """(R_A - I) d + s t_A - R_x t_B for each window, as [x0, y0, x1, y1, ...]."""
    dx, dy, s, th = v
    cx, sx = math.cos(th), math.sin(th)
    ax, ay, ath, bx, by = W[:, 1], W[:, 2], W[:, 3], W[:, 4], W[:, 5]
    ca, sa = np.cos(ath), np.sin(ath)
    rx = (ca - 1) * dx - sa * dy + s * ax - (cx * bx - sx * by)
    ry = sa * dx + (ca - 1) * dy + s * ay - (sx * bx + cx * by)
    return np.column_stack([rx, ry]).ravel()


def _jacobian(v, W):
    th = v[3]
    cx, sx = math.cos(th), math.sin(th)
    ax, ay, ath, bx, by = W[:, 1], W[:, 2], W[:, 3], W[:, 4], W[:, 5]
    ca, sa = np.cos(ath), np.sin(ath)
    J = np.empty((2 * len(W), 4))
    J[0::2] = np.column_stack([ca - 1, -sa, ax, sx * bx + cx * by])
    J[1::2] = np.column_stack([sa, ca - 1, ay, -(cx * bx - sx * by)])
    return J


def soft_l1_cost(r, f_scale=SOFT_L1_SCALE):
    """scipy.optimize.least_squares' cost for loss='soft_l1' with this f_scale."""
    z = (np.asarray(r) / f_scale) ** 2
    return 0.5 * f_scale ** 2 * float(np.sum(2.0 * (np.sqrt(1.0 + z) - 1.0)))


def _least_squares_numpy(W, x0, f_scale=SOFT_L1_SCALE, iters=500):
    """The same soft-L1 problem without scipy: Gauss-Newton on iteratively
    reweighted residuals, Levenberg-damped so every accepted step lowers the
    cost. Returns (x, cost)."""
    x = np.array(x0, float)
    cost = soft_l1_cost(residual(x, W), f_scale)
    lam = 1e-3
    for _ in range(iters):
        r = residual(x, W)
        w = 1.0 / np.sqrt(1.0 + (r / f_scale) ** 2)
        J = _jacobian(x, W)
        H = J.T @ (J * w[:, None])
        g = J.T @ (w * r)
        step = None
        while lam < 1e12:
            step = np.linalg.solve(H + lam * np.diag(np.diag(H) + 1e-12), -g)
            c = soft_l1_cost(residual(x + step, W), f_scale)
            if c <= cost:
                x, cost, lam = x + step, c, max(lam / 10, 1e-12)
                break
            lam *= 10
        else:
            break
        if np.max(np.abs(step)) < 1e-12:
            break
    return x, cost


def solve_planar(W, f_scale=SOFT_L1_SCALE):
    """(dx, dy, s, th) minimising the soft-L1 residual, best of four starting
    headings. scipy's least_squares where it is installed (the Jetson), as the
    fit has always run; the numpy equivalent where it is not."""
    try:
        from scipy.optimize import least_squares
    except ImportError:
        least_squares = None
    best, best_cost = None, math.inf
    for th0 in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        x0 = [0.0, 0.0, 1.0, th0]
        if least_squares is not None:
            r = least_squares(residual, x0, args=(W,), loss="soft_l1", f_scale=f_scale)
            x, cost = r.x, r.cost
        else:
            x, cost = _least_squares_numpy(W, x0, f_scale)
        if cost < best_cost:
            best, best_cost = np.array(x, float), cost
    return canonical(best)


def canonical(v):
    """The one of the fit's two mirror answers with a positive scale.

    (d, s, th) and (-d, -s, th + pi) have exactly the same residual -- the
    equation times -1 -- so the four starts can land on either, and which one
    "wins" was decided by rounding. A negative distance scale is not physical;
    flip it, and wrap the heading into (-180, 180] deg. (Found 2026-11-16 on
    synthetic data; the 2026-11-13 bags happened to land on the positive one.)"""
    dx, dy, s, th = (float(a) for a in v)
    if s < 0:
        dx, dy, s, th = -dx, -dy, -s, th + math.pi
    th = math.atan2(math.sin(th), math.cos(th))
    return np.array([dx, dy, s, th])


def window_residuals(v, W):
    """Each window's residual length, metres."""
    res = residual(v, W).reshape(-1, 2)
    return np.hypot(res[:, 0], res[:, 1])


def offset_verdict(residual_m, n_turning, max_residual=MAX_RESIDUAL_M,
                   min_turning=MIN_TURNING_WINDOWS):
    """(ok, [reasons]): the fit is usable only with enough turns and a small residual."""
    reasons = []
    if n_turning < min_turning:
        reasons.append(f"only {n_turning} turning windows (need {min_turning}): "
                       "turn on the spot more, both ways")
    if not (residual_m <= max_residual):   # also catches nan: no fit at all
        reasons.append(f"median residual {residual_m:.3f} m is over {max_residual:.2f} m: "
                       "the two odometries do not agree (FAST-LIO2 drifted, or the "
                       "robot slipped); record again")
    return not reasons, reasons


# ---- the tilt -------------------------------------------------------------------

def still_mask(t, gyro, max_rate=STILL_GYRO_RAD_S, min_still_s=STILL_MIN_S,
               bin_s=STILL_BIN_S):
    """True for each IMU sample inside a stretch of at least `min_still_s`
    in which |gyro| never reaches `max_rate`. Judged per `bin_s` bin; a bin
    with no samples breaks a stretch."""
    t = np.asarray(t, float)
    mask = np.zeros(len(t), bool)
    if len(t) == 0:
        return mask
    rate = np.linalg.norm(np.asarray(gyro, float).reshape(-1, 3), axis=1)
    b = np.floor((t - t[0]) / bin_s).astype(int)
    nbins = int(b.max()) + 1
    peak = np.full(nbins, np.inf)           # empty bin: not evidence of stillness
    peak[np.unique(b)] = -np.inf
    np.maximum.at(peak, b, rate)
    still_bin = peak < max_rate
    need = max(1, int(math.ceil(min_still_s / bin_s - 1e-9)))
    keep = np.zeros(nbins, bool)
    i = 0
    while i < nbins:
        if not still_bin[i]:
            i += 1
            continue
        j = i
        while j < nbins and still_bin[j]:
            j += 1
        if j - i >= need:
            keep[i:j] = True
        i = j
    mask[:] = keep[b]
    return mask


def tilt_from_gravity(acc):
    """Pitch and roll of the IMU against gravity, from its mean specific force
    (which points UP at rest; any unit). Pitch positive = nose DOWN (ROS,
    about y); roll positive = left side UP (about x). floor_slope_x / _y are
    cloud_to_scan's parameters for the same tilt: the floor is
    z = x*floor_slope_x + y*floor_slope_y in this frame."""
    m = np.mean(np.asarray(acc, float).reshape(-1, 3), axis=0)
    mx, my, mz = (float(v) for v in m)
    return {
        "pitch_deg": math.degrees(math.atan2(-mx, math.hypot(my, mz))),
        "roll_deg": math.degrees(math.atan2(my, mz)),
        "floor_slope_x": -mx / mz,
        "floor_slope_y": -my / mz,
        "g": math.sqrt(mx * mx + my * my + mz * mz),
    }


def tilt_from_slopes(slope_x, slope_y):
    """The same numbers for a configured floor_slope_x / _y: the floor's
    normal (-sx, -sy, 1) is gravity's up direction."""
    t = tilt_from_gravity([[-slope_x, -slope_y, 1.0]])
    t["floor_slope_x"], t["floor_slope_y"] = float(slope_x), float(slope_y)
    return t


def configured_slopes(yaml_text):
    """cloud_to_scan's (floor_slope_x, floor_slope_y) in a nav2_quad.yaml. A
    key the section does not set is the node's default, 0.0. None if the
    file has no cloud_to_scan section."""
    m = re.search(r"^cloud_to_scan:[ \t]*\n(.*?)(?=^\S|\Z)", yaml_text, re.M | re.S)
    if not m:
        return None
    out = []
    for key in ("floor_slope_x", "floor_slope_y"):
        k = re.search(rf"^[ \t]+{key}:[ \t]*([-+0-9.eE]+)", m.group(1), re.M)
        out.append(float(k.group(1)) if k else 0.0)
    return tuple(out)


def tilt_verdict(measured, configured, tol_deg=TILT_TOLERANCE_DEG):
    """(change_needed, pitch difference, roll difference), degrees, measured - configured."""
    dp = measured["pitch_deg"] - configured["pitch_deg"]
    dr = measured["roll_deg"] - configured["roll_deg"]
    return abs(dp) > tol_deg or abs(dr) > tol_deg, dp, dr


def _tilt_line(label, t):
    return (f"  {label:<30} pitch {t['pitch_deg']:+.2f} deg (nose down +), "
            f"roll {t['roll_deg']:+.2f} deg (left up +)  ->  "
            f"floor_slope_x {t['floor_slope_x']:+.4f}  floor_slope_y {t['floor_slope_y']:+.4f}")


def report_tilt(imu, config_path):
    """Print the tilt section. Returns True when the levelling must change."""
    print("\n=== TILT: the lidar against gravity (/livox/imu) ===")
    if len(imu) == 0:
        print("  no /livox/imu in this bag: tilt not measured")
        return False
    span = float(imu[-1, 0] - imu[0, 0])
    still = still_mask(imu[:, 0], imu[:, 4:7])
    standing = moving = None
    if still.any():
        standing = tilt_from_gravity(imu[still, 1:4])
        print(_tilt_line(f"standing still ({still.mean() * span:.0f} s)", standing))
    else:
        print(f"  standing still: NO still stretch of {STILL_MIN_S:.0f} s in the bag "
              "(stand the robot still at the start and at the end)")
    if (~still).any():
        moving = tilt_from_gravity(imu[~still, 1:4])
        print(_tilt_line(f"moving, averaged ({(~still).mean() * span:.0f} s)", moving))

    try:
        slopes = configured_slopes(Path(config_path).read_text(encoding="utf-8"))
    except OSError as e:
        print(f"  configured: cannot read {config_path}: {e}")
        return False
    if slopes is None:
        print(f"  configured: no cloud_to_scan section in {config_path}")
        return False
    configured = tilt_from_slopes(*slopes)
    print(_tilt_line("configured (nav2_quad.yaml)", configured))
    print(f"    read from {config_path}")
    if standing is None:
        return False
    change, dp, dr = tilt_verdict(standing, configured)
    if change:
        paste, which = (moving, "moving") if moving is not None else (standing, "standing")
        print(f"  LEVELLING MUST CHANGE: standing still is {dp:+.1f} deg pitch, {dr:+.1f} deg roll "
              f"from the configured value (limit {TILT_TOLERANCE_DEG:.0f} deg).")
        print(f"  In nav_stack/config/nav2_quad.yaml, under cloud_to_scan (the {which} reading):")
        print(f"    floor_slope_x: {paste['floor_slope_x']:.4f}")
        print(f"    floor_slope_y: {paste['floor_slope_y']:.4f}")
    else:
        print(f"  levelling OK: standing still is within {TILT_TOLERANCE_DEG:.0f} deg of the "
              f"configured value ({dp:+.1f} deg pitch, {dr:+.1f} deg roll); leave nav2_quad.yaml.")
    return change


# ---- the command line -------------------------------------------------------------

def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Fit the lidar's offset from base_link (and its tilt) from a survey bag.")
    ap.add_argument("bag", help="the bag directory (mcap)")
    ap.add_argument("window", nargs="?", type=float, default=3.0, help="window, seconds (3.0)")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG),
                    help="the nav2_quad.yaml whose cloud_to_scan levelling the tilt is compared with")
    args = ap.parse_args(argv)
    win = args.window

    foot, lio, imu = read_bag(args.bag)
    print(f"foot {len(foot)} samples, lio {len(lio)} samples, imu {len(imu)} samples")
    if len(foot) < 2 or len(lio) < 2:
        missing = [n for n, a in (("/foot_odom/data", foot), ("/Odometry", lio)) if len(a) < 2]
        print(f"\n=== RESULT: FAIL ===\n  FAIL: no {' and no '.join(missing)} in the bag: nothing to fit")
        print("  Do NOT change NAV_LIDAR_X / NAV_LIDAR_Y from this run.")
        return 1
    W = windows(foot, lio, win)
    turning = turning_mask(W)
    print(f"{len(W)} windows of {win:.1f} s, {turning.sum()} with a turn over {TURN_DEG:.0f} deg")
    if turning.any():
        yaw_disagree = np.degrees(W[:, 3] - W[:, 6])
        print("turn agreement foot vs lidar (deg, foot - lidar) on turning windows: "
              f"median {np.median(yaw_disagree[turning]):.2f}, "
              f"ratio foot/lidar {np.median(W[turning, 3] / W[turning, 6]):.3f}")

    fits = {}
    for label, sel in (("all windows", np.ones(len(W), bool)), ("turning windows", turning)):
        if sel.sum() < 2:
            print(f"{label}: too few windows to fit")
            continue
        best = solve_planar(W[sel])
        dx, dy, s, th = best
        med = float(np.median(window_residuals(best, W[sel])))
        fits[label] = (best, med)
        print(f"{label}: lidar at x {dx:+.3f} m, y {dy:+.3f} m from the foot-odometry origin; "
              f"lidar heading {math.degrees(th):+.1f} deg; foot distance scale {s:.3f}; "
              f"residual median {med:.3f} m")

    # What a 0,0 lidar costs: lidar displacement predicted with d = 0 vs measured, on turning windows
    if "turning windows" in fits:
        best = fits["turning windows"][0]
        th = best[3]
        err = []
        for _, ax, ay, ath, bx, by, _ in W[turning]:
            pred = np.array([ax, ay]) * best[2]
            meas = np.array([math.cos(th) * bx - math.sin(th) * by, math.sin(th) * bx + math.cos(th) * by])
            err.append((abs(math.degrees(ath)), float(np.hypot(*(pred - meas)))))
        err = np.array(err)
        for lo, hi in ((15, 45), (45, 90), (90, 180), (180, 400)):
            m = (err[:, 0] >= lo) & (err[:, 0] < hi)
            if m.any():
                print(f"  turns {lo}-{hi} deg ({m.sum()}): with lidar at 0,0 the scan and odometry "
                      f"disagree by median {np.median(err[m, 1]):.2f} m, max {err[m, 1].max():.2f} m")

    report_tilt(imu, args.config)

    n_turning = int(turning.sum())
    best, med = fits.get("turning windows", (None, math.nan))
    ok, reasons = offset_verdict(med, n_turning)
    print(f"\n=== RESULT: {'PASS' if ok else 'FAIL'} ===")
    if best is not None:
        print(f"  turning-window fit: median residual {med:.3f} m over {n_turning} turning windows "
              f"(limits {MAX_RESIDUAL_M:.2f} m and at least {MIN_TURNING_WINDOWS}); lidar heading "
              f"{math.degrees(best[3]):+.1f} deg; foot distance scale {best[2]:.3f}")
    for r in reasons:
        print(f"  FAIL: {r}")
    if not ok:
        print("  Do NOT change NAV_LIDAR_X / NAV_LIDAR_Y from this run.")
        return 1
    if abs(math.degrees(best[3])) > 5.0:
        print(f"  NOTE: the lidar's heading is {math.degrees(best[3]):+.1f} deg off the body's and the "
              "launch assumes 0: check the lidar is not mounted rotated before using these.")
    if "all windows" in fits:
        print(f"  foot odometry's distance scale over all windows: {fits['all windows'][0][2]:.3f}. "
              "It belongs to the robot, not the mount: NAV_ODOM_DISTANCE_SCALE (guide 15) "
              "does not change with a remount.")
    print("  Paste into ~/.config/roverhub/nav.env on this device (guide 16):")
    print(f"NAV_LIDAR_X={best[0]:.3f}")
    print(f"NAV_LIDAR_Y={best[1]:.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
