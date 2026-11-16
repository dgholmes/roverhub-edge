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
  * `s` is not applied anywhere. Foot odometry measuring ~10 % short is a
    separate finding, and a separate change.

RE-MEASURE whenever the backpack mount moves (the final case tilts the
lidar): record a survey bag with /foot_odom/data and FAST-LIO2's /Odometry
(guide 13), walking with plenty of on-the-spot turns both ways, then run this
and pass the answer as lidar_x / lidar_y (nav.env NAV_LIDAR_X / NAV_LIDAR_Y,
or change the launch defaults in the repo).

HOW TO RUN IT
-------------
On the Jetson, with ROS 2 Humble's own Python (rosbag2_py, rclpy, nav_msgs)
and scipy; the bag is the .mcap directory FAST-LIO2's survey wrote:

    source /opt/ros/humble/setup.bash
    python3 fit_lidar_offset.py ~/bags/<bag> 3.0

The second argument is the window in seconds (default 3.0). Read-only: it
opens the bag and prints; it publishes nothing and touches no robot. Times
are the bag's receive times (both topics were recorded on this host).
"""
import math
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scipy.optimize import least_squares


def yaw_of(q):
    # heading about the frame's own z after removing roll/pitch (ZYX)
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/foot_odom/data", "/Odometry"]))
    foot, lio = [], []
    while r.has_next():
        topic, data, t = r.read_next()
        m = deserialize_message(data, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        row = (t * 1e-9, p.x, p.y, yaw_of(q))
        (foot if topic == "/foot_odom/data" else lio).append(row)
    return np.array(foot), np.array(lio)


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


def main():
    path = sys.argv[1]
    win = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    foot, lio = read(path)
    print(f"foot {len(foot)} samples, lio {len(lio)} samples")
    t0 = max(foot[0, 0], lio[0, 0]) + 1.0
    t1 = min(foot[-1, 0], lio[-1, 0]) - 1.0
    rows = []
    for ts in np.arange(t0, t1 - win, win / 2):
        a0, a1 = interp_pose(foot, ts), interp_pose(foot, ts + win)
        b0, b1 = interp_pose(lio, ts), interp_pose(lio, ts + win)
        A, B = rel(a0, a1), rel(b0, b1)
        rows.append((ts, *A, *B))
    W = np.array(rows)
    turning = np.abs(W[:, 3]) > math.radians(15)
    print(f"{len(W)} windows of {win:.1f} s, {turning.sum()} with a turn over 15 deg")
    yaw_disagree = np.degrees(W[:, 3] - W[:, 6])
    print("turn agreement foot vs lidar (deg, foot - lidar) on turning windows: "
          f"median {np.median(yaw_disagree[turning]):.2f}, "
          f"ratio foot/lidar {np.median(W[turning, 3] / W[turning, 6]):.3f}")

    def residual(v, W):
        dx, dy, s, th = v
        out = []
        cx, sx = math.cos(th), math.sin(th)
        for _, ax, ay, ath, bx, by, _bth in W:
            ca, sa = math.cos(ath), math.sin(ath)
            lhs_x = (ca - 1) * dx - sa * dy + s * ax
            lhs_y = sa * dx + (ca - 1) * dy + s * ay
            out += [lhs_x - (cx * bx - sx * by), lhs_y - (sx * bx + cx * by)]
        return np.array(out)

    for label, sel in (("all windows", np.ones(len(W), bool)), ("turning windows", turning)):
        best = None
        for th0 in (0.0, math.pi / 2, math.pi, -math.pi / 2):
            r = least_squares(residual, [0.0, 0.0, 1.0, th0], args=(W[sel],), loss="soft_l1", f_scale=0.05)
            if best is None or r.cost < best.cost:
                best = r
        dx, dy, s, th = best.x
        res = residual(best.x, W[sel]).reshape(-1, 2)
        print(f"{label}: lidar at x {dx:+.3f} m, y {dy:+.3f} m from the foot-odometry origin; "
              f"lidar heading {math.degrees(th):+.1f} deg; foot distance scale {s:.3f}; "
              f"residual median {np.median(np.hypot(res[:, 0], res[:, 1])):.3f} m")

    # What a 0,0 lidar costs: lidar displacement predicted with d = 0 vs measured, on turning windows
    th = best.x[3]
    err = []
    for _, ax, ay, ath, bx, by, _ in W[turning]:
        pred = np.array([ax, ay]) * best.x[2]
        meas = np.array([math.cos(th) * bx - math.sin(th) * by, math.sin(th) * bx + math.cos(th) * by])
        err.append((abs(math.degrees(ath)), float(np.hypot(*(pred - meas)))))
    err = np.array(err)
    for lo, hi in ((15, 45), (45, 90), (90, 180), (180, 400)):
        m = (err[:, 0] >= lo) & (err[:, 0] < hi)
        if m.any():
            print(f"  turns {lo}-{hi} deg ({m.sum()}): with lidar at 0,0 the scan and odometry "
                  f"disagree by median {np.median(err[m, 1]):.2f} m, max {err[m, 1].max():.2f} m")


if __name__ == "__main__":
    main()
