"""The lidar's tilt from its own accelerometer, live or from a bag.

At rest (or averaged over whole gait cycles) the accelerometer reads specific
force = +g along "up". So the floor normal in the IMU frame is the mean
acceleration direction, and the floor slope the lidar sees is
    floor_slope_x = -ax/az,  floor_slope_y = -ay/az
-- valid in the LIDAR frame only if the IMU's axes match the lidar's, which is
what FAST-LIO2's mid360.yaml assumes (extrinsic_R = identity). Comparing this
against the tilt fitted to the lidar's own path tests that assumption too.

    imu_tilt.py live [seconds]
    imu_tilt.py BAG START_S END_S
"""
import math
import sys
import time

import numpy as np


def report(label, acc):
    m = acc.mean(axis=0)
    a, b = -m[0] / m[2], -m[1] / m[2]
    print(f"{label:<34} n={len(acc):6d}  |a|={np.linalg.norm(m):.3f}  "
          f"floor_slope_x {a:+.4f}  floor_slope_y {b:+.4f}  "
          f"tilt {math.degrees(math.atan(math.hypot(a, b))):.2f} deg")


if sys.argv[1] == "live":
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu
    rclpy.init()
    n = Node("imu_tilt")
    got = []
    n.create_subscription(Imu, "/livox/imu", lambda m: got.append(
        (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)),
        QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=50))
    t = time.time()
    while time.time() - t < float(sys.argv[2] if len(sys.argv) > 2 else 6):
        rclpy.spin_once(n, timeout_sec=0.05)
    report("LIVE (current posture)", np.array(got))
else:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    bag, s0, s1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/livox/imu"]))
    got, t0 = [], None
    while r.has_next():
        _, data, t = r.read_next()
        t0 = t if t0 is None else t0
        sec = (t - t0) / 1e9
        if sec > s1:
            break
        if sec >= s0:
            la = deserialize_message(data, Imu).linear_acceleration
            got.append((la.x, la.y, la.z))
    report(f"{bag.rsplit('/',1)[-1]} {s0:.0f}-{s1:.0f} s", np.array(got))
