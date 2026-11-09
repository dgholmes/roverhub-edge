"""Grab live LEVELLED scans exactly as the node would make them, as JSON."""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

sys.path.insert(0, "/tmp/nav_stack")
from nav_stack.cloud_to_scan import cloud_to_scan, level_rotation, xyz_from_pointcloud2  # noqa: E402

rclpy.init()
n = Node("grab_scans")
frames, acc = [], []
n.create_subscription(Imu, "/livox/imu", lambda m: acc.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)),
                      QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=50))
n.create_subscription(PointCloud2, "/livox/lidar", frames.append,
                      QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST, depth=5))
t = time.time()
while time.time() - t < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
import numpy as np
m_ = np.mean(acc, axis=0); SLOPE = (float(-m_[0]/m_[2]), float(-m_[1]/m_[2])); R = level_rotation(*SLOPE)
BAND = (float(sys.argv[1]), float(sys.argv[2]))
scans = []
for m in frames[-6:]:
    p = xyz_from_pointcloud2(m.fields, m.data, m.point_step, m.width * m.height, m.is_bigendian)
    s = cloud_to_scan(p, band_lo=BAND[0], band_hi=BAND[1], bins=360, range_max=40.0, range_min=0.3, rotation=R)
    scans.append([None if math.isinf(r) else round(r, 3) for r in s.ranges])
json.dump({"angle_min": s.angle_min, "angle_increment": s.angle_increment, "slope": SLOPE, "band": BAND,
           "scans": scans}, open("/tmp/survey/live_scans.json", "w"))
print(f"IMU slope now {SLOPE[0]:+.4f} {SLOPE[1]:+.4f}, band {BAND}; {len(frames)} frames, kept {len(scans)} levelled scans, "
      f"{sum(r is not None for r in scans[-1])}/360 bins in the last")
