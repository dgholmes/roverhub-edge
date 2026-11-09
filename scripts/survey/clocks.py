"""Whose clock is off? Compare message stamps with this host's clock on receipt."""
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

rclpy.init()
n = Node("clocks")
be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
seen = {}


def rec(name):
    def f(m):
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        seen.setdefault(name, []).append(time.time() - stamp)
    return f


n.create_subscription(PointCloud2, "/livox/lidar", rec("lidar cloud (/livox/lidar)"), be)
n.create_subscription(Imu, "/livox/imu", rec("lidar IMU (/livox/imu)"), be)
n.create_subscription(Odometry, "/foot_odom/data", rec("robot odometry (/foot_odom/data)"), be)
t = time.time()
while time.time() - t < 4:
    rclpy.spin_once(n, timeout_sec=0.05)
print(f"host clock now: {time.strftime('%Y-%m-%d %H:%M:%S')}  (positive = message stamped in the past)")
for k, v in seen.items():
    v = sorted(v)
    print(f"  {k:<36} host - stamp = {v[len(v)//2]:+10.3f} s   (n={len(v)})")
