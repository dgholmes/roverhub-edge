"""Is the map tilted? Fit a plane to the sensor's path on a flat floor.

The lidar rides at a fixed height above a flat floor, so in a level map its path
lies in a horizontal plane. Fit z = a*x + b*y + c to FAST-LIO2's trajectory: if
the plane fits well and is not flat, the whole map is tilted by that angle.
Usage: tilt.py BAG [start_s]   (start_s skips the stand-up at the beginning)
"""
import math
import sys

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"),
       rosbag2_py.ConverterOptions("cdr", "cdr"))
r.set_filter(rosbag2_py.StorageFilter(topics=["/Odometry"]))
pts, t0 = [], None
while r.has_next():
    _, data, t = r.read_next()
    t0 = t if t0 is None else t0
    p = deserialize_message(data, Odometry).pose.pose.position
    pts.append(((t - t0) / 1e9, p.x, p.y, p.z))
start = float(sys.argv[2]) if len(sys.argv) > 2 else 70.0
P = np.array([p[1:] for p in pts if p[0] >= start])
A = np.column_stack([P[:, 0], P[:, 1], np.ones(len(P))])
(a, b, c), *_ = np.linalg.lstsq(A, P[:, 2], rcond=None)
resid = P[:, 2] - A @ np.array([a, b, c])
tilt = math.degrees(math.atan(math.hypot(a, b)))
print(f"{len(P)} poses from {start:.0f} s")
print(f"plane: z = {a:+.4f}*x {b:+.4f}*y {c:+.3f}")
print(f"tilt {tilt:.2f} deg  (about x: {math.degrees(math.atan(b)):+.2f}, about y: {math.degrees(math.atan(a)):+.2f})")
print(f"z range raw {P[:,2].min():+.2f}..{P[:,2].max():+.2f} m; "
      f"after removing the plane, residual std {resid.std():.3f} m, worst {np.abs(resid).max():.3f} m")
span = max(np.ptp(P[:, 0]), np.ptp(P[:, 1]))
print(f"over the {span:.1f} m span surveyed, that tilt is {span*math.tan(math.radians(tilt)):.2f} m of height")
