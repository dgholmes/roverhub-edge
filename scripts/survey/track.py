"""Watch FAST-LIO2's pose during a survey. Prints every 2 s; flags jumps.

A tracking failure shows as the pose leaping metres between samples while the
robot walks slowly. Best-effort reader: it matches a writer of either kind.
"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

JUMP_M = 1.5        # in 2 s; a robot walking slowly cannot cover this
rclpy.init()
n = Node("survey_track")
last = {"p": None}
n.create_subscription(Odometry, "/Odometry", lambda m: last.__setitem__("p", m.pose.pose.position),
                      QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST, depth=5))
prev, travelled, t0 = None, 0.0, time.time()
far = 0.0
while rclpy.ok():
    end = time.time() + 2.0
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    p = last["p"]
    stamp = time.strftime("%H:%M:%S")
    if p is None:
        print(f"{stamp} NO POSE", flush=True)
        continue
    d = 0.0 if prev is None else math.dist((p.x, p.y), (prev.x, prev.y))
    travelled += d
    far = max(far, math.hypot(p.x, p.y))
    flag = "   <-- JUMP: tracking may have failed" if d > JUMP_M else ""
    print(f"{stamp} x={p.x:+6.2f} y={p.y:+6.2f} z={p.z:+5.2f}  step={d:4.2f} m  "
          f"travelled={travelled:5.1f} m  from-start={math.hypot(p.x, p.y):4.1f} m{flag}", flush=True)
    prev = p
