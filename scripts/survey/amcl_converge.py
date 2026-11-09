"""Start AMCL deliberately OFF the true pose, force updates, watch it converge.

The robot lies still, so AMCL would never update on its own (it waits for
motion). /request_nomotion_update forces one filter update per call on the
latest scan. If the map and scan agree, the estimate should walk from the wrong
starting pose to the true one and its covariance should shrink.

    amcl_converge.py X Y YAW_DEG [updates]
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_srvs.srv import Empty

x0, y0, yaw0 = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))
N = int(sys.argv[4]) if len(sys.argv) > 4 else 40

rclpy.init()
n = Node("amcl_converge")
latest = {"m": None}
n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: latest.__setitem__("m", m), 10)
pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
cli = n.create_client(Empty, "/request_nomotion_update")
if not cli.wait_for_service(timeout_sec=40):
    sys.exit("AMCL never offered /request_nomotion_update -- is it active?")


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def show(tag):
    m = latest["m"]
    if m is None:
        print(f"{tag:>10}  no /amcl_pose yet", flush=True)
        return
    p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
    yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))) % 360
    print(f"{tag:>10}  x {p.x:+6.2f}  y {p.y:+6.2f}  heading {yaw:6.1f}   "
          f"sigma x {math.sqrt(max(c[0],0)):.3f}  y {math.sqrt(max(c[7],0)):.3f} m  "
          f"yaw {math.degrees(math.sqrt(max(c[35],0))):4.1f} deg", flush=True)


spin(2.0)
msg = PoseWithCovarianceStamped()
msg.header.frame_id = "map"
msg.header.stamp = n.get_clock().now().to_msg()
msg.pose.pose.position.x, msg.pose.pose.position.y = x0, y0
msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw0 / 2), math.cos(yaw0 / 2)
cov = [0.0] * 36
cov[0] = cov[7] = 0.25                      # 0.5 m sigma
cov[35] = math.radians(15) ** 2             # 15 deg sigma
msg.pose.covariance = cov
pub.publish(msg)
print(f"initial pose given: x {x0:+.2f} y {y0:+.2f} heading {math.degrees(yaw0) % 360:.1f}  "
      f"(true, from the no-prior match: x +0.01 y -0.04 heading 332.5)", flush=True)
spin(2.0)
show("start")
for i in range(1, N + 1):
    f = cli.call_async(Empty.Request())
    while not f.done():
        rclpy.spin_once(n, timeout_sec=0.05)
    spin(0.4)
    if i % 5 == 0:
        show(f"update {i}")
