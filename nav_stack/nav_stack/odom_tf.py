"""Broadcast odom -> base_link, and republish /odom, from /foot_odom/data.

The robot publishes foot odometry at 200 Hz but does not broadcast the matching
transform. Nav2's whole frame convention rests on two joints -- map -> odom from
localisation, odom -> base_link from odometry -- so without this node the tree
has a hole at exactly the joint AMCL exists to correct, and nothing localises.

It also republishes the odometry on /odom, because Nav2 cannot read the robot's
own topic: the robot writes it BEST_EFFORT and on its own clock, and Nav2's
odometry subscribers are RELIABLE. Before this (found 2026-11-10, never run on
the robot) controller_server listened on an /odom nobody published, and
bt_navigator and velocity_smoother on a topic they could never match -- Nav2's
measured speed was zero, always, and RPP's velocity-scaled lookahead with it.

Both outputs are PLANAR: x, y and heading. The foot odometry's height, roll and
pitch are dropped. A drifting height moves base_link up or down against the
costmaps' obstacle height band and silently drops observations out of it, and
the planar Nav2 stack has no use for roll or pitch.

The TF depends on the pose ONLY; /odom needs the twist as well. Before /odom
existed this node never read the twist, and the TF worked on the robot. What
the robot puts in that twist has never been looked at, so a NaN or unpopulated
twist must cost /odom (the measured speed) and never the transform -- otherwise
localisation would read as lost over a field the TF does not use. See
outputs_for().

ONE CORRECTION: DISTANCE (distance_scale, 2026-11-16). The foot odometry
under-counts how far the robot walks while getting its turns right. A planar
hand-eye fit against FAST-LIO2 on both 2026-11-09 office-survey bags
(nav_stack/localiser/fit_lidar_offset.py, 2026-11-13) gave a distance scale of
1.104 and 1.091, with the turn angle right to 0.5 %; an earlier, independent
replay had measured "a distance 0.88x" (nav2_quad.yaml, AMCL). So every
planar translation is multiplied by `distance_scale` (nav.launch.py passes
odom_distance_scale, default 1.10; the code's default 1.0 changes nothing):

  * The pose: each step's movement in the odom frame is scaled and added up,
    starting from the first pose received, which goes out unchanged -- nothing
    jumps when the node starts. Heading is never touched. Summed, the scaled
    steps telescope to  first + scale * (now - first),  which is what
    ScaledOdometry computes: exact, no drift from adding up rounding, and
    independent of which samples were decimated or refused in between. (A
    body-frame step scaled is the same as its odom-frame image scaled: the
    heading rotation is linear.) The origin is the first pose THIS PROCESS
    saw, so a restart of odom_tf alone re-anchors -- it is never restarted on
    its own (nav.launch.py: no respawn; the whole stack restarts together and
    the robot is placed again).
  * The twist: linear x and y scaled, the yaw rate not.

⚠️ /odom's twist is ALSO the bridge's measured speed: robot_bridge's nav relay
forwards it to joy_trim.py, which trims Nav2's sticks until the measured speed
matches the asked one. Scaled, the robot reaches the asked speed by the
corrected measure -- about 9 % slower over the ground than before at the same
asked speed. That is the point (the asked speed was being overshot by the
under-count), but it is a change the bridge sees.

Otherwise deliberately dumb: it republishes the pose it is given and nothing
else. Any smoothing or filtering here would fight AMCL, which is already
estimating the error in this transform.

The arithmetic is pure Python so tests can run without ROS; rclpy is imported
inside main() only.
"""
from __future__ import annotations

import math

DEFAULTS = {
    "odom_in_topic": "/foot_odom/data",   # the robot's, BEST_EFFORT, robot clock
    "odom_out_topic": "/odom",            # Nav2's, RELIABLE, this host's clock
    "odom_frame": "odom",
    "base_frame": "base_link",
    "publish_hz": 50.0,   # 200 Hz of TF is more than any consumer needs
    # Multiplies every planar translation and the linear twist (module doc).
    # 1.0 here: the node alone changes nothing; nav.launch.py passes the
    # measured value (odom_distance_scale).
    "distance_scale": 1.0,
}

# The range distance_scale may take. The measurements so far are 1.09-1.14;
# outside this a value is a typo (110 for 1.10) or a different robot, and is
# refused rather than walked on. scripts/nav_service.sh and nav_up.sh check the
# same range (tests/test_odom_tf.py keeps them equal).
DISTANCE_SCALE_MIN = 0.8
DISTANCE_SCALE_MAX = 1.25


def distance_scale_problem(scale) -> str | None:
    """Why `scale` cannot be used as distance_scale, or None."""
    try:
        s = float(scale)
    except (TypeError, ValueError):
        return f"distance_scale must be a number, not {scale!r}"
    if not (math.isfinite(s) and DISTANCE_SCALE_MIN <= s <= DISTANCE_SCALE_MAX):
        return (f"distance_scale must be {DISTANCE_SCALE_MIN} to {DISTANCE_SCALE_MAX}, "
                f"not {scale!r}")
    return None


class ScaledOdometry:
    """Planar poses with every translation step scaled by `scale` (module doc,
    ONE CORRECTION). Feed it planar_pose results in order; it returns the
    pose to publish. Scale 1.0 returns its input unchanged, bit for bit."""

    def __init__(self, scale: float = 1.0) -> None:
        problem = distance_scale_problem(scale)
        if problem:
            raise ValueError(problem)
        self.scale = float(scale)
        self._first: tuple[float, float] | None = None

    def pose(self, x: float, y: float, yaw: float) -> tuple[float, float, float]:
        if self.scale == 1.0:
            return x, y, yaw
        if self._first is None:
            self._first = (x, y)
        x0, y0 = self._first
        return x0 + self.scale * (x - x0), y0 + self.scale * (y - y0), yaw

    def twist(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        return self.scale * vx, self.scale * vy, wz

# A refused sample is logged at most this often. At 200 Hz input, logging every
# one would bury the launch log; once is too easy to miss.
WARN_EVERY_S = 5.0


def planar_pose(px: float, py: float,
                qx: float, qy: float, qz: float, qw: float
                ) -> tuple[float, float, float] | None:
    """(x, y, yaw) from a 3-D pose, or None if the pose is not a pose.

    Height is not an argument: nothing downstream may receive it. Yaw is the
    ZYX heading, so roll and pitch do not leak into it. The quaternion is
    normalised first because the heading formula is not scale-invariant.
    Refused: any non-finite input, and the all-zero quaternion (no rotation at
    all -- typically an uninitialised message).
    """
    vals = (px, py, qx, qy, qz, qw)
    if not all(math.isfinite(v) for v in vals):
        return None
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0 or not math.isfinite(norm):
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return float(px), float(py), yaw


def yaw_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """(x, y, z, w) of a rotation about z only."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def planar_twist(vx: float, vy: float, wz: float) -> tuple[float, float, float] | None:
    """(vx, vy, wz), or None if any is not finite.

    A NaN here would reach RPP as a NaN lookahead distance (it scales the
    lookahead by measured speed), so the sample is refused rather than passed.
    """
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return None
    return float(vx), float(vy), float(wz)


def outputs_for(pose: tuple | None, twist: tuple | None) -> tuple[bool, bool]:
    """(send_tf, send_odom) for one sample, given planar_pose/planar_twist results.

    A good pose always sends the TF, whatever the twist: the TF never used the
    twist, and tying it to one would let an unexamined field stop localisation.
    /odom needs both, so a bad twist skips /odom only (Nav2's speed is unknown
    for that sample, the transform still goes out). A bad pose sends neither.
    The caller consumes the decimation slot exactly when send_tf is true.
    """
    send_tf = pose is not None
    return send_tf, send_tf and twist is not None


def main(argv=None) -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import TransformBroadcaster

    rclpy.init(args=argv)
    node = Node("odom_tf")
    p = node.declare_parameters("", list(DEFAULTS.items()))
    cfg = {x.name: x.value for x in p}
    problem = distance_scale_problem(cfg["distance_scale"])
    if problem:
        # Refused, never clamped: a scale nobody chose moves every pose.
        node.get_logger().fatal(f"odom_tf: {problem} (nav.launch.py odom_distance_scale)")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)
    scaled = ScaledOdometry(float(cfg["distance_scale"]))
    bc = TransformBroadcaster(node)
    last = {"t": 0.0}
    period = 1.0 / float(cfg["publish_hz"])

    # ⚠️ BEST_EFFORT. The robot writes /foot_odom/data best-effort, and a
    # RELIABLE reader does not match a BEST_EFFORT writer -- rclpy logs the
    # mismatch once and then receives nothing, forever, on a healthy link.
    # Measured 2026-11-09; it reads as a dead robot.
    in_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=10)
    # RELIABLE out: a reliable writer matches reliable AND best-effort readers,
    # and Nav2's odometry subscribers (controller_server, bt_navigator,
    # velocity_smoother) are reliable.
    out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
    odom_pub = node.create_publisher(Odometry, cfg["odom_out_topic"], out_qos)

    # Rate-limited per kind, so a persistent bad twist cannot hide a bad pose.
    warned = {"pose": -math.inf, "twist": -math.inf}
    consequence = {
        "pose": "(non-finite, or a zero quaternion); neither the transform nor "
                f"{cfg['odom_out_topic']} published for it",
        "twist": f"(non-finite); {cfg['odom_out_topic']} skipped, so Nav2's speed is "
                 "unknown for it -- the transform is still going out",
    }

    def warn(now: float, what: str) -> None:
        if now - warned[what] >= WARN_EVERY_S:
            warned[what] = now
            node.get_logger().warn(
                f"odom_tf: refused a {what} from {cfg['odom_in_topic']} "
                f"{consequence[what]}. Logged at most every {WARN_EVERY_S:.0f} s.")

    def on_odom(msg: Odometry) -> None:
        stamp = node.get_clock().now()
        now = stamp.nanoseconds * 1e-9
        if now - last["t"] < period:
            return
        pq = msg.pose.pose
        pose = planar_pose(pq.position.x, pq.position.y,
                           pq.orientation.x, pq.orientation.y,
                           pq.orientation.z, pq.orientation.w)
        tw = msg.twist.twist
        twist = planar_twist(tw.linear.x, tw.linear.y, tw.angular.z)
        send_tf, send_odom = outputs_for(pose, twist)
        if not send_tf:
            # Bad pose: nothing goes out, and the decimation slot is NOT
            # consumed, so the next good sample goes out at once.
            warn(now, "pose")
            return
        # A good pose always sends the TF and consumes the slot, whatever the
        # twist (outputs_for: the TF never depended on the twist).
        last["t"] = now
        x, y, yaw = scaled.pose(*pose)
        qx, qy, qz, qw = yaw_quaternion(yaw)

        t = TransformStamped()
        # ⚠️ Stamped with THIS host's clock, never msg.header.stamp. The robot's
        # ROS clock is not wall time: measured 2026-11-09, /foot_odom/data is
        # stamped ~1.79e9 s before the Jetson's NTP-synced clock, i.e. near
        # 1970 -- it counts from about zero. The lidar stamps in real time. Mixed
        # in one TF tree, AMCL cannot find a transform for any scan and drops
        # every one ("timestamp ... earlier than all the data in the transform
        # cache"), so it never publishes a pose. Re-stamping on receipt costs a
        # few ms of latency, which is nothing at walking pace.
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = cfg["odom_frame"]
        t.child_frame_id = cfg["base_frame"]
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        bc.sendTransform(t)

        if not send_odom:
            warn(now, "twist")
            return
        o = Odometry()
        o.header.stamp = t.header.stamp      # the same instant as the TF
        o.header.frame_id = cfg["odom_frame"]
        o.child_frame_id = cfg["base_frame"]
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.orientation = t.transform.rotation
        # ⚠️ Assumes the robot reports twist in its body frame, as nav_msgs
        # specifies (child_frame_id). Unverified: if it is in the odom frame,
        # linear.x is wrong whenever the robot is not heading along odom's x.
        vx, vy, wz = scaled.twist(*twist)     # linear scaled, yaw rate not
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = vx, vy, wz
        # Covariances stay zero: no Nav2 server in this stack reads them.
        odom_pub.publish(o)

    node.create_subscription(Odometry, cfg["odom_in_topic"], on_odom, in_qos)
    node.get_logger().info(
        f"odom_tf: {cfg['odom_in_topic']} -> TF {cfg['odom_frame']}->{cfg['base_frame']} "
        f"and {cfg['odom_out_topic']}, planar (x, y, yaw), at {cfg['publish_hz']} Hz, "
        f"distance x{scaled.scale} (heading unscaled)")
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGINT / SIGTERM: launch, systemd and Ctrl-C all stop a node this
        # way, and Humble reports it by raising out of spin(). It is the
        # normal end of the node's life, not a fault.
        pass
    finally:
        node.destroy_node()
        # rclpy installs its own SIGINT/SIGTERM handler that already shuts the
        # context down; a second shutdown raises RCLError and makes a clean stop
        # read as a crash in every launch log.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
