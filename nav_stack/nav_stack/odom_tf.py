"""Broadcast odom -> base_link from /foot_odom/data.

The robot publishes foot odometry at 200 Hz but does not broadcast the matching
transform. Nav2's whole frame convention rests on two joints -- map -> odom from
localisation, odom -> base_link from odometry -- so without this node the tree
has a hole at exactly the joint AMCL exists to correct, and nothing localises.

Deliberately dumb: it republishes the pose it is given and nothing else. Any
smoothing or filtering here would fight AMCL, which is already estimating the
error in this transform.
"""
from __future__ import annotations


def main(argv=None) -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import TransformBroadcaster

    rclpy.init(args=argv)
    node = Node("odom_tf")
    p = node.declare_parameters("", [
        ("odom_topic", "/foot_odom/data"),
        ("odom_frame", "odom"),
        ("base_frame", "base_link"),
        ("publish_hz", 50.0),   # 200 Hz of TF is more than any consumer needs
    ])
    cfg = {x.name: x.value for x in p}
    bc = TransformBroadcaster(node)
    last = {"t": 0.0}
    period = 1.0 / float(cfg["publish_hz"])

    # ⚠️ BEST_EFFORT. The robot writes /foot_odom/data best-effort, and a
    # RELIABLE reader does not match a BEST_EFFORT writer -- rclpy logs the
    # mismatch once and then receives nothing, forever, on a healthy link.
    # Measured 2026-11-09; it reads as a dead robot.
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=10)

    def on_odom(msg: Odometry) -> None:
        stamp = node.get_clock().now()
        now = stamp.nanoseconds * 1e-9
        if now - last["t"] < period:
            return
        last["t"] = now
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
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        bc.sendTransform(t)

    node.create_subscription(Odometry, cfg["odom_topic"], on_odom, qos)
    node.get_logger().info(
        f"odom_tf: {cfg['odom_topic']} -> {cfg['odom_frame']}->{cfg['base_frame']} "
        f"at {cfg['publish_hz']} Hz")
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
