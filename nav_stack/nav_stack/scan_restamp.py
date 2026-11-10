"""Republish the robot's own scans stamped with THIS host's clock.

The robot's /front_scan and /back_scan (frame base_footprint) carry the robot's
timestamps, which are not this host's: on 2026-11-10 they arrived ~7 s in the
Jetson's future, and the collision monitor failed every transform lookup
("extrapolation into the future") -- so its sources read stale and it held
the robot still. odom_tf re-stamps odometry the same way, for the same reason
(see its comment). Re-stamping on receipt costs a few ms of latency.

    /front_scan -> /front_scan_now,  /back_scan -> /back_scan_now

Deliberately dumb: the message is republished unchanged apart from the stamp.
"""
from __future__ import annotations

SUFFIX = "_now"


def restamped_topic(topic: str) -> str:
    """Where a re-stamped copy of `topic` is published."""
    return topic.rstrip("/") + SUFFIX


def main(argv=None) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan

    rclpy.init(args=argv)
    node = Node("scan_restamp")
    topics = node.declare_parameter("topics", ["/front_scan", "/back_scan"]).value

    # Best effort both ways: a sensor stream, and a reliable reader would not
    # match a best-effort writer (the silent no-match odom_tf warns about).
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=5)

    def relay(topic: str) -> None:
        pub = node.create_publisher(LaserScan, restamped_topic(topic), qos)

        def on_scan(msg: LaserScan) -> None:
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)

        node.create_subscription(LaserScan, topic, on_scan, qos)

    for topic in topics:
        relay(topic)
    node.get_logger().info(
        "scan_restamp: " + ", ".join(f"{t} -> {restamped_topic(t)}" for t in topics))

    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # the normal way launch, systemd and Ctrl-C stop a node
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
