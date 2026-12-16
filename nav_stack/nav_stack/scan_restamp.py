"""Republish the robot's own scans stamped with THIS host's clock.

The robot's /front_scan and /back_scan (frame base_footprint) carry the robot's
timestamps, which are not this host's: on 2026-11-10 they arrived ~7 s in the
Jetson's future, and the collision monitor failed every transform lookup
("extrapolation into the future") -- so its sources read stale and it held
the robot still. odom_tf re-stamps odometry the same way, for the same reason
(see its comment). Re-stamping on receipt costs a few ms of latency.

    /front_scan -> /front_scan_now,  /back_scan -> /back_scan_now

Deliberately dumb: the message is republished unchanged apart from the stamp --
except, with `crossings_file` set (0.0.59, short flights), that beams ending on
a reviewed crossing flight are dropped while the robot is near it
(crossing_mask.scan_keep): the robot's own scans have no height, so a riser
would otherwise mark the local costmap and stop the walk at the steps.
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
    # Short flights (0.0.59, crossing_mask.py): beams ending on a reviewed
    # flight are dropped while the robot is near it. Empty: unchanged relay.
    crossings_file = node.declare_parameter("crossings_file", "").value
    crossings_floor = int(node.declare_parameter("crossings_floor", 0).value)
    mask = None
    if crossings_file:
        import math

        import numpy as np
        import tf2_ros
        from rclpy.time import Time

        from nav_stack import crossing_mask
        buf = tf2_ros.Buffer()
        mask = {"file": crossing_mask.CrossingFile(crossings_file, crossings_floor), "tf": buf,
                "listener": tf2_ros.TransformListener(buf, node, spin_thread=True)}

    def drop_flight_beams(msg) -> None:
        """Set to +inf (no return) every beam ending on a crossable flight's
        box, only near it (crossing_mask.scan_keep). Never raises."""
        try:
            flights = mask["file"].flights()
            if not flights:
                return
            t = mask["tf"].lookup_transform("map", msg.header.frame_id, Time())
            tr, q = t.transform.translation, t.transform.rotation
            ranges = np.asarray(msg.ranges, dtype=float)
            angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
            ok = np.isfinite(ranges)
            xy = np.column_stack((np.where(ok, ranges, 0.0) * np.cos(angles),
                                  np.where(ok, ranges, 0.0) * np.sin(angles)))
            xy = crossing_mask.transform_xy(xy, tr.x, tr.y, crossing_mask.yaw_of((q.x, q.y, q.z, q.w)))
            keep = crossing_mask.scan_keep(xy, (tr.x, tr.y), flights) | ~ok
            if not keep.all():
                msg.ranges = [float(r) if k else math.inf for r, k in zip(ranges, keep, strict=True)]
        except Exception:  # noqa: BLE001 -- no pose, no file: the scan as it came
            return

    # Best effort both ways: a sensor stream, and a reliable reader would not
    # match a best-effort writer (the silent no-match odom_tf warns about).
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=5)

    def relay(topic: str) -> None:
        pub = node.create_publisher(LaserScan, restamped_topic(topic), qos)

        def on_scan(msg: LaserScan) -> None:
            msg.header.stamp = node.get_clock().now().to_msg()
            if mask is not None:
                drop_flight_beams(msg)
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
