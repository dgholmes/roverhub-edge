"""base_link -> livox_level, from the live mount file (2026-11-16).

Replaces nav.launch.py's static_transform_publisher for the lidar. It
publishes on /tf_static (transient local, so a node started later still gets
it) the same transform that publisher did -- the launch arguments lidar_x /
lidar_y / lidar_z, no rotation -- until the bridge writes
~/.config/roverhub/lidar_mount.json; from then on the file's x, y, z and yaw,
plus the versioned scan frame AMCL needs (live_mount.py says why), re-read
within a second of every change. No restart.

Each message carries every transform this node owns, because /tf_static keeps
only the newest message per publisher: a late joiner must find both in it.
It republishes every REPUBLISH_S as well, which changes nothing for a node
that already has them.

The pure part -- which transforms, for which mount -- is `transforms_for`,
tested in tests/test_live_mount.py without ROS.
"""
from __future__ import annotations

import math
from typing import NamedTuple, Optional

from nav_stack.live_mount import POLL_S, Mount, MountWatcher, scan_frame_for

REPUBLISH_S = 10.0


class Transform(NamedTuple):
    parent: str
    child: str
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


def yaw_quaternion(yaw_rad: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


def transforms_for(file_mount: Optional[Mount], fallback: Mount, base_frame: str,
                   level_frame: str) -> list[Transform]:
    """What to publish: base_frame -> level_frame at the file's mount (x, y,
    z, yaw: the level frame has no roll or pitch -- cloud_to_scan levels the
    points), or at `fallback` (the launch arguments) without a file; and,
    with a file, level_frame -> its versioned scan frame, identity."""
    mount = file_mount if file_mount is not None else fallback
    out = [Transform(base_frame, level_frame, mount.x_m, mount.y_m, mount.z_m,
                     *yaw_quaternion(mount.yaw_rad))]
    versioned = scan_frame_for(level_frame, file_mount)
    if versioned != level_frame:
        out.append(Transform(level_frame, versioned, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0))
    return out


class MountTf:
    """The node's logic without ROS: `poll()` re-reads the file and, on a
    change, hands the new transforms to `publish` (and returns them);
    `republish()` hands over the current ones again."""

    def __init__(self, watcher: MountWatcher, fallback: Mount, publish, base_frame: str = "base_link",
                 level_frame: str = "livox_level") -> None:
        self.watcher, self.fallback, self._publish = watcher, fallback, publish
        self.base_frame, self.level_frame = base_frame, level_frame
        self.current: Optional[list[Transform]] = None

    def poll(self) -> Optional[list[Transform]]:
        mount, changed = self.watcher.poll()
        if not changed:
            return None
        self.current = transforms_for(mount, self.fallback, self.base_frame, self.level_frame)
        self._publish(self.current)
        return self.current

    def republish(self) -> None:
        if self.current is not None:
            self._publish(self.current)


def main(argv=None) -> None:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init(args=argv)
    node = Node("base_to_livox_level")
    p = node.declare_parameters("", [
        ("lidar_x", 0.0), ("lidar_y", 0.0), ("lidar_z", 0.0),
        ("base_frame", "base_link"), ("level_frame", "livox_level"),
        ("mount_file", ""),
    ])
    cfg = {x.name: x.value for x in p}
    fallback = Mount(float(cfg["lidar_x"]), float(cfg["lidar_y"]), float(cfg["lidar_z"]))
    broadcaster = StaticTransformBroadcaster(node)

    def publish(tfs) -> None:
        stamp = node.get_clock().now().to_msg()
        msgs = []
        for t in tfs:
            m = TransformStamped()
            m.header.stamp = stamp
            m.header.frame_id = t.parent
            m.child_frame_id = t.child
            m.transform.translation.x, m.transform.translation.y = t.x, t.y
            m.transform.translation.z = t.z
            r = m.transform.rotation
            r.x, r.y, r.z, r.w = t.qx, t.qy, t.qz, t.qw
            msgs.append(m)
        broadcaster.sendTransform(msgs)

    tf = MountTf(MountWatcher(cfg["mount_file"] or None), fallback, publish,
                 cfg["base_frame"], cfg["level_frame"])

    def poll() -> None:
        try:
            tfs = tf.poll()
        except Exception as exc:  # noqa: BLE001 -- a timer must never raise
            node.get_logger().error(f"mount re-read failed: {exc!r}")
            return
        if tfs is None:
            return
        w = tf.watcher
        if w.problem:
            node.get_logger().error(f"mount file NOT used: {w.problem}; "
                                    "publishing the launch arguments")
        main_tf = tfs[0]
        src = f"the mount file {w.path}" if w.mount is not None else "the launch arguments"
        node.get_logger().info(
            f"{main_tf.parent} -> {main_tf.child}: x {main_tf.x:.3f} y {main_tf.y:.3f} "
            f"z {main_tf.z:.3f} yaw {(w.mount.yaw_deg if w.mount else 0.0):.2f} deg, from {src}"
            + (f"; scan frame {tfs[1].child}" if len(tfs) > 1 else ""))

    poll()
    node.create_timer(POLL_S, poll)
    node.create_timer(REPUBLISH_S, tf.republish)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
