"""Flatten the Mid-360S cloud into a 360 degree LaserScan for AMCL.

WHY THIS EXISTS
---------------
AMCL's likelihood-field model matches a planar scan against the occupancy grid
`tools/map_prep/pcd_to_floorgrid.py` produces. The robot already publishes two
`LaserScan`s of its own -- `/front_scan` and `/back_scan` -- and they look like
exactly the right input. They are not.

    ⚠️ /front_scan is 73.8 degrees wide and reaches 3.5 m (measured
    2026-11-09, docs/research-notes/_inbox/2026-11-09-robot-ros2-graph-is-
    natively-usable.md). Two such scans leave large blind sides. AMCL would
    accept them, lock on, and localise CONFIDENTLY WRONG -- which is worse
    than not localising, because every interlock downstream believes the pose.

So localisation uses the lidar, which sees all the way round. This module is
the conversion, kept as a pure function over an (N, 3) array so the arithmetic
can be tested without a lidar, a robot, or ROS 2 installed.

THREE WAYS TO GET THIS SUBTLY WRONG
-----------------------------------
Each produces a scan that looks plausible in RViz and localises badly:

  * An empty bin reading 0.0. To AMCL that is an obstacle AT the sensor, not an
    absent reading. Empty bins must be infinity.
  * Clamping a point beyond range_max to range_max. That invents a wall at the
    sensor's horizon, all the way round, and AMCL will happily match the robot
    to the middle of any room.
  * Keeping points nearer than range_min. The lidar sees the robot's own back,
    so those are the backpack, not the room.

A fourth, from the data rather than the design: Livox emits NaN and inf for
returnless shots. Every NaN comparison is False, so an unguarded reduction
propagates one into a bin and that bin becomes NaN forever.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

TWO_PI = 2.0 * math.pi
FLOAT32 = 7  # sensor_msgs/PointField.FLOAT32


def xyz_from_pointcloud2(fields, data, point_step: int, n_points: int,
                         is_bigendian: bool) -> np.ndarray:
    """Pull x/y/z out of a PointCloud2 buffer as an (N, 3) float array.

    ⚠️ Not `sensor_msgs_py.point_cloud2.read_points_numpy`. That asserts every
    field in the cloud shares one datatype -- including fields nobody asked
    for -- and the Livox driver's PointXYZRTL mixes float32 x/y/z/intensity,
    uint8 tag and line, and a float64 timestamp. It crashed this node on the
    very first real frame (2026-11-09). A strided view over just the three
    fields needed is also the fastest way to read them.

    Takes the message's pieces rather than the message, so it is testable
    with no ROS 2 installed.
    """
    by_name = {f.name: f for f in fields}
    for axis in ("x", "y", "z"):
        if axis not in by_name:
            raise ValueError(f"cloud has no {axis!r} field")
        if by_name[axis].datatype != FLOAT32:
            raise ValueError(f"field {axis!r} is datatype {by_name[axis].datatype}; "
                             f"only float32 ({FLOAT32}) is supported")
    if n_points == 0:
        return np.zeros((0, 3))
    if len(data) < point_step * n_points:
        raise ValueError(f"buffer holds {len(data)} bytes, need {point_step * n_points} "
                         f"for {n_points} points of {point_step}")
    order = ">" if is_bigendian else "<"
    view = np.frombuffer(data, count=n_points, dtype=np.dtype({
        "names": ["x", "y", "z"],
        "formats": [order + "f4"] * 3,
        "offsets": [by_name[a].offset for a in ("x", "y", "z")],
        "itemsize": point_step,
    }))
    return np.column_stack([view["x"], view["y"], view["z"]]).astype(float)


def level_rotation(slope_x: float, slope_y: float) -> np.ndarray:
    """Rotation that levels a floor lying on z = slope_x*x + slope_y*y in the
    lidar's frame. Apply as `points @ R.T`.

    ⚠️ WHY: the lidar is mounted pitched ~5 degrees on the backpack. Measured
    2026-11-09 by fitting a plane to the sensor's own path on a flat floor:
    two surveys came out rigidly tilted about y by 4.7 and 5.6 degrees with a
    3 cm residual (docs/research-notes/_inbox/2026-11-09-survey2-clean-map-
    and-the-5-degree-tilt.md). Banding in the lidar's own frame then reads the
    floor a few metres ahead as a wall, and floats over real walls behind.

    Slopes rather than angles because they are what that measurement produces
    directly, which removes every sign convention from the hand-off: the floor
    normal is (-slope_x, -slope_y, 1), and this rotates it onto +z.
    """
    n = np.array([-slope_x, -slope_y, 1.0])
    n /= np.linalg.norm(n)
    axis = np.cross(n, np.array([0.0, 0.0, 1.0]))
    s = float(np.linalg.norm(axis))
    if s < 1e-12:
        return np.eye(3)
    k = axis / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    theta = math.atan2(s, float(n[2]))
    return np.eye(3) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


@dataclass(frozen=True)
class ScanArray:
    """The numbers a sensor_msgs/LaserScan needs, without depending on ROS 2."""

    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: tuple[float, ...]


def cloud_to_scan(
    points: Sequence[Sequence[float]] | np.ndarray,
    band_lo: float,
    band_hi: float,
    bins: int,
    range_max: float,
    range_min: float = 0.1,
    rotation: np.ndarray | None = None,
) -> ScanArray:
    """Project `points` (N x 3, sensor frame, metres) onto a full-turn scan.

    `rotation` (3 x 3, from `level_rotation`) is applied before anything else
    is decided, so the band is a slice parallel to the FLOOR rather than to a
    pitched sensor. The scan is then in a level frame at the lidar's position.

    Points are kept when `band_lo <= z <= band_hi` and their horizontal range
    falls within [`range_min`, `range_max`]; each angular bin reports the
    NEAREST surviving point, and bins with none report infinity.

    The band is how a 3-D lidar becomes a 2-D scan: take a horizontal slice at
    roughly the height the map was built from. Too thin and sparse returns
    leave gaps; too thick and the floor or a table top folds into the walls.
    """
    if bins <= 0:
        raise ValueError(f"bins must be positive, got {bins}")
    if band_hi < band_lo:
        raise ValueError(f"band_hi {band_hi} is below band_lo {band_lo}")
    if not (0.0 <= range_min < range_max):
        raise ValueError(f"need 0 <= range_min < range_max, got {range_min}, {range_max}")

    increment = TWO_PI / bins
    ranges = np.full(bins, math.inf, dtype=float)

    pts = np.asarray(points, dtype=float)
    if pts.size:
        if pts.ndim != 2 or pts.shape[1] != 3:
            raise ValueError(f"points must be N x 3, got shape {pts.shape}")

        # NaN/inf first: every later comparison against a NaN is False, so a
        # survivor would sail through the range filter and poison its bin.
        pts = pts[np.isfinite(pts).all(axis=1)]
        if rotation is not None:
            pts = pts @ np.asarray(rotation, dtype=float).T

    if pts.size:
        z = pts[:, 2]
        pts = pts[(z >= band_lo) & (z <= band_hi)]

    if pts.size:
        r = np.hypot(pts[:, 0], pts[:, 1])
        keep = (r >= range_min) & (r <= range_max)   # dropped, never clamped
        pts, r = pts[keep], r[keep]

    if pts.size:
        theta = np.arctan2(pts[:, 1], pts[:, 0])
        idx = ((theta + math.pi) / increment).astype(np.intp)
        # atan2 returns exactly +pi for a point on the -x axis, which indexes
        # one past the end. Clip rather than wrap: the two are the same bin
        # edge, and wrapping hides an out-of-range index that is a real bug.
        np.clip(idx, 0, bins - 1, out=idx)

        # Nearest-wins per bin. Sorting by (bin, range) and taking each bin's
        # first entry is the vectorised form of a scatter-min: np.minimum.at
        # is the obvious spelling and is an order of magnitude slower, which
        # matters at ~20k points and 10 Hz on a Jetson that is also running
        # Nav2, AMCL and the bridge.
        order = np.lexsort((r, idx))
        idx_s, r_s = idx[order], r[order]
        first = np.empty(idx_s.shape, dtype=bool)
        first[0] = True
        np.not_equal(idx_s[1:], idx_s[:-1], out=first[1:])
        ranges[idx_s[first]] = r_s[first]

    return ScanArray(
        angle_min=-math.pi,
        angle_max=-math.pi + bins * increment,
        angle_increment=increment,
        range_min=range_min,
        range_max=range_max,
        ranges=tuple(ranges.tolist()),
    )


def input_is_silent(last_rx: float, now: float, timeout_s: float) -> bool:
    """Whether no cloud has arrived for longer than `timeout_s`.

    `last_rx` is the time of the last cloud, or the node's start before the
    first one, so a driver still coming up gets the whole timeout. Both on one
    monotonic clock.
    """
    return now - last_rx > timeout_s


def main(argv=None) -> None:
    """ROS 2 entry point: /livox/lidar (PointCloud2) -> /scan (LaserScan).

    rclpy is imported HERE, not at module scope, so the pure function above
    stays importable -- and testable -- on a machine with no ROS 2 installed.

    ⚠️ Expects the driver's PointCloud2 output, i.e. `xfer_format: 0`. The
    MID360s launch file used for surveying publishes livox_ros_driver2/CustomMsg
    instead, because that is what FAST-LIO2 consumes. FAST-LIO2 is not running
    during navigation, so the nav launch file sets the PointCloud2 format; if
    this node reports no input, that parameter is the first thing to check.
    """
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan, PointCloud2

    rclpy.init(args=argv)
    node = Node("cloud_to_scan")
    p = node.declare_parameters("", [
        ("input_topic", "/livox/lidar"),
        ("output_topic", "/scan"),
        ("band_lo", 0.2),
        ("band_hi", 0.8),
        ("bins", 360),
        ("range_min", 0.3),
        ("range_max", 40.0),
        ("frame_id", ""),          # empty: keep the cloud's own frame
        # How the floor slopes in the LIDAR's frame, z = x*floor_slope_x +
        # y*floor_slope_y, as tilt.py measures it from a survey. 0, 0 = mounted
        # level. Non-zero levels every frame before banding, which puts the
        # scan in a frame that is NOT the lidar's -- so set frame_id to a level
        # frame at the lidar (nav.launch.py's livox_level) whenever these are.
        ("floor_slope_x", 0.0),
        ("floor_slope_y", 0.0),
    ])
    cfg = {x.name: x.value for x in p}
    slopes = (float(cfg["floor_slope_x"]), float(cfg["floor_slope_y"]))
    rotation = None if slopes == (0.0, 0.0) else level_rotation(*slopes)
    if rotation is not None and not cfg["frame_id"]:
        node.get_logger().warn(
            "levelling is on but frame_id is empty, so the level scan will be "
            "stamped with the PITCHED lidar frame -- set frame_id to a level frame")

    # A scan is a sensor stream: best effort, keep the newest. A reliable
    # reader here would also fail to match a best-effort driver, which is the
    # silent no-match that costs an afternoon every time.
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    pub = node.create_publisher(LaserScan, cfg["output_topic"], qos)

    import time

    rx = {"last": time.monotonic(), "seen": False}

    def on_cloud(msg: PointCloud2) -> None:
        rx["last"] = time.monotonic()
        rx["seen"] = True
        pts = xyz_from_pointcloud2(msg.fields, msg.data, msg.point_step,
                                   msg.width * msg.height, msg.is_bigendian)
        scan = cloud_to_scan(
            pts, band_lo=cfg["band_lo"], band_hi=cfg["band_hi"], bins=int(cfg["bins"]),
            range_max=cfg["range_max"], range_min=cfg["range_min"], rotation=rotation,
        )
        out = LaserScan()
        out.header = msg.header
        # Stamped with THIS host's clock, as odom_tf stamps odometry: the
        # lidar's stamps are not this host's (~7 s ahead on 2026-11-10), and a
        # scan from the future makes AMCL's transform lookups fail.
        out.header.stamp = node.get_clock().now().to_msg()
        if cfg["frame_id"]:
            out.header.frame_id = cfg["frame_id"]
        out.angle_min = scan.angle_min
        out.angle_max = scan.angle_max
        out.angle_increment = scan.angle_increment
        out.range_min = scan.range_min
        out.range_max = scan.range_max
        # scan_time/time_increment stay 0.0: the Mid-360 is non-repetitive, so
        # a per-beam time would be a fiction. AMCL does not use them.
        out.ranges = [float(r) for r in scan.ranges]
        pub.publish(out)

    node.create_subscription(PointCloud2, cfg["input_topic"], on_cloud, qos)

    # Input watchdog. Several times on 2026-11-10 this node went deaf: alive at
    # 1-3% CPU, receiving nothing, while the driver kept publishing and a NEW
    # PROCESS got every cloud. Recreating the subscription inside this process
    # did not help (31 attempts, nothing) -- the whole participant goes deaf --
    # so the node exits and nav.launch.py respawns it. AMCL meanwhile reads
    # nothing and the robot goes lost, which fails safe. Cause not yet known.
    timeout_s = 3.0
    # Until the first cloud, discovery on a busy host can take several seconds;
    # a 3 s limit there respawned healthy nodes in a loop on 2026-11-10.
    startup_s = 15.0

    def watchdog() -> None:
        limit = timeout_s if rx["seen"] else startup_s
        if input_is_silent(rx["last"], time.monotonic(), limit):
            node.get_logger().error(
                f"no {cfg['input_topic']} for {limit:.0f} s -- exiting so the "
                f"launch file respawns this node")
            raise SystemExit(1)

    node.create_timer(1.0, watchdog)
    node.get_logger().info(
        f"cloud_to_scan: {cfg['input_topic']} -> {cfg['output_topic']}, "
        f"band {cfg['band_lo']}-{cfg['band_hi']} m, {cfg['bins']} bins, "
        f"range {cfg['range_min']}-{cfg['range_max']} m")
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
