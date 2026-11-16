"""Read a FAST-LIO2 survey bag (rosbag2, MCAP) without ROS: lidar scans and poses.

What transient_filter.py needs from a survey is every lidar return together
with WHERE THE SENSOR WAS when it fired, in the same levelled frame as the
survey cloud. The merged .pcd FAST-LIO2 saves has the returns but not the
poses; the bag has both:

  /livox/lidar  livox_ros_driver2/msg/CustomMsg, ~10 Hz, ~20,000 points per
                scan, each with offset_time (ns after the scan's timebase)
  /Odometry     nav_msgs/Odometry, the pose of FAST-LIO2's IMU ("body") frame
                in camera_init, stamped at the END of each scan

A point fired at t = timebase + offset_time is taken to the world with the
body pose interpolated at t (linear position, slerp rotation): a robot turning
at 30 deg/s rotates 3 deg during one scan, 26 cm of sweep at 5 m, so one pose
per scan is not enough. The lidar sits in the body frame at LIDAR_IN_BODY
(FAST-LIO2's mid360.yaml extrinsic_T, extrinsic_R = identity; guide 12).
Finally the points are levelled with the same rotation level_pcd.py applies to
the cloud (`--level A B`).

Needs the `mcap` package (pip install mcap) -- only for read_scans(); the
CDR parser and the geometry are numpy and are tested without it. No rosbags,
no ROS: a CustomMsg is parsed straight from its CDR bytes with one numpy view,
which is what makes 100 million points readable in a minute.
"""
from __future__ import annotations

import math
import struct
from pathlib import Path
from typing import Dict, Iterator, Optional, Tuple

import numpy as np

LIDAR_TOPIC = "/livox/lidar"
ODOM_TOPIC = "/Odometry"
# FAST-LIO2 mid360.yaml mapping.extrinsic_T: the lidar's origin in the IMU
# (body) frame. extrinsic_R is identity. Guide 12 says it is the original
# Mid-360's figure, unconfirmed for the Mid-360S; 3 cm off moves a ray's start
# by 3 cm, under a voxel.
LIDAR_IN_BODY = (-0.011, -0.02329, 0.04412)
# FAST-LIO2's preprocess.blind: closer returns are the robot or its handler.
BLIND_M = 0.5

# One CustomPoint in CDR: offset_time u32, x y z f32, reflectivity tag line u8,
# then 1 byte of padding so the next element's u32 is 4-aligned: 20 bytes.
POINT_DTYPE = np.dtype({"names": ["offset_time", "x", "y", "z", "reflectivity", "tag", "line"],
                        "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                        "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 20})


def _align(offset: int, n: int) -> int:
    return (offset + n - 1) // n * n


def parse_custom_msg(data: bytes) -> Tuple[int, "np.ndarray"]:
    """(timebase ns, structured points array) from a CustomMsg's CDR bytes.

    Layout, offsets relative to the CDR body (after the 4-byte encapsulation
    header): header.stamp (i32 sec, u32 nsec), header.frame_id (u32 length
    incl. NUL, bytes), timebase u64 (8-aligned), point_num u32, lidar_id u8,
    rsvd u8[3], points (u32 count, then count x 20-byte CustomPoint, the
    first 4-aligned). Little-endian only (encapsulation 0x0001), which is
    what every ROS 2 on x86 or ARM writes.
    """
    if len(data) < 4 or data[1] != 0x01:
        raise ValueError("not little-endian CDR (encapsulation {!r})".format(bytes(data[:4])))
    body = memoryview(data)[4:]
    off = 8                                             # stamp
    (strlen,) = struct.unpack_from("<I", body, off)
    off += 4 + strlen
    off = _align(off, 8)
    timebase, point_num = struct.unpack_from("<QI", body, off)
    off += 8 + 4 + 1 + 3
    off = _align(off, 4)
    (count,) = struct.unpack_from("<I", body, off)
    off += 4
    if count != point_num:
        raise ValueError("point_num {} but {} points in the sequence".format(point_num, count))
    # The last element may lack its trailing pad byte.
    need = count * POINT_DTYPE.itemsize - (1 if count else 0)
    if len(body) - off < need:
        raise ValueError("CustomMsg truncated: {} points need {} bytes, {} left".format(
            count, need, len(body) - off))
    if count == 0:
        return timebase, np.zeros(0, POINT_DTYPE)
    raw = bytes(body[off:off + count * POINT_DTYPE.itemsize])
    if len(raw) < count * POINT_DTYPE.itemsize:
        raw = raw + b"\x00" * (count * POINT_DTYPE.itemsize - len(raw))
    return timebase, np.frombuffer(raw, dtype=POINT_DTYPE, count=count)


def parse_odometry(data: bytes) -> Tuple[int, "np.ndarray", "np.ndarray"]:
    """(stamp ns, position (3,), quaternion x y z w (4,)) from nav_msgs/Odometry CDR."""
    if len(data) < 4 or data[1] != 0x01:
        raise ValueError("not little-endian CDR")
    body = memoryview(data)[4:]
    sec, nsec = struct.unpack_from("<iI", body, 0)
    off = 8
    (strlen,) = struct.unpack_from("<I", body, off)     # header.frame_id
    off += 4 + strlen
    off = _align(off, 4)
    (strlen,) = struct.unpack_from("<I", body, off)     # child_frame_id
    off += 4 + strlen
    off = _align(off, 8)
    values = struct.unpack_from("<7d", body, off)       # pose.pose position + orientation
    return sec * 1_000_000_000 + nsec, np.array(values[:3]), np.array(values[3:])


def keep_mask(points: "np.ndarray", blind_m: float = BLIND_M) -> "np.ndarray":
    """FAST-LIO2's own filter for a Livox scan: first or second return only
    (tag bits 4-5 = 00 or 01), not the zero point, at least blind_m away."""
    tag_ok = (points["tag"] & 0x30) <= 0x10
    r2 = points["x"].astype(np.float64) ** 2 + points["y"] ** 2 + points["z"] ** 2
    return tag_ok & (r2 >= blind_m * blind_m) & np.isfinite(r2)


# --------------------------------------------------------------------------
# geometry
# --------------------------------------------------------------------------

def level_rotation(a: float, b: float) -> "np.ndarray":
    """The rotation level_pcd.py applies for the plane z = a*x + b*y + c: its
    normal onto +z (Rodrigues about normal x ez). Same arithmetic as
    roverhub-edge/scripts/survey/export_track.py level_rotation()."""
    n = np.array([-a, -b, 1.0])
    n /= np.linalg.norm(n)
    ez = np.array([0.0, 0.0, 1.0])
    axis = np.cross(n, ez)
    s = np.linalg.norm(axis)
    c = float(n @ ez)
    if s < 1e-12:
        return np.eye(3)
    k = axis / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    theta = math.atan2(s, c)
    return np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * (K @ K)


def quat_to_matrix(q: "np.ndarray") -> "np.ndarray":
    """(..., 4) quaternions x y z w (any norm) to (..., 3, 3) rotation matrices."""
    q = np.asarray(q, dtype=np.float64)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1),
    ], -2)


def slerp(q0: "np.ndarray", q1: "np.ndarray", s: "np.ndarray") -> "np.ndarray":
    """Row-wise slerp between (N, 4) quaternions at fractions (N,)."""
    q0 = q0 / np.linalg.norm(q0, axis=-1, keepdims=True)
    q1 = q1 / np.linalg.norm(q1, axis=-1, keepdims=True)
    dot = np.sum(q0 * q1, axis=-1)
    q1 = np.where(dot[:, None] < 0, -q1, q1)
    dot = np.abs(dot)
    theta = np.arccos(np.clip(dot, -1.0, 1.0))
    small = theta < 1e-6
    sin_t = np.where(small, 1.0, np.sin(theta))
    w0 = np.where(small, 1.0 - s, np.sin((1.0 - s) * theta) / sin_t)
    w1 = np.where(small, s, np.sin(s * theta) / sin_t)
    out = w0[:, None] * q0 + w1[:, None] * q1
    return out / np.linalg.norm(out, axis=-1, keepdims=True)


class Trajectory:
    """Body poses (stamps ns, positions, quaternions) and their interpolation."""

    def __init__(self, stamps: "np.ndarray", positions: "np.ndarray", quats: "np.ndarray"):
        order = np.argsort(stamps, kind="stable")
        self.stamps = np.asarray(stamps, dtype=np.int64)[order]
        self.positions = np.asarray(positions, dtype=np.float64)[order]
        self.quats = np.asarray(quats, dtype=np.float64)[order]
        if len(self.stamps) < 2:
            raise ValueError("need at least two poses")

    def covers(self, t: int) -> bool:
        return bool(self.stamps[0] <= t <= self.stamps[-1])

    def at(self, t: "np.ndarray") -> Tuple["np.ndarray", "np.ndarray"]:
        """(positions (N, 3), rotation matrices (N, 3, 3)) at times t (ns,
        int64), clamped to the first/last pose outside the covered span."""
        t = np.clip(np.asarray(t, dtype=np.int64), self.stamps[0], self.stamps[-1])
        hi = np.clip(np.searchsorted(self.stamps, t, side="right"), 1, len(self.stamps) - 1)
        lo = hi - 1
        span = (self.stamps[hi] - self.stamps[lo]).astype(np.float64)
        s = np.where(span > 0, (t - self.stamps[lo]) / np.where(span > 0, span, 1.0), 0.0)
        pos = self.positions[lo] + s[:, None] * (self.positions[hi] - self.positions[lo])
        return pos, quat_to_matrix(slerp(self.quats[lo], self.quats[hi], s))


def scan_to_world(points: "np.ndarray", timebase: int, traj: Trajectory,
                  level: "np.ndarray",
                  lidar_in_body: Tuple[float, float, float] = LIDAR_IN_BODY,
                  per_point: bool = True) -> Tuple["np.ndarray", "np.ndarray"]:
    """(endpoints (N, 3), ray origins (N, 3)) of one scan's points in the
    levelled frame. per_point=False uses one pose per scan (its middle)."""
    local = np.stack([points["x"], points["y"], points["z"]], axis=1).astype(np.float64)
    local = local + np.asarray(lidar_in_body)
    if per_point:
        t = timebase + points["offset_time"].astype(np.int64)
        pos, rot = traj.at(t)
        world = np.einsum("nij,nj->ni", rot, local) + pos
        origin = np.einsum("nij,j->ni", rot, np.asarray(lidar_in_body)) + pos
    else:
        mid = timebase + int(points["offset_time"].max() // 2) if len(points) else timebase
        pos, rot = traj.at(np.array([mid]))
        world = local @ rot[0].T + pos[0]
        origin = np.broadcast_to(rot[0] @ np.asarray(lidar_in_body) + pos[0], world.shape)
    return world @ level.T, np.asarray(origin) @ level.T


def scan_pose(points: "np.ndarray", timebase: int, traj: Trajectory, level: "np.ndarray",
              lidar_in_body: Tuple[float, float, float] = LIDAR_IN_BODY
              ) -> Tuple["np.ndarray", "np.ndarray"]:
    """(position (3,), rotation (3, 3)) of the LIDAR at mid-scan in the
    levelled frame: rotation @ v takes a lidar-frame vector to the world."""
    mid = timebase + (int(points["offset_time"].max() // 2) if len(points) else 0)
    pos, rot = traj.at(np.array([mid]))
    rotation = level @ rot[0]
    position = level @ (rot[0] @ np.asarray(lidar_in_body) + pos[0])
    return position, rotation


# --------------------------------------------------------------------------
# the bag
# --------------------------------------------------------------------------

def _reader(path: Path):
    try:
        from mcap.reader import make_reader
    except ImportError:  # pragma: no cover - the message is the point
        raise SystemExit("reading a bag needs the mcap package:  pip install mcap") from None
    return make_reader


def read_trajectory(bag: Path, topic: str = ODOM_TOPIC) -> Trajectory:
    make_reader = _reader(bag)
    stamps, positions, quats = [], [], []
    with open(bag, "rb") as handle:
        for _schema, _channel, message in make_reader(handle).iter_messages(topics=[topic]):
            stamp, pos, quat = parse_odometry(message.data)
            stamps.append(stamp)
            positions.append(pos)
            quats.append(quat)
    if len(stamps) < 2:
        raise SystemExit("{} has fewer than two {} messages".format(bag, topic))
    return Trajectory(np.array(stamps), np.array(positions), np.array(quats))


def read_scans(bag: Path, traj: Trajectory, level: "np.ndarray",
               topic: str = LIDAR_TOPIC, blind_m: float = BLIND_M,
               every: int = 1, limit: Optional[int] = None,
               counts: Optional[Dict[str, int]] = None
               ) -> Iterator[Tuple[int, "np.ndarray", "np.ndarray", "np.ndarray"]]:
    """Yields (scan index, endpoints (N, 3), lidar position (3,), lidar
    rotation (3, 3)) per lidar scan, in the levelled frame, filtered by
    keep_mask(). Endpoints are deskewed (a pose per point); the position and
    rotation are the lidar's at mid-scan, what the scan is seen from. Scans outside the
    trajectory's time span are skipped (FAST-LIO2 publishes its first pose
    after its first scans). `counts` (if given) receives scans/points read,
    kept and skipped -- the cross-check against the bag's own point_num."""
    make_reader = _reader(bag)
    tally = counts if counts is not None else {}
    for key in ("scans", "scans_used", "scans_outside_trajectory", "points", "points_kept"):
        tally.setdefault(key, 0)
    index = -1
    with open(bag, "rb") as handle:
        for _schema, _channel, message in make_reader(handle).iter_messages(topics=[topic]):
            index += 1
            if limit is not None and index >= limit:
                break
            timebase, points = parse_custom_msg(message.data)
            tally["scans"] += 1
            tally["points"] += len(points)
            if index % every:
                continue
            end = timebase + (int(points["offset_time"].max()) if len(points) else 0)
            if not (traj.covers(timebase) and traj.covers(end)):
                tally["scans_outside_trajectory"] += 1
                continue
            points = points[keep_mask(points, blind_m)]
            tally["scans_used"] += 1
            tally["points_kept"] += len(points)
            if len(points) == 0:
                continue
            ends, _origins = scan_to_world(points, timebase, traj, level)
            position, rotation = scan_pose(points, timebase, traj, level)
            yield index, ends, position, rotation
