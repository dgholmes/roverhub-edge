"""Read what the localiser evaluation needs from a rosbag2 (mcap), without ROS.

Uses the pure-Python `rosbags` package (pip install rosbags), so it runs on a
Windows desktop and on the Jetson alike. The Livox CustomMsg is decoded with
numpy straight from its CDR bytes (rosbags' generic decoder builds one Python
object per point: ~20k per frame, far too slow); `test_custom_msg_layout` in
the evaluation checks the two agree.

Extracted once into an .npz cache next to the outputs, because a 2.2 GB bag
takes a minute or two to walk.
"""
from __future__ import annotations

import math
import struct
from pathlib import Path

import numpy as np


def decode_custom_msg(raw: bytes):
    """(stamp_ns, timebase_ns, (N, 3) float32 xyz, (N,) uint8 tag, (N,) uint32 offset_ns)
    from a livox_ros_driver2/msg/CustomMsg in CDR (little endian)."""
    body = memoryview(raw)[4:]                 # encapsulation header
    sec, nsec = struct.unpack_from("<iI", body, 0)
    (flen,) = struct.unpack_from("<I", body, 8)
    pos = 12 + flen
    pos = (pos + 7) & ~7                       # uint64 timebase
    (timebase,) = struct.unpack_from("<Q", body, pos)
    pos += 8
    (point_num,) = struct.unpack_from("<I", body, pos)
    pos += 4 + 1 + 3                           # lidar_id, rsvd[3]
    pos = (pos + 3) & ~3
    (n,) = struct.unpack_from("<I", body, pos)
    pos += 4
    dt = np.dtype({"names": ["off", "x", "y", "z", "refl", "tag", "line"],
                   "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                   "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 20})
    buf = bytes(body[pos:])
    if len(buf) < n * 20:
        buf = buf + b"\0" * (n * 20 - len(buf))
    a = np.frombuffer(buf, dtype=dt, count=n)
    xyz = np.column_stack([a["x"], a["y"], a["z"]]).astype(np.float32)
    return sec * 1_000_000_000 + nsec, timebase, xyz, a["tag"].copy(), a["off"].copy()


def quat_yaw(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def extract(bag: Path, out: Path, every: int = 5, max_frames: int | None = None) -> Path:
    """Write `out` (.npz): every `every`-th lidar frame (xyz float32, ragged,
    with its stamp), all /Odometry, /foot_odom/data and /livox/imu samples."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_HUMBLE)
    frames, stamps, offsets = [], [], [0]
    odo, foot, imu = [], [], []
    with AnyReader([Path(bag)], default_typestore=ts) as r:
        conns = {c.topic: c for c in r.connections}
        want = [conns[t] for t in ("/livox/lidar", "/Odometry", "/foot_odom/data", "/livox/imu") if t in conns]
        k = 0
        for c, t, raw in r.messages(connections=want):
            if c.topic == "/livox/lidar":
                if k % every == 0 and (max_frames is None or len(stamps) < max_frames):
                    _, timebase, xyz, tag, _ = decode_custom_msg(raw)
                    frames.append(xyz)
                    stamps.append(timebase)
                    offsets.append(offsets[-1] + len(xyz))
                k += 1
                continue
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
            if c.topic in ("/Odometry", "/foot_odom/data"):
                p, q = m.pose.pose.position, m.pose.pose.orientation
                (odo if c.topic == "/Odometry" else foot).append((st, t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            else:
                a = m.linear_acceleration
                imu.append((st, t, a.x, a.y, a.z))
    np.savez(out, xyz=np.concatenate(frames), offsets=np.array(offsets), stamps=np.array(stamps, dtype=np.int64),
             odom=np.array(odo, dtype=np.float64), foot=np.array(foot, dtype=np.float64),
             imu=np.array(imu, dtype=np.float64))
    return out


def extract_stream(mcap_file: Path, out: Path, every: int = 5) -> Path:
    """As `extract`, for a single .mcap read front to back with the `mcap`
    package's StreamReader -- which also reads a file cut short (copied with
    `head -c`, or a recording that died), where rosbags needs the summary at
    the end. Stops cleanly at the first incomplete record."""
    from mcap.records import Channel, Message, Schema
    from mcap.stream_reader import StreamReader
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_HUMBLE)
    chans, schemas = {}, {}
    frames, stamps, offsets = [], [], [0]
    odo, foot, imu = [], [], []
    k = 0
    with open(mcap_file, "rb") as fh:
        try:
            for rec in StreamReader(fh, skip_magic=False, emit_chunks=False).records:
                if isinstance(rec, Schema):
                    schemas[rec.id] = rec.name
                elif isinstance(rec, Channel):
                    chans[rec.id] = (rec.topic, schemas.get(rec.schema_id))
                elif isinstance(rec, Message):
                    topic, typ = chans.get(rec.channel_id, (None, None))
                    if topic == "/livox/lidar":
                        if k % every == 0:
                            _, timebase, xyz, _, _ = decode_custom_msg(rec.data)
                            frames.append(xyz)
                            stamps.append(timebase)
                            offsets.append(offsets[-1] + len(xyz))
                        k += 1
                    elif topic in ("/Odometry", "/foot_odom/data", "/livox/imu"):
                        m = ts.deserialize_cdr(rec.data, typ)
                        st = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                        if topic == "/livox/imu":
                            a = m.linear_acceleration
                            imu.append((st, rec.log_time, a.x, a.y, a.z))
                        else:
                            p, q = m.pose.pose.position, m.pose.pose.orientation
                            (odo if topic == "/Odometry" else foot).append(
                                (st, rec.log_time, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        except Exception as e:  # a truncated file ends in a short read
            print(f"stopped reading at {type(e).__name__}: {e}")
    np.savez(out, xyz=np.concatenate(frames), offsets=np.array(offsets), stamps=np.array(stamps, dtype=np.int64),
             odom=np.array(odo, dtype=np.float64), foot=np.array(foot, dtype=np.float64),
             imu=np.array(imu, dtype=np.float64))
    return out


class Recording:
    """The cache, as arrays. Times are seconds since the first lidar frame."""

    def __init__(self, path: Path):
        z = np.load(path)
        self.xyz, self.offsets = z["xyz"], z["offsets"]
        self.t0 = int(z["stamps"][0])
        self.stamps = (z["stamps"] - self.t0) / 1e9
        self.odom = self._times(z["odom"])
        self.foot = self._times(z["foot"])
        self.imu = self._times(z["imu"])

    def _times(self, a: np.ndarray) -> np.ndarray:
        if len(a) == 0:
            return a
        a = a.copy()
        a[:, 0] = (a[:, 0] - self.t0) / 1e9
        return a

    def __len__(self):
        return len(self.stamps)

    def frame(self, i: int) -> np.ndarray:
        return self.xyz[self.offsets[i]:self.offsets[i + 1]].astype(np.float64)
