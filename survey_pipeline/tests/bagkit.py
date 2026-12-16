"""Synthetic surveys for the tests: a room, a lidar walking through it, the
rosbag2 MCAP it would record, and the FAST-LIO2 map it would save.

The scene and the ray tracer (Box, room_walls, trace, directions, walk,
there_and_back) are the root repo's tools/map_prep/test_transient_filter.py
helpers, copied (the root tests are not in this repo). `custom_msg_cdr` is
built with numpy instead of a struct loop, so a 120-scan bag takes a second.

The survey is recorded in a RAW frame pitched by `pitch_deg` about y, the way
FAST-LIO2 bakes the lidar's mount pitch into its map (4.84 deg on the
2026-11-09 office survey). The robot's body is level in the true world, so
in the raw frame its orientation is that pitch; a lidar return's local
coordinates are then simply (true end - true lidar origin).

Beside the lidar and FAST-LIO2, a survey records (both on by default):
  - /livox/imu at 20 Hz, reading +g "up" in the raw frame, i.e. P @ (0, 0, g),
    so levelling the take from it has the mount pitch to undo;
  - /foot_odom/data at 20 Hz, the robot's leg odometry: the true walk scaled by
    `leg_scale` (the legs read ~0.88x short, 2026-11-11) in a frame of its own
    (yawed LEG_FRAME_YAW_DEG, starting at the origin). Its log_time is on the
    Jetson clock and its header stamps on the robot's own clock, offset by
    `leg_clock_offset_ns` -- as on the real robot, where they read like uptime.
`runaway_from` (a scan index) makes the recorded /Odometry run away from that
scan on, at RUNAWAY_M_PER_S along RUNAWAY_DIR, the way FAST-LIO2 did on 11-18.
The lidar scans and the map are unchanged by it.
`drift_z_m_per_s` / `drift_pitch_deg_per_s` make FAST-LIO2 drift the way it has
no loop closure to stop: from the first scan on, the recorded /Odometry AND the
map are moved by D(t) -- a pitch of drift_pitch_deg_per_s * t about the raw
frame's y axis, then a rise of drift_z_m_per_s * t -- while the scans stay true.
Each pose's neighbours move with it, so the path is locally right and globally
bent: walked out and back, the return leg's floor is drawn above the first's.
`drift_window_s` (start, end) lets it drift only then -- "walked off, drifted,
came back" -- so the places walked twice are drawn crisply, just apart.
"""
from __future__ import annotations

import math
import struct
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

SENSOR_Z = 0.45
RAYS = 12000
LIDAR_IN_BODY = (-0.011, -0.02329, 0.04412)
SCAN_NS = 100_000_000
T0_NS = 1_794_215_441_000_000_000
# The legs and the IMU publish every SIDE_NS (20 Hz).
SIDE_NS = 50_000_000
GRAVITY = 9.81
LEG_FRAME_YAW_DEG = 25.0
LEG_Z = 0.3
RUNAWAY_M_PER_S = 3.0
RUNAWAY_DIR = (0.6, 0.0, -0.8)
# A replay bag's receive clock: an hour after the survey.
REPLAY_CLOCK_NS = T0_NS + 3600 * 1_000_000_000


class Box:
    def __init__(self, lo, hi, scans=None, name=""):
        self.lo = np.asarray(lo, dtype=float)
        self.hi = np.asarray(hi, dtype=float)
        self.scans = scans
        self.name = name

    def present(self, scan):
        return self.scans is None or self.scans(scan)


def room_walls(length=12.0, width=6.0, height=2.6, t=0.1):
    return [Box((0, -t, 0), (length, 0, height), name="wall"),
            Box((0, width, 0), (length, width + t, height), name="wall"),
            Box((-t, 0, 0), (0, width, height), name="wall"),
            Box((length, 0, 0), (length + t, width, height), name="wall")]


def trace(origin, directions, boxes, max_range=40.0):
    best = np.full(len(directions), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / directions
        for box in boxes:
            t1 = (box.lo - origin) * inv
            t2 = (box.hi - origin) * inv
            near = np.nanmax(np.minimum(t1, t2), axis=1)
            far = np.nanmin(np.maximum(t1, t2), axis=1)
            hit = (far >= near) & (far > 0)
            t = np.where(near > 0, near, far)
            best = np.where(hit & (t < best), t, best)
        down = directions[:, 2] < 0
        t_floor = np.where(down, -origin[2] / directions[:, 2], np.inf)
        best = np.minimum(best, t_floor)
    ok = best <= max_range
    return origin + directions[ok] * best[ok, None]


def directions(rng, n=RAYS):
    az = rng.uniform(-math.pi, math.pi, n)
    el = np.radians(rng.uniform(-7.0, 52.0, n))
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)


def walk(x0, x1, y, n):
    return np.stack([np.linspace(x0, x1, n), np.full(n, y)], axis=1)


def there_and_back(n=120, y=1.5):
    half = n // 2
    return np.concatenate([walk(1.0, 11.0, y, half), walk(11.0, 1.0, y, n - half)])


def crossing_people(first=15, last=35, x=6.0):
    """A person crossing the room at `x` while the robot walks out, one box per scan."""
    people = []
    for scan in range(first, last):
        y = 5.5 - (scan - first) * 0.25
        people.append(Box((x, y - 0.15, 0.0), (x + 0.4, y + 0.15, 1.7),
                          scans=lambda s, s0=scan: s == s0, name="person"))
    return people


def pitch(deg: float) -> np.ndarray:
    a = math.radians(deg)
    return np.array([[math.cos(a), 0.0, math.sin(a)], [0.0, 1.0, 0.0],
                     [-math.sin(a), 0.0, math.cos(a)]])


def yaw_matrix(deg: float) -> np.ndarray:
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0],
                     [0.0, 0.0, 1.0]])


def quat_from_matrix(R: np.ndarray) -> Tuple[float, float, float, float]:
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = (R[2, 1] - R[1, 2]) / (4 * w)
    y = (R[0, 2] - R[2, 0]) / (4 * w)
    z = (R[1, 0] - R[0, 1]) / (4 * w)
    return x, y, z, w


# --------------------------------------------------------------------------
# CDR
# --------------------------------------------------------------------------

POINT_DTYPE = np.dtype({"names": ["offset_time", "x", "y", "z", "reflectivity", "tag", "line"],
                        "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                        "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 20})


def _cdr_string(s: str) -> bytes:
    raw = s.encode() + b"\x00"
    return struct.pack("<I", len(raw)) + raw


def custom_msg_cdr(timebase: int, local: np.ndarray, frame_id: str = "livox_frame") -> bytes:
    body = bytearray(struct.pack("<iI", timebase // 10**9, timebase % 10**9))
    body += _cdr_string(frame_id)
    while len(body) % 8:
        body.append(0)
    body += struct.pack("<QIB3B", timebase, len(local), 1, 0, 0, 0)
    while len(body) % 4:
        body.append(0)
    body += struct.pack("<I", len(local))
    points = np.zeros(len(local), POINT_DTYPE)
    points["x"], points["y"], points["z"] = local[:, 0], local[:, 1], local[:, 2]
    points["reflectivity"] = 50
    body += points.tobytes()
    return b"\x00\x01\x00\x00" + bytes(body)


def odometry_cdr(stamp: int, position, quat) -> bytes:
    body = bytearray(struct.pack("<iI", stamp // 10**9, stamp % 10**9))
    body += _cdr_string("camera_init")
    while len(body) % 4:
        body.append(0)
    body += _cdr_string("body")
    while len(body) % 8:
        body.append(0)
    body += struct.pack("<7d", *position, *quat)
    body += bytes(36 * 8)                       # pose covariance (not read)
    return b"\x00\x01\x00\x00" + bytes(body)


def imu_cdr(stamp: int, accel, gyro=(0.0, 0.0, 0.0), frame_id: str = "livox_frame") -> bytes:
    """sensor_msgs/Imu: header, orientation (4d) + covariance (9d), angular
    velocity (3d) + covariance (9d), linear acceleration (3d) + covariance (9d)."""
    body = bytearray(struct.pack("<iI", stamp // 10**9, stamp % 10**9))
    body += _cdr_string(frame_id)
    while len(body) % 8:
        body.append(0)
    body += struct.pack("<4d", 0.0, 0.0, 0.0, 1.0) + bytes(9 * 8)
    body += struct.pack("<3d", *gyro) + bytes(9 * 8)
    body += struct.pack("<3d", *accel) + bytes(9 * 8)
    return b"\x00\x01\x00\x00" + bytes(body)


# --------------------------------------------------------------------------
# MCAP writing (the subset rosbag2 writes)
# --------------------------------------------------------------------------

MAGIC = b"\x89MCAP0\r\n"


def _rec(opcode: int, content: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(content)) + content


def _s(text: str) -> bytes:
    raw = text.encode()
    return struct.pack("<I", len(raw)) + raw


def write_mcap(path: Path, messages: Sequence[Tuple[str, str, int, bytes]], chunk_size: int = 1 << 20,
               compression: str = "", footer: bool = True) -> None:
    """messages: (topic, type, log_time ns, cdr bytes) in order. Chunked like
    rosbag2 (schemas and channels inside the chunks, before their messages)."""
    topics = {}
    out = bytearray(MAGIC)
    out += _rec(0x01, _s("ros2") + _s("survey_pipeline tests"))
    chunk = bytearray()
    start = end = None

    def flush():
        nonlocal chunk, start, end
        if not chunk:
            return
        content = struct.pack("<QQQI", start or 0, end or 0, len(chunk), 0) + _s(compression)
        content += struct.pack("<Q", len(chunk)) + bytes(chunk)
        out.extend(_rec(0x06, content))
        chunk, start, end = bytearray(), None, None

    seq = 0
    for topic, kind, log_time, data in messages:
        if topic not in topics:
            sid = cid = len(topics) + 1
            topics[topic] = cid
            chunk += _rec(0x03, struct.pack("<H", sid) + _s(kind) + _s("ros2msg") + _s(""))
            chunk += _rec(0x04, struct.pack("<HH", cid, sid) + _s(topic) + _s("cdr")
                          + struct.pack("<I", 0))
        seq += 1
        chunk += _rec(0x05, struct.pack("<HIQQ", topics[topic], seq, log_time, log_time) + data)
        start = log_time if start is None else start
        end = log_time
        if len(chunk) >= chunk_size:
            flush()
    flush()
    if footer:
        out += _rec(0x0F, struct.pack("<I", 0))
        out += _rec(0x02, struct.pack("<QQI", 0, 0, 0))
        out += MAGIC
    Path(path).write_bytes(bytes(out))


def add_statistics(path: Path, message_start_time: int) -> None:
    """Give a footer-terminated file written by write_mcap a summary holding
    one Statistics record (message_start_time as given), with the footer
    pointing at it -- what rosbag2 writes when it stops cleanly."""
    data = bytearray(Path(path).read_bytes())
    tail = 9 + 20 + len(MAGIC)
    assert data[-len(MAGIC):] == MAGIC and data[-tail] == 0x02, "write_mcap(footer=True) first"
    body = data[:-tail]
    summary_start = len(body)
    stats = struct.pack("<QHIIIIQQ", 1, 0, 0, 0, 0, 0, message_start_time, message_start_time)
    stats += struct.pack("<I", 0)                 # channel_message_counts: empty map
    body += _rec(0x0B, stats)
    body += _rec(0x02, struct.pack("<QQI", summary_start, 0, 0))
    body += MAGIC
    Path(path).write_bytes(bytes(body))


def write_metadata(bag_dir: Path, counts: dict) -> None:
    lines = ["rosbag2_bagfile_information:", "  version: 5", "  storage_identifier: mcap",
             "  message_count: {}".format(sum(counts.values())), "  topics_with_message_count:"]
    for topic, n in counts.items():
        lines += ["    - topic_metadata:", "        name: {}".format(topic),
                  "        type: x/msg/Y", "        serialization_format: cdr",
                  "        offered_qos_profiles: \"\"", "      message_count: {}".format(n)]
    lines.append("  compression_format: \"\"")
    (bag_dir / "metadata.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_pcd(path: Path, xyz: np.ndarray, with_intensity: bool = True) -> None:
    """A binary PCD like FAST-LIO2's (x y z plus an extra field)."""
    xyz = np.asarray(xyz, dtype=np.float32)
    if with_intensity:
        data = np.zeros(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("i", "<f4")])
        data["x"], data["y"], data["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        fields, size, typ, cnt = "x y z intensity", "4 4 4 4", "F F F F", "1 1 1 1"
    else:
        data = xyz
        fields, size, typ, cnt = "x y z", "4 4 4", "F F F", "1 1 1"
    header = ("# .PCD v0.7 - test\nVERSION 0.7\nFIELDS {}\nSIZE {}\nTYPE {}\nCOUNT {}\n"
              "WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n").format(
                  fields, size, typ, cnt, n=len(xyz))
    with open(path, "wb") as handle:
        handle.write(header.encode("ascii"))
        handle.write(np.ascontiguousarray(data).tobytes())


class Survey:
    """A recorded synthetic survey: what the bag and the map hold."""

    def __init__(self, boxes: List[Box], path_xy: np.ndarray, pitch_deg: float = 4.0,
                 seed: int = 0, rays: int = RAYS, legs: bool = True, leg_scale: float = 0.88,
                 leg_clock_offset_ns: int = -1_794_214_000_000_000_000,
                 runaway_from: Optional[int] = None, imu: bool = True,
                 leg_log_shift_ns: int = 0, drift_z_m_per_s: float = 0.0,
                 drift_pitch_deg_per_s: float = 0.0,
                 drift_window_s: Tuple[float, float] = (0.0, math.inf)):
        self.P = pitch(pitch_deg)
        self.drift_window_s = drift_window_s
        self.drift_z_m_per_s = drift_z_m_per_s
        self.drift_pitch_deg_per_s = drift_pitch_deg_per_s
        self.pitch_deg = pitch_deg
        rng = np.random.default_rng(seed)
        L = np.asarray(LIDAR_IN_BODY)
        self.scans = []          # (timebase, local (N, 3), raw ends (N, 3))
        self.poses = []          # (stamp, raw position, quat), as recorded (runaway and all)
        self.clean_poses = []    # the same without the runaway: what a good re-run finds
        quat = quat_from_matrix(self.P)
        away = np.asarray(RUNAWAY_DIR) * RUNAWAY_M_PER_S
        for i, (x, y) in enumerate(path_xy):
            origin = np.array([x, y, SENSOR_Z])
            ends = trace(origin, directions(rng, rays), [b for b in boxes if b.present(i)])
            local = ends - origin
            stamp = T0_NS + i * SCAN_NS
            self.scans.append((stamp, local, ends @ self.P.T))
            clean = self.P @ (origin - L)
            self.clean_poses.append((stamp, clean, quat))
            drift_s = 0.0 if runaway_from is None else max(0, i - runaway_from) * SCAN_NS / 1e9
            D, rise = self.drift(i)
            self.poses.append((stamp, D @ clean + rise + away * drift_s,
                               quat_from_matrix(D @ self.P)))
        self.boxes = boxes
        self.path_xy = np.asarray(path_xy, dtype=float).reshape(-1, 2)
        self.legs = legs
        self.leg_scale = leg_scale
        self.leg_clock_offset_ns = leg_clock_offset_ns
        self.runaway_from = runaway_from
        self.imu = imu
        self.leg_log_shift_ns = leg_log_shift_ns

    def drift(self, scan: int) -> Tuple[np.ndarray, np.ndarray]:
        """(rotation, rise) of the drift at a scan: drifted = rotation @ raw + rise."""
        start, end = self.drift_window_s
        t = min(max(scan * SCAN_NS / 1e9, start), end) - start
        return (pitch(self.drift_pitch_deg_per_s * t),
                np.array([0.0, 0.0, self.drift_z_m_per_s * t]))

    def _side_times(self) -> range:
        """20 Hz over the scans' time span, as offsets in ns from T0_NS."""
        return range(0, (len(self.path_xy) - 1) * SCAN_NS + 1, SIDE_NS)

    def leg_messages(self) -> List[Tuple[str, str, int, bytes]]:
        """/foot_odom/data at 20 Hz: log_time on the Jetson clock (2 ms after
        the moment it describes), header stamps on the robot's own clock."""
        if not self.legs or len(self.path_xy) == 0:
            return []
        R = yaw_matrix(LEG_FRAME_YAW_DEG)
        quat = quat_from_matrix(R)
        index = np.arange(len(self.path_xy))
        out = []
        for t_ns in self._side_times():
            at = t_ns / SCAN_NS
            xy = np.array([np.interp(at, index, self.path_xy[:, 0]),
                           np.interp(at, index, self.path_xy[:, 1])])
            rel = self.leg_scale * (R[:2, :2] @ (xy - self.path_xy[0]))
            log_time = T0_NS + t_ns + 2_000_000 + self.leg_log_shift_ns
            out.append(("/foot_odom/data", "nav_msgs/msg/Odometry", log_time,
                        odometry_cdr(log_time + self.leg_clock_offset_ns,
                                     (rel[0], rel[1], LEG_Z), quat)))
        return out

    def imu_messages(self) -> List[Tuple[str, str, int, bytes]]:
        """/livox/imu at 20 Hz: still, reading +g up in the raw (pitched) frame."""
        if not self.imu or len(self.path_xy) == 0:
            return []
        accel = self.P @ np.array([0.0, 0.0, GRAVITY])
        return [("/livox/imu", "sensor_msgs/msg/Imu", T0_NS + t_ns + 1_000_000,
                 imu_cdr(T0_NS + t_ns, accel)) for t_ns in self._side_times()]

    def messages(self) -> List[Tuple[str, str, int, bytes]]:
        out = []
        for (stamp, local, _), (pstamp, pos, quat) in zip(self.scans, self.poses, strict=True):
            out.append(("/livox/lidar", "livox_ros_driver2/msg/CustomMsg", stamp,
                        custom_msg_cdr(stamp, local)))
            out.append(("/Odometry", "nav_msgs/msg/Odometry", pstamp + 1,
                        odometry_cdr(pstamp, pos, quat)))
        out += self.leg_messages() + self.imu_messages()
        # In receive order, as rosbag2 writes them (stable: a scan stays before its pose).
        return sorted(out, key=lambda m: m[2])

    def map_cloud(self, every: int = 1) -> np.ndarray:
        """FAST-LIO2's map: the raw-frame returns of every `every`th scan,
        without the blind zone (as FAST-LIO2 filters), drawn where the drifted
        path put them."""
        clouds = []
        for i, (_, local, raw) in enumerate(self.scans):
            if i % every:
                continue
            keep = np.einsum("ij,ij->i", local, local) >= 0.25
            D, rise = self.drift(i)
            clouds.append(raw[keep] @ D.T + rise)
        return np.concatenate(clouds)

    def write(self, survey_dir: Path, map_every: int = 1, metadata: bool = True,
              footer: bool = True) -> Path:
        bag = survey_dir / "bag"
        bag.mkdir(parents=True)
        messages = self.messages()
        write_mcap(bag / "bag_0.mcap", messages, footer=footer)
        if metadata:
            counts: dict = {}
            for topic, _, _, _ in messages:
                counts[topic] = counts.get(topic, 0) + 1
            write_metadata(bag, counts)
        write_pcd(survey_dir / "map.pcd", self.map_cloud(map_every))
        return survey_dir


def make_survey(root: Path, survey_id: str = "srv-test", people: bool = True,
                pitch_deg: float = 4.0, n: int = 120, rays: int = RAYS,
                extra: Optional[Iterable[Box]] = None, legs: bool = True,
                leg_scale: float = 0.88, leg_clock_offset_ns: int = -1_794_214_000_000_000_000,
                runaway_from: Optional[int] = None, imu: bool = True,
                leg_log_shift_ns: int = 0, path_xy: Optional[np.ndarray] = None,
                drift_z_m_per_s: float = 0.0, drift_pitch_deg_per_s: float = 0.0,
                drift_window_s: Tuple[float, float] = (0.0, math.inf), **kwargs) -> Tuple[Path, Survey]:
    """The default room walked there and back over n scans (or along
    `path_xy`, one point per scan), drifting as Survey says. leg_log_shift_ns
    moves the legs' receive times (a leg clock that never overlaps the take).
    kwargs go to Survey.write (map_every, metadata, footer)."""
    boxes = room_walls() + [Box((4.0, 4.0, 0.0), (5.6, 4.8, 0.75), name="desk")]
    if people:
        boxes += crossing_people()
    boxes += list(extra or [])
    survey = Survey(boxes, there_and_back(n) if path_xy is None else path_xy,
                    pitch_deg=pitch_deg, rays=rays, legs=legs,
                    leg_scale=leg_scale, leg_clock_offset_ns=leg_clock_offset_ns,
                    runaway_from=runaway_from, imu=imu, leg_log_shift_ns=leg_log_shift_ns,
                    drift_z_m_per_s=drift_z_m_per_s,
                    drift_pitch_deg_per_s=drift_pitch_deg_per_s,
                    drift_window_s=drift_window_s)
    directory = root / survey_id
    survey.write(directory, **kwargs)
    return directory, survey


def write_replay_bag(bag_dir: Path, survey: Survey, first: int, last: int,
                     frame_yaw_deg: float = 0.0, rate: float = 1.0) -> Path:
    """A hand-run replay's recording: /Odometry only, for scans first..last
    (inclusive), as a FAST-LIO2 started at scan `first` would publish it -- in
    a frame of its own that starts at the origin, yawed frame_yaw_deg about
    the raw frame's vertical (P @ z, so gravity in it still reads P @ g, as the
    original bag's IMU says). Header stamps stay on the survey's Jetson clock
    (a bag replay keeps the scans' stamps); log_time is on a later clock, the
    poses spread by 1/rate. It uses the CLEAN poses: a re-run that does not
    run away. Returns the bag directory."""
    bag_dir = Path(bag_dir)
    bag_dir.mkdir(parents=True)
    Q = survey.P @ yaw_matrix(frame_yaw_deg) @ survey.P.T
    poses = survey.clean_poses[first:last + 1]
    stamp0, p0, _ = poses[0]
    quat = quat_from_matrix(Q @ survey.P)
    out = []
    for stamp, pos, _ in poses:
        log_time = REPLAY_CLOCK_NS + int(round((stamp - stamp0) / rate)) + 1_000_000
        out.append(("/Odometry", "nav_msgs/msg/Odometry", log_time,
                    odometry_cdr(stamp, Q @ (pos - p0), quat)))
    write_mcap(bag_dir / "{}_0.mcap".format(bag_dir.name), out)
    write_metadata(bag_dir, {"/Odometry": len(out)})
    return bag_dir
