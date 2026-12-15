"""Loop closure for a survey: take FAST-LIO2's drift out where the walk came back.

FAST-LIO2 has no loop closure. Over a long walk its path drifts -- metres of
height across the COEX hall on 2026-12-15 -- and a walk that comes back
through a place it already mapped draws that place twice: two floors, or one
bent floor. This redraws the map from the recording with the drift taken out
where the walk itself proves it, in four steps (design: docs/guides/
29-survey-loop-closure.md):

  1. keyframes: the path FAST-LIO2 published (the rebuild's when one kept up,
     else the live one -- sources.choose()), one pose every KEYFRAME_M or
     KEYFRAME_DEG; each keeps the scans around it, deskewed and voxelised, in
     its own frame (FAST-LIO2 is right over a few metres, only not over a
     few hundred);
  2. revisits: two keyframes at least min_gap_m of walking apart and within
     radius_m of each other in LEVELLED x,y -- height ignored, because height
     is what drifted. Each is registered (small_gicp GICP, coarse then fine,
     from the odometry's guess and from the same guess with the height
     difference removed) and kept only if the clouds really overlap
     (min_overlap of the points within INLIER_M, RMSE under max_rmse_m) and
     the height it moves is under max_height_change_m -- a revisit on another
     floor is not this floor drawn twice;
  3. a pose graph (GTSAM, Levenberg-Marquardt): FAST-LIO2's relative poses
     between consecutive keyframes, loose in height, roll and pitch, tight in
     x, y and yaw (where it drifts and where it does not), and the loops.
     Loops whose residual stays over max_residual_m / max_residual_deg are
     dropped one at a time, worst first, and the graph solved again;
  4. every /Odometry pose takes its keyframes' correction (interpolated in
     time), written to pipeline/loopclosed/odometry/ as an /Odometry bag in
     the same RAW frame as FAST-LIO2's -- the server levels it, as ever -- and
     the map is redrawn from the bag's scans along it ->
     pipeline/loopclosed/map.pcd.

It refuses -- loopclosed.json says why, and nothing else is written -- when
the walk never comes back, when no revisit matches, or when the loops left
disagree with each other. `python -m survey_pipeline process DIR --source
loopclosed` then uses the result; nothing uses it unless asked by name.

Needs small_gicp and gtsam (requirements-loopclose.txt), imported only here
and only when this runs: neither is on the robot (nothing is pip-installed on
the device by hand), so this is a laptop or server step for now.
"""
from __future__ import annotations

import math
import shutil
import struct
import sys
import time
from collections import OrderedDict
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Sequence, Tuple

import numpy as np

from . import legs_check, mcap_lite, sources
from .common import PipelineError

LIDAR_TOPIC = "/livox/lidar"
IMU_TOPIC = "/livox/imu"
ODOM_TOPIC = "/Odometry"
ODOM_TYPE = "nav_msgs/msg/Odometry"
INLIER_M = 0.25
COARSE_CORRESPONDENCE_M = 2.0
FINE_CORRESPONDENCE_M = 0.5
# Pose-graph sigmas, per edge, in GTSAM's Pose3 tangent order (roll, pitch,
# yaw rad; x, y, z m) in the keyframe's own frame. Odometry: loose where
# FAST-LIO2 drifts (height, roll, pitch), tight where it does not.
ODOMETRY_SIGMAS = (math.radians(0.3), math.radians(0.3), math.radians(0.1), 0.02, 0.02, 0.05)
LOOP_SIGMAS = (math.radians(0.3), math.radians(0.3), math.radians(0.3), 0.03, 0.03, 0.03)
PRUNE_ROUNDS = 20
FLUSH_POINTS = 4_000_000
# A keyframe's raw points are voxelised whenever this many are waiting: a
# robot standing still for minutes adds scans to one keyframe all that time.
KEYFRAME_FLUSH_POINTS = 1_000_000
SUBMAP_CACHE = 64
MAX_LOOPS_LISTED = 200


@dataclass(frozen=True)
class Options:
    keyframe_m: float = 1.0           # a keyframe every this much walking...
    keyframe_deg: float = 15.0        # ...or this much turning
    neighbours: int = 2               # keyframes either side in a registration submap
    submap_voxel_m: float = 0.2
    min_gap_m: float = 15.0           # walking between two places before they are a revisit
    radius_m: float = 3.0             # levelled x,y distance to try a revisit
    max_height_change_m: float = 3.0  # more than this is another floor, not drift
    min_overlap: float = 0.5
    max_rmse_m: float = 0.06         # point-to-plane
    max_residual_m: float = 0.25
    max_residual_deg: float = 2.0
    min_loops: int = 1
    cloud_voxel_m: float = 0.1        # the redrawn map's voxel


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _log(text: str) -> None:
    print(text, file=sys.stderr, flush=True)


def backends():
    """(small_gicp, gtsam), or a PipelineError naming what to install."""
    missing = []
    try:
        import small_gicp
    except ImportError:
        small_gicp, missing = None, missing + ["small_gicp"]
    try:
        import gtsam
    except ImportError:
        gtsam, missing = None, missing + ["gtsam"]
    if missing:
        raise PipelineError(
            "loop closure needs {} (not in the bridge's venv, and not installed on the robot): "
            "run it on a laptop or server, in a venv made with `pip install -r "
            "survey_pipeline/requirements-loopclose.txt`".format(" and ".join(missing)))
    return small_gicp, gtsam


# --------------------------------------------------------------------------
# geometry (numpy)
# --------------------------------------------------------------------------

def matrix_to_quat(R: np.ndarray) -> np.ndarray:
    """(3, 3) rotation to a unit quaternion x y z w (w >= 0)."""
    m = np.asarray(R, dtype=np.float64)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return -q if q[3] < 0 else q


def _quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _slerp(q0: np.ndarray, q1: np.ndarray, s: np.ndarray) -> np.ndarray:
    q0 = q0 / np.linalg.norm(q0, axis=-1, keepdims=True)
    q1 = q1 / np.linalg.norm(q1, axis=-1, keepdims=True)
    dot = np.sum(q0 * q1, axis=-1)
    q1 = np.where(dot[:, None] < 0, -q1, q1)
    theta = np.arccos(np.clip(np.abs(dot), -1.0, 1.0))
    small = theta < 1e-6
    sin_t = np.where(small, 1.0, np.sin(theta))
    w0 = np.where(small, 1.0 - s, np.sin((1.0 - s) * theta) / sin_t)
    w1 = np.where(small, s, np.sin(s * theta) / sin_t)
    out = w0[:, None] * q0 + w1[:, None] * q1
    return out / np.linalg.norm(out, axis=-1, keepdims=True)


def pose_matrix(position, quat) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _quat_to_matrix(quat)
    T[:3, 3] = position
    return T


def _inverse(T: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return out


def _angle_deg(R: np.ndarray) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def select_keyframes(positions: np.ndarray, quats: np.ndarray, every_m: float,
                     every_deg: float) -> np.ndarray:
    """Indices of the poses kept as keyframes: the first, then one whenever the
    path has moved every_m or turned every_deg since the last, and the last."""
    picked = [0]
    last_p = positions[0]
    last_R = _quat_to_matrix(quats[0])
    for k in range(1, len(positions)):
        R = _quat_to_matrix(quats[k])
        if (np.linalg.norm(positions[k] - last_p) >= every_m
                or _angle_deg(last_R.T @ R) >= every_deg):
            picked.append(k)
            last_p, last_R = positions[k], R
    if picked[-1] != len(positions) - 1:
        picked.append(len(positions) - 1)
    return np.array(picked, dtype=np.int64)


def _horizontal_basis(up: np.ndarray) -> np.ndarray:
    up = np.asarray(up, dtype=np.float64) / np.linalg.norm(up)
    helper = np.array([1.0, 0.0, 0.0]) if abs(up[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(up, helper)
    e1 /= np.linalg.norm(e1)
    return np.stack([e1, np.cross(up, e1)])


def find_candidates(positions: np.ndarray, up: np.ndarray, min_gap_m: float,
                    radius_m: float) -> List[Tuple[int, int]]:
    """(i, j), i < j: keyframe j is a revisit of keyframe i -- the nearest
    earlier keyframe within radius_m in levelled x,y (height ignored) with at
    least min_gap_m of walking between them."""
    positions = np.asarray(positions, dtype=np.float64)
    if len(positions) < 2:
        return []
    xy = positions @ _horizontal_basis(up).T
    steps = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    walked = np.concatenate([[0.0], np.cumsum(steps)])
    pairs = []
    for j in range(1, len(positions)):
        earlier = np.nonzero(walked[j] - walked[:j] >= min_gap_m)[0]
        if len(earlier) == 0:
            continue
        d = np.linalg.norm(xy[earlier] - xy[j], axis=1)
        best = int(np.argmin(d))
        if d[best] <= radius_m:
            pairs.append((int(earlier[best]), j))
    return pairs


def correct_trajectory(stamps: np.ndarray, positions: np.ndarray, quats: np.ndarray,
                       keyframes: np.ndarray, original: Sequence[np.ndarray],
                       optimised: Sequence[np.ndarray]) -> Tuple[np.ndarray, np.ndarray]:
    """Every pose moved by its keyframes' correction (optimised @ original^-1),
    interpolated in time between the two keyframes around it (translation
    linearly, rotation by slerp), held before the first and after the last."""
    stamps = np.asarray(stamps, dtype=np.int64)
    kf_t = stamps[np.asarray(keyframes)]
    deltas = [o @ _inverse(a) for a, o in zip(original, optimised, strict=True)]
    d_t = np.array([d[:3, 3] for d in deltas])
    d_q = np.array([matrix_to_quat(d[:3, :3]) for d in deltas])
    hi = np.clip(np.searchsorted(kf_t, stamps, side="right"), 1, max(1, len(kf_t) - 1))
    lo = hi - 1
    if len(kf_t) == 1:
        hi = lo
    span = (kf_t[hi] - kf_t[lo]).astype(np.float64)
    s = np.clip(np.where(span > 0, (stamps - kf_t[lo]) / np.where(span > 0, span, 1.0), 0.0),
                0.0, 1.0)
    trans = d_t[lo] + s[:, None] * (d_t[hi] - d_t[lo])
    rot_q = _slerp(d_q[lo], d_q[hi], s)
    out_p = np.empty_like(np.asarray(positions, dtype=np.float64))
    out_q = np.empty((len(stamps), 4))
    for k in range(len(stamps)):
        R = _quat_to_matrix(rot_q[k])
        out_p[k] = R @ positions[k] + trans[k]
        out_q[k] = matrix_to_quat(R @ _quat_to_matrix(quats[k]))
    return out_p, out_q


def voxel_first(points: np.ndarray, voxel: float) -> np.ndarray:
    """One point per voxel (the first)."""
    if len(points) == 0:
        return points
    keys = np.floor(points / voxel).astype(np.int64)
    keys = ((keys[:, 0] + (1 << 20)) << 42) | ((keys[:, 1] + (1 << 20)) << 21) | (keys[:, 2] + (1 << 20))
    _, first = np.unique(keys, return_index=True)
    return points[np.sort(first)]


# --------------------------------------------------------------------------
# the bag
# --------------------------------------------------------------------------

def odometry_cdr(stamp: int, position, quat, frame_id: str = "camera_init",
                 child_frame_id: str = "body") -> bytes:
    """nav_msgs/Odometry as CDR: header, child_frame_id, pose (7 doubles and a
    zero covariance), twist (6 doubles and a zero covariance)."""
    def string(text: str) -> bytes:
        raw = text.encode() + b"\x00"
        return struct.pack("<I", len(raw)) + raw

    body = bytearray(struct.pack("<iI", stamp // 10**9, stamp % 10**9))
    body += string(frame_id)
    while len(body) % 4:
        body.append(0)
    body += string(child_frame_id)
    while len(body) % 8:
        body.append(0)
    body += struct.pack("<7d", *[float(v) for v in position], *[float(v) for v in quat])
    body += bytes(36 * 8) + bytes(6 * 8) + bytes(36 * 8)
    return b"\x00\x01\x00\x00" + bytes(body)


def write_odometry_bag(bag_dir: Path, stamps: np.ndarray, positions: np.ndarray,
                       quats: np.ndarray) -> Path:
    """An /Odometry bag (directory, .mcap and metadata.yaml) of these poses,
    log_time = stamp. Returns the .mcap."""
    bag_dir = Path(bag_dir)
    bag_dir.mkdir(parents=True, exist_ok=True)
    name = "{}_0.mcap".format(bag_dir.name)
    stamps = [int(s) for s in stamps]
    quats = np.asarray(quats, dtype=np.float64)
    quats = quats / np.linalg.norm(quats, axis=1, keepdims=True)
    count = mcap_lite.write_messages(
        bag_dir / name, ODOM_TOPIC, ODOM_TYPE,
        ((s, odometry_cdr(s, p, q)) for s, p, q in zip(stamps, positions, quats, strict=True)))
    mcap_lite.write_metadata(bag_dir, name, ODOM_TOPIC, ODOM_TYPE, count, stamps[0],
                             stamps[-1] - stamps[0])
    return bag_dir / name


def gravity_up(bag_file: Path, seconds: float = legs_check.IMU_REST_S) -> Optional[np.ndarray]:
    """"Up" in FAST-LIO2's raw frame: the IMU's mean acceleration over the
    first `seconds` (the robot stands still as a survey starts), as
    legs_check levels with it. None when the bag has no /livox/imu."""
    accs = []
    first = None
    with open(bag_file, "rb") as handle:
        for _s, _c, message in mcap_lite.Reader(handle).iter_messages(topics=[IMU_TOPIC]):
            try:
                stamp, acc = legs_check.parse_imu_acc(message.data)
            except (ValueError, struct.error):
                continue
            first = stamp if first is None else first
            if stamp - first > seconds * 1e9:
                break
            accs.append(acc)
    if len(accs) < 5:
        return None
    up = np.mean(np.array(accs, dtype=np.float64), axis=0)
    norm = np.linalg.norm(up)
    return up / norm if norm > 0 else None


def _scans(bag_file: Path, traj, sb) -> Iterator[Tuple[int, np.ndarray]]:
    """(mid-scan time ns, deskewed points in FAST-LIO2's raw frame) per lidar
    scan the path covers -- survey_bag's own reading, with the time kept."""
    identity = np.eye(3)
    with open(bag_file, "rb") as handle:
        for _s, _c, message in mcap_lite.Reader(handle).iter_messages(topics=[LIDAR_TOPIC]):
            timebase, points = sb.parse_custom_msg(message.data)
            if len(points) == 0:
                continue
            end = timebase + int(points["offset_time"].max())
            if not (traj.covers(timebase) and traj.covers(end)):
                continue
            points = points[sb.keep_mask(points)]
            if len(points) == 0:
                continue
            world, _ = sb.scan_to_world(points, timebase, traj, identity)
            yield (timebase + end) // 2, world


def keyframe_clouds(bag_file: Path, traj, sb, kf_index: np.ndarray, kf_poses: List[np.ndarray],
                    voxel: float) -> List[np.ndarray]:
    """Each keyframe's scans (those nearer in time to it than to any other),
    in the keyframe's own frame, voxelised. One pass over the bag, holding
    one keyframe's raw points at a time."""
    kf_t = traj.stamps[kf_index]
    bounds = (kf_t[:-1] + kf_t[1:]) // 2
    clouds: List[np.ndarray] = [np.zeros((0, 3)) for _ in kf_index]
    current, pending, waiting = -1, [], 0

    def close(k):
        if k >= 0 and pending:
            inv = _inverse(kf_poses[k])
            pts = np.concatenate(pending)
            clouds[k] = voxel_first(pts @ inv[:3, :3].T + inv[:3, 3], voxel).astype(np.float32)

    for t, world in _scans(bag_file, traj, sb):
        k = int(np.searchsorted(bounds, t, side="right"))
        if k != current:
            close(current)
            pending = []
            if len(clouds[k]):      # back to a closed keyframe (a scan out of order)
                pending.append(clouds[k] @ kf_poses[k][:3, :3].T + kf_poses[k][:3, 3])
            current = k
            waiting = 0
        pending.append(world)
        waiting += len(world)
        if waiting >= KEYFRAME_FLUSH_POINTS:     # standing still: keep it bounded
            close(current)
            pending = [clouds[current] @ kf_poses[current][:3, :3].T + kf_poses[current][:3, 3]]
            waiting = len(pending[0])
    close(current)
    return clouds


# --------------------------------------------------------------------------
# registration and the graph (small_gicp, gtsam)
# --------------------------------------------------------------------------

def _submap(k: int, clouds: List[np.ndarray], poses: List[np.ndarray], n: int,
            voxel: float) -> np.ndarray:
    inv = _inverse(poses[k])
    parts = []
    for m in range(max(0, k - n), min(len(clouds), k + n + 1)):
        if len(clouds[m]):
            rel = inv @ poses[m]
            parts.append(clouds[m].astype(np.float64) @ rel[:3, :3].T + rel[:3, 3])
    return voxel_first(np.concatenate(parts), voxel) if parts else np.zeros((0, 3))


def register(small_gicp, target: np.ndarray, source: np.ndarray, seeds: Sequence[np.ndarray],
             voxel: float) -> Tuple[np.ndarray, float, float]:
    """(T target<-source, overlap, rmse m): GICP from each seed, coarse then
    fine, the best by overlap (the share of source points within INLIER_M of
    the target), then the lower RMSE. The RMSE is point-to-PLANE (the target's
    normal at the nearest point), so it measures the fit, not the two clouds'
    voxel sampling: point-to-point is ~0.12 m for a perfect fit at 0.2 m voxels."""
    cloud = small_gicp.PointCloud(target)
    tree = small_gicp.KdTree(cloud)
    small_gicp.estimate_normals(cloud, tree, num_neighbors=10)
    normals = np.asarray(cloud.normals())[:, :3]
    best = (np.eye(4), -1.0, float("inf"))
    for seed in seeds:
        coarse = small_gicp.align(target, source, seed, registration_type="GICP",
                                  downsampling_resolution=voxel * 2,
                                  max_correspondence_distance=COARSE_CORRESPONDENCE_M,
                                  max_iterations=40)
        fine = small_gicp.align(target, source, coarse.T_target_source,
                                registration_type="GICP", downsampling_resolution=voxel,
                                max_correspondence_distance=FINE_CORRESPONDENCE_M,
                                max_iterations=40)
        T = np.asarray(fine.T_target_source)
        moved = source @ T[:3, :3].T + T[:3, 3]
        idx, d2 = tree.batch_nearest_neighbor_search(moved)
        idx = np.asarray(idx, dtype=np.int64).reshape(-1)
        d = np.sqrt(np.asarray(d2, dtype=np.float64).reshape(-1))
        inside = (d < INLIER_M) & (idx >= 0)
        overlap = float(inside.mean()) if len(d) else 0.0
        if inside.any():
            offsets = moved[inside] - target[idx[inside]]
            plane = np.einsum("ij,ij->i", offsets, normals[idx[inside]])
            rmse = float(np.sqrt(np.mean(plane ** 2)))
        else:
            rmse = float("inf")
        if (overlap, -rmse) > (best[1], -best[2]):
            best = (T, overlap, rmse)
    return best


def optimise(gtsam, poses: List[np.ndarray], loops: List[Tuple[int, int, np.ndarray]]
             ) -> List[np.ndarray]:
    """The keyframe poses after the pose graph: FAST-LIO2's relative poses
    and the loops, the first keyframe held where it is."""
    graph = gtsam.NonlinearFactorGraph()
    values = gtsam.Values()
    odometry = gtsam.noiseModel.Diagonal.Sigmas(np.array(ODOMETRY_SIGMAS))
    loop = gtsam.noiseModel.Diagonal.Sigmas(np.array(LOOP_SIGMAS))
    graph.add(gtsam.PriorFactorPose3(0, gtsam.Pose3(poses[0]),
                                     gtsam.noiseModel.Diagonal.Sigmas(np.full(6, 1e-6))))
    for k, T in enumerate(poses):
        values.insert(k, gtsam.Pose3(T))
        if k:
            graph.add(gtsam.BetweenFactorPose3(k - 1, k, gtsam.Pose3(_inverse(poses[k - 1]) @ T),
                                               odometry))
    for i, j, T in loops:
        graph.add(gtsam.BetweenFactorPose3(i, j, gtsam.Pose3(T), loop))
    params = gtsam.LevenbergMarquardtParams()
    params.setMaxIterations(100)
    result = gtsam.LevenbergMarquardtOptimizer(graph, values, params).optimize()
    return [np.asarray(result.atPose3(k).matrix()) for k in range(len(poses))]


def loop_residual(poses: List[np.ndarray], i: int, j: int, T: np.ndarray) -> Tuple[float, float]:
    """(m, deg) between the loop's measured relative pose and the poses'."""
    err = _inverse(T) @ _inverse(poses[i]) @ poses[j]
    return float(np.linalg.norm(err[:3, 3])), _angle_deg(err[:3, :3])


def _height_mismatch(poses: List[np.ndarray], i: int, j: int, T: np.ndarray, up: np.ndarray) -> float:
    """How far apart in height the same place is drawn: keyframe j where
    the poses put it, against where the registration puts it from i."""
    return float(abs(up @ (poses[j][:3, 3] - (poses[i] @ T)[:3, 3])))


def _stats(values: Sequence[float], unit: str) -> Dict[str, float]:
    if not values:
        return {}
    arr = np.asarray(values, dtype=np.float64)
    return {"median_" + unit: round(float(np.median(arr)), 4),
            "max_" + unit: round(float(arr.max()), 4)}


# --------------------------------------------------------------------------
# the run
# --------------------------------------------------------------------------

def _fingerprint(bag_file: Path, odometry_file: Path, options: Options) -> dict:
    out: Dict[str, object] = {"options": asdict(options)}
    for key, path in (("bag", bag_file), ("odometry", odometry_file)):
        st = Path(path).stat()
        out[key] = [str(path), st.st_size, int(st.st_mtime)]
    return out


def _refuse(survey_dir: Path, record: dict, why: str) -> dict:
    record.update(used=None, why=why, finished_at=_now())
    folder = sources.loopclosed_dir(survey_dir)
    for name in (sources.LOOPCLOSED_MAP, sources.LOOPCLOSED_ODOMETRY):
        path = folder / name
        if path.is_dir():
            shutil.rmtree(path)
        elif path.exists():
            path.unlink()
    sources.write_loop_record(survey_dir, record)
    _log("loop closure refused: " + why)
    return record


def loop_close(survey_dir: Path, options: Optional[Options] = None, fresh: bool = False) -> dict:
    """Close the loops of one survey; returns (and writes) loopclosed.json.
    `used` is "loopclosed" when it worked, None with `why` when refused.
    Raises PipelineError when it cannot run at all (no bag, no libraries)."""
    from .map_prep import load

    options = options or Options()
    survey_dir = Path(survey_dir).expanduser()
    if not survey_dir.is_dir():
        raise PipelineError("there is no survey recording at {}".format(survey_dir))
    small_gicp, gtsam = backends()
    started = time.time()
    _bag_dir, bag_file = sources.find_lidar_bag(survey_dir)
    base = sources.choose(survey_dir, bag_file)
    fingerprint = _fingerprint(bag_file, base.odometry_file, options)
    old = sources.read_loop_record(survey_dir)
    if not fresh and old is not None and old.get("inputs") == fingerprint:
        _log("loop closure: already done for this recording ({})".format(old.get("why")))
        return old
    rebuild_record = sources.read_record(survey_dir) or {}
    record: dict = {
        "started_at": _now(), "inputs": fingerprint,
        "base": {"source": base.source, "why": base.why, "odometry": str(base.odometry_file)},
        "loops": {"tried": 0, "accepted": 0, "rejected": {}},
    }
    if base.source == sources.REBUILT and rebuild_record.get("cut"):
        record["base"]["cut"] = rebuild_record["cut"]
    sb = load()["sb"]
    traj = sb.read_trajectory(base.odometry_file)
    broke = legs_check.find_break([(int(s), tuple(map(float, p)))
                                   for s, p in zip(traj.stamps, traj.positions, strict=True)])
    if broke is not None:
        return _refuse(survey_dir, record, "{}: closing loops cannot mend that; rebuild it first "
                       "(`rebuild {} --fresh`)".format(legs_check.describe_break(broke, kept=False),
                                                      survey_dir))

    up = gravity_up(bag_file)
    record["levelled_from"] = "imu" if up is not None else "fast-lio frame z"
    up = up if up is not None else np.array([0.0, 0.0, 1.0])
    kf_index = select_keyframes(traj.positions, traj.quats, options.keyframe_m,
                                options.keyframe_deg)
    poses = [pose_matrix(traj.positions[k], traj.quats[k]) for k in kf_index]
    record["keyframes"] = int(len(kf_index))
    _log("loop closure: {} poses, {} keyframes; reading the scans".format(
        len(traj.stamps), len(kf_index)))
    pairs = find_candidates(np.array([T[:3, 3] for T in poses]), up, options.min_gap_m,
                            options.radius_m)
    record["candidates"] = len(pairs)
    if not pairs:
        return _refuse(survey_dir, record, "the walk never came back to a place it had been "
                       "(no two keyframes within {} m of each other with {} m of walking "
                       "between them), so there is no loop to close".format(
                           options.radius_m, options.min_gap_m))

    clouds = keyframe_clouds(bag_file, traj, sb, kf_index, poses, options.submap_voxel_m)
    submaps: "OrderedDict[int, np.ndarray]" = OrderedDict()

    def submap(k: int) -> np.ndarray:
        if k in submaps:
            submaps.move_to_end(k)
        else:
            submaps[k] = _submap(k, clouds, poses, options.neighbours, options.submap_voxel_m)
            if len(submaps) > SUBMAP_CACHE:
                submaps.popitem(last=False)
        return submaps[k]

    loops: List[Tuple[int, int, np.ndarray]] = []
    listed: List[dict] = []
    rejected: Dict[str, int] = {}
    for i, j in pairs:
        target, source = submap(i), submap(j)
        record["loops"]["tried"] += 1
        if len(target) < 100 or len(source) < 100:
            rejected["too few points"] = rejected.get("too few points", 0) + 1
            continue
        guess = _inverse(poses[i]) @ poses[j]
        dh = float(up @ (poses[j][:3, 3] - poses[i][:3, 3]))
        flat = poses[j].copy()
        flat[:3, 3] -= up * dh
        seeds = [guess, _inverse(poses[i]) @ flat]
        T, overlap, rmse = register(small_gicp, target, source, seeds, options.submap_voxel_m)
        moved_h = float(up @ ((poses[i] @ T)[:3, 3] - poses[j][:3, 3]))
        reason = None
        if overlap < options.min_overlap:
            reason = "the scans do not overlap"
        elif rmse > options.max_rmse_m:
            reason = "the scans do not fit closely"
        elif abs(moved_h) > options.max_height_change_m:
            reason = "another floor (height moved over {} m)".format(options.max_height_change_m)
        entry = {"from_s": round(float((traj.stamps[kf_index[i]] - traj.stamps[0]) / 1e9), 1),
                 "to_s": round(float((traj.stamps[kf_index[j]] - traj.stamps[0]) / 1e9), 1),
                 "overlap": round(overlap, 3), "rmse_m": round(rmse, 4),
                 "height_moved_m": round(moved_h, 3), "accepted": reason is None}
        if reason:
            entry["why_not"] = reason
            rejected[reason] = rejected.get(reason, 0) + 1
        else:
            loops.append((i, j, T))
        listed.append(entry)
    record["loops"]["rejected"] = rejected
    record["loop_list"] = listed[:MAX_LOOPS_LISTED]
    if len(loops) < options.min_loops:
        record["loops"]["accepted"] = len(loops)
        return _refuse(survey_dir, record, "the walk came back {} times but no revisit's scans "
                       "matched closely enough to trust ({}); nothing was changed".format(
                           len(pairs), ", ".join("{} {}".format(n, r) for r, n in rejected.items())))

    before = [loop_residual(poses, i, j, T) for i, j, T in loops]
    mismatch_before = [_height_mismatch(poses, i, j, T, up) for i, j, T in loops]
    dropped = 0
    for _round in range(PRUNE_ROUNDS):
        optimised = optimise(gtsam, poses, loops)
        after = [loop_residual(optimised, i, j, T) for i, j, T in loops]
        worst = max(range(len(loops)), key=lambda n: after[n][0] / options.max_residual_m
                    + after[n][1] / options.max_residual_deg)
        if (after[worst][0] <= options.max_residual_m
                and after[worst][1] <= options.max_residual_deg):
            break
        if len(loops) <= options.min_loops:
            record["loops"]["accepted"] = len(loops)
            return _refuse(survey_dir, record, "the loops found disagree with each other (a "
                           "residual of {:.2f} m / {:.1f} deg is left); nothing was changed".format(
                               *after[worst]))
        i, j, _T = loops.pop(worst)
        before.pop(worst)
        mismatch_before.pop(worst)
        dropped += 1
        _log("loop closure: dropped the loop {} -> {} (disagrees with the others)".format(i, j))
    else:
        return _refuse(survey_dir, record, "the loops would not settle after {} rounds".format(
            PRUNE_ROUNDS))
    record["loops"]["accepted"] = len(loops)
    record["loops"]["dropped_as_inconsistent"] = dropped
    mismatch_after = [_height_mismatch(optimised, i, j, T, up) for i, j, T in loops]
    record["residuals"] = {"before": {**_stats([r[0] for r in before], "m"),
                                      **_stats([r[1] for r in before], "deg")},
                           "after": {**_stats([r[0] for r in after], "m"),
                                     **_stats([r[1] for r in after], "deg")}}
    record["height_mismatch"] = {"before_max_m": round(max(mismatch_before), 4),
                                 "before_median_m": round(float(np.median(mismatch_before)), 4),
                                 "after_max_m": round(max(mismatch_after), 4),
                                 "after_median_m": round(float(np.median(mismatch_after)), 4)}

    positions, quats = correct_trajectory(traj.stamps, traj.positions, traj.quats, kf_index,
                                          poses, optimised)
    moved = np.linalg.norm(positions - traj.positions, axis=1)
    heights = np.abs((positions - traj.positions) @ up)
    turned = [_angle_deg(_quat_to_matrix(a).T @ _quat_to_matrix(b))
              for a, b in zip(traj.quats[::10], quats[::10], strict=True)]
    record["correction"] = {"max_m": round(float(moved.max()), 3),
                            "median_m": round(float(np.median(moved)), 3),
                            "max_height_m": round(float(heights.max()), 3),
                            "max_deg": round(float(max(turned)), 2)}

    folder = sources.loopclosed_dir(survey_dir)
    odometry_dir = folder / sources.LOOPCLOSED_ODOMETRY
    if odometry_dir.exists():
        shutil.rmtree(odometry_dir)
    write_odometry_bag(odometry_dir, traj.stamps, positions, quats)
    _log("loop closure: {} loops closed; redrawing the map".format(len(loops)))
    corrected = sb.Trajectory(traj.stamps, positions, quats)
    cloud = redraw(bag_file, corrected, sb, options.cloud_voxel_m)
    load()["tf"].write_pcd(folder / sources.LOOPCLOSED_MAP, cloud)
    record.update(used=sources.LOOPCLOSED, map=sources.LOOPCLOSED_MAP,
                  cloud_points=int(len(cloud)),
                  why="{} loops closed; the same place was drawn up to {:.2f} m apart in height, "
                      "now {:.2f} m".format(len(loops), record["height_mismatch"]["before_max_m"],
                                            record["height_mismatch"]["after_max_m"]),
                  seconds=round(time.time() - started, 1), finished_at=_now())
    sources.write_loop_record(survey_dir, record)
    _log("loop closure: " + record["why"])
    return record


def redraw(bag_file: Path, traj, sb, voxel: float) -> np.ndarray:
    """Every scan along `traj`, one point per voxel, in float32."""
    kept = np.zeros((0, 3), dtype=np.float32)
    pending: List[np.ndarray] = []
    count = 0
    for _t, world in _scans(bag_file, traj, sb):
        pending.append(world.astype(np.float32))
        count += len(world)
        if count >= FLUSH_POINTS:
            kept = voxel_first(np.concatenate([kept] + pending), voxel)
            pending, count = [], 0
    if pending:
        kept = voxel_first(np.concatenate([kept] + pending), voxel)
    return kept
