"""Export FAST-LIO2's survey trajectory from a bag as t,x,y,z CSV.

UNTESTED ON A BAG. The part that reads the bag (read_odometry) needs ROS 2
(rosbag2_py, rclpy) and was written without a device to run it on; it reads
/Odometry exactly as bag_tracks.py does. The rest -- levelling, thinning, CSV --
imports without ROS and is tested in roverhub_v0/tools/map_prep/test_export_track.py.

The CSV is the trajectory input of tools/map_prep/planning_grid.py, which marks
free only the floor the robot actually walked. Run on the Jetson:

    python3 export_track.py BAG OUT.csv --level A B [--every 0.05]

--level A B must be the SAME two numbers given to level_pcd.py for the cloud
(the plane z = A*x + B*y + c that tilt.py prints). Without it the track stays
in FAST-LIO2's raw, pitched frame and will not line up with a levelled map;
planning_grid.py warns when a track is tilted. The rotation is the one
level_pcd.py applies, replicated in level_rotation() because level_pcd.py does
its work at import time and cannot be imported; the test proves the two agree.

t is seconds since the first /Odometry message, by bag receive time.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np


def level_rotation(a: float, b: float) -> np.ndarray:
    """The 3x3 rotation level_pcd.py applies: the plane's normal onto +z
    (Rodrigues about normal x ez). Same arithmetic, line for line."""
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
    R = np.eye(3) + math.sin(theta) * K + (1 - math.cos(theta)) * (K @ K)
    assert np.allclose(R @ n, ez, atol=1e-9), "rotation does not level the plane"
    return R


def level_points(xyz: np.ndarray, a: float, b: float) -> np.ndarray:
    """(N, 3) points rotated exactly as level_pcd.py rotates a cloud."""
    return np.asarray(xyz, dtype=np.float64) @ level_rotation(a, b).T


def thin(samples: np.ndarray, every: float) -> np.ndarray:
    """Keeps the first sample, then each sample at least `every` metres (in x,y)
    from the last one kept, then the last sample.

    A tracking jump survives thinning as one long step between kept samples,
    which is what planning_grid.py looks for, so thinning never hides one.
    Thin AFTER levelling: rotation changes x,y distances slightly.
    """
    samples = np.asarray(samples, dtype=np.float64)
    if every <= 0 or len(samples) < 2:
        return samples
    keep = [0]
    last = samples[0, 1:3]
    for i in range(1, len(samples)):
        if math.hypot(*(samples[i, 1:3] - last)) >= every:
            keep.append(i)
            last = samples[i, 1:3]
    if keep[-1] != len(samples) - 1:
        keep.append(len(samples) - 1)
    return samples[keep]


def write_csv(path: Path, samples: np.ndarray) -> None:
    lines = ["t,x,y,z"] + ["{:.3f},{:.4f},{:.4f},{:.4f}".format(*row) for row in samples]
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def read_odometry(bag: str) -> np.ndarray:
    """(N, 4) t, x, y, z of every /Odometry message. Needs ROS 2."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    if "/Odometry" not in types:
        sys.exit("{} has no /Odometry topic".format(bag))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/Odometry"]))
    rows, t0 = [], None
    while reader.has_next():
        topic, data, t = reader.read_next()
        t0 = t if t0 is None else t0
        p = deserialize_message(data, types[topic]).pose.pose.position
        rows.append(((t - t0) / 1e9, p.x, p.y, p.z))
    if not rows:
        sys.exit("{} has an /Odometry topic with no messages".format(bag))
    return np.array(rows, dtype=np.float64)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag")
    parser.add_argument("out", type=Path)
    parser.add_argument("--every", type=float, default=0.05, metavar="M",
                        help="metres between kept samples (default 0.05; 0 keeps all)")
    parser.add_argument("--level", type=float, nargs=2, metavar=("A", "B"), default=None,
                        help="level with the plane z = A*x + B*y + c, as level_pcd.py does")
    args = parser.parse_args(argv)

    samples = read_odometry(args.bag)
    if args.level is not None:
        samples[:, 1:4] = level_points(samples[:, 1:4], *args.level)
    else:
        print("WARNING: no --level; the track is in FAST-LIO2's raw frame", file=sys.stderr)
    kept = thin(samples, args.every)
    write_csv(args.out, kept)
    steps = np.hypot(*np.diff(kept[:, 1:3], axis=0).T) if len(kept) > 1 else np.zeros(0)
    print("{:,} /Odometry poses, {:,} kept, {:.1f} m walked, {:.0f} s; "
          "{} step(s) over 1.0 m (tracking jumps) -> {}".format(
              len(samples), len(kept), float(steps[steps <= 1.0].sum()),
              samples[-1, 0], int((steps > 1.0).sum()), args.out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
