"""Put a second recording's FAST-LIO2 trajectory into the survey map's frame.

    python align_session.py CACHE.npz MAP.pcd OUT.npy [--first-frame K]

A recording made on another occasion (another FAST-LIO2 run, so another
start-up frame) is an independent test of the localiser only once its
reference trajectory is in the survey map's frame. This finds the one rigid
4x4 transform that does it:

  1. the localiser itself places frame K of the recording (whole map, no
     hint) -- only a starting guess;
  2. every 4th cached frame is accumulated into one cloud with the
     recording's own /Odometry, and that cloud is registered to the map with
     small_gicp (6-DOF GICP), from the guess.

Step 2 uses minutes of accumulated cloud and one transform for all of it, so
it does not lean on the per-frame localiser being right: a wrong guess shows
up as a poor GICP fitness. The transform maps the recording's FAST-LIO2 world
frame into the map frame; evaluate.py takes it with --ref-transform.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import evaluate as ev  # noqa: E402
from bag_io import Recording  # noqa: E402
from nav_stack import cloud_localiser as cl  # noqa: E402


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("cache")
    p.add_argument("map")
    p.add_argument("out")
    p.add_argument("--first-frame", type=int, default=0)
    a = p.parse_args(argv)
    import small_gicp

    rec = Recording(Path(a.cache))
    ident = ev.Reference(rec, np.eye(3))           # the recording's own frame, unlevelled
    map_pts = ev.read_pcd_xyz(Path(a.map))
    cmap = cl.build_map(map_pts)

    k = a.first_frame
    t = rec.stamps[k] + 0.05
    sens_level = ev.imu_tilt(rec, t)
    res = cl.locate(cmap, cl.prepare_scan(rec.frame(k), sens_level))
    print(f"frame {k}: locate {res.reason or 'accepted'} fit {res.fit:.3f} ratio {res.rival_ratio:.2f} "
          f"pose {np.round(res.pose, 3)}")
    if res.pose is None:
        return 1
    best_tilt = next(tl for pz, _, tl in res.candidates if pz == res.pose)
    T_map_sensor = np.eye(4)
    T_map_sensor[:3, :3] = cl.rot_z(res.pose[3]) @ best_tilt @ sens_level
    T_map_sensor[:3, 3] = res.pose[:3]
    T_rec_sensor = ident.sensor_pose(t)
    guess = T_map_sensor @ np.linalg.inv(T_rec_sensor)

    clouds = []
    for i in range(0, len(rec), 4):
        ti = rec.stamps[i] + 0.05
        if not ident.t[0] < ti < ident.t[-1]:
            continue
        T = ident.sensor_pose(ti)
        pts = cl.prepare_scan(rec.frame(i), None, most=3000)
        clouds.append(pts @ T[:3, :3].T + T[:3, 3])
    acc = cl.voxel_downsample(np.concatenate(clouds), 0.1)
    print(f"accumulated {len(clouds)} frames -> {len(acc):,} points")
    r = small_gicp.align(cmap.points, acc, init_T_target_source=guess, registration_type="GICP",
                         downsampling_resolution=0.1, max_correspondence_distance=0.5, num_threads=4,
                         max_iterations=50)
    T = r.T_target_source
    moved = acc @ T[:3, :3].T + T[:3, 3]
    fit = cl.fit_share(cmap, moved)
    d = np.linalg.inv(guess) @ T
    print(f"GICP converged={r.converged} inliers={r.num_inliers}/{len(acc)} fit={fit:.3f}; "
          f"moved the guess {np.linalg.norm(d[:3, 3]):.3f} m, "
          f"{np.degrees(np.arccos(np.clip((np.trace(d[:3, :3]) - 1) / 2, -1, 1))):.2f} deg")
    np.save(a.out, T)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
