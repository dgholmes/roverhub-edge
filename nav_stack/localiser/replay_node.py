"""Replay a recording through the cloud localiser NODE's logic
(nav_stack/cloud_localiser_node.LocaliserCore), not just the matcher: Set
position, the 2 Hz tracking, the lost and crowd rules, exactly as on the robot
-- only the ROS plumbing is replaced by the recording.

    python replay_node.py rec1739.npz localisation_cloud.pcd out_node_1739 --ref-transform T1739.npy
    python replay_node.py rec1810.npz levelled.pcd out_node_1810 --level-ab 0.0817 0.0048

The recording cache and the reference are evaluate.py's (README "Reproducing").
Frames are evaluate.py's 2 Hz cache, so every cached frame is processed (the
node's TRACK_EVERY is the decimation that cache already did). The robot is
placed once, by Set position, `--hint-offset` m from the reference; after that
only foot odometry and the lidar. Writes replay.csv (one row per frame) and
summary.json, and prints the done-criteria numbers: xy error median / p95 of
the frames the node called localised, and how many frames it called
localised while more than 0.3 m or 5 deg off (a "wrong pose accepted").
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

import evaluate as ev  # noqa: E402
from bag_io import Recording  # noqa: E402
from nav_stack import cloud_localiser as cl  # noqa: E402
from nav_stack import cloud_localiser_node as cn  # noqa: E402

WRONG_M, WRONG_DEG = 0.3, 5.0


class _Clock:
    t = 0.0

    def __call__(self):
        return self.t


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cache")
    ap.add_argument("map", help="the localisation cloud (.pcd) the node would load")
    ap.add_argument("out")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--level-ab", type=float, nargs=2, metavar=("A", "B"))
    g.add_argument("--ref-transform")
    ap.add_argument("--lidar-mount", type=float, nargs=2, default=ev.LIDAR_MOUNT_XY, metavar=("X", "Y"))
    ap.add_argument("--hint-offset", type=float, default=0.5, help="Set position this far from the truth (m)")
    ap.add_argument("--odom-scale", type=float, default=1.0,
                    help="scale foot odometry's distances (odom_tf's odom_distance_scale on the robot)")
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--planning", help="the planning grid's yaml: the whole-map candidates, as on the robot")
    a = ap.parse_args(argv)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rec = Recording(Path(a.cache))
    ref = ev.Reference(rec, np.load(a.ref_transform) if a.ref_transform else ev.level_matrix(*a.level_ab))
    foot = ev.FootOdom(rec)
    cmap = cn.load_or_build_map(a.map, a.planning)
    clock = _Clock()
    core = cn.LocaliserCore(cmap, clock)
    mount = (a.lidar_mount[0], a.lidar_mount[1], 0.0, 0.0)

    idx = [i for i in range(len(rec)) if ref.t[0] + 0.2 < rec.stamps[i] + 0.05 < ref.t[-1] - 0.2
           and foot.t[0] < rec.stamps[i] < foot.t[-1]]
    if a.max_frames:
        idx = idx[: a.max_frames]
    f0 = foot.at(rec.stamps[idx[0]] + 0.05)
    rows = []
    for n, i in enumerate(idx):
        t = rec.stamps[i] + 0.05
        clock.t = t
        gt, _ = ref.at(t)
        f = foot.at(t)
        step = cl.relative(f0, f)
        odom = (step[0] * a.odom_scale, step[1] * a.odom_scale, step[3])
        base_true = cn.lidar_to_base(gt, mount)
        if n == 0:
            core.initial_pose((base_true[0] + a.hint_offset, base_true[1], base_true[2]))
        scan = cl.prepare_scan(rec.frame(i), ev.imu_tilt(rec, t))
        up = core.process(cn.Frame(scan, t, odom, mount))
        for line in up.log:
            print("  {:7.1f} s  {}".format(t, line))
        row = {"frame": i, "t": round(t, 3), "state": core.state, "reason": core.reason or "",
               "fit": core.fit, "dynamic_share": core.dynamic_share, "matched": core.matched,
               "weak": " ".join(core.weak)}
        if core.map_odom is not None:
            est = cn._c(core.map_odom, odom)
            row["err_m"] = math.hypot(est[0] - base_true[0], est[1] - base_true[1])
            row["err_deg"] = abs(math.degrees(cl._wrap(est[2] - base_true[2])))
        rows.append(row)
    with open(out / "replay.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=sorted({k for r in rows for k in r}))
        w.writeheader()
        w.writerows(rows)
    loc = [r for r in rows if r["state"] == "localised" and "err_m" in r]
    wrong = [r for r in loc if r["err_m"] > WRONG_M or r["err_deg"] > WRONG_DEG]
    summary = {
        "frames": len(rows), "localised_frames": len(loc),
        "not_localised_frames": sum(r["state"] != "localised" for r in rows),
        "crowded_frames": sum(r["reason"] == "crowded" for r in rows),
        "err_m": ev.stats([r["err_m"] for r in loc]) if loc else None,
        "err_deg": ev.stats([r["err_deg"] for r in loc]) if loc else None,
        "wrong_pose_accepted_frames": len(wrong),
        "track_ms": core.status(0.0)["timing"],
        "done_criteria": {"xy_median_le_3cm": bool(loc) and ev.pct([r["err_m"] for r in loc], 50) <= 0.03,
                          "xy_p95_le_6cm": bool(loc) and ev.pct([r["err_m"] for r in loc], 95) <= 0.06,
                          "no_wrong_pose": not wrong},
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    return 0 if all(summary["done_criteria"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
