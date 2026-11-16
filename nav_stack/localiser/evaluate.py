"""Offline evaluation of nav_stack.cloud_localiser on a recorded survey bag.

    python evaluate.py extract BAG CACHE.npz [--every 5]
    python evaluate.py run CACHE.npz MAP.pcd OUT_DIR --level-ab A B [options]

`extract` pulls every 5th /livox/lidar frame (2 Hz) plus all /Odometry,
/foot_odom/data and /livox/imu into CACHE.npz (bag_io.py; rosbags, no ROS).

`run` replays the cached frames against the levelled survey cloud MAP.pcd:

  * REFERENCE. FAST-LIO2's /Odometry from the same bag, rotated by the same
    levelling (A B, the numbers given to level_pcd.py), at mid-frame, with the
    Mid-360's lidar-to-IMU offset applied. The map was built from these very
    frames, so this measures agreement with the survey, not absolute truth.
  * TRACKING. From the reference pose at the first frame, every frame is
    predicted by composing the previous estimate with the /foot_odom/data
    step (what odom_tf feeds Nav2), moved into the lidar's frame with
    --lidar-mount (base_link -> lidar; default the measured 0.234 0.015 m),
    then matched (`track`). Per-frame error against the reference; the same
    for odometry alone (no matching). Results before 2026-11-13 (README)
    composed base_link's step with the lidar's pose directly.
  * GLOBAL INIT. --global-n frames at random: with a hint (the reference plus
    a random offset of up to --hint-offset m, searched within 3 m at every
    heading, as Set position does) and with no hint (the whole walkable map).
  * 2-D BASELINE. The same frames sliced into a /scan exactly as
    cloud_to_scan does (band 0.6-1.4 m above the lidar, 360 bins, nearest
    return) and given to robot_bridge/scan_locate.locate_wide with the same
    hint, against the structure map scan_locate's tests use.
  * small_gicp (if installed): the same tracking with GICP, for timing and
    accuracy against this numpy NDT.

Writes OUT_DIR/summary.json and per-frame CSVs, and prints the summary.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))           # nav_stack package
sys.path.insert(0, str(HERE.parents[1] / "robot_bridge"))

from bag_io import Recording, extract, quat_to_R, quat_yaw  # noqa: E402
from nav_stack import cloud_localiser as cl  # noqa: E402
from nav_stack.cloud_to_scan import cloud_to_scan, level_rotation  # noqa: E402

# FAST-LIO2's mid360.yaml extrinsic_T: the lidar's origin in the IMU (body) frame.
LIDAR_IN_IMU = np.array([-0.011, -0.02329, 0.04412])
# nav.launch.py's base_link -> livox_level x, y (yaw 0), measured 2026-11-13
# with fit_lidar_offset.py: foot odometry is base_link's, the poses here the lidar's.
LIDAR_MOUNT_XY = (0.234, 0.015)
# nav2_quad.yaml cloud_to_scan, the fixed tilt AMCL's scan is levelled by.
FIXED_SLOPE_X, FIXED_SLOPE_Y = 0.1035, 0.0
OK_M, OK_DEG = 0.3, 5.0


def read_pcd_xyz(path: Path) -> np.ndarray:
    raw = Path(path).read_bytes()
    end = raw.index(b"DATA binary\n") + len(b"DATA binary\n")
    header = raw[:end].decode("ascii")
    fields = next(line.split()[1:] for line in header.splitlines() if line.startswith("FIELDS"))
    sizes = [int(s) for s in next(line.split()[1:] for line in header.splitlines() if line.startswith("SIZE"))]
    n = int(next(line.split()[1] for line in header.splitlines() if line.startswith("POINTS")))
    dt = np.dtype({"names": fields, "formats": ["<f%d" % s for s in sizes],
                   "offsets": list(np.cumsum([0] + sizes[:-1])), "itemsize": sum(sizes)})
    a = np.frombuffer(raw[end:], dtype=dt, count=n)
    return np.column_stack([a["x"], a["y"], a["z"]]).astype(np.float64)


def level_matrix(a: float, b: float) -> np.ndarray:
    return level_rotation(a, b)


class Reference:
    """The lidar's pose in the levelled map, from FAST-LIO2's /Odometry."""

    def __init__(self, rec: Recording, to_map: np.ndarray):
        """`to_map`: 3x3 (the survey's levelling rotation) or 4x4 (a second
        recording's FAST-LIO2 frame -> the map, from align_session.py)."""
        o = rec.odom
        self.t = o[:, 0]
        self.p = o[:, 2:5]
        self.q = o[:, 5:9]
        T = np.eye(4)
        if to_map.shape == (3, 3):
            T[:3, :3] = to_map
        else:
            T = to_map
        self.R, self.T = T[:3, :3], T[:3, 3]

    def sensor_pose(self, t: float) -> np.ndarray:
        """4x4 pose of the lidar (sensor frame, not levelled) in the map."""
        _, R_lidar, p_lidar = self._interp(t)
        M = np.eye(4)
        M[:3, :3], M[:3, 3] = R_lidar, p_lidar
        return M

    def _interp(self, t: float):
        i = int(np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1))
        a = (t - self.t[i - 1]) / max(self.t[i] - self.t[i - 1], 1e-9)
        q0, q1 = self.q[i - 1], self.q[i]
        if np.dot(q0, q1) < 0:
            q1 = -q1
        q = (1 - a) * q0 + a * q1
        q /= np.linalg.norm(q)
        R_body = quat_to_R(q)
        p_body = (1 - a) * self.p[i - 1] + a * self.p[i]
        p_lidar = self.R @ (p_body + R_body @ LIDAR_IN_IMU) + self.T
        R_lidar = self.R @ R_body
        return None, R_lidar, p_lidar

    def at(self, t: float):
        """(pose4, tilt 3x3): tilt levels the sensor frame, pose4 the level frame in the map."""
        _, R_lidar, p_lidar = self._interp(t)
        yaw = math.atan2(R_lidar[1, 0], R_lidar[0, 0])
        tilt = cl.rot_z(-yaw) @ R_lidar
        return (float(p_lidar[0]), float(p_lidar[1]), float(p_lidar[2]), yaw), tilt


class FootOdom:
    """/foot_odom/data as planar poses by bag receive time (it is stamped with
    the robot's own clock)."""

    def __init__(self, rec: Recording):
        f = rec.foot
        self.t = (f[:, 1] - rec.t0) / 1e9
        self.xy = f[:, 2:4]
        self.yaw = np.unwrap([quat_yaw(*q) for q in f[:, 5:9]])

    def at(self, t: float):
        x = float(np.interp(t, self.t, self.xy[:, 0]))
        y = float(np.interp(t, self.t, self.xy[:, 1]))
        return (x, y, 0.0, float(np.interp(t, self.t, self.yaw)))


def imu_tilt(rec: Recording, t: float, half: float = 0.5) -> np.ndarray:
    m = (rec.imu[:, 0] >= t - half) & (rec.imu[:, 0] <= t + half)
    acc = rec.imu[m, 2:5].mean(axis=0) if np.any(m) else np.array([0.0, 0.0, 1.0])
    return cl.level_from_gravity(acc)


def err(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.degrees(cl._wrap(a[3] - b[3]))), abs(a[2] - b[2])


def pct(v, q):
    return float(np.percentile(v, q)) if len(v) else float("nan")


def stats(e):
    e = np.asarray(e, dtype=float)
    return {"mean": float(e.mean()), "median": pct(e, 50), "p95": pct(e, 95), "max": float(e.max())}


def gicp_tracker(map_pts: np.ndarray):
    try:
        import small_gicp
    except ImportError:
        return None
    target, tree = small_gicp.preprocess_points(map_pts, downsampling_resolution=0.25)

    def run(scan: np.ndarray, pose):
        T = np.eye(4)
        T[:3, :3] = cl.rot_z(pose[3])
        T[:3, 3] = pose[:3]
        src, _ = small_gicp.preprocess_points(scan, downsampling_resolution=0.25)
        r = small_gicp.align(target, src, tree, init_T_target_source=T, max_correspondence_distance=1.0,
                             num_threads=1)
        M = r.T_target_source
        return (float(M[0, 3]), float(M[1, 3]), float(M[2, 3]), math.atan2(M[1, 0], M[0, 0]))
    return run


def scan2d(level_pts: np.ndarray) -> np.ndarray:
    s = cloud_to_scan(level_pts, 0.6, 1.4, 360, 40.0, 0.3)
    r = np.asarray(s.ranges)
    a = s.angle_min + s.angle_increment * np.arange(len(r))
    ok = np.isfinite(r)
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def degrade(raw: np.ndarray, rng, occlude_deg: float, drop: float) -> np.ndarray:
    """Less evidence, as people and glass take it away: a wedge of `occlude_deg`
    degrees at a random bearing removed (someone standing next to the robot),
    then a share `drop` of what is left removed at random. The 2-D baseline is
    sliced from the same degraded frame."""
    if occlude_deg > 0:
        c = rng.uniform(-math.pi, math.pi)
        az = np.arctan2(raw[:, 1], raw[:, 0])
        raw = raw[np.abs((az - c + math.pi) % (2 * math.pi) - math.pi) > math.radians(occlude_deg) / 2]
    if drop > 0:
        raw = raw[rng.random(len(raw)) >= drop]
    return raw


def walkable(args):
    """The whole-map search's candidates: within 1 m of the survey's own path
    (--walkable track.csv, as planning_grid.py uses it), else the cloud's guess."""
    if not getattr(args, "walkable", None):
        return None
    xy = np.loadtxt(args.walkable, delimiter=",", skiprows=1)[:, 1:3]
    return cl.cells_near(xy, 1.0)


def run(args) -> int:
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rec = Recording(Path(args.cache))
    to_map = np.load(args.ref_transform) if args.ref_transform else level_matrix(*args.level_ab)
    ref = Reference(rec, to_map)
    foot = FootOdom(rec)
    fixed_tilt = level_matrix(FIXED_SLOPE_X, FIXED_SLOPE_Y)

    t0 = time.perf_counter()
    cmap = cl.build_map(read_pcd_xyz(Path(args.map)), walkable_xy=walkable(args))
    build_s = time.perf_counter() - t0
    print(f"map: {len(cmap.points):,} pts after {cl.MAP_VOXEL_M} m voxel, "
          f"{sum(len(g.keys) for gs in cmap.grids.values() for g in gs):,} NDT cells, "
          f"{len(cmap.walkable_xy)} walkable cells, floor z {cmap.floor_z:.2f}, built in {build_s:.1f} s")

    # frames inside the reference's span
    idx = [i for i in range(len(rec)) if ref.t[0] + 0.2 < rec.stamps[i] + 0.05 < ref.t[-1] - 0.2
           and foot.t[0] < rec.stamps[i] < foot.t[-1]]
    if args.max_frames:
        idx = idx[: args.max_frames]

    def tilt_for(i, t, gt_tilt):
        return {"gt": gt_tilt, "imu": imu_tilt(rec, t), "fixed": fixed_tilt}[args.level]

    summary = {"cache": str(args.cache), "map": str(args.map), "frames": len(idx), "level": args.level,
               "occlude_deg": args.occlude_deg, "drop": args.drop, "walkable": args.walkable,
               "walkable_cells": len(cmap.walkable_xy),
               "map_build_s": build_s, "map_points": len(cmap.points)}

    # ---- tracking -------------------------------------------------------------------------
    rows = []
    gicp = gicp_tracker(cmap.points) if args.gicp else None
    est = gicp_est = odo_est = None
    prev_foot = None
    tilt_err = []
    for n, i in enumerate([] if args.no_tracking else idx):
        t = rec.stamps[i] + 0.05
        gt, gt_tilt = ref.at(t)
        tilt = tilt_for(i, t, gt_tilt)
        tilt_err.append(math.degrees(math.acos(np.clip((np.trace(tilt @ gt_tilt.T) - 1) / 2, -1, 1))))
        raw = rec.frame(i)
        tp = time.perf_counter()
        scan = cl.prepare_scan(raw, tilt)
        prep_s = time.perf_counter() - tp
        f = foot.at(t)
        if est is None:
            est = gicp_est = odo_est = gt
        else:
            step = cl.step_in_sensor_frame(cl.relative(prev_foot, f), (*args.lidar_mount, 0.0))
            pred = cl.compose(est, step)
            odo_est = cl.compose(odo_est, step)
            tr = cl.track(cmap, scan, pred)
            est = tr.pose
            g_s = g_e = None
            if gicp is not None:
                tg = time.perf_counter()
                gicp_est = gicp(scan, cl.compose(gicp_est, step))
                g_s = time.perf_counter() - tg
                g_e = err(gicp_est, gt)
            e = err(est, gt)
            eo = err(odo_est, gt)
            rows.append({"frame": i, "t": round(t, 3), "n_scan": len(scan), "err_m": e[0], "err_deg": e[1],
                         "err_z": e[2], "fit": tr.fit, "accepted": tr.accepted, "jump_m": tr.jump_m,
                         "s": tr.seconds, "prep_s": prep_s, "n_raw": len(raw), "odo_err_m": eo[0], "odo_err_deg": eo[1],
                         "gicp_err_m": g_e[0] if g_e else "", "gicp_err_deg": g_e[1] if g_e else "",
                         "gicp_s": g_s if g_s is not None else ""})
        prev_foot = f
        if n % 100 == 0:
            print(f"  track {n}/{len(idx)} err {rows[-1]['err_m'] if rows else 0:.3f} m")
    ok = rows
    if rows:
        with open(out / "tracking.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        summary["tilt_err_deg"] = stats(tilt_err)
    summary["tracking"] = None if not rows else {
        "frames": len(rows),
        "err_m": stats([r["err_m"] for r in ok]), "err_deg": stats([r["err_deg"] for r in ok]),
        "err_z_m": stats([r["err_z"] for r in ok]),
        "within_0.1m_2deg": float(np.mean([r["err_m"] < 0.1 and r["err_deg"] < 2 for r in ok])),
        "refused": int(sum(not r["accepted"] for r in ok)),
        "fit": stats([r["fit"] for r in ok]),
        "seconds": stats([r["s"] for r in ok]),
        "prep_seconds": stats([r["prep_s"] for r in ok]),
        "raw_points": stats([r["n_raw"] for r in ok]),
        "odometry_only_err_m": stats([r["odo_err_m"] for r in ok]),
        "odometry_only_err_deg": stats([r["odo_err_deg"] for r in ok]),
    }
    if gicp is not None and rows:
        summary["tracking_small_gicp"] = {
            "err_m": stats([r["gicp_err_m"] for r in ok]), "err_deg": stats([r["gicp_err_deg"] for r in ok]),
            "seconds": stats([r["gicp_s"] for r in ok])}

    # ---- global initialisation + 2-D baseline ----------------------------------------------
    rng = np.random.default_rng(args.seed)
    picks = sorted(rng.choice(idx, size=min(args.global_n, len(idx)), replace=False).tolist())
    lmap = None
    if args.structure:
        import scan_locate as sl
        z = np.load(args.structure)
        lmap = sl.build_locate_map(z["occupied"].astype(bool), float(z["resolution"]), z["origin_xy"])
    grows = []
    for n, i in enumerate(picks):
        t = rec.stamps[i] + 0.05
        gt, gt_tilt = ref.at(t)
        tilt = tilt_for(i, t, gt_tilt)
        raw = degrade(rec.frame(i), rng, args.occlude_deg, args.drop)
        scan = cl.prepare_scan(raw, tilt)
        ang = rng.uniform(0, 2 * math.pi)
        rad = args.hint_offset * math.sqrt(rng.uniform())
        hint = (gt[0] + rad * math.cos(ang), gt[1] + rad * math.sin(ang))
        row = {"frame": i, "t": round(t, 2), "gt_x": gt[0], "gt_y": gt[1], "gt_yaw_deg": math.degrees(gt[3]),
               "hint_off_m": rad}
        h = cl.locate(cmap, scan, hint_xy=hint, radius_m=3.0)
        e = err(h.pose, gt) if h.pose else (math.inf, math.inf, math.inf)
        row.update({"hint_accepted": h.accepted, "hint_reason": h.reason, "hint_err_m": e[0], "hint_err_deg": e[1],
                    "hint_fit": h.fit, "hint_ratio": h.rival_ratio, "hint_s": h.seconds})
        if not args.no_whole_map:
            w = cl.locate(cmap, scan, hint_xy=None)
            e = err(w.pose, gt) if w.pose else (math.inf, math.inf, math.inf)
            row.update({"map_accepted": w.accepted, "map_reason": w.reason, "map_err_m": e[0], "map_err_deg": e[1],
                        "map_fit": w.fit, "map_ratio": w.rival_ratio, "map_s": w.seconds})
        if lmap is not None:
            lv = raw[np.einsum("ij,ij->i", raw, raw) > 0.0] @ tilt.T
            pts2 = scan2d(lv)
            t2 = time.perf_counter()
            r2 = sl.locate_wide(lmap, sl.combine_scans([(pts2, (0.0, 0.0, 0.0))]).points,
                                (hint[0], hint[1], 0.0))
            s2 = time.perf_counter() - t2
            e2 = err((r2.pose[0], r2.pose[1], 0.0, r2.pose[2]), gt) if r2.pose else (math.inf, math.inf, 0)
            row.update({"scan2d_points": len(pts2), "scan2d_accepted": r2.accepted, "scan2d_reason": r2.reason,
                        "scan2d_err_m": e2[0], "scan2d_err_deg": e2[1], "scan2d_fit": r2.fit or 0.0,
                        "scan2d_ratio": r2.rival_ratio, "scan2d_s": s2})
        grows.append(row)
        print(f"  global {n + 1}/{len(picks)} hint {'OK ' if row['hint_accepted'] else row['hint_reason']} "
              f"{row['hint_err_m']:.2f} m r={row['hint_ratio']:.2f}"
              + (f" | map {row['map_reason'] or 'OK'} {row['map_err_m']:.2f} m r={row['map_ratio']:.2f}"
                 if 'map_err_m' in row else "")
              + (f" | 2d {row['scan2d_reason'] or 'OK'} {row['scan2d_err_m']:.2f} m r={row['scan2d_ratio']:.2f}"
                 if 'scan2d_err_m' in row else ""))
    with open(out / "global.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(grows[0]))
        w.writeheader()
        w.writerows(grows)

    def judge(prefix):
        if prefix + "_accepted" not in grows[0]:
            return None
        right = [r[prefix + "_err_m"] < OK_M and r[prefix + "_err_deg"] < OK_DEG for r in grows]
        acc = [bool(r[prefix + "_accepted"]) for r in grows]
        return {
            "n": len(grows),
            "best_peak_right": float(np.mean(right)),
            "accepted_right": float(np.mean([a and g for a, g in zip(acc, right, strict=True)])),
            "accepted_wrong": int(sum(a and not g for a, g in zip(acc, right, strict=True))),
            "refused": int(sum(not a for a in acc)),
            "refused_but_right": int(sum((not a) and g for a, g in zip(acc, right, strict=True))),
            "ratio_when_right": stats([r[prefix + "_ratio"] for r, g in zip(grows, right, strict=True) if g
                                       and math.isfinite(r[prefix + "_ratio"])]) if any(right) else None,
            "seconds": stats([r[prefix + "_s"] for r in grows]),
        }
    summary["global_hint"] = judge("hint")
    summary["global_whole_map"] = judge("map")
    summary["scan_locate_2d"] = judge("scan2d")
    (out / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    return 0


def places(args) -> int:
    """At the places in scan_locate's office fixture (real /scan from
    2026-11-11, with the true pose), compare the 2-D match of that scan with
    the 3-D match of recorded frames taken within --near m of the same place,
    both searched from the fixture's believed (wrong) pose."""
    import scan_locate as sl

    fx = json.loads(Path(args.fixture).read_text())
    z = np.load(Path(args.fixture).with_name(fx["map"]))
    lmap = sl.build_locate_map(z["occupied"].astype(bool), float(z["resolution"]), z["origin_xy"])
    cmap = cl.build_map(read_pcd_xyz(Path(args.map)))
    sessions = []
    for spec in args.session:
        cache, how = spec.split("=", 1)
        to_map = np.load(how) if how.endswith(".npy") else level_matrix(*map(float, how.split(",")))
        rec = Recording(Path(cache))
        sessions.append((Path(cache).stem, rec, Reference(rec, to_map)))
    out = []
    for case in fx["cases"]:
        b, tr = case["believed"], case["truth"]
        truth = (tr["x"], tr["y"], 0.0, math.radians(tr["yaw_deg"]))
        r2 = sl.locate_wide(lmap, sl.combine_scans([(np.asarray(case["points"]), (0, 0, 0))]).points,
                            (b["x"], b["y"], math.radians(b["yaw_deg"])))
        e2 = err((r2.pose[0], r2.pose[1], 0, r2.pose[2]), truth)
        row = {"case": case["name"], "scan2d": {"accepted": r2.accepted, "reason": r2.reason, "fit": r2.fit,
                                                "ratio": r2.rival_ratio, "err_m": e2[0], "err_deg": e2[1]}}
        for name, rec, ref in sessions:
            res3 = []
            for i in range(len(rec)):
                t = rec.stamps[i] + 0.05
                if not ref.t[0] < t < ref.t[-1]:
                    continue
                gt, _ = ref.at(t)
                if math.hypot(gt[0] - truth[0], gt[1] - truth[1]) > args.near:
                    continue
                scan = cl.prepare_scan(rec.frame(i), imu_tilt(rec, t))
                r3 = cl.locate(cmap, scan, hint_xy=(b["x"], b["y"]), radius_m=3.0)
                e3 = err(r3.pose, gt)
                res3.append({"frame": i, "accepted": r3.accepted, "right": e3[0] < OK_M and e3[1] < OK_DEG,
                             "fit": r3.fit, "ratio": r3.rival_ratio, "err_m": e3[0]})
                if len(res3) >= args.per_place:
                    break
            row[name] = {"frames": len(res3),
                         "accepted_right": sum(r["accepted"] and r["right"] for r in res3),
                         "accepted_wrong": sum(r["accepted"] and not r["right"] for r in res3),
                         "ratio_min": min((r["ratio"] for r in res3), default=None),
                         "ratio_median": float(np.median([r["ratio"] for r in res3])) if res3 else None,
                         "fit_median": float(np.median([r["fit"] for r in res3])) if res3 else None}
        out.append(row)
        print(json.dumps(row))
    Path(args.out).write_text(json.dumps(out, indent=2))
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("extract")
    e.add_argument("bag")
    e.add_argument("cache")
    e.add_argument("--every", type=int, default=5)
    r = sub.add_parser("run")
    r.add_argument("cache")
    r.add_argument("map")
    r.add_argument("out")
    g = r.add_mutually_exclusive_group(required=True)
    g.add_argument("--level-ab", type=float, nargs=2, metavar=("A", "B"),
                   help="the survey's own recording: the levelling given to level_pcd.py")
    g.add_argument("--ref-transform", help="another recording: the 4x4 .npy from align_session.py")
    r.add_argument("--level", choices=("imu", "gt", "fixed"), default="imu",
                   help="how each frame is levelled: IMU gravity (default), the reference's own roll/pitch, "
                        "or nav2_quad.yaml's fixed tilt")
    r.add_argument("--structure", help="scan_locate's structure .npz, for the 2-D baseline")
    r.add_argument("--walkable", help="the survey trajectory CSV (t,x,y,z): candidates for the whole-map search")
    r.add_argument("--global-n", type=int, default=60)
    r.add_argument("--hint-offset", type=float, default=2.0)
    r.add_argument("--seed", type=int, default=7)
    r.add_argument("--max-frames", type=int, default=0)
    r.add_argument("--no-whole-map", action="store_true")
    r.add_argument("--gicp", action="store_true", help="also track with small_gicp")
    r.add_argument("--no-tracking", action="store_true")
    r.add_argument("--lidar-mount", type=float, nargs=2, metavar=("X", "Y"), default=LIDAR_MOUNT_XY,
                   help="base_link -> lidar, m: moves each foot-odometry step into the lidar's frame "
                        "(0 0 reproduces results from before 2026-11-13)")
    r.add_argument("--occlude-deg", type=float, default=0.0,
                   help="global test only: remove a wedge this wide at a random bearing (2-D and 3-D alike)")
    r.add_argument("--drop", type=float, default=0.0, help="global test only: drop this share of points")
    pl = sub.add_parser("places")
    pl.add_argument("fixture", help="robot_bridge/tests/fixtures/office_survey2_scans.json")
    pl.add_argument("map")
    pl.add_argument("out")
    pl.add_argument("--session", action="append", required=True,
                    help="CACHE.npz=A,B (levelling) or CACHE.npz=T.npy (align_session.py); repeatable")
    pl.add_argument("--near", type=float, default=0.5)
    pl.add_argument("--per-place", type=int, default=15)
    a = p.parse_args(argv)
    if a.cmd == "places":
        return places(a)
    if a.cmd == "extract":
        extract(Path(a.bag), Path(a.cache), every=a.every)
        return 0
    return run(a)


if __name__ == "__main__":
    raise SystemExit(main())
