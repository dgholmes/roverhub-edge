"""Replay the camera stair path (depth + RGB hint) over recorded frames (2026-12-12).

Input: an npz of camera frames (tools/extract_camera_frames.py writes one
from a cameras bag):
  depth    (N, H, W) uint16, millimetres (the depth module's image_depth, 16UC1)
  depth_t  (N,) seconds since the bag start
  gray     (M, h, w) uint8 (the same module's colour, greyscale, any scale)
  gray_t   (M,)
  K        (fx, fy, cx, cy) of the depth image (camera_info)

No IMU is needed: the camera's tilt, roll and height are measured from the
floor itself (a RANSAC plane over the lower half of every frame, the median
over the frames where it is clearly the floor), i.e. the body is assumed level
on level floor -- right for a robot walking towards a flight, wrong on one.
Each frame is then put in a gravity-aligned frame on the floor (z = 0 is the
floor, x forward) through the bridge's own helpers (stair_detector
.depth_to_points / camera_cloud_to_body) and searched with detect_stairs (no
prior, all headings; it falls back to detect_drop_edge) with the depth path's
parameters (stair_camera.DEPTH_DETECTOR_PARAMS; --lidar-params for the
lidar's); the RGB hint (stair_camera.rgb_stair_hint) runs on the nearest
colour frame.

    python tools/replay_stair_camera.py FRAMES.npz --csv out.csv --png out.png \\
        [--from 780 --to 1080] [--every 1]

The PNG needs matplotlib (not in the bridge venv); the CSV does not.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from stair_camera import DEPTH_DETECTOR_PARAMS, CameraIntrinsics, rgb_stair_hint  # noqa: E402
from stair_detector import (OPTICAL_TO_LINK, DetectorParams, SensorMount, camera_cloud_to_body,  # noqa: E402
                            depth_to_points, detect_stairs)

# Where the camera is put ahead of base_link: only for the body box the
# detector removes and the range limits (unknown on the X1's head module).
CAMERA_X_M = 0.30


def floor_plane(points_link: np.ndarray, *, iters: int = 150, tol: float = 0.02, seed: int = 0):
    """(normal pointing up, d) of the dominant plane below the camera in the
    camera LINK frame (x forward, z up), with n.p + d = 0; or None."""
    p = points_link[points_link[:, 2] < -0.15]
    if len(p) < 300:
        return None
    rng = np.random.default_rng(seed)
    best, best_n = None, 0
    for _ in range(iters):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n = n / np.linalg.norm(n)
        if n[2] < 0:
            n = -n
        if n[2] < 0.85:          # within ~30 deg of the link's up: a floor, not a wall
            continue
        d = -n @ a
        count = int((np.abs(p @ n + d) < tol).sum())
        if count > best_n:
            best, best_n = (n, d), count
    if best is None or best_n < 0.4 * len(p):
        return None
    n, d = best
    inl = p[np.abs(p @ n + d) < tol]
    c = inl.mean(axis=0)
    _u, _s, vt = np.linalg.svd(inl - c)
    n = vt[2] if vt[2][2] > 0 else -vt[2]
    return n, -n @ c, len(inl) / len(p)


def mount_from_floor(depth: np.ndarray, k, *, depth_scale=0.001, stride=8):
    """The camera link's pitch, roll and height above the floor, from the
    floor plane (median over frames whose lower half is mostly floor)."""
    pitches, rolls, heights = [], [], []
    for d in depth:
        pts = depth_to_points(d, *k, stride=stride, depth_scale=depth_scale, max_depth=4.0) @ OPTICAL_TO_LINK.T
        fit = floor_plane(pts)
        if fit is None or fit[2] < 0.6:
            continue
        n, dd, _frac = fit
        # Up in the link frame is n; SensorMount's pitch (nose down > 0) is -atan2(n_x, n_z) and its roll
        # atan2(n_y, n_z) (checked: the floor then lands at z = 0, flat to 1 cm/m); its height above
        # the plane is d (n.0 + d = d).
        pitches.append(-math.atan2(n[0], n[2]))
        rolls.append(math.atan2(n[1], n[2]))
        heights.append(dd)
    if len(heights) < 5:
        raise SystemExit(f"the floor was clearly seen in only {len(heights)} frames: cannot measure the mount")
    return SensorMount(x=CAMERA_X_M, y=0.0, z=float(np.median(heights)), roll=float(np.median(rolls)),
                       pitch=float(np.median(pitches))), len(heights)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("npz")
    ap.add_argument("--csv")
    ap.add_argument("--png")
    ap.add_argument("--from", dest="t_from", type=float, default=-math.inf)
    ap.add_argument("--to", dest="t_to", type=float, default=math.inf)
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--stride", type=int, default=4)
    ap.add_argument("--lidar-params", action="store_true",
                    help="the lidar's DetectorParams (no riser-face check), to compare")
    a = ap.parse_args(argv)
    z = np.load(a.npz)
    depth, dt, gray, gt, k = z["depth"], z["depth_t"], z["gray"], z["gray_t"], tuple(float(v) for v in z["K"])
    mount, n_floor = mount_from_floor(depth[::5], k)
    print(f"camera mount from the floor ({n_floor} frames): height {mount.z:.3f} m, pitch "
          f"{math.degrees(mount.pitch):+.1f} deg (nose down +), roll {math.degrees(mount.roll):+.1f} deg")
    gscale = gray.shape[2] / depth.shape[2]
    gk = CameraIntrinsics(k[0] * gscale, k[1] * gscale, k[2] * gscale, k[3] * gscale)
    params = DetectorParams() if a.lidar_params else DEPTH_DETECTOR_PARAMS
    rows = []
    idx = [i for i in range(len(dt)) if a.t_from <= dt[i] <= a.t_to][::a.every]
    for i in idx:
        pts = depth_to_points(depth[i], *k, stride=a.stride, depth_scale=0.001)
        body = camera_cloud_to_body(pts, mount)
        d = detect_stairs(body, ground_z=0.0, sensor_xy=(mount.x, mount.y), sensor_z=mount.z, params=params)
        j = int(np.argmin(np.abs(gt - dt[i])))
        hint = rgb_stair_hint(gray[j], gk, mount) if abs(gt[j] - dt[i]) < 1.0 else None
        row = {"t_s": round(float(dt[i]), 2), "points": len(body), "kind": "", "direction": "", "edge_dist_m": "",
               "edge_bearing_deg": "", "heading_deg": "", "riser_m": "", "tread_m": "", "width_m": "",
               "steps_seen": "", "confidence": "", "inlier_fraction": "", "rgb_heading_deg": "",
               "rgb_lines": "", "rgb_conf": ""}
        if d is not None:
            ex, ey = d.edge_xy
            # detect_stairs falls back to detect_drop_edge: no lattice, NaN riser.
            is_flight = d.steps_seen > 0 and math.isfinite(d.riser_m)
            row.update(kind="flight" if is_flight else "drop_edge", direction=d.direction,
                       edge_dist_m=round(math.hypot(ex, ey), 3),
                       edge_bearing_deg=round(math.degrees(math.atan2(ey, ex)), 1),
                       heading_deg=round(math.degrees(d.heading_rad), 1), riser_m=round(d.riser_m, 3),
                       tread_m=round(d.tread_m, 3), width_m=round(d.width_m, 2), steps_seen=d.steps_seen,
                       confidence=round(d.confidence, 2), inlier_fraction=round(d.inlier_fraction, 2))
        if hint is not None:
            row.update(rgb_heading_deg=round(math.degrees(hint.heading_rad), 1), rgb_lines=hint.lines,
                       rgb_conf=round(hint.confidence, 2))
        rows.append(row)
        if d is not None:
            print(f"t={row['t_s']:7.1f}  {row['kind']:9s} {row['direction']:4s} edge {row['edge_dist_m']} m "
                  f"@ {row['edge_bearing_deg']} deg, heading {row['heading_deg']}, riser {row['riser_m']}, "
                  f"tread {row['tread_m']}, width {row['width_m']}, steps {row['steps_seen']}, "
                  f"conf {row['confidence']}  rgb {row['rgb_heading_deg']}")
    flights = [r for r in rows if r["kind"] == "flight"]
    print(f"{len(rows)} frames: {len(flights)} flights, "
          f"{sum(1 for r in rows if r['kind'] == 'drop_edge')} drop edges, "
          f"{sum(1 for r in rows if r['rgb_heading_deg'] != '')} RGB hints")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
    if a.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = np.array([r["t_s"] for r in rows])

        def col(key):
            return np.array([float(r[key]) if r[key] != "" else np.nan for r in rows])
        fig, axs = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
        is_f = np.array([r["kind"] == "flight" for r in rows])
        is_d = np.array([r["kind"] == "drop_edge" for r in rows])
        axs[0].plot(t[is_f], col("edge_dist_m")[is_f], "o", label="flight (depth)")
        axs[0].plot(t[is_d], col("edge_dist_m")[is_d], "x", label="drop edge (depth)")
        axs[0].set_ylabel("edge distance (m)")
        axs[0].legend()
        axs[1].plot(t[is_f], col("riser_m")[is_f], "o", label="riser")
        axs[1].plot(t[is_f], col("tread_m")[is_f], "s", label="tread")
        axs[1].set_ylabel("m")
        axs[1].legend()
        axs[2].plot(t[is_f], col("heading_deg")[is_f], "o", label="depth heading")
        axs[2].plot(t, col("rgb_heading_deg"), ".", alpha=0.5, label="RGB hint heading (mod 180)")
        axs[2].set_ylabel("deg (body)")
        axs[2].legend()
        axs[3].plot(t[is_f], col("confidence")[is_f], "o")
        axs[3].set_ylabel("confidence")
        axs[3].set_xlabel("s since bag start")
        fig.suptitle(os.path.basename(a.npz))
        fig.tight_layout()
        fig.savefig(a.png, dpi=110)
    return 0


if __name__ == "__main__":
    sys.exit(main())
