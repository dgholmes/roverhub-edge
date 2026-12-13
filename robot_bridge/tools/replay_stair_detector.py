"""Replay the stair detector over a recorded bag extract (2026-12-12).

Input: the npz written by extract_pc2.py (docs/research-notes/_inbox/
2026-12-12-stairs-tools/): xyz (all frames concatenated, Livox frame),
offsets, stamps (ns), imu (stamp, log_time, ax, ay, az in g), foot
(robot-clock stamp, log_time, x, y, z, qx, qy, qz, qw). Optional: an AMCL
track (t s, x, y, yaw) and the site map, for ground truth.

Every frame is levelled with the lidar's OWN accelerometer (the Livox IMU,
averaged over +-0.5 s, footfalls dropped) through the same public helper the
bridge would use (stair_detector.lidar_cloud_to_body), then searched with no
prior, all headings. Where AMCL and a map staircase exist, the detection is
put in the map and compared with the nearest flight.

    python tools/replay_stair_detector.py BAG.npz --amcl amcl.npy --map map.json \\
        --csv out.csv --png out.png

The PNG needs matplotlib (not in the bridge venv: run with a Python that has
it); the CSV does not.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from stair_detector import (  # noqa: E402
    SensorMount,
    StairTracker,
    average_accel,
    detect_stairs,
    lidar_cloud_to_body,
)

# base_link -> lidar on the X1 backpack: x, y from nav.launch.py (lidar_x /
# lidar_y; yaw measured -1 deg, taken as 0); roll and pitch MEASURED from the
# Livox accelerometer with the robot standing still on the ground floor, back
# down at the end of this bag (frames 948-959): roll -1.59 deg, pitch 20.49 deg
# nose-down. z is left at 0, so heights are relative to the lidar.
MOUNT = SensorMount(x=0.234, y=0.015, z=0.0, roll=math.radians(-1.59), pitch=math.radians(20.49))
# The floor, relative to the lidar, standing: measured on the same frames
# (median of estimate_ground_z, -0.567 m). Passed as the ground guess: without
# it the lowest level in view at the foot of the flight is tread 1, not the
# floor (the lidar cannot see the floor at its feet), and every edge comes out
# one tread too far. Sensitivity on the foot frames: -0.567 and -0.62 give the
# same edge (0.88 m), -0.67 puts it one tread nearer in 30 % of frames, so the
# caller's floor must be good to about a third of a riser. It is a STANDING
# value: on the flight (body pitched) or a landing it is wrong; pass
# --no-ground there (or a per-posture height from the body).
GROUND_Z = -0.567


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def load_flights(map_path):
    """[(name, start_xy, end_xy, heading, riser, rise_z0)] from every staircase."""
    if not map_path:
        return []
    m = json.load(open(map_path, encoding="utf-8"))
    out = []
    for sc in m.get("staircases", []):
        n = 0
        for seg in sc["path"]:
            if seg["kind"] != "flight":
                continue
            n += 1
            s, e = seg["start_xyz"], seg["end_xyz"]
            heading = math.atan2(e[1] - s[1], e[0] - s[0])
            riser = (e[2] - s[2]) / seg["steps"] if seg.get("steps") else None
            out.append((f"{sc['staircase_id']}/f{n}", (s[0], s[1]), (e[0], e[1]), heading, riser, s[2]))
    return out


def segment_of(t_s, foot_z):
    """The bag's phases, from the foot odometry's height (the robot climbed
    flight 1, stood on the landing, turned, came back down)."""
    if foot_z < 0.4 and t_s < 300:
        return "foot"
    if foot_z >= 1.9:
        return "landing"
    if t_s < 300:
        return "climb"
    if foot_z > 0.2:
        return "descent"
    return "return"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("--amcl")
    ap.add_argument("--map")
    ap.add_argument("--csv", required=True)
    ap.add_argument("--png")
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--no-ground", action="store_true", help="estimate the floor from the points only")
    args = ap.parse_args(argv)

    d = np.load(args.npz)
    xyz, offs, stamps, imu, foot = d["xyz"], d["offsets"], d["stamps"], d["imu"], d["foot"]
    amcl = np.load(args.amcl) if args.amcl else None
    flights = load_flights(args.map)
    t0 = stamps[0]
    rows = []
    tracker = StairTracker(confirm_after=3)
    for k in range(0, len(stamps), args.every):
        st = stamps[k]
        t_s = (st - t0) / 1e9
        j0, j1 = np.searchsorted(imu[:, 0], [st - 5e8, st + 5e8])
        acc = average_accel(imu[j0:j1, 2:5], g=1.0, max_dev=0.1)
        jf = min(np.searchsorted(foot[:, 1], st), len(foot) - 1)
        fz = float(foot[jf, 4])
        row = {"frame": k, "t_s": round(t_s, 2), "segment": segment_of(t_s, fz), "foot_z": round(fz, 3),
               "imu_ok": acc is not None}
        if acc is None:
            rows.append(row)
            continue
        det = None
        raw = xyz[offs[k]:offs[k + 1]].astype(float)
        raw = raw[np.linalg.norm(raw, axis=1) > 0.1]
        body = lidar_cloud_to_body(raw, MOUNT, sensor_accel=acc)
        tic = time.perf_counter()
        det = detect_stairs(body, ground_z=None if args.no_ground else GROUND_Z, sensor_xy=(MOUNT.x, MOUNT.y))
        row["ms"] = round((time.perf_counter() - tic) * 1000)
        if det is not None:
            row.update(direction=det.direction, edge_x=round(det.edge_xy[0], 3), edge_y=round(det.edge_xy[1], 3),
                       heading_deg=round(math.degrees(det.heading_rad), 1), riser_m=round(det.riser_m, 4),
                       tread_m=round(det.tread_m, 4), pitch_deg=round(det.pitch_deg, 1),
                       width_m=round(det.width_m, 2), steps_seen=det.steps_seen,
                       confidence=round(det.confidence, 3), residual_m=round(det.residual_m, 4),
                       ground_z=round(det.ground_z, 3), ground_observed=det.ground_observed,
                       extrapolated_steps=det.edge_extrapolated_steps)
            if amcl is not None and flights:
                ia = np.searchsorted(amcl[:, 0], st / 1e9) - 1
                if ia >= 0:
                    ax, ay, ayaw = amcl[ia, 1:4]
                    c, s = math.cos(ayaw), math.sin(ayaw)
                    ex = ax + c * det.edge_xy[0] - s * det.edge_xy[1]
                    ey = ay + s * det.edge_xy[0] + c * det.edge_xy[1]
                    hm = _wrap(ayaw + det.heading_rad)
                    best = None
                    for name, sxy, exy, fh, riser, _ in flights:
                        ref = sxy if det.direction == "up" else exy
                        dh = math.degrees(_wrap(hm - fh))
                        dist = math.hypot(ex - ref[0], ey - ref[1])
                        if best is None or abs(dh) / 10 + dist < best[0]:
                            along = (ex - ref[0]) * math.cos(fh) + (ey - ref[1]) * math.sin(fh)
                            lat = -(ex - ref[0]) * math.sin(fh) + (ey - ref[1]) * math.cos(fh)
                            best = (abs(dh) / 10 + dist, name, dh, along, lat, riser)
                    row.update(map_x=round(ex, 3), map_y=round(ey, 3), map_heading_deg=round(math.degrees(hm), 1),
                               flight=best[1], d_heading_deg=round(best[2], 1), d_along_m=round(best[3], 3),
                               d_lateral_m=round(best[4], 3),
                               map_riser_m=None if best[5] is None else round(best[5], 4))
        # temporal confirmation in the foot-odometry frame (flat x, y, yaw)
        q = foot[jf, 5:9]
        odom = (float(foot[jf, 2]), float(foot[jf, 3]),
                math.atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)))
        track = tracker.update(det, odom)
        row["confirmed"] = bool(track is not None and track.confirmed)
        if track is not None and track.confirmed:
            row["track_riser_m"] = round(track.riser_m, 4)
            row["track_hits"] = track.hits
        rows.append(row)
        if k % 50 == 0:
            print(k, row.get("segment"), row.get("direction"), row.get("riser_m"), row.get("confidence"),
                  row.get("ms"), flush=True)

    keys = []
    for r in rows:
        for key in r:
            if key not in keys:
                keys.append(key)
    with open(args.csv, "w", newline="", encoding="utf-8") as fh:
        wr = csv.DictWriter(fh, fieldnames=keys)
        wr.writeheader()
        wr.writerows(rows)
    summarise(rows)
    if args.png:
        plot(rows, args.png)


def summarise(rows):
    segs = {}
    for r in rows:
        segs.setdefault(r["segment"], []).append(r)
    for name, rs in segs.items():
        det = [r for r in rs if r.get("direction")]
        conf = sum(1 for r in rs if r.get("confirmed"))
        print(f"{name}: {len(det)}/{len(rs)} frames detect stairs, {conf} with a confirmed track")
        for direction in ("up", "down"):
            dd = [r for r in det if r["direction"] == direction]
            if not dd:
                continue
            rz = np.array([float(r["riser_m"]) for r in dd])
            tr = np.array([float(r["tread_m"]) for r in dd])
            if np.all(np.isnan(rz)):
                rz = tr = np.array([0.0])  # drop edges only: no step size measured
            print(f"   {direction}: n={len(dd)} riser median {np.nanmedian(rz):.3f} (IQR {np.nanpercentile(rz, 25):.3f}-"
                  f"{np.nanpercentile(rz, 75):.3f}) tread median {np.nanmedian(tr):.3f} "
                  f"conf median {np.median([r['confidence'] for r in dd]):.2f}")
            fl = [r for r in dd if "flight" in r]
            if fl:
                print(f"      vs map: d_heading median {np.median([r['d_heading_deg'] for r in fl]):+.1f} deg, "
                      f"d_along {np.median([r['d_along_m'] for r in fl]):+.2f} m, "
                      f"d_lateral {np.median([r['d_lateral_m'] for r in fl]):+.2f} m, flights "
                      f"{sorted(set(r['flight'] for r in fl))}")


def plot(rows, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib missing: no PNG")
        return
    t = np.array([r["t_s"] for r in rows])
    fig, axs = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    colours = {"up": "tab:blue", "down": "tab:orange"}
    for direction, col in colours.items():
        rr = [r for r in rows if r.get("direction") == direction]
        if not rr:
            continue
        tt = [r["t_s"] for r in rr]
        axs[0].scatter(tt, [r["riser_m"] for r in rr], s=8, c=col, label=f"riser ({direction})")
        axs[0].scatter(tt, [r["tread_m"] for r in rr], s=8, c=col, marker="x", label=f"tread ({direction})")
        axs[1].scatter(tt, [r["confidence"] for r in rr], s=8, c=col, label=direction)
        axs[2].scatter(tt, [r["heading_deg"] for r in rr], s=8, c=col, label=f"ascent heading, body ({direction})")
        axs[3].scatter(tt, [math.hypot(r["edge_x"], r["edge_y"]) for r in rr], s=8, c=col,
                       label=f"edge distance ({direction})")
    axs[0].axhline(0.164, color="k", lw=0.8, ls="--", label="map riser 0.164")
    axs[0].set_ylabel("m")
    axs[0].legend(fontsize=7, ncol=3)
    axs[1].set_ylabel("confidence")
    axs[1].set_ylim(0, 1.05)
    axs[2].set_ylabel("deg")
    axs[2].legend(fontsize=7)
    axs[3].set_ylabel("m")
    axs[3].legend(fontsize=7)
    fz = np.array([r["foot_z"] for r in rows])
    ax2 = axs[3].twinx()
    ax2.plot(t, fz, color="grey", lw=0.8)
    ax2.set_ylabel("foot odom z (m)", color="grey")
    seg_prev = None
    for r in rows:
        if r["segment"] != seg_prev:
            for ax in axs:
                ax.axvline(r["t_s"], color="grey", lw=0.5, ls=":")
            axs[0].text(r["t_s"], axs[0].get_ylim()[1] if seg_prev else 0.4, r["segment"], fontsize=7)
            seg_prev = r["segment"]
    axs[3].set_xlabel("s since bag start (2026-12-11 stairs walk, lidar frames at 2 Hz)")
    fig.suptitle("Stair detector replay, no prior, every heading searched")
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    print("wrote", path)


if __name__ == "__main__":
    main()
