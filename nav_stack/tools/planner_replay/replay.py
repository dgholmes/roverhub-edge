#!/usr/bin/env python3
"""Offline planner replay: NavFn against Smac State Lattice on a saved map.

A tool, not a CI test. Runs on an edge device with ROS 2 Humble and Nav2:

    python3 replay.py --map ~/maps/<map>/floor0_planning.yaml --cases cases.json --out out/

It starts a private planner stack -- map_server (the planning grid with unknown
turned occupied, as the live stack serves it), a static map -> base_link
transform, planner_server with both planners, a lifecycle manager -- in its own
ROS domain on localhost only, so the live navigation stack never sees it. The
global costmap and NavFn's settings are read from nav_stack/config/nav2_quad.yaml
(the one copy), so the replay plans on what the robot plans on, minus the live
obstacle layers.

For each case (a start pose and a goal) it asks each planner for a path with
ComputePathToPose(use_start=true) and measures, on the same grid:

  ok, ms         success and the planner's own planning_time
  length_m       path length
  near_share     share of the length with the centre within NEAR_M of an
                 obstacle (the 2026-11-12 metric)
  min_clear_m    nearest obstacle to the centre along the path
  hits           poses whose footprint (0.76 x 0.372 m, unpadded) covers an
                 occupied cell
  in_place       turns in place: count and total rotation (rad)
  sharp          heading changes over SHARP_DEG within SHARP_WINDOW_M

Starts close to obstacles are generated too (--near-starts): poses whose
centre is a given distance from the nearest occupied cell, facing along the
wall, marked by whether the footprint itself touches it.

Writes results.json and results.md under --out.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
NAV2_QUAD = HERE.parents[1] / "config" / "nav2_quad.yaml"
DOMAIN = "77"
NEAR_M = 0.3
SHARP_DEG = 30.0
SHARP_WINDOW_M = 0.2
FOOTPRINT = ((0.38, 0.186), (0.38, -0.186), (-0.38, -0.186), (-0.38, 0.186))
HALF_L, HALF_W = 0.38, 0.186
LATTICE_FILE = ("/opt/ros/humble/share/nav2_smac_planner/sample_primitives/"
                "5cm_resolution/0.5m_turning_radius/diff/output.json")


# ---- the grid -----------------------------------------------------------------------------

def read_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    parts, i = [], 0
    while len(parts) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    assert parts[0] == b"P5", parts[0]
    w, h, maxval = int(parts[1]), int(parts[2]), int(parts[3])
    assert maxval == 255
    return np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w)


def write_pgm(path: Path, img: np.ndarray) -> None:
    h, w = img.shape
    path.write_bytes(b"P5\n%d %d\n255\n" % (w, h) + img.astype(np.uint8).tobytes())


class Grid:
    """The planning grid with unknown as occupied, and its distance field."""

    def __init__(self, map_yaml: Path):
        meta = yaml.safe_load(map_yaml.read_text())
        img = read_pgm((map_yaml.parent / meta["image"]) if not os.path.isabs(meta["image"])
                       else Path(meta["image"]))
        p = (255.0 - img) / 255.0 if not meta.get("negate", 0) else img / 255.0
        self.occupied = p > meta["occupied_thresh"]
        self.free = p < meta["free_thresh"]
        self.blocked = ~self.free                  # unknown counts as occupied
        self.res = float(meta["resolution"])
        self.ox, self.oy = float(meta["origin"][0]), float(meta["origin"][1])
        self.h, self.w = img.shape
        import cv2
        self.dist = cv2.distanceTransform((~self.blocked).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        self.meta = meta

    def cell(self, x, y):
        c = int(math.floor((x - self.ox) / self.res))
        r = self.h - 1 - int(math.floor((y - self.oy) / self.res))
        return r, c

    def clearance(self, x, y) -> float:
        r, c = self.cell(x, y)
        if not (0 <= r < self.h and 0 <= c < self.w):
            return 0.0
        return float(self.dist[r, c])

    def footprint_hits(self, x, y, yaw) -> bool:
        ca, sa = math.cos(yaw), math.sin(yaw)
        step = self.res / 2
        for bx in np.arange(-HALF_L, HALF_L + 1e-9, step):
            for by in (-HALF_W, HALF_W):
                if self._blocked(x + bx * ca - by * sa, y + bx * sa + by * ca):
                    return True
        for by in np.arange(-HALF_W, HALF_W + 1e-9, step):
            for bx in (-HALF_L, HALF_L):
                if self._blocked(x + bx * ca - by * sa, y + bx * sa + by * ca):
                    return True
        return False

    def _blocked(self, x, y) -> bool:
        r, c = self.cell(x, y)
        return not (0 <= r < self.h and 0 <= c < self.w) or bool(self.blocked[r, c])

    def wall_yaw(self, x, y) -> float:
        """A heading along the nearest wall: across the distance gradient."""
        r, c = self.cell(x, y)
        gy = float(self.dist[max(r - 1, 0), c] - self.dist[min(r + 1, self.h - 1), c])
        gx = float(self.dist[r, min(c + 1, self.w - 1)] - self.dist[r, max(c - 1, 0)])
        return math.atan2(gy, gx) + math.pi / 2

    def save_unknown_as_occupied(self, out_dir: Path) -> Path:
        img = np.where(self.blocked & ~self.occupied, 0, np.where(self.free, 254, 0)).astype(np.uint8)
        img = np.where(self.occupied, 0, img)
        pgm = out_dir / "planning_uao.pgm"
        write_pgm(pgm, img)
        meta = dict(self.meta, image=str(pgm), mode="trinary", negate=0)
        y = out_dir / "planning_uao.yaml"
        y.write_text(yaml.safe_dump(meta))
        return y


# ---- metrics ---------------------------------------------------------------------------------

def path_metrics(grid: Grid, poses) -> dict:
    """poses: [(x, y, yaw or None)]."""
    if len(poses) < 2:
        return {"length_m": 0.0, "near_share": None, "min_clear_m": None, "hits": 0,
                "in_place_n": 0, "in_place_rad": 0.0, "sharp": 0}
    xy = np.array([(p[0], p[1]) for p in poses])
    seg = np.hypot(*np.diff(xy, axis=0).T)
    length = float(seg.sum())
    clear = np.array([grid.clearance(x, y) for x, y in xy])
    mid = (clear[:-1] + clear[1:]) / 2
    near = float(seg[mid < NEAR_M].sum() / length) if length > 0 else None
    # Headings: the planner's where given (Lattice), else the direction walked.
    yaws = []
    for i, (_, _, yaw) in enumerate(poses):
        if yaw is not None:
            yaws.append(yaw)
            continue
        j = min(i + 1, len(poses) - 1)
        k = max(j - 1, 0)
        yaws.append(math.atan2(poses[j][1] - poses[k][1], poses[j][0] - poses[k][0]))
    hits = sum(grid.footprint_hits(x, y, a) for (x, y, _), a in zip(poses, yaws, strict=True))
    in_place_n, in_place_rad, turning = 0, 0.0, False
    for i in range(1, len(poses)):
        d = math.hypot(poses[i][0] - poses[i - 1][0], poses[i][1] - poses[i - 1][1])
        dyaw = abs(math.remainder(yaws[i] - yaws[i - 1], math.tau))
        if d < 0.01 and dyaw > 0.05:
            in_place_rad += dyaw
            if not turning:
                in_place_n += 1
            turning = True
        else:
            turning = False
    # Sharp corners: heading of travel over SHARP_WINDOW_M either side.
    sharp, cum = 0, np.concatenate([[0.0], np.cumsum(seg)])
    last = -1e9
    for i in range(len(xy)):
        a = np.searchsorted(cum, cum[i] - SHARP_WINDOW_M)
        b = np.searchsorted(cum, cum[i] + SHARP_WINDOW_M)
        if a >= i or b <= i or b >= len(xy):
            continue
        h1 = math.atan2(*(xy[i] - xy[a])[::-1])
        h2 = math.atan2(*(xy[b] - xy[i])[::-1])
        if abs(math.degrees(math.remainder(h2 - h1, math.tau))) > SHARP_DEG and cum[i] - last > 2 * SHARP_WINDOW_M:
            sharp += 1
            last = cum[i]
    return {"length_m": round(length, 2), "near_share": None if near is None else round(near, 3),
            "min_clear_m": round(float(clear.min()), 3), "hits": int(hits),
            "in_place_n": in_place_n, "in_place_rad": round(in_place_rad, 2), "sharp": sharp}


# ---- the private stack -----------------------------------------------------------------------

def params(out_dir: Path, nav2_quad: Path = NAV2_QUAD) -> Path:
    quad = yaml.safe_load(nav2_quad.read_text())
    planner = quad["planner_server"]["ros__parameters"]
    planner["planner_plugins"] = ["GridBased", "Lattice"]
    planner["Lattice"] = {
        "plugin": "nav2_smac_planner/SmacPlannerLattice",
        "lattice_filepath": LATTICE_FILE,
        "allow_unknown": False,
        "tolerance": 0.25,
        "max_iterations": 1000000,
        "max_on_approach_iterations": 1000,
        "max_planning_time": 1.0,
        "analytic_expansion_ratio": 3.5,
        "analytic_expansion_max_length": 3.0,
        "reverse_penalty": 2.0,
        "change_penalty": 0.05,
        "non_straight_penalty": 1.05,
        "cost_penalty": 2.0,
        "rotation_penalty": 5.0,
        "retrospective_penalty": 0.015,
        "lookup_table_size": 20.0,
        "cache_obstacle_heuristic": False,
        "allow_reverse_expansion": False,
        "smooth_path": True,
        "smoother": {"max_iterations": 1000, "w_smooth": 0.3, "w_data": 0.2,
                     "tolerance": 1.0e-10, "do_refinement": True, "refinement_num": 2},
    }
    gc = quad["global_costmap"]["global_costmap"]["ros__parameters"]
    gc["plugins"] = ["static_layer", "inflation_layer"]
    gc["map_topic"] = "/planning_map"
    gc["static_layer"]["map_topic"] = "/planning_map"
    out = {"planner_server": {"ros__parameters": planner},
           "global_costmap": {"global_costmap": {"ros__parameters": gc}}}
    path = out_dir / "params.yaml"
    path.write_text(yaml.safe_dump(out))
    return path


def start_stack(map_yaml: Path, params_file: Path, log_dir: Path):
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, ROS_LOCALHOST_ONLY="1")
    cmds = {
        "map_server": ["ros2", "run", "nav2_map_server", "map_server", "--ros-args",
                       "-p", f"yaml_filename:={map_yaml}", "-p", "topic_name:=planning_map",
                       "-p", "frame_id:=map"],
        "tf": ["ros2", "run", "tf2_ros", "static_transform_publisher", "--frame-id", "map",
               "--child-frame-id", "base_link"],
        "planner_server": ["ros2", "run", "nav2_planner", "planner_server", "--ros-args",
                           "--params-file", str(params_file)],
        "lifecycle": ["ros2", "run", "nav2_lifecycle_manager", "lifecycle_manager", "--ros-args",
                      "-p", "node_names:=[map_server,planner_server]", "-p", "autostart:=true",
                      "-p", "bond_timeout:=0.0"],
    }
    procs = {}
    for name, cmd in cmds.items():
        f = open(log_dir / f"{name}.log", "w")
        procs[name] = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        time.sleep(1.0)
    return procs


def stop_stack(procs) -> None:
    for p in procs.values():
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    for p in procs.values():
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


# ---- planning --------------------------------------------------------------------------------

def plan_all(cases, planners, grid: Grid):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node("planner_replay")
    client = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=60.0):
        raise SystemExit("compute_path_to_pose never came up (see the logs in --out)")

    def pose(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    results = []
    for case in cases:
        sx, sy, syaw = case["start"]
        gx, gy, gyaw = case["goal"]
        row = dict(case, start_clear_m=round(grid.clearance(sx, sy), 3),
                   start_touches=grid.footprint_hits(sx, sy, syaw))
        for planner in planners:
            goal = ComputePathToPose.Goal()
            goal.start, goal.goal = pose(sx, sy, syaw), pose(gx, gy, gyaw)
            goal.planner_id, goal.use_start = planner, True
            t0 = time.monotonic()
            send = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
            handle = send.result()
            res = None
            if handle is not None and handle.accepted:
                fut = handle.get_result_async()
                rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
                res = fut.result()
            wall_ms = (time.monotonic() - t0) * 1000.0
            poses = []
            if res is not None and res.result.path.poses:
                for ps in res.result.path.poses:
                    q = ps.pose.orientation
                    yaw = 2 * math.atan2(q.z, q.w) if (abs(q.z) + abs(q.w - 1.0)) > 1e-9 else None
                    poses.append((ps.pose.position.x, ps.pose.position.y, yaw))
            ok = len(poses) >= 2
            ms = None
            if res is not None:
                d = res.result.planning_time
                ms = round(d.sec * 1000.0 + d.nanosec / 1e6, 1)
            m = path_metrics(grid, poses) if ok else {}
            row[planner] = dict(ok=ok, ms=ms, wall_ms=round(wall_ms, 1), **m)
            row[planner + "_path"] = [[round(x, 3), round(y, 3)] for x, y, _ in poses[::4]]
        results.append(row)
        print(json.dumps({k: v for k, v in row.items() if not k.endswith("_path")}), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return results


def near_starts(grid: Grid, distances, n, seed, area):
    """Starts whose centre is `d` from the nearest occupied cell, facing along
    the wall, inside `area` (x0, y0, x1, y1)."""
    rng = random.Random(seed)
    x0, y0, x1, y1 = area
    out = []
    for d in distances:
        r0, c0 = grid.cell(x0, y1)
        r1, c1 = grid.cell(x1, y0)
        sub = grid.dist[max(r0, 0):r1, max(c0, 0):c1]
        rows, cols = np.nonzero((np.abs(sub - d) <= grid.res / 2) & ~grid.blocked[max(r0, 0):r1, max(c0, 0):c1])
        idx = list(range(len(rows)))
        rng.shuffle(idx)
        for k in idx[:n]:
            r, c = rows[k] + max(r0, 0), cols[k] + max(c0, 0)
            x = grid.ox + (c + 0.5) * grid.res
            y = grid.oy + (grid.h - 1 - r + 0.5) * grid.res
            # Along the wall if the body fits that way, else any heading that
            # fits, else along the wall (and the start touches).
            yaw = grid.wall_yaw(x, y)
            if grid.footprint_hits(x, y, yaw):
                for k16 in range(16):
                    alt = yaw + k16 * math.pi / 8
                    if not grid.footprint_hits(x, y, alt):
                        yaw = alt
                        break
            out.append((d, x, y, yaw))
    return out


def markdown(results, planners) -> str:
    cols = ["ok", "ms", "length_m", "near_share", "min_clear_m", "hits", "in_place_n", "sharp"]
    lines = ["| case | start clear | " + " | ".join(f"{p} {c}" for p in planners for c in cols) + " |",
             "|" + "---|" * (2 + len(planners) * len(cols))]
    for r in results:
        cells = [r["name"], f"{r['start_clear_m']}{' (touches)' if r['start_touches'] else ''}"]
        for p in planners:
            m = r[p]
            cells += [str(m.get(c, "")) for c in cols]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", required=True, type=Path)
    ap.add_argument("--cases", required=True, type=Path, help="JSON: [{name, start:[x,y,yaw], goal:[x,y,yaw]}]")
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--near-starts", type=float, nargs="*", default=[],
                    help="centre-to-obstacle distances for generated starts")
    ap.add_argument("--near-n", type=int, default=4)
    ap.add_argument("--nav2-quad", type=Path, default=NAV2_QUAD, help="the nav2_quad.yaml to read")
    ap.add_argument("--near-area", type=float, nargs=4, default=None, metavar=("X0", "Y0", "X1", "Y1"))
    ap.add_argument("--near-goal", type=float, nargs=3, default=None, metavar=("X", "Y", "YAW"))
    args = ap.parse_args(argv)
    # The client joins the private stack, never the live one.
    os.environ["ROS_DOMAIN_ID"], os.environ["ROS_LOCALHOST_ONLY"] = DOMAIN, "1"
    args.out = args.out.expanduser().resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    grid = Grid(args.map.expanduser())
    cases = json.loads(args.cases.read_text())
    if args.near_starts and args.near_area and args.near_goal:
        for i, (d, x, y, yaw) in enumerate(near_starts(grid, args.near_starts, args.near_n, 7, args.near_area)):
            cases.append({"name": f"near {d:.2f} #{i}", "start": [x, y, yaw], "goal": list(args.near_goal)})
    map_yaml = grid.save_unknown_as_occupied(args.out)
    procs = start_stack(map_yaml, params(args.out, args.nav2_quad.expanduser()), args.out)
    planners = ["GridBased", "Lattice"]
    try:
        time.sleep(5.0)
        results = plan_all(cases, planners, grid)
    finally:
        stop_stack(procs)
    (args.out / "results.json").write_text(json.dumps(results, indent=1))
    (args.out / "results.md").write_text(markdown(results, planners) + "\n")
    print(markdown(results, planners))
    return 0


if __name__ == "__main__":
    sys.exit(main())
