#!/usr/bin/env python3
"""Ghost check: how much of the floor the survey calls free is marked solid now.

WHY
---
On 2026-11-19 the robot, standing still in the office, had 68 % of the cells
within 1 m of it that the planning grid calls FREE marked LETHAL in the global
costmap (55 % within 2 m, 6.3 % of the whole map). Those marks came from the
live layers (the obstacle cloud's voxel layer above all), and the voxel layer
only clears a mark when a ray passes through it to a point beyond -- over open
floor, with only the 0.05-0.9 m band published, none ever does. The planner
routed round them (whole new routes), RPP stopped for them ("collision
ahead"), and the spin recovery failed on them. Clearing both costmaps made the
same goal walkable at once.

So before a walk, and after any change to the obstacle layers: compare
/global_costmap/costmap with /planning_map, cell by cell (same frame, origin
and resolution -- the planning grid IS the global costmap's static layer), and
report the share of planning-free cells the costmap now holds lethal, in boxes
of 1, 2 and 3 m round the robot. A real chair or a person standing near the
robot adds a few per cent; tens of per cent is ghosts.

READ-ONLY: it subscribes to two latched grids and reads one transform.

    python3 nav_stack/nav_stack/ghost_check.py            # one line, for nav_check.sh
    python3 nav_stack/nav_stack/ghost_check.py --picture  # and a map of the 3 m box

The line is "VERDICT<TAB>detail", VERDICT one of PASS / WARN / FAIL / SKIP, and
the exit code is 0 unless something could not be read (then 0 with SKIP: this
check never stops nav_check on its own account). The arithmetic is the pure
functions below, tested without ROS in tests/test_ghost_check.py.
"""
from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

# OccupancyGrid values: the costmap publishes 100 for lethal, 99 inscribed;
# the planning grid 0 free, 100 occupied, -1 unknown.
LETHAL = 100
FREE = 0
RADII_M = (1.0, 2.0, 3.0)
# The verdict reads the 2 m box: where the robot's next few steps are.
VERDICT_RADIUS_M = 2.0
# Up to PASS_SHARE a chair, a bag or a person beside the robot; past
# FAIL_SHARE the robot will spend the walk avoiding things that are not there.
PASS_SHARE = 0.05
FAIL_SHARE = 0.20


@dataclass(frozen=True)
class BoxShare:
    radius_m: float
    free: int      # cells the planning grid calls free, in the box
    ghosts: int    # of those, cells the costmap holds lethal

    @property
    def share(self) -> Optional[float]:
        return self.ghosts / self.free if self.free else None


def same_geometry(a_shape, a_origin, a_res, b_shape, b_origin, b_res, tol=1e-3) -> bool:
    return (tuple(a_shape) == tuple(b_shape) and abs(a_res - b_res) < tol * a_res
            and abs(a_origin[0] - b_origin[0]) < tol and abs(a_origin[1] - b_origin[1]) < tol)


def ghost_mask(planning: np.ndarray, costmap: np.ndarray) -> np.ndarray:
    """Cells the planning grid calls free and the costmap holds lethal."""
    return (planning == FREE) & (costmap == LETHAL)


def box_shares(planning: np.ndarray, costmap: np.ndarray, centre_rc: tuple[int, int],
               resolution: float, radii_m: Sequence[float] = RADII_M) -> list[BoxShare]:
    """For each radius, the square box of half-width `radius` round
    `centre_rc` (row, col), clipped to the grid."""
    ghosts = ghost_mask(planning, costmap)
    free = planning == FREE
    rows, cols = planning.shape
    r0, c0 = centre_rc
    out = []
    for radius in radii_m:
        k = int(round(radius / resolution))
        sl = (slice(max(r0 - k, 0), min(r0 + k + 1, rows)),
              slice(max(c0 - k, 0), min(c0 + k + 1, cols)))
        out.append(BoxShare(radius, int(free[sl].sum()), int(ghosts[sl].sum())))
    return out


def whole_map_share(planning: np.ndarray, costmap: np.ndarray) -> BoxShare:
    free = int((planning == FREE).sum())
    return BoxShare(float("inf"), free, int(ghost_mask(planning, costmap).sum()))


def verdict(boxes: Sequence[BoxShare], whole: BoxShare) -> tuple[str, str]:
    """(PASS/WARN/FAIL, detail) from the VERDICT_RADIUS_M box."""
    by_radius = {b.radius_m: b for b in boxes}
    key = by_radius.get(VERDICT_RADIUS_M)
    parts = []
    for b in boxes:
        s = b.share
        parts.append(f"{b.radius_m:g} m {'-' if s is None else f'{100 * s:.0f} %'}")
    ws = whole.share
    parts.append(f"map {'-' if ws is None else f'{100 * ws:.1f} %'}")
    detail = "survey-free cells marked solid: " + ", ".join(parts)
    if key is None or key.share is None:
        return "SKIP", detail + " (no planning-free cells near the robot)"
    if key.share >= FAIL_SHARE:
        return "FAIL", detail + (" -- ghost obstacles: the robot will detour round and stop "
                                 "for things that are not there; clear the costmaps and check "
                                 "the obstacle layers (guide 15 §7.5)")
    if key.share >= PASS_SHARE:
        return "WARN", detail + " -- more than a chair's worth near the robot; look at it in RViz"
    return "PASS", detail


def picture(planning: np.ndarray, costmap: np.ndarray, centre_rc: tuple[int, int],
            resolution: float, radius_m: float = 3.0) -> list[str]:
    """Rows of text, north up, one character per cell across and every other
    cell down: '#' ghost, 'X' not free on the planning grid, '+' costmap
    inscribed, '.' inflated, ' ' free, 'R' the robot."""
    k = int(round(radius_m / resolution))
    r0, c0 = centre_rc
    rows = []
    for r in range(min(r0 + k, planning.shape[0] - 1), max(r0 - k, 0) - 1, -2):
        line = []
        for c in range(max(c0 - k, 0), min(c0 + k + 1, planning.shape[1])):
            if abs(r - r0) <= 1 and c == c0:
                line.append("R")
            elif planning[r, c] != FREE:
                line.append("X")
            elif costmap[r, c] == LETHAL:
                line.append("#")
            elif costmap[r, c] >= 99:
                line.append("+")
            elif costmap[r, c] > 0:
                line.append(".")
            else:
                line.append(" ")
        rows.append("".join(line))
    return rows


# ---- ROS side (on the device only) -------------------------------------------------------


def _grid(msg) -> tuple[np.ndarray, tuple[float, float], float]:
    info = msg.info
    arr = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
    return arr, (info.origin.position.x, info.origin.position.y), info.resolution


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--picture", action="store_true", help="also draw the 3 m box")
    parser.add_argument("--timeout", type=float, default=20.0)
    args = parser.parse_args(argv)
    try:
        import rclpy
        import tf2_ros
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    except ImportError as e:
        print(f"SKIP\tROS 2 not importable ({e}): source /opt/ros/humble/setup.bash")
        return 0
    rclpy.init()
    node = rclpy.create_node("ghost_check_ro")
    got: dict = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    for topic in ("/planning_map", "/global_costmap/costmap"):
        node.create_subscription(OccupancyGrid, topic,
                                 (lambda t: lambda m: got.setdefault(t, m))(topic), latched)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    pose = None
    deadline = node.get_clock().now().nanoseconds + args.timeout * 1e9
    try:
        while node.get_clock().now().nanoseconds < deadline and (len(got) < 2 or pose is None):
            rclpy.spin_once(node, timeout_sec=0.3)
            try:
                tr = buf.lookup_transform("map", "base_link", rclpy.time.Time())
                pose = (tr.transform.translation.x, tr.transform.translation.y)
            except Exception:  # noqa: BLE001 -- not yet, or not placed
                pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    missing = [t for t in ("/planning_map", "/global_costmap/costmap") if t not in got]
    if missing:
        print(f"SKIP\tno {' or '.join(missing)} within {args.timeout:.0f} s (Nav2 not running?)")
        return 0
    if pose is None:
        print("SKIP\tno map -> base_link transform: the robot is not placed")
        return 0
    planning, p_origin, p_res = _grid(got["/planning_map"])
    costmap, c_origin, c_res = _grid(got["/global_costmap/costmap"])
    if not same_geometry(planning.shape, p_origin, p_res, costmap.shape, c_origin, c_res):
        print(f"WARN\tthe global costmap ({costmap.shape}, {c_origin}, {c_res}) is not laid out "
              f"like /planning_map ({planning.shape}, {p_origin}, {p_res}); cannot compare")
        return 0
    centre = (int((pose[1] - p_origin[1]) / p_res), int((pose[0] - p_origin[0]) / p_res))
    if not (0 <= centre[0] < planning.shape[0] and 0 <= centre[1] < planning.shape[1]):
        print(f"WARN\tthe robot ({pose[0]:.2f}, {pose[1]:.2f}) is outside the planning grid")
        return 0
    boxes = box_shares(planning, costmap, centre, p_res)
    v, detail = verdict(boxes, whole_map_share(planning, costmap))
    print(f"{v}\t{detail} (robot at {pose[0]:.2f}, {pose[1]:.2f})")
    if args.picture:
        print("  '#' marked solid on survey-free floor, 'X' not free on the survey, 'R' robot; north up")
        for row in picture(planning, costmap, centre, p_res):
            print("  " + row)
    return 0


if __name__ == "__main__":
    sys.exit(main())
