#!/usr/bin/env python3
"""Per-walk counts from nav.log: what Nav2 did on each walk.

    python3 nav_stack/nav_stack/walk_report.py ~/nav_logs/nav.log
    python3 nav_stack/nav_stack/walk_report.py ~/nav_logs/nav.log --last 3

The bridge's "walk score" line (robot_bridge/walk_score.py, in its journal)
says how the walk LOOKED: distance against the plan, heading change per metre,
time turning on the spot, route changes. This says WHY, from Nav2's own log --
one row per "Begin navigating":

    controller aborts   FollowPath really failed ("detected collision ahead" and
                        the like). Humble also logs "Aborting handle" when a new
                        path replaces the one being followed; those are counted
                        as new paths, not aborts (an abort line followed by
                        "Passing new path to controller").
    plan failures       the planner found no path.
    new paths           "Passing new path to controller": every replan handed
                        on, same route or not.
    clears              costmap clears asked for by the behaviour tree.
    spins / waits       recovery behaviours run (spins that hit "Collision
                        Ahead" counted apart).
    tick overruns       "Behavior Tree tick rate ... was exceeded": the CPU
                        could not keep up with the tree.

What 2026-11-19's six walks read (the "Natural Walking Plan"): up to 14
controller aborts, 38 new paths and 3 failed spins per walk. The targets after
the fix: 0 aborts and 0 spins on an open route, new paths only when the way was
blocked.

Pure parsing (parse_walks) and plain printing; no ROS. Runs by path, like
ghost_check.py. Tested in tests/test_walk_report.py on canned log lines.
"""
from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass, field
from typing import Iterable, Optional

_STAMP = re.compile(r"\[(\d{9,11}\.\d+)\]")
_BEGIN = re.compile(r"Begin navigating from current location \(([-\d.]+), ([-\d.]+)\) "
                    r"to \(([-\d.]+), ([-\d.]+)\)")


@dataclass
class Walk:
    start_t: float
    start: tuple[float, float]
    goal: tuple[float, float]
    end_t: Optional[float] = None
    outcome: str = "running or not logged"
    controller_aborts: int = 0
    collision_ahead: int = 0
    plan_failures: int = 0
    new_paths: int = 0
    clears: int = 0
    spins: int = 0
    spins_blocked: int = 0
    waits: int = 0
    tick_overruns: int = 0
    last_t: float = field(default=0.0)
    _abort_pending: bool = field(default=False, repr=False)
    _controller_error: bool = field(default=False, repr=False)

    @property
    def duration_s(self) -> float:
        return (self.end_t if self.end_t is not None else self.last_t) - self.start_t

    def row(self) -> str:
        return (f"({self.start[0]:.2f}, {self.start[1]:.2f}) -> ({self.goal[0]:.2f}, "
                f"{self.goal[1]:.2f})  {self.duration_s:5.0f} s  {self.outcome:<10}  "
                f"aborts {self.controller_aborts:>3} (collision ahead {self.collision_ahead})  "
                f"plan failures {self.plan_failures:>3}  new paths {self.new_paths:>3}  "
                f"clears {self.clears:>3}  spins {self.spins} ({self.spins_blocked} blocked)  "
                f"waits {self.waits}  tick overruns {self.tick_overruns}")


def _outcome(line: str) -> Optional[str]:
    if "bt_navigator" not in line:
        return None
    if "Goal succeeded" in line:
        return "succeeded"
    if "Goal canceled" in line or "Goal was canceled" in line:
        return "canceled"
    if "[navigate_to_pose]" in line and "Aborting handle" in line:
        return "aborted"
    if "[navigate_through_poses]" in line and "Aborting handle" in line:
        return "aborted"
    return None


def parse_walks(lines: Iterable[str]) -> list[Walk]:
    walks: list[Walk] = []
    walk: Optional[Walk] = None
    for line in lines:
        m = _STAMP.search(line)
        t = float(m.group(1)) if m else None
        b = _BEGIN.search(line)
        if b and t is not None:
            if walk is not None and walk.end_t is None:
                walk.end_t = t
                walk.outcome = "replaced"
            x0, y0, x1, y1 = (float(v) for v in b.groups())
            walk = Walk(start_t=t, start=(x0, y0), goal=(x1, y1), last_t=t)
            walks.append(walk)
            continue
        if walk is None or walk.end_t is not None:
            continue
        if t is not None:
            walk.last_t = t
        if "controller_server" in line and "[follow_path]" in line and "Aborting handle" in line:
            if walk._abort_pending:
                walk.controller_aborts += 1
                walk._abort_pending = False
            if walk._controller_error:
                walk.controller_aborts += 1    # straight after an ERROR: a real failure
            else:
                walk._abort_pending = True
            walk._controller_error = False
            continue
        if "controller_server" in line:
            walk._controller_error = "[ERROR]" in line
        if walk._abort_pending and "controller_server" in line:
            # The next controller line says which it was: a hand-over to a
            # new path, or a real failure.
            if "Passing new path to controller" not in line:
                walk.controller_aborts += 1
            walk._abort_pending = False
        if "detected collision ahead" in line:
            walk.collision_ahead += 1
        if "failed to create plan" in line:
            walk.plan_failures += 1
        if "Passing new path to controller" in line:
            walk.new_paths += 1
        if "Received request to clear entirely" in line:
            walk.clears += 1
        if "Running spin" in line:
            walk.spins += 1
        if "Collision Ahead - Exiting Spin" in line:
            walk.spins_blocked += 1
        if "Running wait" in line:
            walk.waits += 1
        if "tick rate" in line and "exceeded" in line:
            walk.tick_overruns += 1
        out = _outcome(line)
        if out is not None:
            if walk._abort_pending:
                walk.controller_aborts += 1
                walk._abort_pending = False
            walk.outcome = out
            walk.end_t = t if t is not None else walk.last_t
    return walks


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Per-walk counts from Nav2's nav.log.")
    parser.add_argument("log", nargs="?", default="~/nav_logs/nav.log")
    parser.add_argument("--last", type=int, default=0, help="only the last N walks")
    args = parser.parse_args(argv)
    import os
    path = os.path.expanduser(args.log)
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            walks = parse_walks(f)
    except OSError as e:
        print(f"walk_report: cannot read {path}: {e}", file=sys.stderr)
        return 1
    if args.last > 0:
        walks = walks[-args.last:]
    if not walks:
        print(f"walk_report: no walks in {path}")
        return 0
    for w in walks:
        print(w.row())
    return 0


if __name__ == "__main__":
    sys.exit(main())
