"""Launch-time checks for nav.launch.py, kept free of ROS so tests can run them.

nav.launch.py calls these from OpaqueFunctions placed before any node, and
raises on a problem: `ros2 launch` then prints the message and exits non-zero
with nothing started.
"""
from __future__ import annotations

import os
from typing import Callable

PLANNING_GRID_TOOL = "tools/map_prep/planning_grid.py (root repo)"

# Only an explicit false switches Nav2 off. launch's IfCondition accepts
# true/false/1/0 in any case and raises on anything else; here anything that is
# not explicitly false is treated as Nav2 ON, so an odd value still demands a
# planning map rather than skipping the check.
_FALSE = ("false", "0")


def nav2_requested(nav2: str) -> bool:
    return nav2.strip().lower() not in _FALSE


def planning_map_problem(nav2: str, planning_map: str,
                         isfile: Callable[[str], bool] = os.path.isfile) -> str | None:
    """Why this launch must not start, or None if it may.

    With Nav2 on, the planner needs the PLANNING GRID. Without one, the global
    costmap would wait on /planning_map forever, or -- worse, if someone
    pointed it back at /map -- plan on the localisation map, whose unknown
    space is not "never walked". So a missing planning map is a refusal, never
    a fallback. With nav2:=false nothing plans and it is not needed.
    """
    if not nav2_requested(nav2):
        return None
    path = planning_map.strip()
    if not path:
        return ("nav2:=true needs planning_map:=<planning grid .yaml>, made by "
                f"{PLANNING_GRID_TOOL}. The localisation map is not a planning "
                "map. For localisation only, launch with nav2:=false.")
    if not isfile(path):
        return (f"planning_map:={path} does not exist. Make it with "
                f"{PLANNING_GRID_TOOL}.")
    return None


_TRUE = ("true", "1")


def obstacle_cloud_params(obstacle_cloud: str, base: str, overlay: str) -> str:
    """The parameter file to load AFTER `base` for obstacle_cloud:=<value>.

    On: `overlay` (config/obstacle_cloud.yaml), which turns the low band on in
    cloud_to_scan and adds the voxel layer to the local costmap. Off: `base`
    again -- loading the same file twice sets the same values, so the effective
    parameters are exactly `base`'s, i.e. the stack as it is without the
    obstacle cloud.

    Strict, unlike nav2_requested: an argument that is not plainly true or
    false (true/false/1/0, any case) is refused, because a typo that silently
    left a safety layer off -- or on, untested -- is worse than no launch.
    """
    value = obstacle_cloud.strip().lower()
    if value in _TRUE:
        return overlay
    if value in _FALSE:
        return base
    raise ValueError(f"obstacle_cloud:={obstacle_cloud!r} -- use true or false")
