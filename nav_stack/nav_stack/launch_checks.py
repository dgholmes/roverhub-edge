"""Launch-time checks for nav.launch.py, kept free of ROS so tests can run them.

nav.launch.py calls these from OpaqueFunctions placed before any node, and
raises on a problem: `ros2 launch` then prints the message and exits non-zero
with nothing started. (The files those OpaqueFunctions WRITE -- the rendered
obstacle overlay and the planning grid with unknown as occupied -- are made by
obstacle_overlay.py and unknown_as_occupied.py.)
"""
from __future__ import annotations

import os
import re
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
_AUTO = "auto"


def obstacle_cloud_enabled(obstacle_cloud: str, nav2: str) -> bool:
    """Whether obstacle_cloud:=<value> turns the obstacle cloud on.

    `auto`, the launch default, means "on whenever Nav2 plans": with nav2 on
    the planning map is required, and the global costmap's live layers -- the
    planner's only way round something new -- read /obstacle_cloud. With
    nav2:=false nothing reads it, so auto is off. true/false force it.

    On, nav.launch.py loads the rendered config/obstacle_cloud.yaml after
    nav2_quad.yaml (the low band in cloud_to_scan, a voxel layer in the local
    costmap, two live layers in the global one) and serves the planning grid
    with unknown as occupied. Off, it loads nav2_quad.yaml a second time --
    the same values, so the stack is exactly nav2_quad.yaml's -- and serves
    the planning grid as it is.

    Strict, unlike nav2_requested: an argument that is not plainly auto, true
    or false (true/false/1/0, any case) is refused, because a typo that
    silently left a safety layer off -- or on, untested -- is worse than no
    launch.
    """
    value = obstacle_cloud.strip().lower()
    if value in _TRUE:
        return True
    if value in _FALSE:
        return False
    if value == _AUTO:
        return nav2_requested(nav2)
    raise ValueError(f"obstacle_cloud:={obstacle_cloud!r} -- use auto, true or false")


STVL_PACKAGE = "spatio_temporal_voxel_layer"
STVL_APT = "ros-humble-spatio-temporal-voxel-layer"
OBSTACLE_MEMORY_MODES = ("auto", "decay", "voxel")


def obstacle_memory_mode(value: str, stvl_installed: bool) -> tuple[str, str | None]:
    """(mode, warning) for obstacle_memory:=<value>: how the costmaps REMEMBER
    what the obstacle cloud marked.

      decay  the spatio-temporal voxel layer: a mark expires a few seconds
             after the lidar last saw it (obstacle_overlay.MARK_LIFETIME_S).
      voxel  Nav2's VoxelLayer, as before 2026-11-19: a mark stays until a ray
             passes through it, and over open floor none ever does -- on
             2026-11-19 that left 55 % of the free floor within 2 m of the
             robot marked solid (ghost_check.py), and every walk detoured,
             stopped and spun round it.
      auto   decay when the package is installed, else voxel WITH a warning.

    `decay` asked for and not installed refuses the launch: someone chose it
    on purpose. Anything else not in OBSTACLE_MEMORY_MODES is refused too.
    """
    v = value.strip().lower()
    if v not in OBSTACLE_MEMORY_MODES:
        raise ValueError(f"obstacle_memory:={value!r} -- use auto, decay or voxel")
    if v == "decay" and not stvl_installed:
        raise ValueError(f"obstacle_memory:=decay needs {STVL_PACKAGE}: "
                         f"sudo apt install {STVL_APT}")
    if v == "auto":
        if stvl_installed:
            return "decay", None
        return "voxel", (f"obstacle marks NEVER EXPIRE: {STVL_PACKAGE} is not installed, so the "
                         f"costmaps use VoxelLayer, which keeps ghost obstacles until the costmap "
                         f"is cleared. Install it: sudo apt install {STVL_APT}")
    return v, None


CONTROLLERS = ("mppi", "rpp")


def controller_choice(value: str) -> str:
    """controller:=<value> -> "mppi" or "rpp" (2026-11-19).

    mppi (the default) loads config/controller_mppi.yaml on top of
    nav2_quad.yaml: a controller that steers round things and turns while
    walking. rpp loads nothing more: nav2_quad.yaml's Regulated Pure Pursuit,
    as before -- the way back if MPPI misbehaves on the robot. Anything else is
    refused: a typo must not silently pick one.
    """
    v = value.strip().lower()
    if v not in CONTROLLERS:
        raise ValueError(f"controller:={value!r} -- use mppi or rpp")
    return v


def controller_server_overlays(obstacle_file: str, ctrl: str, mppi_file: str,
                               reverse_on: bool, reverse_file: str,
                               strafe_on: bool = False, strafe_file: str = "",
                               tight_base: Callable[[], str] | None = None
                               ) -> tuple[str, str, str, str]:
    """The four files controller_server loads after nav2_quad.yaml and
    `obstacle_file` (the rendered obstacle overlay, or nav2_quad.yaml when the
    cloud is off): (controller, tight, strafe, last).

    tight is the base of the tight-space controller FollowPathTight
    (2026-11-24, nav_stack/tight_controller.py): `tight_base()` renders it and
    returns its path, and it is called only when reverse or strafe is on.
    strafe.yaml and reverse.yaml then set FollowPathTight's keys, never
    FollowPath's: FollowPath stays controller_mppi.yaml's DiffDrive, vx_min 0,
    whatever the switches. Reverse and strafe need MPPI (reverse_problem,
    strafe_problem); asked for without it this raises ValueError.

    An overlay that is off REPEATS the file before it, which changes nothing.
    It must never be nav2_quad.yaml again: loaded later, the base file puts
    back every value an earlier overlay changed. Until 2026-11-23 reverse off
    meant nav2_quad.yaml last, so controller_server ran Regulated Pure Pursuit
    with no low_obstacle_layer while the launch logged MPPI and the obstacle
    cloud ON (tests/test_controller_param_order.py). The same rule is why
    reverse off repeats the STRAFE file when strafe is on (2026-11-24).
    strafe.yaml and reverse.yaml set different FollowPathTight keys
    (motion_model, vy_*, PathAngleCritic / vx_min), so their order does not
    matter here.
    """
    controller = mppi_file if ctrl == "mppi" else obstacle_file
    if reverse_on or strafe_on:
        if ctrl != "mppi":
            raise ValueError("reverse and strafe are the MPPI tight-space controller's: "
                             "they need controller:=mppi")
        if tight_base is None:
            raise ValueError("reverse or strafe is on, but nothing renders FollowPathTight")
        tight = tight_base()
    else:
        tight = controller
    strafe = strafe_file if strafe_on else tight
    return controller, tight, strafe, reverse_file if reverse_on else strafe


def smoother_overlays(base_file: str, reverse_on: bool, reverse_file: str,
                      strafe_on: bool, strafe_file: str,
                      reverse_strafe_file: str) -> tuple[str, str]:
    """The two files velocity_smoother (and, the first of them, the collision
    monitor) loads after nav2_quad.yaml: (strafe, reverse) (2026-11-24).

    The smoother's limits are LISTS, [x, y, theta], and a list in a later file
    replaces the earlier one whole. reverse.yaml's min_velocity is
    [-0.12, 0.0, -1.0] and strafe.yaml's is [0.0, -0.25, -1.0]; loaded one
    after the other, the second would silently undo the first's axis. So with
    BOTH on the last file is config/reverse_strafe.yaml, which holds only the
    combined min_velocity [-0.12, -0.25, -1.0] (tests/test_strafe.py checks it
    is exactly reverse's x, strafe's y and the base's theta). Off repeats the
    file before it, as for controller_server: here that may be nav2_quad.yaml
    itself, because nothing but nav2_quad.yaml comes before it.
    """
    strafe = strafe_file if strafe_on else base_file
    if not reverse_on:
        return strafe, strafe
    return strafe, reverse_strafe_file if strafe_on else reverse_file


def reverse_enabled(value: str) -> bool:
    """reverse:=<value> -> whether config/reverse.yaml is loaded (2026-11-19):
    a short, slow step backwards when the robot cannot turn where it stands.
    Since 2026-11-24 it configures the tight-space controller FollowPathTight
    only, which the bridge selects in tight spots; FollowPath never reverses.
    Strict, like obstacle_cloud: only true/false/1/0, any case.
    """
    v = value.strip().lower()
    if v in _TRUE:
        return True
    if v in _FALSE:
        return False
    raise ValueError(f"reverse:={value!r} -- use true or false")


def strafe_enabled(value: str) -> bool:
    """strafe:=<value> -> whether config/strafe.yaml is loaded (2026-11-24):
    MPPI's Omni model, sideways steps up to 0.25 m/s -- for the tight-space
    controller FollowPathTight only, never FollowPath -- and the obstacle
    cloud as a third collision-monitor source so the hard stop sees beside the
    body. Off by default. Strict, like reverse: only true/false/1/0, any case.
    """
    v = value.strip().lower()
    if v in _TRUE:
        return True
    if v in _FALSE:
        return False
    raise ValueError(f"strafe:={value!r} -- use true or false")


def reverse_problem(reverse_on: bool, ctrl: str) -> str | None:
    """Why reverse:=true cannot run with this controller, or None.

    Since 2026-11-24 reverse is a setting of the tight-space controller
    FollowPathTight, which is MPPI. Under controller:=rpp there is no tight
    controller, and Regulated Pure Pursuit never reverses (allow_reversing
    false): the launch would log "reverse ON" while nothing could back up.
    Until 2026-11-24 that combination was accepted and did nothing but open
    the smoother's floor.
    """
    if reverse_on and ctrl != "mppi":
        return ("reverse:=true needs controller:=mppi -- reverse belongs to the MPPI "
                "tight-space controller, and Regulated Pure Pursuit never backs up")
    return None


def strafe_problem(strafe_on: bool, ctrl: str, obstacle_cloud_on: bool) -> str | None:
    """Why strafe:=true cannot run with these switches, or None.

    * controller:=rpp: Regulated Pure Pursuit never asks for a sideways
      speed. The launch would log "strafe ON" while nothing could strafe.
    * the obstacle cloud off (or nav2:=false, which turns it off): the
      collision monitor's side source IS /obstacle_cloud. Without it the
      monitor sees only the two scan cones, fore and aft, and a sideways step
      would have no hard stop at all -- Humble ignores a source that never
      publishes, it does not stop for it. Refused, never run blind.
    """
    if not strafe_on:
        return None
    if ctrl != "mppi":
        return ("strafe:=true needs controller:=mppi -- Regulated Pure Pursuit cannot step "
                "sideways")
    if not obstacle_cloud_on:
        return ("strafe:=true needs the obstacle cloud (obstacle_cloud:=auto or true, with "
                "nav2:=true): it is the collision monitor's only view beside the robot")
    return None


def planning_map_to_serve(nav2: str, obstacle_cloud: str, planning_map: str,
                          convert: Callable[[str], str]) -> str:
    """The yaml planning_map_server is given.

    With the obstacle cloud on under Nav2, the global costmap has live layers
    that combine onto the planning grid by maximum, and a FREE cell from one of
    their clearing rays overwrites an UNKNOWN grid cell (never-walked space)
    -- so the grid must reach the costmap with no unknown cells at all:
    `convert` (unknown_as_occupied.serve_unknown_as_occupied, bound to a cache
    directory) writes that copy and returns its yaml. Otherwise the grid is
    served as it is, exactly as before the live layers existed.
    """
    path = planning_map.strip()
    if nav2_requested(nav2) and obstacle_cloud_enabled(obstacle_cloud, nav2):
        return convert(path)
    return path



# The localiser (2026-12-03). amcl: AMCL on the 2-D localisation map, exactly
# the stack as it was. cloud: nav_stack's cloud_localiser_node instead, NDT on
# the survey's 3-D cloud (cloud_localiser.py); map_server stays, for /map.
LOCALISERS = ("amcl", "cloud")
CLOUD_TOOL = "scripts/make_localisation_cloud.py"


def localiser_choice(value: str) -> str:
    """localiser:=<value> as amcl or cloud, any case. Anything else is refused:
    the launch's conditions compare the exact string, so an unrecognised one
    would start NO localiser -- a stack with no map -> odom, which cannot place
    the robot and says nothing about why."""
    v = value.strip().lower()
    if v not in LOCALISERS:
        raise ValueError(f"localiser:={value!r} -- use amcl or cloud")
    return v


def localiser_problem(localiser: str, cloud_pcd: str,
                      isfile: Callable[[str], bool] = os.path.isfile) -> str | None:
    """Why this launch must not start with this localiser, or None if it may.

    localiser:=cloud needs the survey's localisation cloud: without it the node
    would have no map to match against and nothing would publish map -> odom.
    Refused, never replaced by AMCL: someone chose the cloud localiser for a
    place AMCL cannot hold, and a quiet fallback would hide exactly that.
    `localiser` is localiser_choice's answer."""
    if localiser != "cloud":
        return None
    path = cloud_pcd.strip()
    if not path:
        return ("localiser:=cloud needs cloud_pcd:=<survey>/pipeline/localisation_cloud.pcd "
                f"(the survey pipeline writes it; {CLOUD_TOOL} makes one for an older survey). "
                "For AMCL, localiser:=amcl.")
    if not isfile(path):
        return f"cloud_pcd:={path} does not exist. Make it with {CLOUD_TOOL}."
    return None


# The 3-D finder (2026-12-10, "2D tracks, 3D finds"): beside AMCL, nav_stack's
# cloud_finder_node answers the bridge's "where is the robot?" with the
# survey's cloud, once per request (cloud_finder_node.py).
def finder_choice(localiser: str, finder_pcd: str,
                  isfile: Callable[[str], bool] = os.path.isfile) -> tuple[bool, str]:
    """(start the finder?, why) for this launch. Never a refusal: the finder
    is a help, and a stack without one is exactly the stack before it.

    Only beside AMCL -- the cloud localiser already finds the robot itself --
    and only with a cloud that exists (nav_service.sh passes the survey's
    pipeline/localisation_cloud.pcd for the map in use, or nothing).
    `localiser` is localiser_choice's answer."""
    path = finder_pcd.strip()
    if localiser == "cloud":
        return False, "not with localiser:=cloud, which finds the robot itself"
    if not path:
        return False, ("no localisation cloud for this map (finder_pcd empty): AMCL alone, "
                       f"as before; {CLOUD_TOOL} makes one from the survey")
    if not isfile(path):
        return False, f"finder_pcd:={path} does not exist: AMCL alone, as before"
    return True, f"the 3-D finder on {path}"

# ⚠️ tf2 0.25.23 (Humble) deadlocks any costmap with an obstacle layer.
# BufferCore::testTransformableRequests (the TF listener thread) holds
# transformable_requests_mutex_ while calling tf2_ros::Buffer's waitForTransform
# callback, which takes timer_to_request_map_mutex_; waitForTransform (the
# costmap's scan callback, via tf2_ros::MessageFilter::add) takes them in the
# opposite order. A scan and a /tf message arriving together lock both threads
# forever. Seen 2026-11-11 on rover-jetson: the local costmap's TF froze 1.4 s
# after activation, before AMCL had published map -> odom, so every FollowPath
# failed '"map" ... does not exist'. Had it frozen AFTER map arrived, the
# controller would have steered from a frozen pose on a frozen costmap.
# Fixed upstream in 0.25.24 (ros2/geometry2 #982, Humble backport #990), which
# changes only tf2/src/buffer_core.cpp, so upgrading ros-humble-tf2 alone is
# enough.
TF2_DEADLOCK_FIXED = (0, 25, 24)
_HUMBLE_LINE = (0, 25)


def tf2_version(package_xml: str) -> tuple[int, ...] | None:
    """The <version> of a package.xml as a tuple of ints, or None."""
    m = re.search(r"<version>\s*(\d+)\.(\d+)\.(\d+)\s*</version>", package_xml)
    return tuple(int(x) for x in m.groups()) if m else None


def tf2_deadlock_problem(package_xml: str) -> str | None:
    """Why this launch must not start on the installed tf2, or None if it may.

    Only the Humble line (0.25.x) is judged: below 0.25.24 it is refused. Any
    other line, or an unreadable version, passes -- this check knows one bug in
    one release line, and guessing about others would only block a launch.
    """
    version = tf2_version(package_xml)
    if version is None or version[:2] != _HUMBLE_LINE or version >= TF2_DEADLOCK_FIXED:
        return None
    have = ".".join(map(str, version))
    need = ".".join(map(str, TF2_DEADLOCK_FIXED))
    return (f"tf2 {have} is installed. Below {need} its TF buffer can deadlock "
            "the local costmap's TF listener (ros2/geometry2 #982): the controller "
            "then steers from a frozen pose, or fails every path with '\"map\" ... "
            "does not exist'. Upgrade it first: "
            "sudo apt install --only-upgrade ros-humble-tf2")


def crossings_settings(crossings: str, planning_map: str) -> tuple:
    """crossings:=<value> -> (crossings_file, crossings_floor) for cloud_to_scan
    and scan_restamp (0.0.59, short flights; nav_stack/crossing_mask.py).

    false (the default): ("", 0) -- no point or beam is ever dropped. true:
    the zones.json beside the planning grid (map_sync writes it there), and
    the floor the grid is for (floor<i>_planning.yaml, else 0). A crossing is
    still only a stairs zone the console marked and the rule accepts; this
    switch lets the live layers honour one. Strict, as obstacle_cloud_enabled:
    anything not plainly true or false is refused."""
    from nav_stack.crossing_mask import floor_of

    value = crossings.strip().lower()
    if value in _FALSE:
        return "", 0
    if value not in _TRUE:
        raise ValueError(f"crossings must be true or false, not {crossings!r}")
    if not planning_map:
        raise ValueError("crossings:=true needs planning_map: the zones.json beside it is where the flights are")
    import os
    return os.path.join(os.path.dirname(planning_map), "zones.json"), floor_of(planning_map)
