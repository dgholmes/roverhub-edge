"""Bring up navigation: cloud_to_scan, TF, map_server, AMCL, Nav2 and the collision monitor.

    ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml nav2:=false
    ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml planning_map:=/path/to/planning.yaml
    ros2 launch nav_stack nav.launch.py map:=... planning_map:=... obstacle_cloud:=false
    ros2 launch nav_stack nav.launch.py map:=... planning_map:=... localiser:=cloud \
        cloud_pcd:=~/surveys/<id>/pipeline/localisation_cloud.pcd

localiser (amcl | cloud; default amcl; nav_service.sh passes NAV_LOCALISER; 2026-12-03) picks
what publishes map -> odom. amcl is the stack exactly as it was. cloud starts
nav_stack's cloud_localiser_node INSTEAD of AMCL: NDT of the live 3-D lidar
against the survey's own cloud (cloud_localiser.py), for places where AMCL's
2-D slice loses the robot, such as an exhibition booth. It publishes what AMCL
did (map -> odom, /amcl_pose), so the bridge and the planner do not change;
map_server still serves /map. cloud needs cloud_pcd (nav_service.sh passes NAV_CLOUD_PCD),
the survey's pipeline/localisation_cloud.pcd, and is refused without it
before any node starts (launch_checks.localiser_problem). cloud_to_scan runs
in both: the costmaps and the collision chain read its outputs.

finder_pcd (default empty; nav_service.sh passes the map's localisation cloud
under AMCL, 2026-12-10) starts nav_stack's cloud_finder_node BESIDE AMCL: "2D
tracks, 3D finds". AMCL still publishes map -> odom; the finder only answers
the bridge's "where is the robot?" with a whole-map search of the survey's
cloud when the 2-D side cannot place it (cloud_finder_node.py), and is idle
otherwise. Never with localiser:=cloud, and an empty or missing finder_pcd is
the stack as before (launch_checks.finder_choice).

obstacle_cloud (default auto = on whenever nav2 is) adds the live low band,
0.05-0.9 m above the floor, to BOTH costmaps: cloud_to_scan publishes
/obstacle_cloud, a VoxelLayer in each costmap reads it, and the global costmap
also takes the robot's two near-field scans -- so the planner routes round
what it sees live instead of the controller stopping in front of it
(config/obstacle_cloud.yaml, RENDERED with the heights filled in from
base_link_height and loaded on top of nav2_quad.yaml). With it on, the
planning grid is served with every unknown cell turned occupied, because a
live layer's clearing would otherwise free never-walked space
(nav_stack/unknown_as_occupied.py). obstacle_cloud:=false is exactly
nav2_quad.yaml's stack with the grid as it is. Both generated files go to
~/.cache/roverhub/nav_stack ($ROVERHUB_NAV_CACHE overrides). See
nav_stack/README.md "The obstacle cloud" for what it sees, what it cannot,
and what to check on the device.

controller (mppi | rpp), reverse and strafe (both default false) choose the
controller and its opt-in moves: config/controller_mppi.yaml, reverse.yaml
(backwards, 0.12 m/s) and strafe.yaml (sideways, 0.25 m/s, 2026-11-24 -- it
also gives the collision monitor /obstacle_cloud, its only view beside the
body, so it is refused without MPPI or without the obstacle cloud). Both
together are fine: the smoother's combined floor is config/reverse_strafe.yaml.
Since 2026-11-24 the two moves belong to a SECOND controller, FollowPathTight,
loaded beside FollowPath only when either is on; FollowPath stays forward-only
(DiffDrive, vx_min 0) and the bridge switches to FollowPathTight in tight
spots, on /controller_selector (nav_stack/tight_controller.py has the
measurement that made one controller for everything a bad idea).

lidar_x / lidar_y / lidar_z place the lidar (its level frame, livox_level)
relative to base_link. x and y are MEASURED (0.234, 0.015 m, 2026-11-13: a
hand-eye fit of foot odometry against FAST-LIO2, localiser/fit_lidar_offset.py);
z is still a placeholder, and the obstacle band's height arithmetic uses it.
x and y also place the obstacle cloud's body crop: cloud_to_scan drops every
point inside the local costmap's footprint (padded), in base_link, and these
are what move that box into the lidar's frame. The lidar's TILT is not here: it is cloud_to_scan's floor_slope_x/_y in
nav2_quad.yaml, measured from a survey (tilt.py), and changes with the mount.
Every one of these is a property of the backpack mount, not of the robot:
re-measure them when the mount moves.

Two maps, two jobs. `map` is the survey's high slice: AMCL localises on it
(map_server, /map). `planning_map` is the PLANNING GRID: free only where the
robot walked during the survey, and the only map the planner sees
(planning_map_server, /planning_map). With Nav2 on (the default) a missing
planning map stops the launch before anything starts; it is never replaced by
the localisation map.

⚠️ This does NOT launch the lidar driver, and does NOT launch FAST-LIO2.

  * The lidar driver is launched separately because it must run with
    `xfer_format: 0` (PointCloud2) here, while the surveying procedure in
    roverhub-edge/docs/guides/13-lidar-quickstart.md runs it as CustomMsg for
    FAST-LIO2. One of them has to be wrong for the other, so neither is
    buried in a launch file that claims to do both.
  * FAST-LIO2 is the SURVEYING tool. It builds the map and is then shut down;
    AMCL is what finds the robot inside that map on every later session.
    Running both would give two things publishing map->odom.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction,
                            SetLaunchConfiguration)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from nav_stack.launch_checks import (STVL_PACKAGE, controller_choice, controller_server_overlays,
                                     finder_choice, localiser_choice, localiser_problem, obstacle_cloud_enabled,
                                     obstacle_memory_mode, planning_map_problem,
                                     planning_map_to_serve, reverse_enabled, reverse_problem,
                                     smoother_overlays, strafe_enabled, strafe_problem,
                                     tf2_deadlock_problem, crossings_settings)
from nav_stack.obstacle_overlay import MARK_LIFETIME_S, write_rendered_overlay
from nav_stack.tight_controller import SELECTOR_TOPIC, TIGHT, write_tight_base
from nav_stack.unknown_as_occupied import serve_unknown_as_occupied


def _cache_dir() -> str:
    """Where the launch writes the files it generates: the rendered obstacle
    overlay and the planning grid with unknown as occupied. Rewritten on every
    launch; kept (not a temp dir) so they can be read after the fact."""
    return os.environ.get("ROVERHUB_NAV_CACHE") or os.path.join(
        os.path.expanduser("~"), ".cache", "roverhub", "nav_stack")


def _refuse_deadlocking_tf2(context):
    """Refuse to start on a tf2 whose TF buffer can deadlock, before any node.

    tf2 0.25.23 froze the local costmap's TF listener 1.4 s after activation on
    2026-11-11 (launch_checks.tf2_deadlock_problem has the mechanism). It
    applies with nav2:=false too: AMCL filters its scans through the same
    tf2_ros::MessageFilter. Pure logic tested in tests/test_tf2_deadlock.py.
    """
    with open(os.path.join(get_package_share_directory("tf2"), "package.xml"),
              encoding="utf-8") as f:
        problem = tf2_deadlock_problem(f.read())
    if problem:
        raise RuntimeError(f"nav.launch.py: {problem}")
    return []


def _require_planning_map(context):
    """Refuse nav2:=true without a planning grid, before any node starts.

    A required-only-when-nav2 argument cannot be declared directly, so
    planning_map defaults to "" and this check (a pure function, tested in
    tests/test_planning_map.py) raises instead. `ros2 launch` prints the
    message and exits non-zero.
    """
    problem = planning_map_problem(LaunchConfiguration("nav2").perform(context),
                                   LaunchConfiguration("planning_map").perform(context))
    if problem:
        raise RuntimeError(f"nav.launch.py: {problem}")
    return []


def _choose_localiser(context):
    """Settle localiser to exactly amcl or cloud before any node, and refuse
    cloud without its cloud. The nodes' conditions compare the exact string,
    so `Cloud` or ` amcl` is rewritten here, and anything else -- which would
    start no localiser at all -- refuses the launch. Pure logic in
    launch_checks.localiser_choice / localiser_problem (tests/test_launch_chain.py).
    """
    try:
        choice = localiser_choice(LaunchConfiguration("localiser").perform(context))
    except ValueError as e:
        raise RuntimeError(f"nav.launch.py: {e}") from None
    cloud_pcd = os.path.expanduser(LaunchConfiguration("cloud_pcd").perform(context).strip())
    problem = localiser_problem(choice, cloud_pcd)
    if problem:
        raise RuntimeError(f"nav.launch.py: {problem}")
    if choice == "cloud":
        return [SetLaunchConfiguration("localiser", choice),
                SetLaunchConfiguration("cloud_pcd", cloud_pcd),
                LogInfo(msg=f"nav.launch.py: localiser CLOUD -- cloud_localiser_node on {cloud_pcd}; "
                            "no AMCL")]
    return [SetLaunchConfiguration("localiser", choice),
            LogInfo(msg="nav.launch.py: localiser AMCL -- the 2-D map")]


def _choose_finder(context):
    """Settle finder to exactly "true" or "false" (the node's condition
    compares the string), after _choose_localiser. Never refuses: without a
    cloud the stack is AMCL alone, as before. Pure logic in
    launch_checks.finder_choice (tests/test_launch_chain.py)."""
    finder_pcd = os.path.expanduser(LaunchConfiguration("finder_pcd").perform(context).strip())
    on, why = finder_choice(LaunchConfiguration("localiser").perform(context), finder_pcd)
    return [SetLaunchConfiguration("finder", "true" if on else "false"),
            SetLaunchConfiguration("finder_pcd", finder_pcd),
            LogInfo(msg=f"nav.launch.py: 3-D finder {'ON' if on else 'OFF'} -- {why}")]


def _crossings(context):
    """Set crossings_file / crossings_floor (0.0.59, short flights): what
    cloud_to_scan and scan_restamp read to keep a reviewed flight's steps out
    of the live costmaps. Pure logic in launch_checks.crossings_settings."""
    try:
        path, floor = crossings_settings(LaunchConfiguration("crossings").perform(context),
                                         LaunchConfiguration("planning_map").perform(context))
    except ValueError as e:
        raise RuntimeError(f"nav.launch.py: {e}") from None
    return [SetLaunchConfiguration("crossings_file", path),
            SetLaunchConfiguration("crossings_floor", str(floor)),
            LogInfo(msg=(f"nav.launch.py: short flights ON -- {path}, floor {floor}" if path
                         else "nav.launch.py: short flights OFF -- the live layers mark every step"))]


def _obstacle_cloud_params(context, base, overlay):
    """Resolve obstacle_cloud into the parameter file cloud_to_scan,
    controller_server (local costmap) and planner_server (global costmap) load
    after nav2_quad.yaml: on, the overlay RENDERED with every height derived
    from base_link_height and lidar_z, and the body box from the local
    costmap's footprint, checked against the mount (obstacle_overlay.py); off, the base
    file again (same values, so nothing changes). A value that is not
    auto/true/false, or a height pair no costmap could use, refuses the launch
    before any node starts. Pure logic in launch_checks.obstacle_cloud_enabled
    and obstacle_overlay.render_overlay (tests/test_obstacle_cloud.py).
    """
    try:
        on = obstacle_cloud_enabled(LaunchConfiguration("obstacle_cloud").perform(context),
                                    LaunchConfiguration("nav2").perform(context))
        if not on:
            return [SetLaunchConfiguration("obstacle_cloud_params", base),
                    LogInfo(msg="nav.launch.py: obstacle cloud OFF -- nav2_quad.yaml alone; "
                                "the planner sees only the planning grid")]
        lidar_x, lidar_y, lidar_z = (float(LaunchConfiguration(n).perform(context))
                                     for n in ("lidar_x", "lidar_y", "lidar_z"))
        memory, warning = obstacle_memory_mode(
            LaunchConfiguration("obstacle_memory").perform(context), _stvl_installed())
        chosen = write_rendered_overlay(base, overlay, lidar_z, _cache_dir(),
                                        lidar_xy=(lidar_x, lidar_y), memory=memory)
    except (ValueError, OSError) as e:
        raise RuntimeError(f"nav.launch.py: {e}") from None
    lifetimes = ", ".join(f"{k.split('_')[0]} {v:g} s" for k, v in MARK_LIFETIME_S.items())
    actions = [SetLaunchConfiguration("obstacle_cloud_params", chosen),
               LogInfo(msg=f"nav.launch.py: obstacle cloud ON -- {chosen}"),
               LogInfo(msg=("nav.launch.py: obstacle memory DECAY -- marks expire "
                            f"({lifetimes}) unless the lidar sees them again")
                       if memory == "decay" else
                       "nav.launch.py: obstacle memory VOXEL -- marks stay until a ray clears them")]
    if warning:
        actions.append(LogInfo(msg=f"nav.launch.py: WARNING: {warning}"))
    return actions


def _controller_params(context, base, mppi, reverse, strafe, reverse_strafe):
    """Set the files loaded after nav2_quad.yaml and the obstacle overlay:
    controller_params, controller_tight_params, controller_strafe_params and
    controller_last_params for controller_server
    (launch_checks.controller_server_overlays: with reverse or strafe on,
    controller_tight_params is FollowPathTight's base, rendered from
    controller_mppi.yaml into the cache by tight_controller.write_tight_base,
    and strafe.yaml / reverse.yaml then configure FollowPathTight only; an
    overlay that is off repeats the file before it, never nav2_quad.yaml,
    which would undo the overlays loaded before it -- the 2026-11-23 Pictlab
    run ran RPP that way); strafe_params and reverse_params for
    velocity_smoother, which loads only nav2_quad.yaml before them, so there
    nav2_quad.yaml again is a true no-op (launch_checks.smoother_overlays:
    with both on, config/reverse_strafe.yaml, because a list replaces a list
    whole); and strafe_params again for the collision monitor.
    controller:=mppi -> config/controller_mppi.yaml; rpp -> no MPPI overlay.
    strafe:=true -> config/strafe.yaml (2026-11-24); false -> nothing more.
    reverse:=true -> config/reverse.yaml last; false -> nothing more.
    Runs after _obstacle_cloud_params. A bad value, reverse or strafe without
    MPPI, or strafe without the obstacle cloud, refuses the launch before any
    node starts (launch_checks)."""
    try:
        ctrl = controller_choice(LaunchConfiguration("controller").perform(context))
        rev = reverse_enabled(LaunchConfiguration("reverse").perform(context))
        side = strafe_enabled(LaunchConfiguration("strafe").perform(context))
        cloud = obstacle_cloud_enabled(LaunchConfiguration("obstacle_cloud").perform(context),
                                       LaunchConfiguration("nav2").perform(context))
    except ValueError as e:
        raise RuntimeError(f"nav.launch.py: {e}") from None
    problem = reverse_problem(rev, ctrl) or strafe_problem(side, ctrl, cloud)
    if problem:
        raise RuntimeError(f"nav.launch.py: {problem}")
    obstacle = LaunchConfiguration("obstacle_cloud_params").perform(context)
    try:
        controller, tight, strafe_ctrl, last = controller_server_overlays(
            obstacle, ctrl, mppi, rev, reverse, side, strafe,
            tight_base=lambda: write_tight_base(mppi, _cache_dir()))
    except (ValueError, OSError) as e:
        raise RuntimeError(f"nav.launch.py: {e}") from None
    strafe_params, reverse_params = smoother_overlays(base, rev, reverse, side, strafe,
                                                      reverse_strafe)
    tight_moves = " and ".join(m for m, on in (("reverse", rev), ("sideways", side)) if on)
    return [SetLaunchConfiguration("controller_params", controller),
            SetLaunchConfiguration("controller_tight_params", tight),
            SetLaunchConfiguration("controller_strafe_params", strafe_ctrl),
            SetLaunchConfiguration("controller_last_params", last),
            SetLaunchConfiguration("strafe_params", strafe_params),
            SetLaunchConfiguration("reverse_params", reverse_params),
            LogInfo(msg=f"nav.launch.py: controller {ctrl.upper()}"
                        + (" -- MPPI, config/controller_mppi.yaml" if ctrl == "mppi"
                           else " -- Regulated Pure Pursuit, nav2_quad.yaml")),
            LogInfo(msg="nav.launch.py: reverse "
                        + (f"ON -- up to 0.12 m/s backwards, {TIGHT} only (config/reverse.yaml)"
                           if rev else "OFF -- Nav2 never walks the robot backwards")),
            LogInfo(msg="nav.launch.py: strafe "
                        + (f"ON -- sideways up to 0.25 m/s, {TIGHT} only; the collision monitor "
                           "also reads /obstacle_cloud beside the body (config/strafe.yaml)" if side
                           else "OFF -- Nav2 never steps the robot sideways")),
            LogInfo(msg="nav.launch.py: controllers "
                        + (f"FollowPath (forwards) + {TIGHT} (tight spots: {tight_moves}), "
                           f"chosen by the bridge on {SELECTOR_TOPIC} -- {tight}"
                           if tight_moves else "FollowPath only"))]


def _stvl_installed() -> bool:
    try:
        get_package_share_directory(STVL_PACKAGE)
    except PackageNotFoundError:
        return False
    return True


def _serve_planning_map(context):
    """Set planning_map_served: the planning grid itself, or -- with the
    obstacle cloud on under Nav2 -- a copy with every unknown cell turned
    occupied, so the global costmap's live layers can never make never-walked
    space plannable (unknown_as_occupied.py). A grid that cannot be converted
    faithfully refuses the launch: serving its unknown cells to a costmap
    with a clearing layer is exactly the hole this closes. Pure logic in
    launch_checks.planning_map_to_serve (tests/test_global_live_layer.py).
    """
    planning_map = LaunchConfiguration("planning_map").perform(context)
    log = []

    def convert(path):
        served = serve_unknown_as_occupied(path, os.path.join(_cache_dir(), "planning_map"))
        log.append(LogInfo(msg=f"nav.launch.py: planning grid served with unknown as "
                               f"occupied ({served.converted} of {served.cells} cells): "
                               f"{served.yaml_path}"))
        return served.yaml_path

    try:
        served = planning_map_to_serve(LaunchConfiguration("nav2").perform(context),
                                       LaunchConfiguration("obstacle_cloud").perform(context),
                                       planning_map, convert)
    except (ValueError, OSError) as e:
        raise RuntimeError(f"nav.launch.py: cannot serve planning_map:={planning_map} with "
                           f"unknown as occupied: {e}. Fix the grid, or launch with "
                           "obstacle_cloud:=false (no live layers, grid served as it is)") from None
    return [SetLaunchConfiguration("planning_map_served", served), *log]


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("nav_stack")
    params = os.path.join(share, "config", "nav2_quad.yaml")
    # Rendered and loaded on top of params only with the obstacle cloud on.
    obstacle_overlay = os.path.join(share, "config", "obstacle_cloud.yaml")
    # Loaded after both of those by controller_server: MPPI unless controller:=rpp.
    controller_mppi = os.path.join(share, "config", "controller_mppi.yaml")
    # Loaded last by controller_server and velocity_smoother with reverse:=true;
    # in controller_server it configures FollowPathTight (2026-11-24).
    reverse_overlay = os.path.join(share, "config", "reverse.yaml")
    # Loaded by controller_server, velocity_smoother and collision_monitor with
    # strafe:=true (2026-11-24); with reverse:=true too, the smoother's last
    # file is reverse_strafe.yaml instead of reverse.yaml (smoother_overlays).
    strafe_overlay = os.path.join(share, "config", "strafe.yaml")
    reverse_strafe_overlay = os.path.join(share, "config", "reverse_strafe.yaml")
    # Nav2's stock trees end their recoveries with BackUp; these are the same
    # trees without it (final review M3 -- reverse is unmeasured and the rear
    # costmap is thin). Both navigators load their tree at activation. Since
    # 2026-11-24 both pick FollowPath's controller with a ControllerSelector
    # on /controller_selector (default FollowPath), so the bridge can switch
    # to FollowPathTight mid-goal; bt_navigator's default plugin_lib_names
    # (not set here) includes nav2_controller_selector_bt_node.
    bt_to_pose = os.path.join(share, "behavior_trees", "navigate_to_pose_no_backup.xml")
    bt_through_poses = os.path.join(share, "behavior_trees", "navigate_through_poses_no_backup.xml")
    map_yaml = LaunchConfiguration("map")
    use_nav2 = LaunchConfiguration("nav2")
    # amcl or cloud, settled by _choose_localiser before any node.
    amcl_chosen = LaunchConfigurationEquals("localiser", "amcl")
    cloud_chosen = LaunchConfigurationEquals("localiser", "cloud")
    # "true" or "false", settled by _choose_finder after the localiser.
    finder_chosen = LaunchConfigurationEquals("finder", "true")
    # nav2_quad.yaml again, or the rendered config/obstacle_cloud.yaml: set
    # by _obstacle_cloud_params before any node is created.
    obstacle_params = LaunchConfiguration("obstacle_cloud_params")
    # Short flights (0.0.59): set by _crossings before any node starts.
    crossing_params = {"crossings_file": LaunchConfiguration("crossings_file"),
                       "crossings_floor": ParameterValue(LaunchConfiguration("crossings_floor"), value_type=int)}
    # The planning grid, or its unknown-as-occupied copy: _serve_planning_map.
    planning_map_served = LaunchConfiguration("planning_map_served")
    # Set by _controller_params (launch_checks.controller_server_overlays and
    # smoother_overlays): controller_server's MPPI overlay, FollowPathTight's
    # rendered base (2026-11-24), its strafe overlay and its last file (the
    # reverse overlay), each repeating the file before it when off;
    # velocity_smoother's strafe and reverse overlays (or nav2_quad.yaml
    # again), the first of which the collision monitor loads too.
    controller_params = LaunchConfiguration("controller_params")
    controller_tight_params = LaunchConfiguration("controller_tight_params")
    controller_strafe_params = LaunchConfiguration("controller_strafe_params")
    controller_last_params = LaunchConfiguration("controller_last_params")
    strafe_params = LaunchConfiguration("strafe_params")
    reverse_params = LaunchConfiguration("reverse_params")

    return LaunchDescription([
        DeclareLaunchArgument("map", description="Path to the map .yaml from tools/map_prep"),
        DeclareLaunchArgument("nav2", default_value="true",
                              description="false brings up only scan + TF + AMCL, "
                                          "for checking localisation before letting "
                                          "anything plan a path"),
        # No usable default: "" is refused under nav2:=true by the check below.
        DeclareLaunchArgument("planning_map", default_value="",
                              description="Path to the PLANNING GRID .yaml "
                                          "(tools/map_prep/planning_grid.py). Required "
                                          "with nav2:=true; unused with nav2:=false"),
        # The localiser (2026-12-03): what publishes map -> odom. The service
        # (scripts/nav_service.sh) passes localiser:= and cloud_pcd:= only for
        # cloud, read from nav.env; a hand launch says them itself. Literal
        # defaults: the tests read every default as a literal.
        DeclareLaunchArgument("localiser", default_value="amcl",
                              description="amcl (default) or cloud: AMCL on the 2-D map, or "
                                          "the 3-D cloud localiser on cloud_pcd instead"),
        DeclareLaunchArgument("cloud_pcd", default_value="",
                              description="The survey's pipeline/localisation_cloud.pcd. "
                                          "Required with localiser:=cloud"),
        # The 3-D finder (2026-12-10): beside AMCL, cloud_finder_node answers
        # the bridge's "where is the robot?" once per request from the
        # survey's cloud ("2D tracks, 3D finds"). nav_service.sh passes the
        # cloud of the map in use, or nothing; empty = AMCL alone, as before.
        DeclareLaunchArgument("finder_pcd", default_value="",
                              description="The survey's pipeline/localisation_cloud.pcd for the "
                                          "3-D finder beside AMCL. Empty = no finder"),
        # FLOORS (multi-floor maps, 0.0.45): the directory holding every floor
        # of the chosen map, that map's id and the floor it starts on.
        # nav_service.sh passes them from the console's map choice; with
        # floor_dir empty both 3-D nodes run on their one cloud, as before.
        DeclareLaunchArgument("floor_dir", default_value="",
                              description="The chosen map's directory (every floor's files). "
                                          "Empty = one cloud only"),
        DeclareLaunchArgument("floor_map_id", default_value="",
                              description="The chosen map's id, which each floor's cloud record must name"),
        DeclareLaunchArgument("floor_index", default_value="0",
                              description="The floor the 3-D nodes start on"),
        DeclareLaunchArgument("crossings", default_value="false",
                              description="true / false: keep reviewed short flights (stairs zones "
                                          "marked for crossing in zones.json beside the planning "
                                          "grid) out of the live obstacle layers (crossing_mask.py)"),
        DeclareLaunchArgument("obstacle_cloud", default_value="auto",
                              description="auto (on with nav2) / true / false: the live "
                                          "0.05-0.9 m obstacle band in both costmaps, plus "
                                          "the robot's scans in the global one, so the "
                                          "planner routes round new obstacles "
                                          "(config/obstacle_cloud.yaml). false = "
                                          "nav2_quad.yaml alone. Its CPU on the device "
                                          "is unmeasured"),
        # How the costmaps REMEMBER the obstacle cloud (2026-11-19). decay: the
        # spatio-temporal voxel layer, whose marks expire seconds after the
        # lidar last saw them; voxel: VoxelLayer, whose marks stay until a ray
        # clears them -- over open floor, never (ghost_check.py measured 55 %
        # of the free floor round the robot marked solid). auto: decay when
        # ros-humble-spatio-temporal-voxel-layer is installed, else voxel with
        # a WARNING in nav.log. launch_checks.obstacle_memory_mode.
        # The controller (2026-11-19). mppi steers round things and turns
        # while walking; rpp is Regulated Pure Pursuit as before, kept as the
        # way back. launch_checks.controller_choice.
        DeclareLaunchArgument("controller", default_value="mppi",
                              description="mppi (default) or rpp: the controller that "
                                          "follows the planned route"),
        # Backing out of a spot the robot cannot turn in (2026-11-19). OFF by
        # default. Since 2026-11-24 a setting of FollowPathTight, the
        # controller the bridge picks in tight spots; needs MPPI.
        DeclareLaunchArgument("reverse", default_value="false",
                              description="true gives the tight-space controller "
                                          "FollowPathTight slow backward steps "
                                          "(config/reverse.yaml); needs controller:=mppi"),
        # Sideways steps for tight spots (2026-11-24). OFF by default; needs
        # MPPI and the obstacle cloud, which becomes the collision monitor's
        # view beside the body (config/strafe.yaml). FollowPathTight only.
        DeclareLaunchArgument("strafe", default_value="false",
                              description="true gives the tight-space controller "
                                          "FollowPathTight sideways steps, up to "
                                          "0.25 m/s (config/strafe.yaml); needs "
                                          "controller:=mppi and the obstacle cloud"),
        DeclareLaunchArgument("obstacle_memory", default_value="auto",
                              description="auto / decay / voxel: whether obstacle marks "
                                          "expire (decay, needs ros-humble-spatio-temporal-"
                                          "voxel-layer) or stay until cleared (voxel)"),
        # base_link -> livox_level: where the lidar's optical centre sits
        # relative to base_link, the foot odometry's origin (the body centre).
        #
        # x 0.234, y 0.015: MEASURED 2026-11-13, not taped. A planar hand-eye
        # fit (A X = X B) of the robot's foot odometry (/foot_odom/data, which
        # is base_link) against FAST-LIO2's lidar odometry (/Odometry) over
        # 3 s windows, on both 2026-11-09 office-survey bags on rover-jetson:
        #   room_20261109_1810, 352 windows: x +0.236, y +0.014, residual 0.022 m
        #   room_20261109_1739, 537 windows: x +0.232, y +0.023, residual 0.017 m
        # (nav_stack/localiser/fit_lidar_offset.py; guide 15 §4.2). A forward
        # offset is invisible on a straight walk and shows only in rotation:
        # with these left at 0, odometry and the scan disagreed after an
        # on-the-spot turn by the chord 2 d sin(theta/2) -- 0.38 m (0.42 max)
        # for 90-180 deg turns -- which is what stopped tap-to-walk goals
        # ("the scan fits 0.47 m / 3 deg from where AMCL has the robot").
        # Yaw is left at 0: the fit gave -1.3 and -1.0 deg, within its noise,
        # and that small a yaw changes nothing that matters here. The fit also
        # gave foot odometry's distance a scale of 1.09-1.10: that is
        # odom_distance_scale below.
        #
        # A property of the BACKPACK MOUNT: re-measure x and y (run the fit
        # on a fresh survey bag) whenever the mount moves. The final case
        # tilts the lidar, so its pose stays a measured value passed in here,
        # never one derived from CAD.
        #
        # ⚠️ lidar_z 0.25 is still a PLACEHOLDER, not measured. An error in it
        # is a constant offset in height, and it sets where the obstacle band
        # sits above the floor (config/obstacle_cloud.yaml).
        #
        # The bridge's scan matcher reads this transform from TF, so its
        # reseeds follow whatever is published here; with no transform it
        # refuses to match (robot_bridge/lidar_mount.py).
        DeclareLaunchArgument("lidar_x", default_value="0.234",
                              description="base_link -> livox_level x, m (measured 2026-11-13)"),
        DeclareLaunchArgument("lidar_y", default_value="0.015",
                              description="base_link -> livox_level y, m (measured 2026-11-13)"),
        DeclareLaunchArgument("lidar_z", default_value="0.25",
                              description="base_link -> livox_level z, m (placeholder)"),
        # The foot odometry's DISTANCE scale (odom_tf.py, "ONE CORRECTION").
        # The robot's /foot_odom/data under-counts how far it walks and gets
        # its turns right. MEASURED 2026-11-13 with the same hand-eye fit as
        # lidar_x/_y above (localiser/fit_lidar_offset.py), foot odometry
        # against FAST-LIO2 on both 2026-11-09 office-survey bags:
        #   room_20261109_1810: distance x1.104
        #   room_20261109_1739: distance x1.091
        # turn angle right to 0.5 % in both. An earlier, independent replay
        # (2026-11-11, nav2_quad.yaml's AMCL comment) read "a distance 0.88x",
        # i.e. x1.14 if that is odometry over truth: the same direction, a
        # shorter drive. odom_tf multiplies every planar translation step and the
        # linear twist by this; heading is untouched. 1.0 = the raw odometry.
        # ⚠️ /odom's twist is also the bridge's measured speed (joy_trim.py):
        # at 1.10 the robot walks ~9 % slower over the ground for the same
        # asked speed than with 1.0 -- i.e. at the asked speed, by FAST-LIO2.
        # Re-measure on a new floor surface or after a firmware update; walk a
        # taped line to check (guide 15 §4.3).
        DeclareLaunchArgument("odom_distance_scale", default_value="1.10",
                              description="foot odometry distance scale (measured 1.09-1.10, "
                                          "2026-11-13); 1.0 = raw"),
        # Before ANY node: a refused launch starts nothing.
        OpaqueFunction(function=_refuse_deadlocking_tf2),
        OpaqueFunction(function=_require_planning_map),
        OpaqueFunction(function=_choose_localiser),
        OpaqueFunction(function=_choose_finder),
        OpaqueFunction(function=_obstacle_cloud_params,
                       kwargs={"base": params, "overlay": obstacle_overlay}),
        OpaqueFunction(function=_serve_planning_map),
        OpaqueFunction(function=_crossings),
        OpaqueFunction(function=_controller_params,
                       kwargs={"base": params, "mppi": controller_mppi,
                               "reverse": reverse_overlay, "strafe": strafe_overlay,
                               "reverse_strafe": reverse_strafe_overlay}),

        # ---- the scan AMCL localises from -------------------------------
        # Respawned: the node exits when its input goes silent, because on
        # 2026-11-10 its whole DDS participant went deaf and only a new process
        # received the lidar again (cloud_to_scan.py's watchdog).
        # With the obstacle cloud on it also publishes /obstacle_cloud, from
        # the same levelled points (obstacle_params). lidar_x/_y/_z are the
        # static transform's below, so the band's heights and the body crop
        # (the footprint's box in base_link, moved into livox_level by the
        # mount) agree with the TF tree.
        Node(package="nav_stack", executable="cloud_to_scan", name="cloud_to_scan",
             parameters=[params, obstacle_params,
                         {"lidar_x": ParameterValue(LaunchConfiguration("lidar_x"),
                                                    value_type=float),
                          "lidar_y": ParameterValue(LaunchConfiguration("lidar_y"),
                                                    value_type=float),
                          "lidar_z": ParameterValue(LaunchConfiguration("lidar_z"),
                                                    value_type=float)},
                         crossing_params],
             output="screen", respawn=True, respawn_delay=1.0),
        # The robot's /front_scan and /back_scan carry the robot's clock, not this
        # host's (~7 s ahead on 2026-11-10): every consumer reads these
        # re-stamped copies instead (scan_restamp.py).
        Node(package="nav_stack", executable="scan_restamp", name="scan_restamp",
             parameters=[crossing_params],
             output="screen", respawn=True, respawn_delay=1.0),

        # ---- TF ----------------------------------------------------------
        # base_link -> livox_level: the scan's frame. cloud_to_scan levels the
        # cloud by the lidar's measured ~5 deg pitch before slicing it, so the
        # scan is NOT in the pitched livox_frame -- it is in a level frame at
        # the lidar's position, hence no rotation here. Stamping the level scan
        # with livox_frame would make every consumer re-apply a pitch that has
        # already been removed.
        # x/y are measured, z is a placeholder: see the launch arguments
        # lidar_x/y/z above. Yaw is 0 (measured -1 deg, within the fit's noise).
        #
        # LIVE since 2026-11-16 (guide 16 §7): not a static_transform_publisher
        # any more but lidar_mount_tf, which publishes exactly these launch
        # arguments on /tf_static until the bridge writes
        # ~/.config/roverhub/lidar_mount.json, and from then on that file's
        # mount, within a second of each change -- no restart. cloud_to_scan
        # watches the same file for its levelling, body crop and band
        # (nav_stack/live_mount.py). No file: the stack as it was.
        Node(package="nav_stack", executable="lidar_mount_tf",
             name="base_to_livox_level", output="screen",
             parameters=[{"lidar_x": ParameterValue(LaunchConfiguration("lidar_x"),
                                                    value_type=float),
                          "lidar_y": ParameterValue(LaunchConfiguration("lidar_y"),
                                                    value_type=float),
                          "lidar_z": ParameterValue(LaunchConfiguration("lidar_z"),
                                                    value_type=float),
                          "base_frame": "base_link", "level_frame": "livox_level"}],
             respawn=True, respawn_delay=1.0),
        # base_link -> base_footprint: the robot's own scans are published in
        # base_footprint, so the costmaps need the link.
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="base_to_footprint", output="screen",
             arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0",
                        "base_link", "base_footprint"]),

        # ---- odom -> base_link ------------------------------------------
        # The robot publishes /foot_odom/data at 200 Hz but does NOT broadcast
        # the matching transform, so without this node the TF tree has a hole
        # at exactly the joint AMCL corrects, and nothing localises. It also
        # republishes /odom (RELIABLE, this host's clock, planar), the only
        # odometry the Nav2 servers read: they cannot match the robot's
        # BEST_EFFORT topic. Its distance is scaled by odom_distance_scale
        # (above); a value outside 0.8-1.25 stops the node, and with it the TF.
        Node(package="nav_stack", executable="odom_tf", name="odom_tf",
             parameters=[params,
                         {"distance_scale": ParameterValue(
                             LaunchConfiguration("odom_distance_scale"), value_type=float)}],
             output="screen"),

        # ---- map + localisation ------------------------------------------
        # map_server in both: /map is the 2-D map AMCL localises on, and what
        # the console and the bridge's checks read either way.
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[params, {"yaml_filename": map_yaml}], output="screen"),
        # localiser:=amcl -- the stack as it was.
        Node(package="nav2_amcl", executable="amcl", name="amcl",
             parameters=[params], output="screen", condition=amcl_chosen),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}],
             condition=amcl_chosen),
        # localiser:=cloud -- no AMCL; the 3-D localiser publishes map -> odom
        # and /amcl_pose in its place. Not a lifecycle node, so the manager
        # brings up map_server only. Respawned: it rebuilds its map from the
        # .pcd (or its cache) and starts unlocalised, as AMCL does after a
        # restart, so a crash costs the pose, never the stack.
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             parameters=[{"autostart": True, "node_names": ["map_server"]}],
             condition=cloud_chosen),
        Node(package="nav_stack", executable="cloud_localiser_node", name="cloud_localiser",
             output="screen", respawn=True, respawn_delay=2.0, condition=cloud_chosen,
             parameters=[{"cloud_pcd": ParameterValue(LaunchConfiguration("cloud_pcd"),
                                                      value_type=str),
                          # May be empty (nav2:=false): the node then guesses
                          # where the robot can stand from the cloud.
                          "planning_yaml": ParameterValue(LaunchConfiguration("planning_map"),
                                                          value_type=str),
                          "base_frame": "base_link", "odom_frame": "odom",
                          "map_frame": "map", "lidar_frame": "livox_level",
                          "floor_dir": ParameterValue(LaunchConfiguration("floor_dir"), value_type=str),
                          "map_id": ParameterValue(LaunchConfiguration("floor_map_id"), value_type=str),
                          "floor": ParameterValue(LaunchConfiguration("floor_index"), value_type=int)}]),
        # The 3-D finder beside AMCL (settled by _choose_finder: never with
        # localiser:=cloud, never without a cloud). Idle until the bridge's
        # relay asks: no lidar subscription and no map in memory between
        # requests (cloud_finder_node.py). planning_yaml as the cloud
        # localiser's, so both share one prepared-map cache. Respawned: it
        # holds nothing a restart loses.
        Node(package="nav_stack", executable="cloud_finder_node", name="cloud_finder",
             output="screen", respawn=True, respawn_delay=5.0, condition=finder_chosen,
             parameters=[{"cloud_pcd": ParameterValue(LaunchConfiguration("finder_pcd"),
                                                      value_type=str),
                          "planning_yaml": ParameterValue(LaunchConfiguration("planning_map"),
                                                          value_type=str),
                          "base_frame": "base_link", "odom_frame": "odom",
                          "lidar_frame": "livox_level",
                          "floor_dir": ParameterValue(LaunchConfiguration("floor_dir"), value_type=str),
                          "map_id": ParameterValue(LaunchConfiguration("floor_map_id"), value_type=str),
                          "floor": ParameterValue(LaunchConfiguration("floor_index"), value_type=int)}]),

        # ---- planning and control ----------------------------------------
        # The Nav2 servers are launched here rather than through nav2_bringup's
        # navigation_launch.py, because that file ends the velocity chain at the
        # smoother (smoother -> /cmd_vel) and the collision monitor has to come
        # after it. The velocity chain, topic by topic:
        #
        #   controller_server  --cmd_vel_nav-->  velocity_smoother
        #   behavior_server    --cmd_vel_nav-->  velocity_smoother   (spin; no backup)
        #   velocity_smoother  --cmd_vel_smoothed-->  collision_monitor
        #   collision_monitor  --/cmd_vel-->  robot_bridge's nav relay
        #   speed_cap          --/speed_limit-->  controller_server  (a cap, not a velocity)
        #
        # Nothing else is remapped onto /cmd_vel; tests/test_launch_chain.py
        # keeps it that way. Humble's behavior_server publishes a bare `cmd_vel`,
        # which stock bringup leaves pointing straight at the robot -- here its
        # recoveries go through the smoother and the monitor like everything else.
        GroupAction(
            condition=IfCondition(use_nav2),
            actions=[
                # The planning grid, on /planning_map (topic_name in the yaml).
                # A second map_server instance: the global costmap's static
                # layer reads this, AMCL keeps reading /map. Listed before
                # planner_server in the lifecycle manager so the grid is up
                # (transient-local) before anything plans. With the obstacle
                # cloud on it serves the unknown-as-occupied COPY
                # (_serve_planning_map); AMCL's map_server never does.
                Node(package="nav2_map_server", executable="map_server",
                     name="planning_map_server", output="screen",
                     parameters=[params, {"yaml_filename": planning_map_served}]),
                # Hosts the local costmap, so it gets obstacle_params too: with
                # the obstacle cloud on the costmap gains low_obstacle_layer.
                # With reverse or strafe on it also hosts FollowPathTight
                # beside FollowPath (2026-11-24, tight_controller.py).
                Node(package="nav2_controller", executable="controller_server",
                     name="controller_server", output="screen",
                     parameters=[params, obstacle_params, controller_params,
                                 controller_tight_params, controller_strafe_params,
                                 controller_last_params],
                     remappings=[("cmd_vel", "cmd_vel_nav")]),
                # The speed CAP the controller plans under (2026-11-24): 40 %
                # while either restamped scan has points in the body's path,
                # lifted 1 s after it clears, on /speed_limit, which
                # controller_server reads (speed_limit_topic in the yaml). It
                # replaces the collision monitor's slow zone, whose x0.4 after
                # MPPI put its ~0.1 m/s corridor asks under the bridge's drop
                # and stood the robot still (speed_cap.py). A plain node, not
                # lifecycle-managed; respawned like scan_restamp, and it
                # re-sends its answer every second, so a respawn on either side
                # heals within one. Only with Nav2: nothing else reads it.
                Node(package="nav_stack", executable="speed_cap", name="speed_cap",
                     parameters=[params], output="screen", respawn=True, respawn_delay=1.0),
                Node(package="nav2_smoother", executable="smoother_server",
                     name="smoother_server", output="screen", parameters=[params]),
                # Hosts the global costmap, so it gets obstacle_params too:
                # with the obstacle cloud on the costmap gains
                # scan_obstacle_layer and low_obstacle_layer, and the planner
                # replans round what they mark when it blocks the path.
                Node(package="nav2_planner", executable="planner_server",
                     name="planner_server", output="screen",
                     parameters=[params, obstacle_params]),
                Node(package="nav2_behaviors", executable="behavior_server",
                     name="behavior_server", output="screen", parameters=[params],
                     remappings=[("cmd_vel", "cmd_vel_nav")]),
                Node(package="nav2_bt_navigator", executable="bt_navigator",
                     name="bt_navigator", output="screen",
                     parameters=[params, {"default_nav_to_pose_bt_xml": bt_to_pose,
                                          "default_nav_through_poses_bt_xml": bt_through_poses}]),
                Node(package="nav2_waypoint_follower", executable="waypoint_follower",
                     name="waypoint_follower", output="screen", parameters=[params]),
                # Reads cmd_vel_nav, publishes cmd_vel_smoothed (its default).
                Node(package="nav2_velocity_smoother", executable="velocity_smoother",
                     name="velocity_smoother", output="screen",
                     parameters=[params, strafe_params, reverse_params],
                     remappings=[("cmd_vel", "cmd_vel_nav")]),
                # The LAST node before /cmd_vel: reads /cmd_vel_smoothed and
                # publishes /cmd_vel (cmd_vel_in_topic / cmd_vel_out_topic in the
                # yaml). Motion that would carry the robot's body into a person
                # within 1.2 s is slowed, no matter what the planner wants
                # (footprint_approach) -- the bridge drops the approach's last,
                # smallest asks (joy_trim.NAV_FORWARD_MIN_MPS), so the body
                # stops short; nothing here stops a turn. (Its slow zone is
                # gone since 2026-11-24: speed_cap above slows the controller
                # instead.) ⚠️ It does NOT stop the robot when /front_scan_now or
                # /back_scan_now stop arriving: in Humble a source older than
                # source_timeout is ignored, and the monitor goes on passing
                # velocity through, blind on that side. The stop for a dead
                # scan is robot_bridge's drive gate (nav_supervisor.py).
                # With strafe:=true it loads config/strafe.yaml after
                # nav2_quad.yaml: a third source, /obstacle_cloud, the only
                # one that sees beside the body (nav2_quad.yaml alone again
                # when off, which changes nothing).
                Node(package="nav2_collision_monitor", executable="collision_monitor",
                     name="collision_monitor", output="screen",
                     parameters=[params, strafe_params]),
                Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_navigation", output="screen",
                     parameters=[{"autostart": True,
                                  "node_names": ["planning_map_server",
                                                 "controller_server",
                                                 "smoother_server",
                                                 "planner_server",
                                                 "behavior_server",
                                                 "bt_navigator",
                                                 "waypoint_follower",
                                                 "velocity_smoother",
                                                 "collision_monitor"]}]),
            ],
        ),
    ])
