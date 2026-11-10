"""Bring up navigation: cloud_to_scan, TF, map_server, AMCL, Nav2 and the collision monitor.

    ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml nav2:=false
    ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml planning_map:=/path/to/planning.yaml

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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav_stack.launch_checks import planning_map_problem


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


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("nav_stack")
    params = os.path.join(share, "config", "nav2_quad.yaml")
    # Nav2's stock trees end their recoveries with BackUp; these are the same
    # trees without it (final review M3 -- reverse is unmeasured and the rear
    # costmap is thin). Both navigators load their tree at activation.
    bt_to_pose = os.path.join(share, "behavior_trees", "navigate_to_pose_no_backup.xml")
    bt_through_poses = os.path.join(share, "behavior_trees", "navigate_through_poses_no_backup.xml")
    map_yaml = LaunchConfiguration("map")
    planning_map_yaml = LaunchConfiguration("planning_map")
    use_nav2 = LaunchConfiguration("nav2")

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
        # Before ANY node: a refused launch starts nothing.
        OpaqueFunction(function=_require_planning_map),

        # ---- the scan AMCL localises from -------------------------------
        # Respawned: the node exits when its input goes silent, because on
        # 2026-11-10 its whole DDS participant went deaf and only a new process
        # received the lidar again (cloud_to_scan.py's watchdog).
        Node(package="nav_stack", executable="cloud_to_scan", name="cloud_to_scan",
             parameters=[params], output="screen", respawn=True, respawn_delay=1.0),
        # The robot's /front_scan and /back_scan carry the robot's clock, not this
        # host's (~7 s ahead on 2026-11-10): every consumer reads these
        # re-stamped copies instead (scan_restamp.py).
        Node(package="nav_stack", executable="scan_restamp", name="scan_restamp",
             output="screen", respawn=True, respawn_delay=1.0),

        # ---- TF ----------------------------------------------------------
        # base_link -> livox_level: the scan's frame. cloud_to_scan levels the
        # cloud by the lidar's measured ~5 deg pitch before slicing it, so the
        # scan is NOT in the pitched livox_frame -- it is in a level frame at
        # the lidar's position, hence no rotation here. Stamping the level scan
        # with livox_frame would make every consumer re-apply a pitch that has
        # already been removed.
        # ⚠️ The x/y/z is still a PLACEHOLDER. An error in it is a constant
        # offset AMCL absorbs into a wrong pose rather than reports; measure
        # base_link to the lidar's optical centre on the real backpack, and the
        # yaw of its forward axis (assumed 0 -- consistent with 2026-11-09's
        # localisation, not proven by it).
        Node(package="tf2_ros", executable="static_transform_publisher",
             name="base_to_livox_level", output="screen",
             arguments=["--x", "0.0", "--y", "0.0", "--z", "0.25",
                        "--frame-id", "base_link", "--child-frame-id", "livox_level"]),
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
        # BEST_EFFORT topic.
        Node(package="nav_stack", executable="odom_tf", name="odom_tf",
             parameters=[params], output="screen"),

        # ---- map + localisation ------------------------------------------
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[params, {"yaml_filename": map_yaml}], output="screen"),
        Node(package="nav2_amcl", executable="amcl", name="amcl",
             parameters=[params], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             parameters=[{"autostart": True, "node_names": ["map_server", "amcl"]}]),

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
                # (transient-local) before anything plans.
                Node(package="nav2_map_server", executable="map_server",
                     name="planning_map_server", output="screen",
                     parameters=[params, {"yaml_filename": planning_map_yaml}]),
                Node(package="nav2_controller", executable="controller_server",
                     name="controller_server", output="screen", parameters=[params],
                     remappings=[("cmd_vel", "cmd_vel_nav")]),
                Node(package="nav2_smoother", executable="smoother_server",
                     name="smoother_server", output="screen", parameters=[params]),
                Node(package="nav2_planner", executable="planner_server",
                     name="planner_server", output="screen", parameters=[params]),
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
                     name="velocity_smoother", output="screen", parameters=[params],
                     remappings=[("cmd_vel", "cmd_vel_nav")]),
                # The LAST node before /cmd_vel: reads /cmd_vel_smoothed and
                # publishes /cmd_vel (cmd_vel_in_topic / cmd_vel_out_topic in the
                # yaml). A person inside its stop zone zeroes the velocity no
                # matter what the planner wants; inside its slow zone it scales
                # it down. ⚠️ It does NOT stop the robot when /front_scan_now or
                # /back_scan_now stop arriving: in Humble a source older than
                # source_timeout is ignored, and the monitor goes on passing
                # velocity through, blind on that side. The stop for a dead
                # scan is robot_bridge's drive gate (nav_supervisor.py).
                Node(package="nav2_collision_monitor", executable="collision_monitor",
                     name="collision_monitor", output="screen", parameters=[params]),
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
