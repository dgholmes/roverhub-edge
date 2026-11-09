"""Bring up navigation: cloud_to_scan, TF, map_server, AMCL and Nav2.

    ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml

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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("nav_stack")
    params = os.path.join(share, "config", "nav2_quad.yaml")
    map_yaml = LaunchConfiguration("map")
    use_nav2 = LaunchConfiguration("nav2")

    return LaunchDescription([
        DeclareLaunchArgument("map", description="Path to the map .yaml from tools/map_prep"),
        DeclareLaunchArgument("nav2", default_value="true",
                              description="false brings up only scan + TF + AMCL, "
                                          "for checking localisation before letting "
                                          "anything plan a path"),

        # ---- the scan AMCL localises from -------------------------------
        Node(package="nav_stack", executable="cloud_to_scan", name="cloud_to_scan",
             parameters=[params], output="screen"),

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
        # at exactly the joint AMCL corrects, and nothing localises.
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")),
            launch_arguments={"params_file": params, "use_sim_time": "false"}.items(),
            condition=IfCondition(use_nav2),
        ),
    ])
