from setuptools import setup

package_name = "nav_stack"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/nav2_quad.yaml",
                                               "config/obstacle_cloud.yaml",
                                               "config/controller_mppi.yaml",
                                               "config/reverse.yaml",
                                               "config/strafe.yaml",
                                               "config/reverse_strafe.yaml"]),
        ("share/" + package_name + "/launch", ["launch/nav.launch.py"]),
        ("share/" + package_name + "/behavior_trees", [
            "behavior_trees/navigate_to_pose_no_backup.xml",
            "behavior_trees/navigate_through_poses_no_backup.xml",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dgholmes",
    maintainer_email="dogaragani@pict.kr",
    description="RoverHub navigation: AMCL or the 3-D cloud localiser against a surveyed map.",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "cloud_to_scan = nav_stack.cloud_to_scan:main",
            "odom_tf = nav_stack.odom_tf:main",
            "scan_restamp = nav_stack.scan_restamp:main",
            "lidar_mount_tf = nav_stack.lidar_mount_tf:main",
            "speed_cap = nav_stack.speed_cap:main",
            "cloud_localiser_node = nav_stack.cloud_localiser_node:main",
            "cloud_finder_node = nav_stack.cloud_finder_node:main",
        ],
    },
)
