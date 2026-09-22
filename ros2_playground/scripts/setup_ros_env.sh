#!/usr/bin/env bash
# Source me:  source ros2_playground/scripts/setup_ros_env.sh
# Sets up a ROS 2 Humble shell that can see the robot's DDS graph.
#
# Deliberately NOT in ~/.bashrc -- ROS 2 in the bridge's environment leaks
# PYTHONPATH/LD_LIBRARY_PATH into its venv. See guide 10 section 3.2.

if [ "${BASH_SOURCE[0]}" = "${0}" ]; then
  echo "ERROR: source this script, don't execute it." >&2
  exit 1
fi

source /opt/ros/humble/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0

EDGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

# DDS binds to the NIC that routes to the robot. If the robot is not
# reachable, fall back to localhost-only -- otherwise a CYCLONEDDS_URI pinned
# to a DOWN interface stops even two local ROS 2 nodes from finding each
# other, which presents as a broken ROS install (see guide 10 section 6.2).
#
# Test by reachability, not by parsing `ip route get`: with the wired NIC
# down the route still resolves via the WiFi gateway, so a route check
# reports success while nothing can actually be reached.
if ping -c 1 -W 1 192.168.5.2 >/dev/null 2>&1; then
  source "${EDGE_ROOT}/scripts/setup_dds_env.sh"
  unset ROS_LOCALHOST_ONLY
  echo "ROS 2 env: domain ${ROS_DOMAIN_ID}, cyclonedds, robot-facing NIC"
else
  unset CYCLONEDDS_URI
  export ROS_LOCALHOST_ONLY=1
  echo "ROS 2 env: domain ${ROS_DOMAIN_ID}, cyclonedds, LOCALHOST ONLY"
  echo "  (robot at 192.168.5.2 unreachable -- its topics will NOT be visible)"
fi

# Overlay the playground workspace if it has been built.
[ -f "${EDGE_ROOT}/ros2_playground/ws/install/setup.bash" ] && \
  source "${EDGE_ROOT}/ros2_playground/ws/install/setup.bash"
