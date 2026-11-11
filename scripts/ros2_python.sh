#!/usr/bin/env bash
# The ROS 2 Python the bridge's nav relay child runs under. Point NAV_PYTHON at
# this file (robot_bridge/.env) when NAV_ENABLED=true:
#
#   NAV_PYTHON=/home/rover/roverhub/roverhub-edge/scripts/ros2_python.sh
#
# Why a wrapper, not ROS 2 sourced in start_bridge.sh: the relay child is the
# only process that needs rclpy. Sourcing ROS 2 into the bridge itself would put
# /opt/ros/humble's CycloneDDS on the bridge's LD_LIBRARY_PATH, in front of the
# one dds_middleware_python bundles -- a library mismatch that can fail silently
# the way the 2026-10-16 type-hash mismatch did (docs/audit/2026-10-16-*).
# Loading ROS 2 here keeps it inside the child.
#
# The child inherits the bridge's environment otherwise, including
# CYCLONEDDS_URI (start_bridge.sh exports the robot-link config), so it
# discovers Nav2 the same way the Nav2 stack is launched to.
set -o pipefail

ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [ ! -f "$ROS_SETUP" ]; then
    echo "ros2_python: no ROS 2 setup at $ROS_SETUP" >&2
    exit 1
fi

# setup.bash reads unset variables; it must not run under `set -u`.
# shellcheck disable=SC1090
source "$ROS_SETUP"
# Nav2 runs on CycloneDDS here; a child on Humble's default (Fast DDS) would
# never see it.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

exec /usr/bin/python3 "$@"
