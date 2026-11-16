#!/bin/bash
. /tmp/survey/env.sh
echo "driver $(pgrep -xc livox_ros_drive)  fastlio $(pgrep -xc fastlio_mapping)  bag $(du -sh ~/bags/room_$(cat $D/stamp) 2>/dev/null | cut -f1)"
[ -f $D/camera_bag.sh ] && bash $D/camera_bag.sh status
timeout 6 ros2 topic hz /Odometry 2>&1 | grep -m1 "average rate" || echo "NO /Odometry"
timeout 5 ros2 topic echo --once /Odometry --field pose.pose.position 2>/dev/null | tr '\n' ' '; echo
