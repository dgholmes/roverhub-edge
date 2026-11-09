#!/bin/bash
# Start a survey: lidar driver (CustomMsg, for FAST-LIO2), a raw bag, FAST-LIO2.
# The robot MUST be standing still when this runs: FAST-LIO2 fixes gravity and
# the IMU biases in its first 2-3 s, and motion then is drift for the whole map.
# no set -u: ROS setup.bash reads unset variables and aborts under it
. /tmp/survey/env.sh
if [ "$(pgrep -xc livox_ros_drive)" != "0" ] || [ "$(pgrep -xc fastlio_mapping)" != "0" ]; then
  echo "REFUSING: a driver or FAST-LIO2 is already running"; exit 1; fi
STAMP=$(date +%Y%m%d_%H%M); echo "$STAMP" > $D/stamp; mkdir -p ~/maps ~/bags
nohup ros2 launch livox_ros_driver2 msg_MID360s_launch.py > $D/driver.log 2>&1 &
echo $! > $D/driver.pid
for i in $(seq 1 20); do ros2 topic list 2>/dev/null | grep -qx /livox/lidar && break; sleep 1; done
ros2 topic list 2>/dev/null | grep -qx /livox/lidar || { echo "FAILED: no /livox/lidar after 20 s"; exit 2; }
# Raw lidar + IMU is what lets the map, and later the ray-cast free space, be
# rebuilt offline without walking again. /Odometry and /path are FAST-LIO2's
# trajectory -- the input ray-casting needs -- and cost almost nothing.
nohup ros2 bag record -s mcap /livox/lidar /livox/imu /foot_odom/data /Odometry /path \
  -o ~/bags/room_$STAMP > $D/bag.log 2>&1 &
echo $! > $D/bag.pid
nohup ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file ~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml \
  -p map_file_path:=$HOME/maps/map_$STAMP.pcd -p publish.dense_publish_en:=true \
  > $D/fastlio.log 2>&1 &
echo $! > $D/fastlio.pid
echo "started survey $STAMP"
