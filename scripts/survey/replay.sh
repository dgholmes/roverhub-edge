#!/bin/bash
# Replay the survey bag through FAST-LIO2 with no robot.
#   replay_x.sh RATE START_OFFSET_S WALL_S TAG SAVE(0|1) ["-p name:=value ..."]
# Plays ONLY /livox/lidar and /livox/imu: the bag also holds the original run's
# /Odometry and /path, and FAST-LIO2 publishes those itself.
. /tmp/survey/env.sh
RATE=$1; OFF=$2; WALL=$3; TAG=$4; SAVE=$5; EXTRA="${6:-}"
SRC=~/bags/room_$(cat /tmp/survey/stamp)
if [ "$(pgrep -xc fastlio_mapping)" != "0" ] || [ "$(pgrep -xc livox_ros_drive)" != "0" ]; then
  echo "REFUSING: FAST-LIO2 or the live driver is running"; exit 1; fi
rm -rf ~/bags/replay_$TAG
# $EXTRA is deliberately unquoted: it is a list of "-p name:=value" words.
nohup ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file ~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml \
  -p map_file_path:=$HOME/maps/replay_$TAG.pcd -p publish.dense_publish_en:=true $EXTRA \
  > /tmp/survey/replay_$TAG.fastlio.log 2>&1 &
nohup ros2 bag record -s mcap /Odometry -o ~/bags/replay_$TAG > /tmp/survey/replay_$TAG.rec.log 2>&1 &
REC=$!
sleep 4
echo "replay $TAG: rate $RATE from ${OFF}s for ${WALL}s wall  extra: ${EXTRA:-none}"
timeout $WALL ros2 bag play $SRC --topics /livox/lidar /livox/imu --rate $RATE --start-offset $OFF \
  > /tmp/survey/replay_$TAG.play.log 2>&1
sleep 2
if [ "$SAVE" = "1" ]; then
  timeout 60 ros2 service call /map_save std_srvs/srv/Trigger 2>&1 | tail -1
  ls -lh ~/maps/replay_$TAG.pcd
fi
kill -INT $REC; sleep 3
pkill -INT -x fastlio_mapping; sleep 3; pkill -9 -x fastlio_mapping 2>/dev/null
echo "left running: fastlio $(pgrep -xc fastlio_mapping)"
echo "warnings: $(grep -c WARN /tmp/survey/replay_$TAG.fastlio.log)"
