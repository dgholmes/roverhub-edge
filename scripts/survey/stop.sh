#!/bin/bash
# Save FIRST. Ctrl+C in FAST-LIO2 saves nothing on this branch (guide 12 sec.5):
# /map_save while it is still running is the only way the map reaches disk.
. /tmp/survey/env.sh
STAMP=$(cat $D/stamp)
echo "=== saving map ==="
timeout 60 ros2 service call /map_save std_srvs/srv/Trigger 2>&1 | tail -2
ls -lh ~/maps/map_$STAMP.pcd 2>/dev/null || echo "NO MAP FILE -- do not stop anything, investigate first"
[ -s ~/maps/map_$STAMP.pcd ] || exit 3
# SIGINT, not KILL: the bag only writes a valid mcap footer on a clean stop.
kill -INT $(cat $D/bag.pid) 2>/dev/null
[ -f $D/cam_bag.pid ] && kill -INT $(cat $D/cam_bag.pid) 2>/dev/null   # the optional camera bag
sleep 4
pkill -INT -x fastlio_mapping; kill -INT $(cat $D/fastlio.pid) 2>/dev/null; sleep 3
kill -INT $(cat $D/driver.pid) 2>/dev/null; sleep 3
pkill -9 -x fastlio_mapping 2>/dev/null; pkill -9 -x livox_ros_drive 2>/dev/null
echo "left running: driver $(pgrep -xc livox_ros_drive) fastlio $(pgrep -xc fastlio_mapping)"
echo "=== bag ==="; ros2 bag info ~/bags/room_$STAMP 2>&1 | grep -E "Duration|Messages|Topic" | head -8
[ -f $D/camera_bag.sh ] && bash $D/camera_bag.sh stop
