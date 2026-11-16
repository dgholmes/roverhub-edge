#!/bin/bash
# Save FIRST. Ctrl+C in FAST-LIO2 saves nothing on this branch (guide 12 sec.5):
# /map_save while it is still running is the only way the map reaches disk.
#
#   stop.sh             save the map, then stop; exit 3 (nothing stopped) if no map was written
#   stop.sh --no-save   stop without saving: the bags are kept, no map is written.
#                       What the bridge runs to discard a survey, to clean up a
#                       start that failed, and after a save that wrote nothing.
. "${SURVEY_RUN_DIR:-/tmp/survey}/env.sh"
SAVE=true
case "${1:-}" in
  --no-save) SAVE=false ;;
  "") ;;
  *) echo "usage: stop.sh [--no-save]"; exit 2 ;;
esac
STAMP=$(cat $D/stamp)
# Where start.sh put them (SURVEY_OUT, or the stamp's names as before).
MAP=$(cat $D/map_path 2>/dev/null || echo "$HOME/maps/map_$STAMP.pcd")
BAG=$(cat $D/bag_path 2>/dev/null || echo "$HOME/bags/room_$STAMP")
if [ "$SAVE" = true ]; then
  echo "=== saving map ==="
  timeout 60 ros2 service call /map_save std_srvs/srv/Trigger 2>&1 | tail -2
  ls -lh "$MAP" 2>/dev/null || echo "NO MAP FILE -- do not stop anything, investigate first"
  [ -s "$MAP" ] || exit 3
else
  echo "=== not saving the map (--no-save) ==="
fi
# SIGINT, not KILL: the bag only writes a valid mcap footer on a clean stop.
kill -INT $(cat $D/bag.pid) 2>/dev/null
[ -f $D/cam_bag.pid ] && kill -INT $(cat $D/cam_bag.pid) 2>/dev/null   # the optional camera bag
sleep 4
pkill -INT -x fastlio_mapping; kill -INT $(cat $D/fastlio.pid) 2>/dev/null; sleep 3
kill -INT $(cat $D/driver.pid) 2>/dev/null; sleep 3
pkill -9 -x fastlio_mapping 2>/dev/null; pkill -9 -x livox_ros_drive 2>/dev/null
echo "left running: driver $(pgrep -xc livox_ros_drive) fastlio $(pgrep -xc fastlio_mapping)"
echo "=== bag ==="; ros2 bag info "$BAG" 2>&1 | grep -E "Duration|Messages|Topic" | head -8
[ -f $D/camera_bag.sh ] && bash $D/camera_bag.sh stop
