#!/usr/bin/env bash
# Stop what scripts/nav_up.sh started (guide 15). RUN ON THE DEVICE.
#
# SIGINT to each recorded process group first, so ros2 launch shuts its nodes
# down in order; then SIGKILL anything that outlived 5 s, by exact process name.
# Never `pkill -f <pattern>`: run over ssh, the pattern is on ssh's own command
# line and the kill takes the session down with it (guide 15 §8).
set -o pipefail

PIDS="$HOME/nav_logs/pids"
if [ -f "$PIDS" ]; then
    while read -r pgid; do
        [ -n "$pgid" ] && kill -INT -- "-$pgid" 2>/dev/null
    done <"$PIDS"
    sleep 5
    rm -f "$PIDS"
fi

# Names as the kernel keeps them: truncated to 15 characters.
for name in livox_ros_drive amcl map_server lifecycle_manag cloud_to_scan odom_tf \
            static_transfor controller_serv planner_server behavior_server bt_navigator \
            smoother_server velocity_smooth collision_monit waypoint_follow; do
    pkill -9 -x "$name" 2>/dev/null
done

left=$(pgrep -c -x 'livox_ros_drive|amcl|map_server|cloud_to_scan|controller_serv' || true)
echo "nav_down: stopped (${left:-0} left)"
