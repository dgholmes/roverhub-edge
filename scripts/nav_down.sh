#!/usr/bin/env bash
# Stop what scripts/nav_up.sh started (guide 15). RUN ON THE DEVICE.
#
#   scripts/nav_down.sh
#
# 1. SIGINT to each process group nav_up.sh recorded in ~/nav_logs/pids, so
#    ros2 launch shuts its nodes down in order.
# 2. SIGINT to any `ros2 launch nav_stack` or `ros2 run livox_ros_driver2`
#    wrapper still alive, found by pid with a bracketed pgrep pattern -- for
#    when the pids file is missing or stale. A launch left alive would RESPAWN
#    cloud_to_scan and scan_restamp (respawn=True) a second after step 3
#    killed them.
# 3. After 5 s, SIGKILL whatever is left: those wrappers by pid, every node by
#    EXACT process name (NAMES below).
#
# Never `pkill -f <pattern>`: run over ssh, the pattern is on ssh's own command
# line and the kill takes the session down with it (guide 15 §8). `pgrep -f`
# with a bracketed pattern ("[r]os2 ...") cannot match a command line that
# merely contains the pattern, and only the pids it returns are signalled.
set -o pipefail

PIDS="$HOME/nav_logs/pids"

# Names as the kernel keeps them: truncated to 15 characters. One per
# executable nav.launch.py starts, plus the driver; tests/test_nav_up_down.py
# fails if the launch file gains one that is missing here. planning_map_server
# runs the map_server executable, so `map_server` covers both map servers.
# (scan_restamp was missing until 2026-11-11, so it was stopped only when
# step 1's SIGINT reached it.)
NAMES=(livox_ros_drive amcl map_server lifecycle_manag cloud_to_scan scan_restamp odom_tf
       static_transfor controller_serv planner_server behavior_server bt_navigator
       smoother_server velocity_smooth collision_monit waypoint_follow)

wrappers() {
    pgrep -f '[r]os2 launch nav_stack' 2>/dev/null
    pgrep -f '[r]os2 run livox_ros_driver2' 2>/dev/null
}

signalled=false
if [ -f "$PIDS" ]; then
    while read -r pgid; do
        [ -n "$pgid" ] && kill -INT -- "-$pgid" 2>/dev/null
    done <"$PIDS"
    signalled=true
fi
for pid in $(wrappers); do
    kill -INT "$pid" 2>/dev/null
    signalled=true
done
if [ "$signalled" = true ]; then
    sleep 5
fi
rm -f "$PIDS"

for pid in $(wrappers); do
    kill -9 "$pid" 2>/dev/null
done
for name in "${NAMES[@]}"; do
    pkill -9 -x "$name" 2>/dev/null
done

left=$(pgrep -c -x 'livox_ros_drive|amcl|map_server|cloud_to_scan|scan_restamp|controller_serv' || true)
echo "nav_down: stopped (${left:-0} left)"
