#!/usr/bin/env bash
# Stop what scripts/nav_up.sh started (guide 15). RUN ON THE DEVICE.
#
#   scripts/nav_down.sh
#
# When the stack runs as a service (roverhub-nav.service, guide 15 §4.1) this
# stops nothing and prints the systemctl commands instead: systemd restarts
# whatever is killed under it, and stopping the unit already takes every
# process in its cgroup down.
#
# For a stack started by hand:
# 1. SIGINT to each process group nav_up.sh recorded in ~/nav_logs/pids, so
#    ros2 launch shuts its nodes down in order -- but only a group that still
#    holds a nav process. The file survives a reboot, and after one a recorded
#    id can be anybody's group, this ssh session's included.
# 2. SIGINT to any `ros2 launch nav_stack` or `ros2 run livox_ros_driver2`
#    wrapper still alive, found by pid with a bracketed pgrep pattern -- for
#    when the pids file is missing or stale. A launch left alive would RESPAWN
#    cloud_to_scan and scan_restamp (respawn=True) a second after step 4
#    killed them.
# 3. Wait up to 10 s for all of it to exit.
# 4. SIGKILL whatever is left: each recorded group WHOLE, whatever its members
#    are called; those wrappers by pid; every node by EXACT process name
#    (NAMES below). Until 2026-11-11 only the last two happened, so anything
#    in the groups the name list did not know -- scan_restamp until that day,
#    a `ros2 run` wrapper the pattern missed -- was left to be killed by pid.
# 5. Name anything still alive, by pid, and exit 1 if there is any.
#
# Why the wrappers can need the SIGKILL: nav_up.sh starts its children with
# `&` in a script, and bash starts every background job with SIGINT ignored
# when job control is off; Python keeps it ignored. So the `ros2 run` wrapper
# sits through step 1 and exits only once its driver has. Measured in an
# ubuntu:22.04 container, 2026-11-11 (SigIgn 0x6). nav_service.sh avoids it.
#
# Never `pkill -f <pattern>`: run over ssh, the pattern is on ssh's own command
# line and the kill takes the session down with it (guide 15 §8). `pgrep -f`
# with a bracketed pattern ("[r]os2 ...") cannot match a command line that
# merely contains the pattern, and only the pids it returns are signalled.
set -o pipefail

PIDS="$HOME/nav_logs/pids"
UNIT="roverhub-nav.service"

# Names as the kernel keeps them: truncated to 15 characters. One per
# executable nav.launch.py starts, plus the driver; tests/test_nav_up_down.py
# fails if the launch file gains one that is missing here. planning_map_server
# runs the map_server executable, so `map_server` covers both map servers.
NAMES=(livox_ros_drive amcl map_server lifecycle_manag cloud_to_scan scan_restamp odom_tf lidar_mount_tf
       static_transfor controller_serv planner_server behavior_server bt_navigator
       smoother_server velocity_smooth collision_monit waypoint_follow speed_cap
       cloud_localiser cloud_finder_no)
PATTERN="$(IFS='|'; echo "${NAMES[*]}")"

if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet "$UNIT" 2>/dev/null; then
    cat <<EOF
nav_down: the nav stack runs as $UNIT; nothing stopped.
          Killing it here would only make systemd start it again. Instead:

  sudo systemctl stop $UNIT              # stop it (it starts again at the next boot)
  sudo systemctl disable --now $UNIT     # stop it and keep it off across reboots
  kill -INT \$(systemctl show -p MainPID --value $UNIT)   # restart it, no sudo
EOF
    exit 3
fi

wrappers() {
    pgrep -f '[r]os2 launch nav_stack' 2>/dev/null
    pgrep -f '[r]os2 run livox_ros_driver2' 2>/dev/null
}

is_nav_pid() {
    local pid="$1" comm name
    comm="$(cat "/proc/$pid/comm" 2>/dev/null)" || return 1
    for name in "${NAMES[@]}"; do
        [ "$comm" = "$name" ] && return 0
    done
    if [ "$comm" = ros2 ]; then
        case "$(tr '\0' ' ' <"/proc/$pid/cmdline" 2>/dev/null)" in
            *"ros2 launch nav_stack"*|*"ros2 run livox_ros_driver2"*) return 0 ;;
        esac
    fi
    return 1
}

# A recorded group is ours only while one of its members is a nav process.
is_nav_group() {
    local p
    for p in $(pgrep -g "$1" 2>/dev/null); do
        is_nav_pid "$p" && return 0
    done
    return 1
}

# Named nav processes still running. A zombie is dead -- it only waits for its
# parent to reap it -- and pgrep counts it, so it is left out.
live_nav_pids() {
    local p
    for p in $(pgrep -x "$PATTERN" 2>/dev/null); do
        case "$(cut -d' ' -f3 "/proc/$p/stat" 2>/dev/null)" in
            Z|X|"") ;;
            *) echo "$p" ;;
        esac
    done
}

anything_left() {
    [ -n "$(live_nav_pids)$(wrappers)" ]
}

groups=()
if [ -f "$PIDS" ]; then
    while read -r pgid; do
        [[ "$pgid" =~ ^[0-9]+$ ]] || continue
        is_nav_group "$pgid" && groups+=("$pgid")
    done <"$PIDS"
fi
rm -f "$PIDS"

signalled=false
for pgid in "${groups[@]}"; do
    kill -INT -- "-$pgid" 2>/dev/null && signalled=true
done
for pid in $(wrappers); do
    kill -INT "$pid" 2>/dev/null
    signalled=true
done
if [ "$signalled" = true ]; then
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        anything_left || break
        sleep 1
    done
fi

killed=false
for pgid in "${groups[@]}"; do
    kill -9 -- "-$pgid" 2>/dev/null && killed=true
done
for pid in $(wrappers); do
    kill -9 "$pid" 2>/dev/null && killed=true
done
for name in "${NAMES[@]}"; do
    pkill -9 -x "$name" 2>/dev/null && killed=true
done
# A SIGKILLed process is gone once its parent reaps it; give that a moment.
if [ "$killed" = true ]; then
    for _ in 1 2 3; do
        anything_left || break
        sleep 1
    done
fi

left=$(pgrep -c -x 'livox_ros_drive|amcl|map_server|lifecycle_manag|cloud_to_scan|scan_restamp|odom_tf|lidar_mount_tf|static_transfor|controller_serv|planner_server|behavior_server|bt_navigator|smoother_server|velocity_smooth|collision_monit|waypoint_follow|speed_cap|cloud_localiser|cloud_finder_no' || true)
if [ "${left:-0}" != 0 ]; then
    survivors="$(live_nav_pids)"
    if [ -n "$survivors" ]; then
        echo "nav_down: still alive after SIGKILL:" >&2
        for p in $survivors; do
            echo "  $p $(cat "/proc/$p/comm" 2>/dev/null)" >&2
        done
        exit 1
    fi
fi
echo "nav_down: stopped (0 left)"
if command -v systemctl >/dev/null 2>&1 && systemctl is-enabled --quiet "$UNIT" 2>/dev/null; then
    echo "          $UNIT is installed but was not running; hand the stack back to it with:"
    echo "          sudo systemctl start $UNIT"
fi
