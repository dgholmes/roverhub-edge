#!/usr/bin/env bash
# Start the Mid-360S driver and the Nav2 stack on the edge device (guide 15).
#
#   scripts/nav_up.sh ~/maps/office-survey2/survey2-structure_floor0.yaml          # localisation only
#   scripts/nav_up.sh --nav2 ~/maps/office-survey2/survey2-structure_floor0.yaml \
#       --planning-map ~/maps/office-survey2/survey2-planning.yaml              # + planner, controller, collision monitor
#   scripts/nav_up.sh --nav2 <map.yaml> --planning-map <planning.yaml> \
#       --obstacle-cloud                                                         # + the live 0.05-0.9 m obstacle band
#   scripts/nav_up.sh ... --lidar-z 0.31                                         # base_link -> lidar height, metres
#   scripts/nav_up.sh ... --dry-run                                              # print the launch line; start nothing
#
# --obstacle-cloud (launch obstacle_cloud:=true) adds the low obstacle band to
# the local costmap. Off by default and only with --nav2: its CPU and clock
# behaviour on the device are unmeasured (guide 15 §7.1 -- check that list
# first). --lidar-z (launch lidar_z:=) replaces the 0.25 m placeholder for the
# lidar's height above base_link; it moves the transform AMCL localises
# through as well as the obstacle band, so it is valid without --nav2.
#
# Two maps: the first localises (AMCL, /map); --planning-map is the PLANNING
# GRID the planner plans on (/planning_map), made by tools/map_prep/planning_grid.py
# in the root repo. --nav2 refuses to start without it -- the localisation map
# is never planned on (nav_stack/README.md, "Running it").
#
# RUN ON THE DEVICE. Each process gets its own session (setsid) and its process
# group id is written to ~/nav_logs/pids, so scripts/nav_down.sh can stop exactly
# what this started. Logs: ~/nav_logs/{driver,nav}.log.
#
# Starting this moves nothing. Velocity reaches the robot only through the
# bridge, and only once NAV_ENABLED=true and a goal is sent from the console.
set -o pipefail

USAGE="usage: nav_up.sh [--nav2 --planning-map <planning.yaml> [--obstacle-cloud]] [--lidar-z <m>] [--dry-run] <map.yaml>"
NAV2=false
MAP_YAML=""
PLANNING_YAML=""
OBSTACLE_CLOUD=false
LIDAR_Z=""
DRY_RUN=false
while [ $# -gt 0 ]; do
    case "$1" in
        --nav2) NAV2=true ;;
        --planning-map)
            if [ $# -lt 2 ]; then echo "$USAGE   (--planning-map needs a path)" >&2; exit 2; fi
            PLANNING_YAML="$2"; shift ;;
        --obstacle-cloud) OBSTACLE_CLOUD=true ;;
        --lidar-z)
            # A plain decimal in metres; nav.launch.py casts it to a float.
            if [ $# -lt 2 ] || ! [[ "$2" =~ ^-?[0-9]*\.?[0-9]+$ ]]; then
                echo "$USAGE   (--lidar-z needs a height in metres, e.g. 0.31)" >&2; exit 2
            fi
            LIDAR_Z="$2"; shift ;;
        --dry-run) DRY_RUN=true ;;
        -*) echo "$USAGE   (unknown option '$1')" >&2; exit 2 ;;
        *)
            if [ -n "$MAP_YAML" ]; then echo "$USAGE   (one map.yaml only)" >&2; exit 2; fi
            MAP_YAML="$1" ;;
    esac
    shift
done
# Nothing reads the obstacle cloud without Nav2's local costmap.
if [ "$OBSTACLE_CLOUD" = true ] && [ "$NAV2" != true ]; then
    echo "nav_up: --obstacle-cloud needs --nav2: only Nav2's local costmap reads it." >&2
    exit 2
fi
if [ -z "$MAP_YAML" ] || [ ! -f "$MAP_YAML" ]; then
    echo "$USAGE   (no map at '${MAP_YAML}')" >&2
    exit 2
fi
MAP_YAML="$(readlink -f "$MAP_YAML")"

# --nav2 plans, and the planner plans ONLY on the planning grid: never fall
# back to the localisation map, whose unknown space is not "never walked".
# nav.launch.py refuses this too; refusing here says so before the driver starts.
LAUNCH_ARGS=(map:="$MAP_YAML" nav2:="$NAV2")
if [ "$NAV2" = true ]; then
    if [ -z "$PLANNING_YAML" ] || [ ! -f "$PLANNING_YAML" ]; then
        echo "nav_up: --nav2 needs --planning-map <planning.yaml> (no planning map at '${PLANNING_YAML}')." >&2
        echo "        Make it from the survey with tools/map_prep/planning_grid.py in the root repo." >&2
        echo "        The localisation map is not a planning map. For localisation only, drop --nav2." >&2
        exit 2
    fi
    PLANNING_YAML="$(readlink -f "$PLANNING_YAML")"
    LAUNCH_ARGS+=(planning_map:="$PLANNING_YAML")
elif [ -n "$PLANNING_YAML" ]; then
    echo "nav_up: --planning-map ignored without --nav2 (nothing plans)." >&2
    PLANNING_YAML=""
fi
# Only what was asked for: an absent flag leaves the launch file's default.
[ "$OBSTACLE_CLOUD" = true ] && LAUNCH_ARGS+=(obstacle_cloud:=true)
[ -n "$LIDAR_Z" ] && LAUNCH_ARGS+=(lidar_z:="$LIDAR_Z")

if [ "$DRY_RUN" = true ]; then
    echo "nav_up: would run: ros2 launch nav_stack nav.launch.py ${LAUNCH_ARGS[*]}"
    exit 0
fi

LOGS="$HOME/nav_logs"
PIDS="$LOGS/pids"
mkdir -p "$LOGS"

# One driver at a time: two instances fight over the lidar's ports and both
# publish half the points. The kernel truncates its name to 15 characters, so
# match "livox_ros_drive", never the full node name (guide 15 §8).
if pgrep -x livox_ros_drive >/dev/null || pgrep -x amcl >/dev/null; then
    echo "nav_up: a lidar driver or AMCL is already running -- run scripts/nav_down.sh first" >&2
    exit 1
fi

# setup.bash reads unset variables, so no `set -u` above.
# shellcheck disable=SC1090
source /opt/ros/humble/setup.bash
source "$HOME/livox_ws/install/setup.bash"
source "$HOME/roverhub/nav_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# The robot-link DDS config the bridge itself uses (start_bridge.sh), so the
# bridge's nav relay child and this stack discover each other.
if [ -f "$HOME/.config/roverhub/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI="file://$HOME/.config/roverhub/cyclonedds.xml"
fi

CFG="$HOME/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"
# xfer_format 0 = PointCloud2, which cloud_to_scan reads. FAST-LIO2 surveying
# needs 1 (CustomMsg) instead -- never run both at once.
setsid ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
    -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
    -p output_data_type:=0 -p frame_id:=livox_frame -p user_config_path:="$CFG" \
    -p cmdline_input_bd_code:=livox0000000001 >"$LOGS/driver.log" 2>&1 </dev/null &
echo $! >"$PIDS"
sleep 6

setsid ros2 launch nav_stack nav.launch.py "${LAUNCH_ARGS[@]}" \
    >"$LOGS/nav.log" 2>&1 </dev/null &
echo $! >>"$PIDS"
sleep 12

if grep -q "Managed nodes are active" "$LOGS/nav.log"; then
    echo "nav_up: driver and stack up (nav2=$NAV2, map $MAP_YAML${PLANNING_YAML:+, planning map $PLANNING_YAML}, obstacle cloud $OBSTACLE_CLOUD${LIDAR_Z:+, lidar_z $LIDAR_Z})."
    echo "        AMCL waits for an initial pose:"
    echo "        set it from the console (LiveOps > Set position)."
else
    echo "nav_up: the stack did not report active within 12 s -- read $LOGS/nav.log" >&2
    exit 1
fi
