#!/usr/bin/env bash
# Start the Mid-360S driver and the Nav2 stack on the edge device (guide 15).
#
#   scripts/nav_up.sh ~/maps/office-survey2/survey2-structure_floor0.yaml          # localisation only
#   scripts/nav_up.sh --nav2 ~/maps/office-survey2/survey2-structure_floor0.yaml \
#       --planning-map ~/maps/office-survey2/survey2-planning.yaml              # + planner, controller, collision monitor,
#                                                                                #   and the live 0.05-0.9 m obstacle band
#   scripts/nav_up.sh --nav2 <map.yaml> --planning-map <planning.yaml> \
#       --no-obstacle-cloud                                                      # the same WITHOUT the live band
#   scripts/nav_up.sh ... --lidar-z 0.31                                         # base_link -> lidar height, metres
#   scripts/nav_up.sh ... --lidar-x 0.234 --lidar-y 0.015                        # base_link -> lidar, forward / left, metres
#   scripts/nav_up.sh ... --odom-distance-scale 1.10                             # foot odometry's distance scale
#   scripts/nav_up.sh ... --dry-run                                              # print the launch line; start nothing
#
# The obstacle cloud -- the live low band in both costmaps, so the planner
# routes round a box or a chair the planning grid does not hold -- is ON with
# --nav2 by default since 2026-11-11 (launch obstacle_cloud:=auto); with it on
# the launch also serves the planning grid with unknown turned occupied.
# --no-obstacle-cloud (launch obstacle_cloud:=false) turns both off: the
# planner then sees only the grid, as before. Its CPU on the device is still
# unmeasured (nav_stack/README.md, "The obstacle cloud" -- check that list).
# --obstacle-cloud (obstacle_cloud:=true) is kept for scripts that pass it; it
# still needs --nav2. --lidar-z (launch lidar_z:=) replaces the 0.25 m
# placeholder for the lidar's height above base_link; it moves the transform
# AMCL localises through as well as the obstacle band, so it is valid without
# --nav2. --lidar-x / --lidar-y (lidar_x:= / lidar_y:=) replace the measured
# forward / left offset (0.234 / 0.015 m, guide 15 §4.2) -- only with a new
# measurement, after the backpack mount has moved. --odom-distance-scale
# (odom_distance_scale:=) replaces the measured 1.10 by which odom_tf scales
# the foot odometry's distances, 0.8 to 1.25 (guide 15 §4.3); 1.0 is the raw
# odometry.
#
# Two maps: the first localises (AMCL, /map); --planning-map is the PLANNING
# GRID the planner plans on (/planning_map), made by tools/map_prep/planning_grid.py
# in the root repo. --nav2 refuses to start without it -- the localisation map
# is never planned on (nav_stack/README.md, "Running it").
#
# RUN ON THE DEVICE. Each process gets its own process group (job control,
# `set -m`, below) and that group's id is written to ~/nav_logs/pids, so
# scripts/nav_down.sh can stop exactly what this started -- with SIGINT, which
# they no longer ignore. Logs: ~/nav_logs/{driver,nav}.log.
#
# Starting this moves nothing. Velocity reaches the robot only through the
# bridge, and only once NAV_ENABLED=true and a goal is sent from the console.
set -o pipefail

USAGE="usage: nav_up.sh [--nav2 --planning-map <planning.yaml> [--no-obstacle-cloud]] [--lidar-x <m>] [--lidar-y <m>] [--lidar-z <m>] [--odom-distance-scale <s>] [--dry-run] <map.yaml>"
NAV2=false
MAP_YAML=""
PLANNING_YAML=""
OBSTACLE_CLOUD=""     # empty: the launch's default (auto: on with --nav2)
LIDAR_X=""
LIDAR_Y=""
LIDAR_Z=""
ODOM_SCALE=""
# The range odom_tf accepts (odom_tf.DISTANCE_SCALE_MIN / _MAX; nav_service.sh
# checks the same, tests/test_odom_tf.py keeps the three equal).
ODOM_SCALE_MIN=0.8
ODOM_SCALE_MAX=1.25
DRY_RUN=false
while [ $# -gt 0 ]; do
    case "$1" in
        --nav2) NAV2=true ;;
        --planning-map)
            if [ $# -lt 2 ]; then echo "$USAGE   (--planning-map needs a path)" >&2; exit 2; fi
            PLANNING_YAML="$2"; shift ;;
        --obstacle-cloud|--no-obstacle-cloud)
            want=true; [ "$1" = --no-obstacle-cloud ] && want=false
            if [ -n "$OBSTACLE_CLOUD" ] && [ "$OBSTACLE_CLOUD" != "$want" ]; then
                echo "$USAGE   (--obstacle-cloud and --no-obstacle-cloud together)" >&2; exit 2
            fi
            OBSTACLE_CLOUD="$want" ;;
        --lidar-x|--lidar-y)
            # A plain decimal in metres; nav.launch.py hands it to the static transform.
            if [ $# -lt 2 ] || ! [[ "$2" =~ ^-?[0-9]*\.?[0-9]+$ ]]; then
                echo "$USAGE   ($1 needs an offset in metres, e.g. 0.234)" >&2; exit 2
            fi
            if [ "$1" = --lidar-x ]; then LIDAR_X="$2"; else LIDAR_Y="$2"; fi
            shift ;;
        --lidar-z)
            # A plain decimal in metres; nav.launch.py casts it to a float.
            if [ $# -lt 2 ] || ! [[ "$2" =~ ^-?[0-9]*\.?[0-9]+$ ]]; then
                echo "$USAGE   (--lidar-z needs a height in metres, e.g. 0.31)" >&2; exit 2
            fi
            LIDAR_Z="$2"; shift ;;
        --odom-distance-scale)
            # A plain decimal within odom_tf's range; nav.launch.py hands it to odom_tf.
            if [ $# -lt 2 ] || ! [[ "$2" =~ ^[0-9]*\.?[0-9]+$ ]] \
                || ! awk -v s="$2" -v lo="$ODOM_SCALE_MIN" -v hi="$ODOM_SCALE_MAX" \
                         'BEGIN { exit !(s + 0 >= lo + 0 && s + 0 <= hi + 0) }'; then
                echo "$USAGE   (--odom-distance-scale needs a number from $ODOM_SCALE_MIN to $ODOM_SCALE_MAX, e.g. 1.10)" >&2; exit 2
            fi
            ODOM_SCALE="$2"; shift ;;
        --dry-run) DRY_RUN=true ;;
        -*) echo "$USAGE   (unknown option '$1')" >&2; exit 2 ;;
        *)
            if [ -n "$MAP_YAML" ]; then echo "$USAGE   (one map.yaml only)" >&2; exit 2; fi
            MAP_YAML="$1" ;;
    esac
    shift
done
# Nothing reads the obstacle cloud without Nav2's costmaps.
if [ "$OBSTACLE_CLOUD" = true ] && [ "$NAV2" != true ]; then
    echo "nav_up: --obstacle-cloud needs --nav2: only Nav2's costmaps read it." >&2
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
[ -n "$OBSTACLE_CLOUD" ] && LAUNCH_ARGS+=(obstacle_cloud:="$OBSTACLE_CLOUD")
# What the launch will do with it, for the summary line (launch_checks.obstacle_cloud_enabled).
OC_EFFECTIVE="${OBSTACLE_CLOUD:-$NAV2}"
[ -n "$LIDAR_X" ] && LAUNCH_ARGS+=(lidar_x:="$LIDAR_X")
[ -n "$LIDAR_Y" ] && LAUNCH_ARGS+=(lidar_y:="$LIDAR_Y")
[ -n "$LIDAR_Z" ] && LAUNCH_ARGS+=(lidar_z:="$LIDAR_Z")
[ -n "$ODOM_SCALE" ] && LAUNCH_ARGS+=(odom_distance_scale:="$ODOM_SCALE")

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

# Job control ON for the two background starts, as in nav_service.sh:
#  * without it bash starts every `&` job with SIGINT IGNORED (POSIX: job
#    control off), Python keeps it ignored, and `ros2 run` then sits through
#    nav_down.sh's SIGINT -- measured in an ubuntu:22.04 container,
#    2026-11-11: SigIgn 0x6 without -m, 0x0 with it;
#  * with it each job is a process group of its own whose id is $!, which is
#    what ~/nav_logs/pids must hold: nav_down.sh signals each recorded group
#    as a whole.
# No `setsid` any more (until 2026-11-11 each start was `setsid ... &`): under
# job control the job already leads its own group, so setsid would FORK to
# make its session, and the group would no longer be $! -- nav_down.sh would
# then find nothing to signal under the recorded id. The jobs still outlive
# this script and an ssh logout: they are background groups of a script that
# has exited, not jobs of the login shell, and their stdio is redirected.
set -m
# xfer_format 0 = PointCloud2, which cloud_to_scan reads. FAST-LIO2 surveying
# needs 1 (CustomMsg) instead -- never run both at once.
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
    -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
    -p output_data_type:=0 -p frame_id:=livox_frame -p user_config_path:="$CFG" \
    -p cmdline_input_bd_code:=livox0000000001 >"$LOGS/driver.log" 2>&1 </dev/null &
echo $! >"$PIDS"
sleep 6

ros2 launch nav_stack nav.launch.py "${LAUNCH_ARGS[@]}" \
    >"$LOGS/nav.log" 2>&1 </dev/null &
echo $! >>"$PIDS"
sleep 12

if grep -q "Managed nodes are active" "$LOGS/nav.log"; then
    echo "nav_up: driver and stack up (nav2=$NAV2, map $MAP_YAML${PLANNING_YAML:+, planning map $PLANNING_YAML}, obstacle cloud $OC_EFFECTIVE${LIDAR_X:+, lidar_x $LIDAR_X}${LIDAR_Y:+, lidar_y $LIDAR_Y}${LIDAR_Z:+, lidar_z $LIDAR_Z}${ODOM_SCALE:+, odom distance x$ODOM_SCALE})."
    echo "        AMCL waits for an initial pose:"
    echo "        set it from the console (LiveOps > Set position)."
else
    echo "nav_up: the stack did not report active within 12 s -- read $LOGS/nav.log" >&2
    exit 1
fi
