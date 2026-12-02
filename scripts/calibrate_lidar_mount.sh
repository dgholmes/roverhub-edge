#!/usr/bin/env bash
# Measure where the lidar sits on the robot, in one command (guide 16).
# RUN ON THE JETSON, with the lidar powered and the robot on and reachable.
#
#   scripts/calibrate_lidar_mount.sh                    # record a guided drive, then fit
#   scripts/calibrate_lidar_mount.sh --drive-s 90       # a shorter drive (default 120 s; Enter ends it early)
#   scripts/calibrate_lidar_mount.sh --with-lidar       # also keep the raw point cloud in the bag (big)
#   scripts/calibrate_lidar_mount.sh --fit ~/bags/calib_20261120_101500   # fit a bag again, record nothing
#
# What it does:
#  1. Refuses while anything else is using the lidar -- roverhub-nav.service,
#     a hand-started nav stack, a survey -- and says what to stop.
#  2. Starts the lidar driver (CustomMsg) the way scripts/survey/start.sh does,
#     checks the robot's foot odometry (/foot_odom/data) is visible, asks for
#     the robot to stand still, then starts a bag and FAST-LIO2.
#  3. Holds the robot still (--still-s, default 10 s: FAST-LIO2 fixes gravity
#     in its first seconds, and the fit reads the standing tilt here), then
#     prints what to drive: about 60 s of on-the-spot turns both ways and a
#     few short straight walks. The OPERATOR drives, with the remote or the
#     console. This script commands nothing on the robot.
#  4. Asks for the robot to stand still again (5 s), stops the bag with SIGINT
#     (a clean mcap footer), then FAST-LIO2, then the driver.
#  5. Runs nav_stack/localiser/fit_lidar_offset.py on the bag: prints
#     NAV_LIDAR_X= / NAV_LIDAR_Y= ready to paste into nav.env with the
#     residual and the number of turning windows, the lidar's pitch and roll
#     beside the levelling nav2_quad.yaml is configured with, and PASS or FAIL
#     (FAIL: residual over 0.05 m or fewer than 20 turning windows).
#
# Exit status: 0 PASS; 1 FAIL, or the lidar is in use; 2 a bad argument;
# 3 something is not installed or did not start; 130 interrupted (the bag so
# far is kept, and the last line says how to fit it).
#
# Bag: ~/bags/calib_<stamp>. Logs and the fit's output: ~/calib_logs/<stamp>/.
# FAST-LIO2 saves no map here (nothing calls /map_save); its map is not wanted.
#
# Processes: each of the three starts is a process group of its own (job
# control on for the start only, as nav_up.sh does: without it bash starts a
# background job with SIGINT ignored and the bag could not be stopped
# cleanly), and only those groups are signalled. The last sweep is
# `pkill -9 -x` by the kernel's names, livox_ros_drive (truncated to 15
# characters) and fastlio_mapping -- safe because step 1 refused if either
# was running before. Never `pkill -f`: over ssh the pattern is on ssh's own
# command line and the kill takes the session with it.
set -o pipefail

USAGE="usage: calibrate_lidar_mount.sh [--still-s <s>] [--drive-s <s>] [--window <s>] [--with-lidar] [--config <nav2_quad.yaml>]
       calibrate_lidar_mount.sh --fit <bag dir> [--window <s>] [--config <nav2_quad.yaml>]"

EDGE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FIT="$EDGE/nav_stack/localiser/fit_lidar_offset.py"
CONFIG="$EDGE/nav_stack/config/nav2_quad.yaml"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
LIVOX_SETUP="$HOME/livox_ws/install/setup.bash"
FASTLIO_CFG="$HOME/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml"
NAV_UNIT="roverhub-nav.service"
CLOCK_WAIT_S="${CALIB_CLOCK_WAIT_S:-120}"

STILL_S=10
DRIVE_S=120
END_STILL_S=5
WINDOW=3.0
WITH_LIDAR=false
FIT_ONLY=""

usage_error() { echo "$USAGE" >&2; echo "   ($1)" >&2; exit 2; }

while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help) echo "$USAGE"; echo "Guide: roverhub-edge/docs/guides/16-lidar-mount-calibration.md"; exit 0 ;;
        --still-s)
            [ $# -ge 2 ] && [[ "$2" =~ ^[0-9]+$ ]] && [ "$2" -ge 5 ] \
                || usage_error "--still-s needs whole seconds, at least 5"
            STILL_S="$2"; shift ;;
        --drive-s)
            [ $# -ge 2 ] && [[ "$2" =~ ^[0-9]+$ ]] && [ "$2" -ge 30 ] \
                || usage_error "--drive-s needs whole seconds, at least 30"
            DRIVE_S="$2"; shift ;;
        --window)
            [ $# -ge 2 ] && [[ "$2" =~ ^[0-9]*\.?[0-9]+$ ]] \
                || usage_error "--window needs seconds, e.g. 3.0"
            WINDOW="$2"; shift ;;
        --config)
            [ $# -ge 2 ] || usage_error "--config needs a path"
            CONFIG="$2"; shift ;;
        --with-lidar) WITH_LIDAR=true ;;
        --fit)
            [ $# -ge 2 ] && [ -n "$2" ] || usage_error "--fit needs a bag directory"
            FIT_ONLY="$2"; shift ;;
        *) usage_error "unknown argument '$1'" ;;
    esac
    shift
done

say() { echo "calibrate: $*"; }
refuse() { echo "calibrate: $1" >&2; exit "${2:-1}"; }

# ---- the fit ----------------------------------------------------------------------
source_ros() {
    [ -f "$ROS_SETUP" ] || refuse "no ROS 2 at $ROS_SETUP -- run this on the Jetson (guide 10)" 3
    # setup.bash reads unset variables; this script does not run under set -u.
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
}

run_fit() {   # run_fit <bag> <output file>
    local bag="$1" out="$2" status
    [ -f "$FIT" ] || refuse "no fit script at $FIT" 3
    echo
    say "fitting $bag (window $WINDOW s, levelling from $CONFIG)"
    python3 "$FIT" "$bag" "$WINDOW" --config "$CONFIG" 2>&1 | tee "$out"
    status=${PIPESTATUS[0]}
    echo
    if [ "$status" = 0 ]; then
        cat <<EOF
calibrate: PASS. Next (guide 16 §4):
  1. Put the two NAV_LIDAR_ lines above into ~/.config/roverhub/nav.env (replace the old ones).
  2. If the TILT block says LEVELLING MUST CHANGE, set floor_slope_x / floor_slope_y under
     cloud_to_scan in nav_stack/config/nav2_quad.yaml as it prints -- in the repo, then deploy
     (guide 16 §4.2). No rebuild: the nav workspace links to the repo.
  3. $EDGE/scripts/nav_service.sh --dry-run    # check what the service will start
  4. With the robot lying down, restart the nav stack AND the bridge together:
       sudo systemctl start $NAV_UNIT
       sudo systemctl restart roverhub-bridge
  5. $EDGE/scripts/nav_check.sh                # TF base_link -> livox_level shows the new x y
The fit's output is saved in $out.
EOF
    else
        echo "calibrate: FAIL -- change nothing. The reasons are above; guide 16 §5 says what to do about each."
        echo "           The fit's output is saved in $out."
    fi
    return "$status"
}

if [ -n "$FIT_ONLY" ]; then
    [ -d "$FIT_ONLY" ] || refuse "no bag directory at '$FIT_ONLY'" 2
    source_ros
    mkdir -p "$HOME/calib_logs"
    run_fit "$FIT_ONLY" "$HOME/calib_logs/fit_$(basename "$FIT_ONLY")_$(date +%Y%m%d_%H%M%S).txt"
    exit $?
fi

# ---- 1. is anything else using the lidar? ------------------------------------------
in_use=false
if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet "$NAV_UNIT" 2>/dev/null; then
    cat >&2 <<EOF
calibrate: REFUSING: $NAV_UNIT is running and holds the lidar. Stop it first:
             sudo systemctl stop $NAV_UNIT
           and start it again after this (guide 16 §4 says when):
             sudo systemctl start $NAV_UNIT
EOF
    in_use=true
fi
if pgrep -x livox_ros_drive >/dev/null 2>&1; then
    cat >&2 <<EOF
calibrate: REFUSING: a lidar driver is already running, and two fight over the lidar.
           Nav stack started by hand:  ~/roverhub/roverhub-edge/scripts/nav_down.sh
           A survey (scripts/survey):  /tmp/survey/stop.sh   (it saves the survey's map first)
EOF
    in_use=true
fi
if pgrep -x fastlio_mapping >/dev/null 2>&1; then
    cat >&2 <<EOF
calibrate: REFUSING: FAST-LIO2 is already running -- a survey? Stop it with
           /tmp/survey/stop.sh, which saves its map first (Ctrl+C in FAST-LIO2 saves nothing, guide 12 §5).
EOF
    in_use=true
fi
if pgrep -x amcl >/dev/null 2>&1; then
    echo "calibrate: REFUSING: the nav stack (AMCL) is running. Started by hand: ~/roverhub/roverhub-edge/scripts/nav_down.sh" >&2
    in_use=true
fi
if pgrep -f '[r]os2 bag record' >/dev/null 2>&1; then
    echo "calibrate: REFUSING: a bag is already recording (a survey? /tmp/survey/stop.sh stops one)." >&2
    in_use=true
fi
[ "$in_use" = true ] && exit 1

# ---- 2. the clock, the install ---------------------------------------------------------
# A driver started before NTP sets the clock floods (nav_service.sh header), and
# a clock jump mid-recording ruins the bag's times. An offline site never syncs:
# then start anyway, and the fit's residual is the judge.
if command -v timedatectl >/dev/null 2>&1; then
    waited=0
    while [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" != yes ]; do
        if [ "$waited" -ge "$CLOCK_WAIT_S" ]; then
            say "the clock is still not synchronised after ${CLOCK_WAIT_S} s; starting anyway"
            break
        fi
        [ "$waited" = 0 ] && say "waiting up to ${CLOCK_WAIT_S} s for the clock to synchronise (NTP)"
        sleep 5; waited=$((waited + 5))
    done
fi

source_ros
[ -f "$LIVOX_SETUP" ] || refuse "no Livox workspace at $LIVOX_SETUP (guide 11)" 3
# shellcheck disable=SC1090
source "$LIVOX_SETUP"
[ -f "$FASTLIO_CFG" ] || refuse "no FAST-LIO2 config at $FASTLIO_CFG (guide 12)" 3
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# As scripts/survey/env.sh: default discovery reaches both the lidar's topics and the robot's.
unset CYCLONEDDS_URI

STAMP="$(date +%Y%m%d_%H%M%S)"
BAG="$HOME/bags/calib_$STAMP"
LOGS="$HOME/calib_logs/$STAMP"
mkdir -p "$HOME/bags" "$LOGS"

# ---- starting and stopping ------------------------------------------------------------
DRIVER_PG="" BAG_PG="" FASTLIO_PG=""

start_group() {   # start_group <log> <command...>; prints nothing, sets STARTED_PG
    local log="$1"; shift
    set -m
    "$@" >"$log" 2>&1 </dev/null &
    STARTED_PG=$!
    set +m
}

group_alive() { [ -n "$1" ] && kill -0 -- "-$1" 2>/dev/null; }

stop_group() {    # stop_group <pgid> <name> <seconds to wait>
    local pg="$1" name="$2" limit="$3" i
    group_alive "$pg" || return 0
    kill -INT -- "-$pg" 2>/dev/null
    for ((i = 0; i < limit; i++)); do
        group_alive "$pg" || return 0
        sleep 1
    done
    say "$name did not stop on SIGINT within ${limit} s; killing it"
    kill -9 -- "-$pg" 2>/dev/null
}

STOPPED=false
stop_all() {
    [ "$STOPPED" = true ] && return 0
    STOPPED=true
    # The bag first, and give it time: SIGINT is what writes a valid mcap footer.
    stop_group "$BAG_PG" "the bag" 15
    stop_group "$FASTLIO_PG" "FAST-LIO2" 10
    stop_group "$DRIVER_PG" "the lidar driver" 10
    pkill -9 -x fastlio_mapping 2>/dev/null
    pkill -9 -x livox_ros_drive 2>/dev/null
    sleep 1
    if pgrep -x 'fastlio_mapping|livox_ros_drive' >/dev/null 2>&1; then
        echo "calibrate: still running after SIGKILL: $(pgrep -a -x 'fastlio_mapping|livox_ros_drive' | tr '\n' ' ')" >&2
    else
        say "stopped the bag, FAST-LIO2 and the lidar driver (0 left)"
    fi
}

on_signal() {
    trap - INT TERM HUP
    echo
    say "interrupted -- stopping everything cleanly"
    stop_all
    if [ -n "$BAG_PG" ] && [ -d "$BAG" ]; then
        say "the bag so far is $BAG; to fit it anyway:"
        echo "    $EDGE/scripts/calibrate_lidar_mount.sh --fit $BAG"
    fi
    exit 130
}
trap on_signal INT TERM HUP
trap stop_all EXIT

topic_seen() { timeout 5 ros2 topic list 2>/dev/null | grep -qx "$1"; }
topic_rate() { timeout "${2:-6}" ros2 topic hz "$1" 2>/dev/null | grep -m1 -oE "average rate: [0-9.]+" | awk '{print $3}'; }

wait_s() {        # wait_s <seconds> <label>: a countdown; Enter ends it early when ENTER_ENDS=1
    local left="$1" label="$2" step
    while [ "$left" -gt 0 ]; do
        printf '\r  %s: %3d s left ' "$label" "$left"
        step=$(( left < 5 ? left : 5 ))
        if [ "${ENTER_ENDS:-0}" = 1 ] && [ -t 0 ]; then
            if read -r -t "$step"; then printf '\n'; return 0; fi
        else
            sleep "$step"
        fi
        left=$((left - step))
        for pg in "$BAG_PG" "$FASTLIO_PG" "$DRIVER_PG"; do
            if [ -n "$pg" ] && ! group_alive "$pg"; then
                printf '\n'
                refuse "a process died during the recording -- read $LOGS/*.log" 3
            fi
        done
    done
    printf '\r  %s: done.            \n' "$label"
}

# ---- 3. the driver, and is the robot there? ---------------------------------------------
say "starting the lidar driver (logs in $LOGS)"
start_group "$LOGS/driver.log" ros2 launch livox_ros_driver2 msg_MID360s_launch.py
DRIVER_PG=$STARTED_PG
for _ in $(seq 1 20); do topic_seen /livox/imu && break; sleep 1; done
topic_seen /livox/lidar || refuse "no /livox/lidar after 20 s: is the lidar powered and cabled? (guide 13 §2; $LOGS/driver.log)" 3
rate="$(topic_rate /livox/imu)"
[ -n "$rate" ] || refuse "/livox/imu is listed but publishes nothing ($LOGS/driver.log)" 3
say "lidar up: /livox/imu at ${rate} Hz"

rate="$(topic_rate /foot_odom/data 8)"
if [ -z "$rate" ]; then
    refuse "the robot's foot odometry (/foot_odom/data) is not reaching this host. Is the robot on, and its wired link up (guide 01)? The fit cannot work without it." 3
fi
say "robot up: /foot_odom/data at ${rate} Hz"

# ---- 4. stand still, record, FAST-LIO2 ----------------------------------------------------
cat <<EOF

================================================================================
 STAND THE ROBOT UP on a LEVEL floor, and let it stand STILL.
 (Console: LiveOps > Stand, or the remote.) Nobody touches it until told.
================================================================================
EOF
if [ -t 0 ]; then
    read -r -p "Press Enter when the robot is standing still... " _
else
    say "no terminal to answer from: starting in 10 s"; sleep 10
fi

TOPICS=(/Odometry /foot_odom/data /livox/imu)
[ "$WITH_LIDAR" = true ] && TOPICS+=(/livox/lidar)
start_group "$LOGS/bag.log" ros2 bag record -s mcap "${TOPICS[@]}" -o "$BAG"
BAG_PG=$STARTED_PG
sleep 2
group_alive "$BAG_PG" || refuse "the bag did not start ($LOGS/bag.log)" 3

start_group "$LOGS/fastlio.log" ros2 run fast_lio fastlio_mapping --ros-args \
    --params-file "$FASTLIO_CFG" -p map_file_path:="$LOGS/unused_map.pcd"
FASTLIO_PG=$STARTED_PG
rate=""
for _ in 1 2 3; do
    rate="$(topic_rate /Odometry)"
    [ -n "$rate" ] && break
done
[ -n "$rate" ] || refuse "FAST-LIO2 publishes no /Odometry ($LOGS/fastlio.log)" 3
say "FAST-LIO2 up: /Odometry at ${rate} Hz. Recording to $BAG"

echo
echo " KEEP STILL: FAST-LIO2 is settling, and the standing tilt is measured now."
wait_s "$STILL_S" "keep still"

cat <<EOF

================================================================================
 DRIVE NOW, with the remote or the console. Slow and steady, never a fast spin.
   1. Turn ON THE SPOT left about a quarter turn, pause 2 s, then right the same.
   2. Then half turns and whole turns, ALWAYS ALTERNATING left and right
      (so a tether never winds up) -- about 60 s of turning in all.
   3. A few short straight walks: 1 m forward, stop, 1 m back. Two or three.
      (In a tight or tethered space skip these: the offset comes from the turns.)
   4. Then STOP and let it stand. Press Enter when done, or wait for the timer.
================================================================================
EOF
ENTER_ENDS=1 wait_s "$DRIVE_S" "driving"

echo
echo " STOP and STAND STILL: the closing still stretch is measured now."
wait_s "$END_STILL_S" "keep still"

# ---- 5. stop, then fit ------------------------------------------------------------------------
stop_all
trap - INT TERM HUP EXIT
echo
timeout 30 ros2 bag info "$BAG" 2>&1 | grep -E "Duration|Messages|Topic:" | head -8
run_fit "$BAG" "$LOGS/fit.txt"
exit $?
