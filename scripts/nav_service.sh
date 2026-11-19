#!/usr/bin/env bash
# The nav stack in the foreground, for systemd (deploy/roverhub-nav.service,
# guide 15 §4.1). The same two processes scripts/nav_up.sh starts -- the
# Mid-360S driver, then `ros2 launch nav_stack nav.launch.py` -- with the maps
# read from an environment file instead of the command line.
#
#   scripts/nav_service.sh              # what the unit runs; stays in the foreground
#   scripts/nav_service.sh --dry-run    # read the env file, print both command lines, start nothing
#
# Why not run nav_up.sh from the unit: nav_up.sh detaches both processes
# (setsid ... &) and exits, so systemd would supervise a shell that is already
# gone. This stays in the foreground until either process exits, then exits
# itself, so Restart=always brings the whole stack back.
#
# The env file (default ~/.config/roverhub/nav.env, example in
# deploy/nav.env.example) is read HERE, not by systemd's EnvironmentFile=, so
# `--dry-run` by hand reads it exactly the way the service does. A key it does
# not know is refused: a typo must not silently change what the robot plans on.
#
# The clock. A Jetson without a working RTC battery boots at a wrong date and
# is set by NTP a minute or so later. The Mid-360S driver started before that
# jump batches packets by the old time: on 2026-11-12 it published ~1,870
# messages a second instead of 10, AMCL dropped every scan, and the robot
# could not be placed (docs/research-notes/_inbox/2026-11-12-lidar-flood-*.log).
# So nothing starts until timedatectl reports the clock synchronised, for up
# to NAV_CLOCK_WAIT_S (default 120); after that it starts anyway, because an
# offline site never syncs. And while the stack runs, a watcher compares the
# wall clock with the time since boot: if the clock is set by more than
# CLOCK_JUMP_S, the whole stack is stopped and the script exits 1, so
# Restart=always brings it back on the corrected time.
#
# Lending the lidar to a survey (2026-11-16). A survey from the console
# (robot_bridge/survey_controller.py) needs the lidar for its own driver and
# FAST-LIO2, and neither the bridge nor the operator has sudo to stop this
# unit. So while the pause file exists (NAV_PAUSE_FILE, default
# ~/.local/state/roverhub/nav.pause; the bridge creates and removes it), this
# script stops the driver and the stack and waits -- the unit stays active --
# and once the file is gone and no survey driver or FAST-LIO2 is left, it
# starts both again. A pause file written before this boot (its boot_id is not
# this boot's) is ignored: a reboot mid-survey must not keep nav off. A pause
# file present when the unit starts means a survey holds the lidar, so the
# "already running" refusal below does not apply then.
#
# Exit status: 78 (EX_CONFIG) for a problem only an edit can fix -- no env
# file, a missing map, a bad value, ROS 2 or a workspace not installed. The
# unit's RestartPreventExitStatus=78 stops it retrying every 10 s on those.
# 1 when a hand-started stack is already running, or a process died.
#
# Starting this moves nothing. It sends no goal and no pose, and Nav2 without a
# goal publishes no velocity. Velocity reaches the robot only through the
# bridge, and only once NAV_ENABLED=true and a goal is sent from the console.
# AMCL comes up waiting for an initial pose (LiveOps > Set position).
#
# Stopping: systemd sends SIGINT to every process in the unit (KillSignal,
# KillMode=control-group). A SIGINT to this script alone -- the no-sudo restart,
# `kill -INT <MainPID>` -- is forwarded to both children, which shut down in
# order; the script then exits 0 and Restart=always starts it again.
#
# For tests: NAV_SERVICE_LIB=1 source scripts/nav_service.sh  loads the
# functions and returns without doing anything.
set -o pipefail

NAV_ENV_FILE="${NAV_ENV_FILE:-$HOME/.config/roverhub/nav.env}"
LOGS="$HOME/nav_logs"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
LIVOX_SETUP="$HOME/livox_ws/install/setup.bash"
NAV_WS_SETUP="$HOME/roverhub/nav_ws/install/setup.bash"
DDS_XML="$HOME/.config/roverhub/cyclonedds.xml"
CFG="$HOME/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json"

# Every key the env file may set. deploy/nav.env.example names exactly these
# (tests/test_nav_service.py).
ALLOWED_KEYS=(NAV_MAP_YAML NAV_NAV2 NAV_PLANNING_YAML NAV_OBSTACLE_CLOUD
              NAV_LIDAR_X NAV_LIDAR_Y NAV_LIDAR_Z NAV_ODOM_DISTANCE_SCALE
              NAV_CONTROLLER NAV_REVERSE
              NAV_DRIVER_SETTLE_S NAV_CLOCK_WAIT_S ROS_DOMAIN_ID)

# The range odom_tf accepts for its distance scale (odom_tf.DISTANCE_SCALE_MIN
# / _MAX; tests/test_odom_tf.py keeps the three equal).
ODOM_SCALE_MIN=0.8
ODOM_SCALE_MAX=1.25

EX_CONFIG=78
# A clock set by more than this, while the stack runs, restarts it.
CLOCK_JUMP_S=10

# The lidar hand-over (header: "Lending the lidar to a survey"). Read from the
# process environment, not the env file: the bridge must agree on the path.
NAV_PAUSE_FILE="${NAV_PAUSE_FILE:-$HOME/.local/state/roverhub/nav.pause}"
BOOT_ID_FILE="${BOOT_ID_FILE:-/proc/sys/kernel/random/boot_id}"
PAUSE_POLL_S="${PAUSE_POLL_S:-1}"

say() { echo "nav_service: $*"; }
refuse() { echo "nav_service: $*" >&2; exit "$EX_CONFIG"; }

# exit 0 if $1 is a plain decimal within ODOM_SCALE_MIN..ODOM_SCALE_MAX.
scale_ok() {
    [[ "$1" =~ ^[0-9]*\.?[0-9]+$ ]] \
        && awk -v s="$1" -v lo="$ODOM_SCALE_MIN" -v hi="$ODOM_SCALE_MAX" \
               'BEGIN { exit !(s + 0 >= lo + 0 && s + 0 <= hi + 0) }'
}

# KEY=value lines -> variables. Comments and blank lines skipped; one pair of
# surrounding quotes and a trailing CR (a file saved on Windows) stripped; a
# leading ~/ expanded. Nothing is evaluated: a value is never run as shell.
load_env_file() {
    local file="$1" line key value n=0
    [ -f "$file" ] || refuse "no env file at $file -- copy deploy/nav.env.example there and set the maps (guide 15 §4.1)"
    while IFS= read -r line || [ -n "$line" ]; do
        n=$((n + 1))
        line="${line%$'\r'}"
        case "$line" in ''|'#'*) continue ;; esac
        if ! [[ "$line" =~ ^[[:space:]]*([A-Za-z_][A-Za-z0-9_]*)=(.*)$ ]]; then
            refuse "$file line $n is not KEY=value: '$line'"
        fi
        key="${BASH_REMATCH[1]}"
        value="${BASH_REMATCH[2]}"
        if [[ "$value" =~ ^\"(.*)\"$ ]] || [[ "$value" =~ ^\'(.*)\'$ ]]; then
            value="${BASH_REMATCH[1]}"
        fi
        case "$value" in "~/"*) value="$HOME/${value#\~/}" ;; esac
        case " ${ALLOWED_KEYS[*]} " in
            *" $key "*) ;;
            *) refuse "$file line $n: unknown key '$key' (known: ${ALLOWED_KEYS[*]})" ;;
        esac
        printf -v "$key" '%s' "$value"
        export "${key?}"
    done <"$file"
}

# Fills LAUNCH_ARGS and DRIVER_ARGS from the NAV_* variables, refusing what
# nav_up.sh refuses. tests/test_nav_service.py checks the launch line matches
# nav_up.sh --dry-run's for the same choices, and the driver parameters match
# nav_up.sh's, so the service and a hand start cannot drift apart.
build_commands() {
    local nav2 oc
    [ -n "${NAV_MAP_YAML:-}" ] || refuse "NAV_MAP_YAML is not set in $NAV_ENV_FILE"
    [ -f "$NAV_MAP_YAML" ] || refuse "no map at NAV_MAP_YAML='$NAV_MAP_YAML'"
    NAV_MAP_YAML="$(readlink -f "$NAV_MAP_YAML")"

    nav2="$(printf '%s' "${NAV_NAV2:-true}" | tr '[:upper:]' '[:lower:]')"
    case "$nav2" in
        true|1|yes) nav2=true ;;
        false|0|no) nav2=false ;;
        *) refuse "NAV_NAV2 must be true or false, not '$NAV_NAV2'" ;;
    esac

    LAUNCH_ARGS=(map:="$NAV_MAP_YAML" nav2:="$nav2")
    if [ "$nav2" = true ]; then
        # The planner plans ONLY on the planning grid, never on the
        # localisation map (nav_up.sh, nav_stack/README.md "Running it").
        if [ -z "${NAV_PLANNING_YAML:-}" ] || [ ! -f "$NAV_PLANNING_YAML" ]; then
            refuse "NAV_NAV2=true needs NAV_PLANNING_YAML, a planning grid (no file at '${NAV_PLANNING_YAML:-}'). For localisation only set NAV_NAV2=false."
        fi
        NAV_PLANNING_YAML="$(readlink -f "$NAV_PLANNING_YAML")"
        LAUNCH_ARGS+=(planning_map:="$NAV_PLANNING_YAML")
    elif [ -n "${NAV_PLANNING_YAML:-}" ]; then
        say "NAV_PLANNING_YAML ignored with NAV_NAV2=false (nothing plans)." >&2
    fi

    # Empty = leave the launch file's default, as nav_up.sh does for an absent flag.
    if [ -n "${NAV_OBSTACLE_CLOUD:-}" ]; then
        oc="$(printf '%s' "$NAV_OBSTACLE_CLOUD" | tr '[:upper:]' '[:lower:]')"
        case "$oc" in
            auto|true|false|1|0) ;;
            *) refuse "NAV_OBSTACLE_CLOUD must be auto, true or false, not '$NAV_OBSTACLE_CLOUD'" ;;
        esac
        if [ "$nav2" != true ] && { [ "$oc" = true ] || [ "$oc" = 1 ]; }; then
            refuse "NAV_OBSTACLE_CLOUD=true needs NAV_NAV2=true: only Nav2's costmaps read it."
        fi
        LAUNCH_ARGS+=(obstacle_cloud:="$oc")
    fi
    # The controller (nav.launch.py controller:=, 2026-11-19): mppi or rpp.
    # Empty = the launch file's default, mppi.
    if [ -n "${NAV_CONTROLLER:-}" ]; then
        ctrl="$(printf '%s' "$NAV_CONTROLLER" | tr '[:upper:]' '[:lower:]')"
        case "$ctrl" in
            mppi|rpp) ;;
            *) refuse "NAV_CONTROLLER must be mppi or rpp, not '$NAV_CONTROLLER'" ;;
        esac
        LAUNCH_ARGS+=(controller:="$ctrl")
    fi
    # Backing out of a spot it cannot turn in (nav.launch.py reverse:=,
    # config/reverse.yaml). Empty = the launch default, false: measure reverse
    # first (guide 15 §7.6).
    if [ -n "${NAV_REVERSE:-}" ]; then
        rev="$(printf '%s' "$NAV_REVERSE" | tr '[:upper:]' '[:lower:]')"
        case "$rev" in
            true|false|1|0) ;;
            *) refuse "NAV_REVERSE must be true or false, not '$NAV_REVERSE'" ;;
        esac
        LAUNCH_ARGS+=(reverse:="$rev")
    fi
    # base_link -> livox_level (nav.launch.py's lidar_x/_y/_z, guide 15 §4.2).
    # Empty = the launch file's default: x and y measured, z a placeholder.
    if [ -n "${NAV_LIDAR_X:-}" ]; then
        [[ "$NAV_LIDAR_X" =~ ^-?[0-9]*\.?[0-9]+$ ]] \
            || refuse "NAV_LIDAR_X must be an offset in metres, e.g. 0.234, not '$NAV_LIDAR_X'"
        LAUNCH_ARGS+=(lidar_x:="$NAV_LIDAR_X")
    fi
    if [ -n "${NAV_LIDAR_Y:-}" ]; then
        [[ "$NAV_LIDAR_Y" =~ ^-?[0-9]*\.?[0-9]+$ ]] \
            || refuse "NAV_LIDAR_Y must be an offset in metres, e.g. 0.015, not '$NAV_LIDAR_Y'"
        LAUNCH_ARGS+=(lidar_y:="$NAV_LIDAR_Y")
    fi
    if [ -n "${NAV_LIDAR_Z:-}" ]; then
        [[ "$NAV_LIDAR_Z" =~ ^-?[0-9]*\.?[0-9]+$ ]] \
            || refuse "NAV_LIDAR_Z must be a height in metres, e.g. 0.31, not '$NAV_LIDAR_Z'"
        LAUNCH_ARGS+=(lidar_z:="$NAV_LIDAR_Z")
    fi
    # Foot odometry's distance scale (nav.launch.py odom_distance_scale, guide
    # 15 §4.3). Empty = the launch file's measured default.
    if [ -n "${NAV_ODOM_DISTANCE_SCALE:-}" ]; then
        scale_ok "$NAV_ODOM_DISTANCE_SCALE"             || refuse "NAV_ODOM_DISTANCE_SCALE must be a number from $ODOM_SCALE_MIN to $ODOM_SCALE_MAX, e.g. 1.10, not '$NAV_ODOM_DISTANCE_SCALE'"
        LAUNCH_ARGS+=(odom_distance_scale:="$NAV_ODOM_DISTANCE_SCALE")
    fi

    SETTLE="${NAV_DRIVER_SETTLE_S:-6}"
    [[ "$SETTLE" =~ ^[0-9]+$ ]] || refuse "NAV_DRIVER_SETTLE_S must be whole seconds, not '$SETTLE'"
    CLOCK_WAIT="${NAV_CLOCK_WAIT_S:-120}"
    [[ "$CLOCK_WAIT" =~ ^[0-9]+$ ]] || refuse "NAV_CLOCK_WAIT_S must be whole seconds, not '$CLOCK_WAIT'"

    # xfer_format 0 = PointCloud2, which cloud_to_scan reads (nav_up.sh).
    DRIVER_ARGS=(livox_ros_driver2 livox_ros_driver2_node --ros-args
        -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0
        -p output_data_type:=0 -p frame_id:=livox_frame -p user_config_path:="$CFG"
        -p cmdline_input_bd_code:=livox0000000001)
}

# A stack started by hand with nav_up.sh. Run before this starts anything, so
# nothing of the unit's own can be found: systemd has already emptied its
# cgroup. Two drivers fight over the lidar's ports, two AMCLs over map -> odom.
# The kernel truncates the driver's name to 15 characters (guide 15 §8).
hand_started_stack() {
    pgrep -x livox_ros_drive >/dev/null 2>&1 || pgrep -x amcl >/dev/null 2>&1
}

# ---- lending the lidar to a survey (header) ------------------------------------

# exit 0 while a survey holds the lidar: the pause file exists and was written
# during this boot (a file without a boot_id line counts as this boot's).
pause_requested() {
    [ -f "$NAV_PAUSE_FILE" ] || return 1
    local written now
    written="$(sed -n 's/^boot_id=//p' "$NAV_PAUSE_FILE" 2>/dev/null | head -n 1 | tr -d '\r')"
    now="$(cat "$BOOT_ID_FILE" 2>/dev/null)"
    if [ -n "$written" ] && [ -n "$now" ] && [ "$written" != "$now" ]; then
        if [ "${PAUSE_STALE_SAID:-}" != "$written" ]; then
            say "ignoring $NAV_PAUSE_FILE: it was written before this boot (a survey a reboot ended)" >&2
            PAUSE_STALE_SAID="$written"
        fi
        return 1
    fi
    return 0
}

# exit 0 while a survey's driver or FAST-LIO2 still runs. Taking the lidar
# back before they are gone would put two drivers on its ports.
survey_holds_lidar() {
    pgrep -x livox_ros_drive >/dev/null 2>&1 || pgrep -x fastlio_mapping >/dev/null 2>&1
}

# Run in the background beside the children: exits 76 once a pause is asked for.
watch_pause() {
    while :; do
        sleep "$PAUSE_POLL_S"
        if pause_requested; then
            exit 76
        fi
    done
}

# Nothing of ours runs here. Wait, the unit staying active, until the pause
# file is gone and nothing else holds the lidar. Returns 1 if stopped meanwhile.
yield_lidar() {
    local waited=0
    say "a survey has the lidar ($NAV_PAUSE_FILE): the driver and the stack stay stopped until it is done"
    while pause_requested || survey_holds_lidar; do
        sleep "$PAUSE_POLL_S" &
        wait $! 2>/dev/null
        [ "$STOPPING" = true ] && return 1
        waited=$((waited + PAUSE_POLL_S))
        if ! pause_requested && [ $((waited % 30)) -eq 0 ]; then
            say "the pause file is gone but a lidar driver or FAST-LIO2 still runs; waiting for it to exit"
        fi
    done
    say "the survey is done: taking the lidar back"
    return 0
}

# ---- the clock (header: "The clock") -------------------------------------------

# Wall clock minus the time since boot, in whole seconds. It stays put while
# the clock only ticks, and moves by the size of the jump when the clock is
# set. ±1 s of rounding, well inside CLOCK_JUMP_S.
clock_offset() {
    awk -v now="$(date +%s)" '{ printf "%d\n", now - $1 }' /proc/uptime
}

clock_synced() {
    [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ]
}

# Up to $1 seconds for NTP. Returns either way: an offline site never syncs,
# and the watcher below covers a clock that is set after all.
wait_for_clock() {
    local limit="$1" waited=0
    clock_synced && return 0
    say "the clock is not synchronised yet; waiting up to ${limit} s before starting the lidar driver"
    while [ "$waited" -lt "$limit" ]; do
        sleep 2
        waited=$((waited + 2))
        if clock_synced; then
            say "clock synchronised after ${waited} s"
            return 0
        fi
    done
    echo "nav_service: the clock is still not synchronised after ${limit} s; starting anyway. If it is set later, the stack restarts itself." >&2
}

# Run in the background beside the children: exits 75 when the clock moves by
# more than CLOCK_JUMP_S against the time since boot.
watch_clock() {
    local base now moved
    base="$(clock_offset)"
    while :; do
        sleep 5
        now="$(clock_offset)"
        moved=$((now - base))
        if [ "${moved#-}" -gt "$CLOCK_JUMP_S" ]; then
            echo "nav_service: the system clock was set by ${moved} s while the stack ran" >&2
            exit 75
        fi
    done
}

# Children run under job control (set -m) so each is a process group of its
# own that the stop path can signal as a whole -- and because without it bash
# starts every `&` job with SIGINT IGNORED (POSIX, job control off), which
# Python inherits: `ros2 run` would then sit through a SIGINT. Measured in an
# ubuntu:22.04 container, 2026-11-11: SigIgn 0x6 without -m, 0x0 with it.
DRIVER_PID=""
STACK_PID=""
WATCH_PID=""
PAUSE_PID=""
STOPPING=false

on_stop() {
    STOPPING=true
    local p
    for p in $DRIVER_PID $STACK_PID; do
        kill -INT -- "-$p" 2>/dev/null
    done
    [ -n "$WATCH_PID" ] && kill -TERM -- "-$WATCH_PID" 2>/dev/null
    [ -n "$PAUSE_PID" ] && kill -TERM -- "-$PAUSE_PID" 2>/dev/null
}

# A survey asked for the lidar: SIGINT to the driver and the stack, as a stop
# does, the watchers down, and wait until both children are gone. The unit
# stays up; main() waits in yield_lidar and starts both again afterwards.
stop_for_survey() {
    local p
    for p in $DRIVER_PID $STACK_PID; do
        kill -INT -- "-$p" 2>/dev/null
    done
    for p in $WATCH_PID $PAUSE_PID; do
        kill -TERM -- "-$p" 2>/dev/null
    done
    while kill -0 "$DRIVER_PID" 2>/dev/null || kill -0 "$STACK_PID" 2>/dev/null; do
        wait
    done
    DRIVER_PID=""
    STACK_PID=""
    WATCH_PID=""
    PAUSE_PID=""
    say "driver and stack stopped; the lidar is free for the survey"
}

# Output goes to the journal (stdout) and to ~/nav_logs/{driver,nav}.log, the
# files nav_check.sh and guide 15 read. The previous run's log is kept as .1.
# tee ignores SIGINT/SIGTERM so it outlives the shutdown it is recording; it
# exits on EOF, or at systemd's final SIGKILL.
start_logged() {
    local log="$1"; shift
    [ -f "$LOGS/$log" ] && mv -f "$LOGS/$log" "$LOGS/$log.1"
    "$@" > >(trap '' INT TERM; exec tee "$LOGS/$log") 2>&1 </dev/null &
}

main() {
    local dry_run=false
    case "${1:-}" in
        --dry-run) dry_run=true ;;
        "") ;;
        *) echo "usage: nav_service.sh [--dry-run]" >&2; exit 2 ;;
    esac

    load_env_file "$NAV_ENV_FILE"
    build_commands

    if [ "$dry_run" = true ]; then
        say "env file $NAV_ENV_FILE"
        say "would run: ros2 run ${DRIVER_ARGS[*]}"
        say "then after ${SETTLE} s: ros2 launch nav_stack nav.launch.py ${LAUNCH_ARGS[*]}"
        say "first waiting up to ${CLOCK_WAIT} s for a synchronised clock; restarting if it is set by more than ${CLOCK_JUMP_S} s"
        say "lending the lidar to a survey while $NAV_PAUSE_FILE exists"
        exit 0
    fi

    if pause_requested; then
        say "a survey holds the lidar ($NAV_PAUSE_FILE); starting once it is done"
    elif hand_started_stack; then
        echo "nav_service: a lidar driver or AMCL is already running (started by hand with nav_up.sh?)." >&2
        echo "             Stop it with scripts/nav_down.sh; this unit retries every 10 s and then takes over." >&2
        exit 1
    fi

    local f
    for f in "$ROS_SETUP" "$LIVOX_SETUP" "$NAV_WS_SETUP"; do
        [ -f "$f" ] || refuse "no $f -- ROS 2, the Livox workspace and nav_ws must be built first (guide 15 §2)"
    done
    [ -f "$CFG" ] || refuse "no Mid-360S config at $CFG (guide 11)"

    # setup.bash reads unset variables, so no `set -u` in this script.
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    # shellcheck disable=SC1090
    source "$LIVOX_SETUP"
    # shellcheck disable=SC1090
    source "$NAV_WS_SETUP"
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    # The robot-link DDS config the bridge uses (start_bridge.sh), so the
    # bridge's nav relay child and this stack discover each other. From the
    # file, never a hardcoded interface name.
    if [ -f "$DDS_XML" ]; then
        export CYCLONEDDS_URI="file://$DDS_XML"
    fi

    wait_for_clock "$CLOCK_WAIT"

    mkdir -p "$LOGS"
    set -m
    trap on_stop INT TERM

    # run_stack returns only when a survey asked for the lidar; everything
    # else -- a stop, a dead child, a clock jump -- exits from inside it.
    local yielded=false
    while :; do
        if [ "$yielded" = true ] || pause_requested; then
            if ! yield_lidar; then
                wait 2>/dev/null
                say "stopped"
                exit 0
            fi
        fi
        run_stack
        yielded=true
    done
}

# The driver, then the stack, held until one of them exits, a stop, a clock
# jump, or a survey asking for the lidar (the one case that returns).
run_stack() {
    say "starting the lidar driver"
    start_logged driver.log ros2 run "${DRIVER_ARGS[@]}"
    DRIVER_PID=$!
    watch_pause &
    PAUSE_PID=$!

    # As nav_up.sh: give the driver a few seconds before the stack subscribes.
    # Backgrounded so a stop during the wait is handled at once.
    sleep "$SETTLE" &
    wait $! 2>/dev/null
    if [ "$STOPPING" = true ]; then
        wait
        exit 0
    fi
    if ! kill -0 "$PAUSE_PID" 2>/dev/null; then
        say "a survey asked for the lidar during start-up"
        stop_for_survey
        return 0
    fi
    if ! kill -0 "$DRIVER_PID" 2>/dev/null; then
        wait "$DRIVER_PID"
        echo "nav_service: the lidar driver exited during start-up (status $?) -- see ~/nav_logs/driver.log" >&2
        exit 1
    fi

    say "starting the stack: ros2 launch nav_stack nav.launch.py ${LAUNCH_ARGS[*]}"
    start_logged nav.log ros2 launch nav_stack nav.launch.py "${LAUNCH_ARGS[@]}"
    STACK_PID=$!
    watch_clock &
    WATCH_PID=$!
    say "up (driver $DRIVER_PID, stack $STACK_PID). AMCL waits for an initial pose: LiveOps > Set position."

    local rc
    while :; do
        wait -n
        rc=$?
        if [ "$STOPPING" = true ]; then
            # Both children have the SIGINT; wait for them to finish in order.
            # Once more first: a stop that landed while a watcher was being
            # started missed it, and `wait` would then wait on it for ever.
            on_stop
            while kill -0 "$DRIVER_PID" 2>/dev/null || kill -0 "$STACK_PID" 2>/dev/null; do
                wait
            done
            say "stopped"
            exit 0
        fi
        if ! kill -0 "$PAUSE_PID" 2>/dev/null; then
            say "a survey asked for the lidar: stopping the driver and the stack"
            stop_for_survey
            return 0
        fi
        if ! kill -0 "$WATCH_PID" 2>/dev/null; then
            echo "nav_service: stopping the stack so the lidar driver starts again on the corrected clock; systemd restarts the unit" >&2
            on_stop
            while kill -0 "$DRIVER_PID" 2>/dev/null || kill -0 "$STACK_PID" 2>/dev/null; do
                wait
            done
            exit 1
        fi
        if ! kill -0 "$DRIVER_PID" 2>/dev/null; then
            echo "nav_service: the lidar driver exited (status $rc); systemd stops the rest and restarts the unit" >&2
            exit 1
        fi
        if ! kill -0 "$STACK_PID" 2>/dev/null; then
            echo "nav_service: the stack exited (status $rc) -- ~/nav_logs/nav.log; systemd stops the rest and restarts the unit" >&2
            exit 1
        fi
    done
}

if [ -n "${NAV_SERVICE_LIB:-}" ]; then
    return 0 2>/dev/null || exit 0
fi
main "$@"
