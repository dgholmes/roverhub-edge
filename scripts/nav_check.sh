#!/usr/bin/env bash
# Check the running nav stack before the robot stands up (guide 15 §7).
#
#   scripts/nav_check.sh                 # 5 s per rate measurement
#   scripts/nav_check.sh --window 8      # longer windows, steadier rates
#
# RUN ON THE DEVICE, with the stack up (scripts/nav_up.sh, with or without
# --nav2). One line per check, PASS / WARN / FAIL / SKIP; exits 1 if anything
# FAILed, 2 on bad arguments, 0 otherwise. Takes about a minute: the rates are
# measured one topic at a time, so the measuring does not load the CPU it is
# measuring.
#
# READ-ONLY. It starts, stops and commands nothing: every ros2 call is a query
# (topic info / hz / delay, node list, lifecycle get, param get, tf2_echo),
# bounded with `timeout`, and run with --no-daemon where the verb takes it so it
# does not leave a ros2 daemon behind either. Never `pkill -f` here or anywhere
# run over ssh (guide 15 §8).
#
# The environment is nav_up.sh's: Humble, rmw_cyclonedds_cpp, and the bridge's
# ~/.config/roverhub/cyclonedds.xml when it exists.
#
# For tests: NAV_CHECK_LIB=1 source scripts/nav_check.sh  loads the parsing
# functions and returns without checking anything.
set -u
set -o pipefail

USAGE="usage: nav_check.sh [--window <seconds>]"
LOGS="$HOME/nav_logs"
DDS_XML="$HOME/.config/roverhub/cyclonedds.xml"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WINDOW=5

# ---- parsing (pure: stdin in, stdout out; tested with canned output) ---------

# The last "average rate: X" of `ros2 topic hz` -> X, or nothing.
hz_rate() { sed -n 's/^[[:space:]]*average rate:[[:space:]]*\([0-9.eE+-]*\).*/\1/p' | tail -n 1; }

# The last "average delay: X" of `ros2 topic delay` -> X (seconds), or nothing.
delay_avg() { sed -n 's/^[[:space:]]*average delay:[[:space:]]*\([0-9.eE+-]*\).*/\1/p' | tail -n 1; }

# `ros2 topic info` -> the publisher count, or nothing (unknown topic).
publisher_count() { sed -n 's/^Publisher count:[[:space:]]*\([0-9]*\).*/\1/p' | head -n 1; }

# `ros2 topic info -v` -> how many subscriptions are from node $1.
subscribed_by() {
    awk -v node="$1" '
        /^Subscription count:/ { subs = 1; next }
        /^Publisher count:/    { subs = 0; next }
        subs && $1 == "Node" && $2 == "name:" && $3 == node { n++ }
        END { print n + 0 }'
}

# `ros2 topic info -v` -> "RELIABILITY DURABILITY" of each publisher, one per
# line (e.g. "RELIABLE TRANSIENT_LOCAL"). For /controller_selector, whose
# subscriber (Nav2's ControllerSelector) needs both of those (2026-11-24).
publisher_qos() {
    awk '
        /^Publisher count:/    { pubs = 1; next }
        /^Subscription count:/ { pubs = 0; next }
        pubs && $1 == "Reliability:" { rel = $2 }
        pubs && $1 == "Durability:"  { print rel, $2; rel = "" }'
}

# `ros2 lifecycle get /x` -> the state ("active", "inactive", ...), or nothing.
lifecycle_state() { sed -n 's/^\([a-z_]*\) \[[0-9]*\].*/\1/p' | head -n 1; }

# `ros2 param get` -> the value after "... value is: " (a single value) or
# "... values are: " (an array, e.g. "String values are: ['a', 'b']"), or nothing.
# A numeric array comes as Python's array repr -- Humble on rover-jetson,
# 2026-11-24: "Double values are: array('d', [0.5, 0.0, 1.0])" -- and is
# unwrapped to "[0.5, 0.0, 1.0]". Before that, the reverse check matched
# nothing on the device and always said "could not read".
param_value() {
    sed -n -e 's/^.*[Vv]alue is:[[:space:]]*//p' -e 's/^.*[Vv]alues are:[[:space:]]*//p' \
        | head -n 1 | sed -e "s/^array('[A-Za-z]',[[:space:]]*\(\[.*\]\))[[:space:]]*\$/\1/"
}

# A param_value array ("[0.5, 0.25, 1.0]", or "['front', 'back']") -> its
# item $1 (1-based), unquoted, or nothing. For the smoother's [x, y, theta].
array_item() {
    tr -d "[] '\"" | awk -F, -v i="$1" 'NF >= i && i >= 1 { print $i }' | head -n 1
}

# `ros2 run tf2_ros tf2_echo a b` -> exit 0 if it printed a transform.
tf_resolved() { grep -q 'Translation:'; }

# `ros2 run tf2_ros tf2_echo a b` -> "x y z" of the first translation, or nothing.
tf_translation() {
    sed -n 's/^.*Translation:[[:space:]]*\[\([^]]*\)\].*/\1/p' | head -n 1 | tr -d ' ' | tr ',' ' '
}

# Lines in a launch log that are parameter or plugin load errors.
LOAD_ERROR_RE='PluginlibException|Failed to (load|create)|could not (load|find|create).*(plugin|class|library)|Parameter(Type|Value|NotDeclared|Uninitialized|AlreadyDeclared)?Exception|InvalidParameter|parameter.*(wrong type|invalid|not declared|must be)|\[ERROR\].*(param|plugin|yaml)|Error loading|terminate called|what\(\):'
load_errors() { grep -iE "$LOAD_ERROR_RE"; }

# Float comparison: fcmp A OP B, OP one of < <= > >=. Exit 0 if true.
fcmp() { awk -v a="$1" -v b="$3" -v op="$2" 'BEGIN {
    if (op == "<")  exit !(a + 0 <  b + 0)
    if (op == "<=") exit !(a + 0 <= b + 0)
    if (op == ">")  exit !(a + 0 >  b + 0)
    if (op == ">=") exit !(a + 0 >= b + 0)
    exit 2 }'; }

# The lidar driver publishes publish_freq (10) clouds a second. Far above that
# it is sending every packet as a cloud -- it was started before the clock was
# set (2026-11-12: ~1,870 Hz) -- and AMCL then drops every scan. Exit 0 if so.
lidar_flooding() { fcmp "$1" ">" 50; }

# Verdict for a measured rate: rate_verdict RATE [MIN [MAX]] -> PASS or WARN.
rate_verdict() {
    local rate="$1" lo="${2:-}" hi="${3:-}"
    if [ -n "$lo" ] && fcmp "$rate" "<" "$lo"; then echo WARN; return; fi
    if [ -n "$hi" ] && fcmp "$rate" ">" "$hi"; then echo WARN; return; fi
    echo PASS
}

if [ "${NAV_CHECK_LIB:-0}" = 1 ]; then
    return 0 2>/dev/null || exit 0
fi

# ---- arguments ----------------------------------------------------------------
while [ $# -gt 0 ]; do
    case "$1" in
        --window)
            if [ $# -lt 2 ] || ! [[ "$2" =~ ^[1-9][0-9]*$ ]]; then
                echo "$USAGE   (--window needs whole seconds, 1 or more)" >&2; exit 2
            fi
            WINDOW="$2"; shift ;;
        -h|--help) echo "$USAGE"; exit 0 ;;
        *) echo "$USAGE   (unknown argument '$1')" >&2; exit 2 ;;
    esac
    shift
done

N_PASS=0; N_WARN=0; N_FAIL=0; N_SKIP=0
say() {
    printf '%-4s  %-30s %s\n' "$1" "$2" "${3:-}"
    case "$1" in
        PASS) N_PASS=$((N_PASS + 1)) ;;
        WARN) N_WARN=$((N_WARN + 1)) ;;
        FAIL) N_FAIL=$((N_FAIL + 1)) ;;
        SKIP) N_SKIP=$((N_SKIP + 1)) ;;
    esac
}

# A bounded ros2 query. SIGINT first (ros2 shuts down cleanly and flushes its
# output), SIGKILL 3 s later if it has not. --no-daemon where the verb takes
# it; a verb that does not is retried without.
ros2q() {
    local secs="$1"; shift
    local out
    out="$(timeout -s INT -k 3 "$secs" ros2 "$@" --no-daemon 2>&1)"
    if grep -q -- 'unrecognized arguments: --no-daemon' <<<"$out"; then
        out="$(timeout -s INT -k 3 "$secs" ros2 "$@" 2>&1)"
    fi
    printf '%s\n' "$out"
}
# Measurements run for exactly WINDOW seconds and are expected to be cut off.
ros2_for() {
    local secs="$1"; shift
    timeout -s INT -k 3 "$secs" ros2 "$@" 2>&1
}

echo "nav_check: $(hostname) $(date -Iseconds), ${WINDOW} s windows"
echo

# ---- environment -----------------------------------------------------------------
if [ ! -f "$ROS_SETUP" ]; then
    say FAIL "ROS 2 Humble" "no $ROS_SETUP -- nothing else can be checked"
    exit 1
fi
# setup.bash reads unset variables.
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u
if ! command -v ros2 >/dev/null 2>&1; then
    say FAIL "ROS 2 Humble" "sourced $ROS_SETUP but there is no ros2 command"
    exit 1
fi
say PASS "ROS 2 Humble" "$ROS_SETUP"

if [ -n "${RMW_IMPLEMENTATION:-}" ] && [ "$RMW_IMPLEMENTATION" != rmw_cyclonedds_cpp ]; then
    say WARN "RMW_IMPLEMENTATION" "was $RMW_IMPLEMENTATION; using rmw_cyclonedds_cpp, as nav_up.sh does"
else
    say PASS "RMW_IMPLEMENTATION" "rmw_cyclonedds_cpp"
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -f "$DDS_XML" ]; then
    export CYCLONEDDS_URI="file://$DDS_XML"
    say PASS "CYCLONEDDS_URI" "$CYCLONEDDS_URI"
else
    say WARN "CYCLONEDDS_URI" "no $DDS_XML: nav_up.sh then runs on default discovery, and the bridge's relay child may not see the stack"
fi
export PYTHONUNBUFFERED=1

NODES="$(ros2q 15 node list)"
# Here-strings, not `printf | grep -q`: under pipefail an early-exiting grep
# can fail the pipe with the writer's SIGPIPE.
has_node() { grep -qx -- "$1" <<<"$NODES"; }
NAV2=false
has_node /controller_server && NAV2=true
echo

# ---- topics: a publisher, and a measured rate ---------------------------------------
# check_rate TOPIC [MIN_HZ [MAX_HZ]]
check_rate() {
    local topic="$1" lo="${2:-}" hi="${3:-}" pubs rate verdict bounds=""
    pubs="$(ros2q 10 topic info "$topic" | publisher_count)"
    if [ -z "$pubs" ] || [ "$pubs" -eq 0 ]; then
        say FAIL "$topic" "no publisher"
        return
    fi
    rate="$(ros2_for "$WINDOW" topic hz "$topic" | hz_rate)"
    if [ -z "$rate" ]; then
        say FAIL "$topic" "$pubs publisher(s), but no message in ${WINDOW} s"
        return
    fi
    if [ "$topic" = /livox/lidar ] && lidar_flooding "$rate"; then
        say FAIL "$topic" "$(printf '%.0f Hz' "$rate"), expected 10: the driver is sending every packet, and AMCL drops every scan. Was it started before the clock was set? sudo systemctl restart roverhub-nav"
        return
    fi
    verdict="$(rate_verdict "$rate" "$lo" "$hi")"
    [ -n "$lo" ] && bounds=" (expect >= $lo${hi:+ and <= $hi})"
    say "$verdict" "$topic" "$(printf '%.2f Hz' "$rate")$([ "$verdict" = WARN ] && echo "$bounds")"
}

check_rate /livox/lidar 5 15
check_rate /scan 5
check_rate /front_scan_now
check_rate /back_scan_now
check_rate /foot_odom/data
check_rate /odom 40 60

# ---- clocks: how old the driver's stamps are on THIS host's clock -------------------
# /scan and /obstacle_cloud are re-stamped on receipt, so this does not affect
# them; it is the number that decides whether anything could ever read
# /livox/lidar directly through TF (nav_stack/README.md, "The obstacle cloud").
d="$(ros2_for "$WINDOW" topic delay /livox/lidar | delay_avg)"
if [ -z "$d" ]; then
    say WARN "/livox/lidar stamp age" "not measured (no delay output in ${WINDOW} s)"
elif fcmp "${d#-}" "<=" 0.1; then
    say PASS "/livox/lidar stamp age" "$(printf '%+.3f s' "$d") against this host's clock"
else
    say WARN "/livox/lidar stamp age" "$(printf '%+.3f s' "$d") against this host's clock: not usable through TF unre-stamped"
fi

# ---- the obstacle cloud, if it was asked for ---------------------------------------
oc="$(ros2q 10 param get /cloud_to_scan obstacle_cloud | param_value)"
case "$oc" in
    True)
        check_rate /obstacle_cloud 5
        d="$(ros2_for "$WINDOW" topic delay /obstacle_cloud | delay_avg)"
        if [ -n "$d" ]; then
            if fcmp "${d#-}" "<=" 0.2; then
                say PASS "/obstacle_cloud stamp age" "$(printf '%+.3f s' "$d")"
            else
                say WARN "/obstacle_cloud stamp age" "$(printf '%+.3f s' "$d") -- it is stamped on receipt, so this is the node falling behind"
            fi
        fi
        if [ "$NAV2" = true ]; then
            # Both costmaps read it since 2026-11-11: the local one to stop,
            # the global one so the planner routes round what it sees.
            for cm in local_costmap global_costmap; do
                plugins="$(ros2q 10 param get /$cm/$cm plugins | param_value)"
                if grep -q low_obstacle_layer <<<"$plugins"; then
                    say PASS "$cm low_obstacle_layer" "loaded: $plugins"
                else
                    say FAIL "$cm low_obstacle_layer" "cloud_to_scan publishes it but $cm has $plugins"
                fi
                # Matched, not just declared: a reader whose QoS does not match
                # the best-effort publisher is the silent no-match.
                subs="$(ros2q 10 topic info -v /obstacle_cloud | subscribed_by $cm)"
                if [ "$subs" -gt 0 ]; then
                    say PASS "/obstacle_cloud reader" "$cm is subscribed"
                else
                    say FAIL "/obstacle_cloud reader" "$cm is not subscribed"
                fi
            done
        fi ;;
    False) say WARN "obstacle cloud" "off (--no-obstacle-cloud): the planner will not route round anything new" ;;
    *)     say WARN "obstacle cloud" "could not read /cloud_to_scan obstacle_cloud (${oc:-no answer})" ;;
esac

# ---- Nav2-only: the planning grid and the monitor's zones ------------------------------
if [ "$NAV2" = true ]; then
    info="$(ros2q 10 topic info -v /planning_map)"
    pubs="$(printf '%s\n' "$info" | publisher_count)"
    subs="$(printf '%s\n' "$info" | subscribed_by global_costmap)"
    if [ -z "$pubs" ] || [ "$pubs" -eq 0 ]; then
        say FAIL "/planning_map" "no publisher (planning_map_server)"
    elif [ "$subs" -eq 0 ]; then
        say FAIL "/planning_map" "published, but global_costmap is not subscribed"
    else
        say PASS "/planning_map" "$pubs publisher(s), read by global_costmap"
    fi
    topics="$(ros2q 10 topic list)"
    # /slow_zone is drawn by speed_cap since 2026-11-24 (the slow zone became a
    # speed cap MPPI plans under); /footprint_approach is still the monitor's.
    for z in /footprint_approach /slow_zone; do   # no stop zone since 2026-11-23
        if grep -qx -- "$z" <<<"$topics"; then
            say PASS "$z" "listed"
        elif [ "$z" = /slow_zone ]; then
            say FAIL "$z" "not listed: is speed_cap up?"
        else
            say FAIL "$z" "not listed: is collision_monitor up, and did it accept its polygons?"
        fi
    done
    # footprint_approach takes its shape from the local costmap's published
    # footprint. In Humble the polygon stays EMPTY until one arrives, and an
    # empty polygon acts on nothing: listed is not enough, it must be read.
    fp=/local_costmap/published_footprint
    info="$(ros2q 10 topic info -v $fp)"
    pubs="$(printf '%s\n' "$info" | publisher_count)"
    subs="$(printf '%s\n' "$info" | subscribed_by collision_monitor)"
    if [ -z "$pubs" ] || [ "$pubs" -eq 0 ]; then
        say FAIL "$fp" "no publisher (local_costmap): footprint_approach acts on nothing"
    elif [ "$subs" -eq 0 ]; then
        say FAIL "$fp" "published, but collision_monitor is not subscribed: footprint_approach acts on nothing"
    else
        say PASS "$fp" "$pubs publisher(s), read by collision_monitor"
    fi
else
    say SKIP "/planning_map" "Nav2 not running, skipped"
    say SKIP "/footprint_approach /slow_zone" "Nav2 not running, skipped"
fi

# ---- lifecycle ----------------------------------------------------------------------------
LIFECYCLE=(map_server amcl)
if [ "$NAV2" = true ]; then
    LIFECYCLE+=(planning_map_server controller_server planner_server collision_monitor)
else
    say SKIP "Nav2 lifecycle" "Nav2 not running, skipped"
fi
for n in "${LIFECYCLE[@]}"; do
    out="$(ros2q 10 lifecycle get "/$n")"
    state="$(printf '%s\n' "$out" | lifecycle_state)"
    if [ "$state" = active ]; then
        say PASS "lifecycle $n" active
    else
        say FAIL "lifecycle $n" "${state:-$(printf '%s' "$out" | tail -n 1)}"
    fi
done

# ---- TF -------------------------------------------------------------------------------------
# Output captured first: under pipefail, timeout's 124 would fail `a | b`.
out="$(ros2_for 4 run tf2_ros tf2_echo odom base_link)"
if tf_resolved <<<"$out"; then
    say PASS "TF odom -> base_link" resolves
else
    say FAIL "TF odom -> base_link" "does not resolve: odom_tf, or /foot_odom/data"
fi
# odom_tf's distance scale (nav.launch.py odom_distance_scale, guide 15 §4.3):
# the foot odometry counts distance ~10 % short, measured 2026-11-13. 1.0 is
# the raw odometry -- a stack older than the correction, or it was set so.
ds="$(ros2q 10 param get /odom_tf distance_scale | param_value)"
if [ -z "$ds" ]; then
    say WARN "odom_tf distance scale" "not readable: odom_tf not running, or a stack older than 2026-11-16 (raw odometry)"
elif fcmp "$ds" ">=" 0.9999 && fcmp "$ds" "<=" 1.0001; then
    say WARN "odom_tf distance scale" "1.0: raw foot odometry, which counts distance ~10 % short (measured x1.09-1.10)"
else
    say PASS "odom_tf distance scale" "x$ds (heading unscaled)"
fi
# base_link -> livox_level: where the lidar sits on the robot (nav.launch.py's
# lidar_x/_y/_z, guide 15 §4.2). AMCL localises through it, and the bridge's
# scan matcher reads it to turn a pose of the scan into a pose of base_link:
# without it every lidar match is refused. x and y at 0 are the old
# placeholders -- after an on-the-spot turn odometry and the scan then disagree
# by up to ~0.4 m, which stops walks.
out="$(ros2_for 4 run tf2_ros tf2_echo base_link livox_level)"
if tf_resolved <<<"$out"; then
    xyz="$(tf_translation <<<"$out")"
    read -r lx ly lz <<<"$xyz"
    if [ -n "$lx" ] && [ -n "$ly" ] && fcmp "${lx#-}" "<" 0.001 && fcmp "${ly#-}" "<" 0.001; then
        say WARN "TF base_link -> livox_level" "x y z = $xyz: x and y are 0, the old placeholders (measured: 0.234 0.015) -- is the nav stack older than the measurement, or NAV_LIDAR_X/_Y set to 0?"
    else
        say PASS "TF base_link -> livox_level" "x y z = ${xyz:-?}"
    fi
else
    say FAIL "TF base_link -> livox_level" "does not resolve: nav.launch.py's base_to_livox_level; the bridge refuses every lidar match without it"
fi
out="$(ros2_for 4 run tf2_ros tf2_echo map odom)"
if tf_resolved <<<"$out"; then
    say PASS "TF map -> odom" resolves
else
    say WARN "TF map -> odom" "does not resolve: expected until the robot is placed (LiveOps > Set position)"
fi

# ---- the /scan source's height limit in the local costmap --------------------------------------
# /scan is in livox_level, lidar_z above base_link; in odom (base_link at z = 0)
# its points sit at z = lidar_z. Nav2 Humble's per-source max_obstacle_height
# defaults to 0.0, and until 2026-11-11 nav2_quad.yaml did not set it, so /scan
# was most likely marking nothing at all (found by reading, not on the device).
# The yaml now sets -1.0 .. 2.0; this reads what the RUNNING costmap uses, so a
# WARN means the installed yaml is older than that fix.
if [ "$NAV2" = true ]; then
    mh="$(ros2q 10 param get /local_costmap/local_costmap obstacle_layer.lidar.max_obstacle_height | param_value)"
    lz="$(ros2q 10 param get /cloud_to_scan lidar_z | param_value)"
    if [ -z "$mh" ]; then
        say WARN "/scan height limit" "could not read obstacle_layer.lidar.max_obstacle_height"
    elif [ -n "$lz" ] && fcmp "$mh" "<" "$lz"; then
        say WARN "/scan height limit" "max_obstacle_height $mh < /scan's height $lz in odom: the local costmap drops every /scan point"
    else
        say PASS "/scan height limit" "max_obstacle_height $mh (/scan at ${lz:-?} in odom)"
    fi
else
    say SKIP "/scan height limit" "Nav2 not running, skipped"
fi

# ---- ghost obstacles: survey-free floor the live layers hold solid -----------------------------
# 2026-11-19: standing still, 55 % of the survey-free cells within 2 m of the
# robot were lethal in the global costmap -- marks the voxel layer never
# clears -- and every walk detoured, stopped and spun round them. The check
# subscribes to the two latched grids and reads map -> base_link; read-only.
# Run by path from this checkout, so it needs no workspace rebuild.
GHOST_CHECK="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/nav_stack/nav_stack/ghost_check.py"
if [ "$NAV2" = true ]; then
    # Which obstacle memory the RUNNING local costmap has: the spatio-temporal
    # voxel layer declares voxel_decay, VoxelLayer does not (nav.launch.py's
    # obstacle_memory, guide 15 §7.5).
    # The controllers the RUNNING stack has (nav.launch.py controller:= /
    # reverse:= / strafe:=, guide 15 §7.6, §7.7). Since 2026-11-24 reverse and
    # strafe belong to a second controller, FollowPathTight, loaded only when
    # either is on and chosen by the bridge in tight spots on
    # /controller_selector. FollowPath, the one every walk uses, must stay
    # forwards-and-turning whatever the switches: on the 19:34 Pictlab run of
    # that day, with both moves in the one controller, it crabbed on 33-68 %
    # of every leg and backed for 17 s with nothing tight in the way.
    plugin="$(ros2q 10 param get /controller_server FollowPath.plugin | param_value)"
    case "$plugin" in
        *RotationShim*) say PASS "controller" "turn first, then MPPI ($plugin): turns on the spot to face a new route, then walks it" ;;
        *MPPI*) say PASS "controller" "MPPI ($plugin)" ;;
        *RegulatedPurePursuit*) say PASS "controller" "Regulated Pure Pursuit (controller:=rpp): follows the route, cannot steer round things" ;;
        *) say WARN "controller" "could not read /controller_server FollowPath.plugin (${plugin:-no answer})" ;;
    esac
    plugins="$(ros2q 10 param get /controller_server controller_plugins | param_value)"
    tight=false
    if grep -q "FollowPathTight" <<<"$plugins"; then tight=true; fi
    if [ -n "$plugins" ]; then
        say PASS "controller plugins" "$plugins"
    else
        say WARN "controller plugins" "could not read /controller_server controller_plugins"
    fi
    case "$plugin" in
        *MPPI*|*RotationShim*)
            fmodel="$(ros2q 10 param get /controller_server FollowPath.motion_model | param_value)"
            fvx="$(ros2q 10 param get /controller_server FollowPath.vx_min | param_value)"
            if [ -z "$fmodel" ] || [ -z "$fvx" ]; then
                say WARN "FollowPath" "could not read its motion_model / vx_min"
            elif [ "$fmodel" = DiffDrive ] && ! fcmp "$fvx" "<" 0; then
                say PASS "FollowPath" "DiffDrive, vx_min $fvx: forwards and turning only"
            else
                say FAIL "FollowPath" "$fmodel, vx_min $fvx: every walk may crab or back up -- the installed reverse.yaml / strafe.yaml predate 2026-11-24 (they must set FollowPathTight)"
            fi ;;
    esac
    if [ "$tight" = true ]; then
        tmodel="$(ros2q 10 param get /controller_server FollowPathTight.motion_model | param_value)"
        tvx="$(ros2q 10 param get /controller_server FollowPathTight.vx_min | param_value)"
        tvy="$(ros2q 10 param get /controller_server FollowPathTight.vy_max | param_value)"
        say PASS "tight controller" "FollowPathTight: ${tmodel:-?}, vx_min ${tvx:-?}, vy_max ${tvy:-?} -- the bridge selects it in tight spots"
        # The behaviour trees' ControllerSelector (both navigators) subscribes
        # RELIABLE + TRANSIENT_LOCAL; a publisher offering less is never heard
        # (DDS refuses the match), and the switch silently never happens.
        sel="$(ros2q 10 topic info -v /controller_selector)"
        nsub="$(subscribed_by bt_navigator_navigate_to_pose_rclcpp_node <<<"$sel")"
        npub="$(publisher_count <<<"$sel")"
        badqos="$(publisher_qos <<<"$sel" | grep -v '^RELIABLE TRANSIENT_LOCAL$' | head -n 1)"
        if [ "$nsub" -eq 0 ]; then
            say FAIL "/controller_selector" "bt_navigator's tree does not subscribe: the installed behaviour trees predate 2026-11-24, and nothing can switch to FollowPathTight"
        elif [ -n "$badqos" ]; then
            say FAIL "/controller_selector" "a publisher offers $badqos; the ControllerSelector needs RELIABLE TRANSIENT_LOCAL and never hears it"
        else
            say PASS "/controller_selector" "bt_navigator's tree subscribes; ${npub:-0} publisher(s) (the bridge's, when it runs Nav2)"
        fi
    else
        case "$plugin" in
            *MPPI*|*RotationShim*) say PASS "tight controller" "none: reverse and strafe off, FollowPath only" ;;
        esac
    fi
    vmin="$(ros2q 10 param get /velocity_smoother min_velocity | param_value)"
    case "$vmin" in
        "[0.0,"*|"[0,"*) say PASS "reverse" "off: Nav2 never walks the robot backwards" ;;
        "[-"*) say PASS "reverse" "ON, FollowPathTight only: velocity_smoother min_velocity $vmin (config/reverse.yaml)" ;;
        *) say WARN "reverse" "could not read /velocity_smoother min_velocity (${vmin:-no answer})" ;;
    esac
    # Sideways steps (nav.launch.py strafe:=, config/strafe.yaml, guide 15
    # §7.7). On, three things must hold, or a step is clamped to nothing or,
    # worse, taken with no hard stop beside the body: FollowPathTight's Omni
    # model, a non-zero y in the smoother's ceiling, and the collision monitor
    # reading /obstacle_cloud -- its only view beside the robot (the two scans
    # are cones fore and aft). The cloud's rate is checked above.
    if [ "$tight" = true ]; then
        model="$tmodel"
    else
        model="$(ros2q 10 param get /controller_server FollowPath.motion_model | param_value)"
    fi
    case "$model" in
        Omni)
            vmax="$(ros2q 10 param get /velocity_smoother max_velocity | param_value)"
            vy="$(array_item 2 <<<"$vmax")"
            if [ -n "$vy" ] && fcmp "$vy" ">" 0; then
                say PASS "strafe" "ON, FollowPathTight only: MPPI Omni, velocity_smoother max_velocity $vmax (config/strafe.yaml)"
            else
                say FAIL "strafe" "MPPI is Omni but velocity_smoother max_velocity is ${vmax:-unreadable}: every sideways step is clamped to 0"
            fi
            sources="$(ros2q 10 param get /collision_monitor observation_sources | param_value)"
            stopic="$(ros2q 10 param get /collision_monitor side.topic | param_value)"
            subs="$(ros2q 10 topic info -v /obstacle_cloud | subscribed_by collision_monitor)"
            if ! grep -q "side" <<<"$sources" || [ "$stopic" != /obstacle_cloud ]; then
                say FAIL "collision_monitor sides" "sources ${sources:-unreadable}, side.topic ${stopic:-unset}: nothing stops a sideways step into something beside the robot"
            elif [ "$oc" != True ]; then
                say FAIL "collision_monitor sides" "it reads /obstacle_cloud, but the obstacle cloud is off: blind beside the robot"
            elif [ "$subs" -gt 0 ]; then
                say PASS "collision_monitor sides" "sources $sources; subscribed to /obstacle_cloud"
            else
                say FAIL "collision_monitor sides" "side source configured, but collision_monitor is not subscribed to /obstacle_cloud"
            fi ;;
        DiffDrive) say PASS "strafe" "off: Nav2 never steps the robot sideways" ;;
        "") case "$plugin" in
                *RegulatedPurePursuit*) say PASS "strafe" "off (RPP cannot step sideways)" ;;
                *) say WARN "strafe" "could not read the controller's motion_model" ;;
            esac ;;
        *) say WARN "strafe" "unexpected MPPI motion_model '$model'" ;;
    esac
    decay="$(ros2q 10 param get /local_costmap/local_costmap low_obstacle_layer.voxel_decay | param_value)"
    if [ -n "$decay" ]; then
        say PASS "obstacle memory" "decay: obstacle-cloud marks expire after $decay s locally"
    else
        say WARN "obstacle memory" "voxel: obstacle-cloud marks never expire (ghosts pile up); sudo apt install ros-humble-spatio-temporal-voxel-layer, then restart the stack"
    fi
    out="$(timeout -s INT -k 3 30 python3 "$GHOST_CHECK" 2>&1 | tail -n 1)"
    verdict="${out%%$'\t'*}"
    case "$verdict" in
        PASS|WARN|FAIL|SKIP) say "$verdict" "ghost obstacles" "${out#*$'\t'}" ;;
        *) say WARN "ghost obstacles" "ghost_check.py gave no verdict: ${out:-no output}" ;;
    esac
else
    say SKIP "ghost obstacles" "Nav2 not running, skipped"
fi

# ---- the launch log ------------------------------------------------------------------------------
if [ ! -f "$LOGS/nav.log" ]; then
    say WARN "nav.log" "no $LOGS/nav.log -- was the stack started with nav_up.sh?"
else
    errs="$(load_errors <"$LOGS/nav.log")"
    if [ -n "$errs" ]; then
        say FAIL "nav.log" "$(printf '%s\n' "$errs" | wc -l) parameter/plugin error line(s); the last few:"
        printf '%s\n' "$errs" | tail -n 5 | sed 's/^/        /'
    else
        say PASS "nav.log" "no parameter or plugin load errors"
    fi
    died="$(grep -c 'process has died' "$LOGS/nav.log")"
    if [ "${died:-0}" -gt 0 ]; then
        say WARN "nav.log respawns" "$died 'process has died' line(s) (cloud_to_scan's watchdog exits on purpose; anything else is a crash):"
        grep 'process has died' "$LOGS/nav.log" | tail -n 3 | sed 's/^/        /'
    fi
fi

# ---- the bridge's relay child ----------------------------------------------------------------------
if has_node /roverhub_nav_relay; then
    say PASS "/roverhub_nav_relay" "on the graph"
else
    say FAIL "/roverhub_nav_relay" "not on the graph: NAV_ENABLED / NAV_PYTHON in robot_bridge/.env, then restart the bridge (guide 15 §5)"
fi

echo
echo "nav_check: $N_PASS pass, $N_WARN warn, $N_FAIL fail, $N_SKIP skipped (Nav2 $([ "$NAV2" = true ] && echo up || echo not running))"
[ "$N_FAIL" -eq 0 ]
