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
# The bridge's word counts as a synchronised clock too (2026-12-04): offline,
# NTP never syncs, so every restart sat out the whole wait with no lidar on
# the console. While the system clock is within 1 s of the backend's time the
# bridge refreshes NAV_CLOCK_OK_FILE (default ~/.local/state/roverhub/clock.ok,
# robot_bridge/clock_setter.py); a file under CLOCK_OK_FRESH_S old means synced.
#
# Lending the lidar to a survey (2026-11-16). A survey from the console
# (robot_bridge/survey_controller.py) needs the lidar for its own driver and
# FAST-LIO2, and neither the bridge nor the operator has sudo to stop this
# unit. So while the pause file exists (NAV_PAUSE_FILE, default
# ~/.local/state/roverhub/nav.pause; the bridge creates and removes it), this
# script stops the driver and the stack and waits -- the unit stays active --
# and once the file is gone and no survey driver or FAST-LIO2 is left, it
# starts both again (a FAST-LIO2 rebuilding a saved survey's map from its bag
# does not count: survey_holds_lidar). A pause file written before this boot (its boot_id is not
# this boot's) is ignored: a reboot mid-survey must not keep nav off. A pause
# file present when the unit starts means a survey holds the lidar, so the
# "already running" refusal below does not apply then.
#
# The map chosen from the console (2026-11-20, schema 0.0.29). "Use this map"
# (USE_NAV_MAP) has the bridge build a map's files into ~/maps/<map_id>/ and
# record the choice in NAV_MAP_CHOICE_FILE (default
# ~/.local/state/roverhub/nav_map.json; robot_bridge/nav_map_choice.py), then
# restart this unit with a SIGINT to its main process. When that file exists
# its map_yaml and planning_yaml REPLACE the env file's NAV_MAP_YAML and
# NAV_PLANNING_YAML (a choice without a planning grid unsets it); the env file
# is never edited, and may then be missing altogether. Delete the choice file
# to go back to the env file's maps. A choice file that cannot be read is
# refused (78): the bridge reads the same file, and the two must not run
# different maps.
#
# No map at all -- neither the env file nor a choice names one, as on a device
# that has never had a map -- is not an error: the unit stays active and waits
# for a choice, then exits 0 so Restart=always starts the stack on it.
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
# Each child gets that SIGINT once. A child still alive NAV_STOP_GRACE_S
# (15 s) later gets SIGTERM, and 5 s after that SIGKILL, so a stop always ends.
# On 2026-12-09 a `Use this map` restart hung for good: the driver then ran
# under `ros2 run`, whose Python wrapper took a second SIGINT while reaping
# the driver, deadlocked on subprocess's waitpid lock and never exited. This
# script waited on it, the unit stayed active with the same main process, and
# the bridge refused every nav goal (docs/research-notes/_inbox/
# 2026-12-09-use-this-map-nav-restart-hung-on-ros2-run.log). So the driver
# is now the node binary itself, with no wrapper, and a second stop signals
# only a child the first one missed.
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
# The node `ros2 run livox_ros_driver2 livox_ros_driver2_node` would start,
# run directly (header: "Stopping").
DRIVER_NODE="$HOME/livox_ws/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node"
# Stopping: seconds from SIGINT to SIGTERM, then to SIGKILL (header). From the
# process environment, so a test can shorten it; not an env-file key.
STOP_GRACE_S="${NAV_STOP_GRACE_S:-15}"
STOP_TERM_S=5

# Every key the env file may set. deploy/nav.env.example names exactly these
# (tests/test_nav_service.py).
ALLOWED_KEYS=(NAV_MAP_YAML NAV_NAV2 NAV_PLANNING_YAML NAV_OBSTACLE_CLOUD
              NAV_LIDAR_X NAV_LIDAR_Y NAV_LIDAR_Z NAV_ODOM_DISTANCE_SCALE
              NAV_CONTROLLER NAV_REVERSE NAV_STRAFE NAV_LOCALISER NAV_CLOUD_PCD
              NAV_DRIVER_SETTLE_S NAV_CLOCK_WAIT_S ROS_DOMAIN_ID NAV_CROSSINGS)

# The range odom_tf accepts for its distance scale (odom_tf.DISTANCE_SCALE_MIN
# / _MAX; tests/test_odom_tf.py keeps the three equal).
ODOM_SCALE_MIN=0.8
ODOM_SCALE_MAX=1.25

EX_CONFIG=78
# A clock set by more than this, while the stack runs, restarts it.
CLOCK_JUMP_S=10
# The bridge's clock vouching (header: "The clock"). From the process
# environment, like NAV_PAUSE_FILE: the bridge must agree on the path.
NAV_CLOCK_OK_FILE="${NAV_CLOCK_OK_FILE:-$HOME/.local/state/roverhub/clock.ok}"
CLOCK_OK_FRESH_S=60

# The lidar hand-over (header: "Lending the lidar to a survey"). Read from the
# process environment, not the env file: the bridge must agree on the path.
NAV_PAUSE_FILE="${NAV_PAUSE_FILE:-$HOME/.local/state/roverhub/nav.pause}"
BOOT_ID_FILE="${BOOT_ID_FILE:-/proc/sys/kernel/random/boot_id}"
PAUSE_POLL_S="${PAUSE_POLL_S:-1}"

# The map chosen from the console (header). From the process environment like
# NAV_PAUSE_FILE: the bridge must agree on the path.
NAV_MAP_CHOICE_FILE="${NAV_MAP_CHOICE_FILE:-$HOME/.local/state/roverhub/nav_map.json}"
CHOICE_POLL_S="${CHOICE_POLL_S:-2}"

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

# ---- the map chosen from the console (header) ----------------------------------

# Four lines from the choice file -- map_yaml, planning_yaml (empty for none),
# map_id, floor_index -- checked the way robot_bridge/nav_map_choice.py reads
# it. Exits non-zero for a file that is not a usable choice. python3 for the
# JSON: it is on every device (ROS 2 needs it), and nothing is evaluated.
read_map_choice() {
    python3 -I -c '
import json, re, sys
try:
    with open(sys.argv[1], encoding="utf-8") as handle:
        d = json.load(handle)
except (OSError, ValueError) as exc:
    sys.exit("not readable JSON: %s" % exc)
if not isinstance(d, dict):
    sys.exit("not a JSON object")
if not (isinstance(d.get("map_id"), str)
        and re.fullmatch(r"[A-Za-z0-9](?:[A-Za-z0-9_.-]{0,126}[A-Za-z0-9_-])?", d["map_id"])):
    sys.exit("map_id is not a map id")
if type(d.get("floor_index")) is not int or d["floor_index"] < 0:
    sys.exit("floor_index is not a floor number")
def path(key, optional=False):
    v = d.get(key)
    if v is None and optional:
        return ""
    if not isinstance(v, str) or not v.strip() or "\n" in v or "\r" in v:
        sys.exit("%s is not a path" % key)
    return v
print(path("map_yaml"))
print(path("planning_yaml", True))
print(d["map_id"])
print(d["floor_index"])
' "$NAV_MAP_CHOICE_FILE"
}

# After "Move to site" (2026-12-16): the env file's maps are the old site's.
# robot_bridge/nav_map_choice.py writes this marker beside the choice file while
# the robot is away from .env's SITE_ID; with it and no choice, no map runs and
# the unit waits for "Use this map". One that exists but cannot be read still
# counts (fail closed, like the bridge's hold).
NAV_ENV_MAPS_OFF_FILE="$(dirname "$NAV_MAP_CHOICE_FILE")/nav_map.elsewhere"

# With a choice file: its maps over the env file's (header). Without: nothing,
# unless a site move turned the env file's maps off.
load_map_choice() {
    if [ ! -f "$NAV_MAP_CHOICE_FILE" ]; then
        if [ -e "$NAV_ENV_MAPS_OFF_FILE" ] || [ -L "$NAV_ENV_MAPS_OFF_FILE" ]; then
            local why=""
            [ -f "$NAV_ENV_MAPS_OFF_FILE" ] && why="$(head -c 400 "$NAV_ENV_MAPS_OFF_FILE" 2>/dev/null | tr -d '\r\n')"
            say "the maps in $NAV_ENV_FILE are not used: ${why:-the robot moved to another site ($NAV_ENV_MAPS_OFF_FILE)}"
            NAV_MAP_YAML=""
            NAV_PLANNING_YAML=""
            NAV_CLOUD_PCD=""
            export NAV_MAP_YAML NAV_PLANNING_YAML NAV_CLOUD_PCD
        fi
        return 0
    fi
    local out lines
    out="$(read_map_choice 2>&1)" \
        || refuse "the map choice $NAV_MAP_CHOICE_FILE cannot be used (${out:-python3 failed}) -- use the map again from the console, or delete the file to go back to the maps in $NAV_ENV_FILE"
    out="${out//$'\r'/}"
    mapfile -t lines <<<"$out"
    NAV_MAP_YAML="${lines[0]}"
    NAV_PLANNING_YAML="${lines[1]}"
    CHOICE_MAP_ID="${lines[2]}"
    CHOICE_FLOOR="${lines[3]}"
    export NAV_MAP_YAML NAV_PLANNING_YAML
    say "map ${lines[2]} floor ${lines[3]} was chosen from the console ($NAV_MAP_CHOICE_FILE): its maps replace NAV_MAP_YAML / NAV_PLANNING_YAML in $NAV_ENV_FILE"
}

# No map anywhere (header): wait, the unit active, until a choice appears or
# the unit is stopped -- either way exit 0, and Restart=always starts again
# and reads the choice. "Use this map" also sends a SIGINT, which ends the
# wait the same way.
wait_for_map() {
    say "no map yet: $NAV_ENV_FILE sets no NAV_MAP_YAML and there is no $NAV_MAP_CHOICE_FILE. Waiting for one -- Missions > Maps > Use this map in the console."
    STOPPING=false
    trap 'STOPPING=true' INT TERM
    while [ ! -f "$NAV_MAP_CHOICE_FILE" ]; do
        sleep "$CHOICE_POLL_S" &
        wait $! 2>/dev/null
        if [ "$STOPPING" = true ]; then
            say "stopped while waiting for a map"
            exit 0
        fi
    done
    say "a map was chosen ($NAV_MAP_CHOICE_FILE); starting again on it"
    exit 0
}

# NAV_LOCALISER=cloud with a map chosen from the console: the cloud must be
# that map's. NAV_CLOUD_PCD stays put when Use this map switches maps, and a
# localiser matching against another map's cloud would place the robot in the
# wrong frame -- or the wrong building. The cloud's .json beside it
# (survey_pipeline/localisation_cloud.py) names its map and floor; a mismatch
# is refused. With no choice (the env file's maps) or no .json there is
# nothing to compare, and it says so.
check_cloud_map() {
    local meta out
    meta="${NAV_CLOUD_PCD%.pcd}.json"
    if [ -z "${CHOICE_MAP_ID:-}" ]; then
        return 0
    fi
    if [ ! -f "$meta" ]; then
        say "WARNING: no $meta beside NAV_CLOUD_PCD, so it cannot be checked against map $CHOICE_MAP_ID floor $CHOICE_FLOOR chosen from the console" >&2
        return 0
    fi
    out="$(python3 -I -c '
import json, sys
try:
    with open(sys.argv[1], encoding="utf-8") as handle:
        d = json.load(handle)
except (OSError, ValueError) as exc:
    sys.exit("not readable JSON: %s" % exc)
print("%s %s" % (d.get("map_id"), d.get("floor_index")))
' "$meta" 2>&1)" || refuse "the localisation cloud's record $meta cannot be read (${out:-python3 failed})"
    out="${out//$'\r'/}"
    [ "$out" = "$CHOICE_MAP_ID $CHOICE_FLOOR" ] \
        || refuse "NAV_CLOUD_PCD is map/floor '$out' ($meta), but the console chose map $CHOICE_MAP_ID floor $CHOICE_FLOOR ($NAV_MAP_CHOICE_FILE): point NAV_CLOUD_PCD at that survey's localisation_cloud.pcd, or set NAV_LOCALISER=amcl."
}

# NAV_LOCALISER=cloud: the cloud to localise on, or AMCL when there is none
# for the map in use (2026-12-13, operator: "if we have a map without the cloud
# then we should just dynamically use 2d"). Before, a map chosen from the
# console that had no localisation cloud -- every survey older than the cloud
# localiser -- stopped the whole nav stack (exit 78): no lidar, no Set
# position. Now the 3-D localiser runs only on a cloud that is the chosen
# map's (NAV_CLOUD_PCD, else the cloud beside the map); with none, AMCL on the
# 2-D map, said loudly. A cloud whose record is missing or unreadable is
# still left to check_cloud_map, as before. Sets NAV_CLOUD_PCD, or loc=amcl.
pick_localiser_cloud() {
    local mine own asked="${NAV_CLOUD_PCD:-unset}"
    if [ -n "${NAV_CLOUD_PCD:-}" ] && [ -f "$NAV_CLOUD_PCD" ]; then
        NAV_CLOUD_PCD="$(readlink -f "$NAV_CLOUD_PCD")"
    else
        NAV_CLOUD_PCD=""
    fi
    if [ -z "${CHOICE_MAP_ID:-}" ]; then
        if [ -z "$NAV_CLOUD_PCD" ]; then
            say "WARNING: NAV_LOCALISER=cloud but there is no localisation cloud (NAV_CLOUD_PCD '$asked'): localising with AMCL on the 2-D map instead" >&2
            loc=amcl
        fi
        return 0
    fi
    if [ -n "$NAV_CLOUD_PCD" ]; then
        mine="$(cloud_of_map "$CHOICE_MAP_ID" "$CHOICE_FLOOR" "$NAV_CLOUD_PCD" 2>/dev/null)"
        mine="${mine//$'\r'/}"
        # A record that is missing or unreadable: check_cloud_map's to judge.
        if [ -n "$mine" ] || ! python3 -I -c 'import json,sys; json.load(open(sys.argv[1], encoding="utf-8"))' \
                "${NAV_CLOUD_PCD%.pcd}.json" >/dev/null 2>&1; then
            return 0
        fi
    fi
    # FLOORS (0.0.45): the chosen floor's own cloud beside the map stands in
    # for a NAV_CLOUD_PCD recorded as another map or floor.
    own="$(dirname "$NAV_MAP_YAML")/floor${CHOICE_FLOOR}_localisation_cloud.pcd"
    mine="$(cloud_of_map "$CHOICE_MAP_ID" "$CHOICE_FLOOR" "$own" 2>/dev/null)"
    mine="${mine//$'\r'/}"
    if [ -n "$mine" ]; then
        say "cloud localiser on map $CHOICE_MAP_ID floor $CHOICE_FLOOR's own cloud ($mine)"
        NAV_CLOUD_PCD="$(readlink -f "$mine")"
        return 0
    fi
    say "WARNING: map $CHOICE_MAP_ID floor $CHOICE_FLOOR has no localisation cloud (made before the 3-D localiser, or none was built): localising with AMCL on its 2-D map instead of the cloud localiser" >&2
    loc=amcl
}

# The 3-D finder beside AMCL (nav.launch.py finder_pcd:=, 2026-12-10, "2D
# tracks, 3D finds"): the localisation cloud of the map AMCL runs on, so the
# bridge can have the robot found on the whole survey cloud when the 2-D side
# cannot place it (nav_stack/cloud_finder_node.py). Never a refusal: without
# one the stack is AMCL alone, exactly as before. Sets FINDER_PCD (or empty):
#   * NAV_CLOUD_PCD, when set: if the file exists and -- with a map chosen
#     from the console -- the .json beside it names that map and floor
#     (check_cloud_map's rule, but warned about here, never refused, and a
#     cloud with no .json is not used: nothing says which map it is);
#   * otherwise, with a map chosen from the console: the map's own cloud,
#     floor<N>_localisation_cloud.pcd beside its localisation yaml, when its
#     .json names that map and floor -- what "Use this map" and "Send to
#     robot" bring from the backend for a map made from a scan
#     (robot_bridge/map_sync.py THE LOCALISATION CLOUD, 2026-12-10);
#   * otherwise the newest $NAV_SURVEYS_DIR/*/pipeline/localisation_cloud.pcd
#     whose .json names that map and floor (NAV_SURVEYS_DIR from the process
#     environment, default ~/surveys, where the survey pipeline and
#     make_localisation_cloud.py write it). A Use this map then brings its own
#     cloud with it.
FINDER_PCD=""

# The newest of the .pcd paths given ($3...) whose .json names map $1 floor
# $2, or nothing. Unreadable records and missing files are passed over.
cloud_of_map() {
    python3 -I -c '
import json, os, sys
want = "%s %s" % (sys.argv[1], sys.argv[2])
best = None
for pcd in sys.argv[3:]:
    try:
        with open(pcd[:-4] + ".json", encoding="utf-8") as handle:
            d = json.load(handle)
        if "%s %s" % (d.get("map_id"), d.get("floor_index")) != want or not os.path.isfile(pcd):
            continue
        t = os.path.getmtime(pcd)
    except (OSError, ValueError, AttributeError):
        continue
    if best is None or t > best[0]:
        best = (t, pcd)
print(best[1] if best else "")
' "$@"
}

find_finder_cloud() {
    local found surveys own
    FINDER_PCD=""
    if [ -n "${NAV_CLOUD_PCD:-}" ]; then
        if [ ! -f "$NAV_CLOUD_PCD" ]; then
            say "NAV_CLOUD_PCD ignored for the 3-D finder: no file at '$NAV_CLOUD_PCD' -- AMCL alone." >&2
            return 0
        fi
        if [ -n "${CHOICE_MAP_ID:-}" ]; then
            found="$(cloud_of_map "$CHOICE_MAP_ID" "$CHOICE_FLOOR" "$NAV_CLOUD_PCD" 2>/dev/null)"
            found="${found//$'\r'/}"
            if [ -z "$found" ]; then
                say "WARNING: NAV_CLOUD_PCD ($NAV_CLOUD_PCD) is not recorded as map $CHOICE_MAP_ID floor $CHOICE_FLOOR, the map chosen from the console: no 3-D finder (AMCL alone). Point it at that survey's localisation_cloud.pcd, or empty it." >&2
                return 0
            fi
        fi
        FINDER_PCD="$(readlink -f "$NAV_CLOUD_PCD")"
        say "3-D finder on NAV_CLOUD_PCD: $FINDER_PCD"
        return 0
    fi
    if [ -z "${CHOICE_MAP_ID:-}" ]; then
        say "no 3-D finder: NAV_CLOUD_PCD is empty, and the maps are the env file's (no console choice names a map to look one up for) -- AMCL alone."
        return 0
    fi
    own="$(dirname "$NAV_MAP_YAML")/floor${CHOICE_FLOOR}_localisation_cloud.pcd"
    if [ -f "$own" ]; then
        found="$(cloud_of_map "$CHOICE_MAP_ID" "$CHOICE_FLOOR" "$own" 2>/dev/null)"
        found="${found//$'\r'/}"
        if [ -n "$found" ]; then
            FINDER_PCD="$(readlink -f "$found")"
            say "3-D finder on map $CHOICE_MAP_ID floor $CHOICE_FLOOR's own localisation cloud (sent with the map): $FINDER_PCD"
            return 0
        fi
        say "WARNING: $own is not recorded as map $CHOICE_MAP_ID floor $CHOICE_FLOOR (its .json); not used for the 3-D finder" >&2
    fi
    surveys="${NAV_SURVEYS_DIR:-$HOME/surveys}"
    found="$(cloud_of_map "$CHOICE_MAP_ID" "$CHOICE_FLOOR" "$surveys"/*/pipeline/localisation_cloud.pcd 2>/dev/null)"
    found="${found//$'\r'/}"
    if [ -z "$found" ]; then
        say "no 3-D finder: no localisation cloud for map $CHOICE_MAP_ID floor $CHOICE_FLOOR beside its map or under $surveys -- AMCL alone. scripts/make_localisation_cloud.py makes one from the survey; a map made from a scan gets one from the backend with Use this map."
        return 0
    fi
    FINDER_PCD="$(readlink -f "$found")"
    say "3-D finder on map $CHOICE_MAP_ID floor $CHOICE_FLOOR's localisation cloud: $FINDER_PCD"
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
    # Short flights (nav.launch.py crossings:=, 0.0.59): true keeps reviewed
    # crossing flights out of the live obstacle layers. Empty = the launch
    # default, false.
    if [ -n "${NAV_CROSSINGS:-}" ]; then
        cr="$(printf '%s' "$NAV_CROSSINGS" | tr '[:upper:]' '[:lower:]')"
        case "$cr" in
            true|false|1|0) ;;
            *) refuse "NAV_CROSSINGS must be true or false, not '$NAV_CROSSINGS'" ;;
        esac
        LAUNCH_ARGS+=(crossings:="$cr")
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
    # config/reverse.yaml). Empty = the launch default, false (guide 15 §7.6).
    # Since 2026-11-24 it is a setting of the MPPI tight-space controller
    # FollowPathTight, which the bridge selects in tight spots, so the launch
    # refuses it under RPP (launch_checks.reverse_problem); refused here too,
    # before anything starts, for the reason given for strafe below.
    if [ -n "${NAV_REVERSE:-}" ]; then
        rev="$(printf '%s' "$NAV_REVERSE" | tr '[:upper:]' '[:lower:]')"
        case "$rev" in
            true|false|1|0) ;;
            *) refuse "NAV_REVERSE must be true or false, not '$NAV_REVERSE'" ;;
        esac
        if [ "$rev" = true ] || [ "$rev" = 1 ]; then
            [ "$(printf '%s' "${NAV_CONTROLLER:-mppi}" | tr '[:upper:]' '[:lower:]')" = mppi ] \
                || refuse "NAV_REVERSE=true needs NAV_CONTROLLER=mppi (or empty): reverse belongs to the MPPI tight-space controller; Regulated Pure Pursuit never backs up."
        fi
        LAUNCH_ARGS+=(reverse:="$rev")
    fi
    # Sideways steps (nav.launch.py strafe:=, config/strafe.yaml, 2026-11-24),
    # for the tight-space controller FollowPathTight only since the same day.
    # Empty = the launch default, false. The launch refuses strafe without
    # MPPI or without the obstacle cloud -- the collision monitor's only view
    # beside the body. A launch that fails after the driver has started would
    # restart the unit every 10 s, so the same refusals are made here, exit
    # 78, before anything starts (guide 15 §7.7).
    if [ -n "${NAV_STRAFE:-}" ]; then
        local strafe sctrl soc
        strafe="$(printf '%s' "$NAV_STRAFE" | tr '[:upper:]' '[:lower:]')"
        case "$strafe" in
            true|false|1|0) ;;
            *) refuse "NAV_STRAFE must be true or false, not '$NAV_STRAFE'" ;;
        esac
        if [ "$strafe" = true ] || [ "$strafe" = 1 ]; then
            sctrl="$(printf '%s' "${NAV_CONTROLLER:-mppi}" | tr '[:upper:]' '[:lower:]')"
            soc="$(printf '%s' "${NAV_OBSTACLE_CLOUD:-auto}" | tr '[:upper:]' '[:lower:]')"
            [ "$sctrl" = mppi ] \
                || refuse "NAV_STRAFE=true needs NAV_CONTROLLER=mppi (or empty): Regulated Pure Pursuit cannot step sideways."
            [ "$nav2" = true ] \
                || refuse "NAV_STRAFE=true needs NAV_NAV2=true: only Nav2 steps the robot sideways."
            case "$soc" in
                false|0) refuse "NAV_STRAFE=true needs the obstacle cloud (NAV_OBSTACLE_CLOUD empty, auto or true): it is the collision monitor's only view beside the robot." ;;
            esac
        fi
        LAUNCH_ARGS+=(strafe:="$strafe")
    fi
    # The localiser (nav.launch.py localiser:= / cloud_pcd:=, 2026-12-03).
    # Empty or amcl = AMCL on the 2-D grid, and nothing is added to the launch
    # line, so the stack is exactly as before. cloud = the 3-D localiser
    # (cloud_localiser_node) instead of AMCL, matching the lidar against
    # NAV_CLOUD_PCD: a survey's pipeline/localisation_cloud.pcd (step 6, or
    # scripts/make_localisation_cloud.py). The launch refuses cloud without
    # the file too; refused here first, exit 78, before the driver starts.
    local loc
    loc="$(printf '%s' "${NAV_LOCALISER:-amcl}" | tr '[:upper:]' '[:lower:]')"
    if [ "$loc" = cloud ]; then
        pick_localiser_cloud
    fi
    case "$loc" in
        amcl)
            # AMCL localises on the 2-D map; the cloud, if any, is only the
            # 3-D finder's (find_finder_cloud).
            find_finder_cloud
            [ -z "$FINDER_PCD" ] || LAUNCH_ARGS+=(finder_pcd:="$FINDER_PCD")
            ;;
        cloud)
            check_cloud_map
            LAUNCH_ARGS+=(localiser:=cloud cloud_pcd:="$NAV_CLOUD_PCD")
            ;;
        *) refuse "NAV_LOCALISER must be amcl or cloud, not '$NAV_LOCALISER'" ;;
    esac
    # FLOORS (0.0.45): every floor of the chosen map sits beside its yaml; the
    # 3-D nodes swap floor in place on SET_FLOOR. Nothing is added without a
    # console choice, so such a stack is exactly as before.
    if [ -n "${CHOICE_MAP_ID:-}" ]; then
        LAUNCH_ARGS+=(floor_dir:="$(dirname "$NAV_MAP_YAML")" floor_map_id:="$CHOICE_MAP_ID"
                      floor_index:="$CHOICE_FLOOR")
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
    DRIVER_ARGS=(--ros-args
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
#
# Not counted: the FAST-LIO2 that rebuilds a saved survey's map from its bag
# after Stop & save (survey_pipeline/rebuild.py). It replays a file in its own
# ROS domain and never touches the lidar, and it runs for about as long as the
# survey did: nav must not wait for it. It is told apart by its node name,
# `-r __node:=rebuild_lio_<survey>`, in /proc/<pid>/cmdline. A FAST-LIO2 whose
# pid cannot be listed or read counts, the safe side.
survey_holds_lidar() {
    pgrep -x livox_ros_drive >/dev/null 2>&1 && return 0
    local pids pid
    pids="$(pgrep -x fastlio_mapping 2>/dev/null)" || return 1
    [ -n "$pids" ] || return 0
    for pid in $pids; do
        is_survey_rebuild "$pid" || return 0
    done
    return 1
}

# exit 0 when process $1 is a survey map rebuild's FAST-LIO2 (above).
is_survey_rebuild() {
    tr '\0' '\n' 2>/dev/null < "${PROC_DIR:-/proc}/$1/cmdline" | grep -q '^__node:=rebuild_lio_'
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

ntp_synced() {
    [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ]
}

# The bridge vouches: its clock.ok, refreshed within CLOCK_OK_FRESH_S.
clock_vouched() {
    local mtime age
    [ -f "$NAV_CLOCK_OK_FILE" ] || return 1
    mtime="$(stat -c %Y "$NAV_CLOCK_OK_FILE" 2>/dev/null)" || return 1
    age=$(( $(date +%s) - mtime ))
    [ "$age" -ge -5 ] && [ "$age" -le "$CLOCK_OK_FRESH_S" ]
}

clock_synced() {
    ntp_synced || clock_vouched
}

# Up to $1 seconds for NTP or the bridge. Returns either way: an offline site
# without a bridge never syncs, and the watcher below covers a clock that is
# set after all.
wait_for_clock() {
    local limit="$1" waited=0
    if ntp_synced; then
        return 0
    fi
    if clock_vouched; then
        say "the clock is on the backend's time (the bridge vouches for it: $NAV_CLOCK_OK_FILE)"
        return 0
    fi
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
# The children already sent their SIGINT, " pid pid ": each gets one (header).
INTERRUPTED=" "

# SIGINT to the driver's and the stack's process groups, each once.
interrupt_children() {
    local p
    for p in $DRIVER_PID $STACK_PID; do
        case "$INTERRUPTED" in *" $p "*) continue ;; esac
        INTERRUPTED="$INTERRUPTED$p "
        kill -INT -- "-$p" 2>/dev/null
    done
}

on_stop() {
    STOPPING=true
    interrupt_children
    [ -n "$WATCH_PID" ] && kill -TERM -- "-$WATCH_PID" 2>/dev/null
    [ -n "$PAUSE_PID" ] && kill -TERM -- "-$PAUSE_PID" 2>/dev/null
}

children_alive() {
    { [ -n "$DRIVER_PID" ] && kill -0 "$DRIVER_PID" 2>/dev/null; } ||
        { [ -n "$STACK_PID" ] && kill -0 "$STACK_PID" 2>/dev/null; }
}

# After interrupt_children: wait for the driver and the stack to exit, giving
# them STOP_GRACE_S, then SIGTERM to whatever is left, then SIGKILL (header).
# Polls rather than a bare `wait`, which waits for ever on a child that never
# exits -- the 2026-12-09 hang.
reap_children() {
    local waited=0 limit="$STOP_GRACE_S" sig p
    for sig in TERM KILL; do
        while children_alive && [ "$waited" -lt "$limit" ]; do
            sleep 1 &
            wait $! 2>/dev/null
            waited=$((waited + 1))
        done
        children_alive || return 0
        for p in $DRIVER_PID $STACK_PID; do
            kill -0 "$p" 2>/dev/null || continue
            echo "nav_service: pid $p still running ${waited} s after the stop; sending SIG$sig" >&2
            kill "-$sig" -- "-$p" 2>/dev/null
        done
        limit=$((waited + STOP_TERM_S))
    done
    while children_alive && [ "$waited" -lt "$limit" ]; do
        sleep 1 &
        wait $! 2>/dev/null
        waited=$((waited + 1))
    done
    if children_alive; then
        echo "nav_service: a child survived SIGKILL; leaving it to systemd" >&2
    fi
}

# A survey asked for the lidar: SIGINT to the driver and the stack, as a stop
# does, the watchers down, and wait until both children are gone. The unit
# stays up; main() waits in yield_lidar and starts both again afterwards.
stop_for_survey() {
    local p
    interrupt_children
    for p in $WATCH_PID $PAUSE_PID; do
        kill -TERM -- "-$p" 2>/dev/null
    done
    reap_children
    INTERRUPTED=" "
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

    # The env file, then the console's map choice over it (header). With a
    # choice the env file may be missing: its other settings are optional.
    if [ -f "$NAV_ENV_FILE" ] || [ ! -f "$NAV_MAP_CHOICE_FILE" ]; then
        load_env_file "$NAV_ENV_FILE"
    else
        say "no env file at $NAV_ENV_FILE: the launch file's defaults, and the map chosen from the console"
    fi
    load_map_choice
    if [ -z "${NAV_MAP_YAML:-}" ]; then
        if [ "$dry_run" = true ]; then
            say "env file $NAV_ENV_FILE"
            say "no map yet (no NAV_MAP_YAML, no $NAV_MAP_CHOICE_FILE): would run nothing until one is chosen from the console (Use this map), then start on it"
            exit 0
        fi
        wait_for_map
    fi
    build_commands

    if [ "$dry_run" = true ]; then
        say "env file $NAV_ENV_FILE"
        say "would run: $DRIVER_NODE ${DRIVER_ARGS[*]}"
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
    [ -x "$DRIVER_NODE" ] || refuse "no Mid-360S driver at $DRIVER_NODE -- build livox_ws first (guide 11)"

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
    start_logged driver.log "$DRIVER_NODE" "${DRIVER_ARGS[@]}"
    DRIVER_PID=$!
    watch_pause &
    PAUSE_PID=$!

    # As nav_up.sh: give the driver a few seconds before the stack subscribes.
    # Backgrounded so a stop during the wait is handled at once.
    sleep "$SETTLE" &
    wait $! 2>/dev/null
    if [ "$STOPPING" = true ]; then
        reap_children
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
            # Once more first: a stop that landed while a child or a watcher
            # was being started missed it. on_stop signals only what it missed.
            on_stop
            reap_children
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
            reap_children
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
