#!/usr/bin/env bash
# How hard the nav stack and perception work the device, for N seconds.
#
#   scripts/measure_nav_load.sh          # 30 s
#   scripts/measure_nav_load.sh 60       # 60 s
#
# RUN ON THE DEVICE, with whatever you want measured already running (nav_up.sh,
# the bridge, perception). Prints a table -- CPU and resident memory per
# process, the whole machine's CPU and free memory, and the rates of
# /livox/lidar and /scan over the same window -- and appends it, timestamped, to
# ~/nav_logs/load.log so runs can be compared (obstacle_cloud off vs on, with
# and without perception).
#
# CPU % is per core, as top shows it: 100 = one core flat out. It is the change
# in each process's utime + stime over the window (/proc/<pid>/stat), so it is an
# average, not a peak. Processes are found by exact name, as the kernel keeps it
# (truncated to 15 characters: livox_ros_drive, controller_serv ...); the bridge,
# perception and go2rtc by their systemd unit's main PID; the bridge's two
# children (nav relay, /joy publisher) by their script name. A process that
# restarted during the window (cloud_to_scan respawns) is flagged.
#
# READ-ONLY: it starts, stops and commands nothing. The two rate measurements
# are `ros2 topic hz` processes it runs for the window; their own CPU is shown
# on its own line so it can be discounted. Never `pkill -f` (guide 15 §8).
#
# For tests: MEASURE_LIB=1 source scripts/measure_nav_load.sh  loads the
# parsing functions and returns without measuring anything.
set -u
set -o pipefail

USAGE="usage: measure_nav_load.sh [seconds]   (default 30)"
LOGS="$HOME/nav_logs"
DDS_XML="$HOME/.config/roverhub/cyclonedds.xml"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

# Exact process names (comm), as nav_up.sh / nav.launch.py start them.
NAV_NAMES=(livox_ros_drive cloud_to_scan scan_restamp odom_tf map_server amcl
           lifecycle_manag static_transfor controller_serv planner_server
           smoother_server behavior_server bt_navigator waypoint_follow
           velocity_smooth collision_monit ros2 go2rtc)
# systemd units whose main process is a generic `python`.
UNITS=(roverhub-bridge roverhub-perception)
# Children of the bridge, by script name (bracketed so pgrep never matches a
# command line that merely contains the pattern).
CHILDREN=("[n]av_relay_process.py" "[j]oy_publisher_process.py")

# ---- parsing (pure; tested with canned input) -------------------------------------

# A /proc/<pid>/stat line -> "utime+stime" in clock ticks. The name field is in
# parentheses and may contain spaces, so count fields after the LAST ')':
# state is field 3, utime 14, stime 15.
stat_ticks() { sed 's/.*) //' | awk '{ print $12 + $13 }'; }

# /proc/<pid>/status -> VmRSS in kB (0 for a kernel thread or a vanished pid).
status_rss_kb() { awk '/^VmRSS:/ { print $2; found = 1 } END { if (!found) print 0 }'; }

# The aggregate "cpu" line of /proc/stat -> "busy total" in ticks.
cpu_busy_total() {
    awk '$1 == "cpu" { t = 0; for (i = 2; i <= NF; i++) t += $i;
                       idle = $5 + $6; print t - idle, t }'
}

# /proc/meminfo -> "total_mb available_mb swap_used_mb".
meminfo_mb() {
    awk '/^MemTotal:/ { t = $2 } /^MemAvailable:/ { a = $2 } /^MemFree:/ { f = $2 }
         /^SwapTotal:/ { st = $2 } /^SwapFree:/ { sf = $2 }
         END { if (a == "") a = f    # no MemAvailable before Linux 3.14
               printf "%d %d %d\n", t / 1024, a / 1024, (st - sf) / 1024 }'
}

# CPU % per core from a tick delta: cpu_pct DELTA_TICKS SECONDS CLK_TCK
cpu_pct() { awk -v d="$1" -v s="$2" -v hz="$3" 'BEGIN { printf "%.1f\n", (s > 0 && hz > 0) ? 100 * d / (s * hz) : 0 }'; }

# The last "average rate: X" of `ros2 topic hz` -> X, or nothing.
hz_rate() { sed -n 's/^[[:space:]]*average rate:[[:space:]]*\([0-9.eE+-]*\).*/\1/p' | tail -n 1; }

# "label pid" lines on stdin, minus any pid in the space-separated list $1.
without_pids() { awk -v ex=" $1 " 'index(ex, " " $2 " ") == 0'; }

# Two snapshots of "label pid ticks" lines (same pids, same order; "-" for a pid
# that could not be read) -> "label pid ticks_gained", or "-" if gone at either end.
delta() { paste -d' ' "$1" "$2" | awk '{ if ($3 != "-" && $6 != "-" && $2 == $5) print $1, $2, $6 - $3; else print $1, $2, "-" }'; }

# One table row: row NAME PIDS CPU RSS_KB NOTE
row() { awk -v n="$1" -v p="$2" -v c="$3" -v r="$4" -v note="${5:-}" \
            'BEGIN { printf "  %-22s %4s %7s %8.1f  %s\n", n, p, c, r / 1024, note }'; }

if [ "${MEASURE_LIB:-0}" = 1 ]; then
    return 0 2>/dev/null || exit 0
fi

# ---- arguments ----------------------------------------------------------------------
SECONDS_N=30
if [ $# -gt 1 ]; then echo "$USAGE" >&2; exit 2; fi
if [ $# -eq 1 ]; then
    case "$1" in
        -h|--help) echo "$USAGE"; exit 0 ;;
    esac
    if ! [[ "$1" =~ ^[1-9][0-9]*$ ]]; then
        echo "$USAGE   ('$1' is not a whole number of seconds)" >&2; exit 2
    fi
    SECONDS_N="$1"
fi
if [ ! -r /proc/stat ]; then
    echo "measure_nav_load: no /proc/stat -- run this on the device" >&2; exit 1
fi
CLK_TCK="$(getconf CLK_TCK 2>/dev/null || echo 100)"

ticks_of() { [ -r "/proc/$1/stat" ] && stat_ticks <"/proc/$1/stat"; }
rss_of() { if [ -r "/proc/$1/status" ]; then status_rss_kb <"/proc/$1/status"; else echo 0; fi; }

# Every tracked process as "label pid" lines.
discover() {
    local name unit pid pattern
    for name in "${NAV_NAMES[@]}"; do
        for pid in $(pgrep -x "$name" 2>/dev/null); do echo "$name $pid"; done
    done
    for unit in "${UNITS[@]}"; do
        pid="$(systemctl show -p MainPID --value "$unit" 2>/dev/null)"
        [ -n "$pid" ] && [ "$pid" != 0 ] && echo "${unit#roverhub-} $pid"
    done
    for pattern in "${CHILDREN[@]}"; do
        for pid in $(pgrep -f "$pattern" 2>/dev/null); do
            name="${pattern//[\[\]]/}"
            echo "${name%.py} $pid"
        done
    done
}

# ---- the rates, over the same window, in the background --------------------------------
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
HZ_PIDS=()
if [ -f "$ROS_SETUP" ]; then
    set +u
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    set -u
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PYTHONUNBUFFERED=1
    [ -f "$DDS_XML" ] && export CYCLONEDDS_URI="file://$DDS_XML"
    for t in /livox/lidar /scan; do
        # Two seconds longer than the window, so they are still alive (and
        # their own CPU readable) when the window closes.
        timeout -s INT -k 3 "$((SECONDS_N + 2))" ros2 topic hz "$t" >"$TMP/hz${t//\//_}" 2>&1 &
        HZ_PIDS+=("$!")
    done
fi

# ---- sample -----------------------------------------------------------------------------
# Start ticks AFTER the hz processes exist, so their start-up is not charged to
# anything tracked; settle one second so their own pids can be found.
sleep 1
# The hz processes (timeout and the ros2 under it) are this script's own: they
# are named `ros2` like the launch wrapper, so they are kept out of the table.
HZ_TREE=" "
for p in "${HZ_PIDS[@]}"; do HZ_TREE+="$p $(pgrep -P "$p" 2>/dev/null | tr '\n' ' ')"; done
tracked() { discover | without_pids "$HZ_TREE" | sort -u; }
tracked >"$TMP/procs0"
# snap FILE: "label pid ticks" for every "label pid" line of FILE. One quick
# pass, the same at both ends, so each pid's interval is the wall-clock one.
# A pid gone by then reads "-", so every line keeps three fields.
snap() {
    local label pid t
    while read -r label pid; do
        t="$(ticks_of "$pid")"
        echo "$label $pid ${t:--}"
    done <"$1"
}
for p in $HZ_TREE; do echo hz "$p"; done >"$TMP/hzprocs"

w0="$(date +%s.%N)"
snap "$TMP/procs0" >"$TMP/t0"
snap "$TMP/hzprocs" >"$TMP/hz0"
read -r busy0 total0 < <(cpu_busy_total </proc/stat)

sleep "$SECONDS_N"

w1="$(date +%s.%N)"
snap "$TMP/procs0" >"$TMP/t1"
snap "$TMP/hzprocs" >"$TMP/hz1"
read -r busy1 total1 < <(cpu_busy_total </proc/stat)
ELAPSED="$(awk -v a="$w0" -v b="$w1" 'BEGIN { printf "%.3f", b - a }')"

delta "$TMP/t0" "$TMP/t1" >"$TMP/d"

tracked >"$TMP/procs1"
: >"$TMP/rows"
for label in $(cut -d' ' -f1 "$TMP/procs0" "$TMP/procs1" | sort -u); do
    dticks=0; rss=0; n=0; note=""
    while read -r l pid d; do
        [ "$l" = "$label" ] || continue
        if [ "$d" = - ]; then note="restarted"; continue; fi
        dticks=$((dticks + d)); rss=$((rss + $(rss_of "$pid"))); n=$((n + 1))
    done <"$TMP/d"
    # a pid that appeared during the window: counted from zero would overstate
    # it, so only its memory is shown and the row is flagged
    while read -r l pid; do
        [ "$l" = "$label" ] || continue
        grep -q "^$label $pid " "$TMP/t0" && continue
        note="restarted"; rss=$((rss + $(rss_of "$pid"))); n=$((n + 1))
    done <"$TMP/procs1"
    echo "$label $n $(cpu_pct "$dticks" "$ELAPSED" "$CLK_TCK") $rss $note" >>"$TMP/rows"
done
hz_ticks="$(delta "$TMP/hz0" "$TMP/hz1" | awk '$3 != "-" { s += $3 } END { print s + 0 }')"
for p in "${HZ_PIDS[@]}"; do wait "$p" 2>/dev/null; done

# ---- report --------------------------------------------------------------------------------
NCPU="$(nproc 2>/dev/null || echo '?')"
read -r mem_total mem_avail swap_used < <(meminfo_mb </proc/meminfo)
{
    echo "measure_nav_load: $(hostname) $(date -Iseconds), ${ELAPSED} s, ${NCPU} cores"
    printf '  %-22s %4s %7s %8s\n' process pids "cpu %" "rss MB"
    sort -k3 -g -r "$TMP/rows" | while read -r label n cpu rss note; do
        row "$label" "$n" "$cpu" "$rss" "$note"
    done
    [ "${#HZ_PIDS[@]}" -gt 0 ] && \
        row "(this script's hz)" "${#HZ_PIDS[@]}" "$(cpu_pct "$hz_ticks" "$ELAPSED" "$CLK_TCK")" 0 "discount this"
    awk -v b="$((busy1 - busy0))" -v t="$((total1 - total0))" -v n="$NCPU" \
        'BEGIN { printf "  machine CPU busy       %.1f %% of all %s cores\n", (t > 0 ? 100 * b / t : 0), n }'
    echo "  memory                 ${mem_avail} MB available of ${mem_total} MB, swap used ${swap_used} MB"
    if [ "${#HZ_PIDS[@]}" -gt 0 ]; then
        for t in /livox/lidar /scan; do
            r="$(hz_rate <"$TMP/hz${t//\//_}")"
            if [ -n "$r" ]; then r="$(printf '%.2f Hz' "$r")"; else r="no messages"; fi
            printf '  %-22s %s\n' "$t" "$r"
        done
    else
        echo "  rates                  not measured: no $ROS_SETUP"
    fi
} | tee "$TMP/report"

mkdir -p "$LOGS"
{ cat "$TMP/report"; echo; } >>"$LOGS/load.log"
echo "(appended to $LOGS/load.log)"
