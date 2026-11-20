#!/bin/bash
# The survey's OPTIONAL camera recording: a second bag beside the lidar bag, for
# colouring the map offline (docs/superpowers/specs/2026-11-12-camera-sources-design.md
# section 4.2, phase P3). OFF by default. The lidar survey never depends on it:
#
#   * it is a separate `ros2 bag record` process writing its own bag,
#     ~/bags/room_<stamp>_cameras, so the lidar bag is the same file it was
#     before cameras existed, whatever happens here;
#   * start.sh calls it only after the driver, the lidar bag and FAST-LIO2 are
#     running, and ignores its exit status;
#   * a camera topic that is missing or silent only warns: `ros2 bag record`
#     waits for a named topic that is not there yet, it does not fail;
#   * it runs at the lowest CPU and disk priority (`nice -n 19`, `ionice -c 3`
#     where available: camera_low_priority), so it never starves FAST-LIO2.
#     The lidar bag and FAST-LIO2 in start.sh stay at normal priority.
#
#   camera_bag.sh start STAMP SET   SET = off | front | front+depth
#                                    (into CAM_BAG_OUT when set, as start.sh
#                                    does for a survey from the console)
#   camera_bag.sh stop               (stop.sh calls this)
#   camera_bag.sh status
#
# The sets, with what they cost (measured on rover-jetson 2026-11-16, see the
# design doc section 1 and guide 12 section 7.1):
#   front        /camera/camera0/image_compressed: 1920x1080 JPEG at 57 Hz,
#                ~455 MB of bag per minute, ~3 % of one core, every frame kept
#   front+depth  that, plus camera2's colour (640x480 JPEG), 16UC1 depth and
#                camera_info: ~1.2 GB per minute, ~10 % of one core, ~7 % of
#                depth frames lost whole. Opt-in only.
#   (The lidar bag is ~3 MB/s. Never add more: all six image topics at once
#   lost >90 % of every stream.)
#
# Default SET: `off`, unless NAV_CAMERA_SOURCES (the one camera switch, design
# section 0.1) names `robot`, in which case `front`. `external` cameras are not
# recorded here yet.
#
# Sourced with CAMERA_BAG_LIB=1 it defines its functions and returns (the tests).

D=${D:-${SURVEY_RUN_DIR:-/tmp/survey}}

camera_topics() {   # camera_topics SET -> one topic per line; status 2 on an unknown SET
    case "$1" in
        off) ;;
        front)
            echo /camera/camera0/image_compressed ;;
        front+depth)
            echo /camera/camera0/image_compressed
            echo /camera/camera2/image_compressed
            echo /camera/camera2/image_depth
            echo /camera/camera2/camera_info ;;
        *) return 2 ;;
    esac
}

camera_set_default() {   # from NAV_CAMERA_SOURCES (off | robot | external | robot,external)
    case ",${NAV_CAMERA_SOURCES:-off}," in
        *,robot,*) echo front ;;
        *) echo off ;;
    esac
}

camera_qos_yaml() {   # camera_qos_yaml TOPIC... -> rosbag2 QoS overrides
    # The robot publishes images BEST_EFFORT: a reliable reader never matches and
    # records nothing on a healthy link. camera_info is the exception: the robot
    # latches it (RELIABLE + TRANSIENT_LOCAL, depth 1, `ros2 topic info -v`
    # 2026-11-16) and sends it once, so only a transient-local reader gets it.
    local t
    for t in "$@"; do
        case "$t" in
            */camera_info)
                echo "$t: {history: keep_last, depth: 1, reliability: reliable, durability: transient_local}" ;;
            *)
                echo "$t: {history: keep_last, depth: 10, reliability: best_effort, durability: volatile}" ;;
        esac
    done
}

camera_dds_uri() {   # the robot-link CycloneDDS config, if setup_dds_env.sh wrote one
    # Its 8 MiB receive buffer and 32 defrag slots are what kept depth frames
    # whole in the 2026-11-16 measurements. Without it the recorder still runs,
    # on default discovery like the rest of the survey, and may lose large frames.
    local f
    for f in "$HOME/.config/roverhub/cyclonedds.xml" /etc/roverhub/cyclonedds.xml; do
        [ -r "$f" ] && { echo "file://$f"; return 0; }
    done
    return 1
}

camera_low_priority() {   # the words to run the recorder under: lowest CPU and disk priority
    # The cameras are the optional extra; FAST-LIO2 and the lidar bag are the
    # survey. On 2026-11-18 a front-camera survey wrote 16 GB beside a FAST-LIO2
    # that starved and drifted (survey_pipeline/rebuild.py, guide 17). So the
    # camera recorder yields: `nice -n 19` for the CPU and, where ionice exists
    # and is allowed, `ionice -c 3` (idle: it writes only when the disk is
    # otherwise idle; no root needed for one's own processes). Each execs the
    # next, so `$!` after `nohup` is still the recorder's own pid. Without
    # ionice (or nice) the recorder simply runs without it.
    local words=""
    command -v nice >/dev/null 2>&1 && words="nice -n 19"
    if command -v ionice >/dev/null 2>&1 && ionice -c 3 true >/dev/null 2>&1; then
        words="${words:+$words }ionice -c 3"
    fi
    echo "$words"
}

[ "${CAMERA_BAG_LIB:-0}" = "1" ] && return 0

cam_bag_dir() {   # where this survey's camera bag is (start.sh wrote it), or the stamp's name
    cat "$D/cam_bag_path" 2>/dev/null || echo "$HOME/bags/room_$(cat "$D/stamp")_cameras"
}

cam_start() {
    local stamp="$1" set="$2" topics t uri missing=0
    local out="${CAM_BAG_OUT:-$HOME/bags/room_${stamp}_cameras}"
    topics=$(camera_topics "$set") || { echo "cameras: unknown set '$set' (off | front | front+depth); not recording cameras"; return 0; }
    if [ -z "$topics" ]; then echo "cameras: off (lidar only)"; return 0; fi
    local present
    present=$(timeout 10 ros2 topic list 2>/dev/null)
    for t in $topics; do
        if ! printf '%s\n' "$present" | grep -qx "$t"; then
            echo "cameras: WARNING: $t is not on the graph now; recording it anyway in case it appears"
            missing=$((missing + 1))
        fi
    done
    # shellcheck disable=SC2086  # one topic per word
    camera_qos_yaml $topics > "$D/camera_qos.yaml"
    if uri=$(camera_dds_uri); then
        export CYCLONEDDS_URI="$uri"
    else
        echo "cameras: WARNING: no robot-link DDS config (run scripts/setup_dds_env.sh once); large frames may drop"
    fi
    # shellcheck disable=SC2086  # one topic per word; the priority words likewise
    nohup $(camera_low_priority) ros2 bag record -s mcap --qos-profile-overrides-path "$D/camera_qos.yaml" \
        $topics -o "$out" > "$D/cam_bag.log" 2>&1 &
    # nohup, nice and ionice each exec the next: this is the recorder's pid.
    echo $! > "$D/cam_bag.pid"
    sleep "${CAMERA_BAG_SETTLE_S:-3}"
    if kill -0 "$(cat "$D/cam_bag.pid")" 2>/dev/null; then
        echo "cameras: recording $set ($(echo $topics | wc -w) topics, $missing missing now) to $out"
    else
        echo "cameras: WARNING: the camera recorder exited (see $D/cam_bag.log); the lidar survey carries on"
        rm -f "$D/cam_bag.pid"
    fi
    return 0
}

cam_stop() {
    [ -f "$D/cam_bag.pid" ] || return 0
    local pid i
    pid=$(cat "$D/cam_bag.pid")
    # SIGINT, not KILL: the bag only writes a valid mcap footer on a clean stop.
    kill -INT "$pid" 2>/dev/null
    for i in $(seq 1 10); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    kill -0 "$pid" 2>/dev/null && echo "cameras: WARNING: the camera recorder is still running (pid $pid)"
    rm -f "$D/cam_bag.pid"
    echo "=== camera bag ==="
    timeout 30 ros2 bag info "$(cam_bag_dir)" 2>&1 | grep -E "Duration|Messages|Topic" | head -8
    return 0
}

cam_status() {
    [ -f "$D/cam_bag.pid" ] || { echo "cameras: not recording"; return 0; }
    echo "cameras: $(du -sh "$(cam_bag_dir)" 2>/dev/null | cut -f1)"
}

case "${1:-}" in
    start) . "$D/env.sh"; cam_start "${2:?stamp}" "${3:-$(camera_set_default)}" ;;
    stop) . "$D/env.sh"; cam_stop ;;
    status) . "$D/env.sh"; cam_status ;;
    *) echo "usage: camera_bag.sh start STAMP [off|front|front+depth] | stop | status" >&2; exit 2 ;;
esac
