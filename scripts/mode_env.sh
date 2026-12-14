# Sourced, never run: the robot's connection mode (cloud or dev) for a start
# script. scripts/start_bridge.sh and perception/start_perception.sh source this
# and call
#
#   roverhub_load_mode <robot_bridge dir> [--no-env-check]
#
# which exports the live mode's settings, then ROVERHUB_MODE=<mode>, into the
# caller's environment. The program the caller then execs reads its own .env
# with load_dotenv(), which never overrides a variable that is already set, so
# the mode's values win. Design: docs/superpowers/specs/
# 2026-12-13-robot-connection-modes-design.md (root repo) section 5.1.
#
# A mode is one word, `dev` or `cloud`, in ${ROVERHUB_MODE_FILE:-/etc/roverhub/mode}
# (written only by `roverhub-mode`), and the settings that differ between the
# two modes live beside the bridge's .env in mode-dev.env and mode-cloud.env:
# CLOUD_MQTT_URL, CLOUD_API_URL, CLOUD_API_KEY and VIDEO_STREAM_HOST.
#
# Returns non-zero, with the reason on stderr (the journal), when:
#   * the mode word is neither dev nor cloud;
#   * the live mode's file is missing;
#   * robot_bridge/.env still sets one of the four settings (skipped with
#     --no-env-check, for perception, whose exported values win anyway).
# A device that was never moved over -- no mode word and neither mode file --
# runs on .env exactly as before, with one warning: otherwise every device
# would crash-loop the moment update_edge.sh shipped this file.
#
# The mode file is sourced as shell (set -a), so roverhub-mode writes every
# value single-quoted. Its stderr is discarded while it is sourced: a broken
# line would otherwise print part of a value, possibly the key, to the journal.

ROVERHUB_MODE_SETTINGS="CLOUD_MQTT_URL CLOUD_API_URL CLOUD_API_KEY VIDEO_STREAM_HOST"

# The mode word: the first line of the mode file with every blank removed, or
# nothing when the file is absent or empty.
roverhub_mode_word() {
    local mode_file="${ROVERHUB_MODE_FILE:-/etc/roverhub/mode}"
    [ -f "$mode_file" ] || return 0
    head -n 1 "$mode_file" 2>/dev/null | tr -d '[:space:]'
}

# The names of the four settings an env file still assigns (uncommented),
# one per line. Prints names only, never a value.
roverhub_mode_settings_in() {
    local file="$1" name
    [ -f "$file" ] || return 0
    for name in $ROVERHUB_MODE_SETTINGS; do
        if grep -qE "^[[:space:]]*(export[[:space:]]+)?${name}[[:space:]]*=" "$file"; then
            echo "$name"
        fi
    done
}

roverhub_load_mode() {
    local bridge_dir="${1:?roverhub_load_mode: bridge dir}"
    local env_check=1
    [ "${2:-}" = "--no-env-check" ] && env_check=""
    local mode_file="${ROVERHUB_MODE_FILE:-/etc/roverhub/mode}"
    local dev_file="$bridge_dir/mode-dev.env"
    local cloud_file="$bridge_dir/mode-cloud.env"
    local mode live left

    if [ ! -f "$mode_file" ] && [ ! -f "$dev_file" ] && [ ! -f "$cloud_file" ]; then
        echo "roverhub mode: no connection mode yet; running on .env -- run roverhub-mode init" >&2
        return 0
    fi

    mode="$(roverhub_mode_word)"
    if [ -z "$mode" ]; then
        if [ -f "$dev_file" ]; then
            mode=dev
        else
            echo "roverhub mode: REFUSED: no mode in $mode_file and no $dev_file to default to -- run roverhub-mode dev or cloud" >&2
            return 1
        fi
    fi
    case "$mode" in
        dev|cloud) ;;
        *)
            echo "roverhub mode: REFUSED: unknown mode '$mode' in $mode_file (dev or cloud)" >&2
            return 1
            ;;
    esac

    live="$bridge_dir/mode-$mode.env"
    if [ ! -f "$live" ]; then
        echo "roverhub mode: REFUSED: mode is $mode but $live is missing" >&2
        return 1
    fi

    if [ -n "$env_check" ]; then
        left="$(roverhub_mode_settings_in "$bridge_dir/.env" | tr '\n' ' ')"
        if [ -n "$left" ]; then
            echo "roverhub mode: REFUSED: $bridge_dir/.env still sets ${left}-- they belong in mode-dev.env / mode-cloud.env only (roverhub-mode init moves them)" >&2
            return 1
        fi
    fi

    set -a
    # shellcheck disable=SC1090
    if ! . "$live" 2>/dev/null; then
        set +a
        echo "roverhub mode: REFUSED: $live could not be read as KEY='value' lines" >&2
        return 1
    fi
    set +a
    export ROVERHUB_MODE="$mode"
    echo "roverhub mode: $mode ($live)" >&2
    return 0
}
