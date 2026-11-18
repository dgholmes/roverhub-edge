#!/usr/bin/env bash
#
# Everything that silently breaks between sessions, checked in one go.
#
#   roverhub-edge/scripts/preflight.sh
#
# RUN THIS ON THE DEV MACHINE before a hardware session, and after any firmware
# or SDK change. Read-only throughout: it installs nothing, restarts nothing,
# and commands no robot.
#
# Exit 0 only if everything is clean. Non-zero lists what to look at.
#
# WHY. On 2026-10-16 both edge devices lost all low-level telemetry -- battery,
# IMU, all 16 motors -- because the robots' firmware was updated and the
# devices' dds_middleware_python wheel no longer matched its message
# definitions. CycloneDDS refuses that match WITHOUT LOGGING ANYTHING, the
# cameras kept working, and check_edge_sync.sh reported both devices perfectly
# in sync the whole time. Nothing we had could see it. Checks 1-4 are
# that day turned into a command; see
# docs/audit/2026-10-16-dds-type-mismatch-and-firmware-skew.md.
#
# Check 5 is 2026-11-18: rover-jetson's WiFi stalled for seconds at a time while
# `iw` said power save was off, because the Realtek driver dozes behind a switch
# of its own. It dropped MQTT and fired the cloud-loss policy. See
# docs/audit/2026-11-18-jetson-wifi-stalls.md.

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_EDGE="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$LOCAL_EDGE/.." && pwd)"

JETSON_HOST="${EDGE_HOST_01:-10.0.12.116}"
PI_HOST="${EDGE_HOST_02:-10.0.12.4}"

# check_robot_firmware.py needs paho-mqtt. The backend venv has it on both
# layouts; override with PAHO_PYTHON if yours lives elsewhere.
if [ -n "${PAHO_PYTHON:-}" ]; then
    PY="$PAHO_PYTHON"
elif [ -x "$REPO_ROOT/roverhub-backend/.venv/Scripts/python.exe" ]; then
    PY="$REPO_ROOT/roverhub-backend/.venv/Scripts/python.exe"
elif [ -x "$REPO_ROOT/roverhub-backend/.venv/bin/python" ]; then
    PY="$REPO_ROOT/roverhub-backend/.venv/bin/python"
else
    PY=""
fi

FAILED=()

_banner() {
    echo
    echo "=============================================================="
    echo "  $1"
    echo "=============================================================="
}

# --- 1: is there a newer SDK, and did its bundled wheel move? ---------------
_banner "1/5  Upstream SDK and bundled DDS middleware"
if bash "$SCRIPT_DIR/check_sdk_update.sh"; then
    :
else
    # Exit 1 here means "behind upstream", which is information, not breakage --
    # an SDK bump is a deliberate act. It only becomes urgent when the bundled
    # wheel version changed, which that script flags loudly in its own output.
    FAILED+=("SDK: behind upstream -- read whether the bundled wheel version moved")
fi

# --- 2 and 3: can each device actually read its robot? ----------------------
for pair in "Jetson:$JETSON_HOST" "Pi:$PI_HOST"; do
    label="${pair%%:*}"
    host="${pair##*:}"
    _banner "$([ "$label" = "Jetson" ] && echo 2 || echo 3)/5  $label ($host) SDK runtime"
    if EDGE_HOST="$host" bash "$SCRIPT_DIR/check_device_sdk_runtime.sh"; then
        :
    else
        FAILED+=("$label: no low-level telemetry -- see its verdict above")
    fi
done

# --- 4: has either robot's firmware moved under us? -------------------------
_banner "4/5  Robot firmware fingerprints"
if [ -z "$PY" ]; then
    echo "  SKIPPED: no interpreter with paho-mqtt found."
    echo "           Set PAHO_PYTHON=/path/to/python, or create roverhub-backend/.venv."
    FAILED+=("firmware: check skipped, no paho-mqtt interpreter")
elif "$PY" "$SCRIPT_DIR/check_robot_firmware.py"; then
    :
else
    FAILED+=("firmware: fingerprint drift -- the robots changed under us")
fi

# --- 5: will each device's WiFi stay awake, now and after a reboot? ---------
for pair in "Jetson:$JETSON_HOST" "Pi:$PI_HOST"; do
    label="${pair%%:*}"
    host="${pair##*:}"
    _banner "5/5  $label ($host) WiFi power saving"
    EDGE_HOST="$host" bash "$SCRIPT_DIR/check_wifi_power.sh"
    case $? in
        0) ;;
        2) FAILED+=("$label: WiFi check could not run -- device unreachable") ;;
        *) FAILED+=("$label: WiFi power saving is on, or will be after a reboot -- expect stalls and dropped MQTT") ;;
    esac
done

# --- summary ----------------------------------------------------------------
_banner "Summary"
if [ ${#FAILED[@]} -eq 0 ]; then
    echo "  All clear. Devices and robots agree, and the SDK pin is current."
    echo
    exit 0
fi

echo "  ${#FAILED[@]} thing(s) to look at:"
echo
for item in "${FAILED[@]}"; do
    echo "    - $item"
done
cat <<'EOF'

  Reading these together matters more than any one of them:

    * Firmware drift ALONE is the early warning -- the robots moved, the
      devices have not noticed yet, and low-level telemetry is about to go
      silent without an error.
    * Firmware drift PLUS a device with no telemetry is the failure already
      happening. Find the SDK release whose bundled wheel matches the new
      firmware, install the .deb and the wheel together on EVERY device, and
      re-baseline once both read a healthy rate.
    * A device with no telemetry and NO firmware drift is something else
      entirely -- a down link, or a stopped robot app. Its own verdict says
      which; do not reach for a version mismatch.
EOF
echo
exit 1
