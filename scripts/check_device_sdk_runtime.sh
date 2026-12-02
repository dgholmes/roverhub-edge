#!/usr/bin/env bash
#
# Can this edge device actually talk to the robot on the other end of its cable?
#
#   roverhub-edge/scripts/check_device_sdk_runtime.sh                      # Jetson
#   EDGE_HOST=10.0.12.4 roverhub-edge/scripts/check_device_sdk_runtime.sh  # the Pi
#
# RUN THIS ON YOUR DEV MACHINE. It SSHes to the device. Read-only: it installs
# nothing and restarts nothing, so it is safe against a live bridge.
#
# Overridable: EDGE_USER, EDGE_HOST, EDGE_PATH, EDGE_VENV, SECONDS_TO_LISTEN.
#
# WHY THIS EXISTS, AND WHY check_edge_sync.sh IS NOT ENOUGH.
#
# check_edge_sync.sh proves a device runs the same *source* as this repo. It
# says nothing about the SDK *runtime*, and the runtime is the part that fails
# silently:
#
#   * dds_middleware_python is NOT in requirements.txt. It is hand-installed
#     from the vendored wheel per guide 06/08, and update_edge.sh never touches
#     it -- so a device's wheel version drifts away from the pin invisibly.
#   * The wheel compiles in the dobotmh4 message definitions. A robot whose
#     firmware was built against different definitions advertises a different
#     XTypes type hash, and CycloneDDS then refuses to match the subscription
#     WITHOUT LOGGING ANYTHING. Discovery succeeds; zero samples arrive; the
#     bridge reports dds_connected false with a null battery and no error.
#   * Cameras keep working through all of this, because their definitions still
#     agree. So "video is fine" is not evidence that DDS is fine.
#
# On 2026-10-16 that combination cost most of a day: the Pi was wired to a
# second Dobot on newer firmware, and nothing in the stack said so. This script
# is that day, compressed into one command. See
# docs/guides/09-multi-device-operation.md section 3.1.

set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-~/roverhub/roverhub-edge}"
EDGE_VENV="${EDGE_VENV:-~/roverhub/roverhub-edge/robot_bridge/.venv}"
SECONDS_TO_LISTEN="${SECONDS_TO_LISTEN:-10}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_EDGE="$(cd "$SCRIPT_DIR/.." && pwd)"
SDK_DIST="$LOCAL_EDGE/vendor/dobot_quad_sdk/dist"

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-8s %-26s %s\n' "$1" "$2" "${3:-}"; }

echo
echo "SDK runtime check for ${EDGE_USER}@${EDGE_HOST}"
echo

if ! _ssh true 2>/dev/null; then
    echo "ERROR: passwordless SSH to ${EDGE_USER}@${EDGE_HOST} failed."
    echo "       See docs/guides/07-edge-ssh-and-sync.md section 1."
    exit 1
fi
_say OK "ssh" "reachable"

# --- 1: which wheel does our pin ship, and which is installed? --------------
# Read the version out of the wheel filename rather than any manifest: the
# filename is what you would actually pip install, so it cannot disagree with
# itself. Pick the aarch64 one -- both edge devices are arm64.
pinned_wheel="$(ls "$SDK_DIST"/dds_middleware_python-*-linux_aarch64.whl 2>/dev/null | head -1)"
if [ -n "$pinned_wheel" ]; then
    pinned_version="$(basename "$pinned_wheel" | sed -E 's/^dds_middleware_python-([^-]+)-.*/\1/')"
else
    pinned_version="?"
fi

installed_version="$(_ssh "${EDGE_VENV}/bin/python -c \
    'from importlib.metadata import version; print(version(\"dds_middleware_python\"))' \
    2>/dev/null" | tr -d ' \r')"
[ -n "$installed_version" ] || installed_version="not installed"

_say OK "pin ships wheel" "$pinned_version"
if [ "$installed_version" = "$pinned_version" ]; then
    _say OK "device has wheel" "$installed_version"
else
    _say WARN "device has wheel" "$installed_version  (pin ships $pinned_version)"
fi

# --- 2: is the wired link even up? ------------------------------------------
# Asked before the probe, because a 0-sample result on a down link means
# nothing at all and is the single most common way to misread this check.
link="$(_ssh 'for n in /sys/class/net/*/carrier; do
    d=$(basename $(dirname $n));
    case "$d" in lo|wlan*|wlP*|docker*|l4tbr*|usb*|can*) continue;; esac;
    printf "%s=%s " "$d" "$(cat $n 2>/dev/null || echo ?)";
done' 2>/dev/null | tr -d '\r')"
robot_ping="$(_ssh 'ping -c 1 -W 1 192.168.5.2 >/dev/null 2>&1 && echo reachable || echo UNREACHABLE' \
    2>/dev/null | tr -d ' \r')"

# Ping is NOT enough, and trusting it is how an hour goes missing. A robot that
# is powered and on the network answers ping while its control app is stopped --
# and that app is what serves gRPC 50051 AND publishes rt/lower/state. The
# symptom then looks exactly like the type-hash mismatch this script hunts:
# link fine, robot "reachable", zero samples. Connection REFUSED on 50051 is the
# tell, and it is distinct from a timeout (which means unreachable instead).
grpc_port="$(_ssh 'timeout 3 bash -c "cat < /dev/null > /dev/tcp/192.168.5.2/50051" 2>/dev/null \
    && echo listening || echo refused' 2>/dev/null | tr -d ' \r')"

_say OK "wired carrier" "${link:-<none found>}"
if [ "$robot_ping" = "reachable" ]; then
    _say OK "robot 192.168.5.2" "answers ping"
else
    _say WARN "robot 192.168.5.2" "UNREACHABLE -- nothing below can work"
fi
if [ "$grpc_port" = "listening" ]; then
    _say OK "robot gRPC 50051" "listening"
else
    _say WARN "robot gRPC 50051" "NOT listening -- the robot's control app is down"
fi

# --- 3: does rt/lower/state actually arrive? --------------------------------
# CYCLONEDDS_URI is not read from .env, so point at the config setup_dds_env.sh
# writes. Without it the probe receives nothing for a reason unrelated to the
# robot, which is exactly the false negative this script exists to prevent.
echo
echo "--- rt/lower/state probe (${SECONDS_TO_LISTEN}s, read-only) ---"
probe_cmd="export CYCLONEDDS_URI=file://\$HOME/.config/roverhub/cyclonedds.xml; \
export CYCLONEDDS_HOME=/usr/local/; \
${EDGE_VENV}/bin/python ${EDGE_PATH}/scripts/probe_lower_state.py --seconds ${SECONDS_TO_LISTEN}"

_ssh "$probe_cmd"
probe_status=$?

# Escalate only on silence. The type-hash comparison needs a second traced run,
# which is wasted work when data is already flowing.
if [ "$probe_status" -eq 1 ]; then
    echo
    echo "--- no data: re-running with discovery tracing to compare type hashes ---"
    _ssh "${probe_cmd} --trace --quiet"
fi

echo
case "$probe_status" in
    0) echo "VERDICT: this device's SDK runtime matches its robot. Low-level telemetry works." ;;
    1) if [ "$grpc_port" != "listening" ]; then
           # Say this first and plainly. Zero samples here means the publisher is
           # not running, NOT that the versions disagree -- and the type hashes
           # above will both read <none seen>, which proves nothing either way.
           echo "VERDICT: the robot's control app is not running (gRPC 50051 refused), so"
           echo "         there is no publisher for rt/lower/state. This is NOT a version"
           echo "         mismatch. Bring the robot's app up, then re-run before reading"
           echo "         anything into the type hashes above."
       else
           echo "VERDICT: no low-level telemetry, and the robot IS serving gRPC -- so it is"
           echo "         publishing and this host cannot read it. Battery, IMU and motor"
           echo "         state are unavailable here, and safety_manager will reject every"
           echo "         command unless SAFETY_MIN_BATTERY_PCT=0. If the type hashes above"
           echo "         differ, only a wheel built for this robot's firmware will fix it."
       fi ;;
    *) echo "VERDICT: the probe could not run. Fix what it printed, then re-run." ;;
esac
echo

exit "$probe_status"
