#!/usr/bin/env bash
# Installs cyclonedds into the bridge venv for the /joy drive channel, and probes.
#
#   scripts/install_joy_publisher.sh        # run ON the edge device
#
# The /joy publisher (robot_bridge/joy_publisher_process.py) is a child process
# with its own CycloneDDS: it must be built against the robot-compatible one in
# /dobot_algs/middleware, not whatever setup_dds_env.sh points at. A device
# without that directory (a gRPC-only host) has no /joy channel and stays on gRPC.
#
# This installs and probes; it NEVER publishes. --probe only counts matched
# readers on rt/joy, so it cannot move the robot.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE_DIR="${BRIDGE_DIR:-$SCRIPT_DIR/../robot_bridge}"
VENV_PYTHON="${VENV_PYTHON:-$BRIDGE_DIR/.venv/bin/python}"
JOY_CYCLONEDDS_HOME="${JOY_CYCLONEDDS_HOME:-/dobot_algs/middleware}"
DDS_CONFIG="${DDS_CONFIG:-$HOME/.config/roverhub/cyclonedds.xml}"
CYCLONEDDS_PIN="cyclonedds==0.10.5"
# The bridge's domain: the environment, else its .env, else 0 -- so the probe
# looks for the reader on the domain the bridge will publish on.
if [ -z "${DDS_DOMAIN_ID:-}" ] && [ -f "$BRIDGE_DIR/.env" ]; then
    DDS_DOMAIN_ID="$(sed -n 's/^DDS_DOMAIN_ID=\([0-9]*\).*/\1/p' "$BRIDGE_DIR/.env" | tail -n 1)"
fi
DDS_DOMAIN_ID="${DDS_DOMAIN_ID:-0}"

if [ ! -d "$JOY_CYCLONEDDS_HOME/lib" ]; then
    echo "no $JOY_CYCLONEDDS_HOME/lib on this device -- this device stays on gRPC"
    exit 0
fi

if [ ! -x "$VENV_PYTHON" ]; then
    echo "install_joy_publisher: no venv interpreter at $VENV_PYTHON -- run pip install -r requirements.txt" >&2
    exit 1
fi

echo "installing $CYCLONEDDS_PIN against $JOY_CYCLONEDDS_HOME"
CYCLONEDDS_HOME="$JOY_CYCLONEDDS_HOME" "$VENV_PYTHON" -m pip install "$CYCLONEDDS_PIN"

# Same environment the bridge gives the child. CYCLONEDDS_HOME is forced to the
# robot's own copy (start_bridge.sh may have exported /usr/local).
export CYCLONEDDS_HOME="$JOY_CYCLONEDDS_HOME"
export LD_LIBRARY_PATH="$JOY_CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [ -z "${CYCLONEDDS_URI:-}" ] && [ -f "$DDS_CONFIG" ]; then
    export CYCLONEDDS_URI="file://$DDS_CONFIG"
fi

echo "probing for the robot's /joy reader on DDS domain $DDS_DOMAIN_ID (publishes nothing)"
cd "$BRIDGE_DIR"
set +e
"$VENV_PYTHON" joy_publisher_process.py --probe --domain "$DDS_DOMAIN_ID"
rc=$?
set -e
case "$rc" in
    0) echo "OK: the robot's /joy reader is matched" ;;
    2) echo "no matched reader within 3 s -- is the robot on and the wired link up?" ;;
    *) echo "probe failed (exit $rc)" ;;
esac
exit "$rc"
