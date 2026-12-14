#!/usr/bin/env bash
# Launches the edge bridge. Used both by systemd (deploy/roverhub-bridge.service)
# and for manual starts, so there is exactly one definition of how the bridge is
# started rather than a unit file and a hand-typed command that drift apart.
#
# `exec`s the interpreter deliberately: the python process replaces this shell, so
# systemd's Type=simple tracks the real process and its signals reach python
# directly. Without exec, systemd would supervise a shell whose child ignores
# everything sent to the parent -- which matters here because stopping the bridge
# is supposed to lie the robot down (see KillSignal in the unit file).
set -uo pipefail

BRIDGE_DIR="${BRIDGE_DIR:-$HOME/roverhub/roverhub-edge/robot_bridge}"
VENV_PYTHON="${VENV_PYTHON:-$BRIDGE_DIR/.venv/bin/python}"
DDS_CONFIG="${DDS_CONFIG:-$HOME/.config/roverhub/cyclonedds.xml}"

cd "$BRIDGE_DIR" || {
    echo "start_bridge: no bridge directory at $BRIDGE_DIR" >&2
    exit 1
}

if [ ! -x "$VENV_PYTHON" ]; then
    echo "start_bridge: no venv interpreter at $VENV_PYTHON -- run pip install -r requirements.txt" >&2
    exit 1
fi

# CYCLONEDDS_URI is NOT read from robot_bridge/.env -- config.py never looks for
# it, and CycloneDDS reads it from the process environment only. A bridge started
# without it runs perfectly cleanly and receives no DDS data whatsoever, which is
# the single most common cause of "DDS is enabled but nothing arrives". Set here
# so systemd and manual starts behave identically.
#
# Only exported when the config actually exists: a device that has never run
# setup_dds_env.sh has no file to point at, and exporting a URI to a missing file
# is worse than leaving it unset (CycloneDDS then falls back to its own default
# rather than erroring on a bad path). The Jetson is currently in that state and
# still gets DDS data, because dobot_adapter passes the YAML config path to
# PyDDSMiddleware directly.
if [ -f "$DDS_CONFIG" ]; then
    export CYCLONEDDS_URI="file://$DDS_CONFIG"
    export CYCLONEDDS_HOME="${CYCLONEDDS_HOME:-/usr/local/}"
fi

# The connection mode (cloud or dev; scripts/mode_env.sh, roverhub-mode): the
# live mode's broker, backend, device key and video bind, exported before the
# bridge reads .env -- load_dotenv() never overrides a set variable, so these
# win. Refuses to start on an unknown mode, a missing mode file, or one of
# those settings left in .env; a device with no mode yet runs on .env as before.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=mode_env.sh
. "$SCRIPT_DIR/mode_env.sh"
roverhub_load_mode "$BRIDGE_DIR" || {
    echo "start_bridge: not starting (connection mode above)" >&2
    exit 1
}

exec "$VENV_PYTHON" main.py
