#!/usr/bin/env bash
# Launches perception (deploy/roverhub-perception.service, guide 14) with the
# robot's connection mode: the live mode's CLOUD_MQTT_URL, CLOUD_API_URL and
# CLOUD_API_KEY (robot_bridge/mode-dev.env or mode-cloud.env, chosen by
# /etc/roverhub/mode; scripts/mode_env.sh) are exported first, and main.py's
# load_dotenv() never overrides a set variable -- so perception publishes to
# the same broker as the bridge, never to the other mode's console.
#
# Unlike start_bridge.sh it does not refuse when perception/.env still holds
# copies of those settings: the exported values win anyway, and `roverhub-mode
# init` strips them. A device with no mode yet runs on perception/.env as before.
#
# `exec`s the interpreter, so systemd's signals (SIGTERM: perception publishes
# its final status) reach python directly.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EDGE="$(cd "$HERE/.." && pwd)"
VENV_PYTHON="${VENV_PYTHON:-$HERE/.venv/bin/python}"

cd "$HERE" || exit 1

# shellcheck source=../scripts/mode_env.sh
. "$EDGE/scripts/mode_env.sh"
roverhub_load_mode "${BRIDGE_DIR:-$EDGE/robot_bridge}" --no-env-check || {
    echo "start_perception: not starting (connection mode above)" >&2
    exit 1
}

if [ ! -x "$VENV_PYTHON" ]; then
    echo "start_perception: no venv interpreter at $VENV_PYTHON -- scripts/install_perception.sh" >&2
    exit 1
fi

exec "$VENV_PYTHON" main.py "$@"
