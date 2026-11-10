#!/usr/bin/env bash
# Installs the systemd unit on an edge device so the bridge survives a reboot.
#
#   scripts/install_service.sh                          # Jetson (default host)
#   EDGE_HOST=10.0.12.4 scripts/install_service.sh     # Raspberry Pi
#   EDGE_HOST=10.0.12.4 DRY_RUN=1 scripts/install_service.sh
#
# Until this is run, the bridge is started by hand and does not come back after a
# power cycle -- docs/07-tracker.md's largest operational gap.
#
# Needs sudo ON THE DEVICE. Where sudo is passwordless this runs unattended; where
# it is not (the Jetson, as of 2026-08-12) it prints the exact commands to run
# there instead of hanging on a password prompt that has nowhere to appear.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-/home/rover/roverhub/roverhub-edge}"
UNIT_NAME="roverhub-bridge.service"
DRY_RUN="${DRY_RUN:-}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_SRC="$SCRIPT_DIR/../deploy/$UNIT_NAME"

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

[ -f "$UNIT_SRC" ] || { echo "missing unit file: $UNIT_SRC" >&2; exit 1; }

echo
echo "Installing $UNIT_NAME on ${EDGE_USER}@${EDGE_HOST}"
echo

if ! _ssh true 2>/dev/null; then
    _say FAIL ssh "cannot reach ${EDGE_USER}@${EDGE_HOST}"
    exit 1
fi
_say OK ssh reachable

# The unit hardcodes /home/rover paths; refuse rather than install something that
# silently fails at boot on a differently-laid-out device.
if ! _ssh "test -x $EDGE_PATH/scripts/start_bridge.sh"; then
    _say FAIL launcher "no start_bridge.sh at $EDGE_PATH/scripts/ -- deploy the repo first (update_edge.sh)"
    exit 1
fi
_say OK launcher "present and executable"

if [ -n "$DRY_RUN" ]; then
    echo
    echo "DRY_RUN -- would copy $UNIT_NAME to /etc/systemd/system/ then:"
    echo "  systemctl daemon-reload && systemctl enable --now $UNIT_NAME"
    exit 0
fi

# Stage the unit in /tmp first: scp cannot write to /etc/systemd/system directly
# without root, and enabling root ssh to do so would be worse.
scp -q -o BatchMode=yes "$UNIT_SRC" "${EDGE_USER}@${EDGE_HOST}:/tmp/$UNIT_NAME" || {
    _say FAIL copy "could not scp the unit file"
    exit 1
}
_say OK copy "staged at /tmp/$UNIT_NAME"

if ! _ssh "sudo -n true" 2>/dev/null; then
    _say SKIP sudo "not passwordless on this device"
    cat <<EOF

The unit is staged but NOT installed -- sudo needs a password, and this script has
no terminal to type it into. Run these three commands on the device:

  ssh ${EDGE_USER}@${EDGE_HOST}
  sudo install -m 644 /tmp/$UNIT_NAME /etc/systemd/system/$UNIT_NAME
  sudo systemctl daemon-reload && sudo systemctl enable --now $UNIT_NAME

Then check it:

  systemctl status $UNIT_NAME --no-pager
  journalctl -u $UNIT_NAME -n 20 --no-pager

EOF
    exit 2
fi

# A bridge started by hand still holds the robot's gRPC connection; leaving it
# running would have systemd's copy fighting it for the same robot.
# Matched by working directory: perception runs `.venv/bin/python main.py` too,
# from perception/, and must not be killed as if it were the bridge.
bridge_pids="$(_ssh 'for p in $(pgrep -f "[.]venv/bin/python main[.]py"); do \
    case "$(readlink /proc/$p/cwd)" in */robot_bridge) echo "$p";; esac; done' | tr -d '\r')"
if [ -n "$bridge_pids" ]; then
    _ssh "kill $(echo $bridge_pids)" || true
    _say OK "manual bridge" "stopped (systemd takes over supervision)"
    sleep 2
fi

_ssh "sudo install -m 644 /tmp/$UNIT_NAME /etc/systemd/system/$UNIT_NAME" || {
    _say FAIL install "could not install the unit"
    exit 1
}
_say OK install "/etc/systemd/system/$UNIT_NAME"

_ssh "sudo systemctl daemon-reload" && _say OK daemon-reload done
_ssh "sudo systemctl enable --now $UNIT_NAME" >/dev/null 2>&1 \
    && _say OK "enable --now" "starts on boot, running now" \
    || { _say FAIL enable "see journalctl -u $UNIT_NAME"; exit 1; }

sleep 4
if _ssh "systemctl is-active --quiet $UNIT_NAME"; then
    _say OK active "$(_ssh "systemctl show -p MainPID --value $UNIT_NAME" | tr -d '\r')"
else
    _say FAIL active "not running -- journalctl -u $UNIT_NAME -n 30"
    exit 1
fi

echo
echo "Done. Useful commands:"
echo "  systemctl status $UNIT_NAME --no-pager"
echo "  journalctl -u $UNIT_NAME -f"
echo "  sudo systemctl restart $UNIT_NAME     # after deploying new code"
echo "  sudo systemctl stop $UNIT_NAME        # SIGINT -> robot lies down safely"
echo
