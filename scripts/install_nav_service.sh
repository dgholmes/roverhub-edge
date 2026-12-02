#!/usr/bin/env bash
# Installs roverhub-nav.service on an edge device, so the nav stack (lidar
# driver + Nav2) comes back after a reboot or a power loss (guide 15 §4.1).
#
#   scripts/install_nav_service.sh                          # Jetson (default host)
#   EDGE_HOST=10.0.12.4 scripts/install_nav_service.sh     # another device
#   DRY_RUN=1 scripts/install_nav_service.sh               # checks only; stages nothing
#   scripts/install_nav_service.sh --verify                # read-only: is it running, and up?
#
# RUN ON YOUR DEV MACHINE. It SSHes to the device and:
#   1. checks the device's roverhub-edge has scripts/nav_service.sh (deploy
#      first with update_edge.sh) and that ROS 2, the Livox workspace and
#      nav_ws are built there (guide 15 §2);
#   2. writes ~/.config/roverhub/nav.env from deploy/nav.env.example if the
#      device has none. The example names NO map: a device gets its map from
#      the console (Use this map, guide 15 "Change maps"), and until then the
#      service stays active and waits for one. An existing nav.env is kept as
#      it is;
#   3. runs `nav_service.sh --dry-run` on the device, which reads nav.env the
#      way the service will and refuses a map file that is missing or a bad
#      value (no map at all is accepted: "would run nothing until one is
#      chosen");
#   4. stages the unit under the home directory ($STAGE_DIR -- not /tmp, which
#      the Jetson wipes on every boot);
#   5. where sudo is passwordless, stops a hand-started stack (nav_down.sh) and
#      installs, enables and starts the unit; where it is not (the Jetson), it
#      prints the commands to run there and exits 2.
#
# Installing moves nothing: the stack sends no goal by itself (nav_service.sh).
# Re-running is safe.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_HOME="${EDGE_HOME:-/home/${EDGE_USER}}"
EDGE_PATH="${EDGE_PATH:-${EDGE_HOME}/roverhub/roverhub-edge}"
STAGE_DIR="${STAGE_DIR:-${EDGE_HOME}/roverhub/staging}"
NAV_ENV="${EDGE_HOME}/.config/roverhub/nav.env"
DRY_RUN="${DRY_RUN:-}"
# ROS 2 on the device (nav_service.sh's own default; overridable for tests).
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
UNIT_NAME="roverhub-nav.service"
ENV_EXAMPLE="nav.env.example"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_SRC="$SCRIPT_DIR/../deploy/$UNIT_NAME"
ENV_SRC="$SCRIPT_DIR/../deploy/$ENV_EXAMPLE"
STAGED="$STAGE_DIR/$UNIT_NAME"
SVC="$EDGE_PATH/scripts/nav_service.sh"

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

verify() {
    echo
    echo "Checking $UNIT_NAME on ${EDGE_USER}@${EDGE_HOST} (read-only)"
    echo
    local state enabled since up
    state="$(_ssh "systemctl is-active $UNIT_NAME" | tr -d '\r')"
    enabled="$(_ssh "systemctl is-enabled $UNIT_NAME 2>/dev/null" | tr -d '\r')"
    since="$(_ssh "systemctl show -p ActiveEnterTimestamp --value $UNIT_NAME" | tr -d '\r')"
    [ "$enabled" = enabled ] && _say OK enabled "starts at boot" || _say FAIL enabled "${enabled:-not installed}"
    if [ "$state" = active ]; then _say OK active "since $since"; else _say FAIL active "$state -- journalctl -u $UNIT_NAME -n 40"; fi
    # Two lines with Nav2 (localisation + navigation lifecycle managers), one without.
    up="$(_ssh "grep -c 'Managed nodes are active' ~/nav_logs/nav.log 2>/dev/null" | tr -d '\r')"
    if [ "${up:-0}" -ge 1 ] 2>/dev/null; then
        _say OK lifecycle "$up lifecycle manager(s) report 'Managed nodes are active'"
    else
        _say WAIT lifecycle "not yet in ~/nav_logs/nav.log (the stack needs ~20 s after start)"
    fi
    echo
    echo "Then the full read-only check, with the stack up:"
    echo "  ssh ${EDGE_USER}@${EDGE_HOST} '$EDGE_PATH/scripts/nav_check.sh'"
    echo
    [ "$state" = active ] && [ "$enabled" = enabled ]
}

if [ "${1:-}" = --verify ]; then
    verify
    exit $?
elif [ -n "${1:-}" ]; then
    echo "usage: install_nav_service.sh [--verify]" >&2
    exit 2
fi

[ -f "$UNIT_SRC" ] || { echo "missing unit file: $UNIT_SRC" >&2; exit 1; }
[ -f "$ENV_SRC" ] || { echo "missing env example: $ENV_SRC" >&2; exit 1; }

echo
echo "Installing $UNIT_NAME on ${EDGE_USER}@${EDGE_HOST}"
echo

_ssh true 2>/dev/null || { _say FAIL ssh "cannot reach ${EDGE_USER}@${EDGE_HOST}"; exit 1; }
_say OK ssh reachable

# The unit hardcodes /home/rover paths; refuse rather than install something
# that fails at boot on a device without the code.
_ssh "test -f $SVC" || {
    _say FAIL code "no $SVC -- deploy roverhub-edge first (update_edge.sh)"
    exit 1
}
_say OK code "$SVC"

missing="$(_ssh "for f in $ROS_SETUP $EDGE_HOME/livox_ws/install/setup.bash \
    $EDGE_HOME/roverhub/nav_ws/install/setup.bash; do test -f \$f || echo \$f; done" | tr -d '\r')"
if [ -n "$missing" ]; then
    _say FAIL ros "not built: $(echo $missing) -- guide 15 §2"
    exit 1
fi
_say OK ros "Humble, livox_ws and nav_ws built"

if [ -n "$DRY_RUN" ]; then
    echo
    echo "DRY_RUN -- would write $NAV_ENV if absent, stage $STAGED, then:"
    echo "  sudo install -m 644 $STAGED /etc/systemd/system/$UNIT_NAME"
    echo "  sudo systemctl daemon-reload && sudo systemctl enable --now $UNIT_NAME"
    exit 0
fi

if _ssh "test -f $NAV_ENV"; then
    _say OK env "$NAV_ENV kept as it is"
else
    _ssh "mkdir -p $(dirname "$NAV_ENV")" \
        && scp -q -o BatchMode=yes "$ENV_SRC" "${EDGE_USER}@${EDGE_HOST}:$NAV_ENV" \
        && _say OK env "written from $ENV_EXAMPLE -- no map yet: give it one from the console (Use this map)" \
        || { _say FAIL env "could not write $NAV_ENV"; exit 1; }
fi

# The service's own reading of nav.env: a bad file fails here, not at boot.
check="$(_ssh "bash $SVC --dry-run" 2>&1 | tr -d '\r')"
rc=$?
if [ $rc -ne 0 ] || ! printf '%s\n' "$check" | grep -q "would run"; then
    _say FAIL env "nav_service.sh --dry-run refused nav.env:"
    printf '%s\n' "$check" | sed 's/^/           /'
    echo
    echo "Fix $NAV_ENV on the device (ssh ${EDGE_USER}@${EDGE_HOST}), then re-run this."
    exit 1
fi
_say OK env "nav_service.sh --dry-run accepts it:"
printf '%s\n' "$check" | sed -n 's/^nav_service: \(.*\)/           \1/p'

_ssh "mkdir -p $STAGE_DIR" && scp -q -o BatchMode=yes "$UNIT_SRC" "${EDGE_USER}@${EDGE_HOST}:$STAGED" \
    || { _say FAIL copy "unit file to $STAGED"; exit 1; }
_say OK unit "staged at $STAGED"

# A stack started by hand holds the lidar's ports and the map -> odom
# transform; the service refuses to start beside it (nav_service.sh).
hand=false
_ssh "pgrep -x livox_ros_drive >/dev/null || pgrep -x amcl >/dev/null" && hand=true
[ "$hand" = true ] && _say NOTE "hand-started stack" "running now; it must be stopped first (nav_down.sh)"

if ! _ssh "sudo -n true" 2>/dev/null; then
    _say SKIP sudo "not passwordless on this device"
    cat <<EOF

The unit is staged but NOT installed -- sudo needs a password, and this script
has no terminal to type it into. On the device:

  ssh ${EDGE_USER}@${EDGE_HOST}
EOF
    [ "$hand" = true ] && echo "  $EDGE_PATH/scripts/nav_down.sh"
    cat <<EOF
  sudo install -m 644 $STAGED /etc/systemd/system/$UNIT_NAME
  sudo systemctl daemon-reload && sudo systemctl enable --now $UNIT_NAME

Then, from this machine, about 30 s later:

  $0 --verify

or on the device:

  systemctl status $UNIT_NAME --no-pager
  journalctl -u $UNIT_NAME -n 40 --no-pager

EOF
    exit 2
fi

if [ "$hand" = true ]; then
    _ssh "$EDGE_PATH/scripts/nav_down.sh" >/dev/null \
        && _say OK "hand-started stack" "stopped (systemd takes over)" \
        || { _say FAIL nav_down "could not stop the hand-started stack"; exit 1; }
fi
_ssh "sudo -n install -m 644 $STAGED /etc/systemd/system/$UNIT_NAME \
    && sudo -n systemctl daemon-reload && sudo -n systemctl enable --now $UNIT_NAME" >/dev/null 2>&1 \
    || { _say FAIL enable "see journalctl -u $UNIT_NAME"; exit 1; }
_say OK "enable --now" "starts on boot, starting now"
sleep 30
verify
