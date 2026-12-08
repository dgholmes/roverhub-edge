#!/usr/bin/env bash
# Installs the WiFi-first, LTE-standby route switch on an edge device (guide 21).
#
#   scripts/install_net_failover.sh --check                  # Jetson: look first, changes nothing
#   scripts/install_net_failover.sh                          # Jetson: install (asks the sudo password)
#   EDGE_HOST=10.0.12.101 scripts/install_net_failover.sh    # the Pi
#
# RUN THIS ON YOUR DEV MACHINE. It copies four files to the device's /tmp and
# runs deploy/net-failover-install-remote.sh there with sudo. Re-run it to
# update the script; /etc/roverhub-net-failover.conf is never overwritten.
# Safe with the bridge running: it changes routes only, and only to the link
# that is working.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
TARGET="${EDGE_USER}@${EDGE_HOST}"
MODE="${1:-install}"

EDGE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FILES=(
    "$EDGE/net_failover/net_failover.py:/tmp/roverhub-net-failover"
    "$EDGE/deploy/roverhub-net-failover.service:/tmp/roverhub-net-failover.service"
    "$EDGE/deploy/net-failover.conf.example:/tmp/net-failover.conf.example"
    "$EDGE/deploy/net-failover-install-remote.sh:/tmp/roverhub-net-failover-install.sh"
)

ssh -o BatchMode=yes -o ConnectTimeout=10 "$TARGET" true 2>/dev/null || {
    echo "FAIL  cannot reach $TARGET over ssh"; exit 1; }
for pair in "${FILES[@]}"; do
    scp -q -o BatchMode=yes "${pair%%:*}" "$TARGET:${pair#*:}" || { echo "FAIL  copy ${pair%%:*}"; exit 1; }
done

case "$MODE" in
    --check)
        echo "== $TARGET: what it sees (read-only) =="
        ssh -o BatchMode=yes "$TARGET" "python3 /tmp/roverhub-net-failover --check"
        ;;
    install)
        echo "== $TARGET: installing (sudo asks for the device password) =="
        ssh -t "$TARGET" "sudo sh /tmp/roverhub-net-failover-install.sh"
        ;;
    *)
        echo "usage: $0 [--check]"; exit 2 ;;
esac
