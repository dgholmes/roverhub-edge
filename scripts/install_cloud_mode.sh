#!/usr/bin/env bash
# Puts an edge device in cloud mode: a WireGuard tunnel to the cloud server, the
# server pulling camera RTSP from go2rtc through it, and every video and relay
# port closed to the LAN.
#
#   scripts/install_cloud_mode.sh <VM public key> <VM public IP>
#   scripts/install_cloud_mode.sh --dry-run <VM public key> <VM public IP>
#
# Run it ON THE DEVICE, from the deployed checkout (it is not an ssh wrapper like
# install_service.sh: the device's WireGuard key pair is made here and its
# private half never leaves the device). What it does:
#
#   1. installs wireguard-tools and nftables
#   2. makes the device key pair if there is none, and prints the PUBLIC key --
#      the server's wg0 needs it as this device's peer
#   3. writes /etc/wireguard/wg0.conf (deploy/wg0.jetson.conf.example, filled
#      in from the arguments) and enables wg-quick@wg0
#   4. installs deploy/edge-cloud-firewall.nft and a unit that loads it at boot
#   5. adds deploy/go2rtc.cloud.yaml to roverhub-go2rtc.service with a drop-in
#      that starts it after the tunnel and only with the firewall loaded
#   6. prints the robot_bridge/.env lines to set (deploy/bridge.env.cloud.example)
#
# It does not edit .env or restart the bridge: that switches the robot to the
# server's broker, and is the operator's step.
#
# Needs root. Where sudo is passwordless it runs unattended; where it is not (the
# Jetson) it prints the commands instead, as install_service.sh does. Re-running
# is safe: an existing key pair is kept, everything else is replaced.
set -euo pipefail

DRY_RUN=""
if [ "${1:-}" = "--dry-run" ]; then DRY_RUN=1; shift; fi

usage() {
    echo "usage: $0 [--dry-run] <VM public key> <VM public IP>" >&2
    exit 1
}

VM_PUBKEY="${1:-}"
VM_IP="${2:-}"
[ $# -eq 2 ] || usage
# A WireGuard key is 32 bytes of base64: 43 characters and a trailing '='.
[[ "$VM_PUBKEY" =~ ^[A-Za-z0-9+/]{43}=$ ]] || { echo "not a WireGuard public key: '$VM_PUBKEY'" >&2; usage; }
[[ "$VM_IP" =~ ^[A-Za-z0-9.:-]+$ ]] || { echo "not an address: '$VM_IP'" >&2; usage; }

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EDGE_PATH="${EDGE_PATH:-$(cd "$SCRIPT_DIR/.." && pwd)}"
BIN_DIR="${BIN_DIR:-/home/rover/roverhub/bin}"
DEPLOY="$EDGE_PATH/deploy"

# The device's private key. Created in place by `wg genkey`, read only by `wg`
# (pubkey, and wg-quick's PostUp). Never printed, copied or put in wg0.conf.
KEY_FILE="/etc/wireguard/roverhub-wg.key"
PUB_FILE="/etc/wireguard/roverhub-wg.pub"
WG_CONF="/etc/wireguard/wg0.conf"
NFT_DEST="/etc/roverhub/edge-cloud-firewall.nft"
FW_UNIT="roverhub-cloud-firewall.service"
GO2RTC_DROPIN_DIR="/etc/systemd/system/roverhub-go2rtc.service.d"

_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

for f in go2rtc.yaml go2rtc.cloud.yaml edge-cloud-firewall.nft bridge.env.cloud.example; do
    [ -f "$DEPLOY/$f" ] || { _say FAIL "$f" "missing from $DEPLOY -- deploy the repo first (update_edge.sh)"; exit 1; }
done

# Everything that needs root, as one script: run as-is, or printed for a human
# to run where sudo wants a password.
steps() {
    cat <<EOF
set -euo pipefail

# 1. Packages
command -v wg >/dev/null && command -v nft >/dev/null \\
    || { apt-get update && apt-get install -y wireguard-tools nftables; }

# 2. The device key pair: made once, kept on re-runs. Only the public half is
#    ever shown.
install -d -m 700 /etc/wireguard
[ -s "$KEY_FILE" ] || ( umask 077 && wg genkey > "$KEY_FILE" )
chmod 600 "$KEY_FILE"
wg pubkey < "$KEY_FILE" > "$PUB_FILE"
chmod 644 "$PUB_FILE"

# 3. The tunnel (deploy/wg0.jetson.conf.example)
install -m 600 /dev/stdin "$WG_CONF" <<'WG'
[Interface]
Address = 10.66.0.2/24
PostUp = wg set %i private-key $KEY_FILE

[Peer]
PublicKey = $VM_PUBKEY
Endpoint = $VM_IP:51820
AllowedIPs = 10.66.0.1/32
PersistentKeepalive = 25
WG
systemctl enable --now wg-quick@wg0
systemctl restart wg-quick@wg0

# 4. The firewall, loaded at every boot
install -d -m 755 /etc/roverhub
install -m 644 "$DEPLOY/edge-cloud-firewall.nft" "$NFT_DEST"
install -m 644 /dev/stdin /etc/systemd/system/$FW_UNIT <<'UNIT'
[Unit]
Description=RoverHub cloud mode firewall (video and relay ports: tunnel and loopback only)
Documentation=https://github.com/dgholmes/roverhub-edge
Before=roverhub-go2rtc.service roverhub-bridge.service
# nftables.service's restart runs "flush ruleset", which drops this table too:
# follow it, so the table is re-applied (and go2rtc, which Requires= it, cycles).
After=nftables.service
PartOf=nftables.service

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/sbin/nft -f $NFT_DEST
ExecStop=/usr/sbin/nft delete table inet roverhub_cloud

[Install]
WantedBy=multi-user.target
UNIT

# 5. go2rtc: the cloud overlay, after the tunnel, never without the firewall
install -d -m 755 $GO2RTC_DROPIN_DIR
install -m 644 /dev/stdin $GO2RTC_DROPIN_DIR/cloud.conf <<'DROPIN'
# Cloud mode (scripts/install_cloud_mode.sh). RTSP listens on every interface
# with this overlay, so go2rtc must not run without the firewall: Requires=.
[Unit]
After=wg-quick@wg0.service $FW_UNIT
Wants=wg-quick@wg0.service
Requires=$FW_UNIT

[Service]
ExecStart=
ExecStart=$BIN_DIR/go2rtc -config $DEPLOY/go2rtc.yaml -config $DEPLOY/go2rtc.cloud.yaml
DROPIN
systemctl daemon-reload
systemctl enable --now $FW_UNIT
systemctl restart $FW_UNIT
systemctl try-restart roverhub-go2rtc.service
EOF
}

env_lines() {
    grep -Ev '^[[:space:]]*(#|$)' "$DEPLOY/bridge.env.cloud.example" | sed 's/^/  /'
}

finish() {
    echo
    echo "Set these in $EDGE_PATH/robot_bridge/.env (CLOUD_API_KEY = this robot's"
    echo "device key), then: sudo systemctl restart roverhub-bridge"
    echo
    env_lines
    echo
    echo "And for the network failover (guide 21), in /etc/roverhub-net-failover.conf"
    echo "(the server alone: a link passes if ANY target answers, so adding the"
    echo "gateway would hide a WiFi that reaches its router but not the server;"
    echo "the server's ACG must allow inbound ICMP echo):"
    echo "  WIFI_PROBE_TARGETS=\"$VM_IP\""
    echo "and, so a WiFi that passes ping but blocks WireGuard's UDP counts as failed:"
    echo "  WIFI_REQUIRE_WG_HANDSHAKE=wg0"
    echo
}

echo
echo "Cloud mode: tunnel to $VM_IP, video to the server only"
echo

if [ -n "$DRY_RUN" ]; then
    echo "DRY_RUN -- would run as root:"
    echo
    steps
    finish
    exit 0
fi

if [ "$(id -u)" -eq 0 ]; then
    run_root() { bash "$@"; }
elif sudo -n true 2>/dev/null; then
    run_root() { sudo bash "$@"; }
else
    _say SKIP sudo "not passwordless on this device"
    cat <<EOF

Nothing is installed -- sudo needs a password and this script will not prompt
for one. Either re-run it in a terminal on the device as

  sudo $0 $VM_PUBKEY $VM_IP

or paste this whole block into a terminal on the device:

sudo bash <<'ROVERHUB_CLOUD_MODE'
EOF
    steps
    cat <<EOF
ROVERHUB_CLOUD_MODE

Then give the server this device's PUBLIC key:

  sudo cat $PUB_FILE
EOF
    finish
    exit 2
fi

# From a file, not a pipe: apt-get and dpkg read stdin, and would eat the rest
# of a piped script.
tmp="$(mktemp)"
trap 'rm -f "$tmp"' EXIT
steps > "$tmp"
run_root "$tmp"
_say OK tunnel "wg-quick@wg0 enabled"
_say OK firewall "$FW_UNIT enabled"
_say OK go2rtc "cloud overlay in $GO2RTC_DROPIN_DIR/cloud.conf"

echo
echo "This device's WireGuard PUBLIC key -- add it as the server's peer 10.66.0.2/32:"
echo
echo "  $(cat "$PUB_FILE")"
finish
