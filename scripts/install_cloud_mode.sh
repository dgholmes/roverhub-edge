#!/usr/bin/env bash
# Makes an edge device ready for cloud mode -- a WireGuard tunnel to the cloud
# server, the server pulling camera RTSP from go2rtc through it, and every video
# and relay port closed to the LAN -- WITHOUT turning it on. The robot stays in
# its current mode (dev) until someone runs `sudo roverhub-mode cloud`.
#
#   scripts/install_cloud_mode.sh <VM public key> <VM public IP> [tunnel address]
#   scripts/install_cloud_mode.sh --dry-run <VM public key> <VM public IP> [tunnel address]
#
# The tunnel address is this robot's on wg0, 10.66.0.2-10.66.0.9 (robots;
# default 10.66.0.2, rover-jetson; rover-pi is 10.66.0.3). Design: the root
# repo's docs/superpowers/specs/2026-12-13-robot-connection-modes-design.md.
#
# Run it ON THE DEVICE, from the deployed checkout (it is not an ssh wrapper like
# install_service.sh: the device's WireGuard key pair is made here and its
# private half never leaves the device). What it does:
#
#   1. installs wireguard-tools and nftables
#   2. makes the device key pair if there is none, and prints the PUBLIC key --
#      the server's wg0 needs it as this device's peer
#   3. writes /etc/wireguard/wg0.conf (deploy/wg0.jetson.conf.example, filled
#      in from the arguments) and enables wg-quick@wg0. The tunnel is up in
#      both modes: it is the remote way in, and dev mode's way to a developer's
#      computer when no local one answers (AllowedIPs 10.66.0.0/24)
#  3b. where wg0 runs on the userspace wireguard-go, installs a NetworkManager
#      hook that restarts it when the route to the server moves (WiFi <-> LTE),
#      and a 30 s timer that restarts it after 200 s without a handshake
#   4. installs deploy/edge-cloud-firewall.nft and a unit that loads it, but
#      does not enable or start it: roverhub-mode does, in cloud mode only
#   5. stages go2rtc's cloud drop-in (deploy/go2rtc.cloud.yaml after the
#      tunnel, only with the firewall loaded) at /etc/roverhub/go2rtc-cloud.conf;
#      roverhub-mode puts it in place in cloud mode and removes it in dev
#   6. writes the network failover's cloud overlay,
#      /etc/roverhub-net-failover.cloud.conf (the server checks), if absent
#   7. installs scripts/roverhub-mode as /usr/local/sbin/roverhub-mode, and
#      /etc/sudoers.d/roverhub-mode: the bridge's user (robot_bridge/.env's
#      owner) may run exactly `roverhub-mode request cloud` and `... request
#      dev` without a password -- the console's Move to cloud / Move to dev
#      (SET_CONNECTION_MODE). Checked with `visudo -cf` before it lands; a
#      bad file in /etc/sudoers.d would break every sudo on the device.
#      Re-run this script after an update that changes roverhub-mode: the
#      installed copy is not refreshed by update_edge.sh
#  7c. replaces perception's systemd unit with deploy/roverhub-perception.service
#      if the installed one predates modes (starts main.py directly), so the
#      switch moves perception too; loaded, not restarted
#   8. runs `roverhub-mode init`: robot_bridge/.env's broker, backend, key and
#      video bind move into robot_bridge/mode-dev.env, and the mode is dev --
#      nothing about the device changes
#   9. creates robot_bridge/mode-cloud.env from deploy/mode-cloud.env.example
#      if absent (mode 600, the bridge user's), with the key left empty
#
# It never changes the live mode, and never restarts the bridge.
#
# Needs root. Where sudo is passwordless it runs unattended; where it is not (the
# Jetson) it prints the commands instead, as install_service.sh does. Re-running
# is safe: an existing key pair is kept, everything else is replaced.
set -euo pipefail

DRY_RUN=""
if [ "${1:-}" = "--dry-run" ]; then DRY_RUN=1; shift; fi

usage() {
    echo "usage: $0 [--dry-run] <VM public key> <VM public IP> [tunnel address, 10.66.0.2-10.66.0.9]" >&2
    exit 1
}

VM_PUBKEY="${1:-}"
VM_IP="${2:-}"
TUNNEL_ADDR="${3:-10.66.0.2}"
[ $# -eq 2 ] || [ $# -eq 3 ] || usage
# A WireGuard key is 32 bytes of base64: 43 characters and a trailing '='.
[[ "$VM_PUBKEY" =~ ^[A-Za-z0-9+/]{43}=$ ]] || { echo "not a WireGuard public key: '$VM_PUBKEY'" >&2; usage; }
[[ "$VM_IP" =~ ^[A-Za-z0-9.:-]+$ ]] || { echo "not an address: '$VM_IP'" >&2; usage; }
# Robots are 10.66.0.2-.9; the server's RH-WG-FWD tells a peer's role by it.
[[ "$TUNNEL_ADDR" =~ ^10\.66\.0\.[2-9]$ ]] || { echo "not a robot tunnel address (10.66.0.2-10.66.0.9): '$TUNNEL_ADDR'" >&2; usage; }

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EDGE_PATH="${EDGE_PATH:-$(cd "$SCRIPT_DIR/.." && pwd)}"
BIN_DIR="${BIN_DIR:-/home/rover/roverhub/bin}"
DEPLOY="$EDGE_PATH/deploy"
BRIDGE="$EDGE_PATH/robot_bridge"

# The device's private key. Created in place by `wg genkey`, read only by `wg`
# (pubkey, and wg-quick's PostUp). Never printed, copied or put in wg0.conf.
KEY_FILE="/etc/wireguard/roverhub-wg.key"
PUB_FILE="/etc/wireguard/roverhub-wg.pub"
WG_CONF="/etc/wireguard/wg0.conf"
NFT_DEST="/etc/roverhub/edge-cloud-firewall.nft"
FW_UNIT="roverhub-cloud-firewall.service"
GO2RTC_STAGED="/etc/roverhub/go2rtc-cloud.conf"
FAILOVER_CLOUD="/etc/roverhub-net-failover.cloud.conf"
MODE_BIN="/usr/local/sbin/roverhub-mode"
SUDOERS_FILE="/etc/sudoers.d/roverhub-mode"
# Who may ask for a switch: the user the bridge runs as, which owns its .env.
SUDOERS_USER="${SUDOERS_USER:-$(stat -c %U "$BRIDGE/.env" 2>/dev/null || true)}"

_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

for f in deploy/go2rtc.yaml deploy/go2rtc.cloud.yaml deploy/edge-cloud-firewall.nft \
         deploy/mode-cloud.env.example deploy/roverhub-perception.service deploy/90-roverhub-wg-roam \
         deploy/roverhub-wg-watch deploy/roverhub-wg-watch.service deploy/roverhub-wg-watch.timer \
         scripts/roverhub-mode scripts/mode_env.sh; do
    [ -f "$EDGE_PATH/$f" ] || { _say FAIL "$f" "missing from $EDGE_PATH -- deploy the repo first (update_edge.sh)"; exit 1; }
done

# Everything that needs root, as one script: run as-is, or printed for a human
# to run where sudo wants a password.
# A dry run may be read anywhere, with no .env: show the usual user.
if [ -z "$SUDOERS_USER" ] && [ -n "$DRY_RUN" ]; then SUDOERS_USER=rover; fi
if [[ ! "$SUDOERS_USER" =~ ^[a-z_][a-z0-9_-]*$ ]] || [ "$SUDOERS_USER" = root ]; then
    _say FAIL sudoers "can't tell the bridge's user from $BRIDGE/.env's owner ('$SUDOERS_USER') -- set SUDOERS_USER"
    exit 1
fi

steps() {
    cat <<EOF
set -euo pipefail

# 1. Packages. --no-install-recommends: wireguard-tools recommends Ubuntu's
#    \`wireguard\` metapackage, which drags in a generic kernel image and
#    flash-kernel -- on a Jetson, a kernel nothing boots (2026-12-14, rover-jetson).
pkgs() { apt-get install -y --no-install-recommends "\$@" || { apt-get update && apt-get install -y --no-install-recommends "\$@"; }; }
command -v wg >/dev/null && command -v nft >/dev/null || pkgs wireguard-tools nftables
# A kernel built without WireGuard (NVIDIA's Jetson kernel: CONFIG_WIREGUARD is
# not set) needs the userspace one. wg-quick falls back to it when it cannot
# make wg0 in the kernel, but looks for a program called \`wireguard-go\`, and
# Ubuntu's wireguard-go package installs it as /usr/bin/wireguard -- so name it
# for wg-quick in a drop-in (2026-12-14, rover-jetson: "Unknown device type").
WG_DROPIN="\${WG_DROPIN:-/etc/systemd/system/wg-quick@wg0.service.d/userspace.conf}"
if ! modprobe -nq wireguard 2>/dev/null && [ ! -e /sys/module/wireguard ]; then
    command -v wireguard-go >/dev/null || command -v wireguard >/dev/null || pkgs wireguard-go
    WG_GO="\$(command -v wireguard-go || command -v wireguard)" \\
        || { echo "wireguard-go installed, but no wireguard-go or wireguard program found" >&2; exit 1; }
    install -d -m 755 "\${WG_DROPIN%/*}"
    printf '[Service]\nEnvironment=WG_QUICK_USERSPACE_IMPLEMENTATION=%s\n' "\$WG_GO" > "\$WG_DROPIN"
    systemctl daemon-reload
fi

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
Address = $TUNNEL_ADDR/24
PostUp = wg set %i private-key $KEY_FILE

[Peer]
PublicKey = $VM_PUBKEY
Endpoint = $VM_IP:51820
AllowedIPs = 10.66.0.0/24
PersistentKeepalive = 25
WG
systemctl enable --now wg-quick@wg0
systemctl restart wg-quick@wg0

# 3b. The userspace tunnel does not follow a change of network (WiFi <-> LTE)
#     by itself; a NetworkManager hook restarts it when the route to the
#     server moves (deploy/90-roverhub-wg-roam; 2026-12-14, rover-jetson).
#     The kernel's WireGuard roams on its own: no hook there.
WG_ROAM="\${WG_ROAM:-/etc/NetworkManager/dispatcher.d/90-roverhub-wg-roam}"
if [ -f "\$WG_DROPIN" ]; then
    install -d -m 755 "\${WG_ROAM%/*}"
    install -m 755 "$DEPLOY/90-roverhub-wg-roam" "\$WG_ROAM"
    # ...and the catch-all: a tunnel with no handshake for 200 s is restarted,
    # whatever the reason (deploy/roverhub-wg-watch, every 30 s).
    install -m 755 "$DEPLOY/roverhub-wg-watch" /usr/local/sbin/roverhub-wg-watch
    install -m 644 "$DEPLOY/roverhub-wg-watch.service" "$DEPLOY/roverhub-wg-watch.timer" /etc/systemd/system/
    systemctl daemon-reload
    systemctl enable --now roverhub-wg-watch.timer
else
    rm -f "\$WG_ROAM"
    systemctl disable --now roverhub-wg-watch.timer 2>/dev/null || true
fi

# 4. The firewall: installed, not enabled. roverhub-mode enables and starts it
#    in cloud mode (so it survives a reboot there) and disables it in dev.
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

# 5. go2rtc's cloud drop-in, staged: roverhub-mode copies it to
#    /etc/systemd/system/roverhub-go2rtc.service.d/cloud.conf in cloud mode.
install -m 644 /dev/stdin $GO2RTC_STAGED <<'DROPIN'
# Cloud mode (scripts/install_cloud_mode.sh stages this; roverhub-mode puts it
# in place). RTSP listens on every interface with this overlay, so go2rtc must
# not run without the firewall: Requires=.
[Unit]
After=wg-quick@wg0.service $FW_UNIT
Wants=wg-quick@wg0.service
Requires=$FW_UNIT

[Service]
ExecStart=
ExecStart=$BIN_DIR/go2rtc -config $DEPLOY/go2rtc.yaml -config $DEPLOY/go2rtc.cloud.yaml
DROPIN
systemctl daemon-reload

# 6. The network failover's server checks, laid over its conf in cloud mode
#    only (net_failover.py). Never overwritten: it may have been tuned.
[ -f $FAILOVER_CLOUD ] || install -m 644 /dev/stdin $FAILOVER_CLOUD <<'FAILOVER'
# roverhub-net-failover in CLOUD mode only: laid over
# /etc/roverhub-net-failover.conf while /etc/roverhub/mode reads cloud
# (scripts/install_cloud_mode.sh; guide 21). Probe the server alone -- a link
# passes if ANY target answers, so adding the gateway would hide a WiFi that
# reaches its router but not the server; the server's ACG must allow inbound
# ICMP echo -- and require a recent WireGuard handshake, so a WiFi that passes
# ping but blocks UDP counts as failed.
WIFI_PROBE_TARGETS="$VM_IP"
WIFI_REQUIRE_WG_HANDSHAKE=wg0
FAILOVER

# 7. The switch itself, pointed at this checkout.
install -m 755 "$EDGE_PATH/scripts/roverhub-mode" $MODE_BIN
sed -i 's|^EDGE_DEFAULT=.*|EDGE_DEFAULT="$EDGE_PATH"|' $MODE_BIN

# 7b. The console's switch: the bridge's user may run exactly these two
#     command lines as root, nothing else -- no --force, init or status, no
#     SETENV, and the environment reset (roverhub-mode reads test overrides
#     from it). Validated before it lands.
sudoers_tmp="\$(mktemp)"
cat > "\$sudoers_tmp" <<'SUDOERS'
# roverhub-mode from the console (scripts/install_cloud_mode.sh; SET_CONNECTION_MODE).
# Exactly these two command lines: no --force, init or status, no SETENV.
Defaults!$MODE_BIN env_reset
$SUDOERS_USER ALL=(root) NOPASSWD: $MODE_BIN request cloud, $MODE_BIN request dev
SUDOERS
if ! visudo -cf "\$sudoers_tmp" >/dev/null; then
    rm -f "\$sudoers_tmp"
    echo "the sudoers rule did not pass visudo -c; not installed (the console cannot switch modes)" >&2
    exit 1
fi
install -m 0440 -o root -g root "\$sudoers_tmp" $SUDOERS_FILE
rm -f "\$sudoers_tmp"

# 7c. Perception's unit, if it predates modes (starts main.py directly): the
#     repo's, which starts through start_perception.sh and so follows the
#     mode. Without it the switch refuses cloud, and init leaves perception's
#     broker settings in perception/.env. Loaded, not restarted: the running
#     perception keeps its settings until the next switch restarts it.
PERCEPTION_UNIT="\${PERCEPTION_UNIT:-/etc/systemd/system/roverhub-perception.service}"
if [ -f "\$PERCEPTION_UNIT" ] && ! grep -q 'start_perception\.sh' "\$PERCEPTION_UNIT"; then
    install -m 644 "$DEPLOY/roverhub-perception.service" "\$PERCEPTION_UNIT"
    systemctl daemon-reload
    echo "perception: its unit now starts through start_perception.sh (follows the mode)"
fi

# 8. Move the device over to modes (idempotent; the mode stays as it is).
$MODE_BIN init

# 9. The cloud mode's settings, the key left empty for a person to fill in.
if [ ! -f "$BRIDGE/mode-cloud.env" ]; then
    install -m 600 "$DEPLOY/mode-cloud.env.example" "$BRIDGE/mode-cloud.env"
    chown --reference="$BRIDGE/.env" "$BRIDGE/mode-cloud.env"
fi
EOF
}

env_lines() {
    grep -Ev '^[[:space:]]*(#|$)' "$DEPLOY/mode-cloud.env.example" | sed 's/^/  /'
}

finish() {
    echo
    echo "Cloud mode is installed, NOT on: this robot stays in its current mode."
    echo "To use it:"
    echo "  1. add this device as the server's peer $TUNNEL_ADDR/32 (its public key above)"
    echo "  2. put this robot's cloud device key (its DEVICE_KEYS entry on the server)"
    echo "     in $BRIDGE/mode-cloud.env as CLOUD_API_KEY='...' -- that file holds:"
    echo
    env_lines
    echo
    echo "  3. sudo roverhub-mode cloud    (and back: sudo roverhub-mode dev),"
    echo "     or from the console: Fleet > Edge device > Connection > Move to cloud."
    echo "     The bridge sees the console switch only after it restarts:"
    echo "     sudo systemctl restart roverhub-bridge (with the robot idle)."
    echo
    if grep -qE "^[[:space:]]*WIFI_(PROBE_TARGETS|REQUIRE_WG_HANDSHAKE)=.*(wg0|\b${VM_IP//./\\.}\b)" \
        /etc/roverhub-net-failover.conf 2>/dev/null; then
        echo "NOTE: /etc/roverhub-net-failover.conf still sets the server checks. They"
        echo "now live in $FAILOVER_CLOUD (cloud mode only); remove them from the"
        echo "base conf, or dev mode keeps failing a WiFi that cannot reach the server."
        echo
    fi
}

echo
echo "Cloud mode, installed but not on: tunnel $TUNNEL_ADDR to $VM_IP"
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

  sudo $0 $VM_PUBKEY $VM_IP $TUNNEL_ADDR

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
_say OK tunnel "wg-quick@wg0 enabled ($TUNNEL_ADDR)"
_say OK firewall "$FW_UNIT installed (roverhub-mode starts it in cloud mode)"
_say OK go2rtc "cloud drop-in staged at $GO2RTC_STAGED"
_say OK failover "$FAILOVER_CLOUD"
_say OK switch "$MODE_BIN (mode: $(head -n 1 /etc/roverhub/mode 2>/dev/null || echo none))"
_say OK sudoers "$SUDOERS_FILE ($SUDOERS_USER: roverhub-mode request cloud|dev)"

echo
echo "This device's WireGuard PUBLIC key -- add it as the server's peer $TUNNEL_ADDR/32:"
echo
echo "  $(cat "$PUB_FILE")"
finish
