#!/usr/bin/env bash
# Makes an edge device ready for saved WiFi from the console (Phase 2 of the
# robot network design: the root repo's docs/superpowers/specs/
# 2026-12-14-robot-network-status-wifi-and-hotspot-design.md, sections 8.1-8.4;
# edge guide 28).
#
#   scripts/install_robot_network.sh [--dry-run] [--new-key]
#   scripts/install_robot_network.sh [--dry-run] --remove
#
# Run it ON THE DEVICE, from the deployed checkout: the robot's WiFi key is made
# here and its private half never leaves the device. It needs the LTE failover
# watchdog installed and active first (scripts/install_net_failover.sh, guide
# 21 §6): a saved WiFi that joins but reaches nothing must move traffic to LTE.
# What it does:
#
#   1. /etc/roverhub and /usr/local/lib/roverhub: root-owned 0755, so nothing
#      the bridge's user can write is ever loaded or trusted as root. Prints
#      what it changed
#   2. installs net_failover/reach.py ("WiFi reaches a console", the one check)
#      as /usr/local/lib/roverhub/reach.py, root 0644, pointed at this
#      checkout's robot_bridge/. The root programs load it from there only
#   3. refreshes the watchdog, /usr/local/sbin/roverhub-net-failover, from
#      this checkout: an older copy does not know WIFI_CHECK and would ignore it
#   4. installs scripts/roverhub-net as /usr/local/sbin/roverhub-net, a
#      root-owned COPY (0755), never a link into the checkout
#   5. writes /etc/roverhub/robot-id (root 0644): ROBOT_ID from
#      robot_bridge/.env, read as the bridge reads it. The helper binds sealed
#      passwords to it, so the bridge's user cannot choose it
#   6. makes the robot's WiFi key if there is none (or with --new-key):
#      /etc/roverhub/wifi-key.pem (root 0600, P-256) and wifi-key.pub (0644,
#      base64 SPKI DER, which the bridge publishes). A new key does not touch
#      saved networks (NetworkManager holds them), but sealed passwords the
#      console made for the old key are refused
#   7. /etc/sudoers.d/roverhub-net: the bridge's user (robot_bridge/.env's
#      owner) may run exactly `roverhub-net request`, with the environment
#      reset. Checked with `visudo -cf` before it lands, installed 0440
#   8. sets WIFI_CHECK=reach in /etc/roverhub-net-failover.conf (a backup is
#      kept when it changes) and restarts the watchdog
#
# --remove takes away the sudoers file and the helper only. Saved networks,
# the key, the robot id, reach.py (the watchdog uses it) and WIFI_CHECK stay.
#
# Re-running is safe: an existing key is kept, everything else is replaced.
# It never restarts the bridge: do that yourself, with the robot idle.
# Needs root. Where sudo is passwordless it runs unattended; where it is not
# (the Jetson) it prints the commands instead, as install_cloud_mode.sh does.
set -euo pipefail

DRY_RUN=""
NEW_KEY=""
REMOVE=""
usage() {
    echo "usage: $0 [--dry-run] [--new-key]" >&2
    echo "       $0 [--dry-run] --remove" >&2
    exit 1
}
for arg in "$@"; do
    case "$arg" in
        --dry-run) DRY_RUN=1 ;;
        --new-key) NEW_KEY=1 ;;
        --remove)  REMOVE=1 ;;
        *) usage ;;
    esac
done
if [ -n "$REMOVE" ] && [ -n "$NEW_KEY" ]; then usage; fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EDGE_PATH="${EDGE_PATH:-$(cd "$SCRIPT_DIR/.." && pwd)}"
BRIDGE_DIR="${BRIDGE_DIR:-$EDGE_PATH/robot_bridge}"
# Only for the "is the watchdog running" check below, run as you: tests point
# it at true/false. The root steps call systemctl themselves.
SYSTEMCTL="${SYSTEMCTL:-systemctl}"
FAILOVER_CONF="${FAILOVER_CONF:-/etc/roverhub-net-failover.conf}"
FAILOVER_UNIT="roverhub-net-failover"
NET_BIN="/usr/local/sbin/roverhub-net"
FAILOVER_BIN="/usr/local/sbin/roverhub-net-failover"
REACH_DEST="/usr/local/lib/roverhub/reach.py"
SUDOERS_FILE="/etc/sudoers.d/roverhub-net"
KEY="/etc/roverhub/wifi-key.pem"
PUB="/etc/roverhub/wifi-key.pub"
ROBOT_ID_FILE="/etc/roverhub/robot-id"
# The helper's own rule (roverhub-net ROBOT_ID_RE): never a '|', the AAD's separator.
ROBOT_ID_RE='^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$'
NEEDS_FAILOVER="install the LTE failover first — guide 21 §6"

_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

for f in scripts/roverhub-net net_failover/reach.py net_failover/net_failover.py; do
    [ -f "$EDGE_PATH/$f" ] || { _say FAIL "$f" "missing from $EDGE_PATH -- deploy the repo first (update_edge.sh)"; exit 1; }
done
# Both paths are written into root's script and into reach.py's source.
for p in "$EDGE_PATH" "$BRIDGE_DIR"; do
    [[ "$p" =~ ^([A-Za-z]:)?/[A-Za-z0-9/._-]*$ ]] || { _say FAIL path "'$p' has characters this script will not embed"; exit 1; }
done

# Who may ask: the user the bridge runs as, which owns its .env.
SUDOERS_USER="${SUDOERS_USER:-$(stat -c %U "$BRIDGE_DIR/.env" 2>/dev/null || true)}"
if [ -z "$SUDOERS_USER" ] && [ -n "$DRY_RUN" ]; then SUDOERS_USER=rover; fi
if [[ ! "$SUDOERS_USER" =~ ^[a-z_][a-z0-9_-]*$ ]] || [ "$SUDOERS_USER" = root ]; then
    _say FAIL sudoers "can't tell the bridge's user from $BRIDGE_DIR/.env's owner ('$SUDOERS_USER') -- set SUDOERS_USER"
    exit 1
fi

# ROBOT_ID as the bridge gets it: load_dotenv() on robot_bridge/.env (the last
# assignment wins; `export`, quotes, CRLF and an unquoted value's ' # comment'
# handled), and the bridge's own default when .env does not set it.
robot_id_from_env() {
    local file="$1" line value found=""
    [ -f "$file" ] || return 0
    while IFS= read -r line || [ -n "$line" ]; do
        line="${line%$'\r'}"
        [[ "$line" =~ ^[[:space:]]*(export[[:space:]]+)?ROBOT_ID[[:space:]]*=(.*)$ ]] || continue
        value="${BASH_REMATCH[2]}"
        value="${value#"${value%%[![:space:]]*}"}"
        if [[ "$value" == \'* ]]; then
            value="${value#\'}"; value="${value%%\'*}"
        elif [[ "$value" == \"* ]]; then
            value="${value#\"}"; value="${value%%\"*}"
        else
            [[ "$value" =~ ^(.*[^[:space:]])?[[:space:]]+# ]] && value="${BASH_REMATCH[1]}"
            value="${value%"${value##*[![:space:]]}"}"
        fi
        found="set"
        ROBOT_ID_VALUE="$value"
    done < "$file"
    [ -n "$found" ] || return 0
    ROBOT_ID_SET=1
}

ROBOT_ID_VALUE=""
ROBOT_ID_SET=""
ROBOT_ID_NOTE=""
if [ -z "$REMOVE" ]; then
    robot_id_from_env "$BRIDGE_DIR/.env"
    if [ -z "$ROBOT_ID_SET" ]; then
        ROBOT_ID_VALUE="robot-dev-01"   # robot_bridge/config.py's default
        ROBOT_ID_NOTE=" (not set in $BRIDGE_DIR/.env: the bridge's default)"
    fi
    if [[ ! "$ROBOT_ID_VALUE" =~ $ROBOT_ID_RE ]]; then
        _say FAIL robot-id "ROBOT_ID in $BRIDGE_DIR/.env is not a valid robot id (letters, digits, . _ -; at most 64)"
        exit 1
    fi
fi
ROBOT_ID="$ROBOT_ID_VALUE"

# The prerequisite: the failover watchdog, running (spec 8.4).
if [ -z "$REMOVE" ] && ! "$SYSTEMCTL" is-active --quiet "$FAILOVER_UNIT" 2>/dev/null; then
    _say FAIL failover "$FAILOVER_UNIT is not active: $NEEDS_FAILOVER"
    echo "$NEEDS_FAILOVER" >&2
    exit 1
fi

steps() {
    cat <<EOF
set -euo pipefail

# 0. What the helper needs: the system python3 with cryptography (Ubuntu's
#    python3-cryptography), and the watchdog's settings file.
python3 -I -c 'import cryptography' 2>/dev/null \\
    || { echo "python3 has no cryptography module (apt-get install python3-cryptography); nothing installed" >&2; exit 1; }
[ -f $FAILOVER_CONF ] || { echo "no $FAILOVER_CONF: $NEEDS_FAILOVER" >&2; exit 1; }

# 1. Directories: root's, closed to the bridge's user. Root loads reach.py
#    from one and trusts robot-id and the key in the other.
#    If /etc/roverhub was open to others, anything in it may have been
#    planted: step 6 then makes a fresh key rather than trust the old one.
#    No chown/chmod here or below ever follows a link (chown -h; a link is
#    refused or removed, never chmod-ed).
etc_changed=""
for d in /etc/roverhub /usr/local/lib/roverhub; do
    [ ! -L "\$d" ] || { echo "\$d is a symlink; not installed" >&2; exit 1; }
    mkdir -p "\$d"
    before="\$(stat -c '%U:%G %a' "\$d")"
    chown -h root:root "\$d"
    chmod 0755 "\$d"
    after="\$(stat -c '%U:%G %a' "\$d")"
    if [ "\$before" != "\$after" ]; then
        echo "fixed \$d: \$before -> \$after"
        [ "\$d" != /etc/roverhub ] || etc_changed=1
    else
        echo "ok    \$d: \$after"
    fi
done
others="\$(find /etc/roverhub -mindepth 1 -maxdepth 1 ! -user root -printf '%f ' 2>/dev/null || true)"
[ -z "\$others" ] || echo "NOTE  not root's in /etc/roverhub (left as they are; nothing here uses them): \$others"

# 2. reach.py: "WiFi reaches a console", pointed at this checkout's bridge.
reach_tmp="\$(mktemp)"
sed 's|^BRIDGE_DIR = ""\$|BRIDGE_DIR = "$BRIDGE_DIR"|' "$EDGE_PATH/net_failover/reach.py" > "\$reach_tmp"
grep -qx 'BRIDGE_DIR = "$BRIDGE_DIR"' "\$reach_tmp" \\
    || { rm -f "\$reach_tmp"; echo "reach.py has no BRIDGE_DIR line to set; not installed" >&2; exit 1; }
rm -f $REACH_DEST
install -o root -g root -m 0644 "\$reach_tmp" $REACH_DEST
rm -f "\$reach_tmp"

# 3. The watchdog itself, from this checkout (it reads WIFI_CHECK and loads
#    reach.py). Restarted in step 8.
rm -f $FAILOVER_BIN
install -o root -g root -m 0755 "$EDGE_PATH/net_failover/net_failover.py" $FAILOVER_BIN

# 4. The helper: a root-owned copy, never a link into the rover-owned
#    checkout. Re-run this script after an update that changes it.
rm -f $NET_BIN
install -o root -g root -m 0755 "$EDGE_PATH/scripts/roverhub-net" $NET_BIN

# 5. This robot's id, bound into every sealed password's AAD.
#    Read back only from a plain file (never through a link: it is printed),
#    and a link in its place is removed, not written through.
old_id=""
if [ -f $ROBOT_ID_FILE ] && [ ! -L $ROBOT_ID_FILE ]; then old_id="\$(head -c 80 $ROBOT_ID_FILE | head -n 1)"; fi
rm -f $ROBOT_ID_FILE
printf '%s\\n' '$ROBOT_ID' | install -o root -g root -m 0644 /dev/stdin $ROBOT_ID_FILE
[ "\$old_id" = "$ROBOT_ID" ] || echo "robot-id: \${old_id:-none} -> $ROBOT_ID"

# 6. The WiFi key: made once (or with --new-key), the private half root's alone.
#    An existing key is kept only if it is a plain file, root's, with no group
#    or other bits, in a directory that was already closed: anything else
#    may have been planted by the bridge's user (who could then open every
#    sealed password), so it is replaced -- never chown-ed or chmod-ed, which
#    would follow a link to some other file.
new_key="$NEW_KEY"
key_reason=""
if [ -n "\$new_key" ]; then
    key_reason="--new-key"
elif [ -L $KEY ]; then
    key_reason="it was a symlink"
elif [ ! -e $KEY ]; then
    key_reason="there was none"
elif [ ! -f $KEY ] || [ ! -s $KEY ]; then
    key_reason="it was not a regular, non-empty file"
else
    key_stat="\$(stat -c '%u %a' $KEY)"
    key_uid="\${key_stat%% *}"
    key_mode="\${key_stat##* }"
    if [ "\$key_uid" != 0 ]; then
        key_reason="it was not root's (uid \$key_uid)"
    elif [ \$(( 8#\$key_mode & 8#077 )) -ne 0 ]; then
        key_reason="it was open to others (mode \$key_mode)"
    elif [ -n "\${etc_changed:-}" ]; then
        key_reason="/etc/roverhub was open to others before this run"
    fi
fi
if [ -n "\$key_reason" ]; then
    rm -f $KEY
    key_tmp="\$(mktemp /etc/roverhub/.wifi-key.XXXXXX)"
    openssl ecparam -name prime256v1 -genkey -noout -out "\$key_tmp"
    chown -h root:root "\$key_tmp"
    chmod 0600 "\$key_tmp"
    mv -f "\$key_tmp" $KEY
    echo "wifi key: made a new one (\$key_reason)"
fi
pub_tmp="\$(mktemp)"
openssl pkey -in $KEY -pubout -outform DER | base64 -w0 > "\$pub_tmp"
[ -s "\$pub_tmp" ] || { rm -f "\$pub_tmp"; echo "could not read the public key from $KEY" >&2; exit 1; }
rm -f $PUB
install -o root -g root -m 0644 "\$pub_tmp" $PUB
rm -f "\$pub_tmp"

# 7. The sudoers rule: exactly \`roverhub-net request\` for the bridge's
#    user, nothing else, the environment reset (the helper's test hooks are
#    read from it). Validated before it lands.
sudoers_tmp="\$(mktemp)"
cat > "\$sudoers_tmp" <<'SUDOERS'
# roverhub-net from the console (scripts/install_robot_network.sh; SAVE_WIFI,
# FORGET_WIFI, SWITCH_WIFI). One fixed command line; the request is JSON on stdin.
Defaults!$NET_BIN env_reset
$SUDOERS_USER ALL=(root) NOPASSWD: $NET_BIN request
SUDOERS
if ! visudo -cf "\$sudoers_tmp" >/dev/null; then
    rm -f "\$sudoers_tmp"
    echo "the sudoers rule did not pass visudo -c; not installed (the console cannot change networks)" >&2
    exit 1
fi
install -m 0440 -o root -g root "\$sudoers_tmp" $SUDOERS_FILE
rm -f "\$sudoers_tmp"

# 8. The failover watchdog judges WiFi by "WiFi reaches a console" (TCP), not
#    by ping. A backup of its settings is kept when this changes them.
conf=$FAILOVER_CONF
[ -f "\$conf" ] || { echo "no \$conf: $NEEDS_FAILOVER" >&2; exit 1; }
set_lines="\$(grep -cE '^[[:space:]]*(export[[:space:]]+)?WIFI_CHECK[[:space:]]*=' "\$conf" || true)"
if [ "\$set_lines" = 1 ] && grep -qx 'WIFI_CHECK=reach' "\$conf"; then
    echo "failover: WIFI_CHECK=reach already set in \$conf"
else
    backup="\$conf.bak-\$(date +%Y%m%d-%H%M%S)"
    cp -p "\$conf" "\$backup"
    sed -i -E '/^[[:space:]]*(export[[:space:]]+)?WIFI_CHECK[[:space:]]*=/d' "\$conf"
    printf '\n# Saved WiFi from the console needs this (scripts/install_robot_network.sh).\nWIFI_CHECK=reach\n' >> "\$conf"
    echo "failover: WIFI_CHECK=reach set in \$conf (was saved as \$backup)"
fi
systemctl restart $FAILOVER_UNIT
# end of steps
EOF
}

remove_steps() {
    cat <<EOF
set -euo pipefail
# Saved networks, the WiFi key, robot-id, reach.py and WIFI_CHECK stay.
rm -f $SUDOERS_FILE $NET_BIN
EOF
}

finish() {
    echo
    if [ -n "$REMOVE" ]; then
        echo "Removed: the console can no longer change this robot's networks. Saved networks,"
        echo "the WiFi key, $ROBOT_ID_FILE, $REACH_DEST and WIFI_CHECK=reach stay."
    else
        echo "Installed. Now restart the bridge with the robot idle: it checks the sudo rule"
        echo "only when it starts."
        echo
        echo "  sudo systemctl restart roverhub-bridge"
        echo
        echo "Then Fleet > Edge device > Network shows Saved WiFi with Add enabled. The key is"
        echo "read again on every 10 s refresh, so after --new-key alone no restart is needed:"
        echo "within about 10 s the console seals passwords to the new key."
    fi
}

if [ -n "$REMOVE" ]; then
    echo
    echo "Robot network: removing the console's WiFi changes (sudoers file and helper)"
    echo
    what=remove_steps
else
    echo
    echo "Robot network: saved WiFi from the console, for robot id: $ROBOT_ID$ROBOT_ID_NOTE"
    echo "(sudo rule for $SUDOERS_USER; failover watchdog active)"
    echo
    what=steps
fi

if [ -n "$DRY_RUN" ]; then
    echo "DRY_RUN -- would run as root:"
    echo
    "$what"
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

Nothing is changed -- sudo needs a password and this script will not prompt
for one. Either re-run it in a terminal on the device as

  sudo $0 $*

or paste this whole block into a terminal on the device:

sudo bash <<'ROVERHUB_ROBOT_NETWORK'
EOF
    "$what"
    echo "ROVERHUB_ROBOT_NETWORK"
    finish
    exit 2
fi

tmp="$(mktemp)"
trap 'rm -f "$tmp"' EXIT
"$what" > "$tmp"
run_root "$tmp"
if [ -n "$REMOVE" ]; then
    _say OK removed "$SUDOERS_FILE, $NET_BIN"
else
    _say OK reach "$REACH_DEST"
    _say OK helper "$NET_BIN (a root-owned copy)"
    _say OK robot-id "$ROBOT_ID_FILE: $ROBOT_ID"
    _say OK key "$PUB"
    _say OK sudoers "$SUDOERS_FILE ($SUDOERS_USER: roverhub-net request)"
    _say OK failover "WIFI_CHECK=reach; $FAILOVER_UNIT restarted"
fi
finish
