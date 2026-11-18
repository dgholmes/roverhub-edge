#!/usr/bin/env bash
#
# Is this edge device's WiFi kept awake, and will it still be after a reboot?
#
#   roverhub-edge/scripts/check_wifi_power.sh                      # Jetson
#   EDGE_HOST=10.0.12.4 roverhub-edge/scripts/check_wifi_power.sh  # the Pi
#
# RUN THIS ON YOUR DEV MACHINE. It SSHes to the device. Read-only: it changes
# nothing, so it is safe against a live bridge. preflight.sh runs it.
#
# Exit 0: clean. 1: WiFi power saving is on, or will come back on at the next
# boot. 2: could not check (device unreachable).
#
# WHY. On 2026-11-18 rover-jetson's WiFi stalled for up to 17 s at a time while
# staying connected -- 21.7 % ping loss, MQTT dropped, the cloud-loss policy
# fired. `iw` said power save was OFF. The RTL8822CE's out-of-tree driver has a
# power-saving switch of its own (rtw_power_mgnt, rtw_ips_mode) that iw and
# NetworkManager can neither see nor change, and it was on. So this checks both
# layers, and checks the setting is in /etc/modprobe.d -- a value set only for
# the running boot is not a fix. See root repo
# docs/audit/2026-11-18-jetson-wifi-stalls.md and guide 06 section 4 step 4.
#
# Sourced with WIFI_CHECK_LIB=1 it defines its functions and returns (the tests).

set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF_SRC="$SCRIPT_DIR/../deploy/rtl8822ce.conf"

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-6s %-22s %s\n' "$1" "$2" "${3:-}"; }

# The options line deploy/rtl8822ce.conf ships, or nothing if it is missing.
repo_options_line() {
    [ -f "$CONF_SRC" ] && grep -m1 '^options rtl8822ce ' "$CONF_SRC" | tr -d '\r'
}

# wifi_verdict MODULE IW_POWER_SAVE POWER_MGNT IPS_MODE INSTALLED_LINE REPO_LINE
#
#   MODULE          the WiFi interface's driver module; empty when there is no WiFi
#   IW_POWER_SAVE   "on" / "off" from `iw dev <if> get power_save`
#   POWER_MGNT      /sys/module/<module>/parameters/rtw_power_mgnt (rtl8822ce only)
#   IPS_MODE        /sys/module/<module>/parameters/rtw_ips_mode   (rtl8822ce only)
#   INSTALLED_LINE  the first `options <module> ...` line in /etc/modprobe.d
#   REPO_LINE       the line deploy/rtl8822ce.conf ships
#
# Prints one line per finding. Returns 0 when clean, 1 when anything would let
# the radio doze now or after the next boot.
wifi_verdict() {
    local module="$1" iw_ps="$2" pm="$3" ips="$4" installed="$5" repo="$6" bad=0

    if [ -z "$module" ]; then
        _say OK wifi "no WiFi interface -- nothing to keep awake"
        return 0
    fi

    case "$iw_ps" in
        off) _say OK "power save (iw/NM)" "off" ;;
        on)  _say FAIL "power save (iw/NM)" "ON -- the radio dozes between packets"; bad=1 ;;
        *)   _say WARN "power save (iw/NM)" "could not read it (${iw_ps:-nothing})" ;;
    esac

    if [ "$module" != "rtl8822ce" ]; then
        _say OK driver "$module -- no driver-level power saving known for it"
        return "$bad"
    fi

    if [ "$pm" = 0 ] && [ "$ips" = 0 ]; then
        _say OK "driver power saving" "off (rtw_power_mgnt=0, rtw_ips_mode=0)"
    else
        _say FAIL "driver power saving" "ON (rtw_power_mgnt=${pm:-?}, rtw_ips_mode=${ips:-?}) -- the WiFi will stall"
        bad=1
    fi

    if [[ "$installed" == *rtw_power_mgnt=0* && "$installed" == *rtw_ips_mode=0* ]]; then
        _say OK "survives a reboot" "/etc/modprobe.d sets both"
        if [ "$pm" != 0 ] || [ "$ips" != 0 ]; then
            _say "" "" "installed but not loaded yet -- reboot the device"
        fi
        if [ -n "$repo" ] && [ "$installed" != "$repo" ]; then
            _say WARN "deploy/rtl8822ce.conf" "the device's line differs from the repo's (a country code?):"
            _say "" "" "device: $installed"
            _say "" "" "repo:   $repo"
        fi
    else
        _say FAIL "survives a reboot" "NO -- nothing in /etc/modprobe.d sets rtw_power_mgnt=0 and rtw_ips_mode=0"
        [ -n "$installed" ] && _say "" "" "found: $installed"
        bad=1
    fi
    return "$bad"
}

_print_fix() {
    cat <<'EOF'

  To fix, on the device (the Jetson's sudo asks for a password):
    sudo nmcli connection modify "<wifi-profile>" 802-11-wireless.powersave 2
    sudo cp ~/roverhub/roverhub-edge/deploy/rtl8822ce.conf /etc/modprobe.d/
    sudo reboot
  then re-run this. Lie the robot down first: the reboot cuts the bridge.
  Guide 06 section 4 step 4 has the whole procedure.
EOF
}

if [ "${WIFI_CHECK_LIB:-}" = 1 ]; then
    return 0 2>/dev/null || exit 0
fi

echo
echo "WiFi power check for ${EDGE_USER}@${EDGE_HOST}"
echo

if ! _ssh true 2>/dev/null; then
    _say FAIL ssh "cannot reach ${EDGE_USER}@${EDGE_HOST} -- see guide 07 section 1"
    echo
    exit 2
fi

# One round trip, key=value lines. Every probe tolerates its own failure: a
# missing interface, module or file reads as empty, which wifi_verdict handles.
remote=$(_ssh '
W=$(iw dev 2>/dev/null | awk "/Interface/{print \$2; exit}")
echo "iface=$W"
[ -n "$W" ] || exit 0
M=$(basename "$(readlink -f /sys/class/net/$W/device/driver/module 2>/dev/null)" 2>/dev/null)
echo "module=$M"
echo "iw_ps=$(iw dev $W get power_save 2>/dev/null | awk "{print \$NF}")"
echo "pm=$(cat /sys/module/$M/parameters/rtw_power_mgnt 2>/dev/null)"
echo "ips=$(cat /sys/module/$M/parameters/rtw_ips_mode 2>/dev/null)"
echo "installed=$(grep -h "^options $M " /etc/modprobe.d/*.conf 2>/dev/null | head -1)"
echo "link=$(iw dev $W link 2>/dev/null | awk "/freq/{f=\$2} /signal/{s=\$2\" \"\$3} END{print f\" MHz, \"s}")"
')
_val() { printf '%s\n' "$remote" | sed -n "s/^$1=//p" | head -1 | tr -d '\r'; }

iface=$(_val iface)
if [ -n "$iface" ]; then
    _say INFO interface "$iface ($(_val module)), $(_val link)"
fi

wifi_verdict "$(_val module)" "$(_val iw_ps)" "$(_val pm)" "$(_val ips)" "$(_val installed)" "$(repo_options_line)"
status=$?

echo
if [ "$status" -eq 0 ]; then
    echo "VERDICT: the WiFi is kept awake, and stays that way after a reboot."
else
    echo "VERDICT: the WiFi can doze -- expect stalls of seconds, dropped MQTT, and the"
    echo "         cloud-loss policy lying the robot down."
    _print_fix
fi
echo
exit "$status"
