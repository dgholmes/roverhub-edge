#!/usr/bin/env bash
#
# Generate a CycloneDDS config for the robot's wired link and export the two
# environment variables the low-level DDS middleware needs.
#
#   source roverhub-edge/scripts/setup_dds_env.sh          # interactive shell
#   roverhub-edge/scripts/setup_dds_env.sh --write-only    # systemd ExecStartPre
#
# The network interface is detected by *route to the robot*, never by name, so
# this works unchanged on a Jetson (enP8p1s0), a Raspberry Pi (eth0 / end0), or
# any other host. Never hardcode an interface name -- predictable-naming schemes
# differ per board and per OS image.
#
# This wraps vendor/dobot_quad_sdk/setup_cyclonedds_env.sh, which we can't edit
# (vendored, read-only), and fixes three things it doesn't handle:
#   1. writes to a persistent path instead of /tmp, which is wiped on reboot
#   2. also sets CYCLONEDDS_HOME, which the vendor script never sets
#   3. rejects a route that resolves via a gateway -- see the guard below
#
# Overridable: ROBOT_DDS_IP, DDS_CONFIG_PATH, DDS_DOMAIN_ID, CYCLONEDDS_HOME.

ROBOT_DDS_IP="${ROBOT_DDS_IP:-192.168.5.2}"
DDS_DOMAIN_ID="${DDS_DOMAIN_ID:-0}"

# Default config path: /etc/roverhub when we can write there (root / systemd),
# otherwise a per-user path so developers don't need sudo.
if [ -z "${DDS_CONFIG_PATH:-}" ]; then
    if [ -w /etc ] || [ "$(id -u)" = "0" ]; then
        DDS_CONFIG_PATH="/etc/roverhub/cyclonedds.xml"
    else
        DDS_CONFIG_PATH="$HOME/.config/roverhub/cyclonedds.xml"
    fi
fi

# Detect whether we were sourced. A failure must `return` when sourced -- using
# `exit` would kill the user's interactive shell.
_rh_sourced=0
(return 0 2>/dev/null) && _rh_sourced=1

_rh_fail() {
    echo "ERROR: $1" >&2
    if [ "$_rh_sourced" = "1" ]; then return 1; else exit 1; fi
}

# --- Detect the interface that routes to the robot -------------------------
# awk rather than `grep -oP`: PCRE isn't available in every grep build.
_rh_route="$(ip route get "$ROBOT_DDS_IP" 2>/dev/null)"

if [ -z "$_rh_route" ]; then
    _rh_fail "no route to robot at $ROBOT_DDS_IP. Is the wired link up with an
  address on that subnet? Check with: ip -br addr"
    return 1 2>/dev/null || exit 1
fi

# Guard the vendor script lacks: if the route resolves "via" a gateway then the
# robot is NOT on a directly-connected link, and `ip route get` has handed us the
# default-route interface -- usually WiFi. Binding DDS there means discovery
# never reaches the robot and the subscriber sits silent with no error, which is
# extremely hard to diagnose after the fact. Fail loudly instead.
if printf '%s' "$_rh_route" | grep -q ' via '; then
    _rh_fail "route to $ROBOT_DDS_IP goes via a gateway, not a direct link:
  $_rh_route
  DDS requires the robot on a directly-connected wired subnet. Refusing to bind
  DDS to the default-route interface (almost certainly WiFi, which cannot carry
  DDS)."
    return 1 2>/dev/null || exit 1
fi

DDS_INTERFACE="$(printf '%s' "$_rh_route" \
    | awk '{for (i = 1; i <= NF; i++) if ($i == "dev") { print $(i + 1); exit }}')"

if [ -z "$DDS_INTERFACE" ]; then
    _rh_fail "could not parse an interface from: $_rh_route"
    return 1 2>/dev/null || exit 1
fi

# --- Raise the kernel socket receive buffer ceiling ------------------------
# The single biggest lever for image loss, and one the vendored SDK docs never
# mention -- they only cover the DDS-level QoS map (reliability/history/
# durability), which cannot help here.
#
# A 640x480 16UC1 depth frame is 614400 bytes and fragments into ~440 RTPS
# fragments. Under best_effort -- which is what the SDK prescribes for image
# data -- losing ONE fragment discards the entire reassembled sample. Those
# fragments arrive as a single back-to-back burst, so the whole frame has to fit
# in the socket receive buffer or the tail is dropped by the kernel before
# Cyclone ever sees it.
#
# Cyclone *requests* 1MiB and silently accepts whatever it gets; Linux caps the
# grant at net.core.rmem_max, commonly ~208KB by default. That is a third of one
# depth frame. Raising that ceiling is the only way to give the XML below room to
# ask for more -- the XML alone cannot exceed it.
_rh_want_rcvbuf=8388608      # 8 MiB: ~13 depth frames of headroom
_rh_want_rmem=16777216       # 16 MiB ceiling, so the 8 MiB request is grantable
_rh_have_rmem="$(cat /proc/sys/net/core/rmem_max 2>/dev/null)"

if [ -n "$_rh_have_rmem" ] && [ "$_rh_have_rmem" -lt "$_rh_want_rmem" ]; then
    if sudo -n sysctl -q -w "net.core.rmem_max=$_rh_want_rmem" 2>/dev/null; then
        echo "net.core.rmem_max: raised $_rh_have_rmem -> $_rh_want_rmem"
        _rh_have_rmem="$_rh_want_rmem"
        # Persist it, or the next reboot silently reverts to a value too small
        # for one depth frame and image loss returns with no visible cause.
        printf 'net.core.rmem_max = %s\n' "$_rh_want_rmem" \
            | sudo -n tee /etc/sysctl.d/60-roverhub-dds.conf >/dev/null 2>&1 \
            && echo "net.core.rmem_max: persisted to /etc/sysctl.d/60-roverhub-dds.conf"
    else
        # Not fatal -- DDS still runs, it just drops large samples under load.
        # Warn rather than fail, so a developer without sudo can still work.
        echo "WARNING: net.core.rmem_max is $_rh_have_rmem, want >= $_rh_want_rmem." >&2
        echo "         Large samples (camera frames) will be dropped whole under" >&2
        echo "         load. To fix, as root:" >&2
        echo "           sudo sysctl -w net.core.rmem_max=$_rh_want_rmem" >&2
        echo "           echo 'net.core.rmem_max = $_rh_want_rmem' | sudo tee /etc/sysctl.d/60-roverhub-dds.conf" >&2
        echo "         then re-run this script to regenerate the config." >&2
    fi
fi

# NEVER request more than the kernel can grant. SocketReceiveBufferSize/@min is
# a hard REQUIREMENT, not a hint: when Cyclone cannot obtain it, it refuses to
# create the DomainParticipant and the bridge does not start at all. Measured on
# the Jetson -- with rmem_max at its 212992 default, min="8 MiB" fails outright
# while min="200 KiB" succeeds. A config that silently costs us frames is bad; a
# config that stops the bridge booting is far worse, so clamp to what is
# actually available and let the warning above carry the loss of headroom.
_rh_rcvbuf="$_rh_want_rcvbuf"
if [ -n "$_rh_have_rmem" ] && [ "$_rh_have_rmem" -lt "$_rh_rcvbuf" ]; then
    _rh_rcvbuf="$_rh_have_rmem"
fi

if [ -n "$_rh_have_rmem" ]; then
    _rh_rcvbuf_element="<SocketReceiveBufferSize min=\"$_rh_rcvbuf B\" />"
else
    # Could not read the ceiling, so any @min we pick might be ungrantable and
    # take the whole bridge down with it. Omitting the element leaves Cyclone's
    # own behaviour -- request 1MiB, accept whatever the kernel gives -- which
    # cannot fail. Less headroom, but it always boots.
    _rh_rcvbuf_element="<!-- SocketReceiveBufferSize omitted: could not read /proc/sys/net/core/rmem_max -->"
    echo "WARNING: /proc/sys/net/core/rmem_max unreadable; leaving the DDS receive" >&2
    echo "         buffer at Cyclone's default. Large camera frames may be lost." >&2
fi

# --- Write the config -----------------------------------------------------
# Element form matters: CycloneDDS wants <Interfaces><NetworkInterface name=.../>.
# The older <NetworkInterfaceAddress> element is silently IGNORED by current
# Cyclone versions -- it doesn't error, it just falls back to auto-selecting the
# default-route interface, producing the same silent no-data failure as above.
mkdir -p "$(dirname "$DDS_CONFIG_PATH")" || _rh_fail "cannot create $(dirname "$DDS_CONFIG_PATH")"

cat > "$DDS_CONFIG_PATH" <<XMLEOF
<?xml version="1.0" encoding="UTF-8" ?>
<!-- Generated by roverhub-edge/scripts/setup_dds_env.sh -- do not edit by hand.
     Interface was detected by route to $ROBOT_DDS_IP at generation time. -->
<CycloneDDS xmlns="https://cdds.io/config" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:schemaLocation="https://cdds.io/config https://raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/master/etc/cyclonedds.xsd">
    <Domain Id="$DDS_DOMAIN_ID">
        <General>
            <Interfaces>
                <NetworkInterface name="$DDS_INTERFACE" priority="default" multicast="true" />
            </Interfaces>
            <AllowMulticast>spdp</AllowMulticast>
            <!-- 65500B is the max UDP payload (default 14720B). Worth knowing:
                 FragmentSize stays at its 1344B default, so Cyclone packs ~48
                 DDS fragments into one 65KB datagram, which IP-fragments into
                 ~44 Ethernet frames at MTU 1500 -- lose any one and all 48 go.
                 That is a good trade on a clean dedicated link ONLY with a
                 receive buffer big enough to absorb the burst, which is what
                 the sysctl above and SocketReceiveBufferSize below provide.
                 If loss persists after those, measure with FragmentSize raised
                 to near the path MTU before changing this. -->
            <MaxMessageSize>65500B</MaxMessageSize>
            <DontRoute>true</DontRoute>
        </General>
        <Discovery>
            <EnableTopicDiscoveryEndpoints>true</EnableTopicDiscoveryEndpoints>
        </Discovery>
        <Internal>
            <!-- Cyclone requests 1MiB by default and accepts whatever the
                 kernel grants. One depth frame is 614400B and arrives as a
                 single burst of ~440 fragments, so 1MiB leaves no headroom for
                 two RGB streams alongside it. @min is a hard requirement -- an
                 ungrantable value makes participant creation FAIL -- so the
                 value below is clamped to net.core.rmem_max by the script. -->
            $_rh_rcvbuf_element
            <!-- How many partially-received samples can be reassembled at once.
                 The best_effort default is 4, which is what every camera topic
                 uses; we run two RGB streams and can add depth, each with
                 hundreds of fragments in flight. A sample that finds no defrag
                 slot is discarded whole, with no error anywhere. -->
            <DefragUnreliableMaxSamples>32</DefragUnreliableMaxSamples>
            <DefragReliableMaxSamples>32</DefragReliableMaxSamples>
            <Watermarks>
                <WhcHigh>500kB</WhcHigh>
            </Watermarks>
        </Internal>
    </Domain>
</CycloneDDS>
XMLEOF

export CYCLONEDDS_URI="file://$DDS_CONFIG_PATH"
export CYCLONEDDS_HOME="${CYCLONEDDS_HOME:-/usr/local/}"
export DDS_INTERFACE

echo "DDS interface : $DDS_INTERFACE (routed to $ROBOT_DDS_IP)"
echo "DDS config    : $DDS_CONFIG_PATH (domain $DDS_DOMAIN_ID)"
echo "CYCLONEDDS_URI : $CYCLONEDDS_URI"
echo "CYCLONEDDS_HOME: $CYCLONEDDS_HOME"

if [ "$_rh_sourced" != "1" ]; then
    echo
    echo "NOTE: not sourced, so the exports above are gone when this exits."
    echo "      The config file IS written (that's what --write-only is for)."
    echo "      For an interactive shell run:  source ${BASH_SOURCE[0]}"
fi
