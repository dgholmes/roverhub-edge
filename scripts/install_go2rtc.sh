#!/usr/bin/env bash
# Installs go2rtc + ffmpeg on an edge device, for VIDEO_SOURCE=rtsp.
#
#   scripts/install_go2rtc.sh                          # Jetson (default host)
#   EDGE_HOST=10.0.12.4 scripts/install_go2rtc.sh     # Raspberry Pi
#
# go2rtc relays the robot's own H.264 RTSP stream to the browser as WebRTC
# (robot_bridge/video_relay.py). ffmpeg is only for SNAPSHOT stills
# (go2rtc's /api/frame.jpeg); live video works without it.
#
# This installs, it does not switch over: the bridge keeps serving DDS/MJPEG until
# its .env says VIDEO_SOURCE=rtsp. Needs sudo ON THE DEVICE for the unit and
# ffmpeg; where sudo wants a password (the Jetson) it prints the commands instead.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-/home/rover/roverhub/roverhub-edge}"
BIN_DIR="${BIN_DIR:-/home/rover/roverhub/bin}"
# The version the robot itself runs (its RTSP server reports s=go2rtc/1.9.10).
GO2RTC_VERSION="${GO2RTC_VERSION:-v1.9.10}"
UNIT_NAME="roverhub-go2rtc.service"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT_SRC="$SCRIPT_DIR/../deploy/$UNIT_NAME"

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

echo
echo "Installing go2rtc $GO2RTC_VERSION on ${EDGE_USER}@${EDGE_HOST}"
echo

_ssh true 2>/dev/null || { _say FAIL ssh "cannot reach ${EDGE_USER}@${EDGE_HOST}"; exit 1; }
_say OK ssh reachable

# The unit reads its config from the deployed repo.
_ssh "test -f $EDGE_PATH/deploy/go2rtc.yaml" || {
    _say FAIL config "no deploy/go2rtc.yaml at $EDGE_PATH -- deploy the repo first (update_edge.sh)"
    exit 1
}
_say OK config "$EDGE_PATH/deploy/go2rtc.yaml"

case "$(_ssh uname -m | tr -d '\r')" in
    aarch64) asset=go2rtc_linux_arm64 ;;
    x86_64)  asset=go2rtc_linux_amd64 ;;
    *) _say FAIL arch "unsupported: $(_ssh uname -m)"; exit 1 ;;
esac

installed="$(_ssh "$BIN_DIR/go2rtc -version 2>/dev/null | head -1" | tr -d '\r')"
if [[ "$installed" == *"${GO2RTC_VERSION#v}"* ]]; then
    _say OK go2rtc "already $installed"
else
    _ssh "mkdir -p $BIN_DIR && curl -fsSL -o $BIN_DIR/go2rtc.part \
        https://github.com/AlexxIT/go2rtc/releases/download/$GO2RTC_VERSION/$asset \
        && chmod +x $BIN_DIR/go2rtc.part && mv $BIN_DIR/go2rtc.part $BIN_DIR/go2rtc" || {
        _say FAIL download "$asset $GO2RTC_VERSION"
        exit 1
    }
    _say OK go2rtc "$(_ssh "$BIN_DIR/go2rtc -version 2>/dev/null | head -1" | tr -d '\r')"
fi

scp -q -o BatchMode=yes "$UNIT_SRC" "${EDGE_USER}@${EDGE_HOST}:/tmp/$UNIT_NAME" || { _say FAIL copy "unit file"; exit 1; }
_say OK copy "staged at /tmp/$UNIT_NAME"

need_ffmpeg=1
_ssh "command -v ffmpeg >/dev/null" && need_ffmpeg=0

if ! _ssh "sudo -n true" 2>/dev/null; then
    _say SKIP sudo "not passwordless on this device"
    echo
    echo "go2rtc is downloaded but the service is NOT installed. On the device run:"
    echo
    echo "  ssh ${EDGE_USER}@${EDGE_HOST}"
    [ "$need_ffmpeg" = 1 ] && echo "  sudo apt-get install -y ffmpeg"
    echo "  sudo install -m 644 /tmp/$UNIT_NAME /etc/systemd/system/$UNIT_NAME"
    echo "  sudo systemctl daemon-reload && sudo systemctl enable --now $UNIT_NAME"
    echo
    exit 2
fi

if [ "$need_ffmpeg" = 1 ]; then
    _ssh "sudo -n DEBIAN_FRONTEND=noninteractive apt-get install -y -qq ffmpeg >/dev/null" && _say OK ffmpeg installed \
        || _say WARN ffmpeg "install failed -- live video still works, SNAPSHOT will not"
else
    _say OK ffmpeg present
fi

_ssh "sudo -n install -m 644 /tmp/$UNIT_NAME /etc/systemd/system/$UNIT_NAME \
    && sudo -n systemctl daemon-reload && sudo -n systemctl enable --now $UNIT_NAME" >/dev/null 2>&1 \
    || { _say FAIL enable "see journalctl -u $UNIT_NAME"; exit 1; }
sleep 3
if _ssh "systemctl is-active --quiet $UNIT_NAME"; then
    _say OK active "$UNIT_NAME"
else
    _say FAIL active "journalctl -u $UNIT_NAME -n 30"
    exit 1
fi

echo
echo "Next: set VIDEO_SOURCE=rtsp in $EDGE_PATH/robot_bridge/.env and restart the bridge."
echo "Check the robot's stream through go2rtc on the device:"
echo "  curl -s http://127.0.0.1:1984/api/streams | head"
echo
