#!/usr/bin/env bash
# Installs the perception service on an edge device (guide 14).
#
#   scripts/install_perception.sh                          # Jetson (default host)
#   EDGE_HOST=10.0.12.4 scripts/install_perception.sh     # another device
#
# RUN ON YOUR DEV MACHINE. It SSHes to the device and:
#   1. checks the device's roverhub-edge already has perception/ (deploy first);
#   2. makes perception/.venv with --system-site-packages, so the system OpenCV
#      (GStreamer, hardware decode) and TensorRT stay visible;
#   3. installs requirements.txt, onnxruntime-gpu from the Jetson AI Lab
#      JP6/cu126 index, and shared/ (editable);
#   4. proves onnxruntime offers TensorrtExecutionProvider;
#   5. copies the exported models from this machine's perception/models/;
#   6. writes perception/.env from .env.example if absent, taking the broker,
#      site, robot and device key from robot_bridge/.env on the device;
#   7. stages the systemd unit. Where sudo wants a password (the Jetson) it
#      prints the commands instead of running them.
# Re-running is safe: every step skips what is already done.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-/home/rover/roverhub/roverhub-edge}"
EDGE_SHARED_PATH="${EDGE_SHARED_PATH:-/home/rover/roverhub/shared}"
ORT_INDEX="${ORT_INDEX:-https://pypi.jetson-ai-lab.io/jp6/cu126}"
UNIT_NAME="roverhub-perception.service"
MODELS=(dfine_s.onnx vitpose_plus_s.onnx face_detection_yunet_2023mar.onnx)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_MODELS="$SCRIPT_DIR/../perception/models"
UNIT_SRC="$SCRIPT_DIR/../deploy/$UNIT_NAME"
P="$EDGE_PATH/perception"
VPY="$P/.venv/bin/python"

_ssh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "${EDGE_USER}@${EDGE_HOST}" "$@"; }
_say() { printf '  %-8s %-22s %s\n' "$1" "$2" "${3:-}"; }

echo
echo "Installing perception on ${EDGE_USER}@${EDGE_HOST}"
echo

_ssh true 2>/dev/null || { _say FAIL ssh "cannot reach ${EDGE_USER}@${EDGE_HOST}"; exit 1; }
_say OK ssh reachable

_ssh "test -f $P/main.py" || {
    _say FAIL code "no $P/main.py -- deploy roverhub-edge with perception/ first (update_edge.sh)"
    exit 1
}
_say OK code "$P"

code="$(_ssh "curl -s -o /dev/null -w '%{http_code}' -L $ORT_INDEX/onnxruntime-gpu/" | tr -d '\r')"
[ "$code" = 200 ] || {
    _say FAIL index "$ORT_INDEX answered HTTP $code -- set ORT_INDEX to a working JP6 index"
    exit 1
}
_say OK index "$ORT_INDEX"

_ssh "test -x $VPY || python3 -m venv --system-site-packages $P/.venv" || { _say FAIL venv "could not create"; exit 1; }
_say OK venv "$P/.venv"

_ssh "$VPY -m pip install -q --upgrade pip >/dev/null && \
      $VPY -m pip install -q -r $P/requirements.txt && \
      $VPY -m pip install -q --extra-index-url $ORT_INDEX onnxruntime-gpu && \
      $VPY -m pip install -q -e $EDGE_SHARED_PATH" || { _say FAIL pip "install failed (re-run to see pip's output above)"; exit 1; }
_say OK packages "requirements, onnxruntime-gpu, shared"

providers="$(_ssh "$VPY -c 'import onnxruntime as o; print(\",\".join(o.get_available_providers()))'" | tr -d '\r')"
case "$providers" in
    *TensorrtExecutionProvider*) _say OK tensorrt "$providers" ;;
    *) _say FAIL tensorrt "onnxruntime offers only: $providers"; exit 1 ;;
esac
_ssh "$VPY -c 'import cv2; assert \"GStreamer:                   YES\" in cv2.getBuildInformation()'" \
    && _say OK opencv "system OpenCV with GStreamer" \
    || _say WARN opencv "this venv's OpenCV has no GStreamer -- a pip opencv is shadowing the system one"

_ssh "mkdir -p $P/models"
for m in "${MODELS[@]}"; do
    if [ ! -f "$LOCAL_MODELS/$m" ]; then
        _say FAIL model "$m missing locally -- run perception/tools/export_models.py first"; exit 1
    fi
    local_size=$(wc -c <"$LOCAL_MODELS/$m" | tr -d ' ')
    remote_size=$(_ssh "stat -c %s $P/models/$m 2>/dev/null" | tr -d '\r')
    if [ "$local_size" = "$remote_size" ]; then
        _say OK model "$m (already there)"
    else
        scp -q -o BatchMode=yes "$LOCAL_MODELS/$m" "${EDGE_USER}@${EDGE_HOST}:$P/models/$m" \
            && _say OK model "$m copied" || { _say FAIL model "$m copy failed"; exit 1; }
    fi
done

if _ssh "test -f $P/.env"; then
    _say OK env "$P/.env kept as it is"
else
    _ssh "cd $P && cp .env.example .env && \
          for k in CLOUD_MQTT_URL SITE_ID ROBOT_ID CLOUD_API_URL CLOUD_API_KEY; do \
              v=\$(grep -E \"^\$k=\" ../robot_bridge/.env 2>/dev/null | tail -1 | cut -d= -f2-); \
              [ -n \"\$v\" ] || continue; \
              if grep -qE \"^#? ?\$k=\" .env; then sed -i -E \"s|^#? ?\$k=.*|\$k=\$v|\" .env; else echo \"\$k=\$v\" >> .env; fi; \
          done" && _say OK env "written from .env.example + robot_bridge/.env" || { _say FAIL env "could not write"; exit 1; }
fi

scp -q -o BatchMode=yes "$UNIT_SRC" "${EDGE_USER}@${EDGE_HOST}:/tmp/$UNIT_NAME" || { _say FAIL copy "unit file"; exit 1; }
_say OK unit "staged at /tmp/$UNIT_NAME"

if ! _ssh "sudo -n true" 2>/dev/null; then
    _say SKIP sudo "not passwordless on this device"
    echo
    echo "Perception is installed but the service is NOT. On the device run:"
    echo
    echo "  ssh ${EDGE_USER}@${EDGE_HOST}"
    echo "  sudo install -m 644 /tmp/$UNIT_NAME /etc/systemd/system/$UNIT_NAME"
    echo "  sudo systemctl daemon-reload && sudo systemctl enable --now $UNIT_NAME"
    echo
    echo "The first start builds TensorRT engines (minutes per model); follow it with"
    echo "  journalctl -u $UNIT_NAME -f"
    echo
    exit 2
fi

_ssh "sudo -n install -m 644 /tmp/$UNIT_NAME /etc/systemd/system/$UNIT_NAME \
    && sudo -n systemctl daemon-reload && sudo -n systemctl enable --now $UNIT_NAME" >/dev/null 2>&1 \
    || { _say FAIL enable "see journalctl -u $UNIT_NAME"; exit 1; }
sleep 3
_ssh "systemctl is-active --quiet $UNIT_NAME" && _say OK active "$UNIT_NAME" \
    || { _say FAIL active "journalctl -u $UNIT_NAME -n 30"; exit 1; }
echo
echo "First start builds TensorRT engines (minutes per model): journalctl -u $UNIT_NAME -f"
echo
