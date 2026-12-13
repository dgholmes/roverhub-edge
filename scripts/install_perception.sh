#!/usr/bin/env bash
# Installs the perception service on an edge device (guide 14).
#
#   scripts/install_perception.sh                          # Jetson (default host)
#   EDGE_HOST=10.0.12.4 scripts/install_perception.sh     # another device
#
# RUN ON YOUR DEV MACHINE. It SSHes to the device and:
#   1. checks the device's roverhub-edge already has perception/ (deploy first);
#   2. checks every GStreamer element the camera pipeline uses is installed
#      (perception/frames.py build_gst_pipeline), naming the apt package for
#      any that is missing -- h264parse is not on the stock Jetson image;
#   3. makes perception/.venv with --system-site-packages, so the system OpenCV
#      (GStreamer, hardware decode) and TensorRT stay visible;
#   4. installs requirements.txt, onnxruntime-gpu from the Jetson AI Lab
#      JP6/cu126 index, and shared/ (editable);
#   5. proves onnxruntime offers TensorrtExecutionProvider;
#   6. copies the exported models from this machine's perception/models/;
#   7. writes perception/.env from .env.example if absent, taking the broker,
#      site, robot and device key from robot_bridge/.env on the device;
#   8. builds the TensorRT engines with `main.py --build-engines`, here in the
#      ssh session and NOT inside the unit: a build needs ~4 GB, more than the
#      unit's MemoryMax, and the service refuses to build (guide 14 section 2.2);
#   9. stages the systemd unit under the home directory ($STAGE_DIR -- not
#      /tmp, which the Jetson wipes on every boot). Where sudo wants a password
#      (the Jetson) it prints the commands instead of running them.
# Re-running is safe: every step skips what is already done.
set -uo pipefail

EDGE_USER="${EDGE_USER:-rover}"
EDGE_HOST="${EDGE_HOST:-10.0.12.116}"
EDGE_PATH="${EDGE_PATH:-/home/rover/roverhub/roverhub-edge}"
EDGE_SHARED_PATH="${EDGE_SHARED_PATH:-/home/rover/roverhub/shared}"
STAGE_DIR="${STAGE_DIR:-/home/${EDGE_USER}/roverhub/staging}"
ORT_INDEX="${ORT_INDEX:-https://pypi.jetson-ai-lab.io/jp6/cu126}"
UNIT_NAME="roverhub-perception.service"
MODELS=(dfine_s.onnx vitpose_plus_s.onnx face_detection_yunet_2023mar.onnx)
# element:apt package, for every element of frames.build_gst_pipeline() on a
# Jetson (hardware decode). perception/tests/test_deploy.py keeps this list in
# step with the pipeline string.
GST_ELEMENTS=(
    rtspsrc:gstreamer1.0-plugins-good
    rtph264depay:gstreamer1.0-plugins-good
    h264parse:gstreamer1.0-plugins-bad
    nvv4l2decoder:nvidia-l4t-gstreamer
    nvvidconv:nvidia-l4t-gstreamer
    videoconvert:gstreamer1.0-plugins-base
    appsink:gstreamer1.0-plugins-base
)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_MODELS="$SCRIPT_DIR/../perception/models"
UNIT_SRC="$SCRIPT_DIR/../deploy/$UNIT_NAME"
P="$EDGE_PATH/perception"
VPY="$P/.venv/bin/python"
STAGED="$STAGE_DIR/$UNIT_NAME"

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

# Before anything slow: without these perception installs, builds its engines,
# then reports "unavailable" forever with "RTSP ... could not open".
_ssh "command -v gst-inspect-1.0 >/dev/null 2>&1" || {
    _say FAIL gstreamer "no gst-inspect-1.0 -- on the device: sudo apt-get install -y gstreamer1.0-tools"
    exit 1
}
names=""
for pair in "${GST_ELEMENTS[@]}"; do names="$names ${pair%%:*}"; done
missing="$(_ssh "for e in$names; do gst-inspect-1.0 \$e >/dev/null 2>&1 || echo \$e; done" | tr -d '\r')"
if [ -n "$missing" ]; then
    pkgs=""
    for e in $missing; do
        for pair in "${GST_ELEMENTS[@]}"; do
            if [ "${pair%%:*}" = "$e" ]; then
                case " $pkgs " in *" ${pair#*:} "*) ;; *) pkgs="$pkgs ${pair#*:}" ;; esac
            fi
        done
    done
    _say FAIL gstreamer "missing element(s): $(echo $missing)"
    echo
    echo "The camera pipeline cannot run without them. On the device:"
    echo
    echo "  ssh -t ${EDGE_USER}@${EDGE_HOST} \"sudo apt-get install -y${pkgs}\""
    echo
    echo "then re-run this script."
    exit 1
fi
_say OK gstreamer "all ${#GST_ELEMENTS[@]} pipeline elements present"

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
    # perception/tools/seed_env.py copies the shared keys verbatim (no sed: a
    # device key may hold & or |) and writes the file 0600 -- it holds the key.
    _ssh "cd $P && python3 tools/seed_env.py ../robot_bridge/.env .env.example .env" \
        && _say OK env "written from .env.example + robot_bridge/.env (mode 600)" \
        || { _say FAIL env "could not write"; exit 1; }
fi
_ssh "chmod 600 $P/.env" || _say WARN env "could not make $P/.env private"

# TensorRT engines: built here, in this ssh session's cgroup, never in the
# unit's. A running service holds ~2.6 GB of its own, and a build beside it
# would push the device into swap, so with the service up this step is skipped.
if _ssh "systemctl is-active --quiet $UNIT_NAME"; then
    _say SKIP engines "$UNIT_NAME is running; if a model changed, stop it and re-run"
else
    _say ... engines "building (7-9 min the first time, ~4 GB; keep the robot parked)"
    # Through start_perception.sh, as the unit starts it: with connection modes
    # the broker and key come from the mode file, not perception/.env.
    _ssh "cd $P && ./start_perception.sh --build-engines" \
        || { _say FAIL engines "build failed -- see the log above"; exit 1; }
    _say OK engines "built and marked in $P/models/trt_cache"
fi

# Staged under the home directory, not /tmp: the Jetson wipes /tmp on every
# boot, and a reboot between this script and the sudo commands below would
# leave "install: cannot stat".
_ssh "mkdir -p $STAGE_DIR" && scp -q -o BatchMode=yes "$UNIT_SRC" "${EDGE_USER}@${EDGE_HOST}:$STAGED" \
    || { _say FAIL copy "unit file to $STAGED"; exit 1; }
_say OK unit "staged at $STAGED"

if ! _ssh "sudo -n true" 2>/dev/null; then
    _say SKIP sudo "not passwordless on this device"
    cat <<EOF

Perception is installed but the service is NOT -- sudo needs a password, and
this script has no terminal to type it into. Run these three commands:

  ssh ${EDGE_USER}@${EDGE_HOST}
  sudo install -m 644 $STAGED /etc/systemd/system/$UNIT_NAME
  sudo systemctl daemon-reload && sudo systemctl enable --now $UNIT_NAME

Then check it (the engines are already built, so it is live within seconds):

  systemctl status $UNIT_NAME --no-pager
  journalctl -u $UNIT_NAME -n 20 --no-pager

EOF
    exit 2
fi

_ssh "sudo -n install -m 644 $STAGED /etc/systemd/system/$UNIT_NAME \
    && sudo -n systemctl daemon-reload && sudo -n systemctl enable --now $UNIT_NAME" >/dev/null 2>&1 \
    || { _say FAIL enable "see journalctl -u $UNIT_NAME"; exit 1; }
sleep 3
_ssh "systemctl is-active --quiet $UNIT_NAME" && _say OK active "$UNIT_NAME" \
    || { _say FAIL active "journalctl -u $UNIT_NAME -n 30"; exit 1; }
echo
echo "Follow it with: journalctl -u $UNIT_NAME -f"
echo
