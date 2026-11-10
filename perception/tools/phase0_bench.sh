#!/usr/bin/env bash
# Phase-0 Jetson budget benchmark for the AI detection module.
#
# Two halves, one file:
#
#   On the dev machine -- copy tools + models to the device, then run there:
#     perception/tools/phase0_bench.sh push [rover@10.0.12.116]
#
#   On the device (what `push` runs over ssh):
#     ~/roverhub/perception-dev/tools/phase0_bench.sh run
#
# `run` does, for each model, TensorRT FP16 via trtexec twice -- idle, and with
# stress.py (2.5 GiB held + GPU kept busy, the SLAM/Nav2 stand-in) running --
# then measures H.264 decode of the robot's front camera (hardware nvv4l2decoder
# via GStreamer, and OpenCV's software FFmpeg path for comparison), with
# tegrastats logging throughout. Results land in ~/roverhub/perception-dev/results/
# and a summary table is printed at the end.
#
# It only reads: it never commands the robot, never touches
# ~/roverhub/roverhub-edge, and leaves the bridge and go2rtc running.
set -euo pipefail

HOST_DEFAULT="rover@10.0.12.116"
DEV_DIR='~/roverhub/perception-dev'
TRTEXEC=/usr/src/tensorrt/bin/trtexec
DURATION=${DURATION:-30}
RTSP_URL=${RTSP_URL:-rtsp://192.168.5.2:8554/camera1}

push() {
  local host=${1:-$HOST_DEFAULT}
  local here; here=$(cd "$(dirname "$0")" && pwd)
  local models="$here/../models"
  ssh -o BatchMode=yes "$host" "mkdir -p $DEV_DIR/tools $DEV_DIR/models"
  scp -q "$here/phase0_bench.sh" "$here/stress.py" "$host:$DEV_DIR/tools/"
  scp -q "$models"/*.onnx "$host:$DEV_DIR/models/"
  ssh -o BatchMode=yes "$host" "bash $DEV_DIR/tools/phase0_bench.sh run"
}

# --- device side ------------------------------------------------------------

# name | onnx file | extra trtexec args
MODELS=(
  "rtdetr_r18|rtdetr_r18.onnx|"
  "dfine_s|dfine_s.onnx|"
  "vitpose_b1|vitpose_plus_s.onnx|--minShapes=pixel_values:1x3x256x192 --optShapes=pixel_values:2x3x256x192 --maxShapes=pixel_values:4x3x256x192 --shapes=pixel_values:1x3x256x192"
  "vitpose_b2|vitpose_plus_s.onnx|--minShapes=pixel_values:1x3x256x192 --optShapes=pixel_values:2x3x256x192 --maxShapes=pixel_values:4x3x256x192 --shapes=pixel_values:2x3x256x192"
  "vitpose_b4|vitpose_plus_s.onnx|--minShapes=pixel_values:1x3x256x192 --optShapes=pixel_values:2x3x256x192 --maxShapes=pixel_values:4x3x256x192 --shapes=pixel_values:4x3x256x192"
  "yunet|face_detection_yunet_2023mar.onnx|"
)

# Print "median p95 mean gpu_median qps" from a trtexec log.
parse_trt() {
  python3 - "$1" <<'EOF'
import re, sys
t = open(sys.argv[1]).read()
def grab(section, key):
    m = re.search(r"\] " + section + r": .*?" + re.escape(key) + r" = ([0-9.]+) ms", t)
    return m.group(1) if m else "NA"
qps = re.search(r"Throughput: ([0-9.]+) qps", t)
print(grab("Latency", "median"), grab("Latency", "percentile(95%)"), grab("Latency", "mean"),
      grab("GPU Compute Time", "median"), grab("GPU Compute Time", "percentile(95%)"),
      qps.group(1) if qps else "NA")
EOF
}

peak_ram() {  # peak "RAM used" and peak GR3D % in a tegrastats log
  python3 - "$1" <<'EOF'
import re, sys
ram, gr = [], []
for line in open(sys.argv[1]):
    m = re.search(r"RAM (\d+)/(\d+)MB", line)
    if m: ram.append(int(m.group(1)))
    g = re.search(r"GR3D_FREQ (\d+)%", line)
    if g: gr.append(int(g.group(1)))
print(max(ram) if ram else "NA", min(ram) if ram else "NA", max(gr) if gr else "NA",
      round(sum(gr)/len(gr)) if gr else "NA")
EOF
}

bench_models() {  # $1 = idle|stress
  local cond=$1
  for entry in "${MODELS[@]}"; do
    IFS='|' read -r name file extra <<<"$entry"
    local onnx="$MODELS_DIR/$file" engine="$MODELS_DIR/${name%_b[0-9]}.fp16.engine"
    local log="$OUT/trt_${name}_${cond}.log" tlog="$OUT/tegra_${name}_${cond}.log"
    [[ $name == vitpose_* ]] && engine="$MODELS_DIR/vitpose_plus_s.fp16.engine"
    tegrastats --interval 500 --logfile "$tlog" & local tpid=$!
    if [[ -f $engine ]]; then
      # shellcheck disable=SC2086
      $TRTEXEC --loadEngine="$engine" $extra --duration="$DURATION" --useSpinWait >"$log" 2>&1 || echo "trtexec FAILED: $name $cond (see $log)"
    else
      # shellcheck disable=SC2086
      $TRTEXEC --onnx="$onnx" --fp16 $extra --duration="$DURATION" --useSpinWait --saveEngine="$engine" >"$log" 2>&1 || echo "trtexec FAILED: $name $cond (see $log)"
    fi
    kill "$tpid" 2>/dev/null; wait "$tpid" 2>/dev/null || true
    echo "$name $cond $(parse_trt "$log") $(peak_ram "$tlog")" >>"$OUT/summary.txt"
    echo "  done $name ($cond)"
  done
}

decode_fps() {  # $1 = gst|ffmpeg ; prints frames, seconds, fps, size
  python3 - "$1" "$RTSP_URL" "$DURATION" <<'EOF'
import sys, time, cv2
mode, url, dur = sys.argv[1], sys.argv[2], float(sys.argv[3])
if mode == "gst":
    pipe = (f"rtspsrc location={url} latency=0 ! rtph264depay ! "
            "video/x-h264,stream-format=byte-stream,alignment=au ! nvv4l2decoder ! "
            "nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! "
            "appsink drop=false sync=false max-buffers=4")
    cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
else:
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
if not cap.isOpened():
    print("NA NA NA open-failed"); sys.exit(0)
ok, f = cap.read()
if not ok:
    print("NA NA NA first-read-failed"); sys.exit(0)
n, t0 = 0, time.monotonic()
while time.monotonic() - t0 < dur:
    ok, f = cap.read()
    if not ok: break
    n += 1
el = time.monotonic() - t0
print(n, round(el, 1), round(n / el, 1), f"{f.shape[1]}x{f.shape[0]}" if f is not None else "NA")
EOF
}

# Raw hardware-decode buffer rate, no colour conversion: count fakesink buffers.
decode_hw_raw() {
  local log="$OUT/gst_raw.log"
  timeout -s INT "$((DURATION + 5))" gst-launch-1.0 -e -v rtspsrc location="$RTSP_URL" latency=0 ! rtph264depay \
    ! "video/x-h264,stream-format=byte-stream,alignment=au" ! nvv4l2decoder \
    ! identity silent=false ! fakesink sync=false >"$log" 2>&1 || true
  python3 - "$log" <<'EOF'
import re, sys
ts = []
for m in re.finditer(r"identity0.*?pts: (\d+):(\d+):(\d+)\.(\d+)", open(sys.argv[1]).read()):
    h, mi, s, ns = map(int, m.groups()); ts.append(h*3600 + mi*60 + s + ns/1e9)
if len(ts) > 1 and ts[-1] > ts[0]:
    print(len(ts), round(ts[-1]-ts[0], 1), round((len(ts)-1)/(ts[-1]-ts[0]), 1), "pts-based")
else:
    print(len(ts), "NA NA no-buffers")
EOF
}

run() {
  BASE=$(cd "$(dirname "$0")/.." && pwd)
  MODELS_DIR=$BASE/models
  OUT=$BASE/results/$(date +%Y%m%d-%H%M%S)
  mkdir -p "$OUT"
  : >"$OUT/summary.txt"
  {
    echo "date: $(date -Is)"
    head -1 /etc/nv_tegra_release
    nvpmodel -q 2>/dev/null | head -1
    dpkg-query -W -f='tensorrt ${Version}\n' tensorrt 2>/dev/null || true
    free -m | sed -n 2p
    echo "services: bridge=$(systemctl is-active roverhub-bridge) go2rtc=$(systemctl is-active roverhub-go2rtc)"
    ps -eo pid,rss,pcpu,comm --sort=-rss | head -8
  } >"$OUT/device.txt"
  cat "$OUT/device.txt"

  echo "== idle"
  bench_models idle

  echo "== stress (stress.py --mem-gb 2.5 --gpu)"
  python3 "$BASE/tools/stress.py" --mem-gb 2.5 --gpu --matmul-model "$MODELS_DIR/matmul4096.onnx" >"$OUT/stress.log" 2>&1 &
  local spid=$!
  sleep 20   # engine (re)build on first use + memory held
  free -m | sed -n 2p >>"$OUT/device.txt"
  bench_models stress

  echo "== decode under stress"
  echo "decode_gst_bgr stress $(decode_fps gst)" >>"$OUT/summary.txt"
  kill -TERM "$spid"; wait "$spid" 2>/dev/null || true

  echo "== decode idle"
  tegrastats --interval 500 --logfile "$OUT/tegra_decode.log" & local tpid=$!
  echo "decode_hw_raw idle $(decode_hw_raw)" >>"$OUT/summary.txt"
  echo "decode_gst_bgr idle $(decode_fps gst)" >>"$OUT/summary.txt"
  echo "decode_ffmpeg_sw idle $(decode_fps ffmpeg)" >>"$OUT/summary.txt"
  kill "$tpid" 2>/dev/null; wait "$tpid" 2>/dev/null || true

  echo
  echo "results: $OUT"
  echo "model cond lat_med lat_p95 lat_mean gpu_med gpu_p95 qps ram_peak_MB ram_min_MB gr3d_peak gr3d_avg"
  echo "decode cond frames seconds fps size"
  column -t "$OUT/summary.txt"
}

case ${1:-} in
  push) shift; push "$@" ;;
  run) run ;;
  *) echo "usage: $0 push [user@host] | run" >&2; exit 2 ;;
esac
