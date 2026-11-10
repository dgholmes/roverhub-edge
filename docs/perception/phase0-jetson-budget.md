# Phase 0 — Jetson budget for perception

Measured 2026-10-26 on the Jetson (`rover@10.0.12.116`). This records the
exported models' contracts, the measured latency with and without a synthetic
patrol-stack load, H.264 decode rates, and the phase-0 decision. Spec:
`docs/superpowers/specs/2026-10-26-ai-detection-module-design.md` §6.2–6.3, §11.

## 0. Result — the gate passes (2026-11-09)

**Gate** (plan Task 2 Step 7): detector + pose for 2 people + YuNet, p95, under
the stress load, must fit 10 fps (≤ 100 ms per frame).

| Per-frame chain (p95, TensorRT FP16) | Idle | Under stress | Under stress, as fps |
|---|---|---|---|
| **D-FINE-S** + ViTPose+-S ×2 + YuNet | 11.95 + 4.81 + 2.02 = **18.8 ms** | 31.16 + 13.53 + 5.00 = **49.7 ms** | **~20 fps** |
| RT-DETR-R18 + ViTPose+-S ×2 + YuNet | 14.96 + 4.81 + 2.02 = 21.8 ms | 37.04 + 13.53 + 5.00 = 55.6 ms | ~18 fps |
| D-FINE-S + ViTPose+-S ×4 + YuNet (crowded frame) | 26.5 ms | 31.16 + 26.52 + 5.00 = 62.7 ms | ~16 fps |

**Decision:** pass with about 2× headroom, so no lever (smaller input, pose
every other frame, slower detector) is needed. **D-FINE-S is the detector**:
it is faster than RT-DETR-R18 in both conditions (and half the file size) with
the same output contract. Run the continuous chain at the spec's 10 fps
target; the headroom is held for pre/post-processing and the real
SLAM/Nav2 load.

What these numbers do **not** include, so phase 1 must measure them end to end:

- **CPU pre/post-processing** — resize/colour conversion, ViTPose's affine
  warp per person, heatmap argmax, YuNet decode. trtexec times the engine only.
- **The real patrol stack.** `stress.py` keeps the GPU at 99 % with a matmul
  loop and holds 2.5 GiB. That is deliberately pessimistic for the GPU
  (FAST-LIO2/Nav2 are mostly CPU), and says nothing about CPU contention.
- YuNet is an *evidence-time* model (spec §6.2) — it runs on frames being
  saved, not every frame — so including it in the per-frame sum is
  conservative.

### 0.1 Raw numbers

All TensorRT 10.3 FP16, `trtexec --duration=30 --useSpinWait`; latency in ms.
"Stress" = `stress.py --mem-gb 2.5 --gpu` running alongside.

| Model | Cond | Median | p95 | GPU p95 | Throughput (qps) | RAM peak (MB) |
|---|---|---|---|---|---|---|
| rtdetr_r18 | idle | 14.62 | 14.96 | 14.58 | 69.9 | 1345 |
| dfine_s | idle | 11.91 | 11.95 | 11.56 | 86.7 | 1358 |
| vitpose (batch 1) | idle | 3.26 | 3.27 | 3.23 | 310.7 | 1294 |
| vitpose (batch 2) | idle | 4.80 | 4.81 | 4.73 | 211.4 | 1294 |
| vitpose (batch 4) | idle | 10.06 | 10.52 | 10.37 | 100.1 | 1299 |
| yunet | idle | 2.01 | 2.02 | 1.62 | 618.6 | 1193 |
| rtdetr_r18 | stress | 36.13 | 37.04 | 36.66 | 28.4 | 4454 |
| dfine_s | stress | 28.11 | 31.16 | 30.77 | 36.2 | 4464 |
| vitpose (batch 1) | stress | 8.50 | 8.96 | 8.90 | 129.1 | 4410 |
| vitpose (batch 2) | stress | 12.54 | 13.53 | 13.44 | 87.0 | 4410 |
| vitpose (batch 4) | stress | 23.33 | 26.52 | 26.32 | 42.9 | 4409 |
| yunet | stress | 4.57 | 5.00 | 4.54 | 263.8 | 4298 |

Under stress the GPU is shared ~50/50 with the matmul loop, which is why every
model is ~2.3–2.6× slower — consistent with time-slicing, not memory pressure.
RAM peaked at 4.46 GB of 7.6 GB with the 2.5 GiB stress held, so memory is not
the constraint.

**H.264 decode** of the robot's front camera (`rtsp://192.168.5.2:8554/camera1`,
read directly, 30 s each):

| Path | Condition | Frames | fps | Size |
|---|---|---|---|---|
| GStreamer `nvv4l2decoder` → BGR into OpenCV | under stress | 908 | 30.2 | 1280×720 |
| GStreamer `nvv4l2decoder` → BGR into OpenCV | idle | 905 | 30.2 | 1280×720 |
| `nvv4l2decoder` raw buffers (pts-based) | idle | 1044 | 30.0 | — |
| OpenCV FFmpeg (software) | idle | 924 | 30.8 | 1280×720 |

Decode keeps up with the camera's full 30 fps on every path, including under
stress, so it is not a bottleneck. The RTSP stream is **1280×720**, not the
sensor's 1080p. Software decode also keeps up, so a host without the GStreamer
hardware path is still viable at this resolution. (The bench's summary parser
mis-split the two `decode_gst_bgr` lines, because the decoder printed
"Opening in BLOCKING MODE" into the captured stdout; the figures above are read
from those lines by hand.)

## 1. Exported models — the contract the runtime decodes by

Produced by `perception/tools/export_models.py --out perception/models` (dev
machine, `.venv-export`: torch 2.14.1+cpu, transformers 5.20.2, onnx 1.23.2,
onnxruntime 1.31.0). Opset 17, TorchScript exporter (`dynamo=False`). Every file
was run once in CPU onnxruntime after export; the shapes below are what it
returned, not just what was declared. Files live in `perception/models/`
(gitignored).

| File | Source (hub id @ revision) | Licence (card) | Size |
|---|---|---|---|
| `rtdetr_r18.onnx` | `PekingU/rtdetr_r18vd` @ `ac77a11f` | Apache-2.0 | 81.1 MB |
| `dfine_s.onnx` | `ustc-community/dfine-small-coco` @ `f79e65b5` (the brief's id exists and was used) | Apache-2.0 | 41.5 MB |
| `vitpose_plus_s.onnx` | `usyd-community/vitpose-plus-small` @ `0c30b653` | Apache-2.0 | 132.9 MB |
| `face_detection_yunet_2023mar.onnx` | OpenCV Zoo `models/face_detection_yunet/face_detection_yunet_2023mar.onnx` (main), downloaded unchanged | MIT | 0.2 MB |
| `matmul4096.onnx` | generated by `stress.py --make-model` — the stress load, not a perception model | — | 67 MB |

Licences above are from model cards; §6.3 requires re-checking against each
upstream `LICENSE` at phase 1.

### 1.1 Detectors — `rtdetr_r18.onnx`, `dfine_s.onnx` (identical contract)

| | Name | Shape | dtype |
|---|---|---|---|
| input | `pixel_values` | `[1, 3, 640, 640]` (static) | float32 |
| output | `logits` | `[1, 300, 80]` | float32 |
| output | `pred_boxes` | `[1, 300, 4]` | float32 |

**Preprocessing** (both use `RTDetrImageProcessor`; values read from the hub
config at export):

- Colour order **RGB** (convert from OpenCV's BGR).
- Resize to **640×640, aspect not preserved** (`do_resize`, bilinear,
  `resample=2`), no padding (`do_pad: false`).
- Rescale by **1/255** (`rescale_factor 0.00392156862745098`).
- **No mean/std normalisation** (`do_normalize: false` — the processor carries
  ImageNet mean/std but does not apply them).
- Layout NCHW, float32.

**Decode** (as `post_process_object_detection` with `use_focal_loss=True`,
which both configs set): `scores = sigmoid(logits)`; top-k over the flattened
`300×80` scores (not softmax, no background class); class id = flat index % 80,
query = flat index // 80. `pred_boxes` are **normalised `(cx, cy, w, h)` in
[0, 1]** of the 640×640 input; convert to corners and multiply by the
*original* frame's width/height (the resize was a plain stretch, so x and y
scale independently). Labels are COCO-80 in the contiguous order
(`id2label[0] = "person"`, `1 = "bicycle"`, `2 = "car"`, …).

### 1.2 Pose — `vitpose_plus_s.onnx`

| | Name | Shape | dtype |
|---|---|---|---|
| input | `pixel_values` | `[batch, 3, 256, 192]` — **dynamic batch**, H=256 W=192 | float32 |
| output | `heatmaps` | `[batch, 17, 64, 48]` (declared `[batch, 17, Convheatmaps_dim_2, Convheatmaps_dim_3]`; ran 64×48 at batch 1 and 4) | float32 |

`dataset_index` is **not an input**: a wrapper pins it to `0` (COCO head)
before export, via `torch.zeros_like(pixel_values[:, 0, 0, 0], dtype=long)`, so
it follows the batch. Checked: ONNX vs the torch model called with
`dataset_index=0` on a batch of 3, max abs diff **1.8e-7**. The 6-expert MoE
is still in the graph (each expert is computed and masked), so the file is the
full 132.9 MB.

**Preprocessing** (`VitPoseImageProcessor`):

- Colour order **RGB**.
- Per person box (COCO `x, y, w, h` in frame pixels): centre = box centre;
  widen the shorter side so `w/h = 192/256`; multiply by **padding factor
  1.25**; scale is expressed as `(w, h) / 200` (the "normalize_factor").
- **Affine-warp** that region to **192×256** (`do_affine_transform: true`;
  no plain resize — `do_resize` is null).
- Rescale by **1/255**, then normalise with ImageNet **mean
  (0.485, 0.456, 0.406)**, **std (0.229, 0.224, 0.225)** (`do_normalize: true`).
- Layout NCHW, float32; stack people along the batch axis.

**Decode** (`post_process_pose_estimation`): per keypoint, argmax over the
64×48 heatmap → (x, y) and score = the max value; refine with DARK
(`post_dark_unbiased_data_processing`, Gaussian kernel **11**); map back to
frame pixels with the same centre/scale (heatmap is 1/4 of the 192×256 crop).
Keypoint order is COCO-17: nose, left_eye, right_eye, left_ear, right_ear,
left_shoulder, right_shoulder, left_elbow, right_elbow, left_wrist,
right_wrist, left_hip, right_hip, left_knee, right_knee, left_ankle,
right_ankle.

### 1.3 Faces — `face_detection_yunet_2023mar.onnx`

| | Name | Shape |
|---|---|---|
| input | `input` | `[1, 3, 640, 640]` (static in this file) |
| outputs | `cls_8`, `cls_16`, `cls_32` | `[1, 6400, 1]`, `[1, 1600, 1]`, `[1, 400, 1]` |
| | `obj_8`, `obj_16`, `obj_32` | same as `cls_*` |
| | `bbox_8`, `bbox_16`, `bbox_32` | `[1, 6400, 4]`, `[1, 1600, 4]`, `[1, 400, 4]` |
| | `kps_8`, `kps_16`, `kps_32` | `[1, 6400, 10]`, `[1, 1600, 10]`, `[1, 400, 10]` |

Strides 8/16/32 on a 640×640 input. The intended runtime is OpenCV's
`cv2.FaceDetectorYN` (it owns preprocessing — **BGR, 0–255, no
normalisation** — and the anchor-free decode + NMS), which needs OpenCV ≥ 4.8;
the Jetson's system OpenCV is 4.5.4, so Task 5 must either ship a newer
OpenCV in the perception venv or decode the 12 heads itself (score =
`sqrt(cls × obj)`, box = `(anchor + bbox[:2]) × stride`, `exp(bbox[2:]) ×
stride`). The TensorRT number below is for the raw graph at 640×640.

## 2. Device state during the run

- **When:** 2026-11-09 15:34 KST, raw output on the device at
  `~/roverhub/perception-dev/results/20261109-153451/`.
- **Device:** Jetson Orin Nano (`rover@10.0.12.116`), L4T R36.5.0, TensorRT
  10.3.0.30 (CUDA 12.5), nvpmodel **MAXN_SUPER**.
- **Memory at start:** 7607 MB total, 856 MB used, 6530 MB available.
- **Also running, unchanged:** `roverhub-bridge` (~54 % of one core; RTSP video
  mode, so no DDS JPEG relay) and `roverhub-go2rtc`, plus the desktop session
  (gnome-shell, Xorg) and dockerd. The robot was powered and stationary; the
  bench never commanded it.
- **Engines:** built on the device on first use (`*.fp16.engine` beside the
  models in `~/roverhub/perception-dev/models/`); one ViTPose engine with a
  dynamic batch profile 1–4 (opt 2) serves all three batch sizes.
