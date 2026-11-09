# 14 — Perception: fall detection on the front camera

`perception/` is a separate process beside `robot_bridge` on the edge device.
It watches the robot's front camera, finds people, reads their pose, and raises
an incident when someone has fallen (`fallen_person`, critical) or is lying
down (`person_lying`, warning). Faces and heads are blurred before any image is
saved or sent. It never talks to the robot, and it never imports the bridge or
the Dobot SDK; a test enforces that.

Design: `docs/superpowers/specs/2026-10-26-ai-detection-module-design.md` (root
repo). Plan: `docs/superpowers/plans/2026-10-26-ai-detection-phase-0-1.md`.
Jetson budget measured in phase 0: `docs/perception/phase0-jetson-budget.md`.

## 1. What runs

```
go2rtc :8554 (loopback)                                    cloud
  rtsp://127.0.0.1:8554/front                                ▲
        │                                                    │ MQTT  .../perception/status (retained)
        ▼                                                    │       .../incidents
  frames ─► D-FINE-S people ─► ViTPose+-S pose ─► tracker ─► fall/lying ─► incident
                                                                   │
                                          blurred evidence JPEG ───┘ HTTP POST /robots/{id}/snapshots
```

- **Models** (exported by `perception/tools/export_models.py`, never committed):
  `dfine_s.onnx` (people), `vitpose_plus_s.onnx` (17 keypoints, up to 4 people
  per frame), `face_detection_yunet_2023mar.onnx` (faces).
- **Runtime**: ONNX Runtime with TensorRT FP16 on the Jetson. Engines are built
  on the first start and cached in `perception/models/trt_cache/`.
- **Rate**: 10 fps target. Frames are skipped, never queued, and frames older
  than 1 s are dropped.
- **Limits**: `MemoryMax=2.5G`, `Nice=10`. Perception is killed before anything
  else is starved.

## 2. Install

From the dev machine, with the device's `roverhub-edge` already holding
`perception/` (deploy with `update_edge.sh` first):

```bash
roverhub-edge/scripts/install_perception.sh                  # Jetson
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/install_perception.sh
```

It creates `perception/.venv` with `--system-site-packages` (system OpenCV with
GStreamer, and TensorRT), installs `onnxruntime-gpu` from the Jetson AI Lab
JP6/cu126 index, copies the models, writes `perception/.env` from
`robot_bridge/.env`, and stages the unit. On the Jetson sudo wants a password,
so it prints the last three commands for you to run.

The camera comes from go2rtc's **loopback** RTSP restream
(`deploy/go2rtc.yaml`, `rtsp.listen: 127.0.0.1:8554`), so the robot serves one
stream however many local readers there are. After pulling that config, restart
go2rtc once: `sudo systemctl restart roverhub-go2rtc`. Nothing off the device
can reach `:8554`; the stream there is unblurred.

## 3. Configure — `perception/.env`

| Key | Default | Notes |
|---|---|---|
| `CLOUD_MQTT_URL`, `SITE_ID`, `ROBOT_ID` | required | Same as `robot_bridge/.env` |
| `CLOUD_API_URL` | MQTT host, port 8000 | Where evidence is uploaded |
| `CLOUD_API_KEY` | empty | The robot's device key when sign-in is on. Without it the broker drops perception's messages |
| `PERCEPTION_FRAME_SOURCE` | `rtsp://127.0.0.1:8554/front` | Or the bridge's MJPEG relay `http://127.0.0.1:8090/video/front` on a DDS-video device, or a file path |
| `PERCEPTION_TARGET_FPS` | `10` | |
| `PERCEPTION_DETECTOR_MODEL` | `dfine_s.onnx` | `rtdetr_r18.onnx` has the same contract |
| `PERCEPTION_EVIDENCE_DIR` | `perception/evidence` | Blurred evidence, one folder per incident |
| `PERCEPTION_EVIDENCE_MAX_DAYS` | `30` | Older incident folders are deleted (0 = no age limit) |
| `PERCEPTION_EVIDENCE_MAX_MB` | `2000` | Beyond this total, the oldest folders go first (0 = no size limit) |

Every 5 minutes a background thread re-sends evidence whose upload failed
(folders holding a `pending` file; `snapshot_id` once uploaded) and applies the
two limits above. `install_perception.sh` writes `.env` with mode 600, because
it holds the device key.

## 4. Verify

```bash
ssh rover@10.0.12.116 systemctl status roverhub-perception
ssh rover@10.0.12.116 journalctl -u roverhub-perception -f       # first start: engine builds
mosquitto_sub -h <broker> -p 1884 -t 'roverhub/+/+/perception/status' -v -C 1
```

A healthy status has `source_state: "live"`, an `fps` near the target, and every
detector `running`. `degraded` means fps is below 80% of the target;
`unavailable` with a reason means no camera yet ("waiting for the camera"), no
frame for 4–5 s, or perception stopped. An `unavailable` status with an empty
`detectors` list is the broker's last will: perception lost its connection
without saying goodbye. Its `at` is when that connection began, not when it
died; MQTT fixes a will's content at connect time.

## 5. Troubleshooting

| Symptom | Cause |
|---|---|
| Status `unavailable`, "camera stream unavailable" | go2rtc not restreaming: check `ss -ltn \| grep 127.0.0.1:8554` and that go2rtc was restarted after the config change |
| No status at all, sign-in on | `CLOUD_API_KEY` missing, or the backend predates the broker rule for `incidents` / `perception/status` |
| `degraded` everywhere | Running on CPU: the venv's onnxruntime lacks `TensorrtExecutionProvider` (re-run the installer) |
| Restarts every few minutes | Hitting `MemoryMax`: `journalctl -u roverhub-perception \| grep -i oom` |
| `face detector unavailable` in the log | Expected on OpenCV 4.5.4 (no `FaceDetectorYN`). Heads are still blurred from the person boxes |

## 6. Testing without the robot

`perception/tools/replay.py` runs the whole chain over a video file and writes a
blurred, annotated copy plus the events it fired:

```bash
cd roverhub-edge/perception
python tools/replay.py clip.mp4 --fps 5        # -> clip.annotated.mp4
```

Footage of people stays on the machine it was recorded on: never commit or
upload clips or their annotated copies.

## 7. Privacy rules

- Raw frames exist only in memory. Every saved or uploaded image went through
  `blur.redact()` first, which blurs every detected face **and** every detected
  person's head region, so it fails closed when the face detector misses.
- The loopback restream is bound to `127.0.0.1` only.
- Evidence uploads go through the backend's snapshot endpoint, so they follow
  the same retention and access rules as snapshots.
