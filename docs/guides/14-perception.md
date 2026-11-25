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
                                                                       (form field incident_id)
```

- **Models** (exported by `perception/tools/export_models.py`, never committed):
  `dfine_s.onnx` (people), `vitpose_plus_s.onnx` (17 keypoints, up to 4 people
  per frame), `face_detection_yunet_2023mar.onnx` (faces).
- **Runtime**: ONNX Runtime with TensorRT FP16 on the Jetson. Engines are built
  once by `main.py --build-engines`, **outside** the service (the installer
  runs it), and cached in `perception/models/trt_cache/`. The service never
  builds one: it refuses to start and names that command (§2.2).
- **Preprocessing on the GPU** (2026-11-19): the detector's resize and
  normalise run as a small ONNX graph on the CUDA provider
  (`perception/gpu_preprocess.py`) and hand the tensor to TensorRT without
  leaving the GPU. It needs no engine build. Measured on rover-jetson: 16.6 ms
  -> 5.5 ms of CPU per detector call, with detections inside the detector's own
  noise. The log says `detector preprocessing on the GPU`; if the GPU path
  cannot start, or fails mid-run, perception logs why and goes on preprocessing
  on the CPU. `PERCEPTION_GPU_PREPROCESS=false` forces the CPU path.
- **Rate**: 10 fps target. Frames are skipped, never queued, and frames older
  than 1 s are dropped. Don't cap the rate in GStreamer with `videorate`: the
  camera's RTSP timestamps arrive bunched, and it delivered ~8.9 fps at any
  `max-rate`, even 15 (measured 2026-11-20).
- **Limits**: `MemoryHigh=3G`, `MemoryMax=3.5G`, `Nice=10`. Perception is
  throttled, then killed, before anything else is starved (§2.2).
- **Incidents survive a restart**: each one is written to a spool on disk
  before it is published and removed when the broker acknowledges it (§3.2).

## 2. Install

From the dev machine, with the device's `roverhub-edge` already holding
`perception/` (deploy with `update_edge.sh` first):

```bash
roverhub-edge/scripts/install_perception.sh                  # Jetson
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/install_perception.sh
```

It first checks that every GStreamer element the camera pipeline uses is on the
device (`rtspsrc rtph264depay h264parse nvv4l2decoder nvvidconv videoconvert
appsink`) and stops, naming the apt package, if one is missing. Then it creates
`perception/.venv` with `--system-site-packages` (system OpenCV with GStreamer,
and TensorRT), installs `onnxruntime-gpu` from the Jetson AI Lab JP6/cu126
index, copies the models, writes `perception/.env` from `robot_bridge/.env`,
**builds the TensorRT engines** in its own ssh session (7–9 minutes the first
time; skipped while the service is running — §2.2), and stages the unit in
`~/roverhub/staging/` (not `/tmp`: the Jetson wipes `/tmp` on every boot). On
the Jetson sudo wants a password, so it prints the last three commands for you
to run.

The camera comes from go2rtc's **loopback** RTSP restream
(`deploy/go2rtc.yaml`, `rtsp.listen: 127.0.0.1:8554`), so the robot serves one
stream however many local readers there are. After pulling that config, restart
go2rtc once: `sudo systemctl restart roverhub-go2rtc`. Nothing off the device
can reach `:8554`; the stream there is unblurred.

### 2.1 What the first install on rover-jetson actually needed (2026-11-10)

*History: the installer of 2026-11-10 missed the three things below. Since
2026-11-11 it checks for the GStreamer elements, stages the unit under the
home directory, and builds the engines outside the unit (§2.2), so a fresh
install no longer needs this block. It is kept because the symptoms are still
what you will see if any of them goes wrong.* What was run then, as one set of
sudo commands (Command Prompt on the dev machine; it asks for the rover
password):

```bash
ssh -t rover@10.0.12.116 "sudo apt-get install -y gstreamer1.0-plugins-bad && sudo systemctl restart roverhub-go2rtc && sudo install -m 644 ~/roverhub/roverhub-edge/deploy/roverhub-perception.service /etc/systemd/system/roverhub-perception.service && sudo systemctl daemon-reload && sudo systemctl enable --now roverhub-perception.service"
```

- **`gstreamer1.0-plugins-bad`.** The decode pipeline uses `h264parse`, which
  lives in that package, and the Jetson image does not ship it. Without it
  perception runs, builds its engines, and then reports `unavailable` forever
  with *"RTSP ... could not open"* — while `gst-discoverer-1.0` on the same
  stream says *"Missing plugins: H.264 (High Profile) decoder"*. The camera is
  fine; the parser is missing. `gst-inspect-1.0 h264parse` tells you.
- **Install the unit from the repo, not from `/tmp`.** The installer stages the
  unit in `/tmp`, and the Jetson wipes `/tmp` on every boot: a reboot between
  the installer and these commands leaves `install: cannot stat`. The same file
  is in the repo at `deploy/roverhub-perception.service`.
- **The first start needs more memory than the unit allows.** Building the
  TensorRT engines takes over the unit's `MemoryMax=2.5G`: it hit the cap
  thousands of times, swapped ~690 MB and saved no engine after six minutes.
  Raise the cap for that boot only, and the build finishes (7–9 minutes on
  2026-11-10); the cached engines (`perception/models/trt_cache/`) then start
  in seconds:

  ```bash
  ssh -t rover@10.0.12.116 "sudo systemctl set-property --runtime roverhub-perception MemoryMax=4G"
  ```

  Running steadily it then used ~2.6 GB, over the 2.5 GB cap, so after a
  reboot (when `--runtime` lapses) it swapped. Both are fixed in §2.2; do not
  use `set-property` any more.

Measured once it was up: `source_state: live` at 9.9–10 fps, all three
detectors `running`; a fall in front of the camera raised `fallen_person`
(critical) and nothing fired for walking past or a brief crouch.

### 2.2 Memory: the unit's limits, and building engines outside it

The unit sets

| Setting | Value | Why |
|---|---|---|
| `MemoryHigh` | `3G` | Soft line: above it the kernel reclaims and throttles perception. ~15% over the ~2.6 GB measured running steadily on rover-jetson (2026-11-10) |
| `MemoryMax` | `3.5G` | Hard line: the OOM killer. Leaves ~3.9 GiB of the Orin Nano's 7.4 for the bridge, FAST-LIO/Nav2 (2–3 GB, guide 12) and the OS |
| `RestartPreventExitStatus` | `78` | The "engines not built" exit, below: restarting would only repeat it every 5 s |

An engine **build** is not meant to fit inside those limits. It needed more
than 2.5G (it hit the cap thousands of times and saved nothing in six minutes)
and finished under a 4G cap in 7–9 minutes; its true peak was never measured.
So the service does not build: before it creates any ONNX Runtime session it
checks a marker per model in `models/trt_cache/` (`<model>.engine-ready.json`,
recording the model's hash and path, the pose profile, and the onnxruntime and
TensorRT versions). If one is missing or does not match, it logs

```
ERROR perception: TensorRT engine not built for dfine_s.onnx, vitpose_plus_s.onnx (or built for a different model, onnxruntime or TensorRT). ...
```

with the command below, and exits 78. Build them by hand, **outside the unit**
(an ssh session is not in the service's cgroup), with the robot parked:

```bash
ssh -t rover@10.0.12.116 "sudo systemctl stop roverhub-perception; cd ~/roverhub/roverhub-edge/perception && .venv/bin/python main.py --build-engines && sudo systemctl restart roverhub-perception"
```

`--build-engines` builds each missing engine, runs it once at every shape the
service uses, writes its marker, and skips engines already built for the same
model and runtime. It ends by logging its own peak resident memory — **record
that figure here** the first time it runs on each device; it is the number
this section is missing.

When to run it: after the first install (the installer does it), after a
model is replaced, and after a JetPack / TensorRT / onnxruntime upgrade —
the service tells you, because the marker no longer matches.

**Upgrading a device installed before 2026-11-11** (rover-jetson): its engines
are already cached but have no markers, so after deploying this change the
service exits 78 on its next restart. Run the command above once; with the
engines cached it loads them and writes the markers in seconds rather than
minutes. Then install the new unit file (its limits changed):

```bash
ssh -t rover@10.0.12.116 "sudo install -m 644 ~/roverhub/roverhub-edge/deploy/roverhub-perception.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl restart roverhub-perception"
```

⚠️ **rover-jetson got only the second half of this for a week.** The new unit
was installed on 2026-11-11 17:42, but the markers were not written, and
nothing said so until a restart. The process already running kept the old code
in memory and reported until 2026-11-12 11:13; the first restart on the new
code exited 78, and it stayed down — found on 2026-11-18 after a reboot. The
engines were never lost: both were still in `models/trt_cache/` from
2026-11-10, and the cache folder had not changed since. Running the
`--build-engines` command above fixed it in about five seconds (markers
written 18:02:23/18:02:28, engines reused, nothing rebuilt; both models on
TensorRT and the camera live by 18:02:37). Because it reused the engines, that
run's memory peak is **not** the build figure this section asks for — that
still needs a real build. If perception is `failed` with `status=78` after a
reboot, check for `models/trt_cache/*.engine-ready.json` before assuming the
engines are gone:

```bash
ssh rover@10.0.12.116 "ls -la ~/roverhub/roverhub-edge/perception/models/trt_cache/"
```

So this is caught at deploy time from now on, `main.py --check-engines` runs
the service's own marker check without starting it (read-only; exit 0, or 78
naming the models), and `scripts/update_edge.sh` runs it after every deploy,
together with the unit's state. A device whose perception would refuse to
start, or has already failed, now ends the update with `FAIL` and the command
to run, instead of a generic "restart it". By hand:

```bash
ssh rover@10.0.12.116 "cd ~/roverhub/roverhub-edge/perception && .venv/bin/python main.py --check-engines"
```

Check the cap is not being hit with
`cat /sys/fs/cgroup/system.slice/roverhub-perception.service/memory.events`
(`high` counts throttling, `max`/`oom_kill` the hard line) and
`memory.peak` in the same folder (kernel 5.19+; the Jetson's 5.15 has only
`memory.current`).

## 3. Configure — `perception/.env`

| Key | Default | Notes |
|---|---|---|
| `CLOUD_MQTT_URL`, `SITE_ID`, `ROBOT_ID` | required | Same as `robot_bridge/.env` |
| `CLOUD_API_URL` | MQTT host, port 8000 | Where evidence is uploaded |
| `CLOUD_API_KEY` | empty | The robot's device key when sign-in is on. Without it (or `PERCEPTION_DEVICE_KEY`) the broker drops perception's messages |
| `PERCEPTION_DEVICE_KEY` | empty | Perception's own key, used instead of `CLOUD_API_KEY` when set (§3.1). Leave unset until the backend accepts one |
| `PERCEPTION_MQTT_USERNAME` | `<ROBOT_ID>.perception` | Broker username that goes with `PERCEPTION_DEVICE_KEY` |
| `PERCEPTION_SPOOL_DIR` | `~/.local/state/roverhub/perception/spool` | Unacknowledged incidents (§3.2). `$XDG_STATE_HOME` moves it; never `/tmp` |
| `PERCEPTION_SPOOL_MAX_INCIDENTS` | `200` | Over this, the oldest unsent incidents are dropped |
| `PERCEPTION_SPOOL_MAX_MB` | `100` | Same, by total size (incident JSON plus its image) |
| `PERCEPTION_FRAME_SOURCE` | `rtsp://127.0.0.1:8554/front` | Or the bridge's MJPEG relay `http://127.0.0.1:8090/video/front` on a DDS-video device, or a file path |
| `PERCEPTION_TARGET_FPS` | `10` | |
| `PERCEPTION_DETECTOR_MODEL` | `dfine_s.onnx` | `rtdetr_r18.onnx` has the same contract |
| `PERCEPTION_EVIDENCE_DIR` | `perception/evidence` | Blurred evidence, one folder per incident |
| `PERCEPTION_EVIDENCE_MAX_DAYS` | `30` | Older incident folders are deleted (0 = no age limit) |
| `PERCEPTION_EVIDENCE_MAX_MB` | `2000` | Beyond this total, the oldest folders go first (0 = no size limit) |
| `DETECTION_SETTING_FILE` | `~/.local/state/roverhub/detection.json` | The on/off setting and the choice of detectors (§8). Must match the bridge's `DETECTION_SETTING_FILE`, which writes it |
| `DETECTION_PAUSE_FILE` | `~/.local/state/roverhub/detection.pause` | A survey's hold (§8). Must match the bridge's `DETECTION_PAUSE_FILE` |

Every 5 minutes a background thread re-sends evidence whose upload failed
(folders holding a `pending` file; `snapshot_id` once uploaded) and applies the
two limits above. `install_perception.sh` writes `.env` with mode 600, because
it holds the device key.

Every evidence upload carries its incident's id as the multipart form field
`incident_id`, and the `Incident` lists the evidence's `snapshot_id` in
`evidence_snapshot_ids` (or says `evidence_pending: true` when the upload had
not finished). So each points at the other even when the image arrives after
the incident.

### 3.1 Whose identity perception signs in with

Today perception signs in to the broker as `ROBOT_ID` with `CLOUD_API_KEY` and
uploads evidence with the same key: **the bridge's identity**, which may also
read the robot's commands and post run events. It says so once at start:

```
WARNING perception.config: PERCEPTION_DEVICE_KEY is not set: perception is publishing with the bridge's identity ...
```

Set `PERCEPTION_DEVICE_KEY` (and, if the backend chose another name,
`PERCEPTION_MQTT_USERNAME`) once the backend accepts a second key per robot
limited to perception's topics and the snapshot upload; the warning then goes.
Until it does, setting it only gets perception refused.

### 3.2 Incidents raised while offline

paho keeps QoS 1 messages in memory while the broker is away, which covers a
network drop but not a restart. So each incident is first written to the
spool — `<seq>-<incident_id>.json` plus `<seq>-<incident_id>.jpg`, the blurred
evidence — and removed when the broker acknowledges it. At start-up and after
every reconnect (and every 5 minutes) whatever is still spooled is published
again, oldest first, unchanged: same `incident_id`, same `opened_at`. One whose
evidence was still pending gets it uploaded (or picks up the snapshot id
uploaded since) before it goes. A consumer must treat a repeated `incident_id`
as the same incident: MQTT QoS 1 is at-least-once.

Limits: the newest incidents win when the spool is over either bound; an
entry that cannot be read is moved to `corrupt/` and skipped; and the 300 s
alert cooldown is in memory, so a restart forgets it, as before.

## 4. Verify

```bash
ssh rover@10.0.12.116 systemctl status roverhub-perception
ssh rover@10.0.12.116 journalctl -u roverhub-perception -f       # "loaded ... on TensorrtExecutionProvider"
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
| Status `unavailable`, log says `RTSP ... could not open`, `:8554` is listening | `h264parse` missing: install `gstreamer1.0-plugins-bad` (§2.1). The installer now refuses to continue without it |
| Service `failed` with `status=78`, log says `TensorRT engine not built for ...` | Engines not built, or built for another model or runtime. Run the `--build-engines` command (§2.2); do not raise `MemoryMax` |
| No status at all, sign-in on | `CLOUD_API_KEY` missing, or the backend predates the broker rule for `incidents` / `perception/status` |
| No status at all, `PERCEPTION_DEVICE_KEY` set | The backend does not accept perception's own key yet: unset it (§3.1) |
| `spool entry ... is unreadable` in the log | A corrupt spool file, moved to `<spool>/corrupt/`; the rest still go out |
| `incident spool full: dropped the oldest unsent incident` | Offline long enough to exceed `PERCEPTION_SPOOL_MAX_*`; the newest are kept |
| `degraded` everywhere | Running on CPU: the venv's onnxruntime lacks `TensorrtExecutionProvider` (re-run the installer) |
| Restarts every few minutes | Hitting `MemoryMax`: `journalctl -u roverhub-perception \| grep -i oom`, and the `max`/`oom_kill` counts in `memory.events` (§2.2) |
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

## 8. Turning detection off

Perception holds about 2.6 GB — a third of the Orin Nano's memory — and part
of the GPU for as long as it runs (measured on rover-jetson, 2026-11-25:
2.6 GB resident, 18 % of a core, with the robot idle). It can be off.

**Off means:** no model is loaded and the camera is not read. The service
stays `active` as a small process that publishes a status in which **no
detector is running**, with the reason: `switched off` or `off during a
survey`. Nothing reads as running while it is off. Expected, not yet measured
on a device: about 50 MB instead of 2.6 GB, and no GPU use.

**How it switches.** Started off, the service waits without loading anything
and builds the pipeline in place when it is switched on. Switched off while
it runs, it stops and **exits 0**, and the unit's `Restart=always` starts it
again in the waiting state about 5 s later. Exiting is deliberate: a process
that has loaded the models never gives all of that memory back. So after a
switch the journal shows one clean stop and one start; that is not a crash.
It looks at the switch every 2 s.

Two files decide, both in `~/.local/state/roverhub/`:

| File | Who writes it | What it does |
|---|---|---|
| `detection.pause` | The bridge, for a survey | Detection is off for the **whole** survey, from Start survey until the map is processed (the rebuild runs FAST-LIO2 again), and during *Process again* and *Find what moved*. Removed when the survey is done, failed or discarded, and when the bridge restarts. It carries the boot's id, so a reboot mid-survey never leaves detection off |
| `detection.json` | The bridge, when the console sends `SET_DETECTION` (or you, by hand) | `{"enabled": false}` switches detection off until it is switched on again, across reboots. `{"enabled": true, "detectors": ["base.person"]}` runs only the detectors named |

Detection runs when the setting says so **and** no survey holds it. A survey
changes nothing in the setting, so detection comes back as it was.

**Choosing detectors.** `detectors` may name `base.person`, `base.pose` and
`base.fall`. A detector brings what it needs (a fall needs a pose, a pose
needs a person), so `["base.fall"]` runs all three. Leave `base.fall` out and
no fall or lying-person incident is raised; leave `base.pose` out too and the
pose model is never loaded. A detector left out reports `switched off`. No
`detectors` key means all of them. A new choice restarts the service the same
way a switch does.

**From the console.** Detection is switched from the console with the
`SET_DETECTION` command (schema 0.0.31): `{"enabled": false}`, or
`{"enabled": true}` with an optional `detectors` list (each named once; an
empty list is refused — send `enabled: false` instead). The bridge writes it
to `detection.json` atomically, replacing the whole setting, and the ack's
`result` says what it wrote: `{"enabled": ..., "detectors": [...] | null}`.
It moves nothing, so the bridge accepts it from anyone, while someone else
holds control, while a mission runs (and as a mission step), during a survey
(the survey's hold still wins until it is done), in passive, with the robot
fallen and at any battery. Under the E-Stop latch it is refused, like every
other setting. A device whose `shared/` is older than 0.0.31 refuses it with
`REJECTED_DETECTION_UNAVAILABLE` — run `update_edge.sh`.

The console reads the result back from perception's status, not from the
ack: every status carries `enabled` (the operator's setting, also while a
survey holds detection off), `selected` (the chosen detectors with what they
need) and `off_reason` (`switched_off`, `survey`, or null while it runs).

**By hand — the fallback.** The file stays the mechanism; the command only
writes it. When the console cannot reach the robot, write it on the device:

```bash
ssh rover@10.0.12.116 'echo "{\"enabled\": false}" > ~/.local/state/roverhub/detection.json'   # off
ssh rover@10.0.12.116 'rm -f ~/.local/state/roverhub/detection.json'                             # on, everything
```

No restart and no sudo: the service notices within 2 s. The next
`SET_DETECTION` replaces whatever was written by hand.

A setting that cannot be read (not JSON, wrong types) is logged and ignored:
detection runs as if there were none. A survey's hold that cannot be read
still holds.

**Check it:**

```bash
ssh rover@10.0.12.116 'systemctl status roverhub-perception --no-pager | head -12; ls -la ~/.local/state/roverhub/detection.*'
```

`Memory:` in the status is the number to watch. `DETECTION_SETTING_FILE` and
`DETECTION_PAUSE_FILE` in `perception/.env` move the two files; the bridge's
`robot_bridge/.env` has the same two keys (`DETECTION_SETTING_FILE` is where
`SET_DETECTION` writes, `DETECTION_PAUSE_FILE` where a survey holds), and each
must name the same file as perception's. Both default to the paths above.
