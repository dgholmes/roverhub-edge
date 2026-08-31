# Stage 0 recon report — host state and DDS API surface

**Date:** 2026-08-13
**Host probed:** Jetson, `rover@10.0.12.116`, over SSH
**Robot:** *not connected* during this session — see §2

Everything below is measured, not inferred. Items that could not be determined
are called out as such rather than guessed.

---

## 1. Jetson host state — verified

| Item | Measured | Notes |
|---|---|---|
| OS | Ubuntu 22.04.5 LTS, `aarch64` | ROS 2 Humble's native target — no re-flash needed |
| L4T | `R36 REVISION: 5.0`, build date 2026-01-16 | JetPack 6.2 generation |
| Python | 3.10.12 | Matches the DDS wheel's `cp310` requirement |
| RAM | 7.4 GiB total, 6.4 GiB available at idle | As documented |
| **Root filesystem** | **`/dev/nvme0n1p1`, 233 GB, 203 GB free (8% used)** | **Already on NVMe SSD** |
| ROS 2 | **Not installed.** No `/opt/ros/*`, no `ros2` on `PATH` | |
| `sudo` | **Requires a password** | Blocks remote install — see §5 |
| OpenCV | JetPack `libopencv` 4.8.0 *and* Ubuntu `libopencv-*4.5d` 4.5.4 both present; `cv2` reports 4.8.0, `cv2.cuda.getCudaEnabledDeviceCount()` = **0** | See §5 for the install risk |
| apt sources | `docker.list`, `nvidia-l4t-apt-source.list` only — no ROS repo yet | Internet reachable (HTTP 301 from GitHub) |

### 1.1 Correction to prior planning assumptions

**Storage is a solved problem, not a risk.** Planning assumed a 128 GB microSD
per `docs/08-low-level-sdk.md:330-332` and treated the NVMe migration as future
work scheduled at `:939-946`. The device is **already running root on a 233 GB
NVMe with 203 GB free**. At the ~21 GB/hour worst case for uncompressed RGB-D
rosbags, that is roughly 9 hours of recording headroom. The migration warning in
the plan is obsolete; `docs/08-low-level-sdk.md` should be corrected.

---

## 2. Network state — the robot is NOT currently reachable

```
enP8p1s0   DOWN                          <-- wired NIC to the robot
wlP1p1s0   UP     10.0.12.116/24         <-- WiFi, site LAN
```

- `ip route get 192.168.5.2` falls back through the WiFi gateway (`via 10.0.12.1`).
- `ping 192.168.5.2` — 100% packet loss.
- gRPC `192.168.5.2:50051` — unreachable.
- No `roverhub-bridge` systemd unit installed (consistent with `CLAUDE.md`:
  staged on the Jetson, not installed).
- No `CYCLONEDDS_URI` / `ROS_DOMAIN_ID` in `~/.bashrc`; no CycloneDDS config
  found at the usual paths.

**Consequence:** every robot-facing item in Stage 0 — the node graph, topic
inventory, measured frame rates, `/joy` subscriber check — is **blocked until
the wired cable is connected and the robot powered on**. The host-side findings
in this document did not require it.

---

## 3. `dds_middleware_python` API surface — the significant finding

The module is installed only inside the bridge's venv
(`~/roverhub/roverhub-edge/robot_bridge/.venv`), not system-wide.

### 3.1 There are generic publisher/subscriber methods

The vendor's examples only ever use type-specific writers
(`createLedsCmdWriter`, `createVoiceCmdWriter`, `createLowerCmdWriter`), which
is what every prior reading of this SDK was based on. The compiled module
exposes considerably more:

```
create_publisher(message_type: str, topic_name: str, qos: dict = {}) -> None
create_subscription(message_type: str, topic_name: str, callback, qos: dict = {}) -> None
```

`message_type` is a **plain string** resolved against an internal registry.

### 3.2 Accepted `message_type` values — probed exhaustively

Probed by attempting `create_publisher(t, "rt/__probe__", {})` for every
capitalised module symbol. Accepted:

```
CompressedImage, Image, LEDControl, LedsCmd, LowerCmd, LowerState,
PythonCmd, Twist, VoiceAction, VoiceConfig, VoiceState, WakeUpState
```

Rejected with `ValueError: Unsupported message type` (these are data structs or
helpers, not registered topic types):

```
BmsState, DDSMiddleware, Header, IMUState, MotorCmd, MotorState,
PyDDSMiddleware, PythonCmdType, SimpleLogSystem, Time, VoicePriority
```

### 3.3 `Twist` is supported; `Joy` is not

This is the headline. Confirmed two independent ways:

- `create_publisher("Twist", ...)` **succeeds**.
  `create_publisher("Joy", ...)` and `create_publisher("sensor_msgs::msg::dds_::Joy_", ...)`
  both raise `ValueError: Unsupported message type`.
- `strings` on the `.so` shows fully instantiated CycloneDDS
  `Topic` / `DataWriter` / `DataReader` / serialiser templates for
  `geometry_msgs::msg::dds_::Twist_`. **Zero** occurrences of `Joy` anywhere in
  the binary.

`m.Twist()` exposes `.linear` and `.angular` — i.e. standard
`geometry_msgs/Twist`.

**Why this matters more than `/joy`:**

1. **Nav2 publishes `geometry_msgs/Twist` on `/cmd_vel` natively.** If the robot
   subscribes to a Twist topic, the "`cmd_vel` → `/joy` adapter" in the plan
   collapses to a topic remap plus a safety clamp. No axis-mapping reverse
   engineering, no scale guessing.
2. **It needs no ROS 2 install and no `sudo`.** A Twist probe runs from the
   existing bridge venv today. Since `sudo` is password-blocked (§5), this is the
   only continuous-velocity experiment that can run without the user at a
   keyboard.
3. It is a strong hint that the robot's own controller has a Twist subscriber —
   the SDK authors compiled the type in deliberately.

**What this does NOT prove:** that the robot actually subscribes to any Twist
topic, or on what topic name. The type being publishable proves only that the
*client library* can write it. **The topic name is unknown** — `strings` found no
hardcoded `rt/...` topic names in the `.so` (topics are caller-supplied).
Resolving this needs either the cable connected (DDS discovery) or an answer
from Dobot.

### 3.4 Other undocumented types

None of these appear in `docs/08-low-level-sdk.md`'s E1–E9 inventory:

| Type | Note |
|---|---|
| `Twist` | See above |
| `PythonCmd` / `PythonCmdType` | Enum values `kStop`, `kSuspend`, `kResume`. Suggests a script/behaviour execution channel |
| `LEDControl` | Distinct from the documented `LedsCmd` |
| `VoiceAction`, `VoiceConfig` | Beyond the documented `VoiceCmd`/`VoiceState` |
| `WakeUpState` | Wake-word related |

### 3.5 Channel constants

```
CHANNEL_ALL=8  CHANNEL_CTRL=9  CHANNEL_VISION=10  CHANNEL_SLAM=11
CHANNEL_PLAN=12  CHANNEL_SPEECH=13  CHANNEL_GATEWAY=14  CHANNEL_RESERVE2=15
```

With matching loggers (`slam_debug`, `plan_info`, `vision_error`, …). **A
`CHANNEL_SLAM` exists in the vendor's own middleware.** This is a logging-channel
enum, not evidence of a SLAM topic — but it indicates the platform's internal
architecture reserves a SLAM subsystem, which is worth asking Dobot about
directly.

---

## 4. Still unknown after this session

Blocked on the cable being connected:

- Whether the robot's ROS 2 node graph is visible from the Jetson
- Whether `/joy` has a subscriber, and its QoS
- **Whether a Twist topic exists, and its name** — the highest-value open question
- RGB resolution, and whether it varies (adaptive downscaling, per Dobot 2026-08-13)
- Actual camera / depth / `rt/lower/state` publish rates
- Depth `16UC1` units (mm vs m) and invalid-pixel convention

---

## 5. Install blockers

**`sudo` requires a password.** ROS 2 cannot be installed over SSH; the user must
run it at the machine. Same root cause as the un-installed systemd unit noted in
`CLAUDE.md`.

**OpenCV conflict risk.** JetPack ships `libopencv` / `libopencv-dev` 4.8.0.
`ros-humble-desktop` depends on Ubuntu's `libopencv-dev` (4.5.4), which apt may
resolve by **removing the NVIDIA 4.8.0 packages**. The blast radius is smaller
than usual here because this OpenCV build reports **0 CUDA devices** — it is not
a CUDA-accelerated build, so little is lost. Even so:

```bash
sudo apt-get install --dry-run ros-humble-desktop | grep -E "^(Remv|The following packages will be REMOVED)"
```

Run that and read the removal list **before** committing to the install. If the
removals are unacceptable, `ros-humble-ros-base` plus explicitly chosen packages
avoids most of the dependency pull.
