# ROS 2 Humble on the Jetson — Install & Setup Guide

Purpose: install ROS 2 Humble on the Jetson alongside the existing
`robot_bridge/`, wire it onto the same CycloneDDS domain the robot's own ROS 2
controller uses, and verify it can see the robot's topics — the foundation for
`ros2_playground/`, SLAM and Nav2.

This guide covers install and first contact only. What to *do* with it —
the control-channel experiments, calibration, SLAM, Nav2 — is
`ros2_playground/README.md` and the stage plan in the root repo's
`docs/09-ros2-slam-nav2-plan.md`.

**Prerequisite:** the Jetson is already flashed, networked and running the bridge
per [`06-jetson-deployment-testing-guide.md`](06-jetson-deployment-testing-guide.md).
This guide assumes all of that works and adds ROS 2 on top of it.

---

## 1. Why ROS 2 is on the roadmap at all

Three findings, in the order they landed:

**The robot's own controller runs real ROS 2.** `resources/dobot_quad/package.xml`
is a genuine `ament_cmake` package, and the camera topics carry
`sensor_msgs::msg::dds_::CompressedImage_` — the exact struct
`rosidl_typesupport` generates. The SDK's `dds_middleware_python` is a raw
CycloneDDS client that talks to those same wire topics without ever running
`rclpy` itself. Full reasoning: root repo `docs/08-low-level-sdk.md` §8.2.

**A Dobot engineer disclosed a `/joy` control channel** (2026-08-07):
`sensor_msgs/msg/Joy` at 15 Hz or higher, described as a way to get smooth
continuous control. This contradicts `docs/03-sdk-integration.md` §10.6 — the
repo's most load-bearing negative conclusion, that no streaming velocity setpoint
exists anywhere. That conclusion was right about the two interfaces then known
(blocking gRPC `ExecuteSequence`; raw per-motor DDS `rt/lower/cmd`). `/joy` is a
third.

**The vendored DDS wrapper supports `Twist`, not `Joy`** (probed 2026-08-13,
`ros2_playground/docs/00-recon-report.md` §3). `PyDDSMiddleware` has a generic
`create_publisher(message_type: str, topic_name, qos)`; `"Twist"` is accepted and
`"Joy"` is rejected. Since Nav2 publishes `geometry_msgs/Twist` on `/cmd_vel`
natively, a Twist path — **if the robot exposes one** — would be simpler than
`/joy` and needs no ROS 2 at all. Whether the robot subscribes to a Twist topic
is still unknown; §8 is how you find out.

**Isolation rule.** Nothing installed here is imported by `robot_bridge/`, and
ROS 2 must never appear in the bridge's environment (§4.2). A continuous-velocity
channel published straight to the robot bypasses `SafetyManager` entirely; how
two control authorities arbitrate is an open design question, and until it's
answered this stays a playground.

---

## 2. Device state — measured 2026-08-13

Verified on `rover@10.0.12.116`, not assumed:

| Item | Measured | Bearing on this guide |
|---|---|---|
| OS | Ubuntu 22.04.5 LTS, `aarch64` | ROS 2 Humble's native target — binary `.deb`s exist, no source build |
| L4T | `R36 REVISION: 5.0` | JetPack 6.2 generation |
| Python | 3.10.12 | Humble's target, and the DDS wheel's `cp310` requirement |
| RAM | 7.4 GiB total, ~6.4 GiB free at idle | Enough for `rviz2` + one SLAM node; see §10 |
| Root FS | `/dev/nvme0n1p1`, 233 GB, **203 GB free** | Already on NVMe. `docs/08-low-level-sdk.md:330-332` still says 128 GB microSD — that's stale |
| ROS 2 | **Not installed** | This guide |
| `sudo` | **Requires a password** | ⚠️ This guide cannot be run over `ssh -o BatchMode=yes`. Sit at the machine, or SSH interactively |
| OpenCV | JetPack `libopencv` 4.8.0 **and** Ubuntu `libopencv-*4.5d` 4.5.4 both installed; `cv2` reports 4.8.0, **0 CUDA devices** | ⚠️ See §3.1 |
| Wired NIC | `enP8p1s0` **DOWN** — WiFi only, robot unreachable | §7 onwards needs this up |

---

## 3. Read this before typing `apt`

Two traps. The first can remove packages you wanted; the second produces a
bridge that half-works, which is worse than one that fails.

### 3.1 The OpenCV conflict

JetPack ships NVIDIA's `libopencv` / `libopencv-dev` 4.8.0.
`ros-humble-desktop` depends on Ubuntu's `libopencv-dev` (4.5.4), and apt may
resolve that by **removing the NVIDIA packages**.

Check before committing:

```bash
sudo apt-get install --dry-run ros-humble-desktop | grep -E "^Remv"
```

**Mitigating factor, already verified on this device:** the JetPack OpenCV build
reports `cv2.cuda.getCudaEnabledDeviceCount() == 0` — it is *not* a
CUDA-accelerated build, so replacing it costs far less than the usual Jetson
folklore implies. Both versions are in fact already coexisting.

Decide from the actual removal list:

| Removal list | Action |
|---|---|
| Only `libopencv*` 4.8.0 packages | Acceptable — proceed with `ros-humble-desktop` |
| Anything CUDA, TensorRT, or `nvidia-*` | **Stop.** Use `ros-humble-ros-base` plus explicit packages (§5.4) |

Nothing in this project's SLAM path needs CUDA OpenCV. RTAB-Map's CPU path is
what you'll be running.

### 3.2 Never source ROS in the bridge's environment

Sourcing `/opt/ros/humble/setup.bash` injects `PYTHONPATH`, `LD_LIBRARY_PATH`
and `AMENT_PREFIX_PATH` that leak into **any** venv activated from that shell.
Both the bridge and ROS 2 use Python 3.10, so it will *mostly* work — which is
the failure mode you want least. Symptoms are non-obvious: a wrong `cv2`, a
duplicate `cyclonedds` runtime, `pydantic` resolving out of the wrong tree.

Rules:

- Never add `source /opt/ros/humble/setup.bash` to `~/.bashrc`.
- Never add it to the bridge's systemd unit or `start_bridge.sh`.
- Use two separate terminals: one ROS shell, one bridge shell.
- §6 gives you an explicit opt-in script instead.

---

## 4. Device readiness check

Run on the Jetson before installing anything:

```bash
cat /etc/os-release | head -2
uname -m
python3 --version
df -h /
free -h
sudo nvpmodel -q
locale | grep -E "LANG|LC_ALL"
curl -sI https://packages.ros.org | head -1
```

| Check | Expected | If not met |
|---|---|---|
| OS / arch | Ubuntu 22.04.x, `aarch64` | Humble needs 22.04 exactly. 20.04 → Foxy, 24.04 → Jazzy. Reflash per `docs/08-low-level-sdk.md` §4.1 |
| Python | `3.10.x` | Not fixable by config — matches both Humble and the `cp310` DDS wheel |
| `df -h /` | ≥ 15 GB free | `ros-humble-desktop` plus SLAM/Nav2 packages is ~4–6 GB installed |
| `free -h` | ~8 GB total | Fixed hardware. See §10 for running within it |
| `nvpmodel -q` | `MAXN_SUPER` | `cat /etc/nvpmodel.conf \| grep POWER_MODEL`, then `sudo nvpmodel -m <id>` and reboot |
| locale | UTF-8 | ROS 2 requires it — fix below |
| `packages.ros.org` | `HTTP/2 200` or `301` | No internet on the WiFi interface; fix before continuing |

**Fix: locale** (ROS 2 will not install cleanly without UTF-8)

```bash
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

---

## 5. Install ROS 2 Humble

### 5.1 Enable the `universe` repository

```bash
sudo apt install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository universe
```

### 5.2 Add the ROS 2 apt source

ROS changed its apt bootstrap: the old raw-key method was replaced by a
`ros2-apt-source` package that keeps the signing key current. **Try the current
method first**; fall back if the release asset 404s.

**Current method:**

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F\" '{print $4}')
echo "ros-apt-source version: $ROS_APT_SOURCE_VERSION"
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo apt install -y /tmp/ros2-apt-source.deb
```

**Fallback (classic keyring method):**

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
```

Then:

```bash
sudo apt update
apt-cache policy ros-humble-desktop | head -3    # confirm a candidate version appears
```

If `apt-cache policy` shows no candidate, the source didn't take — check
`/etc/apt/sources.list.d/` and that `$UBUNTU_CODENAME` resolved to `jammy`.

### 5.3 Run the dry-run check from §3.1

**Do not skip this.** Read the removal list before proceeding.

### 5.4 Install

```bash
# Full desktop -- includes rviz2, which you want.
sudo apt install -y ros-humble-desktop

# Build tooling.
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-vcstool

# CycloneDDS RMW -- REQUIRED. Must match the robot's DDS implementation.
sudo apt install -y ros-humble-rmw-cyclonedds-cpp
```

If §3.1 told you to avoid `desktop`, substitute:

```bash
sudo apt install -y ros-humble-ros-base ros-humble-rviz2 ros-humble-rqt-common-plugins
```

### 5.5 SLAM and navigation packages

```bash
sudo apt install -y \
  ros-humble-rtabmap-ros \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-camera-calibration ros-humble-image-transport-plugins \
  ros-humble-tf2-tools ros-humble-tf-transformations \
  ros-humble-rosbag2-storage-mcap
```

`rosbag2-storage-mcap` is worth having from the start — MCAP handles large
image bags far better than the default SQLite3 storage.

### 5.6 Initialise `rosdep`

```bash
sudo rosdep init      # harmless "already exists" error if re-run
rosdep update         # run as your normal user, NOT with sudo
```

### 5.7 Verify

```bash
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"                          # expect: humble
ros2 pkg list | wc -l                       # expect several hundred (361 observed 2026-10-12)
ros2 pkg list | grep rmw_cyclonedds         # must return a line -- the RMW is required
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ros2 doctor --report | grep -A2 MIDDLEWARE
```

⚠️ **Corrected 2026-10-12.** This block used to say `ros2 --version`. **There is no
such flag** — `ros2` rejects it with `unrecognized arguments: --version`, which reads
as a broken install on a perfectly good one. `$ROS_DISTRO` is the honest check.

Quick two-terminal talker/listener check, both with ROS sourced:

```bash
ros2 run demo_nodes_cpp talker     # terminal 1
ros2 run demo_nodes_py listener    # terminal 2
```

⚠️ If the listener hears nothing, **do not debug it yet** — §6 changes the DDS
configuration and is the more likely cause of local discovery failure on this
device. Come back after §6.

---

## 6. Environment configuration — the part that actually matters

Three variables decide whether ROS 2 can see the robot. All three must be set in
every ROS shell, and **none of them are read from `robot_bridge/.env`**.

| Variable | Value | Why |
|---|---|---|
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | The robot's stack is CycloneDDS. The default `rmw_fastrtps_cpp` may partially interoperate, but don't spend a day finding out which topics silently don't |
| `ROS_DOMAIN_ID` | `0` | Must match the robot. `0` is the vendored SDK's `dds_config.yaml` default |
| `CYCLONEDDS_URI` | the file written by `scripts/setup_dds_env.sh` | Binds DDS to the NIC that routes to the robot, detected by route rather than hardcoded |

### 6.1 The domain-ID decision, and a documentation contradiction

`docs/08-low-level-sdk.md` **§8.2 (`:815-826`) is authoritative**: put the ROS 2
stack on the **same** domain the robot uses (`0`) and the same RMW, so its topics
are directly subscribable with no bridge node.

**§4.4 of that same file (`:490-496`) still says the opposite** — use a different
`ROS_DOMAIN_ID` such as `30` for isolation. That advice is superseded and the
file contradicts itself. Follow §8.2. Fixing §4.4 is on the doc-corrections list
in `docs/09-ros2-slam-nav2-plan.md`.

Sharing a domain with the robot's own graph is normal DDS practice. The real
risk is physical, not logical: heavy perception traffic sharing the wired link
with the robot's own low-latency control traffic. That's why LiDAR later gets its
own NIC (`docs/08-low-level-sdk.md:929-938`).

### 6.2 ⚠️ A restricted `CYCLONEDDS_URI` breaks local ROS 2 discovery when the cable is down

`setup_dds_env.sh` writes a config pinned to the interface that routes to the
robot. If that NIC is **down** — as `enP8p1s0` was on 2026-08-13 — CycloneDDS has
no usable interface, and even two ROS 2 nodes on the same machine fail to
discover each other. The symptom is `talker`/`listener` silence with no error,
which reads as a broken ROS install.

Two ways out:

```bash
# Cable is down / working offline: local-only, ignores CYCLONEDDS_URI's NIC pin.
unset CYCLONEDDS_URI
export ROS_LOCALHOST_ONLY=1
```

```bash
# Cable is up / talking to the robot: the real configuration.
unset ROS_LOCALHOST_ONLY
source ~/roverhub/roverhub-edge/scripts/setup_dds_env.sh
```

### 6.3 The setup script

Create `ros2_playground/scripts/setup_ros_env.sh`. **Must be sourced, not
executed** — the same rule as `setup_dds_env.sh`, and for the same reason:
executing it sets variables in a subshell that immediately exits.

```bash
#!/usr/bin/env bash
# Source me:  source ros2_playground/scripts/setup_ros_env.sh
# Sets up a ROS 2 Humble shell that can see the robot's DDS graph.
#
# Deliberately NOT in ~/.bashrc -- ROS 2 in the bridge's environment leaks
# PYTHONPATH/LD_LIBRARY_PATH into its venv. See guide 10 section 3.2.

if [ "${BASH_SOURCE[0]}" = "${0}" ]; then
  echo "ERROR: source this script, don't execute it." >&2
  exit 1
fi

source /opt/ros/humble/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0

EDGE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

# DDS binds to the NIC that routes to the robot. If the robot is not
# reachable, fall back to localhost-only -- otherwise a CYCLONEDDS_URI pinned
# to a DOWN interface stops even two local ROS 2 nodes from finding each
# other, which presents as a broken ROS install (see section 6.2).
#
# Test by reachability, not by parsing `ip route get`: with the wired NIC
# down the route still resolves via the WiFi gateway, so a route check
# reports success while nothing can actually be reached.
if ping -c 1 -W 1 192.168.5.2 >/dev/null 2>&1; then
  source "${EDGE_ROOT}/scripts/setup_dds_env.sh"
  unset ROS_LOCALHOST_ONLY
  echo "ROS 2 env: domain ${ROS_DOMAIN_ID}, cyclonedds, robot-facing NIC"
else
  unset CYCLONEDDS_URI
  export ROS_LOCALHOST_ONLY=1
  echo "ROS 2 env: domain ${ROS_DOMAIN_ID}, cyclonedds, LOCALHOST ONLY"
  echo "  (robot at 192.168.5.2 unreachable -- its topics will NOT be visible)"
fi

# Overlay the playground workspace if it has been built.
[ -f "${EDGE_ROOT}/ros2_playground/ws/install/setup.bash" ] && \
  source "${EDGE_ROOT}/ros2_playground/ws/install/setup.bash"
```

Verify:

```bash
source ~/roverhub/roverhub-edge/ros2_playground/scripts/setup_ros_env.sh
echo "RMW=$RMW_IMPLEMENTATION  DOMAIN=$ROS_DOMAIN_ID"
echo "URI=$CYCLONEDDS_URI"
```

An empty `CYCLONEDDS_URI` while the cable is up is the single most common cause
of a DDS subscriber that runs cleanly and receives nothing.

---

## 7. Bring up the wired link

ROS 2 cannot see the robot over WiFi. DDS is wired-only — that one *is* a real
SDK constraint, not a firewall artifact.

```bash
ip -brief addr                  # is enP8p1s0 UP and on 192.168.5.0/24?
ping -c 3 192.168.5.2
```

If it's down or unaddressed, follow
[`01-jetson-wired-network-setup.md`](01-jetson-wired-network-setup.md). Confirm
the interface name rather than assuming — it is `enP8p1s0` on this device, not
`eth0`.

If `ping` works but nothing else does, check
`docs/audit/2026-07-31-real-hardware-network-blocker-report.md` before debugging
further. A robot-side firewall dropping inbound TCP *and* UDP has already cost
this project weeks once; one cause explains both wired-gRPC and DDS silence.

⚠️ **Stop the bridge before any ROS 2 session that will command the robot.** It
holds its own gRPC channel, polls telemetry at 10 Hz, and its `IdleMonitor`
issues `ready → passive` after 300 s with no command. Read-only ROS 2
subscriptions can coexist with it fine.

---

## 8. First contact — the reconnaissance that answers the open questions

This is the payoff. Nothing here moves the robot.

```bash
source ~/roverhub/roverhub-edge/ros2_playground/scripts/setup_ros_env.sh

ros2 node list                  # does the robot's own ROS 2 graph appear?
ros2 topic list                 # rt/ prefix is stripped: /camera/camera2/image_compressed
ros2 topic list -t              # with type names -- the important variant
```

### 8.1 The control-channel questions

```bash
ros2 topic info /joy --verbose        # does the robot SUBSCRIBE? what QoS?
ros2 topic info /cmd_vel --verbose    # is there a Twist path instead?
ros2 topic list -t | grep -iE "joy|twist|cmd_vel|vel"
```

Record, for whichever exists: subscription count, reliability, durability,
history. A subscriber with **zero** publishers is exactly what you want to see —
it means the robot is *waiting* to be driven.

### 8.2 The measurements no document has ever recorded

```bash
ros2 topic hz /camera/camera2/image_compressed
ros2 topic hz /camera/camera2/image_depth
```

The repo has never recorded a real camera resolution or a measured depth rate —
only an in-code "~18 fps" note at `robot_bridge/stream_manager.py:33-35`.

⚠️ **`ros2 topic hz` will NOT work on `/lower/state`** (IMU, motors, BMS). Per
`docs/08-low-level-sdk.md:827-848` there are two message families with different
interop levels: the camera topics use standard `sensor_msgs`, so `rclpy` handles
them natively — but `rt/lower/state` uses Dobot's private `dobotmh4` package,
shipped only pre-built in the `.whl`/`.deb` with no `.msg` or IDL. ROS 2 will
list the topic and be unable to introspect it. Measure that rate with the DDS
wrapper instead, from the bridge's venv:

```bash
export CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml
export CYCLONEDDS_HOME=/usr/local/
~/roverhub/roverhub-edge/robot_bridge/.venv/bin/python - <<'EOF'
import os, time, dds_middleware_python as dds
CONFIG = os.path.expanduser(
    "~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/low_level/python/config/dds_config.yaml")
mw = dds.PyDDSMiddleware(CONFIG)          # a YAML path, NOT a bare domain id
n = [0]
mw.subscribeLowerState("rt/lower/state", lambda _s: n.__setitem__(0, n[0] + 1),
                       {"reliability": "best_effort", "history_kind": "keep_last",
                        "history_depth": 1, "durability": "volatile"})
t0 = time.monotonic(); time.sleep(10)
print(f"{n[0] / (time.monotonic() - t0):.1f} Hz over 10 s")
EOF
```

**Measured 2026-10-16 on the Jetson: 995 Hz** — so `low_level_reader.py`'s 5 Hz
gate is discarding 199 of every 200 samples.

⚠️ **An earlier version of this snippet was wrong and silently returned `0 msgs`
on a host where the link was fine.** It called `PyDDSMiddleware()` with no
argument and `create_subscription(..., {})` with an empty QoS dict. Three things
matter, and the bridge does all three (`dobot_adapter.subscribe_lower_state`):

- **Pass the vendored YAML config path.** The constructor is overloaded — a str
  is a config path, an int a bare domain id — and the bare domain id delivers no
  samples at all (`dobot_adapter.dds_middleware_arg` documents this).
- **Use `subscribeLowerState`**, which registers the private `dobotmh4`
  `LowerState_` type. The generic `create_subscription` does not.
- **Pass a real reader QoS.** An empty dict is not "defaults".

A probe that reports 0 Hz is only evidence once it has reported a non-zero rate
on a host known to be working. Run it on both devices before concluding anything.

⚠️ **Sample resolution repeatedly over several minutes, not once.** Dobot
confirmed 2026-08-13 that the camera is physically 1080p and the robot
**adaptively downscales the live stream based on network conditions**.
`CompressedImage` carries no width/height field, so resolution has to come from
decoding the JPEG:

```bash
python3 -c "
import rclpy, cv2, numpy as np, collections
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
rclpy.init(); n = rclpy.create_node('res_probe'); seen = collections.Counter()
def cb(m):
    a = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
    seen[None if a is None else a.shape[:2]] += 1
    print(dict(seen), end='\r')
n.create_subscription(CompressedImage, '/camera/camera2/image_compressed', cb, 10)
rclpy.spin(n)"
```

A single resolution tier means you can calibrate once. Multiple tiers means
intrinsics must be scaled per frame — see the plan's Stage 2.

### 8.3 Look at it — and the Jetson is headless, so read this first

```bash
rviz2      # add an Image display on /camera/camera2/image_compressed
```

⚠️ **That line assumes a display exists. Over SSH it will not open a window.**
`rviz2` is an OpenGL application and this device is administered headless, so
"run `rviz2`" is only half an instruction. Three ways to actually see it, best
first for this setup:

**1. Foxglove Studio on the dev machine + a bridge on the Jetson.** The practical
answer, and the only one that stays usable over WiFi.

```bash
sudo apt install -y ros-humble-foxglove-bridge
# then, in a shell with the ROS env sourced (section 6.3):
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

Then point Foxglove Studio (runs natively on Windows and macOS) at
`ws://10.0.12.116:8765`. It renders images, TF trees and point clouds over a
WebSocket, compresses far better than forwarded X, and opens the **MCAP** bags
`rosbag2-storage-mcap` is installed for — so the same tool covers live viewing
and offline replay of recorded sessions.

**2. A monitor on the Jetson.** Best fidelity, worst ergonomics. Worth it for a
dedicated SLAM tuning session where you are sitting with the robot anyway.

**3. `ssh -X` / `ssh -Y`.** Works, and is fine for a single Image display at low
rate. A 10 Hz point cloud through X forwarding over WiFi will crawl — see §10,
where `rviz2` is already named the heaviest single consumer on this device.

Whichever you pick, §11's QoS trap still applies: `rviz2`'s Image display
defaults to **reliable**, while the robot publishes best-effort, so an image
topic with a healthy `ros2 topic hz` can still render nothing until you set the
display's Reliability Policy to Best Effort. Foxglove gets this right by default,
which is a second reason to prefer it.

### 8.4 Twist discovery without ROS 2

The bridge's venv can publish `Twist` today (`ros2_playground/docs/00-recon-report.md`
§3), so this cross-checks §8.1 independently of the ROS install:

```bash
~/roverhub/roverhub-edge/robot_bridge/.venv/bin/python -c "
import dds_middleware_python as m
mw = m.PyDDSMiddleware()
mw.create_publisher('Twist', 'rt/cmd_vel', {})
print('publisher created -- topic name accepted by the client library')"
```

⚠️ Creating a publisher proves nothing about the robot; it only proves the
client library will write that type. **Do not publish a non-zero Twist** until
the Stage 1 safety protocol is in place (bridge stopped, human on the E-Stop,
in-place yaw only).

---

## 9. Create the workspace

```bash
mkdir -p ~/roverhub/roverhub-edge/ros2_playground/ws/src
cd ~/roverhub/roverhub-edge/ros2_playground/ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install     # succeeds trivially with an empty src/
source install/setup.bash
```

`--symlink-install` lets you edit Python nodes without rebuilding — worth having
for a playground.

⚠️ **Do not `colcon build` with the playground workspace already sourced** in the
same shell. Overlaying a workspace on itself produces confusing stale-package
behaviour. Build in a clean shell that has sourced only `/opt/ros/humble`.

---

## 10. Living within 8 GB

| Pressure | Mitigation |
|---|---|
| `rviz2` + RTAB-Map + bridge together | Don't run the bridge during SLAM sessions — it isn't needed and it competes for the robot |
| `rviz2` is the heaviest single consumer | Add only the displays you need; a full point cloud at 10 Hz is expensive |
| `colcon build` parallelism | `colcon build --executor sequential` if builds get OOM-killed |
| No swap by default | `sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile` — there's 203 GB free, so this is cheap. Add to `/etc/fstab` to persist |

Recording headroom is *not* a concern: root is on a 233 GB NVMe with 203 GB free,
which at the ~21 GB/hour worst case for uncompressed RGB-D is about 9 hours.

---

## 11. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `apt-cache policy ros-humble-desktop` shows no candidate | apt source didn't apply. Check `/etc/apt/sources.list.d/`, confirm `$UBUNTU_CODENAME` resolved to `jammy`, re-run `sudo apt update` |
| `talker`/`listener` hear nothing, no error | The wired NIC is down while `CYCLONEDDS_URI` pins DDS to it — §6.2. `unset CYCLONEDDS_URI; export ROS_LOCALHOST_ONLY=1` |
| `ros2 topic list` shows only `/parameter_events` and `/rosout` | Not on the robot's domain, or the cable is down. Check `echo $ROS_DOMAIN_ID` (want `0`), `echo $RMW_IMPLEMENTATION` (want `rmw_cyclonedds_cpp`), and `ping 192.168.5.2` |
| Robot topics visible but `ros2 topic echo` prints nothing | QoS mismatch — the robot publishes `best_effort` (`docs/08-low-level-sdk.md:85-96`). Use `ros2 topic echo /topic --qos-reliability best_effort` |
| `ros2 topic hz` reports a rate but `rviz2` shows no image | `rviz2`'s Image display defaults to `reliable`; set its Reliability Policy to Best Effort |
| Bridge suddenly fails to import `pydantic`/`cv2` after ROS work | ROS was sourced in that shell before activating the venv — §3.2. Open a fresh shell |
| `rosdep update` fails with a permissions error | It was run under `sudo`. Only `rosdep init` needs root |
| DDS subscriber crashes on Ctrl+C with `EntityDelegate::prevent_callbacks(): Assertion 'false' failed` | Known vendor defect, cosmetic — data was received correctly. Seen on E2/E4/E5/E6 (`docs/07-tracker.md:499-503`) |
| `colcon build` OOM-killed | `--executor sequential`, and add swap per §10 |
| Robot topics appear, then vanish mid-session | Wired link dropped, or the robot power-cycled. `ip -brief addr`, `ping 192.168.5.2` |

---

## 12. Known gaps to expect

Everything in this guide up to §7 was written against a device where **the wired
link was down and ROS 2 was not yet installed**. Sections 1–6 are verified
against the real device's measured state; §7 onward is the documented procedure
and has **not yet been executed against the robot**.

Expect at least one surprise on first contact — that's the normal outcome, not a
sign the guide is wrong. The specific things most likely to differ from what's
written here:

- **Whether the robot's nodes appear in `ros2 node list` at all.** The robot's
  controller is real ROS 2, but `dds_middleware_python`-style raw DDS clients
  don't register in the node graph. If topics appear while nodes don't, that's
  informative, not broken.
- **The `/joy` topic name and QoS.** Entirely undocumented; the engineer gave the
  type and rate, nothing else.
- **Whether a Twist topic exists.** The client library supports the type; that
  says nothing about the robot.
- **Camera resolution stability** under adaptive downscaling.

Report whatever you find back into `ros2_playground/docs/00-recon-report.md` and
`docs/07-tracker.md`, and correct this guide.

---

## 13. Related documents

| Document | Contents |
|---|---|
| `ros2_playground/README.md` | What the playground is for, current status, safety rules |
| `ros2_playground/docs/00-recon-report.md` | Measured host state and the full DDS API surface |
| Root `docs/09-ros2-slam-nav2-plan.md` | Stage plan and WBS for SLAM/Nav2 |
| Root `docs/08-low-level-sdk.md` §8 | Why the robot's ROS 2 layer is genuine; backpack design |
| [`01-jetson-wired-network-setup.md`](01-jetson-wired-network-setup.md) | Wired link setup and troubleshooting |
| [`06-jetson-deployment-testing-guide.md`](06-jetson-deployment-testing-guide.md) | Bridge deployment — the prerequisite for this guide |
| [`07-edge-ssh-and-sync.md`](07-edge-ssh-and-sync.md) | Keeping the device in sync with the repo |
