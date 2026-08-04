# Raspberry Pi Deployment & Running Multiple Edge Devices

Purpose: two related things.

1. **Deploying to a Raspberry Pi** — you can reuse the existing guides almost
   entirely; this covers exactly what changes, and the one trap that will stop
   you dead if you pick the wrong OS image.
2. **Running two edge devices against one robot** — which has a genuine
   **duplicate-command hazard** that isn't obvious and isn't guarded against in
   code. Read §3 before you start both bridges.

---

## 1. Can you use the same deployment docs? Mostly yes.

[`06-jetson-deployment-testing-guide.md`](06-jetson-deployment-testing-guide.md)
is the spine — the phased gRPC-then-DDS test plan, `.env` layout, DDS setup, and
troubleshooting all apply unchanged. The root repo's
`docs/08-low-level-sdk.md` §5 has Pi-specific flashing steps.

What differs:

| Step | Jetson | Raspberry Pi |
|---|---|---|
| OS image | JetPack 6 via NVIDIA SDK Manager | **Ubuntu Server 22.04 LTS (64-bit)** via Raspberry Pi Imager — see §2.1, this matters more than it looks |
| Power mode (`sudo nvpmodel -q` → `MAXN_SUPER`) | Required | **Skip** — Jetson-only, no equivalent |
| Device readiness checks (guide 06 §5) | All apply | All apply **except** `nvpmodel`; `uname -m` should still be `aarch64` and `python3 --version` still **3.10.x** |
| Ignorable interfaces | `l4tbr0`, `can0`, `usb0/1`, `docker0` | `docker0` only — the L4T/CAN ones don't exist |
| Wired interface name | `enP8p1s0` (observed) | commonly `eth0` or `end0` — **nothing to configure**, `setup_dds_env.sh` detects by route |
| DDS `.deb` / wheel | `arm64` / `linux_aarch64` | **identical files** — Pi 4/5 is also `aarch64` |
| Video | MJPEG relay now, GStreamer+NVENC later (R1) | MJPEG relay works identically. **NVENC path is Jetson-only** — no hardware encoder on Pi |
| SSH key setup, sync/SDK scripts | [guide 07](07-edge-ssh-and-sync.md) | Identical — just a different `EDGE_HOST` |

---

## 2. Raspberry Pi specifics

### 2.1 The OS choice is not a preference — it's a hard constraint

**Use Ubuntu Server 22.04 LTS (64-bit). Do not use Raspberry Pi OS.**

`docs/08-low-level-sdk.md` §5.1 says this and gives the apt-package-set reason.
The more decisive reason is the **Python version**, because the vendored DDS
wheel is `cp310`-tagged — i.e. it installs on Python 3.10 and nothing else:

| OS | Default Python | `pip install dds_middleware_python-…-cp310-…whl` |
|---|---|---|
| **Ubuntu Server 22.04 (64-bit)** | **3.10.x** | ✅ installs |
| Raspberry Pi OS Bookworm (Debian 12) | 3.11 | ❌ `not a supported wheel on this platform` |
| Raspberry Pi OS Bullseye (Debian 11) | 3.9 | ❌ same failure |

There is no config flag or `--force` that fixes this — the wheel contains
compiled CPython 3.10 ABI bindings. On the wrong image you'd get through
flashing, networking, and the `.deb` install, then hit a wall at the Python
bindings with no low-level DDS at all.

Confirm immediately after first boot, before installing anything:

```bash
uname -m           # expect aarch64
python3 --version  # expect 3.10.x -- if it says 3.11 or 3.9, reflash
```

### 2.2 Everything else follows the existing guides

- **Flash + headless setup:** `docs/08-low-level-sdk.md` §5.1 (enable SSH,
  set user/hostname/WiFi in Imager's advanced options before writing).
- **Wired link to the robot:** [guide 01](01-jetson-wired-network-setup.md) — it's
  written around `nmcli`, which Ubuntu Server 22.04 on Pi also uses. Note the
  IP allocation constraint in §3.2 below: **don't reuse `192.168.5.10`.**
- **Code + deps + `.env` + phased test:** [guide 06](06-jetson-deployment-testing-guide.md)
  §6–§9, skipping `nvpmodel`.
- **DDS env:** `source scripts/setup_dds_env.sh` — route-based detection means the
  Pi's different interface name needs no special handling.
- **SSH keys and sync:** [guide 07](07-edge-ssh-and-sync.md), with
  `EDGE_HOST=<pi-ip> scripts/check_edge_sync.sh`.

### 2.3 This is the first real Pi run — expect to find something

`docs/08-low-level-sdk.md` §5 is explicit that Pi compatibility is **inferred
from the generic wheel/`.deb` filename tags, not verified on real Pi hardware.**
The reasoning is sound (no Tegra/CUDA/NVENC tags, pure CycloneDDS + bindings),
but it's inference. If the wheel does fail on a correct Ubuntu 22.04 / Python
3.10 image, §5.3 has the C++ fallback — and please record the outcome in
`docs/07-tracker.md` either way, since it closes a real open question.

Also expect the same **native library gap** the Jetson hit — the `.deb` and pip
don't pull these, and it fails only at first import:

```bash
sudo apt update
sudo apt install -y libboost-dev libopencv-dev libyaml-cpp-dev
```

---

## 3. ⚠️ Running two edge devices against one robot

This is the part with a real hazard. Read it before starting both bridges.

### 3.1 The duplicate-command hazard

**Do not run two full `robot_bridge` instances with the same `ROBOT_ID` and
`SITE_ID`.** Both would subscribe to the same MQTT command topic:

```
roverhub/{site_id}/{robot_id}/commands
```

MQTT is publish/subscribe, **not** a work queue. Every subscriber receives every
message. So one operator clicking "walk forward" once would have **both** bridges
independently validate it, send it over gRPC, and publish an ack — the robot gets
the command twice, and the cloud sees two conflicting ack streams for one
`command_id`.

This is not theoretical or guarded against:

- `connection_manager.py:87-90` — `subscribe_commands()` subscribes to that exact
  topic with `qos=1`. No shared-subscription (`$share/`) prefix, no owner check.
- `main.py:66` — `await adapter.connect()` runs **unconditionally**. There is no
  "telemetry-only" or read-only mode; if the bridge starts, it holds a gRPC
  control connection and accepts commands.
- Both would also publish telemetry/state/heartbeat to the same topics, so the
  cloud's registry gets last-write-wins from two sources.

It also directly violates the safety rule in `CLAUDE.md`: *"The edge bridge is
the sole authority for SDK calls, state transitions, and safety interlocks."*
Two authorities means no authority.

### 3.2 Network layout for two devices

The robot has **one** Ethernet port, so two wired edge devices need an unmanaged
switch between them:

```
        ┌─────────────────┐
        │  Robot .2       │
        └────────┬────────┘
                 │
          ┌──────┴───────┐
          │   switch     │
          └──┬───────┬───┘
             │       │
   ┌─────────┴─┐   ┌─┴──────────┐
   │ Jetson .10│   │  Pi  .30   │
   └───────────┘   └────────────┘
```

**IP allocation on `192.168.5.0/24`** — keep a record, collisions are painful to
diagnose:

| Host | IP |
|---|---|
| Robot | `.2` (factory-fixed) |
| Jetson | `.10` |
| Windows dev PC (when cabled directly) | `.20` |
| **Raspberry Pi** | **`.30`** ← use this, `.10`/`.20` are taken |

**Prefer a cheap unmanaged switch.** Unmanaged switches flood multicast, which is
what DDS's SPDP discovery (`239.255.0.1:7400`) needs. A *managed* switch with
IGMP snooping enabled and no multicast router present can silently prune that
traffic — producing exactly the "discovery works / no data arrives" symptom that
cost us the whole 2026-07-31 investigation. If you must use a managed switch and
DDS goes quiet, disable IGMP snooping on that VLAN first.

### 3.3 Safe multi-device test configurations

| Goal | How | Safe? |
|---|---|---|
| **Compare Pi vs Jetson DDS/telemetry behaviour** | Only **one** device runs `robot_bridge`. The other runs the read-only vendored examples (`e1`/`e2`/`e4`/`e5`/`e6`) or `low_level_sdk_playground`'s subscribe-only menus. DDS is pub/sub — multiple *subscribers* are completely fine. | ✅ Recommended |
| **Verify the Pi can run the full bridge** | Stop the Jetson's bridge first (`pkill -f 'python main.py'`), then start the Pi's. One bridge at a time. | ✅ |
| **Both bridges up, same `ROBOT_ID`** | — | ❌ **Don't.** Duplicate command execution per §3.1. |
| **Both bridges up, different `ROBOT_ID`/`BRIDGE_ID`** | Technically avoids the MQTT collision — but the cloud then shows two robots that are physically one, and both still hold gRPC control. Only issue commands to one, and know that its telemetry is a duplicate view of the same hardware. | ⚠️ Telemetry-comparison only; never command both |

For the last row, give each device a distinct identity in its `.env`:

```bash
# Jetson
BRIDGE_ID=bridge-jetson-01
ROBOT_ID=robot-dev-01

# Raspberry Pi
BRIDGE_ID=bridge-pi-01
ROBOT_ID=robot-dev-01-pi     # distinct, or the topics collide
```

### 3.4 Confirm only one bridge is live

Before issuing any command, check both devices:

```bash
ssh rover@10.0.12.116 "pgrep -af 'python main.py' || echo 'jetson: no bridge'"
ssh <pi-user>@<pi-ip>   "pgrep -af 'python main.py' || echo 'pi: no bridge'"
```

Also watch the command topic while you click once in the UI — two acks for one
`command_id` is the signature of this problem:

```powershell
docker exec roverhub-mosquitto mosquitto_sub -h localhost -t 'roverhub/+/+/ack' -v
```

---

## 4. Verification checklist for the Pi

Mirrors guide 06's phased approach — prove each layer before adding the next.

```bash
# 0. OS/arch/Python (before installing anything)
uname -m && python3 --version && cat /etc/os-release | head -2

# 1. Wired link to the robot
ip -br addr show                     # expect 192.168.5.30/24 on the wired NIC
ip route get 192.168.5.2             # must be direct: "dev <nic> src 192.168.5.30", no "via"
ping -c 3 192.168.5.2

# 2. gRPC (Phase 1) -- with the Jetson's bridge STOPPED
python3 -c "from dobot_quad import RobotClient; print(RobotClient('192.168.5.2:50051').get_current_state_name())"

# 3. DDS env + bindings
source ~/roverhub/roverhub-edge/scripts/setup_dds_env.sh
echo $CYCLONEDDS_URI
python3 -c "import dds_middleware_python; print('ok')"

# 4. DDS data (Phase 2) -- read-only, safe to run alongside the Jetson
cd ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/low_level/python
python3 e4_imu_state_sub.py          # let it run 15-30s

# 5. Sync check from the dev machine
EDGE_HOST=<pi-ip> EDGE_USER=<pi-user> roverhub-edge/scripts/check_edge_sync.sh
```

Step 2's success is the interesting one for a *second* device: it confirms the
robot's gRPC server accepts a connection from a different host, which we've only
ever exercised from the Jetson and the Windows dev PC one at a time.
