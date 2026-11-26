# Jetson Deployment & Testing Guide

Purpose: you've flashed and set up the Jetson Orin Nano (JetPack 6, per
`docs/04-edge-bridge.md` and the root repo's `docs/08-low-level-sdk.md` §4.1)
and are ready to get `robot_bridge/` running on it against the real robot for
the first time. This doc is the practical, edge-repo-local checklist for
that: network prerequisites, transferring the code, installing dependencies,
and a **phased test plan** that verifies gRPC before touching DDS, so a
failure in one layer doesn't get confused for a failure in the other.

For the full JetPack flashing steps and the original network/DDS rationale,
see the root repo's `docs/08-low-level-sdk.md` §4 — this guide assumes that
part is already done and focuses on what comes after: code on the device,
bridge running, verified against real hardware.

## 1. Network topology for this setup

**Update (2026-08-04): the 2026-07-28 finding below was wrong, and has
since been disproven on real hardware.** gRPC was found unresponsive over
wired on the first device tested, and this section briefly concluded gRPC
was WiFi-only. The actual cause was a **robot-side firewall** on that
specific unit, silently dropping inbound TCP (and, it turned out, UDP —
affecting DDS reception too) on the wired interface. Once that firewall
was corrected, gRPC worked over wired exactly as the vendored SDK's own
README, install docs, and `RobotClient` default all say it should
(`192.168.5.2:50051`). Full diagnosis writeup:
`02-vendor-high-level-examples-testing-guide.md` §4 (the general technique —
`nmap` filtered-vs-closed, cross-host verification, a UDP ICMP fingerprint
test — is worth knowing regardless of this specific finding); investigation
history: `docs/audit/2026-07-31-real-hardware-network-blocker-report.md`.

**Practical implication — don't repeat the original mistake on a new
robot.** If wired gRPC seems unresponsive on a device you're bringing up,
don't conclude "gRPC is WiFi-only" from that alone — work through
`02-vendor-high-level-examples-testing-guide.md` §4 first to check whether
it's actually a firewall on that specific unit (as it was here) before
falling back to WiFi as a workaround.

Also **the robot does not necessarily host its own WiFi hotspot** — the
vendored SDK's docs assume a `Rover-*` SSID at a fixed `192.168.1.6`, but
a real deployed unit may instead be joined to the site's regular WiFi
network as a client, at a DHCP-assigned address you have to discover per
deployment.

**Once the robot's wired-interface firewall is confirmed open** (or was
never an issue), the preferred production topology is the single-cable one
the vendored SDK documents — both interfaces over one wired link:

| Network | Interface | Carries |
|---|---|---|
| Wired `192.168.5.0/24` | Jetson's wired interface (confirm actual name — not necessarily `eth0`) ↔ robot at `192.168.5.2` | **Both gRPC and DDS** — the SDK's documented default, and the topology that removes any dependency on site WiFi for the robot to be controllable at all (important for a Jetson "backpack" riding on the robot). |
| WiFi | Jetson's WiFi interface (confirm actual name — not necessarily `wlan0`) | The Jetson's cloud/MQTT uplink, and your own access to the Jetson (SSH, code transfer, video relay, frontend). Also available as a gRPC control fallback if a specific unit's wired gRPC genuinely can't be fixed — confirm that's actually necessary via §4's checklist first, rather than assuming it. |

If you're still working through a wired-gRPC issue on a new device and
haven't yet ruled out a robot-side firewall, join your dev laptop to
whatever WiFi the robot and Jetson are both on as a stopgap — discover the
robot's actual WiFi IP per deployment (it won't always be `192.168.1.6`)
and use that for `ROBOT_IP` in `.env` (§8) temporarily while you diagnose
the wired path.

## 2. Pre-transfer: verify everything passes against fakes first

Do this on your dev machine, **before** touching the Jetson, so any bug you
hit on real hardware is a real-hardware issue, not a logic bug you could've
caught earlier:

```bash
cd roverhub-edge/robot_bridge && pip install -r requirements.txt && pytest
cd ../sdk_playground && pytest
cd ../low_level_sdk_playground && pytest
```

The schemas have their own repo and test suite — run it from wherever you cloned
them, on the **dev machine** (it needs the vendored SDK as a sibling, or 4 of its
tests skip):

```bash
cd <your>/shared && pytest    # expect 41 passed, not 37 passed / 4 skipped
```

Those 4 are the SDK-drift tripwire: they parse the vendored Dobot SDK's own
`VALID_*` constants and fail if `robot_capabilities.py` has drifted. A run reporting
skips isn't checking that.

All of these run against fakes/simulated clients — no hardware or DDS
middleware needed. A clean run here is the baseline; if something fails
after the real-hardware run below, come back and re-check this baseline
first to rule out a regression versus a hardware surprise.

## 3. Physical safety checklist (do this before any command reaches the robot)

Straight from `docs/08-low-level-sdk.md` §6, worth repeating here since this
is the point where commands start reaching real hardware:

- Robot on flat, open ground, area clear of people and valuables.
- You understand what the code you're about to run will actually send.
- Keep Ctrl+C within reach at all times.
- Know where `kill_robot.py` is before you need it (§12 below) — it is
  **not** the same as E-stop; there's no automatic recovery from it.

## 4. Network setup on the Jetson

Full step-by-step (interface discovery, static IP via `nmcli`, verification,
troubleshooting): [`01-jetson-wired-network-setup.md`](01-jetson-wired-network-setup.md).
Summary:

1. Confirm the actual wired interface name — **not necessarily `eth0`**;
   the first device used predictable naming (`enP8p1s0`). Don't assume;
   check with `ip link show`.
2. Assign a static IP on `192.168.5.0/24` to that interface (via `nmcli` on
   this device — see the linked guide; `docs/02-system-architecture.md`
   §19.2's `netplan` example only applies on devices that actually use
   netplan, which this one did not) and confirm you can reach the robot:
   ```bash
   ping -c 3 192.168.5.2
   ```
3. Confirm the WiFi interface (again, check the real name — was `wlP1p1s0`
   on the first device, not `wlan0`) is joined to your router's WiFi (same
   network as your dev laptop — see §1) and note the Jetson's IP on that
   network (`ip addr show <wifi-interface>`, or check your router's client
   list) — you'll need it for SSH and for pointing the frontend at the
   video relay later.
4. **Turn off WiFi power saving — at both layers.** Skip this and the
   WiFi will stall for seconds at a time while still connected, the bridge
   loses MQTT, and the cloud-loss policy lies the robot down after 30 s.
   Measured on rover-jetson 2026-11-18: 21.7 % of pings lost in 160
   outages over 25 min, the longest 17 s. Full diagnosis:
   `docs/audit/2026-11-18-jetson-wifi-stalls.md` in the root repo.

   The Orin Nano dev kit's WiFi is a **Realtek RTL8822CE** on an
   out-of-tree driver (`rtl8822ce`), and it has a power-saving switch of
   its own that `iw` and NetworkManager **do not control**. Turning off
   the usual one is not enough — `iw` will report `Power save: off` while
   the driver keeps dozing.

   ```bash
   # Which module drives the WiFi? These options are for rtl8822ce only.
   basename "$(readlink -f /sys/class/net/<wifi-interface>/device/driver/module)"

   # Layer 1: NetworkManager's power saving (2 = disable). Use the profile
   # name from `nmcli -t -f NAME,DEVICE con show --active`.
   sudo nmcli connection modify "<wifi-profile>" 802-11-wireless.powersave 2

   # Layer 2: the Realtek driver's own power saving, plus the country code
   # (unset, it falls back to the restrictive WORLD regulatory domain).
   # The file is in the repo, so it arrives with the code -- copy, don't type.
   sudo cp ~/roverhub/roverhub-edge/deploy/rtl8822ce.conf /etc/modprobe.d/
   sudo reboot
   ```

   (Before the code is on the device, the same line by hand:
   `echo "options rtl8822ce rtw_power_mgnt=0 rtw_ips_mode=0 rtw_smart_ps=0 rtw_wmm_smart_ps=0 rtw_country_code=KR" | sudo tee /etc/modprobe.d/rtl8822ce.conf`.)

   **This is permanent:** `/etc/modprobe.d` survives reboots and the driver
   re-reads it every time it loads. What loses it is a reflash, a new
   device, or a different WiFi card — which is what the check below is for.

   The options apply only when the module loads, hence the reboot. Lie the
   robot down first: the reboot cuts the bridge, and on 2026-11-18 the
   Jetson took 4–5 minutes to come back (bridge silent 15:42:04, kernel
   up 15:46:45). Then verify **from your dev machine** — it must end
   `VERDICT: the WiFi is kept awake, and stays that way after a reboot.`:

   ```bash
   roverhub-edge/scripts/check_wifi_power.sh                       # the Jetson
   EDGE_HOST=<device-ip> roverhub-edge/scripts/check_wifi_power.sh # any other
   ```

   It checks both layers and that the setting is in `/etc/modprobe.d`, not
   just set for the running boot, and prints the fix if anything is off.
   `preflight.sh` runs it on both devices, so a device that loses the
   setting shows up before the next hardware session. By hand, on the
   device, the same four facts:

   ```bash
   iw dev <wifi-interface> get power_save                  # Power save: off
   cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt     # 0  (was 2)
   cat /sys/module/rtl8822ce/parameters/rtw_ips_mode       # 0  (was 1)
   cat /sys/module/rtl8822ce/parameters/rtw_country_code   # KR
   ```

   Use your own country's code if the device is deployed elsewhere (the
   check warns, but passes, when the device's line differs from the
   repo's). A different WiFi card has a different module: the check then
   verifies only the `iw` layer, and an `options` line for a module that
   never loads does nothing.

## 5. Device readiness check

Before transferring any code, confirm the device itself is actually ready
to run it — this catches missing system packages and OS-level quirks up
front, rather than deep into a later step (e.g. a venv silently failing to
create mid-dependency-install).

Run on the Jetson:

```bash
cat /etc/os-release
uname -m
python3 --version
python3 -m venv /tmp/venv-check && echo "venv OK" && rm -rf /tmp/venv-check
which rsync git pip3
df -h ~
free -h
sudo nvpmodel -q
```

| Check | Expected | If not met |
|---|---|---|
| OS / arch | Ubuntu 22.04.x (JetPack 6), `aarch64` | Wrong image — reflash per `docs/08-low-level-sdk.md` §4.1 |
| Python | `3.10.x` — the vendored DDS wheel is `cp310`-specific | Not fixable via config; needs a matching Python/JetPack version |
| `python3 -m venv ...` | succeeds | `ensurepip is not available` → install `python3.10-venv` (below) |
| `rsync`, `git`, `pip3` | all present | `sudo apt install -y rsync git python3-pip` |
| `df -h ~` | several GB free | Free up space, or use a bigger drive |
| `free -h` | ~8GB total | Fixed hardware — nothing to fix |
| `sudo nvpmodel -q` | `MAXN_SUPER` | Switch power mode (below) |

Root filesystem may show as an NVMe device (`nvme0n1p1`) rather than the
microSD (`mmcblk0p1`) the base flashing docs assume — either is fine, no
config difference either way.

**Fix: missing `venv`/`pip`**

```bash
sudo apt update
sudo apt install -y python3.10-venv python3-pip
python3 -m venv /tmp/venv-check && echo "venv OK now" && rm -rf /tmp/venv-check
```

**Fix: power mode — `MAXN_SUPER`.** Measured on rover-jetson, 2026-11-19.
It was capped at 25W that morning, as a suspected cause of a slow boot. The slow
boot turned out to be the firmware boot order (guide 11 §3.1), not power. At
25W the CPU ran at 1.344 GHz, with a load around 10 on 6 cores: the nav relay
72 %, perception 46 %, the bridge 45 %, `odom_tf` 34 %, the lidar driver 28 %,
plus Nav2. The WiFi then stalled over and over, with power saving off and a
−58 dBm signal. Back on `MAXN_SUPER` (1.728 GHz), with the same nav,
perception and bridge stack running:

| | 25W | `MAXN_SUPER` (15 min, 14:45–15:00) |
|---|---|---|
| Ping loss | 11 % | 0.4 % (4 of 900) |
| Round trip, average | 80 ms | 3 ms |
| Round trip, worst | 777 ms | 175 ms |
| Broker cut the bridge | 9 times in 30 min | 0 times in 16 min |
| Load average, 6 cores | about 10 | 7.2 |

⚠️ **Power caveat.** Powered from the robot, `MAXN_SUPER` plus the lidar's 18 W
startup surge needs about 55 W from the 24 V accessory port, against a limit of
under 50 W (root `docs/10-backpack-power-and-networking.md` §2.3). That is a
peak at start-up, not the steady load.

List the modes first; the IDs can differ between images (on JetPack 6.2.2:
0 = 15W, 1 = 25W, 2 = `MAXN_SUPER`):

```bash
cat /etc/nvpmodel.conf | grep -i "POWER_MODEL"
sudo nvpmodel -m <id-for-MAXN_SUPER>
sudo reboot   # power-mode changes need a reboot to fully apply (all cores online, max clocks)
```

After rebooting, `sudo nvpmodel -q` should report `MAXN_SUPER`. Guide 18's
installer sets this for you.

## 6. Transfer the code

Use a single project folder on the Jetson, `~/roverhub/`, holding both
`roverhub-edge/` and `shared/` as siblings — keeps the Jetson's home
directory clean of project files. Nothing depends on this arrangement — §7 installs
the schemas by absolute path, so the folder names and nesting are purely
convention. (An earlier revision required `shared/` to be exactly one level above
the edge repo; that constraint is gone.)

**`roverhub-edge/`** has a real git remote and no uncommitted local
changes to `robot_bridge/`/`vendor/`, so clone it directly on the Jetson
(needs internet via the WiFi interface from §4):

```bash
mkdir -p ~/roverhub
# Private repo: needs this device's own GitHub key first (08 §8, 07 §1.5).
git clone git@github.com:dgholmes/roverhub-edge.git ~/roverhub/roverhub-edge
cd ~/roverhub/roverhub-edge
git submodule update --init --recursive   # pulls in vendor/dobot_quad_sdk
ls vendor/dobot_quad_sdk/dist/             # confirm populated -- should list .whl/.deb files
```

Bringing `sdk_playground/` and `low_level_sdk_playground/` along for the
ride is fine and expected (they're part of the same clone) — `kill_robot.py`
and the DDS feature-tester live there and you'll want them on-device for
troubleshooting/safety per the other guides.

**`shared/`** — **clone it from its own repo.** As of 2026-08-11 the schemas live
in `github.com/dgholmes/roverhub-shared`, not inside the root repo, so you get only
the wire-contract package. Both the original `scp` transfer *and* the
clone-the-root-repo instruction that briefly replaced it are obsolete:

```bash
git clone git@github.com:dgholmes/roverhub-shared.git ~/roverhub/shared
```

⚠️ **SSH URL, not HTTPS** — that repo is private, and an HTTPS clone prompts for a
token while ignoring any SSH key you've registered; a plain GitHub password is
rejected and surfaces as a misleading `403 Write access to repository not granted`.
See `08-raspberry-pi-deployment.md` §8 for the key setup.

**Standard layout, used on every environment** — the dev machine, the Jetson, and
the Raspberry Pi (`08-raspberry-pi-deployment.md` §8) all look like this:

```
~/roverhub/
├── shared/            <- wire-contract schemas (own repo)
└── roverhub-edge/     <- the bridge (own repo, vendored SDK submodule inside)
```

Keeping them identical means the paths in these guides work everywhere and
`check_edge_sync.sh` needs no overrides — its defaults assume exactly this.
`~/roverhub/` itself is just a plain directory, not a checkout of anything.

⚠️ **If this device's `~/roverhub` is a clone of the root repo** (a brief window of
this guide told you to make one), `git pull` there will now **delete `shared/`** —
the extraction commit removes those files from that repo's tracking. Pull first,
then clone the real repo into its place:
```bash
cd ~/roverhub && git pull && git clone git@github.com:dgholmes/roverhub-shared.git shared
```
rover-jetson's `~/roverhub` was always a plain directory, so it was never
affected; its `scp`'d `shared/` was replaced with the clone on 2026-09-22.

Confirm it landed:

```bash
ls ~/roverhub/shared/schemas/   # should show commands.py, telemetry.py, etc.
```

<details>
<summary>Legacy <code>scp</code> method — only if you can't reach GitHub from the device</summary>

On Windows use `scp` (not `rsync`, which isn't installed by default) with an
**absolute** source path (a relative one hits a `realpath` bug in Windows'
OpenSSH `scp.exe`), the **`-O`** flag (forces the legacy SCP protocol; without
it the same `scp.exe` can fail with `path canonicalization failed` when the
remote directory doesn't exist yet), and the remote parent pre-created:

```powershell
ssh rover@<jetson-ip> "mkdir -p ~/roverhub"
scp -O -r "<absolute-path-to-root-repo>\shared" rover@<jetson-ip>:~/roverhub/shared
```

A device provisioned this way has an unmanaged `shared/` that `git pull` won't
update — which is precisely the drift `check_edge_sync.sh`'s schema-hash check
exists to catch.
</details>

**rover-jetson is a clone too, since 2026-09-22.** It was first provisioned the
old way, with an `scp`'d `shared/`; that copy was replaced by a clone of
`roverhub-shared` and kept as `~/roverhub/shared.scp-backup-20260922`. Both
repos on it have SSH remotes and a GitHub key that works (checked 2026-11-19:
`ssh -T git@github.com` answers `Hi dgholmes!`). A new Jetson gets all of this
from guide 18. What follows is how rover-jetson was converted, kept for any
other device still in the old state.

**Give the device a GitHub SSH key first** — full background, both failure modes and the
deploy-key caveat: [`07-edge-ssh-and-sync.md`](07-edge-ssh-and-sync.md) §1.5.
Note that is a *different* key from the dev-machine→device one in §1 of that
guide. Without an authorised key, every repo being private, both the clone below
*and* `git pull` in `roverhub-edge` fail
with `fatal: could not read Username for 'https://github.com'` — which reads like
a network fault but is purely auth:

```bash
ssh rover@10.0.12.116 'ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519 <<< y; \
  cat ~/.ssh/id_ed25519.pub'
# add that key at github.com/settings/keys (or as a per-repo deploy key), then:
ssh rover@10.0.12.116 'ssh -T git@github.com'    # "Hi <user>!..." IS success
ssh rover@10.0.12.116 'cd ~/roverhub/roverhub-edge && \
  git remote set-url origin git@github.com:dgholmes/roverhub-edge.git'
```

Then convert `shared/` once and the drift goes away permanently:
```bash
ssh rover@10.0.12.116 "mv ~/roverhub/shared ~/roverhub/shared.bak && \
  git clone git@github.com:dgholmes/roverhub-shared.git ~/roverhub/shared"
# then restart the bridge; once verified, remove ~/roverhub/shared.bak
```
The venv needs no changes — its editable install points at the *path*
`~/roverhub/shared`, which the clone reoccupies. Requires an SSH key on the Jetson
registered with GitHub (see `08-raspberry-pi-deployment.md` §8), since the repo is
private.

## 7. Install dependencies on the Jetson

```bash
cd ~/roverhub/roverhub-edge/robot_bridge
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install -e ../vendor/dobot_quad_sdk/high_level/python   # gRPC client
pip install -e ~/roverhub/shared                            # wire-contract schemas
```

**Absolute path for the schemas, deliberately.** Both forms resolve identically in
the standard layout, but the absolute one states where the schemas are rather than
depending on the two clones' relative positions. A device assembled across different
revisions of these guides gets a path that doesn't exist, and pip reports that as
`ERROR: ../../shared is not a valid editable requirement` — which reads like a bad
argument rather than a missing directory. Substitute if your schemas are elsewhere,
and don't relocate directories after installing: a venv's editable-install finder
records absolute paths, so moving either one silently breaks the import.

Confirm Python version matches what the vendored DDS wheel needs (only
relevant once you get to §9, but worth checking now):

```bash
python3 --version   # expect 3.10.x -- the vendored dds_middleware_python wheel is cp310-specific
```

## 8. Phase 1: gRPC-only smoke test (no DDS yet)

Testing gRPC first, with DDS deliberately off, isolates the two SDK layers
— exactly the separation `docs/08-low-level-sdk.md` §2's "master switch"
(`LOW_LEVEL_DDS_ENABLED`) was designed for. If something's wrong at this
stage, it's in the gRPC/state-machine/MQTT path, not DDS.

Create `~/roverhub/roverhub-edge/robot_bridge/.env`:

```bash
ROBOT_IP=192.168.5.2:50051   # wired -- the SDK's own default, confirmed working 2026-08-04.
                             # Use the robot's WiFi IP instead only as a fallback (see §1).
CLOUD_MQTT_URL=mqtt://<your-mosquitto-broker-host>:1883
BRIDGE_ID=bridge-jetson-01
SITE_ID=site-dev
ROBOT_ID=rover-jetson
# There is no interface setting here: DDS interface selection comes only from
# CYCLONEDDS_URI (see §9).

# gRPC has no battery field, so with DDS off (below) the battery is UNKNOWN,
# and without this override everything except the always-allowed tier
# (E-Stop, release, sit/safe stop, lights, speech, snapshot) is refused
# REJECTED_BATTERY_UNKNOWN. Once DDS is on and real battery values arrive,
# drop this override (see "The battery gate: three tiers" below):
SAFETY_MIN_BATTERY_PCT=0

# Keep DDS off for this first pass:
LOW_LEVEL_DDS_ENABLED=false
```

### The battery gate: three tiers

`SAFETY_MIN_BATTERY_PCT` (default 15) and `SAFETY_DRIVE_FLOOR_BATTERY_PCT`
(default 5) together decide which commands the bridge accepts on a low or
unknown battery. The gate holds back **new work**. It never stops an operator
making the robot safe (operator ruling 2026-10-30). Before that ruling,
everything except E-Stop and silencing was refused under the threshold, so a
robot that dipped below 15% in the field could not be taken over, sat down or
driven home.

| Tier | Commands | Refused when |
|---|---|---|
| 1. Make safe / moves nothing | `ESTOP`, `RESET_ESTOP`, `STOP_MISSION`, `STOP_SPEAK`, `SET_SPEAK_VOLUME`, `RELEASE_CONTROL`, `LED_SIGNAL`, `SNAPSHOT`, `SPEAK`, `SET_STATE` to sit (`stand_down`) or safe stop (`ready`), `SET_STATE` re-sending the gesture the robot is performing (how a held gesture is stopped) | never, at any reading, unknown included |
| 2. Drive home | `TAKE_CONTROL`, `DRIVE`, `SET_GAIT`, `SET_SPEED_RATIO`, `SET_OBSTACLE_AVOIDANCE`, `SET_STATE` to stand or a velocity gait | below the floor → `REJECTED_BATTERY_CRITICAL`; no reading → `REJECTED_BATTERY_UNKNOWN` |
| 3. New work | `START_MISSION`, `LINE_WALK`, `ROTATE`, `CIRCLE`, `VELOCITY_SEQUENCE`, `CHANGE_MODE`, balance/pose, every other `SET_STATE` target (gestures, choreography) | below the threshold → `REJECTED_LOW_BATTERY`; no reading → `REJECTED_BATTERY_UNKNOWN` |

All of these still pass through every other interlock: the E-Stop latch, control
ownership and the `passive` locks. `passive` is never a battery-exempt target.

`RELEASE_CONTROL` never stands a low robot up. If the robot is lying down
(`ready`, `stand_down`) or in `passive`, the release does not change its
state. If it is standing and the battery is below the floor or unknown, it is
put in `ready` instead of the usual stand. This applies to the console's 60 s
auto-release too.

A mission that is **running** when the reading falls below the threshold ends
itself `aborted / lowBattery`. If the reading goes missing, it ends
`aborted / batteryUnknown`. Either way it cuts its motion, lies the robot down
in `ready` (never `passive`, and not at all while the E-Stop is latched), and
releases control. `TAKE_CONTROL` is refused with `REJECTED_ROBOT_LYING_DOWN`
until the lie-down has finished. A **paused** mission also ends, but the bridge
does not move the robot, because the operator holding control is driving it.

`SAFETY_MIN_BATTERY_PCT=0` still turns all battery gating off, the floor
included: no tier is refused and no run ends for battery. That is the right
setting for a host with no battery reading (DDS off). `SAFETY_DRIVE_FLOOR_BATTERY_PCT=0`
turns off only the floor, so tier 2 is then never refused for battery.

If you don't have a cloud MQTT broker reachable yet, run a local Mosquitto
on the Jetson itself (or on your dev laptop, reachable over the shared
WiFi from §1) just to have somewhere for the bridge to connect — the point
of this phase is verifying the gRPC/state-machine path, not the full cloud
round-trip.

Run it:

```bash
python main.py
```

**What to check:**
- No import errors (a clean run here means `dds_middleware_python` was
  correctly *not* imported, since `low_level_enabled` is off).
- Log line: `robot_bridge started: robot_type=... bridge_id=...`
- Heartbeats and telemetry flowing — subscribe from another terminal (or
  your dev laptop, same WiFi) with `mosquitto_sub`:
  ```bash
  mosquitto_sub -h <broker-host> -t 'roverhub/site-dev/rover-jetson/#' -v
  ```
  You should see `heartbeat`, `telemetry`, and `state` messages appear.
- Sanity-check a real gRPC command reaches the robot: publish a simple
  command to the `commands` topic (e.g. a `STAND` or `SET_SPEED_RATIO`),
  and confirm the ack lifecycle in `.../ack` progresses through
  `RECEIVED → VALIDATED → ... → COMPLETED` (see `docs/04-edge-bridge.md` §8
  for the full stage list) and that the robot actually responds.

If you'd rather sanity-check the raw gRPC connection *before* wiring
`command_sender.py`/MQTT into the loop at all, `sdk_playground`'s
`feature_tester.py --address <robot-wifi-ip>:50051` (run from the Jetson,
or any host on the same WiFi as the robot) talks to the robot directly —
useful for isolating "is this a robot/SDK problem" from "is this a bridge
problem."

## 9. Phase 2: enable low-level DDS (video + IMU/motor/battery)

Only move to this once Phase 1 is clean. This sequence is the one that
actually got a Jetson from a clean clone to a real IMU-subscription test
(`docs/knowledge/shell-environment-cheatsheet.md` has the `source`/`export`
background if any of the "why" below is unfamiliar), tripping over three
real gaps the first time through — all folded in here so a repeat run
doesn't repeat them.

**Install the DDS middleware:**

```bash
cd ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/dist
sudo dpkg -i dds-middleware-with-thirdparty_*_arm64.deb
export CYCLONEDDS_HOME="/usr/local/"
```

The glob picks up whatever version the SDK pin ships: **0.25.11** since the
v1.3.0 bump, which is what rover-jetson has (2026-11-19). It was 0.23.3 before.
The `.deb` and the wheel below must be the same version.

**Also install the native libraries the compiled `dds_middleware_python`
wheel links against at runtime.** Neither the `.deb` nor `pip` pulls these
in, and skipping this step doesn't fail at install time — it fails the
first time you `import dds_middleware_python`, with a confusing
`ImportError: libyaml-cpp.so.0.7: cannot open shared object file`:

```bash
sudo apt update
sudo apt install -y libboost-dev libopencv-dev libyaml-cpp-dev
```
(Exactly the package group the vendored SDK's own `Dockerfile` installs —
see `vendor/dobot_quad_sdk/Dockerfile`. `libyaml-cpp-dev` is the one
confirmed necessary by actually hitting the ImportError; the other two are
included since the Dockerfile always installs all three together.)

**Configure the DDS network interface.** Skip the vendored README's
`$(pwd)`-relative `cyclonedds.xml` instructions — they're fragile in
practice: the resulting `CYCLONEDDS_URI` only resolves if you happen to run
that `export` from the one directory containing a real `cyclonedds.xml`,
and nothing creates one there by default. Getting this wrong doesn't error
immediately; it surfaces later as
`can't open configuration file file://.../cyclonedds.xml` the next time you
run any DDS example, from whatever directory you happen to be in.

Use our wrapper script, which needs the wired link to the robot (§4) up first:

```bash
source ~/roverhub/roverhub-edge/scripts/setup_dds_env.sh
```

Expect:
```
DDS interface : enP8p1s0 (routed to 192.168.5.2)
DDS config    : /home/rover/.config/roverhub/cyclonedds.xml (domain 0)
CYCLONEDDS_URI : file:///home/rover/.config/roverhub/cyclonedds.xml
CYCLONEDDS_HOME: /usr/local/
```

Must be `source`d, not run as `./setup_dds_env.sh` — run as a plain script it
starts a child process, and that child's `export` disappears with it the
instant it exits, leaving your actual shell with nothing set. (The script
detects this and tells you, rather than appearing to succeed.)

**Why this instead of the vendored `setup_cyclonedds_env.sh`?** The vendored
script does the same route-based interface detection, but it writes to `/tmp`
(wiped on every reboot), never sets `CYCLONEDDS_HOME` at all, and doesn't
notice when `ip route get` falls back to the *default route*. That last one is
the dangerous case: with the wired cable unplugged, the route to
`192.168.5.2` resolves via the gateway on WiFi, so the vendored script
cheerfully binds DDS to `wlP1p1s0`. WiFi can't carry DDS, so discovery never
reaches the robot and every subscriber then runs cleanly and receives
**nothing at all** — no error, no warning. Our wrapper refuses to generate a
config in that situation. `vendor/` is read-only, so this is fixed in a
wrapper rather than in place.

**The interface name is never hardcoded** — it's detected by route to the
robot. That matters beyond the Jetson: a Raspberry Pi test host will use
`eth0` or `end0` rather than the Jetson's `enP8p1s0`, and any doc, `.env`, or
XML that names a specific interface will silently bind DDS to the wrong NIC
(same silent-no-data failure as above). If you need the detected name for
something else, the script exports `DDS_INTERFACE`.

### Making it persist

Plain `source` per session is fine while testing, but a fresh SSH session or
terminal tab starts with neither variable set. If a DDS command that worked a
minute ago can't find its config, check this before anything else:

```bash
echo $CYCLONEDDS_URI    # empty? re-source the script IN THIS SHELL
```

**Interactive shells — optional.** Only for running DDS tools by hand. The
bridge doesn't need it (see *Production* below), and **rover-jetson has no
such line** (2026-11-19); it sources the script by hand when needed. If you
want it, add to `~/.bashrc`:

```bash
source ~/roverhub/roverhub-edge/scripts/setup_dds_env.sh >/dev/null 2>&1 || true
```

The `|| true` matters: the script errors (deliberately, not silently) when it
can't route to the robot, which happens on every new shell opened before the
cable is connected. Without it, that noise lands in every login.

**Production — the systemd unit handles this for you.** Do not hand-write a
unit. The repo ships one at `roverhub-edge/deploy/roverhub-bridge.service`,
and it starts the bridge via `scripts/start_bridge.sh` — the same launcher a
manual start uses, so there is exactly one definition of how the bridge comes
up rather than a unit file and a hand-typed command that drift apart.

That launcher exports `CYCLONEDDS_URI` and `CYCLONEDDS_HOME` itself, from
`~/.config/roverhub/cyclonedds.xml`, so the unit needs no `Environment=` or
`ExecStartPre=` lines for DDS. It exports them **only if that file exists** —
a device that has never run `setup_dds_env.sh` is left with the variables
unset, which is deliberate: pointing `CYCLONEDDS_URI` at a missing file is
worse than leaving it alone, because CycloneDDS then falls back to its own
default instead of erroring on a bad path.

Install it with the script, which stages the unit over SSH and enables it:

```bash
roverhub-edge/scripts/install_service.sh                        # Jetson (default host)
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/install_service.sh   # Raspberry Pi
```

**Where sudo needs a password, the script cannot finish** — it has no terminal
to type into, so it stages the unit at `/tmp/` and stops with exit 2. This is
the Jetson's situation. Run these on the device by hand:

```bash
ssh rover@10.0.12.116
sudo install -m 644 /tmp/roverhub-bridge.service /etc/systemd/system/roverhub-bridge.service
sudo systemctl daemon-reload && sudo systemctl enable --now roverhub-bridge.service
```

Then check it:

```bash
systemctl status roverhub-bridge.service --no-pager
journalctl -u roverhub-bridge.service -n 20 --no-pager
```

`/tmp` does not survive a reboot, so if the device power-cycles between the
staging and the install, re-run `install_service.sh` to stage it again.

**Expect a crash-loop if the robot is not connected, and do not read it as a
failed install.** `RobotClient.__init__` calls `get_state()`, so the bridge
exits immediately when the robot is unreachable; the unit sets
`Restart=always` with `StartLimitIntervalSec=0`, so systemd retries every 5s
forever instead of giving up after a handful of attempts. That is what makes
the bridge self-heal the moment the robot is cabled and powered — at the cost
of a noisy journal until then.

Two properties of the shipped unit worth knowing before you change it:

- **`KillSignal=SIGINT` is load-bearing.** The SDK's `enable_safety_ready()`
  installs a SIGINT handler that lies the robot down before exiting.
  systemd's default `SIGTERM` bypasses it entirely — so a plain
  `systemctl stop`, or a reboot, would kill the bridge with the robot left
  standing and its motors energised. `TimeoutStopSec=30` gives that lie-down
  time to finish before `SIGKILL`.
- **`Restart=always` restarts a *dead* process only.** It cannot fix a bridge
  that stays up while a connection silently rots; there is still no
  reconnect/backoff logic inside `robot_bridge/` (§14).

**Install the DDS Python bindings** — target this host's exact
architecture, not a bare glob. `dist/` ships wheels for **both** `aarch64`
(Jetson) and `x86_64` (a Linux dev box); `dds_middleware_python-*.whl`
matches both files at once, and `pip install` aborts entirely once it
reaches the one that doesn't match your platform — even if the matching
one would have installed fine:

```bash
cd ~/roverhub/roverhub-edge/robot_bridge
source .venv/bin/activate
pip install ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/dist/dds_middleware_python-*-linux_$(uname -m).whl
```
(`linux_$(uname -m)` expands to `linux_aarch64` on a Jetson or
`linux_x86_64` on an x86 dev box — exactly one match either way.)

Confirm the import actually works before moving on — this catches both the
missing-native-library issue and any wheel/arch mismatch in one step:
```bash
python3 -c "import dds_middleware_python; print('ok')"
```

**Skip `pip install cyclonedds` unless you specifically want the
`cyclonedds ps` CLI tool.** None of the real example scripts (`e1`–`e9`) or
`robot_bridge/` import that package — only `dds_middleware_python`, already
installed above. On a Jetson there's no prebuilt wheel for it, so pip tries
to build it from source and fails with `Could not locate cyclonedds. Try
to set CYCLONEDDS_HOME or CMAKE_PREFIX_PATH`. If you want the CLI anyway:
```bash
export CMAKE_PREFIX_PATH="/usr/local:$CMAKE_PREFIX_PATH"
pip install cyclonedds
```

**Sanity-test with a real vendored example before touching `robot_bridge/`**
— isolates "does DDS reach the robot at all" from "does `robot_bridge/`'s
own wiring work":
```bash
cd ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/low_level/python
python3 e4_imu_state_sub.py
```
Pure read-only IMU subscription — zero risk to the robot. **Let it run at
least 15-30 seconds before Ctrl+C.** DDS discovery isn't instant; killing it
immediately produces no error *and* no data, which is genuinely ambiguous
(still discovering vs. actually blocked) rather than a clear pass/fail. A
real pass looks like this, repeating every ~500ms:
```
Received LowerState #12
IMU State:
  Quaternion: [...]
  Gyroscope (rad/s): [...]
  ...
```
Only flip `LOW_LEVEL_DDS_ENABLED` on in `robot_bridge/.env` once this
actually prints real IMU data — confirming DDS reception here first means
a later `robot_bridge/` failure can only be `robot_bridge/`'s own wiring,
not the network/DDS layer underneath it.

Flip the switch in `.env`:

```bash
LOW_LEVEL_DDS_ENABLED=true
LOWER_STATE_PUBLISH_HZ=5.0
VIDEO_STREAM_HOST=0.0.0.0
VIDEO_STREAM_PORT=8090
```

Run again:

```bash
python main.py
```

**What to check:**
- Log line: `low-level DDS features started: video on
  http://0.0.0.0:8090/video/{front,back}, lower_state telemetry at 5.0Hz`.
  If you instead see `low_level_enabled is off`, the env var isn't being
  read as `true` — check for typos, and that nothing else in the shell
  environment is overriding it (real env vars win over `.env`).
- Video relay reachable directly (from the Jetson itself, or your dev
  laptop over the shared WiFi from §1):
  ```bash
  curl -sI http://<jetson-wlan0-ip>:8090/video/front   # expect HTTP 200, multipart/x-mixed-replace
  ```
  Or just open `http://<jetson-wlan0-ip>:8090/video/front` in a browser —
  it should render as live video, no `<video>`/WebRTC plumbing needed.
- `lower_state` telemetry flowing:
  ```bash
  mosquitto_sub -h <broker-host> -t 'roverhub/site-dev/rover-jetson/lower_state' -v
  ```
- `dds_connected` in the heartbeat payload flips to `true` once the first
  real `rt/lower/state` message arrives.

## 10. Point the frontend at it (optional, end-to-end check)

On the frontend's `.env` (wherever the browser you're testing from runs):

```bash
VITE_EDGE_VIDEO_BASE_URL=http://<jetson-wlan0-ip>:8090
VITE_USE_REAL_BACKEND=true
```

A bridge on schema `0.0.34` or later reports its own video address in its
registration, so the console needs no address here; `VITE_EDGE_VIDEO_BASE_URL`
is now only a fallback for a device that reports nothing (a per-robot
`VITE_EDGE_VIDEO_BASE_URLS` entry is an override that wins over the report).
See guide 19.

Restart the frontend dev server after editing `.env` — Vite reads `.env`
once at startup and does not hot-reload it.

## 11. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `python3 -m venv` fails with `ensurepip is not available` | Missing `python3.10-venv` system package — see §5's fix. |
| `nmcli`/network setup issues | See §4 / `01-jetson-wired-network-setup.md`'s own troubleshooting table. |
| `ModuleNotFoundError: dds_middleware_python` at startup even with `LOW_LEVEL_DDS_ENABLED=false` | Shouldn't happen — the import is lazy behind the switch (`docs/08-low-level-sdk.md` §2). If it does, something upstream is importing it unconditionally; treat as a real bug, not a config issue. |
| `cyclonedds ps` hangs or errors | Wrong interface in the generated config, or `CYCLONEDDS_URI`/`CYCLONEDDS_HOME` not exported in the current shell. `echo $CYCLONEDDS_URI` first; if empty, re-`source` the script from §9 **in this shell**. |
| A DDS subscriber runs cleanly, prints nothing, and exits only on Ctrl-C | Zero messages arrived — the reader never matched a writer. In order of likelihood: (1) `CYCLONEDDS_URI` unset in this shell; (2) DDS bound to the wrong NIC — re-run the §9 script and check the interface it reports; (3) a firewall on the robot's wired interface dropping inbound traffic, which is what blocked this until 2026-08-04 — see `docs/audit/2026-07-31-real-hardware-network-blocker-report.md` for how to confirm that specific case rather than guessing. |
| DDS wheel fails to install (`ERROR: ... not a supported wheel on this platform`) | Python version mismatch — the wheel is `cp310`-specific. Confirm `python3 --version` is exactly 3.10.x (§7). |
| `low_level_enabled is off` even after setting `LOW_LEVEL_DDS_ENABLED=true` in `.env` | Must be the literal string `true` (case-insensitive) — `config.py` checks `.lower() == "true"`. Also check no real shell env var of the same name is set, since real env vars take precedence over `.env`. |
| The connection to the Jetson keeps dropping and coming back: SSH times out, the console goes stale, the robot lies down on its own, and the bridge logs `MQTT connection lost (rc=16)` then `CLOUD LOST` | WiFi power saving still on in the Realtek driver, even when `iw` says it is off. Check `cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt` — anything but `0` means §4 step 4 was skipped. The tell-tale is that NetworkManager logs **no** disconnect during a drop: the link stays associated and traffic simply stops. See `docs/audit/2026-11-18-jetson-wifi-stalls.md`. |
| Can reach the Jetson over WiFi but `ping 192.168.5.2` fails | The wired interface isn't actually wired to the robot, has the wrong static IP/subnet, or the robot itself isn't powered/booted. See §4 / `01-jetson-wired-network-setup.md`. |
| gRPC connection to `192.168.5.2:50051` times out/resets (`Failed to connect to remote host`), even though `ping 192.168.5.2` works fine | **Not expected** — despite an earlier (now-corrected) note in this guide, this has been root-caused to a robot-side firewall on the specific unit affected, not a general SDK/wired limitation. Work through `02-vendor-high-level-examples-testing-guide.md` §4 (nmap filtered-vs-closed, cross-host verification, UDP fingerprint test) before falling back to the robot's WiFi address as a workaround — see §1. |
| Moves, missions and take-control fail `REJECTED_BATTERY_UNKNOWN`, while E-Stop, sit and lights still work | No battery reading: gRPC has no battery field, and battery comes only from DDS BMS. Either DDS is off or `lower_state` is silent (see guide 09 §3.1). Set `SAFETY_MIN_BATTERY_PCT=0` in `.env` while DDS is off. |
| Missions and walks fail `REJECTED_LOW_BATTERY`, but take-control and driving still work | Working as designed: the battery is below `SAFETY_MIN_BATTERY_PCT`, which holds back new work only. Drive the robot home. Under `SAFETY_DRIVE_FLOOR_BATTERY_PCT` driving is refused too (`REJECTED_BATTERY_CRITICAL`); sit or safe-stop it instead. See "The battery gate: three tiers". |
| Frontend shows the static camera placeholder instead of real video | `VITE_EDGE_VIDEO_BASE_URL` unset/wrong and the bridge reporting no address of its own (schema older than 0.0.34), a stale per-robot `VITE_EDGE_VIDEO_BASE_URLS` entry overriding the reported one (guide 19), dev server not restarted after `.env` edit, or DDS not actually connected yet (`dds_connected` still `false` in telemetry). |

## 12. If something needs a hard stop

- **E-stop** (recoverable): send an `ESTOP` command through the normal
  command path, or use the operator UI. Robot goes to `passive`; clearing
  requires an explicit Operator+ confirmation (`docs/04-edge-bridge.md` §5).
- **`kill_robot`** (not recoverable the same way — a controller-process
  kill, not a state toggle): needed before any E3 (LED)/E9 (raw motor)
  low-level example, and useful as a hard stop if the bridge itself is
  behaving unexpectedly during this first real-hardware pass:
  ```bash
  cd roverhub-edge/vendor/dobot_quad_sdk/high_level/python/examples
  python3 kill_robot.py 192.168.5.2:50051
  ```
  This is **not** the same as E-stop — there's no automatic recovery path;
  the robot's own controller process needs restarting afterward to resume
  normal operation.

## 13. Updating the code on this device later

Don't drive `git`/`scp` by hand — the checklist has four steps that each fail
silently when skipped. From your dev machine:

```bash
roverhub-edge/scripts/check_edge_sync.sh            # does the device match me?
DRY_RUN=1 roverhub-edge/scripts/update_edge.sh      # rehearse the deploy
roverhub-edge/scripts/update_edge.sh                # deploy (Jetson is the default host)
```

`update_edge.sh` pushes nothing for you — it *refuses to start* if local commits
aren't pushed, because the device pulls from GitHub, not from your disk. It then
pulls both repos, updates the SDK submodule, clears stale `__pycache__`, runs the
bridge suite **on the Jetson**, and re-runs `check_edge_sync.sh`. Per-guard
rationale: guide 07 §2.4.

It **never restarts the bridge** — that drops control of a physical robot. It
prints the restart commands instead, including `source scripts/setup_dds_env.sh`:
`CYCLONEDDS_URI` is not read from `.env`, and a bridge started without it runs
cleanly while receiving no DDS data at all.

It needs the device to have a GitHub SSH key (§6), or `git pull` fails on auth.
rover-jetson has one, and its `shared/` is a clone, so `update_edge.sh` pulls
both repos. A device that still has an `scp`'d `shared/` gets `*.py` +
`schemas/*.py` copied instead; the script says so and suggests converting to a
clone (§6).

---

## 14. Known gaps to expect

Per `docs/08-low-level-sdk.md` §7: everything above has only ever been
tested against fakes before this run. Expect to find and fix at least one
real-hardware surprise (DDS message timing, a threading assumption in a
callback, etc.) — that's the expected outcome of a first real run, not a
sign something above is wrong. Report back whatever you find so this guide
and `docs/08-low-level-sdk.md` §7 can be updated with the ground truth.
