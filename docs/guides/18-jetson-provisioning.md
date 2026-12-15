# 18 — Provision a new Jetson: from the box to a running edge device

**Goal:** bring a new Jetson Orin Nano Super dev kit to the state of the working
`rover-jetson` (`rover@10.0.12.116`): the same JetPack and firmware, the same
packages, the same builds, the same services. This guide covers the flash and
the first boot. One script does everything after that, and you can run it again
at any point.

**Where things run:**

| Step | Where |
|---|---|
| Flash (§3) | The Windows dev machine: SDK Manager, with its own WSL distro |
| First boot (§4) | The Jetson, with a monitor and keyboard, or nothing at all if you pre-configure |
| Everything else (§5–§10) | **Git Bash** on the dev machine, from the root of the repo. The scripts SSH to the Jetson |

Before this guide existed, the setup was spread over guides 01, 06, 07 and
10–17. Those guides still explain *why* each step exists. This one is the order
to do them in, on a new device.

---

## 0. Parts for one backpack

What one more backpack needs, matched to rover-jetson. When you build several,
buy **the same model of each part for every unit**: one set of instructions,
and one disk layout, then fits them all.

| Part | What to buy | Why |
|---|---|---|
| Computer | Jetson **Orin Nano Super** developer kit, 8 GB | What rover-jetson is; JetPack 6.2.2 (§3) |
| Drive | **NVMe SSD, M.2 2280, M key, 500 GB, low power** (below) | The only drive: system, ROS, maps, survey recordings |
| Lidar | Livox **Mid-360S**, with its splitter cable | Guide 11 |
| Lidar network port | **USB 3 Gigabit Ethernet adapter**, Realtek RTL8153 (rover-jetson's is `enx00e04c…`, a Realtek) | The kit's one RJ45 is the robot link; the lidar needs its own port (`docs/10-backpack-power-and-networking.md` §1) |
| Robot cable | Short Ethernet cable, Jetson RJ45 to the robot's maintenance port | gRPC and DDS on one wire (guide 01) |
| Power | From the robot's **24 V XT30 (< 50 W)**: a **19 V, ≥ 2.5 A** buck for the Jetson (5.5 × 2.5 mm barrel, centre positive), a **12 V, ≥ 2 A** buck for the lidar | `docs/10-backpack-power-and-networking.md` §2.4. Each branch fused |
| Mount | The lidar mount for this backpack | Calibrate it per robot (guide 16) |

**The drive: low power first, then size.** The backpack runs off the robot's
supply, and rover-jetson's unexplained restarts are power cuts on that supply
(`docs/research-notes/_inbox/2026-11-20-jetson-abrupt-restarts-are-power-cuts.md`).
Big file copies have set them off. So choose a drive that draws little:

- **PCIe Gen3, or an efficient Gen4.** The slot is PCIe Gen3 ×4 (about
  3.5 GB/s), so a faster drive gains nothing there and draws more. Skip
  high-end Gen4 and Gen5 drives (7–9 W peaks).
- **Check the datasheet's active power**: aim for about 3–4 W at most under
  writes, and well under 1 W at idle.
- **Good fits:** SK hynix Gold P31 (known for its low draw: about 2.3 W
  average during a large copy, 0.35 W idle), Samsung 980 (not the 980 PRO),
  WD Blue SN580.
- **Size:** 500 GB. rover-jetson runs on 256 GB with about 200 GB free; survey
  recordings are kept within 30 GB (newest 5 surveys), and one survey with the
  cameras recorded was 22 GB. 1 TB only if you record cameras on most walks.

The kit has a second M.2 Key-M slot (PCIe Gen3 ×2), probably free. A second
drive for recordings is possible, but nothing uses one yet.

---

## 1. What you end with, and what needs a person

At the end, the new Jetson runs four services: `roverhub-bridge`, `roverhub-nav`,
`roverhub-go2rtc` and `roverhub-perception`. They come back after a power loss.
The device has ROS 2 Humble, Livox-SDK2, `livox_ros_driver2`, FAST-LIO2 and
`nav_ws`, built at the same commits as rover-jetson. The bridge venv holds the
pinned SDK wheel.

**The script cannot do these. A person has to:**

| # | Step | Why a person | Section |
|---|---|---|---|
| 1 | Flash JetPack 6.2.2 | Recovery-mode jumper, USB cable, SDK Manager clicks | §3 |
| 2 | Choose rover's password; give the device a hostname | Your choice; never stored anywhere | §3, §4 |
| 3 | Join the WiFi, and put this PC's SSH key on the device | Needs the WiFi password and rover's password, once | §4, §5 |
| 4 | Add the device's GitHub key at github.com/settings/keys | Your GitHub account | §5 |
| 5 | Type rover's sudo password when the script asks (twice) | sudo on the Jetson wants it, by design | §6 |
| 6 | Fill in `robot_bridge/.env`: `ROBOT_ID`, `BRIDGE_ID`, `CLOUD_MQTT_URL`, the device key `CLOUD_API_KEY` | Per robot; the key is a secret | §6 |
| 7 | Give the robot a map: Missions › Maps › **Use this map** (at another site: Org › Devices › **Move to site…** first) | It comes from a survey of the site | §7, §7.1 |
| 8 | Plug in the lidar, and give its IP if the sweep cannot find it | Hardware | §9 |
| 9 | Calibrate the lidar mount | Per robot, on the robot | §9 |
| 10 | Reboot when the script asks | The WiFi driver and power mode only apply at boot | §6 |

---

## 2. What rover-jetson actually runs (read 2026-11-19)

Read off the device with read-only commands: `/etc/nv_tegra_release`,
`dpkg-query`, `apt-mark showmanual`, `pip list`, `nmcli`, `nvpmodel -q`,
`efibootmgr`, and `git rev-parse` in each source checkout. The script pins all
of this. `provision_jetson_device.sh --check` piped to rover-jetson reports
**nothing to do** in all 13 steps, so the script and the device agree.

| Item | rover-jetson |
|---|---|
| JetPack / L4T | **JetPack 6.2.2 = L4T R36.5.0** (`GCID 43688277`, 2026-01-16), kernel `5.15.185-tegra` |
| How it was flashed | 2026-07-24, with SDK Manager on this Windows PC (WSL distro `Nvidia_SDKM_Ubuntu_22.04_JetPack_6.2.2`): QSPI, then NVMe, in one initrd flash |
| Drive | NVMe `TEAM TM8FP6256G` 256 GB; root `nvme0n1p1` is 233 GB |
| JetPack components | CUDA 12.6, cuDNN 9.3, TensorRT 10.3.0.30, VPI 3.2.4, NVIDIA OpenCV 4.8.0, container toolkit, Nsight. Installed one by one by SDK Manager. **The `nvidia-jetpack` meta-package is not installed** |
| Power mode | **`MAXN_SUPER`, `nvpmodel` mode 2** (since 14:38; 25W for a few hours before that, see below the table) |
| ROS 2 | Humble from `ros2-apt-source` 1.3.0: `desktop`, `navigation2`, `nav2-bringup`, `rmw-cyclonedds-cpp`, `rtabmap-ros`, `pcl-ros`, `foxglove-bridge`, `rosbag2-storage-mcap`, `camera-calibration`, `image-transport-plugins`, `tf2-tools`, `tf-transformations`; rosdep initialised |
| Dobot DDS middleware | `dds-middleware-with-thirdparty` **0.25.11** (owns `/dobot_algs/middleware`); bridge wheel `dds_middleware_python` 0.25.11; SDK submodule `v1.3.0` |
| Lidar software | Livox-SDK2 `c0796f0` (v1.3.1-3) in `/usr/local`; `livox_ros_driver2` `2144554` (1.2.6-2); FAST_LIO `a4743b0` (branch ROS2), ikd-Tree `e2e3f4e` |
| Bridge venv | `requirements.txt` + `dobot-quad-highlevel` 2.0.0 (editable, vendored) + `roverhub-shared` (editable) + `cyclonedds` 0.10.5 (for `/joy`) |
| Perception venv | `--system-site-packages`, `onnxruntime-gpu` 1.24.0 (Jetson AI Lab JP6/cu126), three ONNX models, TensorRT engines built |
| Services | `roverhub-bridge`, `-nav`, `-go2rtc`, `-perception`: all enabled and active |
| Network | `roverhub-robot-link` `enP8p1s0` 192.168.5.10/24; `roverhub-lidar-link` `enx00e04c680ac7` 192.168.1.5/24, `never-default`, IPv6 off; WiFi `wlP1p1s0` |
| WiFi | `/etc/modprobe.d/rtl8822ce.conf` = `deploy/rtl8822ce.conf`; NetworkManager powersave off |
| Kernel | `/etc/sysctl.d/60-roverhub-dds.conf`: `net.core.rmem_max = 16777216` |
| Firmware | `NewDeviceHierarchy` = 00; `BootOrder` starts with the NVMe (`0001`) |
| Code | `roverhub-edge` and `roverhub-shared` on `feat/after-first-walk` |

**Where the older guides disagreed with rover-jetson** (found 2026-11-19). The
newer information wins, and guides 03, 04, 06, 08, 09 and 11 were corrected the
same day:

| Guide said | rover-jetson has |
|---|---|
| Guides 03, 06, 08: `dds-middleware-with-thirdparty_0.23.3` | 0.25.11, the current SDK pin. The commands now take whatever the pin ships |
| Guide 11 header: `livox_ros_driver2` 1.2.8 | `2144554` (`git describe` 1.2.6-2 on master). It runs the Mid-360S |
| Guides 06 §6, 09: the Jetson's `shared/` is an `scp`'d copy, and it has no GitHub key | A real clone with a working key since 2026-09-22 |
| Guide 06 §9: add a `setup_dds_env.sh` line to `~/.bashrc` | No such line. `start_bridge.sh` exports the DDS variables itself; the line is optional |
| Guide 06 §8: `CLOUD_MQTT_URL ...:1883` | `:1884`, as the root `CLAUDE.md` says |

**Power mode: `MAXN_SUPER`.** This is what rover-jetson runs and what the
installer sets (`NVP_MODE_NAME` overrides it). On 2026-11-19 rover-jetson was
capped at 25W for a few hours, on suspicion of a slow boot. The slow boot was
the boot order (§8). At 25W the WiFi stalled under the full load (11 % ping
loss, 9 broker drops in 30 minutes); back on `MAXN_SUPER` it was clean. The
numbers are in guide 06 §5, with the caveat that `MAXN_SUPER` plus the lidar's
startup surge can exceed the robot's accessory power budget (root
`docs/10-backpack-power-and-networking.md` §2.3).

**Also on rover-jetson, and not copied on purpose:**

- **`IDLE_PASSIVE_TIMEOUT_S=0`** in its `.env`. This turns off the bridge's
  "lower the robot and switch its motors off after 300 s without a command".
  The new devices keep the 300 s default unless you decide otherwise. The line
  is in `deploy/bridge.env.jetson.example`, commented out.
- **Docker** (`docker-ce`, enabled) and the NVIDIA container toolkit. Nothing in
  RoverHub uses them. SDK Manager can install the container toolkit, and that
  is harmless.
- **The hostname `ubuntu`.** Give each new device its own (§4).
- Its maps, `~/.config/roverhub/lidar_mount.json`, its bags and surveys. All of
  these belong to its robot.

---

## 3. Flash JetPack 6.2.2 onto the NVMe, from Windows

**No Linux PC is needed.** SDK Manager for Windows flashes through its own WSL 2
distro, and `usbipd-win` hands the Jetson's USB connection to that distro. Both
are already installed on this PC: `NvSDKManager.exe`, and the WSL distro
`Nvidia_SDKM_Ubuntu_22.04_JetPack_6.2.2`. That distro holds the JetPack 6.2.2
download that flashed rover-jetson, so nothing needs downloading again.

**Stay on JetPack 6.2.2 (L4T R36.5.0).** Do not use 7.x. The vendored SDK
needs Ubuntu 22.04 and Python 3.10, which is what 6.x ships.

1. **Fit the NVMe drive** (§0) in the M.2 Key-M ×4 slot under the module.
2. **Put the Jetson in Force Recovery mode.** With the power off, put a jumper
   across the **FC REC** and **GND** pins of the button header. The pins are
   labelled on the carrier board, under the module's edge. Connect the dev
   kit's **USB-C** port to the PC, then plug in the power. Nothing appears on a
   monitor in recovery mode; that is normal.
3. **Start SDK Manager** and sign in with the NVIDIA developer account.
   - **Step 01:** Product *Jetson*. Target hardware *Jetson Orin Nano 8GB
     developer kit version* (SDK Manager detects the board in recovery mode).
     SDK version **JetPack 6.2.2**. Untick *Host components*.
   - **Step 02:** tick *Jetson Linux*, *Jetson Runtime Components* **and**
     *Jetson SDK Components*. That last one brings CUDA, cuDNN, TensorRT,
     OpenCV 4.8 and VPI, as on rover-jetson (§2). Accept the licences.
   - If Windows asks to attach the USB device to WSL (`usbipd`), allow it.
4. **The flash dialog:**
   - *Storage device*: **NVMe**.
   - *OEM configuration*: **Pre-config**, username **`rover`**, and a password
     you choose. Pre-config means the first boot needs no monitor. *Runtime*
     works too, but then the first boot asks for the user at a monitor and
     keyboard (§4).
   - Flash. SDK Manager writes the **QSPI firmware first, then the NVMe**, in
     one run. rover-jetson's log of that run is in the WSL distro under
     `~/nvidia/nvidia_sdk/JetPack_6.2.2_Linux_JETSON_ORIN_NANO_TARGETS/Linux_for_Tegra/initrdlog/`.
     It ends `Successfully flashed the QSPI.` and `Flash is successful`. A warning
     that the NVMe has unused space is normal: the root partition grows to fill
     the drive on the first boot.
5. **Take the jumper off.** The Jetson reboots into the new system.
   SDK Manager then installs the SDK components over the network. Give it the
   address it asks for: `192.168.55.1` over the same USB cable works. Wait until
   SDK Manager reports *Installation completed*.

**The firmware needs no separate update.** Dev kits ship with QSPI firmware
older than JetPack 6. The SD-card route in root `docs/08-low-level-sdk.md` §4.1
needs an extra firmware step for that reason. The flash above writes the R36.5
firmware into QSPI itself. Check it after the first boot:
`head -1 /etc/nv_tegra_release` must print `R36 (release), REVISION: 5.0`.
The installer checks this too.

<details>
<summary>The same flash from a command line (Linux host or the SDK Manager WSL distro). Not tried here.</summary>

This is NVIDIA's command for an Orin Nano Super dev kit with NVMe, from the
`Linux_for_Tegra` directory, with the board in recovery mode. It writes QSPI and
NVMe in one run, as SDK Manager does:

```bash
cd ~/nvidia/nvidia_sdk/JetPack_6.2.2_Linux_JETSON_ORIN_NANO_TARGETS/Linux_for_Tegra
sudo ./tools/kernel_flash/l4t_initrd_flash.sh --external-device nvme0n1p1 \
  -c tools/kernel_flash/flash_l4t_t234_nvme.xml \
  -p "-c bootloader/generic/cfg/flash_t234_qspi.xml" \
  --showlogs --network usb0 jetson-orin-nano-devkit-super internal
```

It installs only Jetson Linux. Afterwards the installer (§6) finds CUDA and
TensorRT missing and installs them with `apt install nvidia-jetpack`. That
gives the same component versions from NVIDIA's `r36.5` apt repository, plus
the meta-package rover-jetson does not have.
</details>

---

## 4. First boot

1. **If you chose Runtime** OEM configuration, work through Ubuntu's setup at
   the monitor: user `rover`, your password, timezone *Asia/Seoul*, English.
   With **Pre-config**, the device boots straight to a login.
2. **Give it a name of its own.** rover-jetson is still called `ubuntu`, and two
   devices with the same name are easy to mix up in logs and prompts:

   ```bash
   sudo hostnamectl set-hostname rover-jetson-02
   ```
3. **Join the WiFi** (at the device, or over the USB link:
   `ssh rover@192.168.55.1` from the PC):

   ```bash
   sudo nmcli dev wifi connect "<SSID>" password "<WiFi password>"
   ip -4 -br addr show wlP1p1s0          # the address for EDGE_HOST below
   ```

   Ask the router for a fixed lease on that address. Everything below names
   the device by IP, as with rover-jetson's `10.0.12.116`.

The WiFi will stall now and then until the installer turns off the driver's
power saving and the device reboots (§6). Expect the odd SSH hang until then;
re-running is safe.

### 4.1 Start each boot at the right time, and keep the logs

**Why (2026-12-10, rover-jetson).** The Jetson's clock chip has no battery,
so every boot starts at a date in the past. It stays there until the network
time server answers (systemd-timesyncd, usually within a minute of WiFi). The
log store (journald) is capped at 4 GB by default, and once full it deletes
the files it believes are oldest. A boot that started in the past looks oldest.
On 2026-12-10, the bridge's logs for the whole of 12-09 and that morning were
gone by the afternoon, while logs from 11-16 were still there. The power cuts
(see the root CLAUDE.md) also leave damaged `*.journal~` files behind.
`SYNC_CLOCK` and NTP fix the clock **after** the network is up. They cannot
fix the time a boot starts at.

Two fixes, both needing sudo:

1. **fake-hwclock** saves the time to a file and restores it early at boot,
   so a boot starts at roughly the last known time instead of in the past.
   Its own job saves every hour; a power cut can cost up to an hour, so it
   also saves every 5 minutes here. It only ever moves the clock forward.
2. **More room, and less lost in a power cut.** The disk has about 150 GB
   free. Allow the logs 10 GB, always keep 20 GB free, and write to disk
   every 30 s, not every 5 min.

Run on the device, in a real terminal (sudo asks for the password):

```bash
ssh -t rover@10.0.12.116

# 1. Start every boot at the last saved time
sudo apt-get install -y fake-hwclock
timedatectl | grep 'System clock synchronized'     # must say: yes
sudo fake-hwclock save force                       # save the correct time now
echo '*/5 * * * * root /sbin/fake-hwclock save' | sudo tee /etc/cron.d/fake-hwclock-often

# 2. Room for the logs, and a shorter write interval
sudo mkdir -p /etc/systemd/journald.conf.d
printf '[Journal]\nStorage=persistent\nSystemMaxUse=10G\nSystemKeepFree=20G\nSyncIntervalSec=30s\n' \
  | sudo tee /etc/systemd/journald.conf.d/roverhub.conf
sudo systemctl restart systemd-journald
```

Check:

```bash
cat /etc/fake-hwclock.data                    # today's date and time (UTC)
systemctl is-enabled fake-hwclock             # enabled
systemd-analyze cat-config systemd/journald.conf | grep -E 'SystemMaxUse|SyncInterval'
journalctl --disk-usage
```

After the next reboot, `journalctl --list-boots | tail -2` should show the new
boot starting at about the time the device was switched on, not on an old
date. Damaged `*.journal~` files from earlier power cuts can be left alone:
journald reads what it can of them and deletes them under the new limits.

---

## 5. Access: this PC to the Jetson, and the Jetson to GitHub

**This PC to the Jetson** (once; it asks rover's password once). In
PowerShell:

```powershell
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh rover@<new-ip> "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
ssh -o BatchMode=yes rover@<new-ip> hostname     # prints the name, no password
```

This is guide 07 §1.2.

**The Jetson to GitHub.** All the repos are private, and the device clones over
SSH with a key of its own (guide 07 §1.5). You don't need to make the key by
hand. The first run of the installer finds that GitHub doesn't know the device,
makes a key, prints it and stops:

```bash
EDGE_HOST=<new-ip> roverhub-edge/scripts/provision_jetson.sh
```

Add the printed key at **github.com/settings/keys** as an account-wide key.
One key then covers both `roverhub-edge` and `roverhub-shared`. A deploy key
would be per repository, so you would need two. Then run the same command again.

---

## 6. Run the installer

**Before the first run:** the device clones from GitHub, not from this PC.
Push `roverhub-edge` and `roverhub-shared`. The device gets the **branches
checked out here**, so check out the branches rover-jetson runs
(`feat/after-first-walk` on 2026-11-19). The script warns about unpushed
commits.

```bash
EDGE_HOST=<new-ip> roverhub-edge/scripts/provision_jetson.sh
```

Run it from Git Bash in the repo root. It works in eight phases and prints
what it does in each:

1. Checks the device: SSH, aarch64, L4T R36.5.
2. Checks GitHub access from the device (§5).
3. Clones `roverhub-edge` (with the SDK submodule) and `roverhub-shared` into
   `~/roverhub/`.
4. Runs **`scripts/provision_jetson_device.sh` on the device**, over `ssh -t`.
   It asks for **rover's sudo password once** and keeps sudo alive while it
   works. It runs 13 steps:

   | Step | Does | From |
   |---|---|---|
   | 1 | Checks the device, user `rover`, repo at `/home/rover/roverhub/roverhub-edge` | the units hardcode it |
   | 2 | Power mode `MAXN_SUPER` (`nvpmodel -m 2` on JetPack 6.2.2; the id is read from `/etc/nvpmodel.conf`) | §2, guide 06 §5 |
   | 3 | WiFi power saving off, at both layers: `deploy/rtl8822ce.conf` into `/etc/modprobe.d`, and NetworkManager `powersave 2` | guide 06 §4.4 |
   | 4 | `nvidia-jetpack`, but only if SDK Manager's components are missing; then the apt packages rover-jetson has. **It stops if apt would remove anything**, which is how ROS can take JetPack's OpenCV | guide 10 §3.1 |
   | 5 | The ROS 2 apt source, Humble and its extras, rosdep | guide 10 |
   | 6 | GitHub, the SDK submodule, the `shared/` clone | guides 06, 07 |
   | 7 | The DDS middleware `.deb` at the SDK pin; `rmem_max` | guide 06 §9 |
   | 8 | `roverhub-robot-link` and `roverhub-lidar-link`; the CycloneDDS config (`setup_dds_env.sh --write-only`) | guides 01, 11 §3 |
   | 9 | Bridge venv: `requirements.txt`, the SDK, `shared/`, the pinned `dds_middleware_python` wheel, `install_joy_publisher.sh` | guide 06 §7, §9 |
   | 10 | Livox-SDK2, `livox_ros_driver2` (lidar IP set in `MID360s_config.json`), FAST-LIO2 built with `-j1` | guides 11, 12 |
   | 11 | `nav_ws` | guide 15 §2 |
   | 12 | `robot_bridge/.env` from `deploy/bridge.env.jetson.example`, only if the file is missing | §6 below |
   | 13 | Firmware: new boot devices go to the bottom, and the drive comes first | §8 |

   A fresh device takes roughly an hour, most of it apt and the builds. If the
   SSH session drops, run the command again. Every step skips what is already
   done. Build logs go to `~/.local/state/roverhub/provision/` on the device.
5. **Stops if `robot_bridge/.env` still has `CHANGE_ME` values** (below).
6. Runs the **existing installers**, with `EDGE_HOST` set to the new device:
   `install_go2rtc.sh`, `install_perception.sh`, `install_nav_service.sh` and
   `install_service.sh`. They do what they do for rover-jetson. Each stops at
   sudo and prints the commands it can't run. Those commands are run for you in
   the next phase, so you don't need to type them.
   - **Perception models:** `install_perception.sh` copies them from this PC's
     `perception/models/`. This PC has none (the folder is gitignored), so the
     script first copies them here from rover-jetson
     (`MODELS_FROM=rover@10.0.12.116`; read-only there). The TensorRT engines
     are then built on the new device: 7–9 minutes, about 4 GB, robot parked.
7. Installs and enables the prepared units from `deploy/` over one more
   `ssh -t` (sudo password again). It **asks before rebooting**. Lie the robot
   down first. The reboot applies the WiFi driver setting and the power mode.
8. Verifies the result: `update_edge.sh` (gRPC stubs, the bridge's tests run
   on the device, `check_edge_sync.sh`), `check_wifi_power.sh`,
   `install_nav_service.sh --verify`, and `preflight.sh` with this device as
   the Jetson (`EDGE_HOST_01`). If the device is still rebooting, it says so.
   Run it again once the device is back.

It ends with a list of what is **left for a person**. Exit codes: 0 = nothing
left, 2 = done with steps left for a person, 1 = failed.

**Report only, changing nothing:**

```bash
EDGE_HOST=<new-ip> DRY_RUN=1 roverhub-edge/scripts/provision_jetson.sh
ssh rover@<new-ip> '~/roverhub/roverhub-edge/scripts/provision_jetson_device.sh --check'
```

### Fill in `robot_bridge/.env`

Step 12 writes `.env` from `deploy/bridge.env.jetson.example`, with mode 600.
That template holds rover-jetson's settings (DDS on, `VIDEO_SOURCE=rtsp`,
`DRIVE_CHANNEL=joy`, `NAV_ENABLED=true`, battery gate 15 %) and `CHANGE_ME` for
everything per robot. An existing `.env` is never touched.

```bash
ssh -t rover@<new-ip> nano ~/roverhub/roverhub-edge/robot_bridge/.env
```

| Key | Value |
|---|---|
| `ROBOT_ID` | Unique per robot. The cloud and the broker know the robot by it |
| `BRIDGE_ID` | Unique per device (rover-jetson is `bridge-jetson-01`) |
| `CLOUD_MQTT_URL` | `mqtt://<dev machine LAN address>:1884`, as rover-jetson |
| `CLOUD_API_KEY` | This robot's device key, equal to its entry in the backend's `DEVICE_KEYS` (`robot_id:key`). Add that entry on the backend too. Empty only while sign-in is off |
| `SITE_ID` | The site the robot starts at. Org › Devices › **Move to site…** changes it later without editing this file (§7.1) |
| `NAV_MAP_ID`, `NAV_ZONES_FILE` | Leave empty: **Use this map** (§7) sets the map and overrides both. Until then the bridge refuses walks |

Then run `provision_jetson.sh` again. It stops at phase 5 until no `CHANGE_ME`
is left. The reason: perception copies `ROBOT_ID`, `SITE_ID`, the broker and
the key from this file when it is installed, and a bridge with the wrong
`ROBOT_ID` would talk to the cloud as another robot.

### Steady video on the device (works, but keep it off on an Orin Nano)

The robot has no gimbal, so its picture shakes with the gait. The console
already steadies it **in the browser**, per viewer, and that is the way to use
it for now. The bridge can also send a browser a copy steadied **on the
device**: go2rtc's `front_steady` and `back_steady` streams run
`video_stab/steady_stream.py`, which decodes the camera from go2rtc's loopback
restream, removes the shake (lookahead 4 frames = 267 ms, 0.6 Hz cutoff, 8 %
crop) and re-encodes it with x264.

**It is off by default, and stays off on rover-jetson and any other Orin
Nano.** It was tested on rover-jetson on 2026-11-23 and works, but costs too
much there. The Orin Nano has no hardware video encoder, so the re-encode is on
the CPU, and the Nav2 stack and perception already use most of the six cores.
Measured on rover-jetson (`VIDEO_STABILISE=front`, robot standing still, Nav2
and perception running):

| | Measured |
|---|---|
| Frame rate out | 15.9 fps (381 frames in 25 s), 1280×720 |
| Stabilise | 28.4–28.7 ms/frame, max 56 ms, plus ~5 ms to write; budget 66.7 ms |
| CPU while someone watches | ~1.1 cores: `steady_stream.py` 79 %, x264 17 %, decoder 14 % |
| Load average | ~6.5–7 on 6 cores while it ran |
| First steady frame in a browser | 4.6 s, against 0.23 s for the raw stream |
| go2rtc start-up of the process | 3.8–4.4 s |

That extra core is enough to break a walk. A mission (Pictlab, 17:49) ran on
rover-jetson while the stream was still switched on: the load reached 9.35, the
front lidar scan reached the bridge later than its 0.5 s limit, and the walk
stopped with `scan_stale: front`. The stream was turned off at 18:00. **Do not
turn it on while Nav2 runs on an Orin Nano.** It is there for a faster compute
module, or one with a hardware encoder. While off it costs nothing: go2rtc
starts the process only while someone watches a steady stream, and the bridge
sends a browser there only for a camera that `VIDEO_STABILISE` names.

For comparison, the browser's own Steady costs the Jetson nothing: it runs on
each viewer's computer, at ~8 ms/frame in Chrome on the dev PC.

To turn it on (needs `VIDEO_SOURCE=rtsp`; ignored otherwise, with a warning),
on a device that has the headroom:

```bash
# 1. Name the camera(s) in the bridge's .env: front, back, or front,back
ssh -t rover@<ip> nano ~/roverhub/roverhub-edge/robot_bridge/.env    # VIDEO_STABILISE=front
# 2. go2rtc loads the steady streams from deploy/go2rtc.yaml, which
#    update_edge.sh already put in place; restart it once to load them
ssh -t rover@<ip> 'sudo systemctl restart roverhub-go2rtc && sudo systemctl restart roverhub-bridge'
```

The bridge then sends that camera's WebRTC offers to `<camera>_steady`, unless
the browser asks for `POST /video/<camera>/webrtc?raw=1` (its viewer turned
Steady off, or is driving, where 267 ms of delay matters). Its registration
lists the camera in `stabilised_cameras` (schema 0.0.30), and the console then
does not smooth that camera a second time. If the steady stream fails to
start, the console falls back to the raw stream and smooths it in the browser.
To turn it off, empty `VIDEO_STABILISE` and restart the bridge; the log line
`(stabilised: none)` confirms it.

**Reading its cost.** Every 150 frames (10 s) the process logs a line such as
`steady_stream front: 150 frames, stabilise 28.4 ms/frame (max 51.4), write
5.1 ms, budget 66.7 ms; 0 clamped, 0 resets, 267 ms delay`. go2rtc passes an
exec child's stderr to its log only at debug, so `deploy/go2rtc.yaml` sets
`log: exec: debug`:

```bash
ssh rover@<ip> 'journalctl -u roverhub-go2rtc --since "10 min ago" | grep steady_stream'
ssh rover@<ip> 'top -b -n1 | grep -E "python3|ffmpeg"'      # the CPU it takes
```

A stabilise time near the 66.7 ms budget means the device cannot keep up: turn
it off. Frequent `clamped` means the gait outruns the 8 % crop.

**Verified on rover-jetson, 2026-11-23:** go2rtc replaces `{output}` with a
loopback RTSP URL on its own server, substitutes `${EDGE_PATH:...}` inside the
exec string, stops the process with SIGTERM (`kill with signal=15` in its log,
from `#killsignal=15#killtimeout=5`) when the last viewer leaves, and shows the
cost lines with `log: exec: debug`. The bridge's 10 s signalling timeout covers
the ~4 s start-up. `?raw=1` gives the raw stream and starts no stabiliser.

**Not verified:** how much shake it removes on hardware. The robot stood still
for the device test; the 74.6 % figure is from the same code run on a recorded
2026-11-18 rover-jetson walk on the dev PC. The `back` stream has not been
started on a device. If the steady stream does not start,
`journalctl -u roverhub-go2rtc` shows go2rtc's `[exec]` error, which includes
the first lines of the process's stderr.

---

## 7. A map for the nav service

`install_nav_service.sh` writes `~/.config/roverhub/nav.env` from
`deploy/nav.env.example`, which names **no map** (since 2026-11-20). Its
`nav_service.sh --dry-run` check accepts that ("no map yet … would run
nothing until one is chosen"), so the nav unit is installed on a new device
like any other. Until the robot has a map the unit stays `active` and waits;
Nav2 never starts without one.

Give the robot its map from the console: **Missions › Maps › the map › Robot
maps › Use this map** on this robot (the map must be at the robot's site, and
the robot standing idle). The bridge builds the map's files into
`~/maps/<map_id>/`, records the choice, restarts the nav unit on it and asks
for Set position (guide 15 "Change maps"). Nothing in `nav.env` or `.env` is
edited.

**rover-jetson differs here since 2026-12-11.** Its `nav.env` also has
`NAV_LOCALISER=cloud` and `NAV_CLOUD_PCD`, added by hand for the stairs tests
(guide 15, guide 23); `STAIRS_ENABLED=true` is in its `.env` for the same
tests. A new device starts on AMCL with stairs off. Copy those settings only
if this robot will climb stairs.

- **A new site:** survey it (guide 17), then **Use this map**.
- **By hand, the fallback** (no console, or a map not in the cloud): put the
  map in both places (guide 15 §3–§3.1), set `nav.env` and the bridge's
  `NAV_MAP_ID` / `NAV_ZONES_FILE` (guide 15 §4.1, §5), and restart both.
- **The same office as rover-jetson, for a first test, by hand:** copy its map. This is
  read-only on rover-jetson; `scp -3` copies through this PC:

  ```bash
  ssh rover@<new-ip> 'mkdir -p ~/maps'
  scp -3 -r rover@10.0.12.116:maps/office-survey2 rover@<new-ip>:maps/
  ```

  Then set `NAV_MAP_ID=map-office-survey2` and
  `NAV_ZONES_FILE=/home/rover/maps/office-survey2/zones.json` in `.env`. The
  robot must be placed on this map before a walk (guide 15 §6).

A run of `provision_jetson.sh` installs the nav unit either way and checks it
with `install_nav_service.sh --verify` (`active`, waiting for a map, counts).

### 7.1 Move the robot to another site

A map belongs to one site, so a robot going to work somewhere else moves
first, then gets that site's map. From the console (engineers, schema 0.0.29):
**Org › Devices › the robot's row › Move to site…**, pick the site, confirm.
The robot must be online and idle: not in E-Stop, not on a mission, not
walking, nobody holding control (release it first), no survey recording or
processing, no map being sent. The bridge must run under systemd: one started
by hand refuses the move, because it could not come back by itself.

What the bridge does:

1. writes `~/.local/state/roverhub/site.json` (`{"site_id": "<new site>"}`),
   which it reads at every start **over `SITE_ID` in `.env`**; `.env` is never
   edited, and deleting the file goes back to it;
2. removes the map choice `~/.local/state/roverhub/nav_map.json`, and then
   restarts the nav unit the way **Use this map** does, without sudo (a
   SIGINT to `roverhub-nav`'s main process; `Restart=always` brings it
   back), so Nav2 drops the old site's map. A nav unit that is not installed
   or not running is skipped, and the bridge's log says so; the move goes on.
   If the unit runs but the signal cannot be sent, Nav2 may still hold the
   old site's map, so the bridge writes a **hold**
   (`~/.local/state/roverhub/nav_map.hold`, next to the map choice) and the
   move still goes on: while the hold is there the bridge starts with **no
   map**, even at `.env`'s site, and refuses every walk and Set position.
   **Use this map** lifts it (its restart puts Nav2 and the bridge on the
   same map). By hand instead: `sudo systemctl restart roverhub-nav`, delete
   the hold file, restart the bridge;
3. acks `restarting`, says goodbye to the broker and exits. `Restart=always`
   starts it again about 10 s later, and every topic it writes is now under
   `roverhub/<new site>/<robot>/…`;
4. **perception follows by itself.** `roverhub-perception` reads the same
   `site.json` over its own `.env`'s `SITE_ID`, at start and every 5 s while it
   runs (`perception/site_choice.py`, `main.watch_site`). When the site
   changes it exits 0, and its own `Restart=always` starts it again under the
   new site about 10 s later. (Keep the unit at `Restart=always`: under
   `Restart=on-failure` that clean exit would leave perception stopped.
   `perception/tests/test_deploy.py` holds the unit to it.) Its `.env` is not edited and no sudo is needed.
   The bridge's exit does not restart it (they are separate units); this check
   is what does.

The robot then shows at the new site **with no map**: use **Use this map**
there (§7). At a site other than `.env`'s, `.env`'s `NAV_MAP_ID` /
`NAV_ZONES_FILE` are not used either (they name `.env`'s site's map); moved
back to `.env`'s site, they apply again unless a map has been chosen since.

Worth knowing:

- The bridge exits without SIGINT, so the robot is **not** laid down; it stays
  as it stood. A bridge started by hand (not under systemd) refuses the move
  (`REJECTED_SITE_MOVE_UNAVAILABLE`), because it could not come back by
  itself: run it as the `roverhub-bridge` service, or change `SITE_ID` in its
  `.env` and restart it by hand.
- From the moment the files start moving until the bridge is back, it refuses
  new work with `REJECTED_SITE_MOVING`: another move, **Use this map**, **Send
  to robot**, starting a survey or a mission, processing, keeping or deleting a
  recording, finding things that moved, a walk to a point, Set position,
  changing the lidar mount, and Take control -- also when it was sent just
  before the move started. E-Stop and everything that stops the robot are
  never refused for it. A move that fails lifts this at once.
- The nav unit restarts with the move (step 2). Moved back to `.env`'s site,
  it loads `nav.env`'s map and the bridge uses `.env`'s `NAV_MAP_ID` with it:
  the same map. At any other site it also loads `nav.env`'s map (`nav.env`
  names no site), but the bridge has no map there and refuses every walk and
  Set position until **Use this map** chooses one, which restarts the nav
  unit onto it.
- The broker lets the robot's device key write under the new site from the
  moment the move is sent, so the first messages after the restart are not
  lost (`roverhub-backend/robots/site_moves.py`).

---

## 8. Firmware boot order: keep the lidar's USB adapter behind the drive

This is guide 11 §3.1, done for you by step 13. From the factory, the Jetson's
UEFI puts every **new** network adapter's PXE/HTTP boot entries **in front of
the NVMe drive**. With the lidar plugged in, each start then waits minutes on
network boots that never answer. rover-jetson took about 4.5 minutes to reach
Linux. Re-ordering alone did not hold: the firmware deleted the entries and
re-created them at the front.

Step 13 makes the two firmware settings that fixed it on rover-jetson
(verified 2026-11-19):

1. `NewDeviceHierarchy` = `00`: new devices are added to the **bottom** of the
   boot order. It sets this on every new Jetson, **before** the lidar adapter
   has ever been plugged in, so the adapter's entries land behind the drive
   from the start.
2. The booted drive first in `BootOrder`. Every entry stays listed and switched
   on. It never uses `efibootmgr -A` or `-B`, because switched-off or deleted
   entries come back at the front.

Check it after the lidar is plugged in and the Jetson has restarted:

```bash
ssh rover@<new-ip> 'efibootmgr | head -3; od -An -tx1 /sys/firmware/efi/efivars/NewDeviceHierarchy-781e084c-a330-417c-b678-38e696380cb9'
# BootOrder starts with the NVMe entry;  07 00 00 00 00
```

If the variable can't be written (the script then leaves a step for a person),
use the UEFI menu. This needs a monitor on the DisplayPort and a USB keyboard.
Press **Esc** during the 5 s countdown, then **Device Manager → NVIDIA
Configuration → Boot Configuration →** *Add new devices to top or bottom of boot
order* → **Bottom**, then **Boot Maintenance Manager → Boot Options → Change
Boot Order**, NVMe first, **F10**. The setting lives in the module's firmware,
not on the drive, so do it on each Jetson.

---

## 9. The lidar

Each new robot has its own Mid-360S, with its own factory IP, `192.168.1.1XX`
(XX = the last two digits of its serial number).

1. **Plug in the USB adapter and the lidar**, then run `provision_jetson.sh`
   again. Step 8 creates `roverhub-lidar-link` on the adapter (`192.168.1.5/24`:
   the lidar ARPs for that address, guide 11 §3). Step 10 sweeps
   `192.168.1.100–199` for the lidar and writes its IP into
   `MID360s_config.json`, then rebuilds the driver. If several devices answer,
   or none does, give the IP yourself:

   ```bash
   LIDAR_IP=192.168.1.1XX EDGE_HOST=<new-ip> roverhub-edge/scripts/provision_jetson.sh
   ```
2. **Check the data** (guide 11 §7): `/livox/lidar` at 10 Hz, `/livox/imu` at
   200 Hz.
3. **Calibrate the mount on this robot** (guide 16). rover-jetson's
   `~/.config/roverhub/lidar_mount.json` and the offsets in its `nav.env`
   describe *its* backpack, not this one.

---

## 10. Verify

`provision_jetson.sh` runs all of these at its end. Run them again by hand once
the robot is cabled and on:

```bash
EDGE_HOST=<new-ip> roverhub-edge/scripts/check_edge_sync.sh          # same code as this PC
EDGE_HOST=<new-ip> roverhub-edge/scripts/check_wifi_power.sh         # after the reboot: kept awake
EDGE_HOST=<new-ip> roverhub-edge/scripts/check_device_sdk_runtime.sh # wheel = pin, DDS samples arrive
EDGE_HOST=<new-ip> roverhub-edge/scripts/install_nav_service.sh --verify
EDGE_HOST_01=<new-ip> roverhub-edge/scripts/preflight.sh             # the whole pre-session check
ssh rover@<new-ip> '~/roverhub/roverhub-edge/scripts/provision_jetson_device.sh --check'
```

`provision_jetson_device.sh --check` must end with *Done this run: nothing* and
no *Would do* lines. Then check the cloud side: the robot appears in the
console, its video plays, and `perception/status` is `live` (guide 14 §4).

From here on, deploy code with `update_edge.sh` (guide 07 §2.4), as for
rover-jetson:

```bash
EDGE_HOST=<new-ip> roverhub-edge/scripts/update_edge.sh
```

---

## 11. What has been verified, and what has not

**Verified 2026-11-19, against rover-jetson, read-only:**

- Every version, commit, package, profile and setting in §2.
- `provision_jetson_device.sh --check`, piped to rover-jetson
  (`bash -s -- --check`, nothing written), passes all 13 steps with **nothing to
  do**. Its detection matches the working device.
- `provision_jetson.sh` with `DRY_RUN=1` against rover-jetson (with
  `ALLOW_EXISTING=1`): reachability, L4T, GitHub from the device, the push
  check and the clone detection all work.
- The flash route: rover-jetson's own SDK Manager log on this PC (§3).
- Both scripts pass `bash -n`.

**Not verified until it runs on a new Jetson:**

- The install path of every step: apt on a clean image, the ROS source
  bootstrap, the builds, `nmcli con add`, `nvpmodel -m 2` (does it ask to
  reboot? The script answers no and asks at the end), the efivar write, and
  `--units`.
- That SDK Manager for Windows offers exactly the dialog in §3 (wording differs
  between versions).
- That `nvidia-jetpack` from the `r36.5` repository gives the same versions as
  SDK Manager's components. This is only the fallback path.
- The `l4t_initrd_flash.sh` command line in §3.
- Recovery-mode details for these exact kits (jumper position, USB ID).
- `ssh -t` password prompts from Git Bash's terminal (expected to work; Git
  Bash's own `ssh` is used).

Correct this section with what the first run shows.

---

## 12. Troubleshooting

| Symptom | Cause, and what to do |
|---|---|
| `no passwordless SSH` at phase 1 | §5: this PC's key isn't on the device yet |
| Stops at phase 2 with a key printed | Add it at github.com/settings/keys, then run again (§5) |
| `branch ... is not on GitHub` | Push this PC's branch. The device clones from GitHub |
| `apt would REMOVE: ...` | apt wanted to remove a package to install another, most often JetPack's OpenCV when ROS goes on first (guide 10 §3.1). Nothing was changed. Check that the JetPack components are installed (§3 step 3), then run again |
| Stops at phase 5, `fill in ROBOT_ID ...` | §6: edit `.env`, then run again |
| `nav service not installed: install_nav_service.sh failed` | §7: most often a map named in `nav.env` that is not on the device. Blank `NAV_MAP_YAML` / `NAV_PLANNING_YAML` and use the console's **Use this map** |
| `lidar IP unknown` | §9: plug the lidar in, or give `LIDAR_IP=` |
| `robot link: no cable` | Expected at a desk. The profile comes up by itself when the robot is cabled. Then run `setup_dds_env.sh --write-only` on the device and restart the bridge, or run the installer again |
| `install_joy_publisher.sh`: `no /joy reader yet` | The robot is off or not cabled. Run `scripts/install_joy_publisher.sh` on the device with the robot on |
| `check_wifi_power.sh` not clean | Not rebooted since step 3. Reboot (robot lying down), then check again |
| The bridge restarts every few seconds in the journal | No robot or no broker yet. It retries by design (guide 06 §9) |
| Perception `exit 78` | Its TensorRT engines weren't built. `install_perception.sh` builds them; run it again with the service stopped (guide 14 §2.2) |
| Starts slowly with the lidar plugged in | §8: the boot order |
| SSH hangs during the run | WiFi power saving is still on until the reboot (§4). Run again; it picks up where it stopped |
| Camera dark; the bridge logs `go2rtc refused the front WebRTC offer (404)` | §12.1: go2rtc lost its WebRTC route. The bridge restarts go2rtc by itself |

### 12.1 Camera dark: go2rtc started without its WebRTC route

**Symptom.** The console shows no video. The bridge log says:

```
video: go2rtc refused the front WebRTC offer (404): b'404 page not found'
```

Everything else about go2rtc looks fine: `/api/streams` and `/api/frame.jpeg`
answer, and port 8555 is held.

**Cause.** Seen on rover-jetson on 2026-12-13. go2rtc started 5.6 s into boot.
That was before the clock was set (40 s), and long before the robot's cable
link came up (about 19 min later). Its WebRTC module never registered
`/api/webrtc`. So every offer got Go's bare `404 page not found`. A healthy
go2rtc answers `GET /api/webrtc` with 405 and an empty body. Only a route that
does not exist gives that exact 404 text.

**What the bridge does now.** With `VIDEO_SOURCE=rtsp`, the bridge checks
go2rtc 15 s after it starts, then every 60 s. It also checks every offer that
go2rtc refuses. On that exact 404 it ends go2rtc's main process (SIGTERM, PID
from `systemctl show -p MainPID --value roverhub-go2rtc.service`). systemd
starts go2rtc again 5 s later (`Restart=always`). No sudo is needed: the bridge
and go2rtc both run as `rover`. The browser gets `503 go2rtc is restarting` for
that one offer. Video is back within about a minute of the first check or the
first refused offer.

Look for these lines:

```bash
ssh rover@<jetson> 'journalctl -u roverhub-bridge --since "1 hour ago" | grep go2rtc'
```

- `video: restarting go2rtc (PID …): …` — it restarted go2rtc.
- `video: go2rtc's WebRTC route is back after N restart(s)` — it worked.

**Back-off.** At most one restart a minute. After 3 restarts in a row that did
not bring the route back, it tries only every 10 min, and logs each try as an
error with `backing off, something else is wrong`. If it cannot read the PID or
end the process, it logs an error with the command to run by hand.

**By hand.** If the bridge cannot fix it, or the device does not have this
change yet:

```bash
ssh rover@<jetson> "sudo systemctl restart roverhub-go2rtc"
```

**Deployment.** This is on edge branch `feat/video-self-heal` and is not on any
device yet. A device gets it with `update_edge.sh` (guide 07 §2.4) once it is
merged.
