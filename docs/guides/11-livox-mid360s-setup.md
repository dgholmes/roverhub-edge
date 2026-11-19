# Livox Mid-360S on the Jetson — Connect, Discover, Install

**Goal:** get point clouds and IMU from the Mid-360S into ROS 2 on the Jetson, as
the first step toward mapping (FAST-LIO2) and SLAM. Stage context:
`docs/09-ros2-slam-nav2-plan.md` (RD-6 decided the sensor). Power budget and the
networking rationale: `docs/10-backpack-power-and-networking.md`.

**Where every command runs:** on the **Jetson**, in an SSH session
(`ssh rover@10.0.12.116`). Never on the Windows dev machine. Commands that
create files `cd` to their own folder first, so the directory you start in
doesn't matter.

**Device state recorded 2026-10-23 (Jetson):**

| Item | Value |
|---|---|
| Lidar NIC | USB3 RTL8153 adapter, `enx00e04c680ac7`, 100 Mb/s full duplex |
| NetworkManager connection | `roverhub-lidar-link` — static `192.168.1.5/24`, `never-default`, IPv6 off |
| Lidar IP | **`192.168.1.137`** (factory default, found by sweep, §4) |
| ROS 2 | Humble desktop installed, plus `rtabmap`, `slam_toolbox`, `nav2_bringup`, `pcl_ros`, `rmw_cyclonedds_cpp` |
| Livox-SDK2 / driver | SDK in `/usr/local`; `livox_ros_driver2` 1.2.8 in `~/livox_ws` |
| **Verified working** | `/livox/lidar` **10.000 Hz** (jitter < 1 ms), about **20,064 pts/frame**; `/livox/imu` **199.96 Hz**, at rest z ≈ 0.99 **g** |

---

## 1. Topology

```
                     ┌──────────── Jetson ────────────┐
Robot 192.168.5.2 ── │ enP8p1s0      192.168.5.10/24  │  gRPC + DDS (robot)
Mid-360S .1.137  ─── │ enx00e04c...  192.168.1.5/24   │  Livox UDP (lidar)
Site WiFi        ─── │ wlP1p1s0      10.0.12.116/24   │  MQTT uplink, default route
                     └────────────────────────────────┘
```

The lidar gets **its own NIC and subnet** on purpose (docs/10 §1.4–1.5). Sharing
the robot link would put Livox broadcast traffic next to the robot's control
traffic and complicate the CycloneDDS interface pin. Don't plug the lidar into the
robot link, and don't put a switch between them "for convenience".

## 2. What you need

- Mid-360S with its breakout cable (power, Ethernet, sync). The sensor's port is
  **100BASE-TX**, so 100 Mb/s on the host side is normal, not a fault.
- A USB3 Ethernet adapter with an in-tree driver (RTL8153 or AX88179).
- Power. ⚠️ Check the input voltage range and the **startup surge** against
  docs/10 §2 before powering it from the robot's 24 V accessory port. The
  datasheet figure recorded there is an 18 W surge.
- About 1 GB free on the Jetson for the source checkouts and builds. It has
  around 200 GB.

## 3. Host network configuration (one time)

The Mid-360S ships on `192.168.1.0/24`, and **the host must be `192.168.1.5`.**

⚠️ **The host IP is not arbitrary.** The lidar stores a host address and sends
its handshake replies there. At the factory that address is `192.168.1.5`. This
guide first used `.50`, and the result was a driver that started cleanly,
discovered nothing and published no topics. `tcpdump` showed the cause: the lidar
ARPing `who-has 192.168.1.5 tell 192.168.1.137` once a second, unanswered
(2026-10-23). If the lidar has had its host address changed (Livox Viewer 2),
use whatever address it ARPs for.

```bash
sudo nmcli con mod "Wired connection 1" connection.id roverhub-lidar-link \
  ipv4.method manual ipv4.addresses 192.168.1.5/24 \
  ipv4.never-default yes ipv6.method disabled
sudo nmcli con up roverhub-lidar-link
```

- `"Wired connection 1"` is what NetworkManager auto-names a new adapter. After
  this command runs once, it's called `roverhub-lidar-link`, and re-running the
  command fails with `unknown connection`. That error means it's **already done**.
- `never-default` matters. Without it, a second wired link can take the default
  route and kill the WiFi/MQTT uplink.
- Check it:
  ```bash
  ip -br addr show enx00e04c680ac7      # 192.168.1.5/24
  ip route get 8.8.8.8                   # must still say dev wlP1p1s0
  ```

`192.168.1.0/24` does not collide with the robot (`192.168.5.0/24`) or the
office WiFi (`10.0.12.0/24`). If you deploy somewhere whose WiFi *is*
`192.168.1.0/24`, change the lidar's IP (§4.3) before doing anything else.

### 3.1 Keep the lidar adapter out of the firmware boot order (one time)

⚠️ **Do this as soon as the USB adapter has been plugged in once, or the Jetson
takes minutes to start whenever the lidar is connected.**

When the Jetson's firmware (UEFI) first sees a new network adapter, it creates
four network-boot entries for it (HTTPv6, HTTPv4, PXEv6, PXEv4) and puts them
**ahead of the NVMe drive**. On every start after that, it tries to network-boot
through the lidar's cable before it boots Linux:

- **Lidar unplugged:** the adapter has no link, each try fails at once, and the
  Jetson starts normally.
- **Lidar plugged in:** each try waits for a network-boot server that never
  answers. The power LED is on, but nothing reaches the network for minutes.

Found 2026-11-19 on rover-jetson. With the lidar connected, Linux started minutes
after the robot was switched on. With it unplugged, it started 18 s after the
Pi's. The lidar's power draw was suspected first (docs/10 §2.3) and was not the
cause.

Check the order. No sudo is needed to read it:

```bash
efibootmgr
```

The adapter's entries carry its MAC (`00E04C680AC7` on rover-jetson). If any of
them comes before the NVMe entry in `BootOrder`, fix it in one go. Put the drive
first, then switch the adapter's four entries off with `-A`:

```bash
# rover-jetson's numbers; read yours from efibootmgr first
sudo efibootmgr -o 0001,0000,0006,0007,0002,0003,0004,0005,0008,0009,000A,000B && \
  for b in 0008 0009 000A 000B; do sudo efibootmgr -b $b -A; done
```

- `0001` is the NVMe drive (`UEFI TEAM TM8FP6256G …` on rover-jetson). The
  `-o` list must still name **every** entry. Only the order changes.
- Switch the entries off rather than deleting them (`-B`). A deleted entry is
  recreated the next time the firmware sees the adapter, and may go back to the
  front.
- `efibootmgr` should now show `BootOrder: 0001,…` and no `*` on the adapter's
  four entries. The robot-link NIC's entries (`3C6D66BF4D90`) can stay as they
  are, because they come after the drive.
- A different USB adapter, or the same one in a different port, may get new
  entries. Check again after any hardware change.

## 4. Discovery — finding the lidar's IP

### 4.1 Is anything there at all?

Before any IP is set, watch the receive counter. A powered, linked Mid-360S
sends a slow trickle (about 2 packets per second was observed):

```bash
cat /sys/class/net/enx00e04c680ac7/carrier       # 1 = cable + link up
d=/sys/class/net/enx00e04c680ac7/statistics
cat $d/rx_packets; sleep 5; cat $d/rx_packets    # should increase
```

`carrier` 0 means a cable, power or adapter problem. Check that before suspecting
software.

### 4.2 Sweep for it

The factory IP is `192.168.1.1XX`, where XX is the **last two digits of the
serial number** printed on the sensor's label. Read the label, or sweep:

```bash
( for i in $(seq 100 199); do
    ping -c1 -W1 -I enx00e04c680ac7 192.168.1.$i >/dev/null 2>&1 && echo "FOUND 192.168.1.$i" &
  done; wait )
```

Prints one `FOUND` line per device that answers, and nothing else. The
surrounding `( … )` runs it in a subshell, which stops bash printing its
`[n] PID` / `Exit 1` job notices, about 200 lines of noise. To also see the MAC:
`ip neigh show dev enx00e04c680ac7 | grep -E 'REACHABLE|STALE'`.

On 2026-10-23 this found `192.168.1.137` (MAC `ec:72:f7:be:09:19`).

If the sweep finds nothing but §4.1 shows traffic, the IP has been changed from
the factory default. Find it with `sudo tcpdump -ni enx00e04c680ac7 -c 20` and
look at the source address.

### 4.3 Changing the lidar's IP (usually unnecessary)

Use **Livox Viewer 2** on a laptop wired directly to the sensor. Change it only
for a real collision (§3). Every IP change has to be mirrored in §6's config.

## 5. Install Livox-SDK2

```bash
cd ~ && git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd ~/Livox-SDK2 && mkdir -p build && cd build
cmake .. && make -j4 && sudo make install     # installs liblivox_lidar_sdk to /usr/local
sudo ldconfig                                  # REQUIRED: refresh the linker cache
```

⚠️ **Don't skip `sudo ldconfig`.** `make install` copies the library into
`/usr/local/lib` but doesn't refresh the linker cache. The driver then
builds fine and crashes at launch with
`liblivox_lidar_sdk_shared.so: cannot open shared object file` (seen
2026-10-23). Check with `ldconfig -p | grep livox`, which should list the library.

## 6. Install and configure `livox_ros_driver2`

Build it in its **own** workspace. Per guide 10 §3.2, never source ROS 2 in the
robot bridge's shell or venv.

```bash
mkdir -p ~/livox_ws/src && cd ~/livox_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd ~/livox_ws/src/livox_ros_driver2
```

⚠️ **Use the `MID360s` files: config `MID360s_config.json`, launch
`msg_MID360s_launch.py`, note the lowercase `s`.** The plain `MID360` ones are
for the original Mid-360 (SDK device type 9). The Mid-360S is a different
device type (35, added to Livox-SDK2 on 2026-07-24) with a different config
block (`"Mid360s"`, with a `host_ip` list). With the `MID360` files the lidar
streams happily (about 3 MB/s on the NIC), the driver binds only discovery port
56000, and no topics ever appear. Seen 2026-10-23.

Edit `config/MID360s_config.json`. The upstream defaults are `host_ip`
`192.168.1.5` (already correct, see §3) and lidar `192.168.1.12`, so only the
lidar IP changes:

```bash
sed -i 's/"192\.168\.1\.12"/"192.168.1.137"/' config/MID360s_config.json
grep -E '"(host_ip|ip)"' config/MID360s_config.json
```

⚠️ **Check the grep output.** `host_ip` must be `192.168.1.5`, the NIC's
address from §3, and the lidar `"ip"` must be `192.168.1.137`. A wrong host IP
is a **silent** failure: the driver starts, prints `GetFreeIndex key:…` (which is
config parsing, **not** lidar discovery), then sits there with no topics and no
error.

Build:

```bash
source /opt/ros/humble/setup.bash
cd ~/livox_ws/src/livox_ros_driver2 && ./build.sh humble
```

The config is installed into the workspace at build time. **Rebuild after
editing it**, or the launch file reads the stale copy. Confirm the copy that will
actually be read:
`grep -E '"(host_ip|ip)"' ~/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json`.

Expect one `stderr` warning (`unused variable 'index'` in `pub_handler.cpp`).
It's upstream code and harmless. `1 package finished` is what matters.
`log_data_ip` is blank by default, which only disables the lidar's log stream.

## 7. Verify

This needs **two separate SSH windows** to the Jetson. The driver runs in the
foreground and keeps its window busy, so the checks need a second one. **Both**
windows need the two `source` lines, because every new SSH session starts
without ROS (`ros2: command not found` means you skipped them).

**Window 1 — run the driver, and leave it running.** A healthy driver prints
about ten lines, ending in `GetFreeIndex key:…`, and then **goes quiet**. That
silence is normal. It doesn't mean it's stuck, so don't Ctrl+C it.

```bash
source /opt/ros/humble/setup.bash && source ~/livox_ws/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

**Window 2 — check the data (Ctrl+C to stop each one):**

```bash
source /opt/ros/humble/setup.bash && source ~/livox_ws/install/setup.bash
ros2 topic hz /livox/lidar     # ~10 Hz
ros2 topic hz /livox/imu       # ~200 Hz
```

Run the driver in **one** window only. Two copies fight over the same UDP ports.
`does not appear to be published yet` in window 2 means the driver in window 1
isn't running. Look there for the error.

- **`msg_MID360s_launch.py`** publishes `livox_ros_driver2/CustomMsg`, the
  per-point timestamped format FAST-LIO2 needs for motion de-skew.
  `rviz_MID360s_launch.py` publishes `PointCloud2` and starts rviz, but the Jetson
  is headless (guide 10 §8.3).
- Record a short bag as the first artifact:
  `ros2 bag record -s mcap /livox/lidar /livox/imu -o ~/bags/mid360_first`

**Exit criteria:** both rates hold steady for a minute, and a 30 s bag replays.

**Measured 2026-10-23:** lidar 10.000 Hz, 20,064 points per frame
(`frame_id: livox_frame`), IMU 199.96 Hz. Expect a burst of
`Can not get index … Storage point data failed` lines at startup, before the
handshake completes. They're harmless once `successfully enable Livox Lidar imu`
prints. A **persistent** stream of them, with `found lidar not defined in the
user-defined config`, means the lidar `"ip"` in §6 wasn't edited or rebuilt.

⚠️ **The IMU reports linear acceleration in g, not m/s²** (z ≈ 0.99 at rest).
FAST-LIO2's Livox path expects this. Any other consumer needs to multiply by 9.81.

## 8. Troubleshooting

| Symptom | Likely cause |
|---|---|
| Jetson takes minutes to start with the lidar plugged in, and starts quickly without it | The firmware tries to network-boot through the lidar adapter before the drive. Fix the boot order (§3.1) |
| `carrier` = 0 | Cable, power or adapter. Not software |
| Sweep finds nothing, but rx counter climbs | Non-default IP. Use tcpdump (§4.2) |
| `Package 'livox_ros_driver2' not found … searching: ['/opt/ros/humble']` | Workspace not sourced in this shell. `source ~/livox_ws/install/setup.bash` (after the ROS one). Needed in **every** new shell, and deliberately not in `~/.bashrc` |
| Driver dies: `liblivox_lidar_sdk_shared.so: cannot open shared object file` | Linker cache not refreshed after `make install`. `sudo ldconfig` (§5) |
| Endless `Can not get index` + `found lidar not defined in the user-defined config` | Lidar `"ip"` in `MID360s_config.json` still `192.168.1.12`. Fix it and **rebuild** (§6) |
| NIC receives about 3 MB/s, but no topics and the driver bound only to 56000 | Wrong device profile. A Mid-360S needs `msg_MID360s_launch.py` + `MID360s_config.json`, not the `MID360` ones (§6) |
| Driver runs, topics silent, `ss -uanp` shows it bound to port 56000 only | Handshake never completed. Run `sudo tcpdump -ni enx00e04c680ac7 arp`. If the lidar ARPs `who-has <X>`, the NIC **and** the config must be `<X>` (§3). Otherwise the config wasn't rebuilt (§6) |
| Topics silent, config correct | Host firewall dropping UDP 56xxx. Check `sudo ufw status` |
| Two local ROS nodes can't see each other | `CYCLONEDDS_URI` pinned to a down NIC. Guide 10 §6.2 |
| WiFi/MQTT died after §3 | `never-default` missing. Default route moved to the lidar NIC |

## 9. Next

1. **FAST-LIO2** (ROS 2 port) on `/livox/lidar` + `/livox/imu` → odometry plus
   a saved `.pcd` map. Lighter than GLIM on an 8 GB Orin Nano, which makes it the
   first thing to try.
2. Extrinsics: a static `base_link → livox_frame` TF from the mount position.
3. Project the 3D map to a 2D occupancy grid for Nav2 (`docs/09` S4).
