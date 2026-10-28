# Lidar Quick Start — Power On to Live View in Foxglove

**Goal:** the everyday checklist. Power everything on, start the lidar and
FAST-LIO2, watch the point cloud live in Foxglove on the PC, save a map, and
shut down cleanly.

This guide assumes setup is done: guide 11 (lidar, network, driver) and guide 12
(FAST-LIO2 build). For the reasons behind each step, and for troubleshooting
beyond the table in §8, see those two guides.

| Thing | Value |
|---|---|
| Jetson | `rover@10.0.12.116`. The LAN IP is DHCP and can move (guide 09 §5) |
| Lidar | `192.168.1.137`, on the USB NIC `enx00e04c680ac7` (Jetson side `192.168.1.5`) |
| Foxglove | `ws://10.0.12.116:8765` |
| Maps | `~/maps/` on the Jetson |

---

## 1. Power on

1. **Lidar power on first.** Give it about 20 seconds (a rule of thumb). Its
   18 W start-up surge lasts about 8 s (`docs/10` §2.2), and it only streams
   once it has spun up.
2. **Jetson on** (or already running). The lidar link `roverhub-lidar-link` is
   set to auto-connect, so there's nothing to do on the network side.
3. **PC on the same WiFi** as the Jetson.

## 2. Check the link

From the PC, SSH in, then run the checks on the Jetson:

```bash
ssh rover@10.0.12.116
ip -br addr show enx00e04c680ac7      # expect: UP  192.168.1.5/24
ping -c3 192.168.1.137                # expect: 3 replies
```

If either check fails, go to guide 11 §8 before going any further.

## 3. Start the three programs on the Jetson

Open **four SSH windows** to the Jetson. In **every** window, run this first:

```bash
source /opt/ros/humble/setup.bash && source ~/livox_ws/install/setup.bash
```

Commands work from **any folder**.

**W1 — lidar driver.** Start this first. It goes quiet once it's working:

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

**W2 — FAST-LIO2.** Keep the lidar **completely still** for the first 2–3 s:

```bash
mkdir -p ~/maps
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file ~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml \
  -p map_file_path:=$HOME/maps/map_$(date +%Y%m%d_%H%M).pcd
```

**W3 — Foxglove bridge** (already installed, nothing to install):

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

It's ready once it prints `Server listening on port 8765`.

**W4 — checks, and saving later:**

```bash
ros2 topic hz /Odometry        # expect ~10 Hz. Ctrl+C to stop checking
```

## 4. Foxglove on the PC

### 4.1 First time only: build and save a layout

1. Open https://app.foxglove.dev in Chrome or Edge, or the desktop app from
   foxglove.dev/download.
2. **Open connection → Foxglove WebSocket →** `ws://10.0.12.116:8765` → Open.
3. Don't use the layout that opens automatically. Its camera panels pull the
   robot's video over WiFi too. Instead, open the **layout menu** (top right,
   showing "Default for ws://…") and create a **new, empty layout**. Name it
   `Lidar mapping`.
4. Add a **3D** panel, and click its ⚙ to open the settings on the left.
5. Under **Frame**:
   - **Display frame:** `camera_init`. This is the map's world frame, fixed
     where FAST-LIO2 started.
   - **Follow mode:** `Pose` if you want the view to follow the sensor, or
     `Fixed` to keep it still.
6. Under **Topics**, click the **eye icon** beside each of these so it lights
   up. Topics start **hidden**.

   | Topic | Shows | Suggested settings |
   |---|---|---|
   | `/cloud_registered` | The live scan, placed in the map | **Decay time** `600`. That's seconds on screen per scan; `0` shows only the newest scan, so the map won't build up. **Point size** `2`. **Color mode** `Color map`, **Color by** `z` or `intensity` |
   | `/path` | The route walked | Defaults are fine |
   | `/Odometry` | The sensor's current pose, as an arrow | Optional |

7. The layout saves automatically. Next time, pick `Lidar mapping` from the
   layout menu and skip straight to §4.2.

### 4.2 Every time

Open the connection to `ws://10.0.12.116:8765` and pick the `Lidar mapping`
layout. Points should appear within a second or two.

⚠️ **Don't use these:**
- `/livox/lidar`. It's the Livox `CustomMsg` format, which Foxglove can't
  draw. The live lidar view **is** `/cloud_registered`, which needs FAST-LIO2
  (W2) running.
- `/Laser_map`. It resends the entire map once a second and grows without
  limit, which clogs the WiFi.
- **Publish panels.** The robot's own ROS 2 topics (`/planner/vel_cmd` and
  more) also appear in Foxglove. Publishing to them bypasses every RoverHub
  safety check, so view only.

## 5. Map

Walk **slowly and smoothly**, keep walls and furniture in view, and end where
you started.

## 6. Save, then copy to the PC

**Save before stopping FAST-LIO2.** Ctrl+C in W2 saves **nothing** (guide 12 §5).

In W4:

```bash
ros2 service call /map_save std_srvs/srv/Trigger     # expect: Map saved.
ls -lh ~/maps/
```

On the **PC**, in PowerShell:

```powershell
mkdir $HOME\Downloads\maps -Force
scp rover@10.0.12.116:~/maps/*.pcd $HOME\Downloads\maps\
```

Open the `.pcd` in **CloudCompare** (guide 12 §6.2). Use the **Top view**
button to judge the walls.

## 7. Shut down

1. Save the map (§6) if you want it.
2. Ctrl+C in **W2** (FAST-LIO2), then **W3** (Foxglove bridge), then **W1** (driver).
3. If you're powering the Jetson off: `sudo shutdown -h now`, and wait for the
   lights to go out before cutting power.
4. Lidar power off.

## 8. When something's wrong

| Symptom | Fix |
|---|---|
| `Package 'livox_ros_driver2' not found` / `fast_lio` not found | That window wasn't sourced. Run the `source` line (§3) |
| `ping 192.168.1.137` fails | Lidar not powered, still booting, or the cable/NIC isn't connected. Guide 11 §4 |
| W1 prints endless `Can not get index` | Normal for the first few seconds. If it never stops, guide 11 §8 |
| `/Odometry` never appears | The driver (W1) isn't running, or was started with an `rviz_` launch file |
| Foxglove: connection refused | W3 isn't running |
| Foxglove: times out | The PC can't reach the Jetson. Check the WiFi and `ping 10.0.12.116` |
| Foxglove: connected, but just a grid | Topic eye icons are off, or the display frame isn't `camera_init` |
| Foxglove: only one scan shows, no map builds up | **Decay time** on `/cloud_registered` is `0`. Set it to `600` (§4.1) |
| Map drifts or smears | Moved during the 2–3 s start, or walked too fast. Restart W2 holding still |
