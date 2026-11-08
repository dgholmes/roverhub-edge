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

**W2 — FAST-LIO2.** Keep the lidar **completely still** for the first 2–3 s.
On the robot, that means the whole robot: start this while it is standing or
lying still, not walking.

```bash
mkdir -p ~/maps
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file ~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml \
  -p map_file_path:=$HOME/maps/map_$(date +%Y%m%d_%H%M).pcd \
  -p publish.dense_publish_en:=true
```

`dense_publish_en:=true` saves full scans instead of 0.5 m-downsampled ones, so
the map has solid surfaces rather than loose dots (guide 12 §5). It also makes
the live `/cloud_registered` several MB/s, which is why §4.2 says to keep
Foxglove light. Leave the line out for the old sparse map.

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

⚠️ **Foxglove shares the Jetson's WiFi with the RoverHub bridge.** On
2026-11-06, while mapping, the Jetson's upload filled up: its telemetry stopped
reaching the console for up to **27 s** at a time, and up to 238 KB of bridge
data sat queued, while the WiFi signal stayed good (−52 to −59 dBm). The
bridge stayed connected and caught up, so the console showed **stale** data
rather than "offline". The Pi, on the same network, had no gaps. Point clouds
going to Foxglove are by far the Jetson's biggest upload, and Foxglove only
sends the topics you are viewing, so:
- Show only `/cloud_registered` and `/path`.
- With the dense setting (§3), consider hiding `/cloud_registered` while you
  drive and keeping only `/path`. Check the map afterwards (§6.1).
- Close camera panels in Foxglove, and the LiveOps video if you don't need it.

⚠️ **Don't use these:**
- `/livox/lidar`. It's the Livox `CustomMsg` format, which Foxglove can't
  draw. The live lidar view **is** `/cloud_registered`, which needs FAST-LIO2
  (W2) running.
- `/Laser_map`. It resends the entire map once a second and grows without
  limit, which clogs the WiFi. For the whole map, look at the saved file
  (§6.1).
- **Publish panels.** The robot's own ROS 2 topics (`/planner/vel_cmd` and
  more) also appear in Foxglove. Publishing to them bypasses every RoverHub
  safety check, so view only.

## 5. Map

Move **slowly and smoothly**, keep walls and furniture in view, and end where
you started.

**With the lidar on the robot:**
- Drive from RoverHub LiveOps, slowly, and avoid spinning on the spot. Fast
  turns are where FAST-LIO2 breaks.
- If the robot's own body shows up as a blob around the path, add
  `-p preprocess.blind:=0.8` to the W2 command. The default ignores points
  closer than 0.5 m. _Not yet tried._
- Record a bag on the early robot runs (guide 12 §7), so a smeared map can be
  rebuilt offline.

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

### 6.1 Look at the map

FAST-LIO2's map **is** a point cloud; there is no other map. CloudCompare
(guide 12 §6.2) turns it into something easier to read:

| You want | In CloudCompare |
|---|---|
| The whole map in 3D | Open the `.pcd`. Colour by height (Edit → Scalar fields → Export coordinate(s) to SF → Z) or by intensity, which shows surface and material differences. **Top view** to judge the walls |
| A floor plan | Tools → Projection → Rasterize, grid step `0.05` m, coloured by height: a 2D picture from above |
| Solid surfaces | Edit → Normals → Compute, then Plugins → Poisson Surface Reconstruction to build a mesh. Needs the dense setting (§3) |

A picture with **real colours** needs a camera as well as the lidar. See
guide 12 §6.3.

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
| Console shows the Jetson's robot frozen or stale while mapping | WiFi upload full from Foxglove (§4.2). Hide `/cloud_registered`, close camera panels |
