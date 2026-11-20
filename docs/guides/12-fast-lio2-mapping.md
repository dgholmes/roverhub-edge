# FAST-LIO2 on the Jetson — First Maps from the Mid-360S

**Goal:** turn the Mid-360S's point cloud and IMU into a saved 3D map (`.pcd`),
as the first step toward SLAM and localisation. FAST-LIO2 is a
LiDAR-inertial **odometry** system: it tracks the sensor's pose and builds the
map as it goes, but it has **no loop closure**, so drift accumulates over long
routes. That's fine for first maps of a room. Loop closure and relocalisation
are the next stage (§9).

**Prerequisite:** guide 11 done, meaning `/livox/lidar` at 10 Hz and
`/livox/imu` at 200 Hz in `~/livox_ws`.

**Where commands run:** on the **Jetson**, over SSH, from **any folder**. Every
path below is absolute (`~/…`, `$HOME/…`). The only exceptions are §6's
viewing steps, which run on the Windows PC. Mapping uses **three
windows**: the driver (W1), FAST-LIO2 (W2), and a spare for saving and checking
(W3). Add a fourth if you watch live in Foxglove (§6.1). Every window needs:

```bash
source /opt/ros/humble/setup.bash && source ~/livox_ws/install/setup.bash
```

**Device state recorded 2026-10-23:**

| Item | Value |
|---|---|
| Source | `~/livox_ws/src/FAST_LIO`, branch `ROS2`, commit `a4743b0` (2025-01-15), `ikd-Tree` submodule `e2e3f4e` |
| Dependencies | already present: `libpcl-dev` 1.12.1, `libeigen3-dev` 3.4.0, `pcl_ros`, `pcl_conversions`, colcon, rosbag2 MCAP |
| Build | ✅ `fastlio_mapping` installed in `~/livox_ws/install/fast_lio` |
| First map | ✅ 2026-10-26 (rechecked 2026-10-28), hand-carried indoors: `/Odometry` and `/cloud_registered` at 10 Hz, `/map_save` → `Map saved.`, `map_20261026_1702.pcd` = 127,354 points, 3.9 MB, binary PCD (`x y z intensity normal_xyz curvature`); opens in CloudCompare |
| First robot-mounted map | ✅ 2026-11-06, driven from LiveOps: `map_20261106_1757.pcd` = 894,191 points, 28.6 MB. Mapping traffic to Foxglove stalled the bridge's telemetry over WiFi (§6.1) |

---

## 1. Download

```bash
cd ~/livox_ws/src
git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git
```

- `-b ROS2`: the default branch is ROS 1.
- `--recursive` pulls the `include/ikd-Tree` submodule. Without it, the build
  fails on missing headers. To fix an existing clone:
  `git submodule update --init --recursive`.
- It goes in the **same workspace** as the driver because it compiles against
  `livox_ros_driver2/CustomMsg`. `find_package(livox_ros_driver2 REQUIRED)`
  needs the workspace sourced before building.

## 2. The config, checked against our sensor

`config/mid360.yaml` is used unmodified. What was checked:

| Setting | Value | Why it's right (or the caveat) |
|---|---|---|
| `common.lid_topic` / `imu_topic` | `/livox/lidar`, `/livox/imu` | Matches the driver's output |
| `preprocess.lidar_type` | `1` | Livox `CustomMsg`, which is what `msg_MID360s_launch.py` publishes (`xfer_format = 1`). The `rviz_MID360s` launch publishes `PointCloud2` and **won't work** with this |
| `preprocess.blind` | `0.5` m | Points closer than this are dropped. It hides the person carrying the sensor, or the robot's own body |
| IMU units | g | Fine. `IMU_Processing.hpp` rescales by `G_m_s2 / mean_acc.norm()`, so g and m/s² both work |
| `mapping.extrinsic_T` | `[-0.011, -0.02329, 0.04412]` | ⚠️ This is the **original Mid-360's** IMU-to-lidar offset. Not confirmed for the Mid-360S. `extrinsic_est_en: true` refines it online, so a small error costs little. Revisit if maps smear |
| `pcd_save.pcd_save_en` | `true` | Required for saving at all: `/map_save` replies `Map save disabled.` without it (§5) |
| `map_file_path` | `./test.pcd` | Relative to the **node's** working directory, which is unhelpful. We override it on the command line (§4) |
| Threads | `MP_PROC_NUM=1` on ARM | The CMake file only enables multi-core on x86. 1 core is enough for 10 Hz on the Orin |

## 3. Build

**Patch it first** (2026-11-20). Stock FAST_LIO keeps only 10 IMU messages
(50 ms) waiting. Once a second it also copies the whole survey's map into a
`/Laser_map` message that nothing reads. On the Orin that copy blocks
FAST-LIO2 for 0.3–0.8 s after about 10 minutes of surveying, so IMU samples
were thrown away, and every survey longer than that slid along its
corridors. The patch raises the queues and skips the copy when nothing
listens; `/map_save` is unchanged. `provision_jetson_device.sh` applies it.
By hand:

```bash
python3 ~/roverhub/roverhub-edge/scripts/patches/fast_lio_imu_queue.py \
  ~/livox_ws/src/FAST_LIO/src/laserMapping.cpp     # says "patched" or "already patched"
```

Evidence: root repo `docs/research-notes/_inbox/2026-11-19-corridor-slides-degeneracy.log`.

```bash
source /opt/ros/humble/setup.bash && source ~/livox_ws/install/setup.bash
cd ~/livox_ws
MAKEFLAGS=-j1 colcon build --packages-select fast_lio --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- `--packages-select fast_lio` leaves the driver alone. Rebuild the driver
  only with its own `./build.sh humble` (guide 11 §6).
- `-j1` and one worker keep memory down. `laserMapping.cpp` is template-heavy
  and can use 2–3 GB on its own. The Orin Nano has 7.4 GB and zram swap only.
- Expect several minutes and a page of warnings. `1 package finished` is
  what matters.
- Open a **new** shell (or re-source `install/setup.bash`) afterwards, so
  `fast_lio` is found.

## 4. Run

> **From the console instead (2026-11-16):** Missions › Maps › Survey runs
> these same steps -- the nav stack lends the lidar, then `scripts/survey/start.sh`,
> a live map, and `/map_save` + the post-survey pipeline at Stop & save. Guide 17.
> The steps below are the hand-run way, and what the console runs underneath.


**W1 — the driver** (guide 11 §7), left running:

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

**W2 — FAST-LIO2.** Keep the sensor **completely still** for the first 2–3
seconds while it initialises the IMU (gravity direction and biases). On the
robot, the whole robot must be still: standing or lying, not walking.

```bash
mkdir -p ~/maps
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file ~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml \
  -p map_file_path:=$HOME/maps/map_$(date +%Y%m%d_%H%M).pcd \
  -p publish.dense_publish_en:=true
```

The last line turns on the dense map (§5). Drop it for the original sparse
one, which is lighter on WiFi if you watch live in Foxglove.

**Why `ros2 run` and not the package's `mapping.launch.py`:**
- The launch file only passes `config_file`, `config_path`, `rviz`, `rviz_cfg`
  and `use_sim_time` to the node. `map_file_path:=…` on the launch command line
  is **silently ignored**, and the map goes to `./test.pcd` in whatever folder
  you launched from.
- It starts rviz by default (`rviz:=false` needed), and the Jetson is headless.

**W3 — check it's tracking:**

```bash
ros2 topic hz /Odometry            # ~10 Hz
ros2 topic echo /Odometry --field pose.pose.position
```

Move the sensor about 1 m and the position should change by about 1 m.
Holding still, it should stay put within a few cm.

### How to move when mapping

- **Slow and smooth.** Walking pace or slower, and no fast spins. FAST-LIO2
  copes with a lot, but jerks are where it breaks.
- **Keep geometry in view.** Walls, furniture, corners. A long featureless
  corridor or an open field degrades it.
- **Finish where you started** if you can. FAST-LIO2 won't close the loop, but
  comparing start and end in the map shows how much it drifted.
- Carrying the sensor by hand is fine for first maps, and needs no robot
  motion at all.
- **On the robot:** drive from RoverHub LiveOps, slowly, and avoid spinning
  on the spot. If the robot's own body shows up as a blob around the path,
  raise `preprocess.blind` (§2) with `-p preprocess.blind:=0.8` on the W2
  command. _Not yet tried._ Record a bag (§7) on the early robot runs.

## 5. Save the map

**Save while it's still running**, from a spare window (W3, or W4 if Foxglove
is using W3):

```bash
ros2 service call /map_save std_srvs/srv/Trigger
ls -lh ~/maps/
```

It writes the accumulated map (`pcl_wait_pub`) to `map_file_path` as binary
PCD. You can call it repeatedly, and it overwrites the file each time.

A survey from the console no longer uses this live map by default: since
2026-11-19 the map is **rebuilt offline** from the survey's own bag after Stop
& save (FAST-LIO2 replayed alone, in ROS domain 78, then `/map_save`), and the
live map is kept as the fallback (guide 17, "Rebuilding the map from the
recording").

⚠️ **This is the only way to save. Ctrl+C saves nothing.** The shutdown code
does write `PCD/scans.pcd` from `pcl_wait_save`, but on this ROS2 branch the
code that fills `pcl_wait_save` is commented out (`laserMapping.cpp`, inside
`publish_frame_world`). So the buffer is always empty, and nothing is written
(`~/livox_ws/src/FAST_LIO/PCD/` is empty). Always call `/map_save` before
stopping W2.

### What goes into the saved map, and why it looks sparse

`pcl_wait_pub` is filled by `map_publish_callback` on a **1 s timer**
(`laserMapping.cpp` ~l.943). That timer only runs while `publish.map_en: true`,
so **don't turn `map_en` off**, or `/map_save` writes an empty map. Each tick
adds **one** scan, which means 1 of every 10 frames. With
`publish.dense_publish_en: false` (the shipped `mid360.yaml`), that scan is the
**0.5 m voxel-downsampled** one. The first map came out at 127k points, as a
loose cloud rather than solid surfaces.

**The W2 command in §4 now turns on the dense map** with:

```bash
  -p publish.dense_publish_en:=true
```

Each tick then adds the full undistorted scan (about 20k points), so expect
roughly 10× the points and the file size. It also makes `/cloud_registered`
full-density at 10 Hz, which is several MB/s over WiFi into Foxglove (§6.1).
If the live view lags or the console goes stale, untick `/cloud_registered` in
Foxglove (it only sends topics that are being viewed) and keep `/path`, or
record a bag (§7) and rebuild offline. Remove the line to get the sparse map
back.

## 6. View the map

The Jetson is headless, so all viewing happens on the Windows PC. There are two ways.

### 6.1 Live, while mapping: Foxglove

**Install:** nothing to do. `ros-humble-foxglove-bridge` 3.5.0 is already on
the Jetson (it came with the ROS install; verified 2026-10-26). On a fresh
device: `sudo apt install ros-humble-foxglove-bridge`.

**Start it on the Jetson, in its own window (W3).** It can start before or
after the driver and FAST-LIO2, because it forwards whatever topics exist:

```bash
source /opt/ros/humble/setup.bash && source ~/livox_ws/install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml     # listens on :8765
```

It's up once it prints `Server listening on port 8765`. Leave it
running, and stop it with Ctrl+C.

**Connect from the PC.** Use the Foxglove desktop app (foxglove.dev/download),
or https://app.foxglove.dev in Chrome or Edge:
1. **Open connection → Foxglove WebSocket →** `ws://10.0.12.116:8765`
2. Add a **3D** panel and set **Display frame = `camera_init`**, FAST-LIO2's
   world frame.
3. Enable **`/cloud_registered`** (the current scan in world coordinates) and
   **`/path`** (the route walked). `/Odometry` shows the sensor's pose.
   Topics start hidden: click the **eye icon** beside each one in the panel's
   Topics list. An empty grid with only a `camera_init` label means nothing
   is ticked yet.
4. To keep the map building up rather than showing just the latest scan,
   expand `/cloud_registered` and raise **Decay time**, which is how many seconds
   each scan stays on screen. At `0` you see only the newest scan. `600` covers
   a 10-minute walk. Set the point size to 2–3.

Start from a **fresh layout tab** with only a 3D panel. A saved layout with
camera panels pulls the image streams over WiFi too.

⚠️ **The robot's own ROS 2 graph is visible here.** On the Jetson,
`ros2 topic list` shows about 110 topics, including the robot's cameras,
`/planner/vel_cmd`, `/robot_grf_x` and around 216 TF frames (observed
2026-10-26, default ROS domain, presumably arriving over the wired robot
link). Foxglove can **publish** to
those topics, and that path bypasses every bridge safety check. View only.

⚠️ **`/livox/lidar` can't be viewed in Foxglove.** It's
`livox_ros_driver2/msg/CustomMsg`, not `PointCloud2`. The live lidar view is
`/cloud_registered` (world frame) or `/cloud_registered_body` (sensor frame),
and both need FAST-LIO2 running.

⚠️ Leave **`/Laser_map`** off over WiFi. It republishes the entire accumulated
map once a second and grows without bound. The scans from `/cloud_registered`
build up the picture in Foxglove anyway, if you set a decay time on that topic.
For the whole map, open the saved file (§6.2).

⚠️ **Foxglove shares the Jetson's WiFi upload with the RoverHub bridge.**
Measured 2026-11-06 during a robot mapping run, with a per-second logger on
the Jetson and an MQTT listener on the PC:
- The Jetson's telemetry stopped reaching the console dozens of times between
  17:46 and 17:57. The longest silences were **27 s** and 14 s.
- Up to **238 KB** of bridge MQTT data sat in the Jetson's send queue
  (normally 0), and pings to the PC failed meanwhile.
- The WiFi signal stayed good (−52 to −59 dBm) on the same access point, so
  this was a full upload, not weak signal.
- The bridge never dropped its MQTT connection. It caught up, so the console
  showed **stale** data, not "offline".
- The Pi, on the same network, had no gaps.

Foxglove can't be proven to be the cause, since it keeps no log on the
Jetson, but point clouds are by far the Jetson's largest upload. While
mapping: show only `/cloud_registered` and `/path`; with the dense map,
consider hiding `/cloud_registered` while driving; close camera panels here
and the LiveOps video if not needed.

**Window layout with live viewing:**

| Window | Runs |
|---|---|
| W1 | Lidar driver |
| W2 | FAST-LIO2 |
| W3 | foxglove_bridge |
| W4 | `ros2 service call /map_save std_srvs/srv/Trigger`, plus checks |

**If it won't connect:**

| Symptom | Cause |
|---|---|
| Connection refused | The bridge isn't running, or it exited. Check W3 |
| Timeout | The PC can't reach the Jetson. Check it's on the same WiFi and `ping 10.0.12.116`. The Jetson's LAN IP comes from DHCP and can move (guide 09 §5) |
| Connected, but the 3D panel is empty | Wrong display frame, or the topic isn't ticked |

### 6.2 The saved map: CloudCompare

Copy the map to the PC. Run this in **PowerShell on the PC**, not on the Jetson:

```powershell
mkdir $HOME\Downloads\maps -Force
scp rover@10.0.12.116:~/maps/*.pcd $HOME\Downloads\maps\
```

Then open it in **CloudCompare** (free, opens `.pcd` directly; installed on the
dev PC at `C:\Program Files\CloudCompare`).

FAST-LIO2's map **is** a point cloud; there is no other map. CloudCompare
turns it into something easier to read:

| You want | In CloudCompare |
|---|---|
| The whole map in 3D | Open the `.pcd`. Colour by height (Edit → Scalar fields → Export coordinate(s) to SF → Z) to make walls and floor easy to read, or by intensity, which shows surface and material differences |
| A floor plan | Tools → Projection → Rasterize, grid step `0.05` m, coloured by height: a 2D picture from above. (A real 2D occupancy grid for Nav2 is a later stage, §9) |
| Solid surfaces | Edit → Normals → Compute, then Plugins → Poisson Surface Reconstruction (if your install has it) to build a mesh. Needs the dense map (§5); the sparse one is too thin to mesh |

What a good first map looks like: straight walls stay single and thin. Doubled
or "ghost" walls mean drift or a bad extrinsic.

### 6.3 Colour needs a camera

The lidar measures only shape and how strongly each surface reflects
(intensity), so a map with **real colours**, a textured mesh or a photo-like
view needs camera images as well. That brings three requirements the lidar
alone doesn't have:

1. **Camera intrinsics:** the camera's own lens calibration.
2. **Camera-to-lidar extrinsics:** where the camera sits relative to the
   lidar, calibrated once after both are mounted.
3. **Time sync:** each image paired with the right scan. The robot's cameras
   stamp on the robot's clock, and the lidar is read on the Jetson's.

The robot's front and rear cameras are already reachable from the Jetson (RTSP
through the bridge, and the robot's ROS 2 topics, §6.1). The usual tools:
**FAST-LIVO2** (same lab; lidar + IMU + camera into a coloured map; built for
ROS 1) and **Gaussian splatting** (photo-real views from images plus the poses
FAST-LIO2 already produces). Both are research-grade projects, not settings.
Get the geometry right first.

## 7. Record bags (do this every time)

Record the raw data alongside any live run, so a map can be rebuilt offline
with different settings without the robot:

```bash
mkdir -p ~/bags
ros2 bag record -s mcap /livox/lidar /livox/imu -o ~/bags/room_$(date +%Y%m%d_%H%M)
```

That's about 3 MB/s, roughly 10 GB per hour, and the Jetson has about 200 GB
free. To replay through FAST-LIO2 later, stop the driver and run
`ros2 bag play <dir>` in its place.

`scripts/survey/start.sh` records this bag for you, plus `/foot_odom/data`,
`/Odometry` and `/path`.

### 7.1 Cameras with the survey (optional, off by default)

The map can later be coloured offline from the robot's front camera
(camera-sources design §4.2, in the root repo's `docs/superpowers/specs/`).
That needs the camera recorded during the survey. It is **off by default**:
the survey is lidar-only and behaves exactly as before unless you ask.

```bash
/tmp/survey/start.sh                        # lidar only (default)
/tmp/survey/start.sh --cameras front        # + camera0 (front, 1920x1080 JPEG)
/tmp/survey/start.sh --cameras front+depth  # + camera2 colour, depth, camera_info
NAV_CAMERA_SOURCES=robot /tmp/survey/start.sh   # the one camera switch: = front
```

How it stays out of the lidar survey's way:

- The cameras go into a **second bag**, `~/bags/room_<stamp>_cameras`, written
  by its own `ros2 bag record`. The lidar bag `~/bags/room_<stamp>` is the
  same as before, topics and all.
- It starts **after** the driver, the lidar bag and FAST-LIO2, and its result
  is ignored. A camera topic that is not on the graph only warns
  (`ros2 bag record` waits for it); a recorder that dies only warns.
- `stop.sh` stops it with SIGINT next to the lidar bag and prints its
  `ros2 bag info`; `status.sh` shows its size.
- It reads with the QoS the robot offers: images best-effort (a reliable
  reader records nothing), `camera_info` reliable + transient-local (the robot
  latches it and sends it once). The override file is written to
  `/tmp/survey/camera_qos.yaml` at start.
- It uses the robot-link DDS config that `scripts/setup_dds_env.sh` writes
  (8 MiB receive buffer); without it, it warns and runs on default discovery.
- It runs at the lowest priority, `nice -n 19` and `ionice -c 3` (idle IO, when
  `ionice` is there), so it never takes CPU or disk from FAST-LIO2 and the
  lidar bag, which stay at normal priority. On 2026-11-18 a front-camera
  survey's FAST-LIO2 starved and drifted beside 16 GB of camera bag.

What it costs (measured on rover-jetson 2026-11-16; full numbers in the design
doc §1):

| `--cameras` | Topics | On the wire | Camera bag | Recorder CPU | Frames kept |
|---|---|---|---|---|---|
| `off` (default) | none | — | none | — | — |
| `front` | camera0 1920×1080 JPEG, 57 Hz | ~62 Mbit/s | **~7.6 MB/s ≈ 455 MB per minute** | ~3 % of one core | all (56.8 of 57 Hz) |
| `front+depth` | + camera2 640×480 JPEG and 16UC1 depth at 20.7 Hz, camera_info once | ~170 Mbit/s | **~20 MB/s ≈ 1.2 GB per minute** | ~10 % of one core | camera0 99 %, depth ~93 % |

For scale, the lidar bag is about 3 MB/s. A 10-minute survey with `front`
adds ~4.5 GB; with `front+depth` ~12 GB. `front+depth` stays opt-in because it
nearly triples the bag, loses ~7 % of depth frames whole, and puts the
network interrupt load on CPU 0 at ~45 % average (it does not slow
`rt/lower/state`, measured at 991–994 Hz throughout).

⚠️ Do not add more camera topics to this. Subscribing all six image topics at
once (both primary cameras and both depth modules, ~390 Mbit/s) lost over
90 % of every stream, with 6-second gaps, on 2026-11-16.

## 8. Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Could not find a package configuration file provided by "livox_ros_driver2"` | Workspace not sourced before `colcon build` (§3) |
| Build fails on `ikd_Tree.h` | Cloned without `--recursive` (§1) |
| Build dies with `c++: fatal error: Killed signal` | Out of memory. Confirm `-j1` and `--parallel-workers 1` |
| `/Odometry` never appears | No input: check `ros2 topic hz /livox/lidar`. Or the driver was started with the `rviz_` launch (PointCloud2, wrong format) |
| Pose drifts while holding still, or jumps at start | Sensor moved during the first 2–3 s IMU init. Restart it held still |
| Map smeared or doubled walls | Moving too fast, or a wrong extrinsic (§2). Re-run a recorded bag slower or with different settings |
| `/map_save` returns `Map save disabled.` | `pcd_save.pcd_save_en` is false in the config |
| Saved map is sparse or loose, not solid surfaces | The dense line is missing from the W2 command: 1 downsampled scan per second (§5). Add `-p publish.dense_publish_en:=true` |
| RoverHub console shows the robot frozen or stale while mapping | WiFi upload full from Foxglove point clouds (§6.1). Hide `/cloud_registered`, never open `/Laser_map`, close camera panels |
| No map file after Ctrl+C | Expected. Shutdown saves nothing on this branch. Use `/map_save` first (§5) |

## 9. Next

1. **Mount on the robot** and publish the static `base_link → body` transform
   from the measured mount position.
2. **Loop closure / a reusable map.** FAST-LIO2 is odometry only. Candidates:
   GLIM (has loop closure; heavier), or FAST-LIO2 odometry feeding a pose-graph
   back end.
3. **Localise against a saved map** (relocalisation), then project it to a 2D
   occupancy grid for Nav2 (`docs/09-ros2-slam-nav2-plan.md` S4).
