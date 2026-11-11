# nav_stack — AMCL localisation and Nav2 for the X1

Task 9 of `docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md`.

**Status (2026-11-09): `cloud_to_scan` runs on the real lidar; nothing else has.**
On rover-jetson's Mid-360S it publishes `/scan` at **10 Hz with all 360 bins
populated** (walls 0.33–6.8 m), exits cleanly on SIGTERM, and has 21 unit tests
plus a measured 1.26 ms per 20k-point frame. `odom_tf`, AMCL, the costmaps and
Nav2 are reasoned configuration that has never been launched. Treat the ⚠️ items
below as the list of things that will bite first.

Two bugs only real data exposed, both fixed and now pinned by tests:

- `sensor_msgs_py.point_cloud2.read_points_numpy` refuses any cloud whose fields
  are not all one datatype — **including fields not requested** — and the Livox
  PointXYZRTL mixes float32, uint8 and float64. It crashed on the first frame.
  `xyz_from_pointcloud2` reads just x/y/z through a strided view instead.
- Humble reports SIGTERM by raising `ExternalShutdownException` out of `spin()`,
  and a second `rclpy.shutdown()` then raises too. Every clean stop read as a
  crash in the logs, with exit code 1.

## What this package is for

FAST-LIO2 builds the map, and is then **shut down**. It cannot find itself
inside yesterday's map, which is the whole job during a normal session. AMCL
does that, matching a planar scan against the occupancy grid
`tools/map_prep/pcd_to_floorgrid.py` emits.

The robot has no 360° scanner, so `cloud_to_scan` makes one from the Mid-360S
cloud.

```
/livox/lidar (PointCloud2) ──cloud_to_scan──▶ /scan ──▶ amcl ──▶ map→odom
/foot_odom/data ───────────────odom_tf──────▶ odom→base_link
                                                  │
                            map_server + Nav2 ────┴──▶ /cmd_vel
```

`/cmd_vel` is consumed by `robot_bridge`'s nav relay, **not** published to the
robot. Nothing in this package talks to the robot.

## Why not the robot's own scans

⚠️ `/front_scan` and `/back_scan` look like exactly the right AMCL input and are
not. Measured 2026-11-09: 73.8° wide, 3.5 m deep, 161 beams. Two of them leave
large blind sides. **AMCL would accept them, lock on, and localise confidently
wrong** — worse than not localising, because every interlock downstream believes
the pose. They are obstacle sources only, where their near-field strength is
exactly what the costmaps want.

## Running it

⚠️ **This lidar is a Mid-360S. Use the `MID360s` config, lowercase `s`.** The
plain `MID360` files are for SDK device type 9; the Mid-360S is type 35 with a
different config block. With the wrong one the lidar streams ~3 MB/s onto the NIC,
the driver binds only discovery port 56000, and **no topic ever appears, with no
error.** `GetFreeIndex key:…` in the log is config parsing, *not* discovery — it
proves nothing. Guide 11 §5 documents this from 2026-10-23, and it was re-learned
the hard way on 2026-11-09.

```bash
# 1. the lidar driver, as PointCloud2 (xfer_format 0). The packaged launch file
#    hardcodes xfer_format 1 for FAST-LIO2, so run the node directly:
CFG=~/livox_ws/install/livox_ros_driver2/share/livox_ros_driver2/config/MID360s_config.json
ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
  -p output_data_type:=0 -p frame_id:=livox_frame \
  -p user_config_path:=$CFG -p cmdline_input_bd_code:=livox0000000001

# 2. localisation only — check this before letting anything plan
ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml nav2:=false

# 3. the whole stack
ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml
```

`nav2:=false` exists because localisation is the part most likely to be wrong,
and debugging it with a planner running is much harder.

**Set the initial pose from the console** (LiveOps' set-initial-pose mode), then
drive the robot 2–3 m by hand and watch `/amcl_pose` covariance **shrink**. If
it grows, stop: the map, the TF, or the scan conversion is wrong, and no goal
will work until that is fixed.

## What will bite first

1. ⚠️ **`base_link → livox_frame` is a placeholder.** `nav.launch.py` guesses
   the lidar 0.25 m above `base_link` with no rotation. Measure it on the real
   backpack. An error here is a constant offset between what the robot sees and
   where it thinks it is — and AMCL absorbs it into a wrong pose rather than
   reporting a failure.
2. ⚠️ **The lidar driver's `xfer_format`.** Surveying runs it as CustomMsg for
   FAST-LIO2; this package needs PointCloud2. If `cloud_to_scan` logs no input,
   check that first.
3. ⚠️ **The height band is in the LIDAR's own frame**, not `base_link`'s —
   `cloud_to_scan` applies no transform. Measured on the real cloud (robot on
   charge, indoors):

   | band (m, lidar frame) | bins populated | nearest / median / farthest |
   |---|---|---|
   | 0.2 … 0.8 | 360 / 360 | 0.37 / 1.18 / 6.77 m |
   | −0.3 … 0.3 | 360 / 360 | 0.33 / 1.14 / 3.20 m |
   | −0.6 … 0.0 | 352 / 360 | 0.39 / 1.26 / 3.52 m |

   The higher band sees nearly twice as far, which suggests the lower ones are
   catching furniture. **What matters is not which looks best but which matches
   the map**: AMCL compares this scan against the slice `pcd_to_floorgrid.py`
   cut, so the two must be the same height above the floor. Set the band from
   the floorgrid's slice and the lidar's mounting height, not from these numbers.
4. **Two bins (82–83°, 0.48 m) are near in every frame** — a 2° sliver to the
   lidar's left, measured while the robot was on charge, so possibly the
   charging cable. Recheck off charge; if it persists it is the mount, and AMCL
   at 120 beams will rarely sample it anyway.
5. ⚠️ **`map-venue` is 86 % unknown and 0.9 % free.** AMCL against a map that
   empty is the single most likely cause of a bad first run. Measure the new
   survey's free-cell fraction *before* trusting any result.
6. **Jetson headroom is unmeasured.** Nav2 + AMCL + the bridge + the video relay
   on 6 cores has never run together. `cloud_to_scan` itself is cheap (1.26 ms
   per frame on a dev machine); the costmaps are not.

## The controller choice, and the measurement behind it

The plan originally specified MPPI. `nav2_quad.yaml` uses **Regulated Pure
Pursuit** instead, for one reason: MPPI has no terminal-approach speed cap and
this robot needs one.

Measured 2026-11-09 (`docs/research-notes/_inbox/2026-11-09-joy-stop-latency.md`):
a forward release takes **738 ms mean, 891 ms worst** to stop, and the first
~180 ms shows no slowing at all. At the design's 0.5 m/s that is **37–45 cm of
travel after the last command**, against a 0.25 m arrival tolerance. Capping
velocity globally would fix it and cost the speed target. RPP's
`approach_velocity_scaling_dist` is the right shape: cruise at 0.5, slow to 0.2
near the goal, where the same 738 ms costs 15 cm and fits.

Revisit MPPI once the stop is characterised well enough to model, or if dynamic
avoidance in clutter proves weak. `collision_monitor` is the hard stop for a
person stepping in, either way.

## What `nav.launch.py` brings up

In chain order. The lidar driver and FAST-LIO2 are **not** launched: run the
driver by hand as in "Running it" above (PointCloud2, `MID360s` config), and
leave FAST-LIO2 off, since it is the surveying tool (guide 13 is the procedure
for both). Nothing here starts them for you.

1. `cloud_to_scan` — `/livox/lidar` to `/scan`.
2. TF: `base_link→livox_level`, `base_link→base_footprint`, and `odom_tf`
   (`odom→base_link`).
3. `map_server` and `amcl` under `lifecycle_manager_localization`. With
   `nav2:=false` the launch stops here.
4. Under `lifecycle_manager_navigation`: `controller_server`, `smoother_server`,
   `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`,
   `velocity_smoother`, and **`collision_monitor` last**.

The velocity chain, topic by topic — the monitor is the only thing that writes
`/cmd_vel`, which the bridge's nav relay reads:

```
controller_server ─┐
                   ├─ cmd_vel_nav ─▶ velocity_smoother ─ cmd_vel_smoothed ─▶ collision_monitor ─ /cmd_vel ─▶ nav relay
behavior_server ───┘                                                           ▲ /front_scan, /back_scan
```

⚠️ Nav2's stock `navigation_launch.py` ends at the smoother and leaves
`behavior_server` (spin / backup) publishing `cmd_vel` straight to the robot, so
the servers are launched explicitly here instead. `tests/test_launch_chain.py`
checks the declared chain. The monitor also stops the robot when either robot
scan goes quiet for `source_timeout`: a dead `/front_scan` means the robot
stands still, not that it walks on blind.

⚠️ **Nothing under Nav2 drives the robot backwards.** Reverse is unmeasured and
the rear costmap is fed only by `/back_scan`, so the `backup` behavior is not
loaded, `bt_navigator` gets the stock trees minus `BackUp`
(`behavior_trees/`, passed by `nav.launch.py`), the velocity smoother's
`min_velocity` x is 0.0 and RPP's `allow_reversing` is false.
`tests/test_behavior_trees.py` pins all four.

## Velocity floors

⚠️ `joy_mapping.stick_for()` jumps **any** smaller non-zero request up to the
first point on its curve, so a controller asking for 0.02 m/s silently gets
0.07, and 0.05 rad/s gets 0.18. RPP has no minimum-velocity parameter, so the
lowest speeds it requests are `min_approach_linear_velocity` and
`regulated_linear_scaling_min_speed` (both must be ≥ 0.07 m/s) and
`rotate_to_heading_angular_vel` (≥ 0.18 rad/s); the behaviour server's
`min_rotational_vel` is held to the same 0.18. The top of each curve (0.64 m/s,
1.04 rad/s) bounds `desired_linear_vel` and the smoother's ceilings.
`tests/test_nav_limits.py` reads the curves from `joy_mapping.py` itself, so
re-measuring them (Task 3) fails the test if a limit now sits below a floor.

## Tests

```bash
python -m pytest tests/ -q      # 46 tests, no ROS 2 required; needs PyYAML
```

They run anywhere: `cloud_to_scan` is a pure function over an `(N, 3)` array and
`rclpy` is imported inside `main()`, never at module scope. Three of the tests
guard failure modes that produce a scan which looks fine in RViz and localises
badly — empty bins reading `0.0`, out-of-range points clamped rather than
dropped, and NaN returns poisoning a bin.
