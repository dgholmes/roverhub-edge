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
/foot_odom/data ───────────────odom_tf──────▶ odom→base_link  (TF, planar)
                                      └─────▶ /odom           (RELIABLE, planar)
                                                  │
                            map_server + Nav2 ────┴──▶ /cmd_vel
```

`odom_tf` is the **only** reader of `/foot_odom/data`. The robot writes it
BEST_EFFORT and on its own clock; Nav2's odometry subscribers are RELIABLE and
never match it. Until 2026-11-10 `controller_server` listened on an `/odom`
nobody published and `bt_navigator` / `velocity_smoother` on that unmatchable
topic, so Nav2's measured speed was zero, always. Now `odom_tf` republishes
`/odom` (RELIABLE, host clock) and every `odom_topic` in the yaml names it;
`tests/test_odom_tf.py` fails if anything else names `/foot_odom/data`.

Both outputs carry **x, y and heading only**. The foot odometry's height, roll
and pitch are dropped: a drifting height moves `base_link` against the
costmaps' height band and silently drops obstacles out of it.

**The TF depends on the pose only.** A bad pose (non-finite, or an all-zero
quaternion) publishes nothing. A bad twist (non-finite) skips `/odom` only —
Nav2's speed is unknown for that sample — and the transform still goes out.
Before `/odom` existed the node never read the twist and the TF worked on the
robot; nobody has looked at what the robot puts in it, so it must never be able
to stop localisation. Each kind of refusal is logged at most every 5 s
(`outputs_for()` in `odom_tf.py`, pinned by `tests/test_odom_tf.py`).
⚠️ The twist is assumed to be in the body frame, as `nav_msgs` specifies —
unverified on the robot, as is whether it is populated at all.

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

# 3. the whole stack -- needs the PLANNING GRID as well
ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml planning_map:=/path/to/planning.yaml

# or both steps through the script, which also starts the driver:
scripts/nav_up.sh <map.yaml>                                   # localisation only
scripts/nav_up.sh --nav2 <map.yaml> --planning-map <planning.yaml>
```

`nav2:=false` exists because localisation is the part most likely to be wrong,
and debugging it with a planner running is much harder.

**Two maps, two jobs.** `map:=` is the survey's high slice; AMCL localises on it
(`map_server`, `/map`). `planning_map:=` is the **planning grid** made by
`tools/map_prep/planning_grid.py` in the root repo: same frame, origin, size and
resolution, but free only along the corridor the robot walked during the survey,
and occupied for everything seen 0.05–0.9 m above the floor, the structure
above, no-go zones and everything outside the geofence. Only the planner sees it
(`planning_map_server`, `/planning_map`). The survey map is 97.7 % unknown —
planning on it with unknown refused plans nothing. ⚠️ **With Nav2 on (the
default) and no planning map, the launch fails before any node starts**; it never
falls back to the localisation map.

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
   survey's free-cell fraction *before* trusting any result. Since the planner
   no longer plans through unknown space, a sparse map also limits where a
   goal can be placed at all: a refused goal there is the map, not a bug.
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
3. `map_server` (`/map`) and `amcl` under `lifecycle_manager_localization`.
   With `nav2:=false` the launch stops here.
4. Under `lifecycle_manager_navigation`: `planning_map_server` (`/planning_map`,
   first, so the grid is up before anything plans), `controller_server`, `smoother_server`,
   `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`,
   `velocity_smoother`, and **`collision_monitor` last**.

The velocity chain, topic by topic — the monitor is the only thing that writes
`/cmd_vel`, which the bridge's nav relay reads:

```
controller_server ─┐
                   ├─ cmd_vel_nav ─▶ velocity_smoother ─ cmd_vel_smoothed ─▶ collision_monitor ─ /cmd_vel ─▶ nav relay
behavior_server ───┘                                                           ▲ /front_scan_now, /back_scan_now
```

⚠️ Nav2's stock `navigation_launch.py` ends at the smoother and leaves
`behavior_server` (spin / backup) publishing `cmd_vel` straight to the robot, so
the servers are launched explicitly here instead. `tests/test_launch_chain.py`
checks the declared chain.

⚠️ **The monitor does NOT stop the robot when a scan goes quiet.** In Humble a
source older than `source_timeout` is ignored and velocity keeps passing
through, blind on that side. The stop for a dead scan is `robot_bridge`'s drive
gate (`nav_supervisor.py`), not this package.

## Stop and slow-down zones, footprint, unknown space

All in `config/nav2_quad.yaml`, derived from the body (0.65 × 0.35 m, `base_link`
at its centre) and the measured stop (worst 891 ms after the last command: 0.45 m
of coast at 0.5 m/s, 0.18 m at 0.2 m/s). `tests/test_footprint_and_zones.py`
recomputes every relationship from the yaml.

| | x (m) | y (m) | why |
|---|---|---|---|
| `stop_zone` (stop) | −0.45 … +0.95 | ±0.30 | front ≥ nose 0.325 + coast 0.45 + margin; rear = tail + margin (a turn in place sweeps it); narrower than a 0.9 m doorway |
| `slow_zone` (×0.4) | −0.45 … +1.50 | ±0.45 | front ≥ stop front 0.95 + 0.4455 covered while slowing = 1.3955, plus 0.10 m margin; 0.5 → 0.2 m/s, still above the joystick floors |

⚠️ **Known cost:** an obstacle within 0.95 m straight ahead of the centre stops
the robot, and because `stop` zeroes rotation too it cannot turn away by
itself — the operator takes control. The flanks beside the body are outside both
73.8° scan cones, so the zones are blind there.

- **Footprint.** The local costmap uses the 0.65 × 0.35 m polygon (what RPP and
  the spin recovery check); the global costmap a 0.37 m circle, the polygon's
  circumscribed radius, so a planned path always leaves room to turn in place.
- **Inflation** 0.8 m, `cost_scaling_factor` 2.5, in both. The graded band runs
  from the inscribed radius to 0.8 m from an obstacle: 0.625 m beyond the
  flanks and 0.475 m beyond the nose locally, 0.43 m beyond the global circle.
  (It was 0.20 m before 2026-11-10, while the comment said 0.55.) RPP's
  `inflation_cost_scaling_factor` must equal the local factor and is pinned.
- **Unknown space is not planned through** (`allow_unknown: false`, with
  `track_unknown_space: true`), and the planner plans on the planning grid, not
  the survey map. Its free cells are only the corridor the robot walked, so
  unknown means never walked — and the lidar cannot see a drop.
- ⚠️ **The global costmap has no live obstacle layer** (`static_layer` +
  `inflation_layer` only). It had two faults: its clearing rays turned the
  static map's unknown cells free (a `/scan` ray passing over a stairwell
  cleared it), and its only source was a torso-height scan, which says nothing
  about what a dog trips over. **Cost:** the planner no longer routes around
  something new. The local costmap, RPP and the collision monitor still stop
  for it, and the goal then fails for lack of progress. A live 3-D obstacle
  layer returns in the next work step.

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
python -m pytest tests/ -q      # 135 tests, no ROS 2 required; needs PyYAML
```

They run anywhere: `cloud_to_scan` is a pure function over an `(N, 3)` array,
`odom_tf`'s helpers and `launch_checks` are plain Python,
and `rclpy` is imported inside `main()`, never at module scope. Three of the tests
guard failure modes that produce a scan which looks fine in RViz and localises
badly — empty bins reading `0.0`, out-of-range points clamped rather than
dropped, and NaN returns poisoning a bin.
