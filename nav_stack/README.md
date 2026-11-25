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

**Distance is scaled, heading is not (2026-11-16).** The foot odometry counts
distance ~10 % short and turns right (×1.104 and ×1.091 against FAST-LIO2 on
both 2026-11-09 survey bags, `localiser/fit_lidar_offset.py`). `odom_tf`
multiplies every translation step, and the linear twist, by `distance_scale`;
`nav.launch.py` passes `odom_distance_scale`, default 1.10 (guide 15 §4.3).
The first pose goes out unchanged, and 1.0 is the old output bit for bit.
⚠️ `/odom`'s twist is also the bridge's measured speed (`joy_trim.py`), so
under Nav2 the robot now walks ~9 % slower over the ground for the same asked
speed — at the asked speed, by FAST-LIO2's measure.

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

# 3. the whole stack -- needs the PLANNING GRID as well. The obstacle cloud
#    (live obstacles in both costmaps) is on by default; obstacle_cloud:=false
#    runs the planner on the grid alone
ros2 launch nav_stack nav.launch.py map:=/path/to/map.yaml planning_map:=/path/to/planning.yaml

# or both steps through the script, which also starts the driver:
scripts/nav_up.sh <map.yaml>                                   # localisation only
scripts/nav_up.sh --nav2 <map.yaml> --planning-map <planning.yaml>
scripts/nav_up.sh --nav2 <map.yaml> --planning-map <planning.yaml> --no-obstacle-cloud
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

1. ⚠️ **`base_link → livox_level` is half measured.** `nav.launch.py`
   puts the lidar 0.234 m ahead of and 0.015 m left of `base_link`, no
   rotation (launch arguments `lidar_x`, `lidar_y`, `lidar_z`, defaults 0.234,
   0.015, 0.25). x and y were **measured** on 2026-11-13 with
   `localiser/fit_lidar_offset.py` (guide 15 §4.2); they were 0, 0 before, and
   that cost up to ~0.4 m between odometry and the scan after an on-the-spot
   turn. z (0.25) is still a **placeholder**: tape it. Re-measure all of it
   whenever the backpack mount moves. An error here is an offset between what
   the robot sees and where it thinks it is that AMCL absorbs into a wrong
   pose rather than reports. The bridge's scan matcher reads this transform
   from TF to turn a match for the scan into a pose of `base_link`. The
   lidar's tilt is `cloud_to_scan`'s `floor_slope_x`/`_y` in `nav2_quad.yaml`,
   re-measured whenever the mount changes.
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

0. Before any node: the tf2 version check, the planning-map check, and — with
   the obstacle cloud on — the two generated files in `~/.cache/roverhub/nav_stack`
   (`$ROVERHUB_NAV_CACHE` overrides): `obstacle_cloud.rendered.yaml` and
   `planning_map/<name>.unknown-occupied.{yaml,pgm}`; with reverse or strafe
   on, a third, `controller_tight.rendered.yaml` (the tight-space controller,
   2026-11-24, below). A failure in any of them refuses the launch with
   nothing started.
1. `cloud_to_scan` — `/livox/lidar` to `/scan` (and `/obstacle_cloud` with the
   obstacle cloud on, the default under Nav2).
2. TF: `base_link→livox_level`, `base_link→base_footprint`, and `odom_tf`
   (`odom→base_link`).
3. `map_server` (`/map`) and `amcl` under `lifecycle_manager_localization`.
   With `nav2:=false` the launch stops here.
4. Under `lifecycle_manager_navigation`: `planning_map_server` (`/planning_map`,
   first, so the grid is up before anything plans; with the obstacle cloud on
   it serves the unknown-as-occupied copy), `controller_server`, `smoother_server`,
   `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`,
   `velocity_smoother`, and **`collision_monitor` last**. Beside them, not
   lifecycle-managed, `speed_cap` (2026-11-24, below).

The velocity chain, topic by topic — the monitor is the only thing that writes
`/cmd_vel`, which the bridge's nav relay reads:

```
controller_server ─┐
                   ├─ cmd_vel_nav ─▶ velocity_smoother ─ cmd_vel_smoothed ─▶ collision_monitor ─ /cmd_vel ─▶ nav relay
behavior_server ───┘                                                           ▲ /front_scan_now, /back_scan_now
        ▲ /speed_limit (a cap MPPI plans under, not a velocity)
speed_cap ◀── /front_scan_now, /back_scan_now
```

⚠️ Nav2's stock `navigation_launch.py` ends at the smoother and leaves
`behavior_server` (spin / backup) publishing `cmd_vel` straight to the robot, so
the servers are launched explicitly here instead. `tests/test_launch_chain.py`
checks the declared chain.

⚠️ **The monitor does NOT stop the robot when a scan goes quiet.** In Humble a
source older than `source_timeout` is ignored and velocity keeps passing
through, blind on that side. The stop for a dead scan is `robot_bridge`'s drive
gate (`nav_supervisor.py`), not this package.

## Collision monitor, footprint, inflation, unknown space

All in `config/nav2_quad.yaml`, derived from the body (0.76 × 0.372 m, Dobot's
spec for the standing point-leg robot, `base_link` at its centre) and the
measured stop (worst 891 ms after the last command: 0.45 m of coast at 0.5 m/s,
0.18 m at 0.2 m/s). `tests/test_footprint_and_zones.py` recomputes every
relationship from the yaml.

| | shape | why |
|---|---|---|
| `footprint_approach` (approach) | the body, from `/local_costmap/published_footprint`, projected along the commanded motion (turn included) for 1.2 s in 0.05 s steps | 1.2 s ≥ worst stop 0.891 s + 0.25 s; at 0.5 m/s it looks 0.6 m past the nose. Scales the velocity by time-to-collision / 1.2 |
| `speed_cap` (40 %, not in the monitor since 2026-11-24) | x −0.45 … +1.50, y ±0.25 in `base_link` (±0.45 until 2026-11-24: corridor walls swayed in and out of it); ≥ 4 points of both scans, lifted after 1.0 s clear | front ≥ approach reach at cruise 0.98 + 0.4455 covered while slowing = 1.4255, plus 0.07 m margin; MPPI's vx_max 0.5 → 0.2 m/s and wz_max 1.0 → 0.4 rad/s, still above the joystick floors |
| source `side` (only with `strafe:=true`, 2026-11-24, `config/strafe.yaml`) | `/obstacle_cloud` as a `pointcloud` source, heights −1.0 … 2.0 in `base_link` (the band is −0.15 … 0.70 there, already cut): all round the body within 1.7 m | the scans are 74° cones fore and aft, so without it nothing stops a sideways step. Humble has no per-polygon sources, so the approach acts on it for every motion. It does not see low things beside the body (lowest beam 7° down: nothing under ~0.5 m at 0.5 m out). Not widened into the speed cap: at vy_max 0.25 the worst stop coasts 0.195 m, inside the approach's 0.30 m reach |

**The slow zone is a speed cap now (2026-11-24).** It was the monitor's
`slow_zone`, a ×0.4 on the velocity AFTER the controller. Measured 2026-11-24
13:41, Pictlab, rover-jetson: with an object in a corridor MPPI asked ~0.1 m/s
for 25 s, ×0.4 made it ~0.04, the bridge dropped 397 of 556 ticks as under
`joy_trim.NAV_FORWARD_MIN_MPS` (0.055), the robot stood still and Nav2 reported
"Failed to make progress". `nav_stack/speed_cap.py` reads the same two scans and
publishes `nav2_msgs/SpeedLimit` (percentage 40 while ≥ 4 points are inside the
same rectangle or a scan is silent > 1 s; 0.0, Nav2's "no limit", once it has
been clear 1 s) on `/speed_limit`, on change and every second.
`controller_server` reads it (`speed_limit_topic`), and Humble 1.1.20's MPPI
`setSpeedLimit` scales vx_max, vx_min, vy_max and wz_max by that ratio — so
MPPI plans under 0.2 m/s and its ~0.1 m/s ask reaches the bridge unscaled and
steps. Under `controller:=rpp` it scales `desired_linear_vel` only. The shape's
one copy is `speed_cap.points` in `nav2_quad.yaml`; the node also draws it on
`/slow_zone`, so RViz and `nav_check.sh` still find that topic.
⚠️ The cap reaches the robot ~0.13 m later at cruise than the ×0.4 did (MPPI's
next cycle, then the velocity smoother's 1.0 m/s² deceleration, 0.5 → 0.2 in
0.3 s), more than the front's 0.07 m margin. The approach does not depend on
it; whether the front should grow to ~1.65 m is open.

Until 2026-11-12 a `stop_zone` rectangle (−0.45 … +0.95, ±0.24) stood where
`footprint_approach` is. A stop zeroes rotation too, so a desk corner inside it
froze the robot where it could have steered away; the spin recovery was blocked
as well and Nav2 aborted "failed to make progress". The approach acts only on
motion that would reach an obstacle, so turning away from a corner is not
slowed.

⚠️ **Known costs.**

- On its own, the approach slows the robot in proportion to the gap, so it
  creeps up to whatever is ahead, and `joy_mapping` would lift the last asks
  under 0.07 m/s to 0.07. Since 2026-11-23 the bridge drops a Nav2 forward ask
  under `joy_trim.NAV_FORWARD_MIN_MPS` (0.055 m/s) instead, so stepping ends
  with the body 0.055 × 1.2 = 0.066 m short — more than the worst coast from
  the floor, 0.07 × 0.891 = 0.062 m. Unmeasured on the robot.
- The `touch_zone` stop box that did that job until then (x +0.38 … +0.50,
  y ±0.15) is gone: a stop freezes turning too, and on 2026-11-23 it held the
  robot nose to a pillar until an operator took over.
- The bridge's drop applies to any small forward ask. Until 2026-11-24 the
  slow zone's ×0.4 turned every ask under 0.14 m/s into one it dropped; the
  speed cap above replaced it for that reason. MPPI can still ask under 0.055
  on its own. The closed-loop summary in the bridge journal counts those ticks
  per walk.
- "Failed to make progress" is `progress_checker`: 0.3 m within 20 s, straight
  line only. That needs 0.015 m/s on average — a quarter of the bridge's drop;
  the floor 0.07 m/s covers it in 4.3 s, the corridor's 0.1 m/s in 3 s. So any
  creep that steps is progress; a robot the approach has stopped short of
  something is not, and the tree waits 5 s and replans from where it stands
  (up to 6 rounds). `tests/test_speed_cap.py` pins it.
- If `/local_costmap/published_footprint` never reaches the monitor, the
  approach polygon stays empty and acts on nothing; `scripts/nav_check.sh`
  checks that the monitor reads it.
- The flanks beside the body are outside both 73.8° scan cones, so the monitor
  is blind there.

- **Footprint.** Both costmaps use the 0.76 × 0.372 m polygon (what RPP, the
  spin recovery and `footprint_approach` check); the global one pads it 2.5 cm.
  It was 0.65 × 0.35 m until 2026-11-12. Until 2026-11-11 the global costmap
  used a 0.37 m circle, which left 1.9 m² of the office's 135.6 m² plannable;
  a path no longer promises room to turn on it.
- **Inflation, global (the planner's)** 1.0 m, `cost_scaling_factor` 6.0
  (0.8 / 2.5 until 2026-11-12). The steep slope matters in the office's
  0.6–0.8 m aisles, where no cell is more than about 0.35 m from a desk.
  Stepping 0.1 m off the edge saves more than a cell of NavFn travel, so routes
  take the middle.
  - Offline on that day's costmaps, goal 4 went from 35 % to 30 % of its length
    within 0.3 m of a desk, against a 29 % floor that the aisles allow.
  - The cost is ~2 at the 1.0 m edge. The band starts at 0.211 m (the padded
    half-width).
- **Inflation, local (the controller's)** 0.55 m, `cost_scaling_factor` 10.0
  since 2026-11-25 (1.0 / 6.0, the global values, until then). On the
  2026-11-25 Pictlab run the real gaps were 1.18 m and 1.30 m, and the wide
  field put cost on every cell of both, so MPPI strafed to centre itself. Now
  the middle of such a gap costs nothing to the controller, while the planner
  still centres the route. The band starts at 0.196 m (half-width plus
  Humble's default 0.01 m padding): ~147 at 0.25 m, ~54 at 0.35, ~20 at 0.45,
  ~7 at the edge.
  - RPP's `inflation_cost_scaling_factor` must equal the **local** factor
    (10.0) and is pinned.
- **Planner: NavFn.** Smac 2D was tried offline on 2026-11-12 and rejected. It
  centred routes no better than NavFn with this inflation. It also refuses a
  start inside the inscribed radius, which is where this robot stands after a
  stop in a narrow aisle; NavFn clears the robot's own cell.
- **Unknown space is not planned through** (`allow_unknown: false`, with
  `track_unknown_space: true`), and the planner plans on the planning grid, not
  the survey map. Its free cells are only the corridor the robot walked, so
  unknown means never walked — and the lidar cannot see a drop. With the
  obstacle cloud on (the default under Nav2) the grid reaches the planner with
  unknown already turned **occupied** (next section), so the refusal now comes
  from the grid itself; `allow_unknown: false` stays as the guard when the
  obstacle cloud is off.
- **The global costmap's live layers** come from `config/obstacle_cloud.yaml`,
  so they exist only with the obstacle cloud on. `nav2_quad.yaml` alone
  (`obstacle_cloud:=false`) is `static_layer` + `inflation_layer`: the planner
  cannot route round anything new, and the local costmap, RPP and the collision
  monitor stop for it until the goal fails for lack of progress. See the next
  section for what the live layers are, and why the fault that removed the old
  one (its clearing turned unknown free) cannot recur.

⚠️ **By default nothing under Nav2 drives the robot backwards or sideways.**
The rear costmap is fed only by `/back_scan`, so the `backup` behavior is not
loaded, `bt_navigator` gets the stock trees minus `BackUp`
(`behavior_trees/`, passed by `nav.launch.py`), the velocity smoother's
`min_velocity` x is 0.0 and RPP's `allow_reversing` is false.
`tests/test_behavior_trees.py` pins all four. Two opt-in moves exist, each its
own overlay, off unless switched on; they combine. **Since 2026-11-24 they are
the tight-space controller's, not every walk's** (next section):

| move | switch | what it loads | refused when |
|---|---|---|---|
| reverse (2026-11-19), up to 0.12 m/s, to back out of a spot it cannot turn in | `reverse:=true` / `NAV_REVERSE=true` | `config/reverse.yaml`: `FollowPathTight.vx_min` −0.12 and, since 2026-11-25, its `PreferForwardCritic.cost_weight` 20.0 (reverse last: the rear is blind), smoother floor x −0.12 | `controller:=rpp`: reverse is the MPPI tight controller's, and RPP never backs up |
| strafe (2026-11-24), sideways up to 0.25 m/s, for tight spots | `strafe:=true` / `NAV_STRAFE=true` | `config/strafe.yaml`: `FollowPathTight` `Omni`, `vy_max` 0.25, `vy_std` 0.06 (0.1 until 2026-11-25), `PathAngleCritic.max_angle_to_furthest` 0.46; smoother y limits; the collision monitor's `side` source (`/obstacle_cloud`, table above) | `controller:=rpp`, or the obstacle cloud off (`obstacle_cloud:=false`, `nav2:=false`): the side source would have nothing to read |
| both | both | the smoother's floor becomes `config/reverse_strafe.yaml`, [−0.12, −0.25, −1.0]: a list in a later file replaces the earlier one whole, so reverse.yaml after strafe.yaml would clamp sideways to 0 | as strafe |

`nav.log` says `reverse ON/OFF`, `strafe ON/OFF` and `controllers ...`;
`scripts/nav_check.sh` reports all three, and with strafe on checks the side
source is configured and subscribed. The sideways measurements and the walks to
repeat are guide 15 §7.7. `tests/test_strafe.py` pins the switch and every
number against the 2026-11-24 measurement; `tests/test_controller_param_order.py`
the files each node loads in every combination.

### The tight-space controller, FollowPathTight (2026-11-24)

**Why.** The 2026-11-24 19:34 Pictlab walk (rover-jetson, `NAV_REVERSE=true`
and `NAV_STRAFE=true`, both moves in the one controller) completed all 7
waypoints with no takeover in 2:15, the best of the day, but MPPI used the moves
for cruising: a sideways ask on **33-68 %** of every leg, the heading 16-47°
off the direction of motion on average (p90 up to 103°, i.e. partly backwards),
**17 s of reverse** with nothing tight in the way, a turnaround at a waypoint
done by backing and sidestepping, and an S-shaped ±0.2 m snake in the corridor
(13 left/right switches on a 9 m leg). `PreferForwardCritic` and the narrower
`PathAngleCritic` did not stop it. The robot sees best forwards (the lidar
pitched nose-down, the long front scan), so crabbing is also the less safe way
to walk. Evidence: `docs/research-notes/_inbox/2026-11-24-pictlab-sideways-on-completes-but-crabs.png`
(root repo).

**What.** With reverse or strafe on, `controller_server` loads **two** MPPI
controllers (`controller_plugins: [FollowPath, FollowPathTight]`):

| controller | what it is | used |
|---|---|---|
| `FollowPath` | `config/controller_mppi.yaml` exactly: `DiffDrive`, `vx_min` 0, `vy_max` 0, whatever the switches | every walk, by default |
| `FollowPathTight` | a copy of `FollowPath`, rendered at launch into `~/.cache/roverhub/nav_stack/controller_tight.rendered.yaml` (`nav_stack/tight_controller.py`, so a retune of MPPI reaches both), then `reverse.yaml` / `strafe.yaml` on top | when the bridge selects it: tight spots, and its stuck-recovery walks |

With both off there is one controller, `FollowPath`, exactly as before.

**How it is chosen.** Both behaviour trees put a `ControllerSelector` before
`FollowPath` in their `PipelineSequence`: it reads **`/controller_selector`**
(`std_msgs/String`, `FollowPath` or `FollowPathTight`), defaults to `FollowPath`
when nothing was ever received, and `FollowPath`'s `controller_id` is its
output. The bridge publishes it; it also names `FollowPathTight` as
`controller_id` in the `FollowPath` action goals of its stuck-recovery walks.
Read from Nav2 1.1.20's source (`follow_path_action.cpp`,
`controller_selector_node.cpp`, `controller_server.cpp` at tag 1.1.20; the
installed headers on rover-jetson match, and `bt_navigator`'s default
`plugin_lib_names` there includes `nav2_controller_selector_bt_node`):

- **QoS.** The selector subscribes `KeepLast(1)`, **`RELIABLE`,
  `TRANSIENT_LOCAL`**. A `VOLATILE` or `BEST_EFFORT` publisher does not match
  and is never heard (no error anywhere). By hand:
  `ros2 topic pub -1 -w 2 --qos-reliability reliable --qos-durability transient_local /controller_selector std_msgs/msg/String "{data: FollowPathTight}"`.
- **Mid-goal.** The pipeline re-ticks the selector before `FollowPath` every BT
  cycle (10 ms). When the value changes, Humble's `FollowPath` sends the
  controller server a new goal with the same path; the server takes it as a
  preemption, switches its controller and hands it the path. The robot does
  not stop, and the progress checker is not reset. MPPI resets the incoming
  controller's optimizer if it has not run for `reset_period` (1 s). The speed
  cap reaches both: the server hands `/speed_limit` to every loaded controller.
- **It persists.** The tree is loaded once, so the last value received holds for
  the next goal too: the bridge sets `FollowPath` back when it leaves the tight
  spot.
- **An unknown name** (`FollowPathTight` with both switches off) makes the
  server abort the follow ("invalid controller"); the tree treats that as a
  failed follow (wait 5 s, plan again) until the goal aborts. Publish
  `FollowPathTight` only when `controller_plugins` has it. Also: with two
  controllers loaded, a `FollowPath` action goal with an **empty**
  `controller_id` is refused, so name it.

`scripts/nav_check.sh` reports the controller plugins, FAILs a `FollowPath`
that is not `DiffDrive` with `vx_min` ≥ 0, and, with `FollowPathTight` loaded,
checks the trees subscribe to `/controller_selector` and every publisher offers
`RELIABLE TRANSIENT_LOCAL`. `tests/test_tight_controller.py` pins the contract.

## The obstacle cloud (on by default with Nav2, since 2026-11-11)

```bash
# on: the default whenever Nav2 runs (obstacle_cloud:=auto)
ros2 launch nav_stack nav.launch.py map:=<map.yaml> planning_map:=<planning.yaml>
# off: nav2_quad.yaml alone, the planning grid served as it is
ros2 launch nav_stack nav.launch.py map:=<map.yaml> planning_map:=<planning.yaml> obstacle_cloud:=false
```

**What it is.** Without it the local costmap marks only from `/scan` (a slice
1.2–2.0 m above the floor) and the robot's two narrow near-field scans, and the
global costmap marks nothing at all. Nothing marks between the floor and 1.2 m
elsewhere, so a chair or a box can be invisible to the controller, and the
planner never routes round anything. With the obstacle cloud on,
`cloud_to_scan` also cuts **0.05–0.9 m above the floor** out of the cloud it has
already levelled for `/scan`, keeps one point per 5 cm voxel, caps the result at
3000 points, and publishes it on `/obstacle_cloud` (frame `livox_level`, stamped
on receipt with the Jetson's clock, exactly like `/scan`). A separate
`VoxelLayer`, `low_obstacle_layer`, marks and clears from it in **both**
costmaps, and the global costmap also takes the robot's two near-field scans
(`scan_obstacle_layer`).

**The planner now routes round what it sees (2026-11-11).** The global costmap
is `static_layer` → `scan_obstacle_layer` → `low_obstacle_layer` →
`inflation_layer`. **Since 2026-11-19 the tree keeps the route**: it
plans once per goal (`GoalUpdatedController`), and again after
following fails, when RPP stops for something on the path; it then waits 5 s
and plans from where it stands. **Since 2026-11-25 it also replans when the
bridge asks**: the nav relay re-sends the active goal, freshly stamped, on
`/goal_update` when a new lethal mark blocks the route 0.3–3.0 m ahead, and a
`GoalUpdater` around the `GoalUpdatedController` turns that into a new plan
from where the robot stands, without stopping (the tree's comment, item 7,
has the mechanism and the stamp rule). It smooths each new path and no longer spins
in recovery. (`IsPathValid` was tried first and replanned about once a
second: this Humble build's check counts the 0.21 m inscribed band as
blocked, and the office aisles keep live marks inside it.) Since the same day the obstacle cloud's marks **expire**
(`obstacle_memory`, the spatio-temporal voxel layer: 5 s local, 10 s global),
because the voxel layer's marks never cleared over open floor (guide 15 §7.5).
The paragraph below describes the tree before that change. It replanned at 1 Hz *while* it followed
(`PipelineSequence` re-ticks the `RateController`-wrapped `ComputePathToPose`
while `FollowPath` runs), both share `{path}`, and Humble's `FollowPath` sends
the controller a new goal whenever `{path}` changes — so a path bent round a new
box replaces the old one mid-walk. The behaviour tree needed no change for this.
The global costmap updates at 2 Hz (was 1), so a new obstacle reaches a new
path within ~1.5 s: it is marked from 3.0 m (front scan) or 1.7 m (cloud), and
RPP's collision check looks ~0.9 m ahead, which leaves about 4 s at 0.5 m/s for
what the front scan sees — but only ~1.6 s for a low box that only the cloud
sees, which is about one replan. Expect some of those to end in a stop and a
retry rather than a smooth bend.
If RPP or the collision monitor stops first anyway, `FollowPath` fails, the
tree clears the local costmap and retries, and the 6-round recovery loop
follows — not an immediate abort.

- *Why the near-field scans too:* the collision monitor stops on them and RPP's
  costmap holds them; a planner that cannot see what the controller stops for
  keeps planning straight through it. They are a 2-D `ObstacleLayer` of their
  own (planar scans, `z = 0`), separate so that their rays at body-centre height
  can never clear a low box the cloud is holding, and vice versa.
- *Why not `/scan`:* 1.2–2.0 m above the floor — people's heads and walls the
  grid already has. It would add only people, and nothing a dog walks into.
- *Why a voxel layer globally too:* as locally (below) — a low box seen from
  afar must stay in the plan as the robot closes in and loses sight of it, or
  the path would swing back through it every replan.

**Why the unknown-cell fault cannot recur.** The live layer was taken out of
the global costmap on the morning of 2026-11-11 because layers combine by
maximum, *except* that a master cell holding `NO_INFORMATION` is overwritten by
whatever a layer says — `FREE` included — and a clearing ray is `FREE` in its
layer's grid. On the planning grid, unknown means never walked (maybe a
stairwell), so a ray passing over it made it plannable and `allow_unknown: false`
had nothing left to refuse. Now, with the obstacle cloud on, `nav.launch.py`
writes a copy of the planning grid with every unknown cell turned **occupied**
(`nav_stack/unknown_as_occupied.py`, following map_server's own pixel rules for
the yaml's `mode`, `negate` and thresholds; trinary, raw and scale are
supported, PGM only — anything else refuses the launch) and points
`planning_map_server` at it. The master grid then has no unknown cell, and
maximum can only add cost. AMCL's `/map` and the source files are untouched.
A Humble-native alternative exists — set the costmap's `unknown_cost_value` to
a value the map never holds, so unknown falls through to `>= lethal` — but it
rests on an unsigned-char cast and the order of three comparisons inside
`StaticLayer::interpretValue`, and is invisible in the yaml; the file is
explicit and testable here.

**What that costs.** Never-walked space is now lethal and inflated like a wall,
so the robot's centre stays at least 0.20 m (the padded half-width) inside the
walked corridor — before, its body could overhang unknown space by that much.
On the office survey-2 grid that is 82.7 → 79.6 m² plannable (largest piece
79.9 → 78.3 m²). A goal tapped within ~0.2 m of the walked edge now plans to a
point up to `tolerance` (0.25 m) away, or is refused.

**One number to change.** Every derived height in the costmaps (each cloud
layer's `origin_z` and `min/max_obstacle_height`, on the layer and on its
source — twelve numbers across the two costmaps) is **rendered at launch** from
`base_link_height` (`nav_stack/obstacle_overlay.py`); writing one into
`config/obstacle_cloud.yaml` refuses the launch. The launch also refuses a
`base_link_height` / `lidar_z` pair whose voxel column cannot hold both the band
and the lidar, or a source range short of the farthest published point.

**Why this path, and not Nav2 reading `/livox/lidar` directly.** The direct path
is all C++, but it needs a `base_link → livox_frame` transform with the pitch,
and it needs the driver's stamps on the Jetson's clock: a costmap source drops
every cloud TF cannot resolve, and the driver's stamps against this host's clock
are unmeasured (PTP is not configured; `nav_check.sh` now prints the offset). It
would also deliver a second full copy of every ~20k-point cloud to
`controller_server` and transform all of it, 10 times a second. Reusing
`cloud_to_scan` costs one mask, one hypot and one sort of the in-band points per
cloud — measured on the dev machine: 0.27 ms for `obstacle_points` on 20k points,
2.28 ms for level + scan + obstacles against 1.63 ms for the scan alone (the
Jetson will be slower) — and the costmap then receives at most 3000 points,
already in a frame TF resolves the same way as `/scan`. The price: it is Python,
it shares a process (and its deafness and respawns) with `/scan`, so the two stop
together — which the bridge's scan-freshness gate already turns into a stop —
and the levelling is the fixed `floor_slope_x`, not the live posture.

**Why a separate voxel layer.** Each obstacle layer clears only its own marks:
inside `obstacle_layer`, `/scan`'s torso-height rays would clear a chair seat
every update. And the lidar cannot see a low object once it is close, so a 2-D
layer would erase a box as the robot approached it (rays to farther points pass
over it). A voxel is cleared only by a ray that passes *through* it, so
something seen from afar stays marked as the robot closes in. The cost: an
object removed while out of view stays marked — locally until it leaves the
6 m window, and **globally until a ray passes through it or the costmap is
cleared**, because the global costmap does not roll. That fails towards
stopping locally and towards a detour globally; when a stale mark blocks the
only way through, planning fails and the tree's recovery clears the global
costmap (`ClearEntireCostmap`), which drops every live mark and re-applies the
grid.

**The robot's own body is cropped as a box in `base_link` (2026-11-16).** Since
the lidar's mount was measured (0.234 m ahead of `base_link`) a circle round the
lidar cannot keep the body out without blinding the nose: the tail corners are
0.65 m behind the lidar, the nose 0.15 m ahead. So `cloud_to_scan` drops every
point inside the local costmap's footprint grown by `body_padding` (0.05 m),
moved into `livox_level` by the launch's `lidar_x` / `lidar_y` — the same
arguments as the static transform, so the crop follows the mount.
`obstacle_overlay.py` renders the box (`body_x_min` … `body_y_max`) from the
footprint at launch; the overlay may not write it. `obstacle_range_min` is now
0.15 m, the lidar's housing only (was 0.45, which stood in for the body).
`tests/test_obstacle_cloud.py` fills the padded outline with points at every
band height and requires none to be published, for the measured mount and for
three others.

**⚠️ The lidar is lower than first assumed, so the band is cut against a floor
fitted in every cloud (2026-11-11).** The office survey's FAST-LIO2 track,
against the fitted floor plane, put the lidar **0.445 m** above the floor on
average over 134 m of walking, and 0.59 m at the start — not the 0.75 m these
files assumed. At 0.45 m the old band (−0.70…0.15 in `livox_level`) held the
floor itself, and the lowest beam (7° plus the ~5° nose-down mount) reaches the
floor from ~2.0 m, inside the old 2.5 m range: the old configuration marks 116
floor points per cloud on a synthetic flat floor at that height
(`tests/test_floor_estimate.py`'s scene), in both costmaps. Three changes:

- **The floor is fitted per cloud** (`cloud_to_scan.estimate_floor`). Each
  0.5 m column 1–8 m out contributes its lowest *patch* — its points within
  4 cm of its lowest, which must be flat in two directions; a wall's lowest
  returns form a line and are refused, which is how a walls-only room once
  fitted a "floor" 0.27 m below the lidar. A plane is found among the patches by
  seeded RANSAC and refitted. It is refused when fewer than half the patches
  agree, when more than a fifth lie below it (the floor is the lowest surface),
  when its residual slope exceeds 0.2 (11° of pitch or roll beyond the
  levelling), or when it is more than 0.25 m from the configured floor. The band
  is cut against it, and the published z is re-expressed as if that floor were
  at the configured height — so the costmaps' windows, rendered from the
  configuration, agree with the cloud whatever the lidar's height or the body's
  pitch was in that cloud.
- **A cloud with no fittable floor** reuses the last floor fitted within
  `floor_hold_s` (0.5 s), and only then falls back to the configured height.
- **The configured height is the survey's**: `base_link_height: 0.20` =
  0.45 (⚠️ *from survey track, 2026-11-11, to be tape-measured*) − `lidar_z`
  0.25. **`obstacle_range_max` is 1.7 m**: the floor appears at 1.96 m for that
  height and the walking tilt, so the fallback cannot see floor either unless
  the body pitches ~1.5° beyond the mount's tilt.

On synthetic Mid-360 clouds (20,000 rays, 2 cm range noise, rooms from
4 × 1.6 m to 20 × 16 m, lidar 0.40–0.65 m up, total nose-down tilt 3–14°,
750 scenes): every fitted floor's height was within 0.057 m (p95 0.017 m), no
walls-only cloud produced a floor, and a 0.3 m box at 1.5 m was always marked
when the lidar could see it at all. The fallback still marked floor in the
smallest rooms (4 × 1.6 and 6 × 2.4 m), where too little floor is in view to
fit, with the body pitched ≥ 4° beyond the mount (or the lidar 4.5 cm below
the configured height). Cost: +1.1 ms per 20k-point cloud on the dev machine
(level + scan + obstacles 1.2 → 2.3 ms median; the scan alone 0.75 ms). The
Jetson will be several times slower.

**The height arithmetic** (`config/obstacle_cloud.yaml` spells it out,
`nav_stack/obstacle_overlay.py` renders it, and `tests/test_obstacle_cloud.py`
recomputes it). `odom_tf` publishes `odom → base_link` with z = 0, and AMCL's
`map → odom` is planar too, so in both costmaps' frames the floor is at
`−base_link_height`. `base_link` is the **body centre**; its height and
`lidar_z` are both unmeasured, but only their sum, the lidar height, matters
here. The band is −0.15…0.70 m in `odom`/`map` and −0.40…0.45 m in
`livox_level`. With the floor fitted, a wrong configured height costs little:
it decides the fallback, where the floor search looks, and the range limit.
If it is too HIGH, a fallback cloud can mark floor once the floor is in range —
**in the global costmap too**, where a phantom bends or refuses every plan near
it until the tree clears the costmap.

**What it sees.** The lidar's lowest beam is 7° below its own horizon, and the
mount is tilted nose-down (≈5.3° standing, 5.9° walking — that is what a
positive `floor_slope_x` means), so the view depends on direction. With the
lidar 0.45 m up:

| direction | lowest beam | lowest thing seen at 1 / 1.5 / 1.7 m | floor first seen |
|---|---|---|---|
| ahead | ~12.3° down | 0.23 / 0.12 / 0.08 m | ~2.1 m |
| sideways | ~7° down | 0.33 / 0.27 / 0.24 m | ~3.7 m |
| behind | ~1.7° down | 0.42 / 0.41 / 0.40 m | ~15 m |

So: a box 0.3 m tall is seen from 1.7 m ahead (the range limit) and then held; a
chair seat from about 1 m; tables and desks at any distance. **It never sees**
anything beyond 1.7 m, anything lower than ~0.1 m within that range, anything
low beside or behind the robot, or a drop of any kind — stairwells and edges
still need keepout zones. It is not "the robot sees obstacles now". The node
logs at start where the floor becomes visible at the configured height and warns
if the range reaches it, and every 30 s how many clouds found a floor and where.
A steeper final mount brings the floor closer: re-measure `floor_slope_x` and
re-check this before using it there.

**Why it is on by default, and what that leaves unmeasured.** The planner's
only way round something new is the global costmap's live layers, and they
read `/obstacle_cloud`; off, a box in an aisle ends the goal. But its CPU cost
on the Jetson (now two voxel layers, a 2 Hz global update, and the slicing in
`cloud_to_scan`), its effect on `/scan` (already 5.7 Hz with perception
running) and the placeholder heights are all **still unmeasured** — the list
below is what to run before trusting it. `obstacle_cloud:=false`
(`nav_up.sh --no-obstacle-cloud`) is the fallback: `nav.launch.py` then loads
`nav2_quad.yaml` a second time in place of the overlay and serves the planning
grid as it is, so every parameter is `nav2_quad.yaml`'s (pinned by the tests).
Only `cloud_to_scan`, `controller_server` (local costmap) and `planner_server`
(global costmap) ever load the overlay. A configuration the node cannot use
(heights unset, no level frame) logs `obstacle cloud NOT published` and leaves
`/scan` running as before — the costmaps then simply receive nothing on
`/obstacle_cloud`, and the global costmap still has the near-field scans.

⚠️ **Fixed 2026-11-11, found by reading, not yet confirmed on the device:**
In Nav2 Humble a source's `min_obstacle_height` and `max_obstacle_height` both
default to 0.0, and the existing sources set neither. `/scan`'s points sit at
`lidar_z` (0.25 m) in `odom`, so the local costmap was most likely dropping
**every** `/scan` point. `nav2_quad.yaml` now sets −1.0…2.0 on `front`, `back`
and `lidar` and on `obstacle_layer` itself, pinned by
`tests/test_costmap_sources.py`. These are planar scans, so the window selects
nothing; it only has to contain each frame's height. `scripts/nav_check.sh`
reads the value the running costmap uses.

### Before trusting it, on the device

1. Tape-measure, robot standing: floor to the lidar's optical centre (L; the
   survey track says ~0.445 m walking, 0.59 m at rest — which posture is which
   is itself worth knowing) and, if you can, floor to the body centre. Set
   `base_link_height` = body-centre height (or L − 0.25 if unmeasured) in
   `config/obstacle_cloud.yaml` — **only that**; every costmap height is
   rendered from it — pass `lidar_z:=<L − base_link_height>` to the launch
   (`nav_up.sh --lidar-z`), and update `LIDAR_HEIGHT_STANDING` in
   `tests/test_obstacle_cloud.py`. If L comes out below 0.445, lower
   `obstacle_range_max` too: the test that keeps it 0.25 m inside where the
   floor appears will say by how much.
2. Rebuild once — `setup.py`'s package now has two new modules
   (`obstacle_overlay.py`, `unknown_as_occupied.py`): `colcon build
   --symlink-install --packages-select nav_stack` in `~/roverhub/nav_ws`.
3. Baseline, obstacle cloud off, perception running as it will in use:
   `scripts/nav_up.sh --nav2 ... --no-obstacle-cloud`, then
   `scripts/nav_check.sh` and `scripts/measure_nav_load.sh 60`. Note `/scan`
   Hz and the CPU of `cloud_to_scan`, `controller_serv` and `planner_server`.
4. Restart the stack without the flag (`--dry-run` prints the launch line
   first). In `~/nav_logs/nav.log`, find `obstacle cloud ON` twice — the
   launch's (the rendered file's path) and the node's: the band should read
   0.05–0.9 m, "floor visible from" should be at least 0.25 m beyond 1.7 m,
   and "floor fitted per cloud: ON".
   Find `planning grid served with unknown as occupied (N of M cells)`: N is
   the grid's unknown count. There must be no `NOT published` error, no
   "reaches the floor" warning, and no plugin or parameter error from
   `global_costmap`.
5. `scripts/nav_check.sh`: `/obstacle_cloud` ≥ 5 Hz with a stamp age under
   0.2 s and `/scan` still ≥ 5 Hz. It checks that both costmaps load
   `low_obstacle_layer` and subscribe to `/obstacle_cloud`, and warns when the
   cloud is off (edge 051e609). By hand: `ros2 topic info -v /obstacle_cloud`
   lists `global_costmap`, `ros2 topic info -v /front_scan_now` likewise, and
   `ros2 param get /global_costmap/global_costmap plugins` must list
   `scan_obstacle_layer` and `low_obstacle_layer`;
   `ros2 param get /global_costmap/global_costmap low_obstacle_layer.origin_z`
   must read `−base_link_height`.
6. `scripts/measure_nav_load.sh 60` again and compare with step 3: the extra CPU
   of `cloud_to_scan`, `controller_serv` and `planner_server` (the global
   costmap now updates at 2 Hz with two live layers), and the `/scan` rate.
   `ros2 topic hz /global_costmap/costmap_updates` should be close to 2 Hz. Do
   not go on if `/scan` falls below 5 Hz or a core is saturated. Grep the log
   for `point cap`: frequent hits mean the cap thins the cloud.
7. Stamp age of the driver's cloud (`nav_check.sh`, "/livox/lidar stamp age"):
   record it. It does not affect this design. It decides whether anything
   could ever read `/livox/lidar` directly.
8. Robot standing still in an open corridor: the local costmap (RViz,
   `/local_costmap/costmap`) **and the global one** (`/global_costmap/costmap`)
   must show nothing new around the robot or ahead on open floor. Marks there
   are floor or body returns: recheck step 1 and the tilt, and check the 0.48 m
   sliver at 82–83° seen on 2026-11-09. In the global costmap, also check the
   walked corridor's edges: they should now be inflated like walls.
   **Then walk it by hand** (remote, Nav2 not driving) for a minute through an
   open area and down an aisle, and read the node's 30 s line, `floor fitted in
   N of M clouds, the last one held in K, …`: N/M should be close to 1 in open
   space (each fallback cloud is one that can mark floor once the body pitches),
   the fitted height should match step 1's tape within ~2 cm, and the slope it
   prints is the body's pitch beyond the mount — the number nobody has measured.
   If it approaches 0.2 the fit is refused; if fallbacks are common in the
   aisles, watch the costmaps there for floor marks. Repeat while lying and
   standing: 0.445 vs 0.59 m suggests the posture moves the lidar ~15 cm.
9. Robot still: put a ~0.3 m box 1.5 m ahead and a chair 1.2 m ahead. Both must
   be marked in both costmaps. Remove the box: it stays marked (expected, see
   above); `ros2 service call /global_costmap/clear_entirely_global_costmap
   nav2_msgs/srv/ClearEntireCostmap` must drop it from the global one.
10. Turn in place by hand near the box and watch for a smeared trail of marks.
   Stamping on receipt smears a turning cloud (audit 2026-11-10, defect 8), and
   the voxel layers keep the smear — the global one until it is cleared.
11. `nav_check.sh`'s "/scan height limit" line must read PASS (the fix above).
12. The planner: with the box in an aisle that has room beside it, send a goal
   past it and watch `/plan` (RViz): the path must bend round the box within
   ~2 s of the box being marked, and the robot must follow the new path
   without stopping. A goal whose only way is through the box must fail to
   plan, clear the global costmap, and retry. ⚠️ After that clear the planner
   may route through the box again until it is re-marked — the cloud cannot
   see a low box once the robot is close — and then only the front scan, RPP
   and the collision monitor stand between the robot and the box. Watch for
   exactly that, standing by to take control.
13. Only then walk with it on, as a change of its own.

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
python -m pytest tests/ -q      # 387 tests, no ROS 2 required; needs PyYAML and numpy
```

`tests/test_obstacle_cloud.py` pins the obstacle cloud: `auto` is on with Nav2
and off without, off is `nav2_quad.yaml`'s stack, on adds one local voxel
layer, the band is 0.05–0.9 m above the floor after the frame arithmetic, and
`base_link_height` is the only height written by hand.
`tests/test_global_live_layer.py` pins the global costmap's live layers (order,
sources, heights and ranges against the floor-visibility limit, maximum
combination), that the planning grid is served unknown-as-occupied exactly
when they exist, and that the tree replans while it follows.
`tests/test_floor_estimate.py` runs the node's obstacle step on synthetic
Mid-360 clouds (a raycast room, 2 cm range noise): a flat floor at 0.45 and
0.60 m with the 5° tilt gives no points, a 0.3 m box at 1.5 m does, a body
pitched 5° more is handled by the fit and not by the configured height, and a
wall's lowest returns are never taken for floor.
`tests/test_unknown_as_occupied.py` checks the grid conversion against
map_server's pixel rules in trinary (both `negate`), raw and scale modes, and
shows the unknown-cell hole closing on a copy of `updateWithMax`.
`tests/test_device_scripts.py` checks
`scripts/nav_check.sh` and `scripts/measure_nav_load.sh` with `bash` (skipped
without one): syntax, LF, read-only by construction, argument handling, and
every parser against canned `ros2` and `/proc` output. Neither proves the
scripts against a live ROS graph.

They run anywhere: `cloud_to_scan` is a pure function over an `(N, 3)` array,
`odom_tf`'s helpers and `launch_checks` are plain Python,
and `rclpy` is imported inside `main()`, never at module scope. Three of the tests
guard failure modes that produce a scan which looks fine in RViz and localises
badly — empty bins reading `0.0`, out-of-range points clamped rather than
dropped, and NaN returns poisoning a bin.
