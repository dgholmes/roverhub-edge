# nav_stack — AMCL localisation and Nav2 for the X1

Task 9 of `docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md`.

**Status: the arithmetic is tested, nothing has run on hardware.** `cloud_to_scan`
has 15 passing unit tests and a measured throughput of 1.26 ms per 20k-point
frame. Everything else here is reasoned configuration that has never been
launched. Treat the ⚠️ items below as the list of things that will bite first.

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

```bash
# 1. the lidar driver, in PointCloud2 form (NOT the surveying launch file)
ros2 launch livox_ros_driver2 msg_MID360_launch.py   # then set xfer_format: 0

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
3. ⚠️ **The height band** (`band_lo` 0.2, `band_hi` 0.8 m, in `base_link`'s
   sense via the lidar transform) is a guess at a slice that sees walls and not
   the floor. Too thin, sparse returns leave gaps; too thick, the floor or a
   table top folds into the walls. Tune it against the first real cloud.
4. ⚠️ **`map-venue` is 86 % unknown and 0.9 % free.** AMCL against a map that
   empty is the single most likely cause of a bad first run. Measure the new
   survey's free-cell fraction *before* trusting any result.
5. **Jetson headroom is unmeasured.** Nav2 + AMCL + the bridge + the video relay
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

## Velocity floors

⚠️ `joy_mapping.stick_for()` jumps **any** smaller non-zero request up to the
first point on its curve, so a controller asking for 0.02 m/s silently gets
0.07. `nav2_quad.yaml`'s `min_linear_velocity` and the behaviour server's
`min_rotational_vel` are set to those floors (0.07 m/s, 0.18 rad/s) and must be
re-checked when Task 3 re-measures the curves.

## Tests

```bash
python -m pytest tests/ -q      # 15 tests, no ROS 2 required
```

They run anywhere: `cloud_to_scan` is a pure function over an `(N, 3)` array and
`rclpy` is imported inside `main()`, never at module scope. Three of the tests
guard failure modes that produce a scan which looks fine in RViz and localises
badly — empty bins reading `0.0`, out-of-range points clamped rather than
dropped, and NaN returns poisoning a bin.
