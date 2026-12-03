# 3-D cloud localiser — prototype and offline evaluation (tracker 1-4-02)

**Status, 2026-12-03: in the stack, behind a switch.** `nav.launch.py
localiser:=cloud` (`NAV_LOCALISER=cloud` and `NAV_CLOUD_PCD` in nav.env) runs
`cloud_localiser_node` in place of AMCL; `amcl`, the default, is the stack as
before. Not yet measured on the robot: the CPU budget, the replay of
`room_20261109_1739` through the node (`replay_node.py`) and the booth. Until
those are done, every number below is the 2026-11-12 offline evaluation.

Since 2026-12-03 the matcher also drops **occluders** before judging a frame
(scan points 0.15–2.1 m above the floor with no map point within ~0.3 m:
people, a moved chair), judges `fit` over what is left (so `MIN_FIT` and
`TRACK_MIN_FIT` are now 0.7 over the kept points), requires at least
`MIN_MATCHED` (300, and 35 % of the frame) matched points, and applies a
correction only in directions the map constrains (`constrained_directions`):
along a single wall it keeps odometry. Synthetic tests in
`../tests/test_cloud_localiser.py` (crowds of 30/50/70 %, one wall) and
`../tests/test_cloud_localiser_node.py` (the node's rules). The node's own
docstring has the lost and crowd rules.

Tracker 1-4-02: "Match the live cloud against the survey cloud for the
position on the map (small_gicp or NDT). This replaces AMCL and the scan
converter." This folder answers whether that works on our data, how well, and
at what cost on the Orin Nano.

| File | What it is |
|---|---|
| `../nav_stack/cloud_localiser.py` | The localiser. Pure numpy (numpy 1.21 API, the Jetson's ROS Python): NDT map, refinement, global search, tracking |
| `../nav_stack/cloud_localiser_node.py` | The ROS 2 node (2026-12-03): `LocaliserCore` (the rules, no ROS) and the rclpy shell |
| `../tests/test_cloud_localiser.py` | Synthetic-room tests that run in CI (no bag, no ROS, no small_gicp), plus one bag-driven test that skips when the data is absent |
| `replay_node.py` | A recording through the node's rules: Set position once, then 2 Hz tracking; prints the done-criteria numbers |
| `evaluate.py` | Offline evaluation: `extract` a bag to a cache, `run` the replay, `places` the scan_locate fixture comparison |
| `bag_io.py` | Reads rosbag2 `.mcap` with the pure-Python `rosbags` package; decodes `livox_ros_driver2/CustomMsg` with numpy; also reads a truncated `.mcap` with the `mcap` package |
| `align_session.py` | Puts a second recording's FAST-LIO2 trajectory into the survey map's frame (one rigid transform, GICP over the whole recording), so it can be scored |
| `fit_lidar_offset.py` | Measures where the lidar sits relative to base_link (nav.launch.py's `lidar_x` / `lidar_y`): a hand-eye fit of foot odometry against FAST-LIO2's `/Odometry` from a survey bag. Runs on the Jetson with ROS 2 Humble's Python (guide 15 §4.2) |

## Method

The live frame is **levelled first** and then matched in **x, y, z and yaw**,
with a small roll/pitch correction freed only in the last, finest pass.

1. **Levelling.** Roll and pitch from the Mid-360S's own accelerometer, mean
   over ±0.5 s (`level_from_gravity`). While walking this is off from
   FAST-LIO2's attitude by ~1° (sd per axis; p95 of the total 2.5–3°), because
   the gait sways the body ~2°. That is not good enough on its own: 1° at the
   ceiling (2.5 m up) is 4 cm of horizontal shift. So the finest NDT pass also
   estimates roll and pitch, clamped to 5° from the IMU's (`MAX_TILT_FIX_DEG`);
   it recovers the true tilt to ~0.5–0.9°.
2. **The map** (`build_map`): the levelled survey cloud thinned to 5 cm and cut
   to −0.3…4 m above the floor (glass threw returns to z = +41 m in office
   survey 2), then NDT cells (mean + covariance) at 1.0 m and 0.5 m, each on two
   half-shifted grids, looked up by sorted voxel keys (`np.searchsorted`) — no
   k-d tree, no scipy. Plus a 5 cm occupancy key set for the `fit` share and a
   0.2 m blurred likelihood field for the global search. Office survey 2:
   618,570 points, 14,695 NDT cells, **40 MB**, **3.5 s** to build on the
   desktop (cacheable).
3. **Refinement** (`refine`): Gauss-Newton on the NDT cost, each point
   weighted exp(−m²/2) by its Mahalanobis distance (Magnusson's P2D-NDT),
   1.0 m cells then 0.5 m, ≤ 12 iterations each.
4. **Global initialisation** (`locate`): every candidate (x, y) × 36 headings
   scored at once against the likelihood field (only points 0.15–2.2 m above
   the floor: floor and flat ceiling fit everywhere), the 10 distinct best peaks refined, and the answer judged as
   scan_locate judges it: `fit` (share of points within ~5–10 cm of a map
   point) ≥ 0.6, and best score ≥ 1.25 × the best **rival** (a refined answer
   > 0.6 m or > 20° away). Candidates are within 3 m of a hint (Set position's
   drag) or, with no hint, every walkable 0.25 m square of the map.
5. **Tracking** (`track`): the previous pose composed with the
   `/foot_odom/data` step (what `odom_tf` gives Nav2), refined, and refused
   (prediction kept) if fit < 0.5 or the match moved the prediction more than
   0.5 m / 10°.

### Why not small_gicp as the core

`small_gicp` (pip, v1.0.1) **does** install on both targets — a
`cp310 manylinux_2_28_aarch64` wheel exists for the Jetson's Python 3.10
(JetPack 6, glibc 2.35), and it ran here on Windows. It is ~3× faster per
tracking frame than the numpy NDT at the same accuracy (table below). It is
used in this evaluation as a comparison and in `align_session.py`. The core
stays numpy because (a) the bridge-side code already lives under the "numpy
1.21 only" rule (scan_locate), (b) the global search — the part that decides
whether the robot is lost — is the same numpy either way, and (c) at the rate
a `map → odom` correction needs (1–2 Hz), the numpy cost fits. Swapping the
`refine` step for small_gicp later is a one-function change if the CPU budget
gets tight.

## Data

| Recording | What | Role |
|---|---|---|
| `room_20261109_1810` (2.2 GB, copied from the Jetson's `~/bags`) | Office survey 2: 532 s, 135 m walked; `/livox/lidar`, `/livox/imu`, FAST-LIO2 `/Odometry`, `/foot_odom/data` | The survey the map (`levelled.pcd`) and the 2-D structure map were built from. **Its frames are in the map**, so per-frame error here is agreement with the survey, an optimistic bound |
| `room_20261109_1739` (first 1.3 GB of 3.3 GB, read with `head -c` and `bag_io.extract_stream`) | An earlier survey of the same office, 30 min before; 306 s used | **Independent**: a different FAST-LIO2 run, not in either map. Its trajectory was put into the map frame by `align_session.py` (GICP over 152 accumulated frames: 92 % inliers, moved the localiser's guess 3 cm / 0.9°) |

Every 5th lidar frame (2 Hz) is replayed: 1,064 frames of 1810, 610 of 1739.
The reference pose is FAST-LIO2's `/Odometry` at mid-frame, levelled with the
same A B the cloud was levelled with (recovered from `track.csv`: A = 0.0817,
B = 0.0048, 4.68°, 0.2 mm residual), with the Mid-360's lidar-to-IMU offset.
Correct = within **0.3 m and 5°** of the reference.

There are no recordings of manual driving on the Jetson besides these two
surveys (`~/bags` holds them, `replay_half` and `mid360_first`), and no 3-D
recording of 2026-11-11, when the 2-D match failed live.

## Results

### Tracking (every 2 Hz frame, from the reference pose at the first frame, foot odometry between frames)

| | survey 1810 (1,063 frames) | independent 1739 (609 frames) |
|---|---|---|
| xy error, median / p95 / max | **1.7 / 3.9 / 9.2 cm** | **1.9 / 3.8 / 9.8 cm** |
| yaw error, median / p95 / max | 0.17 / 0.67 / 1.40° | 0.14 / 0.67 / 1.47° |
| z error, median / p95 | 1.8 / 4.1 cm | 1.7 / 4.7 cm |
| frames within 0.1 m and 2° | 100 % | 100 % |
| frames refused (fit / jump rule) | 0 | 0 |
| foot odometry alone, xy error median / max | 0.61 / **2.06 m** | 0.47 / **1.44 m** |
| small_gicp (GICP, same prediction), xy median / p95 | 1.6 / 4.0 cm | 1.9 / 3.7 cm |

Foot odometry alone drifts 1.4–2.1 m over these walks, which is the size of
the 2026-11-11 AMCL failures. The matcher holds about 2 cm throughout. The
numpy NDT and small_gicp agree to within a millimetre at the median, so the
choice between them is about speed, not accuracy.

### Global initialisation (80 random frames per run; correct = within 0.3 m and 5°)

Hint = the reference plus a random offset up to 2 m, searched 3 m round at
every heading (Set position). Whole map = no hint, 3,872 candidate squares.
2-D = the same frame sliced into a `/scan` as `cloud_to_scan` does and given to
`scan_locate.locate_wide` with the same hint.

| Run | Method | Best answer right | Accepted & right | Accepted & **wrong** | Refused | Rival ratio min / p5 / median | Error median |
|---|---|---|---|---|---|---|---|
| survey 1810 | 3-D, hint | 80/80 | 79 | 0 | 1 (right, ratio 1.22) | 1.22 / 1.52 / 2.05 | 1.7 cm |
| | 3-D, whole map | 80/80 | 80 | 0 | 0 | 1.43 / 1.53 / 2.05 | 1.8 cm |
| | 2-D scan_locate | 80/80 | 80 | 0 | 0 | **1.12** / 1.23 / 1.61 | 2.7 cm |
| independent 1739 | 3-D, hint | 80/80 | 80 | 0 | 0 | 1.55 / 1.74 / 2.08 | 1.8 cm |
| | 3-D, whole map | 80/80 | 80 | 0 | 0 | 1.63 / 1.82 / 2.19 | 1.8 cm |
| | 2-D scan_locate | 80/80 | 80 | 0 | 0 | 1.37 / 1.43 / 1.63 | 2.4 cm |
| 1739, **120° wedge occluded + 50 % of points dropped** | 3-D, hint | 80/80 | 80 | 0 | 0 | 1.39 / 1.52 / 1.98 | 1.7 cm |
| | 3-D, whole map | 80/80 | 80 | 0 | 0 | 1.38 / 1.58 / 1.91 | 1.7 cm |
| | 2-D scan_locate | 80/80 | 80 | 0 | 0 | **1.15** / 1.25 / 1.45 | 2.7 cm |
| survey 1810, candidates = survey path ± 1 m | 3-D, whole map | 80/80 | 80 | 0 | 0 | 1.35 / 1.52 / 1.96 | 1.8 cm |

Thresholds: 3-D accepts at ratio ≥ 1.25, 2-D at ≥ 1.12. The two ratios come
from different score functions, so compare each one against its own threshold.
3-D's 5th percentile sits 1.22–1.46× above its threshold and 2-D's sits
1.10–1.28× above. 2-D's minimum on the survey (1.12) is exactly at its
threshold.

**The scan_locate fixture places** (real `/scan` from 2026-11-11, truth known),
compared with recorded 3-D frames within 0.5 m of the same place, searched from
the fixture's wrong "believed" pose:

| Place | 2-D (that day's scan): ratio, fit | 3-D (1810 frames): ratio min / median | 3-D (1739 frames) |
|---|---|---|---|
| hand_placed_1p8m_75deg_off | 1.35, 0.87 | 1.70 / 1.93 (10/10 right) | 1.85 / 1.93 (4/4) |
| lost_after_drive_1p3m_off | 1.33, 0.91 | 1.85 / 2.04 (9/9) | 1.87 / 2.00 (5/5) |
| lying_odometry_creep_0p2m_off | **1.24, 0.69** | 1.98 / 2.42 (11/11) | 2.14 / 2.47 (4/4) |

The "57 % against 56/55/53 %" spot of 21:07 is not in the fixture and has no
recorded scan or position, so it could not be replayed. The creep spot, which
has the weakest 2-D margin in the fixture, is where 3-D's margin is widest.

**Calibration notes.** Earlier versions of this run, before two fixes, show
what goes wrong:

1. Scoring the ceiling squeezed every ratio, because a flat ceiling fits at
   every candidate. Cutting the ranked points at 2.2 m above the floor
   (`RANK_BAND_M`) moved the weakest ratios from 1.20–1.24 to 1.45–1.55.
2. A whole-map candidate set guessed from the cloud missed 37 % of the
   survey's own path (see Risks: ghosts). In that version a wrong place **was**
   accepted once (3.0 m off, ratio 1.38, fit 0.70).

With the true square among the candidates, no wrong answer was ever accepted.
The closest call was a wrong best answer at ratio 1.05, which was refused.
`fit` alone cannot separate right from wrong on new data: right answers on the
independent recording go as low as fit 0.71.

## What it would take to put it in the stack

A ROS 2 node, `cloud_localiser`, in `nav_stack`, replacing `amcl` (and, for
localisation, `cloud_to_scan`'s `/scan`; the costmaps' obstacle cloud is
separate and stays):

1. **Inputs.** `/livox/lidar` (or the `PointCloud2` the stack already
   converts), `/livox/imu` for levelling (a 1 s mean of the accelerometer), TF
   `odom → base_link` from `odom_tf`, and the survey cloud: the levelled
   `.pcd` that `level_pcd.py` already writes, shipped with the map bundle
   next to the structure `.pgm`/`.yaml` (same frame, same origin). Build the
   `CloudMap` once at start-up and cache it as `.npz` (≈ 15–20 s to build on
   the Orin, est.).
2. **Output.** `map → odom` TF (exactly AMCL's job) and `/amcl_pose`-shaped
   `PoseWithCovarianceStamped`, so the bridge's nav relay, the console's marker
   and `nav_supervisor` keep working unchanged. Covariance from the inverse
   NDT Hessian, inflated when `fit` drops.
3. **Rate.** Track at 1–2 Hz (every 5th–10th frame), not 10 Hz: `odom_tf`
   carries the robot between corrections, which is what AMCL does today at its
   own update thresholds.
4. **Initial pose.** `/initialpose` (Set position) becomes a hint for
   `locate(hint_xy, radius 3 m)`, exactly where scan_locate sits now; with no
   hint at start-up, the whole-map search (walkable squares from the site's
   planning grid, which is a better candidate set than the cloud's guess).
   Refused answers ("ambiguous", "poor_fit") are surfaced as scan_locate's are
   today — never silently applied.
5. **Lost detection.** Two tracking refusals in a row, or `fit` below ~0.6 for
   a few seconds → stop trusting `map → odom` and run `locate` around the last
   good pose (the same rule as the idle re-check). This is the thing AMCL cannot
   do: on 2026-11-11 it stayed confident 1.8 m and 75° off.
6. **Levelling in one place.** The node levels from the live IMU; the fixed
   `floor_slope_x` in `nav2_quad.yaml` stays for the costmaps until they move
   to the same levelling.
7. **Tests.** The pure parts are already tested here. The node needs a launch
   test (as `test_launch_chain.py` does for the current chain) and one replay
   of a recorded bag through it.

### CPU budget on the Orin Nano (estimated, not measured)

The Jetson could not be benchmarked tonight (running anything on it was out
of scope), so these are the desktop numbers (i9-13900F, one thread, numpy 2.4)
scaled by **4–5×** — the usual single-thread gap between a 5.6 GHz Raptor Cove
core and the Orin Nano Super's 1.7 GHz Cortex-A78AE for small-array numpy.
Measure before relying on them.

| Step (one Mid-360S frame, ~20,000 points) | Desktop, measured (mean / p95) | Orin Nano, estimated |
|---|---|---|
| Build the map (office survey 2, 2.76 M points) | 3.5 s | 15–20 s, once (cache it) |
| Prepare a frame (level, 10 cm voxels, ≤ 2,000 points) | 2.3 / 2.6 ms | ~10 ms |
| **Track** (numpy NDT) | **18.6 / 24.5 ms** | **~75–120 ms** |
| Track with small_gicp (1 thread) | 5.8 / 7.9 ms | ~25–40 ms |
| Locate, hint, 3 m round, all headings | 0.37 / 0.41 s | ~1.5–2 s |
| Locate, whole map (3,872 squares × 36 headings) | 1.43 / 1.59 s | ~6–8 s |
| 2-D scan_locate `locate_wide`, for reference | 0.09 / 0.10 s | ~0.4–0.5 s |

At 2 Hz tracking, the numpy NDT costs about 0.2–0.25 s of CPU per second:
roughly a fifth of one of the Orin's six cores. Global searches are rare (Set
position, a lost robot) and can run in a worker thread, as scan_locate's do.
A whole-map search at ~7 s is acceptable there, but not on a control path.
The prepared map takes 40 MB of memory. If the budget tightens, replace
`refine` with small_gicp (about 3× cheaper) and keep the rest.

## Risks

- **The independent test is still the same office, the same week, with the
  same operator walking alongside.** Neither recording has the conditions that
  broke the 2-D match on 2026-11-11 (people moving through, glass, the robot
  lying down, a manual drive with odometry slipping). The occlusion test
  removes a third of the view and half the points to imitate that; it is not
  the real thing. **Record a bag of a manual drive (and a lie-down) with
  `/livox/lidar`, `/livox/imu`, `/foot_odom/data` and TF before building the
  node**, and run `evaluate.py` on it.
- **2-D did not fail here either.** scan_locate succeeded on every replayed
  frame. On these recordings the 3-D matcher's advantage is a wider margin, not
  a rescue; the case for it rests on the margin and on 3-D seeing past the
  furniture-height clutter the 2-D slice avoids.
- **Ghosts in the survey.** FAST-LIO2 keeps the operator who walked beside the
  robot as a sparse trail of points 0.3–1.6 m up along the survey path (~9,000
  points in office survey 2). NDT tolerates them (they fall in cells the live
  scan sees as empty); `walkable_cells` had to learn to ignore them. A
  dynamic-point filter at survey time would remove the problem at its source.
- **Candidates decide the whole-map search.** If the true square is not a
  candidate, a wrong place can win clearly. Use the planning grid's free
  cells (the area the operator drew), not the cloud's guess.
- **Map changes.** Moved desks and chairs lower `fit` and the margin
  gradually; nothing here detects a map that has gone stale. The independent
  recording's correct answers already range down to fit 0.70.
- **numpy 1.21.** The code is written to numpy 1.21's API but was only run
  under numpy 2.4 here (no Python 3.10 on this desktop). The first Jetson run
  is also the first numpy 1.21 run.
- **Timing on the Orin is extrapolated** (above).

## Reproducing

```bash
# a venv anywhere (Windows or the Jetson): numpy, rosbags, mcap; small_gicp optional
pip install numpy rosbags mcap small_gicp pytest
python evaluate.py extract ~/bags/room_20261109_1810 rec1810.npz          # 2 Hz frames + odom + IMU
python evaluate.py run rec1810.npz levelled.pcd out_1810 --level-ab 0.0817 0.0048 \
    --structure ../../robot_bridge/tests/fixtures/office_survey2_structure.npz --gicp
python -c "import bag_io; bag_io.extract_stream('part.mcap', 'rec1739.npz')"  # a cut-short .mcap
python align_session.py rec1739.npz levelled.pcd T1739.npy --first-frame 10
python evaluate.py run rec1739.npz levelled.pcd out_1739 --ref-transform T1739.npy --structure ... --gicp
python evaluate.py run rec1739.npz levelled.pcd out_occl --ref-transform T1739.npy --structure ... \
    --no-tracking --occlude-deg 120 --drop 0.5 --seed 11
python evaluate.py places ../../robot_bridge/tests/fixtures/office_survey2_scans.json levelled.pcd places.json \
    --session rec1810.npz=0.0817,0.0048 --session rec1739.npz=T1739.npy
# the bag-driven unit test:
ROVERHUB_LOCALISER_CACHE=rec1810.npz ROVERHUB_LOCALISER_MAP=levelled.pcd pytest ../tests/test_cloud_localiser.py
```

`levelled.pcd` is the levelled survey cloud (`scripts/survey/level_pcd.py`);
`track.csv` (`--walkable`) is `export_track.py`'s output for the same survey.
