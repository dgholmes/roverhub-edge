# Lidar survey tooling (hand-run, 2026-11-09)

The working, hardware-proven version of "survey a site, check it, level it,
localise in it". Run on the Jetson from `/tmp/survey/` (copy this folder there);
the analysis scripts run anywhere with ROS 2 or numpy/scipy. The seed of the
console site-setup flow — this is what that flow automates.

| Script | Does |
|---|---|
| `start.sh [--cameras off\|front\|front+depth]` | Driver (MID360**s**, CustomMsg) + raw bag + FAST-LIO2. **Robot must be still**. Cameras are **off** by default (lidar only, as before); `--cameras front` also records camera0 into a separate bag `~/bags/room_<stamp>_cameras` (guide 12 §7.1) |
| `camera_bag.sh` | The optional camera bag `start.sh`/`stop.sh`/`status.sh` call. Never fails the survey: a missing camera topic or a crashed recorder only warns |
| `status.sh` | Process counts, bag size, `/Odometry` rate and pose |
| `stop.sh [--no-save]` | **`/map_save` first** (Ctrl+C saves nothing), then stops bag/FAST-LIO2/driver. `--no-save` stops without saving (keeps the bags) |
| `track.py` | Live pose every 2 s; flags jumps |
| `bag_tracks.py BAG` | FAST-LIO2 vs leg odometry from a bag |
| `replay.sh RATE OFF WALL TAG SAVE [EXTRA]` | Re-run FAST-LIO2 on a bag, no robot |
| `compare.py ORIG REPLAY` | Original vs replay, aligned on lidar stamps |
| `tilt.py BAG [start_s]` | Map tilt from a plane fitted to the sensor path |
| `imu_tilt.py live` / `BAG S0 S1` | Lidar tilt from its accelerometer |
| `level_pcd.py IN OUT A B` | Rotate a cloud level (run from the repo root) |
| `export_track.py BAG OUT.csv --level A B [--every 0.05]` | `/Odometry` → `t,x,y,z` CSV for `tools/map_prep/planning_grid.py`; same `A B` as `level_pcd.py`. Untested on a bag |
| `grab_scans.py LO HI` | Live scans, IMU-levelled, sliced LO..HI m above the lidar |
| `match.py SCRATCH GRID` | Brute-force a scan against a map, no prior pose |

**From the console (2026-11-16):** the bridge runs `start.sh`/`stop.sh` itself
(robot_bridge/survey_controller.py, guide 17): it copies them into its own run
folder and sets `SURVEY_RUN_DIR` (instead of `/tmp/survey`), `SURVEY_STAMP` and
`SURVEY_OUT`, so the survey lands in `~/surveys/<id>/` as `bag/`, `cameras/`
and `map.pcd`. Run by hand, nothing changes.

Findings these encode: `docs/research-notes/_inbox/2026-11-09-*` — the 5° mount
pitch, the stairs/carry failure, and localising on a slice above the furniture.
⚠️ Kill the driver with `pkill -x livox_ros_drive` (comm truncates to 15 chars),
and never `pkill -f` a pattern that appears in your own `ssh` command line.

## Localisation (added 2026-11-09)

| Script | Does |
|---|---|
| `amcl_test.sh X Y YAW` | Whole chain + AMCL from a deliberately wrong pose; `AMCL_EXTRA="-p ..."` overrides |
| `amcl_converge.py X Y YAW [N]` | Sets `/initialpose`, forces N no-motion updates, prints the estimate |
| `clocks.py` | Each stream's stamp against this host's clock — **the robot's is not wall time** |
| `heading_check.py SCRATCH SCANS` | Scores + overlays a scan at candidate poses; heading sweep |

Needs `/tmp/cdds-robot.xml` binding DDS to the robot NIC (by route), and the
structure map built with `--obstacle-band 1.2,2.0`.
