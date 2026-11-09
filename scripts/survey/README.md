# Lidar survey tooling (hand-run, 2026-11-09)

The working, hardware-proven version of "survey a site, check it, level it,
localise in it". Run on the Jetson from `/tmp/survey/` (copy this folder there);
the analysis scripts run anywhere with ROS 2 or numpy/scipy. The seed of the
console site-setup flow — this is what that flow automates.

| Script | Does |
|---|---|
| `start.sh` | Driver (MID360**s**, CustomMsg) + raw bag + FAST-LIO2. **Robot must be still** |
| `status.sh` | Process counts, bag size, `/Odometry` rate and pose |
| `stop.sh` | **`/map_save` first** (Ctrl+C saves nothing), then stops bag/FAST-LIO2/driver |
| `track.py` | Live pose every 2 s; flags jumps |
| `bag_tracks.py BAG` | FAST-LIO2 vs leg odometry from a bag |
| `replay.sh RATE OFF WALL TAG SAVE [EXTRA]` | Re-run FAST-LIO2 on a bag, no robot |
| `compare.py ORIG REPLAY` | Original vs replay, aligned on lidar stamps |
| `tilt.py BAG [start_s]` | Map tilt from a plane fitted to the sensor path |
| `imu_tilt.py live` / `BAG S0 S1` | Lidar tilt from its accelerometer |
| `level_pcd.py IN OUT A B` | Rotate a cloud level (run from the repo root) |
| `grab_scans.py LO HI` | Live scans, IMU-levelled, sliced LO..HI m above the lidar |
| `match.py SCRATCH GRID` | Brute-force a scan against a map, no prior pose |

Findings these encode: `docs/research-notes/_inbox/2026-11-09-*` — the 5° mount
pitch, the stairs/carry failure, and localising on a slice above the furniture.
⚠️ Kill the driver with `pkill -x livox_ros_drive` (comm truncates to 15 chars),
and never `pkill -f` a pattern that appears in your own `ssh` command line.
