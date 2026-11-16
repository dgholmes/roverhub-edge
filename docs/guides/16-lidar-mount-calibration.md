# 16 — Lidar mount calibration: where the lidar sits, and how it is tilted

*Written 2026-11-16 at the desk, while the lidar was out of the robot and being
moved into the new backpack. The script and the fit are tested offline only
(`nav_stack/tests/test_fit_lidar_offset.py`); nothing here has run on the
device yet. Correct this guide from what happens the first time.*

The nav stack needs three facts about the lidar's mount, and all three belong
to the **backpack**, not to the robot:

| Fact | Where it is set | Measured by |
|---|---|---|
| How far the lidar is ahead of / beside the robot's centre (`base_link`) | `NAV_LIDAR_X`, `NAV_LIDAR_Y` in `~/.config/roverhub/nav.env` (guide 15 §4.1, §4.2) | the fit below: the robot's foot odometry against FAST-LIO2 |
| How the lidar is tilted | `floor_slope_x`, `floor_slope_y` under `cloud_to_scan` in `nav_stack/config/nav2_quad.yaml` | the lidar's own accelerometer, robot standing still |
| How high it is | `NAV_LIDAR_Z` (still a placeholder) | not measured by this guide |

**Why it matters.** Until 2026-11-13 x and y were 0, 0. The real lidar sat
0.234 m ahead of `base_link`, and after every turn the scan and the robot's
odometry disagreed by up to 0.4 m: walks stopped with *"localization_lost"*,
almost always during or right after a turn (guide 15 §4.2). A wrong tilt does
the opposite kind of damage: `cloud_to_scan` levels every scan by it, so a
lidar tilted more than the setting says reads the floor ahead as a wall.

## 1. When to run it

- **After any change to the mount** — a new backpack, the lidar unbolted and
  put back, a bracket bent. The final case tilts the lidar; run this the first
  time the lidar is back in it.
- After moving the backpack to a different robot.
- Not needed after a software update, a map change or a new site.

## 2. Before you start

- The lidar is powered and cabled, and the robot is on, with its wired link up
  (guide 01). The bridge can stay running: you drive with it.
- A **level floor**, with walls and furniture in view (FAST-LIO2 needs
  geometry), and room to turn on the spot. Straight walks of 1 m help but are
  optional: the offset comes from the turns.
- **Nothing else may use the lidar.** The script refuses and says what to
  stop. Usually:

  ```bash
  ssh rover@10.0.12.116 'sudo systemctl stop roverhub-nav.service'
  ```

  (the Jetson's sudo asks for a password: run it in an interactive ssh
  session). A survey from `scripts/survey/` is stopped with
  `/tmp/survey/stop.sh`, which saves its map first; a nav stack started by
  hand with `scripts/nav_down.sh`.
- The code is on the device (`update_edge.sh`, guide 07 §2.4).

## 3. Run it

In an **interactive** ssh session (it asks you to press Enter):

```bash
ssh -t rover@10.0.12.116
~/roverhub/roverhub-edge/scripts/calibrate_lidar_mount.sh
```

It talks you through it. About three minutes:

1. It starts the lidar driver, and checks the lidar (`/livox/imu`) and the
   robot's foot odometry (`/foot_odom/data`) both reach the Jetson.
2. **"STAND THE ROBOT UP"** — stand it (LiveOps › Stand, or the remote) on the
   level floor, let it settle, press Enter. The recording and FAST-LIO2 start.
3. **"KEEP STILL"**, 10 s — FAST-LIO2 fixes gravity in its first seconds, and
   the standing tilt is measured here. Nobody touches the robot.
4. **"DRIVE NOW"**, up to 2 minutes, with the remote or the console, slowly:
   - on-the-spot turns, a quarter turn left, pause, a quarter turn right;
     then half and whole turns, **always alternating left and right** (a
     tether never winds up), about 60 s of turning in all;
   - two or three short straight walks: 1 m forward, stop, 1 m back. Skip
     them in a tethered or tight space.
   - Press Enter when done, or wait for the timer.
5. **"STOP and STAND STILL"**, 5 s — the closing still stretch.
6. It stops the bag, FAST-LIO2 and the driver, and runs the fit.

Options: `--drive-s 90` for a shorter drive, `--still-s 15` for a longer
opening stand, `--with-lidar` to keep the raw point cloud in the bag too (large,
but `scripts/survey/replay.sh` can then re-run FAST-LIO2 on it). Ctrl+C stops
everything cleanly at any point and keeps the bag so far.

The bag is `~/bags/calib_<stamp>`; logs and the fit's output are in
`~/calib_logs/<stamp>/`. To fit a bag again without recording — or any
survey bag that holds `/foot_odom/data`, `/Odometry` and `/livox/imu`:

```bash
~/roverhub/roverhub-edge/scripts/calibrate_lidar_mount.sh --fit ~/bags/calib_<stamp>
```

## 4. Read the result

The end of the output looks like this. *Illustrative numbers, close to the
old mount's (2026-11-09/13 measurements) — not a real run of this script:*

```
=== TILT: the lidar against gravity (/livox/imu) ===
  standing still (14 s)          pitch +5.30 deg (nose down +), roll +0.12 deg (left up +)  ->  floor_slope_x +0.0928  floor_slope_y -0.0021
  moving, averaged (118 s)       pitch +5.90 deg (nose down +), roll +0.05 deg (left up +)  ->  floor_slope_x +0.1034  floor_slope_y -0.0009
  configured (nav2_quad.yaml)    pitch +5.91 deg (nose down +), roll +0.00 deg (left up +)  ->  floor_slope_x +0.1035  floor_slope_y +0.0000
    read from /home/rover/roverhub/roverhub-edge/nav_stack/config/nav2_quad.yaml
  levelling OK: standing still is within 1 deg of the configured value (-0.6 deg pitch, +0.1 deg roll); leave nav2_quad.yaml.

=== RESULT: PASS ===
  turning-window fit: median residual 0.022 m over 41 turning windows (limits 0.05 m and at least 20); lidar heading -1.3 deg; foot distance scale 1.104
  foot odometry's distance scale over all windows: 1.098. It belongs to the robot, not the mount: NAV_ODOM_DISTANCE_SCALE (guide 15) does not change with a remount.
  Paste into ~/.config/roverhub/nav.env on this device (guide 16):
NAV_LIDAR_X=0.236
NAV_LIDAR_Y=0.014
```

Above that block it prints the fit's working: the window count, how well
foot odometry and the lidar agree on the turns, the fit over all windows and
over turning windows, and what leaving the lidar at 0, 0 would cost after
turns of each size.

| Line | Means |
|---|---|
| `NAV_LIDAR_X` / `_Y` | The lidar's position from `base_link`, metres, forward and left. Strictly FAST-LIO2's IMU inside the lidar, ~2.5 cm from the optical centre — within the fit's noise. |
| residual | How well the two odometries agree once the offset is applied. 0.02 m is good. Over 0.05 m: **FAIL**. |
| turning windows | 3 s stretches with more than 15° of turn. Only these carry the offset. Fewer than 20: **FAIL**. |
| lidar heading | The lidar's yaw against the body. The launch assumes 0; within a degree or two is noise. Over 5° the script warns: check the lidar is not mounted rotated. |
| foot distance scale | Foot odometry's own error (~1.10: it counts distance short). It belongs to the robot, not the mount; a remount does not change it (`NAV_ODOM_DISTANCE_SCALE`, guide 15). |
| standing still | The lidar's tilt against gravity with the robot still: the mount itself. Pitch + = nose down. **This is what is compared with the setting.** |
| moving, averaged | The same while walking and turning. The mount reads ~0.6° steeper walking than standing (2026-11-09: 4.2° lying, 5.3° standing, 5.9° walking). The setting has been the walking value, so this is what it prints to paste. |
| configured | What `cloud_to_scan` levels by now, read from `nav_stack/config/nav2_quad.yaml` (`--config` to read another). |
| `LEVELLING MUST CHANGE` | Standing still is more than 1° from the setting, in pitch or roll. It prints the two lines to set. |

### 4.1 Put in the offset

On PASS, edit `~/.config/roverhub/nav.env` on the device and replace the two
lines with the printed ones:

```bash
nano ~/.config/roverhub/nav.env          # NAV_LIDAR_X=... and NAV_LIDAR_Y=...
~/roverhub/roverhub-edge/scripts/nav_service.sh --dry-run    # lidar_x:= lidar_y:= show the new values
```

To make them the default for every device instead, change `lidar_x` /
`lidar_y` in `nav_stack/launch/nav.launch.py` and its docstring, and
`deploy/nav.env.example`'s comment, in the repo.

### 4.2 Change the tilt, only if it says so

The levelling is not in `nav.env`: it is `floor_slope_x` and `floor_slope_y`
under `cloud_to_scan` in `nav_stack/config/nav2_quad.yaml`. Change it **in
the repo**, with the comment above it saying what was measured and when,
commit, and deploy with `update_edge.sh` (an edit made on the device is a
local change `check_edge_sync.sh` will flag). No rebuild: the nav workspace
links to the repo (guide 15 §2).

A much steeper mount brings the floor into the obstacle band sooner: re-check
`obstacle_range_max` against where the floor first becomes visible
(`nav_stack/README.md`, "What it sees") before using the obstacle cloud on it.

### 4.3 Restart the nav stack and the bridge together

With the robot **lying down** (a bridge restart lies a standing robot down):

```bash
sudo systemctl start roverhub-nav.service
sudo systemctl restart roverhub-bridge
~/roverhub/roverhub-edge/scripts/nav_check.sh    # TF base_link -> livox_level: the new x y
```

Both, every time (guide 15 §4.2): the bridge turns scan poses into
`base_link` poses through that transform, and a bridge and stack that
disagree about it reseed the robot ~0.2 m off. Then place the robot
(LiveOps › Set position) and do a short tap-to-walk with a turn in it: after
the turn, AMCL's pose should not jump.

## 5. When it fails

| Output | Do |
|---|---|
| `REFUSING: roverhub-nav.service is running` (or a driver, FAST-LIO2, AMCL, a bag) | Stop what it names (§2), run again. Start the service again afterwards (§4.3). |
| `no /livox/lidar after 20 s` | Lidar not powered or cabled, or still booting. Guide 13 §2, guide 11 §8. |
| `/foot_odom/data is not reaching this host` | Robot off, or its wired link down (guide 01). The fit cannot work without it. |
| `FAST-LIO2 publishes no /Odometry` | Read `~/calib_logs/<stamp>/fastlio.log`. Guide 12 §8. |
| `a process died during the recording` | The logs in `~/calib_logs/<stamp>/` say which. |
| `FAIL: only N turning windows` | Not enough turning. Run again and turn more: half and whole turns, slowly, both ways, for at least a minute. |
| `FAIL: median residual ... over 0.05 m` | The two odometries disagree beyond the mount: FAST-LIO2 drifted (moved during the opening stand, a fast spin, a featureless view), the robot slipped, or the clock jumped mid-recording (`the clock is still not synchronised` earlier on). Run again, slower, with geometry in view. |
| `NO still stretch of 2 s` | The robot was never still for 2 s: the tilt is not measured. Stand it still at the start and the end. The offset is unaffected. |
| `NOTE: the lidar's heading is ... off` | Over 5° of yaw between lidar and body. The launch assumes 0, so either the mount is rotated (fix it) or the run was poor (run again). |
| `LEVELLING MUST CHANGE` on a mount you did not touch | Was the floor level? The tilt is against gravity, so a sloping floor reads as a tilted lidar. Run on a level floor before changing anything. |

## 6. How it works

`scripts/calibrate_lidar_mount.sh` starts the Livox driver in CustomMsg mode
and FAST-LIO2 exactly as `scripts/survey/start.sh` does, records
`/Odometry`, `/foot_odom/data` and `/livox/imu` to an mcap bag, and stops each
with SIGINT, the bag first so it writes a valid footer. It commands nothing
on the robot.

`nav_stack/localiser/fit_lidar_offset.py` then compares the robot's foot
odometry with FAST-LIO2's over 3 s windows. On a straight walk the lidar and
the body move alike; turning on the spot, the lidar sweeps a chord of
2·d·sin(θ/2) round `base_link`, and that is what reveals d. It solves the
planar hand-eye equation `(R_A − I)·d + s·t_A = R_x·t_B` for the offset d,
the lidar's heading R_x and foot odometry's scale s, by least squares with a
soft-L1 loss. Its header has the details and the 2026-11-13 results; its
header also says why the answer is the lidar's IMU rather than its optical
centre.

The tilt is the mean of the accelerometer — which reads "up" at rest —
over the stretches where the gyro stays under 0.1 rad/s for 2 s or more:
`floor_slope_x = −a_x / a_z`, `floor_slope_y = −a_y / a_z`, the same as
`scripts/survey/imu_tilt.py`. That is the lidar's frame because FAST-LIO2's
`mid360.yaml` has the IMU's axes equal to the lidar's (`extrinsic_R` =
identity).

A fix found while writing this: the fit has two mirror answers with equal
residual, (d, s, θ) and (−d, −s, θ+180°), and which one the old script printed
was decided by rounding. On synthetic data its all-windows line came out as
x −0.234 with scale −1.10. The script now always returns the one with a
positive scale. The 2026-11-13 turning-window numbers were the right one.
