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

**Since 2026-11-16 the robot also measures the first two by itself during
normal work**, and the console can apply them without restarting anything:
Systems › Sensors, Off / Suggest / Auto. That is §7; this script (§3) stays
the way to get a first, careful number after a remount. Once anything has
been applied from the console, `~/.config/roverhub/lidar_mount.json` holds
the mount and **overrides** `NAV_LIDAR_*` and `floor_slope_*` (§8).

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

## 7. Automatic calibration: the robot measures while it works

*Added 2026-11-16, tested offline only (synthetic turns ray-cast in the
recorded office map, `robot_bridge/tests/test_calib_relay.py`,
`test_mount_estimator.py`, `test_lidar_calibration.py`; the live mount in
`nav_stack/tests/test_live_mount.py`). Correct this section from the first
run on the robot.*

The bridge keeps the same two measurements as §3 going during normal work,
from what the nav stack already has — no bag, no FAST-LIO2:

- **The offset, from turns on the spot.** Every time the robot stands still,
  turns at least 30° while its body stays within 0.3 m, and stands still
  again (Nav2 turning to face a goal and then pausing, or an operator turning
  it round), the nav relay matches the scan from before the turn against the
  scan from after it. The lidar's motion between them comes from the scans
  alone; the body's from odometry. The same equation as the fit (§6) then
  gives the lidar's x and y from that one turn. Each turn is one measurement;
  the estimate is their robust average over the newest 40, with a ± that
  shrinks as turns add up.
- **The tilt, from the lidar's accelerometer standing still** — every 2 s in
  which odometry says the robot is still and the IMU's gyro stays under
  0.1 rad/s, the same rule as §3.

The robot must **stop** before and after a turn: a turn that flows straight
into a walk gives nothing. Turns of 60–180°, slowly, are the most useful.

**When the estimate counts ("confident"):** at least **8 turns** kept, at
least **3 each way** (left and right), and the ± under 1.5 cm on x and y. The
tilt needs **5 still stretches** (10 s standing still) and a ± under 0.3°.
Until then the console shows the numbers but never says they differ, and
auto never applies them. In practice: about ten turns on the spot, both ways,
with a pause after each.

**The modes** (Systems › Sensors):

| Mode | What happens |
|---|---|
| Off | Nothing measured; the estimate is cleared. |
| Suggest (default) | Measured and shown beside the mount in use, with ± and the number of turns. When a confident estimate is more than 3 cm or 1° from the mount in use, the bell says so and the panel offers *Apply measured*. Nothing changes until someone applies it. |
| Auto | As Suggest, and the bridge applies a clear difference itself — only while nothing is running (no mission, nav goal, survey or driver) and the robot is not walking, at most once a minute and by at most 10 cm / 5° per change, so a wrong estimate creeps rather than jumps. Height and yaw are never changed by auto. |

*Edit values* types x, y, height and tilt; it is applied at once in any mode.
Every change goes into *History* (newest first, 20 kept), and *Revert* puts an
older entry back. The first change also records the mount it replaced, so the
launch defaults are always one Revert away.

⚠️ The tilt measured standing still is not the tilt walking: on 2026-11-09 the
mount read 5.3° standing and 5.9° walking, and the shipped levelling is the
walking value. The difference is under the 1° that counts as "differs", so
Suggest stays quiet on that mount; a remount that changes the tilt is still
measured standing.

What the bridge logs (`journalctl -u roverhub-bridge`): `lidar calibration:
turn of 90 deg kept (7 so far)` or `turn not used (<why>)`, and `lidar mount
now x … (manual by …)`. The reasons a turn is not used:

| Reason | Means |
|---|---|
| `small_turn` | Under 30°. |
| `turn_disagrees` | The scans and odometry disagree by more than 3° on how far it turned: a slip, or a bad match. |
| `poor_match`, `match_poor_fit` | The two scans do not fit each other well (people moving, glass, too little in view). |
| `match_ambiguous` | The view slides along itself — a long featureless corridor. Turn somewhere with corners. |
| `match_few_points` | Too little in range. |
| `out_of_range` | The answer is over 1 m: something went badly wrong in that turn. |
| `match_no_map`, `match_no_scan` | The relay had no scan (or no map) to match against: are the lidar and nav running? |
| `match_failed`, `malformed` | The match failed for another reason, or the relay's line made no sense. |

**What the console shows of this (schema 0.0.25, 2026-11-18).** Systems ›
Sensors lays the mount out as three steps — tilt, forward/sideways position,
height and direction — instead of two columns of numbers. The status the
bridge publishes now says how many turns were kept **each way**
(`turns_left` / `turns_right`; left = counter-clockwise), whether the offset
and the tilt are **confident** (`offset_confident` / `tilt_confident`), and
the **newest turn** it saw, kept or refused with one of the reasons above
(`last_turn`). So the position step shows "turn n/8" with a bar for each
direction against the 3-each-way target, and a refused turn says why within
a second — a new turn, kept or not, publishes at once rather than on the
estimate's 10 s cadence, and the status is published even when the only
thing to say is a refusal. Each step has its own Apply (the tilt step applies
pitch and roll only; the position step x and y only). The last turn is not
persisted: after a bridge restart the console shows none until the next turn.
A bridge older than 0.0.25 leaves those fields empty and the console shows
the total only.

The estimate (the newest 40 turns and 60 still stretches), the mode and the
history are kept across restarts in
`~/.local/state/roverhub/lidar_calibration.json`. `NAV_CALIBRATION=false` in
the bridge's environment stops the nav relay measuring at all (it costs a
/livox/imu subscription and one scan match per turn).

## 8. The live mount file — no restart

Applying a mount from the console writes `~/.config/roverhub/lidar_mount.json`
(atomically; never edit it by hand — use the console, or delete it):

```json
{"x_m": 0.234, "y_m": 0.015, "z_m": 0.25, "roll_deg": 0.0,
 "pitch_deg": 5.91, "yaw_deg": 0.0, "source": "manual", "by": "...", "at": "..."}
```

Two nav nodes re-read it within a second, so it takes effect **without
restarting nav or the bridge** (§4.3 is for `nav.env` / `nav2_quad.yaml`
changes only):

- `lidar_mount_tf` (it replaced the launch file's static transform) publishes
  `base_link -> livox_level` from it: x, y, z and yaw.
- `cloud_to_scan` levels the cloud by its pitch and roll (instead of
  `floor_slope_x/_y`), crops the robot's body with its x, y and yaw, and
  cuts the obstacle band with its z.
- AMCL takes the new pose too: while the file is in use the scan is stamped
  `livox_level_<8 hex>` (one name per mount), because AMCL reads a scan
  frame's pose only the first time it sees that frame name. Expect `/scan`'s
  `frame_id` to change when the mount does; a second of TF warnings at the
  switch is normal.

**No file = exactly the stack as before**: the launch arguments
(`NAV_LIDAR_X/_Y/_Z`), `floor_slope_x/_y`, and plain `livox_level`. To go
back to that, delete the file (`rm ~/.config/roverhub/lidar_mount.json`).
While the file exists, editing `NAV_LIDAR_*` or `floor_slope_*` changes
nothing — the file wins.

Check what is in use:

```bash
cat ~/.config/roverhub/lidar_mount.json
ros2 run tf2_ros tf2_echo base_link livox_level        # the file's x y z
ros2 topic echo --once /scan --field header.frame_id   # livox_level_<hex> while the file is in use
journalctl -u roverhub-nav --since -10min | grep -i mount   # "from the mount file" / "mount file NOT used: <why>"
```

A file that cannot be read or holds a value out of range is ignored whole
(both nodes log `mount file NOT used: <why>`) and the launch arguments are
used.

**Deploying this the first time needs one rebuild** — `setup.py` gained the
`lidar_mount_tf` node: `cd ~/roverhub/nav_ws && colcon build --symlink-install
--packages-select nav_stack` (guide 15 §2), then restart the nav service.

## 9. Testing automatic calibration on the robot

With the lidar back in the backpack, nav running (guide 15), and the console
on a bridge at schema 0.0.23:

1. **Nothing changed by default.** Before touching Sensors: no
   `~/.config/roverhub/lidar_mount.json`; `tf2_echo base_link livox_level`
   shows the `NAV_LIDAR_*` values; `/scan`'s frame is `livox_level`. Systems
   › Sensors shows mode Suggest and *in use* equal to those values, pitch
   ≈ 5.9°.
2. **The tilt.** Stand the robot still for 15 s. Sensors shows a measured
   pitch and roll with a ± and the still count rising. Compare with §3's
   "standing still" line if you have one; they should agree within ~0.3°.
3. **The offset.** Place the robot (Set position) where walls and corners are
   in view, then turn it on the spot with a pause after each turn: 90° left,
   pause, 90° right, pause, 180° left, pause, 180° right … ten turns. The
   journal shows `turn … kept (n so far)`. After 8+ turns, both ways, the
   measured x/y should be within ~2 cm of §3's fit (0.234, 0.015 on the old
   mount) with a ± of 1 cm or less.
4. **Suggest.** If the mount really moved (the tilted case), the bell should
   say the lidar's position differs; if not, it stays quiet. To force it,
   *Edit values* with x 0.10 and watch the bell (the estimate is already
   confident, so it shows at once).
5. **Apply without a restart.** *Apply measured* (or Edit values). Within a
   second: the file exists, `tf2_echo` shows the new x/y, `/scan`'s frame is
   `livox_level_<hex>`, the nav journal says "from the mount file". Do a
   tap-to-walk with a 90–180° turn in it: AMCL's pose should not jump after
   the turn (guide 15 §4.2's symptom).
6. **Revert.** History › the `default` entry › Revert: back to step 1's
   values (`/scan` is then `livox_level_<another hex>`, since a file now
   holds the defaults). Deleting the file returns to plain `livox_level`.
7. **Auto, bounded.** Edit x to 0.10, set mode Auto, leave the robot idle and
   still: within a minute x moves to 0.20 (one 10 cm step), a minute later to
   the measured value; History shows `auto` entries. Start a walk or take
   control: nothing is applied while it runs.
8. **A restart keeps it.** Restart the bridge: the mode, history and turn
   count come back. Restart nav: the file's mount is used from the start.
