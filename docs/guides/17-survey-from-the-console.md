# 17 — Survey a site from the console

*Started 2026-11-16 at the desk, while the lidar was out of the robot. Nothing
here has run on the device yet. Correct this guide from what happens the first
time.*

<!-- Sections before "After the survey" (starting a survey, driving it, the live
map, Stop & save, the lidar hand-over with Nav2) are written by the survey
controller's author (robot_bridge/survey_controller.py). The section below is
the post-survey pipeline's (survey_pipeline/). Keep both headings as they are:
each author edits only their own. -->

## Before the first survey: what the robot needs

A survey from the console runs the same programs as the hand-run survey in
guide 12 (`scripts/survey/start.sh` and `stop.sh`), started by the bridge.
On the edge device, once:

1. **Deploy** the bridge, `shared/` at schema **0.0.23** and the nav stack
   together (`scripts/update_edge.sh`, guide 07 §2.4). A bridge on older
   `shared/` refuses every survey command with *surveys are not available*.
2. **Restart the nav unit once** so it runs the new `nav_service.sh` (the one
   that lends the lidar). Without sudo: `kill -INT $(systemctl show -p MainPID --value roverhub-nav.service)`.
3. In `robot_bridge/.env` nothing is required. The defaults:

   | Setting | Default | What it is |
   |---|---|---|
   | `SURVEY_ROOT` | `~/surveys` | One folder per survey (`<survey id>/bag`, `cameras/`, `map.pcd`, `survey.json`, `logs/`). The pipeline reads the same variable |
   | `NAV_PAUSE_FILE` | `~/.local/state/roverhub/nav.pause` | The file that makes the nav stack lend the lidar. Must be the same path in the bridge and the nav unit; leave both at the default |
   | `SURVEY_PYTHON` | `NAV_PYTHON`, else `scripts/ros2_python.sh` | Runs the live map (`survey_map.py`): needs rclpy and numpy |
   | `SURVEY_MAX_DURATION_S` | 3600 | A survey still recording after this is stopped and saved by itself |
   | `SURVEY_MIN_FREE_GB` | 2 | Below this a survey is refused; below half of it a recording is stopped and saved |
   | `SURVEY_NAV_YIELD_TIMEOUT_S` | 45 | How long a start waits for the nav stack to let go of the lidar |

4. Restart the bridge (`sudo systemctl restart roverhub-bridge`, or
   `kill -INT` its MainPID). It publishes `survey/status` = `idle` once.

Check: `mosquitto_sub -h <broker> -p 1884 -t 'roverhub/+/+/survey/status' -v -C 1`
shows `"state":"idle"` for the robot.

## Starting a survey

In the console: **Missions › Maps › Survey** (or LiveOps › More › Start
survey). Give it a name; cameras are **off** unless you pick one. The robot
must **stand still** while it starts: FAST-LIO2 fixes gravity in its first
2–3 s, and the live map takes "down" from the same seconds.

What the robot does, as `survey/status` shows it:

| State | What happens | Time |
|---|---|---|
| starting | The bridge writes the pause file. The nav unit sees it within a second, stops its lidar driver and Nav2 **and stays up**, waiting. Once no `livox_ros_drive` is left, `start.sh` starts the survey's driver (CustomMsg), the bag and FAST-LIO2, then the camera bag if asked | ~10–25 s |
| recording | The live map starts. Drive the robot with the ordinary controls (Take control, the drive bar, the remote). | |

A start is refused, with the reason in the toast, when:

| Code | Why |
|---|---|
| `REJECTED_RUN_ACTIVE` / `REJECTED_NAV_GOAL_ACTIVE` | A mission run (also a paused one) or a walk to a point is going: stop it first |
| `REJECTED_NOT_CONTROL_OWNER` | Someone else holds control. Whoever holds it may start one |
| `REJECTED_ESTOP` | The E-Stop is latched |
| `REJECTED_LOW_BATTERY` / `REJECTED_BATTERY_UNKNOWN` | A survey is new work (battery tier 3) |
| `REJECTED_SURVEY_BUSY` | A survey is already starting, recording or being processed |
| `REJECTED_SURVEY_EXISTS` | That survey id was already recorded on this robot |
| `REJECTED_DISK_FULL` | Less than `SURVEY_MIN_FREE_GB` free under `SURVEY_ROOT` |
| `REJECTED_SURVEY_UNAVAILABLE` | The device's `shared/` is older than 0.0.23 |

A start that fails after it was accepted ends **failed** with the reason, the
pause file removed (nav comes back) and anything it started stopped. The
common one: *the lidar is still in use (livox_ros_drive) after 45 s: the nav
stack did not let go of it* — a nav stack started by hand (`nav_up.sh`)
ignores the pause file; stop it with `scripts/nav_down.sh`.

**`FAILED: no /livox/lidar after 20 s` while the lidar works** (2026-11-19,
rover-jetson; fixed in edge after `3739ee3`). The survey's driver started and
published within 3 s (`~/.local/state/roverhub/survey-run/driver.log`: "livox/lidar
publish use livox custom format"), but `start.sh` never saw the topic. The
survey scripts ran on CycloneDDS's default discovery (`env.sh` unset
`CYCLONEDDS_URI`), and with three interfaces up (WiFi, the robot link
`enP8p1s0`, the lidar's USB adapter) the default found nothing, not even the
driver on the same host. `env.sh` now uses the robot-link config
`~/.config/roverhub/cyclonedds.xml` (from `scripts/setup_dds_env.sh`), the
same file the nav stack and the bridge use. The bridge's live-map child gets
the same file, and `start.sh` checks for the topic with `--no-daemon`, so a
`ros2` daemon left over from another shell cannot answer for it. Needs the
bridge restarted after the deploy (the live map runs from the bridge). Check
by hand, read-only:

```bash
ssh rover@10.0.12.116 "source ~/.local/state/roverhub/survey-run/env.sh; echo \$CYCLONEDDS_URI; timeout 15 ros2 topic list --no-daemon | grep -c ."
```

It should print the `cyclonedds.xml` path and a count well above 2 while the
nav stack runs. A count of 2 is the fault: only the query's own topics.

## While recording

- **The live map** (`survey/map`, every ~2 s): seen-and-open floor, things
  0.15–1.6 m above the floor, unseen; the robot and its path. It is in the
  survey's own frame and only shows coverage — the saved map is levelled and
  checked in the cloud afterwards. It is levelled from the lidar's IMU in the
  first second, and heights are from the floor under the robot (measured from
  the scans; 0.45 m until it is).
- **The status line** (`survey/status`, every second): time, covered m²
  (the open area), path length, the lidar's and FAST-LIO2's rates (~10 Hz
  each when healthy), bag size, and **drift**:

  | Drift | Means |
  |---|---|
  | unknown | Not enough of what was mapped ≥ 30 s ago is in view yet |
  | good | Walls come back where they were first mapped |
  | watch | Part of them do not: drive back over known ground, slowly |
  | bad | They come back elsewhere: the map is probably bent. Save it and check it, or discard and start again |

  The thresholds are first guesses from synthetic scans
  (`robot_bridge/tests/test_survey_map.py`); a crowd walking past lowers it
  like drift would.
- **Refused while recording:** walk to a point, Set position, start a
  mission, resume a run — `REJECTED_SURVEY_ACTIVE`. Nav2 is not running: the
  lidar is the survey's. Driving, standing, sitting, gestures, lights, speech
  and E-Stop all work.
- **E-Stop** stops the robot and does **not** stop the recording. Afterwards
  choose Stop & save or discard as usual.
- **By itself** the survey is stopped and saved after
  `SURVEY_MAX_DURATION_S`, or when the disk falls below half of
  `SURVEY_MIN_FREE_GB`.

The live map's cost, measured on rover-jetson 2026-11-16 with synthetic
20,000-point scans (the module piped to its Python, nothing installed): 9 ms
per processed scan and 1.4 ms per map frame, so ~2 % of one core at 2 scans/s.
Not yet measured: receiving FAST-LIO2's dense `/cloud_registered` (~20k points
at 10 Hz, all of it received, only 2 a second unpacked). Check it the first
time (`top -p $(pgrep -f survey_map.py)`).

## Stop & save, or discard

- **Stop & save**: `saving` — `/map_save` while FAST-LIO2 still runs (the only
  way the map reaches disk, guide 12 §5), then the recorders stop; the pause
  file goes and **nav comes back by itself** (driver, then Nav2, ~10 s;
  AMCL then waits for Set position). Then the pipeline (below). If no map was
  written, the survey ends **failed** and the recording is kept.
- **Discard**: the recorders stop without saving and the survey's folder is
  deleted. Nav comes back the same way.
- A stop is accepted from anyone, under the E-Stop latch, at any battery.
- **Set position after every survey.** Once a survey is recording, the
  robot's saved position (guide 15 §6.3) is cleared: it is driven with
  nothing localising it, so the old one would be wrong. When nav comes back
  AMCL has no position and nothing is restored. Saving starts again after the
  next Set position the lidar confirms. A survey that fails before recording
  leaves the saved position alone.

## If the bridge restarts mid-survey

The survey never keeps the lidar. The bridge's own unit takes the recorders
down with it (they are in its cgroup). The bridge that starts next finds
`<BRIDGE_STATE_DIR>/survey-active.json`, runs `stop.sh --no-save` for
whatever is left, removes the pause file and publishes **failed** — *the
bridge restarted during the survey — the recording is kept (<folder>)*.
After a **reboot** the pause file's `boot_id` is not this boot's, so the nav
unit ignores it even before the bridge is up.

## After the survey: what the robot does with the recording

When you press **Stop & save**, the robot saves FAST-LIO2's map, stops
recording, gives the lidar back to Nav2, and then makes a **draft map** from
the recording by itself. You do not copy anything off the robot. The console
shows each step under the survey's state, and the survey ends **done** with
the draft map's name, or **failed** with the reason.

### What it does, step by step

The console shows these words while it works. The times are for a 6-minute
survey on rover-jetson (see "How long it takes" below).

| Step shown in the console | State | What happens | Time |
|---|---|---|---|
| checking the recording | processing | The lidar bag and FAST-LIO2's map are both there | instant |
| reading the path the robot walked | processing | FAST-LIO2's path, from the bag | ~2 s |
| reading the map | processing | The map, re-written as plain x, y, z (a third of FAST-LIO2's file) | ~2 s |
| finding things that moved | processing | Every scan in the bag is checked for things that were there and then gone: people walking past (`docs/superpowers/specs/2026-11-16-moving-object-removal.md`) | ~4–5 min |
| uploading the map | uploading | The map, the path and the moved list go to the cloud | seconds on the office LAN |
| levelling and checking the map in the cloud | uploading | The cloud levels the map (the lidar's mount tilt is in every FAST-LIO2 map), builds the map grid, and runs the quality check | ~1 min |
| building where the robot can walk | processing | The planning grid, on the robot, in the levelled map's exact cells | ~30 s |
| uploading where the robot can walk | uploading | The planning grid goes to the cloud | seconds |
| tidying old recordings | processing | Old recordings are removed (see "What is kept on the robot") | instant |

The draft map arrives in **Missions › Maps** with:

- **the map** (the grid the robot localises on, and the 3D view);
- **the moved list**: spots where something moved during the survey, in amber.
  Nothing is taken out of the map yet. Review each spot in the map editor and
  choose **Keep** or **Remove**. Until you remove it, a moved spot is still an
  obstacle in the planning grid, which is the safe side;
- **the planning grid**, made only from where the robot walked (within 1.5 m
  of the path, in plain sight of it). It does not use zones to make space
  free. Draw the boundary as a geofence and the stairs and drops as zones
  before you activate the map.

**Find moving things again** in the map editor re-runs the moving-object
search on this robot with another sensitivity. It takes a few seconds,
because the robot keeps the search's evidence (`counts.npz`). It replaces the
map's moved list and its points. Spot names (b001, b002, …) start again from
1, so a spot you kept earlier can come back under a new name.

### How long it takes

Measured on rover-jetson on 2026-11-16, read-only, with the bridge running and
the search at low priority (`nice 10`), on the office survey of 2026-11-09
(`room_20261109_1810`: 5,323 scans, 2.76 M map points):

| Part | Per scan | 6-minute survey (3,600 scans) |
|---|---|---|
| Reading the bag | 340 MB/s | ~5 s per pass, 3 passes |
| First pass (what each scan hit) | 25 ms | ~1.5 min |
| Second pass (what each scan saw through) | 40–45 ms | ~2.5–3 min |

So **a 6-minute survey takes about 6–7 minutes** from Stop & save to the draft
map: about 4–5 minutes for the search and 1–2 minutes for the rest. The rest
was estimated, not measured on the device: the cloud's job, and the planning
grid on 2 M points. A 9-minute survey takes about 9 minutes. Memory peaks
around 2 GB. The Jetson has about 6 GB free with Nav2 running.

The robot stays usable meanwhile. The pipeline runs as its own process at low
priority. The bridge (E-Stop, drive, telemetry) and Nav2 keep their cores. If
the robot runs out of memory, only the survey run fails; the bridge keeps
running.

### Where the files are

One folder per survey, `~/surveys/<survey id>/` (`SURVEY_ROOT` changes the
place):

```
bag/          the lidar recording (rosbag2, /livox/lidar + /Odometry + IMU + foot odometry)
cameras/      the camera recording, only if cameras were on
map.pcd       FAST-LIO2's map, written by /map_save
survey.json   what was asked: name, floor, map, cameras, when
pipeline/     the pipeline's work:
  cloud.pcd     the map as x,y,z            track.csv    the path walked
  counts.npz    the moving search's evidence (for Find moving things again)
  moved.json    the moved list              moved.pcd    its points
  moved.png     top-down: still in grey, moved in amber
  planning/     the planning grid and its report (floor0_planning.json, .png)
  result.json   how the run ended           pipeline.log everything it printed
```

Everything is in the survey's **raw** frame (FAST-LIO2's start pose, tilted by
the lidar's mount) except `pipeline/planning/`, which is in the map's levelled
frame.

### What is kept on the robot

After every survey the robot removes old files:

1. **Recordings** (`bag/`, `cameras/`, `map.pcd`, about 1.1 GB for a 6-minute
   lidar-only survey, plus ~455 MB a minute with the front camera) are kept
   for the **5 newest surveys**,
2. and only while they fit in **30 GB** together. The oldest go first. The
   newest recording is never removed, even if it alone is larger.
3. **Results** (`pipeline/`, 40–60 MB) are kept for the **20 newest
   surveys**. That is enough for **Find moving things again**, which needs
   only `cloud.pcd` and `counts.npz`. Older survey folders are removed.

A survey that is being processed is never touched. To keep one for good:

```bash
touch ~/surveys/<survey id>/KEEP
```

To change the limits, set these in `robot_bridge/.env` and restart the
bridge: `SURVEY_KEEP_RECORDINGS` (5), `SURVEY_KEEP_GB` (30),
`SURVEY_KEEP_RESULTS` (20). To see what would go without removing anything:

```bash
cd ~/roverhub/roverhub-edge
robot_bridge/.venv/bin/python -m survey_pipeline retention --dry-run
```

### When it fails

The survey ends **failed** with one of these reasons. The recording is always
kept.

| The console says | What it means | What to do |
|---|---|---|
| FAST-LIO2's map is missing … /map_save | The map was not saved. FAST-LIO2 writes it only when /map_save is called while it runs (guide 12 §5) | The recording is still there, but the map cannot be remade from the console yet. See "Making the map again by hand" |
| … is empty: publish.map_en must stay true | FAST-LIO2 ran with `publish.map_en: false` | Fix `mid360.yaml` (guide 12 §5) and survey again |
| the survey's lidar recording (bag/) is missing | The bag recorder did not start | The survey folder has no `bag/`. Look at the bridge's log for the start |
| could not reach the cloud at … The recording is kept | The network or the backend is down | Retry by hand (below) once the cloud is back |
| the cloud answered 401 … CLOUD_API_KEY | Sign-in is on and this robot's key is wrong or missing | Set `CLOUD_API_KEY` in `robot_bridge/.env` to this robot's entry in the backend's `DEVICE_KEYS` |
| the cloud answered 403 … does not know which site … try again | The backend restarted and the bridge has not registered yet | Wait a minute, retry by hand |
| the cloud could not make a map from the survey: … | The cloud refused the survey, with its reason (for example a floor tilted more than 15°) | Read the reason. A tilt this large is not a mount tilt |

These are **warnings**. The draft map is made anyway, and the warning is in
`result.json`:

| Warning | Meaning |
|---|---|
| the search for things that moved could not run … | The map has no moved list. Its people are still in it as obstacles. Use delete boxes in the map editor |
| only N% of the map's points lie where the recording's returns landed … | The map and the bag are not from the same run. No moved list is sent |
| no planning grid was made (… the walked path is not one connected free area …) | Usually a tracking jump split the path. Look at `pipeline/planning/floor0_planning.png`. Draw the planning grid with the editor's brush |

### Making the map again by hand

On the robot, from `~/roverhub/roverhub-edge`, with the bridge's Python. The
cloud address, key, site and robot come from `robot_bridge/.env`:

```bash
PY=robot_bridge/.venv/bin/python
# Retry after a failure. Finished steps are not repeated: after a failed upload
# it goes straight to the upload.
$PY -m survey_pipeline process ~/surveys/<survey id>
# Everything again, from the recording:
$PY -m survey_pipeline process ~/surveys/<survey id> --fresh
# Replace a floor of an existing map instead of making a new one:
$PY -m survey_pipeline process ~/surveys/<survey id> --map-id <map id> --floor 0
# The moving search again, at another sensitivity (0 = only the clearest, 1 = anything):
$PY -m survey_pipeline find-moving <survey id> --map-id <map id> --sensitivity 0.7
```

Progress is printed to the terminal, and the result as JSON at the end. A new
map is named `map-<name>-<survey id>`, so two surveys called "Office" never
replace each other.

If the map was never saved, it cannot be made from the bag by this tool. Re-run
FAST-LIO2 on the bag (`scripts/survey/replay.sh`, guide 12 §7), save with
`/map_save`, copy the file to `~/surveys/<survey id>/map.pcd`, then run
`process`.

### What it needs on the robot

Nothing to install. It runs on the bridge's own Python (`robot_bridge/.venv`),
which has numpy. It reads the bag with its own small reader
(`survey_pipeline/mcap_lite.py`), because the `mcap` package is not on the
device. That reader was checked read-only on rover-jetson against
`room_20261109_1810`: 1,500 scans of 19,999 points, at 340 MB/s.

It reads bags with uncompressed chunks, which is how `ros2 bag record -s mcap`
writes them by default. If someone adds compression to the recording, the
search stops with a message naming the missing module (`lz4` or
`zstandard`).

### Why the cloud levels the map, not the robot

FAST-LIO2's map is tilted by the lidar's mount (4.84° on the office survey).
The cloud already levels every uploaded survey and writes down the rotation it
used (`survey.json` on the map's floor). The robot uploads the map, the path
and the moved list **untilted** and lets the cloud level all three together.
Then it reads that rotation back to build the planning grid. If both levelled,
the cloud would level a map that is already almost level, and a small leftover
tilt (over 0.1°) would rotate it a second time without the robot knowing.
With one levelling, done once and read back, every layer lands in the same
frame.

### Honest limits

- **Nothing here has run with the lidar on the robot.** The reader and the
  timing were checked on a real bag; the whole chain was checked against
  synthetic surveys and the real backend's map endpoints on a laptop.
- **The search trusts FAST-LIO2's path.** FAST-LIO2 has no loop closure. If
  the survey drifted between two passes, a wall's second copy can be "seen
  through" its first and marked as moved. Look at the amber before you remove
  anything.
- **It can mark real things as moved**: glass hit only face-on, the far treads
  of an open stair, a door open in one pass and shut in the next. That is why
  nothing is removed until you choose **Remove**.
- **The planning grid is the walked mode only.** Boundary mode (anywhere
  inside a drawn geofence) needs the geofence in this survey's frame. Make it
  in the map editor after drawing one.
- `survey_bag.py` assumes the lidar sits where FAST-LIO2's `mid360.yaml` says,
  relative to its own IMU. A tilted mount in the new backpack does not change
  that, because the IMU is inside the lidar.

### Verifying it on the robot when the lidar is back

1. Deploy (`scripts/update_edge.sh`). The pipeline is
   `roverhub-edge/survey_pipeline/`. Nothing to install.
2. Check it imports with the bridge's Python, with no network calls:
   `robot_bridge/.venv/bin/python -c "import survey_pipeline, numpy; print('ok')"`.
3. Survey a room for about 2 minutes from the console with Cameras off. During
   it, have one person walk across an aisle in front of the robot twice. Put a
   box down halfway and leave it there.
4. Press **Stop & save**. Watch the steps above appear in the console. Time
   them, and write the real times into the table above.
5. Expect **done**, a draft map `map-<name>-<survey id>`, and on it a moved
   list with spots along the person's two crossings, and none on the box or
   the walls. Expect a planning grid that is white along the path.
6. On the robot: `cat ~/surveys/<survey id>/pipeline/result.json` shows no
   warnings. `pipeline/moved.png` shows the crossings in amber.
7. In the map editor, press **Find moving things again** at a higher
   sensitivity. Expect it back in a few seconds, with as many spots or more.
8. Unplug the network cable before pressing Stop & save on a second short
   survey. Expect **failed** with "could not reach the cloud … The recording is
   kept". Plug it back in, then run `python -m survey_pipeline process
   ~/surveys/<id>`. Expect the upload without a second search:
   `pipeline/counts.npz` keeps its old time (`ls -l --time-style=full-iso`).
9. `python -m survey_pipeline retention --dry-run` lists nothing until there
   are more than 5 recordings.

## Verifying the survey controls on the robot when the lidar is back

The starting, recording and hand-over half (robot_bridge/survey_controller.py,
survey_map.py, scripts/nav_service.sh). Do it before the pipeline's checks
above. The test space is tethered: drive in small loops only.

1. **Deploy and restart** (section "Before the first survey"). Check:
   `journalctl -u roverhub-nav -n 5` ends `up (driver …)`, and
   `survey/status` reads `idle`.
2. **Hand-over without the console.** On the device:
   `printf 'boot_id=%s\n' "$(cat /proc/sys/kernel/random/boot_id)" > ~/.local/state/roverhub/nav.pause`.
   Within ~2 s the nav journal says *a survey asked for the lidar … the lidar
   is free* and `pgrep -x livox_ros_drive` finds nothing; `systemctl is-active roverhub-nav` still says `active`.
   `rm ~/.local/state/roverhub/nav.pause`: *taking the lidar back*, then
   `up (driver …)` again. Do this twice.
3. **Stale pause.** Write the file with `boot_id=old` and restart the nav unit
   (`kill -INT` its MainPID): it starts normally and logs *ignoring … written
   before this boot*. Remove the file.
4. **First survey, cameras off.** Robot standing still, Start survey. Expect
   `starting` → `recording` within ~25 s; `pgrep -x fastlio_mapping` and
   `ls ~/surveys/<id>/bag` exist; no `/camera` topic in
   `~/surveys/<id>/logs/bag.log` after the stop. The live map appears within
   ~5 s; the walls are where they are; lidar and odometry rates ~10 Hz.
5. **Refusals while recording.** Tap a point on the map, Set position, Run now
   on a mission: each refused *a survey is recording* (`REJECTED_SURVEY_ACTIVE`).
   Take control and drive a 2 m loop: works.
6. **E-Stop mid-survey.** Press E-Stop: the robot stops, `survey/status` stays
   `recording`. Release E-Stop.
7. **Drift.** Drive away and back over the start (> 30 s apart): drift reads
   `good`. Note what it reads after a long loop, and write it here.
8. **Cost.** `top -b -n 3 -p "$(pgrep -f survey_map.py)"` while driving: note the
   %CPU here (the desk estimate, without the DDS receive, is ~2 % of one core).
9. **Stop & save.** `saving` → the pipeline's states; within ~15 s of
   `saving` the nav journal says *taking the lidar back* and `up (driver …)`.
   `~/surveys/<id>/map.pcd` exists and is not empty.
10. **Cameras.** A second short survey with cameras `front`: `~/surveys/<id>/cameras`
    exists and `ros2 bag info` shows `/camera/camera0/image_compressed`.
    Discard it: the folder is gone, nav comes back.
11. **Restart mid-survey.** Start a third survey; once `recording`,
    `sudo systemctl restart roverhub-bridge`. Expect `survey/status` =
    `failed` *the bridge restarted during the survey — the recording is kept*,
    no `livox_ros_drive`/`fastlio_mapping` left from the survey, the pause file
    gone and nav back up by itself.
12. **Time limit.** With `SURVEY_MAX_DURATION_S=60` in `.env` (restart the
    bridge), a survey stops and saves itself after a minute. Put it back.
