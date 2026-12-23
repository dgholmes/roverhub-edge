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

1. **Deploy** the bridge, `shared/` at schema **0.0.23** (**0.0.29** for the
   buttons in "Making the map ready") and the nav stack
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
   | `SURVEY_REBUILD` | true | Rebuild the map from the recording after Stop & save ("Rebuilding the map from the recording" below). `false` uses the live map, as before 2026-11-19 |
   | `SURVEY_REBUILD_RATE` | 1.0 | `ros2 bag play --rate` for the rebuild; its one retry runs at half of it. A survey started with a **Rebuild speed** (schema 0.0.63) uses that instead: full 1.0 once, half 0.5 once, or full then half |
   | `SURVEY_REBUILD_DOMAIN_ID` | 78 | The rebuild's own ROS domain. Not 77: the hand replays use that one |
   | `SURVEY_REBUILD_KEPT_UP` | 0.99 | Poses per lidar scan the rebuild must reach to be used |
   | `SURVEY_REBUILD_TIMEOUT_FACTOR` / `_MARGIN_S` | 1.5 / 180 | One attempt may take factor × the survey's length ÷ rate, plus the margin |
   | `SURVEY_REBUILD_EARLY_STOP` | false | Stop a first rebuild pass that can no longer keep up and start the half-rate pass at once ("Stopping a pass early" below). `false` only notes in `rebuild.json` when it would have stopped. Not run on a robot yet |
   | `SURVEY_LEGS_CHECK` | true | Check each rebuilt path against the robot's leg odometry ("Checked against the legs" below). `false` uses the first rebuild that kept up |
   | `SURVEY_REBUILD_PREVIEW` | true | Show the map being rebuilt, and its poses for the scans played, on the Survey page ("Watching the rebuild" below). `false` turns the preview map off |

4. Restart the bridge (`sudo systemctl restart roverhub-bridge`, or
   `kill -INT` its MainPID). It publishes `survey/status` = `idle` once.

Check: `mosquitto_sub -h <broker> -p 1884 -t 'roverhub/+/+/survey/status' -v -C 1`
shows `"state":"idle"` for the robot.

## Starting a survey

In the console: **Missions › Maps › Survey** (or LiveOps › More › Start
survey). Give it a name; cameras are **off** unless you pick one. The robot
must **stand still** while it starts: FAST-LIO2 fixes gravity in its first
2–3 s, and the live map takes "down" from the same seconds.

**Which floor.** Choose **A new map** and the survey is the map's **ground
floor**: there is no floor number to pick, only an optional **floor name** (up to
40 characters, for example *2F*). Choose an existing map and you pick one of its
floors to replace, or **Add the next floor**. A floor further up than the next
one is refused before the survey starts, in words, instead of after 20 minutes of
processing (the old *floor 2 of a new map* failure). Needs `shared/` 0.0.29.

**AI detection goes off for the survey.** It holds about 2.6 GB, and
FAST-LIO2 needs that memory. From Start survey until the map is processed —
and during *Process again* and *Find what moved* — the bridge holds it off
(`~/.local/state/roverhub/detection.pause`); it comes back by itself, as it
was set, when the survey is done, failed or discarded. Its status reads `off
during a survey` meanwhile. Guide 14 §8.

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
| `REJECTED_MERGE_MAP_MISMATCH` | Add to this floor: the robot does not run that map, is on another floor of it, or its copy of the floor hashes differently from the console's (0.0.57) |
| `REJECTED_MERGE_NOT_PLACED` | Add to this floor: the robot could not place itself on the map. Under AMCL the 3-D finder searches near the last pose and then the whole map, and the whole map must agree. Under the cloud localiser (`NAV_LOCALISER=cloud`) the node runs its own 3-D locate within 3 m of its last pose (Set position's path): only a match counts, its own `ambiguous` refusal stands in for the whole-map check, and a robot with no pose is not placed, so set its position first. Also on `survey/status` as the start's `failed` reason. And a Process-again pin when the lidar mount is not known (0.0.57) |
| `REJECTED_MERGE_WINDOW` | Process again with a window: the recording cannot give that window, or the window was sent without a merge (0.0.57) |
| `REJECTED_ROBOT_MOVING` | Add to this floor while the robot moves: it is located where it stands (0.0.57) |

The buttons added on 2026-11-23 (Process again, Keep, Delete, Skip for now, Use
this map, Move to site) need the device on `shared/` **0.0.29**; the console
refuses them for an older bridge and says so. They are on the branch
`feat/map-ready`, not yet deployed.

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
- **The map check** (`SurveyStatus.health`, schema 0.0.56,
  `robot_bridge/survey_health.py`): whether the map is going bad **while the
  robot still walks**. Added after the 2026-12-15 COEX survey, whose height
  drifted metres across one hall and whose tracking broke for good 49:30 in,
  found only when the build failed two hours later. The console shows it at
  the top of the survey panel, and in the LiveOps survey strip:

  | Shown | Means | Do |
  |---|---|---|
  | Tracking broke: stop and save now | The path ran away (`legs_check.find_break`'s rule live: > 8 m/s for 5 s). Latched | Stop & save: the rebuild keeps the survey up to 10 s before the break. Survey the rest as a new survey |
  | Height drifting X m | The floor at a spot walked ≥ 60 s before reads ≥ 0.5 m off (along gravity-up, robot height removed) for 15 revisit samples in a row. Latched at its worst | Under 1.5 m: finish this area, save, survey the rest anew. From 1.5 m: stop and save now |
  | The lidar slipped X m | FAST-LIO2 against the leg odometry (`/foot_odom/data`), `legs_check.compare`'s 2 s rule, in the last 2 min | Walk slowly past features; if it repeats, save |
  | The floor reads X m above/below where you started | ≥ 2 m from the start floor, no revisit needed | If no stairs or ramp: finish the area and save |
  | Distances drifting X % | A 30 s window, lidar against legs (`legs_check`'s drift rule) | Walk past features |
  | Map check not reporting | No health line for 5 s | Watch the map yourself |

  Heights are the levelled path (the IMU's rest level, so the lidar mount's
  ~20° pitch never counts) less the floor tracker's height under the sensor,
  compared **at the same spot**, because a level 1° off tilts the whole floor
  (1.7 m over 100 m) and a ramp is real. No leg odometry heard: slips are not
  checked, the rest is. Thresholds are first choices from synthetic walks
  (`robot_bridge/tests/test_survey_health.py`), not yet checked on a survey.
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
  AMCL then waits for Set position). Then the map is rebuilt from the
  recording and the pipeline runs (below). If no map was written, the survey
  ends **failed** and the recording is kept.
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

If it restarts while the map is being **rebuilt or processed**, the survey
ends **failed** — *the bridge restarted while the map was being processed —
the recording is kept*. The rebuild's FAST-LIO2, recorder and player were in
the bridge's cgroup, so the unit took them down. A bridge run by hand did not:
the bridge that starts next stops them by the pids in
`<survey>/pipeline/rebuild/pids.json` (each checked against its own command
line first) and by the rebuild's own node name, `rebuild_lio_<survey id>`,
never with `pkill`. Make the map by hand afterwards ("Making the map again by
hand").

## After the survey: what the robot does with the recording

When you press **Stop & save**, the robot saves FAST-LIO2's map, stops
recording, gives the lidar back to Nav2, **rebuilds the map from the
recording**, and then makes a **draft map** from it by itself. You do not copy
anything off the robot. The console shows each step under the survey's state,
and the survey ends **done** with the draft map's name, or **failed** with the
reason.

### Rebuilding the map from the recording

*Added 2026-11-19. Checked with fakes at the desk; not yet run on the robot.*

**Why.** Survey `survey-20261118-222656-f936` on rover-jetson drifted badly:
from minute 16 the live FAST-LIO2 computed 5.7 km of path, 1.9 km of height
range and steps of up to 64 m. Its own bag, replayed through FAST-LIO2 with
the stock config and nothing else running, stayed on track for all 22 minutes
(largest step 7 cm). The recording was fine; the live run was starved — the
front camera was recording 16 GB beside it. Until now the pipeline used the
live map and the live path, so a starved live run ruined the map.

**What it does.** After the recorders stop, before the steps below, the robot
runs FAST-LIO2 again on the survey's own `bag/`
(`survey_pipeline/rebuild.py`):

- alone in ROS domain `SURVEY_REBUILD_DOMAIN_ID` (78), with
  `ROS_LOCALHOST_ONLY=1` and `CYCLONEDDS_URI` unset, so nothing it publishes
  reaches Nav2, the bridge or a hand replay (77), and its `/map_save` is its own;
- under the node name `rebuild_lio_<survey id>`, with the same
  `mid360.yaml` and `-p publish.dense_publish_en:=true` as `start.sh`
  (`publish.map_en` stays true, guide 12 §5);
- playing `/livox/lidar` and `/livox/imu` at `SURVEY_REBUILD_RATE` (1.0),
  recording its `/Odometry`, then saving its map with `/map_save`;
- at **normal priority**: the bridge starts these processes itself. The
  pipeline's own process runs at `nice 10`, and anything it started would
  inherit that — a starved FAST-LIO2 is the bug being fixed.
  `rebuild.json` records each process's niceness (expect 0).

The console shows *rebuilding the map from the recording (7 of 22 min)*, the
minutes being bag time played.

**Kept up?** `ros2 bag play` does not wait for FAST-LIO2, so one that falls
behind drops scans without saying so. The rebuild counts its poses against
the bag's lidar scans: at least 99 % (`SURVEY_REBUILD_KEPT_UP`) is kept up.
Measured on rover-jetson 2026-11-19: 13,549 poses for 13,554 scans at rate
1.0, at 25 W with Nav2 running.

- Kept up: steps 2–4 use the **rebuilt** map and path.
- Not kept up: it runs once more at **half the rate** (*rebuilding the map
  again, at half speed*).
- Still not, or FAST-LIO2 failed to start, or the map was not saved: the
  pipeline uses the **live** map and path exactly as before, every later step
  in the console says *(with the live map: the rebuild could not keep up)*,
  and the result carries a warning (`result.json`, the bridge's journal).

The live `map.pcd` is never changed: it stays as the fallback and the
reference.

**Stopping a pass early** *(added 2026-12-22; checked with fakes, not run on
a robot; off by default).* A first pass that has already missed more scans
than the whole recording may miss cannot keep up, yet it used to play to its
end before the half-rate pass started. With `SURVEY_REBUILD_EARLY_STOP=1` it
is stopped and the slower pass starts at once, when all of these hold:

- it is the first of two passes over the whole recording (never a single
  pass, the second pass, a window or a cut);
- the Survey page's live count (poses for the scans played, "Watching the
  rebuild") is judged and fresh, and more than twice the allowed scans are
  missing (at 99 % of 36,000 scans: more than 720);
- that has held for 30 s without the gap shrinking;
- at least 5 minutes of playing are left.

`rebuild.json` marks such a pass `stopped_early`. The live count is not the
count a pass is judged on at its end (the preview child's poses, not the
recorder's; play time × the average scan rate, not the scans published), and
the two have not been compared on a robot. So with the switch off, which is
the default, nothing is stopped: the pass's entry in `rebuild.json` gets
`would_stop_early` (`poses`, `scans`, `played_s`) the first time the rule
would have fired. Compare that with the pass's final `ratio` over a few real
surveys before turning the switch on: every noted pass should end below
`kept_up_ratio`. With `SURVEY_REBUILD_PREVIEW=false`, or a rebuild run by
hand, there is no live count and neither happens. `SURVEY_REBUILD_KEPT_UP`
is unchanged.

**Choosing the rebuild's speed (schema 0.0.63).** The start form's
**Rebuild speed** has three choices:

| Choice | Passes | Time, against the survey's length |
|---|---|---|
| *Full speed* | one at 1× | about 1× |
| *Half speed* | one at ½× | about 2× |
| *Full, then half* (the default; as before) | 1×, and ½× if the first falls behind | 1×, up to 3× |

A single pass that falls behind (under 99 % of the scans) leaves the live map,
with the usual warning. Choose *Half speed* for a long or fast-moving survey,
where 1× is likely to fall behind and its pass is time lost; *Full speed* when
time matters more than the rebuild. The choice is kept in `survey.json`, so
Process again and a queued run rebuild at it; **Rebuild from recording** can
choose again. A bridge older than 0.0.63 ignores it and uses
`SURVEY_REBUILD_RATE` with its retry.

**Watching the rebuild (schema 0.0.53).** After a 60-min survey on
2026-12-15 the operator waited two hours (the first pass fell behind at
97.2 %, the half-speed retry ran) with only the minutes to look at. Now the
Survey page shows, while the rebuild runs:

- the map being rebuilt, in the large pane, redrawn about every 10 s and
  labelled *Rebuilding · pass n*. Walls should come out single and straight;
  doubled or bent walls mean the survey needs redoing, and it is better to know
  in minutes than in hours;
- each pass on the processing step: its speed, *about n of m scans so far*
  and *keeping up* / *falling behind* (judged after two minutes of the
  recording; an estimate from the play position), then the pass's exact count
  from its recording once it ends, and which map was used;
- where each step runs: *On the robot* for everything up to the upload,
  *Robot → server* for the upload, *On the server* while the backend levels
  and checks the map.

The preview is `robot_bridge/survey_map.py --rebuild`, run by the bridge in
the rebuild's own domain (localhost only) at nice 10, the one rebuild process
that is niced: it must never be the reason a rebuild falls behind. It
processes one scan every 2 s (the live map: two a second) and re-encodes the
map every 10 s. Measured on a Mac with a grid the size of a 60-min survey's
(1400 × 1200 cells): 1.9 ms a scan and 9 ms a map, about 0.2 % of one core
(the live map's rates: 0.8 %); the Orin Nano's cores are roughly 3–5× slower.
That figure covers the scan processing and the PNG only. Not in it: rclpy
receiving every dense `/cloud_registered` message (10 Hz × the rate) and every
`/livox/imu` message (200 Hz) for the whole rebuild, in a Python callback.
**Still owed on the device:**

1. the kept-up ratio of the same bag rebuilt with `SURVEY_REBUILD_PREVIEW=true`
   and `false` (Rebuild from recording twice) -- the number that matters;
2. `top -p <pid of survey_map.py --rebuild>` while it runs;
3. that the preview hears FAST-LIO2 at all: a map appears within a minute, and
   the pass shows "about n of m scans". (`/Odometry` is subscribed best-effort,
   which matches either kind of publisher; `ros2 topic info -v /Odometry` in
   domain 78 shows FAST-LIO2's.)

Each attempt's `rebuild.json` entry records `"preview": true|false`, so a pass
that fell behind can be told apart. A preview that hears no pose shows no
numbers, never "falling behind".

**Checked against the legs.** Keeping up is not enough. On 2026-11-18 and
11-19 the live FAST-LIO2 kept up and still **slid** several metres along a
corridor while the robot stood near its end (2–4 m/s, while the legs read
1 cm/s), then went on mapping in the wrong place: 11-19's map grew a ghost
copy of the office 19 m away. So every rebuild that kept up is compared with
the robot's own leg odometry, which is in the same bag
(`survey_pipeline/legs_check.py`):

- every second, the next 2 s of travel in each one's own body frame; a
  difference over 0.3 m (or a quarter of the legs' travel) is a **slip**. In
  clean runs the two never differed by more than 0.18 m; every slide went
  over 0.3 m;
- over 30 s windows, the straight-line distance each covered; a difference
  over 0.75 m and over 10 % is **drift**: a long corridor read short or long.
  This is the one to watch on big sites with no loop (a mall, a tunnel), where
  nothing else would ever correct it. Clean runs differed by at most 0.25 m
  and 7 %;
- the legs read distances short (×0.85–0.91 measured); the factor is fitted
  per survey from the windows where both walked.

A rebuild that disagrees is set aside and run once more at half the rate (the
same retry as falling behind); the one that disagrees for fewer seconds is
used. Whatever disagreement is left becomes a warning naming when (time into
the survey, and the clock) and how far, so you know which part of the map to
check. A bag without leg odometry (`/foot_odom/data`) is not checked.
Measured on the 11-18 and 11-19 bags: the clean replays agree, the live runs
flag both slides; reading a 6 GB bag for it takes seconds.

**Nav stays up meanwhile.** The pause file is removed at Stop & save, as
before, so Nav2 comes back while the rebuild runs. The rebuild never touches
the lidar, rate 1.0 kept up with Nav2 running, and the kept-up check and the
slower retry catch a run that did not. `nav_service.sh` ignores a FAST-LIO2
named `rebuild_lio_…` when it decides whether a survey still holds the lidar.
(A device whose `nav_service.sh` predates this waits for the rebuild to end
before taking the lidar back: safe, just slower.)

**How long.** About the survey's length at rate 1.0 — a 22-minute survey adds
about 22 minutes — plus up to twice that again if it has to retry. It comes
before the steps below. A new survey cannot start until the processing is
done (`REJECTED_SURVEY_BUSY`).

**What it writes**, in `<survey>/pipeline/rebuild/`:

```
map.pcd          the rebuilt map (the live one stays at <survey>/map.pcd)
odometry/        the rebuild's /Odometry (rosbag2, mcap)
legs-1.json      each attempt's path against the legs (legs-2.json for a retry),
legs-live.json   and the live path's, for comparison: agrees, the stretches
                 that disagree (when, where in track.csv's frame, how far),
                 and a value per second for a drift strip
rebuild.json     what happened: rate, attempts, poses and scans, kept up,
                 wall time, which map was used and why; after the steps,
                 "comparison": path length, largest step and height range
                 of the rebuilt path and the live one (diagnostic only)
fastlio-1.log, recorder-1.log, player-1.log    each attempt's output
```

Its decisions are also in `pipeline/pipeline.log`, lines starting `[rebuild`.


### What it does, step by step

The console shows these words while it works. The times are for a 6-minute
survey on rover-jetson (see "How long it takes" below).

| Step shown in the console | State | What happens | Time |
|---|---|---|---|
| rebuilding the map from the recording (n of m min) | processing | FAST-LIO2 replays the survey's bag (above) | ~ the survey's length |
| checking the recording | processing | The lidar bag and the map to use (rebuilt, or live) are there | instant |
| checking the rebuilt path against the legs | processing | The rebuilt path against the robot's leg odometry (above) | seconds |
| reading the path the robot walked | processing | FAST-LIO2's path: the rebuild's, or the live one from the bag; then that path against the legs, written to `legs_check.json` | ~2 s, plus seconds when the rebuild did not check it |
| reading the map | processing | The map, re-written as plain x, y, z (a third of FAST-LIO2's file) | ~2 s |
| finding things that moved | processing | Every scan in the bag is checked for things that were there and then gone: people walking past (`docs/superpowers/specs/2026-11-16-moving-object-removal.md`). **Skip for now**, beside the step in the console, stops it cleanly and goes on without a moved list | ~4–5 min |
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

**Skip for now.** While the console says *finding things that moved*, **Skip
for now** (engineers) stops the search within a few seconds and the survey goes
on to upload. That is not a warning and not a failure: the draft map simply has
no moved list, its people stay in it as obstacles, and the checklist's *Things
that moved* row is amber with **Find now** (below). Finding needs the recording
to still be on the robot.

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
map: about 4–5 minutes for the search and 1–2 minutes for the rest — **plus
the rebuild, about the survey's length again** (6 minutes here; not yet
measured end to end). The rest
was estimated, not measured on the device: the cloud's job, and the planning
grid on 2 M points. A 9-minute survey takes about 9 minutes. Memory peaks
around 2 GB. The Jetson has about 6 GB free with Nav2 running.

The robot stays usable meanwhile. The pipeline runs as its own process at low
priority. The bridge (E-Stop, drive, telemetry) and Nav2 keep their cores. If
the robot runs out of memory, only the survey run fails; the bridge keeps
running.

### Process again, and Rebuild from recording

If processing failed, or the map came out wrong, you do not need SSH: the
buttons run the same processing as after Stop & save on the recording that is
still on the robot (engineers; needs `shared/` 0.0.29). They are in **Data ›
Surveys** (on the survey's row and page), on the **failed-survey card** in
Missions › Maps › Survey and LiveOps (beside **Start another survey**), and in the
map's checklist (below).

- **Process again** repeats the pipeline. It always uploads again, and makes a
  **new map** unless you pick an existing map and floor to replace. The same
  floor rule as above applies (a new map has a ground floor and an optional
  name). It asks you to confirm first.
- **Rebuild from recording** does the same, with the rebuild and the check
  against the legs first ("Rebuilding the map from the recording" above), for a
  survey whose live map drifted.

Both take as long as the first time (the rebuild about the survey's length, up
to an hour in all). They are refused while a survey records or processes.

When the recording is no longer on the robot (*Delete recording* below, or the
robot's clean-up) but the server holds a complete copy of it (2026-12-10, "Raw
recordings on the server" below), the robot **fetches it back first**: the
first stage reads *fetching the recording from the server (n of m GB)*, then
the run goes on as usual (a fetched bag is always rebuilt, since the rebuilt
map went with it). The fetch is refused (*disk full*) when the robot has less
free than the recording plus `SURVEY_MIN_FREE_GB`. A fetch that is cut off
keeps what it fetched (in `pipeline/recording_fetch/`), and the next Process
again goes on from there. With no complete server copy, both are refused and
the survey's row says so.

### Recordings on the robot: size, Keep, Delete

**Data › Surveys** lists the robot's recordings with their **size on the robot**
(the bag, the cameras and `map.pcd`), and the robot's **free disk** above the
list. Two controls (engineers; need `shared/` 0.0.29):

- **Keep** puts the `KEEP` file on that survey (the same as `touch
  ~/surveys/<survey id>/KEEP` in "What is kept on the robot"), so the clean-up
  never removes it. The button then reads **Stop keeping**: press it to let
  the clean-up have it.
- **Delete recording** removes the recording (`bag/`, `cameras/`, `map.pcd` and
  the rebuilt map) to free the disk. It asks you to type the survey's name,
  and says it cannot be undone. **The map in the cloud stays**, and so do the
  results (`pipeline/`) and `survey.json`, but with no recording you can no
  longer Process again, Rebuild from recording, or Find moving things again
  for that survey. Refused while that survey records or is being processed.

The list is the robot's own report (newest first, the 20 newest); it updates a
few seconds after any change.

### Where the files are

One folder per survey, `~/surveys/<survey id>/` (`SURVEY_ROOT` changes the
place):

```
bag/          the lidar recording (rosbag2, /livox/lidar + /Odometry + IMU + foot odometry)
cameras/      the camera recording, only if cameras were on
map.pcd       FAST-LIO2's live map, written by /map_save
survey.json   what was asked: name, floor, map, cameras, when
pipeline/     the pipeline's work:
  rebuild/      the map and path rebuilt from bag/, and rebuild.json (above)
  cloud.pcd     the map as x,y,z            track.csv    the path walked
  legs_check.json  that path against the robot's legs: where they disagree
  counts.npz    the moving search's evidence (for Find moving things again)
  moved.json    the moved list              moved.pcd    its points
  moved.png     top-down: still in grey, moved in amber
  planning/     the planning grid and its report (floor0_planning.json, .png)
  result.json   how the run ended           pipeline.log everything it printed
```

Everything is in the survey's **raw** frame (FAST-LIO2's start pose, tilted by
the lidar's mount) except `pipeline/planning/`, which is in the map's levelled
frame.

### Raw recordings on the server (2026-12-10)

Until 2026-12-10 the robot kept only the 5 newest recordings, and deleted the
11-29 PictSquare 2F survey's lidar bag, so that survey could never be
processed again. Now the bridge **copies every survey's raw recording to the
server** (`robot_bridge/recording_upload.py`): `bag/`, `cameras/` and
`map.pcd`, each file sha256-checked, in 8 MiB chunks that resume where the
server got to after any cut (a restart, the network, the backend being down).

- It starts after a survey's processing ends (done or failed), and looks again
  every 10 minutes.
- It **pauses while a survey is starting, recording, saving or processing,
  and while a mission runs**, so it never competes with the lidar or the
  robot's uplink. E-Stop does not matter to it.
- When the server confirms every file complete with the same sha256, the
  robot writes `~/surveys/<survey id>/RECORDING_COPIED` (server, time, files
  and their sha256, `verified_at`).
- The server copy can be deleted, so every 10 minutes the robot asks the
  server again about each copied recording. Still there: `verified_at` is
  refreshed. Gone, incomplete or different: `RECORDING_COPIED` is removed and
  the recording is copied again.

The console shows where each recording is (*On the robot only*, *Copying to
the server 45 %*, *On the server*) and downloads the server copy as one ZIP.
To copy a recording straight from the robot to a PC instead, over SSH, use
`scripts/pull_recording.sh` (guide 07 §1.6).

Settings in `robot_bridge/.env`: `RECORDING_UPLOAD` (`true`; `false` copies
nothing, so the robot never frees a recording), `RECORDING_UPLOAD_MBPS` (`0`
= no cap; megabits a second), `RECORDING_UPLOAD_OVER_LTE` (`false`: a
recording is copied only while the robot's uplink is WiFi or wired; on LTE, a
hotspot or an unknown uplink the copy waits, stops between chunks, and goes on
when WiFi is back -- the bridge log says `recording upload: waiting -- the
robot is on LTE` once per change; copies already on the server are still
re-checked on any uplink -- one small GET each, no file bytes -- so retention
can still free them; `true` copies over any uplink).

### What is kept on the robot

After every processed survey the robot tidies old files (rule of 2026-12-10):

1. A **recording** (`bag/`, `cameras/`, `map.pcd`, and the rebuilt
   `pipeline/rebuild/map.pcd` made from it; about 1.1 GB for a 6-minute
   lidar-only survey, plus ~455 MB a minute with the front camera) is deleted
   **only when the server holds a checked copy**: `RECORDING_COPIED` lists
   every recording file still on the robot with the same size, and the server
   confirmed it less than `RECORDING_VERIFY_MAX_AGE_S` (1 hour) ago. Just
   before deleting, the robot asks the server once more; no answer, no delete.
2. And only while the disk has less than **`SURVEY_MIN_FREE_KEEP_GB` (40 GB)**
   free: the oldest copied recordings go first, only as many as it takes.
   **A recording with no copy on the server is never deleted**, however full
   the disk (a new survey is refused below `SURVEY_MIN_FREE_GB` instead).
3. **Results** (`pipeline/`, 40–60 MB) are kept for the **20 newest
   surveys**. That is enough for **Find moving things again**, which needs
   only `cloud.pcd` and `counts.npz`. An older survey's folder is removed
   once its recording is gone.

A survey that is being processed is never touched. To keep one for good:

```bash
touch ~/surveys/<survey id>/KEEP
```

To change the limits, set these in `robot_bridge/.env` and restart the
bridge: `SURVEY_MIN_FREE_KEEP_GB` (40), `RECORDING_VERIFY_MAX_AGE_S` (3600),
`SURVEY_KEEP_RESULTS` (20). `SURVEY_KEEP_RECORDINGS` and `SURVEY_KEEP_GB` are
retired: they are ignored, with one warning in the log. To see what would go
without removing anything:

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
| the map was not rebuilt from the recording (…), so it is the map FAST-LIO2 made live during the survey … | The rebuild fell behind twice, or failed (the reason is in the brackets and in `pipeline/rebuild/rebuild.json`). The map is the live one, as before 2026-11-19. Look at it for doubled walls or a bent floor before you activate it. To try again: `process --fresh` (below) |
| The rebuilt map's path and the robot's legs disagree by up to … m for … s from … into the survey … the lidar odometry slipped there … | FAST-LIO2 slid there even in the rebuild, and its retry. Look at the map around that time on the path (`pipeline/legs_check.json` gives where, in the track's frame) for doubled or shifted walls before you activate it. Walk that part again in a new survey if it is wrong |
| … measured … m longer (shorter) than the legs walked (… %): a long corridor there may be stretched (shortened) … | FAST-LIO2 read a stretch of corridor at the wrong length. Measure that corridor in the map against the building before you trust distances there |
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
# Only the rebuild (exit 0 when it kept up), e.g. slower on a busy robot:
$PY -m survey_pipeline rebuild ~/surveys/<survey id> --rate 0.5 --fresh
# Use the live map and path instead of the rebuilt ones:
$PY -m survey_pipeline process ~/surveys/<survey id> --no-rebuild
# Stop whatever a rebuild of this survey left running (its own pids and node name only):
$PY -m survey_pipeline rebuild ~/surveys/<survey id> --stop
```

`process` rebuilds the map first, exactly as Stop & save does, unless
`pipeline/rebuild/rebuild.json` says it was already done for this bag;
`--fresh` rebuilds it again too. The rebuild needs ROS (it sources
`scripts/survey/env.sh`), and runs fine with Nav2 up.

Progress is printed to the terminal, and the result as JSON at the end. A new
map is named `map-<name>-<survey id>`, so two surveys called "Office" never
replace each other.

If the live map was never saved, the console run ends **failed** before the
rebuild (Stop & save needs `/map_save` to succeed). The rebuild can still make
one: run `rebuild` (above), and if it kept up, `process`. (`process` alone
still asks for the live `map.pcd` when the rebuild did not keep up.)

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
  synthetic surveys and the real backend's map endpoints on a laptop. The
  rebuild's ROS side (FAST-LIO2, `ros2 bag play`/`record`, `/map_save` in
  domain 78) was checked only with fakes; the replay it copies was measured by
  hand on rover-jetson on 2026-11-19.
- **The rebuild is FAST-LIO2 again, on the same data.** It removes the
  starvation, not FAST-LIO2's own limits: no loop closure, and a survey that
  drifts with the computer idle drifts in the rebuild too. Read the
  `comparison` in `rebuild.json`.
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
4. Press **Stop & save**. Watch the steps above appear in the console,
   *rebuilding the map from the recording (n of m min)* first. Time them, and
   write the real times into the table above. During the rebuild:
   `ps -o pid,ni,args -C fastlio_mapping` shows `rebuild_lio_<id>` at `NI 0`;
   `journalctl -u roverhub-nav -n 5` says *taking the lidar back* without
   waiting for it; `ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1 ros2 node list`
   shows `/rebuild_lio_<id>`, and the same in the nav stack's domain does not.
   Afterwards `cat ~/surveys/<id>/pipeline/rebuild/rebuild.json`: `"used":
   "rebuild"`, poses ≥ 99 % of scans, `nice` 0 for all three, and a
   `comparison` whose two paths are about the same length.
5. Expect **done**, a draft map `map-<name>-<survey id>`, and on it a moved
   list with spots along the person's two crossings, and none on the box or
   the walls. Expect a planning grid that is white along the path.
6. On the robot: `cat ~/surveys/<survey id>/pipeline/result.json` shows no
   warnings. `pipeline/moved.png` shows the crossings in amber.
7. In the map editor, press **Find moving things again** at a higher
   sensitivity. Expect it back in a few seconds, with as many spots or more.
8. **Fallback.** Rebuild that survey by hand faster than FAST-LIO2 can
   follow: `python -m survey_pipeline rebuild ~/surveys/<id> --rate 4 --fresh`.
   Expect two attempts (4, then 2), exit 1, `"used": "live"` and the warning;
   `process` then puts the warning in `result.json`. (If rate 4 keeps up,
   write that here: the Jetson is faster than measured.) Then restart the
   bridge in the middle of a rebuild on another survey: no `rebuild_lio_`
   process is left (`pgrep -af rebuild_lio_`), and a hand replay in domain 77
   running beside it is untouched.
9. Unplug the network cable before pressing Stop & save on a second short
   survey. Expect **failed** with "could not reach the cloud … The recording is
   kept". Plug it back in, then run `python -m survey_pipeline process
   ~/surveys/<id>`. Expect the upload without a second search:
   `pipeline/counts.npz` keeps its old time (`ls -l --time-style=full-iso`).
10. `python -m survey_pipeline retention --dry-run` lists nothing until there
   are more than 5 recordings.

## Making the map ready

*Added 2026-11-23, branch `feat/map-ready`. Nothing here has been run on a
robot. Correct this section from the first time.*

A draft map is not ready to walk on until it has been checked, activated and
given to a robot. **Missions › Maps** shows that as a **checklist** above the map,
for the selected map and floor: one row each with a dot (green done, amber look
at it, red failed, grey not yet), one line saying why, and at most one button.
A person who may not act sees the state and the reason, without the button.

| # | Row | Green when | The button |
|---|---|---|---|
| 1 | Recorded and mapped | the floor exists | |
| 2 | Checked against the legs | the survey that made this floor shows no drift against the robot's legs. Amber: drift found, and when. Grey: no legs, or no survey record | **See drift** (the survey's replay page); **Rebuild from recording** when amber and the recording is on the robot |
| 3 | Things that moved | the floor has a moved list. Amber: skipped or failed | **Find now** |
| 4 | Quality check | passed and current. Red: failed | **Check again** |
| 5 | Trimmed | the floor is not much bigger than the walked area | **Trim** |
| 6 | Zones over stairs, drops and glass | a zone is drawn, or you said at Activate that none are needed | **Draw zones** |
| 7 | Active | the map is active | **Activate** |
| 8 | On a robot | a robot runs this map, and this version of it | **Use this map** (grey: no robot has it); **Send to robot** (amber: it has an older version) |
| 9 | Robot placed | that robot reports itself localised on this map | **Set position** (opens LiveOps) |

Things worth knowing about the rows:

- **Trim.** The survey's map is cropped by itself when it is made: points more
  than **30 m** from the path walked do not stretch the canvas (the stray
  points of 2026-11-20 were 40–58 m out and made the canvas 58 m wide; 30 m is
  wide enough for a mall atrium). The robot's recording keeps everything.
  **Trim** crops an existing floor tighter, to the walked area plus 10 m, as a
  new draft version; one already inside that is left alone.
- **Activate** on a map with no zones asks: *no zones are drawn; the lidar
  cannot see stairs, drops or glass at floor level.* **Draw zones**, or
  **Activate anyway (none needed)**, which row 6 then remembers.
- **Rename** the map and its floors on the map's page; it does not change the
  map's version.
- **Show the things that moved** (editor tool rail, on by default) hides the amber
  moved points without changing the moved list. It is remembered per viewer.

### Use this map

The row-8 button (and Maps › the map › Robot maps, which lists **every robot
at the map's site**) puts the map on a robot: engineers; the robot online and
**standing still** (no walk, no mission, no survey recording or processing, not
E-Stopped). It builds the map's files on the robot, restarts the nav stack on
it (the robot is not restarted), and then asks you to **Set position** (row 9),
because it must be placed again. It works on a robot that has never had a map.
Details, refusals and where the choice is kept: guide 15 "Change maps" and
guide 18 §7. The first time on a robot, check that the map has actually loaded.

Row 9 goes grey again whenever the nav stack restarts or a survey ends, until
the robot is placed: a stale "placed" is worse than a grey one.

### Move to site

A map belongs to one site. To work somewhere else, **Org › Devices › the
robot's row › Move to site…**: pick the site, confirm (engineers). The robot
must be online and idle, **and nobody holding control** (release it first);
the bridge must run under systemd. It restarts the nav stack, then itself on
the new site about 10 s later, perception follows, and the robot then shows at
the new site **with no map**: survey there (this guide), then **Use this map**.
Guide 18 §7.1 has the details and what stays behind.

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
