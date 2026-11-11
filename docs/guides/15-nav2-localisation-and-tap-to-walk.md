# 15 — Nav2 localisation and tap-to-walk on the Jetson

From a surveyed map to a robot you can place on the floorplan in LiveOps and
send to a tapped point. Guides 11–13 come first: they get the Mid-360S working
and produce the survey this guide navigates in.

Written from the first bring-up, 2026-11-10, on rover-jetson. Every command
in §2–§6 is one that ran; the traps in §8 are ones that were hit.

⚠️ **§3.1, the `--planning-map` half of §4, the new `.env` lines in §5 and the
check-list in §7 were written on 2026-11-11 from the code, at the desk. They
have not been run on the device yet.** The Jetson was unreachable that day.
Treat them as the procedure to try, and correct this guide from what happens.
The same holds for everything added later on 2026-11-11, also from the code
and not yet run on the device: `scripts/nav_check.sh` and
`scripts/measure_nav_load.sh` in §7, §7.1 (the obstacle cloud), and the last
three rows of §8. The same goes for §4.1 (`roverhub-nav.service`) and the
§8 rows about it.

Design: `docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md` (root repo).

## 1. What runs

```
Mid-360S ─► livox_ros_driver2 ─► /livox/lidar ─► cloud_to_scan ─► /scan ─► AMCL ─► map → odom
robot ─► /foot_odom/data (200 Hz) ─► odom_tf ─► odom → base_link (x, y, heading only)
                                             └─► /odom (reliable, Jetson clock) ─► Nav2
                                     map_server ◄── the survey's high slice (localisation)
                                     Nav2 (--nav2 only): planning_map_server ◄── the planning grid,
                                       planner, RPP controller, velocity smoother,
                                       collision monitor (stop zone + slow zone) ─► /cmd_vel
bridge ─► nav relay child (ROS 2) ◄─► /amcl_pose, /initialpose, navigate_to_pose, /cmd_vel,
                                      and the age of /scan, /front_scan_now, /back_scan_now
        ─► NavSupervisor ─► DriveChannel ─► /joy ─► robot
```

- **Two maps, two jobs.** AMCL localises on the survey's high slice (`/map`).
  The planner plans only on the **planning grid** (`/planning_map`, §3.1): free
  where the robot itself walked during the survey, occupied for everything
  seen 0.05–0.9 m above the floor and for no-go zones, unknown elsewhere. The
  planner refuses unknown space.
- **The bridge refuses to drive** when a scan is older than 0.5 s, when the
  robot is in or near a no-go zone or outside the site boundary, or when it
  has no zone file for the map (§5).

- **Nothing in the ROS 2 stack publishes to the robot.** Nav2's `/cmd_vel`
  reaches it only through the bridge, under its safety gates (E-Stop, control
  owner, battery, localisation quality, handheld remote).
- **The map has to be the same file in two places:** the 2D grid AMCL loads on
  the Jetson, and the bundle the console draws. A tapped point is a coordinate
  in that map; two different maps put it somewhere else on the floor.

## 2. One-time install on the device

ROS 2 Humble and Nav2 are already on the Jetson (guide 10). Check:

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; for p in nav2_bringup nav2_amcl nav2_collision_monitor nav2_velocity_smoother nav2_regulated_pure_pursuit_controller nav2_navfn_planner; do ros2 pkg prefix $p >/dev/null 2>&1 && echo "$p ok" || echo "$p MISSING"; done'
```

Build `nav_stack` as a ROS 2 package, in a workspace that links to the repo,
so a `git pull` is all a code change needs (`--symlink-install`):

```bash
ssh rover@10.0.12.116 'mkdir -p ~/roverhub/nav_ws/src && ln -sfn ~/roverhub/roverhub-edge/nav_stack ~/roverhub/nav_ws/src/nav_stack && cd ~/roverhub/nav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select nav_stack'
```

Rebuild only when `nav_stack/setup.py` changes (a new node or data file).

## 3. Put the map in both places

The survey's converter output (`tools/map_prep/pcd_to_floorgrid.py`) is a
Nav2 yaml + pgm. For localisation use the **structure** slice (1.2–2.0 m above
the floor, above the furniture) — the desk-height slice does not localise.

**On the Jetson**, under the home folder (never `/tmp`, §8):

```bash
ssh rover@10.0.12.116 'mkdir -p ~/maps/office-survey2'
scp survey2-structure_floor0.pgm survey2-structure_floor0.yaml rover@10.0.12.116:maps/office-survey2/
```

**In the console**, packed from the same yaml:

```bash
python tools/map_prep/pack_map.py <survey>/survey2-structure_floor0.yaml --out build/bundles/office \
    --site-id site-dev --name "Office (survey 2)" --map-id map-office-survey2 \
    --cloud <survey>/survey2-structure_floor0_cloud.bin --floor-z -0.591
```

Upload the bundle on **Missions › Maps**, then **freeze it to active**: LiveOps
draws the site's newest *active* map, so a draft never appears while an older
map is active.

The map id (`map-office-survey2` here) is what the bridge's `NAV_MAP_ID` must
say (§5).

### 3.1 The planning grid and the zone file

Needed for `--nav2`. Why: measured 2026-11-11, the office localisation map is
97.7 % unknown and its free cells are 3,690 separate patches, the largest
4.9 m². Nothing can be planned on it. The planning grid is made from the same
survey plus the path the robot walked.

**1. Export the survey path, on the Jetson.** `A B` are the same two numbers
that were given to `level_pcd.py` for this survey's cloud:

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; python3 ~/roverhub/roverhub-edge/scripts/survey/export_track.py <bag_dir> ~/maps/office-survey2/track.csv --level A B'
scp rover@10.0.12.116:maps/office-survey2/track.csv <survey>/
```

**2. Build the grid, on the dev machine.** `--map-json` is the backend's stored
map; its zones are burnt into the grid and written to `zones.json`:

```bash
python tools/map_prep/planning_grid.py <survey>/survey2-levelled.pcd <survey>/track.csv \
    --like <survey>/survey2-structure_floor0.yaml --out build/planning/office --name survey2 \
    --map-json roverhub-backend/data/maps/map-office-survey2/map.json
```

Read what it prints before using the result:

- `path_coverage` should be close to 1.0. Below 0.95 the tool refuses and
  writes no grid: the walked path is cut in two somewhere.
- `tilt_deg` should be about 0. If it is near 5, the track was not levelled
  like the cloud (wrong `A B`).
- `height_above_floor_m` should be the lidar's height on the robot.
- Open `survey2_planning.png`. The free strip must lie along the corridors
  the robot walked.

**3. Copy it to the Jetson**, beside the localisation map:

```bash
scp build/planning/office/survey2_planning.pgm build/planning/office/survey2_planning.yaml build/planning/office/zones.json rover@10.0.12.116:maps/office-survey2/
```

**Redo steps 2 and 3 whenever a zone changes in the console**, then restart
the stack and the bridge. The robot enforces the zone file it was given, not
what the console shows.

⚠️ The lidar cannot see a drop (stairs down, a ledge) or a low object close
to the robot. A no-go zone is the only protection at a drop. Draw one at every
drop before any walk near it.

## 4. Start the stack

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/nav_up.sh ~/maps/office-survey2/survey2-structure_floor0.yaml'
```

That is **localisation only** — driver, scan, transforms, map server, AMCL.
For the planner, controller and collision monitor add `--nav2` and the
planning grid from §3.1:

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/nav_up.sh --nav2 ~/maps/office-survey2/survey2-structure_floor0.yaml --planning-map ~/maps/office-survey2/survey2_planning.yaml'
```

`--nav2` without `--planning-map` refuses to start. Nothing moves until a goal
is sent from the console either way. Logs: `~/nav_logs/`.

Check it:

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml; for t in /livox/lidar /scan /foot_odom/data; do printf "%-16s " $t; timeout 6 ros2 topic hz $t | grep -m1 "average rate" || echo none; done'
```

Measured 2026-11-10: `/livox/lidar` 10 Hz, `/foot_odom/data` 200 Hz, `/scan`
5.7 Hz with perception (guide 14) running beside it. AMCL is fine at that.
AMCL then logs *"Please set the initial pose"* every 2 s — expected, §6 does it.

Stop it:

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/nav_down.sh'
```

It exits 1 and names any process that is still alive after it. Once the
service below is installed and running, it stops nothing and prints the
`systemctl` commands instead.

### 4.1 Run it as a service, so it comes back after a power loss

*Written 2026-11-11 from the code, at the desk. Not yet installed on the
device: correct this section from what happens.*

`nav_up.sh` is for bring-up and experiments. Started by hand, the stack stays
down after every reboot until someone starts it again; on 2026-11-11 the Jetson
lost power twice and Nav2 stayed down both times. `roverhub-nav.service` runs
the same two processes — the Mid-360S driver, then `ros2 launch nav_stack` —
under systemd, as `rover`, after the network is up:

| Choice | Why |
|---|---|
| One unit for driver and stack | One name to start, stop and read. The recovery for a dead scan is already "restart the whole stack" (§8), and a driver crash costs only AMCL's pose. |
| `scripts/nav_service.sh`, not `nav_up.sh` | `nav_up.sh` detaches both processes and exits, so systemd would supervise nothing. The wrapper stays in the foreground and exits when either process dies. |
| Maps from `~/.config/roverhub/nav.env` | Changing maps is an edit and a restart, not a unit change. The wrapper reads the file itself, so `nav_service.sh --dry-run` by hand shows exactly what the service will start. |
| `Restart=always`, `RestartSec=10`, no start limit | Comes back from any crash. 10 s, not 100 ms: a crash-looping Nav2 would starve the bridge. Ubuntu 22.04's systemd has no growing backoff. |
| Exit 78 is not retried | A missing map or a bad `nav.env` value cannot fix itself; the unit stays failed and says why. |
| `KillMode=control-group`, `KillSignal=SIGINT`, `TimeoutStopSec=20` | Stopping takes every process in the unit down, whatever its name, respawned nodes included. SIGINT because `ros2 launch` shuts its nodes down in order on it, and on SIGTERM cancels and warns it may orphan them. |

**Starting it never moves the robot.** It sends no goal and no pose, and Nav2
without a goal publishes no velocity. Velocity reaches the robot only through
the bridge (§5), and only for a goal sent from the console. That holds at boot
too.

**Install** (from the dev machine; deploy the code first with `update_edge.sh`):

```bash
roverhub-edge/scripts/install_nav_service.sh
```

It checks that ROS 2, `livox_ws` and `nav_ws` are built on the device, and
writes `~/.config/roverhub/nav.env` from `deploy/nav.env.example` if the device
has none. The example's maps are rover-jetson's office maps (§3); on any
other device, edit the file. Then it runs `nav_service.sh --dry-run` on the
device to prove the file is good, and stages the unit in
`~/roverhub/staging/`, not in `/tmp`. The Jetson's sudo needs a password, so
it stops there, exits 2, and prints the commands to run on the device:

```bash
ssh rover@10.0.12.116
~/roverhub/roverhub-edge/scripts/nav_down.sh      # only if a stack was started by hand
sudo install -m 644 /home/rover/roverhub/staging/roverhub-nav.service /etc/systemd/system/roverhub-nav.service
sudo systemctl daemon-reload && sudo systemctl enable --now roverhub-nav.service
```

**Check it**, about 30 s later:

```bash
roverhub-edge/scripts/install_nav_service.sh --verify     # from the dev machine, read-only
```

That reports whether the unit is enabled and active, and counts the
`Managed nodes are active` lines in `~/nav_logs/nav.log`. With Nav2 there are
two: localisation and navigation. On the device:

```bash
systemctl status roverhub-nav.service --no-pager
journalctl -u roverhub-nav.service -n 40 --no-pager
journalctl -u roverhub-nav.service -f                    # follow it
~/roverhub/roverhub-edge/scripts/nav_check.sh            # the full check (§7)
```

The output goes to the journal and also to `~/nav_logs/driver.log` and
`~/nav_logs/nav.log`, as with `nav_up.sh`. So `nav_check.sh` and the greps in
§7 work unchanged. Each start moves the previous log to `.log.1`; older runs
are only in the journal.

**Change maps:**

```bash
ssh rover@10.0.12.116
nano ~/.config/roverhub/nav.env                          # NAV_MAP_YAML, NAV_PLANNING_YAML, ...
~/roverhub/roverhub-edge/scripts/nav_service.sh --dry-run   # must print "would run"
sudo systemctl restart roverhub-nav.service
```

Then set `NAV_MAP_ID` and `NAV_ZONES_FILE` in the bridge for the new map (§5),
and place the robot again (§6). A key the file does not list is refused, so a
typo stops the service rather than silently changing what the robot plans on.

**Restart without sudo.** For the §8 workaround, for example. Stopping the
wrapper by itself makes systemd start it again:

```bash
ssh rover@10.0.12.116 'kill -INT $(systemctl show -p MainPID --value roverhub-nav.service)'
```

The wrapper passes the SIGINT to the driver and the stack, waits for both to
shut down, and exits; `Restart=always` starts it again 10 s later. (Run from
Command Prompt, not PowerShell, as in §5.)

**Stop it.** Before a FAST-LIO2 survey, for example (guide 12): its driver
and this one cannot share the lidar.

```bash
sudo systemctl stop roverhub-nav.service              # until the next boot
sudo systemctl disable --now roverhub-nav.service     # and keep it off across reboots
```

Don't use `nav_down.sh` or `pkill` on it: systemd would start it again within
10 s. `nav_up.sh` refuses while the service runs, because it finds the
service's driver.

**After a power loss.** The bridge and this unit both start once the network
is up. The stack is back in roughly 20–30 s: the driver, a 6 s settle, then
Nav2's lifecycle managers. AMCL has **no pose**: it logs *"Please set the
initial pose"* and the robot reads `lost` until someone places it (§6).
**A walk that was in progress is not resumed.** The bridge stops the robot when
Nav2's `/cmd_vel` goes quiet for 300 ms, and goals are sent only from the
console. Send it again after placing the robot. The same holds when only the
stack crashes and systemd restarts it.

## 5. Turn nav on in the bridge

Five lines in `robot_bridge/.env` on the Jetson (keep a backup first):

```
DRIVE_CHANNEL=joy
NAV_ENABLED=true
NAV_MAP_ID=map-office-survey2
NAV_PYTHON=/home/rover/roverhub/roverhub-edge/scripts/ros2_python.sh
NAV_ZONES_FILE=/home/rover/maps/office-survey2/zones.json
```

- `NAV_ZONES_FILE` is the `zones.json` from §3.1. Without it, or if it is for
  another map, every walk-to-point is refused (`zones_not_loaded`). A file
  with an empty zone list is valid: it says the map has no zones.
- Optional: `NAV_ZONE_MARGIN_M` (default 0.4) is how close the robot's centre
  may come to a no-go zone or the site boundary. `NAV_SCAN_STALE_MS` (default
  500, range 200–2000) is how old a scan may be before the walk stops.

- `DRIVE_CHANNEL=joy`, not `auto`: under `auto` an unusable `/joy` falls back
  silently to gRPC, which cannot drive continuously. Nav refuses instead.
- `NAV_PYTHON` points at `scripts/ros2_python.sh`, which loads ROS 2 for the
  bridge's nav relay child **only**. Never source ROS 2 into the bridge itself
  (§8).

Restart the bridge so it reads them. ⚠️ **A standing robot lies down**: the
unit's stop signal is SIGINT, and the SDK's handler for it is the safe
lie-down. It comes back within ~11 s.

```bash
ssh rover@10.0.12.116 "kill -INT $(systemctl show -p MainPID --value roverhub-bridge)"
```

(Run from Command Prompt, not PowerShell — PowerShell expands the `$(...)`
locally.)

Check the relay child is on the ROS graph and wired to AMCL:

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml; ros2 node list | grep nav_relay; ros2 topic info /amcl_pose; ros2 topic info /initialpose'
```

Expect `/roverhub_nav_relay`, and one publisher and one subscriber on each topic.

## 6. Place the robot

On LiveOps, **Set position**: press where the robot stands on the floorplan,
drag the way it faces, release. That sends `RESET_POSITION`; the bridge turns it
into AMCL's `/initialpose`. The robot's marker then reads its position from
AMCL (provider `slam`).

### 6.1 The lidar checks the placement (2026-11-11)

A drag by eye on a blank floorplan can be well off: one left AMCL 1.8 m and
75° from the truth, and AMCL went on saying it was localised. So your pose is
now a hint. The relay matches the newest `/scan` against the localisation map
(`/map`) within 3 m of it, at every heading, and places the robot where the
scan fits, if it fits clearly. The console shows one of three outcomes:

| Outcome | What happened |
|---|---|
| **confirmed** | The scan agrees: its match is within 0.25 m and 10° of where you put the robot. It is placed at the match. |
| **corrected** | The scan clearly puts the robot somewhere else. It is placed there; check the marker. |
| **unconfirmed** | Placed exactly where you said. The reason: `no_scan` (no `/scan` in the last second), `no_map`, `poor_fit` (under half the scan lands on the map anywhere nearby), `ambiguous` (two places fit about equally — a corridor, a symmetric room) or `unavailable` (the relay did not answer). Look at the marker before walking. |

It takes well under a second. The robot should be standing still.

### 6.2 The check before every walk

Before each walk-to-point, the bridge asks the same question of AMCL's current
pose. If the scan agrees, the walk goes. If the scan clearly puts the robot
elsewhere, AMCL is corrected first and the walk goes from there — this is what
catches the ~4 cm/min the foot odometry creeps while the robot lies still. If
nothing fits, or the check cannot run, the walk is refused
`REJECTED_NOT_LOCALISED`: set the position again (§6). A goal that replaces one
already walking is not checked again: AMCL's pose is never moved under a walk.

No-go zones are enforced against AMCL's pose, so leave the check on.
`NAV_LOCATE_CHECK=false` in `robot_bridge/.env` turns it off — only for a site
whose map the scan cannot match, and then walks trust AMCL alone. Set
position's own check (§6.1) is not affected.

<!-- First-walk results go in §7 once they are measured. -->

## 7. First walk

*To be written from the first supervised walk: the 1 m goal, the E-Stop
mid-walk, and what each measured.* Preconditions: handheld remote off, tether
on, E-Stop in hand, both §4 (with `--nav2`) and §5 done.

**Before the robot stands up**, with the stack running, check what the desk
could not (the 2026-11-11 changes). *Written from the code on 2026-11-11, not
yet run on the device.*

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/nav_check.sh'
```

It prints one line per check, PASS / WARN / FAIL / SKIP, and exits non-zero
on any FAIL. It is read-only: it queries the graph, and starts, stops and
commands nothing. It takes about a minute, because it measures the rates one
topic at a time. Expect:

- `/odom` near 50 Hz (WARN outside 40–60). Each of `/livox/lidar`, `/scan`
  (WARN under 5 Hz), `/front_scan_now`, `/back_scan_now` and
  `/foot_odom/data` has a publisher and a rate.
- `/planning_map` published and read by `global_costmap`.
- `/stop_zone` and `/slow_zone` listed.
- `map_server`, `amcl`, `planning_map_server`, `controller_server`,
  `planner_server` and `collision_monitor` all `active`.
- TF `odom → base_link` resolves. `map → odom` is a WARN until the robot is
  placed (§6).
- `/scan height limit` PASS (§8 explains a WARN there).
- No parameter or plugin errors in `~/nav_logs/nav.log`.
- `/roverhub_nav_relay` on the graph (§5).

Without `--nav2`, the Nav2 checks read `SKIP  Nav2 not running, skipped`. If
the collision monitor rejects `points`, the installed Nav2 is newer than Humble
and wants the polygon as a string. If `odom_tf` warns that it refused a twist,
the robot's foot odometry carries no usable speed; the transform still goes
out.

Then record the load baseline, with perception running as it will in use:

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/measure_nav_load.sh 60'
```

It prints CPU % per core and resident memory for each nav and perception
process, the machine's CPU and free memory, and the `/livox/lidar` and
`/scan` rates over the same 60 s. It also appends the table, timestamped, to
`~/nav_logs/load.log`. Its own two `ros2 topic hz` processes are on a line of
their own; discount them.

**Then, in this order, each result written down here:**

1. Send a goal 1 m ahead, on the walked corridor, with at least 1 m of clear
   floor beyond it. A wall within 0.95 m straight ahead stops the robot and
   it cannot turn away by itself; take control if that happens.
2. Fire E-Stop mid-walk. Record the stop time.
3. Mid-walk, stop the lidar driver (`pkill -x livox_ros_drive` on the Jetson).
   The robot must stop within about a second, and the console must say it can
   no longer see obstacles.
4. Draw a no-go zone, rebuild and copy the zone file (§3.1), restart the
   stack and the bridge, and tap inside the zone. The goal must be refused.
5. `/joy` silence: with the bridge stopped, run `scripts/probe_joy_silence.py`
   (its header has the safety rules) to see whether the robot keeps walking
   when drive frames stop. The publisher now rests the robot itself after
   150 ms without a fresh frame; this measures what happens if that fails too.
6. In the bridge log, look for `joy publisher watchdog tripped`. Any line
   means the bridge stalled for more than 150 ms during a drive.

### 7.1 The obstacle cloud (off by default)

*Written from the code on 2026-11-11, not yet run on the device.* Design and
numbers: `nav_stack/README.md`, "The obstacle cloud".

The local costmap marks from `/scan`, which is cut 1.2–2.0 m above the floor,
and from the robot's two narrow near-field scans. Between the floor and 1.2 m
nothing else marks, so a chair or a box can be invisible to the controller.
`--obstacle-cloud` changes that:

- `cloud_to_scan` also cuts **0.05–0.9 m above the floor** out of the levelled
  cloud.
- It thins the result to one point per 5 cm voxel, at most 3000 points.
- It publishes it on `/obstacle_cloud`, stamped like `/scan`.
- A voxel layer in the local costmap, `low_obstacle_layer`, marks from it and
  clears from it.

It is off unless asked for. With it off, every parameter is what it was. Turn
it on only after the first walk has passed without it, so that one change is
tested at a time.

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/nav_up.sh --nav2 <map.yaml> --planning-map <planning.yaml> --obstacle-cloud --lidar-z <m>'
```

`--obstacle-cloud` needs `--nav2`. `--lidar-z` replaces the 0.25 m
placeholder for the lidar's height above `base_link`. Add `--dry-run` to print
the launch line without starting anything.

**What it sees, and what it cannot.** The lidar's lowest beam is 7° below its
own horizon. The mount is tilted nose-down, about 5.3° standing and 5.9°
walking. *That direction is derived from the sign of the measured
`floor_slope_x`, not measured directly.* With the lidar about 0.75 m up:

| direction | lowest thing seen at 1 / 2 / 2.5 m | floor first seen |
|---|---|---|
| ahead | 0.53 / 0.31 / 0.20 m | ~3.4 m |
| sideways | 0.63 / 0.50 / 0.44 m | ~6 m |
| behind | 0.72 / 0.69 / 0.68 m | ~25 m |

- **Ahead:** a 0.3 m box is seen from about 2 m and then held as the robot
  closes in. A chair seat is seen from about 1.4 m. Desks and tables are seen
  at any range.
- **It never sees:**
  - anything under about 0.2 m within its 2.5 m range;
  - low things beside or behind the robot;
  - drops of any kind. Stairwells and edges still need no-go zones.
- **Why the range stops at 2.5 m:** the floor ahead comes into view at about
  3.4 m. A floor return in the band would be held as an obstacle. A steeper
  final mount brings the floor closer; re-measure the tilt before using this
  there.

**Before turning it on:**

1. Measure, with the robot standing:
   - floor to the body centre: `base_link_height`;
   - floor to the lidar's optical centre.
   Then set two values in `nav_stack/config/obstacle_cloud.yaml`:
   `base_link_height`, and `origin_z` = −`base_link_height`. Keep
   `tests/test_obstacle_cloud.py` green. Pass the lidar height minus
   `base_link_height` as `--lidar-z`.
2. Rebuild once, because a new data file is installed:
   `cd ~/roverhub/nav_ws && colcon build --symlink-install --packages-select nav_stack`.
3. Baseline with it off and perception running: `scripts/nav_check.sh`, then
   `scripts/measure_nav_load.sh 60`. Note three numbers: the `/scan` rate, and
   the CPU of `cloud_to_scan` and of `controller_serv`.
4. Restart with `nav_down.sh`, then `nav_up.sh --nav2 ... --obstacle-cloud
   --lidar-z <m>`. In `~/nav_logs/nav.log`, find the `obstacle cloud ON` line
   and check:
   - the band reads 0.05–0.9 m;
   - "floor visible from" is at least 0.5 m beyond 2.5 m;
   - there is no `NOT published` error;
   - there is no "reaches the floor" warning.
5. Run `scripts/nav_check.sh` and check:
   - `/obstacle_cloud` runs at 5 Hz or more, with a stamp age under 0.2 s;
   - `low_obstacle_layer` is loaded and `local_costmap` subscribes to it;
   - there are no plugin or parameter errors;
   - `/scan` is still at 5 Hz or more.
6. Run `scripts/measure_nav_load.sh 60` again and compare it with step 3. Stop
   if `/scan` falls under 5 Hz or a core is saturated. Grep `nav.log` for
   `point cap`: frequent hits mean the cap is thinning the cloud.
7. Write down the `/livox/lidar stamp age` line from `nav_check.sh`. It does
   not affect this design. It decides whether anything could ever read the
   raw cloud through TF.
8. With the robot standing still in an open corridor, look at the local
   costmap. Nothing new may appear on open floor or around the body. If
   something does, it is a floor or body return: recheck step 1 and the tilt,
   and look for the 0.48 m sliver at 82–83° seen on 2026-11-09.
9. With the robot still, put a box of about 0.3 m 2 m ahead, and a chair
   1.5 m ahead. Both must be marked. Remove the box: it stays marked, which is
   expected (a voxel is cleared only by a ray through it).
10. Turn the robot in place by hand near the box and watch for a smeared
    trail of marks. A cloud stamped on receipt smears while turning, and the
    voxel layer keeps the smear.
11. Check that `nav_check.sh`'s `/scan height limit` line reads PASS (§8).
12. Only then walk with it on, as a change of its own, and write the results
    here.

## 8. When something's wrong

| Symptom | Cause |
|---|---|
| Map, scripts or workspace gone after a reboot | They were in `/tmp`, which the Jetson wipes on every boot. Keep maps in `~/maps/` and use `nav_ws` (§2–3). The Jetson has also been rebooting on its own (power, under investigation) — check `uptime -s` before blaming software. |
| `nav_up: a lidar driver ... is already running` | A driver from an earlier run, or `roverhub-nav.service` is running (§4.1). For the first, `nav_down.sh` stops it. For the second, use `systemctl`, not `nav_down.sh`. The kernel truncates the driver's name to 15 characters, so `pgrep -x livox_ros_drive` finds it and `pkill -x livox_ros_driver2_node` silently matches nothing. |
| `nav_down: the nav stack runs as roverhub-nav.service; nothing stopped` (exit 3) | Correct: killing it would only make systemd restart it. Stop it with `sudo systemctl stop roverhub-nav.service` (§4.1). |
| `nav_down: still alive after SIGKILL` (exit 1) | A process in uninterruptible sleep, usually a driver stuck on the network. It names the pids. Check `cat /proc/<pid>/stack` before rebooting. |
| Processes left after `nav_down.sh` that had to be killed by pid (before 2026-11-11) | `nav_down.sh` SIGKILLed only names on its list, and nothing else in the process groups `nav_up.sh` recorded. It now kills those groups whole. Under the service, the unit's cgroup does it. A contributing cause is that `nav_up.sh`'s `&` starts its children with SIGINT ignored (bash, job control off), so the `ros2 run` wrapper sits through the first SIGINT. |
| `roverhub-nav.service` failed, `status=78` | `nav_service.sh` refused the config: no `nav.env`, a missing map, an unknown key, a bad value, or ROS 2 / a workspace not built. `journalctl -u roverhub-nav.service -n 20` names it. Fix it, check with `nav_service.sh --dry-run`, then `sudo systemctl restart roverhub-nav.service`. |
| `roverhub-nav.service` restarts every 10 s: `a lidar driver or AMCL is already running` | A stack started by hand with `nav_up.sh` while the unit was stopped. Run `nav_down.sh` (it works while the unit is between restarts), and the unit takes over on its next try. |
| An ssh session dies the moment you run `pkill -f ...` | The pattern is on ssh's own command line, so the kill matches the session. Use `pkill -x <name>`, or a bracketed pattern (`"[l]ivox"`). |
| ⚠️ **Open issue:** `/scan` stops (AMCL never updates; the robot reads `lost` and nav refuses) | Seen three times on 2026-11-10 -- after two bridge restarts and once after another process subscribed to the lidar -- leaving `cloud_to_scan` alive at ~1% CPU receiving nothing, while the driver kept publishing `/livox/lidar` and a fresh subscriber got it fine. Its subscription is already best-effort, so it is not a wedged reliable reader; the cause is not yet known. **Workaround: restart the stack after the bridge** (`nav_down.sh` then `nav_up.sh`; under the service, the no-sudo restart in §4.1), then set the position again (§6). It fails safe. Recreating the subscription inside the process does not help (31 tries, nothing): the whole participant goes deaf, and only a new process hears the lidar again. So `cloud_to_scan` exits after 3 s of silence (`exiting so the launch file respawns this node` in `~/nav_logs/nav.log`) and `nav.launch.py` respawns it a second later. AMCL keeps its pose across the gap. |
| AMCL never leaves "set the initial pose" | Nobody placed the robot (§6), or `NAV_MAP_ID` does not match the console map the position was set on — the bridge refuses a pose on a different map. |
| Robot reads "lost" a few seconds after being placed | Fixed 2026-11-10: AMCL publishes `/amcl_pose` only after the robot moves, so the relay now reports the pose from TF `map → base_link` at 10 Hz. If it recurs, check `/tf` is flowing. |
| `nav_up: --nav2 needs --planning-map` | No planning grid given, or the path is wrong. Make one (§3.1). The localisation map is never planned on. |
| A goal is refused or aborts at once though the floor is clear | The goal, or the robot, is outside the walked corridor of the planning grid, so it is in unknown space. Tap on the path the robot walked during the survey, or re-survey to widen it. |
| Walk refused or stopped "it can no longer see obstacles" (`scan_stale: lidar`, `front` or `back`) | That scan stopped arriving at the relay child for longer than `NAV_SCAN_STALE_MS`. `lidar` is `/scan` (the driver or `cloud_to_scan`); `front` and `back` are the robot's own scans through `scan_restamp`. Check `ros2 topic hz` on each. If `/scan` is only slow under load, raise the limit, up to 2000. |
| Walk refused `REJECTED_NOT_LOCALISED` | The pre-walk check (§6.2): the scan does not match the map where AMCL has the robot, or no recent `/scan` / no `/map` reached the relay. Set the position again; if it comes back `unconfirmed`, its reason says which. |
| Walk refused `zones_not_loaded` | `NAV_ZONES_FILE` is unset, unreadable, malformed, or made for a different map than `NAV_MAP_ID`. The bridge log says which at start-up. |
| Walk refused or stopped "in or too close to a no-go zone" or "outside the site boundary" | The robot's own position is within `NAV_ZONE_MARGIN_M` of a zone. Drive it clear by hand; nav will not. |
| Robot stops facing a wall and will not turn | The collision monitor's stop zone reaches 0.95 m ahead of the robot's centre, and a stop also zeroes turning. Take control and turn it away. |
| Nav goals refused "joy_unusable" | `DRIVE_CHANNEL` is not `joy`, the robot is not in a walk state, or the handheld remote is on. |
| Low-level telemetry (battery, IMU) goes silent after a nav change | ROS 2 sourced into the bridge's own environment: its CycloneDDS libraries shadow the ones `dds_middleware_python` bundles. Only `NAV_PYTHON` (the relay child) may load ROS 2. |
| The local costmap shows nothing from the lidar: only the robot's two narrow scans mark, and walls beyond 3.5 m never appear (*from the code, 2026-11-11, not seen on the device*) | The height-limit trap. In Nav2 Humble a costmap source's `min_obstacle_height` and `max_obstacle_height` both default to 0.0. Points outside that window, measured in `odom`, are dropped. `/scan` arrives `lidar_z` (0.25 m) above `base_link`, so it fell outside. `nav2_quad.yaml` now sets −1.0…2.0 on all three sources and on the layer. `nav_check.sh`'s `/scan height limit` line reads the value the running costmap uses: a WARN means the installed yaml is older than the fix, so pull and restart. Found by reading the configuration, not on the device. |
| With `--obstacle-cloud`, the local costmap marks open floor ahead, or a ring around the robot (*from the code, 2026-11-11, not seen on the device*) | Floor or body returns in the 0.05–0.9 m band. Either `base_link_height` / `--lidar-z` is wrong, which slides the band down by the error, or the tilt is wrong: `floor_slope_x` is a fixed measurement, and the real tilt moves with posture. Measure both standing (§7.1 step 1). Check the "floor visible from" figure on the `obstacle cloud ON` line in `nav.log` against `obstacle_range_max` (2.5 m). Turn it off (drop `--obstacle-cloud`) while you do. |
| `obstacle cloud hit its 3000-point cap` in `nav.log` (*from the code, 2026-11-11, not seen on the device*) | More than 3000 voxels were in the band within 2.5 m, so the cloud was thinned evenly and small things may be missed. Occasional hits in clutter are expected. If it happens on most frames, raise `obstacle_max_points` in `config/obstacle_cloud.yaml` and re-measure the CPU with `measure_nav_load.sh` before keeping it. |
