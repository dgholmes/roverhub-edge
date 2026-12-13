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
§8 rows about it, and for what was added on the evening of 2026-11-11: the
`--free boundary` grid in §3.1, §5.1 (the new bridge unit), §7.1 (the
obstacle cloud, now on by default), §7.2 (walking round a box) and the §8
rows that mention them.

Design: `docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md` (root repo).

## 1. What runs

```
Mid-360S ─► livox_ros_driver2 ─► /livox/lidar ─► cloud_to_scan ─► /scan ─► AMCL ─► map → odom
                                                              └─► /obstacle_cloud ─► both costmaps (--nav2)
robot ─► /foot_odom/data (200 Hz) ─► odom_tf ─► odom → base_link (x, y, heading only)
                                             └─► /odom (reliable, Jetson clock) ─► Nav2
                                     map_server ◄── the survey's high slice (localisation)
                                     Nav2 (--nav2 only): planning_map_server ◄── the planning grid,
                                       planner, RPP controller, velocity smoother,
                                       collision monitor (body approach + slow zone) ─► /cmd_vel
bridge ─► nav relay child (ROS 2) ◄─► /amcl_pose, /initialpose, navigate_to_pose, /cmd_vel,
                                      and the age of /scan, /front_scan_now, /back_scan_now
        ─► NavSupervisor ─► DriveChannel ─► /joy ─► robot
```

- **Two maps, two jobs.** AMCL localises on the survey's high slice (`/map`).
  The planner plans only on the **planning grid** (`/planning_map`, §3.1). With
  `--free boundary` it is free anywhere inside the boundary drawn in the
  console that the robot can reach from where it walked, and occupied for
  everything seen 0.05–0.9 m above the floor, for no-go zones and outside the
  boundary. The planner never plans through unknown space.
- **Live obstacles.** The grid knows only the day of the survey. The obstacle
  cloud (§7.1) marks what the lidar sees 0.05–0.9 m above the floor now, in
  both costmaps, so the planner routes round a box the grid does not hold.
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

**Build the office grid with `--free boundary`** (operator decision,
2026-11-11). The robot may then walk anywhere inside a boundary you draw,
minus walls, furniture and no-go zones, as long as it can get there from the
path it walked in the survey. The stricter `--free walked` is at the end of
this section.

**1. Draw the boundary, in the console.** On **Missions › Maps**, on the
office map, draw a **geofence** round the office. Then draw a **no-go** zone
over every drop and every stair inside it.

- Draw the geofence round the outside of the walls, not along their inside.
  The bridge refuses a goal, and stops a walk, when the robot's centre is
  within `NAV_ZONE_MARGIN_M` (0.4 m) of the geofence's edge (§5). The walls
  themselves stay obstacles in the grid.
- Stairs are drawn as no-go for now. They will become a zone kind of their
  own, crossed only by a Stairs mission step (the stair-climbing workstream).

**2. Export the survey path, on the Jetson.** Skip this if `track.csv` from
this survey already exists. `A B` are the same two numbers that were given to
`level_pcd.py` for this survey's cloud:

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; python3 ~/roverhub/roverhub-edge/scripts/survey/export_track.py <bag_dir> ~/maps/office-survey2/track.csv --level A B'
scp rover@10.0.12.116:maps/office-survey2/track.csv <survey>/
```

**3. Build the grid, on the dev machine**, from the root repo. Fetch the map
from the backend first: its zones are burnt into the grid and written to
`zones.json`. Fetch it again after every zone change. A copy saved before the
geofence was drawn has none, and the run is refused.

```bash
mkdir -p build/planning/office
curl -sf http://localhost:8000/maps/map-office-survey2 -o build/planning/office/map.json
#   (with sign-in on, add  -H "Authorization: Bearer $TOKEN")
python tools/map_prep/planning_grid.py <survey>/survey2-levelled.pcd <survey>/track.csv \
    --like <survey>/survey2-structure_floor0.yaml --out build/planning/office --name survey2 \
    --map-json build/planning/office/map.json --free boundary
```

It writes `survey2_planning.pgm`, `.yaml`, `.png`, `.json` and `zones.json`.
A refused run (exit code 3) writes the `.png`, `.json` and `zones.json` so
you can see why, but no `.pgm` or `.yaml`, and it deletes an older pair with
the same name.

Read what it prints before using the result:

- `accepted` must be `true`. If not, `rejected_because` says why:
  `no_geofence` (no geofence in the map json, or no `--map-json`),
  `path_coverage` or `cloud_not_level`.
- `path_coverage` should be close to 1.0. Below 0.95 the tool refuses: the
  walked path must lie in the free area. If it does not, the boundary or the
  obstacles are wrong.
- `trajectory.tilt_deg` should be about 0. Over 1° it warns: the track was
  not levelled like the cloud (wrong `A B`).
- `trajectory.height_above_floor_m` is the lidar's height over the floor. It
  should be steady. Compare it with your tape measure (§7.1, step 1).
- `free_components` and `largest_component_m2`: one big piece is the goal.
- `boundary.unreachable_open_m2` is open floor inside the boundary that the
  path cannot reach. A large number usually means a doorway came out as an
  obstacle.
- `floor_evidence.free_no_floor_far_m2` and `free_below_floor_m2`. Each also
  prints a `WARNING:` line when it is not zero. Look at every patch (below).
- `zone_swept_cells_removed`: path cells a zone took away. Any at all prints a
  warning naming the zone. It may be right; check it.

Then open `survey2_planning.png`. In this mode it is in colour:

| Colour | Meaning |
|---|---|
| white | free |
| amber | free, but no floor return and more than 3.5 m from the path. Nobody saw floor there |
| red | free, with returns more than 0.15 m below the floor: a stairwell, a ramp down, or a reflection |
| blue | the walked path |
| black | obstacle: low-band returns, or the localisation map's structure |
| purple | inside a no-go zone |
| dark grey | outside the boundary |
| light grey | open floor inside the boundary that the path cannot reach |

Draw a no-go zone over any amber or red patch that is not floor, then go back
to step 3. Neither colour changes a cell by itself.

**4. Copy it to the Jetson**, beside the localisation map:

```bash
scp build/planning/office/survey2_planning.pgm build/planning/office/survey2_planning.yaml build/planning/office/zones.json rover@10.0.12.116:maps/office-survey2/
```

**Steps 3 and 4 are the first install, and the fallback.** Once the device has
these files and its nav stack runs, send later changes from the console
instead (§3.2). By hand, redo steps 3 and 4 whenever a zone changes, then
restart the stack and the bridge: the robot enforces the zone file it was
given, not what the console shows.

**5. Check the robot runs the console's map** (schema 0.0.20, 2026-11-11;
*written from the code, not yet run on the device*). Every floor has a content
hash: sha256 over its localisation grid's and planning grid's pixels and
placement and the map's zones (`shared/schemas/map_hash.py`; zone labels are
left out). The console shows its first 12 digits on **Missions › Maps** under
the map's name; the full value is `floors[N].content_hash` in
`GET /maps/<map_id>`. On the Jetson:

```bash
ssh rover@10.0.12.116 'python3 ~/roverhub/roverhub-edge/scripts/map_hash.py --expect <the console hash>'
```

It reads `NAV_MAP_ID` and `NAV_ZONES_FILE` from the bridge's `.env` and the
maps from `~/.config/roverhub/nav.env`, exactly as the bridge does, and says
`MATCH` (exit 0) or `DIFFERENT` (exit 1). The same script with `--map-id`,
`--map-yaml`, `--planning-yaml` and `--zones` checks the files in
`build/planning/...` before the scp.

The bridge hashes the same files at start, logs `map hash: ...`, and
publishes it as `nav_map_hash` (`GET /robots`). A walk, a Set position or a
route leg planned on another version is refused
`REJECTED_NAV_MAP_HASH_MISMATCH`, and the backend refuses such a route before
sending it. A hash missing on either side (an older console or backend, a
map stored before 0.0.20, files the bridge could not hash) is accepted with a
warning in the bridge's log, as before.

⚠️ **The lidar cannot see a drop** (stairs down, a ledge, a hole) or a low
object close to the robot. In boundary mode a drop **anywhere inside the
boundary is free** unless you draw it, and so is glass at floor level, which
the lidar sees through. A no-go zone is the only protection. Draw one over
every drop and every stair, and look at every amber and red patch, before any
walk.

**The stricter alternative: `--free walked`.** Leave out `--free boundary`
(walked is the tool's default). Free is then only within 0.25 m of the walked
path, or within 0.75 m of it with a clear line back to it; everything else is
unknown, and the planner refuses unknown. It needs no geofence, and a drop
matters only next to the walked path. The preview is the grid in grey; the
free strip must lie along the corridors the robot walked.

### 3.2 Send to robot: console edits reach a provisioned device (2026-11-18)

*Written from the code, at the desk; not yet run on the device.* Schema
0.0.26 on the bridge, the backend and the console.

This replaces steps 3–4 of §3.1 for a device that already runs this map:
the nav stack is up (§4.1), `NAV_ENABLED=true`, and `NAV_MAP_ID` names the
map. The first files still go on by hand (§3, §3.1); so do a new map id, a
device without `NAV_PLANNING_YAML`, and anything below when it refuses.

**In the console:** Missions › Maps, the map, the **로봇 지도** block. A robot
whose `nav_map_hash` differs from the floor's hash reads **다름**; **로봇에
보내기** (engineers only, `configure`) sends `SYNC_MAP` with the floor's
`content_hash`. LiveOps shows an amber line while they differ.

**What the bridge does** (`robot_bridge/map_sync.py`, every step in the
journal as `map sync: ...`):

1. Downloads `GET /maps/<id>` and the floor's `planning` and `grid` with its
   device key (`CLOUD_API_KEY`).
2. Builds the files beside the ones it replaces: each grid as a plain 8-bit
   PGM; each yaml a copy of the device's own, every line kept and only
   `resolution:` / `origin:` rewritten when they differ (the `image:` line is
   never changed, so the PGM keeps its name); `zones.json` as
   `planning_grid.py` writes it.
3. Hashes them. Not the console's version: it fails and touches nothing.
4. Replaces only the parts whose hash changed (planning grid, localisation
   grid, zones), and in each only the files whose bytes differ. Each file
   first goes to `<name>.bak-<UTC time>` beside it (the newest 3 are kept);
   the new one is renamed over it. Symlinks are followed. `nav.env` and the
   bridge's `.env` are never changed.
5. Makes them live without a restart: the zones reload into the bridge's zone
   gate; the planning grid reloads through Nav2's `load_map` service on
   `/planning_map_server` — with the obstacle cloud on, as the copy with
   unknown served as occupied, rewritten in `~/.cache/roverhub/nav_stack/
   planning_map/` exactly as the launch writes it; and, only if the
   localisation grid changed, `/map_server/load_map` for AMCL.
6. Hashes the real files again; the new `nav_map_hash` goes out with the next
   registration.

While it runs the bridge refuses walks, Set position, missions, Resume and a
survey (`REJECTED_MAP_SYNCING`); driving by hand and every stop still work.

**Refused, nothing touched:** nav off (`REJECTED_NAV_DISABLED`), another map
(`REJECTED_NAV_MAP_MISMATCH`: "this robot is set up for map …"), a walk or
its re-check running (`REJECTED_NAV_GOAL_ACTIVE`), a mission run active
(`REJECTED_RUN_ACTIVE`), E-Stop (`REJECTED_ESTOP`), a survey holding the
lidar (`REJECTED_SURVEY_ACTIVE`), another send in progress
(`REJECTED_MAP_SYNC_BUSY`). The backend refuses first, in its own words, a
bridge older than 0.0.26, a robot registered for another map, and a floor
whose version moved on since the console loaded it.

**Afterwards:**

- *Planning grid or zones only:* nothing else to do. AMCL keeps its pose.
- *Localisation grid changed:* the result says so and the console asks for
  it: AMCL starts over on the new map, so **set the robot's position** (§6).
  The saved pose is cleared too (§6.3).
- *It failed after replacing files:* every file is put back from its
  backup, the old maps are reloaded the same way, and the reason ends "the
  previous map was restored". If the restore itself failed, the reason says
  so and every nav goal is refused until the nav stack and the bridge are
  restarted; the `.bak-` files beside each map file are the old versions.

**Check it on the device** as in §3.1 step 5: `scripts/map_hash.py --expect
<the console hash>` says `MATCH`.

**What could not be checked at the desk:** the `load_map` calls against a
running Nav2 (AMCL's and the global costmap's reaction to a new map), and how
long a reload takes on the Jetson. The first run should watch
`journalctl -u roverhub-bridge -f | grep 'map sync'` and the nav stack's own
log, then place the robot and walk a short goal.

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

**Change maps: use the console (2026-11-20, schema 0.0.29).** Missions ›
Maps › the map › Robot maps › **Use this map** on the robot (engineers; the
robot must be standing idle: no walk, no mission run, no survey, not
E-Stopped). The bridge (`USE_NAV_MAP`, `robot_bridge/map_sync.py`):

1. builds the floor's files from the cloud into `~/maps/<map_id>/`
   (`floor<i>_localisation.{pgm,yaml}`, `floor<i>_planning.{pgm,yaml}`,
   `zones.json`) and checks they hash to the console's version — nothing is
   written if they do not;
2. records the choice in `~/.local/state/roverhub/nav_map.json`, which the
   bridge reads over `NAV_MAP_ID` / `NAV_ZONES_FILE` in its `.env`, and
   `nav_service.sh` over `NAV_MAP_YAML` / `NAV_PLANNING_YAML` in `nav.env`.
   **Neither env file is edited**;
3. restarts this unit with the no-sudo restart below, switches its own map in
   place (no bridge restart), and answers *relocalise*: place the robot again
   (§6, LiveOps › Set position).

It works on a device that has never had a map: with no map in `nav.env` and no
choice, the unit stays `active` and waits (journal: *no map yet … Waiting for
one*), and the first **Use this map** starts it. It is refused
`REJECTED_NAV_NOT_INSTALLED` where this unit is not installed or nav_ws is not
built, and `REJECTED_NAV_NOT_RUNNING` where the unit is installed but failed or
stopped (the bridge has no sudo to start it: `sudo systemctl restart
roverhub-nav.service`, then try again).

Which map a device runs: `cat ~/.local/state/roverhub/nav_map.json` (no file:
`nav.env`'s). **To go back to `nav.env`'s maps**, delete that file and restart
both the nav unit and the bridge.

**Change maps by hand — the fallback** (no console, or a map that is not in
the cloud). First delete `~/.local/state/roverhub/nav_map.json` if it exists:
while it does, it overrides everything below.

```bash
ssh rover@10.0.12.116
rm -f ~/.local/state/roverhub/nav_map.json               # the console's choice, if any
nano ~/.config/roverhub/nav.env                          # NAV_MAP_YAML, NAV_PLANNING_YAML, ...
~/roverhub/roverhub-edge/scripts/nav_service.sh --dry-run   # must print "would run"
sudo systemctl restart roverhub-nav.service
```

Then set `NAV_MAP_ID` and `NAV_ZONES_FILE` in the bridge for the new map (§5),
restart the bridge, and place the robot again (§6). A key the file does not
list is refused, so a typo stops the service rather than silently changing
what the robot plans on.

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

**Lending the lidar to a survey, without sudo (2026-11-16).** A survey started
from the console (guide 17) does not stop this unit. The bridge writes
`~/.local/state/roverhub/nav.pause` (`NAV_PAUSE_FILE`); within a second the
wrapper stops its driver and Nav2 and waits, the unit staying `active`
(journal: *a survey has the lidar*). When the file is gone and no survey
driver or FAST-LIO2 is left, it starts both again (*taking the lidar back*);
AMCL then waits for Set position, as after any restart. A pause file written
before the current boot (its `boot_id` line) is ignored. A hand-run survey
(guide 12) still needs the unit stopped as above, or the same file written by
hand: `printf 'boot_id=%s
' "$(cat /proc/sys/kernel/random/boot_id)" > ~/.local/state/roverhub/nav.pause`.

**After a power loss.** The bridge and this unit both start once the network
is up. The stack is back in roughly 20–30 s: the driver, a 6 s settle, then
Nav2's lifecycle managers. AMCL has **no pose**: it logs *"Please set the
initial pose"* and the robot reads `lost` until someone places it (§6).
**A walk that was in progress is not resumed.** The bridge stops the robot when
Nav2's `/cmd_vel` goes quiet for 300 ms, and goals are sent only from the
console. Send it again after placing the robot. The same holds when only the
stack crashes and systemd restarts it.

### 4.2 Where the lidar sits on the robot (`base_link → livox_level`)

`nav.launch.py` publishes one static transform for the lidar:
`base_link → livox_level`, launch arguments `lidar_x`, `lidar_y`, `lidar_z`.
AMCL localises through it, the costmaps place every lidar point with it, and
the bridge's scan matcher (§6.1, §6.2, the walk check) reads it from TF to
turn the pose it finds for the **scan** into a pose of **base_link**. Without
it the bridge refuses every lidar match (`no_lidar_tf`).

| | Value | Status |
|---|---|---|
| `lidar_x` | 0.234 m (lidar ahead of base_link) | **Measured** 2026-11-13 |
| `lidar_y` | 0.015 m (to the left) | **Measured** 2026-11-13 |
| yaw | 0 | Measured −1.0 to −1.3°, within the fit's noise; left at 0 |
| `lidar_z` | 0.25 m | **Placeholder** — §7.1 step 1 |

**How x and y were measured.** A planar hand-eye fit of the robot's foot
odometry (`/foot_odom/data`, which is base_link) against FAST-LIO2's lidar
odometry (`/Odometry`) over 3 s windows, on both office-survey bags of
2026-11-09: `room_20261109_1810` gave +0.236 / +0.014 m (residual 0.022 m),
`room_20261109_1739` +0.232 / +0.023 m (0.017 m). The script is
`nav_stack/localiser/fit_lidar_offset.py`; its header says what it measures
and its caveats. Run it on the Jetson:

```bash
source /opt/ros/humble/setup.bash; python3 ~/roverhub/roverhub-edge/nav_stack/localiser/fit_lidar_offset.py ~/bags/<bag> 3.0
```

**Why it matters.** Until 2026-11-13 x and y were 0. A forward offset does
not show on a straight walk, only in rotation: turning on the spot, the lidar
sweeps a chord of 2·d·sin(θ/2) round base_link. With the lidar placed at 0, 0,
odometry and the scan disagreed after a turn by a median 0.11 m for 15–45°
turns, 0.24 m for 45–90° and 0.38 m (max 0.42) for 90–180°. That stopped
walks (*"localization_lost: the scan fits 0.47 m / 3 deg from where AMCL has
the robot"*), almost always during or right after a turn, and the idle
re-check then moved the pose ~0.4 m.

**Re-measure it whenever the backpack mount moves.** It is a property of the
mount, not of the robot, and the final case tilts the lidar. Record a survey
bag with plenty of on-the-spot turns both ways (guide 13), run the fit, and
pass the answer as `NAV_LIDAR_X` / `NAV_LIDAR_Y` in `nav.env` (§4.1) or
`nav_up.sh --lidar-x / --lidar-y`, or change the launch defaults in the repo.
`nav_check.sh` prints the transform the running stack publishes and warns if
x and y are both 0.

**Deploy the bridge and the nav stack together, and restart both.** The bridge
converts with whatever TF says, so a new bridge on an old stack (x, y = 0)
behaves exactly as before. But an **old** bridge on a **new** stack treats the
scan's pose as base_link's: every reseed it publishes lands ~0.23 m ahead of
the robot.

**x and y also place the obstacle cloud's body crop** (2026-11-16, §7.1). The
low obstacle band drops every point inside the robot's footprint, padded
0.05 m, in base_link, and `lidar_x` / `lidar_y` are what move that box into
the lidar's frame. A wrong x or y therefore also lets part of the body through
as an obstacle on one side, and crops real ground on the other.

### 4.3 Foot odometry's distance scale (`odom_distance_scale`)

The same fit (§4.2) found that the robot's foot odometry counts distance
**short** and gets turns **right**: distance ×1.104 (`room_20261109_1810`) and
×1.091 (`room_20261109_1739`) against FAST-LIO2, with the turn angle right to
0.5 %. An earlier, independent replay (2026-11-11) had read "a distance
0.88×", the same direction.

Since 2026-11-16 `odom_tf` corrects it (edge working tree, **not yet run on
the robot**). Every step the odometry reports is scaled by
`odom_distance_scale` (launch default **1.10**) before it goes into
`odom → base_link` and `/odom`; the linear speed in `/odom` is scaled the
same way. Heading is never touched, and the first pose after a start goes out
unchanged, so nothing jumps.

| Where | How |
|---|---|
| Service | `NAV_ODOM_DISTANCE_SCALE=` in `nav.env` (§4.1); empty = 1.10 |
| By hand | `nav_up.sh ... --odom-distance-scale 1.10` |
| Off (raw odometry) | `1.0` in either |

Both accept 0.8 to 1.25 and refuse anything else (`110` for `1.10` is a
typo, not a robot). `nav_check.sh` prints the scale the running `odom_tf`
uses, and warns at 1.0.

⚠️ **This also changes how fast the robot walks under Nav2.** The bridge
trims Nav2's sticks until the speed in `/odom` matches the speed asked for
(`robot_bridge/joy_trim.py`). With the scale on, the robot reaches the asked
speed by the corrected measure, so it walks **about 9 % slower over the
ground** than before for the same asked speed. Before, it overshot by the
same amount. Nothing in the bridge changed.

**Check it on the robot** (the lidar is not needed). Tape a straight 3 m line
on the floor. With the stack running and Nav2 not driving:

```bash
ssh rover@10.0.12.116
source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run tf2_ros tf2_echo odom base_link      # Ctrl-C after a reading: x, y at the start mark
# walk the robot along the tape with the remote, stop on the end mark
ros2 run tf2_ros tf2_echo odom base_link      # x, y at the end mark
```

The straight-line distance between the two readings should be 3.0 m ± 0.1.
Do it three times. Then once with `NAV_ODOM_DISTANCE_SCALE=1.0` (restart the
service): that should read about 2.7 m. If the scaled reading is off by more
than 5 % every time, the scale for this floor is 3.0 divided by the raw
reading: set it in `nav.env` and write the measurement down here.
Re-measure after a firmware update or on a very different floor.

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

### 5.1 Deploy first, then the new bridge unit (2026-11-11)

*Written from the code (edge `764b163`), not yet run on the device.*

Since 2026-11-11 the bridge:

- keeps a latched E-Stop and the control owner across a restart, in
  `~/.local/state/roverhub/bridge-state.json` (`BRIDGE_STATE_DIR`). A latched
  E-Stop comes back latched until Release E-Stop. A file it cannot read
  starts it with the E-Stop latched. An operator's control comes back only if
  the last command is younger than idle power-down's window; a mission's or a
  walk's never does;
- restarts a dead Nav2 relay or `/joy` child, 1–60 s apart, stopping the
  walk or drive that needed it first;
- runs under a new unit: `Type=notify`, `WatchdogSec=30`. It tells systemd it
  is ready once it is connected to the broker. A bridge whose event loop
  stops for 30 s is killed and started again;
- starts with the robot unreachable and reconnects to it, and to the broker,
  without a restart. `systemctl status` says `robot link up (quad)` or
  `robot link DOWN (reason)`; while it is down every command is refused at
  once. An E-Stop sent while the link is down is not re-sent when it comes
  back: the latch stays set, so press E-Stop again if the robot needs it.

**The order matters.** The old unit runs the new code fine. The new unit
cannot run the old code: it never hears "ready" and stops the bridge after
90 s (§8).

1. Deploy: `roverhub-edge/scripts/update_edge.sh` (guide 07 §2.4). It does
   not restart the bridge. Then rebuild `nav_ws` once (§7.1, step 2).
2. Install the unit, from the dev machine:

   ```bash
   roverhub-edge/scripts/install_service.sh
   ```

   The Jetson's sudo needs a password, so it stages the unit in `/tmp`, exits
   2 and prints the commands. Run them on the device, but **restart** rather
   than `enable --now`, which leaves an already-running bridge on the old
   unit:

   ```bash
   ssh rover@10.0.12.116
   sudo install -m 644 /tmp/roverhub-bridge.service /etc/systemd/system/roverhub-bridge.service
   sudo systemctl daemon-reload && sudo systemctl restart roverhub-bridge
   ```

   ⚠️ A standing robot lies down, as in §5.
3. Check it. `systemctl is-active roverhub-bridge` reads `activating` until
   the bridge is connected to the broker, then `active`. The robot link is in
   the status line, not in `active`:

   ```bash
   systemctl status roverhub-bridge --no-pager
   journalctl -u roverhub-bridge -n 40 --no-pager
   ```

Install the nav unit the same way, after the same deploy: §4.1.

## 6. Place the robot

On LiveOps, **Set position**: press where the robot stands on the floorplan,
drag the way it faces, release. That sends `RESET_POSITION`; the bridge turns it
into AMCL's `/initialpose`. The robot's marker then reads its position from
AMCL (provider `slam`).

### 6.1 The lidar checks the placement (2026-11-11)

A drag by eye on a blank floorplan can be well off: one left AMCL 1.8 m and
75° from the truth, and AMCL went on saying it was localised. So your pose is
now a hint. The relay matches the lidar against the localisation map (`/map`)
within 3 m of it, at every heading, and places the robot where the scan fits,
if it fits clearly. Since 2026-11-11 (edge `3b7b707`, not yet run on the
robot) it combines every `/scan` from the last 2 s taken while the robot stood
still, one point per 5 cm, at most 1500 points; if the robot has only just
stopped it uses the newest scan alone. One scan was not enough: at one office
spot a single scan matched at 85 % once and at 57 % seventeen minutes later.
The console shows one of three outcomes:

| Outcome | What happened |
|---|---|
| **confirmed** | The scan agrees: its match is within 0.25 m and 10° of where you put the robot. It is placed at the match. |
| **corrected** | The scan clearly puts the robot somewhere else. It is placed there; check the marker. |
| **unconfirmed** | Placed exactly where you said. The reason: `no_scan` (no `/scan` in the last second), `no_map`, `poor_fit` (under half the scan lands on the map anywhere nearby), `ambiguous` (two places fit about equally — a corridor, a symmetric room) or `unavailable` (the relay did not answer, or TF has no `base_link → livox_level` transform to place a match by, §4.2 — the relay's log then says `no_lidar_tf`). Look at the marker before walking. |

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

### 6.3 After a restart, the robot places itself (2026-11-16)

AMCL starts with no position, so after a bridge or nav restart, or a Jetson
reboot, someone used to have to Set position. Now the bridge does it itself
(`robot_bridge/pose_memory.py`, edge working tree, **not yet run on the
robot**):

* **Saving.** While AMCL's position is good (fresh, under 0.5 m of
  uncertainty) and the lidar's latest word on it is not against it, the bridge
  writes it to `~/.local/state/roverhub/last-pose.json` (beside
  `bridge-state.json`; `BRIDGE_STATE_DIR` moves both): when it has moved
  10 cm or turned 5°, at most every 5 s, every 10 min while it stands still,
  and once more when the bridge stops cleanly. Each write is atomic, so a
  power cut leaves the old file or the new one. A placement or restore the
  lidar could not confirm, or a check that found the robot lost, stops saving
  until the lidar agrees again.
* **Restoring.** When nav is up, AMCL has had no position for 5 s and the
  lidar has been sending scans for 3 s, the saved position goes back in
  **through Set position's own path**: the scan is matched from it, and the
  robot is placed where the scan fits; if nothing fits clearly, it is placed
  at the saved position with the same modest confidence as a hand placement.
  Only when the file was written for this robot, on the same map id **and the
  same map files** (the map hash, §3.1), less than `NAV_RESTORE_POSE_MAX_AGE_H`
  hours ago (72), and nobody has set the position meanwhile.
* **What is not restored.** No lidar scan: nothing is placed, the log says
  why, and the bridge waits for one. No `/map` yet, or no `base_link →
  livox_level` transform (§4.2): nothing is placed, tried again every 10 s.
  Different map files, an old file, an unreadable file (a warning) or no file:
  Set position by hand, as before. A clock that has not synced yet after a
  reboot (the saved time looks like the future) is waited out.
* **It is never trusted blindly.** A restore the lidar could not confirm is
  logged as a WARNING, and the check before every walk (§6.2) matches the scan
  against it: if nothing fits, the walk is refused `REJECTED_NOT_LOCALISED`.
* **A map edit keeps it (2026-12-10, edge branch `feat/auto-place`).** Send to
  robot or Use this map of the map the robot already runs, after a Clean 3D,
  a grid or planning edit or a zone change, no longer clears the saved
  position when the localisation grid's **frame** is unchanged (the same
  width, height, resolution and origin; only its pixels changed). The
  position is kept, re-keyed to the new map hash (`kept_from_map_hash` in the
  file) and, when the localisation grid's pixels changed, marked `confirm`:
  the next restore goes through the lidar match like any other, and an
  unconfirmed one asks the 3-D finder (§6.4). Another map, a frame that moved
  or changed size (a trim, a re-survey), and a survey still clear it. Before
  this, a Clean 3D at 14:52 on rover-jetson cleared it, the Jetson rebooted at
  15:41 and nothing could place the robot.

The outcome is in the bridge's log (Systems › Logs, or `journalctl -u
roverhub-bridge`), in Set position's words:

```
restored the robot's position from 2026-11-16 09:12:03 UTC: confirmed by the lidar at (1.43, -0.79) facing -52.5 deg (fit 0.85)
restored the robot's position from ...: corrected by the lidar, 0.42 m and 3.1 deg from the saved one, to ...
restored the robot's position from ...: NOT confirmed by the lidar (poor_fit, fit 0.21) -- placed at the saved position ...
not restoring the robot's saved position yet: no lidar scan (never heard) -- waiting for one; ...
not restoring the robot's saved position: the map files changed since it was saved (...) -- set its position by hand
```

The console shows no Set-position card for it (nothing new on the wire): the
robot's marker simply appears. `NAV_RESTORE_POSE=false` in `robot_bridge/.env`
turns restoring off; saving carries on, harmlessly.

**Test it on the robot** (lidar plugged in, robot tethered, remote off):

1. Set position (§6) and check the marker; wait 10 s. On the Jetson,
   `cat ~/.local/state/roverhub/last-pose.json` shows the position and
   `saved_at_text`.
2. With the robot where it is, `sudo systemctl restart roverhub-nav
   roverhub-bridge` (or reboot the Jetson). Nobody touches Set position.
   Within ~30 s of the stack coming up the log says `restored the robot's
   position from …: confirmed by the lidar`, and the marker and the lidar dots
   on the console sit on the walls.
3. Tap a short walk: it goes (the check before it passes).
4. Stop the bridge and nav, carry the robot more than 3 m (the match searches
   3 m round the saved position) to a spot that does not look like the old one,
   start them again. Expect `NOT confirmed by the lidar`; tap a walk: refused
   `REJECTED_NOT_LOCALISED`. Then Set position by hand and walk normally. (A
   move of 2 m usually ends `corrected by the lidar … 2.0 m`, which is right
   too: the scan found it.)
5. Unplug the lidar's power, restart nav and the bridge: the log says `no lidar
   scan`, nothing is placed. Plug it back: the position is restored.

<!-- First-walk results go in §7 once they are measured. -->

### 6.4 2D tracks, 3D finds (2026-12-10)

AMCL keeps tracking the robot exactly as before. What it cannot do is *find*
it: Set position's scan match and the restore (§6.3) only search near a guess,
on a slice of the scan, and fail when the robot was carried, after a survey or
Use this map, or where the slice sees little fixed structure (the booth). Now,
when the map has a **localisation cloud** on the device, a 3-D finder runs
beside AMCL (`nav_stack/cloud_finder_node.py`, edge branch
`feat/cloud-finder`, **not yet run on the robot**). It searches the survey's
cloud with the cloud localiser's own search, once per request; an answer it
accepts seeds AMCL as an `/initialpose`, and AMCL tracks from there. A refusal
is never applied.

**When it is asked** (`robot_bridge/cloud_find.py`):

| Case | Search |
|---|---|
| After start, the restore was not confirmed | 3 m round the saved position, then the whole map |
| After start, no usable saved position (none, other map, too old, cleared by a survey, a moved map frame or Use this map of another map) | the whole map |
| Set position whose scan match is *unconfirmed* | 3 m round the operator's drag only, inside the 15 s ack deadline. A *confirmed* or *corrected* match is never searched again |
| The pre-walk check or the idle check finds the robot lost | 3 m round AMCL's pose, then the whole map |

A local answer from "near then whole map" stands only if the whole map agrees.
Never while a walk runs or a survey holds the lidar, never under
`NAV_LOCALISER=cloud` (that localiser finds the robot itself), and the
automatic ones at most once per 30 s, doubling after each refusal up to
10 min. A Set position meanwhile cancels a pending one.

**Which cloud.** `nav_service.sh`, under AMCL: `NAV_CLOUD_PCD` if set and
recorded (its `.json`) as the map chosen from the console; otherwise the
map's own cloud beside its files, `~/maps/<map_id>/floor<i>_localisation_cloud.pcd`
(below), when its `.json` names that map and floor; otherwise the newest
`~/surveys/*/pipeline/localisation_cloud.pcd` recorded as that map and floor.
None: no finder, and everything is exactly as before. A cloud of another map
is warned about and not used; it never stops the stack. The dry run says
which:

```bash
~/roverhub/roverhub-edge/scripts/nav_service.sh --dry-run | grep -i "finder"
```

**Maps made from a scan bring their own cloud (2026-12-10, edge and backend
branches `feat/auto-place`).** A scan map has no survey on the device, so
until now it had no finder. The backend now keeps a localisation cloud for
every floor built from a scan (`maps/localisation_cloud.py`: the cleaned scan
points in the map frame, one per 5 cm voxel, from 0.5 m below to 4.2 m above the floor;
PICT 2F: 500k points, 6 MB), rebuilds it on every Clean 3D save, and makes it
on first request for a scan map saved before this. The bridge fetches it
with the map (`robot_bridge/map_sync.py` THE LOCALISATION CLOUD): Use this map
fetches it before the nav restart, so the finder starts on it; Send to robot
fetches it after its ack, and a running finder loads it at its next request
(one that was not running starts at the next nav start). It is written as
`floor<i>_localisation_cloud.pcd` + `.json` beside the map's other files,
checked against the record's sha256, map and floor; the finder's old `.npz`
cache beside it is removed. A backend without it, a robot survey's map or a
failed download change nothing (logged). It is not part of the map hash and
never makes the console ask for Set position.

**Cost.** Idle, the finder holds no map and subscribes to nothing. A request
loads the prepared map from the cloud localiser's `.npz` cache (built once, at
start-up, after 30 s and at the lowest CPU priority, if missing), listens to
the lidar for a second, searches, and drops the map 2 min after the last
request. Measured on the booth's cloud (526k points, a 145 × 146 m hall) on
the development PC: map in memory ~160 MB (process ~195 MB, ~220 MB
searching), loaded in 0.1 s; whole map ~1.9 s, 3 m round a hint ~0.4 s.
Building the cache peaks at ~1.1 GB for ~5 s. On the Jetson expect 4-6×
the times (a whole-map search at the booth took 11-14 s there).

**The log** (Systems › Logs, `journalctl -u roverhub-bridge`):

```
found the robot with the 3-D map at (12.40, -3.10) facing 88.0 deg (fit 0.71, rival ratio 0.42, near then whole_map, 6.2 s, whole map agrees) -- the restored position from ... was not confirmed
the 3-D map could not find the robot: more than one place on the map fits the scan about as well (...) -- ...; it stays unplaced. Set its position by hand
the 3-D map found the robot at (...) but it was not applied: the robot was placed meanwhile (...)
```

A Set position the finder confirmed reports *confirmed* or *corrected* on the
console as usual, and counts as placed. `NAV_CLOUD_FIND=false` in
`robot_bridge/.env` turns the bridge's side off; the finder node then just
idles.

**Try it on rover-jetson** (lidar on, robot tethered, remote off), once the
branch is deployed and `colcon build --packages-select nav_stack` has run:

1. `nav_service.sh --dry-run` shows `finder_pcd:=…` (point `NAV_CLOUD_PCD` at
   the map's `localisation_cloud.pcd`, or Use this map on a map whose survey
   is on the device). Restart `roverhub-nav`; `ros2 node list` shows
   `/cloud_finder`; the bridge log says `nav 3-D finder: up (beside AMCL)`.
2. Delete `~/.local/state/roverhub/last-pose.json`, restart the bridge: within
   ~1 min, `found the robot with the 3-D map …` and the marker appears.
3. Carry the robot > 3 m with the stack stopped, start it: the restore is
   `NOT confirmed`, then the 3-D map finds it.
4. Set position about 1-2 m off where it stands, where the 2-D match fails:
   the ack says *corrected*.
5. Watch `free -m` and `top -p $(pgrep -f cloud_finder_node)` during a find.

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
- `/obstacle_cloud` at 5 Hz or more, and PASS for `low_obstacle_layer` and
  `/obstacle_cloud reader` on both `local_costmap` and `global_costmap`
  (§7.1). `WARN obstacle cloud off` means the stack was started with
  `--no-obstacle-cloud`: the planner will not route round anything new.
- `/footprint_approach` and `/slow_zone` listed (`/touch_zone` is gone since 2026-11-23), and `/local_costmap/published_footprint`
  read by `collision_monitor` (without it the approach acts on nothing).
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

### 7.1 The obstacle cloud (on by default with Nav2)

*Written from the code on 2026-11-11 (edge `1cc7227`, `051e609`), not yet run
on the device.* Design and numbers: `nav_stack/README.md`, "The obstacle
cloud".

The planning grid knows only the day of the survey. A box put down since then
is not on it. The obstacle cloud is how the robot sees it:

- `cloud_to_scan` fits the floor in **every** cloud, cuts **0.05–0.9 m above
  that floor**, keeps one point per 5 cm voxel, at most 3000, and publishes
  the result on `/obstacle_cloud`, stamped like `/scan`.
- A voxel layer, `low_obstacle_layer`, marks from it in **both** costmaps:
  - **global** — the planner. It replans at 1 Hz while the robot walks, so the
    path bends round a new box and the robot follows the new path. The global
    costmap also takes the robot's two near-field scans
    (`scan_obstacle_layer`), and now updates at 2 Hz;
  - **local** — the controller stops for it.
- With it on, the planning grid is served with every **unknown cell turned
  occupied**, so a clearing ray can never make unseen space plannable. A
  `--free boundary` grid has no unknown cells anyway. On a `--free walked`
  grid this costs about 0.2 m at each edge of the free area (§8).

It is **on by default with `--nav2`**, under `nav_up.sh` and under the service
(`NAV_OBSTACLE_CLOUD=` left empty in `nav.env`). To turn it off, add
`--no-obstacle-cloud` to `nav_up.sh`, or set `NAV_OBSTACLE_CLOUD=false` and
restart the service. Off, the planner sees only the grid: a box in an aisle
stops the robot, and the goal fails. `nav_check.sh` warns while it is off.

The first walk to a tapped point (2026-11-11) ran before this change, with the
cloud off. A walk with it on is a change of its own.

**The lidar height.** The survey put the lidar **0.445 m** above the floor
while walking (0.59 m at the start), not the 0.75 m first assumed. At 0.45 m
the old settings would have marked the floor itself as an obstacle. The
configuration now uses the survey's figure: `base_link_height: 0.20` in
`nav_stack/config/obstacle_cloud.yaml`, plus `lidar_z` 0.25 (the launch's
placeholder), makes 0.45 m. It still needs a tape measure (step 1 below).
Because the floor is fitted per cloud, a wrong height costs little. It still
decides three things: the floor used when none can be fitted (a cramped
space), where the fit looks for the floor (0.25 m either side), and the range
limit.

**The range is 1.7 m.** At 0.45 m and the walking tilt, the lowest beam
reaches the floor at 1.96 m. Stopping at 1.7 m means a cloud with no fitted
floor still sees no floor, unless the body pitches about 1.5° more than the
mount.

**The robot's own body is cut out as a box, not a circle** (2026-11-16, edge
working tree, **not yet run on the robot**). Every point inside the footprint
(0.76 × 0.372 m, from `nav2_quad.yaml`) grown by 0.05 m on each side is
dropped, at any height. The box is taken from the local costmap's footprint at
launch, and moved into the lidar's frame by `lidar_x` / `lidar_y` (§4.2), so
it follows the mount when the backpack moves. Before, a 0.45 m circle round
the lidar stood in for the body; with the lidar 0.234 m ahead of the body
centre that circle missed the tail (0.65 m behind the lidar) and hid 0.3 m of
floor ahead of the nose. A 0.15 m circle stays, for the lidar's housing. To
change the body, change the footprint; to change the margin, `body_padding`
in `nav_stack/config/obstacle_cloud.yaml`. `cloud_to_scan` logs the box it
uses at start (`body cropped: …`).

**What it sees**, with the lidar 0.45 m up:

| direction | lowest thing seen at 1 / 1.5 / 1.7 m | floor first seen |
|---|---|---|
| ahead | 0.23 / 0.12 / 0.08 m | ~2.1 m |
| sideways | 0.33 / 0.27 / 0.24 m | ~3.7 m |
| behind | 0.42 / 0.41 / 0.40 m | ~15 m |

- **Ahead:** a 0.3 m box is seen from 1.7 m and then held as the robot closes
  in. A chair seat is seen from about 1 m. Desks and tables at any distance.
- **It never sees:**
  - anything beyond 1.7 m;
  - anything lower than about 0.1 m within that range;
  - low things beside or behind the robot;
  - drops of any kind. Stairwells and edges still need no-go zones (§3.1).
- **A mark stays until a ray passes through it.** Locally, until it leaves
  the 6 m window. Globally, until a ray passes through it or the global
  costmap is cleared. So a box that was moved while out of view can keep
  bending plans. When it blocks the only way through, planning fails and Nav2
  clears the global costmap by itself.

**Before trusting it**, in this order:

1. Tape-measure, robot standing: floor to the lidar's optical centre (L), and
   if you can, floor to the body centre. If L is not 0.45 m, change it **in
   the repo**, not on the device:
   - set `base_link_height` in `nav_stack/config/obstacle_cloud.yaml` to the
     body-centre height, or L − 0.25 if you could not measure it. Change only
     that: every costmap height is worked out from it at launch;
   - if `base_link_height` + 0.25 is not L, pass the difference as `lidar_z`:
     `nav_up.sh --lidar-z <L − base_link_height>`, or `NAV_LIDAR_Z=` in
     `nav.env`;
   - set `LIDAR_HEIGHT_STANDING` in `nav_stack/tests/test_obstacle_cloud.py`
     to L, and run that test. If L is under 0.445, the test says how far to
     lower `obstacle_range_max`;
   - commit, push, and deploy (§5.1).
2. Rebuild once, because the package has two new modules:
   `cd ~/roverhub/nav_ws && colcon build --symlink-install --packages-select nav_stack`.
3. Baseline with it off and perception running: start with
   `--no-obstacle-cloud`, then `scripts/nav_check.sh` and
   `scripts/measure_nav_load.sh 60`. Note the `/scan` rate and the CPU of
   `cloud_to_scan`, `controller_serv` and `planner_server`.
4. Restart without the flag (`--dry-run` prints the launch line first). In
   `~/nav_logs/nav.log`:
   - `obstacle cloud ON` appears twice, once from the launch and once from
     `cloud_to_scan`;
   - the band reads 0.05–0.9 m above the floor;
   - "floor visible from" is at least 1.95 m (0.25 m beyond 1.7 m);
   - "floor fitted per cloud: ON";
   - `body cropped: x -0.38..0.38, y -0.186..0.186 in base_link + 0.05 m`,
     and the lidar at the `lidar_x`, `lidar_y` you expect (§4.2);
   - `planning grid served with unknown as occupied (N of M cells)`;
   - no `NOT published` error, no "reaches the floor" warning, and no plugin
     or parameter error from `global_costmap`.
5. Run `scripts/nav_check.sh`:
   - `/obstacle_cloud` at 5 Hz or more, stamp age under 0.2 s;
   - `low_obstacle_layer` and `/obstacle_cloud reader` PASS for both
     `local_costmap` and `global_costmap`. The global PASS line lists the
     plugins: `scan_obstacle_layer` must be among them;
   - `/scan` still at 5 Hz or more.

   By hand, `ros2 param get /global_costmap/global_costmap low_obstacle_layer.origin_z`
   must read −`base_link_height`.
6. Run `scripts/measure_nav_load.sh 60` again and compare it with step 3.
   `ros2 topic hz /global_costmap/costmap_updates` should be close to 2 Hz.
   Stop if `/scan` falls under 5 Hz or a core is saturated. Grep `nav.log`
   for `point cap`: frequent hits mean the cap is thinning the cloud.
7. Write down the `/livox/lidar stamp age` line from `nav_check.sh`. It does
   not affect this design.
8. Robot standing still in an open corridor. In RViz, the local costmap
   (`/local_costmap/costmap`) **and** the global one
   (`/global_costmap/costmap`) must show nothing new around the robot or
   ahead on open floor. Marks there are floor or body returns (§8). In the
   global costmap the edges of the free area should be inflated like walls.
   **Check the body crop directly**, robot standing, nobody within 0.5 m of
   it. Points in `/obstacle_cloud` are in `livox_level`, so add the mount
   before comparing with the footprint:

   ```bash
   source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   python3 - <<'EOF'
   import rclpy, numpy as np
   from rclpy.qos import qos_profile_sensor_data
   from sensor_msgs.msg import PointCloud2
   LX, LY, PAD = 0.234, 0.015, 0.05          # lidar_x, lidar_y, body_padding
   rclpy.init(); n = rclpy.create_node("body_crop_check"); worst = []
   def cb(m):
       p = np.frombuffer(bytes(m.data), "<f4").reshape(-1, 3)
       x, y = p[:, 0] + LX, p[:, 1] + LY      # into base_link
       inside = (abs(x) <= 0.38 + PAD) & (abs(y) <= 0.186 + PAD)
       worst.append(int(inside.sum()))
   n.create_subscription(PointCloud2, "/obstacle_cloud", cb, qos_profile_sensor_data)
   end = n.get_clock().now().nanoseconds + 10e9
   while n.get_clock().now().nanoseconds < end: rclpy.spin_once(n, timeout_sec=0.5)
   print(f"{len(worst)} clouds, points inside the padded footprint: max {max(worst or [0])}")
   EOF
   ```

   It must print `max 0`. Anything else is the crop not running (an old
   stack: check the `body cropped` line), a wrong `lidar_x` / `lidar_y`, or
   something of the robot's (a leg, a cable, the backpack) sticking out past
   the padding — then say which side, and widen `body_padding` only if it
   is the robot. Use the `lidar_x` / `lidar_y` the stack runs with
   (`nav_check.sh` prints them), not these defaults, after a remount.
   Then put something about 0.6 m tall (a bin, a chair, a person's legs;
   the lidar cannot see lower than ~0.4 m that close) 0.25 m ahead of the
   nose, then 0.15 m off a flank: each must now appear in the local costmap.
   The old 0.45 m circle hid both.
   **Then walk it by hand** with the remote, Nav2 not driving, for a minute
   through open floor and down an aisle. Read the line `cloud_to_scan` logs
   every 30 s, `obstacle cloud: floor fitted in N of M clouds, …`:
   - N/M close to 1 in open space;
   - "last floor … m below the lidar" within about 2 cm of your tape;
   - the slope is the body's pitch beyond the mount. Near 0.2 the fit is
     refused.

   Repeat lying and standing. Turn the remote off again afterwards.
9. Robot still: a box about 0.3 m tall 1.5 m ahead, and a chair 1.2 m ahead.
   Both must be marked in both costmaps. Remove the box: it stays marked,
   which is expected. This must drop it from the global costmap:
   `ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap`.
10. Turn the robot in place by hand near the box and watch for a smeared
    trail of marks. A cloud stamped on receipt smears while turning, and the
    voxel layers keep the smear; the global one until it is cleared.
11. `nav_check.sh`'s `/scan height limit` line reads PASS (§8).
12. The planner: §7.2.
13. Only then use it for other walks, and write the results here.

### 7.2 Walk round an obstacle

*Written from the code on 2026-11-11, not yet run on the device.* This is the
test the obstacle cloud is for. Do §7.1 steps 1–11 first.

Preconditions: handheld remote off, tether on, E-Stop in hand. Both stacks
running (§4 with `--nav2`, §5), `nav_check.sh` clean, the robot placed (§6)
and the outcome `confirmed` or `corrected`. In RViz show `/plan`,
`/global_costmap/costmap` and `/local_costmap/costmap`.

**1. A box with a way round it.**

1. Pick a straight aisle in the free area of the planning grid, wide enough
   for the robot (0.35 m) to pass beside a box with room to spare.
2. Put a box about 0.3 m tall in the middle of it.
3. Stand the robot 3 m or more before the box, facing it.
4. Tap a goal about 2 m beyond the box, in the same aisle.

Expected: once the box is marked (from about 1.7 m), `/plan` bends round it
within about 2 s, and the robot follows the new path without stopping. A low
box that only the cloud sees leaves about one replan before the controller
would stop, so it may stop instead. Then Nav2 clears the local costmap and
tries again; that is not an immediate abort.

Write down: the time from the box being marked to the bent plan, whether the
robot stopped, and how far it passed from the box.

**2. A box with no way past.**

1. Block the aisle (a second box, or the box moved to a narrow spot).
2. Tap the same goal.

Expected: the plan fails, Nav2 clears the global costmap and tries again.
After its recovery rounds the goal aborts.

⚠️ After that clear the planner may route **through** the box again until it
is marked again, and the cloud cannot see a low box once the robot is close.
Then only the front scan, the controller and the collision monitor stand
between the robot and the box. Watch for exactly that and stand by to take
control. If the robot stops facing the box and will not turn, take control
and turn it away (§8).

Afterwards, remove the boxes and clear the global costmap (§7.1, step 9).

### 7.3 The planned route on the console (2026-11-17)

*Written from the code on 2026-11-17, not yet run on the device.* On
2026-11-17 a 5.7 m walk turned on the spot for a minute — Nav2 replanned 49
times and failed 12 — and the console showed only a dashed straight line to
the goal, so nothing said why. The console now draws the route Nav2 is
planning, from `roverhub/{site}/{robot}/nav/path` (schema 0.0.24):

- The relay child reads Nav2's global plan, `/plan` (from `planner_server`,
  about once a second while a goal walks, in the `map` frame), thins it to
  3 cm, and the bridge publishes it at most twice a second, stamped with the
  goal's id — a tapped goal's or a route-mission leg's. When the goal ends
  the bridge sends one empty frame, and the console drops the line.
- When the planner's newest attempt fails (`planner_server` aborts it on
  `/compute_path_to_pose/_action/status`) the frame says `planning_failed`,
  and the line shown is the last plan that succeeded, or none. Nav2 keeps
  following that plan meanwhile.
- **Display only.** Nothing on the bridge or in the relay reads it; it never
  starts, stops or changes a walk.

Check it on the device while a goal walks (the stack and the robot running,
§4 and §5):

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml; timeout 10 ros2 topic echo /plan --once | head -20'
```

`header.frame_id` should be `map`. Nothing within 10 s while a goal walks
means the planner is not publishing (check `planner_server` is `active`,
§7), and the console has no route to draw either. A plan in another frame is
moved into the map with TF, or dropped with `nav relay: nav path dropped: …`
in the bridge's journal. A bridge whose `shared/` predates 0.0.24 runs as
before and logs once that it will not send the route.

### 7.4 When a walk gets stuck (2026-11-18, schema 0.0.27)

*Written from the code on 2026-11-18, not yet run on the device.* On
2026-11-17 a 5.7 m walk turned on the spot for a minute and the operator had
no way to steer it. Now the bridge holds a walk that is really stuck, works
out other ways to the goal, and draws them on the console's map.

**What counts as stuck** (`nav_stuck.py`), only while a goal is accepted and
walking:

| Reason | Rule | Setting |
|---|---|---|
| `no_route` | No successful plan for 10 s in a row (every `nav/path` line says `planning_failed`). One failed replan does not count. | `NAV_STUCK_NO_ROUTE_S` (0 = off) |
| `no_progress` | Less than 0.3 m closer to the goal in 30 s, measured as what is left of Nav2's latest plan from the robot's position, once a second (not the plan's own length: the tree plans once per goal, and the relay's keepalives repeat that length — until 2026-11-26 that read a 5 m walk as stuck). Not judged within 0.5 m of the goal. | `NAV_STUCK_MIN_PROGRESS_M`, `NAV_STUCK_PROGRESS_WINDOW_S` (0 = off) |
| `nav2_aborted` | Nav2 gave up on the goal. Before 0.0.27 this ended the walk. | — |

E-Stop, a lost position, a low battery, someone taking control, the remote, a
stale scan and the zones are **not** stuck. They stop the walk as before.

**What happens:**

1. The robot stops and stands where it is. The Nav2 goal is cancelled and the
   bridge still holds control as `nav:<goal>`.
2. The relay child works out the other ways (`route_options.py`, about 1.5 s
   at most). It uses the planning grid as Nav2 serves it on `/planning_map`,
   with unknown counted as occupied. The robot's centre is kept 0.21 m from
   walls (the padded half-width, §8). A disc of 0.6 m round the stuck spot is
   blocked. The stuck spot is 0.7 m ahead of the robot on the route that
   failed.
   - A and B: up to two routes. B must pass something on the other side
     from A, share less than half its length with A, and be under 2.5 times
     as long.
   - Nearest: only when there is no route. It is the reachable point nearest
     the goal, if that is within 3 m of the goal.
   - Back: the way to where this walk started.

   An option that crosses a no-go zone, a stairs zone or the boundary is
   dropped. The check uses the zone gate's own margin.
3. `/state`'s `nav_goal` goes `stuck`, carrying all of this. What happens next
   depends on the robot's setting, `nav_stuck_policy`. It is stored in
   `bridge-state.json` and set from the console with `SET_NAV_STUCK_POLICY`:
   - **ask** (default): wait for the console's `NAV_RESOLVE`, then stop after
     `NAV_STUCK_DECIDE_S` (60 s) as `aborted / stuck_timeout`.
   - **auto**: take the shortest route, else the nearest point. This happens
     once per walk. If the walk gets stuck again, or there is nothing to take,
     it stops with the stuck reason. Mission legs always use auto.
   - **stop**: stop with the stuck reason.

   The final status keeps the options.

**Answering it.** `NAV_RESOLVE {goal_id, choice, option_id}` goes through every
gate that `NAV_GOTO` goes through. It is refused if the goal is not stuck or the
option was not offered. A refusal leaves the walk stuck.
- `route` walks the chosen points with Nav2's **FollowPath** (`follow_path` on
  `controller_server`). It does not use NavigateThroughPoses, because that
  replans between poses with the same planner that just failed. FollowPath
  follows the line drawn, with RPP's collision check, the progress checker and
  the collision monitor as usual. It does not replan around something new: if
  the route is blocked too, it is stuck again.
  - A or B ends `succeeded`.
  - Nearest ends `aborted / reached_nearest`.
  - Back ends `canceled / returned_to_start`.
- `retry` clears both costmaps (`clear_entirely_*_costmap`) and sends the
  original goal again.
- `cancel` ends the walk as `canceled`. The robot stays standing.

Check on the device (the stack running, §4):

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml; ros2 action list | grep -E "follow_path|navigate_to_pose"; ros2 service list | grep clear_entirely; ros2 topic info /planning_map'
```

You should see `/follow_path`, `/navigate_to_pose`, both `clear_entirely_*`
services, and one publisher on `/planning_map`. The bridge journal logs each
stuck walk as follows:

- `is stuck (<reason>)`
- `held stuck (...): A 10.4 m, B 17.0 m, back 4.8 m`
- the relay's `route options N in M ms` line

**Test on the robot, with someone watching:** put a box in a doorway that has
another way round, tap a goal through the doorway, and choose A.

### 7.5 Walking naturally: keep the route, forget old marks, measure it (2026-11-19)

*Written from the code and from rover-jetson's logs on 2026-11-19; the new
behaviour has not been run on the robot yet.*

**What was wrong.** On 2026-11-19 tap-to-walk looked unnatural: whole new
routes round small things, turning on the spot, zig-zags. That day's six walks
in `~/nav_logs/nav.log` showed:

- up to 14 controller aborts ("RegulatedPurePursuitController detected
  collision ahead") per walk;
- up to 38 new paths in one walk;
- 9 spin recoveries, all failed ("Collision Ahead - Exiting Spin").

Standing still, **55 % of the floor within 2 m of the robot that the survey
calls free was marked solid** in the planner's costmap (68 % within 1 m).
Nav2's voxel layer erases a mark only when a lidar ray passes through it, and
the obstacle cloud never carries the floor, so over open floor nothing ever
erased anything. Clearing the costmaps made a stuck goal walkable at once.
The diagnosis and the options are in the "Natural Walking Plan" page (shared
on 2026-11-19).

**What changed:**

| Change | Where | What it fixes |
|---|---|---|
| Obstacle-cloud marks **expire**: 5 s in the local costmap, 10 s in the global one, unless the lidar sees them again | `nav.launch.py` `obstacle_memory` (auto / decay / voxel); `obstacle_overlay.py` renders the layers as the spatio-temporal voxel layer | ghost obstacles |
| The route is **planned once per goal** and planned again only when following it fails (RPP stops for something on the path), instead of every second | `behavior_trees/navigate_to_pose_no_backup.xml` | route swaps, stop-and-turn on every new path |
| Every new path is **smoothed** | the same tree, `SmoothPath`; `smoother_server` in `nav2_quad.yaml` | stair-step paths |
| **No spin recovery**. Recovery is now: stand, wait 5 s (one mark lifetime), plan again from where it stands; after six rounds the bridge's stuck handling (§7.4) takes over. The costmaps are cleared only when a plan fails | the trees, and `behavior_server` loads only `wait` | 9 of 9 failed spins |
| A **ghost check** line in `nav_check.sh` | `nav_stack/nav_stack/ghost_check.py` | finds the ghosts before a walk |
| A **walk score** line in the bridge's journal after every goal, and a per-walk **report** from `nav.log` | `robot_bridge/walk_score.py`; `nav_stack/nav_stack/walk_report.py` | measures each change |

**1. Install the spatio-temporal voxel layer, once.** It is what makes marks
expire. You run this; it needs sudo:

```bash
ssh -t rover@10.0.12.116 'sudo apt install ros-humble-spatio-temporal-voxel-layer'
```

Without it the launch falls back to the old voxel layer: `nav.log` then says
`WARNING: obstacle marks NEVER EXPIRE` and `nav_check.sh` shows
`WARN obstacle memory`. `obstacle_memory:=decay` makes the launch refuse to
start without the package; `obstacle_memory:=voxel` brings back the old
behaviour on purpose.

**2. Deploy and restart** with `scripts/update_edge.sh` (§5.1), then rebuild
the workspace once and restart the nav stack and the bridge:

```bash
ssh rover@10.0.12.116 'cd ~/roverhub/nav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select nav_stack'
```

In `nav.log` look for `obstacle memory DECAY -- marks expire (local 5 s,
global 10 s)`, and no plugin or parameter error from `local_costmap`,
`global_costmap`, `smoother_server` or `bt_navigator`. A tree that fails to
load stops `bt_navigator` from activating, and no goal is accepted.

**3. Check before standing the robot up.** `scripts/nav_check.sh` now prints:

- `PASS obstacle memory  decay: obstacle-cloud marks expire after 5.0 s locally`
- `PASS ghost obstacles  survey-free cells marked solid: 1 m 0 %, 2 m 1 %, 3 m 2 %, map 0.4 %`

The ghost line reads PASS under 5 % within 2 m, WARN up to 20 %, and FAIL
above that. A person or a chair beside the robot adds a few per cent. To see
where the marks are:

```bash
ssh rover@10.0.12.116 'source /opt/ros/humble/setup.bash; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/.config/roverhub/cyclonedds.xml; python3 ~/roverhub/roverhub-edge/nav_stack/nav_stack/ghost_check.py --picture'
```

In the picture, `#` is survey-free floor marked solid, `X` is not free on the
survey, and `R` is the robot. Baseline on 2026-11-19, before the change:
`FAIL ... 1 m 68 %, 2 m 55 %, 3 m 31 %, map 6.3 %`.

**4. Measure each walk.** After every goal the bridge logs one line:

```
walk score, last nav goal: 38 s; walked 5.9 m, first plan 5.1 m (x1.16), straight 4.6 m (x1.28); heading change 41 deg/m walking; turning in place 12.0 s (32 %); plans 19, route changes over 0.5 m 3
```

```bash
ssh rover@10.0.12.116 'journalctl -u roverhub-bridge --since today --no-pager | grep "walk score"'
ssh rover@10.0.12.116 'python3 ~/roverhub/roverhub-edge/nav_stack/nav_stack/walk_report.py ~/nav_logs/nav.log --last 5'
```

The report prints one row per walk with controller aborts, plan failures,
new paths, costmap clears, spins and behaviour-tree overruns. The targets on
an open route:

| Number | Target | 2026-11-19, before |
|---|---|---|
| walked ÷ first plan | ≤ 1.15 | not measured |
| turning in place | < 10 % of the walk | walk 4: ~39 s turning, 8 s walking |
| route changes over 0.5 m | 0 unless something blocked the way | up to 38 new paths |
| controller aborts | 0 | up to 14 |
| spins | 0 (none are loaded) | 9, all failed |
| ghost check, 2 m | < 5 % | 55 % |

**5. Walk it, supervised** (handheld remote off, tether on, E-Stop in hand):
the same goals as on 2026-11-19, (4.17, −5.03) and (4.59, −6.00) from near
(1.4, −0.1), then §7.2's box in an aisle. Write each walk's score line and
report row here.

**First walks with it (2026-11-19, 14:47-14:50, MAXN_SUPER).** Ghosts gone
(`ghost obstacles` 3 % at 2 m, from 55 %), no spins. But the route still
changed about once a second (27 and 39 plans in 36 s and 49 s walks, 3 and 5
route changes over 0.5 m, 15 % and 41 % of the walk turning in place). The
first version of the tree replanned when `IsPathValid` failed, and this Humble
build's check counts the 0.21 m inscribed band as blocked, along the whole
remaining path; in the 0.6-0.8 m aisles the lidar's live marks of the desk
edges sit inside that band somewhere on a 5 m route nearly every second. Each
new path began with a hook behind the robot, and RPP turned to face it. The
tree was then changed to plan once per goal and again only after following
fails (table above). One walk also could not start: standing at the goal
facing the way it came, the robot could not turn round without sweeping a
desk (14 "collision ahead"), and the only other route was a 12.7 m loop.
That needs reversing or a controller that manoeuvres (the plan's step 3).

**What it does not fix yet.** RPP still cannot steer round anything: it
follows the path and stops. A box on the path is passed by a replan round it,
not by a local swerve (the plan's step 3, MPPI). Small turn corrections still
jump to the 0.18 rad/s floor of the `/joy` turn curve (step 4). Both need
their own change, and the turn curve needs robot time.

### 7.6 MPPI, and backing out of tight spots (2026-11-19)

*Written from the code and the 2026-11-19 walks; MPPI has not been run on the
robot yet, and reverse is off until measured.*

> **Since 2026-11-24 reverse is the tight-space controller's, not every
> walk's.** `NAV_REVERSE=true` now gives the backward step to a second
> controller, `FollowPathTight`, which the bridge selects in tight spots on
> `/controller_selector`; `FollowPath`, which every walk uses, keeps
> `vx_min` 0. With reverse in the one controller, the 19:34 Pictlab walk that
> day asked for 17 s of reverse with nothing tight in the way.
> `NAV_REVERSE=true` is now refused with `NAV_CONTROLLER=rpp`. The whole
> change is §7.7, "Only in tight spots".

**Why.** With one plan per goal (§7.5), the robot followed its route, but
Regulated Pure Pursuit (RPP) can only follow a path and stop: it never steers
round anything, and when the path points more than 34° away it stops and
turns on the spot. At about (4.46, −5.18) the robot walked nose-first into a
pocket. Turning round there would have swept its back corner within one 5 cm
costmap cell of a desk 0.46 m away, so RPP refused ("collision ahead") on
every try, and the goal never started.

**What changed:**

| Change | Where | Default |
|---|---|---|
| The controller is **MPPI**. It samples ~1000 short futures per cycle, keeps to the route, scores the whole body (not a circle) against obstacles, and can swing out in an arc or turn while walking | `config/controller_mppi.yaml`, loaded by `nav.launch.py` `controller:=mppi`; `NAV_CONTROLLER` in `nav.env` | mppi |
| RPP stays as the way back | `controller:=rpp` / `NAV_CONTROLLER=rpp`, then restart the nav stack | — |
| The **last metre is slowed by the bridge**: 0.5 → 0.2 m/s over the last 1 m to the goal, as RPP did itself, under either controller | `robot_bridge/nav_supervisor.py` (`approach_cap`) | on |
| **Reverse**, up to 0.12 m/s, so MPPI can back out of a spot it cannot turn in | `config/reverse.yaml`, `reverse:=true` / `NAV_REVERSE=true` | **off** |
| `nav_check.sh` says which controller runs and whether reverse is on | `scripts/nav_check.sh` | — |

MPPI runs at 20 Hz with 1000 samples over a 2 s look-ahead, about a quarter of
Nav2's default load; check it with `scripts/measure_nav_load.sh 60` (§7).

**Once, after the deploy:** the new config files must be installed into the
workspace, then restart the nav stack:

```bash
ssh rover@10.0.12.116 "cd ~/roverhub/nav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select nav_stack"
ssh -t rover@10.0.12.116 "sudo systemctl restart roverhub-nav.service"
```

`nav.log` then reads `controller MPPI` and `reverse OFF`, and `nav_check.sh`
shows `PASS controller  MPPI (...)` and `PASS reverse  off`. Restart the bridge
too, for the approach cap: `sudo systemctl restart roverhub-bridge`.

**Turning reverse on: the measurement first.** A backward stick has never
been measured on this robot, and behind it only the robot's back scan (74°,
3.5 m) sees anything low; the lidar, pitched 19.4° down, does not. Before
`NAV_REVERSE=true`, supervised, with 2 m clear behind the robot, tether on,
E-Stop in hand:

1. In LiveOps, take control and hold the backward drive key for 3 s at
   the slowest speed tier, then let go. Do it three times.
2. From the bridge's journal and `/odom`, measure: the backward speed reached,
   and the time and distance from letting go to standing still. Compare with
   forwards: 0.74 s mean, 0.89 s worst, 2026-11-09.
3. Write the numbers here. If the stop takes longer than 1.2 s, or the speed
   at the slowest backward stick is above 0.15 m/s, keep reverse off.
4. Otherwise set `NAV_REVERSE=true` in `~/.config/roverhub/nav.env` and
   restart the nav stack. `nav_check.sh` then shows `PASS reverse  ON`.

What guards the rear with it on: the collision monitor's body projection
(`footprint_approach`) along the backward command, the slow zone 0.45 m
behind the centre, and MPPI's own check of the body. What does not: anything
low behind and to the side, outside the back scan's cone.

**The walks to repeat** (tether on, E-Stop in hand), and what should differ
from §7.5's:

1. (1.6, −1.0) to (3.0, −2.4), then on to the pocket at (4.4, −5.4). Expect
   smoother walking with fewer stops to turn, and a slow last metre.
2. Back out of the pocket to (1.5, −0.5). **With reverse off** MPPI may still
   not get out if no forward arc fits; take control and turn it by hand, as
   before. **With reverse on** it should back out a short way, turn, and walk.
3. A box in an aisle with room beside it (§7.2, test 1): MPPI should walk
   round it without stopping and without a new route.

After each: `walk_report.py` and the bridge's `walk score` line (§7.5).

### 7.7 Sideways steps (2026-11-24)

*Written from the code and the 2026-11-24 sideways measurements. Off by
default. Since the evening of 2026-11-24 sideways (and reverse) belong to the
tight-space controller only: "Only in tight spots" at the end of this section
supersedes what is said below about MPPI using sideways steps for small
corrections in open space.*

**Why.** Under MPPI's DiffDrive model the robot can only walk forwards (or,
with reverse, back) and turn. When a desk corner or a box sits a few cm to one
side of the body in a 0.6–0.8 m aisle there is no move: an arc swings the tail
into the other side, and a turn in place sweeps a circle 0.85 m across. The
robot steps sideways as easily as it walks; Nav2 was never allowed to ask.
With strafe on, MPPI uses its Omni model: it still walks forwards and turns to
face the route in open space, and uses sideways steps for small corrections
and tight spots.

**Measured** (rover-jetson, at the 80 % speed ratio Nav2 walks at, supervised;
`docs/research-notes/_inbox/2026-11-24-sideways-curve-both-sides-80pct.log`):

| stick | left | right |
|---|---|---|
| 0.50 | 0.09 m/s | 0.09 m/s — sideways starts here, both ways |
| 0.55 | 0.19 | 0.11 |
| 0.60 | 0.26 | 0.16 |
| 0.70 | 0.32 | 0.25 — the right side is weaker |

After letting go it stops in 0.42–0.78 s (left, 0.06–0.19 m) and 0.60–0.77 s
(right, 0.05–0.15 m). Every hold also crept backwards 0.03–0.13 m. The bridge
turns a sideways speed under 0.06 m/s into no step and lifts 0.06–0.09 to
the 0.09 floor, on each side's own curve.

**What it sets** (`config/strafe.yaml`, which says why for each):

| | value | why |
|---|---|---|
| MPPI `motion_model` | `Omni` | samples sideways speed too |
| `vy_max` | 0.25 m/s | both sides really walk it; worst coast 0.195 m < the approach's 0.30 m reach at that speed; under the speed cap, 0.10 m/s, still above the floor. Humble has no `vy_min`: the limit is ±0.25 |
| `vy_std` | 0.1 (base 0.2) | keeps the leftover sideways jitter on a straight walk well under the bridge's 0.06 drop |
| `PathAngleCritic.max_angle_to_furthest` | 0.46 rad (base 1.0) | atan(0.25 / 0.5): beyond it the route is more beside the robot than ahead, and MPPI turns to face it rather than crab. `TwirlingCritic` is not added: it would make the robot crab instead of turn |
| velocity smoother | y: ±0.25, accel 0.5, decel 1.0 | as forwards; x and theta unchanged |
| collision monitor | source `side`: `/obstacle_cloud` | see below |

**What guards the sides.** The collision monitor's two scans are 74° cones
fore and aft: beside the body it saw nothing. With strafe on it also reads
`/obstacle_cloud` (the lidar's 0.05–0.9 m band within 1.7 m, all round, the
body cropped out), and `footprint_approach` projects the body along the
commanded sideways speed and slows it to a stop short of what is there, as it
does forwards. Measured standing, 2026-11-24: 10 Hz, ~1080 points a cloud,
300-odd beside the body, none within 0.10 m of it (the legs are not in it).
Humble applies every source to every polygon, so this guards turns and arcs
too. What it does **not** see: anything low beside the body. The lidar's
lowest beam is 7° below level sideways, so at 0.5 m out it sees nothing under
~0.5 m. There the guard is MPPI's own check of the body against the local
costmap, which remembers what the lidar saw from further off. The speed cap is
not widened to the sides (it would cap every corridor; `config/strafe.yaml`
says why), and strafe is refused without MPPI or without the obstacle cloud.

Stopping short sideways holds by the rule the forward stop is held to: the
bridge drops sideways asks under 0.06 m/s (raised from 0.045 for this), which
leaves 0.072 m, against a worst coast of 0.070 m at the 0.09 m/s floor. The
worst stop time comes from faster releases; test 3 below measures one at the
floor.

**Switching it on** (needs the bridge that maps Nav2's sideways speed onto the
strafe stick, `joy_mapping.nav_strafe_stick`):

```bash
# once, after the deploy: install the two new config files into the workspace
ssh rover@10.0.12.116 "cd ~/roverhub/nav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select nav_stack"
# then in ~/.config/roverhub/nav.env:   NAV_STRAFE=true
ssh -t rover@10.0.12.116 "sudo systemctl restart roverhub-nav.service"
```

`nav.log` then reads `strafe ON -- sideways up to 0.25 m/s`, and
`scripts/nav_check.sh` shows `PASS strafe  ON: MPPI Omni ...` and
`PASS collision_monitor sides  sources [...side]; subscribed to /obstacle_cloud`.
A `NAV_STRAFE=true` with `NAV_CONTROLLER=rpp` or `NAV_OBSTACLE_CLOUD=false`
is refused (status 78, `journalctl -u roverhub-nav.service` names it). It
combines with `NAV_REVERSE=true`. To turn it off, `NAV_STRAFE=false` and restart.
Check the load once with `scripts/measure_nav_load.sh 60`: the collision
monitor ran at 6.6 % of a core before (idle), and is expected to add little.

**The walks to repeat** (tether on, E-Stop in hand, strafe on):

1. A straight 5 m walk in open space. Expect no sideways steps: the bridge's
   journal should show no strafe stick on a straight leg, and `walk_report.py`
   no weave. If it sidesteps, lower `vy_std`.
2. The aisle with a box beside the route (§7.2, test 1), the box leaving
   ~0.1 m beside the body. Expect a short sidestep past it, not an arc, and no
   stop.
3. Stand the robot 0.6 m from a wall, beside it, and send a goal whose route
   steps towards the wall. Expect it to slow and stop short. Measure from the
   journal and `/odom` how far it ends from the wall, on each side; it must
   not touch.
4. The pocket at (4.4, −5.4) with reverse and strafe on (§7.6, walk 2).

After each: `walk_report.py` and the bridge's `walk score` line (§7.5).

#### Only in tight spots: the tight-space controller (2026-11-24, evening)

*Written from the code and Nav2 1.1.20's source; not yet walked.*

**Why.** The 19:34 Pictlab walk (rover-jetson, `NAV_REVERSE=true` and
`NAV_STRAFE=true`, both in the one controller) completed all 7 waypoints with
no takeover in 2:15, the best of the day. But MPPI used the moves for
cruising, not for tight spots:

| measured, 19:34 run | |
|---|---|
| legs with a sideways ask | **33-68 %** of every leg |
| angle between heading and motion | 16-47° mean per leg, p90 up to 103° (partly backwards) |
| reverse asks | **17 s**, in a run with nothing tight |
| turnaround at a waypoint | by backing and sidestepping, not turning |
| corridor | an S-shaped ±0.2 m snake, 13 left/right switches on a 9 m leg |

Evidence: `docs/research-notes/_inbox/2026-11-24-pictlab-sideways-on-completes-but-crabs.png`
(root repo). The narrower `PathAngleCritic` (0.46 rad) and
`PreferForwardCritic` did not stop it. The robot sees best forwards (the lidar
is pitched nose-down; the front scan is the long one), so crabbing is also the
less safe way to walk.

**What changed.** With `NAV_REVERSE` or `NAV_STRAFE` on, `controller_server`
loads two MPPI controllers:

| controller | settings | used |
|---|---|---|
| `FollowPath` | `config/controller_mppi.yaml` exactly: `DiffDrive`, `vx_min` 0, `vy_max` 0, whatever the switches | every walk, by default |
| `FollowPathTight` | the same MPPI (rendered at launch from `controller_mppi.yaml`, `nav_stack/tight_controller.py`), plus `strafe.yaml` (Omni, `vy_max` 0.25, `vy_std` 0.1, `PathAngleCritic` 0.46) and/or `reverse.yaml` (`vx_min` −0.12) | when the bridge selects it |

With both off there is one controller, as before. The velocity smoother's
limits and the collision monitor's `side` source stay as above whenever strafe
is on; neither can tell the controllers apart, and `FollowPath` never asks for
a sideways or backward speed.

**How it is chosen.** Both behaviour trees have a `ControllerSelector` in front
of `FollowPath`. It reads **`/controller_selector`** (`std_msgs/String`,
exactly `FollowPath` or `FollowPathTight`) and defaults to `FollowPath` when no
message was ever received. The bridge decides when the robot is in a tight spot
and publishes; it also sends its stuck-recovery walks as `FollowPath` action
goals with `controller_id` `FollowPathTight` when that controller exists.
Behaviour, read from Nav2 1.1.20's source (`follow_path_action.cpp`,
`controller_selector_node.cpp`, `controller_server.cpp`; the installed headers
on rover-jetson match, and `bt_navigator`'s default plugin list there includes
`nav2_controller_selector_bt_node`):

- **QoS:** the selector subscribes `KeepLast(1)`, `RELIABLE`,
  **`TRANSIENT_LOCAL`**. A `VOLATILE` or best-effort publisher never matches,
  and nothing logs it (`ros2 topic pub`'s default is `VOLATILE`).
- **Mid-goal:** it is re-ticked before `FollowPath` every BT cycle; a changed
  value makes `FollowPath` send the controller server a new goal with the same
  path, which it takes as a preemption and switches controller. No stop; the
  progress checker is not reset; the incoming MPPI starts fresh if it has not
  run for 1 s. The speed cap applies to both.
- **It persists across goals** (the tree is loaded once): the bridge must set
  `FollowPath` back when it leaves the tight spot.
- **A name that is not loaded** (`FollowPathTight` with both switches off)
  aborts the follow; the tree waits 5 s and plans again, then gives up after
  six rounds.

**After the deploy** (no rebuild: no new installed file; the Python package and
the config and tree files are symlinked into the workspace):

```bash
ssh -t rover@10.0.12.116 "sudo systemctl restart roverhub-nav.service"
```

`nav.log` then reads `controllers FollowPath (forwards) + FollowPathTight
(tight spots: reverse and sideways), chosen by the bridge on
/controller_selector -- ...controller_tight.rendered.yaml`, and
`scripts/nav_check.sh` shows `PASS FollowPath  DiffDrive, vx_min 0.0`,
`PASS tight controller  FollowPathTight: Omni, vx_min -0.12, vy_max 0.25`,
and `PASS /controller_selector  bt_navigator's tree subscribes`. A
`FAIL FollowPath` means old overlay files are installed; a
`FAIL /controller_selector ... offers RELIABLE VOLATILE` means the publisher's
QoS is wrong. Restart the bridge too, for its half.

To switch by hand while a goal runs (supervised; this is what the bridge does):

```bash
ros2 topic pub -1 -w 2 --qos-reliability reliable --qos-durability transient_local \
  /controller_selector std_msgs/msg/String "{data: FollowPathTight}"
# and back:
ros2 topic pub -1 -w 2 --qos-reliability reliable --qos-durability transient_local \
  /controller_selector std_msgs/msg/String "{data: FollowPath}"
```

(`-w 2`: wait for both navigators' selectors.) `ros2 topic echo
--qos-durability transient_local --qos-reliability reliable /controller_selector`
shows the value in force.

**The walks to repeat:** the Pictlab route of the 19:34 run, then the four
walks above. Expect, on open legs, no sideways asks and no reverse in the
bridge's journal (`walk_report.py`: heading and motion within a few degrees),
and sideways or backward steps only where the bridge logged a switch to
`FollowPathTight`.

### 7.8 Tight moves only when tight (2026-11-25)

The 2026-11-25 11:15 Pictlab run (edge `a14690b`, `NAV_REVERSE` and
`NAV_STRAFE` on) still crabbed: 33 % of the commands were sideways and 20 %
backwards. The bridge had `FollowPathTight` selected on 65–90 % of most legs,
mostly through the "creeping" trigger. The user wants sideways and reverse
kept for real tight spots, in the order turn → sideways → reverse.

Two changes, in place since edge `2787599`:

1. **No "creeping" trigger.** The bridge (`robot_bridge/tight_spot.py`)
   switches to `FollowPathTight` only for two reasons:
   - no room to turn: a lethal cell within 0.448 m of `base_link`;
   - a stuck-recovery walk.

   The speed cap's ×0.4 held 2 s no longer counts, and the relay no longer
   reads `/speed_limit`.
2. **Inside a tight spot: turn, then sideways, then reverse.** In
   `FollowPathTight`:
   - `PreferForwardCritic.cost_weight` goes from 5 to **20** (`reverse.yaml`).
     Reverse is blind: behind the robot the lidar's lowest beam points 13° up.
   - `vy_std` goes from 0.1 to **0.06** (`strafe.yaml`), so a sideways step
     is what the costs ask for, not drift.

`NAV_STRAFE` and `NAV_REVERSE` stay `true` on rover-jetson. `FollowPath` is
plain MPPI (DiffDrive), as in `a14690b`: forwards and turning, and it turns
while walking.

**Measured, 18:51 the same day** (edge `2787599`, which still had the turn-first shim below):
- **Result:** all legs done, no takeover.
- **Moves:** 4 % sideways, 1 % reverse (one 1.4 s back-out), 61 % forwards.
- **Tight mode:** 23 % of the run. Outside it there were 0.4 s of sideways
  and 0.1 s of reverse.
- **Evidence:** `docs/research-notes/_inbox/2026-11-25-pictlab-1851-turn-first-spins-on-controller-switch.log`
  (root repo).

**Tried and removed the same evening: turn first, then walk.** From
`2787599` to `ced60f6`, `FollowPath` was Nav2's rotation shim
(`nav2_rotation_shim_controller`) in front of MPPI. When a new route started
more than 34° off the robot's heading, the shim turned the robot on the spot
until it faced within 11°.

It made the walk worse, for two reasons:

- **Switching back from tight mode.** The tree hands `FollowPath` the same
  route again, and the shim aims 0.5 m from that route's **start**. That
  point was already behind the robot. At 18:51 the robot turned about 180°
  away from its route and MPPI turned it back, twice: about 30 s, one leg
  stuck and one refused.
- **Every replan.** `ced60f6` held tight mode instead of handing back in that
  case. But the 20:11 run still turned on the spot whenever a replan bent
  the route's first 0.5 m by more than 34°, and Nav2 replans every 2–4 s.
  One leg spent 49 % of its time turning in place, and the user reported
  that it turned round too much even with nothing in the way.

The shim and the hold were removed. If turn-first is ever tried again, it
needs:
- a shim that samples ahead of the **robot**, not of the route's start;
- no shim turn on a mid-goal replan.

**The walk to repeat:** the Pictlab route. Expect:
- forward walking that turns as it goes on open legs;
- `controller FollowPathTight` lines in the bridge journal only beside
  something within 0.45 m, or in a stuck-recovery walk.

Judge the run by the share of time spent sideways and reversing (11:15:
33 % and 20 %; 18:51: 4 % and 1 %), and by whether reversing happens only
after a turn and a sideways step could not do.

### 7.9 Home, and Return home (2026-11-26, schema 0.0.33)

Each map floor can hold one **home**: a pose (`MapFloor.home`: x, y and the
heading to face on arrival). Return home walks the robot there by itself from
anywhere on the map, on the same path as tap-to-walk. There is no dock yet;
the fiducial-tag alignment (look for a tag on arrival, turn and settle into
the exact pose a charger needs) will be added as the last step of the same
command on the bridge.

**Set home** on the Map page › Overview › Home: *Set home*, then press on the
plan and drag towards the way the robot should face, and *Save*; or *Use
<robot>'s position* for a robot standing on that map. The backend refuses a
spot the robot could not turn round on, and says why:

- the cell is not on the walked area (the planning grid treats never-walked
  cells as walls);
- a wall or unwalked cell is within **0.45 m** (`HOME_CLEARANCE_M`,
  `roverhub-backend/maps/home.py`);
- it is inside or within 0.45 m of a no-go or stairs zone, or less than 0.45 m
  inside a geofence when the map has one.

The parking spot at the dead end of the surveyed corridor fails the 0.45 m
check; on 2026-11-26 the nearest allowed spots on the active maps were
0.3–0.5 m further in. Home is not part of the map's version hash, so moving
it never means sending the map to the robot again.

**Return home** is in LiveOps' robot controls. It sends `RETURN` with the
home of the floor the robot itself runs (`nav_map_id`, and the floor whose
hash matches `nav_map_hash`), whatever map the page shows. Then:

- the backend refuses a pose that is not the stored home (409 `home_moved`,
  `home_missing`), so an old tab cannot walk the robot to an old spot;
- the bridge refuses it while a mission run exists, running or paused
  (`REJECTED_RUN_ACTIVE`): stop the mission first;
- otherwise it is a NAV_GOTO in every respect (map hash, zones, the pre-walk
  localisation check, NAV_GOTO's battery tier, the stuck policy), reported as
  `NavGoalStatus.purpose == "return"`. The console shows *Returning home ·
  6.2 m to go* with Cancel (NAV_CANCEL), then *Home · arrived HH:MM*.

First run on rover-jetson, 2026-11-26: 16:18:24 → arrived 16:19:09, 10.2 m;
a Cancel halfway stopped it cleanly
(`docs/research-notes/_inbox/2026-11-26-resume-after-estop-and-return-home-first-hardware-run.log`).

**Resume after an E-Stop** (same day, same schema). An E-Stop during a
mission now pauses the run instead of ending it. After *Release E-Stop* (the
robot wakes lying down, at `ready`) the task bar offers **Resume**: the robot
stands up and walks the interrupted leg again from where it stands, then the
program carries on. If the robot was pushed or carried, the leg's pre-walk
check refuses it until you place it (§6) and press Retry.

### 7.10 The mission run log (2026-11-27)

Every mission run is written down by the bridge itself, with nothing started
by hand and no rosbag (`robot_bridge/run_trace.py`, spec
`docs/superpowers/specs/2026-11-27-mission-run-log-design.md`). It starts at
the run's `run_started` event, stops at `run_ended`, and is uploaded to the
run store when the run ends, for the Data › Missions run page and its zip.

**Where it lives on the device:** `BRIDGE_STATE_DIR/runs/<run_id>/`, which is
`~/.local/state/roverhub/runs/<run_id>/` when `BRIDGE_STATE_DIR` is unset.

| File | What |
|---|---|
| `samples.csv` | 5 rows a second: AMCL pose, Nav2's ask, what the bridge sent after its caps, foot odometry, controller, goal, robot state, control owner, E-Stop, dropped forward asks. Columns: `shared/schemas/run_trace.py` `TRACE_COLUMNS`. A blank cell means "not known then" (no fresh pose, no ask younger than `NAV_CMD_VEL_STALE_MS`), never zero. |
| `plans.jsonl` | One line each time Nav2's plan changed. |
| `legs.jsonl` | One line per nav goal: the walk score (§7.5). |
| `log.txt` | The bridge's INFO+ lines from the nav, joy, tight-spot, mission and command loggers during the run (`t  LEVEL  logger  message`, tab-separated). |
| `meta.json` | Run id, robot, site, map, boot id, start/end, sample count, video start time, `cut_short`. |
| `video/run_front.mp4` | The front camera, only with `VIDEO_SOURCE=rtsp` (below). |
| `uploaded` / `abandoned` | Markers: every file reached the cloud / the cloud answered 404 or 422 for this run, so it is kept here and not retried. |

Files are written as the run goes (the CSV reaches the disk about once a
second), so a bridge restart mid-run keeps what was recorded: on the next
start the folder is marked `cut_short: true` and uploaded. A run that ends
while the cloud is down stays on disk and is retried with backoff (5 s,
doubling to 10 min), including after restarts; nothing uploads while another
run is being recorded. The last 20 uploaded runs are kept; a run not yet
uploaded is deleted only when the disk falls under 2 GB free, oldest first,
with a warning in the journal.

**Settings** (`robot_bridge/.env`, see `.env.example`):

- `RUN_TRACE=off` turns the whole run log off (default on).
- `RUN_TRACE_HZ=5`: samples a second, 0.5–20.
- `RUN_VIDEO=front` (default; `front,back`, or empty for none): cameras
  copied into the run log. **Only with `VIDEO_SOURCE=rtsp`**; ignored with
  `dds`. The bridge copies go2rtc's own `GET /api/stream.mp4?src=front`
  (fragmented MP4, no re-encode) to the file, ~21 MB a minute a camera. If
  `ffmpeg` is installed it remuxes once at the end (`-c copy -movflags
  +faststart`) so a browser can seek; without it the file is kept as
  recorded. A camera that is down or go2rtc missing only leaves a note in
  `meta.json` (`video_notes`); the run is untouched. CPU cost on the Jetson
  is still to be measured on the first hardware run.

**Look at a run, or one waiting to upload:**

```bash
ssh rover@<jetson> 'ls -lt ~/.local/state/roverhub/runs | head'
# folders with no marker are still waiting for the cloud:
ssh rover@<jetson> 'cd ~/.local/state/roverhub/runs && for d in */; do
  [ -e "$d/uploaded" ] || [ -e "$d/abandoned" ] || echo "pending: $d"; done'
ssh rover@<jetson> 'cat ~/.local/state/roverhub/runs/<run_id>/meta.json'
ssh rover@<jetson> 'tail -5 ~/.local/state/roverhub/runs/<run_id>/samples.csv'
# why it has not gone up yet:
ssh rover@<jetson> 'journalctl -u roverhub-bridge --since -1h | grep "run trace"'
```

`run trace: upload of run ... failed (... kept on disk)` with `HTTP 400` means
the backend does not accept `trace/` yet (a backend older than the run log):
the folder is kept and retried, and goes up once the backend is updated. To
send a pending run sooner, restart the bridge; to take one off the device,
`scp -r` the folder. Never delete a folder while its run is being recorded.


### 7.11 Multi-floor maps and SET_FLOOR (2026-12-10, schema 0.0.45)

A map can have several floors (spec
`docs/superpowers/specs/2026-12-10-multi-floor-maps-and-stair-missions-design.md`).
The robot holds **every** floor, and changes floor in place: the nav stack is
not restarted.

**What the device holds.** "Use this map" downloads every floor into the map's
directory. A floor that cannot be had is skipped, and the ack names it in
`floors_skipped`. A floor whose hash disagrees with the cloud, or which is too
large for the device, is one of those. The directory holds:

```
~/maps/<map_id>/floor<N>_localisation.{yaml,pgm}   every floor
~/maps/<map_id>/floor<N>_planning.{yaml,pgm}       with Nav2
~/maps/<map_id>/floor<N>_localisation_cloud.{pcd,json}  where the backend has one
~/maps/<map_id>/zones.json        every floor's zones (each zone names its `floor`)
~/maps/<map_id>/staircases.json   the staircases between floors
~/maps/<map_id>/building.json     each floor's content hash and placement, building_hash
```

A single-floor map with no staircases writes neither `building.json` nor
`staircases.json`, and hashes exactly as before. "Send to robot" may update
any floor the device holds; a floor it does not hold is refused
`REJECTED_FLOOR_NOT_HELD`. The registration and `/state` carry
`nav_floor_index`, `nav_floor_hashes` and `building_hash`.

**The zone gate** loads every floor's zones but enforces only the active
floor's. A stairs zone, or a staircase, is found on any floor.

**SET_FLOOR** `{map_id, floor_index, pose?}` (`robot_bridge/floor_switch.py`)
works in two phases.

1. **Swap.** Both map servers load the floor's yamls, the zone gate switches,
   and the cloud localiser loads the floor's cloud (`/cloud_localiser/floor`).
   The 3-D finder needs no swap: each request names its floor. The choice
   file then records the floor, so a restart comes back on it. All of this
   happens or none of it: a failure puts the old floor back.
2. **Relocalise.** `/initialpose` goes out at `pose`. Without a pose, the
   current pose is carried through both floors' placements. That needs a
   **confirmed** placement on both floors, or the command is refused
   `REJECTED_FLOOR_NOT_PLACED`. It also needs a localised robot, or it is
   refused `REJECTED_FLOOR_NOT_LOCALISED`.
3. **Confirmation.** The new floor's 3-D cloud must confirm the pose within
   10 s, with a search of at most 3 m. That is the cloud localiser's own
   locate, or the finder beside AMCL. A 2-D scan match alone does not count.
   If nothing confirms it, the command fails `floor_relocalise_failed`, and
   the robot stays on the new floor, not localised: set its position.

SET_FLOOR is refused:
- while a walk or survey is active;
- under E-Stop;
- while a map is being sent;
- during a mission run, except when the bridge's own stairs step calls
  `switch_floor(floor_index, pose=None, *, internal=True)`.

**Check it on the device:**

```bash
ssh rover@<jetson> 'cat ~/.local/state/roverhub/nav_map.json'     # floor_index after a swap
ssh rover@<jetson> 'ls ~/maps/<map_id>/'
ssh rover@<jetson> 'journalctl -u roverhub-bridge --since -10m | grep "floor swap"'
```

⚠️ **Unverified on hardware.** All of this is tested against fakes only. None
of the following has been run on a robot:
- the 15 s swap budget, and how long the map servers and the cloud
  localiser take to load a floor on the Orin;
- the rclpy side of the floor selection and of the finder's per-floor maps;
- the placement maths against a real two-floor building.

Expect to tune `SWAP_LOAD_BUDGET_S` and `CLOUD_SELECT_WAIT_S` in
`floor_switch.py` from the first measurements. When the finder or the cloud
localiser starts, it builds the prepared cloud of any floor that has none
cached, in the background. Until that is done, a swap under the cloud
localiser fails and the old floor is put back.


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
| A goal is refused or aborts at once though the floor is clear | The goal, or the robot, is outside the free area of the planning grid. With `--free boundary`: outside the geofence, in a no-go zone, or in open floor the walked path cannot reach (light grey in the preview, §3.1). With `--free walked`: off the walked corridor, in unknown space. Tap inside the free area, or fix the boundary and rebuild (§3.1). |
| A goal tapped near the edge of the free area is refused, or the walk ends short of it (*from the code, 2026-11-11, not seen on the device*) | Everything outside the free area is lethal to the planner and inflated like a wall. Since 2026-11-11, with the obstacle cloud on, that includes unknown cells: the grid is served with them turned occupied (`planning grid served with unknown as occupied` in `nav.log`). The robot's centre stays at least 0.21 m (the padded half-width; 0.20 m until the footprint grew to the robot's real 0.76 × 0.372 m on 2026-11-12) inside the edge, so a goal tapped within about 0.2 m of it plans to a point up to 0.25 m away (the goal tolerance), or is refused. On the office's walked-mode grid this took the plannable area from 82.7 to 79.6 m². The bridge adds its own margin at a no-go zone or the geofence: 0.4 m (`NAV_ZONE_MARGIN_M`, §5). Tap further in. |
| Walk refused or stopped "it can no longer see obstacles" (`scan_stale: lidar`, `front` or `back`) | That scan stopped arriving at the relay child for longer than `NAV_SCAN_STALE_MS`. `lidar` is `/scan` (the driver or `cloud_to_scan`); `front` and `back` are the robot's own scans through `scan_restamp`. Check `ros2 topic hz` on each. If `/scan` is only slow under load, raise the limit, up to 2000. **The robot's own scans have holes of 300–480 ms in their own stamps** (measured 2026-11-26: the same gaps in `/front_scan` before our re-stamp, so they are the robot's, not load), so both get a floor of 0.75 s (`NEAR_SCAN_STALE_MIN_S`, the rear 1.0 s while walking forwards) and the age report runs at 20 Hz; the lidar keeps `NAV_SCAN_STALE_MS`. A `front` or `back` stop inside those limits is a real stall: probe the arrival gaps with a MultiThreadedExecutor subscriber before raising anything. |
| Walk refused `REJECTED_NOT_LOCALISED` | The pre-walk check (§6.2): the scan does not match the map where AMCL has the robot, or no recent `/scan` / no `/map` reached the relay. Set the position again; if it comes back `unconfirmed`, its reason says which. |
| Walk refused `zones_not_loaded` | `NAV_ZONES_FILE` is unset, unreadable, malformed, or made for a different map than `NAV_MAP_ID`. The bridge log says which at start-up. |
| Walk refused or stopped "in or too close to a no-go zone" or "outside the site boundary" | The robot's own position is within `NAV_ZONE_MARGIN_M` of a zone. Drive it clear by hand; nav will not. |
| Robot stops facing a wall and will not turn | Until 2026-11-12 the collision monitor's stop zone reached 0.95 m ahead of the robot's centre, and a stop also zeroes turning. It is now `footprint_approach`, which slows only motion that would carry the body into something within 1.2 s, so turning away is allowed. Since 2026-11-23 there is no stop zone at all (the `touch_zone` box that froze it facing a pillar is gone). What still holds a turn is a turn that would itself sweep a corner of the body into something (`/footprint_approach` in RViz shows the body). Take control and turn it away. |
| `nav_check.sh`: `FAIL ghost obstacles`; walks detour round nothing, stop with "collision ahead", or spin (*2026-11-19*) | Obstacle-cloud marks that never expire: the stack runs the old voxel layer (`WARN obstacle memory`, and `obstacle marks NEVER EXPIRE` in `nav.log`). Install `ros-humble-spatio-temporal-voxel-layer` and restart the stack (§7.5). Meanwhile, clearing both costmaps removes them for a while: `ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap`, and the same for `/local_costmap/clear_entirely_local_costmap`. |
| Nav2 never accepts a goal after the 2026-11-19 update; `nav.log` shows a `bt_navigator` error about the tree | The behaviour tree failed to load, so `bt_navigator` did not activate. Read the error; the tree must use only nodes Humble 1.1.20 has (`tests/test_behavior_trees.py` lists them). Roll back by redeploying the previous commit. |
| Nav goals refused "joy_unusable" | `DRIVE_CHANNEL` is not `joy`, the robot is not in a walk state, or the handheld remote is on. |
| Low-level telemetry (battery, IMU) goes silent after a nav change | ROS 2 sourced into the bridge's own environment: its CycloneDDS libraries shadow the ones `dds_middleware_python` bundles. Only `NAV_PYTHON` (the relay child) may load ROS 2. |
| The local costmap shows nothing from the lidar: only the robot's two narrow scans mark, and walls beyond 3.5 m never appear (*from the code, 2026-11-11, not seen on the device*) | The height-limit trap. In Nav2 Humble a costmap source's `min_obstacle_height` and `max_obstacle_height` both default to 0.0. Points outside that window, measured in `odom`, are dropped. `/scan` arrives `lidar_z` (0.25 m) above `base_link`, so it fell outside. `nav2_quad.yaml` now sets −1.0…2.0 on all three sources and on the layer. `nav_check.sh`'s `/scan height limit` line reads the value the running costmap uses: a WARN means the installed yaml is older than the fix, so pull and restart. Found by reading the configuration, not on the device. |
| Phantom obstacles on open floor: marks ahead of the robot or a ring round it, in either costmap, and plans that bend round nothing or are refused (*from the code, 2026-11-11, not seen on the device*) | Floor or body returns in the 0.05–0.9 m band. Read the line `cloud_to_scan` logs every 30 s in `nav.log`: `obstacle cloud: floor fitted in N of M clouds, …`. If N is well below M, many clouds fall back to the configured floor, so the configured lidar height decides, and it is wrong: `base_link_height` + `lidar_z` must be the taped height (§7.1 step 1). "last floor … m below the lidar" should be within about 2 cm of the tape; if it is not, tape it again, standing. Also check "floor visible from" on the `obstacle cloud ON` line: it must be beyond `obstacle_range_max` (1.7 m), with no "reaches the floor" warning. A height set too HIGH is the one that marks floor. Marks in the global costmap stay until it is cleared, so clear it after the fix (§7.1 step 9). While you fix it, `--no-obstacle-cloud` turns it off. |
| `obstacle cloud hit its 3000-point cap` in `nav.log` (*from the code, 2026-11-11, not seen on the device*) | More than 3000 voxels were in the band within 1.7 m, so the cloud was thinned evenly and small things may be missed. Occasional hits in clutter are expected. If it happens on most frames, raise `obstacle_max_points` in `config/obstacle_cloud.yaml` and re-measure the CPU with `measure_nav_load.sh` before keeping it. |
| `roverhub-bridge` stays `activating`, then is stopped and started again about every 95 s; a standing robot lies down each time (*from the code, 2026-11-11, not seen on the device*) | The new unit (`Type=notify`, §5.1) was installed before the new code was deployed. A bridge older than edge `764b163` never tells systemd it is ready, so systemd stops it when `TimeoutStartSec` (90 s) runs out, with SIGINT, and `Restart=always` starts it again 5 s later. Deploy first (`update_edge.sh`), then `sudo systemctl restart roverhub-bridge`. If the code is new and it still never goes `active`, the bridge has not reached the broker (the robot link is not needed for `active`): `journalctl -u roverhub-bridge -n 40`. |
