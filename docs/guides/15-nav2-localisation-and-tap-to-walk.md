# 15 — Nav2 localisation and tap-to-walk on the Jetson

From a surveyed map to a robot you can place on the floorplan in LiveOps and
send to a tapped point. Guides 11–13 come first: they get the Mid-360S working
and produce the survey this guide navigates in.

Written from the first bring-up, 2026-11-10, on rover-jetson. Every command
here is one that ran; the traps in §8 are ones that were hit.

Design: `docs/superpowers/plans/2026-11-09-tap-to-walk-autonomy.md` (root repo).

## 1. What runs

```
Mid-360S ─► livox_ros_driver2 ─► /livox/lidar ─► cloud_to_scan ─► /scan ─► AMCL ─► map → odom
robot ─► /foot_odom/data (200 Hz) ─► odom_tf ─► odom → base_link
                                     map_server ◄── the survey's 2D grid
                                     Nav2 (--nav2 only): planner, RPP controller,
                                       velocity smoother, collision monitor ─► /cmd_vel
bridge ─► nav relay child (ROS 2) ◄─► /amcl_pose, /initialpose, navigate_to_pose, /cmd_vel
        ─► NavSupervisor ─► DriveChannel ─► /joy ─► robot
```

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

## 4. Start the stack

```bash
ssh rover@10.0.12.116 '~/roverhub/roverhub-edge/scripts/nav_up.sh ~/maps/office-survey2/survey2-structure_floor0.yaml'
```

That is **localisation only** — driver, scan, transforms, map server, AMCL.
Add `--nav2` for the planner, controller and collision monitor; nothing moves
until a goal is sent from the console either way. Logs: `~/nav_logs/`.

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

## 5. Turn nav on in the bridge

Four lines in `robot_bridge/.env` on the Jetson (keep a backup first):

```
DRIVE_CHANNEL=joy
NAV_ENABLED=true
NAV_MAP_ID=map-office-survey2
NAV_PYTHON=/home/rover/roverhub/roverhub-edge/scripts/ros2_python.sh
```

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

<!-- First-walk results go in §7 once they are measured. -->

## 7. First walk

*To be written from the first supervised walk: the 1 m goal, the E-Stop
mid-walk, and what each measured.* Preconditions: handheld remote off, tether
on, E-Stop in hand, both §4 (with `--nav2`) and §5 done.

## 8. When something's wrong

| Symptom | Cause |
|---|---|
| Map, scripts or workspace gone after a reboot | They were in `/tmp`, which the Jetson wipes on every boot. Keep maps in `~/maps/` and use `nav_ws` (§2–3). The Jetson has also been rebooting on its own (power, under investigation) — check `uptime -s` before blaming software. |
| `nav_up: a lidar driver ... is already running` | A driver from an earlier run. `nav_down.sh` stops it. The kernel truncates its name to 15 characters, so `pgrep -x livox_ros_drive` finds it and `pkill -x livox_ros_driver2_node` silently matches nothing. |
| An ssh session dies the moment you run `pkill -f ...` | The pattern is on ssh's own command line, so the kill matches the session. Use `pkill -x <name>`, or a bracketed pattern (`"[l]ivox"`). |
| ⚠️ **Open issue:** `/scan` stops (AMCL never updates; the robot reads `lost` and nav refuses) | Seen three times on 2026-11-10 -- after two bridge restarts and once after another process subscribed to the lidar -- leaving `cloud_to_scan` alive at ~1% CPU receiving nothing, while the driver kept publishing `/livox/lidar` and a fresh subscriber got it fine. Its subscription is already best-effort, so it is not a wedged reliable reader; the cause is not yet known. **Workaround: restart the stack after the bridge** (`nav_down.sh` then `nav_up.sh`), then set the position again (§6). It fails safe. Recreating the subscription inside the process does not help (31 tries, nothing): the whole participant goes deaf, and only a new process hears the lidar again. So `cloud_to_scan` exits after 3 s of silence (`exiting so the launch file respawns this node` in `~/nav_logs/nav.log`) and `nav.launch.py` respawns it a second later. AMCL keeps its pose across the gap. |
| AMCL never leaves "set the initial pose" | Nobody placed the robot (§6), or `NAV_MAP_ID` does not match the console map the position was set on — the bridge refuses a pose on a different map. |
| Robot reads "lost" a few seconds after being placed | Fixed 2026-11-10: AMCL publishes `/amcl_pose` only after the robot moves, so the relay now reports the pose from TF `map → base_link` at 10 Hz. If it recurs, check `/tf` is flowing. |
| Nav goals refused "joy_unusable" | `DRIVE_CHANNEL` is not `joy`, the robot is not in a walk state, or the handheld remote is on. |
| Low-level telemetry (battery, IMU) goes silent after a nav change | ROS 2 sourced into the bridge's own environment: its CycloneDDS libraries shadow the ones `dds_middleware_python` bundles. Only `NAV_PYTHON` (the relay child) may load ROS 2. |
