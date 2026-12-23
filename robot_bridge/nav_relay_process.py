"""The Nav2 relay child process.

The bridge spawns this as a script, so the bridge itself never imports rclpy:
this process needs its own ROS 2 environment (sourced setup.bash) and its own
ROS_DOMAIN_ID. It is the bridge's window onto Nav2 and nothing more.

It is a subscriber and an action client. It has NO robot-bound publisher: the
only publishers it creates are /initialpose, which seeds AMCL, and
/controller_selector, which tells Nav2's tree which of its controllers to walk
with (CHOOSING THE CONTROLLER) and moves nothing itself. Every velocity
Nav2 wants goes up to the parent as a `cmd_vel` line, and the parent alone
sends it to the robot through DriveChannel. Stopping the robot is likewise the
parent's job; a velocity publisher here would be a second control path.

stdin  one JSON object per line:
         {"goal": {"x": f, "y": f, "yaw": f | null, "id": n}}  send a NavigateToPose goal
         {"cancel": true}                              cancel the active goal
         {"skip_wait": true}                           cut the tree's recovery wait
                                                 short (tight_spot, "when the
                                                 steering finds no move")
         {"initial_pose": {"x": f, "y": f, "yaw": f, "id": n, "restore": true}}
                                                place the robot (see LOCALISING);
                                                `restore` (optional) marks the
                                                bridge's saved pose put back at
                                                start (RESTORING A SAVED POSE)
         {"locate_check": {"id": n}}            check AMCL's pose against the scan
         {"load_map": {"id": n, "map": "planning" | "localisation",
                       "yaml": "/abs/path.yaml", "nav2": s, "obstacle_cloud": s}}
                                                have a map server reload its map
                                                from `yaml` (see LOADING A MAP);
                                                `nav2` / `obstacle_cloud` are the
                                                nav stack's own settings (its
                                                env file), read for planning only
         {"follow": {"id": n, "points": [[x, y], ...], "yaw": f | null}}
                                                walk exactly these map-frame
                                                points with Nav2's FollowPath
                                                (see WALKING A CHOSEN ROUTE);
                                                a goal like any other: it
                                                supersedes the previous one and
                                                is answered by goal_state lines
         {"clear_costmaps": {"id": n}}         clear both costmaps (a stuck
                                                walk's "retry")
         {"stairs_obstacles": {"id": n, "on": bool}}
                                                the live obstacle layers of both
                                                costmaps and the collision
                                                monitor off (false) or back on
                                                (true) for a staircase (see
                                                STAIRS OBSTACLES)
         {"plan_length": {"id": n, "goal": [x, y], "start": [x, y] | null}}
                                                how far it is to walk from
                                                `start` (the robot when null)
                                                to `goal` (see PLAN LENGTH)
         {"route_options": {"id": n, "robot": [x, y], "goal": [x, y],
                            "start": [x, y] | null, "stuck_at": [x, y] | null,
                            "block_m": f, "inflate_m": f, "budget_s": f}}
                                                other ways to the goal on the
                                                planning grid (see OTHER WAYS);
                                                with "static": true (0.0.43) the
                                                grid alone, no live obstacles
                                                (a leg's door plan)
         {"doorway": {"id": n, "polygon": [[x, y], ...], "robot": [x, y],
                      "inflate_m": f}}         is a door open? (THE DOORWAY)
         {"detect_stairs": {"id": n, "direction": "up" | "down",
                            "timeout_s": f, "floor_z_m": f | null,
                            "prior": {"edge_mid_map": [x, y],
                                      "heading_map_rad": f, "riser_m": f | null,
                                      "tread_m": f | null, "width_m": f | null,
                                      "steps": n | null}
                                     | null}}
                                                find the staircase ahead in the
                                                lidar for up to timeout_s
                                                (STAIRS DETECTION)
         {"find": {"id": n, "hint": {"x", "y", "yaw"} | null,
                   "radius_m": f | null, "whole_map": bool, "wait_s": f,
                   "floor": n}}                 have the 3-D finder find the
                                                robot, and seed AMCL with an
                                                accepted answer (THE 3-D FINDER);
                                                `floor` (optional, 0.0.45) is
                                                the floor whose cloud to search
         {"set_floor": {"id": n, "floor": n, "map_id": str,
                        "wait_s": f}}           make floor `floor`'s cloud the
                                                cloud localiser's (FLOORS)
       Goals and poses are in the `map` frame. A null goal yaw means "arrive
       facing the way the path arrives": planner_server is asked for the path
       first, and the goal faces along its last ARRIVAL_YAW_BACK_M; with no
       usable plan within PREPLAN_TIMEOUT_S, the yaw of the vector from the
       latest robot position to the goal, or 0.0 if no pose has arrived yet
       (CHOOSING A NULL YAW). A follow line's null yaw is its last segment's.
       `id` is the parent's
       number for the goal (a natural number; optional) and is echoed on every
       goal_state line about it. Every goal line first cancels the previous
       goal, so a replacement Nav2 rejects cannot orphan it
       (`supersede_previous_goal`). End of input cancels any active goal and
       ends the process.
stdout one JSON object per line:
         {"ready": true}
         {"cmd_vel": {"vx", "vy", "wz", "t"}}   one per /cmd_vel sample, clamped
         {"odom": {"vx", "vy", "wz", "n", "t"}}  the robot's measured body
                                                velocity, at ODOM_REPORT_HZ (see
                                                THE MEASURED SPEED)
         {"pose": {"x", "y", "yaw", "cov_xy", "cov_yaw", "t"}}   per /amcl_pose,
                                                and from TF at TF_POSE_HZ
         {"goal_state": "accepted"|"succeeded"|"aborted"|"canceled"|"rejected",
          "goal": n}                             `goal` echoes the goal's id
         {"scans": {"lidar": age | null, "front": age | null,
                    "back": age | null, "t"}}    at SCAN_REPORT_HZ
         {"initial_pose_result": {"id": n | null, "matched": bool,
                                  "reason": null | "no_scan" | "no_map"
                                            | "poor_fit" | "ambiguous"
                                            | "crowded" | "timeout",
                                  "x", "y", "yaw", "fit": f | null,
                                  "scans": n, "published": false}}
                                                 one per initial_pose; x/y/yaw
                                                 is the pose published (under
                                                 the cloud localiser: the pose
                                                 its locate found, or the
                                                 operator's hint when refused;
                                                 crowded and timeout are its
                                                 alone).
                                                 `published` appears only on a
                                                 restore that published nothing
         {"locate_result": {"id": n, "outcome": "ok" | "reseeded" | "lost"
                                                | "unavailable",
                            "reason": str | null, "x", "y", "yaw" (all null
                            without a pose), "from": {"x","y","yaw"} | null,
                            "fit": f | null, "settled": bool, "scans": n}}
                                                 one per locate_check
         {"idle_relocalise": {"outcome": "reseeded" | "lost" | "unavailable"
                                         | "dropped",
                              "reason": str | null, "moved_m": f | null,
                              "turned_deg": f | null, "fit": f | null,
                              "fit_before": f | null, "oks": n,
                              "x", "y", "yaw" (null unless reseeded),
                              "scans": n}}
                                                 one per idle check that did
                                                 something or found a problem
                                                 (see IDLE RE-LOCALISING); `oks`
                                                 counts the quiet "ok" checks
                                                 since the previous such line
         {"scan": {"t": unix s, "pose": [x, y, yaw],
                   "points": [[x, y], ...]}}     at --scan-hz while localised
                                                 (see THE SCAN FEED)
         {"local_scan": {"t": unix s, "frame": "odom",
                         "pose": [x, y, yaw], "base": [x, y, yaw],
                         "age_s": f, "points": [[x, y], ...]}}
                                                 at LOCAL_SCAN_HZ whether
                                                 localised or not, for the
                                                 bridge alone (see THE LOCAL
                                                 SCAN)
         {"walk_check": {"goal": n | null, "outcome": "checked" | "skipped"
                                                      | "unavailable",
                         "reason": null | "turning" | "reseeded" | "no_map"
                                   | "no_scan" | "no_pose" | "few_points"
                                   | "no_lidar_tf",
                         "fit", "best_fit", "score", "best_score",
                         "offset_m", "offset_deg": f | null (all six null
                                                 unless checked),
                         "jump_m", "jump_deg", "jump_s": f | null,
                         "scan_age_s": f | null,
                         "pose_from": "stamped" | "latest" | null, "t"}}
                                                 at WALK_CHECK_HZ while a goal
                                                 is held (see WALK CHECK);
                                                 `goal` echoes the goal's id
         {"calib_turn": {...}}, {"calib_tilt": {...}}
                                                 the lidar-mount measurements
                                                 (see LIDAR CALIBRATION;
                                                 calib_relay.py has the fields)
         {"nav_path": {"goal": n, "t": unix s, "points": [[x, y], ...],
                       "length_m": f | null, "failed": bool}}
                                                 at most NAV_PATH_HZ while a
                                                 goal is held (see THE PLANNED
                                                 PATH); `goal` echoes its id
         {"load_map_result": {"id": n, "map": "planning" | "localisation",
                              "ok": bool, "url": str | null, "result": n | null,
                              "converted": n | null, "reason": str | null}}
                                                 one per load_map: `url` is what
                                                 the map server was given, `result`
                                                 its LoadMap code (0 = success),
                                                 `converted` the unknown cells
                                                 served as occupied (planning,
                                                 obstacle cloud on)
         {"clear_costmaps_result": {"id": n, "ok": bool, "reason": str | null}}
                                                 one per clear_costmaps
         {"stairs_obstacles_result": {"id": n, "on": bool, "ok": bool,
                                      "reason": str | null, "absent": [str]}}
                                                 one per stairs_obstacles
         {"route_options_result": {"id": n, "routes": [option, ...],
                                   "nearest": option | null,
                                   "back": option | null,
                                   "reason": str | null, "notes": [str],
                                   "ms": n,
                                   "obstacle_source": "live" | "guessed"
                                                      | "none",
                                   "opening": opening | null}}
                                                 one per route_options; an
                                                 option is {"id", "points":
                                                 [[x, y], ...], "length_m",
                                                 "end": [x, y]}; an opening is
                                                 route_options.opening_body's
                                                 {"body_m", "width_m", "fits",
                                                 "through", "narrowest_m",
                                                 "narrowest_at", "turn_at_start",
                                                 "turn_at_narrowest"}; notes[0]
                                                 sums both up for the log
         {"plan_length_result": {"id": n, "length_m": f | null,
                                 "source": "planner" | "grid" | null,
                                 "reason": str | null}}
                                                 one per plan_length; reason
                                                 "no_route" when neither the
                                                 planner nor the grid has a way
         {"doorway_result": {"id": n, "state": "clear" | "blocked"
                                               | "unknown",
                             "reason": str | null}}
                                                 one per doorway (THE DOORWAY)
         {"detect_stairs_result": {"id": n, "detection": {...} | null,
                                   "reason": str | null, "frames": n,
                                   "ms": f | null}}
                                                 one per detect_stairs
                                                 (STAIRS DETECTION)
         {"controller": {"name": "FollowPath" | "FollowPathTight",
                         "available": bool, "why": str | null}}
                                                 on each /controller_selector
                                                 publish, and when the tight
                                                 controller appears or goes
                                                 (CHOOSING THE CONTROLLER)
         {"localiser": {"mode": "cloud" | "amcl",
                        "status": {...} | null}}
                                                 which localiser runs (THE CLOUD
                                                 LOCALISER): one per
                                                 /cloud_localiser/status (mode
                                                 "cloud", `status` the node's
                                                 own JSON, checked and
                                                 normalised by
                                                 parse_cloud_status), and one
                                                 whenever the mode changes
                                                 ("amcl": status null; "cloud"
                                                 before its first status: null)
         {"finder": {"available": bool}}         whether a 3-D finder is up,
                                                 on each change (THE 3-D FINDER)
         {"find_result": {"id": n, "outcome": "placed" | "refused"
                                              | "dropped" | "unavailable",
                          "reason": str | null, "searched": "near"
                                    | "whole_map" | "near+whole_map",
                          "x", "y", "yaw" (null without an answer),
                          "fit", "rival_ratio", "seconds": f | null,
                          "whole_map": "agrees" | "disagrees" | null,
                          "settled": bool}}
                                                 one per find
         {"set_floor_result": {"id": n, "floor": n, "ok": bool,
                               "reason": str | null}}
                                                 one per set_floor (FLOORS)
         {"speed_limit": {"value": float, "percentage": bool}}
                                                 each /speed_limit message
         {"rear": {"clear": bool}}               whether the box behind the body
                                                 is free of lethal costmap cells
                                                 (tight_spot.REAR_BOX), each decide
                                                 tick it changes, else every 0.5 s
         {"steering_failed": {"boxed_in": bool}}  controller_server logged
                                                 "Optimizer fail to compute
                                                 path"; boxed_in: something was
                                                 inside the turn circle at the
                                                 last decide tick (within 1 s)
                                                 (nav_stack speed_cap: 40 %
                                                 while something is in the
                                                 body's path, 0 = no limit,
                                                 re-sent every 1 s); the
                                                 bridge's goal arrival reads
                                                 it (nav_supervisor ARRIVAL)
         {"error": "<text>"}
       `t` is time.monotonic() in this process. cov_xy is the larger of AMCL's
       x and y variances, cov_yaw its yaw variance. A scan `age` is seconds
       since that source's last message arrived here, null if none ever has;
       the sources are SCAN_TOPICS. A result's `scans` is how many /scan
       messages were combined into the points it matched (COMBINING SCANS;
       0 when there were none). The bridge reads none of it yet.

WALK CHECK (2026-11-11). Everything above protects the robot standing still:
Set position, the pre-walk check and the idle re-check all refuse to move
AMCL's pose under a walk, and nothing watched it DURING one -- AMCL diverging,
or the robot pushed or carried (tracker 1-4-08), went unnoticed until the goal
failed. So while this child holds a goal, at WALK_CHECK_HZ, it asks a narrow
question (WalkMonitor): does the newest /scan still fit the map where AMCL
puts it?

  * The scan's frame is placed with map <- scan frame AT THE SCAN'S STAMP:
    walking, the latest transform is up to a tenth of a metre ahead of it.
    When TF cannot give that, the latest transform stands in if its stamp is
    within WALK_LATEST_MAX_SKEW_S (0.15 s: <= 8 cm / 3 deg of pose error)
    of the scan's; the line's `pose_from` says which ("stamped" | "latest").
    Neither: "unavailable", "no_pose". Alone, never combined -- the robot is
    moving -- and gridded like every other check's points.
  * scan_locate.walk_check scores that pose (`fit`, `score`) and searches only
    +-WALK_RADIUS_M / +-WALK_YAW_DEG round it for the best fit (`best_fit`,
    `best_score`, `offset_m`, `offset_deg`): a consistency check, not a
    relocalisation. It names no new pose to move to and publishes nothing.
  * The jump: AMCL's map -> odom now against the previous check's, applied
    where the robot stands (map_odom_jump). That change is the part of
    map -> base_link's motion odometry does not explain: AMCL hopping.
  * Not checked ("skipped"): while the odom report says the robot turns faster
    than WALK_CHECK_MAX_WZ (a frame smeared by the turn would read as a bad
    fit), and for WALK_RESEED_GRACE_S after an /initialpose (AMCL applying the
    pre-walk check's reseed would read as a jump and an offset).

  * The best fit's offset is base_link's, not the scan frame's (THE LIDAR'S
    MOUNT below): both poses are moved back to base_link before the gap
    between them is measured, so the bridge's 0.3 m limit is the robot's.

The child reports; the bridge judges (nav_supervisor.WalkLocalisationGate)
and, when it stops the walk, ends the goal the way every other refusal does.
Each check is submitted only into an idle worker (submit_if_idle), as the idle
re-check is, so it never queues behind a placement or holds one up; the two
never overlap anyway, the idle re-check needing no goal and this one a goal.
Turned off by --no-walk-check (the bridge's NAV_WALK_CHECK=false).

What it cannot see: a robot moved less than the bridge's limits (0.3 m or
8 deg, nav_supervisor.WALK_MAX_OFFSET_M -- 0.15 m is AMCL's own noise), a
move while it turns fast or within the reseed grace, and a jump while AMCL
has no map -> odom to read; odometry
against the commanded velocity is not compared here -- the closed loop
(joy_trim.py) already trims one against the other, and a robot pushed or
carried shows in the scan, which does not slip.

LOCALISING (2026-11-11). "Set position" is dragged by eye, and one drag left
AMCL 1.8 m and 75 deg from the truth while it went on reporting itself
localised. So an initial_pose is now a hint: the newest /scan (no older than
SCAN_MAX_AGE_S), with the scans before it while the robot stood still
(COMBINING SCANS), is matched against the localisation map (/map, map_server's,
never /planning_map) within 3 m of it at every heading (scan_locate.py). A
clear match is published instead, with a tight covariance; anything else
publishes the operator's pose exactly as before. A locate_check takes AMCL's
current pose from TF and asks the same question before a walk: "ok" leaves it,
"reseeded" publishes the clear match and waits up to RESEED_SETTLE_S for TF to
show it, "lost" publishes nothing. A check that would reseed while this child
holds a goal publishes nothing and reports "unavailable" ("goal_active"):
moving AMCL's pose under a walk would redirect it silently. The bridge never
sends one then; this is the backstop at the one place that can publish.

THE LIDAR'S MOUNT (2026-11-13). Everything the relay is given or publishes --
the operator's pose, AMCL's map -> base_link, /initialpose, the poses in its
result lines -- is base_link's. Everything scan_locate finds is the pose of
the scan's frame (livox_level), which nav.launch.py puts 0.234 m ahead of
base_link. So every flow converts at its edge, with lidar_mount.py and the
transform base_link -> the scan's frame read from TF (ScanSet.mount,
WalkScan.mount): a base_link pose is turned into the scan frame's before it
is matched or scored, and a match is turned back into base_link's before it
is published, compared with AMCL's pose or reported. Set position, the
pre-walk check (its climb included), the idle re-check and the walk check
all do. Without that transform nothing is matched: Set position places the
operator's pose unmatched ("unavailable", with an `error` line saying why),
and the checks answer "unavailable", reason "no_lidar_tf". Until 2026-11-13
the two poses were used as one; that cost nothing on a straight walk and up
to ~0.4 m after an on-the-spot turn, the chord 2 d sin(theta/2) the lidar
sweeps round base_link -- the walk check's stops, and the idle re-check
moving the pose ~0.4 m. Lookups of map <- scan frame (the walk check's pose,
the scan feed, combining scans in odom) go through TF, which applies the
mount already; they are the scan frame's pose and are used as such.

RESTORING A SAVED POSE (2026-11-16). After a bridge or nav restart, or a
Jetson reboot, AMCL starts with no pose and somebody had to Set position. The
bridge now keeps the last pose the lidar vouched for (pose_memory.py) and, when
AMCL comes up with none, sends it as an initial_pose marked `restore`. It is
placed exactly as an operator's (the same match from it, the same tight
covariance on a clear match, OPERATOR_COV on the saved pose otherwise) with one
difference: with no evidence to match against -- no fresh scan, no map, too
few points, no base_link -> scan frame transform, or a matcher fault --
nothing is published, and the answer says `"published": false` with the
reason. An operator who places by hand vouches for the pose; a file does not.

The matching is numpy work of up to a few seconds on the Jetson, so it runs on
its own worker thread, one request at a time: never on the stdin thread, where
it would hold up a cancel, nor on the executor's, where it would hold up
/cmd_vel. The map's distance field is built there too, once per /map.

IDLE RE-LOCALISING (2026-11-11). The pre-walk check protects walks, but not
the console between them. AMCL's motion noise is tight (alpha 0.005 / 0.005 /
0.02 / 0.005 in nav2_quad.yaml), so it follows odometry closely, and odometry
slips during manual driving -- faster moves, sideways steps. Measured on
rover-jetson: the pre-walk check corrected 0.56 m and 0.18 m before two walks,
and after two manual drives with no walk between them the believed pose was
1.7 m and 6 deg off -- 42 % of the scan on walls as placed against 85 % at the
best fit -- so the console's arrow and lidar dots were both wrong. So the
child asks the pre-walk check's question by itself whenever the robot has
stood still, with the same rules (scan_locate.decide_check) and the same
tight covariance on a reseed (IdleRelocaliser). It runs only when no goal is
held, the robot has been still (by /odom) for IDLE_STILL_S, AMCL has a pose,
a scan newer than SCAN_MAX_AGE_S arrived inside that still spell, IDLE_RECHECK_S
have passed since the last idle check, and the worker has nothing else queued
or running: a placement or a pre-walk check is never made to wait behind it,
and the tick is skipped instead. Just before publishing it confirms, under the
lock a goal takes to begin, that no goal has begun, the same still spell is
still going, and no other job has been queued; otherwise the result is
dropped. "lost" publishes nothing, exactly as the pre-walk check. Turned off
by --no-idle-relocalise (the bridge's NAV_IDLE_RELOCALISE=false), and off
under the cloud localiser (THE CLOUD LOCALISER).

COMBINING SCANS (2026-11-11). One scan was not always enough: lying still at
one spot, a scan matched at 85 % with its rivals far behind, and a scan from
the same spot seventeen minutes later at 57 % against rivals at 56, 55 and
53 % -- "ambiguous", so a 1.8 m error stood (scan_locate's COMBINING SCANS
has the measurements). So every /scan is kept raw for SCAN_RING_S (ScanRing),
and a check matches all of them taken since the robot last stopped, merged by
scan_locate.combine_scans into the newest scan's frame. Which scans:

  * the idle re-check: those that arrived inside the still spell it was
    submitted in -- the same spell its eligibility was judged on;
  * Set position's placement and the pre-walk check: those that arrived
    inside the current still spell (StillWindow, now). If the robot is not
    known to be still, or stopped less than COMBINE_MIN_STILL_S ago, or the
    newest scan predates the spell, the newest scan alone, as before.

Each scan's pose is odom <- scan frame looked up in TF at the scan's own
stamp: odom, not map, because AMCL's corrections jump map -> odom, and a
reseed between two scans would read as the robot moving. A scan whose pose TF
cannot give at its stamp is left out; if that is the newest, it is matched
alone. combine_scans leaves out any scan more than 5 cm / 2 deg from the
newest's pose. The work is all on the worker: a few deserialises and TF
lookups, then the grid.

THE SCAN FEED (2026-11-11). The same wrong position took a scan matched by
hand to find. Drawn on the console's map, the lidar's points either land on
the walls (the position is right) or beside them (it is not), so the child
sends the newest /scan, in the map frame, at --scan-hz (default
SCAN_FEED_HZ; 0 sends none). Each valid range is moved into the map with the
map <- scan-frame transform at the scan's own stamp, or the latest one if TF
cannot give that; every k-th valid bin is kept so at most
SCAN_FEED_MAX_POINTS remain, rounded to the centimetre. `pose` is the scan
frame's own pose in the map, and `t` the scan's stamp: this host's ROS time,
which is its system clock in Unix seconds -- the bridge moves it onto its
anchored clock (clock.py). Nothing is sent before AMCL has published a pose
or while there is no map transform: a robot that is not localised has no map
to draw on. The work runs on a timer in its own callback group, so it never
waits behind -- or holds up -- /cmd_vel, and never touches the stdin thread
a cancel arrives on.

THE LOCAL SCAN (2026-12-14). On a staircase the localiser gets lost (PICT
2F-3F, 2026-12-13: from mid-flight-1 on), and the scan feed then goes quiet --
rightly: a stale map transform would draw the points in the wrong place. But
the landing's line-up between flights, which plans on odometry while lost,
then had no live view of the walls and the glass and planned on a map ~0.35 m
wrong about the landing's depth. So a second line, the bridge's alone (never
published to the console), carries the newest /scan in the ODOM frame, which
needs no map: `points` moved with odom <- scan frame and `pose` that frame's
own pose in odom, `base` base_link's pose in odom -- both at the scan's stamp,
else the latest pair if both are within WALK_LATEST_MAX_SKEW_S of it, else
nothing is sent. The bridge places the points relative to `base` (the robot's
odometry it plans on is the gRPC poll's, not necessarily this TF frame), so
the two odometry frames never have to agree. Only a scan that arrived within
LOCAL_SCAN_MAX_AGE_S is sent, `age_s` saying how long ago; only points within
LOCAL_SCAN_REACH_M of the lidar, every k-th so at most LOCAL_SCAN_MAX_POINTS.
It runs at LOCAL_SCAN_HZ whatever --scan-hz says, on its own timer and
callback group and its own "last sent" bookkeeping (the console feed's would
starve it), and never lets an exception out of the timer.

THE MEASURED SPEED (2026-11-11). The bridge trims Nav2's /joy sticks against
the speed the robot actually walks at (joy_trim.py), so the child forwards the
twist of /odom: odom_tf's republish of the robot's foot odometry, ~44 Hz,
restamped on this host. Its twist is in the BODY frame (vx forward, wz the yaw
rate), checked 2026-11-11 against the room_20261109_1810 survey bag on
rover-jetson: over 17,194 moving samples at 0.32 m/s mean, the twist differed
from the pose's own 0.2 s finite difference by 0.057 m/s rotated into the body
frame and by 0.40 m/s left in the odom frame. It was chosen over the gRPC
poll's vel_body (10 Hz, frame undocumented -- "Body linear velocity" -- and
behind a poll that blocks 3 s on a robot that does not answer). Each line is
the mean of the samples since the last (`n` of them), which halves the gait's
sway in one sample for free; non-finite samples are dropped, never averaged.
The subscription has its own callback group, so it never delays /cmd_vel.

Why the scan ages. Nav2 Humble's collision monitor ignores a source that has
timed out and carries on, so if the lidar driver or one of the robot's scans
dies mid-walk, Nav2 keeps steering blind. The bridge's gate (nav_supervisor)
refuses instead, and it can only do that if it hears how old each scan is.
Arrival is all that matters, so the messages are taken raw and never
deserialised: this box is CPU-tight. The last SCAN_RING_S of /scan's bytes
are kept, and deserialised only when a placement or a check needs the points.

Two sources of `pose` (final review C1). AMCL publishes /amcl_pose only after
odometry has moved update_min_d / update_min_a, so a robot standing still hears
one pose and then nothing -- and the bridge reads a pose that stops arriving as
"lost" after 3 s, which would refuse every goal for a robot just placed and end
any goal with a false loss the moment the collision monitor holds the robot
for a person. So the child also looks up map -> base_link in TF at TF_POSE_HZ
and reports it while its stamp is within TF_POSE_MAX_AGE_S of this host's
clock: AMCL re-broadcasts map -> odom on every scan even without a filter
update, and odom_tf restamps odom -> base_link with this host's clock, so a
fresh transform means both are alive. Those lines carry the covariance of the
LAST /amcl_pose. Before any /amcl_pose has arrived, nothing is reported from
TF at all: a pose AMCL has never vouched for must not read as localised.
/amcl_pose itself is still reported the moment it arrives.

THE PLANNED PATH (2026-11-17). On 2026-11-17 a 5.7 m walk turned on the spot
for a minute -- Nav2 replanned 49 times and failed 12 -- and the console's map
showed only a straight line to the goal, so nothing said why. The child now
sends the planner's own route: Nav2's global plan, /plan (nav_msgs/Path, from
planner_server about once a second while a goal walks; in the global costmap's
frame, `map` in nav2_quad.yaml). Each /plan is kept raw, newest only, and a
timer at twice NAV_PATH_HZ deserialises the newest one not yet sent -- never
more than one line per 1 / NAV_PATH_HZ (PathFeed). A plan in another frame is
moved into the map with TF's latest map <- frame, or dropped with an error
line when there is none; a plan stamped before its goal was sent is the
previous goal's and is not sent under this one. The points are thinned
(Douglas-Peucker, NAV_PATH_TOLERANCE_M, raised by half until at most
NAV_PATH_MAX_POINTS remain) and rounded to the centimetre; `length_m` is the
unthinned plan's length. With no new plan the last line is sent again every
NAV_PATH_KEEPALIVE_S, so a console that joins mid-walk -- or one whose copy
went stale -- has a path.

`failed` says the planner's latest attempt for this goal failed. Its signal is
the planner's action status, /compute_path_to_pose/_action/status: when the
newest attempt there (by its stamp, and stamped after this goal was sent) is
ABORTED -- planner_server aborts an attempt it could not plan -- `failed` is
true until the next /plan arrives; Nav2 keeps following the previous plan, so
the points stay the last that succeeded (or none). Taking the NEWEST attempt
matters: an attempt preempted by a newer one is aborted too, and must not
read as a failure. Every part of this is display: nothing here sends, cancels
or changes a goal because of it.

CHOOSING A NULL YAW (2026-11-24). A mission waypoint with no heading used to
face the straight-line bearing from the robot to the goal. Nav2 does not walk
that line: NavFn with the steep inflation plans down the corridor's middle,
and the path's last stretch often points elsewhere. The goal checker
(yaw_goal_tolerance 0.35 rad) and MPPI's GoalAngleCritic (inside 0.5 m) then
turned the robot in its last half-metre -- on the 2026-11-24 Pictlab run the
goal yaw and the arrival direction differed by 26-30 deg at two waypoints, and
the robot swept 64 and 95 deg of yaw in its last 0.8 m; one waypoint looped
262 deg. So a null-yaw goal now asks planner_server for its path first
(ComputePathToPose on PREPLAN_ACTION, planner PREPLAN_PLANNER_ID, from the
robot's current pose) and faces along the path's last ARRIVAL_YAW_BACK_M
(arrival_yaw). The navigator plans again itself, from the same costmap, so
its path should end the same way.

  * Nothing waits for it. The request goes from the stdin thread; the answer,
    a refusal, PREPLAN_TIMEOUT_S, a cancel or a newer goal settles the goal
    (PrePlanGate), on whichever thread brings it, once.
  * Without a usable plan -- timeout, rejected, aborted (the single-goal
    planner preempted by a cancelled goal's still-running tree, say), no
    planner, a path under ARRIVAL_YAW_MIN_M -- the bearing is used, as before.
    One stderr line per goal says which, and the angle between the two.
  * Supersede: a newer goal or a cancel arriving while the plan is pending
    settles it at once; it is never sent. A cancel ends it "canceled" (said
    by this child, since Nav2 never saw it); a newer goal drops it silently.
    The verdict and the send are under supersede_previous_goal's lock, so a
    goal line cannot slip between them.
  * THE PLANNED PATH: the pre-plan's goal id is generated here and passed to
    PathFeed.ignore before the request goes, so its accepted / aborted
    entries in the planner's status are never counted as the goal's attempt.
    Its /plan, stamped after the goal began, is drawn: it is this goal's path.
  * Explicit yaws are untouched, and so are follow lines (route_poses already
    faces along the last segment).

Why the id (Task 8): GoalTracker silences a superseded goal's callbacks once
the new goal's line has been read, but a terminal word written just BEFORE that
is already in the pipe, and the parent would read it as the new goal's
outcome -- "succeeded" for a walk that has not started. With the id echoed,
the parent counts a word only for the goal it last sent.

`--domain N` joins ROS domain N (the bridge's ROS_DOMAIN_ID; default 0).
`--max-speed M` is the linear speed ceiling in m/s applied to every cmd_vel.
`--scan-hz H` is how often the scan feed is sent (default 2.0; 0 turns it off).
`--no-idle-relocalise` turns off IDLE RE-LOCALISING (default on).
`--no-walk-check` turns off the WALK CHECK (default on).

THE CLOUD LOCALISER (2026-12-03). AMCL localises on a 2D slice of the lidar
and loses the robot at an exhibition booth: one wall in the slice, and
visitors standing in front of it. nav_stack's cloud_localiser node replaces
AMCL when nav.env says NAV_LOCALISER=cloud. It publishes the same map -> odom
and the same /amcl_pose, so the pose lines, the TF pose and the walk check
carry on untouched, and it takes /initialpose as a hint: a 3D search within
3 m of it (a "locate"), whose refusals are reported and never applied.

Which one runs is learnt from the node's own status topic, never from
nav.env: the file says what the stack will run after its next restart, the
topic what runs now. LocaliserWatch says "cloud" while
/cloud_localiser/status has a publisher (counted at LOCALISER_CHECK_HZ) or a
status arrived within CLOUD_STATUS_STALE_S, "amcl" otherwise. Every status is
forwarded as a `localiser` line, and the mode on each change; the bridge
(nav_localised.py) takes "robot placed" from them. Under the cloud localiser:

  * Set position (initial_pose) publishes the operator's pose -- not the 2D
    match: the node only centres its search on it, and the 2D slice is what
    gets lost -- and waits up to CLOUD_PLACE_WAIT_S for a status whose
    locate is newer than the last and came from "initialpose" (CloudPlacer).
    It answers with the usual initial_pose_result: accepted, matched at the
    found pose; refused, unmatched with the node's reason ("poor_fit",
    "ambiguous", "no_scan", "crowded"), the node keeping its pose; nothing
    in time, unmatched, reason "timeout". A restore that was not answered,
    or found no scan, says `"published": false`, as a restore always has
    when nothing was placed.
  * The pre-walk check (locate_check) publishes nothing and answers from the
    latest status: "ok" while it says localised, "lost" with its reason (or
    its state: "locating", "starting") otherwise, "unavailable" with no
    status ("no_status") or a stale one ("status_stale").
  * IDLE RE-LOCALISING stands down: its reseed would start a 3D locate, and
    the node tracks by itself.
  * The WALK CHECK carries on: it reads TF and /scan, which both still mean
    what they did.

Under AMCL nothing here changes.

THE 3-D FINDER (2026-12-10, "2D tracks, 3D finds"). Under AMCL the survey's
3-D cloud can still FIND the robot: nav_stack's cloud_finder_node, started
beside AMCL when the map has a localisation cloud, runs the cloud localiser's
own search once per request and is idle otherwise. The bridge decides when
(robot_bridge/cloud_find.py); a find line asks, and this child:

  * answers "unavailable" at once, searching nothing, under the cloud
    localiser ("cloud_localiser": it finds the robot itself), with no finder
    up ("no_finder": its request topic has no subscriber), while it holds a
    goal ("goal_active") or while another find runs ("busy");
  * otherwise sends {"token", "hint", "radius_m", "whole_map"} on
    FINDER_REQUEST_TOPIC and waits up to `wait_s` for the answer with that
    token on FINDER_RESULT_TOPIC (none: "unavailable", "timeout");
  * passes a refusal on as "refused" with the finder's reason
    (FINDER_REASONS) and publishes nothing;
  * publishes an accepted answer as /initialpose with MATCHED_COV -- AMCL
    then tracks from it -- under the lock a goal begins under, unless a goal
    began, another /initialpose went out (Set position, a restore, an idle
    correction) or `wait_s` passed while it searched: then "dropped", and
    nothing is published. A published one waits up to RESEED_SETTLE_S for TF
    to show it (`settled`).

Every find runs on its own thread, never the worker's: a whole-map search
takes 10 s or more on the Jetson, and must hold up neither a placement nor a
pre-walk check. Whether a finder is up is counted once a second with the
localiser and sent as a `finder` line on each change.

FLOORS (0.0.45, multi-floor maps; robot_bridge/floor_switch.py). The device
holds every floor of its map, and SET_FLOOR swaps floor in place: the map
servers reload by load_map, and the 3-D clouds follow here.

  * A find line may name `floor`. The request to the finder then carries it,
    and the finder (nav_stack cloud_finder_node.py) searches that floor's
    cloud and echoes the floor it searched. An answer that does not echo the
    floor asked for -- a finder older than floors, which searched whatever it
    was started on -- is never applied: "refused", reason "no_map".
  * A set_floor line publishes {"map_id", "floor"} on FLOOR_SELECT_TOPIC
    (RELIABLE, VOLATILE: a localiser that starts later takes its floor from
    its launch, which reads the choice file, never from an old selection; it
    ignores another map's). Under the cloud localiser it then waits up to
    `wait_s` (SET_FLOOR_WAIT_S by default) for a
    status naming that floor -- the node loads the floor's cloud and starts
    over on it -- and answers ok only then; a localiser that never names its
    floor (older than floors) answers not ok, and the bridge refuses the
    swap rather than track on the old floor's cloud. Under AMCL it answers ok
    at once: AMCL's map is the localisation grid load_map has swapped.

LIDAR CALIBRATION (2026-11-16). The bridge keeps measuring where the lidar
sits (lidar_calibration.py, guide 16 §7), from two things only this child
sees. Every new /scan, at CALIB_TICK_HZ, goes to calib_relay.TurnDetector
with base_link's pose in odom and whether the robot is quiet (StillWindow,
for QUIET_MIN_S); a turn on the spot it finds -- quiet, turned 30 deg or more
within 0.3 m, quiet again -- is matched scan to scan on its own worker
(submit_if_idle: a window that finds the worker busy is dropped, never
queued behind a placement, which has the other worker) and sent up as a
`calib_turn` line. /livox/imu, one message in IMU_DECIMATE, goes to
calib_relay.TiltAccumulator with the same stillness, and each 2 s still
block is a `calib_tilt` line. The child only measures; the bridge decides
everything. NAV_CALIBRATION=false in the environment turns both off.

LOADING A MAP (2026-11-18, schema 0.0.26). "Send to robot" replaces the map
files the nav stack loaded (robot_bridge/map_sync.py) and must make Nav2 use
them without restarting anything. A load_map line asks one map server to
reload through nav2_msgs/srv/LoadMap: "localisation" is /map_server/load_map
(AMCL's /map), "planning" /planning_map_server/load_map (the global costmap's
/planning_map). The planning grid is served exactly as nav.launch.py serves it
at start (launch_checks.planning_map_to_serve): with the obstacle cloud on
under Nav2, as a copy with every unknown cell turned occupied, regenerated
here by nav_stack's own unknown_as_occupied.py into the same cache file the
launch wrote; otherwise as it is. Each load runs on its own short thread, so a
slow map server never holds up a cancel. The child reports; the bridge
decides, and restores the old files on any failure. A reload moves nothing,
but a new /map makes AMCL start over: the robot then needs placing again.

WHEN A WALK GETS STUCK (2026-11-18, schema 0.0.27). The bridge decides a walk
is stuck (nav_stuck.py) and asks this child three things.

  OTHER WAYS. A route_options line runs route_options.compute_options on its
  own short thread, against the newest /planning_map -- the grid as
  planning_map_server serves it, unknown cells occupied when the obstacle
  cloud is on, exactly what Nav2's global costmap plans on -- with the
  local costmap's lethal cells on it (THE LOCAL COSTMAP) and the robot's
  inflation, and answers whether the robot fits through the opening at
  `stuck_at`, up to two routes (A through that opening when it fits), the
  nearest reachable point, and the way back. Bounded by `budget_s`; no
  /planning_map yet answers reason "no_map".

  THE LOCAL COSTMAP (2026-11-24). Until then a disc of `block_m` round
  `stuck_at` stood in for whatever stopped the walk, and closed a 1.2 m
  corridor the robot could have walked through. Now /local_costmap/costmap
  (full grids) and /local_costmap/costmap_updates (the changed rectangle in
  between) are kept as they arrive -- raw bytes and an arrival time, nothing
  else, on a host at load 6-7 of 6 cores -- and decoded only when options are
  asked for. Measured on rover-jetson: odom frame, 120 x 120 at 0.05 m,
  rolling; both topics ~1.67 Hz (publish_frequency 2.0, late under load);
  an update's stamp is 0, so age is by arrival here; an update covered
  107 x 120 of the 120 x 120, so the last LOCAL_COSTMAP_UPDATES_KEEP since a
  full grid hold it all. The cells are taken to the map frame with the latest
  map -> odom. Nothing for LOCAL_COSTMAP_MAX_AGE_S, or no map -> odom, and the
  disc stands in again, with why in the answer (obstacle_source "guessed").

  WALKING A CHOSEN ROUTE. A follow line walks those points with Nav2's
  FollowPath action -- controller_server's own (follow_path), the action the
  navigator's tree calls with each plan -- not NavigateThroughPoses: that
  replans between its poses with the same planner and the same costmap that
  had just found no way through, and could lead straight back to the blocked
  spot. FollowPath follows the given points: the regulated pure pursuit
  controller with its collision check on the local costmap, the goal checker
  and the progress checker, through the same smoother and collision monitor
  as every walk. It does not replan round something new: a route that is
  blocked again fails (aborted), and the bridge treats that as stuck again.
  The points are densified to FOLLOW_STEP_M (Humble's controller does not
  interpolate its lookahead), each pose facing along its segment and the
  last facing `yaw` (or along the last segment). The planned-path feed sends
  the route itself as the goal's path. Same tracker, same goal_state words,
  same walk check as a NavigateToPose goal.

  CLEARING THE COSTMAPS. A clear_costmaps line calls both
  ClearEntireCostmap services (CLEAR_COSTMAP_SERVICES) on its own thread --
  a stuck walk's "retry", for when the box has just been moved.

  STAIRS OBSTACLES (2026-12-11, stairs_nav2.py). Facing up a flight, the
  risers 0.2-1 m ahead sit 0.15-0.9 m above the floor: the live layers mark
  them lethal and Nav2 refuses the goal or stops at the foot, and the
  collision monitor's footprint_approach (on the near-field scans) slows the
  robot to a stop at the first riser. So for a staircase only, a
  stairs_obstacles line with on=false sets `<layer>.enabled` false on every
  live layer in STAIRS_OBSTACLE_PARAMS (rcl_interfaces SetParameters, one
  request per parameter; a layer the running config does not have -- the
  obstacle cloud off -- is "absent", not a failure), and makes /cmd_vel_smoothed
  (the collision monitor's INPUT) the velocity sent up instead of /cmd_vel:
  Humble's collision monitor has no runtime switch. on=true undoes both. On
  its own thread. At start the child also puts every layer back on
  (best effort), so a bridge that died mid-staircase leaves no costmap blind.

THE DOORWAY (door prompts, 2026-12-08, schema 0.0.43). On a mission leg the
bridge holds short of a door drawn on the map when it is shut, and asks for
it to be opened (nav_goals.py DOOR PROMPTS). It asks this child two things:
  * a route_options line with "static": true -- the planning grid alone, no
    live obstacles and no stuck spot -- for the leg's static plan, the line
    the doors on the leg are read off (Nav2's own plan would already go round
    a door its global costmap has seen shut);
  * a doorway line: is there a way through the door polygon, from its side
    nearer the robot to the far side, with clearance over `inflate_m` from
    the local costmap's lethal cells (THE LOCAL COSTMAP, THE OPENING's rule;
    route_options.doorway_state)? "clear", "blocked", or "unknown" with no
    fresh local costmap or a door not wholly in its window. On its own short
    thread, like OTHER WAYS, and always answered.

STAIRS DETECTION (stairs detector, 2026-12-12; stair_detector.py has the
method). A detect_stairs line asks where the staircase is: the bridge's
stairs step sends it on approach, with the map's flight as the prior. This
child then, on its own thread and ONLY while asked (nothing runs between
requests; the subscriptions are made on the first request), takes the newest
/livox/lidar cloud (PointCloud2, as navigation runs the driver) at up to
STAIR_DETECT_HZ, levels it with the lidar's own accelerometer (/livox/imu, in
g, averaged over STAIR_IMU_WINDOW_S round the cloud; moving, it is not used
and the body is taken as level), reads the map pose at the cloud's stamp
(within STAIR_POSE_MAX_SKEW_S, else the frame is skipped), and runs the
detector with the prior brought into the body frame (StairSession). A
StairTracker in the map frame confirms after 3 consistent frames; the answer
comes as soon as it is confirmed, or at timeout_s with what there is
(`confirmed` false) or null and a reason. A newer request supersedes the
running one, which is answered "superseded".
  detection: {"confirmed", "direction", "edge_mid_map": [x, y],
              "heading_map_rad" (ascent), "width_m" | null, "riser_m",
              "tread_m", "steps_seen", "confidence", "source": "lidar" |
              "depth", "camera": "front" | "rear" | null (the robot camera
              when depth was used), "prior_offset": {"along_m", "lateral_m",
              "heading_deg", "agrees", "reason"} | null, "age_s" (since the
              last frame that agreed)}
  The edge is the first riser's foot going up, the top edge going down. The
  ground is the mount's: minus STAIR_LIDAR_HEIGHT_M (the lidar's height over
  the floor the robot stands on). floor_z_m is accepted and echoed in the log
  only: AMCL has no z. A down flight seen from the top floor is its drop edge
  alone (no tread is visible to a 20 deg nose-down lidar: its lowest ray is
  shallower than the flight); its riser and tread then come from the prior
  (riser_m AND tread_m: the map's rise / steps and run / (steps - 1)), and
  without them the frame is not counted. The edge must be ~1.4 m or
  more ahead of base_link for the lidar to see it at all (the blind patch in
  front of the feet). The mount comes from STAIR_LIDAR_X_M, _Y_M, _HEIGHT_M,
  _PITCH_DEG and _ROLL_DEG (stair_mount_config). A depth camera is optional:
  STAIR_DEPTH_TOPIC names its PointCloud2 (any frame TF can put in
  base_link); its detections are fused (stair_camera.fuse: lidar leads going
  up, depth going down) and `source` says which was used.
  THE ROBOT'S OWN CAMERAS (2026-12-13), when NAV_CAMERA_SOURCES names robot
  and STAIR_DEPTH_TOPIC is empty (stair_camera_config): for each request,
  and only then, this child subscribes to ONE depth module -- the one facing
  the prior's edge, the front one without a prior (STAIR_CAMERAS: front,
  rear or both) -- /camera/cameraN/image_depth (16UC1 mm), camera_info and
  image_compressed, and destroys the subscriptions when the request is
  answered. Each depth frame becomes a floor-referenced cloud through the
  camera's configured mount (STAIR_CAMERA_<FRONT|REAR>_*; intrinsics from
  camera_info, else the front module's), paired with the lidar frame it
  arrived within 0.5 s of; with NO fresh lidar cloud the camera frame alone
  is a frame, at the robot's latest map pose (the robot stamps camera frames
  with its own uptime, so never the header). Depth stands in when the lidar
  saw nothing (scaled confidence, stair_camera.DEPTH_ALONE_CONFIDENCE);
  lidar and depth disagreeing is settled by the prior when it agrees with
  one of them. The colour frame gives the RGB heading hint when the host has
  a JPEG decoder (OpenCV or Pillow): it refines an agreeing heading, and
  alone it only adds "rgb edges only, ascent heading ..." to the reason --
  never a detection. A camera that sends nothing changes nothing: the lidar
  loop is as before. Each answered request logs what each source saw.

PLAN LENGTH (battery return, schema 0.0.46). The mission's battery check asks
how far it is to walk home, or along the next leg, with a plan_length line,
answered on its own short thread like OTHER WAYS. First planner_server
(ComputePathToPose on PREPLAN_ACTION, `use_start` when a start is given),
summing the plan's length in the map frame -- but only while NO walk goal is
active: planner_server takes one goal at a time, and a request of ours would
preempt the navigator's own replanning mid-walk. Then, or instead, the
planning grid's static A* (route_options, no live obstacles) from the start,
or from the robot. "no_route" means neither found a way; any other reason
(no planning grid yet, a point off the map, a search out of time) means the
length is not known.

CHOOSING THE CONTROLLER (2026-11-24; tight_spot.py has the why and the
rule). With reverse or sideways steps on, controller_server has two
controllers: FollowPath, forward-only, and FollowPathTight, which may step
sideways and reverse. Pictlab's run that day showed MPPI cruising sideways on
33-68 % of every leg when allowed to, so the tight one is chosen only where
there is no room: a lethal cell of the local costmap inside the turn circle,
or a stuck-recovery walk; and left after 3 s clear. (speed_cap's x0.4 held
2 s counted too until 2026-11-25; tight_spot.py has why it no longer does.) This child:
  * asks controller_server for `controller_plugins` (GetParameters, its own
    service: Humble's rclpy has no parameter client) as soon as it is up,
    every 10 s until answered, and again whenever it has gone and come back;
  * without FollowPathTight never publishes -- the tree's default is
    FollowPath -- and never asks for it;
  * with it, decides at 5 Hz (tight_spot.ControllerChoice) and publishes
    std_msgs/String on /controller_selector on change and once on each
    discovery, KeepLast(1) + reliable + transient local, exactly as Humble
    1.1.20's ControllerSelector subscribes; latched, so FollowPath is
    published before anything else whenever the tight one stops being known,
    and when this child ends;
  * walks a stuck-recovery route (a follow line) with controller_id
    FollowPathTight when it exists;
  * reports each choice on a `controller` line, which the walk scorecard
    turns into "tight controller 4.2 s (12 %)".
The decide tick reads the local costmap kept raw for OTHER WAYS, decoded only
when a new one has arrived and then only round the robot (~19 x 19 cells):
a few milliseconds a second on a host that
runs this child at ~65 % of a core.

Every stdout line is written whole, by `_emit`, under one lock: rclpy callbacks
run on the executor thread while the stdin reader is another, and print() writes
the text and the newline separately.

The parsing, clamping and pose arithmetic are unit-tested; the ROS half needs
Nav2 and the robot.
"""
import json
import math
import os
import sys
import threading
import time
import uuid

# Pure math, no numpy: the bridge imports this module for its constants.
from lidar_mount import MOUNT_MISSING, base_from_scan, compose, mount_or_none, scan_from_base
from tight_spot import (
    CONTROLLER_PARAMS_SERVICE,
    CONTROLLER_PLUGINS_PARAM,
    CONTROLLER_SELECTOR_TOPIC,
    DECIDE_HZ,
    DISCOVERY_CALL_S,
    DISCOVERY_CHECK_HZ,
    BOXED_IN_FRESH_S,
    REAR_BOX,
    REAR_REPEAT_S,
    TURN_ROOM_RADIUS_M,
    SKIP_WAIT_REPEAT_S,
    SKIP_WAIT_TOPIC,
    TURN_RADIUS_M,
    ControllerChoice,
    LocalGrid,
    SkipWait,
    is_follow_started,
    is_steering_failure,
    plugin_names,
    rear_line,
    steering_failed_line,
)

MAP_FRAME = "map"
BASE_FRAME = "base_link"  # AMCL's base_frame_id in nav2_quad.yaml
ODOM_FRAME = "odom"       # AMCL's odom_frame_id in nav2_quad.yaml
# The TF pose (see the module doc): how often map -> base_link is looked up,
# and how old its stamp may be and still count as AMCL being alive.
TF_POSE_HZ = 10.0
TF_POSE_MAX_AGE_S = 0.5
CANCEL_WAIT_S = 2.0
SERVER_WAIT_S = 1.0

# The scans Nav2 steers by, by the name the bridge gates on, in the order it
# checks them. /scan is the lidar flattened by cloud_to_scan (AMCL and both
# costmaps read it); the other two are the robot's own near-field scans,
# re-stamped on this host, and the collision monitor's only sources.
SCAN_TOPICS = {
    "lidar": "/scan",
    "front": "/front_scan_now",
    "back": "/back_scan_now",
}
# How often the ages are reported. The bridge's limit (NAV_SCAN_STALE_MS) has a
# floor of 200 ms because of this: a gap between two reports is an age too. It
# was 5 Hz until 2026-11-26: a scan that arrived just after a report was not
# seen for up to 200 ms, which on top of the robot's own 300-480 ms holes in
# /front_scan crossed the bridge's 500 ms (about 50 times an hour, estimated
# from the 11:42-14:42 bag). At 20 Hz the report adds at most 50 ms. A line is
# ~100 bytes.
# The arrivals and this report each run in their own callback group, never the
# node's default one (2026-11-24; see where they are subscribed in main()).
SCAN_REPORT_HZ = 20.0

# The measured speed (THE MEASURED SPEED in the module doc): reported at the
# rate the bridge's closed loop runs (joy_mapping.JOY_HZ), each report the mean
# of the /odom twists since the last. /odom arrives at ~44 Hz, so about two.
ODOM_TOPIC = "/odom"
ODOM_REPORT_HZ = 22.0

# action_msgs/msg/GoalStatus
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_ABORTED = 6

# PoseWithCovariance.covariance is a row-major 6x6 over (x, y, z, roll, pitch, yaw).
COV_X, COV_Y, COV_YAW = 0, 7, 35

# /initialpose variances. The operator's pose, unmatched, gets modest
# confidence: AMCL spreads its particles around the seed and finds its own way.
OPERATOR_COV = (0.25, 0.25, 0.0685)
# A pose the scan matched is good to a few centimetres and half a degree (the
# recorded office scans refined to within 0.02 m / 0.5 deg of the truth), so
# AMCL is told to start there, not to search around it.
MATCHED_COV = (0.02, 0.02, 0.01)

# A scan older than this is not evidence of where the robot stands now. /scan
# runs at ~5.7 Hz loaded, so 1 s is several missed scans.
SCAN_MAX_AGE_S = 1.0
# After a reseed, how long the check waits for map -> base_link to show the
# new pose before answering. AMCL applies /initialpose on its next scan.
RESEED_SETTLE_S = 1.0
RESEED_POLL_S = 0.05

LOCATE_OUTCOMES = ("ok", "reseeded", "lost", "unavailable")

# A restore (RESTORING A SAVED POSE in the module doc) whose placement found
# one of these had nothing to match against, and publishes nothing.
# scan_locate answers "no_scan" for too few points as well as for none.
RESTORE_NO_EVIDENCE = ("no_scan", "no_map")

# Combining scans (COMBINING SCANS in the module doc). How far back raw /scan
# messages are kept: ~11 scans at the ~5.7 Hz measured loaded, 20 at the
# lidar's 10 Hz. Odometry creeps ~4 cm/min lying still, so 2 s is ~1 mm.
SCAN_RING_S = 2.0
# A backstop on the ring's length, whatever the rate.
SCAN_RING_MAX = 32
# A still spell shorter than this -- about one /scan period -- has had no
# scan of its own yet: the newest alone is matched.
COMBINE_MIN_STILL_S = 0.2
# How long the newest scan's odom pose is waited for in TF, if its stamp is
# a moment ahead of odom -> base_link (200 Hz). Only the newest's: an older
# scan's transform is in the buffer already or never will be.
COMBINE_TF_WAIT_S = 0.1

# Idle re-localising (IDLE RE-LOCALISING in the module doc).
# How long the robot must have stood still before its scan is matched. A scan
# taken while it was still stopping is smeared and its pose is a moment old;
# a second is several scans (/scan ~5.7 Hz) and ~22 odom reports of stillness.
IDLE_STILL_S = 1.0
# "Still" is every odom report in that second under these. The slowest walk
# tier is ~0.1 m/s, so 0.03 m/s is well inside a stop. NOT yet measured on a
# robot standing in walk mode: if the standing gait's sway reads above them,
# the check simply never runs -- it fails towards doing nothing.
IDLE_STILL_V_MPS = 0.03
IDLE_STILL_W_RADPS = 0.05
# Odom reports arrive at ODOM_REPORT_HZ (~45 ms apart). A gap longer than this
# -- five reports missed -- is not evidence of stillness: the spell restarts,
# and with no fresh report at all the robot is not known to be still.
IDLE_ODOM_MAX_GAP_S = 0.25
# The least time between two idle checks. One costs ~0.1 s of one core on a
# desktop (the wide search over the office scans), several times that on the
# Jetson, and AMCL cannot drift while the robot stands still.
IDLE_RECHECK_S = 5.0
# ...and within one unbroken still spell, after the first check has been
# answered, the next waits this long: nothing that moves the pose happens
# while the robot stands, except odometry creep (~4 cm/min lying down), which
# takes minutes to reach scan_locate.OK_DIST_M. It keeps an idle robot's cost
# to a check every 30 s rather than every 5 s.
IDLE_SAME_STILL_RECHECK_S = 30.0
# How often eligibility is looked at: a check starts at most half a second
# after the robot has been still for IDLE_STILL_S.
IDLE_TICK_HZ = 2.0
# The outcomes an idle_relocalise line can carry. "ok" is never sent, only
# counted; "dropped" is a reseed found but not published (see the module doc).
IDLE_OUTCOMES = ("reseeded", "lost", "unavailable", "dropped")
# A failing idle tick says so at most this often.
IDLE_ERROR_EVERY_S = 30.0

# The scan feed (THE SCAN FEED in the module doc). Twice a second is enough to
# see whether the points sit on the walls; 180 points (a 360-bin scan, every
# other bin) draw a room's outline and stay under shared.schemas.scan's
# MAX_SCAN_POINTS with room to spare. A line is ~3 KB.
SCAN_FEED_HZ = 2.0
SCAN_FEED_MAX_POINTS = 180
# A failing feed says so at most this often: it runs twice a second, and the
# bridge's journal is shared with everything else.
SCAN_FEED_ERROR_EVERY_S = 30.0

# The local scan (THE LOCAL SCAN in the module doc), for the bridge alone.
# Twice a second, like the console feed: this box is CPU-tight, and the line
# runs on every walk. The bridge waits for a sample taken after its line-up
# began (up to stairs_alignment.LOCAL_SCAN_WAIT_S, 1 s), so it needs one
# within a tick plus LOCAL_SCAN_MAX_AGE_S, not the newest at any moment. A
# scan that arrived longer ago than LOCAL_SCAN_MAX_AGE_S is not sent. Only
# points within LOCAL_SCAN_REACH_M of the lidar, at most LOCAL_SCAN_MAX_POINTS
# (a 360-bin scan unthinned): a line is ~5 KB, ~10 KB/s on the pipe.
LOCAL_SCAN_HZ = 2.0
# A local scan TF cannot place is said on stderr at most this often.
LOCAL_SCAN_NOTE_EVERY_S = 60.0
LOCAL_SCAN_MAX_POINTS = 360
LOCAL_SCAN_REACH_M = 4.0
LOCAL_SCAN_MAX_AGE_S = 0.3

# The planned path (THE PLANNED PATH in the module doc). The rate and the bound
# are shared.schemas.nav_path's NAV_PATH_MAX_HZ and MAX_NAV_PATH_POINTS (this
# module may not import shared/; a test pins them equal). 3 cm is under the
# planning grid's 5 cm cell, so a thinned route still follows every bend the
# planner made.
NAV_PATH_TOPIC = "/plan"
NAV_PATH_STATUS_TOPIC = "/compute_path_to_pose/_action/status"
NAV_PATH_HZ = 2.0
NAV_PATH_MAX_POINTS = 400
NAV_PATH_TOLERANCE_M = 0.03
# The last line again after this long with nothing new: under the console's
# NAV_PATH_STALE_S (5 s), so a route Nav2 stopped replanning stays drawn.
NAV_PATH_KEEPALIVE_S = 2.0

# Choosing a null yaw (CHOOSING A NULL YAW in the module doc). The planner's
# own action and the id nav2_quad.yaml's planner_server and the trees use.
PREPLAN_ACTION = "compute_path_to_pose"
PREPLAN_PLANNER_ID = "GridBased"
# PLAN LENGTH: how long planner_server may take before the grid answers, and
# the grid search's own budget. The bridge waits 2 s for the whole answer.
PLAN_LENGTH_PLANNER_S = 1.0
PLAN_LENGTH_GRID_BUDGET_S = 0.6
# The longest a goal waits for its pre-plan before it is sent with the bearing.
# NavFn on the site maps answers in tens of milliseconds; a planner that has
# not answered in this long is busy, gone or preempted.
PREPLAN_TIMEOUT_S = 1.5
# How long to wait for planner_server's action to be discovered, on the stdin
# thread: short, because a missing planner only costs the fallback.
PREPLAN_SERVER_WAIT_S = 0.2
# The arrival direction is read over the path's last half-metre: the stretch
# where the goal checker and MPPI's GoalAngleCritic (within 0.5 m) turn the
# robot to the goal's yaw.
ARRIVAL_YAW_BACK_M = 0.5
# Shorter than this between that point and the end, the path says nothing
# about a direction (the robot is all but on the goal): the bearing is used.
ARRIVAL_YAW_MIN_M = 0.1
# How many pre-plan ids PathFeed keeps leaving out of the planner's status.
PREPLAN_IGNORE_MAX = 16

# The walk check (WALK CHECK in the module doc).
# Once a second. One check is ~0.012 s of one core on a desktop over the
# recorded office scans (a third of locate_near's), so several times that on
# the Jetson: ~5-10 % of a core at 1 Hz. At 0.5 m/s a check every 0.5 m is
# enough to catch a pose that is drifting away, which grows over metres, and
# the bridge stops on two checks in a row (nav_supervisor.WalkLocalisationGate)
# -- a pose gone wrong is stopped within ~2-3 s. Twice the rate would halve
# that at twice the cost; the Jetson's CPU is what Nav2 and AMCL run on.
WALK_CHECK_HZ = 1.0
# Turning faster than this, a scan is not checked ("skipped", "turning"). The
# lidar integrates a frame over 0.1 s and cloud_to_scan does not de-skew it, so
# at 0.35 rad/s a frame is smeared 2 deg end to end -- 10 cm at 3 m, where most
# indoor points are, already FIT_TOL_M. Nav2's in-place turns run faster than
# this and would read as a pose gone wrong. NOT measured on a walking robot.
WALK_CHECK_MAX_WZ = 0.35
# An odom report older than this says nothing about how fast the robot turns
# now; the check then runs (it fails towards checking).
WALK_ODOM_MAX_AGE_S = 0.5
# For this long after an /initialpose, nothing is judged ("skipped",
# "reseeded"): AMCL applies one on its next scan, and the pre-walk check lets
# a walk start before TF has shown its reseed (`settled` false) -- AMCL
# catching up would otherwise read as a jump, and the old pose as an offset.
WALK_RESEED_GRACE_S = 3.0
# The reasons a walk_check line can carry.
WALK_OUTCOMES = ("checked", "skipped", "unavailable")
WALK_REASONS = ("turning", "reseeded", "no_map", "no_scan", "no_pose", "few_points", MOUNT_MISSING)
# A failing walk-check tick says so at most this often.
WALK_ERROR_EVERY_S = 30.0
# When TF cannot give map <- scan frame at the scan's own stamp (the scan feed
# falls back the same way, so it can happen on the device), the latest
# transform stands in -- but only if its stamp is within this of the scan's.
# The pose error that costs is at most the robot's motion over the skew: at
# the 0.5 m/s speed ceiling (NAV_MAX_SPEED_MPS; 0.64 m/s at its maximum) and
# the turn rate a check is still made at (WALK_CHECK_MAX_WZ, 0.35 rad/s),
# 0.15 s is <= 0.075 m (0.096 m) and <= 3.0 deg -- a quarter of the bridge's
# 0.3 m offset limit and under half its 8 deg. Beyond it the check is
# "unavailable" ("no_pose"), never matched against a pose from another moment.
WALK_LATEST_MAX_SKEW_S = 0.15
# Where a walk check's pose came from (WalkScan.source, the line's `pose_from`).
WALK_POSE_SOURCES = ("stamped", "latest")

# The cloud localiser (THE CLOUD LOCALISER in the module doc). The node's
# status topic and its contract's words, exactly as it publishes them.
CLOUD_STATUS_TOPIC = "/cloud_localiser/status"
CLOUD_STATES = ("starting", "localised", "not_localised", "locating")
CLOUD_REASONS = ("no_pose", "building_map", "poor_fit", "ambiguous", "crowded", "lost",
                 "no_scan", "no_imu", "no_tf")
CLOUD_LOCATE_SOURCES = ("initialpose", "startup", "lost")
CLOUD_LOCATE_REASONS = ("poor_fit", "ambiguous", "no_scan", "crowded")
# The locate a Set position starts has this source.
CLOUD_HINT_SOURCE = "initialpose"
# The node publishes at least once a second: a status older than this, or a
# topic with no publisher for this long, is a node that is not there.
CLOUD_STATUS_STALE_S = 3.0
# How often the status topic's publishers are counted.
LOCALISER_CHECK_HZ = 1.0
# How long Set position waits for the node's locate. Estimated on the Orin:
# 1.5-2 s within 3 m of the hint, 6-8 s over the whole map. Under the
# console's 15 s ack deadline for RESET_POSITION (commandDeadline.ts), with
# room for the worker finishing another job first.
CLOUD_PLACE_WAIT_S = 12.0
# The initial_pose_result reason when no locate answered in that time.
CLOUD_TIMEOUT_REASON = "timeout"
# A malformed status says so at most this often.
CLOUD_STATUS_ERROR_EVERY_S = 30.0

# The 3-D finder beside AMCL (THE 3-D FINDER in the module doc): nav_stack's
# cloud_finder_node, and its contract's words exactly as it publishes them.
FINDER_REQUEST_TOPIC = "/cloud_finder/request"
# FLOORS: which floor's cloud the cloud localiser runs on (cloud_localiser_node).
FLOOR_SELECT_TOPIC = "/cloud_localiser/floor"
# How long a set_floor waits for the cloud localiser to name the new floor
# (the bridge sends its own wait_s, within SET_FLOOR_WAIT_MAX_S): loading a
# floor's prepared map from its cache is expected at ~1 s on the Orin
# (unmeasured).
SET_FLOOR_WAIT_S = 4.0
SET_FLOOR_WAIT_MAX_S = 10.0
FINDER_RESULT_TOPIC = "/cloud_finder/result"
FIND_SEARCHES = ("near", "whole_map", "near+whole_map")
FINDER_REASONS = ("ambiguous", "poor_fit", "crowded", "no_scan", "no_map", "no_tf", "busy", "error")
# A find_result's outcome: "placed" (published as /initialpose), "refused"
# (the finder's own refusal, FINDER_REASONS), "dropped" (accepted, but a goal
# began or another /initialpose went out meanwhile, or it came too late) and
# "unavailable" (FIND_UNAVAILABLE_REASONS: nothing was searched or no answer).
FIND_OUTCOMES = ("placed", "refused", "dropped", "unavailable")
FIND_UNAVAILABLE_REASONS = ("no_finder", "cloud_localiser", "goal_active", "busy", "timeout")
FIND_DROPPED_REASONS = ("goal_active", "superseded", "timeout")
# How long a find may wait for the finder by default, and at most: a whole-map
# search took 11-14 s on rover-jetson at the booth (cloud_localiser.py), plus
# loading the prepared map (~1 s) and a second of lidar.
FIND_DEFAULT_WAIT_S = 40.0
FIND_WAIT_MAX_S = 90.0


def _finite(value) -> bool:
    # bool is an int subclass; a true/false where a number belongs is a bug.
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float is not a usable coordinate
        return False


def _pose_fields(obj, need_yaw: bool) -> "dict | str":
    if not isinstance(obj, dict):
        return "pose must be an object"
    x, y = obj.get("x"), obj.get("y")
    if not _finite(x) or not _finite(y):
        return "x and y must be finite numbers"
    yaw = obj.get("yaw")
    if yaw is None:
        if need_yaw:
            return "yaw must be a finite number"
    elif not _finite(yaw):
        return "yaw must be a finite number or null"
    return {"x": float(x), "y": float(y), "yaw": None if yaw is None else float(yaw)}


def _goal_id(obj: dict) -> "int | None | str":
    """The goal's (or request's) optional `id`: a natural number, or None when
    absent; a string is the reason it is refused."""
    if "id" not in obj:
        return None
    gid = obj["id"]
    if type(gid) is not int or gid < 0:  # bool is an int subclass; refused too
        return "id must be a natural number"
    return gid


def _with_id(value, pose: "dict | str") -> "dict | str":
    if isinstance(pose, str):
        return pose
    gid = _goal_id(value)
    if isinstance(gid, str):
        return gid
    if gid is not None:
        pose["id"] = gid
    return pose


# LOADING A MAP: which map server each load_map line names, and how long the
# child waits for it -- to appear, then to answer. A map server loads a grid of
# a few MB in well under a second; these bound a stack that is down or wedged.
LOAD_MAP_SERVICES = {
    "localisation": "/map_server/load_map",
    "planning": "/planning_map_server/load_map",
}
LOAD_MAP_WAIT_S = 5.0
LOAD_MAP_CALL_S = 15.0
# nav2_msgs/srv/LoadMap's result codes, for the reason.
LOAD_MAP_RESULTS = {0: "success", 1: "the map does not exist", 2: "invalid map data",
                    3: "invalid map metadata", 255: "undefined failure"}


# WHEN A WALK GETS STUCK (the module doc).
CLEAR_COSTMAP_SERVICES = (
    "/global_costmap/clear_entirely_global_costmap",
    "/local_costmap/clear_entirely_local_costmap",
)
CLEAR_COSTMAP_WAIT_S = 2.0
# STAIRS OBSTACLES: (node, parameter) of every live obstacle layer, from
# nav2_quad.yaml (local obstacle_layer) and obstacle_cloud.yaml (local and
# global low_obstacle_layer, global scan_obstacle_layer). The static layer and
# inflation stay as they are.
STAIRS_OBSTACLE_PARAMS = (
    ("/local_costmap/local_costmap", "obstacle_layer.enabled"),
    ("/local_costmap/local_costmap", "low_obstacle_layer.enabled"),
    ("/global_costmap/global_costmap", "scan_obstacle_layer.enabled"),
    ("/global_costmap/global_costmap", "low_obstacle_layer.enabled"),
)
SET_PARAM_WAIT_S = 2.0
SET_PARAM_CALL_S = 3.0
# How long the start-up restore waits for the costmaps to come up.
STAIRS_RESTORE_WAIT_S = 60.0
CLEAR_COSTMAP_CALL_S = 5.0
FOLLOW_ACTION = "follow_path"
# nav2_quad.yaml's controller_server: controller_plugins [FollowPath],
# goal_checker_plugins [general_goal_checker]. With reverse or sideways on it
# also has tight_spot.FOLLOW_PATH_TIGHT, and a route is walked with that
# (ControllerChoice.follow_controller_id, CHOOSING THE CONTROLLER).
FOLLOW_CONTROLLER_ID = "FollowPath"
FOLLOW_GOAL_CHECKER_ID = "general_goal_checker"
FOLLOW_STEP_M = 0.05
FOLLOW_MAX_POINTS = 2000
PLANNING_MAP_TOPIC = "/planning_map"
ROUTE_OPTIONS_MAX_BUDGET_S = 5.0
# THE LOCAL COSTMAP (the module doc). Both topics arrived every 0.6 s on
# rover-jetson (2026-11-24, load ~7 of 6 cores), so 1 s would leave 0.4 s for a
# late one; 1.5 s allows one missed publish.
LOCAL_COSTMAP_TOPIC = "/local_costmap/costmap"
LOCAL_COSTMAP_UPDATES_TOPIC = "/local_costmap/costmap_updates"
LOCAL_COSTMAP_MAX_AGE_S = 1.5
LOCAL_COSTMAP_UPDATES_KEEP = 8
# A failing decide tick says so at most this often: it runs 5 times a second.
TIGHT_ERROR_EVERY_S = 30.0
# An odom report older than this is no measure of whether the robot walks
# now: the tight-spot decider then counts it as not walking (unknown).
TIGHT_ODOM_FRESH_S = 1.0


def _xy(value) -> "tuple | None":
    if isinstance(value, list) and len(value) == 2 and all(_finite(v) for v in value):
        return float(value[0]), float(value[1])
    return None


def _parse_follow(value) -> "dict | str":
    if not isinstance(value, dict):
        return "follow must be an object"
    gid = _goal_id(value)
    if isinstance(gid, str):
        return gid
    points = value.get("points")
    if not isinstance(points, list) or not 2 <= len(points) <= FOLLOW_MAX_POINTS:
        return f"follow points must be a list of 2..{FOLLOW_MAX_POINTS} points"
    parsed = []
    for point in points:
        xy = _xy(point)
        if xy is None:
            return "follow points must be [x, y] pairs of finite numbers"
        parsed.append(xy)
    yaw = value.get("yaw")
    if yaw is not None and not _finite(yaw):
        return "follow yaw must be a finite number or null"
    out = {"points": parsed, "yaw": None if yaw is None else float(yaw)}
    if gid is not None:
        out["id"] = gid
    return {"follow": out}


def _parse_clear_costmaps(value) -> "dict | str":
    if not isinstance(value, dict):
        return "clear_costmaps must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "clear_costmaps needs an id"
    return {"clear_costmaps": {"id": rid}}


def _parse_stairs_obstacles(value) -> "dict | str":
    if not isinstance(value, dict):
        return "stairs_obstacles must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "stairs_obstacles needs an id"
    on = value.get("on")
    if type(on) is not bool:
        return "stairs_obstacles on must be true or false"
    return {"stairs_obstacles": {"id": rid, "on": on}}


def _parse_route_options(value) -> "dict | str":
    if not isinstance(value, dict):
        return "route_options must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "route_options needs an id"
    out = {"id": rid}
    for key, required in (("robot", True), ("goal", True), ("start", False), ("stuck_at", False)):
        raw = value.get(key)
        if raw is None and not required:
            out[key] = None
            continue
        xy = _xy(raw)
        if xy is None:
            return f"route_options {key} must be [x, y]" + ("" if required else " or null")
        out[key] = xy
    for key, low, high in (("block_m", 0.0, 3.0), ("inflate_m", 0.0, 1.0),
                           ("budget_s", 0.05, ROUTE_OPTIONS_MAX_BUDGET_S)):
        number = value.get(key)
        if not _finite(number) or not low <= number <= high:
            return f"route_options {key} must be a number in {low:g}..{high:g}"
        out[key] = float(number)
    static = value.get("static", False)
    if type(static) is not bool:
        return "route_options static must be true or false"
    if static:
        out["static"] = True
    return {"route_options": out}


def route_poses(points, final_yaw: "float | None", step_m: float = FOLLOW_STEP_M) -> list:
    """(x, y, yaw) every `step_m` along the polyline through `points`, each
    facing along its segment, the corners and the end kept exactly; the last
    faces `final_yaw`, or along the last segment. Zero-length segments are
    skipped. Humble's regulated pure pursuit finds its lookahead point among
    the path's poses without interpolating, so a sparse path would make it
    cut corners."""
    pts = [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]
    if len(pts) == 1:
        return [(pts[0][0], pts[0][1], 0.0 if final_yaw is None else final_yaw)]
    out = []
    heading = 0.0
    for (x1, y1), (x2, y2) in zip(pts, pts[1:], strict=False):
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        n = max(1, int(math.ceil(length / step_m)))
        out.extend((x1 + dx * k / n, y1 + dy * k / n, heading) for k in range(n))
    out.append((pts[-1][0], pts[-1][1], heading if final_yaw is None else final_yaw))
    return out


def clear_costmaps_result_line(request_id: int, ok: bool, reason: "str | None") -> dict:
    return {"clear_costmaps_result": {"id": request_id, "ok": bool(ok), "reason": reason}}


def clear_costmaps_job(request: dict, call) -> dict:
    """Clear every costmap in CLEAR_COSTMAP_SERVICES; `call(service)` returns
    None on success or why not. All are tried; the answer is ok only if all
    cleared."""
    failures = []
    for service in CLEAR_COSTMAP_SERVICES:
        try:
            why = call(service)
        except Exception as exc:  # noqa: BLE001 -- the parent must hear about it
            why = repr(exc)
        if why is not None:
            failures.append(f"{service}: {why}")
    return clear_costmaps_result_line(request["id"], not failures, "; ".join(failures) or None)


def stairs_obstacles_job(request: dict, set_param, set_bypass) -> dict:
    """STAIRS OBSTACLES: every layer of STAIRS_OBSTACLE_PARAMS to `on`, and
    the collision-monitor bypass to `not on` -- the bypass FIRST going off and
    LAST coming back, so the monitor is never skipped while a layer still
    sees. `set_param(node, name, value)` returns None (set), "absent" (the
    running config has no such layer) or why not; `set_bypass(flag)`. Every
    parameter is tried; ok only if none failed."""
    on = bool(request["on"])
    failures, absent = [], []
    if not on:
        set_bypass(True)
    for node, name in STAIRS_OBSTACLE_PARAMS:
        try:
            why = set_param(node, name, on)
        except Exception as exc:  # noqa: BLE001 -- the parent must hear about it
            why = repr(exc)
        if why == "absent":
            absent.append(f"{node}:{name}")
        elif why is not None:
            failures.append(f"{node} {name}: {why}")
    if on:
        set_bypass(False)
    return {"stairs_obstacles_result": {"id": request["id"], "on": on, "ok": not failures,
                                        "reason": "; ".join(failures) or None, "absent": absent}}


def route_options_result_line(request_id: int, result) -> dict:
    """The answer to one route_options: a route_options.OptionsResult."""
    import route_options  # numpy: never at module level (the bridge imports this file)

    return {"route_options_result": {
        "id": request_id,
        "routes": [route_options.option_body(r) for r in result.routes],
        "nearest": route_options.option_body(result.nearest),
        "back": route_options.option_body(result.back),
        "reason": result.reason,
        "notes": list(result.notes),
        "ms": int(round(result.elapsed_s * 1000)),
        "obstacle_source": result.obstacle_source,
        "opening": route_options.opening_body(result.opening),
    }}


def route_options_job(request: dict, grid, live=None, no_live_reason: "str | None" = None) -> dict:
    """Work out the other ways (OTHER WAYS) for one route_options line, on
    `grid` (a route_options.PlanGrid, or None before any /planning_map), with
    `live` (a route_options.LiveObstacles; THE LOCAL COSTMAP) or, without it,
    the disc and why there is none."""
    import route_options

    if request.get("static"):
        # A leg's door plan (0.0.43): the planning grid as the map has it --
        # no live obstacles, no stuck spot -- so a shut door is still "on" it.
        live, no_live_reason = None, None
    result = route_options.compute_options(
        grid, request["robot"], request["goal"], start=request["start"], stuck_at=request["stuck_at"],
        block_m=request["block_m"], inflate_m=request["inflate_m"], budget_s=request["budget_s"],
        live=live, no_live_reason=no_live_reason)
    return route_options_result_line(request["id"], result)


def local_costmap_age(arrived_at: "float | None", now: float) -> "tuple[float | None, str | None]":
    """(age, None) of the newest local costmap message when it is fresh enough
    to read the stuck spot from (THE LOCAL COSTMAP), else (age, why not)."""
    if arrived_at is None:
        return None, "no local costmap"
    age = now - arrived_at
    if age > LOCAL_COSTMAP_MAX_AGE_S:
        return age, f"local costmap {age:.1f} s old"
    return age, None


DOORWAY_MAX_POINTS = 64


def _parse_doorway(value) -> "dict | str":
    """THE DOORWAY (door prompts, 0.0.43)."""
    if not isinstance(value, dict):
        return "doorway must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "doorway needs an id"
    polygon = value.get("polygon")
    if not isinstance(polygon, list) or not 3 <= len(polygon) <= DOORWAY_MAX_POINTS:
        return f"doorway polygon must be 3..{DOORWAY_MAX_POINTS} [x, y] points"
    points = [_xy(p) for p in polygon]
    if any(p is None for p in points):
        return "doorway polygon must be [x, y] points"
    robot = _xy(value.get("robot"))
    if robot is None:
        return "doorway robot must be [x, y]"
    inflate = value.get("inflate_m")
    if not _finite(inflate) or not 0.0 <= inflate <= 1.0:
        return "doorway inflate_m must be a number in 0..1"
    return {"doorway": {"id": rid, "polygon": points, "robot": robot, "inflate_m": float(inflate)}}


def doorway_job(request: dict, live=None, no_live_reason: "str | None" = None) -> dict:
    """THE DOORWAY: whether the door polygon has a way through it, from the
    local costmap's lethal cells (route_options.doorway_state)."""
    import route_options  # numpy: never at module level (the bridge imports this file)

    state, reason = route_options.doorway_state(live, request["polygon"], request["robot"],
                                                request["inflate_m"], no_live_reason)
    return {"doorway_result": {"id": request["id"], "state": state, "reason": reason}}


# ---- STAIRS DETECTION (stairs detector, 2026-12-12) ----------------------------------------------

STAIR_LIDAR_TOPIC = "/livox/lidar"      # PointCloud2 while navigating (nav.launch.py: xfer_format 0)
STAIR_IMU_TOPIC = "/livox/imu"          # the lidar's own accelerometer, in g (guide 11: z ~0.99 at rest)
STAIR_DETECT_HZ = 2.0                   # frames run per second while asked; never while not
STAIR_DETECT_MAX_TIMEOUT_S = 30.0
STAIR_DIRECTIONS = ("up", "down")
STAIR_IMU_WINDOW_S = 0.5                # accelerometer samples averaged round each frame
STAIR_POSE_MAX_SKEW_S = 0.3             # a map pose further than this from the cloud's stamp is not used
STAIR_FRAME_MAX_AGE_S = 1.0             # a cloud older than this when picked up is skipped
# THE ODOMETRY FRAME (2026-12-14, PICT 2F-3F 12-13 23:11: the map localiser
# lost the robot on flight 1; the landing's line-up planned on odometry, and
# the detector, placing the robot by its map pose -- held and wrong, or none
# at the cloud's time -- confirmed nothing for flight 2). A request with
# "frame": "odom" carries "pose": where the caller says the robot stands, in
# the prior's own frame (the line-up's odometry from the last flight's end).
# The robot's pose is then odom -> base_link, never the map; the caller's
# pose is pinned to the first usable frame's odom pose (the robot stands still
# while it detects), the prior carried into odom through that pair, tracked
# there, and the answer carried back: edge_mid_map / heading_map_rad are in
# the REQUEST's frame either way. A prior placed by odometry can be a few
# tenths of a metre and several degrees out, so it agrees within these
# (inside the detector's own 1.2 m / 20 deg search window); outside them the
# detection is reported as disagreeing, as in the map frame.
STAIR_FRAMES = ("map", "odom")
STAIR_ODOM_ALONG_TOL_M = 0.5
STAIR_ODOM_LATERAL_TOL_M = 0.45
STAIR_ODOM_HEADING_TOL_DEG = 15.0


def stair_mount_config(env=None) -> dict:
    """The lidar's 3-D mount for the stairs detector, from the environment
    (the bridge's .env, inherited): STAIR_LIDAR_X_M / _Y_M (base_link), its
    HEIGHT above the floor the robot stands on (_HEIGHT_M), and its tilt
    (_PITCH_DEG nose-down, _ROLL_DEG). Defaults: the X1 backpack's Mid-360S as
    measured from its accelerometer in the 2026-12-11 bag. lidar_mount.py's
    mount is planar (Nav2's), so it cannot stand in. STAIR_DEPTH_TOPIC (a
    depth camera's PointCloud2, any frame TF knows) is off when empty."""
    env = os.environ if env is None else env

    def num(name: str, default: float) -> float:
        raw = env.get(name, "")
        try:
            value = float(raw) if raw.strip() else default
        except ValueError:
            return default
        return value if math.isfinite(value) else default

    return {"x": num("STAIR_LIDAR_X_M", 0.234), "y": num("STAIR_LIDAR_Y_M", 0.015),
            "height": num("STAIR_LIDAR_HEIGHT_M", 0.567),
            "pitch_deg": num("STAIR_LIDAR_PITCH_DEG", 20.49), "roll_deg": num("STAIR_LIDAR_ROLL_DEG", -1.59),
            "depth_topic": env.get("STAIR_DEPTH_TOPIC", "").strip() or None}


# The robot's own depth modules on the ROS graph (sensor_msgs; the 2026-11-20
# survey bag recorded exactly these): front camera2, rear camera3.
STAIR_CAMERA_TOPICS = {
    "front": {"depth": "/camera/camera2/image_depth", "info": "/camera/camera2/camera_info",
              "colour": "/camera/camera2/image_compressed"},
    "rear": {"depth": "/camera/camera3/image_depth", "info": "/camera/camera3/camera_info",
             "colour": "/camera/camera3/image_compressed"},
}
# Mount defaults: the FRONT module as the 11-20 replay measured it from the
# floor (0.29 m up, 12.4 deg nose down, 1.8 deg roll); its x is not measured
# (0.30 m, the replay's guess). The REAR module is not measured at all: the
# front's figures turned round (yaw 180 deg). Measure before trusting either
# (guide 23, "The robot's cameras").
STAIR_CAMERA_DEFAULTS = {
    "front": {"x": 0.30, "y": 0.0, "height": 0.29, "pitch_deg": 12.4, "roll_deg": 1.8, "yaw_deg": 0.0},
    "rear": {"x": -0.30, "y": 0.0, "height": 0.29, "pitch_deg": 12.4, "roll_deg": 0.0, "yaw_deg": 180.0},
}
STAIR_CAMERA_DEPTH_MAX_AGE_S = 0.5      # a depth frame older than this (by arrival) is not paired with a lidar frame


def stair_camera_config(env=None) -> list:
    """The robot's depth cameras the stairs detector may read, in preference
    order (front first), or [] -- the default, and then everything is as
    before cameras. On only when NAV_CAMERA_SOURCES (the one camera switch,
    off | robot | external | robot,external) names `robot`; STAIR_CAMERAS
    then picks which (front | rear | front,rear | off; default front). Each
    camera's mount: STAIR_CAMERA_<FRONT|REAR>_X_M, _Y_M, _HEIGHT_M (over the
    floor), _PITCH_DEG (nose down), _ROLL_DEG, _YAW_DEG. Plain dicts: numpy
    stays out of the bridge's import of this file."""
    env = os.environ if env is None else env
    sources = {p.strip().lower() for p in env.get("NAV_CAMERA_SOURCES", "").split(",")}
    if "robot" not in sources:
        return []
    wanted = [p.strip().lower() for p in (env.get("STAIR_CAMERAS", "") or "front").split(",")]
    out = []
    for name in ("front", "rear"):
        if name not in wanted:
            continue
        cfg = {"name": name, **STAIR_CAMERA_TOPICS[name]}
        for key, default in STAIR_CAMERA_DEFAULTS[name].items():
            unit = "M" if key in ("x", "y", "height") else "DEG"
            var = f"STAIR_CAMERA_{name.upper()}_{key.split('_')[0].upper()}_{unit}"
            raw = env.get(var, "")
            try:
                value = float(raw) if raw.strip() else default
            except ValueError:
                value = default
            cfg[key] = value if math.isfinite(value) else default
        out.append(cfg)
    return out


def stair_depth_camera(cfg: dict):
    """A stair_camera.DepthCamera from one stair_camera_config entry (numpy:
    called only once a request is running)."""
    import stair_camera
    import stair_detector as sd

    mount = sd.SensorMount(x=cfg["x"], y=cfg["y"], z=cfg["height"], roll=math.radians(cfg["roll_deg"]),
                           pitch=math.radians(cfg["pitch_deg"]), yaw=math.radians(cfg["yaw_deg"]))
    return stair_camera.DepthCamera(cfg["name"], mount,
                                    stair_camera.CameraIntrinsics(*stair_camera.FRONT_DEPTH_INTRINSICS_640))


def _parse_stair_prior(value) -> "dict | None | str":
    if value is None:
        return None
    if not isinstance(value, dict):
        return "detect_stairs prior must be an object or null"
    edge = _xy(value.get("edge_mid_map"))
    if edge is None:
        return "detect_stairs prior edge_mid_map must be [x, y]"
    heading = value.get("heading_map_rad")
    if not _finite(heading):
        return "detect_stairs prior heading_map_rad must be a number"
    out = {"edge_mid_map": edge, "heading_map_rad": float(heading)}
    for key, lo, hi in (("riser_m", 0.05, 0.40), ("tread_m", 0.10, 0.60), ("width_m", 0.2, 6.0)):
        v = value.get(key)
        if v is not None and (not _finite(v) or not lo <= v <= hi):
            return f"detect_stairs prior {key} must be a number in {lo:g}..{hi:g} or null"
        out[key] = None if v is None else float(v)
    steps = value.get("steps")
    if steps is not None and (type(steps) is not int or not 1 <= steps <= 200):
        return "detect_stairs prior steps must be a whole number 1..200 or null"
    out["steps"] = steps
    return out


def _parse_detect_stairs(value) -> "dict | str":
    """STAIRS DETECTION."""
    if not isinstance(value, dict):
        return "detect_stairs must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "detect_stairs needs an id"
    direction = value.get("direction")
    if direction not in STAIR_DIRECTIONS:
        return "detect_stairs direction must be up or down"
    timeout = value.get("timeout_s")
    if not _finite(timeout) or not 0.0 < timeout <= STAIR_DETECT_MAX_TIMEOUT_S:
        return f"detect_stairs timeout_s must be a number in 0..{STAIR_DETECT_MAX_TIMEOUT_S:g}"
    floor_z = value.get("floor_z_m")
    if floor_z is not None and not _finite(floor_z):
        return "detect_stairs floor_z_m must be a number or null"
    prior = _parse_stair_prior(value.get("prior"))
    if isinstance(prior, str):
        return prior
    frame = value.get("frame", "map")
    if frame not in STAIR_FRAMES:
        return "detect_stairs frame must be map or odom"
    out = {"id": rid, "direction": direction, "timeout_s": float(timeout),
           "floor_z_m": None if floor_z is None else float(floor_z), "prior": prior}
    if frame == "odom":
        # THE ODOMETRY FRAME: without the caller's pose nothing can be placed
        pose = value.get("pose")
        if not (isinstance(pose, list) and len(pose) == 3 and all(_finite(v) for v in pose)):
            return "detect_stairs in the odom frame needs pose [x, y, yaw] (the robot, in the prior's frame)"
        out["frame"] = "odom"
        out["pose"] = [float(v) for v in pose]
    return {"detect_stairs": out}


def detect_stairs_result_line(request_id: int, detection: "dict | None", reason: "str | None",
                              frames: int, ms: "float | None" = None) -> dict:
    """The line answering one detect_stairs (STAIRS DETECTION)."""
    return {"detect_stairs_result": {"id": request_id, "detection": detection,
                                     "reason": None if detection is not None else (reason or "not_seen"),
                                     "frames": int(frames), "ms": None if ms is None else round(float(ms), 1)}}


def _stair_heading_delta(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _stair_carry(pose, src, dst) -> "tuple[float, float, float]":
    """`pose`'s offset from anchor `src`, re-applied at anchor `dst` (another
    frame) -- THE ODOMETRY FRAME's prior in, and its answer out."""
    dx, dy = pose[0] - src[0], pose[1] - src[1]
    c, s = math.cos(-src[2]), math.sin(-src[2])
    fx, fy = c * dx - s * dy, s * dx + c * dy
    c2, s2 = math.cos(dst[2]), math.sin(dst[2])
    h = dst[2] + _stair_heading_delta(pose[2], src[2])
    return dst[0] + c2 * fx - s2 * fy, dst[1] + s2 * fx + c2 * fy, math.atan2(math.sin(h), math.cos(h))


def detect_frame_pause(done: bool, started: float, now: float, deadline: float) -> float:
    """How long the detect loop sleeps after a frame: the rest of the
    1 / STAIR_DETECT_HZ period, never past the deadline -- and nothing once
    the session is done. Until 2026-12-22 the confirming frame was followed
    by the whole pause before the answer went out: 0.5 s on every detection."""
    if done:
        return 0.0
    return max(0.0, min(1.0 / STAIR_DETECT_HZ - (now - started), deadline - now))


class StairSession:
    """One detect_stairs request: frames in, an answer out. Pure (numpy and
    stair_detector, imported lazily); the ROS half feeds it.

    Each frame is the raw lidar cloud (its own frame), the lidar's
    accelerometer average in g (None: assume the body level), the robot's
    map pose (x, y, yaw) at the cloud's stamp, and optionally a depth cloud
    already in base_link. The detector runs in the gravity-aligned body
    frame at the lidar's height (ground = minus the lidar's height: AMCL has
    no z, so the request's floor_z_m is logged, never used; a depth cloud's
    ground is found from its own floor points), the request's prior brought
    into it;
    detections the other way are dropped. A StairTracker in the MAP frame
    confirms after 3 consistent frames. The answer: the tracked staircase in
    the map frame, confirmed or not, or None with a reason."""

    def __init__(self, request: dict, mount_cfg: dict, now: float) -> None:
        import stair_detector as sd  # numpy: never at module level (the bridge imports this file)

        self._sd = sd
        self.request = request
        self.cfg = mount_cfg
        self.mount = sd.SensorMount(x=mount_cfg["x"], y=mount_cfg["y"], z=0.0,
                                    roll=math.radians(mount_cfg["roll_deg"]),
                                    pitch=math.radians(mount_cfg["pitch_deg"]))
        self.ground_z = -float(mount_cfg["height"])
        self.tracker = sd.StairTracker()
        self.deadline = now + request["timeout_s"]
        self.frames = 0
        self.ms = 0.0
        self._last_hit_at: "float | None" = None
        self._steps = 0
        self._source = "lidar"
        self._camera: "str | None" = None
        self._refused: "str | None" = None
        self.lidar_frames = 0
        self.camera_frames = 0               # frames with a depth cloud
        self.seen = {"lidar": 0, "depth": 0}  # frames each source saw the flight the asked way
        self.rgb_hints = 0
        self._rgb_heading: "float | None" = None   # the last RGB-only heading, body frame
        self.notes: "list[str]" = []         # fuse's notes, newest last (a few)
        self.skipped = 0
        self._skip_reason: "str | None" = None
        self.superseded = False
        # THE ODOMETRY FRAME: (the caller's pose, the robot's odom pose) once
        # the first usable frame has come; the map frame needs none.
        self.frame = request.get("frame", "map")
        self._anchor: "tuple | None" = None

    def skip(self, reason: str) -> None:
        """A frame that could not be used (no map pose at its stamp, ...)."""
        self.skipped += 1
        self._skip_reason = reason

    def _tracking_prior(self) -> "dict | None":
        """The request's prior in the frame the tracker runs in (the map, or
        odom through the anchor: THE ODOMETRY FRAME)."""
        p = self.request["prior"]
        if p is None or self.frame != "odom":
            return p
        x, y, h = _stair_carry((p["edge_mid_map"][0], p["edge_mid_map"][1], p["heading_map_rad"]), *self._anchor)
        return dict(p, edge_mid_map=(x, y), heading_map_rad=h)

    def _body_prior(self, pose):
        p = self._tracking_prior()
        if p is None:
            return None
        sd = self._sd
        ex, ey = sd._from_frame(pose, tuple(p["edge_mid_map"]))
        return sd.StairPrior(edge_xy=(ex, ey), heading_rad=sd._wrap(p["heading_map_rad"] - pose[2]),
                             riser_m=p.get("riser_m"), tread_m=p.get("tread_m"), width_m=p.get("width_m"),
                             direction=self.request["direction"])

    def body_roll_pitch(self, accel) -> "tuple[float, float] | None":
        """The body's roll and pitch from the lidar's accelerometer (for a
        depth cloud, which the lidar's levelling does not reach)."""
        if accel is None:
            return None
        sd = self._sd
        roll, pitch = sd.roll_pitch_from_accel(accel)
        r_world_body = sd.rotation_rpy(roll, pitch) @ self.mount.rotation().T
        return (math.atan2(r_world_body[2, 1], r_world_body[2, 2]),
                math.asin(max(-1.0, min(1.0, -r_world_body[2, 0]))))

    def add(self, points, accel, pose, captured_at: float, depth_body=None, depth_origin=None, *,
            depth_ground_z: "float | None" = None, rgb_gray=None, camera=None) -> None:
        """One frame. `points` (N, 3) in the lidar's frame, or None for a
        frame from the camera alone (no fresh lidar cloud); `depth_body`
        (M, 3) in base_link (not levelled), or None; `depth_origin` the depth
        camera's position there, or None; `depth_ground_z` the depth cloud's
        floor height when it is known (a robot camera's cloud is floor-
        referenced: 0), None to find it from the cloud's own points (a TF'd
        PointCloud2). `rgb_gray` a greyscale image from `camera` (a
        stair_camera.DepthCamera, also the name reported), or None."""
        import numpy as np

        sd = self._sd
        t0 = time.perf_counter()
        if self.frame == "odom" and self._anchor is None:
            # THE ODOMETRY FRAME: the caller's pose is where the robot stands now
            self._anchor = (tuple(self.request["pose"]), tuple(float(v) for v in pose))
        self.frames += 1
        rp = self.body_roll_pitch(accel) or (0.0, 0.0)
        prior = self._body_prior(pose)
        want = self.request["direction"]
        lidar = None
        if points is not None:
            self.lidar_frames += 1
            body = sd.lidar_cloud_to_body(np.asarray(points, float), self.mount, sensor_accel=accel)
            lidar = sd.detect_stairs(body, ground_z=self.ground_z, prior=prior, sensor_xy=(self.mount.x, self.mount.y))
            lidar = lidar if lidar is not None and lidar.direction == want else None
        depth = None
        if depth_body is not None and len(depth_body):
            import stair_camera

            self.camera_frames += 1
            r_level = sd._level_body_rotation(sd.rotation_rpy(*rp))
            levelled = np.asarray(depth_body, float) @ r_level.T
            cam = (0.0, 0.0, None) if depth_origin is None else tuple(r_level @ np.asarray(depth_origin, float))
            # The camera's parameters: up flights need their risers seen
            # face-on, and a drop's under-floor returns must be in the
            # camera's line of sight
            depth = sd.detect_stairs(levelled, ground_z=depth_ground_z, prior=prior, sensor_xy=(cam[0], cam[1]),
                                     sensor_z=cam[2], params=stair_camera.DEPTH_DETECTOR_PARAMS)
            depth = depth if depth is not None and depth.direction == want else None
        hint = None
        if rgb_gray is not None and camera is not None:
            import stair_camera

            try:
                hint = stair_camera.rgb_hint_for(rgb_gray, camera, body_roll_pitch=rp)
            except Exception:  # noqa: BLE001 -- RGB is never required
                hint = None
            if hint is not None:
                self.rgb_hints += 1
        for name, d in (("lidar", lidar), ("depth", depth)):
            if d is not None:
                self.seen[name] += 1
        if depth_body is None and hint is None:
            det, source = lidar, "lidar"
        else:
            import stair_camera

            fused = stair_camera.fuse(lidar, depth, hint, prior)
            det, source = fused.detection, fused.source
            if fused.note and (not self.notes or self.notes[-1] != fused.note):
                self.notes = (self.notes + [fused.note])[-3:]
            if det is None and source == "rgb":
                self._rgb_heading = hint.heading_rad   # a heading, never a position: not tracked
                source = "lidar"
        if det is not None and not (math.isfinite(det.riser_m) and math.isfinite(det.tread_m)):
            # a bare drop edge: where, but not what step -- the step can only
            # come from the prior, and all of it must
            self._refused = ("drop edge seen, no step measured (no prior)" if self.request["prior"] is None
                             else "drop edge seen, the prior has no riser_m and tread_m")
            det = None
        prev = self.tracker.current
        prev_hits = None if prev is None else prev.hits
        cur = self.tracker.update(det, pose)
        if det is not None and cur is not None and (cur is not prev or cur.hits != prev_hits):
            self._last_hit_at = captured_at
            self._steps = det.steps_seen
            self._source = source
            self._camera = camera.name if source == "depth" and camera is not None else None
        self.ms += (time.perf_counter() - t0) * 1000.0

    def summary(self) -> str:
        """What each source saw, for the log."""
        out = f"lidar {self.seen['lidar']}/{self.lidar_frames}"
        if self.camera_frames or self.rgb_hints:
            out += f", depth {self.seen['depth']}/{self.camera_frames}, rgb hints {self.rgb_hints}"
        if self.notes:
            out += "; " + "; ".join(self.notes)
        return out

    def done(self, now: float) -> bool:
        cur = self.tracker.current
        return now >= self.deadline or (cur is not None and cur.confirmed)

    def answer(self, now: float) -> "tuple[dict | None, str | None]":
        """(detection dict, None) or (None, reason)."""
        sd = self._sd
        cur = self.tracker.current
        if cur is None:
            if self.frames == 0:
                return None, self._skip_reason or "no_lidar"
            reason = self._refused or "not_seen"
            if self._rgb_heading is not None:
                # RGB alone: a heading, reported, never a detection
                reason += (f"; rgb edges only, ascent heading {math.degrees(self._rgb_heading):+.0f} deg "
                           f"in the body frame (mod 180, no position)")
            return None, reason
        if not (math.isfinite(cur.riser_m) and math.isfinite(cur.tread_m)):
            return None, "no step measured"
        edge, heading = cur.edge_xy, cur.heading_rad
        tol = {}
        if self.frame == "odom":
            # THE ODOMETRY FRAME: back into the request's frame, judged as odometry
            x, y, heading = _stair_carry((edge[0], edge[1], heading), self._anchor[1], self._anchor[0])
            edge = (x, y)
            tol = {"along_tol": STAIR_ODOM_ALONG_TOL_M, "lateral_tol": STAIR_ODOM_LATERAL_TOL_M,
                   "heading_tol_deg": STAIR_ODOM_HEADING_TOL_DEG}
        offset = None
        p = self.request["prior"]
        if p is not None:
            mp = sd.StairPrior(edge_xy=tuple(p["edge_mid_map"]), heading_rad=p["heading_map_rad"],
                               riser_m=p.get("riser_m"))
            o = sd._prior_offset(edge, heading, cur.riser_m, mp, **tol)
            offset = {"along_m": round(o.along_m, 3), "lateral_m": round(o.lateral_m, 3),
                      "heading_deg": round(o.heading_deg, 2), "agrees": bool(o.agrees), "reason": o.reason}
        width = cur.width_m if math.isfinite(cur.width_m) else None
        return {"confirmed": bool(cur.confirmed), "direction": cur.direction,
                "edge_mid_map": [round(edge[0], 3), round(edge[1], 3)],
                "heading_map_rad": round(sd._wrap(heading), 4),
                "width_m": None if width is None else round(width, 3),
                "riser_m": round(cur.riser_m, 4), "tread_m": round(cur.tread_m, 4),
                "steps_seen": int(self._steps), "confidence": round(float(cur.confidence), 3),
                "source": self._source, "camera": self._camera, "prior_offset": offset,
                "age_s": round(max(0.0, now - (self._last_hit_at if self._last_hit_at is not None else now)), 2)}, None

    def result_line(self, now: float) -> dict:
        detection, reason = self.answer(now)
        return detect_stairs_result_line(self.request["id"], detection, reason, self.frames, self.ms)


def stair_accel_g(samples) -> "list | None":
    """The mean of (ax, ay, az) samples, in g: the Livox driver reports g,
    other IMUs m/s^2 -- a mean over 3 g is taken to be m/s^2 and scaled.
    None for no samples or a body that was moving (stair_detector's rule)."""
    import numpy as np
    import stair_detector as sd

    if not samples:
        return None
    a = np.asarray(samples, float).reshape(-1, 3)
    if float(np.linalg.norm(a.mean(axis=0))) > 3.0:
        a = a / 9.80665
    mean = sd.average_accel(a, g=1.0, max_dev=0.15)
    return None if mean is None else [float(v) for v in mean]


def _parse_plan_length(value) -> "dict | str":
    if not isinstance(value, dict):
        return "plan_length must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "plan_length needs an id"
    goal = _xy(value.get("goal"))
    if goal is None:
        return "plan_length goal must be [x, y]"
    start = value.get("start")
    if start is not None:
        start = _xy(start)
        if start is None:
            return "plan_length start must be [x, y] or null"
    return {"plan_length": {"id": rid, "goal": goal, "start": start}}


def plan_length_result_line(request_id: int, length_m: "float | None", source: "str | None",
                            reason: "str | None") -> dict:
    """The line answering one plan_length (PLAN LENGTH)."""
    return {"plan_length_result": {
        "id": request_id, "length_m": None if length_m is None else round(float(length_m), 2),
        "source": source if length_m is not None else None, "reason": None if length_m is not None else reason}}


def path_length_m(points) -> "float | None":
    """The length of a polyline of (x, y), or None for fewer than one point."""
    if not points:
        return None
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:], strict=False))


def plan_length_grid_job(request: dict, grid, robot: "tuple | None") -> dict:
    """PLAN LENGTH's static fallback: the planning grid's A* from the
    request's start, or from `robot`, to its goal."""
    import route_options  # numpy: never at module level (the bridge imports this file)

    origin = request.get("start") or robot
    if origin is None:
        return plan_length_result_line(request["id"], None, None, "no_pose")
    result = route_options.compute_options(grid, origin, request["goal"], block_m=0.0,
                                           budget_s=PLAN_LENGTH_GRID_BUDGET_S)
    if result.routes:
        return plan_length_result_line(request["id"], result.routes[0].length_m, "grid", None)
    return plan_length_result_line(request["id"], None, None, result.reason or "no_route")


def _parse_load_map(value) -> "dict | str":
    if not isinstance(value, dict):
        return "load_map must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "load_map needs an id"
    kind = value.get("map")
    if kind not in LOAD_MAP_SERVICES:
        return "load_map map must be one of " + ", ".join(sorted(LOAD_MAP_SERVICES))
    yaml_path = value.get("yaml")
    # Absolute, in the device's (POSIX) sense: the parent always sends one.
    if not isinstance(yaml_path, str) or not yaml_path.startswith("/"):
        return "load_map yaml must be an absolute path"
    out = {"id": rid, "map": kind, "yaml": yaml_path}
    for key in ("nav2", "obstacle_cloud"):
        setting = value.get(key, "")
        if not isinstance(setting, str):
            return f"load_map {key} must be a string"
        out[key] = setting
    return {"load_map": out}


def parse_command_line(line: str) -> "dict | str":
    """The command on this line, or the reason it is refused. Never raises.

    A malformed line from the parent must not kill the child in the middle of a
    goal. Exactly one command per line (the module docstring's stdin list).
    """
    try:
        obj = json.loads(line)
    except (ValueError, RecursionError):  # deeply nested input is refused, not fatal
        return "not json"
    if not isinstance(obj, dict):
        return "not an object"
    if len(obj) != 1:
        return ("exactly one of goal, cancel, skip_wait, initial_pose, locate_check, load_map, "
                "follow, clear_costmaps, stairs_obstacles, route_options, plan_length, doorway, "
                "detect_stairs, find, set_floor per line")
    key, value = next(iter(obj.items()))
    if key == "cancel":
        return {"cancel": True} if value is True else "cancel must be true"
    if key == "skip_wait":
        return {"skip_wait": True} if value is True else "skip_wait must be true"
    if key == "goal":
        pose = _with_id(value, _pose_fields(value, need_yaw=False))
        return pose if isinstance(pose, str) else {"goal": pose}
    if key == "initial_pose":
        pose = _with_id(value, _pose_fields(value, need_yaw=True))
        if isinstance(pose, str):
            return pose
        restore = value.get("restore", False)
        if type(restore) is not bool:
            return "restore must be true or false"
        if restore:
            pose["restore"] = True
        return {"initial_pose": pose}
    if key == "locate_check":
        if not isinstance(value, dict):
            return "locate_check must be an object"
        rid = _goal_id(value)
        if rid is None:
            return "locate_check needs an id"
        return rid if isinstance(rid, str) else {"locate_check": {"id": rid}}
    if key == "load_map":
        return _parse_load_map(value)
    if key == "follow":
        return _parse_follow(value)
    if key == "clear_costmaps":
        return _parse_clear_costmaps(value)
    if key == "stairs_obstacles":
        return _parse_stairs_obstacles(value)
    if key == "route_options":
        return _parse_route_options(value)
    if key == "plan_length":
        return _parse_plan_length(value)
    if key == "doorway":
        return _parse_doorway(value)
    if key == "detect_stairs":
        return _parse_detect_stairs(value)
    if key == "find":
        return _parse_find(value)
    if key == "set_floor":
        return _parse_set_floor(value)
    return f"unknown command {key!r}"


def load_map_result_line(request_id: int, kind: str, ok: bool, url: "str | None",
                         result: "int | None", reason: "str | None",
                         converted: "int | None" = None) -> dict:
    """The line answering one load_map (LOADING A MAP)."""
    return {"load_map_result": {"id": request_id, "map": kind, "ok": bool(ok), "url": url,
                                "result": result, "converted": converted, "reason": reason}}


def _nav_stack_modules():
    """nav_stack's launch_checks and unknown_as_occupied: the installed package
    when nav_ws is sourced, else the repo's own copy beside robot_bridge/ (the
    relay child runs under ros2_python.sh, which sources ROS 2 but not nav_ws).
    Both are pure Python + numpy + PyYAML, which ROS 2's Python has."""
    try:
        from nav_stack import launch_checks, unknown_as_occupied
    except ImportError:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "nav_stack"))
        from nav_stack import launch_checks, unknown_as_occupied
    return launch_checks, unknown_as_occupied


def nav_cache_dir() -> str:
    """nav.launch.py's _cache_dir(): where it writes the served planning grid."""
    return os.environ.get("ROVERHUB_NAV_CACHE") or os.path.join(
        os.path.expanduser("~"), ".cache", "roverhub", "nav_stack")


def serve_planning_map(yaml_path: str, nav2: str, obstacle_cloud: str,
                       cache_dir: "str | None" = None) -> "tuple[str, int | None]":
    """(the yaml planning_map_server is to load, unknown cells converted or
    None) -- nav.launch.py's _serve_planning_map, by the same functions into
    the same cache directory. Empty settings are the launch file's defaults
    (nav2 true, obstacle_cloud auto). Raises ValueError / OSError when the grid
    cannot be served faithfully, as the launch refuses to start then."""
    launch_checks, unknown_as_occupied = _nav_stack_modules()
    out_dir = os.path.join(cache_dir or nav_cache_dir(), "planning_map")
    converted = {"n": None}

    def convert(path: str) -> str:
        served = unknown_as_occupied.serve_unknown_as_occupied(path, out_dir)
        converted["n"] = served.converted
        return served.yaml_path

    url = launch_checks.planning_map_to_serve(nav2 or "true", obstacle_cloud or "auto", yaml_path, convert)
    return url, converted["n"]


def load_map_job(request: dict, call, serve=serve_planning_map) -> dict:
    """Run one load_map (LOADING A MAP) and return its answer line. `call(
    service, url)` asks the map server and returns (LoadMap result code or
    None, reason or None); `serve` makes the planning grid's served yaml.
    Never raises: every failure is an answer with ok false and the reason."""
    rid, kind = request["id"], request["map"]
    service = LOAD_MAP_SERVICES[kind]
    url, converted = request["yaml"], None
    if kind == "planning":
        try:
            url, converted = serve(request["yaml"], request.get("nav2", ""), request.get("obstacle_cloud", ""))
        except Exception as exc:  # noqa: BLE001 -- answered, never fatal
            return load_map_result_line(rid, kind, False, None, None,
                                        f"cannot serve the planning grid {request['yaml']}: {exc}")
    try:
        code, reason = call(service, url)
    except Exception as exc:  # noqa: BLE001
        code, reason = None, f"{service} failed: {exc!r}"
    if code is None:
        return load_map_result_line(rid, kind, False, url, None, reason or f"{service} gave no answer", converted)
    if code != 0:
        words = LOAD_MAP_RESULTS.get(code, f"result {code}")
        return load_map_result_line(rid, kind, False, url, code, f"{service} refused {url}: {words}", converted)
    return load_map_result_line(rid, kind, True, url, 0, None, converted)


def clamp_cmd_vel(vx: float, vy: float, wz: float, max_speed: float) -> "tuple[float, float, float]":
    """Cap the linear speed at `max_speed`, scaling the vector, not each axis.

    Clamping axes independently turns a diagonal into a different heading, so
    (vx, vy) is scaled as one vector and its direction survives. wz is rad/s,
    not part of the linear magnitude, and passes through. A non-finite axis
    becomes 0.0: NaN must never reach the robot.
    """
    vx = vx if math.isfinite(vx) else 0.0
    vy = vy if math.isfinite(vy) else 0.0
    wz = wz if math.isfinite(wz) else 0.0
    if max_speed <= 0:
        return 0.0, 0.0, wz
    speed = math.hypot(vx, vy)
    if speed > max_speed:
        scale = max_speed / speed
        vx, vy = vx * scale, vy * scale
    return vx, vy, wz


class OdomAverager:
    """The `odom` lines from /odom twists: one per 1/hz, the mean of the
    finite samples since the last. Touched only by the /odom callback."""

    def __init__(self, hz: float = ODOM_REPORT_HZ) -> None:
        # A tenth early rather than a whole sample late: at 44 Hz in, two
        # samples span exactly 1/22 s, and a strict wait for the full period
        # held every other report for a third sample (~15 Hz out, not 22).
        self._period = 0.9 / hz
        self._last: "float | None" = None
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0

    def add(self, vx: float, vy: float, wz: float, now: float) -> "dict | None":
        """Take one twist (body frame) at `now` (time.monotonic()); the line
        to emit when a report is due, else None. A non-finite twist is
        dropped: averaged in, one NaN would poison the whole report."""
        if not all(math.isfinite(v) for v in (vx, vy, wz)):
            return None
        self._sum[0] += vx
        self._sum[1] += vy
        self._sum[2] += wz
        self._n += 1
        if self._last is not None and now - self._last < self._period:
            return None
        n = self._n
        line = {"odom": {"vx": self._sum[0] / n, "vy": self._sum[1] / n,
                         "wz": self._sum[2] / n, "n": n, "t": now}}
        self._last = now
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0
        return line


def yaw_to_quaternion(yaw: float) -> "tuple[float, float, float, float]":
    """(x, y, z, w) of a rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Yaw of a quaternion, the standard ZYX extraction."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pose_report(px, py, qx, qy, qz, qw, covariance, t: float) -> dict:
    """The `pose` line for one /amcl_pose sample."""
    return {
        "x": float(px),
        "y": float(py),
        "yaw": quaternion_to_yaw(qx, qy, qz, qw),
        "cov_xy": float(max(covariance[COV_X], covariance[COV_Y])),
        "cov_yaw": float(covariance[COV_YAW]),
        "t": t,
    }


def pose_from_transform(translation, rotation) -> "tuple[float, float, float]":
    """(x, y, yaw) of a map -> base_link transform.

    `translation` is (x, y, z) -- base_link's origin in the map frame; z is
    ignored, the map is a plane. `rotation` is the (x, y, z, w) quaternion.
    """
    qx, qy, qz, qw = rotation
    return float(translation[0]), float(translation[1]), float(quaternion_to_yaw(qx, qy, qz, qw))


def transform_is_fresh(stamp_s: float, now_s: float, max_age_s: float = TF_POSE_MAX_AGE_S) -> bool:
    """Whether a transform stamped `stamp_s` is current at `now_s` (both on
    this host's clock, seconds).

    A lookup at the latest available time stamps the result with the latest
    time every link in the chain shares. map -> odom is AMCL's, post-dated by
    its transform_tolerance, so the bound is odom -> base_link (odom_tf, 200 Hz,
    restamped with this host's clock): fresh while both are alive. If AMCL
    stops, its last map -> odom stops covering `now` once its post-dating runs
    out and the stamp starts to age. A stamp further in the future than
    `max_age_s` means clocks that disagree -- not evidence of anything -- and
    an all-static chain stamps 0; neither is fresh.
    """
    if not (math.isfinite(stamp_s) and math.isfinite(now_s)):
        return False
    return -max_age_s <= now_s - stamp_s <= max_age_s


def tf_pose_report(translation, rotation, stamp_s: float, now_s: float, covariance, t: float) -> "dict | None":
    """The `pose` line for one TF lookup of map -> base_link, or None when
    there is nothing honest to say.

    `covariance` is (cov_xy, cov_yaw) of the last /amcl_pose, or None before
    any has arrived. None means no line: a transform AMCL has never vouched for
    with a pose of its own must not read as localised. A stale or non-finite
    transform gives no line either, and the bridge's pose simply ages.
    """
    if covariance is None or not transform_is_fresh(stamp_s, now_s):
        return None
    x, y, yaw = pose_from_transform(translation, rotation)
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return None
    return {"x": x, "y": y, "yaw": yaw, "cov_xy": float(covariance[0]),
            "cov_yaw": float(covariance[1]), "t": t}


def scan_report(last_seen: dict, now: float) -> dict:
    """The `scans` line: each SCAN_TOPICS source's age at `now`, in seconds.

    `last_seen` maps a source name to the time.monotonic() its last message
    arrived. A source with no entry has never been heard and reads null, and so
    does a non-finite time: the bridge must never be handed an age it could
    compare as fresh. Names outside SCAN_TOPICS are not reported.
    """
    report = {}
    for name in SCAN_TOPICS:
        seen = last_seen.get(name)
        age = None if seen is None else now - seen
        report[name] = age if age is not None and math.isfinite(age) else None
    report["t"] = now
    return report


def scan_feed_line(ranges, angle_min: float, angle_increment: float, range_min: float,
                   range_max: float, translation, rotation, t: float,
                   max_points: int = SCAN_FEED_MAX_POINTS) -> "dict | None":
    """The `scan` line for one LaserScan, its points moved into the map frame,
    or None when there is nothing honest to send.

    `translation` (x, y, z) and `rotation` (x, y, z, w) are the map <- scan
    frame transform: the scan frame's origin and orientation in the map. The
    full rotation is applied, not just its yaw, so a frame that is not quite
    level still lands its points where they are; z is dropped, the map is a
    plane. Valid ranges are scan_locate.scan_points's -- the same points the
    matcher reads -- and every k-th of them is kept, k the smallest that
    leaves at most `max_points`, so the outline thins evenly instead of
    losing one side. A transform or a stamp that is not finite, or a rotation
    of zero length, gives None.

    numpy (through scan_locate) is imported here, never at module level: the
    bridge imports this module for its constants.
    """
    import numpy as np

    import scan_locate

    values = (*translation[:2], *rotation, t)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return None
    qx, qy, qz, qw = (float(v) for v in rotation)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    # The rotation matrix's top two rows, the only ones a point with z = 0
    # and a planar answer need.
    r00, r01 = 1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw)
    r10, r11 = 2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz)
    tx, ty = float(translation[0]), float(translation[1])

    local = scan_locate.scan_points(ranges, angle_min, angle_increment, range_min, range_max)
    if max_points <= 0:
        local = local[:0]
    elif len(local) > max_points:
        local = local[::-(-len(local) // max_points)]  # every k-th, k = ceil(n / max)
    xs = r00 * local[:, 0] + r01 * local[:, 1] + tx
    ys = r10 * local[:, 0] + r11 * local[:, 1] + ty
    points = np.round(np.stack([xs, ys], axis=1), 2)
    # A huge range times a finite matrix is still finite; this is for a range
    # that overflowed -- no point that is not finite may leave this process.
    points = points[np.all(np.isfinite(points), axis=1)]
    yaw = quaternion_to_yaw(qx, qy, qz, qw)
    return {"scan": {"t": float(t), "pose": [round(tx, 3), round(ty, 3), round(yaw, 4)],
                     "points": points.tolist()}}


def _planar_pose(translation, rotation) -> "tuple | None":
    """(x, y, yaw, r00, r01, r10, r11) of a transform (translation x, y, z;
    rotation x, y, z, w): its planar pose and the top-left 2x2 of its full
    rotation, or None for one that is not finite or a rotation of zero length."""
    values = (*translation[:2], *rotation)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return None
    qx, qy, qz, qw = (float(v) for v in rotation)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return (float(translation[0]), float(translation[1]), quaternion_to_yaw(qx, qy, qz, qw),
            1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),
            2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz))


def local_scan_line(ranges, angle_min: float, angle_increment: float, range_min: float, range_max: float,
                    translation, rotation, base_translation, base_rotation, t: float, age_s: float,
                    max_points: int = LOCAL_SCAN_MAX_POINTS, reach_m: float = LOCAL_SCAN_REACH_M) -> "dict | None":
    """The `local_scan` line for one LaserScan (THE LOCAL SCAN), its points in
    the ODOM frame, or None when there is nothing honest to send.

    `translation` / `rotation` are odom <- scan frame, `base_translation` /
    `base_rotation` odom <- base_link, both at the scan's stamp. The points
    are scan_locate.scan_points's valid ranges, only those within `reach_m`
    of the lidar (the line-up looks a few metres round the robot, and the cap
    must not be spent on far walls), then every k-th so at most `max_points`
    remain, rounded to the centimetre. `age_s` is how long ago the scan
    arrived in this process, so the bridge can add it to its own receipt age.
    A transform, stamp or age that is not finite gives None.

    numpy is imported here (through scan_locate), never at module level."""
    import numpy as np

    import scan_locate

    lidar = _planar_pose(translation, rotation)
    base = _planar_pose(base_translation, base_rotation)
    if lidar is None or base is None or not all(isinstance(v, (int, float)) and math.isfinite(v)
                                                for v in (t, age_s)):
        return None
    tx, ty, yaw, r00, r01, r10, r11 = lidar
    local = scan_locate.scan_points(ranges, angle_min, angle_increment, range_min, range_max)
    if len(local):
        local = local[np.hypot(local[:, 0], local[:, 1]) <= reach_m]
    if max_points <= 0:
        local = local[:0]
    elif len(local) > max_points:
        local = local[::-(-len(local) // max_points)]  # every k-th, k = ceil(n / max)
    xs = r00 * local[:, 0] + r01 * local[:, 1] + tx
    ys = r10 * local[:, 0] + r11 * local[:, 1] + ty
    points = np.round(np.stack([xs, ys], axis=1), 2)
    points = points[np.all(np.isfinite(points), axis=1)]
    bx, by, byaw = base[:3]
    return {"local_scan": {"t": float(t), "frame": ODOM_FRAME,
                           "pose": [round(tx, 3), round(ty, 3), round(yaw, 4)],
                           "base": [round(bx, 3), round(by, 3), round(byaw, 4)],
                           "age_s": round(max(0.0, float(age_s)), 3), "points": points.tolist()}}


# --- the planned path (THE PLANNED PATH in the module doc) ---------------------


def transform_planar(points, translation, rotation) -> "list | None":
    """(x, y) points moved by the transform (translation x, y, z; rotation
    x, y, z, w) -- the full rotation's top two rows, as scan_feed_line does,
    z dropped. None for a transform that is not finite or a rotation of zero
    length."""
    values = (*translation[:2], *rotation)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return None
    qx, qy, qz, qw = (float(v) for v in rotation)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    r00, r01 = 1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw)
    r10, r11 = 2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz)
    tx, ty = float(translation[0]), float(translation[1])
    return [(r00 * x + r01 * y + tx, r10 * x + r11 * y + ty) for x, y in points]


def _finite_points(points) -> list:
    return [(float(x), float(y)) for x, y in points if math.isfinite(x) and math.isfinite(y)]


def path_length(points) -> float:
    """The length of the polyline through `points` (non-finite ones skipped)."""
    pts = _finite_points(points)
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:], strict=False))


def _segment_distance_sq(p, a, b) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    seg = dx * dx + dy * dy
    if seg == 0.0:
        u = 0.0
    else:
        u = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg))
    ex, ey = a[0] + u * dx - p[0], a[1] + u * dy - p[1]
    return ex * ex + ey * ey


def douglas_peucker(points, tolerance_m: float) -> list:
    """The points Douglas-Peucker keeps at `tolerance_m`, ends always kept.
    Iterative, so a long plan cannot hit the recursion limit; distance is to
    the segment, not its line, so a route that doubles back keeps its turn."""
    n = len(points)
    if n <= 2:
        return list(points)
    keep = [False] * n
    keep[0] = keep[-1] = True
    tol_sq = tolerance_m * tolerance_m
    stack = [(0, n - 1)]
    while stack:
        i, j = stack.pop()
        worst, at = -1.0, -1
        for k in range(i + 1, j):
            d = _segment_distance_sq(points[k], points[i], points[j])
            if d > worst:
                worst, at = d, k
        if at >= 0 and worst > tol_sq:
            keep[at] = True
            stack.append((i, at))
            stack.append((at, j))
    return [p for p, kept in zip(points, keep, strict=True) if kept]


def thin_path(points, tolerance_m: float = NAV_PATH_TOLERANCE_M,
              max_points: int = NAV_PATH_MAX_POINTS) -> list:
    """The plan as the console draws it: non-finite points dropped, thinned by
    Douglas-Peucker at `tolerance_m` -- raised by half until at most
    `max_points` remain -- rounded to the centimetre, with a point the
    rounding made equal to the one before it dropped. A route is thinned
    harder rather than cut."""
    pts = _finite_points(points)
    tolerance = max(tolerance_m, 1e-6)
    while True:
        rounded: list = []
        for x, y in douglas_peucker(pts, tolerance):
            point = (round(x, 2), round(y, 2))
            if not rounded or rounded[-1] != point:
                rounded.append(point)
        if len(rounded) <= max_points:
            return rounded
        if tolerance > 1e6:  # only a max_points under 2 can get here
            return rounded[:max(max_points, 0)]
        tolerance *= 1.5


def nav_path_line(goal_id: "int | None", t: float, points, length_m: "float | None",
                  failed: bool) -> dict:
    """The `nav_path` line: `points` already thinned (thin_path)."""
    body = {"t": float(t), "points": [[x, y] for x, y in points],
            "length_m": None if length_m is None else round(float(length_m), 2),
            "failed": bool(failed)}
    if goal_id is not None:
        body["goal"] = goal_id
    return {"nav_path": body}


class PathFeed:
    """THE PLANNED PATH's bookkeeping, apart from ROS so it can be tested.

    `begin` when a goal is sent; /plan's raw bytes go to `on_plan` and the
    planner's status array to `on_status`; the timer asks `due(now)` and,
    with whatever it made of the raw plan, `line(...)`. Latest wins: a plan
    replaced before the timer took it is never deserialised. Thread-safe:
    the stdin thread begins goals, executor threads do the rest."""

    def __init__(self, hz: float = NAV_PATH_HZ, keepalive_s: float = NAV_PATH_KEEPALIVE_S) -> None:
        self._lock = threading.Lock()
        self._min_interval = 1.0 / hz
        self._keepalive_s = keepalive_s
        self._gen = 0
        self._live = False
        # The relay's own pre-plans (CHOOSING A NULL YAW), newest last: their
        # attempts are not the goal's. Kept across goals -- a pre-plan still
        # running when the next goal begins is stamped after it -- and bounded.
        self._ignored: list = []
        self._reset(None, 0.0)

    def _reset(self, goal_id: "int | None", since_s: float) -> None:
        self._goal = goal_id
        self._since = since_s      # ROS time, s: when the goal was sent
        self._raw = None           # the newest /plan not yet taken
        self._failed = False
        self._aborted = None       # the attempt that last set `failed`
        self._points: list = []    # the last plan sent, thinned
        self._length: "float | None" = None
        self._dirty = False
        self._sent_at: "float | None" = None

    def begin(self, goal_id: "int | None", since_s: float) -> None:
        """A goal was sent at ROS time `since_s`: everything before is the
        previous goal's."""
        with self._lock:
            self._gen += 1
            self._live = True
            self._reset(goal_id, since_s)

    def set_route(self, points, length_m: "float | None") -> None:
        """A chosen route is walked (WALKING A CHOSEN ROUTE): it is the goal's
        path, sent as soon as the rate allows and then kept alive like a plan.
        Call right after begin()."""
        with self._lock:
            if not self._live:
                return
            self._points, self._length = list(points), length_m
            self._failed = False
            self._dirty = True
            self._raw = None

    def on_plan(self, raw) -> None:
        with self._lock:
            if not self._live:
                return
            self._raw = raw
            self._failed = False
            self._dirty = True

    def ignore(self, key) -> None:
        """Leave the planner attempt `key` (its goal id's uuid bytes, as
        on_status gets them) out of every status array from now on: the
        relay's own pre-plan, which is not one of the goal's attempts. Call
        BEFORE its request is sent, so no array can carry it first."""
        with self._lock:
            if key not in self._ignored:
                self._ignored.append(key)
                del self._ignored[:-PREPLAN_IGNORE_MAX]

    def on_status(self, attempts) -> None:
        """The planner's status array, as (uuid key, stamp s, status) per
        attempt. The newest attempt ABORTED, and stamped after the goal was
        sent, sets `failed` -- once per attempt, so a re-sent array cannot set
        it again after a /plan cleared it. Attempts passed to `ignore` (the
        relay's pre-plans) are not the goal's and are left out first."""
        with self._lock:
            ignored = list(self._ignored)
        newest = None
        for key, stamp_s, status in attempts:
            if key in ignored:
                continue
            if isinstance(stamp_s, (int, float)) and math.isfinite(stamp_s) and (
                    newest is None or stamp_s > newest[1]):
                newest = (key, stamp_s, status)
        with self._lock:
            if not self._live or newest is None or newest[1] < self._since:
                return
            if newest[2] == STATUS_ABORTED and newest[0] != self._aborted:
                self._aborted = newest[0]
                if not self._failed:
                    self._failed = True
                    self._dirty = True

    def due(self, now: float) -> "tuple | None":
        """(generation, raw plan or None, since_s) when a line may go out at
        `now` (monotonic): something new, or the keepalive -- and never
        within 1 / hz of the last line."""
        with self._lock:
            if not self._live:
                return None
            if self._sent_at is not None and now - self._sent_at < self._min_interval:
                return None
            if self._dirty:
                raw, self._raw, self._dirty = self._raw, None, False
                return self._gen, raw, self._since
            if self._sent_at is not None and now - self._sent_at >= self._keepalive_s:
                return self._gen, None, self._since
            return None

    def line(self, gen: int, plan: "tuple | None", t: float, now: float) -> "dict | None":
        """The line to send for `due`'s generation: `plan` is (thinned
        points, length) of a new plan, or None to send the last one again.
        None when the goal was replaced meanwhile, or there is nothing to say
        yet (no plan and no failure)."""
        with self._lock:
            if not self._live or gen != self._gen:
                return None
            if plan is not None:
                self._points, self._length = list(plan[0]), plan[1]
            if not self._points and not self._failed:
                return None
            self._sent_at = now
            return nav_path_line(self._goal, t, self._points, self._length, self._failed)


def goal_yaw(yaw: "float | None", goal_x: float, goal_y: float, pose: "tuple[float, float] | None") -> float:
    """The yaw to send with a goal.

    An explicit yaw is kept. A null yaw means the operator did not care which way
    the robot ends up facing, and NavigateToPose always carries an orientation,
    so it faces the way it was travelling: the yaw of the vector from the latest
    AMCL position to the goal. With no pose yet, or the robot already on the
    goal, there is no direction and the answer is 0.0.
    """
    if yaw is not None:
        return yaw
    if pose is None:
        return 0.0
    dx, dy = goal_x - pose[0], goal_y - pose[1]
    if dx == 0.0 and dy == 0.0:
        return 0.0
    return math.atan2(dy, dx)


def arrival_yaw(points, back_m: float = ARRIVAL_YAW_BACK_M,
                min_m: float = ARRIVAL_YAW_MIN_M) -> "float | None":
    """The direction a planned path arrives in: from the point `back_m` before
    its end, measured along the path (interpolated between its points), to its
    last point. A path shorter than `back_m` is read from its first point.
    None when that stretch is under `min_m` -- an empty path, one point, or a
    goal the robot is all but on -- and then there is no direction to read.
    Non-finite points are left out."""
    pts = _finite_points(points)
    if len(pts) < 2:
        return None
    end = pts[-1]
    anchor = pts[0]
    walked = 0.0
    for i in range(len(pts) - 1, 0, -1):
        b, a = pts[i], pts[i - 1]
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if walked + seg >= back_m:
            u = (back_m - walked) / seg  # seg > 0 here: walked < back_m
            anchor = (b[0] + u * (a[0] - b[0]), b[1] + u * (a[1] - b[1]))
            break
        walked += seg
    dx, dy = end[0] - anchor[0], end[1] - anchor[1]
    if math.hypot(dx, dy) < min_m:
        return None
    return math.atan2(dy, dx)


def angle_between_deg(a: float, b: float) -> float:
    """The unsigned angle between two yaws, in degrees, 0..180."""
    return abs(math.degrees(_wrap(a - b)))


def choose_goal_yaw(goal_x: float, goal_y: float, pose: "tuple[float, float] | None",
                    path_points, why: str) -> "tuple[float, str, str]":
    """A null-yaw goal's yaw (CHOOSING A NULL YAW): (yaw, source, note).

    `path_points` is the pre-plan's path in the map frame, or None when there
    is none -- and `why` then says why not ("timeout", "rejected", "aborted",
    "no_server", ...). The path's arrival direction (arrival_yaw) is used
    when it has one, source "path"; otherwise the bearing from `pose` to the
    goal (goal_yaw), source "bearing". `note` is the one line logged for the
    goal: which was used and, when both exist, the angle between them."""
    bearing = goal_yaw(None, goal_x, goal_y, pose)
    path_yaw = arrival_yaw(path_points) if path_points is not None else None
    if path_yaw is not None:
        note = (f"yaw from the plan's end {math.degrees(path_yaw):.1f} deg "
                f"(bearing {math.degrees(bearing):.1f} deg, "
                f"{angle_between_deg(path_yaw, bearing):.1f} deg apart)")
        if pose is None:
            note += " -- no pose yet for the bearing"
        return path_yaw, "path", note
    if path_points is not None:
        why = "path too short"
    return bearing, "bearing", f"yaw from the bearing {math.degrees(bearing):.1f} deg (no plan: {why})"


class PrePlanGate:
    """One null-yaw goal's wait for its pre-plan, apart from ROS so it can be
    tested (CHOOSING A NULL YAW).

    Settled exactly once, by whichever comes first: the plan's result, the
    planner refusing or failing it, PREPLAN_TIMEOUT_S, a newer goal, or a
    cancel. `settle` answers what the goal does now -- "send" it, "cancel" it
    (a cancel arrived while it waited: it is never sent) or "drop" it (a newer
    goal superseded it: it is never sent and says nothing) -- or None to a
    second caller. Call it under the lock supersede_previous_goal takes, and
    send under the same lock: a goal line read in between would otherwise
    begin a newer goal that this stale one then preempts in Nav2.

    `attach` stores the planner goal's handle; after settling, `handle_to_cancel`
    hands it back unless the plan finished (a planner still working on a goal
    nobody waits for would hold up the navigator's first plan)."""

    def __init__(self, tracker: "GoalTracker", token: int) -> None:
        self._lock = threading.Lock()
        self._tracker = tracker
        self._token = token
        self._settled = False
        self._planned = False
        self._handle = None

    @property
    def token(self) -> int:
        return self._token

    def settled(self) -> bool:
        with self._lock:
            return self._settled

    def settle(self, planned: bool = False) -> "str | None":
        with self._lock:
            if self._settled:
                return None
            self._settled = True
            self._planned = planned
        if not self._tracker.is_current(self._token):
            return "drop"
        if self._tracker.cancel_requested(self._token):
            return "cancel"
        return "send"

    def attach(self, handle) -> bool:
        """Keep the planner's handle. False when the gate has already settled
        without its plan: the caller cancels that planner goal then."""
        with self._lock:
            if self._settled:
                return False
            self._handle = handle
            return True

    def handle_to_cancel(self):
        """After settling: the planner goal to cancel, or None."""
        with self._lock:
            if not self._settled or self._planned:
                return None
            handle, self._handle = self._handle, None
            return handle


def goal_state_for_status(status: int) -> str:
    """The wire word for a finished goal's action_msgs GoalStatus.

    Anything that is not succeeded or canceled is reported aborted: a result
    callback only runs once the goal is over, and the parent must hear a
    terminal word rather than silence.
    """
    if status == STATUS_SUCCEEDED:
        return "succeeded"
    if status == STATUS_CANCELED:
        return "canceled"
    return "aborted"


# nav_stack speed_cap's topic (nav2_quad.yaml speed_cap.speed_limit_topic).
SPEED_LIMIT_TOPIC = "/speed_limit"


def speed_limit_line(value, percentage) -> "dict | None":
    """The `speed_limit` line for one nav2_msgs/SpeedLimit, or None for a
    value that is not a finite number."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(value):
        return None
    return {"speed_limit": {"value": value, "percentage": bool(percentage)}}


def goal_state_line(word: str, goal_id: "int | None") -> dict:
    """The goal_state line for the goal the parent numbered `goal_id`."""
    line = {"goal_state": word}
    if goal_id is not None:
        line["goal"] = goal_id
    return line


class GoalTracker:
    """Which goal's callbacks still matter.

    A new goal preempts the old one in Nav2, and the old one then finishes
    `aborted`. Reporting that would tell the parent its *current* goal aborted,
    so callbacks carry the token `begin` returned and speak only while it is
    current. Thread-safe: callbacks run on the executor, commands on stdin's.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._counter = 0
        self._active = None
        self._cancel = False

    def begin(self) -> int:
        with self._lock:
            self._counter += 1
            self._active = self._counter
            self._cancel = False
            return self._active

    def end(self, token: int) -> None:
        with self._lock:
            if self._active == token:
                self._active = None

    def active(self) -> "int | None":
        with self._lock:
            return self._active

    def is_current(self, token: int) -> bool:
        with self._lock:
            return self._active == token

    def request_cancel(self) -> None:
        """Remember a cancel that arrived before the goal was accepted."""
        with self._lock:
            self._cancel = True

    def cancel_requested(self, token: int) -> bool:
        with self._lock:
            return self._active == token and self._cancel


def supersede_previous_goal(tracker: GoalTracker, state: dict, lock) -> int:
    """Start a new goal's token, ending the previous goal in Nav2 (final
    review M2). Returns the new token.

    Called on every goal line BEFORE the new goal is sent. Nav2 preempts the
    old goal when it accepts a new one -- but a replacement it rejects, or that
    never reaches it (the action server is down), would leave the old goal
    walking with its handle unreachable: the parent has already let go of it,
    and NAV_CANCEL finds no current goal to cancel. So the previous active
    handle is cancelled here; a previous goal still in flight stops being
    current, and on_goal_response cancels it the moment Nav2 accepts it.
    """
    # The token and the handle change together, under the lock claim_accepted_goal
    # takes: otherwise a goal accepted between the two could store its handle
    # after the pop -- current in Nav2, untracked here.
    with lock:
        token = tracker.begin()
        previous, state["handle"] = state["handle"], None
    if previous is not None:
        previous.cancel_goal_async()
    return token


def claim_accepted_goal(tracker: GoalTracker, state: dict, lock, token: int, handle) -> bool:
    """Store an accepted goal's handle if its goal is still the current one.

    Returns True when it was stored. A goal superseded while its request was in
    flight is cancelled instead: Nav2 accepted a goal nobody wants now. The
    check and the store share supersede_previous_goal's lock, so a new goal
    line cannot slip between them.
    """
    with lock:
        current = tracker.is_current(token)
        if current:
            state["handle"] = handle
    if not current:
        handle.cancel_goal_async()
    return current


# --- localising (LOCALISING in the module doc) ----------------------------------

# How close map -> base_link must come to a reseeded pose for the reseed to
# count as applied: scan_locate's own "same pose" tolerance.
SETTLE_DIST_M = 0.15
SETTLE_YAW_DEG = 5.0


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def poses_agree(a, b, dist_m: float = SETTLE_DIST_M, yaw_deg: float = SETTLE_YAW_DEG) -> bool:
    """Whether two (x, y, yaw) poses are the same pose, within tolerance."""
    return (math.hypot(a[0] - b[0], a[1] - b[1]) <= dist_m
            and abs(_wrap(a[2] - b[2])) <= math.radians(yaw_deg))


def _xyz(pose) -> dict:
    return {"x": float(pose[0]), "y": float(pose[1]), "yaw": float(pose[2])}


def _fit(fit) -> "float | None":
    return None if fit is None else float(fit)


def initial_pose_result_line(request_id: "int | None", matched: bool, reason: "str | None",
                             pose, fit, scans: int = 0, published: bool = True) -> dict:
    """The line answering one initial_pose: the pose that was published.
    `scans` is how many were combined into the points matched. A restore
    that published nothing says `"published": false` (and `pose` is the
    saved pose it did not publish); every other line leaves the key out,
    exactly as before restores existed."""
    body = {"id": request_id, "matched": bool(matched), "reason": reason,
            **_xyz(pose), "fit": _fit(fit), "scans": int(scans)}
    if not published:
        body["published"] = False
    return {"initial_pose_result": body}


def locate_result_line(request_id: int, outcome: str, reason: "str | None", pose, previous,
                       fit, settled: bool = False, scans: int = 0) -> dict:
    """The line answering one locate_check. `pose` is where the robot is now
    believed to be, `previous` where AMCL had it before; either may be None
    when there was no pose to check."""
    body = {"id": request_id, "outcome": outcome, "reason": reason}
    body.update(_xyz(pose) if pose is not None else {"x": None, "y": None, "yaw": None})
    body["from"] = None if previous is None else _xyz(previous)
    body["fit"] = _fit(fit)
    body["settled"] = bool(settled)
    body["scans"] = int(scans)
    return {"locate_result": body}


class ScanSet:
    """The points a check matches (scan_locate.combine_scans's, in the newest
    scan's frame), when the newest of the scans in them arrived
    (time.monotonic()), how many scans they came from, and `mount`: that
    frame's (x, y, yaw) in base_link from TF (THE LIDAR'S MOUNT), None when
    TF could not say -- and then nothing is matched. Never defaulted to the
    identity: the caller must say where the lidar is."""

    __slots__ = ("points", "arrived", "used", "mount")

    def __init__(self, points, arrived: float, used: int, mount=None) -> None:
        self.points, self.arrived, self.used = points, arrived, used
        self.mount = mount_or_none(mount)


class ScanRing:
    """The recent raw /scan messages, each with the time.monotonic() it
    arrived (COMBINING SCANS in the module doc). Fed by the /scan callback,
    read by the worker: thread-safe. Never deserialises: what is in a scan is
    the reader's business."""

    def __init__(self, keep_s: float = SCAN_RING_S, most: int = SCAN_RING_MAX) -> None:
        import collections

        self._lock = threading.Lock()
        self._keep_s = keep_s
        self._entries = collections.deque(maxlen=most)  # (raw, arrived), oldest first

    def add(self, raw, arrived: float) -> None:
        with self._lock:
            self._entries.append((raw, arrived))
            while self._entries and arrived - self._entries[0][1] > self._keep_s:
                self._entries.popleft()

    def pick(self, since: "float | None", now: float) -> list:
        """The scans to combine for a check at `now`, oldest first, newest
        last; [] when the newest is missing or older than SCAN_MAX_AGE_S.

        `since` is when the robot's current still spell began (None when it
        is not known to be still). Every scan that arrived inside it, if it
        has lasted COMBINE_MIN_STILL_S; otherwise the newest alone -- as is
        the newest when it arrived before the spell began: it was taken
        moving, and nothing taken since can be put beside it.
        """
        with self._lock:
            entries = list(self._entries)
        if not entries or now - entries[-1][1] > SCAN_MAX_AGE_S:
            return []
        newest = entries[-1]
        if since is None or now - since < COMBINE_MIN_STILL_S or newest[1] < since:
            return [newest]
        return [entry for entry in entries if entry[1] >= since and now - entry[1] <= self._keep_s]


class Localiser:
    """Set position's match and the pre-walk check, without ROS.

    Everything it touches comes in as a callable, so the tests run it over the
    recorded office scans and fakes, and main() wires the same object to
    rclpy. `locate` is the scan_locate module, passed in so that importing
    this file never imports numpy (the bridge imports it for its constants).
    Its methods run on the worker thread, one at a time.

      scan()          -> ScanSet of the scans since the robot last stopped
                         (COMBINING SCANS), None if none or too old
      locate_map()    -> scan_locate.LocateMap, None before /map
      believed()      -> AMCL's (x, y, yaw) of base_link now, from TF; None
                         if it has none
      publish(pose, covariance)   /initialpose, a base_link pose
      goal_active()   -> whether this child holds a Nav2 goal
      settled(pose)   -> waits (bounded) for TF to show base_link at `pose`;
                         True if it did
      emit(line)

    Every pose in and out is base_link's; scan_locate is handed and answers
    the scan frame's, through the ScanSet's mount (THE LIDAR'S MOUNT).
    """

    def __init__(self, locate, scan, locate_map, believed, publish, goal_active, settled, emit):
        self._locate = locate
        self._scan = scan
        self._locate_map = locate_map
        self._believed = believed
        self._publish = publish
        self._goal_active = goal_active
        self._settled = settled
        self._emit = emit

    def _evidence(self):
        """(scan, locate map, refused): what a match would be made from, and
        whether it must be refused because TF cannot say where the lidar is
        -- only when there is a scan AND a map, i.e. when a match would
        otherwise be made. Without either, scan_locate answers "no_scan" /
        "no_map" without matching, exactly as before the mount existed."""
        scan, lmap = self._scan(), self._locate_map()
        refused = scan is not None and lmap is not None and scan.mount is None
        return scan, lmap, refused

    def place(self, request: dict) -> None:
        """initial_pose: publish the scan's clear match, or the operator's pose.

        Both are base_link poses: the operator's is moved into the scan frame
        to search from, and a match -- the scan frame's -- back into base_link
        before it is published (THE LIDAR'S MOUNT).

        A `restore` request (RESTORING A SAVED POSE) is placed the same way,
        except that without evidence to match against nothing is published
        at all, and the answer says `"published": false`."""
        operator = (request["x"], request["y"], request["yaw"])
        restore = request.get("restore") is True
        used = 0
        placement = None  # (matched, reason, pose, fit), None: unavailable
        try:
            scan, lmap, refused = self._evidence()
            used = 0 if scan is None else scan.used
            if refused:
                outcome = ("restoring nothing" if restore
                           else "placing the operator's pose unmatched")
                self._emit({"error": f"scan match refused ({MOUNT_MISSING}): TF has no base_link -> "
                                     f"scan frame transform, so a match could not be placed as base_link; "
                                     f"{outcome}"})
            elif scan is None or lmap is None:
                found = self._locate.decide_placement(lmap, None if scan is None else scan.points, operator)
                placement = (False, found.reason, operator, found.fit)
            else:
                found = self._locate.decide_placement(lmap, scan.points, scan_from_base(operator, scan.mount))
                if found.matched:
                    placement = (True, None, base_from_scan(found.pose, scan.mount), found.fit)
                else:
                    placement = (False, found.reason, operator, found.fit)
        except Exception as exc:  # noqa: BLE001 -- the operator's pose still goes out
            self._emit({"error": f"scan match failed: {exc!r}"})
            placement = None
        if restore and (placement is None or (not placement[0] and placement[1] in RESTORE_NO_EVIDENCE)):
            # A saved pose nothing could check: AMCL is left without one.
            reason = "unavailable" if placement is None else placement[1]
            fit = None if placement is None else placement[3]
            self._emit(initial_pose_result_line(request.get("id"), False, reason, operator, fit, used,
                                                published=False))
            return
        if placement is not None and placement[0]:
            pose, cov = placement[2], MATCHED_COV
        else:
            pose, cov = operator, OPERATOR_COV
        self._publish(pose, cov)
        if placement is None:
            line = initial_pose_result_line(request.get("id"), False, "unavailable", operator, None, used)
        else:
            matched, reason, _, fit = placement
            line = initial_pose_result_line(request.get("id"), matched, reason, pose, fit, used)
        self._emit(line)

    def check(self, request: dict) -> None:
        """locate_check: confirm AMCL's pose, reseed it, or say it is lost.
        AMCL's base_link pose is judged as the scan frame's it implies, and a
        reseed is moved back into base_link before it is published or
        reported (THE LIDAR'S MOUNT)."""
        rid = request["id"]
        believed = self._believed()
        if believed is None:
            self._emit(locate_result_line(rid, "unavailable", "no_pose", None, None, None))
            return
        used = 0
        try:
            scan, lmap, refused = self._evidence()
            used = 0 if scan is None else scan.used
            if refused:
                self._emit(locate_result_line(rid, "unavailable", MOUNT_MISSING, believed, believed, None,
                                              scans=used))
                return
            if scan is None or lmap is None:
                check = self._locate.decide_check(lmap, None if scan is None else scan.points, believed)
                pose = check.pose  # "unavailable": nothing was matched, `believed` itself
            else:
                check = self._locate.decide_check(lmap, scan.points, scan_from_base(believed, scan.mount))
                pose = base_from_scan(check.pose, scan.mount)
        except Exception as exc:  # noqa: BLE001 -- the bridge must hear an answer
            self._emit({"error": f"scan match failed: {exc!r}"})
            self._emit(locate_result_line(rid, "unavailable", "error", believed, believed, None, scans=used))
            return
        if check.outcome != "reseeded":
            # Not moved: report AMCL's own pose, not its round trip through
            # the scan frame.
            self._emit(locate_result_line(rid, check.outcome, check.reason, believed, believed, check.fit,
                                          scans=used))
            return
        if self._goal_active():
            # The backstop (module doc): never move AMCL's pose under a walk.
            self._emit(locate_result_line(rid, "unavailable", "goal_active", believed, believed, None,
                                          scans=used))
            return
        self._publish(pose, MATCHED_COV)
        settled = self._settled(pose)
        self._emit(locate_result_line(rid, "reseeded", None, pose, believed, check.fit, settled,
                                      scans=used))


# --- idle re-localising (IDLE RE-LOCALISING in the module doc) -------------------


class StillWindow:
    """Whether the robot is standing still, and since when, from the odom
    reports (OdomAverager's lines). Fed by the /odom callback, read by the
    idle tick and the worker: thread-safe."""

    def __init__(self, max_v: float = IDLE_STILL_V_MPS, max_w: float = IDLE_STILL_W_RADPS,
                 max_gap_s: float = IDLE_ODOM_MAX_GAP_S) -> None:
        self._lock = threading.Lock()
        self._max_v, self._max_w, self._max_gap_s = max_v, max_w, max_gap_s
        self._since: "float | None" = None  # the first report of the current still spell
        self._last: "float | None" = None   # the latest report, still or not

    def add(self, vx: float, vy: float, wz: float, now: float) -> None:
        """One odom report at `now` (time.monotonic()). A moving or non-finite
        report ends the spell; a still one after a gap starts a new one."""
        values = (vx, vy, wz)
        still = (all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
                 and math.hypot(vx, vy) < self._max_v and abs(wz) < self._max_w)
        with self._lock:
            gap = self._last is None or now - self._last > self._max_gap_s
            self._last = now
            if not still:
                self._since = None
            elif self._since is None or gap:
                self._since = now

    def since(self, now: float) -> "float | None":
        """When the current still spell began, or None when the robot is not
        known to be still: moving, or no report within max_gap_s of `now`."""
        with self._lock:
            if self._since is None or self._last is None or now - self._last > self._max_gap_s:
                return None
            return self._since


def idle_relocalise_line(outcome: str, reason: "str | None", believed, pose, fit, fit_before,
                         oks: int, scans: int = 0) -> dict:
    """The line for one idle check that did something or found a problem.
    `pose` is the reseed's (None otherwise); moved_m / turned_deg are its
    distance and signed turn from `believed`, AMCL's pose when it was found;
    `scans` how many scans were combined into the points matched."""
    moved_m = turned_deg = None
    if pose is not None and believed is not None:
        moved_m = math.hypot(pose[0] - believed[0], pose[1] - believed[1])
        turned_deg = math.degrees(_wrap(pose[2] - believed[2]))
    body = {"outcome": outcome, "reason": reason, "moved_m": moved_m, "turned_deg": turned_deg,
            "fit": _fit(fit), "fit_before": _fit(fit_before), "oks": int(oks)}
    body.update(_xyz(pose) if pose is not None else {"x": None, "y": None, "yaw": None})
    body["scans"] = int(scans)
    return {"idle_relocalise": body}


class IdleRelocaliser:
    """The pre-walk check, asked by the child itself while the robot stands
    still (IDLE RE-LOCALISING in the module doc). Without ROS, like Localiser:

      scan(since)     -> ScanSet of the scans that arrived inside the still
                         spell that began at `since`, combined (COMBINING
                         SCANS); None if none, or the newest is older than
                         SCAN_MAX_AGE_S
      scan_arrived()  -> time.monotonic() the newest scan arrived, None if none
                         (no deserialising: the tick reads it twice a second)
      locate_map(), believed(), publish(pose, covariance), goal_active(), emit
                      as Localiser's: base_link poses in and out, the scan
                      frame's only inside scan_locate (THE LIDAR'S MOUNT)
      still_since(now) -> StillWindow.since
      others_waiting() -> jobs queued on the worker and not yet started
      commit_lock     the lock a goal's token is taken under
                      (supersede_previous_goal's), held while the last
                      confirmation and the publish happen, so a goal cannot
                      begin between them

    `tick` runs on a timer and only ever submits; `check` runs on the worker.
    Each touches only its own bookkeeping, so they share no state but the
    callables' own.
    """

    def __init__(self, locate, scan, scan_arrived, locate_map, believed, publish, goal_active,
                 still_since, others_waiting, commit_lock, emit, clock=time.monotonic) -> None:
        self._locate = locate
        self._scan = scan
        self._scan_arrived = scan_arrived
        self._locate_map = locate_map
        self._believed = believed
        self._publish = publish
        self._goal_active = goal_active
        self._still_since = still_since
        self._others_waiting = others_waiting
        self._commit_lock = commit_lock
        self._emit = emit
        self._clock = clock
        # The tick's: when it last submitted a check, and in which still spell.
        self._last_at: "float | None" = None
        self._last_spell: "float | None" = None
        # The worker's: quiet "ok" checks since the last line sent, and how
        # many scans the current check combined.
        self._oks = 0
        self._used = 0

    def blocked(self, now: "float | None" = None) -> "str | None":
        """Why no idle check may start now, or None when one may (bar the
        worker being busy, which only submitting can tell atomically)."""
        return self._eligibility(self._clock() if now is None else now)[0]

    def _eligibility(self, now: float) -> "tuple[str | None, float | None]":
        # Cheapest first; the TF lookup last.
        if self._goal_active():
            return "goal_active", None
        since = self._still_since(now)
        if since is None:
            return "not_still", None
        if now - since < IDLE_STILL_S:
            return "settling", since
        if self._last_at is not None:
            if now - self._last_at < IDLE_RECHECK_S:
                return "too_soon", since
            if since == self._last_spell and now - self._last_at < IDLE_SAME_STILL_RECHECK_S:
                return "checked", since
        if self._locate_map() is None:
            return "no_map", since
        arrived = self._scan_arrived()
        # The scan must be fresh AND from inside the still spell: one in
        # flight as the robot stopped was taken somewhere else.
        if arrived is None or now - arrived > SCAN_MAX_AGE_S or arrived < since:
            return "no_scan", since
        if self._believed() is None:
            return "no_pose", since
        return None, since

    def tick(self, submit_if_idle, now: "float | None" = None) -> "str | None":
        """Submit a check if one is due and the worker is idle. Returns why
        not, or None when one was submitted. A busy worker skips the tick
        rather than queue: a placement or a pre-walk check must never wait
        behind this, nor this run between the bridge's check and its goal."""
        now = self._clock() if now is None else now
        why, since = self._eligibility(now)
        if why is not None:
            return why
        if not submit_if_idle("idle_relocalise", self.check, since):
            return "busy"
        self._last_at, self._last_spell = now, since
        return None

    def _interrupted(self, since: float) -> "str | None":
        """Why a result found in still spell `since` may no longer be used."""
        if self._goal_active():
            return "goal_active"
        if self._still_since(self._clock()) != since:
            return "moved"
        if self._others_waiting():
            return "superseded"
        return None

    def check(self, since: float) -> None:
        """Match the scan against AMCL's pose; publish a clear correction."""
        # Something changed between the tick and the worker starting: nothing
        # was done, so nothing is said; the next tick decides afresh.
        if self._interrupted(since) is not None:
            return
        lmap, believed, scan = self._locate_map(), self._believed(), self._scan(since)
        # The newest scan must be from inside the spell (ScanRing.pick falls
        # back to a newest from before it, which the pre-walk check may use
        # and this check never does).
        if lmap is None or believed is None or scan is None or scan.arrived < since:
            return
        points, self._used = scan.points, scan.used
        if scan.mount is None:
            # TF cannot say where the lidar is on the robot: a match could not
            # be turned into a base_link pose, so none is made (THE LIDAR'S MOUNT).
            self._say("unavailable", MOUNT_MISSING, believed, None, None, None)
            return
        # AMCL's base_link pose, as the scan frame's it implies: what the
        # scan is matched and scored at.
        believed_scan = scan_from_base(believed, scan.mount)
        check = self._locate.decide_check(lmap, points, believed_scan)
        if check.outcome == "ok":
            self._oks += 1
            return
        if check.outcome == "reseeded":
            fit_before = self._locate.score_pose(lmap, points, believed_scan)[0]
            pose = base_from_scan(check.pose, scan.mount)
            with self._commit_lock:
                why = self._interrupted(since)
                if why is None:
                    self._publish(pose, MATCHED_COV)
            if why is not None:
                # The robot moved, a goal began or a placement / pre-walk
                # check is waiting: the match describes a moment that is over.
                self._say("dropped", why, believed, pose, check.fit, fit_before)
                return
            self._say("reseeded", None, believed, pose, check.fit, fit_before)
            return
        # "lost" (nothing fits clearly: the pre-walk check would refuse a
        # walk) or "unavailable" (too few scan points): never published.
        fit_before = check.fit if check.outcome == "lost" else None
        self._say(check.outcome, check.reason, believed, None, check.fit, fit_before)

    def _say(self, outcome, reason, believed, pose, fit, fit_before) -> None:
        self._emit(idle_relocalise_line(outcome, reason, believed, pose, fit, fit_before, self._oks,
                                        self._used))
        self._oks = 0


# --- the walk check (WALK CHECK in the module doc) --------------------------------


def map_odom_jump(before, after, base_in_odom) -> "tuple[float, float]":
    """(metres, |degrees|) the robot moved in the map because map -> odom
    changed from `before` to `after`, with base_link at `base_in_odom`.

    map -> base_link is map -> odom times odom -> base_link. Over any
    interval, the part of its change odometry explains is the change in
    odom -> base_link; what is left is AMCL moving map -> odom. So that
    change, applied where the robot stands now, is exactly the jump
    odometry does not explain."""
    was, now = compose(before, base_in_odom), compose(after, base_in_odom)
    return (math.hypot(now[0] - was[0], now[1] - was[1]),
            abs(math.degrees(_wrap(after[2] - before[2]))))


def _rounded(value, digits: int):
    return None if value is None else round(float(value), digits)


def walk_check_line(goal_id: "int | None", outcome: str, reason: "str | None", result=None,
                    jump=None, scan_age_s: "float | None" = None, t: float = 0.0,
                    pose_from: "str | None" = None) -> dict:
    """The line for one walk check. `result` is scan_locate.WalkCheck (None
    unless checked); `jump` is (metres, degrees, seconds) since the previous
    check of this goal, None when there was nothing to measure it against;
    `pose_from` is where the scan's pose came from (WALK_POSE_SOURCES), None
    when no pose was read."""
    body = {"goal": goal_id, "outcome": outcome, "reason": reason}
    if result is None:
        body.update({"fit": None, "best_fit": None, "score": None, "best_score": None,
                     "offset_m": None, "offset_deg": None})
    else:
        body.update({"fit": _rounded(result.fit, 3), "best_fit": _rounded(result.best_fit, 3),
                     "score": _rounded(result.score, 4), "best_score": _rounded(result.best_score, 4),
                     "offset_m": _rounded(result.offset_m, 3), "offset_deg": _rounded(result.offset_deg, 2)})
    jm, jd, js = (None, None, None) if jump is None else jump
    body.update({"jump_m": _rounded(jm, 3), "jump_deg": _rounded(jd, 2), "jump_s": _rounded(js, 3),
                 "scan_age_s": _rounded(scan_age_s, 3), "pose_from": pose_from, "t": t})
    return {"walk_check": body}


def pose_at_scan(stamped, latest, scan_stamp_s: float,
                 max_skew_s: float = WALK_LATEST_MAX_SKEW_S) -> "tuple[object, str | None]":
    """(pose, source) of the scan frame in the map for a walk check:
    (pose, "stamped") from TF at the scan's own stamp; failing that,
    (pose, "latest") from the latest transform when its stamp is within
    `max_skew_s` of the scan's (WALK_LATEST_MAX_SKEW_S says why that is
    safe); else (None, None).

      stamped() -> (x, y, yaw) at the scan's stamp, or None
      latest()  -> ((x, y, yaw), stamp in seconds) of the latest, or None
    """
    pose = stamped()
    if pose is not None:
        return pose, "stamped"
    found = latest()
    if found is None:
        return None, None
    pose, stamp_s = found
    if not (math.isfinite(stamp_s) and math.isfinite(scan_stamp_s)):
        return None, None
    if abs(stamp_s - scan_stamp_s) <= max_skew_s:
        return pose, "latest"
    return None, None


class WalkScan:
    """The newest scan for a walk check: its points in its own frame
    (gridded, scan_locate.combine_scans), when it arrived (time.monotonic()),
    and AMCL's pose of its frame in the map (pose_at_scan): at its stamp
    (`source` "stamped"), or the latest transform within
    WALK_LATEST_MAX_SKEW_S of it ("latest"); None (and source None) when
    neither -- walking at 0.5 m/s, a transform 0.2 s off is 0.1 m off.
    `pose` is the SCAN frame's, through TF. `mount` is that frame's
    (x, y, yaw) in base_link from TF, None when TF could not say (THE
    LIDAR'S MOUNT): the offset is then not measured."""

    __slots__ = ("points", "arrived", "pose", "source", "mount")

    def __init__(self, points, arrived: float, pose, source: "str | None" = "stamped",
                 mount=None) -> None:
        self.points, self.arrived, self.pose = points, arrived, pose
        self.source = source if pose is not None else None
        self.mount = mount_or_none(mount)


def walk_check_in_base(result, scan_pose, mount):
    """scan_locate.WalkCheck `result`, found for the scan frame at
    `scan_pose`, with its best pose and offset moved to base_link (THE
    LIDAR'S MOUNT). The fits and scores are the scan's and do not change;
    the heading offset is the same in either frame. The distance is not: a
    best fit turned by d_theta about the lidar is base_link displaced by the
    chord 2 |mount| sin(d_theta / 2), and the reverse -- so the bridge's
    limit is measured where the robot is."""
    import dataclasses

    believed = base_from_scan(scan_pose, mount)
    best = base_from_scan(result.best_pose, mount)
    offset_m = math.hypot(best[0] - believed[0], best[1] - believed[1])
    return dataclasses.replace(result, best_pose=best, offset_m=offset_m)


class WalkMonitor:
    """The walk check, without ROS (WALK CHECK in the module doc).

      current_goal()  -> (token, goal id) of the goal this child holds, None
      scan()          -> WalkScan of the newest /scan, None if none newer
                         than SCAN_MAX_AGE_S
      locate_map()    -> as Localiser's
      map_odom()      -> AMCL's map -> odom (x, y, yaw) now, None if none
      base_in_odom()  -> odom -> base_link (x, y, yaw) now, None if none
      yaw_rate()      -> the latest odom report's (wz, time.monotonic()), None
      initial_pose_at() -> time.monotonic() of the last /initialpose, None
      emit(line)

    `tick` runs on a timer and only submits; `check` runs on the worker.
    Only `check` touches the jump reference."""

    def __init__(self, locate, current_goal, scan, locate_map, map_odom, base_in_odom, yaw_rate,
                 initial_pose_at, emit, clock=time.monotonic) -> None:
        self._locate = locate
        self._current_goal = current_goal
        self._scan = scan
        self._locate_map = locate_map
        self._map_odom = map_odom
        self._base_in_odom = base_in_odom
        self._yaw_rate = yaw_rate
        self._initial_pose_at = initial_pose_at
        self._emit = emit
        self._clock = clock
        # (token, map -> odom, time) of the previous check that read one.
        self._reference = None

    def tick(self, submit_if_idle) -> "str | None":
        """Submit a check while a goal is held and the worker is idle.
        Returns why not, or None when one was submitted."""
        goal = self._current_goal()
        if goal is None:
            return "no_goal"
        if not submit_if_idle("walk_check", self.check, goal[0], goal[1]):
            return "busy"
        return None

    def _jump(self, token: int, now: float, reseeding: bool):
        """(metres, degrees, seconds) since the previous check of this goal,
        or None; moves the reference on. While reseeding, the reference is
        taken afresh: the jump is AMCL applying a pose this child sent."""
        after = self._map_odom()
        if after is None:
            return None
        previous, self._reference = self._reference, (token, after, now)
        if previous is None or previous[0] != token or reseeding:
            return None
        base = self._base_in_odom()
        if base is None:
            return None
        metres, degrees = map_odom_jump(previous[1], after, base)
        return metres, degrees, now - previous[2]

    def check(self, token: int, goal_id: "int | None") -> None:
        goal = self._current_goal()
        if goal is None or goal[0] != token:
            return  # the goal ended while this waited: nothing to say about it
        now = self._clock()
        sent = self._initial_pose_at()
        reseeding = sent is not None and now - sent < WALK_RESEED_GRACE_S
        jump = self._jump(token, now, reseeding)

        def say(outcome, reason, result=None, age=None, source=None):
            self._emit(walk_check_line(goal_id, outcome, reason, result, jump, age, now, source))

        if reseeding:
            say("skipped", "reseeded")
            return
        rate = self._yaw_rate()
        if (rate is not None and now - rate[1] <= WALK_ODOM_MAX_AGE_S
                and abs(rate[0]) > WALK_CHECK_MAX_WZ):
            say("skipped", "turning")
            return
        lmap = self._locate_map()
        if lmap is None:
            say("unavailable", "no_map")
            return
        scan = self._scan()
        if scan is None:
            say("unavailable", "no_scan")
            return
        age = now - scan.arrived
        if scan.pose is None:
            say("unavailable", "no_pose", age=age)
            return
        if scan.mount is None:
            say("unavailable", MOUNT_MISSING, age=age, source=scan.source)
            return
        result = self._locate.walk_check(lmap, scan.points, scan.pose)
        if result is None:
            say("unavailable", "few_points", age=age, source=scan.source)
            return
        say("checked", None, walk_check_in_base(result, scan.pose, scan.mount), age, scan.source)


class JobQueue:
    """One worker thread running jobs in the order they were submitted. A job
    that raises is reported on stdout and the worker carries on.

    It counts what is queued and whether a job is running, so the idle check
    can be submitted only into an empty worker (`submit_if_idle`) and can see
    a job queued behind it (`waiting`)."""

    def __init__(self, emit) -> None:
        import queue

        self._jobs = queue.Queue()
        self._emit = emit
        self._thread = threading.Thread(target=self._run, name="locate-worker", daemon=True)
        self._lock = threading.Lock()
        self._queued = 0
        self._running = False

    def start(self) -> None:
        self._thread.start()

    def submit(self, name: str, fn, *args) -> None:
        with self._lock:
            self._queued += 1
            self._jobs.put((name, fn, args))

    def submit_if_idle(self, name: str, fn, *args) -> bool:
        """Submit only when nothing is queued or running; False otherwise."""
        with self._lock:
            if self._queued or self._running:
                return False
            self._queued += 1
            self._jobs.put((name, fn, args))
            return True

    def waiting(self) -> int:
        """Jobs submitted and not yet started."""
        with self._lock:
            return self._queued

    def idle(self) -> bool:
        with self._lock:
            return not self._queued and not self._running

    def stop(self) -> None:
        self._jobs.put(None)

    def _run(self) -> None:
        while True:
            job = self._jobs.get()
            if job is None:
                return
            name, fn, args = job
            with self._lock:
                self._queued -= 1
                self._running = True
            try:
                fn(*args)
            except Exception as exc:  # noqa: BLE001 -- one bad job must not end the worker
                self._emit({"error": f"{name} failed: {exc!r}"})
            finally:
                with self._lock:
                    self._running = False


# --- the cloud localiser (THE CLOUD LOCALISER in the module doc) -----------------


def _cloud_number(value) -> "float | None | str":
    if value is None:
        return None
    return float(value) if _finite(value) else "not a finite number"


def _cloud_pose(value) -> "dict | None | str":
    if value is None:
        return None
    pose = _pose_fields(value, need_yaw=True)
    return pose


def parse_cloud_status(data) -> "dict | str":
    """One /cloud_localiser/status `data` (the node's JSON), checked against
    the status contract and normalised: numbers as floats, poses as
    {"x", "y", "yaw"}. A string is why it was refused; a refused status is
    never forwarded or acted on."""
    try:
        obj = json.loads(data)
    except (TypeError, ValueError):
        return "not JSON"
    if not isinstance(obj, dict):
        return "not an object"
    if obj.get("localiser") != "cloud":
        return "localiser is not \"cloud\""
    state = obj.get("state")
    if state not in CLOUD_STATES:
        return f"unknown state {state!r}"
    reason = obj.get("reason")
    if reason is not None and reason not in CLOUD_REASONS:
        return f"unknown reason {reason!r}"
    out = {"localiser": "cloud", "state": state, "reason": reason}
    for name in ("fit", "dynamic_share"):
        value = _cloud_number(obj.get(name))
        if isinstance(value, str):
            return f"{name}: {value}"
        out[name] = value
    matched = obj.get("matched")
    if matched is not None and (type(matched) is not int or matched < 0):
        return "matched must be a natural number or null"
    out["matched"] = matched
    pose = _cloud_pose(obj.get("pose"))
    if isinstance(pose, str):
        return f"pose: {pose}"
    out["pose"] = pose
    t = obj.get("t")
    if not _finite(t):
        return "t must be a finite number"
    out["t"] = float(t)
    # FLOORS: the floor whose cloud it runs on; absent from a node older than floors.
    floor = obj.get("floor")
    if type(floor) is int and floor >= 0:
        out["floor"] = floor
    locate = obj.get("locate")
    if locate is None:
        out["locate"] = None
        return out
    if not isinstance(locate, dict):
        return "locate must be an object or null"
    seq = locate.get("seq")
    if type(seq) is not int or seq < 0:
        return "locate.seq must be a natural number"
    if locate.get("source") not in CLOUD_LOCATE_SOURCES:
        return f"unknown locate.source {locate.get('source')!r}"
    if type(locate.get("accepted")) is not bool:
        return "locate.accepted must be true or false"
    lreason = locate.get("reason")
    if lreason is not None and lreason not in CLOUD_LOCATE_REASONS:
        return f"unknown locate.reason {lreason!r}"
    body = {"seq": seq, "source": locate["source"], "accepted": locate["accepted"], "reason": lreason}
    for name in ("fit", "rival_ratio", "seconds", "t"):
        value = _cloud_number(locate.get(name))
        if isinstance(value, str):
            return f"locate.{name}: {value}"
        body[name] = value
    for name in ("pose", "hint"):
        value = _cloud_pose(locate.get(name))
        if isinstance(value, str):
            return f"locate.{name}: {value}"
        body[name] = value
    if body["accepted"] and body["pose"] is None:
        return "an accepted locate must carry its pose"
    out["locate"] = body
    return out


def localiser_line(mode: str, status: "dict | None") -> dict:
    """The `localiser` line: which localiser runs and, under the cloud one,
    its latest status (parse_cloud_status's)."""
    return {"localiser": {"mode": mode, "status": status}}


class LocaliserWatch:
    """Which localiser the nav stack runs, from the status topic itself
    (THE CLOUD LOCALISER): "cloud" while /cloud_localiser/status has a
    publisher or a status arrived within CLOUD_STATUS_STALE_S, "amcl"
    otherwise, None until the first decision. Fed by the status callback and
    the publisher check, read by the stdin thread, the idle tick and the
    worker: thread-safe. Each feed returns the lines to send (a `localiser`
    line per status, and one whenever the mode changes)."""

    def __init__(self, stale_s: float = CLOUD_STATUS_STALE_S) -> None:
        self._cond = threading.Condition()
        self._stale_s = stale_s
        self._mode: "str | None" = None
        self._status: "dict | None" = None
        self._at: "float | None" = None  # time.monotonic() of the latest status
        self._publishers = 0

    def _decide(self, now: float) -> "str":
        fresh = self._at is not None and now - self._at <= self._stale_s
        return "cloud" if self._publishers > 0 or fresh else "amcl"

    def add_status(self, status: dict, now: float) -> list:
        with self._cond:
            self._status, self._at = status, now
            self._mode = "cloud"
            self._cond.notify_all()
            return [localiser_line("cloud", status)]

    def publishers(self, count: int, now: float) -> list:
        """One reading of the status topic's publisher count."""
        with self._cond:
            self._publishers = max(0, int(count))
            mode = self._decide(now)
            if mode == self._mode:
                return []
            self._mode = mode
            if mode == "amcl":
                self._status = self._at = None
            self._cond.notify_all()
            return [localiser_line(mode, self._status if mode == "cloud" else None)]

    def mode(self) -> "str | None":
        with self._cond:
            return self._mode

    def is_cloud(self) -> bool:
        return self.mode() == "cloud"

    def latest(self, now: float) -> "tuple[dict | None, float | None]":
        """(the latest status, its age in seconds), (None, None) if none."""
        with self._cond:
            if self._status is None:
                return None, None
            return self._status, now - self._at

    def wait_floor(self, floor: int, timeout_s: float, clock=time.monotonic) -> bool:
        """Wait until the latest status names `floor` (FLOORS). False after
        `timeout_s`, or once the localiser is no longer the cloud one."""
        deadline = clock() + timeout_s
        with self._cond:
            while True:
                if self._mode != "cloud":
                    return False
                if self._status is not None and self._status.get("floor") == floor:
                    return True
                left = deadline - clock()
                if left <= 0:
                    return False
                self._cond.wait(left)

    def locate_seq(self) -> int:
        """The latest finished locate's seq; -1 before any."""
        with self._cond:
            locate = None if self._status is None else self._status.get("locate")
            return -1 if locate is None else locate["seq"]

    def wait_locate(self, after_seq: int, source: str, timeout_s: float,
                    clock=time.monotonic) -> "dict | None":
        """The first locate newer than `after_seq` from `source`, waiting up to
        `timeout_s`; None when none came (or the cloud localiser went away)."""
        deadline = clock() + timeout_s
        with self._cond:
            while True:
                locate = None if self._status is None else self._status.get("locate")
                if locate is not None and locate["seq"] > after_seq and locate["source"] == source:
                    return locate
                if self._mode == "amcl":
                    return None
                left = deadline - clock()
                if left <= 0:
                    return None
                self._cond.wait(left)


def _share_or_none(value) -> "float | None":
    """A fit for the bridge's lines, which take shares in [0, 1] only."""
    return value if value is not None and 0.0 <= value <= 1.0 else None


class CloudPlacer:
    """Set position and the pre-walk check under the cloud localiser, without
    ROS (THE CLOUD LOCALISER). It answers in the same lines Localiser does, so
    the bridge reads them unchanged.

      watch           LocaliserWatch
      publish(pose, covariance)   /initialpose, a base_link pose
      believed()      -> the TF pose of base_link in map, None if none
      emit(line)
    """

    def __init__(self, watch: LocaliserWatch, publish, believed, emit, wait_s: float = CLOUD_PLACE_WAIT_S,
                 clock=time.monotonic) -> None:
        self._watch = watch
        self._publish = publish
        self._believed = believed
        self._emit = emit
        self._wait_s = wait_s
        self._clock = clock

    def place(self, request: dict) -> None:
        """initial_pose: hand the operator's pose to the node as its hint and
        answer with the locate it runs from it. Accepted: matched, at the
        found pose. Refused: unmatched with the node's reason; nothing was
        applied, the node keeps its pose. No answer in time: "timeout"."""
        operator = (request["x"], request["y"], request["yaw"])
        restore = request.get("restore") is True
        before = self._watch.locate_seq()
        # The operator's pose, not a 2D match: the node only takes it as the
        # centre of its own 3D search (within 3 m), and the 2D slice is what
        # loses the robot at a booth in the first place.
        self._publish(operator, OPERATOR_COV)
        locate = self._watch.wait_locate(before, CLOUD_HINT_SOURCE, self._wait_s, self._clock)
        rid = request.get("id")
        if locate is None:
            # A restore the node never answered placed nothing: say so, and
            # pose_memory tries again (RESTORING A SAVED POSE).
            self._emit(initial_pose_result_line(rid, False, CLOUD_TIMEOUT_REASON, operator, None,
                                                published=not restore))
            return
        fit = _share_or_none(locate["fit"])
        if locate["accepted"]:
            pose = locate["pose"]
            self._emit(initial_pose_result_line(rid, True, None, (pose["x"], pose["y"], pose["yaw"]), fit))
            return
        reason = locate["reason"] or "poor_fit"
        self._emit(initial_pose_result_line(rid, False, reason, operator, fit,
                                            published=not (restore and reason in RESTORE_NO_EVIDENCE)))

    def check(self, request: dict) -> None:
        """locate_check: the pre-walk check, answered from the node's status.
        Nothing is published -- the node tracks by itself, and an
        /initialpose would start a 3D locate. "ok" while it says localised,
        "lost" (its reason, or its state) otherwise, "unavailable" with no
        fresh status."""
        rid = request["id"]
        status, age = self._watch.latest(self._clock())
        believed = self._believed()
        if status is None:
            self._emit(locate_result_line(rid, "unavailable", "no_status", believed, believed, None))
            return
        if age > CLOUD_STATUS_STALE_S:
            self._emit(locate_result_line(rid, "unavailable", "status_stale", believed, believed, None))
            return
        fit = _share_or_none(status["fit"])
        if status["state"] != "localised":
            self._emit(locate_result_line(rid, "lost", status["reason"] or status["state"], believed,
                                          believed, fit))
            return
        pose = status["pose"]
        pose = believed if pose is None else (pose["x"], pose["y"], pose["yaw"])
        if pose is None:
            self._emit(locate_result_line(rid, "unavailable", "no_pose", None, None, None))
            return
        self._emit(locate_result_line(rid, "ok", None, pose, pose, fit))


# --- the 3-D finder (THE 3-D FINDER in the module doc) ----------------------------


def _parse_find(value) -> "dict | str":
    if not isinstance(value, dict):
        return "find must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "find needs an id"
    hint = value.get("hint")
    if hint is not None:
        hint = _pose_fields(hint, need_yaw=True)
        if isinstance(hint, str):
            return f"find hint: {hint}"
    radius = value.get("radius_m")
    if radius is not None and (not _finite(radius) or radius <= 0):
        return "find radius_m must be a positive number or null"
    whole = value.get("whole_map", False)
    if type(whole) is not bool:
        return "find whole_map must be true or false"
    wait = value.get("wait_s", FIND_DEFAULT_WAIT_S)
    if not _finite(wait) or not 0 < wait <= FIND_WAIT_MAX_S:
        return f"find wait_s must be a number of seconds in (0, {FIND_WAIT_MAX_S:g}]"
    floor = value.get("floor")
    if floor is not None and not (type(floor) is int and floor >= 0):
        return "find floor must be a floor index or null"
    out = {"id": rid, "hint": hint, "radius_m": None if radius is None else float(radius),
           "whole_map": whole, "wait_s": float(wait)}
    if floor is not None:
        out["floor"] = floor  # FLOORS; absent on a single-floor find, as before
    return {"find": out}


def _parse_set_floor(value) -> "dict | str":
    if not isinstance(value, dict):
        return "set_floor must be an object"
    rid = _goal_id(value)
    if isinstance(rid, str):
        return rid
    if rid is None:
        return "set_floor needs an id"
    floor = value.get("floor")
    if not (type(floor) is int and floor >= 0):
        return "set_floor floor must be a floor index"
    map_id = value.get("map_id")
    if not (isinstance(map_id, str) and map_id):
        return "set_floor needs the map_id"
    wait = value.get("wait_s", SET_FLOOR_WAIT_S)
    if not _finite(wait) or not 0 < wait <= SET_FLOOR_WAIT_MAX_S:
        return f"set_floor wait_s must be a number of seconds in (0, {SET_FLOOR_WAIT_MAX_S:g}]"
    return {"set_floor": {"id": rid, "floor": floor, "map_id": map_id, "wait_s": float(wait)}}


def floor_select_message(map_id: str, floor: int) -> str:
    """FLOOR_SELECT_TOPIC's data: the localiser ignores another map's."""
    return json.dumps({"map_id": map_id, "floor": int(floor)})


def set_floor_result_line(request_id: int, floor: int, ok: bool, reason: "str | None") -> dict:
    return {"set_floor_result": {"id": request_id, "floor": floor, "ok": bool(ok), "reason": reason}}


class SetFloor:
    """One set_floor (FLOORS), without ROS: `publish(floor)` sends the
    selection on FLOOR_SELECT_TOPIC; `watch` is the LocaliserWatch."""

    def __init__(self, watch: "LocaliserWatch", publish, emit, wait_s: float = SET_FLOOR_WAIT_S) -> None:
        self._watch = watch
        self._publish = publish
        self._emit = emit
        self._wait_s = wait_s

    def run(self, request: dict) -> None:
        rid, floor = request["id"], request["floor"]
        wait_s = request.get("wait_s", self._wait_s)
        self._publish(request["map_id"], floor)
        if not self._watch.is_cloud():
            self._emit(set_floor_result_line(rid, floor, True, None))
            return
        if self._watch.wait_floor(floor, wait_s):
            self._emit(set_floor_result_line(rid, floor, True, None))
            return
        self._emit(set_floor_result_line(
            rid, floor, False, f"the cloud localiser did not start on floor {floor}'s cloud within "
            f"{wait_s:g}s (no cloud for that floor, or a localiser older than floors)"))


def find_searched(hint, whole_map: bool) -> str:
    """What a find request searches (the finder's own words)."""
    if hint is None:
        return "whole_map"
    return "near+whole_map" if whole_map else "near"


def parse_finder_result(data) -> "dict | str":
    """One /cloud_finder/result `data` (the node's JSON), checked against its
    contract (nav_stack cloud_finder_node.py). A string is why it is refused;
    a refused answer is never applied."""
    try:
        obj = json.loads(data)
    except (TypeError, ValueError):
        return "not JSON"
    if not isinstance(obj, dict):
        return "not an object"
    token = obj.get("token")
    if not isinstance(token, str) or not token:
        return "token must be a non-empty string"
    accepted = obj.get("accepted")
    if type(accepted) is not bool:
        return "accepted must be true or false"
    reason = obj.get("reason")
    if accepted and reason is not None:
        return "an accepted answer has no reason"
    if not accepted and reason not in FINDER_REASONS:
        return f"unknown reason {reason!r}"
    pose = _cloud_pose(obj.get("pose"))
    if isinstance(pose, str):
        return f"pose: {pose}"
    if accepted and pose is None:
        return "an accepted answer must carry its pose"
    out = {"token": token, "accepted": accepted, "reason": reason, "pose": pose}
    for name in ("fit", "rival_ratio", "seconds"):
        number = _cloud_number(obj.get(name))
        if isinstance(number, str):
            return f"{name}: {number}"
        out[name] = number
    if obj.get("searched") not in FIND_SEARCHES:
        return f"unknown searched {obj.get('searched')!r}"
    if obj.get("whole_map") not in (None, "agrees", "disagrees"):
        return f"unknown whole_map {obj.get('whole_map')!r}"
    out["searched"], out["whole_map"] = obj["searched"], obj.get("whole_map")
    floor = obj.get("floor")
    if type(floor) is int and floor >= 0:
        out["floor"] = floor  # FLOORS: the floor it searched; absent from a finder older than floors
    return out


def find_result_line(request_id: int, outcome: str, reason: "str | None", searched: str,
                     answer: "dict | None" = None, settled: bool = False) -> dict:
    """The line answering one find (FIND_OUTCOMES). `answer` is the finder's
    (parse_finder_result), None when it never answered: then the pose and the
    numbers are null. The pose is base_link's: the one published when
    "placed", the one that was not applied otherwise."""
    pose = None if answer is None else answer["pose"]
    body = {"id": request_id, "outcome": outcome, "reason": reason, "searched": searched}
    body.update(_xyz(pose_tuple(pose)) if pose is not None else {"x": None, "y": None, "yaw": None})
    for name in ("fit", "rival_ratio", "seconds"):
        body[name] = None if answer is None else answer[name]
    body["fit"] = _share_or_none(body["fit"])
    body["whole_map"] = None if answer is None else answer["whole_map"]
    body["settled"] = bool(settled)
    return {"find_result": body}


def pose_tuple(pose: dict) -> tuple:
    return (pose["x"], pose["y"], pose["yaw"])


def finder_line(available: bool) -> dict:
    return {"finder": {"available": bool(available)}}


class FinderWatch:
    """Whether a 3-D finder is up, from its request topic's subscriber count
    (counted at LOCALISER_CHECK_HZ). `count` returns the `finder` line to send
    when it changes, and the first time."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._available: "bool | None" = None

    def count(self, subscribers: int) -> list:
        available = subscribers > 0
        with self._lock:
            if available == self._available:
                return []
            self._available = available
        return [finder_line(available)]

    def available(self) -> bool:
        with self._lock:
            return bool(self._available)


class CloudFind:
    """One 3-D find at a time, without ROS (THE 3-D FINDER). Its `run` is
    started on its own thread per request -- never the worker's, so a whole-
    map search does not hold up a placement or a pre-walk check -- and
    `deliver` is the result subscription's callback.

      is_cloud()          -> whether the cloud localiser runs (LocaliserWatch)
      available()         -> whether a finder is up (FinderWatch)
      send(body)          publish one request on FINDER_REQUEST_TOPIC
      publish(pose, cov)  /initialpose, a base_link pose
      goal_active()       -> whether this child holds a Nav2 goal
      settled(pose)       -> waits (bounded) for TF to show base_link at `pose`
      initial_pose_at()   -> time.monotonic() of the last /initialpose, or None
      commit_lock         the lock a goal's token is taken under (state_lock)
      emit(line)
    """

    def __init__(self, is_cloud, available, send, publish, goal_active, settled, initial_pose_at,
                 commit_lock, emit, clock=time.monotonic, token=None) -> None:
        self._is_cloud = is_cloud
        self._available = available
        self._send = send
        self._publish = publish
        self._goal_active = goal_active
        self._settled = settled
        self._initial_pose_at = initial_pose_at
        self._commit_lock = commit_lock
        self._emit = emit
        self._clock = clock
        self._token = token or (lambda: uuid.uuid4().hex)
        self._cond = threading.Condition()
        self._running = False
        self._waiting: "str | None" = None
        self._answer: "dict | None" = None

    def deliver(self, data) -> "str | None":
        """One result message. Returns why it was dropped, or None if it
        answered the request waiting for it."""
        answer = parse_finder_result(data)
        if isinstance(answer, str):
            return answer
        with self._cond:
            if answer["token"] != self._waiting:
                return "nothing is waiting for it"
            self._answer = answer
            self._cond.notify_all()
        return None

    def _wait(self, token: str, deadline: float) -> "dict | None":
        with self._cond:
            while self._answer is None:
                left = deadline - self._clock()
                if left <= 0:
                    return None
                self._cond.wait(left)
            answer, self._answer, self._waiting = self._answer, None, None
            return answer if answer["token"] == token else None

    def run(self, request: dict) -> None:
        rid, hint = request["id"], request["hint"]
        searched = find_searched(hint, request["whole_map"])

        def say(outcome, reason, answer=None, settled=False):
            self._emit(find_result_line(rid, outcome, reason, searched, answer, settled))

        if self._is_cloud():
            return say("unavailable", "cloud_localiser")
        if not self._available():
            return say("unavailable", "no_finder")
        if self._goal_active():
            return say("unavailable", "goal_active")
        with self._cond:
            if self._running:
                busy = True
            else:
                busy, self._running = False, True
                token = self._token()
                self._waiting, self._answer = token, None
        if busy:
            return say("unavailable", "busy")
        try:
            before = self._initial_pose_at()
            deadline = self._clock() + request["wait_s"]
            body = {"token": token, "hint": hint, "whole_map": request["whole_map"]}
            if request["radius_m"] is not None:
                body["radius_m"] = request["radius_m"]
            floor = request.get("floor")
            if floor is not None:
                body["floor"] = floor
            self._send(body)
            answer = self._wait(token, deadline)
            if answer is None:
                return say("unavailable", "timeout")
            if floor is not None and answer.get("floor") != floor:
                # FLOORS: a finder that did not search the floor asked for.
                return say("refused", "no_map", dict(answer, accepted=False, reason="no_map"))
            if not answer["accepted"]:
                return say("refused", answer["reason"], answer)
            pose = pose_tuple(answer["pose"])
            with self._commit_lock:
                # A walk begun, or anyone else's /initialpose (Set position, a
                # restore, an idle correction) while the search ran: the
                # answer describes a moment that is over (IDLE RE-LOCALISING's
                # rule). Never applied after `wait_s` either: past it the
                # bridge has stopped waiting, and must never be overtaken.
                if self._goal_active():
                    why = "goal_active"
                elif self._initial_pose_at() != before:
                    why = "superseded"
                elif self._clock() > deadline:
                    why = "timeout"
                else:
                    why = None
                    self._publish(pose, MATCHED_COV)
            if why is not None:
                return say("dropped", why, answer)
            say("placed", None, answer, self._settled(pose))
        finally:
            with self._cond:
                self._running, self._waiting, self._answer = False, None, None


EMIT_LOCK = threading.Lock()


def _emit(obj: dict) -> None:
    """One JSON line, written in a single write under EMIT_LOCK."""
    line = json.dumps(obj) + "\n"
    with EMIT_LOCK:
        sys.stdout.write(line)
        sys.stdout.flush()


def _note(text: str) -> None:
    """One informational line on stderr, which the bridge's process inherits
    (its journal). Never on stdout: that is the line protocol, and the bridge
    reads anything it does not know there as malformed."""
    sys.stderr.write(f"nav relay: {text}\n")
    sys.stderr.flush()


def parse_args(argv: "list[str]") -> "tuple[int, float, float, bool, bool]":
    """(domain_id, max_speed, scan_hz, idle_relocalise, walk_check) from the
    command line. A scan_hz that is not a finite number above zero turns the
    scan feed off. Idle re-localising and the walk check are on unless
    --no-idle-relocalise / --no-walk-check is given, so a child started by a
    bridge that predates a flag runs it too."""
    import argparse

    parser = argparse.ArgumentParser(prog="nav_relay_process")
    parser.add_argument("--domain", type=int, default=0)
    parser.add_argument("--max-speed", type=float, required=True)
    parser.add_argument("--scan-hz", type=float, default=SCAN_FEED_HZ)
    parser.add_argument("--no-idle-relocalise", action="store_true")
    parser.add_argument("--no-walk-check", action="store_true")
    args = parser.parse_args(argv)
    scan_hz = args.scan_hz if math.isfinite(args.scan_hz) and args.scan_hz > 0 else 0.0
    return args.domain, args.max_speed, scan_hz, not args.no_idle_relocalise, not args.no_walk_check


def main() -> int:
    # Imported here, never at module level: the bridge and the tests import this
    # module's helpers and must stay free of rclpy.
    domain, max_speed, scan_hz, idle_relocalise, walk_check = parse_args(sys.argv[1:])

    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
    from nav2_msgs.msg import SpeedLimit
    from nav2_msgs.srv import ClearEntireCostmap, LoadMap
    from rcl_interfaces.msg import Log
    from rcl_interfaces.msg import Parameter as ParameterMsg
    from rcl_interfaces.msg import ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from std_msgs.msg import String
    from rclpy.action import ActionClient
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
    from rclpy.node import Node
    from action_msgs.msg import GoalStatusArray
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav_msgs.msg import Path as NavPath
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import BatteryState, LaserScan

    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from unique_identifier_msgs.msg import UUID

    # numpy, through scan_locate: like rclpy, never at module level.
    import scan_locate

    # No rclpy signal handlers: they would shut the context down on SIGTERM while
    # this thread stays blocked on stdin, so a terminate()d child would linger.
    # Default Python signal behaviour ends the process instead.
    rclpy.init(args=None, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("roverhub_nav_relay")
    # THE LIDAR'S IMU (200 Hz) has a node and an executor of its own. rclpy
    # rebuilds its wait set from EVERY entity on an executor for each message,
    # so on the main one (~50 subscriptions, timers and clients) the IMU alone
    # cost over a third of a core, parked or walking. Measured on rover-jetson,
    # 2026-12-22, with a stand-in of the same shape: 34 % of a core without
    # the IMU, 71 % with it on the main executor, 46 % with it on its own.
    # Only the two IMU subscriptions belong here; their callbacks catch
    # everything, since an exception would end this spin.
    imu_node = Node("roverhub_nav_relay_imu", enable_rosout=False, start_parameter_services=False)
    tracker = GoalTracker()
    # "cov": (cov_xy, cov_yaw) of the last /amcl_pose; None until AMCL has
    # published one, and until then the TF pose says nothing.
    # "scans": source name -> time.monotonic() of its last message.
    # "lidar_raw": (bytes, time.monotonic()) of the newest /scan, deserialised
    # only when a placement or a check needs it.
    # "locate_map": scan_locate.LocateMap of the newest /map, built on the
    # worker; None until then.
    # "walk_goal": (token, goal id) of the goal last begun, for the walk check.
    # "odom_wz": (wz, time.monotonic()) of the latest odom report.
    # "odom_vx": (vx, time.monotonic()) of the same report: tight_spot's
    # "not walking" (TIGHT_ODOM_FRESH_S).
    # "initial_pose_at": time.monotonic() of the last /initialpose published.
    # "planning_map": the newest /planning_map, and "plan_grid": (that msg,
    # its route_options.PlanGrid), built on first use (OTHER WAYS).
    # "local_costmap": raw bytes of the newest full local costmap,
    # "local_costmap_updates": raw bytes of the updates since it (the last
    # LOCAL_COSTMAP_UPDATES_KEEP), "local_costmap_at": time.monotonic() of
    # the newest of either (THE LOCAL COSTMAP).
    # "preplan": (PrePlanGate, its finish) of the null-yaw goal waiting for
    # its pre-plan, or None (CHOOSING A NULL YAW).
    # "follow_token": the tracker token of the last follow line's goal
    # (CHOOSING THE CONTROLLER).
    state = {"pose": None, "handle": None, "cov": None, "scans": {},
             "lidar_raw": None, "locate_map": None, "walk_goal": None,
             "odom_wz": None, "odom_vx": None, "initial_pose_at": None,
             "planning_map": None, "plan_grid": None, "preplan": None,
             "local_costmap": None, "local_costmap_updates": [], "local_costmap_at": None,
             "follow_token": None}
    # Re-entrant: the idle re-check publishes /initialpose while holding it
    # (IdleRelocaliser's commit lock), and publish_initial_pose takes it again
    # to stamp initial_pose_at. With a plain Lock that second take hung the
    # worker for good on the first idle correction (rover-jetson, 2026-11-12):
    # no Set position was answered and no scan reached the console after it.
    state_lock = threading.RLock()
    # Subscriptions only (/tf, /tf_static), spun by the executor below. Held by
    # name for the life of main(): Humble's TransformListener unregisters its
    # subscriptions in __del__, and a dropped one would stop the TF pose.
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)

    # STAIRS OBSTACLES: while true, the velocity sent up is the collision
    # monitor's input (/cmd_vel_smoothed), not its output (/cmd_vel).
    monitor_bypass = {"on": False}

    def on_cmd_vel(msg: "Twist") -> None:
        if monitor_bypass["on"]:
            return
        vx, vy, wz = clamp_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, max_speed)
        _emit({"cmd_vel": {"vx": vx, "vy": vy, "wz": wz, "t": time.monotonic()}})

    def on_cmd_vel_smoothed(msg: "Twist") -> None:
        if not monitor_bypass["on"]:
            return
        vx, vy, wz = clamp_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z, max_speed)
        _emit({"cmd_vel": {"vx": vx, "vy": vy, "wz": wz, "t": time.monotonic()}})

    odom_average = OdomAverager()
    odom_failed = {"said": False}
    # Fed every odom report, read by the idle re-check (IDLE RE-LOCALISING).
    still = StillWindow()

    def on_odom(msg: "Odometry") -> None:
        # Never let an exception out: like a timer's, it would end the
        # executor's spin, and /cmd_vel with it. Said once; the bridge's loop
        # simply reads the measurement as stale and goes open loop.
        try:
            tw = msg.twist.twist
            line = odom_average.add(tw.linear.x, tw.linear.y, tw.angular.z, time.monotonic())
            if line is not None:
                _emit(line)
                report = line["odom"]
                still.add(report["vx"], report["vy"], report["wz"], report["t"])
                with state_lock:
                    state["odom_wz"] = (report["wz"], report["t"])
                    state["odom_vx"] = (report["vx"], report["t"])
        except Exception as exc:  # noqa: BLE001
            if not odom_failed["said"]:
                odom_failed["said"] = True
                _emit({"error": f"odom report failed: {exc!r}"})

    def on_amcl_pose(msg: "PoseWithCovarianceStamped") -> None:
        p = msg.pose.pose
        o = p.orientation
        report = pose_report(
            p.position.x, p.position.y, o.x, o.y, o.z, o.w, msg.pose.covariance, time.monotonic()
        )
        with state_lock:
            state["pose"] = (p.position.x, p.position.y)
            state["cov"] = (report["cov_xy"], report["cov_yaw"])
        _emit({"pose": report})

    def tf_pose() -> "dict | None":
        """The `pose` report from map -> base_link now, or None (see
        tf_pose_report). Thread-safe: the TF buffer has its own lock."""
        with state_lock:
            cov = state["cov"]
        if cov is None:
            return None
        try:
            tf = tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except Exception:  # noqa: BLE001 -- no transform yet, or a broken chain: say nothing
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        return tf_pose_report(
            (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w),
            Time.from_msg(tf.header.stamp).nanoseconds * 1e-9,
            node.get_clock().now().nanoseconds * 1e-9,
            cov, time.monotonic(),
        )

    def on_tf_tick() -> None:
        # Final review C1: AMCL publishes /amcl_pose only after the robot has
        # moved update_min_d / update_min_a, so a robot standing still -- just
        # placed, or held by the collision monitor for a person -- would hear
        # one pose and read "lost" 3 s later. AMCL re-broadcasts map -> odom on
        # every scan whether or not the filter updated, so a fresh
        # map -> base_link is the honest "AMCL is alive" signal; it carries the
        # covariance of the last /amcl_pose.
        report = tf_pose()
        if report is None:
            return
        with state_lock:
            state["pose"] = (report["x"], report["y"])
        _emit({"pose": report})

    # The last SCAN_RING_S of /scan, raw, for the checks to combine
    # (COMBINING SCANS).
    scan_ring = ScanRing()

    def on_scan_from(name: str):
        def on_scan(raw) -> None:  # undeserialised bytes: only the arrival matters
            arrived = time.monotonic()
            with state_lock:
                state["scans"][name] = arrived
                if name == "lidar":
                    state["lidar_raw"] = (raw, arrived)
            if name == "lidar":
                scan_ring.add(raw, arrived)
        return on_scan

    def on_scan_tick() -> None:
        with state_lock:
            seen = dict(state["scans"])
        # The clock is read after the copy, so no arrival in it is later than
        # `now` and no age comes out negative.
        _emit({"scans": scan_report(seen, time.monotonic())})

    # The scan feed's own bookkeeping, touched only by its timer: which /scan
    # was last sent (the same bytes are never sent twice), and when an error
    # was last reported.
    feed = {"sent": None, "error_at": None}

    def map_from_scan_frame(frame_id: str, stamp: "Time"):
        """map <- frame_id at the scan's stamp, else the latest; None when
        TF has no map transform at all -- AMCL has not placed the robot."""
        for at in (stamp, Time()):
            try:
                return tf_buffer.lookup_transform(MAP_FRAME, frame_id, at)
            except Exception:  # noqa: BLE001 -- no transform at that time: try the next
                continue
        return None

    def send_scan_feed() -> None:
        with state_lock:
            newest, vouched = state["lidar_raw"], state["cov"] is not None
        # Before AMCL's first pose, a map transform has nobody's word behind
        # it (the same rule as the TF pose), so nothing is drawn.
        if not vouched or newest is None or newest is feed["sent"]:
            return
        if time.monotonic() - newest[1] > SCAN_MAX_AGE_S:
            return
        feed["sent"] = newest
        scan = deserialize_message(newest[0], LaserScan)
        stamp = Time.from_msg(scan.header.stamp)
        tf = map_from_scan_frame(scan.header.frame_id, stamp)
        if tf is None:
            return
        tr, rot = tf.transform.translation, tf.transform.rotation
        # An unstamped scan is dated now rather than 1970.
        t = stamp.nanoseconds * 1e-9 or node.get_clock().now().nanoseconds * 1e-9
        line = scan_feed_line(scan.ranges, scan.angle_min, scan.angle_increment,
                              scan.range_min, scan.range_max,
                              (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w), t)
        if line is not None:
            _emit(line)

    def on_scan_feed_tick() -> None:
        # An exception out of a timer callback would end the executor's spin,
        # and with it /cmd_vel and every subscription: never let one out.
        try:
            send_scan_feed()
        except Exception as exc:  # noqa: BLE001
            now = time.monotonic()
            last = feed["error_at"]
            if last is None or now - last >= SCAN_FEED_ERROR_EVERY_S:
                feed["error_at"] = now
                _emit({"error": f"scan feed failed: {exc!r}"})

    # THE LOCAL SCAN: its own bookkeeping, apart from the console feed's, so
    # neither starves the other of a scan; touched only by its own timer.
    local_feed = {"sent": None, "error_at": None, "noted_at": None}

    def odom_pair_at(frame_id: str, stamp: "Time"):
        """(odom <- frame_id, odom <- base_link) at the scan's stamp, else the
        latest pair when both are within WALK_LATEST_MAX_SKEW_S of it; None
        when TF cannot say (no odom yet: nothing is sent)."""
        try:
            return (tf_buffer.lookup_transform(ODOM_FRAME, frame_id, stamp),
                    tf_buffer.lookup_transform(ODOM_FRAME, BASE_FRAME, stamp))
        except Exception:  # noqa: BLE001 -- not at that time: the latest, if near enough
            pass
        try:
            pair = (tf_buffer.lookup_transform(ODOM_FRAME, frame_id, Time()),
                    tf_buffer.lookup_transform(ODOM_FRAME, BASE_FRAME, Time()))
        except Exception:  # noqa: BLE001 -- no odom transform at all
            return None
        if stamp.nanoseconds == 0:
            return pair
        for tf in pair:
            skew = abs(Time.from_msg(tf.header.stamp).nanoseconds - stamp.nanoseconds) * 1e-9
            # A static transform (stamp 0) is good at any time.
            if Time.from_msg(tf.header.stamp).nanoseconds != 0 and skew > WALK_LATEST_MAX_SKEW_S:
                return None
        return pair

    def send_local_scan() -> None:
        with state_lock:
            newest = state["lidar_raw"]
        # No localisation gate: odom needs no map (THE LOCAL SCAN).
        if newest is None or newest is local_feed["sent"]:
            return
        age = time.monotonic() - newest[1]
        if age > LOCAL_SCAN_MAX_AGE_S:
            return
        local_feed["sent"] = newest
        scan = deserialize_message(newest[0], LaserScan)
        stamp = Time.from_msg(scan.header.stamp)
        pair = odom_pair_at(scan.header.frame_id, stamp)
        if pair is None:
            # Said (throttled), so a quiet line reads "no odom TF", not "no /scan".
            now = time.monotonic()
            if local_feed["noted_at"] is None or now - local_feed["noted_at"] >= LOCAL_SCAN_NOTE_EVERY_S:
                local_feed["noted_at"] = now
                _note(f"local scan: no odom <- {scan.header.frame_id or '?'} / {BASE_FRAME} transform at the "
                      "scan's stamp (or within the skew): nothing sent")
            return
        lidar_tf, base_tf = pair
        tr, rot = lidar_tf.transform.translation, lidar_tf.transform.rotation
        btr, brot = base_tf.transform.translation, base_tf.transform.rotation
        t = stamp.nanoseconds * 1e-9 or node.get_clock().now().nanoseconds * 1e-9
        line = local_scan_line(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                               scan.range_max, (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w),
                               (btr.x, btr.y, btr.z), (brot.x, brot.y, brot.z, brot.w), t,
                               time.monotonic() - newest[1])
        if line is not None:
            _emit(line)

    def on_local_scan_tick() -> None:
        # Never let an exception out of a timer callback (on_scan_feed_tick).
        try:
            send_local_scan()
        except Exception as exc:  # noqa: BLE001
            now = time.monotonic()
            last = local_feed["error_at"]
            if last is None or now - last >= SCAN_FEED_ERROR_EVERY_S:
                local_feed["error_at"] = now
                _emit({"error": f"local scan failed: {exc!r}"})

    node.create_subscription(Twist, "/cmd_vel", on_cmd_vel, 10)
    node.create_subscription(Twist, "/cmd_vel_smoothed", on_cmd_vel_smoothed, 10)

    # speed_cap's answer, for the bridge's goal arrival (nav_supervisor
    # ARRIVAL): it publishes reliable + volatile, depth 10, as controller_server
    # subscribes, and re-sends every second.
    def on_speed_limit(msg) -> None:
        try:
            line = speed_limit_line(msg.speed_limit, msg.percentage)
            if line is not None:
                _emit(line)
        except Exception as exc:  # noqa: BLE001
            _emit({"error": f"speed limit failed: {exc!r}"})

    node.create_subscription(SpeedLimit, SPEED_LIMIT_TOPIC, on_speed_limit, 10)
    # Its own callback group, like the scan feed: ~44 Hz in the default group
    # would queue /cmd_vel behind it. Sensor-data QoS (best effort) matches
    # odom_tf's reliable writer, and a late twist is worth nothing anyway.
    node.create_subscription(Odometry, ODOM_TOPIC, on_odom, qos_profile_sensor_data,
                             callback_group=MutuallyExclusiveCallbackGroup())
    node.create_timer(1.0 / TF_POSE_HZ, on_tf_tick)
    # Sensor-data QoS is best effort, which matches a reliable writer and a
    # best-effort one alike; a reliable reader would silently miss the latter.
    # Each source in its own callback group, and the age report in another
    # (2026-11-24). In the default group an arrival waited behind /cmd_vel, the
    # TF ticks and goal handling, and was timestamped late -- a gap that reads
    # as age. A mission walk on rover-jetson stopped `scan_stale: back` on a
    # host at load 6-7.7 of 6 cores with this process alone at ~62 % of one,
    # while the robot's own /back_scan already had gaps of up to 438 ms as it
    # arrived (measured over 60 s): ~60 ms of queueing was all it took to cross
    # the bridge's 500 ms. Here the MultiThreadedExecutor runs each arrival on
    # whatever thread is free, so it is timestamped (time.monotonic(), the
    # callback's first statement) when it arrives, not when the default group
    # gets round to it; one group per source, so the lidar's ring buffer never
    # delays a near-field arrival either. The report is in its own group for
    # the same reason: while one is held up, the bridge counts the age up from
    # the last report (nav_link.scan_age_s), though fresh scans have arrived.
    for name, topic in SCAN_TOPICS.items():
        node.create_subscription(LaserScan, topic, on_scan_from(name), qos_profile_sensor_data, raw=True,
                                 callback_group=MutuallyExclusiveCallbackGroup())
    node.create_timer(1.0 / SCAN_REPORT_HZ, on_scan_tick,
                      callback_group=MutuallyExclusiveCallbackGroup())
    if scan_hz > 0:
        # Its own callback group. /cmd_vel and the TF ticks above are in the
        # node's default group, which is mutually exclusive: a feed tick there would make
        # /cmd_vel wait behind a deserialise and a transform. Here the
        # MultiThreadedExecutor runs it on another thread, beside them.
        node.create_timer(1.0 / scan_hz, on_scan_feed_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())
    # THE LOCAL SCAN: always, whatever --scan-hz says (the console feed off
    # must not blind the stairs line-up), in its own callback group for the
    # same reason as the feed's.
    node.create_timer(1.0 / LOCAL_SCAN_HZ, on_local_scan_tick,
                      callback_group=MutuallyExclusiveCallbackGroup())
    # --- THE PLANNED PATH: /plan and the planner's status, for the console --
    path_feed = PathFeed()
    path_errors = {"at": None}

    def path_error(what: str) -> None:
        now = time.monotonic()
        if path_errors["at"] is None or now - path_errors["at"] >= SCAN_FEED_ERROR_EVERY_S:
            path_errors["at"] = now
            _emit({"error": f"nav path {what}"})

    def on_plan(raw) -> None:  # undeserialised: the tick takes only the newest
        path_feed.on_plan(raw)

    def on_planner_status(msg) -> None:
        try:
            path_feed.on_status(
                (bytes(bytearray(s.goal_info.goal_id.uuid)),
                 Time.from_msg(s.goal_info.stamp).nanoseconds * 1e-9, s.status)
                for s in msg.status_list)
        except Exception as exc:  # noqa: BLE001 -- display only: never let it out
            path_error(f"status failed: {exc!r}")

    def plan_in_map(path) -> "list | None":
        """The plan's (x, y) in the map frame, or None when its frame has no
        map transform (an error line says so)."""
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        frame = path.header.frame_id.lstrip("/")
        if frame == MAP_FRAME:
            return points
        try:
            tf = tf_buffer.lookup_transform(MAP_FRAME, frame, Time()) if frame else None
        except Exception:  # noqa: BLE001 -- no transform: dropped below
            tf = None
        if tf is None:
            path_error(f"dropped: /plan is in frame {frame!r}, with no map transform")
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        return transform_planar(points, (tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))

    def send_nav_path() -> None:
        if tracker.active() is None:
            return
        due = path_feed.due(time.monotonic())
        if due is None:
            return
        gen, raw, since = due
        plan, t = None, None
        if raw is not None:
            path = deserialize_message(raw, NavPath)
            stamp_s = Time.from_msg(path.header.stamp).nanoseconds * 1e-9
            # Stamped before this goal was sent: the previous goal's plan.
            if not stamp_s or stamp_s >= since:
                points = plan_in_map(path)
                if points is not None:
                    plan, t = (thin_path(points), path_length(points)), stamp_s or None
        if t is None:
            t = node.get_clock().now().nanoseconds * 1e-9
        line = path_feed.line(gen, plan, t, time.monotonic())
        if line is not None:
            _emit(line)

    def on_nav_path_tick() -> None:
        # Like the scan feed's: an exception out of a timer would end the spin.
        try:
            send_nav_path()
        except Exception as exc:  # noqa: BLE001
            path_error(f"feed failed: {exc!r}")

    try:
        # Its own callback groups, like the scan feed: a deserialise and a
        # thinning must never make /cmd_vel wait. planner_server publishes
        # /plan RELIABLE + VOLATILE, depth 1; a reliable reader matches it,
        # and a path is one large message a best-effort reader could lose
        # whole to one dropped fragment. The status topic is an action's:
        # RELIABLE + TRANSIENT_LOCAL, depth 1, the latest array kept.
        node.create_subscription(
            NavPath, NAV_PATH_TOPIC, on_plan, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
            callback_group=MutuallyExclusiveCallbackGroup(), raw=True)
        node.create_subscription(
            GoalStatusArray, NAV_PATH_STATUS_TOPIC, on_planner_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=MutuallyExclusiveCallbackGroup())
        node.create_timer(1.0 / (2.0 * NAV_PATH_HZ), on_nav_path_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())
    except Exception as exc:  # noqa: BLE001 -- a picture must never cost the relay
        _emit({"error": f"nav path feed off: {exc!r}"})

    # AMCL publishes /amcl_pose RELIABLE + TRANSIENT_LOCAL; a Volatile reader
    # would miss the last pose published before this child started.
    amcl_qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl_pose, amcl_qos)
    # The only publisher in this file: it seeds AMCL and reaches no robot.
    initial_pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    def stamped(x: float, y: float, yaw: float) -> "PoseStamped":
        msg = PoseStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        _, _, z, w = yaw_to_quaternion(yaw)
        msg.pose.orientation.z, msg.pose.orientation.w = z, w
        return msg

    def on_result(token: int, gid: "int | None", future) -> None:
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001 -- the parent must hear about it
            if tracker.is_current(token):
                _emit({"error": f"goal result failed: {exc!r}"})
                _emit(goal_state_line("aborted", gid))
                tracker.end(token)
            return
        if tracker.is_current(token):
            _emit(goal_state_line(goal_state_for_status(status), gid))
            tracker.end(token)
            with state_lock:
                state["handle"] = None

    def on_goal_response(token: int, gid: "int | None", future) -> None:
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            if tracker.is_current(token):
                _emit({"error": f"goal request failed: {exc!r}"})
                _emit(goal_state_line("rejected", gid))
                tracker.end(token)
            return
        if not handle.accepted:
            if tracker.is_current(token):
                _emit(goal_state_line("rejected", gid))
                tracker.end(token)
            return
        if not claim_accepted_goal(tracker, state, state_lock, token, handle):
            return
        _emit(goal_state_line("accepted", gid))
        if tracker.cancel_requested(token):
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda f: on_result(token, gid, f))

    def send_nav_goal(token: int, gid: "int | None", x: float, y: float, yaw: float) -> None:
        request = NavigateToPose.Goal()
        request.pose = stamped(x, y, yaw)
        client.send_goal_async(request).add_done_callback(lambda f: on_goal_response(token, gid, f))

    # --- CHOOSING A NULL YAW: the pre-plan ------------------------------------
    planner_client = ActionClient(node, ComputePathToPose, PREPLAN_ACTION)

    def finish_preplan(gate: PrePlanGate, gid: "int | None", goal: dict, points, why: str,
                       timer: dict) -> None:
        """Settle a null-yaw goal's pre-plan (once; later calls do nothing)
        and act on the verdict. The check and the send share
        supersede_previous_goal's lock, so a goal line read meanwhile either
        supersedes this one before the check (it is dropped, never sent) or
        begins after the send (Nav2 then hears the two in order, and the
        stale one is cancelled on acceptance like any goal superseded in
        flight)."""
        note = None
        with state_lock:
            verdict = gate.settle(planned=why == "planned")
            if verdict is None:
                return
            if state["preplan"] is not None and state["preplan"][0] is gate:
                state["preplan"] = None
            if verdict == "send":
                yaw, _source, note = choose_goal_yaw(goal["x"], goal["y"], state["pose"], points, why)
                try:
                    send_nav_goal(gate.token, gid, goal["x"], goal["y"], yaw)
                except Exception as exc:  # noqa: BLE001 -- the parent must hear a terminal word
                    _emit({"error": f"goal request failed: {exc!r}"})
                    _emit(goal_state_line("rejected", gid))
                    tracker.end(gate.token)
                    verdict = "failed"
        if timer.get("t") is not None:
            timer["t"].cancel()
        handle = gate.handle_to_cancel()
        if handle is not None:
            # Nobody waits for this plan any more: free the planner for the
            # navigator's own first attempt.
            handle.cancel_goal_async()
        if verdict == "send":
            _note(f"goal {gid}: {note}")
        elif verdict == "cancel":
            # Never sent, so Nav2 will never say it: the terminal word is ours.
            _emit(goal_state_line("canceled", gid))
            tracker.end(gate.token)
            _note(f"goal {gid}: canceled while its plan was pending; not sent")
        elif verdict == "drop":
            _note(f"goal {gid}: superseded while its plan was pending; not sent")

    def end_preplan(why: str) -> None:
        """Settle whatever pre-plan is pending now: on a cancel (it ends as
        "canceled") or a newer goal (it is dropped)."""
        with state_lock:
            pending = state["preplan"]
        if pending is not None:
            pending[1](None, why)

    def preplan_goal(token: int, gid: "int | None", goal: dict) -> None:
        """Ask planner_server for the path before a null-yaw goal is sent, and
        send it facing along the path's end. Nothing here waits for the plan
        (only, at most PREPLAN_SERVER_WAIT_S, for an undiscovered planner):
        the answer, a refusal, PREPLAN_TIMEOUT_S, a cancel or a newer goal
        settles it, on whichever thread brings it (finish_preplan)."""
        gate = PrePlanGate(tracker, token)
        timer: dict = {"t": None}

        def finish(points, why: str) -> None:
            try:
                finish_preplan(gate, gid, goal, points, why, timer)
            except Exception as exc:  # noqa: BLE001 -- never out of an executor callback
                _emit({"error": f"goal pre-plan failed: {exc!r}"})

        def on_plan_result(future) -> None:
            try:
                if gate.settled():
                    return
                response = future.result()
                if response.status != STATUS_SUCCEEDED:
                    finish(None, "canceled" if response.status == STATUS_CANCELED else "aborted")
                    return
                points = plan_in_map(response.result.path)
                finish(points, "planned" if points is not None else "no map transform")
            except Exception as exc:  # noqa: BLE001
                finish(None, f"result failed: {exc!r}")

        def on_plan_response(future) -> None:
            try:
                handle = future.result()
            except Exception as exc:  # noqa: BLE001
                finish(None, f"request failed: {exc!r}")
                return
            try:
                if not handle.accepted:
                    finish(None, "rejected")
                    return
                if not gate.attach(handle):
                    handle.cancel_goal_async()
                    return
                handle.get_result_async().add_done_callback(on_plan_result)
            except Exception as exc:  # noqa: BLE001
                finish(None, f"request failed: {exc!r}")

        with state_lock:
            state["preplan"] = (gate, finish)
        if not planner_client.wait_for_server(timeout_sec=PREPLAN_SERVER_WAIT_S):
            finish(None, "no_server")
            return
        if gate.settled():
            return
        # Our own goal id, left out of the planner's status for the path feed
        # BEFORE the request goes: this attempt is not one of the goal's.
        key = uuid.uuid4().bytes
        path_feed.ignore(key)
        with state_lock:
            pose = state["pose"]
        request = ComputePathToPose.Goal()
        request.goal = stamped(goal["x"], goal["y"], goal_yaw(None, goal["x"], goal["y"], pose))
        request.planner_id = PREPLAN_PLANNER_ID
        request.use_start = False  # from the robot's pose in the global costmap
        timer["t"] = threading.Timer(PREPLAN_TIMEOUT_S, finish, args=(None, "timeout"))
        timer["t"].daemon = True
        timer["t"].start()
        try:
            planner_client.send_goal_async(request, goal_uuid=UUID(uuid=list(key))).add_done_callback(
                on_plan_response)
        except Exception as exc:  # noqa: BLE001
            finish(None, f"request failed: {exc!r}")

    def send_goal(goal: dict) -> None:
        gid = goal.get("id")
        # First, whatever becomes of this goal: the previous one is over.
        token = supersede_previous_goal(tracker, state, state_lock)
        end_preplan("superseded")
        with state_lock:
            state["walk_goal"] = (token, gid)
        # The planned path starts afresh: nothing older is this goal's.
        path_feed.begin(gid, node.get_clock().now().nanoseconds * 1e-9)
        if not client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            _emit({"error": "navigate_to_pose action server is not available"})
            _emit(goal_state_line("rejected", gid))
            tracker.end(token)
            return
        if goal["yaw"] is not None:
            send_nav_goal(token, gid, goal["x"], goal["y"], goal["yaw"])
            return
        preplan_goal(token, gid, goal)

    follow_client = ActionClient(node, FollowPath, FOLLOW_ACTION)

    def follow_route(goal: dict) -> None:
        """WALKING A CHOSEN ROUTE: a FollowPath goal through the points."""
        gid = goal.get("id")
        token = supersede_previous_goal(tracker, state, state_lock)
        end_preplan("superseded")
        with state_lock:
            state["walk_goal"] = (token, gid)
            state["follow_token"] = token
        points = goal["points"]
        path_feed.begin(gid, node.get_clock().now().nanoseconds * 1e-9)
        path_feed.set_route(thin_path(points), path_length(points))
        if not follow_client.wait_for_server(timeout_sec=SERVER_WAIT_S):
            _emit({"error": f"{FOLLOW_ACTION} action server (controller_server) is not available"})
            _emit(goal_state_line("rejected", gid))
            tracker.end(token)
            return
        path = NavPath()
        path.header.frame_id = MAP_FRAME
        path.header.stamp = node.get_clock().now().to_msg()
        for x, y, yaw in route_poses(points, goal["yaw"]):
            path.poses.append(stamped(x, y, yaw))
        request = FollowPath.Goal()
        request.path = path
        # Going through an opening or backing out is the tight case itself:
        # FollowPathTight when controller_server has it (CHOOSING THE
        # CONTROLLER), else FollowPath as before.
        request.controller_id = controllers.follow_controller_id()
        if hasattr(request, "goal_checker_id"):
            request.goal_checker_id = FOLLOW_GOAL_CHECKER_ID
        follow_client.send_goal_async(request).add_done_callback(lambda f: on_goal_response(token, gid, f))
        _note(f"goal {gid}: route walked with {request.controller_id}")

    def cancel_goal() -> None:
        if tracker.active() is None:
            return
        tracker.request_cancel()
        # A goal still waiting for its pre-plan is never sent: it ends here.
        end_preplan("canceled")
        with state_lock:
            handle = state["handle"]
        if handle is not None:
            handle.cancel_goal_async()

    def publish_initial_pose(pose, covariance) -> None:
        """/initialpose at (x, y, yaw) with variances (x, y, yaw):
        OPERATOR_COV for a hand-placed pose, MATCHED_COV for a scan match."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = MAP_FRAME
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(pose[0]), float(pose[1])
        _, _, z, w = yaw_to_quaternion(float(pose[2]))
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = z, w
        msg.pose.covariance[COV_X] = covariance[0]
        msg.pose.covariance[COV_Y] = covariance[1]
        msg.pose.covariance[COV_YAW] = covariance[2]
        initial_pose_pub.publish(msg)
        with state_lock:
            state["initial_pose_at"] = time.monotonic()

    # --- localising: everything below runs on the worker thread -------------

    def mount_of(frame_id: str):
        """(x, y, yaw) of the scan frame in base_link -- nav.launch.py's
        static base_link -> livox_level -- or None when TF has no such
        transform, and then nothing is matched (THE LIDAR'S MOUNT). Read
        from TF every time, never assumed: whatever AMCL localises through
        is what the matches are converted with."""
        if not frame_id:
            return None
        try:
            tf = tf_buffer.lookup_transform(BASE_FRAME, frame_id, Time())
        except Exception:  # noqa: BLE001 -- no transform: the caller refuses
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        return mount_or_none(pose_from_transform((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w)))

    def scan_pose_in_odom(frame_id: str, stamp: "Time", wait_s: float = 0.0):
        """(x, y, yaw) of the scan frame in odom at the scan's stamp, None if
        TF cannot say. At the stamp only, never the latest: the latest would
        put an older scan where the robot is now, and combine_scans would
        believe it. An unstamped scan has no moment to look up. `wait_s` is
        for the newest scan, whose stamp odom -> base_link may not have
        reached yet; an older scan's transform is in the buffer or never
        will be."""
        if stamp.nanoseconds == 0:
            return None
        try:
            tf = tf_buffer.lookup_transform(ODOM_FRAME, frame_id, stamp, timeout=Duration(seconds=wait_s))
        except Exception:  # noqa: BLE001 -- not in the buffer: this scan is matched alone or not at all
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        return pose_from_transform((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))

    def scan_set(since):
        """ScanSet of the scans ScanRing.pick chooses for a still spell that
        began at `since` (None: not known to be still), combined in the
        newest's frame, with that frame's mount; None if there is no fresh
        scan."""
        entries = scan_ring.pick(since, time.monotonic())
        if not entries:
            return None
        scans = []
        frame = ""
        for index, (raw, _) in enumerate(entries):
            scan = deserialize_message(raw, LaserScan)
            frame = scan.header.frame_id  # the newest's, after the loop
            points = scan_locate.scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                             scan.range_min, scan.range_max)
            if len(entries) == 1:
                pose = None  # alone: there is nothing to relate it to
            else:
                newest = index == len(entries) - 1
                pose = scan_pose_in_odom(scan.header.frame_id, Time.from_msg(scan.header.stamp),
                                         COMBINE_TF_WAIT_S if newest else 0.0)
            scans.append((points, pose))
        combined = scan_locate.combine_scans(scans)
        return ScanSet(combined.points, entries[-1][1], combined.used, mount_of(frame))

    def scan_since_stopped():
        """For a placement or a pre-walk check: the scans since the robot
        last stopped, or the newest alone (ScanRing.pick)."""
        return scan_set(still.since(time.monotonic()))

    def newest_scan_arrived():
        with state_lock:
            newest = state["lidar_raw"]
        return None if newest is None else newest[1]

    def current_locate_map():
        with state_lock:
            return state["locate_map"]

    def believed_pose():
        report = tf_pose()
        return None if report is None else (report["x"], report["y"], report["yaw"])

    def goal_active() -> bool:
        return tracker.active() is not None

    def wait_settled(pose) -> bool:
        deadline = time.monotonic() + RESEED_SETTLE_S
        while True:
            now = believed_pose()
            if now is not None and poses_agree(now, pose):
                # Report it at once rather than on the next tick, so the
                # bridge holds the corrected pose before it reads the result.
                on_tf_tick()
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(RESEED_POLL_S)

    def build_locate_map(msg: "OccupancyGrid") -> None:
        info = msg.info
        o = info.origin.orientation
        if abs(quaternion_to_yaw(o.x, o.y, o.z, o.w)) > 1e-6:
            # map_server writes the yaml's origin yaw here; ours are always 0.
            # A rotated grid would need rotating every point, and nothing makes one.
            with state_lock:
                state["locate_map"] = None
            _emit({"error": "/map has a rotated origin; scan matching is off"})
            return
        occupied = scan_locate.occupied_from_grid(msg.data, info.width, info.height)
        built = scan_locate.build_locate_map(
            occupied, info.resolution, (info.origin.position.x, info.origin.position.y))
        with state_lock:
            state["locate_map"] = built

    worker = JobQueue(_emit)
    localiser = Localiser(scan_locate, scan_since_stopped, current_locate_map, believed_pose,
                          publish_initial_pose, goal_active, wait_settled, _emit)

    # THE CLOUD LOCALISER: which localiser runs, from its status topic. Under
    # it, Set position and the pre-walk check go to cloud_placer, and the idle
    # re-check stands down.
    localiser_watch = LocaliserWatch()
    cloud_placer = CloudPlacer(localiser_watch, publish_initial_pose, believed_pose, _emit)
    cloud_failed = {"at": None}

    def cloud_error(text: str) -> None:
        now = time.monotonic()
        if cloud_failed["at"] is None or now - cloud_failed["at"] >= CLOUD_STATUS_ERROR_EVERY_S:
            cloud_failed["at"] = now
            _emit({"error": text})

    def on_cloud_status(msg: "String") -> None:
        # Never let an exception out: it would end the executor's spin.
        try:
            status = parse_cloud_status(msg.data)
            if isinstance(status, str):
                cloud_error(f"cloud localiser status refused: {status}")
                return
            for line in localiser_watch.add_status(status, time.monotonic()):
                _emit(line)
        except Exception as exc:  # noqa: BLE001
            cloud_error(f"cloud localiser status failed: {exc!r}")

    def check_localiser() -> None:
        try:
            count = node.count_publishers(CLOUD_STATUS_TOPIC)
            for line in localiser_watch.publishers(count, time.monotonic()):
                _emit(line)
        except Exception as exc:  # noqa: BLE001
            cloud_error(f"cloud localiser check failed: {exc!r}")

    # The node publishes RELIABLE + TRANSIENT_LOCAL, depth 1 (as /amcl_pose):
    # the latest status reaches this child however late it starts.
    node.create_subscription(String, CLOUD_STATUS_TOPIC, on_cloud_status, amcl_qos,
                             callback_group=MutuallyExclusiveCallbackGroup())
    node.create_timer(1.0 / LOCALISER_CHECK_HZ, check_localiser,
                      callback_group=MutuallyExclusiveCallbackGroup())
    # IDLE RE-LOCALISING. Its last confirmation and publish hold state_lock,
    # the lock supersede_previous_goal begins a goal's token under, so a goal
    # line cannot slip between "no goal" and /initialpose.
    def place_pose(request: dict) -> None:
        (cloud_placer if localiser_watch.is_cloud() else localiser).place(request)

    def check_pose(request: dict) -> None:
        (cloud_placer if localiser_watch.is_cloud() else localiser).check(request)

    idle_relocaliser = IdleRelocaliser(
        scan_locate, scan_set, newest_scan_arrived, current_locate_map, believed_pose,
        publish_initial_pose, goal_active, still.since, worker.waiting, state_lock, _emit)
    idle_failed = {"at": None}

    def on_idle_tick() -> None:
        # Never let an exception out of a timer: it would end the spin.
        try:
            # Under the cloud localiser an /initialpose would start a 3D
            # locate, and the node tracks by itself: no idle re-check. The
            # publishers are counted afresh, so a node that has just come up
            # is never reseeded before the 1 Hz check has seen it.
            check_localiser()
            if localiser_watch.mode() != "amcl":
                return
            idle_relocaliser.tick(worker.submit_if_idle)
        except Exception as exc:  # noqa: BLE001
            now = time.monotonic()
            if idle_failed["at"] is None or now - idle_failed["at"] >= IDLE_ERROR_EVERY_S:
                idle_failed["at"] = now
                _emit({"error": f"idle re-localise tick failed: {exc!r}"})

    if idle_relocalise:
        # Its own callback group, like the scan feed: the tick looks up TF
        # and must never make /cmd_vel wait. It only ever submits; the match
        # runs on the worker.
        node.create_timer(1.0 / IDLE_TICK_HZ, on_idle_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())

    # --- the walk check (WALK CHECK): its callables run on the worker -------

    def current_walk_goal():
        token = tracker.active()
        with state_lock:
            walk_goal = state["walk_goal"]
        if token is None or walk_goal is None or walk_goal[0] != token:
            return None
        return walk_goal

    def newest_walk_scan():
        """The newest /scan alone -- the robot is moving, so nothing older can
        be put beside it -- gridded as every check's points are, with its
        frame's map pose at its stamp, or the latest within
        WALK_LATEST_MAX_SKEW_S of it (pose_at_scan)."""
        with state_lock:
            newest = state["lidar_raw"]
        if newest is None or time.monotonic() - newest[1] > SCAN_MAX_AGE_S:
            return None
        scan = deserialize_message(newest[0], LaserScan)
        points = scan_locate.scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                         scan.range_min, scan.range_max)
        points = scan_locate.combine_scans([(points, None)]).points
        stamp = Time.from_msg(scan.header.stamp)
        frame = scan.header.frame_id

        def as_pose(tf):
            tr, rot = tf.transform.translation, tf.transform.rotation
            return pose_from_transform((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))

        def at_stamp():
            if stamp.nanoseconds == 0:  # an unstamped scan has no moment to look up
                return None
            try:
                return as_pose(tf_buffer.lookup_transform(MAP_FRAME, frame, stamp,
                                                          timeout=Duration(seconds=COMBINE_TF_WAIT_S)))
            except Exception:  # noqa: BLE001 -- not at that moment: try the latest
                return None

        def latest():
            try:
                tf = tf_buffer.lookup_transform(MAP_FRAME, frame, Time())
            except Exception:  # noqa: BLE001 -- no map transform at all: "no_pose"
                return None
            return as_pose(tf), Time.from_msg(tf.header.stamp).nanoseconds * 1e-9

        pose, source = pose_at_scan(at_stamp, latest, stamp.nanoseconds * 1e-9)
        return WalkScan(points, newest[1], pose, source, mount_of(frame))

    def latest_pose(parent: str, child: str):
        try:
            tf = tf_buffer.lookup_transform(parent, child, Time())
        except Exception:  # noqa: BLE001 -- not there: nothing to measure
            return None
        tr, rot = tf.transform.translation, tf.transform.rotation
        return pose_from_transform((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))

    def latest_odom_wz():
        with state_lock:
            return state["odom_wz"]

    def last_initial_pose_at():
        with state_lock:
            return state["initial_pose_at"]

    # THE 3-D FINDER: requests to nav_stack's cloud_finder_node, answers on
    # its result topic, each find on its own thread (CloudFind.run). Whether
    # one is up is counted with the localiser, once a second.
    finder_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
    finder_pub = node.create_publisher(String, FINDER_REQUEST_TOPIC, finder_qos)
    finder_watch = FinderWatch()
    cloud_find = CloudFind(
        localiser_watch.is_cloud, finder_watch.available,
        lambda body: finder_pub.publish(String(data=json.dumps(body))),
        publish_initial_pose, goal_active, wait_settled, last_initial_pose_at, state_lock, _emit)

    def on_finder_result(msg: "String") -> None:
        try:
            dropped = cloud_find.deliver(msg.data)
            if dropped is not None and dropped != "nothing is waiting for it":
                cloud_error(f"3-D finder answer refused: {dropped}")
        except Exception as exc:  # noqa: BLE001 -- it would end the executor's spin
            cloud_error(f"3-D finder answer failed: {exc!r}")

    def check_finder() -> None:
        try:
            for line in finder_watch.count(node.count_subscribers(FINDER_REQUEST_TOPIC)):
                _emit(line)
        except Exception as exc:  # noqa: BLE001
            cloud_error(f"3-D finder check failed: {exc!r}")

    def run_find(request: dict) -> None:
        try:
            cloud_find.run(request)
        except Exception as exc:  # noqa: BLE001 -- the bridge then hears no answer and says so
            _emit({"error": f"find failed: {exc!r}"})

    node.create_subscription(String, FINDER_RESULT_TOPIC, on_finder_result, finder_qos,
                             callback_group=MutuallyExclusiveCallbackGroup())

    # FLOORS: the cloud localiser's floor. VOLATILE, never latched: the relay
    # outlives nav restarts, and a localiser that starts later must take its
    # floor from its launch (the choice file), never from an old selection.
    floor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE)
    floor_pub = node.create_publisher(String, FLOOR_SELECT_TOPIC, floor_qos)
    set_floor = SetFloor(
        localiser_watch,
        lambda map_id, floor: floor_pub.publish(String(data=floor_select_message(map_id, floor))), _emit)

    def run_set_floor(request: dict) -> None:
        try:
            set_floor.run(request)
        except Exception as exc:  # noqa: BLE001 -- the bridge then hears no answer and says so
            _emit({"error": f"set_floor failed: {exc!r}"})
    node.create_timer(1.0 / LOCALISER_CHECK_HZ, check_finder, callback_group=MutuallyExclusiveCallbackGroup())

    walk_monitor = WalkMonitor(
        scan_locate, current_walk_goal, newest_walk_scan, current_locate_map,
        lambda: latest_pose(MAP_FRAME, ODOM_FRAME), lambda: latest_pose(ODOM_FRAME, BASE_FRAME),
        latest_odom_wz, last_initial_pose_at, _emit)
    walk_failed = {"at": None}

    def on_walk_tick() -> None:
        # Never let an exception out of a timer: it would end the spin.
        try:
            walk_monitor.tick(worker.submit_if_idle)
        except Exception as exc:  # noqa: BLE001
            now = time.monotonic()
            if walk_failed["at"] is None or now - walk_failed["at"] >= WALK_ERROR_EVERY_S:
                walk_failed["at"] = now
                _emit({"error": f"walk check tick failed: {exc!r}"})

    if walk_check:
        # Its own callback group, like the idle tick; it only ever submits,
        # and only into an idle worker, so the match never holds up /cmd_vel
        # or a cancel.
        node.create_timer(1.0 / WALK_CHECK_HZ, on_walk_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())

    def on_map(msg: "OccupancyGrid") -> None:
        # The distance field takes a moment: built on the worker, not here.
        worker.submit("map", build_locate_map, msg)

    # map_server's /map is RELIABLE + TRANSIENT_LOCAL, published once: a
    # Volatile reader started after it would never see it. This is the
    # localisation map AMCL reads -- never /planning_map, which is free only
    # along the walked corridor and would match nothing.
    map_qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    node.create_subscription(OccupancyGrid, "/map", on_map, map_qos)

    # --- LIDAR CALIBRATION: turns on the spot and standing still -------------
    calib_worker = None
    if os.environ.get("NAV_CALIBRATION", "true").strip().lower() not in ("0", "false", "no", "off"):
        import calib_relay
        from sensor_msgs.msg import Imu

        calib_worker = JobQueue(_emit)
        turns = calib_relay.TurnDetector()
        tilt = calib_relay.TiltAccumulator()
        calib = {"seen": None, "imu_n": 0, "error_at": None}

        def calib_error(what: str, exc: Exception) -> None:
            now = time.monotonic()
            if calib["error_at"] is None or now - calib["error_at"] >= SCAN_FEED_ERROR_EVERY_S:
                calib["error_at"] = now
                _emit({"error": f"{what} failed: {exc!r}"})

        def odom_pose(stamp: "Time | None"):
            """base_link in odom at `stamp`, else (stamp None) the latest."""
            try:
                tf = tf_buffer.lookup_transform(ODOM_FRAME, BASE_FRAME, stamp or Time())
            except Exception:  # noqa: BLE001 -- not in the buffer: no pose
                return None
            tr, rot = tf.transform.translation, tf.transform.rotation
            return pose_from_transform((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))

        def match_turn(window) -> None:
            match = calib_relay.match_scans(window.start.payload, window.end.payload,
                                            calib_relay._wrap(window.turned))
            body = calib_relay.turn_line(window, match)
            body["t"] = time.monotonic()
            _emit({"calib_turn": body})

        def on_calib_tick() -> None:
            try:
                with state_lock:
                    newest = state["lidar_raw"]
                if newest is None or newest is calib["seen"]:
                    return
                calib["seen"] = newest
                raw, arrived = newest
                since = still.since(time.monotonic())
                quiet = since is not None and arrived - since >= calib_relay.QUIET_MIN_S
                points = None
                if quiet:
                    # quiet: the scan's own moment, and its points to match
                    scan = deserialize_message(raw, LaserScan)
                    stamp = Time.from_msg(scan.header.stamp)
                    pose = odom_pose(stamp if stamp.nanoseconds else None) or odom_pose(None)
                    points = scan_locate.scan_points(scan.ranges, scan.angle_min,
                                                     scan.angle_increment, scan.range_min,
                                                     scan.range_max)
                else:
                    pose = odom_pose(None)   # moving: only the turn and the stray matter
                window = turns.add(arrived, pose, quiet, points)
                if window is not None:
                    calib_worker.submit_if_idle("calib_turn", match_turn, window)
            except Exception as exc:  # noqa: BLE001 -- a timer must never raise
                calib_error("calibration tick", exc)

        def on_imu(raw) -> None:
            try:
                calib["imu_n"] += 1
                if calib["imu_n"] % calib_relay.IMU_DECIMATE:
                    return
                msg = deserialize_message(raw, Imu)
                now = time.monotonic()
                a, g = msg.linear_acceleration, msg.angular_velocity
                block = tilt.add(now, (a.x, a.y, a.z), (g.x, g.y, g.z), still.since(now) is not None)
                if block is not None:
                    _emit({"calib_tilt": block})
            except Exception as exc:  # noqa: BLE001
                calib_error("calibration imu", exc)

        node.create_timer(1.0 / calib_relay.CALIB_TICK_HZ, on_calib_tick,
                          callback_group=MutuallyExclusiveCallbackGroup())
        imu_node.create_subscription(Imu, calib_relay.IMU_TOPIC, on_imu, qos_profile_sensor_data,
                                     raw=True)
        calib_worker.start()

    # WHEN A WALK GETS STUCK: the planning grid for OTHER WAYS (transient
    # local, like /map: published once by planning_map_server, and again on
    # every load_map), and the costmap clear services.
    def on_planning_map(msg: "OccupancyGrid") -> None:
        with state_lock:
            state["planning_map"] = msg

    node.create_subscription(OccupancyGrid, PLANNING_MAP_TOPIC, on_planning_map, map_qos,
                             callback_group=MutuallyExclusiveCallbackGroup())

    def plan_grid():
        """The newest /planning_map as a route_options.PlanGrid, built once
        per map; None before any arrives or for a rotated one."""
        import route_options

        with state_lock:
            msg, cached = state["planning_map"], state["plan_grid"]
        if msg is None:
            return None
        if cached is not None and cached[0] is msg:
            return cached[1]
        info = msg.info
        o = info.origin.orientation
        if abs(quaternion_to_yaw(o.x, o.y, o.z, o.w)) > 1e-3:
            _emit({"error": "route options: /planning_map has a rotated origin; not supported"})
            return None
        grid = route_options.PlanGrid.from_occupancy(
            msg.data, info.width, info.height, info.resolution,
            (info.origin.position.x, info.origin.position.y))
        with state_lock:
            state["plan_grid"] = (msg, grid)
        return grid

    # THE LOCAL COSTMAP: stored as it arrives, decoded only for OTHER WAYS.
    # Both in one mutually exclusive group, so a full grid and the updates
    # after it are taken in the order they are delivered. RELIABLE +
    # TRANSIENT_LOCAL like the publisher (map_qos), so the last full grid is
    # there from the start.
    from map_msgs.msg import OccupancyGridUpdate

    def on_local_costmap(raw: bytes) -> None:
        now = time.monotonic()
        with state_lock:
            state["local_costmap"] = raw
            state["local_costmap_updates"] = []
            state["local_costmap_at"] = now

    def on_local_costmap_update(raw: bytes) -> None:
        now = time.monotonic()
        with state_lock:
            updates = state["local_costmap_updates"]
            updates.append(raw)
            if len(updates) > LOCAL_COSTMAP_UPDATES_KEEP:
                del updates[0]
            state["local_costmap_at"] = now

    local_costmap_group = MutuallyExclusiveCallbackGroup()
    node.create_subscription(OccupancyGrid, LOCAL_COSTMAP_TOPIC, on_local_costmap, map_qos,
                             callback_group=local_costmap_group, raw=True)
    node.create_subscription(OccupancyGridUpdate, LOCAL_COSTMAP_UPDATES_TOPIC, on_local_costmap_update,
                             map_qos, callback_group=local_costmap_group, raw=True)

    def live_obstacles():
        """(route_options.LiveObstacles, None) from the newest local costmap,
        or (None, why not)."""
        import route_options

        with state_lock:
            full, raw_updates = state["local_costmap"], list(state["local_costmap_updates"])
            age, why = local_costmap_age(state["local_costmap_at"], time.monotonic())
        if why is not None:
            return None, why
        if full is None:
            return None, "only costmap updates, no full grid yet"
        msg = deserialize_message(full, OccupancyGrid)
        frame = msg.header.frame_id
        to_map = latest_pose(MAP_FRAME, frame)
        if to_map is None:
            return None, f"no {MAP_FRAME} -> {frame} transform"
        updates = []
        for raw in raw_updates:
            update = deserialize_message(raw, OccupancyGridUpdate)
            if update.header.frame_id in ("", frame):
                updates.append((update.x, update.y, update.width, update.height, update.data))
        info = msg.info
        o = info.origin.orientation
        live = route_options.LiveObstacles.from_costmap(
            msg.data, info.width, info.height, info.resolution,
            (info.origin.position.x, info.origin.position.y, quaternion_to_yaw(o.x, o.y, o.z, o.w)),
            updates, to_map, age)
        if live.skipped_updates:
            _emit({"error": f"route options: {live.skipped_updates} local costmap update(s) did not fit its grid"})
        return live, None

    def planner_length(request: dict) -> "float | None":
        """PLAN LENGTH's first answer: planner_server's plan length, or None
        (no server, a walk goal active, refused, failed, out of time)."""
        if tracker.active() is not None:
            return None  # never preempt the navigator's own planning
        if not planner_client.wait_for_server(timeout_sec=PREPLAN_SERVER_WAIT_S):
            return None
        done = threading.Event()
        out: dict = {"length": None, "handle": None}

        def on_result(future) -> None:
            try:
                response = future.result()
                if response.status == STATUS_SUCCEEDED:
                    out["length"] = path_length_m(plan_in_map(response.result.path))
            except Exception:  # noqa: BLE001 -- the grid answers instead
                pass
            done.set()

        def on_response(future) -> None:
            try:
                handle = future.result()
                if not handle.accepted:
                    done.set()
                    return
                out["handle"] = handle
                handle.get_result_async().add_done_callback(on_result)
            except Exception:  # noqa: BLE001
                done.set()

        key = uuid.uuid4().bytes
        path_feed.ignore(key)  # not one of a goal's own attempts
        goal = ComputePathToPose.Goal()
        gx, gy = request["goal"]
        goal.goal = stamped(gx, gy, 0.0)
        goal.planner_id = PREPLAN_PLANNER_ID
        start = request.get("start")
        if start is not None:
            goal.start = stamped(start[0], start[1], 0.0)
            goal.use_start = True
        else:
            goal.use_start = False
        planner_client.send_goal_async(goal, goal_uuid=UUID(uuid=list(key))).add_done_callback(on_response)
        if not done.wait(PLAN_LENGTH_PLANNER_S) and out["handle"] is not None:
            out["handle"].cancel_goal_async()
        return out["length"]

    def run_plan_length(request: dict) -> None:
        """PLAN LENGTH: always answered."""
        try:
            try:
                length = planner_length(request)
            except Exception as exc:  # noqa: BLE001 -- the grid still answers
                _emit({"error": f"plan length: planner failed: {exc!r}"})
                length = None
            if length is not None:
                _emit(plan_length_result_line(request["id"], length, "planner", None))
                return
            with state_lock:
                pose = state["pose"]
            _emit(plan_length_grid_job(request, plan_grid(), pose))
        except Exception as exc:  # noqa: BLE001 -- the parent must hear an answer
            _emit({"error": f"plan length failed: {exc!r}"})
            _emit(plan_length_result_line(request["id"], None, None, "failed"))

    def run_route_options(request: dict) -> None:
        try:
            try:
                live, no_live = live_obstacles()
            except Exception as exc:  # noqa: BLE001 -- the disc still answers
                live, no_live = None, f"local costmap unreadable: {exc!r}"
            _emit(route_options_job(request, plan_grid(), live, no_live))
        except Exception as exc:  # noqa: BLE001 -- the parent must hear an answer
            _emit({"error": f"route options failed: {exc!r}"})
            _emit({"route_options_result": {"id": request["id"], "routes": [], "nearest": None,
                                            "back": None, "reason": "failed", "notes": [repr(exc)],
                                            "ms": 0}})

    def run_doorway(request: dict) -> None:
        """THE DOORWAY: always answered, "unknown" when it cannot be read."""
        try:
            try:
                live, no_live = live_obstacles()
            except Exception as exc:  # noqa: BLE001 -- unknown, never silence
                live, no_live = None, f"local costmap unreadable: {exc!r}"
            _emit(doorway_job(request, live, no_live))
        except Exception as exc:  # noqa: BLE001 -- the parent must hear an answer
            _emit({"error": f"doorway failed: {exc!r}"})
            _emit({"doorway_result": {"id": request["id"], "state": "unknown", "reason": repr(exc)}})


    # STAIRS DETECTION: subscribed on the first detect_stairs, and idle
    # between requests (the callbacks only keep the newest bytes while a
    # session runs). The lidar is PointCloud2 while navigating.
    from sensor_msgs.msg import Imu as StairImu
    from sensor_msgs.msg import PointCloud2

    stair_cfg = stair_mount_config()
    stair_cams = stair_camera_config()      # [] unless NAV_CAMERA_SOURCES names robot: then as before
    stairs = {"session": None, "subscribed": False, "lidar": None, "depth": None, "imu": [], "warned": False,
              "cam": None, "cam_subs": [], "cam_depth": None, "cam_info": None, "cam_colour": None,
              "cam_warned": False, "decoder_noted": False}
    stair_lock = threading.Lock()
    if stair_cams:
        _note("stairs detector: robot cameras " + ", ".join(c["name"] for c in stair_cams)
              + " (NAV_CAMERA_SOURCES), read only while a detect_stairs runs")

    def on_stair_lidar(raw) -> None:
        if stairs["session"] is not None:
            stairs["lidar"] = (raw, time.monotonic())

    def on_stair_depth(raw) -> None:
        if stairs["session"] is not None:
            stairs["depth"] = (raw, time.monotonic())

    def on_stair_cam(key: str):
        def on_frame(raw) -> None:
            # arrival time, never the header: the robot stamps its camera
            # frames with its own uptime (248 s in the 11-20 bag)
            if stairs["session"] is not None:
                stairs[key] = (raw, time.monotonic())
        return on_frame

    def stair_cam_subscribe(cfg: dict) -> None:
        """The chosen camera's depth, camera_info and colour, for this
        request only (stair_cam_unsubscribe drops them): a depth stream is
        ~110 Mbit/s on the robot's wire, and all six image topics at once lost
        >90 % of every stream (2026-11-16)."""
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image

        stair_cam_unsubscribe()          # a superseded request's, if it is still winding down
        stairs["cam"] = cfg
        subs = []
        for key, topic, kind in (("cam_depth", cfg["depth"], Image), ("cam_info", cfg["info"], CameraInfo),
                                 ("cam_colour", cfg["colour"], CompressedImage)):
            try:
                subs.append(node.create_subscription(kind, topic, on_stair_cam(key), qos_profile_sensor_data,
                                                     callback_group=MutuallyExclusiveCallbackGroup(), raw=True))
            except Exception as exc:  # noqa: BLE001 -- the camera is never required
                _emit({"error": f"stairs camera {cfg['name']}: cannot subscribe {topic}: {exc!r}"})
        stairs["cam_subs"] = subs

    def stair_cam_unsubscribe() -> None:
        subs, stairs["cam_subs"] = stairs["cam_subs"], []
        for sub in subs:
            try:
                node.destroy_subscription(sub)
            except Exception:  # noqa: BLE001 -- gone already
                pass
        stairs["cam"], stairs["cam_depth"], stairs["cam_colour"] = None, None, None

    def stair_cam_frame(depth_newest, *, with_colour: bool = True):
        """The chosen camera's newest depth frame as (points, origin, camera,
        grey colour image | None), or None (stair_camera.depth_frame_cloud)."""
        import stair_camera
        from sensor_msgs.msg import CameraInfo, CompressedImage, Image

        cfg = stairs["cam"]
        if cfg is None:
            return None
        camera = stair_depth_camera(cfg)
        info = stairs["cam_info"]
        if info is not None:
            ci = deserialize_message(info[0], CameraInfo)
            camera = stair_camera.camera_with_info(camera, list(ci.k), ci.width, ci.height)
        msg = deserialize_message(depth_newest[0], Image)
        cloud = stair_camera.depth_frame_cloud(msg.width, msg.height, msg.encoding, bytes(msg.data), camera,
                                               big_endian=bool(msg.is_bigendian), step=msg.step)
        if cloud is None:
            if not stairs["cam_warned"]:
                stairs["cam_warned"] = True
                _emit({"error": f"stairs camera {cfg['name']}: depth frame not readable "
                                f"({msg.encoding}, {msg.width}x{msg.height})"})
            return None
        gray = None
        colour = stairs["cam_colour"]
        if with_colour and colour is not None and time.monotonic() - colour[1] <= STAIR_FRAME_MAX_AGE_S:
            gray = stair_camera.decode_gray(bytes(deserialize_message(colour[0], CompressedImage).data))
            if gray is None and not stairs["decoder_noted"]:
                stairs["decoder_noted"] = True
                _note(f"stairs camera {cfg['name']}: no RGB hint ("
                      + ("no JPEG decoder: OpenCV or Pillow" if stair_camera.jpeg_decoder() is None
                         else "a colour frame did not decode") + ")")
        return cloud[0], cloud[1], camera, gray

    def on_stair_imu(raw) -> None:
        if stairs["session"] is None:
            return
        try:
            msg = deserialize_message(raw, StairImu)
            a = msg.linear_acceleration
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            with stair_lock:
                buf = stairs["imu"]
                buf.append((t, a.x, a.y, a.z))
                if len(buf) > 600:          # 3 s at 200 Hz
                    del buf[:len(buf) - 600]
        except Exception as exc:  # noqa: BLE001 -- a callback must never raise
            if not stairs["warned"]:
                stairs["warned"] = True
                _emit({"error": f"stairs imu unreadable: {exc!r}"})

    def stair_subscribe() -> None:
        with stair_lock:
            if stairs["subscribed"]:
                return
            stairs["subscribed"] = True
        # The executor rebuilds its wait set on every turn, and its timers
        # turn it several times a second, so subscriptions made here are
        # picked up within a fraction of a second.
        node.create_subscription(PointCloud2, STAIR_LIDAR_TOPIC, on_stair_lidar, qos_profile_sensor_data,
                                 callback_group=MutuallyExclusiveCallbackGroup(), raw=True)
        imu_node.create_subscription(StairImu, STAIR_IMU_TOPIC, on_stair_imu, qos_profile_sensor_data,
                                     raw=True)
        if stair_cfg["depth_topic"]:
            node.create_subscription(PointCloud2, stair_cfg["depth_topic"], on_stair_depth,
                                     qos_profile_sensor_data, callback_group=MutuallyExclusiveCallbackGroup(),
                                     raw=True)

    def stair_cloud(raw):
        """(points (N, 3) float32 in the cloud's own frame, frame_id, stamp)."""
        import survey_map  # numpy: never at module level

        msg = deserialize_message(raw, PointCloud2)
        points = survey_map.xyz_from_cloud(msg.fields, bytes(msg.data), msg.point_step,
                                           msg.width * msg.height, bool(msg.is_bigendian))
        return points, msg.header.frame_id, Time.from_msg(msg.header.stamp)

    def stair_pose_at(stamp: "Time", parent: str = MAP_FRAME):
        """The robot's pose in `parent` (the map; odom: THE ODOMETRY FRAME) at
        `stamp`, or None (STAIR_POSE_MAX_SKEW_S)."""
        try:
            tf = tf_buffer.lookup_transform(parent, BASE_FRAME, stamp, timeout=Duration(seconds=0.2))
        except Exception:  # noqa: BLE001 -- not at that time: the latest, if near enough
            try:
                tf = tf_buffer.lookup_transform(parent, BASE_FRAME, Time())
            except Exception:  # noqa: BLE001 -- no map pose at all
                return None
            skew = abs(Time.from_msg(tf.header.stamp).nanoseconds - stamp.nanoseconds) * 1e-9
            if skew > STAIR_POSE_MAX_SKEW_S:
                return None
        tr, ro = tf.transform.translation, tf.transform.rotation
        return pose_from_transform((tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w))

    def stair_pose_latest(parent: str = MAP_FRAME):
        """The robot's pose in `parent` now (a camera frame's own stamp is the
        robot's uptime, not this clock), or None."""
        try:
            tf = tf_buffer.lookup_transform(parent, BASE_FRAME, Time())
        except Exception:  # noqa: BLE001 -- no map pose at all
            return None
        tr, ro = tf.transform.translation, tf.transform.rotation
        return pose_from_transform((tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w))

    def stair_depth_body():
        """The newest depth cloud in base_link (not levelled) and the camera's
        position there, or None."""
        import numpy as np

        newest = stairs["depth"]
        if newest is None or time.monotonic() - newest[1] > STAIR_FRAME_MAX_AGE_S:
            return None
        points, frame_id, _ = stair_cloud(newest[0])
        tf = tf_buffer.lookup_transform(BASE_FRAME, frame_id, Time())
        tr, ro = tf.transform.translation, tf.transform.rotation
        x, y, z, w = ro.x, ro.y, ro.z, ro.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        origin = np.array([tr.x, tr.y, tr.z])
        return np.asarray(points, float) @ rot.T + origin, origin

    def stair_frame(session: "StairSession", newest, cam_newest=None) -> None:
        """One frame: the lidar cloud `newest` (with the robot camera's depth
        frame when one arrived within STAIR_CAMERA_DEPTH_MAX_AGE_S of it), or
        -- `newest` None -- the camera's frame `cam_newest` alone, at the
        robot's latest map pose (its stamp is the robot's uptime)."""
        accel, points, pose = None, None, None
        # THE ODOMETRY FRAME: odom -> base_link, never the map
        parent = ODOM_FRAME if session.frame == "odom" else MAP_FRAME
        if newest is not None:
            points, _, stamp = stair_cloud(newest[0])
            pose = stair_pose_at(stamp, parent)
            if pose is None:
                session.skip(f"no {parent} pose at the cloud's time")
                return
            t = stamp.nanoseconds * 1e-9
            half = STAIR_IMU_WINDOW_S / 2.0
            with stair_lock:
                samples = [s[1:] for s in stairs["imu"] if abs(s[0] - t) <= half]
            accel = stair_accel_g(samples)
        else:
            pose = stair_pose_latest(parent)
            if pose is None:
                session.skip(f"no {parent} pose for the camera frame")
                return
        depth_points = depth_origin = ground = gray = camera = None
        if stair_cfg["depth_topic"]:
            try:
                depth = stair_depth_body()
            except Exception as exc:  # noqa: BLE001 -- the depth camera is never required
                depth = None
                session.skip(f"depth unreadable: {exc!r}")
            depth_points, depth_origin = depth if depth is not None else (None, None)
        elif cam_newest is not None:
            try:
                frame = stair_cam_frame(cam_newest)
            except Exception as exc:  # noqa: BLE001 -- the robot camera is never required
                frame = None
                if not stairs["cam_warned"]:
                    stairs["cam_warned"] = True
                    _emit({"error": f"stairs camera unreadable: {exc!r}"})
            if frame is not None:
                depth_points, depth_origin, camera, gray = frame
                ground = 0.0               # the robot camera's cloud is floor-referenced
        if points is None and depth_points is None:
            return
        session.add(points, accel, pose, (newest or cam_newest)[1], depth_points, depth_origin,
                    depth_ground_z=ground, rgb_gray=gray, camera=camera)

    def stair_pick_camera(request: dict) -> "dict | None":
        """The configured camera looking most nearly at the request's prior
        edge (stair_camera.pick_camera), the first (front) without one."""
        import stair_camera

        p = request.get("prior")
        edge = None
        if p is not None and len(stair_cams) > 1:
            # THE ODOMETRY FRAME: the caller's own pose, in the prior's frame
            pose = tuple(request["pose"]) if request.get("frame") == "odom" else stair_pose_latest()
            if pose is not None:
                import stair_detector as sd

                edge = sd._from_frame(pose, tuple(p["edge_mid_map"]))
        cams = [stair_depth_camera(c) for c in stair_cams]
        chosen = stair_camera.pick_camera(cams, edge)
        return None if chosen is None else next(c for c in stair_cams if c["name"] == chosen.name)

    def run_detect_stairs(request: dict) -> None:
        """STAIRS DETECTION: always answered, null with a reason when not seen."""
        rid = request["id"]
        try:
            session = StairSession(request, stair_cfg, time.monotonic())
        except Exception as exc:  # noqa: BLE001 -- the parent must hear an answer
            _emit({"error": f"detect_stairs failed: {exc!r}"})
            _emit(detect_stairs_result_line(rid, None, repr(exc), 0))
            return
        with stair_lock:
            previous, stairs["session"] = stairs["session"], session
            stairs["imu"] = []
        if previous is not None:
            previous.superseded = True
        _note(f"detect_stairs {rid}: {request['direction']}, floor_z_m {request['floor_z_m']}, "
              f"prior {'yes' if request['prior'] else 'no'}, up to {request['timeout_s']:g} s"
              + (", odom frame" if request.get("frame") == "odom" else ""))
        last = last_cam = None
        try:
            stair_subscribe()
            cam = None
            if stair_cams and not stair_cfg["depth_topic"]:
                cam = stair_pick_camera(request)
                if cam is not None:
                    stair_cam_subscribe(cam)
            while True:
                now = time.monotonic()
                if session.superseded:
                    _emit(detect_stairs_result_line(rid, None, "superseded", session.frames, session.ms))
                    return
                if session.done(now):
                    break
                newest = stairs["lidar"]
                lidar_fresh = newest is not None and now - newest[1] <= STAIR_FRAME_MAX_AGE_S
                cam_newest = stairs["cam_depth"] if cam is not None else None
                cam_fresh = (cam_newest is not None and cam_newest is not last_cam
                             and now - cam_newest[1] <= STAIR_CAMERA_DEPTH_MAX_AGE_S)
                if lidar_fresh and newest is not last:
                    # the lidar clocks the frames while it is publishing
                    last = newest
                    pair = cam_newest if cam_fresh else None
                    if pair is not None:
                        last_cam = pair
                    started = time.monotonic()
                    stair_frame(session, newest, pair)
                elif not lidar_fresh and cam_fresh:
                    # no lidar cloud: the camera alone (it stands in)
                    last_cam = cam_newest
                    started = time.monotonic()
                    stair_frame(session, None, cam_newest)
                else:
                    time.sleep(0.05)
                    continue
                now = time.monotonic()
                time.sleep(detect_frame_pause(session.done(now), started, now, session.deadline))
            if session.frames:
                _note(f"detect_stairs {rid}: {session.summary()}")
            _emit(session.result_line(time.monotonic()))
        except Exception as exc:  # noqa: BLE001 -- the parent must hear an answer
            _emit({"error": f"detect_stairs failed: {exc!r}"})
            _emit(detect_stairs_result_line(rid, None, repr(exc), session.frames, session.ms))
        finally:
            with stair_lock:
                if stairs["session"] is session:
                    stairs["session"], stairs["lidar"], stairs["depth"] = None, None, None
                    stair_cam_unsubscribe()

    clear_group = MutuallyExclusiveCallbackGroup()
    clear_clients = {service: node.create_client(ClearEntireCostmap, service, callback_group=clear_group)
                     for service in CLEAR_COSTMAP_SERVICES}

    def call_clear(service: str) -> "str | None":
        client = clear_clients[service]
        if not client.wait_for_service(timeout_sec=CLEAR_COSTMAP_WAIT_S):
            return f"not available within {CLEAR_COSTMAP_WAIT_S:g}s"
        answered = threading.Event()
        future = client.call_async(ClearEntireCostmap.Request())
        future.add_done_callback(lambda _future: answered.set())
        if not answered.wait(CLEAR_COSTMAP_CALL_S):
            future.cancel()
            return f"no answer within {CLEAR_COSTMAP_CALL_S:g}s"
        return None

    def run_clear_costmaps(request: dict) -> None:
        _emit(clear_costmaps_job(request, call_clear))

    # STAIRS OBSTACLES: one SetParameters client per costmap node.
    param_clients = {name: node.create_client(SetParameters, f"{name}/set_parameters", callback_group=clear_group)
                     for name in {n for n, _p in STAIRS_OBSTACLE_PARAMS}}

    def call_set_param(target: str, name: str, value: bool, wait_s: float = SET_PARAM_WAIT_S) -> "str | None":
        client = param_clients[target]
        if not client.wait_for_service(timeout_sec=wait_s):
            return f"not available within {wait_s:g}s"
        request = SetParameters.Request()
        request.parameters = [ParameterMsg(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_BOOL, bool_value=bool(value)))]
        answered = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: answered.set())
        if not answered.wait(SET_PARAM_CALL_S):
            future.cancel()
            return f"no answer within {SET_PARAM_CALL_S:g}s"
        results = future.result().results if future.result() is not None else []
        if results and results[0].successful:
            return None
        reason = results[0].reason if results else "no result"
        if "declared" in (reason or "").lower():
            return "absent"
        return reason or "refused"

    def set_bypass(flag: bool) -> None:
        monitor_bypass["on"] = bool(flag)
        _emit({"error": f"stairs: collision monitor {'BYPASSED' if flag else 'back in the path'}"})

    # One switch at a time, in the order the lines came (a FIFO and one
    # worker): a slow "off", or the start-up restore, never lands after the
    # "on" that followed it.
    import queue as _queue
    stairs_jobs: "_queue.Queue" = _queue.Queue()

    def run_stairs_obstacles(request: dict) -> None:
        try:
            _emit(stairs_obstacles_job(request, call_set_param, set_bypass))
        except Exception as exc:  # noqa: BLE001 -- the parent must hear an answer
            monitor_bypass["on"] = False
            _emit({"stairs_obstacles_result": {"id": request["id"], "on": request["on"], "ok": False,
                                               "reason": repr(exc), "absent": []}})

    def restore_stairs_obstacles() -> None:
        # A bridge that died mid-staircase left the layers off in the nav
        # stack, which outlives this child: put them back once it answers.
        try:
            answer = stairs_obstacles_job(
                {"id": 0, "on": True},
                lambda target, name, value: call_set_param(target, name, value, wait_s=STAIRS_RESTORE_WAIT_S),
                lambda flag: monitor_bypass.__setitem__("on", bool(flag)))
        except Exception as exc:  # noqa: BLE001
            _emit({"error": f"stairs: putting the obstacle layers back on at start failed: {exc!r}"})
            return
        body = answer["stairs_obstacles_result"]
        if not body["ok"]:
            _emit({"error": f"stairs: putting the obstacle layers back on at start failed: {body['reason']}"})

    def stairs_worker() -> None:
        while True:
            job, arg = stairs_jobs.get()
            try:
                job(*arg)
            except Exception as exc:  # noqa: BLE001 -- the worker must live on
                _emit({"error": f"stairs obstacles worker: {exc!r}"})

    stairs_jobs.put((restore_stairs_obstacles, ()))
    threading.Thread(target=stairs_worker, name="stairs-obstacles", daemon=True).start()

    # LOADING A MAP: one client per map server, answered on their own group.
    load_map_group = MutuallyExclusiveCallbackGroup()
    load_map_clients = {service: node.create_client(LoadMap, service, callback_group=load_map_group)
                        for service in LOAD_MAP_SERVICES.values()}

    def call_load_map(service: str, url: str):
        client = load_map_clients[service]
        if not client.wait_for_service(timeout_sec=LOAD_MAP_WAIT_S):
            return None, f"{service} is not available within {LOAD_MAP_WAIT_S:g}s (is the nav stack running?)"
        request = LoadMap.Request()
        request.map_url = url
        answered = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: answered.set())
        if not answered.wait(LOAD_MAP_CALL_S):
            future.cancel()
            return None, f"{service} did not answer within {LOAD_MAP_CALL_S:g}s"
        response = future.result()
        if response is None:
            return None, f"{service} gave no response"
        return int(response.result), None

    def run_load_map(request: dict) -> None:
        _emit(load_map_job(request, call_load_map))

    # CHOOSING THE CONTROLLER. Every callback below in its own group, so
    # neither a discovery answer nor a decide tick waits behind /cmd_vel or
    # holds it up.
    # KeepLast(1), reliable, transient local: what Humble 1.1.20's
    # ControllerSelector subscribes with (controller_selector_node.cpp at tag
    # 1.1.20; the device has ros-humble-nav2-behavior-tree 1.1.20). Latched,
    # so a navigator (re)started later still hears the latest choice.
    selector_pub = node.create_publisher(String, CONTROLLER_SELECTOR_TOPIC, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def publish_controller(name: str) -> None:
        msg = String()
        msg.data = name
        selector_pub.publish(msg)

    controllers = ControllerChoice(publish_controller, _emit, _note)
    discovery_group = MutuallyExclusiveCallbackGroup()
    params_client = node.create_client(GetParameters, CONTROLLER_PARAMS_SERVICE, callback_group=discovery_group)
    asking = {"future": None, "at": 0.0}

    def on_plugins(future) -> None:
        try:
            if asking["future"] is future:
                asking["future"] = None
            if future.cancelled():
                return
            response = future.result()
            if response is None:
                return
            controllers.plugins(plugin_names(response.values))
        except Exception as exc:  # noqa: BLE001 -- never out of an executor callback
            _emit({"error": f"controller discovery failed: {exc!r}"})

    def on_discovery_tick() -> None:
        try:
            now = time.monotonic()
            pending = asking["future"]
            if pending is not None:
                if now - asking["at"] < DISCOVERY_CALL_S:
                    return
                # Unanswered: dropped, and asked again on the slow timer.
                asking["future"] = None
                pending.cancel()
            if not controllers.should_ask(now, params_client.service_is_ready()):
                return
            request = GetParameters.Request()
            request.names = [CONTROLLER_PLUGINS_PARAM]
            future = params_client.call_async(request)
            asking["future"], asking["at"] = future, now
            future.add_done_callback(on_plugins)
        except Exception as exc:  # noqa: BLE001 -- a timer's exception would end the spin
            _emit({"error": f"controller discovery tick failed: {exc!r}"})

    node.create_timer(1.0 / DISCOVERY_CHECK_HZ, on_discovery_tick, callback_group=discovery_group)

    # The decide tick's view of the local costmap: the LocalGrid decoded from
    # the stored messages it was built from, rebuilt only when one is new.
    turn_grid = {"full": None, "n": 0, "last": None, "grid": None, "frame": None, "robot": None}
    tight_failed = {"at": None}

    def turn_clearance(now: float) -> "float | None":
        """The nearest lethal cell's distance from base_link inside the turn
        circle (TURN_RADIUS_M), or None: none there, or no fresh costmap or
        transform -- unknown walks normally."""
        with state_lock:
            full, updates = state["local_costmap"], list(state["local_costmap_updates"])
            _age, why = local_costmap_age(state["local_costmap_at"], now)
        if why is not None or full is None:
            return None
        last = updates[-1] if updates else None
        if not (turn_grid["full"] is full and turn_grid["n"] == len(updates) and turn_grid["last"] is last):
            msg = deserialize_message(full, OccupancyGrid)
            info = msg.info
            o = info.origin.orientation
            grid = LocalGrid(msg.data, info.width, info.height, info.resolution,
                             (info.origin.position.x, info.origin.position.y,
                              quaternion_to_yaw(o.x, o.y, o.z, o.w)))
            frame = msg.header.frame_id
            for raw in updates:
                update = deserialize_message(raw, OccupancyGridUpdate)
                if update.header.frame_id in ("", frame):
                    grid.apply_update(update.x, update.y, update.width, update.height, update.data)
            turn_grid.update(full=full, n=len(updates), last=last, grid=grid, frame=frame)
        robot = latest_pose(turn_grid["frame"], BASE_FRAME)
        turn_grid["robot"] = robot
        if robot is None:
            return None
        return turn_grid["grid"].nearest_lethal(robot[0], robot[1], TURN_RADIUS_M)

    def rear_clear() -> bool:
        """Whether REAR_BOX is clear, by the grid and pose turn_clearance()
        just used; no fresh costmap or no pose is not clear."""
        grid, robot = turn_grid.get("grid"), turn_grid.get("robot")
        if grid is None or robot is None:
            return False
        return not grid.lethal_in_box(robot[0], robot[1], robot[2], REAR_BOX)

    def turn_room() -> bool:
        """Whether nothing lethal lies within TURN_ROOM_RADIUS_M of base_link,
        by the grid and pose turn_clearance() just used; no fresh costmap or
        no pose is no room."""
        grid, robot = turn_grid.get("grid"), turn_grid.get("robot")
        if grid is None or robot is None:
            return False
        return grid.nearest_lethal(robot[0], robot[1], TURN_ROOM_RADIUS_M) is None

    rear_said = {"clear": None, "room": None, "at": -math.inf}
    # The last decide tick's answer to "is anything inside the turn circle".
    boxed = {"in": False, "at": -math.inf}

    # WHEN THE STEERING FINDS NO MOVE (tight_spot.py): controller_server's
    # log says so, and the bridge decides what to do about it.
    def on_rosout(msg) -> None:
        try:
            if is_follow_started(msg.name, msg.msg):
                # The wait is over and a retry has begun: a skip pulse still
                # running is spent (tight_spot.FOLLOW_STARTED_TEXT).
                skip_wait.cancel()
                publish_skip_wait()
                return
            if not is_steering_failure(msg.name, msg.msg):
                return
            now = time.monotonic()
            boxed_in = boxed["in"] and now - boxed["at"] <= BOXED_IN_FRESH_S
            # One ask skips one wait: a pulse still running is for the
            # failure before this one (tight_spot.SkipWait.cancel).
            skip_wait.cancel()
            publish_skip_wait()
            _emit(steering_failed_line(boxed_in))
        except Exception as exc:  # noqa: BLE001 -- never out of an executor callback
            _emit({"error": f"rosout callback failed: {exc!r}"})

    # /rosout's publishers are reliable and transient local; a reliable,
    # volatile reader matches them and hears only what is new.
    node.create_subscription(Log, "/rosout", on_rosout, QoSProfile(
        depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE),
        callback_group=MutuallyExclusiveCallbackGroup())

    # The skip flag: IsBatteryLow in the tree subscribes with the system
    # default QoS (reliable, volatile), so it is repeated, not latched.
    skip_wait = SkipWait()
    skip_pub = node.create_publisher(BatteryState, SKIP_WAIT_TOPIC, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))

    def publish_skip_wait() -> None:
        msg = BatteryState()
        msg.percentage = float(skip_wait.value(time.monotonic()))
        msg.present = False
        skip_pub.publish(msg)

    node.create_timer(SKIP_WAIT_REPEAT_S, publish_skip_wait, callback_group=MutuallyExclusiveCallbackGroup())

    def on_decide_tick() -> None:
        try:
            if not controllers.available:
                return  # nothing to choose between: no decoding, no lookups
            now = time.monotonic()
            with state_lock:
                follow_token = state["follow_token"]
                odom_vx = state["odom_vx"]
            active = tracker.active()
            stuck = active is not None and active == follow_token
            # Measured forward speed, if fresh: tight_spot's "not walking".
            forward = None
            if odom_vx is not None and now - odom_vx[1] <= TIGHT_ODOM_FRESH_S:
                forward = odom_vx[0]
            turn_grid["robot"] = None
            clearance = turn_clearance(now)
            boxed["in"], boxed["at"] = clearance is not None, now
            controllers.decide(now, clearance, stuck, forward)
            # The rear, for a backward step (tight_moves.py): on change at
            # once, and again every REAR_REPEAT_S so the bridge can tell fresh
            # from old.
            clear, room = rear_clear(), turn_room()
            if (clear != rear_said["clear"] or room != rear_said["room"]
                    or now - rear_said["at"] >= REAR_REPEAT_S):
                rear_said.update(clear=clear, room=room, at=now)
                _emit(rear_line(clear, room))
        except Exception as exc:  # noqa: BLE001 -- a timer's exception would end the spin
            now = time.monotonic()
            if tight_failed["at"] is None or now - tight_failed["at"] >= TIGHT_ERROR_EVERY_S:
                tight_failed["at"] = now
                _emit({"error": f"controller decide tick failed: {exc!r}"})

    node.create_timer(1.0 / DECIDE_HZ, on_decide_tick, callback_group=MutuallyExclusiveCallbackGroup())

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    worker.start()
    threading.Thread(target=executor.spin, daemon=True).start()
    imu_executor = SingleThreadedExecutor()
    imu_executor.add_node(imu_node)
    threading.Thread(target=imu_executor.spin, name="imu-executor", daemon=True).start()

    _emit({"ready": True})
    try:
        for raw in sys.stdin:
            raw = raw.strip()
            if not raw:
                continue
            command = parse_command_line(raw)
            if isinstance(command, str):
                _emit({"error": f"refused line: {command}"})
                continue
            try:
                if "goal" in command:
                    send_goal(command["goal"])
                elif "follow" in command:
                    follow_route(command["follow"])
                elif "clear_costmaps" in command:
                    threading.Thread(target=run_clear_costmaps, args=(command["clear_costmaps"],),
                                     name="clear-costmaps", daemon=True).start()
                elif "stairs_obstacles" in command:
                    stairs_jobs.put((run_stairs_obstacles, (command["stairs_obstacles"],)))
                elif "route_options" in command:
                    # Its own thread: up to budget_s of search must not hold up
                    # a cancel read after it (OTHER WAYS).
                    threading.Thread(target=run_route_options, args=(command["route_options"],),
                                     name="route-options", daemon=True).start()
                elif "plan_length" in command:
                    # Its own thread (PLAN LENGTH): up to a second for the
                    # planner, then the grid, must not hold up a cancel.
                    threading.Thread(target=run_plan_length, args=(command["plan_length"],),
                                     name="plan-length", daemon=True).start()
                elif "cancel" in command:
                    cancel_goal()
                elif "skip_wait" in command:
                    skip_wait.request(time.monotonic())
                    publish_skip_wait()
                elif "load_map" in command:
                    # Its own thread: a map server slow to answer must not hold
                    # up a cancel read after it (LOADING A MAP).
                    threading.Thread(target=run_load_map, args=(command["load_map"],),
                                     name="load-map", daemon=True).start()
                elif "initial_pose" in command:
                    # Queued, not run here: a match can take seconds, and a
                    # cancel behind it on this thread would wait that long.
                    # Which localiser answers is decided when the job runs, not
                    # here: the mode may be learnt while it waits its turn.
                    worker.submit("initial_pose", place_pose, command["initial_pose"])
                elif "doorway" in command:
                    # Its own thread, like route_options: decoding the local
                    # costmap must not hold up a cancel read after it.
                    threading.Thread(target=run_doorway, args=(command["doorway"],),
                                     name="doorway", daemon=True).start()
                elif "detect_stairs" in command:
                    # Its own thread (STAIRS DETECTION): seconds of frames
                    # must hold up neither a cancel nor the worker.
                    threading.Thread(target=run_detect_stairs, args=(command["detect_stairs"],),
                                     name="detect-stairs", daemon=True).start()
                elif "find" in command:
                    # Its own thread (THE 3-D FINDER): a whole-map search takes
                    # seconds, and must hold up neither a cancel nor the worker.
                    threading.Thread(target=run_find, args=(command["find"],),
                                     name="cloud-find", daemon=True).start()
                elif "set_floor" in command:
                    # Its own thread (FLOORS): it may wait for the localiser.
                    threading.Thread(target=run_set_floor, args=(command["set_floor"],),
                                     name="set-floor", daemon=True).start()
                else:
                    worker.submit("locate_check", check_pose, command["locate_check"])
            except Exception as exc:  # noqa: BLE001 -- one bad command must not end the child
                _emit({"error": f"{next(iter(command))} failed: {exc!r}"})
    finally:
        # The parent is gone or closing: no goal may outlive it.
        try:
            # A goal still in flight is cancelled by on_goal_response once Nav2
            # accepts it, so wait for the tracker to clear, not for one future.
            cancel_goal()
            deadline = time.monotonic() + CANCEL_WAIT_S
            while tracker.active() is not None and time.monotonic() < deadline:
                time.sleep(0.02)
        finally:
            try:
                # A latched FollowPathTight must not outlive the child that
                # chose it: a navigator would keep walking with it.
                controllers.release()
            except Exception:  # noqa: BLE001 -- shutting down regardless
                pass
            worker.stop()
            if calib_worker is not None:
                calib_worker.stop()
            executor.shutdown()
            imu_executor.shutdown()
            tf_listener.unregister()
            node.destroy_node()
            imu_node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
