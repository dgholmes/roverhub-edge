# 23 — Stairs missions: the stairs controller on hardware

## 000. 2026-12-13: the robot's own cameras in the stairs detector (off by default)

The line-up before each flight asks the stairs detector where the flight is.
Until now only the backpack lidar answered, and it does not see the floor
right in front of the feet (under ~1.4 m ahead of base_link): at 20:40 on
2026-12-13, from the PICT 2F–3F landing, standing about 0.55 m before flight
2's first riser and facing it, it saw nothing (detect_stairs 9–12
`not_seen`), most likely for that reason. The X1's front depth module sits
lower (≈ 0.29 m, 12.4° nose down) and sees nearer. It can now **stand in**
for the lidar, not only refine it, **on the approach** — not at the standoff
itself:

- with the first riser **0.65–1.4 m** ahead of base_link (0.35–1.1 m ahead of
  the camera) depth finds the flight alone where the lidar cannot (tested
  0.75, 0.93, 1.2 m with returns under 0.3 m cut, a typical depth minimum
  range; the module's own is unmeasured), and further out both see it;
- at the line-up's **standoff (0.43–0.55 m, body centre to riser)** the riser
  is 0.13–0.25 m from the camera: under its minimum range, with three risers
  not in view face-on. Neither sensor sees the flight there. **The line-up's
  look pose (below) is what covers the 20:40 case.**

**The look pose** (`stairs_alignment.StairsAligner.align`, every mode, going
up). When the detector confirms nothing where the line-up starts, or the
robot starts closer than 0.9 m to the edge, the line-up first plans a walk
to the flight's centre line **1.0 m before the edge** (0.9–1.2 m, whichever
fits), facing it, and detects there with lidar and depth. The target fixed
there is **kept** to the end: a later `not_seen` at the standoff, or a later
detection that differs (a partial view from close), does not replace it, and
the final 0.08 m / 3° (or the flight's width rule) is judged against it. A
later detection that disagrees with the **map** still refuses. Best effort:
no room for the look pose (a small landing), no plan to it, a failed move, or
nothing seen there — the line-up carries on as before (from the map, or what
was seen at the start), never refused for this. The log and
`AlignResult.note` say where the target was seen: `… target from depth seen
from the look pose`. Going down there is no look pose: the walkers already
detect from 1.5 m back.

- PICT 2F–3F landing (tested): arriving 0.7 m past flight 1's top facing
  −80°, flight 2's riser ~1.4 m to the side, landing 1.45 m deep — the look
  pose fits, the detection there is kept, and the line-up ends within
  tolerance of it. With only 1.0 m of landing the look pose does not fit and
  the line-up goes on from the map.
- **The align goal is the look pose** (nav2 and hybrid, going up, with a
  detector): the walkers' Nav2 stop before flight 1 goes to the look
  distance (`StairsAligner.look_goal_m`: 1.0 m, then 0.9, then up to 1.2 m,
  the first that fits the entry's free space), not the standoff. The robot
  arrives there (Nav2 stops up to 0.25 m short, so 1.0–1.25 m out), detects
  once, and closes to the standoff — no step back. A detection confirmed on
  arrival 0.9–1.5 m out counts as the look and is kept the same way (the
  note says `seen from the start pose`; the log says `at the look distance
  -- this target is kept`). No room for it: the goal falls back to the
  standoff as before, and the line-up then backs off to look only if that
  fits. Going down, with the look pose off, or with no detector, the goals
  are unchanged. A landing's line-up is not a Nav2 goal (the aligner plans
  from the step-off pose), so the look pose there is already a forward move.
  Still a step back: a robot Nav2 leaves under 0.9 m from the edge (it
  would have to overshoot its goal), and a plan whose first segment is level
  floor before flight 1 (its line-up goal is still `STEP_OFF_M`).
- A side effect seen in the simulator: from the look pose the standoff is
  straight ahead, so even Nav2 goals alone (0.35 rad yaw tolerance) can now
  finish a 3° line-up there.

**Turning it on.** `NAV_CAMERA_SOURCES=robot` in `robot_bridge/.env` (the one
camera switch), then restart the bridge. A survey started from the console is
not affected: the bridge always passes the survey's own `--cameras` choice.
Only `start.sh` run by hand in a shell with that variable records cameras. `STAIR_CAMERAS` picks the modules (`front` by default, `rear`,
`front,rear`, `off`). Without it, or with a camera that sends nothing, the
detector is the lidar alone, exactly as before.

**What runs** (`nav_relay_process` STAIRS DETECTION, `stair_camera.py`):

- Only while a `detect_stairs` request is open, the relay subscribes to ONE
  depth module on the robot's ROS graph — `/camera/camera2/*` (front) or
  `/camera/camera3/*` (rear): `image_depth` (16UC1 mm), `camera_info`,
  `image_compressed` — and destroys the subscriptions when the request is
  answered. One stream is ~110 Mbit/s on the robot's wire; all six image
  topics at once lost > 90 % of every stream (2026-11-16). No SDK import:
  these are standard `sensor_msgs`, the same topics the survey bags record.
- **Which module:** the one looking most nearly at the map's flight; the
  front one without a prior. Going up and at the foot that is the front
  one; the robot descends facing forward, so going down too. The rear one
  helps only when the next flight is **behind** the robot — a U-turn
  landing before it turns round — and is unmeasured (below), so it is not
  in the default.
- Each depth frame (every 4th pixel: ~19 k points) becomes a cloud in
  base_link with the floor at z = 0, through the module's mount
  (`STAIR_CAMERA_<FRONT|REAR>_*`) and `camera_info`'s intrinsics (the front
  module's 11-20 figures when none has arrived). The floor height comes from
  the mount, not from the image: on the dark office floor on 11-16 the depth
  modules returned no floor at all.
- **Frames:** while the lidar publishes, it clocks the frames at 2 Hz and the
  newest depth frame (arrived within 0.5 s) rides with each. With **no fresh
  lidar cloud**, each new depth frame is a frame of its own, at the robot's
  latest map pose. The robot stamps its camera frames with its own uptime
  (248 s into the 11-20 bag), so the header time is never used.
- **Fusion** (`stair_camera.fuse`): one source seeing the flight is used;
  depth alone is reported with its confidence × 0.8
  (`DEPTH_ALONE_CONFIDENCE`: it has been checked on one real flight). Both
  seeing it and agreeing (edges ≤ 0.30 m, headings ≤ 10°): lidar leads going
  up, depth going down, as before. Both seeing it and **disagreeing** (glass,
  a tilted landing the lidar reads badly, furniture the camera reads as
  steps): the one the map's flight agrees with wins; with no prior, or a
  prior that agrees with both or neither, the direction's leader. The
  alignment still refuses any detection whose `prior_offset.agrees` is false,
  whichever sensor made it.
- **RGB** (the module's colour JPEG, decoded with OpenCV or Pillow if the
  host has one — neither is in `requirements.txt`; without one the hint is
  skipped and logged once): it nudges an agreeing heading. Alone it is never
  a detection: the answer stays null and the reason gains
  `rgb edges only, ascent heading … (mod 180, no position)`. It fires on
  almost any parallel lines (98 % of the 11-20 frames).
- The answer's `source` says `lidar` or `depth`, and the new `camera` field
  `front` / `rear` when depth was used. Every answered request logs what each
  source saw: `detect_stairs N: lidar 0/6, depth 5/6, rgb hints 6; depth alone`.

**Tested** (`tests/test_stair_cameras.py`): lidar `not_seen`, front depth
confirms the flight with the riser 0.75, 0.93 and 1.2 m ahead; at 0.43 and
0.55 m (the standoff) it does not, and the test says so; camera-only frames; real frames from the 11-20 bag
(`tests/fixtures/stair_depth_frames_20261120.npz`, 238 KB) — the real flight
confirmed by depth alone at 2.83 m, riser 0.15–0.16, tread 0.22; the couch and
the glossy floor not stairs, either way; the real colour frame's heading
within 5° of depth's; no cameras configured → the same answers as before.

**Not verified, owed before relying on it:**

- **Nothing on the robot yet.** The relay's ROS half needs rclpy and a robot,
  and is checked here only by reading its source. Watch first that making and
  destroying the camera subscriptions from the request's worker thread, while
  the executor spins and Nav2 goals run in the same child, causes no hang or
  error. Run it at the 2F–3F landing, approaching from ~1.5 m, with
  `journalctl` capturing the `detect_stairs N:` lines.
- `STAIR_DEPTH_TOPIC` (a TF'd PointCloud2) goes through the same fusion: its
  depth-alone detections are scaled × 0.8 too.
- **The front module's x** (0.30 m ahead of base_link) is a guess; its height,
  pitch and roll were measured from the floor in the 11-20 bag. An error in x
  moves every edge the camera reports by the same amount along the robot.
  Measure it with a tape, or by detecting the same flight with the lidar
  and the camera from 1.5–2 m (both see it there) and setting x so the edges
  agree.
- **The rear module is not measured at all** (the front's figures turned
  round). Record it on level floor and run `tools/replay_stair_camera.py` on
  `camera3` (that tool reads `camera2`; change the topic), which fits height,
  pitch and roll from the floor.
- **The pose for a camera-only frame** is the robot's latest map pose, not the
  pose at capture: fine standing at the standoff, up to ~0.1 m off for a
  frame taken walking at 0.3 m/s.
- **Bandwidth and CPU on the Jetson** with Nav2 and the lidar running: one
  depth stream plus colour for a few seconds per flight. Unmeasured.
- **Whether the colour image shares the depth image's field of view** closely
  enough: its intrinsics are taken as the depth image's, scaled. RGB only
  nudges a heading, by at most a quarter of an 8° difference.

## 00. 2026-12-12: `STAIRS_MODE=hybrid` is the default

Three ways to walk a staircase, chosen by `STAIRS_MODE` (only with
`STAIRS_ENABLED=true`):

| Mode | Level ground (approach, landings, exit) | Each flight | Module |
|---|---|---|---|
| `hybrid` (default) | Nav2 goals | the stairs controller's straight walk until level | `stairs_hybrid.py` |
| `nav2` | Nav2 goals | Nav2 goals on the centre line (§0) | `stairs_nav2.py` |
| `controller` | the controller's own walk and turns | the controller (§1) | `stairs_controller.py` |

In every mode: an E-Stop on a flight finishes to the next level ground and
cuts there (`emergency`); a second E-Stop holds the robot standing on the
flight (`balance_stand`, motors on) and calls for help; nothing ever cuts,
lies down or sits the robot on a flight; a deferred E-Stop that finishes past
the top switches the floor after the cut.

**Line-up before every flight** (`stairs_alignment.py`, planner
`stair_align.py`), in all three modes: before the first flight (at the
bottom going up, at the top going down) and on every landing, the robot is
put on the flight's centre line, facing it, within 0.08 m and 3°, 0.55 m
(down to 0.43 m on a small landing) before the first riser. Nothing is sent
onto the flight until that holds; otherwise the step is refused there, with
the planner's reason (in StairsState.alignment and the log).

- **Look pose first** (2026-12-13, going up): when nothing is confirmed
  where the line-up starts, or it starts closer than 0.9 m, it first walks to
  the centre line 1.0 m out, detects there and keeps that target (§000).
  In nav2 and hybrid modes the align goal itself goes there, so the robot
  arrives at the look distance and never steps back for it.
- **Standoff range** (2026-12-12): 0.55 m preferred, then 0.53 … 0.43 m;
  only when none of those fits (or no plan reaches one) **0.60 … 0.90 m** in
  0.05 m steps — further back on level floor, then straight onto the flight.
  Why: on PICT's 3F (map v8) the backend burns the stairwell 0.15 m past the
  top flight's end and the stored grid is blocked 0.13–0.18 m back from the
  edge as well, so nothing from 0.55 m down fits at the top and the descent
  was refused in every mode (`goal_does_not_fit`, 0/27 perturbed starts). Now
  it lines up at **0.60 m** (16/27 perturbed starts round exit_pose; the
  other 11 start with the body already in blocked cells, `start_not_free`:
  all 9 that start 0.45 m from the edge, and 2 at 0.60 m turned 15° and
  0.15 m off the centre line). The refusal names
  the whole range tried ("between 0.43 and 0.90 m … 0.55 m preferred").
- **The straight in** (entry line-ups only, the foot going up and the top
  going down): a standoff counts only if the straight walk from it until the
  body's front reaches the edge is free, except the last 0.20 m before the
  edge across the flight's width + 0.20 m each side (the backend's 0.15 m
  burn plus a 0.05 m grid cell — the stairwell itself on an upper floor).
  Blocked: `approach_blocked`. Landings are not checked this way (their free
  space ends at the next flight).
- **Every walk starts the flight from the standoff chosen**: the controller's
  "on the flight" point (`ENTRY_LEVEL_M`, 0.3 m), its no-climb check
  (`CLIMB_CHECK_M`) and its flight watchdog move back by *standoff − 0.55 m*
  (the hybrid passes its line-up's standoff to the controller); the nav2
  `align` goal going up is placed at the standoff the line-up will aim for.
  The level watch needs a ≥ 10° pitch excursion before level counts, so the
  extra level floor at the start does not fool it; the detector takes no
  standoff (going down it still looks from 1.5 m back).

- **Target**: the map's staircase, refined by the nav relay's stairs detector
  (`NavLink.detect_stairs`, lidar) when it confirms a flight and AGREES with the
  map. A confirmed detection that DISAGREES refuses (the map or the robot is
  wrong). No detection (none seen, an older relay) is not a refusal: the map's
  staircase from the localised pose. The prior sent carries riser and tread
  from the staircase's `steps`; without both a down flight is never confirmed.
- **Going down** the detector sees the drop only from ≥ 1.5 m back, so the robot
  first backs to 1.5 m from the top edge, detects, then lines up.
- **Free space**: at the foot (or the top), the floor's planning grid
  (`planning.pgm`, unknown counts as blocked) with every flight masked from its
  first riser. On a landing: the map's landing (`width_m` read as its depth
  past the flight it comes off) **cut by the lower floor's planning grid** —
  the stairwell's walls stand through every floor, so the grid has them.
  PICT's map says 1.80 m; its grid is free only **1.44 / 1.46 / 1.42 m** ahead
  of flight 1's top edge (at −0.4 / 0 / +0.4 m across), so 1.45 m is what the
  walks use. No grid: the map's depth is trusted, with a warning in the log.
- **The walk-on onto a turning landing** (an L or a switchback; operator's
  rule 2026-12-12): the body's centre stops at least **0.43 m** past the
  flight's last edge (half the body + 5 cm: the hind feet off the step) and
  its front never comes within **0.15 m** of the far side of the landing's
  free space, i.e. at most *free depth − 0.53 m* past the edge (PICT: 0.92 m).
  Level not confirmed by that limit: **hold standing** there and call. The
  controller measures its walk-on from the level event and cuts it to the
  window (on PICT: level ≈ 0.6 m, then ≤ 0.29 m more); the nav2 walk puts its
  step-off goal 0.68 m past the edge (Nav2 stops up to 0.25 m short, still
  ≥ 0.43 m), cut to the window, tops up the last centimetres through the
  drive, and extends (not level yet) through the drive in 0.15 m steps, never
  past the window. The top-up also runs under a deferred E-Stop, so the cut
  happens with the hind feet off the step (simulator, 1.05 m switchback with
  `STAIRS_LEVEL_AT_M` 0.45: every mode cuts 0.43 m or more past the edge,
  `test_estop_on_flight_one_onto_a_tight_landing…`). The step-off goal is at
  least `STAIRS_LEVEL_AT_M` − 0.05 m past the edge (it and the extension then
  reach the level point), and so is nav2's goal past the last flight. A
  straight landing is walked through as before.
- **Refused at the entry, never on the landing**: every landing is checked
  before anything moves, with the same planner, from both ends of where that
  walker stops coming off the flight. The refusal says which landing, its
  free depth and why (`alignment refused: landing_too_small: …` or the
  planner's `goal_does_not_fit` / `approach_blocked` / `no_plan`).
- **The planner** (`stair_align.plan_alignment`) tries square-up, direct and
  via at every standoff first, then the multi-point lattice (turns of 10/30°,
  ±0.05/0.15 m moves, back moves ≤ 0.4 m each and **≤ 1.2 m in all**) at the
  two smallest standoffs; consecutive moves are merged. Every sweep is checked
  against the free space, so it never crosses a masked flight or a blocked
  cell. On a straight strip a 180° turn needs ≈ 0.9 m (the body's turning
  disc); multi-point turns only help where the space is not a plain strip —
  e.g. a 1.0 × 1.0 m L with the robot 0.1 m off: turn −30°, 5 cm forward,
  +60°, 5 cm back, +60° (`test_a_1_m_square_landing_off_centre_needs_a_multi_point_turn…`).
- **Minimum landings** (2026-12-12, round 2: ONE entry rule for every mode,
  `stairs_alignment.walk_on_problem`). Coming off a flight onto a turning
  landing the body's centre must stop between the hind-clear minimum (0.43 m
  past the edge) and *free depth − 0.53 m* (front 0.15 m off the far side),
  **and** past where level is confirmed — `STAIRS_LEVEL_AT_M` (0.6 assumed),
  plus 0.03 m. So a landing needs
  **free depth ≥ max(0.43, STAIRS_LEVEL_AT_M) + 0.03 + 0.38 + 0.15**:
  0.99 m when level is confirmed by the time the hind feet are off, 1.16 m at
  the assumed 0.60 m. Below it every mode refuses at the entry, naming the
  landing, its free depth and the figure it needs.

  Why nav2 "walked" 1.05 m before and the controller needed 1.16 m: only the
  controller checked where level comes. Nav2's step-off had no level point
  in its entry check, and the simulator read level 0.11 m past the top
  (nose/tail heights only), so it passed; with level at 0.6 m on hardware it
  would have held standing on the landing. The simulator now models the
  straddle (`World.straddle_m`: pitch reads 8° until the centre is that far
  past the end), and nav2's step-off and exit goals reach the level point
  (they held standing at the top of every staircase from 0.65 m before).

  **The physical floor** is that window, not the turn: a turn in place
  needs a 0.90 m disc (body 0.76 × 0.37 + 0.02 m margin), and the window
  already asks 0.99 m. For a 90° L: going up the landing's depth along
  flight 1 is the free depth ahead; going down it is the landing's width
  (the across at least 0.90 m for the turn). The simulator's measured free
  depth is its landing less ~0.03 m (grid), so its minima sit one 0.05 m
  step above the formula.

  **Simulator, every mode, minimum landing that walks (m, true depth); 0.05 m
  less is refused at the entry in every cell** (`tests/stairs_landing_sweep.py`,
  config and truth agreeing; walks count only with no wall contact, no turn on
  a step, no cut on a flight):

  | STAIRS_LEVEL_AT_M | 0.43 | 0.45 | 0.50 | 0.55 | 0.60 | 0.65 | 0.70 | 0.75 |
  |---|---|---|---|---|---|---|---|---|
  | formula (free depth) | 0.99 | 1.01 | 1.06 | 1.11 | 1.16 | 1.21 | 1.26 | 1.31 |
  | `hybrid`, `nav2`: switchback up / down | 1.05 / 1.05 | 1.05 / 1.05 | 1.10 / 1.10 | 1.15 / 1.20 | 1.20 / 1.20 | 1.25 / 1.25 | 1.30 / 1.30 | 1.35 / 1.40 |
  | `hybrid`, `nav2`: L up / down | 1.05 / 1.05 | 1.05 / 1.05 | 1.05 / 1.05 | 1.15 / 1.15 | 1.20 / 1.20 | 1.25 / 1.25 | 1.30 / 1.30 | 1.35 / 1.35 |
  | `controller`: up (switchback, L) | 1.05 | 1.05 | 1.10, 1.05 | 1.15 | 1.20 | 1.25 | 1.30 | 1.35 |
  | `controller`: down switchback / L | 1.20 / 1.15 | 1.20 / 1.15 | 1.25 / 1.20 | 1.30 / 1.30 | 1.35 / 1.30 | 1.40 / 1.35 | 1.45 / 1.40 | > 1.45 / 1.45 |

  **The controller going down is dead-reckoned** (`DEAD_RECKON_FRACTION`
  3 %): nothing re-anchors odometry between the top and the bottom (it is
  localised on the upper floor), and the simulator's odometry reads 3 %
  short — 0.14 m on PICT's flight. Without a cut it believed it stopped
  inside the window and truly stood 0.13 m further, and its turn touched the
  wall on a 1.05 m landing. So its window's far end is cut by 3 % of the walk
  from the top line-up (0.13 m on PICT) and the line-up is planned from the
  worst-case true stop too: its minima going down are ~0.13 m larger. The
  hybrid (default) and nav2 plan the landing's line-up on the localiser, so
  their windows are not cut; but the hybrid's walk-on onto a landing is
  still the controller's, on odometry since the last fix, and overshoots
  too. **Measured in the simulator at each minimum (true front clearance at
  the furthest walk-on, rule 0.15 m):** with `STAIRS_LEVEL_AT_M` 0.45 the
  hybrid stops 0.09–0.10 m from the far side (all four cases), the
  controller going up 0.10–0.11 m and going down an L 0.07 m, nav2
  0.135–0.185 m; with 0.60 every mode keeps ≥ 0.146 m. No contact in any
  run. With exact odometry and no cut the controller walks 1.05 m down with
  0.18 m to spare: the shortfall is the simulator's 3 % odometry error
  alone, not the rule. On hardware it is the real drift on a flight
  (unmeasured), so the 0.15 m is a target, not a guarantee, until it is.
  A fix on the landing would remove it.

  **Level later than assumed is safe, not refused**: with the truth 0.10 m
  past `STAIRS_LEVEL_AT_M`, hybrid and controller still walked every landing
  they accepted, and nav2 held STANDING on 42 of 76 (centre 0.49–0.73 m past
  the edge, hind feet off) — never a turn on a step, a cut or a wall. Earlier
  than assumed: everything walks. So set `STAIRS_LEVEL_AT_M` from the
  measurement, rounded **up**.

  **Measure it tomorrow** (H2, going up, on PICT's flight 1): note where the
  bridge logs the level event coming off the flight (the controller's
  `flight done` / nav2's `level`), and the body's centre past the top edge
  then (tape from the top nosing to the hip, or odometry's along − run).
  The largest of three runs, + the 0.5 s hold's creep if read at the start
  of the level stretch, is `STAIRS_LEVEL_AT_M`; the table gives the smallest
  landing at once. PICT (1.45 m) walks in every mode, both ways, at every
  value up to 0.75 m except the controller going down at 0.75 m.
- **The moves**: the controller's turn in place and straight walk (`hybrid`,
  `controller`). In `nav2` mode Nav2 brings the robot to the line-up point,
  and every turn and every straight up to 0.5 m (all moves on a landing) go
  through the bridge's drive channel (the stairs controller's
  `run_primitives` over `/joy` or gRPC, built in nav2 mode for this alone):
  Nav2's goal checker ends a goal within 0.35 rad of its yaw
  (`nav2_quad.yaml`), so goals alone can never make 3°. A drive that will not
  move the robot falls back to Nav2 goals (once per walk, reported) — and the
  3° line-up then refuses.
- **On a landing the line-up is never a Nav2 walk to an approach point**
  (hybrid and nav2): it plans from where the robot came off the flight, the
  pose checked at the entry.
- **The descent's anchor** (`stairs_step.plan_for_staircase`): `exit_pose`
  is "level, past the last riser" — on PICT 0.60 m past it. When both floors
  have a usable placement (confirmed, or `same_source`; never stale) the
  descent's start is carried into the lower floor's frame exactly. Without
  one, the top riser is only ASSUMED (logged at ERROR): every walker backs
  off to see the drop and re-anchors on the detector's confirmed drop edge
  (gap along the flight measured, up to 1.2 m in front or 0.3 m behind;
  across within 0.2 m and heading within 8°), reported in
  StairsState.fallbacks ("descent anchored on the detector's drop edge …
  0.60 m from the top riser"); no confirmed edge, or no detector: refused at
  the top before anything moves.
- `STAIRS_LIDAR_STANDING_HEIGHT_M` (0.567, measured 2026-12-11): the lidar's
  height above the floor standing. Re-measure after a remount.

**Hybrid fallbacks** — decided only on level ground, never with a stop or an
E-Stop pending, never once a foot is on the flight; each is one line in
StairsState.fallbacks and an error line in the log:

- The controller cannot start a flight (no fresh odometry, no level baseline,
  no localised pose, the speed or gait refused, the drive unusable, or a drive
  that does not move the robot within 8 s at the foot): that flight is walked
  with Nav2 centre-line goals (same level gate, deferred E-Stop and yaw cap).
  Level all the way ("no climb") is not a fallback: the step fails.
- Nav2 cannot reach a level goal (`nav2_aborted`, `nav2_rejected`,
  `no_route`, `unreachable`, `no_progress`, `reached_nearest`, `leg_timeout`,
  `off_target`): the controller turns to face it, walks straight, turns to its
  heading — **only if every sweep fits the free space** (2026-12-12): the
  landing's for a landing goal, else the goal's floor's planning grid round
  the robot and the goal with every flight masked (carried into the upper
  floor's frame through the placements for the exit). It does not fit, or
  there is no grid: refused, reported, the robot standing where Nav2 left it
  on level ground. A zone or map refusal (`REJECTED_NAV_*`) or a cancel never
  falls back. The live costmap is not consulted (the grid is the map's).
- The controller's drive will not move the robot for a line-up: its moves go
  out as Nav2 goals.

**StairsState** (shared, additive, no schema bump): `held_standing` (True:
the stopped walk keeps the robot standing — any hold on a flight, and the
nav2 walk's hold wherever it happens; False: it lay the robot down or cut it
on level ground; null while walking), `walker` (`nav2` | `controller`, who
drives now), `fallbacks`, `alignment`.

**The controller's flight drive (2026-12-13).** Driven the way the operator
drives stairs with the handheld remote: forward steady — the climb at
`STAIRS_VX` as a speed (0.64 = `/joy` full stick), the descent at
`STAIRS_DESCEND_VX` (0.2 m/s ≈ stick 0.45) — never slowed for heading. The
heading is put back only with firm turn bursts at `STAIRS_FLIGHT_BURST_WZ`
(1.0 rad/s ≈ turn stick 0.77): one starts 6° off the line, holds until within
2°, and nothing smaller is sent (no trims, no duty cycle, no straightening).
More than 0.15 m off the axis, the line steered for bends 10° back towards it.
It stops and holds standing 40° off the line, or when the height (odometry z)
has not changed 5 cm in 6 s on the stairs proper. The trims it replaced drifted
11–17° off, stalled ~0.3 m up and shook the hind legs on PICT's 2F–3F stairs.
`STAIRS_FLIGHT_YAW_RATE_MAX` is now the nav2 walk's alone; its yaw on `/joy`
goes through the joy closed loop (JOY_CLOSED_LOOP=nav), and how it handles a
trim under the floor is unmeasured.

**Restart**: the hybrid persists where it is (a SIGTERM keeps it); a bridge
restarted with the robot saved on a flight holds it standing and calls for
help (the controller's recovery), and nothing resumes the climb.

**Stops**: in hybrid and controller modes a Stop mission or a take-over on a
flight finishes to the next level ground; past the top of the last flight
going up the floor then switches (the robot is on the end floor). The nav2
walk stops the goal where it is and stands (§0).

**Still needs hardware** (all of this is tested only on fakes and the
simulator, `tests/stairs_sim.py`):

- the whole hybrid on PICT: the controller's flights through `/joy`, the hand-
  over to Nav2 on each landing, the floor switch at the top;
- the line-up loop's reach with the real turn and straight errors, and how
  long it takes, on PICT's 1.45 m landing;
- **where level is confirmed coming off a flight** (`STAIRS_LEVEL_AT_M`,
  0.6 m assumed, every mode) and how far odometry's "along" drifts on a
  flight: the walk-on's far limit and the hind-clear check both read it;
- the detector agreeing at the foot (0.88 m first-riser distance, within
  0.10 m / 4° on the bag), from 1.5 m at the top going down, and its drop
  edge when a descent has no usable placement;
- **nav2 mode's line-up through the drive**: turns below `/joy`'s floor
  (≈ 0.18 rad/s in place) are duty-cycled; how close the real robot gets to
  3° that way is unmeasured;
- that the lower floor's planning grid really shows the stairwell walls at
  the landing's height on other sites (PICT's does);
- the duty-cycled `/joy` trim on a flight (does a 0.1 s tick at 0.37 rad/s
  read as a wobble?).

**The depth camera on real frames (2026-12-12).** The only bag with camera
topics is the 2026-11-20 PICT corridor survey
(`_survey_backups/survey-20261120-113333-2881/cameras/cameras_0.mcap`,
rover-jetson); the 2026-12-11 stairs bag has lidar, IMU, `/joy` and odometry
only. Its front depth module (`/camera/camera2/image_depth`, 640×480 16UC1 mm,
~9 Hz) was replayed through `stair_detector` with
`tools/extract_camera_frames.py` + `tools/replay_stair_camera.py` (on a copy):

- the mount, from the floor in 287 frames: 0.29 m up, 12.4° nose down, 1.8°
  roll;
- **one real flight**, seen at 1030.7–1031.1 s, 2.80–2.86 m ahead: riser
  0.149–0.163 m, tread 0.218–0.233 m, 3–4 steps, width 0.74–0.84 m, heading
  steady within 7°. Placed with the lidar bag's `/Odometry` (same clock), its
  edge lands at (−3.58, −10.40) ± 0.05 m in the survey's own frame across all
  5 frames, ascent heading −98 ± 1°. The survey's map.pcd there holds several
  levels and a sloped band, not a clean profile, so the riser and tread are
  NOT confirmed against a map; by size they match none of the site map's
  PICT flights (SW 0.165/0.30, east 0.152/0.256). One flight, 5 frames: the
  guards below are tuned on that alone;
- **a couch read as a 4-step flight** 1.2–1.9 m ahead in 24 of 1448 frames
  (0.14–0.19 / 0.31 m): its base and back are two upright faces a couch's
  height apart, and the riser between them has no face. Fixed for the depth
  path: `stair_camera.DEPTH_DETECTOR_PARAMS` needs 3 risers in a row seen
  face-on (`DetectorParams.min_riser_faces`, each with ≥ 15 % of the best
  riser's points). The real flight keeps all 5 frames; the couch keeps none.
  The lidar keeps the old rule (its sparse scan can miss a riser);
- **a glossy floor read as a 2.2 m drop edge** (190.5 s, 303.1 s): returns
  0.4–0.7 m under a floor the camera still sees beyond them. Fixed for any
  sensor that passes its height: `detect_drop_edge(sensor_z=…)` counts an
  under-floor return only when its ray crosses floor level past the floor's
  end (`LOS_TOL_M` 0.15). The relay now passes the depth camera's TF origin;
- the RGB heading hint fires on 1418 of 1448 frames, on any parallel lines
  (blinds, tiles, shelves), and disagrees with depth by up to 90° on the
  flight: it is a tie-breaker for a detection, never evidence of one.

These frames now feed the live path too (§000): 11 of them (the flight, the
couch, the glossy floor, every 4th pixel) are the test fixture
`robot_bridge/tests/fixtures/stair_depth_frames_20261120.npz`. The couch
frames are at 817.7, 818.3 and 822.2 s (found by re-running the lidar's
parameters, which still read it as a 3-step flight 1.5–1.9 m ahead).

CSV and plot: `docs/research-notes/_inbox/2026-12-12-stair-camera-replay.*`.

**Capturing camera frames at the stairs** (nothing has been recorded there
yet). Record a survey at the stairwell with the camera set **`front+depth`**
— the survey's own camera recorder, `scripts/survey/camera_bag.sh`, which
writes a second bag beside the lidar bag (`/camera/camera0/image_compressed`,
`/camera/camera2/image_compressed`, `/camera/camera2/image_depth`,
`/camera/camera2/camera_info`, at lowest CPU and disk priority) while the
lidar bag carries `/livox/*`, `/foot_odom/data` and FAST-LIO's `/Odometry`
on the same clock. That is how the 11-20 frames were made; do not hand-roll a
`ros2 bag record` of more image topics (all six at once lost > 90 % of every
stream, and `front+depth` alone already drops ~7 % of depth frames, ~1.2 GB a
minute). Walk the robot to each flight's foot from 3 m, 2 m and 1 m back,
straight on and 20° off, and to each top from 2 m and 1.5 m back; hold 3 s
at each and note the clock time. `camera0` publishes no camera_info, so depth
is `camera2`'s only. Then, on the dev machine, on a **copy** of the bags:

```bash
python tools/extract_camera_frames.py COPY_cameras_0.mcap frames.npz 10 [FROM_S TO_S]
python tools/replay_stair_camera.py frames.npz --csv out.csv --png out.png
```

The replay finds the camera's height and pitch from the floor itself; check
them against the mount before trusting the edge distances. To place a
detection, take the robot's pose from the lidar bag's `/Odometry` at the
frame's time (both bags share the clock); that is the survey's own frame,
not the site map's.

## 0. 2026-12-11: `STAIRS_MODE=nav2` (the default until 2026-12-12)

On 2026-12-11 the stairs controller never moved the legs on rover-jetson,
whose drive channel is `/joy` (`DRIVE_CHANNEL=joy`). Nav2 walks fine there, and
the robot had walked down these stairs the day before with one go-to-point. So,
the operator's call: **a staircase is now walked with ordinary Nav2 goals**, the
way mission legs walk (`robot_bridge/stairs_nav2.py`). Still only with
`STAIRS_ENABLED=true`. The controller described below remains, as
`STAIRS_MODE=controller`.

What `nav2` does:

- The step's entry checks are unchanged: localised, at the entry, turn to face
  the flight, legs switched to normal, battery.
- **Goals on the centre line, one at a time,** each sent as a route leg
  (`NAV_GOTO` through the mission's gate, map and zone checks, and the
  supervisor):
  1. 0.55 m before the first flight's start, facing it, every foot still on
     level ground;
  2. about every 1 m along each flight, facing up (or down) the flight;
  3. on each landing, 0.55 m straight on past the flight it came off, then
     0.55 m in front of the next flight, facing it. Every turn happens with
     the whole body on the landing. Until 2026-12-12 the turn points were on
     the risers themselves, and on PICT's 2F-3F map the landing one sat
     inside the wall's inflation, so Nav2 could not reach it;
  4. `STAIRS_CLEAR_TOP_M` (0.4 m) past the last flight, but never less than
     0.55 m: here it runs from the top riser's edge, not from where the
     pitch reads level.

  Each goal is built from the staircase's own segment endpoints. Each is
  capped at `STAIRS_CLIMB_SPEED_MPS` (0.2 m/s), with a 0.3 m arrival tolerance
  and a time cap of at least 30 s.
- **A goal that fails fails the step**, and the run fails. The robot is left
  standing where Nav2 stopped it. A stuck goal stops; on the stairs it never
  takes a detour. A stop (Stop mission, Take control, low battery) cancels the
  goal, as it does on a leg. Nothing lies the robot down while it is on a
  flight.
- **Floors.** Going up, Nav2 stays on the lower floor's map, where the flights
  lie. On level ground past the top, the active floor is switched to the upper
  floor (the internal `SET_FLOOR` path, as the controller does). Then one last
  goal walks to the staircase's exit pose. Going down, the floor is switched
  to the lower floor **first**, standing at the top, and the descent is walked
  on the lower floor's map. If that switch fails, nothing moves.
- **Dobot's obstacle avoidance stays off** for the whole staircase, including
  between goals.
- **The live obstacle layers are off for the walk.** Facing up a flight, the
  risers mark the costmaps lethal, and the collision monitor would stop the
  robot at the first riser. So before the first goal (going down, before the
  floor switch), the bridge does three things:
  - It sets `enabled: false` on the local `obstacle_layer` and
    `low_obstacle_layer`, and on the global `scan_obstacle_layer` and
    `low_obstacle_layer`, with ROS `SetParameters` from the nav relay. A layer
    the running config does not have is skipped.
  - It bypasses the collision monitor: the relay forwards
    `/cmd_vel_smoothed` instead of `/cmd_vel`. Humble's monitor has no runtime
    switch.
  - It clears both costmaps.

  If the layers cannot be switched off, nothing moves. They are always put
  back on, with the costmaps cleared again, when the walk ends, however it
  ends: done, a failed goal, a stop, an E-Stop, or the bridge shutting down.
  Going up, they also come back on before the exit goal on the upper floor.
  The nav relay also puts them back on when it starts, in case a bridge died
  mid-staircase. Check the bridge log for `live obstacle layers OFF` and then
  `back on`. **The static planning grid must not block the staircase**; that
  is the backend's job.
- Every goal, and the line between goals, is checked against the zones before
  the first goal is sent. A staircase under a stairs zone (or a no-go zone) is
  refused at the entry. Draw no stairs zone over a staircase.

- If the layers cannot be put back on, the step fails, even when the staircase
  was walked. Going up, the exit goal is never sent with them off.
- A step that names a stairs **zone** (`zoneId`) is refused in this mode: its
  polygon covers the flight. Use a staircase (`staircaseId`).
- If the robot stalls on the risers, raise `STAIRS_CLIMB_SPEED_MPS` first.

Safety on a flight (2026-12-12, after the fall of 2026-12-11; spec
`2026-12-12-stairs-modes-detector-alignment-design.md` §1 and §3):

- **An E-Stop on a flight never cuts the motors there.** It is latched at
  once and acked `deferred_until_level`; the goal is not cancelled and the
  robot walks on to the step-off goal. On level ground (seen, see below) the
  goal is stopped and `emergency` sent, unless Release E-Stop came first.
  An E-Stop off a flight cuts as on any walk. The run ends `estop`.
- Only the finishing goals pass the latch: each NAV_GOTO the walk sends while
  finishing is admitted by its own command id, from the run's owner, and the
  Nav2 supervisor keeps driving a goal armed under that owner. Nothing else
  moves the robot under the latch.
- **A second E-Stop on a flight holds the robot standing (`balance_stand`),
  motors on**, and it calls for help every 30 s. So do: a finish past its
  deadline, a finish goal that fails, no progress (< 5 cm in 1.2 s, not at the
  goal), the per-flight watchdog, and no level ground after the extensions.
  It never lies or sits down on a flight. **Stop mission** ends the hold (it
  is accepted under the latch); Take control is refused while the latch is set.
- **Level ground is checked, not assumed** (when an attitude source is wired;
  else arrival counts, as before). A baseline is taken standing at the entry
  (none: refused before moving). The step-off counts only if the pitch reads
  within 4° of the baseline, held 0.5 s while moving, after at least 2 s on
  the flight and a 10° excursion. If not, the robot walks straight on in
  0.15 m steps, up to 0.3 m (zones allowing), else holds. Turns and the floor
  switch come only after.
- On a flight goal the robot walks forward only: no sideways step, no
  turnaround, yaw rate capped at `STAIRS_FLIGHT_YAW_RATE_MAX` (0.15 rad/s) and
  never more than 8° further off the flight's heading.

What it does not do, unlike the controller:

- Nothing about the staircase is saved across a bridge restart.
- A deferred E-Stop that finishes at the **top** sends `emergency` there but
  does **not** switch floor: set the robot's floor and position before it
  walks again.
- Each goal starts with the walk's localisation check (`NAV_LOCATE_CHECK`). A
  check that fails on the stairs fails the step there.

Unverified on hardware:

- AMCL near the top on the lower floor's map.
- The 3-D floor confirmation from the top of the stairs going down.
- The 0.2 m/s cap on a flight.
- That Humble's costmap layers take `enabled` at runtime. If they refuse it,
  the step fails before moving, and the log says which layer refused.

To use the controller again: `STAIRS_MODE=controller` in `robot_bridge/.env`,
then restart the bridge.

The bridge can now walk a staircase itself (`robot_bridge/stairs_controller.py`,
spec `docs/superpowers/specs/2026-12-10-multifloor-and-stairs-design.md` §7 and
§8.3, root repo). **Nothing of it has run on a robot.** This guide is the
procedure for the first sessions (spec §10 H2 and H4) and the list of what is
unverified. Do not turn it on outside these sessions.

## 1. What it does

- Gait `walk`, speed ratio `STAIRS_SPEED_RATIO` (10), forward command
  `STAIRS_VX` (0.64): what the operator used by hand on 2026-11-29.
- One held velocity sequence per flight, heading held on the robot's yaw,
  progress from odometry.
- **Level is relative to a baseline, not to 0°.** Before it sends anything,
  the controller stands at the entry (the bottom going up, the top going
  down) for 1 s and takes the median pitch as the baseline. On 2026-11-29
  level floor read −2.5° and the landing going down −3 to −4.5°, so an
  absolute 4° rule flickered there. "Level" is |pitch − baseline| ≤
  `STAIRS_LEVEL_PITCH_DEG` (4°). The climb is **refused before anything is
  sent** (`stairs_failed: no level baseline …`) when it gets fewer than 5
  fresh pitch readings in that second (no IMU or attitude), when the median
  is more than 8° from 0 (not level ground), or when the readings spread more
  than the threshold (not standing still). It never climbs blind. A stop
  during that second is a stop at the entry.
- **A flight ends** when pitch has been level **continuously** for
  `STAIRS_LEVEL_HOLD_S` (0.5 s) **and** 80 % of the run is covered. One
  reading out of level restarts the hold. Then the robot **walks on**
  `STAIRS_CLEAR_TOP_M` (0.4 m) at flight speed, still level throughout; a
  reading out of level restarts the whole rule. Going up on 11-29, the body
  read +13° for ~45 s straddling the top, and level only ~10 s after the
  height stopped rising, with the hind legs still on the stairs. The walk-on
  gets them off the last step before a landing's turn in place, the floor
  swap, or a deferred E-Stop's motor cut. Until it is done the robot counts
  as on the flight, so the E-Stop stays deferred and the state guard stays
  up. The finishing deadline includes it. It runs after every flight, up and
  down.
- Landings: walk to the turn point, turn in place, re-align. It never turns or
  reverses on a flight.
- At the end it switches floor (`SET_FLOOR`'s internal path).
- Safety (§7): on a flight, every stop (E-Stop, Take control, Stop mission,
  low battery) **finishes to level ground first**. The deadline is the
  remaining distance / `STAIRS_CLIMB_SPEED_MPS` × 2 + 5 s. The E-Stop is
  latched at once and acked with `{"deferred_until_level": true, "deadline_s": n}`.
  If the deadline passes, the robot falls, attitude goes stale, it makes no
  progress (< 5 cm in 1.2 s) or a motion fails, it does a **safe stop** where
  it is: on a flight it stops the stream and **holds standing
  (`balance_stand`), motors on** (2026-12-12, after the fall of 2026-12-11; on
  level ground it is still `ready`, a slow lie-down). It never sends `passive`
  or `ready` on a flight. A fall is logged; the motors are not cut. Then it says "계단에서 멈췄습니다.
  도와주세요. / I've stopped on the stairs. Please help." every 30 s, until
  someone takes control or the run is stopped. The console shows it as an
  alarm: LiveOps' stairs banner reads "Rover stopped on the stairs — safe
  stop, needs help" with the staircase, the flight and the reason, and the
  site's alert bell gets one critical entry linking to LiveOps. Both come from
  StairsState (`phase: safe_stopped`, `finishing_reason`). (2026-12-10 to
  12-12 the safe stop on a flight was `ready`; before that it held standing,
  as it does again now.)
- **A second console E-Stop on the flight holds the robot standing — it never
  cuts the motors there (2026-12-12; this replaces the 2026-12-10 "cut motors
  now" decision after the fall).** The first press latches and defers to level
  ground, as above, and StairsState says `estop_deferred: true`. A second ESTOP
  (a different `command_id`; a QoS redelivery of the first does not count)
  stops the climb's stream and holds `balance_stand`, motors on. The ack is
  `{"held_on_flight": true}`, the reason `estop_hold: …`, and the robot calls
  for help. Stop mission ends the hold. ⚠️ The console still labels that
  press **Cut motors now** and reads `motors_cut_on_flight`; the frontend has
  not been updated.
- A restart mid-flight does not resume. The bridge stops the stream and holds
  standing (`balance_stand`) and calls for help until someone takes control.
- **The climb walks forward only.** On a flight `vy` is 0 and the yaw trim is
  capped at `STAIRS_FLIGHT_YAW_RATE_MAX` (0.15 rad/s); turns happen on
  landings. In controller mode the climb drives through the bridge's drive
  channel (the /joy stick, as the operator did by hand), so its lowest turn
  rate is the stick's floor, ~0.18 rad/s, above that cap: unverified.
- **An E-Stop on the LAST flight (decided 2026-12-10).** The robot finishes
  to the top (or bottom), the controller sends `emergency` there, and only
  then does the bridge switch floor. The switch moves nothing (map servers,
  zones, `/initialpose`, a 3-D locate), and it is the one floor change an
  E-Stop does not refuse: the robot is on the end floor, and leaving nav, the
  zones and the saved pose on the start floor would put every later goal and
  Set position in the wrong frame. The motor cut never waits on the switch.
  The run ends `estop` either way. If the switch fails, the step's reason says
  `floor NOT switched`: set the robot's floor and position (`SET_FLOOR` with
  its position) before it walks. The robot is marked not localised only when
  the map load or the 3-D check failed; a switch refused before it started
  (floor not held, stale building record) leaves the device on the start
  floor still reporting its old pose, so read the reason. No help call
  follows, because the motors are already cut on level ground. An E-Stop on
  an earlier flight stops on the landing and never switches floor. The
  alternative, switching first and cutting after, was rejected: it holds the
  motors live on level ground for up to 15 s (`SET_FLOOR_BUDGET_S`).

**The handheld remote's E-Stop is outside all of this.** It cuts the motors
instantly, on a flight too. Use it only when the robot is about to fall.

## 2. Settings (`robot_bridge/.env`)

| Key | Default | Meaning |
|---|---|---|
| `STAIRS_ENABLED` | `false` | Off: every Stairs step is refused (`stairs_not_supported_by_sdk`) |
| `STAIRS_SPEED_RATIO` | `10` | Speed % during the climb (restored after) |
| `STAIRS_VX` | `0.64` | Forward command on a flight; landings use 60 % of it |
| `STAIRS_CLIMB_SPEED_MPS` | `0.2` | Ground speed, **for the finishing deadline only**. An estimate from 11-29 |
| `STAIRS_YAW_SIGN` | `1` | Which way a positive yaw rate turns the robot on the raw stream |
| `STAIRS_LEVEL_PITCH_DEG` | `4` | Level = pitch within this of the baseline taken at the entry (1–9) |
| `STAIRS_LEVEL_HOLD_S` | `0.5` | How long pitch must stay level, without a break, to end a flight |
| `STAIRS_CLEAR_TOP_M` | `0.4` | Walk-on past the level point, still level, before turning or swapping floor. In nav2/hybrid the step-off goal past the top is never less than 0.55 m (0 does not remove it) |
| `STAIRS_LEVEL_AT_M` | `0.6` | Where level is CONFIRMED coming off a flight: the body's centre this far past the edge (level hold included). Every mode refuses a turning landing at the entry when it has no room to stop past this (§00, minimum landings). Assumed; measure it and round up |
| `STAIRS_MODE` | `hybrid` | `hybrid`, `nav2` or `controller` (§00) |
| `STAIRS_FLIGHT_YAW_RATE_MAX` | `0.15` | `nav2` mode: yaw cap on a flight (rad/s). Not used by the controller since 2026-12-13 |
| `STAIRS_DESCEND_VX` | `0.2` | Controller: the descent's steady forward speed on a flight (m/s; ≈ `/joy` stick 0.45) |
| `STAIRS_FLIGHT_BURST_WZ` | `1.0` | Controller: the yaw rate of a steering burst on a flight (rad/s; ≈ turn stick 0.77) |
| `STAIRS_LIDAR_STANDING_HEIGHT_M` | `0.567` | The lidar's height above the floor standing, for the stairs detector |
| `NAV_CAMERA_SOURCES` | off | `robot`: the stairs detector may read the robot's depth modules (§000). The one camera switch |
| `STAIR_CAMERAS` | `front` | Which depth modules: `front`, `rear`, `front,rear`, `off` (only with `NAV_CAMERA_SOURCES=robot`) |
| `STAIR_CAMERA_FRONT_X_M` / `_Y_M` / `_HEIGHT_M` / `_PITCH_DEG` / `_ROLL_DEG` / `_YAW_DEG` | `0.30` / `0` / `0.29` / `12.4` / `1.8` / `0` | Front depth module's mount (height over the floor; x not measured) |
| `STAIR_CAMERA_REAR_…` | `-0.30` / `0` / `0.29` / `12.4` / `0` / `180` | Rear module's mount: not measured |
| `STAIR_DEPTH_TOPIC` | empty | A depth camera's PointCloud2 instead (any frame TF knows); when set the robot's modules are not read |

The staircase comes from START_MISSION's `staircases` param (the backend sends the
entries the route uses), else from `staircases.json` beside the map's `zones.json`, which
the multi-floor map work writes when the map is sent to the robot.

## 3. Before any session

1. `scripts/preflight.sh`, and DDS must read a healthy rate. The pitch comes
   from the DDS IMU when it is fresh, otherwise from gRPC `ori_body` at 10 Hz.
2. Robot tethered. Operator at the handheld remote, remote **off**
   (`/joy` is the bridge's) but in hand. A spotter on the stairs below the robot.
3. Logs: `journalctl -u roverhub-bridge -f | tee` into
   `docs/research-notes/_inbox/YYYY-MM-DD-stairs-<test>.log` (root repo).
4. `STAIRS_ENABLED=true` only for the session; set it back to `false` after.

## 4. H2 — one flight, up and down

**H2.0 — zero displacement first, in the tethered test space.** Nothing in
it leaves the spot:

- **Yaw sign.** Take control and send a DRIVE with `vx 0, vyaw +0.3` for
  2 s. It goes over the same raw velocity stream the controller uses. Read
  the telemetry yaw (`ori_body[2]`) before and after. If it increased, keep
  `STAIRS_YAW_SIGN=1`; if it decreased, set `-1`.
- **Refusals.** With `STAIRS_ENABLED=true`, start a mission whose Stairs step
  names the staircase while the robot stands away from its entry. It must be
  refused `notAtStairsEntry` with nothing moving. Then try a wheel robot or
  a non-climbable staircase, if you have one: also refused before moving.
- **Pitch source.** Standing still, send a STATIC_POSE with pitch 10°, then
  read the bridge log's stairs odometry pitch (or `rpy` on `lower_state`). It
  must read about 10° with the right freshness. Every flight-end and
  "no climb" decision rests on this reading: a flat or stale pitch makes the
  robot think it is on level ground.
- **The help call.** Run `python -c` against `VoiceLines.say("stairs_help",
  ignore_estop=True)` on the device, or leave a deadline test (H4) for it.
  Listen to the clip once.

**H2.1 — one flight up, spotted, on the real stairs** (not the confined test
space: this one moves). A Stairs step on the first flight only (a zone, or a
one-flight staircase). Record:

- time per flight and the robot's measured ground speed (sets
  `STAIRS_CLIMB_SPEED_MPS`);
- the pitch trace, the baseline the log reports (`level baseline … deg`),
  when the flight was judged level and where the walk-on ended;
- lateral drift at the top;
- how many sequences it opened (`velocity_driver` rpc count in the log).

**H2.2 — the same flight down.**

## 5. H4 — safety, each on its own run

| Test | Expect |
|---|---|
| Console E-Stop mid-flight (both modes) | Ack `deferred_until_level`. The robot reaches level ground on the landing or top, then goes `passive`. Time the stop from arrival |
| Console E-Stop twice mid-flight (spotter ready below) | The first press as above. The second: ack `held_on_flight`; the robot stops and stands (`balance_stand`) on the flight, motors on, and calls for help. Stop mission ends the call |
| Take control mid-flight | The command waits. The robot finishes the flight, then control is handed over. The run ends `stairsInterrupted` on a landing |
| Simulated low battery (raise `SAFETY_MIN_BATTERY_PCT` above the reading) mid-flight | Finishes the flight, lies down (`ready`) on level ground, run ends `lowBattery` |
| A person steps onto the flight ahead | **Not testable yet**: no obstacle reading is wired (§6) |
| Deadline (temporarily set `STAIRS_CLIMB_SPEED_MPS=1.0` so the deadline is short, then raise `SAFETY_MIN_BATTERY_PCT` above the reading mid-flight) | Safe stop: holds standing (`balance_stand`) on the flight and calls for help every 30 s. LiveOps shows "Rover stopped on the stairs — safe stop, needs help" and the alert bell rings once. **Stop mission** ends the call (Take control too, unless an E-Stop is latched: the latch refuses Take control, so use Stop mission). A Take control already waiting when the deadline passes gets the robot at once, standing on the flight |
| Console E-Stop during that safe stop | Latched; the motors are **not** cut on the flight (ack `holding`), however many times it is pressed. Only the remote's E-Stop cuts there |
| `systemctl restart roverhub-bridge` mid-flight | The stream drops and the robot stops standing (velocity tail). After the restart the bridge holds standing and calls for help; it does not resume |

## 6. What is unverified, or not built

- **Everything on hardware.** This covers the yaw sign, the climb ground speed,
  whether a 10 Hz gRPC pitch is enough for the 0.5 s level rule, and whether
  pitch reads level on a landing as expected. It also covers how long
  `balance_stand` holds on a 30° flight (the safe stop there since
  2026-12-12).
- **The obstacle detector is not wired.** `obstacle_ahead()` is injected as
  `None`, so the "Excuse me" wait and its 60 s safe stop exist and are tested
  on fakes, but nothing feeds them. The rule (lidar points above the stair
  profile in the corridor ahead) is still to be written.
- **The descent anchor.** Going down, the robot is localised on the upper
  floor, so its pose on the staircase is anchored at the top of the last
  flight. This assumes `exit_pose` sits there; the gap is unknown without the
  building placements. It steers on odometry alone until the floor switch.
  The pose for the floor switch does not use this anchor (see "The floor
  switch's pose").
- **Dobot's own obstacle avoidance** is not touched during a climb. Check
  whether it stops the robot at the first riser; if it does, it must be held
  off for the flight as `nav_avoidance` does for Nav2 walks.
- **After a hold is released on a flight**, the bridge refuses every lie-down or
  E-Stop motor cut until the robot reads level again (within 4° of the last
  climb's baseline). The person who took over walks it off; nothing automatic
  does. After a bridge restart there is no baseline, so this falls back to
  absolute 0°, and a −2.5° bias leaves only 1.5° of margin.
- **The baseline belongs to one pitch source.** The pitch comes from the DDS
  IMU while it is fresh (0.3 s) and from gRPC `ori_body` otherwise
  (`stairs_wiring.make_odometry`). If the two read different biases and the
  source changes mid-climb, the level rule is off by the difference. A
  gRPC-only host still gets a baseline from `ori_body`, so "no IMU" refuses
  only when there is no fresh pitch at all. Check in H2.0 that both sources
  read the same on level floor.
- **The walk-on distance is a guess.** 0.4 m is about the body length, chosen
  from 11-29's log. Measure it on the stairs: the hind feet must be on level
  ground when the landing turn starts. It assumes the landing is at least
  that deep past where pitch reads level.
- **A long straddle at the top may end in a safe stop.** On 11-29 the body
  read +13° for ~45 s at the top and level only ~10 s after the height
  stopped rising. If the robot keeps walking at flight speed (~0.2 m/s) for
  those 10 s, it passes the flight's end + 1.0 m (`FLIGHT_OVERRUN_M`) + the
  walk-on while still reading +13°, and holds standing and calls for help.
  If it creeps there, as the 11-29 timing suggests, it finishes and walks on.
  Both cases are tested on fakes; the ground speed at the top is for H2.1 to
  measure before the overrun limit is changed.
- **The safe-stop alarm is the console's, not the backend's.** LiveOps' banner
  and the alert bell's entry are derived in the browser from StairsState on
  /state; no incident is stored on the backend. A console opened while the
  robot still calls shows both; once the stop is released, only the bell
  entries already raised in a console remain there. The
  step's `speedRatio` is ignored; the climb uses `STAIRS_SPEED_RATIO`.
- **Two consoles pressing E-Stop at once.** The bridge takes any ESTOP with a
  new `command_id` that arrives while one is deferred as the second press, so
  the robot holds standing where it is rather than finishing. Nothing cuts.
- **A console E-Stop after a released safe stop** (someone took control and is
  walking the robot off the flight) latches but never cuts the motors there,
  however many times it is pressed. Use the remote's E-Stop.
- **Releasing a latched hold from the console.** While a mission holds
  control, Release E-Stop is refused (an operator: `REJECTED_NOT_CONTROL_OWNER`)
  and Take control is refused by the latch. Stop mission is the way out: it
  ends the run, and the robot stays standing and latched; once the run has
  released control, Release E-Stop should work. Tested on fakes only up to
  the stop; not tried on a robot.
- **The height cue is not wired.** The level rule could also require the
  3-D localiser's height within 0.08 m of the landing's; that height does not
  reach the bridge (`/amcl_pose` is 2-D), so pitch decides alone.
- **The floor switch's pose.** The controller passes the robot's pose in
  the frame of the floor it is leaving, dead-reckoned from odometry. That is
  the lower floor's frame going up, and the upper floor's from the fix at the
  start of a descent. The floor switcher carries the pose through both
  floors' placements when both are usable. Usable is the backend's rule
  (shared `maps.placement_problem`): confirmed, or proposed from the floor's
  own survey (`same_source`), and never stale. Without usable placements it
  falls back to the old estimate. That estimate is `exit_pose` plus the
  offset from the top of the last flight. It assumes `exit_pose` stands at
  that top, though the map allows up to 1.5 m between them. On fakes the old
  estimate was 0.6 m off for a staircase whose exit pose stood 0.6 m past the
  last riser. The 3-D locate (≤ 3 m) still confirms the pose. The
  cross-repo test (root `tests/integration/test_edge_climbs_two_floors.py`)
  proves the handoff on fakes: the swap is accepted after a climb with nav
  halted, and its `busy` check stays quiet. Unverified on hardware.
- **The start-floor check is inert.** The controller refuses a staircase from
  any floor but its start floor, but only when it is given the active floor.
  `main.py` passes none yet, because the floors work has no public reader. The
  "no climb" rule catches it instead: a flight that stays level for 1 m stops
  on level ground. That rule trusts the pitch reading.
- **The guard after a released hold** clears once the robot reads level for
  0.5 s **and** is 0.5 m from where it was held. Check on the stairs that
  `ready` (lying) on a flight never reads level.
- **Resume after a stop mid-staircase is not supported.** A stop on an
  intermediate landing ends the run.
- **The built-in help clip** (`robot_bridge/voice_lines/stairs_help.pcm`) was
  rendered with the door-prompt TTS (MeloTTS + Kokoro), but nobody has
  listened to it on the robot. A site can replace it with a `stairs_help`
  clip, as it does the door lines. This needs `shared/schemas/sites.py` and the
  root repo's `tools/voice_lines/render.py` to learn the key.
