# 23 — Battery return: what the robot does and how to test it

**Goal:** know what a patrol does when its battery runs short, and test stage 1a on a robot.
Stage 1a covers routes on one floor. The robot walks home, lies down and waits for a battery
swap. A person presses **Continue**, and the patrol carries on from where it stopped.

Design: `docs/superpowers/specs/2026-12-10-battery-return-and-resume-design.md` (root repo).
Plan: `docs/superpowers/plans/2026-12-10-battery-return-stage-0-1a.md`. Wire contract: shared
schema `0.0.46` (`energy.py`, `runs.StartMissionPartParams`, `RunCheckpoint`).

**Status 2026-12-10:** built and tested against fakes (edge `feat/battery-return`). It has not
run on a robot yet. §4 is the first hardware session.

---

## 1. When it is on

All three must hold. Otherwise a run behaves exactly as before 0.0.46: under
`SAFETY_MIN_BATTERY_PCT` it ends `aborted / lowBattery`, and with no reading it ends
`aborted / batteryUnknown`.

- START_MISSION carries `battery.enabled` **and** a `home`. The backend adds them from the
  site's battery settings and the floor's map home.
- `SAFETY_MIN_BATTERY_PCT` on the device is above 0. A gRPC-only host at 0 has no battery
  reading, so there is nothing to decide with.
- The program is a **route**: legs, actions and waits, as the route editor compiles them.
  Block programs get battery return in a later stage.

## 2. What the robot does

**Before every leg** it asks: can it walk this leg and then walk home, arriving with at least
*Arrive home with* (default 20 %)? The cost uses the robot's drain profile × the margin (1.3).
The battery reading used is the lowest upright reading of the last 60 s.

Path lengths, best first:

1. The backend's grid length from each waypoint to home (`home_paths_m`).
2. The Nav2 relay's planner. It is asked only while no walk is active, because asking
   mid-walk would preempt the walk.
3. The relay's own grid A*.
4. A straight line × 1.5, if the relay does not answer.

**While walking**, it asks every 5 s whether it can still get home from here. It turns back
when it would arrive 3 points under the minimum.

**When the answer is no:**

1. It records a `checkpoint` naming the first step not yet done.
2. It says "Battery low. Returning home…".
3. It cuts the leg and walks home on Return home's path. The goal's purpose is
   `battery_return`, and the battery tier is drive-home, so it keeps walking down to
   `SAFETY_DRIVE_FLOOR_BATTERY_PCT` (5 %).
4. At home it lies down at `ready` (never `passive`), releases control and says
   "Battery change needed.".
5. The part ends `suspended / batteryReturn`.

| What happens on the way home | Result |
|---|---|
| Arrives | lies down, `suspended / batteryReturn` |
| Fails 3 times (blocked) | lies down where it is, `suspended / batteryReturnBlocked` |
| Battery under 5 % | lies down where it is, `suspended / batteryCritical` |
| Battery reading lost | lies down where it is, `suspended / batteryUnknown` |
| Take control | the walk stops, the person has the robot, `suspended / takenOver` |
| E-Stop | pauses (phase stays `battery_return`); Release E-Stop, then **Resume** walks home again, never the mission |
| Stop mission | the walk is cut, `aborted / stopped` |

**Under 15 % mid-mission** (`SAFETY_MIN_BATTERY_PCT`), it walks home if home is affordable
above 5 %. Otherwise it lies down where it is (`suspended / lowBattery`). If the reading
disappears, it lies down (`suspended / batteryUnknown`). Either way the checkpoint is saved.

**No path home at all** (the planner and the grid both say there is no route): a leg that
leads further from home is not started. The run pauses as blocked with
`battery_no_path_home`, for a person to look at.

**Continue** starts the next part (`part` 2, `resume_from` = the checkpoint). Before standing
up, the bridge checks:

- The battery covers the first leg and the walk home. If not, it refuses with
  `REJECTED_BATTERY_RETURN`.
- The checkpoint's pose can be reached, or a later waypoint can. If neither, it refuses with
  `REJECTED_CHECKPOINT_UNREACHABLE`.

Then it walks back to the pose (purpose `approach`), if the checkpoint has one, and carries on
from the checkpoint's step. A checkpoint has a pose only when the leg has a drawn path or a
gait step, or when it was at a waypoint's actions.

If the walk back fails, the robot moves on to the next waypoint it can reach. Each waypoint it
passes over gets a `task_skipped` event. If no waypoint can be reached, the part ends
`failed / checkpointUnreachable`.

The part's events are numbered from `seq_start` and stamped `part`. A part after the first
sends `part_started`, never a second `run_started`.

## 3. Safety rules this keeps

- Nothing moves under the E-Stop latch. An E-Stop during the walk home holds it until
  Release E-Stop **and** Resume.
- No automation sends `passive`. A battery return always ends lying at `ready`.
- With battery return off, nothing changes (the `aborted` endings above).
- **The 1.5 m clear zone (guide 22 §9) applies to the walk home and the walk back**, as to
  any walk. The operator holds it.

## 4. Hardware test — stage 1a (one floor, one route)

The space must be clear for a real walk: the robot leaves its route and walks home. Keep the
remote in hand, with the 1.5 m clear zone (guide 22 §9).

**Setup**

1. Both the backend and the device run the battery-return builds (schema 0.0.46).
   `preflight.sh` must be green, and `SAFETY_MIN_BATTERY_PCT=15`.
2. The floor has a **map home** at a clear spot (Map › Overview). The robot is placed and
   localised on that map.
3. A route of 3 or more waypoints, each a few metres apart, with a photo at waypoint 1.
4. In Organization › Sites › battery settings, set **Arrive home with to 90 %**. Start with
   the battery around 93–95 %. The robot should then turn home after about one leg.
5. On the device: `journalctl -u roverhub-bridge -f | grep -E "battery|walking home|checkpoint"`.

**Run**

1. Run now. Expect leg 1 and the photo. Before leg 2 (or during it) the console should show
   *Returning home for battery*. The log shows `walking home for the battery`.
2. Watch it walk home: the nav status purpose is `battery_return`. It should lie down at home,
   say "Battery change needed." and release control. The run shows **suspended /
   batteryReturn**, with a checkpoint at the next leg.
3. **Swap the battery.** Wait until the reading is full (the backend waits 60 s after the
   first full reading and needs `sdk_state == "ready"`), then press **Continue**.
4. It stands up. It walks back to the checkpoint's pose if there is one (purpose
   `approach`), then carries on from the checkpoint's step and finishes the route. The run's
   events continue the same numbering, stamped part 2.

**Also try, one at a time:**

- Take control during the walk home: the part ends `suspended / takenOver`, and the robot
  stays yours.
- E-Stop during the walk home, then Release E-Stop and Resume: it walks home again, never the
  route.
- Continue with **Arrive home with** still at 90 % and a half-empty battery: refused
  `REJECTED_BATTERY_RETURN`, and the robot does not stand up.

**Afterwards:** set Arrive home with back to 20 %. Save the bridge log and screenshots to
`docs/research-notes/_inbox/`.

## 5. Troubleshooting

| Symptom | Look at |
|---|---|
| Never turns home | Is START_MISSION carrying `battery` and `home` (bridge log at start)? Is `SAFETY_MIN_BATTERY_PCT` > 0? Is the program a route (not a block program)? |
| Ends `aborted / lowBattery` instead of walking home | Battery return was off for this run (§1) |
| Walk home refused at once (`batteryReturnBlocked`) | Is the map home on the robot's current map, and the same version (`REJECTED_NAV_MAP_*`)? Are the scans fresh? Is home inside a no-go zone? |
| Lengths look long | The relay did not answer, so it used a straight line × 1.5 (`path_source: straight_line` in the estimate) |
