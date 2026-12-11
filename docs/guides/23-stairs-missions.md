# 23 — Stairs missions: the stairs controller on hardware

## 0. 2026-12-11: `STAIRS_MODE=nav2` is the default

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

What it does not do, unlike the controller:

- **E-Stop is not deferred to level ground.** An E-Stop on a flight cuts the
  motors there, as on any walk. The run ends `estop`.
- Nothing about the staircase is saved across a bridge restart.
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
  If the deadline passes, the robot falls, attitude goes stale or a motion
  fails, it does a **safe stop** where it is (operator, 2026-12-10): it cuts
  the stream and sends the robot's safe-stop state, `ready` (a slow,
  controlled lie-down, from `robot_capabilities`), **on the flight too**. It
  never sends `passive` there for this. Then it says "계단에서 멈췄습니다.
  도와주세요. / I've stopped on the stairs. Please help." every 30 s, until
  someone takes control or the run is stopped. The console shows it as an
  alarm: LiveOps' stairs banner reads "Rover stopped on the stairs — safe
  stop, needs help" with the staircase, the flight and the reason, and the
  site's alert bell gets one critical entry linking to LiveOps. Both come from
  StairsState (`phase: safe_stopped`, `finishing_reason`). Until 2026-12-10
  the safe stop held standing (`balance_stand`) on the flight.
- **A second console E-Stop cuts the motors on the flight (operator,
  2026-12-10).** The first press latches and defers the cut to level ground,
  as above, and StairsState says `estop_deferred: true`. LiveOps then reads
  "E-Stop: finishing to level ground — press E-Stop again to cut motors now
  (robot may fall)", and the E-Stop button becomes **Cut motors now**, which
  asks for a deliberate confirm. A second ESTOP (a different `command_id`; a
  QoS redelivery of the first does not count) cancels the climb's stream and
  sends `emergency` there and then: the robot may fall. The ack is
  `{"motors_cut_on_flight": true}`, the reason `estop_cut: …`, and the robot
  calls for help as after a safe stop. The stairs guard is then off, so
  Release E-Stop (`passive → ready`) works on the flight. Space and the
  gamepad's B never send that second press: only the confirmed button does.
  One press never cuts on a flight. An E-Stop released in between starts
  over: the next press is a first press again.
- A restart mid-flight does not resume. The bridge safe-stops (`ready`) and
  calls for help until someone takes control.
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
| `STAIRS_CLEAR_TOP_M` | `0.4` | Walk-on past the level point, still level, before turning or swapping floor (0 turns it off) |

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
| Console E-Stop mid-flight | Ack `deferred_until_level`. The console shows "finishing to level ground — press E-Stop again to cut motors now". The robot reaches the landing or top, then goes `passive`. Time the stop from arrival |
| Console E-Stop twice mid-flight (spotter ready below; the robot may fall) | The first press as above. The second asks for a confirm, then the ack is `motors_cut_on_flight` and the robot goes `passive` on the flight at once. It calls for help; LiveOps shows the alarm. Release E-Stop works there. Time the cut from the second ack |
| Take control mid-flight | The command waits. The robot finishes the flight, then control is handed over. The run ends `stairsInterrupted` on a landing |
| Simulated low battery (raise `SAFETY_MIN_BATTERY_PCT` above the reading) mid-flight | Finishes the flight, lies down (`ready`) on level ground, run ends `lowBattery` |
| A person steps onto the flight ahead | **Not testable yet**: no obstacle reading is wired (§6) |
| Deadline (temporarily set `STAIRS_CLIMB_SPEED_MPS=1.0` so the deadline is short, then raise `SAFETY_MIN_BATTERY_PCT` above the reading mid-flight) | Safe stop: lies down (`ready`) on the flight and calls for help every 30 s. LiveOps shows "Rover stopped on the stairs — safe stop, needs help" and the alert bell rings once. **Stop mission** ends the call (Take control too, unless an E-Stop is latched: the latch refuses Take control, so use Stop mission). A Take control already waiting when the deadline passes gets the robot at once, lying on the flight. Watch how `ready` settles on the risers |
| Console E-Stop during that safe stop | Latched; the motors are **not** cut on the flight (ack `holding`). A second console E-Stop (confirmed) cuts them; so does the remote's |
| `systemctl restart roverhub-bridge` mid-flight | The stream drops and the robot stops standing (velocity tail). After the restart the bridge safe-stops (`ready`) and calls for help; it does not resume |

## 6. What is unverified, or not built

- **Everything on hardware.** This covers the yaw sign, the climb ground speed,
  whether a 10 Hz gRPC pitch is enough for the 0.5 s level rule, and whether
  pitch reads level on a landing as expected. It also covers what
  `ready` does on a 30° flight: the operator chose the safe stop (a slow
  lie-down) there on 2026-12-10, over holding standing; whether the robot
  slides on the risers is for H4 to see.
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
  walk-on while still reading +13°, and safe-stops (`ready`) and calls for help.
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
  new `command_id` that arrives while one is deferred as the second press.
  Two operators who both press before either console shows the deferral
  therefore cut the motors without a confirm. Only the console's own
  surfaces ask for one; the bridge cannot tell.
- **A console E-Stop after a released safe stop** (someone took control and is
  walking the robot off the flight) latches but never cuts the motors there,
  however many times it is pressed: StairsState is gone then, so the console
  cannot offer the confirmed second press. Use the remote's E-Stop.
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
