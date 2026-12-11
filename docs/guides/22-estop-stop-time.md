# 22 — E-Stop stop time (M1.3) and the E-Stop operator procedure (OD-9)

**Goal:** measure how long the console's E-Stop takes to stop the robot, per motion class, on one
clock, with the raw series kept. **The target, as the operator accepted it on 2026-12-10: the robot
stops driving its legs within 1 s and is down within 1 s.** The time until the body is at rest is
reported beside it, not judged. §9 is the operator procedure (OD-9), v1.

**Where things run:**

| Step | Where |
|---|---|
| Recording (`scripts/estop_stop_time.py record`) | On the edge device, beside the live bridge, over SSH |
| Pressing E-Stop | The console (LiveOps), or the handheld remote for the remote trials |
| Recovery | The console (Release E-Stop), the remote as fallback |
| Summary | On the edge device; copy the trial folder off afterwards (§8) |

**Status 2026-12-10:** four trials on rover-jetson's robot (§9.5), all inside the target. The
turning trial was lost to a Jetson power cut; mission-walk and remote trials, and a measured
distance, are still owed. `rt/lower/state` arrives at **~993 Hz**, so times resolve to ~1 ms.

---

## 1. What is measured

Every time below is the edge device's `CLOCK_MONOTONIC`. It is one clock for every process on
the device and is never stepped; the wall clock is (NTP, and the bridge's own `clock_setter.py`),
and journald's timestamp is when journald *read* a line. So the bridge stamps each step of an
E-Stop with `time.monotonic()` (`robot_bridge/estop_marks.py`), and the script stamps each DDS
sample the same way.

| Time | What | Source |
|---|---|---|
| `t_recv` | the bridge received the ESTOP | bridge mark `received` (MQTT thread). A bridge without the marks: journald's monotonic stamp of `command received: ESTOP`, a few ms late |
| `handled`, `early_cuts_done` | the event loop picked it up; tracked motions cancelled and the drive stopped | bridge marks |
| `t_sdk` | `emergency` sent to the robot (`set_target_state`) | bridge mark `sdk_emergency_sent`; `sdk_emergency_returned` when the robot reported the state reached |
| `nav2_cancel_done` | the Nav2 goal cancel went out: right after `emergency` is sent, never before it (until 2026-12-10 it waited for set_state's 2 s settle) | bridge mark |
| `t_off` | the 12 leg motors changed mode — the robot de-energising | `rt/lower/state` |
| `t_still` | every leg joint `|dq|` < 0.25 rad/s, gyro < 0.05 rad/s and the accelerometer within 0.5 m/s² of its resting vector, **held 0.5 s**; `t_still` is the start of that hold | `rt/lower/state` at its full rate |
| body stopped, distance | planar speed < 0.05 m/s (held 0.5 s); displacement and path from `t_recv` to `t_still` | `/foot_odom/data` (the robot's own leg odometry, ROS 2), optional |

**Stop time = `t_still − t_recv`**, reported with its parts (recv → sdk, sdk → motors off,
motors off → still). Every threshold is a named constant at the top of the script with the
reason for its value; the analysis is unit-tested on synthetic series
(`robot_bridge/tests/test_estop_stop_time.py`).

What it does **not** measure: the browser → broker → bridge leg (MQTT latency, which depends on
the network of the day) — the console's own ack stages already show it per command. The
operator's experience of the stop is that leg *plus* this number.

The script **sends nothing to the robot**. It subscribes to `rt/lower/state` read-only (the same
way `probe_lower_state.py` does, which is safe beside the live bridge), follows the bridge's
journal, and optionally reads `/foot_odom/data` in a ROS 2 child process.

## 2. What E-Stop does to the robot: it drops

**Read this before the first trial.** The console's E-Stop sends `emergency`, which the vendored
SDK aliases to `passive` (`robot_client.py`: `"emergency": "passive"`). The SDK documents
`passive` as **"Passive mode (motor power off)"** (`docs/api/high_level.md`, state table) and its
helper as 急停（立即进入被动模式）— "emergency stop (enter passive mode immediately)". The
low-level guide describes the same state as "motors disabled". It is **not** a controlled sit:
the controlled lie-down is `ready` (缓慢趴下，安全停止), which is what Safe stop sends. The
2026-08-12 direction audit recorded the consequence: *a robot standing when E-Stop is pressed
will drop rather than stop upright.*

The first trials (2026-12-10, §9.5) saw it go down within ~0.9 s and come to rest by ~1.8 s,
moving up to ~0.3 m by its own odometry. Still assume it **collapses from standing height
mid-stride**, possibly onto its side, with a leg sliding out after it lands. That shapes the setup:

- A soft, clear floor (mats or carpet) over the whole stopping zone, plus the trial's expected
  travel.
- The backpack (Jetson, lidar) is on the robot when it falls. Check it is fastened before the
  session and after every walking trial. A Jetson that reboots after a fall is probably a power
  cut (the open 2026-11-20 issue), not the fall itself; note it with the trial number.
- The fall is part of the stop. `t_still` is after the robot has landed and stopped moving, so a
  hard fall that bounces is measured, not hidden.

## 3. Safety setup — every session

1. **Two people.** The operator presses E-Stop in the console and runs the script. The
   **backstop** holds the handheld remote and does nothing but watch the robot.
2. **Clear space.** Nobody within 1.5 m of the robot's path or its stopping zone. The office test
   space is tethered and glass-walled: the first rounds are zero-displacement for that reason.
3. **Tether slack** for the whole path, routed where a falling robot cannot pull it taut or land on
   it.
4. **The remote and the bridge share `/joy`.** When the remote is on, the bridge silences its own
   `/joy` drive (`drive_channel.py`, remote takeover latched), and with `DRIVE_CHANNEL=joy` (rover-
   jetson's setting) a console drive then fails rather than moving. So:
   - **Rounds A and B** (§6): the backstop **drives with the remote** and keeps it in hand: the
     remote is on, and `LB+B` (the remote's emergency stop) is one press away.
   - **Round C** (mission nav walk): the bridge drives over `/joy`, so the remote must be **off**.
     The backstop holds it with a thumb on the power switch; switching it on takes the robot from
     the bridge, then `LB+B`. Before round C, time how long the remote takes to come alive:
     switch it on and watch `ros2 topic hz /joy` on the Jetson (the remote publishes ~22 Hz while
     on). Write the number down; it is the backstop's real reaction time in round C.
5. **Start zero-displacement.** Standing, then trotting in place, then turning in place, and only
   then walking. Stop the session at the first trial that surprises anyone.
6. **Battery above 30 %.** E-Stop is allowed at any level, but Stand and Take control are refused
   below 5 % and new work below 15 %, and a recovery that cannot stand the robot back up ends the
   session.

## 4. Before the first trial — on the device

```bash
ssh rover@10.0.12.116            # rover-jetson; on rover-pi use its current address (DHCP)
cd ~/roverhub/roverhub-edge
scripts/preflight.sh             # robots, SDK pin, firmware, WiFi power: exit 0 or stop here
source scripts/setup_dds_env.sh  # MUST be sourced: CYCLONEDDS_URI is not read from .env
robot_bridge/.venv/bin/python scripts/probe_lower_state.py --seconds 5
#   OK -- ~5000 samples in 5.0s = ~990 Hz   <- anything near 0 Hz: stop, see guide 09 §3.1
```

**Does the bridge carry the timing marks?** They came with `feat/estop-measure`. On a bridge
without them the script still works, but `t_recv` falls back to journald's stamp and there is no
`t_sdk` (the one-line result says so). Check after the first trial:

```bash
journalctl -u roverhub-bridge --since -10min | grep "estop timing"
#   ... estop timing: received mono=10464.545660 id=...
#   ... estop timing: sdk_emergency_sent mono=10464.551204 id=-
```

The bridge must run under systemd (`roverhub-bridge`), and the SSH user must be able to read its
journal (`rover` is in `adm`). A bridge started by hand writes no journal: pass
`--log-file <its log>` instead.

ROS 2 (`/opt/ros/humble`) gives the distance travelled; without it add `--no-odom` (rover-pi has
no ROS 2).

## 5. One trial

1. **Robot ready**: standing, the console showing it, battery > 30 %, the zone clear.
2. **Arm** (one terminal on the device, from `~/roverhub/roverhub-edge` with the DDS env sourced):

   ```bash
   robot_bridge/.venv/bin/python scripts/estop_stop_time.py record --label walk-slow \
       --note "remote, stick ~half, carpet"
   #   ARMED [walk-slow] -- rt/lower/state at ~990 Hz. Start the motion, then press E-Stop in the CONSOLE ...
   ```

   `--label` is the motion class (§6). `--note` is free text kept with the trial: who drove, how
   hard, the floor, anything odd.
3. **Start the motion** and let it settle into a steady state (2–3 s; the record keeps the 5 s
   before the trigger).
4. **Operator presses E-Stop in the console.** Nobody touches the robot.
5. The script prints `E-Stop seen`, records 8 s more, then one line and the file it saved:

   ```
   trial 3 [walk-slow]: stop 0.71 s (bridge-mark; recv->sdk 6 ms, sdk->motors off 24 ms,
   motors off->still 0.68 s); body stopped 0.42 s, travelled 0.09 m; 991.2 Hz; PASS (target <= 1.0 s)
   saved /home/rover/estop-trials/2026-12-11/trial-3.json (+ trial-3.csv)
   ```

   (Numbers illustrative.) A `void-not-moving` verdict means the legs were not moving at the
   trigger: the trial measured nothing; repeat it. `FAIL-not-still` means the robot was not still
   by the end of the record: repeat with `--post-s 15`, and say what it was doing.
6. **Inspect** the robot and the backpack. Note any damage, a leg folded under, the Jetson
   rebooting.
7. **Recover** (the procedure of §9.3): **Release E-Stop** in the console — the robot stays lying
   down, energised (`ready`); then **Stand** (or Take control). If Release times out, the remote
   (§9.4).
8. Write in the session log: trial number, class, how it was driven, what it looked like.

For the **remote** trials, arm with `--trigger motor-mode`: the remote's E-Stop never reaches the
bridge, so the trigger is the legs changing motor mode (`t_off`), and the stop time is measured
from there — it excludes the remote's own radio latency. Arm only once the robot is already
moving; a gait change may also change motor mode and would trigger early.

## 6. Trial plan

Three rounds, in this order. Do not skip ahead: a round's first trial is the one most likely to
surprise.

| Round | Class (`--label`) | How it is driven | Trials | Space |
|---|---|---|---|---|
| A | `standing` | standing still, no input | 3 | none |
| A | `trot-in-place` | remote, walk mode, no stick (stepping on the spot) | 3 | none |
| A | `turn-in-place` | remote, left stick sideways (turn) | 3 | none |
| B | `walk-slow` | remote, ~0.3 m/s (left stick ~half forward) | 5 | ≥ 3 m run + stopping zone |
| B | `walk-fast` | remote, stick fully forward | 5 | ≥ 5 m run + stopping zone |
| B | `flying-trot` | remote, run mode (`LT+RT`), only if it is used in operation | 3 | as walk-fast |
| C | `mission-nav` | a mission leg or tap-to-walk; **remote off**, see §3.4 | 5 | the mapped route |
| — | any of the above, `--trigger motor-mode` | the backstop's remote `LB+B` instead of the console | 3 | as that class |

`standing` is the robot de-energised from standing: the "stop" is how long the collapse takes to
settle, and the legs are not moving at the trigger by design (its verdict is never void).

The office space is tethered and glass-walled: rounds B and C need a longer, clear space, and
until one exists only round A can run there.

## 7. Results

```bash
robot_bridge/.venv/bin/python scripts/estop_stop_time.py summary            # every day so far
robot_bridge/.venv/bin/python scripts/estop_stop_time.py summary ~/estop-trials/2026-12-11
robot_bridge/.venv/bin/python scripts/estop_stop_time.py analyse ~/estop-trials/2026-12-11/trial-3.json
```

`summary` prints one row per class — trials, voids, stop time min/median/max, body stop median,
distance median/max, verdict — then the worst stop and any class with no trial yet. `analyse`
re-runs the analysis on saved trials (after a threshold change, say).

Each trial is two files in `~/estop-trials/<date>/`:

- `trial-<n>.json` — label, note, trigger and its source, every bridge mark, the odometry series,
  the result, and the thresholds it was judged with.
- `trial-<n>.csv` — the raw `rt/lower/state` series: time from the trigger, monotonic time, the
  12 leg joints' `dq`, gyro, accelerometer, the motor modes, and `q`/`tau` for the record.

**Acceptance (M1.3), as accepted 2026-12-10:** in every class that operation uses, every valid
trial — the maximum, not the median — **stops driving within 1 s and is down within 1 s**. The
script's own verdict (`TARGET_STOP_S`: every joint still for 0.5 s) measures the limp legs sagging
after the motors cut, and fails every class; read it as body-at-rest information only. Both
times are read from the CSV and the video for now (§9.5).

## 8. Evidence

Copy each session off the device into the root repo's research-note inbox the same day, and add
one line to `_inbox/log.md` naming the thread (M1.3 E-Stop stop time):

```bash
# from the root repo on the dev machine
scp -r rover@10.0.12.116:estop-trials/2026-12-11 docs/research-notes/_inbox/2026-12-11-estop-stop-time-trials
ssh rover@10.0.12.116 "journalctl -u roverhub-bridge --since '2026-12-11 10:00' -o short-precise" \
    > docs/research-notes/_inbox/2026-12-11-estop-stop-time-bridge.log
```

A phone video of each walking trial, started before the trigger, is worth more than any
description of how the robot went down.

## 9. E-Stop operator procedure (OD-9) — v1, 2026-12-10

> From the code, the 2026-10-28 / 2026-11-26 hardware findings and the 2026-12-10 trials (§9.5).
> v1: the operator accepted the target and unattended runs on 2026-12-10. The gaps are in §9.7.

### 9.1 What E-Stop does: the robot drops

E-Stop sends `emergency`, which is `passive`: **the motors switch off**. The robot does not sit or
lie down; it **collapses where it stands**, and its legs then sag limp for 0.5–2 s more. Measured:
the legs stop driving ~0.2 s after the bridge gets the E-Stop, the body is on the floor by ~0.9 s,
and it is at rest by ~1.8 s (§9.5).

So press it when the robot is about to hit a person, an object or a drop, or is doing something
nobody commanded — and accept the fall. For anything less urgent:

| Need | Use | What the robot does |
|---|---|---|
| Stop a mission, robot keeps standing | **Stop mission** / Take control | stops walking, stays standing |
| Stop and lie down gently | **Safe stop** (`ready`) | slow controlled lie-down, motors on |
| Stop *now*, whatever it costs | **E-Stop** | motors off at once — it drops |

### 9.2 Stopping

1. **Console E-Stop** (LiveOps, always visible). It is never refused — not by who holds control,
   the battery, a running mission, or a robot that is briefly unreachable. The bridge latches the
   E-Stop, stops the walk and every motion in flight, sends `emergency` (~15 ms after it got the
   command) and cancels any nav goal. A running mission is **paused**, not ended (a Stairs step
   ends it).
2. **No ack within 1 s, or the console is unreachable**: **the remote, `LB+B`**. It goes to the
   robot directly, without the bridge or the network. Keep the remote charged and within reach
   whenever someone is with a moving robot.
3. **Neither works**: keep people clear; do not grab a walking robot. If the bridge loses the
   cloud, it ends a running mission after 10 s and lies the robot down after 30 s (guide 21 §1) —
   a slow fallback, not an E-Stop.

### 9.3 Recovering — the console

1. **Look first**: nobody near the robot, nothing under it, the backpack fastened, no leg folded
   under the body.
2. **Release E-Stop.** The robot ends up **lying down, motors on** (`ready`). It never stands up
   by itself. Each step is bounded at 10 s; the console waits up to 35 s.
3. Then, if wanted: **Stand** (or **Take control** to drive), or, for a paused mission,
   **Resume** — it stands the robot up and redoes the interrupted step — or **Stop mission**.
   A refused Resume never ends the run.

### 9.4 When Release times out — the remote

The robot is still latched in `passive` and the console cannot bring it out.

1. Do **not** restart the bridge for this: it does not clear the robot's latch.
2. Use the remote: `LT+B` (lie down, motors on), then `RT+Y` (stand up), from the Dobot
   controller guide. **Not yet tried on our robots** — if it does not work, power-cycle the robot.
3. Switch the remote **off** again before driving from the console or running a mission: with
   it on, the bridge's `/joy` drive is silenced.
4. Write it down: robot, time, which step timed out.

### 9.5 Measured (rover-jetson's robot, 2026-12-10)

Console E-Stop, bridge 59ed803 / `estop_stop_time.py` at ~994 Hz. Times from the bridge receiving
the E-Stop.

| Trial | Motion | Stops driving | Down | Body at rest | Legs still | Moved* | Target |
|---|---|---|---|---|---|---|---|
| 1 | standing | n/a | ~0.7 s | 1.79 s | 3.65 s† | 0.07 m | pass |
| 2 | stepping in place | ~0.2 s | 0.6–0.8 s | 1.61 s | ~1.8 s | 0.10 m | pass |
| 3 | fast walk | 0.2 s | 0.8–0.9 s | 1.27 s | ~2.6 s | 0.06 m | pass |
| 4 | slow walk | 0.2 s | ~0.8 s | 1.57 s | ~2.0 s | 0.30 m | pass |
| 5 | turning | — | — | — | — | — | not recorded (Jetson power cut) |

\* foot odometry, unreliable while the robot falls. † Release pressed at ~3 s.

Bridge side (trial 5, the first with every mark): received → handled +5 ms → motions cut +11 ms →
`emergency` sent +15 ms → robot reports `passive` +277 ms. The Nav2 cancel then came at +2.28 s,
after set_state's settle; since 2026-12-10 it goes right after `emergency` (nothing Nav2 sends
reaches the robot once nav is disarmed at +5 ms, so this changed no stop time).

**Clear zone (operator confirmed 2026-12-10):** until a distance is measured, nobody within
**1.5 m** of a walking robot's path — for attended runs, and for where an unattended route goes.

### 9.6 An unattended (scheduled) run and E-Stop

What happens if someone presses E-Stop — in the console, or `LB+B` — during a scheduled run:

- The run **pauses** (`paused_for: estop`); the robot lies where it dropped, motors off.
- **Nothing resumes it or wakes the robot by itself** — not the scheduler, not the cloud, not the
  running-time cap (it counts running time only). Only a person: Release E-Stop, then Resume.
- The calendar shows the occurrence still running with "Paused by E-Stop…". Later patrols of that
  robot are skipped as robot busy, and while the E-Stop is latched the robot refuses any start.
- **It ends** when a person presses Stop mission, or when the robot's idle timeout passes
  (`IDLE_PASSIVE_TIMEOUT_S`, 300 s by default, counted from the E-Stop): ended `estop` with the
  E-Stop still latched and nothing sent to the robot. Low battery or a lost cloud end it too. The
  occurrence then shows **failed** with the reason.
- **Set a nonzero `IDLE_PASSIVE_TIMEOUT_S` on every robot that runs unattended.** With 0, an
  E-Stopped scheduled run stays paused until a person comes and blocks every later patrol.
  rover-jetson: 0 until 2026-12-10, then **600 s** (operator's call). Note it also lies an idle,
  attended robot down after 10 min with no command.

### 9.7 Still unmeasured

- **Distance** travelled after E-Stop, measured by lidar or camera (foot odometry is not good
  enough while falling).
- **Turning** (trial 5 lost), a **mission walk** on Nav2 with the remote off, `flying-trot`, and
  the remote's own E-Stop (`--trigger motor-mode`).
- The §6 trial counts: one trial per class so far.
- Release E-Stop on rover-pi's robot since its firmware update; the remote recovery (§9.4).

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `no rt/lower/state samples in 1.5 s` | DDS env not sourced (`source scripts/setup_dds_env.sh`), or the device cannot read the robot at all: `probe_lower_state.py`, then `check_device_sdk_runtime.sh` (guide 09 §3.1). Restarting the bridge fixes neither |
| Armed, E-Stop pressed, nothing seen | The journal: is the bridge the `roverhub-bridge` unit (`--unit` otherwise)? can this user read it (`journalctl -u roverhub-bridge -n 1`)? Did the console show the E-Stop acked? The script ignores an E-Stop from before it armed |
| `trigger_source: journal`, no `t_sdk` | The bridge predates the timing marks (§4) — t_recv is still on the right clock, a few ms late |
| `void-not-moving` | The legs were still at the trigger; repeat with the robot moving |
| `FAIL-not-still` | Not still for 0.5 s before the record ended: `--post-s 15`, and look at the CSV — a robot sliding or rocking is a finding, not noise |
| `no /foot_odom/data samples` | ROS 2 missing or the robot's ROS side not reachable: `--no-odom`, or check `ros2 topic hz /foot_odom/data` under `scripts/ros2_python.sh`'s environment |
| `--trigger motor-mode` fires at once | Armed before the robot was moving; a gait change changed the motor mode. Arm with the robot already walking |
