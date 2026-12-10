# 22 — E-Stop stop time (M1.3) and the E-Stop operator procedure (OD-9 draft)

**Goal:** measure how long the console's E-Stop takes to make the robot *physically* still, per
motion class, on one clock, with the raw series kept. Until that number exists and is ≤ 1 s,
scheduled (unattended) runs stay off (`UNATTENDED_RUNS_ENABLED=false`): a run with nobody
watching cannot rely on an untimed stop. §9 is a draft of the OD-9 operator procedure, which
the results finish.

**Where things run:**

| Step | Where |
|---|---|
| Recording (`scripts/estop_stop_time.py record`) | On the edge device, beside the live bridge, over SSH |
| Pressing E-Stop | The console (LiveOps), or the handheld remote for the remote trials |
| Recovery | The console (Release E-Stop), the remote as fallback |
| Summary | On the edge device; copy the trial folder off afterwards (§8) |

**Status 2026-12-10:** the tool and this procedure are written; **no trial has run yet**.
Measured the same day, read-only, on rover-jetson: `rt/lower/state` arrives at **~993 Hz**
(`probe_lower_state.py`, 9934 samples in 10 s), so the stop time resolves to ~1 ms plus a 20 ms
median filter. A dry run of `record` (armed, no E-Stop, timed out) held **~994 Hz** with its own
heavier callback and received `/foot_odom/data` at **~160 Hz**, and exited cleanly. Re-check this
paragraph after the first session.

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
| `nav2_cancel_done` | the Nav2 goal cancel went out (it follows `emergency`, by design) | bridge mark |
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

We have **not** characterised the drop: E-Stop was fired at a walking robot on 2026-11-26
(rover-jetson, twice) and recovered, but nothing recorded how it went down. So for every trial
assume the robot **collapses from standing height mid-stride**, possibly onto its side, and
possibly with a leg sliding out after it lands. That shapes the setup:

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

**Acceptance (M1.3):** in every class that operation uses, **every** valid trial — the maximum,
not the median — stops in **≤ 1.0 s** (`TARGET_STOP_S`), with at least the trial counts of §6. A
class with a FAIL is not signed off however good its median is; record it, and decide with the
numbers whether the claim, the class or the code changes.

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

## 9. DRAFT — E-Stop operator procedure (OD-9)

> **Draft, 2026-12-10.** Written from the code and the 2026-10-28 / 2026-11-26 hardware
> findings, before any stop time was measured. §9.5 is filled in from §7's results; until then
> the distances and times here are placeholders. Not yet reviewed by the operator.

### 9.1 When to press it

Press E-Stop when the robot is about to hit a person, an object or a drop, or is doing something
nobody commanded — **and accept that it will fall** (§2). For anything less urgent use the
controlled stops, which keep it upright or lower it gently:

| Need | Use | What the robot does |
|---|---|---|
| Stop a mission, robot keeps standing | **Stop mission** / Take control | stops walking, stays standing |
| Stop and lie down gently | **Safe stop** (`ready`) | slow controlled lie-down |
| Stop *now*, whatever it costs | **E-Stop** | motors off at once — it drops |

### 9.2 Stopping

1. **Console E-Stop** (LiveOps, always visible). It is never refused: not by control ownership,
   battery, a running mission, or the robot being unreachable for a moment. The bridge latches
   E-Stop first, cuts every motion in flight and the nav goal, then sends `emergency`; a running
   mission is **paused** (`paused_for: estop`), not ended — except during a Stairs step, which
   ends the run.
2. **No ack within 1 s, or the console unreachable** (browser, WiFi or broker down): **the
   remote, `LB+B`**. It goes to the robot directly and needs neither the bridge nor the network.
   This is why the remote stays charged and within reach whenever the robot moves, and why
   someone holds it during every walking trial and every attended run.
3. **Neither works**: keep people clear and do not grab a walking robot. The bridge's cloud-loss
   policy ends a running mission 10 s after it loses the broker and lies the robot down at 30 s
   (guide 21 §1) — a slow fallback, not an E-Stop.

### 9.3 Recovering — the console

1. **Check the area** and the robot: nobody near it, nothing under it, the backpack fastened.
2. **Release E-Stop.** The bridge clears its latch, re-sends `passive` (this is what clears the
   robot's own E-Stop lock), then sends `ready`: the robot is **lying down, energised**. Each
   step is bounded at 10 s; the console waits up to 35 s. Release never stands the robot up.
3. Then, as needed:
   - **Stand**, or **Take control** to drive it;
   - a mission paused by the E-Stop: **Resume** stands the robot up and redoes the interrupted
     step. A refused Resume never ends the run; **Stop mission** does.

### 9.4 When Release times out — the remote

The failure says which step timed out. The robot is then still latched in `passive`, and the
console cannot leave it:

1. Do **not** restart the bridge to clear it — that changes nothing on the robot's latch. (Note
   that the unit stops the bridge with SIGINT on purpose, so `systemctl restart` also asks the
   robot to lie down on the way out — `deploy/roverhub-bridge.service`.)
2. Use the handheld remote: `LT+B` (ready), then `RT+Y` (get up) — the Dobot app's controller
   guide combinations. Once the remote has brought it back, console commands work again.
3. Switch the remote **off** again before driving from the console or running a mission (§3.4).
4. Note it: the trial or run, the step that timed out, and the robot. A timeout here is a finding
   (2026-10-26 saw it on both robots before the re-assert fix).

### 9.5 What the measurements set *(from §7 — to fill in)*

- Worst measured stop time per class, and the margin to 1 s: ____
- Distance the robot travels after E-Stop at walking speed (max): ____ m → the clear zone an
  attended run keeps around the robot, and what an unattended route must keep from people.
- Remote power-on to live (round C): ____ s → whether a switched-off remote is an acceptable
  backstop for mission runs.
- Release E-Stop recoveries: ___ of ___ without the remote, per robot.

With those filled in, and the scheduler's "occurrence written `running` unconditionally" issue
closed, M1.3 and M1.4 can be signed off and `UNATTENDED_RUNS_ENABLED` considered.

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
