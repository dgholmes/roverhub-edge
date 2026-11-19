# SDK Feature Testing Guide

Purpose: before RoverHub's backend and GCS (cloud control) get wired up to a
real robot, we need confidence that every feature of the Dobot Quad SDK
behaves the way we expect — which calls block, what the real limits are,
which states are mutually exclusive. `sdk_playground/` is the tool for this.
This doc covers (1) how to set it up in PyCharm and (2) the complete list of
SDK features to work through, high-level and low-level, so nothing gets
missed.

Everything here was verified against the code actually in this repo as of
2026-07-20 (SDK version `dobot-quad-highlevel==2.0.0`), not just the
vendored markdown docs — see **§6 Discrepancies** for a few places where the
docs and the code disagree.

## 1. PyCharm setup: open `edge/`, not `sdk_playground/` alone

**Open the `edge/` folder as the PyCharm project root.** Reasons:

- `edge/` is its own git repository (remote: `roverhub-edge`), and
  `vendor/dobot_quad_sdk` is a **git submodule** of it. Opening `edge/`
  gives PyCharm correct VCS integration (history, diffs, submodule status)
  for everything in one window. Opening `sdk_playground/` alone leaves
  PyCharm unable to find the `.git` two levels up.
- `sim_robot_client.py` imports directly from
  `dobot_quad.robot_client` (the vendored SDK's own validation/clamp
  functions). With `edge/` open you can Ctrl+Click straight into that
  source, which you'll want while testing — it's the ground truth for
  actual limits (see §6).
- `robot_bridge/` (the real edge bridge, still empty placeholders) lives
  next to `sdk_playground/` under the same `edge/` root, and will use the
  same interpreter/SDK install later. One PyCharm project now avoids
  re-doing this setup.

**What actually controls whether imports work is the Python interpreter,
not the PyCharm project root.** `dobot_quad` becomes importable once it's
`pip install`-ed into whichever venv you run scripts/tests with — PyCharm's
notion of "project root" only affects indexing, VCS, and code navigation,
not `sys.path`. So if you strongly prefer opening just `sdk_playground/`,
it will still *run*; you'd just lose the vendor-source navigation and
unified VCS view above.

### Step-by-step

1. **Make sure the submodule is checked out** (from `edge/`):
   ```bash
   git submodule update --init --recursive
   ```
2. **File → Open** → select the `edge/` folder.
3. **Settings → Project: edge → Python Interpreter → Add Interpreter →
   Existing** → point at the venv that's already there:
   `edge/sdk_playground/.venv/Scripts/python.exe` (Windows). This venv
   currently has only `pynput`/`pytest` installed — the next step adds the
   SDK itself.
4. **Install dependencies** (PyCharm terminal, or any shell using that
   venv's `pip`):
   ```bash
   pip install -r sdk_playground/requirements.txt
   pip install -e vendor/dobot_quad_sdk/high_level/python
   ```
   The second command is the one that actually makes `dobot_quad` and
   `grpc` importable — the playground's own README undersells this as
   "already installed"; on a fresh checkout it is **not**, and
   `sim_robot_client.py` will fail to import until you run it. (This repo's
   venv needed exactly this command to go from "3 collection errors" to a
   passing test run.)
5. **Right-click `sdk_playground/` → Mark Directory as → Sources Root.**
   Not required to *run* anything (Python always puts a script's own
   directory on `sys.path`, and `pytest.ini`'s `pythonpath = .` handles the
   test suite), but it stops PyCharm from flagging `from shared import ...`
   / `from sim_robot_client import ...` as unresolved.
6. **Verify the install** — Terminal, `cd sdk_playground`, then:
   ```bash
   pytest -v
   ```
   Expect **85 passed**. If you instead see
   `ModuleNotFoundError: No module named 'dobot_quad'`, step 4 didn't run
   against the interpreter PyCharm is actually using — check the terminal's
   venv prompt matches the one selected in Settings.
7. **Create Run/Debug configurations** (Run → Edit Configurations → +
   Python):
   - `feature_tester.py`, script args `--simulate`, working directory
     `edge/sdk_playground`.
   - Same for `teleop.py`.
   - A `pytest` configuration targeting `sdk_playground/tests`, working
     directory `edge/sdk_playground`.
   - Once real hardware is reachable, duplicate the first two with
     `--address 192.168.1.6:50051` (WiFi dev) instead of `--simulate`.

## 2. What's already covered vs. what needs a real robot

`sdk_playground`'s 85 automated tests run entirely against
`SimulatedRobotClient` — an in-memory stand-in that reuses the real SDK's
own validation/clamp functions, so a passing suite means your inputs would
be accepted/rejected identically by the real robot. It does **not** confirm
the robot's physical response (whether a balance pose actually looks right,
whether velocity tracking is accurate, timing/latency, etc.) — that still
needs `--address` runs against hardware, which per the playground's README
hadn't been done yet when it was built (no hardware was reachable from the
dev machine at the time). Treat every row below as "logic verified in
simulation" until it's also been run with `--address`.

## 3. High-level API (gRPC) — feature checklist

This is everything in `RobotClient` (`vendor/dobot_quad_sdk/high_level/python/dobot_quad/robot_client.py`).
"Playground menu" column says where to reach it in `feature_tester.py`;
"—" means it exists on the client but isn't wired into a menu (see §3.2).

### 3.1 Connection & query

| Feature | Method | Playground menu |
|---|---|---|
| Connect / context manager | `RobotClient(addr)`, `with ... as robot` | (implicit on launch) |
| Full telemetry snapshot | `get_state()` | 1 → b |
| Current FSM state name | `get_current_state_name()` | 1 → a |
| Server motion registry | `get_motions()` | 3 |
| Locally-tracked speed ratio | `get_speed_ratio()` | 1 → d |
| Locally-tracked obstacle avoidance | `get_obstacle_avoidance()` | 1 → e |
| Robot type string | `get_robot_type()` | 1 → c |
| Legged check | `is_quad()` | 1 → c |
| Wheeled check | `is_quad_wheel()` | 1 → c |

### 3.2 Configuration

| Feature | Method | Range (code-verified) | Playground menu |
|---|---|---|---|
| Set speed ratio | `set_speed_ratio(ratio)` | clamped to [10, 100] | 4 → a |
| Set obstacle avoidance | `set_obstacle_avoidance(enable)` | bool or "on"/"off" | 4 → b |

### 3.3 State machine (legged / `miniQuad`)

All reachable in menu **2** — either via the printed convenience-wrapper
name, or (for the three not printed) by typing the exact state name at the
`>` prompt, since `_menu_state_machine` falls back to
`set_target_state(...)` for anything not in the wrapper list.

| State | Method | In printed wrapper list? |
|---|---|---|
| Passive (motor power off) | `passive()` | yes |
| Emergency (alias of passive) | `emergency()` | **no** — not in `STATE_WRAPPER_NAMES`; type `emergency` |
| Slow stand-down | `ready()` | yes |
| Stand down | `stand_down()` | yes |
| Balance stand | `balance_stand()` | yes |
| Walk mode | `walk()` | yes |
| RL mode | `rl()` | yes |
| Flying trot | `flying_trot()` | yes |
| Choreography | `choreo()` | yes |
| Dance (alias `dance0`) | `dance()` | yes |
| Wave (alias `wave_hand`) | `wave()` | yes |
| Jump | `jump()` | yes |
| Backflip | `backflip()` | **no** — not in `STATE_WRAPPER_NAMES`; type `backflip` |
| Recovery / self-rescue | `recovery()` | yes |
| Leg config toggle | `change_mode()` | yes (typed as `change_mode`) |

### 3.4 State machine (wheeled / `miniQuadW`)

| State | Method | In printed wrapper list? |
|---|---|---|
| Passive | `passive()` | yes |
| Slow stand-down | `ready()` | yes |
| Stand down | `stand_down()` | yes |
| Wheel locomotion | `wheel_loco()` | yes |
| Drift mode | `drift()` | yes |
| Handstand | `handstand()` | yes |
| Climb | `climb()` | **no** — not in `WHEEL_WRAPPER_NAMES`; type `climb` (valid per `VALID_WHEEL_STATES`, but no convenience method call site exists anywhere in the playground — test via `set_target_state("climb")` / typing it in menu 2) |
| Leg config toggle | `change_mode()` | yes |

Test both robot types: `python feature_tester.py --simulate` (default
`quad`) and `python feature_tester.py --simulate --sim-robot-type wheel`.

### 3.5 Velocity sequence

| Feature | Method | Range | Playground menu |
|---|---|---|---|
| Velocity sequence (legged) | `velocity_sequence(steps, gait="walk"\|"flying_trot")` | speed_ratio [10,100] | 5 |
| Velocity sequence (wheeled) | `velocity_sequence(steps, gait="wheel_loco")` | same | 5 |
| Raw velocity string builder | `make_velocity_string(steps)` (static) | — | not exercised directly (used internally) |

The menu only runs a single hardcoded demo sequence (fwd 2s → stop 1s → back
2s → stop 1s). Worth also hand-testing custom `vel_seq` strings/tuples and
`stand_down_after=False` — the playground never exercises that flag.

### 3.6 Line walk / rotation

| Feature | Method | Range | Playground menu |
|---|---|---|---|
| Generic line walk | `line_walk(direction, distance, speed_ratio)` | distance [0,3] m | 6 (via shortcuts below) |
| Walk forward | `walk_forward(distance)` | | 6 → a |
| Walk backward | `walk_backward(distance)` | | 6 → b |
| Move left | `move_left(distance)` | | 6 → c |
| Move right | `move_right(distance)` | | 6 → d |
| Rotate (generic) | `rotate(direction, angle)` | angle [0, 3600]° | 6 (via shortcuts below) |
| Rotate left | `rotate_left(angle)` | | 6 → e |
| Rotate right | `rotate_right(angle)` | | 6 → f |
| Circle (N turns) | `circle(direction, turns)` | turns [1,10] | 6 → g |
| **Rotate-walk (angled walk)** | `rotate_walk(angle, distance)` | angle [-180,180]°, distance [0,3] m | **— not in any menu.** Test manually (see §3.2 note below) |

`rotate_walk` is a real, validated method (`clamp_angle_signed`,
`clamp_distance`) but `feature_tester.py`'s menu 6 never calls it. To test
it, either add a menu entry or drive it from a REPL:
```python
from shared import connect, ConnectionConfig
client = connect(ConnectionConfig(address="", simulate=True, sim_robot_type="quad"))
client.rotate_walk(-45, 2.0)  # walk 2m toward -45° (left)
```

### 3.7 Balance & pose (legged only — refused on wheeled robots)

Menu **7** refuses outright if `is_quad_wheel()` is true. Test the refusal
message with `--sim-robot-type wheel`.

| Feature | Method | Range (code-verified, see §6) | Playground menu |
|---|---|---|---|
| Pitch | `balance_pitch(value, duration, mode)` | ±11.5° | 7 → a |
| Yaw | `balance_yaw(value, duration, mode)` | ±11.5° | 7 → b |
| Roll | `balance_roll(value, duration, mode)` | ±17.0° | 7 → c |
| Height | `balance_height(value, duration, mode)` | [-0.08, 0] m | 7 → d |
| Return to neutral | `balance_neutral(duration)` | — | 7 → e |
| Batch sequence | `balance_sequence(motions)` | duration [0.5,5] s per motion | 7 → f (fixed demo) |
| Composite sine-sweep pose | `dynamic_pose(duration, roll_deg, pitch_deg, yaw_deg, height_m)` | duration [1,5] s | 7 → g (fixed demo) |
| Composite ramp-hold pose | `static_pose(duration, roll_deg, pitch_deg, yaw_deg, height_m)` | duration [1,5] s | 7 → h (fixed demo) |

Both `"dynamic"` and `"static"` modes exist for every single-axis function
(a/b/c/d) — the menu lets you type either, so make sure to try both, not
just the default.

### 3.8 Special motions

Covered as state-machine wrappers above, not a separate menu:

| Feature | Method | Reachable via |
|---|---|---|
| Dance | `dance(duration)` | menu 2 → `dance` (default duration only; menu doesn't expose the `duration` param, range [4, 128]s) |
| Jump | `jump()` | menu 2 → `jump` |
| Wave hand | `wave_hand(duration)` | menu 2 → `wave` (default duration only) |
| Backflip | `backflip()` | menu 2 → type `backflip` |

### 3.9 Safety / lifecycle

| Feature | Method | Playground coverage |
|---|---|---|
| Kill robot controller (destructive, not recoverable like E-stop) | `execute("kill_robot")` | Menu 8, gated behind typing `KILL` exactly |
| Ctrl+C → safe `ready()` handler | `enable_safety_ready()` | **Not exercised anywhere in the playground.** Worth a standalone manual test: call it, then Ctrl+C mid-motion and confirm the robot reaches `ready` instead of stopping mid-gait. |
| Generic multi-motion executor with `loop=True` | `execute(*motions, loop=True)` | **Not exercised.** The playground's only `execute()` calls are single-shot (`kill_robot`) or through `velocity_sequence`'s internal use (`loop` always `False`). Worth a manual test of `loop=True` behavior and Ctrl+C cancellation mid-loop. |
| Clean shutdown on quit | `stand_down()` → `passive()` → `close()` | Automatic on menu option `0` / teleop `Esc` |

## 4. Low-level API (DDS) — separate from `sdk_playground`, hardware + Linux required

**This is not covered by `sdk_playground` at all** — it's a deliberate scope
boundary (`GUIDE.md`: "true continuous joint control is the low-level DDS
interface, which is intentionally out of scope for this tool"). Testing it
means running the vendored example scripts directly.

**Platform caveat:** the prebuilt `dds_middleware_python` wheels in
`vendor/dobot_quad_sdk/dist/` are Linux-only —
`dds_middleware_python-<version>-cp310-cp310-linux_x86_64.whl` (0.25.11 at the
current pin) and
`...-linux_aarch64.whl` (Python 3.10, no Windows wheel exists). These
examples **cannot run on a Windows dev machine**; use WSL2, a Linux VM, or
the Jetson Orin Nano target itself (`docs/04-edge-bridge.md`).

All examples live in `vendor/dobot_quad_sdk/low_level/python/`, run from
that directory (`python3 e<N>_*.py`). None have a simulated mode — all
require the real robot on the network.

| # | Feature | File | Topic(s) | Safety note |
|---|---|---|---|---|
| E1 | RGB image subscription (front/back) | `e1_rgb_image_sub.py` | `rt/camera/camera2\|3/image_compressed` | read-only |
| E2 | Depth image subscription (front/back) | `e2_depth_image_sub.py` | `rt/camera/camera2\|3/image_depth` | read-only |
| E3 | LED control (6 lights, RGB + breathing) | `e3_led_control_pub.py` | `rt/leds/cmd` | **must `kill_robot` first** — main controller overrides LED state otherwise |
| E4 | IMU (quaternion, gyro, accel, rpy) | `e4_imu_state_sub.py` | `rt/lower/state` | read-only |
| E5 | Motor state, all 16 motors (pos/vel/torque/temp) | `e5_motor_state_sub.py` | `rt/lower/state` | read-only |
| E6 | Battery/BMS state | `e6_bms_state_sub.py` | `rt/lower/state` | read-only (Python version only reports `battery_level`; full BMS fields need the C++ version) |
| E7 | Voice playback (file or streaming) | `e7_voice_pub.py` | `rt/voice/cmd` | file mode requires the audio file to exist **on the robot host**, not the dev machine |
| E8 | Voice/microphone capture | `e8_voice_sub.py` | `rt/voice/state` | read-only |
| E9 | Direct motor command (position/velocity/torque + kp/kd) | `e9_motor_cmd_pub.py` | pub `rt/lower/cmd`, sub `rt/lower/state` | **CRITICAL — must `kill_robot` first.** Direct motor control without stopping the main controller risks conflicting commands, uncontrolled movement, hardware damage, injury. Go through the SDK's own pre-execution checklist in this file's header before running it. |

**`kill_robot` tool** (needed before E3/E9): `vendor/dobot_quad_sdk/high_level/python/examples/kill_robot.py`
(note: it's under `examples/`, not directly in `high_level/python/` as the
mkdocs API reference literally shows the `cd` for — the reference doc's
directory instruction is stale). Run:
```bash
python examples/kill_robot.py 192.168.5.2:50051
```
It switches the robot to PASSIVE, waits 5s, then terminates controller
processes. This is the same `kill_robot` motion menu 8 of `feature_tester.py`
exposes over gRPC — either path works, but for low-level work you need the
robot in this state regardless of which tool you used to get there.

## 5. Continuous / real-time teleop feasibility — KEY FINDING

**Neither SDK interface supports smooth continuous velocity teleop, and this
is a hard limit of the robot's SDK, not of our code.** This surfaced while
testing `teleop.py` (WASD driving felt pulsed/laggy at every tick length) and
was confirmed against the gRPC proto and the full DDS topic list. It directly
constrains how RoverHub's **MANUAL** mode can work — record it as an input to
the `robot_bridge`/`dobot_adapter.py` design. The full analysis is in
`docs/03-sdk-integration.md` §10.6; to measure the achievable strategies
against each other, see `sdk_playground/velocity_continuity_experiment.py`.

### The two interfaces and the gap between them

| Capability | High-level gRPC | Low-level DDS |
|---|---|---|
| Has a gait controller ("move at vx/vy/vyaw") | **yes** | **no** — raw per-motor only |
| Real-time / continuous input | **no** — batch, blocking | **yes**, high-frequency |
| Coexists with the vendor's main controller | yes | **no** — requires `kill_robot` first |

### Recommendation for RoverHub MANUAL mode

1. **Escalated to Dobot** — see the feature request doc linked above.
2. **⚠️ SUPERSEDED 2026-08-13 — this recommendation was wrong.** It read:
   *"treat high-level gRPC MANUAL control as deliberate 'nudge-and-settle'
   point-to-point maneuvering … not smooth joystick driving … its choppiness
   is the SDK ceiling, not a bug to fix."* The choppiness was **not** the SDK
   ceiling. It came from re-issuing a short sequence per tick, and every RPC
   boundary costs a settle while step boundaries *inside* one sequence cost
   nothing. Holding ONE long sequence and cancelling it on change measures
   ~5% stalled samples at 0.186 m/s, against 44–53% at 0.09 m/s for bursts.
   That ships as the `DRIVE` command. See `docs/03-sdk-integration.md` §10.6
   and `robot_bridge/velocity_driver.py`.

   `teleop.py` in this playground still uses the per-tick approach — it is
   discovery code, and it is the thing whose choppiness prompted the wrong
   conclusion. Do not use it as the model for product teleop.
3. **Possibly separate**: pure in-place yaw (`Q`/`E` alone) tending to twist
   the body without stepping may be gait behavior, not our command path —
   test `Q`+`W` (turn while walking) vs `Q` alone to isolate; a step-turn arc
   under `Q`+`W` would confirm it's the controller, not the client.

## 6. Discrepancies worth knowing about

The vendored markdown docs (`vendor/dobot_quad_sdk/docs/docs/api/high_level.md`)
and the actual installed SDK code (`dobot_quad/robot_client.py`,
`dobot-quad-highlevel==2.0.0`) disagree on some numeric limits. The code is
what actually executes (and what `SimulatedRobotClient` mirrors), so treat
these as authoritative until proven otherwise against real hardware:

| Parameter | Docs say | Code enforces |
|---|---|---|
| `balance_roll` value | [-30, 30]° | **[-17.0, 17.0]°** (`BALANCE_ROLL_LIMIT_DEG`) |
| `balance_pitch` value | [-15, 15]° | **[-11.5, 11.5]°** (`BALANCE_PITCH_LIMIT_DEG`) |
| `balance_yaw` value | [-20, 20]° | **[-11.5, 11.5]°** (`BALANCE_YAW_LIMIT_DEG`) |
| `balance_height` value | [-0.12, 0] m | **[-0.08, 0] m** (`BALANCE_HEIGHT_MIN_M`) |
| `rotate`/`circle` angle | [0, 360]° | **[0, 3600]°** — up to 10 full turns (`clamp_angle`) |

Since these are client-side clamps (they run identically in
`SimulatedRobotClient`), a passing simulated test doesn't tell you whether
the *server*/robot enforces the same numbers — that's exactly the kind of
thing to double check once real hardware is reachable.

Also note: on a fresh checkout, `sdk_playground`'s own README implies the
SDK is "already installed" in its venv — in this repo's actual `.venv` it
was not, and needed the `pip install -e vendor/dobot_quad_sdk/high_level/python`
step in §1.4 before any test would even collect.
