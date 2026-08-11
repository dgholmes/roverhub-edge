# Low-Level SDK Playground — Usage Guide

This is the fuller "how do I actually use this thing" companion to
`low_level_sdk_playground/README.md` — same relationship `sdk_playground/GUIDE.md`
has to `sdk_playground/README.md`. For environment setup (DDS middleware,
native libraries, wheel install, `CYCLONEDDS_URI`), see
`03-vendor-low-level-examples-testing-guide.md` §1 first — this doc assumes
that part is already done and `python3 -c "import dds_middleware_python; print('ok')"`
already succeeds.

## What this is for

`low_level_feature_tester.py` is the menu-driven equivalent of
`sdk_playground/feature_tester.py`, but for the **low-level DDS** API
instead of high-level gRPC — covering all 9 low-level examples (E1–E9:
camera, LED, IMU, motor state, battery, voice, raw motor control) behind one
menu instead of nine separate scripts. **There is no `--simulate` mode
here** — the vendored SDK has no low-level equivalent of
`SimulatedRobotClient`, so every menu option talks to a real DDS connection
against the real robot. This tool requires real hardware; it can't validate
logic in isolation the way `sdk_playground` can.

## Launching it

```bash
cd roverhub/roverhub-edge/low_level_sdk_playground
source .venv/bin/activate
python low_level_feature_tester.py --config config/dds_config.yaml
# or, without a config file (domain 0 default):
python low_level_feature_tester.py --domain-id 0
```

You'll see:
```
Connected to DDS middleware.

=== RoverHub Low-Level SDK Playground ===
1) E1 RGB image subscribe (save frames)
2) E2 Depth image subscribe (save colorized frames)
3) E3 LED control
4) E4 IMU subscribe (live readout)
5) E5 Motor state subscribe (16 motors, live readout)
6) E6 Battery/BMS subscribe (live readout)
7) E7 Voice playback (file mode)
8) E8 Voice capture (save to WAV)
9) E9 Raw motor command test (DANGER -- requires kill_robot.py first)
0) Quit
>
```

Every subscription menu (1, 2, 4, 5, 6, 8) runs until Ctrl+C, then returns
you to the menu — same pattern as the raw vendored `e*.py` scripts, just
reusable across a whole session without restarting Python each time.

## Walkthrough: read-only menus first (1, 2, 4, 5, 6, 8)

**A typical first session** — confirm the DDS link is actually receiving
data before trying anything that publishes:

```
> 4                      # E4 IMU
Subscribed to rt/lower/state (IMU). Press Ctrl+C to return to the menu.
IMU State:
  Quaternion: [0.999906, 0.003444, -0.006786, 0.011365]
  Gyroscope (rad/s): [0.005126, 0.001036, 0.001944]
  Accelerometer (m/s²): [0.116301, 0.067921, 9.865380]
  RPY (roll, pitch, yaw in rad): [0.006734, -0.013651, 0.022686]
---
^C
Returning to menu.
```

**Menus 5 and 6 subscribe to the exact same topic as menu 4**
(`rt/lower/state`) — they just format different fields (`motor_state()`,
`bms_state()`) off the same underlying message. If menu 4 receives nothing,
5 and 6 won't either, for the identical reason — they aren't independent
tests of different data. Menu 1 (RGB camera) is a genuinely different
topic/publisher and the better second data point if you're trying to tell
"this one topic isn't working" apart from "nothing is working."

**Menu 1/2 (camera)** save frames to `rgb_images/`/`depth_images/` in the
current directory as they arrive — check there if you want to confirm
frames visually rather than just trusting the printed metadata line.

**Menu 8 (voice capture)** writes microphone audio straight to a WAV file
as it streams in; Ctrl+C stops and finalizes the file (the `finally` block
closes it properly even on interrupt) — don't kill the process harder than
Ctrl+C or the WAV header won't get written correctly.

## Walkthrough: menus that publish (3, 7)

**Menu 3 (LED control)** and **menu 7 (voice playback)** send commands to
the robot rather than just reading — and both have a real precondition:

```
> 3
!!! Run kill_robot.py (in sdk_playground or high_level/python) against the robot first, or this has no effect. !!!
Available lights: <list of light names>
Light name: <enter a name from the list>
R [0-255]: 255
G [0-255]: 0
B [0-255]: 0
Brightness [0-255]: 255
Published: <name> r=255 g=0 b=0 brightness=255
```

The warning is not optional flavor text — while the robot's main controller
is running, it owns and continuously overrides LED state, so publishing
here has **no visible effect** until you've run `kill_robot.py` against the
robot's gRPC address first (see
`02-vendor-high-level-examples-testing-guide.md` §3). The command still
"succeeds" (no error) either way, which is exactly why this is worth
knowing in advance rather than debugging why nothing happened.

**Menu 7 (voice playback)** asks for a file path — read the prompt
carefully, it wants a path **on the robot's own filesystem**, not this
machine:
```
Audio file path ON THE ROBOT HOST (not this machine), e.g. /root/test.wav:
```
There's also a deliberate 1-second sleep between creating the writer and
publishing — DDS entity discovery takes roughly 100-1000ms, and publishing
immediately after creating a writer can lose the message before discovery
completes. If playback doesn't happen, check the path actually exists on
the robot before assuming the DDS layer is at fault.

## Walkthrough: menu 9 (raw motor command) — read this before typing MOTORCMD

This is the single most dangerous thing either playground exposes. The
menu itself gates it hard:
```
======================================================================
DANGER: raw motor command control.
You MUST have already run kill_robot.py against the robot before this.
Confirm: robot is on flat ground, area is clear of people, you have Ctrl+C ready.
======================================================================
Type MOTORCMD to proceed, anything else aborts:
```
It requires the exact literal string `MOTORCMD` — same pattern as
`sdk_playground`'s `kill_robot` requiring `KILL` typed exactly. Anything
else aborts cleanly with no side effect.

**What it actually does, if confirmed:** collects the robot's current joint
positions (waits up to 5 seconds for 10 real `LowerState` messages — if the
robot isn't actually connected and streaming, it aborts here with
`Did not receive enough lower_state messages`, which is itself a useful
DDS-connectivity check), ramps to a gentle damping command, then runs a
5000-iteration sinusoidal swing test (~11 seconds at the hardcoded 2.2ms
tick) around each joint's starting position, then ramps back to damping
before exiting. Ctrl+C at any point during the swing interrupts straight to
the damping ramp-down rather than stopping mid-command.

**Do not run this without `kill_robot.py` having been run first.** The
robot's main controller and this tool sending conflicting commands to the
same motors simultaneously is exactly the "control conflicts, unpredictable
movement, hardware damage, personal injury" scenario the confirmation
prompt warns about — this isn't a formality.

## Troubleshooting

- **`ModuleNotFoundError: No module named 'dds_middleware_python'`** — the
  venv you're running from doesn't have the wheel installed; see
  `03-vendor-low-level-examples-testing-guide.md` §1.4. This bites easily if
  you have multiple venvs around (`robot_bridge/.venv`,
  `low_level_sdk_playground/.venv`) and activate the wrong one — `cd`
  doesn't deactivate a venv, so it's easy to still be in one venv while
  sitting in a different project's directory.
- **A subscription menu runs with no error and no data** — see
  `03-vendor-low-level-examples-testing-guide.md` §3's full debugging
  sequence (tcpdump, UDP fingerprint test). This tool has the exact same
  underlying DDS connection as the raw `e*.py` scripts, so the same
  diagnosis applies.
- **`Did not receive enough lower_state messages -- aborting`** in menu 9 —
  this means `rt/lower/state` isn't delivering data at all right now; go
  test menu 4 (IMU) first and get that working before ever attempting
  menu 9.
- **LED/voice commands "succeed" but nothing happens on the robot** — check
  whether `kill_robot.py` has been run (LED) or whether the file path
  actually exists on the robot's own filesystem (voice), per the
  walkthroughs above, before suspecting the DDS layer.
