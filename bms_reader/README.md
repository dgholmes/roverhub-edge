# bms_reader — the DDS the Python binding cannot reach

Three small C++ diagnostics that run on an edge device. Neither is part of the
bridge; both link the SDK's bundled DDS middleware directly, which is why they
are C++ and why they live outside `robot_bridge/` (the SDK-import-boundary rule
in CLAUDE.md is about the Python bridge).

```bash
roverhub-edge/bms_reader/build.sh          # on the device; needs no root

source roverhub-edge/scripts/setup_dds_env.sh
./build/bms_reader --hz 2                  # JSON lines on stdout
./build/dds_topic_scan --scan-s 12         # every topic the robot publishes
./build/nav_probe --seconds 20            # the SLAM / map / localization topics
./build/nav_probe --only can/info --stream   # live pack voltage
```

## Why `bms_reader` exists

The Python binding shipped with `dds_middleware_python` 0.25.11 exposes exactly
one field of `BmsState` — `battery_level`. The C++ message definition carries
three:

```
uint16_t bat_id          battery pack identity
uint16_t battery_level   percent; the one Python can already see
uint16_t shut_down       BMS shutdown request/flag
```

`bat_id` and `shut_down` are unreachable from Python at this SDK version, and a
C++ subscriber is the only way to read them. Measured on rover-jetson's robot,
2026-11-08: `{"battery_level":55,"bat_id":2,"shut_down":0}`.

### What it does *not* give you

The vendored example `low_level/cpp/e6_bms_state_sub.cc` prints
`bms.bms_work_time()` and `bms.battery_now_current()`. **Neither method exists
on `BmsState_` at this version** — that example does not compile against its own
SDK. Battery current is absent from the IDL entirely, so this is not a Python
binding gap with a C++ way around it; there is no route to it at all.

That matters because a signed battery current is the only direct way to tell
charging from discharging, and the drone-style power model in
`docs/superpowers/specs/2026-11-06-autonomous-patrol-design.md` §6.9 wants it.
Tracked as a question for Dobot in `docs/09-ros2-slam-nav2-plan.md` Q17, now
sharpened from "expose it in Python" to "put it in the message".

## Why `dds_topic_scan` exists

It reads the DDS builtin `DCPSPublication` topic, so it lists what the robot
publishes without needing those types compiled in. Two questions nothing else we
have could answer:

1. **Is the controller publishing at all?** Distinct from "can we read
   `rt/lower/state`", which also fails on an XTypes type-hash mismatch
   (`docs/audit/2026-10-16-dds-type-mismatch-and-firmware-skew.md`). Topics
   listed while `probe_lower_state.py` reads nothing is the mismatch signature.
2. **What else is on there?** The answer, 2026-11-08, was 100 publications and a
   native ROS 2 graph. Evidence:
   `docs/research-notes/_inbox/2026-11-08-robot-dds-ros2-surface.log`.

## Building without root

The SDK's own instructions say to `sudo dpkg -i` the middleware `.deb` into
`/usr/local`. `build.sh` deliberately does not: the Jetson's sudo wants a
password no script here has a terminal for, and a system-wide install would put
a third CycloneDDS beside the apt one and the ROS one already on these devices.
`dpkg-deb -x` unpacks the identical payload into `~/.local/share/dobot-mw` as an
ordinary user, and `CMakeLists.txt` sets an RPATH so the binaries find it.

`build.sh` re-unpacks whenever the `.deb` is newer than what it unpacked, so an
SDK pin bump cannot silently leave you building against the old middleware.

## Why `nav_probe` exists

The `dobot_algo` types are in neither the Python binding nor any ROS message
package we have, so until now nothing could read `SlamState_`, `MapState_`,
`LocRes_` or `PoseState_`. The generated C++ headers for all of them ship in
the `.deb` we already vendor, which is what makes this possible.

It answered the autonomous-patrol design's biggest open question on
2026-11-08: **the robot's own navigation server is not running.** The request
topics have a publisher and no subscriber, the response and state topics have a
subscriber and no publisher — one participant running the client half, talking
to nobody. Twenty seconds of typed subscription returned 0 samples on all six,
against controls of 4,002 (`rt/avoid_obstacle/state`) and 148
(`rt/can/info`). Evidence:
`docs/research-notes/_inbox/2026-11-08-robot-nav-subsystem-probe.log`.

**It is read-only on purpose.** `rt/map/req`, `rt/loc/req` and
`rt/navigation/param_req` would start or stop mapping on a live robot, and
nothing here publishes anything.

### The charging experiment — run, and negative

`rt/can/info` carries `vbus` and `vin` in decivolts, live at ~10 Hz. No shipped
header mentions charging, plug state or battery current anywhere, so these were
the only candidate for a fast "is it charging" signal.

**They do not track the charger.** Logged across an unplug and a re-plug,
2026-11-08:

| | plugged, 360 s | unplugged, 420 s |
|---|---|---|
| `vbus` | median 535 throughout | **constant 535, zero variation** |
| `vin` | jitter {535, 552, 560, 569, 585} | jitter {535, 552, 560, 594} |

Identical in and out. These are internal rails downstream of the pack, and the
jitter is most likely per-CAN-node samples multiplexed onto one field, which
fits a struct called `CanErrdata_`. Don't retry this.

What works is `battery_level`'s **direction**: ~55% → 60% over ~32 min on
charge, against 60 → 59 → 58 within five minutes off it. So "not charging"
takes 3–5 minutes to see and "charging" 10–15, never less.

```bash
./build/bms_reader --hz 0.2 | tee charge-watch.log          # the signal that works
./build/nav_probe --only can/info --stream --seconds 600    # the one that doesn't
```
