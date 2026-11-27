# 19 — Greet and Greeter mode

**Goal:** know what the Greet button and Greeter mode do on the robot, what
stops them, how to try them the first time, and how to turn Greeter mode off.

Design: `docs/superpowers/specs/2026-11-26-greet-and-greeter-mode-design.md`
(root repo). Wire contract: `shared/schemas/greeter.py`, schema **0.0.36**.
Code: `robot_bridge/greet.py` (the routine), `robot_bridge/greeter.py` (the
watcher), `robot_bridge/greeter_setting.py` (the stored setting),
`perception/people_feed.py` (the people the watcher sees).

> ⚠️ **Nothing here has run on a robot yet.** It is built and tested against
> fakes only. E-Stop has never been fired at a moving robot, and a robot
> dancing by itself near people has never been tried. Do §3 before anything
> else.

---

## 1. What it does

**Greet** (LiveOps › Speak › Greet) sends `GREET`. The robot:

1. loads the greeting (a speech clip made in the console); if it cannot, the
   command fails and nothing moves;
2. starts saying it;
3. waves (`wave`). Wave is a *held* gesture: it waves until `wave` is sent
   again;
4. after `wave_seconds` (default 3 s), sends `wave` again, which ends it;
5. dances, if a dance was chosen (`groove`, `gongxi`, `bounce`, `body_wave`,
   `hip_circle`, `head_circle` — in place, no jumps), and waits out its length;
6. goes back to the stand it was in (`balance_stand`, `walk` or `flying_trot`).

It never stands the robot up and never turns it towards anyone.

**Greeter mode** (a per-robot switch, off by default) does the same by itself,
while the robot stands idle, when the front camera sees someone:

| Trigger | Rule |
|---|---|
| Walks past or up | One person within `trigger_distance_m` (default 3 m) for 0.5 s |
| Stands and faces it | One person within `facing_distance_m` (default 4 m), roughly still, with nose and both eyes visible, for 2 s |
| Waves (schema 0.0.38, `greet_on_wave`, on by default) | One person within `facing_distance_m` with a wrist raised above its shoulder swinging side to side: at least two changes of direction, each swing at least 2 % of the frame's width, within 1.5 s |
| Dance | Only if everyone seen in the last second is at least `dance_min_distance_m` (default 1.5 m) away; otherwise wave and speak only |
| Cooldown | The same person is not greeted again within `cooldown_s` (default 300 s), and the robot greets at most once per `cooldown_s` overall. **A wave is answered even inside that overall wait**, unless the same person was greeted in the last 30 s; a greeting a wave fires still starts the overall wait for walk-ups and facing |

A wave never gets round the safety guards in section 2: the robot still has to
stand idle, with enough battery and nobody holding control. The bridge logs
which trigger fired each greeting (`trigger walk_up`, `trigger facing` or
`trigger wave`), so `journalctl -u roverhub-bridge | grep 'Greeter: greeting'`
tells you why it greeted.

Its greeting goes through exactly the same safety gate as a Greet press (it is
sent as a `GREET` from `greeter`, with no ack published).

### Where the people come from

Perception (guide 14) sends each processed frame's tracked people to the bridge
on **loopback UDP, port 47811** (`PERCEPTION_PEOPLE_FEED_PORT` in
`perception/.env`, `GREETER_PEOPLE_PORT` in `robot_bridge/.env`; they must
match, 0 turns it off). It is local on purpose: Greeter mode must work with the
cloud link down. A frame is sent even when nobody is seen, so the bridge reads
silence as "perception is not running", never as "nobody there". Facing needs
the pose detector (`base.pose`); without it only the walk-up trigger works, and
so does a wave (it reads the wrists and shoulders).

### How far away someone is

The bridge has no depth registered to the camera perception reads, so distance
comes from the person's box on the front camera:

- **ground** — the box's bottom edge is the person's feet on a flat floor; with
  the camera's height and pitch that gives a distance;
- **height** — an upright person of 1.7 m filling the box's height.

The nearer usable one is taken. For the dance check the height estimate assumes
a 1.2 m person, so a child reads nearer, never farther. A box cut off at both
the top and the bottom has no distance, and then nothing triggers
(`no_depth`). Which estimate was used is in the bridge log with each greeting.

The camera constants are **not measured**. Measure them on each robot before
using Greeter mode (§3, step 4) and set them in `robot_bridge/.env`:

| Setting | Default | What |
|---|---|---|
| `GREETER_CAMERA_VFOV_DEG` | 58 | Vertical field of view of the frames perception reads (RTSP front, 1280×720) |
| `GREETER_CAMERA_HEIGHT_M` | 0.30 | Lens above the floor, robot standing |
| `GREETER_CAMERA_PITCH_DEG` | 0 | Positive looking down |

Known weaknesses of the box estimate: a sloped floor, someone sitting or
crouching, someone partly hidden behind furniture (their box ends early and
they read farther), and anyone outside the front camera's view — **the robot
cannot see beside or behind itself**, so the dance check cannot either.

---

## 2. Safety guards

`GREET` is refused, with a reason the console shows, when:

| Reason code | When |
|---|---|
| `REJECTED_ESTOP` | The E-Stop is latched |
| `REJECTED_ROBOT_IN_PASSIVE` | The robot is in `passive` (its own E-Stop) |
| `REJECTED_ROBOT_LYING_DOWN` | `ready` or `stand_down`: a greeting never stands the robot up |
| `REJECTED_NOT_STANDING` | Anything but holding a stand: getting up, driving, mid-gesture |
| `REJECTED_RUN_ACTIVE` | A mission run exists, running or paused |
| `REJECTED_LOW_BATTERY` / `REJECTED_BATTERY_UNKNOWN` | Below the new-work line (15 %), or no reading |
| `REJECTED_NOT_CONTROL_OWNER` | Someone else holds control (the caller holding it, or nobody, is fine) |
| `REJECTED_ROBOT_FALLEN` | The robot has fallen |
| `REJECTED_UNSUPPORTED_ON_WHEEL` | A wheel robot (it has no `wave`) |
| `REJECTED_GREETING_IN_PROGRESS` | A greeting is running; also any drive or motion command sent meanwhile |
| `REJECTED_NOT_ALLOWED_IN_MISSION` | A mission program may not carry `GREET` or `SET_GREETER` |

**What ends a greeting at once:** E-Stop, Take control, Release, Release
E-Stop, a Stand/Sit/gesture or gait command, a mission start — each sends its
own state, which ends the gesture, and the greeting sends nothing more — and
**Stop** in the Speak control (`STOP_SPEAK`), after which the greeting ends its
own wave and stands. A gesture cannot be stopped by dropping its call, only by
another state command.

**Greeter mode** additionally does nothing (status *Blocked*, with the reason)
when: E-Stopped (`estop`), a run exists (`mission_running`), anyone or a nav
goal holds control (`operator_control`, `nav_goal`), the robot is unreachable
(`robot_unreachable`), fallen, lying down (`lying_down`), not standing
(`not_standing`), the battery is unknown or below the setting's minimum
(default 30 %, `battery`), no people frames are arriving (`no_detection` —
perception off, or detection switched off), the feed port cannot be opened
(`feed_unavailable`), or nobody in view has a distance (`no_depth`).

**A restart never turns it on.** The setting lives on the device
(`~/.local/state/roverhub/greeter.json`, the greeting beside it in
`greeter-clips/`); only an operator's `SET_GREETER` writes `enabled: true`. A
missing or unreadable file is off. Turning it **off** is accepted from anyone,
even under the E-Stop latch.

Idle power-down (`IDLE_PASSIVE_TIMEOUT_S`, 300 s) still lies an idle robot down,
after which Greeter mode is blocked `lying_down` — it does not stand it back up.
A greeting counts as activity, so each one restarts that count.

---

## 3. The first test

Do it in this order, and stop at the first surprise.

1. **The space:** the robot alone in an empty area, at least 3 m clear all
   round, on a flat floor. Nobody near it but the operator.
2. **The operator:** present the whole time, with the **handheld remote in
   hand**, and the console's E-Stop on screen. The remote is the fallback if a
   console E-Stop or its release does not answer (OD-9).
3. **Greet by hand first, no dance:** stand the robot, press Greet with no
   dance. Watch it wave, stop waving and stand. Then press Greet again and press
   **Stop** while it waves: it must stop waving and stand. Then again and press
   **E-Stop** while it waves; release with Release E-Stop (and the remote if it
   does not answer). Only then try one dance, from at least 2 m away.
4. **Measure the camera** (Greeter mode off): set `GREETER_LOG_DISTANCES=true`
   in `robot_bridge/.env` and restart the bridge. Stand at 1.5 m, 3 m and
   4.5 m (tape-measured) in front of the robot and read what the bridge makes
   of it: `journalctl -u roverhub-bridge -f | grep 'nearest person'` prints the
   distance and its source every 2 s. Correct `GREETER_CAMERA_*` until the
   readings agree within ~0.3 m, restarting each time; then set
   `GREETER_LOG_DISTANCES` back to false.
5. **Greeter mode, operator alone:** turn it on from the console with dance
   **None**. Walk slowly up to the robot from 5 m and stop at 2.5 m: it should
   greet once. Stay: it must not greet again (cooldown). Take control: status
   *Blocked — operator control*. Turn it off.
5a. **A wave** (Greeter mode on, dance **None**, operator alone): stand still at
   3.5 m (beyond the walk-up distance), not facing it squarely, and wave one hand
   above your shoulder. It should greet within about a second, and the journal
   line should say `trigger wave`. Wave again straight away: nothing (30 s for
   the same person). Hold the arm up without moving it: nothing.
6. **Only then** a dance, with the operator the only person in view, starting
   farther than `dance_min_distance_m`.

Never leave Greeter mode on with nobody watching until E-Stop has been tested on
a moving robot.

---

## 4. Deploy

The backend and console must be updated first: a 0.0.35 backend refuses the new
commands. Then, **each step only with the operator's go-ahead**, per guide 07
§2.4 (do not run these from this guide unattended):

```bash
# From the root of the repo, Git Bash on the dev machine.
roverhub-edge/scripts/update_edge.sh                        # Jetson
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/update_edge.sh   # Pi (DHCP -- check the address)

# If the on-device tests line says FAIL, stop. Otherwise restart the bridge
# and perception (both run as rover with Restart=always; no sudo):
ssh rover@<ip> 'kill -TERM $(systemctl show -p MainPID --value roverhub-bridge)'
ssh rover@<ip> 'kill -TERM $(systemctl show -p MainPID --value roverhub-perception)'
```

`shared/` and the bridge move together (CLAUDE.md): `command_sender.py` and
`greeter.py` read the 0.0.36 schema. A bridge on an older `shared/` still
starts, and refuses `GREET`/`SET_GREETER` with `REJECTED_GREETER_UNAVAILABLE`.

Check after: `ssh rover@<ip> 'ss -lun | grep 47811'` shows the bridge listening,
and the console's Greeter status reads *Off* (not "Update the robot").

---

## 5. Turning it off

- **From the console:** the Greeter switch (LiveOps › More, or the robot's
  Fleet overview) → off. It sends `SET_GREETER` with `enabled: false`, which
  is accepted from anyone, in any state, under the E-Stop latch too.
- **A greeting in progress:** Stop, Take control or E-Stop.
- **Without the console:** on the device,
  `echo '{"enabled": false}' > ~/.local/state/roverhub/greeter.json`, then
  restart the bridge (it reads the file at start). Or set
  `GREETER_PEOPLE_PORT=0` in `robot_bridge/.env` and restart: no watcher at all.
