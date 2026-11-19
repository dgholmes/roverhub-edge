# Vendor Low-Level (DDS) Examples — Setup, Testing, Debugging

Purpose: run the vendored SDK's raw `low_level/python` examples (`e1`–`e9`)
directly against real hardware, on a Jetson/Raspberry Pi/Linux host wired to
the robot. This is the layer below `low_level_sdk_playground/`'s
menu-driven tool (see `05-low-level-sdk-playground-guide.md`) and below
`robot_bridge/`'s own DDS integration — the fewest moving parts possible,
which is exactly why it's the right place to prove DDS works at all before
trusting anything built on top of it. Every step here reflects gaps that
were actually hit, in order, getting this working for the first time on
real hardware — not a hypothetical checklist.

## 1. Setup — the real, tested sequence

### 1.1 Install the DDS middleware

```bash
cd vendor/dobot_quad_sdk/dist
sudo dpkg -i dds-middleware-with-thirdparty_*_arm64.deb   # 0.25.11 at the current SDK pin
export CYCLONEDDS_HOME="/usr/local/"
```

### 1.2 Install the native libraries the compiled Python wheel needs

**Not optional, and not installed by the `.deb` or by `pip`.** Skipping this
doesn't fail at install time — it fails the first time you
`import dds_middleware_python`, with:
```
ImportError: libyaml-cpp.so.0.7: cannot open shared object file: No such file or directory
```
```bash
sudo apt update
sudo apt install -y libboost-dev libopencv-dev libyaml-cpp-dev
```
(The exact group the vendored SDK's own `Dockerfile` installs together —
`libyaml-cpp-dev` is the one confirmed necessary by actually hitting the
error; the other two are included since the Dockerfile always installs all
three as a set.)

### 1.3 Configure the DDS network interface — use the auto-detect script, not the doc's manual XML instructions

The vendored README/`installation.md` show a quick-reference snippet:
```xml
<NetworkInterfaces>"enp2s0"</NetworkInterfaces>
```
**This tag doesn't actually exist anywhere in the real `cyclonedds.xml`.**
The vendor's own doc snippet is inaccurate — the real file's schema is:
```xml
<Interfaces>
    <NetworkInterface name="<USER_PORT_INTERFACE>" priority="default" multicast="true" />
</Interfaces>
```
Rather than hand-editing based on the doc's wrong snippet, use the vendored
auto-detect script, which generates a file using the *real* schema and
correctly detects the interface:
```bash
source vendor/dobot_quad_sdk/setup_cyclonedds_env.sh
```
Expect:
```
✓ Detected network interface: enP8p1s0
✓ Configured CYCLONEDDS_URI=/tmp/cyclonedds_auto.xml
```
**Must be `source`d, not run as `./setup_cyclonedds_env.sh`.** Running it
normally starts a child process whose `export` disappears the moment that
process exits — your shell never sees it. See
`../knowledge/shell-environment-cheatsheet.md` for why.

**Neither `CYCLONEDDS_HOME` nor `CYCLONEDDS_URI` survives a new terminal.**
Both are plain shell exports, never written to a file. A fresh SSH session
or terminal tab starts with neither set — if something that worked a
moment ago suddenly can't find its config, check this first:
```bash
echo $CYCLONEDDS_URI   # expect /tmp/cyclonedds_auto.xml -- if empty or
                        # pointing anywhere else (e.g. a path from an old
                        # `export CYCLONEDDS_URI=file://$(pwd)/...` in a
                        # different directory), re-source the script above
                        # IN THIS SHELL
```

There's also an optional `cyclonedds ps` CLI (from the separate PyPI
`cyclonedds` package) that can sanity-check the DDS runtime directly — see
§1.5 below for why it's not required and usually not worth installing.

### 1.4 Install the Python bindings — exact architecture, not a glob

```bash
python3 --version   # must be 3.10.x -- the wheel is cp310-specific
pip install vendor/dobot_quad_sdk/dist/dds_middleware_python-*-linux_$(uname -m).whl
```
`dist/` ships wheels for **both** `aarch64` (Jetson) and `x86_64` (a Linux
dev box) — a bare `dds_middleware_python-*.whl` glob matches both files at
once, and `pip install` aborts entirely once it reaches the one that
doesn't match your platform, even though the correct one would have
installed fine. `linux_$(uname -m)` expands to exactly the matching file
either way.

Verify before moving on — this catches both the missing-native-library
issue from §1.2 and any wheel/arch mismatch in one step:
```bash
python3 -c "import dds_middleware_python; print('ok')"
```

### 1.5 Skip `pip install cyclonedds` unless you specifically want its CLI

Nothing that actually matters imports it — not the `e1`–`e9` examples, not
`low_level_sdk_playground`, not `robot_bridge/`. All of them only import
`dds_middleware_python` (installed above). On a Jetson there's no prebuilt
wheel for the separate `cyclonedds` PyPI package, so `pip install
cyclonedds` tries to build from source and fails:
```
Could not locate cyclonedds. Try to set CYCLONEDDS_HOME or CMAKE_PREFIX_PATH
```
If you want the `cyclonedds ps` diagnostic CLI anyway:
```bash
export CMAKE_PREFIX_PATH="/usr/local:$CMAKE_PREFIX_PATH"
pip install cyclonedds
```

## 2. Testing

All examples live in `vendor/dobot_quad_sdk/low_level/python/`, run from
that exact directory (they load `config/dds_config.yaml` via a relative
path):

```bash
cd vendor/dobot_quad_sdk/low_level/python
python3 e4_imu_state_sub.py
```

| # | File | Topic | Throttle | Safety |
|---|---|---|---|---|
| E1 | `e1_rgb_image_sub.py` | `rt/camera/camera2\|3/image_compressed` | none — prints every frame | read-only |
| E2 | `e2_depth_image_sub.py` | `rt/camera/camera2\|3/image_depth` | none | read-only |
| E4 | `e4_imu_state_sub.py` | `rt/lower/state` (IMU fields) | prints at most 2/sec | read-only |
| E5 | `e5_motor_state_sub.py` | `rt/lower/state` (motor fields) | same message as E4/E6 | read-only |
| E6 | `e6_bms_state_sub.py` | `rt/lower/state` (battery fields) | prints at most 2/sec | read-only |
| E3, E7, E9 | LED / voice / raw motor cmd | — | — | **require `kill_robot.py` first** — see `02-vendor-high-level-examples-testing-guide.md` §3 |

**E4, E5, and E6 all subscribe to the exact same topic** (`rt/lower/state`)
— they're different field-accessors on one shared message
(`imu_state()`/motor state/`bms_state()`), not independent data sources.
Testing more than one of them tells you nothing extra about topic-level
reception; E1 (a genuinely different topic/publisher) is the real
second data point if you want to check whether a problem is topic-specific
or systemic.

**About the 500ms print throttle in E4/E5/E6** — don't mistake it for a bug
that could hide real data. It only rate-limits *print frequency after the
first sample*:
```python
last_time = time.time()          # set at import, before DDS even connects
def callback(state):
    ...
    if (now - last_time) * 1000 < 500:   # only skips PRINTS, not reception
        return
```
By the time any real sample could possibly arrive, discovery has already
taken several seconds — far more than 500ms — so the *first* invocation is
guaranteed to pass this check and print. Total silence really does mean
zero samples received, not a throttled-away one.

**Let it run at least 15–30 seconds before Ctrl+C.** DDS discovery isn't
instant, and killing it immediately produces no error *and* no data — which
is genuinely ambiguous (still discovering vs. actually blocked), not a
clear pass/fail.

**What success actually looks like** (real captured output, once the setup
above and the robot's own network were both correct):
```
Received LowerState #482
IMU State:
  Quaternion: [0.9999060034751892, 0.0034439999144524336, -0.006785999983549118, 0.011365000158548355]
  Gyroscope (rad/s): [0.005126067437231541, 0.001035626046359539, 0.0019437732407823205]
  Accelerometer (m/s²): [0.11630100011825562, 0.0679209977388382, 9.86538028717041]
  RPY (roll, pitch, yaw in rad): [0.006734300870448351, -0.013650516979396343, 0.022685565054416656]
```
Sanity-check the numbers, don't just check that *something* printed: the
accelerometer's ~9.8 magnitude is gravity (robot upright and roughly
stationary), the near-zero gyroscope confirms it wasn't moving, and the
near-identity quaternion confirms a level orientation. Physically
implausible numbers are worth treating with the same suspicion as no data
at all.

## 3. Debugging — discovery alive, but zero data on every topic

This was the actual sequence of tests that separated "our setup is wrong"
from "the robot is blocking us" — in order, cheapest first.

### 3.1 The starting symptom

`e4_imu_state_sub.py` (and separately, `e1_rgb_image_sub.py` — a completely
different topic/message type) both ran with **zero errors** and produced
**zero output**, even after a full 30-second wait with nothing else
printed in between. Per §2's throttle explanation, this can't be a print
rate-limit artifact — it means the callback was never invoked at all, on
either topic.

### 3.2 Check whether discovery is happening at all

```bash
sudo apt install -y tcpdump
sudo tcpdump -i <wired-interface> -n udp and host <robot-ip>
```
(run this in a second terminal while an example script is running in the
first)

Look for two patterns:
- `<robot-ip>.<port> > 239.255.0.1.7400: UDP` — the robot's own SPDP
  discovery multicast (`7400` is the standard RTPS port for domain 0:
  `7400 + 250×domain_id`; `239.255.0.1` is the default SPDP multicast
  group). Seeing this proves the robot is alive and announcing itself.
- `<your-ip>.<port> > <robot-ip>.<varying-ports>: UDP` — your side
  responding to what it learned from the multicast announcement, unicast,
  to several different ports (the robot's per-endpoint locators).

**The tell for a one-way block:** if every packet is one of the two
patterns above, and there is **not a single packet going the other
direction** (`<robot-ip> unicast > <your-ip>`), the robot is shouting into
the multicast group and hearing nothing back — or more precisely, *you*
never receive anything addressed back to you specifically. That's
consistent with something dropping inbound UDP to the robot, so your
replies never arrive there, and it never has a reason to send you anything
else.

### 3.3 Confirm it with a firewall fingerprint, not just packet-shape inference

Send UDP to known-closed ports on the robot and check for the ICMP
"port unreachable" reply that a normal, unfirewalled OS is required to
send:
```python
import socket, time

def probe(host, port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(3)
    s.connect((host, port))
    s.send(b"probe")
    time.sleep(1.5)
    try:
        s.send(b"probe2")
        s.recv(1)
        return "unexpected data"
    except ConnectionRefusedError:
        return "ICMP-UNREACHABLE (reached the host; port just closed, NOT firewalled)"
    except socket.timeout:
        return "SILENCE (dropped -- firewalled, or open+ignoring)"
    finally:
        s.close()

print(probe("127.0.0.1", 44445))   # control -- must return ICMP-UNREACHABLE
print(probe("<robot-ip>", 44444))  # random closed port on the robot
```
A healthy host **always** answers a closed UDP port with ICMP unreachable —
that's what the control probe (against your own loopback) proves the
method itself works. Total silence against the robot, on multiple random
ports, is the same DROP-rule signature confirmed for TCP in
`02-vendor-high-level-examples-testing-guide.md` §4.2 — now shown for UDP too.

### 3.4 This is the same root cause as the gRPC issue

A robot-side firewall dropping inbound TCP *and* UDP on the wired interface
(except ping and SSH) explains both problems with one fact: gRPC's TCP
connections get rejected/timed out, and DDS's UDP replies never reach the
robot, so discovery is one-way and no topic ever completes a match. See
`02-vendor-high-level-examples-testing-guide.md` §4 for the full gRPC-side
diagnosis and §4.4/4.5 for how to actually get it fixed (robot SSH access,
or vendor escalation).

## 4. What "fixed" looks like

Once the firewall was corrected, the exact same `e4_imu_state_sub.py`
command — no code or config change on this side — started producing real,
physically sane IMU data continuously (see §2's sample output above).
