# Running Multiple Edge Devices Against One Robot

Read this **before** starting a second `robot_bridge`. There is a duplicate-command hazard that is not obvious and is not guarded against in code.

For deploying the second device itself, see [`08-raspberry-pi-deployment.md`](08-raspberry-pi-deployment.md) or [`06-jetson-deployment-testing-guide.md`](06-jetson-deployment-testing-guide.md).

---

## 1. ⚠️ The duplicate-command hazard

**Do not run two `robot_bridge` instances with the same `SITE_ID` and `ROBOT_ID`.**

Both would subscribe to the same MQTT command topic:

```
roverhub/{site_id}/{robot_id}/commands
```

MQTT is publish/subscribe, **not** a work queue. Every subscriber receives every message. So one operator clicking "walk forward" **once** results in both bridges independently validating it, sending it over gRPC, and publishing an ack. The robot receives the command twice, and the cloud sees two conflicting ack streams for a single `command_id`.

This is verified in the code, not inferred:

- `connection_manager.py:115-133` — `subscribe_commands()` subscribes to that topic at `qos=1`, with no shared-subscription (`$share/`) prefix and no ownership check. It also re-subscribes on every reconnect, so the behaviour is persistent rather than transient.
- `main.py:66` — `await adapter.connect()` runs **unconditionally**. There is no telemetry-only or read-only mode: if the bridge starts, it holds a gRPC control connection and accepts commands.
- Both would also publish telemetry, state and heartbeat to the same topics, so the cloud's registry takes last-write-wins from two competing sources.

It also breaks the safety rule in `CLAUDE.md`: *"The edge bridge is the sole authority for SDK calls, state transitions, and safety interlocks."* Two authorities means no authority.

---

## 2. Safe configurations

| Goal | How | Safe? |
|---|---|---|
| **Compare Pi vs Jetson DDS/telemetry behaviour** | Only **one** device runs `robot_bridge`. The other runs read-only vendored examples (`e1`/`e2`/`e4`/`e5`/`e6`) or `low_level_sdk_playground`'s subscribe-only menus. DDS is pub/sub — multiple *subscribers* are entirely fine and this is the intended way to compare. | ✅ Recommended |
| **Verify a new device can run the full bridge** | Stop the other device's bridge first, then start this one. One bridge at a time. | ✅ |
| **Both bridges up, same `ROBOT_ID`** | — | ❌ **Never.** §1. |
| **Both bridges up, distinct `ROBOT_ID`** | Avoids the MQTT collision, but the cloud then shows two robots that are physically one, and both still hold gRPC control. Only ever issue commands to one. | ⚠️ Telemetry comparison only |

For that last row, give each device a distinct identity:

```bash
# Jetson  -- robot_bridge/.env
BRIDGE_ID=bridge-jetson-01
ROBOT_ID=robot-dev-01

# Raspberry Pi -- robot_bridge/.env
BRIDGE_ID=bridge-pi-01
ROBOT_ID=robot-dev-01-pi     # must differ, or the topics collide
```

`BRIDGE_ID` alone is **not** sufficient. The command topic is keyed on `SITE_ID`/`ROBOT_ID`, not `BRIDGE_ID` — so two bridges with different `BRIDGE_ID`s but the same `ROBOT_ID` still both receive every command.

---

## 3. Network layout

The robot has **one** Ethernet port, so two wired devices need an unmanaged switch:

```
Robot .2 ── switch ──┬── Jetson .10
                     └── Pi .30
```

**IP allocation on `192.168.5.0/24`:**

| Host | IP |
|---|---|
| Robot | `.2` (factory-fixed) |
| Jetson | `.10` |
| Windows dev PC (cabled direct) | `.20` |
| Raspberry Pi | `.30` |

**Use an unmanaged switch.** They flood multicast, which DDS's SPDP discovery (`239.255.0.1:7400`) requires. A *managed* switch with IGMP snooping enabled and no multicast router present can silently prune it, reproducing the "discovery visible, zero data" symptom documented in `docs/audit/2026-07-31-real-hardware-network-blocker-report.md`. If you must use one and DDS goes quiet, disable IGMP snooping on that VLAN first.

Multiple DDS subscribers on one domain need no special configuration — that's what pub/sub is for.

### 3.1 ⚠️ As deployed 2026-10-16, the two devices are NOT on one segment

The diagram above is the intended layout. It is not what is cabled. Measured:

| Check | Result |
|---|---|
| `ping 192.168.5.10` from the Pi | **100% loss** |
| `ping 192.168.5.30` from the Jetson | **100% loss** |
| ARP for `192.168.5.2` on each | same MAC `3e:30:0e:56:bd:90` on both |
| DDS participants each discovers at `192.168.5.2` | 12 and 11 — **disjoint GUID sets**, neither sees any of the other's |
| `rt/lower/state` writer type hash | Jetson `MINIMAL d4739422…`, Pi `MINIMAL b480f9c8…` |
| `available_motions` over gRPC | Jetson 27, Pi **36** (the Pi's includes `body_wave`, `groove`, `twirl_jump`, `hop_step`) |

Two hosts on one L2 segment cannot fail to ping each other and cannot discover
disjoint participant sets. So the Pi is talking to a **different endpoint** that
also answers as `192.168.5.2` with the same factory MAC — a second robot, or a
second port whose software build differs. The differing motion list says the
software behind each is not the same build.

**What this breaks.** Our vendored `dds_middleware_python` (0.23.3) compiles in
the `dobotmh4::msg::dds_::LowerState_` type, and the type hash it advertises
(`d4739422…`) matches the Jetson's endpoint but not the Pi's (`b480f9c8…`).
Cyclone refuses the match on type assignability and logs nothing — discovery
succeeds, `add_connection` never fires, and the reader sits at zero samples
forever. That is the whole of the Pi's `dds_connected: false` /
`battery_pct: null` / `REJECTED_BATTERY_UNKNOWN` story, and no amount of bridge
restarting fixes it. The cameras keep working because the camera topics' types
do match on both endpoints.

**Forward risk, and the reason this is in a guide rather than a changelog:** if
the endpoint the Jetson uses is ever updated to the build the Pi sees, the
Jetson's `lower_state` dies the same way — including battery, which
`safety_manager` gates on. The vendored wheel has to be upgraded in step with
robot firmware, and `scripts/check_sdk_update.sh` only checks the SDK repo, not
the type ABI.

**How to tell these apart in 20 seconds**, before suspecting the bridge:

```bash
# From each device, with its own cyclonedds.xml:
ssh rover@<device> 'ping -c1 -W1 192.168.5.<the other device>'   # same segment?
# then the lower_state probe in guide 10 section 8.2 -- it must report a
# non-zero rate on a host known to be working before a 0 anywhere means anything.
```

---

## 4. Before issuing any command

Confirm exactly one bridge is live:

```bash
ssh rover@10.0.12.116 "pgrep -af 'python main.py' || echo 'jetson: no bridge'"
ssh rover@<pi-ip>     "pgrep -af 'python main.py' || echo 'pi: no bridge'"
```

Stop one if needed:

```bash
ssh rover@10.0.12.116 "pkill -f 'python main.py'"
```

**The signature of getting this wrong:** watch the ack topic and click once in the UI. Two acks for a single `command_id` means both bridges consumed it.

```bash
mosquitto_sub -h <broker-host> -t 'roverhub/+/+/ack' -v
```

---

## 5. Keeping both devices in sync

⚠️ **The `EDGE_HOST` values below are DHCP leases and will move.** Both devices are
static **only on the robot subnet** (`192.168.5.x` — Jetson `.10`, Pi `.30`). Their
LAN/WiFi addresses come from your router, and guide 08 §4.1 deliberately tells you to
*find* the address rather than assign one.

When a lease moves, three things break, and only one of them is obvious:

| Breaks | How it presents |
|---|---|
| SSH | `Connection refused` — **not** a timeout. Host up, nothing listening, because you are talking to whatever machine took the address |
| SSH host key | `REMOTE HOST IDENTIFICATION HAS CHANGED` — DHCP churn, not an attack. Clear with `ssh-keygen -R <old-ip>` **and** `<new-ip>` |
| **Video in the browser** | **A device on schema `0.0.34` or later reports its own address, so a moved lease corrects itself.** A per-robot entry in `roverhub-frontend/.env`'s `VITE_EDGE_VIDEO_BASE_URLS` (`<robot-id>=http://<lan-ip>:8090`) overrides that report, and a stale one still makes the browser silently fetch from the wrong host: the camera, DDS, bridge and `stream_manager` all stay healthy and there is no error anywhere. Remove stale entries; see guide 19 |

Before suspecting the camera, prove frames are leaving the device:

```bash
curl -s http://<device-ip>:8090/video/front | wc -c    # bytes climbing = the whole path is fine
```

Find the real address by MAC (Pi OUIs are `DC:A6:32`, `E4:5F:01`, `B8:27:EB`):

```bash
sudo nmap -sn 10.0.12.0/24 | grep -iB2 -E 'raspberry|dc:a6:32|e4:5f:01|b8:27:eb'
```

**A DHCP reservation for both devices removes this whole class of problem** and is
the recommended fix rather than chasing addresses. Happened 2026-09-22: the Pi moved
`.22` → `.4` and presented as "the camera is not working on the Pi".

Two scripts, both one-device-at-a-time. **Check** reports drift; **update** closes it:

```bash
# Check only
                             scripts/check_edge_sync.sh    # Jetson (defaults)
EDGE_HOST=10.0.12.4         scripts/check_edge_sync.sh    # Pi

# Deploy: push local commits, pull on the device, clear bytecode, run its tests,
# then re-run the check. Never restarts the bridge.
                             scripts/update_edge.sh        # Jetson (defaults)
EDGE_HOST=10.0.12.4         scripts/update_edge.sh        # Pi
EDGE_HOST=10.0.12.4 DRY_RUN=1 scripts/update_edge.sh      # rehearse
```

Run `update_edge.sh` **once per device, and to completion on each** — the whole
point of a two-device setup is that they diverge silently. It refuses to proceed
on unpushed local commits, since the device pulls from GitHub rather than from
your disk; see guide 07 §2.4 for what every guard is protecting against.

It asks each device how its `shared/` was provisioned, rather than assuming. Both
devices' `shared/` are now clones of `roverhub-shared` (the Jetson's since
2026-09-22; before that it was an `scp`'d copy with no git), and both have a
working GitHub key and SSH remotes. A device still in the old state gets the
schema files copied instead, and the script says so.

Note it compares **HEAD commits**, so a device only reports in-sync while it's on the same branch as your working copy. Deliberately deploying a feature branch to one device for testing will show as `DRIFT` — correct, but worth knowing so the warning doesn't become noise.

`DRIFT` on **edge-side edits** is the one to always take seriously: it means tracked files were modified directly on that device, so those changes exist nowhere else and the next `git pull` may overwrite them.

---

## 6. If this becomes permanent

The current model assumes one authoritative bridge per robot. Supporting genuinely redundant bridges would need real work, not configuration:

- **Ownership/leasing** — one bridge holds a lease and only the holder acts on commands; the other stays hot-standby. Nothing like this exists today.
- **Shared subscriptions** — MQTT 5's `$share/<group>/<topic>` delivers each message to only one subscriber in a group. Would need a broker supporting MQTT 5 shared subscriptions and a change to `subscribe_commands()`. This is the smallest real fix, but it makes command handling non-deterministic between devices, which is questionable for a safety-critical path.
- **A read-only bridge mode** — a config flag that skips `subscribe_commands()` and the gRPC control connection entirely, leaving telemetry only. Probably the most useful near-term addition, and it'd make the "compare two devices" workflow safe by construction rather than by discipline.

None are needed for testing two devices, which §2's one-bridge-at-a-time rule covers. Worth revisiting if redundancy becomes a real requirement.
