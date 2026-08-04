# Vendor High-Level (gRPC) Examples — Setup, Testing, Debugging

Purpose: run the vendored SDK's raw `high_level/python` examples and
`RobotClient` directly against real hardware — both the robot's WiFi and
wired addresses — independent of `sdk_playground/` (the menu-driven tool)
and `robot_bridge/` (the real edge bridge). This is the "just the SDK,
nothing else" layer: useful for isolating "is this a robot/SDK problem" from
"is this a bridge/playground problem," and it's exactly the layer where a
real robot-side network fault was found and fixed during this repo's first
real-hardware pass. For the polished menu-driven tool instead of raw
scripts, see `sdk_playground/GUIDE.md` and `docs/guides/04-sdk-feature-testing-guide.md`.

## 1. Setup

Any venv that has the vendored high-level package installed works —
`robot_bridge/.venv` and `sdk_playground/.venv` both qualify if you've
followed their own setup guides. From scratch:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e vendor/dobot_quad_sdk/high_level/python
```

Verify the import works before anything else:
```bash
python3 -c "from dobot_quad import RobotClient; print('ok')"
```

## 2. Pick an address

| Connection | Robot IP | Notes |
|---|---|---|
| Wired Ethernet | `192.168.5.2:50051` | The SDK's own documented default (`robot_client.py`'s constructor default, README's connection table, `kill_robot.py`'s quickstart example) |
| WiFi | Site-specific — **do not assume `192.168.1.6`** | The vendored docs assume the robot hosts its own `Rover-*` hotspot at `192.168.1.6`; a real deployed unit may instead be joined to the site's regular WiFi network as a client, at a DHCP-assigned address you have to discover per deployment (check the robot's own display/app, or your router's client list) |

## 3. Testing

**Fastest smoke test** — one line, no example files needed:
```bash
python3 -c "from dobot_quad import RobotClient; print(RobotClient('<address>:50051').get_current_state_name())"
```
A real run of this against a working connection prints the robot's actual
FSM state, e.g.:
```
BALANCE_STAND
```
Note the constructor itself issues a live `GetRobotState` RPC
(`robot_client.py:284-291`) — so successful construction *is* the connectivity
proof; there's no separate "connect" step to get wrong.

**Vendored example scripts** (`vendor/dobot_quad_sdk/high_level/python/examples/`):
```bash
cd vendor/dobot_quad_sdk/high_level/python
python3 examples/e1_get_available_motions.py
python3 examples/e3_auto_state_switch.py
```
These hardcode `192.168.5.2:50051` by default — pass an address as an
argument if you need the WiFi one instead (check each script's own
`sys.argv` handling).

**`kill_robot.py`** — not a test, a hard stop. Terminates the robot's main
controller (switch to PASSIVE → wait 5s → kill processes). Not recoverable
like E-stop; only needed before low-level E3 (LED) or E9 (raw motor)
work — see `03-vendor-low-level-examples-testing-guide.md`.
```bash
python3 examples/kill_robot.py <address>:50051
```

## 4. Debugging — what "the robot is unreachable" actually looks like, and how to isolate the real cause

This section exists because a wired-Ethernet gRPC failure on this repo's
actual hardware turned out to be a **robot-side firewall**, not a code or
config problem, an SDK limitation, or a documentation error — and it took
several distinct techniques, in this order, to prove it. Each is worth
knowing on its own; together they conclusively separate "our setup is wrong"
from "the robot itself is blocking us."

### 4.1 Rule out your own network config first

Before suspecting the robot, confirm your own machine is actually configured
correctly — see `../knowledge/linux-networking-cheatsheet.md` and
`../knowledge/shell-environment-cheatsheet.md` for the underlying concepts.
Minimum checklist:
```bash
ip addr show <interface>        # do you actually have an IP on the robot's subnet?
ip route get <robot-ip>         # does traffic go out the right interface, direct (no "via")?
ping -c 3 <robot-ip>            # is there even L3 reachability?
```
If `ping` fails, that's a cabling/IP-config problem — fix that first (see
`01-jetson-wired-network-setup.md`). If `ping` succeeds but the SDK still can't
connect, move to 4.2.

### 4.2 Distinguish "closed" from "filtered" — the key diagnostic

A `grpc.RpcError` with `UNAVAILABLE` is not by itself informative — it fires
identically whether nothing is listening or something is actively blocking
you. `nmap` tells the difference:
```bash
sudo nmap -Pn -p 1-1000,50051 <robot-ip>
```
| Result | Meaning |
|---|---|
| `closed` | Port reachable, nothing is listening there |
| `filtered` | Something is **actively dropping** the connection attempt — a firewall, not an empty port |

On this repo's actual hardware, port 50051 came back `filtered` — and so did
essentially every other TCP port except 22 (SSH). That's the first real
signal of a firewall, not a missing service.

A raw TCP connect attempt's *error type* corroborates this distinction
further:
```bash
python3 -c "
import socket
s = socket.create_connection(('<robot-ip>', 50051), timeout=5)
"
```
- `ConnectionRefusedError` (errno 111) → immediate RST → **nothing listening**
- `ConnectionResetError` (errno 104) → handshake progressed, then reset → **something is there and rejecting**
- A hang/timeout with no error at all → **silently dropped**, the strongest firewall signal

Don't over-index on a single run: on real hardware this can be
inconsistent from one attempt to the next (reset once, timeout another
time) — that inconsistency is itself a clue that something stateful
(a firewall, not a simple "port doesn't exist") is involved.

### 4.3 Cross-check from a second, independent machine

Repeat 4.1/4.2 from a **completely different host** — different OS if
possible, direct-cabled, no shared network path with the first machine.
This is the step that turns "maybe it's this one Jetson's config" into
"the robot itself behaves this way for everyone":
```bash
# Windows PowerShell equivalent of the socket check above:
$client = New-Object System.Net.Sockets.TcpClient
$client.Connect('<robot-ip>', 50051)   # time this -- a 20+ second hang before failure matches "filtered"
```
If a second machine, on a fresh cable, with correct IP config, gets the
identical failure the first machine did, the remaining explanations all
point at the robot, not at either of your machines. Confirming this against
the vendor's own official example script (not just a hand-rolled test) adds
one more independent data point — different client code path, same result.

### 4.4 If you can get SSH access to the robot: check its own firewall directly

This is the step that actually confirms (not just infers) the diagnosis.
Dobot's own vendored `Dockerfile` sets up `root`/`root` with password auth
enabled by convention — worth trying, though the actual credential on a
real deployed unit is whatever whoever provisioned it set. Once in:
```bash
ss -tlnp | grep 50051         # is anything actually bound, and to which address?
iptables -L -n -v             # or: nft list ruleset / ufw status verbose
```
On the unit this repo tested, the firewall was dropping inbound TCP **and
UDP** on the wired interface for everything except ping and SSH — the fix
was a single rule change on the robot, not anything on the Jetson/dev-PC
side.

### 4.5 If SSH isn't available: escalate with evidence, not a guess

Without robot shell access, 4.1–4.3's evidence (consistent `filtered` result
across multiple independent machines and client implementations, contrasted
with a working ping/SSH) is still a complete, defensible case to bring to
whoever provisioned the robot, or to the vendor directly — see
`docs/audit/2026-07-31-real-hardware-network-blocker-report.md` for the
actual report and vendor message drafted from exactly this evidence.

## 5. What "fixed" looks like

Once the robot-side firewall rule is corrected, the exact same one-liner
from §3 that previously threw `grpc._channel._InactiveRpcError` starts
returning real robot state:
```bash
$ python3 -c "from dobot_quad import RobotClient; print(RobotClient('192.168.5.2:50051').get_current_state_name())"
BALANCE_STAND
```
No code change, no config change on this side — the only thing that
changed was the robot's own firewall rule.

## Don't assume this SDK is WiFi-only for control

An earlier pass at this investigation (before the firewall was found and
fixed) concluded gRPC only works over the robot's WiFi interface, and that
claim made it into `docs/03-sdk-integration.md` and
`06-jetson-deployment-testing-guide.md`. **That conclusion has since been
disproven on real hardware** — the vendored SDK's own README, install
docs, and `RobotClient`'s own constructor default all specify the **wired**
address (`192.168.5.2:50051`) as standard, and once this robot's firewall
was corrected, wired gRPC worked exactly as documented. Treat "it doesn't
work over wired" as a hypothesis to re-verify with the techniques in §4,
not a settled fact — it was wrong once already on this exact project.
