# Linux Networking Cheatsheet (for this project)

Personal-reference notes on the Linux networking commands used while setting
up the Jetson — written from the actual troubleshooting session where these
commands diagnosed why the wired link to the robot wasn't working yet
(see `../guides/06-jetson-deployment-testing-guide.md`).

## The core idea: two separate layers

Every network interface has **two independent layers of "connected"**, and
it's easy to conflate them:

1. **Physical/link layer** — is a cable plugged in / is the radio associated
   to an access point? Linux calls this "carrier" — shown as the `LOWER_UP`
   flag.
2. **IP/logical layer** — does the interface actually have an IP address
   configured, so it can send and receive packets? This is what
   NetworkManager calls "connected."

**You can have layer 1 without layer 2.** A cable can be plugged into a
powered-on switch/robot (carrier present, `LOWER_UP` set) while the
interface itself has no IP address at all — which is exactly the state
found during setup: `enP8p1s0` showed `LOWER_UP` (cable is physically live)
but `nmcli device status` showed it as `disconnected` with no IP. The fix
isn't a cabling problem — it's assigning an IP.

## `ip link show`

```
2: enP8p1s0: <BROADCAST,MULTICAST,UP,LOWER_UP> mtu 1500 ...
```

Shows every network interface's **link-layer** state — no IP info at all,
just: does it exist, is it administratively up, and is there a physical
carrier. Key flags:

| Flag | Meaning |
|---|---|
| `UP` | The interface is administratively enabled (`ip link set up` has been run, or it came up enabled by default). Does **not** mean it has an IP or is usable yet. |
| `LOWER_UP` | Physical carrier is present — a cable is plugged into something powered on and link-negotiating (Ethernet), or the WiFi radio is associated to an access point. This is the closest thing to a "link light." |
| `DORMANT` | The device is up but not yet fully connected — seen on `wlP1p1s0` before it joined a WiFi network. Common transient state during WiFi association. |
| `NOARP` | Interface doesn't use ARP (e.g. `can0` — CAN bus isn't even an IP network). |
| `BROADCAST`, `MULTICAST` | The interface supports those frame types — present on essentially all normal Ethernet/WiFi interfaces, not a health indicator. |

**Reading `<BROADCAST,MULTICAST,UP,LOWER_UP>` on `enP8p1s0`:** administratively
up, and a cable is plugged in with a live link partner on the other end.
That's it — no statement about IP connectivity.

## `ip addr show [interface]`

```
2: enP8p1s0: <BROADCAST,MULTICAST,UP,LOWER_UP> mtu 1500 ...
    link/ether 3c:6d:66:bf:4d:90 brd ff:ff:ff:ff:ff:ff
```

Same link info as `ip link show`, **plus** any IP addresses assigned (as
`inet 192.168.5.10/24 ...` lines). **No `inet` line at all means the
interface has zero IP address** — which is what made the missing IP
diagnosable here: `enP8p1s0`'s output had a `link/ether` (MAC address) line
but no `inet` line underneath it.

Run without an interface name (`ip addr show` alone) to see every interface
at once — useful for a first-glance survey before drilling into one.

## `nmcli device status`

```
DEVICE            TYPE      STATE                   CONNECTION
wlP1p1s0          wifi      connected               wifi_PICT
docker0           bridge    connected (externally)  docker0
enP8p1s0          ethernet  disconnected            --
```

NetworkManager's (`nmcli` is its CLI) own view of every device it manages —
one row per physical/virtual interface. This is the **IP/logical layer**
view, distinct from `ip link`'s physical-layer view:

- `STATE connected` means NetworkManager has an active configuration
  (typically including an IP address) applied to that device right now.
- `STATE disconnected` means no configuration is active — even if the cable
  is plugged in and `ip link show` reports `LOWER_UP` for it, as seen here.
- `CONNECTION` names *which* saved profile (if any) is currently active on
  that device. `--` means none.
- `unmanaged` (seen on `l4tbr0`, `can0`, `usb0`, `usb1`) means NetworkManager
  isn't handling that device at all — common for virtual/bridge/CAN
  interfaces that are configured by something else (Docker, a Jetson L4T
  networking service, etc.), not something to "fix."

**This is the command that actually revealed the problem**: `enP8p1s0`
being `disconnected` with `CONNECTION: --`, despite the cable being
physically plugged in, is the direct cause of the ping failure to the
robot.

## `nmcli connection show`

```
NAME                UUID                                   TYPE      DEVICE
wifi_PICT           448ad3e2-f638-40c8-ac5c-ad003ede53c9   wifi      wlP1p1s0
docker0             304ea939-8c0c-4d79-af86-a5b66e43c59b   bridge    docker0
Wired connection 1  2a77ad14-769d-3925-85f6-e1ee83acda01   ethernet  --
```

Lists every **saved connection profile** NetworkManager knows about,
whether or not it's currently active. This is different from
`nmcli device status`, which lists physical *devices*. A profile can exist
here (`"Wired connection 1"`) without being active on any device right now
— its `DEVICE` column shows `--`, matching `enP8p1s0`'s `disconnected`
state above. Profiles carry the actual configuration (IP mode, address,
DNS, etc.) that gets applied to a device once activated.

**Practical distinction:** `nmcli device status` answers "what's happening
on each physical port right now"; `nmcli connection show` answers "what
saved configurations exist, and which one (if any) is driving each port."

## The fix pattern used here

Given a saved-but-inactive `"Wired connection 1"` profile and a device with
no IP, the fix is: rename the profile to something project-specific
(purely cosmetic, but avoids ambiguity in `nmcli connection show` later),
set it to a static IP on the robot's subnet, then activate it on the
device.

```bash
nmcli connection modify "Wired connection 1" connection.id "roverhub-robot-link"
nmcli connection modify "roverhub-robot-link" ipv4.method manual ipv4.addresses 192.168.5.10/24
nmcli connection up "roverhub-robot-link"
ip addr show enP8p1s0   # confirm an inet 192.168.5.10/24 line now appears
ping -c 3 192.168.5.2   # confirm the robot actually responds
```

`nmcli connection modify` edits the saved profile (doesn't apply anything
yet). `nmcli connection up` activates it on its associated device — this
is the step that moves the device from `disconnected` to `connected` in
`nmcli device status`, and is the moment an `inet` line should appear in
`ip addr show`.

## Why this project uses NetworkManager, not netplan

The root repo's architecture docs (`docs/02-system-architecture.md` §19.2)
show a `netplan` YAML example for the static-IP config, since that's
Ubuntu Server's usual default. This particular Jetson image manages
networking via NetworkManager instead (confirmed by `nmcli` working and
returning real device/connection data) — a real, device-specific
difference worth knowing about rather than assuming the docs' netplan
example applies verbatim. When the two disagree, trust what the actual
device reports (`nmcli`/`ip` output), same principle as the SDK-integration
docs' "vendored SDK is the source of truth over prose docs" rule.
