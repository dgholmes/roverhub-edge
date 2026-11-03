# Jetson Wired Network Setup (Robot Link)

Purpose: get the Jetson's wired Ethernet port assigned a static IP on the
robot's `192.168.5.0/24` subnet and confirm it can actually reach the robot.
Follow this on any new device, substituting the actual interface name and
IP you find in Step 1.

For *why* each command shows what it shows, see
[`../knowledge/linux-networking-cheatsheet.md`](../knowledge/linux-networking-cheatsheet.md).
This doc is the checklist; that one is the explanation.

## Quick reference (once you know your interface name)

```bash
nmcli connection modify "roverhub-robot-link" ipv4.method manual ipv4.addresses 192.168.5.10/24
nmcli connection up "roverhub-robot-link"
ip addr show <wired-interface>
ping -c 3 192.168.5.2
```

The profile is named `roverhub-robot-link` rather than NetworkManager's
generic default (`"Wired connection 1"`) so it's unambiguous in
`nmcli connection show` on a device that might have other wired profiles —
see Step 3 for renaming an existing default profile or creating a new one
with this name.

## Step 1 — Identify the actual interface names

**Do not assume `eth0`/`wlan0`.** Newer JetPack images use "predictable
network interface names" instead (e.g. `enP8p1s0` wired, `wlP1p1s0` WiFi),
not `eth0`/`wlan0` as the broader project docs assume. Always confirm on
the physical device:

This is not Jetson-specific pedantry — it changes per board and per OS image:

| Host | Wired | WiFi |
|---|---|---|
| Jetson Orin Nano Super, JetPack 6 (observed) | `enP8p1s0` | `wlP1p1s0` |
| Raspberry Pi OS (Bookworm and later) | `end0` | `wlan0` |
| Raspberry Pi OS (older) / generic Ubuntu | `eth0` | `wlan0` |
| x86 PC (Dobot's own SDK examples) | `enp2s0` | — |

So if you bring up a Raspberry Pi as a test host, expect different names than
everything below — the *steps* transfer, the *names* don't.

For DDS specifically, don't transcribe the name you find here into a config
file at all. `roverhub-edge/scripts/setup_dds_env.sh` detects it by route to
the robot and generates the CycloneDDS config, which is why that script is
portable across all of the above. You still need the name for the static-IP
steps below.

```bash
ip link show
```

Look for:
- The **wired** interface: usually named like `enP8p1s0`, `eth0`, or
  `enxAABBCCDDEEFF` — an Ethernet MAC in the `link/ether` line, and (once a
  cable is plugged into a powered-on device) the `LOWER_UP` flag present.
- The **WiFi** interface: usually named like `wlP1p1s0` or `wlan0`.
- Ignore `lo` (loopback), `docker0` (Docker's bridge), `can0` (CAN bus —
  not an IP network), `l4tbr0`/`usb0`/`usb1` (Jetson's own
  L4T USB-networking/gadget bridge) — none of these are the robot link.

Write down the wired interface name — every command below needs it.

## Step 2 — Confirm the cable is physically connected

```bash
ip addr show <wired-interface>
```

- `LOWER_UP` in the flags = a cable is plugged in and link-negotiated with
  something powered on (the robot, or a switch). If this flag is **absent**,
  stop here and check the physical cable/robot power before continuing —
  no amount of IP configuration fixes a bad physical connection.
- No `inet ...` line under the interface = no IP assigned yet. This is
  expected at this point and is what Step 3 fixes. `LOWER_UP` present with
  no `inet` line is a common false alarm — the cable is fine, it's purely a
  missing-IP problem, not a physical one.

## Step 3 — Check NetworkManager's view

```bash
nmcli device status
nmcli connection show
```

- `nmcli device status` — find your wired interface's row. If `STATE` is
  `disconnected` (even with `LOWER_UP` present at the link layer per Step
  2), NetworkManager has no active IP config on it — that's what you're
  about to fix.
- `nmcli connection show` — look for a wired profile. A fresh Ubuntu/JetPack
  install typically auto-creates one named `"Wired connection 1"` — rename
  it to something unambiguous rather than keeping the generic default:
  ```bash
  nmcli connection modify "Wired connection 1" connection.id "roverhub-robot-link"
  ```
  Renaming is metadata-only — it doesn't drop an already-active connection.
  If no wired profile exists at all yet, create one directly with the
  right name instead:
  ```bash
  nmcli connection add type ethernet ifname <wired-interface> con-name "roverhub-robot-link"
  ```

## Step 4 — Assign the static IP and activate

Pick an unused address on `192.168.5.0/24` (the robot itself is always
`.2` — don't collide with it; e.g. `.10`):

```bash
nmcli connection modify "roverhub-robot-link" ipv4.method manual ipv4.addresses 192.168.5.10/24
nmcli connection up "roverhub-robot-link"
```

`ipv4.method manual` switches the profile off DHCP (which would never get
an address here anyway — nothing on this link hands out DHCP leases) onto
a fixed address. `connection up` both applies the config to the interface
and activates it — this is the step that flips `nmcli device status` from
`disconnected` to `connected`.

## Step 5 — Verify

```bash
ip addr show <wired-interface>   # expect an inet 192.168.5.10/24 line now
ping -c 3 192.168.5.2            # expect real replies, not 100% loss
```

If the ping still fails after an `inet` line appears, the IP layer is
configured correctly but something else is wrong — check the robot is
actually powered on and booted, and that the cable is plugged into the
robot's Ethernet port specifically (not some other port on a switch that
doesn't reach it).

## Step 6 — Confirm the DDS interface name matches

`cyclonedds.xml`'s `<NetworkInterfaces>` must name the **same interface**
confirmed in Step 1 — not `eth0`. Don't write it by hand: `source
scripts/setup_dds_env.sh` detects the interface by route to the robot and
generates the config (see `06-jetson-deployment-testing-guide.md` §9). The
bridge reads the interface only from that config, via `CYCLONEDDS_URI`; it has
no interface setting of its own in `robot_bridge/.env`.

## Troubleshooting

| Symptom | Cause |
|---|---|
| `ip link show` doesn't show anything that looks like a wired NIC | Wrong device, or the NIC is genuinely disabled — check `rfkill list` / BIOS-equivalent settings; unlikely on a Jetson devkit. |
| `LOWER_UP` absent on the wired interface | No physical link — check the cable is seated at both ends and the robot (or intermediate switch) is powered on. |
| `nmcli connection up` fails with a timeout/activation error | Another profile may already be bound to the same device — check `nmcli connection show` for a second ethernet profile and `nmcli connection down` it first. |
| `nmcli connection modify "Wired connection 1" connection.id ...` fails with "no such connection" | The default profile has a different generic name on this image (or was already renamed) — run `nmcli connection show` first and substitute whatever wired profile name actually appears. |
| This device manages networking via `netplan` instead of NetworkManager (`nmcli` not installed or not working) | Use the `netplan` approach instead — see the root repo's `docs/02-system-architecture.md` §19.2 for that YAML example. Check which one applies with `nmcli general status` (works → NetworkManager) vs. looking for `/etc/netplan/*.yaml` (present and NetworkManager absent → netplan). |
