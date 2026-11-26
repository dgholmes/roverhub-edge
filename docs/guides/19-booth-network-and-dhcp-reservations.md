# 19 — Booth network: DHCP reservations for the laptop and every edge device

**Goal:** on the network you bring to a site or an exhibition booth (a travel
router you own), give the console laptop and each edge device an address that
does not move. Then check, from the console, which address each device is
reporting and where the console got it from.

**Where things run:**

| Step | Where |
|---|---|
| Read MAC addresses (§3) | Each edge device, over SSH, and the laptop |
| Make the reservations (§4) | The travel router's admin page |
| Check the result (§6) | The console, and one `curl` from the laptop |

This is network configuration, not code. Nothing here is needed to make the
video address be discovered: advertisement needs no `.env` edit and no bridge
restart. The one `.env` edit the booth setup can need is pointing each
device's `CLOUD_MQTT_URL` at the laptop's reserved address (§4). It pairs with the bridge advertising its own video address
(schema `0.0.34`, design
`docs/superpowers/specs/2026-11-26-edge-address-discovery-design.md` in the root
repo): advertisement makes a moved lease heal itself, and reservations stop the
lease moving in the first place. Each covers the other's failure.

---

## 1. Why: leases move, and the failure is silent

The edge devices are static **only on the robot subnet** (`192.168.5.x` —
Jetson `.10`, Pi `.30`). Their LAN/WiFi address is a DHCP lease from whatever
router they are on, and guide 08 §4.1 tells you to *find* it rather than assign
it. Leases move. rover-pi's has moved twice on record:

| Date | rover-pi's LAN address |
|---|---|
| 2026-09-22 | `10.0.12.22` → `10.0.12.4` (an unrelated device took `.22`) |
| 2026-11-26 | `10.0.12.4` → `10.0.12.101` (nothing took `.4`; it just times out) |

What it looks like, both times: **the robot reads online.** Telemetry, state and
commands all work, because the bridge dials *out* to the broker and does not
care what its own address is. Only the video dies — the console fetches it from
the old address — and it presents as a dead camera. Nothing errors anywhere.
Guide 09 §5 lists the other symptoms (SSH `Connection refused`, a host-key
warning that is churn rather than an attack).

The worked example from 2026-11-26, with the commands and their output, is in
the **root** repo at
`docs/research-notes/_inbox/2026-11-26-rover-pi-lease-moved-video-dead.md`.

A booth makes this worse, not better: a new network, devices powered on in a
different order every morning, and nobody at the stand with a Node toolchain to
rebuild the console.

---

## 2. What to reserve, and why each one

| Reserve | So that | What breaks without it |
|---|---|---|
| **The console laptop** | Each device's `CLOUD_MQTT_URL` (`mqtt://<laptop>:1884`) stays true at every venue | The bridges dial a broker that is not there. Robots go offline in the console, and **nothing can tell a device the new address**: it has to reach the broker before it can hear anything |
| **Each edge device** | The video address the device advertises, and any `VITE_EDGE_VIDEO_BASE_URLS` entry you still keep, stay correct | Video goes silent until the device re-registers (advertisement) or someone edits the console's `.env` and rebuilds (override) |

⚠️ **The broker's plain-MQTT port on the laptop is `1884`, not 1883.** On the
dev machine 1883 is held by another project's broker, and Mosquitto is
published on 1884 instead; both devices' `CLOUD_MQTT_URL` already point at
1884. See `docs/dev-setup.md` "Two brokers, one port" in the root repo. The
browser's MQTT-over-WebSocket port, 9001, is unchanged.

The laptop reservation is the one advertisement cannot replace. Discovery runs
device → broker; the device has to know the laptop's address *first*.

---

## 3. Read each MAC address

A reservation binds an IP address to a MAC address, so you need the MAC of the
interface that actually carries the LAN — on the edge devices that is WiFi, not
the wired robot link.

**Don't guess the interface name** (`wlan0`, `wlP1p1s0`, … differ per board and
OS image, exactly as the wired ones do). Ask the routing table which interface
reaches the laptop, then read that interface's MAC:

```bash
ssh rover@<device-ip> 'ip route get <laptop-ip>'
# ... dev <IFACE> src <device-ip> ...      <- the interface and the address it uses

ssh rover@<device-ip> 'ip link show <IFACE>'
# ... link/ether aa:bb:cc:dd:ee:ff ...     <- the MAC to reserve
```

`ip -br link` lists every interface and MAC on one line each, if you would rather
see them all. Ignore the wired robot-link interface — it is on `192.168.5.0/24`,
which the router never sees.

On the Windows laptop, `ipconfig /all` lists a **Physical Address** for each
adapter; take the one on the adapter connected to the travel router.

⚠️ **Check the router sees the same MAC.** Some systems randomise the WiFi MAC
per network. If the MAC in the router's client list differs from what `ip link`
or `ipconfig` printed, the reservation will never match. Reserve the MAC the
router actually sees, or turn randomisation off for that network on the client.

---

## 4. Make the reservations on the router

Every consumer and travel router has this, under one of a few names:
**DHCP reservation**, **Address reservation**, **Static lease**, **Static DHCP**,
or **Bind IP to MAC**. It usually lives under LAN or DHCP server settings, and
the client list is often on the same page with a button to reserve a connected
client directly.

For each of the three machines (laptop, rover-jetson, rover-pi):

1. Enter the MAC from §3 and an IP address for it.
2. Pick addresses **inside** the router's subnet but **outside** its DHCP pool
   if the router lets you, so no other client can be handed the same one. Some
   routers require reservations inside the pool; then any free address in it
   is fine.
3. Write the three addresses down next to the device names. They are what goes
   into `CLOUD_MQTT_URL` (the laptop's) and `EDGE_HOST` for
   `scripts/check_edge_sync.sh` / `scripts/update_edge.sh` (the devices').
4. Make each client take its new address: disconnect and reconnect its WiFi, or
   reboot it. A client keeps its current lease until it renews.

If the laptop's reserved address differs from what each device's
`robot_bridge/.env` has in `CLOUD_MQTT_URL`, that `.env` line has to change once,
on each device (and the bridge restarted, robots idle). After that it stays true
at every venue, as long as the same router comes along.

---

## 5. Which address a device advertises, and its limits

From schema `0.0.34` the bridge puts a `video_base_url` in its retained
registration. It is built from **the local address of the socket the bridge
uses to reach the broker**, plus the video port (`VIDEO_STREAM_PORT`, default
`8090`): `http://<that address>:8090`. See
`robot_bridge/connection_manager.py`, `video_base_url_from_sockname()`.

That rule means, by construction:

- It is the device's address **on the network the broker is on** — the LAN, not
  the robot link. It is never `192.168.5.x`.
- It names no interface, so it works the same on the Jetson and the Pi.
- It is re-derived on every registration publish, and the registration is
  re-sent every heartbeat, so a new lease corrects itself without anyone acting.
- If the bridge has never been able to read its socket, the field is `None` and
  the bridge logs `video base URL unknown, registering without it` once. That
  means "this device does not report one", never "no video".

**What the bridge refuses to advertise, and what it does when it cannot read
its connection.** The bridge never advertises a link-local address (`fe80::/10`,
`169.254.x.x`) or one with an IPv6 zone id (`%wlan0`), because no browser can
use them; it treats those like an unreadable connection. If it cannot read its
connection to the broker for a moment (a reconnect), it keeps republishing the
last good address instead of publishing nothing, so a reconnect does not blank
the console's video (it logs `reusing the previous address` once). A moved lease
is picked up on the next publish that can read the connection. A freshly
restarted bridge has no last good address, so it advertises nothing until its
first successful connect.

**Its limits, stated plainly:**

- **Advertising an address is not the same as the console reaching it.** The
  browser still fetches video straight from the device. If the laptop and the
  device are on networks with no route between them — NAT in between, a VPN on
  one side, the laptop on a different network from the router — the advertised
  address will be correct and unreachable.
- **The console's `VITE_EDGE_VIDEO_BASE_URLS` entry for a robot wins** over what
  the device advertises. That is deliberate: it is the repair you have at a
  venue when the advertised address is wrong. But it also means a **stale entry
  hides advertisement completely.** To see advertisement working, remove that
  robot's entry from `roverhub-frontend/.env` and restart the dev server (see
  "Before the show" in §6). The single-device `VITE_EDGE_VIDEO_BASE_URL` is
  different: it is only a fallback, used when a robot has neither a per-robot
  entry nor a reported address.

---

## 6. Check the result

**In the console:** Fleet › open the robot › the **Edge device** tab › the
**Device** section. Three rows matter:

- **Video address** is the address the console will fetch video from.
- **Address from** says where that address came from (the badges below).
- **Last reported** says when the device last sent its registration.

| Address from | Meaning at the booth |
|---|---|
| **Reported by the device** | The device told the console its address. Advertisement is working. This is the goal |
| **Set in this console** | The console's own `.env` is in use. A per-robot `VITE_EDGE_VIDEO_BASE_URLS` entry **wins over** whatever the device reports, and a stale one hides advertisement: if the device should be the source, remove the entry (§5). The single `VITE_EDGE_VIDEO_BASE_URL` is only a fallback, shown when the device reports nothing; if that is what you are seeing, the device is not reporting an address (compare the next row, and check its bridge is `0.0.34` or later) |
| **The device does not report one** | The bridge is older than `0.0.34`, or has not yet been able to read its own address. Update it with `update_edge.sh`, or wait for its first connect |

### Before the show

1. On the exhibition laptop, open `roverhub-frontend/.env` and **remove every
   `VITE_EDGE_VIDEO_BASE_URLS` entry** of the form
   `rover-<name>=http://<old-ip>:8090`. A stale entry hides the correct
   advertised address, so the badge reads **Set in this console** and the video
   stays dead.
2. Restart the dev server (the `.env` is read at start-up).
3. In the console, check each robot's **Address from** reads **Reported by the
   device**.

A reported address only says the device claims it; it does not prove the laptop
can reach it (§5). The "For developers" block has a separate row also called
"Device address" that shows only the host, used for the SSH hints. It is not
the video address. Org › Devices shows the **Video address** for every robot in
one table.

**From the laptop, the quick proof that the device is reachable.** Which
command depends on the device's `VIDEO_SOURCE`:

```bash
# VIDEO_SOURCE=dds -- the MJPEG relay. Proves frames are leaving the device.
curl -s http://<device-ip>:8090/video/front | wc -c    # a climbing byte count = the path works

# VIDEO_SOURCE=rtsp (rover-jetson) -- port 8090 only forwards the WebRTC
# handshake and answers no GET, so ask the handshake endpoint instead.
curl -s -o /dev/null -w '%{http_code}\n' -X OPTIONS http://<device-ip>:8090/video/front/webrtc   # 204
```

Stop the first with `Ctrl+C`. A climbing number, or `204`, means the device is
serving and the laptop can reach it, so a blank player points at the console's
address, not the camera. Nothing, or a connection error, means the laptop
cannot reach that address at all — check the reservation and that both are on
the travel router. (On `rtsp` a `204` proves the handshake path only; the
video itself then flows over WebRTC's own connection, directly between browser
and device.)

---

## 7. Out of scope: LTE

On a cellular uplink a device sits behind carrier NAT and will faithfully
advertise an unroutable `100.64.x.x` address. Reservations do not help there,
because there is no router of yours to reserve on. The answer is an overlay VPN
(Tailscale, WireGuard) or a public broker with STUN/TURN for WebRTC, and that is
a separate decision, not covered by this guide.
