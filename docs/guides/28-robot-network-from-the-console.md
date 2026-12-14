# 28 — Robot network from the console

Fleet › Edge device shows which network each robot computer is using, and how strong each link is. This guide
covers what it shows (§1). Saved WiFi (§2) and the setup hotspot (§3) come in later phases.
Spec: `docs/superpowers/specs/2026-12-14-robot-network-status-wifi-and-hotspot-design.md` (root repo).

Phase 1 is read-only. The console changes nothing on the device.

## 1. Network status

### 1.1 What the console shows

Open Fleet, pick a robot, and open the Edge device tab. The **Network** section lists the links the device has.

| Row | What it shows |
|---|---|
| **WiFi** | The network name, signal in %, and the band (2.4 or 5 GHz). "Not connected" if the radio is up with no network. No row if the device has no WiFi radio. |
| **LTE** | The operator, RSRP and SNR in dBm / dB, and whether the dongle is connected. No row if the device has no LTE reader. |
| **Wired** | Only while the wired link is the one in use. |

Each row ends in a state:

| State | Meaning |
|---|---|
| **In use** | The link the device's broker connection leaves by. Green. Amber if it is LTE (metered, slower) or the signal is weak. |
| **Standby** | The link is up but not carrying the broker connection. |
| (nothing) | The device could not tell which link is in use right now. No row claims "In use" or "Standby". |

A signal the device could not read shows a dot, not "0 bars". A dot means "not read", never "no signal".

The header of the section reads like `4 s ago · tunnel up`:

- **"4 s ago"** is how old the report is.
- **"tunnel up"** means the console connection goes through the WireGuard tunnel (cloud mode, or dev mode
  over the tunnel; guide 27). **"direct"** means it does not, as in dev mode on the local network. Nothing is
  shown when the device cannot tell. "Direct" is the normal local state, not a fault.
- **"Last known"** (amber) means the report is older than 30 s. The numbers are the last ones the device sent,
  not live ones.
- **"This device does not report its network"** means the bridge is older than schema 0.0.51, or has not sent
  a report yet.

### 1.2 Where each value comes from

The bridge (`robot_bridge/network_status.py`) reads these on the device, without root, and puts the result in
its retained registration message. Nothing is rescanned and nothing is changed.

| Value | Source |
|---|---|
| Interface carrying the broker connection | The local address of the bridge's broker socket, matched to an interface with `ip -o addr` |
| Interface kinds | `nmcli -t -f DEVICE,TYPE dev` (`wifi` = WiFi, `ethernet` = wired, `tun` / `wireguard` = tunnel) |
| WiFi name, signal, band | `nmcli -t -f IN-USE,SSID,SIGNAL,FREQ dev wifi list --rescan no`, the row marked `*` |
| LTE interface | The `usb*` / `wwan*` device in `ip route show default` |
| LTE operator, bars, RSRP, SNR, connected | The ZTE dongle's `goform` API (below) |
| Underlying link of the tunnel | `ip route get <endpoint or 1.1.1.1>` |
| Hotspot (AP) mode | `iw dev`, an interface with `type AP` |

The WiFi and in-use link are read every refresh (10 s). LTE is read at most every 30 s, and the last reading is
kept in between. A probe that fails keeps the last good reading; it never reports "no radio" or "disconnected"
by mistake.

### 1.3 Settings (`robot_bridge/.env`)

| Key | Default | What it does |
|---|---|---|
| `LTE_STATUS_SOURCE` | `auto` | `auto` uses the ZTE reader when the LTE default route's gateway is the dongle's address (`LTE_STATUS_URL`), else no LTE row. Other values: `zte`, `modemmanager`, `none`. |
| `LTE_STATUS_URL` | `http://192.168.0.1` | The ZTE dongle's address. |
| `LTE_INTERFACE` | (empty) | Pin the LTE interface by name. Empty means find it from the default route. |

Restart the bridge after editing them (when the robot is idle): `sudo systemctl restart roverhub-bridge`.

### 1.4 Check it on the device (read-only)

These are the commands the bridge runs. None needs `sudo`. Run them on the robot computer
(`ssh rover@10.0.12.116`).

```bash
ip -o addr                                              # which address belongs to which interface
nmcli -t -f DEVICE,TYPE dev                             # interface kinds
nmcli -t -f IN-USE,SSID,SIGNAL,FREQ dev wifi list --rescan no   # the '*' row is the connected network
ip route show default                                   # which interface (usb*/wwan*) is LTE
ip route get 1.1.1.1                                    # the link under the tunnel (dev ...)
iw dev                                                  # "type AP" means hotspot mode
curl -s -m 2 -H 'Referer: http://192.168.0.1/index.html' \
  'http://192.168.0.1/goform/goform_get_cmd_process?isTest=false&multi_data=1&cmd=network_type,signalbar,lte_rsrp,lte_rssi,lte_snr,network_provider,ppp_status'
```

The ZTE dongle answers JSON only with the `Referer` header. Without it you get its login page, which the bridge
treats as "not read". Use your `LTE_STATUS_URL` in place of `192.168.0.1` if you changed it.

If nothing shows in the console, check what the bridge sent:

```bash
mosquitto_sub -h <broker> -p 1884 -t 'roverhub/admin/+/register' -C 1 | python3 -m json.tool | grep -A30 '"network"'
```

(Port 1884 is the local dev broker. Cloud mode needs the server's broker (`10.66.0.1:1883` through the tunnel) and the robot's or an admin's credentials.)

### 1.5 Known limits

- **The tunnel's underlying link is an estimate.** The tunnel's config (`/etc/wireguard/wg0.conf`) is root-only,
  so the bridge cannot read its endpoint. It uses `ip route get 1.1.1.1` and reports that link as the one under
  the tunnel. That is right on rover-jetson. A site that routes the tunnel differently would show the wrong link.
- **"Last known" compares clocks.** The report carries the device's time and the console compares it with the
  browser's. A device with no clock battery and a wrong clock can read "Last known" all the time.
- **The hotspot (AP) reading is unproven.** It relies on `iw dev` printing `type AP`. AP mode has never run on
  the Jetson's rtl8822ce WiFi driver, so no hotspot row is shown in Phase 1.
- **`GET /robots` does not carry `network` yet.** The console reads it from the retained MQTT registration. A
  console that only has the REST list shows "This device does not report its network".
- The ZTE reader is the only LTE reader proven on hardware. `modemmanager` is built but untried.

### 1.6 Hardware check (still owed)

Phase 1 is on branch `feat/robot-network` (schema 0.0.51). It is not merged and not on a device.

1. From the root checkout, with the branch checked out in all four repos, deploy to rover-jetson:
   `roverhub-edge/scripts/update_edge.sh` (guide 07 §2.4). **The robot must be idle** for the bridge restart.
2. Open Fleet › rover-jetson › Edge device. Within about 20 s the Network section shows WiFi (`wifi_PICT`)
   as **In use** and LTE (KT) as **Standby**, with signal values close to what §1.4 prints.
3. Turn `wifi_PICT` off on the access point side, or carry the robot out of range. Within about 30 s,
   LTE becomes **In use** (amber) and WiFi shows "Not connected" or "Last known" while the robot is away.
   (In cloud mode the robot stays on the console over the tunnel. In dev mode on the local network it may drop
   off until the tunnel carries it; guide 27.)
4. Restore WiFi and confirm it returns to **In use**.
5. Note what you saw (screenshot of each state) in `docs/research-notes/_inbox/`.

## 2. Saved WiFi

Coming in a later phase.

## 3. Setup hotspot

Coming in a later phase.
