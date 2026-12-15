# 28 — Robot network from the console

Fleet › Edge device shows which network each robot computer is using, and how strong each link is. This guide
covers what it shows (§1), saved WiFi from the console (§2), and the site test of both (§4). The setup hotspot (§3)
comes in a later phase.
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
- **`GET /robots` carries `network` from schema 0.0.52** (the backend keeps the last report). Before that the
  console read it from the retained MQTT registration only.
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

Engineers can save a WiFi network on the robot computer from the console, remove one, and switch to one now.
The robot joins a saved network by itself whenever it is in range and has no WiFi. Saving never moves a robot
that is already connected. Schema **0.0.52**: the robot, the backend the console uses and the console must all
run it.

The password is locked in the browser to this robot's own key before it is sent. The backend, the broker, the
bridge, the logs and the audit only ever see the locked copy. Only a small root program on the robot,
`roverhub-net`, opens it, and it writes the password into the NetworkManager profile and nowhere else.

### 2.1 What the console shows

Fleet › the robot › **Edge device** › **Network** › **Saved WiFi: N networks ›** opens the list.

| In the list | Meaning |
|---|---|
| **Connected now** (green) | The network in use. It has no Remove button. |
| **In range** · signal % | Seen in the robot's last WiFi scan. **Switch now…** is offered. |
| **Not in range** | Saved, but not seen in the last report. **Switch now…** is still offered (the robot looks first); for the robot's own WiFi, Remove only. |
| "added 2 h ago by eve" | Saved from the console, and by whom. |
| "saved on the robot by hand" | A profile made on the device (like `wifi_PICT`). It can be removed and switched to, but not replaced from the console. |
| "the robot's own WiFi (no internet), tried last" | A profile with a negative priority: `rover_WIFI`, the Dobot's own access point. |
| **Last change** | The last switch: from → to · outcome · when, and **Why:** when it went back. |

- **Add a network.** Type the name and password. Tick *Hidden network* if it does not show its name. The
  console always saves it as WPA2-PSK (WPA2 Personal, which a WPA2/WPA3 mixed network also accepts). **Save**
  sends it. The robot answers "… saved" within a few seconds. Nothing is joined yet. The password must be 8–63
  printable ASCII characters, or 64 hex digits; the console refuses anything else before sending it.
- **Open and WPA3-only networks** are added by hand on the robot, from a root shell (`sudo -i`; a password
  given to `sudo nmcli …` lands in the journal with sudo's command line, and `read -rs` keeps it out of the shell
  history): `read -rs P; nmcli connection add type wifi ifname wlP1p1s0 con-name <name> ssid '<ssid>' 802-11-wireless.powersave 2 wifi-sec.key-mgmt sae wifi-sec.psk "$P"; unset P`
  (for an open network, leave out `read` and both `wifi-sec` settings). It then shows as "saved on the robot by
  hand".
- **Switch now…** asks for a confirm and is only allowed while the robot is idle (§2.5). The robot then drops off
  the console for 10–30 s. The list shows **Switching…** until the robot reports the outcome:
  - **switched**: it reached a console over the new network;
  - **switched back**: it went back to the previous network, and **Why:** says why (§2.5);
  - **refused**, "the robot became busy": a mission started or someone took control in the 5 s before the
    switch ran. Nothing changed.

  The report's "in range" can be a few minutes old, so the console offers **Switch now…** on **Not in range**
  rows too (not on the robot's own WiFi). Their confirm adds "The robot will look for it first (about 12 s)":
  the bridge runs one fresh scan before deciding, and refuses `REJECTED_WIFI_NOT_IN_RANGE` only if the network
  is still not seen (§2.4). If the robot never reports back, the console stops showing **Switching…** 3 minutes
  after the robot accepted the switch and says "no answer from the robot — check the robot's network".
- **Remove** asks for a confirm. The robot stops joining that network. The network in use cannot be removed.

What disables the buttons, with the reason shown under them:

| Shown | Cause | Fix |
|---|---|---|
| "Not set up for changing networks from the console…" | `NetworkReport.console_wifi` is false: no sudo rule, or the bridge started before it was installed (it checks the sudo rule only at start) | §2.2, then restart the bridge |
| "The failover watchdog is not installed…" | `roverhub-net-failover` is not active | guide 21 §6 |
| "The robot has no WiFi key…" | no `/etc/roverhub/wifi-key.pub` | §2.2 (the bridge reads the key again every 10 s; no restart needed for it) |
| "Open the console over HTTPS or on this computer to add a network." | The page has no WebCrypto: a console opened over plain HTTP from another computer | open it on `http://localhost:…` on the computer running it, or over HTTPS |
| "A WiFi change is under way…" | a switch is pending | wait for its outcome (usually within 2 min; the switch unit is stopped after at most 200 s) |
| "Engineers only…" | your role has no `configure` | an engineer or owner does it |

### 2.2 Install (once per robot; robot idle)

Three steps, in this order. Phase 1 (§1) must be deployed first: the bridge on this branch (§4 step 1).

**1. The LTE failover watchdog** (guide 21 §6), if `systemctl is-active roverhub-net-failover` does not say
`active`. From Git Bash on the dev computer, in the edge repo (it copies files and asks for the robot's sudo
password over `ssh -t`):

```bash
EDGE_HOST=10.66.0.2 scripts/install_net_failover.sh --check   # read-only: what it sees
EDGE_HOST=10.66.0.2 scripts/install_net_failover.sh           # installs; asks the sudo password
```

Use `10.66.0.2` through the tunnel, or `10.0.12.116` in the office. `install_robot_network.sh` refuses to run
until the watchdog is active: a saved WiFi that joins but reaches nothing must move traffic to LTE.

**2. `install_robot_network.sh`, on the robot.** It runs on the device because the robot's WiFi key is made there
and its private half never leaves it.

```bash
ssh -t rover@10.66.0.2
cd ~/roverhub/roverhub-edge
scripts/install_robot_network.sh --dry-run    # prints every root step; changes nothing
sudo scripts/install_robot_network.sh         # asks the sudo password once
```

The Jetson's sudo needs a password, and the script never prompts for it. Run it **without** `sudo` and it changes
nothing. It prints `Nothing is changed -- sudo needs a password…` and then a block that starts with
`sudo bash <<'ROVERHUB_ROBOT_NETWORK'` and ends with a line that is only `ROVERHUB_ROBOT_NETWORK`. Copy from the
`sudo bash` line through that end line, paste it into the same terminal, and give the password. This is the same
as running it with `sudo`.

What it does, as root (the script's header has the detail):

1. makes `/etc/roverhub` and `/usr/local/lib/roverhub` root-owned 0755;
2. installs `net_failover/reach.py` as `/usr/local/lib/roverhub/reach.py` ("WiFi reaches a console");
3. refreshes the watchdog, `/usr/local/sbin/roverhub-net-failover`, from the checkout;
4. copies `scripts/roverhub-net` to `/usr/local/sbin/roverhub-net`, root 0755: a copy, never a link;
5. writes `/etc/roverhub/robot-id` with `ROBOT_ID` from `robot_bridge/.env`. **Check the id it prints
   ("for robot id: …") is the robot's id in the console.** Passwords are locked to that id, and a mismatch
   refuses every Save;
6. makes the robot's WiFi key when there is none: `/etc/roverhub/wifi-key.pem` (root 0600) and
   `wifi-key.pub` (0644). A re-run keeps it. `--new-key` replaces it;
7. installs `/etc/sudoers.d/roverhub-net`, checked with `visudo -cf` first, mode 0440:
   ```
   Defaults!/usr/local/sbin/roverhub-net env_reset
   rover ALL=(root) NOPASSWD: /usr/local/sbin/roverhub-net request
   ```
   (The user is the owner of `robot_bridge/.env`.)
8. sets `WIFI_CHECK=reach` in `/etc/roverhub-net-failover.conf`, keeping a `.bak-<time>` copy when it changes
   it, and restarts the watchdog. From now on the watchdog judges WiFi by a TCP connect to a console, not by ping.

It stops with a message, having changed nothing past that point, if:
- the watchdog is not active;
- the system `python3` has no `cryptography` (`sudo apt-get install python3-cryptography`, which needs internet);
- `ROBOT_ID` in `.env` is not a valid id;
- the sudoers file fails `visudo`.

**3. Restart the bridge, robot idle.** It checks the sudo rule (`console_wifi`) only when it starts. The key
is read again on every 10 s network refresh, so a key made or remade later (`--new-key`) needs no restart:

```bash
sudo systemctl restart roverhub-bridge
```

Within about 20 s the Saved WiFi view lists the robot's networks with Add enabled.

**After an update.** The helper, `reach.py` and the watchdog are root-owned copies, so `update_edge.sh` does not
change them. Run `install_robot_network.sh` again after any update that touches `scripts/roverhub-net`,
`net_failover/reach.py` or `net_failover/net_failover.py`. It is safe to repeat and keeps the key.

### 2.3 Check each piece (read-only)

On the robot (`ssh rover@10.66.0.2`). The `sudo` ones read only, but need the password.

| Check | Expect |
|---|---|
| `sudo -n -l /usr/local/sbin/roverhub-net request` | prints `/usr/local/sbin/roverhub-net request`, exit 0. The bridge runs exactly this at start. `sudo: a password is required` means no rule. |
| `ls -ld /etc/roverhub /usr/local/lib/roverhub; ls -l /etc/roverhub /usr/local/sbin/roverhub-net /usr/local/lib/roverhub/reach.py /etc/sudoers.d/roverhub-net` | directories `drwxr-xr-x root root`; `wifi-key.pem` `-rw------- root root`; `wifi-key.pub`, `robot-id`, `reach.py` `-rw-r--r-- root root`; `roverhub-net` `-rwxr-xr-x root root` with no `->`; the sudoers file `-r--r----- root root`. After the first save, `wifi-saved.json` and `wifi-last-change` are `-rw-r--r-- root root`. |
| `cat /etc/roverhub/robot-id` | the robot's id as the console shows it |
| `systemctl is-active roverhub-net-failover; grep WIFI_CHECK /etc/roverhub-net-failover.conf` | `active`, and one line `WIFI_CHECK=reach` |
| `sudo roverhub-net-failover --check` | `WiFi reach : …` reached, and `WiFi decides : good (WIFI_CHECK=reach)`. It needs root to bind the connect to the WiFi |
| `cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt` | `0` (WiFi power saving off; CLAUDE.md, guide 06 §4) |
| `cat /etc/roverhub/wifi-last-change` | the last switch as JSON: `from_ssid`, `to_ssid`, `at`, `outcome`, `reason`, `by`. No password |
| `sudo ls -l /etc/NetworkManager/system-connections/` | one `roverhub-wifi-<n>.nmconnection` per network saved from the console, `-rw------- root root` |
| `journalctl -t roverhub-net --since today` | one JSON line per switch, the switch unit's own output: `{"ok": true, "message": "switched to …"}` or `"reverted: <reason>"` |
| `journalctl -u roverhub-wifi-switch --since today` | the switch unit starting and ending |
| `journalctl -t sudo --since today \| grep roverhub-net` | `COMMAND=/usr/local/sbin/roverhub-net request`, with no SSID and no password: the request goes on stdin |
| `journalctl -u roverhub-bridge --since today \| grep -i wifi` | `WiFi network '…' saved from the console by …`, `… forgotten …`, `WiFi switch to '…' requested …` |

`roverhub-net` writes nothing to the journal itself except the switch unit's output. A password is never in an
argument, a log line, an ack, the sidecar `wifi-saved.json`, `wifi-last-change` or the audit. It exists only in
the profile under `/etc/NetworkManager/system-connections/`, root 0600.

### 2.4 How a switch works

1. The bridge checks the robot is idle and the network is saved and in range, then asks `roverhub-net`. When
   the last report says the network is **not** in range, the bridge first asks `roverhub-net` for one fresh
   scan (at most 12 s) and refuses only if the network is still not seen; it then checks the robot is idle
   again. If the scan cannot run, the report's "not in range" stands.
2. `roverhub-net` records `requested` and starts the transient unit `roverhub-wifi-switch` 5 s later, so the
   ack gets out before the link drops. The console shows **Switching…**.
3. The unit first reads the bridge's systemd status again. If it says `busy=` anything but `no` (a mission
   run, or someone holding control, started in those 5 s), it records `refused`, "the robot became busy", and
   touches nothing. A status with no `busy=` (the bridge not running, or older) does not stop it.
4. The unit runs `nmcli connection up` on the new profile (at most 30 s). It then waits up to 60 s for the
   new WiFi to reach a console (a TCP connect through the WiFi, the same check as the watchdog) **while** the
   bridge's systemd status says `broker=connected`. It stops waiting early when another check would not leave
   time to go back before the unit's limit (`RuntimeMaxSec=200`).
5. Success records `switched`. Anything else brings the previous profile back up and records `reverted` with
   the reason. The robot reports it on whichever console it reaches.

### 2.5 Refusals, and what they mean

**From the backend** (the console shows the text):

| Answer | Meaning |
|---|---|
| 409 `update the edge device: it runs schema X, changing its WiFi needs 0.0.52` | the robot's bridge is older: deploy (§4 step 1) |
| 409 `the robot has no WiFi key — set it up (guide 28 §2)` | §2.2 not done, or done less than ~10 s ago (the bridge reads the key every 10 s). This also applies to an **open** network |
| 409 `the robot's WiFi key changed — reload` | the key was remade (`--new-key`, or a reinstall): reload the console and add the network again |
| 422 `SAVE_WIFI params are not a WiFi network (password)` | something tried to send a password field in the clear. The console never does |
| 403 | your role has no `configure` (engineers and owners have it) |

**From the bridge**, before `roverhub-net` is asked:

| Code | Meaning |
|---|---|
| `REJECTED_WIFI_UNAVAILABLE` "not set up for changing networks from the console — guide 28 §2" | no sudo rule, or the bridge started before it was installed |
| `REJECTED_WIFI_UNAVAILABLE` "this robot has no WiFi key…" / "shared/ is older than 0.0.52" | §2.2 step 2 / the device's `shared/` was not updated |
| `REJECTED_WIFI_UNAVAILABLE` "the network helper did not answer within 20 s" / "could not be run" / "failed" | `roverhub-net` timed out, is missing, or crashed. The console's own wording for this code says "isn't set up", so read the bridge's text in Logs |
| `REJECTED_WIFI_KEY_CHANGED` | the console locked the password to an older key: reload the console and add it again |
| `REJECTED_WIFI_IN_USE` (Remove) | the network in use can't be removed: switch first |
| `REJECTED_ESTOP` (Save, Remove) | the E-Stop is latched. Every setting is refused then: Release E-Stop first |
| `REJECTED_ESTOP`, `REJECTED_RUN_ACTIVE`, `REJECTED_NAV_GOAL_ACTIVE`, `REJECTED_CONTROL_HELD`, `REJECTED_SURVEY_ACTIVE`, `REJECTED_MAP_SYNCING`, `REJECTED_SITE_MOVING` (Switch) | the robot is not idle; the text says what to stop "before switching the robot's WiFi" |
| `REJECTED_WIFI_CHANGE_PENDING` | a WiFi switch or a connection-mode switch is under way (pending for up to 120 s). A connection-mode switch is refused the same way while a WiFi switch is pending |
| `REJECTED_WIFI_NOT_IN_RANGE` | not seen in a fresh scan the robot ran when asked (§2.4 step 1), or the robot has not reported its networks yet: try again in a few seconds |
| `REJECTED_WIFI_NOT_SAVED` | the name is not saved on the robot |
| `REJECTED_INVALID_PARAMS` "already on …" | it is the network in use |

**From `roverhub-net`** (the bridge passes the code and text through):

| Code | Meaning |
|---|---|
| `REJECTED_WIFI_SEALED_FOR_ANOTHER_KEY` | the locked password does not open with this robot's key, robot id and network name. Usually a re-made key, or a `robot-id` that differs from the console's id |
| `REJECTED_INVALID_PARAMS` "a WiFi password is 8..63 printable ASCII characters, or 64 hex digits" | the password has a non-ASCII character (e.g. Korean), or is too short or long. The console refuses these before sending, so this comes only from an older console |
| `REJECTED_INVALID_PARAMS` "robot_id does not match this robot" | `/etc/roverhub/robot-id` differs from the bridge's `ROBOT_ID`: fix `.env`, re-run §2.2 step 2 |
| `REJECTED_WIFI_SAVED_BY_HAND` | a profile made on the device has this name: remove it (console or `nmcli`), then add it here |
| `REJECTED_WIFI_NOT_SAVED` | no profile has this name |
| `REJECTED_WIFI_IN_USE` | it is active now |
| `REJECTED_WIFI_CHANGE_PENDING` | a switch is under way, or a save of the network a pending switch is aimed at |
| `REJECTED_WIFI_UNAVAILABLE` | "NetworkManager did not answer", "NetworkManager did not accept the new profile" (nothing is left behind), "could not schedule the switch (systemd-run failed); nothing changed", "this robot has no WiFi key", "could not read this robot's id", "the network helper failed" (an internal error; details are withheld on purpose) |

**A switch that went back** (**Last change** › **Why:**, and `/etc/roverhub/wifi-last-change`):

| Reason | Meaning |
|---|---|
| `wrong password` | NetworkManager said no secrets, or secrets were required (also 802.1X networks, which are not supported) |
| `no DHCP` | joined, but got no address |
| `no internet` | joined, but no console was reachable through it within 60 s |
| `the bridge did not reconnect` | a console was reachable, but the bridge never showed `broker=connected` at the same moment |
| `could not join` | any other `nmcli connection up` failure (not in range any more, for example) |
| `…; the previous network did not come back` | the way back failed as well. The watchdog keeps the robot on LTE. Check on the device (`nmcli -t -f NAME,DEVICE connection show --active`) |
| outcome `refused`, "the network is no longer saved" | it was removed between the request and the switch |
| outcome `refused`, "the robot became busy" | a mission run started or someone took control in the 5 s between the request and the switch. Nothing changed: end it or release control, then switch again |

### 2.6 The way back

```bash
cd ~/roverhub/roverhub-edge
sudo scripts/install_robot_network.sh --remove     # or without sudo, and paste the printed block
sudo systemctl restart roverhub-bridge             # robot idle
```

It removes `/etc/sudoers.d/roverhub-net` and `/usr/local/sbin/roverhub-net` only. Saved networks stay and keep
auto-joining. So do the WiFi key, `robot-id`, `reach.py` and `WIFI_CHECK=reach` (the watchdog uses them). The
console then says "not set up for changing networks from the console". To forget a network after that:
`sudo nmcli connection delete <name>`. To go back to the ping check: edit `WIFI_CHECK` in
`/etc/roverhub-net-failover.conf` (a `.bak-<time>` copy is next to it), then
`sudo systemctl restart roverhub-net-failover`.

### 2.7 Known limits

- **The root checks read files the bridge's user can write.** The reach check, run as root by the watchdog and
  the switch, takes its target from `robot_bridge/.env` and `mode-*.env`, which are rover's. Rover can choose
  which host counts as "a console", but cannot make root run anything.
- **Save and Remove are refused while the E-Stop is latched**, like every setting. Release E-Stop first.
- **An open network is refused on a robot with no WiFi key**, although nothing is locked. A robot without a key
  has not run §2.2, so the helper and sudo rule are missing anyway.
- **Only WPA2-PSK from the console.** Open and WPA3-only networks are added by hand on the device (§2.1). The
  console refuses a password that is not 8–63 printable ASCII characters or 64 hex digits (a Korean
  character, for example), the same rule the robot applies.
- **Failover is slower in reach mode.** About 6 s on a WiFi that drops everything (the TCP check is bounded at
  2 s, and fails over after 3 misses), against ~3 s with ping. A success is trusted for 10 s, so a WiFi that dies
  just after a good check can take up to ~16 s. That is past the bridge's 10 s cloud-loss grace, which ends a
  running mission.
- **A robot on LTE that walks into range of a saved WiFi joins it**, mid-mission too. WireGuard roams in under a
  second; in dev mode with a broker reached directly the watchdog covers it. Accepted (spec §8.4).
- **`CMD_TIMEOUT_S` on the device must be 20 s or more** (default 30): the bridge waits up to 20 s for
  `roverhub-net`. A Switch to a network the report shows out of range asks twice (a scan of at most 12 s, then
  the switch), so keep the default 30 s there. Check with `grep CMD_TIMEOUT_S ~/roverhub/roverhub-edge/robot_bridge/.env`.
- **A broker or server given as a DNS name** is resolved without a timeout and not through the WiFi. The connect
  itself is bound to the WiFi.
- **"Pending" uses the device's wall clock** (no clock battery). A clock that jumps can shorten or lengthen the
  120 s pending window. The switch's own 60 s wait is on a monotonic clock.
- **A hand-made profile whose name is not valid UTF-8** may not be recognised as the same network.

## 3. Setup hotspot

Coming in a later phase. It waits on the AP-mode spike (§4 step 6).

## 4. Testing at the site

One pass, in order, on rover-jetson. **Robot idle, someone at the robot** for steps 1, 2, 3, 4 and 6: they
restart the bridge or drop the robot's WiFi, and only the person at the robot can stop it if something moves.
**Before any step that drops the WiFi** (2, 3, 4, 6), check LTE answers on its own, so the robot has somewhere to
go: `ip -4 route show default` names the LTE interface (`usb2` for the ZTE stick, metric 700), then
`ping -I <lte iface> -c 3 1.1.1.1` must answer. If it doesn't, stop: guide 21 §3.
Use SSH through the tunnel (`ssh rover@10.66.0.2`, your computer's WireGuard on) throughout. In the office,
`10.0.12.116` also works, but not for steps 2, 3, 4 and 6: they drop the robot's WiFi, and that address with it.

The branch is `feat/robot-network` in all four code repos: edge, shared, backend and frontend. It is not
merged. **It must already be on GitHub (`origin`) before you leave the office PC**: the robot and the laptop
both fetch it from there. Pushing it is the operator's call. Nothing in this list pushes it for you, and from
the site the office PC may not be reachable.

1. **Deploy the branch** (robot idle, someone at the robot).
   1. **Check the branch is on origin.** On the laptop, from the root repo:
      ```bash
      for r in shared roverhub-edge roverhub-backend roverhub-frontend; do
        echo "$r: $(git -C $r ls-remote origin feat/robot-network)"
      done
      ```
      Each line must show a commit hash. An empty line means that repo's branch was never pushed. It can only
      be pushed from the office PC, where the branch lives in `.worktrees/net/<repo>`:
      `git -C .worktrees/net/<repo> push -u origin feat/robot-network`. Without all four, stop here.
   2. **Put the robot on it.** `update_edge.sh` pulls whatever branch the device is on, so check it out there
      once (nothing restarts):
      ```bash
      ssh rover@10.66.0.2 'cd ~/roverhub/roverhub-edge && git fetch -q origin && git checkout feat/robot-network \
        && cd ~/roverhub/shared && git fetch -q origin && git checkout feat/robot-network'
      ```
   3. **Deploy**, from the laptop (the Mac):
      ```bash
      for r in roverhub-edge shared; do git -C $r fetch origin && git -C $r checkout feat/robot-network; done
      EDGE_HOST=10.66.0.2 roverhub-edge/scripts/update_edge.sh
      ```
      It runs the full edge suite first. **The full suite has not been run on this branch's final commit yet**,
      so let it run. On the office PC it took 44–47 min (2660 s and 2838 s on this branch); the script's own
      "about 11 min" is a faster machine's figure, so expect somewhere between. `SKIP_TESTS=1` skips it, and the
      device's own import check too: use it only if you accept deploying untested code.

      From the office PC instead, run it from the worktree. The worktree has no venv of its own, so point the
      script at the main checkout's venv, and `PYTHONPATH` at the worktrees so the tests import the branch's
      `shared/` (0.0.52):
      ```bash
      git -C .worktrees/net/roverhub-edge submodule update --init     # once: two tests read the vendored SDK
      LOCAL_PYTHON="$PWD/roverhub-edge/robot_bridge/.venv/Scripts/python.exe" \
      PYTHONPATH="$(cygpath -w "$PWD/.worktrees/net")" \
      EDGE_HOST=10.66.0.2 .worktrees/net/roverhub-edge/scripts/update_edge.sh
      ```
      (From edge `feat/robot-network` on, a worktree is checked as a git repo. An older copy of the script
      printed `SKIP … not a git repo` for it there, and skipped the "is it pushed" check.)
   4. **Restart the bridge:** `ssh -t rover@10.66.0.2 'sudo systemctl restart roverhub-bridge'`.
   5. **The console stack on the laptop, on the same branch.** Schema 0.0.52 means the backend the console
      talks to must run this branch: the dev stack on your laptop. On the laptop, from the root repo:
      ```bash
      for r in shared roverhub-backend roverhub-frontend; do git -C $r fetch origin && git -C $r checkout feat/robot-network; done
      docker compose up -d mosquitto                                              # the dev broker: 1884 and 9001
      docker compose ps mosquitto                                                 # PORTS must show ->1884 and ->9001
      (cd roverhub-backend && PYTHONPATH=.. .venv/bin/python main.py)             # Windows: .venv\Scripts\python.exe
      VITE_USE_REAL_BACKEND=true npm --prefix roverhub-frontend run dev           # another terminal
      ```
      Check `docker compose ps` lists `0.0.0.0:1884->1883/tcp` and `0.0.0.0:9001->9001/tcp`. A bare `1883/tcp`
      with no `->` means another program held a port when the container started, and Docker then published
      none: the console cannot reach the broker on 9001. See `docs/dev-setup.md`, "Two brokers, one port", in
      the root repo.
      Turn the laptop's WireGuard tunnel on. No new packages on either side. Open the console on the laptop
      itself, at `http://localhost:<port>`. Locking a password needs WebCrypto, which a plain-HTTP page from
      another device does not have.
   6. **Move the robot to dev mode, onto the laptop.** It was moved to cloud on 2026-12-14, and the server's
      backend is on master, which has no saved WiFi. First make sure **the office PC's dev stack is stopped**
      (or its tunnel is off). Dev mode tries local addresses first, then the tunnel ones in the order of guide 27
      §4.2 step 6, and the office PC (`10.66.0.11`) comes before the Mac (`10.66.0.10`). Then:
      ```bash
      ssh -t rover@10.66.0.2 'sudo roverhub-mode dev; sudo roverhub-mode status'
      ```
      *Success:* the status shows `broker=connected` and `roverhub-cloud` pointing at the laptop: `10.66.0.10`
      over the tunnel, or the laptop's own LAN address on the site network. The robot appears in the laptop's
      console. *If it points at another computer:* stop that computer's dev stack, then run
      `sudo roverhub-mode dev` again. *If it reverts:* the reason is printed (guide 27 §5). Usually the laptop's
      broker is not up, or its firewall blocks 1884.

   *Success:* `update_edge.sh` ends with no FAIL, and the robot is live in the laptop's console.
   *If not:* a FAIL names the step. A bridge that will not start: `journalctl -u roverhub-bridge -n 50`. To go
   back: `git checkout master` in both device repos, then `update_edge.sh` from master and restart the bridge.

2. **Phase 1: network status** (§1.6). Robot idle, someone at the robot; LTE checked first (above).
   1. Fleet › rover-jetson › Edge device › **Network**: WiFi `wifi_PICT` **In use**, LTE **Standby**, header
      `tunnel up`.
   2. Robot idle, over the tunnel: `ssh -t rover@10.66.0.2 'sudo nmcli device disconnect wlP1p1s0'`. Within
      ~30 s LTE is **In use** (amber), WiFi "Not connected".
   3. `ssh -t rover@10.66.0.2 'sudo nmcli device connect wlP1p1s0'`; WiFi is back **In use**.

   *Success:* the three states, each screenshotted. *If not:* "This device does not report its network" means
   the bridge was not restarted or runs older code. Check `git -C ~/roverhub/roverhub-edge log -1` on the device.
   Values that differ from what §1.4's commands print are a bug: note both.

3. **Install Phase 2, then the watchdog gate** (robot idle, someone at the robot). The gate in guide 21 §7 must
   pass with `WIFI_CHECK=reach` before anything is saved or switched. Reach mode needs `reach.py` installed as
   root, which `install_robot_network.sh` does, so the install comes first and the gate right after it.
   1. Watchdog: `ssh rover@10.66.0.2 systemctl is-active roverhub-net-failover`. If not `active`, install it
      (§2.2 step 1).
   2. `CMD_TIMEOUT_S`: `ssh rover@10.66.0.2 grep CMD_TIMEOUT_S ~/roverhub/roverhub-edge/robot_bridge/.env`.
      No line means the default, 30 s, which is fine. A value below 30 should be raised to 30 (the bridge waits
      up to 20 s for `roverhub-net`, and a Switch may first ask it for a scan of up to 12 s). It takes effect at
      the restart in the next step.
   3. `install_robot_network.sh`, by the pasted block, since the Jetson's sudo needs a password (§2.2 step 2):
      ```bash
      ssh -t rover@10.66.0.2
      cd ~/roverhub/roverhub-edge
      scripts/install_robot_network.sh      # no sudo: changes nothing, prints the block, exits 2
      ```
      Copy from the line `sudo bash <<'ROVERHUB_ROBOT_NETWORK'` through the line that is only
      `ROVERHUB_ROBOT_NETWORK`, paste it into the same terminal, and give the password. Note the robot id it
      prints. Then restart the bridge (§2.2 step 3).
   4. Every row of §2.3.
   5. The gate, guide 21 §7 step 1 with the tunnel address: keep `ping 10.66.0.2` running on the laptop, then
      `ssh -t rover@10.66.0.2 'sudo nmcli device disconnect wlP1p1s0'`. Within ~6 s
      `journalctl -u roverhub-net-failover -n 20` says it switched to LTE, and the console still shows the robot
      live. `sudo nmcli device connect wlP1p1s0`: ~10 s later it is back on WiFi.

   *Success:* the §2.3 checks as expected, and the gate holds: no time off the console beyond a few seconds of
   ping loss. Save the ping output and the journal. *If not:* stop here, do not save or switch anything.
   `--remove` (§2.6) if needed, and `sudo systemctl disable --now roverhub-net-failover` takes the watchdog out
   (guide 21 §6).

4. **Saved WiFi from the console.** Robot idle, someone at the robot, nobody holding control, no E-Stop; LTE
   checked first (above). One phone is enough.
   1. **Save** your phone's hotspot (turn it on near the robot, **with mobile data on**) under Add a network.
      Use an ASCII password with a space in it if the phone allows one: the switch in 4.2 then proves the
      keyfile's `\s` escaping all the way to a join.
      *Success:* "… saved"; the list shows it **In range**, "added … by you". *If not:* §2.5.
   2. **Switch now…** to it. *Success:* the robot drops off for 10–30 s and comes back with **Last change**
      `wifi_PICT → <phone> · switched`. The phone shows the robot as a connected device. A hotspot with no mobile
      data has no internet, so the robot reaches no console through it and reverts with `no internet`. That is
      the design working, not a fault: turn mobile data on and switch again.
   3. **Switch now…** back to `wifi_PICT`. *Success:* `switched`, and Network shows `wifi_PICT` **In use**.
   4. **A wrong password, the way it happens in life:** change the hotspot's password on the phone (keep its
      name), leave the console's saved copy as it is, and **Switch now…** to the phone. *Success:* within about
      1–2 min the robot is back on `wifi_PICT`, with **Why:** `wrong password` or `could not join`. Which one
      depends on how NetworkManager reports a rejected key (a refusal, or the 30 s timeout). Write down which
      one you got. Then set the phone's password back.
   5. **No password anywhere.** In an `ssh -t rover@10.66.0.2` session (`read -s` keeps the password off the
      screen and out of the shell history):
      ```bash
      read -rs P1                     # type the hotspot password saved in 4.1, then Enter
      sudo journalctl --since today | grep -c -F -e "$P1"
      cat /etc/roverhub/wifi-saved.json /etc/roverhub/wifi-last-change | grep -c -F -e "$P1"
      unset P1
      ```
      *Success:* `0` and `0`. The whole journal since this morning is searched (the bridge, `sudo`,
      `roverhub-net` and the switch unit included). Note: two filters like `-t` and `-u` in one `journalctl` must
      both match, so a filtered search can read 0 by accident; search it unfiltered, as here.

   Then **Remove** the phone's networks, and check the in-use row (`wifi_PICT`) has no Remove button.
   *If anything here goes wrong:* `cat /etc/roverhub/wifi-last-change`,
   `journalctl -u roverhub-wifi-switch --since -10min`, and if the robot stays off the console,
   connect through the tunnel and `sudo nmcli connection up wifi_PICT`.

5. **Device facts the tests could not prove** (note each result). All are read-only.
   - `nmcli connection load` read our keyfile: 4.1's "saved" proves that much, and only that. The join, with
     the password escaping, is proved by 4.2's `switched`. A password with a space (`\s` in the keyfile) is
     proved only if 4.1's password had one *and* 4.2 switched. If not, note `\s` as unproven on hardware.
   - `nmcli -t -g 802-11-wireless.ssid connection show uuid <uuid of wifi_PICT>` prints `wifi_PICT`, and
     `nmcli -t -f 802-11-wireless.ssid,802-11-wireless.mode connection show uuid <uuid>` prints
     `802-11-wireless.ssid:wifi_PICT` and `802-11-wireless.mode:infrastructure` (`nmcli -t -f NAME,UUID connection show` lists the UUIDs).
   - The real `SO_BINDTODEVICE` connect through `wlP1p1s0` as root: `sudo roverhub-net-failover --check` shows
     the reach result.
   - The system `python3`'s `cryptography` (3.4.8 on Ubuntu 22.04) opened the browser's locked password: step 4.1
     passing proves it. `python3 -c 'import cryptography; print(cryptography.__version__)'` for the record.
   - `visudo -cf` accepted the rule: the installer did not stop at step 7.

6. **The Phase 3 spike: AP mode on the rtl8822ce** (spec §9.0; robot idle, someone at the robot). This takes the
   robot off WiFi, so do it **only over the tunnel or LTE** (`ssh -t rover@10.66.0.2`), never over a WiFi
   address. The watchdog moves the robot to LTE when its WiFi leaves.
   1. Before: `nmcli -t -f NAME,DEVICE connection show --active` shows `wifi_PICT` on `wlP1p1s0`;
      `cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt` is `0`; `dpkg -s dnsmasq-base | grep Status` says
      `install ok installed`. NetworkManager's `ipv4.method shared` hands out addresses with dnsmasq. Without
      it the AP fails for that reason alone, which says nothing about the driver: install it first (needs
      internet).
   2. Bring up a test AP (a throwaway password: it lands in the shell history):
      ```bash
      sudo nmcli connection add type wifi ifname wlP1p1s0 con-name spike-ap autoconnect no ssid RoverHub-spike \
        802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 802-11-wireless.powersave 2 \
        ipv4.method shared ipv4.addresses 10.88.2.1/24 ipv6.method ignore \
        wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
        wifi-sec.psk 'spike-test-1234'
      sudo nmcli connection up spike-ap
      iw dev wlP1p1s0 info          # "type AP", channel 6
      ```
      *If `connection up` fails:* save `journalctl -u NetworkManager --since -5min` and `dmesg | tail -50`.
      A dnsmasq or DHCP error there is a setup problem, not the answer: fix it and try again. A driver or
      `wlP1p1s0` error (AP mode not supported, the interface failing to start) is the spike's answer: AP mode
      does not work on this driver. Go to step 6.5.
   3. Join `RoverHub-spike` from the Mac and from a phone. Each gets a `10.88.2.x` address. If the Mac's SSH
      session to the robot drops when it leaves its old network, reconnect over the AP itself:
      `ssh rover@10.88.2.1` (the AP's gateway is the robot computer). On the Mac:
      `ping -c 600 10.88.2.1 | tail -3` (10 minutes), with the console showing the robot's video the whole time.
      Note the loss, the longest gap, and whether the phone stays joined.
   4. Note whether a client reaches the internet (on the phone, open any web page). With no Phase 3 firewall
      rule yet, NetworkManager's `shared` method gives clients NAT to the robot's uplink, so "yes" is expected
      here. Phase 3 adds the rule that blocks it.
   5. Take it down, and watch `wifi_PICT` come back by itself:
      ```bash
      sudo nmcli connection down spike-ap; sudo nmcli connection delete spike-ap
      date; watch -n 2 "nmcli -t -f NAME,DEVICE connection show --active"   # Ctrl+C once wifi_PICT is on wlP1p1s0
      cat /sys/module/rtl8822ce/parameters/rtw_power_mgnt                     # still 0
      ```
      *Success:* `wifi_PICT` returns within about a minute with no command, the watchdog moves back to WiFi
      (`journalctl -u roverhub-net-failover -n 10`), and the console shows WiFi **In use**. *If not:*
      `sudo nmcli connection up wifi_PICT`, and note it: autoconnect after AP mode is part of the answer. If it
      still won't come back, the robot stays reachable on LTE through the tunnel, and
      `ssh -t rover@10.66.0.2 'sudo reboot'` (robot idle) brings the WiFi up from scratch.
      Always delete `spike-ap`. `roverhub-net` skips AP-mode profiles, so Remove and Switch never touch it,
      and it does not show in Saved WiFi either.

7. **Record it** in the root repo's `docs/research-notes/_inbox/`, as you go:
   - files named `2026-12-15-<what-it-shows>.png` (or `.log` / `.txt` for terminal output), for example
     `2026-12-15-network-lte-in-use-wifi-off.png`, `2026-12-15-wifi-gate-reach-journal.log`,
     `2026-12-15-saved-wifi-switched-to-phone.png`, `2026-12-15-saved-wifi-reverted-wrong-password.png`,
     `2026-12-15-ap-spike-ping-10min.log`;
   - one line per file in `_inbox/log.md`, naming the thread, like
     `- 2026-12-15 2026-12-15-saved-wifi-switched-to-phone.png — Saved WiFi: switched to a phone hotspot from the console (thread: robot network)`;
   - for step 6, the answer in one line too: AP mode works or not, the 10-minute loss, and whether `wifi_PICT`
     came back on its own. Phase 3 waits on it.
