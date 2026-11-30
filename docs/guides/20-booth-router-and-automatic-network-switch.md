# 20 — Booth router and automatic network switching

**Goal:** bring your own router to a site or an exhibition booth, have both robot
computers join it by themselves and fall back to the office WiFi afterwards, and let
**any computer** run the console and broker there, with no per-venue file edits on the
robots.

**Where things run:**

| Step | Where |
|---|---|
| The router's WiFi, address and pool (§2) | The router's admin page, once |
| `wifi_ROVER` on each robot computer (§3) | Each edge device, over SSH, once, at the office |
| The automatic broker switch (§4) | Each edge device, once, then it runs by itself |
| Run the demo (§5) | Whichever computer is used at the booth |
| Prove it (§6) | The office, the night before |

This extends guide 19 (reservations on a travel router). Guide 19 reserves an address
for the laptop and points `CLOUD_MQTT_URL` at it. This guide removes the need to know the
computer's address at all: the robots find it. Use both: reservations for the robots (§2.3),
this guide for the computer. The root repo's `docs/demo-laptop-runbook.md` and `./demo`
(start, backup, restore) are the other half; the published page "Booth Network Guide" is
the same procedure as a tickable list.

**Verified 2026-11-29:** §3 on both devices (profile saved, device still on the office WiFi,
`netplan generate` clean and printing `2`). **Not yet run on the robots:** §4 and §6, and
the router steps beyond what the screenshots showed (§2.3, §2.4). Re-check this paragraph
after the rehearsal.

---

## 1. The plan

| Thing | Value |
|---|---|
| Router | TP-Link TL-WR3002X ("AX3000 Wi-Fi 6 Portable Router"), router mode, internet port empty |
| Router address | `10.77.0.1`, mask `255.255.255.0` (avoid `192.168.1.x`, the Jetson's lidar link, and `192.168.5.x`, the robot links) |
| Address pool | `10.77.0.10` to `10.77.0.199` |
| Robot addresses | Jetson `10.77.0.11`, Pi `10.77.0.12` (reserved by MAC, inside the pool) |
| WiFi name | `wifi_ROVER` on 2.4 GHz and 5 GHz, matching the office's `wifi_PICT` |
| Security | WPA2-PSK[AES], a random password of 12 or more characters, never in git or chat |
| The computer | any address on the router; the robots find it |

The robots never need internet. A computer plugged into this router keeps its internet if the
router has an upstream (this one can use USB or a venue WiFi); without one it keeps internet on
its own WiFi if its cable connection has no gateway (§2.5).

---

## 2. The router

Admin page: `http://tplinkwifi.net` or the router's address (default `192.168.0.1`).

### 2.1 Mode and address
1. Top bar → **Change Mode** → **Router**. Hotspot, access-point and extender modes turn off the
   address handing-out the robots need.
2. **Advanced → Network → LAN**: IP `10.77.0.1`, mask `255.255.255.0`. Save, replug the cable,
   open `http://10.77.0.1`.
3. **Advanced → Network → DHCP Server**: on, pool `10.77.0.10` to `10.77.0.199`. TP-Link only
   accepts reservations **inside** the pool, which is why the pool starts below `.11`.

### 2.2 WiFi (the **Wireless** tab in the top bar)

Leave **Smart Connect**, **OFDMA** and **TWT** unticked: Smart Connect steers devices between bands
by itself and can drop a robot; TWT lets devices sleep between messages and some drop out; OFDMA
adds nothing here.

For the 2.4 GHz card and again for the 5 GHz card: Network Name `wifi_ROVER`, Hide SSID
unticked, Security **WPA2-PSK[AES]**, the same password on both. WPA3 can fail on the robots'
WiFi chips, TKIP is old and weak, Open and Enterprise are wrong for this. The password is the only
thing keeping anyone nearby from driving the robots (the broker is open to them; see
`docs/dev-setup.md` in the root repo).

Open **2.4 GHz Advanced Settings**: Channel Width `20 MHz`, Channel `6`, Mode unchanged.
Channels 1, 6 and 11 do not overlap, a fixed channel stops the router hopping mid-demo, and
20 MHz copes best with the many networks at an exhibition.

Open **5 GHz Advanced Settings**: Channel Width `20/40 MHz`, Channel `36`, Mode unchanged.
Channels 52 to 144 share the radar bands (DFS): on them the router must stop and listen for radar,
and a robot can lose the network for about a minute. The router prints a grey warning about DFS
when the width is `160 MHz` or the channel is `Auto`; with `20/40` on `36` it disappears. The video
needs a few Mbit/s, so a narrow channel is plenty.

Save once at the end. The router restarts its WiFi for a few seconds. **Network Map** then lists
both bands as `wifi_ROVER`, channels 6 and 36.

### 2.3 Reserve the robots (after they have joined, §3)

**Advanced → Network → DHCP Server → Address Reservation → Add**, tick Enable:

| Device | WiFi MAC | Address |
|---|---|---|
| rover-jetson | `f0:68:e3:7f:48:7d` | `10.77.0.11` |
| rover-pi | `dc:a6:32:f4:8f:3b` | `10.77.0.12` |

Save and restart the router. Reservations are optional (the robots find the computer by scanning,
and the console reads each robot's own video address), but they make SSH at the booth predictable.
Re-read the MACs if a WiFi chip is ever swapped: `cat /sys/class/net/wlP1p1s0/address` on the
Jetson, `wlan0` on the Pi. Do not reserve computers.

### 2.4 If it will not take `10.77.0.x`
Keep `192.168.0.1`, make the pool `192.168.0.10`-`192.168.0.199`, reserve `.11` and `.12` there, and on
each robot computer set `BOOTH_NET=192.168.0.` and `BOOTH_SKIP=192.168.0.1` in
`/etc/roverhub-broker.conf` (§4). Avoid the office's own address range.

### 2.5 A computer's internet at the booth
If the router has no upstream, a computer plugged in may lose its internet. On the cable connection
set the address to manual, leave the router/gateway **empty**, use any address from `10.77.0.2` to
`10.77.0.9`, mask `255.255.255.0`, and keep WiFi for the internet. On a Mac: System Settings →
Network → the Ethernet adapter → Details → TCP/IP → Configure IPv4 Manually.

If it locks you out after changing the address, hold the reset button for several seconds while it
is powered and start again; everything above is a value table, so redoing it is short.

---

## 3. WiFi on each robot computer (verified 2026-11-29)

The office profile stays; `wifi_ROVER` is added beside it. Neither device switches network by
itself afterwards. `sudo` asks for a password on both, so every command is `ssh -t`.

### 3.1 Jetson (NetworkManager, office profile `wifi_PICT`, interface `wlP1p1s0`)

```bash
ssh -t rover@10.0.12.116 "read -rsp 'WiFi password: ' P; echo; sudo nmcli connection add type wifi con-name wifi_ROVER ifname wlP1p1s0 ssid wifi_ROVER wifi-sec.key-mgmt wpa-psk wifi-sec.psk \"$P\" connection.autoconnect yes connection.autoconnect-priority -10 ipv4.method auto; unset P"
```

It asks for the WiFi password first (nothing shows), then the sudo password, and ends with
`Connection 'wifi_ROVER' ... successfully added.` Priority `-10` is **lower** than the office
profile's `0`, so the Jetson prefers the office WiFi whenever both are visible. At the booth the
office WiFi is not visible, so it joins `wifi_ROVER`. Do not use `nmcli --ask`: it asks about a
dozen optional questions, and typing `none` at an address prompt is rejected. Check:

```bash
ssh rover@10.0.12.116 "nmcli -t -f NAME,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show | grep wifi_; iwgetid -r"
```

Expected: `wifi_PICT:yes:0`, `wifi_ROVER:yes:-10`, then `wifi_PICT`. To rehearse on the router, bring it
up by hand: `ssh -t rover@10.0.12.116 "sudo nmcli connection up wifi_ROVER"` (the connection drops;
reach the device at its new address).

### 3.2 Pi (netplan, interface `wlan0`)

A second file; never edit `50-cloud-init.yaml`. Do the steps in order and paste each **on its own**:
the `read` line waits for you to type the password, so pasting more lines with it turns the next
pasted line into the password.

```bash
ssh -t rover@10.0.12.101
```
Only if an earlier failed try left a file (a broken file can stop networking at the next boot):
```bash
sudo rm -f /etc/netplan/60-rover-wifi.yaml
```
Cache the sudo password so the next block does not stop to ask (run alone, type it):
```bash
sudo -v
```
Read the password and check its length (run alone, type the router's WiFi password, Enter). It must
print the length of your actual password; otherwise press Ctrl+C and repeat:
```bash
read -rsp "WiFi password: " P; echo; echo "length: ${#P}"
```
Only when the length is right, paste:
```bash
printf 'network:\n  version: 2\n  wifis:\n    wlan0:\n      dhcp4: true\n      access-points:\n        "wifi_ROVER":\n          password: "%s"\n' "$P" | sudo tee /etc/netplan/60-rover-wifi.yaml > /dev/null
unset P
sudo chmod 600 /etc/netplan/60-rover-wifi.yaml
sudo netplan generate
sudo grep -c ssid /run/netplan/wpa-wlan0.conf
```

`netplan generate` prints nothing and the last line prints **2** (the office network and
`wifi_ROVER`). A `1` means the files did not merge: put both access points in the one new file. The
error `ASCII passphrase must be between 8 and 63 characters` means the password was not read
correctly: remove the file and redo from the length check. **Never run `netplan apply` and never reboot
the Pi while the router is on:** netplan has no priority setting, so the Pi could pick the router and
vanish from the office network. The file takes effect at its next boot.

---

## 4. The broker follows the network

The bridge reads one `CLOUD_MQTT_URL`. Give it a **name**, `roverhub-cloud`, and let a small timer on
each device decide what the name means every 10 seconds, from the network the device is on:

- an address in `BOOTH_NET` (`10.77.0.`): scan that /24 for a computer answering on `BROKER_PORT`
  (`1884`) and use it. Any computer running `./demo up` there is found, at any address; the one found
  is kept while it still answers; if none answers yet, the previous choice (or `BOOTH_BROKER`) stays;
- anywhere else (the office): `OFFICE_BROKER`, the dev PC.

The MQTT client re-resolves the name on every reconnect, so the bridge follows the network without a
restart. Settings live in `/etc/roverhub-broker.conf` on the device; if the dev PC's address changes,
edit `OFFICE_BROKER` there. Install, once per device, from Git Bash in the root repo, robot idle:

```bash
scripts/demo/install-broker-switch.sh rover@10.0.12.116 10.0.10.117 --dry-run   # look first
scripts/demo/install-broker-switch.sh rover@10.0.12.116 10.0.10.117             # asks the sudo password
scripts/demo/set-cloud-host.sh rover@10.0.12.116 roverhub-cloud                  # .env -> the name (backs it up first)
ssh -t rover@10.0.12.116 sudo systemctl restart roverhub-bridge
```

**Do the Jetson first, then the Pi** once the Jetson is confirmed working. Each robot idle: the restart drops
control and fails a running mission. After each command you should see:

| Command | Expected |
|---|---|
| `install-broker-switch.sh ...` (asks the sudo password) | the last line printed is `10.0.10.117 roverhub-cloud` |
| `set-cloud-host.sh ... roverhub-cloud` | `CLOUD_MQTT_URL host: 10.0.10.117 -> roverhub-cloud  (port 1884)`; it saves `.env.bak-<time>` first |
| `systemctl restart roverhub-bridge` | about 15 s later the robot shows online again in the dev PC's console (at the office the name still points at the dev PC) |
| `grep roverhub-cloud /etc/hosts; journalctl -t roverhub-pick-broker -n 3` | the same `/etc/hosts` line, and the journal line `on the office network: roverhub-cloud -> 10.0.10.117` |

If the robot does not come back in the console, check what it dials (`grep CLOUD_MQTT_URL` in its `.env`, host
only) and go back with `set-cloud-host.sh rover@<device> 10.0.10.117` plus a restart.

**Run these in Git Bash, not PowerShell** (PowerShell silently does nothing with a `.sh` file). `set-cloud-host.sh`
now refuses to switch a robot to a name that does not resolve on it, and the installer repairs a bad
`/etc/roverhub-broker.conf` and checks every setting before it writes `/etc/hosts`.

> **Incident, 2026-11-30 (rover-jetson, about 4 minutes without its bridge).** The first version of the installer
> sent its script through `ssh` as quoted text, and the `
` line breaks in the config it wrote arrived as a plain
> `n`: a one-line config and a garbage `/etc/hosts` line. `roverhub-cloud` then did not resolve, and the bridge,
> which exits when its broker name does not resolve at start, crash-looped. Fixed by putting the `.env` back
> (`set-cloud-host.sh rover@<device> 10.0.10.117`; no sudo needed, the unit restarts itself), then copying files
> instead of quoting text. If a bridge ever loops on `Temporary failure in name resolution`, that is this.

Repeat for `rover@10.0.12.101`. `10.0.10.117` is the dev PC's office address (DHCP: check it). The
restart drops control of the robot and fails a running mission, so only with the robot idle. Look at
what it decided: `grep roverhub-cloud /etc/hosts` and `journalctl -t roverhub-pick-broker -n 5`.
Way back: `set-cloud-host.sh rover@<device> <old address>` and restart; each run leaves
`.env.bak-<time>` beside the file.

Files: `scripts/demo/device/roverhub-pick-broker.sh`, `scripts/demo/install-broker-switch.sh`,
`scripts/demo/set-cloud-host.sh` in the root repo.

---

## 5. Any computer

**The easiest route is the Docker kit** (root repo `docs/demo-kit.md`): one zip with the images, the
data and a double-click start file for Windows and Mac; it needs only Docker. The rest of this section is
the developer route (`./demo`).

A computer needs the repo, `./demo setup` done once (internet needed), and a connection to the router
(the cable into a LAN port, or `wifi_ROVER`). Then `./demo up` and `./demo check`; the robots find it
within about 20 seconds. Allow incoming connections for `mosquitto` and `python` (macOS) or Docker
(Windows) on ports 1884, 9001, 8000 and 5180. One computer at a time: a robot stays with the one it
found until that one stops answering. Tablets open `http://<the computer's address>:5180`; `./demo up`
prints it. Data travels with `./demo backup` and `./demo restore` (the file holds the sign-in secret:
keep it private). Only the Mac native route was designed for; Windows and Linux should use
`./demo up --docker` (untested).

---

## 6. Prove it, at the office (nothing here has run on the robots yet)

1. On a device: `grep roverhub-cloud /etc/hosts` shows the dev PC; the journal line shows the choice.
2. Router on, a computer on it running `./demo up`. Move one robot onto `wifi_ROVER` by hand (§3.1); it
   drops and reappears at its router address.
3. Within a minute `/etc/hosts` on that device shows the computer's booth address and `./demo check`
   hears the robot's heartbeat.
4. Swap to a second computer (`./demo down` on the first, `./demo up` on the second): the robot follows.
5. Switch the router off: after a drop or reboot the device rejoins the office WiFi and the name points
   at the dev PC again.
6. Repeat for the other robot.

**Way back if a robot disappears:** power-cycle it with the router off and it comes up on the office
WiFi. The old broker address is in `.env.bak-<time>` beside the bridge's `.env`.

## 7. Known limits

- The booth broker is open to the robots (`AUTH_ALLOW_ANONYMOUS_BROKER` in the demo setup), so the
  router's WiFi password is the protection. The backend warns about it at every start; that is expected.
- TP-Link reports that reservations outside the pool are refused and that some firmware versions lose
  reservations after an update. Check the address is inside the pool, and that the robot is connected
  straight to this router.
- The router menus beyond the pages shown in the screenshots (reservation form fields) are from
  TP-Link's guide, not seen on this unit.
