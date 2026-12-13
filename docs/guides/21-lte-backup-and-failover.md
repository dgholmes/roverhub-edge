# 21 — LTE backup and automatic failover

**Goal:** the robot stays connected when the WiFi gets weak (stairs and elevators at the office),
and runs on LTE alone where there is no WiFi of ours (COEX), with the console and broker still on
whichever dev computer is in use.

**Where things run:**

| Step | Where |
|---|---|
| Modem hardware (§2) | On the robot, once |
| Modem connection (§3), or a phone as stand-in (§4) | The Jetson, over SSH |
| Reaching the dev computer over LTE (§5) | The Jetson, and every computer that runs or opens the console |
| The failover watchdog (§6) | Installed from the dev computer, then it runs by itself |
| Prove it (§7) | The office, before COEX |

**Status 2026-12-07:** written and tested in a simulated Linux network (two fake uplinks, the WiFi
router stopped answering while the link stayed up: switched to LTE in ~3 s, back after 10 good
seconds, route removed on stop). **Nothing here has run on a robot yet.** Re-check this paragraph
after §7.

**2026-12-11, rover-jetson:** a ZTE USB stick (`cdc_ether`) was plugged in for the first time. It
cut the Jetson off from the office twice (§3) until `deploy/90-lte-last.conf` was installed. With
the file in place: WiFi stays the default route (600), LTE is the fallback (700) and reaches the
internet, and the bridge stays connected to the broker over WiFi. The watchdog (§6) is **not**
installed on rover-jetson yet, so nothing switches to LTE automatically when the WiFi fails.

---

## 1. Why this has a deadline of 10 seconds

The bridge's cloud-loss policy (`robot_bridge/cloud_loss.py`) **ends a running mission 10 s after it
notices the broker is gone** (`aborted / cloudLost`) and lies the robot down at 30 s. Two things make
that easy to hit:

- **Weak WiFi is not "down" WiFi.** In a stairwell the WiFi stays associated while passing almost
  nothing, so NetworkManager never switches to anything else.
- **The bridge notices a silent link late**, up to ~2× `MQTT_KEEPALIVE_S` (15 s).

So the watchdog (§6) pings through the WiFi every second and moves traffic to LTE after 3 missed
answers. Together with the tunnel of §5, whose addresses do not change when the link underneath
does, the bridge's MQTT connection survives the switch: what it sees is a few seconds of delay,
not a disconnect.

An **elevator** can kill LTE too. A ride with no signal for more than 10 s ends a mission; that is
the safety design, not a bug. Ride elevators between missions for now. `CLOUD_LOSS_GRACE_S` can be
raised, but that is a safety decision, not a setup step.

---

## 2. The modem on the robot

- **Antennas outside the enclosure.** A metal or carbon-fibre enclosure blocks LTE almost entirely,
  and even plastic, with the robot's metal body under it, costs signal. Weak signal makes the modem
  transmit harder: more heat, more power, less bandwidth. Best: a modem with SMA/TS-9 connectors and
  both antennas outside on top, upright and apart. Next best: a short USB extension and the stick
  outside under a plastic cover.
- **Power.** A modem draws bursts of up to ~2 A at 5 V while transmitting, and the Jetson already has
  unexplained power cuts (root repo
  `docs/research-notes/_inbox/2026-11-20-jetson-abrupt-restarts-are-power-cuts.md`). Check the
  converter's margin with the modem transmitting (streaming video), or power it from a powered hub.
- **Heat.** Streaming keeps it transmitting; modems run at 60-70 °C doing that, inside an enclosure
  that is already a thermal concern (root `docs/10-backpack-power-and-networking.md` §3 q4).
- **Interference.** Use a USB 2 port or a shielded cable (USB 3 leaks noise at 2.4 GHz), and keep the
  LTE antennas away from the Jetson's WiFi antennas.
- **Vibration.** A stick hanging off a port works loose on a walking robot: right-angle cable, tied down.

---

## 3. The modem's connection on the Jetson

Plug it in and look (no SIM needed for this part):

```bash
ssh rover@10.0.12.116 "lsusb; ip -br link; dmesg | tail -30"
```

| What appears | Kind | Setup |
|---|---|---|
| A new `enx…`, `usb0` or `eth1` interface | Router-style stick (HiLink, RNDIS/ECM) | NetworkManager brings it up as a wired connection by itself. Only the route metric (below) |
| `cdc-wdm0` and a `wwan0` | Proper modem (QMI/MBIM: Quectel, Sierra, Telit) | ModemManager + a `gsm` connection with the APN (below) |
| Only a CD-ROM / mass-storage device | A stick in its installer mode | `usb_modeswitch`; send the `lsusb` line |
| Nothing new | No driver in the Jetson's kernel | Send `lsusb` and the model; probably a different modem |

**Proper modem** (`sudo` needs the password, so `ssh -t`):

```bash
ssh -t rover@10.0.12.116 "mmcli -L"
```

It lists the modem. If `mmcli` is missing, `sudo apt install modemmanager` (needs internet; do it at
the office). With the SIM in, add the connection, with the APN from your carrier (common ones: SKT
`lte.sktelecom.com`, KT `lte.ktfwing.com`, LG U+ `internet.lguplus.co.kr`; IoT plans often have their
own):

```bash
ssh -t rover@10.0.12.116 "sudo nmcli connection add type gsm ifname '*' con-name lte apn <APN> ipv4.route-metric 900 ipv6.method ignore connection.autoconnect yes"
```

**Router-style stick or tethered phone: set this up *before* the first plug-in.**

⚠️ **Plugging one in cuts the Jetson off from the office.** NetworkManager makes a throwaway
`Wired connection N` for it with the wired default metric, **100**, which beats the WiFi's 600. The
stick becomes the default route, so every reply to an address off the Jetson's own subnet leaves over
LTE and never arrives. That covers SSH from the dev PC (`10.0.10.x`) and the bridge's MQTT to the
broker. The device looks dead: ping and SSH time out, and the broker's `heartbeat` shows only the
retained copy from the last bridge start. The bridge, the robot link and the WiFi are all fine. This
happened to rover-jetson on 2026-12-11 with a ZTE stick. **Unplugging the stick brings it back within
seconds.**

⚠️ **Don't fix it with a profile for that connection.** The ZTE stick reports a **new random MAC
address every time it is plugged in** (`da:6e:1c:…`, `3a:40:aa:…`, `ee:68:05:…` on three plug-ins
the same afternoon). So:
- a `nmcli connection modify 'Wired connection N' …` is lost at the next plug-in;
- a saved profile with `ethernet.mac-address` never matches again (tried on 2026-12-11, and the
  device was cut off a second time).

Instead, set the metric for every connection on the stick's **driver**. The kernel log names it
when the stick registers (`dmesg | grep -i register`). The ZTE stick is `cdc_ether`:

```
cdc_ether 1-2.1:1.0 usb2: register 'cdc_ether' at usb-3610000.usb-2.1, ZTE CDC Ethernet Device, ee:68:05:0d:1d:a4
```

Copy the file in `deploy/` (sudo needs the password, so do this at the Jetson or with `ssh -t`):

```bash
scp roverhub-edge/deploy/90-lte-last.conf rover@10.0.12.116:/tmp/
ssh -t rover@10.0.12.116 "sudo cp /tmp/90-lte-last.conf /etc/NetworkManager/conf.d/ && sudo systemctl reload NetworkManager"
```

It sets `ipv4.route-metric=700` for any device on `cdc_ether`, including the throwaway connection.
Check the drivers first (`basename $(readlink /sys/class/net/<iface>/device/driver)`): on
rover-jetson the lidar's USB adapter is `r8152` and the robot link is `r8168`, so only the stick
matches. A stick on a different driver (`rndis_host`, `huawei_cdc_ncm`) needs that driver named
instead.

Then plug the stick in. If SSH stops answering anyway, unplug it, and read
`journalctl -u NetworkManager --since -10min | grep -i usb` for the metric it was given. A line
`set 'Wired connection 1' (usb2) as default for IPv4 routing` means the file did not apply.

Check: `ssh rover@10.0.12.116 "ip -4 route show default"` lists the WiFi at 600 first and the LTE
at 700 (900 is fine too; anything above 600). Then `ping -I <lte iface> -c 3 1.1.1.1` answers.
Measured on rover-jetson, 2026-12-11: 2/2 to 8.8.8.8 over `usb2`, 78–191 ms. The bridge's heartbeat
kept flowing over WiFi throughout.

**Carrier registration:** Korean carriers can refuse a modem that is not registered on their
network (by IMEI), especially an imported one. If the modem is seen, the SIM is read and it still
gets no service (`mmcli -m 0` shows `registration: denied` or stays `searching`), ask the carrier.

---

## 4. A phone as a stand-in (before the SIM arrives)

Turn on **USB tethering** and plug the phone into the Jetson. It appears as `usb0` (or `enx…`) with
its own default route, exactly like a router-style stick, so everything in §5-§7 can be built and
tested with it. Give it metric 900 as in §3. Swap in the modem when it works; the watchdog finds the
new interface by itself.

---

## 5. Reaching the dev computer over LTE (until there is a server)

On LTE the robot is behind the carrier's NAT and the dev computer behind the office's (or COEX's).
Neither can reach the other, so **for now both join a Tailscale network**: every machine gets a
fixed `100.x` address that works over any link. When the production server is up, the robot points
at the server instead and this section goes away.

1. **Jetson** (at the office, it needs internet once):
   ```bash
   ssh -t rover@10.0.12.116 "curl -fsSL https://tailscale.com/install.sh | sh && sudo tailscale up --ssh=false"
   ```
   Open the printed login URL, sign in to the team's Tailscale account. In the admin console, open the
   machine's menu and choose **Disable key expiry**, or it drops off the network after 180 days.
2. **The Mac and the office desktop:** install the Tailscale app, sign in to the same account.
   Allow incoming 1884, 9001, 8000 and 5180 from Tailscale in the firewall (Windows: Docker Desktop
   and the firewall prompt; macOS: allow `mosquitto` and `python`).
3. **Anyone who opens the console** (laptops, tablets) joins too, so the browser can reach the
   broker's WebSocket and the robot's video.
4. **Point the robot's broker name at the dev computers' Tailscale addresses.** The broker switch of
   guide 20 §4 already decides what `roverhub-cloud` means every 10 s. Off the booth router (office
   WiFi, LTE) it uses `OFFICE_BROKER`, which may now list several addresses: whichever answers on 1884
   is used. Edit `/etc/roverhub-broker.conf` on the Jetson:
   ```
   OFFICE_BROKER="<Mac 100.x> <office desktop 100.x>"
   ```
   (`tailscale ip -4` on each computer prints it.) Needs the root repo's updated
   `scripts/demo/device/roverhub-pick-broker.sh`: re-run `scripts/demo/install-broker-switch.sh`
   (guide 20 §4) first. The bridge follows on its next reconnect, no restart.
5. **Video needs nothing.** The bridge advertises the address its broker connection leaves from
   (`BridgeRegistration.video_base_url`); dialling a `100.x` broker, that is the Jetson's own `100.x`,
   the same over WiFi and LTE. Make sure the console's `.env` has no line pinning this robot's video.
6. **Check** on the Jetson: `tailscale status` lists the dev computer as `direct` on WiFi. On LTE it may
   say `relay "tok"` or similar: control still works, but relayed video is slow. Note which.

---

## 6. The failover watchdog

`net_failover/net_failover.py`, installed as `roverhub-net-failover.service`. Every second it pings
the WiFi's router through the WiFi and two public addresses through the LTE, at the same time, and
owns **one** route, `default … metric 10`, above every route the system installs:

| Now on | Moves when |
|---|---|
| WiFi | 3 WiFi probes in a row failed **and** LTE answers (it never moves onto a dead standby) |
| LTE | 10 WiFi probes in a row answered, or sooner when WiFi answers while LTE has failed 3 in a row |

It never touches NetworkManager, its stop removes the route (and the unit removes it after a crash),
and the robot links (`192.168.5.x`, the lidar's `192.168.1.x`) are never taken for LTE. Probing the
standby costs ~15 MB a day. The installer also sets loose reverse-path filtering
(`rp_filter=2`), without which the standby's replies are dropped and LTE always looks dead.

From the edge repo on the dev computer, look first (changes nothing):

```bash
scripts/install_net_failover.sh --check
```

Expected: the WiFi interface (`wlP1p1s0`), the LTE interface (`usb0`/`wwan0`/`enx…`) with `(detected)`,
both probes `answering`, `Would use: wlP1p1s0 via …`, and no `WARNING`. Then install (asks the sudo
password):

```bash
scripts/install_net_failover.sh
```

It ends with `active (running)` and the log lines `interfaces: WiFi …, LTE …` and
`route: none … -> wlP1p1s0 via …`. Settings, if the detected interfaces are wrong or the timing needs
changing: `/etc/roverhub-net-failover.conf` (from `deploy/net-failover.conf.example`, never
overwritten), then `sudo systemctl restart roverhub-net-failover`.

Watching it:

```bash
ssh rover@10.0.12.116 "roverhub-net-failover --status; journalctl -u roverhub-net-failover -n 20 --no-pager"
```

**Way back:** `sudo systemctl disable --now roverhub-net-failover`. The route goes with it and the
system's own metrics apply (WiFi 600 over LTE 900).

---

## 7. Prove it, at the office

Keep a ping running from the dev computer to the Jetson's `100.x` address throughout, and save it
with the journal: these are the 연구노트 evidence.

1. **By hand, robot idle:** `ssh -t rover@<100.x> "sudo nmcli device disconnect wlP1p1s0"`. Within
   ~5 s the journal says `switching to LTE`, and the console still shows the robot live. Reconnect
   (`sudo nmcli device connect wlP1p1s0`); ~10 s later it is back on WiFi. Use the `100.x` address for
   SSH, as the WiFi address disappears.
2. **The same during a mission.** The mission must not end `cloudLost`. Note the longest ping gap.
3. **Associated but dead:** walk the robot into the stairwell with the WiFi still connected. This is
   the case NetworkManager misses.
4. **Elevator:** ride with the robot idle and note whether LTE holds. Decide from this whether missions
   may span an elevator ride.
5. **COEX rehearsal:** WiFi off on the Jetson (`sudo nmcli radio wifi off`), a full mission on LTE alone,
   video watched throughout. Note the data used (`ip -s link show <lte iface>` before and after).
   Budget ~1.3 GB per camera per hour of viewing. `sudo nmcli radio wifi on` afterwards.

---

## 8. Known limits

- Tailscale is a stop-gap for the dev-computer setup: production replaces it with the team's own server
  (a public broker and a cloud video relay, neither built yet).
- A USB stick that changes its MAC address on every plug-in cannot be given a NetworkManager profile
  of its own. The metric comes from the per-driver default in `deploy/90-lte-last.conf` (§3), so a
  different stick on a different driver needs that file changed.
- The Pi (netplan/networkd) has not been set up for LTE; the watchdog itself works there unchanged.
- The broker is reachable by anyone on the Tailscale network: keep the account to the team.
