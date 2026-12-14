# 27 — Connection modes: cloud and dev, on any network

Each robot computer is in one of two modes:

| | **dev** | **cloud** |
|---|---|---|
| Console | a developer's computer running the dev stack (office PC, Mac, booth laptop) | `https://roverhub.pictlab.co.kr` |
| Broker | `roverhub-cloud:1884`, a name the broker switch (guide 20) points at a dev computer | the server, `10.66.0.1:1883`, through WireGuard |
| Key | the dev backend's key for this robot | the server's key for this robot |
| Video | straight from the robot (`:8090`), on the local network or through the tunnel | the server pulls it through the tunnel; the robot's video ports are closed to the local network |

A person picks the mode, and it stays until someone changes it, reboots included. The robot is never on two
consoles at once. Design: `docs/superpowers/specs/2026-12-13-robot-connection-modes-design.md` (root repo).

**Dev mode works on any network.** The robot tries the dev computers on its own network first, as it always
has. When none answers, as on LTE at a site, it reaches your Mac or office PC through the WireGuard tunnel,
video included. The exhibition router stays local: the booth always has its own computer.

The WireGuard tunnel is the same one the Mac and office PC use for the server (guide 25 §9.1, §11). Tailscale
(guide 21 §5) is not used.

### Which networks work

Both modes need the **robot computer to have internet**, from any network. Cloud mode and dev mode through
the tunnel both go through the server.

| The robot computer is on | cloud | dev (your computer) |
|---|---|---|
| the office WiFi | ✅ | ✅ directly |
| a site's WiFi with internet | ✅ | ✅ through the tunnel |
| LTE (`usb0`, the USB modem) | ✅ | ✅ through the tunnel |
| a network **without** internet (the robot's own `rover_WIFI`, a closed site network) | ❌ | ❌ only if your computer's address on that network is in the broker switch's list (§4.2 step 6) |

- **The robot computer must know the site's WiFi before you go.** Save it on the robot in advance:
  `sudo nmcli dev wifi connect "<name>" password "<password>"` (you type the password; it never goes in a
  file or chat). Without that, LTE is its only way out.
- **Your computer needs internet too** (site WiFi or a phone hotspot), with its WireGuard tunnel on.
- With WiFi and LTE both up, the robot uses WiFi (route metric 600 against LTE's 700). Nothing yet moves
  it to LTE when the WiFi is up but has no internet: the network failover (guide 21) is not installed on
  rover-jetson.

## 1. Addresses

| tunnel address | who |
|---|---|
| `10.66.0.1` | the server |
| `10.66.0.2` – `.9` | robots: rover-jetson `.2`, rover-pi `.3` |
| `10.66.0.10` – `.29` | developer computers: Mac `.10`, office PC `.11` |

`roverhub-add-peer` refuses any other address.

## 2. Switching (the everyday part)

On the robot, from any SSH session (in the office: `ssh rover@10.0.12.116`; anywhere else: `ssh rover@10.66.0.2`
with your computer's tunnel on):

```bash
sudo roverhub-mode status     # mode, broker, busy or idle, tunnel handshake, what roverhub-cloud points at
sudo roverhub-mode cloud      # to the server
sudo roverhub-mode dev        # back to the dev computers
```

- It **refuses while a mission is running or someone holds control**. Release control or stop the mission
  first. `--force` overrides this, and is meant only for a bridge that is already broken.
- It restarts go2rtc, perception, the network failover (if installed) and the bridge. The robot is off every
  console for 10–20 s.
- It waits up to 60 s for the bridge to reach its new broker. **If the bridge doesn't, it puts the previous
  mode back** and tells you why, so a typo or a dead network can't strand the robot.
- One journal line per switch: `journalctl -t roverhub-mode`.

**After a switch.** In cloud mode the robot shows on `https://roverhub.pictlab.co.kr` and leaves the dev
console. In dev mode it shows on whichever dev computer the broker switch found.

**Moving back to the local network.** If the robot started dev mode over LTE and WiFi comes back, the tunnel
moves back to WiFi by itself (`90-roverhub-wg-roam`, §4.2 step 3), but the bridge stays on the tunnel's broker. That works, just through the server. Nothing moves a connected robot on its own: with the
robot idle, `sudo systemctl restart roverhub-bridge` makes it reconnect, now to the computer on the local
network.

### 2.1 From the console

Fleet › the robot › **Edge device** › **Connection** shows the mode, the tunnel, and the last switch with its
outcome. The button under it, **Move to the cloud…** or **Move to the site network…**, asks for a confirm and
then does the same switch as `sudo roverhub-mode cloud|dev` above. Needs schema 0.0.49 on the robot and on
the backend the console uses (the cloud server runs it since 2026-12-14), and the `configure` permission
(engineers).

The button sends a command **down** to the robot. While the robot's link is down, or only works one way,
the console says "Not switched: No response from the robot after 15s" and nothing happened on the robot.
Press it again once the robot shows online and steady.

What happens:

1. The bridge refuses unless the robot is idle: no mission, nobody holding control, no walk, survey, map
   sync or site move, no E-Stop. The refusal says which.
2. It runs `sudo -n roverhub-mode request cloud|dev`. That runs the switch's own checks (the tunnel
   handshake, the key, perception set up) and refuses with the reason if one fails. Otherwise it schedules
   the switch as a transient unit, `roverhub-mode-switch`, 5 s later, and the console shows **Switching…**.
3. The switch then runs as above: the bridge restarts, and the robot leaves this console if it reaches the
   new broker. If it doesn't within 60 s, the previous mode comes back. The robot then returns to this
   console and shows **switched back**, with the reason.

The console the robot leaves never sees the result. The robot reports it on the console it reaches:
`/etc/roverhub/mode-last-switch` holds the last switch (`from`, `to`, `at`, `outcome`, `reason`), and the bridge
sends it in its registration. Outcomes: `requested`, `switching`, `switched`, `reverted`, `refused`. The same
file is written by a switch over SSH, so the console always shows the last one, whoever made it.

**What the bridge may run as root, and nothing else.** `install_cloud_mode.sh` writes
`/etc/sudoers.d/roverhub-mode`:

```
Defaults!/usr/local/sbin/roverhub-mode env_reset
rover ALL=(root) NOPASSWD: /usr/local/sbin/roverhub-mode request cloud, /usr/local/sbin/roverhub-mode request dev
```

The user is the owner of `robot_bridge/.env`. It has no `--force`, no `SETENV`, and no other subcommand.
The installer checks the file with `visudo -cf` before installing it (mode 0440); a file that fails the check is
never put in place.

**The bridge checks the rule when it starts** (`sudo -n -l`). So after installing the rule or changing it,
restart the bridge once, robot idle: `sudo systemctl restart roverhub-bridge`. Until then the console says
"not set up for switching from the console".

**After an update** that changes `roverhub-mode` or the installer, run `install_cloud_mode.sh` again with the
same arguments. It is safe to repeat, and it puts the current rule and script in place.

## 3. What the server lets through

The server is the hub. Between devices it allows only:

| from | to | ports |
|---|---|---|
| a robot | a developer computer | TCP 1884 (dev broker), 8000 (dev backend) |
| a developer computer | a robot | TCP 22 (SSH), 8090 (video), TCP+UDP 8555 (WebRTC video), ping |

Robots can't reach each other, developer computers can't reach each other, and nothing reaches the robot's
go2rtc API (1984). The rules are in `infra/cloud/wireguard/` (root repo). `apply-peer-rules.sh` loads them
on the live server without restarting the tunnel:

```bash
ssh root@10.66.0.1
cd /opt/roverhub/src && git fetch -q && git checkout --detach origin/master
infra/cloud/wireguard/apply-peer-rules.sh --print   # read what it will do
infra/cloud/wireguard/apply-peer-rules.sh
iptables -S RH-WG-FWD
```

## 4. First-time setup, in this order

Done once per robot and once per developer computer. The server side (§3) is already in place since
2026-12-13. "You" = a person at the keyboard; robot steps need the Jetson's sudo password, so they can't be
automated.

### 4.1 Each developer computer (once)

1. **Office PC: tunnel range.** WireGuard app › `roverhub` tunnel › **Edit**. Change
   `AllowedIPs = 10.66.0.1/32` to `AllowedIPs = 10.66.0.0/24`. **Save**. The keys stay the same (guide 25 §11).
2. **Mac: tunnel range.** The same edit in the Mac's WireGuard app.
3. **Office PC: firewall.** The robot must reach the dev broker and backend through the tunnel. In an
   **admin** PowerShell:

   ```powershell
   New-NetFirewallRule -DisplayName "RoverHub dev over tunnel" -Direction Inbound -Protocol TCP -LocalPort 1884,8000 -RemoteAddress 10.66.0.0/24 -Action Allow
   ```

   (The same by hand: Windows Defender Firewall › Advanced settings › Inbound Rules › New Rule › Port ›
   TCP `1884, 8000` › Allow, then the rule's **Scope** › remote addresses `10.66.0.0/24`.)
4. **Mac: firewall.** System Settings › Network › Firewall. If it is on, allow incoming connections for
   Docker and for Python (the dev backend).
5. **The same dev key on both.** The dev backends on the Mac and the office PC must have the same
   `DEVICE_KEYS` entry for each robot (`roverhub-backend/.env`). Copy it from one computer to the other;
   never through chat. The broker switch can move a robot between the two on its own, and with different
   keys the robot is refused on one of them without any message saying why.

Check from either computer, tunnel on: `ping 10.66.0.1` answers.

**Another team member's computer.** Someone who only uses the cloud console needs nothing but an account
on it (made by an owner, §12.3 of guide 25). Someone who runs their own dev stack, and wants robots to reach
it, also needs:

1. WireGuard on their computer, and a key pair made there. They send **only the public key**.
2. A tunnel address from `10.66.0.12`–`.29`, registered on the server:
   `ssh root@10.66.0.1 roverhub-add-peer <name> '<public key>' 10.66.0.12`.
3. Their tunnel to the server (guide 25 §11) with `AllowedIPs = 10.66.0.0/24`, then steps 3–5 above
   (firewall, the same dev keys).
4. Their addresses in each robot's broker switch: §4.2 step 6 again, with their local address added to the
   local ones and their tunnel address to the tunnel ones.

**Which dev computer a robot picks.** Within the tunnel addresses the robot keeps the one it has while it
answers, else the first in the list that does. So with the office PC (`.11`) listed before the Mac (`.10`), a
robot on LTE goes to the office PC whenever it is running. Before a site trip with the Mac, either stop the
office PC's dev stack (or its tunnel), or run step 6 with the Mac's tunnel address first.

### 4.2 Each robot (once): rover-jetson shown, robot idle

1. **Deploy master** (from Git Bash in the root repo, as for any update; it does not restart the bridge, so
   nothing changes on the robot yet):

   ```bash
   roverhub-edge/scripts/update_edge.sh
   ```

2. **Perception** follows the mode only if its service starts through `perception/start_perception.sh`.
   Step 3's installer replaces an older unit itself (since 2026-12-14), so there is nothing to do here.
   (Before that, the switch refused cloud with "perception's installed unit predates connection modes".)
3. **Install cloud mode.** **You**, on the robot (`ssh -t rover@10.0.12.116`):

   ```bash
   cd ~/roverhub/roverhub-edge
   sudo scripts/install_cloud_mode.sh J+Z9PSa3x1h/7nMFyVwGaIwtTANCc8BiWk3CkZleM0U= 211.188.60.30 10.66.0.2
   ```

   The arguments are the server's public key, the server's address and the robot's tunnel address (§1). The
   installer:
   - installs WireGuard, without recommended packages. NVIDIA's Jetson kernel is built without WireGuard
     (`CONFIG_WIREGUARD` is not set), so the installer adds `wireguard-go` there and names it for `wg-quick` in a systemd drop-in (Ubuntu installs it as `/usr/bin/wireguard`, which `wg-quick` would not find);
   - makes the robot's key pair and prints its **public** key;
   - brings the tunnel up;
   - on a userspace tunnel (the Jetson), installs `/etc/NetworkManager/dispatcher.d/90-roverhub-wg-roam`.
     `wireguard-go` keeps sending from the network it last used; when WiFi goes off or comes back, the hook
     restarts the tunnel so it moves over. Without it, the tunnel goes one-way after a network change
     (measured 2026-12-14, §5);
   - with that hook, installs `roverhub-wg-watch` (a 30 s timer): a tunnel with no handshake for 200 s is
     restarted, whatever the cause. The hook also looks again 8 s after each network event, because the
     event can arrive before the new route (`journalctl -t roverhub-wg-watch -t roverhub-wg-roam`);
   - replaces perception's service file if it predates modes, so a switch moves perception too;
   - installs the cloud firewall, the go2rtc cloud settings and `roverhub-mode`, without switching them on;
   - runs `roverhub-mode init`. The four connection settings move from `robot_bridge/.env` to
     `robot_bridge/mode-dev.env`, unchanged, and the mode is `dev`. Nothing changes in how the robot behaves;
   - installs the sudoers rule that lets the console switch the mode (§2.1), checked with `visudo` before
     it is put in place.
4. **Register the robot on the server** with the public key the installer printed (public, so it is safe to
   copy):

   ```bash
   ssh root@10.66.0.1 roverhub-add-peer rover-jetson <public key> 10.66.0.2
   ```

   Check from the robot: `ping -c 3 10.66.0.1`.
5. **The cloud key.** `robot_bridge/mode-cloud.env` has an empty `CLOUD_API_KEY`. It must be the robot's
   entry in the server's `DEVICE_KEYS` (`/opt/roverhub/cloud.env`). Copy it from server to robot without it
   ever appearing on a screen. From Git Bash, tunnel on:

   ```bash
   ssh root@10.66.0.1 "sed -n 's/^DEVICE_KEYS=//p' /opt/roverhub/cloud.env | tr , '\n' | sed -n 's/^rover-jetson://p'" \
     | ssh rover@10.0.12.116 'k=$(cat); f=~/roverhub/roverhub-edge/robot_bridge/mode-cloud.env; sed -i "s|^CLOUD_API_KEY=.*|CLOUD_API_KEY=\"$k\"|" "$f"; grep -c "^CLOUD_API_KEY=\"[^\"]\+\"" "$f"'
   ```

   It prints `1` when the key is in place.
6. **Tell the broker switch about the tunnel.** **You**, from Git Bash in the root repo (it asks for the
   robot's sudo password; from your home folder it says `No such file or directory`):

   ```bash
   cd ~/Documents/dev/2026/dobot_x1_projects/roverhub_v0
   scripts/demo/install-broker-switch.sh rover@10.0.12.116 "10.0.10.117 10.0.12.22 10.66.0.11 10.66.0.10"
   ```

   Local addresses first, tunnel addresses after. A local address that answers always wins over a tunnel
   one. Then restart the bridge once, robot idle: `sudo systemctl restart roverhub-bridge`.
7. **Try it.** **You**, on the robot:
   - `sudo roverhub-mode cloud`: the robot shows on `https://roverhub.pictlab.co.kr` with video, and leaves the
     dev console;
   - `sudo roverhub-mode dev`: it comes back to the dev console.

   Then the LTE test, robot idle and nobody holding control. **Connect through the tunnel first**
   (`ssh -t rover@10.66.0.2`, your computer's tunnel on; the first time, accept the host key: it is the
   same robot as `10.0.12.116`). Switching the WiFi off drops an office SSH session. Then:
   - `sudo nmcli radio wifi off`;
   - **expect the robot to lie down.** The broker link is down while the tunnel moves to LTE, and after 30 s
     the cloud-loss policy safe-stops the robot (`ready`). That is the policy working. Nothing resumes by
     itself;
   - within about 30 s the tunnel is up on LTE: `journalctl -t roverhub-wg-roam` shows `route to … now via
     usb0`, and in cloud mode the robot is back on the server console;
   - from the server console, **Move to the site network**: it reaches your computer through the tunnel,
     with video;
   - `sudo nmcli radio wifi on` afterwards. **NetworkManager remembers "off", across reboots too.** If you
     lose your way in, a reboot won't bring the WiFi back: get in through the tunnel (retry until it answers)
     or with a keyboard and monitor on the robot computer.

   Measured on rover-jetson, 2026-12-14: LTE `usb0` alone 100–650 ms to the internet, the tunnel over it
   mostly steady with gaps of ~20 s. Before the roaming hook, the same test left the tunnel one-way (the
   robot sent, almost nothing came back), the bridge connected and dropped every minute, and the console's
   switch never reached the robot.

rover-pi later: the same steps with `EDGE_HOST=<its address>`, tunnel address `10.66.0.3`, peer name
`rover-pi`, and its own entry in the server's `DEVICE_KEYS`.

## 5. When something is wrong

| You see | It means |
|---|---|
| `roverhub-mode cloud`: "no tunnel handshake" | `wg0` isn't talking to the server: `sudo wg show`; check UDP 51820 isn't blocked on this network (use a phone hotspot to tell) |
| It switched back: "broker refused" or "still disconnected" | the key in that mode's file doesn't match the backend's `DEVICE_KEYS`, or the dev stack isn't running |
| Dev mode on LTE, the robot is on no console | no dev computer answered: is your computer's tunnel on, with `AllowedIPs = 10.66.0.0/24`, and its firewall open (§4.1)? On the robot: `grep roverhub-cloud /etc/hosts` |
| The bridge won't start: "still sets CLOUD_MQTT_URL in .env" | someone put a connection setting back into `.env`; it belongs in `mode-dev.env` / `mode-cloud.env` |
| Video plays in the dev console only on the local network | your computer's `AllowedIPs` is still `10.66.0.1/32` |
| Installer stops at `wg-quick@wg0`; `journalctl -u wg-quick@wg0` says the `wireguard` type is unknown | the kernel has no WireGuard and `wg-quick` found no userspace one. Ubuntu's `wireguard-go` package installs it as `/usr/bin/wireguard`, a name `wg-quick` doesn't look for; the installer from 2026-12-14 (evening) writes `/etc/systemd/system/wg-quick@wg0.service.d/userspace.conf` naming it. Update and re-run it. If that older installer ran, it also put a generic Ubuntu kernel and `flash-kernel` on the device. Nothing boots them on a Jetson (`extlinux.conf` still names `/boot/Image`), but remove them: `sudo apt-get purge linux-image-realtime 'linux-image-5.15.0-*-realtime' 'linux-modules-*-realtime' flash-kernel u-boot-tools` |
| After WiFi goes off (or comes back), the bridge connects and drops every minute; the server can't ping `10.66.0.2`, though the robot still sends | the Jetson's userspace WireGuard (`wireguard-go`) kept sending from the network that went away. `sudo systemctl restart wg-quick@wg0` cures it at once; `install_cloud_mode.sh` from 2026-12-14 installs `/etc/NetworkManager/dispatcher.d/90-roverhub-wg-roam`, which does that whenever the route to the server moves (`journalctl -t roverhub-wg-roam`) |
| The robot lay down after the WiFi went off or the mode changed | the broker link was down 30 s and the cloud-loss policy safe-stopped it (`journalctl -u roverhub-bridge -g cloud_loss`). Expected during a network change; stand it up from the console once it's back |
| Console: "Not switched: No response from the robot after 15s" | the command never reached the robot: its link is down or one-way. On the server, `ping 10.66.0.2`; if it fails while the robot still shows traffic, see the row above about WiFi going off |
| The cloud console shows robots offline and no telemetry, but video plays | the server's broker isn't taking browser connections: guide 25 §14 (`socket_domain ipv4`) |
| Console: "perception's installed unit predates connection modes" | perception's service starts `main.py` directly and would stay on the dev broker. Re-run `install_cloud_mode.sh` (same arguments): it installs the current unit and runs init. Then switch again |
| Console: "not set up for switching from the console" | no sudoers rule, or the bridge started before it was installed. `sudo -l -U rover` should list `roverhub-mode request`; if not, re-run `install_cloud_mode.sh`. Then restart the bridge |
| Console: "the edge computer refused the switch: …" | `roverhub-mode request` failed its checks; the text after the colon is its reason, the same as over SSH |
| Console: stuck on **Switching…** | the robot reached the other console (look there), or the switch is still running. On the robot: `sudo roverhub-mode status` shows the last switch; `journalctl -u roverhub-mode-switch -t roverhub-mode` shows the run |
| Console: "update the edge device … needs 0.0.49" | the backend refuses the command for an older bridge: deploy master to the robot |

## Checks

- [ ] `sudo roverhub-mode status` shows the mode and `broker=connected`
- [ ] cloud: the robot shows on the server console with video, and not on the dev console
- [ ] dev on office WiFi: the office PC console, with video
- [ ] dev on LTE alone (WiFi off): the Mac or office PC console, through the tunnel, with video
- [ ] after WiFi off and back on, `journalctl -t roverhub-wg-roam` shows one restart each way and the
      server can `ping 10.66.0.2` within 30 s
- [ ] a switch to a mode that can't connect reverts within about 60 s and says why
- [ ] a reboot keeps the mode
- [ ] Fleet › Edge device › Connection shows the mode and "Move to the cloud…" is enabled on an idle robot
- [ ] from the dev console, Move to the cloud: the robot shows on the server console, which shows the last
      switch as `switched`
- [ ] from the server console, Move to the site network: it comes back to the dev console
- [ ] while someone holds control, the button is disabled and says why
