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

**Moving back to the local network.** If the robot started dev mode over LTE and WiFi comes back, it stays on
the tunnel. That works, just through the server. Nothing moves a connected robot on its own: with the
robot idle, `sudo systemctl restart roverhub-bridge` makes it reconnect, now to the computer on the local
network.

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
cd /opt/roverhub/src && git fetch -q && git checkout --detach origin/feat/cloud-hosting
infra/cloud/wireguard/apply-peer-rules.sh --print   # read what it will do
infra/cloud/wireguard/apply-peer-rules.sh
iptables -S RH-WG-FWD
```

## 4. Set up once: each developer computer

1. **Tunnel range.** In the WireGuard app, edit the `roverhub` tunnel and change `AllowedIPs = 10.66.0.1/32` to
   `AllowedIPs = 10.66.0.0/24`. Save. The keys stay the same (guide 25 §11).
2. **Firewall.** The robot must reach the dev broker and backend through the tunnel:
   - **Windows:** Windows Defender Firewall › Advanced settings › Inbound Rules › New Rule › Port › TCP
     `1884, 8000` › Allow › all profiles › name `RoverHub dev over tunnel`. Then open the rule's **Scope**
     and set remote addresses to `10.66.0.0/24`.
   - **Mac:** System Settings › Network › Firewall. If it is on, allow incoming connections for Docker and
     for Python (the dev backend).
3. **The same dev key.** The dev backends on the Mac and the office PC must have the same `DEVICE_KEYS`
   entry for each robot (in `roverhub-backend/.env`). Copy it from one computer to the other; never send it
   through chat. The broker switch can move a robot between the two on its own, and with different keys
   the robot is refused on one of them without any message saying why.
4. **The robot's list of dev computers** (the broker switch, guide 20) gets the tunnel addresses after the
   local ones. From Git Bash in the root repo:

   ```bash
   scripts/demo/install-broker-switch.sh rover@10.0.12.116 "10.0.10.117 10.0.12.22 10.66.0.11 10.66.0.10"
   ```

   It asks for the robot's sudo password. A local address always wins over a tunnel address.

## 5. Set up once: each robot

On the robot computer, in the deployed checkout (after `update_edge.sh` has put this branch there):

```bash
cd ~/roverhub/roverhub-edge
sudo scripts/install_cloud_mode.sh J+Z9PSa3x1h/7nMFyVwGaIwtTANCc8BiWk3CkZleM0U= 211.188.60.30 10.66.0.2
```

The last argument is the robot's tunnel address (§1). The installer:

- installs WireGuard;
- makes the robot's key pair and prints its **public** key;
- brings the tunnel up;
- installs the cloud firewall, the go2rtc cloud settings and `roverhub-mode`, without switching them on;
- runs `roverhub-mode init`. Your four connection settings move from `robot_bridge/.env` to
  `robot_bridge/mode-dev.env`, unchanged, and the mode is `dev`. Nothing changes in how the robot behaves.

Then:

1. **Register the robot on the server** with the public key it printed:
   `ssh root@10.66.0.1 roverhub-add-peer rover-jetson <public key> 10.66.0.2`. Check from the robot:
   `ping -c 3 10.66.0.1`.
2. **The cloud key.** `robot_bridge/mode-cloud.env` has an empty `CLOUD_API_KEY=`. It must be the robot's
   entry in the server's `DEVICE_KEYS` (`/opt/roverhub/cloud.env`). Copy it from server to robot without it
   ever appearing on a screen:

   ```bash
   ssh root@10.66.0.1 "sed -n 's/^DEVICE_KEYS=//p' /opt/roverhub/cloud.env | tr , '\n' | sed -n 's/^rover-jetson://p'" \
     | ssh rover@10.0.12.116 'k=$(cat); f=~/roverhub/roverhub-edge/robot_bridge/mode-cloud.env; \
         sed -i "s|^CLOUD_API_KEY=.*|CLOUD_API_KEY='$k'|" "$f"; grep -c "^CLOUD_API_KEY='[^']\+'" "$f"'
   ```

   It prints `1` when the key is in place.
3. **Try it:** `sudo roverhub-mode cloud`, look at the server console, then `sudo roverhub-mode dev`.

## 6. When something is wrong

| You see | It means |
|---|---|
| `roverhub-mode cloud`: "no tunnel handshake" | `wg0` isn't talking to the server: `sudo wg show`; check UDP 51820 isn't blocked on this network (use a phone hotspot to tell) |
| It switched back: "broker refused" or "still disconnected" | the key in that mode's file doesn't match the backend's `DEVICE_KEYS`, or the dev stack isn't running |
| Dev mode on LTE, the robot is on no console | no dev computer answered: is your computer's tunnel on, with `AllowedIPs = 10.66.0.0/24`, and its firewall open (§4)? On the robot: `grep roverhub-cloud /etc/hosts` |
| The bridge won't start: "still sets CLOUD_MQTT_URL in .env" | someone put a connection setting back into `.env`; it belongs in `mode-dev.env` / `mode-cloud.env` |
| Video plays in the dev console only on the local network | your computer's `AllowedIPs` is still `10.66.0.1/32` |

## Checks

- [ ] `sudo roverhub-mode status` shows the mode and `broker=connected`
- [ ] cloud: the robot shows on the server console with video, and not on the dev console
- [ ] dev on office WiFi: the office PC console, with video
- [ ] dev on LTE alone (WiFi off): the Mac or office PC console, through the tunnel, with video
- [ ] a switch to a mode that can't connect reverts within about 60 s and says why
- [ ] a reboot keeps the mode
