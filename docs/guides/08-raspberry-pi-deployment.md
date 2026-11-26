# Raspberry Pi Edge Deployment — From Unboxed Pi to Running Bridge

Complete, followable procedure. Start at §1 with a Pi still in the box and end with `robot_bridge` talking to the real robot over both interfaces. No jumping between other guides for the main path — cross-references are only for optional depth or troubleshooting.

**Read §2 before flashing.** The OS choice is a hard constraint, not a preference, and getting it wrong wastes the whole install.

If you're deploying a **second** device while the Jetson is also running, read [`09-multi-device-operation.md`](09-multi-device-operation.md) first — there is an unguarded duplicate-command hazard.

---

## 1. What you need

| Item | Notes |
|---|---|
| **Raspberry Pi 4 / 4 B** | The supported target. `aarch64`, and Ubuntu 22.04 runs on it — see the Pi 5 warning below before assuming a 5 will do |
| Official Pi power supply | Under-powered supplies cause random USB/network dropouts that look like software faults |
| microSD card (16 GB+) or USB SSD | SSD is noticeably faster; either works |
| Card reader on your dev machine | For flashing |
| Ethernet cable | For the robot link |
| An unmanaged network switch | **Only if** the Jetson is also staying wired to the robot — the robot has one Ethernet port. See §9. |

You do **not** need a monitor or keyboard — this is a headless setup throughout.

---

## 2. ⚠️ The OS constraint — read before flashing

**Use Ubuntu Server 22.04 LTS (64-bit). Not Raspberry Pi OS. Not Ubuntu 24.04.**

The vendored DDS Python wheel is `cp310`-tagged — compiled CPython 3.10 ABI bindings. It installs on Python 3.10 and nothing else:

| OS image | Default Python | DDS wheel installs? |
|---|---|---|
| **Ubuntu Server 22.04 LTS (64-bit)** | **3.10.x** | ✅ |
| Ubuntu 24.04 LTS | 3.12 | ❌ |
| Raspberry Pi OS Bookworm | 3.11 | ❌ |
| Raspberry Pi OS Bullseye | 3.9 | ❌ |

There is no `--force` or config flag that works around this. On the wrong image you get through flashing, networking, and the `.deb` install, then hit an unfixable wall at the Python bindings — with no low-level DDS at all (no camera, IMU, motor or battery telemetry).

**64-bit matters too.** A 32-bit image reports `armv7l`, not `aarch64`, and no vendored wheel matches it.

### Server, not Desktop

Ubuntu **Server** 22.04, not Desktop. Unlike the rows in the table above, Desktop isn't *broken* — same 22.04 base, same Python 3.10, the wheel installs fine. It's simply the wrong tool, and nothing will fail loudly to tell you so:

- **RAM.** GNOME idles at roughly 800 MB–1 GB; Server idles at 200–300 MB. This device runs 10 Hz gRPC polling, DDS subscriptions carrying 640×480 camera frames (~614 KB each), and an MJPEG relay. On a 4 GB Pi that headroom matters; on a 2 GB Pi it's a hard constraint.
- **Nothing ever looks at the screen.** This entire guide is over SSH, headless from first boot. A desktop session would run continuously for no viewer.
- **Consistency with the Jetson**, which is JetPack 6 (Ubuntu 22.04 based) and operated purely over SSH. One mental model, and the guides stay applicable to both.
- **Fewer moving parts** during §7's static-IP work — no display manager or desktop network applet competing with `nmcli`.

If you want to see the camera feed, you don't need a local display: `stream_manager.py` serves MJPEG over HTTP, so you open `http://<pi-ip>:8090/video/front` from your dev machine (§12). And Server → Desktop is reversible later (`sudo apt install ubuntu-desktop`) without reflashing; the reverse is messier.

### ⚠️ Use a Pi 4, not a Pi 5

**Ubuntu 22.04 LTS does not support the Raspberry Pi 5.** Canonical added Pi 5 support in Ubuntu 23.10, carried forward into 24.04 LTS — a 22.04 image is not expected to boot on a Pi 5 at all.

That leaves no intersection on Pi 5 hardware:

- Pi 5 requires Ubuntu **≥ 23.10** → Python 3.12
- The DDS wheel requires Python **3.10** → Ubuntu 22.04

So a Pi 5 can run **Phase 1 only** (gRPC control and telemetry — pure `grpcio`, no compiled vendor wheel, works on any 64-bit OS). **Phase 2 (DDS: camera, IMU, motor, battery) has no clean path on a Pi 5.** The workarounds all carry real cost and risk: build Python 3.10 from source on 24.04, run the bridge inside a 22.04 container/chroot, or compile the DDS bindings from the C++ `.deb` against Python 3.12.

Treat the **Pi 4 as the supported platform.** If you only have a Pi 5, either source a Pi 4 or scope that device to Phase 1 and treat DDS on it as open-ended work.

---

## 3. Flash the card

1. Install [Raspberry Pi Imager](https://www.raspberrypi.com/software/) on your dev machine.
2. Insert the card. Open Imager.
3. **Choose Device** → your Pi model.
4. **Choose OS** → *Other general-purpose OS* → *Ubuntu* → **Ubuntu Server 22.04.x LTS (64-bit)**.
5. **Choose Storage** → your card. Double-check — this erases it.
6. **Click the gear icon (or `Ctrl+Shift+X`) *before* writing** — this is what makes headless setup work:
   - **Set hostname:** `roverhub-pi`
   - **Enable SSH** → *Use password authentication*
   - **Set username and password** — note them; `rover` keeps things consistent with the Jetson
   - **Configure wireless LAN** — your normal WiFi, for internet during install. (The robot's wired link is separate and comes later.)
   - **Set locale/timezone**
7. **Write**, wait for verify, then move the card to the Pi and power on.

First boot takes a couple of minutes (it resizes the filesystem and may reboot itself).

---

## 4. First contact and the critical version check

### 4.1 Finding the Pi's IP

⚠️ **Do not rely on `roverhub-pi.local`.** Ubuntu **Server** does not install `avahi-daemon`, so the Pi does not advertise mDNS at all — `.local` will fail with "no such host" no matter what your dev machine supports. (Ubuntu Desktop does ship it, which is why this trips people.) You can add it later once you're in: `sudo apt install -y avahi-daemon`.

Find the address instead, in this order:

**1. Your router's DHCP client list** — most reliable. Look for hostname `roverhub-pi`.

**2. Scan by MAC address.** Raspberry Pi Foundation OUIs are distinctive, so this works even if the hostname didn't register. From any Linux host on the same subnet (your Jetson works):
```bash
sudo nmap -sn 10.0.12.0/24 | grep -iB2 -E 'raspberry|dc:a6:32|e4:5f:01|b8:27:eb'
```
Pi 4 MACs start `DC:A6:32` or `E4:5F:01`. Substitute your own subnet.

**3. If it appears nowhere, it isn't on the network** — see §4.2 before assuming a lookup problem.

Then:
```bash
ssh rover@<pi-ip>
```

### 4.2 If the Pi never joins the network

Almost always the WiFi config from Imager didn't take. You can verify and fix this **without a monitor** — the config lives in plain text on the card's boot partition:

1. Power off the Pi, put the microSD back in your dev machine.
2. The FAT32 boot partition mounts (Windows shows it as a drive; the other partition is ext4 and won't).
3. Inspect these cloud-init files:
   - **`network-config`** — the WiFi SSID and password. Check for typos, and that the SSID is quoted correctly.
   - **`user-data`** — username, hostname, SSH enablement.

   Both are editable in a text editor. Save, eject, retry.

Other real causes, in rough order of likelihood:

- **Still booting.** First boot resizes the filesystem and can reboot itself — allow 2–3 minutes before concluding anything.
- **Band/security mismatch.** Pi 4 handles 2.4 and 5 GHz, but **WPA3-only** networks are a common failure with 22.04's `wpa_supplicant`. If your AP is WPA3-only, switch it to WPA2/WPA3-mixed, or use the wired fallback below.
- **Hidden SSID** — needs extra `network-config` options; simplest to test against a non-hidden network first.
- **Under-powered supply** — can cause the WiFi radio to fail to initialise while the board otherwise appears to boot.

### 4.2a Once the Pi is on WiFi: keep it awake

On 2026-11-18 the Jetson's WiFi stalled for up to 17 s at a time while staying
connected, because its radio's power saving was on — enough to drop the bridge's
MQTT and fire the cloud-loss policy (root repo
`docs/audit/2026-11-18-jetson-wifi-stalls.md`). **The Pi has not been checked
for this.** Its radio is Broadcom (`brcmfmac`), not the Jetson's Realtek, so the
Jetson's `deploy/rtl8822ce.conf` does not apply; only the ordinary power-save
layer does, and Broadcom radios often ship with it **on**.

After §5 (the check needs passwordless SSH), run from your dev machine:

```bash
EDGE_HOST=<pi-ip> roverhub-edge/scripts/check_wifi_power.sh
```

It must end `VERDICT: the WiFi is kept awake ...`. If it reports
`power save (iw/NM) ON`, turn it off and make that survive a reboot — how depends
on what manages the Pi's WiFi (NetworkManager on some images, netplan with
systemd-networkd on Ubuntu Server), and **this procedure has not yet been worked
out on the Pi**: write it into this section when it is. `preflight.sh` runs the
same check on both devices, so a Pi left dozing shows up there.

### 4.3 Wired fallback — bypasses WiFi entirely

The most dependable way in, and it needs no router, no WiFi, and no monitor. Connect the Pi directly to your dev PC by Ethernet, then give both ends a static address on an isolated subnet:

```powershell
# On the dev PC (Administrator PowerShell). Use a subnet that isn't 192.168.5.x
# -- that one is reserved for the robot link (§7).
New-NetIPAddress -InterfaceAlias "이더넷" -IPAddress 192.168.9.1 -PrefixLength 24
```

The Pi won't have an address on that link yet, so this only helps if you also set one in `network-config` (§4.2) — add a static `ethernets` entry for `192.168.9.2/24`. Once that's in place, `ssh rover@192.168.9.2` works with nothing else on the network.

**Simplest of all if you have one:** borrow any HDMI monitor and USB keyboard for sixty seconds, log in locally, and run `ip -br addr show`. Worth doing rather than spending an hour on discovery — the guide is headless by design, not by necessity.

**Verify the image before installing anything** — this is the last cheap moment to catch a wrong flash:

```bash
uname -m            # MUST be: aarch64
python3 --version   # MUST be: 3.10.x
cat /etc/os-release | head -2
```

If `uname -m` says `armv7l` you flashed 32-bit. If Python is 3.11/3.12/3.9 you flashed the wrong distro or release. Either way: reflash now (§3) rather than continuing.

---

## 5. Passwordless SSH from your dev machine

Lets you drive the Pi from your dev box (and lets tooling reach it) without retyping a password.

In a **regular PowerShell window on your dev machine** — not Git Bash, and not through an agent/tool session:

```powershell
# Reuse your existing key if you have one (you already made one for the Jetson)
if (-not (Test-Path "$env:USERPROFILE\.ssh\id_ed25519.pub")) {
    ssh-keygen -t ed25519 -f "$env:USERPROFILE\.ssh\id_ed25519" -N '""' -C "roverhub-dev-pc"
}
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh rover@<pi-ip> "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 700 ~/.ssh && chmod 600 ~/.ssh/authorized_keys"
```

Verify — `BatchMode=yes` disables password fallback, so this only passes if key auth genuinely works:

```powershell
ssh -o BatchMode=yes rover@<pi-ip> "echo key-ok && hostname"
```

Why PowerShell specifically: in Git Bash, `type` isn't a file-reading command and Windows backslash paths break, so the key never gets piped and the password prompt that follows fails confusingly. Background and more detail: [`07-edge-ssh-and-sync.md`](07-edge-ssh-and-sync.md).

---

## 6. System packages

```bash
# Use DEBIAN_FRONTEND=noninteractive to skip the two dialogs a fresh image
# reliably throws ("Pending kernel upgrade" and "Daemons using outdated
# libraries"). See the warning below if you run the interactive version.
sudo apt update && sudo DEBIAN_FRONTEND=noninteractive apt upgrade -y

# git          -- for the two clones in section 8
# python3.10-venv -- REQUIRED and absent from the base image. Without it,
#                 `python3 -m venv` fails with "ensurepip is not available".
# python3-pip  -- optional; the venv gets its own pip via ensurepip. Handy
#                 for system-level pip use.
sudo apt install -y git python3.10-venv python3-pip

# Native libraries the compiled DDS wheel links against at RUNTIME.
# Neither the .deb nor pip pulls these in, and omitting them doesn't fail at
# install time -- it fails at the first `import dds_middleware_python` with
# "ImportError: libyaml-cpp.so.0.7: cannot open shared object file".
sudo apt install -y libboost-dev libopencv-dev libyaml-cpp-dev

# Useful for the network diagnostics in §7 and troubleshooting in §13
sudo apt install -y nmap iputils-arping tcpdump
```

Verify the venv package took, since it's the one that's mandatory and silently absent otherwise:

```bash
python3 -m venv /tmp/vcheck && echo "venv OK" && rm -rf /tmp/vcheck
```

⚠️ **If you run `apt upgrade` interactively** (without `DEBIAN_FRONTEND=noninteractive`), a fresh image throws two dialogs:

1. **"Pending kernel upgrade"** — informational. Press Enter on `<Ok>`; you'll reboot at the end anyway.
2. **"Daemons using outdated libraries — which services should be restarted?"** — **uncheck `netplan-wpa-wlan0.service`** before accepting (↑/↓ to it, Space to toggle, Tab to `<Ok>`). If you're SSH'd in over WiFi, restarting that service re-associates the link and can drop your session — and a session dropped *mid-apt* leaves `dpkg` partially configured, which is a worse problem than a stale library. The reboot below restarts it cleanly regardless.

Reboot to load the new kernel, then reconfirm the version (the IP may change — it's a DHCP lease):

```bash
sudo reboot
# reconnect after ~30s
uname -r            # expect 5.15.0-1105-raspi or newer
python3 --version   # expect 3.10.x
```

`5.15.0-*-raspi` is the Jammy (22.04) kernel series — a useful secondary confirmation you're on the right image. Ubuntu 24.04 ships 6.8.x.

There is **no** Pi equivalent of the Jetson's `nvpmodel` power-mode step — skip anything you see about `MAXN_SUPER`.

---

## 7. Wired link to the robot

The robot is fixed at `192.168.5.2`. Give the Pi a static address on that subnet.

**IP allocation** — keep to this, collisions are painful to diagnose:

| Host | IP |
|---|---|
| Robot | `.2` (factory-fixed) |
| Jetson | `.10` |
| Windows dev PC (when cabled direct) | `.20` |
| **This Raspberry Pi** | **`.30`** |

Find the wired interface — **don't assume a name**; Ubuntu on Pi uses `eth0` or `end0` depending on release:

```bash
ip link show          # look for the non-loopback wired NIC with LOWER_UP when cabled
```

### 7.1 Use netplan — not `nmcli`

⚠️ **Ubuntu Server uses netplan + systemd-networkd. `nmcli` is not installed and should not be.** This differs from the Jetson, whose JetPack image ships NetworkManager — don't carry the Jetson's `nmcli` commands over ([`01-jetson-wired-network-setup.md`](01-jetson-wired-network-setup.md) is NetworkManager-based and does **not** apply here).

Do **not** `apt install network-manager` to "fix" this. Your WiFi is already working under netplan (cloud-init wrote it from the Imager settings); adding a second network manager invites the two to fight over the same interfaces.

First, see what's already configured — so you don't clobber the working WiFi:

```bash
ls -l /etc/netplan/
sudo cat /etc/netplan/50-cloud-init.yaml     # the WiFi config from Imager
```

Add the robot link as a **separate file**, rather than editing the cloud-init one (which cloud-init can regenerate):

```bash
sudo tee /etc/netplan/99-roverhub-robot-link.yaml >/dev/null <<'EOF'
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: no
      addresses:
        - 192.168.5.30/24
EOF
sudo chmod 600 /etc/netplan/99-roverhub-robot-link.yaml
```

Substitute your actual wired interface name if it isn't `eth0`.

**Note what's deliberately absent: no `gateway4`/`routes`, and no `nameservers`.** This is an isolated point-to-point link to the robot. Giving it a default gateway would hijack routing from `wlan0` and break your SSH session and internet access. The only route this needs is the on-link `192.168.5.0/24` one, which netplan derives from the address itself.

Apply it with `try`, not `apply` — it auto-reverts after 120 seconds if you don't confirm, so a mistake can't lock you out of a remote machine:

```bash
sudo netplan try
# press Enter to accept when it looks right, or wait for the automatic revert
```

Once you're confident: `sudo netplan apply`.

**Verify — all three must pass:**

```bash
ip -br addr show                  # expect 192.168.5.30/24 on the wired NIC
ip route get 192.168.5.2          # MUST be direct: "dev <nic> src 192.168.5.30", NO "via"
ping -c 3 192.168.5.2             # expect sub-millisecond replies
```

That `ip route get` check matters more than it looks: a route showing `via <gateway>` means traffic is leaving through your default route (WiFi) instead of the cable. DDS silently binds to the wrong interface in that case and receives nothing.

Keep WiFi connected too — it carries the cloud/MQTT uplink and your SSH access.

---

## 8. Get the code

Two clones. `shared/` is its own repo as of 2026-08-11
(`github.com/dgholmes/roverhub-shared`), so you get **only** the wire-contract
package — not the PRD, architecture docs and images that came with cloning the
root repo, and no `scp` as in older revisions of the Jetson guide:

```bash
# Edge repo -- the bridge itself. Private, like all five repos: this device needs
# its OWN GitHub key first (set up below), or the clone fails with
# "fatal: could not read Username for 'https://github.com'" -- a permissions
# error that reads like a network fault. SSH URL, not HTTPS.
git clone git@github.com:dgholmes/roverhub-edge.git ~/roverhub/roverhub-edge

# The vendored Dobot SDK is a submodule -- without this you get an empty directory
cd ~/roverhub/roverhub-edge
git submodule update --init --recursive
ls vendor/dobot_quad_sdk/dist/    # must list .whl and .deb files

# The wire-contract schemas, as a sibling so the relative editable install resolves.
# SSH URL, not HTTPS -- see the note below.
git clone git@github.com:dgholmes/roverhub-shared.git ~/roverhub/shared
```

That gives `~/roverhub/` as the project folder holding both:

```
~/roverhub/
├── shared/            <- wire-contract schemas (own repo)
└── roverhub-edge/     <- the bridge (own repo, with the vendored SDK submodule)
```

**This is the standard layout across every environment** — the dev machine, the
Jetson, and this Pi all use it. Keeping them identical means paths in these guides
work everywhere, `check_edge_sync.sh` needs no overrides (its defaults assume
exactly this), and there's one mental model rather than one per device.

`~/roverhub/` itself is just a plain directory — not a checkout of anything. It used
to be a clone of the root repo back when `shared/` lived inside it; that's no longer
the case.

<details id="nested-layout">
<summary>⚠️ Is your <code>~/roverhub</code> a clone of the root repo? Then read this.</summary>

Before 2026-08-11, `shared/` lived inside the root `roverhub` repo, so an earlier
revision of this guide had you **clone that repo** to obtain it — leaving
`~/roverhub` as a git checkout rather than a plain directory.

If that's your device, **`git pull` there will delete `shared/`.** The extraction
commit removes those 23 files from that repo's tracking, so pulling it removes them
from your working tree — and the breakage then surfaces as a failed schema install
with no obvious connection to the pull.

Fix it in this order — pull first so the stale copy is cleared, then clone the real
repo into its place:

```bash
cd ~/roverhub
git pull                                                        # removes the stale shared/
git clone git@github.com:dgholmes/roverhub-shared.git shared     # replace it properly
```

`shared/` is gitignored by the root repo now, so a clone sitting there is exactly how
the dev machine is arranged, and future pulls leave it alone.

Check which you have with `ls -d ~/roverhub/.git` — no such file means it's already
a plain directory and none of this applies.
</details>

⚠️ **`roverhub-shared` is private, so use the SSH URL — not HTTPS.** This catches
people out because the two URL forms use entirely different authentication:

| URL form | Authenticates with | Uses your SSH key? |
|---|---|---|
| `https://github.com/...` | username + **token** | ❌ never |
| `git@github.com:...` | **SSH key** | ✅ |

So an HTTPS clone prompts for credentials *even if you've added an SSH key*, and a
plain GitHub password is rejected (removed for git in 2021) — surfacing as a
misleading `403 Write access to repository not granted` when you're only reading.

Set the key up on the **device** (a key on your dev machine is a different key):

```bash
ssh-keygen -t ed25519 -C "roverhub-pi"     # Enter through the prompts
cat ~/.ssh/id_ed25519.pub                   # add this at GitHub
ssh -T git@github.com                       # verify -- "Hi <user>! ...successfully
                                            # authenticated" IS success
```

This is the **device → GitHub** key, distinct from the dev-machine → device key
earlier in this guide. Both failure modes and the deploy-key caveat are collected
in [`07-edge-ssh-and-sync.md`](07-edge-ssh-and-sync.md) §1.5.

Add it either as an account key (**Settings → SSH and GPG keys**) or — better for a
deployed device — as a **read-only deploy key** (repo → **Settings → Deploy keys**),
which limits exposure if the SD card is lost. Note a deploy key is per-repo, so a
device that clones both `roverhub-edge` and `roverhub-shared` needs one on each.

⚠️ **`roverhub-edge` is private too.** An earlier revision of this guide said it was
public and that its clone needed no credentials. That was true once and is not now
— verified 2026-08-12, all five repos return `401` to an unauthenticated
`info/refs` request. Consequences:

- Both clones need credentials, not just `shared/`.
- Without them you get `fatal: could not read Username for 'https://github.com'`,
  which reads like a network fault. It isn't — GitHub is reachable, it wants auth.
- Use **SSH remotes**, not HTTPS. HTTPS on a private repo will prompt for a
  username, and a non-interactive `git pull` (anything scripted, including
  `update_edge.sh`) fails outright rather than prompting.

The Jetson was the cautionary example: until 2026-08-13 it had no key and HTTPS
remotes, so it could not `git pull`, and until 2026-09-22 its `shared/` was a stale
`scp`'d copy from before the extraction. Both are fixed now. Don't provision a new
device that way.

<details>
<summary>Alternative: install the schemas without any clone</summary>

If you'd rather not have a `shared/` checkout on the device at all, pip can build
it straight from the repo — nothing is left on disk, and it's pinnable:

```bash
# ssh:// form, so it uses the device's SSH key rather than prompting for a token
pip install "roverhub-shared @ git+ssh://git@github.com/dgholmes/roverhub-shared.git@<tag-or-sha>"
```

Note `git+ssh://git@github.com/` — with a **slash** after the host, not the colon
used in a plain `git clone` URL. pip needs a real URL here, and `git+https://`
would prompt for a token mid-install (which is what produces that confusing
`403 ... did not run successfully` traceback from pip's internal `git clone`).

Trade-off: not editable, so updating means re-running the install rather than a
`git pull`. On a deployed device that's arguably preferable — editing schemas
on-device is exactly the drift `check_edge_sync.sh` flags as most serious.
</details>

Updating later is `git pull` in each. `check_edge_sync.sh` asks the venv's
interpreter where `shared.schemas` actually resolves, so it verifies correctly
whichever of these methods you used.

---

## 9. If the Jetson is also wired to the robot

The robot has **one** Ethernet port, so two wired devices need an unmanaged switch:

```
Robot .2 ── switch ──┬── Jetson .10
                     └── Pi .30
```

**Use an unmanaged switch.** They flood multicast, which DDS's SPDP discovery (`239.255.0.1:7400`) depends on. A *managed* switch with IGMP snooping enabled and no multicast router present can silently prune that traffic — reproducing exactly the "discovery visible, zero data" symptom that took a full investigation to diagnose (`docs/audit/2026-07-31-real-hardware-network-blocker-report.md`). If you must use a managed switch and DDS goes quiet, disable IGMP snooping on that VLAN first.

⚠️ **Do not run both bridges at once yet** — see [`09-multi-device-operation.md`](09-multi-device-operation.md) §1. Stop the Jetson's bridge before §11 below:

```bash
ssh rover@10.0.12.116 "pkill -f 'python main.py'"
```

---

## 10. Python environment and dependencies

```bash
cd ~/roverhub/roverhub-edge/robot_bridge
python3 -m venv .venv
source .venv/bin/activate

pip install --upgrade pip
pip install -r requirements.txt
pip install -e ../vendor/dobot_quad_sdk/high_level/python   # gRPC client (dobot_quad)
pip install -e ~/roverhub/shared                                     # wire-contract schemas
```

**Note the absolute `~/roverhub/shared` rather than a relative `../../shared`.**
Both resolve to the same place in the standard layout, but the absolute form states
where the schemas are instead of depending on the two clones' relative positions. A
device assembled from mixed instructions gets a path that doesn't exist, and pip
reports that as `ERROR: ../../shared is not a valid editable requirement` — which
reads like a malformed argument rather than a missing directory.

If your schemas are elsewhere, substitute that path; anything pip can resolve to a
directory containing `pyproject.toml` works. And don't relocate directories after
installing — a venv's editable-install finder records **absolute** paths, so moving
either directory afterwards silently breaks the import and needs a reinstall.

Confirm both imports resolve before continuing:

```bash
python3 -c "from dobot_quad import RobotClient; print('grpc client ok')"
python3 -c "from shared.schemas.version import SCHEMA_VERSION; print('schemas ok', SCHEMA_VERSION)"
```

---

## 11. Phase 1 — prove gRPC works, with DDS deliberately off

Testing the two SDK layers separately means a failure in one can't be mistaken for the other.

Create `~/roverhub/roverhub-edge/robot_bridge/.env`:

```bash
cat > ~/roverhub/roverhub-edge/robot_bridge/.env <<'EOF'
ROBOT_IP=192.168.5.2:50051
CLOUD_MQTT_URL=mqtt://<your-broker-host>:1883
BRIDGE_ID=bridge-pi-01
SITE_ID=site-dev
ROBOT_ID=rover-pi

# gRPC carries no battery field, so with DDS off the battery is UNKNOWN and
# everything but the always-allowed tier (E-Stop, release, sit/safe stop,
# lights, speech, snapshot) is refused REJECTED_BATTERY_UNKNOWN. Remove this
# once DDS is on and real battery values are arriving (guide 06, "The battery
# gate: three tiers"; the drive-home floor is SAFETY_DRIVE_FLOOR_BATTERY_PCT,
# default 5).
SAFETY_MIN_BATTERY_PCT=0

# Phase 1: DDS off.
LOW_LEVEL_DDS_ENABLED=false
EOF
```

`BRIDGE_ID=bridge-pi-01` distinguishes this device from the Jetson's `bridge-jetson-01`. Leave `ROBOT_ID` as-is for now — see guide 09 before changing it.

**Raw SDK check first** (fewest moving parts — isolates "robot reachable" from "bridge works"):

```bash
cd ~/roverhub/roverhub-edge/robot_bridge && source .venv/bin/activate
python3 -c "from dobot_quad import RobotClient; print(RobotClient('192.168.5.2:50051').get_current_state_name())"
```

Expect a real FSM state, e.g. `BALANCE_STAND`. If this hangs or errors, stop and work through [`02-vendor-high-level-examples-testing-guide.md`](02-vendor-high-level-examples-testing-guide.md) §4 — don't proceed.

⚠️ **From here the robot can move.** Flat open ground, area clear of people, Ctrl+C within reach, and know where `kill_robot.py` is (§13).

**Then the bridge itself:**

```bash
python main.py
```

Expect:
```
INFO:robot_bridge.main:low_level_enabled is off -- video and IMU/motor/BMS telemetry will not be available
INFO:robot_bridge.main:robot_bridge started: robot_type=quad bridge_id=bridge-pi-01
```

`robot_type=quad` is meaningful — it's read from the robot over gRPC, so it proves a real round-trip, not just a socket.

Watch the MQTT traffic from another terminal:
```bash
mosquitto_sub -h <broker-host> -t 'roverhub/site-dev/rover-pi/#' -v
```
Expect `heartbeat`, `telemetry`, `state`. In the heartbeat, `sdk_connected: true` is the gRPC health signal (there is no `grpc_connected` field); `dds_connected: false` is correct at this stage.

---

## 12. Phase 2 — enable low-level DDS

Only once Phase 1 is clean. Ctrl+C the bridge first.

**Install the DDS middleware and Python bindings:**

```bash
cd ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/dist
sudo dpkg -i dds-middleware-with-thirdparty_*_arm64.deb   # 0.25.11 at the current SDK pin
export CYCLONEDDS_HOME="/usr/local/"

cd ~/roverhub/roverhub-edge/robot_bridge && source .venv/bin/activate
pip install ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/dist/dds_middleware_python-*-linux_$(uname -m).whl
python3 -c "import dds_middleware_python; print('dds bindings ok')"
```

`linux_$(uname -m)` is deliberate rather than a bare `*.whl` glob: `dist/` ships **both** `aarch64` and `x86_64` wheels, a bare glob matches both, and `pip` aborts the whole command on whichever doesn't fit the platform — even though the correct one would have installed fine.

If that `import` fails with a missing `.so`, you skipped §6's native libraries.

**Generate the DDS config** — detects the NIC by route to the robot, so the Pi's interface name needs no special handling:

```bash
source ~/roverhub/roverhub-edge/scripts/setup_dds_env.sh
echo $CYCLONEDDS_URI      # must print a path, not empty
```

Two things about this that cause most DDS silence:

- **It must be `source`d, not executed.** Running it as `./setup_dds_env.sh` starts a child process whose `export` vanishes when it exits — your shell gets nothing. See [`../knowledge/shell-environment-cheatsheet.md`](../knowledge/shell-environment-cheatsheet.md).
- **Neither `CYCLONEDDS_URI` nor `CYCLONEDDS_HOME` survives a new terminal.** They're plain shell exports. If DDS worked a minute ago and now can't find its config, `echo $CYCLONEDDS_URI` first. Add both to `~/.bashrc` or a systemd `Environment=` line for persistence.

**Prove DDS reception with a vendored example before touching the bridge** — read-only, zero risk:

```bash
cd ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/low_level/python
python3 e4_imu_state_sub.py
```

Let it run **15–30 seconds** — discovery isn't instant, and killing it early gives no error *and* no data, which is ambiguous rather than a result. Success looks like:

```
Received LowerState #482
IMU State:
  Quaternion: [0.99990, 0.00344, -0.00679, 0.01137]
  Gyroscope (rad/s): [0.00513, 0.00104, 0.00194]
  Accelerometer (m/s²): [0.11630, 0.06792, 9.86538]
  RPY (roll, pitch, yaw in rad): [0.00673, -0.01365, 0.02269]
```

**Sanity-check the numbers, don't just check something printed:** accelerometer ≈9.8 is gravity (robot upright, stationary), near-zero gyroscope confirms it wasn't moving, near-identity quaternion confirms level orientation. Implausible values deserve the same suspicion as no data.

Ctrl+C may end with `EntityDelegate::prevent_callbacks(): Assertion 'false' failed / Aborted (core dumped)`. That's a **known cosmetic shutdown bug** in the vendored C++ binding, occurring *after* data was correctly received — see `docs/08-low-level-sdk.md` §7. Don't mistake the core dump for a failed run.

**Then enable it in the bridge:**

```bash
cd ~/roverhub/roverhub-edge/robot_bridge
sed -i 's|^LOW_LEVEL_DDS_ENABLED=.*|LOW_LEVEL_DDS_ENABLED=true|' .env
python main.py
```

Expect: `low-level DDS features started: video on http://0.0.0.0:8090/video/{front,back}, lower_state telemetry at 5.0Hz`. Then check:

```bash
curl -sI http://<pi-ip>:8090/video/front      # expect 200, multipart/x-mixed-replace
mosquitto_sub -h <broker-host> -t 'roverhub/site-dev/rover-pi/lower_state' -v
```

`dds_connected` in the heartbeat flips to `true` once the first real `rt/lower/state` message arrives. With real battery data now flowing, drop the `SAFETY_MIN_BATTERY_PCT=0` override so the safety check does its job.

The battery gate then works in three tiers. Commands that make the robot safe,
or move nothing, are allowed at any reading. Taking control and driving home
are allowed down to `SAFETY_DRIVE_FLOOR_BATTERY_PCT` (default 5,
`REJECTED_BATTERY_CRITICAL` below it). New work, such as missions, walks and
gestures, is refused below `SAFETY_MIN_BATTERY_PCT` (`REJECTED_LOW_BATTERY`). A
missing reading is `REJECTED_BATTERY_UNKNOWN` for tiers 2 and 3. A mission
running when the battery crosses the threshold ends `lowBattery` (or
`batteryUnknown` if the reading is lost) and lies the robot down in `ready`. A
release never stands a robot up when its battery is below the floor or unknown.
Full table:
[guide 06, "The battery gate: three tiers"](06-jetson-deployment-testing-guide.md).

Video note: the MJPEG relay works fine on a Pi — it relays frames the robot already JPEG-compressed and does no encoding. Only the future R1 GStreamer+NVENC path is Jetson-specific (the Pi has no NVENC).

---

## 13. Verify from your dev machine — and how to update it later

Because this device uses the standard layout, only the host needs specifying — the
scripts' path defaults already match.

**To check** whether the device matches your working copy:

```bash
EDGE_HOST=<pi-ip> EDGE_USER=rover roverhub-edge/scripts/check_edge_sync.sh
```

**To update it** — this is the way, rather than driving `git`/`scp` by hand:

```bash
EDGE_HOST=<pi-ip> roverhub-edge/scripts/update_edge.sh              # deploy
EDGE_HOST=<pi-ip> DRY_RUN=1 roverhub-edge/scripts/update_edge.sh    # rehearse first
```

It pulls both repos, updates the SDK submodule, clears stale `__pycache__`, runs
the bridge's test suite **on the device**, and finishes by re-running
`check_edge_sync.sh`. It refuses to start if local commits aren't pushed, because
the device pulls from GitHub and not from your disk. Full rationale for each guard:
guide 07 §2.4.

It deliberately **never restarts the bridge** — that drops control of a physical
robot. It prints the restart commands instead, including
`source scripts/setup_dds_env.sh`, since `CYCLONEDDS_URI` is not read from `.env`
and a bridge started without it runs cleanly while receiving no DDS data at all.

Expect `In sync.` A `WARN` about local uncommitted files is normal; `DRIFT` on **edge-side edits** is the one to take seriously — it means files were changed directly on the Pi and exist nowhere else.

If you did put things elsewhere, override `EDGE_PATH` and `EDGE_SHARED_PATH`. The latter is only a fallback though: the script asks the device venv's interpreter where `shared.schemas` actually resolves, so it verifies correctly whether the schemas were cloned, installed from the git URL, or (on the Jetson) `scp`'d.

Also confirm the SDK pin matches upstream:
```bash
ssh rover@<pi-ip> "~/roverhub/roverhub-edge/scripts/check_sdk_update.sh"
```

**If something needs a hard stop:** `kill_robot.py` terminates the robot's controller (not a recoverable E-stop — the controller needs restarting afterward):
```bash
cd ~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/high_level/python
python3 examples/kill_robot.py 192.168.5.2:50051
```

---

## 14. Troubleshooting

| Symptom | Cause |
|---|---|
| `not a supported wheel on this platform` | Wrong Python — must be exactly 3.10.x. Check `python3 --version`; reflash per §2 if it isn't. |
| `ImportError: libyaml-cpp.so.0.7` | §6's native libraries not installed. |
| `pip install` of the DDS wheel aborts on an arch mismatch | You used a bare `*.whl` glob. Use `linux_$(uname -m)` (§12). |
| `ping 192.168.5.2` fails | Cable not in the robot's port, wrong static IP/subnet, or robot not booted. Re-check §7. |
| `ip route get 192.168.5.2` shows `via <gateway>` | Wired link isn't configured; traffic is going out WiFi. DDS will bind to the wrong NIC and get nothing. |
| gRPC times out on `192.168.5.2:50051` while ping works | **Not** an SDK limitation. On our unit this was a robot-side firewall dropping inbound TCP/UDP except ping/SSH. Work through [`02-…`](02-vendor-high-level-examples-testing-guide.md) §4. |
| DDS runs clean, receives nothing | `echo $CYCLONEDDS_URI` first — empty or stale is the most common cause. Then [`03-…`](03-vendor-low-level-examples-testing-guide.md) §3's tcpdump/UDP-fingerprint sequence. |
| Moves and take-control `REJECTED_BATTERY_UNKNOWN` (E-Stop, sit, lights still work) | No battery reading. With DDS off gRPC has none; set `SAFETY_MIN_BATTERY_PCT=0` (§11). With DDS on, `lower_state` is silent (guide 09 §3.1). |
| Missions/walks `REJECTED_LOW_BATTERY`, driving still works | As designed: below `SAFETY_MIN_BATTERY_PCT` only new work is refused. Drive home. Under `SAFETY_DRIVE_FLOOR_BATTERY_PCT` driving fails `REJECTED_BATTERY_CRITICAL`; sit or safe-stop instead. |
| `low_level_enabled is off` despite `.env` | Must be the literal `true`. Also check no real shell env var of that name is set — real env vars beat `.env`. |
| Random network/USB dropouts | Under-powered supply. Use the official Pi PSU. |
| Commands acked `COMPLETED` but robot doesn't move | If the Jetson's bridge is also running, both consumed the command — see [`09-…`](09-multi-device-operation.md) §1. |

---

## 15. Pi-specific status

### ✅ Confirmed working on real hardware, 2026-09-22

This section previously read *"Pi compatibility is inferred, not previously verified … no Pi had actually run it"* and asked whoever got there first to record the outcome. **It works.** Measured on `roverhub-pi` (Pi 4, Ubuntu Server 22.04.5, aarch64, Python 3.10):

| Check | Result |
|---|---|
| Vendored `.whl` / `.deb` | Install and import cleanly — no Tegra/CUDA/NVENC dependency, as reasoned |
| `robot_bridge` test suite **on the device** | **383 passed** |
| gRPC to the robot | `192.168.5.30` ↔ `192.168.5.2`, 0.26 ms |
| Low-level DDS | `LOW_LEVEL_DDS_ENABLED=true`, IMU/motor/**BMS battery** all flowing (real 72–78%) |
| Cameras (E1) | Both serving — `/video/front` ~5 MB per 5 s |
| Heartbeat to cloud | `sdk_connected` / `dds_connected` / `cloud_connected` all true |

So the `docs/08-low-level-sdk.md` §5.3 C++ fallback is **not** needed; the Python wheel path is confirmed on both platforms.

### What the Pi is actually for

**A backup, and a second device for exercising multi-device behaviour** — not a deployment target. The Jetson is the intended production host and the one that will carry ROS 2, SLAM and the lidar. Read that before optimising anything here: the Pi's job is to be a *second* bridge so duplicate-command hazards, per-device config drift and `update_edge.sh`'s two-provisioning paths get exercised for real. See [`09-multi-device-operation.md`](09-multi-device-operation.md).

### ⚠️ The one measured limit, and why it doesn't block that role

Both devices ingest the **same ~2.4 MB/s at ~2000 packets/s** of DDS from the robot. That traffic is handled almost entirely by CycloneDDS's `recvUC` thread, which is **single-threaded** — so total core count does not help it:

| | Cores | Bridge CPU | Headroom on `recvUC` |
|---|---|---|---|
| Jetson (Cortex-A78AE) | 6 | ~47% of one core | comfortable |
| Pi 4 (Cortex-A72) | 4 | **~83% of one core** | **~17%** |

Identical work, older core. The Pi is fine for its stated role, but it is the device that saturates first — and the robot's camera is 1080p with **robot-side adaptive downscaling**, so if network conditions improve and frames get larger, the Pi is where DDS packet loss appears. Do not plan ROS 2 + SLAM + a lidar driver on top of this.

If you ever need the margin: dropping the unused back camera roughly halves the camera share. Turning `LOW_LEVEL_DDS_ENABLED` off removes nearly all of it but costs camera, IMU, motor state **and** BMS battery — and battery is load-bearing now that `SAFETY_MIN_BATTERY_PCT=15` is active, so that is no longer a free switch.

Differences from the Jetson worth knowing:

| | Jetson | Pi 4 |
|---|---|---|
| Power mode | `nvpmodel` / `MAXN_SUPER` | none — skip |
| Video encoding | NVENC available (future R1 path) | none — MJPEG relay only |
| Ignorable interfaces | `l4tbr0`, `can0`, `usb0/1`, `docker0` | `docker0` only |
| Wired NIC name | `enP8p1s0` (observed) | `eth0` / `end0` — route detection handles it |
| OS | JetPack 6 (Ubuntu 22.04 based) | Ubuntu Server 22.04 LTS 64-bit |
| Python | 3.10 (JetPack 6 default) | 3.10 (22.04 default) |

Both platforms land on Python 3.10, which is why one `cp310` wheel serves both.
