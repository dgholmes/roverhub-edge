# Edge Device SSH Access, Code Sync, and SDK Updates

Purpose: three operational things you need repeatedly once an edge device is
deployed, and which are easy to get subtly wrong:

1. **Passwordless SSH** to the edge device — so commands can be run against it
   directly (including by tooling/agents) without retyping a password.
2. **Verifying the edge device is running the same code as your dev machine** —
   there are three separate things that can drift, and git only tracks two.
3. **Checking for and applying Dobot SDK updates** safely.

Prerequisite: the device is already set up per
[`06-jetson-deployment-testing-guide.md`](06-jetson-deployment-testing-guide.md).

Throughout, the edge device is the **Jetson** at `rover@10.0.12.116`. Substitute
your own. ⚠️ Don't confuse this with the **robot** at `192.168.5.2` — that's a
separate machine with separate (vendor-set, currently unknown to us) credentials;
see `02-vendor-high-level-examples-testing-guide.md` §4.4.

---

## 1. Passwordless SSH to the edge device

### 1.1 Generate a key (once per dev machine)

```powershell
# PowerShell. Skips generation if you already have a key.
if (-not (Test-Path "$env:USERPROFILE\.ssh\id_ed25519.pub")) {
    ssh-keygen -t ed25519 -f "$env:USERPROFILE\.ssh\id_ed25519" -N '""' -C "roverhub-dev-pc"
}
Get-Content "$env:USERPROFILE\.ssh\id_ed25519.pub"
```

`-N '""'` sets an empty passphrase. That's a deliberate tradeoff: it's what lets
tooling connect unattended. Acceptable for a lab/site device on a private
network; for anything internet-exposed, use a passphrase plus `ssh-agent`.

### 1.2 Install the key on the edge device (once per device)

Run this in a **regular PowerShell window**, and type the `rover` password when
prompted — this is the last time you'll need it:

```powershell
type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh rover@10.0.12.116 "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 700 ~/.ssh && chmod 600 ~/.ssh/authorized_keys"
```

Two real gotchas, both hit during the original setup:

- **Use PowerShell, not Git Bash, for this command.** In Git Bash `type` isn't a
  file-reading command and Windows backslash paths break, producing
  `type: C:Usersuser_.sshid_ed25519.pub: not found` — and the key never gets
  piped, so the password prompt that follows fails confusingly. The Git Bash
  equivalent is `cat ~/.ssh/id_ed25519.pub | ssh ...`.
- **Run it in your own terminal**, not through an agent/tool session. Those may
  not provide a real interactive prompt for the password, giving repeated
  `Permission denied` that looks like a wrong password.

### 1.3 Verify

```powershell
ssh -o BatchMode=yes rover@10.0.12.116 "echo key-ok && hostname"
```

`BatchMode=yes` disables password prompts entirely, so this **only** passes if
key auth genuinely works — a plain `ssh` could still be silently falling back to
a password. Expect:

```
key-ok
ubuntu
```

### 1.4 What this unlocks

Any read-only inspection without touching the device physically:

```powershell
ssh -o BatchMode=yes rover@10.0.12.116 "cat ~/roverhub/roverhub-edge/robot_bridge/.env"
ssh -o BatchMode=yes rover@10.0.12.116 "ip -br addr show"
ssh -o BatchMode=yes rover@10.0.12.116 "pgrep -af 'python main.py'"
ssh -o BatchMode=yes rover@10.0.12.116 "systemctl --user status roverhub-bridge"   # once a unit exists
```

And file transfer both ways (`-O` forces the legacy SCP protocol, which Windows'
`scp.exe` needs when the remote directory may not exist yet):

```powershell
# Pull captured camera frames / logs back off a device
scp -O -r rover@10.0.12.116:~/roverhub/roverhub-edge/vendor/dobot_quad_sdk/low_level/python/rgb_images "$env:USERPROFILE\Downloads\"

# Updating shared/ on a device provisioned before shared/ was extracted into its
# own repo (the Jetson). On devices cloned per guide 08 section 8, use `git pull`
# instead -- see section 1.5 and section 2.1.
scp -O -r "<abs-path>\shared" rover@10.0.12.116:~/roverhub/shared
```

---

## 1.5 GitHub access *from* the device — a second, separate key

⚠️ **Section 1 is not this.** Section 1 sets up **dev machine → device** SSH, so
you can reach the Pi/Jetson. This is **device → GitHub**, so the device can
`git pull`. They are different keys on different machines, and having one working
tells you nothing about the other. Conflating them is why a device can be fully
reachable over SSH and still be unable to fetch a single commit.

Everything in section 2 depends on this, including `update_edge.sh`.

**All five repos are private** (verified 2026-08-12 — every one returns `401` to an
unauthenticated `info/refs` request). `roverhub-edge` was public once and older
revisions of these guides said so; don't rely on it. So:

- **Use SSH remotes, not HTTPS.** HTTPS on a private repo prompts for a username.
  Interactively you can type a PAT and it works — which is misleading, because any
  *scripted* pull (`update_edge.sh`, cron, a systemd unit) is non-interactive and
  fails outright with `fatal: could not read Username for 'https://github.com'`.
  That error reads like a network fault; it is purely auth.
- **Generate the key on the device**, then authorise it on GitHub:

```bash
ssh rover@<device> 'ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519 <<< y; \
  cat ~/.ssh/id_ed25519.pub'
# Add the printed key at github.com/settings/keys (account-wide), or as a
# read-only DEPLOY key on the repo (repo -> Settings -> Deploy keys), which
# limits exposure if the SD card or eMMC is lost.
```

- Then point the remotes at SSH and verify:

```bash
ssh rover@<device> 'cd ~/roverhub/roverhub-edge && \
  git remote set-url origin git@github.com:dgholmes/roverhub-edge.git'
ssh rover@<device> 'ssh -T git@github.com'   # "Hi <user>! ...authenticated" IS success
```

⚠️ **A deploy key is per-repo.** A device that clones both `roverhub-edge` and
`roverhub-shared` needs one on each — a single deploy key cannot be reused across
repositories. An account-wide key covers both.

**Two failure modes worth recognising:**

| Symptom | Meaning |
|---|---|
| `could not read Username for 'https://github.com'` | Remote is still HTTPS. Switch it to SSH. |
| `git@github.com: Permission denied (publickey).` | Remote is SSH and a key exists, but GitHub doesn't know it — the public key was never added, or was added as a deploy key on a different repo. |

Per-device status as of 2026-08-12: the **Pi** is fully set up. The **Jetson** has a
key and an SSH remote but the key is not yet authorised on GitHub, so it cannot
pull; use `scp` until it is.

## 1.6 Copy a survey's raw recording to this PC

Each survey's raw recording is copied to the server by the bridge, and the
console downloads it from there (guide 17, "Raw recordings on the server").
To copy one straight from the device instead -- the server has no copy, or
you are on the robot's LAN with no cloud:

```bash
scripts/pull_recording.sh <survey id> [dest]                    # rover@10.0.12.116
EDGE_HOST=rover@<pi address> scripts/pull_recording.sh <survey id> ~/recordings
```

It copies `bag/`, `cameras/`, `map.pcd` and `survey.json` (whichever are
there) into `[dest]/<survey id>/`. With rsync on both ends a cut copy
resumes when you run it again (`--partial`); otherwise `scp -r` copies it
whole. Read-only on the device. In Git Bash on Windows, which has no rsync,
it falls back to scp.

---

## 2. Keeping the edge device in sync with this repo

### 2.1 Why this needs a tool

Three things must match between your dev machine and the edge device:

| What | Reaches the device by |
|---|---|
| `roverhub-edge/` bridge code | `git pull` (own remote) |
| `vendor/dobot_quad_sdk` pin | `git submodule update` |
| `shared/schemas/` | `git pull` **if** the device was provisioned by clone; `scp` on older devices — see below |

**`shared/schemas/` is the row to watch, and how risky it is depends on how the
device was provisioned.** It lives in the root repo, which *now* has a remote
(`github.com/dgholmes/roverhub`), so a device set up per
[`08-raspberry-pi-deployment.md`](08-raspberry-pi-deployment.md) §8 gets it by
`git clone` and updates it by `git pull` like everything else.

Devices provisioned **before** that remote existed — including **the Jetson** —
have an `scp`'d copy that no `git pull` will ever update. On those, a schema
field added here but not re-copied produces a wire-format mismatch that presents
as a *data* bug (missing/None fields, validation errors) with nothing pointing at
deployment as the cause.

Hence the hash check below: on a cloned device it's belt-and-braces, but on an
`scp`'d one it's the only thing that will tell you. It also catches a `shared/`
that was hand-edited directly on any device.

Since 2026-08-05 there's a second, independent detector at **run** time: the
bridge stamps `SCHEMA_VERSION` into its registration handshake and the backend
logs loudly on mismatch (`shared/schemas/version.py`).

### 2.2 Run the check

```bash
roverhub-edge/scripts/check_edge_sync.sh
```

Clean output:

```
  OK       roverhub-edge HEAD       63d2babec47b135d33e2c2df7ff98fda0ce0392f
  OK       SDK submodule pin        cdd1e19eaec8f1e7e5de0ec303fe57db69c90dc3
  OK       edge-side edits          none (device matches its commit)
  WARN     local uncommitted        6 tracked file(s) not yet committed/pushed
  OK       shared/schemas/ hash     2360a45bf957

In sync.
```

Exit code is `0` when in sync, `1` otherwise — so it works in CI or a pre-deploy
hook. Override the target with `EDGE_HOST` / `EDGE_USER` / `EDGE_PATH` /
`EDGE_SHARED_PATH` env vars for a second device.

### 2.3 How to read the results

| Row | Meaning |
|---|---|
| `DRIFT` on **HEAD** or **submodule pin** | The device is running different code than you are. Pull on the device. |
| `DRIFT` on **`shared/schemas/` hash** | The wire contract differs — expect malformed telemetry/command fields. On a device cloned per guide 08 §8: `git -C ~/roverhub pull`. On an `scp`'d device (the Jetson): re-`scp` it. |
| `DRIFT` on **edge-side edits** | ⚠️ The most serious one. Someone edited tracked files *directly on the device*. Those changes exist nowhere else — not in git, not on your machine, not in any backup — and the next `git pull` may overwrite or conflict with them. Inspect (`ssh … "git -C … diff"`) and get them into git before pulling. |
| `WARN` on **local uncommitted** | Informational, not drift. Normal mid-development. Just means the edge can't receive that work until it's committed and pushed. |

### 2.4 Reconciling — use `update_edge.sh`

`check_edge_sync.sh` only *reports* drift. `update_edge.sh` closes it:

```bash
scripts/update_edge.sh                                  # Jetson (defaults)
EDGE_HOST=10.0.12.4 scripts/update_edge.sh             # Raspberry Pi
EDGE_HOST=10.0.12.4 DRY_RUN=1 scripts/update_edge.sh   # show, change nothing
```

It refuses to proceed rather than half-deploying, and every guard corresponds to
a real incident:

| Step | Why it's there |
|---|---|
| Local repos committed **and pushed** | The device pulls from GitHub, not your disk. A deploy "worked" once while the fix sat unpushed — the device was verified running old code with the fix three commits deep in a local branch. |
| Both repos checked | `roverhub-edge` and `shared` are independent repos with separate push cycles. Pushing only the bridge silently leaves the wire contract behind. |
| Aborts on edge-side edits | Tracked files modified on the device exist nowhere else; a pull would destroy them. |
| `__pycache__` cleared | A `.pyc` outlives its source, so after a rename the device keeps importing a module that exists in no repo. |
| full `pytest` **here**, before the device is touched (since 2026-12-13) | ~11 min on the dev machine. On the Jetson the whole suite took 35 min and loaded the live device, so it no longer runs there by default. A failure stops the deploy with the device untouched |
| quick check **on the device** | Every bridge module imported with the device's interpreter (`tools/import_check.py`, ~1 s), plus the tests that touch its installed wheels: the SDK adapter, the DDS reader, the stair detector and camera (158 tests, 28 s on the Jetson). The only check that exercises that device's interpreter, venv and installed wheels. `DEVICE_TESTS=full` runs the whole suite there too; `SKIP_TESTS=1` skips both |
| Reports the running bridge | `main.py` reads config and builds everything at startup, so a running bridge keeps executing old code however much you pull. |
| Re-runs `check_edge_sync.sh` | Independent verification, rather than trusting its own success. |

**It never restarts the bridge.** That drops control of a physical robot — an
operator decision, not a script's. It prints the restart commands instead,
including `source scripts/setup_dds_env.sh`, because `CYCLONEDDS_URI` is not read
from `.env` and a bridge started without it runs cleanly while receiving no DDS
data at all.

`shared/` is handled automatically per device, because provisioning differs and
guessing wrong is a silent no-op:

- **Cloned** (`git@github.com:dgholmes/roverhub-shared.git`) — **both devices as of
  2026-09-22**, and any device provisioned per guide 08 §8. Updated with `git pull`.
- **`scp`'d copy with no git** — how the Jetson was provisioned before `shared/` was
  extracted into its own repo on 2026-08-11. The script copies `*.py` and
  `schemas/*.py` and suggests reprovisioning as a clone. **No device is in this
  state any more**, but the path is kept for a device flashed from an older guide.

  The Jetson's swap to a clone is worth recording, because the diff looked alarming
  and was not: **every schema file differed, in line endings only.** Windows
  `core.autocrlf=true` checks out `*.py` as CRLF while `.gitattributes` forces LF for
  `*.sh` alone, so `scp` had been shipping CRLF Python to the Jetson for months.
  Python does not care, and `check_edge_sync.sh` normalises line endings before
  hashing — which is why its `shared/schemas/` check passed against both a CRLF `scp`
  copy and an LF clone. Verify with `diff --strip-trailing-cr` before assuming a real
  difference.

The script asks the device which it is rather than assuming.

If the SDK submodule pin moved, reinstall its artifacts — see §3.3 and guide 03 §1.
That is deliberately **not** automated: an SDK bump changes robot behaviour.

### 2.5 Surviving a reboot — install the systemd unit

`update_edge.sh` deploys code; it does not make the bridge come back after a
power cycle. That is a separate one-time step per device, and until it is done
the bridge must be started by hand after every reboot.

```bash
roverhub-edge/scripts/install_service.sh                        # Jetson (default host)
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/install_service.sh   # Raspberry Pi
EDGE_HOST=10.0.12.4 DRY_RUN=1 roverhub-edge/scripts/install_service.sh
```

The script refuses to install if `scripts/start_bridge.sh` isn't on the device
yet — the unit hardcodes `/home/rover` paths, and installing something that
silently fails at boot is worse than not installing it. Deploy with
`update_edge.sh` first.

**Where sudo on the device needs a password the script cannot finish.** It has
no terminal to type into, so it stages the unit at `/tmp/` and exits 2. This is
the **Jetson**'s situation; the Pi's sudo is passwordless and completes
unattended. Finish it by hand:

```bash
ssh rover@10.0.12.116
sudo install -m 644 /tmp/roverhub-bridge.service /etc/systemd/system/roverhub-bridge.service
sudo systemctl daemon-reload && sudo systemctl enable --now roverhub-bridge.service
```

Verify:

```bash
systemctl status roverhub-bridge.service --no-pager
journalctl -u roverhub-bridge.service -n 20 --no-pager
```

Two things that look like failures and aren't:

- **`/tmp` is wiped by a reboot.** If the device power-cycles between staging
  and installing, the file is gone — re-run `install_service.sh` to stage it
  again. (A reboot is exactly the moment you'd notice the unit is missing, so
  this ordering comes up more often than it sounds.)
- **A crash-loop when the robot is unreachable is correct behaviour.**
  `RobotClient.__init__` calls `get_state()`, so the bridge exits on startup
  with no robot; `Restart=always` + `StartLimitIntervalSec=0` means systemd
  retries every 5s forever rather than giving up. It self-heals the moment the
  robot is cabled and powered. Check `enP8p1s0`/`192.168.5.2` before blaming
  the unit.

Full unit rationale — including why `KillSignal=SIGINT` is load-bearing for
robot safety — is in guide 06 §9 and `deploy/roverhub-bridge.service` itself.

The bridge is not the only thing that has to survive a reboot on a nav
device. The lidar driver and Nav2 have their own unit, `roverhub-nav.service`,
installed with `scripts/install_nav_service.sh`: see guide 15 §4.1.

### 2.5a The robot's log in the console (Systems › Logs)

Once both units log to the journal, the console can show their logs without
SSH. The bridge does this itself (`robot_bridge/log_feed.py`, schema 0.0.22):

- **Where it reads from.** This device's journal, through `journalctl -o json`,
  for `roverhub-bridge.service` and `roverhub-nav.service`, including systemd's
  own lines about them ("Started", "Main process exited", "Failed with result",
  a core dump). The `rover` user must be in group `adm` (or `systemd-journal`)
  to read them without sudo. It already is on the Jetson. A unit that does not
  exist on a device (no nav on the Pi) adds nothing.
- **What it sends.** Bridge lines at info and above. Nav warnings and errors
  only, because nav's info lines are ~150 a minute of costmap chatter.
  systemd's lines about either unit are always sent. Debug lines are never sent.
  Identical lines that follow each other are folded into one with a count, so
  nav's "AMCL cannot publish a pose" (thousands an hour before the robot is
  placed) is one row.
- **Live:** one `journalctl -f` runs alongside the bridge. Its lines go to
  `roverhub/{site}/{robot}/logs` about once a second, QoS 0, not retained. If it
  dies it is restarted with backoff, from the last line it read.
- **History:** when the console's Logs page opens, the backend publishes a
  request on `roverhub/{site}/{robot}/logs/request`. The bridge runs one
  `journalctl --since … --until now` and answers on the same `logs` topic.
  It reaches back at most 24 h and sends at most 5,000 lines, dropping the
  oldest first. Nothing is stored in the cloud, so a robot that is off has no
  history to show.
- **Switch:** `LOG_FEED_ENABLED` in `robot_bridge/.env`, on by default. With
  `false` nothing is read. A request is then answered with "this robot's log
  feed is turned off".
- **Where it is unavailable.** On a host without `journalctl` (a dev machine),
  the live feed is off and the start logs one warning. Requests are answered
  with an error saying the journal is not available. On a device whose
  `shared/` is older than 0.0.22, the bridge runs without the feed and logs one
  warning at start.

The feed reads the bridge's own journal, so it never logs at info for a batch
or a request: a line about sending a line would be sent too, forever. Use
debug for anything per batch or per request if you change it.

### 2.6 Deploy checklist, and the surprises it avoids

Run this whole list every time. Each step exists because skipping it once cost a
debugging session; the incidents behind them are below.

**Before**

1. **Run the edge tests locally with the bridge's own venv** —
   `roverhub-edge/robot_bridge/.venv/Scripts/python -m pytest -q` (Windows) or
   `.venv/bin/python -m pytest -q`. Another venv (e.g. the backend's) lacks
   `dobot_quad`, and 4 adapter tests then fail for a reason that has nothing to
   do with your change.
2. **Push every repo the change touches** — at least `roverhub-edge` *and*
   `shared/`, plus `roverhub-backend` if the wire contract moved. The script
   checks the first two; it cannot know the backend needs to match.
3. **If `SCHEMA_VERSION` moved, deploy both devices in the same sitting.** A
   device left behind keeps announcing the old version (see S1 below).

**Deploy each device**

```bash
roverhub-edge/scripts/update_edge.sh                        # Jetson
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/update_edge.sh   # Pi (DHCP -- check the address)
```

4. **If the on-device `tests` line says FAIL, stop. Do not restart the bridge.**
   The device's tests run on its own hardware, so they catch what no dev machine
   can (S3). Read the failure with
   `ssh rover@<ip> "cd ~/roverhub/roverhub-edge/robot_bridge && .venv/bin/python -m pytest <test> -q"`
   — note `.venv/bin/python`, not `python3`, or the run fails with
   `No module named 'shared'` and hides the real error.

**Restart (the script never does)**

5. Both devices run the systemd unit as `rover` with `Restart=always`, so a
   restart needs no sudo: kill the main process and systemd starts the new code.

   ```bash
   ssh rover@<ip> 'kill $(systemctl show -p MainPID --value roverhub-bridge)'
   ```

   The unit's start script sources the DDS environment itself, so this is safe
   for low-level telemetry too. Restarting does not move the robot.

**After**

6. **Check the robot is reachable before reading anything into the logs:**
   `ssh rover@<ip> 'ping -c 2 -W 1 192.168.5.2'`. With no robot the new bridge
   cannot start (S2).
7. **Confirm the bridge stays up:** run
   `systemctl show -p MainPID -p ActiveEnterTimestamp roverhub-bridge` twice, a
   minute apart. A changing PID or timestamp means it is crash-looping.
8. **Confirm the broker has the new registration**, not an old one (S1):

   ```bash
   docker exec roverhub-mosquitto mosquitto_sub -h localhost -p 1883 \
     -t 'roverhub/admin/+/register' -v -W 3
   ```

   Each bridge should show the current `schema_version` and, from 0.0.9, a
   `host` block with its `bridge_version` commit.

#### The surprises (2026-10-15/16 deploy of contract 0.0.9)

**S1 — "SCHEMA VERSION MISMATCH … edge reports 0.0.7" after a correct deploy.**
The backend compares the version in each bridge's *registration*, and that
message is **retained** on the broker: it is replayed to every new subscriber
until the bridge publishes a new one, which it only does when it starts. A
bridge that cannot start (S2) never replaces it, so the warning names whatever
version last ran, weeks ago. The device is fine; the message is stale.

Fix: let the bridge start (the new registration replaces the old one), or clear
the stale one. Nothing is lost, since every bridge republishes on start:

```bash
docker exec roverhub-mosquitto mosquitto_pub -h localhost -p 1883 \
  -t roverhub/admin/<bridge-id>/register -r -n
```

The port is **1883 inside the container**. From the host it is **1884**:
`dji-emqx` owns host 1883, and clearing it there clears the wrong broker and
leaves the stale message in place. The backend also keeps the old version in
memory until a new registration arrives or it restarts.

**S2 — The old bridge was "running fine"; the restarted one crash-loops.**
A bridge only needs the robot at **startup** (`RobotClient.__init__` calls
`get_state()`). The Jetson's previous bridge had connected 22 days earlier and
kept running with the robot gone, its log full of
`ddsi_udp_conn_write to udp/192.168.5.2 … failed`. Killing it for the deploy
exposed the missing robot: the new process exits with
`StatusCode.UNAVAILABLE … 192.168.5.2:50051` every few seconds (the restart
counter had passed 4,700). That is correct behaviour and self-heals when the
robot is powered and cabled; the Pi's came back the next morning and its bridge
started on its own. **A long-running bridge is not proof the robot is
connected** — ping it (step 6).

**S3 — A test that passes everywhere except on the Jetson.**
`test_real_host_never_raises` reads the device's real `/sys`. On the Jetson Orin
Nano the `cv0/cv1/cv2-thermal` zones refuse reads, and Python reports that as
`TypeError: can't concat NoneType to bytes`, not `OSError`. Uncaught, every
heartbeat would have dropped all its host metrics. Only the on-device test run
caught it (fixed in `b91a51a`). This is why step 4 says stop on FAIL rather
than restarting anyway.

**S4 — The device's address moved.** LAN addresses are DHCP (the Pi has been
both `10.0.12.22` and `10.0.12.4`). A wrong `EDGE_HOST` fails with *connection
refused*, not a timeout. See guide 09 §5.

---

## 3. Dobot SDK updates

### 3.1 Check for one

```bash
roverhub-edge/scripts/check_sdk_update.sh
```

Read-only — it fetches upstream refs but never moves the checked-out commit or
the pin. When behind, it lists the new commits/tag and prints the full upgrade
procedure. State as of **2026-10-16**:

```
  Vendored pin      cdd1e19eaec8  (v1.2.0)  2026-06-04 | v1.2.0
  Upstream main     07400162874e
  Newest tag        v1.3.0  (07400162874e)

  Bundled DDS middleware (dds_middleware_python):
      at our pin      0.23.3
      upstream main   0.25.11
      at v1.3.0       0.25.11

  ⚠  THE DDS MIDDLEWARE VERSION CHANGED.
```

**That last block is the one to read first.** Tags and commit subjects hide the
version that actually breaks things. `dds_middleware_python` compiles in Dobot's
private `dobotmh4` message definitions, so when a release changes them, a device
on the old wheel silently receives nothing on `rt/lower/state` from a robot on
the new firmware — no battery, no IMU, no motor state, and **no error anywhere**,
because CycloneDDS refuses the type match without logging a reason. Cameras keep
working throughout, which is what makes it so hard to read. Full diagnosis of the
day this cost: guide 09 §3.1.

### 3.1a What each device can actually see

```bash
roverhub-edge/scripts/check_device_sdk_runtime.sh                      # Jetson
EDGE_HOST=10.0.12.4 roverhub-edge/scripts/check_device_sdk_runtime.sh  # the Pi
```

`check_edge_sync.sh` proves a device runs the same *source* as this repo.
This one proves its SDK *runtime* can talk to the robot on the other end of its
cable — a different question, and the one that fails quietly. It reports the
wheel version our pin ships against the version installed on the device, the
wired carrier state, and the measured `rt/lower/state` rate; on silence it
re-runs with CycloneDDS discovery tracing and prints the type hash each side
advertises. Read-only, safe against a live bridge.

Worth knowing why the wheel drifts at all: `dds_middleware_python` is **not** in
`requirements.txt`. It is hand-installed from the vendored wheel per guides 06
and 08, and `update_edge.sh` never touches it — so a device's runtime can fall
behind the pin with nothing reporting it.

The probe underneath is `scripts/probe_lower_state.py`, runnable on its own from
a device (`--trace` for the type-hash comparison). Prefer it over hand-writing a
snippet: `PyDDSMiddleware` needs the vendored **YAML config path** rather than a
bare domain id, `subscribeLowerState` rather than the generic
`create_subscription`, and a real reader QoS rather than `{}`. Getting any of the
three wrong returns zero samples on a host that is working perfectly, which is
precisely how guide 10 §8.2's old snippet misled us.

### 3.1b Has the robot's FIRMWARE moved?

```bash
../roverhub-backend/.venv/Scripts/python roverhub-edge/scripts/check_robot_firmware.py
../roverhub-backend/.venv/Scripts/python roverhub-edge/scripts/check_robot_firmware.py --update
```

There is no way to ask. `grpc_service.proto` has five RPCs and not one reports a
firmware version, serial or build id — `GetRobotStateResponse` carries
`current_state`, `current_speed_ratio`, `obstacle_avoidance_enabled` and
`robot_type`, and that is all. So firmware change can only be **inferred**, from
things that move with it. Two did on 2026-10-16:

| Fingerprint | Before | After |
|---|---|---|
| `available_motions` | 27 | **36** (`gongxi` + 8 atomic choreography actions) |
| `rt/lower/state` type hash | `d4739422…` | **`b480f9c8…`** |

The type hash is the load-bearing one: it *is* the wire contract. When it stops
matching the device's wheel, CycloneDDS silently refuses the subscription and
every low-level reading — battery included — vanishes with no error.

`robot-fingerprints.json` holds the known-good values, read live over MQTT and
SSH. **Re-baseline with `--update` only after verifying both devices report a
healthy rate**, then commit the diff — that diff is the record of what the
firmware change actually changed. The script needs paho-mqtt, so run it from an
interpreter that has it (`roverhub-backend/.venv`).

### 3.1c One command, and scheduling it

```bash
roverhub-edge/scripts/preflight.sh
```

Runs §3.1, §3.1a for both devices, and §3.1b, then `scripts/check_wifi_power.sh`
for both devices (is the WiFi's power saving off at both layers, and will it stay
off after a reboot — guide 06 §4 step 4), then summarises. Read-only; exit 0
only if everything agrees. **Run it before a hardware session and after any
firmware or SDK change** — it answers in one pass what took a day on 2026-10-16.

⚠️ **A scheduled check needs the rig powered.** With the robots off, the wired
carrier is down and gRPC 50051 is refused, and preflight correctly reports that
rather than a version problem — but as a scheduled job it is noise. Schedule it
for a time the rig is normally on.

To run it unattended on the Windows dev machine (adjust the paths):

```bat
schtasks /Create /TN "RoverHub preflight" /SC WEEKLY /D MON,TUE,WED,THU,FRI /ST 08:47 ^
  /TR "'C:\Program Files\Git\bin\bash.exe' -lc 'cd /c/Users/user_/Documents/dev/2026/dobot_x1_projects/roverhub_v0 && roverhub-edge/scripts/preflight.sh >/tmp/roverhub-preflight.log 2>&1'"
```

Then read `/tmp/roverhub-preflight.log`, or `schtasks /Query /TN "RoverHub
preflight" /V /FO LIST` for the last exit code — a non-zero `Last Result` is the
signal to go and read the log. Remove with `schtasks /Delete /TN "RoverHub
preflight" /F`.

A Claude Code `CronCreate` job can do the same thing and interpret the output
rather than leaving a log to read, but it is **session-only and expires after
seven days** — fine for a sprint, not a substitute for the scheduled task above.

### 3.2 Why updating is deliberate, not automatic

An SDK bump can change robot behaviour, remove or rename API methods, and change
the bundled DDS middleware version. It is not a routine dependency update — it
changes what the robot does. Always read
`vendor/dobot_quad_sdk/docs/docs/changelog.md` for every version between your pin
and the target first. Real examples of why: v1.0.6 changed the walk distance
limit from 10 m to **3 m**; v1.0.9 replaced the balance-action parameter model
outright; v1.2.0 changed the `VoiceCmd` schema alongside a middleware bump.

### 3.3 Applying an update

Full procedure is printed by the script. The step most easily missed:

**If `dist/` shipped a new DDS middleware version, reinstall on every edge
device** — the `.deb` and the Python wheel are a **matched set**, and a mismatch
fails at import or, worse, silently at the wire level:

```bash
sudo dpkg -i vendor/dobot_quad_sdk/dist/dds-middleware-with-thirdparty_*_arm64.deb
pip install --force-reinstall \
    vendor/dobot_quad_sdk/dist/dds_middleware_python-*-linux_$(uname -m).whl
python3 -c "import dds_middleware_python; print('ok')"
```

Note `linux_$(uname -m)` rather than a bare `*.whl` glob — `dist/` ships both
`aarch64` and `x86_64` wheels, and a bare glob matches both, causing `pip` to
abort on whichever doesn't fit the platform even though the correct one would
have installed fine.

`dobot-quad-highlevel` (the gRPC client) needs **no** separate update — it's
installed editable (`pip install -e vendor/dobot_quad_sdk/high_level/python`), so
it tracks the submodule automatically.

Finish by re-verifying against real hardware — at minimum a gRPC state read and
one DDS subscription — then update `docs/07-tracker.md`'s per-example table if
any E1–E9 behaviour changed.
