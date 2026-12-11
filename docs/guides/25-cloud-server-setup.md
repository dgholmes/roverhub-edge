# 25 — Cloud server: set up NCLOUD and reach it from anywhere

How the RoverHub cloud server was set up on NCLOUD on 2026-12-11, written as the
steps to repeat it. The design is `docs/superpowers/specs/2026-12-10-cloud-hosting-design.md`
(root repo); the full runbook (deploy, WireGuard, moving rover-jetson) is Task 7 of
`docs/superpowers/plans/2026-12-10-cloud-hosting-day-one.md`. The deploy files it names
(`infra/cloud/…`) are in the root repo on branch `feat/cloud-hosting` until it is merged. This guide covers what
that runbook calls "Step 1: Provision", plus the console traps we hit on the way.

**The server as built:**

| | Value |
|---|---|
| Name | `pict-lab-01` |
| Spec | `c4-g3a` (4 vCPU, 8 GB), KVM, G3 |
| OS | Ubuntu 24.04 (`ubuntu-24.04-base`) |
| VPC / subnet | `thepict` / `pictsubnet` (KR-1, 172.16.0.0/24, Public) |
| Private IP | 172.16.0.10 |
| Public IP | **211.188.60.30** |
| Boot disk | 50 GB CB1, `/dev/vda` (not resizable) |
| Data disk | `roverhub-data`, 100 GB CB1, `/dev/vdb` (resizable) |
| ACG | `roverhub` only |
| Login key | `c2v` |
| Termination protection | Enable |
| NCLOUD storage encryption | N (not offered; see §4) |
| Hostnames | `roverhub.pictlab.co.kr`, `turn.roverhub.pictlab.co.kr` |

## 1. Why a server of its own

RoverHub does not share a server with any other product. We checked the existing SaaS
server (211.188.52.58) first, and it ruled itself out:

- 30 GB disk at 84% full: a RoverHub deploy would fill it and take the other product down too.
- 2 vCPU, where RoverHub needs 4.
- Apache already holds ports 80 and 443, which RoverHub's Caddy needs.
- A MediaMTX already runs there.
- Security: RoverHub controls physical robots. A compromise of either product must not reach the other.

## 2. Create the server

NCLOUD console › **Services › Compute › Server › Create server**.

| Field | Value |
|---|---|
| Server image | Ubuntu 22.04 or 24.04 (24.04 was used; both work) |
| VPC | `thepict` |
| Subnet | `pictsubnet` (it must say **Public**, or no public IP can be attached) |
| Server specs | Standard, **c4-g3a (4 vCPU, 8 GB)**. Not `s2-g3a`, which is 2 vCPU |
| Plan | Monthly |
| Boot disk size | **50 GB**. The default is 10 GB, too small for Docker images, and the boot disk can never be resized |
| Public IP | Assign a new public IP |
| Termination protection | **Enable** |
| Login key | an existing key, or a new one (see §7) |
| ACG | `roverhub` only (create it first, §3) |

## 3. Firewall: the `roverhub` ACG

**Server › ACG › Create ACG**: name `roverhub`, VPC `thepict`, memo `RoverHub 클라우드 서버 전용`.
Then select it and **Set ACG rules**. Press **Apply** after each tab: until then the
console shows "Your changes have not yet been saved" and nothing is stored.

**Inbound:**

| Protocol | Access source | Port | Memo |
|---|---|---|---|
| TCP | `0.0.0.0/0` | 80 | 웹, 인증서 발급 |
| TCP | `0.0.0.0/0` | 443 | 웹 콘솔 |
| UDP | `0.0.0.0/0` | 3478 | 영상 중계 (TURN) |
| UDP | `0.0.0.0/0` | 8189 | 영상 전송 |
| UDP | `0.0.0.0/0` | 51820 | WireGuard |
| ICMP | `0.0.0.0/0` | (none) | ping: the Jetson's WiFi check pings this server |
| TCP | office IP `/32` (the **myIp** button fills it) | 22 | 초기 SSH, 나중에 삭제 |

Nothing else: no 22 from `0.0.0.0/0`, no 3389, no rule whose source is another ACG.
The 22 rule is removed once WireGuard works (runbook step 3); from then on SSH is over
the tunnel only.

**Outbound:**

| Protocol | Destination | Port | Memo |
|---|---|---|---|
| TCP | `0.0.0.0/0` | 1-65535 | 업데이트·GitHub·Docker·인증서 |
| UDP | `0.0.0.0/0` | 1-65535 | DNS·시간 동기화·영상 송출 |
| ICMP | `0.0.0.0/0` | (none) | ping |

Outbound must be all ports: WebRTC sends video to each viewer on ports the viewer's network picks.

**Put it on the server:** Server › `pict-lab-01` › **Modify ACG** (next to `eth0`).
The right-hand list (Apply ACG) must hold **only `roverhub`**. To remove one, tick
**only that one** on the right and press `<`; a tick left on `roverhub` would remove it instead.

⚠️ **Remove `common` and `thepict-default-acg`.** The new server came up with `common`
attached. `common` is shared by other company servers and allows, among others, SSH
from an employee's home IP and MySQL (3306) from the whole `172.16.0.0/24` subnet,
which includes the other SaaS servers. ACGs on one interface add up, so leaving it on
would open all of that here too.

## 4. Data disk: `roverhub-data`

This is **block storage** (Server › Storage): a second drive inside the server, holding
maps, missions, recordings and users. It is not **Object Storage** (the `pict-lab-01`
bucket), which is an internet file locker used later for nightly backups.

**Server › Storage › + Create storage:**

| Field | Value |
|---|---|
| Hypervisor | **KVM**. The form defaults to XEN, and then says "There is no server to add storage" |
| Storage name | `roverhub-data` |
| Zone | KR-1 |
| Storage volume type | CB1 |
| Snapshot | None |
| Size | 100 GB (300 IOPS) |
| Storage return protection | Enable |
| Memo | `RoverHub 데이터` |

The form has no server field: the disk is created **Available** and unattached. Then
tick it, **Storage Settings ▾ › Attach storage**, choose `pict-lab-01`, **Yes**. It is
right when it reads **In use**, attached to `pict-lab-01:/dev/vdb`. Check that storage
return protection still reads **Enable** afterwards; turn it back on from Storage Settings if not.

Do not format or mount it from the console side. That is done on the server (§8).

**Encryption at rest.** NCLOUD encrypts an extra disk only if the server's own boot disk
is encrypted, and that is chosen when the server is created. For `c4-g3a` / Ubuntu in
this account, server creation offered no encryption setting (the storage step's
"Storage Enforce Encryption" column is fixed at N, and the server step has no switch),
so neither disk is NCLOUD-encrypted. Decision: encrypt `roverhub-data` on the server
with LUKS instead (§8). It protects the data if the disk or a snapshot leaves the
server; it does not protect against someone inside the running server, because the
server unlocks the disk at boot.

## 5. Object Storage bucket (for later)

Bucket `pict-lab-01` exists for the nightly backups (follow-up plan). Keep it **private**.
Nothing writes to it yet.

## 6. DNS (Cloudflare)

`pictlab.co.kr` is on another Cloudflare account, the one PMS (`pms.pictlab.co.kr`)
uses. RoverHub only adds two records there; nothing of PMS changes. Ask that account's owner for:

| Type | Name | Content | Proxy |
|---|---|---|---|
| A | `roverhub` | `211.188.60.30` | **DNS only (grey cloud)** |
| A | `turn.roverhub` | `211.188.60.30` | **DNS only (grey cloud)** |

Grey cloud is required: TURN cannot go through Cloudflare's proxy, and scan uploads
exceed its request size limit. Check with `nslookup roverhub.pictlab.co.kr 8.8.8.8`: it
must return 211.188.60.30, not a Cloudflare address.

No Cloudflare API token: a DNS token cannot be limited to two records, only to the
whole domain, so it could edit PMS's records too. Instead the server proves it owns the
names over port 80 (Let's Encrypt's HTTP challenge), which works because both records
are DNS-only. Done 2026-12-11 (root `eb5d00d`): the Caddyfile has
`cert_issuer acme { disable_tlsalpn_challenge }`, Caddy no longer has the Cloudflare plugin,
and `cloud.env` has no `CF_API_TOKEN`. Both records were added 2026-12-11 and resolve to
211.188.60.30.

## 7. The login key

`c2v.pem` recovers the root password, so treat it as a secret:

- Keep it in a password manager, not in a messenger chat. It was first sent over a
  messenger; delete it from there once saved.
- Find out whether `c2v` is also the key of other company servers. If it is, anyone
  holding it can recover their root passwords too.
- After first login (§8) the server takes SSH keys only, so the key and password stop
  being a way in.

## 8. First login

1. NCLOUD › Server › tick `pict-lab-01` › **Manage servers ▾ › Get admin password**, upload `c2v.pem`. Copy the root password.
2. On the admin PC, PowerShell (this copies the PC's **public** key to the server; the private key stays on the PC):

   ```powershell
   type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh root@211.188.60.30 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
   ```

   Answer `yes` to the fingerprint question, then paste the root password (nothing is shown while typing).

Everything below runs over that key, as root on the server. Done 2026-12-11 unless marked.

### 8.1 SSH: keys only

```bash
cat > /etc/ssh/sshd_config.d/00-roverhub.conf <<EOF
# RoverHub: keys only. Sorts before 50-cloud-init.conf, and sshd keeps the first value it reads.
PasswordAuthentication no
KbdInteractiveAuthentication no
PermitRootLogin prohibit-password
EOF
sshd -t && systemctl reload ssh
sshd -T | grep -Ei '^(permitrootlogin|passwordauthentication) '   # without-password / no
passwd -l root                                                     # the NCLOUD admin password no longer works
```

NCLOUD's image ships `50-cloud-init.conf` with `PasswordAuthentication yes`; a drop-in
named later than it is silently ignored, hence `00-`. Before closing the session, prove
from the PC that a new key login works and a password-only one is refused:
`ssh -o PreferredAuthentications=password -o PubkeyAuthentication=no root@211.188.60.30 true`
must say `Permission denied (publickey)`.

### 8.2 Close what the image leaves open

```bash
systemctl disable --now rpcbind.service rpcbind.socket
systemctl mask rpcbind.service rpcbind.socket
ss -tlnup | grep -v 127.0.0      # only sshd :22 (and DHCP :68) remain
```

### 8.3 Encrypt and mount the data disk

The disk is addressed by its NCLOUD instance ID (`virtio-147525255` = `roverhub-data`),
never as `/dev/vdb`, whose letter can change. First prove it is blank: `wipefs -n` prints
nothing and `blkid` exits 2.

```bash
DEV=/dev/disk/by-id/virtio-147525255
install -d -m 700 /root/.luks
KEY=/root/.luks/roverhub-data.key
(umask 277; head -c 4096 /dev/urandom > "$KEY")
cryptsetup luksFormat --batch-mode --type luks2 --key-file "$KEY" "$DEV"
cryptsetup open --key-file "$KEY" "$DEV" roverhub-data
mkfs.ext4 -q -L roverhub-data /dev/mapper/roverhub-data
echo "roverhub-data UUID=$(cryptsetup luksUUID "$DEV") $KEY luks,nofail,x-systemd.device-timeout=30s" >> /etc/crypttab
mkdir -p /opt/roverhub/data && chattr +i /opt/roverhub/data
echo "/dev/mapper/roverhub-data /opt/roverhub/data ext4 defaults,nofail,x-systemd.device-timeout=30s 0 2" >> /etc/fstab
systemctl daemon-reload && mount /opt/roverhub/data
```

Why each part:

- **The keyfile** lets the server unlock the disk at boot with nobody typing. It lives on
  the (unencrypted) boot disk, which is the limit of this scheme (§4).
- **`nofail` + a 30 s timeout:** NCLOUD has no interactive console, only a screenshot, so a
  failed unlock must not stop the boot and lock us out.
- **`chattr +i` on the bare mountpoint:** if the disk ever fails to mount, nothing can
  write into the empty directory on the boot disk by mistake. `deploy.sh` also refuses to
  run when `/opt/roverhub/data` is not a mount point.

Verified by a reboot (2026-12-11): `systemd-cryptsetup@roverhub\x2ddata` unlocked it and
`findmnt /opt/roverhub/data` shows `/dev/mapper/roverhub-data`. It mounts a few seconds
into boot, so check after `systemctl is-system-running` says `running`.

### 8.4 Recovery: a passphrase and a header backup (the admin does this)

The keyfile alone would tie the data to this boot disk: rebuild the server and the data
is unreadable. So the disk also gets a passphrase only a person holds, and a copy of its
LUKS header kept off the server. The admin runs these in their own terminal, so the
passphrase never passes through anything logged:

```powershell
ssh -t root@211.188.60.30 "cryptsetup luksAddKey --key-file /root/.luks/roverhub-data.key /dev/disk/by-id/virtio-147525255"
```

It asks for the new passphrase twice. Store it in the team password manager (Bitwarden Free with its free two-person
organization, so two people can open it) as "RoverHub data disk (pict-lab-01)". Then take the header backup (it must come after
the passphrase, or the backup lacks that keyslot) and copy it to the PC:

```powershell
ssh root@211.188.60.30 "rm -f /root/.luks/roverhub-data.header && cryptsetup luksHeaderBackup /dev/disk/by-id/virtio-147525255 --header-backup-file /root/.luks/roverhub-data.header"
scp root@211.188.60.30:/root/.luks/roverhub-data.header .
```

Keep the header file next to the passphrase entry (as an attachment), not in git.

- [x] passphrase added (keyslot 1; the keyfile is slot 0) and stored in Bitwarden, 2026-12-11
- [x] header backup taken after it, 2026-12-11 (sha256 `d5dbd92a…22cc96`), copied off the server as
  `pict-lab-01-roverhub-data.luks-header`. The header alone unlocks nothing without the
  passphrase or keyfile, so a company drive folder (`RoverHub/server-recovery/`) is a fine home for it

To prove the stored passphrase is the right one (it unlocks nothing, only checks):

```powershell
ssh -t root@211.188.60.30 "cryptsetup open --test-passphrase --key-slot 1 /dev/disk/by-id/virtio-147525255 && echo PASSPHRASE-OK"
```

### 8.5 WireGuard (the tunnel's hub)

Done 2026-12-11, from the root repo's `infra/cloud/wireguard/`:

```bash
apt-get install -y wireguard iptables
(umask 077; wg genkey | tee /etc/wireguard/wg0.key | wg pubkey > /etc/wireguard/wg0.pub)
install -m 600 wg0.vm.conf.tmpl /etc/wireguard/wg0.conf
install -m 755 add-peer.sh /usr/local/sbin/roverhub-add-peer
systemctl enable --now wg-quick@wg0
```

The server is `10.66.0.1`, listening on UDP 51820. Its public key (public, safe to share) is
`J+Z9PSa3x1h/7nMFyVwGaIwtTANCc8BiWk3CkZleM0U=`. The private key stays in
`/etc/wireguard/wg0.key` and never goes into `wg0.conf`. The config's `RH-WG-FWD` rules
stop tunnel devices reaching each other or the internet through the server.

### 8.6 Read access to the code (deploy keys)

One read-only key per private repo, made on the server, because GitHub allows a key on
one repository only:

```bash
cd /root/.ssh
for r in roverhub roverhub-shared roverhub-backend roverhub-frontend; do
  ssh-keygen -q -t ed25519 -N "" -C "pict-lab-01 read-only $r" -f deploy_$r
  printf "Host gh-%s\n    HostName github.com\n    User git\n    IdentityFile /root/.ssh/deploy_%s\n    IdentitiesOnly yes\n\n" "$r" "$r" >> config
done
chmod 600 config
ssh-keyscan -t ed25519 github.com >> known_hosts   # SHA256:+DiY3wvvV6TuJJhbpZisF/zLDA0zPMSvHdkr4UvCOqU
```

Then on GitHub, for each repo: **Settings › Deploy keys › Add deploy key**, title
`pict-lab-01 (read-only)`, paste that repo's `deploy_<repo>.pub`, and leave
**Allow write access unticked**. Check: `ssh -T gh-roverhub` (and the other three) answers
with the repo's name.

- [x] four deploy keys added on GitHub, 2026-12-11 (each `ssh -T gh-<repo>` answers `Hi dgholmes/<repo>!`)

### 8.7 Docker

From Docker's own repository (its signing key's fingerprint is
`9DC8 5822 9FC7 DD38 854A E2D8 8D81 803C 0EBF CD88`):

```bash
apt-get install -y ca-certificates curl rsync gettext-base git
install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
chmod a+r /etc/apt/keyrings/docker.asc
. /etc/os-release
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $VERSION_CODENAME stable" > /etc/apt/sources.list.d/docker.list
apt-get update && apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

Docker 29.10.2, Compose 5.8.1 on 2026-12-11. Docker puts its own `FORWARD` rules above
`RH-WG-FWD` and sets the policy to DROP; tunnel traffic still cannot reach the internet or
other peers. The runbook's `smoke.sh --from-peer` check proves it once rover-jetson joins.

### 8.8 The code

```bash
cd /opt/roverhub
git clone gh-roverhub:dgholmes/roverhub.git src
cd src
git clone gh-roverhub-shared:dgholmes/roverhub-shared.git shared
git clone gh-roverhub-backend:dgholmes/roverhub-backend.git roverhub-backend
git clone gh-roverhub-frontend:dgholmes/roverhub-frontend.git roverhub-frontend
git checkout --detach origin/feat/cloud-hosting   # until it is merged: master has no infra/cloud
```

### 8.9 Secrets: `/opt/roverhub/cloud.env`

Made **on the server**, so no secret is ever typed, pasted or shown: each secret is
`secrets.token_urlsafe(32)` (what `auth.manage new-key` prints), written straight into
the file. Root-owned, mode 600 (`deploy.sh` refuses anything else). Its variables are
`infra/cloud/cloud.env.example`'s: `AUTH_SECRET`, `BROKER_SERVICE_PASSWORD`,
`DEVICE_KEYS=rover-jetson:<key>`, `TURN_SECRET` (secrets), plus `TURN_URLS`,
`VM_PUBLIC_IP=211.188.60.30` and the fixed ones. To look at it without printing secrets:

```bash
sed -E 's/^(AUTH_SECRET|BROKER_SERVICE_PASSWORD|TURN_SECRET)=.*/\1=<set>/; s/^(DEVICE_KEYS=[^:]*:).*/\1<set>/' /opt/roverhub/cloud.env
```

### 8.10 Deploy

```bash
/opt/roverhub/src/infra/cloud/deploy.sh --root origin/feat/cloud-hosting --shared b03b5b5 \
  --backend origin/feat/cloud-hosting --frontend origin/feat/cloud-hosting
```

(After the merge, plain `deploy.sh` deploys every repo's `master`.) First deploy
2026-12-11: about 10 minutes (console build plus images), `smoke: 16 passed, 0 failed`.
Caddy got Let's Encrypt certificates for both names by itself within a minute:

| Check (from any PC) | Result 2026-12-11 |
|---|---|
| `curl -I https://roverhub.pictlab.co.kr/` | 200, certificate valid |
| `curl -I http://roverhub.pictlab.co.kr/` | 308 to `https://` |
| certificate issuer, expiry | Let's Encrypt (YE1), 2027-03-11, renewed automatically |
| `turn.roverhub.pictlab.co.kr:443` | its own Let's Encrypt certificate |

Container status: `cd /opt/roverhub/src && docker compose -p roverhub-cloud -f infra/cloud/docker-compose.yml --env-file /opt/roverhub/cloud.env ps`
(leave out `--env-file` and it only warns that the variables are unset; the running services have them).

### 8.11 The office console's data (2026-12-11)

The cloud console starts with an empty data disk, so it says "No accounts yet". The office
backend's `roverhub-backend/data` was copied over instead of creating a new owner. Users,
sites, maps, missions, tasks, runs, snapshots, audio clips, scans and history came first
(6.9 GB, 91 s). The survey recordings followed (29 GB, about 6.5 min). Steps:

1. Stop the cloud backend: `docker compose ... stop backend`.
2. Snapshot `history.sqlite3` with SQLite's backup API (the office backend kept running, so
   a raw file copy could be torn). Check the snapshot with `PRAGMA integrity_check`.
3. Stream everything else with `tar | ssh ... tar -x -C /opt/roverhub/data --no-same-owner`.
   Leave out `auth_secret`: the server has its own `AUTH_SECRET`, so office sessions do not
   carry over and everyone signs in again.
4. Start the backend. `python -m auth.manage list` shows the users.
5. Copy `surveys/` last, through a staging folder, so a dropped connection leaves no
   half-copied recording in place.

Afterwards the two consoles are separate copies and drift apart. The data disk was at 36 GB
of 98 GB.

### 8.12 Next

- [ ] first owner account (runbook step 5)
- [x] admin devices on WireGuard (§9), and the ACG's port 22 rule deleted (2026-12-11)
- [ ] rover-jetson to the server (runbook step 6)

## 9. Admin access from anywhere (a Mac at home or on site)

Once port 22 is closed to the internet (runbook step 3), the only way in is over the
WireGuard tunnel: the server is `10.66.0.1` inside it. Each admin device becomes a tunnel
peer with an address of its own (laptops from `10.66.0.10`, rover-jetson is `.2`) and an
SSH key of its own. Nothing secret is ever sent: each device makes its own private keys
and only public keys travel.

| Device | Tunnel address |
|---|---|
| Admin Mac | `10.66.0.10` |
| Office Windows PC | `10.66.0.11` |

Set up **at least two** admin devices, so a lost or broken one can be removed from the other.

**On the Mac:**

1. SSH key. Terminal:
   ```bash
   ssh-keygen -t ed25519 -C "roverhub-admin-mac"
   cat ~/.ssh/id_ed25519.pub
   ```
   Press Enter for the default file, and give it a passphrase (the Mac's keychain can
   remember it). Send the one line `cat` prints; it is the public half and safe to share.
   If `~/.ssh/id_ed25519.pub` already exists, skip `ssh-keygen` and send that file.
2. WireGuard: install **WireGuard** from the Mac App Store. Click **+ › Add Empty Tunnel…**,
   name it `roverhub`. The app makes the private key itself and shows the **Public key**
   at the top: send that. Leave the `PrivateKey = …` line where it is; it never leaves the Mac.

**On the server** (from a device that already has access):

```bash
echo '<the Mac's ssh public key line>' >> /root/.ssh/authorized_keys
roverhub-add-peer admin-mac '<the Mac's WireGuard public key>' 10.66.0.10
```

(`roverhub-add-peer` is `infra/cloud/wireguard/add-peer.sh`, installed in `/usr/local/sbin`.)

`add-peer.sh` prints the device's side of the config.

**Back on the Mac**, in the `roverhub` tunnel, below the `PrivateKey` line, paste:

```ini
Address = 10.66.0.10/32

[Peer]
PublicKey = <the server's WireGuard public key, from add-peer.sh>
Endpoint = 211.188.60.30:51820
AllowedIPs = 10.66.0.1/32
PersistentKeepalive = 25
```

Save, **Activate**, then `ssh root@10.66.0.1`.

- `AllowedIPs = 10.66.0.1/32` sends only traffic for the server through the tunnel. The
  Mac's normal internet is untouched, so the tunnel can stay on.
- It works from any network that lets outgoing UDP 51820 through: home, site WiFi, LTE.
  Some hospital, hotel and corporate networks block it; use a phone hotspot there.
- A lost device: on the server, delete its `[Peer]` block from `/etc/wireguard/wg0.conf`
  and run `wg set wg0 peer '<its public key>' remove` (live; others stay connected), and delete its line from
  `/root/.ssh/authorized_keys`.

⚠️ Never reload the hub with a bare `wg syncconf wg0 <(wg-quick strip wg0)`. `wg0.conf`
holds no private key, so that reload removes the server's key and every tunnel goes dead
(it happened on 2026-12-11 when the first peer was added; `add-peer.sh` now pipes the key
in, root `2f21213`). If it ever happens: `wg set wg0 private-key /etc/wireguard/wg0.key`.

**On the Mac (also from the On-Demand row):** leave **On-Demand** unticked. Those boxes would
switch the tunnel on by itself whenever the Mac joins Ethernet or WiFi. Since the tunnel
carries only traffic for the server, there is no harm in it being on, but switching it on by
hand when you need the server keeps it simple.

Registered so far:

| Device | Address | Added |
|---|---|---|
| `admin-mac` | 10.66.0.10 | 2026-12-11, `ssh root@10.66.0.1` works |
| `admin-office-pc` | 10.66.0.11 | 2026-12-11, `ssh root@10.66.0.1` works |

Only after both admin devices log in over the tunnel is the ACG's port 22 rule deleted. **Done 2026-12-11:** the rule is deleted. `ssh root@211.188.60.30` now times out, and `ssh root@10.66.0.1` works from both devices. From now on, every admin login is `root@10.66.0.1` with the tunnel on. If both admin devices are ever lost, add a temporary port 22 rule for one IP in the ACG, or use NCLOUD's console access.

## Checks

| What | How | Expected |
|---|---|---|
| Only the listed ports are open | from a laptop **off** the office network: `infra/cloud/smoke.sh` port list | 80, 443 answer; 22 closed from outside the office |
| Ping | `ping 211.188.60.30` | replies |
| Disks | `lsblk` on the server | `vda` 50G, `vdb` 100G |
| Data disk encrypted and mounted | `findmnt /opt/roverhub/data; cryptsetup status roverhub-data` | `/dev/mapper/roverhub-data`, LUKS2 |
| Passwords refused | `ssh -o PreferredAuthentications=password -o PubkeyAuthentication=no root@211.188.60.30 true` | `Permission denied (publickey)` |
| ACG | console, `pict-lab-01` › Modify ACG | `roverhub` only |
| Protection | console, server and storage details | termination protection Enable; storage return protection Enable |
