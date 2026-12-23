# 25 — Cloud server: set up NCLOUD and reach it from anywhere

How the RoverHub cloud server was set up on NCLOUD on 2026-12-11, written as the
steps to repeat it, in the order they were done, with every command as it was run and
every trap we hit (§14). At the end of that day the console was live at
**https://roverhub.pictlab.co.kr** with the office console's users, maps and missions, and
the server could be reached only over the WireGuard tunnel.

The design is `docs/superpowers/specs/2026-12-10-cloud-hosting-design.md` (root repo); the
runbook is Task 7 of `docs/superpowers/plans/2026-12-10-cloud-hosting-day-one.md`. The deploy
files this guide names (`infra/cloud/…`) are in the root repo on branch `feat/cloud-hosting`
until it is merged. Moving rover-jetson onto the server (runbook steps 6-8) is not in this
guide yet; it is added when it is done.

**Order of work** (all done 2026-12-11 unless unticked):

- [x] §2-§5 NCLOUD: server, firewall (ACG), data disk, bucket
- [x] §6 DNS records, and how HTTPS certificates are obtained
- [x] §7 login key and a password manager
- [x] §8 first login: SSH keys only, close stray ports, encrypt the data disk, recovery passphrase
- [x] §9 server software: WireGuard hub, GitHub deploy keys, Docker, the code, secrets, deploy
- [x] §10 copy the office console's data
- [x] §11 admin devices (Mac, office PC) on the tunnel, then close SSH to the internet
- [ ] runbook step 6-8: rover-jetson to the server, video check, LTE

⚠️ **Since §11 the server's public SSH is closed.** Commands below written as
`ssh root@211.188.60.30` were run before that; repeat them today as `ssh root@10.66.0.1`
with the WireGuard tunnel on.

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
| TCP | office IP `/32` (the **myIp** button fills it) | 22 | 초기 SSH, 나중에 삭제. **Deleted 2026-12-11 (§11.4)** |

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

Both records were added 2026-12-11 and resolve to 211.188.60.30.

**HTTPS certificates (Let's Encrypt), with no Cloudflare token.** Before Let's Encrypt
issues a certificate for a name, the server must prove it controls that name. There are
two ways:

- **DNS challenge:** the server briefly adds a record in Cloudflare. That needs a
  Cloudflare API token, and a token cannot be limited to two records, only to the whole
  `pictlab.co.kr` domain, so a broken-into RoverHub server could change PMS's records too.
- **HTTP challenge (used):** Let's Encrypt fetches a small file from
  `http://roverhub.pictlab.co.kr/.well-known/acme-challenge/…` on port 80. No credentials
  anywhere. It works because both records are DNS-only and port 80 is open.

The certificate and the encryption are the same either way. In the code (root `eb5d00d`):
the Caddyfile's global block has `cert_issuer acme { disable_tlsalpn_challenge }`, Caddy is
built without the Cloudflare plugin, and `cloud.env` has no `CF_API_TOKEN`. TLS-ALPN is
turned off because that challenge would arrive on :443 for `turn.…` and Caddy's layer4
route hands that name to coturn. Caddy fetches both certificates by itself on the first
deploy (§9.6) and renews them about 30 days before expiry.

Until the first deploy, a browser shows **"Not secure"** or cannot connect: nothing is
listening on 80/443 yet. That is expected, not a certificate problem.

## 7. The login key and a password manager

`c2v.pem` recovers the root password, so treat it as a secret:

- Keep it in a password manager, not in a messenger chat. It was first sent over a
  messenger; delete it from there once saved.
- Find out whether `c2v` is also the key of other company servers. If it is, anyone
  holding it can recover their root passwords too.
- After first login (§8) the server takes SSH keys only, so the key and password stop
  being a way in.

**Password manager.** The team had none. Bitwarden Free, with its free two-person
organization, so a second person can open the shared entries. Entries kept there:

| Entry | What |
|---|---|
| RoverHub data disk (pict-lab-01) | the LUKS passphrase (§8.4), with the header backup attached |
| RoverHub console owner | the console sign-in of the owner account |
| NCLOUD login key `c2v.pem` | attached file |

Never paste any of these into a chat, a ticket or a screenshot.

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

## 9. Server software

All of this runs as root on the server.

### 9.1 WireGuard (the tunnel's hub)

From the root repo's `infra/cloud/wireguard/` (copied to the server with `scp` before the code
was cloned; after §9.4 it is in `/opt/roverhub/src/infra/cloud/wireguard/`):

```bash
apt-get install -y wireguard iptables
(umask 077; wg genkey | tee /etc/wireguard/wg0.key | wg pubkey > /etc/wireguard/wg0.pub)
install -m 600 wg0.vm.conf.tmpl /etc/wireguard/wg0.conf
install -m 755 add-peer.sh /usr/local/sbin/roverhub-add-peer
systemctl enable --now wg-quick@wg0
wg show wg0            # interface up, listening port 51820
```

| | |
|---|---|
| Server tunnel address | `10.66.0.1/24`, UDP 51820 |
| Server public key (public, safe to share) | `J+Z9PSa3x1h/7nMFyVwGaIwtTANCc8BiWk3CkZleM0U=` |
| Addresses | `.1` server, `.2` rover-jetson, `.10` and up admin devices |

The private key stays in `/etc/wireguard/wg0.key`; `PostUp` loads it and it is never
written into `wg0.conf`. The config's `RH-WG-FWD` iptables chain stops tunnel devices
reaching each other or the internet through the server.

⚠️ Because `wg0.conf` holds no private key, never reload it with a bare
`wg syncconf wg0 <(wg-quick strip wg0)`: that removes the server's key and every tunnel
dies. It happened on 2026-12-11 when the first device was added; `add-peer.sh` now pipes the
key into the reload (root `2f21213`) and fails loudly if the key is missing afterwards.
Recovery: `wg set wg0 private-key /etc/wireguard/wg0.key`.

### 9.2 Read access to the code (GitHub deploy keys)

The repos are private. The server gets one **read-only** key per repo (GitHub allows a deploy
key on one repository only), made on the server so the private halves never leave it:

```bash
cd /root/.ssh
for r in roverhub roverhub-shared roverhub-backend roverhub-frontend; do
  ssh-keygen -q -t ed25519 -N "" -C "pict-lab-01 read-only $r" -f deploy_$r
  printf "Host gh-%s\n    HostName github.com\n    User git\n    IdentityFile /root/.ssh/deploy_%s\n    IdentitiesOnly yes\n\n" "$r" "$r" >> config
done
chmod 600 config
ssh-keyscan -t ed25519 github.com >> known_hosts   # must be SHA256:+DiY3wvvV6TuJJhbpZisF/zLDA0zPMSvHdkr4UvCOqU
for r in roverhub roverhub-shared roverhub-backend roverhub-frontend; do cat deploy_$r.pub; done
```

Then in a browser, signed in to GitHub, **for each of the four repos**:

1. `github.com/dgholmes/<repo>` › **Settings › Deploy keys › Add deploy key**.
2. Title: `pict-lab-01 (read-only)`.
3. Key: the line from `deploy_<repo>.pub` **for that repo** (each key works only on its own repo).
4. **Leave "Allow write access" unticked.** The server only downloads code. With write
   access, someone who broke into the server could push code into the repos, and it would
   reach every PC and robot at their next update.
5. **Add key**.

Check from the server; each must answer with its own repo's name:

```bash
for r in roverhub roverhub-shared roverhub-backend roverhub-frontend; do ssh -T gh-$r; done
# Hi dgholmes/roverhub! You've successfully authenticated, but GitHub does not provide shell access.
```

(The GitHub CLI `gh` is not installed on the office PC, so this step is in the browser.)

### 9.3 Docker

From Docker's own repository (its signing key's fingerprint is
`9DC8 5822 9FC7 DD38 854A E2D8 8D81 803C 0EBF CD88`; check it with
`gpg --show-keys --with-fingerprint /etc/apt/keyrings/docker.asc`):

```bash
apt-get install -y ca-certificates curl rsync gettext-base git
install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
chmod a+r /etc/apt/keyrings/docker.asc
. /etc/os-release
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $VERSION_CODENAME stable" > /etc/apt/sources.list.d/docker.list
apt-get update && apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
docker version --format '{{.Server.Version}}'; docker compose version --short
```

Docker 29.10.2, Compose 5.8.1 on 2026-12-11. Docker puts its own `FORWARD` rules above
`RH-WG-FWD` and sets the policy to DROP; tunnel traffic still cannot reach the internet or
other devices (`iptables -S FORWARD` shows the order). `deploy.sh` adds a drop-in so Docker
starts after `wg-quick@wg0`.

### 9.4 The code

```bash
cd /opt/roverhub
git clone gh-roverhub:dgholmes/roverhub.git src
cd src
git clone gh-roverhub-shared:dgholmes/roverhub-shared.git shared
git clone gh-roverhub-backend:dgholmes/roverhub-backend.git roverhub-backend
git clone gh-roverhub-frontend:dgholmes/roverhub-frontend.git roverhub-frontend
git checkout --detach origin/feat/cloud-hosting   # until it is merged: master has no infra/cloud
```

The `gh-<repo>` names are the aliases from §9.2, so each clone uses its own deploy key.
The last line matters: a fresh clone is on `master`, which has no `infra/cloud/deploy.sh`
yet (§14).

### 9.5 Secrets: `/opt/roverhub/cloud.env`

Made **on the server**, so no secret is ever typed, pasted, shown or logged. Each secret is
`secrets.token_urlsafe(32)` (the same as `python -m auth.manage new-key`), written straight
into the file:

```bash
F=/opt/roverhub/cloud.env
[ -e "$F" ] && echo "exists, not overwriting" || {
k() { python3 -c "import secrets; print(secrets.token_urlsafe(32))"; }
umask 077
cat > "$F" <<EOF
AUTH_SECRET=$(k)
AUTH_ENABLED=true
AUTH_COOKIE_SECURE=true
FRONTEND_ORIGINS=https://roverhub.pictlab.co.kr
FORWARDED_ALLOW_IPS=*
CLOUD_MQTT_URL=mqtt://mosquitto:1883
BROKER_SERVICE_PASSWORD=$(k)
DEVICE_KEYS=rover-jetson:$(k)
TURN_SECRET=$(k)
TURN_URLS=turn:turn.roverhub.pictlab.co.kr:3478?transport=udp,turns:turn.roverhub.pictlab.co.kr:443?transport=tcp
VM_PUBLIC_IP=211.188.60.30
EOF
chown root:root "$F"; chmod 600 "$F"; }
```

What each is: the variables of `infra/cloud/cloud.env.example`. `AUTH_SECRET` signs sign-in
tokens; `BROKER_SERVICE_PASSWORD` is the backend's own broker login; `DEVICE_KEYS` holds one
key per robot allowed to connect (rover-jetson's is copied into its `.env` in runbook
step 6); `TURN_SECRET` is shared by coturn and the backend for video relay logins.
`deploy.sh` refuses the file unless it is root-owned, mode 600, and has no `$` in a value.

To look at it without printing secrets:

```bash
sed -E 's/^(AUTH_SECRET|BROKER_SERVICE_PASSWORD|TURN_SECRET)=.*/\1=<set>/; s/^(DEVICE_KEYS=[^:]*:).*/\1<set>/' /opt/roverhub/cloud.env
```

### 9.6 Deploy

The first deploy takes about 10 minutes (console build plus images), so run it in the
background with a log:

```bash
cd /root
nohup /opt/roverhub/src/infra/cloud/deploy.sh --root origin/feat/cloud-hosting --shared b03b5b5 \
  --backend origin/feat/cloud-hosting --frontend origin/feat/cloud-hosting > /root/deploy-1.log 2>&1 &
tail -f /root/deploy-1.log
```

`--shared b03b5b5` pins the schema package to the version every test ran against. After
`feat/cloud-hosting` is merged, plain `deploy.sh` deploys every repo's `master`.

What it does, in order (the log's `==` lines): checks the server; checks out the four
repos; builds the console in a Node container; renders `mediamtx.yml` and
`turnserver.conf` from `cloud.env`; `docker compose up` (Caddy, Mosquitto, the backend,
MediaMTX, coturn, the two voice containers `tts-ko` and `tts-en`, all
`restart: unless-stopped`); then a smoke test. 2026-12-11:
`smoke: 16 passed, 0 failed`. Caddy fetched both Let's Encrypt certificates within a minute.

Then, **from a PC outside the server** (the office PC, Git Bash, in the root repo):

```bash
SMOKE_IP=211.188.60.30 infra/cloud/smoke.sh roverhub.pictlab.co.kr
```

(`SMOKE_IP` because Git Bash on Windows cannot run the script's DNS lookup.) It checks
HTTPS and both certificates, the redirect, that the private routes answer 404, that the API
and video refuse a caller with no sign-in, and that no internal port is reachable from the
internet. Result after §11.4, 2026-12-11: **`smoke: 24 passed, 0 failed`**, including
`TCP 22 closed`.

| Check (from any PC) | Result 2026-12-11 |
|---|---|
| `curl -I https://roverhub.pictlab.co.kr/` | 200, certificate valid |
| `curl -I http://roverhub.pictlab.co.kr/` | 308 to `https://` |
| certificate issuer, expiry | Let's Encrypt (YE1), 2027-03-11, renewed automatically |
| `turn.roverhub.pictlab.co.kr:443` | its own Let's Encrypt certificate |

At this point the site loads but says **"No accounts yet"**: the data disk is empty.
Either copy the office console's data (§10, what we did) or create a first owner (§12.3).

## 10. Copy the office console's data

The office console's data is the folder `roverhub-backend/data` on the office PC: users,
sites, maps, missions, tasks, runs, snapshots, audio clips, scans, the history database
(`history.sqlite3`: telemetry history, incidents, audit log) and survey recordings. All
of it was copied, users included, with the same passwords. On 2026-12-11 it was 36 GB: 29 GB
of survey recordings and 6.9 GB of everything else.

Two things are deliberately **not** copied:

- `auth_secret`: the server has its own `AUTH_SECRET`, so office sign-ins do not carry over
  and everyone signs in again on the cloud console.
- A raw copy of `history.sqlite3` while the office backend runs: it could be half-written.
  A consistent snapshot is taken instead.

From the office PC, Git Bash. `$TMP` is any scratch folder:

```bash
# 1. stop the cloud backend and remove its empty history database
ssh root@10.66.0.1 'cd /opt/roverhub/src && docker compose -p roverhub-cloud -f infra/cloud/docker-compose.yml --env-file /opt/roverhub/cloud.env stop backend && rm -f /opt/roverhub/data/history.sqlite3*'

# 2. a consistent snapshot of the history database (the office backend can keep running)
cd ~/Documents/dev/2026/dobot_x1_projects/roverhub_v0/roverhub-backend/data
python -c "
import sqlite3
src = sqlite3.connect('file:history.sqlite3?mode=ro', uri=True)
dst = sqlite3.connect(r'$TMP/history.sqlite3')
src.backup(dst); dst.execute('PRAGMA journal_mode=DELETE'); dst.close()
print(sqlite3.connect(r'$TMP/history.sqlite3').execute('PRAGMA integrity_check').fetchone()[0])"   # ok

# 3. everything except surveys (6.9 GB: 91 s)
tar -cf - --exclude=./surveys --exclude=./auth_secret --exclude='./history.sqlite3*' . -C "$TMP" history.sqlite3 \
  | ssh -o Compression=no root@10.66.0.1 'tar -xf - -C /opt/roverhub/data --no-same-owner'

# 4. start the backend and check
ssh root@10.66.0.1 'cd /opt/roverhub/src && C="docker compose -p roverhub-cloud -f infra/cloud/docker-compose.yml --env-file /opt/roverhub/cloud.env"; $C start backend; sleep 8; $C exec -T backend python -m auth.manage list; ls /opt/roverhub/data/maps'

# 5. survey recordings last (29 GB: about 6.5 min), through a staging folder so a dropped
#    connection never leaves a half-copied recording in place
tar -cf - surveys | ssh -o Compression=no root@10.66.0.1 'set -e; S=/opt/roverhub/data/.surveys-incoming
  rm -rf $S; mkdir -p $S; tar -xf - -C $S --no-same-owner
  for d in $S/surveys/*; do n=$(basename $d); [ -e /opt/roverhub/data/surveys/$n ] || mv $d /opt/roverhub/data/surveys/; done
  rm -rf $S; df -h /opt/roverhub/data'
```

The site is usable after step 4; step 5 only matters for **Rebuild from recording**.
Result: 5 users, 8 maps, 2 sites, all survey recordings; data disk 36 GB of 98 GB used.

⚠️ **The two consoles are now separate copies.** A map or mission made on one does not
appear on the other. Once rover-jetson moves to the cloud (runbook step 6), the cloud
console is the one to use.

⚠️ **The copied test accounts** (`owner`, `operator`, `technician`, `viewer`) are now
reachable from the internet with their office passwords. Give them strong passwords, or
disable them, in **Org › Team**.

## 11. Admin access from anywhere (Mac at home or on site, office PC)

After §11.4 the only way into the server is the WireGuard tunnel, where the server is
`10.66.0.1`. Each admin device is a tunnel device with its own address and its own SSH
key. Nothing secret travels: each device makes its own private keys, and only the
**public** keys are sent.

| Device | Tunnel address | Name on the server |
|---|---|---|
| Admin Mac | `10.66.0.10` | `admin-mac` |
| Office Windows PC | `10.66.0.11` | `admin-office-pc` |

Set up **at least two**, so a lost or broken one can be removed from the other.

### 11.1 On the Mac

1. **SSH key.** Terminal: `ls ~/.ssh/id_ed25519.pub`.
   - If it exists, use it: `cat ~/.ssh/id_ed25519.pub` and send that one line.
   - If not: `ssh-keygen -t ed25519 -C "roverhub-admin-mac"`, Enter for the default file,
     a passphrase (the Mac's keychain can remember it), then `cat` it.
   - If `ssh-keygen` asks **"…/id_ed25519 already exists. Overwrite (y/n)?"**, answer **n**.
     The Mac already has a key (ours was used for GitHub); overwriting it would break
     whatever uses it. Use the existing one.
2. **WireGuard.** Install **WireGuard** from the Mac App Store. Open it, **+ › Add Empty
   Tunnel…**, name `roverhub`. The app makes the key pair and shows the **Public key** at
   the top. Click into it, select all, copy, and send **only that text**.
   - ⚠️ **Never screenshot this window.** It shows the `PrivateKey = …` line. If a
     screenshot with it has been sent anywhere, **Discard** that tunnel and make a new one;
     treat that key as exposed. (This happened on 2026-12-11; the exposed key was never registered.)
   - Paste the key as text, don't retype it: in that font `I` and `l` look alike, and the
     first character is easy to drop.
   - Leave **On-Demand (Ethernet / Wi-Fi) unticked**. On-Demand switches the tunnel on by
     itself whenever the Mac joins a network. Not needed: switch it on when you need the server.
   - **Save**.

### 11.2 On the Windows PC

1. **SSH key.** PowerShell: `type $env:USERPROFILE\.ssh\id_ed25519.pub`. If there is none,
   `ssh-keygen -t ed25519` first (same rule: never overwrite an existing one).
2. **WireGuard.** Install **WireGuard for Windows** from https://www.wireguard.com/install/
   (needs an administrator). Open it, **Add Tunnel ▾ › Add empty tunnel…**, name `roverhub`,
   and send only the **Public key** text shown at the top. **Save**.

### 11.3 Register each device on the server

From a device that already has access (the first one went in over the temporary port 22 rule):

```bash
echo '<the device's ssh public key line>' >> /root/.ssh/authorized_keys
roverhub-add-peer admin-mac '<the device's WireGuard public key>' 10.66.0.10
roverhub-add-peer admin-office-pc '<its WireGuard public key>' 10.66.0.11
wg show wg0 public-key    # must still be J+Z9…ZleM0U=; "(none)" means see §9.1's warning
```

(`roverhub-add-peer` is `infra/cloud/wireguard/add-peer.sh`, installed in `/usr/local/sbin`.)

Then on the device, open the `roverhub` tunnel (**Edit**), keep the `[Interface]` and
`PrivateKey = …` lines exactly as they are, and paste **below** them (with that device's address):

```ini
Address = 10.66.0.10/32

[Peer]
PublicKey = J+Z9PSa3x1h/7nMFyVwGaIwtTANCc8BiWk3CkZleM0U=
Endpoint = 211.188.60.30:51820
AllowedIPs = 10.66.0.0/24
PersistentKeepalive = 25
```

**Save**, **Activate**, then test:

```bash
ping 10.66.0.1          # replies in ~7 ms from the office
ssh root@10.66.0.1      # first time: answer yes to the fingerprint
```

- `AllowedIPs = 10.66.0.0/24` sends only tunnel traffic through the tunnel: the server
  (`10.66.0.1`) and the robots (`10.66.0.2`–`.9`, for SSH and dev-mode video). The device's
  normal internet is untouched, so leaving the tunnel on does no harm. The server decides what
  may pass between devices (guide 27 §3); until 2026-12-13 this line was `10.66.0.1/32`, and a
  device still set that way reaches the server but not the robots. Edit the line and save.
- It works from any network that lets outgoing UDP 51820 through: home, site WiFi, LTE.
  Some hospital, hotel and corporate networks block it; use a phone hotspot there.
- On the server, `wg show wg0 latest-handshakes` shows when each device last connected.

### 11.4 Close SSH to the internet

Only once **both** admin devices log in over the tunnel:

1. NCLOUD › **Server › ACG**, select `roverhub`, **Set ACG rules**.
2. **Inbound**: delete the **TCP 22** rule (the office IP). Keep 80, 443, 3478/udp,
   8189/udp, 51820/udp and ICMP.
3. **Apply**.

Check: `ssh root@211.188.60.30` must now **time out**, `ssh root@10.66.0.1` must work, and
the outside smoke test (§9.6) reports `TCP 22 closed`.

**Done 2026-12-11.** Both devices registered and tested, the rule deleted, smoke 24/24.

If both admin devices are ever lost: add a temporary TCP 22 rule for one IP `/32` in the
ACG, log in, register a new device, delete the rule again. Without any working SSH key,
NCLOUD's console access is the last resort.

### 11.5 Remove a lost device

```bash
wg set wg0 peer '<its WireGuard public key>' remove      # live; others stay connected
# then delete its [Peer] block from /etc/wireguard/wg0.conf,
# and its line from /root/.ssh/authorized_keys
```

## 12. Running it day to day

Log in: tunnel on, `ssh root@10.66.0.1`. Then:

```bash
cd /opt/roverhub/src
C="docker compose -p roverhub-cloud -f infra/cloud/docker-compose.yml --env-file /opt/roverhub/cloud.env"
```

### 12.1 Status and logs

| What | Command |
|---|---|
| Services running | `$C ps` (backend, caddy, coturn, mediamtx, mosquitto all `Up`; tts-ko, tts-en `Up (healthy)`) |
| Voices | `$C exec -T backend python -c "from control.tts import available_engine; print(available_engine())"` prints `melotts+kokoro` |
| Backend log | `$C logs --tail 100 -f backend` (also `caddy`, `mosquitto`, `mediamtx`, `coturn`) |
| Restart one service | `$C restart backend` |
| Data disk space | `df -h /opt/roverhub/data` |
| Tunnel devices | `wg show wg0 latest-handshakes` |
| Certificate expiry | from any PC, the command below |

```bash
echo | openssl s_client -connect roverhub.pictlab.co.kr:443 -servername roverhub.pictlab.co.kr 2>/dev/null | openssl x509 -noout -dates
```

Leave out `--env-file` and compose only warns that the variables are not set; the running
services still have them.

### 12.2 Deploy an update

Push the change to GitHub, then on the server run `deploy.sh` as in §9.6 (with the
branch or commit to deploy for each repo; after the merge, plain `deploy.sh` deploys
`master`). It refuses to run if a checkout has local edits or if the data disk is not
mounted. Then run the outside smoke test (§9.6).

### 12.3 Accounts

Normally from the console: **Org › Team** (owners and admins add people, set roles,
reset passwords, disable accounts). From the server, when needed:

```bash
$C exec -T backend python -m auth.manage list
ssh -t root@10.66.0.1 "cd /opt/roverhub/src && docker compose -p roverhub-cloud -f infra/cloud/docker-compose.yml --env-file /opt/roverhub/cloud.env exec backend python -m auth.manage reset-password <username>"
```

On an empty server (no copied data), the first owner is created the same way with
`create-owner <username> --name '<Full Name>'`. Run it yourself with `ssh -t`, so the
password prompt is in your own terminal and the password never passes through a chat or
a log. Everyone else is added from Org › Team.

### 12.3a Voices and memory

Spoken announcements need the two voice containers (added 2026-12-17; until then the server had
none, and every announcement failed with "nothing can speak"). They are the largest processes on the
server, about 2.8 GB (Korean) and 2.1 GB (English) once used, against 8 GB of RAM with the backend
already at about 2.3 GB. So the server has an 8 GB swap file (`/swapfile`, in `/etc/fstab`,
`vm.swappiness=10` in `/etc/sysctl.d/99-roverhub-swap.conf`), and each voice has a `mem_limit` so an
out-of-memory kill lands on a voice, not on the broker or the backend. The first start after a
rebuild downloads the model weights from Hugging Face (kept in the `tts_cache` volume afterwards); the
backend does not wait for it. If a voice is down, announcements in that language fail with an error
naming it, and nothing else is affected. Resizing the server to 16 GB would remove the need for swap.

### 12.4 Reboot

Everything comes back by itself. Checked 2026-12-11: the data disk unlocks and mounts a
few seconds into boot, `wg-quick@wg0` starts, Docker starts after it, and the containers
restart (`unless-stopped`). Wait until `systemctl is-system-running` says `running` before
checking `findmnt /opt/roverhub/data`.

### 12.5 Backups

**None yet.** As of 2026-12-11 the only other copy of the data is the office PC's (older,
and drifting). Nightly backups to the private Object Storage bucket `pict-lab-01` are a
follow-up item. The LUKS header backup and passphrase (§8.4) are what make a restored disk
readable.

## 13. Security checklist

| Item | State 2026-12-11 |
|---|---|
| Public ports | 80, 443, 3478/udp, 8189/udp, 51820/udp, ICMP only (smoke 24/24) |
| SSH | keys only, root password locked, reachable over the tunnel only |
| Data disk | LUKS2, passphrase in Bitwarden, header backup off the server |
| Secrets | only in `/opt/roverhub/cloud.env` (root, 600), never in git, an image, a chat or a log |
| Code access | four read-only deploy keys |
| Certificates | Let's Encrypt over HTTP, no DNS token on the server |
| ACG | `roverhub` only (`common` removed) |
| Protection | termination protection and storage return protection on |
| ☐ Test accounts | give strong passwords or disable (`owner`, `operator`, `technician`, `viewer`) |
| ☐ LUKS header file | move from the office PC's `Documents\roverhub-server-recovery` to the company folder / Bitwarden attachment, delete the local copy |
| ☐ `c2v.pem` | delete from the messenger; find out whether other servers use the same key |
| ☐ Backups | §12.5 |

## 14. Traps we hit

| Symptom | Cause | Fix |
|---|---|---|
| Create storage: "There is no server to add storage" | the form defaults to the XEN hypervisor | choose **KVM** (§4) |
| No "encrypt storage" choice | NCLOUD encrypts only if the boot disk was encrypted at server creation, and it was not offered | LUKS on the server (§8.3) |
| The new server had the `common` ACG | NCLOUD attaches it by default | remove it, keep `roverhub` only (§3) |
| Can't find the root password | it is under **Manage servers ▾ › Get admin password** | §8 |
| Storage return protection off | it was turned off to attach the disk | turn it back on (§4) |
| Mac: `id_ed25519 already exists. Overwrite (y/n)?` | the Mac already has a key | answer **n**, use the existing key (§11.1) |
| A screenshot showed WireGuard's `PrivateKey` | the edit window shows it | discard that tunnel, make a new one, send only the public key as text (§11.1) |
| Adding a device stopped every tunnel | `wg syncconf` without the private key | fixed in `add-peer.sh` (root `2f21213`); recover with `wg set wg0 private-key /etc/wireguard/wg0.key` (§9.1) |
| `deploy.sh: No such file or directory` | the server's root checkout was on a branch, not detached | `git checkout --detach origin/master` first (§9.4; cloud hosting is on `master` since 2026-12-13) |
| `deploy.sh` refuses: "local edits" | someone changed a file in `/opt/roverhub/src` by hand | commit the change in the repo, push it, then on the server `git checkout -- <file>` and deploy again |
| compose warns `"AUTH_SECRET" variable is not set` | a manual compose command without `--env-file` | add `--env-file /opt/roverhub/cloud.env`; harmless (§12.1) |
| Site says "No accounts yet" | empty data disk | copy the data (§10) or `create-owner` (§12.3) |
| Browser "Not secure" before the deploy | nothing listening on 80/443 yet | deploy; Caddy gets the certificates (§6) |
| `smoke.sh`: `cannot resolve roverhub.pictlab.co.kr` | Git Bash on Windows | `SMOKE_IP=211.188.60.30 infra/cloud/smoke.sh …` (§9.6) |
| `ssh root@211.188.60.30` times out | by design since §11.4 | tunnel on, `ssh root@10.66.0.1` |
| Robots online, video plays, but the console shows no live data (telemetry, state, robot "offline"); Caddy logs `dial tcp …:9001: connect: connection refused` for `/mqtt` | Mosquitto's websockets listener tried IPv6, which the container doesn't have, and opened nothing. Robots use 1883 and video doesn't use the broker, so only the browser broke | fixed in `infra/cloud/mosquitto.conf` (`socket_domain ipv4` on `listener 9001`, root `d00fcd1`, 2026-12-14). Check: `$C exec caddy wget -qO- http://mosquitto:9001/` says `Invalid argument`, not `Connection refused` |
| The in-server smoke test right after a deploy: `/api/healthz` and `/api/robots` → 502 | the backend was still starting | wait ~30 s; the outside smoke test (§9.6) is the one that counts |
| A data snapshot before a deploy stops with `tar: data: file changed as we read it` | the backend writes while `tar` reads | not an error (exit 1): `tar … || [ $? -eq 1 ]`. Don't stop the backend for it |

## Checks

| What | How | Expected (2026-12-11) |
|---|---|---|
| Outside view | `SMOKE_IP=211.188.60.30 infra/cloud/smoke.sh roverhub.pictlab.co.kr` from the office PC | 24 passed, 0 failed |
| Tunnel | `ping 10.66.0.1`; `ssh root@10.66.0.1` | replies; logs in |
| Public SSH | `ssh root@211.188.60.30` | times out |
| Passwords refused | over the tunnel: `ssh -o PreferredAuthentications=password -o PubkeyAuthentication=no root@10.66.0.1 true` | `Permission denied (publickey)` |
| Disks | `lsblk` | `vda` 50G, `vdb` 100G |
| Data disk encrypted and mounted | `findmnt /opt/roverhub/data; cryptsetup status roverhub-data` | `/dev/mapper/roverhub-data`, LUKS2 |
| Services | `$C ps` (§12) | 5 services `Up` |
| Browser live data | `$C exec caddy wget -qO- http://mosquitto:9001/` | `Invalid argument` (it answers), never `Connection refused` |
| Accounts | `$C exec -T backend python -m auth.manage list` | the copied users |
| ACG | console, `pict-lab-01` › Modify ACG | `roverhub` only, no TCP 22 |
| Protection | console, server and storage details | termination protection Enable; storage return protection Enable |
