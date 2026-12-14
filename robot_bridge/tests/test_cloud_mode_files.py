"""Cloud mode on an edge device: the files that put it on the server's
WireGuard tunnel and close every video and relay port to the LAN.

deploy/go2rtc.cloud.yaml, deploy/edge-cloud-firewall.nft,
deploy/mode-cloud.env.example (and mode-dev.env.example),
deploy/wg0.jetson.conf.example and scripts/install_cloud_mode.sh. Nothing here touches a device: these check the
files' contract with each other and with the server (10.66.0.1 pulls RTSP from
this device at 10.66.0.2:8554, and the broker listens on 10.66.0.1:1883)."""
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

EDGE = Path(__file__).resolve().parents[2]
DEPLOY = EDGE / "deploy"
GO2RTC_CLOUD = DEPLOY / "go2rtc.cloud.yaml"
NFT = DEPLOY / "edge-cloud-firewall.nft"
ENV = DEPLOY / "mode-cloud.env.example"
DEV_ENV = DEPLOY / "mode-dev.env.example"
WG = DEPLOY / "wg0.jetson.conf.example"
FAILOVER = DEPLOY / "net-failover.conf.example"
SCRIPT = EDGE / "scripts" / "install_cloud_mode.sh"
BASH = shutil.which("bash")


def _code_lines(path: Path) -> list[str]:
    """Non-comment, non-blank lines, comments stripped."""
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            out.append(line)
    return out


# --- go2rtc -----------------------------------------------------------------

def test_go2rtc_cloud_config_parses_and_webrtc_is_loopback_only():
    cfg = yaml.safe_load(GO2RTC_CLOUD.read_text(encoding="utf-8"))
    assert cfg["webrtc"]["listen"] == "127.0.0.1:8555"
    # RTSP on every interface: the server pulls it over wg0, and the firewall
    # is what keeps the LAN out.
    assert cfg["rtsp"]["listen"] == ":8554"


def test_go2rtc_cloud_config_adds_no_streams_and_no_api():
    """A second -config is merged over go2rtc.yaml: it must only re-bind, never
    open the API or add a source."""
    cfg = yaml.safe_load(GO2RTC_CLOUD.read_text(encoding="utf-8"))
    assert set(cfg) <= {"rtsp", "webrtc", "log"}


# --- nftables -----------------------------------------------------------------

def _rules() -> list[str]:
    return [ln for ln in _code_lines(NFT) if ("accept" in ln or "drop" in ln)
            and not ln.startswith(("type ", "policy"))]


def _ports(rule: str) -> set[int]:
    m = re.search(r"dport\s+(\{[^}]*\}|\d+)", rule)
    if not m:
        return set()
    return {int(p) for p in re.findall(r"\d+", m.group(1))}


def test_nft_is_one_inet_table_that_reloads_cleanly():
    text = NFT.read_text(encoding="utf-8")
    assert "table inet roverhub_cloud" in text
    # Re-loading must replace the table, not stack a second copy of the rules.
    assert re.search(r"^\s*delete table inet roverhub_cloud", text, re.M)
    # The chain only filters; everything else on the host stays reachable (ssh).
    assert re.search(r"policy accept", text)


def test_nft_accepts_8554_only_from_the_server_on_wg0():
    accepts = [r for r in _rules() if r.endswith("accept") and 8554 in _ports(r)]
    assert accepts, "no rule lets the server pull RTSP"
    for r in accepts:
        assert 'iifname "wg0"' in r, r
        assert "ip saddr 10.66.0.1" in r, r
        assert _ports(r) == {8554}, r


def test_nft_never_accepts_8090_or_1984_except_on_loopback():
    for r in _rules():
        if not r.endswith("accept"):
            continue
        ports = _ports(r)
        if not ports:
            # A port-less accept must be the loopback one, and nothing broader.
            assert r == 'iifname "lo" accept', r
        assert not ports & {8090, 1984, 8555}, r


def test_nft_drops_every_video_and_relay_port_after_the_accepts():
    rules = _rules()
    drops = [i for i, r in enumerate(rules) if r.endswith("drop")]
    dropped = set().union(*(_ports(rules[i]) for i in drops)) if drops else set()
    assert {8554, 8555, 8090, 1984} <= dropped
    # Every tcp drop rule comes after the accepts, or the server is locked out.
    last_accept = max(i for i, r in enumerate(rules) if r.endswith("accept"))
    assert min(drops) > last_accept
    assert any(r.startswith("tcp dport") for r in (rules[i] for i in drops))


# --- the mode files (robot_bridge/mode-cloud.env, mode-dev.env) ------------------

MODE_SETTINGS = {"CLOUD_MQTT_URL", "CLOUD_API_URL", "CLOUD_API_KEY", "VIDEO_STREAM_HOST"}


def _env(path: Path = ENV) -> dict[str, str]:
    """Values unquoted: the files are sourced as shell, every value single-quoted."""
    out = {}
    for line in _code_lines(path):
        k, _, v = line.partition("=")
        v = v.strip()
        assert v.startswith("'") and v.endswith("'"), line
        out[k.strip()] = v[1:-1]
    return out


def test_bridge_env_points_at_the_tunnel_and_keeps_8090_on_loopback():
    env = _env()
    assert env["CLOUD_MQTT_URL"] == "mqtt://10.66.0.1:1883"
    assert env["VIDEO_STREAM_HOST"] == "127.0.0.1"


def test_bridge_env_has_a_device_key_placeholder_not_a_key():
    env = _env()
    assert "CLOUD_API_KEY" in env  # the name robot_bridge/config.py reads
    assert env["CLOUD_API_KEY"] in ("", "CHANGE_ME")


def test_bridge_env_names_are_ones_the_bridge_reads():
    config = (EDGE / "robot_bridge" / "config.py").read_text(encoding="utf-8")
    for key in _env():
        assert f'"{key}"' in config, f"{key} is not read by robot_bridge/config.py"


def test_mode_files_hold_only_the_four_settings_that_differ():
    assert set(_env()) == MODE_SETTINGS
    # Dev has no CLOUD_API_URL: the bridge derives http://<broker host>:8000.
    assert set(_env(DEV_ENV)) == MODE_SETTINGS - {"CLOUD_API_URL"}


def test_dev_mode_file_is_todays_dev_setup():
    env = _env(DEV_ENV)
    assert env["CLOUD_MQTT_URL"] == "mqtt://roverhub-cloud:1884"
    assert env["VIDEO_STREAM_HOST"] == "0.0.0.0"
    assert env["CLOUD_API_KEY"] == ""


def test_mode_files_are_gitignored_on_the_device():
    ignore = (EDGE / ".gitignore").read_text(encoding="utf-8")
    assert "robot_bridge/mode-*.env" in ignore and ".env.bak" in ignore


# --- WireGuard ----------------------------------------------------------------

def test_wg_example_is_the_device_side_of_the_tunnel():
    text = WG.read_text(encoding="utf-8")
    assert re.search(r"^Address = 10\.66\.0\.2/24$", text, re.M)
    assert re.search(r"^Endpoint = <VM public IP>:51820$", text, re.M)
    # The whole tunnel /24: dev mode reaches the developer computers through it.
    assert re.search(r"^AllowedIPs = 10\.66\.0\.0/24$", text, re.M)
    assert re.search(r"^PersistentKeepalive = 25$", text, re.M)
    assert re.search(r"^PublicKey = <VM public key>$", text, re.M)
    # The device's private key stays in its own file, never in the config.
    assert not re.search(r"^PrivateKey", text, re.M)


def test_failover_example_documents_the_server_alone_as_the_wifi_probe():
    """net_failover passes a link if ANY target answers, so `gateway` next to
    the server would hide a WiFi that reaches its router but not the server."""
    text = FAILOVER.read_text(encoding="utf-8")
    assert '#WIFI_PROBE_TARGETS="<VM public IP>"' in text
    assert "gateway <VM public IP>" not in text
    assert "ICMP echo" in text


def test_failover_example_documents_the_handshake_check_off_by_default():
    """A ping to the server does not prove WireGuard's UDP gets through
    (spec 8.1): cloud mode also asks for a recent handshake, opt-in."""
    text = FAILOVER.read_text(encoding="utf-8")
    assert "#WIFI_REQUIRE_WG_HANDSHAKE=wg0" in text
    assert "#WG_HANDSHAKE_MAX_AGE_S=180" in text
    # They belong in the cloud overlay, not the base conf (dev mode keeps them off).
    assert "/etc/roverhub-net-failover.cloud.conf" in text
    assert not re.search(r"^WIFI_REQUIRE_WG_HANDSHAKE", text, re.M)
    assert "WIFI_REQUIRE_WG_HANDSHAKE=wg0" in SCRIPT.read_text(encoding="utf-8")


def test_installer_writes_the_server_alone_as_the_cloud_wifi_probe():
    src = SCRIPT.read_text(encoding="utf-8")
    assert 'WIFI_PROBE_TARGETS="$VM_IP"' in src
    assert "WIFI_REQUIRE_WG_HANDSHAKE=wg0" in src
    assert "/etc/roverhub-net-failover.cloud.conf" in src
    assert "gateway $VM_IP" not in src


@pytest.mark.skipif(shutil.which("git") is None, reason="no git")
def test_installer_is_executable_in_git():
    r = subprocess.run(["git", "ls-files", "-s", "scripts/install_cloud_mode.sh"],
                       cwd=EDGE, capture_output=True, text=True)
    assert r.stdout.startswith("100755 "), r.stdout


def test_firewall_unit_follows_nftables_restarts():
    src = SCRIPT.read_text(encoding="utf-8")
    assert "After=nftables.service" in src
    assert "PartOf=nftables.service" in src


def test_no_paste_as_root_instructions():
    """Printed steps come wrapped in one `sudo bash <<'...'` block, not as lines
    to paste into a root shell."""
    src = SCRIPT.read_text(encoding="utf-8")
    assert "sudo -i" not in src
    assert "sudo bash <<'ROVERHUB_CLOUD_MODE'" in src


# --- installer ----------------------------------------------------------------

@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_parses():
    r = subprocess.run([BASH, "-n", SCRIPT.as_posix()], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_installer_is_lf():
    assert b"\r\n" not in SCRIPT.read_bytes()
    assert SCRIPT.read_bytes().startswith(b"#!/usr/bin/env bash\n")


def test_installer_never_prints_or_copies_the_private_key():
    src = SCRIPT.read_text(encoding="utf-8")
    m = re.search(r'^KEY_FILE="([^"]+)"', src, re.M)
    assert m, "the private key path should be named once, as KEY_FILE"
    key_path = m.group(1)
    for line in src.splitlines():
        code = line.split("#", 1)[0] if not line.lstrip().startswith("#") else ""
        refs_key = "KEY_FILE" in code or key_path in code
        if not refs_key:
            continue
        assert not re.search(r"\b(cat|cp|scp|tee|echo|printf|base64|xxd|less|more|head|tail)\b", code), line
    # wg genkey's output goes straight to the file, never through a pipe or stdout.
    for line in src.splitlines():
        if "wg genkey" in line and not line.lstrip().startswith("#"):
            assert re.search(r"wg genkey\s*>", line), line
    assert "PrivateKey" not in src


def test_installer_wires_go2rtc_after_the_tunnel_with_both_configs():
    src = SCRIPT.read_text(encoding="utf-8")
    assert "After=wg-quick@wg0.service" in src
    assert "go2rtc.cloud.yaml" in src
    assert "systemctl enable --now wg-quick@wg0" in src
    assert "edge-cloud-firewall.nft" in src
    assert "sudo -n true" in src  # prints the commands where sudo wants a password


def test_installer_never_turns_cloud_mode_on():
    """roverhub-mode turns it on and off; the installer only stages it."""
    code = [ln for ln in _code_lines(SCRIPT) if not ln.startswith("echo ")]
    for line in code:
        assert "enable --now $FW_UNIT" not in line and "restart $FW_UNIT" not in line, line
        assert "roverhub-go2rtc.service.d" not in line, line      # the live drop-in dir
        assert "restart roverhub-bridge" not in line, line
        assert not re.search(r"roverhub-mode (cloud|dev)\b", line), line
        assert not re.search(r">\s*/etc/roverhub/mode\b", line), line


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_dry_run_prints_steps_without_running_them():
    r = subprocess.run(
        [BASH, SCRIPT.as_posix(), "--dry-run", "A" * 43 + "=", "203.0.113.7"],
        capture_output=True, text=True, timeout=30,
    )
    assert r.returncode == 0, r.stderr
    out = r.stdout
    assert "Endpoint = 203.0.113.7:51820" in out
    assert "PublicKey = " + "A" * 43 + "=" in out
    assert "pkgs wireguard-tools nftables" in out
    # Every install skips recommends: wireguard-tools' pulled a generic kernel
    # image and flash-kernel onto rover-jetson (2026-12-14).
    installs = re.findall(r"apt-get install [^;}|\n]*", out)
    assert installs and all("--no-install-recommends" in i for i in installs), installs
    assert "CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'" in out
    assert "Address = 10.66.0.2/24" in out and "AllowedIPs = 10.66.0.0/24" in out
    assert "install -m 644 /dev/stdin /etc/roverhub/go2rtc-cloud.conf" in out
    assert "WIFI_PROBE_TARGETS=\"203.0.113.7\"" in out
    assert "install -m 755" in out and "/usr/local/sbin/roverhub-mode init" in out
    # init (which moves .env's settings) before mode-cloud.env is made: a failed
    # init must not leave a device with only mode-cloud.env, which the bridge's
    # start would refuse.
    assert out.index("roverhub-mode init") < out.index("mode-cloud.env.example\"")
    # The steps are an unquoted heredoc: a backtick or $() in them would run
    # here and cut the printed script short, silently but for stderr.
    assert r.stderr == "", r.stderr
    assert "PartOf=nftables.service" in out
    assert "systemctl daemon-reload" in out


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_takes_the_robots_tunnel_address():
    r = subprocess.run(
        [BASH, SCRIPT.as_posix(), "--dry-run", "A" * 43 + "=", "203.0.113.7", "10.66.0.3"],
        capture_output=True, text=True, timeout=30,
    )
    assert r.returncode == 0, r.stderr
    assert "Address = 10.66.0.3/24" in r.stdout and "peer 10.66.0.3/32" in r.stdout


@pytest.mark.skipif(BASH is None, reason="no bash")
@pytest.mark.parametrize("args", [[], ["not-a-key", "203.0.113.7"], ["A" * 43 + "=", ""],
                                  ["A" * 43 + "=", "203.0.113.7", "10.66.0.10"],
                                  ["A" * 43 + "=", "203.0.113.7", "10.66.0.1"],
                                  ["A" * 43 + "=", "203.0.113.7", "10.66.0.2", "extra"]])
def test_installer_refuses_bad_arguments(args):
    r = subprocess.run([BASH, SCRIPT.as_posix(), "--dry-run", *args],
                       capture_output=True, text=True, timeout=30)
    assert r.returncode != 0


def _package_step(tmp_path, *, kernel_has_wireguard):
    """Run the installer's step 1 (packages) with stub apt-get and modprobe;
    returns the apt-get calls."""
    out = subprocess.run(
        [BASH, SCRIPT.as_posix(), "--dry-run", "A" * 43 + "=", "203.0.113.7"],
        capture_output=True, text=True, timeout=30,
    ).stdout
    step = out[out.index("# 1. Packages"):out.index("# 2. The device key pair")]
    # Stubs as shell functions (a stub dir on PATH breaks on Windows, where its
    # C:/ path holds a colon), and an empty PATH: no wg, nft or wireguard-go,
    # so every install runs.
    # Installing wireguard-go makes /usr/bin/wireguard, as Ubuntu's package
    # does -- not wireguard-go. PATH is relative for the same colon reason.
    stubs = (
        'CHMOD="$(command -v chmod)" MKDIR="$(command -v mkdir)"\n'
        'install() { "$MKDIR" -p "${@: -1}"; }\n'
        'apt-get() { echo "$*" >> apt.log;\n'
        '  case "$*" in *wireguard-go*)'
        " printf '#!/bin/sh\\n' > bin/wireguard; \"$CHMOD\" +x bin/wireguard;; esac; }\n"
        f"modprobe() {{ return {0 if kernel_has_wireguard else 1}; }}\n"
        'systemctl() { echo "systemctl $*" >> systemctl.log; }\n'
        "export PATH=bin WG_DROPIN=dropin/userspace.conf\n"
    )
    (tmp_path / "bin").mkdir()
    r = subprocess.run([BASH, "-c", stubs + step], cwd=tmp_path,
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
    log = tmp_path / "apt.log"
    return log.read_text().splitlines() if log.exists() else []


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_adds_wireguard_go_for_a_kernel_without_wireguard(tmp_path):
    # NVIDIA's Jetson kernel has CONFIG_WIREGUARD unset: wg-quick needs wireguard-go.
    calls = _package_step(tmp_path, kernel_has_wireguard=False)
    assert calls == ["install -y --no-install-recommends wireguard-tools nftables",
                     "install -y --no-install-recommends wireguard-go"], calls
    # wg-quick looks for `wireguard-go`; Ubuntu ships `wireguard`. The drop-in
    # names the real program, or wg0 fails "Unknown device type".
    dropin = (tmp_path / "dropin" / "userspace.conf").read_text()
    assert dropin.startswith("[Service]\n"), dropin
    assert "WG_QUICK_USERSPACE_IMPLEMENTATION=bin/wireguard\n" in dropin, dropin
    assert "daemon-reload" in (tmp_path / "systemctl.log").read_text()


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_skips_wireguard_go_when_the_kernel_has_it(tmp_path):
    calls = _package_step(tmp_path, kernel_has_wireguard=True)
    assert calls == ["install -y --no-install-recommends wireguard-tools nftables"], calls
    assert not (tmp_path / "dropin").exists()


def _perception_step(tmp_path, unit_text):
    """Run the installer's step 7c (perception's unit) against a unit file in
    tmp_path; returns (the unit's text afterwards, systemctl calls)."""
    out = subprocess.run(
        [BASH, SCRIPT.as_posix(), "--dry-run", "A" * 43 + "=", "203.0.113.7"],
        capture_output=True, text=True, timeout=30,
    ).stdout
    step = out[out.index("# 7c."):out.index("# 8. Move the device")]
    unit = tmp_path / "roverhub-perception.service"
    if unit_text is not None:
        unit.write_text(unit_text)
    stubs = (
        'install() { cp "${@: -2:1}" "${@: -1}"; }\n'
        'systemctl() { echo "$*" >> systemctl.log; }\n'
        "export PERCEPTION_UNIT=roverhub-perception.service\n"
    )
    r = subprocess.run([BASH, "-c", stubs + step], cwd=tmp_path,
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
    log = tmp_path / "systemctl.log"
    return (unit.read_text() if unit.exists() else None,
            log.read_text().splitlines() if log.exists() else [])


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_replaces_a_perception_unit_that_predates_modes(tmp_path):
    # rover-jetson, 2026-12-14: the console's switch refused cloud because
    # perception's unit started main.py directly and would stay on dev.
    text, calls = _perception_step(
        tmp_path, "ExecStart=/home/rover/roverhub/roverhub-edge/perception/.venv/bin/python main.py\n")
    assert text == (EDGE / "deploy" / "roverhub-perception.service").read_text()
    assert "start_perception.sh" in text
    assert calls == ["daemon-reload"]  # loaded, never restarted here


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_installer_leaves_a_current_perception_unit_and_a_missing_one(tmp_path):
    current = "ExecStart=/somewhere/perception/start_perception.sh\n"
    assert _perception_step(tmp_path, current) == (current, [])
    missing = tmp_path / "none"
    missing.mkdir()
    assert _perception_step(missing, None) == (None, [])


ROAM = EDGE / "deploy" / "90-roverhub-wg-roam"


def _roam(tmp_path, iface, action, route, *, enabled=True):
    """Run the dispatcher hook with stub ip/systemctl/logger; returns the
    systemctl calls other than is-enabled."""
    conf = tmp_path / "wg0.conf"
    conf.write_text("[Peer]\nEndpoint = 203.0.113.7:51820\n")
    stubs = (
        f"ip() {{ echo '{route}'; }}\n"
        'systemctl() { case "$1" in is-enabled) return '
        f"{0 if enabled else 1};; *) echo \"$*\" >> systemctl.log;; esac; }}\n"
        "logger() { :; }\n"
        'systemd-run() { echo "$*" >> rechecks.log; }\n'
        "export ROVERHUB_WG_CONF=wg0.conf ROVERHUB_WG_STATE=state\n"
    )
    script = ROAM.read_text().replace("#!/bin/sh\n", "", 1)
    r = subprocess.run([BASH, "-c", stubs + script, "hook", iface, action], cwd=tmp_path,
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
    log = tmp_path / "systemctl.log"
    out = log.read_text().splitlines() if log.exists() else []
    if log.exists():
        log.unlink()
    return out


WIFI = "203.0.113.7 via 10.0.12.1 dev wlP1p1s0 src 10.0.12.116 uid 0"
LTE = "203.0.113.7 via 192.168.0.1 dev usb0 src 192.168.0.176 uid 0"
RESTART = ["restart --no-block wg-quick@wg0"]


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_roam_hook_restarts_the_tunnel_only_when_the_route_moves(tmp_path):
    # rover-jetson, 2026-12-14: WiFi off -> LTE, and back, each left the
    # userspace tunnel sending from the old network until a restart.
    assert _roam(tmp_path, "wlP1p1s0", "up", WIFI) == RESTART     # first look
    assert _roam(tmp_path, "enx0", "up", WIFI) == []               # nothing moved
    assert _roam(tmp_path, "wlP1p1s0", "down", LTE) == RESTART     # WiFi off
    assert _roam(tmp_path, "usb0", "dhcp4-change", LTE) == []
    assert _roam(tmp_path, "wlP1p1s0", "up", WIFI) == RESTART      # WiFi back


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_roam_hook_ignores_its_own_tunnel_other_actions_and_a_disabled_tunnel(tmp_path):
    assert _roam(tmp_path, "wg0", "up", LTE) == []
    assert _roam(tmp_path, "wlP1p1s0", "pre-up", LTE) == []
    assert _roam(tmp_path, "wlP1p1s0", "down", LTE, enabled=False) == []
    assert not (tmp_path / "state").exists()


def test_roam_hook_is_lf_and_installed_only_with_userspace_wireguard():
    assert b"\r" not in ROAM.read_bytes()
    text = SCRIPT.read_text()
    step = text[text.index("# 3b."):text.index("# 4.", text.index("# 3b."))]
    assert 'if [ -f "\\$WG_DROPIN" ]' in step and "90-roverhub-wg-roam" in step
    assert 'rm -f "\\$WG_ROAM"' in step


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_roam_hook_looks_again_after_an_event_but_a_recheck_does_not_chain(tmp_path):
    # rover-jetson, 2026-12-14: WiFi came back, the event beat its route, and
    # the hook saw nothing to do; a second look 8 s later catches it.
    assert _roam(tmp_path, "wlP1p1s0", "up", LTE) == RESTART
    log = tmp_path / "rechecks.log"
    first = log.read_text().splitlines()
    assert len(first) == 1 and "--on-active=8" in first[0] and first[0].endswith("recheck up")
    log.unlink()
    assert _roam(tmp_path, "recheck", "up", WIFI) == RESTART   # the route moved meanwhile
    assert not log.exists()                                     # no recheck of a recheck


WATCH = EDGE / "deploy" / "roverhub-wg-watch"


def _watch(tmp_path, *, now, handshake, enabled=True):
    stubs = (
        f"date() {{ echo {now}; }}\n"
        f"wg() {{ echo 'PEERKEY= {handshake}'; }}\n"
        'systemctl() { case "$1" in is-enabled) return '
        f"{0 if enabled else 1};; *) echo \"$*\" >> systemctl.log;; esac; }}\n"
        "logger() { :; }\n"
        "export ROVERHUB_WG_WATCH_STATE=watch-state\n"
    )
    script = WATCH.read_text().replace("#!/bin/sh\n", "", 1)
    r = subprocess.run([BASH, "-c", stubs + script], cwd=tmp_path,
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr
    log = tmp_path / "systemctl.log"
    out = log.read_text().splitlines() if log.exists() else []
    if log.exists():
        log.unlink()
    return out


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_wg_watch_restarts_a_quiet_tunnel_once_per_window(tmp_path):
    assert _watch(tmp_path, now=10_000, handshake=9_900) == []        # 100 s: healthy
    assert _watch(tmp_path, now=10_000, handshake=9_700) == RESTART   # 300 s: quiet
    assert _watch(tmp_path, now=10_030, handshake=9_700) == []        # just restarted
    assert _watch(tmp_path, now=10_060, handshake=0) == []            # no handshake yet, still waiting
    assert _watch(tmp_path, now=10_230, handshake=0) == RESTART       # still none: again
    assert _watch(tmp_path, now=10_260, handshake=10_250) == []       # back


@pytest.mark.skipif(BASH is None, reason="no bash")
def test_wg_watch_leaves_a_disabled_tunnel_alone(tmp_path):
    assert _watch(tmp_path, now=10_000, handshake=0, enabled=False) == []


def test_wg_watch_files_are_lf_and_installed_with_the_roam_hook():
    for name in ("roverhub-wg-watch", "roverhub-wg-watch.service", "roverhub-wg-watch.timer"):
        assert b"\r" not in (EDGE / "deploy" / name).read_bytes(), name
    text = SCRIPT.read_text()
    step = text[text.index("# 3b."):text.index("# 4.", text.index("# 3b."))]
    assert "enable --now roverhub-wg-watch.timer" in step
    assert "disable --now roverhub-wg-watch.timer" in step
