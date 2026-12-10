"""Cloud mode on an edge device: the files that put it on the server's
WireGuard tunnel and close every video and relay port to the LAN.

deploy/go2rtc.cloud.yaml, deploy/edge-cloud-firewall.nft,
deploy/bridge.env.cloud.example, deploy/wg0.jetson.conf.example and
scripts/install_cloud_mode.sh. Nothing here touches a device: these check the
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
ENV = DEPLOY / "bridge.env.cloud.example"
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


# --- bridge .env --------------------------------------------------------------

def _env() -> dict[str, str]:
    out = {}
    for line in _code_lines(ENV):
        k, _, v = line.partition("=")
        out[k.strip()] = v.strip()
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


# --- WireGuard ----------------------------------------------------------------

def test_wg_example_is_the_device_side_of_the_tunnel():
    text = WG.read_text(encoding="utf-8")
    assert re.search(r"^Address = 10\.66\.0\.2/24$", text, re.M)
    assert re.search(r"^Endpoint = <VM public IP>:51820$", text, re.M)
    assert re.search(r"^AllowedIPs = 10\.66\.0\.1/32$", text, re.M)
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
    assert not re.search(r"^WIFI_REQUIRE_WG_HANDSHAKE", text, re.M)
    assert "WIFI_REQUIRE_WG_HANDSHAKE=wg0" in SCRIPT.read_text(encoding="utf-8")


def test_installer_suggests_the_server_alone_as_the_wifi_probe():
    src = SCRIPT.read_text(encoding="utf-8")
    assert 'WIFI_PROBE_TARGETS=\\"$VM_IP\\"' in src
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
    assert "apt-get install -y wireguard-tools nftables" in out
    assert "CLOUD_MQTT_URL=mqtt://10.66.0.1:1883" in out
    # The steps are an unquoted heredoc: a backtick or $() in them would run
    # here and cut the printed script short, silently but for stderr.
    assert r.stderr == "", r.stderr
    assert "PartOf=nftables.service" in out
    assert out.rstrip().find("systemctl try-restart roverhub-go2rtc.service") > 0


@pytest.mark.skipif(BASH is None, reason="no bash")
@pytest.mark.parametrize("args", [[], ["not-a-key", "203.0.113.7"], ["A" * 43 + "=", ""]])
def test_installer_refuses_bad_arguments(args):
    r = subprocess.run([BASH, SCRIPT.as_posix(), "--dry-run", *args],
                       capture_output=True, text=True, timeout=30)
    assert r.returncode != 0
