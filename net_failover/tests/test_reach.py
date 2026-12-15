"""net_failover/reach.py: the one "WiFi reaches a console" check (spec 8.4).
No real socket is ever opened: every connect is a fake."""
import importlib.util
import os
import sys
from pathlib import Path

import pytest

import reach
from reach import (
    ReachPaths,
    broker_from_device,
    console_target,
    console_target_from_device,
    env_value,
    hosts_lookup,
    parse_endpoint,
    server_public_from_device,
    tcp_through,
    wifi_reaches_console,
)

EDGE = Path(__file__).resolve().parents[2]
REACH_PY = EDGE / "net_failover" / "reach.py"
HELPER = EDGE / "scripts" / "roverhub-net"

WG_CONF = """\
[Interface]
Address = 10.66.0.2/24
PostUp = wg set %i private-key /etc/wireguard/roverhub-wg.key

[Peer]
PublicKey = AAAA
Endpoint = 203.0.113.7:51820
AllowedIPs = 10.66.0.0/24
"""


def _device(tmp_path, *, mode=None, dev_url=None, cloud_url=None, env_url=None,
            hosts="127.0.0.1 localhost\n", wg=WG_CONF, cloud_extra=""):
    bridge = tmp_path / "robot_bridge"
    bridge.mkdir()
    (bridge / ".env").write_text(
        "ROBOT_ID=atlas\n" + (f"CLOUD_MQTT_URL={env_url}\n" if env_url else ""), encoding="utf-8")
    if dev_url:
        (bridge / "mode-dev.env").write_text(f"CLOUD_MQTT_URL='{dev_url}'\n", encoding="utf-8")
    if cloud_url:
        (bridge / "mode-cloud.env").write_text(f"CLOUD_MQTT_URL='{cloud_url}'\n{cloud_extra}", encoding="utf-8")
    mode_file = tmp_path / "mode"
    if mode is not None:
        mode_file.write_text(mode + "\n", encoding="utf-8")
    (tmp_path / "hosts").write_text(hosts, encoding="utf-8")
    wg_file = tmp_path / "wg0.conf"
    if wg is not None:
        wg_file.write_text(wg, encoding="utf-8")
    return ReachPaths(hosts=tmp_path / "hosts", bridge_env=bridge / ".env", mode_file=mode_file,
                      wg_files=[wg_file])


class FakeConnect:
    """Succeeds only for the (host, port) pairs given; records every call."""

    def __init__(self, *ok):
        self.ok = set(ok)
        self.calls = []

    def __call__(self, iface, host, port, timeout_s):
        self.calls.append((iface, host, port, timeout_s))
        return (host, port) in self.ok


# --- console_target ------------------------------------------------------------------

def test_console_target_lan_broker():
    assert console_target("10.0.10.117", 1884, None) == ("10.0.10.117", 1884)
    assert console_target("10.0.10.117", 1884, "203.0.113.7") == ("10.0.10.117", 1884)


def test_console_target_tunnel_broker_uses_server_443():
    assert console_target("10.66.0.10", 1884, "203.0.113.7") == ("203.0.113.7", 443)
    assert console_target("10.66.0.1", 1883, "203.0.113.7") == ("203.0.113.7", 443)


def test_console_target_tunnel_broker_without_server_is_none():
    assert console_target("10.66.0.10", 1884, None) is None
    assert console_target("10.66.0.1", 1883, "") is None


def test_console_target_name_is_outside_the_tunnel():
    assert console_target("broker.example", 1883, None) == ("broker.example", 1883)


# --- reading the device ------------------------------------------------------------

def test_env_value_reads_like_dotenv_and_the_mode_files():
    text = ("# CLOUD_MQTT_URL=mqtt://commented:1\n"
            "CLOUD_MQTT_URL=mqtt://first:1\n"
            "export CLOUD_MQTT_URL='mqtt://quoted:1884' \r\n"
            "OTHER=x\n")
    assert env_value(text, "CLOUD_MQTT_URL") == "mqtt://quoted:1884"
    assert env_value('A="b c" \n', "A") == "b c"
    assert env_value("A=b # note\n", "A") == "b"
    assert env_value("A=b#c\n", "A") == "b#c"
    assert env_value("B=1\n", "A") is None


def test_hosts_lookup_last_line_wins_and_comments_ignored():
    text = ("# 10.9.9.9 roverhub-cloud\n"
            "10.0.10.117 roverhub-cloud\n"
            "10.66.0.10 other roverhub-cloud # the tunnel PC\n"
            "10.1.1.1 roverhub-cloudy\n")
    assert hosts_lookup(text, "roverhub-cloud") == "10.66.0.10"
    assert hosts_lookup(text, "absent") is None


def test_broker_dev_mode_resolves_roverhub_cloud_from_hosts(tmp_path):
    p = _device(tmp_path, mode="dev", dev_url="mqtt://roverhub-cloud:1884",
                hosts="127.0.0.1 localhost\n10.0.10.117 roverhub-cloud\n")
    assert broker_from_device(p.hosts, p.bridge_env, p.mode_file) == ("10.0.10.117", 1884)


def test_broker_cloud_mode_ignores_a_leftover_hosts_entry(tmp_path):
    p = _device(tmp_path, mode="cloud", dev_url="mqtt://roverhub-cloud:1884",
                cloud_url="mqtt://10.66.0.1:1883", hosts="10.0.10.117 roverhub-cloud\n")
    assert broker_from_device(p.hosts, p.bridge_env, p.mode_file) == ("10.66.0.1", 1883)


def test_broker_no_mode_word_with_dev_file_is_dev(tmp_path):
    p = _device(tmp_path, dev_url="mqtt://10.0.10.117:1884", env_url="mqtt://ignored:1")
    assert broker_from_device(p.hosts, p.bridge_env, p.mode_file) == ("10.0.10.117", 1884)


def test_broker_unmigrated_device_reads_env_and_default_port(tmp_path):
    p = _device(tmp_path, env_url="mqtt://10.0.12.5")
    assert broker_from_device(p.hosts, p.bridge_env, p.mode_file) == ("10.0.12.5", 1883)


def test_broker_unresolved_name_is_kept(tmp_path):
    p = _device(tmp_path, mode="dev", dev_url="mqtt://roverhub-cloud:1884")
    assert broker_from_device(p.hosts, p.bridge_env, p.mode_file) == ("roverhub-cloud", 1884)


def test_broker_missing_is_lookup_error(tmp_path):
    p = _device(tmp_path)
    with pytest.raises(LookupError):
        broker_from_device(p.hosts, p.bridge_env, p.mode_file)


def test_parse_endpoint_forms():
    assert parse_endpoint(WG_CONF) == "203.0.113.7"
    assert parse_endpoint("endpoint=198.51.100.4:51820\n") == "198.51.100.4"     # NetworkManager
    assert parse_endpoint("Endpoint = [2001:db8::1]:51820\n") == "2001:db8::1"
    assert parse_endpoint("Endpoint = vpn.example.org:51820\n") == "vpn.example.org"
    assert parse_endpoint("# Endpoint = 1.2.3.4:1\nPublicKey = x\n") is None
    assert parse_endpoint("Endpoint = $(reboot):1\n") is None


def test_server_public_from_mode_cloud_env_first(tmp_path):
    p = _device(tmp_path, cloud_url="mqtt://10.66.0.1:1883", cloud_extra="Endpoint='192.0.2.9:51820'\n")
    assert server_public_from_device(p) == "192.0.2.9"


def test_server_public_from_wg0_profile(tmp_path):
    p = _device(tmp_path, cloud_url="mqtt://10.66.0.1:1883")
    assert server_public_from_device(p) == "203.0.113.7"
    none = tmp_path / "none"
    none.mkdir()
    assert server_public_from_device(_device(none, wg=None)) is None


def test_console_target_from_device_tunnel_dev(tmp_path):
    p = _device(tmp_path, mode="dev", dev_url="mqtt://roverhub-cloud:1884",
                hosts="10.66.0.10 roverhub-cloud\n")
    assert console_target_from_device(p) == ("203.0.113.7", 443)


# --- tcp_through ------------------------------------------------------------------------

def test_tcp_through_uses_the_given_iface_and_2s():
    fake = FakeConnect(("10.0.10.117", 1884))
    assert tcp_through("wlP1p1s0", "10.0.10.117", 1884, connect=fake)
    assert fake.calls == [("wlP1p1s0", "10.0.10.117", 1884, 2.0)]


@pytest.mark.parametrize("iface,host,port", [("", "h", 1), ("wl an", "h", 1), ("a" * 16, "h", 1),
                                             ("wlan0", "", 1), ("wlan0", "h", 0), ("wlan0", "h", 70000)])
def test_tcp_through_refuses_bad_input_without_connecting(iface, host, port):
    fake = FakeConnect((host, port))
    assert not tcp_through(iface, host, port, connect=fake)
    assert fake.calls == []


def test_tcp_through_a_raising_connect_is_false():
    def boom(*_):
        raise RuntimeError("x")
    assert tcp_through("wlan0", "h", 1, connect=boom) is False


def test_tcp_through_real_socket_failure_is_false(monkeypatch):
    # No network: getaddrinfo fails -> False, never an exception.
    def no_dns(*_a, **_k):
        raise OSError("no dns")
    monkeypatch.setattr(reach.socket, "getaddrinfo", no_dns)
    assert tcp_through("wlan0", "broker.example", 1883) is False


# --- wifi_reaches_console ---------------------------------------------------------------

def test_lan_broker_reachable_without_internet(tmp_path):
    # The booth: the WiFi reaches the dev laptop's broker and nothing else.
    p = _device(tmp_path, mode="dev", dev_url="mqtt://roverhub-cloud:1884",
                hosts="192.168.8.20 roverhub-cloud\n")
    fake = FakeConnect(("192.168.8.20", 1884))
    assert wifi_reaches_console("wlP1p1s0", p, connect=fake) is True
    assert [c[:3] for c in fake.calls] == [("wlP1p1s0", "192.168.8.20", 1884)]


def test_uplinkless_wifi_fails_the_check(tmp_path):
    # rover_WIFI: associated, reaches nothing.
    p = _device(tmp_path, mode="cloud", cloud_url="mqtt://10.66.0.1:1883")
    fake = FakeConnect()
    assert wifi_reaches_console("wlP1p1s0", p, connect=fake) is False
    assert [c[1:3] for c in fake.calls] == [("203.0.113.7", 443)]


def test_tunnel_broker_with_no_server_address_is_false_without_connecting(tmp_path):
    p = _device(tmp_path, mode="cloud", cloud_url="mqtt://10.66.0.1:1883", wg=None)
    fake = FakeConnect(("10.66.0.1", 1883))
    assert wifi_reaches_console("wlP1p1s0", p, connect=fake) is False
    assert fake.calls == []


def test_works_with_only_iface(monkeypatch, tmp_path):
    # The helper calls module.wifi_reaches_console(iface): paths default to the device's.
    p = _device(tmp_path, mode="dev", dev_url="mqtt://10.0.10.117:1884")
    monkeypatch.setattr(reach, "HOSTS", p.hosts)
    monkeypatch.setattr(reach, "MODE_FILE", p.mode_file)
    monkeypatch.setattr(reach, "WG_FILES", tuple(p.wg_files))
    monkeypatch.setattr(reach, "BRIDGE_DIR", str(p.bridge_env.parent))
    seen = []
    monkeypatch.setattr(reach, "_connect_bound", lambda *a: seen.append(a) or True)
    assert wifi_reaches_console("wlP1p1s0") is True
    assert seen == [("wlP1p1s0", "10.0.10.117", 1884, 2.0)]


def test_default_paths_are_the_devices():
    p = ReachPaths()
    assert p.hosts == Path("/etc/hosts")
    assert p.mode_file == Path("/etc/roverhub/mode")
    assert Path("/etc/wireguard/wg0.conf") in p.wg_files
    assert p.bridge_env.name == ".env" and p.bridge_env.parent.name == "robot_bridge"


def test_reach_uses_only_the_stdlib():
    import ast
    tree = ast.parse(REACH_PY.read_text(encoding="utf-8"))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names |= {a.name.split(".")[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            assert node.level == 0 and node.module != "__future__", "no relative or __future__ imports"
            names.add(node.module.split(".")[0])
    stdlib = getattr(sys, "stdlib_module_names", None)
    if stdlib is not None:
        assert names <= set(stdlib), names - set(stdlib)
    assert "dataclasses" not in names    # loaded by path, with no sys.modules entry


def test_loads_through_the_helpers_own_loader(monkeypatch):
    """The Task 7 <-> Task 9 contract: roverhub-net's load_reach() finds this
    file (the repo fallback, not root) and calls it with the iface alone."""
    spec = importlib.util.spec_from_loader(
        "roverhub_net_under_test",
        importlib.machinery.SourceFileLoader("roverhub_net_under_test", str(HELPER)))
    helper = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(helper)
    monkeypatch.setattr(helper, "_is_root", lambda: False)
    monkeypatch.setattr(helper, "REACH_INSTALLED", Path(os.devnull) / "absent" / "reach.py")
    module = helper.load_reach()
    assert module is not None
    assert Path(module.__file__).resolve() == REACH_PY.resolve()
    assert callable(module.wifi_reaches_console)
    # And the helper's own call path, with no device files: False, no exception.
    monkeypatch.setattr(module, "BRIDGE_DIR", str(Path(os.devnull) / "absent"))
    monkeypatch.setattr(module, "_connect_bound", lambda *a: True)
    assert module.wifi_reaches_console("wlP1p1s0") is False
