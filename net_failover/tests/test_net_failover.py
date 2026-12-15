"""The pure parts of net_failover: route parsing, interface detection, the
hysteresis and the route commands. Nothing here runs `ip` or `ping`."""
from pathlib import Path

import pytest

from net_failover import (
    LTE,
    WIFI,
    Decider,
    HandshakeGate,
    Route,
    Settings,
    Want,
    current_ours,
    detect_lte,
    detect_wifi,
    parse_default_routes,
    parse_env_file,
    parse_iface_addrs,
    parse_latest_handshakes,
    read_mode,
    route_commands,
    rp_filter,
    system_routes,
    targets_for,
    want_route,
    with_mode_overlay,
)

# What the Jetson shows with the office WiFi, a tethered phone and our route.
ROUTES = """\
default via 10.77.0.1 dev wlP1p1s0 metric 10
default via 192.168.42.129 dev usb0 proto dhcp metric 100
default via 10.0.12.1 dev wlP1p1s0 proto dhcp metric 600
default dev wwan0 proto static scope link metric 700
"""

ADDRS = """\
1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever preferred_lft forever
2: eth0    inet 192.168.5.10/24 brd 192.168.5.255 scope global eth0\\       valid_lft forever
3: wlP1p1s0    inet 10.0.12.116/22 brd 10.0.15.255 scope global dynamic wlP1p1s0\\       valid_lft 3000sec
4: usb0    inet 192.168.42.17/24 brd 192.168.42.255 scope global dynamic usb0\\       valid_lft 3000sec
5: tailscale0    inet 100.101.102.103/32 scope global tailscale0\\       valid_lft forever
"""


def test_parse_default_routes():
    routes = parse_default_routes(ROUTES)
    assert routes == [
        Route("wlP1p1s0", "10.77.0.1", 10),
        Route("usb0", "192.168.42.129", 100),
        Route("wlP1p1s0", "10.0.12.1", 600),
        Route("wwan0", None, 700),
    ]


def test_parse_default_routes_skips_junk_and_defaults_metric_to_zero():
    assert parse_default_routes("10.0.0.0/8 dev eth0\ndefault via 1.2.3.4 dev eth1\ndefault via x\n") == [
        Route("eth1", "1.2.3.4", 0)
    ]


def test_parse_iface_addrs():
    addrs = parse_iface_addrs(ADDRS)
    assert addrs["eth0"] == ["192.168.5.10"]
    assert addrs["usb0"] == ["192.168.42.17"]
    assert addrs["tailscale0"] == ["100.101.102.103"]


def test_system_routes_drop_our_own():
    assert all(r.metric != 10 for r in system_routes(parse_default_routes(ROUTES), 10))


def test_detect_lte_prefers_modem_names_and_skips_wifi():
    routes = system_routes(parse_default_routes(ROUTES), 10)
    assert detect_lte(routes, parse_iface_addrs(ADDRS), "wlP1p1s0", ["192.168.5.0/24"]) == "usb0"


def test_detect_lte_never_takes_a_robot_link_or_a_tunnel():
    routes = [Route("eth0", "192.168.5.1", 50), Route("tailscale0", None, 5), Route("docker0", None, 1)]
    addrs = {"eth0": ["192.168.5.10"]}
    assert detect_lte(routes, addrs, "wlan0", ["192.168.5.0/24"]) is None


def test_detect_lte_falls_back_to_any_other_link_by_metric():
    routes = [Route("eth1", "10.1.1.1", 300), Route("eth2", "10.2.2.1", 200)]
    assert detect_lte(routes, {}, "wlan0", ["192.168.5.0/24"]) == "eth2"


def test_detect_wifi(tmp_path: Path):
    (tmp_path / "eth0").mkdir()
    (tmp_path / "wlan0" / "wireless").mkdir(parents=True)
    assert detect_wifi(tmp_path) == "wlan0"
    assert detect_wifi(tmp_path / "missing") is None


def test_targets_for_expands_gateway():
    assert targets_for(["gateway", "1.1.1.1"], "10.0.12.1") == ["10.0.12.1", "1.1.1.1"]
    assert targets_for(["gateway"], None) == []


# ---- the hysteresis ------------------------------------------------------------

def feed(decider, rounds):
    return [decider.update(wifi_ok, lte_ok) for wifi_ok, lte_ok in rounds]


def test_stays_on_wifi_through_short_blips():
    d = Decider(fail_after=3, recover_after=10)
    assert feed(d, [(False, True), (False, True), (True, True), (False, True), (False, True)]) == [WIFI] * 5


def test_fails_over_after_fail_after_misses():
    d = Decider(fail_after=3, recover_after=10)
    assert feed(d, [(False, True)] * 3) == [WIFI, WIFI, LTE]
    assert "WiFi failed 3" in d.reason


def test_does_not_fail_over_onto_dead_lte():
    d = Decider(fail_after=3, recover_after=10)
    assert feed(d, [(False, False)] * 5) == [WIFI] * 5
    # LTE comes back while WiFi is still dead: move now.
    assert d.update(False, True) == LTE


def test_comes_back_after_recover_after_good_wifi():
    d = Decider(fail_after=2, recover_after=4)
    feed(d, [(False, True)] * 2)
    assert d.mode == LTE
    assert feed(d, [(True, True)] * 4) == [LTE, LTE, LTE, WIFI]


def test_flapping_wifi_does_not_bring_it_back():
    d = Decider(fail_after=2, recover_after=4)
    feed(d, [(False, True)] * 2)
    assert feed(d, [(True, True), (True, True), (True, True), (False, True), (True, True)]) == [LTE] * 5


def test_comes_back_early_when_lte_dies_and_wifi_answers():
    d = Decider(fail_after=2, recover_after=10)
    feed(d, [(False, True)] * 2)
    assert feed(d, [(False, False), (True, False)]) == [LTE, WIFI]
    assert "LTE failed 2" in d.reason


# ---- the route --------------------------------------------------------------------

WIFI_R = Route("wlP1p1s0", "10.0.12.1", 600)
LTE_R = Route("usb0", "192.168.42.129", 100)
WWAN_R = Route("wwan0", None, 700)


def test_want_route_follows_mode_and_falls_back():
    assert want_route(WIFI, WIFI_R, LTE_R) == Want("wlP1p1s0", "10.0.12.1")
    assert want_route(LTE, WIFI_R, LTE_R) == Want("usb0", "192.168.42.129")
    assert want_route(LTE, WIFI_R, None) == Want("wlP1p1s0", "10.0.12.1")
    assert want_route(WIFI, None, WWAN_R) == Want("wwan0", None)
    assert want_route(WIFI, None, None) == Want(None)


def test_current_ours():
    assert current_ours(parse_default_routes(ROUTES), 10) == Want("wlP1p1s0", "10.77.0.1")
    assert current_ours([WIFI_R], 10) == Want(None)


def test_route_commands():
    assert route_commands(Want("usb0", "192.168.42.129"), Want("usb0", "192.168.42.129"), 10) == []
    assert route_commands(Want("usb0", "192.168.42.129"), Want("wlP1p1s0", "10.0.12.1"), 10) == [
        ["ip", "-4", "route", "replace", "default", "via", "192.168.42.129", "dev", "usb0", "metric", "10"]
    ]
    assert route_commands(Want("wwan0"), Want(None), 10) == [
        ["ip", "-4", "route", "replace", "default", "dev", "wwan0", "metric", "10"]
    ]
    assert route_commands(Want(None), Want("wwan0"), 10) == [["ip", "-4", "route", "del", "default", "metric", "10"]]


# ---- settings and rp_filter ----------------------------------------------------------

def test_settings_defaults_and_overrides():
    s = Settings.from_env({})
    assert (s.fail_after, s.recover_after, s.preferred_metric) == (3, 10, 10)
    s = Settings.from_env({"LTE_IFACE": "wwan0", "LTE_PROBE_TARGETS": "9.9.9.9", "FAIL_AFTER": "2"})
    assert (s.lte_iface, s.lte_probe_targets, s.fail_after) == ("wwan0", ["9.9.9.9"], 2)


@pytest.mark.parametrize("env", [{"FAIL_AFTER": "x"}, {"FAIL_AFTER": "0"}, {"ROBOT_SUBNETS": "nope"},
                                 {"PREFERRED_METRIC": "600"}])
def test_settings_refuse_bad_values(env):
    with pytest.raises(ValueError):
        Settings.from_env(env)


def test_rp_filter_takes_the_stricter(tmp_path: Path):
    for name, value in (("all", "2"), ("usb0", "1"), ("wlan0", "0")):
        (tmp_path / name).mkdir()
        (tmp_path / name / "rp_filter").write_text(value + "\n")
    assert rp_filter("usb0", tmp_path) == 2
    (tmp_path / "all" / "rp_filter").write_text("0\n")
    assert rp_filter("usb0", tmp_path) == 1
    assert rp_filter("wlan0", tmp_path) == 0


# ---- cloud mode: the WireGuard handshake (WIFI_REQUIRE_WG_HANDSHAKE) --------------------

def test_parse_latest_handshakes_takes_the_newest():
    text = "AbCdEf0123456789abcdef0123456789abcdefABCD=\t1765350000\nXyZ=\t1765350100\n"
    assert parse_latest_handshakes(text) == 1765350100
    assert parse_latest_handshakes("AbC=\t0\n") == 0
    assert parse_latest_handshakes("") == 0
    assert parse_latest_handshakes("garbage\nAbC=\tnope\n") == 0


def test_settings_handshake_check_is_off_by_default():
    s = Settings.from_env({})
    assert s.wifi_require_wg_handshake == ""
    assert (s.wg_handshake_max_age_s, s.wg_udp_blocked_hold_s) == (180, 600)
    s = Settings.from_env({"WIFI_REQUIRE_WG_HANDSHAKE": "wg0", "WG_HANDSHAKE_MAX_AGE_S": "240"})
    assert (s.wifi_require_wg_handshake, s.wg_handshake_max_age_s) == ("wg0", 240)


@pytest.mark.parametrize("env", [{"WIFI_REQUIRE_WG_HANDSHAKE": "wg0; reboot"},
                                 {"WG_HANDSHAKE_MAX_AGE_S": "10"}, {"WG_UDP_BLOCKED_HOLD_S": "-1"}])
def test_settings_refuse_bad_handshake_values(env):
    with pytest.raises(ValueError):
        Settings.from_env(env)


def test_gate_passes_a_fresh_handshake_and_fails_a_stale_one():
    g = HandshakeGate(max_age_s=180, hold_s=600)
    t0 = 1000.0
    assert g.wifi_ok(WIFI, True, 0, t0)                    # just started: not judged yet
    assert g.wifi_ok(WIFI, True, int(t0 + 100), t0 + 200)  # 100 s old
    assert not g.stale
    assert not g.wifi_ok(WIFI, True, int(t0 + 100), t0 + 300)  # 200 s old
    assert g.stale
    assert not g.wifi_ok(WIFI, True, 0, t0 + 300)          # never shook hands
    assert not g.wifi_ok(WIFI, False, int(t0 + 290), t0 + 300)  # ping failing is failing


def test_gate_skips_the_check_when_wg_cannot_be_read():
    g = HandshakeGate(max_age_s=180, hold_s=600)
    g.wifi_ok(WIFI, True, None, 0)
    assert g.wifi_ok(WIFI, True, None, 1000)
    assert not g.wifi_ok(WIFI, False, None, 1000)


def test_udp_blocking_wifi_fails_over_and_is_held_off():
    # A customer WiFi that passes ping but blocks WireGuard's UDP.
    d = Decider(fail_after=3, recover_after=2)
    g = HandshakeGate(max_age_s=180, hold_s=600)
    last_handshake = 0
    now = 0.0
    modes = []
    for _ in range(185):
        before = d.mode
        mode = d.update(g.wifi_ok(before, True, last_handshake, now), True)
        g.switched(before, mode, now)
        modes.append(mode)
        now += 1
    assert modes[:180] == [WIFI] * 180      # given max_age to shake hands
    assert modes[-1] == LTE                 # then 3 stale rounds -> LTE
    switched_at = now - 1
    # On LTE the WiFi still answers ping, but it is not taken back during the hold...
    for _ in range(10):
        before = d.mode
        mode = d.update(g.wifi_ok(before, True, None, now), True)
        g.switched(before, mode, now)
        assert mode == LTE
        now += 1
    # ...and is once the hold is over.
    now = switched_at + 600
    for _ in range(2):
        before = d.mode
        mode = d.update(g.wifi_ok(before, True, None, now), True)
        g.switched(before, mode, now)
        now += 1
    assert mode == WIFI


def test_ping_failure_failover_is_not_held_off():
    d = Decider(fail_after=2, recover_after=2)
    g = HandshakeGate(max_age_s=180, hold_s=600)
    for t in range(2):
        before = d.mode
        g.switched(before, d.update(g.wifi_ok(before, False, t, t), True), t)
    assert d.mode == LTE
    for t in (2, 3):
        before = d.mode
        g.switched(before, d.update(g.wifi_ok(before, True, None, t), True), t)
    assert d.mode == WIFI


# --------------------------------------------------------------------------- mode overlay


CLOUD_OVERLAY = 'WIFI_PROBE_TARGETS="203.0.113.7"\n# a comment\nWIFI_REQUIRE_WG_HANDSHAKE=wg0\n'
BASE = {"WIFI_PROBE_TARGETS": "gateway", "FAIL_AFTER": "4"}


def _mode_files(tmp_path, mode, overlay=CLOUD_OVERLAY):
    mode_file = tmp_path / "mode"
    if mode is not None:
        mode_file.write_bytes(mode.encode())
    conf = tmp_path / "net-failover.cloud.conf"
    if overlay is not None:
        conf.write_bytes(overlay.encode())
    return mode_file, conf


def test_cloud_mode_lays_the_overlay_over_the_base_conf(tmp_path):
    mode_file, conf = _mode_files(tmp_path, "cloud\n")
    env = with_mode_overlay(BASE, mode_file, conf)
    assert env["WIFI_PROBE_TARGETS"] == "203.0.113.7"
    assert env["WIFI_REQUIRE_WG_HANDSHAKE"] == "wg0"
    assert env["FAIL_AFTER"] == "4"
    s = Settings.from_env(env)
    assert s.wifi_probe_targets == ["203.0.113.7"] and s.wifi_require_wg_handshake == "wg0"


@pytest.mark.parametrize("mode", ["dev\n", None, "", "clouds"])
def test_any_other_mode_keeps_the_base_conf(tmp_path, mode):
    mode_file, conf = _mode_files(tmp_path, mode)
    env = with_mode_overlay(BASE, mode_file, conf)
    assert env == BASE
    assert Settings.from_env(env).wifi_require_wg_handshake == ""


def test_cloud_mode_without_an_overlay_keeps_the_base_conf(tmp_path):
    mode_file, conf = _mode_files(tmp_path, "cloud", overlay=None)
    assert with_mode_overlay(BASE, mode_file, conf) == BASE


def test_the_overlay_never_changes_the_callers_env(tmp_path):
    mode_file, conf = _mode_files(tmp_path, "cloud")
    base = dict(BASE)
    with_mode_overlay(base, mode_file, conf)
    assert base == BASE


def test_mode_word_tolerates_crlf_and_blanks(tmp_path):
    (tmp_path / "m").write_bytes(b" cloud \r\n")
    assert read_mode(tmp_path / "m") == "cloud"
    assert read_mode(tmp_path / "absent") == ""


def test_env_file_parser_reads_what_systemd_reads():
    text = "# c\n; c\n\nA=1\nB = \"two words\"\nexport C='x'\nD\nE=\n"
    assert parse_env_file(text) == {"A": "1", "B": "two words", "C": "x", "E": ""}


# --------------------------------------------------------------------------- WIFI_CHECK

import net_failover as nf  # noqa: E402

WIFI_ROUTE = Route(dev="wlP1p1s0", via="10.0.12.1", metric=600)
LTE_ROUTE = Route(dev="usb0", via="192.168.0.1", metric=700)
SNAP = nf.Snapshot(wifi="wlP1p1s0", lte="usb0", wifi_route=WIFI_ROUTE, lte_route=LTE_ROUTE,
                   routes=[WIFI_ROUTE, LTE_ROUTE])


def _pings(wifi, lte=True):
    calls = []

    def runner(jobs, timeout_s):
        calls.append(jobs)
        return {nf.WIFI: wifi, nf.LTE: lte}
    runner.calls = calls
    return runner


def _reacher(result):
    calls = []

    def reacher(iface):
        calls.append(iface)
        return result
    reacher.calls = calls
    return reacher


def test_wifi_check_defaults_to_ping_and_refuses_other_words():
    assert Settings.from_env({}).wifi_check == "ping"
    assert Settings.from_env({"WIFI_CHECK": " reach "}).wifi_check == "reach"
    with pytest.raises(ValueError):
        Settings.from_env({"WIFI_CHECK": "tcp"})


def test_ping_mode_unchanged():
    s = Settings.from_env({})
    for ping in (True, False):
        reacher = _reacher(not ping)
        ok = nf.probe(s, SNAP, ping_runner=_pings(ping), reacher=reacher)
        assert ok[WIFI] is ping and ok[LTE] is True
        assert reacher.calls == []          # never even asked


def test_uplinkless_wifi_fails():
    # rover_WIFI: the gateway answers ping, nothing answers TCP.
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    ok = nf.probe(s, SNAP, ping_runner=_pings(True), reacher=_reacher(False))
    assert ok[WIFI] is False
    assert ok["wifi_ping"] is True and ok["wifi_reach"] is False


def test_windows_dev_pc_without_ping_is_good():
    # The office: the gateway drops ping, TCP to the dev PC's 1884 succeeds.
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    reacher = _reacher(True)
    ok = nf.probe(s, SNAP, ping_runner=_pings(False), reacher=reacher)
    assert ok[WIFI] is True and ok["wifi_ping"] is False
    assert reacher.calls == ["wlP1p1s0"]


def test_reach_with_no_target_falls_back_to_ping():
    # None = no console address could be read: the check cannot run, so the
    # ping decides rather than holding the robot on LTE for good.
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    for ping in (True, False):
        ok = nf.probe(s, SNAP, ping_runner=_pings(ping), reacher=_reacher(None))
        assert ok[WIFI] is ping and ok["wifi_reach"] is None


def test_reach_not_run_without_a_wifi_route():
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    snap = nf.Snapshot(wifi="wlP1p1s0", lte="usb0", wifi_route=None, lte_route=LTE_ROUTE, routes=[LTE_ROUTE])
    reacher = _reacher(True)
    ok = nf.probe(s, snap, ping_runner=_pings(False), reacher=reacher)
    assert ok[WIFI] is False and reacher.calls == []


def test_reach_runs_alongside_the_pings():
    # One round costs one timeout, not ping + connect.
    import threading
    started = threading.Event()

    def reacher(iface):
        started.set()
        return True

    def runner(jobs, timeout_s):
        assert started.wait(2), "the TCP check should already be running while the pings wait"
        return {nf.WIFI: False, nf.LTE: True}
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    assert nf.probe(s, SNAP, ping_runner=runner, reacher=reacher)[WIFI] is True


def test_handshake_gate_applies_on_top_of_reach():
    # Cloud mode: TCP to the server's 443 passes, the tunnel's UDP does not.
    g = HandshakeGate(max_age_s=180, hold_s=600)
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    ok = nf.probe(s, SNAP, ping_runner=_pings(False), reacher=_reacher(True))
    g.wifi_ok(WIFI, ok[WIFI], 1, 0)
    assert g.wifi_ok(WIFI, ok[WIFI], 1, 1000) is False and g.stale


def test_load_reach_finds_the_repo_copy_when_not_root(monkeypatch):
    monkeypatch.setattr(nf, "_is_root", lambda: False)
    monkeypatch.setattr(nf, "REACH_INSTALLED", Path("/nonexistent/roverhub/reach.py"))
    module = nf.load_reach()
    assert module is not None and callable(module.wifi_reaches_console)
    assert Path(module.__file__).name == "reach.py"


def test_load_reach_as_root_uses_only_the_installed_copy(monkeypatch):
    monkeypatch.setattr(nf, "_is_root", lambda: True)
    monkeypatch.setattr(nf, "REACH_INSTALLED", Path("/nonexistent/roverhub/reach.py"))
    assert nf.load_reach() is None


def test_reacher_from_module_separates_no_target_from_failure():
    class Mod:
        target = ("10.0.10.117", 1884)
        ok = False

        def console_target_from_device(self):
            return self.target

        def tcp_through(self, iface, host, port):
            return self.ok
    m = Mod()
    clock = [0.0]
    reacher = nf.reacher_from(m, monotonic=lambda: clock[0])
    assert reacher("wlan0") is False
    m.ok = True
    assert reacher("wlan0") is True
    clock[0] += 10                  # past the success cache
    m.target = None
    assert reacher("wlan0") is None


def test_a_stuck_reach_check_counts_as_failed(monkeypatch):
    # A name that never resolves: the round must not fall back to the ping.
    import threading
    release = threading.Event()
    monkeypatch.setattr(nf, "REACH_TIMEOUT_S", 0.05)

    def reacher(iface):
        release.wait(5)
        return True
    s = Settings.from_env({"WIFI_CHECK": "reach"})
    try:
        ok = nf.probe(s, SNAP, ping_runner=_pings(True), reacher=reacher)
    finally:
        release.set()
    assert ok[WIFI] is False and ok["wifi_reach"] is False


class _Reach:
    """A stand-in for the loaded reach.py module."""

    def __init__(self, target, ok):
        self.target, self.ok, self.calls = target, ok, []

    def console_target_from_device(self):
        return self.target

    def tcp_through(self, iface, host, port):
        self.calls.append((iface, host, port))
        return self.ok


def _service(monkeypatch, module, ping_ok, env=None):
    states, decided = [], []
    monkeypatch.setattr(nf, "look", lambda settings: SNAP)
    monkeypatch.setattr(nf, "probe_many", lambda jobs, timeout_s: {nf.WIFI: ping_ok, nf.LTE: True})
    monkeypatch.setattr(nf, "run", lambda cmd, timeout=5: __import__("subprocess").CompletedProcess(cmd, 0, "", ""))
    monkeypatch.setattr(nf, "write_state", lambda path, state: states.append(state))
    monkeypatch.setattr(nf, "load_reach", lambda: module)
    monkeypatch.setattr(nf, "strict_rp_ifaces", lambda snap: [])
    svc = nf.Service(Settings.from_env(env if env is not None else {"WIFI_CHECK": "reach"}))
    real_update = svc.decider.update
    monkeypatch.setattr(svc.decider, "update", lambda w, lte: decided.append(w) or real_update(w, lte))
    return svc, states, decided


@pytest.mark.parametrize("target,tcp_ok,ping_ok,expected,reach_field", [
    (("10.0.10.117", 1884), True, False, True, True),     # Windows dev PC: no ping, TCP fine
    (("203.0.113.7", 443), False, True, False, False),    # rover_WIFI: gateway pings, nothing else
    (None, True, True, True, None),                       # no console address: the ping decides
    (None, True, False, False, None),
])
def test_service_tick_decides_by_reach(monkeypatch, target, tcp_ok, ping_ok, expected, reach_field):
    module = _Reach(target, tcp_ok)
    svc, states, decided = _service(monkeypatch, module, ping_ok)
    svc.tick()
    assert decided == [expected]
    state = states[-1]
    assert state["wifi_check"] == "reach"
    assert state["wifi_reach_ok"] is reach_field and state["wifi_ping_ok"] is ping_ok
    assert state["wifi_ok"] is expected
    if target is not None:
        assert module.calls == [("wlP1p1s0", target[0], target[1])]


def test_service_with_reach_missing_lets_the_ping_decide(monkeypatch, caplog):
    svc, states, decided = _service(monkeypatch, None, True)
    assert "is not installed" in caplog.text
    svc.tick()
    assert decided == [True] and states[-1]["wifi_reach_ok"] is None


def test_service_in_ping_mode_never_loads_reach(monkeypatch):
    loaded = []
    svc, states, decided = _service(monkeypatch, _Reach(("h", 1), False), False, env={})
    monkeypatch.setattr(nf, "load_reach", lambda: loaded.append(1))
    svc.tick()
    assert svc.reacher is None and decided == [False]
    assert states[-1]["wifi_check"] == "ping" and states[-1]["wifi_reach_ok"] is None


@pytest.mark.parametrize("module,expect", [
    (_Reach(("10.0.10.117", 1884), True), "WiFi reach     : reaches a console (TCP 10.0.10.117:1884"),
    (_Reach(None, True), "no console address known: the ping decides"),
    (None, "reach.py NOT installed"),
])
def test_check_prints_the_reach_result(monkeypatch, capsys, module, expect):
    _service(monkeypatch, module, False)
    monkeypatch.setattr(nf, "read_routes", lambda: SNAP.routes)
    nf.check(Settings.from_env({"WIFI_CHECK": "reach"}))
    out = capsys.readouterr().out
    assert expect in out and "WiFi decides   :" in out and "WIFI_CHECK=reach" in out


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def test_reach_success_is_reused_for_10_s():
    m, clock = _Reach(("10.0.10.117", 1884), True), _Clock()
    reacher = nf.reacher_from(m, monotonic=clock)
    assert reacher("wlan0") is True and len(m.calls) == 1
    for step in range(9):                       # rounds at +1 .. +9.9 s: no new connect
        clock.t += 1.1 if step < 8 else 0.9
        assert reacher("wlan0") is True
    assert len(m.calls) == 1
    clock.t = 1000.0 + 10.0                     # 10 s old: checked again
    m.ok = False
    assert reacher("wlan0") is False and len(m.calls) == 2


def test_reach_failure_is_re_probed_the_next_round():
    m, clock = _Reach(("10.0.10.117", 1884), False), _Clock()
    reacher = nf.reacher_from(m, monotonic=clock)
    assert reacher("wlan0") is False
    clock.t += 1
    assert reacher("wlan0") is False
    clock.t += 1
    m.ok = True
    assert reacher("wlan0") is True
    assert len(m.calls) == 3                    # every failing round connects


def test_reach_cache_is_not_fooled_by_a_clock_going_back():
    m, clock = _Reach(("h", 1), True), _Clock()
    reacher = nf.reacher_from(m, monotonic=clock)
    reacher("wlan0")
    clock.t -= 5
    reacher("wlan0")
    assert len(m.calls) == 2


def test_stale_handshake_warning_names_the_check_in_use(monkeypatch, caplog):
    import logging
    m = _Reach(("203.0.113.7", 443), True)
    svc, states, decided = _service(monkeypatch, m, False,
                                    env={"WIFI_CHECK": "reach", "WIFI_REQUIRE_WG_HANDSHAKE": "wg0"})
    monkeypatch.setattr(nf, "read_latest_handshake", lambda iface: 1)
    now = [0.0]
    monkeypatch.setattr(nf.time, "time", lambda: now[0])
    with caplog.at_level(logging.WARNING):
        svc.tick()                  # on WiFi from t=0: not judged yet
        now[0] = 1000.0
        svc.reacher = nf.reacher_from(m, monotonic=lambda: now[0])
        svc.tick()                  # 1000 s on WiFi, handshake at t=1: stale
    assert "WiFi reaches a console over TCP but WireGuard (wg0)" in caplog.text
    assert "answers ping" not in caplog.text
