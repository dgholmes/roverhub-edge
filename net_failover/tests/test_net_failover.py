"""The pure parts of net_failover: route parsing, interface detection, the
hysteresis and the route commands. Nothing here runs `ip` or `ping`."""
from pathlib import Path

import pytest

from net_failover import (
    LTE,
    WIFI,
    Decider,
    Route,
    Settings,
    Want,
    current_ours,
    detect_lte,
    detect_wifi,
    parse_default_routes,
    parse_iface_addrs,
    route_commands,
    rp_filter,
    system_routes,
    targets_for,
    want_route,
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
