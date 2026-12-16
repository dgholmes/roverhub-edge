"""The device's network as the bridge reads it without root (schema 0.0.51,
network_status.py): which link reaches the console, the WiFi it is on, and the
LTE modem's own readings. Every command is faked here by argv
(tests/fixtures/network/).

Real read-only captures from rover-jetson, 2026-12-14: nmcli_wifi_list.txt,
nmcli_dev.txt (DEVICE and TYPE of `nmcli -t dev`; wg-quick's wg0 is "tun"),
ip_addr.txt, ip_route_get_1111.txt, iw_dev.txt and zte_ok.json (the ZTE
dongle's reply body, verbatim); zte_data_use.json is the 0.0.61 query's reply,
read-only, 2026-12-17 (no limit set on that stick). Reconstructed in the tools' documented
formats: ip_route_default.txt, ip_route_get_wg.txt (documentation address
203.0.113.7, not the real server), zte_blank.json, zte_login.html,
mmcli_modem.json.

Spec: the root repo's
docs/superpowers/specs/2026-12-14-robot-network-status-wifi-and-hotspot-design.md §7.1."""
import asyncio
import subprocess
import threading
from pathlib import Path

from shared.schemas.bridge_status import NetworkReport

from network_status import (
    NetworkStatus,
    kind_of_interface,
    parse_mmcli,
    parse_wifi_list,
    parse_zte,
)

FIX = Path(__file__).parent / "fixtures" / "network"


def _fix(name: str) -> str:
    return (FIX / name).read_text(encoding="utf-8")


IP_ADDR = ("ip", "-o", "addr")
NM_DEV = ("nmcli", "-t", "-f", "DEVICE,TYPE", "dev")
NM_WIFI = ("nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,FREQ", "dev", "wifi", "list", "--rescan", "no")
IW_DEV = ("iw", "dev")
ROUTE_DEFAULT = ("ip", "route", "show", "default")


class FakeRunner:
    """subprocess.run, keyed by argv. An argv it doesn't know exits 1 with no
    output, as a missing tool or a refused probe would."""

    def __init__(self, outputs: dict, raises: Exception | None = None):
        self.outputs = outputs
        self.raises = raises
        self.failing: set[tuple] = set()  # argv that time out
        self.calls: list[tuple] = []

    def __call__(self, argv, **kwargs):
        self.calls.append(tuple(argv))
        # nmcli waits on NetworkManager: 3 s. Everything else: 2 s.
        assert kwargs.get("timeout") == (3.0 if argv[0] == "nmcli" else 2.0), (argv, kwargs)
        if self.raises is not None:
            raise self.raises
        if tuple(argv) in self.failing:
            raise subprocess.TimeoutExpired(argv, kwargs["timeout"])
        out = self.outputs.get(tuple(argv))
        if out is None:
            return subprocess.CompletedProcess(argv, 1, "", "not faked")
        return subprocess.CompletedProcess(argv, 0, out, "")


def _jetson_outputs(extra: dict | None = None) -> dict:
    out = {
        IP_ADDR: _fix("ip_addr.txt"),
        NM_DEV: _fix("nmcli_dev.txt"),
        NM_WIFI: _fix("nmcli_wifi_list.txt"),
        ROUTE_DEFAULT: _fix("ip_route_default.txt"),
        IW_DEV: _fix("iw_dev.txt"),
    }
    out.update(extra or {})
    return out


# --- WiFi -------------------------------------------------------------------

def test_parse_wifi_list_connected():
    link = parse_wifi_list(_fix("nmcli_wifi_list.txt"))
    assert link is not None
    assert link.ssid == "wifi_PICT"
    assert link.signal_pct == 79
    assert link.band_ghz == 5.0


def test_parse_wifi_list_none_connected():
    text = " :wifi_PICT:77:5240 MHz\n :wifi_ROVER:54:2437 MHz\n"
    assert parse_wifi_list(text) is None
    assert parse_wifi_list("") is None


def test_parse_wifi_list_escaped_colon():
    link = parse_wifi_list(" :other:40:2412 MHz\n*:a\\:b:63:2437 MHz\n")
    assert link is not None
    assert link.ssid == "a:b"
    assert link.signal_pct == 63
    assert link.band_ghz == 2.4


def test_parse_wifi_list_bands_and_bad_fields():
    assert parse_wifi_list("*:six:50:5975 MHz\n").band_ghz == 6.0
    link = parse_wifi_list("*:odd:--:\n")
    assert link.ssid == "odd"
    assert link.signal_pct is None and link.band_ghz is None


# --- LTE --------------------------------------------------------------------

def test_zte_parse_ok():
    lte = parse_zte(_fix("zte_ok.json"))
    assert lte is not None
    assert lte.bars == 4
    assert lte.rsrp_dbm == -97.0
    assert lte.snr_db == -2.2
    assert lte.operator == "KT"
    assert lte.network_type == "LTE"
    assert lte.connected is True
    assert lte.source == "zte"
    # Whether the dongle quotes its numbers or not, the reading is the same.
    unquoted = parse_zte('{"network_type":"LTE","signalbar":4,"lte_rsrp":-97,"lte_snr":-2.2,'
                         '"network_provider":"KT","ppp_status":"ppp_connected"}')
    assert unquoted == lte


def test_zte_parse_tolerates_html_and_blanks():
    assert parse_zte(_fix("zte_login.html")) is None
    assert parse_zte("") is None
    assert parse_zte("[1, 2]") is None
    blank = parse_zte(_fix("zte_blank.json"))
    assert blank is not None
    assert blank.source == "zte"
    assert blank.connected is None
    assert blank.bars is None and blank.rsrp_dbm is None and blank.snr_db is None
    assert blank.operator is None and blank.network_type is None


def test_zte_parse_disconnected_and_out_of_range_bars():
    lte = parse_zte('{"ppp_status":"ppp_disconnected","signalbar":"9","lte_rsrp":"x"}')
    assert lte.connected is False
    assert lte.bars is None  # never clamped into a reading the modem didn't give
    assert lte.rsrp_dbm is None


def test_parse_mmcli():
    lte = parse_mmcli(_fix("mmcli_modem.json"))
    assert lte is not None
    assert lte.source == "modemmanager"
    assert lte.connected is True
    assert lte.operator == "KT"
    assert lte.network_type == "LTE"
    assert lte.bars is None  # ModemManager has no bars of its own
    assert parse_mmcli("not json") is None
    assert parse_mmcli('{"modem": {"generic": {"state": "--"}}}').connected is None


# --- Kind of interface ------------------------------------------------------

def _devices() -> dict:
    return {"wlP1p1s0": "wifi", "enP8p1s0": "ethernet", "enx00e04c680ac7": "ethernet",
            "usb0": "ethernet", "wg0": "tun", "docker0": "bridge", "lo": "loopback"}


def test_kind_of_interface():
    devices = _devices()
    assert kind_of_interface("wlP1p1s0", devices, "usb0") == "wifi"
    assert kind_of_interface("wlP1p1s0", devices, "usb0", ap_mode={"wlP1p1s0"}) == "hotspot"
    assert kind_of_interface("usb0", devices, "usb0") == "lte"
    assert kind_of_interface("usb0", devices, None) == "wired"
    assert kind_of_interface("enx00e04c680ac7", devices, "usb0") == "wired"
    assert kind_of_interface("enP8p1s0", devices, "usb0") == "wired"
    # The tunnel is not a kind by itself: the link under it is.
    assert kind_of_interface("wg0", devices, "usb0") == "unknown"
    assert kind_of_interface("docker0", devices, "usb0") == "unknown"
    assert kind_of_interface("nope", devices, "usb0") == "unknown"
    assert kind_of_interface("cdc-wdm0", {"cdc-wdm0": "gsm"}, None) == "lte"


# --- NetworkStatus ----------------------------------------------------------

async def test_report_is_none_before_first_refresh():
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1",
                           runner=FakeRunner({}))
    assert status.report() is None


async def test_in_use_wifi_direct():
    runner = FakeRunner(_jetson_outputs())
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1", runner=runner)
    await status.refresh()
    report = status.report()
    NetworkReport.model_validate(report)
    assert report["in_use"] == "wifi"
    assert report["via_tunnel"] is False
    assert report["wifi"] == {"ssid": "wifi_PICT", "signal_pct": 79, "band_ghz": 5.0}
    assert report["lte"] is None


async def test_in_use_lte_direct():
    status = NetworkStatus(lambda: "192.168.0.176", "none", "http://192.168.0.1",
                           runner=FakeRunner(_jetson_outputs()))
    await status.refresh()
    assert status.report()["in_use"] == "lte"


async def test_in_use_through_tunnel(tmp_path):
    endpoint_file = tmp_path / "wg0.conf"
    endpoint_file.write_text("[Peer]\nPublicKey = x\nEndpoint = 203.0.113.7:51820\n", encoding="utf-8")
    runner = FakeRunner(_jetson_outputs({
        ("ip", "route", "get", "203.0.113.7"): _fix("ip_route_get_wg.txt"),
    }))
    status = NetworkStatus(lambda: "10.66.0.2", "none", "http://192.168.0.1", runner=runner,
                           wg_endpoint_files=[tmp_path / "missing.conf", endpoint_file])
    await status.refresh()
    report = status.report()
    assert report["in_use"] == "wifi"
    assert report["via_tunnel"] is True
    assert ("ip", "route", "get", "203.0.113.7") in runner.calls


async def test_tunnel_without_readable_endpoint_estimates_from_default_route(tmp_path):
    runner = FakeRunner(_jetson_outputs({
        ("ip", "route", "get", "1.1.1.1"):
            "1.1.1.1 via 192.168.0.1 dev usb0 src 192.168.0.176 uid 1000 \n    cache \n",
    }))
    status = NetworkStatus(lambda: "10.66.0.2", "none", "http://192.168.0.1", runner=runner,
                           wg_endpoint_files=[tmp_path / "missing.conf"])
    await status.refresh()
    report = status.report()
    assert report["via_tunnel"] is True
    assert report["in_use"] == "lte"


async def test_probe_failure_reports_unknown():
    runner = FakeRunner({}, raises=subprocess.TimeoutExpired(["ip"], 2))
    status = NetworkStatus(lambda: "10.0.12.116", "zte", "http://192.168.0.1", runner=runner,
                           http_get=lambda url, headers, timeout: (_ for _ in ()).throw(OSError("down")))
    await status.refresh()
    report = status.report()
    NetworkReport.model_validate(report)
    assert report["in_use"] == "unknown"
    assert report["via_tunnel"] is None
    assert report["wifi"] is None
    # A reader that could not read is not "no signal": every field None.
    assert report["lte"] == {"connected": None, "operator": None, "network_type": None,
                             "bars": None, "rsrp_dbm": None, "snr_db": None, "source": "zte",
                             "data_use": None}


async def test_broker_address_unknown_reports_unknown():
    def boom():
        raise OSError("no broker socket yet")
    status = NetworkStatus(boom, "none", "http://192.168.0.1", runner=FakeRunner(_jetson_outputs()))
    await status.refresh()
    report = status.report()
    assert report["in_use"] == "unknown"
    assert report["wifi"]["ssid"] == "wifi_PICT"  # the rest is still read


async def test_zte_get_carries_referer_and_timeout():
    seen = {}

    def http_get(url, headers, timeout):
        seen.update(url=url, headers=headers, timeout=timeout)
        return _fix("zte_ok.json")

    status = NetworkStatus(lambda: "10.0.12.116", "zte", "http://192.168.0.1",
                           runner=FakeRunner(_jetson_outputs()), http_get=http_get)
    await status.refresh()
    assert seen["url"].startswith("http://192.168.0.1/goform/goform_get_cmd_process?")
    assert "signalbar" in seen["url"] and "ppp_status" in seen["url"]
    assert seen["headers"]["Referer"] == "http://192.168.0.1/index.html"
    assert seen["timeout"] == 2
    assert status.report()["lte"]["bars"] == 4


async def test_lte_polled_at_most_every_30s():
    now = [1000.0]
    gets = []

    def http_get(url, headers, timeout):
        gets.append(now[0])
        return _fix("zte_ok.json")

    status = NetworkStatus(lambda: "10.0.12.116", "zte", "http://192.168.0.1",
                           runner=FakeRunner(_jetson_outputs()), http_get=http_get,
                           mono=lambda: now[0])
    await status.refresh()
    for step in (10.0, 10.0, 9.0):  # 29 s after the first read
        now[0] += step
        await status.refresh()
    assert gets == [1000.0]
    assert status.report()["lte"]["bars"] == 4  # the last reading is kept
    now[0] += 1.0  # 30 s
    await status.refresh()
    assert gets == [1000.0, 1030.0]


async def test_lte_auto_picks_zte_when_usb_routes_to_the_modem():
    gets = []
    status = NetworkStatus(lambda: "10.0.12.116", "auto", "http://192.168.0.1",
                           runner=FakeRunner(_jetson_outputs()),
                           http_get=lambda url, headers, timeout: gets.append(url) or _fix("zte_ok.json"))
    await status.refresh()
    assert len(gets) == 1
    assert status.report()["lte"]["source"] == "zte"


async def test_lte_auto_is_none_without_a_usb_route():
    outputs = _jetson_outputs({ROUTE_DEFAULT: "default via 10.0.12.1 dev wlP1p1s0 metric 600\n"})
    status = NetworkStatus(lambda: "10.0.12.116", "auto", "http://192.168.0.1",
                           runner=FakeRunner(outputs),
                           http_get=lambda *a: (_ for _ in ()).throw(AssertionError("no GET")))
    await status.refresh()
    assert status.report()["lte"] is None


async def test_modemmanager_source():
    runner = FakeRunner(_jetson_outputs({("mmcli", "-m", "any", "-J"): _fix("mmcli_modem.json")}))
    status = NetworkStatus(lambda: "10.0.12.116", "modemmanager", "http://192.168.0.1", runner=runner)
    await status.refresh()
    assert status.report()["lte"]["source"] == "modemmanager"


async def test_hotspot_in_use_when_wifi_is_in_ap_mode():
    iw = ("phy#0\n\tInterface wlP1p1s0\n\t\tifindex 4\n\t\taddr 00:11:22:33:44:55\n"
          "\t\tssid RoverHub-setup\n\t\ttype AP\n")
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1",
                           runner=FakeRunner(_jetson_outputs({IW_DEV: iw})))
    await status.refresh()
    assert status.report()["in_use"] == "hotspot"


async def test_tunnel_on_rover_jetson_estimates_wifi(tmp_path):
    """The real capture: wg0 is NM type "tun", wg0.conf is root's, and the
    route to 1.1.1.1 leaves on the WiFi."""
    runner = FakeRunner(_jetson_outputs({("ip", "route", "get", "1.1.1.1"): _fix("ip_route_get_1111.txt")}))
    status = NetworkStatus(lambda: "10.66.0.2", "none", "http://192.168.0.1", runner=runner,
                           wg_endpoint_files=[tmp_path / "missing.conf"])
    await status.refresh()
    assert status.report()["via_tunnel"] is True
    assert status.report()["in_use"] == "wifi"


async def test_failed_device_probe_keeps_the_last_wifi_reading():
    runner = FakeRunner(_jetson_outputs())
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1", runner=runner)
    await status.refresh()
    runner.failing.add(NM_DEV)
    await status.refresh()
    assert status.report()["wifi"] == {"ssid": "wifi_PICT", "signal_pct": 79, "band_ghz": 5.0}


async def test_failed_wifi_list_probe_keeps_the_last_wifi_reading():
    runner = FakeRunner(_jetson_outputs())
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1", runner=runner)
    await status.refresh()
    runner.failing.add(NM_WIFI)
    await status.refresh()
    assert status.report()["wifi"]["ssid"] == "wifi_PICT"


async def test_wifi_is_none_when_probes_fail_before_any_read():
    runner = FakeRunner(_jetson_outputs())
    runner.failing.add(NM_WIFI)
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1", runner=runner)
    await status.refresh()
    assert status.report()["wifi"] is None


async def test_failed_route_probe_keeps_the_last_auto_lte_reading():
    runner = FakeRunner(_jetson_outputs())
    status = NetworkStatus(lambda: "10.0.12.116", "auto", "http://192.168.0.1", runner=runner,
                           http_get=lambda url, headers, timeout: _fix("zte_ok.json"))
    await status.refresh()
    runner.failing.add(ROUTE_DEFAULT)
    status._lte_read_at = None  # due again
    await status.refresh()
    assert status.report()["lte"]["bars"] == 4


async def test_refresh_does_not_overlap():
    started, release = threading.Event(), threading.Event()
    outputs = _jetson_outputs()

    class BlockingRunner(FakeRunner):
        def __call__(self, argv, **kwargs):
            if not started.is_set():
                started.set()
                assert release.wait(5)
            return super().__call__(argv, **kwargs)

    runner = BlockingRunner(outputs)
    status = NetworkStatus(lambda: "10.0.12.116", "none", "http://192.168.0.1", runner=runner)
    first = asyncio.create_task(status.refresh())
    assert await asyncio.to_thread(started.wait, 5)
    assert await status.refresh() is None  # in flight: the current report, no second read
    calls_during = len(runner.calls)
    release.set()
    report = await first
    assert report is not None and report["in_use"] == "wifi"
    one_read = len(runner.calls)
    await status.refresh()
    assert len(runner.calls) == 2 * one_read  # the overlapping call added no probes
    assert calls_during <= one_read


# --- 0.0.61: LTE data use ------------------------------------------------------

def test_zte_query_asks_for_the_counters_and_no_identifier():
    from network_status import ZTE_QUERY
    for field in ("monthly_tx_bytes", "monthly_rx_bytes", "data_volume_limit_switch",
                  "data_volume_limit_size", "data_volume_limit_unit", "traffic_clear_date"):
        assert field in ZTE_QUERY
    lowered = ZTE_QUERY.lower()
    for ident in ("imsi", "iccid", "imei", "msisdn", "phone", "sim_"):
        assert ident not in lowered


def test_zte_data_use_from_the_real_reply():
    lte = parse_zte(_fix("zte_data_use.json"))
    assert lte.data_use is not None
    assert lte.data_use.sent_bytes == 46772561603
    assert lte.data_use.received_bytes == 2077243115
    assert lte.data_use.limit_bytes is None  # the switch is "0": none set
    assert lte.data_use.reset_day == 1
    assert lte.bars == 5 and lte.operator == "KT"


def test_zte_reply_without_counters_has_no_data_use():
    assert parse_zte(_fix("zte_ok.json")).data_use is None
    assert parse_zte('{"monthly_tx_bytes":"","monthly_rx_bytes":""}').data_use is None


def test_zte_blank_or_odd_counters_are_unknown_not_zero():
    lte = parse_zte('{"monthly_tx_bytes":"12","monthly_rx_bytes":"x","traffic_clear_date":"40"}')
    assert lte.data_use.sent_bytes == 12
    assert lte.data_use.received_bytes is None
    assert lte.data_use.reset_day is None


def test_zte_limit_read_only_when_switched_on_and_by_data():
    base = '"monthly_tx_bytes":"1","monthly_rx_bytes":"1"'
    on = parse_zte('{%s,"data_volume_limit_switch":"1","data_volume_limit_unit":"data",'
                   '"data_volume_limit_size":"100_1024"}' % base)
    assert on.data_use.limit_bytes == 100 * 1024 ** 3
    mb = parse_zte('{%s,"data_volume_limit_switch":"1","data_volume_limit_unit":"data",'
                   '"data_volume_limit_size":"500_1"}' % base)
    assert mb.data_use.limit_bytes == 500 * 1024 ** 2
    for switch, unit, size in (("0", "data", "100_1024"), ("1", "time", "100_1024"),
                               ("1", "data", "100"), ("1", "data", "100_7"), ("1", "data", "0_1024")):
        lte = parse_zte('{%s,"data_volume_limit_switch":"%s","data_volume_limit_unit":"%s",'
                        '"data_volume_limit_size":"%s"}' % (base, switch, unit, size))
        assert lte.data_use.limit_bytes is None, (switch, unit, size)


async def test_report_carries_data_use_and_validates():
    status = NetworkStatus(lambda: "10.0.12.116", "zte", "http://192.168.0.1",
                           runner=FakeRunner(_jetson_outputs()),
                           http_get=lambda url, headers, timeout: _fix("zte_data_use.json"))
    await status.refresh()
    report = status.report()
    NetworkReport.model_validate(report)
    assert report["lte"]["data_use"] == {"sent_bytes": 46772561603, "received_bytes": 2077243115,
                                         "limit_bytes": None, "reset_day": 1}
    flat = str(report).lower()
    for ident in ("imsi", "iccid", "imei", "msisdn"):
        assert ident not in flat


def test_modemmanager_reports_no_data_use():
    lte = parse_mmcli(_fix("mmcli_modem.json"))
    assert lte.data_use is None
