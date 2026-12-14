"""The bridge's side of saved WiFi (schema 0.0.52, robot_network.py): what it
reads for the report without root -- the saved profiles, the robot's public
WiFi key, the last switch, whether the fail-over watchdog runs and whether the
console may change networks -- and how it asks the root helper
(scripts/roverhub-net) for a change: one JSON object on stdin, never argv.
Nothing here runs sudo or nmcli: every command is faked by argv.

Spec: the root repo's
docs/superpowers/specs/2026-12-14-robot-network-status-wifi-and-hotspot-design.md §8."""
import base64
import hashlib
import json
import logging
import subprocess
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from shared.schemas.bridge_status import NetworkReport

from network_status import NetworkStatus
from robot_network import (
    NetPaths,
    RobotNetwork,
    WifiRefused,
    payload_for_log,
)

# A real P-256 SPKI (DER), base64: the public half of a throwaway key.
SPKI_B64 = ("MFkwEwYHKoZIzj0CAQYIKoZIzj0DAQcDQgAEYwDaL7declIxH49zHCx57nOp2NsZdkZb9FcQ/rgj08HcgXW/WMOeqXSI"
            "aYt2YU5VD9mKClBI1zoUgta41sy7wQ==")
SPKI_DER = base64.b64decode(SPKI_B64)
KID = hashlib.sha256(SPKI_DER).hexdigest()[:16]
SECRET_CT = "Q1RfU0VDUkVUX0NJUEhFUlRFWFRfMTIzNDU2Nzg5MA=="

NM_CON = ("nmcli", "-t", "-f", "NAME,UUID,TYPE,ACTIVE,AUTOCONNECT-PRIORITY", "connection", "show")
U_PICT = "11111111-1111-4111-8111-111111111111"
U_OWN = "22222222-2222-4222-8222-222222222222"
U_ROVER = "33333333-3333-4333-8333-333333333333"
U_AP = "44444444-4444-4444-8444-444444444444"


def _detail(uuid):
    return ("nmcli", "-t", "-f", "802-11-wireless.ssid,802-11-wireless.mode", "connection", "show", "uuid", uuid)


class FakeRunner:
    """subprocess.run keyed by argv; an unknown argv exits 1, as a refused
    probe would. Records argv, input and timeout of every call."""

    def __init__(self, outputs=None, rc=None, raises=None):
        self.outputs = dict(outputs or {})
        self.rc = dict(rc or {})
        self.raises = dict(raises or {})
        self.calls = []

    def __call__(self, argv, **kwargs):
        argv = tuple(argv)
        self.calls.append({"argv": argv, "input": kwargs.get("input"), "timeout": kwargs.get("timeout")})
        if argv in self.raises:
            raise self.raises[argv]
        if argv in self.outputs:
            out = self.outputs[argv]
            if isinstance(out, tuple):
                return subprocess.CompletedProcess(argv, out[0], out[1], out[2])
            return subprocess.CompletedProcess(argv, self.rc.get(argv, 0), out, "")
        return subprocess.CompletedProcess(argv, 1, "", "not faked")


def _write(path: Path, text: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


@pytest.fixture
def paths(tmp_path) -> NetPaths:
    etc = tmp_path / "etc" / "roverhub"
    return NetPaths(net_bin=tmp_path / "sbin" / "roverhub-net", key_pub=etc / "wifi-key.pub",
                    saved=etc / "wifi-saved.json", last_change=etc / "wifi-last-change")


def _nm_outputs():
    return {
        NM_CON: (f"wifi_PICT:{U_PICT}:802-11-wireless:yes:0\n"
                 f"roverhub-wifi-1:{U_OWN}:802-11-wireless:no:0\n"
                 f"rover_WIFI:{U_ROVER}:802-11-wireless:no:-10\n"
                 f"roverhub-setup:{U_AP}:802-11-wireless:no:0\n"
                 "Wired connection 1:55555555-5555-4555-8555-555555555555:802-3-ethernet:yes:-999\n"),
        _detail(U_PICT): "802-11-wireless.ssid:wifi_PICT\n802-11-wireless.mode:infrastructure\n",
        _detail(U_OWN): "802-11-wireless.ssid:Cafe\\: 2F\n802-11-wireless.mode:infrastructure\n",
        _detail(U_ROVER): "802-11-wireless.ssid:rover_WIFI\n802-11-wireless.mode:infrastructure\n",
        _detail(U_AP): "802-11-wireless.ssid:RoverHub-Setup\n802-11-wireless.mode:ap\n",
    }


def _sidecar(paths: NetPaths):
    _write(paths.saved, json.dumps({"version": 1, "networks": {
        "roverhub-wifi-1": {"ssid": "Cafe: 2F", "added_by": "engineer-1", "added_at": "2026-12-14T09:00:00+00:00"},
    }}))


# --- reading ------------------------------------------------------------------------

def test_wifi_key_reads_base64_or_pem(paths):
    net = RobotNetwork(paths, runner=FakeRunner())
    assert net.wifi_key() is None                                   # not installed
    _write(paths.key_pub, SPKI_B64 + "\n")
    assert net.wifi_key() == {"kid": KID, "spki_b64": SPKI_B64}
    pem = "-----BEGIN PUBLIC KEY-----\n" + SPKI_B64[:64] + "\n" + SPKI_B64[64:] + "\n-----END PUBLIC KEY-----\n"
    _write(paths.key_pub, pem)
    assert net.wifi_key() == {"kid": KID, "spki_b64": SPKI_B64}
    _write(paths.key_pub, "not base64 at all!\n")
    assert net.wifi_key() is None


def test_saved_merges_sidecar_profiles_and_scan(paths):
    _sidecar(paths)
    runner = FakeRunner(_nm_outputs())
    net = RobotNetwork(paths, runner=runner)
    saved = net.saved({"wifi_PICT": 79, "Cafe: 2F": 41})
    by_ssid = {s["ssid"]: s for s in saved}
    # The setup hotspot (AP mode) is the device's own network, not a saved one.
    assert set(by_ssid) == {"wifi_PICT", "Cafe: 2F", "rover_WIFI"}
    assert by_ssid["wifi_PICT"] == {"ssid": "wifi_PICT", "in_use": True, "in_range": True, "signal_pct": 79,
                                    "own_ap": False, "added_by": None, "added_at": None, "by_hand": True}
    cafe = by_ssid["Cafe: 2F"]
    assert cafe["in_use"] is False and cafe["in_range"] is True and cafe["signal_pct"] == 41
    assert cafe["by_hand"] is False and cafe["added_by"] == "engineer-1"
    assert cafe["added_at"] == "2026-12-14T09:00:00+00:00"
    rover = by_ssid["rover_WIFI"]
    assert rover["in_range"] is False and rover["signal_pct"] is None and rover["by_hand"] is True
    assert cafe["own_ap"] is False
    # The profile's SSID is read once per profile, then cached.
    detail_calls = [c for c in runner.calls if c["argv"][-2:-1] == ("uuid",)]
    net.saved({})
    assert [c for c in runner.calls if c["argv"][-2:-1] == ("uuid",)] == detail_calls
    assert all(c["timeout"] == 3.0 for c in runner.calls)


def test_own_ap_is_a_profile_tried_last(paths):
    """Spec §8.4: rover_WIFI, the robot's own WiFi (no internet), is saved
    at autoconnect-priority -10 and tried last. Below 0 is own_ap; 0 and
    above, or a priority that does not read, is not."""
    out = _nm_outputs()
    out[NM_CON] = (f"wifi_PICT:{U_PICT}:802-11-wireless:yes:\n"
                   f"roverhub-wifi-1:{U_OWN}:802-11-wireless:no:5\n"
                   f"rover_WIFI:{U_ROVER}:802-11-wireless:no:-1\n")
    by_ssid = {s["ssid"]: s for s in RobotNetwork(paths, runner=FakeRunner(out)).saved({})}
    assert by_ssid["rover_WIFI"]["own_ap"] is True
    assert by_ssid["wifi_PICT"]["own_ap"] is False and by_ssid["Cafe: 2F"]["own_ap"] is False


def test_ap_mode_profiles_are_left_out(paths):
    out = _nm_outputs()
    out[NM_CON] = f"roverhub-setup:{U_AP}:802-11-wireless:yes:-10\n"
    assert RobotNetwork(paths, runner=FakeRunner(out)).saved({"RoverHub-Setup": 90}) == []


def test_saved_none_when_nmcli_fails_and_scan_unknown_means_not_in_range(paths):
    assert RobotNetwork(paths, runner=FakeRunner()).saved({}) is None
    saved = RobotNetwork(paths, runner=FakeRunner(_nm_outputs())).saved(None)
    assert all(s["in_range"] is False and s["signal_pct"] is None for s in saved)
    # The active profile is in use whether or not the scan saw it.
    assert [s["ssid"] for s in saved if s["in_use"]] == ["wifi_PICT"]


def test_a_roverhub_named_profile_not_in_the_sidecar_is_by_hand(paths):
    net = RobotNetwork(paths, runner=FakeRunner(_nm_outputs()))   # no sidecar
    cafe = next(s for s in net.saved({}) if s["ssid"] == "Cafe: 2F")
    assert cafe["by_hand"] is True and cafe["added_by"] is None


def test_last_change_is_validated(paths):
    net = RobotNetwork(paths, runner=FakeRunner())
    assert net.last_change() is None
    rec = {"from_ssid": "wifi_PICT", "to_ssid": "Cafe: 2F", "at": "2026-12-14T09:01:00+00:00",
           "outcome": "reverted", "reason": "wrong password", "by": "engineer-1"}
    _write(paths.last_change, json.dumps(rec))
    assert net.last_change() == {**rec, "at": "2026-12-14T09:01:00Z"}
    _write(paths.last_change, json.dumps({**rec, "outcome": "exploded"}))
    assert net.last_change() is None
    _write(paths.last_change, "{not json")
    assert net.last_change() is None


def test_failover_installed(paths):
    unit = ("systemctl", "is-active", "--quiet", "roverhub-net-failover")
    assert RobotNetwork(paths, runner=FakeRunner({unit: ""})).failover_installed() is True
    assert RobotNetwork(paths, runner=FakeRunner({unit: (3, "", "")})).failover_installed() is False
    raising = FakeRunner(raises={unit: FileNotFoundError("systemctl")})
    assert RobotNetwork(paths, runner=raising).failover_installed() is None


def test_check_console_wifi_asks_sudo_for_the_exact_request(paths, monkeypatch):
    monkeypatch.setattr("robot_network.os.name", "posix")
    argv = ("sudo", "-n", "-l", paths.net_bin.as_posix(), "request")
    net = RobotNetwork(paths, runner=FakeRunner({argv: ""}))
    assert net.check_console_wifi() is False                        # no helper installed: sudo never asked
    assert net.console_wifi is False
    _write(paths.net_bin, "#!/usr/bin/python3 -I\n")
    runner = FakeRunner({argv: ""})
    net = RobotNetwork(paths, runner=runner)
    assert net.check_console_wifi() is True and net.console_wifi is True
    assert [c["argv"] for c in runner.calls] == [argv]
    assert RobotNetwork(paths, runner=FakeRunner({argv: (1, "", "sudo: a password is required")})
                        ).check_console_wifi() is False
    assert RobotNetwork(paths, runner=FakeRunner(raises={argv: OSError("no sudo")})).check_console_wifi() is False


# --- asking the helper ----------------------------------------------------------------

REQ = ("sudo", "-n", "/usr/local/sbin/roverhub-net", "request")


async def test_request_writes_json_on_stdin_and_parses_the_reply():
    runner = FakeRunner({REQ: '{"ok": true, "message": "saved Cafe", "saved": "Cafe", "profile": "roverhub-wifi-1"}\n'})
    net = RobotNetwork(NetPaths(), runner=runner)
    op = {"op": "remove", "ssid": "Cafe", "initiated_by": "engineer-1"}
    reply = await net.request(op)
    assert reply["ok"] is True and reply["saved"] == "Cafe"
    (call,) = runner.calls
    assert call["argv"] == REQ and call["timeout"] == 20.0
    assert json.loads(call["input"]) == op


async def test_request_passes_the_helpers_refusal_code_through():
    runner = FakeRunner({REQ: (1, '{"ok": false, "code": "REJECTED_WIFI_SAVED_BY_HAND", '
                                  '"message": "already saved by hand"}\n', "")})
    with pytest.raises(WifiRefused) as exc:
        await RobotNetwork(NetPaths(), runner=runner).request({"op": "scan"})
    assert exc.value.code == "REJECTED_WIFI_SAVED_BY_HAND"
    assert str(exc.value) == "REJECTED_WIFI_SAVED_BY_HAND: already saved by hand"


@pytest.mark.parametrize("out", [
    (1, "", "sudo: a password is required\n"),
    (1, "Traceback (most recent call last):\n", ""),
    (0, '{"ok": false, "code": "lowercase nonsense", "message": "x"}', ""),
    (1, '["not", "an", "object"]', ""),
])
async def test_request_anything_else_is_unavailable_and_says_nothing_sent(out, caplog):
    runner = FakeRunner({REQ: out})
    op = {"op": "add", "ssid": "Cafe", "security": "wpa-psk", "hidden": False,
          "sealed": {"v": 1, "kid": KID, "epk_b64": "AAAA", "iv_b64": "BBBB", "ct_b64": SECRET_CT}}
    with caplog.at_level(logging.DEBUG), pytest.raises(WifiRefused) as exc:
        await RobotNetwork(NetPaths(), runner=runner).request(op)
    assert exc.value.code == "REJECTED_WIFI_UNAVAILABLE"
    assert exc.value.__cause__ is None
    assert SECRET_CT not in str(exc.value) and SECRET_CT not in caplog.text


async def test_request_timeout_is_unavailable():
    runner = FakeRunner(raises={REQ: subprocess.TimeoutExpired(list(REQ), 20.0)})
    with pytest.raises(WifiRefused, match="REJECTED_WIFI_UNAVAILABLE: .*20 s"):
        await RobotNetwork(NetPaths(), runner=runner).request({"op": "scan"})


def test_payload_for_log_withholds_sealed_and_passwords():
    payload = json.dumps({"command_id": "c1", "type": "SAVE_WIFI", "params": {
        "ssid": "Cafe", "security": "wpa-psk", "password": "hunter22",
        "sealed": {"v": 1, "kid": KID, "epk_b64": "AAAA", "iv_b64": "BBBB", "ct_b64": SECRET_CT}}}).encode()
    text = payload_for_log(payload)
    assert SECRET_CT not in text and "hunter22" not in text
    assert "SAVE_WIFI" in text and "Cafe" in text
    # Key names in any case.
    upper = json.dumps({"type": "SAVE_WIFI", "params": {"Sealed": {"ct_b64": SECRET_CT}, "PASSWORD": "hunter22"}})
    text = payload_for_log(upper.encode())
    assert SECRET_CT not in text and "hunter22" not in text
    # Not JSON, but carrying a secret's name: nothing of it is printed.
    broken = b'{"type": "SAVE_WIFI", "params": {"sealed": {"ct_b64": "' + SECRET_CT.encode() + b'"'
    assert SECRET_CT not in payload_for_log(broken)
    # An ordinary payload reads as before.
    assert "NAV_GOTO" in payload_for_log(b'{"type": "NAV_GOTO", "params": {"x": 1}}')


# --- the report ------------------------------------------------------------------------

NM_DEV = ("nmcli", "-t", "-f", "DEVICE,TYPE", "dev")
NM_WIFI = ("nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL,FREQ", "dev", "wifi", "list", "--rescan", "no")
FAILOVER = ("systemctl", "is-active", "--quiet", "roverhub-net-failover")


def _status_runner():
    out = _nm_outputs()
    out.update({
        NM_DEV: "wlan0:wifi\neth0:ethernet\n",
        NM_WIFI: "*:wifi_PICT:79:5240 MHz\n :Cafe\\: 2F:41:2437 MHz\n :Cafe\\: 2F:55:5180 MHz\n ::30:2412 MHz\n",
        FAILOVER: "",
    })
    return FakeRunner(out)


async def test_report_includes_saved_key_and_last_change(paths):
    _sidecar(paths)
    _write(paths.key_pub, SPKI_B64 + "\n")
    at = (datetime.now(timezone.utc) - timedelta(minutes=5)).isoformat()
    _write(paths.last_change, json.dumps({"from_ssid": "wifi_PICT", "to_ssid": "Cafe: 2F", "at": at,
                                          "outcome": "switched", "reason": None, "by": "engineer-1"}))
    runner = _status_runner()
    net = RobotNetwork(paths, runner=runner)
    net.console_wifi = True
    status = NetworkStatus(lambda: None, "none", "http://192.168.0.1", runner=runner, robot_network=net)
    await status.refresh()
    report = status.report()
    NetworkReport.model_validate(report)
    cafe = next(s for s in report["saved_wifi"] if s["ssid"] == "Cafe: 2F")
    assert cafe["in_range"] is True and cafe["signal_pct"] == 55            # the strongest sighting
    assert report["wifi_key"] == {"kid": KID, "spki_b64": SPKI_B64}
    assert report["wifi_last_change"]["outcome"] == "switched"
    assert report["failover_installed"] is True
    assert report["console_wifi"] is True
    # The scan was the status's own --rescan no read: no extra scan, never a rescan.
    assert sum(1 for c in runner.calls if c["argv"] == NM_WIFI) == 1
    assert not any("--rescan" in c["argv"] and "yes" in c["argv"] for c in runner.calls)


async def test_report_without_robot_network_reports_none(paths):
    status = NetworkStatus(lambda: None, "none", "http://192.168.0.1", runner=_status_runner())
    await status.refresh()
    report = status.report()
    for field in ("saved_wifi", "wifi_key", "wifi_last_change", "failover_installed", "console_wifi"):
        assert report[field] is None


async def test_one_bad_field_does_not_take_the_report_down(paths, monkeypatch):
    _write(paths.key_pub, SPKI_B64 + "\n")
    runner = _status_runner()
    net = RobotNetwork(paths, runner=runner)

    def boom(*_a, **_k):
        raise RuntimeError("sidecar exploded")

    monkeypatch.setattr(net, "saved", boom)
    status = NetworkStatus(lambda: None, "none", "http://192.168.0.1", runner=runner, robot_network=net)
    await status.refresh()
    report = status.report()
    assert report is not None
    assert report["saved_wifi"] is None
    assert report["wifi_key"]["kid"] == KID
    assert report["wifi"]["ssid"] == "wifi_PICT"
