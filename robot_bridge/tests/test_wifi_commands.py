"""SAVE_WIFI, FORGET_WIFI and SWITCH_WIFI in the command sender (schema 0.0.52):
checked on the bridge, then handed to the root helper `sudo -n
/usr/local/sbin/roverhub-net request` with the request as JSON on stdin
(faked here: nothing runs sudo). The sealed password goes to the helper's
stdin and nowhere else -- not argv, not the ack, not the log.

Spec: the root repo's
docs/superpowers/specs/2026-12-14-robot-network-status-wifi-and-hotspot-design.md §8.2."""
import json
import logging
import subprocess
from datetime import datetime, timedelta, timezone

import pytest

import command_sender
from command_sender import CommandSender
from robot_network import NetPaths, RobotNetwork
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SafetyManager,
)
from shared.schemas.commands import MISSION_SHARED_COMMAND_TYPES, WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter
from tests.test_robot_network import KID, SECRET_CT, SPKI_B64, FakeRunner, _write
from tests.test_set_site import FakeExecutor, FakeNav, FakeSurvey, FakeSync

REQ = ("sudo", "-n", "/usr/local/sbin/roverhub-net", "request")
WIFI_TYPES = ("SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI")
SEALED = {"v": 1, "kid": KID, "epk_b64": "BEFGSElKS0xNTk9QUVJTVFVWV1hZWg==", "iv_b64": "AAECAwQFBgcICQoL",
          "ct_b64": SECRET_CT}


def _ok(**extra):
    return json.dumps({"ok": True, "message": "ok", **extra}) + "\n"


@pytest.fixture
def paths(tmp_path):
    etc = tmp_path / "etc" / "roverhub"
    p = NetPaths(key_pub=etc / "wifi-key.pub", saved=etc / "wifi-saved.json",
                 last_change=etc / "wifi-last-change")
    _write(p.key_pub, SPKI_B64 + "\n")
    return p


def _report(saved=None, wifi_ssid="wifi_PICT"):
    if saved is None:
        saved = [
            {"ssid": "wifi_PICT", "in_use": True, "in_range": True, "signal_pct": 79},
            {"ssid": "Cafe", "in_use": False, "in_range": True, "signal_pct": 55},
            {"ssid": "Far", "in_use": False, "in_range": False, "signal_pct": None},
        ]
    base = {"own_ap": False, "added_by": None, "added_at": None, "by_hand": True}
    return {"in_use": "wifi", "wifi": {"ssid": wifi_ssid, "signal_pct": 79, "band_ghz": 5.0},
            "saved_wifi": [{**base, **s} for s in saved] if saved != "none" else None}


def _sender(make_config, paths, runner, *, console_wifi=True, report=None, nav=None, executor=None,
            survey=None, sync=None, events=None, robot_network="real", mode_switch=None):
    events = events if events is not None else []
    net = RobotNetwork(paths, runner=runner) if robot_network == "real" else robot_network
    if net is not None:
        net.console_wifi = console_wifi
    safety = SafetyManager(make_config())
    if sync is not None:
        safety.map_sync_source = lambda: sync.active
    if survey is not None:
        safety.survey_source = lambda: survey.lidar_held
    sender = CommandSender(
        _StubAdapter(), safety, lambda c: events.append(c.model_dump_json()),
        battery_percent_provider=lambda: 80.0, nav=nav, map_sync=sync, survey=survey, cmd_timeout_s=10.0,
        connection_mode=mode_switch,
        robot_network=net, network_report=lambda: report if report is not None else _report(),
        network_changed=lambda: events.append("network_changed"))
    if executor is not None:
        sender.attach_mission_executor(executor)
    return sender, safety, events


def _cmd(kind, params, by="engineer-1"):
    return Command(command_id=f"c-{kind}-{id(params)}", robot_id="robot-dev-01", type=kind, label=kind,
                   params=params, initiated_by=by)


def _save_params(**over):
    return {"ssid": "Cafe", "security": "wpa-psk", "sealed": dict(SEALED), "hidden": False, **over}


def _helper_calls(runner):
    return [c for c in runner.calls if c["argv"] == REQ]


# --- classification ------------------------------------------------------------------

def test_classified_as_settings_never_a_programs():
    for t in WIFI_TYPES:
        assert t in WIRED_COMMAND_TYPES and t not in MISSION_SHARED_COMMAND_TYPES
        assert t in MISSION_FORBIDDEN_STEP_TYPES and t in SETTING_COMMAND_TYPES
        assert t in BATTERY_ALWAYS_COMMAND_TYPES
        # Not a site-move lock: the busy reason covers a move for SWITCH_WIFI,
        # and saving or forgetting a network moves nothing.
        assert t not in command_sender.SITE_MOVE_LOCKED_COMMAND_TYPES


# --- SAVE_WIFI ----------------------------------------------------------------------

async def test_save_passes_sealed_on_stdin_not_argv(make_config, paths, caplog):
    runner = FakeRunner({REQ: _ok(saved="Cafe", profile="roverhub-wifi-1")})
    sender, _, events = _sender(make_config, paths, runner)
    with caplog.at_level(logging.DEBUG):
        result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params()))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"saved": "Cafe"}
    (call,) = _helper_calls(runner)
    assert list(call["argv"]) == ["sudo", "-n", "/usr/local/sbin/roverhub-net", "request"]
    sent = json.loads(call["input"])
    assert sent == {"op": "add", "ssid": "Cafe", "security": "wpa-psk", "hidden": False, "sealed": SEALED,
                    "robot_id": "robot-dev-01", "initiated_by": "engineer-1"}
    # The sealed blob is in the helper's stdin, and nowhere else.
    assert not any(SECRET_CT in " ".join(c["argv"]) for c in runner.calls)
    acks = [e for e in events if e != "network_changed"]
    assert acks and not any(SECRET_CT in a for a in acks)
    assert SECRET_CT not in result.model_dump_json()
    assert SECRET_CT not in caplog.text
    assert "network_changed" in events


async def test_initiated_by_is_the_commands_never_the_params(make_config, paths):
    runner = FakeRunner({REQ: _ok(saved="Cafe")})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SAVE_WIFI", {**_save_params(), "initiated_by": "mallory"},
                                              by="alice"))
    # An extra field is refused by the schema before anything is asked.
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS"), result.failure_reason
    assert _helper_calls(runner) == []
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params(), by="alice"))
    assert json.loads(_helper_calls(runner)[0]["input"])["initiated_by"] == "alice"


async def test_a_password_field_is_refused_and_never_echoed(make_config, paths, caplog):
    runner = FakeRunner({REQ: _ok()})
    sender, _, events = _sender(make_config, paths, runner)
    with caplog.at_level(logging.DEBUG):
        result = await sender.handle_command(_cmd("SAVE_WIFI", {**_save_params(), "password": "hunter22"}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    assert _helper_calls(runner) == []
    assert not any("hunter22" in e for e in events) and "hunter22" not in caplog.text
    assert "hunter22" not in (result.failure_reason or "")


async def test_save_open_network_sends_no_sealed(make_config, paths):
    runner = FakeRunner({REQ: _ok(saved="Guest")})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SAVE_WIFI", {"ssid": "Guest", "security": "open", "hidden": True}))
    assert result.current_stage == "execution_completed", result.failure_reason
    sent = json.loads(_helper_calls(runner)[0]["input"])
    assert "sealed" not in sent and sent["security"] == "open" and sent["hidden"] is True


@pytest.mark.parametrize("busy", ["owner", "nav", "executor", "survey"])
async def test_save_allowed_while_busy(make_config, paths, busy):
    runner = FakeRunner({REQ: _ok(saved="Cafe")})
    sender, safety, _ = _sender(
        make_config, paths, runner, nav=FakeNav(active=True) if busy == "nav" else None,
        executor=FakeExecutor(active_run=object()) if busy == "executor" else None,
        survey=FakeSurvey(busy=True) if busy == "survey" else None)
    if busy == "owner":
        safety.acquire_control("operator-1")
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params()))
    assert result.current_stage == "execution_completed", result.failure_reason
    result = await sender.handle_command(_cmd("FORGET_WIFI", {"ssid": "Far"}))
    assert result.current_stage == "execution_completed", result.failure_reason


async def test_kid_mismatch_refused(make_config, paths):
    runner = FakeRunner({REQ: _ok()})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params(sealed={**SEALED, "kid": "0" * 16})))
    assert result.failure_reason.startswith("REJECTED_WIFI_KEY_CHANGED"), result.failure_reason
    assert _helper_calls(runner) == []
    # No key on the device at all: it cannot take a password.
    paths.key_pub.unlink()
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params()))
    assert result.failure_reason.startswith("REJECTED_WIFI_UNAVAILABLE"), result.failure_reason
    assert _helper_calls(runner) == []


async def test_helper_refusal_code_passes_through(make_config, paths):
    runner = FakeRunner({REQ: (1, '{"ok": false, "code": "REJECTED_WIFI_SAVED_BY_HAND", '
                                  '"message": "already saved by hand"}\n', "")})
    sender, _, events = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params()))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason == "REJECTED_WIFI_SAVED_BY_HAND: already saved by hand"
    assert "network_changed" not in events


# --- FORGET_WIFI --------------------------------------------------------------------

async def test_forget(make_config, paths):
    runner = FakeRunner({REQ: _ok(forgotten="Cafe")})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("FORGET_WIFI", {"ssid": "Cafe"}, by="bob"))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"forgotten": "Cafe"}
    assert json.loads(_helper_calls(runner)[0]["input"]) == {"op": "remove", "ssid": "Cafe", "initiated_by": "bob"}


@pytest.mark.parametrize("report", [
    _report(),                                                 # the saved list says in use
    _report(saved="none"),                                     # no list: the connected WiFi says it
])
async def test_forget_in_use_refused_before_helper(make_config, paths, report):
    runner = FakeRunner({REQ: _ok(forgotten="wifi_PICT")})
    sender, _, _ = _sender(make_config, paths, runner, report=report)
    result = await sender.handle_command(_cmd("FORGET_WIFI", {"ssid": "wifi_PICT"}))
    assert result.failure_reason.startswith("REJECTED_WIFI_IN_USE"), result.failure_reason
    assert runner.calls == []


# --- SWITCH_WIFI --------------------------------------------------------------------

async def test_switch(make_config, paths):
    runner = FakeRunner({REQ: _ok(switching=True, ssid="Cafe")})
    sender, _, events = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"switching": True, "ssid": "Cafe"}
    assert json.loads(_helper_calls(runner)[0]["input"]) == {"op": "switch", "ssid": "Cafe",
                                                             "initiated_by": "engineer-1"}
    assert "network_changed" in events


@pytest.mark.parametrize("case, code", [
    ({"owner": "operator-1"}, "REJECTED_CONTROL_HELD"),
    ({"owner": "engineer-1"}, "REJECTED_CONTROL_HELD"),
    ({"nav": FakeNav(active=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"executor": FakeExecutor(active_run=object())}, "REJECTED_RUN_ACTIVE"),
    ({"survey": FakeSurvey(busy=True)}, "REJECTED_SURVEY_ACTIVE"),
    ({"sync": FakeSync(active=True)}, "REJECTED_MAP_SYNCING"),
    ({"site_moving": True}, "REJECTED_SITE_MOVING"),
])
async def test_switch_refused_while_busy(make_config, paths, case, code):
    runner = FakeRunner({REQ: _ok(switching=True, ssid="Cafe")})
    sender, safety, _ = _sender(make_config, paths, runner, nav=case.get("nav"), executor=case.get("executor"),
                                survey=case.get("survey"), sync=case.get("sync"))
    if case.get("owner"):
        safety.acquire_control(case["owner"])
    if case.get("site_moving"):
        sender._site_moving = True
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith(code), result.failure_reason
    if code != "REJECTED_SITE_MOVING":
        assert "the robot's WiFi" in result.failure_reason
    assert runner.calls == []


@pytest.mark.parametrize("ssid, code", [
    ("Nowhere", "REJECTED_WIFI_NOT_SAVED"),
    ("wifi_PICT", "REJECTED_INVALID_PARAMS"),                   # already on it
])
async def test_switch_needs_a_saved_network_in_range(make_config, paths, ssid, code):
    runner = FakeRunner({REQ: _ok()})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": ssid}))
    assert result.failure_reason.startswith(code), result.failure_reason
    assert runner.calls == []


class OpRunner(FakeRunner):
    """The helper, answering by the request's op; anything else as FakeRunner."""

    def __init__(self, replies, on_scan=None):
        super().__init__()
        self.replies, self.on_scan = replies, on_scan

    def __call__(self, argv, **kwargs):
        if tuple(argv) != REQ:
            return super().__call__(argv, **kwargs)
        self.calls.append({"argv": tuple(argv), "input": kwargs.get("input"), "timeout": kwargs.get("timeout")})
        op = json.loads(kwargs["input"])["op"]
        if op == "scan" and self.on_scan is not None:
            self.on_scan()
        out = self.replies[op]
        if isinstance(out, tuple):
            return subprocess.CompletedProcess(argv, out[0], out[1], out[2])
        return subprocess.CompletedProcess(argv, 0, out, "")


def _ops(runner):
    return [json.loads(c["input"])["op"] for c in _helper_calls(runner)]


SCAN_FAR = _ok(networks=[{"ssid": "wifi_PICT", "signal_pct": 79, "security": "wpa-psk", "in_use": True},
                         {"ssid": "Far", "signal_pct": 31, "security": "wpa-psk", "in_use": False}])
SCAN_NO_FAR = _ok(networks=[{"ssid": "wifi_PICT", "signal_pct": 79, "security": "wpa-psk", "in_use": True}])


async def test_switch_rescans_once_when_the_report_says_not_in_range(make_config, paths, caplog):
    """The report's range can be minutes old: a target saved but not in range
    gets one fresh helper scan, and the switch goes ahead if it is there now.
    The scan's list is not acked or logged."""
    runner = OpRunner({"scan": SCAN_FAR, "switch": _ok(switching=True, ssid="Far")})
    sender, _, events = _sender(make_config, paths, runner)
    with caplog.at_level(logging.DEBUG):
        result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Far"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"switching": True, "ssid": "Far"}
    assert _ops(runner) == ["scan", "switch"]
    assert json.loads(_helper_calls(runner)[0]["input"]) == {"op": "scan"}
    acks = " ".join(e for e in events if e != "network_changed")
    assert "signal_pct" not in acks and "signal_pct" not in caplog.text


async def test_switch_still_refused_when_the_scan_does_not_see_it(make_config, paths):
    runner = OpRunner({"scan": SCAN_NO_FAR, "switch": _ok(switching=True, ssid="Far")})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Far"}))
    assert result.failure_reason.startswith("REJECTED_WIFI_NOT_IN_RANGE"), result.failure_reason
    assert _ops(runner) == ["scan"]


@pytest.mark.parametrize("scan", [
    (1, json.dumps({"ok": False, "code": "REJECTED_WIFI_UNAVAILABLE", "message": "the WiFi scan failed"}) + "\n", ""),
    (1, "", "sudo: a password is required\n"),
    _ok(),                                                          # no networks in the reply
])
async def test_switch_without_a_scan_falls_back_to_not_in_range(make_config, paths, scan):
    runner = OpRunner({"scan": scan, "switch": _ok(switching=True, ssid="Far")})
    sender, _, _ = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Far"}))
    assert result.failure_reason.startswith("REJECTED_WIFI_NOT_IN_RANGE"), result.failure_reason
    assert _ops(runner) == ["scan"]


async def test_switch_checks_busy_again_after_the_scan(make_config, paths):
    """The scan awaits up to 12 s: someone taking control meanwhile stops the switch."""
    holder = {}
    runner = OpRunner({"scan": SCAN_FAR, "switch": _ok(switching=True, ssid="Far")},
                      on_scan=lambda: holder["safety"].acquire_control("operator-1"))
    sender, safety, _ = _sender(make_config, paths, runner)
    holder["safety"] = safety
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Far"}))
    assert result.failure_reason.startswith("REJECTED_CONTROL_HELD"), result.failure_reason
    assert _ops(runner) == ["scan"]


async def test_switch_without_a_reading_is_not_in_range(make_config, paths):
    runner = FakeRunner({REQ: _ok()})
    sender, _, _ = _sender(make_config, paths, runner, report=_report(saved="none"))
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.failure_reason.startswith("REJECTED_WIFI_NOT_IN_RANGE"), result.failure_reason
    assert runner.calls == []


async def test_switch_refused_while_a_change_is_pending(make_config, paths):
    runner = FakeRunner({REQ: _ok()})
    sender, _, _ = _sender(make_config, paths, runner)
    now = datetime.now(timezone.utc)
    rec = {"from_ssid": "wifi_PICT", "to_ssid": "Cafe", "outcome": "switching", "reason": None, "by": "x"}
    _write(paths.last_change, json.dumps({**rec, "at": (now - timedelta(seconds=20)).isoformat()}))
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.failure_reason.startswith("REJECTED_WIFI_CHANGE_PENDING"), result.failure_reason
    assert runner.calls == []
    # An old record is not pending (the helper still checks its unit).
    _write(paths.last_change, json.dumps({**rec, "at": (now - timedelta(minutes=10)).isoformat()}))
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.current_stage == "execution_completed", result.failure_reason


class FakeModeSwitch:
    def __init__(self, outcome, age_s):
        at = datetime.now(timezone.utc) - timedelta(seconds=age_s)
        self._last = {"from_mode": "dev", "to_mode": "cloud", "at": at.isoformat(), "outcome": outcome,
                      "reason": None}

    def report(self):
        return {"mode": "dev", "last_switch": self._last}


async def test_switch_refused_while_a_mode_switch_is_pending(make_config, paths):
    runner = FakeRunner({REQ: _ok()})
    sender, _, _ = _sender(make_config, paths, runner, mode_switch=FakeModeSwitch("requested", 3))
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.failure_reason.startswith("REJECTED_WIFI_CHANGE_PENDING"), result.failure_reason
    assert runner.calls == []
    sender, _, _ = _sender(make_config, paths, runner, mode_switch=FakeModeSwitch("switched", 3))
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.current_stage == "execution_completed", result.failure_reason


# --- not set up ---------------------------------------------------------------------

@pytest.mark.parametrize("setup", ["no_sudo_rule", "no_robot_network"])
async def test_no_sudo_rule_refuses_all_three(make_config, paths, setup):
    runner = FakeRunner({REQ: _ok()})
    if setup == "no_sudo_rule":
        sender, _, _ = _sender(make_config, paths, runner, console_wifi=False)
    else:
        sender, _, _ = _sender(make_config, paths, runner, robot_network=None)
    for kind, params in (("SAVE_WIFI", _save_params()), ("FORGET_WIFI", {"ssid": "Far"}),
                         ("SWITCH_WIFI", {"ssid": "Cafe"})):
        result = await sender.handle_command(_cmd(kind, params))
        assert result.current_stage == "execution_failed"
        assert result.failure_reason == ("REJECTED_WIFI_UNAVAILABLE: not set up for changing networks from the "
                                         "console — guide 28 §2"), result.failure_reason
    assert runner.calls == []


async def test_refused_under_the_estop_latch_like_every_setting(make_config, paths):
    runner = FakeRunner({REQ: _ok()})
    sender, safety, _ = _sender(make_config, paths, runner)
    safety.trigger_estop()
    result = await sender.handle_command(_cmd("SWITCH_WIFI", {"ssid": "Cafe"}))
    assert result.failure_reason.startswith("REJECTED_ESTOP")
    assert runner.calls == []


async def test_the_ack_params_are_an_allow_list(make_config, paths):
    """Every stage event carries the command's params: for these three only
    ssid, security and hidden go out, and sealed is withheld."""
    runner = FakeRunner({REQ: _ok(saved="Cafe")})
    sender, _, events = _sender(make_config, paths, runner)
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params()))
    for raw in (e for e in events if e != "network_changed"):
        params = json.loads(raw)["params"]
        assert set(params) <= {"ssid", "security", "hidden", "sealed"}
        assert params.get("sealed") in (None, "withheld")
    assert result.params["ssid"] == "Cafe"


def test_an_expired_save_is_acked_without_its_sealed_password():
    from command_intake import refuse

    acks = []
    command = _cmd("SAVE_WIFI", _save_params())
    refuse(command, "REJECTED_EXPIRED: arrived 42.0 s after it was sent, limit 15 s for SAVE_WIFI",
           lambda c: acks.append(c.model_dump_json()))
    assert len(acks) == 1 and SECRET_CT not in acks[0]
    assert json.loads(acks[0])["params"] == {"ssid": "Cafe", "security": "wpa-psk", "hidden": False,
                                             "sealed": "withheld"}


async def test_works_with_the_robot_link_down(make_config, paths):
    """Adding a network to a device whose robot is off or uncabled is the
    normal setup case: nothing here needs the robot."""
    assert SafetyManager(make_config()).check("SAVE_WIFI", False, None, initiated_by="engineer-1").approved
    net = RobotNetwork(paths, runner=FakeRunner({REQ: _ok(saved="Cafe")}))
    net.console_wifi = True
    sender = CommandSender(_StubAdapter(raise_on_get_state=True), SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: None, cmd_timeout_s=10.0, robot_network=net,
                           network_report=_report)
    result = await sender.handle_command(_cmd("SAVE_WIFI", _save_params()))
    assert result.current_stage == "execution_completed", result.failure_reason


def test_site_moving_refusal_keeps_its_format():
    # "CODE: words", as every refusal: the console splits on ": ".
    assert command_sender.SITE_MOVING_REFUSAL.startswith("REJECTED_SITE_MOVING: the robot is moving")


def test_intake_and_sender_share_one_wifi_type_set():
    import command_intake
    import robot_network

    assert command_sender.WIFI_COMMAND_TYPES is robot_network.WIFI_COMMAND_TYPES
    assert command_intake.WIFI_COMMAND_TYPES is robot_network.WIFI_COMMAND_TYPES
    assert robot_network.WIFI_COMMAND_TYPES == frozenset(WIFI_TYPES)


@pytest.mark.parametrize("kind, params", [("SAVE_WIFI", None), ("FORGET_WIFI", {"ssid": "Far"})])
async def test_estop_latch_refuses_save_and_forget(make_config, paths, kind, params):
    """Ruling: saving and forgetting are settings, and the E-Stop latch
    refuses every setting (the convention)."""
    runner = FakeRunner({REQ: _ok(saved="Cafe", forgotten="Far")})
    sender, safety, _ = _sender(make_config, paths, runner)
    safety.trigger_estop()
    result = await sender.handle_command(_cmd(kind, params if params is not None else _save_params()))
    assert result.failure_reason.startswith("REJECTED_ESTOP"), result.failure_reason
    assert runner.calls == []


# --- SET_CONNECTION_MODE while a WiFi switch is pending (final review) -----------------

@pytest.mark.parametrize("outcome, age_s, refused", [
    ("switching", 20, True),
    ("requested", 2, True),
    ("switching", 600, False),       # an old record is not pending
    ("switched", 20, False),
    (None, 0, False),                # no record at all
])
async def test_mode_switch_refused_while_a_wifi_change_is_pending(make_config, paths, outcome, age_s, refused):
    from tests.test_connection_mode_bridge import FakeSwitch

    if outcome is not None:
        at = datetime.now(timezone.utc) - timedelta(seconds=age_s)
        _write(paths.last_change, json.dumps({"from_ssid": "wifi_PICT", "to_ssid": "Cafe", "at": at.isoformat(),
                                              "outcome": outcome, "reason": None, "by": "x"}))
    switch = FakeSwitch("dev")
    sender, _, _ = _sender(make_config, paths, FakeRunner(), mode_switch=switch)
    cmd = Command(command_id=f"c-mode-{outcome}-{age_s}", robot_id="robot-dev-01", type="SET_CONNECTION_MODE",
                  label="SET_CONNECTION_MODE", params={"mode": "cloud"}, initiated_by="engineer-1")
    result = await sender.handle_command(cmd)
    if refused:
        assert result.failure_reason.startswith("REJECTED_WIFI_CHANGE_PENDING"), result.failure_reason
        assert "connection mode" in result.failure_reason
        assert switch.requests == []
    else:
        assert result.current_stage == "execution_completed", result.failure_reason
        assert switch.requests == ["cloud"]


async def test_mode_switch_without_robot_network_is_not_refused(make_config, paths):
    from tests.test_connection_mode_bridge import FakeSwitch

    switch = FakeSwitch("dev")
    sender, _, _ = _sender(make_config, paths, FakeRunner(), mode_switch=switch, robot_network=None)
    cmd = Command(command_id="c-mode-none", robot_id="robot-dev-01", type="SET_CONNECTION_MODE",
                  label="SET_CONNECTION_MODE", params={"mode": "cloud"}, initiated_by="engineer-1")
    result = await sender.handle_command(cmd)
    assert result.current_stage == "execution_completed", result.failure_reason
    assert switch.requests == ["cloud"]
