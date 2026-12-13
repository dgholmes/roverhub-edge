"""The bridge's side of the connection mode (schema 0.0.49): the report it
publishes in every registration (connection_mode.py), and SET_CONNECTION_MODE
in the command sender -- refused unless the robot is idle, then handed to
`sudo roverhub-mode request <mode>` (faked here: nothing runs sudo).

Spec: the root repo's
docs/superpowers/specs/2026-12-13-connection-mode-from-the-console-design.md."""
import json
import subprocess
from pathlib import Path

import pytest

import command_sender
from command_sender import CommandSender
from connection_mode import (
    ConnectionMode,
    ModePaths,
    ModeSwitchRefused,
    current_mode,
    key_set,
    read_last_switch,
    sudo_allows_switch,
)
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MAP_SYNC_LOCKED_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SURVEY_LOCKED_COMMAND_TYPES,
    SafetyManager,
)
from shared.schemas.bridge_status import BridgeRegistration, ConnectionModeReport
from shared.schemas.commands import MISSION_SHARED_COMMAND_TYPES, WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter
from tests.test_set_site import FakeExecutor, FakeNav, FakeSurvey, FakeSync

KEY = "S3CRET-dev-4f9a"
CLOUD_KEY = "S3CRET-cloud-77e1"


def _write(path: Path, text: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


@pytest.fixture
def paths(tmp_path) -> ModePaths:
    etc = tmp_path / "etc" / "roverhub"
    return ModePaths(bridge_dir=tmp_path / "robot_bridge", mode_file=etc / "mode",
                     last_switch=etc / "mode-last-switch", staged_dropin=etc / "go2rtc-cloud.conf",
                     wg_sysfs=tmp_path / "sys" / "wg0", mode_bin=tmp_path / "sbin" / "roverhub-mode")


def _device(paths: ModePaths, mode="dev"):
    _write(paths.bridge_dir / "mode-dev.env", f"CLOUD_MQTT_URL='mqtt://roverhub-cloud:1884'\nCLOUD_API_KEY='{KEY}'\n")
    _write(paths.bridge_dir / "mode-cloud.env",
           f"CLOUD_MQTT_URL='mqtt://10.66.0.1:1883'\nCLOUD_API_KEY='{CLOUD_KEY}'\n")
    _write(paths.mode_file, mode + "\n")
    _write(paths.staged_dropin, "[Unit]\n")
    paths.wg_sysfs.mkdir(parents=True)


# --- reading ------------------------------------------------------------------------

def test_current_mode_reads_as_start_bridge_does(paths):
    assert current_mode(paths) is None                       # never moved over
    _write(paths.bridge_dir / "mode-dev.env", "")
    assert current_mode(paths) == "dev"                      # no word, mode-dev.env: dev
    _write(paths.mode_file, "cloud\r\n")
    assert current_mode(paths) == "cloud"
    _write(paths.mode_file, "lab\n")
    assert current_mode(paths) is None                       # start_bridge.sh refuses it


@pytest.mark.parametrize("text, expected", [
    (f"CLOUD_API_KEY='{KEY}'\n", True),
    (f'export CLOUD_API_KEY="{KEY}"\n', True),
    (f"CLOUD_API_KEY={KEY} # dev\n", True),
    ("CLOUD_API_KEY=''\n", False),
    ("CLOUD_API_KEY=\n", False),
    (f"# CLOUD_API_KEY='{KEY}'\n", False),
    (f"CLOUD_API_KEY='{KEY}'\nCLOUD_API_KEY=''\n", False),   # the last one wins
    ("CLOUD_MQTT_URL='x'\n", False),
])
def test_key_set_tests_the_value_without_keeping_it(tmp_path, text, expected):
    assert key_set(_write(tmp_path / "m.env", text)) is expected


def test_key_set_on_a_missing_file(tmp_path):
    assert key_set(tmp_path / "none.env") is False


def test_read_last_switch(paths):
    assert read_last_switch(paths.last_switch) is None
    _write(paths.last_switch, "from=dev\nto=cloud\nat=1765630000\noutcome=reverted\n"
                              "reason=no tunnel handshake: wg0 has not shaken hands\n")
    rec = read_last_switch(paths.last_switch)
    assert rec == {"from_mode": "dev", "to_mode": "cloud", "at": "2025-12-13T12:46:40+00:00",
                   "outcome": "reverted", "reason": "no tunnel handshake: wg0 has not shaken hands"}
    _write(paths.last_switch, "from=dev\nto=cloud\nat=1765630000\noutcome=switched\nreason=\n")
    assert read_last_switch(paths.last_switch)["reason"] is None


@pytest.mark.parametrize("text", [
    "from=dev\nto=lte\nat=1\noutcome=switched\n",
    "from=dev\nto=cloud\nat=soon\noutcome=switched\n",
    "from=dev\nto=cloud\nat=1\noutcome=done\n",
    "garbage",
])
def test_a_record_that_does_not_parse_is_none(paths, text):
    _write(paths.last_switch, text)
    assert read_last_switch(paths.last_switch) is None


def test_the_report_validates_and_carries_no_key(paths):
    _device(paths, "cloud")
    _write(paths.last_switch, "from=dev\nto=cloud\nat=1765630000\noutcome=switching\nreason=\n")
    cm = ConnectionMode(paths, console_switch=True)
    report = cm.report()
    assert ConnectionModeReport.model_validate(report).model_dump(mode="json")["mode"] == "cloud"
    assert report["tunnel_up"] and report["cloud_installed"] and report["cloud_key_set"] and report["dev_key_set"]
    assert report["console_switch"] is True
    assert report["last_switch"]["outcome"] == "switching"
    text = json.dumps(report)
    assert KEY not in text and CLOUD_KEY not in text
    # In the registration as the bridge builds it (a dict).
    BridgeRegistration.model_validate({"bridge_id": "b", "site_id": "s", "robot_id": "r", "robot_type": "quad",
                                       "connection_mode": report})


def test_the_report_of_a_device_never_set_up(paths):
    report = ConnectionMode(paths).report()
    assert report == {"mode": None, "tunnel_up": False, "cloud_installed": False, "cloud_key_set": False,
                      "dev_key_set": False, "console_switch": False, "last_switch": None}


def test_cloud_is_installed_only_with_its_file_and_the_staged_dropin(paths):
    _device(paths)
    paths.staged_dropin.unlink()
    assert ConnectionMode(paths).report()["cloud_installed"] is False


# --- sudo -----------------------------------------------------------------------------

class Runner:
    def __init__(self, rc=0, stdout="", stderr="", exc=None):
        self.rc, self.stdout, self.stderr, self.exc = rc, stdout, stderr, exc
        self.calls = []

    def __call__(self, argv, **kwargs):
        self.calls.append(argv)
        if self.exc is not None:
            raise self.exc
        return subprocess.CompletedProcess(argv, self.rc, self.stdout, self.stderr)


def test_sudo_check_asks_for_the_exact_request(paths, monkeypatch):
    monkeypatch.setattr("connection_mode.os.name", "posix")
    _write(paths.mode_bin, "#!/bin/bash\n")
    runner = Runner(rc=0)
    assert sudo_allows_switch(paths.mode_bin, runner) is True
    assert runner.calls == [["sudo", "-n", "-l", str(paths.mode_bin), "request", "cloud"]]
    assert sudo_allows_switch(paths.mode_bin, Runner(rc=1)) is False
    assert sudo_allows_switch(paths.mode_bin, Runner(exc=FileNotFoundError("sudo"))) is False


def test_sudo_check_without_the_script(paths, monkeypatch):
    monkeypatch.setattr("connection_mode.os.name", "posix")
    runner = Runner(rc=0)
    assert sudo_allows_switch(paths.mode_bin, runner) is False
    assert runner.calls == []


async def test_request_runs_exactly_the_sudoers_command(paths):
    runner = Runner(rc=0, stdout="switching dev -> cloud in 5 s\n")
    line = await ConnectionMode(paths, runner=runner).request("cloud")
    assert line == "switching dev -> cloud in 5 s"
    assert runner.calls == [["sudo", "-n", str(paths.mode_bin), "request", "cloud"]]


async def test_request_refused_carries_roverhub_modes_line(paths):
    runner = Runner(rc=1, stderr="roverhub-mode: the bridge is busy (control:alice): end the run\n")
    with pytest.raises(ModeSwitchRefused, match=r"^the bridge is busy \(control:alice\)"):
        await ConnectionMode(paths, runner=runner).request("cloud")


async def test_request_without_the_sudo_rule_says_how_to_fix_it(paths):
    runner = Runner(rc=1, stderr="sudo: a password is required\n")
    with pytest.raises(ModeSwitchRefused, match="install_cloud_mode.sh"):
        await ConnectionMode(paths, runner=runner).request("dev")


async def test_request_timeout_and_unknown_mode(paths):
    with pytest.raises(ModeSwitchRefused, match="did not answer"):
        await ConnectionMode(paths, runner=Runner(exc=subprocess.TimeoutExpired("sudo", 20))).request("cloud")
    runner = Runner()
    with pytest.raises(ModeSwitchRefused):
        await ConnectionMode(paths, runner=runner).request("cloud --force")
    assert runner.calls == []


# --- the command ----------------------------------------------------------------------

def test_classified_like_set_site():
    t = "SET_CONNECTION_MODE"
    assert t in WIRED_COMMAND_TYPES and t not in MISSION_SHARED_COMMAND_TYPES
    assert t in MISSION_FORBIDDEN_STEP_TYPES and t in SETTING_COMMAND_TYPES and t in BATTERY_ALWAYS_COMMAND_TYPES
    assert t in SURVEY_LOCKED_COMMAND_TYPES and t in MAP_SYNC_LOCKED_COMMAND_TYPES
    assert t in command_sender.SITE_MOVE_LOCKED_COMMAND_TYPES


class FakeSwitch:
    """ConnectionMode as the sender sees it."""

    def __init__(self, mode="dev", console_switch=True, refuse=None):
        self._mode, self.console_switch, self.refuse = mode, console_switch, refuse
        self.requests = []

    def mode(self):
        return self._mode

    async def request(self, mode):
        self.requests.append(mode)
        if self.refuse:
            raise ModeSwitchRefused(self.refuse)
        return f"switching {self._mode} -> {mode} in 5 s"


def _cmd(params, by="engineer-1"):
    return Command(command_id=f"c-mode-{id(params)}", robot_id="robot-dev-01", type="SET_CONNECTION_MODE",
                   label="SET_CONNECTION_MODE", params=params, initiated_by=by)


def _sender(make_config, events, switch=None, nav=None, executor=None, survey=None, sync=None):
    safety = SafetyManager(make_config())
    if sync is not None:
        safety.map_sync_source = lambda: sync.active
    if survey is not None:
        safety.survey_source = lambda: survey.lidar_held
    sender = CommandSender(
        _StubAdapter(), safety, lambda c: events.append(("ack", c.current_stage)),
        battery_percent_provider=lambda: 80.0, nav=nav, map_sync=sync, survey=survey, cmd_timeout_s=10.0,
        connection_mode=switch, connection_mode_requested=lambda: events.append(("registration",)))
    if executor is not None:
        sender.attach_mission_executor(executor)
    return sender, safety


async def test_a_request_from_an_idle_robot(make_config):
    events, switch = [], FakeSwitch("dev")
    sender, _ = _sender(make_config, events, switch)
    result = await sender.handle_command(_cmd({"mode": "cloud"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"mode": "cloud", "switching": True, "message": "switching dev -> cloud in 5 s"}
    assert switch.requests == ["cloud"]
    # The registration (last_switch: requested) goes out before the ack, both
    # well inside the 5 s before the bridge restarts.
    assert events.index(("registration",)) < events.index(("ack", "execution_completed"))


async def test_it_needs_no_control_and_works_with_no_robot_link(make_config):
    safety = SafetyManager(make_config())
    assert safety.check("SET_CONNECTION_MODE", False, None, initiated_by="engineer-1").approved
    assert not safety.check("SET_CONNECTION_MODE", True, 80.0, initiated_by="mission:run-1").approved


@pytest.mark.parametrize("case, code", [
    ({"nav": FakeNav(active=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"takeover": True}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"executor": FakeExecutor(active_run=object())}, "REJECTED_RUN_ACTIVE"),
    ({"survey": FakeSurvey(busy=True)}, "REJECTED_SURVEY_ACTIVE"),
    ({"survey": FakeSurvey(busy=True, lidar_held=True)}, "REJECTED_SURVEY_ACTIVE"),
    ({"estop": True}, "REJECTED_ESTOP"),
    # Anyone holding control, the sender included: release it first.
    ({"owner": "operator-1"}, "REJECTED_CONTROL_HELD"),
    ({"owner": "engineer-1"}, "REJECTED_CONTROL_HELD"),
    ({"sync": FakeSync(active=True)}, "REJECTED_MAP_SYNCING"),
    ({"site_moving": True}, "REJECTED_SITE_MOVING"),
    ({"params": {"mode": "lte"}}, "REJECTED_INVALID_PARAMS"),
    ({"params": {}}, "REJECTED_INVALID_PARAMS"),
    ({"params": {"mode": "dev"}}, "REJECTED_INVALID_PARAMS"),              # already dev
    ({"switch": None}, "REJECTED_MODE_SWITCH_UNAVAILABLE"),
    ({"switch": FakeSwitch(mode=None)}, "REJECTED_MODE_SWITCH_UNAVAILABLE"),   # never moved over
    ({"switch": FakeSwitch(console_switch=False)}, "REJECTED_MODE_SWITCH_UNAVAILABLE"),
    ({"switch": FakeSwitch(refuse="no tunnel handshake: wg0 ...")}, "REJECTED_MODE_SWITCH_REFUSED"),
])
async def test_refused_unless_idle_and_installed(make_config, case, code):
    events = []
    switch = case.get("switch", FakeSwitch("dev"))
    sender, safety = _sender(make_config, events, switch, nav=case.get("nav"), executor=case.get("executor"),
                             survey=case.get("survey"), sync=case.get("sync"))
    if case.get("estop"):
        safety.trigger_estop()
    if case.get("takeover"):
        sender._takeovers = 1
    if case.get("owner"):
        safety.acquire_control(case["owner"])
    if case.get("site_moving"):
        sender._site_moving = True
    result = await sender.handle_command(_cmd(case.get("params", {"mode": "cloud"}), by=case.get("owner", "eng")))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith(code), result.failure_reason
    assert ("registration",) not in events
    if code != "REJECTED_MODE_SWITCH_REFUSED" and switch is not None:
        assert switch.requests == []


async def test_a_refusal_carries_the_reason(make_config):
    events, switch = [], FakeSwitch("dev", refuse="no tunnel handshake: wg0 has not shaken hands")
    sender, _ = _sender(make_config, events, switch)
    result = await sender.handle_command(_cmd({"mode": "cloud"}))
    assert result.failure_reason == "REJECTED_MODE_SWITCH_REFUSED: no tunnel handshake: wg0 has not shaken hands"
