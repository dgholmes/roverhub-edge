"""The robot's idle safe stop, set from the console (SET_IDLE_TIMEOUT, schema
0.0.47; idle_setting.py).

The setting is kept on the device, overrides IDLE_PASSIVE_TIMEOUT_S from .env
(which stays the default), applies to the running IdleMonitor at once with
its clock re-armed, sizes a restored hold's window after a restart, and rides
on every /state. It moves nothing: the gate accepts it from anyone, at any
battery, during a mission -- refused only under the E-Stop latch, as every
setting is. conftest points IDLE_SETTING_FILE at an empty temp directory for
every test."""
import json
import os
from types import SimpleNamespace

import pytest

import idle_setting
from bridge_state import open_bridge_state, state_path
from command_sender import CommandSender
from idle_monitor import IdleMonitor
from idle_setting import IdleTimeout, open_idle_timeout
from main import _LatestState, build_state_update
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SafetyManager,
    mission_step_allowed,
)
from shared.schemas.commands import MISSION_SHARED_COMMAND_TYPES, WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter
from tests.test_idle_monitor import _Clock, _FakeAdapter


def _cmd(params, by="operator-1"):
    return Command(command_id=f"c-idle-{id(params)}", robot_id="robot-dev-01", type="SET_IDLE_TIMEOUT",
                   label="SET_IDLE_TIMEOUT", params=params, initiated_by=by)


def _sender(make_config, adapter=None, battery=80.0, path=None, hook=True, **config):
    applied = []
    safety = SafetyManager(make_config(**config))
    sender = CommandSender(adapter or _StubAdapter(), safety, lambda c: None,
                           battery_percent_provider=lambda: battery, idle_setting_file=path,
                           idle_timeout_changed=applied.append if hook else None)
    return sender, safety, applied


def _written(path=None):
    with open(path or idle_setting.setting_path(), encoding="utf-8") as handle:
        return json.load(handle)


# ---- the contract ------------------------------------------------------------------------


def test_a_wired_setting_shared_with_a_mission_that_no_program_carries():
    assert "SET_IDLE_TIMEOUT" in WIRED_COMMAND_TYPES
    assert "SET_IDLE_TIMEOUT" in MISSION_SHARED_COMMAND_TYPES
    assert "SET_IDLE_TIMEOUT" in SETTING_COMMAND_TYPES
    # A supervisor's setting, like Greeter mode's: never a program step.
    assert "SET_IDLE_TIMEOUT" in MISSION_FORBIDDEN_STEP_TYPES
    assert not mission_step_allowed("SET_IDLE_TIMEOUT")
    # Not new work: it is approved before the battery gate (SETTING_COMMAND_TYPES).
    assert "SET_IDLE_TIMEOUT" not in BATTERY_ALWAYS_COMMAND_TYPES


def test_changing_it_does_not_pause_greeter_mode():
    from greeter import SETTINGS_ONLY_COMMANDS

    assert "SET_IDLE_TIMEOUT" in SETTINGS_ONLY_COMMANDS


def test_the_config_names_the_file(make_config, monkeypatch):
    assert make_config().idle_setting_file == ""
    monkeypatch.setenv("IDLE_SETTING_FILE", " /tmp/idle.json ")
    assert type(make_config()).from_env().idle_setting_file == "/tmp/idle.json"


def test_the_default_path(monkeypatch):
    monkeypatch.delenv(idle_setting.ENV_VAR, raising=False)
    assert idle_setting.setting_path("").replace("\\", "/").endswith("/.local/state/roverhub/idle.json")
    assert idle_setting.setting_path("/x/i.json") == "/x/i.json"


# ---- the file and its precedence over .env ---------------------------------------------


def test_nothing_stored_is_env(tmp_path):
    timeout = open_idle_timeout(300.0, str(tmp_path / "idle.json"))
    assert (timeout.seconds, timeout.source, timeout.reported()) == (300.0, "env", 300)


@pytest.mark.parametrize("value", [0, 60, 600, 7200])
def test_a_stored_value_overrides_env(tmp_path, value):
    where = str(tmp_path / "state" / "idle.json")
    idle_setting.write(value, where)
    timeout = open_idle_timeout(300.0, where)
    assert (timeout.seconds, timeout.source, timeout.reported()) == (float(value), "console", value)


@pytest.mark.parametrize("content", ["{not json", '{"timeout_s": 30}', '{"timeout_s": false}',
                                     '{"timeout_s": "600"}', '{"timeout_s": 600.0}', "[600]", "{}"])
def test_an_unusable_file_is_env_with_a_warning(tmp_path, caplog, content):
    where = tmp_path / "idle.json"
    where.write_text(content, encoding="utf-8")
    value, problem = idle_setting.load(str(where))
    assert value is None and problem is not None
    timeout = open_idle_timeout(450.0, str(where))
    assert (timeout.seconds, timeout.source) == (450.0, "env")
    assert "using IDLE_PASSIVE_TIMEOUT_S" in caplog.text


@pytest.mark.parametrize("value", [30, -1, 7201, True, 600.0])
def test_write_refuses_what_load_would_not_read(tmp_path, value):
    with pytest.raises(ValueError):
        idle_setting.write(value, str(tmp_path / "idle.json"))
    assert not (tmp_path / "idle.json").exists()


def test_reported_is_whole_non_negative_seconds():
    assert IdleTimeout(-5.0).reported() == 0
    assert IdleTimeout(299.6).reported() == 300
    assert IdleTimeout(0.0).reported() == 0


# ---- the command -------------------------------------------------------------------------


@pytest.mark.parametrize("value", [0, 300, 600, 1800, 3600])
async def test_it_is_written_applied_and_answered(make_config, value):
    sender, _, applied = _sender(make_config)
    done = await sender.handle_command(_cmd({"timeout_s": value}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result == {"timeout_s": value}
    assert _written() == {"timeout_s": value}
    assert applied == [value]


@pytest.mark.parametrize("params", [{}, None, {"timeout_s": 30}, {"timeout_s": 7201}, {"timeout_s": -1},
                                    {"timeout_s": False}, {"timeout_s": "600"}, {"timeout_s": 600.5}])
async def test_bad_params_are_refused_and_nothing_changes(make_config, params):
    sender, _, applied = _sender(make_config)
    done = await sender.handle_command(_cmd(params))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_INVALID_PARAMS:"), done.failure_reason
    assert not os.path.exists(idle_setting.setting_path())
    assert applied == []


async def test_a_write_that_fails_fails_the_command_and_applies_nothing(make_config, monkeypatch):
    def refuse(*_a, **_k):
        raise PermissionError(13, "Permission denied")

    monkeypatch.setattr(idle_setting.os, "replace", refuse)
    sender, _, applied = _sender(make_config)
    done = await sender.handle_command(_cmd({"timeout_s": 600}))
    assert done.current_stage == "execution_failed"
    assert "Permission denied" in done.failure_reason
    assert applied == []
    leftovers = [n for n in os.listdir(os.path.dirname(idle_setting.setting_path())) if n.endswith(".tmp")]
    assert leftovers == []


async def test_without_an_idle_monitor_it_is_refused(make_config):
    sender, _, _ = _sender(make_config, hook=False)
    done = await sender.handle_command(_cmd({"timeout_s": 600}))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_IDLE_TIMEOUT_UNAVAILABLE:"), done.failure_reason
    assert not os.path.exists(idle_setting.setting_path())


async def test_an_old_shared_refuses_and_says_how_to_update(make_config, monkeypatch):
    from shared.schemas import commands as schema

    monkeypatch.delattr(schema, "SetIdleTimeoutParams")
    sender, _, applied = _sender(make_config)
    done = await sender.handle_command(_cmd({"timeout_s": 600}))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_IDLE_TIMEOUT_UNAVAILABLE:"), done.failure_reason
    assert "older than 0.0.47" in done.failure_reason
    assert applied == []


def _owner(name):
    return lambda sender, safety: safety.acquire_control(name)


def _fallen(sender, safety):
    safety.posture_source = lambda: "fallen"


@pytest.mark.parametrize("case", [
    SimpleNamespace(name="nobody in control"),
    SimpleNamespace(name="another operator in control", setup=_owner("operator-2")),
    SimpleNamespace(name="a mission running", setup=_owner("mission:run-1")),
    SimpleNamespace(name="in passive", adapter=lambda: _StubAdapter(sdk_state="passive")),
    SimpleNamespace(name="fallen", setup=_fallen),
    SimpleNamespace(name="battery critical", battery=2.0),
    SimpleNamespace(name="battery unknown", battery=None),
], ids=lambda case: case.name)
async def test_accepted_whatever_the_robot_is_doing(make_config, case):
    adapter = getattr(case, "adapter", _StubAdapter)()
    sender, safety, applied = _sender(make_config, adapter=adapter, battery=getattr(case, "battery", 80.0))
    if getattr(case, "setup", None):
        case.setup(sender, safety)
    done = await sender.handle_command(_cmd({"timeout_s": 0}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert applied == [0]
    assert adapter.set_state_calls == []                  # nothing was asked of the robot


async def test_refused_under_the_estop_latch_like_every_setting(make_config):
    sender, safety, applied = _sender(make_config)
    safety.trigger_estop()
    done = await sender.handle_command(_cmd({"timeout_s": 0}))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason == "REJECTED_ESTOP"
    assert applied == []


# ---- IdleMonitor, live -------------------------------------------------------------------


def _monitor(make_config, adapter, clock, env_s=3600.0, stored=None):
    timeout = IdleTimeout(env_s, stored)
    return IdleMonitor(adapter, make_config(idle_passive_timeout_s=env_s), clock=clock, timeout=timeout), timeout


async def test_the_monitor_runs_on_the_stored_value_not_env(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor, _ = _monitor(make_config, adapter, clock, env_s=3600.0, stored=300)
    clock.advance(301.0)
    assert await monitor.check_once() is True


async def test_shortening_re_arms_so_it_does_not_fire_at_once(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor, timeout = _monitor(make_config, adapter, clock, env_s=3600.0)
    clock.advance(1000.0)                     # idle far longer than the new time
    monitor.set_timeout_s(300)
    assert timeout.seconds == 300.0 and timeout.source == "console" and monitor.timeout_s == 300.0
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []
    clock.advance(299.0)
    assert await monitor.check_once() is False
    clock.advance(2.0)
    assert await monitor.check_once() is True
    assert len(adapter.set_state_calls) == 1                  # its safe-stop target, once


async def test_never_stops_it_for_good(make_config):
    adapter, clock = _FakeAdapter(), _Clock()
    monitor, _ = _monitor(make_config, adapter, clock, env_s=300.0)
    monitor.set_timeout_s(0)
    clock.advance(100_000.0)
    assert await monitor.check_once() is False
    assert adapter.set_state_calls == []


async def test_after_a_power_down_a_new_time_arms_it_again(make_config):
    adapter, clock = _FakeAdapter(sdk_state="balance_stand", robot_type="quad"), _Clock()
    monitor, _ = _monitor(make_config, adapter, clock, env_s=300.0)
    clock.advance(301.0)
    assert await monitor.check_once() is True
    adapter.sdk_state = "balance_stand"
    monitor.set_timeout_s(600)
    clock.advance(601.0)
    assert await monitor.check_once() is True


def test_without_a_holder_it_reads_the_config(make_config):
    monitor = IdleMonitor(object(), make_config(idle_passive_timeout_s=120.0), clock=_Clock())
    assert monitor.timeout_s == 120.0


# ---- after a restart, and on /state ------------------------------------------------------


def test_a_restored_hold_is_judged_by_the_live_value(make_config, tmp_path):
    """bridge_state sizes a restored operator hold by idle's window: the value
    in use (the console's), not .env's."""
    config = make_config(idle_passive_timeout_s=60.0, bridge_state_dir=str(tmp_path))
    now = 10_000.0
    path = state_path(config.bridge_state_dir)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({
        "version": 1, "robot_id": config.robot_id, "estop_latched": False,
        "control_owner": "operator-1", "last_command_at": now - 200.0,
    }), encoding="utf-8")
    # .env's 60 s would drop it; the console's 600 s keeps it.
    restored, persister = open_bridge_state(config, SafetyManager(config), "boot", clock=lambda: now,
                                            idle_passive_timeout_s=600.0)
    persister.close()
    assert restored.control_owner == "operator-1"
    restored, persister = open_bridge_state(config, SafetyManager(config), "boot", clock=lambda: now)
    persister.close()
    assert restored.control_owner is None


def test_state_update_carries_it(make_config):
    latest = _LatestState()
    latest.update("balance_stand", "STAND", "walk", "quad")
    args = (make_config(), latest, "upright", None, None, "boot", "2026-12-13T00:00:00Z")
    assert build_state_update(*args).idle_timeout_s is None
    assert build_state_update(*args, idle_timeout_s=0).idle_timeout_s == 0
    assert build_state_update(*args, idle_timeout_s=600).idle_timeout_s == 600
