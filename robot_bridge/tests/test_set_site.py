"""Move to another site (SET_SITE, schema 0.0.29): the site choice file
(site_choice.py) read over SITE_ID (config.py), the command sender's idle
guards, the map choice cleared, the ack before the restart, and main's
restart seam (SiteRestart). Nothing here exits the test process: the sender
is handed a recording seam, and SiteRestart raises BridgeRestart for
__main__ to turn into the exit.

The choice files are conftest's: SITE_CHOICE_FILE and NAV_MAP_CHOICE_FILE
point at empty temp directories for every test."""
import asyncio
import json
import os

import pytest

import nav_map_choice
import site_choice
from command_sender import CommandSender
from config import BridgeConfig
from main import BridgeRestart, SiteRestart
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MAP_SYNC_LOCKED_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SURVEY_LOCKED_COMMAND_TYPES,
    SafetyManager,
)
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter

HERE, THERE = "site-dev", "site-b"
CHOICE = nav_map_choice.NavMapChoice("map-lobby", 0, "/m/loc.yaml", "/m/plan.yaml", "/m/zones.json")


def _cmd(params, by="engineer-1"):
    return Command(command_id=f"c-site-{id(params)}", robot_id="robot-dev-01", type="SET_SITE", label="SET_SITE",
                   params=params, initiated_by=by)


class FakeNav:
    def __init__(self, active=False, rechecking=False):
        self.active, self.rechecking = active, rechecking


class FakeExecutor:
    def __init__(self, active_run=None):
        self.active_run = active_run

    def step_may_dispatch(self, initiated_by):
        return True


class FakeSurvey:
    def __init__(self, busy=False, lidar_held=False):
        self.busy, self.lidar_held = busy, lidar_held


class FakeSync:
    def __init__(self, active=False):
        self.active = active


def _sender(make_config, events, nav=None, executor=None, survey=None, sync=None, restart=True):
    """`events` records acks ("ack", stage) and restarts ("restart", site)
    in the order they happen."""
    safety = SafetyManager(make_config())
    if sync is not None:
        safety.map_sync_source = lambda: sync.active
    if survey is not None:
        safety.survey_source = lambda: survey.lidar_held
    sender = CommandSender(
        _StubAdapter(), safety, lambda c: events.append(("ack", c.current_stage)),
        battery_percent_provider=lambda: 80.0, nav=nav, map_sync=sync, survey=survey, site_id=HERE,
        restart_bridge=(lambda site: events.append(("restart", site))) if restart else None)
    if executor is not None:
        sender.attach_mission_executor(executor)
    return sender, safety


def _site_file() -> str:
    return site_choice.choice_path()


def test_set_site_is_wired_a_setting_and_never_a_mission_step():
    assert "SET_SITE" in WIRED_COMMAND_TYPES
    assert "SET_SITE" in MISSION_FORBIDDEN_STEP_TYPES
    assert "SET_SITE" in SETTING_COMMAND_TYPES and "SET_SITE" in BATTERY_ALWAYS_COMMAND_TYPES
    assert "SET_SITE" in SURVEY_LOCKED_COMMAND_TYPES and "SET_SITE" in MAP_SYNC_LOCKED_COMMAND_TYPES


async def test_set_site_writes_choice_clears_map_and_restarts(make_config):
    nav_map_choice.write(CHOICE)
    events = []
    sender, _ = _sender(make_config, events)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"site_id": THERE, "restarting": True}
    with open(_site_file(), encoding="utf-8") as handle:
        assert json.load(handle) == {"site_id": THERE}
    assert site_choice.read() == THERE
    # A map belongs to one site.
    assert not os.path.exists(nav_map_choice.choice_path())
    # The restart is asked for once, and only after the last ack went out.
    assert [e for e in events if e[0] == "restart"] == [("restart", THERE)]
    assert events[-2:] == [("ack", "execution_completed"), ("restart", THERE)]


async def test_a_device_with_no_map_choice_moves_too(make_config):
    events = []
    sender, _ = _sender(make_config, events)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert site_choice.read() == THERE
    assert events[-1] == ("restart", THERE)


@pytest.mark.parametrize("case, code", [
    ({"nav": FakeNav(active=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"nav": FakeNav(rechecking=True)}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"takeover": True}, "REJECTED_NAV_GOAL_ACTIVE"),
    ({"executor": FakeExecutor(active_run=object())}, "REJECTED_RUN_ACTIVE"),
    ({"survey": FakeSurvey(busy=True)}, "REJECTED_SURVEY_ACTIVE"),             # processing
    ({"survey": FakeSurvey(busy=True, lidar_held=True)}, "REJECTED_SURVEY_ACTIVE"),
    ({"estop": True}, "REJECTED_ESTOP"),
    ({"sync": FakeSync(active=True)}, "REJECTED_MAP_SYNCING"),
    ({"params": {"site_id": "site/b"}}, "REJECTED_INVALID_PARAMS"),
    ({"params": {"site_id": "+"}}, "REJECTED_INVALID_PARAMS"),
    ({"params": {}}, "REJECTED_INVALID_PARAMS"),
    ({"params": {"site_id": HERE}}, "REJECTED_INVALID_PARAMS"),                # already here
])
async def test_set_site_refused_unless_idle(make_config, case, code):
    """Each refusal: no file written, the map choice kept, no restart."""
    nav_map_choice.write(CHOICE)
    events = []
    sender, safety = _sender(make_config, events, nav=case.get("nav"), executor=case.get("executor"),
                             survey=case.get("survey"), sync=case.get("sync"))
    if case.get("estop"):
        safety.trigger_estop()
    if case.get("takeover"):
        sender._takeovers = 1
    result = await sender.handle_command(_cmd(case.get("params", {"site_id": THERE})))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith(code), result.failure_reason
    assert not os.path.exists(_site_file())
    assert nav_map_choice.read() == CHOICE
    assert not any(e[0] == "restart" for e in events)


async def test_a_bridge_that_cannot_restart_itself_refuses(make_config):
    events = []
    sender, _ = _sender(make_config, events, restart=False)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed"
    assert "restart" in result.failure_reason
    assert not os.path.exists(_site_file())


async def test_a_failed_write_puts_the_map_choice_back(make_config, monkeypatch):
    nav_map_choice.write(CHOICE)

    def _full(site_id, path=None):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(site_choice, "write", _full)
    events = []
    sender, _ = _sender(make_config, events)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("moving the robot failed:"), result.failure_reason
    assert nav_map_choice.read() == CHOICE
    assert not any(e[0] == "restart" for e in events)


async def test_the_gate_refuses_it_while_a_survey_has_the_lidar(make_config):
    safety = SafetyManager(make_config())
    safety.survey_source = lambda: True
    assert safety.check("SET_SITE", True, 80.0, initiated_by="engineer-1").rejection_code == \
        "REJECTED_SURVEY_ACTIVE"
    safety = SafetyManager(make_config())
    safety.map_sync_source = lambda: True
    assert safety.check("SET_SITE", True, 80.0, initiated_by="engineer-1").rejection_code == "REJECTED_MAP_SYNCING"
    # A setting: no robot link, no battery, no control needed.
    safety = SafetyManager(make_config())
    assert safety.check("SET_SITE", False, None, initiated_by="engineer-1").approved
    assert not safety.check("SET_SITE", True, 80.0, initiated_by="mission:run-1").approved


# ---- the choice file and config ---------------------------------------------------


def test_site_choice_round_trip_and_refusals():
    assert site_choice.read() is None
    site_choice.write(THERE)
    assert site_choice.read() == THERE
    for bad in ("", "a/b", "+", "#", "a b", "x" * 65):
        with pytest.raises(site_choice.SiteChoiceError):
            site_choice.write(bad)
    assert site_choice.read() == THERE
    for text in ("{broken", "[]", '{"site_id": "a/b"}', '{"site": "x"}'):
        with open(_site_file(), "w", encoding="utf-8") as handle:
            handle.write(text)
        with pytest.raises(site_choice.SiteChoiceError):
            site_choice.read()


def test_config_reads_site_choice_over_env(monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    monkeypatch.setenv("NAV_ZONES_FILE", "/env/zones.json")
    assert BridgeConfig.from_env().site_id == HERE
    site_choice.write(THERE)
    config = BridgeConfig.from_env()
    assert config.site_id == THERE
    # .env's map is .env's site's: not used at another site.
    assert (config.nav_map_id, config.nav_zones_file) == ("", "")
    # A map chosen from the console at the new site is.
    nav_map_choice.write(CHOICE)
    config = BridgeConfig.from_env()
    assert (config.nav_map_id, config.nav_zones_file) == ("map-lobby", "/m/zones.json")


def test_moved_back_to_the_env_site_uses_its_map_again(monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    monkeypatch.setenv("NAV_ZONES_FILE", "/env/zones.json")
    site_choice.write(HERE)
    config = BridgeConfig.from_env()
    assert (config.site_id, config.nav_map_id) == (HERE, "map-from-env")


def test_a_broken_site_choice_falls_back_to_env(monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    with open(_site_file(), "w", encoding="utf-8") as handle:
        handle.write("{broken")
    config = BridgeConfig.from_env()
    assert (config.site_id, config.nav_map_id) == (HERE, "map-from-env")


# ---- main's restart seam ----------------------------------------------------------


async def test_site_restart_disconnects_then_ends_the_bridge():
    calls = []
    restart = SiteRestart(lambda: calls.append("disconnect"))
    task = asyncio.ensure_future(restart.run())
    await asyncio.sleep(0)
    assert not task.done() and calls == []
    restart.request(THERE)
    with pytest.raises(BridgeRestart) as caught:
        await asyncio.wait_for(task, 1.0)
    assert caught.value.site_id == THERE
    assert calls == ["disconnect"]


async def test_site_restart_ends_the_bridge_even_if_the_goodbye_fails():
    def _broken():
        raise RuntimeError("socket gone")

    restart = SiteRestart(_broken)
    task = asyncio.ensure_future(restart.run())
    restart.request(THERE)
    with pytest.raises(BridgeRestart):
        await asyncio.wait_for(task, 1.0)
