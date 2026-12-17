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
import command_sender
from main import BridgeRestart, SiteRestart, site_restart_seam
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
    """MapSync as SET_SITE sees it: `active`, and the nav unit's restart
    (MapSync.restart_nav_for_move), recorded with what the files held when
    it was asked for."""

    def __init__(self, active=False):
        self.active = active
        self.nav_restarts = []

    def restart_nav_for_move(self):
        self.nav_restarts.append((site_choice.read(), nav_map_choice.read_bytes()))
        return 4242


def _sender(make_config, events, nav=None, executor=None, survey=None, sync=None, restart=True, cmd_timeout_s=10.0,
            site_id=HERE):
    """`events` records acks ("ack", stage) and restarts ("restart", site)
    in the order they happen."""
    safety = SafetyManager(make_config())
    if sync is not None:
        safety.map_sync_source = lambda: sync.active
    if survey is not None:
        safety.survey_source = lambda: survey.lidar_held
    sender = CommandSender(
        _StubAdapter(), safety, lambda c: events.append(("ack", c.current_stage)),
        battery_percent_provider=lambda: 80.0, nav=nav, map_sync=sync, survey=survey, site_id=site_id,
        cmd_timeout_s=cmd_timeout_s,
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
    ({"owner": "operator-1"}, "REJECTED_CONTROL_HELD"),                        # a person holds it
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
    if case.get("owner"):
        safety.acquire_control(case["owner"])
    by = case.get("owner", "engineer-1")
    result = await sender.handle_command(_cmd(case.get("params", {"site_id": THERE}), by=by))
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
    # Final review M6: a code the console can word, not a bare sentence.
    assert result.failure_reason.startswith("REJECTED_SITE_MOVE_UNAVAILABLE:"), result.failure_reason
    assert "restart" in result.failure_reason and "systemd" in result.failure_reason
    assert not os.path.exists(_site_file())


async def test_an_old_shared_refuses_with_a_code_and_says_how_to_update(make_config, monkeypatch):
    """Final review M6: not REJECTED_INVALID_PARAMS, and what to do."""
    from shared.schemas import commands as schema

    monkeypatch.delattr(schema, "SetSiteParams")
    events = []
    sender, _ = _sender(make_config, events)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("REJECTED_SITE_MOVE_UNAVAILABLE:"), result.failure_reason
    assert "0.0.29" in result.failure_reason and "update_edge.sh" in result.failure_reason
    assert not os.path.exists(_site_file())


# ---- the nav stack follows the move (final review I2) ------------------------------


async def test_moving_back_to_the_env_site_restarts_nav_onto_envs_map(make_config, monkeypatch):
    """The bug: the map choice was removed but Nav2 kept running the other
    site's map while the restarted bridge read .env's. Now the nav unit is
    restarted after the files move, so both read .env's / nav.env's."""
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    monkeypatch.setenv("NAV_ZONES_FILE", "/env/zones.json")
    site_choice.write(THERE)
    nav_map_choice.write(CHOICE)                       # a map chosen at THERE
    sync = FakeSync()
    events = []
    sender, _ = _sender(make_config, events, sync=sync, site_id=THERE)
    result = await sender.handle_command(_cmd({"site_id": HERE}))
    assert result.current_stage == "execution_completed", result.failure_reason
    # Asked for once, after the site was written and the choice removed.
    assert sync.nav_restarts == [(HERE, None)]
    config = BridgeConfig.from_env()
    assert (config.site_id, config.nav_map_id, config.nav_zones_file) == \
        (HERE, "map-from-env", "/env/zones.json")


async def test_moving_elsewhere_restarts_nav_and_leaves_the_bridge_with_no_map(make_config, monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    nav_map_choice.write(CHOICE)
    sync = FakeSync()
    events = []
    sender, _ = _sender(make_config, events, sync=sync)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert sync.nav_restarts == [(THERE, None)]
    config = BridgeConfig.from_env()
    assert (config.site_id, config.nav_map_id, config.nav_zones_file) == (THERE, "", "")


async def test_a_failed_move_restarts_nothing(make_config, monkeypatch):
    def _full(site_id, path=None):
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(site_choice, "write", _full)
    nav_map_choice.write(CHOICE)
    sync = FakeSync()
    events = []
    sender, _ = _sender(make_config, events, sync=sync)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed"
    assert sync.nav_restarts == []
    assert nav_map_choice.read() == CHOICE


async def test_a_nav_restart_that_fails_never_fails_the_move(make_config):
    class _Broken(FakeSync):
        def restart_nav_for_move(self):
            raise RuntimeError("systemctl exploded")

    nav_map_choice.write(CHOICE)
    events = []
    sender, _ = _sender(make_config, events, sync=_Broken())
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert site_choice.read() == THERE and nav_map_choice.read() is None
    assert events[-1] == ("restart", THERE)


async def test_with_nav_off_the_move_still_happens(make_config):
    """No MapSync (NAV_ENABLED off): nothing to restart, the move goes on."""
    events = []
    sender, _ = _sender(make_config, events, sync=None)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_completed", result.failure_reason


def _nav_system(**kw):
    from tests.test_use_nav_map import FakeSystem

    return FakeSystem(**kw)


def _real_sync(system):
    from map_sync import MapSync

    return MapSync(map_id="", zones_file="", nav_env_file="", fetch=lambda p: b"", link=None, zone_gate=None,
                   on_hash=lambda *a: None, system=system)


def test_map_sync_restarts_the_nav_unit_for_a_move_the_no_sudo_way():
    import signal

    system = _nav_system(pid=4242)
    assert _real_sync(system).restart_nav_for_move() == 4242
    assert system.signals == [(4242, signal.SIGINT)]


@pytest.mark.parametrize("kw", [
    {"installed": "roverhub-nav.service is not installed on this device"},
    {"signal_error": PermissionError(1, "Operation not permitted")},
    {"pid": 1},
])
def test_a_nav_unit_that_cannot_be_restarted_is_skipped_never_raised(kw):
    system = _nav_system(**kw)
    assert _real_sync(system).restart_nav_for_move() is None
    assert system.signals == []


def test_a_nav_unit_with_no_main_process_is_left_to_start_on_the_new_files():
    system = _nav_system(pid=0)
    assert _real_sync(system).restart_nav_for_move() == 0
    assert system.signals == []


# ---- nothing else starts while the robot moves (final review M1) ----------------------


async def _moving(make_config, monkeypatch, outcome="ok"):
    """A SET_SITE held inside its file move until `release` is set; returns
    (sender, safety, task, release, events)."""
    import threading

    release = threading.Event()
    real = command_sender._move_site_files

    def _held(site_id, *args, **kwargs):
        release.wait(5)
        if outcome == "fail":
            raise OSError(28, "No space left on device")
        return real(site_id, *args, **kwargs)

    monkeypatch.setattr(command_sender, "_move_site_files", _held)
    events = []
    sender, safety = _sender(make_config, events)
    task = asyncio.ensure_future(sender.handle_command(_cmd({"site_id": THERE})))
    for _ in range(200):
        await asyncio.sleep(0.005)
        if sender._site_moving:
            break
    assert sender._site_moving
    return sender, safety, task, release, events


def _other(kind, by="engineer-1"):
    return Command(command_id=f"c-{kind}-during-move", robot_id="robot-dev-01", type=kind, label=kind,
                   params={}, initiated_by=by)


async def test_while_the_files_move_new_work_is_refused(make_config, monkeypatch):
    sender, _, task, release, _ = await _moving(make_config, monkeypatch)
    try:
        from typing import get_args

        from shared.schemas.commands import CommandType

        known = set(get_args(CommandType))
        # SET_FLOOR (0.0.45) is not a command type on an older shared/.
        for kind in sorted(command_sender.SITE_MOVE_LOCKED_COMMAND_TYPES & known):
            result = await sender.handle_command(_other(kind))
            assert result.current_stage == "execution_failed", kind
            assert result.failure_reason.startswith("REJECTED_SITE_MOVING"), (kind, result.failure_reason)
    finally:
        release.set()
    result = await task
    assert result.current_stage == "execution_completed", result.failure_reason
    # It moved: the bridge is going, so the lock stays until it has.
    assert sender._site_moving


def test_the_site_move_lock_never_holds_a_stop():
    locked = command_sender.SITE_MOVE_LOCKED_COMMAND_TYPES
    assert locked == {"SET_SITE", "USE_NAV_MAP", "SYNC_MAP", "START_SURVEY", "REPROCESS_SURVEY",
                      "DELETE_SURVEY_RECORDING", "SET_SURVEY_KEEP", "START_MISSION", "TAKE_CONTROL",
                      # Deleting only the camera video (0.0.62).
                      "DELETE_SURVEY_CAMERAS",
                      "FIND_MOVING", "NAV_GOTO", "RESET_POSITION", "SET_LIDAR_MOUNT",
                      # Return home walks like NAV_GOTO (0.0.33).
                      "RETURN",
                      # The survey queue (0.0.60).
                      "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE",
                      # Changing floor reloads the map servers (0.0.45).
                      "SET_FLOOR",
                      # A connection mode switch restarts the bridge (0.0.49).
                      "SET_CONNECTION_MODE"}
    for stop in ("ESTOP", "RESET_ESTOP", "STOP_MISSION", "RELEASE_CONTROL", "NAV_CANCEL", "STOP_SURVEY",
                 "SET_STATE", "DRIVE"):
        assert stop not in locked


async def test_an_estop_during_the_move_is_never_refused_for_it(make_config, monkeypatch):
    sender, safety, task, release, _ = await _moving(make_config, monkeypatch)
    try:
        result = await sender.handle_command(_other("ESTOP"))
        assert not (result.failure_reason or "").startswith("REJECTED_SITE_MOVING"), result.failure_reason
        assert safety.estop_active
    finally:
        release.set()
    await task


async def test_a_failed_move_lifts_the_lock(make_config, monkeypatch):
    sender, _, task, release, _ = await _moving(make_config, monkeypatch, outcome="fail")
    release.set()
    result = await task
    assert result.current_stage == "execution_failed"
    assert not sender._site_moving
    again = await sender.handle_command(_other("TAKE_CONTROL"))
    assert not (again.failure_reason or "").startswith("REJECTED_SITE_MOVING"), again.failure_reason


async def test_a_move_that_fails_after_its_wait_lifts_the_lock_too(make_config, monkeypatch):
    def _slow_and_full(site_id, path=None):
        import time
        time.sleep(0.3)
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(site_choice, "write", _slow_and_full)
    events = []
    sender, _ = _sender(make_config, events, cmd_timeout_s=0.05)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed"
    assert not sender._site_moving


def test_the_restart_seam_is_given_only_under_systemd():
    restart = SiteRestart(lambda: None)
    assert site_restart_seam(restart, {}) is None
    assert site_restart_seam(restart, {"PATH": "/usr/bin"}) is None
    assert site_restart_seam(restart, {"INVOCATION_ID": "0f3c"}) == restart.request
    assert site_restart_seam(restart, {"NOTIFY_SOCKET": "/run/systemd/notify"}) == restart.request


async def test_a_move_that_outlives_the_wait_still_acks_restarting(make_config, monkeypatch):
    """The move is shielded from the command's timeout, and the timeout waits
    for it: the ack never says timed_out over a site choice already written."""
    real = command_sender._move_site_files

    def _slow(site_id, *args):
        import time
        time.sleep(0.3)
        real(site_id, *args)

    monkeypatch.setattr(command_sender, "_move_site_files", _slow)
    nav_map_choice.write(CHOICE)
    events = []
    sender, _ = _sender(make_config, events, cmd_timeout_s=0.05)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"site_id": THERE, "restarting": True}
    assert site_choice.read() == THERE and nav_map_choice.read() is None
    assert events[-2:] == [("ack", "execution_completed"), ("restart", THERE)]
    assert [e for e in events if e[0] == "restart"] == [("restart", THERE)]
    assert ("ack", "timed_out") not in events


async def test_a_move_that_fails_after_the_wait_acks_failed_without_a_restart(make_config, monkeypatch):
    """The wait ran out, then the site write failed: the ack says failed (not
    timed_out), nothing restarts, no site.json, and the map choice is back."""
    def _slow_and_full(site_id, path=None):
        import time
        time.sleep(0.3)
        raise OSError(28, "No space left on device")

    monkeypatch.setattr(site_choice, "write", _slow_and_full)
    nav_map_choice.write(CHOICE)
    events = []
    sender, _ = _sender(make_config, events, cmd_timeout_s=0.05)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed", result.failure_reason
    assert result.failure_reason.startswith("moving the robot failed:"), result.failure_reason
    assert not any(e[0] == "restart" for e in events)
    assert not os.path.exists(_site_file())
    assert nav_map_choice.read() == CHOICE
    assert ("ack", "timed_out") not in events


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


@pytest.mark.parametrize("raw", [b"{broken", b"\xff\xfe\x00garbage\x80", b'{"site_id": "\xc3\x28"}', b"",
                                 b'{"site_id": "a/b"}', b"[]"])
def test_a_broken_site_choice_falls_back_to_env(monkeypatch, raw):
    """Never an exception out of config: one would crash-loop the bridge
    under Restart=always."""
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    with open(_site_file(), "wb") as handle:
        handle.write(raw)
    with pytest.raises(site_choice.SiteChoiceError):
        site_choice.read()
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


async def test_a_move_that_fails_any_other_way_lifts_the_lock_too(make_config, monkeypatch):
    def _odd(site_id, *args):
        raise RuntimeError("something unexpected")

    monkeypatch.setattr(command_sender, "_move_site_files", _odd)
    events = []
    sender, _ = _sender(make_config, events)
    result = await sender.handle_command(_cmd({"site_id": THERE}))
    assert result.current_stage == "execution_failed"
    assert not sender._site_moving and not any(e[0] == "restart" for e in events)


async def test_use_nav_map_on_an_old_shared_says_how_to_update(make_config, monkeypatch):
    """Final review M6: the old-schema refusal says what to do."""
    from shared.schemas import commands as schema

    class _Sync(FakeSync):
        def begin_use(self, *a):
            raise AssertionError("never reached")

    monkeypatch.delattr(schema, "UseNavMapParams")
    events = []
    sender, _ = _sender(make_config, events, sync=_Sync())
    result = await sender.handle_command(Command(
        command_id="c-use-old", robot_id="robot-dev-01", type="USE_NAV_MAP", label="USE_NAV_MAP",
        params={"map_id": "map-lobby", "floor_index": 0, "map_hash": "ab" * 32}, initiated_by="engineer-1"))
    assert result.failure_reason.startswith("REJECTED_MAP_SYNC_UNAVAILABLE:"), result.failure_reason
    assert "update_edge.sh" in result.failure_reason


# ---- fix round 2 (re-review of d518da6) ------------------------------------------------


class _HeldAdapter(_StubAdapter):
    """get_sdk_state waits on `gate` (an asyncio.Event) for every command:
    each one is held past the entry gate, before the safety check."""

    def __init__(self):
        super().__init__()
        self.gate = asyncio.Event()
        self.waiting = 0

    async def get_sdk_state(self):
        self.waiting += 1
        await self.gate.wait()
        return await super().get_sdk_state()


def _held_sender(make_config, events, sync=None):
    adapter = _HeldAdapter()
    safety = SafetyManager(make_config())
    sender = CommandSender(
        adapter, safety, lambda c: events.append(("ack", c.current_stage)),
        battery_percent_provider=lambda: 80.0, map_sync=sync, site_id=HERE,
        restart_bridge=lambda site: events.append(("restart", site)))
    return sender, safety, adapter


async def _until(predicate, turns=400):
    for _ in range(turns):
        if predicate():
            return
        await asyncio.sleep(0.005)
    raise AssertionError("condition never held")


async def test_two_set_sites_past_the_entry_gate_move_once(make_config, monkeypatch):
    """Round 2 item 1: both pass the entry gate while held in an await; only
    one moves, the other is refused REJECTED_SITE_MOVING."""
    moves = []
    real = command_sender._move_site_files

    def _counted(site_id, *args):
        moves.append(site_id)
        return real(site_id, *args)

    monkeypatch.setattr(command_sender, "_move_site_files", _counted)
    events = []
    sender, _, adapter = _held_sender(make_config, events)
    first = asyncio.ensure_future(sender.handle_command(_cmd({"site_id": THERE})))
    second = asyncio.ensure_future(sender.handle_command(
        Command(command_id="c-site-second", robot_id="robot-dev-01", type="SET_SITE", label="SET_SITE",
                params={"site_id": "site-c"}, initiated_by="engineer-1")))
    await _until(lambda: adapter.waiting == 2)
    adapter.gate.set()
    results = await asyncio.gather(first, second)
    stages = sorted(r.current_stage for r in results)
    assert stages == ["execution_completed", "execution_failed"], [r.failure_reason for r in results]
    refused = next(r for r in results if r.current_stage == "execution_failed")
    assert refused.failure_reason.startswith("REJECTED_SITE_MOVING"), refused.failure_reason
    assert len(moves) == 1
    assert [e for e in events if e[0] == "restart"] == [("restart", moves[0])]


async def test_set_site_itself_refuses_while_a_move_is_in_flight(make_config):
    """Round 2 item 1, the check inside _set_site on its own."""
    events = []
    sender, _ = _sender(make_config, events)
    sender._site_moving = True
    with pytest.raises(Exception) as caught:
        await sender._set_site({"site_id": THERE})
    assert str(caught.value).startswith("REJECTED_SITE_MOVING")
    assert not os.path.exists(_site_file())


async def test_the_dispatch_gate_refuses_what_the_entry_gate_let_through(make_config):
    """Round 2 item 2: the flag rises while a TAKE_CONTROL is held between the
    entry gate and the safety check; it is refused at dispatch and the robot
    is never stood up."""
    events = []
    sender, safety, adapter = _held_sender(make_config, events)
    take = asyncio.ensure_future(sender.handle_command(_other("TAKE_CONTROL", by="operator-1")))
    await _until(lambda: adapter.waiting == 1)
    sender._site_moving = True
    adapter.gate.set()
    result = await take
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("REJECTED_SITE_MOVING"), result.failure_reason
    assert adapter.set_state_calls == [] and safety.control_owner is None


async def test_execute_refuses_a_locked_command_when_the_move_starts_after_dispatch(make_config):
    """Round 2 item 2, the last gap: wait_for runs _execute as a task, so a
    SET_SITE can set the flag between dispatch and the handler."""
    events = []
    sender, safety = _sender(make_config, events)
    sender._site_moving = True
    with pytest.raises(Exception) as caught:
        await sender._execute(_other("TAKE_CONTROL", by="operator-1"), "stand_down", None, None)
    assert str(caught.value).startswith("REJECTED_SITE_MOVING")
    assert safety.control_owner is None and sender._takeovers == 0


async def test_an_estop_past_the_entry_gate_is_never_refused_at_dispatch(make_config):
    events = []
    sender, safety, adapter = _held_sender(make_config, events)
    sender._site_moving = True
    adapter.gate.set()
    for kind in ("ESTOP", "RELEASE_CONTROL", "STOP_MISSION", "NAV_CANCEL"):
        result = await sender.handle_command(_other(kind))
        assert not (result.failure_reason or "").startswith("REJECTED_SITE_MOVING"), (kind, result.failure_reason)


def test_round_2_adds_the_walks_the_search_and_the_mount_to_the_lock():
    locked = command_sender.SITE_MOVE_LOCKED_COMMAND_TYPES
    assert {"FIND_MOVING", "NAV_GOTO", "RESET_POSITION", "SET_LIDAR_MOUNT"} <= locked


# -- a nav unit that could not be restarted holds the map (round 2 item 3) --


def test_a_failed_nav_signal_holds_the_map_until_use_this_map(monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    monkeypatch.setenv("NAV_MAP_ID", "map-from-env")
    monkeypatch.setenv("NAV_ZONES_FILE", "/env/zones.json")
    system = _nav_system(signal_error=PermissionError(1, "Operation not permitted"))
    assert _real_sync(system).restart_nav_for_move() is None
    reason = nav_map_choice.held()
    assert reason and "Use this map" in reason
    # Even at the .env site the restarted bridge has no map: it refuses every
    # goal and Set position rather than walk on the .env map under the old one.
    config = BridgeConfig.from_env()
    assert (config.site_id, config.nav_map_id, config.nav_zones_file) == (HERE, "", "")


@pytest.mark.parametrize("kw", [
    {"pid": 4242},                                                         # restarted
    {"pid": 0},                                                            # not running
    {"installed": "roverhub-nav.service is not installed on this device"},  # not installed
])
def test_a_nav_unit_restarted_or_not_running_holds_nothing_and_clears_an_old_hold(kw):
    nav_map_choice.hold("an earlier move could not restart the nav stack")
    assert nav_map_choice.held()
    _real_sync(_nav_system(**kw)).restart_nav_for_move()
    assert nav_map_choice.held() is None


def test_the_hold_is_fsynced_and_an_unreadable_one_still_holds(monkeypatch):
    import site_choice

    synced = []
    monkeypatch.setattr(site_choice, "fsync_directory", synced.append)
    nav_map_choice.hold("why")
    assert synced == [os.path.dirname(nav_map_choice.hold_path())]
    nav_map_choice.release_hold()
    assert synced == [os.path.dirname(nav_map_choice.hold_path())] * 2
    assert nav_map_choice.held() is None
    os.makedirs(nav_map_choice.hold_path())               # a directory there: still a hold
    assert nav_map_choice.held()


# ---- fix round 3 (re-review of 600101e) ------------------------------------------------


async def test_a_sync_map_after_a_move_started_is_refused(make_config, monkeypatch):
    """Round 3 item 1: a move that started after _execute's gate stops the
    sync before begin(). (M4's floor check, whose await opened that window,
    went with multi-floor maps, 0.0.45: map_sync now takes any held floor.)"""
    from tests.test_map_sync import MAP, FakeSync as SyncFake

    sync = SyncFake()
    safety = SafetyManager(make_config())
    sender = CommandSender(_StubAdapter(), safety, lambda c: None, battery_percent_provider=lambda: 80.0,
                           nav_map_id=MAP, map_sync=sync, site_id=HERE)
    sender._site_moving = True
    with pytest.raises(Exception) as caught:
        await sender._sync_map({"map_id": MAP, "floor_index": 0, "map_hash": "ab" * 32})
    assert str(caught.value).startswith("REJECTED_SITE_MOVING"), str(caught.value)
    assert sync.begun == []


class _OpenGate:
    def check(self, x, y):
        return None


class _RecordingNav:
    """NavGoalController as _nav_goto sees it: start() asks may_start, the
    supervisor's last synchronous gate, and records the answer."""

    active = rechecking = False

    def __init__(self):
        self.answers = []

    async def start(self, goal_id, goal, may_start, **kwargs):
        refusal = may_start()
        self.answers.append(refusal)
        if refusal is not None:
            raise RuntimeError(refusal)


class _MoveDuringRatioAdapter(_StubAdapter):
    """set_speed_ratio is the last await before nav.start: a move starts in it."""

    def __init__(self):
        super().__init__(sdk_state="balance_stand")
        self.sender = None

    async def set_speed_ratio(self, ratio):
        self.sender._site_moving = True


async def test_a_nav_goal_never_reaches_nav2_once_a_move_has_started(make_config):
    """Round 3 item 2: _nav_goto awaits the localisation check and the speed
    ratio before nav.start; may_start refuses once a move is under way."""
    adapter = _MoveDuringRatioAdapter()
    nav = _RecordingNav()
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: 80.0, nav=nav, nav_map_id="map-lobby",
                           nav_zone_gate=_OpenGate(), nav_locate_check=False, nav_speed_ratio=50, site_id=HERE)
    adapter.sender = sender
    with pytest.raises(RuntimeError):
        await sender._nav_goto({"x_m": 1.0, "y_m": 2.0, "map_id": "map-lobby", "floor_id": "f1"}, "goal-1",
                               dispatch_epoch=adapter.motion_epoch, initiated_by="operator-1")
    assert len(nav.answers) == 1 and nav.answers[0].startswith("REJECTED_SITE_MOVING"), nav.answers


async def test_a_nav_goal_with_no_move_still_starts(make_config):
    adapter = _StubAdapter(sdk_state="balance_stand")
    nav = _RecordingNav()
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda c: None,
                           battery_percent_provider=lambda: 80.0, nav=nav, nav_map_id="map-lobby",
                           nav_zone_gate=_OpenGate(), nav_locate_check=False, site_id=HERE)
    await sender._nav_goto({"x_m": 1.0, "y_m": 2.0, "map_id": "map-lobby", "floor_id": "f1"}, "goal-1",
                           dispatch_epoch=adapter.motion_epoch, initiated_by="operator-1")
    assert nav.answers == [None]


# ---- the nav stack's env maps after a move (2026-12-16) ------------------------------
#
# The bridge already ran no map at another site (config.py); nav_service.sh
# did not know the robot had moved and fell back to nav.env's maps -- the old
# site's. The move now tells it, with a marker beside the map choice.

def test_a_move_away_from_the_env_site_turns_the_env_maps_off(monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    restarted = []
    command_sender._move_site_files(THERE, lambda: restarted.append(nav_map_choice.env_maps_off()))
    reason = nav_map_choice.env_maps_off()
    assert reason is not None and THERE in reason and HERE in reason
    # written before the nav stack restarts, so the restarted stack reads it
    assert restarted == [reason]


def test_a_move_back_to_the_env_site_turns_them_on_again(monkeypatch):
    monkeypatch.setenv("SITE_ID", HERE)
    command_sender._move_site_files(THERE)
    assert nav_map_choice.env_maps_off() is not None
    command_sender._move_site_files(HERE)
    assert nav_map_choice.env_maps_off() is None
    assert not os.path.lexists(nav_map_choice.env_maps_off_path())


def test_the_marker_sits_beside_the_choice_file():
    assert os.path.dirname(nav_map_choice.env_maps_off_path()) == os.path.dirname(nav_map_choice.choice_path())
    assert os.path.basename(nav_map_choice.env_maps_off_path()) == "nav_map.elsewhere"


def test_an_unreadable_marker_still_says_off():
    path = nav_map_choice.env_maps_off_path()
    os.makedirs(path)
    assert nav_map_choice.env_maps_off() is not None
