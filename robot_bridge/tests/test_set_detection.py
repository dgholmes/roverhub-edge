"""Switching AI detection from the console (SET_DETECTION, schema 0.0.31).

The bridge only records the operator's setting, in the file perception reads
(perception/detection_switch.py): detection.json, written atomically. It moves
nothing, so the gate accepts it from anyone, at any battery, in any posture,
during a mission or a survey -- refused only under the E-Stop latch, as every
setting is. conftest points DETECTION_SETTING_FILE at an empty temp directory
for every test, so nothing here touches the real one."""
import importlib.util
import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

import detection_setting
from command_sender import CommandSender
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MAP_SYNC_LOCKED_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SURVEY_LOCKED_COMMAND_TYPES,
    SafetyManager,
    mission_command_allowed,
    mission_step_allowed,
)
from shared.schemas.commands import MISSION_SHARED_COMMAND_TYPES, WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter

PERCEPTION_SWITCH = Path(__file__).resolve().parents[2] / "perception" / "detection_switch.py"


def _cmd(params, by="operator-1"):
    return Command(command_id=f"c-det-{id(params)}", robot_id="robot-dev-01", type="SET_DETECTION",
                   label="SET_DETECTION", params=params, initiated_by=by)


class FakeExecutor:
    def step_may_dispatch(self, initiated_by):
        return True


def _sender(make_config, adapter=None, battery=80.0, path=None, **config):
    acks = []
    safety = SafetyManager(make_config(**config))
    sender = CommandSender(adapter or _StubAdapter(), safety, lambda c: acks.append(c.current_stage),
                           battery_percent_provider=lambda: battery, detection_setting_file=path)
    return sender, safety, acks


def _written(path=None):
    with open(path or detection_setting.setting_path(), encoding="utf-8") as handle:
        return json.load(handle)


# ---- the contract ------------------------------------------------------------------------


def test_set_detection_is_a_wired_setting_shared_with_a_mission():
    assert "SET_DETECTION" in WIRED_COMMAND_TYPES
    assert "SET_DETECTION" in MISSION_SHARED_COMMAND_TYPES
    assert "SET_DETECTION" in SETTING_COMMAND_TYPES and "SET_DETECTION" in BATTERY_ALWAYS_COMMAND_TYPES
    # It moves nothing and takes nothing from a survey or a map being sent.
    assert "SET_DETECTION" not in SURVEY_LOCKED_COMMAND_TYPES
    assert "SET_DETECTION" not in MAP_SYNC_LOCKED_COMMAND_TYPES
    # A program may carry it (detection off for one stretch of a patrol).
    assert "SET_DETECTION" not in MISSION_FORBIDDEN_STEP_TYPES
    assert mission_step_allowed("SET_DETECTION") and mission_command_allowed("SET_DETECTION")


def test_the_default_path_sits_beside_perceptions(monkeypatch):
    monkeypatch.delenv(detection_setting.ENV_VAR, raising=False)
    assert detection_setting.setting_path("").replace("\\", "/").endswith("/.local/state/roverhub/detection.json")
    assert detection_setting.setting_path("/x/d.json") == "/x/d.json"
    monkeypatch.setenv(detection_setting.ENV_VAR, " /y/d.json ")
    assert detection_setting.setting_path("") == "/y/d.json"


def test_the_config_names_the_file(make_config, monkeypatch):
    assert make_config().detection_setting_file == ""
    monkeypatch.setenv("DETECTION_SETTING_FILE", " /tmp/detection.json ")
    assert type(make_config()).from_env().detection_setting_file == "/tmp/detection.json"


# ---- the command -------------------------------------------------------------------------


@pytest.mark.parametrize("params, written, result", [
    ({"enabled": False}, {"enabled": False}, {"enabled": False, "detectors": None}),
    ({"enabled": True}, {"enabled": True}, {"enabled": True, "detectors": None}),
    ({"enabled": True, "detectors": ["base.fall"]}, {"enabled": True, "detectors": ["base.fall"]},
     {"enabled": True, "detectors": ["base.fall"]}),
    ({"enabled": True, "detectors": None}, {"enabled": True}, {"enabled": True, "detectors": None}),
])
async def test_it_writes_the_whole_setting_and_says_what_it_wrote(make_config, params, written, result):
    sender, _, acks = _sender(make_config)
    done = await sender.handle_command(_cmd(params))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result == result
    assert _written() == written
    assert acks[-1] == "execution_completed"


async def test_a_new_setting_replaces_the_old_one_whole(make_config):
    sender, _, _ = _sender(make_config)
    await sender.handle_command(_cmd({"enabled": True, "detectors": ["base.person"]}))
    done = await sender.handle_command(_cmd({"enabled": False}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert _written() == {"enabled": False}       # the old list does not linger
    leftovers = [n for n in os.listdir(os.path.dirname(detection_setting.setting_path())) if n.endswith(".tmp")]
    assert leftovers == []


async def test_the_configured_path_is_the_one_written(make_config, tmp_path):
    where = tmp_path / "elsewhere" / "detection.json"
    sender, _, _ = _sender(make_config, path=str(where))
    done = await sender.handle_command(_cmd({"enabled": False}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert _written(where) == {"enabled": False}


@pytest.mark.parametrize("params", [
    {},
    {"enabled": "no"},
    {"enabled": 1},
    {"enabled": True, "detectors": []},
    {"enabled": True, "detectors": ["base.made_up"]},
    {"enabled": True, "detectors": ["base.fall", "base.fall"]},
    {"enabled": True, "detectors": "base.fall"},
])
async def test_bad_params_are_refused_and_nothing_is_written(make_config, params):
    sender, _, _ = _sender(make_config)
    done = await sender.handle_command(_cmd(params))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_INVALID_PARAMS:"), done.failure_reason
    assert not os.path.exists(detection_setting.setting_path())


async def test_an_old_shared_refuses_and_says_how_to_update(make_config, monkeypatch):
    from shared.schemas import detection as schema

    monkeypatch.delattr(schema, "SetDetectionParams")
    sender, _, _ = _sender(make_config)
    done = await sender.handle_command(_cmd({"enabled": False}))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason.startswith("REJECTED_DETECTION_UNAVAILABLE:"), done.failure_reason
    assert "older than 0.0.31" in done.failure_reason and "update_edge.sh" in done.failure_reason
    assert not os.path.exists(detection_setting.setting_path())


async def test_a_write_that_fails_fails_the_command_with_why(make_config, monkeypatch):
    def refuse(*_a, **_k):
        raise PermissionError(13, "Permission denied")

    monkeypatch.setattr(detection_setting.os, "replace", refuse)
    sender, _, _ = _sender(make_config)
    done = await sender.handle_command(_cmd({"enabled": False}))
    assert done.current_stage == "execution_failed"
    assert "Permission denied" in done.failure_reason
    assert not os.path.exists(detection_setting.setting_path())
    leftovers = [n for n in os.listdir(os.path.dirname(detection_setting.setting_path())) if n.endswith(".tmp")]
    assert leftovers == []


# ---- accepted whatever the robot is doing -----------------------------------------------


def _owner(name):
    return lambda sender, safety: safety.acquire_control(name)


def _survey(sender, safety):
    safety.survey_source = lambda: True


def _fallen(sender, safety):
    safety.posture_source = lambda: "fallen"


@pytest.mark.parametrize("case", [
    SimpleNamespace(name="nobody in control"),
    SimpleNamespace(name="an operator in control", setup=_owner("operator-1")),
    SimpleNamespace(name="another operator in control", setup=_owner("operator-2")),
    SimpleNamespace(name="a mission running", setup=_owner("mission:run-1")),
    SimpleNamespace(name="a survey holding the lidar", setup=_survey),
    SimpleNamespace(name="in passive", adapter=lambda: _StubAdapter(sdk_state="passive")),
    SimpleNamespace(name="fallen", setup=_fallen),
    SimpleNamespace(name="robot unreachable", adapter=lambda: _StubAdapter(raise_on_get_state=True)),
    SimpleNamespace(name="battery critical", battery=2.0),
    SimpleNamespace(name="battery unknown", battery=None),
], ids=lambda case: case.name)
async def test_accepted_whatever_the_robot_is_doing(make_config, case):
    adapter = getattr(case, "adapter", _StubAdapter)()
    sender, safety, _ = _sender(make_config, adapter=adapter, battery=getattr(case, "battery", 80.0))
    if getattr(case, "setup", None):
        case.setup(sender, safety)
    done = await sender.handle_command(_cmd({"enabled": False}))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert _written() == {"enabled": False}
    assert adapter.set_state_calls == []                  # nothing was asked of the robot


async def test_a_mission_step_may_switch_it(make_config):
    sender, safety, _ = _sender(make_config)
    safety.acquire_control("mission:run-1")
    sender.attach_mission_executor(FakeExecutor())
    done = await sender.handle_command(_cmd({"enabled": True, "detectors": ["base.person"]}, by="mission:run-1"))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert _written() == {"enabled": True, "detectors": ["base.person"]}


async def test_refused_under_the_estop_latch_like_every_setting(make_config):
    sender, safety, _ = _sender(make_config)
    safety.trigger_estop()
    done = await sender.handle_command(_cmd({"enabled": False}))
    assert done.current_stage == "execution_failed"
    assert done.failure_reason == "REJECTED_ESTOP"
    assert not os.path.exists(detection_setting.setting_path())


# ---- what perception reads ---------------------------------------------------------------


def _perception_switch():
    """perception/detection_switch.py, loaded by its path: perception may not
    import the bridge, but a bridge test may read perception's file."""
    name = "perception_detection_switch_under_test"
    spec = importlib.util.spec_from_file_location(name, PERCEPTION_SWITCH)
    module = importlib.util.module_from_spec(spec)
    # A dataclass looks its module up while the class is made.
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    finally:
        sys.modules.pop(name, None)
    return module


@pytest.mark.parametrize("params, on, enabled, detectors", [
    ({"enabled": False}, False, False, {"base.person", "base.pose", "base.fall"}),
    ({"enabled": True, "detectors": ["base.pose"]}, True, True, {"base.person", "base.pose"}),
    ({"enabled": True, "detectors": ["base.person"]}, True, True, {"base.person"}),
    ({"enabled": True}, True, True, {"base.person", "base.pose", "base.fall"}),
])
async def test_perception_reads_what_the_bridge_writes(make_config, tmp_path, params, on, enabled, detectors):
    switch_module = _perception_switch()
    where = tmp_path / "state" / "detection.json"
    sender, _, _ = _sender(make_config, path=str(where))
    done = await sender.handle_command(_cmd(params))
    assert done.current_stage == "execution_completed", done.failure_reason
    switch = switch_module.read({"DETECTION_SETTING_FILE": str(where),
                                 "DETECTION_PAUSE_FILE": str(tmp_path / "no-hold")})
    assert switch.on is on
    assert switch.enabled is enabled
    assert switch.detectors == frozenset(detectors)
    assert switch.reason == (None if on else switch_module.OFF_BY_OPERATOR)


def test_both_sides_default_to_the_same_file(monkeypatch):
    monkeypatch.delenv(detection_setting.ENV_VAR, raising=False)
    switch_module = _perception_switch()
    assert detection_setting.setting_path("") == switch_module.setting_path({})
    assert detection_setting.ENV_VAR == switch_module.SETTING_ENV
