"""The five 0.0.23 commands through the bridge: the safety gate, the sender,
config, the three topics, and main's builders. The survey controller and the
lidar calibration are fakes here (their own tests: test_survey_controller.py,
test_lidar_calibration.py)."""
import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import main
from command_sender import CommandSender
from config import BridgeConfig
from connection_manager import ConnectionManager
from safety_manager import (
    MISSION_FORBIDDEN_STEP_TYPES,
    SURVEY_LOCKED_COMMAND_TYPES,
    SafetyManager,
    battery_tier,
)
from shared.schemas import sensors, survey as survey_schema
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from shared.schemas.robot_capabilities import capabilities_for
from survey_controller import SurveyRejected
from tests.test_command_sender import _StubAdapter

SURVEY_COMMANDS = ("START_SURVEY", "STOP_SURVEY", "FIND_MOVING", "SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE")


class FakeSurvey:
    def __init__(self, held=False, reject=None):
        self.lidar_held = held
        self.reject = reject
        self.calls = []

    async def start(self, params, by):
        if self.reject:
            raise SurveyRejected(*self.reject)
        self.calls.append(("start", params, by))
        self.lidar_held = True

    async def stop(self, params, by):
        self.calls.append(("stop", params, by))

    async def find_moving(self, params, by):
        self.calls.append(("find_moving", params, by))
        if params.map_id == "fails":
            return {"survey_id": params.survey_id, "error": "the server refused the moved layer"}
        return {"survey_id": params.survey_id, "map_id": params.map_id, "moved_spots": 3}


class FakeCalibration:
    def __init__(self):
        self.calls = []

    def _status(self, mode="suggest"):
        return sensors.LidarMountStatus(
            robot_id="r", site_id="s", mode=mode,
            in_use=sensors.LidarMount(x_m=0.234, y_m=0.015, z_m=0.3), updated_at="t")

    async def set_mount(self, params, by):
        self.calls.append(("mount", params, by))
        return self._status()

    async def set_mode(self, params, by):
        self.calls.append(("mode", params, by))
        return self._status(params.mode)


class FakeNav:
    def __init__(self, active=False):
        self.active = active
        self.rechecking = False

    async def cancel(self):
        pass


def _cmd(t, params=None, by="operator-1"):
    return Command(command_id=f"c-{t}", robot_id="robot-dev-01", type=t, label=t, params=params,
                   initiated_by=by)


def _sender(make_config, survey=None, calibration=None, nav=None, adapter=None, **cfg):
    acks = []
    safety = SafetyManager(make_config(**cfg))
    if survey is not None:
        safety.survey_source = lambda: survey.lidar_held
    sender = CommandSender(adapter or _StubAdapter(), safety, acks.append, battery_percent_provider=lambda: 80.0,
                           survey=survey, calibration=calibration, nav=nav,
                           survey_unavailable_reason=None if survey else "shared/ is older than 0.0.23")
    return sender, safety, acks


START = {"survey_id": "sv-1", "name": "Office"}


# ---- the gate ----------------------------------------------------------------------------

def test_all_five_are_wired_and_none_may_be_a_mission_step():
    assert set(SURVEY_COMMANDS) <= WIRED_COMMAND_TYPES
    assert set(SURVEY_COMMANDS) <= MISSION_FORBIDDEN_STEP_TYPES


@pytest.mark.parametrize("t", SURVEY_COMMANDS)
def test_a_mission_may_not_send_them(make_config, t):
    r = SafetyManager(make_config()).check(t, True, 80.0, initiated_by="mission:run-1")
    assert r.rejection_code == "REJECTED_NOT_ALLOWED_IN_MISSION"


@pytest.mark.parametrize("t", sorted(SURVEY_LOCKED_COMMAND_TYPES))
def test_while_a_survey_has_the_lidar_nothing_walks_or_is_placed(make_config, t):
    safety = SafetyManager(make_config())
    safety.survey_source = lambda: True
    assert safety.check(t, True, 80.0, initiated_by="operator-1").rejection_code == "REJECTED_SURVEY_ACTIVE"
    safety.survey_source = lambda: False
    assert safety.check(t, True, 80.0, initiated_by="operator-1").rejection_code != "REJECTED_SURVEY_ACTIVE"


def test_driving_and_the_manual_controls_still_work_during_a_survey(make_config):
    safety = SafetyManager(make_config())
    safety.survey_source = lambda: True
    for t, kw in (("TAKE_CONTROL", {}), ("DRIVE", {"params": {"vx": 0.2}}), ("SET_STATE", {"state": "balance_stand"}),
                  ("RELEASE_CONTROL", {}), ("ESTOP", {}), ("NAV_CANCEL", {})):
        assert safety.check(t, True, 80.0, initiated_by="operator-1", **kw).approved, t


def test_a_broken_survey_source_fails_closed(make_config):
    safety = SafetyManager(make_config())

    def boom():
        raise RuntimeError("x")
    safety.survey_source = boom
    assert safety.check("NAV_GOTO", True, 80.0).rejection_code == "REJECTED_SURVEY_ACTIVE"


def test_stop_survey_is_approved_from_anyone_under_the_latch_at_any_battery(make_config):
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    safety.trigger_estop()
    for battery in (None, 1.0):
        assert safety.check("STOP_SURVEY", False, battery, initiated_by="someone-else").approved


def test_start_survey_follows_the_owner_latch_and_battery_rules_but_not_the_robot_link(make_config):
    safety = SafetyManager(make_config())
    assert safety.check("START_SURVEY", False, 80.0, initiated_by="operator-1").approved
    assert safety.check("START_SURVEY", True, 10.0).rejection_code == "REJECTED_LOW_BATTERY"
    assert safety.check("START_SURVEY", True, None).rejection_code == "REJECTED_BATTERY_UNKNOWN"
    safety.acquire_control("operator-1")
    assert safety.check("START_SURVEY", True, 80.0, initiated_by="operator-1").approved
    assert safety.check("START_SURVEY", True, 80.0, initiated_by="operator-2").rejection_code == \
        "REJECTED_NOT_CONTROL_OWNER"
    safety.acquire_control("nav:goal-1")
    assert not safety.check("START_SURVEY", True, 80.0, initiated_by="operator-1").approved
    safety.release_control()
    safety.trigger_estop()
    assert safety.check("START_SURVEY", True, 80.0).rejection_code == "REJECTED_ESTOP"


@pytest.mark.parametrize("t", ["FIND_MOVING", "SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE"])
def test_settings_need_no_owner_link_or_battery_but_respect_the_latch(make_config, t):
    safety = SafetyManager(make_config())
    safety.acquire_control("operator-1")
    assert safety.check(t, False, None, initiated_by="operator-2").approved
    safety.trigger_estop()
    assert safety.check(t, True, 80.0).rejection_code == "REJECTED_ESTOP"


def test_a_new_mount_waits_for_the_robot_to_stand_still(make_config):
    safety = SafetyManager(make_config())
    # idle, nobody holding control: allowed
    assert safety.check("SET_LIDAR_MOUNT", True, 80.0).approved
    # an operator holding control but standing still: allowed
    safety.acquire_control("operator-1")
    assert safety.check("SET_LIDAR_MOUNT", True, 80.0, initiated_by="operator-1").approved
    blocked = []
    for setup in (lambda: safety.acquire_control("nav:goal-1"),
                  lambda: safety.acquire_control("mission:run-1"),
                  lambda: setattr(safety, "survey_source", lambda: True),
                  lambda: setattr(safety, "moving_source", lambda: "a drive is in progress")):
        safety.release_control()
        safety.survey_source = lambda: False
        safety.moving_source = lambda: None
        setup()
        blocked.append(safety.check("SET_LIDAR_MOUNT", True, 80.0).rejection_code)
        # the mode is the calibration's own business: always allowed
        assert safety.check("SET_CALIBRATION_MODE", True, 80.0).approved
    assert blocked == ["REJECTED_ROBOT_MOVING"] * 4

    def broken():
        raise RuntimeError("x")
    safety.release_control()
    safety.survey_source = lambda: False
    safety.moving_source = broken
    assert safety.check("SET_LIDAR_MOUNT", True, 80.0).rejection_code == "REJECTED_ROBOT_MOVING"


async def test_set_lidar_mount_while_driving_is_refused_in_the_ack(make_config):
    cal = FakeCalibration()
    sender, safety, _ = _sender(make_config, calibration=cal)
    safety.moving_source = lambda: "a drive is in progress"
    mount = {"x_m": 0.2, "y_m": 0.0, "z_m": 0.31}
    result = await sender.handle_command(_cmd("SET_LIDAR_MOUNT", {"mount": mount}))
    assert result.failure_reason == "REJECTED_ROBOT_MOVING" and cal.calls == []


def test_the_robot_is_moving_while_a_drive_runs_or_its_body_moves():
    drive = SimpleNamespace(channel=None)
    v = {"now": None}
    moving = main.make_robot_moving(drive, lambda: v["now"])
    assert moving() is None
    drive.channel = "joy"
    assert moving() == "a drive is in progress"
    drive.channel = None
    v["now"] = SimpleNamespace(vx=0.0, vy=0.0, wz=0.2, age_s=0.1)
    assert moving() == "the robot is moving"
    v["now"] = SimpleNamespace(vx=0.3, vy=0.0, wz=0.0, age_s=5.0)     # stale: says nothing
    assert moving() is None
    v["now"] = SimpleNamespace(vx=0.01, vy=0.0, wz=0.01, age_s=0.1)   # still
    assert moving() is None
    assert main.make_robot_moving(SimpleNamespace(channel=None))() is None


def test_battery_tiers():
    caps = capabilities_for("quad")
    assert battery_tier("START_SURVEY", None, caps) == "new_work"
    for t in ("STOP_SURVEY", "FIND_MOVING", "SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE"):
        assert battery_tier(t, None, caps) == "always"


# ---- the sender ----------------------------------------------------------------------------

async def test_start_survey_reaches_the_controller_with_validated_params(make_config):
    survey = FakeSurvey()
    sender, _, acks = _sender(make_config, survey=survey)
    result = await sender.handle_command(_cmd("START_SURVEY", {**START, "cameras": "front"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    kind, params, by = survey.calls[0]
    assert kind == "start" and by == "operator-1"
    assert isinstance(params, survey_schema.StartSurveyParams) and params.cameras == "front"


async def test_cameras_default_to_off(make_config):
    survey = FakeSurvey()
    sender, _, _ = _sender(make_config, survey=survey)
    await sender.handle_command(_cmd("START_SURVEY", START))
    assert survey.calls[0][1].cameras == "off"


@pytest.mark.parametrize("params, where", [
    ({"name": "x"}, "survey_id"),
    ({**START, "cameras": "all"}, "cameras"),
    ({**START, "floor_index": True}, "floor_index"),
])
async def test_bad_start_params_are_refused(make_config, params, where):
    survey = FakeSurvey()
    sender, _, _ = _sender(make_config, survey=survey)
    result = await sender.handle_command(_cmd("START_SURVEY", params))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS") and where in result.failure_reason
    assert survey.calls == []


async def test_a_survey_does_not_start_over_a_run_or_a_walk(make_config):
    survey = FakeSurvey()
    sender, _, _ = _sender(make_config, survey=survey)
    sender.attach_mission_executor(SimpleNamespace(active_run=SimpleNamespace(status="paused")))
    result = await sender.handle_command(_cmd("START_SURVEY", START))
    assert result.failure_reason.startswith("REJECTED_RUN_ACTIVE")
    sender, _, _ = _sender(make_config, survey=survey, nav=FakeNav(active=True))
    result = await sender.handle_command(_cmd("START_SURVEY", START))
    assert result.failure_reason.startswith("REJECTED_NAV_GOAL_ACTIVE")
    assert survey.calls == []


async def test_the_controllers_refusal_is_the_ack_reason(make_config):
    survey = FakeSurvey(reject=("REJECTED_SURVEY_BUSY", "survey 'a' is recording"))
    sender, _, _ = _sender(make_config, survey=survey)
    result = await sender.handle_command(_cmd("START_SURVEY", START))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason == "REJECTED_SURVEY_BUSY: survey 'a' is recording"


async def test_without_a_controller_every_survey_command_says_why(make_config):
    sender, _, _ = _sender(make_config)
    for t, params in (("START_SURVEY", START), ("STOP_SURVEY", {"survey_id": "sv-1"}),
                      ("FIND_MOVING", {"survey_id": "sv-1", "map_id": "m"})):
        result = await sender.handle_command(_cmd(t, params))
        assert result.failure_reason.startswith("REJECTED_SURVEY_UNAVAILABLE"), t


async def test_stop_survey_works_under_the_latch_from_another_operator(make_config):
    survey = FakeSurvey(held=True)
    sender, safety, _ = _sender(make_config, survey=survey)
    safety.acquire_control("operator-1")
    safety.trigger_estop()
    result = await sender.handle_command(_cmd("STOP_SURVEY", {"survey_id": "sv-1", "save": False}, by="operator-2"))
    assert result.current_stage == "execution_completed"
    assert survey.calls[0][0] == "stop" and survey.calls[0][1].save is False


async def test_estop_during_a_survey_leaves_the_recording_alone(make_config):
    survey = FakeSurvey(held=True)
    adapter = _StubAdapter(sdk_state="walk")
    sender, safety, _ = _sender(make_config, survey=survey, adapter=adapter)
    result = await sender.handle_command(_cmd("ESTOP"))
    assert result.current_stage == "execution_completed"
    assert adapter.set_state_calls == ["emergency"]
    assert survey.calls == [] and survey.lidar_held


async def test_walking_and_placing_are_refused_while_driving_is_not(make_config):
    survey = FakeSurvey(held=True)
    sender, _, _ = _sender(make_config, survey=survey, nav=FakeNav())
    for t, params in (("NAV_GOTO", {"map_id": "m", "x_m": 1.0, "y_m": 1.0}),
                      ("RESET_POSITION", {"map_id": "m", "x_m": 0.0, "y_m": 0.0, "heading_deg": 0.0}),
                      ("START_MISSION", {"run_id": "r", "steps": []})):
        result = await sender.handle_command(_cmd(t, params))
        assert result.failure_reason == "REJECTED_SURVEY_ACTIVE", t
    result = await sender.handle_command(_cmd("SET_STATE", {"state": "balance_stand"}))
    assert result.current_stage == "execution_completed"


async def test_find_moving_reaches_the_controller(make_config):
    survey = FakeSurvey()
    sender, _, _ = _sender(make_config, survey=survey)
    result = await sender.handle_command(_cmd("FIND_MOVING", {"survey_id": "sv-1", "map_id": "m", "sensitivity": 0.2}))
    assert result.current_stage == "execution_completed"
    assert survey.calls[0][1].sensitivity == 0.2
    assert result.result == {"survey_id": "sv-1", "map_id": "m", "moved_spots": 3}
    # the ack waits for the search, so its budget is the search's, not the grace margin
    from command_sender import FIND_MOVING_BUDGET_S, expected_duration_s
    assert expected_duration_s(_cmd("FIND_MOVING", {})) == FIND_MOVING_BUDGET_S
    result = await sender.handle_command(_cmd("FIND_MOVING", {"survey_id": "sv-1", "map_id": "fails"}))
    assert result.current_stage == "execution_failed"
    assert result.result == {"survey_id": "sv-1", "error": "the server refused the moved layer"}
    assert "refused the moved layer" in result.failure_reason
    result = await sender.handle_command(_cmd("FIND_MOVING", {"survey_id": "sv-1", "map_id": "m", "sensitivity": 2}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")


async def test_calibration_commands_return_the_new_status(make_config):
    cal = FakeCalibration()
    sender, _, _ = _sender(make_config, calibration=cal)
    mount = {"x_m": 0.2, "y_m": 0.0, "z_m": 0.31, "pitch_deg": 5.0}
    result = await sender.handle_command(_cmd("SET_LIDAR_MOUNT", {"mount": mount, "source": "manual"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    sensors.LidarMountStatus.model_validate(result.result)
    kind, params, by = cal.calls[0]
    assert kind == "mount" and params.mount.pitch_deg == 5.0 and by == "operator-1"
    result = await sender.handle_command(_cmd("SET_CALIBRATION_MODE", {"mode": "auto"}))
    assert result.result["mode"] == "auto"
    for bad in ({"mount": {**mount, "x_m": True}}, {"mount": {**mount, "x_m": 3.0}}):
        result = await sender.handle_command(_cmd("SET_LIDAR_MOUNT", bad))
        assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    result = await sender.handle_command(_cmd("SET_CALIBRATION_MODE", {"mode": "sometimes"}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")


async def test_without_a_calibration_both_say_why(make_config):
    sender, _, _ = _sender(make_config)
    result = await sender.handle_command(_cmd("SET_CALIBRATION_MODE", {"mode": "off"}))
    assert result.failure_reason.startswith("REJECTED_CALIBRATION_UNAVAILABLE")


# ---- config -------------------------------------------------------------------------------

def test_survey_config_defaults_and_env(make_config, monkeypatch):
    c = make_config()
    assert (c.survey_root, c.nav_pause_file, c.survey_scripts_dir) == ("", "", "")
    assert c.detection_pause_file == ""
    monkeypatch.setenv("DETECTION_PAUSE_FILE", " /tmp/detection.pause ")
    assert type(c).from_env().detection_pause_file == "/tmp/detection.pause"
    monkeypatch.delenv("DETECTION_PAUSE_FILE")
    assert c.survey_python.endswith("ros2_python.sh")
    assert (c.survey_max_duration_s, c.survey_min_free_gb, c.survey_nav_yield_timeout_s) == (3600.0, 2.0, 45.0)
    assert (c.survey_queue_auto, c.survey_queue_idle_s) == (True, 120.0)
    assert BridgeConfig.from_env().survey_queue_auto is True
    monkeypatch.setenv("SURVEY_QUEUE_AUTO", "0")
    monkeypatch.setenv("SURVEY_QUEUE_IDLE_S", "30")
    assert (BridgeConfig.from_env().survey_queue_auto, BridgeConfig.from_env().survey_queue_idle_s) == (False, 30.0)
    monkeypatch.delenv("SURVEY_QUEUE_AUTO")
    monkeypatch.delenv("SURVEY_QUEUE_IDLE_S")
    monkeypatch.setenv("NAV_PYTHON", "/usr/bin/python3")
    monkeypatch.setenv("SURVEY_ROOT", "/data/surveys")
    monkeypatch.setenv("SURVEY_MAX_DURATION_S", "1800")
    c = BridgeConfig.from_env()
    assert c.survey_python == "/usr/bin/python3" and c.survey_root == "/data/surveys"
    assert c.survey_max_duration_s == 1800.0
    monkeypatch.setenv("SURVEY_PYTHON", "/opt/x/python")
    assert BridgeConfig.from_env().survey_python == "/opt/x/python"


@pytest.mark.parametrize("field, value", [
    ("survey_max_duration_s", 10.0), ("survey_max_duration_s", float("inf")),
    ("survey_min_free_gb", -1.0), ("survey_nav_yield_timeout_s", 0.0),
    ("survey_queue_idle_s", -1.0), ("survey_queue_idle_s", 3601.0),
])
def test_survey_limits_are_checked(make_config, field, value):
    with pytest.raises(ValueError):
        make_config(**{field: value})


# ---- the topics -------------------------------------------------------------------------

class _Client:
    def __init__(self):
        self.published = []

    def publish(self, topic, payload, qos=0, retain=False):
        self.published.append((topic, payload, qos, retain))


def test_the_three_topics(make_config):
    client = _Client()
    cm = ConnectionManager.__new__(ConnectionManager)
    cm._config = make_config(site_id="site-x", robot_id="robot-x")
    cm._client = client
    status = survey_schema.SurveyStatus(robot_id="robot-x", site_id="site-x", state="idle", updated_at="t")
    frame = survey_schema.SurveyMapFrame(robot_id="robot-x", site_id="site-x", survey_id="sv", seq=0,
                                         captured_at="t", resolution_m=0.1, origin_x_m=0, origin_y_m=0,
                                         width=1, height=1, cells_png_b64="")
    mount = FakeCalibration()._status()
    cm.publish_survey_status(status)
    cm.publish_survey_map(frame)
    cm.publish_lidar_mount(mount)
    (t1, p1, q1, r1), (t2, p2, q2, r2), (t3, p3, q3, r3) = client.published
    assert (t1, q1, r1) == ("roverhub/site-x/robot-x/survey/status", 1, True)
    assert (t2, q2, r2) == ("roverhub/site-x/robot-x/survey/map", 0, False)
    assert (t3, q3, r3) == ("roverhub/site-x/robot-x/sensors/lidar_mount", 1, True)
    assert survey_schema.SurveyStatus.model_validate_json(p1) == status
    assert json.loads(p2)["survey_id"] == "sv"
    assert sensors.LidarMountStatus.model_validate_json(p3) == mount


# ---- main's builders -------------------------------------------------------------------

def test_main_builds_the_calibration_through_its_own_builder(make_config, monkeypatch):
    import lidar_calibration
    seen = {}

    def fake_builder(config, publish, **available):
        seen.update(available)
        return "calibration"
    monkeypatch.setattr(lidar_calibration, "build_lidar_calibration", fake_builder)
    assert main.build_lidar_calibration(make_config(), print, nav_link=None, safety="s",
                                        survey_active=lambda: True) == "calibration"
    assert seen["safety"] == "s" and seen["survey_active"]()


def test_a_calibration_that_will_not_build_is_left_out(make_config, monkeypatch):
    import lidar_calibration

    def broken(*_a, **_k):
        raise RuntimeError("no")
    monkeypatch.setattr(lidar_calibration, "build_lidar_calibration", broken)
    assert main.build_lidar_calibration(make_config(), print) is None


def test_the_real_calibration_builds_and_publishes(make_config, tmp_path, monkeypatch):
    monkeypatch.setenv("ROVERHUB_LIDAR_MOUNT_FILE", str(tmp_path / "lidar_mount.json"))
    published = []
    cal = main.build_lidar_calibration(make_config(bridge_state_dir=str(tmp_path)), published.append,
                                       nav_link=None, safety=SafetyManager(make_config()),
                                       robot_id="robot-dev-01", site_id="site-dev", survey_active=lambda: False)
    assert cal is not None
    main.publish_calibration_status(cal, published.append)
    assert isinstance(published[-1], sensors.LidarMountStatus)
    main.publish_calibration_status(None, published.append)          # no calibration: nothing


def test_main_wires_the_survey_into_the_gate_the_sender_and_the_loop():
    """run() needs a robot and a broker; its survey wiring is read from source,
    as test_main_wiring does for the drive channel."""
    import inspect
    src = inspect.getsource(main.run)
    # survey/status goes out through a wrapper that also tells the recordings
    # watcher when the state changes (recordings.py, 0.0.29)
    assert ("build_survey_controller(config, publish_survey_status, connection.publish_survey_map,\n"
            "                                     recording_fetcher=recording_fetcher, queue=survey_queue_store,\n"
            "                                     on_interrupted_run=on_interrupted_survey_run)") in src
    # the recordings are copied to the server, paused while a survey or a run
    # is active, and poked when a survey's processing ends (recording_upload.py)
    assert "(survey is not None and survey.busy) or (executor is not None and executor.active_run is not None)" in src
    assert 'status.state in ("done", "failed")' in src and "recording_uploader.poke()" in src
    assert "recording_uploader.run(drive_stop)" in src
    assert "connection.publish_survey_status(status)" in src
    assert "safety.survey_source = lambda: survey is not None and survey.lidar_held" in src
    assert "survey=survey," in src and "calibration=calibration," in src
    # restart cleanup before any command can arrive, and never leave the lidar held on the way out
    assert src.index("await survey.recover()") < src.index("connection.subscribe_commands(on_command_bytes)")
    # the processing queue (survey_queue.py, 0.0.60): its runner exists before
    # recover() (whose interrupted-run hook pauses auto through it), runs in
    # the gather, looks again when a run ends or the recordings change, and
    # its auto switch rides in the registration
    assert src.index("survey_queue[0] = QueueRunner(") < src.index("await survey.recover()")
    assert "survey_queue[0].run(drive_stop)" in src
    assert 'status.state in ("done", "failed", "discarded", "idle")' in src
    assert src.count("survey_queue[0].poke()") == 2
    assert "connection.survey_queue_auto = survey_queue_setting.auto" in src
    assert "await survey.close()" in src
    assert "survey.run(drive_stop)" in src and "calibration.run(drive_stop)" in src
    assert "safety.moving_source = make_robot_moving(drive," in src
    # recording clears the saved pose, and the robot no longer counts as placed (0.0.29)
    assert 'pose_memory.invalidate(f"survey {survey_id}")' in src and "nav_localised.set(False" in src
    assert "survey.on_recording = on_survey_recording" in src
    assert src.index("pose_memory = build_pose_memory(") < src.index("survey.on_recording =")
    # adding a survey to a map floor (0.0.57): the locate, the floor's hash, the
    # lidar mount and the DRIVE hold, wired after the sender and the calibration
    for line in ("survey.nav_link = nav_link", "survey.nav_map = survey_nav_map",
                 "survey.lidar_mount = survey_lidar_mount",
                 "safety.survey_drive_source = lambda: survey.drive_blocked"):
        assert line in src, line
    assert src.index("calibration = build_lidar_calibration(") < src.index("survey.lidar_mount =")
    assert src.index("sender = CommandSender(") < src.index("survey.nav_map =")


def test_build_survey_controller_uses_the_config(make_config, tmp_path):
    from survey_controller import build_survey_controller
    cfg = make_config(bridge_state_dir=str(tmp_path / "state"), survey_root=str(tmp_path / "surveys"),
                      nav_pause_file=str(tmp_path / "nav.pause"))
    c = build_survey_controller(cfg, print, print, pipeline=None)
    assert c.survey_dir("sv-1") == tmp_path / "surveys" / "sv-1"
    assert c._pause.path == tmp_path / "nav.pause"
    # the hold perception reads (perception/detection_switch.py PAUSE_FILE)
    assert c._detection_pause.path == Path.home() / ".local" / "state" / "roverhub" / "detection.pause"
    held = build_survey_controller(make_config(bridge_state_dir=str(tmp_path / "state"),
                                               detection_pause_file=str(tmp_path / "detection.pause")),
                                   print, print, pipeline=None)
    assert held._detection_pause.path == tmp_path / "detection.pause"
    assert c._state_file == tmp_path / "state" / "survey-active.json"
    assert c.state == "idle" and not c.lidar_held


def test_the_pipeline_is_built_with_this_bridges_settings(make_config, tmp_path):
    from survey_controller import PipelineAdapter, build_pipeline
    adapter = build_pipeline(make_config(cloud_api_url="http://cloud:8000", cloud_api_key="k"), tmp_path)
    if adapter is None:
        pytest.skip("survey_pipeline is not in this checkout")
    assert isinstance(adapter, PipelineAdapter)
    cfg = adapter._config
    assert (cfg.cloud_api_url, cfg.cloud_api_key, cfg.site_id, cfg.robot_id, cfg.survey_root) == \
        ("http://cloud:8000", "k", "site-dev", "robot-dev-01", tmp_path)
    assert adapter.state_for_stage("anything") in ("processing", "uploading")
    # the map rebuilt from the recording is on by default, in its own ROS domain
    assert cfg.rebuild.enabled and cfg.rebuild.domain_id == 78 and cfg.rebuild.rate == 1.0
    assert hasattr(adapter, "stop_rebuild")


async def test_the_adapter_stops_a_rebuild_through_the_pipeline(make_config, tmp_path):
    from survey_controller import PipelineAdapter
    calls = []

    async def stop_rebuild(survey_dir, config=None):
        calls.append((survey_dir, config))
        return [1]

    module = SimpleNamespace(stop_rebuild=stop_rebuild)
    adapter = PipelineAdapter(module, "the-config")
    assert await adapter.stop_rebuild(tmp_path) == [1]
    assert calls == [(tmp_path, "the-config")]
    # a pipeline from before the rebuild has nothing to stop
    assert await PipelineAdapter(SimpleNamespace(), "c").stop_rebuild(tmp_path) == []


def test_asyncio_is_used():  # keeps the import honest for the async tests above
    assert asyncio.iscoroutinefunction(FakeSurvey.start)


# ---- the processing queue's commands (0.0.60) ---------------------------------------------

class FakeQueue:
    def __init__(self):
        self.calls = []

    async def process_now(self, survey_id):
        self.calls.append(("process_now", survey_id))
        return {"queued_position": 1, "started": True}

    def set_auto(self, auto):
        self.calls.append(("set_auto", auto))
        return {"auto": auto}


def _queue_sender(make_config, queue, survey):
    sender, safety, acks = _sender(make_config, survey=survey)
    sender._survey_queue = queue
    return sender, acks


async def test_process_survey_now_acks_with_position(make_config):
    queue = FakeQueue()
    sender, _ = _queue_sender(make_config, queue, FakeSurvey())
    command = _cmd("PROCESS_SURVEY_NOW", {"survey_id": "sv-1"})
    command = await sender.handle_command(command)
    assert command.current_stage == "execution_completed", command.failure_reason
    assert command.result == {"queued_position": 1, "started": True}
    assert queue.calls == [("process_now", "sv-1")]


async def test_set_survey_queue_acks_with_the_setting(make_config):
    queue = FakeQueue()
    sender, _ = _queue_sender(make_config, queue, FakeSurvey())
    command = _cmd("SET_SURVEY_QUEUE", {"auto": False})
    command = await sender.handle_command(command)
    assert command.current_stage == "execution_completed", command.failure_reason
    assert command.result == {"auto": False}
    assert queue.calls == [("set_auto", False)]


async def test_the_queue_may_be_given_late_as_a_callable(make_config):
    queue = FakeQueue()
    sender, _ = _queue_sender(make_config, lambda: queue, FakeSurvey())
    command = _cmd("SET_SURVEY_QUEUE", {"auto": True})
    command = await sender.handle_command(command)
    assert command.result == {"auto": True}


async def test_start_survey_takeover_result_is_in_the_ack(make_config):
    survey = FakeSurvey()

    async def start(params, by):
        survey.lidar_held = True
        return {"took_over": "old"}
    survey.start = start
    sender, _, _ = _sender(make_config, survey=survey)
    command = _cmd("START_SURVEY", START)
    command = await sender.handle_command(command)
    assert command.current_stage == "execution_completed", command.failure_reason
    assert command.result == {"took_over": "old"}


async def test_start_survey_without_a_takeover_has_no_result(make_config):
    sender, _, _ = _sender(make_config, survey=FakeSurvey())
    command = _cmd("START_SURVEY", START)
    command = await sender.handle_command(command)
    assert command.current_stage == "execution_completed", command.failure_reason
    assert command.result is None


async def test_the_queue_refusal_reaches_the_ack(make_config):
    class Refusing(FakeQueue):
        async def process_now(self, survey_id):
            raise SurveyRejected("REJECTED_SURVEY_UNKNOWN", "there is no survey 'x' on this robot")
    sender, _ = _queue_sender(make_config, Refusing(), FakeSurvey())
    command = _cmd("PROCESS_SURVEY_NOW", {"survey_id": "x"})
    command = await sender.handle_command(command)
    assert command.current_stage == "execution_failed"
    assert command.failure_reason.startswith("REJECTED_SURVEY_UNKNOWN")


async def test_queue_commands_on_an_old_shared_are_refused_unavailable(make_config, monkeypatch):
    monkeypatch.delattr(survey_schema, "ProcessSurveyNowParams")
    monkeypatch.delattr(survey_schema, "SetSurveyQueueParams")
    sender, _ = _queue_sender(make_config, FakeQueue(), FakeSurvey())
    for t, params in (("PROCESS_SURVEY_NOW", {"survey_id": "sv-1"}), ("SET_SURVEY_QUEUE", {"auto": True})):
        command = _cmd(t, params)
        command = await sender.handle_command(command)
        assert command.failure_reason.startswith("REJECTED_SURVEY_UNAVAILABLE"), t


def test_start_survey_budget_covers_a_takeover(make_config):
    from command_sender import SURVEY_TAKEOVER_WAIT_S, expected_duration_s
    assert SURVEY_TAKEOVER_WAIT_S == 45.0
    assert expected_duration_s(_cmd("START_SURVEY", START)) == 45.0
    sender, _, _ = _sender(make_config, survey=FakeSurvey())
    assert sender._cmd_timeout_s + 45.0 == 75.0


@pytest.mark.parametrize("t", ["PROCESS_SURVEY_NOW"])
def test_process_now_is_locked_while_a_site_moves(t):
    from command_sender import SITE_MOVE_LOCKED_COMMAND_TYPES
    assert t in SITE_MOVE_LOCKED_COMMAND_TYPES


def test_main_hands_the_sender_the_queue_late_and_publishes_its_blocked_reason():
    src = Path(main.__file__).read_text(encoding="utf-8")
    assert "survey_queue=lambda: survey_queue[0]," in src
    # Through survey_queue_block_word: "restarted" reads "paused" on an older shared/.
    assert "connection.survey_queue_blocked = survey_queue_block_word(survey_queue[0].blocked_reason)" in src


async def test_stop_survey_processing_now_reason_is_in_the_ack(make_config):
    """A save with process "later" the bridge processes now anyway: the
    controller's {processing: now, why} is the ack's result."""
    survey = FakeSurvey(held=True)
    why = {"processing": "now", "why": "this survey is added to a map, so it is processed now"}

    async def stop(params, by=None):
        return why
    survey.stop = stop
    sender, _, _ = _sender(make_config, survey=survey)
    command = await sender.handle_command(_cmd("STOP_SURVEY", {"survey_id": "sv-1", "save": True, "process": "later"}))
    assert command.current_stage == "execution_completed", command.failure_reason
    assert command.result == why


async def test_stop_survey_without_a_downgrade_has_no_result(make_config):
    sender, _, _ = _sender(make_config, survey=FakeSurvey(held=True))
    command = await sender.handle_command(_cmd("STOP_SURVEY", {"survey_id": "sv-1", "save": True}))
    assert command.current_stage == "execution_completed", command.failure_reason
    assert command.result is None
