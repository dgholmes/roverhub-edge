"""REPROCESS_SURVEY (0.0.29): "Process again" and "Rebuild from recording".

The controller runs the processing that follows Stop & save again, on a
recording still on the device, with the command's floor, floor name and map
for this run only. The pipeline is a fake here (survey_pipeline's own tests
cover what it does with `rebuild` and `reprocess`)."""
import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import survey_controller as sc
from command_sender import CommandSender, expected_duration_s
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SafetyManager,
)
from shared.schemas import commands as commands_schema
from shared.schemas import survey as schema
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter
from tests.test_survey_controller import FakePipeline, FakeRunner, settle, start_params, states


class RecordingPipeline(FakePipeline):
    """FakePipeline that also records the keywords REPROCESS_SURVEY passes."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.kwargs = []

    async def process_survey(self, survey_dir, params, report, **kwargs):
        # The rebuild's watch (0.0.53) is checked in test_survey_rebuild_preview.py.
        self.watches = getattr(self, "watches", []) + [kwargs.pop("rebuild_watch", None)]
        self.kwargs.append(kwargs)
        return await super().process_survey(survey_dir, params, report)


@pytest.fixture
def rig(tmp_path):
    def make(pipeline="default", **kw):
        published = []
        pipeline = RecordingPipeline() if pipeline == "default" else pipeline
        runner = FakeRunner()
        controller = sc.SurveyController(
            schema=schema, robot_id="robot-x", site_id="site-x", runner=runner,
            nav_pause=sc.NavPause(tmp_path / "state" / "nav.pause", boot_id=lambda: "boot-1"),
            survey_root=tmp_path / "surveys", state_file=tmp_path / "state" / "survey-active.json",
            publish_status=published.append, publish_map=lambda _f: None, map_spawner=None,
            pipeline=pipeline, lidar_processes=lambda: [], disk_free_gb=lambda _p: 50.0,
            poll_s=0.01, **kw)
        return SimpleNamespace(c=controller, published=published, pipeline=pipeline, runner=runner,
                               root=tmp_path / "surveys",
                               state_file=tmp_path / "state" / "survey-active.json")
    return make


def recorded(root: Path, survey_id="sv-1", bag=True, **doc):
    """A survey kept on the device, as Stop & save left it."""
    sdir = root / survey_id
    sdir.mkdir(parents=True)
    record = {"survey_id": survey_id, "name": "Office", "floor_index": 2, "map_id": "map-old",
              "cameras": "off", "robot_id": "robot-x", "site_id": "site-x",
              "stamp": "20261120_1133_" + survey_id, "started_at": "2026-11-20T02:33:33+00:00",
              "stopped_at": "2026-11-20T02:53:33+00:00", "elapsed_s": 1200.0, **doc}
    (sdir / "survey.json").write_text(json.dumps(record))
    (sdir / "map.pcd").write_bytes(b"PCD")
    if bag:
        (sdir / "bag").mkdir()
        (sdir / "bag" / "bag_0.mcap").write_bytes(b"x" * 1000)
    return sdir


def reprocess_params(**kw):
    return schema.ReprocessSurveyParams(**{"survey_id": "sv-1", **kw})


# ---- the controller ------------------------------------------------------------------------

async def test_reprocess_runs_the_pipeline_with_the_new_floor_and_map(rig):
    r = rig()
    sdir = recorded(r.root)
    result = await r.c.reprocess(reprocess_params(floor_index=0, floor_label="2F", map_id=None),
                                 "operator-1")
    assert result == {"survey_id": "sv-1", "map_id": "map-draft-1", "moved_spots": 4}
    (called_dir, params), = r.pipeline.calls
    assert called_dir == sdir
    assert params.survey_id == "sv-1" and params.name == "Office" and params.cameras == "off"
    assert params.floor_index == 0 and params.floor_label == "2F" and params.map_id is None
    assert r.pipeline.kwargs == [{"rebuild": False, "reprocess": True}]
    # For this run only: survey.json keeps what the survey asked for, and
    # pipeline/params.json says what this run used.
    doc = json.loads((sdir / "survey.json").read_text())
    assert doc["floor_index"] == 2 and doc["map_id"] == "map-old"
    used = json.loads((sdir / "pipeline" / "params.json").read_text())
    assert used["floor_index"] == 0 and used["floor_label"] == "2F" and used["map_id"] is None
    assert used["rebuild"] is False and used["requested_by"] == "operator-1"


async def test_reprocess_keeps_the_floor_name_only_for_the_same_floor_of_the_same_map(rig):
    r = rig()
    recorded(r.root, floor_label="Ground")
    await r.c.reprocess(reprocess_params(floor_index=2, map_id="map-old"))
    assert r.pipeline.calls[-1][1].floor_label == "Ground"
    await r.c.reprocess(reprocess_params(floor_index=0, map_id=None))
    assert r.pipeline.calls[-1][1].floor_label is None
    await r.c.reprocess(reprocess_params(floor_index=2, map_id="map-old", floor_label="2F"))
    assert r.pipeline.calls[-1][1].floor_label == "2F"


async def test_reprocess_refused_while_a_survey_records_or_processes(rig):
    r = rig()
    recorded(r.root)
    # recording
    await r.c.start(start_params(survey_id="sv-2"))
    await settle(r.c, "recording")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_ACTIVE"
    assert "sv-2" in str(err.value) and "recording" in str(err.value)
    r.pipeline.release.clear()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-2"))
    await settle(r.c, "processing")
    # processing another survey
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_ACTIVE"
    r.pipeline.release.set()
    await settle(r.c, "done")
    # processing this one again: a second press while the first runs
    r.pipeline.release.clear()
    first = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await settle(r.c, "processing")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params(rebuild=True))
    assert err.value.code == "REJECTED_SURVEY_ACTIVE"
    r.pipeline.release.set()
    assert (await first)["map_id"] == "map-draft-1"
    assert len(r.pipeline.calls) == 2


async def test_reprocess_pre_checks_touch_the_disk_off_the_loop_in_one_thread(rig, monkeypatch):
    """Final review M5: the recording's rglob and the params.json write ran
    on the event loop; both now run in one worker thread."""
    import threading

    loop_thread = threading.get_ident()
    seen = {}
    real_has, real_write = sc.has_recording, sc._atomic_write

    def _has(sdir):
        seen["has_recording"] = threading.get_ident()
        return real_has(sdir)

    def _write(path, text):
        if Path(path).name == "params.json":
            seen["params.json"] = threading.get_ident()
        return real_write(path, text)

    monkeypatch.setattr(sc, "has_recording", _has)
    monkeypatch.setattr(sc, "_atomic_write", _write)
    r = rig()
    recorded(r.root)
    await r.c.reprocess(reprocess_params(floor_index=0), "operator-1")
    assert set(seen) == {"has_recording", "params.json"}
    assert loop_thread not in seen.values()
    assert seen["has_recording"] == seen["params.json"]


async def test_reprocess_refused_when_the_bag_is_gone(rig):
    r = rig()
    sdir = recorded(r.root, bag=False)
    (sdir / "pipeline").mkdir()
    (sdir / "pipeline" / "cloud.pcd").write_bytes(b"PCD")        # results kept, recording gone
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_NO_RECORDING"
    assert "no longer on the robot" in str(err.value)
    # an empty bag folder is no recording either
    (sdir / "bag").mkdir()
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_SURVEY_NO_RECORDING"
    assert r.pipeline.calls == [] and r.published == []


async def test_reprocess_unknown_survey(rig):
    r = rig()
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params(survey_id="sv-nope"))
    assert err.value.code == "REJECTED_SURVEY_UNKNOWN"
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params(survey_id="../etc"))
    assert err.value.code == "REJECTED_INVALID_PARAMS"
    assert r.pipeline.calls == [] and r.published == []


async def test_reprocess_without_the_pipeline_says_so(rig):
    r = rig(pipeline=None)
    recorded(r.root)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.reprocess(reprocess_params())
    assert err.value.code == "REJECTED_PIPELINE_UNAVAILABLE"


async def test_reprocess_with_rebuild_reruns_the_rebuild(rig):
    r = rig()
    recorded(r.root)
    await r.c.reprocess(reprocess_params(rebuild=True))
    assert r.pipeline.kwargs == [{"rebuild": True, "reprocess": True}]


async def test_rebuild_from_recording_at_half_speed(rig):
    r = rig()
    recorded(r.root)
    await r.c.reprocess(reprocess_params(rebuild=True, rebuild_speed="half"))
    assert r.pipeline.kwargs == [{"rebuild": True, "reprocess": True,
                                  "rebuild_rate": 0.5, "rebuild_retry": False}]


async def test_process_again_keeps_the_surveys_own_speed_unless_the_command_says(rig):
    r = rig()
    recorded(r.root, rebuild_speed="half")
    await r.c.reprocess(reprocess_params())
    assert r.pipeline.kwargs[-1].get("rebuild_rate") == 0.5
    await r.c.reprocess(reprocess_params(rebuild=True, rebuild_speed="full_then_half"))
    assert (r.pipeline.kwargs[-1].get("rebuild_rate"), r.pipeline.kwargs[-1].get("rebuild_retry")) == (1.0, True)


async def test_an_unknown_speed_in_survey_json_leaves_the_device_setting(rig):
    r = rig()
    recorded(r.root, rebuild_speed="quarter")
    await r.c.reprocess(reprocess_params())
    assert "rebuild_rate" not in r.pipeline.kwargs[-1]


async def test_status_reports_processing_then_done(rig):
    r = rig()
    recorded(r.root)
    r.pipeline.release.clear()
    task = asyncio.ensure_future(r.c.reprocess(reprocess_params(), "operator-1"))
    await settle(r.c, "processing")
    # while it runs, a bridge restart would know to say so (survey-active.json)
    assert json.loads(r.state_file.read_text())["state"] == "processing"
    # The pre-checks now end in a worker thread (final review M5), so the
    # processing task may take its first step a loop turn after "processing".
    for _ in range(400):
        if r.c.status.stage == "Finding what moved":
            break
        await asyncio.sleep(0.005)
    assert r.c.status.stage == "Finding what moved"
    r.pipeline.release.set()
    await task
    assert states(r.published) == ["processing", "uploading", "done"]
    assert all(s.survey_id == "sv-1" and s.name == "Office" for s in r.published)
    assert r.published[0].error is None and r.published[0].map_id is None
    done = r.c.status
    assert done.state == "done" and done.map_id == "map-draft-1" and done.moved_spots == 4
    assert done.progress == 1.0 and done.started_at == "2026-11-20T02:33:33+00:00"
    assert not r.state_file.exists()


async def test_a_failed_reprocess_is_the_acks_error_and_keeps_the_recording(rig):
    r = rig(pipeline=RecordingPipeline(error="the server refused floor 3"))
    sdir = recorded(r.root)
    result = await r.c.reprocess(reprocess_params(floor_index=3, map_id="map-old"))
    assert result == {"survey_id": "sv-1", "error": "the server refused floor 3"}
    assert r.c.state == "failed" and r.c.status.error == "the server refused floor 3"
    assert (sdir / "bag" / "bag_0.mcap").is_file()


async def test_a_reprocess_the_command_stops_waiting_for_still_finishes(rig):
    r = rig()
    recorded(r.root)
    r.pipeline.release.clear()
    waiting = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await settle(r.c, "processing")
    waiting.cancel()                         # the command's budget ran out
    with pytest.raises(asyncio.CancelledError):
        await waiting
    r.pipeline.release.set()
    await settle(r.c, "done")


# ---- the command ---------------------------------------------------------------------------

class FakeSurvey:
    def __init__(self, reject=None, result=None):
        self.reject = reject
        self.result = result
        self.calls = []
        self.lidar_held = False

    async def reprocess(self, params, by):
        self.calls.append((params, by))
        if self.reject:
            raise sc.SurveyRejected(*self.reject)
        return self.result or {"survey_id": params.survey_id, "map_id": "map-x", "moved_spots": 2}


def _cmd(params, by="operator-1"):
    return Command(command_id="c-r", robot_id="robot-dev-01", type="REPROCESS_SURVEY",
                   label="Process again", params=params, initiated_by=by)


def _sender(make_config, survey, sdk_connected=True, battery=80.0):
    safety = SafetyManager(make_config())
    adapter = _StubAdapter(raise_on_get_state=not sdk_connected)
    sender = CommandSender(adapter, safety, lambda _a: None, battery_percent_provider=lambda: battery,
                           survey=survey, survey_unavailable_reason=None if survey else "no survey.py")
    return sender, safety


def test_reprocess_is_wired_a_setting_and_never_a_mission_step(make_config):
    assert "REPROCESS_SURVEY" in WIRED_COMMAND_TYPES
    assert "REPROCESS_SURVEY" in MISSION_FORBIDDEN_STEP_TYPES
    assert "REPROCESS_SURVEY" in BATTERY_ALWAYS_COMMAND_TYPES
    safety = SafetyManager(make_config())
    # the robot's link and battery do not matter: it is the device's CPU
    assert safety.check("REPROCESS_SURVEY", False, None).approved
    assert safety.check("REPROCESS_SURVEY", True, 3.0).approved
    # nobody's control is needed either
    safety.acquire_control("operator-1")
    assert safety.check("REPROCESS_SURVEY", True, 80.0, initiated_by="operator-2").approved
    assert (safety.check("REPROCESS_SURVEY", True, 80.0, initiated_by="mission:run-1").rejection_code
            == "REJECTED_NOT_ALLOWED_IN_MISSION")
    safety.trigger_estop()
    assert safety.check("REPROCESS_SURVEY", True, 80.0).rejection_code == "REJECTED_ESTOP"


def test_the_ack_waits_for_the_processing():
    assert expected_duration_s(_cmd({})) == commands_schema.REPROCESS_SURVEY_BUDGET_S == 3600.0


async def test_reprocess_reaches_the_controller(make_config):
    survey = FakeSurvey()
    sender, _ = _sender(make_config, survey)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1", "floor_label": "2F", "rebuild": True}))
    assert result.current_stage == "execution_completed", result.failure_reason
    ((params, by),) = survey.calls
    assert params.floor_label == "2F" and params.rebuild is True and params.floor_index == 0
    assert params.map_id is None and by == "operator-1"
    assert result.result == {"survey_id": "sv-1", "map_id": "map-x", "moved_spots": 2}


async def test_reprocess_refusals_and_failures_reach_the_ack(make_config):
    survey = FakeSurvey(reject=("REJECTED_SURVEY_NO_RECORDING", "the recording is no longer on the robot"))
    sender, _ = _sender(make_config, survey)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason == "REJECTED_SURVEY_NO_RECORDING: the recording is no longer on the robot"
    survey = FakeSurvey(result={"survey_id": "sv-1", "error": "the server refused floor 3"})
    sender, _ = _sender(make_config, survey)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1", "floor_index": 3}))
    assert result.current_stage == "execution_failed"
    assert "the server refused floor 3" in result.failure_reason
    assert result.result == {"survey_id": "sv-1", "error": "the server refused floor 3"}
    result = await sender.handle_command(_cmd({"survey_id": "sv-1", "floor_index": 99}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    sender, _ = _sender(make_config, None)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.failure_reason.startswith("REJECTED_SURVEY_UNAVAILABLE")


async def test_reprocess_runs_with_the_robot_link_down(make_config):
    survey = FakeSurvey()
    sender, _ = _sender(make_config, survey, sdk_connected=False, battery=None)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason


# ---- the floor's shape (0.0.55) -------------------------------------------------------------

async def test_process_again_keeps_the_surveys_floor_shape(rig):
    r = rig()
    recorded(r.root, floor_shape="flat")
    await r.c.reprocess(reprocess_params(floor_index=0, map_id=None))
    assert r.pipeline.calls[-1][1].floor_shape == "flat"


async def test_process_again_of_a_survey_that_did_not_say_sends_none(rig):
    r = rig()
    recorded(r.root, floor_shape="sideways")   # not one of ours: dropped, not refused
    await r.c.reprocess(reprocess_params())
    assert r.pipeline.calls[-1][1].floor_shape is None
