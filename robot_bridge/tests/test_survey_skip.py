"""SKIP_MOVING_SEARCH (0.0.29): Skip for now on the search for things that moved.

The bridge writes pipeline/skip_moving in the survey being processed; the
pipeline's child polls it (survey_pipeline's test_skip_moving.py covers that
side). Here: when the bridge writes it, when it says the search had already
finished, and what it refuses."""
import asyncio
from pathlib import Path
from types import SimpleNamespace

import pytest

import survey_controller as sc
from command_sender import CommandSender
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MAP_SYNC_LOCKED_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SafetyManager,
)
from shared.schemas import survey as schema
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter
from tests.test_survey_controller import FakeRunner
from tests.test_survey_reprocess import recorded, reprocess_params

UPLOAD_STAGE = "uploading the map"


class StagedPipeline:
    """process_survey reports the stages it is given, each held until the
    test releases it, so the controller can be asked mid-run."""

    def __init__(self, stages):
        self.stages = list(stages)
        self.at = asyncio.Event()      # set when a stage is reported
        self.go = asyncio.Event()      # set by the test to move on
        self.flag_at_start = []

    async def process_survey(self, survey_dir, params, report, **_kw):
        self.flag_at_start.append((Path(survey_dir) / "pipeline" / "skip_moving").exists())
        for stage in self.stages:
            report(stage, 0.5)
            self.at.set()
            await self.go.wait()
            self.go.clear()
        return SimpleNamespace(map_id="map-draft-1", moved_spots=None, error=None, warnings=[])

    async def find_moving(self, params, report):
        report("looking again for things that moved", 0.5)
        self.at.set()
        await self.go.wait()
        return SimpleNamespace(map_id=params.map_id, moved_spots=3, error=None)

    def state_for_stage(self, stage):
        return "uploading" if stage.startswith("uploading") else "processing"

    async def reach(self, n=1):
        for _ in range(n):
            await asyncio.wait_for(self.at.wait(), 2.0)
            self.at.clear()
            if _ < n - 1:
                self.go.set()


@pytest.fixture
def rig(tmp_path):
    def make(stages=(sc.MOVING_STAGE, UPLOAD_STAGE)):
        pipeline = StagedPipeline(stages)
        controller = sc.SurveyController(
            schema=schema, robot_id="robot-x", site_id="site-x", runner=FakeRunner(),
            nav_pause=sc.NavPause(tmp_path / "state" / "nav.pause", boot_id=lambda: "boot-1"),
            survey_root=tmp_path / "surveys", state_file=tmp_path / "state" / "survey-active.json",
            publish_status=lambda _s: None, publish_map=lambda _f: None, map_spawner=None,
            pipeline=pipeline, lidar_processes=lambda: [], disk_free_gb=lambda _p: 50.0, poll_s=0.01)
        return SimpleNamespace(c=controller, pipeline=pipeline, root=tmp_path / "surveys")
    return make


def skip(survey_id="sv-1"):
    return schema.SurveyIdParams(survey_id=survey_id)


async def _finish(r, run):
    r.pipeline.go.set()
    while not run.done():
        await asyncio.sleep(0.005)
        r.pipeline.go.set()
    return await run


# ---- the controller ------------------------------------------------------------------------

async def test_skip_writes_the_flag_while_the_search_runs(rig):
    r = rig()
    sdir = recorded(r.root)
    run = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await r.pipeline.reach()
    assert r.c.status.stage == sc.MOVING_STAGE
    assert await r.c.skip_moving(skip(), "operator-1") == {"skipped": True}
    assert (sdir / "pipeline" / "skip_moving").is_file()
    assert (await _finish(r, run))["map_id"] == "map-draft-1"
    # The flag lives only as long as its run.
    assert not (sdir / "pipeline" / "skip_moving").exists()


async def test_the_flag_does_not_outlive_a_run_that_fails(rig):
    """However the run ends -- here the pipeline raises -- its skip is gone,
    so a hand-run CLI retry or a later run is never skipped by a leftover."""
    r = rig()
    sdir = recorded(r.root)
    seen = []

    async def boom(survey_dir, params, report, **_kw):
        report(sc.MOVING_STAGE, 0.3)
        seen.append(await r.c.skip_moving(skip()))     # pressed mid-search
        seen.append((Path(survey_dir) / "pipeline" / "skip_moving").is_file())
        raise RuntimeError("the child died")

    r.pipeline.process_survey = boom
    result = await r.c.reprocess(reprocess_params())
    assert seen == [{"skipped": True}, True]
    assert "the child died" in result["error"] and r.c.state == "failed"
    assert not (sdir / "pipeline" / "skip_moving").exists()


async def test_skip_before_the_search_starts_is_kept_for_it(rig):
    """Pressed while the map is still being read (the console shows Skip only
    during the search, but a command can arrive a moment early): the flag is
    written and the search sees it when it starts."""
    r = rig(stages=("reading the map", sc.MOVING_STAGE, UPLOAD_STAGE))
    sdir = recorded(r.root)
    run = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await r.pipeline.reach()
    assert await r.c.skip_moving(skip()) == {"skipped": True}
    assert (sdir / "pipeline" / "skip_moving").is_file()
    await _finish(r, run)


async def test_skip_after_the_search_finished_is_harmless(rig):
    r = rig()
    sdir = recorded(r.root)
    run = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await r.pipeline.reach(2)
    assert r.c.state == "uploading"
    assert await r.c.skip_moving(skip()) == {"skipped": False, "why": "already finished"}
    assert not (sdir / "pipeline" / "skip_moving").exists()
    await _finish(r, run)


async def test_skip_after_the_search_with_a_live_map_note_is_harmless(rig):
    """runner.py adds "(with the live map: ...)" to every stage when the
    rebuild did not keep up; the search's stage still counts as the search."""
    note = " (with the live map: the rebuild could not keep up)"
    r = rig(stages=(sc.MOVING_STAGE + note, "building where the robot can walk" + note))
    recorded(r.root)
    run = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await r.pipeline.reach()
    r.pipeline.go.set()
    await r.pipeline.reach()
    assert await r.c.skip_moving(skip()) == {"skipped": False, "why": "already finished"}
    await _finish(r, run)


async def test_skip_refused_when_nothing_processes(rig):
    r = rig()
    recorded(r.root)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.skip_moving(skip())
    assert err.value.code == "REJECTED_SURVEY_NOT_PROCESSING"
    # Nor after a run has ended.
    await _finish(r, asyncio.ensure_future(r.c.reprocess(reprocess_params())))
    assert r.c.state == "done"
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.skip_moving(skip())
    assert err.value.code == "REJECTED_SURVEY_NOT_PROCESSING"
    assert not (r.root / "sv-1" / "pipeline" / "skip_moving").exists()


async def test_skip_refused_for_another_survey(rig):
    r = rig()
    recorded(r.root)
    recorded(r.root, survey_id="sv-2")
    run = asyncio.ensure_future(r.c.reprocess(reprocess_params()))
    await r.pipeline.reach()
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.skip_moving(skip("sv-2"))
    assert err.value.code == "REJECTED_SURVEY_NOT_PROCESSING"
    assert "sv-1" in str(err.value)
    assert not (r.root / "sv-2" / "pipeline" / "skip_moving").exists()
    assert not (r.root / "sv-1" / "pipeline" / "skip_moving").exists()
    await _finish(r, run)


async def test_skip_refused_while_finding_moving_again(rig):
    """FIND_MOVING is someone asking for the search: there is nothing to skip."""
    r = rig()
    recorded(r.root)
    run = asyncio.ensure_future(r.c.find_moving(
        schema.FindMovingParams(survey_id="sv-1", map_id="map-old"), "operator-1"))
    await r.pipeline.reach()
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.skip_moving(skip())
    assert err.value.code == "REJECTED_SURVEY_NOT_PROCESSING"
    r.pipeline.go.set()
    await run


async def test_a_new_run_clears_a_skip_left_from_the_last(rig):
    """Process again searches again: a skip belongs to the run it was pressed in."""
    r = rig()
    sdir = recorded(r.root)
    (sdir / "pipeline").mkdir(parents=True, exist_ok=True)
    (sdir / "pipeline" / "skip_moving").write_text("{}")
    await _finish(r, asyncio.ensure_future(r.c.reprocess(reprocess_params())))
    assert r.pipeline.flag_at_start == [False]


def test_the_stage_and_flag_names_are_the_pipelines():
    sc.load_survey_pipeline()
    common = pytest.importorskip("survey_pipeline.common", reason="survey_pipeline not on path")
    assert sc.MOVING_STAGE == common.STAGE_MOVING == "finding things that moved"
    assert sc.SKIP_MOVING_FILE == common.SKIP_MOVING_FILE


# ---- the command ---------------------------------------------------------------------------

class FakeSurvey:
    def __init__(self, reject=None, result=None):
        self.reject = reject
        self.result = result
        self.calls = []
        self.lidar_held = False

    async def skip_moving(self, params, by):
        self.calls.append((params, by))
        if self.reject:
            raise sc.SurveyRejected(*self.reject)
        return self.result or {"skipped": True}


def _cmd(params, by="operator-1"):
    return Command(command_id="c-s", robot_id="robot-dev-01", type="SKIP_MOVING_SEARCH",
                   label="Skip for now", params=params, initiated_by=by)


def _sender(make_config, survey, sdk_connected=True, battery=80.0):
    safety = SafetyManager(make_config())
    adapter = _StubAdapter(raise_on_get_state=not sdk_connected)
    sender = CommandSender(adapter, safety, lambda _a: None, battery_percent_provider=lambda: battery,
                           survey=survey, survey_unavailable_reason=None if survey else "no survey.py")
    return sender, safety


def test_skip_is_wired_a_setting_and_never_a_mission_step(make_config):
    assert "SKIP_MOVING_SEARCH" in WIRED_COMMAND_TYPES
    assert "SKIP_MOVING_SEARCH" in MISSION_FORBIDDEN_STEP_TYPES
    assert "SKIP_MOVING_SEARCH" in BATTERY_ALWAYS_COMMAND_TYPES
    assert "SKIP_MOVING_SEARCH" in SETTING_COMMAND_TYPES
    # It starts nothing, so a map being sent to the robot does not lock it out.
    assert "SKIP_MOVING_SEARCH" not in MAP_SYNC_LOCKED_COMMAND_TYPES
    safety = SafetyManager(make_config())
    assert safety.check("SKIP_MOVING_SEARCH", False, None).approved
    assert safety.check("SKIP_MOVING_SEARCH", True, 3.0).approved
    safety.acquire_control("operator-1")
    assert safety.check("SKIP_MOVING_SEARCH", True, 80.0, initiated_by="operator-2").approved
    assert (safety.check("SKIP_MOVING_SEARCH", True, 80.0, initiated_by="mission:run-1").rejection_code
            == "REJECTED_NOT_ALLOWED_IN_MISSION")


def test_skip_is_allowed_under_the_estop_latch(make_config):
    """Like STOP_SURVEY (ruling 2026-11-23): it moves nothing and only stops
    the device's own CPU work. A setting beside it is still refused."""
    safety = SafetyManager(make_config())
    safety.trigger_estop()
    assert safety.check("SKIP_MOVING_SEARCH", True, 80.0).approved
    assert safety.check("SKIP_MOVING_SEARCH", False, None).approved
    assert safety.check("REPROCESS_SURVEY", True, 80.0).rejection_code == "REJECTED_ESTOP"
    # Still never from a mission, latch or not.
    assert (safety.check("SKIP_MOVING_SEARCH", True, 80.0, initiated_by="mission:run-1").rejection_code
            == "REJECTED_NOT_ALLOWED_IN_MISSION")


async def test_skip_reaches_the_controller_while_estopped(make_config):
    survey = FakeSurvey()
    sender, safety = _sender(make_config, survey)
    safety.trigger_estop()
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"skipped": True}


async def test_skip_reaches_the_controller(make_config):
    survey = FakeSurvey()
    sender, _ = _sender(make_config, survey)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    ((params, by),) = survey.calls
    assert params.survey_id == "sv-1" and by == "operator-1"
    assert result.result == {"skipped": True}


async def test_a_skip_too_late_completes_and_says_so(make_config):
    survey = FakeSurvey(result={"skipped": False, "why": "already finished"})
    sender, _ = _sender(make_config, survey)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"skipped": False, "why": "already finished"}


async def test_skip_refusals_reach_the_ack(make_config):
    survey = FakeSurvey(reject=("REJECTED_SURVEY_NOT_PROCESSING", "no survey is being processed"))
    sender, _ = _sender(make_config, survey)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason == "REJECTED_SURVEY_NOT_PROCESSING: no survey is being processed"
    result = await sender.handle_command(_cmd({}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    sender, _ = _sender(make_config, None)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.failure_reason.startswith("REJECTED_SURVEY_UNAVAILABLE")


async def test_skip_runs_with_the_robot_link_down(make_config):
    survey = FakeSurvey()
    sender, _ = _sender(make_config, survey, sdk_connected=False, battery=None)
    result = await sender.handle_command(_cmd({"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason
