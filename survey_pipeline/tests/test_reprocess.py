"""REPROCESS_SURVEY on the pipeline's side (0.0.29): the runner's `rebuild` and
`reprocess`, a run that uploads again with the floor and map it is given
rather than the ones it cached, and the floor's name riding with the upload."""
from __future__ import annotations

import asyncio
import json

from fake_backend import FakeBackend

from survey_pipeline import replay, runner
from survey_pipeline.common import PipelineResult
from survey_pipeline.config import RebuildOptions
from survey_pipeline.pipeline import new_map_id, run_process
from survey_pipeline.rebuild import RebuildOutcome

PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}


# --- the runner ---------------------------------------------------------------------------

class Rig:
    def __init__(self, monkeypatch):
        self.jobs = []
        self.rebuilds = []

        async def fake_run(job, config, report, log_path, timeout_s):
            self.jobs.append(job)
            return PipelineResult(survey_id=job["params"]["survey_id"], map_id="m")
        monkeypatch.setattr(runner, "_run", fake_run)

    async def rebuilder(self, survey_dir, params, config, report, fresh=False):
        self.rebuilds.append({"fresh": fresh, "enabled": config.rebuild.enabled})
        return RebuildOutcome("rebuild", None, None, {})


def _process(rig, survey_root, config, **kw):
    return asyncio.run(runner.process_survey(survey_root / "srv-test", dict(PARAMS), None,
                                             config=config, rebuilder=rig.rebuilder, **kw))


def test_rebuild_true_runs_the_rebuild_fresh_even_where_it_is_turned_off(monkeypatch, survey_root, config_for):
    rig = Rig(monkeypatch)
    _process(rig, survey_root, config_for("http://x", rebuild=RebuildOptions(enabled=False)), rebuild=True)
    assert rig.rebuilds == [{"fresh": True, "enabled": True}]
    # the child's own cache is not thrown away for it (fresh is the rebuild's)
    assert rig.jobs[0]["fresh"] is False


def test_without_rebuild_it_is_the_processing_after_stop_and_save(monkeypatch, survey_root, config_for):
    rig = Rig(monkeypatch)
    _process(rig, survey_root, config_for("http://x", rebuild=RebuildOptions(enabled=True)), rebuild=False)
    _process(rig, survey_root, config_for("http://x", rebuild=RebuildOptions(enabled=True)))
    assert rig.rebuilds == [{"fresh": False, "enabled": True}] * 2       # a finished one is reused
    _process(rig, survey_root, config_for("http://x"), rebuild=False)       # turned off: none
    assert len(rig.rebuilds) == 2


def test_reprocess_tells_the_child(monkeypatch, survey_root, config_for):
    rig = Rig(monkeypatch)
    _process(rig, survey_root, config_for("http://x"), reprocess=True)
    _process(rig, survey_root, config_for("http://x"))
    assert rig.jobs[0]["params"]["reprocess"] is True
    assert "reprocess" not in rig.jobs[1]["params"]


# --- the run ------------------------------------------------------------------------------

def test_reprocess_uploads_again_with_the_floor_and_map_it_is_given(survey_root, config_for):
    sdir = survey_root / "srv-test"
    with FakeBackend() as fb:
        config = config_for(fb.url)
        first = run_process(sdir, dict(PARAMS, map_id="map-office"), config)
        assert first.error is None and first.map_id == "map-office"
        # the same run again is a retry: the cached job stands, nothing is sent
        again = run_process(sdir, dict(PARAMS, map_id="map-office"), config)
        assert again.error is None and len(fb.uploads) == 1
        # "Process again" for a new map: not the map the last run cached
        new = run_process(sdir, dict(PARAMS, map_id=None, reprocess=True), config)
        assert new.error is None, new.error
        assert new.map_id == new_map_id("Test office", "srv-test")
        assert fb.uploads[-1]["fields"]["map_id"] == new.map_id
        # and for the same map and floor it is sent again, not taken from the cache
        same = run_process(sdir, dict(PARAMS, map_id="map-office", reprocess=True), config)
        assert same.error is None and len(fb.uploads) == 3
        assert fb.uploads[-1]["fields"]["map_id"] == "map-office"


def test_reprocess_for_a_new_map_says_so_in_the_surveys_record(survey_root, config_for):
    sdir = survey_root / "srv-test"
    (sdir / "survey.json").write_text(json.dumps({"survey_id": "srv-test", "name": "Test office",
                                                  "floor_index": 2, "map_id": "map-old"}))
    with FakeBackend() as fb:
        result = run_process(sdir, dict(PARAMS, reprocess=True), config_for(fb.url))
    assert result.error is None, result.error
    record = fb.surveys["records"]["srv-test"]
    assert record["map_id"] is None and record["floor_index"] == 0
    # without reprocess a None map is "not said", and survey.json fills it in
    plain = replay.survey_record(sdir, dict(PARAMS), config_for("http://x"))
    assert plain["map_id"] == "map-old"


def test_the_floor_name_rides_with_the_upload(survey_root, config_for):
    with FakeBackend() as fb:
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_label="2F"), config_for(fb.url))
    assert result.error is None, result.error
    assert fb.uploads[0]["fields"]["floor_label"] == "2F"


def test_an_older_backend_without_floor_label_still_gets_the_survey(survey_root, config_for):
    with FakeBackend() as fb:
        fb.refuse_fields = {"floor_label"}
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_label="2F"), config_for(fb.url))
    assert result.error is None and result.map_id
    assert [u["fields"].get("floor_label") for u in fb.uploads] == ["2F", None]
    assert [u["fields"].get("survey_id") for u in fb.uploads] == ["srv-test", "srv-test"]
    assert any("floor's name" in w for w in result.warnings)


def test_an_older_backend_without_either_field_still_gets_the_survey(survey_root, config_for):
    with FakeBackend() as fb:
        fb.refuse_fields = {"floor_label", "survey_id"}
        result = run_process(survey_root / "srv-test", dict(PARAMS, floor_label="2F"), config_for(fb.url))
    assert result.error is None and result.map_id
    assert {k: v for k, v in fb.uploads[-1]["fields"].items() if k in ("floor_label", "survey_id")} == {}
