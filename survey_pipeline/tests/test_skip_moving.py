"""Skip for now (SKIP_MOVING_SEARCH, 0.0.29, spec 2026-11-20 section 4.6).

The bridge writes pipeline/skip_moving in the survey being processed; the
search checks it between steps and every MOVING_SKIP_POLL_SCANS scans, stops
cleanly, and the map is uploaded without a moved list -- details.moving says
"skipped", and that is not a warning."""
from __future__ import annotations

import json

import pytest

from fake_backend import FakeBackend
from survey_pipeline import moving
from survey_pipeline.common import STAGE_MOVING, STAGE_UPLOAD
from survey_pipeline.map_prep import load
from survey_pipeline.pipeline import SKIP_MOVING_FILE, WORK, run_process

PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}


def _flag(survey_root):
    return survey_root / "srv-test" / WORK / SKIP_MOVING_FILE


def _skipped_upload(result, backend):
    assert result.error is None, result.error
    assert result.map_id and result.moved_spots is None
    assert result.details["moving"] == "skipped"
    assert result.warnings == []
    (upload,) = backend.uploads
    assert upload["files"] == {"cloud": "srv-test.pcd", "track": "srv-test-track.csv"}


def test_flag_stops_the_search_and_upload_goes_on(survey_root, config_for):
    flag = _flag(survey_root)
    flag.parent.mkdir(parents=True, exist_ok=True)
    flag.write_text("{}")
    stages = []
    with FakeBackend() as backend:
        result = run_process(survey_root / "srv-test", dict(PARAMS), config_for(backend.url),
                             lambda stage, progress: stages.append(stage))
    _skipped_upload(result, backend)
    # The search never started: no counts were made.
    work = survey_root / "srv-test" / WORK
    assert not (work / "counts.npz").exists()
    # The stages still run in order, the upload after the (skipped) search.
    assert STAGE_MOVING in stages and STAGE_UPLOAD in stages
    assert stages.index(STAGE_MOVING) < stages.index(STAGE_UPLOAD)
    assert json.loads((work / "state.json").read_text())["moved"]["skipped"] is True
    assert json.loads((work / "result.json").read_text())["details"]["moving"] == "skipped"
    # The planning grid is still built.
    assert result.planning is True


def test_flag_written_during_the_search_stops_it(survey_root, config_for):
    """Written while the search counts (as the bridge does, from another
    process): the count's poll sees it and the run goes on to the upload.
    The synthetic survey is 120 scans, so two passes make 240 polls' worth."""
    flag = _flag(survey_root)
    polled = []

    def report(stage, progress):
        if stage == STAGE_MOVING and progress > 0.12 and not flag.exists():
            flag.write_text("{}")
            polled.append(progress)

    with FakeBackend() as backend:
        result = run_process(survey_root / "srv-test", dict(PARAMS), config_for(backend.url), report)
    assert polled, "the search never reported progress"
    _skipped_upload(result, backend)


def test_flag_seen_mid_search(recorded, monkeypatch):
    """should_stop is asked every MOVING_SKIP_POLL_SCANS (200) scans: flipped
    after 300, the search has stopped by 400."""
    assert moving.MOVING_SKIP_POLL_SCANS == 200
    directory, _ = recorded
    tf = load()["tf"]
    scans = []

    def accumulate(space, params, pass1, pass2, progress=None):
        for i in range(1000):
            progress("hits" if i < 500 else "seen-through", i % 500)
        raise AssertionError("the search ran to its end")

    monkeypatch.setattr(tf, "accumulate", accumulate)
    cloud = load()["pf"].read_xyz(directory / "map.pcd")
    with pytest.raises(moving.Skipped):
        moving.count(directory / "bag" / "bag_0.mcap", cloud, lambda f: scans.append(f),
                     expected_scans=500, should_stop=lambda: len(scans) >= 300)
    assert 300 <= len(scans) <= 400


def test_should_stop_before_any_scan(recorded):
    directory, _ = recorded
    cloud = load()["pf"].read_xyz(directory / "map.pcd")
    seen = []
    with pytest.raises(moving.Skipped):
        moving.count(directory / "bag" / "bag_0.mcap", cloud, seen.append, should_stop=lambda: True)
    assert seen == []


def test_a_run_without_the_flag_searches_as_always(survey_root, config_for):
    with FakeBackend() as backend:
        result = run_process(survey_root / "srv-test", dict(PARAMS), config_for(backend.url))
    assert result.error is None and result.moved_spots and result.moved_spots >= 1
    assert "moving" not in result.details
    assert "moved" in backend.uploads[0]["files"]


def test_a_skipped_search_is_not_cached_once_the_flag_is_gone(survey_root, config_for):
    """Skipped, then run again with the flag removed (the bridge removes it
    when it starts a run: Process again): the search runs this time."""
    flag = _flag(survey_root)
    flag.parent.mkdir(parents=True, exist_ok=True)
    flag.write_text("{}")
    with FakeBackend() as backend:
        first = run_process(survey_root / "srv-test", dict(PARAMS), config_for(backend.url))
        assert first.details["moving"] == "skipped"
        flag.unlink()
        again = run_process(survey_root / "srv-test", dict(PARAMS, reprocess=True),
                            config_for(backend.url))
    assert again.error is None and again.moved_spots and again.moved_spots >= 1
    assert "moving" not in again.details
    assert "moved" in backend.uploads[-1]["files"]


def test_the_flag_wins_over_a_search_kept_from_a_run_before(survey_root, config_for):
    """Process again reuses a finished search; a skip pressed during that run
    still means no moved list goes up (the bridge acked it as skipped)."""
    with FakeBackend() as backend:
        first = run_process(survey_root / "srv-test", dict(PARAMS), config_for(backend.url))
        assert first.moved_spots and first.moved_spots >= 1
        _flag(survey_root).write_text("{}")
        again = run_process(survey_root / "srv-test", dict(PARAMS, reprocess=True),
                            config_for(backend.url))
    assert again.error is None and again.moved_spots is None
    assert again.details["moving"] == "skipped" and again.warnings == []
    assert "moved" not in backend.uploads[-1]["files"]
