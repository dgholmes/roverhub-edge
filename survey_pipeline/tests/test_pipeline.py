"""The whole post-survey run against a stand-in backend (fake_backend.py)."""
from __future__ import annotations

import json
import shutil

import numpy as np
import pytest

from fake_backend import FakeBackend
from survey_pipeline import retention
from survey_pipeline.common import (PROCESS_PLAN, STAGE_MOVING, STAGE_UPLOAD, state_for_stage)
from survey_pipeline.map_prep import load
from survey_pipeline.pipeline import new_map_id, run_find_moving, run_process

PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}


def _run(survey_root, config, **kw):
    stages = []
    result = run_process(survey_root / "srv-test", dict(PARAMS, **kw.pop("params", {})), config,
                         lambda stage, progress: stages.append((stage, progress)), **kw)
    return result, stages


def test_a_survey_becomes_a_draft_map_with_its_moved_list_and_planning_grid(survey_root, config_for):
    with FakeBackend(api_key="k-rover") as backend:
        result, stages = _run(survey_root, config_for(backend.url, cloud_api_key="k-rover"))
    assert result.error is None, result.error
    assert result.map_id == new_map_id("Test office", "srv-test") == "map-test-office-srv-test"
    assert result.moved_spots and result.moved_spots >= 1
    assert result.planning is True and not result.warnings
    # One upload, in the RAW frame, with an explicit fresh map id and the moved layer.
    (upload,) = backend.uploads
    assert upload["fields"] == {"site_id": "site-test", "name": "Test office",
                                "map_id": "map-test-office-srv-test", "floor": "0",
                                "track_frame": "raw", "survey_id": "srv-test"}
    assert upload["files"] == {"cloud": "srv-test.pcd", "track": "srv-test-track.csv",
                               "moved": "moved.json", "moved_cloud": "moved.pcd"}
    # The planning grid is on the stored grid's cells, and has free space on the path.
    (pgm,) = backend.planning_puts
    floor = backend.maps[result.map_id]["site_map"]["floors"][0]
    header = b"P5\n%d %d\n255\n" % tuple(floor["size_cells"])
    assert pgm.startswith(header)
    cells = np.frombuffer(pgm[len(header):], dtype=np.uint8)
    assert (cells == 254).sum() > 1000
    # Progress: every stage, in plan order, never backwards, ending at 1.
    values = [p for _, p in stages]
    assert values == sorted(values) and values[-1] == 1.0
    seen = [s for s, _ in stages]
    order = [s for s, _ in PROCESS_PLAN]
    assert sorted(set(seen), key=order.index) == [s for s in order if s in seen]
    assert {STAGE_MOVING, STAGE_UPLOAD} <= set(seen)
    assert state_for_stage(STAGE_UPLOAD) == "uploading" and state_for_stage(STAGE_MOVING) == "processing"
    # Kept for FIND_MOVING and for a retry.
    work = survey_root / "srv-test" / "pipeline"
    for name in ("cloud.pcd", "track.csv", "counts.npz", "moved.json", "moved.pcd", "result.json"):
        assert (work / name).is_file(), name
    assert not (work / retention.RUNNING_FILE).exists()
    assert json.loads((work / "result.json").read_text())["map_id"] == result.map_id


def test_the_planning_grid_lines_up_with_the_levelled_map(survey_root, config_for):
    """The device builds it from its own cloud, rotated by the server's survey.json:
    the walked path (the server's levelled track) must land on free cells."""
    with FakeBackend() as backend:
        result, _ = _run(survey_root, config_for(backend.url))
        entry = backend.maps[result.map_id]
    pg = load()["pg"]
    floor = entry["site_map"]["floors"][0]
    frame = pg.Frame(floor["resolution_m"], tuple(floor["origin_xy_m"]), *floor["size_cells"])
    pgm = backend.planning_puts[0]
    w, h = floor["size_cells"]
    image = np.frombuffer(pgm[-w * h:], dtype=np.uint8).reshape(h, w)
    track = np.array([[float(v) for v in line.split(",")]
                      for line in entry["files"][0]["track"].decode().splitlines()[1:]])
    rows, cols, inside = frame.cells(track[:, 1:3])
    assert inside.all()
    assert (image[rows, cols] == 254).mean() > 0.99


def test_a_rerun_after_a_failed_upload_does_not_search_again(survey_root, config_for):
    dead = FakeBackend()
    url = dead.url
    dead.server.server_close()          # nothing listens there now
    config = config_for(url, http_timeout_s=1.0)
    import survey_pipeline.backend as b
    b.RETRY_WAIT_S, saved = 0.0, b.RETRY_WAIT_S
    try:
        failed, _ = _run(survey_root, config)
    finally:
        b.RETRY_WAIT_S = saved
    assert failed.error and "could not reach the cloud" in failed.error and "kept" in failed.error
    counts = survey_root / "srv-test" / "pipeline" / "counts.npz"
    stamp = counts.stat().st_mtime_ns
    with FakeBackend() as backend:
        again, stages = _run(survey_root, config_for(backend.url))
    assert again.error is None
    assert counts.stat().st_mtime_ns == stamp
    assert again.map_id == new_map_id("Test office", "srv-test")
    assert len(backend.uploads) == 1


def test_missing_map_says_map_save(survey_root, config_for):
    (survey_root / "srv-test" / "map.pcd").unlink()
    with FakeBackend() as backend:
        result, _ = _run(survey_root, config_for(backend.url))
        assert backend.requests == []
    assert "/map_save" in result.error


def test_missing_bag(survey_root, config_for):
    shutil.rmtree(survey_root / "srv-test" / "bag")
    result, _ = _run(survey_root, config_for("http://127.0.0.1:9"))
    assert "lidar recording" in result.error


def test_no_cloud_address_still_caches_the_map_steps(survey_root, config_for):
    """The survey replay stage (which needs the cloud too) must not move the
    failure earlier: the map and moved steps run and are cached, and the error
    is step 5's own, word for word as before the replay stage existed."""
    survey_dir = survey_root / "srv-test"
    result, _ = _run(survey_root, config_for(""))
    assert result.error == ("no cloud address: set CLOUD_API_URL (or CLOUD_MQTT_URL). The "
                            "recording is kept on the robot; run `python -m survey_pipeline "
                            "process {}` to try again".format(survey_dir))
    state = json.loads((survey_dir / "pipeline" / "state.json").read_text())
    assert state.get("cloud") and state.get("moved") and state.get("map_id")
    for name in ("cloud.pcd", "counts.npz", "moved.json"):
        assert (survey_dir / "pipeline" / name).is_file(), name
    # The replay's own failure is a warning, and its take is kept for a backfill.
    assert any("survey replay could not be prepared: no cloud address" in w
               for w in result.warnings)
    assert (survey_dir / "pipeline" / "replay" / "original" / "take.json").is_file()


def test_a_wrong_device_key_says_so(survey_root, config_for):
    with FakeBackend(api_key="right") as backend:
        result, _ = _run(survey_root, config_for(backend.url, cloud_api_key="wrong"))
    assert "401" in result.error and "CLOUD_API_KEY" in result.error


def test_a_failed_server_job_is_an_error_and_keeps_the_recording(survey_root, config_for):
    with FakeBackend() as backend:
        backend.fail_survey_job = "the floor is tilted 30.0 deg"
        result, _ = _run(survey_root, config_for(backend.url))
    assert "tilted 30.0 deg" in result.error
    assert (survey_root / "srv-test" / "bag").is_dir()


def test_an_older_backend_without_survey_id_still_gets_the_survey(survey_root, config_for):
    with FakeBackend() as backend:
        backend.refuse_fields = {"survey_id"}
        result, _ = _run(survey_root, config_for(backend.url))
    assert result.error is None and result.map_id
    assert [u["fields"].get("survey_id") for u in backend.uploads] == ["srv-test", None]
    assert any("older backend" in w for w in result.warnings)


def test_replacing_an_existing_map_uses_its_id(survey_root, config_for):
    with FakeBackend() as backend:
        result, _ = _run(survey_root, config_for(backend.url), params={"map_id": "map-office"})
    assert result.map_id == "map-office"
    assert backend.uploads[0]["fields"]["map_id"] == "map-office"


def test_a_failed_search_costs_the_moved_list_not_the_map(survey_root, config_for, monkeypatch):
    from survey_pipeline import moving

    def broken(*args, **kwargs):
        raise ValueError("CustomMsg truncated: 20000 points need 399999 bytes, 12 left")

    monkeypatch.setattr(moving, "count", broken)
    with FakeBackend() as backend:
        result, _ = _run(survey_root, config_for(backend.url))
    assert result.error is None and result.map_id and result.moved_spots is None
    assert any("CustomMsg truncated" in w for w in result.warnings)
    assert "moved" not in backend.uploads[0]["files"]
    assert result.planning is True


# --------------------------------------------------------------------------
# find-moving
# --------------------------------------------------------------------------

@pytest.fixture
def processed(survey_root, config_for):
    backend = FakeBackend()
    backend.__enter__()
    result, _ = _run(survey_root, config_for(backend.url))
    assert result.error is None
    yield backend, result, config_for(backend.url)
    backend.__exit__()


def test_find_moving_sends_the_raw_layer_and_its_points_for_the_server_to_level(processed, survey_root):
    backend, made, config = processed
    shutil.rmtree(survey_root / "srv-test" / "bag")          # the counts are enough
    result = run_find_moving({"survey_id": "srv-test", "map_id": made.map_id, "floor_index": 0,
                              "sensitivity": 1.0}, config)
    assert result.error is None, result.error
    (put,) = backend.moved_puts
    assert put["frame"] == "survey" and put["cloud"] is not None
    first = json.loads((survey_root / "srv-test" / "pipeline" / "moved.json").read_text())
    assert len(put["doc"]["blobs"]) >= len(first["blobs"])
    assert result.moved_spots == len(put["doc"]["blobs"])
    assert result.details["moved_cloud_replaced"] is True


def test_find_moving_refuses_a_floor_made_from_another_survey(processed):
    backend, made, config = processed
    survey = json.loads(backend.maps[made.map_id]["files"][0]["survey"])
    survey["source"]["cloud"] = "someone-else.pcd"
    backend.maps[made.map_id]["files"][0]["survey"] = json.dumps(survey).encode()
    result = run_find_moving({"survey_id": "srv-test", "map_id": made.map_id, "sensitivity": 0.2},
                             config)
    assert "was not made from survey srv-test" in result.error
    assert backend.moved_puts == []


def test_find_moving_on_a_survey_no_longer_kept(processed, survey_root):
    backend, made, config = processed
    shutil.rmtree(survey_root / "srv-test")
    result = run_find_moving({"survey_id": "srv-test", "map_id": made.map_id}, config)
    assert "no longer kept" in result.error


def test_find_moving_refuses_a_survey_id_that_is_a_path(processed):
    _, made, config = processed
    result = run_find_moving({"survey_id": "../etc", "map_id": made.map_id}, config)
    assert "plain name" in result.error
