"""The survey replay's upload: the record, then the take, then its files, after
every survey (pipeline.py's STAGE_REPLAY) and by hand (`replay-files`)."""
from __future__ import annotations

import json
import struct

import pytest
from bagkit import make_survey, write_replay_bag
from fake_backend import FakeBackend

from survey_pipeline import replay
from survey_pipeline.__main__ import main
from survey_pipeline.backend import BackendClient, BackendError
from survey_pipeline.common import PROCESS_PLAN, STAGE_CLOUD, STAGE_REPLAY, STAGE_TRACK
from survey_pipeline.config import PipelineConfig
from survey_pipeline.pipeline import run_process

# shared.schemas.survey_replay.SurveyRecord's fields, copied (survey_pipeline
# must not import `shared`).
SURVEY_RECORD_FIELDS = {"survey_id", "name", "site_id", "robot_id", "started_at", "stopped_at",
                        "duration_s", "floor_index", "map_id", "cameras", "recording_kept"}


def config(fb, **kw):
    values = dict(cloud_api_url=fb.url, site_id="site-test", robot_id="rover-test",
                  job_poll_s=0.01, http_timeout_s=10.0, nice=0)
    values.update(kw)
    return PipelineConfig(**values)


def client(fb):
    return BackendClient(fb.url, timeout_s=10.0, sleep=lambda s: None)


def _now():
    return "2026-11-19T00:00:00+00:00"


# --- after every survey ------------------------------------------------------

def test_process_uploads_the_original_take_first(tmp_path):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    stages = []
    with FakeBackend() as fb:
        result = run_process(d, {"survey_id": "srv-test", "name": "x"}, config(fb),
                             lambda stage, p: stages.append(stage), client=client(fb))
    assert result.ok, result.error
    assert ("srv-test", "original") in fb.surveys["takes"]
    assert set(fb.surveys["files"][("srv-test", "original")]) == {"paths.json", "segments.json"}
    record = fb.surveys["records"]["srv-test"]
    assert set(record) == SURVEY_RECORD_FIELDS
    assert record["robot_id"] == "rover-test" and record["site_id"] == "site-test"
    # The replay is uploaded before the map, between reading the path and the map.
    order = [s for s, _ in PROCESS_PLAN]
    assert order.index(STAGE_TRACK) < order.index(STAGE_REPLAY) < order.index(STAGE_CLOUD)
    assert dict(PROCESS_PLAN)[STAGE_REPLAY] == 0.03
    assert STAGE_REPLAY in stages
    first_survey_put = next(i for i, r in enumerate(fb.requests) if r == ("PUT", "/surveys/srv-test"))
    first_map_post = next(i for i, r in enumerate(fb.requests) if r == ("POST", "/map-surveys"))
    assert first_survey_put < first_map_post


def test_replay_failure_is_only_a_warning(tmp_path, monkeypatch):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    monkeypatch.setattr(replay, "original_take",
                        lambda *a, **k: (_ for _ in ()).throw(ValueError("no poses")))
    with FakeBackend() as fb:
        result = run_process(d, {"survey_id": "srv-test", "name": "x"}, config(fb), client=client(fb))
    assert result.ok and any("survey replay could not be prepared: no poses" in w
                             for w in result.warnings)
    assert result.map_id and fb.surveys["takes"] == {}


def _raising_reader(error):
    def read(*args, **kwargs):
        raise error
    return read


READER_ERRORS = [struct.error("unpack requires a buffer of 8 bytes"), KeyError("pose"),
                 IndexError("list index out of range"), ZeroDivisionError("division by zero"),
                 SystemExit("survey_bag: odometry truncated")]


@pytest.mark.parametrize("error", READER_ERRORS, ids=lambda e: type(e).__name__)
def test_a_reader_that_trips_over_the_bag_is_only_a_warning(tmp_path, monkeypatch, error):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    monkeypatch.setattr(replay, "_read_bag", _raising_reader(error))
    with FakeBackend() as fb:
        result = run_process(d, {"survey_id": "srv-test", "name": "x"}, config(fb), client=client(fb))
    assert result.ok, result.error
    assert result.map_id and result.planning is True
    (warning,) = [w for w in result.warnings if "survey replay" in w]
    assert warning.startswith("the survey replay could not be prepared: ")
    assert fb.surveys["records"] == {}


def test_a_refused_upload_is_only_a_warning(tmp_path):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    with FakeBackend() as fb:
        fb.survey_robot = "someone-else"         # the key belongs to another robot: 403
        result = run_process(d, {"survey_id": "srv-test", "name": "x"}, config(fb), client=client(fb))
    assert result.ok and result.map_id
    (warning,) = [w for w in result.warnings if "survey replay" in w]
    assert "403" in warning
    # The take files are still on the device, for a backfill later.
    assert (d / "pipeline/replay/original/take.json").is_file()


# --- the upload's order ------------------------------------------------------

def test_upload_sends_record_take_then_files(tmp_path):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    files = replay.original_take(d, "srv-test", _now)
    with FakeBackend() as fb:
        record = replay.survey_record(d, {"survey_id": "srv-test", "name": "x"}, config(fb))
        replay.upload(client(fb), record, files)
    puts = [path for method, path in fb.requests if method == "PUT"]
    assert puts == ["/surveys/srv-test", "/surveys/srv-test/takes/original",
                    "/surveys/srv-test/takes/original/files/paths.json",
                    "/surveys/srv-test/takes/original/files/segments.json"]
    assert fb.surveys["takes"][("srv-test", "original")] == files.take
    stored = fb.surveys["files"][("srv-test", "original")]
    assert stored["paths.json"] == (files.directory / "paths.json").read_bytes()
    assert json.loads(stored["segments.json"]) == files.segments


def test_the_fake_refuses_out_of_order_puts(tmp_path):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    files = replay.original_take(d, "srv-test", _now)
    with FakeBackend() as fb:
        c = client(fb)
        with pytest.raises(BackendError) as no_record:
            c.put_take("srv-test", files.take)
        with pytest.raises(BackendError) as no_take:
            c.put_take_file("srv-test", "original", "paths.json", files.directory / "paths.json")
    assert no_record.value.status == 404 and no_take.value.status == 404


def test_put_take_file_streams_with_a_length(tmp_path):
    path = tmp_path / "segments.json"
    path.write_bytes(b"[]\n")
    with FakeBackend() as fb:
        c = client(fb)
        c.put_survey({"survey_id": "s1", "name": "n", "site_id": "site-test", "robot_id": "r",
                      "started_at": _now(), "stopped_at": None, "duration_s": 0.0,
                      "floor_index": 0, "map_id": None, "cameras": "off",
                      "recording_kept": True})
        c.put_take("s1", {"take_id": "original", "survey_id": "s1"})
        c.put_take_file("s1", "original", "segments.json", path)
    assert fb.surveys["files"][("s1", "original")]["segments.json"] == b"[]\n"
    assert fb.surveys["lengths"][("s1", "original", "segments.json")] == "3"


# --- the record ----------------------------------------------------------------

def _survey_json(d, **over):
    doc = {"survey_id": "srv-test", "name": "Office", "floor_index": 1, "map_id": "map-office",
           "cameras": "front", "robot_id": "rover-test", "site_id": "site-test",
           "stamp": "20261119T010203Z", "started_at": "2026-11-19T01:02:03+00:00",
           "stopped_at": "2026-11-19T01:08:03+00:00", "elapsed_s": 360.0}
    doc.update(over)
    (d / "survey.json").write_text(json.dumps(doc), encoding="utf-8")


def test_record_from_survey_json(tmp_path):
    d, _ = make_survey(tmp_path, n=60, people=False, rays=200)
    _survey_json(d)
    warnings = []
    cfg = PipelineConfig(cloud_api_url="http://x", site_id="site-test", robot_id="rover-test")
    record = replay.survey_record(d, {"survey_id": "srv-test", "name": "Office"}, cfg,
                                  warnings=warnings)
    assert record == {"survey_id": "srv-test", "name": "Office", "site_id": "site-test",
                      "robot_id": "rover-test", "started_at": "2026-11-19T01:02:03+00:00",
                      "stopped_at": "2026-11-19T01:08:03+00:00", "duration_s": 360.0,
                      "floor_index": 1, "map_id": "map-office", "cameras": "front",
                      "recording_kept": True}
    assert warnings == []


def test_record_names_this_device_not_survey_json(tmp_path):
    d, _ = make_survey(tmp_path, n=60, people=False, rays=200)
    _survey_json(d, robot_id="rover-old", site_id="site-old")
    warnings = []
    cfg = PipelineConfig(cloud_api_url="http://x", site_id="site-test", robot_id="rover-test")
    record = replay.survey_record(d, {}, cfg, warnings=warnings)
    assert record["robot_id"] == "rover-test" and record["site_id"] == "site-test"
    assert any("rover-old" in w for w in warnings) and any("site-old" in w for w in warnings)


def test_record_without_survey_json_is_guessed_and_says_so(tmp_path):
    d, _ = make_survey(tmp_path, n=60, people=False, rays=200)
    files = replay.original_take(d, "srv-test", _now)
    warnings = []
    cfg = PipelineConfig(cloud_api_url="http://x", site_id="site-test", robot_id="rover-test")
    record = replay.survey_record(d, {"survey_id": "srv-test", "name": "Hand run"}, cfg,
                                  warnings=warnings, take=files)
    assert set(record) == SURVEY_RECORD_FIELDS
    assert record["name"] == "Hand run" and record["floor_index"] == 0 and record["map_id"] is None
    assert record["cameras"] == "off" and record["recording_kept"] is True
    # The duration is the original take's span; the times come from the bag's mtime.
    assert record["duration_s"] == pytest.approx(files.paths["take"][-1][0], abs=0.2)
    assert record["started_at"] and record["stopped_at"] and record["started_at"] < record["stopped_at"]
    assert any("started_at" in w for w in warnings) and any("duration" in w for w in warnings)


def test_record_reads_the_bags_metadata_times(tmp_path):
    d, _ = make_survey(tmp_path, n=60, people=False, rays=200)
    meta = d / "bag" / "metadata.yaml"
    meta.write_text(meta.read_text(encoding="utf-8")
                    + "  duration:\n    nanoseconds: 125500000000\n"
                    + "  starting_time:\n    nanoseconds_since_epoch: 1763514123000000000\n",
                    encoding="utf-8")
    warnings = []
    cfg = PipelineConfig(cloud_api_url="http://x", site_id="site-test", robot_id="rover-test")
    record = replay.survey_record(d, {"survey_id": "srv-test", "name": "x"}, cfg, warnings=warnings)
    assert record["duration_s"] == 125.5
    assert record["started_at"] == "2025-11-19T01:02:03+00:00"
    assert record["stopped_at"] == "2025-11-19T01:04:08.500000+00:00"
    assert any("recording's metadata" in w for w in warnings)


def test_record_without_a_bag_is_not_kept(tmp_path):
    d, _ = make_survey(tmp_path, n=60, people=False, rays=200)
    _survey_json(d)
    import shutil
    shutil.rmtree(d / "bag")
    cfg = PipelineConfig(cloud_api_url="http://x", site_id="site-test", robot_id="rover-test")
    assert replay.survey_record(d, {}, cfg)["recording_kept"] is False


# --- the CLI -------------------------------------------------------------------

@pytest.fixture
def cloud_env(monkeypatch):
    def set_env(fb):
        monkeypatch.setenv("CLOUD_API_URL", fb.url)
        monkeypatch.setenv("SITE_ID", "site-test")
        monkeypatch.setenv("ROBOT_ID", "rover-test")
        monkeypatch.setenv("CLOUD_API_KEY", "")
    return set_env


def test_cli_import(tmp_path):
    d, survey = make_survey(tmp_path, n=300, people=False, rays=500)
    rep = write_replay_bag(tmp_path / "rp_E", survey, first=0, last=299, frame_yaw_deg=0)
    assert main(["replay-files", str(d), "--import", str(rep), "--label", "E stock 1x",
                 "--preset", "stock", "--window", "0,1200", "--rate", "1", "--no-upload"]) == 0
    assert (d / "pipeline/replay/manual-e-stock-1x/take.json").is_file()
    take = json.loads((d / "pipeline/replay/manual-e-stock-1x/take.json").read_text())
    assert (take["preset"], take["window_start_s"], take["window_duration_s"], take["rate"]) == \
        ("stock", 0.0, 1200.0, 1.0)


def test_cli_backfill_uploads_the_original(tmp_path, cloud_env, capsys):
    d, _ = make_survey(tmp_path, n=200, people=False, rays=500)
    _survey_json(d)
    with FakeBackend() as fb:
        cloud_env(fb)
        code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(d)])
    assert code == 0, capsys.readouterr().err
    assert fb.surveys["records"]["srv-test"]["name"] == "Office"
    assert set(fb.surveys["files"][("srv-test", "original")]) == {"paths.json", "segments.json"}
    out = json.loads(capsys.readouterr().out)
    assert out["take_id"] == "original" and out["uploaded"] is True


def test_cli_import_uploads_a_manual_take(tmp_path, cloud_env):
    d, survey = make_survey(tmp_path, n=300, people=False, rays=500)
    rep = write_replay_bag(tmp_path / "rp_A", survey, first=0, last=299, frame_yaw_deg=0)
    with FakeBackend() as fb:
        cloud_env(fb)
        code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(d),
                     "--import", str(rep), "--label", "A"])
    assert code == 0
    assert ("srv-test", "manual-a") in fb.surveys["takes"]
    assert set(fb.surveys["files"][("srv-test", "manual-a")]) == {"paths.json", "segments.json"}


GOOD_RECORD = {"survey_id": "srv-test", "name": "Office", "site_id": "site-test",
               "robot_id": "rover-test", "started_at": "2026-11-19T01:02:03+00:00",
               "stopped_at": "2026-11-19T01:08:03+00:00", "duration_s": 360.0, "floor_index": 1,
               "map_id": "map-office", "cameras": "front", "recording_kept": True}


def test_cli_import_keeps_the_backends_record(tmp_path, cloud_env):
    """No survey.json here, so this directory's record would be guesses: the
    import must not replace the good record the pipeline already sent."""
    d, survey = make_survey(tmp_path, n=300, people=False, rays=500)
    rep = write_replay_bag(tmp_path / "rp_K", survey, first=0, last=299)
    with FakeBackend() as fb:
        fb.surveys["records"]["srv-test"] = dict(GOOD_RECORD)
        cloud_env(fb)
        code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(d),
                     "--import", str(rep), "--label", "K"])
    assert code == 0
    assert fb.surveys["records"]["srv-test"] == GOOD_RECORD
    assert ("PUT", "/surveys/srv-test") not in fb.requests
    assert set(fb.surveys["files"][("srv-test", "manual-k")]) == {"paths.json", "segments.json"}


def test_cli_import_makes_the_record_when_there_is_none(tmp_path, cloud_env):
    d, survey = make_survey(tmp_path, n=300, people=False, rays=500)
    _survey_json(d)
    rep = write_replay_bag(tmp_path / "rp_N", survey, first=0, last=299)
    with FakeBackend() as fb:
        cloud_env(fb)
        code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(d),
                     "--import", str(rep), "--label", "N"])
    assert code == 0
    # Built from survey.json, as a backfill builds it.
    assert fb.surveys["records"]["srv-test"] == GOOD_RECORD
    puts = [p for m, p in fb.requests if m == "PUT"]
    assert puts[:3] == ["/surveys/srv-test/takes/manual-n", "/surveys/srv-test",
                        "/surveys/srv-test/takes/manual-n"]


@pytest.mark.parametrize("error", READER_ERRORS, ids=lambda e: type(e).__name__)
@pytest.mark.parametrize("imported", [False, True], ids=["backfill", "import"])
def test_cli_on_a_reader_that_raises_says_failed(tmp_path, monkeypatch, capsys, error, imported):
    d, survey = make_survey(tmp_path, n=60, people=False, rays=200)
    extra = []
    if imported:
        rep = write_replay_bag(tmp_path / "rp_R", survey, first=0, last=59)
        extra = ["--import", str(rep), "--label", "R"]
    monkeypatch.setattr(replay, "_read_bag", _raising_reader(error))
    code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(d), "--no-upload"]
                + extra)
    err = capsys.readouterr().err
    assert code == 1
    assert err.startswith("FAILED: ") and "Traceback" not in err


def test_cli_failure_says_failed(tmp_path, capsys):
    code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(tmp_path / "nope"),
                 "--no-upload"])
    assert code == 1
    assert capsys.readouterr().err.startswith("FAILED: ")


@pytest.mark.parametrize("window", ["x", "1,2,3", "-1,5", "0,0"])
def test_cli_refuses_a_bad_window(tmp_path, window, capsys):
    d, survey = make_survey(tmp_path, n=60, people=False, rays=200)
    rep = write_replay_bag(tmp_path / "rp_W", survey, first=0, last=59)
    code = main(["--env-file", str(tmp_path / "none.env"), "replay-files", str(d),
                 "--import", str(rep), "--label", "W", "--window=" + window, "--no-upload"])
    assert code == 1
    assert "FAILED: " in capsys.readouterr().err
