"""The replay stage when the map was made from the rebuild (map ready checklist,
ruling on Task 0): the live take stays "original", and the rebuild's path is
uploaded beside it as a "rerun-<stamp>" take that the survey's record names as
the map's take (SurveyRecord.map_take_id, 0.0.29), so the console's verdict
judges the path the map was made from."""
from __future__ import annotations

import json
import re

from bagkit import write_pcd, write_replay_bag
from fake_backend import FakeBackend

from survey_pipeline import replay, sources
from survey_pipeline.pipeline import run_process

PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}
TAKE_ID_RE = re.compile(r"^(original|rerun-[0-9]{8}T[0-9]{6}Z|manual-[a-z0-9-]{1,40})\Z")
STARTED = "2026-11-20T14:00:00+09:00"
TAKE_ID = "rerun-20261120T050000Z"


def rebuilt(sdir, synthetic, rate=0.5, started_at=STARTED):
    """What rebuild.py leaves when its rebuild kept up: map.pcd, the /Odometry
    bag (the clean path: a re-run that does not run away) and rebuild.json."""
    folder = sources.rebuild_dir(sdir)
    folder.mkdir(parents=True, exist_ok=True)
    write_pcd(folder / "map.pcd", synthetic.map_cloud(3))
    write_replay_bag(folder / "odometry", synthetic, first=0, last=len(synthetic.clean_poses) - 1)
    sources.write_record(sdir, {"survey_id": "srv-test", "used": "rebuild", "map": "map.pcd",
                                "odometry": "odometry", "rate": rate, "kept_up": True,
                                "poses": len(synthetic.clean_poses), "scans": len(synthetic.clean_poses),
                                "started_at": started_at, "finished_at": "2026-11-20T05:20:00+00:00",
                                "why": "FAST-LIO2 replaying the recording kept up", "warning": None,
                                "note": None})


def survey_puts(fb):
    return [path for method, path in fb.requests if method == "PUT" and path.startswith("/surveys/")]


def test_rebuilt_survey_uploads_a_rerun_take_and_names_it_the_map_take(survey_root, recorded, config_for):
    sdir, synthetic = survey_root / "srv-test", recorded[1]
    rebuilt(sdir, synthetic)
    with FakeBackend() as fb:
        result = run_process(sdir, dict(PARAMS), config_for(fb.url))
    assert result.error is None, result.error
    assert result.details["map_source"]["source"] == "rebuild"
    assert not any("survey replay" in w or "rebuilt path" in w for w in result.warnings), result.warnings
    takes = fb.surveys["takes"]
    assert set(takes) == {("srv-test", "original"), ("srv-test", TAKE_ID)}
    take = takes[("srv-test", TAKE_ID)]
    assert TAKE_ID_RE.match(take["take_id"])
    assert take["source"] == "replay" and take["rate"] == 0.5 and take["preset"] is None
    assert take["label"] == "Rebuilt from the recording"
    assert take["window_start_s"] == 0.0 and take["window_duration_s"] is None
    # placed like an import: in the original take's frame, judged against the same legs
    assert take["fit"] in ("original", "legs") and take["has_legs"] is True
    assert take["kept_up"] is True
    assert set(fb.surveys["files"][("srv-test", TAKE_ID)]) == {"paths.json", "segments.json"}
    assert takes[("srv-test", "original")]["source"] == "live"
    # The record names the rebuild's take, and is PUT so only once the take exists.
    record = fb.surveys["records"]["srv-test"]
    assert record["map_take_id"] == TAKE_ID
    puts = survey_puts(fb)
    last_record = len(puts) - 1 - puts[::-1].index("/surveys/srv-test")
    assert puts.index("/surveys/srv-test/takes/" + TAKE_ID) < last_record
    assert puts.index("/surveys/srv-test/takes/{}/files/segments.json".format(TAKE_ID)) < last_record
    # kept on the device for a backfill, like the original
    on_disk = json.loads((sdir / "pipeline" / "replay" / TAKE_ID / "take.json").read_text())
    assert on_disk["take_id"] == TAKE_ID


def test_the_rebuilt_take_follows_the_clean_path_where_the_live_one_ran_away(tmp_path, config_for):
    from bagkit import make_survey
    sdir, synthetic = make_survey(tmp_path, n=400, people=False, rays=500, runaway_from=250)
    rebuilt(sdir, synthetic, rate=1.0)
    with FakeBackend() as fb:
        result = run_process(sdir, dict(PARAMS), config_for(fb.url, survey_root=tmp_path))
    assert result.error is None, result.error
    takes = fb.surveys["takes"]
    assert takes[("srv-test", "original")]["first_bad_s"] is not None
    assert takes[("srv-test", TAKE_ID)]["first_bad_s"] is None
    assert takes[("srv-test", TAKE_ID)]["rate"] == 1.0
    assert fb.surveys["records"]["srv-test"]["map_take_id"] == TAKE_ID


def test_a_live_survey_names_no_map_take(survey_root, config_for):
    with FakeBackend() as fb:
        result = run_process(survey_root / "srv-test", dict(PARAMS), config_for(fb.url))
    assert result.error is None, result.error
    assert set(fb.surveys["takes"]) == {("srv-test", "original")}
    assert "map_take_id" not in fb.surveys["records"]["srv-test"]


def test_a_rerun_take_that_cannot_be_built_is_only_a_warning(survey_root, recorded, config_for, monkeypatch):
    sdir, synthetic = survey_root / "srv-test", recorded[1]
    rebuilt(sdir, synthetic)

    def broken(*args, **kwargs):
        raise ValueError("the rebuild's recording has fewer than 2 poses")
    monkeypatch.setattr(replay, "rebuild_take", broken)
    with FakeBackend() as fb:
        result = run_process(sdir, dict(PARAMS), config_for(fb.url))
    assert result.error is None and result.map_id
    (warning,) = [w for w in result.warnings if "rebuilt path" in w]
    assert "fewer than 2 poses" in warning
    # the original is there, and the record does not name a take that is not
    assert set(fb.surveys["takes"]) == {("srv-test", "original")}
    assert "map_take_id" not in fb.surveys["records"]["srv-test"]


def test_a_rebuild_with_an_odd_rate_still_makes_its_take(survey_root, recorded, config_for):
    sdir, synthetic = survey_root / "srv-test", recorded[1]
    rebuilt(sdir, synthetic, rate=4.0)                 # outside ReplayTake's 0.1..2.0
    with FakeBackend() as fb:
        result = run_process(sdir, dict(PARAMS), config_for(fb.url))
    assert result.error is None, result.error
    take = fb.surveys["takes"][("srv-test", TAKE_ID)]
    assert take["rate"] is None and any("rate" in w for w in take["warnings"])


def test_the_rerun_take_id_is_the_rebuilds_start_in_utc():
    assert replay.rerun_take_id(STARTED, lambda: "unused") == TAKE_ID
    assert replay.rerun_take_id("2026-11-20T05:00:00.123456+00:00", lambda: "x") == TAKE_ID
    assert replay.rerun_take_id(None, lambda: "2026-11-21T01:02:03+00:00") == "rerun-20261121T010203Z"
    assert replay.rerun_take_id("not a time", lambda: "2026-11-21T01:02:03+00:00") == "rerun-20261121T010203Z"
    assert TAKE_ID_RE.match(replay.rerun_take_id("2026-11-20T05:00:00", lambda: "x"))
