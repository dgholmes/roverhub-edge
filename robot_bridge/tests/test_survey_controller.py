"""survey_controller.py: START_SURVEY / STOP_SURVEY / FIND_MOVING with fakes.

The scripts, the nav stack's yield, the live-map child and the pipeline are
all fakes here; the real scripts are checked in nav_stack/tests
(test_survey_cameras.py, test_survey_scripts.py) and nav_service.sh's yield in
test_nav_service_yield.py. Every status and map frame published is checked
against shared/schemas/survey.py.
"""
import asyncio
import json
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

import survey_controller as sc
from shared.schemas import survey as schema


class FakeRunner:
    def __init__(self, start_error=None, stop_problem=None, start_delay=0.0):
        self.starts = []
        self.stops = []
        self.start_error = start_error
        self.stop_problem = stop_problem
        self.start_delay = start_delay
        self.started = asyncio.Event()

    async def start(self, stamp, cameras, survey_dir):
        self.starts.append((stamp, cameras, Path(survey_dir)))
        self.started.set()
        if self.start_delay:
            await asyncio.sleep(self.start_delay)
        if self.start_error:
            raise sc.SurveyFailed(self.start_error)
        (Path(survey_dir) / "bag").mkdir(parents=True, exist_ok=True)
        (Path(survey_dir) / "bag" / "room_0.mcap").write_bytes(b"x" * 2_000_000)

    async def stop(self, stamp, save):
        self.stops.append((stamp, save))
        return self.stop_problem if save else None

    def logs_into(self, dest):
        Path(dest).mkdir(parents=True, exist_ok=True)


class FakeProc:
    """A live-map child that says what it is told to."""

    def __init__(self):
        self.stdout = asyncio.StreamReader()
        self.stdin = SimpleNamespace(close=self._eof)
        self.returncode = None
        self.terminated = False

    def say(self, obj):
        self.stdout.feed_data((json.dumps(obj) + "\n").encode())

    def _eof(self):
        self.stdout.feed_eof()
        self.returncode = 0

    async def wait(self):
        return self.returncode

    def terminate(self):
        self.terminated = True

    def kill(self):
        self.returncode = -9


class FakePipeline:
    def __init__(self, result=None, error=None, raises=None):
        self.calls = []
        self.found = []
        self.result = result or SimpleNamespace(map_id="map-draft-1", moved_spots=4, error=error)
        self.raises = raises
        self.release = asyncio.Event()
        self.release.set()

    async def process_survey(self, survey_dir, params, report):
        self.calls.append((Path(survey_dir), params))
        report("Finding what moved", 0.3)
        await self.release.wait()
        # from another thread, as a child-process reader might
        t = threading.Thread(target=report, args=("Uploading the draft map", 0.8))
        t.start()
        t.join()
        await asyncio.sleep(0)
        if self.raises:
            raise self.raises
        return self.result

    async def find_moving(self, params, report):
        self.found.append(params)
        report("Finding what moved", 0.5)
        return SimpleNamespace(map_id=params.map_id, moved_spots=7, error=None)

    def state_for_stage(self, stage):
        return "uploading" if stage.startswith("Uploading") else "processing"


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


@pytest.fixture
def rig(tmp_path):
    def make(runner=None, pipeline="default", holders=None, free_gb=50.0, spawn=True, **kw):
        published, frames, procs = [], [], []
        runner = runner or FakeRunner()
        pipeline = FakePipeline() if pipeline == "default" else pipeline
        holders = holders if holders is not None else []
        clock = Clock()

        async def spawner():
            proc = FakeProc()
            procs.append(proc)
            return proc

        controller = sc.SurveyController(
            schema=schema, robot_id="robot-x", site_id="site-x", runner=runner,
            nav_pause=sc.NavPause(tmp_path / "state" / "nav.pause", boot_id=lambda: "boot-1"),
            survey_root=tmp_path / "surveys", state_file=tmp_path / "state" / "survey-active.json",
            publish_status=published.append, publish_map=frames.append,
            map_spawner=spawner if spawn else None, pipeline=pipeline,
            lidar_processes=lambda: list(holders), disk_free_gb=lambda _p: free_gb,
            poll_s=0.01, clock=clock, **kw)
        return SimpleNamespace(c=controller, published=published, frames=frames, procs=procs,
                               runner=runner, pipeline=pipeline, holders=holders, clock=clock,
                               pause=tmp_path / "state" / "nav.pause",
                               state_file=tmp_path / "state" / "survey-active.json",
                               root=tmp_path / "surveys")
    return make


def start_params(**kw):
    return schema.StartSurveyParams(**{"survey_id": "sv-1", "name": "Office", **kw})


async def settle(c, *states, timeout=2.0):
    async def wait():
        while c.state not in states:
            await asyncio.sleep(0.005)
    await asyncio.wait_for(wait(), timeout)


def states(published):
    out = []
    for s in published:
        assert isinstance(s, schema.SurveyStatus)
        schema.SurveyStatus.model_validate_json(s.model_dump_json())
        if not out or out[-1] != s.state:
            out.append(s.state)
    return out


# ---- starting -------------------------------------------------------------------------

async def test_start_lends_the_lidar_then_records_with_cameras_off_by_default(rig):
    r = rig(holders=["livox_ros_drive", "amcl"])
    await r.c.start(start_params(), "operator-1")
    assert r.c.state == "starting" and r.c.lidar_held
    # the pause file is written at once, with this boot's id
    await asyncio.sleep(0.05)
    assert "boot_id=boot-1" in r.pause.read_text()
    assert r.runner.starts == []          # the nav stack's driver still has the lidar
    r.holders.clear()                     # nav_service.sh let go
    await settle(r.c, "recording")
    stamp, cameras, sdir = r.runner.starts[0]
    assert cameras == "off" and sdir == r.root / "sv-1"
    assert stamp.endswith("_sv-1")
    record = json.loads((sdir / "survey.json").read_text())
    assert record["survey_id"] == "sv-1" and record["cameras"] == "off" and record["site_id"] == "site-x"
    assert json.loads(r.state_file.read_text())["state"] == "recording"
    assert states(r.published) == ["starting", "recording"]
    assert r.published[-1].started_at is not None
    assert len(r.procs) == 1


async def test_survey_json_records_the_floor_shape(rig):
    r = rig()
    await r.c.start(start_params(floor_shape="flat"), "operator-1")
    await settle(r.c, "recording")
    record = json.loads((r.root / "sv-1" / "survey.json").read_text())
    assert record["floor_shape"] == "flat"


async def test_recording_tells_main_so_the_saved_position_is_cleared(rig):
    r = rig()
    heard = []
    r.c.on_recording = heard.append
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert heard == ["sv-1"]
    # a hook that fails never fails the survey
    r2 = rig()
    (r2.root).mkdir(parents=True, exist_ok=True)

    def broken(_sid):
        raise RuntimeError("disk")
    r2.c.on_recording = broken
    await r2.c.start(start_params(survey_id="sv-2"))
    await settle(r2.c, "recording")


async def test_a_start_that_fails_does_not_clear_the_saved_position(rig):
    r = rig(runner=FakeRunner(start_error="no lidar"))
    heard = []
    r.c.on_recording = heard.append
    await r.c.start(start_params())
    await settle(r.c, "failed")
    assert heard == []


@pytest.mark.parametrize("cameras", ["front", "front+depth"])
async def test_cameras_follow_the_start_params(rig, cameras):
    r = rig()
    await r.c.start(start_params(cameras=cameras))
    await settle(r.c, "recording")
    assert r.runner.starts[0][1] == cameras
    assert r.published[-1].cameras == cameras


async def test_the_nav_stack_not_letting_go_fails_the_start_and_gives_nav_back(rig):
    r = rig(holders=["livox_ros_drive"], yield_timeout_s=5.0)
    await r.c.start(start_params())
    await asyncio.sleep(0.05)
    r.clock.t += 6.0
    await settle(r.c, "failed")
    assert "nav_down.sh" in r.c.status.error
    assert not r.pause.exists() and not r.state_file.exists()
    assert r.runner.starts == []
    assert not (r.root / "sv-1").exists()


async def test_a_start_that_fails_cleans_up_and_says_why(rig):
    r = rig(runner=FakeRunner(start_error="the survey could not start: FAILED: no /livox/lidar after 20 s"))
    await r.c.start(start_params())
    await settle(r.c, "failed")
    assert "no /livox/lidar" in r.c.status.error
    assert r.runner.stops == [(r.runner.starts[0][0], False)]
    assert not r.pause.exists() and not r.state_file.exists()
    assert not r.c.lidar_held


async def test_stop_while_starting_ends_it_without_a_recording(rig):
    r = rig(runner=FakeRunner(start_delay=5.0))
    await r.c.start(start_params())
    await asyncio.wait_for(r.runner.started.wait(), 1.0)
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "discarded")
    assert r.runner.stops and r.runner.stops[-1][1] is False
    assert not r.pause.exists() and not (r.root / "sv-1").exists()


# ---- refusals ----------------------------------------------------------------------------

async def test_a_second_survey_is_refused_and_the_same_start_again_is_a_no_op(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.start(start_params())                       # a repeat: nothing new
    assert len(r.runner.starts) == 1
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-2"))
    assert err.value.code == "REJECTED_SURVEY_BUSY"


async def test_a_used_or_odd_survey_id_and_a_full_disk_are_refused(rig, tmp_path):
    r = rig(free_gb=1.0)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params())
    assert err.value.code == "REJECTED_DISK_FULL"
    r = rig()
    (r.root / "sv-1").mkdir(parents=True)
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params())
    assert err.value.code == "REJECTED_SURVEY_EXISTS"
    for bad in ("../etc", "a/b", ".hidden", "a..b"):
        with pytest.raises(sc.SurveyRejected) as err:
            await r.c.start(start_params(survey_id=bad))
        assert err.value.code == "REJECTED_INVALID_PARAMS"
    assert r.published == [] and not r.pause.exists()


async def test_stop_for_another_survey_is_refused_and_a_late_stop_is_a_no_op(rig):
    r = rig()
    await r.c.stop(schema.StopSurveyParams(survey_id="nothing"))   # idle: no-op
    await r.c.start(start_params())
    await settle(r.c, "recording")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.stop(schema.StopSurveyParams(survey_id="sv-other"))
    assert err.value.code == "REJECTED_SURVEY_BUSY"


# ---- stopping ---------------------------------------------------------------------------

async def test_stop_and_save_runs_the_pipeline_and_ends_done(rig):
    r = rig()
    await r.c.start(start_params(name="Ward 3", floor_index=2))
    await settle(r.c, "recording")
    r.pipeline.release.clear()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=True), "operator-1")
    await settle(r.c, "processing")
    # the recorders are stopped with a save, and nav gets the lidar back
    # before the (long) processing
    assert r.runner.stops == [(r.runner.starts[0][0], True)]
    assert not r.pause.exists() and not r.c.lidar_held
    assert r.c.status.stage == "Finding what moved"
    r.pipeline.release.set()
    await settle(r.c, "done")
    assert r.c.status.map_id == "map-draft-1" and r.c.status.moved_spots == 4
    assert r.c.status.progress == 1.0
    assert states(r.published) == ["starting", "recording", "saving", "processing", "uploading", "done"]
    sdir, params = r.pipeline.calls[0]
    assert sdir == r.root / "sv-1" and params.floor_index == 2
    record = json.loads((sdir / "survey.json").read_text())
    assert record["stopped_at"] and record["name"] == "Ward 3"
    assert not r.state_file.exists()
    assert r.procs[0].returncode == 0             # the live map child was ended


async def test_discard_deletes_the_recording(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert (r.root / "sv-1" / "bag").exists()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=False))
    await settle(r.c, "discarded")
    assert r.runner.stops[-1][1] is False
    assert not (r.root / "sv-1").exists() and not r.pause.exists()
    assert r.pipeline.calls == []


async def test_a_map_that_was_not_saved_is_rebuilt_from_the_recording(rig):
    # The live map is the fallback; the rebuild needs only the recording.
    r = rig(runner=FakeRunner(stop_problem=sc.NO_LIVE_MAP))
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "done")
    assert len(r.pipeline.calls) == 1
    assert (r.root / "sv-1" / "bag").exists() and not r.pause.exists()


async def test_a_map_not_saved_with_the_rebuild_switched_off_fails_and_keeps_the_recording(rig):
    r = rig(runner=FakeRunner(stop_problem=sc.NO_LIVE_MAP))
    await r.c.start(start_params(rebuild=False))
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "failed")
    assert "did not save the map" in r.c.status.error and "kept" in r.c.status.error
    assert (r.root / "sv-1" / "bag").exists() and not r.pause.exists()
    assert r.pipeline.calls == []


async def test_a_map_not_saved_on_a_device_with_the_rebuild_off_fails(rig, monkeypatch):
    monkeypatch.setenv("SURVEY_REBUILD", "0")
    r = rig(runner=FakeRunner(stop_problem=sc.NO_LIVE_MAP))
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "failed")
    assert r.pipeline.calls == []
    assert sc._rebuild_wanted(start_params(rebuild=True)) is True      # the survey's own switch wins


async def test_recorders_that_would_not_stop_still_fail_the_survey(rig):
    r = rig(runner=FakeRunner(stop_problem="stopping the recorders failed: boom"))
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "failed")
    assert r.pipeline.calls == []


async def test_no_pipeline_on_the_device_fails_but_keeps_everything(rig):
    r = rig(pipeline=None)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "failed")
    assert "not installed" in r.c.status.error
    assert (r.root / "sv-1" / "bag").exists()


@pytest.mark.parametrize("pipeline", [
    FakePipeline(error="the server refused the upload"),
    FakePipeline(raises=RuntimeError("child died")),
])
async def test_a_pipeline_failure_is_reported(rig, pipeline):
    r = rig(pipeline=pipeline)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "failed")
    assert ("refused the upload" in r.c.status.error) or ("child died" in r.c.status.error)


async def test_estop_is_not_a_stop(rig):
    """Nothing in the controller listens for E-Stop: only STOP_SURVEY ends a
    recording (command_sender's E-Stop never calls it; test_command_sender_survey)."""
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert not hasattr(r.c, "on_estop")
    assert r.c.state == "recording"


# ---- the live map and the status --------------------------------------------------------

async def test_map_lines_become_valid_frames_and_stats_reach_the_status(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    proc = r.procs[0]
    proc.say({"map": {"resolution_m": 0.1, "origin_x_m": -1.0, "origin_y_m": 2.0, "width": 1, "height": 1,
                      "cells_png_b64": "iVBORw0KGgo=", "pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.1},
                      "path": [[0.0, 0.0], [0.5, 0.0]]}})
    proc.say({"map": {"resolution_m": 0.1, "origin_x_m": -1.0, "origin_y_m": 2.0, "width": 1, "height": 1,
                      "cells_png_b64": "iVBORw0KGgo=", "pose": None, "path": []}})
    proc.say({"stats": {"lidar_hz": 9.8, "odometry_hz": 10.1, "covered_m2": 42.5, "path_length_m": 12.0,
                        "drift": "watch", "levelled": True, "lidar_height_m": 0.45}})
    proc.say({"error": "scan skipped"})
    for _ in range(50):
        await asyncio.sleep(0.005)
        if len(r.frames) == 2 and r.c.status.covered_m2:
            break
    assert [f.seq for f in r.frames] == [0, 1]
    for f in r.frames:
        assert isinstance(f, schema.SurveyMapFrame) and f.survey_id == "sv-1" and f.robot_id == "robot-x"
    r.clock.t += 12.0
    r.c._tick()
    last = r.published[-1]
    assert (last.covered_m2, last.drift, last.lidar_hz, last.path_length_m) == (42.5, "watch", 9.8, 12.0)
    assert last.elapsed_s == pytest.approx(12.0)
    assert last.bag_mb == pytest.approx(2.0)


async def test_a_bad_stats_line_never_breaks_the_status(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.procs[0].say({"stats": {"lidar_hz": -3, "covered_m2": "lots", "drift": "terrible"}})
    await asyncio.sleep(0.02)
    r.c._tick()
    last = r.published[-1]
    assert last.lidar_hz is None and last.covered_m2 == 0.0 and last.drift == "unknown"


async def _stats(r, body):
    r.procs[0].say({"stats": body})
    for _ in range(50):
        await asyncio.sleep(0.005)
        if r.c.status.health is not None and r.c.status.covered_m2 == body.get("covered_m2", 0.0):
            break


async def test_the_survey_health_reaches_the_status_on_the_surveys_clock_with_words(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    # The child started 2 s into the survey: its 2968 s is the survey's 2970 s.
    r.clock.t += 2972.0
    await _stats(r, {"covered_m2": 5.0, "health_clock_s": 2970.0, "health": {
        "level": "broken", "reason": "tracking_broken", "levelled": True, "legs_checked": True,
        "speed_mps": 41.1, "broke_at_s": 2968.0, "kept_until_s": 2958.0, "slips": 1, "worst_slip_m": 80.0,
        "last_slip_at_s": 2969.0}})
    r.c._tick()
    h = r.published[-1].health
    assert (h.level, h.reason) == ("broken", "tracking_broken")
    assert (h.broke_at_s, h.kept_until_s, h.last_slip_at_s) == (2970.0, 2960.0, 2971.0)
    assert "49:30" in h.message and "49:20" in h.message


async def test_a_broken_survey_stays_broken_when_its_reports_stop(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await _stats(r, {"covered_m2": 1.0, "health_clock_s": 60.0, "health": {
        "level": "broken", "reason": "tracking_broken", "broke_at_s": 50.0, "kept_until_s": 40.0}})
    r.clock.t += sc.HEALTH_STALE_S + 5
    r.c._tick()
    assert r.published[-1].health.level == "broken"


async def test_health_reports_that_stop_read_unknown_never_ok(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await _stats(r, {"covered_m2": 1.0, "health_clock_s": 10.0, "health": {
        "level": "ok", "levelled": True, "legs_checked": True, "slips": 0}})
    r.c._tick()
    assert r.published[-1].health.level == "ok" and r.published[-1].health.message is None
    r.clock.t += sc.HEALTH_STALE_S + 1
    r.c._tick()
    h = r.published[-1].health
    assert (h.level, h.reason) == ("unknown", "stale") and h.message


async def test_a_bad_health_never_costs_the_other_stats(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.procs[0].say({"stats": {"covered_m2": 7.0, "health_clock_s": 1.0, "health": {"level": "grand", "slips": -2}}})
    for _ in range(50):
        await asyncio.sleep(0.005)
        if r.c.status.covered_m2 == 7.0:
            break
    r.c._tick()
    assert r.published[-1].covered_m2 == 7.0 and r.published[-1].health is None


async def test_the_last_health_is_kept_after_stop(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await _stats(r, {"covered_m2": 1.0, "health_clock_s": 10.0, "health": {
        "level": "warning", "reason": "height_drift", "levelled": True, "height_drift_m": 0.8,
        "height_drift_at_s": 9.0}})
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=True))
    await settle(r.c, "done")
    assert r.published[-1].health.reason == "height_drift"


async def test_a_shared_older_than_0056_still_ticks_and_stops_at_the_time_limit(rig):
    # A device whose shared/ has no SurveyHealth and no SurveyStatus.health.
    from types import SimpleNamespace

    from pydantic import create_model
    fields = {k: (f.annotation, f) for k, f in schema.SurveyStatus.model_fields.items() if k != "health"}
    old_status = create_model("SurveyStatus", **fields)
    old = SimpleNamespace(**{k: getattr(schema, k) for k in dir(schema) if not k.startswith("_")})
    del old.SurveyHealth
    old.SurveyStatus = old_status
    r = rig(max_duration_s=600.0)
    r.c._schema = old
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.procs[0].say({"stats": {"covered_m2": 3.0, "health_clock_s": 1.0, "health": {"level": "ok"}}})
    for _ in range(50):
        await asyncio.sleep(0.005)
        if r.c.status.covered_m2 == 3.0:
            break
    r.clock.t += 2.0
    r.c._tick()
    assert r.published[-1].covered_m2 == 3.0 and not hasattr(r.published[-1], "health")
    r.clock.t += 601.0
    r.c._tick()
    await settle(r.c, "done")


async def test_the_survey_records_without_a_live_map_child(rig):
    r = rig(spawn=False)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert r.frames == []


async def test_the_time_limit_stops_and_saves(rig):
    r = rig(max_duration_s=600.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.clock.t += 601.0
    r.c._tick()
    await settle(r.c, "done")
    assert r.runner.stops[0][1] is True


async def test_a_filling_disk_stops_and_saves(rig):
    r = rig(free_gb=50.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.c._disk_free_gb = lambda _p: 0.5
    r.c._tick()
    await settle(r.c, "done")


async def test_run_ticks_once_a_second_until_stopped(rig, monkeypatch):
    monkeypatch.setattr(sc, "STATUS_EVERY_S", 0.01)
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    before = len(r.published)
    stop = asyncio.Event()
    task = asyncio.ensure_future(r.c.run(stop))
    await asyncio.sleep(0.05)
    stop.set()
    await asyncio.wait_for(task, 1.0)
    assert len(r.published) > before


# ---- a restart mid-survey, and shutdown -------------------------------------------------

async def test_a_restarted_bridge_ends_the_survey_it_finds_and_gives_nav_back(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    stamp = r.runner.starts[0][0]
    assert r.pause.exists() and r.state_file.exists()
    # the process dies here; a new bridge starts on the same files
    r2 = rig()
    await r2.c.recover()
    assert r2.runner.stops == [(stamp, False)]
    assert not r2.pause.exists() and not r2.state_file.exists()
    status = r2.published[-1]
    assert status.state == "failed" and status.survey_id == "sv-1"
    assert "restarted during the survey" in status.error and "kept" in status.error
    assert (r.root / "sv-1" / "bag").exists()
    assert not r2.c.lidar_held


async def test_a_restart_while_processing_does_not_touch_the_recorders(rig):
    r = rig()
    r.state_file.parent.mkdir(parents=True)
    r.state_file.write_text(json.dumps({"survey_id": "sv-9", "stamp": "x_sv-9", "state": "processing"}))
    await r.c.recover()
    assert r.runner.stops == []
    assert "being processed" in r.published[-1].error


async def test_a_restart_while_processing_stops_what_the_rebuild_left_running(rig):
    """The map was being rebuilt from the recording when the bridge died: its
    processes are stopped through the pipeline (by their own pids and node
    name), never the recorders' stop.sh."""
    stopped = []

    class Pipeline(FakePipeline):
        async def stop_rebuild(self, survey_dir):
            stopped.append(Path(survey_dir))
            return [4242]

    r = rig(pipeline=Pipeline())
    r.state_file.parent.mkdir(parents=True)
    r.state_file.write_text(json.dumps({"survey_id": "sv-9", "stamp": "x_sv-9", "state": "processing",
                                        "survey_dir": str(r.root / "sv-9")}))
    await r.c.recover()
    assert stopped == [r.root / "sv-9"] and r.runner.stops == []
    assert r.published[-1].state == "failed" and "being processed" in r.published[-1].error


async def test_a_rebuild_that_cannot_be_stopped_never_stops_the_bridge_starting(rig):
    class Pipeline(FakePipeline):
        async def stop_rebuild(self, survey_dir):
            raise OSError("no /proc")

    r = rig(pipeline=Pipeline())
    r.state_file.parent.mkdir(parents=True)
    r.state_file.write_text(json.dumps({"survey_id": "sv-9", "state": "uploading",
                                        "survey_dir": str(r.root / "sv-9")}))
    await r.c.recover()
    assert r.published[-1].state == "failed" and not r.state_file.exists()


async def test_a_restart_mid_survey_does_not_look_for_a_rebuild(rig):
    stopped = []

    class Pipeline(FakePipeline):
        async def stop_rebuild(self, survey_dir):
            stopped.append(survey_dir)

    r = rig(pipeline=Pipeline())
    r.state_file.parent.mkdir(parents=True)
    r.state_file.write_text(json.dumps({"survey_id": "sv-9", "stamp": "x_sv-9", "state": "recording",
                                        "survey_dir": str(r.root / "sv-9")}))
    await r.c.recover()
    assert stopped == [] and r.runner.stops == [("x_sv-9", False)]


async def test_the_rebuild_stage_and_a_live_map_note_reach_the_status(rig, caplog):
    """The pipeline's own stage words, with the real state_for_stage: the
    rebuild is `processing`; an upload stage carrying the live-map note is
    still `uploading`; the fallback warning is logged."""
    sc.load_survey_pipeline()
    common = pytest.importorskip("survey_pipeline.common", reason="survey_pipeline not on path")
    seen = []

    class Pipeline(FakePipeline):
        async def process_survey(self, survey_dir, params, report):
            report(common.STAGE_REBUILD + " (3 of 22 min)", 0.07)
            seen.append((self_c.state, self_c.status.stage, self_c.status.progress))
            report(common.STAGE_UPLOAD + " (with the live map: the rebuild could not keep up)", 0.8)
            seen.append((self_c.state, self_c.status.stage, self_c.status.progress))
            return SimpleNamespace(map_id="map-draft-1", moved_spots=2, error=None,
                                   warnings=["the map was not rebuilt from the recording (...)"])

        def state_for_stage(self, stage):
            return common.state_for_stage(stage)

    r = rig(pipeline=Pipeline())
    self_c = r.c
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "done")
    assert seen == [("processing", "rebuilding the map from the recording (3 of 22 min)", 0.07),
                    ("uploading", "uploading the map (with the live map: the rebuild could not keep up)",
                     0.8)]
    assert "not rebuilt from the recording" in caplog.text


async def test_a_clean_start_publishes_idle_once_and_removes_a_stray_pause(rig):
    r = rig()
    r.pause.parent.mkdir(parents=True)
    r.pause.write_text("boot_id=old\n")
    await r.c.recover()
    assert not r.pause.exists()
    assert [s.state for s in r.published] == ["idle"]


async def test_an_unreadable_record_is_treated_as_an_interrupted_survey(rig):
    r = rig()
    r.state_file.parent.mkdir(parents=True)
    r.state_file.write_text("{not json")
    await r.c.recover()
    assert r.published[-1].state == "failed" and not r.state_file.exists()


async def test_close_mid_survey_ends_it_and_releases_the_lidar(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.close()
    assert r.c.state == "failed" and "bridge stopped" in r.c.status.error
    assert not r.pause.exists() and not r.state_file.exists()
    assert r.runner.stops[-1][1] is False


async def test_close_while_starting_never_leaves_the_pause(rig):
    r = rig(runner=FakeRunner(start_delay=5.0))
    await r.c.start(start_params())
    await asyncio.wait_for(r.runner.started.wait(), 1.0)
    await r.c.close()
    assert not r.pause.exists() and not r.c.lidar_held


async def test_close_when_idle_does_nothing(rig):
    r = rig()
    await r.c.close()
    assert r.published == []


# ---- FIND_MOVING ----------------------------------------------------------------------------

async def test_find_moving_on_a_kept_survey(rig):
    r = rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "done")
    params = schema.FindMovingParams(survey_id="sv-1", map_id="map-draft-1", sensitivity=0.8)
    published_before = len(r.published)
    result = await r.c.find_moving(params, "operator-1")
    assert result == {"survey_id": "sv-1", "map_id": "map-draft-1", "moved_spots": 7}
    assert r.c.state == "done"
    assert [s.state for s in r.published[published_before:]][0] == "processing"
    assert all(s.survey_id == "sv-1" for s in r.published[published_before:])
    assert r.pipeline.found == [params]
    assert r.c.status.moved_spots == 7 and r.c.status.map_id == "map-draft-1"
    assert r.c.status.name == "Office"


async def test_a_failed_search_is_the_acks_error(rig):
    r = rig()
    (r.root / "sv-1").mkdir(parents=True)
    (r.root / "sv-1" / "survey.json").write_text("{}")

    async def failing(params, report):
        return SimpleNamespace(map_id=None, moved_spots=None, error="no counts and no bag")
    r.pipeline.find_moving = failing
    result = await r.c.find_moving(schema.FindMovingParams(survey_id="sv-1", map_id="m"))
    assert result == {"survey_id": "sv-1", "error": "no counts and no bag"}
    assert r.c.state == "failed" and r.c.status.error == "no counts and no bag"


async def test_find_moving_refusals(rig):
    r = rig(pipeline=None)
    params = schema.FindMovingParams(survey_id="sv-1", map_id="m")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.find_moving(params)
    assert err.value.code == "REJECTED_PIPELINE_UNAVAILABLE"
    r = rig()
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.find_moving(params)
    assert err.value.code == "REJECTED_SURVEY_NOT_FOUND"
    await r.c.start(start_params(survey_id="sv-2"))
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.find_moving(params)
    assert err.value.code == "REJECTED_SURVEY_BUSY"


# ---- the pause file ------------------------------------------------------------------------

def test_the_pause_file_carries_this_boot(tmp_path):
    pause = sc.NavPause(tmp_path / "a" / "nav.pause", boot_id=lambda: "1234")
    assert not pause.engaged
    pause.engage("sv-1")
    text = pause.path.read_text()
    assert text.splitlines()[0] == "boot_id=1234" and "survey_id=sv-1" in text
    pause.release()
    pause.release()
    assert not pause.engaged


def test_lidar_held_and_busy_states():
    assert sc.LIDAR_HELD_STATES == {"starting", "recording", "saving"}
    assert sc.BUSY_STATES - sc.LIDAR_HELD_STATES == {"processing", "uploading"}
    assert set(sc.BUSY_STATES) | {"idle", "done", "failed", "discarded"} == set(schema.SurveyState.__args__)


def test_survey_ids_follow_the_pipelines_rule():
    sc.load_survey_pipeline()   # puts roverhub-edge on the path
    pipeline_config = pytest.importorskip("survey_pipeline.config", reason="survey_pipeline not on path")
    for sid in ("sv-1", "A.b_c-9", "x" * 64, "../x", ".a", "a/b", "", "x" * 65):
        assert sc.plain_survey_id(sid) == (bool(pipeline_config.SURVEY_ID_RE.fullmatch(sid)) and ".." not in sid)


# ---- the live-map child's DDS settings (2026-11-19) -----------------------------------------

def test_the_map_child_gets_the_robot_link_dds_config_like_env_sh(tmp_path):
    from survey_controller import SURVEY_DDS_FILES, survey_dds_uri

    # The same two places, in the same order, as scripts/survey/env.sh.
    env_sh = (Path(__file__).resolve().parents[2] / "scripts" / "survey" / "env.sh").read_text(
        encoding="utf-8")
    assert env_sh.index('"$HOME/.config/roverhub/cyclonedds.xml"') < env_sh.index("/etc/roverhub/cyclonedds.xml")
    assert SURVEY_DDS_FILES == ("~/.config/roverhub/cyclonedds.xml", "/etc/roverhub/cyclonedds.xml")

    missing, present = tmp_path / "missing.xml", tmp_path / "cyclonedds.xml"
    present.write_text("<CycloneDDS/>", encoding="utf-8")
    assert survey_dds_uri((str(missing), str(present))) == f"file://{present}"
    assert survey_dds_uri((str(missing),)) is None


# ---- AI detection is held off for the whole survey ------------------------------------
# (perception/detection_switch.py reads the hold; FAST-LIO2 needs the memory)

def detection_hold(tmp_path):
    return sc.NavPause(tmp_path / "state" / "detection.pause", boot_id=lambda: "boot-1")


async def test_detection_is_held_off_from_start_to_done_processing_included(rig, tmp_path):
    hold = detection_hold(tmp_path)
    r = rig(detection_pause=hold)
    await r.c.start(start_params())
    # at once, with this boot's id: perception has ~20 s before FAST-LIO2 starts
    assert hold.engaged and hold.path.read_text().splitlines()[0] == "boot_id=boot-1"
    await settle(r.c, "recording")
    assert hold.engaged
    r.pipeline.release.clear()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=True))
    await settle(r.c, "processing")
    # nav has the lidar back, but the rebuild runs FAST-LIO2 again: still off
    assert not r.pause.exists() and hold.engaged
    r.pipeline.release.set()
    await settle(r.c, "done")
    assert not hold.engaged


async def test_a_discarded_or_failed_survey_gives_detection_back(rig, tmp_path):
    hold = detection_hold(tmp_path)
    r = rig(detection_pause=hold)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=False))
    await settle(r.c, "discarded")
    assert not hold.engaged
    r2 = rig(runner=FakeRunner(start_error="no lidar"), detection_pause=hold)
    await r2.c.start(start_params(survey_id="sv-2"))
    await settle(r2.c, "failed")
    assert not hold.engaged


async def test_processing_a_kept_survey_again_holds_detection_only_while_it_runs(rig, tmp_path):
    hold = detection_hold(tmp_path)
    r = rig(detection_pause=hold)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "done")
    held = []
    publish = r.c._publish_status
    r.c._publish_status = lambda status: (held.append((status.state, hold.engaged)), publish(status))
    await r.c.find_moving(schema.FindMovingParams(survey_id="sv-1", map_id="map-draft-1", sensitivity=0.8))
    assert ("processing", True) in held
    assert r.c.state == "done" and not hold.engaged


async def test_a_restarted_bridge_gives_detection_back(rig, tmp_path):
    hold = detection_hold(tmp_path)
    r = rig(detection_pause=hold)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert hold.engaged
    # the process dies here; a new bridge starts on the same files
    r2 = rig(detection_pause=hold)
    await r2.c.recover()
    assert r2.published[-1].state == "failed" and not hold.engaged
    # and a hold with no survey behind it is removed at a clean start
    hold.engage("stray")
    r3 = rig(detection_pause=hold)
    r3.state_file.unlink(missing_ok=True)
    await r3.c.recover()
    assert r3.published[-1].state == "idle" and not hold.engaged


async def test_close_mid_survey_gives_detection_back(rig, tmp_path):
    hold = detection_hold(tmp_path)
    r = rig(detection_pause=hold)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.close()
    assert r.c.state == "failed" and not hold.engaged


async def test_a_hold_that_cannot_be_written_never_fails_the_survey(rig, tmp_path, caplog):
    blocked = tmp_path / "state" / "detection.pause"
    blocked.mkdir(parents=True)                    # a directory where the file should go
    r = rig(detection_pause=sc.NavPause(blocked, boot_id=lambda: "boot-1"))
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert "detection" in caplog.text
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=False))
    await settle(r.c, "discarded")


def test_detection_is_held_in_every_busy_state():
    assert sc.DETECTION_HELD_STATES == sc.BUSY_STATES


# ---- the live map child's line reader (2026-12-15) -----------------------------------
#
# On rover-jetson on 2026-12-15 the live map stopped 30-odd minutes into a
# survey and never came back: once the map outgrew 64 KiB, its line was longer
# than asyncio's default StreamReader limit, readline() raised, and the reader
# task ended without a word -- taking every later map AND stats line with it.

import sys  # noqa: E402

_CHILD = (
    "import json, sys\n"
    "def out(o):\n"
    "    sys.stdout.write(json.dumps(o) + '\\n'); sys.stdout.flush()\n"
    "out({'stats': {'covered_m2': 1.0}})\n"
    "out({'map': {'cells_png_b64': 'A' * int(sys.argv[1])}})\n"
    "out({'stats': {'covered_m2': 2.0}})\n"
    "sys.stdin.read()\n"
)


async def _read_child(spawn):
    maps, stats = [], []
    child = sc.MapChild(spawn, maps.append, stats.append)
    await child.start()
    for _ in range(200):
        if len(stats) >= 2:
            break
        await asyncio.sleep(0.02)
    await child.close()
    return maps, stats


async def test_the_real_spawner_reads_the_largest_frame_the_schema_allows(monkeypatch):
    real_exec = asyncio.create_subprocess_exec
    size = schema.MAX_SURVEY_MAP_PNG_B64

    async def exec_child(*args, **kwargs):
        # The spawner's own keyword arguments (the limit among them), the
        # test's child in place of survey_map.py.
        return await real_exec(sys.executable, "-c", _CHILD, str(size), **kwargs)

    monkeypatch.setattr(asyncio, "create_subprocess_exec", exec_child)
    maps, stats = await _read_child(sc.spawn_map_child(sys.executable))
    assert [len(m["cells_png_b64"]) for m in maps] == [size]
    assert [s["covered_m2"] for s in stats] == [1.0, 2.0]


async def test_a_line_over_the_limit_is_skipped_and_the_reader_keeps_going(caplog):
    async def spawn():
        return await asyncio.create_subprocess_exec(
            sys.executable, "-c", _CHILD, "70000",
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, limit=2 ** 16)

    maps, stats = await _read_child(spawn)
    assert maps == []
    assert [s["covered_m2"] for s in stats] == [1.0, 2.0]
    assert "longer than" in caplog.text
