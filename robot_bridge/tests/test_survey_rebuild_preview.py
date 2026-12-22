"""The rebuild's preview map and numbers (0.0.53): survey_controller.RebuildPreview.

On 2026-12-15 an operator surveyed for 60 min and then waited two hours for the
rebuild with nothing to look at. Now, while the map is rebuilt from the
recording, the bridge watches the replay with survey_map.py --rebuild (in the
rebuild's domain, niced), publishes its frames as source "rebuild", and keeps
SurveyStatus.rebuild: poses against the scans played, then each attempt's
exact numbers, then which map was used. A pipeline here stands in for
survey_pipeline and drives the watch the way rebuild.py does.
"""
import asyncio
import os
import sys
from types import SimpleNamespace

import pytest

import survey_controller as sc
from shared.schemas import survey as schema
from tests import test_survey_controller as tsc
from tests.test_survey_controller import FakeProc, settle, start_params, states



@pytest.fixture
def base_rig(tmp_path):
    """test_survey_controller's rig, under a name of this module's own."""
    return tsc.rig.__wrapped__(tmp_path)

DOMAIN = 78
INFO = {"attempt": 1, "rate": 1.0, "scans": 36141, "bag_seconds": 3614.1, "domain_id": DOMAIN,
        "kept_up_ratio": 0.99, "preview": True}


class WatchingPipeline:
    """process_survey(**kw) that hands the test its rebuild_watch and waits
    while the test drives it; then returns a draft map."""

    rebuild_domain_id = DOMAIN

    def __init__(self):
        self.watch = None
        self.ready = asyncio.Event()
        self.release = asyncio.Event()

    async def process_survey(self, survey_dir, params, report, **kw):
        self.watch = kw.get("rebuild_watch")
        report("rebuilding the map from the recording (0 of 60 min)", 0.0)
        self.ready.set()
        await self.release.wait()
        report("levelling and checking the map in the cloud", 0.8)
        return SimpleNamespace(map_id="map-draft-1", moved_spots=0, error=None)

    def state_for_stage(self, stage):
        return "uploading" if stage.startswith("levelling") else "processing"

    def side_for_stage(self, stage):
        return "server" if stage.startswith("levelling") else "robot"


@pytest.fixture
def preview_rig(base_rig):
    def make(**kw):
        spawned = []

        def factory(domain_id):
            async def spawn():
                proc = FakeProc()
                spawned.append((domain_id, proc))
                return proc
            return spawn

        r = base_rig(pipeline=WatchingPipeline(), rebuild_map_spawner=factory, **kw)
        r.spawned = spawned
        return r
    return make


async def processing(r):
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await asyncio.wait_for(r.pipeline.ready.wait(), 2.0)
    return r.pipeline.watch


async def lines(proc, *objs):
    for obj in objs:
        proc.say(obj)
    for _ in range(20):
        await asyncio.sleep(0)


def attempts(r):
    return [a.model_dump() for a in r.c.status.rebuild.attempts]


async def test_the_rebuild_is_watched_in_its_own_domain_and_its_frames_go_out_as_rebuild(preview_rig):
    r = preview_rig()
    watch = await processing(r)
    assert isinstance(watch, sc.RebuildPreview)
    live_frames = len(r.frames)
    assert await watch.attempt_started(dict(INFO)) is True
    (domain, proc), = r.spawned
    assert domain == DOMAIN
    await lines(proc, {"map": {"resolution_m": 0.1, "origin_x_m": 0, "origin_y_m": 0, "width": 2, "height": 2,
                               "cells_png_b64": "iVBORw0KGgo=", "pose": None, "path": []}})
    frame = r.frames[live_frames]
    schema.SurveyMapFrame.model_validate(frame.model_dump())
    assert (frame.source, frame.attempt, frame.survey_id) == ("rebuild", 1, "sv-1")
    # numbered past any live frame, even after a bridge restart reset the count
    assert all(frame.seq > f.seq for f in r.frames[:live_frames])
    assert frame.seq >= int(__import__("time").time() * 10) - 10
    await watch.attempt_ended(1)
    assert proc.returncode == 0                      # its stdin closed: the child ends
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_poses_against_scans_played_and_whether_it_keeps_up(preview_rig):
    r = preview_rig()
    watch = await processing(r)
    await watch.attempt_started(dict(INFO))
    (_, proc), = r.spawned
    rebuild = r.c.status.rebuild
    assert (rebuild.scans, rebuild.kept_up_ratio, rebuild.used) == (36141, 0.99, None)
    # running, nothing counted yet: no numbers rather than "0 of n"
    assert attempts(r) == [{"attempt": 1, "rate": 1.0, "poses": 0, "scans": 0, "running": True,
                            "kept_up": None, "problem": None}]
    scan_hz = 36141 / 3614.1
    # The player started 3 s before the child heard its first pose: the
    # estimate starts there, not at the player's spawn.
    await watch.attempt_progress(1, 3.0)
    await lines(proc, {"stats": {"odometry_count": 10}})
    await watch.attempt_progress(1, 60.0)
    a, = attempts(r)
    assert a["poses"] == 10 and a["scans"] == 10 + int((57.0 - sc.REBUILD_LAG_ALLOWANCE_S) * scan_hz)
    assert a["kept_up"] is None                       # too early to judge
    assert await watch.attempt_counts(1) is None      # so nothing to stop a pass on
    # ten minutes in, keeping up: 597 s heard, 592 s of scans expected
    await lines(proc, {"stats": {"odometry_count": 10 + 5900}})
    await watch.attempt_progress(1, 600.0)
    assert attempts(r)[0]["kept_up"] is True
    # falling behind (12-15: 97.2 %)
    await lines(proc, {"stats": {"odometry_count": 10 + int(0.972 * 5920)}})
    await watch.attempt_progress(1, 600.0)
    assert attempts(r)[0]["kept_up"] is False
    # the judged count is what an early stop reads
    assert await watch.attempt_counts(1) == (attempts(r)[0]["poses"], attempts(r)[0]["scans"])
    assert await watch.attempt_counts(2) is None
    # a count not heard for a while is not judged
    r.clock.t += sc.REBUILD_STATS_STALE_S + 1
    await watch.attempt_progress(1, 610.0)
    assert attempts(r)[0]["kept_up"] is None
    assert await watch.attempt_counts(1) is None
    # the numbers reach survey/status on the 1 Hz tick
    r.c._tick()
    published = r.published[-1]
    schema.SurveyStatus.model_validate_json(published.model_dump_json())
    assert published.rebuild.attempts[0].running is True and published.stage_side == "robot"
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_a_child_that_hears_no_pose_never_reads_as_falling_behind(preview_rig):
    r = preview_rig()
    watch = await processing(r)
    await watch.attempt_started(dict(INFO))
    (_, proc), = r.spawned
    for played in (60.0, 300.0, 900.0):
        await lines(proc, {"stats": {"odometry_count": 0}})
        await watch.attempt_progress(1, played)
    assert attempts(r)[0] == {"attempt": 1, "rate": 1.0, "poses": 0, "scans": 0, "running": True,
                              "kept_up": None, "problem": None}
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_each_attempt_ends_with_its_exact_numbers_and_the_used_map(preview_rig):
    r = preview_rig()
    watch = await processing(r)
    await watch.attempt_started(dict(INFO))
    await watch.attempt_ended(1)
    await watch.attempt_finished({"attempt": 1, "rate": 1.0, "poses": 35145, "scans": 36141, "kept_up": False,
                                  "problem": None, "retry": True})
    assert attempts(r) == [{"attempt": 1, "rate": 1.0, "poses": 35145, "scans": 36141, "running": False,
                            "kept_up": False, "problem": None}]
    # the half-speed retry: a fresh child, the first attempt's numbers kept
    await watch.attempt_started({**INFO, "attempt": 2, "rate": 0.5})
    assert len(r.spawned) == 2
    assert [(a["attempt"], a["running"]) for a in attempts(r)] == [(1, False), (2, True)]
    await watch.attempt_finished({"attempt": 2, "rate": 0.5, "poses": 36120, "scans": 36141, "kept_up": True})
    await watch.finished({"used": "rebuild", "scans": 36141, "bag_seconds": 3614.1, "kept_up_ratio": 0.99,
                          "attempts": [{"attempt": 1, "rate": 1.0, "poses": 35145, "scans": 36141, "kept_up": False},
                                       {"attempt": 2, "rate": 0.5, "poses": 36120, "scans": 36141,
                                        "kept_up": True}]})
    assert r.c.status.rebuild.used == "rebuild"
    assert [a["kept_up"] for a in attempts(r)] == [False, True]
    # the server's step is said to be the server's; done clears the rebuild
    r.pipeline.release.set()
    await settle(r.c, "done")
    sides = [(s.state, s.stage_side) for s in r.published]
    assert ("uploading", "server") in sides
    assert r.c.status.rebuild is None and r.c.status.stage_side is None
    states(r.published)  # every one valid


async def test_a_reused_rebuild_shows_its_record_and_no_map(preview_rig):
    r = preview_rig()
    watch = await processing(r)
    await watch.finished({"used": "live", "scans": 120, "bag_seconds": 12.0, "kept_up_ratio": 0.99,
                          "attempts": [{"attempt": 1, "rate": 1.0, "poses": 100, "scans": 120, "kept_up": False,
                                        "problem": "the rebuild did not finish in 3 min"}]})
    assert r.spawned == []
    rebuild = r.c.status.rebuild
    assert rebuild.used == "live" and rebuild.attempts[0].problem.startswith("the rebuild did not finish")
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_with_the_preview_off_no_child_and_no_counts(preview_rig):
    r = preview_rig()
    watch = await processing(r)
    assert await watch.attempt_started({**INFO, "preview": False}) is False
    assert r.spawned == []
    await watch.attempt_progress(1, 900.0)
    assert attempts(r)[0] == {"attempt": 1, "rate": 1.0, "poses": 0, "scans": 0, "running": True,
                              "kept_up": None, "problem": None}
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_a_child_that_cannot_start_costs_only_the_preview(base_rig):
    def factory(domain_id):
        async def spawn():
            raise FileNotFoundError("no ros2_python.sh")
        return spawn

    r = base_rig(pipeline=WatchingPipeline(), rebuild_map_spawner=factory)
    watch = await processing(r)
    assert await watch.attempt_started(dict(INFO)) is False
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_a_failed_run_closes_the_child_and_clears_the_numbers(preview_rig):
    r = preview_rig()

    class Failing(WatchingPipeline):
        async def process_survey(self, survey_dir, params, report, **kw):
            self.watch = kw["rebuild_watch"]
            await self.watch.attempt_started(dict(INFO))
            raise RuntimeError("boom")

    r.c._pipeline = Failing()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "failed")
    (_, proc), = r.spawned
    assert proc.returncode == 0
    assert r.c.status.rebuild is None


async def test_a_pipeline_without_the_keyword_is_called_as_before(base_rig):
    """Tests' stand-ins (and nothing else) take no rebuild_watch."""
    r = base_rig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1"))
    await settle(r.c, "done")


def test_the_childs_environment_is_the_rebuilds_domain_on_this_host_only():
    env = sc.rebuild_map_env(78, {"PATH": "/usr/bin", "CYCLONEDDS_URI": "file:///robot.xml",
                                  "ROS_DOMAIN_ID": "0", "ROS_LOCALHOST_ONLY": "0"})
    assert env == {"PATH": "/usr/bin", "ROS_DOMAIN_ID": "78", "ROS_LOCALHOST_ONLY": "1",
                   "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp"}


def test_the_rule_matches_the_rebuilds_own():
    sc.load_survey_pipeline()
    rebuild = pytest.importorskip("survey_pipeline.rebuild", reason="survey_pipeline not on path")
    base = {"PATH": "/usr/bin", "CYCLONEDDS_URI": "file:///robot.xml"}
    assert sc.rebuild_map_env(78, base) == rebuild.ros_env(base, 78)
    assert sc.REBUILD_RMW == rebuild.RMW


async def test_the_spawner_runs_survey_map_with_rebuild_niced_and_with_room_for_big_lines(monkeypatch):
    seen = {}

    async def exec_child(*args, **kwargs):
        seen["args"], seen["kwargs"] = args, kwargs
        return SimpleNamespace()

    monkeypatch.setattr(asyncio, "create_subprocess_exec", exec_child)
    monkeypatch.setenv("CYCLONEDDS_URI", "file:///robot.xml")
    await sc.spawn_rebuild_map_child("/usr/bin/python3")(78)()
    assert seen["args"][0] == "/usr/bin/python3"
    assert seen["args"][1].endswith("survey_map.py") and seen["args"][2:] == ("--rebuild",)
    kwargs = seen["kwargs"]
    assert kwargs["limit"] == sc.MAP_CHILD_LINE_LIMIT
    assert kwargs["env"]["ROS_DOMAIN_ID"] == "78" and "CYCLONEDDS_URI" not in kwargs["env"]
    if hasattr(os, "nice"):
        assert kwargs["preexec_fn"] is sc._nice_child


@pytest.mark.skipif(not hasattr(os, "nice"), reason="no nice() here")
async def test_the_real_child_is_niced(monkeypatch):
    real_exec = asyncio.create_subprocess_exec

    async def exec_child(*args, **kwargs):
        code = "import os, sys; sys.stdout.write(str(os.nice(0)) + '\\n'); sys.stdout.flush(); sys.stdin.read()"
        return await real_exec(sys.executable, "-c", code, **kwargs)

    monkeypatch.setattr(asyncio, "create_subprocess_exec", exec_child)
    before = os.nice(0)
    proc = await sc.spawn_rebuild_map_child(sys.executable)(78)()
    line = await asyncio.wait_for(proc.stdout.readline(), 5.0)
    proc.stdin.close()
    await proc.wait()
    assert int(line) == min(before + sc.REBUILD_PREVIEW_NICE, 19)
