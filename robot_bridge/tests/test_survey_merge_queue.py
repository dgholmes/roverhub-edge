"""A survey added to a map (0.0.57) and the processing queue (0.0.60), merged
2026-12-17: the queue keeps only QUEUE_PARAM_KEYS -- map_id and floor_index,
never `merge` -- so a merge it processed would replace the floor instead of
adding to it. A merge is therefore never queued: "process later" processes it
now, its run after Stop & save has no queue entry (so a restart cannot put it
back in line), a new survey cannot take its run over, and process_queued
refuses a recording whose survey.json says merge."""
import asyncio
from types import SimpleNamespace

import pytest

import survey_controller as sc
from shared.schemas import survey as schema
from survey_queue import QueueStore
from tests.test_survey_controller import FakeRunner, settle
from tests.test_survey_merge_start import HASH, FakeNavLink, OrderedPause, RecordingPipeline, merge_params


@pytest.fixture
def mrig(tmp_path):
    def make():
        order, published = [], []
        pipeline = RecordingPipeline()
        store = QueueStore(tmp_path / "surveys")
        controller = sc.SurveyController(
            schema=schema, robot_id="robot-x", site_id="site-x", runner=FakeRunner(),
            nav_pause=OrderedPause(tmp_path / "state" / "nav.pause", order),
            survey_root=tmp_path / "surveys", state_file=tmp_path / "state" / "survey-active.json",
            publish_status=published.append, publish_map=lambda _f: None, map_spawner=None,
            pipeline=pipeline, lidar_processes=lambda: [], disk_free_gb=lambda _p: 50.0, poll_s=0.01,
            nav_link=FakeNavLink(order),
            nav_map=lambda: {"map_id": "map-1", "floor_index": 2, "floor_hashes": {"2": HASH}},
            lidar_mount=lambda: (0.0, 0.0, 0.0), queue=store, on_interrupted_run=lambda _sid: None)
        return SimpleNamespace(c=controller, pipeline=pipeline, queue=store, published=published)
    return make


async def recording_merge(r):
    await r.c.start(merge_params())
    await settle(r.c, "recording")


async def test_process_later_processes_a_merge_now_and_queues_nothing(mrig):
    r = mrig()
    await recording_merge(r)
    # The ack says so (I2): the "later" became now, and why.
    result = await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=True, process="later"))
    assert result["processing"] == "now" and "added to a map" in result["why"]
    await settle(r.c, "done")
    assert len(r.pipeline.calls) == 1
    assert r.c.status.queued is not True
    assert r.queue.read("sv-m") is None


async def test_a_merge_after_stop_has_no_queue_entry_and_cannot_be_taken_over(mrig):
    r = mrig()
    await recording_merge(r)
    r.pipeline.release.clear()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=True))
    await settle(r.c, "processing")
    while not r.pipeline.calls:
        await asyncio.sleep(0.005)
    # No entry, so a restart now has nothing to put back in line.
    assert r.queue.read("sv-m") is None
    assert r.c.takeover_allowed() is False
    r.pipeline.release.set()
    await settle(r.c, "done")
    assert r.queue.read("sv-m") is None


async def test_process_queued_refuses_a_merge_and_fails_its_entry(mrig):
    r = mrig()
    await recording_merge(r)
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=True))
    await settle(r.c, "done")
    calls = len(r.pipeline.calls)
    # However it got there (a hand edit, an older bridge), a merge in line is refused.
    r.queue.enqueue("sv-m", {"survey_id": "sv-m", "map_id": "map-1", "floor_index": 2})
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.process_queued("sv-m")
    assert err.value.code == "REJECTED_SURVEY_MERGE_NOT_QUEUED"
    assert r.queue.read("sv-m").state == "failed"
    assert len(r.pipeline.calls) == calls
    assert r.c.state == "done"


async def test_a_merge_survey_says_merge_while_recording_and_never_offers_a_takeover(mrig):
    r = mrig()
    await recording_merge(r)
    recording = [st for st in r.published if st.state == "recording"]
    assert recording and recording[-1].merge is True
    r.pipeline.release.clear()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-m", save=True))
    await settle(r.c, "processing")
    assert r.published[-1].merge is False and r.published[-1].can_take_over is False
    r.pipeline.release.set()
    await settle(r.c, "done")
