"""survey_controller.py and the processing queue (schema 0.0.60, spec sections
3.2, 6.2 to 6.4): Stop & save "later", a new survey taking over a processing
run, a bridge restart putting an interrupted run back in line, and the
per-survey rebuild switch.

The same fakes as test_survey_controller.py (its `rig`, under a name of this
module's own), with a pipeline that also counts the "processes" a run has
going, so a takeover can be checked to leave none behind.
"""
import asyncio
import json
from pathlib import Path

import pytest

import survey_controller as sc
from shared.schemas import survey as schema
from survey_queue import QueueStore
from tests import test_survey_controller as tsc
from tests.test_survey_controller import FakeRunner, settle, start_params


class QueuePipeline(tsc.FakePipeline):
    """process_survey with keywords, a list of what it has running (the
    rebuild's FAST-LIO2 and the pipeline child stand-in), and the order of
    the stop calls."""

    def __init__(self, events=None, **kw):
        super().__init__(**kw)
        self.processes = []
        self.kwargs = []
        self.cancelled = []
        self.events = events if events is not None else []
        self.leftover = False
        # A run that takes this long to stop once cancelled (a child that
        # needs its SIGKILL), and then still reports a stage on its way out.
        self.unwind_s = 0.0

    async def process_survey(self, survey_dir, params, report, **kw):
        self.kwargs.append(kw)
        sid = Path(survey_dir).name
        self.processes.append(sid)
        try:
            return await super().process_survey(survey_dir, params, report)
        except asyncio.CancelledError:
            self.cancelled.append(sid)
            if self.unwind_s:
                await asyncio.sleep(self.unwind_s)
                report("Uploading the draft map (late)", 0.99)
            raise
        finally:
            self.processes.remove(sid)

    async def stop_rebuild(self, survey_dir):
        self.events.append(("stop_rebuild", Path(survey_dir).name))
        return []

    async def rebuild_running(self, survey_dir):
        return self.leftover


class OrderedRunner(FakeRunner):
    def __init__(self, events, **kw):
        super().__init__(**kw)
        self.events = events

    async def start(self, stamp, cameras, survey_dir):
        self.events.append(("start", Path(survey_dir).name))
        await super().start(stamp, cameras, survey_dir)


@pytest.fixture
def qrig(tmp_path):
    base = tsc.rig.__wrapped__(tmp_path)

    def make(pipeline=None, runner=None, **kw):
        events = []
        pipeline = pipeline or QueuePipeline(events=events)
        runner = runner or OrderedRunner(events)
        heard = []
        store = QueueStore(tmp_path / "surveys")
        kw.setdefault("on_interrupted_run", heard.append)
        r = base(runner=runner, pipeline=pipeline, queue=store, **kw)
        r.queue, r.heard, r.events = store, heard, events
        return r
    return make


def stop_params(survey_id="sv-1", **kw):
    return schema.StopSurveyParams(survey_id=survey_id, save=True, **kw)


async def recorded_and_stopped_later(r, survey_id="sv-1", **start):
    await r.c.start(start_params(survey_id=survey_id, **start))
    await settle(r.c, "recording")
    await r.c.stop(stop_params(survey_id, process="later"))
    await settle(r.c, "done")


async def processing_after_stop(r, survey_id="sv-1"):
    """A survey recorded, stopped with Stop & save, and its processing held
    in the fake pipeline."""
    await r.c.start(start_params(survey_id=survey_id))
    await settle(r.c, "recording")
    r.pipeline.release.clear()
    await r.c.stop(stop_params(survey_id))
    await settle(r.c, "processing")
    while not r.pipeline.processes:
        await asyncio.sleep(0.005)


# ---- Stop & save, later ---------------------------------------------------------------

async def test_stop_later_saves_and_queues_without_processing(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, floor_index=2, map_id="map-a", floor_label="2F",
                                     floor_shape="uneven")
    status = r.c.status
    assert status.state == "done" and status.queued is True and status.map_id is None
    assert r.pipeline.calls == []
    entry = r.queue.read("sv-1")
    assert entry.state == "queued"
    assert entry.params["floor_index"] == 2 and entry.params["map_id"] == "map-a"
    assert entry.params["floor_label"] == "2F" and entry.params["floor_shape"] == "uneven"
    assert not r.state_file.exists() and not r.pause.exists()
    assert r.runner.stops == [(r.runner.starts[0][0], True)]   # the map was saved


async def test_stop_without_process_field_processes_at_once(qrig):
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.pipeline.release.clear()
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-1", save=True))
    await settle(r.c, "processing")
    while not r.pipeline.calls:
        await asyncio.sleep(0.005)
    assert len(r.pipeline.calls) == 1
    # An after-Stop run is in the list too, so it is truthful.
    assert r.queue.read("sv-1").state == "processing"
    r.pipeline.release.set()
    await settle(r.c, "done")
    entry = r.queue.read("sv-1")
    assert entry.state == "processed" and entry.map_id == "map-draft-1"
    assert r.c.status.queued is False and r.c.status.from_queue is False


# ---- a new survey takes over ----------------------------------------------------------

async def test_start_takes_over_a_processing_run(qrig):
    r = qrig()
    await processing_after_stop(r, "sv-old")
    assert r.c.takeover_allowed()
    result = await r.c.start(start_params(survey_id="sv-new"))
    assert result == {"took_over": "sv-old"}
    assert r.pipeline.cancelled == ["sv-old"] and r.pipeline.processes == []
    assert r.queue.read("sv-old").state == "queued"
    await settle(r.c, "recording")
    assert r.c.status.survey_id == "sv-new"
    # The cancelled run never said "failed", and the queue was not overwritten.
    assert all(not (s.state == "failed" and s.survey_id == "sv-old") for s in r.published)
    await asyncio.sleep(0.05)
    assert r.queue.read("sv-old").state == "queued"


async def test_start_waits_for_the_rebuild_to_stop_before_starting(qrig):
    r = qrig()
    await processing_after_stop(r, "sv-old")
    await r.c.start(start_params(survey_id="sv-new"))
    await settle(r.c, "recording")
    assert r.events.index(("stop_rebuild", "sv-old")) < r.events.index(("start", "sv-new"))


def _idle_published(r):
    return [s for s in r.published if s.state == "idle"]


async def test_a_takeover_whose_rebuild_does_not_stop_is_refused_and_stays_busy(qrig):
    r = qrig(takeover_wait_s=0.1)
    await processing_after_stop(r, "sv-old")
    r.pipeline.leftover = True               # the rebuild's FAST-LIO2 will not go
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-new"))
    assert err.value.code == "REJECTED_SURVEY_BUSY" and "did not stop" in str(err.value)
    # The recording is back in line, but the controller does not look free
    # while the rebuild still runs: no idle, no queue run, no second start.
    assert r.queue.read("sv-old").state == "queued"
    assert r.c.busy and not r.c.idle and not r.c.takeover_allowed()
    assert r.c.state == "processing" and "Stopping" in r.c.status.stage
    assert _idle_published(r) == []
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.process_queued("sv-old")
    assert err.value.code == "REJECTED_SURVEY_BUSY"
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-new"))
    assert "still stopping" in str(err.value)
    assert r.runner.events.count(("start", "sv-new")) == 0
    r.pipeline.leftover = False              # it went
    await settle(r.c, "idle")
    assert r.c.idle and not r.c.unwinding
    assert r.queue.read("sv-old").state == "queued"


async def test_a_takeover_whose_run_does_not_stop_in_time_stays_busy_until_it_does(qrig):
    r = qrig(takeover_wait_s=0.05)
    await processing_after_stop(r, "sv-old")
    r.pipeline.unwind_s = 0.3                # the child needs its SIGKILL
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-new"))
    assert err.value.code == "REJECTED_SURVEY_BUSY"
    assert r.pipeline.processes == ["sv-old"]      # still alive
    assert r.c.busy and not r.c.idle and _idle_published(r) == []
    stage = r.c.status.stage
    await settle(r.c, "idle")
    assert r.pipeline.processes == []
    # The dying run's late report never reached the status, and it never
    # marked or published anything of its own.
    assert all("late" not in (s.stage or "") for s in r.published)
    assert "Stopping" in stage
    assert all(not (s.state == "failed" and s.survey_id == "sv-old") for s in r.published)
    assert r.queue.read("sv-old").state == "queued"


async def test_a_start_cancelled_during_the_takeover_wait_leaves_it_busy(qrig):
    r = qrig()
    await processing_after_stop(r, "sv-old")
    r.pipeline.unwind_s = 0.3
    start = asyncio.ensure_future(r.c.start(start_params(survey_id="sv-new")))
    while not r.pipeline.cancelled:
        await asyncio.sleep(0.005)
    start.cancel()                            # command_sender's timeout
    with pytest.raises(asyncio.CancelledError):
        await start
    assert r.pipeline.processes == ["sv-old"]
    assert r.c.busy and not r.c.idle and _idle_published(r) == []
    await settle(r.c, "idle")
    assert r.pipeline.processes == [] and r.queue.read("sv-old").state == "queued"
    assert r.runner.events.count(("start", "sv-new")) == 0
    # Free again: a new survey starts normally.
    assert await r.c.start(start_params(survey_id="sv-new")) is None
    await settle(r.c, "recording")


async def test_a_bad_start_does_not_cost_the_processing_run(qrig):
    r = qrig()
    await processing_after_stop(r, "sv-old")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-old"))      # already recorded here
    assert err.value.code == "REJECTED_SURVEY_EXISTS"
    assert r.pipeline.cancelled == [] and r.c.state == "processing"
    assert r.queue.read("sv-old").state == "processing"


async def test_start_during_reprocess_is_still_refused(qrig):
    r = qrig()
    # An after-Stop run first, to its end: what it leaves must not make a
    # later REPROCESS look like one that can be taken over.
    await r.c.start(start_params(survey_id="sv-1"))
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    r.pipeline.release.clear()
    task = asyncio.ensure_future(r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1")))
    await settle(r.c, "processing")
    assert not r.c.takeover_allowed()
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-2"))
    assert err.value.code == "REJECTED_SURVEY_BUSY"
    r.pipeline.release.set()
    await task


async def test_start_during_find_moving_is_still_refused(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1")
    gate = asyncio.Event()

    async def slow_find(params, report):
        report("Finding what moved", 0.5)
        await gate.wait()
        return type("R", (), {"map_id": params.map_id, "moved_spots": 1, "error": None})()

    r.pipeline.find_moving = slow_find
    task = asyncio.ensure_future(r.c.find_moving(schema.FindMovingParams(survey_id="sv-1", map_id="m")))
    await settle(r.c, "processing")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-2"))
    assert err.value.code == "REJECTED_SURVEY_BUSY"
    gate.set()
    await task


async def test_start_while_recording_is_still_refused(qrig):
    r = qrig()
    await r.c.start(start_params(survey_id="sv-1"))
    await settle(r.c, "recording")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.start(start_params(survey_id="sv-2"))
    assert err.value.code == "REJECTED_SURVEY_BUSY"


async def test_start_just_as_a_queue_run_begins(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-old")
    r.pipeline.release.clear()
    _, result = await asyncio.gather(r.c.process_queued("sv-old"),
                                     r.c.start(start_params(survey_id="sv-new")))
    assert result == {"took_over": "sv-old"}
    await settle(r.c, "recording")
    assert r.c.status.survey_id == "sv-new"
    assert r.queue.read("sv-old").state == "queued"
    assert r.pipeline.processes == []
    await asyncio.sleep(0.05)
    assert r.queue.read("sv-old").state == "queued"


# ---- the queue's own runs -------------------------------------------------------------

async def test_process_queued_runs_from_the_entry_and_marks_it(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1", floor_index=3, map_id="map-b")
    r.pipeline.release.clear()
    await r.c.process_queued("sv-1")
    await settle(r.c, "processing")
    assert r.c.status.from_queue is True and r.c.takeover_allowed()
    while not r.pipeline.calls:
        await asyncio.sleep(0.005)
    assert r.queue.read("sv-1").state == "processing"
    sdir, params = r.pipeline.calls[0]
    assert sdir == r.root / "sv-1" and params.floor_index == 3 and params.map_id == "map-b"
    r.pipeline.release.set()
    await settle(r.c, "done")
    entry = r.queue.read("sv-1")
    assert entry.state == "processed" and entry.map_id == "map-draft-1"


async def test_a_failed_queue_run_is_marked_failed(qrig):
    r = qrig(pipeline=QueuePipeline(error="the grid failed"))
    await recorded_and_stopped_later(r, "sv-1")
    await r.c.process_queued("sv-1")
    await settle(r.c, "failed")
    entry = r.queue.read("sv-1")
    assert entry.state == "failed" and "grid failed" in entry.error


async def test_process_queued_refusals(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1")
    await r.c.start(start_params(survey_id="sv-2"))
    await settle(r.c, "recording")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.process_queued("sv-1")
    assert err.value.code == "REJECTED_SURVEY_BUSY"
    await r.c.stop(schema.StopSurveyParams(survey_id="sv-2", save=False))
    await settle(r.c, "discarded")
    import shutil
    shutil.rmtree(r.root / "sv-1" / "bag")
    with pytest.raises(sc.SurveyRejected) as err:
        await r.c.process_queued("sv-1")
    assert err.value.code == "REJECTED_SURVEY_NO_RECORDING"


def test_idle_is_the_opposite_of_busy(qrig):
    r = qrig()
    assert r.c.idle and not r.c.busy and not r.c.takeover_allowed()


# ---- a bridge restart -----------------------------------------------------------------

def _interrupted_record(r, survey_id="sv-1", run_kind="queue", interrupted=0):
    (r.root / survey_id / "bag").mkdir(parents=True)
    (r.root / survey_id / "bag" / "a.mcap").write_bytes(b"x")
    r.queue.enqueue(survey_id, {"survey_id": survey_id, "name": "Office"})
    r.queue.mark(survey_id, "processing")
    if interrupted:
        entry = r.queue.read(survey_id)
        entry.interrupted = interrupted
        r.queue.write(entry)
    r.state_file.parent.mkdir(parents=True, exist_ok=True)
    record = {"survey_id": survey_id, "name": "Office", "state": "processing",
              "survey_dir": str(r.root / survey_id)}
    if run_kind is not None:
        record["run_kind"] = run_kind
    r.state_file.write_text(json.dumps(record))


async def test_restart_requeues_an_interrupted_queue_run_and_reports_it(qrig):
    r = qrig()
    _interrupted_record(r)
    await r.c.recover()
    entry = r.queue.read("sv-1")
    assert entry.state == "queued" and entry.interrupted == 1
    assert r.heard == ["sv-1"]
    assert r.published[-1].state == "idle"
    assert not r.state_file.exists()
    assert r.events == [("stop_rebuild", "sv-1")]


async def test_restart_with_a_twice_interrupted_run_fails_it(qrig):
    r = qrig()
    _interrupted_record(r, interrupted=1)
    await r.c.recover()
    entry = r.queue.read("sv-1")
    assert entry.state == "failed" and "twice" in entry.error
    assert r.heard == []
    assert r.published[-1].state == "failed"


async def test_restart_requeues_an_interrupted_after_stop_run(qrig):
    r = qrig()
    _interrupted_record(r, run_kind="after_stop")
    await r.c.recover()
    assert r.queue.read("sv-1").state == "queued" and r.heard == ["sv-1"]
    assert r.published[-1].state == "idle"


async def test_restart_during_reprocess_still_fails_and_leaves_the_queue(qrig):
    r = qrig()
    _interrupted_record(r, run_kind="reprocess")
    r.queue.mark("sv-1", "processed", map_id="map-1")
    await r.c.recover()
    assert r.queue.read("sv-1").state == "processed"
    assert r.published[-1].state == "failed" and r.heard == []


async def test_restart_with_a_processing_entry_but_no_record_requeues_it(qrig):
    """A crash before survey-active.json was written, or a clean shutdown
    (close() removes it): the queue still says processing, and must not hold
    the recording for ever."""
    r = qrig()
    _interrupted_record(r)
    r.state_file.unlink()
    await r.c.recover()
    entry = r.queue.read("sv-1")
    assert entry.state == "queued" and entry.interrupted == 1
    assert r.heard == ["sv-1"] and r.published[-1].state == "idle"


async def test_restart_counts_the_active_run_once(qrig):
    r = qrig()
    _interrupted_record(r)
    await r.c.recover()
    assert r.queue.read("sv-1").interrupted == 1 and r.heard == ["sv-1"]


# ---- the per-survey rebuild switch ----------------------------------------------------

async def test_start_rebuild_false_turns_the_rebuild_off_for_that_survey(qrig):
    r = qrig()
    await r.c.start(start_params(rebuild=False))
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    assert r.pipeline.kwargs[0].get("rebuild_enabled") is False
    record = json.loads((r.root / "sv-1" / "survey.json").read_text())
    assert record["rebuild"] is False


async def test_start_without_rebuild_leaves_the_device_setting(qrig):
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    assert "rebuild_enabled" not in r.pipeline.kwargs[0]


async def test_a_queued_survey_keeps_its_rebuild_switch(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1", rebuild=False)
    assert r.queue.read("sv-1").params["rebuild"] is False
    await r.c.process_queued("sv-1")
    await settle(r.c, "done")
    assert r.pipeline.kwargs[0].get("rebuild_enabled") is False


async def test_restart_counts_a_queued_entry_whose_record_says_the_queue_owned_it(qrig):
    """A power cut after the takeover re-queued it (or before the run marked
    it processing): the entry says queued, survey-active.json says a queue
    run was processing. It counts, so the power-cut guard is not skipped."""
    r = qrig()
    _interrupted_record(r)
    r.queue.mark("sv-1", "queued")
    await r.c.recover()
    entry = r.queue.read("sv-1")
    assert entry.state == "queued" and entry.interrupted == 1 and r.heard == ["sv-1"]


async def test_process_queued_marks_processing_before_it_remembers(qrig, monkeypatch):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1")
    seen = []
    real = r.c._remember

    def remember():
        seen.append(r.queue.read("sv-1").state)
        real()

    monkeypatch.setattr(r.c, "_remember", remember)
    r.pipeline.release.clear()
    await r.c.process_queued("sv-1")
    assert seen[0] == "processing"
    r.pipeline.release.set()
    await settle(r.c, "done")


async def test_a_clean_shutdown_requeues_without_counting(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1")
    r.pipeline.release.clear()
    await r.c.process_queued("sv-1")
    while not r.pipeline.processes:
        await asyncio.sleep(0.005)
    await r.c.close()
    entry = r.queue.read("sv-1")
    assert entry.state == "queued" and entry.interrupted == 0
    assert not r.state_file.exists()
    assert r.published[-1].state == "idle"
    # The next bridge finds nothing to count, and auto is not paused.
    r2 = qrig()
    await r2.c.recover()
    assert r2.queue.read("sv-1").interrupted == 0 and r2.heard == []


async def test_a_clean_shutdown_during_an_after_stop_run_requeues_it(qrig):
    r = qrig()
    await processing_after_stop(r, "sv-1")
    await r.c.close()
    assert r.queue.read("sv-1").state == "queued" and r.queue.read("sv-1").interrupted == 0


async def test_a_reprocess_settles_a_queued_recording(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1")
    assert r.queue.read("sv-1").state == "queued"
    result = await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    assert result["map_id"] == "map-draft-1"
    entry = r.queue.read("sv-1")
    assert entry.state == "processed" and entry.map_id == "map-draft-1"
    assert r.queue.waiting() == []


async def test_a_failed_reprocess_fails_a_queued_recording(qrig):
    r = qrig(pipeline=QueuePipeline(error="the grid failed"))
    await recorded_and_stopped_later(r, "sv-1")
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    entry = r.queue.read("sv-1")
    assert entry.state == "failed" and "grid failed" in entry.error


async def test_a_successful_reprocess_settles_a_processed_recording_with_the_new_map(qrig):
    """I3: Process again on a processed recording makes the list say the new map."""
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    assert r.queue.read("sv-1").map_id == "map-draft-1"
    r.pipeline.result = type("R", (), {"map_id": "map-2", "moved_spots": 1, "error": None})()
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    entry = r.queue.read("sv-1")
    assert entry.state == "processed" and entry.map_id == "map-2"


async def test_a_successful_reprocess_settles_a_failed_recording(qrig):
    """I3: the failed row Process again fixed no longer shows as failed."""
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1")
    r.queue.mark("sv-1", "failed", error="processing was interrupted twice by a restart")
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    entry = r.queue.read("sv-1")
    assert entry.state == "processed" and entry.map_id == "map-draft-1" and entry.error is None


async def test_a_failed_reprocess_leaves_a_processed_recording_processed(qrig):
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    r.pipeline.result = type("R", (), {"map_id": None, "moved_spots": None, "error": "the grid failed"})()
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    entry = r.queue.read("sv-1")
    assert entry.state == "processed" and entry.map_id == "map-draft-1"


async def test_a_failed_reprocess_of_a_failed_recording_keeps_it_failed_with_the_new_reason(qrig):
    r = qrig(pipeline=QueuePipeline(error="the grid failed"))
    await recorded_and_stopped_later(r, "sv-1")
    r.queue.mark("sv-1", "failed", error="old reason")
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    entry = r.queue.read("sv-1")
    assert entry.state == "failed" and "grid failed" in entry.error


async def test_a_reprocess_of_a_recording_with_no_entry_makes_none(qrig):
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    (r.root / "sv-1" / "pipeline" / "queue.json").unlink()
    await r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1"))
    assert r.queue.read("sv-1") is None


# ---- what the bridge will accept (I2) -----------------------------------------------------

async def test_every_status_says_whether_a_takeover_is_accepted(qrig):
    r = qrig()
    await r.c.start(start_params(survey_id="sv-1"))
    await settle(r.c, "recording")
    assert r.published[-1].can_take_over is False and r.published[-1].merge is False
    r.pipeline.release.clear()
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "processing")
    while not r.pipeline.processes:
        await asyncio.sleep(0.005)
    processing = [s for s in r.published if s.state == "processing"]
    assert processing and processing[-1].can_take_over is True
    r.pipeline.release.set()
    await settle(r.c, "done")
    assert r.published[-1].can_take_over is False


async def test_a_reprocess_status_offers_no_takeover(qrig):
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    r.pipeline.release.clear()
    task = asyncio.ensure_future(r.c.reprocess(schema.ReprocessSurveyParams(survey_id="sv-1")))
    await settle(r.c, "processing")
    assert r.published[-1].can_take_over is False
    r.pipeline.release.set()
    await task


async def test_stop_later_without_a_queue_says_it_processes_now(tmp_path):
    base = tsc.rig.__wrapped__(tmp_path)
    r = base(runner=FakeRunner(), pipeline=QueuePipeline())
    await r.c.start(start_params())
    await settle(r.c, "recording")
    result = await r.c.stop(stop_params("sv-1", process="later"))
    assert result["processing"] == "now" and "no processing queue" in result["why"]
    await settle(r.c, "done")


async def test_stop_later_with_a_queue_returns_nothing(qrig):
    r = qrig()
    await r.c.start(start_params())
    await settle(r.c, "recording")
    assert await r.c.stop(stop_params("sv-1", process="later")) is None
    await settle(r.c, "done")


# ---- M4: a takeover whose enqueue fails is refused -----------------------------------------

async def test_a_takeover_that_cannot_requeue_is_refused_and_the_run_goes_on(qrig):
    r = qrig()
    await processing_after_stop(r, "sv-old")

    def broken(*_a, **_k):
        raise OSError("disk full")

    r.queue.enqueue = broken
    with pytest.raises(sc.SurveyRejected) as refused:
        await r.c.start(start_params(survey_id="sv-new"))
    assert refused.value.code == "REJECTED_SURVEY_BUSY"
    assert r.pipeline.cancelled == [] and r.pipeline.processes == ["sv-old"]
    assert r.c.state == "processing" and r.c.status.survey_id == "sv-old"
    assert not r.c.unwinding
    r.pipeline.release.set()
    await settle(r.c, "done")
    assert r.queue.read("sv-old").state == "processed"


# ---- M5: a wrong queue.json never stops the bridge starting --------------------------------

async def test_restart_with_a_wrong_typed_queue_file_still_recovers(qrig):
    r = qrig()
    _interrupted_record(r)
    path = r.root / "sv-1" / "pipeline" / "queue.json"
    raw = json.loads(path.read_text())
    raw["interrupted"] = "1"
    path.write_text(json.dumps(raw))
    await r.c.recover()   # must not raise
    assert r.c.state in ("failed", "idle")
    assert r.queue.read("sv-1") is None


# ---- the rebuild's speed per survey (0.0.63) ---------------------------------------

async def test_start_half_speed_rebuilds_at_half_and_is_kept_in_survey_json(qrig):
    r = qrig()
    await r.c.start(start_params(rebuild_speed="half"))
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    assert r.pipeline.kwargs[0].get("rebuild_rate") == 0.5
    assert r.pipeline.kwargs[0].get("rebuild_retry") is False
    record = json.loads((r.root / "sv-1" / "survey.json").read_text())
    assert record["rebuild_speed"] == "half"


@pytest.mark.parametrize("speed, rate, retry", [("full", 1.0, False), ("full_then_half", 1.0, True)])
async def test_start_full_speed_once_or_then_half(qrig, speed, rate, retry):
    r = qrig()
    await r.c.start(start_params(rebuild_speed=speed))
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-1"))
    await settle(r.c, "done")
    assert (r.pipeline.kwargs[0].get("rebuild_rate"), r.pipeline.kwargs[0].get("rebuild_retry")) == (rate, retry)


async def test_start_without_a_speed_leaves_the_device_setting(qrig):
    r = qrig()
    await r.c.start(start_params(survey_id="sv-2"))
    await settle(r.c, "recording")
    await r.c.stop(stop_params("sv-2"))
    await settle(r.c, "done")
    assert "rebuild_rate" not in r.pipeline.kwargs[-1] and "rebuild_retry" not in r.pipeline.kwargs[-1]


async def test_a_queued_survey_keeps_its_rebuild_speed(qrig):
    r = qrig()
    await recorded_and_stopped_later(r, "sv-1", rebuild_speed="half")
    assert r.queue.read("sv-1").params["rebuild_speed"] == "half"
    await r.c.process_queued("sv-1")
    await settle(r.c, "done")
    assert r.pipeline.kwargs[0].get("rebuild_rate") == 0.5
