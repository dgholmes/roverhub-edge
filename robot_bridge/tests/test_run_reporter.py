import asyncio
import json
import urllib.request

import pytest

import run_reporter
from run_reporter import RunReporter, post_run_events


def make(max_queue=500, publish=None, upload=None):
    published, uploads = [], []
    reporter = RunReporter(
        "run-1",
        publish or published.append,
        upload or (lambda run_id, events: uploads.append((run_id, list(events)))),
        lambda: "2026-10-29T00:00:00Z",
        max_queue=max_queue,
    )
    return reporter, published, uploads


def test_emit_publishes_and_queues_with_increasing_seq():
    reporter, published, _ = make()
    a = reporter.emit("run_started")
    b = reporter.emit("step_started", block_id="b1", message="hi")
    assert (a.seq, b.seq) == (0, 1)
    assert b.block_id == "b1" and b.run_id == "run-1" and b.at == "2026-10-29T00:00:00Z"
    assert published == [a, b]
    assert reporter.pending == 2


async def test_flush_clears_queue_on_success():
    reporter, _, uploads = make()
    reporter.emit("run_started")
    reporter.emit("run_ended", result="completed")
    assert await reporter.flush_once() is True
    assert reporter.pending == 0
    assert uploads[0][0] == "run-1" and len(uploads[0][1]) == 2


async def test_flush_keeps_queue_on_failure():
    def boom(run_id, events):
        raise OSError("down")

    reporter, _, _ = make(upload=boom)
    reporter.emit("run_started")
    assert await reporter.flush_once() is False
    assert reporter.pending == 1


def test_queue_keeps_lifecycle_events_on_overflow():
    reporter, _, _ = make(max_queue=3)
    reporter.emit("run_started")
    for _ in range(5):
        reporter.emit("step_done", block_id="b")
    reporter.emit("run_ended", result="completed")
    kinds = [e.kind for e in reporter._queue]
    assert kinds[0] == "run_started" and kinds[-1] == "run_ended"
    assert kinds.count("alert") == 1
    assert "step_done" in kinds
    alert = next(e for e in reporter._queue if e.kind == "alert")
    assert "step events dropped while the cloud was unreachable" in alert.message


def test_publish_failure_does_not_stop_emit():
    def boom(event):
        raise RuntimeError("mqtt down")

    reporter, _, _ = make(publish=boom)
    event = reporter.emit("run_started")
    assert event.seq == 0 and reporter.pending == 1


async def test_flush_forever_makes_final_attempt():
    reporter, _, uploads = make()
    stop = asyncio.Event()
    task = asyncio.create_task(reporter.flush_forever(stop, interval_s=0.01))
    reporter.emit("run_ended", result="completed")
    stop.set()
    await task
    assert reporter.pending == 0 and uploads


def test_post_run_events_posts_batch(monkeypatch):
    seen = {}

    class Resp:
        def __enter__(self): return self
        def __exit__(self, *a): return False
        def read(self): return b"{}"

    def fake_urlopen(request, timeout):
        seen["url"] = request.full_url
        seen["body"] = json.loads(request.data)
        seen["timeout"] = timeout
        return Resp()

    monkeypatch.setattr(urllib.request, "urlopen", fake_urlopen)
    reporter, _, _ = make()
    event = reporter.emit("run_started")
    post_run_events("http://cloud:8000/", "run-1", [event], timeout_s=3.0)
    assert seen["url"] == "http://cloud:8000/runs/run-1/events"
    assert seen["body"]["events"][0]["kind"] == "run_started"
    assert seen["timeout"] == 3.0


def test_post_run_events_raises_on_failure(monkeypatch):
    def fail(request, timeout):
        raise OSError("unreachable")

    monkeypatch.setattr(urllib.request, "urlopen", fail)
    with pytest.raises(OSError):
        post_run_events("http://cloud:8000", "run-1", [], timeout_s=1.0)


async def test_overflow_during_in_flight_upload_keeps_run_ended():
    import threading

    started, release = threading.Event(), threading.Event()
    sent = []

    def slow_upload(run_id, events):
        started.set()
        release.wait(5)
        sent.append([e.seq for e in events])

    reporter, _, _ = make(max_queue=3, upload=slow_upload)
    for _ in range(3):
        reporter.emit("step_done", block_id="b")
    task = asyncio.create_task(reporter.flush_once())
    while not started.is_set():
        await asyncio.sleep(0.001)
    reporter.emit("run_ended", result="completed")  # evicts step 0 mid-upload
    release.set()
    assert await task is True
    assert [e.kind for e in reporter._queue if e.kind == "run_ended"] == ["run_ended"]
    assert await reporter.flush_once() is True
    assert any(3 in batch for batch in sent[1:])
    assert reporter.pending == 0


async def test_gap_alert_after_upload_starts_a_new_alert():
    reporter, _, uploads = make(max_queue=2)
    reporter.emit("step_done")
    reporter.emit("step_done")
    reporter.emit("step_done")  # drops one, alert #1
    assert await reporter.flush_once() is True
    first = [e for _, evs in uploads for e in evs if e.kind == "alert"]
    assert len(first) == 1
    reporter.emit("step_done")
    reporter.emit("step_done")
    reporter.emit("step_done")  # drops again, after alert #1 was sent
    alerts = [e for e in reporter._queue if e.kind == "alert"]
    assert len(alerts) == 1 and alerts[0].seq != first[0].seq
    assert alerts[0].message.startswith("1 step events dropped")
    assert first[0].message.startswith("1 step events dropped")


async def test_flush_forever_retries_after_stop_until_drained():
    calls = []

    def flaky(run_id, events):
        calls.append(len(events))
        if len(calls) < 3:
            raise OSError("down")

    reporter, _, _ = make(upload=flaky)
    reporter.emit("run_ended", result="completed")
    stop = asyncio.Event()
    stop.set()
    await asyncio.wait_for(reporter.flush_forever(stop, interval_s=0.01), 2)
    assert reporter.pending == 0 and len(calls) == 3


async def test_gap_alert_in_flight_is_not_mutated_by_a_later_drop():
    import threading

    started, release = threading.Event(), threading.Event()

    def slow_upload(run_id, events):
        started.set()
        release.wait(5)

    reporter, _, _ = make(max_queue=2, upload=slow_upload)
    for _ in range(3):
        reporter.emit("step_done")  # third drops one -> alert A is queued
    alert_a = next(e for e in reporter._queue if e.kind == "alert")
    task = asyncio.create_task(reporter.flush_once())
    while not started.is_set():
        await asyncio.sleep(0.001)
    reporter.emit("step_done")  # another eviction while A is being sent
    release.set()
    assert await task is True
    assert alert_a.message.startswith("1 step events dropped")
    alerts = [e for e in reporter._queue if e.kind == "alert"]
    assert len(alerts) == 1
    assert alerts[0].seq != alert_a.seq
    assert alerts[0].message.startswith("1 step events dropped")
    assert alert_a.seq not in {e.seq for e in reporter._queue}


# --- Final review I3: a run the backend does not know ------------------------
import io
import urllib.error


def _http_error(code):
    return urllib.error.HTTPError("http://cloud/runs/run-1/events", code, "nope", {}, io.BytesIO(b""))


@pytest.mark.parametrize("code", [404, 422])
async def test_flush_forever_gives_up_on_a_run_the_cloud_does_not_know(code):
    calls = []

    def upload(run_id, events):
        calls.append(len(events))
        raise _http_error(code)

    reporter, _, _ = make(upload=upload)
    reporter.emit("run_started")
    reporter.emit("run_ended", result="completed")
    stop = asyncio.Event()
    stop.set()
    # Returns rather than retrying forever.
    await asyncio.wait_for(reporter.flush_forever(stop, interval_s=0.01), 1.0)
    assert calls == [2]
    assert reporter.pending == 0
    # Later events still go out live, but are not queued for an upload that
    # can never succeed.
    reporter.emit("alert", message="late")
    assert reporter.pending == 0
    assert await reporter.flush_once() is False and calls == [2]


async def test_flush_forever_stops_on_404_even_before_the_run_ends():
    def upload(run_id, events):
        raise _http_error(404)

    reporter, _, _ = make(upload=upload)
    reporter.emit("run_started")
    stop = asyncio.Event()  # never set: the run is still going
    await asyncio.wait_for(reporter.flush_forever(stop, interval_s=0.01), 1.0)
    assert reporter.pending == 0


@pytest.mark.parametrize("exc", [_http_error(500), _http_error(503), OSError("down")])
async def test_other_upload_errors_keep_retrying(exc):
    calls = []

    def upload(run_id, events):
        calls.append(1)
        if len(calls) < 3:
            raise exc

    reporter, _, _ = make(upload=upload)
    reporter.emit("run_ended", result="completed")
    stop = asyncio.Event()
    stop.set()
    await asyncio.wait_for(reporter.flush_forever(stop, interval_s=0.01), 2.0)
    assert len(calls) == 3 and reporter.pending == 0
