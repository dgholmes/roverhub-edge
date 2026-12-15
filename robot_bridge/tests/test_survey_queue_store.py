"""The survey queue's per-recording file and the auto setting (spec 6.1, 6.4)."""
from __future__ import annotations

import json
from datetime import datetime, timedelta, timezone

from survey_queue import QUEUE_FILE, QueueSetting, QueueStore


class _Clock:
    def __init__(self) -> None:
        self.t = datetime(2026, 12, 16, 9, 0, tzinfo=timezone.utc)

    def __call__(self) -> datetime:
        self.t += timedelta(seconds=1)
        return self.t


def _store(tmp_path):
    return QueueStore(tmp_path, clock=_Clock())


def test_enqueue_writes_queued_with_a_time(tmp_path):
    store = _store(tmp_path)
    entry = store.enqueue("s1", {"floor_label": "1F"})
    assert entry.state == "queued" and entry.queued_at
    assert (tmp_path / "s1" / QUEUE_FILE).is_file()
    again = store.read("s1")
    assert again is not None and again.params == {"floor_label": "1F"}
    assert again.queued_at == entry.queued_at
    # Enqueueing again keeps the original place in line.
    assert store.enqueue("s1", {}).queued_at == entry.queued_at


def test_waiting_is_oldest_first_with_front_first(tmp_path):
    store = _store(tmp_path)
    for s in ("t1", "t2", "t3"):
        store.enqueue(s, {})
    store.mark("t2", "processing")
    assert [e.survey_id for e in store.waiting()] == ["t1", "t3"]
    store.mark("t2", "queued")
    assert store.move_to_front("t3") == 1
    assert [e.survey_id for e in store.waiting()] == ["t3", "t1", "t2"]


def test_mark_sets_map_and_error(tmp_path):
    store = _store(tmp_path)
    store.enqueue("s1", {})
    store.mark("s1", "failed", error="boom")
    e = store.read("s1")
    assert e.state == "failed" and e.error == "boom"
    store.mark("s1", "processed", map_id="m1")
    assert store.read("s1").map_id == "m1"


def test_second_interruption_fails_the_recording(tmp_path):
    store = _store(tmp_path)
    store.enqueue("s1", {})
    store.mark("s1", "processing")
    first = store.interrupted("s1")
    assert first.interrupted == 1 and first.state != "failed"
    second = store.interrupted("s1")
    assert second.state == "failed"
    assert "interrupted twice" in (second.error or "")
    assert store.read("s1").state == "failed"


def test_unreadable_queue_file_reads_as_none(tmp_path):
    p = tmp_path / "s1" / QUEUE_FILE
    p.parent.mkdir(parents=True)
    p.write_text("{not json", encoding="utf-8")
    assert QueueStore(tmp_path).read("s1") is None
    assert QueueStore(tmp_path).read("missing") is None


def test_setting_persists_and_defaults(tmp_path):
    assert QueueSetting(tmp_path, True).auto is True
    assert QueueSetting(tmp_path, False).auto is False
    QueueSetting(tmp_path, True).set(False, "restart")
    again = QueueSetting(tmp_path, True)
    assert again.auto is False and again.paused_reason == "restart"
    again.set(True, None)
    assert QueueSetting(tmp_path, False).auto is True
    assert json.loads((tmp_path / "survey-queue.json").read_text()) == {
        "auto": True, "paused_reason": None}
