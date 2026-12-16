"""The survey queue runner: when a waiting recording starts (spec 6.4).

The controller is a fake that does what SurveyController.process_queued does
to the queue (marks the entry processing, is busy until the run ends) and
refuses the same way. The clock is a number the test moves; nothing sleeps.
"""
from __future__ import annotations

from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from survey_controller import SurveyRejected
from survey_queue import QueueRunner, QueueSetting, QueueStore, bag_bytes, disk_short


class _Utc:
    def __init__(self) -> None:
        self.t = datetime(2026, 12, 16, 9, 0, tzinfo=timezone.utc)

    def __call__(self) -> datetime:
        self.t += timedelta(seconds=1)
        return self.t


class _Mono:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


class FakeController:
    """busy/idle/state like SurveyController; process_queued marks the entry
    processing and stays busy until finish()."""

    def __init__(self, root: Path, store: QueueStore) -> None:
        self.survey_root = root
        self._store = store
        self.state = "idle"
        self.survey_id = None
        self.started: list = []

    @property
    def busy(self) -> bool:
        return self.state != "idle"

    @property
    def idle(self) -> bool:
        return not self.busy

    def active_survey_id(self):
        return self.survey_id if self.busy else None

    async def process_queued(self, survey_id: str) -> None:
        if self.busy:
            raise SurveyRejected("REJECTED_SURVEY_BUSY", "busy")
        if not (self.survey_root / survey_id / "bag" / "a.mcap").exists():
            raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING", "gone")
        self._store.mark(survey_id, "processing")
        self.state, self.survey_id = "processing", survey_id
        self.started.append(survey_id)

    def finish(self) -> None:
        self._store.mark(self.survey_id, "processed", map_id="m")
        self.state = "idle"


def _recording(root: Path, store: QueueStore, survey_id: str, bag: bool = True) -> None:
    (root / survey_id).mkdir(parents=True, exist_ok=True)
    if bag:
        (root / survey_id / "bag").mkdir(exist_ok=True)
        (root / survey_id / "bag" / "a.mcap").write_bytes(b"x" * 100)
    store.enqueue(survey_id, {})


class Rig:
    def __init__(self, tmp_path: Path, auto: bool = True, blocker=None) -> None:
        self.root = tmp_path / "surveys"
        self.root.mkdir(parents=True)
        self.store = QueueStore(self.root, clock=_Utc())
        self.setting = QueueSetting(tmp_path / "state", auto)
        self.controller = FakeController(self.root, self.store)
        self.clock = _Mono()
        self.blocker = blocker
        self.changes = 0
        self.runner = self.make_runner()

    def make_runner(self) -> QueueRunner:
        return QueueRunner(self.controller, self.store, self.setting, lambda: self.blocker, idle_s=120.0,
                           clock=self.clock, on_change=self._changed)

    def _changed(self) -> None:
        self.changes += 1

    async def at(self, t: float) -> None:
        self.clock.t = t
        await self.runner.tick()


async def test_starts_the_oldest_after_the_idle_wait(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    _recording(rig.root, rig.store, "b")
    await rig.at(0.0)
    await rig.at(119.0)
    assert rig.controller.started == []
    await rig.at(120.0)
    assert rig.controller.started == ["a"]


async def test_any_blocker_resets_the_idle_wait(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    await rig.at(0.0)
    rig.blocker = "mission"
    await rig.at(100.0)
    assert rig.runner.blocked_reason == "mission"
    rig.blocker = None
    await rig.at(101.0)
    await rig.at(220.0)
    assert rig.controller.started == []
    await rig.at(221.0)
    assert rig.controller.started == ["a"]
    assert rig.runner.blocked_reason is None


async def test_auto_off_starts_nothing_but_process_now_does(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    _recording(rig.root, rig.store, "b")
    assert rig.runner.set_auto(False) == {"auto": False}
    assert rig.setting.auto is False
    await rig.at(0.0)
    await rig.at(500.0)
    assert rig.controller.started == []
    assert rig.runner.blocked_reason == "paused"
    result = await rig.runner.process_now("b")
    assert result["started"] is True
    assert rig.controller.started == ["b"]


async def test_process_now_while_another_runs_queues_it_first(tmp_path):
    rig = Rig(tmp_path)
    for s in ("a", "b", "c"):
        _recording(rig.root, rig.store, s)
    await rig.at(0.0)
    await rig.at(120.0)
    assert rig.controller.started == ["a"]
    assert await rig.runner.process_now("c") == {"queued_position": 1, "started": False}
    await rig.at(130.0)
    assert rig.controller.started == ["a"]
    rig.controller.finish()
    # As soon as A ends: no idle wait for a Process now.
    await rig.at(131.0)
    assert rig.controller.started == ["a", "c"]


async def test_process_now_ignores_battery_but_not_surveying(tmp_path):
    rig = Rig(tmp_path, blocker="battery")
    _recording(rig.root, rig.store, "a")
    _recording(rig.root, rig.store, "b")
    await rig.at(0.0)
    await rig.at(500.0)
    assert rig.controller.started == []
    assert rig.runner.blocked_reason == "battery"
    assert (await rig.runner.process_now("b"))["started"] is True
    assert rig.controller.started == ["b"]

    rig2 = Rig(tmp_path / "two")
    _recording(rig2.root, rig2.store, "a")
    rig2.controller.state, rig2.controller.survey_id = "recording", "new"
    result = await rig2.runner.process_now("a")
    assert result["started"] is False
    assert rig2.controller.started == []
    await rig2.at(10.0)
    assert rig2.runner.blocked_reason == "surveying"


async def test_a_vanished_recording_is_failed_and_skipped(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a", bag=False)
    _recording(rig.root, rig.store, "b")
    await rig.at(0.0)
    before = rig.changes
    await rig.at(120.0)
    entry = rig.store.read("a")
    assert entry is not None and entry.state == "failed" and entry.error == "the recording is gone"
    assert rig.controller.started == ["b"]
    assert rig.changes > before


async def test_a_vanished_folder_is_not_brought_back(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    await rig.at(0.0)
    head = rig.store.waiting()[0]
    # The folder goes between the queue scan and the start.
    import shutil
    shutil.rmtree(rig.root / "a")
    rig.store.waiting = lambda: [head]  # type: ignore[method-assign]
    await rig.at(120.0)
    assert not (rig.root / "a").exists()
    assert rig.controller.started == []


async def test_a_runner_exception_does_not_end_the_loop(tmp_path, caplog):
    rig = Rig(tmp_path)
    calls = []

    async def boom() -> None:
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("bad tick")
        rig.runner._stop_for_test.set()

    rig.runner.tick = boom  # type: ignore[method-assign]
    import asyncio
    rig.runner._stop_for_test = asyncio.Event()
    rig.runner.poll_s = 0.0
    await asyncio.wait_for(rig.runner.run(rig.runner._stop_for_test), timeout=2.0)
    assert len(calls) == 2
    assert "bad tick" in caplog.text


async def test_restart_with_queue_and_nothing_interrupted_keeps_auto(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    _recording(rig.root, rig.store, "b")
    # A new bridge: a new runner over the same store and setting.
    rig.clock.t = 1000.0
    runner = rig.make_runner()
    rig.runner = runner
    assert rig.setting.auto is True
    await rig.at(1000.0)
    await rig.at(1119.0)
    assert rig.controller.started == []
    await rig.at(1120.0)
    assert rig.controller.started == ["a"]


async def test_interrupted_run_pauses_auto_with_a_reason(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    before = rig.changes
    rig.runner.on_interrupted_run("a")
    assert rig.setting.auto is False
    assert rig.setting.paused_reason == "restart"
    # The console says why (spec 6): a restart, not the operator.
    assert rig.runner.blocked_reason == "restarted"
    assert rig.changes > before
    await rig.at(500.0)
    assert rig.controller.started == []


async def test_set_auto_true_clears_the_reason(tmp_path):
    rig = Rig(tmp_path)
    rig.runner.on_interrupted_run("a")
    rig.runner.set_auto(True)
    assert rig.setting.auto is True and rig.setting.paused_reason is None
    assert rig.runner.blocked_reason is None


async def test_restarted_survives_ticks_and_a_new_runner_and_pause_by_operator_says_paused(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    rig.runner.on_interrupted_run("a")
    await rig.at(10.0)
    assert rig.runner.blocked_reason == "restarted"
    # The next bridge start (a new runner) still says why.
    assert rig.make_runner().blocked_reason == "restarted"
    rig.runner.set_auto(True)
    rig.runner.set_auto(False)
    assert rig.runner.blocked_reason == "paused"
    await rig.at(20.0)
    assert rig.runner.blocked_reason == "paused"


async def test_note_activity_restarts_the_idle_wait(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    await rig.at(0.0)
    rig.clock.t = 100.0
    rig.runner.note_activity()   # the operator drove at t=100
    await rig.at(200.0)
    assert rig.controller.started == []
    await rig.at(220.0)
    assert rig.controller.started == ["a"]


async def test_note_activity_does_not_delay_a_pending_process_now(tmp_path):
    rig = Rig(tmp_path, blocker="mission")
    _recording(rig.root, rig.store, "a")
    assert (await rig.runner.process_now("a"))["started"] is False
    rig.blocker = None
    rig.runner.note_activity()
    await rig.at(1.0)
    assert rig.controller.started == ["a"]


async def test_its_own_run_is_not_surveying(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    _recording(rig.root, rig.store, "b")
    await rig.at(0.0)
    await rig.at(120.0)
    await rig.at(125.0)
    assert rig.runner.blocked_reason is None


async def test_process_now_refusals(tmp_path):
    rig = Rig(tmp_path)
    with pytest.raises(SurveyRejected) as unknown:
        await rig.runner.process_now("nope")
    assert unknown.value.code == "REJECTED_SURVEY_UNKNOWN"
    with pytest.raises(SurveyRejected) as bad:
        await rig.runner.process_now("../x")
    assert bad.value.code == "REJECTED_SURVEY_UNKNOWN"
    (rig.root / "empty").mkdir()
    with pytest.raises(SurveyRejected) as gone:
        await rig.runner.process_now("empty")
    assert gone.value.code == "REJECTED_SURVEY_NO_RECORDING"


async def test_process_now_on_a_failed_recording_keeps_its_params(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    rig.store.enqueue("a", {"floor_label": "2F"})
    rig.store.mark("a", "failed", error="boom")
    result = await rig.runner.process_now("a")
    assert result["started"] is True
    entry = rig.store.read("a")
    assert entry.params == {"floor_label": "2F"}


async def test_process_now_on_the_running_one_changes_nothing(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    await rig.at(0.0)
    await rig.at(120.0)
    result = await rig.runner.process_now("a")
    assert result == {"queued_position": 0, "started": False}
    assert rig.store.read("a").state == "processing"


async def test_on_change_fires_only_on_a_real_change(tmp_path):
    rig = Rig(tmp_path, blocker="mission")
    _recording(rig.root, rig.store, "a")
    await rig.at(0.0)
    first = rig.changes
    for t in (5.0, 10.0, 15.0):
        await rig.at(t)
    assert rig.changes == first


def test_disk_short_counts_ten_percent_of_the_bag(tmp_path):
    sdir = tmp_path / "s"
    (sdir / "bag").mkdir(parents=True)
    (sdir / "bag" / "a.mcap").write_bytes(b"\0" * 1000)
    assert bag_bytes(sdir) == 1000
    gb = 1e9
    # 10 GB bag -> 1 GB margin on top of 2 GB.
    assert disk_short(2.9, 2.0, 10 * gb) is True
    assert disk_short(3.1, 2.0, 10 * gb) is False
    assert disk_short(None, 2.0, 10 * gb) is False


# ---- main's blockers --------------------------------------------------------------------------

def _blockers(tmp_path, **kw):
    import main

    store = QueueStore(tmp_path)
    state = {"run": False, "walk": False, "battery": 80.0, "free": 100.0}
    state.update(kw.pop("state", {}))
    fn = main.make_survey_queue_blockers(
        active_run=lambda: state["run"], walking=lambda: state["walk"], battery=lambda: state["battery"],
        min_battery_pct=kw.pop("min_battery_pct", 15.0), store=store,
        min_free_gb=2.0, disk_free=lambda _p: state["free"])
    return fn, state, store


def test_main_blockers_in_order_with_battery_last(tmp_path):
    fn, state, store = _blockers(tmp_path)
    assert fn() is None
    state["battery"] = None
    assert fn() == "battery"
    state["walk"] = True
    assert fn() == "walking"
    state["run"] = True
    assert fn() == "mission"


def test_main_blockers_battery_off_when_gating_is_off(tmp_path):
    fn, state, _ = _blockers(tmp_path, min_battery_pct=0.0, state={"battery": None})
    assert fn() is None


def test_main_blockers_disk_counts_the_next_bag(tmp_path):
    fn, state, store = _blockers(tmp_path, state={"free": 2.05})
    # Nothing waiting: the disk holds nothing back.
    assert fn() is None
    (tmp_path / "a" / "bag").mkdir(parents=True)
    with open(tmp_path / "a" / "bag" / "a.mcap", "wb") as f:
        f.truncate(1_000_000_000)  # sparse: 1 GB bag -> 0.1 GB margin
    store.enqueue("a", {})
    assert fn() == "disk"
    state["free"] = 2.2
    assert fn() is None


async def test_process_now_with_bad_params_fails_it_and_says_why(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")

    async def refuse(survey_id):
        raise SurveyRejected("REJECTED_INVALID_PARAMS", "the queued params are not valid")

    rig.controller.process_queued = refuse
    with pytest.raises(SurveyRejected) as refused:
        await rig.runner.process_now("a")
    assert refused.value.code == "REJECTED_INVALID_PARAMS"
    assert rig.store.read("a").state == "failed"


async def test_a_process_now_the_controller_cannot_start_is_not_retried(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    calls = []

    async def refuse(survey_id):
        calls.append(survey_id)
        raise SurveyRejected("REJECTED_PIPELINE_UNAVAILABLE", "no pipeline")

    rig.controller.process_queued = refuse
    rig.runner.set_auto(False)
    with pytest.raises(SurveyRejected) as refused:
        await rig.runner.process_now("a")
    assert refused.value.code == "REJECTED_PIPELINE_UNAVAILABLE"
    for t in (5.0, 10.0, 15.0):
        await rig.at(t)
    assert calls == ["a"]
    assert rig.store.read("a").state == "queued"


def test_main_blockers_never_wait_for_a_copy(tmp_path):
    """I1: an upload backlog must not starve the queue. make_survey_queue_blockers
    takes no uploading callable, and Process now ignores only the battery."""
    import inspect

    import main
    from survey_queue import PROCESS_NOW_IGNORES

    assert "uploading" not in inspect.signature(main.make_survey_queue_blockers).parameters
    assert PROCESS_NOW_IGNORES == ("battery",)


async def test_a_pending_process_now_starts_when_the_run_ends(tmp_path):
    rig = Rig(tmp_path)
    _recording(rig.root, rig.store, "a")
    _recording(rig.root, rig.store, "b")
    await rig.at(0.0)
    await rig.at(120.0)
    assert await rig.runner.process_now("b") == {"queued_position": 1, "started": False}
    rig.controller.finish()
    await rig.at(121.0)
    assert rig.controller.started == ["a", "b"]


async def test_process_now_still_waits_for_disk_and_mission(tmp_path):
    for reason in ("disk", "mission", "walking"):
        rig = Rig(tmp_path / reason, blocker=reason)
        _recording(rig.root, rig.store, "a")
        assert (await rig.runner.process_now("a"))["started"] is False
        assert rig.runner.blocked_reason == reason
        await rig.at(10.0)
        assert rig.controller.started == []


# ---- main's command hook (I4) and the restart word -----------------------------------------

def test_every_command_but_the_queues_own_is_activity():
    import main

    for kind in ("DRIVE", "SET_STATE", "START_SURVEY", "NAV_GOTO", "ESTOP"):
        assert main.survey_queue_activity(kind) is True
    assert main.survey_queue_activity("PROCESS_SURVEY_NOW") is False
    assert main.survey_queue_activity("SET_SURVEY_QUEUE") is False


def test_main_calls_note_activity_from_the_command_path():
    """on_command_bytes runs on paho's thread: the runner is reached through
    call_soon_threadsafe, next to idle.record_command()."""
    import inspect

    import main

    src = inspect.getsource(main)
    hook = src.index("idle.record_command()")
    assert "survey_queue[0].note_activity" in src[hook:hook + 900]
    assert "call_soon_threadsafe(survey_queue[0].note_activity)" in src


def test_restarted_falls_back_to_paused_on_an_older_shared(monkeypatch):
    import typing

    import main

    assert main.survey_queue_block_word("restarted") == "restarted"
    assert main.survey_queue_block_word("mission") == "mission"
    assert main.survey_queue_block_word(None) is None
    real = typing.get_args
    monkeypatch.setattr(typing, "get_args", lambda t: tuple(a for a in real(t) if a != "restarted"))
    assert main.survey_queue_block_word("restarted") == "paused"
