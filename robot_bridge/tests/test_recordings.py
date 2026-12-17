"""Survey recordings on the device (0.0.29): listed in the registration, Keep, Delete.

recordings.py scans <SURVEY_ROOT> for the registration's `recordings` and
`disk_free_gb`; SET_SURVEY_KEEP writes or removes the KEEP file retention
honours; DELETE_SURVEY_RECORDING removes the recording (bag/, cameras/,
map.pcd, pipeline/rebuild/) and keeps the results and survey.json."""
import asyncio
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

import recordings
import survey_controller as sc
from command_sender import CommandSender
from connection_manager import ConnectionManager
from safety_manager import (
    BATTERY_ALWAYS_COMMAND_TYPES,
    MISSION_FORBIDDEN_STEP_TYPES,
    SETTING_COMMAND_TYPES,
    SafetyManager,
)
from shared.schemas import survey as schema
from shared.schemas.bridge_status import MAX_KEPT_RECORDINGS, BridgeRegistration
from shared.schemas.commands import WIRED_COMMAND_TYPES, Command
from tests.test_command_sender import _StubAdapter
from tests.test_connection_manager import _FakeMqttClient
from tests.test_survey_controller import FakePipeline, FakeRunner, settle, start_params


def survey(root: Path, survey_id: str, started_at: str = "2026-11-20T02:33:33+00:00", bag=True,
           cameras=False, keep=False, results=True, rebuild=True) -> Path:
    """A survey as Stop & save and the pipeline leave it."""
    sdir = root / survey_id
    sdir.mkdir(parents=True)
    (sdir / "survey.json").write_text(json.dumps({"survey_id": survey_id, "name": "Office",
                                                  "started_at": started_at}))
    (sdir / "map.pcd").write_bytes(b"P" * 300)
    if bag:
        (sdir / "bag").mkdir()
        (sdir / "bag" / "bag_0.mcap").write_bytes(b"x" * 1000)
    if cameras:
        (sdir / "cameras").mkdir()
        (sdir / "cameras" / "cameras_0.mcap").write_bytes(b"c" * 500)
    if keep:
        (sdir / "KEEP").write_text("")
    if results:
        (sdir / "pipeline").mkdir()
        (sdir / "pipeline" / "result.json").write_text("{}")
        (sdir / "pipeline" / "cloud.pcd").write_bytes(b"C" * 100)
    if rebuild:
        (sdir / "pipeline" / "rebuild").mkdir(parents=True, exist_ok=True)
        (sdir / "pipeline" / "rebuild" / "map.pcd").write_bytes(b"R" * 200)
        (sdir / "pipeline" / "rebuild" / "rebuild.json").write_text("{}")
    return sdir


def size_of(path: Path) -> int:
    return sum(p.stat().st_size for p in path.rglob("*") if p.is_file())


# ---- scan --------------------------------------------------------------------------------

def test_scan_lists_newest_first_with_sizes_and_flags(tmp_path):
    old = survey(tmp_path, "sv-old", started_at="2026-11-18T01:00:00+00:00", cameras=True, keep=True)
    new = survey(tmp_path, "sv-new", started_at="2026-11-20T01:00:00+00:00", bag=False)
    (tmp_path / "not-a-survey").mkdir()
    (tmp_path / ".hidden").mkdir()

    listed = recordings.scan(tmp_path, active="sv-new")

    assert [r["survey_id"] for r in listed] == ["sv-new", "sv-old"]
    first, second = listed
    assert first == {"survey_id": "sv-new", "bytes": size_of(new), "has_bag": False, "has_cameras": False,
                     "keep": False, "processing": True, "started_at": "2026-11-20T01:00:00+00:00",
                     "queue_state": "none", "queued_at": None, "map_id": None, "error": None,
                     "name": "Office", "duration_s": None, "queue_position": None,
                     # 0.0.62 (robot storage)
                     "site_id": None, "cameras": None,
                     "camera_bytes": 0, "lidar_bytes": 300, "copy_state": "none", "copy_verified_at": None,
                     "copy_has_cameras": None}
    assert second == {"survey_id": "sv-old", "bytes": size_of(old), "has_bag": True, "has_cameras": True,
                      "keep": True, "processing": False, "started_at": "2026-11-18T01:00:00+00:00",
                      "queue_state": "none", "queued_at": None, "map_id": None, "error": None,
                      "name": "Office", "duration_s": None, "queue_position": None,
                      # 0.0.62 (robot storage)
                      "site_id": None, "cameras": None,
                      "camera_bytes": 500, "lidar_bytes": 1300, "copy_state": "none", "copy_verified_at": None,
                      "copy_has_cameras": None}


def test_scan_marks_a_survey_another_process_is_running(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    (sdir / "pipeline" / ".running").write_text("123")
    assert recordings.scan(tmp_path, active=None)[0]["processing"] is True
    stale = time.time() - 7 * 3600
    os.utime(sdir / "pipeline" / ".running", (stale, stale))
    assert recordings.scan(tmp_path, active=None)[0]["processing"] is False


def test_scan_of_a_survey_recorded_by_hand_dates_it_from_its_bag(tmp_path):
    sdir = tmp_path / "hand-1"
    (sdir / "bag").mkdir(parents=True)
    (sdir / "bag" / "x.mcap").write_bytes(b"x")
    (entry,) = recordings.scan(tmp_path, active=None)
    assert entry["has_bag"] is True and entry["started_at"].endswith("+00:00")


def test_scan_caps_at_20(tmp_path):
    for day in range(1, 26):
        survey(tmp_path, f"sv-{day:02d}", started_at=f"2026-10-{day:02d}T01:00:00+00:00", rebuild=False)
    listed = recordings.scan(tmp_path, active=None)
    assert len(listed) == MAX_KEPT_RECORDINGS == 20
    assert listed[0]["survey_id"] == "sv-25" and listed[-1]["survey_id"] == "sv-06"


def _queue(sdir: Path, state: str, **extra) -> None:
    (sdir / "pipeline").mkdir(exist_ok=True)
    (sdir / "pipeline" / "queue.json").write_text(json.dumps({"state": state, **extra}))


def test_scan_reports_queue_state(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    _queue(sdir, "failed", queued_at="2026-12-16T01:00:00+00:00", map_id="m1", error="x" * 500)
    (entry,) = recordings.scan(tmp_path, active=None)
    assert entry["queue_state"] == "failed"
    assert entry["queued_at"] == "2026-12-16T01:00:00+00:00"
    assert entry["map_id"] == "m1"
    assert len(entry["error"]) == 300


def test_scan_without_queue_file_says_none(tmp_path):
    survey(tmp_path, "sv-1")
    (entry,) = recordings.scan(tmp_path, active=None)
    assert entry["queue_state"] == "none" and entry["queued_at"] is None


def test_scan_of_a_corrupt_queue_file_says_none(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    (sdir / "pipeline" / "queue.json").write_text("{nope")
    assert recordings.scan(tmp_path, active=None)[0]["queue_state"] == "none"


@pytest.mark.parametrize("state", ["queued", "processing"])
def test_queued_recordings_are_never_cut_by_the_limit(tmp_path, state):
    for day in range(1, 23):
        sdir = survey(tmp_path, f"sv-{day:02d}", started_at=f"2026-10-{day:02d}T01:00:00+00:00", rebuild=False)
        if day == 1:
            _queue(sdir, state, queued_at="2026-12-16T01:00:00+00:00")
    listed = recordings.scan(tmp_path, active=None, limit=20)
    ids = [r["survey_id"] for r in listed]
    assert len(listed) == 20 and "sv-01" in ids
    assert ids[0] == "sv-22" and "sv-02" not in ids


def test_scan_of_a_missing_root_is_empty(tmp_path):
    assert recordings.scan(tmp_path / "nope", active=None) == []


def test_disk_free_is_in_gb(tmp_path):
    free = recordings.disk_free_gb(tmp_path / "not-yet")
    assert isinstance(free, float) and free > 0


# ---- delete -----------------------------------------------------------------------------

def test_delete_removes_bag_cameras_map_and_rebuild_but_keeps_results(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    (sdir / "front_cameras").mkdir()
    (sdir / "front_cameras" / "c.mcap").write_bytes(b"c" * 50)
    before = size_of(sdir)
    kept = sum((sdir / name).stat().st_size
               for name in ("survey.json", "pipeline/result.json", "pipeline/cloud.pcd"))

    # Not on the server: confirmed (0.0.62; test_robot_storage has the refusal).
    freed = recordings.delete_recording(tmp_path, "sv-1", allow_uncopied=True)

    for gone in ("bag", "cameras", "front_cameras", "map.pcd", "pipeline/rebuild"):
        assert not (sdir / gone).exists(), gone
    assert (sdir / "survey.json").is_file()
    assert (sdir / "pipeline" / "result.json").is_file()
    assert (sdir / "pipeline" / "cloud.pcd").is_file()
    assert freed == before - kept == before - size_of(sdir)
    # still listed, with its results, but no recording
    (entry,) = recordings.scan(tmp_path, active=None)
    assert entry["has_bag"] is False and entry["has_cameras"] is False
    # a repeat (a late duplicate command) frees nothing and is not an error
    assert recordings.delete_recording(tmp_path, "sv-1") == 0


def test_delete_refused_for_the_active_or_processing_survey(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    before = sorted(str(p) for p in sdir.rglob("*"))
    with pytest.raises(sc.SurveyRejected) as err:
        recordings.delete_recording(tmp_path, "sv-1", active="sv-1")
    assert err.value.code == "REJECTED_SURVEY_ACTIVE"
    # processed by another process (the CLI): its run marker is fresh
    (sdir / "pipeline" / ".running").write_text("123")
    before = sorted(str(p) for p in sdir.rglob("*"))
    with pytest.raises(sc.SurveyRejected) as err:
        recordings.delete_recording(tmp_path, "sv-1", active=None)
    assert err.value.code == "REJECTED_SURVEY_ACTIVE"
    assert sorted(str(p) for p in sdir.rglob("*")) == before


def test_delete_unknown_or_unsafe_survey(tmp_path):
    with pytest.raises(sc.SurveyRejected) as err:
        recordings.delete_recording(tmp_path, "sv-missing")
    assert err.value.code == "REJECTED_SURVEY_UNKNOWN"
    (tmp_path.parent / "outside").mkdir(exist_ok=True)
    for bad in ("../outside", "..", "a/b", ".hidden"):
        with pytest.raises(sc.SurveyRejected) as err:
            recordings.delete_recording(tmp_path, bad)
        assert err.value.code == "REJECTED_INVALID_PARAMS"


# ---- keep ---------------------------------------------------------------------------------

def test_keep_writes_and_removes_the_keep_file(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    recordings.set_keep(tmp_path, "sv-1", True)
    assert (sdir / "KEEP").is_file()
    assert recordings.scan(tmp_path, active=None)[0]["keep"] is True
    recordings.set_keep(tmp_path, "sv-1", True)  # idempotent
    recordings.set_keep(tmp_path, "sv-1", False)
    assert not (sdir / "KEEP").exists()
    recordings.set_keep(tmp_path, "sv-1", False)  # idempotent
    with pytest.raises(sc.SurveyRejected) as err:
        recordings.set_keep(tmp_path, "sv-2", True)
    assert err.value.code == "REJECTED_SURVEY_UNKNOWN"
    assert not (tmp_path / "sv-2").exists()


def test_keep_and_unkeep_are_fsynced_in_the_survey_directory(tmp_path, monkeypatch):
    """Final review M3: the KEEP file's creation or removal survives a power
    cut (retention would otherwise delete a recording the operator kept)."""
    import site_choice

    synced = []
    monkeypatch.setattr(site_choice, "fsync_directory", lambda d: synced.append(Path(d)))
    sdir = survey(tmp_path, "sv-1")
    recordings.set_keep(tmp_path, "sv-1", True)
    assert synced == [sdir]
    recordings.set_keep(tmp_path, "sv-1", False)
    assert synced == [sdir, sdir]


def test_retention_honours_the_keep_file_set_keep_writes(tmp_path):
    from survey_pipeline import retention

    import recording_upload

    for day in range(1, 4):
        sdir = survey(tmp_path, f"sv-{day}", started_at=f"2026-11-0{day}T01:00:00+00:00")
        # every recording copied to the server: the disk being short decides
        files = retention.copy_files(sdir)
        hashes = recording_upload.file_hashes(sdir, files)
        recording_upload.write_marker(sdir, "http://cloud", [
            {"path": rel, "size": hashes[rel]["size"], "sha256": hashes[rel]["sha256"]} for rel in files])
    recordings.set_keep(tmp_path, "sv-1", True)
    gone = retention.plan(tmp_path, keep_results=20, min_free_keep_bytes=10**12, free_bytes=0)
    assert [a["survey"] for a in gone] == ["sv-2", "sv-3"]


# ---- the controller ------------------------------------------------------------------------

@pytest.fixture
def rig(tmp_path):
    pipeline = FakePipeline()
    controller = sc.SurveyController(
        schema=schema, robot_id="robot-x", site_id="site-x", runner=FakeRunner(),
        nav_pause=sc.NavPause(tmp_path / "state" / "nav.pause", boot_id=lambda: "boot-1"),
        survey_root=tmp_path / "surveys", state_file=tmp_path / "state" / "survey-active.json",
        publish_status=lambda _s: None, publish_map=lambda _f: None, map_spawner=None,
        pipeline=pipeline, lidar_processes=lambda: [], disk_free_gb=lambda _p: 50.0, poll_s=0.01)
    return SimpleNamespace(c=controller, root=tmp_path / "surveys", pipeline=pipeline)


async def test_controller_knows_the_active_survey_and_refuses_deleting_it(rig):
    assert rig.c.active_survey_id() is None
    assert rig.c.survey_root == rig.root
    await rig.c.start(start_params(survey_id="sv-2"))
    await settle(rig.c, "recording")
    assert rig.c.active_survey_id() == "sv-2"
    with pytest.raises(sc.SurveyRejected) as err:
        await rig.c.delete_recording(schema.SurveyIdParams(survey_id="sv-2"))
    assert err.value.code == "REJECTED_SURVEY_ACTIVE"
    assert (rig.root / "sv-2").is_dir()
    # another survey's recording may go while this one records
    survey(rig.root, "sv-1")
    result = await rig.c.delete_recording(schema.DeleteRecordingParams(survey_id="sv-1", allow_uncopied=True))
    assert result["survey_id"] == "sv-1" and result["bytes_freed"] > 0
    assert (await rig.c.set_survey_keep(schema.SetSurveyKeepParams(survey_id="sv-1", keep=True))
            == {"survey_id": "sv-1", "keep": True})


# ---- the commands ---------------------------------------------------------------------------

class FakeSurvey:
    def __init__(self, reject=None):
        self.reject = reject
        self.calls = []
        self.lidar_held = False

    async def set_survey_keep(self, params, by=None):
        self.calls.append(("keep", params, by))
        if self.reject:
            raise sc.SurveyRejected(*self.reject)
        return {"survey_id": params.survey_id, "keep": params.keep}

    async def delete_recording(self, params, by=None):
        self.calls.append(("delete", params, by))
        if self.reject:
            raise sc.SurveyRejected(*self.reject)
        return {"survey_id": params.survey_id, "bytes_freed": 1234}


def _cmd(kind, params, by="operator-1"):
    return Command(command_id="c-k", robot_id="robot-dev-01", type=kind, label=kind, params=params,
                   initiated_by=by)


def _sender(make_config, survey, sdk_connected=True, battery=80.0, changed=None):
    safety = SafetyManager(make_config())
    adapter = _StubAdapter(raise_on_get_state=not sdk_connected)
    sender = CommandSender(adapter, safety, lambda _a: None, battery_percent_provider=lambda: battery,
                           survey=survey, survey_unavailable_reason=None if survey else "no survey.py",
                           recordings_changed=changed)
    return sender


@pytest.mark.parametrize("kind", ["SET_SURVEY_KEEP", "DELETE_SURVEY_RECORDING"])
def test_keep_and_delete_are_wired_settings_and_never_mission_steps(make_config, kind):
    assert kind in WIRED_COMMAND_TYPES
    assert kind in MISSION_FORBIDDEN_STEP_TYPES
    assert kind in BATTERY_ALWAYS_COMMAND_TYPES
    assert kind in SETTING_COMMAND_TYPES
    safety = SafetyManager(make_config())
    assert safety.check(kind, False, None).approved
    safety.acquire_control("operator-1")
    assert safety.check(kind, True, 80.0, initiated_by="operator-2").approved
    assert safety.check(kind, True, 80.0, initiated_by="mission:run-1").rejection_code \
        == "REJECTED_NOT_ALLOWED_IN_MISSION"
    safety.trigger_estop()
    assert safety.check(kind, True, 80.0).rejection_code == "REJECTED_ESTOP"


async def test_keep_and_delete_reach_the_controller_and_say_the_list_changed(make_config):
    survey_ = FakeSurvey()
    pokes = []
    sender = _sender(make_config, survey_, changed=lambda: pokes.append(1))
    result = await sender.handle_command(_cmd("SET_SURVEY_KEEP", {"survey_id": "sv-1", "keep": True}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"survey_id": "sv-1", "keep": True}
    result = await sender.handle_command(_cmd("DELETE_SURVEY_RECORDING", {"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"survey_id": "sv-1", "bytes_freed": 1234}
    assert [c[0] for c in survey_.calls] == ["keep", "delete"]
    assert survey_.calls[1][2] == "operator-1"
    assert len(pokes) == 2


async def test_refusals_reach_the_ack(make_config):
    pokes = []
    sender = _sender(make_config, FakeSurvey(reject=("REJECTED_SURVEY_ACTIVE", "survey 'sv-1' is recording")),
                     changed=lambda: pokes.append(1))
    result = await sender.handle_command(_cmd("DELETE_SURVEY_RECORDING", {"survey_id": "sv-1"}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason == "REJECTED_SURVEY_ACTIVE: survey 'sv-1' is recording"
    result = await sender.handle_command(_cmd("SET_SURVEY_KEEP", {"survey_id": "sv-1"}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    sender = _sender(make_config, None)
    result = await sender.handle_command(_cmd("DELETE_SURVEY_RECORDING", {"survey_id": "sv-1"}))
    assert result.failure_reason.startswith("REJECTED_SURVEY_UNAVAILABLE")


async def test_delete_runs_with_the_robot_link_down(make_config):
    sender = _sender(make_config, FakeSurvey(), sdk_connected=False, battery=None)
    result = await sender.handle_command(_cmd("DELETE_SURVEY_RECORDING", {"survey_id": "sv-1"}))
    assert result.current_stage == "execution_completed", result.failure_reason


# ---- the registration -----------------------------------------------------------------------

def test_registration_carries_recordings(make_config, tmp_path):
    survey(tmp_path, "sv-1", cameras=True, keep=True)
    fake = _FakeMqttClient()
    connection = ConnectionManager(make_config(), lambda: fake)
    # nothing scanned yet: an empty list and "not reported"
    connection.publish_registration("quad")
    payload = json.loads(fake.published[-1][1])
    assert payload["recordings"] == [] and payload["disk_free_gb"] is None
    connection.recordings = recordings.scan(tmp_path, active=None)
    connection.disk_free_gb = recordings.disk_free_gb(tmp_path)
    connection.publish_registration("quad")
    payload = json.loads(fake.published[-1][1])
    registration = BridgeRegistration.model_validate(payload)
    (kept,) = registration.recordings
    assert kept.survey_id == "sv-1" and kept.has_bag and kept.has_cameras and kept.keep
    assert registration.disk_free_gb == connection.disk_free_gb > 0


async def test_watcher_republishes_only_when_the_scan_changes(tmp_path):
    survey(tmp_path, "sv-1")
    published = []
    active = {"id": None}
    watcher = recordings.RecordingsWatcher(
        tmp_path, active=lambda: active["id"], on_change=lambda recs, free: published.append((recs, free)),
        interval_s=3600.0, disk_free=lambda _root: 12.345)
    stop = asyncio.Event()
    task = asyncio.ensure_future(watcher.run(stop))
    for _ in range(100):
        await asyncio.sleep(0.01)
        if published:
            break
    ((recs, free),) = published
    assert [r["survey_id"] for r in recs] == ["sv-1"] and free == 12.3
    watcher.poke()  # nothing changed: nothing published
    await asyncio.sleep(0.05)
    assert len(published) == 1
    active["id"] = "sv-1"  # the survey is processed again
    watcher.poke()
    for _ in range(100):
        await asyncio.sleep(0.01)
        if len(published) == 2:
            break
    assert published[-1][0][0]["processing"] is True
    stop.set()
    await asyncio.wait_for(task, 1.0)


async def test_watcher_keeps_going_when_a_scan_fails(tmp_path):
    calls = []

    def broken(_root):
        calls.append(1)
        raise OSError("disk gone")

    watcher = recordings.RecordingsWatcher(tmp_path, active=lambda: None, on_change=lambda *_: None,
                                           interval_s=0.01, disk_free=broken)
    stop = asyncio.Event()
    task = asyncio.ensure_future(watcher.run(stop))
    for _ in range(100):
        await asyncio.sleep(0.01)
        if len(calls) >= 2:
            break
    stop.set()
    await asyncio.wait_for(task, 1.0)
    assert len(calls) >= 2


def test_main_wires_the_watcher_into_the_registration_the_sender_and_the_loop():
    """run() needs a robot and a broker; its wiring is read from source, as
    test_survey_wiring does for the survey."""
    import inspect

    import main

    src = inspect.getsource(main.run)
    assert "RecordingsWatcher(survey.survey_root, survey.active_survey_id, on_recordings," in src
    # 0.0.62: with the storage report, which the registration carries too.
    assert "storage=storage_reporter.report" in src and "connection.storage = storage" in src
    # a scan that changed sets the registration's fields and sends it again
    assert "connection.recordings = kept" in src and "connection.disk_free_gb = disk_free_gb" in src
    on_recordings = src[src.index("def on_recordings("):src.index("storage_reporter = StorageReporter(")]
    assert "publish_registration()" in on_recordings
    # poked after every survey or recording command, and when the survey's state changes
    assert "recordings_changed=recordings_watcher.poke if recordings_watcher is not None else None," in src
    assert "recordings_watcher.poke()" in src[src.index("def publish_survey_status("):]
    assert "recordings_watcher.run(drive_stop)" in src


# ---- 0.0.60's waiting list: name, length and place in line --------------------------------

def test_scan_gives_name_length_and_queue_position_in_the_runners_order(tmp_path):
    from survey_queue import QueueStore

    for sid, when in (("sv-a", "2026-12-01T00:00:00+00:00"), ("sv-b", "2026-12-02T00:00:00+00:00"),
                      ("sv-c", "2026-12-03T00:00:00+00:00")):
        sdir = survey(tmp_path, sid, started_at=when)
        doc = json.loads((sdir / "survey.json").read_text())
        doc.update(name=f"Hall {sid[-1]}", elapsed_s=600.5)
        (sdir / "survey.json").write_text(json.dumps(doc))
    store = QueueStore(tmp_path)
    store.enqueue("sv-a", {})
    store.enqueue("sv-b", {})
    store.mark("sv-c", "processed", map_id="m")
    store.move_to_front("sv-b")
    by_id = {r["survey_id"]: r for r in recordings.scan(tmp_path)}
    assert by_id["sv-b"]["queue_position"] == 1 and by_id["sv-a"]["queue_position"] == 2
    assert by_id["sv-c"]["queue_position"] is None
    assert by_id["sv-a"]["name"] == "Hall a" and by_id["sv-a"]["duration_s"] == 600.5


@pytest.mark.parametrize("doc", [
    {"name": "", "elapsed_s": -3}, {"name": 5, "elapsed_s": "long"}, {"elapsed_s": True},
    {"name": "   ", "elapsed_s": None},
])
def test_scan_reads_an_odd_survey_json_as_unknown(tmp_path, doc):
    sdir = survey(tmp_path, "sv-1")
    (sdir / "survey.json").write_text(json.dumps(doc))
    found = recordings.scan(tmp_path)[0]
    assert found["name"] is None and found["duration_s"] is None


def test_scan_caps_a_long_name_and_validates_as_a_kept_recording(tmp_path):
    from shared.schemas.bridge_status import KeptRecording

    sdir = survey(tmp_path, "sv-1")
    (sdir / "survey.json").write_text(json.dumps({"name": "N" * 200, "elapsed_s": 12}))
    found = recordings.scan(tmp_path)[0]
    assert len(found["name"]) == 80
    KeptRecording.model_validate(found)


def test_scan_of_a_survey_json_that_is_not_an_object(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    (sdir / "survey.json").write_text("[1, 2]")
    found = recordings.scan(tmp_path)[0]
    assert found["name"] is None and found["duration_s"] is None


def test_scan_survives_a_queue_file_missing_a_field(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    (sdir / "pipeline" / "queue.json").write_text(json.dumps({"state": "queued"}))
    found = recordings.scan(tmp_path)[0]
    assert found["queue_state"] == "none" and found["queue_position"] is None
