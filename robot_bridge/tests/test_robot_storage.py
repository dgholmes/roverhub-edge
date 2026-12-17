"""Robot storage (0.0.62): each recording's split and server copy, camera-only
and confirmed deletes, the uploader after a camera-only delete, the disk's
breakdown, and a survey that runs out of disk."""
import json
import os
import time
from pathlib import Path

import pytest

import device_storage as ds
import recording_upload as ru
import recordings
import survey_controller as sc
from shared.schemas import survey as schema
from shared.schemas.bridge_status import DeviceStorage, KeptRecording
from tests.test_recordings import size_of, survey
from tests.test_survey_controller import rig, settle, start_params  # noqa: F401 -- the fixture
from tests.test_survey_queue_controller import qrig  # noqa: F401 -- the fixture


def mark_copied(sdir: Path, verified_at: float = None, cameras=True) -> None:
    """RECORDING_COPIED as the uploader writes it, for what is on disk now."""
    files = []
    for rel in ("bag/bag_0.mcap", "map.pcd") + (("cameras/cameras_0.mcap",) if cameras else ()):
        p = sdir / rel
        if p.exists():
            files.append({"path": rel, "size": p.stat().st_size, "sha256": "ab" * 32})
    (sdir / "RECORDING_COPIED").write_text(json.dumps({
        "server": "https://x", "survey_id": sdir.name, "completed_at": "t",
        "verified_at": time.time() if verified_at is None else verified_at, "files": files}))


def with_meta(sdir: Path, **meta) -> None:
    doc = json.loads((sdir / "survey.json").read_text())
    doc.update(meta)
    (sdir / "survey.json").write_text(json.dumps(doc))


# ---- the scan ----------------------------------------------------------------------------

def test_scan_splits_cameras_and_lidar_and_reads_survey_json(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    with_meta(sdir, site_id="coex", cameras="front", elapsed_s=960.0)
    [rec] = recordings.scan(tmp_path)
    assert rec["name"] == "Office" and rec["site_id"] == "coex" and rec["cameras"] == "front"
    assert rec["duration_s"] == 960.0
    assert rec["camera_bytes"] == 500
    assert rec["lidar_bytes"] == 1000 + 300           # bag + map.pcd
    assert rec["copy_state"] == "none" and rec["copy_has_cameras"] is None
    KeptRecording.model_validate(rec)


def test_copy_state_verified_stale_and_lidar_only(tmp_path):
    fresh = survey(tmp_path, "sv-fresh", cameras=True)
    mark_copied(fresh)
    old = survey(tmp_path, "sv-old", cameras=True)
    mark_copied(old, verified_at=time.time() - 2 * 3600)
    lidar_only = survey(tmp_path, "sv-lidar")
    mark_copied(lidar_only, cameras=False)
    by_id = {r["survey_id"]: r for r in recordings.scan(tmp_path)}
    assert by_id["sv-fresh"]["copy_state"] == "verified" and by_id["sv-fresh"]["copy_has_cameras"] is True
    assert by_id["sv-fresh"]["copy_verified_at"]
    assert by_id["sv-old"]["copy_state"] == "stale"
    assert by_id["sv-lidar"]["copy_state"] == "verified" and by_id["sv-lidar"]["copy_has_cameras"] is False


def test_a_file_the_marker_does_not_list_is_not_verified(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    mark_copied(sdir, cameras=False)                    # cameras here, not on the server
    assert recordings.copy_info(sdir)[0] == "stale"


def test_an_uncopied_legacy_camera_folder_is_never_verified(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    mark_copied(sdir)
    (sdir / "front_cameras").mkdir()
    (sdir / "front_cameras" / "x.mcap").write_bytes(b"f" * 10)
    assert recordings.copy_info(sdir)[0] == "stale"


# ---- deleting ----------------------------------------------------------------------------

def test_delete_refuses_a_recording_not_on_the_server_unless_confirmed(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    before = size_of(sdir)
    with pytest.raises(sc.SurveyRejected) as exc:
        recordings.delete_recording(tmp_path, "sv-1")
    assert exc.value.code == "REJECTED_NOT_ON_SERVER" and size_of(sdir) == before
    assert recordings.delete_recording(tmp_path, "sv-1", allow_uncopied=True) > 0
    assert not (sdir / "bag").exists() and (sdir / "pipeline" / "result.json").exists()


def test_delete_of_a_verified_copy_needs_no_confirmation(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    mark_copied(sdir)
    assert recordings.delete_recording(tmp_path, "sv-1") > 0
    assert not (sdir / "bag").exists()


def test_a_stale_copy_counts_as_not_on_the_server(tmp_path):
    sdir = survey(tmp_path, "sv-1")
    mark_copied(sdir, verified_at=time.time() - 2 * 3600)
    with pytest.raises(sc.SurveyRejected) as exc:
        recordings.delete_recording(tmp_path, "sv-1")
    assert exc.value.code == "REJECTED_NOT_ON_SERVER"


def test_delete_cameras_keeps_the_lidar_and_results(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    (sdir / "back_cameras").mkdir()
    (sdir / "back_cameras" / "b.mcap").write_bytes(b"b" * 40)
    freed = recordings.delete_cameras(tmp_path, "sv-1", allow_uncopied=True)
    assert freed == 540
    assert not (sdir / "cameras").exists() and not (sdir / "back_cameras").exists()
    assert (sdir / "bag" / "bag_0.mcap").exists() and (sdir / "map.pcd").exists()
    assert (sdir / "pipeline" / "result.json").exists()
    # Nothing left to delete: 0, never an error.
    assert recordings.delete_cameras(tmp_path, "sv-1") == 0


def test_delete_cameras_refused_when_not_on_the_server_or_busy(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    with pytest.raises(sc.SurveyRejected) as exc:
        recordings.delete_cameras(tmp_path, "sv-1")
    assert exc.value.code == "REJECTED_NOT_ON_SERVER"
    with pytest.raises(sc.SurveyRejected) as exc:
        recordings.delete_cameras(tmp_path, "sv-1", active="sv-1", allow_uncopied=True)
    assert exc.value.code == "REJECTED_SURVEY_ACTIVE"
    (sdir / "pipeline" / ".running").write_text("")
    with pytest.raises(sc.SurveyRejected) as exc:
        recordings.delete_cameras(tmp_path, "sv-1", allow_uncopied=True)
    assert exc.value.code == "REJECTED_SURVEY_ACTIVE"
    assert (sdir / "cameras").exists()


def test_delete_cameras_of_a_copied_survey_needs_no_confirmation(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True)
    mark_copied(sdir)
    assert recordings.delete_cameras(tmp_path, "sv-1") == 500


@pytest.mark.parametrize("bad", ["../outside", "/etc", "a/b", "..", ".hidden/../x"])
def test_deletes_refuse_anything_outside_the_survey_folder(tmp_path, bad):
    (tmp_path / "surveys").mkdir()
    (tmp_path / "outside").mkdir()
    (tmp_path / "outside" / "precious").write_text("x")
    for delete in (recordings.delete_recording, recordings.delete_cameras):
        with pytest.raises(sc.SurveyRejected) as exc:
            delete(tmp_path / "surveys", bad, allow_uncopied=True)
        assert exc.value.code in ("REJECTED_INVALID_PARAMS", "REJECTED_SURVEY_UNKNOWN")
    assert (tmp_path / "outside" / "precious").exists()


def test_a_symlinked_camera_folder_is_removed_as_a_link_never_followed(tmp_path):
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    (elsewhere / "precious.mcap").write_bytes(b"p" * 10)
    sdir = survey(tmp_path / "surveys", "sv-1")
    os.symlink(elsewhere, sdir / "cameras")
    recordings.delete_cameras(tmp_path / "surveys", "sv-1", allow_uncopied=True)
    assert not (sdir / "cameras").is_symlink()
    assert (elsewhere / "precious.mcap").exists()


async def test_controller_passes_the_confirmation_through(rig):  # noqa: F811
    r = rig()
    sdir = survey(r.root, "sv-9", cameras=True)
    with pytest.raises(sc.SurveyRejected):
        await r.c.delete_cameras(schema.DeleteRecordingParams(survey_id="sv-9"))
    out = await r.c.delete_cameras(schema.DeleteRecordingParams(survey_id="sv-9", allow_uncopied=True))
    assert out == {"survey_id": "sv-9", "bytes_freed": 500}
    # An older console's params (no flag) delete only a verified copy.
    with pytest.raises(sc.SurveyRejected):
        await r.c.delete_recording(schema.SurveyIdParams(survey_id="sv-9"))
    assert (sdir / "bag").exists()


# ---- the uploader after a camera-only delete ---------------------------------------------

def test_a_copied_survey_whose_cameras_were_deleted_is_not_copied_again(tmp_path):
    sdir = survey(tmp_path, "sv-1", cameras=True, rebuild=False)
    mark_copied(sdir)
    recordings.delete_cameras(tmp_path, "sv-1")
    files = ru._retention().copy_files(sdir)
    assert set(files) == {"bag/bag_0.mcap", "map.pcd"}
    assert ru.marker_matches_disk(sdir, files)
    # Retention and the console still read it as safely copied, lidar and all.
    assert recordings.copy_info(sdir)[0] == "verified"


def test_a_file_added_after_the_copy_still_means_copy_again(tmp_path):
    sdir = survey(tmp_path, "sv-1", rebuild=False)
    mark_copied(sdir)
    (sdir / "bag" / "bag_1.mcap").write_bytes(b"y" * 10)
    assert not ru.marker_matches_disk(sdir, ru._retention().copy_files(sdir))


def test_the_server_may_hold_camera_files_the_manifest_no_longer_lists():
    manifest = [{"path": "bag/bag_0.mcap", "size": 10, "sha256": "aa"}]
    status = {"complete": True, "files": [
        {"path": "bag/bag_0.mcap", "size": 10, "sha256": "AA", "complete": True},
        {"path": "cameras/c.mcap", "size": 5, "sha256": "bb", "complete": True}]}
    assert ru.server_confirms(status, manifest)
    status["files"][0]["complete"] = False
    assert not ru.server_confirms(status, manifest)


# ---- the disk's breakdown ----------------------------------------------------------------

def test_rates_are_medians_with_the_coex_fallback():
    assert ds.rates([]) == {"lidar_gb_per_min": ds.FALLBACK_LIDAR_GB_PER_MIN,
                            "camera_gb_per_min": ds.FALLBACK_CAMERA_GB_PER_MIN, "samples": 0}
    recs = [
        {"duration_s": 600, "has_bag": True, "lidar_bytes": int(3e9), "cameras": "front", "camera_bytes": int(9e9)},
        {"duration_s": 1200, "has_bag": True, "lidar_bytes": int(4e9), "cameras": "off", "camera_bytes": 0},
        {"duration_s": 30, "has_bag": True, "lidar_bytes": int(9e9)},   # too short to say
    ]
    out = ds.rates(recs)
    assert out["lidar_gb_per_min"] == pytest.approx((0.3 + 0.2) / 2, abs=1e-3)
    assert out["camera_gb_per_min"] == pytest.approx(0.9, abs=1e-3)
    assert out["samples"] == 2


def test_parse_folders_defaults_and_skips_bad_entries():
    assert ds.parse_folders("") == list(ds.DEFAULT_FOLDERS)
    assert ds.parse_folders("bags:old_tests:/data/bags, junk, x:music:/y") == [("bags", "old_tests", "/data/bags")]


def test_walk_size_counts_files_and_says_partial(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "f").write_bytes(b"x" * 123)
    (tmp_path / "g").write_bytes(b"x" * 7)
    assert ds.walk_size(tmp_path) == (130, False)
    assert ds.walk_size(tmp_path / "missing") == (0, True)


def test_report_totals_every_survey_and_skips_folders_inside_the_survey_root(tmp_path):
    root = tmp_path / "surveys"
    copied = survey(root, "sv-copied", started_at="2026-12-16T00:00:00+00:00", cameras=True)
    mark_copied(copied)
    survey(root, "sv-new", started_at="2026-12-17T00:00:00+00:00", cameras=True)
    bags = tmp_path / "bags"
    bags.mkdir()
    walked = []

    def walk(path):
        walked.append(path)
        return (int(15.04e9), False) if path.name == "bags" else (int(7.3e9), True)

    clock = [0.0]
    reporter = ds.StorageReporter(
        root, [("bags", "old_tests", str(bags)), ("inside", "other", str(root / "sv-new")),
               ("logs", "logs", str(tmp_path)), ("gone", "logs", str(tmp_path / "nope"))],
        min_free_gb=2.0, reserve_gb=1.0,
        scan_all=lambda r: recordings.scan(r, limit=100_000),
        clock=lambda: clock[0], disk_usage=lambda _p: (249_000_000_000, 220_000_000_000, 29_040_000_000),
        walk=walk)
    out = reporter.report()
    DeviceStorage.model_validate(out)
    assert out["total_bytes"] == 249_000_000_000 and out["free_bytes"] == 29_000_000_000
    assert out["surveys_count"] == 2
    assert [f["key"] for f in out["folders"]] == ["bags", "logs"]          # inside the root: skipped
    assert out["folders"][0] == {"key": "bags", "path": str(bags), "bytes": 15_000_000_000,
                                 "kind": "old_tests", "partial": False,
                                 # Not under the bridge user's home: shown, never deletable.
                                 "deletable": False, "entries": []}
    assert out["folders"][1]["partial"] is True
    assert out["min_free_gb"] == 2.0 and out["reserve_gb"] == 1.0
    # The folders are cached: walked once until FOLDER_SCAN_EVERY_S passes.
    reporter.report()
    assert len(walked) == 2
    clock[0] += ds.FOLDER_SCAN_EVERY_S + 1
    reporter.report()
    assert len(walked) == 4


def test_copied_and_not_copied_bytes_are_what_a_delete_would_free():
    recs = [
        {"survey_id": "a", "bytes": int(5e9), "camera_bytes": int(3e9), "lidar_bytes": int(1e9),
         "copy_state": "verified"},
        {"survey_id": "b", "bytes": int(9e9), "camera_bytes": int(6e9), "lidar_bytes": int(2e9),
         "copy_state": "stale"},
        {"survey_id": "c", "bytes": int(1e9), "camera_bytes": 0, "lidar_bytes": 0, "copy_state": "none"},
    ]
    reporter = ds.StorageReporter(Path("/"), [], None, None, scan_all=lambda _r: recs,
                                  disk_usage=lambda _p: (10, 5, 5))
    out = reporter.report()
    assert out["surveys_bytes"] == 15_000_000_000
    assert out["surveys_copied_bytes"] == 4_000_000_000
    assert out["surveys_not_copied_bytes"] == 8_000_000_000


async def test_the_watcher_hands_the_storage_report_on(tmp_path):
    seen = []
    w = recordings.RecordingsWatcher(tmp_path, lambda: None, lambda *a: seen.append(a),
                                     disk_free=lambda _p: 10.0, storage=lambda: {"free_bytes": 1})
    assert await w.scan_once()
    assert seen == [([], 10.0, {"free_bytes": 1})]
    # Without one, the 0.0.29 two-argument call.
    seen.clear()
    w2 = recordings.RecordingsWatcher(tmp_path, lambda: None, lambda *a: seen.append(a), disk_free=lambda _p: 10.0)
    assert await w2.scan_once()
    assert seen == [([], 10.0)]


# ---- running out of disk while recording -------------------------------------------------

def test_the_reserve_grows_with_the_measured_rate(rig):  # noqa: F811
    r = rig()
    assert r.c.disk_reserve_gb() == 1.0                         # max(1.0, 2.0 / 2)
    assert r.c.disk_reserve_gb(bag_mb=1000.0, elapsed_s=10.0) == 1.0  # too early to say
    # 11.4 GB in 10 minutes: 1.14 GB a minute, a minute of it kept.
    assert r.c.disk_reserve_gb(bag_mb=11400.0, elapsed_s=600.0) == pytest.approx(2.14)


async def test_every_status_while_recording_says_the_free_space_and_reserve(rig):  # noqa: F811
    r = rig(free_gb=40.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.c._tick()
    last = r.published[-1]
    assert last.disk_free_gb == 40.0 and last.disk_reserve_gb == 1.0 and last.stopped_for is None


async def test_a_full_disk_saves_and_queues_rather_than_processing(qrig):  # noqa: F811
    r = qrig(free_gb=50.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.c._disk_free_gb = lambda _p: 0.5
    r.c._tick()
    await settle(r.c, "done")
    last = r.published[-1]
    assert last.stopped_for == "disk_full" and last.queued is True and last.map_id is None
    assert last.error is None
    assert r.runner.stops[0][1] is True                          # saved, not discarded
    assert r.queue.read("sv-1").state == "queued"
    assert not any(s.state == "processing" for s in r.published)


async def test_a_full_disk_without_a_queue_saves_and_does_not_process(rig):  # noqa: F811
    r = rig(free_gb=50.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.c._disk_free_gb = lambda _p: 0.5
    r.c._tick()
    await settle(r.c, "done", "failed")
    last = r.published[-1]
    assert last.state == "done" and last.stopped_for == "disk_full" and last.error is None
    assert not any(s.state == "processing" for s in r.published)


async def test_the_time_limit_still_processes_and_says_why(rig):  # noqa: F811
    r = rig(max_duration_s=600.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.clock.t += 601.0
    r.c._tick()
    await settle(r.c, "done")
    assert any(s.state == "processing" for s in r.published)
    assert any(s.stopped_for == "time_limit" for s in r.published)


async def test_a_new_survey_forgets_why_the_last_one_stopped(rig):  # noqa: F811
    r = rig(free_gb=50.0)
    await r.c.start(start_params())
    await settle(r.c, "recording")
    r.c._disk_free_gb = lambda _p: 0.5
    r.c._tick()
    await settle(r.c, "done")
    r.c._disk_free_gb = lambda _p: 50.0
    await r.c.start(start_params(survey_id="sv-2"))
    await settle(r.c, "recording")
    r.c._tick()
    assert r.published[-1].stopped_for is None

