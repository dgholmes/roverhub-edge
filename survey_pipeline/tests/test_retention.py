"""Which survey files are pruned, and which never are (the rule of 2026-12-10:
a recording goes only with a verified server copy, and only while the disk is
short)."""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import time
from types import SimpleNamespace

import pytest

from survey_pipeline import retention
from survey_pipeline.config import GIB, PipelineConfig

LOW = 0            # free bytes: the disk is short, retention may act
PLENTY = 10 ** 15  # free bytes: well above any threshold


def _survey(root, name, age_h, bag_bytes=100, processed=True, started=None, cameras=False):
    d = root / name
    (d / "bag").mkdir(parents=True)
    (d / "bag" / "bag_0.mcap").write_bytes(b"x" * bag_bytes)
    (d / "bag" / "metadata.yaml").write_bytes(b"meta")
    (d / "map.pcd").write_bytes(b"m" * 10)
    if cameras:
        (d / "cameras").mkdir()
        (d / "cameras" / "cameras_0.mcap").write_bytes(b"c" * 50)
    if processed:
        (d / "pipeline" / "rebuild").mkdir(parents=True)
        (d / "pipeline" / "cloud.pcd").write_bytes(b"c")
        (d / "pipeline" / "rebuild" / "map.pcd").write_bytes(b"r" * 5)
    if started:
        (d / "survey.json").write_text(json.dumps({"started_at": started}))
    t = time.time() - age_h * 3600
    for p in (d, d / "bag", d / "map.pcd"):
        os.utime(p, (t, t))
    return d


def _mark_copied(survey, tweak=None, verified_at="now"):
    files = []
    for rel, path in sorted(retention.copy_files(survey).items()):
        data = path.read_bytes()
        files.append({"path": rel, "size": len(data), "sha256": hashlib.sha256(data).hexdigest()})
    if tweak:
        tweak(files)
    doc = {"server": "http://cloud:8000", "completed_at": "2026-12-10T00:00:00Z", "files": files}
    if verified_at is not None:
        doc["verified_at"] = time.time() if verified_at == "now" else verified_at
    (survey / retention.COPIED_FILE).write_text(json.dumps(doc))


def _config(keep_results=20, min_free=100):
    return SimpleNamespace(keep_results=keep_results, min_free_keep_bytes=min_free)


def _apply(root, free, **kw):
    dry = kw.pop("dry_run", False)
    protect = kw.pop("protect", ())
    verify = kw.pop("verify", None)
    return retention.apply(root, _config(**kw), protect=protect, dry_run=dry, free_bytes=lambda _r: free,
                           verify=verify)


def _bag(root, name):
    return (root / name / "bag" / "bag_0.mcap").exists()


# ---- never without a verified copy ------------------------------------------------------

def test_a_recording_with_no_copy_is_never_deleted_however_full_the_disk(tmp_path):
    for i in range(8):
        _survey(tmp_path, "s{}".format(i), age_h=i, cameras=True)
    assert _apply(tmp_path, LOW, min_free=10 ** 15) == []
    assert all(_bag(tmp_path, "s{}".format(i)) for i in range(8))
    assert all((tmp_path / "s{}".format(i) / "map.pcd").exists() for i in range(8))


def test_a_marker_whose_sizes_no_longer_match_does_not_vouch(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d)
    (d / "bag" / "bag_0.mcap").write_bytes(b"x" * 101)       # the file changed since
    assert _apply(tmp_path, LOW) == []
    assert _bag(tmp_path, "s0")


def test_a_file_the_marker_does_not_list_holds_the_recording(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d)
    (d / "cameras").mkdir()
    (d / "cameras" / "cameras_0.mcap").write_bytes(b"new")   # recorded after the copy
    assert _apply(tmp_path, LOW) == []
    assert _bag(tmp_path, "s0") and (d / "cameras" / "cameras_0.mcap").exists()


@pytest.mark.parametrize("body", ["", "not json", json.dumps({"files": "x"}),
                                  json.dumps({"files": [{"path": "bag/bag_0.mcap", "size": "100",
                                                         "sha256": "a"}]}),
                                  json.dumps({"files": []})])
def test_a_broken_or_empty_marker_does_not_vouch(tmp_path, body):
    d = _survey(tmp_path, "s0", age_h=1)
    (d / retention.COPIED_FILE).write_text(body)
    assert _apply(tmp_path, LOW) == []
    assert _bag(tmp_path, "s0")


def test_a_copied_recording_goes_only_while_the_disk_is_short(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1, cameras=True)
    _mark_copied(d)
    assert _apply(tmp_path, free=100, min_free=100) == []        # at the threshold: enough
    assert _apply(tmp_path, free=PLENTY, min_free=40 * GIB) == []
    assert _bag(tmp_path, "s0")
    done = _apply(tmp_path, free=99, min_free=100)
    assert done == [{"survey": "s0", "what": "recording", "bytes": 100 + 4 + 10 + 50 + 5}]
    assert not (d / "bag").exists() and not (d / "cameras").exists()
    assert not (d / "map.pcd").exists() and not (d / "pipeline" / "rebuild" / "map.pcd").exists()
    # The results, the record and the marker stay.
    assert (d / "pipeline" / "cloud.pcd").exists() and (d / retention.COPIED_FILE).exists()


@pytest.mark.parametrize("state", ["queued", "processing"])
def test_a_queued_recording_is_never_freed_even_when_copied(tmp_path, state):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d)
    (d / "pipeline" / "queue.json").write_text(json.dumps({"state": state}))
    assert _apply(tmp_path, LOW) == []
    assert _bag(tmp_path, "s0")
    # Its results are not pruned by count either.
    assert _apply(tmp_path, LOW, keep_results=0) == []


@pytest.mark.parametrize("body", ["{nope", json.dumps({"state": "processed"}), json.dumps({"state": "failed"})])
def test_other_or_unreadable_queue_files_do_not_hold(tmp_path, body):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d)
    (d / "pipeline" / "queue.json").write_text(body)
    assert [a["what"] for a in _apply(tmp_path, LOW)] == ["recording"]


def test_oldest_copied_first_and_only_as_many_as_needed(tmp_path):
    for i in range(4):
        _mark_copied(_survey(tmp_path, "s{}".format(i), age_h=i, bag_bytes=1000))
    # Each recording frees 1000 + 4 + 10 + 5 bytes; 1500 short needs two.
    done = _apply(tmp_path, free=0, min_free=1500)
    assert [a["survey"] for a in done] == ["s3", "s2"]
    assert _bag(tmp_path, "s0") and _bag(tmp_path, "s1")
    assert not _bag(tmp_path, "s3") and not _bag(tmp_path, "s2")


def test_an_uncopied_old_recording_is_skipped_not_a_reason_to_stop(tmp_path):
    _survey(tmp_path, "old", age_h=5)                      # no copy
    _mark_copied(_survey(tmp_path, "mid", age_h=3))
    _mark_copied(_survey(tmp_path, "new", age_h=1))
    done = _apply(tmp_path, free=0, min_free=50)
    assert [a["survey"] for a in done] == ["mid"]
    assert _bag(tmp_path, "old") and _bag(tmp_path, "new")


def test_keep_running_and_protected_hold_a_copied_recording(tmp_path):
    for i in range(3):
        _mark_copied(_survey(tmp_path, "s{}".format(i), age_h=i))
    (tmp_path / "s2" / "KEEP").write_text("")
    with retention.Running(tmp_path / "s1"):
        done = _apply(tmp_path, free=0, min_free=10 ** 12, protect={tmp_path / "s0"})
    assert done == []
    assert all(_bag(tmp_path, n) for n in ("s0", "s1", "s2"))


def test_a_stale_running_marker_does_not_hold(tmp_path):
    d = _survey(tmp_path, "s1", age_h=1)
    _mark_copied(d)
    marker = d / "pipeline" / retention.RUNNING_FILE
    marker.write_text("1")
    old = time.time() - retention.RUNNING_STALE_S - 60
    os.utime(marker, (old, old))
    assert [a["survey"] for a in retention.plan(tmp_path, 20, 100, 0)] == ["s1"]


def test_files_the_marker_does_not_cover_are_left(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1)
    (d / "bag" / "empty.txt").write_bytes(b"")             # empty: never copied, never deleted
    (d / "bag" / "odd name.bin").write_bytes(b"z")         # a name the server refuses
    _mark_copied(d)
    _apply(tmp_path, free=0)
    assert not (d / "bag" / "bag_0.mcap").exists()
    assert (d / "bag" / "empty.txt").exists() and (d / "bag" / "odd name.bin").exists()


def test_the_marker_is_checked_again_just_before_deleting(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d)
    actions = _apply(tmp_path, free=0, dry_run=True)
    assert [a["survey"] for a in actions] == ["s0"]
    assert _bag(tmp_path, "s0")                           # dry run deletes nothing
    (d / "bag" / "bag_0.mcap").write_bytes(b"y" * 7)      # changed between plan and delete
    assert retention.delete_copied_recording(d) == 0
    assert (d / "bag" / "bag_0.mcap").exists()


# ---- results ------------------------------------------------------------------------------

def test_old_results_go_only_once_the_recording_is_gone(tmp_path):
    for i in range(4):
        _survey(tmp_path, "s{}".format(i), age_h=i, started="2026-11-0{}T10:00:00Z".format(9 - i))
    # s2 and s3 still hold their (uncopied) recording: kept whole.
    assert _apply(tmp_path, PLENTY, keep_results=2) == []
    for name in ("s2", "s3"):
        for part in ("bag", "map.pcd"):
            p = tmp_path / name / part
            if p.is_dir():
                shutil.rmtree(p)
            else:
                p.unlink()
    done = _apply(tmp_path, PLENTY, keep_results=2)
    assert sorted(a["survey"] for a in done) == ["s2", "s3"]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["s0", "s1"]


def test_order_follows_started_at_and_other_dirs_are_ignored(tmp_path):
    b = _survey(tmp_path, "b", age_h=0, started="2026-11-01T10:00:00Z")
    a = _survey(tmp_path, "a", age_h=5, started="2026-11-16T10:00:00Z")
    _mark_copied(a)
    _mark_copied(b)
    (tmp_path / "notes").mkdir()
    (tmp_path / ".cache").mkdir()
    actions = _apply(tmp_path, free=0, min_free=10, dry_run=True)
    assert [x["survey"] for x in actions] == ["b"]        # b ran first: oldest
    _apply(tmp_path, free=0, min_free=10 ** 12)
    assert (tmp_path / "notes").exists() and (tmp_path / ".cache").exists()


# ---- config -------------------------------------------------------------------------------

def test_config_threshold_and_retired_limits(monkeypatch, caplog):
    from survey_pipeline import config as cfg

    monkeypatch.setattr(cfg, "_retired_warned", [False])
    monkeypatch.setenv("SURVEY_KEEP_RECORDINGS", "5")
    monkeypatch.setenv("SURVEY_KEEP_GB", "30")
    monkeypatch.delenv("SURVEY_MIN_FREE_KEEP_GB", raising=False)
    with caplog.at_level("WARNING"):
        c = PipelineConfig.from_env(cloud_api_url="http://x", site_id="s", robot_id="r")
        PipelineConfig.from_env(cloud_api_url="http://x", site_id="s", robot_id="r")
    assert c.min_free_keep_bytes == 40 * GIB
    assert not hasattr(c, "keep_recordings") and not hasattr(c, "max_recording_bytes")
    warnings = [r for r in caplog.records if "ignored since 2026-12-10" in r.getMessage()]
    assert len(warnings) == 1
    monkeypatch.setenv("SURVEY_MIN_FREE_KEEP_GB", "12.5")
    assert PipelineConfig.from_env(cloud_api_url="http://x", site_id="s",
                                   robot_id="r").min_free_keep_bytes == int(12.5 * GIB)
    # An older config's retired fields are dropped, not an error.
    old = c.to_json()
    old.update(keep_recordings=5, max_recording_bytes=1)
    assert PipelineConfig.from_json(old).min_free_keep_bytes == 40 * GIB


# ---- the server copy can be deleted: the marker must be recent, and the server asked --------

@pytest.mark.parametrize("verified_at", [None, "yesterday", time.time() - 3601, time.time() + 3600])
def test_a_marker_not_verified_recently_is_never_enough(tmp_path, verified_at):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d, verified_at=verified_at)
    assert _apply(tmp_path, LOW) == []
    assert _bag(tmp_path, "s0")


def test_the_verify_age_comes_from_config(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d, verified_at=time.time() - 600)
    cfg = SimpleNamespace(keep_results=20, min_free_keep_bytes=100, recording_verify_max_age_s=300)
    assert retention.apply(tmp_path, cfg, free_bytes=lambda _r: 0) == []
    cfg.recording_verify_max_age_s = 900
    assert [a["survey"] for a in retention.apply(tmp_path, cfg, free_bytes=lambda _r: 0)] == ["s0"]


def test_the_server_is_asked_just_before_deleting(tmp_path):
    d = _survey(tmp_path, "s0", age_h=1)
    _mark_copied(d)
    asked = []

    def gone(survey_id, copied):
        asked.append((survey_id, sorted(copied)))
        return False

    assert _apply(tmp_path, LOW, verify=gone) == []
    assert _bag(tmp_path, "s0")
    assert asked == [("s0", ["bag/bag_0.mcap", "bag/metadata.yaml", "map.pcd"])]

    def broken(survey_id, copied):
        raise OSError("unreachable")

    assert _apply(tmp_path, LOW, verify=broken) == []
    assert _bag(tmp_path, "s0")
    assert [a["survey"] for a in _apply(tmp_path, LOW, verify=lambda *_: True)] == ["s0"]
    assert not _bag(tmp_path, "s0")


def test_server_confirms_marker():
    copied = {"bag/b.mcap": (3, "ab" * 32)}
    ok = {"complete": True, "files": [{"path": "bag/b.mcap", "size": 3, "sha256": "AB" * 32, "complete": True}]}
    assert retention.server_confirms_marker(ok, copied)
    assert not retention.server_confirms_marker(None, copied)
    assert not retention.server_confirms_marker(dict(ok, complete=False), copied)
    other = {"complete": True, "files": [dict(ok["files"][0], sha256="cd" * 32)]}
    assert not retention.server_confirms_marker(other, copied)
    extra = {"complete": True, "files": ok["files"] + [{"path": "map.pcd", "size": 1, "sha256": "e" * 64,
                                                        "complete": True}]}
    assert retention.server_confirms_marker(extra, copied)  # the server keeps files a robot stopped listing
    missing = {"complete": True, "files": []}
    assert not retention.server_confirms_marker(missing, copied)
    assert retention.server_verifier(SimpleNamespace(cloud_api_url="")) is None


def test_server_verifier_asks_get_recording_once(monkeypatch):
    from survey_pipeline import backend

    calls = []
    status = {"complete": True, "files": [{"path": "map.pcd", "size": 1, "sha256": "a" * 64, "complete": True}]}

    def request(self, method, path, attempts=3, **kw):
        calls.append((method, path, attempts))
        if path.endswith("/gone/recording"):
            raise backend.BackendError("404", 404)
        return 200, json.dumps(status).encode()

    monkeypatch.setattr(backend.BackendClient, "request", request)
    verify = retention.server_verifier(SimpleNamespace(cloud_api_url="http://cloud:8000", cloud_api_key="k"))
    assert verify("s0", {"map.pcd": (1, "a" * 64)})
    assert not verify("s0", {"map.pcd": (2, "a" * 64)})
    assert not verify("gone", {"map.pcd": (1, "a" * 64)})
    assert calls[0] == ("GET", "/surveys/s0/recording", 1)


# ---- 2026-12-16: nothing deletes automatically; a low disk is an alert --------------


def test_the_disk_check_alerts_and_deletes_nothing(tmp_path):
    old = _survey(tmp_path, "s0", age_h=5)
    _mark_copied(old)
    _survey(tmp_path, "s1", age_h=1)
    before = sorted(str(p) for p in tmp_path.rglob("*"))
    disk = retention.disk_check(tmp_path, _config(min_free=100), free_bytes=lambda _r: 10)
    assert disk["low"] and "Nothing was deleted" in disk["message"]
    assert disk["could_free_gb"] == 0.0  # 115 bytes: rounds to 0 GB, but counted
    assert sorted(str(p) for p in tmp_path.rglob("*")) == before
    fine = retention.disk_check(tmp_path, _config(min_free=100), free_bytes=lambda _r: 10 ** 6)
    assert not fine["low"] and fine["message"] == ""


def test_the_pipeline_never_calls_the_deleting_apply():
    import inspect

    from survey_pipeline import pipeline

    source = inspect.getsource(pipeline)
    assert "retention.apply(" not in source
    assert "retention.disk_check(" in source


def test_the_retention_cli_only_reports_unless_told_to_delete(tmp_path, monkeypatch, capsys):
    from survey_pipeline import __main__ as cli

    d = _survey(tmp_path, "s0", age_h=5)
    _mark_copied(d)
    config = SimpleNamespace(survey_root=tmp_path, keep_results=20, min_free_keep_bytes=10 ** 15,
                             cloud_api_url="")
    monkeypatch.setattr(cli, "load_backend_env", lambda *_a: None)
    monkeypatch.setattr(cli.PipelineConfig, "from_env", staticmethod(lambda: config))
    monkeypatch.setattr(retention, "disk_free_bytes", lambda _r: 0)
    assert cli.main(["retention"]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["dry_run"] is True and out["disk"]["low"] and [a["survey"] for a in out["actions"]] == ["s0"]
    assert _bag(tmp_path, "s0")  # reported, not deleted
    assert cli.main(["retention", "--delete"]) == 0
    assert not _bag(tmp_path, "s0")  # a person asked
