"""Which survey files are pruned, and which never are."""
from __future__ import annotations

import json
import os
import time
from types import SimpleNamespace

from survey_pipeline import retention


def _survey(root, name, age_h, bag_bytes=100, processed=True, started=None):
    d = root / name
    (d / "bag").mkdir(parents=True)
    (d / "bag" / "bag_0.mcap").write_bytes(b"x" * bag_bytes)
    (d / "map.pcd").write_bytes(b"m" * 10)
    if processed:
        (d / "pipeline").mkdir()
        (d / "pipeline" / "cloud.pcd").write_bytes(b"c")
    if started:
        (d / "survey.json").write_text(json.dumps({"started_at": started}))
    t = time.time() - age_h * 3600
    for p in (d, d / "bag", d / "map.pcd"):
        os.utime(p, (t, t))
    return d


def _config(keep_recordings=5, max_bytes=10**9, keep_results=20):
    return SimpleNamespace(keep_recordings=keep_recordings, max_recording_bytes=max_bytes,
                           keep_results=keep_results)


def test_recordings_beyond_the_newest_n_go_results_stay(tmp_path):
    for i in range(7):
        _survey(tmp_path, "s{}".format(i), age_h=i)
    done = retention.apply(tmp_path, _config(keep_recordings=5))
    assert sorted(a["survey"] for a in done) == ["s5", "s6"]
    for name in ("s5", "s6"):
        assert not (tmp_path / name / "bag").exists()
        assert not (tmp_path / name / "map.pcd").exists()       # its slim copy is kept
        assert (tmp_path / name / "pipeline" / "cloud.pcd").exists()
    assert (tmp_path / "s4" / "bag").exists()


def test_the_size_limit_drops_oldest_recordings_but_never_the_newest(tmp_path):
    for i in range(3):
        _survey(tmp_path, "s{}".format(i), age_h=i, bag_bytes=1000)
    retention.apply(tmp_path, _config(max_bytes=1500))
    assert (tmp_path / "s0" / "bag").exists()
    assert not (tmp_path / "s1" / "bag").exists() and not (tmp_path / "s2" / "bag").exists()
    # Even alone over the limit, the newest recording stays.
    retention.apply(tmp_path, _config(max_bytes=10))
    assert (tmp_path / "s0" / "bag").exists()


def test_old_surveys_go_entirely(tmp_path):
    for i in range(4):
        _survey(tmp_path, "s{}".format(i), age_h=i)
    retention.apply(tmp_path, _config(keep_results=2))
    assert sorted(p.name for p in tmp_path.iterdir()) == ["s0", "s1"]


def test_held_surveys_are_never_touched(tmp_path):
    for i in range(4):
        _survey(tmp_path, "s{}".format(i), age_h=i)
    (tmp_path / "s3" / "KEEP").write_text("")
    with retention.Running(tmp_path / "s2"):
        actions = retention.apply(tmp_path, _config(keep_recordings=1, keep_results=1),
                                  protect={tmp_path / "s1"})
    assert {a["survey"] for a in actions} == set()
    assert all((tmp_path / n / "bag").exists() for n in ("s1", "s2", "s3"))


def test_a_stale_running_marker_does_not_hold(tmp_path):
    for i in range(2):
        _survey(tmp_path, "s{}".format(i), age_h=i)
    marker = tmp_path / "s1" / "pipeline" / retention.RUNNING_FILE
    marker.write_text("1")
    old = time.time() - retention.RUNNING_STALE_S - 60
    os.utime(marker, (old, old))
    assert [a["survey"] for a in retention.plan(tmp_path, 1, 10**9, 20)] == ["s1"]


def test_order_follows_started_at_and_dry_run_deletes_nothing(tmp_path):
    _survey(tmp_path, "b", age_h=0, started="2026-11-01T10:00:00Z")
    _survey(tmp_path, "a", age_h=5, started="2026-11-16T10:00:00Z")
    actions = retention.apply(tmp_path, _config(keep_recordings=1), dry_run=True)
    assert actions == [{"survey": "b", "what": "recording", "bytes": 110}]
    assert (tmp_path / "b" / "bag").exists()


def test_unprocessed_recording_keeps_its_map_and_other_dirs_are_ignored(tmp_path):
    _survey(tmp_path, "new", age_h=0)
    _survey(tmp_path, "failed", age_h=1, processed=False)
    (tmp_path / "notes").mkdir()
    (tmp_path / ".cache").mkdir()
    retention.apply(tmp_path, _config(keep_recordings=1))
    assert not (tmp_path / "failed" / "bag").exists()
    assert (tmp_path / "failed" / "map.pcd").exists()      # no slim copy: the map is all there is
    assert (tmp_path / "notes").exists() and (tmp_path / ".cache").exists()
