"""DELETE_STORAGE_ENTRY (0.0.62): old test recordings in ~/bags, listed and
deleted from the console -- and nothing else outside the survey folder."""
import asyncio
import os
import time
from pathlib import Path

import pytest

import device_storage as ds

OLD = time.time() - 3600


def make(tmp_path: Path):
    home = tmp_path / "home"
    bags = home / "bags"
    (bags / "rosbag2_a").mkdir(parents=True)
    (bags / "rosbag2_a" / "a_0.mcap").write_bytes(b"x" * 300)
    (bags / "test.mcap").write_bytes(b"y" * 100)
    (bags / ".hidden").write_bytes(b"z" * 999)
    logs = home / "logs"
    logs.mkdir()
    (logs / "big.log").write_bytes(b"l" * 50)
    surveys = home / "surveys"
    surveys.mkdir()
    for root, dirs, files in os.walk(home):
        for n in dirs + files:
            os.utime(os.path.join(root, n), (OLD, OLD))
    rep = ds.StorageReporter(
        surveys, [("bags", "old_tests", str(bags)), ("logs", "logs", str(logs)), ("homeold", "old_tests", str(home))],
        min_free_gb=5, reserve_gb=2.5, scan_all=lambda root: [], home=home,
        disk_usage=lambda p: (100, 50, 50))
    return rep, bags, logs, home


def folder(report, key):
    return next(f for f in report["folders"] if f["key"] == key)


def test_only_old_tests_under_home_are_deletable_and_list_their_entries(tmp_path):
    rep, *_ = make(tmp_path)
    r = rep.report()
    bags = folder(r, "bags")
    assert bags["deletable"] is True
    assert [e["name"] for e in bags["entries"]] == ["rosbag2_a", "test.mcap"]  # largest first, no hidden
    # Reported rounded like the folders (ROUND_BYTES), so a growing bag does not churn the registration.
    assert bags["entries"][0] == {"name": "rosbag2_a", "bytes": 0, "is_dir": True,
                                  "modified_at": bags["entries"][0]["modified_at"]}
    assert folder(r, "logs")["deletable"] is False and folder(r, "logs")["entries"] == []
    # A folder holding the survey folder (home itself) is never deletable.
    assert folder(r, "homeold")["deletable"] is False


def test_delete_removes_a_folder_or_a_file_and_says_what_it_freed(tmp_path):
    rep, bags, *_ = make(tmp_path)
    assert rep.delete_entry("bags", "rosbag2_a") == 300
    assert rep.delete_entry("bags", "test.mcap") == 100
    assert sorted(p.name for p in bags.iterdir()) == [".hidden"]
    assert folder(rep.report(), "bags")["entries"] == []


@pytest.mark.parametrize("name", ["..", ".", "../logs", "a/b", ".hidden", "", "x\\y"])
def test_delete_refuses_anything_but_a_plain_name(tmp_path, name):
    rep, *_ = make(tmp_path)
    with pytest.raises(ds.StorageRejected, match="REJECTED_INVALID_PARAMS"):
        rep.delete_entry("bags", name)


def test_delete_refuses_folders_that_are_not_deletable_and_missing_entries(tmp_path):
    rep, _bags, logs, _home = make(tmp_path)
    with pytest.raises(ds.StorageRejected, match="REJECTED_STORAGE_UNKNOWN"):
        rep.delete_entry("logs", "big.log")
    assert (logs / "big.log").exists()
    with pytest.raises(ds.StorageRejected, match="REJECTED_STORAGE_UNKNOWN"):
        rep.delete_entry("homeold", "bags")
    with pytest.raises(ds.StorageRejected, match="REJECTED_STORAGE_UNKNOWN"):
        rep.delete_entry("nope", "x")
    with pytest.raises(ds.StorageRejected, match="REJECTED_STORAGE_UNKNOWN"):
        rep.delete_entry("bags", "gone.mcap")


def test_a_folder_outside_home_is_never_deletable(tmp_path):
    other = tmp_path / "elsewhere"
    other.mkdir()
    (other / "x.mcap").write_bytes(b"x")
    rep = ds.StorageReporter(tmp_path / "home" / "surveys", [("bags", "old_tests", str(other))], None, None,
                             scan_all=lambda r: [], home=tmp_path / "home", disk_usage=lambda p: (1, 0, 1))
    assert folder(rep.report(), "bags")["deletable"] is False
    with pytest.raises(ds.StorageRejected, match="REJECTED_STORAGE_UNKNOWN"):
        rep.delete_entry("bags", "x.mcap")


def test_a_link_is_refused_and_its_target_untouched(tmp_path):
    rep, bags, logs, _ = make(tmp_path)
    os.symlink(logs, bags / "to_logs")
    assert "to_logs" not in [e["name"] for e in folder(rep.report(), "bags")["entries"]]
    with pytest.raises(ds.StorageRejected, match="REJECTED_INVALID_PARAMS"):
        rep.delete_entry("bags", "to_logs")
    assert (logs / "big.log").exists()


def test_an_entry_still_being_written_is_refused(tmp_path):
    rep, bags, *_ = make(tmp_path)
    (bags / "rosbag2_a" / "a_1.mcap").write_bytes(b"new")  # mtime: now
    with pytest.raises(ds.StorageRejected, match="REJECTED_STORAGE_ENTRY_BUSY"):
        rep.delete_entry("bags", "rosbag2_a")
    assert (bags / "rosbag2_a").exists()


def test_command_sender_dispatches_and_reports_refusals():
    """The sender hands the params to delete_entry off the event loop."""
    import command_sender as cs

    calls = []

    class FakeStorage:
        def delete_entry(self, key, name):
            calls.append((key, name))
            if name == "busy":
                raise ds.StorageRejected("REJECTED_STORAGE_ENTRY_BUSY: changed 5 s ago")
            return 42

    sender = cs.CommandSender.__new__(cs.CommandSender)
    sender._storage_entries = FakeStorage()
    out = asyncio.run(sender._delete_storage_entry({"folder_key": "bags", "name": "x.mcap"}))
    assert out == {"folder_key": "bags", "name": "x.mcap", "bytes_freed": 42}
    with pytest.raises(cs.SdkExecutionError, match="REJECTED_STORAGE_ENTRY_BUSY"):
        asyncio.run(sender._delete_storage_entry({"folder_key": "bags", "name": "busy"}))
    sender._storage_entries = None
    with pytest.raises(cs.SdkExecutionError, match="REJECTED_STORAGE_UNAVAILABLE"):
        asyncio.run(sender._delete_storage_entry({"folder_key": "bags", "name": "x"}))


def _real_sender(make_config, storage, sdk_connected=True, battery=80.0, changed=None):
    from command_sender import CommandSender
    from safety_manager import SafetyManager
    from tests.test_recordings import _StubAdapter

    safety = SafetyManager(make_config())
    sender = CommandSender(_StubAdapter(raise_on_get_state=not sdk_connected), safety, lambda _a: None,
                           battery_percent_provider=lambda: battery, recordings_changed=changed,
                           storage_entries=storage)
    return sender, safety


async def test_dispatch_needs_no_control_runs_with_the_link_down_and_refusals_reach_the_ack(make_config, tmp_path):
    from tests.test_recordings import _cmd

    rep, bags, *_ = make(tmp_path)
    pokes = []
    sender, safety = _real_sender(make_config, rep, sdk_connected=False, battery=None,
                                  changed=lambda: pokes.append(1))
    safety.acquire_control("operator-1")          # someone else holds control: a setting still goes
    result = await sender.handle_command(_cmd("DELETE_STORAGE_ENTRY", {"folder_key": "bags", "name": "test.mcap"},
                                              by="operator-2"))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert result.result == {"folder_key": "bags", "name": "test.mcap", "bytes_freed": 100}
    assert not (bags / "test.mcap").exists()
    result = await sender.handle_command(_cmd("DELETE_STORAGE_ENTRY", {"folder_key": "logs", "name": "big.log"}))
    assert result.current_stage == "execution_failed"
    assert result.failure_reason.startswith("REJECTED_STORAGE_UNKNOWN")
    result = await sender.handle_command(_cmd("DELETE_STORAGE_ENTRY", {"folder_key": "bags"}))
    assert result.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    assert len(pokes) >= 2
    result = await sender.handle_command(_cmd("DELETE_STORAGE_ENTRY", {"folder_key": "bags", "name": "x"},
                                              by="mission:run-1"))
    assert result.failure_reason.startswith("REJECTED_NOT_ALLOWED_IN_MISSION")
