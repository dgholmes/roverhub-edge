"""bridge_state: the E-Stop latch and the control owner survive a restart
(tracker 2-05). Each "restart" here is a fresh SafetyManager reading the file
the previous one left."""
import json
import logging
import threading

import pytest

from bridge_state import (
    ACTIVITY_PERSIST_S,
    OWNER_RESTORE_FALLBACK_S,
    STATE_FILE_NAME,
    StateWriter,
    decide_restore,
    default_state_dir,
    open_bridge_state,
    read_state_file,
    state_path,
    write_state_file,
)
from safety_manager import SafetyManager

ROBOT = "robot-dev-01"
OPERATOR = "operator-dev"


class WallClock:
    def __init__(self, t=1_800_000_000.0):
        self.t = t

    def __call__(self):
        return self.t


def _config(make_config, tmp_path, **overrides):
    return make_config(bridge_state_dir=str(tmp_path), **overrides)


def _boot(make_config, tmp_path, clock=None, boot_id="boot-a", **overrides):
    """One bridge start: a fresh SafetyManager restored from tmp_path."""
    config = _config(make_config, tmp_path, **overrides)
    safety = SafetyManager(config)
    restored, persister = open_bridge_state(config, safety, boot_id, clock=clock or WallClock())
    return safety, restored, persister


def _file(tmp_path):
    return json.loads((tmp_path / STATE_FILE_NAME).read_text())


# --- first boot and the latch ------------------------------------------------


def test_first_boot_is_unlatched_with_nobody_in_control(make_config, tmp_path):
    safety, restored, persister = _boot(make_config, tmp_path)
    assert safety.estop_active is False and safety.control_owner is None
    assert restored.owner_idle_s is None
    assert persister.close()
    assert _file(tmp_path)["estop_latched"] is False  # written, so the next start is not "first"


def test_a_latched_estop_survives_a_restart_and_refuses_commands(make_config, tmp_path):
    safety, _, persister = _boot(make_config, tmp_path)
    safety.trigger_estop()
    assert persister.close()
    assert _file(tmp_path)["estop_latched"] is True

    after, restored, _ = _boot(make_config, tmp_path, boot_id="boot-b")
    assert after.estop_active is True and restored.estop_latched is True
    result = after.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=True, battery_percent=80.0)
    assert result.rejection_code == "REJECTED_ESTOP"
    # Release still works, and is the only way out.
    assert after.check("RESET_ESTOP", sdk_connected=True, battery_percent=80.0).approved


def test_a_latch_restored_however_old(make_config, tmp_path):
    clock = WallClock()
    safety, _, persister = _boot(make_config, tmp_path, clock=clock)
    safety.trigger_estop()
    persister.close()
    clock.t += 30 * 24 * 3600  # a month in a drawer
    after, _, _ = _boot(make_config, tmp_path, clock=clock)
    assert after.estop_active is True


def test_release_estop_is_remembered_too(make_config, tmp_path):
    safety, _, persister = _boot(make_config, tmp_path)
    safety.trigger_estop()
    safety.clear_estop()
    persister.close()
    after, _, _ = _boot(make_config, tmp_path)
    assert after.estop_active is False


def test_the_file_carries_the_writers_boot_id_and_robot(make_config, tmp_path):
    safety, _, persister = _boot(make_config, tmp_path, boot_id="boot-xyz")
    safety.trigger_estop()
    persister.close()
    data = _file(tmp_path)
    assert data["bridge_boot_id"] == "boot-xyz" and data["robot_id"] == ROBOT
    assert data["version"] == 1 and isinstance(data["written_at"], float)


# --- unreadable files fail safe ------------------------------------------------


@pytest.mark.parametrize("content", [
    b"{not json",
    b"\xff\xfe\x00garbage",
    b"[1, 2, 3]",
    b"",
    json.dumps({"version": 1, "robot_id": ROBOT, "estop_latched": "no", "control_owner": None}).encode(),
    json.dumps({"version": 99, "robot_id": ROBOT, "estop_latched": False, "control_owner": None}).encode(),
    json.dumps({"version": 1, "robot_id": ROBOT, "estop_latched": False, "control_owner": 7}).encode(),
    json.dumps({"version": 1, "robot_id": ROBOT, "estop_latched": False, "control_owner": OPERATOR,
                "last_command_at": "yesterday"}).encode(),
])
def test_a_corrupt_file_restores_latched_with_a_loud_log(make_config, tmp_path, caplog, content):
    (tmp_path / STATE_FILE_NAME).write_bytes(content)
    with caplog.at_level(logging.ERROR, logger="robot_bridge.bridge_state"):
        safety, restored, persister = _boot(make_config, tmp_path)
    assert safety.estop_active is True and safety.control_owner is None
    assert any("E-Stop LATCHED" in r.getMessage() for r in caplog.records if r.levelno >= logging.ERROR)
    # Rewritten as a valid, latched file: the next start reads it, latched.
    persister.close()
    assert _file(tmp_path)["estop_latched"] is True


def test_a_file_for_another_robot_restores_latched(make_config, tmp_path):
    write_state_file(tmp_path / STATE_FILE_NAME, {
        "version": 1, "robot_id": "someone-else", "estop_latched": False, "control_owner": None})
    safety, restored, _ = _boot(make_config, tmp_path)
    assert safety.estop_active is True
    assert "someone-else" in restored.summary


def test_an_unreadable_file_restores_latched(make_config, tmp_path):
    # A directory where the file should be: exists, cannot be read as a file.
    (tmp_path / STATE_FILE_NAME).mkdir()
    safety, _, persister = _boot(make_config, tmp_path)
    assert safety.estop_active is True
    persister.close()  # the write fails too; logged, never raised


# --- the control owner ---------------------------------------------------------


def _held(make_config, tmp_path, owner, clock):
    safety, _, persister = _boot(make_config, tmp_path, clock=clock)
    persister.note_command()
    safety.acquire_control(owner)
    persister.close()


def test_an_operators_hold_is_restored_with_its_age(make_config, tmp_path):
    clock = WallClock()
    _held(make_config, tmp_path, OPERATOR, clock)
    clock.t += 12.0
    after, restored, _ = _boot(make_config, tmp_path, clock=clock)
    assert after.control_owner == OPERATOR
    assert restored.owner_idle_s == pytest.approx(12.0)
    # Restored as the owner: someone else is refused, the owner is not.
    assert after.check("DRIVE", sdk_connected=True, battery_percent=80.0,
                       initiated_by="someone-else").rejection_code == "REJECTED_NOT_CONTROL_OWNER"
    assert after.check("SET_OBSTACLE_AVOIDANCE", sdk_connected=True, battery_percent=80.0,
                       initiated_by=OPERATOR).approved
    # And anyone may still hand it back: a restored hold locks nobody out.
    assert after.check("RELEASE_CONTROL", sdk_connected=True, battery_percent=80.0,
                       initiated_by="someone-else").approved


def test_a_hold_idle_past_idle_power_downs_window_is_dropped(make_config, tmp_path):
    clock = WallClock()
    _held(make_config, tmp_path, OPERATOR, clock)
    clock.t += 301.0  # IDLE_PASSIVE_TIMEOUT_S defaults to 300
    after, restored, persister = _boot(make_config, tmp_path, clock=clock)
    assert after.control_owner is None and restored.owner_idle_s is None
    assert "past idle power-down" in restored.summary
    persister.close()
    assert _file(tmp_path)["control_owner"] is None  # dropped on disk too


def test_the_window_follows_idle_passive_timeout(make_config, tmp_path):
    clock = WallClock()
    _held(make_config, tmp_path, OPERATOR, clock)
    clock.t += 61.0
    after, _, _ = _boot(make_config, tmp_path, clock=clock, idle_passive_timeout_s=60.0)
    assert after.control_owner is None


def test_with_idle_off_the_window_is_the_fallback(make_config, tmp_path):
    clock = WallClock()
    _held(make_config, tmp_path, OPERATOR, clock)
    clock.t += OWNER_RESTORE_FALLBACK_S - 1
    after, _, _ = _boot(make_config, tmp_path, clock=clock, idle_passive_timeout_s=0.0)
    assert after.control_owner == OPERATOR
    clock.t += 2
    after, _, _ = _boot(make_config, tmp_path, clock=clock, idle_passive_timeout_s=0.0)
    assert after.control_owner is None


def test_a_clock_that_went_back_drops_the_hold(make_config, tmp_path):
    clock = WallClock()
    _held(make_config, tmp_path, OPERATOR, clock)
    clock.t -= 3600  # rebooted with no RTC, an hour in the past
    after, restored, _ = _boot(make_config, tmp_path, clock=clock)
    assert after.control_owner is None and "clock went back" in restored.summary


@pytest.mark.parametrize("owner", ["mission:run-1", "nav:goal-1"])
def test_automation_holds_are_never_restored(make_config, tmp_path, owner):
    clock = WallClock()
    _held(make_config, tmp_path, owner, clock)
    clock.t += 1.0
    after, restored, _ = _boot(make_config, tmp_path, clock=clock)
    assert after.control_owner is None
    assert "ended with the previous bridge" in restored.summary


def test_latch_and_owner_are_restored_together(make_config, tmp_path):
    clock = WallClock()
    safety, _, persister = _boot(make_config, tmp_path, clock=clock)
    persister.note_command()
    safety.acquire_control(OPERATOR)
    safety.trigger_estop()
    persister.close()
    after, _, _ = _boot(make_config, tmp_path, clock=clock)
    assert after.estop_active is True and after.control_owner == OPERATOR


def test_command_activity_is_written_at_most_every_activity_period(make_config, tmp_path):
    clock = WallClock()
    writes = []
    config = _config(make_config, tmp_path)
    safety = SafetyManager(config)
    writer = StateWriter(tmp_path / STATE_FILE_NAME, write=lambda path, data: writes.append(data))
    _, persister = open_bridge_state(config, safety, "boot", clock=clock, writer=writer)
    writer.flush()
    writes.clear()

    persister.note_command()  # nobody holds control: nothing to write
    writer.flush()
    assert writes == []
    safety.acquire_control(OPERATOR)
    writer.flush()
    assert len(writes) == 1 and writes[-1]["last_command_at"] == clock.t
    for _ in range(10):  # a driving operator: keepalives every second
        clock.t += 1.0
        persister.note_command()
    writer.flush()
    assert len(writes) == 1
    clock.t += ACTIVITY_PERSIST_S
    persister.note_command()
    writer.flush()
    assert len(writes) == 2 and writes[-1]["last_command_at"] == clock.t


def test_a_valid_unchanged_file_is_not_rewritten_on_start(make_config, tmp_path):
    """A bridge crash-looping on an unreachable robot starts every 5 s; each
    start must not wear the SD card with a write that changes nothing."""
    safety, _, persister = _boot(make_config, tmp_path)
    safety.trigger_estop()
    persister.close()
    writes = []
    config = _config(make_config, tmp_path)
    writer = StateWriter(tmp_path / STATE_FILE_NAME, write=lambda path, data: writes.append(data))
    open_bridge_state(config, SafetyManager(config), "boot-2", clock=WallClock(), writer=writer)
    writer.flush()
    assert writes == []


# --- the E-Stop path never waits on the disk --------------------------------------


def test_trigger_estop_returns_before_the_write_lands(make_config, tmp_path):
    gate = threading.Event()
    landed = []

    def slow_write(path, data):
        gate.wait(5)
        landed.append(data)

    config = _config(make_config, tmp_path)
    safety = SafetyManager(config)
    writer = StateWriter(tmp_path / STATE_FILE_NAME, write=slow_write)
    open_bridge_state(config, safety, "boot", clock=WallClock(), writer=writer)
    safety.trigger_estop()  # the first write is still blocked: this must not wait
    assert safety.estop_active is True
    gate.set()
    assert writer.flush()
    assert landed[-1]["estop_latched"] is True  # coalesced to the newest


def test_a_failing_write_is_logged_once_and_never_raises(make_config, tmp_path, caplog):
    def broken(path, data):
        raise OSError("read-only file system")

    config = _config(make_config, tmp_path)
    safety = SafetyManager(config)
    writer = StateWriter(tmp_path / STATE_FILE_NAME, write=broken)
    with caplog.at_level(logging.ERROR, logger="robot_bridge.bridge_state"):
        open_bridge_state(config, safety, "boot", clock=WallClock(), writer=writer)
        writer.flush()
        safety.trigger_estop()
        writer.flush()
        safety.clear_estop()
        writer.flush()
    assert safety.estop_active is False
    assert len([r for r in caplog.records if "could not write" in r.getMessage()]) == 1


def test_a_persist_hook_that_raises_never_affects_the_latch(make_config):
    safety = SafetyManager(make_config())

    def boom():
        raise RuntimeError("boom")

    safety.on_persist = boom
    safety.trigger_estop()
    assert safety.estop_active is True
    safety.acquire_control(OPERATOR)
    assert safety.control_owner == OPERATOR


def test_safety_persists_only_on_change(make_config):
    safety = SafetyManager(make_config())
    calls = []
    safety.on_persist = lambda: calls.append((safety.estop_active, safety.control_owner))
    safety.trigger_estop()
    safety.trigger_estop()  # handle_command latches twice; one write
    safety.acquire_control(OPERATOR)
    safety.acquire_control(OPERATOR)
    safety.release_control()
    safety.clear_estop()
    safety.clear_estop()
    assert calls == [(True, None), (True, OPERATOR), (True, None), (False, None)]


def test_restore_calls_no_listener(make_config):
    safety = SafetyManager(make_config())
    called = []
    safety.on_persist = lambda: called.append("persist")
    safety.on_control_change = lambda: called.append("publish")
    safety.restore(True, OPERATOR)
    assert safety.estop_active is True and safety.control_owner == OPERATOR
    assert called == []


# --- the file itself ---------------------------------------------------------------


def test_writes_are_atomic_and_leave_no_temp_file(tmp_path):
    path = tmp_path / "nested" / STATE_FILE_NAME
    write_state_file(path, {"a": 1})
    write_state_file(path, {"a": 2})
    assert read_state_file(path) == {"a": 2}
    assert sorted(p.name for p in path.parent.iterdir()) == [STATE_FILE_NAME]


def test_a_missing_file_reads_as_none(tmp_path):
    assert read_state_file(tmp_path / STATE_FILE_NAME) is None


def test_the_default_dir_is_xdg_state_then_home(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    assert default_state_dir() == tmp_path / "roverhub"
    assert state_path("") == tmp_path / "roverhub" / STATE_FILE_NAME
    monkeypatch.delenv("XDG_STATE_HOME")
    assert default_state_dir().parts[-3:] == (".local", "state", "roverhub")
    assert state_path(str(tmp_path / "x")) == tmp_path / "x" / STATE_FILE_NAME


def test_decide_restore_is_pure():
    first = decide_restore(None, None, ROBOT, 0.0, 300.0)
    assert (first.estop_latched, first.control_owner) == (False, None)
    broken = decide_restore(None, "boom", ROBOT, 0.0, 300.0)
    assert (broken.estop_latched, broken.control_owner) == (True, None)
