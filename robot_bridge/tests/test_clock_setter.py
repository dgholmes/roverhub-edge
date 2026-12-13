import asyncio
from pathlib import Path

import pytest

from clock_setter import AUTO_STEP_ABOVE_S, ClockKeeper, ClockRefused, has_cap_sys_time

OFF = 77_684.0


class Rig:
    def __init__(self, offset=OFF, can=True, busy=None, fail=None, nav=True):
        self.offset, self.can, self.busy, self.fail = offset, can, busy, fail
        self.set_to = []
        self.nav_restarts = []

        async def restart(why):
            self.nav_restarts.append(why)

        def set_clock(t):
            if self.fail:
                raise self.fail
            self.set_to.append(t)
            self.offset = 0.0

        self.keeper = ClockKeeper(offset=lambda: self.offset, busy=lambda: self.busy,
                                  restart_nav=restart if nav else None, can_set=lambda: self.can,
                                  set_clock=set_clock, wall=lambda: 1_000.0, now_iso=lambda: "NOW")


def run(coro):
    return asyncio.run(coro)


def test_a_step_moves_the_clock_by_the_offset_and_restarts_nav():
    rig = Rig()
    out = run(rig.keeper.sync())
    assert rig.set_to == [1_000.0 + OFF]
    assert out == {"stepped": True, "step_s": OFF, "nav_restarted": True}
    assert rig.nav_restarts == ["sync clock"]
    assert rig.keeper.status()["last_set_at"] == "NOW"
    assert rig.keeper.status()["last_step_s"] == OFF
    assert rig.keeper.status()["offset_s"] == 0.0


def test_a_clock_already_right_is_left_alone():
    rig = Rig(offset=0.2)
    assert run(rig.keeper.sync()) == {"stepped": False, "offset_s": 0.2}
    assert rig.set_to == [] and rig.nav_restarts == []


def test_a_small_step_does_not_restart_nav():
    rig = Rig(offset=0.8)
    assert run(rig.keeper.sync())["nav_restarted"] is False
    assert rig.nav_restarts == []


def test_an_unknown_time_is_refused():
    rig = Rig(offset=None)
    with pytest.raises(ClockRefused, match="REJECTED_CLOCK_UNKNOWN"):
        run(rig.keeper.sync())
    assert rig.keeper.status()["offset_s"] is None


def test_no_capability_is_refused_and_said_in_the_status():
    rig = Rig(can=False)
    with pytest.raises(ClockRefused, match="REJECTED_CLOCK_NOT_PERMITTED"):
        run(rig.keeper.sync())
    status = rig.keeper.status()
    assert status["can_set"] is False and "CAP_SYS_TIME" in status["problem"]
    assert rig.set_to == []


def test_a_busy_robot_is_refused():
    rig = Rig(busy="a mission run is active")
    with pytest.raises(ClockRefused, match="REJECTED_ROBOT_BUSY: a mission run is active"):
        run(rig.keeper.sync())
    assert rig.set_to == []


def test_a_failed_step_is_refused_and_remembered():
    rig = Rig(fail=PermissionError("Operation not permitted"))
    with pytest.raises(ClockRefused, match="Operation not permitted"):
        run(rig.keeper.sync())
    assert "Operation not permitted" in rig.keeper.status()["problem"]


def test_no_nav_stack_still_steps():
    rig = Rig(nav=False)
    assert run(rig.keeper.sync())["nav_restarted"] is False
    assert rig.set_to


def test_a_nav_restart_failure_leaves_the_step_standing():
    rig = Rig()

    async def broken(why):
        raise OSError("no unit")

    rig.keeper._restart_nav = broken
    out = run(rig.keeper.sync())
    assert out["stepped"] is True and out["nav_restarted"] is False


def test_the_automatic_loop_steps_only_a_large_offset():
    async def scenario(offset, busy=None):
        rig = Rig(offset=offset, busy=busy)
        ticks = 0

        async def sleep(_):
            nonlocal ticks
            ticks += 1
            if ticks > 2:
                raise asyncio.CancelledError

        with pytest.raises(asyncio.CancelledError):
            await rig.keeper.run(sleep=sleep)
        return rig

    assert run(scenario(AUTO_STEP_ABOVE_S - 1)).set_to == []
    assert len(run(scenario(OFF)).set_to) == 1
    assert run(scenario(OFF, busy="walking")).set_to == []


def test_has_cap_sys_time_reads_the_effective_set(tmp_path):
    with_cap = tmp_path / "with"
    with_cap.write_text("Name:\tpython\nCapEff:\t0000000002000000\n")
    without = tmp_path / "without"
    without.write_text("CapEff:\t0000000000000000\n")
    assert has_cap_sys_time(str(with_cap)) is True
    assert has_cap_sys_time(str(without)) is False
    assert has_cap_sys_time(str(tmp_path / "missing")) is False


def test_sync_clock_is_a_setting_allowed_at_any_battery_and_never_a_mission_step():
    from safety_manager import BATTERY_ALWAYS_COMMAND_TYPES, MISSION_FORBIDDEN_STEP_TYPES, SETTING_COMMAND_TYPES

    assert "SYNC_CLOCK" in SETTING_COMMAND_TYPES
    assert "SYNC_CLOCK" in BATTERY_ALWAYS_COMMAND_TYPES
    assert "SYNC_CLOCK" in MISSION_FORBIDDEN_STEP_TYPES


def test_the_bridge_wires_the_keeper_to_the_sender_the_heartbeat_and_the_loop():
    import pathlib

    main = (pathlib.Path(__file__).resolve().parent.parent / "main.py").read_text()
    assert "clock_keeper=clock_keeper," in main
    assert "clock_provider=clock_keeper.status," in main
    assert "clock_keeper.run()," in main


def test_the_unit_grants_cap_sys_time():
    import pathlib

    unit = (pathlib.Path(__file__).resolve().parents[2] / "deploy" / "roverhub-bridge.service").read_text()
    assert "AmbientCapabilities=CAP_SYS_TIME" in unit


# ---- vouching for the clock to nav_service.sh (2026-12-04) -----------------------

def _vouch_rig(tmp_path, offset):
    rig = Rig(offset=offset)
    rig.keeper._vouch_path = tmp_path / "state" / "clock.ok"
    return rig, rig.keeper._vouch_path


def test_a_right_clock_is_vouched_for(tmp_path):
    rig, path = _vouch_rig(tmp_path, 0.3)
    assert rig.keeper.vouch() is True
    assert path.is_file() and '"offset_s": 0.3' in path.read_text()


@pytest.mark.parametrize("offset", [None, 5.0, -2.0, OFF])
def test_a_wrong_or_unknown_clock_removes_the_vouch(tmp_path, offset):
    rig, path = _vouch_rig(tmp_path, 0.0)
    rig.keeper.vouch()
    assert path.is_file()
    rig.offset = offset
    assert rig.keeper.vouch() is False
    assert not path.exists()


def test_a_step_vouches_at_once(tmp_path):
    rig, path = _vouch_rig(tmp_path, OFF)
    assert not rig.keeper.vouch() and not path.exists()
    run(rig.keeper.sync())
    assert path.is_file()


def test_no_path_no_vouch():
    assert Rig(offset=0.0).keeper.vouch() is False


def test_run_vouch_vouches_before_its_first_sleep(tmp_path):
    rig, path = _vouch_rig(tmp_path, 0.1)

    async def stop(_):
        raise asyncio.CancelledError

    with pytest.raises(asyncio.CancelledError):
        run(rig.keeper.run_vouch(sleep=stop))
    assert path.is_file()


def test_the_default_path_is_nav_service_s(monkeypatch, tmp_path):
    from clock_setter import default_vouch_path
    monkeypatch.delenv("NAV_CLOCK_OK_FILE", raising=False)
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path))
    assert default_vouch_path() == tmp_path / "roverhub" / "clock.ok"
    monkeypatch.setenv("NAV_CLOCK_OK_FILE", "/x/y.ok")
    assert default_vouch_path() == Path("/x/y.ok")
