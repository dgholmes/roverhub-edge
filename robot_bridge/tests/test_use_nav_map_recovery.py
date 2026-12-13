"""Use this map (USE_NAV_MAP) when the nav stack is slower to restart than
NAV_RESTART_WAIT_S (rover-jetson 2026-12-09: the old stack took 3.5 min to
stop): the command still fails REJECTED_NAV_NOT_RUNNING, but the bridge keeps
watching the unit and lifts the zone gate's refusal once the stack is back --
only for that refusal, only while it still runs that map. Zones that did not
load stay refused until a restart, as before. Fakes from test_use_nav_map."""
import asyncio
import logging

import pytest

import map_sync
from nav_zones import goal_zone_rejection
from tests.test_use_nav_map import LOBBY, Cloud, FakeSystem, FreshDevice, _sync


@pytest.fixture(autouse=True)
def _fast(monkeypatch):
    monkeypatch.setattr(map_sync, "NAV_RESTART_POLL_S", 0.01)
    monkeypatch.setattr(map_sync, "NAV_RESTART_WAIT_S", 0.1)
    monkeypatch.setattr(map_sync, "NAV_RESTART_STABLE_S", 0.01)
    monkeypatch.setattr(map_sync, "NAV_RECOVERY_WAIT_S", 2.0)


def _slow(tmp_path, cloud=None):
    """A device whose nav stack does not come back within the wait: after the
    SIGINT the unit has no main process until the test brings it back."""
    FreshDevice(tmp_path)
    cloud, system = cloud or Cloud(), FakeSystem(restarts=None)
    sync, gate, switched = _sync(tmp_path, cloud, system)
    return cloud, system, sync, gate


def _back(system, pid=6161):
    system.pid, system.state = pid, "active"


async def _timed_out(sync, cloud, map_id=LOBBY):
    with pytest.raises(map_sync.MapSyncRefused, match="did not come back") as caught:
        await sync.use_map(map_id, 0, cloud.hash)
    return str(caught.value)


async def test_a_slow_stack_that_comes_back_lifts_the_refusal(tmp_path, caplog):
    cloud, system, sync, gate = _slow(tmp_path)
    words = await _timed_out(sync, cloud)
    assert words.startswith("REJECTED_NAV_NOT_RUNNING: ")
    assert "refused until the nav stack is back" in words
    refused = gate.check(0.0, 0.0)
    assert "did not come back" in refused and "until the nav stack is back" in refused
    assert "restart the nav stack and the bridge" not in refused
    assert goal_zone_rejection(gate, 0.0, 0.0) is not None

    watcher = sync._recovery
    assert watcher is not None and not watcher.done()
    _back(system)
    with caplog.at_level(logging.INFO, logger="robot_bridge.map_sync"):
        await asyncio.wait_for(watcher, 2)
    assert gate.loaded and gate.check(0.0, 0.0) is None
    assert goal_zone_rejection(gate, 0.0, 0.0) is None
    assert gate.zones.map_id == LOBBY
    assert any("came back (MainPID 6161)" in r.getMessage() and "accepted again" in r.getMessage()
               for r in caplog.records)


async def test_a_stack_that_comes_up_and_dies_is_not_back(tmp_path):
    cloud, system, sync, gate = _slow(tmp_path)
    await _timed_out(sync, cloud)
    # a new process, but the unit failed: still refused, still watching
    system.pid, system.state = 6161, "failed"
    await asyncio.sleep(0.1)
    assert not gate.loaded and not sync._recovery.done()
    _back(system)
    await asyncio.wait_for(sync._recovery, 2)
    assert gate.loaded


async def test_a_later_use_cancels_the_earlier_watcher(tmp_path):
    cloud, system, sync, gate = _slow(tmp_path)
    await _timed_out(sync, cloud)
    first = sync._recovery
    # running again but not yet active: the first watcher does not count it,
    # and the second switch may signal it
    system.pid, system.state = 5000, "activating"
    atrium = Cloud(map_id="map-atrium")
    sync._fetch = atrium.fetch
    await _timed_out(sync, atrium, "map-atrium")
    assert first.cancelled()
    second = sync._recovery
    assert second is not first and "map-atrium" in gate.problem
    _back(system, 7000)
    await asyncio.wait_for(second, 2)
    # the refusal lifted is the second switch's, with the second map's zones
    assert gate.loaded and gate.zones.map_id == "map-atrium"


async def test_a_map_changed_meanwhile_is_never_cleared(tmp_path):
    cloud, system, sync, gate = _slow(tmp_path)
    await _timed_out(sync, cloud)
    refusal = gate.problem
    sync._map_id = "map-other"          # something else moved the bridge's map
    _back(system)
    await asyncio.wait_for(sync._recovery, 2)
    assert gate.problem == refusal and not gate.loaded


async def test_a_refusal_set_for_another_reason_is_never_cleared(tmp_path):
    cloud, system, sync, gate = _slow(tmp_path)
    await _timed_out(sync, cloud)
    gate.refuse_all("restoring the map files failed")
    _back(system)
    await asyncio.wait_for(sync._recovery, 2)
    assert gate.problem == "restoring the map files failed"


async def test_zones_that_did_not_load_stay_refused_for_good(tmp_path, monkeypatch):
    cloud, system, sync, gate = _slow(tmp_path)

    def broken(path, map_id):
        gate.problem, gate.zones = "zones.json is not JSON", None
        return gate.problem

    monkeypatch.setattr(gate, "reload", broken)
    words = await _timed_out(sync, cloud)
    assert "its zones did not load" in words and "until that is put right" in words
    assert sync._recovery is None
    assert "restart the nav stack and the bridge" in gate.check(0.0, 0.0)
    _back(system)
    await asyncio.sleep(0.1)
    assert not gate.loaded and "did not come back" in gate.problem


async def test_zones_that_did_not_load_after_a_prompt_restart_stay_refused(tmp_path, monkeypatch):
    FreshDevice(tmp_path)
    cloud = Cloud()
    sync, gate, _ = _sync(tmp_path, cloud, FakeSystem())

    def broken(path, map_id):
        gate.problem, gate.zones = "zones.json is not JSON", None
        return gate.problem

    monkeypatch.setattr(gate, "reload", broken)
    with pytest.raises(map_sync.MapSyncError, match="zones did not load"):
        await sync.use_map(LOBBY, 0, cloud.hash)
    assert sync._recovery is None and not gate.loaded
    assert "restart the nav stack and the bridge" in gate.problem


async def test_a_watcher_past_its_window_still_lifts_the_refusal_when_the_stack_comes_back(
        tmp_path, monkeypatch, caplog):
    """2026-12-13: the stack came back 11 min after the old watcher gave up,
    and every walk stayed refused until a bridge restart. It never gives up."""
    monkeypatch.setattr(map_sync, "NAV_RECOVERY_WAIT_S", 0.1)
    cloud, system, sync, gate = _slow(tmp_path)
    await _timed_out(sync, cloud)
    refusal = gate.problem
    with caplog.at_level(logging.ERROR, logger="robot_bridge.map_sync"):
        await asyncio.sleep(0.4)                      # well past the window
    assert gate.problem == refusal and not sync._recovery.done()
    assert any(r.levelno == logging.ERROR and "still watching" in r.getMessage() for r in caplog.records)
    assert sum("has still not come back" in r.getMessage() for r in caplog.records) == 1   # said once
    _back(system)
    await asyncio.wait_for(sync._recovery, 2)
    assert gate.loaded and gate.check(0.0, 0.0) is None
