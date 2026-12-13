"""Changing floor in place (SET_FLOOR, 0.0.45; floor_switch.py) against a
fake nav relay and a real two-floor map on disk (test_multifloor_maps'
Building): the pose carried through both placements, a given pose, every
refusal with nothing touched, a failed swap put back, a relocalise the 3-D
map does not confirm, and the command on the sender and the safety gate.

Runs on a shared/ older than 0.0.45 too: only the command-level tests need
SetFloorParams, and they skip without it."""
import ast
import asyncio
import math
import os
import pathlib

import pytest

import floor_switch
import nav_map_choice
from floor_switch import FloorSwitcher, FloorSwitchError
from nav_link import FindResult, MapLoad, PlacedPose, PoseSample
from tests.test_map_sync import FakeNav, _cmd, _sender
from tests.test_multifloor_maps import LOBBY, PLACEMENT1, Building, _use
from tests.test_use_nav_map import FreshDevice

# The non-trivial placement (PLACEMENT1): floor 1 at (2, -1), turned 90 deg.
# The robot at (1, 0) facing +x on floor 0 is at (1, 1) facing -90 deg on floor 1.
HERE = (1.0, 0.0, 0.0)
THERE = (1.0, 1.0, -math.pi / 2)


class FakeLink:
    def __init__(self, mode="amcl", load_ok=True, select=None, found=True, matched=True, pose=HERE,
                 load_delay=0.0):
        self.localiser_mode = mode
        self.calls = []
        self.load_ok, self.select, self.found, self.matched = load_ok, select, found, matched
        self.load_delay = load_delay
        self.active_floor = None
        self.last_pose = None if pose is None else PoseSample(*pose, 0.01, 0.01, captured_at=0.0)

    async def load_map(self, kind, yaml_path, nav2="", obstacle_cloud="", timeout_s=30.0):
        self.calls.append(("load_map", kind, os.path.basename(yaml_path)))
        if self.load_delay:
            await asyncio.sleep(self.load_delay)
        ok = self.load_ok(kind, yaml_path) if callable(self.load_ok) else self.load_ok
        return MapLoad(kind, ok, yaml_path if ok else None, 0 if ok else 1, None if ok else "map_server said no")

    async def set_floor(self, map_id, floor, wait_s=4.0):
        self.calls.append(("set_floor", map_id, floor))
        return self.select

    async def set_initial_pose(self, x, y, yaw):
        self.calls.append(("initial_pose", round(x, 6), round(y, 6), round(yaw, 6)))
        return PlacedPose(self.matched, None if self.matched else "poor_fit", x, y, yaw, 0.8)

    async def find(self, hint, radius_m=None, whole_map=False, wait_s=40.0, floor=None):
        self.calls.append(("find", radius_m, whole_map, floor))
        outcome = "placed" if self.found else "refused"
        return FindResult(outcome, None if self.found else "ambiguous", "near",
                          (hint[0] + 0.05, hint[1], hint[2]) if self.found else None, 0.7, 0.5, 1.2, None, True)


class FakeMapSync:
    def __init__(self):
        self.active = False


@pytest.fixture(autouse=True)
def _fast(monkeypatch):
    import map_sync

    monkeypatch.setattr(map_sync, "NAV_RESTART_POLL_S", 0.01)
    monkeypatch.setattr(map_sync, "NAV_RESTART_WAIT_S", 0.2)
    monkeypatch.setattr(map_sync, "NAV_RESTART_STABLE_S", 0.01)


async def _rig(tmp_path, link=None, placement1=PLACEMENT1, busy=None, localised=True):
    FreshDevice(tmp_path)
    cloud = Building(placement1=placement1)
    _, gate, _ = _use(tmp_path, cloud)
    sync0, _, _ = _use(tmp_path, cloud, gate=gate)
    await sync0.use_map(LOBBY, 0, cloud.hashes[0])
    choice = nav_map_choice.read()
    link = link or FakeLink()
    told = {"switched": [], "localised": []}
    sync = FakeMapSync()
    switcher = FloorSwitcher(
        link=link, map_sync=sync, zone_gate=gate, map_id=lambda: LOBBY, zones_file=lambda: choice.zones_file,
        nav_env_file=str(tmp_path / "nav.env"), busy=busy or (lambda internal: None),
        localised=lambda: localised, clock=lambda: 0.5,
        on_switched=lambda device, floor: told["switched"].append((device.hash, device.floor_index, floor)),
        on_localised=told["localised"].append)
    return switcher, link, gate, cloud, told, sync


async def test_the_pose_is_carried_through_both_placements(tmp_path):
    switcher, link, gate, cloud, told, sync = await _rig(tmp_path)
    result = await switcher.switch_floor(1)
    assert result["switched"] is True and result["floor_index"] == 1 and result["map_hash"] == cloud.hashes[1]
    assert result["pose_source"] == "placement"
    assert (result["pose"]["x_m"], result["pose"]["y_m"]) == pytest.approx(THERE[:2], abs=1e-4)
    assert result["pose"]["yaw_rad"] == pytest.approx(THERE[2], abs=1e-4)
    assert result["locate"]["outcome"] == "confirmed" and result["locate"]["by"] == "cloud_finder"
    loads = sorted(c for c in link.calls if c[0] == "load_map")
    assert loads == [("load_map", "localisation", "floor1_localisation.yaml"),
                     ("load_map", "planning", "floor1_planning.yaml")]
    assert ("set_floor", LOBBY, 1) in link.calls
    (_, x, y, yaw) = next(c for c in link.calls if c[0] == "initial_pose")
    assert (x, y, yaw) == pytest.approx(THERE, abs=1e-6)
    assert ("find", floor_switch.CONFIRM_RADIUS_M, False, 1) in link.calls
    choice = nav_map_choice.read()
    assert choice.floor_index == 1 and choice.map_yaml.endswith("floor1_localisation.yaml")
    assert gate.floor == 1 and gate.check(5.5, 5.5).startswith("in_no_go_zone")
    assert told["switched"] == [(cloud.hashes[1], 1, 1)] and told["localised"] == [True]
    assert link.active_floor == 1      # later finds (Set position, auto-find) search floor 1
    assert not switcher.active and not sync.active


async def test_a_given_pose_is_used_as_it_is_and_needs_no_placement(tmp_path):
    switcher, link, gate, cloud, told, _ = await _rig(tmp_path, placement1=None, localised=False)
    result = await switcher.switch_floor(1, (4.0, -2.0, 0.5), internal=False)
    assert result["pose_source"] == "given"
    assert ("initial_pose", 4.0, -2.0, 0.5) in link.calls


async def test_the_same_floor_without_a_pose_is_nothing_to_do(tmp_path):
    switcher, link, *_ = await _rig(tmp_path)
    assert (await switcher.switch_floor(0))["switched"] is False
    assert link.calls == []


@pytest.mark.parametrize("kw, floor, words", [
    ({"localised": False}, 1, "REJECTED_FLOOR_NOT_LOCALISED"),
    ({"placement1": None}, 1, "REJECTED_FLOOR_NOT_PLACED"),
    ({"placement1": dict(PLACEMENT1, status="proposed")}, 1, "REJECTED_FLOOR_NOT_PLACED"),
    ({}, 4, "REJECTED_FLOOR_NOT_HELD"),
    ({"busy": lambda internal: "REJECTED_ESTOP: e-stopped"}, 1, "REJECTED_ESTOP"),
])
async def test_refusals_touch_nothing(tmp_path, kw, floor, words):
    switcher, link, gate, cloud, told, sync = await _rig(tmp_path, **kw)
    before = nav_map_choice.read_bytes()
    with pytest.raises(FloorSwitchError, match=words):
        await switcher.switch_floor(floor)
    assert link.calls == [] and nav_map_choice.read_bytes() == before and gate.floor == 0
    assert told == {"switched": [], "localised": []} and not sync.active and not switcher.active


async def test_a_map_being_sent_refuses_a_swap(tmp_path):
    switcher, link, gate, cloud, told, sync = await _rig(tmp_path)
    sync.active = True
    with pytest.raises(FloorSwitchError, match="REJECTED_MAP_SYNC_BUSY"):
        await switcher.switch_floor(1)
    assert link.calls == [] and sync.active      # still the sync's


async def test_a_run_refuses_only_a_persons_swap(tmp_path):
    def busy(internal):
        return None if internal else "REJECTED_RUN_ACTIVE: a run"

    switcher, *_ = await _rig(tmp_path, busy=busy)
    with pytest.raises(FloorSwitchError, match="REJECTED_RUN_ACTIVE"):
        await switcher.switch_floor(1, internal=False)
    assert (await switcher.switch_floor(1, internal=True))["switched"] is True


async def test_files_that_are_not_the_building_records_version_are_refused(tmp_path):
    switcher, link, gate, cloud, told, _ = await _rig(tmp_path)
    d = os.path.dirname(nav_map_choice.read().map_yaml)
    pgm = next(n for n in os.listdir(d) if n.startswith("floor1_localisation") and n.endswith(".pgm"))
    path = pathlib.Path(d, pgm)
    data = path.read_bytes()
    path.write_bytes(data[:-1] + bytes([data[-1] ^ 0xFF]))
    with pytest.raises(FloorSwitchError, match="REJECTED_FLOOR_STALE"):
        await switcher.switch_floor(1)
    assert link.calls == []


async def test_a_failed_load_puts_the_old_floor_back(tmp_path):
    link = FakeLink(load_ok=lambda kind, path: "floor1" not in path or kind != "planning")
    switcher, link, gate, cloud, told, sync = await _rig(tmp_path, link=link)
    before = nav_map_choice.read_bytes()
    with pytest.raises(FloorSwitchError, match="floor 0 is back"):
        await switcher.switch_floor(1)
    assert nav_map_choice.read_bytes() == before and gate.floor == 0 and gate.loaded
    assert ("load_map", "localisation", os.path.basename(nav_map_choice.read().map_yaml)) in link.calls
    assert link.calls[-1][0] in ("load_map", "set_floor") and ("set_floor", LOBBY, 0) in link.calls
    assert told["switched"] == [] and not sync.active


async def test_a_cloud_localiser_that_does_not_change_floor_fails_the_swap(tmp_path):
    switcher, link, gate, *_ = await _rig(tmp_path, link=FakeLink(select="no cloud for floor 1"))
    with pytest.raises(FloorSwitchError, match="3-D map did not change floor"):
        await switcher.switch_floor(1)
    assert nav_map_choice.read().floor_index == 0 and gate.floor == 0


async def test_a_restore_that_fails_leaves_the_zone_gate_refusing(tmp_path):
    switcher, link, gate, *_ = await _rig(tmp_path, link=FakeLink(load_ok=False))
    with pytest.raises(FloorSwitchError):
        await switcher.switch_floor(1)
    assert gate.check(0.0, 0.0) is not None and "restart the nav stack" in gate.problem


async def test_an_unconfirmed_relocalise_stays_on_the_new_floor_not_localised(tmp_path):
    switcher, link, gate, cloud, told, sync = await _rig(tmp_path, link=FakeLink(found=False))
    with pytest.raises(FloorSwitchError, match="floor_relocalise_failed"):
        await switcher.switch_floor(1)
    assert nav_map_choice.read().floor_index == 1 and gate.floor == 1
    assert told["switched"] and told["localised"] == [False] and not sync.active


async def test_a_2d_match_alone_never_confirms_a_floor(tmp_path):
    """Under AMCL a matched /initialpose is a 2-D scan match: the finder must
    still say so on the new floor's cloud."""
    switcher, link, gate, cloud, told, _ = await _rig(tmp_path, link=FakeLink(matched=True, found=False))
    with pytest.raises(FloorSwitchError, match="floor_relocalise_failed"):
        await switcher.switch_floor(1)


async def test_under_the_cloud_localiser_its_own_locate_confirms(tmp_path):
    switcher, link, gate, cloud, told, _ = await _rig(tmp_path, link=FakeLink(mode="cloud"))
    result = await switcher.switch_floor(1)
    assert result["locate"]["by"] == "cloud_localiser" and not any(c[0] == "find" for c in link.calls)
    (tmp_path / "b").mkdir()
    switcher2, link2, *_ = await _rig(tmp_path / "b", link=FakeLink(mode="cloud", matched=False))
    with pytest.raises(FloorSwitchError, match="floor_relocalise_failed"):
        await switcher2.switch_floor(1)


async def test_a_caller_that_stops_waiting_never_cuts_the_swap_short(tmp_path):
    switcher, link, gate, cloud, told, sync = await _rig(tmp_path, link=FakeLink(load_delay=0.05))
    waiter = asyncio.ensure_future(switcher.switch_floor(1))
    await asyncio.sleep(0.01)
    waiter.cancel()
    with pytest.raises(asyncio.CancelledError):
        await waiter
    assert sync.active                        # still swapping, still locked
    for _ in range(100):
        if not sync.active:
            break
        await asyncio.sleep(0.01)
    assert not sync.active and not switcher.active
    assert nav_map_choice.read().floor_index == 1 and gate.floor == 1


# ---- the command ------------------------------------------------------------------------


def _schema():
    from shared.schemas import commands

    if not hasattr(commands, "SetFloorParams"):
        pytest.skip("shared/ older than 0.0.45")
    return commands


class FakeSwitcher:
    def __init__(self, error=None):
        self.calls, self.error = [], error

    async def switch_floor(self, floor_index, pose=None, *, internal=True):
        self.calls.append((floor_index, pose, internal))
        if self.error:
            raise FloorSwitchError(self.error)
        return {"floor_index": floor_index, "switched": True}


async def test_set_floor_reaches_the_switcher_as_a_persons_swap(make_config):
    _schema()
    sender, _, _ = _sender(make_config, nav=FakeNav())
    sender.floor_switcher = FakeSwitcher()
    params = {"map_id": "map-office", "floor_index": 1, "pose": {"x_m": 1.0, "y_m": 2.0, "yaw_rad": 0.5}}
    result = await sender.handle_command(_cmd(params, t="SET_FLOOR"))
    assert result.current_stage == "execution_completed", result.failure_reason
    assert sender.floor_switcher.calls == [(1, (1.0, 2.0, 0.5), False)]
    assert result.result == {"floor_index": 1, "switched": True}


async def test_set_floor_refusals_are_named(make_config):
    _schema()
    sender, _, _ = _sender(make_config, nav=FakeNav())
    result = await sender.handle_command(_cmd({"map_id": "map-office", "floor_index": 1}, t="SET_FLOOR"))
    assert result.failure_reason.startswith("REJECTED_NAV_DISABLED")
    sender.floor_switcher = FakeSwitcher("REJECTED_FLOOR_NOT_PLACED: floor 1")
    result = await sender.handle_command(_cmd({"map_id": "map-office", "floor_index": 1}, t="SET_FLOOR"))
    assert result.failure_reason.startswith("REJECTED_FLOOR_NOT_PLACED")
    result = await sender.handle_command(_cmd({"map_id": "another", "floor_index": 1}, t="SET_FLOOR"))
    assert result.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH")


async def test_the_busy_reasons(make_config):
    sender, safety, _ = _sender(make_config, nav=FakeNav(active=True))
    assert sender.floor_busy_reason(True).startswith("REJECTED_NAV_GOAL_ACTIVE")
    sender, safety, _ = _sender(make_config, nav=FakeNav())
    assert sender.floor_busy_reason(False) is None


def test_the_gate_treats_set_floor_like_set_position():
    from safety_manager import (
        BATTERY_ALWAYS_COMMAND_TYPES,
        MAP_SYNC_LOCKED_COMMAND_TYPES,
        MISSION_FORBIDDEN_STEP_TYPES,
        SURVEY_LOCKED_COMMAND_TYPES,
    )

    for group in (BATTERY_ALWAYS_COMMAND_TYPES, MAP_SYNC_LOCKED_COMMAND_TYPES, MISSION_FORBIDDEN_STEP_TYPES,
                  SURVEY_LOCKED_COMMAND_TYPES):
        assert "SET_FLOOR" in group


def test_the_bridge_imports_no_0_0_45_name_at_module_level():
    """A device whose shared/ is older than 0.0.45 must still import the
    bridge: no module-level import of a name that version added."""
    new = {"SetFloorParams", "Pose2D", "FloorPlacement", "Staircase", "StairsState", "building_hash",
           "floor_to_floor", "zone_floor"}
    here = pathlib.Path(__file__).resolve().parents[1]
    for path in here.glob("*.py"):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in tree.body:
            if isinstance(node, ast.ImportFrom) and (node.module or "").startswith("shared"):
                assert not new & {a.name for a in node.names}, f"{path.name} imports {new & {a.name for a in node.names}}"


async def test_a_source_pose_is_carried_through_the_placements_ahead_of_a_given_estimate(tmp_path):
    """The stairs controller's handoff: its odometry pose on the floor it
    leaves beats its exit_pose estimate whenever both placements are usable,
    and needs no localised robot (nav is halted for the climb)."""
    switcher, link, gate, cloud, told, _ = await _rig(tmp_path, localised=False)
    result = await switcher.switch_floor(1, (9.0, 9.0, 0.0), internal=True, source_pose=HERE)
    assert result["pose_source"] == "placement"
    (_, x, y, yaw) = next(c for c in link.calls if c[0] == "initial_pose")
    assert (x, y, yaw) == pytest.approx(THERE, abs=1e-6)


async def test_an_unusable_placement_falls_back_to_the_given_pose(tmp_path):
    switcher, link, gate, cloud, told, _ = await _rig(
        tmp_path, placement1=dict(PLACEMENT1, status="proposed"), localised=False)
    result = await switcher.switch_floor(1, (9.0, 9.0, 0.0), internal=True, source_pose=HERE)
    assert result["pose_source"] == "given"
    assert next(c for c in link.calls if c[0] == "initial_pose")[1:3] == (9.0, 9.0)


async def test_an_estop_refuses_set_floor_but_not_the_bridges_own_swap(make_config):
    sender, safety, _ = _sender(make_config, nav=FakeNav())
    safety.trigger_estop()
    assert sender.floor_busy_reason(False).startswith("REJECTED_ESTOP")
    assert sender.floor_busy_reason(True) is None
