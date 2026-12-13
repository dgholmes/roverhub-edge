"""Legs on other floors (schema 0.0.45): a goal on a floor the robot is not on
is refused (it would be walked in the wrong frame), while START_MISSION
checks a later leg of a climbing route against the device's copy of THAT
floor and that floor's zones. The whole climb is proved across the repos in
the root's tests/integration/test_edge_climbs_two_floors.py."""
import pytest

from dobot_adapter import SdkExecutionError
from map_integrity import DeviceMapHash
from nav_zones import NavZoneGate, Zone, ZoneSet, goal_zone_rejection
from route_checks import start_problem
from shared.schemas.missions import NavStep
from test_command_sender import NAV_MAP, nav_rig

H0, H1 = "a" * 64, "b" * 64


def _leg(floor_id, map_hash, x=1.5, y=-2.0, wid="w1"):
    return NavStep.model_validate({"kind": "navigate", "blockId": f"wp:{wid}:go", "label": wid, "waypointId": wid,
                                   "goal": {"x_m": x, "y_m": y, "yaw_rad": None, "map_id": NAV_MAP,
                                            "floor_id": floor_id, "map_hash": map_hash}})


async def _rig(make_config, held=None):
    rig = await nav_rig(make_config)
    rig.sender.set_nav_map(NAV_MAP, DeviceMapHash(H0, floor_index=0))
    rig.sender.floor_hashes = lambda: dict({"0": H0, "1": H1} if held is None else held)
    return rig


async def test_a_goal_on_another_floor_is_refused(make_config):
    rig = await _rig(make_config)
    cmd = await rig.goto(accept=False, floor_id="1", map_hash=H1)
    assert cmd.failure_reason.startswith("REJECTED_NAV_WRONG_FLOOR"), cmd.failure_reason
    assert rig.goals() == []
    ok = await rig.goto(floor_id="0", map_hash=H0)
    assert ok.current_stage == "execution_completed", ok.failure_reason


def _check(rig, steps):
    return start_problem(steps, rig.nav, rig.sender._check_map, rig.sender._nav_zone_gate, rig.sender._require_nav)


async def test_a_later_leg_is_checked_against_its_own_floors_copy(make_config):
    rig = await _rig(make_config)
    assert _check(rig, [_leg("0", H0), _leg("1", H1, wid="w2")]) is None
    # The other floor's leg planned on another version of THAT floor.
    with pytest.raises(SdkExecutionError, match="REJECTED_NAV_MAP_HASH_MISMATCH"):
        _check(rig, [_leg("1", "c" * 64)])
    rig.sender.floor_hashes = lambda: {"0": H0}
    with pytest.raises(SdkExecutionError, match="REJECTED_FLOOR_NOT_HELD"):
        _check(rig, [_leg("1", H1)])


def test_the_gate_checks_a_point_against_its_own_floors_zones():
    square = ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))
    hole = Zone(zone_id="z1", kind="no_go", label="Atrium", polygon=square, floor=1)
    gate = NavZoneGate(ZoneSet(map_id=NAV_MAP, no_go=(hole,), geofences=(), stairs=()), 0.0)
    assert gate.check(0.5, 0.5) is None                       # floor 0 active: no hole here
    assert goal_zone_rejection(gate, 0.5, 0.5, floor=1).startswith("REJECTED_NAV_GOAL_IN_NO_GO_ZONE")
    assert goal_zone_rejection(gate, 0.5, 0.5, floor=0) is None
