"""The map content hash on the bridge (tracker 1-5-01 / 1-5-09): the device
hashes the files its nav runs on as the backend hashes a stored floor, and a
walk, a Set position or a route leg planned on another version is refused.
A hash missing on either side is accepted with a warning."""
import json
import logging

import pytest

from map_integrity import DeviceMapHash, device_map_hash, map_hash_refusal, read_nav_env
from shared.schemas.map_hash import content_hash, grid_entry, zone_entries
from shared.schemas.maps import MapZone
from test_command_sender import NAV_MAP, _reset_params, nav_rig
from test_route_missions import nav_step, route_bridge

PIXELS = bytes([254, 254, 0, 205, 254, 0, 205, 205])
PLAN = bytes([254] * 8)
ORIGIN = (-5.4753, -17.8671)
ZONES = [{"zone_id": "z1", "kind": "no_go", "label": "Stairs", "polygon": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]}]


def _device(tmp_path, map_id=NAV_MAP, planning=True, env_extra=""):
    (tmp_path / "survey.pgm").write_bytes(b"P5\n# CREATOR: map_saver.cpp\n4 2\n255\n" + PIXELS)
    (tmp_path / "survey.yaml").write_text(
        "image: survey.pgm\nresolution: 0.05\norigin: [-5.4753, -17.8671, 0.0]\nnegate: 0\n")
    (tmp_path / "plan.pgm").write_bytes(b"P5\n4 2\n255\n" + PLAN)
    (tmp_path / "plan.yaml").write_text("image: plan.pgm\nresolution: 0.05\norigin: [-5.4753, -17.8671, 0.0]\n")
    (tmp_path / "zones.json").write_text(json.dumps({"version": 1, "map_id": map_id, "zones": ZONES}))
    lines = ["# the nav stack's maps", 'NAV_MAP_YAML="%s"' % (tmp_path / "survey.yaml"), "NAV_NAV2=true"]
    if planning:
        lines.append("NAV_PLANNING_YAML=%s\r" % (tmp_path / "plan.yaml"))  # saved on Windows
    (tmp_path / "nav.env").write_text("\n".join(lines) + "\n" + env_extra)
    return str(tmp_path / "zones.json"), str(tmp_path / "nav.env")


def _console_hash(map_id=NAV_MAP, planning=True):
    """What the backend stores for the same floor (maps/store.py)."""
    zones = [MapZone(map_id=map_id, **{**z, "polygon": [tuple(p) for p in z["polygon"]]}) for z in ZONES]
    plan = grid_entry(b"P5\n4 2\n255\n" + PLAN, 0.05, ORIGIN) if planning else None
    return content_hash(map_id, grid_entry(b"P5\n4 2\n255\n" + PIXELS, 0.05, ORIGIN), plan, zone_entries(zones))


# --- the device's hash -----------------------------------------------------------


def test_the_device_hashes_to_the_consoles_number(tmp_path):
    zones, env = _device(tmp_path)
    device = device_map_hash(NAV_MAP, zones, env)
    assert device.problem is None
    assert device.hash == _console_hash()
    assert device.map_yaml.endswith("survey.yaml") and device.planning_yaml.endswith("plan.yaml")


def test_localisation_only_hashes_without_a_planning_grid(tmp_path):
    zones, env = _device(tmp_path, planning=False)
    assert device_map_hash(NAV_MAP, zones, env).hash == _console_hash(planning=False)


@pytest.mark.parametrize("map_id, zones, env, problem", [
    ("", "z", "e", "NAV_MAP_ID is not set"),
    ("m", "", "e", "NAV_ZONES_FILE is not set"),
])
def test_unset_settings_leave_no_hash(map_id, zones, env, problem):
    assert device_map_hash(map_id, zones, env) == DeviceMapHash(None, problem)


def test_an_unreadable_env_file_or_a_missing_map_leaves_no_hash(tmp_path):
    zones, env = _device(tmp_path)
    missing = device_map_hash(NAV_MAP, zones, str(tmp_path / "nope.env"))
    assert missing.hash is None and "nope.env" in missing.problem
    (tmp_path / "survey.pgm").unlink()
    gone = device_map_hash(NAV_MAP, zones, env)
    assert gone.hash is None and "survey.pgm" in gone.problem


def test_an_env_file_without_the_map_says_so(tmp_path):
    (tmp_path / "nav.env").write_text("NAV_NAV2=false\n")
    result = device_map_hash(NAV_MAP, str(tmp_path / "zones.json"), str(tmp_path / "nav.env"))
    assert result.hash is None and "NAV_MAP_YAML" in result.problem


def test_the_env_file_is_read_like_nav_service_sh(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    (tmp_path / "e").write_text("# c\n\nA='x y'\nB=~/maps/m.yaml\r\nC=\n")
    values = read_nav_env(str(tmp_path / "e"))
    assert values["A"] == "x y" and values["C"] == ""
    assert values["B"].replace("\\", "/").endswith("/maps/m.yaml") and not values["B"].startswith("~")
    (tmp_path / "bad").write_text("not a pair\n")
    with pytest.raises(ValueError):
        read_nav_env(str(tmp_path / "bad"))


# --- the rule ----------------------------------------------------------------------


def test_the_rule(caplog):
    good = DeviceMapHash("a" * 64)
    assert map_hash_refusal(good, "a" * 64, "m") is None
    refusal = map_hash_refusal(good, "b" * 64, "m", "the goal")
    assert refusal.startswith("REJECTED_NAV_MAP_HASH_MISMATCH: the goal was planned on version bbbbbbbbbbbb")
    assert "aaaaaaaaaaaa" in refusal and "guide 15" in refusal
    with caplog.at_level(logging.WARNING, logger="robot_bridge.map_integrity"):
        assert map_hash_refusal(good, None, "m") is None
        assert map_hash_refusal(DeviceMapHash(None, "no zones"), "b" * 64, "m") is None
        assert map_hash_refusal(None, None, "m") is None
    warnings = [r.getMessage() for r in caplog.records]
    assert len(warnings) == 2
    assert "carries no map hash" in warnings[0] and "no zones" in warnings[1]


# --- through the command sender -----------------------------------------------------


async def _rig(make_config, device_hash="a" * 64):
    rig = await nav_rig(make_config)
    rig.sender._nav_map_hash = DeviceMapHash(device_hash, None if device_hash else "not hashed")
    return rig


async def test_a_goal_planned_on_another_version_is_refused(make_config):
    rig = await _rig(make_config)
    cmd = await rig.goto(accept=False, map_hash="b" * 64)
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_HASH_MISMATCH: the goal ")
    assert rig.goals() == [] and rig.safety.control_owner is None


@pytest.mark.parametrize("device_hash, command_hash", [
    ("a" * 64, "a" * 64), ("a" * 64, None), (None, "b" * 64), (None, None)])
async def test_a_matching_or_missing_hash_walks(make_config, device_hash, command_hash):
    rig = await _rig(make_config, device_hash)
    extra = {} if command_hash is None else {"map_hash": command_hash}
    cmd = await rig.goto(**extra)
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert len(rig.goals()) == 1


async def test_the_map_id_is_still_checked_first(make_config):
    rig = await _rig(make_config)
    cmd = await rig.goto(accept=False, map_id="map-old", map_hash="b" * 64)
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH: ")


async def test_a_position_placed_on_another_version_is_refused(make_config):
    rig = await _rig(make_config)
    cmd = await rig.send("RESET_POSITION", params=_reset_params(map_hash="b" * 64))
    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_HASH_MISMATCH: the position ")
    assert rig.initial_poses() == []
    ok = await rig.send("RESET_POSITION", params=_reset_params(map_hash="a" * 64), command_id="cmd-2")
    assert ok.current_stage == "execution_completed", ok.failure_reason


async def test_a_route_with_a_leg_on_another_version_does_not_start(make_config):
    b = await route_bridge(make_config)
    b.rig.sender._nav_map_hash = DeviceMapHash("a" * 64)
    goal = {"x_m": 3.0, "y_m": 0.0, "yaw_rad": None, "map_id": NAV_MAP, "floor_id": "0", "map_hash": "b" * 64}
    started = await b.start([nav_step("wp-1"), nav_step("wp-2", goal=goal)])
    assert started.failure_reason.startswith("REJECTED_NAV_MAP_HASH_MISMATCH: waypoint wp-2 "), \
        started.failure_reason
    assert b.rig.goals() == [] and b.executor.active_run is None
    assert b.rig.safety.control_owner is None
