"""Multi-floor maps on the device (schema 0.0.45, spec 2026-12-10 sections
5.5, 8.1): floors.py's facts and maths, the zone gate's active floor,
map_integrity's per-floor hash, pose_memory's floor key, and map_sync
holding every floor (Use this map) and syncing a floor it holds but does not
run on. Real files in a temp dir, a fake cloud, no ROS.

Every test here runs on a shared/ older than 0.0.45 too (CI may use shared
master): nothing below imports a 0.0.45 name except where it is skipped."""
import json
import math
import os

import pytest

import nav_map_choice
from floors import (
    FloorError,
    Placement,
    floor_content_hash,
    floor_hashes,
    floor_to_floor,
    held_floors,
    placement_of,
    read_building,
    usable_for_pose,
    zone_floor,
)
from map_integrity import device_floor_hashes, device_map_hash
from map_sync import MapSync, MapSyncError, zones_document
from nav_zones import NavZonesError, build_zone_gate, parse_zones
from pose_memory import SavedPose, decide_restore, parse_saved
from shared.schemas.map_hash import content_hash, grid_entry, hash_device_files, zone_entries
from tests.test_map_sync import FakeLink, NEW_GRID, NEW_PLANNING, PLANNING, RES, GRID
from tests.test_use_nav_map import FakeSystem, FreshDevice

LOBBY = "map-tower"
ORIGIN = [3.5, -7.25]
FENCE0 = {"zone_id": "z-fence-0", "kind": "geofence", "label": "2F",
          "polygon": [[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]], "stairs": None}
DESK0 = {"zone_id": "z-desk-0", "kind": "no_go", "label": "Desk",
         "polygon": [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], "stairs": None}
# On floor 1, in floor 1's frame: exactly where floor 0's desk is NOT.
HOLE1 = {"zone_id": "z-hole-1", "kind": "no_go", "label": "Atrium", "floor": 1,
         "polygon": [[5.0, 5.0], [6.0, 5.0], [6.0, 6.0], [5.0, 6.0]], "stairs": None}
PLACEMENT1 = {"dx_m": 2.0, "dy_m": -1.0, "dz_m": 3.7, "dyaw_deg": 90.0, "method": "stairwell_match",
              "status": "confirmed", "matched_floor_hashes": {}}
STAIRCASE = {"staircase_id": "s-main", "label": "Main", "lower_floor": 0, "upper_floor": 1,
             "path": [{"kind": "flight", "start_xyz": [10.2, 1.2, 0.0], "end_xyz": [12.6, 1.2, 1.8],
                       "width_m": 1.2, "steps": 11}],
             "entry_pose": {"x_m": 9.8, "y_m": 1.2, "yaw_rad": 0.0},
             "exit_pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0}, "source": "track"}


def _hash(map_id, grid, planning, zones, floor):
    """What the backend computes for floor `floor` (0.0.45: its zones only)."""
    mine = [z for z in zones if (z.get("floor") or 0) == floor]
    return content_hash(map_id, grid_entry(grid, RES, ORIGIN),
                        None if planning is None else grid_entry(planning, RES, ORIGIN), zone_entries(mine))


class Building:
    """The backend's two-floor map: floor 0 (GRID) and floor 1 (NEW_GRID),
    zones on both, floor 1 placed, one staircase."""

    def __init__(self, map_id=LOBBY, placement1=PLACEMENT1, zones=(FENCE0, DESK0, HOLE1), staircases=(STAIRCASE,),
                 floor1_hash="computed"):
        self.map_id = map_id
        self.zones = [dict(z) for z in zones]
        self.grids = {0: (GRID, PLANNING), 1: (NEW_GRID, NEW_PLANNING)}
        self.hashes = {i: _hash(map_id, g, p, self.zones, i) for i, (g, p) in self.grids.items()}
        floors = []
        for i in (0, 1):
            floors.append({"index": i, "label": f"{i + 2}F", "resolution_m": RES, "origin_xy_m": list(ORIGIN),
                           "planning": {"free_cells": 1}, "placement": placement1 if i == 1 else None,
                           "content_hash": self.hashes[i] if (i == 0 or floor1_hash == "computed")
                           else floor1_hash})
        self.site_map = {"map_id": map_id, "site_id": "site-dev", "zones": self.zones, "floors": floors,
                         "staircases": list(staircases)}
        self.paths = []

    def fetch(self, path):
        self.paths.append(path)
        base = f"/maps/{self.map_id}"
        files = {base: json.dumps(self.site_map).encode()}
        for i, (grid, planning) in self.grids.items():
            files[f"{base}/floors/{i}/grid"] = grid
            files[f"{base}/floors/{i}/planning"] = planning
        if path not in files:
            raise MapSyncError(f"could not download {path}: the cloud answered 404")
        return files[path]


def _use(root, cloud, link=None, gate=None, floors_told=None):
    told = []
    gate = gate or build_zone_gate("", "", 0.4)
    sync = MapSync(map_id="", zones_file="", nav_env_file=str(root / "nav.env"), fetch=cloud.fetch, link=link,
                   zone_gate=gate, on_hash=lambda dev, relocalise, *rest: told.append((dev, relocalise)),
                   on_switch=lambda m, z, dev, **kw: None, system=FakeSystem(), maps_root=str(root / "maps"),
                   on_floors=(lambda: floors_told.append(1)) if floors_told is not None else None)
    return sync, gate, told


@pytest.fixture(autouse=True)
def _fast_restart(monkeypatch):
    import map_sync

    monkeypatch.setattr(map_sync, "NAV_RESTART_POLL_S", 0.01)
    monkeypatch.setattr(map_sync, "NAV_RESTART_WAIT_S", 0.2)
    monkeypatch.setattr(map_sync, "NAV_RESTART_STABLE_S", 0.01)


# ---- floors.py ----------------------------------------------------------------------


def test_a_zone_without_a_floor_is_on_floor_0():
    assert zone_floor({"zone_id": "a"}) == 0 and zone_floor({"zone_id": "a", "floor": None}) == 0
    assert zone_floor({"zone_id": "a", "floor": 2}) == 2
    with pytest.raises(FloorError):
        zone_floor({"zone_id": "a", "floor": -1})


def test_a_single_floor_map_hashes_exactly_as_before(tmp_path):
    """zones.json with no `floor` anywhere: the per-floor hash of floor 0 is
    the hash every device and backend computed before 0.0.45."""
    (tmp_path / "g.pgm").write_bytes(GRID)
    (tmp_path / "p.pgm").write_bytes(PLANNING)
    for name, image in (("g.yaml", "g.pgm"), ("p.yaml", "p.pgm")):
        (tmp_path / name).write_text(f"image: {image}\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n"
                                     "negate: 0\n", encoding="utf-8")
    (tmp_path / "zones.json").write_bytes(zones_document(LOBBY, [FENCE0, DESK0]))
    args = (LOBBY, str(tmp_path / "g.yaml"), str(tmp_path / "p.yaml"), str(tmp_path / "zones.json"))
    before = content_hash(LOBBY, grid_entry(GRID, RES, ORIGIN), grid_entry(PLANNING, RES, ORIGIN),
                          zone_entries([FENCE0, DESK0]))
    assert floor_content_hash(*args, 0) == before
    assert hash_device_files(*args) == before


def test_a_floors_hash_covers_only_its_own_zones(tmp_path):
    (tmp_path / "g.pgm").write_bytes(GRID)
    (tmp_path / "g.yaml").write_text(f"image: g.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n",
                                     encoding="utf-8")
    (tmp_path / "zones.json").write_bytes(zones_document(LOBBY, [FENCE0, DESK0, HOLE1]))
    args = (LOBBY, str(tmp_path / "g.yaml"), None, str(tmp_path / "zones.json"))
    floor0 = content_hash(LOBBY, grid_entry(GRID, RES, ORIGIN), None, zone_entries([FENCE0, DESK0]))
    floor1 = content_hash(LOBBY, grid_entry(GRID, RES, ORIGIN), None, zone_entries([HOLE1]))
    assert floor_content_hash(*args, 0) == floor0
    assert floor_content_hash(*args, 1) == floor1


def test_the_hash_falls_back_to_its_own_filter_on_an_older_shared(tmp_path, monkeypatch):
    """A device whose shared/ hash_device_files takes no floor (before
    0.0.45) filters the zones itself and gets the same number."""
    import floors

    (tmp_path / "g.pgm").write_bytes(GRID)
    (tmp_path / "g.yaml").write_text(f"image: g.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n",
                                     encoding="utf-8")
    (tmp_path / "zones.json").write_bytes(zones_document(LOBBY, [FENCE0, DESK0, HOLE1]))
    args = (LOBBY, str(tmp_path / "g.yaml"), None, str(tmp_path / "zones.json"))
    newer = [floor_content_hash(*args, i) for i in (0, 1)]
    monkeypatch.setattr(floors, "_shared_takes_floor", lambda: None)
    assert [floor_content_hash(*args, i) for i in (0, 1)] == newer


def test_floor_to_floor_rotates_and_offsets():
    """Floor 1 sits at (2, -1) turned 90 deg in the building (floor 0's frame).
    The robot at (1, 0) facing +x on floor 0 is at building (1, 0); on floor
    1 that is R(-90) ((1, 0) - (2, -1)) = R(-90)(-1, 1) = (1, 1), facing -90 deg."""
    src, dst = Placement.identity(), Placement(2.0, -1.0, 90.0)
    x, y, yaw = floor_to_floor(src, dst, 1.0, 0.0, 0.0)
    assert (x, y) == pytest.approx((1.0, 1.0)) and yaw == pytest.approx(-math.pi / 2)
    # and back again
    bx, by, byaw = floor_to_floor(dst, src, x, y, yaw)
    assert (bx, by, byaw) == pytest.approx((1.0, 0.0, 0.0), abs=1e-12)


def test_floor_to_floor_between_two_placed_floors_agrees_with_shared():
    maps = pytest.importorskip("shared.schemas.maps")
    if not hasattr(maps, "floor_to_floor"):
        pytest.skip("shared/ older than 0.0.45")
    a = {"dx_m": -3.0, "dy_m": 4.5, "dz_m": 3.7, "dyaw_deg": 30.0, "method": "manual"}
    b = {"dx_m": 7.25, "dy_m": -2.0, "dz_m": 7.4, "dyaw_deg": -135.0, "method": "manual"}
    for pose in ((0.0, 0.0, 0.0), (1.5, -2.25, 2.0), (-8.0, 3.0, -3.0)):
        mine = floor_to_floor(placement_of(1, a), placement_of(2, b), *pose)
        theirs = maps.floor_to_floor(maps.FloorPlacement(**a), maps.FloorPlacement(**b), *pose)
        assert mine == pytest.approx(theirs, abs=1e-9)


def test_an_unplaced_or_unconfirmed_floor_carries_no_pose():
    assert placement_of(0, None) == Placement.identity()
    assert placement_of(1, None) is None
    assert usable_for_pose(1, None).startswith("REJECTED_FLOOR_NOT_PLACED")
    for status in ("proposed", "stale"):
        assert usable_for_pose(1, placement_of(1, dict(PLACEMENT1, status=status))).startswith(
            "REJECTED_FLOOR_NOT_PLACED")
    assert usable_for_pose(1, placement_of(1, PLACEMENT1)) is None
    assert usable_for_pose(0, placement_of(0, None)) is None


# The backend's rule for a route that climbs (shared maps.placement_problem;
# the same table is in shared's and the backend's tests).
PLACEMENT_RULE = [
    ("confirmed", "stairwell_match", True),
    ("confirmed", "manual", True),
    ("proposed", "same_source", True),        # one survey walked both floors
    ("proposed", "stairwell_match", False),
    ("proposed", "manual", False),
    ("stale", "same_source", False),
    ("stale", "stairwell_match", False),
]


@pytest.mark.parametrize("status, method, usable", PLACEMENT_RULE)
def test_a_pose_is_carried_through_a_placement_exactly_when_the_backend_lets_a_route_climb(status, method, usable):
    placement = placement_of(1, dict(PLACEMENT1, status=status, method=method))
    assert placement.method == method
    assert (usable_for_pose(1, placement) is None) is usable
    try:
        from shared.schemas.maps import placement_problem
    except ImportError:
        return
    assert (placement_problem(1, dict(PLACEMENT1, status=status, method=method)) is None) is usable


# ---- the zone gate ----------------------------------------------------------------------


def _zones_file(tmp_path, zones, staircases=None, map_id=LOBBY):
    path = tmp_path / "zones.json"
    path.write_bytes(zones_document(map_id, zones))
    if staircases is not None:
        (tmp_path / "staircases.json").write_text(json.dumps(
            {"version": 1, "map_id": map_id, "staircases": staircases}), encoding="utf-8")
    return str(path)


def test_the_gate_enforces_only_the_active_floors_zones(tmp_path):
    gate = build_zone_gate(_zones_file(tmp_path, [FENCE0, DESK0, HOLE1]), LOBBY, 0.0)
    assert gate.floor == 0
    assert gate.check(0.5, 0.5).startswith("in_no_go_zone: Desk")
    assert gate.check(5.5, 5.5) is None                        # floor 1's hole is not on floor 0
    gate.set_floor(1)
    assert gate.check(5.5, 5.5).startswith("in_no_go_zone: Atrium")
    assert gate.check(0.5, 0.5) is None                        # and floor 0's desk is not on floor 1
    assert gate.check(50.0, 50.0) is None                      # floor 1 has no geofence of its own
    # a reload (Send to robot) keeps the floor
    assert gate.reload(str(tmp_path / "zones.json"), LOBBY) is None and gate.floor == 1
    assert gate.check(5.5, 5.5).startswith("in_no_go_zone")
    assert gate.reload(str(tmp_path / "zones.json"), LOBBY, floor=0) is None and gate.floor == 0


def test_a_single_floor_file_reads_exactly_as_before(tmp_path):
    gate = build_zone_gate(_zones_file(tmp_path, [FENCE0, DESK0]), LOBBY, 0.4)
    assert gate.loaded and gate.zones == gate.all_zones
    assert gate.staircases == {} and gate.staircases_problem is None
    assert "floor" not in gate.summary


def test_stairs_zones_and_staircases_are_found_on_any_floor(tmp_path):
    stairs = {"zone_id": "z-stairs-1", "kind": "stairs", "label": "Up", "floor": 1,
              "polygon": [[10.0, 0.0], [12.0, 0.0], [12.0, 2.0], [10.0, 2.0]],
              "stairs": {"bottom_xy_m": [9.5, 1.0], "top_xy_m": [12.5, 1.0], "length_m": None,
                         "lower_floor": 1, "upper_floor": 2}}
    gate = build_zone_gate(_zones_file(tmp_path, [FENCE0, stairs], [STAIRCASE]), LOBBY, 0.4)
    assert gate.floor == 0 and gate.stairs_zone("z-stairs-1") is not None
    assert gate.staircase("s-main")["upper_floor"] == 1 and gate.staircase("nope") is None


def test_a_zone_id_on_two_floors_refuses_the_file():
    with pytest.raises(NavZonesError, match="used twice"):
        parse_zones({"version": 1, "map_id": LOBBY, "zones": [dict(DESK0), dict(DESK0, floor=1)]})


def test_a_bad_staircases_file_never_refuses_a_point(tmp_path):
    gate = build_zone_gate(_zones_file(tmp_path, [FENCE0], [{"staircase_id": "s", "lower_floor": 1,
                                                               "upper_floor": 0}]), LOBBY, 0.4)
    assert gate.loaded and gate.check(0.0, 0.0) is None
    assert gate.staircases == {} and "lower" in gate.staircases_problem


# ---- the saved pose --------------------------------------------------------------------------


def test_a_pose_saved_on_another_floor_is_never_restored():
    saved = parse_saved({"version": 1, "x": 1.0, "y": 2.0, "yaw": 0.0, "saved_at": 100.0, "map_id": LOBBY,
                         "map_hash": "a" * 64, "robot_id": "r", "floor_index": 1})
    assert saved.floor_index == 1
    kw = dict(robot_id="r", map_id=LOBBY, map_hash="a" * 64, map_problem=None, now_wall=110.0,
              max_age_s=3600.0, synced=True)
    assert "floor 1" in decide_restore(saved, floor_index=0, **kw).why
    assert decide_restore(saved, floor_index=1, **kw).pose == saved
    legacy = SavedPose(1.0, 2.0, 0.0, 100.0, LOBBY, "a" * 64, "r")    # written before floors
    assert decide_restore(legacy, floor_index=0, **kw).pose == legacy


# ---- holding every floor (Use this map) ----------------------------------------------------


async def test_use_this_map_holds_every_floor_and_the_building(tmp_path):
    FreshDevice(tmp_path)
    cloud, floors_told = Building(), []
    sync, gate, _ = _use(tmp_path, cloud, floors_told=floors_told)
    result = await sync.use_map(LOBBY, 0, cloud.hashes[0])
    assert result["floor_index"] == 0 and result["floors_held"] == [0, 1] and "floors_skipped" not in result
    d = os.path.realpath(tmp_path / "maps" / LOBBY)
    assert held_floors(d) == [0, 1]
    assert {"floor1_localisation.yaml", "floor1_planning.yaml", "building.json", "staircases.json",
            "zones.json"} <= set(os.listdir(d))
    zones = json.loads(open(os.path.join(d, "zones.json"), encoding="utf-8").read())["zones"]
    assert {z["zone_id"]: z.get("floor", 0) for z in zones} == {"z-fence-0": 0, "z-desk-0": 0, "z-hole-1": 1}
    building = read_building(d, LOBBY)
    assert building.content_hashes == {0: cloud.hashes[0], 1: cloud.hashes[1]}
    assert building.placements[0] == Placement.identity() and building.placements[1].dyaw_deg == 90.0
    # the gate enforces the chosen floor only, and knows the staircase
    assert gate.floor == 0 and gate.check(5.5, 5.5) is None and gate.staircase("s-main") is not None
    choice = nav_map_choice.read()
    device = device_map_hash(LOBBY, choice.zones_file)
    assert device.hash == cloud.hashes[0] and device.floor_index == 0
    assert device_floor_hashes(LOBBY, choice.zones_file, device) == {"0": cloud.hashes[0], "1": cloud.hashes[1]}
    assert floors_told
    try:
        from shared.schemas.map_hash import building_hash
    except ImportError:
        assert building.building_hash is None
    else:
        assert building.building_hash == building_hash(cloud.site_map)


async def test_a_floor_that_cannot_be_had_is_skipped_not_held(tmp_path):
    FreshDevice(tmp_path)
    cloud = Building(floor1_hash="ab" * 32)      # the cloud says another version than its files
    sync, _, _ = _use(tmp_path, cloud)
    result = await sync.use_map(LOBBY, 0, cloud.hashes[0])
    assert result["floors_held"] == [0] and "hash" in result["floors_skipped"]["1"]
    assert held_floors(os.path.realpath(tmp_path / "maps" / LOBBY)) == [0]


async def test_choosing_the_upper_floor_activates_it(tmp_path):
    FreshDevice(tmp_path)
    cloud = Building()
    sync, gate, _ = _use(tmp_path, cloud)
    await sync.use_map(LOBBY, 1, cloud.hashes[1])
    choice = nav_map_choice.read()
    assert choice.floor_index == 1 and choice.map_yaml.endswith("floor1_localisation.yaml")
    assert device_map_hash(LOBBY, choice.zones_file).hash == cloud.hashes[1]
    assert gate.floor == 1 and gate.check(5.5, 5.5).startswith("in_no_go_zone")


async def test_a_single_floor_map_writes_no_building_record(tmp_path):
    FreshDevice(tmp_path)
    cloud = Building(zones=(FENCE0,), staircases=())
    cloud.site_map["floors"] = cloud.site_map["floors"][:1]
    sync, _, _ = _use(tmp_path, cloud)
    result = await sync.use_map(LOBBY, 0, cloud.hashes[0])
    assert "floors_held" not in result
    d = os.path.realpath(tmp_path / "maps" / LOBBY)
    assert "building.json" not in os.listdir(d) and "staircases.json" not in os.listdir(d)


# ---- Send to robot for a floor held but not run on -------------------------------------------


async def _held_device(tmp_path):
    FreshDevice(tmp_path)
    cloud = Building()
    sync, gate, told = _use(tmp_path, cloud)
    await sync.use_map(LOBBY, 0, cloud.hashes[0])
    choice = nav_map_choice.read()
    link = FakeLink()
    floors_told = []
    sync2 = MapSync(map_id=LOBBY, zones_file=choice.zones_file, nav_env_file=str(tmp_path / "nav.env"),
                    fetch=cloud.fetch, link=link, zone_gate=gate,
                    on_hash=lambda dev, relocalise, *rest: told.append((dev, relocalise)),
                    system=FakeSystem(), maps_root=str(tmp_path / "maps"),
                    on_floors=lambda: floors_told.append(1))
    told.clear()
    return cloud, sync2, gate, told, link, floors_told, choice


async def test_a_held_floor_is_synced_without_touching_the_running_one(tmp_path):
    cloud, sync, gate, told, link, floors_told, choice = await _held_device(tmp_path)
    # floor 1's grid and its zone change in the cloud
    cloud.grids[1] = (GRID, NEW_PLANNING)
    hole = dict(HOLE1, polygon=[[7.0, 7.0], [8.0, 7.0], [8.0, 8.0], [7.0, 8.0]])
    cloud.zones = [FENCE0, DESK0, hole]
    cloud.site_map["zones"] = cloud.zones
    cloud.hashes = {i: _hash(LOBBY, g, p, cloud.zones, i) for i, (g, p) in cloud.grids.items()}
    for floor in cloud.site_map["floors"]:
        floor["content_hash"] = cloud.hashes[floor["index"]]
    result = await sync.run(cloud.hashes[1], 1)
    assert result["relocalise"] is False and set(result["changed"]) == {"localisation", "zones"}
    assert link.calls == []                         # nothing the nav stack runs was reloaded
    assert told == []                               # floor 0's own hash did not move
    assert floors_told
    d = os.path.dirname(choice.map_yaml)
    assert floor_hashes(LOBBY, d, choice.zones_file)["1"] == cloud.hashes[1]
    assert device_map_hash(LOBBY, choice.zones_file).hash == cloud.hashes[0]
    assert gate.floor == 0 and gate.check(7.5, 7.5) is None    # floor 1's zone, still not floor 0's


async def test_a_floor_not_held_is_refused(tmp_path):
    cloud, sync, *_ = await _held_device(tmp_path)
    with pytest.raises(MapSyncError, match="REJECTED_FLOOR_NOT_HELD"):
        await sync.run("cd" * 32, 3)


async def test_a_placement_change_alone_rewrites_the_building_record(tmp_path):
    cloud, sync, gate, told, link, floors_told, choice = await _held_device(tmp_path)
    cloud.site_map["floors"][1]["placement"] = dict(PLACEMENT1, dx_m=2.5)
    result = await sync.run(cloud.hashes[0], 0)
    assert result["changed"] == []
    building = read_building(os.path.dirname(choice.map_yaml), LOBBY)
    assert building.placements[1].dx_m == 2.5



async def test_a_device_with_no_choice_syncs_whatever_floor_it_names(tmp_path, monkeypatch):
    """No console choice: the env file names the maps, and a sync of floor 2
    goes to them as before floors -- never the held-floor path."""
    FreshDevice(tmp_path)
    sync, _, _ = _use(tmp_path, Building())
    sync._map_id = LOBBY
    assert sync._active_floor() is None

    async def held(*a):
        raise AssertionError("the held-floor path")

    async def prepare(map_hash, floor_index):
        raise MapSyncError(f"prepared floor {floor_index}")

    monkeypatch.setattr(sync, "_run_held_floor", held)
    monkeypatch.setattr(sync, "_prepare", prepare)
    with pytest.raises(MapSyncError, match="prepared floor 2"):
        await sync.run("ab" * 32, 2)
