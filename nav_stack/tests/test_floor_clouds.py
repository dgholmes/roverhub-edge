"""Multi-floor maps on the 3-D side (0.0.45): which cloud is which floor's
(floor_clouds.py), the finder's floor in its request and answer and its one-
map-at-a-time holder (cloud_finder_node.FloorMaps), the cloud localiser's
floor selection and a swapped core holding its start-up search. No ROS."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nav_stack import cloud_finder_node as cf  # noqa: E402
from nav_stack import cloud_localiser_node as cn  # noqa: E402
from nav_stack import floor_clouds as fc  # noqa: E402


def _cloud(d, floor, map_id="m-tower", recorded=True, planning=True):
    pcd = d / f"floor{floor}_localisation_cloud.pcd"
    pcd.write_bytes(b"pcd")
    if recorded:
        (d / f"floor{floor}_localisation_cloud.json").write_text(
            json.dumps({"map_id": map_id, "floor_index": floor}), encoding="utf-8")
    if planning:
        (d / f"floor{floor}_planning.yaml").write_text("image: x.pgm\n", encoding="utf-8")
    return str(pcd)


def test_a_floor_cloud_counts_only_when_its_record_says_so(tmp_path):
    _cloud(tmp_path, 0)
    _cloud(tmp_path, 1, planning=False)
    _cloud(tmp_path, 2, recorded=False)
    _cloud(tmp_path, 3, map_id="another")
    found = fc.floor_clouds(str(tmp_path), "m-tower")
    assert sorted(found) == [0, 1]
    assert found[0].planning_yaml.endswith("floor0_planning.yaml") and found[1].planning_yaml is None
    assert fc.floor_cloud(str(tmp_path), "m-tower", 2) is None
    assert fc.floor_cloud("", "m-tower", 0) is None and fc.floor_clouds("", "m-tower") == {}


def test_a_floor_selection_names_its_map():
    assert fc.parse_floor_select(json.dumps({"map_id": "m", "floor": 2}), "m") == 2
    assert isinstance(fc.parse_floor_select(json.dumps({"map_id": "x", "floor": 2}), "m"), str)
    assert isinstance(fc.parse_floor_select(json.dumps({"map_id": "m", "floor": -1}), "m"), str)
    assert isinstance(fc.parse_floor_select("{", "m"), str)


def test_the_finder_request_and_answer_carry_the_floor_only_when_asked():
    req = cf.parse_request(json.dumps({"token": "a", "hint": None, "floor": 1}))
    assert req["floor"] == 1
    assert "floor" not in cf.parse_request(json.dumps({"token": "a", "hint": None}))
    assert isinstance(cf.parse_request(json.dumps({"token": "a", "floor": "1"})), str)
    answer = cf.refusal("no_map")
    assert cf.result_message("t", answer, 1)["floor"] == 1
    assert "floor" not in cf.result_message("t", answer)


def test_the_finder_holds_one_floors_map_at_a_time():
    loads = []
    holders = {i: cf.MapHolder(lambda i=i: loads.append(i) or f"map{i}") for i in (0, 1)}
    maps = cf.FloorMaps(holders, start=0)
    assert maps.floors == [0, 1]
    assert maps.get(None) == "map0" and holders[0].held
    assert maps.get(1) == "map1" and holders[1].held and not holders[0].held
    assert maps.get(1) == "map1" and loads == [0, 1]           # kept while it is the one used
    try:
        maps.get(5)
    except LookupError as error:
        assert "floor 5" in str(error)
    else:
        raise AssertionError("a floor with no cloud must be refused")


def test_a_swapped_core_waits_for_the_new_floors_pose():
    now = [100.0]
    fresh = cn.LocaliserCore(cmap=object(), clock=lambda: now[0])
    held = cn.LocaliserCore(cmap=object(), clock=lambda: now[0], startup_hold_s=cn.SWAP_STARTUP_HOLD_S)
    assert fresh._next_startup == 0.0                           # a start-up searches at once, as before
    assert held._next_startup == 100.0 + cn.SWAP_STARTUP_HOLD_S
    # its locates go on counting from the old core's: the bridge waits for a newer seq
    assert cn.LocaliserCore(cmap=object(), seq=7)._seq == 7 and fresh._seq == 0


# --- stairwell columns and carried height (2026-12-12) --------------------------------

def _building(d, map_id="m-tower", dz=4.0, upper_status="confirmed", method="match", floor_z=True):
    for floor in (0, 1):
        _cloud(d, floor, map_id=map_id)
        (d / f"floor{floor}_localisation_cloud.json").write_text(
            json.dumps({"map_id": map_id, "floor_index": floor, **({"floor_z_m": 0.0} if floor_z else {})}),
            encoding="utf-8")
    (d / "building.json").write_text(json.dumps({"map_id": map_id, "floors": [
        {"index": 0, "placement": None},
        {"index": 1, "placement": {"dx_m": 0.0, "dy_m": 0.0, "dz_m": dz, "dyaw_deg": 0.0,
                                   "status": upper_status, "method": method}}]}), encoding="utf-8")
    (d / "staircases.json").write_text(json.dumps({"map_id": map_id, "staircases": [
        {"staircase_id": "s", "lower_floor": 0, "upper_floor": 1, "path": [
            {"start_xyz": [0.0, 0.0, 0.0], "end_xyz": [3.0, 0.0, 2.0]},
            {"start_xyz": [3.0, 0.0, 2.0], "end_xyz": [3.0, 2.0, 4.0]}]}]}), encoding="utf-8")


def _clouds():
    import numpy as np
    # Each floor: a point in the stairwell at two heights, and one far away.
    pts = np.array([[1.0, 1.0, 1.0], [1.0, 1.0, 3.9], [1.0, 1.0, -0.2], [20.0, 20.0, 1.0], [20.0, 20.0, -2.0]])
    return lambda pcd: pts.copy()


def test_a_floor_borrows_its_neighbour_only_inside_the_stairwell_and_outside_its_own_band(tmp_path):
    _building(tmp_path)
    pts, cols, key = fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds())
    # 3F's points moved up 4 m: z 5.0 and 7.9 are above 2F's band; 3.8 is in it,
    # and the far points are outside the stairwell's box.
    assert sorted(pts[:, 2].round(2).tolist()) == [5.0, 7.9]
    assert cols.shape == (1, 6)
    x0, y0, x1, y1, z0, z1 = cols[0]
    assert (x0, y0, x1, y1) == (-1.5, -1.5, 4.5, 3.5) and (z0, z1) == (-0.3, 8.0)
    below, _, _ = fc.stairwell_extension(str(tmp_path), "m-tower", 1, _clouds())
    # 2F's points moved down 4 m: -3.0 and -4.2 are below 3F's band; -0.1 is in it.
    assert sorted(below[:, 2].round(2).tolist()) == [-4.2, -3.0]
    assert tuple(fc.stairwell_extension(str(tmp_path), "m-tower", 1, _clouds())[1][0][4:]) == (-4.3, 4.0)
    assert key != fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds(), margin_m=1.0)[2]


def test_no_column_without_a_placed_neighbour_or_a_staircase(tmp_path):
    _building(tmp_path, upper_status="stale")
    why = []
    assert fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds(), why=why) is None
    assert why == ["s: floor 1 is not placed"]
    # floors.placement_problem's rule: a proposed match is not placed; same_source is.
    _building(tmp_path, upper_status="proposed")
    assert fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds()) is None
    _building(tmp_path, upper_status="proposed", method="same_source")
    assert fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds()) is not None
    _building(tmp_path, floor_z=False)
    why = []
    assert fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds(), why=why) is None
    assert why == ["s: no floor_z_m in a cloud's record"]
    _building(tmp_path)
    assert fc.stairwell_extension(str(tmp_path), "another", 0, _clouds()) is None
    (tmp_path / "staircases.json").unlink()
    assert fc.stairwell_extension(str(tmp_path), "m-tower", 0, _clouds()) is None


def test_a_height_carries_across_the_placements(tmp_path):
    _building(tmp_path, dz=4.0)
    assert fc.carry_height(str(tmp_path), "m-tower", 1, 0, 0.5) == 4.5
    assert fc.carry_height(str(tmp_path), "m-tower", 0, 1, 4.5) == 0.5
    assert fc.carry_height(str(tmp_path), "m-tower", None, 0, 0.5) is None
    assert fc.carry_height(str(tmp_path), "m-tower", 1, 0, None) is None
    assert fc.carry_height(str(tmp_path), "m-tower", 2, 0, 0.5) is None
