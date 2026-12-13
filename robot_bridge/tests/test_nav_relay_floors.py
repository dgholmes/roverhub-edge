"""The relay child's floor selection (nav_relay_process FLOORS): the
set_floor line, the cloud localiser's status naming its floor, and SetFloor's
answer under each localiser -- without ROS."""
import json
import threading

from nav_relay_process import (
    LocaliserWatch,
    SetFloor,
    floor_select_message,
    parse_cloud_status,
    parse_command_line,
)


def _status(floor=None, state="localised"):
    obj = {"localiser": "cloud", "state": state, "reason": None, "fit": 0.8, "dynamic_share": 0.0,
           "matched": 100, "pose": {"x": 1.0, "y": 2.0, "yaw": 0.0}, "t": 5.0, "locate": None}
    if floor is not None:
        obj["floor"] = floor
    return parse_cloud_status(json.dumps(obj))


def test_the_set_floor_line():
    got = parse_command_line(json.dumps({"set_floor": {"id": 4, "floor": 1, "map_id": "m", "wait_s": 3.0}}))
    assert got == {"set_floor": {"id": 4, "floor": 1, "map_id": "m", "wait_s": 3.0}}
    for bad in ({"id": 4, "floor": -1, "map_id": "m"}, {"id": 4, "floor": 1}, {"floor": 1, "map_id": "m"},
                {"id": 4, "floor": 1, "map_id": "m", "wait_s": 60}):
        assert isinstance(parse_command_line(json.dumps({"set_floor": bad})), str)
    assert json.loads(floor_select_message("m", 2)) == {"map_id": "m", "floor": 2}


def test_a_status_names_its_floor_only_when_it_has_one():
    assert "floor" not in _status()            # a localiser older than floors
    assert _status(floor=1)["floor"] == 1


def _rig(cloud):
    watch, lines, sent = LocaliserWatch(), [], []
    if cloud:
        watch.add_status(_status(floor=0), 0.0)
    return watch, SetFloor(watch, lambda map_id, floor: sent.append((map_id, floor)), lines.append), lines, sent


def test_under_amcl_the_selection_is_sent_and_answered_at_once():
    watch, set_floor, lines, sent = _rig(cloud=False)
    set_floor.run({"id": 1, "floor": 2, "map_id": "m", "wait_s": 1.0})
    assert sent == [("m", 2)]
    assert lines == [{"set_floor_result": {"id": 1, "floor": 2, "ok": True, "reason": None}}]


def test_under_the_cloud_localiser_it_waits_for_the_new_floor():
    watch, set_floor, lines, sent = _rig(cloud=True)
    timer = threading.Timer(0.05, lambda: watch.add_status(_status(floor=1), 1.0))
    timer.start()
    set_floor.run({"id": 2, "floor": 1, "map_id": "m", "wait_s": 2.0})
    timer.join()
    assert lines[-1]["set_floor_result"]["ok"] is True


def test_a_localiser_that_never_names_the_floor_is_not_ok():
    watch, set_floor, lines, sent = _rig(cloud=True)
    watch.add_status(_status(), 1.0)          # older than floors
    set_floor.run({"id": 3, "floor": 1, "map_id": "m", "wait_s": 0.1})
    result = lines[-1]["set_floor_result"]
    assert result["ok"] is False and "floor 1" in result["reason"]
