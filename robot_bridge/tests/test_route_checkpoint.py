"""route_checkpoint: the route cursor rule (plan §1.4) as pure functions."""
from pydantic import TypeAdapter

from route_checkpoint import action_seconds, checkpoint_for, group_head, is_route
from shared.schemas.missions import ProgramStep

MAP = "map-1"
STEPS = TypeAdapter(list[ProgramStep])


def leg(wp, x, y, yaw=None, path=None, floor="0"):
    return {"kind": "navigate", "blockId": f"wp:{wp}:go", "label": f"Waypoint {wp}", "waypointId": wp,
            "goal": {"x_m": x, "y_m": y, "yaw_rad": yaw, "map_id": MAP, "floor_id": floor, "path": path}}


def gait(wp, state="flying_trot"):
    return {"kind": "command", "blockId": f"wp:{wp}:gait", "label": f"Waypoint {wp}", "type": "SET_STATE",
            "params": {"state": state}}


def photo(wp, k=0):
    return {"kind": "command", "blockId": f"wp:{wp}:a{k}", "label": "Photo", "type": "SNAPSHOT",
            "params": {"camera": "front"}}


def held(wp, k=0, seconds=10.0):
    return [{"kind": "command", "blockId": f"wp:{wp}:a{k}", "label": "Wave", "type": "SET_STATE",
             "params": {"state": "wave"}},
            {"kind": "wait", "blockId": f"wp:{wp}:a{k}:hold", "label": "Wave", "seconds": seconds},
            {"kind": "command", "blockId": f"wp:{wp}:a{k}:stop", "label": "Wave", "type": "SET_STATE",
             "params": {"state": "wave"}}]


ROUTE = STEPS.validate_python([
    leg("1", 1.0, 0.0, yaw=0.5), photo("1"),
    gait("2"), leg("2", 3.0, 0.0),
    leg("3", 3.0, 2.0, path=[(3.0, 0.0), (3.0, 2.0)]), *held("3", 0, 12.0),
    leg("4", 0.0, 2.0, floor="1"),
])


def cp(block, reason="step"):
    return checkpoint_for(ROUTE, block, seq=7, at="t", part=1, reason=reason, battery_pct=40.0)


def test_route_cursor_rewinds_to_gait_step():
    assert group_head(ROUTE, "wp:2:go") == "wp:2:gait"
    c = cp("wp:2:go")
    assert c.block_id == "wp:2:gait" and c.cursor.frames[0].block_id == "wp:2:gait"
    assert c.waypoint_id == "2" and c.label == "Waypoint 2"


def test_held_action_rewinds_to_action_head():
    for part in ("wp:3:a0:hold", "wp:3:a0:stop"):
        c = cp(part)
        assert c.block_id == "wp:3:a0" and c.waypoint_id == "3"


def test_leg_with_drawn_path_checkpoints_start_waypoint_pose():
    c = cp("wp:3:go")
    assert (c.pose.x_m, c.pose.y_m, c.pose.map_id) == (3.0, 0.0, MAP)   # waypoint 2, the leg's start
    gaited = cp("wp:2:gait")
    assert (gaited.pose.x_m, gaited.pose.y_m, gaited.pose.yaw_rad) == (1.0, 0.0, 0.5)


def test_plain_leg_checkpoint_has_no_pose():
    assert cp("wp:4:go").pose is None
    # The first leg never has one.
    assert cp("wp:1:go").pose is None


def test_action_checkpoint_has_waypoint_pose():
    c = cp("wp:1:a0")
    assert (c.pose.x_m, c.pose.y_m, c.pose.yaw_rad, c.pose.floor_index) == (1.0, 0.0, 0.5, 0)
    assert c.label == "Waypoint 1"


def test_floor_index_comes_from_the_goal():
    c = cp("wp:4:go", reason="battery")
    assert c.reason == "battery" and c.placeable and c.battery_pct == 40.0
    route = STEPS.validate_python([leg("a", 0, 0, floor="1"), photo("a")])
    assert checkpoint_for(route, "wp:a:a0", seq=0, at="t", part=1, reason="step").pose.floor_index == 1


def test_an_unknown_block_has_no_checkpoint():
    assert cp("nope") is None


def test_action_seconds_counts_waits_and_twenty_seconds_a_command():
    assert action_seconds(ROUTE, 0) == 20.0           # a photo
    assert action_seconds(ROUTE, 4) == 20.0 + 12.0 + 20.0
    assert action_seconds(ROUTE, 8) == 0.0
    assert action_seconds(ROUTE, 3) == 0.0


def test_is_route():
    assert is_route(ROUTE)
    assert not is_route(STEPS.validate_python([photo("1")]))
    nested = STEPS.validate_python([{"kind": "repeat", "blockId": "r", "label": "r", "times": 2, "body": []},
                                    leg("1", 0, 0)])
    assert not is_route(nested)
