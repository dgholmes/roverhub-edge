"""NavLink's side of a stuck walk: route options, walking a chosen route,
clearing the costmaps, and the planned path it keeps for the detector. Every
line written goes through the child's own parser, as in test_nav_link."""
import asyncio

import pytest

from nav_link import NavLinkError
from nav_relay_process import parse_command_line
from test_nav_link import Clock, make, settle


def _last_sent(proc):
    line = proc.sent()[-1]
    import json
    parsed = parse_command_line(json.dumps(line))
    assert not isinstance(parsed, str), parsed
    return line, parsed


async def test_send_route_is_a_numbered_goal_the_child_parses():
    link, proc = await make()
    first = await link.send_goal(1.0, 2.0, None)
    seq = await link.send_route([(0.0, 0.0), (1.0, 0.5)], 0.25)
    assert seq == first + 1 == link.goal_seq
    line, parsed = _last_sent(proc)
    assert parsed == {"follow": {"id": seq, "points": [(0.0, 0.0), (1.0, 0.5)], "yaw": 0.25}}


async def test_a_new_goal_forgets_the_last_planned_path():
    clock = Clock(5.0)
    link, proc = await make(clock=clock)
    seq = await link.send_goal(1.0, 2.0, None)
    proc.say({"nav_path": {"goal": seq, "t": 100.0, "points": [[0, 0], [1, 1]], "length_m": 1.4, "failed": False}})
    await settle()
    assert link.last_nav_path.length_m == 1.4 and link.last_nav_path_at == 5.0
    proc.say({"nav_path": {"goal": seq - 1, "t": 100.0, "points": [], "length_m": None, "failed": True}})
    await settle()
    assert link.last_nav_path.length_m == 1.4  # an older goal's line is not kept
    await link.send_route([(0.0, 0.0), (1.0, 0.0)], None)
    assert link.last_nav_path is None and link.last_nav_path_at is None


async def test_route_options_round_trip():
    link, proc = await make()
    asking = asyncio.create_task(link.route_options(
        (1.0, 2.0), (5.0, 2.0), start=None, stuck_at=(2.0, 2.0), block_m=0.6, inflate_m=0.21, budget_s=1.5))
    await settle()
    line, parsed = _last_sent(proc)
    rid = line["route_options"]["id"]
    assert parsed["route_options"]["robot"] == (1.0, 2.0) and parsed["route_options"]["start"] is None
    option = {"id": "A", "points": [[1, 2], [3, 4], [5, 2]], "length_m": 5.7, "end": [5, 2]}
    proc.say({"route_options_result": {"id": rid, "routes": [option], "nearest": None,
                                       "back": {"id": "back", "points": [[1, 2], [0, 0]], "length_m": 2.2,
                                                "end": [0, 0]},
                                       "reason": None, "notes": ["B: no second way"], "ms": 42}})
    answer = await asking
    assert [r.option_id for r in answer.routes] == ["A"]
    assert answer.routes[0].points == ((1.0, 2.0), (3.0, 4.0), (5.0, 2.0))
    assert answer.back.end == (0.0, 0.0) and answer.nearest is None
    assert answer.notes == ("B: no second way",) and answer.ms == 42


@pytest.mark.parametrize("bad", [
    {"routes": [{"id": "A", "points": [[1, 2]], "length_m": 1, "end": [1, 2]}]},          # one point
    {"routes": [{"id": "", "points": [[1, 2], [2, 2]], "length_m": 1, "end": [2, 2]}]},    # no id
    {"routes": [{"id": "A", "points": [[1, 2], [2, 2]], "length_m": -1, "end": [2, 2]}]},  # negative
    {"routes": [], "nearest": "here"},
    {"routes": "none"},
])
async def test_a_malformed_answer_is_never_offered(bad):
    link, proc = await make()
    link._result_timeout_s = 0.05
    asking = asyncio.create_task(link.route_options(
        (1.0, 2.0), (5.0, 2.0), block_m=0.6, inflate_m=0.21, budget_s=1.5, timeout_s=0.05))
    await settle()
    rid = proc.sent()[-1]["route_options"]["id"]
    proc.say({"route_options_result": {"id": rid, "nearest": None, "back": None, "reason": None,
                                       "notes": [], "ms": 1, **bad}})
    with pytest.raises(NavLinkError):
        await asking


async def test_clear_costmaps():
    link, proc = await make()
    clearing = asyncio.create_task(link.clear_costmaps())
    await settle()
    line, parsed = _last_sent(proc)
    proc.say({"clear_costmaps_result": {"id": line["clear_costmaps"]["id"], "ok": True, "reason": None}})
    assert await clearing is None

    clearing = asyncio.create_task(link.clear_costmaps())
    await settle()
    rid = proc.sent()[-1]["clear_costmaps"]["id"]
    proc.say({"clear_costmaps_result": {"id": rid, "ok": False, "reason": "local: not available"}})
    assert await clearing == "local: not available"


async def test_clear_costmaps_unanswered_says_so():
    link, proc = await make()
    assert "no clear_costmaps answer" in await link.clear_costmaps(timeout_s=0.05)


async def test_stairs_obstacles():
    link, proc = await make()
    switching = asyncio.create_task(link.stairs_obstacles(False))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed == {"stairs_obstacles": {"id": line["stairs_obstacles"]["id"], "on": False}}
    proc.say({"stairs_obstacles_result": {"id": line["stairs_obstacles"]["id"], "on": False, "ok": True,
                                          "reason": None, "absent": []}})
    assert await switching is None
    switching = asyncio.create_task(link.stairs_obstacles(True))
    await settle()
    rid = proc.sent()[-1]["stairs_obstacles"]["id"]
    proc.say({"stairs_obstacles_result": {"id": rid, "on": True, "ok": False, "reason": "local: refused",
                                          "absent": []}})
    assert await switching == "local: refused"
    assert "no stairs_obstacles answer" in await link.stairs_obstacles(True, timeout_s=0.05)
