"""PLAN LENGTH (battery return, 0.0.46): the relay child's plan_length line --
parsed, answered by the grid when the planner cannot -- and NavLink's side of
it. Every line the link writes goes through the child's own parser."""
import asyncio
import json
import pathlib

import numpy as np

import nav_relay_process as relay
from nav_relay_process import parse_command_line, path_length_m, plan_length_grid_job
from route_options import PlanGrid
from test_nav_link import make, settle
from test_nav_link_stuck import _last_sent

RES = 0.05
SOURCE = pathlib.Path(relay.__file__).read_text(encoding="utf-8")


def _room(wall=False):
    """A 10 x 6 m room walled round; `wall` closes x = 5 from side to side."""
    w, h = int(10 / RES), int(6 / RES)
    cells = np.zeros((h, w), dtype=np.int16)
    cells[0, :] = cells[-1, :] = 100
    cells[:, 0] = cells[:, -1] = 100
    if wall:
        cells[:, int(5 / RES) - 2:int(5 / RES) + 2] = 100
    return PlanGrid.from_occupancy(cells.ravel().tolist(), w, h, RES, (0.0, 0.0))


def test_a_plan_length_line_parses():
    assert parse_command_line(json.dumps({"plan_length": {"id": 3, "goal": [1, 2], "start": None}})) == {
        "plan_length": {"id": 3, "goal": (1.0, 2.0), "start": None}}
    assert parse_command_line(json.dumps({"plan_length": {"id": 3, "goal": [1, 2], "start": [0, 0.5]}})) == {
        "plan_length": {"id": 3, "goal": (1.0, 2.0), "start": (0.0, 0.5)}}


def test_a_bad_plan_length_line_is_refused():
    for body in ({"goal": [1, 2]}, {"id": 1}, {"id": 1, "goal": [1]}, {"id": 1, "goal": [1, 2], "start": "x"}):
        assert isinstance(parse_command_line(json.dumps({"plan_length": body})), str)


def test_the_grid_measures_a_straight_corridor_within_a_cell_or_two():
    line = plan_length_grid_job({"id": 1, "goal": (8.0, 3.0), "start": (1.0, 3.0)}, _room(), None)
    body = line["plan_length_result"]
    assert body["source"] == "grid" and body["reason"] is None
    assert abs(body["length_m"] - 7.0) < 0.2


def test_the_grid_starts_from_the_robot_without_a_start():
    body = plan_length_grid_job({"id": 1, "goal": (8.0, 3.0), "start": None}, _room(), (2.0, 3.0))[
        "plan_length_result"]
    assert abs(body["length_m"] - 6.0) < 0.2


def test_no_way_through_is_no_route():
    body = plan_length_grid_job({"id": 2, "goal": (8.0, 3.0), "start": (1.0, 3.0)}, _room(wall=True), None)[
        "plan_length_result"]
    assert (body["length_m"], body["source"], body["reason"]) == (None, None, "no_route")


def test_no_grid_or_no_pose_is_not_known_rather_than_no_route():
    assert plan_length_grid_job({"id": 1, "goal": (8.0, 3.0), "start": (1.0, 3.0)}, None, None)[
        "plan_length_result"]["reason"] == "no_map"
    assert plan_length_grid_job({"id": 1, "goal": (8.0, 3.0), "start": None}, _room(), None)[
        "plan_length_result"]["reason"] == "no_pose"


def test_path_length():
    assert path_length_m([(0, 0), (3, 4), (3, 6)]) == 7.0
    assert path_length_m([(1, 1)]) == 0.0
    assert path_length_m(None) is None


def test_the_planner_is_never_asked_while_a_walk_goal_is_active():
    """planner_server takes one goal at a time: asking mid-walk would preempt
    the navigator's own replanning."""
    body = SOURCE[SOURCE.index("def planner_length"):SOURCE.index("def run_plan_length")]
    assert "if tracker.active() is not None:" in body
    assert body.index("tracker.active()") < body.index("send_goal_async")


async def test_link_round_trip():
    link, proc = await make()
    asking = asyncio.create_task(link.plan_length((5.0, 2.0), start=(1.0, 2.0)))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["plan_length"]["goal"] == (5.0, 2.0) and parsed["plan_length"]["start"] == (1.0, 2.0)
    proc.say({"plan_length_result": {"id": line["plan_length"]["id"], "length_m": 4.2, "source": "planner",
                                     "reason": None}})
    answer = await asking
    assert (answer.length_m, answer.source, answer.unreachable) == (4.2, "planner", False)


async def test_link_no_route_is_unreachable():
    link, proc = await make()
    asking = asyncio.create_task(link.plan_length((5.0, 2.0)))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["plan_length"]["start"] is None
    proc.say({"plan_length_result": {"id": line["plan_length"]["id"], "length_m": None, "source": None,
                                     "reason": "no_route"}})
    assert (await asking).unreachable


async def test_link_no_answer_raises():
    from nav_link import NavLinkError
    link, proc = await make()
    try:
        await link.plan_length((5.0, 2.0), timeout_s=0.05)
    except NavLinkError:
        return
    raise AssertionError("no answer must raise")
