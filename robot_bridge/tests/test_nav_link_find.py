"""NavLink's side of the 3-D finder: find() writes a line the child parses,
returns the child's find_result, keeps a "placed" one as a good verdict, and
tracks the child's `finder` lines. Verdicts now say which kind they were."""
import asyncio

from test_nav_link import make, settle
from test_nav_link_stuck import _last_sent


def _result(rid, outcome="placed", reason=None, **extra):
    body = {"id": rid, "outcome": outcome, "reason": reason, "searched": "near+whole_map",
            "x": 4.0, "y": 5.0, "yaw": 1.0, "fit": 0.7, "rival_ratio": 0.4, "seconds": 2.0,
            "whole_map": "agrees", "settled": True}
    body.update(extra)
    return {"find_result": body}


async def test_find_round_trip_and_a_placed_answer_is_a_good_verdict():
    link, proc = await make()
    asking = asyncio.create_task(link.find((1.0, 2.0, 0.5), whole_map=True, wait_s=5.0))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["find"]["hint"] == {"x": 1.0, "y": 2.0, "yaw": 0.5}
    assert parsed["find"]["whole_map"] is True and parsed["find"]["wait_s"] == 5.0
    proc.say(_result(line["find"]["id"]))
    got = await asking
    assert got.placed and got.pose == (4.0, 5.0, 1.0) and got.whole_map == "agrees"
    assert link.last_localisation.good and link.last_localisation.source == "find"


async def test_a_refusal_is_returned_and_says_nothing_about_localisation():
    link, proc = await make()
    asking = asyncio.create_task(link.find(None, wait_s=5.0))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["find"]["hint"] is None
    proc.say(_result(line["find"]["id"], "refused", "ambiguous"))
    got = await asking
    assert got.outcome == "refused" and got.reason == "ambiguous" and not got.placed
    assert link.last_localisation is None


async def test_a_malformed_answer_is_skipped_and_times_out_as_none():
    link, proc = await make()
    asking = asyncio.create_task(link.find(None, wait_s=0.01))
    await settle()
    line, _ = _last_sent(proc)
    proc.say(_result(line["find"]["id"], "placed", "ambiguous"))   # placed has no reason
    link_wait = asyncio.wait_for(asking, 5)
    assert await link_wait is None


async def test_finder_lines_set_availability():
    link, proc = await make()
    assert link.finder_available is None
    proc.say({"finder": {"available": True}})
    await settle()
    assert link.finder_available is True
    proc.say({"finder": {"available": False}})
    await settle()
    assert link.finder_available is False


async def test_after_a_floor_swap_every_find_searches_the_active_floor():
    """Multi-floor (0.0.45): Set position's check and the auto-find name no
    floor; after SET_FLOOR they must search the new floor's cloud, not the one
    the stack started on. Before any swap nothing names a floor, as before."""
    link, proc = await make()
    asking = asyncio.create_task(link.find((1.0, 2.0, 0.5), wait_s=5.0))
    await settle()
    line, parsed = _last_sent(proc)
    assert "floor" not in parsed["find"] and "floor" not in line["find"]
    proc.say(_result(line["find"]["id"]))
    await asking
    link.active_floor = 2
    asking = asyncio.create_task(link.find((1.0, 2.0, 0.5), wait_s=5.0))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["find"]["floor"] == 2
    proc.say(_result(line["find"]["id"], floor=2))
    await asking
