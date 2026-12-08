"""NavLink's side of door prompts (0.0.43): the static route_options request,
and doorway() -- answered "clear" / "blocked" / "unknown", and "unknown"
whenever there is no usable answer. Every line written goes through the
child's own parser."""
import asyncio

from test_nav_link import make, settle
from test_nav_link_stuck import _last_sent

DOOR = [(4.6, 0.9), (5.4, 0.9), (5.4, 2.1), (4.6, 2.1)]


async def test_a_static_route_options_request():
    link, proc = await make()
    asking = asyncio.create_task(link.route_options(
        (1.0, 2.0), (5.0, 2.0), block_m=0.0, inflate_m=0.21, budget_s=1.5, static=True))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["route_options"]["static"] is True
    rid = line["route_options"]["id"]
    proc.say({"route_options_result": {"id": rid, "routes": [], "nearest": None, "back": None,
                                       "reason": "no_route", "notes": [], "ms": 1}})
    assert (await asking).reason == "no_route"


async def test_a_plain_request_carries_no_static_key():
    link, proc = await make()
    asking = asyncio.create_task(link.route_options(
        (1.0, 2.0), (5.0, 2.0), block_m=0.6, inflate_m=0.21, budget_s=1.5, timeout_s=0.05))
    await settle()
    assert "static" not in proc.sent()[-1]["route_options"]
    asking.cancel()


async def test_doorway_round_trip():
    link, proc = await make()
    for state in ("clear", "blocked", "unknown"):
        asking = asyncio.create_task(link.doorway(DOOR, (3.6, 1.5)))
        await settle()
        line, parsed = _last_sent(proc)
        assert parsed["doorway"]["polygon"] == DOOR and parsed["doorway"]["robot"] == (3.6, 1.5)
        assert parsed["doorway"]["inflate_m"] == 0.21
        proc.say({"doorway_result": {"id": line["doorway"]["id"], "state": state, "reason": None}})
        assert await asking == state


async def test_no_answer_or_a_bad_one_is_unknown():
    link, proc = await make()
    assert await link.doorway(DOOR, (3.6, 1.5), timeout_s=0.05) == "unknown"
    asking = asyncio.create_task(link.doorway(DOOR, (3.6, 1.5), timeout_s=0.05))
    await settle()
    proc.say({"doorway_result": {"id": proc.sent()[-1]["doorway"]["id"], "state": "ajar", "reason": None}})
    assert await asking == "unknown"


async def test_a_link_that_is_down_is_unknown():
    link, proc = await make()
    await link.close()
    assert await link.doorway(DOOR, (3.6, 1.5), timeout_s=0.05) == "unknown"
