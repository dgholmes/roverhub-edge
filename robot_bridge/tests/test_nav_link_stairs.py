"""NavLink's side of STAIRS DETECTION (2026-12-12): detect_stairs() writes a
line the child's own parser accepts, returns the child's detection dict, and
returns None -- never raises -- for nothing seen, a bad request, a malformed
answer, no answer in time, or a link that is down."""
import asyncio

import nav_link
from test_nav_link import make, settle
from test_nav_link_stuck import _last_sent

PRIOR = {"edge_mid_map": [-3.76, -4.42], "heading_map_rad": 1.687, "riser_m": 0.155, "width_m": 1.253,
         "steps": 13}
DETECTION = {"confirmed": True, "direction": "up", "edge_mid_map": [-3.74, -4.40], "heading_map_rad": 1.69,
             "width_m": 1.1, "riser_m": 0.156, "tread_m": 0.29, "steps_seen": 5, "confidence": 0.8,
             "source": "lidar", "prior_offset": {"along_m": 0.02, "lateral_m": -0.01, "heading_deg": 0.2,
                                                  "agrees": True, "reason": None}, "age_s": 0.3}


def _answer(rid, detection=DETECTION, reason=None, frames=3):
    return {"detect_stairs_result": {"id": rid, "detection": detection, "reason": reason, "frames": frames,
                                     "ms": 120.0}}


async def test_round_trip():
    link, proc = await make()
    asking = asyncio.create_task(link.detect_stairs(prior=PRIOR, floor_z_m=1.97, direction="up", timeout_s=4.0))
    await settle()
    line, parsed = _last_sent(proc)
    sent = parsed["detect_stairs"]
    assert sent["direction"] == "up" and sent["timeout_s"] == 4.0 and sent["floor_z_m"] == 1.97
    assert sent["prior"]["edge_mid_map"] == (-3.76, -4.42) and sent["prior"]["steps"] == 13
    proc.say(_answer(line["detect_stairs"]["id"]))
    assert await asking == {**DETECTION, "camera": None}   # an answer without "camera" (a lidar-only child)


async def test_a_robot_camera_detection_says_which_camera():
    """2026-12-13: the depth camera standing in for the lidar names itself."""
    link, proc = await make()
    det = {**DETECTION, "source": "depth", "camera": "front", "confidence": 0.6}
    asking = asyncio.create_task(link.detect_stairs(prior=PRIOR, floor_z_m=None, direction="up", timeout_s=4.0))
    await settle()
    proc.say(_answer(proc.sent()[-1]["detect_stairs"]["id"], detection=det))
    assert await asking == det


async def test_no_prior_and_a_null_answer_is_none():
    link, proc = await make()
    asking = asyncio.create_task(link.detect_stairs(prior=None, floor_z_m=None, direction="down", timeout_s=2.0))
    await settle()
    line, parsed = _last_sent(proc)
    assert parsed["detect_stairs"]["prior"] is None and parsed["detect_stairs"]["floor_z_m"] is None
    proc.say(_answer(line["detect_stairs"]["id"], detection=None, reason="not_seen", frames=4))
    assert await asking is None


async def test_a_malformed_answer_is_none():
    link, proc = await make()
    for bad in ({**DETECTION, "source": "sonar"}, {**DETECTION, "riser_m": None}, {**DETECTION, "camera": "left"},
                {**DETECTION, "prior_offset": {"along_m": 0.0}}, [1, 2]):
        asking = asyncio.create_task(link.detect_stairs(prior=None, floor_z_m=None, direction="up",
                                                        timeout_s=2.0))
        await settle()
        proc.say(_answer(proc.sent()[-1]["detect_stairs"]["id"], detection=bad))
        assert await asking is None


async def test_a_bad_request_is_none_and_never_sent():
    link, proc = await make()
    before = len(proc.sent())
    assert await link.detect_stairs(prior=None, floor_z_m=None, direction="sideways", timeout_s=2.0) is None
    assert await link.detect_stairs(prior={"edge_mid_map": [1.0]}, floor_z_m=None, direction="up",
                                    timeout_s=2.0) is None
    assert await link.detect_stairs(prior=None, floor_z_m=None, direction="up", timeout_s=0.0) is None
    assert len(proc.sent()) == before


async def test_a_long_timeout_is_capped_at_the_child_s_limit():
    link, proc = await make()
    asking = asyncio.create_task(link.detect_stairs(prior=None, floor_z_m=None, direction="up", timeout_s=90.0))
    await settle()
    assert _last_sent(proc)[1]["detect_stairs"]["timeout_s"] == nav_link.STAIR_DETECT_MAX_TIMEOUT_S
    asking.cancel()


async def test_no_answer_in_time_is_none(monkeypatch):
    monkeypatch.setattr(nav_link, "DETECT_STAIRS_MARGIN_S", 0.0)
    link, proc = await make()
    assert await link.detect_stairs(prior=None, floor_z_m=None, direction="up", timeout_s=0.05) is None


async def test_a_link_that_is_down_is_none():
    link, proc = await make()
    await link.close()
    assert await link.detect_stairs(prior=PRIOR, floor_z_m=0.0, direction="up", timeout_s=0.05) is None
