"""A leg arrives inside its own tolerance even when Nav2 never calls it
reached (2026-12-07; mission_executor.ARRIVAL_SETTLE_S).

Pictlab route 6, waypoint 2: the robot stood 0.42-0.46 m from it -- inside the
leg's 0.5 m -- for 84 s and 55 s, because Nav2's goal checker wants 0.25 m,
and the run blocked. End to end on the same fakes as test_route_missions."""
import asyncio
import logging

import pytest

import mission_executor
from mission_executor import ARRIVAL_STALL_REASONS
from test_route_missions import POINTS, Nav2, nav_step, route_bridge

SETTLE_S = 0.05


async def _bridge(make_config):
    b = await route_bridge(make_config)
    b.host._arrival_settle_s = SETTLE_S
    return b


def _stand_short(b, waypoint="wp-1", short=0.4):
    x, y = POINTS[waypoint]
    b.rig.position.x_m, b.rig.position.y_m = x - short, y


async def test_a_leg_standing_inside_its_tolerance_arrives(make_config, caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.mission_executor")
    b = await _bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start([nav_step("wp-1")])
        await b.until(lambda: nav2.held is not None)
        _stand_short(b)
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("completed", None)
    assert ("arrived", "wp-1") in b.kinds()
    assert len(b.rig.goals()) == 1                          # no retry
    assert b.rig.nav.status.reason == "within_tolerance"   # the goal was cut
    assert any("inside its 0.50 m tolerance" in m for m in caplog.messages)


async def test_still_closing_in_is_not_settled(make_config):
    b = await _bridge(make_config)
    b.host._arrival_settle_s = 0.3
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start([nav_step("wp-1")])
        await b.until(lambda: nav2.held is not None)
        for short in (0.45, 0.35, 0.25, 0.15):              # 0.1 m closer each poll or so
            _stand_short(b, short=short)
            await asyncio.sleep(mission_executor.ARRIVAL_POLL_S)
            assert b.ended() is None
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("completed", None)


async def test_outside_the_tolerance_it_waits_for_nav2(make_config):
    b = await _bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start([nav_step("wp-1")])
        await b.until(lambda: nav2.held is not None)
        _stand_short(b, short=0.6)
        await asyncio.sleep(SETTLE_S + 3 * mission_executor.ARRIVAL_POLL_S)
        assert b.ended() is None and b.executor.active_run.status == "running"
    finally:
        nav2.close()


async def test_a_waypoint_with_a_heading_is_left_to_nav2(make_config):
    b = await _bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    step = nav_step("wp-1")
    step["goal"]["yaw_rad"] = 1.0
    try:
        await b.start([step])
        await b.until(lambda: nav2.held is not None)
        _stand_short(b)
        await asyncio.sleep(SETTLE_S + 3 * mission_executor.ARRIVAL_POLL_S)
        assert b.ended() is None
    finally:
        nav2.close()


async def test_an_abort_inside_the_tolerance_is_an_arrival(make_config):
    b = await _bridge(make_config)
    b.host._arrival_settle_s = 60.0                          # only the abort can end it
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start([nav_step("wp-1")])
        await b.until(lambda: nav2.held is not None)
        _stand_short(b)
        b.rig.proc.say({"goal_state": "aborted", "goal": nav2.held})
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("completed", None)
    assert [e.reason for e in b.events if e.kind == "alert"] == []


async def test_an_abort_outside_the_tolerance_is_still_a_failure(make_config):
    b = await _bridge(make_config)
    b.host._arrival_settle_s = 60.0
    nav2 = Nav2(b.rig, ["aborted"])
    try:
        await b.start([nav_step("wp-1")])
        await b.until(lambda: any(e.kind == "alert" for e in b.events))
    finally:
        nav2.close()
    assert [e.reason for e in b.events if e.kind == "alert"][0] == "nav2_aborted"


def test_safety_endings_never_count_as_arriving():
    for reason in ("estop", "localization_lost", "scan_stale", "control_lost", "operator"):
        assert reason not in ARRIVAL_STALL_REASONS


@pytest.mark.parametrize("reason", sorted(ARRIVAL_STALL_REASONS))
def test_every_stall_reason_is_one_the_runner_retries(reason):
    from program_runner import LEG_DISPOSITION
    assert LEG_DISPOSITION[reason][0] == "retry"
