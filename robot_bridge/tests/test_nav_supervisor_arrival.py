"""The arrival (2026-12-07): near a goal, with the path ahead clear, a forward
creep under the step threshold is lifted to the slowest speed the robot steps
at, so it walks the last few decimetres instead of standing short.

Booth, 2026-12-02..04: 7 of 38 legs stood 14-100 s within 1 m of the goal and
ended 0.37-0.51 m off it, Nav2 asking under NAV_FORWARD_MIN_MPS the whole time."""
import logging
import math
import pathlib

import pytest

import nav_relay_process as relay
from joy_trim import NAV_FORWARD_MIN_MPS, NAV_FORWARD_RESUME_MPS
from nav_link import CmdVel, SpeedLimitReport
from nav_supervisor import (APPROACH_DIST_M, ARRIVAL_AHEAD_DEG, ARRIVAL_DONE_M,
                            ARRIVAL_LIMIT_FRESH_S, ARRIVAL_STEP_MPS, arrival_step)
from test_nav_link import Clock, make, settle
from test_nav_supervisor import rig  # noqa: F401 -- the fixture

NAV2_QUAD = pathlib.Path(__file__).resolve().parents[2] / "nav_stack" / "config" / "nav2_quad.yaml"


# --- the rule -----------------------------------------------------------------------


def test_the_step_is_the_speed_the_robot_resumes_stepping_at():
    assert ARRIVAL_STEP_MPS == NAV_FORWARD_RESUME_MPS
    assert ARRIVAL_STEP_MPS >= NAV_FORWARD_MIN_MPS


def test_done_is_inside_nav2s_goal_tolerance():
    # The lift must stop before the goal checker is satisfied, or it would
    # push the robot through the goal Nav2 is about to call reached.
    text = NAV2_QUAD.read_text(encoding="utf-8")
    tol = float(text.split("xy_goal_tolerance:")[1].split()[0])
    assert ARRIVAL_DONE_M < tol


def test_a_creep_near_a_goal_ahead_with_a_clear_path_is_lifted():
    assert arrival_step(0.03, 0.0, 0.45, 10.0, path_clear=True)
    assert arrival_step(0.03, 0.0, 0.45, -ARRIVAL_AHEAD_DEG, path_clear=True)


@pytest.mark.parametrize("vx, vy, distance, off, clear, cap", [
    (0.03, 0.0, 0.45, 0.0, False, None),                  # something in the path
    (0.0, 0.0, 0.45, 0.0, True, None),                    # Nav2 asks to stand
    (-0.03, 0.0, 0.45, 0.0, True, None),                  # backing up
    (NAV_FORWARD_MIN_MPS, 0.0, 0.45, 0.0, True, None),    # already steps
    (0.03, 0.02, 0.45, 0.0, True, None),                  # a sideways ask
    (0.03, 0.0, ARRIVAL_DONE_M, 0.0, True, None),         # close enough
    (0.03, 0.0, 0.1, 0.0, True, None),
    (0.03, 0.0, APPROACH_DIST_M, 0.0, True, None),        # not near yet
    (0.03, 0.0, 0.45, ARRIVAL_AHEAD_DEG + 1, True, None),  # goal off to the side
    (0.03, 0.0, 0.45, 170.0, True, None),                 # goal behind
    (0.03, 0.0, 0.45, 0.0, True, 0.05),                   # mission cap below the step
    (0.03, 0.0, math.nan, 0.0, True, None),
    (0.03, 0.0, 0.45, math.inf, True, None),
])
def test_anything_else_is_left_alone(vx, vy, distance, off, clear, cap):
    assert not arrival_step(vx, vy, distance, off, clear, cap)


def test_a_mission_cap_at_or_above_the_step_allows_it():
    assert arrival_step(0.03, 0.0, 0.45, 0.0, True, leg_cap=ARRIVAL_STEP_MPS)


def test_the_speed_limit_report():
    assert not SpeedLimitReport(0.0, True, 0.0).limited
    assert not SpeedLimitReport(100.0, True, 0.0).limited
    assert SpeedLimitReport(40.0, True, 0.0).limited
    assert SpeedLimitReport(0.3, False, 0.0).limited
    assert not SpeedLimitReport(-1.0, False, 0.0).limited


# --- the supervisor -----------------------------------------------------------------


async def _tick(r, vx, wz=0.0, vy=0.0):
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=vx, vy=vy, wz=wz, captured_at=r.clock())
    await r.sup.tick()
    return r.drive.sets[-1][0]


def _clear(r, value=0.0, age=0.0):
    r.link.last_speed_limit = SpeedLimitReport(value, True, captured_at=r.clock() - age)


def _near(r, **arm):
    # The fake robot stands at (1, 2) facing +x; the goal is 0.45 m ahead.
    r.sup.arm(goal_xy=(1.45, 2.0), **arm)


async def test_the_creep_is_lifted_when_the_path_is_clear(rig, caplog):  # noqa: F811
    r = rig()
    _near(r)
    _clear(r)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_supervisor"):
        vx, vy, wz = await _tick(r, 0.03, 0.05)
        await _tick(r, 0.03)
    assert vx == pytest.approx(ARRIVAL_STEP_MPS)
    assert (vy, wz) == (0.0, 0.05)                  # the turn is Nav2's, untouched
    assert sum("arrival: Nav2 asked" in m for m in caplog.messages) == 1  # logged once
    assert r.sup._arrival_ticks == 2


async def test_a_limited_path_keeps_nav2s_creep(rig):  # noqa: F811
    r = rig()
    _near(r)
    _clear(r, value=40.0)
    vx, _, _ = await _tick(r, 0.03)
    assert vx == pytest.approx(0.03)


async def test_no_report_or_a_stale_one_keeps_nav2s_creep(rig):  # noqa: F811
    r = rig()
    _near(r)
    assert (await _tick(r, 0.03))[0] == pytest.approx(0.03)
    _clear(r, age=ARRIVAL_LIMIT_FRESH_S + 0.1)
    assert (await _tick(r, 0.03))[0] == pytest.approx(0.03)


async def test_a_goal_behind_or_beside_is_not_stepped_towards(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(1.0, 2.45))                  # 90 degrees to the left
    _clear(r)
    assert (await _tick(r, 0.03))[0] == pytest.approx(0.03)


async def test_close_enough_is_left_to_the_goal_checker(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(1.15, 2.0))
    _clear(r)
    assert (await _tick(r, 0.03))[0] == pytest.approx(0.03)


async def test_a_slow_mission_cap_is_never_exceeded(rig):  # noqa: F811
    r = rig()
    _near(r, speed_cap=0.05)
    _clear(r)
    assert (await _tick(r, 0.03))[0] == pytest.approx(0.03)


async def test_the_goal_end_logs_how_often_it_lifted(rig, caplog):  # noqa: F811
    r = rig()
    _near(r)
    _clear(r)
    await _tick(r, 0.03)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_supervisor"):
        r.sup.disarm()
    assert any("the creep lifted to" in m for m in caplog.messages)
    assert r.sup._arrival_ticks == 0


# --- the link and the relay ----------------------------------------------------------


async def test_the_link_keeps_the_latest_speed_limit_line():
    clock = Clock(5.0)
    link, proc = await make(clock=clock)
    assert link.last_speed_limit is None
    proc.say({"speed_limit": {"value": 40.0, "percentage": True}})
    await settle()
    assert link.last_speed_limit == SpeedLimitReport(40.0, True, 5.0)
    proc.say({"speed_limit": {"value": 0, "percentage": True}})
    await settle()
    assert link.last_speed_limit.value == 0.0 and not link.last_speed_limit.limited


@pytest.mark.parametrize("body", [
    {"value": "40", "percentage": True},
    {"value": 40.0, "percentage": 1},
    {"value": True, "percentage": True},
    {"percentage": True},
    "40",
])
async def test_a_malformed_speed_limit_line_is_skipped(body):
    link, proc = await make(clock=Clock(5.0))
    proc.say({"speed_limit": {"value": 40.0, "percentage": True}})
    proc.say({"speed_limit": body})
    await settle()
    assert link.last_speed_limit == SpeedLimitReport(40.0, True, 5.0)


def test_the_relay_line():
    assert relay.SPEED_LIMIT_TOPIC == "/speed_limit"
    assert relay.speed_limit_line(40, 1) == {"speed_limit": {"value": 40.0, "percentage": True}}
    assert relay.speed_limit_line(float("nan"), True) is None
    assert relay.speed_limit_line("x", True) is None
