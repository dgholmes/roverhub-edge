"""The approach cap (2026-11-19): the supervisor slows the robot over the last
metre, whatever the controller asks. RPP did this itself; MPPI does not, and
the robot needs 0.74-0.89 s to stop (2026-11-09)."""
import math
from types import SimpleNamespace

import pytest

from nav_goals import walk_end_xy
from nav_link import CmdVel
from nav_supervisor import (APPROACH_CRUISE_MPS, APPROACH_DIST_M, APPROACH_SPEED_MPS,
                            approach_cap)
from test_nav_supervisor import rig  # noqa: F401 -- the fixture


def test_the_ramp():
    assert approach_cap(APPROACH_DIST_M) is None
    assert approach_cap(5.0) is None
    assert approach_cap(0.0) == pytest.approx(APPROACH_SPEED_MPS)
    assert approach_cap(APPROACH_DIST_M / 2) == pytest.approx((APPROACH_SPEED_MPS + APPROACH_CRUISE_MPS) / 2)
    assert approach_cap(-0.1) == pytest.approx(APPROACH_SPEED_MPS)
    assert approach_cap(float("nan")) is None


def test_the_numbers_are_rpps():
    # What RPP did until 2026-11-19 (nav2_quad.yaml): 0.5 -> 0.2 over 1 m. The
    # 0.2 is the speed whose 0.74 s stop fits the 0.25 m goal tolerance.
    assert (APPROACH_CRUISE_MPS, APPROACH_SPEED_MPS, APPROACH_DIST_M) == (0.5, 0.2, 1.0)
    assert APPROACH_SPEED_MPS * 0.891 < 0.25 - 0.05


async def _tick(r, vx, wz=0.0):
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=vx, vy=0.0, wz=wz, captured_at=r.clock())
    await r.sup.tick()
    return r.drive.sets[-1][0]


async def test_near_the_goal_the_speed_is_capped_turn_scaled_alike(rig):  # noqa: F811
    r = rig()
    r.position.x_m, r.position.y_m = 1.0, 2.0
    r.sup.arm(goal_xy=(1.0, 2.5))                     # 0.5 m away: cap 0.35
    vx, vy, wz = await _tick(r, 0.5, 0.2)
    assert vx == pytest.approx(0.35)
    assert wz == pytest.approx(0.2 * 0.35 / 0.5)     # same factor: the curve keeps its shape


async def test_far_from_the_goal_nothing_changes(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))
    assert await _tick(r, 0.5, 0.2) == (0.5, 0.0, 0.2)


async def test_a_slower_mission_cap_still_wins(rig):  # noqa: F811
    r = rig()
    r.sup.arm(speed_cap=0.25, goal_xy=(1.0, 2.9))     # 0.9 m: approach cap 0.47
    vx, _, _ = await _tick(r, 0.5)
    assert vx == pytest.approx(0.25)


async def test_reverse_outside_a_tight_spot_is_held(rig):  # noqa: F811
    # 2026-12-07: backing up is tight_moves' call, and only in a tight spot.
    # Its step (0.22 m/s, the slowest that moves) is not scaled by this cap.
    r = rig()
    r.sup.arm(goal_xy=(1.0, 2.0))                     # at the goal: 0.2
    vx, _, _ = await _tick(r, -0.12)
    assert vx == 0.0


async def test_no_goal_end_no_cap_and_it_clears_with_the_goal(rig):  # noqa: F811
    r = rig()
    r.sup.arm()
    assert (await _tick(r, 0.5))[0] == 0.5
    r.sup.arm(goal_xy=(1.0, 2.0))
    assert (await _tick(r, 0.5))[0] == pytest.approx(APPROACH_SPEED_MPS)
    r.sup.disarm()
    r.sup.arm()
    assert (await _tick(r, 0.5))[0] == 0.5


def test_walk_end_is_the_route_end_when_walking_a_route():
    goal = SimpleNamespace(x_m=3.0, y_m=4.0)
    assert walk_end_xy(goal, None) == (3.0, 4.0)
    assert walk_end_xy(goal, SimpleNamespace(points=[(0, 0), (1.5, 2.5)])) == (1.5, 2.5)
    assert walk_end_xy(SimpleNamespace(x_m=math.nan, y_m=0.0), None) is None
    assert walk_end_xy(None, None) is None
