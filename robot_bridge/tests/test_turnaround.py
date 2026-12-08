"""Turnarounds turned on the spot at the robot's pace (tight_moves.Turnaround,
2026-12-08): the route's heading error, the turn room and the supervisor."""
import math

import pytest

from nav_link import CmdVel, ControllerReport, NavPathSample, RearReport
from test_nav_supervisor import rig  # noqa: F401 -- the fixture
from tight_moves import (PATH_LOOKAHEAD_M, REAR_FRESH_S, SPIN_ENTER_RAD, SPIN_EXIT_RAD, SPIN_RADPS,
                         Turnaround, path_heading_error)
from tight_spot import FOLLOW_PATH, FOLLOW_PATH_TIGHT, LETHAL, TURN_RADIUS_M, TURN_ROOM_RADIUS_M, LocalGrid

DT = 0.05


def _line(x0, y0, x1, y1, n=21):
    return [(x0 + (x1 - x0) * i / (n - 1), y0 + (y1 - y0) * i / (n - 1)) for i in range(n)]


# --- the route's heading error -----------------------------------------------------------


def test_the_error_points_at_the_route_ahead():
    ahead = _line(0, 0, 3, 0)
    assert path_heading_error(ahead, 0, 0, 0.0) == pytest.approx(0.0)
    assert path_heading_error(ahead, 0, 0, math.pi / 2) == pytest.approx(-math.pi / 2)
    assert abs(path_heading_error(ahead, 0, 0, math.pi)) == pytest.approx(math.pi)
    left = _line(0, 0, 0, 3)
    assert path_heading_error(left, 0, 0, 0.0) == pytest.approx(math.pi / 2)


def test_the_error_looks_ahead_from_the_nearest_point():
    # An L: along x to (2, 0), then up. From (2, 0) the route goes up.
    route = _line(0, 0, 2, 0) + _line(2, 0, 2, 2)[1:]
    assert path_heading_error(route, 2.0, 0.0, 0.0) == pytest.approx(math.pi / 2, abs=0.05)
    assert path_heading_error(route, 0.0, 0.0, 0.0) == pytest.approx(0.0)


def test_no_error_near_the_end_or_without_a_route():
    route = _line(0, 0, 3, 0)
    assert path_heading_error(route, 2.9, 0.0, 0.0) is None
    assert path_heading_error([], 0, 0, 0.0) is None
    assert path_heading_error([(0, 0)], 0, 0, 0.0) is None
    assert PATH_LOOKAHEAD_M > 0


# --- the rule ----------------------------------------------------------------------------


def _run(t, vx, wz, error, seconds, room=True, tight=False, t0=0.0):
    out = []
    n = int(round(seconds / DT))
    for i in range(n):
        out.append(t.update(vx, wz, error, room, tight, t0 + i * DT))
    return out


def test_a_turn_on_the_spot_at_a_turnaround_goes_at_the_robots_pace():
    t = Turnaround()
    assert set(_run(t, 0.0, -0.08, -math.radians(150), 1.0)) == {-SPIN_RADPS}
    assert t.turning
    assert t.summary().startswith("turned round on the spot at 0.60 rad/s 1 time(s)")


@pytest.mark.parametrize("vx,wz,error,room,tight", [
    (0.0, -0.08, -math.radians(40), True, False),            # a small correction
    (0.12, -0.08, -math.radians(150), True, False),          # walking: not on the spot
    (0.0, -0.02, -math.radians(150), True, False),           # no real turn asked
    (0.0, 0.08, -math.radians(90), True, False),             # the long way round, route not behind
    (0.0, -0.08, -math.radians(150), False, False),          # no turn room
    (0.0, -0.08, -math.radians(150), True, True),            # the tight controller walks
    (0.0, -0.08, None, True, False),                         # no route
])
def test_otherwise_nav2_turns_as_it_asks(vx, wz, error, room, tight):
    t = Turnaround()
    assert set(_run(t, vx, wz, error, 0.5, room, tight)) == {None}
    declined = not room or tight or error is None
    assert (t.summary() is None) is not declined


@pytest.mark.parametrize("room,tight,error,reason", [
    (False, False, -math.radians(175), "no room to turn"),
    (True, True, -math.radians(175), "tight controller"),
    (True, False, None, "route ahead unknown"),
])
def test_a_declined_turnaround_says_why_and_for_how_long(room, tight, error, reason):
    # The 15:21 walk, leg 4: a 175 degree turn left to Nav2 for 11 s, unexplained.
    t = Turnaround()
    _run(t, 0.0, 0.12, error, 2.0, room, tight)
    assert t.declined == {reason: pytest.approx(2.0 - DT, abs=1e-6)}
    assert t.summary() == f"left Nav2 turning on the spot by itself: {reason} {t.declined[reason]:.1f} s"
    _run(t, 0.3, 0.0, error, 1.0, room, tight, t0=2.0)   # walking: no spell
    _run(t, 0.0, 0.12, error, 1.0, room, tight, t0=3.0)  # a second spell adds, the gap not counted
    assert t.declined[reason] == pytest.approx(3.0 - 2 * DT, abs=1e-6)
    t.reset()
    assert t.summary() is None


def test_a_small_turn_is_not_a_declined_turnaround():
    t = Turnaround()
    _run(t, 0.0, 0.12, -math.radians(40), 2.0, False, False)
    assert t.summary() is None


def test_behind_it_may_go_either_way():
    t = Turnaround()
    assert t.update(0.0, 0.08, -math.radians(160), True, False, 0.0) == SPIN_RADPS
    # Turning left from -160 deg, 200 deg to go; still turning at -100 (on the way round).
    assert t.update(0.0, 0.08, math.radians(100), True, False, 0.1) == SPIN_RADPS


def test_it_holds_through_mppis_forward_nudges():
    t = Turnaround()
    t.update(0.0, -0.1, -math.radians(150), True, False, 0.0)
    assert t.update(0.15, -0.05, -math.radians(120), True, False, 0.05) == -SPIN_RADPS


@pytest.mark.parametrize("vx,wz,error,room,tight", [
    (0.0, -0.1, -(SPIN_EXIT_RAD - 0.01), True, False),       # nearly there: MPPI finishes
    (0.0, -0.1, math.radians(5), True, False),               # passed it
    (0.0, 0.1, -math.radians(120), True, False),             # Nav2 turns the other way
    (0.0, 0.0, -math.radians(120), True, False),             # Nav2 stops
    (0.3, -0.1, -math.radians(120), True, False),            # Nav2 walks
    (0.0, -0.1, -math.radians(120), False, False),           # the room closes
    (0.0, -0.1, -math.radians(120), True, True),             # tight
    (0.0, -0.1, None, True, False),                          # the route is gone
])
def test_it_hands_back(vx, wz, error, room, tight):
    t = Turnaround()
    assert t.update(0.0, -0.1, -math.radians(150), True, False, 0.0) == -SPIN_RADPS
    assert t.update(vx, wz, error, room, tight, 0.05) is None
    assert not t.turning


def test_it_does_not_start_until_far_enough_off():
    t = Turnaround()
    assert t.update(0.0, -0.1, -(SPIN_ENTER_RAD - 0.01), True, False, 0.0) is None
    assert t.update(0.0, -0.1, -(SPIN_ENTER_RAD + 0.01), True, False, 0.1) == -SPIN_RADPS


# --- the turn room -----------------------------------------------------------------------


def _grid(lethal_xy, res=0.05, size=60):
    cells = [0] * (size * size)
    half = size * res / 2
    for x, y in lethal_xy:
        cells[int((y + half) / res) * size + int((x + half) / res)] = LETHAL
    return LocalGrid(cells, size, size, res, (-half, -half, 0.0))


def test_the_turn_room_is_wider_than_the_turn_circle():
    assert TURN_ROOM_RADIUS_M > TURN_RADIUS_M
    between = (TURN_RADIUS_M + TURN_ROOM_RADIUS_M) / 2
    g = _grid([(between, 0.0)])
    assert g.nearest_lethal(0.0, 0.0, TURN_RADIUS_M) is None
    assert g.nearest_lethal(0.0, 0.0, TURN_ROOM_RADIUS_M) is not None


# --- the supervisor ----------------------------------------------------------------------


def _set(r, vx, wz, room=True, tight=False):
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=vx, vy=0.0, wz=wz, captured_at=r.clock())
    r.link.last_rear = RearReport(True, r.clock(), turn_room=room)
    r.link.last_controller = ControllerReport(FOLLOW_PATH_TIGHT if tight else FOLLOW_PATH, True, None,
                                              r.clock())


def _behind(r):
    # The rig's robot stands at (1, 2) facing +x; the route goes back along -x.
    r.link.last_nav_path = NavPathSample(goal=1, t=0.0, points=tuple(_line(1.0, 2.0, -2.0, 2.0)),
                                         length_m=3.0, planning_failed=False)


async def test_the_supervisor_turns_round_briskly_with_room(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(-2.0, 2.0))
    _behind(r)
    _set(r, 0.0, 0.08)
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.0, SPIN_RADPS)
    _set(r, 0.12, 0.05)                                      # MPPI's nudge: held at 0
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.0, SPIN_RADPS)


async def test_the_supervisor_leaves_it_to_nav2_without_room(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(-2.0, 2.0))
    _behind(r)
    _set(r, 0.0, 0.08, room=False)
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.0, 0.08)
    _set(r, 0.0, 0.08)
    r.link.last_rear = RearReport(True, r.clock() - REAR_FRESH_S - 0.1, turn_room=True)   # old news
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.0, 0.08)


async def test_the_supervisor_leaves_a_planning_failure_to_nav2(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(-2.0, 2.0))
    _behind(r)
    r.link.last_nav_path = NavPathSample(goal=1, t=0.0, points=r.link.last_nav_path.points,
                                         length_m=3.0, planning_failed=True)
    _set(r, 0.0, 0.08)
    await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.0, 0.08)
