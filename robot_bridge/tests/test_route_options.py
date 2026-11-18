"""route_options: other ways to the goal on small synthetic planning grids."""
import math

import numpy as np

import route_options
from route_options import PlanGrid, compute_options

RES = 0.05


def _grid(width_m=10.0, height_m=6.0):
    """Free floor with a wall round the edge, as occupancy values."""
    w, h = int(width_m / RES), int(height_m / RES)
    cells = np.zeros((h, w), dtype=np.int16)
    cells[0, :] = cells[-1, :] = 100
    cells[:, 0] = cells[:, -1] = 100
    return cells


def _wall_x(cells, x_m, doors=()):
    """A wall across the room at x, with doors (y0, y1) left open."""
    col = int(x_m / RES)
    cells[:, col - 2:col + 2] = 100
    for y0, y1 in doors:
        cells[int(y0 / RES):int(y1 / RES), col - 2:col + 2] = 0
    return cells


def _dense(points, step=0.02):
    """The polyline through `points`, sampled every `step` metres."""
    out = []
    for (x1, y1), (x2, y2) in zip(points, points[1:], strict=False):
        n = max(1, int(math.hypot(x2 - x1, y2 - y1) / step))
        out += [(x1 + (x2 - x1) * k / n, y1 + (y2 - y1) * k / n) for k in range(n)]
    return out + [points[-1]]


def _plan(cells):
    h, w = cells.shape
    return PlanGrid.from_occupancy(cells.ravel().tolist(), w, h, RES, (0.0, 0.0))


def test_unknown_counts_as_occupied():
    cells = _grid()
    cells[10, 10] = -1
    cells[11, 11] = 64
    cells[12, 12] = 65
    grid = _plan(cells)
    assert grid.blocked[10, 10] and grid.blocked[12, 12] and not grid.blocked[11, 11]


def test_a_blocked_doorway_with_a_second_door_goes_through_the_other_door():
    cells = _wall_x(_grid(), 5.0, doors=[(1.0, 2.0), (4.0, 5.0)])
    result = compute_options(_plan(cells), (3.0, 1.5), (7.0, 1.5), stuck_at=(5.0, 1.5))
    assert [r.option_id for r in result.routes][:1] == ["A"]
    a = result.routes[0]
    # through the upper door: it climbs above y = 3.5 near the wall
    assert max(y for x, y in _dense(a.points) if 4.9 < x < 5.1) > 3.8
    assert a.points[0] == (3.0, 1.5) and a.end == (7.0, 1.5)
    assert a.length_m > 4.0 + 2 * 2.0  # a detour, not the straight 4 m
    assert result.nearest is None
    # B through the same upper door, looping through the room first, is the
    # same way with a wiggle: not offered.
    assert [r.option_id for r in result.routes] == ["A"]
    assert any(n.startswith("B:") for n in result.notes)


def test_with_no_second_way_the_nearest_reachable_point_is_offered():
    cells = _wall_x(_grid(), 5.0, doors=[(1.0, 2.0)])
    result = compute_options(_plan(cells), (3.0, 1.5), (7.0, 1.5), stuck_at=(5.0, 1.5))
    assert result.routes == []
    assert result.reason == "no_route"
    near = result.nearest
    assert near is not None and near.option_id == "nearest"
    # short of the blocked door, and within 3 m of the goal
    assert near.end[0] < 5.0
    assert math.hypot(near.end[0] - 7.0, near.end[1] - 1.5) <= 3.0


def test_nearest_is_not_offered_further_than_3_m_from_the_goal():
    cells = _wall_x(_grid(14.0, 6.0), 5.0, doors=[(1.0, 2.0)])
    result = compute_options(_plan(cells), (2.0, 1.5), (9.5, 1.5), stuck_at=(5.0, 1.5))
    assert result.routes == [] and result.nearest is None
    assert any("nearest" in n for n in result.notes)


def test_two_ways_round_a_block_give_a_and_a_clearly_different_b():
    cells = _grid(10.0, 8.0)
    cells[int(2.5 / RES):int(5.5 / RES), int(4.0 / RES):int(6.0 / RES)] = 100  # a block in the middle
    result = compute_options(_plan(cells), (1.5, 4.0), (8.5, 4.0))
    ids = [r.option_id for r in result.routes]
    assert ids == ["A", "B"]
    a, b = result.routes
    a_side = np.sign(np.mean([y - 4.0 for x, y in _dense(a.points) if 4.0 < x < 6.0]))
    b_side = np.sign(np.mean([y - 4.0 for x, y in _dense(b.points) if 4.0 < x < 6.0]))
    assert a_side != b_side
    assert b.length_m < 2.5 * a.length_m


def test_b_that_would_only_wiggle_round_a_is_not_offered():
    # a single corridor: the only second way is the same corridor
    cells = np.full((int(3.0 / RES), int(10.0 / RES)), 100, dtype=np.int16)
    cells[int(1.0 / RES):int(2.0 / RES), 1:-1] = 0
    result = compute_options(_plan(cells), (1.0, 1.5), (9.0, 1.5))
    assert [r.option_id for r in result.routes] == ["A"]
    assert any(n.startswith("B:") for n in result.notes)


def test_back_to_the_start():
    cells = _wall_x(_grid(), 5.0, doors=[(1.0, 2.0)])
    result = compute_options(_plan(cells), (3.0, 1.5), (7.0, 1.5), start=(1.0, 4.5), stuck_at=(5.0, 1.5))
    assert result.back is not None and result.back.option_id == "back"
    assert result.back.end == (1.0, 4.5)
    assert result.back.points[0] == (3.0, 1.5)


def test_back_is_not_offered_when_the_walk_started_here():
    cells = _grid()
    result = compute_options(_plan(cells), (3.0, 1.5), (7.0, 1.5), start=(3.2, 1.5))
    assert result.back is None


def test_a_robot_inside_the_inflation_may_still_leave():
    cells = _grid()
    # robot 0.12 m from the bottom wall's inner face: inside the 0.21 m inflation
    result = compute_options(_plan(cells), (3.0, 0.17), (7.0, 3.0))
    assert result.routes and result.routes[0].option_id == "A"


def test_a_goal_inside_the_inflation_is_reached_within_tolerance():
    cells = _grid()
    result = compute_options(_plan(cells), (3.0, 3.0), (7.0, 0.12))
    a = result.routes[0]
    assert math.hypot(a.end[0] - 7.0, a.end[1] - 0.12) <= 0.25 + RES


def test_no_map_and_off_map():
    assert compute_options(None, (0, 0), (1, 1)).reason == "no_map"
    assert compute_options(_plan(_grid()), (50.0, 50.0), (1.0, 1.0)).reason == "robot_off_map"


def test_the_budget_bounds_the_search():
    cells = _wall_x(_grid(), 5.0, doors=[(1.0, 2.0), (4.0, 5.0)])
    ticks = iter(range(0, 10_000_000))

    def clock():  # every look at the clock is a second later
        return float(next(ticks))

    result = compute_options(_plan(cells), (3.0, 1.5), (7.0, 1.5), stuck_at=(5.0, 1.5), budget_s=1.5, clock=clock)
    assert result.routes == []
    assert result.reason == "timed_out"


def test_points_are_thinned_and_bounded():
    cells = _grid(30.0, 4.0)
    result = compute_options(_plan(cells), (1.0, 2.0), (29.0, 2.0))
    a = result.routes[0]
    assert 2 <= len(a.points) <= 400
    assert abs(a.length_m - 28.0) < 0.5


def test_a_big_map_is_searched_coarser(monkeypatch):
    monkeypatch.setattr(route_options, "MAX_SEARCH_CELLS", 5_000)
    cells = _wall_x(_grid(), 5.0, doors=[(1.0, 2.0), (4.0, 5.0)])
    result = compute_options(_plan(cells), (3.0, 1.5), (7.0, 1.5), stuck_at=(5.0, 1.5))
    assert result.routes and max(y for x, y in _dense(result.routes[0].points) if 4.9 < x < 5.1) > 3.8


def test_option_body():
    assert route_options.option_body(None) is None
    body = route_options.option_body(route_options.RouteOption("A", [(0.0, 0.0), (1.0, 0.0)], 1.0, (1.0, 0.0)))
    assert body == {"id": "A", "points": [[0.0, 0.0], [1.0, 0.0]], "length_m": 1.0, "end": [1.0, 0.0]}


def test_either_side_of_the_stuck_spot_in_open_floor_are_two_ways():
    # nothing on the grid but the walls: the stuck spot is what B passes
    result = compute_options(_plan(_grid(10.0, 6.0)), (2.0, 3.0), (8.0, 3.0), stuck_at=(5.0, 3.0))
    assert [r.option_id for r in result.routes] == ["A", "B"]
    a, b = result.routes
    for route in (a, b):
        assert min(math.hypot(x - 5.0, y - 3.0) for x, y in _dense(route.points)) > 0.6 - 0.05


def test_a_detour_as_far_as_the_goal_is_inside_the_crop():
    # the only other door is 15 m from the straight line: CROP_MARGIN_M alone would miss it
    res = RES
    cells = np.zeros((int(30 / res), int(40 / res)), dtype=np.int16)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    col = int(10 / res)
    cells[:, col - 2:col + 2] = 100
    cells[int(5 / res):int(6 / res), col - 2:col + 2] = 0
    cells[int(20 / res):int(21 / res), col - 2:col + 2] = 0
    result = compute_options(_plan(cells), (5.0, 5.5), (25.0, 5.5), stuck_at=(10.0, 5.5))
    assert [r.option_id for r in result.routes] == ["A"]
    assert max(y for x, y in _dense(result.routes[0].points)) > 19.0
