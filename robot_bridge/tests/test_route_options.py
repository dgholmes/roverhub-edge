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


# --- THE OPENING: live obstacles from the local costmap (2026-11-24) --------------------------
#
# The scene of 2026-11-24 13:41 (Pictlab): a corridor, something against one wall
# ahead, and a second way round. Here the corridor is a door 1.2 m wide in a wall
# at x = 5 (the lower door, y 1.0..2.2), with another door (y 4.0..5.2) as the
# other way; the robot walks along y = 1.6 and stops 0.7 m short of the spot.

ROBOT, GOAL, SPOT = (4.0, 1.6), (7.0, 1.6), (4.7, 1.6)


def _doors():
    return _wall_x(_grid(), 5.0, doors=[(1.0, 2.2), (4.0, 5.2)])


def _box(x0, x1, y0, y1):
    """Lethal cell centres filling the box, in the map frame."""
    xs = np.arange(x0 + RES / 2, x1, RES)
    ys = np.arange(y0 + RES / 2, y1, RES)
    gx, gy = np.meshgrid(xs, ys)
    return np.column_stack([gx.ravel(), gy.ravel()])


def _live(points, age_s=0.3):
    return route_options.LiveObstacles(np.asarray(points, dtype=float).reshape(-1, 2), age_s)


def _crosses_wall_at(route):
    """Where `route` crosses the wall at x = 5: the mean y there."""
    return float(np.mean([y for x, y in _dense(route.points) if 4.9 < x < 5.1]))


def test_a_box_leaving_0_9_m_goes_through_the_gap_not_round():
    # a 0.3 m box against the door's lower side leaves 0.9 m
    live = _live(_box(4.8, 5.2, 1.0, 1.3))
    result = compute_options(_plan(_doors()), ROBOT, GOAL, start=(1.0, 1.6), stuck_at=SPOT, live=live)
    assert result.obstacle_source == "live"
    a = result.routes[0]
    assert a.option_id == "A"
    assert 1.3 < _crosses_wall_at(a) < 2.2           # through the gap, beside the box
    assert a.length_m < 3.0 + 0.5                     # no detour: 3 m straight
    o = result.opening
    assert o.fits and o.through
    assert abs(o.width_m - 0.9) <= 0.1 and abs(o.narrowest_m - 0.9) <= 0.1
    assert o.body_m == 0.42
    assert result.notes[0].startswith("obstacles live: through the opening (0.9")
    assert "body 0.42 m" in result.notes[0]


def test_a_box_leaving_0_3_m_is_too_narrow_and_another_way_is_taken():
    live = _live(_box(4.8, 5.2, 1.0, 1.9))
    result = compute_options(_plan(_doors()), ROBOT, GOAL, stuck_at=SPOT, live=live)
    o = result.opening
    assert o.fits is False and o.through is False
    assert abs(o.width_m - 0.3) <= 0.1
    assert _crosses_wall_at(result.routes[0]) > 3.8   # the upper door
    assert result.notes[0] == "obstacles live: opening too narrow (0.30 m, body 0.42 m) -> another way"


def test_with_no_fresh_costmap_the_disc_stands_in_as_before():
    # the box is there, but nothing has seen it: today's guess
    result = compute_options(_plan(_doors()), ROBOT, GOAL, stuck_at=SPOT, no_live_reason="local costmap 3.2 s old")
    assert result.obstacle_source == "guessed"
    assert _crosses_wall_at(result.routes[0]) > 3.8   # the 1.2 m disc closes the lower door
    assert result.opening.width_m is None and result.opening.through is None
    assert result.notes[0] == "obstacles guessed (local costmap 3.2 s old): a 0.6 m disc round the stuck spot"


def test_live_obstacles_replace_the_disc_even_with_nothing_seen():
    # a fresh costmap with nothing in the doorway: no disc
    result = compute_options(_plan(_doors()), ROBOT, GOAL, stuck_at=SPOT, live=_live([]))
    assert result.obstacle_source == "live"
    assert result.opening.through and 1.0 < _crosses_wall_at(result.routes[0]) < 2.2


def test_turning_room_in_a_1_2_m_gap_but_not_in_a_0_6_m_gap():
    wide = compute_options(_plan(_doors()), ROBOT, GOAL, stuck_at=SPOT, live=_live([]))
    assert abs(wide.opening.width_m - 1.2) <= 0.1
    assert wide.opening.turn_at_narrowest is True and wide.opening.turn_at_start is True
    assert "turning room yes" in wide.notes[0]
    narrow = compute_options(_plan(_doors()), ROBOT, GOAL, stuck_at=SPOT, live=_live(_box(4.8, 5.2, 1.0, 1.6)))
    o = narrow.opening
    assert o.fits and o.through and abs(o.width_m - 0.6) <= 0.1
    assert o.turn_at_narrowest is False and o.turn_at_start is True
    assert "turning room no, yes where it stands" in narrow.notes[0]
    assert route_options.TURN_RADIUS_M == 0.448


def test_the_robot_against_the_box_does_not_count_as_the_opening():
    # stopped with its centre 0.2 m from the box's face: START_FREE_M, not the gap
    live = _live(_box(4.8, 5.2, 1.0, 1.3))
    result = compute_options(_plan(_doors()), (4.6, 1.25), GOAL, stuck_at=(5.0, 1.3), live=live)
    assert result.opening.fits and result.opening.through
    assert result.opening.width_m > 0.8
    # leaving, it swings past the box's corner: A's own narrowest, said beside it
    assert result.opening.narrowest_m < result.opening.width_m
    assert "at the narrowest on the way" in result.notes[0]


def test_the_opening_is_a_even_when_going_round_is_cheaper(monkeypatch):
    # A 1.0 m corridor with a box leaving 0.45 m, and an open hall above the
    # block beside it. Walls made very expensive make the hall the cheapest
    # way; A still goes through the gap the robot stopped at, and the hall is
    # B, beside it.
    monkeypatch.setattr(route_options, "WALL_WEIGHT", 60.0)
    cells = _grid(10.0, 6.0)
    cells[0:int(1.0 / RES), :] = 100                                     # the corridor's floor side
    cells[int(2.0 / RES):int(2.6 / RES), int(3.0 / RES):int(7.0 / RES)] = 100   # the block, hall above
    live = _live(_box(4.6, 6.0, 1.0, 1.55))
    result = compute_options(_plan(cells), (3.6, 1.5), (7.6, 1.5), stuck_at=(4.3, 1.5), live=live)
    o = result.opening
    assert o.fits and o.through and abs(o.width_m - 0.45) <= 0.1
    a = result.routes[0]
    assert max(y for x, y in a.points) < 2.0 and a.length_m < 4.5     # in the corridor
    assert [r.option_id for r in result.routes] == ["A", "B"]
    assert max(y for x, y in result.routes[1].points) > 2.6           # the hall


def test_a_far_side_that_leads_nowhere_is_not_through():
    # the lower door opens into a closed pocket: through it is no way on
    cells = _doors()
    cells[0:int(2.4 / RES), int(6.4 / RES):int(6.6 / RES)] = 100              # the pocket's far wall
    cells[int(2.2 / RES):int(2.4 / RES), int(5.0 / RES):int(6.6 / RES)] = 100  # and its roof
    result = compute_options(_plan(cells), ROBOT, (8.0, 1.6), stuck_at=SPOT, live=_live([]))
    o = result.opening
    assert o.fits and not o.through
    assert _crosses_wall_at(result.routes[0]) > 3.8
    assert "fits the body but leads nowhere -> another way" in result.notes[0]


def test_lethal_cells_only_and_updates_applied():
    data = np.zeros((10, 10), dtype=np.int16)
    data[2, 3] = 100
    data[4, 4] = 99                        # inscribed: inflation, not the obstacle
    data[5, 5] = 50
    update = (6, 6, 2, 2, [100, 0, 0, 0])  # x, y, width, height: marks row 6, col 6
    bad = (9, 9, 2, 2, [100] * 4)          # off the grid: skipped
    live = route_options.LiveObstacles.from_costmap(data.ravel().tolist(), 10, 10, 0.1, (0.0, 0.0, 0.0),
                                                    [update, bad], (0.0, 0.0, 0.0), 0.2)
    got = sorted((round(x, 3), round(y, 3)) for x, y in live.points)
    assert got == [(0.35, 0.25), (0.65, 0.65)]
    assert live.skipped_updates == 1 and live.age_s == 0.2


def test_a_costmap_in_odom_lands_in_the_right_planning_cells():
    # map -> odom is (2.0, 1.0, 90 deg); the costmap's origin is (-1, -1) in odom
    to_map = (2.0, 1.0, math.pi / 2)
    data = np.zeros((40, 40), dtype=np.int16)
    data[30, 10] = 100
    live = route_options.LiveObstacles.from_costmap(data.ravel().tolist(), 40, 40, 0.05, (-1.0, -1.0, 0.0),
                                                    [], to_map, 0.1)
    # centre (0.525, 1.525) in the grid -> (-0.475, 0.525) in odom -> (1.475, 0.525) in map
    (x, y), = live.points
    assert abs(x - 1.475) < 1e-9 and abs(y - 0.525) < 1e-9

    # The 0.3 m-gap box, written into an odom-frame costmap: the same cells, the same answer.
    def to_odom(p):
        dx, dy = p[0] - to_map[0], p[1] - to_map[1]
        c, s = math.cos(-to_map[2]), math.sin(-to_map[2])
        return dx * c - dy * s, dx * s + dy * c

    box_map = _box(4.8, 5.2, 1.0, 1.9)
    odom = np.array([to_odom(p) for p in box_map])
    # an origin on the 0.05 m lattice, so each cell centre is one of the box's
    ox, oy = (math.floor((odom[:, k].min() - 0.5) / RES) * RES for k in (0, 1))
    w = h = 60
    costmap = np.zeros((h, w), dtype=np.int16)
    costmap[np.floor((odom[:, 1] - oy) / RES + 1e-6).astype(int), np.floor((odom[:, 0] - ox) / RES + 1e-6).astype(int)] = 100
    live = route_options.LiveObstacles.from_costmap(costmap.ravel().tolist(), w, h, RES, (ox, oy, 0.0), [],
                                                    to_map, 0.1)
    landed = {(int(r), int(c)) for r, c in zip(np.floor(live.points[:, 1] / RES), np.floor(live.points[:, 0] / RES),
                                                strict=True)}
    assert landed == {(int(np.floor(y / RES)), int(np.floor(x / RES))) for x, y in box_map}
    result = compute_options(_plan(_doors()), ROBOT, GOAL, stuck_at=SPOT, live=live)
    assert result.opening.fits is False and _crosses_wall_at(result.routes[0]) > 3.8


def test_opening_body():
    assert route_options.opening_body(None) is None
    body = route_options.opening_body(route_options.Opening(0.42, 0.9, True, True, 0.88, (5.0, 1.7), True, False))
    assert body == {"body_m": 0.42, "width_m": 0.9, "fits": True, "through": True, "narrowest_m": 0.88,
                    "narrowest_at": [5.0, 1.7], "turn_at_start": True, "turn_at_narrowest": False}
