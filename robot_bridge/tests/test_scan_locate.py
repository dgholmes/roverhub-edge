"""scan_locate: matching one /scan against the localisation map.

The real cases are three scans recorded on rover-jetson on 2026-11-11 (PICT
office survey 2), each with the wrong pose AMCL held at the time and the true
pose: a hand placement 1.8 m / 75 deg off, AMCL lost after a manual drive, and
0.2 m of odometry creep while the robot lay still (tests/fixtures/). From the
wrong pose, the search must land on the truth and say so; the synthetic cases
pin what it must refuse.
"""
import json
import math
import pathlib
import time

import numpy as np
import pytest

import scan_locate as sl

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"


@pytest.fixture(scope="module")
def office():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    return sl.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]), grid["origin_xy"])


def _pose(p):
    return (p["x"], p["y"], math.radians(p["yaw_deg"]))


def _cases():
    data = json.loads((FIXTURES / "office_survey2_scans.json").read_text(encoding="utf-8"))
    return [pytest.param(np.array(c["points"]), _pose(c["believed"]), _pose(c["truth"]), id=c["name"])
            for c in data["cases"]]


def _within(pose, truth, metres, degrees):
    dist, dyaw = sl.pose_gap(pose, truth)
    return dist <= metres and dyaw <= math.radians(degrees)


# --- the recorded office scans ------------------------------------------------------


@pytest.mark.parametrize("points,believed,truth", _cases())
def test_the_wide_search_finds_the_truth_from_amcls_wrong_pose(office, points, believed, truth):
    found = sl.locate_wide(office, points, believed)
    assert found.accepted and found.reason is None
    assert _within(found.pose, truth, 0.10, 3.0), (sl.pose_gap(found.pose, truth), found)
    assert found.fit >= sl.MIN_FIT
    assert found.rival_ratio >= sl.MIN_RIVAL_RATIO


@pytest.mark.parametrize("points,believed,truth", _cases())
def test_set_position_from_the_wrong_pose_places_the_truth(office, points, believed, truth):
    placed = sl.decide_placement(office, points, believed)
    assert placed.matched and placed.reason is None
    assert _within(placed.pose, truth, 0.10, 3.0)


@pytest.mark.parametrize("points,believed,truth", _cases())
def test_the_prewalk_check_reseeds_amcls_wrong_pose_to_the_truth(office, points, believed, truth):
    check = sl.decide_check(office, points, believed)
    assert check.outcome == "reseeded"
    assert _within(check.pose, truth, 0.10, 3.0)


@pytest.mark.parametrize("points,believed,truth", _cases())
def test_the_prewalk_check_leaves_a_right_pose_alone(office, points, believed, truth):
    check = sl.decide_check(office, points, truth)
    assert (check.outcome, check.pose) == ("ok", truth)


@pytest.mark.parametrize("points,believed,truth", _cases())
def test_the_true_pose_fits_and_amcls_did_not(office, points, believed, truth):
    """The measurement the thresholds rest on: 62-89 % at the truth, 13-44 %
    at AMCL's poses (this scoring counts by cell, so reads a little higher)."""
    true_fit, _ = sl.score_pose(office, points, truth)
    wrong_fit, _ = sl.score_pose(office, points, believed)
    assert true_fit >= 0.62
    assert wrong_fit < sl.MIN_FIT


def test_a_near_search_alone_would_accept_a_wrong_pose(office):
    """Why decide_check always runs the wide search. From AMCL's pose 1.8 m
    and 75 deg off, the near search's best is nowhere near the truth -- and
    against only local rivals it looks clear. The check must not move AMCL
    there."""
    points, believed, truth = _cases()[0].values
    near = sl.locate_near(office, points, believed)
    assert not _within(near.pose, truth, 0.5, 10.0)
    check = sl.decide_check(office, points, believed)
    assert _within(check.pose, truth, 0.10, 3.0)


def test_the_searches_fit_the_jetsons_budget(office):
    """Budget on a Jetson Orin Nano: wide <= 3 s, near <= 0.5 s. A desktop
    measures ~0.1 s and ~0.02 s; these bounds are loose enough for a loaded
    CI runner and still catch a search that stopped being vectorised."""
    points, believed, _ = _cases()[0].values
    started = time.perf_counter()
    sl.locate_wide(office, points, believed)
    wide_s = time.perf_counter() - started
    started = time.perf_counter()
    sl.locate_near(office, points, believed)
    near_s = time.perf_counter() - started
    assert wide_s < 1.5, wide_s
    assert near_s < 0.5, near_s


def test_building_the_office_map_is_quick():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    started = time.perf_counter()
    sl.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]), grid["origin_xy"])
    assert time.perf_counter() - started < 2.0


# --- what must be refused -------------------------------------------------------------


def _room_map():
    """A 10 x 8 m room with an off-centre pillar and a short wall stub, so the
    scene has one right answer: 0.05 m cells, origin (-5, -4)."""
    res, w, h = 0.05, 200, 160
    occ = np.zeros((h, w), dtype=bool)
    occ[0, :] = occ[-1, :] = True
    occ[:, 0] = occ[:, -1] = True
    occ[100:110, 130:140] = True        # pillar at about (1.75, 1.25)
    occ[40, 20:70] = True               # stub along y = -2.0, x = -4.0 .. -1.5
    return sl.build_locate_map(occ, res, (-5.0, -4.0)), occ, res, (-5.0, -4.0)


def _scan_of(occ, res, origin, pose, max_range=6.0):
    """Every occupied cell centre within range, seen from `pose`, in the scan
    frame: an idealised scan with no occlusion, enough for these tests."""
    rows, cols = np.nonzero(occ)
    world = np.stack([origin[0] + (cols + 0.5) * res, origin[1] + (rows + 0.5) * res], axis=1)
    rel = world - np.array(pose[:2])
    rel = rel[np.hypot(rel[:, 0], rel[:, 1]) <= max_range]
    c, s = math.cos(-pose[2]), math.sin(-pose[2])
    pts = np.stack([rel[:, 0] * c - rel[:, 1] * s, rel[:, 0] * s + rel[:, 1] * c], axis=1)
    return pts[:: max(1, len(pts) // 300)]


def test_a_synthetic_room_is_found_from_a_metre_and_forty_degrees_away():
    lmap, occ, res, origin = _room_map()
    truth = (0.4, -0.6, math.radians(30.0))
    points = _scan_of(occ, res, origin, truth)
    found = sl.locate_wide(lmap, points, (1.3, 0.0, math.radians(-10.0)))
    assert found.accepted, found
    assert _within(found.pose, truth, 0.10, 3.0)


@pytest.mark.parametrize("points", [None, np.zeros((0, 2)), np.zeros((sl.MIN_SCAN_POINTS - 1, 2))])
def test_no_scan_or_too_few_points_is_no_scan(points):
    lmap, *_ = _room_map()
    hint = (0.0, 0.0, 0.0)
    assert sl.locate_wide(lmap, points, hint).reason == "no_scan"
    assert sl.locate_near(lmap, points, hint).reason == "no_scan"
    placed = sl.decide_placement(lmap, points, hint)
    assert (placed.matched, placed.reason, placed.pose, placed.fit) == (False, "no_scan", hint, None)
    check = sl.decide_check(lmap, points, hint)
    assert (check.outcome, check.reason) == ("unavailable", "no_scan")


def test_non_finite_points_do_not_count_as_a_scan():
    lmap, *_ = _room_map()
    points = np.full((200, 2), np.nan)
    assert sl.locate_wide(lmap, points, (0.0, 0.0, 0.0)).reason == "no_scan"


def test_no_map_is_no_map():
    points = np.ones((100, 2))
    assert sl.locate_wide(None, points, (0.0, 0.0, 0.0)).reason == "no_map"
    assert sl.decide_placement(None, points, (1.0, 2.0, 3.0)) == sl.Placement(False, "no_map", (1.0, 2.0, 3.0), None)
    assert sl.decide_check(None, points, (1.0, 2.0, 3.0)).outcome == "unavailable"


def test_a_scan_that_fits_nowhere_is_a_poor_fit_and_the_operators_pose_stands():
    """A ring of points 0.8 m round the robot: nothing on the map is round."""
    lmap, *_ = _room_map()
    angles = np.linspace(0.0, 2.0 * math.pi, 240, endpoint=False)
    points = 0.8 * np.stack([np.cos(angles), np.sin(angles)], axis=1)
    operator = (-1.0, 1.0, 0.3)
    found = sl.locate_wide(lmap, points, operator)
    assert (found.accepted, found.reason) == (False, "poor_fit")
    assert found.fit < sl.MIN_FIT
    placed = sl.decide_placement(lmap, points, operator)
    assert (placed.matched, placed.reason, placed.pose) == (False, "poor_fit", operator)
    assert placed.fit is not None and placed.fit < sl.MIN_FIT
    check = sl.decide_check(lmap, points, operator)
    assert (check.outcome, check.reason, check.pose) == ("lost", "poor_fit", operator)


def _corridor():
    """Two parallel walls 2 m apart and 20 m long: every slide along it, and
    the turn-around, fit equally well."""
    res = 0.05
    occ = np.zeros((80, 400), dtype=bool)   # x -10 .. 10, y -2 .. 2
    occ[20, :] = True                       # y = -0.975
    occ[60, :] = True                       # y = +1.025
    origin = (-10.0, -2.0)
    lmap = sl.build_locate_map(occ, res, origin)
    xs = np.arange(-4.0, 4.0, 0.05)
    points = np.concatenate([np.stack([xs, np.full_like(xs, -0.975)], axis=1),
                             np.stack([xs, np.full_like(xs, 1.025)], axis=1)])
    return lmap, points


def test_a_symmetric_corridor_is_ambiguous_and_the_operators_pose_stands():
    lmap, points = _corridor()
    operator = (0.3, 0.0, 0.0)
    found = sl.locate_wide(lmap, points, operator)
    assert (found.accepted, found.reason) == (False, "ambiguous")
    assert found.fit >= sl.MIN_FIT and found.rival_ratio < sl.MIN_RIVAL_RATIO
    placed = sl.decide_placement(lmap, points, operator)
    assert (placed.matched, placed.reason, placed.pose) == (False, "ambiguous", operator)


def test_the_prewalk_check_in_a_corridor_trusts_a_pose_that_fits():
    """The scan cannot tell one slide of a corridor from another; a pose that
    fits as well as any is left alone rather than moved on a guess."""
    lmap, points = _corridor()
    check = sl.decide_check(lmap, points, (0.3, 0.0, 0.0))
    assert (check.outcome, check.pose) == ("ok", (0.3, 0.0, 0.0))


def test_the_prewalk_check_in_a_corridor_refuses_a_pose_that_does_not_fit():
    lmap, points = _corridor()
    check = sl.decide_check(lmap, points, (0.3, 0.5, 0.0))   # half a metre into a wall
    assert check.outcome == "lost"


# --- the pieces -------------------------------------------------------------------------


def test_the_distance_field_is_exact_within_the_cap():
    rng = np.random.default_rng(7)
    occ = rng.random((40, 50)) < 0.02
    res = 0.05
    field = sl.distance_field(occ, res, cap_m=0.5)
    rows, cols = np.nonzero(occ)
    yy, xx = np.mgrid[0:40, 0:50]
    brute = np.full(occ.shape, np.inf)
    for r, c in zip(rows, cols, strict=True):
        brute = np.minimum(brute, np.hypot(yy - r, xx - c) * res)
    assert np.allclose(field, np.minimum(brute, 0.5), atol=1e-5)


def test_an_empty_map_is_all_misses():
    field = sl.distance_field(np.zeros((10, 12), dtype=bool), 0.05)
    assert np.all(field == np.float32(sl.DIST_CAP_M))


def test_occupied_cells_follow_map_servers_threshold_and_row_order():
    data = [0, 100, -1, 65,
            64, 0, 0, 0]          # row 0 is the lowest y, as in nav_msgs/OccupancyGrid
    occ = sl.occupied_from_grid(data, width=4, height=2)
    assert occ.tolist() == [[False, True, False, True], [False, False, False, False]]


def test_points_outside_the_map_are_misses():
    lmap, *_ = _room_map()
    points = np.stack([np.linspace(0.0, 1.0, 100), np.zeros(100)], axis=1)
    assert sl.score_pose(lmap, points, (50.0, 50.0, 0.0)) == (0.0, 0.0)
    assert sl.score_pose(lmap, points, (-50.0, -50.0, 0.0)) == (0.0, 0.0)


def test_a_point_on_a_wall_fits_and_scores_one():
    lmap, *_ = _room_map()
    # The room's x = -4.975 wall seen 1 m ahead from x = -3.975, facing -x.
    points = np.tile([[1.0, 0.0]], (80, 1))
    fit, score = sl.score_pose(lmap, points, (-3.975, 0.0, math.pi))
    assert fit == 1.0 and score == pytest.approx(1.0)


def test_scan_points_drop_empty_and_out_of_range_bins():
    pts = sl.scan_points([1.0, math.inf, 0.1, 50.0, 2.0, math.nan], angle_min=0.0,
                         angle_increment=math.pi / 2, range_min=0.3, range_max=40.0)
    assert pts.shape == (2, 2)
    assert pts[0] == pytest.approx([1.0, 0.0])
    assert pts[1] == pytest.approx([2.0, 0.0])    # bin 4 is at 2 pi: forward again
