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



# --- combining scans (COMBINING SCANS in scan_locate's module doc) ------------------


def _noisy(points, rng, sigma=0.015):
    """The same scan again, each range off by lidar noise."""
    r = np.hypot(points[:, 0], points[:, 1])
    scale = (r + rng.normal(0.0, sigma, len(r))) / r
    return points * scale[:, None]


def test_combining_copies_of_one_scan_is_that_scan():
    """The grid makes the rules mean one thing on both paths: ten scans from
    one spot that saw the same thing are the evidence of one."""
    points, _, truth = _cases()[2].values
    one = sl.combine_scans([(points, truth)])
    ten = sl.combine_scans([(points, truth)] * 10)
    assert (one.used, ten.used) == (1, 10)
    assert np.allclose(one.points, ten.points)


def test_scans_from_one_spot_are_merged_into_the_newest_frame():
    lmap, occ, res, origin = _room_map()
    rng = np.random.default_rng(3)
    poses = [(0.40, -0.60, 0.50), (0.43, -0.58, 0.51), (0.41, -0.62, 0.49), (0.42, -0.60, 0.50)]
    scans = [(_noisy(_scan_of(occ, res, origin, pose), rng, 0.005), pose) for pose in poses]
    combined = sl.combine_scans(scans)
    assert combined.used == 4
    # In the newest's frame, so the set sits on the walls at the newest's pose.
    fit, score = sl.score_pose(lmap, combined.points, poses[-1])
    assert fit >= 0.98
    # ...and the older scans were moved: left where they were, their few cm
    # and 1 deg put the far walls off by more.
    unmoved = sl.grid_points(np.concatenate([s for s, _ in scans]))
    assert sl.score_pose(lmap, unmoved, poses[-1])[1] < score


@pytest.mark.parametrize("older,used", [
    ((0.04, 0.0, 0.0), 2),                          # within 5 cm
    ((0.0, 0.0, math.radians(1.9)), 2),             # within 2 deg
    ((0.06, 0.0, 0.0), 1),                          # moved 6 cm: left out
    ((0.0, 0.04, math.radians(2.5)), 1),            # turned 2.5 deg: left out
    (None, 1),                                      # TF could not say where it was taken
])
def test_a_scan_taken_somewhere_else_is_not_combined(older, used):
    points, _, _ = _cases()[0].values
    combined = sl.combine_scans([(points + 0.3, older), (points, (0.0, 0.0, 0.0))])
    assert combined.used == used
    if used == 1:
        assert np.allclose(combined.points, sl.combine_scans([(points, None)]).points)


def test_without_the_newest_scans_pose_it_is_matched_alone():
    points, _, _ = _cases()[0].values
    combined = sl.combine_scans([(points + 0.3, (0.0, 0.0, 0.0)), (points, None)])
    assert combined.used == 1
    assert np.allclose(combined.points, sl.grid_points(points))
    assert sl.combine_scans([]).used == 0 and len(sl.combine_scans([]).points) == 0


def test_to_frame_moves_points_between_frames():
    # 1 m ahead of a frame at the origin facing +y is world (0, 1). From a
    # frame at (0, 2) facing -x, that is 1 m off (0, -1) in the world, which
    # turned into a frame facing -x is (0, +1): to its left.
    moved = sl.to_frame([[1.0, 0.0]], (0.0, 0.0, math.pi / 2), (0.0, 2.0, math.pi))
    assert moved[0] == pytest.approx([0.0, 1.0], abs=1e-12)
    rng = np.random.default_rng(5)
    pts = rng.normal(size=(50, 2))
    a, b = (1.0, -2.0, 0.7), (-0.5, 0.3, -2.1)
    assert np.allclose(sl.to_frame(sl.to_frame(pts, a, b), b, a), pts)


def test_the_grid_keeps_one_point_per_cell_and_caps_the_count():
    rng = np.random.default_rng(11)
    scans = [rng.uniform(-20.0, 20.0, size=(1000, 2)) for _ in range(30)]
    combined = sl.combine_scans([(pts, (0.0, 0.0, 0.0)) for pts in scans])
    assert combined.used == 30 and len(combined.points) == sl.MERGE_MAX_POINTS
    few = sl.grid_points(np.concatenate(scans)[:400], most=10_000)
    cells = {tuple(c) for c in np.floor(few / sl.MERGE_CELL_M).astype(int)}
    assert len(cells) == len(few)            # no two points share a cell
    bearings = np.arctan2(few[:, 1], few[:, 0])
    assert np.all(np.diff(bearings) >= 0)    # in bearing order, as a scan is


def test_a_wall_seen_in_every_scan_counts_once():
    """Ten scans see the wall, one also sees the corner that tells the place
    apart: combined, the corner weighs what it does in that one scan."""
    rng = np.random.default_rng(2)
    wall = np.stack([np.full(80, 2.025), -1.975 + 0.05 * np.arange(80)], axis=1)   # cell centres
    corner = np.stack([1.025 + 0.05 * np.arange(20), np.full(20, 2.025)], axis=1)

    def jitter(pts):
        return pts + rng.uniform(-0.004, 0.004, pts.shape)

    scans = [(jitter(wall), (0.0, 0.0, 0.0)) for _ in range(9)]
    scans.append((jitter(np.concatenate([wall, corner])), (0.0, 0.0, 0.0)))
    combined = sl.combine_scans(scans).points
    alone = sl.grid_points(np.concatenate([wall, corner]))
    assert len(combined) == len(alone) == 100
    # 20 %, as in the one scan -- concatenated, it would be 20 of 740.
    assert np.sum(combined[:, 1] > 2.0) == 20


@pytest.mark.parametrize("points,believed,truth", _cases())
def test_the_recorded_office_scans_gridded_still_decide_the_same(office, points, believed, truth):
    """The relay grids even a single scan; the thresholds were set on raw
    ones. Gridded, every recorded case still decides as it did."""
    gridded = sl.combine_scans([(points, None)]).points
    assert len(gridded) >= sl.MIN_SCAN_POINTS
    placed = sl.decide_placement(office, gridded, believed)
    assert placed.matched and _within(placed.pose, truth, 0.10, 3.0)
    check = sl.decide_check(office, gridded, believed)
    assert check.outcome == "reseeded" and _within(check.pose, truth, 0.10, 3.0)
    assert sl.decide_check(office, gridded, truth).outcome == "ok"


# Two rooms alike, and the robot in the left one, where a few small things --
# a cabinet, a bin, a door frame -- stand against the walls; the right room
# has none. Rooms 4 x 3 m, 0.05 m cells, origin (-5.5, -2.5).
_ROOMS_ORIGIN = (-5.5, -2.5)
_ROOM_THINGS = [(-4.0, -3.7, 1.15, 1.45), (-2.9, -2.6, 1.15, 1.45), (-1.4, -1.1, 1.15, 1.45),
                (-3.3, -3.0, -1.45, -1.15), (-1.9, -1.6, -1.45, -1.15), (-4.45, -4.15, -0.6, -0.3),
                (-4.45, -4.15, 0.5, 0.8), (-0.85, -0.55, -0.1, 0.2)]


def _rooms():
    res = 0.05
    occ = np.zeros((100, 220), dtype=bool)
    label = np.zeros(occ.shape, dtype=np.int8)

    def cells(x0, x1, y0, y1):
        c0, c1 = (int(round((v - _ROOMS_ORIGIN[0]) / res)) for v in (x0, x1))
        r0, r1 = (int(round((v - _ROOMS_ORIGIN[1]) / res)) for v in (y0, y1))
        return slice(r0, max(r1, r0 + 1)), slice(c0, max(c1, c0 + 1))

    for cx in (-2.5, 2.5):
        for box in ((cx - 2, cx + 2, -1.5, -1.45), (cx - 2, cx + 2, 1.45, 1.5),
                    (cx - 2, cx - 1.95, -1.5, 1.5), (cx + 1.95, cx + 2, -1.5, 1.5)):
            occ[cells(*box)] = True
    for k, box in enumerate(_ROOM_THINGS, 1):
        occ[cells(*box)] = True
        label[cells(*box)] = k
    return sl.build_locate_map(occ, res, _ROOMS_ORIGIN), occ, label, res


def _cast(occ, label, res, pose, rng, max_range=8.0):
    """A 360-bin scan from `pose`, ray-cast with occlusion: (ranges with 1 cm
    noise, bearings in the scan frame, the label of what each bin hit)."""
    bearing = np.radians(np.arange(360.0)) - math.pi
    steps = np.arange(0.05, max_range, 0.01)
    a = pose[2] + bearing
    col = np.floor((pose[0] + np.cos(a)[:, None] * steps - _ROOMS_ORIGIN[0]) / res).astype(int)
    row = np.floor((pose[1] + np.sin(a)[:, None] * steps - _ROOMS_ORIGIN[1]) / res).astype(int)
    inside = (col >= 0) & (col < occ.shape[1]) & (row >= 0) & (row < occ.shape[0])
    hit = np.zeros(inside.shape, dtype=bool)
    hit[inside] = occ[row[inside], col[inside]]
    first = hit.argmax(axis=1)
    seen = hit.any(axis=1)
    bins = np.arange(360)
    ranges = np.where(seen, steps[first] + rng.normal(0.0, 0.01, 360), np.inf)
    what = np.where(seen, label[row[bins, first], col[bins, first]], -1)
    return ranges, bearing, what


def test_scans_that_each_miss_what_tells_two_places_apart_decide_together():
    """The 21:07 case, built. Each scan loses 40 % of its returns: the small
    things flicker -- each scan catches one of the eight -- and the rest of
    the loss falls on the walls at random. Alone, every scan is ambiguous
    between this spot and its twins (the same spot turned round, and the
    other room); combined, the eight are decisive. Concatenated without the
    grid they are not: the walls, seen eight times, drown the things seen
    once."""
    lmap, occ, label, res = _rooms()
    rng = np.random.default_rng(11)
    truth, hint = (-2.3, 0.25, math.radians(20.0)), (0.2, 0.25, 0.0)
    scans = []
    for k in range(1, len(_ROOM_THINGS) + 1):
        ranges, bearing, what = _cast(occ, label, res, truth, rng)
        returned = np.isfinite(ranges)
        keep = returned & ~((what > 0) & (what != k))
        lost_things = int(np.sum((what > 0) & (what != k)))
        walls = np.flatnonzero(keep & (what == 0))
        keep[rng.choice(walls, int(0.4 * returned.sum()) - lost_things, replace=False)] = False
        assert np.sum(keep) == pytest.approx(0.6 * returned.sum(), abs=1)
        points = np.stack([ranges * np.cos(bearing), ranges * np.sin(bearing)], axis=1)[keep]
        scans.append((points, truth))
    for points, pose in scans:
        alone = sl.locate_wide(lmap, sl.combine_scans([(points, pose)]).points, hint)
        assert (alone.accepted, alone.reason) == (False, "ambiguous"), alone.rival_ratio
    together = sl.locate_wide(lmap, sl.combine_scans(scans).points, hint)
    assert together.accepted, together.rival_ratio
    assert _within(together.pose, truth, 0.05, 2.0)
    assert together.rival_ratio >= 1.18
    raw = sl.locate_wide(lmap, np.concatenate([points for points, _ in scans]), hint)
    assert (raw.accepted, raw.reason) == (False, "ambiguous")


def test_on_the_borderline_office_scan_combining_steadies_the_answer(office):
    """The recorded creep scan has the weakest margin (rival ratio ~1.2).
    Drop 60 % of its points at random and a single scan is sometimes refused;
    five such scans combined never are, and land on the truth."""
    points, believed, truth = _cases()[2].values
    single_refused, unions = 0, []
    for seed in range(6):
        rng = np.random.default_rng(seed)
        scans = []
        for _ in range(5):
            kept = points[rng.random(len(points)) > 0.6]
            scans.append((_noisy(kept, rng, 0.01), truth))
        single_refused += not sl.locate_wide(office, sl.combine_scans(scans[:1]).points, believed).accepted
        unions.append(sl.locate_wide(office, sl.combine_scans(scans).points, believed))
    assert single_refused >= 1
    assert all(u.accepted and _within(u.pose, truth, 0.10, 3.0) for u in unions), [u.rival_ratio for u in unions]


def _best_of(n, fn):
    best = math.inf
    for _ in range(n):
        started = time.perf_counter()
        fn()
        best = min(best, time.perf_counter() - started)
    return best


def test_a_combined_wide_search_costs_at_most_about_twice_one_scans(office):
    """Ten scans from one spot (1.5 cm noise, 40 % of each dropped) grid to
    ~400 points; a capped set holds MERGE_MAX_POINTS. The coarse pass scores
    at most COARSE_MAX_POINTS either way, so only refinement grows. Desktop,
    2026-11-11, best of five over the three office scans: ten scans
    1.02-1.13x one gridded scan (~0.1 s), at the cap 1.7-2.1x."""
    points, believed, _ = _cases()[0].values
    rng = np.random.default_rng(1)
    ten = sl.combine_scans([(_noisy(points[rng.random(len(points)) > 0.4], rng), (0.0, 0.0, 0.0))
                            for _ in range(10)]).points
    capped = sl.grid_points(np.concatenate([points + rng.normal(0.0, 0.1, points.shape) for _ in range(40)]))
    assert len(capped) == sl.MERGE_MAX_POINTS
    single_s = _best_of(3, lambda: sl.locate_wide(office, sl.grid_points(points), believed))
    ten_s = _best_of(3, lambda: sl.locate_wide(office, ten, believed))
    capped_s = _best_of(3, lambda: sl.locate_wide(office, capped, believed))
    assert ten_s < 2.0 * single_s, (len(ten), ten_s, single_s)
    assert capped_s < 3.0 * single_s, (capped_s, single_s)


# --- climbing to AMCL's own peak (2026-11-12, an ambiguous check left it 0.27 m off) ---


def test_the_climb_does_not_slide_along_a_corridor():
    lmap, points = _corridor()
    peak, _ = sl.climb(lmap, points, (0.3, 0.06, math.radians(7.0)))
    assert abs(peak[0] - 0.3) <= 0.05            # no slide along the walls
    assert abs(peak[1] - 0.025) <= 0.02          # back on the corridor's line
    assert abs(math.degrees(peak[2])) <= 1.0     # and square to it


def _two_corners():
    """Two identical wall corners 2 m apart, the robot at (0, 0) facing +x
    beside the first: clear up close, ambiguous from far (the other corner is
    a rival), like two desks of the same row."""
    res = 0.05
    occ = np.zeros((80, 160), dtype=bool)        # x -2 .. 6, y -2 .. 2
    origin = (-2.0, -2.0)
    for cx in (-0.5, 1.5):
        i0 = int(round((cx - origin[0]) / res))
        j0 = int(round((-0.5 - origin[1]) / res))
        occ[j0, i0:i0 + 21] = True               # along +x, 1 m
        occ[j0:j0 + 21, i0] = True               # along +y, 1 m
    lmap = sl.build_locate_map(occ, res, origin)
    t = np.arange(0.0, 1.0, 0.025)
    points = np.concatenate([np.stack([-0.5 + t, np.full_like(t, -0.5)], axis=1),
                             np.stack([np.full_like(t, -0.5), -0.5 + t], axis=1)])
    return lmap, points


def test_an_ambiguous_check_moves_a_fitting_pose_onto_its_own_peak():
    """AMCL 9 degrees and 8 cm off beside the first corner: it still fits, the wide
    search cannot choose between the corners, and the old check said "ok".
    It is past OK_YAW_DEG, so it is climbed back to its own corner -- never
    moved to the other one."""
    lmap, points = _two_corners()
    believed = (0.08, 0.0, math.radians(9.0))
    assert sl.score_pose(lmap, points, believed)[0] >= sl.MIN_FIT
    assert sl.locate_wide(lmap, points, believed).reason == "ambiguous"
    check = sl.decide_check(lmap, points, believed)
    assert check.outcome == "reseeded"
    assert math.hypot(check.pose[0], check.pose[1]) <= 0.06 and abs(math.degrees(check.pose[2])) <= 3.0


def test_an_ambiguous_check_leaves_a_pose_already_on_its_peak():
    lmap, points = _corridor()
    check = sl.decide_check(lmap, points, (0.3, 0.025, 0.0))
    assert (check.outcome, check.pose) == ("ok", (0.3, 0.025, 0.0))


def test_the_climb_stays_near_where_it_started():
    """On rover-jetson an unbounded climb walked 2.96 m up a slowly rising
    score. It refines AMCL's answer; it never travels."""
    res = 0.05
    occ = np.zeros((80, 200), dtype=bool)        # x -2 .. 8, y -2 .. 2
    occ[20, :] = True                            # one long wall at y = -0.975
    lmap = sl.build_locate_map(occ, res, (-2.0, -2.0))
    xs = np.arange(0.0, 1.0, 0.05)
    points = np.stack([xs, np.full_like(xs, -1.6)], axis=1)   # seen 0.6 m too far
    peak, _ = sl.climb(lmap, points, (0.0, 0.0, 0.0))
    dist, dyaw = sl.pose_gap(peak, (0.0, 0.0, 0.0))
    assert dist <= sl.CLIMB_MAX_M + 1e-9 and math.degrees(dyaw) <= sl.CLIMB_MAX_DEG + 1e-9
