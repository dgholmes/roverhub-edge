"""Tests for the 3-D cloud localiser prototype (tracker 1-4-02).

Pure numpy, on synthetic rooms, so they run in CI with no bag, no ROS and no
small_gicp. The recorded-survey checks at the bottom run only when the cache
and map named by ROVERHUB_LOCALISER_CACHE / ROVERHUB_LOCALISER_MAP exist
(nav_stack/localiser/README.md says how to make them); otherwise they skip.
"""
import math
import os
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "localiser"))

from nav_stack import cloud_localiser as cl  # noqa: E402

LIDAR_Z = 0.5


def _plane(rng, origin, u, v, density=400):
    """Points on the rectangle origin + s*u + t*v, about `density` per m^2."""
    origin, u, v = (np.asarray(a, float) for a in (origin, u, v))
    n = max(int(np.linalg.norm(np.cross(u, v)) * density), 4)
    s, t = rng.random(n), rng.random(n)
    return origin + s[:, None] * u + t[:, None] * v


def _box(rng, lo, hi, density=400):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    d = hi - lo
    # no bottom face: a lidar never sees under a box, so there is no floor there
    faces = [
        (lo + (0, 0, d[2]), (d[0], 0, 0), (0, d[1], 0)),
        (lo, (d[0], 0, 0), (0, 0, d[2])), (lo + (0, d[1], 0), (d[0], 0, 0), (0, 0, d[2])),
        (lo, (0, d[1], 0), (0, 0, d[2])), (lo + (d[0], 0, 0), (0, d[1], 0), (0, 0, d[2])),
    ]
    return np.concatenate([_plane(rng, o, u, v, density) for o, u, v in faces])


FURNITURE = [((1.0, 4.5, 0), (2.5, 5.5, 0.75)),     # a desk
             ((8.0, 4.0, 0), (9.2, 5.8, 1.9)),      # a cabinet
             ((3.5, 0.3, 0), (4.0, 0.8, 1.2)),      # a bin
             ((0.2, 0.2, 0), (1.2, 1.6, 1.4))]      # a shelf


def _room(rng, w=10.0, d=6.0, h=2.8, furniture=True):
    """A w x d room with a floor at z = 0 and a ceiling; with `furniture`, a
    partition and four boxes that make it asymmetric. No floor under a box."""
    floor = _plane(rng, (0, 0, 0), (w, 0, 0), (0, d, 0))
    if furniture:
        for lo, hi in FURNITURE:
            under = np.all((floor[:, :2] > lo[:2]) & (floor[:, :2] < hi[:2]), axis=1)
            floor = floor[~under]
    parts = [
        floor,
        _plane(rng, (0, 0, h), (w, 0, 0), (0, d, 0), 150),
        _plane(rng, (0, 0, 0), (w, 0, 0), (0, 0, h)),
        _plane(rng, (0, d, 0), (w, 0, 0), (0, 0, h)),
        _plane(rng, (0, 0, 0), (0, d, 0), (0, 0, h)),
        _plane(rng, (w, 0, 0), (0, d, 0), (0, 0, h)),
    ]
    if furniture:
        parts += [
            _plane(rng, (6.0, 0, 0), (0, 2.5, 0), (0, 0, h)),           # a partition
        ] + [_box(rng, lo, hi) for lo, hi in FURNITURE]
    return np.concatenate(parts)


def _scan_at(rng, surfaces, pose, tilt_deg=(0.0, 0.0), noise=0.01, max_range=12.0, n=6000):
    """What a lidar at pose (x, y, yaw) sees of `surfaces`, in its LEVEL
    frame (tilt_deg=(0, 0)) or tilted by (roll, pitch) degrees. No occlusion."""
    x, y, yaw = pose
    p = surfaces - np.array([x, y, LIDAR_Z])
    p = p[np.linalg.norm(p, axis=1) < max_range]
    p = p @ cl.rot_z(yaw)  # map -> level frame: R^T p
    r, pt = (math.radians(a) for a in tilt_deg)
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(pt), 0, math.sin(pt)], [0, 1, 0], [-math.sin(pt), 0, math.cos(pt)]])
    p = p @ (ry @ rx)  # level -> tilted sensor frame (inverse of the levelling)
    p = p + rng.normal(0, noise, p.shape)
    if len(p) > n:
        p = p[rng.choice(len(p), n, replace=False)]
    return p


@pytest.fixture(scope="module")
def room():
    rng = np.random.default_rng(0)
    surfaces = _room(rng)
    return surfaces, cl.build_map(surfaces)


def _err(p, truth):
    return math.hypot(p[0] - truth[0], p[1] - truth[1]), abs(math.degrees(cl._wrap(p[3] - truth[2])))


# --- building blocks --------------------------------------------------------------------


def test_voxel_downsample_keeps_one_centroid_per_cell():
    pts = np.array([[0.01, 0.01, 0.01], [0.03, 0.03, 0.03], [0.51, 0.0, 0.0], [np.nan, 0, 0]])
    out = cl.voxel_downsample(pts, 0.1)
    assert len(out) == 2
    assert np.allclose(sorted(out[:, 0]), [0.02, 0.51])


def test_level_from_gravity_puts_gravity_on_z_and_keeps_heading():
    r, p = math.radians(3.0), math.radians(-6.0)
    # gravity as a sensor rolled r and pitched p reads it
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    up_in_sensor = (ry @ rx).T @ np.array([0, 0, 1.0])
    R = cl.level_from_gravity(up_in_sensor * 9.81)
    assert np.allclose(R @ up_in_sensor, [0, 0, 1], atol=1e-9)
    x = R @ np.array([1.0, 0, 0])
    assert abs(math.atan2(x[1], x[0])) < 1e-9          # no heading added


def test_compose_and_relative_are_inverses():
    a, b = (1.0, -2.0, 0.1, 2.9), (-0.5, 0.7, 0.0, -3.0)
    step = cl.relative(a, b)
    assert np.allclose(cl.compose(a, step), b)


@pytest.mark.parametrize("turn_deg", [0.0, 30.0, 90.0, 180.0])
def test_a_body_step_moves_a_sensor_ahead_of_base_link_along_the_chord(turn_deg):
    """foot odometry is base_link's: composed with the lidar's pose as it is,
    a turn in place leaves the lidar where it was, while it really swept the
    chord 2 d sin(theta/2) round base_link. step_in_sensor_frame moves the
    step into the lidar's frame, so the lidar's prediction is where the lidar
    went."""
    mount = (0.234, 0.015, 0.0)
    m4 = (mount[0], mount[1], 0.0, mount[2])
    base = (2.0, -1.0, 0.3, 0.4)
    turn = math.radians(turn_deg)
    body_step = (0.1, 0.0, 0.0, turn)
    lidar_before = cl.compose(base, m4)
    lidar_after = cl.compose(cl.compose(base, body_step), m4)
    predicted = cl.compose(lidar_before, cl.step_in_sensor_frame(body_step, mount))
    assert np.allclose(predicted[:3], lidar_after[:3])
    assert math.cos(predicted[3] - lidar_after[3]) == pytest.approx(1.0)
    # The old prediction (base_link's step applied to the lidar) is off by
    # the chord when the step is a pure turn.
    in_place = (0.0, 0.0, 0.0, turn)
    old = cl.compose(lidar_before, in_place)
    true = cl.compose(cl.compose(base, in_place), m4)
    chord = 2 * math.hypot(*mount[:2]) * math.sin(turn / 2)
    assert math.hypot(old[0] - true[0], old[1] - true[1]) == pytest.approx(chord, abs=1e-9)


def test_estimate_floor_finds_the_floor_under_clutter(room):
    surfaces, cmap = room
    assert abs(cmap.floor_z - 0.0) < 0.03


def test_walkable_cells_cover_open_floor_and_avoid_furniture(room):
    """Candidates only (a wrong one costs search time, not correctness): open
    floor is in, a box's footprint is out. A tall box's top-only interior may
    be in -- the cloud cannot tell solid from hollow."""
    _, cmap = room
    xy = cmap.walkable_xy
    assert len(xy) > 200
    assert np.min(np.hypot(xy[:, 0] - 5.0, xy[:, 1] - 3.0)) < 0.2
    # no candidate square holds the bin's west face (x = 3.5, y 0.3-0.8)
    on_face = (np.abs(xy[:, 0] - 3.5) < cl.GLOBAL_STEP_M / 2) & (xy[:, 1] > 0.3) & (xy[:, 1] < 0.8)
    assert not np.any(on_face)


def test_walkable_cells_ignore_a_sparse_ghost_trail():
    """FAST-LIO2 keeps the operator who walked beside the robot as a thin
    trail of points; the path they walked must stay a candidate."""
    rng = np.random.default_rng(4)
    surfaces = _room(rng, furniture=False)
    ghost = np.column_stack([rng.uniform(1, 9, 400), np.full(400, 3.0) + rng.normal(0, 0.05, 400),
                             rng.uniform(0.3, 1.6, 400)])
    xy = cl.build_map(np.concatenate([surfaces, ghost])).walkable_xy
    on_trail = np.abs(xy[:, 1] - 3.0) < 0.2
    assert np.sum(on_trail) >= 30


def test_cells_near_a_path_reach_a_metre_around_it():
    xy = cl.cells_near(np.array([[0.0, 0.0], [2.0, 0.0]]), reach_m=1.0)
    d = np.hypot(xy[:, 0] - 1.0, xy[:, 1])
    assert np.min(d) < 0.2 and np.max(np.abs(xy[:, 1])) <= 1.2


def test_map_drops_returns_far_above_the_floor():
    rng = np.random.default_rng(3)
    ghost = rng.uniform([0, 0, 30], [10, 6, 40], (5000, 3))     # glass "through" the ceiling
    cmap = cl.build_map(np.concatenate([_room(rng), ghost]))
    assert cmap.points[:, 2].max() < cl.MAP_Z_BAND[1] + 0.1


# --- refinement -------------------------------------------------------------------------


def test_refine_recovers_an_offset_pose(room):
    surfaces, cmap = room
    rng = np.random.default_rng(1)
    truth = (3.0, 3.2, math.radians(40.0))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, truth))
    start = (truth[0] + 0.3, truth[1] - 0.25, LIDAR_Z + 0.05, truth[2] + math.radians(6.0))
    pose, tilt = cl.refine(cmap, scan, start)
    e_m, e_deg = _err(pose, truth)
    assert e_m < 0.03 and e_deg < 0.5
    assert abs(pose[2] - LIDAR_Z) < 0.03


def test_refine_corrects_a_residual_tilt(room):
    """Levelling from the IMU is off by ~1 deg while walking; the finest pass
    frees roll and pitch, so the pose is not dragged by the ceiling."""
    surfaces, cmap = room
    rng = np.random.default_rng(2)
    truth = (2.0, 2.0, math.radians(-30.0))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, truth, tilt_deg=(1.5, -2.0)))
    pose, tilt = cl.refine(cmap, scan, (truth[0] + 0.1, truth[1] + 0.1, LIDAR_Z, truth[2]))
    assert _err(pose, truth)[0] < 0.03
    # the correction found is the tilt we put in
    found = math.degrees(math.acos((np.trace(tilt) - 1) / 2))
    assert found == pytest.approx(math.hypot(1.5, 2.0), abs=0.4)
    fixed, _ = cl.refine(cmap, scan, (truth[0] + 0.1, truth[1] + 0.1, LIDAR_Z, truth[2]), free_tilt=False)
    assert _err(pose, truth)[0] <= _err(fixed, truth)[0] + 1e-3


# --- global initialisation ---------------------------------------------------------------


@pytest.mark.parametrize("truth", [(2.0, 2.0, 30.0), (7.5, 1.5, 200.0), (4.5, 4.0, -100.0)])
def test_locate_with_a_hint_finds_the_pose_at_any_heading(room, truth):
    surfaces, cmap = room
    rng = np.random.default_rng(int(truth[2]) % 97)
    t = (truth[0], truth[1], math.radians(truth[2]))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, t))
    res = cl.locate(cmap, scan, hint_xy=(t[0] + 1.2, t[1] - 0.8), radius_m=2.5)
    assert res.accepted, (res.reason, res.fit, res.rival_ratio)
    e_m, e_deg = _err(res.pose, t)
    assert e_m < 0.05 and e_deg < 1.0


def test_locate_without_a_hint_searches_the_whole_map(room):
    surfaces, cmap = room
    rng = np.random.default_rng(5)
    t = (8.5, 2.0, math.radians(135.0))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, t))
    res = cl.locate(cmap, scan)
    assert res.accepted, (res.reason, res.rival_ratio)
    assert _err(res.pose, t)[0] < 0.05


def test_locate_refuses_a_symmetric_room_as_ambiguous():
    """An empty rectangle looks the same turned half round: two equally good
    answers 180 deg apart must be refused, never guessed between."""
    rng = np.random.default_rng(7)
    surfaces = _room(rng, furniture=False)
    cmap = cl.build_map(surfaces)
    t = (2.5, 2.0, math.radians(10.0))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, t))
    res = cl.locate(cmap, scan, hint_xy=(5.0, 3.0), radius_m=3.5)
    assert not res.accepted and res.reason == "ambiguous", (res.reason, res.rival_ratio)
    assert res.rival_ratio < cl.MIN_RIVAL_RATIO


def test_locate_refuses_a_scan_of_somewhere_else(room):
    _, cmap = room
    rng = np.random.default_rng(9)
    # a floor, and clutter that is nothing like the room: scattered posts
    other = [_plane(rng, (-6, -6, -LIDAR_Z), (12, 0, 0), (0, 12, 0), 60)]
    for cx, cy in rng.uniform(-6, 6, (25, 2)):
        other.append(_box(rng, (cx, cy, -LIDAR_Z), (cx + 0.2, cy + 0.2, rng.uniform(0.3, 2.0) - LIDAR_Z)))
    other = np.concatenate(other)
    res = cl.locate(cmap, cl.prepare_scan(other), hint_xy=(5.0, 3.0), radius_m=2.0)
    assert not res.accepted


def test_locate_refuses_too_few_points(room):
    _, cmap = room
    res = cl.locate(cmap, np.zeros((10, 3)) + 1.0)
    assert (res.accepted, res.reason) == (False, "no_scan")


# --- tracking ------------------------------------------------------------------------------


def test_track_corrects_odometry_drift(room):
    surfaces, cmap = room
    rng = np.random.default_rng(11)
    truth = (5.0, 4.5, math.radians(80.0))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, truth))
    pred = (truth[0] + 0.15, truth[1] - 0.1, LIDAR_Z, truth[2] + math.radians(3.0))
    tr = cl.track(cmap, scan, pred)
    assert tr.accepted
    assert _err(tr.pose, truth)[0] < 0.03


def test_track_keeps_the_prediction_when_the_match_jumps(room, monkeypatch):
    """A match that moves the prediction further than TRACK_MAX_JUMP_M is not
    believed: following a wrong peak is how a tracker becomes confidently wrong."""
    surfaces, cmap = room
    rng = np.random.default_rng(12)
    truth = (3.0, 2.0, 0.0)
    scan = cl.prepare_scan(_scan_at(rng, surfaces, truth))
    pred = (truth[0] + 0.35, truth[1], LIDAR_Z, truth[2])
    monkeypatch.setattr(cl, "TRACK_MAX_JUMP_M", 0.1)
    tr = cl.track(cmap, scan, pred)
    assert not tr.accepted
    assert tr.pose == tr.predicted
    assert _err(tr.matched, truth)[0] < 0.05      # the match itself was right; the rule refused it


# --- crowds and a single wall (2026-12-03) ---------------------------------------------
#
# The exhibition booth: visitors stand at exactly the height the 2-D slice
# looks at, and the only fixed thing in that slice is one back wall.


def _people(rng, centre_xy, count, room_wh=(10.0, 6.0), near=(1.0, 3.5), cmap=None):
    """Points on `count` standing people (cylinders 0.4 m wide, 1.6-1.9 m tall,
    with a head-top), map frame, scattered `near` metres round centre_xy. With
    `cmap`, only in the open: between the robot and the map, not against it."""
    out = []
    while len(out) < count:
        r, a = rng.uniform(*near), rng.uniform(0, 2 * math.pi)
        cx, cy = centre_xy[0] + r * math.cos(a), centre_xy[1] + r * math.sin(a)
        if not (0.4 < cx < room_wh[0] - 0.4 and 0.4 < cy < room_wh[1] - 0.4):
            continue
        if cmap is not None:
            ring = np.array([[cx + 0.2 * math.cos(t), cy + 0.2 * math.sin(t), z]
                             for t in np.linspace(0, 2 * math.pi, 8, endpoint=False) for z in (0.5, 1.2)])
            if not np.all(cl.occluders(cmap, ring)):
                continue
        h = rng.uniform(1.6, 1.9)
        th, z = rng.uniform(0, 2 * math.pi, 900), rng.uniform(0.0, h, 900)
        side = np.column_stack([cx + 0.2 * np.cos(th), cy + 0.2 * np.sin(th), z])
        rr, tt = 0.2 * np.sqrt(rng.random(100)), rng.uniform(0, 2 * math.pi, 100)
        top = np.column_stack([cx + rr * np.cos(tt), cy + rr * np.sin(tt), np.full(100, h)])
        out.append(np.concatenate([side, top]))
    return np.concatenate(out)


def _crowded_scan(rng, surfaces, cmap, truth, share, total=cl.SCAN_MAX_POINTS):
    """A prepared scan of `truth` in which `share` of the points are people
    standing between the robot and the map (the rest the room, subsampled)."""
    static = cl.prepare_scan(_scan_at(rng, surfaces, truth, n=12000), most=10 ** 6)
    people_map = _people(rng, truth[:2], 40, cmap=cmap)
    people = (people_map - np.array([truth[0], truth[1], LIDAR_Z])) @ cl.rot_z(truth[2])
    people = cl.voxel_downsample(people + rng.normal(0, 0.01, people.shape), cl.SCAN_VOXEL_M)
    k = int(round(share * total))
    assert len(people) >= k and len(static) >= total - k
    return np.concatenate([static[rng.choice(len(static), total - k, replace=False)],
                           people[rng.choice(len(people), k, replace=False)]])


def test_occluders_are_people_not_the_room(room):
    surfaces, cmap = room
    rng = np.random.default_rng(20)
    truth = (5.0, 3.0, 0.4)
    room_pts = cl.apply(cl.prepare_scan(_scan_at(rng, surfaces, truth)), (truth[0], truth[1], LIDAR_Z, truth[2]))
    people = _people(rng, truth[:2], 10)
    assert np.mean(cl.occluders(cmap, room_pts)) < 0.02
    assert np.mean(cl.occluders(cmap, people[people[:, 2] > 0.4])) > 0.9


@pytest.mark.parametrize("share", [0.3, 0.5])
def test_track_stays_accepted_in_a_crowd(room, share):
    surfaces, cmap = room
    rng = np.random.default_rng(int(share * 100))
    truth = (4.5, 3.0, math.radians(20.0))
    scan = _crowded_scan(rng, surfaces, cmap, truth, share)
    pred = (truth[0] + 0.12, truth[1] - 0.08, LIDAR_Z, truth[2] + math.radians(2.0))
    # Without rejecting the people, this many off-map points is a refusal.
    assert cl.fit_share(cmap, cl.apply(scan, (truth[0], truth[1], LIDAR_Z, truth[2]))) < 1 - share + 0.05
    tr = cl.track(cmap, scan, pred)
    assert tr.accepted, (tr.reason, tr.fit, tr.dynamic_share, tr.matched_points)
    assert tr.dynamic_share == pytest.approx(share, abs=0.1)
    e_m, e_deg = _err(tr.pose, truth)
    assert e_m < 0.03 and e_deg < 0.5


def test_track_holds_odometry_when_the_view_is_mostly_people(room):
    surfaces, cmap = room
    rng = np.random.default_rng(70)
    truth = (4.5, 3.0, math.radians(20.0))
    scan = _crowded_scan(rng, surfaces, cmap, truth, 0.7)
    pred = (truth[0] + 0.12, truth[1] - 0.08, LIDAR_Z, truth[2] + math.radians(2.0))
    tr = cl.track(cmap, scan, pred)
    assert not tr.accepted and tr.reason == "crowded", (tr.reason, tr.dynamic_share)
    assert tr.pose == tr.predicted


@pytest.mark.parametrize("seed", range(12))
def test_a_crowd_never_gets_a_wrong_pose_accepted(room, seed):
    """From a prediction 0.4 m / 8 deg off (the edge of the refinement's basin
    on this room: it converges fully from 0.25 m / 5 deg every time, from here
    ~70 %), at every crowd size: either the answer is right -- the README's
    "correct", within 0.3 m and 5 deg, and no further than the prediction was --
    or it is refused and the prediction kept."""
    surfaces, cmap = room
    rng = np.random.default_rng(100 + seed)
    truth = (rng.uniform(2.0, 8.0), rng.uniform(1.5, 4.5), rng.uniform(-math.pi, math.pi))
    share = (0.3, 0.5, 0.7)[seed % 3]
    scan = _crowded_scan(rng, surfaces, cmap, truth, share)
    a = rng.uniform(0, 2 * math.pi)
    pred = (truth[0] + 0.4 * math.cos(a), truth[1] + 0.4 * math.sin(a), LIDAR_Z,
            truth[2] + math.radians(8.0))
    tr = cl.track(cmap, scan, pred)
    if tr.accepted:
        e_m, e_deg = _err(tr.pose, truth)
        assert e_m < 0.3 and e_deg < 5.0, (share, e_m, e_deg)
        assert e_m < 0.4 * 0.5 and e_deg < 8.0 * 0.5, (share, e_m, e_deg)
    else:
        assert tr.pose == tr.predicted


def test_locate_finds_the_robot_in_a_crowd(room):
    surfaces, cmap = room
    rng = np.random.default_rng(33)
    truth = (3.0, 2.5, math.radians(-60.0))
    scan = _crowded_scan(rng, surfaces, cmap, truth, 0.3)
    res = cl.locate(cmap, scan, hint_xy=(truth[0] + 1.0, truth[1] + 0.5), radius_m=2.5)
    assert res.accepted, (res.reason, res.fit, res.dynamic_share, res.rival_ratio)
    assert _err(res.pose, truth)[0] < 0.05


def _one_wall(rng):
    """A floor and ONE wall (along x at y = 0), nothing else: distance from the
    wall and heading are fixed, position along it is not."""
    floor = _plane(rng, (-10, 0, 0), (20, 0, 0), (0, 6, 0), 150)
    wall = _plane(rng, (-10, 0, 0), (20, 0, 0), (0, 0, 2.5), 400)
    return np.concatenate([floor, wall])


def test_track_along_a_single_wall_keeps_odometry_along_it():
    rng = np.random.default_rng(40)
    surfaces = _one_wall(rng)
    cmap = cl.build_map(surfaces, floor_z=0.0)
    truth = (0.0, 2.0, math.radians(15.0))
    scan = cl.prepare_scan(_scan_at(rng, surfaces, truth))
    along, across = 0.25, 0.12
    pred = (truth[0] + along, truth[1] + across, LIDAR_Z, truth[2] + math.radians(3.0))
    tr = cl.track(cmap, scan, pred)
    assert tr.accepted, tr.reason
    assert any(w.startswith("along") for w in tr.weak) and "yaw" not in tr.weak
    # across the wall and heading: corrected to the truth
    assert abs(tr.pose[1] - truth[1]) < 0.03
    assert abs(math.degrees(cl._wrap(tr.pose[3] - truth[2]))) < 0.5
    # along it: exactly odometry's error, no slide either way
    assert abs(tr.pose[0] - pred[0]) < 0.03
    cov = cl.pose_covariance(tr)
    assert cov[0, 0] > 25 * cov[1, 1]          # x (along) is the uncertain one


def test_a_room_has_no_weak_direction(room):
    surfaces, cmap = room
    rng = np.random.default_rng(41)
    truth = (5.0, 3.0, 0.3)
    tr = cl.track(cmap, cl.prepare_scan(_scan_at(rng, surfaces, truth)),
                  (truth[0] + 0.1, truth[1], LIDAR_Z, truth[2]))
    assert tr.accepted and tr.weak == []
    cov = cl.pose_covariance(tr)
    assert cov[0, 0] >= cl.COV_FLOOR_M ** 2 and cov[1, 1] < 4 * cl.COV_FLOOR_M ** 2


# --- a booth in an exhibition hall (2026-12-04) ------------------------------------------


def _booth_in_a_hall(rng):
    """The map is a roofless booth (the room without its ceiling); the world
    around it is a hall the survey never covered: an 8 m ceiling and stands
    beyond the booth's extent. At the right pose most of the live scan is
    outside the map's volume, as on rover-jetson at the booth."""
    room = _room(rng)
    booth = room[room[:, 2] < 2.7]
    hall = [_plane(rng, (-12, -10, 8.0), (34, 0, 0), (0, 26, 0), 20)]
    for lo, hi in (((-9, -6, 0), (-3, 12, 2.5)), ((14, -6, 0), (20, 12, 2.5)), ((-6, -9, 0), (16, -4, 3.0))):
        hall.append(_box(rng, lo, hi, 60))
    return booth, np.concatenate([booth] + hall)


@pytest.fixture(scope="module")
def booth_hall():
    rng = np.random.default_rng(21)
    booth, world = _booth_in_a_hall(rng)
    return world, cl.build_map(booth)


def _hall_scan(rng, world, truth):
    return cl.prepare_scan(_scan_at(rng, world, truth, max_range=20.0, n=12000))


def test_beyond_map_is_the_hall_not_the_booth(booth_hall):
    world, cmap = booth_hall
    rel = world[:, 2] - cmap.floor_z
    out = cl.beyond_map(cmap, world)
    booth_xy = np.all((world[:, :2] > 0.05) & (world[:, :2] < (9.95, 5.95)), axis=1)
    assert not np.any(out[booth_xy & (rel < 2.7)])
    assert np.all(out[rel > 7.0])                       # the hall ceiling
    assert np.mean(out[(world[:, 0] < -3.5) | (world[:, 0] > 14.5)]) > 0.99   # the stands


def test_locate_and_track_in_a_hall_judge_only_what_the_map_can_hold(booth_hall):
    """Most of the scan is the hall: judged over every point the fit can never
    reach MIN_FIT, and nothing is ever accepted (what happened on the robot)."""
    world, cmap = booth_hall
    rng = np.random.default_rng(22)
    truth = (5.0, 4.0, math.radians(-30.0))
    scan = _hall_scan(rng, world, truth)
    placed = cl.apply(scan, (truth[0], truth[1], LIDAR_Z, truth[2]))
    assert np.mean(cl.beyond_map(cmap, placed)) > 0.5
    res = cl.locate(cmap, scan, hint_xy=(6.0, 3.0), radius_m=2.5)
    assert res.accepted, (res.reason, res.fit, res.matched_points, res.rival_ratio)
    assert _err(res.pose, truth)[0] < 0.05 and _err(res.pose, truth)[1] < 1.0
    pred = (truth[0] + 0.12, truth[1] - 0.08, LIDAR_Z, truth[2] + math.radians(2.0))
    tr = cl.track(cmap, scan, pred)
    assert tr.accepted, (tr.reason, tr.fit, tr.matched_points)
    assert _err(tr.pose, truth)[0] < 0.03


def test_a_pose_that_pushes_the_scan_off_the_map_is_refused(booth_hall):
    """Leaving the hall out of the judgement must not let a pose win by
    putting the scan where the map has nothing: MIN_MATCHED still applies."""
    world, cmap = booth_hall
    rng = np.random.default_rng(23)
    scan = _hall_scan(rng, world, (5.0, 4.0, 0.0))
    for pose in ((-6.0, 3.0, LIDAR_Z, 0.0), (5.0, 20.0, LIDAR_Z, 1.0)):
        _, fit, n, share, seen, _sf = cl.judge_points(cmap, scan, pose)
        assert n < cl.MIN_MATCHED, (pose, fit, n, seen)


def test_a_saved_map_loads_back_and_matches_the_same(room, tmp_path):
    surfaces, cmap = room
    path = tmp_path / "map.npz"
    cl.save_map(cmap, path)
    back = cl.load_map(path)
    assert np.array_equal(back.near, cmap.near) and back.floor_z == cmap.floor_z
    rng = np.random.default_rng(42)
    truth = (5.0, 4.5, 1.0)
    scan = cl.prepare_scan(_scan_at(rng, surfaces, truth))
    pred = (truth[0] + 0.1, truth[1] - 0.1, LIDAR_Z, truth[2])
    assert cl.track(back, scan, pred).pose == cl.track(cmap, scan, pred).pose


# --- bag decoding --------------------------------------------------------------------------


def _custom_msg(points, frame_id=b"livox_frame"):
    head = struct.pack("<iI", 100, 5) + struct.pack("<I", len(frame_id) + 1) + frame_id + b"\0"
    body = bytearray(head)
    while len(body) % 8:
        body += b"\0"
    body += struct.pack("<Q", 123456789) + struct.pack("<I", len(points)) + b"\x01\0\0\0"
    body += struct.pack("<I", len(points))
    for k, (x, y, z) in enumerate(points):
        body += struct.pack("<Ifff", 1000 * k, x, y, z) + bytes([7, 16, 2])
        if k < len(points) - 1:
            body += b"\0"
    return b"\x00\x01\x00\x00" + bytes(body)


def test_custom_msg_decoder_reads_the_cdr_layout():
    import bag_io

    pts = [(1.0, 2.0, 3.0), (-1.5, 0.25, -0.5), (4.0, -4.0, 0.0)]
    stamp, timebase, xyz, tag, off = bag_io.decode_custom_msg(_custom_msg(pts))
    assert stamp == 100 * 1_000_000_000 + 5 and timebase == 123456789
    assert np.allclose(xyz, pts)
    assert list(tag) == [16, 16, 16] and list(off) == [0, 1000, 2000]


# --- recorded survey (skipped without the data) --------------------------------------------

CACHE = os.environ.get("ROVERHUB_LOCALISER_CACHE")
MAP = os.environ.get("ROVERHUB_LOCALISER_MAP")
LEVEL_AB = (0.08169994, 0.0047999955)   # office survey 2 (room_20261109_1810), from its track


@pytest.mark.skipif(not (CACHE and MAP and Path(CACHE).exists() and Path(MAP).exists()),
                    reason="recorded survey not available (set ROVERHUB_LOCALISER_CACHE and _MAP)")
def test_recorded_office_frames_locate_and_track():
    import evaluate as ev
    from bag_io import Recording

    rec = Recording(Path(CACHE))
    ref = ev.Reference(rec, ev.level_matrix(*LEVEL_AB))
    cmap = cl.build_map(ev.read_pcd_xyz(Path(MAP)))
    for i in (50, 300, 700):
        t = rec.stamps[i] + 0.05
        gt, _ = ref.at(t)
        scan = cl.prepare_scan(rec.frame(i), ev.imu_tilt(rec, t))
        res = cl.locate(cmap, scan, hint_xy=(gt[0] + 1.0, gt[1] - 1.0))
        assert res.accepted and ev.err(res.pose, gt)[0] < 0.15
        tr = cl.track(cmap, scan, (gt[0] + 0.2, gt[1] - 0.1, gt[2], gt[3] + 0.05))
        assert tr.accepted and ev.err(tr.pose, gt)[0] < 0.1


# --- off the map's floor: a landing 2 m up (2026-12-12) ------------------------------------
# On the 2026-12-11 stairs recording the robot was declared lost on the landing
# at fit 0.99, and the whole-map re-locate then put it on the floor below. The
# world here: a 4.5 m tall hall whose east part (x 6-10) is a landing slab 2 m
# up, with a desk-height box and a cabinet on it. A Mid-360 sees at most 7 deg
# below level, so from the landing it sees almost nothing of the floor below.

LANDING_Z = 2.0


def _hall_with_landing(rng):
    w, d, h = 10.0, 6.0, 4.5
    parts = [
        _plane(rng, (0, 0, 0), (6.0, 0, 0), (0, d, 0)),                       # floor, west
        _plane(rng, (6.0, 0, LANDING_Z), (4.0, 0, 0), (0, d, 0)),              # the landing
        _plane(rng, (6.0, 0, 0), (0, d, 0), (0, 0, LANDING_Z)),                # its front face
        _plane(rng, (0, 0, h), (w, 0, 0), (0, d, 0), 150),                     # roof
        _plane(rng, (0, 0, 0), (w, 0, 0), (0, 0, h)), _plane(rng, (0, d, 0), (w, 0, 0), (0, 0, h)),
        _plane(rng, (0, 0, 0), (0, d, 0), (0, 0, h)), _plane(rng, (w, 0, 0), (0, d, 0), (0, 0, h)),
        _box(rng, (7.0, 4.5, LANDING_Z), (8.5, 5.5, LANDING_Z + 0.75)),          # a desk on it
        _box(rng, (9.0, 0.3, LANDING_Z), (9.7, 2.0, LANDING_Z + 1.9)),           # a cabinet on it
        _box(rng, (1.0, 1.0, 0), (2.0, 2.5, 1.2)),                              # a shelf below
    ]
    return np.concatenate(parts)


def _seen_from(rng, surfaces, pose, lidar_z, n=6000, down_deg=7.0):
    """_scan_at for a lidar `lidar_z` up, with the Mid-360's field of view
    (nothing more than `down_deg` below level) and no occlusion."""
    x, y, yaw = pose
    p = surfaces - np.array([x, y, lidar_z])
    r = np.linalg.norm(p, axis=1)
    p = p[(r < 12.0) & (p[:, 2] >= -np.tan(np.radians(down_deg)) * np.hypot(p[:, 0], p[:, 1]))]
    p = p @ cl.rot_z(yaw) + rng.normal(0, 0.01, p.shape)
    if len(p) > n:
        p = p[rng.choice(len(p), n, replace=False)]
    return p


@pytest.fixture(scope="module")
def landing_hall():
    rng = np.random.default_rng(12)
    surfaces = _hall_with_landing(rng)
    return surfaces, cl.build_map(surfaces, floor_z=0.0)


def test_ground_under_is_the_floor_until_the_lidar_climbs():
    cmap = type("M", (), {"floor_z": -0.2})()
    assert cl.ground_under(cmap, None) == -0.2
    assert cl.ground_under(cmap, -0.2 + 0.6) == -0.2          # a tall lidar on the floor
    assert not cl.elevated(cmap, -0.2 + 0.6)
    on_landing = cl.ground_under(cmap, -0.2 + 2.0 + 0.45)
    assert 1.4 < on_landing - (-0.2) < 2.0
    assert cl.elevated(cmap, -0.2 + 2.0 + 0.45)


def test_a_robot_on_a_landing_is_judged_against_what_stands_beside_it(landing_hall):
    surfaces, cmap = landing_hall
    rng = np.random.default_rng(3)
    truth = (8.0, 3.0, math.radians(200.0))
    lz = LANDING_Z + 0.45
    scan = cl.prepare_scan(_seen_from(rng, surfaces, truth, lz))
    *_, sfit = cl.judge_points(cmap, scan, (truth[0], truth[1], lz, truth[2]))
    assert sfit >= 0.9, sfit
    pred = (truth[0] + 0.15, truth[1] - 0.1, lz + 0.1, truth[2] + math.radians(3.0))
    tr = cl.track(cmap, scan, pred)
    assert tr.accepted, (tr.reason, tr.fit)
    # Height is weak here (the lidar barely sees the floor it stands on; the
    # 2026-12-11 recording read 2.1-2.3 m on a ~2.4 m landing too): xy is what
    # Nav2 uses, and the height only has to stay on the right storey.
    assert _err(tr.pose, truth)[0] < 0.08 and abs(tr.pose[2] - lz) < 0.4


def test_a_re_locate_on_a_landing_keeps_its_height(landing_hall):
    surfaces, cmap = landing_hall
    rng = np.random.default_rng(4)
    truth = (7.6, 2.4, math.radians(170.0))
    lz = LANDING_Z + 0.45
    scan = cl.prepare_scan(_seen_from(rng, surfaces, truth, lz))
    res = cl.locate(cmap, scan, hint_xy=(truth[0] + 0.5, truth[1]), radius_m=2.0, z_hint=lz)
    assert res.accepted, (res.reason, res.fit)
    assert _err(res.pose, truth)[0] < 0.1 and abs(res.pose[2] - lz) < 0.3


def test_a_stairwell_column_keeps_the_neighbouring_floor_inside_the_map():
    """2026-12-12: a floor's map holds the floor above inside its stairwell
    (floor_clouds.stairwell_extension). Those points are in the map's volume
    there, and only there."""
    tall = np.array([[0.0, 0.0, 2.0, 2.0, -0.3, 8.0]])
    pts = np.array([[1.0, 1.0, 6.0], [5.0, 5.0, 6.0], [1.0, 1.0, 9.0], [5.0, 5.0, 1.0]])
    assert cl.in_volume(pts, 0.0, tall).tolist() == [True, False, False, True]
    assert cl.in_volume(pts, 0.0).tolist() == [False, False, False, True]
    cmap = cl.build_map(np.vstack([_room(np.random.default_rng(1)), pts[:1]]), floor_z=0.0, tall=tall)
    assert cmap.tall.shape == (1, 6)
    assert cl.beyond_map(cmap, pts).tolist() == [False, True, True, False]
