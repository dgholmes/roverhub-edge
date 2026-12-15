"""survey_map.py: the live survey map, on synthetic Mid-360 scans of a room.

The scans are cast like the real sensor's: rays at random azimuth and at
elevations -7..+52 deg in the sensor's own frame, the sensor pitched 5 deg
nose-down (the backpack mount) and 0.45 m above the floor (walking height,
2026-11-11), into a room 10 x 8 m with a 2.6 m ceiling and a box. And, as
FAST-LIO2 publishes them, in its world frame: the sensor's frame at the start,
which is NOT level. Nothing here needs ROS.
"""
import base64
import json
import math
import time

import numpy as np
import pytest

import survey_map as sm
from shared.schemas import survey as schema

ROOM = (-5.0, 5.0, -4.0, 4.0, 0.0, 2.6)   # xmin xmax ymin ymax floor ceiling
BOX = (1.7, 2.3, 0.7, 1.3, 0.0, 0.4)      # a 0.6 m box, 0.4 m high
PITCH_DEG = 5.0
HEIGHT_M = 0.45


def _rot_y(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def _rot_z(rad):
    return np.array([[math.cos(rad), -math.sin(rad), 0], [math.sin(rad), math.cos(rad), 0], [0, 0, 1]])


TILT = _rot_y(PITCH_DEG)   # sensor -> level, nose down for a positive pitch about y


def _cast(origin, dirs, boxes=(BOX,)):
    """Nearest hit of each ray in the room (walls, floor, ceiling) or a box."""
    xmin, xmax, ymin, ymax, zmin, zmax = ROOM
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.full(len(dirs), np.inf)
        for axis, lo, hi in ((0, xmin, xmax), (1, ymin, ymax), (2, zmin, zmax)):
            d = dirs[:, axis]
            for plane in (lo, hi):
                tt = (plane - origin[axis]) / d
                t = np.where((tt > 1e-6) & (tt < t), tt, t)
        for b in boxes:
            lo = np.array([b[0], b[2], b[4]])
            hi = np.array([b[1], b[3], b[5]])
            t1 = (lo - origin) / dirs
            t2 = (hi - origin) / dirs
            tnear = np.nanmax(np.minimum(t1, t2), axis=1)
            tfar = np.nanmin(np.maximum(t1, t2), axis=1)
            hit = (tnear <= tfar) & (tnear > 1e-6)
            t = np.where(hit & (tnear < t), tnear, t)
    return origin + dirs * t[:, None]


def scan(x, y, yaw=0.0, n=20000, seed=0, offset=(0.0, 0.0), boxes=(BOX,)):
    """One registered scan in FAST-LIO2's unlevelled world frame, and the
    sensor's position in that frame. `offset` shifts the world under the scan
    (drift: where FAST-LIO2 thinks it is, versus where it is)."""
    rng = np.random.default_rng(seed)
    az = rng.uniform(-math.pi, math.pi, n)
    el = np.radians(rng.uniform(-7.0, 52.0, n))
    d_sensor = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)
    d_level = d_sensor @ (_rot_z(yaw) @ TILT).T
    origin = np.array([x, y, HEIGHT_M])
    pts = _cast(origin, d_level, boxes)
    pts += rng.normal(0, 0.01, pts.shape)
    pts[:, 0] += offset[0]
    pts[:, 1] += offset[1]
    world = (pts - np.array([0.0, 0.0, HEIGHT_M])) @ TILT   # level -> the start's sensor frame
    sensor = (origin + [offset[0], offset[1], 0] - np.array([0.0, 0.0, HEIGHT_M])) @ TILT
    return world.astype(np.float32), sensor


def accel_at_start():
    """A still accelerometer in the start's sensor frame: +g up."""
    return TILT.T @ np.array([0.0, 0.0, 9.81])


def _cell(survey, img, left, top, x, y):
    res = survey.grid.res
    col = int((x - left) / res)
    row = int((top - y) / res)
    return int(img[row, col])


def _built(path=((0.0, 0.0),), start=0.0, step_s=0.5):
    s = sm.SurveyMap()
    s.set_level(accel_at_start())
    now = start
    for i, (x, y) in enumerate(path):
        pts, sensor = scan(x, y, seed=i)
        s.integrate(pts, sensor, now)
        now += step_s
    return s, now


# ---- levelling -----------------------------------------------------------------

def test_levelling_turns_the_measured_up_into_z_and_keeps_yaw():
    r = sm.level_rotation(accel_at_start())
    up = r @ (accel_at_start() / 9.81)
    assert np.allclose(up, [0, 0, 1], atol=1e-9)
    # forward stays forward (no yaw added)
    fwd = r @ (TILT.T @ np.array([1.0, 0, 0]))
    assert abs(math.atan2(fwd[1], fwd[0])) < 1e-9
    assert np.allclose(sm.level_rotation([0, 0, 0]), np.eye(3))
    assert np.allclose(sm.level_rotation([0, 0, -9.8]) @ [0, 0, -1], [0, 0, 1])


def test_the_floor_height_is_measured_from_the_scan():
    s, _ = _built()
    assert s.floor.measured
    assert s.floor.height_m == pytest.approx(HEIGHT_M, abs=0.04)


# ---- the map ---------------------------------------------------------------------

def test_walls_box_and_floor_land_where_they_are():
    s, _ = _built()
    img, left, top = s.grid.image()
    assert _cell(s, img, left, top, 4.95, 0.0) == sm.OCCUPIED      # a wall
    assert _cell(s, img, left, top, 2.0, 0.75) == sm.OCCUPIED      # the box's near face
    assert _cell(s, img, left, top, 1.0, -1.0) == sm.OPEN          # floor
    assert _cell(s, img, left, top, 0.0, 0.0) == sm.OPEN           # where the robot stands
    assert _cell(s, img, left, top, 2.0, 1.25) in (sm.UNSEEN, sm.OCCUPIED)  # behind the box face


def test_a_flat_floor_never_reads_occupied_despite_the_tilt():
    # The 5 deg pitch is 0.7 m of height over 8 m: unlevelled, the far floor
    # would sit inside the band. Levelled, nothing on the open floor is occupied.
    s = sm.SurveyMap()
    s.set_level(accel_at_start())
    pts, sensor = scan(0.0, 0.0, boxes=())
    s.integrate(pts, sensor, 0.0)
    img, left, top = s.grid.image()
    res = s.grid.res
    inner = 0
    for x in np.arange(-4.4, 4.4, 0.3):
        for y in np.arange(-3.4, 3.4, 0.3):
            v = _cell(s, img, left, top, x, y)
            inner += v == sm.OCCUPIED
    assert inner == 0
    assert res == sm.RESOLUTION_M


def test_unlevelled_the_same_scan_would_put_obstacles_on_the_floor():
    s = sm.SurveyMap()    # never levelled: the frame is used as it is
    pts, sensor = scan(0.0, 0.0, boxes=())
    s.integrate(pts, sensor, 0.0)
    img, left, top = s.grid.image()
    occupied_inside = sum(
        _cell(s, img, left, top, x, y) == sm.OCCUPIED
        for x in np.arange(-4.4, 4.4, 0.3) for y in np.arange(-3.4, 3.4, 0.3))
    assert occupied_inside > 0


def test_someone_walking_past_is_wiped_by_the_next_looks():
    s = sm.SurveyMap()
    s.set_level(accel_at_start())
    person = (2.5, 2.8, -2.2, -1.8, 0.0, 1.7)
    for i in range(2):
        pts, sensor = scan(0.0, 0.0, seed=i, boxes=(BOX, person))
        s.integrate(pts, sensor, i * 0.5)
    img, left, top = s.grid.image()
    assert _cell(s, img, left, top, 2.55, -2.0) == sm.OCCUPIED
    for i in range(2, 12):
        pts, sensor = scan(0.0, 0.0, seed=i)
        s.integrate(pts, sensor, i * 0.5)
    img, left, top = s.grid.image()
    assert _cell(s, img, left, top, 2.55, -2.0) == sm.OPEN


def test_the_grid_grows_as_the_robot_walks_out_of_it():
    s = sm.SurveyMap()
    s.set_level(accel_at_start())
    before = s.grid.shape
    s.grid.ensure(-40.0, 5.0, -3.0, 3.0)
    assert s.grid.shape[1] > before[1]
    assert s.grid.origin_x <= -40.0
    # capped
    small = sm.SurveyGrid(max_cells=500)
    small.ensure(-1000.0, 1000.0, -1000.0, 1000.0)
    assert max(small.shape) <= 500


# ---- past the cell limit the grid coarsens (COEX, 2026-12-15) -------------------

def test_past_the_cell_limit_the_grid_coarsens_instead_of_stopping():
    g = sm.SurveyGrid(max_cells=500)          # 50 m a side at 0.1 m
    g.ensure(-60.0, 60.0, -5.0, 5.0)          # a 120 m walk
    assert max(g.shape) <= 500
    assert g.res > sm.RESOLUTION_M
    assert math.log2(g.res / sm.RESOLUTION_M) == pytest.approx(round(math.log2(g.res / sm.RESOLUTION_M)))
    ny, nx = g.shape
    assert g.origin_x <= -60.0 and g.origin_x + nx * g.res >= 60.0
    # the origin stays a whole number of cells from (0, 0)
    assert g.origin_x / g.res == pytest.approx(round(g.origin_x / g.res))
    assert g.origin_y / g.res == pytest.approx(round(g.origin_y / g.res))


def test_coarsening_stops_at_the_coarsest_resolution_and_then_caps():
    g = sm.SurveyGrid(max_cells=100)
    g.ensure(-5000.0, 5000.0, -1.0, 1.0)
    assert g.res == pytest.approx(sm.MAX_COARSE_RESOLUTION_M)
    assert max(g.shape) <= 100


def test_coarsening_keeps_walls_open_floor_and_what_was_never_seen():
    g = sm.SurveyGrid(max_cells=4000)
    wall_x, wall_y = 3.05, 1.05
    open_x, open_y = -2.05, -1.05
    ix, iy, _ = g.cell_of(np.array([wall_x]), np.array([wall_y]))
    ox, oy, _ = g.cell_of(np.array([open_x]), np.array([open_y]))
    nx = g.shape[1]
    for _ in range(5):
        g.add(iy * nx + ix, oy * nx + ox)
    # a person's trace: one hit, then looked through
    px, py, _ = g.cell_of(np.array([-2.15]), np.array([-1.05]))
    g.add(py * nx + px, np.array([], dtype=np.int64))
    seen_before = np.count_nonzero(g.seen_mask())

    g.coarsen()
    assert g.res == pytest.approx(0.2)

    def at(x, y):
        cx, cy, inside = g.cell_of(np.array([x]), np.array([y]))
        assert inside.all()
        return int(cy[0]), int(cx[0])

    assert g.occupied_mask()[at(wall_x, wall_y)]
    assert g.seen_mask()[at(open_x, open_y)] and not g.occupied_mask()[at(open_x, open_y)]
    assert not g.seen_mask()[at(10.0, 10.0)]
    assert 0 < np.count_nonzero(g.seen_mask()) <= seen_before


def test_a_survey_that_outgrows_its_grid_still_draws_the_room_and_judges_drift():
    s = sm.SurveyMap(max_cells=200)           # 20 m at 0.1 m: the first scan outgrows it
    s.set_level(accel_at_start())
    now = 0.0
    for i in range(13):
        pts, sensor = scan(-3.0 + i * 0.5, 0.0, seed=i)
        s.integrate(pts, sensor, now)
        now += 0.5
    assert s.grid.res > sm.RESOLUTION_M
    payload = s.map_payload()
    frame = schema.SurveyMapFrame(robot_id="r", site_id="s", survey_id="v", seq=0,
                                  captured_at="t", **payload)
    img = sm.decode_grey_png(base64.b64decode(frame.cells_png_b64))
    col = int((4.95 - frame.origin_x_m) / frame.resolution_m)
    row = int((frame.origin_y_m - 0.0) / frame.resolution_m)
    assert img[row, col] == sm.OCCUPIED
    now += sm.OLD_GAP_S + 1.0
    _loop(s, now)
    assert s.drift == "good"


def test_scans_waiting_to_settle_land_in_the_right_place_after_a_coarsening():
    s, now = _built(path=[(-3.0 + i * 0.5, 0.0) for i in range(13)])
    assert s._pending
    s.grid.coarsen()
    now += sm.OLD_GAP_S + 1.0
    now, agreements = _loop(s, now)
    judged = [a for a in agreements if a is not None]
    assert judged and min(judged) > 0.8
    assert s.drift == "good"
    # and half a metre off still reads as drift at the coarser cells
    s2, now2 = _built(path=[(-3.0 + i * 0.5, 0.0) for i in range(13)])
    s2.grid.coarsen()
    now2 += sm.OLD_GAP_S + 1.0
    _loop(s2, now2, offset=(0.6, 0.5))
    assert s2.drift in ("watch", "bad")


# ---- what goes out ---------------------------------------------------------------

def test_the_map_payload_is_a_valid_survey_map_frame_and_decodes():
    s, _ = _built(path=[(0.0, 0.0), (1.0, 0.0), (2.0, -1.0)])
    for x, y in [(0.0, 0.0), (1.0, 0.0), (2.0, -1.0)]:
        s.note_pose((x, y, 0.0), (0.0, 0.0, 0.0, 1.0))
    payload = s.map_payload()
    frame = schema.SurveyMapFrame(robot_id="r", site_id="s", survey_id="v", seq=0,
                                  captured_at="2026-11-16T00:00:00+00:00", **payload)
    img = sm.decode_grey_png(base64.b64decode(frame.cells_png_b64))
    assert img.shape == (frame.height, frame.width)
    assert set(np.unique(img)) <= {sm.UNSEEN, sm.OPEN, sm.OCCUPIED}
    # the image's top-left corner is (origin_x, origin_y): the console's worldToCell
    col = (4.95 - frame.origin_x_m) / frame.resolution_m
    row = (frame.origin_y_m - 0.0) / frame.resolution_m
    assert img[int(row), int(col)] == sm.OCCUPIED
    assert frame.pose is not None and frame.path[0] == (0.0, 0.0)
    assert len(base64.b64encode(sm.encode_grey_png(img))) < 100_000


def test_an_empty_map_is_one_unseen_cell():
    payload = sm.SurveyMap().map_payload()
    assert (payload["width"], payload["height"]) == (1, 1)
    assert payload["pose"] is None and payload["path"] == []
    schema.SurveyMapFrame(robot_id="r", site_id="s", survey_id="v", seq=0, captured_at="t", **payload)


def test_a_map_too_big_for_the_png_limit_is_sent_coarser(monkeypatch):
    s, _ = _built()
    monkeypatch.setattr(sm, "MAX_PNG_B64", 300)
    payload = s.map_payload()
    assert payload["resolution_m"] > sm.RESOLUTION_M
    assert len(payload["cells_png_b64"]) <= 300 or payload["resolution_m"] * 2 > 1.0


def test_the_limits_match_the_schema():
    assert sm.MAX_CELLS_PER_SIDE == schema.MAX_SURVEY_MAP_CELLS_PER_SIDE
    assert sm.MAX_PNG_B64 == schema.MAX_SURVEY_MAP_PNG_B64
    assert sm.MAX_PATH_POINTS == schema.MAX_SURVEY_PATH_POINTS


def test_stats_payload_and_coverage():
    s, _ = _built()
    stats = s.stats_payload(10.0, None)
    assert stats["drift"] == "unknown"
    # the room is 80 m2; one look from the middle sees most of the floor
    assert 30.0 < stats["covered_m2"] < 80.0
    assert stats["lidar_hz"] == 10.0 and stats["odometry_hz"] is None
    assert stats["levelled"] is True


def test_the_path_is_thinned_and_measured():
    s = sm.SurveyMap()
    s.set_level([0, 0, 9.81])
    for i in range(2001):
        s.note_pose((i * 0.1, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    assert s.path_length_m == pytest.approx(200.0, abs=0.01)
    thin = sm.thin_path(s.path)
    assert thin[0] == (0.0, 0.0) and thin[-1][0] == pytest.approx(200.0)
    assert len(thin) == 2           # a straight line is two points
    zigzag = [(i * 0.1, (i % 2) * 0.5) for i in range(5000)]
    assert len(sm.thin_path(zigzag)) <= sm.MAX_PATH_POINTS


def test_cloud_fields_are_read_whatever_else_a_point_carries():
    # FAST-LIO2's PointXYZINormal: x y z intensity nx ny nz curvature, 32 bytes
    pts = np.array([[1, 2, 3], [4, 5, 6]], dtype=np.float32)
    rec = np.zeros((2, 8), dtype=np.float32)
    rec[:, :3] = pts
    fields = [{"name": n, "offset": 4 * i, "datatype": 7} for i, n in
              enumerate(["x", "y", "z", "intensity", "normal_x", "normal_y", "normal_z", "curvature"])]
    out = sm.xyz_from_cloud(fields, rec.tobytes(), 32, 2)
    assert np.allclose(out, pts)
    with pytest.raises(ValueError):
        sm.xyz_from_cloud([{"name": "x", "offset": 0, "datatype": 7}], rec.tobytes(), 32, 2)


def test_rate_counter():
    r = sm.RateCounter(window_s=5.0)
    assert r.rate(0.0) is None
    for i in range(50):
        r.tick(i * 0.1)
    assert r.rate(5.0) == pytest.approx(10.0, abs=0.3)
    assert r.rate(100.0) == 0.0


# ---- drift -----------------------------------------------------------------------

def _loop(s, now, offset=(0.0, 0.0), n=12, seed0=100):
    agreements = []
    for i in range(n):
        x = -3.0 + 6.0 * i / (n - 1)
        pts, sensor = scan(x, 0.5, seed=seed0 + i, offset=offset)
        agreements.append(s.integrate(pts, sensor, now))
        now += 0.5
    return now, agreements


def test_drift_is_unknown_until_old_ground_is_seen_again():
    s, now = _built(path=[(0.0, 0.0)] * 4)
    assert s.drift == "unknown"


def test_coming_back_to_a_mapped_room_without_drift_reads_good():
    s, now = _built(path=[(-3.0 + i * 0.5, 0.0) for i in range(13)])
    now += sm.OLD_GAP_S + 1.0
    now, agreements = _loop(s, now)
    judged = [a for a in agreements if a is not None]
    assert len(judged) >= sm.DRIFT_MIN_JUDGEMENTS
    assert min(judged) > 0.8
    assert s.drift == "good"


def test_coming_back_half_a_metre_off_reads_bad():
    s, now = _built(path=[(-3.0 + i * 0.5, 0.0) for i in range(13)])
    now += sm.OLD_GAP_S + 1.0
    now, agreements = _loop(s, now, offset=(0.5, 0.4))
    assert s.drift == "bad", [round(a, 2) for a in agreements if a is not None]


def test_a_tenth_of_a_metre_is_still_good_and_a_fifth_is_not():
    # On these thin synthetic walls the share falls from ~1.0 at 0.15 m to
    # ~0.5 at 0.2 m (diagonally) and ~0.05 at 0.3 m. A real survey's walls are
    # thicker, so the real tolerance is wider: the thresholds are first
    # guesses until a recorded survey checks them (module docstring).
    for offset, expect in (((0.1, 0.1), ("good",)), ((0.2, 0.2), ("watch", "bad"))):
        s, now = _built(path=[(-3.0 + i * 0.5, 0.0) for i in range(13)])
        now += sm.OLD_GAP_S + 1.0
        now, agreements = _loop(s, now, offset=offset)
        assert s.drift in expect, (offset, [round(a, 2) for a in agreements if a is not None])


# ---- cost ------------------------------------------------------------------------

def test_cost_of_one_scan(capsys):
    """Not a gate: prints what one processed scan and one map frame cost on
    this machine, for the report. At PROCESS_HZ (2) a scan's cost is the share
    of a core it takes; the Jetson's cores are roughly 3-5x slower."""
    s, now = _built(path=[(-3.0 + i * 0.5, 0.0) for i in range(6)])
    pts, sensor = scan(0.5, 0.5, seed=999)
    t0 = time.perf_counter()
    for _ in range(10):
        s.integrate(pts, sensor, now)
    per_scan = (time.perf_counter() - t0) / 10
    t0 = time.perf_counter()
    for _ in range(5):
        s.map_payload()
    per_map = (time.perf_counter() - t0) / 5
    with capsys.disabled():
        print(f"\nsurvey_map: {len(pts)} points per scan: {per_scan * 1000:.1f} ms/scan, "
              f"{per_map * 1000:.1f} ms/map frame ({s.grid.shape[1]}x{s.grid.shape[0]} cells)")
    assert per_scan < 1.0


# ---- the rebuild's preview (0.0.53) ------------------------------------------------

def test_the_live_survey_keeps_its_rates_and_the_rebuild_runs_cheaper():
    live = sm.child_settings([])
    assert (live.process_hz, live.map_every_s, live.odometry_deep_queue, live.rebuild) == \
        (sm.PROCESS_HZ, sm.MAP_EVERY_S, False, False)
    rebuild = sm.child_settings(["--rebuild"])
    assert rebuild.rebuild and rebuild.odometry_deep_queue and rebuild.level_wait_from_first_message
    assert rebuild.process_hz < live.process_hz and rebuild.map_every_s > live.map_every_s
    with pytest.raises(SystemExit):
        sm.child_settings(["--nonsense"])


def test_stats_carry_the_running_odometry_count():
    s, _ = _built()
    assert s.stats_payload(10.0, 10.0)["odometry_count"] == 0
    assert s.stats_payload(10.0, 10.0, 35145)["odometry_count"] == 35145


def _big_survey(width_m=120.0, height_m=100.0, seed=0):
    """A grid the size of a long survey's (1200 x 1000 cells), filled like an
    office: open floor, walls every few metres, unseen beyond, some clutter --
    so the PNG costs what a real one would."""
    s = sm.SurveyMap()
    s.set_level([0, 0, 9.81])
    g = s.grid
    g.ensure(-width_m / 2, width_m / 2, -height_m / 2, height_m / 2)
    ny, nx = g.shape
    rng = np.random.default_rng(seed)
    seen = np.zeros((ny, nx), dtype=bool)
    seen[ny // 10: ny - ny // 10, nx // 10: nx - nx // 10] = True
    g.frees[seen] = 20
    walls = np.zeros((ny, nx), dtype=bool)
    walls[::60, :] = True
    walls[:, ::45] = True
    walls |= rng.random((ny, nx)) < 0.01
    walls &= seen
    g.hits[walls] = 30
    s.path = [(float(x), 0.0) for x in np.linspace(-40, 40, 900)]
    return s


def test_cost_of_the_rebuild_preview(capsys):
    """Not a gate: what survey_map.py --rebuild costs on this machine, for the
    report -- one processed scan every 1 / REBUILD_PROCESS_HZ s, plus one map
    line (the whole grid as a PNG) every REBUILD_MAP_EVERY_S, on a grid the
    size of a 60-min survey's. The Jetson's cores are roughly 3-5x slower.
    Not counted here: ROS receiving the dense /cloud_registered (every message
    is delivered, only the newest is read) -- that is measured on the device."""
    s = _big_survey()
    pts, sensor = scan(0.5, 0.5, seed=7)
    s.integrate(pts, sensor, 0.0)
    t0 = time.perf_counter()
    for i in range(10):
        s.integrate(pts, sensor, float(i))
    per_scan = (time.perf_counter() - t0) / 10
    t0 = time.perf_counter()
    for _ in range(3):
        payload = s.map_payload()
    per_map = (time.perf_counter() - t0) / 3
    live = per_scan * sm.PROCESS_HZ + per_map / sm.MAP_EVERY_S
    rebuild = per_scan * sm.REBUILD_PROCESS_HZ + per_map / sm.REBUILD_MAP_EVERY_S
    with capsys.disabled():
        print(f"\nsurvey_map on a {s.grid.shape[1]}x{s.grid.shape[0]} grid: {per_scan * 1000:.1f} ms/scan, "
              f"{per_map * 1000:.1f} ms/map line ({len(payload['cells_png_b64']) / 1000:.0f} kB b64); "
              f"share of one core: live {live:.1%}, rebuild preview {rebuild:.1%}")
    assert rebuild < live


# ---- the survey's live health (0.0.56, survey_health.py) ---------------------------

def test_the_live_survey_checks_its_health_and_the_rebuild_preview_does_not():
    assert sm.child_settings([]).health is True
    assert sm.child_settings(["--rebuild"]).health is False


def test_the_lidar_clock_is_mapped_onto_arrival_by_the_imu():
    clock = sm.LidarClock()
    assert clock.to_arrival(5.0) is None
    # The IMU's header stamps run 1000.25 s behind this host, give or take.
    for i in range(400):
        jitter = 0.002 if i % 7 else 0.05        # now and then a late one
        clock.note(arrival=1000.25 + i * 0.005 + jitter, header=i * 0.005)
    assert clock.to_arrival(10.0) == pytest.approx(1010.25 + 0.002, abs=0.005)


def test_a_pose_that_is_not_a_number_is_not_drawn():
    assert sm.finite_pose(((1.0, 2.0, 0.3), (0.0, 0.0, 0.0, 1.0)))
    assert not sm.finite_pose(((float("nan"), 2.0, 0.3), (0.0, 0.0, 0.0, 1.0)))
    assert not sm.finite_pose(((1.0, 2.0, 0.3), (0.0, float("inf"), 0.0, 1.0)))


def test_health_stats_ride_on_the_stats_line_and_validate():
    import survey_health as sh
    monitor = sh.SurveyHealthMonitor(origin=100.0)
    extra = sm.health_stats(monitor, now=103.5, started=100.0)
    assert extra["health_clock_s"] == pytest.approx(3.5)
    assert extra["health"]["level"] == "unknown"
    json.dumps(extra, allow_nan=False)
    schema.SurveyHealth.model_validate(extra["health"])
    assert sm.health_stats(None, now=1.0, started=0.0) == {}
