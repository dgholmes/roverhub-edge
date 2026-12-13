"""stair_detector: synthetic lidar scans of flights up and down (2026-12-12).

Each scan is what a 360-degree lidar pitched 20 deg nose-down at 0.55 m sees
(tests/stair_synth.py): the floor at the robot's feet is out of view, treads
above the sensor are hidden, the far steps thin out.
"""
import math

import numpy as np
import pytest

import stair_detector as sd
from stair_synth import Flight, body_scan, down_flight_surfaces, flight_surfaces, floor, floor_around, person, wall


def _ang_deg(a, b):
    return abs(math.degrees(math.atan2(math.sin(a - b), math.cos(a - b))))


def _edge_err(det, flight):
    """(along, lateral) of the detected edge against the true first riser."""
    dx, dy = det.edge_xy[0] - flight.start_xy[0], det.edge_xy[1] - flight.start_xy[1]
    c, s = math.cos(flight.heading), math.sin(flight.heading)
    return dx * c + dy * s, -dx * s + dy * c


def _scan(f, *extra, **kw):
    return body_scan(flight_surfaces(f), floor_around(f), *extra, **kw)


@pytest.mark.parametrize("heading,start", [
    (0.0, (1.0, 0.0)),
    (0.6, (1.2, 0.3)),
    (-0.7, (1.4, -0.9)),
    (math.pi / 2, (0.4, 1.6)),        # to the left: the 360-degree sweep finds it
])
def test_finds_a_flight_ahead_at_any_heading(heading, start):
    f = Flight(start_xy=start, heading=heading)
    det = sd.detect_stairs(_scan(f), ground_z=0.0)
    assert det is not None and det.direction == "up"
    assert _ang_deg(det.heading_rad, heading) <= 2.0
    along, lat = _edge_err(det, f)
    assert abs(along) <= 0.05
    assert abs(lat) <= 0.12
    assert det.riser_m == pytest.approx(0.164, abs=0.01)
    assert det.tread_m == pytest.approx(0.28, abs=0.02)
    assert det.steps_seen >= 4
    assert 0.9 <= det.width_m <= 1.3
    assert det.confidence >= 0.6
    assert 25 <= det.pitch_deg <= 35


@pytest.mark.parametrize("riser,tread", [(0.12, 0.25), (0.20, 0.24), (0.15, 0.33), (0.13, 0.27)])
def test_measures_other_step_sizes(riser, tread):
    f = Flight(start_xy=(1.2, 0.0), heading=0.2, riser=riser, tread=tread, steps=10)
    det = sd.detect_stairs(_scan(f), ground_z=0.0)
    assert det is not None
    assert det.riser_m == pytest.approx(riser, abs=0.012)
    assert det.tread_m == pytest.approx(tread, abs=0.02)
    assert abs(_edge_err(det, f)[0]) <= 0.06


def test_noise_walls_and_a_person_do_not_move_it():
    f = Flight(start_xy=(1.3, 0.2), heading=0.3)
    clutter = [wall((-2, 3.0), (5, 3.0)), wall((-2, -2.5), (5, -2.5)), person((1.0, -1.0)), person((2.5, 1.9))]
    det = sd.detect_stairs(_scan(f, *clutter, noise=0.02, seed=3), ground_z=0.0)
    assert det is not None and det.direction == "up"
    assert _ang_deg(det.heading_rad, 0.3) <= 2.5
    assert abs(_edge_err(det, f)[0]) <= 0.06
    assert det.riser_m == pytest.approx(0.164, abs=0.012)


def test_no_stairs_no_detection():
    """A room: floor, walls, a person, a ramp (a smooth slope at a stair's
    pitch -- a soffit or a handrail looks like this too)."""
    rng = np.random.default_rng(0)
    u, v = np.meshgrid(np.arange(0, 2.5, 0.02), np.arange(-0.6, 0.6, 0.02))
    ramp = np.column_stack([1.5 + u.ravel(), v.ravel(), 0.55 * u.ravel()])
    room = [wall((-3, 3), (5, 3)), wall((5, -3), (5, 3)), person((2.0, -1.5)), ramp,
            np.column_stack([rng.uniform(-4, 4, 40000), rng.uniform(-4, 4, 40000), np.zeros(40000)])]
    assert sd.detect_stairs(body_scan(*room), ground_z=0.0) is None


def test_partial_view_and_sparse_tilted_scan():
    """Half the flight's width cut off by a wall and only 35 % of the returns
    (a single non-repetitive Mid-360S frame is this sparse)."""
    f = Flight(start_xy=(1.2, 0.0), heading=0.0, width=1.2)
    cut = wall((0.9, 0.05), (5.0, 0.05), z0=-0.1, z1=3.0)     # hides the left half beyond it
    det = sd.detect_stairs(_scan(f, cut, keep=0.35, seed=5), ground_z=0.0)
    assert det is not None
    assert _ang_deg(det.heading_rad, 0.0) <= 3.0
    assert abs(_edge_err(det, f)[0]) <= 0.06
    assert det.riser_m == pytest.approx(0.164, abs=0.015)


def test_ground_estimated_when_not_given():
    # 2 m out: the lidar's first floor return is ~1.2 m ahead, and the flight's
    # side walls hide the floor beyond them (the scan occludes since round 2)
    f = Flight(start_xy=(2.0, 0.0), heading=0.0, floor_z=-0.5)
    pts = body_scan(flight_surfaces(f), floor_around(f), sensor_xyz=(0.234, 0.0, 0.05))
    det = sd.detect_stairs(pts, ground_z=None)
    assert det is not None and det.ground_observed
    assert det.ground_z == pytest.approx(-0.5, abs=0.02)
    assert abs(_edge_err(det, f)[0]) <= 0.06


DOWN_LIDAR = dict(sensor_xyz=(0.234, 0.0, 0.567), sensor_pitch_deg=20.0)   # the X1 backpack, measured


def _down_err(det, edge, descent):
    c, s = math.cos(descent), math.sin(descent)
    dx, dy = det.edge_xy[0] - edge[0], det.edge_xy[1] - edge[1]
    return dx * c + dy * s, -dx * s + dy * c


@pytest.mark.parametrize("standoff,descent,lateral", [
    (1.5, 0.0, 0.0), (1.75, 0.4, 0.3), (2.0, 0.0, 0.0), (2.0, -0.4, -0.2), (2.5, 0.0, 0.0),
])
def test_down_flight_from_the_top_is_its_drop_edge(standoff, descent, lateral):
    """From the floor above, the tilted lidar's lowest ray (-27 deg) is
    shallower than the flight (29 deg): it passes over every tread, so the
    only thing to see is where the floor ends with nothing at floor level
    after it (the stairwell's bottom is metres away). From 1.5 m back the
    floor's end is in view, and the edge comes out to a few cm."""
    ex = standoff * math.cos(descent) - lateral * math.sin(descent)
    ey = standoff * math.sin(descent) + lateral * math.cos(descent)
    pts = body_scan(down_flight_surfaces((ex, ey), descent, riser=0.164, tread=0.30, steps=12), **DOWN_LIDAR)
    det = sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.234, 0.0))
    assert det is not None and det.direction == "down"
    assert _ang_deg(det.heading_rad, descent + math.pi) <= 2.0     # ascent points back at the robot
    along, lat = _down_err(det, (ex, ey), descent)
    assert abs(along) <= 0.04
    assert abs(lat) <= 0.25                                         # the outer ends of the edge may be hidden
    assert 0.45 <= det.width_m <= 1.25                              # a lower bound: the ends are hidden
    assert math.isnan(det.riser_m) and det.steps_seen == 0         # no treads seen: no step measured
    assert det.confidence <= 0.45                                   # no prior to agree with
    (lx, ly), (rx, ry) = det.edge_line
    assert math.hypot(lx - rx, ly - ry) == pytest.approx(det.width_m, abs=0.01)


def test_down_flight_with_the_map_prior_carries_its_step():
    pts = body_scan(down_flight_surfaces((2.0, 0.0), 0.0, riser=0.164, tread=0.30, steps=12), **DOWN_LIDAR)
    prior = sd.StairPrior(edge_xy=(2.08, 0.05), heading_rad=math.pi + 0.04, riser_m=0.164, tread_m=0.30,
                          width_m=1.2, direction="down")
    det = sd.detect_stairs(pts, ground_z=0.0, prior=prior, sensor_xy=(0.234, 0.0))
    assert det is not None and det.direction == "down"
    assert det.riser_m == pytest.approx(0.164) and det.tread_m == pytest.approx(0.30)
    assert det.steps_seen == 0
    assert det.prior_offset is not None and det.prior_offset.agrees
    assert det.prior_offset.along_m == pytest.approx(0.08, abs=0.04)   # the map is 8 cm off: reported
    assert 0.4 < det.confidence <= 0.6


@pytest.mark.parametrize("standoff", [0.8, 1.0, 1.25])
def test_down_flight_too_close_is_not_seen_and_nothing_else_is_made_up(standoff):
    """Nearer than ~1.4 m the floor's end is inside the lidar's blind patch
    (first floor return ~1.3 m ahead of base_link): nothing is reported,
    rather than an edge somewhere else."""
    pts = body_scan(down_flight_surfaces((standoff, 0.0), 0.0, riser=0.164, tread=0.30, steps=12), **DOWN_LIDAR)
    assert sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.234, 0.0)) is None


def test_a_floor_ending_at_a_wall_is_not_a_drop():
    pts = body_scan(floor(4.0), wall((2.0, -2.0), (2.0, 2.0), z0=0.0), **DOWN_LIDAR)
    assert sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.234, 0.0)) is None
    assert sd.detect_drop_edge(sd.remove_body(pts), 0.0, sensor_xy=(0.234, 0.0)) is None


def test_down_flight_with_the_body_pitched_onto_it_measures_the_steps():
    """Pitched nose-down (the body tipping onto the first step: 45 deg
    lidar), the lower treads come into view and the lattice measures them."""
    pts = body_scan(down_flight_surfaces((0.7, 0.0), 0.0, riser=0.164, tread=0.30, steps=12),
                    sensor_xyz=(0.234, 0.0, 0.567), sensor_pitch_deg=45.0)
    det = sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.234, 0.0))
    assert det is not None and det.direction == "down"
    assert det.riser_m == pytest.approx(0.164, abs=0.01)
    assert det.tread_m == pytest.approx(0.30, abs=0.02)
    assert det.steps_seen >= 4
    assert abs(_down_err(det, (0.7, 0.0), 0.0)[0]) <= 0.21           # the lattice alone: within ~2/3 tread


def test_drop_edge_alone():
    pts = body_scan(down_flight_surfaces((2.0, 0.0), 0.0), **DOWN_LIDAR)
    det = sd.detect_drop_edge(sd.remove_body(pts), 0.0, sensor_xy=(0.234, 0.0))
    assert det is not None and det.direction == "down"
    assert det.edge_xy[0] == pytest.approx(2.0, abs=0.04)
    assert _ang_deg(det.heading_rad, math.pi) <= 2.0
    assert det.confidence <= 0.45


def test_prior_narrows_and_reports_the_offset():
    f = Flight(start_xy=(1.2, 0.1), heading=0.25)
    pts = _scan(f)
    agree = sd.StairPrior(edge_xy=(1.25, 0.05), heading_rad=0.2, riser_m=0.164)
    det = sd.detect_stairs(pts, ground_z=0.0, prior=agree)
    assert det is not None and det.prior_offset is not None
    assert det.prior_offset.agrees
    assert det.prior_offset.heading_deg == pytest.approx(math.degrees(0.05), abs=2.0)

    off = sd.StairPrior(edge_xy=(1.9, 0.1), heading_rad=0.25, riser_m=0.164)   # map 0.7 m too far up
    det = sd.detect_stairs(pts, ground_z=0.0, prior=off)
    assert det is not None and not det.prior_offset.agrees
    assert det.prior_offset.along_m == pytest.approx(-0.7, abs=0.08)
    assert "along" in det.prior_offset.reason

    elsewhere = sd.StairPrior(edge_xy=(-2.0, 2.0), heading_rad=2.5, position_window_m=0.8)
    assert sd.detect_stairs(pts, ground_z=0.0, prior=elsewhere) is None


def test_prior_from_map_segment():
    # PICT flight 1, robot at the AMCL pose at the foot (2026-12-11)
    pr = sd.prior_from_segment((-5.573, -1.332, -0.005), (-5.035, -4.62, 1.97), (-5.657, -0.568, -1.599), steps=12)
    assert pr.riser_m == pytest.approx(0.1646, abs=0.001)
    assert pr.edge_xy[0] == pytest.approx(0.76, abs=0.03)       # ahead
    assert math.degrees(pr.heading_rad) == pytest.approx(10.7, abs=0.5)
    down = sd.prior_from_segment((-5.573, -1.332, 0), (-5.035, -4.62, 1.97), (-5.0, -5.2, 1.6), direction="down")
    assert math.hypot(*down.edge_xy) < 1.0


def test_lidar_to_body_levels_with_the_sensor_accelerometer():
    """A lidar pitched 20 deg nose down on a level body: its accelerometer
    reads (-sin 20, 0, cos 20) g; the floor must come out flat."""
    pitch = math.radians(20.0)
    mount = sd.SensorMount(x=0.234, y=0.015, z=0.25, pitch=pitch)
    floor_body = np.column_stack([np.random.default_rng(0).uniform(0.8, 3, 500),
                                  np.random.default_rng(1).uniform(-1, 1, 500), np.full(500, -0.3)])
    r = mount.rotation()
    in_sensor = (floor_body - mount.translation()) @ r           # R^T (p - t)
    accel = (-math.sin(pitch), 0.0, math.cos(pitch))
    a = sd.lidar_cloud_to_body(in_sensor, mount, sensor_accel=accel)
    np.testing.assert_allclose(a, floor_body, atol=1e-9)
    b = sd.lidar_cloud_to_body(in_sensor, mount, body_roll_pitch=(0.0, 0.0))
    np.testing.assert_allclose(b, floor_body, atol=1e-9)


def test_lidar_to_body_with_the_body_pitched():
    """Body pitched 10 deg nose-up (climbing), sensor accel sees 30 - 10 = ...
    whichever way: both routes give the same gravity-aligned cloud."""
    mount = sd.SensorMount(x=0.234, z=0.25, pitch=math.radians(20.0))
    body_pitch = math.radians(-10.0)
    pts_level = np.array([[2.0, 0.0, 0.5], [1.0, 1.0, -0.3], [3.0, -1.0, 1.0]])
    r_world_body = sd.rotation_rpy(0.0, body_pitch)
    in_body = pts_level @ r_world_body                            # R^T p
    in_sensor = (in_body - mount.translation()) @ mount.rotation()
    r_world_sensor = r_world_body @ mount.rotation()
    accel = r_world_sensor.T @ np.array([0.0, 0.0, 1.0])
    a = sd.lidar_cloud_to_body(in_sensor, mount, sensor_accel=accel)
    b = sd.lidar_cloud_to_body(in_sensor, mount, body_roll_pitch=(0.0, body_pitch))
    np.testing.assert_allclose(a, pts_level, atol=1e-9)
    np.testing.assert_allclose(b, pts_level, atol=1e-9)


def test_average_accel_drops_footfalls():
    samples = np.array([[0, 0, 1.0]] * 8 + [[0.5, 0, 1.6], [0, 0.4, 0.3]])
    np.testing.assert_allclose(sd.average_accel(samples, max_dev=0.1), [0, 0, 1.0])
    assert sd.average_accel(np.array([[0, 0, 2.0]])) is None


def test_depth_camera_cloud_uses_the_same_core():
    """A depth image of a flight, rendered by ray casting the flight's planes,
    back to points through intrinsics and the camera pose."""
    f = Flight(start_xy=(1.0, 0.0), heading=0.0, steps=10, width=1.6, side_walls=False)
    fx = fy = 300.0
    cx, cy, w, h = 160.0, 120.0, 320, 240
    cam = sd.SensorMount(x=0.35, z=0.15, pitch=math.radians(25.0))    # body frame, floor at z = -0.40
    depth = _render_depth(f, -0.40, cam, fx, fy, cx, cy, w, h)
    pts_opt = sd.depth_to_points(depth, fx, fy, cx, cy, stride=2)
    body = sd.camera_cloud_to_body(pts_opt, cam)
    det = sd.detect_stairs(body, ground_z=-0.40, sensor_xy=(0.35, 0.0))
    assert det is not None and det.direction == "up"
    assert det.edge_xy[0] == pytest.approx(1.0, abs=0.06)
    assert det.riser_m == pytest.approx(0.164, abs=0.012)


def _render_depth(f, floor_z, cam, fx, fy, cx, cy, w, h):
    """Exact ray casting against floor, treads and risers (heading 0)."""
    us, vs = np.meshgrid(np.arange(w), np.arange(h))
    rays_opt = np.stack([(us - cx) / fx, (vs - cy) / fy, np.ones_like(us, float)], -1)
    r = cam.rotation() @ sd.OPTICAL_TO_LINK
    rays = rays_opt @ r.T
    o = cam.translation()
    best = np.full((h, w), np.inf)
    x0 = f.start_xy[0]
    # horizontal surfaces: floor (x < x0) and treads
    for k in range(0, f.steps + 1):
        zk = floor_z + k * f.riser
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (zk - o[2]) / rays[..., 2]
        px = o[0] + t * rays[..., 0]
        py = o[1] + t * rays[..., 1]
        lo = -10.0 if k == 0 else x0 + (k - 1) * f.tread
        hi = x0 if k == 0 else (x0 + k * f.tread if k < f.steps else 99.0)
        ok = (t > 0) & (px >= lo) & (px < hi) & (np.abs(py) <= f.width / 2)
        best = np.where(ok & (t < best), t, best)
    for k in range(1, f.steps + 1):
        xk = x0 + (k - 1) * f.tread
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (xk - o[0]) / rays[..., 0]
        pz = o[2] + t * rays[..., 2]
        py = o[1] + t * rays[..., 1]
        ok = (t > 0) & (pz >= floor_z + (k - 1) * f.riser) & (pz <= floor_z + k * f.riser) & (np.abs(py) <= f.width / 2)
        best = np.where(ok & (t < best), t, best)
    depth = best * rays_opt[..., 2]          # z in the optical frame
    depth[~np.isfinite(depth)] = 0.0
    return depth


def test_tracker_confirms_after_consistent_frames_and_resists_one_outlier():
    f = Flight(start_xy=(1.4, 0.0), heading=0.1)
    tr = sd.StairTracker(confirm_after=3)
    det = sd.detect_stairs(_scan(f), ground_z=0.0)
    assert det is not None
    poses = [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.2, 0.01, 0.02)]
    for i, pose in enumerate(poses):
        # the same staircase seen from a robot that moved: shift the detection
        moved = _as_seen_from(det, pose)
        track = tr.update(moved, pose)
        assert track.confirmed == (i == 2)
    # one wild frame (a different "staircase") does not replace it
    wild = _as_seen_from(det, (0.2, 0.01, 0.02))
    import dataclasses
    wild = dataclasses.replace(wild, edge_xy=(wild.edge_xy[0] + 1.5, wild.edge_xy[1]), heading_rad=1.5)
    track = tr.update(wild, (0.2, 0.01, 0.02))
    assert track.confirmed and abs(track.heading_rad - 0.1) < 0.05
    edge, heading = tr.in_body((0.3, 0.0, 0.0))
    assert edge[0] == pytest.approx(1.4 - 0.3, abs=0.06)
    # nothing seen for long enough: dropped
    for _ in range(6):
        tr.update(None, (0.3, 0.0, 0.0))
    assert tr.in_body((0.3, 0.0, 0.0)) is None


def _as_seen_from(det, pose):
    import dataclasses
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = det.edge_xy[0] - pose[0], det.edge_xy[1] - pose[1]
    return dataclasses.replace(det, edge_xy=(c * dx + s * dy, -s * dx + c * dy),
                               heading_rad=det.heading_rad - pose[2])


def test_tall_structures_and_floors_are_masked():
    pts = np.concatenate([wall((0, 2), (3, 2)), np.column_stack([np.random.default_rng(0).uniform(-3, 3, (5000, 2)),
                                                                 np.zeros(5000)])])
    assert sd.tall_structure_mask(pts)[:100].all()
    assert sd.large_plane_mask(pts)[-5000:].all()


def test_floor_out_of_view_needs_the_ground_height():
    """Robot 0.8 m from the first riser: the pitched lidar cannot see the floor
    at its feet, so the lowest level in view is tread 1. With the ground height
    (mount z + body height) the first riser is extrapolated down the lattice;
    without it the result is trusted less."""
    f = Flight(start_xy=(0.8, 0.0), heading=0.0, side_walls=False)
    pts = body_scan(flight_surfaces(f, floor_before=0.0))
    given = sd.detect_stairs(pts, ground_z=0.0)
    assert given is not None and not given.ground_observed
    assert abs(_edge_err(given, f)[0]) <= 0.06
    guessed = sd.detect_stairs(pts, ground_z=None)
    # a floor found from the points alone is trusted less than one given
    assert guessed is None or guessed.confidence < given.confidence


# --- 2026-12-12: the first real depth-camera frames (2026-11-20 PICT survey) ----

def test_a_real_drop_is_in_the_sensors_line_of_sight():
    """With sensor_z the under-floor returns past a real drop still count:
    they are seen over the edge."""
    pts = body_scan(down_flight_surfaces((2.0, 0.0), 0.0), **DOWN_LIDAR)
    det = sd.detect_drop_edge(sd.remove_body(pts), 0.0, sensor_xy=(0.234, 0.0),
                              sensor_z=DOWN_LIDAR["sensor_xyz"][2])
    assert det is not None and det.edge_xy[0] == pytest.approx(2.0, abs=0.04)
    det = sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.234, 0.0), sensor_z=DOWN_LIDAR["sensor_xyz"][2])
    assert det is not None and det.direction == "down"


def _reflection_scene():
    """An office floor seen by a depth camera 0.29 m up, running on past
    2.3 m, with a glossy patch 1.5-1.9 m ahead whose returns land 0.4-0.7 m
    under it (a reflection: 202 such points on the 11-20 survey), and
    nothing past 2.3 m (the camera's floor runs out of range)."""
    rng = np.random.default_rng(3)
    x, y = np.meshgrid(np.arange(0.6, 2.3, 0.03), np.arange(-1.0, 1.0, 0.03))
    fl = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    # the patch's own floor returns are missing: the reflection replaced them
    fl = fl[~((fl[:, 0] > 1.5) & (fl[:, 0] < 1.9) & (fl[:, 1] > -0.6) & (fl[:, 1] < 0.6))]
    n = 400
    ghost = np.column_stack([rng.uniform(1.95, 2.5, n), rng.uniform(-0.8, 0.8, n), rng.uniform(-0.7, -0.4, n)])
    return np.vstack([fl, ghost])


def test_returns_under_a_floor_still_seen_beyond_them_are_not_a_drop():
    pts = _reflection_scene()
    # without the camera's height the ghost returns read as a stairwell
    assert sd.detect_drop_edge(pts, 0.0, sensor_xy=(0.3, 0.0)) is not None
    # their rays cross floor level ~1.0 m ahead, where the floor is still
    # seen out to 2.3 m: not in sight past any edge
    assert sd.detect_drop_edge(pts, 0.0, sensor_xy=(0.3, 0.0), sensor_z=0.29) is None
    assert sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.3, 0.0), sensor_z=0.29) is None


def test_a_noise_free_floor_does_not_break_the_ground_estimate():
    x, y = np.meshgrid(np.arange(0.5, 3.0, 0.03), np.arange(-1.0, 1.0, 0.03))
    flat = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    assert sd.detect_stairs(flat, ground_z=0.0, sensor_xy=(0.3, 0.0), sensor_z=0.29) is None


def _couch(x0=1.45, w=1.2, seed=0):
    """The 11-20 survey's sofa, as the depth camera saw it 1.45 m ahead: an
    upright face (its base, 0.12-0.31 m), the seat at 0.44 m, and the back's
    face 0.63 m further (0.42-0.60 m) -- two faces a couch's height apart."""
    rng = np.random.default_rng(seed)

    def grid(a0, a1, b0, b1, sp=0.02):
        a, b = np.meshgrid(np.arange(a0, a1 + 1e-9, sp), np.arange(b0, b1 + 1e-9, sp))
        return a.ravel(), b.ravel()

    y, z = grid(-w / 2, w / 2, 0.12, 0.31)
    base = np.column_stack([np.full_like(y, x0 + 0.31), y, z])
    x, y = grid(x0 + 0.6, x0 + 0.92, -w / 2, w / 2)
    seat = np.column_stack([x, y, np.full_like(x, 0.44)])
    y, z = grid(-w / 2, w / 2, 0.42, 0.60)
    back = np.column_stack([np.full_like(y, x0 + 0.94), y, z])
    x, y = grid(0.5, x0 + 0.31, -1.5, 1.5, 0.03)
    fl = np.column_stack([x, y, np.zeros_like(x)])
    p = np.vstack([base, seat, back, fl])
    return p + rng.normal(0.0, 0.005, p.shape)


@pytest.mark.parametrize("seed", range(4))
def test_a_couch_is_not_a_flight_to_the_depth_camera(seed):
    """Its two faces fit a 0.15 / 0.31 m lattice with 3-4 "steps" (the real
    frames: 24 of 1448 at 10 Hz, 1.2-1.9 m ahead), but the riser between
    them has no face. The depth path asks for 3 risers in a row seen
    face-on; the lidar's sparse scan cannot, so its parameters keep the old
    rule (and still take the couch -- the map's prior is its guard)."""
    from stair_camera import DEPTH_DETECTOR_PARAMS
    pts = _couch(seed=seed)
    assert sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.3, 0.0)) is not None
    assert sd.detect_stairs(pts, ground_z=0.0, sensor_xy=(0.3, 0.0), params=DEPTH_DETECTOR_PARAMS) is None


@pytest.mark.parametrize("standoff,heading", [(1.0, 0.0), (1.6, 0.3), (2.4, -0.2), (2.8, 0.5), (3.2, 0.0)])
def test_the_depth_cameras_parameters_keep_a_real_flight(standoff, heading):
    """A flight seen from the 11-20 camera mount (0.29 m up, 12.3 deg nose
    down, +-23 deg vertical): every riser faces the camera."""
    from stair_camera import DEPTH_DETECTOR_PARAMS
    f = Flight(start_xy=(standoff, 0.0), heading=heading, steps=10, width=1.2)
    body = body_scan(flight_surfaces(f), floor_around(f), sensor_xyz=(0.3, 0.0, 0.29), sensor_pitch_deg=12.3,
                     fov_deg=(-23.0, 23.0), res_deg=0.25)
    det = sd.detect_stairs(body, ground_z=0.0, sensor_xy=(0.3, 0.0), sensor_z=0.29, params=DEPTH_DETECTOR_PARAMS)
    assert det is not None and det.direction == "up"
    assert det.riser_m == pytest.approx(f.riser, abs=0.012)


def test_a_riser_two_centimetres_off_the_map_still_agrees():
    # 2026-12-13 (PICT 2F-3F): 0.186 measured vs the map's 0.165, the edge 9 cm along and 3 deg off --
    # refused at 0.02, the same staircase.
    prior = sd.StairPrior(edge_xy=(1.0, 0.0), heading_rad=0.0, riser_m=0.165)
    off = sd._prior_offset((1.09, 0.04), math.radians(-3.0), 0.186, prior)
    assert off.agrees
    assert not sd._prior_offset((1.09, 0.04), math.radians(-3.0), 0.215, prior).agrees
