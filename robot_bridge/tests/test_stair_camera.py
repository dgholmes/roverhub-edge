"""stair_camera: RGB heading hint and fusion (2026-12-12)."""
import dataclasses
import math

import numpy as np
import pytest

import stair_detector as sd
from stair_camera import CameraIntrinsics, RgbStairHint, find_horizontal_lines, fuse, rgb_stair_hint
from stair_synth import Flight, body_scan, flight_surfaces, floor_around, render_gray, stair_shaded_surfaces

K = CameraIntrinsics(500.0, 500.0, 320.0, 240.0)
CAM = sd.SensorMount(x=0.35, y=0.0, z=0.1, pitch=math.radians(15.0))


def _mod_pi_deg(a, b):
    d = (a - b) % math.pi
    return math.degrees(min(d, math.pi - d))


@pytest.mark.parametrize("heading", [0.0, 0.3, -0.4])
def test_rgb_heading_from_parallel_edges(heading):
    f = Flight(start_xy=(1.2, 0.0), heading=heading, steps=8, width=1.4)
    img = render_gray(stair_shaded_surfaces(f), K, CAM, noise=3.0)
    hint = rgb_stair_hint(img, K, CAM)
    assert hint is not None
    assert _mod_pi_deg(hint.heading_rad, heading) <= 3.0
    assert 0.0 < hint.confidence <= 0.5
    assert hint.lines >= 3


def test_rgb_sees_nothing_in_a_blank_or_vertical_scene():
    assert rgb_stair_hint(np.full((480, 640), 80.0), K, CAM) is None
    img = np.zeros((480, 640))
    img[:, ::40] = 200.0                     # vertical stripes: door frames, not stairs
    assert find_horizontal_lines(img) == []


def _det(heading=0.0, conf=0.8):
    f = Flight(start_xy=(1.2, 0.0), heading=heading)
    d = sd.detect_stairs(body_scan(flight_surfaces(f), floor_around(f)), ground_z=0.0)
    assert d is not None
    return dataclasses.replace(d, confidence=conf)


def test_fuse_prefers_lidar_then_depth():
    lidar, depth = _det(conf=0.7), _det(conf=0.6)
    assert fuse(lidar, depth).source == "lidar"
    assert fuse(lidar, dataclasses.replace(depth, confidence=0.95)).source == "depth"
    assert fuse(None, depth).source == "depth"
    assert fuse(dataclasses.replace(lidar, confidence=0.1), None).detection is None


def test_rgb_only_refines_a_heading_that_agrees_and_never_makes_a_position():
    lidar = _det()
    hint = RgbStairHint(heading_rad=lidar.heading_rad + math.radians(4.0), confidence=0.5, lines=5,
                        spread_deg=1.0, image_lines=())
    out = fuse(lidar, None, hint)
    assert out.rgb_used
    moved = math.degrees(out.detection.heading_rad - lidar.heading_rad)
    assert 0.5 < moved < 4.0
    assert out.detection.edge_xy == lidar.edge_xy
    far = dataclasses.replace(hint, heading_rad=lidar.heading_rad + math.radians(20.0))
    assert not fuse(lidar, None, far).rgb_used
    alone = fuse(None, None, hint)
    assert alone.detection is None and alone.source == "rgb" and alone.rgb_heading_rad == hint.heading_rad


def test_fuse_reports_the_prior_offset():
    lidar = _det()
    prior = sd.StairPrior(edge_xy=(1.2, 0.5), heading_rad=0.0, riser_m=0.164)
    out = fuse(lidar, None, None, prior)
    assert out.prior_offset is not None and not out.prior_offset.agrees
    assert out.prior_offset.lateral_m == pytest.approx(-0.5, abs=0.12)


# --- elevation filter and direction-weighted fusion (2026-12-12, round 2) ---

CAM_X1 = sd.SensorMount(x=0.35, y=0.0, z=0.45, pitch=math.radians(10.0))   # camera ~0.45 m over the floor


def _image_line(p0, p1, mount=CAM_X1):
    """(theta, rho) of the image line through two body-frame points."""
    from stair_camera import project_points
    (u0, v0, _), (u1, v1, _) = project_points(np.array([p0, p1], float), K, mount)
    theta = math.atan2(u1 - u0, -(v1 - v0))        # the line's normal
    if theta < 0:
        theta += math.pi
    rho = u0 * math.cos(theta) + v0 * math.sin(theta)
    return theta, rho


def _horizontal_3d_line(dist, heading, z, mount=CAM_X1):
    """Two points of a horizontal line `dist` ahead, square to `heading`."""
    c, s = math.cos(heading), math.sin(heading)
    mid = np.array([mount.x + dist * c, dist * s, z])
    across = np.array([-s, c, 0.0])
    return mid - 0.5 * across, mid + 0.5 * across


def test_line_elevation_is_where_the_line_lies():
    from stair_camera import line_elevation_deg
    r = sd._level_body_rotation(sd.rotation_rpy(0.0, 0.0)) @ CAM_X1.rotation()
    for dist, dz in ((2.0, -0.45), (1.5, -0.30), (4.0, 0.5), (8.0, -0.1)):
        th, rho = _image_line(*_horizontal_3d_line(dist, 0.0, CAM_X1.z + dz))
        assert line_elevation_deg(th, rho, K.matrix(), r) == pytest.approx(
            math.degrees(math.atan2(dz, dist)), abs=0.3)


def test_horizon_lines_are_ill_conditioned_and_left_out(monkeypatch):
    """Why the filter: half a degree of image tilt on a line at ~1 deg of
    elevation swings its 3-D direction by tens of degrees; on a nosing at
    -14 deg, by about 2. So three nosings 1.5-2.1 m ahead beat four stronger
    edges at camera height 6-9 m off (a shelf, a window sill)."""
    import stair_camera
    from stair_camera import _line_direction_3d
    r = sd._level_body_rotation(sd.rotation_rpy(0.0, 0.0)) @ CAM_X1.rotation()

    def swing(dist, dz):
        th, rho = _image_line(*_horizontal_3d_line(dist, 0.0, CAM_X1.z + dz))
        a = _line_direction_3d(th, rho, K.matrix(), r)
        b = _line_direction_3d(th + math.radians(0.5), rho, K.matrix(), r)
        return math.degrees(math.acos(min(1.0, abs(float(a @ b)))))
    assert swing(7.0, 0.1) > 10.0
    assert swing(1.8, -0.45) < 2.5

    stairs = [_image_line(*_horizontal_3d_line(1.5 + 0.3 * i, 0.2, 0.164 * i)) + (300.0,) for i in range(3)]
    far = [_image_line(*_horizontal_3d_line(6.0 + i, -0.6, CAM_X1.z + 0.1)) + (600.0,) for i in range(4)]
    monkeypatch.setattr(stair_camera, "find_horizontal_lines", lambda gray: stairs + far)
    hint = rgb_stair_hint(np.zeros((480, 640)), K, CAM_X1)
    assert hint is not None and _mod_pi_deg(hint.heading_rad, 0.2) <= 1.0
    assert hint.lines == 3


def _down(conf, edge=(2.0, 0.0), heading=math.pi, steps=4):
    base = _det(conf=conf)
    return dataclasses.replace(base, direction="down", edge_xy=edge, heading_rad=heading, steps_seen=steps,
                               edge_line=((edge[0], edge[1] + 0.5), (edge[0], edge[1] - 0.5)))


def test_fuse_going_down_trusts_depth_and_the_lidar_drop_edge():
    depth = _down(0.6, edge=(2.12, 0.03))
    drop = _down(0.45, edge=(2.0, 0.0), steps=0)            # lidar from the top floor: the edge only
    out = fuse(drop, depth)
    assert out.source == "depth"
    assert out.detection.steps_seen == 4                     # depth's steps ...
    assert out.detection.edge_xy == (2.0, 0.0)               # ... placed by the lidar's edge
    # a lidar drop edge somewhere else does not move it
    assert fuse(_down(0.45, edge=(3.0, 0.0), steps=0), depth).detection.edge_xy == (2.12, 0.03)
    # going up the lidar still leads
    assert fuse(_det(conf=0.6), _det(conf=0.7)).source == "lidar"


def test_rgb_counts_for_less_going_down():
    up = _det()
    hint = RgbStairHint(heading_rad=up.heading_rad + math.radians(4.0), confidence=0.5, lines=5,
                        spread_deg=1.0, image_lines=())
    moved_up = fuse(up, None, hint).detection.heading_rad - up.heading_rad
    down = dataclasses.replace(up, direction="down")
    moved_down = fuse(down, None, hint).detection.heading_rad - down.heading_rad
    assert moved_down == pytest.approx(moved_up / 3.0, rel=0.05)
