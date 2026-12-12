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
