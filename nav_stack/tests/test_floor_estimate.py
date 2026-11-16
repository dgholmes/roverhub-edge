"""The obstacle band is cut against the floor FITTED in each cloud.

The office survey (2026-11-11) put the lidar 0.445 m above the floor while
walking and 0.59 m at the start, not the 0.75 m first assumed; and the body
pitches with every step. Cut at a fixed height, a floor 0.15 m nearer than
configured sits inside the 0.05-0.9 m band, and with the mount's ~5 deg
nose-down tilt the lowest beam reaches it from ~2 m: every floor return an
obstacle, in both costmaps. cloud_to_scan.estimate_floor fits the floor per
cloud and obstacle_cloud_from cuts against it.

These run the node's own step (level_points -> obstacle_cloud_from) with the
shipped configuration, as nav.launch.py renders it, on SYNTHETIC Mid-360
clouds: 20,000 rays at random azimuth and at elevations -7..+52 deg in the
pitched sensor's frame, cast into a room (floor, four walls, optional box),
nearest hit kept, 2 cm range noise along the beam. The required cases:

  * a flat floor at a lidar height of 0.45 m and of 0.60 m, mount tilted
    5 deg nose-down, gives ZERO obstacle points;
  * a 0.3 m box 1.5 m ahead gives points, at its own height.

and two more that say why the fit is needed: the body pitching a further 5
degrees brings the floor into range, which the fit removes and the configured
height alone (the fallback) does not.
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV_STACK))

from nav_stack.cloud_to_scan import (  # noqa: E402
    estimate_floor,
    level_points,
    level_rotation,
    lidar_height_above_floor,
    normalise_to_floor,
    obstacle_cloud_from,
)
from nav_stack.obstacle_overlay import cloud_settings, render_overlay  # noqa: E402

BASE = NAV_STACK / "config" / "nav2_quad.yaml"
OVERLAY = NAV_STACK / "config" / "obstacle_cloud.yaml"
LIDAR_Z = 0.25                      # nav.launch.py's default
LIDAR_XY = (0.234, 0.015)           # nav.launch.py's defaults, measured 2026-11-13
MOUNT_TILT_DEG = 5.0                # "~5 deg nose-down" (4.2 lying .. 5.9 walking)
BOX = 0.3                           # m, a cube
BOX_AT = 1.5                        # m, its front face ahead of the lidar


def _yaml(p):
    return yaml.safe_load(p.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def cfg():
    """The node's parameters as it runs with the shipped files."""
    base = _yaml(BASE)
    rendered = render_overlay(base, _yaml(OVERLAY), LIDAR_Z, lidar_xy=LIDAR_XY)
    c = cloud_settings(base, rendered)
    c["lidar_x"], c["lidar_y"] = LIDAR_XY
    c["lidar_z"] = LIDAR_Z
    return c


@pytest.fixture(scope="module")
def rotation(cfg):
    return level_rotation(cfg["floor_slope_x"], cfg["floor_slope_y"])


# ---- the synthetic lidar -------------------------------------------------------

def _scan(lidar_h, tilt_deg, box=False, rays=20000, seed=1, noise=0.02, room=(6.0, 5.0)):
    """A pitched Mid-360's cloud, in ITS OWN frame, of a room whose floor is
    `lidar_h` below it. Nose-down by `tilt_deg`, which is what a positive
    floor_slope_x describes (the floor rises ahead in the sensor's frame)."""
    rng = np.random.default_rng(seed)
    az = rng.uniform(-math.pi, math.pi, rays)
    el = np.radians(rng.uniform(-7.0, 52.0, rays))
    d_sensor = np.column_stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    R = level_rotation(math.tan(math.radians(tilt_deg)), 0.0)   # sensor -> world (level)
    d = d_sensor @ R.T

    t = np.full(rays, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        floor = np.where(d[:, 2] < 0, -lidar_h / d[:, 2], np.inf)
        t = np.minimum(t, floor)
        hx, hy = room
        for axis, wall in ((0, hx), (0, -hx), (1, hy), (1, -hy)):
            tw = np.where(d[:, axis] * wall > 0, wall / d[:, axis], np.inf)
            t = np.minimum(t, tw)
        if box:
            lo = np.array([BOX_AT, -BOX / 2, -lidar_h])
            hi = np.array([BOX_AT + BOX, BOX / 2, -lidar_h + BOX])
            t1, t2 = lo / d, hi / d
            near = np.nanmax(np.minimum(t1, t2), axis=1)
            far = np.nanmin(np.maximum(t1, t2), axis=1)
            hit = (near <= far) & (near > 0)
            t = np.where(hit, np.minimum(t, near), t)
    ok = np.isfinite(t) & (t < 40.0)
    t = t[ok] + rng.normal(0.0, noise, ok.sum())
    world = d[ok] * t[:, None]
    return world @ R          # back into the pitched sensor's frame


def _obstacles(cfg, rotation, cloud, **over):
    c = dict(cfg, **over)
    return obstacle_cloud_from(level_points(cloud, rotation), c)


def _height_above_floor(cfg, pts):
    # obstacle_cloud_from publishes z as if the floor were at the configured height
    return pts[:, 2] + lidar_height_above_floor(cfg["base_link_height"], cfg["lidar_z"])


# ---- the required cases ----------------------------------------------------------

@pytest.mark.parametrize("lidar_h", [0.45, 0.60])
def test_a_flat_floor_gives_no_obstacle_points(cfg, rotation, lidar_h):
    low, plane = _obstacles(cfg, rotation, _scan(lidar_h, MOUNT_TILT_DEG))
    assert len(low) == 0
    assert plane is not None
    assert -plane.c == pytest.approx(lidar_h, abs=0.02)


@pytest.mark.parametrize("lidar_h", [0.45, 0.60])
def test_a_box_one_and_a_half_metres_ahead_is_seen_at_its_own_height(cfg, rotation, lidar_h):
    low, plane = _obstacles(cfg, rotation, _scan(lidar_h, MOUNT_TILT_DEG, box=True))
    assert plane is not None
    assert len(low) >= 5
    x = low[:, 0]
    assert (x >= BOX_AT - 0.05).all() and (np.abs(low[:, 1]) <= BOX / 2 + 0.05).all()
    h = _height_above_floor(cfg, low)
    assert h.min() >= 0.05 and h.max() == pytest.approx(BOX, abs=0.04)


# ---- why the fit, not the configured height -----------------------------------------

PITCHED = MOUNT_TILT_DEG + 5.0      # the body pitching nose-down mid-stride


def test_with_the_body_pitched_the_floor_comes_into_range(cfg):
    # 0.45 / tan(7 + 10 deg) = 1.47 m < obstacle_range_max 1.7 m
    reach = 0.45 / math.tan(math.radians(7.0 + PITCHED))
    assert reach < cfg["obstacle_range_max"]


def test_the_fit_removes_a_pitched_floor(cfg, rotation):
    low, plane = _obstacles(cfg, rotation, _scan(0.45, PITCHED))
    assert plane is not None and plane.slope > 0.05      # it measured the pitch
    assert len(low) == 0


def test_the_configured_height_alone_would_mark_that_floor(cfg, rotation):
    low, plane = _obstacles(cfg, rotation, _scan(0.45, PITCHED), floor_estimate=False)
    assert plane is None
    assert len(low) > 20          # floor returns 1.5-1.7 m ahead, all phantom


@pytest.mark.parametrize("lidar_h", [0.45, 0.60])
def test_the_box_survives_a_pitched_body_too(cfg, rotation, lidar_h):
    low, _ = _obstacles(cfg, rotation, _scan(lidar_h, PITCHED, box=True))
    assert len(low) >= 5
    h = _height_above_floor(cfg, low)
    assert h.max() == pytest.approx(BOX, abs=0.05) and h.min() >= 0.05


# ---- the fallback, and the range that keeps it safe ---------------------------------

def test_without_a_floor_in_view_the_configured_height_stands_in(cfg, rotation):
    # walls only: a cloud whose every floor return is dropped
    cloud = _scan(0.45, MOUNT_TILT_DEG)
    levelled = level_points(cloud, rotation)
    walls = levelled[levelled[:, 2] > -0.30]
    low, plane = obstacle_cloud_from(walls, dict(cfg))
    assert plane is None


def test_a_cloud_without_a_floor_reuses_a_recent_one(cfg, rotation):
    # The node passes the last floor fitted within floor_hold_s as `recent`.
    levelled = level_points(_scan(0.45, PITCHED), rotation)
    recent = estimate_floor(levelled, floor_z=-0.45)
    off = dict(cfg, floor_estimate=False)             # as if this cloud had none
    assert len(obstacle_cloud_from(levelled, off)[0]) > 20
    low, plane = obstacle_cloud_from(levelled, off, recent)
    assert plane is None and len(low) == 0


def test_a_wall_line_is_not_a_floor_patch(rotation):
    # The lowest beam meets a wall along a horizontal line; those returns
    # must not pass for floor (a walls-only room once fitted one 0.27 m down).
    levelled = level_points(_scan(0.80, MOUNT_TILT_DEG), rotation)
    walls = levelled[levelled[:, 2] > -0.65]
    assert estimate_floor(walls, floor_z=-0.45) is None


@pytest.mark.parametrize("lidar_h", [0.45, 0.60])
def test_the_fallback_sees_no_floor_at_the_mount_tilt(cfg, rotation, lidar_h):
    low, _ = _obstacles(cfg, rotation, _scan(lidar_h, MOUNT_TILT_DEG), floor_estimate=False)
    assert len(low) == 0


# ---- the estimator itself ------------------------------------------------------------

def test_a_cluttered_ring_still_finds_the_floor(cfg, rotation):
    levelled = level_points(_scan(0.52, MOUNT_TILT_DEG, rays=30000), rotation)
    # a dozen boxes' tops at 0.15-0.25 m, scattered through the ring
    rng = np.random.default_rng(3)
    tops = []
    for _ in range(12):
        cx, cy = rng.uniform(-5, 5, 2)
        g = rng.uniform(-0.25, 0.25, (60, 2))
        tops.append(np.column_stack([cx + g[:, 0], cy + g[:, 1],
                                     np.full(60, -0.52 + rng.uniform(0.15, 0.25))]))
    plane = estimate_floor(np.vstack([levelled, *tops]), floor_z=-0.45)
    assert plane is not None and -plane.c == pytest.approx(0.52, abs=0.02)


def test_a_floor_outside_the_window_is_not_taken(rotation):
    # lidar 0.80 m up, configured 0.45 with a 0.25 m window: refuse, fall back
    levelled = level_points(_scan(0.80, MOUNT_TILT_DEG), rotation)
    assert estimate_floor(levelled, floor_z=-0.45, window=0.25) is None


def test_normalising_moves_only_heights(cfg, rotation):
    levelled = level_points(_scan(0.60, PITCHED), rotation)
    plane = estimate_floor(levelled, floor_z=-0.45)
    out = normalise_to_floor(levelled, plane, -0.45)
    assert out[:, :2].tolist() == levelled[:, :2].tolist()
    assert normalise_to_floor(levelled, None, -0.45) is not None


def test_the_estimate_is_deterministic(rotation):
    levelled = level_points(_scan(0.45, PITCHED), rotation)
    assert estimate_floor(levelled, -0.45) == estimate_floor(levelled, -0.45)


def test_nothing_in_gives_nothing_out():
    assert estimate_floor(np.zeros((0, 3)), -0.45) is None
