"""Tests for the Mid-360 cloud -> 360 degree LaserScan conversion.

These run off-robot: `cloud_to_scan` is a pure function over an (N, 3) array
with no rclpy in it, so the arithmetic AMCL depends on can be checked without
a lidar, a robot, or ROS 2 installed.

Three of these guard failure modes that produce a scan which LOOKS fine and
localises wrongly, which is worse than one that obviously breaks:
  * an empty bin reading 0.0 tells AMCL there is an obstacle at the sensor
  * clamping an out-of-range point invents a wall at range_max
  * a point under range_min is the robot's own body, not the room
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nav_stack.cloud_to_scan import ScanArray, cloud_to_scan  # noqa: E402

BAND_LO, BAND_HI = 0.2, 0.8
BINS = 360
RANGE_MAX = 10.0
RANGE_MIN = 0.1


def scan_of(points, **kw):
    kw.setdefault("band_lo", BAND_LO)
    kw.setdefault("band_hi", BAND_HI)
    kw.setdefault("bins", BINS)
    kw.setdefault("range_max", RANGE_MAX)
    kw.setdefault("range_min", RANGE_MIN)
    return cloud_to_scan(np.asarray(points, dtype=float).reshape(-1, 3), **kw)


def bin_of(scan: ScanArray, x: float, y: float) -> int:
    theta = math.atan2(y, x)
    return min(int((theta - scan.angle_min) / scan.angle_increment), len(scan.ranges) - 1)


def test_points_outside_the_height_band_are_dropped():
    scan = scan_of([[2.0, 0.0, 1.9]])
    assert all(math.isinf(r) for r in scan.ranges)


def test_points_inside_the_height_band_are_kept():
    scan = scan_of([[2.0, 0.0, 0.5]])
    assert scan.ranges[bin_of(scan, 2.0, 0.0)] == pytest.approx(2.0)


def test_the_nearest_point_wins_within_an_angular_bin():
    # both on the +x axis, so the same bin; the near one is what a planner
    # must see, and a mean or a last-wins would hide it
    scan = scan_of([[3.0, 0.0, 0.5], [2.0, 0.0, 0.5]])
    assert scan.ranges[bin_of(scan, 2.0, 0.0)] == pytest.approx(2.0)


def test_empty_bins_read_as_infinity_not_zero():
    scan = scan_of([[2.0, 0.0, 0.5]])
    empty = [r for i, r in enumerate(scan.ranges) if i != bin_of(scan, 2.0, 0.0)]
    assert all(math.isinf(r) for r in empty)
    assert not any(r == 0.0 for r in scan.ranges)


def test_the_scan_covers_a_full_turn():
    scan = scan_of([[2.0, 0.0, 0.5]])
    assert round(scan.angle_max - scan.angle_min, 6) == round(2 * math.pi, 6)
    assert len(scan.ranges) == BINS
    assert scan.angle_increment == pytest.approx(2 * math.pi / BINS)


def test_points_beyond_range_max_are_dropped_not_clamped():
    scan = scan_of([[20.0, 0.0, 0.5]], range_max=5.0)
    assert math.isinf(scan.ranges[bin_of(scan, 20.0, 0.0)])
    assert 5.0 not in scan.ranges


def test_points_nearer_than_range_min_are_dropped():
    # the robot's own body, not the room
    scan = scan_of([[0.05, 0.0, 0.5]], range_min=0.1)
    assert all(math.isinf(r) for r in scan.ranges)


def test_an_empty_cloud_is_all_infinity_not_an_error():
    scan = scan_of(np.zeros((0, 3)))
    assert len(scan.ranges) == BINS
    assert all(math.isinf(r) for r in scan.ranges)


def test_bins_are_assigned_by_angle():
    # four bins: [-pi,-pi/2) [-pi/2,0) [0,pi/2) [pi/2,pi)
    scan = scan_of([[1.0, 0.0, 0.5], [0.0, 1.0, 0.5]], bins=4)
    assert scan.ranges[2] == pytest.approx(1.0)   # +x, theta = 0
    assert scan.ranges[3] == pytest.approx(1.0)   # +y, theta = +pi/2
    assert math.isinf(scan.ranges[0]) and math.isinf(scan.ranges[1])


def test_a_point_at_exactly_pi_lands_in_the_last_bin_not_past_it():
    # atan2(+0.0, -1.0) is exactly +pi, which indexes one past the end
    scan = scan_of([[-1.0, 0.0, 0.5]], bins=4)
    assert len(scan.ranges) == 4
    assert scan.ranges[3] == pytest.approx(1.0) or scan.ranges[0] == pytest.approx(1.0)


def test_nan_and_inf_points_are_dropped():
    # Livox emits these for returnless shots; np.nan comparisons are all False,
    # so an unguarded min() would propagate one into a bin
    scan = scan_of([[float("nan"), 0.0, 0.5],
                    [float("inf"), 0.0, 0.5],
                    [2.0, 0.0, 0.5]])
    assert scan.ranges[bin_of(scan, 2.0, 0.0)] == pytest.approx(2.0)
    assert not any(math.isnan(r) for r in scan.ranges)


def test_the_band_is_inclusive_of_its_edges():
    assert not math.isinf(scan_of([[2.0, 0.0, BAND_LO]]).ranges[180])
    assert not math.isinf(scan_of([[2.0, 0.0, BAND_HI]]).ranges[180])


def test_range_min_and_max_are_reported_on_the_scan():
    scan = scan_of([[2.0, 0.0, 0.5]], range_min=0.3, range_max=7.0)
    assert scan.range_min == pytest.approx(0.3)
    assert scan.range_max == pytest.approx(7.0)


def test_rejects_a_band_that_is_inverted():
    with pytest.raises(ValueError):
        scan_of([[2.0, 0.0, 0.5]], band_lo=0.8, band_hi=0.2)


def test_rejects_a_non_positive_bin_count():
    with pytest.raises(ValueError):
        scan_of([[2.0, 0.0, 0.5]], bins=0)


# --- reading the real Livox PointCloud2 layout ------------------------------
#
# Found on hardware 2026-11-09: sensor_msgs_py's read_points_numpy() asserts
# that EVERY field shares one datatype, including fields not requested, and
# the Livox driver's PointXYZRTL mixes float32 x/y/z/intensity, uint8 tag and
# line, and a float64 timestamp. It crashed the node on the first frame.
# This layout is the driver's, so these tests reproduce that frame without ROS.

import struct  # noqa: E402
from types import SimpleNamespace as F  # noqa: E402

from nav_stack.cloud_to_scan import FLOAT32, xyz_from_pointcloud2  # noqa: E402

LIVOX_FIELDS = [
    F(name="x", offset=0, datatype=7), F(name="y", offset=4, datatype=7),
    F(name="z", offset=8, datatype=7), F(name="intensity", offset=12, datatype=7),
    F(name="tag", offset=16, datatype=2), F(name="line", offset=17, datatype=2),
    F(name="timestamp", offset=18, datatype=8),
]
LIVOX_STEP = 26


def livox_bytes(points):
    out = b""
    for x, y, z in points:
        out += struct.pack("<ffffBBd", x, y, z, 42.0, 0, 3, 1.5e9)
    return out


def test_reads_xyz_from_the_livox_mixed_type_layout():
    data = livox_bytes([(1.0, 2.0, 0.5), (-3.0, 0.25, 0.125)])
    xyz = xyz_from_pointcloud2(LIVOX_FIELDS, data, LIVOX_STEP, 2, is_bigendian=False)
    assert xyz.shape == (2, 3)
    assert xyz.tolist() == [[1.0, 2.0, 0.5], [-3.0, 0.25, 0.125]]


def test_an_empty_cloud_reads_as_zero_by_three():
    assert xyz_from_pointcloud2(LIVOX_FIELDS, b"", LIVOX_STEP, 0, is_bigendian=False).shape == (0, 3)


def test_refuses_a_cloud_whose_xyz_is_not_float32():
    fields = [F(name=n, offset=i * 8, datatype=8) for i, n in enumerate("xyz")]
    with pytest.raises(ValueError, match="float32"):
        xyz_from_pointcloud2(fields, b"\0" * 24, 24, 1, is_bigendian=False)


def test_refuses_a_cloud_with_no_z():
    with pytest.raises(ValueError, match="z"):
        xyz_from_pointcloud2(LIVOX_FIELDS[:2], b"\0" * 26, 26, 1, is_bigendian=False)


def test_a_truncated_buffer_raises_rather_than_reading_garbage():
    with pytest.raises(ValueError):
        xyz_from_pointcloud2(LIVOX_FIELDS, livox_bytes([(1.0, 2.0, 0.5)])[:-5], LIVOX_STEP, 1,
                             is_bigendian=False)


def test_the_float32_constant_matches_sensor_msgs():
    assert FLOAT32 == 7   # sensor_msgs/PointField.FLOAT32


# --- levelling: the lidar is mounted pitched ~5 degrees ----------------------
#
# Measured 2026-11-09 by fitting a plane to the sensor's own path in two
# surveys: every map came out rigidly tilted about y (4.7 and 5.6 degrees, 3 cm
# residual). Banding in the lidar's own frame then slices the floor ahead as a
# phantom wall and floats over real walls behind. These pin the fix.

from nav_stack.cloud_to_scan import level_rotation  # noqa: E402

SURVEY1_SLOPE = (0.0967, 0.0145)   # robot standing, z = a*x + b*y in the lidar frame


def test_level_rotation_of_a_flat_floor_is_identity():
    assert np.allclose(level_rotation(0.0, 0.0), np.eye(3))


def test_level_rotation_maps_the_floor_normal_to_vertical():
    a, b = SURVEY1_SLOPE
    n = np.array([-a, -b, 1.0]) / np.linalg.norm([-a, -b, 1.0])
    assert np.allclose(level_rotation(a, b) @ n, [0.0, 0.0, 1.0], atol=1e-9)


def test_level_rotation_is_a_proper_rotation():
    R = level_rotation(0.08, -0.03)
    assert np.allclose(R @ R.T, np.eye(3))
    assert np.isclose(np.linalg.det(R), 1.0)   # not a reflection


def test_levelling_flattens_a_tilted_floor():
    a, b = SURVEY1_SLOPE
    xs, ys = np.meshgrid(np.linspace(-10, 10, 21), np.linspace(-10, 10, 21))
    floor = np.column_stack([xs.ravel(), ys.ravel(), (a * xs + b * ys - 0.6).ravel()])
    assert (floor @ level_rotation(a, b).T)[:, 2].std() < 1e-9


def test_an_unlevelled_band_takes_the_floor_for_a_wall_and_levelling_does_not():
    # A floor 0.6 m below a sensor pitched as measured rises into a -0.3..0.8 m
    # band from ~3.1 m ahead. Unlevelled, the floor at 5 m lands in the scan as
    # a wall that does not exist; levelled, it is correctly dropped.
    a = SURVEY1_SLOPE[0]
    floor_ahead = [[5.0, 0.0, a * 5.0 - 0.6]]
    raw = scan_of(floor_ahead, band_lo=-0.3, band_hi=0.8)
    lev = scan_of(floor_ahead, band_lo=-0.3, band_hi=0.8, rotation=level_rotation(a, 0.0))
    assert not math.isinf(raw.ranges[bin_of(raw, 5.0, 0.0)])
    assert all(math.isinf(r) for r in lev.ranges)


def test_levelling_keeps_a_wall_the_tilt_would_have_lifted_out_of_the_band():
    # The mirror case, behind the robot: a wall point 0.75 m above the floor at
    # 8 m BEHIND sits below a sloping band unlevelled... and in it once levelled.
    a = SURVEY1_SLOPE[0]
    behind = [[-8.0, 0.0, a * -8.0 - 0.6 + 0.75]]
    raw = scan_of(behind, band_lo=-0.3, band_hi=0.8)
    lev = scan_of(behind, band_lo=-0.3, band_hi=0.8, rotation=level_rotation(a, 0.0))
    assert all(math.isinf(r) for r in raw.ranges)            # the wall, lost
    assert not math.isinf(lev.ranges[bin_of(lev, -8.0, 0.0)])  # the wall, kept


def test_no_rotation_is_the_old_behaviour():
    pts = [[2.0, 1.0, 0.5], [-3.0, 0.5, 0.1]]
    assert scan_of(pts).ranges == scan_of(pts, rotation=None).ranges


# ---- input watchdog (2026-11-10) --------------------------------------------

from nav_stack.cloud_to_scan import input_is_silent  # noqa: E402


def test_input_is_not_silent_while_clouds_arrive():
    assert not input_is_silent(last_rx=100.0, now=101.5, timeout_s=2.0)


def test_input_is_silent_after_the_timeout():
    """Three times on 2026-11-10 the node's subscription went stale: alive, at
    1-3% CPU, receiving nothing while the driver published and a fresh
    subscriber got every cloud. AMCL then never updated and the robot read lost."""
    assert input_is_silent(last_rx=100.0, now=102.5, timeout_s=2.0)


def test_a_node_that_never_received_counts_from_its_start():
    # last_rx is the start time until the first cloud: a driver that is still
    # coming up gets the full timeout before the subscription is recreated.
    assert not input_is_silent(last_rx=50.0, now=51.0, timeout_s=2.0)
    assert input_is_silent(last_rx=50.0, now=53.0, timeout_s=2.0)
