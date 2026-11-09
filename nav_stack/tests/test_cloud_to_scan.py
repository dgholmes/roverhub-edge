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
