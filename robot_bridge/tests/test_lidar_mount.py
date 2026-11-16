"""lidar_mount: moving a pose between base_link and the scan's frame (2026-11-13).

The relay's flows are tested over these in test_nav_relay_localise,
test_nav_relay_idle and test_nav_relay_walk; here is the arithmetic, and why
it matters: a turn on the spot moves the lidar along a chord round base_link.
"""
import math

import pytest

from lidar_mount import MOUNT_MISSING, base_from_scan, compose, inverse, mount_or_none, scan_from_base

# nav.launch.py's base_link -> livox_level, measured 2026-11-13.
MOUNT = (0.234, 0.015, 0.0)
D = math.hypot(MOUNT[0], MOUNT[1])


def _gap(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def test_the_identity_changes_nothing_not_even_the_last_bit():
    pose = (2.0, 2.5, 0.4)
    assert scan_from_base(pose, (0.0, 0.0, 0.0)) == pose
    assert base_from_scan(pose, (0.0, 0.0, 0.0)) == pose


def test_compose_with_the_inverse_is_the_identity():
    for a in [(1.0, -2.0, 0.3), (0.234, 0.015, 0.0), (-3.0, 4.0, math.pi - 0.01), (0.0, 0.0, -2.5)]:
        assert compose(a, inverse(a)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
        assert compose(inverse(a), a) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


@pytest.mark.parametrize("base", [(0.0, 0.0, 0.0), (3.1, -1.4, 0.7), (-5.0, 2.0, -2.9), (1.0, 1.0, math.pi)])
@pytest.mark.parametrize("mount", [MOUNT, (0.234, 0.015, math.radians(-1.0)), (-0.1, 0.2, 0.5)])
def test_base_to_scan_and_back_is_a_round_trip(base, mount):
    there = scan_from_base(base, mount)
    back = base_from_scan(there, mount)
    assert back[:2] == pytest.approx(base[:2], abs=1e-12)
    assert math.cos(back[2] - base[2]) == pytest.approx(1.0, abs=1e-12)
    # and the other way round
    again = scan_from_base(base_from_scan(there, mount), mount)
    assert again[:2] == pytest.approx(there[:2], abs=1e-12)


def test_the_scan_frame_is_ahead_of_base_link_in_the_direction_it_faces():
    facing_y = (1.0, 2.0, math.pi / 2)
    assert scan_from_base(facing_y, MOUNT) == pytest.approx((1.0 - 0.015, 2.0 + 0.234, math.pi / 2))
    assert scan_from_base((0.0, 0.0, 0.0), MOUNT) == pytest.approx(MOUNT)


@pytest.mark.parametrize("turn_deg", [15.0, 45.0, 90.0, 180.0])
def test_a_turn_on_the_spot_moves_the_lidar_by_the_chord(turn_deg):
    """base_link turns in place by theta: the lidar moves 2 d sin(theta/2).
    Treating the scan's pose as base_link's is wrong by exactly that much --
    0.33 m at 90 deg and 0.47 m at 180, the walk check's stops."""
    theta = math.radians(turn_deg)
    before, after = (4.0, -1.0, 0.3), (4.0, -1.0, 0.3 + theta)
    lidar_before, lidar_after = scan_from_base(before, MOUNT), scan_from_base(after, MOUNT)
    chord = 2.0 * D * math.sin(theta / 2.0)
    assert _gap(lidar_before, lidar_after) == pytest.approx(chord)
    # The robot did not move; a scan pose read as base_link says it did.
    assert _gap(after, lidar_after) == pytest.approx(D)
    assert _gap(base_from_scan(lidar_after, MOUNT), after) == pytest.approx(0.0, abs=1e-12)


def test_the_chord_at_the_measured_mount():
    assert 2 * D * math.sin(math.radians(45.0)) == pytest.approx(0.331, abs=0.001)
    assert 2 * D * math.sin(math.radians(90.0)) == pytest.approx(0.469, abs=0.001)


@pytest.mark.parametrize("bad", [None, (0.1, 0.2), (0.1, float("nan"), 0.0), (0.1, 0.0, float("inf")),
                                 ("a", 0.0, 0.0), 7])
def test_a_mount_that_is_missing_or_not_finite_is_none(bad):
    assert mount_or_none(bad) is None


def test_a_mount_is_three_floats():
    assert mount_or_none((0, 1, 0)) == (0.0, 1.0, 0.0)
    assert MOUNT_MISSING == "no_lidar_tf"
