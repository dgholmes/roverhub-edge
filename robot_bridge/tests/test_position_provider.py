import math

from shared.schemas.maps import MapOdomTransform

from position_provider import compose_map_pose


def _transform(dx=0.0, dy=0.0, dyaw=0.0):
    return MapOdomTransform(
        dx_m=dx, dy_m=dy, dyaw_deg=dyaw,
        set_by="operator", set_at="2026-09-15T00:00:00Z",
    )


def test_no_transform_is_identity():
    assert compose_map_pose(None, 3.0, 4.0, 90.0) == (3.0, 4.0, 90.0)


def test_pure_translation_shifts_without_rotating():
    x, y, h = compose_map_pose(_transform(dx=10.0, dy=-5.0), 3.0, 4.0, 90.0)
    assert (round(x, 6), round(y, 6)) == (13.0, -1.0)
    assert round(h, 6) == 90.0


def test_ninety_degree_rotation_maps_x_axis_onto_y_axis():
    x, y, h = compose_map_pose(_transform(dyaw=90.0), 1.0, 0.0, 0.0)
    assert round(x, 6) == 0.0
    assert round(y, 6) == 1.0
    assert round(h, 6) == 90.0


def test_heading_wraps_into_zero_to_360():
    _, _, h = compose_map_pose(_transform(dyaw=90.0), 0.0, 0.0, 300.0)
    assert round(h, 6) == 30.0


def test_negative_heading_wraps_positive():
    _, _, h = compose_map_pose(_transform(dyaw=-45.0), 0.0, 0.0, 10.0)
    assert round(h, 6) == 325.0


def test_rotation_then_translation_order_matters():
    # The odom translation is rotated first, then offset -- not the reverse.
    x, y, _ = compose_map_pose(_transform(dx=1.0, dy=0.0, dyaw=90.0), 2.0, 0.0, 0.0)
    assert (round(x, 6), round(y, 6)) == (1.0, 2.0)


def test_generic_angle_pins_the_rotation_cross_terms():
    # Every other test above leaves y_m at 0 whenever dyaw is non-zero, so the
    # SIGN of the y*sin cross term is never exercised -- flipping it would
    # leave all of them green. This case uses a non-orthogonal angle with both
    # coordinates non-zero, so every term of the rotation matrix contributes.
    #
    # Expected values computed independently of this module:
    #   c, s = cos(30 deg), sin(30 deg)
    #   x = 1.0 + 2.0*c - 3.0*s =  1.232051
    #   y = -2.0 + 2.0*s + 3.0*c =  1.598076
    # A sign flip on either cross term yields 4.232051 / -3.598076 instead,
    # so this assertion discriminates rather than merely coinciding.
    x, y, h = compose_map_pose(_transform(dx=1.0, dy=-2.0, dyaw=30.0), 2.0, 3.0, 0.0)
    assert (round(x, 6), round(y, 6)) == (1.232051, 1.598076)
    assert round(h, 6) == 30.0
