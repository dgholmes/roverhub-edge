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
