import math
from datetime import datetime, timezone

from shared.schemas.maps import MapOdomTransform
from shared.schemas.telemetry import TelemetryFrame

from position_provider import compose_map_pose, DeadReckoningPositionProvider, PositionProvider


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


def _frame(x=0.0, y=0.0, z=0.0, yaw_rad=0.0, freshness="live"):
    zeros = (0.0, 0.0, 0.0)
    return TelemetryFrame(
        robot_id="robot-dev-01", site_id="site-dev", robot_type="quad",
        pos_body=(x, y, z), vel_body=zeros, acc_body=zeros,
        omega_body=zeros, ori_body=(0.0, 0.0, yaw_rad),
        jpos_leg=[], jvel_leg=[], jtau_leg=[],
        grf_left=zeros, grf_right=zeros,
        speed_ratio=50, battery_percent=None,
        obstacle_avoidance_enabled=True, grpc_freshness=freshness,
        captured_at="2026-09-15T00:00:00Z",
    )


def _fixed_clock():
    return datetime(2026, 9, 15, tzinfo=timezone.utc)


def test_reports_missing_before_any_frame():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    pos = p.get_position()
    assert pos.freshness == "missing"
    assert pos.x_m == 0.0
    assert pos.provider == "dead_reckoning"
    # NOT "estimated" -- before the first frame there is nothing to estimate
    # from, so the (0, 0, 0deg) origin is fabricated. "estimated" would let a
    # quality-gated consumer trust it; "lost" is the same "don't trust this"
    # signal a SLAM provider would give after losing lock, deliberately
    # reused rather than inventing a fourth quality value.
    assert pos.quality == "lost"


def test_passes_pos_body_through_with_no_transform():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(x=3.0, y=4.0, z=0.25))
    pos = p.get_position()
    assert (pos.x_m, pos.y_m, pos.z_m) == (3.0, 4.0, 0.25)


def test_converts_ori_body_yaw_radians_to_heading_degrees():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(yaw_rad=math.pi / 2))
    assert round(p.get_position().heading_deg, 6) == 90.0


def test_accuracy_is_never_fabricated():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame())
    assert p.get_position().accuracy_m is None


def test_freshness_tracks_the_frame():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(freshness="stale"))
    assert p.get_position().freshness == "stale"


def test_reset_origin_makes_the_current_pose_the_map_origin():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(x=3.0, y=4.0, yaw_rad=math.pi / 2))
    p.reset_origin()
    pos = p.get_position()
    assert round(pos.x_m, 6) == 0.0
    assert round(pos.y_m, 6) == 0.0
    assert round(pos.heading_deg, 6) == 0.0


def test_after_reset_further_motion_is_relative_to_the_new_origin():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(x=3.0, y=4.0))
    p.reset_origin()
    p.update(_frame(x=4.0, y=4.0))
    pos = p.get_position()
    assert (round(pos.x_m, 6), round(pos.y_m, 6)) == (1.0, 0.0)


def test_reset_origin_before_any_frame_leaves_identity():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.reset_origin()
    p.update(_frame(x=2.0, y=0.0))
    assert round(p.get_position().x_m, 6) == 2.0


def test_set_map_origin_places_the_robot_at_a_known_point():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(x=0.0, y=0.0))
    p.set_map_origin(_transform(dx=10.0, dy=20.0))
    pos = p.get_position()
    assert (round(pos.x_m, 6), round(pos.y_m, 6)) == (10.0, 20.0)


def test_get_provider_reports_dead_reckoning():
    assert DeadReckoningPositionProvider(clock=_fixed_clock).get_provider() == "dead_reckoning"


def test_dead_reckoning_provider_satisfies_the_protocol():
    # No mypy runs anywhere in this project, so nothing else would catch a
    # renamed or dropped method. runtime_checkable only verifies method
    # presence, which is exactly the drift worth catching here.
    assert isinstance(DeadReckoningPositionProvider(), PositionProvider)
