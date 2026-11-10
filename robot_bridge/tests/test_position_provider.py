import math
from datetime import datetime, timedelta, timezone

import pytest

from shared.schemas.maps import MapOdomTransform
from shared.schemas.telemetry import TelemetryFrame

from nav_link import PoseSample
from position_provider import (
    AmclPositionProvider,
    compose_map_pose,
    DeadReckoningPositionProvider,
    PositionProvider,
)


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


# RESET_POSITION on a bridge without nav (Task 8): "the robot is standing at
# (x, y, heading) on the map" is the map<-odom transform that sends the current
# odom pose there. Unambiguous once a frame has arrived; refused before.


@pytest.mark.parametrize("odom", [(0.0, 0.0, 0.0), (3.0, 4.0, math.pi / 2), (-1.5, 2.0, -2.5)])
def test_place_puts_the_current_pose_at_the_given_map_point(odom):
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(x=odom[0], y=odom[1], yaw_rad=odom[2]))
    assert p.place(7.0, -2.0, 135.0) is True
    pos = p.get_position()
    assert (round(pos.x_m, 6), round(pos.y_m, 6), round(pos.heading_deg, 6)) == (7.0, -2.0, 135.0)


def test_after_place_motion_is_carried_through_the_new_transform():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    p.update(_frame(x=1.0, y=1.0, yaw_rad=0.0))
    p.place(10.0, 0.0, 90.0)  # the robot's odom +x now points along map +y
    p.update(_frame(x=2.0, y=1.0, yaw_rad=0.0))  # one metre forward in odom
    pos = p.get_position()
    assert (round(pos.x_m, 6), round(pos.y_m, 6)) == (10.0, 1.0)


def test_place_before_any_frame_is_refused_and_changes_nothing():
    p = DeadReckoningPositionProvider(clock=_fixed_clock)
    assert p.place(7.0, -2.0, 135.0) is False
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


# -- AmclPositionProvider ------------------------------------------------------
#
# Quality has two inputs that must both agree for "localized": the sample's age
# and AMCL's own covariance. "estimated" is the wire's word for "usable but not
# to be trusted for fine work" (there is no "degraded" in PositionQuality).


class _Mono:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def _sample(x=1.0, y=2.0, yaw=0.0, cov_xy=0.05, cov_yaw=0.02, at=100.0):
    return PoseSample(x_m=x, y_m=y, yaw_rad=yaw, cov_xy=cov_xy, cov_yaw=cov_yaw, captured_at=at)


def _amcl(sample=None, clock=None, **kwargs):
    clock = clock or _Mono()
    box = {"sample": sample}
    provider = AmclPositionProvider(
        clock=clock, source=lambda: box["sample"],
        wall_clock=_fixed_clock, **kwargs,
    )
    return provider, clock, box


def test_amcl_reports_lost_before_any_sample():
    p, _, _ = _amcl(None)
    pos = p.get_position()
    assert pos.quality == "lost"
    assert pos.freshness == "missing"
    assert pos.provider == "slam"
    assert pos.accuracy_m is None


def test_amcl_reports_localized_for_a_fresh_confident_sample():
    p, _, _ = _amcl(_sample(x=3.0, y=-4.0, yaw=math.pi / 2, cov_xy=0.05))
    p.update(_frame())
    pos = p.get_position()
    assert pos.quality == "localized"
    assert pos.freshness == "live"
    assert (pos.x_m, pos.y_m) == (3.0, -4.0)
    assert round(pos.heading_deg, 6) == 90.0
    assert round(pos.accuracy_m, 6) == round(math.sqrt(0.05), 6)


def test_amcl_reports_estimated_for_a_fresh_but_uncertain_sample():
    # cov_xy 0.9 at age 0.0 -- the case age alone cannot see.
    p, _, _ = _amcl(_sample(cov_xy=0.9, at=100.0))
    pos = p.get_position()
    assert pos.quality == "estimated"
    assert pos.freshness == "live"


def test_amcl_covariance_exactly_at_the_limit_is_still_localized():
    p, _, _ = _amcl(_sample(cov_xy=0.25))
    assert p.get_position().quality == "localized"


def test_amcl_estimates_then_loses_as_the_sample_ages():
    p, clock, _ = _amcl(_sample(at=100.0))
    clock.t = 100.5
    assert p.get_position().quality == "localized"
    clock.t = 101.5
    pos = p.get_position()
    assert pos.quality == "estimated"
    assert pos.freshness == "stale"
    clock.t = 103.5
    pos = p.get_position()
    assert pos.quality == "lost"
    assert pos.freshness == "stale"
    # Past "lost" it stops claiming an accuracy it no longer has.
    assert pos.accuracy_m is None


def test_amcl_ageing_thresholds_follow_stale_after_s():
    p, clock, _ = _amcl(_sample(at=100.0), stale_after_s=2.0)
    clock.t = 101.5
    assert p.get_position().quality == "localized"
    clock.t = 103.0
    assert p.get_position().quality == "estimated"
    clock.t = 106.5
    assert p.get_position().quality == "lost"


def test_amcl_cov_limit_is_configurable():
    p, _, _ = _amcl(_sample(cov_xy=0.9), cov_xy_limit=1.0)
    assert p.get_position().quality == "localized"


def test_amcl_recovers_when_a_fresh_sample_arrives():
    p, clock, box = _amcl(_sample(at=100.0))
    clock.t = 110.0
    assert p.get_position().quality == "lost"
    box["sample"] = _sample(at=110.0)
    assert p.get_position().quality == "localized"


def test_amcl_get_provider_is_slam():
    p, _, _ = _amcl()
    assert p.get_provider() == "slam"


def test_amcl_update_does_not_raise_when_the_source_raises():
    def boom():
        raise RuntimeError("nav link exploded")

    p = AmclPositionProvider(clock=_Mono(), source=boom, wall_clock=_fixed_clock)
    p.update(_frame())  # the Protocol's hard rule: never raises on the telemetry path
    assert p.get_position().quality == "lost"


def test_amcl_update_does_not_raise_on_a_malformed_sample():
    for bad in ("garbage", 42, object(), _sample(x=float("nan")), _sample(cov_xy=float("inf")),
                _sample(yaw=float("nan")), _sample(at=float("nan"))):
        p, _, _ = _amcl(bad)
        p.update(_frame())
        assert p.get_position().quality == "lost"


def test_amcl_malformed_sample_keeps_the_previous_good_one_which_then_ages():
    p, clock, box = _amcl(_sample(x=5.0, at=100.0))
    assert p.get_position().x_m == 5.0
    box["sample"] = "garbage"
    clock.t = 101.5
    pos = p.get_position()
    assert pos.x_m == 5.0
    assert pos.quality == "estimated"


def test_amcl_get_position_does_not_raise_when_the_source_raises_later():
    calls = {"n": 0}

    def flaky():
        calls["n"] += 1
        if calls["n"] > 1:
            raise RuntimeError("gone")
        return _sample()

    p = AmclPositionProvider(clock=_Mono(), source=flaky, wall_clock=_fixed_clock)
    assert p.get_position().quality == "localized"
    assert p.get_position().quality == "localized"  # last good sample still fresh


def test_amcl_heading_is_normalised_into_zero_to_360():
    p, _, _ = _amcl(_sample(yaw=-math.pi / 2))
    assert round(p.get_position().heading_deg, 6) == 270.0


def test_amcl_set_map_origin_does_not_shift_the_reported_pose():
    # AMCL already reports in the map frame; passing it through map<-odom would
    # transform it twice. The operator places the robot via AMCL's initial pose.
    p, _, _ = _amcl(_sample(x=1.0, y=2.0, yaw=0.0))
    p.set_map_origin(_transform(dx=10.0, dy=20.0, dyaw=90.0))
    pos = p.get_position()
    assert (pos.x_m, pos.y_m, round(pos.heading_deg, 6)) == (1.0, 2.0, 0.0)


def test_amcl_reset_origin_is_a_no_op_for_the_pose():
    p, _, _ = _amcl(_sample(x=1.0, y=2.0))
    p.reset_origin()
    pos = p.get_position()
    assert (pos.x_m, pos.y_m) == (1.0, 2.0)
    assert pos.quality == "localized"


def test_amcl_updated_at_is_when_the_pose_was_taken_not_when_it_was_asked():
    p, clock, _ = _amcl(_sample(at=100.0))
    clock.t = 102.0
    pos = p.get_position()
    assert pos.updated_at == (_fixed_clock() - timedelta(seconds=2.0)).isoformat()


def test_amcl_still_implements_the_protocol():
    assert isinstance(AmclPositionProvider(clock=_Mono(), source=lambda: None), PositionProvider)


# -- a standing robot (final review C1) ----------------------------------------
#
# AMCL publishes /amcl_pose only once the robot has moved update_min_d / _a.
# The relay child therefore also reports map -> base_link from TF at 10 Hz, with
# unchanged values while the robot stands. Fed through NavLink exactly as the
# child's lines arrive, that steady stream must keep the robot "localized" --
# and a stream that stops must still go "lost".


def _pose_line(x=1.0, y=2.0, yaw=0.3, cov_xy=0.04, cov_yaw=0.01):
    import json
    return (json.dumps({"pose": {"x": x, "y": y, "yaw": yaw, "cov_xy": cov_xy,
                                 "cov_yaw": cov_yaw, "t": 0.0}}) + "\n").encode()


def test_a_standing_robot_with_a_steady_tf_pose_stream_stays_localized():
    from nav_link import NavLink

    clock = _Mono(100.0)
    link = NavLink(spawn=None, clock=clock)
    p = AmclPositionProvider(clock=clock, source=lambda: link.last_pose, wall_clock=_fixed_clock)
    for _ in range(300):  # 30 s standing still at 10 Hz, values never change
        link._handle(_pose_line())
        p.update(None)
        assert p.get_position().quality == "localized"
        clock.t += 0.1
    pos = p.get_position()
    assert (pos.x_m, pos.y_m) == (1.0, 2.0)


def test_a_tf_pose_stream_that_stops_still_goes_lost():
    from nav_link import NavLink

    clock = _Mono(100.0)
    link = NavLink(spawn=None, clock=clock)
    p = AmclPositionProvider(clock=clock, source=lambda: link.last_pose, wall_clock=_fixed_clock)
    for _ in range(20):
        link._handle(_pose_line())
        clock.t += 0.1
    assert p.get_position().quality == "localized"
    clock.t += 1.5
    assert p.get_position().quality == "estimated"
    clock.t += 2.0
    assert p.get_position().quality == "lost"
