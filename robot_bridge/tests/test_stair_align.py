"""stair_align: line up on a flight on any landing (2026-12-12).

The PICT staircase (stairs-0-1-1, map of 2026-12-11): flight 1 from
(-5.573, -1.332, 0) to (-5.035, -4.62, 1.97), 12 risers of ~0.164 m; the
landing to (-3.757, -4.422) -- 1.29 m centre to centre between the flights,
the map's landing width 1.798 m taken as its DEPTH beyond the risers; flight
2 to (-4.156, -1.001, 3.99). A switchback: flight 2 climbs back the way
flight 1 came.
"""
import math

import pytest

from stair_align import (
    AlignmentLoop,
    AlignmentPlan,
    AlignmentRefusal,
    FreeSpace,
    Footprint,
    StairTarget,
    Straight,
    TurnInPlace,
    alignment_error,
    execute,
    plan_alignment,
)

F1_TOP = (-5.035, -4.62)
H1 = math.atan2(-4.62 + 1.332, -5.035 + 5.573)
F2_BOT = (-3.757, -4.422)
H2 = math.atan2(-1.001 + 4.422, -4.156 + 3.757)


def _rect(cx, cy, hd, u0, u1, v0, v1):
    c, s = math.cos(hd), math.sin(hd)
    return [(cx + c * u - s * v, cy + s * u + c * v) for u, v in [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]]


def _pict_landing(depth):
    """The landing past flight 1's top, spanning both flights (each ~1.25 m wide)."""
    c, s = math.cos(H1), math.sin(H1)
    dx, dy = F2_BOT[0] - F1_TOP[0], F2_BOT[1] - F1_TOP[1]
    v2 = -dx * s + dy * c
    lo, hi = min(0.0, v2) - 0.62, max(0.0, v2) + 0.62
    return _rect(F1_TOP[0], F1_TOP[1], H1, 0.0, depth, lo, hi)


def _off_flight_1(u=0.45):
    return (F1_TOP[0] + u * math.cos(H1), F1_TOP[1] + u * math.sin(H1), H1)


def _check(plan, start, target, *, lat_tol=0.08, yaw_tol_deg=3.0):
    assert isinstance(plan, AlignmentPlan), plan
    end = execute(start, plan.primitives)
    along, lat, dyaw = alignment_error(end, target, plan.standoff_m)
    assert abs(along) <= 0.02 and abs(lat) <= lat_tol and abs(math.degrees(dyaw)) <= yaw_tol_deg
    assert 0.43 - 1e-6 <= plan.standoff_m <= 0.55 + 1e-6
    for p in plan.primitives:
        assert isinstance(p, (TurnInPlace, Straight))
        if isinstance(p, Straight) and p.distance_m < 0:
            assert -p.distance_m <= 0.40 + 1e-9
    return end


def test_open_floor_squares_up_on_the_centre_line():
    """Plenty of room: walk to a staging point on the centre line, turn there,
    walk straight in."""
    fs = FreeSpace.from_polygons([_rect(0, 0, 0, -1.0, 4.0, -2.5, 2.5)])
    target = StairTarget(4.0, 0.3, 0.0)               # first riser at x = 4 (flight beyond is blocked)
    start = (0.5, -1.2, math.radians(70))
    plan = plan_alignment(start, target, fs)
    _check(plan, start, target)
    assert plan.kind == "square-up"
    assert plan.standoff_m == pytest.approx(0.55)
    assert isinstance(plan.primitives[-1], Straight) and plan.primitives[-1].distance_m > 0


def test_already_aligned_needs_nothing():
    fs = FreeSpace.from_polygons([_rect(0, 0, 0, -1.0, 4.0, -2.5, 2.5)])
    target = StairTarget(4.0, 0.0, 0.0)
    plan = plan_alignment((3.45, 0.01, math.radians(0.5)), target, fs)
    assert isinstance(plan, AlignmentPlan) and plan.kind == "none" and plan.primitives == ()


@pytest.mark.parametrize("depth", [1.8, 1.29])
def test_pict_switchback_landing(depth):
    fs = FreeSpace.from_polygons([_pict_landing(depth)], resolution=0.02)
    target = StairTarget(F2_BOT[0], F2_BOT[1], H2)
    start = _off_flight_1()
    plan = plan_alignment(start, target, fs)
    end = _check(plan, start, target)
    # it turned round: the robot came up facing H1, leaves facing H2 (~180 deg)
    assert abs(math.degrees(math.atan2(math.sin(end[2] - start[2]), math.cos(end[2] - start[2])))) > 170


def test_right_angle_landing():
    """Flight 2 turns 90 deg left off a 1.2 x 1.2 m landing."""
    land = _rect(0, 0, 0, 0.0, 1.2, -0.6, 0.6)
    fs = FreeSpace.from_polygons([land], resolution=0.02)
    start = (0.43, 0.0, 0.0)                          # just off flight 1 (which climbed along +x)
    target = StairTarget(0.6, 0.6, math.pi / 2)       # flight 2 starts on the landing's left edge
    plan = plan_alignment(start, target, fs)
    _check(plan, start, target)


def test_tiny_switchback_landing_09m():
    """A 0.9 m deep switchback landing: the body's turning diagonal is 0.845 m,
    so a turn fits only near the landing's middle line and only with a 1 cm
    margin; the planner must find that band (and shrink the standoff)."""
    fs = FreeSpace.from_polygons([_pict_landing(0.9)], resolution=0.01)
    target = StairTarget(F2_BOT[0], F2_BOT[1], H2)
    start = _off_flight_1(0.43)
    plan = plan_alignment(start, target, fs, footprint=Footprint(margin=0.01))
    _check(plan, start, target)
    assert plan.standoff_m < 0.55


def test_tiny_landing_refuses_with_the_default_margin():
    """With the default 2 cm margin the inflated diagonal is 0.90 m: it cannot
    turn on a 0.9 m landing, and says so before moving."""
    fs = FreeSpace.from_polygons([_pict_landing(0.9)], resolution=0.01)
    res = plan_alignment(_off_flight_1(0.43), StairTarget(F2_BOT[0], F2_BOT[1], H2), fs)
    assert isinstance(res, AlignmentRefusal) and res.reason == "no_plan"
    assert "0.90 m clear disc" in res.detail


def test_impossible_landing_refuses():
    """0.8 m deep: less than the body's own turning diagonal (0.845 m)."""
    fs = FreeSpace.from_polygons([_pict_landing(0.8)], resolution=0.01)
    res = plan_alignment(_off_flight_1(0.40), StairTarget(F2_BOT[0], F2_BOT[1], H2), fs,
                         footprint=Footprint(margin=0.0))
    assert isinstance(res, AlignmentRefusal)
    assert res.reason in ("no_plan", "goal_does_not_fit")


def test_goal_does_not_fit_refuses():
    """Something 0.6 m before the riser (free space ends at x = 3.4, the riser
    at 4.0): no standoff down to 0.43 m fits."""
    fs = FreeSpace.from_polygons([_rect(0, 0, 0, -2.0, 3.4, -1, 1)])
    res = plan_alignment((1.0, 0.0, 0.0), StairTarget(4.0, 0.0, 0.0), fs)
    assert isinstance(res, AlignmentRefusal) and res.reason == "goal_does_not_fit"


def test_small_lateral_error_in_a_tight_spot_is_corrected():
    """Square to the flight but 0.15 m off the centre line, in a strip just
    1.0 m deep: turn-walk-turn sized to fit (or a shuffle)."""
    fs = FreeSpace.from_polygons([_rect(0, 0, 0, 0.0, 1.0, -0.8, 0.8)], resolution=0.01)
    target = StairTarget(1.0, 0.0, 0.0)
    start = (1.0 - 0.5, 0.15, 0.0)
    plan = plan_alignment(start, target, fs)
    _check(plan, start, target)


def test_closed_loop_converges_with_execution_errors():
    fs = FreeSpace.from_polygons([_pict_landing(1.8)], resolution=0.02)
    target = StairTarget(F2_BOT[0], F2_BOT[1], H2)
    pose = _off_flight_1()
    loop = AlignmentLoop(fs, max_iterations=4)
    for _ in range(5):
        dec = loop.update(pose, target)
        if dec.status != "replan":
            break
        pose = execute(pose, dec.plan.primitives, turn_error=0.04, straight_error=-0.05, drift_rad=math.radians(2))
    assert dec.status == "done", dec
    assert abs(dec.lateral_m) <= 0.08 and abs(dec.yaw_deg) <= 3.0


def test_closed_loop_gives_up_after_its_iterations():
    fs = FreeSpace.from_polygons([_pict_landing(1.8)], resolution=0.02)
    target = StairTarget(F2_BOT[0], F2_BOT[1], H2)
    pose = _off_flight_1()
    loop = AlignmentLoop(fs, max_iterations=2)
    for _ in range(4):
        dec = loop.update(pose, target)
        if dec.status != "replan":
            break
        # a robot that always ends 0.2 m to the side
        pose = execute(pose, dec.plan.primitives)
        pose = (pose[0] + 0.2 * math.cos(H2 + math.pi / 2), pose[1] + 0.2 * math.sin(H2 + math.pi / 2), pose[2])
    assert dec.status == "refuse" and dec.refusal.reason == "iterations_exhausted"


def test_target_from_a_body_frame_detection():
    class Det:
        edge_xy = (1.0, 0.2)
        heading_rad = 0.1

    t = StairTarget.from_detection(Det(), (2.0, 3.0, math.pi / 2))
    assert t.x == pytest.approx(2.0 - 0.2) and t.y == pytest.approx(4.0)
    assert t.heading_rad == pytest.approx(math.pi / 2 + 0.1)
    down = StairTarget.from_detection(Det(), (0, 0, 0), going_down=True)
    assert down.heading_rad == pytest.approx(0.1 - math.pi)
