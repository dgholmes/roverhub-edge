"""stair_align: line up on a flight on any landing (2026-12-12).

The PICT staircase (stairs-0-1-1, map of 2026-12-11): flight 1 from
(-5.573, -1.332, 0) to (-5.035, -4.62, 1.97), 12 risers of ~0.164 m; the
landing to (-3.757, -4.422) -- 1.29 m centre to centre between the flights,
the map's landing width 1.798 m taken as its DEPTH beyond the risers; flight
2 to (-4.156, -1.001, 3.99). A switchback: flight 2 climbs back the way
flight 1 came.
"""
import math

import numpy as np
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


def _swept_ok(start, primitives, fs, length=0.76, width=0.37):
    """Independent of the planner's own checker: walk every primitive in 1 deg /
    1 cm steps and test the bare body rectangle (no margin), outline every 1 cm
    plus its centre, against the free space."""
    hl, hw = length / 2, width / 2
    xs, ys = np.arange(-hl, hl + 1e-9, 0.01), np.arange(-hw, hw + 1e-9, 0.01)
    outline = np.concatenate([np.column_stack([xs, np.full_like(xs, -hw)]), np.column_stack([xs, np.full_like(xs, hw)]),
                              np.column_stack([np.full_like(ys, -hl), ys]), np.column_stack([np.full_like(ys, hl), ys]),
                              [[0.0, 0.0]]])

    def free_at(x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = np.column_stack([x + c * outline[:, 0] - s * outline[:, 1], y + s * outline[:, 0] + c * outline[:, 1]])
        return bool(fs.free(pts).all())

    x, y, yaw = start
    assert free_at(x, y, yaw)
    for p in primitives:
        if isinstance(p, TurnInPlace):
            n = max(1, int(abs(math.degrees(p.delta_rad))))
            for i in range(1, n + 1):
                assert free_at(x, y, yaw + p.delta_rad * i / n), f"turn sweeps out at {(x, y)}"
            yaw += p.delta_rad
        else:
            n = max(1, int(abs(p.distance_m) / 0.01))
            for i in range(1, n + 1):
                d = p.distance_m * i / n
                assert free_at(x + d * math.cos(yaw), y + d * math.sin(yaw), yaw), "straight leaves free space"
            x, y = x + p.distance_m * math.cos(yaw), y + p.distance_m * math.sin(yaw)
    return True


def _check(plan, start, target, *, lat_tol=0.08, yaw_tol_deg=3.0, fs=None):
    assert isinstance(plan, AlignmentPlan), plan
    if fs is not None:
        assert _swept_ok(start, plan.primitives, fs)
    end = execute(start, plan.primitives)
    along, lat, dyaw = alignment_error(end, target, plan.standoff_m)
    assert abs(along) <= 0.02 and abs(lat) <= lat_tol and abs(math.degrees(dyaw)) <= yaw_tol_deg
    assert 0.43 - 1e-6 <= plan.standoff_m <= 0.90 + 1e-6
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
    _check(plan, start, target, fs=fs)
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
    end = _check(plan, start, target, fs=fs)
    # it turned round: the robot came up facing H1, leaves facing H2 (~180 deg)
    assert abs(math.degrees(math.atan2(math.sin(end[2] - start[2]), math.cos(end[2] - start[2])))) > 170


def test_right_angle_landing():
    """Flight 2 turns 90 deg left off a 1.2 x 1.2 m landing."""
    land = _rect(0, 0, 0, 0.0, 1.2, -0.6, 0.6)
    fs = FreeSpace.from_polygons([land], resolution=0.02)
    start = (0.43, 0.0, 0.0)                          # just off flight 1 (which climbed along +x)
    target = StairTarget(0.6, 0.6, math.pi / 2)       # flight 2 starts on the landing's left edge
    plan = plan_alignment(start, target, fs)
    _check(plan, start, target, fs=fs)


def test_tiny_switchback_landing_09m():
    """A 0.9 m deep switchback landing: the body's turning diagonal is 0.845 m,
    so a turn fits only near the landing's middle line and only with a 1 cm
    margin; the planner must find that band (and shrink the standoff)."""
    fs = FreeSpace.from_polygons([_pict_landing(0.9)], resolution=0.01)
    target = StairTarget(F2_BOT[0], F2_BOT[1], H2)
    start = _off_flight_1(0.43)
    plan = plan_alignment(start, target, fs, footprint=Footprint(margin=0.01))
    _check(plan, start, target, fs=fs)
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
    _check(plan, start, target, fs=fs)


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


def test_lattice_search_alone_plans_a_valid_shuffle():
    """The bounded lattice (shuffles / three-point turns) is the planner's last
    resort and no scenario above reaches it, so run it directly. Facing away
    from the flight, 6 cm off the middle of a 0.95 m strip: the full turn
    (0.90 m disc) does not fit where it stands, so it must back up, turn a
    little, back up again and turn round there. Every swept pose is checked
    independently of the planner."""
    from stair_align import AlignParams, _Checker, _lattice
    fs = FreeSpace.from_polygons([_rect(0, 0, 0, -1.5, 1.2, -0.475, 0.475)], resolution=0.01)
    target = StairTarget(1.2, 0.0, 0.0)
    start = (0.0, 0.06, math.pi)
    plan = _lattice(_Checker(fs, Footprint()), start, (1.2 - 0.55, 0.0, 0.0), 0.55, AlignParams())
    assert plan is not None and plan.kind == "lattice"
    assert sum(isinstance(p, Straight) and p.distance_m < 0 for p in plan.primitives) >= 2
    _check(plan, start, target, fs=fs)


# --- larger standoffs and the approach (2026-12-12: PICT 3F, map v8) --------------------------------

def _top(blocked_back, obstacles=()):
    """Level floor up to a top edge at x = 4.0 (facing +x), 2 m wide, with the
    last `blocked_back` m before the edge not free (the backend's stairwell
    burn plus the stored grid), and `obstacles` (x0, x1, y0, y1) cut out."""
    def pred(xx, yy):
        free = (xx >= 0.0) & (xx < 4.0 - blocked_back) & (np.abs(yy) <= 1.0)
        for x0, x1, y0, y1 in obstacles:
            free &= ~((xx >= x0) & (xx <= x1) & (yy >= y0) & (yy <= y1))
        return free
    return FreeSpace.from_predicate(pred, (-0.1, -1.1, 4.5, 1.1), resolution=0.01)


def test_a_top_blocked_0_18_m_before_the_edge_lines_up_further_back():
    """No standoff from 0.55 down to 0.43 m fits (the body's front, 0.40 m
    ahead of its centre, reaches the blocked strip): the first larger one,
    0.60 m, with and without the approach check (the strip is exempt)."""
    from stair_align import AlignParams, Approach
    fs = _top(0.18)
    target = StairTarget(4.0, 0.0, 0.0)
    start = (1.5, 0.2, 0.3)
    for approach in (None, Approach.for_flight(1.1)):
        plan = plan_alignment(start, target, fs, approach=approach)
        assert isinstance(plan, AlignmentPlan), plan
        assert plan.standoff_m == pytest.approx(0.60)
        _check(plan, start, target, fs=fs)
    # Capped at 0.55 m (the planner before the larger standoffs): refused, naming the range.
    res = plan_alignment(start, target, fs, params=AlignParams(max_standoff_m=0.55))
    assert isinstance(res, AlignmentRefusal) and res.reason == "goal_does_not_fit"
    assert "between 0.43 and 0.55 m" in res.detail


def test_the_preferred_standoffs_still_win_when_they_fit():
    """0.12 m blocked: 0.55 m fits exactly as before, never a larger one."""
    fs = _top(0.12)
    plan = plan_alignment((1.5, 0.2, 0.3), StairTarget(4.0, 0.0, 0.0), fs)
    assert isinstance(plan, AlignmentPlan) and plan.standoff_m == pytest.approx(0.55)


def test_nothing_fits_names_the_whole_range_tried():
    fs = FreeSpace.from_polygons([_rect(0, 0, 0, -2.0, 2.9, -1, 1)])
    res = plan_alignment((1.0, 0.0, 0.0), StairTarget(4.0, 0.0, 0.0), fs)
    assert isinstance(res, AlignmentRefusal) and res.reason == "goal_does_not_fit"
    assert "between 0.43 and 0.90 m" in res.detail and "0.55 m preferred" in res.detail


def test_a_blocked_straight_in_to_the_edge_does_not_count():
    """Something on the level floor between the larger standoffs and the
    edge (x 3.60-3.70): the goals at 0.85 / 0.90 m fit, but walking straight
    from them to the edge would hit it -- refused as approach_blocked with
    the check, planned at 0.85 m without it."""
    from stair_align import Approach
    fs = _top(0.18, obstacles=[(3.60, 3.70, -0.1, 0.1)])
    target = StairTarget(4.0, 0.0, 0.0)
    res = plan_alignment((1.5, 0.0, 0.0), target, fs, approach=Approach.for_flight(1.1))
    assert isinstance(res, AlignmentRefusal) and res.reason == "approach_blocked", res
    plan = plan_alignment((1.5, 0.0, 0.0), target, fs)
    assert isinstance(plan, AlignmentPlan) and plan.standoff_m == pytest.approx(0.85)


def test_the_loop_aims_at_the_standoff_it_chose():
    from stair_align import Approach, first_fitting_standoff
    fs = _top(0.18)
    target = StairTarget(4.0, 0.0, 0.0)
    assert first_fitting_standoff(target, fs, approach=Approach.for_flight(1.1)) == pytest.approx(0.60)
    loop = AlignmentLoop(fs, approach=Approach.for_flight(1.1))
    pose = (1.5, 0.2, 0.3)
    for _ in range(3):
        d = loop.update(pose, target)
        if d.status == "done":
            break
        assert d.status == "replan"
        pose = execute(pose, d.plan.primitives)
    assert d.status == "done" and loop.standoff == pytest.approx(0.60)


def _riser_blocked_space(cut=0.45):
    """Open floor before a flight whose edge is at x=0 (facing +x), with the
    grid blocking everything from `cut` m before the edge on."""
    return FreeSpace.from_predicate(lambda x, y: (x < -cut) & (np.abs(y) < 1.5), (-4.0, -2.0, 1.0, 2.0), resolution=0.02)


def test_the_planner_starts_from_where_the_robot_stands_even_if_the_grid_says_blocked():
    # 2026-12-13, PICT: 0.25 m into a line-up the grid put the riser under the body's front.
    import stair_align as sa
    space = _riser_blocked_space(cut=0.95)
    start = (-1.2, 0.3, 0.0)            # front at -0.80: past the grid's cut
    assert not sa._Checker(space, sa.Footprint()).poses_free(np.array([start]))
    res = sa.plan_alignment(start, sa.StairTarget(0.0, 0.0, 0.0), space)
    assert not (isinstance(res, sa.AlignmentRefusal) and res.reason == "start_not_free")


def test_a_walked_line_up_that_is_close_enough_goes_when_no_further_plan_is_found():
    import stair_align as sa
    target = sa.StairTarget(0.0, 0.0, 0.0)
    nothing = FreeSpace.from_predicate(lambda x, y: x < -9.0, (-4.0, -2.0, 1.0, 2.0), resolution=0.02)
    loop = sa.AlignmentLoop(nothing)
    loop.standoff = 0.55                 # a line-up was walked
    close = loop.update((-0.60, 0.10, math.radians(5.0)), target, seen=True)   # a detector saw the flight
    assert close.status == "done"
    loop = sa.AlignmentLoop(nothing)
    loop.standoff = 0.55
    assert loop.update((-0.60, 0.30, 0.0), target).status == "refuse"       # 0.30 m off the centre line
    assert sa.AlignmentLoop(nothing).update((-0.60, 0.12, math.radians(6.0)), target).status == "refuse"   # nothing walked yet


def test_a_blocked_straight_in_is_planned_without_the_check_on_a_climb_up():
    """2026-12-13, PICT: the grid read the bottom steps as blocked and the
    climb was refused approach_blocked. Up: planned without the check."""
    from stair_align import Approach
    fs = _top(0.18, obstacles=[(3.60, 3.70, -0.1, 0.1)])
    target = StairTarget(4.0, 0.0, 0.0)
    res = plan_alignment((1.5, 0.0, 0.0), target, fs, approach=Approach.for_flight(1.1, required=False))
    assert isinstance(res, AlignmentPlan), res


def _tries_used_up(pose_off, seen=True):
    """An AlignmentLoop whose tries are used up after walking a line-up
    (standoff 0.55), asked once more with the robot `pose_off` = (along,
    lateral, yaw deg) from the goal; target at the origin facing +x, `seen`
    by a detector after the last try."""
    import stair_align as sa
    target = sa.StairTarget(0.0, 0.0, 0.0)
    space = FreeSpace.from_predicate(lambda x, y: x < 0.0, (-4.0, -2.0, 1.0, 2.0), resolution=0.02)
    loop = sa.AlignmentLoop(space, max_iterations=3)
    loop.standoff, loop.iteration = 0.55, 3
    along, lat, yaw = pose_off
    return loop.update((-0.55 - along, lat, math.radians(yaw)), target, seen=seen)


def test_a_walked_line_up_close_enough_when_the_tries_run_out_goes():
    # 2026-12-13 22:23, PICT flight 2: "iterations_exhausted: still +0.02 m
    # off the centre line and +2.3 deg after 3 tries" -- lateral and yaw
    # inside the strict tolerances, only 0.12 m short of the standoff.
    dec = _tries_used_up((0.12, 0.02, 2.3))
    assert dec.status == "done", dec
    assert dec.along_m == pytest.approx(0.12, abs=1e-6)


def test_a_line_up_far_from_its_standoff_when_the_tries_run_out_is_refused_and_says_how_far():
    dec = _tries_used_up((0.40, 0.02, 2.3))
    assert dec.status == "refuse" and dec.refusal.reason == "iterations_exhausted"
    assert "0.40 m short of the standoff" in dec.refusal.detail
