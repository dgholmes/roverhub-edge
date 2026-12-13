"""A descent's anchor on the lower floor (stairs_step.plan_for_staircase,
DESCENT ANCHOR, 2026-12-12): exit_pose is not at the top riser -- on PICT it
stands 0.6 m past it -- so the building's placements carry it across exactly,
and without a usable placement the top riser is only ASSUMED."""
import math
from types import SimpleNamespace

import pytest

from floors import Placement
from stairs_alignment import drop_edge_problem, flight_prior, reanchor_descent
from stairs_step import plan_for_staircase

# PICT's 2F-3F (map-pict-multi-floor-c29507, stairs-0-1-1), floors 0 and 1.
PICT = SimpleNamespace(
    staircase_id="stairs-0-1-1", label="Stairs 2F-3F", lower_floor=0, upper_floor=1,
    path=[SimpleNamespace(kind="flight", start_xyz=[-5.573, -1.332, -0.0048], end_xyz=[-5.035, -4.62, 1.9702],
                          width_m=1.239, steps=12),
          SimpleNamespace(kind="landing", start_xyz=[-5.035, -4.62, 1.9702], end_xyz=[-3.757, -4.422, 1.9702],
                          width_m=1.798, steps=None),
          SimpleNamespace(kind="flight", start_xyz=[-3.757, -4.422, 1.9702], end_xyz=[-4.156, -1.001, 3.9922],
                          width_m=1.253, steps=13)],
    entry_pose=SimpleNamespace(x_m=-5.6701, y_m=-0.7403, yaw_rad=-1.4086),
    exit_pose=SimpleNamespace(x_m=-4.2256, y_m=-0.405, yaw_rad=1.6869))
# Its building.json: floor 0 none (the identity), floor 1 same_source, confirmed.
PICT_PLACEMENTS = {0: None, 1: {"dx_m": 0.0, "dy_m": 0.0, "dz_m": 4.0069, "dyaw_deg": 0.0,
                                "method": "same_source", "status": "confirmed"}}
DOWN = SimpleNamespace(direction="down", speedRatio=10)
UP = SimpleNamespace(direction="up", speedRatio=10)


def test_pict_descent_anchors_exit_pose_0_6_m_past_the_top_riser():
    plan = plan_for_staircase(DOWN, PICT, PICT_PLACEMENTS)
    assert plan.anchor_source == "placement"
    gx, gy, gyaw = plan.entry_in_geometry
    assert (gx, gy) == pytest.approx((-4.2256, -0.405), abs=1e-6)
    assert gyaw == pytest.approx(math.atan2(-math.sin(1.6869), -math.cos(1.6869)))
    top = plan.path[0][1]
    assert math.hypot(gx - top[0], gy - top[1]) == pytest.approx(0.60, abs=0.01)
    up = plan_for_staircase(UP, PICT, PICT_PLACEMENTS)
    assert up.lower_to_upper((1.0, 2.0, 0.3)) == pytest.approx((1.0, 2.0, 0.3))


def test_a_rotated_shifted_placement_carries_the_entry_exactly():
    # Upper floor rotated 30 deg and shifted in the building frame.
    b = math.radians(30.0)
    placements = {0: None, 1: Placement(3.0, -2.0, 30.0, 4.0, "confirmed", "icp")}
    plan = plan_for_staircase(DOWN, PICT, placements)
    ex, ey, eyaw = -4.2256, -0.405, math.atan2(-math.sin(1.6869), -math.cos(1.6869))
    # upper -> building: R(b) p + d; building = lower (floor 0 identity)
    want = (3.0 + math.cos(b) * ex - math.sin(b) * ey, -2.0 + math.sin(b) * ex + math.cos(b) * ey)
    assert plan.entry_in_geometry[:2] == pytest.approx(want, abs=1e-9)
    assert plan.entry_in_geometry[2] == pytest.approx(math.atan2(math.sin(eyaw + b), math.cos(eyaw + b)))
    up = plan_for_staircase(UP, PICT, placements)
    back = up.lower_to_upper(plan.entry_in_geometry)
    assert back[:2] == pytest.approx((ex, ey), abs=1e-9)


@pytest.mark.parametrize("placements", [
    None,
    {0: None},
    {0: None, 1: {"dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0, "status": "stale", "method": "same_source"}},
    {0: None, 1: {"dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0, "status": "proposed", "method": "icp"}},
])
def test_without_a_usable_placement_the_top_riser_is_only_assumed(placements):
    plan = plan_for_staircase(DOWN, PICT, placements)
    assert plan.anchor_source == "assumed" and plan.upper_from_lower is None
    top = plan.path[0][1]
    assert plan.entry_in_geometry[:2] == pytest.approx(top[:2])


def test_a_proposed_same_source_placement_is_usable():
    placements = {0: None, 1: {"dx_m": 0.0, "dy_m": 0.0, "dyaw_deg": 0.0, "status": "proposed",
                               "method": "same_source"}}
    assert plan_for_staircase(DOWN, PICT, placements).anchor_source == "placement"


def test_the_detectors_drop_edge_reanchors_an_assumed_descent():
    plan = plan_for_staircase(DOWN, PICT, None)
    top, below = plan.path[0][1], plan.path[0][2]
    # The upper floor's frame IS the lower's here; the assumed anchor puts the
    # top edge where exit_pose stands, 0.6 m behind the true one.
    prior = flight_prior((-4.2256, -0.405, 4.0), (below[0] + (-4.2256 - top[0]), below[1] + (-0.405 - top[1]), 2.0),
                         direction="down")
    true_edge = {"edge_mid_map": [top[0], top[1]], "heading_map_rad": math.atan2(top[1] - below[1],
                                                                                top[0] - below[0])}
    assert drop_edge_problem(prior, true_edge) is None
    new = reanchor_descent(plan, true_edge)
    assert new.anchor_source == "detector"
    assert new.entry_in_geometry[:2] == pytest.approx((-4.2256, -0.405), abs=0.02)
    # Across by 0.3 m, or 15 deg off: not this flight.
    off = {"edge_mid_map": [top[0] + 0.3, top[1]], "heading_map_rad": true_edge["heading_map_rad"]}
    assert "across" in drop_edge_problem(prior, off)
