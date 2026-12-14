"""Descents in the stairs simulator (tests/stairs_sim.py), every STAIRS_MODE
(2026-12-14): PICT's turning staircase and the COEX shapes of
test_stairs_coex.py walked DOWN (stairs_step.plan_for_staircase reverses the
path; the descent is anchored through the placements, or -- with none --
by the drop edge the detector confirms). test_stairs_sim walks PICT down
and checks the floor and the cuts; these add walls that stop the body,
the stick and the line-ups, and the shapes PICT does not have.
"""
from __future__ import annotations

import pytest

import stairs_sim as S
from test_stairs_coex import (CONTROLLER_MODES, ONE_KNOWN, assert_safe_and_arrived, cases, coex,
                              generalised_sim, make_sim, one_flight, plan, walk, watch)

__all__ = ["generalised_sim"]       # the autouse fixture, imported to apply here too

TURNING = [S.PICT, S.switchback(1.4), S.l_landing(1.4, across=1.4)]


@pytest.mark.parametrize("mode,well", cases(TURNING))
async def test_down_a_turning_staircase(make_config, mode, well):
    sim = make_sim(make_config, mode, well, down=True, hard_walls=True)
    seen = watch(sim)
    task = await walk(sim, plan(well, "down"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=True, n_flights=2)
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER]


STRAIGHT = [coex(24, 2.0, 24), coex(20, 1.5, 26), coex(26, 3.0, 20), coex(30, 3.0, 20)]
# Fixed 2026-12-14: a controller descent re-anchors on the landing (stairs_controller).
DOWN_KNOWN: dict = {}


@pytest.mark.parametrize("mode,well", cases(STRAIGHT, DOWN_KNOWN))
async def test_down_a_straight_through_landing(make_config, mode, well):
    sim = make_sim(make_config, mode, well, down=True, hard_walls=True)
    seen = watch(sim)
    task = await walk(sim, plan(well, "down"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=True, n_flights=2)
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER]


ONE = [one_flight(28), one_flight(20), one_flight(34)]


@pytest.mark.parametrize("mode,well", cases(ONE, ONE_KNOWN))
async def test_down_one_long_flight(make_config, mode, well):
    sim = make_sim(make_config, mode, well, down=True)
    seen = watch(sim)
    task = await walk(sim, plan(well, "down"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=True, n_flights=1)
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER]


@pytest.mark.parametrize("mode", CONTROLLER_MODES)
@pytest.mark.parametrize("well", ONE, ids=lambda w: w.name)
async def test_down_one_long_flight_centred(make_config, mode, well):
    """STAIRS_FLIGHT_CENTRING on: the long descents stay on their line."""
    sim = make_sim(make_config, mode, well, down=True)
    scan = S.centre_flights(sim)
    seen = watch(sim)
    task = await walk(sim, plan(well, "down"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=True, n_flights=1)
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER]
    assert scan.samples > 0


@pytest.mark.parametrize("mode,well", cases([coex(24, 2.0, 24), one_flight(28)]))
async def test_down_with_no_placement_the_drop_edge_anchors_it(make_config, mode, well):
    """No usable placement: the top riser is only assumed, the detector's
    drop edge anchors the descent -- on the long shapes too."""
    sim = make_sim(make_config, mode, well, down=True, hard_walls=len(well.path) > 1)
    seen = watch(sim)
    the_plan = plan(well, "down", anchor="none")
    assert the_plan.anchor_source == "assumed"
    task = await walk(sim, the_plan)
    task.result()
    assert_safe_and_arrived(sim, seen, down=True, n_flights=(len(well.path) + 1) // 2)
