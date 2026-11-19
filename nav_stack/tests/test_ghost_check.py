"""ghost_check.py: the share of survey-free cells the live costmap holds lethal."""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

from nav_stack.ghost_check import (FAIL_SHARE, PASS_SHARE, BoxShare, box_shares, ghost_mask,
                                   picture, same_geometry, verdict, whole_map_share)

RES = 0.05


def grids(n=200):
    planning = np.zeros((n, n), dtype=np.int16)
    planning[:, :20] = 100          # a wall the survey knows
    costmap = np.zeros_like(planning)
    costmap[:, :20] = 100           # the wall, in the costmap too
    return planning, costmap


def test_known_walls_are_not_ghosts():
    planning, costmap = grids()
    assert not ghost_mask(planning, costmap).any()
    boxes = box_shares(planning, costmap, (100, 100), RES)
    assert [b.ghosts for b in boxes] == [0, 0, 0]
    assert verdict(boxes, whole_map_share(planning, costmap))[0] == "PASS"


def test_inflation_is_not_a_ghost_only_lethal_is():
    planning, costmap = grids()
    costmap[90:110, 90:110] = 99    # inscribed, not lethal
    assert not ghost_mask(planning, costmap).any()


def test_marks_on_free_floor_are_counted_per_box():
    planning, costmap = grids()
    costmap[95:105, 95:105] = 100   # 100 cells right round the robot
    boxes = box_shares(planning, costmap, (100, 100), RES, radii_m=(1.0, 2.0))
    one, two = boxes
    assert one.free == 41 * 41 and one.ghosts == 100
    assert two.free == 81 * 81 and two.ghosts == 100
    assert one.share == pytest.approx(100 / 41 ** 2)


def test_the_box_is_clipped_at_the_grid_edge():
    planning, costmap = grids(50)
    (b,) = box_shares(planning, costmap, (0, 49), RES, radii_m=(1.0,))
    assert b.free == 21 * 21


def test_unknown_on_the_survey_is_not_free():
    planning, costmap = grids()
    planning[100, 100] = -1
    costmap[100, 100] = 100
    assert not ghost_mask(planning, costmap).any()


@pytest.mark.parametrize("share,expect", [
    (0.0, "PASS"), (PASS_SHARE - 0.001, "PASS"), (PASS_SHARE, "WARN"),
    (FAIL_SHARE - 0.001, "WARN"), (FAIL_SHARE, "FAIL"), (0.55, "FAIL"),
])
def test_the_verdict_reads_the_two_metre_box(share, expect):
    free = 1000
    boxes = [BoxShare(1.0, free, free), BoxShare(2.0, free, int(round(share * free))),
             BoxShare(3.0, free, 0)]
    assert verdict(boxes, BoxShare(float("inf"), 10, 0))[0] == expect


def test_no_free_cells_near_the_robot_is_a_skip():
    boxes = [BoxShare(1.0, 0, 0), BoxShare(2.0, 0, 0), BoxShare(3.0, 0, 0)]
    assert verdict(boxes, BoxShare(float("inf"), 0, 0))[0] == "SKIP"


def test_the_2026_11_19_snapshot_fails():
    # The numbers measured on rover-jetson, standing still: 2 m box 2213 / 4008.
    boxes = [BoxShare(1.0, 1133, 767), BoxShare(2.0, 4008, 2213), BoxShare(3.0, 7786, 2548)]
    v, detail = verdict(boxes, BoxShare(float("inf"), 54722, 3448))
    assert v == "FAIL"
    assert "1 m 68 %" in detail and "2 m 55 %" in detail and "map 6.3 %" in detail


def test_geometry_must_match():
    assert same_geometry((10, 10), (1.0, 2.0), 0.05, (10, 10), (1.0, 2.0), 0.05)
    assert not same_geometry((10, 10), (1.0, 2.0), 0.05, (10, 11), (1.0, 2.0), 0.05)
    assert not same_geometry((10, 10), (1.0, 2.0), 0.05, (10, 10), (1.1, 2.0), 0.05)


def test_the_picture_marks_the_robot_and_ghosts():
    planning, costmap = grids()
    costmap[100, 105] = 100
    rows = picture(planning, costmap, (100, 100), RES, radius_m=0.5)
    text = "\n".join(rows)
    assert "R" in text and "#" in text


def test_it_runs_as_a_plain_script_without_the_package():
    # nav_check.sh runs it by path, without the workspace sourced: it must
    # import nothing from nav_stack.
    path = Path(__file__).resolve().parents[1] / "nav_stack" / "ghost_check.py"
    source = path.read_text(encoding="utf-8")
    assert "from nav_stack" not in source and "import nav_stack" not in source
    spec = importlib.util.spec_from_file_location("ghost_check_script", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod  # dataclasses look their module up there
    try:
        spec.loader.exec_module(mod)
    finally:
        del sys.modules[spec.name]
    assert callable(mod.main)
