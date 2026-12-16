"""crossing_mask: a reviewed short flight's steps kept out of the live
costmaps (0.0.59; spec 2026-12-16 short flights in nav, section 3)."""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from nav_stack import crossing_mask as cm  # noqa: E402
from nav_stack.launch_checks import crossings_settings  # noqa: E402

# The flight climbs +x from x=2 to x=4, 1.0 m (6 steps), 3 m wide.
POLY = [[2.0, -1.5], [4.0, -1.5], [4.0, 1.5], [2.0, 1.5]]


def doc(**stairs_over):
    stairs = {"bottom_xy_m": [1.4, 0.0], "top_xy_m": [4.6, 0.0], "length_m": None, "lower_floor": None,
              "upper_floor": None, "nav_crossing": True, "rise_m": 1.0, "steps": 6}
    stairs.update(stairs_over)
    return {"version": 1, "map_id": "m", "zones": [
        {"zone_id": "f1", "kind": "stairs", "label": "", "polygon": POLY, "stairs": stairs},
        {"zone_id": "n1", "kind": "no_go", "label": "", "polygon": POLY}]}


def flights(**kw):
    return cm.flights_from(doc(**kw))


def keep(points, robot, fl=None):
    pts = np.asarray(points, dtype=float)
    return cm.keep_points(pts[:, :2], pts[:, 2], robot, flights() if fl is None else fl).tolist()


def test_only_crossable_stairs_zones_are_flights():
    assert [f.zone_id for f in flights()] == ["f1"]
    assert flights(nav_crossing=False) == []
    assert flights(rise_m=None) == []
    assert flights(rise_m=1.0, steps=3) == []                    # riser 0.33 m
    assert flights(lower_floor=0, upper_floor=1) == []
    assert cm.flights_from(doc(), floor=1) == []


def test_from_the_bottom_the_risers_go_and_a_person_stays():
    robot = (0.5, 0.0)
    # A riser at x 2.3 (0.17 m) and x 3.5 (0.75 m): dropped. A person on the
    # steps at x 3.0, 1.4 m tall: kept. A box on the floor before the flight: kept.
    assert keep([[2.3, 0.0, 0.17], [3.5, 0.2, 0.75], [3.0, 0.0, 0.9], [1.0, 0.0, 0.3]], robot) == [
        False, False, True, True]


def test_the_top_level_beyond_the_flight_is_not_an_obstacle_from_below():
    # The upper floor at +1.0 m, 0.5 m past the top edge (in the apron).
    assert keep([[4.5, 0.0, 1.0], [4.5, 0.0, 1.4]], (0.5, 0.0)) == [False, True]


def test_from_the_top_heights_are_relative_to_the_top():
    robot = (5.5, 0.0)
    # Standing on the top level: the top step is at ~0, the bottom at -1.0.
    # A thing 0.4 m above the top level near the edge is kept.
    assert keep([[3.9, 0.0, 0.0], [3.9, 0.0, 0.4]], robot) == [False, True]


def test_outside_the_box_nothing_is_dropped():
    assert keep([[3.0, 2.0, 0.1], [6.0, 0.0, 0.1], [0.5, 0.0, 0.1]], (0.0, 0.0)) == [True, True, True]


def test_no_flights_or_no_robot_keeps_everything():
    assert keep([[3.0, 0.0, 0.1]], (0.0, 0.0), fl=[]) == [True]
    assert keep([[3.0, 0.0, 0.1]], None) == [True]


def test_scan_beams_on_the_flight_are_dropped_only_near_it():
    xy = np.asarray([[2.5, 0.0], [0.5, 2.5]])
    assert cm.scan_keep(xy, (1.0, 0.0), flights()).tolist() == [False, True]
    assert cm.scan_keep(xy, (-5.0, 0.0), flights()).tolist() == [True, True]


def test_transform_and_yaw():
    q = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert cm.yaw_of(q) == pytest.approx(math.pi / 2)
    out = cm.transform_xy(np.asarray([[1.0, 0.0]]), 2.0, 3.0, math.pi / 2)
    assert out[0].tolist() == pytest.approx([2.0, 4.0])


def test_the_file_is_reread_when_it_changes(tmp_path):
    path = tmp_path / "zones.json"
    f = cm.CrossingFile(str(path))
    assert f.flights() == []
    path.write_text(json.dumps(doc()))
    assert [x.zone_id for x in f.flights()] == ["f1"]
    path.write_text(json.dumps(doc(nav_crossing=False)) + " ")
    assert f.flights() == []
    path.write_text("not json")
    assert f.flights() == []


def test_floor_of_the_planning_yaml():
    assert cm.floor_of("/m/floor2_planning.yaml") == 2
    assert cm.floor_of("/m/planning.yaml") == 0
    assert cm.floor_of("") == 0


def test_launch_settings():
    assert crossings_settings("false", "/m/floor1_planning.yaml") == ("", 0)
    assert crossings_settings("true", "/m/floor1_planning.yaml") == ("/m/zones.json", 1)
    with pytest.raises(ValueError):
        crossings_settings("maybe", "/m/floor1_planning.yaml")
    with pytest.raises(ValueError):
        crossings_settings("true", "")


def test_the_rule_is_the_schemas():
    maps = pytest.importorskip("shared.schemas.maps")
    for name in ("SHORT_FLIGHT_MAX_RISE_M", "STAIRS_MAX_RISER_M", "STAIRS_MAX_PITCH_DEG",
                 "STAIRS_MAX_STEPS_PER_FLIGHT"):
        assert getattr(cm, name) == getattr(maps, name)
    for rise in (None, 0.34, 1.0, 2.4, 2.6):
        for steps in (None, 2, 6, 21):
            for top in ([4.6, 0.0], [2.0, 0.0]):
                for floors in ((None, None), (0, 1)):
                    kw = dict(bottom_xy_m=[1.4, 0.0], top_xy_m=top, length_m=None, lower_floor=floors[0],
                              upper_floor=floors[1], nav_crossing=True, rise_m=rise, steps=steps)
                    assert cm.crossing_problem(kw) == maps.StairsGeometry(**kw).crossing_problem(), kw
