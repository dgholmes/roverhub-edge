"""nav_zones: the map's no-go zones and site boundary, enforced on the bridge.

The lidar cannot see a drop -- stairs down, a ledge -- so a no-go zone drawn on
the map is the only thing between the robot and one. Every rule here errs to
the conservative side: an edge is inside a no-go zone and outside a geofence,
a bad file refuses everything, and a point that is not a number is refused.
"""
import json
import logging
import math

import pytest

from nav_zones import (
    NavZoneGate,
    NavZonesError,
    Zone,
    ZoneSet,
    build_zone_gate,
    goal_zone_rejection,
    load_zones,
    point_in_polygon,
    polygon_area,
    segment_distance,
    boundary_distance,
)

SQUARE = ((0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0))          # counter-clockwise
SQUARE_CW = tuple(reversed(SQUARE))
# An L: the square above with its top-right quarter (2..4, 2..4) cut away.
L_SHAPE = ((0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (2.0, 2.0), (2.0, 4.0), (0.0, 4.0))


def zone(zone_id="z1", kind="no_go", polygon=SQUARE, label=""):
    return Zone(zone_id=zone_id, kind=kind, label=label, polygon=tuple(polygon))


def zone_set(*zones, map_id="map-venue"):
    return ZoneSet(
        map_id=map_id,
        no_go=tuple(z for z in zones if z.kind == "no_go"),
        geofences=tuple(z for z in zones if z.kind == "geofence"),
    )


def zone_json(zone_id="z1", kind="no_go", polygon=None, label="Stairs"):
    return {"zone_id": zone_id, "kind": kind, "label": label,
            "polygon": [list(p) for p in (polygon or SQUARE)]}


def write(tmp_path, doc, name="zones.json"):
    path = tmp_path / name
    path.write_text(doc if isinstance(doc, str) else json.dumps(doc), encoding="utf-8")
    return str(path)


def doc(*zones, map_id="map-venue", version=1):
    return {"version": version, "map_id": map_id, "zones": list(zones)}


# --- geometry ----------------------------------------------------------------


@pytest.mark.parametrize("polygon", [SQUARE, SQUARE_CW])
def test_point_in_polygon_either_winding(polygon):
    assert point_in_polygon(2.0, 2.0, polygon)
    assert not point_in_polygon(5.0, 2.0, polygon)
    assert not point_in_polygon(-0.1, 2.0, polygon)


def test_point_in_a_concave_polygon():
    assert point_in_polygon(1.0, 3.0, L_SHAPE)       # the upright of the L
    assert point_in_polygon(3.0, 1.0, L_SHAPE)       # the foot
    assert not point_in_polygon(3.0, 3.0, L_SHAPE)   # the notch
    assert not point_in_polygon(3.0, 2.5, L_SHAPE)


def test_point_in_polygon_through_a_vertex_level_ray():
    # A ray passing exactly through a vertex must not be counted twice.
    assert point_in_polygon(1.0, 2.0, L_SHAPE)
    assert not point_in_polygon(5.0, 2.0, L_SHAPE)


def test_segment_distance():
    assert segment_distance(2.0, 1.0, (0.0, 0.0), (4.0, 0.0)) == pytest.approx(1.0)
    assert segment_distance(-3.0, 4.0, (0.0, 0.0), (4.0, 0.0)) == pytest.approx(5.0)  # past an end
    assert segment_distance(7.0, 4.0, (0.0, 0.0), (4.0, 0.0)) == pytest.approx(5.0)
    assert segment_distance(1.0, 1.0, (0.0, 0.0), (0.0, 0.0)) == pytest.approx(math.sqrt(2))  # a point


def test_boundary_distance_includes_the_closing_edge():
    # The polygon is not closed in the file: (0,4) -> (0,0) is still an edge.
    assert boundary_distance(0.5, 2.0, SQUARE) == pytest.approx(0.5)
    assert boundary_distance(2.0, 2.0, SQUARE) == pytest.approx(2.0)
    assert boundary_distance(3.0, 3.0, L_SHAPE) == pytest.approx(1.0)


def test_polygon_area_is_positive_for_either_winding():
    assert polygon_area(SQUARE) == pytest.approx(16.0)
    assert polygon_area(SQUARE_CW) == pytest.approx(16.0)
    assert polygon_area(L_SHAPE) == pytest.approx(12.0)
    assert polygon_area(((0, 0), (1, 1), (2, 2))) == pytest.approx(0.0)


# --- ZoneSet.violation: no-go ---------------------------------------------------


@pytest.mark.parametrize("polygon", [SQUARE, SQUARE_CW])
def test_no_go_inside_on_edge_on_vertex_and_within_margin(polygon):
    zs = zone_set(zone(polygon=polygon, label="Stairs"))
    assert zs.violation(2.0, 2.0, 0.4) == "in_no_go_zone: Stairs"
    assert zs.violation(4.0, 2.0, 0.0) == "in_no_go_zone: Stairs"      # on an edge
    assert zs.violation(4.0, 4.0, 0.0) == "in_no_go_zone: Stairs"      # on a vertex
    assert zs.violation(4.3, 2.0, 0.4) == "in_no_go_zone: Stairs"      # within the margin
    assert zs.violation(4.41, 2.0, 0.4) is None                         # just beyond it
    assert zs.violation(4.01, 2.0, 0.0) is None                         # margin 0: outside is outside


def test_no_go_margin_wraps_a_vertex_as_a_circle():
    zs = zone_set(zone())
    assert zs.violation(4.25, 4.25, 0.4) == "in_no_go_zone: z1"   # 0.354 m from the corner
    assert zs.violation(4.3, 4.3, 0.4) is None                     # 0.424 m


def test_no_go_concave_notch_is_outside_unless_near_an_edge():
    zs = zone_set(zone(polygon=L_SHAPE))
    assert zs.violation(3.5, 3.5, 0.4) is None          # deep in the notch
    assert zs.violation(3.0, 2.3, 0.4) == "in_no_go_zone: z1"   # 0.3 m above the foot
    assert zs.violation(1.0, 3.0, 0.4) == "in_no_go_zone: z1"


def test_no_go_label_falls_back_to_the_zone_id():
    assert zone_set(zone("stairs-1", label="")).violation(1, 1, 0.4) == "in_no_go_zone: stairs-1"
    assert zone_set(zone("stairs-1", label=None)).violation(1, 1, 0.4) == "in_no_go_zone: stairs-1"


def test_the_first_no_go_zone_in_file_order_is_named():
    zs = zone_set(zone("a", label="First"), zone("b", label="Second"))
    assert zs.violation(1.0, 1.0, 0.4) == "in_no_go_zone: First"


def test_no_zones_at_all_passes_everywhere():
    zs = zone_set()
    assert zs.violation(0.0, 0.0, 0.4) is None
    assert zs.violation(-1e6, 1e6, 2.0) is None


@pytest.mark.parametrize("x,y", [(math.nan, 0.0), (0.0, math.inf), (-math.inf, 1.0),
                                 (None, 0.0), (0.0, "1"), (True, 0.0)])
def test_a_point_that_is_not_finite_fails_closed(x, y):
    assert zone_set().violation(x, y, 0.4) == "position_not_finite"
    assert zone_set(zone(kind="geofence")).violation(x, y, 0.4) == "position_not_finite"


# --- ZoneSet.violation: geofence ---------------------------------------------------


@pytest.mark.parametrize("polygon", [SQUARE, SQUARE_CW])
def test_geofence_inside_on_edge_on_vertex_and_within_margin(polygon):
    zs = zone_set(zone(kind="geofence", polygon=polygon))
    assert zs.violation(2.0, 2.0, 0.4) is None
    assert zs.violation(0.4, 2.0, 0.4) is None                      # exactly the margin in
    assert zs.violation(0.39, 2.0, 0.4) == "outside_geofence"       # within the margin
    assert zs.violation(4.0, 2.0, 0.0) == "outside_geofence"        # on an edge, margin 0
    assert zs.violation(0.0, 0.0, 0.0) == "outside_geofence"        # on a vertex
    assert zs.violation(3.99, 2.0, 0.0) is None                     # margin 0: inside is inside
    assert zs.violation(5.0, 2.0, 0.4) == "outside_geofence"


def test_geofence_concave_notch_is_outside():
    zs = zone_set(zone(kind="geofence", polygon=L_SHAPE))
    assert zs.violation(1.0, 3.0, 0.4) is None
    assert zs.violation(3.5, 3.5, 0.4) == "outside_geofence"
    assert zs.violation(2.5, 1.0, 0.4) is None
    assert zs.violation(3.0, 1.7, 0.4) == "outside_geofence"   # 0.3 m below the notch


def test_two_geofences_inside_either_one_passes():
    far = tuple((x + 10.0, y) for x, y in SQUARE)
    zs = zone_set(zone("site-a", kind="geofence"), zone("site-b", kind="geofence", polygon=far))
    assert zs.violation(2.0, 2.0, 0.4) is None
    assert zs.violation(12.0, 2.0, 0.4) is None
    assert zs.violation(7.0, 2.0, 0.4) == "outside_geofence"


def test_overlapping_geofences_need_the_margin_inside_one_of_them():
    # Near site-a's edge but deep inside site-b: properly inside one passes.
    wide = ((3.0, 0.0), (10.0, 0.0), (10.0, 4.0), (3.0, 4.0))
    zs = zone_set(zone("a", kind="geofence"), zone("b", kind="geofence", polygon=wide))
    assert zs.violation(3.9, 2.0, 0.4) is None


def test_a_no_go_zone_inside_a_geofence_wins():
    stairs = ((1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (1.0, 2.0))
    site = ((-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0))
    zs = zone_set(zone("site", kind="geofence", polygon=site), zone("stairs", polygon=stairs))
    assert zs.violation(1.5, 1.5, 0.4) == "in_no_go_zone: stairs"
    assert zs.violation(-3.0, -3.0, 0.4) is None


def test_a_negative_or_non_finite_margin_is_refused():
    for bad in (-0.1, math.nan, math.inf):
        with pytest.raises(ValueError):
            zone_set().violation(0.0, 0.0, bad)


# --- load_zones -------------------------------------------------------------------


def test_load_zones_reads_both_kinds_in_file_order(tmp_path):
    path = write(tmp_path, doc(
        zone_json("stairs", label="Stairs down"),
        zone_json("site", kind="geofence", polygon=[(-9, -9), (9, -9), (9, 9), (-9, 9)]),
        zone_json("ledge", polygon=L_SHAPE),
    ))
    zs = load_zones(path)
    assert zs.map_id == "map-venue"
    assert [z.zone_id for z in zs.no_go] == ["stairs", "ledge"]
    assert [z.zone_id for z in zs.geofences] == ["site"]
    assert zs.no_go[0].polygon == SQUARE
    assert zs.no_go[0].label == "Stairs down"


def test_load_zones_accepts_an_empty_list_and_a_null_map(tmp_path):
    zs = load_zones(write(tmp_path, doc(map_id=None)))
    assert zs.map_id is None and zs.no_go == () and zs.geofences == ()


def test_load_zones_accepts_a_closed_ring(tmp_path):
    closed = list(SQUARE) + [SQUARE[0]]
    zs = load_zones(write(tmp_path, doc(zone_json(polygon=closed))))
    assert zs.violation(2.0, 2.0, 0.0) == "in_no_go_zone: Stairs"


def _bad_zone(**over):
    z = zone_json("stairs-2")
    z.update(over)
    return z


@pytest.mark.parametrize("document,expected", [
    ("not json at all", "not valid JSON"),
    ("[]", "not a JSON object"),
    ({"map_id": "m", "zones": []}, "version"),
    (doc(version=2), "version"),
    (doc(version=True), "version"),
    (doc(version="1"), "version"),
    ({"version": 1, "zones": []}, "map_id"),
    (doc(map_id=7), "map_id"),
    ({"version": 1, "map_id": "m"}, "zones"),
    ({"version": 1, "map_id": "m", "zones": {}}, "zones"),
])
def test_load_zones_refuses_a_bad_document(tmp_path, document, expected):
    with pytest.raises(NavZonesError, match=expected):
        load_zones(write(tmp_path, document))


@pytest.mark.parametrize("bad,expected", [
    (_bad_zone(kind="keep_out"), "kind"),
    ({k: v for k, v in _bad_zone().items() if k != "kind"}, "kind"),
    ({k: v for k, v in _bad_zone().items() if k != "polygon"}, "polygon"),
    ({k: v for k, v in _bad_zone().items() if k != "label"}, "label"),
    (_bad_zone(label=3), "label"),
    (_bad_zone(polygon=[[0, 0], [1, 0]]), "at least 3"),
    (_bad_zone(polygon="square"), "polygon"),
    (_bad_zone(polygon=[[0, 0], [1, 0], [1]]), "point 3"),
    (_bad_zone(polygon=[[0, 0], [1, 0], [1, 1, 1]]), "point 3"),
    (_bad_zone(polygon=[[0, 0], [1, 0], {"x": 1, "y": 1}]), "point 3"),
    (_bad_zone(polygon=[[0, 0], [1, 0], [1, "1"]]), "point 3"),
    (_bad_zone(polygon=[[0, 0], [1, 0], [True, 1]]), "point 3"),
    (_bad_zone(polygon=[[0, 0], [1, 0], [1, None]]), "point 3"),
    (_bad_zone(polygon=[[0, 0], [0, 0], [0, 0]]), "zero area"),
    (_bad_zone(polygon=[[0, 0], [1, 1], [2, 2], [0, 0]]), "zero area"),
])
def test_load_zones_refuses_a_bad_zone_naming_it(tmp_path, bad, expected):
    path = write(tmp_path, doc(zone_json("stairs-1"), bad))
    with pytest.raises(NavZonesError, match=expected) as info:
        load_zones(path)
    assert "stairs-2" in str(info.value)


@pytest.mark.parametrize("raw", ["NaN", "Infinity", "-Infinity", "1" + "0" * 400])
def test_load_zones_refuses_a_non_finite_coordinate(tmp_path, raw):
    text = ('{"version": 1, "map_id": "m", "zones": [{"zone_id": "stairs-2", "kind": "no_go", '
            '"label": "", "polygon": [[0, 0], [1, 0], [1, ' + raw + ']]}]}')
    with pytest.raises(NavZonesError, match="stairs-2.*point 3"):
        load_zones(write(tmp_path, text))


@pytest.mark.parametrize("bad", ["not an object", {"kind": "no_go", "label": "", "polygon": [[0, 0], [1, 0], [1, 1]]},
                                 {"zone_id": "", "kind": "no_go", "label": "", "polygon": [[0, 0], [1, 0], [1, 1]]}])
def test_a_zone_without_a_usable_id_is_named_by_its_position(tmp_path, bad):
    with pytest.raises(NavZonesError, match=r"zone #2"):
        load_zones(write(tmp_path, doc(zone_json("stairs-1"), bad)))


def test_one_bad_zone_refuses_the_whole_file(tmp_path):
    # Never a partial load: the good zones before the bad one are not kept.
    path = write(tmp_path, doc(zone_json("good"), _bad_zone(kind="nope")))
    with pytest.raises(NavZonesError):
        load_zones(path)


# --- the gate ----------------------------------------------------------------------


EVERYWHERE = [(0.0, 0.0), (2.0, 2.0), (100.0, -50.0)]


def test_the_gate_checks_points_once_loaded(tmp_path, caplog):
    path = write(tmp_path, doc(
        zone_json("stairs", label="Stairs"),
        zone_json("site", kind="geofence", polygon=[(-9, -9), (9, -9), (9, 9), (-9, 9)]),
    ))
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_zones"):
        gate = build_zone_gate(path, "map-venue", 0.4)
    assert gate.problem is None and gate.loaded
    assert gate.check(2.0, 2.0) == "in_no_go_zone: Stairs"
    assert gate.check(-5.0, -5.0) is None
    assert gate.check(8.8, 0.0) == "outside_geofence"
    assert gate.check(math.nan, 0.0) == "position_not_finite"
    assert "1 no-go" in gate.summary and "1 geofence" in gate.summary
    assert "map-venue" in gate.summary and "0.4" in gate.summary
    infos = [r for r in caplog.records if r.name == "robot_bridge.nav_zones"]
    assert len(infos) == 1 and infos[0].levelno == logging.INFO


def test_margin_zero_gate(tmp_path):
    gate = build_zone_gate(write(tmp_path, doc(zone_json())), "map-venue", 0.0)
    assert gate.check(4.0, 2.0) == "in_no_go_zone: Stairs"
    assert gate.check(4.01, 2.0) is None


def _assert_refuses_everything(gate, problem_fragment):
    assert gate.problem is not None and problem_fragment in gate.problem
    assert not gate.loaded
    for x, y in EVERYWHERE:
        assert gate.check(x, y) == f"zones_not_loaded: {gate.problem}"


def test_an_unset_file_refuses_every_point(caplog):
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_zones"):
        gate = build_zone_gate("", "map-venue", 0.4)
    assert gate.problem == "NAV_ZONES_FILE is not set"
    _assert_refuses_everything(gate, "NAV_ZONES_FILE is not set")
    assert [r.levelno for r in caplog.records if r.name == "robot_bridge.nav_zones"] == [logging.WARNING]


def test_a_missing_file_refuses_every_point(tmp_path):
    gate = build_zone_gate(str(tmp_path / "nope.json"), "map-venue", 0.4)
    _assert_refuses_everything(gate, "nope.json")


def test_an_unreadable_file_refuses_every_point(tmp_path):
    gate = build_zone_gate(str(tmp_path), "map-venue", 0.4)   # a directory
    _assert_refuses_everything(gate, "cannot read")


def test_an_invalid_file_refuses_every_point(tmp_path):
    gate = build_zone_gate(write(tmp_path, doc(_bad_zone(kind="nope"))), "map-venue", 0.4)
    _assert_refuses_everything(gate, "stairs-2")


def test_a_file_for_another_map_refuses_every_point(tmp_path):
    gate = build_zone_gate(write(tmp_path, doc(map_id="map-old")), "map-venue", 0.4)
    assert gate.problem == "zones are for map map-old, this robot is localised on map-venue"
    _assert_refuses_everything(gate, "map-old")


def test_a_file_naming_no_map_refuses_every_point(tmp_path):
    gate = build_zone_gate(write(tmp_path, doc(map_id=None)), "map-venue", 0.4)
    assert gate.problem == "zones are for map null, this robot is localised on map-venue"
    _assert_refuses_everything(gate, "null")


def test_a_bridge_with_no_map_id_refuses_every_point(tmp_path):
    gate = build_zone_gate(write(tmp_path, doc(map_id="map-venue")), "", 0.4)
    _assert_refuses_everything(gate, "zones are for map map-venue")


def test_a_bad_margin_refuses_every_point(tmp_path):
    gate = build_zone_gate(write(tmp_path, doc()), "map-venue", -1.0)
    _assert_refuses_everything(gate, "margin")


def test_build_zone_gate_never_raises_on_garbage(tmp_path):
    for content in ("", "{", "null", '{"version": 1, "map_id": "map-venue", "zones": [' + "[" * 5000 + "]"):
        gate = build_zone_gate(write(tmp_path, content), "map-venue", 0.4)
        assert gate.problem is not None
        assert gate.check(0.0, 0.0).startswith("zones_not_loaded: ")


def test_a_gate_built_directly_from_a_zone_set():
    gate = NavZoneGate(zone_set(zone()), 0.4)
    assert gate.loaded and gate.check(1.0, 1.0) == "in_no_go_zone: z1"


# --- the goal check command_sender uses ----------------------------------------------


def test_goal_zone_rejection_codes():
    stairs = zone("stairs", label="Stairs")
    site = zone("site", kind="geofence", polygon=((-9, -9), (9, -9), (9, 9), (-9, 9)))
    gate = NavZoneGate(zone_set(stairs, site), 0.4)
    assert goal_zone_rejection(gate, 2.0, 2.0) == "REJECTED_NAV_GOAL_IN_NO_GO_ZONE: Stairs"
    assert goal_zone_rejection(gate, 8.8, 0.0) == "REJECTED_NAV_GOAL_OUTSIDE_GEOFENCE"
    assert goal_zone_rejection(gate, 4.41, 2.0) is None
    assert goal_zone_rejection(gate, math.nan, 0.0).startswith("REJECTED_INVALID_PARAMS: ")


def test_goal_zone_rejection_when_not_loaded():
    gate = build_zone_gate("", "map-venue", 0.4)
    assert goal_zone_rejection(gate, 0.0, 0.0) == \
        "REJECTED_NAV_ZONES_NOT_LOADED: NAV_ZONES_FILE is not set"
    # No gate at all on a nav bridge is the same: fail closed.
    assert goal_zone_rejection(None, 0.0, 0.0).startswith("REJECTED_NAV_ZONES_NOT_LOADED: ")


# --- stairs zones (0.0.21) -------------------------------------------------------
#
# A flight of stairs: walking treats it as no-go with its own reason (only a
# Stairs step crosses it), and it carries the landings that step starts from.

FLIGHT = ((1.0, 0.0), (3.0, 0.0), (3.0, 1.0), (1.0, 1.0))


def stairs_json(zone_id="s1", polygon=FLIGHT, label="Main stairs", **stairs):
    landings = {"bottom_xy_m": [0.5, 0.5], "top_xy_m": [3.5, 0.5], "length_m": None,
                "lower_floor": None, "upper_floor": None}
    landings.update(stairs)
    return {**zone_json(zone_id, "stairs", polygon, label), "stairs": landings}


def test_a_stairs_zone_loads_with_its_landings(tmp_path):
    zones = load_zones(write(tmp_path, doc(stairs_json(length_m=2.4, lower_floor=0, upper_floor=1))))
    (flight,) = zones.stairs
    assert zones.no_go == () and flight.kind == "stairs"
    assert flight.stairs.bottom == (0.5, 0.5) and flight.stairs.top == (3.5, 0.5)
    assert flight.stairs.walk_length_m == pytest.approx(2.4)
    assert flight.stairs.run_m == pytest.approx(3.0)
    assert flight.stairs.ascent_heading_rad == pytest.approx(0.0)
    assert (flight.stairs.lower_floor, flight.stairs.upper_floor) == (0, 1)
    assert zones.stairs_zone("s1") is flight and zones.stairs_zone("z1") is None


@pytest.mark.parametrize("bad, words", [
    ({**zone_json("s1", "stairs", FLIGHT)}, "needs its landings"),
    (stairs_json(bottom_xy_m=[2.0, 0.5]), "inside the zone"),
    (stairs_json(top_xy_m=[0.5, 0.6]), "apart"),
    (stairs_json(bottom_xy_m=[0.5]), "bottom_xy_m"),
    (stairs_json(top_xy_m=[3.5, float("nan")]), "top_xy_m"),
    (stairs_json(length_m=0), "length_m"),
    (stairs_json(length_m=31), "length_m"),
    (stairs_json(lower_floor=-1), "lower_floor"),
    (stairs_json(upper_floor=True), "upper_floor"),
    (stairs_json(lower_floor=2, upper_floor=1), "above"),
    ({**zone_json("z1", "no_go"), "stairs": {"bottom_xy_m": [0, 0], "top_xy_m": [5, 5]}}, "may not carry"),
])
def test_a_bad_stairs_zone_refuses_the_whole_file(tmp_path, bad, words):
    with pytest.raises(NavZonesError, match=words):
        load_zones(write(tmp_path, doc(zone_json("z9", "no_go", ((10, 10), (11, 10), (11, 11))), bad)))


def test_a_no_go_zone_with_a_null_stairs_field_still_loads(tmp_path):
    zones = load_zones(write(tmp_path, doc({**zone_json(), "stairs": None})))
    assert len(zones.no_go) == 1 and zones.stairs == ()


def _stairs_gate(tmp_path, *more, margin_m=0.4):
    return build_zone_gate(write(tmp_path, doc(stairs_json(), *more)), "map-venue", margin_m)


@pytest.mark.parametrize("x, y", [(2.0, 0.5), (1.0, 0.5), (0.7, 0.5), (3.3, 0.5)])
def test_walking_into_a_flight_or_within_the_margin_is_refused_with_its_own_reason(tmp_path, x, y):
    gate = _stairs_gate(tmp_path)
    assert gate.check(x, y) == "in_stairs_zone: Main stairs"
    assert goal_zone_rejection(gate, x, y) == "REJECTED_NAV_GOAL_IN_STAIRS_ZONE: Main stairs"


def test_the_landings_themselves_can_be_walked_to_when_clear_of_the_margin(tmp_path):
    # The landings are 0.5 m from the flight: clear of the default 0.4 m margin,
    # so tap-to-walk (or a route leg) can bring the robot there.
    gate = _stairs_gate(tmp_path, margin_m=0.4)
    assert gate.check(0.5, 0.5) is None and gate.check(3.5, 0.5) is None
    # A landing inside the margin could never be walked to (the backend refuses
    # to start a Stairs step from one, runs/dispatch.py).
    tight = _stairs_gate(tmp_path, margin_m=0.6)
    assert tight.check(0.5, 0.5) == "in_stairs_zone: Main stairs"


def test_no_go_is_reported_before_stairs(tmp_path):
    gate = _stairs_gate(tmp_path, zone_json("z1", "no_go", FLIGHT, "Overlap"))
    assert gate.check(2.0, 0.5) == "in_no_go_zone: Overlap"


def test_the_gate_answers_stairs_lookups_only_when_loaded(tmp_path):
    gate = _stairs_gate(tmp_path, zone_json("z1", "no_go", ((10, 10), (11, 10), (11, 11))))
    assert gate.stairs_zone("s1").stairs.top == (3.5, 0.5)
    assert gate.stairs_zone("z1") is None and gate.stairs_zone("nope") is None
    assert "1 stairs" in gate.summary
    unloaded = build_zone_gate(write(tmp_path, doc(stairs_json()), "other.json"), "map-elsewhere", 0.4)
    assert not unloaded.loaded and unloaded.stairs_zone("s1") is None


def test_a_zone_set_built_without_stairs_has_none():
    # Callers that predate 0.0.21 build ZoneSet(map_id, no_go, geofences).
    assert zone_set(zone()).stairs == () and zone_set(zone()).stairs_zone("z1") is None
