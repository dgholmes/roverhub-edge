"""Short flights on a route leg (0.0.59; spec docs/superpowers/specs/
2026-12-16-short-flights-in-nav-design.md): the zones file's crossing keys,
the path geometry, the leg split and the runner walking it."""
import asyncio
import itertools
import json
import math

import pytest

import map_sync
import nav_zones
import step_crossings
from program_runner import RobotView, RunGate, RunOutcome, run_program
from shared.schemas.commands import NavGotoParams
from shared.schemas.map_hash import zone_entries
from shared.schemas.maps import MapZone, StairsGeometry
from shared.schemas.missions import NavStep
from stairs_step import StairsOutcome

# A COEX-like split level: the flight climbs +x between x=2 and x=4 (6 steps,
# 1.0 m), 3 m wide; landings 0.6 m off each end.
POLY = [[2.0, -1.5], [4.0, -1.5], [4.0, 1.5], [2.0, 1.5]]
BOTTOM, TOP = [1.4, 0.0], [4.6, 0.0]


def stairs(**kw):
    base = {"bottom_xy_m": BOTTOM, "top_xy_m": TOP, "length_m": None, "lower_floor": None,
            "upper_floor": None, "nav_crossing": True, "rise_m": 1.0, "steps": 6}
    base.update(kw)
    return base


def zones_doc(*zones):
    return {"version": 1, "map_id": "m", "zones": list(zones)}


def zone(zone_id="f1", polygon=POLY, **kw):
    return {"zone_id": zone_id, "kind": "stairs", "label": "Split level", "polygon": polygon, "stairs": stairs(**kw)}


# --- the zones file ------------------------------------------------------------------


def test_a_crossing_zone_loads_crossable_and_still_refuses_goals_inside():
    zs = nav_zones.parse_zones(zones_doc(zone()))
    assert [z.zone_id for z in zs.crossings()] == ["f1"]
    assert zs.violation(3.0, 0.0, 0.4) == "in_stairs_zone: Split level"


def test_an_older_file_has_no_crossings():
    raw = zone()
    for key in ("nav_crossing", "rise_m", "steps"):
        raw["stairs"].pop(key)
    zs = nav_zones.parse_zones(zones_doc(raw))
    assert zs.crossings() == () and len(zs.stairs) == 1


def test_a_crossing_with_a_problem_loads_as_a_plain_flight():
    zs = nav_zones.parse_zones(zones_doc(zone(rise_m=None)))
    assert zs.crossings() == () and zs.stairs[0].stairs.crossing_problem() == "rise_unknown"


@pytest.mark.parametrize("bad", [dict(nav_crossing="yes"), dict(rise_m=-1), dict(rise_m=9.0),
                                 dict(steps=0), dict(steps=1.5), dict(rise_m=float("nan"))])
def test_bad_crossing_values_refuse_the_whole_file(bad):
    with pytest.raises(nav_zones.NavZonesError):
        nav_zones.parse_zones(zones_doc(zone(**bad)))


def test_the_gate_offers_only_the_active_floors_crossings():
    zs = nav_zones.parse_zones(zones_doc(zone(), zone("f2") | {"floor": 1}))
    gate = nav_zones.NavZoneGate(zs, 0.4)
    assert [z.zone_id for z in gate.crossings()] == ["f1"]
    gate.set_floor(1)
    assert [z.zone_id for z in gate.crossings()] == ["f2"]
    assert nav_zones.NavZoneGate(None, 0.4, problem="x").crossings() == ()


@pytest.mark.parametrize("crossing, rise, steps, length, floors, top", list(itertools.product(
    (False, True), (None, 0.34, 1.0, 2.4, 2.6), (None, 2, 6, 21), (None, 3.0),
    ((None, None), (0, 0), (0, 1)), ([4.6, 0.0], [2.0, 0.0]))))
def test_the_bridges_rule_is_the_schemas(crossing, rise, steps, length, floors, top):
    kw = dict(bottom_xy_m=BOTTOM, top_xy_m=top, length_m=length, lower_floor=floors[0], upper_floor=floors[1],
              nav_crossing=crossing, rise_m=rise, steps=steps)
    model = StairsGeometry(**kw)
    landings = nav_zones.StairsLandings(tuple(BOTTOM), tuple(top), length, floors[0], floors[1],
                                        nav_crossing=crossing, rise_m=rise, steps=steps)
    assert landings.crossing_problem() == model.crossing_problem()


def test_the_mirrored_numbers_match():
    from shared.schemas import maps
    for name in ("SHORT_FLIGHT_MAX_RISE_M", "SHORT_FLIGHT_MAX_LISTED_RISE_M", "STAIRS_MAX_RISER_M",
                 "STAIRS_MAX_PITCH_DEG", "STAIRS_MAX_STEPS_PER_FLIGHT"):
        assert getattr(nav_zones, name) == getattr(maps, name), name


# --- map_sync writes the keys, and hashes as the console does ------------------------


def _backend_zone(**kw):
    return MapZone(zone_id="f1", map_id="m", kind="stairs", label="Split level", polygon=POLY,
                   stairs=StairsGeometry(**{"bottom_xy_m": BOTTOM, "top_xy_m": TOP, **kw}))


def test_zones_json_carries_a_crossing_and_hashes_as_the_console_does():
    z = _backend_zone(nav_crossing=True, rise_m=1.0, steps=6, crossing_reviewed_by="u")
    doc = json.loads(map_sync.zones_document("m", [z.model_dump()]))
    assert doc["zones"][0]["stairs"]["nav_crossing"] is True
    assert zone_entries(doc["zones"]) == zone_entries([z])
    assert nav_zones.parse_zones(doc).crossings()[0].zone_id == "f1"


def test_zones_json_without_a_crossing_is_unchanged():
    z = _backend_zone(rise_m=1.0, steps=6)
    doc = json.loads(map_sync.zones_document("m", [z.model_dump()]))
    assert set(doc["zones"][0]["stairs"]) == {"bottom_xy_m", "top_xy_m", "length_m", "lower_floor", "upper_floor"}
    assert zone_entries(doc["zones"]) == zone_entries([z])


# --- the path ------------------------------------------------------------------------


def crossings():
    return nav_zones.parse_zones(zones_doc(zone())).crossings()


def test_a_path_up_the_flight():
    [c] = step_crossings.crossings_on_path([(0.0, 0.2), (6.0, 0.2)], crossings())
    assert c.direction == "up" and c.zone_id == "f1"
    assert c.landing == (1.4, 0.0, 0.0) and c.exit == (4.6, 0.0, 0.0)
    assert 1.9 < c.along_m < 2.0


def test_a_path_down_the_flight_faces_down():
    [c] = step_crossings.crossings_on_path([(6.0, 0.0), (3.0, 0.4), (0.0, 0.0)], crossings())
    assert c.direction == "down"
    assert c.landing[:2] == (4.6, 0.0) and math.isclose(abs(c.landing[2]), math.pi)
    assert c.exit[:2] == (1.4, 0.0)


def test_a_path_that_grazes_a_corner_is_not_a_crossing():
    assert step_crossings.crossings_on_path([(1.0, -2.0), (2.3, -1.2), (1.0, 0.0)], crossings()) == []


def test_a_path_that_misses_or_starts_or_ends_inside_is_none():
    zs = crossings()
    assert step_crossings.crossings_on_path([(0.0, 3.0), (6.0, 3.0)], zs) == []
    assert step_crossings.crossings_on_path([(3.0, 0.0), (6.0, 0.0)], zs) == []
    assert step_crossings.crossings_on_path([(0.0, 0.0), (3.0, 0.0)], zs) == []
    assert step_crossings.crossings_on_path(None, zs) == []
    assert step_crossings.crossings_on_path([(0.0, 0.0)], zs) == []


def test_a_plain_flight_is_never_crossed():
    zs = nav_zones.parse_zones(zones_doc(zone(nav_crossing=False))).stairs
    assert step_crossings.crossings_on_path([(0.0, 0.0), (6.0, 0.0)], zs) == []


def test_two_flights_in_path_order_and_two_steps_are_enough():
    # A second, 2-step flight (0.34 m) further on, going down.
    short = zone("f2", polygon=[[7.0, -1.0], [7.6, -1.0], [7.6, 1.0], [7.0, 1.0]],
                 rise_m=0.34, steps=2)
    short["stairs"].update(bottom_xy_m=[8.1, 0.0], top_xy_m=[6.5, 0.0])
    zs = nav_zones.parse_zones(zones_doc(short, zone())).crossings()
    found = step_crossings.crossings_on_path([(0.0, 0.0), (9.0, 0.0)], zs)
    assert [(c.zone_id, c.direction) for c in found] == [("f1", "up"), ("f2", "down")]


def test_the_robot_in_a_flight():
    zs = crossings()
    assert step_crossings.robot_in_flight((3.0, 0.0), zs).zone_id == "f1"
    assert step_crossings.robot_in_flight((0.0, 0.0), zs) is None
    assert step_crossings.robot_in_flight(None, zs) is None


# --- the split -----------------------------------------------------------------------


def leg(path=None):
    return NavStep(kind="navigate", blockId="wp:b:go", label="B", waypointId="b",
                   goal=NavGotoParams(x_m=6.0, y_m=0.0, yaw_rad=None, map_id="m", floor_id="0", path=path),
                   toleranceM=0.5, retries=1)


def test_split_leg_builds_approach_flight_then_the_leg():
    [c] = step_crossings.crossings_on_path([(0.0, 0.0), (6.0, 0.0)], crossings())
    parts, rest = step_crossings.split_leg(leg(), [c])
    approach, flight = parts[0].step, parts[1].step
    assert [p.kind for p in parts] == ["approach", "flight"]
    assert (approach.goal.x_m, approach.goal.y_m, approach.goal.yaw_rad) == (1.4, 0.0, 0.0)
    assert approach.blockId == "wp:b:go~flight1-approach" and approach.toleranceM == 0.3
    assert approach.waypointId == "b" and approach.retries == 1
    assert (flight.kind, flight.zoneId, flight.direction, flight.blockId) == ("stairs", "f1", "up", "wp:b:go~flight1")
    assert rest == leg()


def test_split_leg_trims_a_drawn_path_from_the_far_landing():
    path = [(1.0, 0.0), (3.0, 0.0), (5.0, 0.0), (6.0, 0.0)]
    [c] = step_crossings.crossings_on_path([(0.0, 0.0), *path], crossings())
    parts, rest = step_crossings.split_leg(leg(path), [c])
    assert parts[0].step.goal.path is None
    assert rest.goal.path[0] == (4.6, 0.0) and rest.goal.path[-1] == (6.0, 0.0)


def test_no_crossings_no_split():
    assert step_crossings.split_leg(leg(), []) == ([], leg())


# --- the runner walks the split ------------------------------------------------------


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    async def sleep(self, s):
        self.t += s
        await asyncio.sleep(0)


class Effects:
    def __init__(self, gate, crossings_for=None, flights=(), legs=()):
        self.gate = gate
        self.order = []
        self.log_entries = []
        self._crossings = crossings_for
        self._flights = list(flights)
        self._legs = list(legs)

    async def leg_crossings(self, step):
        return self._crossings(step) if self._crossings else []

    async def navigate(self, step):
        self.order.append(("leg", step.blockId))
        await asyncio.sleep(0)
        return self._legs.pop(0) if self._legs else ("arrived", None, None)

    async def stairs(self, step):
        self.order.append(("flight", step.blockId, step.zoneId, step.direction))
        answer = self._flights.pop(0) if self._flights else ("done", None)
        return answer() if callable(answer) else answer

    async def send(self, step):
        raise AssertionError("no command steps here")

    def robot(self):
        return RobotView(sdk_connected=True, abstract_state="STAND", sdk_state="walk", posture="upright",
                         battery_percent=80.0, obstacle_avoidance=None, state_age_s=0.1)

    def owns_control(self):
        return True

    def estop_active(self):
        return False

    def log(self, entry):
        self.log_entries.append(entry)

    def highlight(self, _):
        pass

    def on_redo(self, step):
        pass

    def block(self, step, reason):
        self.gate.pause()

    async def warm_up(self):
        pass


def _gate():
    clock = Clock()
    return RunGate(clock, sleep=clock.sleep)


def _one_crossing(step):
    return step_crossings.crossings_on_path([(0.0, 0.0), (step.goal.x_m, step.goal.y_m)], crossings())


async def test_the_runner_walks_approach_flight_and_the_leg():
    gate = _gate()
    fx = Effects(gate, _one_crossing)
    out = await run_program([leg()], fx, gate)
    assert out.result == "completed"
    assert fx.order == [("leg", "wp:b:go~flight1-approach"), ("flight", "wp:b:go~flight1", "f1", "up"),
                        ("leg", "wp:b:go")]


async def test_a_failed_flight_ends_the_run_as_a_stairs_step_and_walks_no_further():
    gate = _gate()
    fx = Effects(gate, _one_crossing, flights=[StairsOutcome("failed", "stairs_safe_stopped: held on the flight")])
    out = await run_program([leg()], fx, gate)
    assert out.result == "failed" and out.reason == "stairsSafeStopped"
    assert fx.order[-1][0] == "flight"


class OlderEffects(Effects):
    """Effects from before 0.0.59: no leg_crossings at all."""
    leg_crossings = None


async def test_without_leg_crossings_the_leg_is_walked_whole():
    gate = _gate()
    fx = OlderEffects(gate)
    out = await run_program([leg()], fx, gate)
    assert out == RunOutcome("completed", None, 1) and fx.order == [("leg", "wp:b:go")]


# --- end to end: what the console saves, as the bridge reads it ------------------------


def test_a_console_drawn_coex_flight_reaches_the_split_through_every_layer():
    """COEX's split level as Map › Zones saves it (frontend zoneGeometry: a
    6 m wide, 1.7 m run polygon, the climb turned to go up the steps, landings
    LANDING_GAP_M = 0.8 m off each end) -> shared MapZone -> map_sync's
    zones.json -> nav_zones -> the gate accepts both landings at the default
    0.4 m margin -> a straight path up the steps is one crossing."""
    poly = [(0.0, 0.0), (6.0, 0.0), (6.0, 1.7), (0.0, 1.7)]
    bottom, top = (3.0, -0.8), (3.0, 2.5)
    saved = MapZone(zone_id="z-1", map_id="m", kind="stairs", label="관리실 앞 계단", polygon=poly, floor=0,
                    stairs=StairsGeometry(bottom_xy_m=bottom, top_xy_m=top, lower_floor=0, upper_floor=0,
                                          nav_crossing=True, rise_m=0.9, steps=6))
    assert saved.stairs.crossing_problem() is None
    doc = json.loads(map_sync.zones_document("m", [saved.model_dump(mode="json")]))
    gate = nav_zones.NavZoneGate(nav_zones.parse_zones(doc), margin_m=0.4)
    assert [z.zone_id for z in gate.crossings()] == ["z-1"]
    assert gate.check(*bottom) is None and gate.check(*top) is None
    assert gate.check(3.0, 0.8) == "in_stairs_zone: 관리실 앞 계단"

    [crossing] = step_crossings.crossings_on_path([(3.0, -3.0), (3.0, 5.0)], gate.crossings())
    assert crossing.direction == "up"
    assert crossing.landing[:2] == pytest.approx(bottom)
    [down] = step_crossings.crossings_on_path([(3.0, 5.0), (3.0, -3.0)], gate.crossings())
    assert down.direction == "down" and down.landing[:2] == pytest.approx(top)


def test_a_landing_on_the_zone_margin_is_refused_which_is_why_the_console_proposes_0_8_m():
    poly = [[0.0, 0.0], [6.0, 0.0], [6.0, 1.7], [0.0, 1.7]]
    raw = zone(polygon=poly, bottom_xy_m=[3.0, -0.4], top_xy_m=[3.0, 2.1])
    gate = nav_zones.NavZoneGate(nav_zones.parse_zones(zones_doc(raw)), margin_m=0.4)
    assert gate.check(3.0, -0.4) is not None
