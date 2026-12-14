"""COEX-style staircases in the stairs simulator (tests/stairs_sim.py), every
STAIRS_MODE (2026-12-14): the stairs walks were tuned on PICT (two 12-step
flights and a small turning landing); these are the shapes they have not
seen.

  * STRAIGHT-THROUGH: a long flight (20-26 steps), a landing 1.5-3 m deep
    with NO turn, and a second long flight on in the same direction.
  * ONE LONG FLIGHT: 28 steps floor to floor, no landing at all.

Walked up here; walked down in test_stairs_descent.py (which reuses the
builders below). The simulator is reused as it stands; two things it
assumes for PICT are generalised here, in this file only:

  * World.z_at cuts every flight into 12 treads: `StepsWorld` uses each
    flight's own step count, so a 24-step flight is 24 risers of ~0.16 m
    rather than 12 of ~0.33 m (and its last tread, the level it leads to,
    is ~0.3 m long, not 1/12 of the run).
  * A one-flight staircase has no `path[2]` and no landing: `OneFlightWell`
    / `OneFlightWorld` and `one_flight_free_space` stand in for the
    two-flight ones (Sim builds them through module globals, patched per
    test).

The invariants (as test_stairs_sim / test_stairs_hybrid /
test_stairs_landing_safety assert them): never lies down, sits or cuts the
motors with a foot on a step; never turns in place on a step and no corner
past the landing's walls; never a crab (vy) and every stick press inside
the unit stick; a press against a wall never lasts more than 2.5 s; a
line-up before each flight, made standing on level ground; ends level on
the right floor.
"""
from __future__ import annotations

import asyncio
import dataclasses
import math
import time

import numpy as np
import pytest

import stairs_sim as S
from stairs_alignment import Grid, free_space_from_grid

MODES = ("hybrid", "controller", "nav2")
RISER_M = 0.164
TREAD_M = 0.30
HEADING = 0.4                      # the stairs climb along this heading (rad): not an axis


# --- geometry ------------------------------------------------------------------------------


def _ahead(p, h, d, dz=0.0):
    return (p[0] + d * math.cos(h), p[1] + d * math.sin(h), p[2] + dz)


def _flight(start, steps, h=HEADING):
    """A flight of `steps` risers from `start` along `h`: (steps - 1) treads of
    TREAD_M, steps * RISER_M high."""
    return ("flight", start, _ahead(start, h, (steps - 1) * TREAD_M, steps * RISER_M))


def coex(steps1=24, depth=2.0, steps2=24, across=None, h=HEADING, start=(1.0, -2.0)):
    """Two long flights in a straight line with a `depth` m landing between
    them (no turn). The landing's free floor is the flights' width plus
    0.2 m either side (`across` overrides), `depth` from flight 1's top
    edge to flight 2's first riser -- honestly mapped."""
    f1 = _flight((start[0], start[1], 0.0), steps1, h)
    l_end = _ahead(f1[2], h, depth)
    f2 = _flight(l_end, steps2, h)
    path = (f1, ("landing", f1[2], l_end), f2)
    across = across or (-S.FLIGHT_W / 2 - 0.2, S.FLIGHT_W / 2 + 0.2)
    # The box runs to flight 2's first riser; past it is flight 2's own footprint.
    return S.Well(path, ((S.FLIGHT_W, steps1), (depth, None), (S.FLIGHT_W, steps2)),
                  tuple(S._box(f1[1], f1[2], depth, across)), f"COEX {steps1}+{depth:.1f}m+{steps2}")


@dataclasses.dataclass(frozen=True)
class OneFlightWell(S.Well):
    """One flight floor to floor, no landing."""

    @property
    def top_anchor(self):
        _k, s, e = self.path[0]
        h = S._h(s, e)
        return (e[0] + S.EXIT_GAP_M * math.cos(h), e[1] + S.EXIT_GAP_M * math.sin(h), h)

    @property
    def levels(self):
        return (self.path[0][1][2], self.path[0][2][2])


def one_flight(steps=28, h=HEADING, start=(1.0, -2.0)):
    f = _flight((start[0], start[1], 0.0), steps, h)
    return OneFlightWell((f,), ((S.FLIGHT_W, steps),), (), f"one flight {steps}")


class StepsWorld(S.World):
    """World with each flight's own step count (World.z_at assumes 12)."""

    def __init__(self, pose, level=0.0, floor=S.LOWER, well=S.PICT, straddle_m=None):
        if isinstance(well, OneFlightWell):
            # World.__init__ reads path[2] and box; give it a padded copy, then
            # put the one flight back.
            padded = S.Well(well.path * 3, well.meta * 3, ((0, 0), (1, 0), (1, 1)), well.name)
            super().__init__(pose, level=level, floor=floor, well=padded, straddle_m=straddle_m)
            self.well = well
            self.flights = (well.path[0],)
            self.levels = well.levels
            self.top_anchor = well.top_anchor
            self._steps = (well.meta[0][1],)
        else:
            super().__init__(pose, level=level, floor=floor, well=well, straddle_m=straddle_m)
            self._steps = (well.meta[0][1], well.meta[2][1])

    def z_at(self, p) -> float:
        f = self.flight_at(p)
        if f is not None:
            idx, frac = f
            _k, s, e = self.flights[idx]
            n = self._steps[idx] or 12
            return s[2] + (e[2] - s[2]) * min(1.0, math.ceil(frac * n - 1e-9) / n)
        return super().z_at(p)

    # One flight: no landing, so no walls round one.
    def _check_walls(self):
        if len(self.flights) == 2:
            super()._check_walls()

    def _outside_walls(self):
        return super()._outside_walls() if len(self.flights) == 2 else []

    def _track_landing(self):
        if len(self.flights) == 2:
            super()._track_landing()


def one_flight_free_space(well, obstacles=(), burn_margin_m=S.BURN_MARGIN_M):
    """The planning grids for a one-flight well: the lower floor open (the
    flight's footprint is open; the walks mask it), the upper floor open but
    for the flight's burn (stair_burn)."""
    if not isinstance(well, OneFlightWell):
        return _walled_free_space(well, obstacles, burn_margin_m)
    from stair_align import _point_in_polygon
    burns = S.upper_burns(well, burn_margin_m) if burn_margin_m is not None else []

    def free_space(floor, centre, masks):
        origin = (centre[0] - 10.0, centre[1] - 10.0)
        free = np.ones((400, 400), bool)
        if floor != S.LOWER and burns:
            xs = origin[0] + (np.arange(400) + 0.5) * 0.05
            ys = origin[1] + (np.arange(400) + 0.5) * 0.05
            xx, yy = np.meshgrid(xs, ys)
            for poly in burns:
                free &= ~_point_in_polygon(xx, yy, np.asarray(poly, float))
        return free_space_from_grid(Grid(free, 0.05, origin), centre, masks)
    return free_space


_walled_free_space = S.walled_free_space


@pytest.fixture(autouse=True)
def generalised_sim(monkeypatch):
    """Sim builds its World and its planning grids from these globals."""
    monkeypatch.setattr(S, "World", StepsWorld)
    monkeypatch.setattr(S, "walled_free_space", one_flight_free_space)


# --- plans ---------------------------------------------------------------------------------


def _placement_path(well):
    """S.placements reads only path[2]: the last flight's."""
    return (None, None, well.path[-1])


def plan(well, direction, anchor="placement"):
    from stairs_step import plan_for_staircase
    known = {"placement": S.placements(path=_placement_path(well)), "none": None}[anchor]
    built = plan_for_staircase(dataclasses.make_dataclass("Step", ["direction", "speedRatio"])(direction, 10),
                               S.staircase(well.path, well.meta), known)
    return dataclasses.replace(built, zone_name="COEX stairs")


def start_pose(well, down):
    if down:
        return S.top_of_flight_two(well=well)
    return S.foot_of_flight_one(well=well)


def make_sim(make_config, mode, well, down=False, **kw):
    if down:
        return S.Sim(make_config, mode, start=start_pose(well, True), level=well.levels[-1], floor=S.UPPER,
                     well=well, **kw)
    return S.Sim(make_config, mode, start=start_pose(well, False), well=well, **kw)


# --- watching ------------------------------------------------------------------------------


WALL_LIMIT_S = 180.0


async def walk(sim, the_plan, limit_s=1500.0):
    task = sim.start(the_plan)
    started = time.monotonic()
    while not task.done():
        await asyncio.sleep(0)
        if time.monotonic() - started > WALL_LIMIT_S:
            task.print_stack()
            task.cancel()
            raise AssertionError(f"the walk is stuck: {WALL_LIMIT_S:g} s of real time")
        if sim.world.t > limit_s:
            task.cancel()
            raise AssertionError(f"still walking at t={sim.world.t:.0f} s")
        if "stairs_help" in sim.voice.said:
            # Held, calling for help (stairs_landing_sweep.walk_once): say where, then stop the mission.
            w = sim.world
            where = (f"held calling for help at t={w.t:.0f} s: truth ({w.x:.2f}, {w.y:.2f}, "
                     f"{math.degrees(w.yaw):.1f} deg), level {w.level:.2f}, on a flight {w.on_flight()}, "
                     f"pressed {w.pressed}, collisions {w.collisions[:2]}, phase {getattr(sim.controller, '_phase', None)}")
            sim.stopped = True
            await sim.sender.stop_all_motion("Stop mission")
            for _ in range(20000):
                if task.done():
                    break
                await asyncio.sleep(0)
            if not task.done():
                task.cancel()
            raise AssertionError(where)
    return task


def watch_line_ups(sim):
    """Every line-up: (label, on a step?, level, t) when it began."""
    aligner = sim.controller.aligner
    seen = []
    if aligner is None:
        return seen
    align = aligner.align
    w = sim.world

    async def recording(prior, **kw):
        seen.append((prior.label, w.on_flight(), round(w.level, 3), round(w.t, 1)))
        return await align(prior, **kw)
    aligner.align = recording
    return seen


def watch_flights(sim):
    """The order the flights were first stepped on (World flight index, in
    the lower floor's bottom-to-top order) and the line-ups made by then."""
    w = sim.world
    move, set_pose = w.move, w.set_map_pose
    first = []
    w.side_m = 0.0          # the furthest any corner stood from its flight's centre line, on the flight

    def note():
        if w.on_flight() and w.cur is not None:
            if w.cur not in [f for f, _t in first]:
                first.append((w.cur, round(w.t, 1)))
            _k, s, e = w.flights[w.cur]
            for p in w.corners():
                along, across, run = w._along(p, s, e)
                if 0.0 <= along <= run:
                    w.side_m = max(w.side_m, abs(across))

    def moving(dx_body, dyaw):
        move(dx_body, dyaw)
        note()

    def placing(x, y, yaw):
        set_pose(x, y, yaw)
        note()
    w.move, w.set_map_pose = moving, placing
    return first


def watch_presses(sim):
    """The longest the walls held the body still in one go (s)."""
    w = sim.world
    move = w.move
    state = {"from": None, "prev": None}
    longest = [0.0]

    def moving(dx_body, dyaw):
        before = w.pressed
        move(dx_body, dyaw)
        if w.pressed != before:
            if state["prev"] is None or w.t - state["prev"] > 0.15:
                state["from"] = w.t
            state["prev"] = w.t
            longest[0] = max(longest[0], w.t - state["from"])
    w.move = moving
    return longest


def watch(sim):
    return SimpleWatch(watch_line_ups(sim), watch_flights(sim), watch_presses(sim))


@dataclasses.dataclass
class SimpleWatch:
    line_ups: list
    flights: list
    pressed: list


def assert_safe_and_arrived(sim, seen, *, down, n_flights):
    """The walk ended level on the right floor, and every invariant held."""
    w = sim.world
    assert w.floor == (S.LOWER if down else S.UPPER), w.floor
    assert abs(w.level - (w.levels[0] if down else w.levels[-1])) < 1e-6 and not w.on_flight()
    assert w.max_pitch_deg > 20
    sim.never_cut_on_a_flight()
    # Walks the flight straight: no corner past its side (a body off its line by
    # more than the flight's width allows rubs the wall or the balustrade).
    assert w.side_m <= S.FLIGHT_W / 2 + 0.02, f"a corner {w.side_m:.2f} m from a flight's centre line (half width " \
        f"{S.FLIGHT_W / 2:.2f} m)"
    sim.stayed_inside()
    # Walks straight, turns in place: never a crab, every stick press inside the stick.
    assert sim.drive.sent, "the drive channel never moved the robot"
    assert all(abs(v[1]) < 1e-9 for v in sim.drive.sent), "a crab (vy) was sent"
    assert all(abs(v[0]) <= 1.0 + 1e-9 and abs(v[2]) <= 1.0 + 1e-9 for v in sim.drive.sent), \
        max(sim.drive.sent, key=lambda v: max(abs(c) for c in v))
    # Never leans on a wall (World.hard_walls: a move into one is not made, so
    # world.collisions alone would miss it).
    assert w.pressed == 0, f"the walls stopped {w.pressed} moves (longest {seen.pressed[0]:.1f} s)"
    # Every flight stepped on, in travel order.
    order = [f for f, _t in seen.flights]
    expected = list(range(n_flights))
    assert order == (expected[::-1] if down else expected), seen.flights
    # A line-up before each flight, standing on level ground.
    assert seen.line_ups, "no line-up at all"
    assert all(not on for _l, on, _lv, _t in seen.line_ups), f"a line-up with a foot on a step: {seen.line_ups}"
    for k in range(1, n_flights + 1):
        label = f"flight {k}"
        when = [t for lab, _on, _lv, t in seen.line_ups if lab == label]
        assert when, f"no line-up for {label}: {seen.line_ups}"
        stepped = seen.flights[k - 1][1]
        assert min(when) <= stepped, f"{label} stepped on at {stepped} s before its line-up at {when}"


# --- known failures (2026-12-14): bugs to fix, kept strict so a fix shows ----------------
# Every one scales with the simulator's odometry model (3 % distance, 0.5 deg/m
# of yaw drift: World.move) -- an assumption, not a measurement. Nav2 mode
# passes them all partly because SimNav2 walks each goal's straight line with
# no drift at all.

DRIFT_ON_A_FLIGHT = (
    "long flight, odometry-only steering: flights are steered on odometry alone (no map fix on a flight), so "
    "the body ends the flight ~0.3 m (26 steps) / ~0.4 m (30) off its line and ~4 deg off; a straight-on "
    "landing's line-up space is only the flights' width (stairs_alignment.landing_polygons, straight-on "
    "branch), so no lateral shift fits and it is refused ON the landing (no_plan; controller at 30 steps: the "
    "landing fix is also ignored, 0.52 m > FIX_JUMP_LIMIT_M in StairsController._apply_fix, and the line-up is "
    "blocked, goal_does_not_fit)")
OFF_THE_SIDE = (
    "34-step flight, odometry-only steering: a corner reaches 0.61-0.66 m from the centre line of a 1.1 m "
    "flight -- past its side (the balustrade) before the top")
DESCENT_NEVER_REANCHORED = (
    "controller descent never re-anchors: StairsController._apply_fix returns on a descent "
    "(plan.entry_in_geometry set) and _align_landing passes detect=False on one, so the lower flight's line-up "
    "is made on ~7 m of odometry ('aligned 0.01 m off'; the truth 0.36 m off its line, 4 deg off); it walks "
    "into that flight's side, makes no progress and SAFE STOPs, held standing on the landing (or on the top "
    "step, balance_stand) calling for help")


def cases(wells, known=None):
    """(mode, well) params; `known`: {(well name, mode): reason} marked xfail(strict)."""
    known = known or {}
    return [pytest.param(mode, well, id=f"{well.name}-{mode}",
                         marks=[pytest.mark.xfail(strict=True, reason=known[(well.name, mode)])]
                         if (well.name, mode) in known else [])
            for well in wells for mode in MODES]


# --- the shapes ----------------------------------------------------------------------------


STRAIGHT = [coex(24, 2.0, 24), coex(20, 1.5, 26), coex(26, 3.0, 20), coex(30, 3.0, 20)]
UP_KNOWN = {("COEX 26+3.0m+20", "controller"): DRIFT_ON_A_FLIGHT, ("COEX 30+3.0m+20", "controller"): DRIFT_ON_A_FLIGHT,
            ("COEX 30+3.0m+20", "hybrid"): DRIFT_ON_A_FLIGHT}


@pytest.mark.parametrize("mode,well", cases(STRAIGHT, UP_KNOWN))
async def test_up_a_straight_through_landing(make_config, mode, well):
    sim = make_sim(make_config, mode, well, hard_walls=True)
    seen = watch(sim)
    task = await walk(sim, plan(well, "up"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=False, n_flights=2)
    if mode != "controller":
        x, y, _yaw = sim.world.map_pose()
        assert math.hypot(x - S.EXIT[0], y - S.EXIT[1]) < 0.4


ONE = [one_flight(28), one_flight(20), one_flight(34)]
ONE_KNOWN = {("one flight 34", "controller"): OFF_THE_SIDE, ("one flight 34", "hybrid"): OFF_THE_SIDE}


@pytest.mark.parametrize("mode,well", cases(ONE, ONE_KNOWN))
async def test_up_one_long_flight(make_config, mode, well):
    sim = make_sim(make_config, mode, well)
    seen = watch(sim)
    task = await walk(sim, plan(well, "up"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=False, n_flights=1)
    assert [c[0] for c in sim.switcher.calls] == [S.UPPER]


async def test_the_one_flight_world_is_the_staircase_it_says(make_config):
    """The generalised simulator itself: a 28-step flight reads ~29 deg on
    it, 28 risers of 0.164 m, and level at both ends."""
    well = one_flight(28)
    w = StepsWorld(S.foot_of_flight_one(well=well), well=well)
    _k, s, e = well.path[0]
    h = S._h(s, e)
    w.x, w.y, w.yaw = s[0] + 3.0 * math.cos(h), s[1] + 3.0 * math.sin(h), h
    w._update_level()
    assert w.on_flight() and 20 < w.pitch_deg() < 35
    zs = {round(w.z_at(_ahead(s, h, a)[:2]), 3) for a in np.linspace(0.01, (28 - 1) * TREAD_M - 0.01, 400)}
    assert len(zs) == 28 and max(zs) == pytest.approx(28 * RISER_M, abs=1e-6)


async def test_the_straight_world_counts_its_own_steps(make_config):
    well = coex(24, 2.0, 24)
    w = StepsWorld(S.foot_of_flight_one(well=well), well=well)
    _k, s, e = well.path[0]
    h = S._h(s, e)
    zs = {round(w.z_at(_ahead(s, h, a)[:2]), 3) for a in np.linspace(0.01, 23 * TREAD_M - 0.01, 400)}
    assert len(zs) == 24
