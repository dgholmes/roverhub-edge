"""PICT 3F -> 2F, 2026-12-14 18:31-18:33 (map map-pict-two-scans-defaults2-
f0b163, STAIRS_MODE=hybrid, STAIRS_GAIT=rl), in the stairs simulator
(tests/stairs_sim.py): a DESCENT that walked flight 1 into the landing's
glass and was then refused on the landing.

What the journal shows:

* The detector confirmed no down flight, from the top (6 and 7 frames) or
  from the landing (7): the lidar sees a floor's end only facing it from
  ~1.4 m back (stair_detector.detect_drop_edge, the blind patch), and on
  the landing flight 2's edge was behind and beside the robot. The line-up
  at the top used the map (the robot was localised there).
* Flight 1 down: odometry read SHORT. The height was at the landing's
  level from "along 3.14/3.41 m" (pitched 14-16 deg on the last steps from
  2.97, level from 3.20), yet the controller walked on until odometry said
  0.43 m past the end (3.84): in truth ~1.07 m past by the height's timing,
  the nose at the glass (the map's landing is 1.48 m deep, the glass
  ~1.43 m by a phone).
* The localiser was lost; the landing's line-up planned on odometry from
  the flight's end -- the same short odometry -- so the live scan laid the
  glass ~0.6 m nearer the edge than it is, the landing left no 0.43-0.90 m
  standoff, and the line-up was refused "goal_does_not_fit".

DOWN AT THE BOTTOM (stairs_controller) moves the pose on to the flight's
end once the height is a whole flight lower: the slip before the bottom
goes, the hind clearance after it is walked as before. It takes out only
what the height proves, so a large slip still leaves the robot further on
than odometry says -- these tests pin how far.

The simulator's odometry reads `flight_odom_scale` of the distance on a
step (World.flight_odom_scale), the detector is blind going down
(SimLink.blind), the localiser is lost from flight 1 on, the live scan is
the truth's (test_stairs_live_scan.FakeLocalScan), and the walls stop the
body (hard_walls).
"""
import asyncio
import logging
import math
import re

import pytest

import stairs_sim as S
from test_stairs_hybrid import META, PATH, _walk, flight_ends, goals_while_lost
from test_stairs_live_scan import FakeLocalScan
from stairs_step import StairsLandingStop  # a refusal on a landing pauses the run (resume)

# The map's staircase today (map.json stairs-0-1-1): the landing 1.48 m deep.
META_1214 = (META[0], (1.48, None), META[2])
# Measured with a phone, 2026-12-13: 1.43 m from the top step to the glass.
GLASS_M = 1.43
ACROSS = (-0.62, 2.02)
# The 18:32 descent: z level at 2.93 of 3.41 m, pitch level at 3.20 -- about
# 15 % short over the flight.
SLIP = 0.85


def well(depth=GLASS_M):
    return S.Well(PATH, META_1214, tuple(S._box(PATH[0][1], PATH[0][2], depth, ACROSS)),
                  f"PICT 12-14 {depth:.2f} m")


def lost_from_the_first_step(sim):
    """The localiser loses the robot once a foot is on flight 1 of the
    descent (after the floor switch at the top) and never finds it again."""
    w = sim.world
    move = w.move

    def moving(dx_body, dyaw):
        move(dx_body, dyaw)
        if w.cur is not None and not w.nav_lost and w.floor == S.LOWER:
            w.nav_lost, w.map_error = True, (0.3, -0.2, 0.1)
    w.move = moving


def truth_at_each_flight_end(sim):
    """[(on a flight?, past the exit (m)) the moment each flight's walk
    returns], the truth."""
    c, w, seen = sim.controller, sim.world, []
    walk = c._walk_flight

    async def walking(*a, **k):
        result = await walk(*a, **k)
        seen.append((w.on_flight(), w.past_exit()))
        return result
    c._walk_flight = walking
    return seen


def descent_sim(make_config, mode="hybrid", *, slip=SLIP, depth=GLASS_M, scan=True, lost=True):
    w = well(depth)
    sim = S.Sim(make_config, mode, start=S.top_of_flight_two(well=w), level=w.levels[2], floor=S.UPPER, well=w,
                landing_grid=False, hard_walls=True)
    sim.world.flight_odom_scale = slip
    sim.link.blind = ("down",)
    if scan and mode == "hybrid":
        sim.walk_obj._local_scan = FakeLocalScan(sim.world)
    if lost:
        lost_from_the_first_step(sim)
    return sim


@pytest.mark.parametrize("mode", ["hybrid", "controller"])
async def test_a_descent_lost_on_the_landing_reaches_2f(make_config, mode):
    """Odometry as on every other flight (97 %): lost on the landing, the
    hybrid lines up flight 2 on odometry from flight 1's end, inside the
    live scan, and walks down to 2F."""
    sim = descent_sim(make_config, mode, slip=0.97)
    w = sim.world
    lost_goals = goals_while_lost(sim)
    at_end = truth_at_each_flight_end(sim)
    task = await _walk(sim, S.plan_down(well=w.well))
    task.result()
    assert w.floor == S.LOWER and abs(w.level) < 1e-6 and not w.on_flight()
    assert w.nav_lost or mode != "hybrid", "the test must stay lost on the landing"
    assert w.pressed == 0 and not w.collisions
    # Where each flight's walk stopped, the truth: the whole body off it.
    assert at_end and all(not on and past is not None for on, past in at_end), at_end
    assert not lost_goals and not getattr(sim.walk_obj, "fallbacks", [])
    sim.never_cut_on_a_flight()
    sim.stayed_inside()


@pytest.mark.parametrize("mode", ["hybrid", "controller"])
async def test_a_descent_whose_odometry_slips_15_percent_stops_off_the_glass(make_config, mode):
    """18:32's slip (85 % on the steps): before DOWN AT THE BOTTOM the body
    walked 1.03 m past the flight's end believing 0.42 and pushed the glass
    (20 pressed moves); now it stops off the flight and off the glass. On a
    1.43 m landing that is still ~0.9 m past the end believing 0.43, and the
    lost hybrid's line-up, laid on that, is refused standing -- with the
    numbers (test_a_landing_too_short_for_the_line_up_says_why_with_the_numbers)."""
    sim = descent_sim(make_config, mode, slip=SLIP)
    w = sim.world
    lost_goals = goals_while_lost(sim)
    at_end = truth_at_each_flight_end(sim)
    task = await _walk(sim, S.plan_down(well=w.well))
    err = task.exception()
    assert w.pressed == 0 and not w.collisions, (w.pressed, w.collisions[:3])
    assert at_end and not at_end[0][0] and at_end[0][1] is not None
    # Off the glass -- but not FRONT_CLEAR_M (0.15 m) off it: ~0.14 m.
    assert w.max_past_onto_landing is not None and w.max_past_onto_landing + S.HALF_BODY < GLASS_M
    assert not w.on_flight() and not lost_goals
    if mode == "controller":
        assert err is None and w.floor == S.LOWER and abs(w.level) < 1e-6
    else:
        # STILL OPEN: lost, the line-up plans ~0.48 m short of the truth and
        # is refused -- with the numbers.
        assert isinstance(err, (RuntimeError, StairsLandingStop)) and "live lidar" in str(err) and "the body needs" in str(err), err
    sim.never_cut_on_a_flight()
    sim.stayed_inside()


@pytest.mark.xfail(strict=True, reason="OPEN: a 15 % descent slip leaves the lost hybrid's pose ~0.48 m short; "
                   "its line-up on PICT's 1.43 m landing is refused (operator decision pending)")
async def test_lost_on_the_landing_after_a_15_percent_slip_the_hybrid_reaches_2f(make_config):
    sim = descent_sim(make_config, "hybrid", slip=SLIP)
    task = await _walk(sim, S.plan_down(well=sim.world.well))
    task.result()
    assert sim.world.floor == S.LOWER and abs(sim.world.level) < 1e-6


async def test_the_flight_end_carries_less_of_the_slip(make_config):
    """Where the controller believes flight 1 ended (FlightEnd.past_m)
    against the truth, odometry 15 % short on the steps: 0.61 m out before
    DOWN AT THE BOTTOM, under 0.5 m now; and with odometry right (97 %) it
    stays within 0.15 m."""
    errors = {}
    for slip in (SLIP, 0.97):
        sim = descent_sim(make_config, slip=slip)
        at_end = truth_at_each_flight_end(sim)
        ends = flight_ends(sim)
        task = await _walk(sim, S.plan_down(well=sim.world.well))
        await asyncio.sleep(0)
        task.exception()
        assert ends and at_end and at_end[0][1] is not None
        errors[slip] = at_end[0][1] - ends[0].past_m
    assert 0.0 <= errors[SLIP] < 0.5, errors
    assert abs(errors[0.97]) <= 0.15, errors


async def test_the_line_up_names_the_pose_it_planned_from_while_lost(make_config, caplog):
    """18:32:47: "lining up on the map's staircase from the localised pose"
    -- while lost. The pose was odometry from the flight's end; say so."""
    sim = descent_sim(make_config, slip=0.97)
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_alignment")
    task = await _walk(sim, S.plan_down(well=sim.world.well))
    task.result()
    said = [r.getMessage() for r in caplog.records if "nothing confirmed by the detector" in r.getMessage()]
    assert said
    landing = [m for m in said if m.startswith("stairs alignment: flight 2")]
    assert landing and all("localised pose" not in m and "odometry" in m for m in landing), landing


@pytest.mark.parametrize("depth,slip", [(1.0, 0.97), (GLASS_M, SLIP)])
async def test_a_landing_too_short_for_the_line_up_says_why_with_the_numbers(make_config, depth, slip):
    """The live scan leaves no line-up: refused standing on the landing,
    and the reason says where the lidar saw the wall ahead of the nose, how
    deep that leaves the landing behind the next flight's edge on its centre
    line (and the map's), what the body needs there -- and so whether depth
    is what failed. A 1.0 m landing: the body stops ~0.86 m past the edge
    and the scan leaves ~0.82 m, under the 0.83 m the 0.43 m standoff needs.
    18:32's slip on PICT's 1.43 m: deep enough, but no turn in place fits."""
    sim = descent_sim(make_config, depth=depth, slip=slip)
    task = await _walk(sim, S.plan_down(well=sim.world.well))
    err = task.exception()
    w = sim.world
    assert isinstance(err, (RuntimeError, StairsLandingStop)), err
    msg = str(err)
    assert not w.on_flight() and abs(w.level - w.levels[1]) < 1e-6
    assert "live lidar" in msg and "ahead of the nose" in msg, msg
    m = re.search(r"leaves (\d\.\d\d) m deep .* the body needs (\d\.\d\d) m", msg)
    assert m, msg
    room, need = float(m.group(1)), float(m.group(2))
    if room >= need:
        assert "the depth is enough" in msg, msg
    else:
        assert "too shallow for any line-up" in msg and "goal_does_not_fit" in msg, msg
    assert (room < need) == (depth < 1.2), (depth, room, need)
    sim.never_cut_on_a_flight()


# --- C: the re-anchor's evidence, replayed from the 18:32 journal ---------------
# (time s, odometry along m, pitch deg, z m) of flight 1 down, 2 Hz from the
# journal (18:32:04.38 = 0); start_odom was read standing level at z 3.53.
JOURNAL_1832 = [
    (0.0, -0.57, 0.0, 3.53), (3.05, -0.11, 12.9, 3.44), (16.4, 2.90, 24.7, 1.58), (16.9, 2.93, 17.6, 1.57),
    (17.4, 2.97, 15.8, 1.57), (17.9, 3.02, 15.9, 1.58), (18.4, 3.08, 16.1, 1.58), (18.95, 3.12, 13.9, 1.57),
    (19.45, 3.14, 7.3, 1.56), (19.95, 3.20, 0.8, 1.54), (20.5, 3.29, 0.6, 1.53), (21.0, 3.36, 0.7, 1.54),
    (21.5, 3.44, 0.6, 1.54), (22.0, 3.50, 0.3, 1.54), (22.5, 3.57, 0.6, 1.54), (23.0, 3.63, 0.4, 1.54),
    (23.5, 3.70, 0.4, 1.54), (24.0, 3.77, 0.5, 1.54), (24.5, 3.83, 0.2, 1.54),
]
RUN_1832, DROP_1832, STEPS_1832 = 3.408, 2.015, 12


def _replay(samples, run=RUN_1832, drop=DROP_1832, steps=STEPS_1832, dt=0.1):
    """(the along DOWN AT THE BOTTOM first read low at, how far it moves the
    pose on) on `samples` (interpolated to the controller's 10 Hz), or None
    -- the controller's rule, on the journal's numbers."""
    import stairs_controller as sc
    tol = min(sc.DESCENT_LOW_TOL_M, sc.DESCENT_LOW_RISER_SHARE * drop / steps)
    bottom_from = run - tol * run / drop
    start_z, since = samples[0][3], None
    seq = samples[1:]
    for (t0, a0, p0, z0), (t1, a1, p1, z1) in zip(seq, seq[1:], strict=False):
        n = max(1, round((t1 - t0) / dt))
        for k in range(n):
            f = k / n
            t, a, z = t0 + f * (t1 - t0), a0 + f * (a1 - a0), z0 + f * (z1 - z0)
            p = p0 + f * (p1 - p0)
            if start_z - z >= drop - tol and a >= sc.FLIGHT_DONE_FRACTION * run and p < sc.CLIMB_PITCH_DEG:
                since = since or (t, a)
                if t - since[0] >= sc.DESCENT_LOW_HOLD_S - 1e-9:
                    return since[1], bottom_from - since[1]
            else:
                since = None
    return None


def test_the_1832_descent_moves_its_pose_on_at_the_bottom_not_on_the_last_steps():
    """By the journal: low from along 3.14 (z 1.56) -- never at 1.57-1.58 m,
    pitched 14-16 deg on the last steps -- and the pose moved on 0.18 m, to
    0.085 m short of the flight's end: the stop then still walks the whole
    hind clearance past it."""
    from stairs_controller import descent_low
    need, drop = descent_low(S.plan_down(well=well()), 0)
    assert abs(drop - DROP_1832) < 0.01 and abs((drop - need) - 0.0504) < 0.002, (drop, need)
    first, shift = _replay(JOURNAL_1832)
    assert 3.12 < first <= 3.17 and 0.15 < shift < 0.2, (first, shift)
    # A centimetre lower on the last steps (pitched 14-17 deg) still does not
    # count: the pitch must be under CLIMB_PITCH_DEG too.
    lower = [(t, a, p, z - (0.01 if p > 10.0 and a > 2.9 else 0.0)) for t, a, p, z in JOURNAL_1832]
    assert _replay(lower)[0] > 3.12
    # A body held level HALF A RISER HIGH (the RL gait's hold, 0.084 m) from
    # the last steps on never counts as at the bottom.
    high = [(t, a, p, z + (0.084 if a > 2.9 else 0.0)) for t, a, p, z in JOURNAL_1832]
    assert _replay(high) is None


# --- B: why "down" was never seen ---------------------------------------------------
# The X1 backpack's Mid-360S, measured (test_stair_detector.DOWN_LIDAR).
DOWN_LIDAR = dict(sensor_xyz=(0.234, 0.0, 0.567), sensor_pitch_deg=20.0)


def _down_cloud(edge_world, descent_world, robot):
    """What the lidar sees of a flight falling away from `edge_world`
    along `descent_world`, from `robot` (x, y, yaw): body frame."""
    from stair_synth import body_scan, down_flight_surfaces
    ex, ey, _ = S.carry((edge_world[0], edge_world[1], 0.0), robot, (0.0, 0.0, 0.0))
    descent = S._wrap(descent_world - robot[2])
    surfaces = down_flight_surfaces((ex, ey), descent, riser=0.168, tread=0.28, steps=12, width=1.24)
    return body_scan(surfaces, **DOWN_LIDAR), (ex, ey), descent


def _detect_down(cloud, edge, descent):
    import stair_detector as sd
    prior = sd.StairPrior(edge_xy=edge, heading_rad=S._wrap(descent + math.pi), riser_m=0.168, tread_m=0.28,
                          width_m=1.24, direction="down")
    return sd.detect_stairs(cloud, ground_z=0.0, prior=prior, sensor_xy=(0.234, 0.0))


# PICT's landing (lower floor's frame, map.json stairs-0-1-1): flight 2 of
# the descent falls from flight 1's top edge of the ascent, back down it.
_EDGE2 = PATH[0][2][:2]
_DESCENT2 = S._h(PATH[0][2], PATH[0][1])
_H1 = S._h(PATH[2][2], PATH[2][1])        # walking down the descent's flight 1


@pytest.mark.parametrize("robot,why", [
    # 18:32:42: on the landing, 0.43 m past the end of the flight walked,
    # facing the glass; flight 2's edge behind and beside it.
    ((PATH[2][1][0] + 0.43 * math.cos(_H1), PATH[2][1][1] + 0.43 * math.sin(_H1), _H1), "landing, as stopped"),
    # The same, had odometry been right: ~1.07 m past.
    ((PATH[2][1][0] + 1.07 * math.cos(_H1), PATH[2][1][1] + 1.07 * math.sin(_H1), _H1), "landing, at the glass"),
    # Facing flight 2 from where the landing's line-up stands (0.55 m back).
    ((_EDGE2[0] - 0.55 * math.cos(_DESCENT2), _EDGE2[1] - 0.55 * math.sin(_DESCENT2), _DESCENT2),
     "line-up standoff"),
])
def test_the_lidar_cannot_see_a_down_flight_from_where_the_1832_run_looked(robot, why):
    cloud, edge, descent = _down_cloud(_EDGE2, _DESCENT2, robot)
    assert _detect_down(cloud, edge, descent) is None, why


def test_facing_a_down_flight_from_1_5_m_it_is_seen():
    """The control: the same flight, facing it 1.5 m back -- which needs a
    landing at least 1.5 + half the body deep behind the edge, and PICT's is
    1.43-1.48 m."""
    robot = (_EDGE2[0] - 1.5 * math.cos(_DESCENT2), _EDGE2[1] - 1.5 * math.sin(_DESCENT2), _DESCENT2)
    cloud, edge, descent = _down_cloud(_EDGE2, _DESCENT2, robot)
    det = _detect_down(cloud, edge, descent)
    assert det is not None and det.direction == "down"
