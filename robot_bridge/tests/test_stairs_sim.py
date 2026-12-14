"""Full staircase walks in the stairs simulator (tests/stairs_sim.py), every
STAIRS_MODE, with the stops and fallbacks of spec 2026-12-12 (task 4)."""
import asyncio
import math
import time

import pytest

import stairs_sim as S
from stairs_step import StairsStopped

MODES = ("hybrid", "controller", "nav2")


def _sim(make_config, mode, down=False, well=S.PICT, **kw):
    if down:
        return S.Sim(make_config, mode, start=S.top_of_flight_two(well=well), level=well.levels[2], floor=S.UPPER,
                     well=well, **kw)
    return S.Sim(make_config, mode, start=S.foot_of_flight_one(well=well), well=well, **kw)


# Real seconds a walk may take: the sim clock stands still while a walk
# waits on a real thread (the planner), so a hang there never reaches
# limit_s -- this catches it, with the walk's stack.
WALL_LIMIT_S = 120.0


def _wall_check(task, started):
    if time.monotonic() - started > WALL_LIMIT_S:
        task.print_stack()
        task.cancel()
        raise AssertionError(f"the walk is stuck: {WALL_LIMIT_S:g} s of real time")


async def _walk(sim, plan, limit_s=400.0, task=None):
    task = task or sim.start(plan)
    started = time.monotonic()
    while not task.done():
        await asyncio.sleep(0)
        _wall_check(task, started)
        if sim.world.t > limit_s:
            task.cancel()
            raise AssertionError(f"still walking at t={sim.world.t:.0f} s")
    return task


async def _until_t(sim, task, predicate, limit_s=400.0):
    started = time.monotonic()
    while not predicate():
        assert not task.done(), f"the walk ended first: {task.exception() if not task.cancelled() else 'cancelled'}"
        await asyncio.sleep(0)
        _wall_check(task, started)
        assert sim.world.t < limit_s, "never happened"


def _wire(state):
    """The walk's state_dict through the shared StairsState, as main.py
    publishes it. The four 2026-12-12 fields are checked only where this
    environment's shared/ has them (master drops them silently)."""
    from shared.schemas.robot_state import StairsState
    wire = StairsState(**state)
    for key in ("held_standing", "walker", "fallbacks", "alignment"):
        if key in StairsState.model_fields:
            assert getattr(wire, key) == state.get(key, getattr(wire, key)), key
    return wire


def _flight(sim, idx):
    return sim.world.cur == idx and sim.world.on_flight()


def _frac(sim):
    """How far up the flight the robot's centre is (0..1)."""
    w = sim.world
    _k, s, e = w.flights[w.cur]
    along, _a, run = w._along((w.x, w.y), s, e)
    return along / run


@pytest.mark.parametrize("mode", MODES)
async def test_up_2f_to_3f(make_config, mode):
    sim = _sim(make_config, mode)
    task = await _walk(sim, S.plan_up())
    task.result()
    w = sim.world
    assert w.floor == S.UPPER and abs(w.level - 3.99) < 1e-6 and not w.on_flight()
    assert w.max_pitch_deg > 20
    sim.never_cut_on_a_flight()
    assert [c[0] for c in sim.switcher.calls] == [S.UPPER]
    sim.stayed_inside()
    if mode != "controller":
        # The walk ends at the exit pose on 3F.
        x, y, _yaw = w.map_pose()
        assert math.hypot(x - S.EXIT[0], y - S.EXIT[1]) < 0.4
    print(mode, "up", round(w.t, 1), "s; alignment:", getattr(sim.walk_obj, "alignment_note", None))


@pytest.mark.parametrize("mode", MODES)
async def test_down_3f_to_2f(make_config, mode):
    sim = _sim(make_config, mode, down=True)
    task = await _walk(sim, S.plan_down())
    task.result()
    w = sim.world
    assert w.floor == S.LOWER and abs(w.level) < 1e-6 and not w.on_flight()
    sim.never_cut_on_a_flight()
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER]
    sim.stayed_inside()
    print(mode, "down", round(w.t, 1), "s")


# --- tight landings (WALK-ON; the landing is the map's cut by the planning grid) ----------------

# Level confirmed 0.45 m past the edge, and the simulator's truth to match
# (straddle + the hold's creep): the tightest landings walk.
TIGHT = dict(level_at_m=0.45, straddle_m=0.45 - S.LEVEL_CREEP_M)

LANDINGS = [S.switchback(d) for d in (0.9, 1.0, 1.05, 1.1, 1.2, 1.3, 1.4)] + [
    S.l_landing(d) for d in (1.1, 1.2, 1.4)] + [S.l_landing(1.2, side=-1)] + [
    S.l_landing(d, across=d) for d in (1.2, 1.3)]
WALKED = {}


async def _landing_walk(make_config, mode, well, down):
    sim = _sim(make_config, mode, down=down, well=well)
    plan = S.plan_down(well=well) if down else S.plan_up(well=well)
    task = await _walk(sim, plan, limit_s=900)
    err = task.exception()
    w = sim.world
    if err is None:
        assert w.floor == (S.LOWER if down else S.UPPER) and not w.on_flight()
    else:
        # Refused at the ENTRY, before a foot touched a step, with the reason.
        assert not w.was_on_flight, f"{well.name} {mode}: stopped on the stairs: {err}"
        assert "alignment refused" in str(err) and "landing" in str(err), str(err)
    sim.never_cut_on_a_flight()
    sim.stayed_inside()
    WALKED[(mode, well.name, down)] = "walks" if err is None else f"refused: {str(err)[:90]}"
    return err


@pytest.mark.parametrize("down", [False, True], ids=["up", "down"])
@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("well", LANDINGS, ids=[w.name for w in LANDINGS])
async def test_a_landing_walks_or_is_refused_at_the_entry(make_config, mode, well, down):
    err = await _landing_walk(make_config, mode, well, down)
    print(mode, well.name, "down" if down else "up", "->", WALKED[(mode, well.name, down)])
    del err


@pytest.mark.parametrize("mode", MODES)
async def test_estop_on_flight_one_onto_a_tight_landing_cuts_only_with_the_hind_feet_off(make_config, mode):
    """A 1.05 m switchback (nav2 tops up through the drive there) with level
    confirmed by 0.45 m (STAIRS_LEVEL_AT_M; the truth to match): an E-Stop
    mid-flight finishes onto the landing and cuts only once the body's
    centre is past the hind-clear minimum, inside the walls."""
    well = S.switchback(1.05)
    sim = _sim(make_config, mode, well=well, **TIGHT)
    task = sim.start(S.plan_up(well=well))
    await _until_t(sim, task, lambda: _flight(sim, 0) and _frac(sim) > 0.5)
    done = await sim.estop()
    assert done.result.get("deferred_until_level") is True, done.result
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped) as stopped:
        task.result()
    assert stopped.value.trigger == "estop" and stopped.value.where == "landing"
    assert sim.adapter.cuts, "never cut"
    x, y, on_flight = sim.adapter.cuts[0]
    _k, s, e = sim.world.flights[0]
    along, _a, run = sim.world._along((x, y), s, e)
    past = along - run
    assert not on_flight and past >= 0.43 - 0.05, (past, on_flight)   # the truth: the hind feet off the step
    sim.never_cut_on_a_flight()
    sim.stayed_inside()
    print(mode, well.name, "cut at", round(past, 2), "m past the edge")


async def test_nav2_second_estop_while_clearing_the_step_holds_standing(make_config):
    """nav2 on a 1.05 m switchback tops up off the step through the drive.
    A first E-Stop mid-flight lets that top-up finish to level ground; a
    SECOND press during it stops it at once and holds standing (motors
    on) -- never carried on through, never a level-ground lie-down with
    the hind feet on the step."""
    from stair_align import Straight
    well = S.switchback(1.05)
    sim = _sim(make_config, "nav2", well=well, **TIGHT)
    walk = sim.walk_obj
    original = walk.mover.run_primitives
    fired = {}

    async def run_primitives(primitives, *, should_stop=lambda: None):
        if (not fired and walk._deferred_estop and len(primitives) == 1
                and isinstance(primitives[0], Straight) and primitives[0].distance_m > 0):
            fired["second"] = await sim.estop("ESTOP-2")
            fired["where"] = (sim.world.x, sim.world.y)
        return await original(primitives, should_stop=should_stop)

    walk.mover.run_primitives = run_primitives
    task = sim.start(S.plan_up(well=well))
    await _until_t(sim, task, lambda: _flight(sim, 0) and _frac(sim) > 0.5)
    first = await sim.estop()
    assert first.result.get("deferred_until_level") is True, first.result
    await _until_t(sim, task, lambda: "stairs_help" in sim.voice.said)
    assert fired, "the drive never topped up off the step"
    assert fired["second"].result == {"held_on_flight": True}, fired["second"].result
    assert abs(sim.world.x - fired["where"][0]) < 0.05 and abs(sim.world.y - fired["where"][1]) < 0.05, \
        "kept walking after the second E-Stop"
    state = walk.state_dict()
    assert state["held_standing"] is True, state
    _wire(state)
    assert "balance_stand" in sim.adapter.set_state_calls
    assert not any(c in ("emergency", "ready", "passive") for c in sim.adapter.set_state_calls), \
        sim.adapter.set_state_calls
    sim.stopped = True
    await sim.sender.stop_all_motion("Stop mission")
    await _walk(sim, None, task=task)
    sim.never_cut_on_a_flight()
    sim.stayed_inside()


@pytest.mark.parametrize("down", [False, True], ids=["up", "down"])
@pytest.mark.parametrize("mode", MODES)
async def test_the_pict_landing_as_measured_walks(make_config, mode, down):
    """The map's 1.80 m landing cut to the grid's 1.45 m: walked, inside
    the walls, in every mode, both ways."""
    err = await _landing_walk(make_config, mode, S.PICT, down)
    assert err is None


# --- E-Stops ----------------------------------------------------------------------------------


@pytest.mark.parametrize("mode", MODES)
async def test_estop_at_the_foot_cuts_at_once_on_level_ground(make_config, mode):
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: sim.world.t > 3.0)
    assert not sim.world.on_flight()
    done = await sim.estop()
    assert done.current_stage == "execution_completed", done.failure_reason
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped) as stopped:
        task.result()
    assert stopped.value.where == "entry"
    assert "emergency" in sim.adapter.set_state_calls
    assert not sim.world.was_on_flight and sim.world.floor == S.LOWER
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
async def test_estop_mid_flight_one_finishes_to_the_landing_then_emergency(make_config, mode):
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: _flight(sim, 0) and _frac(sim) > 0.5)
    done = await sim.estop()
    assert done.result.get("deferred_until_level") is True, done.result
    assert "emergency" not in sim.adapter.set_state_calls
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped) as stopped:
        task.result()
    assert stopped.value.trigger == "estop" and stopped.value.where == "landing"
    w = sim.world
    assert not w.on_flight() and abs(w.level - 1.97) < 1e-6 and w.floor == S.LOWER
    assert sim.adapter.set_state_calls[-1] == "emergency"
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
async def test_estop_on_the_landing_cuts_there(make_config, mode):
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: abs(sim.world.level - 1.97) < 1e-6 and not sim.world.on_flight()
                   and sim.world.t > 0 and sim.world.cur is None)
    await sim.estop()
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped):
        task.result()
    assert "emergency" in sim.adapter.set_state_calls
    assert abs(sim.world.level - 1.97) < 1e-6 and not sim.world.on_flight()
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("where", [0.4, 0.85])       # mid flight 2, and near its top
async def test_estop_on_flight_two_finishes_at_the_top_and_switches_floor(make_config, mode, where):
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: _flight(sim, 1) and _frac(sim) > where)
    done = await sim.estop()
    assert done.result.get("deferred_until_level") is True, done.result
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped) as stopped:
        task.result()
    assert stopped.value.trigger == "estop" and "floor switched" in str(stopped.value)
    w = sim.world
    assert not w.on_flight() and abs(w.level - 3.99) < 1e-6
    assert w.floor == S.UPPER and [c[0] for c in sim.switcher.calls] == [S.UPPER]
    assert "emergency" in sim.adapter.set_state_calls
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
async def test_a_second_estop_on_a_flight_holds_standing_until_stop_mission(make_config, mode):
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: _flight(sim, 0) and _frac(sim) > 0.3)
    await sim.estop()
    second = await sim.estop("ESTOP-2")
    assert second.result == {"held_on_flight": True}
    await _until_t(sim, task, lambda: "stairs_help" in sim.voice.said)
    state = sim.walk_obj.state_dict()
    assert state["phase"] == "safe_stopped" and state["held_standing"] is True
    _wire(state)
    assert sim.world.on_flight()
    assert "balance_stand" in sim.adapter.set_state_calls and "emergency" not in sim.adapter.set_state_calls
    sim.stopped = True
    await sim.sender.stop_all_motion("Stop mission")
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped) as stopped:
        task.result()
    assert stopped.value.where == "flight"
    assert sim.world.on_flight() and sim.sender.stairs_on_flight()
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
async def test_stop_mission_mid_flight_never_lies_it_down_there(make_config, mode):
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: _flight(sim, 0) and _frac(sim) > 0.5)
    sim.stopped = True
    await sim.sender.stop_all_motion("Stop mission")
    await _walk(sim, None, task=task)
    with pytest.raises(StairsStopped):
        task.result()
    # Whatever the walk did, nothing went to a cut, a lie-down or a sit with a foot on a step.
    sim.never_cut_on_a_flight()
    if sim.world.on_flight():
        assert sim.sender.stairs_on_flight()


# --- fallbacks (hybrid) ------------------------------------------------------------------------


async def test_hybrid_controller_cannot_start_a_flight_walks_it_with_nav2(make_config):
    """The controller cannot START a flight (here: the robot refuses the
    climb's speed ratio), on level ground, after the line-up: that flight is
    walked with Nav2 goals, both flights, reported."""
    sim = _sim(make_config, "hybrid", ratio_refuse=True)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: sim.walk_obj.fallbacks and _flight(sim, 0), limit_s=900)
    mid = sim.walk_obj.state_dict()
    assert mid["walker"] == "nav2" and mid["held_standing"] is None and mid["fallbacks"]
    _wire(mid)
    task = await _walk(sim, None, limit_s=900, task=task)
    task.result()
    w = sim.world
    assert w.floor == S.UPPER and abs(w.level - 3.99) < 1e-6
    flights = [f for f in sim.walk_obj.fallbacks if f.startswith("flight")]
    assert len(flights) == 2 and all("walked with Nav2 goals" in f for f in flights)
    sim.never_cut_on_a_flight()
    print("fallbacks:", sim.walk_obj.fallbacks)


@pytest.mark.parametrize("silent", [False, True])
async def test_hybrid_with_a_drive_that_cannot_move_the_robot_is_refused_at_the_entry(make_config, silent):
    """The drive channel refuses: the line-up's moves fall back to Nav2
    goals, whose 0.35 rad yaw tolerance cannot make a 3 deg line-up --
    refused before the first step, with the fallback reported. (Nav2 drives
    through the same channel on the robot, so a dead channel would stop it
    too.) One that sends and does not move the robot reads as BLOCKED
    (2026-12-13: no progress in 2 s, as against a wall): each try re-planned
    with the controller's own moves, then refused, no Nav2 fallback."""
    kw = dict(moves=False) if silent else dict(drive_refuse=True)
    # without the look pose: its move squares the robot up with the flight
    # from 1 m back, after which Nav2's coarse goals can finish the line-up
    # (test_a_coarse_mover_lines_up_after_the_look_pose)
    sim = _sim(make_config, "hybrid", look=False, **kw)
    task = await _walk(sim, S.plan_up(), limit_s=900)
    with pytest.raises(RuntimeError, match="alignment refused") as refused:
        task.result()
    assert not sim.world.was_on_flight
    if silent:
        assert "blocked" in str(refused.value) and not sim.walk_obj.fallbacks
    else:
        assert any("line-up" in f for f in sim.walk_obj.fallbacks), sim.walk_obj.fallbacks


@pytest.mark.parametrize("mode", ["hybrid", "nav2"])
async def test_a_landing_line_up_is_never_a_nav2_goal(make_config, mode):
    """With an aligner the landing's line-up plans from where the robot came
    off the flight (the pose checked at the entry): no blind Nav2 walk to an
    approach point first."""
    sim = _sim(make_config, mode)
    task = await _walk(sim, S.plan_up())
    task.result()
    assert not [g.label for g in sim.nav2.goals if g.label.startswith("Stairs: line up on flight 2")]
    sim.stayed_inside()


async def test_hybrid_nav2_refusing_the_align_goal_falls_back_to_the_controller_inside_the_grid(make_config):
    sim = _sim(make_config, "hybrid", refuse=("Stairs: line up on flight 1",))
    task = await _walk(sim, S.plan_up())
    task.result()
    assert sim.world.floor == S.UPPER
    assert len(sim.walk_obj.fallbacks) == 1 and "Nav2 ended nav2_rejected" in sim.walk_obj.fallbacks[0]
    sim.never_cut_on_a_flight()
    sim.stayed_inside()


async def test_hybrid_fallback_whose_sweep_does_not_fit_the_grid_is_refused_on_level_ground(make_config):
    """Problem 4: the controller's turn-and-straight to a goal Nav2 refused
    is checked against the planning grid. A pillar between the robot and the
    align goal: refused, standing where Nav2 left it, never blind."""
    x, y, h = S.PICT.bottom
    gx, gy = x - 0.55 * math.cos(h), y - 0.55 * math.sin(h)          # the align goal
    sx, sy, _ = S.foot_of_flight_one()
    mx, my = (gx + sx) / 2, (gy + sy) / 2
    pillar = [(mx - 0.15, my - 0.15), (mx + 0.15, my - 0.15), (mx + 0.15, my + 0.15), (mx - 0.15, my + 0.15)]
    sim = _sim(make_config, "hybrid", refuse=("Stairs: line up on flight 1",), obstacles=(pillar,))
    task = await _walk(sim, S.plan_up())
    with pytest.raises(RuntimeError, match="line up on flight 1"):
        task.result()
    assert not sim.world.was_on_flight
    assert any("does not fit the free space" in f for f in sim.walk_obj.fallbacks), sim.walk_obj.fallbacks
    assert not sim.drive.sent or all(v == (0.0, 0.0, 0.0) for v in sim.drive.sent)


# --- refusals before stepping on --------------------------------------------------------------------


@pytest.mark.parametrize("mode", MODES)
async def test_a_detector_that_disagrees_with_the_map_refuses_before_the_first_step(make_config, mode):
    # A roomy stairwell: the shifted map's landing still fits, so it is the
    # detector that refuses.
    sim = _sim(make_config, mode, well=S.pict(depth=3.0, across=(-3.0, 4.0)))
    wrong_map = S.plan_up(path=S.shifted_path(0.45, 0.0))      # the map's staircase 0.45 m off
    task = await _walk(sim, wrong_map)
    with pytest.raises(RuntimeError, match="detector disagrees with the map"):
        task.result()
    assert not sim.world.was_on_flight
    assert sim.adapter.set_state_calls.count("emergency") == 0


@pytest.mark.parametrize("mode", MODES)
async def test_a_landing_too_small_to_line_up_on_is_refused_at_the_entry(make_config, mode):
    sim = _sim(make_config, mode)
    small = S.plan_up(meta=((S.FLIGHT_W, 12), (0.85, None), (S.FLIGHT_W, 12)))
    task = await _walk(sim, small)
    with pytest.raises(RuntimeError, match="landing 2"):
        task.result()
    assert not sim.world.was_on_flight and sim.nav2.goals == []


@pytest.mark.parametrize("mode", MODES)
async def test_a_descent_with_exit_pose_past_the_top_walks_on_the_placements_with_no_detector(make_config, mode):
    """PICT's exit_pose stands 0.6 m past the top riser. The building's
    placements carry it into the lower floor's frame exactly: the descent
    walks with no detector at all."""
    sim = _sim(make_config, mode, down=True, detect=False)
    plan = S.plan_down(anchor="placement")
    assert plan.anchor_source == "placement"
    task = await _walk(sim, plan)
    task.result()
    w = sim.world
    assert w.floor == S.LOWER and abs(w.level) < 1e-6 and not w.on_flight()
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("anchor", ["none", "stale"])
async def test_no_usable_placement_the_drop_edge_anchors_the_descent(make_config, mode, anchor):
    """No placement (or a stale one): the top riser is only ASSUMED; the
    detector's confirmed drop edge, 0.6 m in front of that guess, anchors the
    descent, and it walks -- said in the log and StairsState.fallbacks."""
    sim = _sim(make_config, mode, down=True)
    plan = S.plan_down(anchor=anchor)
    assert plan.anchor_source == "assumed"
    task = await _walk(sim, plan)
    task.result()
    w = sim.world
    assert w.floor == S.LOWER and abs(w.level) < 1e-6 and not w.on_flight()
    sim.never_cut_on_a_flight()
    if mode != "controller":
        assert any("drop edge" in f and "0.60 m" in f for f in sim.walk_obj.fallbacks), sim.walk_obj.fallbacks


# --- the top of a descent as PICT's 3F serves it (map v8, 2026-12-12) ---------------------------
# The backend burns the stairwell BURN_MARGIN_M (0.15 m) past the top flight's
# end, and PICT's stored 3F grid is blocked 0.13-0.18 m back from the edge on
# top of that: no standoff from 0.55 down to 0.43 m fits there (the body's
# front, 0.40 m ahead of its centre, reaches into it). Modelled as a burn
# 0.18 m deep.
PICT_TOP_BLOCKED_M = 0.18


@pytest.mark.parametrize("mode", MODES)
async def test_a_pict_like_top_lines_up_further_back_and_walks_down(make_config, mode, caplog):
    """Nothing up to 0.58 m fits at the top: the line-up stands further back
    on level floor (0.60 m, the first larger standoff), checks the straight
    walk from there to the edge, and the descent walks in every mode. Before
    the larger standoffs this was refused at the top in every mode."""
    import logging
    import re
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_alignment")
    sim = _sim(make_config, mode, down=True, burn_margin_m=PICT_TOP_BLOCKED_M)
    task = await _walk(sim, S.plan_down())
    task.result()
    w = sim.world
    assert w.floor == S.LOWER and abs(w.level) < 1e-6 and not w.on_flight()
    assert w.max_pitch_deg > 20
    sim.never_cut_on_a_flight()
    sim.stayed_inside()
    top = [r.getMessage() for r in caplog.records if "flight 1: aligned" in r.getMessage()]
    assert top, "no line-up at the top"
    standoff = float(re.search(r"([0-9.]+) m before the edge", top[-1]).group(1))
    assert 0.58 < standoff <= 0.90, top[-1]
    print(mode, "PICT-like top:", top[-1])


@pytest.mark.parametrize("mode", MODES)
async def test_a_pict_like_top_without_larger_standoffs_is_refused_at_the_top(make_config, mode):
    """The same top with the standoff capped at 0.55 m (the planner before
    2026-12-12): refused before anything moves down, naming the range tried."""
    from stair_align import AlignParams
    sim = _sim(make_config, mode, down=True, burn_margin_m=PICT_TOP_BLOCKED_M,
               align_params=AlignParams(max_standoff_m=0.55))
    task = await _walk(sim, S.plan_down())
    with pytest.raises(RuntimeError, match="goal_does_not_fit.*between 0.43 and 0.55 m"):
        task.result()
    assert not sim.world.was_on_flight and sim.world.floor == S.UPPER


@pytest.mark.parametrize("mode", MODES)
async def test_a_top_blocked_0_4_m_back_is_refused_for_its_straight_in(make_config, mode):
    """0.40 m blocked behind the edge: a goal fits only from 0.80 m, but the
    straight walk from there onto the flight crosses 0.20 m of blocked floor
    that is not the stairwell's own strip -- refused at the top
    (approach_blocked), nothing sent down."""
    sim = _sim(make_config, mode, down=True, burn_margin_m=0.40)
    task = await _walk(sim, S.plan_down())
    with pytest.raises(RuntimeError, match="approach_blocked"):
        task.result()
    assert not sim.world.was_on_flight and sim.world.floor == S.UPPER


@pytest.mark.parametrize("mode", MODES)
async def test_no_usable_placement_and_no_detector_refuses_the_descent_at_the_top(make_config, mode):
    sim = _sim(make_config, mode, down=True, detect=False)
    start = sim.world.map_pose()
    task = await _walk(sim, S.plan_down(anchor="none"))
    with pytest.raises(RuntimeError, match="anchor is unknown"):
        task.result()
    assert not sim.world.was_on_flight and sim.world.floor == S.UPPER
    assert math.hypot(sim.world.map_pose()[0] - start[0], sim.world.map_pose()[1] - start[1]) < 1.0


async def test_nav2_mode_without_a_mover_cannot_line_up_with_nav2s_own_yaw_tolerance(make_config):
    """nav2_quad.yaml: yaw_goal_tolerance 0.35 rad. With Nav2 goals alone a
    turn smaller than that is not made at all, so the 3 deg line-up is never
    met: refused before the first step. (With the drive channel's mover --
    the default -- the same walk passes: test_up_2f_to_3f.)"""
    sim = _sim(make_config, "nav2", nav2_mover=False, look=False)     # see the next test
    task = await _walk(sim, S.plan_up())
    with pytest.raises(RuntimeError, match="alignment refused"):
        task.result()
    assert not sim.world.was_on_flight
    print("nav2 line-up with a 0.35 rad yaw tolerance and no mover:", sim.walk_obj.alignment_note)


async def test_a_coarse_mover_lines_up_after_the_look_pose(make_config):
    """THE LOOK POSE (2026-12-13): the align goal puts the robot at the look
    distance, ~1 m out on the centre line, where it detects; the standoff is
    then straight ahead, so even Nav2 goals alone (0.35 rad yaw tolerance,
    no mover) finish within 3 deg -- the planner judges the real pose, so
    this is not a looser rule."""
    sim = _sim(make_config, "nav2", nav2_mover=False)
    task = await _walk(sim, S.plan_up())
    task.result()
    note = sim.walk_obj.alignment_note
    assert note and "aligned" in note and "seen from the" in note, note
    lat, yaw = (float(v) for v in note.split("plan")[1].split(",")[1].replace(" m / ", " ").split()[:2])
    assert lat <= 0.08 and yaw <= 3.0, note


@pytest.mark.parametrize("down", [False, True])
async def test_nav2_mode_lines_up_to_3_deg_through_the_drive_with_nav2s_real_tolerance(make_config, down):
    sim = _sim(make_config, "nav2", down=down)
    assert sim.nav2.yaw_tol == 0.35
    task = await _walk(sim, S.plan_down() if down else S.plan_up())
    task.result()
    note = sim.walk_obj.alignment_note
    assert note and "aligned" in note, note
    lat, yaw = (float(v) for v in note.split("plan")[1].split(",")[1].replace(" m / ", " ").split()[:2])
    assert lat <= 0.08 and yaw <= 3.0, note
    # Nav2 never got a bare turn goal: every turn went through the drive.
    assert not any("line up, turn" in g.label for g in sim.nav2.goals)
    assert sim.drive.sent, "the mover never drove"


# --- a restart mid-flight ---------------------------------------------------------------------------


@pytest.mark.parametrize("on", ["controller_flight", "nav2_fallback_flight"])
async def test_hybrid_restart_mid_flight_holds_standing_and_never_resumes(make_config, on):
    kw = dict(ratio_refuse=True) if on == "nav2_fallback_flight" else {}
    sim = _sim(make_config, "hybrid", **kw)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: _flight(sim, 0) and _frac(sim) > 0.5, limit_s=900)
    task.cancel()                                     # the bridge stops (SIGTERM)
    with pytest.raises(asyncio.CancelledError):
        await task
    assert sim.persisted[-1] is not None, "a SIGTERM on a flight wiped the saved stairs state"
    saved = sim.persisted[-1]
    assert saved["segment_kind"] == "flight" and saved["phase"] in ("flight", "finishing")
    # The next bridge, the same robot still on the flight.
    after = S.Sim(make_config, "hybrid", start=(sim.world.x, sim.world.y, sim.world.yaw))
    after.world.cur, after.world.level = sim.world.cur, sim.world.level
    after.controller.recover_after_restart(saved)
    await after.until(lambda: "stairs_help" in after.voice.said)
    assert after.adapter.set_state_calls == ["balance_stand"]
    state = after.walk_obj.state_dict()
    assert state["phase"] == "safe_stopped" and state["held_standing"] is True and state["walker"] == "controller"
    _wire(state)
    assert after.walk_obj.on_flight
    after.walk_obj.request_stop("take_control")
    await after.until(lambda: not after.controller.engaged)
    after.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
async def test_stop_mission_on_the_last_flight(make_config, mode):
    """hybrid/controller finish to the level ground past the top and the
    floor follows the robot; nav2 stops the goal and stands on the flight
    (its 2026-12-11 rule: a non-E-Stop is not deferred)."""
    sim = _sim(make_config, mode)
    task = sim.start(S.plan_up())
    await _until_t(sim, task, lambda: _flight(sim, 1) and _frac(sim) > 0.6)
    sim.stopped = True
    await sim.sender.stop_all_motion("Stop mission")
    await _walk(sim, None, task=task)
    w = sim.world
    if mode == "nav2":
        assert w.on_flight() and w.floor == S.LOWER and sim.sender.stairs_on_flight()
    else:
        assert not w.on_flight() and abs(w.level - 3.99) < 1e-6 and w.floor == S.UPPER
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("depth", [0.9, 1.0, 1.1, 1.2, 1.4])
async def test_any_landing_depth_walks_or_refuses_at_the_entry_never_on_the_landing(make_config, mode, depth):
    sim = _sim(make_config, mode)
    plan = S.plan_up(meta=((S.FLIGHT_W, 12), (depth, None), (S.FLIGHT_W, 12)))
    task = await _walk(sim, plan)
    if task.exception() is None:
        assert sim.world.floor == S.UPPER and abs(sim.world.level - 3.99) < 1e-6
        outcome = "walked"
    else:
        assert "landing 2" in str(task.exception()), task.exception()
        assert not sim.world.was_on_flight
        outcome = "refused at the entry"
    sim.never_cut_on_a_flight()
    print(f"\n{mode} landing {depth} m: {outcome}")


@pytest.mark.parametrize("mode", ["hybrid", "nav2"])
@pytest.mark.parametrize("where", ["entry", "landing"])
async def test_estop_during_a_line_up_cuts_and_sends_nothing_after(make_config, where, mode):
    """The line-up runs the controller's moves through the drive on level
    ground (the hybrid's, and nav2's mover): an E-Stop there cuts at once,
    and no drive command follows `emergency`."""
    sim = _sim(make_config, mode)
    level = 0.0 if where == "entry" else 1.97
    fired = []
    real = sim.controller.run_primitives

    async def spy(prims, **kw):
        if not fired and abs(sim.world.level - level) < 1e-6 and not sim.world.on_flight():
            async def press():
                await sim.world.sleep(0.3)
                fired.append(await sim.estop())
            fired.append(asyncio.ensure_future(press()))
        return await real(prims, **kw)
    sim.controller.run_primitives = spy
    task = await _walk(sim, S.plan_up())
    assert fired, "no line-up ran there"
    await sim.until(lambda: fired[0].done())
    ack = fired[-1]
    assert ack.current_stage == "execution_completed", ack.failure_reason
    with pytest.raises(StairsStopped) as stopped:
        task.result()
    # The nav2 walk reports a level-ground stop as "stop"; the sender cut it.
    assert stopped.value.trigger in ("stop", "estop")
    assert "emergency" in sim.adapter.set_state_calls
    assert sim.drive.after_cut == [], sim.drive.after_cut
    assert not sim.world.on_flight()
    sim.never_cut_on_a_flight()

# --- the smallest landing (2026-12-12): one entry rule for every mode -------------------------
# stairs_alignment.walk_on_problem: the walk-on window (centre 0.43 m past the
# edge .. free depth - 0.53 m) must reach past max(0.43, STAIRS_LEVEL_AT_M) +
# 0.03. Free depth here is what landing_walk_on measures: the simulator's
# landing less ~0.03 m (grid). tests/stairs_landing_sweep.py runs the table.

def _sweep_walk(mode, case, depth, level_at, truth_offset=0.0):
    import stairs_landing_sweep as SW
    return SW.walk_once(mode, case, depth, level_at, max(0.0, level_at + truth_offset - S.LEVEL_CREEP_M))


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("level_at,smallest", [(0.45, 1.05), (0.6, 1.2), (0.75, 1.35)])
async def test_every_mode_walks_the_same_smallest_switchback_and_refuses_below_it_at_the_entry(
        mode, level_at, smallest):
    """Level confirmed `level_at` past the edge (config and truth agree):
    every mode walks the smallest landing the rule allows, safely, and
    refuses 0.05 m less at the ENTRY, nothing on a step, naming the reason."""
    ok = await _sweep_walk(mode, "switchback-up", smallest, level_at)
    assert ok["outcome"] == "walks", ok
    below = await _sweep_walk(mode, "switchback-up", round(smallest - 0.05, 2), level_at)
    assert below["outcome"] == "refused", below
    assert "landing_too_small" in below["detail"] and "free ahead" in below["detail"], below


async def test_the_physical_floor_is_the_hind_clear_window_not_the_turning_disc():
    """Level by the hind-clear minimum: 0.43 + 0.03 + 0.38 + 0.15 = 0.99 m
    free ahead -- above the 0.90 m disc a turn in place needs, so the
    window, not the turn, sets the floor."""
    from stair_align import Footprint
    from stairs_alignment import WalkOn, walk_on_problem
    assert 2 * Footprint().turn_radius < 0.91
    fits = WalkOn(1, 0, 0.99, 0.43, 0.99 - 0.53)
    short = WalkOn(1, 0, 0.98, 0.43, 0.98 - 0.53)
    assert walk_on_problem(fits, 0.43) is None
    assert "0.99 m free ahead" in walk_on_problem(short, 0.43)
    assert walk_on_problem(WalkOn(1, 0, 1.16, 0.43, 0.63), 0.6) is None
    assert "1.16 m free ahead" in walk_on_problem(WalkOn(1, 0, 1.15, 0.43, 0.62), 0.6)


async def test_controller_descent_is_dead_reckoned_so_its_window_is_cut():
    """Controller mode going down has no fix between the top and the bottom:
    its landing window's far end is cut by the dead-reckoning allowance, so
    it refuses at the entry where the others walk -- and where it walks it
    stays inside the walls (it touched them on a 1.05 m landing without the
    cut)."""
    hyb = await _sweep_walk("hybrid", "switchback-down", 1.05, 0.45)
    assert hyb["outcome"] == "walks", hyb
    ctl = await _sweep_walk("controller", "switchback-down", 1.05, 0.45)
    assert ctl["outcome"] == "refused" and "odometry alone" in ctl["detail"], ctl
    ok = await _sweep_walk("controller", "switchback-down", 1.2, 0.45)
    assert ok["outcome"] == "walks", ok


@pytest.mark.parametrize("mode", MODES)
async def test_level_later_than_assumed_never_turns_on_a_step(mode):
    """STAIRS_LEVEL_AT_M 0.45 but the robot confirms level 0.1 m later: on
    the smallest landing the walk either still fits or holds STANDING on it
    (nav2: its window ends first) -- never a turn with a foot on a step, a
    cut or the walls."""
    res = await _sweep_walk(mode, "switchback-up", 1.05, 0.45, truth_offset=0.1)
    assert res["outcome"] in ("walks", "held"), res
    assert not (res["turned_on_flight"] or res["collisions"] or res["cut_on_flight"]), res
    if res["outcome"] == "held":
        assert res["past"] is not None and res["past"] >= 0.43 - 0.05, res


async def test_nav2_reaches_level_past_the_top_when_it_comes_late():
    """Level at 0.75 m: nav2's goal past the last flight goes at least to the
    level point (it stood at 0.55 m and held standing at the top before)."""
    res = await _sweep_walk("nav2", "switchback-up", 1.4, 0.75)
    assert res["outcome"] == "walks", res


# --- the align goal at the look distance (2026-12-13) ---------------------------------------------


def _align_goal_m(sim):
    goal = next(g for g in sim.nav2.goals if g.label.startswith("Stairs: line up on flight 1"))
    _k, s, _e = S.PATH[0]
    return math.hypot(goal.x - s[0], goal.y - s[1])


@pytest.mark.parametrize("mode", ["hybrid", "nav2"])
async def test_the_align_goal_is_at_the_look_distance_so_the_line_up_never_steps_back(make_config, mode, caplog):
    """Going up, the align goal goes to the look pose's distance (1.0 m
    here): the robot arrives, detects once, keeps that target and closes to
    the standoff -- no step back to look (before: the goal sat at the
    standoff, 0.55-0.8 m out, and every line-up first backed off)."""
    import logging
    caplog.set_level(logging.INFO, logger="robot_bridge.stairs_alignment")
    sim = _sim(make_config, mode)
    task = await _walk(sim, S.plan_up())
    task.result()
    assert sim.world.floor == S.UPPER
    assert _align_goal_m(sim) == pytest.approx(1.0, abs=0.01)
    msgs = [r.getMessage() for r in caplog.records]
    assert not [m for m in msgs if "to the look pose first" in m], msgs
    tries = [m for m in msgs if "flight 1 try" in m and "):" in m]
    assert tries and not [m for m in tries if " back " in m], tries
    assert any("flight 1" in m and "at the look distance -- this target is kept" in m for m in msgs), msgs
    sim.stayed_inside()


@pytest.mark.parametrize("mode", ["hybrid", "nav2"])
async def test_a_robot_already_nearer_than_the_look_distance_is_not_sent_back(make_config, mode, caplog):
    """2026-12-13 22:51: the mission left the robot 0.41 m before flight 1;
    the goal 1.0 m out sat behind it and Nav2 spun for 16 s. From inside the
    look distance the align goal stays at the standoff, and the climb goes."""
    import logging
    caplog.set_level(logging.INFO, logger="robot_bridge.stairs_nav2")
    sim = S.Sim(make_config, mode, start=S.foot_of_flight_one(back=0.7, lateral=0.1, yaw_off=0.1), well=S.PICT)
    task = await _walk(sim, S.plan_up())
    task.result()
    assert sim.world.floor == S.UPPER
    assert _align_goal_m(sim) < 0.9
    msgs = [r.getMessage() for r in caplog.records]
    assert any("nearer than the look distance" in m for m in msgs), msgs
    sim.stayed_inside()


async def test_with_the_look_pose_off_the_align_goal_is_the_standoff(make_config):
    sim = _sim(make_config, "nav2", look=False)
    task = await _walk(sim, S.plan_up())
    task.result()
    assert _align_goal_m(sim) < 0.9


@pytest.mark.parametrize("mode", ["hybrid", "nav2"])
async def test_going_down_the_goals_do_not_change_with_the_look_pose(make_config, mode):
    goals = []
    for look in (True, False):
        sim = _sim(make_config, mode, down=True, look=look)
        task = await _walk(sim, S.plan_down())
        task.result()
        goals.append([(g.label, round(g.x, 3), round(g.y, 3)) for g in sim.nav2.goals])
    assert goals[0] == goals[1]
