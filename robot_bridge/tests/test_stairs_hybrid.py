"""STAIRS_MODE=hybrid on the 2026-12-13 21:44 PICT 2F-3F run ("Stairs
2F-3F", map map-pict-two-scans-defaults2-f0b163), in the stairs simulator
(tests/stairs_sim.py): the geometry as that map has it, the landing's real
depth (glass ~1.0 m past flight 1's top, where the map says 1.8 m), walls
that stop the body, the bridge's default STAIRS_LANDING_GRID off, and the map
localiser lost from mid-flight-1 with Nav2 refusing every goal
REJECTED_NOT_LOCALISED.

What went wrong that night: flight 1 walked on 0.61 m past its top into the
glass; the landing's line-up planned from the lost map pose, walked 1.2 m
into the landing's side and pushed there 20 s; its moves were then handed
to Nav2, which refused them NOT_LOCALISED, and the run failed.
"""
import asyncio
import math
import time

import pytest

import stairs_sim as S
from stairs_step import StairsLandingStop

# The map's staircase (lower floor's frame), 2026-12-13.
PATH = (("flight", (-5.59, -1.37, 0.0), (-5.04, -4.62, 1.97)),
        ("landing", (-5.04, -4.62, 1.97), (-3.67, -4.39, 1.97)),
        ("flight", (-3.67, -4.39, 1.97), (-4.25, -1.04, 3.99)))
META = ((1.24, 12), (1.8, None), (1.25, 12))
# Flight 2's centre line stands ~1.39 m left of flight 1's; the landing's
# floor runs from flight 1's right side to past flight 2's left one.
ACROSS = (-0.62, 2.02)


def well(depth=1.0):
    """PICT 2F-3F as mapped, the glass `depth` past flight 1's top."""
    return S.Well(PATH, META, tuple(S._box(PATH[0][1], PATH[0][2], depth, ACROSS)), f"PICT 12-13 {depth:.2f} m")


WALL_LIMIT_S = 120.0


async def _walk(sim, plan, limit_s=900.0):
    task = sim.start(plan)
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
    return task


def _sim(make_config, depth=1.0, **kw):
    w = well(depth)
    sim = S.Sim(make_config, "hybrid", start=S.foot_of_flight_one(well=w), well=w, landing_grid=False,
                hard_walls=True, **kw)
    return sim, sim.world


def lose_the_map_on_flight_one(sim, error=(0.45, -0.35, 0.2)):
    """The map localiser loses the robot once it is on flight 1 (21:45:49,
    z 0.79): the localised pose goes wrong and Nav2 refuses every goal. The
    floor switch at the top places the robot again."""
    w = sim.world
    move = w.move

    def moving(dx_body, dyaw):
        move(dx_body, dyaw)
        if w.cur == 0 and not w.nav_lost and w.level == 0.0 and w.z_at((w.x, w.y)) > 0.7:
            w.nav_lost, w.map_error = True, error
    w.move = moving
    switch = sim.switcher.__call__

    async def switching(floor, pose=None, *, internal=True, source_pose=None):
        result = await switch(floor, pose, internal=internal, source_pose=source_pose)
        w.nav_lost, w.map_error = False, None
        return result
    sim.walk_obj._switch_floor = switching
    sim.controller._switch_floor = switching


def goals_while_lost(sim):
    """Every Nav2 goal sent while the localiser was lost (labels)."""
    sent = []
    sim.nav2.on_goal = lambda _i, goal: sent.append(goal.label) if sim.world.nav_lost else None
    return sent


def pressed_stretches(sim):
    """The longest time the walls held the body still in one go (s): call
    before the walk, read [0] after."""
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


def flight_ends(sim):
    """Each flight's FlightEnd, as the controller records it."""
    ends = []
    c = sim.controller
    walk = c._walk_flight

    async def walking(*a, **k):
        result = await walk(*a, **k)
        ends.append(c.flight_end)
        return result
    c._walk_flight = walking
    return ends


def on_the_landing_standing(sim):
    w = sim.world
    assert w.cur is None and abs(w.level - w.levels[1]) < 1e-6 and not w.on_flight()
    sim.never_cut_on_a_flight()


# Measured with a phone, 2026-12-13: the intermediate landing is 1.43 m from
# the top step to the glass (the map: 1.75-1.80 m); 2F in front of flight 1
# is 1.44 m deep.
MEASURED_LANDING_M = 1.43
MEASURED_FOOT_M = 1.44


@pytest.mark.parametrize("error", [(0.45, -0.35, 0.2), (0.0, 0.0, 0.0), (-0.3, 0.3, -0.15)])
async def test_the_measured_pict_landing_is_climbed_while_the_map_is_lost_without_touching_the_glass(
        make_config, error):
    """The landing as measured (1.43 m to the glass), the map localiser lost
    on flight 1 with its pose wrong `error` (x, y, yaw): flight 1 stops with
    its hind feet clear, the 180 deg turn is made on odometry inside the
    1.43 m, nothing touches a wall, nothing goes to Nav2, flight 2 is
    climbed."""
    w = well(MEASURED_LANDING_M)
    # Starting inside 2F's 1.44 m in front of flight 1 (the centre 1.0 m back).
    sim = S.Sim(make_config, "hybrid", start=S.foot_of_flight_one(back=1.0, well=w), well=w, landing_grid=False,
                hard_walls=True)
    world = sim.world
    lose_the_map_on_flight_one(sim, error=error)
    lost_goals = goals_while_lost(sim)
    ends = flight_ends(sim)
    task = await _walk(sim, S.plan_up(well=w))
    task.result()
    assert world.floor == S.UPPER and abs(world.level - world.levels[2]) < 1e-6
    assert ends[0].segment == 0 and not ends[0].blocked and 0.43 <= ends[0].past_m <= 0.51
    assert world.pressed == 0 and not world.collisions
    assert world.max_past_onto_landing + S.HALF_BODY < MEASURED_LANDING_M - 0.03
    assert not lost_goals and not sim.walk_obj.fallbacks
    sim.never_cut_on_a_flight()


async def test_the_pict_landing_is_lined_up_on_odometry_while_the_map_is_lost(make_config):
    """1.2 m of real landing (the map says 1.8): flight 1 stops with its hind
    feet off the top, short of the glass; the line-up plans on odometry from
    there (the map pose is wrong) inside what the live lidar sees, and the
    robot climbs flight 2 -- every move the controller's, none handed to
    Nav2. (Without the live scan the turn meets the glass: the next test.)"""
    from test_stairs_live_scan import FakeLocalScan
    sim, w = _sim(make_config, depth=1.2)
    sim.walk_obj._local_scan = FakeLocalScan(w)
    lose_the_map_on_flight_one(sim)
    lost_goals = goals_while_lost(sim)
    pressed = pressed_stretches(sim)
    ends = flight_ends(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    task.result()
    assert w.floor == S.UPPER and abs(w.level - w.levels[2]) < 1e-6
    # TOP-OUT STOP: flight 1 stopped with its hind feet clear, by odometry
    # (HIND_CLEAR_M + TOP_OUT_MARGIN_M = 0.48 m), not against the glass. The
    # sim's odometry under-reads 3 %, so the truth is ~0.13 m further.
    first = ends[0]
    assert first.segment == 0 and not first.blocked and 0.43 <= first.past_m <= 0.48 + 0.03
    assert w.max_past_onto_landing < 1.2 - S.HALF_BODY - 0.1
    assert not lost_goals and not sim.walk_obj.fallbacks
    # Nothing pressed for long (the glass is seen, not met).
    assert all(p <= 2.5 for p in pressed)
    sim.never_cut_on_a_flight()


async def test_without_the_live_scan_a_turn_into_the_glass_is_refused_standing(make_config):
    """The same landing with no live scan (a relay without it): the line-up
    trusts the map's 1.8 m, a turn meets the glass, each press stops within
    the no-progress window, and the robot is refused standing on the
    landing -- never handed to Nav2, never cut, never lain down."""
    sim, w = _sim(make_config, depth=1.2)
    lose_the_map_on_flight_one(sim)
    lost_goals = goals_while_lost(sim)
    pressed = pressed_stretches(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    exc = task.exception()
    if exc is None:
        assert w.floor == S.UPPER
    else:
        assert "alignment refused" in str(exc) and "flight 2" in str(exc)
        on_the_landing_standing(sim)
    assert not lost_goals and not sim.walk_obj.fallbacks
    assert pressed and all(p <= 2.5 for p in pressed)
    sim.never_cut_on_a_flight()


async def test_a_landing_too_short_to_come_off_onto_is_held_standing_on_the_flight(make_config):
    """0.85 m of real landing: shorter than the walk-on a top-out needs to
    clear the hind feet (the 0.76 m body). Lost, the robot walks off the
    top, is blocked by the far wall, and SAFE STOPs held standing on the
    flight calling for help -- never laid down, sat or cut there, and
    never handed to Nav2 (a goal could only be refused NOT_LOCALISED)."""
    sim, w = _sim(make_config, depth=0.85)
    lose_the_map_on_flight_one(sim)
    lost_goals = goals_while_lost(sim)
    task = sim.start(S.plan_up(well=w.well))
    started = time.monotonic()
    while sim.controller._phase != "safe_stopped":
        await asyncio.sleep(0)
        assert not task.done(), "the walk ended instead of holding"
        assert w.t < 900 and time.monotonic() - started < WALL_LIMIT_S, "never held"
    task.cancel()
    assert not lost_goals and not sim.walk_obj.fallbacks
    sim.never_cut_on_a_flight()


async def test_a_one_metre_landing_is_turned_on_and_climbed_while_lost(make_config):
    """1.0 m of real landing fits the 0.90 m turn: lost, the line-up turns
    on it (placed by the detected edge, stairs_alignment re-placement) and
    climbs flight 2 -- every press under 2.5 s, no Nav2 goal while lost."""
    sim, w = _sim(make_config, depth=1.0)
    lose_the_map_on_flight_one(sim)
    lost_goals = goals_while_lost(sim)
    pressed = pressed_stretches(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    task.result()
    assert not lost_goals and not sim.walk_obj.fallbacks
    assert max(pressed) <= 2.5
    assert abs(w.level - w.levels[-1]) < 1e-6


async def test_a_drive_that_fails_on_the_landing_while_lost_is_refused_not_handed_to_nav2(make_config):
    """Lost, and the controller's drive refuses on the landing: the line-up's
    moves are never handed to Nav2 goals (refused NOT_LOCALISED on
    2026-12-13) -- refused there, standing on level ground."""
    sim, w = _sim(make_config, depth=1.45)
    lose_the_map_on_flight_one(sim)
    lost_goals = goals_while_lost(sim)
    set_velocity = sim.drive.set_velocity

    async def refusing_on_the_landing(velocity, gait):
        # The line-up's moves only: lost, on the landing, no flight walked.
        if (w.nav_lost and not sim.controller.engaged and abs(w.level - w.levels[1]) < 1e-6
                and any(velocity)):
            raise RuntimeError("the drive channel refused (sim)")
        return await set_velocity(velocity, gait)
    sim.drive.set_velocity = refusing_on_the_landing
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    # Standing on the landing past flight 1: paused there to go on from it
    # (stairs_step RESUME ON A LANDING), the refusal its reason.
    with pytest.raises(StairsLandingStop, match="not localised"):
        task.result()
    assert sim.walk_obj.alignment_note.startswith("flight 2: refused")
    assert not lost_goals and not sim.walk_obj.fallbacks
    on_the_landing_standing(sim)


async def test_a_line_up_blocked_by_the_landings_side_is_re_planned_not_pushed(make_config):
    """The landing's floor narrower than the map's (its side 0.3 m in): a
    line-up walk that meets it stops within seconds and is re-planned from
    there with the controller's moves -- not 20 s of pushing, not Nav2."""
    narrow = S.Well(PATH, META, tuple(S._box(PATH[0][1], PATH[0][2], 1.45, (ACROSS[0], ACROSS[1] - 0.3))),
                    "PICT 12-13 narrow")
    sim = S.Sim(make_config, "hybrid", start=S.foot_of_flight_one(well=narrow), well=narrow, landing_grid=False,
                hard_walls=True)
    w = sim.world
    lose_the_map_on_flight_one(sim)
    lost_goals = goals_while_lost(sim)
    pressed = pressed_stretches(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    try:
        task.result()
    except RuntimeError as exc:
        assert "alignment refused" in str(exc)
        on_the_landing_standing(sim)
    assert w.pressed > 0, "the side never stopped the robot: not the case under test"
    assert pressed[0] <= 2.5
    assert not lost_goals and not sim.walk_obj.fallbacks
    sim.never_cut_on_a_flight()


# --- DETECTING WHILE LOST (stairs_alignment, nav_relay_process THE ODOMETRY FRAME, 2026-12-14) -----


def line_ups(sim):
    """(flight label, AlignResult) for every line-up the hybrid finishes."""
    got = []
    aligner = sim.walk_obj.aligner
    align = aligner.align

    async def aligning(prior, **kw):
        result = await align(prior, **kw)
        got.append((prior.label, result))
        return result
    aligner.align = aligning
    return got


def drift_odometry_from_the_flight_end(sim, drift):
    """Odometry from the flight's end wrong by `drift` (x, y, yaw) -- the
    frame it plans in carried off the truth from the flight's end on."""
    c = sim.controller
    from_end = c.pose_from_flight_end

    def drifted(plan=None):
        here = from_end(plan)
        end = c.flight_end
        if here is None or end is None:
            return here
        p = end.pose
        return S.carry(here, p, (p[0] + drift[0], p[1] + drift[1], p[2] + drift[2]))
    c.pose_from_flight_end = drifted


async def test_the_pict_landing_sees_flight_two_in_the_odometry_frame_while_the_map_is_lost(make_config):
    """PICT 2F-3F 12-13 23:11: lost on flight 1, flight 2's line-up got 0 of
    8 detections -- the relay placed the robot by its map pose. Asked in the
    odometry frame from the line-up's own pose, the detector sees flight 2
    and the line-up's target is the lidar's, never asked in the map frame
    while lost."""
    from test_stairs_live_scan import FakeLocalScan
    sim, w = _sim(make_config, depth=1.2)
    sim.walk_obj._local_scan = FakeLocalScan(w)
    lose_the_map_on_flight_one(sim)
    results = line_ups(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    task.result()
    assert w.floor == S.UPPER
    second = [r for label, r in results if label == "flight 2"]
    assert second and second[-1].source == "lidar" and second[-1].seen_from
    odom = [d for frame, d in sim.link.answers if frame == "odom"]
    assert odom and any(d is not None and d["confirmed"] and d["prior_offset"]["agrees"] for d in odom)
    sim.never_cut_on_a_flight()


async def test_lost_with_no_odometry_pose_nothing_is_asked_in_the_map_frame(make_config):
    """No odometry from the flight's end: the flight cannot be placed, so
    nothing is detected -- never asked by the held map pose, never invented."""
    from test_stairs_live_scan import FakeLocalScan
    sim, w = _sim(make_config, depth=1.43)
    sim.walk_obj._local_scan = FakeLocalScan(w)
    lose_the_map_on_flight_one(sim)
    sim.controller.pose_from_flight_end = lambda plan=None: None
    asked_lost = []
    detect = sim.link.detect_stairs

    async def detecting(**kw):
        if w.nav_lost:
            asked_lost.append(kw.get("frame", "map"))
        return await detect(**kw)
    sim.link.detect_stairs = detecting
    results = line_ups(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    try:
        task.result()
    except (RuntimeError, StairsLandingStop):
        pass
    assert not asked_lost
    assert all(r.source == "map" for label, r in results if label == "flight 2")


@pytest.mark.parametrize("drift,climbs", [((0.2, -0.2, 0.0), True), ((0.0, 0.0, 0.17), True),
                                          ((-0.15, 0.2, -0.17), True)])
async def test_an_odometry_drifted_prior_is_corrected_by_the_detection_not_trusted(make_config, drift, climbs):
    """Odometry ~0.3 m / 10 deg off by the landing: the prior it places is
    that far off the flight; the detector sees the real edge, it agrees
    within the odometry frame's tolerance, and the line-up's target is the
    detected edge (moved off the prior by about the drift), not the prior.
    (Drift also moves the map's landing under the planner: the landing and
    the flights' masks are placed by the detected edge, not the drifted pose
    -- stairs_alignment THE LANDING PLACED BY THE DETECTION -- so a pure
    +10 deg yaw on the 1.43 m landing climbs too, inside the true landing.
    Where that still leaves no room to turn, the line-up refuses standing on
    the landing -- it is never walked on the prior.)"""
    from test_stairs_live_scan import FakeLocalScan
    w0 = well(MEASURED_LANDING_M)
    sim = S.Sim(make_config, "hybrid", start=S.foot_of_flight_one(back=1.0, well=w0), well=w0, landing_grid=False,
                hard_walls=True)
    w = sim.world
    sim.walk_obj._local_scan = FakeLocalScan(w)
    lose_the_map_on_flight_one(sim, error=(0.0, 0.0, 0.0))
    drift_odometry_from_the_flight_end(sim, drift)
    results = line_ups(sim)
    seen = []
    detect = sim.walk_obj.aligner.detect

    async def detecting(prior):
        got = await detect(prior)
        seen.append((prior, got[0]))
        return got
    sim.walk_obj.aligner.detect = detecting
    task = await _walk(sim, S.plan_up(well=w0))
    prior, det = next((p, d) for p, d in seen if p.label == "flight 2")
    assert det is not None and det["confirmed"] and det["prior_offset"]["agrees"]
    moved = math.hypot(det["edge_mid_map"][0] - prior.edge_xy[0], det["edge_mid_map"][1] - prior.edge_xy[1])
    turned = abs(math.degrees(S._wrap(det["heading_map_rad"] - prior.ascent_heading)))
    assert moved >= 0.1 or turned >= 5.0, "the detection is the prior: the drift was not seen"
    exc = task.exception()
    assert (exc is None) == climbs, exc
    if climbs:
        assert w.floor == S.UPPER
        second = [r for label, r in results if label == "flight 2"][-1]
        assert second.source == "lidar"
        assert math.hypot(second.target[0] - prior.edge_xy[0], second.target[1] - prior.edge_xy[1]) >= 0.05 \
            or abs(math.degrees(S._wrap(second.target[2] - prior.face_heading))) >= 5.0
    else:
        assert "alignment refused" in str(exc) and "flight 2" in str(exc)
        on_the_landing_standing(sim)
    sim.never_cut_on_a_flight()
