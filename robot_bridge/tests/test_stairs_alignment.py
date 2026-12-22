"""stairs_alignment: lining up with a flight before stepping on (2026-12-12, spec section 5)."""
import asyncio
import math

import numpy as np
import pytest

from stair_align import AlignmentRefusal, FreeSpace, StairTarget, Straight, TurnInPlace, execute, plan_alignment
from stairs_alignment import (AlignmentRefused, StairsAligner, carry, carry_prior, descent_anchor,
                              flight_prior, free_space_from_grid, landing_fit_problem, landing_space, landing_walk_on,
                              plan_flights, plan_masks, primitives_to, read_planning_grid, turning_landing)
from stairs_step import StairsPlan

# The PICT 2F -> 3F staircase as measured (lower floor's frame).
PICT = (("flight", (-5.57, -1.33, 0.0), (-5.04, -4.62, 1.97)),
        ("landing", (-5.04, -4.62, 1.97), (-3.76, -4.42, 1.97)),
        ("flight", (-3.76, -4.42, 1.97), (-4.16, -1.0, 3.99)))


def pict(direction="up", landing_w=1.2, **kw):
    path = PICT if direction == "up" else tuple((k, e, s) for k, s, e in reversed(PICT))
    meta = ((1.1, 12), (landing_w, None), (1.1, 12))
    if direction == "down":
        meta = tuple(reversed(meta))
    base = dict(zone_id="s", zone_name="PICT", direction=direction, entry_xy=(-5.57, -1.33) if direction == "up"
                else (0.0, 0.0), heading_rad=0.0, length_m=0.0, speed_ratio=30, lower_floor=2, upper_floor=3,
                path=path, segment_meta=meta, staircase_id="s")
    base.update(kw)
    return StairsPlan(**base)


def write_pgm(tmp_path, rows, res=0.05, origin=(0.0, 0.0)):
    """rows: list of strings, TOP row first (as the image is), '.' free, '#' occupied, '?' unknown."""
    h, w = len(rows), len(rows[0])
    data = bytes({".": 254, "#": 0, "?": 205}[c] for row in rows for c in row)
    (tmp_path / "planning.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + data)
    (tmp_path / "planning.yaml").write_text(
        f"image: planning.pgm\nresolution: {res}\norigin: [{origin[0]}, {origin[1]}, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return str(tmp_path / "planning.yaml")


def test_the_planning_grid_is_flipped_so_row_zero_is_the_lowest_y(tmp_path):
    # An asymmetric grid: the image's TOP row blocked, everything else free.
    rows = ["#" * 10] + ["." * 10] * 9
    grid = read_planning_grid(write_pgm(tmp_path, rows, res=1.0))
    space = FreeSpace(grid.free, grid.resolution, grid.origin)
    assert not space.free(np.array([[0.5, 9.5]]))[0]       # top of the image = the highest y
    assert space.free(np.array([[0.5, 0.5]]))[0]


def test_unknown_cells_are_blocked(tmp_path):
    grid = read_planning_grid(write_pgm(tmp_path, ["?.", ".."], res=1.0))
    assert grid.free.tolist() == [[True, True], [False, True]]


def test_a_flight_mask_blocks_the_stairs_beyond_the_first_riser():
    free = np.ones((200, 200), bool)
    from stairs_alignment import Grid
    grid = Grid(free, 0.05, (-8.0, -7.0))
    plan = pict()
    space = free_space_from_grid(grid, (-5.57, -1.33), plan_masks(plan))
    prior = plan_flights(plan)[0][1]
    on_stairs = (prior.edge_xy[0] + 0.3 * math.cos(prior.ascent_heading),
                 prior.edge_xy[1] + 0.3 * math.sin(prior.ascent_heading))
    before = (prior.edge_xy[0] - 0.3 * math.cos(prior.ascent_heading),
              prior.edge_xy[1] - 0.3 * math.sin(prior.ascent_heading))
    assert not space.free(np.array([on_stairs]))[0]
    assert space.free(np.array([before]))[0]


def test_a_descents_prior_faces_down_and_its_ascent_heading_is_up():
    up = plan_flights(pict("up"))[0][1]
    down = plan_flights(pict("down"))[0][1]          # flight 2 walked down: starts at its top
    assert down.edge_xy == pytest.approx((-4.16, -1.0))
    flight2_ascent = math.atan2(-1.0 + 4.42, -4.16 + 3.76)
    assert down.ascent_heading == pytest.approx(flight2_ascent)
    assert down.face_heading == pytest.approx(math.atan2(math.sin(flight2_ascent + math.pi),
                                                         math.cos(flight2_ascent + math.pi)))
    assert up.face_heading == pytest.approx(up.ascent_heading)
    # Its detect pose is 1.5 m back from the top edge, on the upper landing, facing down.
    x, y, h = down.detect_pose()
    assert math.hypot(x - down.edge_xy[0], y - down.edge_xy[1]) == pytest.approx(1.5)
    assert h == pytest.approx(down.face_heading)


def test_carrying_a_prior_into_the_upper_floors_frame_keeps_it_relative_to_the_anchor():
    plan = pict("down", entry_xy=(10.0, 20.0), heading_rad=math.pi / 2,
                entry_in_geometry=(-4.16, -1.0, math.atan2(-4.42 + 1.0, -3.76 + 4.16)))
    src, dst = descent_anchor(plan)
    prior = carry_prior(plan_flights(plan)[0][1], src, dst)
    assert prior.edge_xy == pytest.approx((10.0, 20.0))
    assert prior.face_heading == pytest.approx(math.pi / 2)


@pytest.mark.parametrize("width, refused", [(1.4, False), (1.2, False), (0.88, True), (0.8, True)])
def test_a_landing_too_small_to_line_up_on_is_refused_before_the_first_step(width, refused):
    problem = landing_fit_problem(pict(landing_w=width))
    assert (problem is not None) == refused
    if refused:
        assert "landing 2" in problem and "flight 2" in problem


def test_the_landing_space_holds_a_robot_lined_up_on_flight_two():
    plan = pict()
    space = landing_space(plan, 1)
    prior = plan_flights(plan)[1][1]
    gx = prior.edge_xy[0] - 0.55 * math.cos(prior.face_heading)
    gy = prior.edge_xy[1] - 0.55 * math.sin(prior.face_heading)
    assert space.free(np.array([[gx, gy]]))[0]
    assert not space.free(np.array([[prior.edge_xy[0] + 0.3 * math.cos(prior.face_heading),
                                     prior.edge_xy[1] + 0.3 * math.sin(prior.face_heading)]]))[0]


class Robot:
    """Runs primitives with errors; the pose after them is the truth."""

    def __init__(self, pose, turn_error=0.05, straight_error=-0.05, drift=0.01):
        self.pose = pose
        self.err = dict(turn_error=turn_error, straight_error=straight_error, drift_rad=drift)
        self.runs = []

    async def run(self, prims):
        self.runs.append(prims)
        self.pose = execute(self.pose, prims, **self.err)


class Link:
    def __init__(self, result):
        self.result = result
        self.calls = []

    async def detect_stairs(self, *, prior, floor_z_m, direction, timeout_s):
        self.calls.append(dict(prior=prior, floor_z_m=floor_z_m, direction=direction))
        return self.result(prior) if callable(self.result) else self.result


def _open_space(plan):
    from stairs_alignment import Grid
    return free_space_from_grid(Grid(np.ones((300, 300), bool), 0.05, (-12.0, -9.0)), (-5.57, -1.33),
                                plan_masks(plan))


def _align(aligner, plan, robot, prior=None):
    prior = prior or plan_flights(plan)[0][1]
    return asyncio.run(aligner.align(prior, space=_open_space(plan), pose=lambda: robot.pose,
                                     execute=robot.run))


def test_the_loop_lines_up_within_tolerance_despite_execution_errors():
    plan = pict()
    prior = plan_flights(plan)[0][1]
    robot = Robot((prior.edge_xy[0] - 1.2, prior.edge_xy[1] + 0.4, 0.3))
    res = _align(StairsAligner(in_thread=False), plan, robot)
    assert abs(res.lateral_m) <= 0.08 and abs(res.yaw_deg) <= 3.0
    assert 1 <= res.iterations <= 3 and res.source == "map"


def test_a_detection_that_agrees_moves_the_target():
    plan = pict()
    prior = plan_flights(plan)[0][1]
    moved = [prior.edge_xy[0] + 0.05, prior.edge_xy[1]]
    link = Link({"confirmed": True, "edge_mid_map": moved, "heading_map_rad": prior.ascent_heading,
                 "source": "lidar", "prior_offset": {"agrees": True, "along_m": 0.0, "lateral_m": 0.05,
                                                     "heading_deg": 0.0, "reason": None}})
    robot = Robot((prior.edge_xy[0] - 1.0, prior.edge_xy[1] + 0.5, -1.0))
    res = _align(StairsAligner(link=link, lidar_height_m=0.567, in_thread=False), plan, robot)
    assert res.source == "lidar" and res.target[:2] == pytest.approx(tuple(moved))
    assert link.calls[0]["floor_z_m"] == pytest.approx(-0.567) and link.calls[0]["direction"] == "up"


def test_a_detection_that_disagrees_refuses_before_anything_moves():
    plan = pict()
    link = Link({"confirmed": True, "edge_mid_map": [0, 0], "heading_map_rad": 0.0, "source": "lidar",
                 "prior_offset": {"agrees": False, "along_m": 0.6, "lateral_m": 0.3, "heading_deg": 12.0,
                                  "reason": "too far from the map"}})
    robot = Robot((-6.5, -0.5, 0.0))
    with pytest.raises(AlignmentRefused, match="detector disagrees with the map"):
        _align(StairsAligner(link=link, in_thread=False), plan, robot)
    assert robot.runs == []


def test_no_detection_or_an_old_relay_falls_back_to_the_map():
    plan = pict()
    prior = plan_flights(plan)[0][1]
    for link in (Link(None), Link({"confirmed": False}), object()):
        robot = Robot((prior.edge_xy[0] - 1.0, prior.edge_xy[1] + 0.2, -1.2))
        assert _align(StairsAligner(link=link, in_thread=False), plan, robot).source == "map"


def test_no_planning_grid_refuses():
    plan = pict()
    with pytest.raises(AlignmentRefused, match="no planning grid"):
        asyncio.run(StairsAligner(in_thread=False).align(plan_flights(plan)[0][1],
                                                         space="no planning grid for floor 2",
                                                         pose=lambda: (0, 0, 0), execute=None))


def test_primitives_to_turn_walk_straight_turn():
    prims = primitives_to((0.0, 0.0, 0.0), (1.0, 1.0, math.pi))
    assert isinstance(prims[0], TurnInPlace) and isinstance(prims[1], Straight) and isinstance(prims[2], TurnInPlace)
    assert execute((0.0, 0.0, 0.0), prims) == pytest.approx((1.0, 1.0, math.pi))


def test_carry_round_trips():
    a, b = (1.0, 2.0, 0.3), (-4.0, 5.0, 2.0)
    p = (1.5, 2.5, 0.8)
    assert carry(carry(p, a, b), b, a) == pytest.approx(p)
    assert flight_prior((0, 0, 0), (2, 0, 1), direction="up", steps=8).riser_m == pytest.approx(0.125)


# --- WALK-ON: the landing cut by the planning grid (2026-12-12) -------------------------


def _pict_walls(depth):
    """Floor 0's planning grid round PICT's landing: blocked past flight 1's
    top edge except `depth` deep and -0.6..+1.9 m across (as probed)."""
    pe, ps = (-5.04, -4.62), (-5.57, -1.33)
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])

    def pred(xx, yy):
        along = (xx - pe[0]) * math.cos(h) + (yy - pe[1]) * math.sin(h)
        lat = -(xx - pe[0]) * math.sin(h) + (yy - pe[1]) * math.cos(h)
        return ~((along > 0) & ((along > depth) | (lat < -0.6) | (lat > 1.9)))
    return FreeSpace.from_predicate(pred, (-9, -9, -1, 1), 0.025)


def test_pict_the_maps_landing_cut_by_the_grid_leaves_1_45_m_and_a_0_43_to_0_92_window():
    plan = pict(landing_w=1.8)
    assert landing_walk_on(plan, 1, landing_space(plan, 1)).depth_m == pytest.approx(1.8, abs=0.05)
    window = landing_walk_on(plan, 1, landing_space(plan, 1, _pict_walls(1.45)))
    assert window.depth_m == pytest.approx(1.45, abs=0.04)
    assert window.min_m == pytest.approx(0.43) and window.max_m == pytest.approx(0.92, abs=0.04)


def test_every_arrival_in_the_pict_window_lines_up_on_flight_two():
    plan = pict(landing_w=1.8)
    space = landing_space(plan, 1, _pict_walls(1.45))
    assert landing_fit_problem(plan, lambda w: (w.min_m, 0.6, w.max_m), lambda i: space) is None


@pytest.mark.parametrize("depth, refused", [(0.9, True), (1.0, False), (1.2, False)])
def test_a_landing_is_refused_at_the_entry_by_its_free_depth(depth, refused):
    plan = pict(landing_w=1.8)
    space = landing_space(plan, 1, _pict_walls(depth))
    problem = landing_fit_problem(plan, lambda w: (w.min_m,) if w.fits else "no room", lambda i: space)
    assert (problem is not None) == refused, problem
    if refused:
        assert "landing" in problem and "flight 2" in problem


def test_a_straight_landing_has_no_walk_on_window():
    path = (("flight", (0.0, 0.0, 0.0), (2.0, 0.0, 1.2)), ("landing", (2.0, 0.0, 1.2), (3.0, 0.0, 1.2)),
            ("flight", (3.0, 0.0, 1.2), (5.0, 0.0, 2.4)))
    plan = pict(path=path, segment_meta=((1.1, 12), (1.0, None), (1.1, 12)))
    assert not turning_landing(plan, 1)
    assert landing_walk_on(plan, 1, landing_space(plan, 1)) is None


def test_the_planner_merges_moves_and_bounds_its_back_moves():
    from stair_align import AlignParams
    plan = pict(landing_w=1.8)
    space = landing_space(plan, 1, _pict_walls(1.0))
    prior = plan_flights(plan)[1][1]
    pe, ps = (-5.04, -4.62), (-5.57, -1.33)
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])
    start = (pe[0] + 0.43 * math.cos(h), pe[1] + 0.43 * math.sin(h), h)
    res = plan_alignment(start, StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading), space,
                         params=AlignParams(max_total_back_m=0.6))
    assert not isinstance(res, AlignmentRefusal), res
    prims = res.primitives
    for a, b in zip(prims, prims[1:], strict=False):
        assert not (isinstance(a, TurnInPlace) and isinstance(b, TurnInPlace))
        assert not (isinstance(a, Straight) and isinstance(b, Straight) and (a.distance_m > 0) == (b.distance_m > 0))
    assert sum(-p.distance_m for p in prims if isinstance(p, Straight) and p.distance_m < 0) <= 0.6 + 1e-9


def test_a_1_m_square_landing_off_centre_needs_a_multi_point_turn_and_the_back_bound_binds():
    """1.0 x 1.0 m landing, the robot 0.1 m off where it came off the flight:
    no square-up, direct or via fits; the lattice turns in three steps with a
    5 cm shuffle forward and back. With no back move allowed: refused."""
    from stair_align import AlignParams
    w = 1.0
    space = FreeSpace.from_predicate(lambda xx, yy: (xx > -0.4) & (xx < w - 0.4) & (yy > -w / 2) & (yy < w / 2),
                                     (-1.4, -1.5, 1.6, 1.5), 0.025)
    target = StairTarget(w / 2 - 0.4, w / 2, math.pi / 2)
    res = plan_alignment((0.1, 0.1, 0.0), target, space)
    assert not isinstance(res, AlignmentRefusal), res
    assert res.kind == "lattice"
    turns = [p for p in res.primitives if isinstance(p, TurnInPlace)]
    assert len(turns) >= 3 and any(isinstance(p, Straight) and p.distance_m < 0 for p in res.primitives)
    assert res.back_m <= AlignParams().max_total_back_m
    assert isinstance(plan_alignment((0.1, 0.1, 0.0), target, space, params=AlignParams(max_total_back_m=0.0)),
                      AlignmentRefusal)


def test_the_planning_grid_does_not_cut_a_landing_unless_asked():
    # 2026-12-13, PICT: the grid cut the map's 1.75 m landing to 0.05 m and the
    # climb was refused landing_too_small at the foot.
    plan = pict(landing_w=1.8)
    blocked = lambda floor, centre, masks: _pict_walls(0.05)  # noqa: E731
    by_map = StairsAligner(free_space=blocked, landing_grid=False)
    assert landing_walk_on(plan, 1, by_map.landing_space(plan, 1)).depth_m == pytest.approx(1.8, abs=0.05)
    by_grid = StairsAligner(free_space=blocked, landing_grid=True)
    assert landing_walk_on(plan, 1, by_grid.landing_space(plan, 1)).depth_m < 0.2



class StuckAside:
    """Each try ends where the plan meant but `offset_m` left of the centre
    line (2026-12-13, PICT flight 2 from the landing: 0.18 m after 3 tries)."""

    def __init__(self, pose, target_of, offset_m):
        self.pose = pose
        self.target_of = target_of
        self.offset_m = offset_m
        self.runs = []

    async def run(self, prims):
        self.runs.append(prims)
        x, y, h = execute(self.pose, prims, turn_error=0.0, straight_error=0.0, drift_rad=0.0)
        self.pose = (x - self.offset_m * math.sin(h), y + self.offset_m * math.cos(h), h)


@pytest.mark.parametrize("width,ok", [(1.25, True), (0.80, False), (None, False)])
def test_a_wide_flight_accepts_a_line_up_further_off_its_centre_line(width, ok):
    import dataclasses
    from stairs_alignment import AlignmentRefused, flight_lateral_tol_m
    plan = pict()
    prior = dataclasses.replace(plan_flights(plan)[0][1], width_m=width)
    robot = StuckAside((prior.edge_xy[0] - 1.2, prior.edge_xy[1] + 0.4, 0.3), None, 0.18)
    if ok:
        res = _align(StairsAligner(in_thread=False), plan, robot, prior=prior)
        assert abs(res.lateral_m) == pytest.approx(0.18, abs=0.03)
    else:
        with pytest.raises(AlignmentRefused, match="iterations_exhausted"):
            _align(StairsAligner(in_thread=False), plan, robot, prior=prior)
    assert flight_lateral_tol_m(1.25, 0.08) == pytest.approx(0.24)
    assert flight_lateral_tol_m(3.0, 0.08) == 0.25
    assert flight_lateral_tol_m(0.8, 0.08) == 0.08
    assert flight_lateral_tol_m(None, 0.08) == 0.08


# --- 2026-12-13 21:44, PICT 2F-3F (hybrid): the landing behind the glass -------------------

# The staircase as that night's map had it; the map's landing 1.8 m deep,
# the real one ~1.0-1.45 m, glass on its far side.
PICT_1213 = (("flight", (-5.59, -1.37, 0.0), (-5.04, -4.62, 1.97)),
             ("landing", (-5.04, -4.62, 1.97), (-3.67, -4.39, 1.97)),
             ("flight", (-3.67, -4.39, 1.97), (-4.25, -1.04, 3.99)))


def pict_1213():
    return StairsPlan(zone_id="s", zone_name="PICT 12-13", direction="up", entry_xy=(-5.59, -1.37),
                      heading_rad=0.0, length_m=0.0, speed_ratio=30, lower_floor=2, upper_floor=3,
                      path=PICT_1213, segment_meta=((1.24, 12), (1.8, None), (1.25, 12)), staircase_id="s")


def _past_flight_one(past_m):
    (_k, ps, pe) = PICT_1213[0]
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])
    return (pe[0] + past_m * math.cos(h), pe[1] + past_m * math.sin(h), h), h


def _swept_front(pose, prims, point, heading):
    """The furthest the body reaches past `point` along `heading` while
    `prims` run from `pose` (turns sampled every 2 deg)."""
    from stairs_alignment import body_extent
    x, y, t = pose
    worst = body_extent((x, y, t), point, heading)
    for p in prims:
        if isinstance(p, TurnInPlace):
            n = max(1, int(abs(math.degrees(p.delta_rad)) / 2))
            for k in range(1, n + 1):
                worst = max(worst, body_extent((x, y, t + p.delta_rad * k / n), point, heading))
            t += p.delta_rad
        else:
            n = max(1, int(abs(p.distance_m) / 0.02))
            for k in range(1, n + 1):
                d = p.distance_m * k / n
                worst = max(worst, body_extent((x + d * math.cos(t), y + d * math.sin(t), t), point, heading))
            x, y = x + p.distance_m * math.cos(t), y + p.distance_m * math.sin(t)
    return worst


class Exact:
    def __init__(self, pose):
        self.pose = pose
        self.runs = []

    async def run(self, prims):
        self.runs.append((self.pose, prims))
        self.pose = execute(self.pose, prims)


def test_a_top_out_that_ended_against_the_glass_plans_the_landing_inside_what_it_measured():
    # Stopped blocked 0.61 m past flight 1's top: the body's front at 0.99 m
    # is the landing's depth -- not the map's 1.8 m. The line-up's whole
    # sweep stays inside it (that night: turn +114, forward 1.19 into the
    # landing's side, the final turn's corner into the glass).
    from stairs_alignment import landing_depth_cut
    plan = pict_1213()
    pose, h = _past_flight_one(0.61)
    space, depth = landing_depth_cut(plan, 1, landing_space(plan, 1), pose)
    assert depth == pytest.approx(0.99, abs=0.01)
    robot = Exact(pose)
    res = asyncio.run(StairsAligner(in_thread=False).align(plan_flights(plan)[1][1], space=space,
                                                           pose=lambda: robot.pose, execute=robot.run))
    assert abs(res.lateral_m) <= 0.08 and robot.runs
    end = PICT_1213[0][2][:2]
    for start, prims in robot.runs:
        assert _swept_front(start, prims, end, h) <= depth + 0.03


def test_a_landing_measured_too_small_to_turn_on_is_refused_with_nothing_driven():
    # Blocked 0.48 m past the top: 0.86 m of landing, short of the 0.90 m
    # clear disc a turn in place needs. Refused, nothing driven.
    from stairs_alignment import landing_depth_cut
    plan = pict_1213()
    pose, _h = _past_flight_one(0.48)
    space, depth = landing_depth_cut(plan, 1, landing_space(plan, 1), pose)
    assert depth == pytest.approx(0.86, abs=0.01)
    robot = Exact(pose)
    with pytest.raises(AlignmentRefused, match="0.90 m clear disc"):
        asyncio.run(StairsAligner(in_thread=False).align(plan_flights(plan)[1][1], space=space,
                                                         pose=lambda: robot.pose, execute=robot.run))
    assert robot.runs == []


class TurnMeetsTheGlass:
    """A robot whose first turn stops `made_deg` in (a corner on the glass;
    stairs_controller raises LineUpBlocked), the rest exact."""

    def __init__(self, pose, made_deg):
        self.pose = pose
        self.made = math.radians(made_deg)
        self.runs = []

    async def run(self, prims):
        from stairs_alignment import LineUpBlocked
        self.runs.append(prims)
        for p in prims:
            if self.made is not None and isinstance(p, TurnInPlace) and abs(p.delta_rad) > self.made:
                sign = math.copysign(1.0, p.delta_rad)
                self.pose = execute(self.pose, [TurnInPlace(sign * self.made, 0.0)])
                self.made = None
                raise LineUpBlocked("lining up: blocked -- the turn made under 3 deg in 2 s", "turn", sign)
            self.pose = execute(self.pose, [p])


def test_a_line_up_turn_that_ends_blocked_is_re_planned_from_where_the_robot_stands():
    # That night the line-up's move ended short and was handed to Nav2. Now:
    # re-planned from where the robot stands, the landing's far side taken
    # as where the body's corner is, the same number of tries.
    from stairs_alignment import landing_far_side
    plan = pict_1213()
    pose, h = _past_flight_one(0.80)
    # A re-plan that would open by turning the same way again -- into the
    # same glass (2026-12-14) -- is refused standing instead; one that backs
    # off or turns the other way first is tried.
    robot = TurnMeetsTheGlass(pose, 40.0)
    try:
        res = asyncio.run(StairsAligner(in_thread=False).align(
            plan_flights(plan)[1][1], space=landing_space(plan, 1), pose=lambda: robot.pose, execute=robot.run,
            far_side=landing_far_side(plan, 1)))
    except AlignmentRefused as refused:
        assert "turns that way again" in str(refused) and len(robot.runs) == 1
        res = None
    assert robot.made is None, "the turn never met the glass: not the case under test"
    if res is not None:
        assert abs(res.lateral_m) <= 0.08 and len(robot.runs) >= 2
        first = getattr(robot.runs[1][0], "delta_rad", None)
        assert first is None or first * robot.runs[0][0].delta_rad <= 0


def test_a_re_plan_that_turns_into_the_same_block_again_is_refused_standing():
    """The glass stays where it is: every further turn that way is blocked.
    One press, then refused -- not three tries into the same wall."""
    from stairs_alignment import LineUpBlocked, landing_far_side
    plan = pict_1213()
    pose, h = _past_flight_one(0.80)

    class Glass:
        """Any turn left from here meets the glass: 40 deg the first time,
        nothing after."""

        def __init__(self):
            self.pose, self.runs = pose, []

        async def run(self, prims):
            self.runs.append(prims)
            for p in prims:
                if isinstance(p, TurnInPlace) and p.delta_rad > 0:
                    made = min(p.delta_rad, math.radians(40.0)) if len(self.runs) == 1 else 0.0
                    self.pose = execute(self.pose, [TurnInPlace(made, 0.0)])
                    raise LineUpBlocked("lining up: blocked -- the turn made under 3 deg in 2 s", "turn", 1.0)
                self.pose = execute(self.pose, [p])

    robot = Glass()
    with pytest.raises(AlignmentRefused):
        asyncio.run(StairsAligner(in_thread=False).align(
            plan_flights(plan)[1][1], space=landing_space(plan, 1), pose=lambda: robot.pose, execute=robot.run,
            far_side=landing_far_side(plan, 1)))
    assert isinstance(robot.runs[0][0], TurnInPlace) and robot.runs[0][0].delta_rad > 0
    re_pressed = [r for r in robot.runs[1:] if isinstance(r[0], TurnInPlace) and r[0].delta_rad > 0]
    assert not re_pressed, "a re-plan opened by turning into the same glass"


class AsideOnce:
    """The first try ends 0.18 m left of the centre line, the rest exact."""

    def __init__(self, pose):
        self.pose = pose
        self.runs = []

    async def run(self, prims):
        self.runs.append(prims)
        x, y, h = execute(self.pose, prims)
        off = 0.18 if len(self.runs) == 1 else 0.0
        self.pose = (x - off * math.sin(h), y + off * math.cos(h), h)


def test_a_wide_flight_still_takes_a_cheap_try_nearer_its_centre_line():
    # Flight 2 (1.25 m wide) accepts 0.24 m off; the robot bumped the rail
    # twice. A first try ending 0.18 m off is cheap to correct -- corrected.
    plan = pict_1213()
    prior = plan_flights(plan)[0][1]
    robot = AsideOnce((prior.edge_xy[0] - 1.2 * math.cos(prior.ascent_heading),
                       prior.edge_xy[1] - 1.2 * math.sin(prior.ascent_heading), prior.ascent_heading + 0.3))
    res = _align(StairsAligner(in_thread=False), plan, robot, prior=prior)
    assert abs(res.lateral_m) < 0.08 and len(robot.runs) == 2


# --- THE LOOK POSE (2026-12-13) ---------------------------------------------------------
# PICT 2F-3F, flight 2 from the landing: the robot comes off flight 1 about
# 0.7 m past its top edge, facing about -80 deg; flight 2's first riser is
# ~1.4 m to its side, ascent about +97 deg. The landing is 1.45 m deep as
# measured (the map says 1.80). At 20:40 that day detect_stairs saw nothing
# from the standoff: neither sensor sees three risers from 0.43-0.55 m.


def _pict_landing(depth=1.45):
    plan = pict(landing_w=1.8)
    return plan, plan_flights(plan)[1][1], landing_space(plan, 1, _pict_walls(depth))


def _arrival():
    pe, ps = (-5.04, -4.62), (-5.57, -1.33)
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])
    return (pe[0] + 0.7 * math.cos(h), pe[1] + 0.7 * math.sin(h), h)


def _seen(prior, edge, source="depth"):
    return {"confirmed": True, "edge_mid_map": list(edge), "heading_map_rad": prior.ascent_heading,
            "source": source, "camera": "front", "prior_offset": {"agrees": True, "along_m": 0.0,
                                                                 "lateral_m": 0.0, "heading_deg": 0.0,
                                                                 "reason": None}}


class RangedLink:
    """A detector that confirms the flight only with the robot 0.85-1.4 m
    from its edge (what the sensors can see), at `edge`; `near` is what it
    returns from closer (default: nothing); nothing from further."""

    def __init__(self, robot, prior, edge, near=None):
        self.robot, self.prior, self.edge, self.near = robot, prior, edge, near
        self.calls = []

    async def detect_stairs(self, *, prior, floor_z_m, direction, timeout_s):
        x, y, _ = self.robot.pose
        d = math.hypot(x - self.prior.edge_xy[0], y - self.prior.edge_xy[1])
        self.calls.append(round(d, 2))
        if 0.85 <= d <= 1.4:
            return _seen(self.prior, self.edge)
        return self.near if d < 0.85 else None


def _run(aligner, prior, space, robot):
    return asyncio.run(aligner.align(prior, space=space, pose=lambda: robot.pose, execute=robot.run))


def _edge_shift(prior, lateral):
    h = prior.ascent_heading
    return (prior.edge_xy[0] - lateral * math.sin(h), prior.edge_xy[1] + lateral * math.cos(h))


def test_pict_landing_goes_to_the_look_pose_and_keeps_its_target():
    plan, prior, space = _pict_landing()
    robot = Robot(_arrival())
    edge = _edge_shift(prior, 0.06)                       # the real flight, 6 cm off the map's
    link = RangedLink(robot, prior, edge)
    res = _run(StairsAligner(link=link, in_thread=False), prior, space, robot)
    assert link.calls[0] > 1.4                            # nothing seen where it arrived
    assert any(0.85 <= d <= 1.4 for d in link.calls[1:2])  # the look pose, then the detection there
    assert res.seen_from == "look pose" and res.source == "depth"
    assert res.target[:2] == pytest.approx(edge)          # kept, though the standoff saw nothing
    assert abs(res.lateral_m) <= 0.08 and abs(res.yaw_deg) <= 3.0     # judged against the kept target
    assert res.standoff_m <= 0.6
    assert "seen from the look pose" in res.note("flight 2")


def test_a_differing_detection_at_the_standoff_does_not_replace_the_look_pose_target():
    plan, prior, space = _pict_landing()
    robot = Robot(_arrival())
    edge = _edge_shift(prior, 0.06)
    link = RangedLink(robot, prior, edge, near=_seen(prior, _edge_shift(prior, -0.15)))   # a partial view
    res = _run(StairsAligner(link=link, in_thread=False), prior, space, robot)
    assert res.seen_from == "look pose" and res.target[:2] == pytest.approx(edge)


def test_no_room_for_the_look_pose_carries_on_from_the_map_and_never_refuses():
    """A landing too shallow for the robot 0.9-1.2 m before flight 2 (but
    deep enough to line up at the standoff): carry on as before."""
    plan, prior, space = _pict_landing(depth=1.0)
    robot = Robot(_arrival())
    link = RangedLink(robot, prior, _edge_shift(prior, 0.06))
    aligner = StairsAligner(link=link, in_thread=False)
    assert asyncio.run(aligner.plan_to_detect_point(prior, space=space, pose=robot.pose, distance_m=1.0,
                                                    min_m=0.9, max_m=1.2)) is None
    res = _run(aligner, prior, space, robot)
    assert res.source == "map" and res.seen_from == ""
    assert abs(res.lateral_m) <= 0.08 and abs(res.yaw_deg) <= 3.0


def test_a_failed_move_to_the_look_pose_carries_on():
    plan, prior, space = _pict_landing()
    robot = Robot(_arrival())
    link = RangedLink(robot, prior, _edge_shift(prior, 0.06))
    first = {"done": False}
    run = robot.run

    async def flaky(prims):
        if not first["done"]:
            first["done"] = True
            raise RuntimeError("odometry lost for a moment")
        await run(prims)

    res = asyncio.run(StairsAligner(link=link, in_thread=False).align(prior, space=space, pose=lambda: robot.pose,
                                                                      execute=flaky))
    assert abs(res.lateral_m) <= 0.08                     # lined up anyway; seen on the way, or the map


def test_a_confirmed_detection_far_enough_out_needs_no_look_pose():
    plan = pict()
    prior = plan_flights(plan)[0][1]
    robot = Robot((prior.edge_xy[0] - 1.1 * math.cos(prior.face_heading),
                   prior.edge_xy[1] - 1.1 * math.sin(prior.face_heading), prior.face_heading + 0.2))
    link = Link(_seen(prior, prior.edge_xy, source="lidar"))
    res = _align(StairsAligner(link=link, in_thread=False), plan, robot)
    # Confirmed 1.1 m out -- at the look distance: that is the look, kept.
    assert res.seen_from == "start pose"


def test_a_detection_from_too_close_still_walks_back_to_look():
    plan = pict()
    prior = plan_flights(plan)[0][1]
    robot = Robot((prior.edge_xy[0] - 0.6 * math.cos(prior.face_heading),
                   prior.edge_xy[1] - 0.6 * math.sin(prior.face_heading), prior.face_heading))
    link = RangedLink(robot, prior, _edge_shift(prior, 0.04), near=_seen(prior, _edge_shift(prior, -0.1)))
    res = _align(StairsAligner(link=link, in_thread=False), plan, robot)
    assert res.seen_from == "look pose" and res.target[:2] == pytest.approx(_edge_shift(prior, 0.04))
    straights = [p.distance_m for p in robot.runs[0] if isinstance(p, Straight)]
    assert straights and min(straights) < 0                # it backed off to look


def test_with_the_look_pose_off_there_is_none():
    plan, prior, space = _pict_landing()
    robot = Robot(_arrival())
    link = RangedLink(robot, prior, _edge_shift(prior, 0.06))
    res = _run(StairsAligner(link=link, in_thread=False, look=False), prior, space, robot)
    assert res.seen_from != "look pose"


# --- the align goal at the look distance (2026-12-13) ---------------------------------------------


from stairs_alignment import LOOK_IF_CLOSER_M  # noqa: E402


def _walled_entry(behind_m):
    """An entry free space blocked from `behind_m` behind flight 1's first
    riser (the flights masked as the walkers do)."""
    from stairs_alignment import Grid
    plan = pict()
    prior = plan_flights(plan)[0][1]
    h = prior.face_heading

    def free_space(_floor, centre, masks):
        res, origin = 0.05, (centre[0] - 7.5, centre[1] - 7.5)
        xs = origin[0] + (np.arange(300) + 0.5) * res
        ys = origin[1] + (np.arange(300) + 0.5) * res
        xx, yy = np.meshgrid(xs, ys)
        along = (xx - prior.edge_xy[0]) * math.cos(h) + (yy - prior.edge_xy[1]) * math.sin(h)
        return free_space_from_grid(Grid(along > -behind_m, res, origin), centre, masks)
    return plan, prior, free_space


def _goal_m(aligner, plan):
    from types import SimpleNamespace

    from stairs_nav2 import Nav2StairsTraversal
    return asyncio.run(Nav2StairsTraversal._align_goal_standoff(SimpleNamespace(aligner=aligner), plan, False))


def test_the_align_goal_goes_to_the_look_distance_when_it_fits():
    plan, prior, free_space = _walled_entry(5.0)
    aligner = StairsAligner(link=Link(None), free_space=free_space, in_thread=False)
    space = aligner.entry_space(plan.lower_floor, prior, plan_masks(plan))
    assert aligner.look_goal_m(prior, space) == pytest.approx(1.0)
    assert _goal_m(aligner, plan) == pytest.approx(1.0)


def test_with_no_room_for_the_look_pose_the_align_goal_is_the_standoff_as_before():
    plan, prior, free_space = _walled_entry(1.15)       # 0.9 m out does not fit; the standoff does
    aligner = StairsAligner(link=Link(None), free_space=free_space, in_thread=False)
    space = aligner.entry_space(plan.lower_floor, prior, plan_masks(plan))
    assert aligner.look_goal_m(prior, space) is None
    standoff = aligner.entry_standoff(prior, space)
    assert standoff is not None and standoff < LOOK_IF_CLOSER_M
    assert _goal_m(aligner, plan) == pytest.approx(standoff)


def test_no_look_distance_down_with_no_detector_or_with_the_look_pose_off():
    plan, prior, free_space = _walled_entry(5.0)
    space = StairsAligner(free_space=free_space).entry_space(plan.lower_floor, prior, plan_masks(plan))
    standoff = StairsAligner(free_space=free_space).entry_standoff(prior, space)
    for aligner in (StairsAligner(free_space=free_space, in_thread=False),                       # no detector
                    StairsAligner(link=Link(None), free_space=free_space, in_thread=False, look=False)):
        assert aligner.look_goal_m(prior, space) is None
        assert _goal_m(aligner, plan) == pytest.approx(standoff)
    down = plan_flights(pict("down"))[0][1]
    assert StairsAligner(link=Link(None), free_space=free_space).look_goal_m(down, space) is None


def test_a_kept_target_is_not_detected_again_after_each_move():
    """2026-12-13 journal: every detection from the standoff (0.55 m, inside
    the lidar's 1.4 m blind patch) ran to its timeout, 4-5 s a try, and with
    the look pose's target kept its answer was only logged."""
    plan, prior, space = _pict_landing()
    robot = Robot(_arrival())
    link = RangedLink(robot, prior, _edge_shift(prior, 0.06))
    res = _run(StairsAligner(link=link, in_thread=False), prior, space, robot)
    assert res.seen_from == "look pose"
    assert len(link.calls) == 2, link.calls               # on arrival, at the look pose; none after
    assert not [d for d in link.calls if d < 0.85]


def test_a_target_not_kept_is_still_detected_again_after_a_move():
    plan = pict()
    prior = plan_flights(plan)[0][1]
    h = prior.face_heading
    robot = Robot((prior.edge_xy[0] - 1.15 * math.cos(h), prior.edge_xy[1] - 1.15 * math.sin(h), h + 0.05))
    link = RangedLink(robot, prior, _edge_shift(prior, 0.04))
    _align(StairsAligner(link=link, in_thread=False, look=False), plan, robot)
    assert len(link.calls) >= 2 and link.calls[-1] < 0.85  # no look pose: the standoff is asked


def test_the_detect_timeout_leaves_room_to_confirm():
    import nav_relay_process as relay
    from stairs_alignment import DETECT_TIMEOUT_S
    # three frames confirm (StairTracker confirm_after); twice that many fit
    assert DETECT_TIMEOUT_S * relay.STAIR_DETECT_HZ >= 6
    assert DETECT_TIMEOUT_S <= 3.0


def test_the_detect_loop_does_not_sleep_after_the_confirming_frame():
    import nav_relay_process as relay
    hz = relay.STAIR_DETECT_HZ
    assert relay.detect_frame_pause(done=True, started=10.0, now=10.05, deadline=14.0) == 0.0
    assert relay.detect_frame_pause(done=False, started=10.0, now=10.05, deadline=14.0) == pytest.approx(1 / hz - 0.05)
    assert relay.detect_frame_pause(done=False, started=10.0, now=10.05, deadline=10.1) == pytest.approx(0.05)
    assert relay.detect_frame_pause(done=False, started=10.0, now=11.0, deadline=14.0) == 0.0


def test_confirmed_on_arrival_at_the_look_distance_is_kept_and_never_steps_back():
    """The robot arrives at the align goal ~1.15 m out (Nav2 stops short of
    1.0), the detector confirms there, and that target stands: a differing
    partial view from the standoff does not replace it, and nothing walks
    back."""
    plan = pict()
    prior = plan_flights(plan)[0][1]
    h = prior.face_heading
    robot = Robot((prior.edge_xy[0] - 1.15 * math.cos(h), prior.edge_xy[1] - 1.15 * math.sin(h), h + 0.05))
    edge = _edge_shift(prior, 0.04)
    link = RangedLink(robot, prior, edge, near=_seen(prior, _edge_shift(prior, -0.12)))
    res = _align(StairsAligner(link=link, in_thread=False), plan, robot)
    assert res.seen_from == "start pose" and res.target[:2] == pytest.approx(edge)
    assert abs(res.lateral_m) <= 0.08 and abs(res.yaw_deg) <= 3.0
    backs = [p.distance_m for run in robot.runs for p in run if isinstance(p, Straight) and p.distance_m < 0]
    assert not backs, backs


# --- STRAIGHT LANDINGS AS WIDE AS THE EVIDENCE (2026-12-14) ---------------------------------
# COEX: a long flight drifts 0.3-0.4 m off its line; a straight-through
# landing planned only as wide as the flights left no room to shift back.

STRAIGHT_PATH = (("flight", (0.0, 0.0, 0.0), (3.0, 0.0, 1.8)), ("landing", (3.0, 0.0, 1.8), (5.0, 0.0, 1.8)),
                 ("flight", (5.0, 0.0, 1.8), (8.0, 0.0, 3.6)))


def straight(landing_w=2.0):
    return pict(path=STRAIGHT_PATH, segment_meta=((1.1, 11), (landing_w, None), (1.1, 11)))


def _stairwell(half):
    """The planning grid round it: free within `half` either side of the line."""
    return FreeSpace.from_predicate(lambda xx, yy: np.abs(yy) <= half, (-1.0, -4.0, 10.0, 4.0), 0.025)


DRIFTED = (3.6, 0.3, 0.0)          # off flight 1 0.3 m left of its line


def _to_flight_two(space, start=DRIFTED):
    prior = plan_flights(straight())[1][1]
    return plan_alignment(start, StairTarget(prior.edge_xy[0], prior.edge_xy[1], prior.face_heading), space)


def test_a_straight_landing_only_as_wide_as_the_flights_has_no_room_to_shift_back():
    assert isinstance(_to_flight_two(landing_space(straight(), 1)), AlignmentRefusal)


def test_a_straight_landing_is_as_wide_as_the_grid_shows_and_lines_up_from_a_drift():
    space = landing_space(straight(), 1, room=_stairwell(0.75))
    res = _to_flight_two(space)
    assert not isinstance(res, AlignmentRefusal), res
    assert space.free(np.array([[4.0, 0.7]]))[0] and not space.free(np.array([[4.0, 0.8]]))[0]


def test_a_straight_landing_is_never_wider_than_its_own_measured_width():
    space = landing_space(straight(landing_w=1.6), 1, room=_stairwell(3.0))
    assert space.free(np.array([[4.0, 0.78]]))[0] and not space.free(np.array([[4.0, 0.85]]))[0]
    assert not space.free(np.array([[5.3, 0.0]]))[0]          # flight 2 stays masked


def test_with_no_measured_landing_width_or_no_grid_a_straight_landing_stays_the_flights_width():
    for space in (landing_space(straight(landing_w=None), 1, room=_stairwell(3.0)), landing_space(straight(), 1)):
        assert not space.free(np.array([[4.0, 0.65]]))[0]
        assert isinstance(_to_flight_two(space), AlignmentRefusal)


def test_the_grid_cuts_the_widening_but_never_the_flights_width_when_landings_are_the_maps():
    # A grid narrower than the flights (PICT: what the lower floor's grid does
    # under a landing): with STAIRS_LANDING_GRID off the flights' band stands.
    from stairs_alignment import Grid
    narrow = Grid(np.abs(np.arange(-80, 80) * 0.05 + 0.025)[:, None].repeat(240, axis=1) <= 0.3, 0.05, (-1.0, -4.0))

    def free_space(floor, centre, masks):
        return free_space_from_grid(narrow, centre, masks, window_m=6.0)
    space = StairsAligner(free_space=free_space, landing_grid=False, in_thread=False).landing_space(straight(), 1)
    assert space.free(np.array([[4.0, 0.5]]))[0] and not space.free(np.array([[4.0, 0.65]]))[0]
    cut = StairsAligner(free_space=free_space, landing_grid=True, in_thread=False).landing_space(straight(), 1)
    assert not cut.free(np.array([[4.0, 0.5]]))[0]


def test_a_turning_landing_is_not_widened():
    plan = pict(landing_w=1.8)
    a, b = landing_space(plan, 1), landing_space(plan, 1, room=_open_space(plan))
    assert np.array_equal(a.grid, b.grid)


# --- THE LANDING PLACED BY THE DETECTED EDGE (2026-12-14) -----------------------------------
# Lost on the landing, odometry ~10 deg off: the detector places flight 2
# right, but the landing's free space was placed by the drifted pose.


def _rotated_about_flight_one(deg, at="top"):
    """(src, dst): the geometry frame -> the frame odometry `deg` off,
    rotated about flight 1's top or its foot (where the drift began)."""
    pe, ps = (-5.04, -4.62), (-5.57, -1.33)
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])
    p = pe if at == "top" else ps
    return (p[0], p[1], h), (p[0], p[1], h + math.radians(deg))


def test_a_landing_re_placed_moves_its_free_space_and_its_masks_rigidly():
    plan = pict(landing_w=1.8)
    space = landing_space(plan, 1)
    src, dst = _rotated_about_flight_one(10.0)
    moved = space.replaced(src, dst)
    rng = np.random.default_rng(3)
    pts = rng.uniform((-6.5, -6.0), (-2.5, -3.0), (400, 2))
    there = np.array([carry((x, y, 0.0), src, dst)[:2] for x, y in pts])
    agree = space.free(pts) == moved.free(there)
    assert agree.mean() > 0.97                         # cell edges aside
    prior = plan_flights(plan)[1][1]
    up = carry((prior.edge_xy[0] + 0.3 * math.cos(prior.ascent_heading),
                prior.edge_xy[1] + 0.3 * math.sin(prior.ascent_heading), 0.0), src, dst)
    assert not moved.free(np.array([up[:2]]))[0]       # flight 2's mask went with it
    again = moved.replaced(src, dst)                   # from the map's placement, never compounded
    assert np.array_equal(again.grid, moved.grid) and again.origin == moved.origin


def test_a_re_placed_landing_keeps_what_the_live_scan_and_a_blocked_move_took_away():
    from stairs_alignment import blocked_space, live_scan_space
    plan = pict(landing_w=1.8)
    base = landing_space(plan, 1)
    here = _arrival()
    wall = [(here[0] + 0.6 * math.cos(here[2]) - a * math.sin(here[2]),
             here[1] + 0.6 * math.sin(here[2]) + a * math.cos(here[2])) for a in np.linspace(-0.8, 0.8, 60)]
    cut, used, _b = live_scan_space(base, wall, here[:2], here, plan_masks(plan))
    assert used
    cut = blocked_space(cut, here, "back")
    src, dst = _rotated_about_flight_one(8.0)
    moved = cut.replaced(src, dst)
    moved_base = base.replaced(src, dst)
    assert not moved.free(np.array(wall)).any()                       # the scan's wall stays where it was seen
    behind = (here[0] - 0.45 * math.cos(here[2]), here[1] - 0.45 * math.sin(here[2]))
    assert not moved.free(np.array([behind]))[0]                      # so does the blocked move's
    xs = np.array([(moved.origin[0] + (c + 0.5) * moved.resolution, moved.origin[1] + (r + 0.5) * moved.resolution)
                   for r in range(0, moved.grid.shape[0], 3) for c in range(0, moved.grid.shape[1], 3)])
    assert not np.any(moved.free(xs) & ~moved_base.free(xs))           # nothing freed past the re-placed map


class OdomLink:
    """A detector answering in the frame the line-up plans in (DETECTING
    WHILE LOST): the true edge, `edge`; records the frame it was asked in."""

    def __init__(self, prior, edge):
        self.prior, self.edge, self.frames = prior, edge, []

    async def detect_stairs(self, *, prior, floor_z_m, direction, timeout_s, frame="map", pose=None):
        self.frames.append(frame)
        return {"confirmed": True, "edge_mid_map": [self.edge[0], self.edge[1]], "heading_map_rad": self.edge[2],
                "source": "lidar", "prior_offset": {"agrees": True, "along_m": 0.0, "lateral_m": 0.0,
                                                    "heading_deg": 0.0, "reason": None}}


def _yaw_drift_case(deg=10.0, depth=1.43, past_m=0.47):
    """PICT's 1.43 m landing, lost on flight 1, odometry `deg` off by its top
    (turned about its foot, where the map was lost):
    in the frame the line-up plans in, the truth (the landing, its walls,
    flight 2) is the map rotated by the drift; the live scan sees the true
    walls and flight 2's first riser, the detector the true edge. The robot
    came off flight 1 `past_m` past its top (as the 2026-12-14 sim did)."""
    from stairs_alignment import live_scan_space
    plan = pict(landing_w=1.8)
    prior = plan_flights(plan)[1][1]
    src, dst = _rotated_about_flight_one(deg, at="foot")
    pe, ps = (-5.04, -4.62), (-5.57, -1.33)
    h = math.atan2(pe[1] - ps[1], pe[0] - ps[0])

    def at(along, lat):
        return carry((pe[0] + along * math.cos(h) - lat * math.sin(h),
                      pe[1] + along * math.sin(h) + lat * math.cos(h), 0.0), src, dst)[:2]
    walls = ([at(depth, a) for a in np.linspace(-0.6, 1.9, 80)] + [at(d, -0.6) for d in np.linspace(0, depth, 40)]
             + [at(d, 1.9) for d in np.linspace(0, depth, 40)])
    edge = carry((prior.edge_xy[0], prior.edge_xy[1], prior.ascent_heading), src, dst)
    # Flight 2's first riser, which the scan sees as a wall at its foot.
    c, s = math.cos(edge[2]), math.sin(edge[2])
    riser = [(edge[0] + 0.02 * c - a * s, edge[1] + 0.02 * s + a * c) for a in np.linspace(-0.55, 0.55, 30)]
    here = carry((pe[0] + past_m * math.cos(h), pe[1] + past_m * math.sin(h), h), src, dst)
    space, used, _b = live_scan_space(landing_space(plan, 1), walls + riser, here[:2], here, plan_masks(plan))
    assert used
    truth = landing_space(plan, 1, _pict_walls(depth)).replaced(src, dst)
    return plan, prior, space, here, edge, truth


def _poses_swept(start, runs):
    from stair_align import Footprint
    pose, out = start, []
    for prims in runs:
        for p in prims:
            n = 12
            for k in range(1, n + 1):
                if isinstance(p, TurnInPlace):
                    out.append((pose[0], pose[1], pose[2] + p.delta_rad * k / n))
                else:
                    d = p.distance_m * k / n
                    out.append((pose[0] + d * math.cos(pose[2]), pose[1] + d * math.sin(pose[2]), pose[2]))
            pose = out[-1]
    fp = Footprint().samples()
    return [np.column_stack([x + np.cos(t) * fp[:, 0] - np.sin(t) * fp[:, 1],
                             y + np.sin(t) * fp[:, 0] + np.cos(t) * fp[:, 1]]) for x, y, t in out]


def test_a_pure_yaw_drift_on_the_pict_landing_lines_up_on_the_landing_the_detection_places():
    plan, prior, space, here, edge, truth = _yaw_drift_case()
    robot = Robot(here, turn_error=0.0, straight_error=0.0, drift=0.0)
    link = OdomLink(prior, edge)
    res = asyncio.run(StairsAligner(link=link, in_thread=False, look=False).align(
        prior, space=space, pose=lambda: robot.pose, execute=robot.run,
        detect_frame=lambda: ("odom", robot.pose)))
    assert link.frames and set(link.frames) == {"odom"}
    assert res.source == "lidar" and res.target[:2] == pytest.approx(edge[:2])
    assert abs(res.lateral_m) <= 0.08 and abs(res.yaw_deg) <= 3.0
    for corners in _poses_swept(here, robot.runs):
        assert truth.free(corners).mean() > 0.98      # inside the true landing (its rasterised edge aside)


def test_in_the_map_frame_the_landing_is_not_moved_by_a_detection():
    """Localised, the map is the frame: a detection moves the target only."""
    plan, prior, space, here, edge, _truth = _yaw_drift_case()
    robot = Robot(here, turn_error=0.0, straight_error=0.0, drift=0.0)
    with pytest.raises(AlignmentRefused):
        asyncio.run(StairsAligner(link=OdomLink(prior, edge), in_thread=False, look=False).align(
            prior, space=space, pose=lambda: robot.pose, execute=robot.run))
