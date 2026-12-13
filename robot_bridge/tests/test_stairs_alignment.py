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
    robot = TurnMeetsTheGlass(pose, 40.0)
    res = asyncio.run(StairsAligner(in_thread=False).align(
        plan_flights(plan)[1][1], space=landing_space(plan, 1), pose=lambda: robot.pose, execute=robot.run,
        far_side=landing_far_side(plan, 1)))
    assert robot.made is None, "the turn never met the glass: not the case under test"
    assert abs(res.lateral_m) <= 0.08 and len(robot.runs) >= 2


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
