"""LIVE SCAN (2026-12-14): a landing's line-up while the map is lost sees what
the lidar sees -- the nav relay's local scan (odom frame) cuts the landing's
free space (stairs_alignment.live_scan_space), wired through the hybrid walk
(stairs_hybrid). Tested against the stairs simulator (tests/stairs_sim.py)
with a fake local scan ray-cast from the truth: only fakes, no device."""
import logging
import math

import numpy as np
import pytest

import stairs_sim as S
from stair_align import FreeSpace
from stairs_alignment import (LOCAL_SCAN_MAX_AGE_S, carry, landing_depth_cut, live_scan_space,
                              local_scan_in_frame)
from stairs_hybrid import HybridStairsTraversal, build_hybrid_stairs
from test_stairs_hybrid import (MEASURED_LANDING_M, _walk, flight_ends, goals_while_lost,
                                lose_the_map_on_flight_one, pressed_stretches, well)

# --- live_scan_space ----------------------------------------------------------------


def _open(size=4.0, res=0.025):
    n = int(size / res)
    return FreeSpace(np.ones((n, n), bool), res, (-size / 2, -size / 2))


class Sample:
    def __init__(self, points, pose=(0.0, 0.0, 0.0), base=(0.0, 0.0, 0.0)):
        self.points, self.pose, self.base = tuple(points), pose, base


def _wall(x, y0=-1.0, y1=1.0, step=0.07):
    return [(x, y) for y in np.arange(y0, y1 + 1e-9, step)]


def test_a_wall_blocks_itself_and_everything_behind_it_and_nothing_in_front():
    space = _open()
    cut, used, blocked = live_scan_space(space, _wall(1.0), (0.0, 0.0), (-0.3, 0.0, 0.0))
    assert used == len(_wall(1.0)) and blocked > 0
    free = lambda x, y: bool(cut.free(np.array([[x, y]]))[0])  # noqa: E731
    assert free(0.9, 0.0) and free(0.5, 0.5)
    # On the wall, between two of its thinned points, and behind it.
    assert not free(1.0, 0.035) and not free(1.0, 0.0) and not free(1.6, 0.3) and not free(1.9, -0.8)
    # A bearing with no return is the map's: beside the wall's end it stays free.
    assert free(1.6, 1.6)


def test_the_cut_never_frees_a_cell():
    space = _open()
    space.grid[:, :10] = False
    cut, _used, _blocked = live_scan_space(space, _wall(1.0), (0.0, 0.0), (-0.3, 0.0, 0.0))
    assert not np.any(cut.grid & ~space.grid)


def test_a_wrapped_space_is_honoured():
    """A CutSpace (the measured depth) under the scan: its cut stays."""
    space = _open()
    from stairs_alignment import CutSpace
    wrapped = CutSpace(space, (0.0, 0.0), 0.0, 0.5)
    cut, _u, _b = live_scan_space(wrapped, _wall(-1.5), (0.0, 0.0), (0.0, 0.0, math.pi))
    assert not cut.free(np.array([[0.8, 0.0]]))[0]


def test_points_on_the_robot_in_a_flight_or_out_of_reach_are_left_out():
    space = _open(8.0)
    here = (0.0, 0.0, 0.0)
    mask = [(1.0, -0.5), (2.0, -0.5), (2.0, 0.5), (1.0, 0.5)]
    pts = [(0.1, 0.05), (0.95, 0.0), (1.5, 0.0), (3.5, -0.3)]  # body, beside the mask, in the mask, too far
    cut, used, blocked = live_scan_space(space, pts, (0.234, 0.0), here, [mask])
    assert used == 0 and blocked == 0 and cut is space


@pytest.mark.parametrize("points", [[], ()])
def test_no_points_or_no_space_is_the_space_itself(points):
    space = _open()
    assert live_scan_space(space, points, (0.0, 0.0), (0.0, 0.0, 0.0))[0] is space
    assert live_scan_space("no grid", _wall(1.0), (0.0, 0.0), (0.0, 0.0, 0.0))[0] == "no grid"


def test_the_points_are_carried_from_base_not_from_odoms_origin():
    """The ROS odom frame and the line-up's frame need not agree: a point
    1 m ahead of base_link in odom is 1 m ahead of `here`."""
    base = (5.0, -3.0, 2.0)
    ahead = carry((1.0, 0.2, 0.0), (0.0, 0.0, 0.0), base)[:2]
    lidar = carry((0.234, 0.0, 0.0), (0.0, 0.0, 0.0), base)
    points, origin = local_scan_in_frame(Sample([ahead], pose=lidar, base=base), (-1.0, 4.0, math.pi / 2))
    assert points[0] == pytest.approx((-1.2, 5.0))
    assert origin == pytest.approx((-1.0, 4.234))


# --- the simulator's local scan -----------------------------------------------------

# The ROS odom frame of the fake: nothing like the sim's own odometry frame
# (World.ox/oy/oyaw) or the map -- the line-up must not care.
ROS_ODOM = (3.0, -7.0, 1.1)
LIDAR_X_M = 0.234
SCAN_PERIOD_S = 0.2


def _segments_seen(world):
    """The truth the lidar sees at the landing: its walls (not the edge over
    the flights) and flight 2's first riser (the scan sees a flight up as a
    wall at its foot)."""
    box = [tuple(p) for p in world.box]
    segs = [(box[0], box[1]), (box[1], box[2]), (box[2], box[3])]
    _k, s, e = world.flights[1]
    h = math.atan2(e[1] - s[1], e[0] - s[0])
    nx, ny = -math.sin(h) * S.FLIGHT_W / 2, math.cos(h) * S.FLIGHT_W / 2
    rx, ry = s[0] + 0.02 * math.cos(h), s[1] + 0.02 * math.sin(h)
    segs.append(((rx - nx, ry - ny), (rx + nx, ry + ny)))
    return segs


def _cast(origin, segs, bins=360, reach=4.0):
    out = []
    for i in range(bins):
        a = -math.pi + (i + 0.5) * 2 * math.pi / bins
        dx, dy = math.cos(a), math.sin(a)
        best = None
        for (ax, ay), (bx, by) in segs:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - origin[0]) * ey - (ay - origin[1]) * ex) / den
            u = ((ax - origin[0]) * dy - (ay - origin[1]) * dx) / den
            if t > 0.05 and 0.0 <= u <= 1.0 and (best is None or t < best):
                best = t
        if best is not None and best <= reach:
            out.append((origin[0] + best * dx, origin[1] + best * dy))
    return out


class FakeLocalScan:
    """NavLink.local_scan over the truth: a fresh scan every SCAN_PERIOD_S of
    sim time, in ROS_ODOM, while the robot is on the landing's level;
    `age_extra_s` makes every sample that much older (stale)."""

    def __init__(self, world, age_extra_s=0.0):
        self.world, self.age_extra_s, self.calls, self.used = world, age_extra_s, 0, 0

    def __call__(self):
        self.calls += 1
        w = self.world
        if abs(w.level - w.levels[1]) > 1e-6 or w.cur is not None:
            return None
        truth = (w.x, w.y, w.yaw)
        lidar = carry((LIDAR_X_M, 0.0, 0.0), (0.0, 0.0, 0.0), truth)
        pts = _cast(lidar[:2], _segments_seen(w))
        to_odom = lambda p: carry(p, (0.0, 0.0, 0.0), ROS_ODOM)  # noqa: E731
        sample = Sample([to_odom((x, y, 0.0))[:2] for x, y in pts], pose=to_odom(lidar), base=to_odom(truth))
        return sample, (w.t % SCAN_PERIOD_S) + 0.03 + self.age_extra_s


def _sim(make_config, depth, *, local_scan=None, start_back=1.0):
    w = well(depth)
    sim = S.Sim(make_config, "hybrid", start=S.foot_of_flight_one(back=start_back, well=w), well=w,
                landing_grid=False, hard_walls=True)
    if local_scan is not None:
        sim.walk_obj._local_scan = local_scan(sim.world)
    return sim, sim.world


def line_up_spaces(sim):
    """Every landing line-up space the hybrid builds (it is what the planner
    gets): call before the walk."""
    got = []
    build = sim.walk_obj._landing_line_up_space

    def building(plan, landing):
        space = build(plan, landing)
        got.append(space)
        return space
    sim.walk_obj._landing_line_up_space = building
    return got


def _past_glass_free(space, depth):
    """Is any cell of `space` free beyond the real glass (the truth, past
    flight 1's top by `depth`)?"""
    _k, s, e = S.PATH[0]
    h = math.atan2(e[1] - s[1], e[0] - s[0])
    c, n = math.cos(h), math.sin(h)
    probes = np.array([(e[0] + a * c - b * n, e[1] + a * n + b * c)
                       for a in np.arange(depth + 0.1, 1.8, 0.05) for b in np.arange(-0.4, 1.8, 0.05)])
    return bool(np.any(space.free(probes)))


# 1.2 m of real landing, the map saying 1.8: a wall the map places 0.6 m too far.
SHORT_LANDING_M = 1.2


async def test_without_the_live_scan_the_line_up_plans_past_the_glass_and_meets_it(make_config):
    """Today's behaviour, the problem: lost, the line-up's landing is the
    map's 1.8 m, and a turn meets the glass."""
    sim, w = _sim(make_config, SHORT_LANDING_M)
    lose_the_map_on_flight_one(sim)
    spaces = line_up_spaces(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    task.exception()  # climbed or refused: not what this test is about
    # The line-up's space runs past the real glass: the map's 1.8 m.
    assert spaces and _past_glass_free(spaces[0], SHORT_LANDING_M)


async def test_the_live_scan_keeps_the_line_up_inside_the_glass_the_map_places_too_far(make_config):
    """The same landing with the local scan: the line-up's space ends at the
    glass the lidar sees, the turn is planned inside it, nothing presses on a
    wall, and the robot climbs flight 2; nothing goes to Nav2 while lost."""
    sim, w = _sim(make_config, SHORT_LANDING_M, local_scan=FakeLocalScan)
    lose_the_map_on_flight_one(sim)
    spaces = line_up_spaces(sim)
    lost_goals = goals_while_lost(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    assert spaces and not isinstance(spaces[0], str) and not _past_glass_free(spaces[0], SHORT_LANDING_M)
    task.result()
    assert w.floor == S.UPPER and abs(w.level - w.levels[2]) < 1e-6
    assert w.pressed == 0 and not w.collisions
    assert not lost_goals and not sim.walk_obj.fallbacks
    assert sim.walk_obj.alignment_note is None or "refused" not in sim.walk_obj.alignment_note
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("error", [(0.45, -0.35, 0.2), (0.0, 0.0, 0.0)])
async def test_the_measured_pict_landing_is_still_climbed_with_the_live_scan(make_config, error):
    """The landing as measured (1.43 m): the cut does not over-refuse --
    flight 2's risers, seen as a wall at its foot, are left out with the
    flight's mask, and the climb goes on without touching a wall."""
    sim, w = _sim(make_config, MEASURED_LANDING_M, local_scan=FakeLocalScan)
    lose_the_map_on_flight_one(sim, error=error)
    lost_goals = goals_while_lost(sim)
    ends = flight_ends(sim)
    pressed_stretches(sim)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    task.result()
    assert w.floor == S.UPPER and abs(w.level - w.levels[2]) < 1e-6
    assert ends[0].segment == 0 and not ends[0].blocked
    assert w.pressed == 0 and not w.collisions and not lost_goals
    assert sim.walk_obj._local_scan.calls > 0
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("source", ["stale", "none", "unwired"])
async def test_a_stale_or_missing_scan_is_today_and_said_once(make_config, caplog, source):
    """Stale (older than LOCAL_SCAN_MAX_AGE_S), no sample, or no source: the
    line-up's space is exactly today's (the map's landing), and the log says
    so once."""
    if source == "stale":
        factory = lambda world: FakeLocalScan(world, age_extra_s=LOCAL_SCAN_MAX_AGE_S + 1.0)  # noqa: E731
    elif source == "none":
        factory = lambda world: (lambda: None)  # noqa: E731
    else:
        factory = None
    sim, w = _sim(make_config, SHORT_LANDING_M, local_scan=factory)
    lose_the_map_on_flight_one(sim)
    spaces = line_up_spaces(sim)
    caplog.set_level(logging.WARNING, logger="robot_bridge.stairs_hybrid")
    await _walk(sim, S.plan_up(well=sim.world.well))
    assert spaces and _past_glass_free(spaces[0], SHORT_LANDING_M)
    said = [r for r in caplog.records if "no live lidar" in r.getMessage()]
    assert len(said) == 1
    assert not any("the live lidar (" in r.getMessage() for r in caplog.records)


async def test_a_localised_landing_is_not_cut(make_config):
    """Localised, the line-up plans on the map pose, not odometry: the local
    scan is not read at all (the map scan is the console's)."""
    sim, w = _sim(make_config, MEASURED_LANDING_M, local_scan=FakeLocalScan)
    task = await _walk(sim, S.plan_up(well=sim.world.well))
    task.result()
    assert sim.walk_obj._local_scan.calls == 0


def test_the_cut_composes_with_the_measured_depth():
    """landing_depth_cut wraps whatever space it is given: the scan's cut
    first, the depth's on top, both kept."""
    plan = S.plan_up(well=well(MEASURED_LANDING_M))
    from stairs_alignment import landing_space
    space = landing_space(plan, 1)
    _k, s, e = S.PATH[0]
    h = math.atan2(e[1] - s[1], e[0] - s[0])
    here = (e[0] + 0.5 * math.cos(h), e[1] + 0.5 * math.sin(h), h)
    wall = [(e[0] + 1.2 * math.cos(h) - b * math.sin(h), e[1] + 1.2 * math.sin(h) + b * math.cos(h))
            for b in np.arange(-0.5, 1.8, 0.05)]
    lidar = (here[0] + 0.234 * math.cos(h), here[1] + 0.234 * math.sin(h))
    cut, used, _b = live_scan_space(space, wall, lidar, here, [])
    both, depth = landing_depth_cut(plan, 1, cut, here)
    assert used and depth is not None
    probe = np.array([[e[0] + 1.3 * math.cos(h), e[1] + 1.3 * math.sin(h)]])
    assert not both.free(probe)[0]


# --- wiring -------------------------------------------------------------------------


def test_build_hybrid_stairs_attaches_the_source(make_config):
    """build_hybrid_stairs makes the walk with __new__ (no __init__): the
    source and LIVE SCAN's state must be set there too."""
    config = make_config(stairs_enabled=True)

    def source():
        return None
    walk = build_hybrid_stairs(config, controller=object(), local_scan=source, position=None,
                               switch_floor=None, active_floor=None, zone_check=None, pin_avoidance=None, nav=None)
    assert isinstance(walk, HybridStairsTraversal)
    assert walk._local_scan is source and walk._line_up_scan is None and walk._local_scan_warned is False
