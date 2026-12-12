"""Walking a staircase with Nav2 goals (stairs_nav2.py, STAIRS_MODE=nav2, 2026-12-11), on fakes."""
import asyncio
import math
from types import SimpleNamespace

import pytest

from mission_executor import BridgeExecutorHost
from nav_avoidance import AvoidanceHold
from program_runner import LegResult
from stairs_controller import StairsController
from stairs_nav2 import Nav2StairsTraversal, StairsGoal, build_nav2_stairs, centreline_goals, choose_stairs
from stairs_step import StairsOutcome, StairsPlan, StairsStopped, run_stairs
from stairs_wiring import build_stairs_controller

# Bottom -> top in the lower floor's frame: a 2.5 m flight along +x, a 1 m
# landing along +y, a 2 m flight back along -x (a switchback).
PATH = (
    ("flight", (0.0, 0.0, 0.0), (2.5, 0.0, 1.5)),
    ("landing", (2.5, 0.0, 1.5), (2.5, 1.0, 1.5)),
    ("flight", (2.5, 1.0, 1.5), (0.5, 1.0, 3.0)),
)
EXIT = (10.0, 20.0, math.pi / 2)   # upper floor frame
# The landing's depth past flight 1's top (WALK-ON): deep enough for the
# full step-off. A tight one is the simulator's (test_stairs_sim).
META = ((None, None), (1.6, None), (None, None))


def plan_up(**kw):
    base = dict(zone_id="sc1", zone_name="Main stairs", direction="up", entry_xy=(-0.3, 0.0), heading_rad=0.0,
                length_m=5.5, speed_ratio=30, lower_floor=0, upper_floor=1, path=PATH, staircase_id="sc1",
                exit_pose=EXIT, segment_meta=META)
    base.update(kw)
    return StairsPlan(**base)


def plan_down():
    path = tuple((k, e, s) for k, s, e in reversed(PATH))
    return StairsPlan(zone_id="sc1", zone_name="Main stairs", direction="down", entry_xy=(EXIT[0], EXIT[1]),
                      heading_rad=-math.pi / 2, length_m=5.5, speed_ratio=30, lower_floor=0, upper_floor=1,
                      path=path, staircase_id="sc1", entry_in_geometry=(0.5, 1.0, 0.0),
                      segment_meta=tuple(reversed(META)))


def pose(x, y, deg=0.0):
    return SimpleNamespace(x_m=x, y_m=y, heading_deg=deg, quality="localized", freshness="live")


class Walker:
    """The host's leg path: arrives at every goal unless told otherwise."""

    def __init__(self, fail_at=None, reason="nav2_aborted", stop_at=None, on_walk=None):
        self.goals = []
        self.fail_at = fail_at
        self.reason = reason
        self.stop_at = stop_at
        self.stopped = False
        self.on_walk = on_walk
        self.here = pose(-0.3, 0.0)

    async def __call__(self, goal: StairsGoal):
        self.goals.append(goal)
        i = len(self.goals) - 1
        if self.on_walk is not None:
            self.on_walk(goal)
        if i == self.stop_at:
            self.stopped = True     # what a stop does: may_continue turns False, the goal is cancelled
            return LegResult("failed", "canceled", self.here)
        if i == self.fail_at:
            return LegResult("failed", self.reason, self.here)
        self.here = pose(goal.x, goal.y, math.degrees(goal.yaw))
        return LegResult("arrived", None, self.here)


class Switcher:
    def __init__(self, ok=True):
        self.calls = []
        self.ok = ok

    async def __call__(self, floor, pose=None, *, internal=True, source_pose=None):
        self.calls.append((floor, pose, internal, source_pose))
        if not self.ok:
            raise RuntimeError("REJECTED_FLOOR_NOT_PLACED")
        return {"floor_index": floor}


class Link:
    """NavLink's stairs_obstacles / clear_costmaps, recorded."""

    def __init__(self, fail_off=None, log=None, fail_on=None):
        self.calls = [] if log is None else log
        self.fail_off = fail_off
        self.fail_on = fail_on

    async def stairs_obstacles(self, on):
        self.calls.append(("obstacles", on))
        return self.fail_off if not on else self.fail_on

    async def clear_costmaps(self):
        self.calls.append(("clear",))
        return None


def traversal(walker, switcher=None, floor=0, zone=None, nav=None, pins=None, link=None):
    t = Nav2StairsTraversal(
        position=lambda: walker.here, switch_floor=switcher or Switcher(), active_floor=lambda: floor,
        zone_check=zone, pin_avoidance=(pins.append if pins is not None else None), nav=nav,
        clear_m=0.4, speed_mps=0.2, link=link)
    return t


def on_line(goal, seg):
    """The goal lies on segment `seg`'s centre line (or its extension past the end)."""
    (_k, s, e) = seg
    dx, dy = e[0] - s[0], e[1] - s[1]
    cross = dx * (goal.y - s[1]) - dy * (goal.x - s[0])
    return abs(cross) / math.hypot(dx, dy) < 1e-9


# --- the goals ---------------------------------------------------------------------------


def test_goals_walk_the_centre_line_in_order_with_the_flights_heading():
    goals = centreline_goals(plan_up(), 1.0, 0.4, floor=0)
    xy = [(round(g.x, 3), round(g.y, 3), round(math.degrees(g.yaw)), g.kind) for g in goals]
    assert xy == [
        # Off the first riser, every foot on level ground (2026-12-12).
        (-0.55, 0.0, 0, "align"),
        (0.833, 0.0, 0, "flight"), (1.667, 0.0, 0, "flight"), (2.5, 0.0, 0, "flight"),
        # Straight on off the flight, then in front of the next one facing it:
        # every turn with the whole body on the landing.
        (3.05, 0.0, 0, "landing"), (3.05, 1.0, 180, "landing"),
        (1.5, 1.0, 180, "flight"), (0.5, 1.0, 180, "flight"),
        (0.1, 1.0, 180, "clear"),
    ]
    assert all(g.floor == 0 for g in goals)
    for g in goals:
        seg = next(s for s in PATH if on_line(g, s))
        assert seg is not None


def test_no_turn_point_is_on_a_riser():
    """2026-12-12: the align and landing goals sat on the first riser of a
    flight, so the robot turned with its feet on the stairs."""
    goals = centreline_goals(plan_up(), 1.0, 0.55)
    flights = [(s, e) for k, s, e in PATH if k == "flight"]
    for g in goals:
        if g.kind == "flight":
            continue
        for s, e in flights:
            for end in (s, e):
                assert math.hypot(g.x - end[0], g.y - end[1]) >= 0.55 - 1e-9, (g.label, end)


def test_the_walk_on_past_the_top_never_leaves_the_hind_legs_on_the_edge():
    """STAIRS_CLEAR_TOP_M (0.4 m) is the controller's walk-on from where the
    pitch reads level; the Nav2 walk measures from the top riser's edge."""
    t = Nav2StairsTraversal(position=lambda: None, clear_m=0.4)
    assert t.clear_m == pytest.approx(0.55)
    assert Nav2StairsTraversal(position=lambda: None, clear_m=0.8).clear_m == pytest.approx(0.8)
    # 0 never removes the step-off: the clear goal is the level gate at the top (2026-12-12).
    assert Nav2StairsTraversal(position=lambda: None, clear_m=0.0).clear_m == pytest.approx(0.55)


def test_a_short_straight_landing_is_walked_through_its_middle():
    path = (("flight", (0.0, 0.0, 0.0), (2.0, 0.0, 1.2)), ("landing", (2.0, 0.0, 1.2), (2.8, 0.0, 1.2)),
            ("flight", (2.8, 0.0, 1.2), (4.8, 0.0, 2.4)))
    goals = centreline_goals(plan_up(path=path), 1.0, 0.55)
    landing = [(round(g.x, 3), round(g.y, 3), g.kind) for g in goals if g.kind == "landing"]
    assert landing == [(2.4, 0.0, "landing")]
    xs = [g.x for g in goals]
    assert xs == sorted(xs)        # never back


def test_no_two_goals_on_a_flight_are_more_than_the_spacing_apart():
    goals = centreline_goals(plan_up(), 1.0, 0.4)
    for a, b in zip(goals, goals[1:], strict=False):
        if a.kind == "flight" and b.kind == "flight":
            assert math.hypot(b.x - a.x, b.y - a.y) <= 1.0 + 1e-9
    for _k, s, _e in (seg for seg in PATH if seg[0] == "flight"):
        first = min((g for g in goals if g.kind == "flight"), key=lambda g: math.hypot(g.x - s[0], g.y - s[1]))
        assert math.hypot(first.x - s[0], first.y - s[1]) <= 1.0 + 1e-9


def test_a_zone_flight_is_one_flight_from_its_entry():
    plan = StairsPlan(zone_id="s1", zone_name="s", direction="up", entry_xy=(1.0, 2.0), heading_rad=math.pi / 2,
                      length_m=2.0, speed_ratio=30, lower_floor=None, upper_floor=None)
    goals = centreline_goals(plan, 1.0, 0.4)
    assert [(round(g.x, 6), round(g.y, 6), g.kind) for g in goals] == [
        (1.0, 1.45, "align"), (1.0, 3.0, "flight"), (1.0, 4.0, "flight"), (1.0, 4.4, "clear")]


# --- walking up ---------------------------------------------------------------------------


async def test_up_walks_every_goal_then_switches_floor_past_the_top_then_walks_the_exit():
    walker, switcher, pins = Walker(), Switcher(), []
    t = traversal(walker, switcher, pins=pins)
    events = []
    walker.on_walk = lambda g: events.append(("goal", g.kind, g.floor))
    orig = switcher.__call__

    async def switch(floor, pose=None, *, internal=True, source_pose=None):
        events.append(("switch", floor))
        return await orig(floor, pose, internal=internal, source_pose=source_pose)
    t._switch_floor = switch

    await t.traverse(plan_up(), walk=walker, may_continue=lambda: True)

    kinds = [e for e in events]
    assert kinds[-2:] == [("switch", 1), ("goal", "exit", 1)]
    assert all(e[2] == 0 for e in kinds[:-2])
    assert switcher.calls[0][2] is True                       # internal: the run is the one changing floor
    assert switcher.calls[0][3] == (pytest.approx(-0.05), pytest.approx(1.0), pytest.approx(math.pi))
    exit_goal = walker.goals[-1]
    assert (exit_goal.x, exit_goal.y, exit_goal.yaw) == EXIT
    assert all(g.max_speed_mps == 0.2 and g.tolerance_m == 0.3 and g.max_s >= 30 for g in walker.goals)
    # Dobot's avoidance held off from before the first goal to after the last.
    assert pins == [True, False]
    assert not t.engaged and not t.on_flight


async def test_a_failed_goal_on_a_flight_holds_standing_and_calls_until_released():
    """2026-12-12 (task 3d): a plain goal failure on a flight no longer fails
    the step (the hand-back left the robot on the risers with nobody called):
    it holds standing there and calls for help until a stop releases it."""
    walker, switcher = Walker(fail_at=2, reason="nav2_aborted"), Switcher()
    walker.here = pose(5.0, 5.0)    # nowhere near the goal: not "reached"
    said = []

    class Voice:
        async def say(self, key, ignore_estop=False):
            said.append(key)
            return True

    async def no_sleep(_s):
        await asyncio.sleep(0)
    t = traversal(walker, switcher)
    t._voice, t._sleep = Voice(), no_sleep
    task = asyncio.ensure_future(t.traverse(plan_up(), walk=walker, may_continue=lambda: True))
    for _ in range(200):
        await asyncio.sleep(0)
        if said:
            break
    assert said == ["stairs_help"] and not task.done()
    state = t.state_dict()
    assert state["phase"] == "safe_stopped" and state["held_standing"] is True
    assert "goal_failed" in t.finishing_reason
    t.request_stop("stop_mission")
    with pytest.raises(StairsStopped) as stopped:
        await task
    assert stopped.value.where == "flight" and stopped.value.trigger == "stop_mission"
    assert len(walker.goals) == 3 and switcher.calls == []
    assert not t.engaged and t.on_flight     # left standing on flight 1


async def test_a_failed_level_goal_still_fails_the_step():
    walker, switcher = Walker(fail_at=0, reason="no_route"), Switcher()
    walker.here = pose(5.0, 5.0)
    t = traversal(walker, switcher)
    with pytest.raises(RuntimeError, match=r"goal 1/10 \(Stairs: line up on flight 1\) ended no_route"):
        await t.traverse(plan_up(), walk=walker, may_continue=lambda: True)
    assert not t.engaged and not t.on_flight


async def test_a_stalled_goal_within_tolerance_counts_as_reached():
    walker = Walker()
    calls = {"n": 0}
    real = walker.__call__

    async def walk(goal):
        calls["n"] += 1
        if calls["n"] == 2:
            walker.goals.append(goal)
            return LegResult("failed", "no_progress", pose(goal.x + 0.1, goal.y))
        return await real(goal)
    t = traversal(walker)
    await t.traverse(plan_up(), walk=walk, may_continue=lambda: True)
    assert walker.goals[-1].kind == "exit"


async def test_a_stop_on_a_flight_cancels_and_ends_the_step_mid_staircase():
    walker = Walker(stop_at=2)
    t = traversal(walker)
    with pytest.raises(StairsStopped) as stopped:
        await t.traverse(plan_up(), walk=walker, may_continue=lambda: not walker.stopped)
    assert stopped.value.where == "flight"
    assert len(walker.goals) == 3
    # Stopped on flight 1 (the walker stands at its last goal): left on it.
    assert not t.engaged and t.left_on_flight


async def test_a_stop_before_anything_was_sent_is_at_the_entry():
    walker = Walker()
    t = traversal(walker)
    with pytest.raises(StairsStopped) as stopped:
        await t.traverse(plan_up(), walk=walker, may_continue=lambda: False)
    assert stopped.value.where == "entry" and walker.goals == []


async def test_a_failed_floor_switch_at_the_top_fails_the_step_before_the_exit_goal():
    walker = Walker()
    t = traversal(walker, Switcher(ok=False))
    with pytest.raises(RuntimeError, match="floor_switch_failed"):
        await t.traverse(plan_up(), walk=walker, may_continue=lambda: True)
    assert walker.goals[-1].kind == "clear"


async def test_refused_from_another_floor_and_when_a_zone_covers_the_flight():
    walker = Walker()
    with pytest.raises(RuntimeError, match="on floor 1, not this staircase's start floor 0"):
        await traversal(walker, floor=1).traverse(plan_up(), walk=walker)
    zone = lambda x, y, floor=None: "in_stairs_zone: Main stairs" if 1.0 < x < 2.0 and y < 0.5 else None  # noqa: E731
    with pytest.raises(RuntimeError, match="refused by the zones.*in_stairs_zone"):
        await traversal(walker, zone=zone).traverse(plan_up(), walk=walker)
    assert walker.goals == []


async def test_a_stuck_goal_stops_rather_than_detours_and_the_policy_is_put_back():
    nav = SimpleNamespace(stuck_policy_override=None)
    seen = []
    walker = Walker(on_walk=lambda g: seen.append(nav.stuck_policy_override))
    await traversal(walker, nav=nav).traverse(plan_up(), walk=walker)
    assert set(seen) == {"stop"} and nav.stuck_policy_override is None


# --- walking down ---------------------------------------------------------------------------


async def test_down_switches_to_the_lower_floor_first_then_walks_down_the_centre_line():
    walker, switcher = Walker(), Switcher()
    walker.here = pose(EXIT[0], EXIT[1], -90.0)     # at the top, facing down, upper frame
    events = []
    walker.on_walk = lambda g: events.append(("goal", len(switcher.calls)))
    t = traversal(walker, switcher, floor=1)
    await t.traverse(plan_down(), walk=walker, may_continue=lambda: True)
    assert len(switcher.calls) == 1 and switcher.calls[0][0] == 0
    floor, guess, _internal, source = switcher.calls[0]
    assert guess == (pytest.approx(0.5), pytest.approx(1.0), pytest.approx(0.0))   # the top of the flight, lower frame
    assert source == (pytest.approx(EXIT[0]), pytest.approx(EXIT[1]), pytest.approx(-math.pi / 2))
    assert all(after == 1 for _e, after in events)                                  # every goal after the switch
    assert [(round(g.x, 3), round(g.y, 3), g.kind) for g in walker.goals] == [
        # The step-off onto the turning landing: 0.68 m past the edge, so
        # Nav2 stopping 0.25 m short still leaves the hind feet off (WALK-ON).
        (-0.05, 1.0, "align"), (1.5, 1.0, "flight"), (2.5, 1.0, "flight"), (3.18, 1.0, "landing"),
        (3.05, 0.0, "landing"), (1.667, 0.0, "flight"), (0.833, 0.0, "flight"), (0.0, 0.0, "flight"),
        (-0.55, 0.0, "clear")]
    assert all(g.floor == 0 for g in walker.goals)


async def test_down_a_failed_switch_at_the_top_moves_nothing():
    walker = Walker()
    walker.here = pose(EXIT[0], EXIT[1], -90.0)
    with pytest.raises(RuntimeError, match="floor_switch_failed"):
        await traversal(walker, Switcher(ok=False), floor=1).traverse(plan_down(), walk=walker)
    assert walker.goals == []


# --- the avoidance pin -------------------------------------------------------------------------


async def test_the_pin_keeps_avoidance_off_across_goals():
    robot = SimpleNamespace(enabled=True, calls=[])

    async def set_(enabled):
        robot.calls.append(enabled)
        robot.enabled = enabled
    hold = AvoidanceHold(set_, lambda: robot.enabled, None, clock=lambda: 0.0)
    hold.pin(True)
    hold.walking(True)          # goal 1
    await hold.step()
    hold.walking(False)         # between goals: still pinned
    await hold.step()
    hold.walking(True)          # goal 2
    await hold.step()
    hold.walking(False)
    await hold.step()
    assert robot.calls == [False]
    hold.pin(False)             # the staircase is over
    await hold.step()
    assert robot.calls == [False, True]


# --- run_stairs and the host --------------------------------------------------------------------


async def test_run_stairs_binds_the_walk_and_reports_a_mid_staircase_stop():
    walker = Walker(stop_at=1)
    t = traversal(walker)
    stopped = {"v": False}

    async def walk(goal):
        r = await walker(goal)
        stopped["v"] = walker.stopped
        return r

    class Step:
        blockId, direction, zoneId, staircaseId, speedRatio = "st", "up", None, "sc1", 30
    staircase = SimpleNamespace(
        staircase_id="sc1", label="Main", lower_floor=0, upper_floor=1,
        path=[SimpleNamespace(kind=k, start_xyz=s, end_xyz=e, width_m=m[0])
              for (k, s, e), m in zip(PATH, META, strict=True)],
        entry_pose={"x_m": -0.3, "y_m": 0.0, "yaw_rad": 0.0}, exit_pose={"x_m": 10.0, "y_m": 20.0, "yaw_rad": 1.0})
    walker.here = pose(-0.3, 0.0, 0.0)

    async def send(*_a):
        return SimpleNamespace(outcome="completed")
    out = await run_stairs(
        Step(), zone_lookup=lambda _z: None,
        robot=lambda: SimpleNamespace(battery_percent=80.0, leg_config="normal", sdk_state="walk"),
        position=lambda: walker.here, battery_rejection=lambda _p: None, send=send,
        may_continue=lambda: not stopped["v"], traversal=t, robot_type="quad",
        staircase_lookup=lambda _id: staircase, walk=walk)
    assert out == StairsOutcome("failed", out.reason) and out.reason.startswith("stairs_safe_stopped")
    assert len(walker.goals) == 2


async def test_the_host_sends_each_stairs_goal_as_a_route_leg_on_the_runs_map():
    sent = []
    sender = SimpleNamespace(nav_map_id="map-1", nav_floor_index=1)
    host = BridgeExecutorHost(sender, SimpleNamespace(estop_active=False, control_owner="mission:r1"),
                              lambda: None, SimpleNamespace(), robot_id="robot-dev-01", nav=object())

    async def walk_leg(step, owner):
        sent.append((step, owner))
        return LegResult("arrived", None, None)
    host._walk_leg = walk_leg
    r = await host._stairs_walk(StairsGoal(1.0, 2.0, 0.5, 0, "Stairs: flight 1, 1/3", "flight",
                                           0.3, 30.0, 0.2), "mission:r1")
    assert r.outcome == "arrived"
    step, owner = sent[0]
    assert owner == "mission:r1"
    assert (step.goal.x_m, step.goal.y_m, step.goal.yaw_rad, step.goal.map_id, step.goal.floor_id) == \
        (1.0, 2.0, 0.5, "map-1", "0")
    assert (step.toleranceM, step.maxSeconds, step.maxSpeedMps) == (0.3, 30.0, 0.2)
    # No floor on the goal (a zone flight): the floor the robot runs.
    await host._stairs_walk(StairsGoal(1.0, 2.0, 0.5, None, "x", "flight"), "mission:r1")
    assert sent[1][0].goal.floor_id == "1"


async def test_a_finishing_goal_is_sent_under_the_command_id_the_latch_admits():
    seen = []
    sender = SimpleNamespace(nav_map_id="map-1", nav_floor_index=1)
    host = BridgeExecutorHost(sender, SimpleNamespace(estop_active=True, control_owner="mission:r1"),
                              lambda: None, SimpleNamespace(), robot_id="robot-dev-01", nav=object())

    async def walk_leg(step, owner, command_id=None):
        seen.append(command_id)
        return LegResult("arrived", None, None)
    host._walk_leg = walk_leg
    await host._stairs_walk(StairsGoal(1.0, 2.0, 0.5, 0, "x", "flight", command_id="mission:r1-stairs-1"),
                            "mission:r1")
    assert seen == ["mission:r1-stairs-1"]


async def test_nothing_lies_the_robot_down_after_a_stop_left_it_on_a_flight():
    """The real order: the stop that ends the walk comes first (stop_all_motion
    unwinds traverse), and only then does lie_down read the flag."""
    walker = Walker(stop_at=2)
    t = traversal(walker)
    calls = []
    walk_task = None

    async def stop_all_motion(reason):
        calls.append(("stop", reason))
        walker.stopped = True
        release.set()
        with pytest.raises(StairsStopped):
            await walk_task
    release = asyncio.Event()

    async def walk(goal):
        if len(walker.goals) == 2:
            walker.goals.append(goal)
            walker.here = pose(1.2, 0.05)          # halfway up flight 1
            await release.wait()
            return LegResult("failed", "canceled", walker.here)
        return await walker(goal)
    walk_task = asyncio.ensure_future(t.traverse(plan_up(), walk=walk, may_continue=lambda: not walker.stopped))
    for _ in range(20):
        await asyncio.sleep(0)
    assert t.on_flight
    sender = SimpleNamespace(stop_all_motion=stop_all_motion)
    adapter = SimpleNamespace(set_state=lambda s: asyncio.sleep(0, calls.append(("set_state", s))))
    host = BridgeExecutorHost(sender, SimpleNamespace(estop_active=False), lambda: None, adapter,
                              robot_id="r", stairs_traversal=t)
    await host.lie_down("low battery")
    assert calls == [("stop", "low battery")]
    assert not t.engaged and t.left_on_flight
    walker.here = pose(-2.0, 0.0)                  # carried off the stairs
    assert not t.on_flight


# --- STAIRS_MODE -----------------------------------------------------------------------------------


class _StubAdapter:
    state_guard = None


def _controller(config):
    return build_stairs_controller(
        config, _StubAdapter(), sender=None, safety=SimpleNamespace(estop_active=False),
        state_persister=SimpleNamespace(set_stairs_state=lambda _s: None), publish_state=lambda: None,
        odometry=lambda: None, position=None, posture=lambda: "upright", clip_fetcher=None, switch_floor=None)


def _nav2(config):
    return build_nav2_stairs(config, position=None, switch_floor=None, active_floor=None, zone_check=None,
                             pin_avoidance=None, nav=None)


def _hybrid(config, controller):
    from stairs_hybrid import build_hybrid_stairs
    return build_hybrid_stairs(config, controller=controller, position=None, switch_floor=None, active_floor=None,
                               zone_check=None, pin_avoidance=None, nav=None)


def test_stairs_mode_defaults_to_hybrid(make_config):
    from stairs_hybrid import HybridStairsTraversal
    config = make_config(stairs_enabled=True)
    assert config.stairs_mode == "hybrid"
    controller, walk = choose_stairs(config, controller=lambda: _controller(config), nav2=lambda: _nav2(config),
                                     hybrid=lambda c: _hybrid(config, c))
    assert isinstance(controller, StairsController) and isinstance(walk, HybridStairsTraversal)
    assert walk.controller is controller and walk.wants_walk
    assert walk.unsupported_reason("quad") is None and walk.unsupported_reason("wheel") is not None


def test_stairs_mode_nav2_builds_the_nav2_walk(make_config):
    config = make_config(stairs_enabled=True, stairs_mode="nav2")
    controller, nav2 = choose_stairs(config, controller=lambda: _controller(config), nav2=lambda: _nav2(config),
                                     hybrid=lambda c: _hybrid(config, c))
    assert controller is None and type(nav2) is Nav2StairsTraversal


def test_stairs_mode_controller_still_builds_the_controller(make_config):
    config = make_config(stairs_enabled=True, stairs_mode="controller")
    controller, nav2 = choose_stairs(config, controller=lambda: _controller(config), nav2=lambda: _nav2(config))
    assert isinstance(controller, StairsController) and nav2 is None


def test_stairs_off_builds_neither_and_a_bad_mode_fails_the_start(make_config):
    config = make_config()
    assert choose_stairs(config, controller=lambda: _controller(config), nav2=lambda: _nav2(config)) == (None, None)
    with pytest.raises(ValueError, match="STAIRS_MODE"):
        make_config(stairs_mode="joy")


def test_stairs_mode_from_the_environment(monkeypatch):
    from config import BridgeConfig
    for key, value in dict(ROBOT_ID="r", SITE_ID="s", BRIDGE_ID="b").items():
        monkeypatch.setenv(key, value)
    monkeypatch.setenv("STAIRS_MODE", "Controller")
    assert BridgeConfig.from_env().stairs_mode == "controller"
    monkeypatch.delenv("STAIRS_MODE")
    assert BridgeConfig.from_env().stairs_mode == "hybrid"


# --- live obstacles off for the walk ---------------------------------------------------------------


async def test_obstacles_off_and_cleared_before_the_first_goal_back_on_before_the_exit_goal():
    log = []
    link = Link(log=log)
    walker = Walker(on_walk=lambda g: log.append(("goal", g.kind)))
    switcher = Switcher()
    t = traversal(walker, switcher, link=link)
    await t.traverse(plan_up(), walk=walker, may_continue=lambda: True)
    assert log[:3] == [("obstacles", False), ("clear",), ("goal", "align")]
    # Level ground on the upper floor: back on (and cleared) before the exit goal, once.
    assert log[-3:] == [("obstacles", True), ("clear",), ("goal", "exit")]
    assert log.count(("obstacles", True)) == 1


@pytest.mark.parametrize("ending", ["fail", "stop", "estop_cancel"])
async def test_obstacles_always_back_on_however_the_walk_ends(ending):
    log = []
    # A failure on the level align goal (one on a flight now holds, 2026-12-12).
    walker = Walker(fail_at=0 if ending == "fail" else None, stop_at=2 if ending != "fail" else None)
    walker.here = pose(5.0, 5.0)
    t = traversal(walker, link=Link(log=log))
    with pytest.raises((RuntimeError, StairsStopped)):
        await t.traverse(plan_up(), walk=walker, may_continue=lambda: not walker.stopped)
    assert log[-2:] == [("obstacles", True), ("clear",)]


async def test_obstacles_back_on_when_the_task_is_cancelled():
    log = []
    gate = asyncio.Event()

    async def walk(goal):
        await gate.wait()
    t = traversal(Walker(), link=Link(log=log))
    task = asyncio.ensure_future(t.traverse(plan_up(), walk=walk, may_continue=lambda: True))
    for _ in range(10):
        await asyncio.sleep(0)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert log[-2:] == [("obstacles", True), ("clear",)]


async def test_obstacles_that_will_not_switch_off_move_nothing_and_are_put_back():
    log = []
    walker = Walker()
    with pytest.raises(RuntimeError, match="could not be switched off: local: refused"):
        await traversal(walker, link=Link(fail_off="local: refused", log=log)).traverse(
            plan_up(), walk=walker)
    assert walker.goals == []
    assert log == [("obstacles", False), ("clear",), ("obstacles", True), ("clear",)]


async def test_down_obstacles_off_before_the_floor_switch():
    log = []
    walker = Walker()
    walker.here = pose(EXIT[0], EXIT[1], -90.0)
    switcher = Switcher()

    async def switch(floor, pose=None, *, internal=True, source_pose=None):
        log.append(("switch", floor))
        return await switcher(floor, pose, internal=internal, source_pose=source_pose)
    t = traversal(walker, floor=1, link=Link(log=log))
    t._switch_floor = switch
    await t.traverse(plan_down(), walk=walker)
    assert log[:4] == [("obstacles", False), ("clear",), ("switch", 0), ("clear",)]
    assert log[-2:] == [("obstacles", True), ("clear",)]


async def test_obstacles_that_will_not_come_back_on_stop_the_exit_goal_and_fail_the_step():
    log = []
    walker = Walker(on_walk=lambda g: log.append(("goal", g.kind)))
    t = traversal(walker, link=Link(fail_on="global: refused", log=log))
    with pytest.raises(RuntimeError, match="could not be put back on"):
        await t.traverse(plan_up(), walk=walker)
    assert ("goal", "exit") not in log
    assert log.count(("obstacles", True)) >= 3     # retried before the exit, and again at the end


async def test_a_walked_flight_whose_obstacles_stay_off_is_never_a_success():
    plan = StairsPlan(zone_id="s1", zone_name="s", direction="up", entry_xy=(0.0, 0.0), heading_rad=0.0,
                      length_m=2.0, speed_ratio=30, lower_floor=None, upper_floor=None)
    walker = Walker()
    walker.here = pose(0.0, 0.0)
    t = traversal(walker, floor=None, link=Link(fail_on="local: refused"))
    with pytest.raises(RuntimeError, match="could not be put back on: local: refused"):
        await t.traverse(plan, walk=walker)
    assert walker.goals[-1].kind == "clear"


async def test_the_2d_walk_check_is_off_on_the_staircase_and_back_on_after():
    gate = SimpleNamespace(enabled=True)
    nav = SimpleNamespace(stuck_policy_override=None, _supervisor=SimpleNamespace(walk_gate=gate))
    seen = []
    walker = Walker(on_walk=lambda g: seen.append(gate.enabled))
    await traversal(walker, nav=nav).traverse(plan_up(), walk=walker)
    assert seen and set(seen) == {False} and gate.enabled is True


async def test_the_2d_walk_check_comes_back_on_when_a_goal_fails():
    gate = SimpleNamespace(enabled=True)
    nav = SimpleNamespace(stuck_policy_override=None, _supervisor=SimpleNamespace(walk_gate=gate))
    walker = Walker(fail_at=0)   # the level align goal (a flight failure holds)
    walker.here = pose(5.0, 5.0)
    with pytest.raises(RuntimeError):
        await traversal(walker, nav=nav).traverse(plan_up(), walk=walker)
    assert gate.enabled is True


async def test_a_walk_check_turned_off_by_config_stays_off():
    gate = SimpleNamespace(enabled=False)
    nav = SimpleNamespace(stuck_policy_override=None, _supervisor=SimpleNamespace(walk_gate=gate))
    walker = Walker()
    await traversal(walker, nav=nav).traverse(plan_up(), walk=walker)
    assert gate.enabled is False
