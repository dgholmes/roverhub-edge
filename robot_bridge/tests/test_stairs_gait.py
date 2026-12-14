"""Mission gait control, Task 5 (0.0.50): a staircase walked in the gait its
step names, and left in the level gait the run walks on.

traverse(gait=..., level_gait=...): the flight's gait per call (None: the
bridge's STAIRS_GAIT), and the gait the robot is put in on the level ground
past the staircase (None: walk) -- or the level gait the run wants by then
(`pending_level_gait`, a LiveOps change made on the stairs). Every gait switch
stays on level ground: never one while the robot is on a flight.
"""
import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest

from stairs_controller import StairsConfig, StairsController
from stairs_nav2 import Nav2StairsTraversal, StairsGoal
from stairs_step import StairsStopped, run_stairs
from test_stairs_controller import Rig, plan

GAITS = {"walk", "rl", "flying_trot", "wheel_loco"}


def spy_on_flight(rig):
    """Record, with every set_state, whether the controller was on a flight."""
    seen = []
    original = rig.adapter.set_state

    async def set_state(target):
        seen.append((target, rig.controller._on_flight))
        await original(target)

    rig.adapter.set_state = set_state
    return seen


async def traverse(rig, **kwargs):
    await asyncio.wait_for(rig.controller.traverse(plan("up"), **kwargs), 600.0)


async def test_flight_uses_call_gait():
    rig = Rig()
    await traverse(rig, gait="rl")
    assert rig.adapter.states[0] == "rl"
    assert rig.adapter.streams and all(gait == "rl" for _steps, gait in rig.adapter.streams)
    # level_gait None: back to walk on the level ground past it.
    assert rig.adapter.states == ["rl", "walk"]


async def test_exit_into_level_gait():
    rig = Rig()
    await traverse(rig, gait="rl", level_gait="flying_trot")
    assert rig.adapter.states == ["rl", "flying_trot"]


async def test_same_gait_both_sides_no_exit_switch():
    rig = Rig()
    await traverse(rig, gait="rl", level_gait="rl")
    assert rig.adapter.states == ["rl"]


async def test_none_gait_falls_back_to_env():
    rig = Rig()
    rig.controller.config = StairsConfig(enabled=True, gait="rl")
    await traverse(rig)
    assert rig.adapter.states[0] == "rl"
    assert all(gait == "rl" for _steps, gait in rig.adapter.streams)


async def test_pending_level_gait_on_landing():
    """A level change made while the robot is on the stairs lands on the
    level ground past them, never on a flight."""
    rig = Rig()
    seen = spy_on_flight(rig)
    wanted = {"gait": None}
    rig.controller.pending_level_gait = lambda: wanted["gait"]
    rig.at(3.0, lambda: wanted.update(gait="rl"))   # mid flight 1
    await traverse(rig, gait="walk", level_gait="walk")
    assert rig.adapter.states[-1] == "rl"
    assert all(not on for target, on in seen if target in GAITS), seen


async def test_no_switch_on_flight():
    rig = Rig()
    seen = spy_on_flight(rig)
    await traverse(rig, gait="rl", level_gait="flying_trot")
    gait_switches = [(t, on) for t, on in seen if t in GAITS]
    assert gait_switches and all(not on for _t, on in gait_switches), seen


async def test_a_stopped_staircase_is_not_switched_on_the_way_out():
    """A stop (here an operator taking over) ends the walk standing in its
    gait: the next walk's own start switches it, not the controller under a
    person's hold."""
    rig = Rig()
    rig.at(1.0, lambda: rig.controller.request_stop("take_over"))   # before the first riser
    with pytest.raises(StairsStopped):
        await traverse(rig, gait="rl", level_gait="flying_trot")
    assert "flying_trot" not in rig.adapter.states


def test_controller_pending_level_gait_defaults_to_none():
    rig = Rig()
    off = StairsController(rig.adapter, StairsConfig(enabled=True), odometry=rig.world.odometry)
    assert off.pending_level_gait() is None


# --- run_stairs hands the gaits down ---------------------------------------------


class _Recorder:
    def __init__(self, wants_walk=False):
        self.wants_walk = wants_walk
        self.calls = []

    def unsupported_reason(self, robot_type):
        return None

    async def traverse(self, plan, **kwargs):
        self.calls.append(kwargs)


def _zone():
    stairs = SimpleNamespace(direction_up_heading_rad=0.0, length_m=2.0, width_m=1.0, rise_m=1.0,
                             entry_xy=(0.0, 0.0))
    return SimpleNamespace(id="z", name="Stairs", stairs=stairs, polygon=((0, 0), (1, 0), (1, 1)))


async def _run(traversal, **kwargs):
    import stairs_step
    step = SimpleNamespace(blockId="s1", zoneId="z", staircaseId=None, direction="up", speedRatio=10)
    robot = SimpleNamespace(battery_percent=80.0, leg_config="normal")
    plan_obj = SimpleNamespace(entry_xy=(0.0, 0.0), heading_rad=0.0)
    original = (stairs_step.plan_for, stairs_step.entry_problem, stairs_step._face_the_flight)

    async def no_face(*_a, **_k):
        return None
    stairs_step.plan_for = lambda _step, _zone: plan_obj
    stairs_step.entry_problem = lambda *_a, **_k: None
    stairs_step._face_the_flight = no_face
    try:
        return await run_stairs(
            step, zone_lookup=lambda _z: _zone(), robot=lambda: robot, position=lambda: None,
            battery_rejection=lambda _p: None, send=None, may_continue=lambda: True,
            traversal=traversal, robot_type="quad", walk=lambda _g: None, **kwargs)
    finally:
        stairs_step.plan_for, stairs_step.entry_problem, stairs_step._face_the_flight = original


async def test_run_stairs_passes_the_gaits():
    t = _Recorder()
    outcome = await _run(t, gait="rl", level_gait="flying_trot")
    assert outcome.outcome == "done"
    assert t.calls == [{"gait": "rl", "level_gait": "flying_trot"}]


async def test_run_stairs_passes_the_gaits_to_a_nav2_walk():
    t = _Recorder(wants_walk=True)
    await _run(t, gait="walk", level_gait="rl")
    assert t.calls[0]["gait"] == "walk" and t.calls[0]["level_gait"] == "rl"


async def test_run_stairs_without_gaits_calls_as_before():
    t = _Recorder()
    await _run(t)
    assert t.calls == [{}]


# --- the Nav2 stairs walk: one gait for the whole staircase ---------------------


def test_nav2_walk_puts_the_stairs_gait_on_every_goal():
    walk = Nav2StairsTraversal(position=lambda: None)
    walk._stairs_gait = "rl"
    goal = StairsGoal(x=0.0, y=0.0, yaw=0.0, floor=None, label="g", kind="landing")
    assert walk._with_gait(goal).gait == "rl"
    walk._stairs_gait = None   # an older backend's step: walk, as before
    assert walk._with_gait(goal).gait == "walk"
    # A goal that already names one keeps it.
    assert walk._with_gait(replace(goal, gait="flying_trot")).gait == "flying_trot"


# --- every STAIRS_MODE in the simulator: one gait per staircase -----------------
import stairs_sim as S  # noqa: E402
from test_stairs_sim import _sim, _walk  # noqa: E402


@pytest.mark.parametrize("mode", ("hybrid", "controller", "nav2"))
async def test_a_staircase_in_rl_is_walked_in_rl_and_left_in_the_level_gait(make_config, mode):
    sim = _sim(make_config, mode)
    gaits = []
    drive = sim.drive if hasattr(sim, "drive") else None
    for obj in {id(o): o for o in (drive, getattr(sim.walk_obj, "controller", None), sim.walk_obj,
                                   getattr(sim.walk_obj, "mover", None)) if o is not None}.values():
        d = getattr(obj, "_driver", None)
        if d is not None and not getattr(d, "_gait_spy", False):
            original = d.set_velocity

            async def spy(velocity, gait, _original=original):
                gaits.append(gait)
                return await _original(velocity, gait)
            d.set_velocity = spy
            d._gait_spy = True
    plan = S.plan_up()
    if mode == "controller":
        task = asyncio.ensure_future(sim.walk_obj.traverse(plan, gait="rl", level_gait="flying_trot"))
    else:
        task = asyncio.ensure_future(sim.walk_obj.traverse(plan, walk=sim.nav2, may_continue=sim.may_continue,
                                                           gait="rl", level_gait="flying_trot"))
    task = await _walk(sim, plan, task=task)
    task.result()
    assert sim.world.floor == S.UPPER and not sim.world.on_flight()
    assert gaits and set(gaits) == {"rl"}, set(gaits)
    assert not {"walk", "flying_trot"} & set(sim.adapter.states_on_flight), sim.adapter.states_on_flight
    assert sim.adapter.set_state_calls[-1] == "flying_trot"
    sim.never_cut_on_a_flight()
    if mode != "controller":
        assert sim.nav2.goals and {g.gait for g in sim.nav2.goals} == {"rl"}


# --- the guards that keep a gait switch off a flight (review, 2026-12-14) ----------


async def test_drive_in_never_switches_on_a_flight(monkeypatch):
    """A line-up's drive_in names the flight's gait; on a flight (or left on
    one) it records the gait and switches nothing."""
    rig = Rig()
    rig.adapter.sdk_state = "walk"          # walking: a gait /joy drives
    rig.controller._on_flight = True
    await rig.controller.drive_in("rl")
    assert "rl" not in rig.adapter.states
    rig.controller._on_flight = False
    # Left on a flight by a released hold (the real property reads the carry and odometry).
    left = {"v": True}
    monkeypatch.setattr(StairsController, "left_on_flight", property(lambda self: left["v"]))
    await rig.controller.drive_in("rl")
    assert "rl" not in rig.adapter.states
    # Control: on level ground the same call does switch standing.
    left["v"] = False
    await rig.controller.drive_in("rl")
    assert "rl" in rig.adapter.states


async def test_the_exit_into_the_level_gait_never_happens_on_a_flight():
    rig = Rig()
    c = rig.controller
    c._gait, c._level_gait = "rl", "flying_trot"
    c._on_flight = True
    await c._exit_into_level_gait()
    assert "flying_trot" not in rig.adapter.states
    # Control: the same exit off the flight switches.
    c._on_flight = False
    await c._exit_into_level_gait()
    assert "flying_trot" in rig.adapter.states


# --- the nav2 traversal: a staircase that did not end cleanly is never switched -----


def _rl_walk(rig):
    from test_stairs_nav2_safety import plan_up
    return asyncio.ensure_future(rig.t.traverse(plan_up(), walk=rig.walker, may_continue=rig.may_continue,
                                                gait="rl", level_gait="flying_trot"))


async def test_nav2_walks_every_goal_in_rl_and_exits_into_the_level_gait(make_config):
    from test_stairs_nav2_safety import Rig as Nav2Rig
    rig = Nav2Rig(make_config)
    await asyncio.wait_for(_rl_walk(rig), 10)
    assert rig.walker.goals and {g.gait for g in rig.walker.goals} == {"rl"}
    assert rig.adapter.set_state_calls[-1:] == ["flying_trot"]


async def test_nav2_estop_on_a_flight_never_ends_in_the_level_gait(make_config):
    from test_stairs_nav2_safety import Rig as Nav2Rig, estop
    rig = Nav2Rig(make_config)
    walk = _rl_walk(rig)
    await rig.until(lambda: len(rig.walker.goals) >= 2 and rig.t.on_flight)
    rig.world.paused = True
    done = await rig.sender.handle_command(estop())
    assert done.result["deferred_until_level"] is True
    rig.world.paused = False
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)
    # The finishing goals stayed in the staircase's gait, and the end is emergency, never trot.
    assert {g.gait for g in rig.walker.goals} == {"rl"}
    assert "flying_trot" not in rig.adapter.set_state_calls
    assert rig.adapter.set_state_calls[-1] == "emergency"


async def test_nav2_stop_mission_never_ends_in_the_level_gait(make_config):
    from test_stairs_nav2_safety import Rig as Nav2Rig
    rig = Nav2Rig(make_config)
    walk = _rl_walk(rig)
    await rig.until(lambda: len(rig.walker.goals) >= 2 and rig.t.on_flight)
    rig.world.paused = True
    rig.stopped["v"] = True                 # the run stopped: the sender lets no further goal start
    rig.t.request_stop("stop_mission")
    rig.world.paused = False
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)
    assert "flying_trot" not in rig.adapter.set_state_calls
