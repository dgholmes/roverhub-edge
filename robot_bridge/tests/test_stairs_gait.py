"""Mission gait control (0.0.50): every staircase is walked in RL, always, and
left in the level gait the run walks on.

There is no stairs gait to choose (operator's call 2026-12-14): no step, run,
mission or device setting (STAIRS_GAIT is ignored) changes it. traverse(
level_gait=...): the gait the robot is put in on the level ground past the
staircase (None: walk) -- or the level gait the run wants by then
(`pending_level_gait`, a LiveOps change made on the stairs). Every gait switch
stays on level ground: never one while the robot is on a flight.
"""
import asyncio
import inspect
import logging
from dataclasses import replace
from types import SimpleNamespace

import pytest

import stairs_controller as sc
from stairs_controller import STAIRS_GAIT, StairsConfig, StairsController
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


def test_the_stairs_gait_is_rl_from_the_capability():
    from shared.schemas.robot_capabilities import capabilities_for
    assert STAIRS_GAIT == "rl" == capabilities_for("quad").stairs_gait
    # Nothing left to choose it with.
    assert "gait" not in inspect.signature(StairsController.traverse).parameters
    assert "gait" not in inspect.signature(Nav2StairsTraversal.traverse).parameters
    assert "gait" not in inspect.signature(run_stairs).parameters
    assert not hasattr(StairsConfig(), "gait")


async def test_every_flight_is_rl_and_left_in_walk():
    rig = Rig()
    await traverse(rig)
    assert rig.adapter.states[0] == "rl"
    assert rig.adapter.streams and all(gait == "rl" for _steps, gait in rig.adapter.streams)
    # level_gait None: back to walk on the level ground past it.
    assert rig.adapter.states == ["rl", "walk"]


async def test_exit_into_level_gait():
    rig = Rig()
    await traverse(rig, level_gait="flying_trot")
    assert rig.adapter.states == ["rl", "flying_trot"]


async def test_level_gait_rl_needs_no_exit_switch():
    rig = Rig()
    await traverse(rig, level_gait="rl")
    assert rig.adapter.states == ["rl"]


async def test_pending_level_gait_on_landing():
    """A level change made while the robot is on the stairs lands on the
    level ground past them, never on a flight."""
    rig = Rig()
    seen = spy_on_flight(rig)
    wanted = {"gait": None}
    rig.controller.pending_level_gait = lambda: wanted["gait"]
    rig.at(3.0, lambda: wanted.update(gait="flying_trot"))   # mid flight 1
    await traverse(rig, level_gait="walk")
    assert rig.adapter.states == ["rl", "flying_trot"]
    assert all(not on for target, on in seen if target in GAITS), seen


async def test_no_switch_on_flight():
    rig = Rig()
    seen = spy_on_flight(rig)
    await traverse(rig, level_gait="flying_trot")
    gait_switches = [(t, on) for t, on in seen if t in GAITS]
    assert gait_switches and all(not on for _t, on in gait_switches), seen


async def test_the_switch_into_rl_is_standing_on_level_ground_before_the_first_riser():
    rig = Rig()
    seen = spy_on_flight(rig)
    at_switch = []
    original = rig.adapter.set_state

    async def set_state(target):
        if target == "rl":
            at_switch.append((rig.world.x, rig.world.v))
        await original(target)
    rig.adapter.set_state = set_state
    await traverse(rig)
    assert seen[0] == ("rl", False)
    x, v = at_switch[0]
    assert x < 0.0 and all(abs(c) < 1e-9 for c in v)   # before the flight (its foot is x=0), standing


async def test_a_stopped_staircase_is_not_switched_on_the_way_out():
    """A stop (here an operator taking over) ends the walk standing in RL:
    the next walk's own start switches it, not the controller under a
    person's hold."""
    rig = Rig()
    rig.at(1.0, lambda: rig.controller.request_stop("take_over"))   # before the first riser
    with pytest.raises(StairsStopped):
        await traverse(rig, level_gait="flying_trot")
    assert "flying_trot" not in rig.adapter.states


def test_controller_pending_level_gait_defaults_to_none():
    rig = Rig()
    off = StairsController(rig.adapter, StairsConfig(enabled=True), odometry=rig.world.odometry)
    assert off.pending_level_gait() is None


# --- STAIRS_GAIT in a device's .env is ignored ----------------------------------------------


def _built_from_env(monkeypatch, value, rig_adapter):
    from config import BridgeConfig
    from stairs_wiring import build_stairs_controller
    monkeypatch.setenv("STAIRS_GAIT", value)
    monkeypatch.setenv("STAIRS_ENABLED", "true")
    monkeypatch.setenv("STAIRS_MODE", "controller")
    config = BridgeConfig.from_env()
    return config, build_stairs_controller(
        config, rig_adapter, sender=None, safety=SimpleNamespace(estop_active=False),
        state_persister=SimpleNamespace(set_stairs_state=lambda _s: None), publish_state=lambda: None,
        odometry=lambda: None, position=None, posture=lambda: "upright", clip_fetcher=None, switch_floor=None)


async def test_stairs_gait_walk_in_the_env_still_climbs_in_rl_and_warns(monkeypatch, caplog):
    rig = Rig()
    with caplog.at_level(logging.WARNING, logger="robot_bridge.config"):
        config, built = _built_from_env(monkeypatch, "walk", rig.adapter)
    warnings = [r for r in caplog.records if r.name == "robot_bridge.config" and "STAIRS_GAIT" in r.getMessage()]
    assert len(warnings) == 1 and "ignored" in warnings[0].getMessage(), [r.getMessage() for r in warnings]
    assert not hasattr(config, "stairs_gait")
    # The climb with the wired config: RL on every flight, whatever the .env said.
    rig.controller.config = built.config
    rig.adapter.state_guard = rig.controller.state_refusal
    await traverse(rig)
    assert rig.adapter.states == ["rl", "walk"]
    assert rig.adapter.streams and {gait for _steps, gait in rig.adapter.streams} == {"rl"}


@pytest.mark.parametrize("value", ["rl", "flying_trot", "nonsense", ""])
def test_any_stairs_gait_value_starts_normally(monkeypatch, caplog, value):
    rig = Rig()
    with caplog.at_level(logging.WARNING, logger="robot_bridge.config"):
        _config, built = _built_from_env(monkeypatch, value, rig.adapter)
    assert isinstance(built, StairsController)
    assert sum("STAIRS_GAIT" in r.getMessage() for r in caplog.records) == 1


def test_no_stairs_gait_in_the_env_no_warning(monkeypatch, caplog):
    from config import BridgeConfig
    monkeypatch.delenv("STAIRS_GAIT", raising=False)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.config"):
        BridgeConfig.from_env()
    assert not any("STAIRS_GAIT" in r.getMessage() for r in caplog.records)


# --- RL is driven on /joy only: a bridge without it is refused at the entry --------------


def test_a_bridge_without_joy_refuses_every_staircase_before_anything_moves():
    from stairs_drive import ChannelStairsDrive
    rig = Rig()
    grpc_only = ChannelStairsDrive(SimpleNamespace(mode="grpc", joy=None), sdk_state=lambda: "walk")
    rig.controller._driver = grpc_only
    why = rig.controller.unsupported_reason("quad")
    assert why is not None and "/joy" in why and why.startswith(sc.STAIRS_NOT_SUPPORTED_BY_SDK)
    with pytest.raises(RuntimeError, match="/joy"):
        asyncio.run(rig.controller.traverse(plan("up")))
    assert rig.adapter.states == [] and rig.adapter.streams == []
    # Under joy/auto it is the drive's own check, at its start.
    joy = ChannelStairsDrive(SimpleNamespace(mode="auto", joy=object()), sdk_state=lambda: "walk")
    rig.controller._driver = joy
    assert rig.controller.unsupported_reason("quad") is None


# --- run_stairs hands the level gait down ------------------------------------------------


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


async def test_run_stairs_passes_only_the_level_gait():
    t = _Recorder()
    outcome = await _run(t, level_gait="flying_trot")
    assert outcome.outcome == "done"
    assert t.calls == [{"level_gait": "flying_trot"}]


async def test_run_stairs_passes_the_level_gait_to_a_nav2_walk():
    t = _Recorder(wants_walk=True)
    await _run(t, level_gait="rl")
    assert t.calls[0]["level_gait"] == "rl" and "gait" not in t.calls[0]


async def test_run_stairs_without_a_level_gait_calls_as_before():
    t = _Recorder()
    await _run(t)
    assert t.calls == [{}]


# --- the Nav2 stairs walk: RL on every goal ----------------------------------------------


def test_nav2_walk_puts_rl_on_every_goal_whatever_it_came_with():
    walk = Nav2StairsTraversal(position=lambda: None)
    goal = StairsGoal(x=0.0, y=0.0, yaw=0.0, floor=None, label="g", kind="landing")
    assert walk._with_gait(goal).gait == "rl"
    for other in ("walk", "flying_trot", "wheel_loco"):
        assert walk._with_gait(replace(goal, gait=other)).gait == "rl"


# --- every STAIRS_MODE in the simulator: RL throughout, the level gait after ---------------
import stairs_sim as S  # noqa: E402
from test_stairs_sim import _sim, _walk  # noqa: E402


@pytest.mark.parametrize("mode", ("hybrid", "controller", "nav2"))
async def test_a_staircase_is_walked_in_rl_and_left_in_the_level_gait(make_config, mode):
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
        task = asyncio.ensure_future(sim.walk_obj.traverse(plan, level_gait="flying_trot"))
    else:
        task = asyncio.ensure_future(sim.walk_obj.traverse(plan, walk=sim.nav2, may_continue=sim.may_continue,
                                                           level_gait="flying_trot"))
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
    """A line-up's drive_in names RL; on a flight (or left on one) it records
    the gait and switches nothing."""
    rig = Rig()
    rig.adapter.sdk_state = "walk"          # walking: a gait /joy drives
    rig.controller._on_flight = True
    await rig.controller.drive_in(STAIRS_GAIT)
    assert "rl" not in rig.adapter.states
    rig.controller._on_flight = False
    # Left on a flight by a released hold (the real property reads the carry and odometry).
    left = {"v": True}
    monkeypatch.setattr(StairsController, "left_on_flight", property(lambda self: left["v"]))
    await rig.controller.drive_in(STAIRS_GAIT)
    assert "rl" not in rig.adapter.states
    # Control: on level ground the same call does switch standing.
    left["v"] = False
    await rig.controller.drive_in(STAIRS_GAIT)
    assert "rl" in rig.adapter.states


async def test_the_exit_into_the_level_gait_never_happens_on_a_flight():
    rig = Rig()
    c = rig.controller
    c._level_gait = "flying_trot"
    c._on_flight = True
    await c._exit_into_level_gait()
    assert "flying_trot" not in rig.adapter.states
    # Control: the same exit off the flight switches.
    c._on_flight = False
    await c._exit_into_level_gait()
    assert "flying_trot" in rig.adapter.states


# --- a level SET_RUN_GAIT made mid-flight: applied after the staircase, on level ground -----


async def test_a_level_change_received_mid_flight_is_applied_only_past_the_staircase():
    """The run's executor and the real controller: SET_RUN_GAIT level arrives
    while the robot climbs flight 1. It is stored as pending (the leg is not
    stopped, nothing is switched), the staircase is finished in RL, and the
    robot is put in the new gait only standing on the level ground past it;
    the next leg walks in it."""
    from test_mission_executor import RUN, settle
    from test_run_gait import gait_harness, leg, set_gait, stairs

    rig = Rig()
    seen = spy_on_flight(rig)
    h = gait_harness()
    host = h.host

    async def climb(step, owner, may_continue, level_gait=None, pending_level_gait=None):
        host.stairs_kwargs.append({"level_gait": level_gait, "pending": pending_level_gait})
        rig.controller.pending_level_gait = pending_level_gait or (lambda: None)
        try:
            await rig.controller.traverse(plan("up"), level_gait=level_gait)
        finally:
            rig.controller.pending_level_gait = lambda: None
        return ("done", None)
    host.stairs = climb
    at_change = {}

    def change():
        at_change["on_flight"] = rig.controller.on_flight
        set_gait(h, level="flying_trot")
        at_change["pending"] = h.ex.active_run.gait_pending
        at_change["states"] = list(rig.adapter.states)
    rig.at(3.0, change)                      # mid flight 1
    host.blocking.add("wp-2")
    await h.ex.start(RUN, [leg("wp-1", gait="walk"), stairs(), leg("wp-2", gait="walk")], None)
    for _ in range(2000):
        await settle()
        if host.leg_gaits and host.leg_gaits[-1][0] == "wp-2":
            break
    assert at_change["on_flight"] is True, "the change did not land on a flight"
    assert at_change["pending"] == "flying_trot"
    assert at_change["states"] == ["rl"]                 # nothing switched when it arrived
    assert host.stopped_legs == []
    assert host.stairs_kwargs[0]["level_gait"] == "walk"
    # Applied once, off the flight, after the staircase was walked in RL.
    assert rig.adapter.states == ["rl", "flying_trot"]
    assert ("flying_trot", False) in seen and ("flying_trot", True) not in seen
    assert {gait for _steps, gait in rig.adapter.streams} == {"rl"}
    assert h.ex.active_run.gait_pending is None
    assert host.leg_gaits[-1] == ("wp-2", "flying_trot")
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


# --- the nav2 traversal: a staircase that did not end cleanly is never switched -----


def _rl_walk(rig):
    from test_stairs_nav2_safety import plan_up
    return asyncio.ensure_future(rig.t.traverse(plan_up(), walk=rig.walker, may_continue=rig.may_continue,
                                                level_gait="flying_trot"))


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
    # The finishing goals stayed in RL, and the end is emergency, never trot.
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
    assert {g.gait for g in rig.walker.goals} == {"rl"}


# --- never a gait switch on the stairs, not even by a take-over (operator, 2026-12-14) ---


@pytest.mark.parametrize("target", ["walk", "flying_trot", "wheel_loco"])
def test_the_controller_refuses_any_other_gait_on_a_flight(target):
    rig = Rig()
    rig.controller._engaged = True          # walking a staircase, a foot on a flight
    rig.controller._on_flight = True
    why = rig.controller.state_refusal(target)
    assert why is not None and why.startswith("REJECTED_ON_STAIRS") and "drive in rl" in why
    assert rig.controller.state_refusal("rl") is None
    assert rig.controller.state_refusal("balance_stand") is None


@pytest.mark.parametrize("target", ["walk", "flying_trot", "wheel_loco"])
def test_the_nav2_traversal_refuses_any_other_gait_on_a_flight(make_config, target):
    from test_stairs_nav2_safety import Rig as Nav2Rig
    rig = Nav2Rig(make_config)
    rig.t._on_flight = True
    why = rig.t.state_refusal(target)
    assert why is not None and why.startswith("REJECTED_ON_STAIRS")
    assert rig.t.state_refusal("rl") is None
    assert rig.t.state_refusal("balance_stand") is None
