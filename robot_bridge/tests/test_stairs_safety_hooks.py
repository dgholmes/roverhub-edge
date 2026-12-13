"""The stairs controller's hooks on the real command path (spec 2026-12-10
section 7): E-Stop deferred on a flight and acked as such, a take-over and a
Stop mission that wait for level ground, the run following the controller
instead of ending the moment the E-Stop lands, the adapter's guard, the bridge
state across a restart, the staircases file and START_MISSION's check, and
STAIRS_ENABLED off.

Real CommandSender, SafetyManager, MissionExecutor and BridgeExecutorHost (the
test_stairs_missions rig); the traversal is a controller-shaped fake whose
flight ends only when the test lets it, so every step of the hand-off is seen.
"""
import asyncio
import json
import math
from types import SimpleNamespace

import pytest

from bridge_state import BridgeStatePersister, StateWriter, open_bridge_state, restore_stairs_state
from command_sender import CommandSender, stairs_trigger_for
from dobot_adapter import SdkExecutionError
from route_checks import _stairs_problem
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from staircases import StaircaseFile
from stairs_controller import StairsConfig, StairsController, StopDecision
from stairs_step import StairsStopped, plan_for_staircase, run_stairs
from stairs_wiring import build_stairs_controller
from test_command_sender import _StubAdapter
from test_stairs_missions import RUN, STAIRS, bridge, settle


class FlightTraversal:
    """Controller-shaped: on a flight from the start of traverse() until the
    test calls land(); a stop request then ends it as the real one would."""

    def __init__(self, adapter=None, estop=lambda: False):
        self.adapter = adapter
        self.estop = estop
        self.engaged = False
        self.on_flight = False
        self.requests = []
        self.cuts = 0
        self.landed = asyncio.Event()
        self.settled = asyncio.Event()

    def unsupported_reason(self, robot_type):
        return None

    def request_stop(self, trigger):
        if not self.engaged:
            return StopDecision(False)
        self.requests.append(trigger)
        return StopDecision(self.on_flight, 12.0 if self.on_flight else None)

    async def cut(self):
        self.cuts += 1

    async def stop_and_settle(self, trigger, timeout_s=None):
        decision = self.request_stop(trigger)
        if not decision.deferred:
            return True
        await self.settled.wait()
        return True

    def budget_s(self):
        return 20.0

    def state_refusal(self, target):
        return "REJECTED_ON_STAIRS" if self.on_flight and target not in ("walk", "balance_stand") else None

    def land(self):
        self.landed.set()

    async def traverse(self, plan):
        self.engaged = self.on_flight = True
        try:
            await self.landed.wait()
            self.on_flight = False
            if self.requests:
                if self.requests[0] == "estop" and self.estop():
                    await self.adapter.set_state("emergency")
                raise StairsStopped(self.requests[0], "landing")
        finally:
            self.engaged = self.on_flight = False
            self.settled.set()


def command(kind, params=None, by="operator-1"):
    return Command(command_id=f"{kind}-1", robot_id="robot-dev-01", type=kind, label=kind,
                   params=params, initiated_by=by)


async def on_the_stairs(make_config):
    traversal = FlightTraversal()
    b = await bridge(make_config, traversal)
    traversal.adapter = b.rig.adapter
    traversal.estop = lambda: b.rig.safety.estop_active
    b.rig.sender.attach_stairs(traversal)
    started = await b.start([STAIRS])
    assert started.current_stage == "execution_completed", started.failure_reason
    await settle()
    assert traversal.on_flight
    return b, traversal


# --- E-Stop ----------------------------------------------------------------------------------


async def test_estop_on_a_flight_latches_acks_deferred_and_leaves_the_motors_to_the_controller(make_config):
    b, traversal = await on_the_stairs(make_config)
    adapter = b.rig.adapter
    before_cancels = len(adapter.cancel_motions_calls)
    acks = []
    done = await b.rig.sender.handle_command(command("ESTOP"), on_ack=acks.append)
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result == {"deferred_until_level": True, "deadline_s": 12.0}
    assert b.rig.safety.estop_active                       # latched at once
    assert "emergency" not in adapter.set_state_calls      # motors not cut on the flight
    # Tracked motions are still cancelled (the stairs stream is not tracked).
    assert len(adapter.cancel_motions_calls) == before_cancels + 1
    assert traversal.requests[0] == "estop"
    # Everything else is refused under the latch.
    refused = await b.rig.sender.handle_command(command("TAKE_CONTROL"))
    assert refused.failure_reason == "REJECTED_ESTOP"
    # The run follows the controller: not ended while it finishes.
    await settle()
    assert not [e for e in b.events if e.kind == "run_ended"]
    traversal.land()
    assert await b.ended() == ("aborted", "estop")
    # The passive came from the controller, on level ground.
    assert adapter.set_state_calls.count("emergency") == 1


async def test_estop_off_a_flight_is_the_normal_estop(make_config):
    b, traversal = await on_the_stairs(make_config)
    traversal.on_flight = False   # on a landing: level ground
    done = await b.rig.sender.handle_command(command("ESTOP"))
    assert done.result is None
    assert b.rig.adapter.set_state_calls[-1] == "emergency"
    assert traversal.cuts >= 1
    traversal.land()
    assert await b.ended() == ("aborted", "estop")


# --- take-over, stop, low battery -------------------------------------------------------------


async def test_take_control_on_a_flight_waits_for_the_landing_then_ends_the_run_mid_staircase(make_config):
    b, traversal = await on_the_stairs(make_config)
    take = asyncio.ensure_future(b.rig.sender.handle_command(command("TAKE_CONTROL")))
    await settle()
    assert not take.done()                       # still finishing the flight
    assert "take_control" in traversal.requests
    traversal.land()
    done = await take
    assert done.current_stage == "execution_completed", done.failure_reason
    assert b.rig.safety.control_owner == "operator-1"
    # Stopped on an intermediate landing: a redo would fail at the entry.
    assert await b.ended() == ("aborted", "stairsInterrupted")


async def test_stop_mission_on_a_flight_finishes_first(make_config):
    b, traversal = await on_the_stairs(make_config)
    stop = asyncio.ensure_future(b.rig.sender.handle_command(command("STOP_MISSION", {"run_id": RUN})))
    await settle()
    assert not stop.done() and "stop_mission" in traversal.requests
    traversal.land()
    assert (await stop).current_stage == "execution_completed"
    assert await b.ended() == ("aborted", "stopped")


async def test_no_lie_down_reaches_a_robot_holding_on_a_flight(make_config):
    b, traversal = await on_the_stairs(make_config)

    async def holding(_trigger, timeout_s=None):
        return False   # safe-stopped on the flight

    traversal.stop_and_settle = holding
    await b.host.lie_down("low battery")
    assert "ready" not in b.rig.adapter.set_state_calls


def test_stop_reasons_map_to_the_controllers_triggers():
    assert stairs_trigger_for("E-Stop") == "estop"
    assert stairs_trigger_for("operator took control") == "take_control"
    assert stairs_trigger_for("low battery") == "low_battery"
    assert stairs_trigger_for("battery unknown") == "battery_unknown"
    assert stairs_trigger_for("time limit") == "fault"
    assert stairs_trigger_for("something new") == "fault"
    assert stairs_trigger_for("cloud lost") == "pause"
    assert stairs_trigger_for("fallen") == "fault"


# --- the adapter's guard ----------------------------------------------------------------------


async def test_the_adapter_refuses_lie_down_states_while_on_a_flight():
    from dobot_adapter import DobotAdapter

    adapter = DobotAdapter(client_factory=lambda: None)
    adapter.state_guard = lambda target: None if target in ("walk", "balance_stand") else "REJECTED_ON_STAIRS: x"
    for target in ("ready", "passive", "emergency", "stand_down"):
        with pytest.raises(SdkExecutionError, match="REJECTED_ON_STAIRS"):
            await adapter.set_state(target)
        with pytest.raises(SdkExecutionError, match="REJECTED_ON_STAIRS"):
            await adapter.try_set_state(target, 1.0)


# --- restart ------------------------------------------------------------------------------------


def test_the_stairs_state_is_persisted_and_restored(tmp_path, make_config):
    config = make_config(bridge_state_dir=str(tmp_path))
    safety = SafetyManager(config)
    restored, persister = open_bridge_state(config, safety, "boot-1")
    assert persister.restored_stairs is None
    where = {"staircase_id": "sc-1", "direction": "up", "segment_index": 2, "phase": "finishing"}
    persister.set_stairs_state(where)
    persister.close()
    saved = json.loads((tmp_path / "bridge-state.json").read_text(encoding="utf-8"))
    assert saved["stairs_state"] == where
    # The next bridge finds it, and keeps it until the controller lets go.
    restored, again = open_bridge_state(config, SafetyManager(config), "boot-2")
    assert again.restored_stairs == where
    assert again.snapshot()["stairs_state"] == where
    again.set_stairs_state(None)
    assert again.snapshot()["stairs_state"] is None
    again.close()


def test_a_bad_stairs_state_is_dropped_never_making_the_file_unusable():
    assert restore_stairs_state({"stairs_state": "nonsense"})[0] is None
    assert restore_stairs_state({"stairs_state": "nonsense"})[1]
    assert restore_stairs_state({}) == (None, None)


def test_the_persister_writes_none_by_default(tmp_path):
    safety = SimpleNamespace(estop_active=False, control_owner=None)
    persister = BridgeStatePersister(safety, StateWriter(tmp_path / "s.json"), "r", "b")
    assert persister.snapshot()["stairs_state"] is None
    persister.close()


# --- the staircases file and START_MISSION ------------------------------------------------------


STAIRCASE_JSON = {"staircases": [{
    "staircase_id": "sc-1", "label": "South", "lower_floor": 0, "upper_floor": 1,
    "path": [{"kind": "flight", "start_xyz": [0, 0, 0], "end_xyz": [2.7, 0, 1.8], "width_m": 1.2},
             {"kind": "landing", "start_xyz": [2.7, 0, 1.8], "end_xyz": [2.7, 1.2, 1.8], "width_m": 1.2},
             {"kind": "flight", "start_xyz": [2.7, 1.2, 1.8], "end_xyz": [0, 1.2, 3.6], "width_m": 1.2}],
    "source": "manual",
    "entry_pose": {"x_m": -0.2, "y_m": 0.0, "yaw_rad": 0.0},
    "exit_pose": {"x_m": 10.0, "y_m": 10.0, "yaw_rad": 3.14159},
}]}


def test_the_staircases_file_is_read_and_planned_both_ways(tmp_path):
    path = tmp_path / "staircases.json"
    path.write_text(json.dumps(STAIRCASE_JSON), encoding="utf-8")
    sc = StaircaseFile(str(path)).lookup("sc-1")
    assert sc is not None and StaircaseFile(str(path)).lookup("nope") is None
    up = plan_for_staircase(SimpleNamespace(direction="up", speedRatio=30), sc)
    assert up.entry_xy == (-0.2, 0.0) and up.heading_rad == 0.0 and up.entry_in_geometry is None
    assert [k for k, _s, _e in up.path] == ["flight", "landing", "flight"]
    assert (up.start_floor, up.end_floor) == (0, 1)
    down = plan_for_staircase(SimpleNamespace(direction="down", speedRatio=30), sc)
    # Reversed, each segment's ends swapped; entered from the upper floor
    # facing back down; anchored at the top of flight 2 in the lower frame.
    assert down.path[0] == ("flight", (0.0, 1.2, 3.6), (2.7, 1.2, 1.8))
    assert down.entry_xy == (10.0, 10.0)
    assert down.entry_in_geometry[:2] == (0.0, 1.2)
    assert (down.start_floor, down.end_floor) == (1, 0)


def test_start_mission_refuses_a_staircase_this_bridge_does_not_hold(tmp_path):
    step = SimpleNamespace(kind="stairs", blockId="st", staircaseId="sc-9", zoneId=None)
    problem = _stairs_problem([step], None, lambda: None, lambda _id: None)
    assert problem.startswith("REJECTED_STAIRS_ZONE_UNKNOWN: staircase 'sc-9'")
    held = _stairs_problem([step], None, lambda: None, lambda _id: object())
    assert held is None


async def test_a_step_naming_a_staircase_walks_it_and_an_unknown_one_is_refused():
    walked = []

    class Traversal:
        def unsupported_reason(self, robot_type):
            return None

        async def traverse(self, plan):
            walked.append(plan)

    view = SimpleNamespace(battery_percent=80.0, leg_config="normal", sdk_state="walk")
    pose = SimpleNamespace(x_m=-0.2, y_m=0.0, heading_deg=0.0, quality="localized", freshness="live")
    sc = SimpleNamespace(**{k: v for k, v in STAIRCASE_JSON["staircases"][0].items()})
    sc.path = [SimpleNamespace(**seg) for seg in sc.path]
    sc.entry_pose = SimpleNamespace(**sc.entry_pose)
    sc.exit_pose = SimpleNamespace(**sc.exit_pose)
    common = dict(zone_lookup=lambda _z: None, robot=lambda: view, position=lambda: pose,
                  battery_rejection=lambda _p: None, send=None, may_continue=lambda: True,
                  traversal=Traversal(), robot_type="quad")
    step = SimpleNamespace(staircaseId="sc-1", zoneId=None, direction="up", speedRatio=30, blockId="st")
    out = await run_stairs(step, staircase_lookup=lambda i: sc if i == "sc-1" else None, **common)
    assert out.outcome == "done" and walked[0].staircase_id == "sc-1"
    missing = SimpleNamespace(staircaseId="sc-9", zoneId=None, direction="up", speedRatio=30, blockId="st")
    out = await run_stairs(missing, staircase_lookup=lambda i: None, **common)
    assert (out.outcome, out.reason) == ("refused", "staircase_unknown: sc-9")


@pytest.mark.parametrize("where,outcome,reason", [
    ("entry", "cancelled", "stopped at the entry"),
    ("landing", "failed", "stairs_interrupted"),
    ("flight", "failed", "stairs_safe_stopped"),
])
async def test_a_stopped_traversal_becomes_the_steps_outcome(where, outcome, reason):
    class Traversal:
        def unsupported_reason(self, robot_type):
            return None

        async def traverse(self, plan):
            raise StairsStopped("take_control", where)

    view = SimpleNamespace(battery_percent=80.0, leg_config="normal", sdk_state="walk")
    pose = SimpleNamespace(x_m=0.0, y_m=0.0, heading_deg=0.0, quality="localized", freshness="live")
    zone = SimpleNamespace(zone_id="s1", name="s1", stairs=SimpleNamespace(
        bottom=(0.0, 0.0), top=(3.0, 0.0), ascent_heading_rad=0.0, walk_length_m=3.0,
        lower_floor=None, upper_floor=None))
    step = SimpleNamespace(zoneId="s1", direction="up", speedRatio=30, blockId="st")
    out = await run_stairs(step, zone_lookup=lambda _z: zone, robot=lambda: view, position=lambda: pose,
                           battery_rejection=lambda _p: None, send=None, may_continue=lambda: True,
                           traversal=Traversal(), robot_type="quad")
    assert out.outcome == outcome and out.reason.startswith(reason)


# --- STAIRS_ENABLED -----------------------------------------------------------------------------


async def test_stairs_disabled_builds_nothing_and_every_flight_stays_refused(make_config):
    config = make_config()
    assert config.stairs_enabled is False
    adapter = _StubAdapter()
    built = build_stairs_controller(
        config, adapter, sender=None, safety=SimpleNamespace(estop_active=False), state_persister=None,
        publish_state=lambda: None, odometry=lambda: None, position=None, posture=lambda: "upright",
        clip_fetcher=None, switch_floor=None)
    assert built is None
    b = await bridge(make_config)      # the executor's default traversal
    started = await b.start([STAIRS])
    assert started.failure_reason.startswith("REJECTED_STAIRS_NOT_SUPPORTED:")


async def test_stairs_enabled_builds_the_controller_and_guards_the_adapter(make_config):
    config = make_config(stairs_enabled=True)
    adapter = _StubAdapter()
    persister = SimpleNamespace(set_stairs_state=lambda _s: None)
    built = build_stairs_controller(
        config, adapter, sender=None, safety=SimpleNamespace(estop_active=False), state_persister=persister,
        publish_state=lambda: None, odometry=lambda: None, position=None, posture=lambda: "upright",
        clip_fetcher=None, switch_floor=None)
    assert isinstance(built, StairsController)
    assert built.config == StairsConfig(enabled=True)
    assert adapter.state_guard == built.state_refusal
    assert built.unsupported_reason("quad") is None and built.unsupported_reason("wheel") is not None


def test_a_climb_keeps_dobots_avoidance_off_until_it_ends(make_config):
    """2026-12-11: halting the Nav2 goal ended its walk and the hold turned
    Dobot's avoidance back on, so the robot would not step at the first riser.
    The climb is a walk of its own: off at the start, given back at the end,
    and only after the goal was halted (or the halt's walk-end would win)."""
    calls = []
    nav = SimpleNamespace(halt=lambda *a: calls.append(("halt", a)))
    built = build_stairs_controller(
        make_config(stairs_enabled=True), _StubAdapter(), sender=None, safety=SimpleNamespace(estop_active=False),
        state_persister=SimpleNamespace(set_stairs_state=lambda _s: None), publish_state=lambda: None,
        odometry=lambda: None, position=None, posture=lambda: "upright", clip_fetcher=None, switch_floor=None,
        nav=nav, avoidance_walking=lambda active: calls.append(("walking", active)))
    restore = built._suspend_nav()
    assert calls == [("halt", ("canceled", "stairs")), ("walking", True)]
    restore()
    assert calls[-1] == ("walking", False)


def test_a_climb_without_an_avoidance_hold_restores_nothing(make_config):
    built = build_stairs_controller(
        make_config(stairs_enabled=True), _StubAdapter(), sender=None, safety=SimpleNamespace(estop_active=False),
        state_persister=SimpleNamespace(set_stairs_state=lambda _s: None), publish_state=lambda: None,
        odometry=lambda: None, position=None, posture=lambda: "upright", clip_fetcher=None, switch_floor=None)
    assert built._suspend_nav()() is None


def test_bad_stairs_settings_fail_the_start(make_config):
    with pytest.raises(ValueError, match="STAIRS_SPEED_RATIO"):
        make_config(stairs_speed_ratio=5)
    with pytest.raises(ValueError, match="STAIRS_YAW_SIGN"):
        make_config(stairs_yaw_sign=0.5)
    with pytest.raises(ValueError, match="STAIRS_LEVEL_PITCH_DEG"):
        make_config(stairs_level_pitch_deg=0.0)
    with pytest.raises(ValueError, match="STAIRS_CLEAR_TOP_M"):
        make_config(stairs_clear_top_m=-0.1)


def test_the_level_rule_settings_reach_the_controller(make_config):
    config = make_config(stairs_enabled=True, stairs_level_pitch_deg=5.0, stairs_level_hold_s=0.8,
                         stairs_clear_top_m=0.6)
    built = build_stairs_controller(
        config, _StubAdapter(), sender=None, safety=SimpleNamespace(estop_active=False),
        state_persister=SimpleNamespace(set_stairs_state=lambda _s: None), publish_state=lambda: None,
        odometry=lambda: None, position=None, posture=lambda: "upright", clip_fetcher=None, switch_floor=None)
    assert (built.config.level_pitch_deg, built.config.level_hold_s, built.config.clear_top_m) == (5.0, 0.8, 0.6)


async def test_a_sender_without_stairs_behaves_as_before(make_config):
    adapter = _StubAdapter(sdk_state="walk")
    sender = CommandSender(adapter, SafetyManager(make_config()), lambda _c: None, battery_percent_provider=lambda: 80.0)
    assert sender.stairs_on_flight() is False
    done = await sender.handle_command(command("ESTOP"))
    assert done.result is None and adapter.set_state_calls == ["emergency"]


# --- StairsState on /state ------------------------------------------------------------------------


def test_the_published_stairs_state_is_a_valid_stairs_state_and_a_descent_counts_down(make_config):
    import stairs_controller as sc
    from test_stairs_controller import Rig, plan

    robot_state = pytest.importorskip("shared.schemas.robot_state")
    model = getattr(robot_state, "StairsState", None)
    if model is None:
        pytest.skip("shared/ predates 0.0.45")
    rig = Rig("down")
    controller = rig.controller
    controller._engaged, controller._plan = True, plan("down")
    controller._segs = sc.segments_of(plan("down"))
    controller._phase, controller._index = "flight", 0
    state = controller.state_dict()
    assert state["segment_index"] == 2          # the top flight, counted bottom -> top
    model.model_validate(state)
    # And it rides on the StateUpdate main publishes.
    from main import _LatestState, build_state_update
    latest = _LatestState()
    latest.update("walk", "AUTO_MISSION", "walk", "quad")
    update = build_state_update(make_config(), latest, "upright", None, None, "boot", "2026-12-10T00:00:00Z",
                                stairs=state)
    assert update.stairs is not None and update.stairs.segment_index == 2


async def test_a_staircase_outside_the_limits_is_never_climbed():
    class Traversal:
        def unsupported_reason(self, robot_type):
            return None

        async def traverse(self, plan):
            raise AssertionError("never walked")

    steep = SimpleNamespace(staircase_id="sc-1", climbable_reason=lambda: "too_steep")
    step = SimpleNamespace(staircaseId="sc-1", zoneId=None, direction="up", speedRatio=30, blockId="st")
    out = await run_stairs(step, zone_lookup=lambda _z: None, robot=lambda: None, position=lambda: None,
                           battery_rejection=lambda _p: None, send=None, may_continue=lambda: True,
                           traversal=Traversal(), robot_type="quad", staircase_lookup=lambda _i: steep)
    assert (out.outcome, out.reason) == ("refused", "stairs_not_climbable: sc-1: too_steep")


# --- the real controller behind the real sender -------------------------------------------------


async def _real_controller_on_a_flight(make_config):
    from test_stairs_controller import Rig, run

    rig = Rig()
    stub = _StubAdapter(sdk_state="walk")
    safety = SafetyManager(make_config())
    sender = CommandSender(stub, safety, lambda _c: None, battery_percent_provider=lambda: 80.0)
    sender.attach_stairs(rig.controller)
    climb = asyncio.ensure_future(run(rig))
    while rig.clock.t < 6.0:
        await asyncio.sleep(0)
    assert rig.controller.on_flight
    return rig, stub, safety, sender, climb


async def test_real_controller_estop_through_the_sender_is_deferred_then_cut_on_the_landing(make_config):
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.controller._estop_active = lambda: safety.estop_active
    done = await sender.handle_command(command("ESTOP"))
    assert done.result["deferred_until_level"] is True
    assert "emergency" not in stub.set_state_calls
    with pytest.raises(StairsStopped):
        await climb
    assert rig.adapter.states[-1] == "emergency" and rig.world.x >= 2.7


async def test_real_controller_take_over_past_the_deadline_hands_over_a_robot_held_on_the_flight(make_config):
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.world.slow = 0.12
    take = asyncio.ensure_future(sender.handle_command(command("TAKE_CONTROL")))
    with pytest.raises(StairsStopped):
        await climb
    done = await take
    assert done.current_stage == "execution_completed", done.failure_reason
    assert safety.control_owner == "operator-1"
    assert rig.adapter.states == ["walk", "balance_stand"]   # held standing on the flight, never `ready`
    assert sender.stairs_on_flight()   # still pitched: no automatic lie-down


async def test_real_controller_stop_all_motion_returns_at_the_hold_and_nothing_cuts_it(make_config):
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.world.slow = 0.12
    await sender.stop_all_motion("low battery")
    assert rig.controller.engaged and sender.stairs_on_flight()
    assert rig.adapter.states == ["walk", "balance_stand"]
    rig.controller.request_stop("stop_mission")
    with pytest.raises(StairsStopped):
        await climb


async def test_an_estop_after_a_released_hold_cuts_the_persons_motions_but_not_the_motors(make_config):
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.world.slow = 0.12
    take = asyncio.ensure_future(sender.handle_command(command("TAKE_CONTROL")))
    with pytest.raises(StairsStopped):
        await climb
    await take
    assert rig.controller.left_on_flight
    before = len(stub.cancel_motions_calls)
    done = await sender.handle_command(command("ESTOP"))
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result == {"deferred_until_level": True, "deadline_s": None, "holding_on_flight": True}
    assert safety.estop_active
    assert len(stub.cancel_motions_calls) > before      # the operator's motions are cut
    assert "emergency" not in stub.set_state_calls


async def test_an_estop_during_a_hold_through_the_sender_keeps_it_standing(make_config):
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.world.slow = 0.12
    await sender.stop_all_motion("low battery")          # returns as the hold begins
    done = await sender.handle_command(command("ESTOP"))
    assert done.result["holding_on_flight"] is True
    assert "emergency" not in stub.set_state_calls and "emergency" not in rig.adapter.states
    # The latch refuses Take control; Stop mission is the release then.
    rig.controller.request_stop("stop_mission")
    with pytest.raises(StairsStopped):
        await climb


async def test_a_second_estop_through_the_sender_holds_the_robot_standing_on_the_flight(make_config):
    # Spec 2026-12-12 s1 (it cut the motors from 2026-12-10 until the fall of
    # 2026-12-11): the first E-Stop defers the cut to level ground; a SECOND
    # one while that is pending stops the walk and holds the robot standing
    # there, motors on. Never `emergency` on a flight.
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.controller._estop_active = lambda: safety.estop_active
    first = await sender.handle_command(command("ESTOP"))
    assert first.result["deferred_until_level"] is True
    assert rig.controller.estop_deferred and rig.controller.state_dict()["estop_deferred"] is True
    for _ in range(2):
        await rig.controller._sleep(0.5)
    assert "emergency" not in rig.adapter.states and "emergency" not in stub.set_state_calls
    # QoS 1 may deliver the same press twice: that is not the second press.
    again = await sender.handle_command(command("ESTOP"))
    assert again.result["deferred_until_level"] is True and "emergency" not in rig.adapter.states
    assert rig.world.x < 2.7                     # still on flight 1 when it is pressed
    second = await sender.handle_command(Command(command_id="ESTOP-2", robot_id="robot-dev-01", type="ESTOP",
                                                 label="ESTOP", initiated_by="operator-1"))
    assert second.current_stage == "execution_completed", second.failure_reason
    assert second.result == {"held_on_flight": True}
    assert safety.estop_active                   # the latch stays
    # Stopped and stood on the flight: no `emergency`, no `ready`, motors on.
    assert rig.adapter.states == ["walk", "balance_stand"]
    assert rig.world.v == (0.0, 0.0, 0.0)
    streams = len(rig.adapter.streams)
    for _ in range(40):
        await rig.controller._sleep(1.0)
    assert len(rig.adapter.streams) == streams and rig.adapter.states == ["walk", "balance_stand"]
    assert "emergency" not in stub.set_state_calls
    assert rig.controller.state_dict()["phase"] == "safe_stopped"
    assert rig.controller.state_dict()["finishing_reason"].startswith("estop_hold")
    assert any(k == "stairs_help" for _t, k, _i in rig.voice.said)
    # Still on the flight: the guard stays up.
    assert rig.controller.state_refusal("passive") and rig.controller.state_refusal("ready")
    # A third press sends nothing either.
    third = await sender.handle_command(Command(command_id="ESTOP-3", robot_id="robot-dev-01", type="ESTOP",
                                                label="ESTOP", initiated_by="operator-1"))
    assert third.current_stage == "execution_completed", third.failure_reason
    assert third.result.get("holding_on_flight") is True
    assert "emergency" not in stub.set_state_calls and "emergency" not in rig.adapter.states
    rig.controller.request_stop("stop_mission")
    with pytest.raises(StairsStopped) as stopped:
        await climb
    assert stopped.value.where == "flight" and "estop_hold" in stopped.value.detail


async def test_the_time_cap_does_not_silence_the_call(make_config):
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.world.slow = 0.12
    await sender.stop_all_motion("time limit")
    for _ in range(80):
        await rig.controller._sleep(1.0)
    assert rig.controller.engaged
    helps = [k for _t, k, _i in rig.voice.said if k == "stairs_help"]
    assert len(helps) >= 2
    rig.controller.request_stop("stop_mission")
    with pytest.raises(StairsStopped):
        await climb


# --- the backend's contract: START_MISSION carries the staircases; where a leg ends ---------------


async def _staircase_bridge(make_config, x, y, heading_deg, direction):
    from test_stairs_missions import FakeTraversal

    traversal = FakeTraversal()
    b = await bridge(make_config, traversal)
    b.host._staircase_lookup = b.rig.sender.lookup_staircase
    b.rig.position.x_m, b.rig.position.y_m = x, y
    original = b.rig.position.get_position
    b.rig.position.get_position = lambda: original().model_copy(update={"heading_deg": heading_deg})
    step = {"kind": "stairs", "blockId": "st", "label": "Stairs", "staircaseId": "sc-1", "direction": direction}
    command_ = Command(command_id="start-sc", robot_id="robot-dev-01", type="START_MISSION", label="start",
                       initiated_by="operator-1",
                       params={"run_id": RUN, "steps": [step], "max_duration_s": None,
                               "staircases": STAIRCASE_JSON["staircases"], "building_hash": "bh-1"})
    started = await b.rig.sender.handle_command(command_)
    await settle()
    return b, traversal, started


async def test_an_ascent_starts_where_the_route_leg_ends_at_entry_pose_facing_its_yaw(make_config):
    b, traversal, started = await _staircase_bridge(make_config, -0.2, 0.0, 0.0, "up")
    assert started.current_stage == "execution_completed", started.failure_reason
    assert await b.ended() == ("completed", None)
    assert [(p.staircase_id, p.direction) for p in traversal.walked] == [("sc-1", "up")]
    assert b.rig.sender.run_building_hash == "bh-1"


async def test_a_descent_starts_at_exit_pose_facing_down_the_stairs(make_config):
    # exit_pose (10, 10, ~pi): the leg ends there facing yaw + pi, i.e. ~0 rad.
    b, traversal, started = await _staircase_bridge(make_config, 10.0, 10.0, 0.0, "down")
    assert started.current_stage == "execution_completed", started.failure_reason
    assert await b.ended() == ("completed", None)
    [plan] = traversal.walked
    assert plan.direction == "down" and plan.entry_xy == (10.0, 10.0)
    assert abs(math.remainder(plan.heading_rad - (3.14159 + math.pi), 2 * math.pi)) < 1e-6
    # Walked top -> bottom: flight 2 first, from its top.
    assert plan.path[0] == ("flight", (0.0, 1.2, 3.6), (2.7, 1.2, 1.8))


async def test_a_descent_facing_exit_pose_s_own_yaw_is_not_at_the_entry(make_config):
    b, traversal, started = await _staircase_bridge(make_config, 10.0, 10.0, 180.0, "down")
    assert await b.ended() == ("failed", "notAtStairsEntry")
    assert traversal.walked == []


async def test_a_staircase_neither_carried_nor_held_is_refused_and_a_bad_one_refuses_the_start(make_config):
    b, traversal, started = await _staircase_bridge(make_config, -0.2, 0.0, 0.0, "up")
    await b.ended()
    assert b.rig.sender.lookup_staircase("sc-9") is None
    bad = Command(command_id="start-bad", robot_id="robot-dev-01", type="START_MISSION", label="start",
                  initiated_by="operator-1",
                  params={"run_id": "r2", "steps": [], "staircases": [{"staircase_id": "x"}]})
    refused = await b.rig.sender.handle_command(bad)
    assert refused.failure_reason.startswith("REJECTED_INVALID_PROGRAM: staircases[0]"), refused.failure_reason


class _RecordingDrive:
    """The sender's DRIVE channel: counts its stops."""

    def __init__(self):
        self.stops = 0

    async def stop(self):
        self.stops += 1


async def test_a_deferred_estop_leaves_the_bridge_drive_to_the_climb_and_a_level_one_stops_it(make_config):
    # Since 2026-12-12 the climb drives through the bridge's own drive channel
    # (stairs_drive.py): the first E-Stop on a flight must not stop it there.
    rig, stub, safety, sender, climb = await _real_controller_on_a_flight(make_config)
    rig.controller._estop_active = lambda: safety.estop_active
    drive = _RecordingDrive()
    sender._velocity_driver = drive
    done = await sender.handle_command(command("ESTOP"))
    assert done.result["deferred_until_level"] is True
    assert drive.stops == 0
    with pytest.raises(StairsStopped):
        await climb
    assert rig.adapter.states[-1] == "emergency"            # on level ground, by the controller
    # On level ground (no staircase engaged) an E-Stop stops the drive as always.
    again = await sender.handle_command(Command(command_id="ESTOP-L", robot_id="robot-dev-01", type="ESTOP",
                                                label="ESTOP", initiated_by="operator-1"))
    assert again.current_stage == "execution_completed", again.failure_reason
    assert drive.stops >= 1


async def test_the_wired_controller_drives_through_the_bridge_drive_channel(make_config):
    from stairs_drive import ChannelStairsDrive

    channel = SimpleNamespace(mode="joy", channel=None, joy=None)
    built = build_stairs_controller(
        make_config(stairs_enabled=True), _StubAdapter(), sender=None, safety=SimpleNamespace(estop_active=False),
        state_persister=SimpleNamespace(set_stairs_state=lambda _s: None), publish_state=lambda: None,
        odometry=lambda: None, position=None, posture=lambda: "upright", clip_fetcher=None, switch_floor=None,
        drive=channel, sdk_state=lambda: "walk", robot_type=lambda: "quad")
    assert isinstance(built._driver, ChannelStairsDrive) and built._driver._drive is channel


def test_the_imu_attitude_rate_is_measured_from_every_sample():
    from stairs_wiring import IMU_RATE_LOG_S, LatestImu

    now = {"t": 0.0}
    imu = LatestImu(lambda: now["t"])
    sample = SimpleNamespace(rpy=(0.0, 0.1, 0.0))
    for k in range(int(IMU_RATE_LOG_S * 200) + 1):    # 200 Hz, the raw DDS rate
        now["t"] = k / 200.0
        imu.update(sample)
    assert imu.rate_hz == pytest.approx(200.0, rel=0.01)
    assert imu.pitch() == pytest.approx(0.1)
