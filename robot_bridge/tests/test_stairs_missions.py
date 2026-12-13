"""Stairs steps on the real command path, on fakes (schema 0.0.21).

Real CommandSender, SafetyManager, MissionExecutor and BridgeExecutorHost, as
in test_route_missions; the zones are a loaded NavZoneGate with one flight of
stairs. What this proves that test_stairs_step cannot: that START_MISSION
refuses a Stairs program before anything moves, that the step reads the flight
from the bridge's own zones, and that the leg switch goes through the
mission's own gate as a CHANGE_MODE.
"""
import asyncio

import pytest

from mission_executor import BridgeExecutorHost, MissionExecutor
from nav_zones import NavZoneGate, StairsLandings, Zone, ZoneSet
from program_runner import RobotView
from run_reporter import RunReporter
from shared.schemas.commands import Command
from test_command_sender import NAV_MAP, nav_rig

RUN = "r1"
FLIGHT = Zone(zone_id="s1", kind="stairs", label="Main stairs",
              polygon=((1.0, -0.6), (3.0, -0.6), (3.0, 0.6), (1.0, 0.6)),
              stairs=StairsLandings(bottom=(0.0, 0.0), top=(4.0, 0.0), length_m=None,
                                    lower_floor=None, upper_floor=None))
STAIRS = {"kind": "stairs", "blockId": "st", "label": "Up the stairs", "zoneId": "s1", "direction": "up"}


class FakeTraversal:
    def __init__(self):
        self.walked = []

    def unsupported_reason(self, robot_type):
        return None

    async def traverse(self, plan):
        self.walked.append(plan)


async def settle(n: int = 60) -> None:
    for _ in range(n):
        await asyncio.sleep(0)


class StairsBridge:
    def __init__(self, rig, traversal=None):
        self.rig = rig
        self.events = []
        self.view = dict(leg_config="normal", battery_percent=80.0)
        rig.position.x_m, rig.position.y_m = 0.0, 0.0   # on the bottom landing, facing +x

        def robot_view():
            return RobotView(sdk_connected=True, abstract_state="STAND", sdk_state="balance_stand",
                             posture="upright", obstacle_avoidance=False, state_age_s=0.0, **self.view)

        self.host = BridgeExecutorHost(rig.sender, rig.safety, robot_view, rig.adapter,
                                       robot_id="robot-dev-01", nav=rig.nav, position=rig.position,
                                       zone_gate=rig.zone_gate, stairs_traversal=traversal)
        self.executor = MissionExecutor(
            self.host,
            lambda run_id: RunReporter(run_id, self.events.append, lambda rid, evs: None,
                                       lambda: "2026-11-12T00:00:00Z"),
            on_change=lambda: None,
        )
        rig.sender.attach_mission_executor(self.executor)

    async def start(self, steps):
        command = Command(command_id="start-1", robot_id="robot-dev-01", type="START_MISSION",
                          label="start", initiated_by="operator-1",
                          params={"run_id": RUN, "steps": steps, "max_duration_s": None})
        done = await self.rig.sender.handle_command(command)
        await settle()
        return done

    async def ended(self, timeout=3.0):
        deadline = asyncio.get_running_loop().time() + timeout
        while True:
            ends = [e for e in self.events if e.kind == "run_ended"]
            if ends:
                return ends[0].result, ends[0].reason
            assert asyncio.get_running_loop().time() < deadline, [e.kind for e in self.events]
            await asyncio.sleep(0.001)

    def step_reasons(self):
        return [(e.kind, e.reason) for e in self.events if e.block_id == "st"]


def _gate(*zones):
    return NavZoneGate(ZoneSet(map_id=NAV_MAP, no_go=(), geofences=(), stairs=tuple(zones)), 0.4)


async def bridge(make_config, traversal=None, zones=(FLIGHT,)):
    rig = await nav_rig(make_config, zone_gate=_gate(*zones))
    return StairsBridge(rig, traversal)


# --- refused before anything moves -----------------------------------------------------


async def test_start_refuses_a_stairs_program_because_the_sdk_cannot_climb(make_config):
    b = await bridge(make_config)
    started = await b.start([STAIRS])
    assert started.failure_reason.startswith("REJECTED_STAIRS_NOT_SUPPORTED:"), started.failure_reason
    assert "stairs_not_supported_by_sdk" in started.failure_reason
    assert b.executor.active_run is None and b.rig.safety.control_owner is None
    assert not b.rig.adapter.change_mode_called


@pytest.mark.parametrize("zones", [(), (Zone(zone_id="s1", kind="no_go", label="x", polygon=FLIGHT.polygon),)])
async def test_start_refuses_a_flight_this_bridge_has_no_stairs_zone_for(make_config, zones):
    b = await bridge(make_config, FakeTraversal(), zones=zones)
    started = await b.start([{"kind": "repeat", "blockId": "r", "label": "r", "times": 1, "body": [STAIRS]}])
    assert started.failure_reason.startswith("REJECTED_STAIRS_ZONE_UNKNOWN: 's1' (block st)")
    assert b.executor.active_run is None


async def test_a_goal_on_the_stairs_is_refused_with_its_own_code(make_config):
    b = await bridge(make_config)
    cmd = await b.rig.goto(accept=False, x_m=2.0, y_m=0.0)
    assert cmd.failure_reason == "REJECTED_NAV_GOAL_IN_STAIRS_ZONE: Main stairs"
    assert b.rig.goals() == []


# --- on a bridge that could climb (a fake traversal) ------------------------------------


async def test_a_flight_with_normal_legs_is_walked_without_a_switch(make_config):
    traversal = FakeTraversal()
    b = await bridge(make_config, traversal)
    started = await b.start([STAIRS])
    assert started.current_stage == "execution_completed", started.failure_reason
    assert await b.ended() == ("completed", None)
    assert [(p.zone_id, p.direction, p.entry_xy) for p in traversal.walked] == [("s1", "up", (0.0, 0.0))]
    assert not b.rig.adapter.change_mode_called


async def test_x_legs_switch_through_the_missions_own_gate_then_climb(make_config):
    traversal = FakeTraversal()
    b = await bridge(make_config, traversal)
    b.view["leg_config"] = "x"
    switches = []
    original = b.rig.adapter.change_mode

    async def change_mode():
        switches.append(b.rig.safety.control_owner)
        await original()
        b.view["leg_config"] = "normal"    # the detector confirms it

    b.rig.adapter.change_mode = change_mode
    await b.start([STAIRS])
    assert await b.ended() == ("completed", None)
    assert switches == [f"mission:{RUN}"]   # once, as the mission
    assert len(traversal.walked) == 1


async def test_unknown_legs_fail_the_run_and_are_never_toggled(make_config):
    traversal = FakeTraversal()
    b = await bridge(make_config, traversal)
    b.view["leg_config"] = "unknown"
    await b.start([STAIRS])
    assert await b.ended() == ("failed", "legConfigUnknown")
    assert ("step_failed", "leg_config_unknown") in b.step_reasons()
    assert not b.rig.adapter.change_mode_called and traversal.walked == []


async def test_low_battery_at_the_step_aborts_like_any_new_work(make_config):
    traversal = FakeTraversal()
    b = await bridge(make_config, traversal)
    b.view["battery_percent"] = 10.0
    await b.start([STAIRS])
    assert await b.ended() == ("aborted", "lowBattery")
    assert traversal.walked == []


async def test_off_the_landing_the_step_is_refused(make_config):
    traversal = FakeTraversal()
    b = await bridge(make_config, traversal)
    b.rig.position.x_m = -1.0
    await b.start([STAIRS])
    assert await b.ended() == ("failed", "notAtStairsEntry")
    assert traversal.walked == []


async def test_an_estop_during_a_stairs_step_leaves_its_goals_dispatchable_and_stop_mission_reaches_the_walk(make_config):
    """The real executor's gate (for stairs_nav2's finishing goals, 2026-12-12):
    an E-Stop while a Stairs step is in flight neither pauses nor stops the
    run, so the walk's own NAV_GOTOs (sent as mission:<run>) still pass
    step_may_dispatch; a real STOP_MISSION then stops the gate and calls the
    host's stop_motion("Stop mission"), the call that reaches the walk's
    request_stop("stop_mission")."""
    on_flight = asyncio.Event()

    class Blocking(FakeTraversal):
        async def traverse(self, plan):
            self.walked.append(plan)
            on_flight.set()
            await asyncio.Event().wait()

    b = await bridge(make_config, Blocking())
    stops = []
    original = b.host.stop_motion

    async def stop_motion(reason):
        stops.append(reason)
        await original(reason)

    b.host.stop_motion = stop_motion
    started = await b.start([STAIRS])
    assert started.current_stage == "execution_completed", started.failure_reason
    await asyncio.wait_for(on_flight.wait(), 3)
    owner = b.rig.safety.control_owner
    assert owner == f"mission:{RUN}"

    b.executor.pause_for_estop()          # what the sender's ESTOP path calls
    b.rig.safety.trigger_estop()
    assert b.executor.step_may_dispatch(owner)
    assert b.executor.active_run.status == "running"

    stop = await b.rig.sender.handle_command(Command(
        command_id="stop-1", robot_id="robot-dev-01", type="STOP_MISSION", label="stop",
        initiated_by="operator-1", params={"run_id": RUN}))
    assert stop.current_stage == "execution_completed", stop.failure_reason
    assert "Stop mission" in stops
    assert not b.executor.step_may_dispatch(owner)
