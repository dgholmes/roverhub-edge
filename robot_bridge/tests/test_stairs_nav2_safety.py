"""The Nav2 stairs walk's safety on a flight (spec 2026-12-12 sections 1 and 3), on fakes:
the level check after a flight, the deferred E-Stop behind the real CommandSender and
SafetyManager, the second press's hold, and the narrow latch exemption.

The walk runs on a manual clock: each goal takes WALK_S of ticks, the robot's
odometry follows the goal it is walking, and the pitch is the test's.
"""
import asyncio
import dataclasses
import math
from types import SimpleNamespace

import pytest

from command_sender import CommandSender
from program_runner import LegResult
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from stairs_level import Odometry
from stairs_nav2 import Nav2StairsTraversal, _roles
from stairs_step import StairsPlan, StairsStopped
from test_command_sender import _StubAdapter

DEG = math.pi / 180.0
OWNER = "mission:run-1"
PATH = (
    ("flight", (0.0, 0.0, 0.0), (2.5, 0.0, 1.5)),
    ("landing", (2.5, 0.0, 1.5), (2.5, 1.0, 1.5)),
    ("flight", (2.5, 1.0, 1.5), (0.5, 1.0, 3.0)),
)


def plan_up():
    # One floor (no switch): the walk ends past the top.
    return StairsPlan(zone_id="sc1", zone_name="Main stairs", direction="up", entry_xy=(-0.55, 0.0),
                      heading_rad=0.0, length_m=5.5, speed_ratio=30, lower_floor=0, upper_floor=0, path=PATH,
                      staircase_id="sc1", exit_pose=None, segment_meta=((None, None), (2.0, None), (None, None)))


class World:
    """A manual clock and the robot's odometry. `pitch_deg(x, y, goal)` is the test's."""

    WALK_S = 3.0

    def __init__(self):
        self.t = 0.0
        self.x, self.y = -0.55, 0.0
        self.pitch_fn = lambda w: 25.0 if w.goal is not None and w.goal.kind == "flight" else 0.0
        self.goal = None
        self.frozen = False      # a stuck robot: no motion
        self.paused = False      # time stands still (the test is acting)

    def clock(self):
        return self.t

    async def sleep(self, dt):
        if not self.paused:
            self.t += dt
        await asyncio.sleep(0)

    def odometry(self):
        return Odometry(x=self.x, y=self.y, z=0.0, pitch=self.pitch_fn(self) * DEG, yaw=0.0, age_s=0.05)

    def position(self):
        return SimpleNamespace(x_m=self.x, y_m=self.y, heading_deg=0.0, quality="localized", freshness="live")


class Walker:
    """The host's leg path: walks to each goal over WALK_S of ticks, unless
    the nav goal is stopped (FakeNav.stop) meanwhile."""

    def __init__(self, world, nav):
        self.world = world
        self.nav = nav
        self.goals = []
        self.on_goal = None      # called with (index, goal) as each starts
        self.dwell_s = 0.0       # stands at the goal's point this long before Nav2 says done

    async def __call__(self, goal):
        w = self.world
        self.goals.append(goal)
        w.goal = goal
        stops = self.nav.stops_count()
        if self.on_goal is not None:
            self.on_goal(len(self.goals) - 1, goal)
        x0, y0 = w.x, w.y
        steps = int(World.WALK_S / 0.1)
        k = 0
        while k < steps:
            await w.sleep(0.1)
            if self.nav.stops_count() != stops:
                return LegResult("failed", "canceled", w.position())
            if w.paused:
                continue
            k += 1
            if not w.frozen:
                w.x = x0 + (goal.x - x0) * k / steps
                w.y = y0 + (goal.y - y0) * k / steps
        dwell = 0.0
        while dwell < self.dwell_s - 1e-9:
            await w.sleep(0.1)
            if self.nav.stops_count() != stops:
                return LegResult("failed", "canceled", w.position())
            if not w.paused:
                dwell += 0.1
        return LegResult("arrived", None, w.position())


class FakeNav:
    """NavGoalController's surface the walk and the sender use, recorded."""

    def __init__(self):
        self.calls = []
        self._supervisor = SimpleNamespace(flight_lock=None, walk_gate=None)
        self.locks = []
        self.stuck_policy_override = None
        self.active = False

    def stops_count(self):
        return sum(1 for c in self.calls if c[0] in ("stop", "halt"))

    def halt(self, state, reason, *, cancel=True):
        self.calls.append(("halt", reason, cancel))

        async def tail():
            return None
        return asyncio.ensure_future(tail())

    async def stop(self, state, reason):
        self.calls.append(("stop", reason))

    async def cancel_nav2_goal(self):
        self.calls.append(("cancel_nav2_goal",))


class Drive:
    def __init__(self):
        self.stops = 0

    async def stop(self):
        self.stops += 1


class Voice:
    def __init__(self):
        self.said = []

    async def say(self, key, ignore_estop=False):
        self.said.append(key)
        return True


class Rig:
    def __init__(self, make_config, odometry=True, zone=None):
        self.world = World()
        self.nav = FakeNav()
        self.walker = Walker(self.world, self.nav)
        self.adapter = _StubAdapter(sdk_state="walk")
        self.safety = SafetyManager(make_config())
        self.safety.acquire_control(OWNER)
        self.drive = Drive()
        self.voice = Voice()
        self.sender = CommandSender(self.adapter, self.safety, lambda _c: None, battery_percent_provider=lambda: 80.0,
                                    nav=self.nav, velocity_driver=self.drive)
        self.t = Nav2StairsTraversal(
            position=self.world.position, active_floor=lambda: 0, zone_check=zone, nav=self.nav,
            clear_m=0.4, speed_mps=0.2, safety=self.safety,
            odometry=self.world.odometry if odometry else None, set_state=self.adapter.set_state,
            voice=self.voice, clock=self.world.clock, sleep=self.world.sleep)
        self.adapter.state_guard = self.t.state_refusal
        self.sender.attach_stairs(self.t)
        self.stopped = {"v": False}

    def may_continue(self):
        return not self.stopped["v"] and not self.safety.estop_active

    def walk(self):
        return asyncio.ensure_future(self.t.traverse(plan_up(), walk=self.walker, may_continue=self.may_continue))

    async def until(self, predicate, limit=2000):
        for _ in range(limit):
            if predicate():
                return
            await asyncio.sleep(0)
        raise AssertionError("never happened")


def estop(cid="ESTOP-1"):
    return Command(command_id=cid, robot_id="robot-dev-01", type="ESTOP", label="ESTOP", initiated_by="operator-1")


def kinds(rig):
    return [c[0] for c in rig.nav.calls]


# --- the goals' roles ----------------------------------------------------------------------------


def test_every_goal_off_a_flight_is_a_step_off_and_turns_come_after_it():
    from stairs_nav2 import centreline_goals
    goals = centreline_goals(plan_up(), 1.0, 0.4)
    assert list(zip([g.kind for g in goals], _roles(goals), strict=True)) == [
        ("align", "level"), ("flight", "flight"), ("flight", "flight"), ("flight", "flight"),
        ("landing", "step_off"), ("landing", "level"),
        ("flight", "flight"), ("flight", "flight"), ("clear", "step_off")]


# --- the level check ---------------------------------------------------------------------------


async def test_a_full_walk_passes_the_level_check_after_each_flight(make_config):
    rig = Rig(make_config)
    await asyncio.wait_for(rig.walk(), 10)
    assert [g.kind for g in rig.walker.goals][-1] == "clear"
    assert not any("+" in g.label for g in rig.walker.goals)          # no extension needed
    # Every goal in RL (stairs are always RL); the one switch is the exit into
    # the level gait (walk) on the level ground past the staircase.
    assert {g.gait for g in rig.walker.goals} == {"rl"}
    assert rig.adapter.set_state_calls == ["walk"]
    # The flight lock was on for the flight goals and off at the end.
    assert rig.nav._supervisor.flight_lock is None


async def test_not_level_at_the_step_off_walks_on_straight_then_counts_level(make_config):
    rig = Rig(make_config)

    def pitch(w):
        g = w.goal
        if g is None:
            return 0.0
        if g.kind == "flight":
            return 25.0
        if g.label == "Stairs: onto landing 2":
            return 12.0          # the hind legs still on the last step
        return 0.0
    rig.world.pitch_fn = pitch
    await asyncio.wait_for(rig.walk(), 10)
    labels = [g.label for g in rig.walker.goals]
    i = labels.index("Stairs: onto landing 2")
    assert labels[i + 1] == "Stairs: onto landing 2 (+0.15 m, to level ground)"
    assert labels[i + 2] == "Stairs: line up on flight 2"            # the turn only after level
    # Straight on, from where it stands: the step plus Nav2's own goal tolerance.
    ext = rig.walker.goals[i + 1]
    assert ext.yaw == rig.walker.goals[i].yaw and ext.x == pytest.approx(rig.walker.goals[i].x + 0.15 + 0.25)


async def test_never_level_after_the_extensions_holds_standing_on_the_flight(make_config):
    rig = Rig(make_config)

    def pitch(w):
        g = w.goal
        return 25.0 if g is not None and g.kind == "flight" else (12.0 if g is not None and g.kind == "landing"
                                                                   else 0.0)
    rig.world.pitch_fn = pitch
    walk = rig.walk()
    await rig.until(lambda: rig.t.state_dict() is not None and rig.t.state_dict()["phase"] == "safe_stopped")
    labels = [g.label for g in rig.walker.goals]
    assert labels[-2:] == ["Stairs: onto landing 2 (+0.15 m, to level ground)",
                           "Stairs: onto landing 2 (+0.30 m, to level ground)"]
    assert "Stairs: line up on flight 2" not in labels                # never turns on the flight
    assert rig.adapter.set_state_calls == ["balance_stand"]           # stood, motors on
    assert rig.t.on_flight and rig.t.state_refusal("ready") and rig.t.state_refusal("passive")
    await rig.until(lambda: "stairs_help" in rig.voice.said)
    rig.t.request_stop("take_control")
    with pytest.raises(StairsStopped) as stopped:
        await asyncio.wait_for(walk, 10)
    assert stopped.value.where == "flight" and "not level" in stopped.value.detail
    assert rig.t.on_flight                                            # left standing on it


async def test_an_extension_the_zones_refuse_is_not_walked(make_config):
    def zone(x, y, floor=None):
        return "no_go" if x > 3.2 else None
    rig = Rig(make_config, zone=zone)
    rig.world.pitch_fn = lambda w: 25.0 if w.goal is not None and w.goal.kind in ("flight", "landing") else 0.0
    walk = rig.walk()
    await rig.until(lambda: rig.t.state_dict() is not None and rig.t.state_dict()["phase"] == "safe_stopped")
    assert not any("+" in g.label for g in rig.walker.goals)
    rig.t.request_stop("stop_mission")
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)


async def test_without_an_attitude_source_arrival_counts_as_before(make_config):
    rig = Rig(make_config, odometry=False)
    rig.world.pitch_fn = lambda w: 25.0
    await asyncio.wait_for(rig.walk(), 10)
    assert [g.kind for g in rig.walker.goals][-1] == "clear"


async def test_dwelling_at_each_goal_is_not_stuck_and_no_watchdog_fires(make_config):
    # A heading goal never settles: Nav2 may stand at its point for seconds.
    rig = Rig(make_config)
    rig.walker.dwell_s = 5.0
    await asyncio.wait_for(rig.walk(), 10)
    assert [g.kind for g in rig.walker.goals][-1] == "clear"
    assert rig.adapter.set_state_calls == ["walk"]   # only the exit into the level gait


async def test_stuck_on_a_flight_stops_and_holds(make_config):
    rig = Rig(make_config)

    def jam(i, goal):
        if goal.kind == "flight" and i == 2:
            rig.world.frozen = True
    rig.walker.on_goal = jam
    walk = rig.walk()
    await rig.until(lambda: rig.t.state_dict() is not None and rig.t.state_dict()["phase"] == "safe_stopped")
    assert rig.t.state_dict()["finishing_reason"].startswith("stuck")
    assert rig.adapter.set_state_calls == ["balance_stand"]
    rig.t.request_stop("take_control")
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)


# --- the deferred E-Stop through the real sender -------------------------------------------------


async def _on_flight_one(rig):
    """Walking flight 1's first goal; time stands still until resume()."""
    walk = rig.walk()
    await rig.until(lambda: len(rig.walker.goals) >= 2 and rig.t.on_flight)
    rig.world.paused = True
    return walk


async def test_estop_on_a_flight_stops_nothing_until_level_ground_then_emergency(make_config):
    rig = Rig(make_config)
    walk = await _on_flight_one(rig)
    before = list(rig.nav.calls)
    done = await rig.sender.handle_command(estop())
    assert done.current_stage == "execution_completed", done.failure_reason
    assert done.result["deferred_until_level"] is True
    assert rig.safety.estop_active and rig.safety.stairs_finish_owner == OWNER
    # Nothing halted, no drive stop, no Nav2 cancel, no `emergency` on the flight.
    assert rig.nav.calls == before
    assert rig.drive.stops == 0
    assert "emergency" not in rig.adapter.set_state_calls
    assert rig.t.state_dict()["phase"] == "finishing" and rig.t.state_dict()["estop_deferred"] is True
    rig.world.paused = False
    with pytest.raises(StairsStopped) as stopped:
        await asyncio.wait_for(walk, 10)
    assert stopped.value.trigger == "estop" and stopped.value.where == "landing"
    # Walked straight on to the step-off goal, never the turn.
    labels = [g.label for g in rig.walker.goals]
    assert labels[-1] == "Stairs: onto landing 2" and "Stairs: line up on flight 2" not in labels
    # The finishing goals carried admitted command ids.
    assert all(g.command_id for g in rig.walker.goals[2:])
    # On level ground: stop, then `emergency`, then the Nav2 cancel.
    assert rig.adapter.set_state_calls == ["emergency"]
    assert ("stop", "estop") in rig.nav.calls and rig.nav.calls[-1] == ("cancel_nav2_goal",)
    assert rig.safety.stairs_finish_owner is None


async def test_estop_on_level_ground_takes_the_ordinary_path(make_config):
    rig = Rig(make_config)
    walk = rig.walk()
    await rig.until(lambda: len(rig.walker.goals) == 1)      # the align goal, level ground
    done = await rig.sender.handle_command(estop())
    assert "deferred_until_level" not in (done.result or {})
    assert [c for c in rig.nav.calls if c[0] == "halt"]           # halted as before
    assert ("cancel_nav2_goal",) in rig.nav.calls
    assert rig.drive.stops >= 1
    assert rig.adapter.set_state_calls[-1] == "emergency"
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)


async def test_a_second_estop_on_the_flight_holds_standing_and_never_cuts(make_config):
    rig = Rig(make_config)
    walk = await _on_flight_one(rig)
    await rig.sender.handle_command(estop())
    second = await rig.sender.handle_command(estop("ESTOP-2"))
    assert second.current_stage == "execution_completed", second.failure_reason
    assert second.result == {"held_on_flight": True}
    assert rig.safety.estop_active and rig.safety.stairs_finish_owner is None
    await rig.until(lambda: "stairs_help" in rig.voice.said)
    assert "emergency" not in rig.adapter.set_state_calls and "ready" not in rig.adapter.set_state_calls
    assert rig.adapter.set_state_calls == ["balance_stand"]
    assert rig.t.state_dict()["phase"] == "safe_stopped"
    third = await rig.sender.handle_command(estop("ESTOP-3"))
    assert third.result.get("holding_on_flight") is True
    assert "emergency" not in rig.adapter.set_state_calls
    rig.world.paused = False
    rig.t.request_stop("stop_mission")
    with pytest.raises(StairsStopped) as stopped:
        await asyncio.wait_for(walk, 10)
    assert stopped.value.where == "flight" and "estop_hold" in stopped.value.detail
    assert rig.t.on_flight


async def test_release_during_the_finish_sends_no_emergency_at_arrival(make_config):
    rig = Rig(make_config)
    walk = await _on_flight_one(rig)
    await rig.sender.handle_command(estop())
    # What RESET_ESTOP does to the latch. (Sent through the sender it is
    # refused here: an operator's REJECTED_NOT_CONTROL_OWNER while the mission
    # holds control, the mission's own REJECTED_NOT_ALLOWED_IN_MISSION --
    # reported, not changed by this branch.)
    rig.safety.clear_estop()
    rig.t.publish_state()
    assert rig.safety.stairs_finish_owner is None
    rig.world.paused = False
    with pytest.raises(StairsStopped) as stopped:
        await asyncio.wait_for(walk, 10)
    assert "released before arrival" in stopped.value.detail
    assert "emergency" not in rig.adapter.set_state_calls


async def test_the_finish_past_its_deadline_holds_standing(make_config):
    rig = Rig(make_config)
    walk = await _on_flight_one(rig)
    await rig.sender.handle_command(estop())
    rig.world.frozen = True        # it cannot get anywhere
    rig.t._finish_deadline = rig.world.t + 1.0
    rig.world.paused = False
    await rig.until(lambda: rig.t.state_dict() is not None and rig.t.state_dict()["phase"] == "safe_stopped")
    assert rig.adapter.set_state_calls == ["balance_stand"]
    assert rig.safety.estop_active and rig.safety.stairs_finish_owner is None
    rig.t.request_stop("take_control")
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)
    assert "emergency" not in rig.adapter.set_state_calls


async def test_stop_all_motion_during_the_finish_waits_for_level_ground(make_config):
    rig = Rig(make_config)
    walk = await _on_flight_one(rig)
    await rig.sender.handle_command(estop())
    rig.world.paused = False
    await rig.sender.stop_all_motion("low battery")
    assert not rig.t.engaged and rig.adapter.set_state_calls == ["emergency"]
    with pytest.raises(StairsStopped):
        await asyncio.wait_for(walk, 10)


# --- the narrow exemption --------------------------------------------------------------------------


def test_the_latch_admits_only_the_finishing_walks_own_goal(make_config):
    safety = SafetyManager(make_config())
    safety.acquire_control(OWNER)

    def check(kind, cid, by=OWNER):
        return safety.check(kind, True, 80.0, robot_type="quad", initiated_by=by, sdk_state="walk",
                            params={"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0, "map_id": "m", "floor_id": "0"},
                            command_id=cid)
    safety.begin_stairs_finish(OWNER)          # not latched: nothing registered
    assert safety.stairs_finish_owner is None
    safety.trigger_estop()
    safety.begin_stairs_finish(OWNER)
    safety.admit_stairs_finish_goal("g-1")
    assert check("NAV_GOTO", "g-1").rejection_code != "REJECTED_ESTOP"
    assert check("NAV_GOTO", "g-2").rejection_code == "REJECTED_ESTOP"
    assert check("NAV_GOTO", "g-1", by="operator-1").rejection_code == "REJECTED_ESTOP"
    assert check("DRIVE", "g-1", by="operator-1").rejection_code == "REJECTED_ESTOP"
    assert check("TAKE_CONTROL", "g-1", by="operator-1").rejection_code == "REJECTED_ESTOP"
    safety.clear_estop()                       # Release: nothing owed
    assert safety.stairs_finish_owner is None
    safety.trigger_estop()
    assert check("NAV_GOTO", "g-1").rejection_code == "REJECTED_ESTOP"
    safety.begin_stairs_finish(OWNER)
    safety.restore(True, OWNER)                # never restored after a restart
    assert safety.stairs_finish_owner is None


async def test_under_the_latch_the_admitted_finishing_goal_reaches_nav2_through_the_real_sender(make_config):
    """End to end on the real sender, NavGoalController and supervisor (the
    test_command_sender nav rig): the finishing walk's admitted NAV_GOTO is
    sent to Nav2 and driven; any other NAV_GOTO is refused REJECTED_ESTOP."""
    from test_command_sender import nav_rig

    from test_command_sender import _RunExecutor

    class Running(_RunExecutor):
        def step_may_dispatch(self, owner, command=None):
            return owner == OWNER       # the run, mid Stairs step: not paused (pause_for_estop leaves it)

    rig = await nav_rig(make_config)
    rig.sender.attach_mission_executor(Running("running"))
    rig.safety.acquire_control(OWNER)
    rig.safety.trigger_estop()
    rig.safety.begin_stairs_finish(OWNER)
    rig.safety.admit_stairs_finish_goal("fin-1")
    other = await rig.goto(goal_id="fin-2", who=OWNER, accept=False)
    assert other.failure_reason == "REJECTED_ESTOP"
    assert rig.goals() == []
    admitted = await rig.goto(goal_id="fin-1", who=OWNER)
    assert admitted.current_stage == "execution_completed", admitted.failure_reason
    assert len(rig.goals()) == 1 and rig.sup.armed
    assert rig.sup.may_drive() is None                 # driven under the latch
    # The exemption ends: the supervisor refuses at once.
    rig.safety.end_stairs_finish()
    assert rig.sup.may_drive() == "estop"


async def test_stop_mission_under_the_latch_is_the_consoles_way_out_of_a_hold(make_config):
    # STOP_MISSION is approved under the latch; the executor's stop reaches the
    # walk as stop_all_motion("Stop mission") -> request_stop("stop_mission").
    rig = Rig(make_config)
    walk = await _on_flight_one(rig)
    await rig.sender.handle_command(estop())
    await rig.sender.handle_command(estop("ESTOP-2"))
    rig.world.paused = False
    await rig.until(lambda: "stairs_help" in rig.voice.said)
    await rig.sender.stop_all_motion("Stop mission")
    with pytest.raises(StairsStopped) as stopped:
        await asyncio.wait_for(walk, 10)
    assert stopped.value.trigger == "stop_mission" and stopped.value.where == "flight"
    assert rig.safety.estop_active and "emergency" not in rig.adapter.set_state_calls
    assert rig.sender.stairs_on_flight()          # left standing on it: E-Stops stay latch-only


# --- 2026-12-12: the floor follows a deferred E-Stop at the top (task 3a) -----------------


async def test_a_deferred_estop_finishing_at_the_top_switches_floor_after_emergency(make_config):
    rig = Rig(make_config)
    switches = []

    async def switch(floor, pose=None, *, internal=True, source_pose=None):
        switches.append((floor, rig.adapter.set_state_calls[-1:] if rig.adapter.set_state_calls else []))
        return {"floor_index": floor}
    rig.t._switch_floor = switch
    two_floors = dataclasses.replace(plan_up(), upper_floor=1, exit_pose=(10.0, 20.0, math.pi / 2))
    walk = asyncio.ensure_future(rig.t.traverse(two_floors, walk=rig.walker, may_continue=rig.may_continue))
    # On flight 2 (the last): its first goal.
    await rig.until(lambda: any(g.label.startswith("Stairs: flight 2") for g in rig.walker.goals))
    rig.world.paused = True
    done = await rig.sender.handle_command(estop())
    assert done.result["deferred_until_level"] is True
    rig.world.paused = False
    with pytest.raises(StairsStopped) as stopped:
        await asyncio.wait_for(walk, 10)
    assert stopped.value.trigger == "estop" and "floor switched" in str(stopped.value)
    # `emergency` first, on level ground past the top; the swap after it.
    assert switches == [(1, ["emergency"])]
    assert rig.walker.goals[-1].kind == "clear"
    assert not any(g.kind == "exit" for g in rig.walker.goals)


async def test_clear_top_zero_still_gates_the_top_on_level_ground(make_config):
    """STAIRS_CLEAR_TOP_M=0 (task 3c): the clear goal stays, STEP_OFF_M past the top."""
    rig = Rig(make_config)
    rig.t.clear_m = Nav2StairsTraversal(position=lambda: None, clear_m=0.0).clear_m
    goals = rig.t.plan_goals(plan_up())
    assert goals[-1].kind == "clear"
    assert goals[-1].x == pytest.approx(0.5 - 0.55)
