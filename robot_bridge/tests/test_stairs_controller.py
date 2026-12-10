"""stairs_controller: a robot climbing and descending a two-flight switchback
in a simulated world, and every section-7 safety rule (spec 2026-12-10).

The world: odometry in its own frame (rotated and shifted from the map, so the
controller's map<-odom anchoring is exercised), IMU pitch 30 deg while the
robot's feet are on a flight, a held velocity sequence that moves the robot at
a ground speed proportional to the command, and a fake clock whose sleep
advances the world. The controller's own VelocityDriver is real, over a fake
adapter that records every sequence it opens.
"""
import asyncio
import math
from types import SimpleNamespace

import pytest

import stairs_controller as sc
from stairs_controller import Odometry, StairsConfig, StairsController
from stairs_step import StairsStopped, plan_for_staircase

DEG = math.pi / 180.0
# Lower floor frame. Flight 1 up +x, a landing, flight 2 back up -x.
FLIGHT1 = ((0.0, 0.0, 0.0), (2.7, 0.0, 1.8))
LANDING = ((2.7, 0.0, 1.8), (2.7, 1.2, 1.8))
FLIGHT2 = ((2.7, 1.2, 1.8), (0.0, 1.2, 3.6))
ODOM_ROT = -0.4
ODOM_SHIFT = (5.0, -3.0)


def staircase():
    seg = lambda kind, s, e: SimpleNamespace(kind=kind, start_xyz=s, end_xyz=e)  # noqa: E731
    return SimpleNamespace(
        staircase_id="sc-1", label="South stairs", lower_floor=0, upper_floor=1,
        path=[seg("flight", *FLIGHT1), seg("landing", *LANDING), seg("flight", *FLIGHT2)],
        entry_pose=SimpleNamespace(x_m=-0.2, y_m=0.0, yaw_rad=0.0),
        # Upper floor's frame: somewhere else entirely, facing on along flight 2.
        exit_pose=SimpleNamespace(x_m=10.0, y_m=10.0, yaw_rad=math.pi),
    )


def plan(direction="up"):
    return plan_for_staircase(SimpleNamespace(direction=direction, speedRatio=30), staircase())


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


class World:
    """Geometry-frame truth, stepped by the clock."""

    def __init__(self, clock, x=-0.2, y=0.0, yaw=0.0, upper_pose=None):
        self.clock = clock
        self.x, self.y, self.yaw = x, y, yaw
        self.v = (0.0, 0.0, 0.0)
        self.scale = 0.2 / 0.64        # ground speed per unit of command
        self.slow = 1.0                # multiply ground speed (a stuck robot)
        self.posture = "upright"
        self.stale = False
        self.obstacle = lambda t: False
        self.events = []               # (time, fn), run once when the clock passes
        self.log = []                  # (t, on_stairs, vx, vyaw)
        self.upper_pose = upper_pose   # what the localiser says on the upper floor

    def on_flight_xy(self):
        for (s, e) in (FLIGHT1, FLIGHT2):
            hx, hy = e[0] - s[0], e[1] - s[1]
            run = math.hypot(hx, hy)
            ux, uy = hx / run, hy / run
            along = (self.x - s[0]) * ux + (self.y - s[1]) * uy
            lateral = -(self.x - s[0]) * uy + (self.y - s[1]) * ux
            if 0.0 <= along < run and abs(lateral) < 0.7:
                return True
        return False

    def step(self, dt):
        vx, _vy, vyaw = self.v
        self.yaw = math.atan2(math.sin(self.yaw + vyaw * dt), math.cos(self.yaw + vyaw * dt))
        speed = vx * self.scale * self.slow
        self.x += speed * math.cos(self.yaw) * dt
        self.y += speed * math.sin(self.yaw) * dt
        self.log.append((self.clock.t, self.on_flight_xy(), vx, vyaw))

    def odometry(self):
        if self.stale:
            return Odometry(x=0, y=0, z=0, pitch=0, yaw=0, age_s=5.0)
        c, s = math.cos(ODOM_ROT), math.sin(ODOM_ROT)
        ox = ODOM_SHIFT[0] + c * self.x - s * self.y
        oy = ODOM_SHIFT[1] + s * self.x + c * self.y
        pitch = 30 * DEG if self.on_flight_xy() else 0.0
        return Odometry(x=ox, y=oy, z=0.0, pitch=pitch, yaw=self.yaw + ODOM_ROT, age_s=0.05)

    def position(self):
        if self.upper_pose is not None:
            x, y, h = self.upper_pose
        else:
            x, y, h = self.x, self.y, self.yaw
        return SimpleNamespace(x_m=x, y_m=y, heading_deg=math.degrees(h), quality="localized", freshness="live")


class Call:
    def __init__(self, adapter):
        self.adapter = adapter
        self.cancelled = False

    def cancel(self):
        self.cancelled = True
        if self.adapter.current is self:
            self.adapter.world.v = (0.0, 0.0, 0.0)


class FakeAdapter:
    def __init__(self, world):
        self.world = world
        self.states = []
        self.ratios = []
        self.streams = []
        self.current = None
        self.state_guard = None
        self.sdk_state = "balance_stand"

    async def set_speed_ratio(self, ratio):
        self.ratios.append(ratio)

    async def get_sdk_state(self):
        return self.sdk_state

    async def set_state(self, target):
        if self.state_guard is not None:
            refusal = self.state_guard(target)
            if refusal:
                raise RuntimeError(refusal)
        self.states.append(target)
        self.sdk_state = target

    async def get_telemetry_snapshot(self):
        return SimpleNamespace(current_speed_ratio=50)

    async def open_velocity_stream(self, steps, gait):
        self.streams.append((list(steps), gait))
        call = Call(self)
        self.current = call
        # A brake is a few decaying steps; a drive holds its velocity mid-sequence.
        self.world.v = (0.0, 0.0, 0.0) if len(steps) < 10 else tuple(steps[len(steps) // 2][:3])
        return call


class Voice:
    def __init__(self, clock):
        self.clock = clock
        self.said = []

    async def say(self, key, ignore_estop=False):
        self.said.append((round(self.clock.t, 1), key, ignore_estop))
        return True


class Rig:
    def __init__(self, direction="up", estop=False, switch_ok=True, **world_kw):
        self.clock = Clock()
        upper = (10.0, 10.0, 0.0) if direction == "down" else None
        start = dict(x=-0.2, y=0.0, yaw=0.0) if direction == "up" else dict(x=0.0, y=1.2, yaw=0.0)
        start.update(world_kw)
        self.world = World(self.clock, upper_pose=upper, **start)
        self.adapter = FakeAdapter(self.world)
        self.voice = Voice(self.clock)
        self.estop = estop
        self.switched = []
        self.persisted = []
        self.published = 0
        self.suspended = []
        self.switch_ok = switch_ok

        async def switch_floor(floor, pose=None, *, internal=True):
            self.switched.append((floor, pose, internal))
            return self.switch_ok

        async def sleep(dt):
            end = self.clock.t + dt
            while self.clock.t < end - 1e-9:
                step = min(0.05, end - self.clock.t)
                self.clock.t += step
                self.world.step(step)
                for event in list(self.world.events):
                    if self.clock.t >= event[0]:
                        self.world.events.remove(event)
                        event[1]()
            await asyncio.sleep(0)

        def publish():
            self.published += 1

        def suspend():
            self.suspended.append("off")
            return lambda: self.suspended.append("on")

        self.controller = StairsController(
            self.adapter, StairsConfig(enabled=True),
            odometry=self.world.odometry, position=self.world.position,
            posture=lambda: self.world.posture, estop_active=lambda: self.estop,
            switch_floor=switch_floor, publish=publish, persist=self.persisted.append,
            voice=self.voice, obstacle_ahead=lambda: self.world.obstacle(self.clock.t),
            suspend_nav=suspend, clock=self.clock, sleep=sleep,
        )
        self.adapter.state_guard = self.controller.state_refusal

    def at(self, t, fn):
        self.world.events.append((t, fn))

    def phases(self):
        return [p["phase"] for p in self.persisted if p is not None]


async def run(rig, direction="up", timeout=600.0):
    return await asyncio.wait_for(rig.controller.traverse(plan(direction)), timeout)


def flight_samples(rig):
    return [(vx, vyaw) for _t, on, vx, vyaw in rig.world.log if on]


# --- the climb ---------------------------------------------------------------------------


async def test_climbs_a_two_flight_switchback_and_switches_floor():
    rig = Rig()
    await run(rig)
    # At the top of flight 2 (x < 0, y ~ 1.2), on the upper floor's map.
    assert rig.world.x < 0.0 and abs(rig.world.y - 1.2) < 0.25
    [(floor, pose, internal)] = rig.switched
    assert (floor, internal) == (1, True)
    # Placed on the upper floor from odometry: exit_pose plus the offset from
    # the top of flight 2 (its end at x=0, the robot a little past it).
    assert pose[0] == pytest.approx(10.0 + rig.world.x, abs=0.05)
    assert pose[1] == pytest.approx(10.0 + (rig.world.y - 1.2), abs=0.05)
    assert rig.phases()[0] == "entering"
    assert {"flight", "landing", "exiting"} <= set(rig.phases())
    assert rig.persisted[-1] is None and rig.controller.engaged is False
    # Plain walk at the operator's ratio, put back after.
    assert rig.adapter.ratios == [10, 50]
    assert rig.adapter.states == ["walk"]
    assert rig.suspended == ["off", "on"]
    # Never turns in place or reverses on a flight.
    assert all(vx > 0 for vx, _ in flight_samples(rig))
    # One held sequence, re-issued only on a meaningful change: far fewer
    # sequences than ticks.
    ticks = len(rig.world.log)
    assert len(rig.adapter.streams) < ticks / 10, (len(rig.adapter.streams), ticks)
    assert all(gait == "walk" for _steps, gait in rig.adapter.streams)


async def test_descends_the_same_staircase_reversed():
    rig = Rig("down")
    await run(rig, "down")
    # Bottom of flight 1 (x < 0, y ~ 0), on the lower floor.
    assert rig.world.x < 0.0 and abs(rig.world.y) < 0.25
    [(floor, pose, _internal)] = rig.switched
    # Down, the geometry frame is the lower floor's: the pose is where it is.
    assert floor == 0 and pose[:2] == pytest.approx((rig.world.x, rig.world.y), abs=0.05)
    assert all(vx > 0 for vx, _ in flight_samples(rig))


async def test_wheel_robots_and_a_disabled_controller_are_refused():
    rig = Rig()
    assert rig.controller.unsupported_reason("quad") is None
    assert rig.controller.unsupported_reason("wheel") == "stairs_not_supported_by_sdk"
    assert rig.controller.unsupported_reason(None) == "stairs_not_supported_by_sdk"
    off = StairsController(rig.adapter, StairsConfig(enabled=False), odometry=rig.world.odometry)
    assert off.unsupported_reason("quad") == "stairs_not_supported_by_sdk"


async def test_a_floor_crossing_staircase_without_set_floor_is_refused_before_moving():
    rig = Rig()
    rig.controller._switch_floor = None
    with pytest.raises(RuntimeError, match="switch floor"):
        await run(rig)
    assert rig.adapter.streams == [] and rig.adapter.states == []


# --- E-Stop ------------------------------------------------------------------------------


async def test_estop_on_a_flight_is_deferred_to_the_landing_then_cuts_the_motors():
    rig = Rig()
    decisions = []

    def press():
        rig.estop = True
        decisions.append(rig.controller.request_stop("estop"))
        # While finishing, nothing may lie the robot down or cut it on the flight.
        decisions.append(rig.controller.state_refusal("emergency"))
        decisions.append(rig.controller.state_refusal("ready"))

    rig.at(6.0, press)   # ~1.2 m up flight 1
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    decision, refuse_emergency, refuse_ready = decisions
    assert decision.deferred and 5.0 < decision.deadline_s < 30.0
    assert decision.result() == {"deferred_until_level": True, "deadline_s": round(decision.deadline_s, 1)}
    assert refuse_emergency and refuse_ready
    assert stopped.value.trigger == "estop" and stopped.value.where == "landing"
    # The passive came on the landing, past the flight's top.
    assert rig.adapter.states == ["walk", "emergency"]
    assert rig.world.x >= 2.7
    assert "finishing" in rig.phases()
    assert rig.switched == []


async def test_estop_released_while_finishing_sends_no_passive():
    rig = Rig()

    def press():
        rig.estop = True
        rig.controller.request_stop("estop")

    def release():
        rig.estop = False

    rig.at(6.0, press)
    rig.at(8.0, release)
    with pytest.raises(StairsStopped):
        await run(rig)
    assert "emergency" not in rig.adapter.states


async def test_estop_near_the_entry_is_not_deferred():
    rig = Rig()
    decisions = []
    rig.at(0.6, lambda: decisions.append(rig.controller.request_stop("estop")))
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert decisions[0].deferred is False
    assert stopped.value.where == "entry"
    # The caller (command_sender) sends `emergency`, not the controller.
    assert rig.adapter.states == ["walk"]


async def test_estop_on_the_landing_is_immediate():
    rig = Rig()
    decisions = []

    def on_landing():
        if rig.controller._phase == "landing":
            decisions.append(rig.controller.request_stop("estop"))
        else:
            rig.at(rig.clock.t + 0.2, on_landing)

    rig.at(10.0, on_landing)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert decisions and decisions[0].deferred is False
    assert stopped.value.where == "landing"


# --- the other triggers --------------------------------------------------------------------


@pytest.mark.parametrize("trigger", ["take_control", "pause", "low_battery", "battery_unknown", "fault"])
async def test_a_trigger_on_flight_one_finishes_to_the_landing(trigger):
    rig = Rig()
    rig.at(6.0, lambda: rig.controller.request_stop(trigger))
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "landing" and stopped.value.trigger == trigger
    assert rig.world.x >= 2.7
    # Never lay down or cut on the stairs; the caller does that on level ground.
    assert rig.adapter.states == ["walk"]


async def test_stop_mission_on_the_last_flight_completes_the_staircase():
    rig = Rig()

    def on_flight_two():
        if rig.controller._index == 2 and rig.controller.on_flight:
            rig.controller.request_stop("stop_mission")
        else:
            rig.at(rig.clock.t + 0.2, on_flight_two)

    rig.at(15.0, on_flight_two)
    await run(rig)   # done: at the end floor, the floor switched
    assert [s[0] for s in rig.switched] == [1]
    assert rig.world.x < 0.0


async def test_strictest_trigger_wins_and_the_deadline_is_not_restarted():
    rig = Rig()
    seen = []

    def first():
        seen.append(rig.controller.request_stop("take_control"))

    def second():
        rig.estop = True
        seen.append(rig.controller.request_stop("estop"))

    rig.at(6.0, first)
    rig.at(8.0, second)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.trigger == "estop"
    assert seen[1].deadline_s == pytest.approx(seen[0].deadline_s - 2.0, abs=0.2)
    assert rig.adapter.states[-1] == "emergency"


async def test_settling_waits_for_the_landing_and_says_level():
    rig = Rig()
    results = []

    def take():
        async def go():
            results.append(await rig.controller.stop_and_settle("take_control"))
        rig.task = asyncio.ensure_future(go())

    rig.at(6.0, take)
    with pytest.raises(StairsStopped):
        await run(rig)
    await asyncio.sleep(0)
    await rig.task
    assert results == [True]


# --- safe stop and help -------------------------------------------------------------------


async def test_finishing_past_its_deadline_holds_standing_and_calls_for_help():
    rig = Rig()

    def stuck():
        rig.world.slow = 0.12   # creeps, so "no progress" never fires first
        rig.controller.request_stop("low_battery")

    released = []

    def check_holding():
        if rig.controller._phase == "safe_stopped":
            # An E-Stop now stays latched but never cuts the motors on a flight.
            released.append(rig.controller.request_stop("estop"))
            rig.at(rig.clock.t + 65.0, lambda: released.append(rig.controller.request_stop("take_control")))
        else:
            rig.at(rig.clock.t + 0.5, check_holding)

    rig.at(6.0, stuck)
    rig.at(6.5, check_holding)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "deadline" in stopped.value.detail
    assert rig.adapter.states == ["walk", "balance_stand"]
    assert released[0].deferred and released[0].holding
    helps = [entry for entry in rig.voice.said if entry[1] == "stairs_help"]
    assert len(helps) >= 3 and all(ignore for _t, _k, ignore in helps)
    assert helps[1][0] - helps[0][0] == pytest.approx(30.0, abs=1.5)
    assert "safe_stopped" in rig.phases()


async def test_a_fall_on_a_flight_is_a_safe_stop():
    rig = Rig()

    def fall():
        rig.world.posture = "fallen"
        rig.at(rig.clock.t + 40.0, lambda: rig.controller.request_stop("stop_mission"))

    rig.at(6.0, fall)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and stopped.value.trigger == "stop_mission"
    assert "ready" not in rig.adapter.states and "passive" not in rig.adapter.states


async def test_lost_attitude_on_a_flight_is_a_safe_stop():
    rig = Rig()

    def lose():
        rig.world.stale = True
        rig.at(rig.clock.t + 5.0, lambda: rig.controller.request_stop("take_control"))

    rig.at(6.0, lose)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert "lost_attitude" in stopped.value.detail
    assert rig.adapter.states[-1] == "balance_stand"


async def test_a_failed_floor_switch_holds_and_calls_for_help():
    rig = Rig(switch_ok=False)

    def release_when_holding():
        if rig.controller._phase == "safe_stopped":
            rig.controller.request_stop("take_control")
        else:
            rig.at(rig.clock.t + 1.0, release_when_holding)

    rig.at(20.0, release_when_holding)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert "floor_switch_failed" in stopped.value.detail
    assert any(k == "stairs_help" for _t, k, _i in rig.voice.said)


# --- obstacles ------------------------------------------------------------------------------


async def test_an_obstacle_on_a_flight_waits_says_excuse_me_and_goes_on():
    rig = Rig()
    rig.world.obstacle = lambda t: 6.0 <= t < 9.0
    await run(rig)
    assert any(k == "excuse_me" for _t, k, _i in rig.voice.said)
    assert "holding" in rig.phases()
    assert [s[0] for s in rig.switched] == [1]


async def test_an_obstacle_that_stays_is_a_safe_stop_after_a_minute():
    rig = Rig()
    rig.world.obstacle = lambda t: t >= 6.0

    def release_when_holding():
        if rig.controller._phase == "safe_stopped":
            rig.controller.request_stop("take_control")
        else:
            rig.at(rig.clock.t + 1.0, release_when_holding)

    rig.at(10.0, release_when_holding)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert "obstacle" in stopped.value.detail
    assert 60.0 <= rig.clock.t


# --- restart --------------------------------------------------------------------------------


async def test_after_a_restart_mid_flight_it_holds_and_calls_until_someone_takes_control():
    rig = Rig()
    saved = {"staircase_id": "sc-1", "direction": "up", "segment_index": 0, "segment_count": 3,
             "segment_kind": "flight", "phase": "flight"}
    link = {"up": False}
    rig.controller.recover_after_restart(saved, link_up=lambda: link["up"])
    assert rig.controller.on_flight
    assert rig.controller.state_dict()["phase"] == "safe_stopped"
    assert rig.controller.state_refusal("ready")
    # Link down: nothing is sent yet.
    for _ in range(3):
        await rig.controller._sleep(1.0)
    assert rig.adapter.states == []
    link["up"] = True
    for _ in range(40):
        await rig.controller._sleep(1.0)
    assert rig.adapter.states == ["balance_stand"]
    assert any(k == "stairs_help" for _t, k, _i in rig.voice.said)
    assert rig.controller.request_stop("take_control").deferred is False
    for _ in range(3):
        await rig.controller._sleep(1.0)
    await asyncio.sleep(0)
    assert rig.controller.engaged is False
    assert rig.persisted[-1] is None


async def test_every_phase_change_is_persisted_with_the_segment():
    rig = Rig()
    await run(rig)
    states = [p for p in rig.persisted if p is not None]
    assert {s["staircase_id"] for s in states} == {"sc-1"}
    assert {s["segment_index"] for s in states} == {0, 1, 2}
    assert all(s["segment_count"] == 3 and s["direction"] == "up" for s in states)


def test_constants_follow_the_operator():
    assert sc.ENTRY_LEVEL_M == 0.3 and sc.LEVEL_PITCH_DEG == 4.0 and sc.LEVEL_HOLD_S == 0.5
    assert sc.FLIGHT_DONE_FRACTION == 0.8 and sc.HELP_EVERY_S == 30.0 and sc.OBSTACLE_WAIT_S == 60.0
    assert StairsConfig().speed_ratio == 10 and StairsConfig().vx == 0.64 and StairsConfig().enabled is False


# --- the hand-offs (review 2026-12-10) --------------------------------------------------------


def when(rig, test, fn, every=0.2):
    def check():
        if test():
            fn()
        else:
            rig.at(rig.clock.t + every, check)
    rig.at(rig.clock.t + every, check)


async def test_a_bridge_shutdown_mid_flight_keeps_where_the_robot_is():
    rig = Rig()
    task = asyncio.ensure_future(run(rig))
    while rig.clock.t < 6.0:
        await asyncio.sleep(0)
    assert rig.controller.on_flight
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert rig.persisted[-1] is not None and rig.persisted[-1]["phase"] == "flight"


async def test_a_take_over_waiting_when_the_deadline_passes_gets_the_robot_without_a_second_press():
    rig = Rig()
    results = []

    def take():
        rig.world.slow = 0.12

        async def go():
            results.append(await rig.controller.stop_and_settle("take_control"))
        rig.task = asyncio.ensure_future(go())

    rig.at(6.0, take)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    await rig.task
    assert results == [False]                      # held on the flight: send it nothing
    assert stopped.value.where == "flight" and stopped.value.trigger == "take_control"
    assert rig.adapter.states == ["walk", "balance_stand"]
    # Released with the robot still pitched: nothing automatic may lie it down.
    assert rig.controller.left_on_flight
    assert rig.controller.state_refusal("ready")
    assert rig.controller.request_stop("estop").deferred


async def test_a_low_battery_stop_returns_when_the_hold_begins_with_the_guard_up():
    rig = Rig()
    seen = []

    def low():
        rig.world.slow = 0.12

        async def go():
            seen.append(await rig.controller.stop_and_settle("low_battery"))
            seen.append(rig.controller.engaged)
            seen.append(rig.controller.state_refusal("ready"))
            rig.controller.request_stop("stop_mission")
        rig.task = asyncio.ensure_future(go())

    rig.at(6.0, low)
    with pytest.raises(StairsStopped):
        await run(rig)
    await rig.task
    assert seen[0] is False and seen[1] is True and seen[2]


async def test_an_estop_on_a_level_safe_stop_cuts_at_once_and_ends_the_hold():
    rig = Rig(switch_ok=False)
    decisions = []
    when(rig, lambda: rig.controller._phase == "safe_stopped",
         lambda: decisions.append(rig.controller.request_stop("estop")))
    with pytest.raises(StairsStopped):
        await run(rig)
    assert decisions[0].deferred is False
    assert not rig.controller.left_on_flight


async def test_an_estop_on_the_last_flight_cuts_at_the_top_then_the_floor_follows_the_robot():
    """The robot is on the upper floor once it finishes the flight: the motors
    are cut there first, then the device swaps floor (no motion), so nav,
    zones and the saved pose are never left on the floor below."""
    rig = Rig()
    order = []
    switch = rig.controller._switch_floor

    async def recording(floor, pose=None, *, internal=True):
        order.append(("switch", list(rig.adapter.states)))
        return await switch(floor, pose, internal=internal)

    rig.controller._switch_floor = recording

    def press():
        rig.estop = True
        rig.controller.request_stop("estop")

    when(rig, lambda: rig.controller._index == 2 and rig.controller.on_flight, press)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.trigger == "estop" and "floor switched" in str(stopped.value)
    assert [floor for floor, _pose, _internal in rig.switched] == [1]
    assert order == [("switch", ["walk", "emergency"])]      # cut first, swap after
    assert rig.adapter.states == ["walk", "emergency"]       # nothing after its own emergency
    assert rig.voice.said == []                               # no help call: it is cut on level ground


async def test_an_estop_at_the_top_whose_floor_swap_fails_says_so_and_calls_no_help():
    rig = Rig(switch_ok=False)

    def press():
        rig.estop = True
        rig.controller.request_stop("estop")

    when(rig, lambda: rig.controller._index == 2 and rig.controller.on_flight, press)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert "floor NOT switched" in str(stopped.value) and "SET_FLOOR" in str(stopped.value)
    assert rig.adapter.states == ["walk", "emergency"]
    assert rig.voice.said == []


async def test_level_ground_where_a_flight_should_be_stops_before_turning():
    rig = Rig()
    rig.world.on_flight_xy = lambda: False   # flat floor: the wrong floor, or a misplaced entry
    with pytest.raises(RuntimeError, match="no climb"):
        await run(rig)
    assert rig.world.x < 1.0
    assert rig.world.v == (0.0, 0.0, 0.0)
    assert "landing" not in rig.phases()


async def test_a_staircase_from_another_floor_is_refused_before_moving():
    rig = Rig()
    rig.controller._active_floor = lambda: 1
    with pytest.raises(RuntimeError, match="floor 1"):
        await run(rig)
    assert rig.adapter.streams == []


async def test_a_plain_return_from_switch_floor_counts():
    rig = Rig()
    calls = []
    rig.controller._switch_floor = lambda floor, pose=None, *, internal=True: calls.append(floor) or {"switched": True}
    await run(rig)
    assert calls == [1]


async def test_a_restart_under_the_latch_commands_nothing():
    rig = Rig()
    rig.estop = True
    rig.controller.recover_after_restart({"staircase_id": "sc-1", "direction": "up", "segment_index": 0,
                                          "segment_count": 3, "segment_kind": "flight", "phase": "finishing"})
    for _ in range(3):
        await rig.controller._sleep(1.0)
    assert rig.adapter.states == []
    assert any(k == "stairs_help" for _t, k, _i in rig.voice.said)
    rig.controller.request_stop("take_control")
    for _ in range(3):
        await rig.controller._sleep(1.0)


async def test_an_estop_pressed_and_released_on_the_last_flight_still_ends_the_run():
    rig = Rig()

    def press():
        rig.estop = True
        rig.controller.request_stop("estop")
        rig.at(rig.clock.t + 1.0, release)

    def release():
        rig.estop = False

    when(rig, lambda: rig.controller._index == 2 and rig.controller.on_flight, press)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.trigger == "estop"
    assert [s[0] for s in rig.switched] == [1]       # the staircase is done, the floor switched
    assert "emergency" not in rig.adapter.states


async def test_the_guard_after_a_release_wants_level_for_a_while_and_a_move():
    rig = Rig()

    def take():
        rig.world.slow = 0.12
        rig.controller.request_stop("take_control")

    rig.at(6.0, take)
    with pytest.raises(StairsStopped):
        await run(rig)
    assert rig.controller.left_on_flight
    # balance_stand levels the body where it stands: not enough.
    rig.world.on_flight_xy = lambda: False
    for _ in range(20):
        await rig.controller._sleep(0.1)
        assert rig.controller.left_on_flight
    # Walked off: level and moved.
    rig.world.x += 1.0
    await rig.controller._sleep(0.6)
    assert not rig.controller.left_on_flight
    assert rig.controller.state_refusal("ready") is None


async def test_a_lazy_switch_floor_finds_the_switcher_when_used():
    from stairs_wiring import resolve_switch_floor

    sender = SimpleNamespace(floor_switcher=None)
    lazy = resolve_switch_floor(sender, None)
    assert not lazy.available()
    rig = Rig()
    rig.controller._switch_floor = lazy
    with pytest.raises(RuntimeError, match="switch floor"):
        await run(rig)
    calls = []

    async def switch_floor(floor, pose=None, *, internal=True):
        calls.append((floor, internal))
        return {"switched": True}

    sender.floor_switcher = SimpleNamespace(switch_floor=switch_floor)
    rig2 = Rig()
    rig2.controller._switch_floor = lazy
    await run(rig2)
    assert calls == [(1, True)]
