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
import time
import math
from types import SimpleNamespace

import pytest

import stairs_controller as sc
from floors import Placement
from stairs_controller import (HIND_CLEAR_M, LANDING_NO_PROGRESS_S, LANDING_SPEED_FACTOR, Odometry, StairsConfig,
                               StairsController)
from stairs_step import StairsStopped, plan_for_staircase

DEG = math.pi / 180.0
# Lower floor frame. Flight 1 up +x, a landing, flight 2 back up -x.
FLIGHT1 = ((0.0, 0.0, 0.0), (2.7, 0.0, 1.8))
LANDING = ((2.7, 0.0, 1.8), (2.7, 1.2, 1.8))
FLIGHT2 = ((2.7, 1.2, 1.8), (0.0, 1.2, 3.6))
ODOM_ROT = -0.4
ODOM_SHIFT = (5.0, -3.0)


# The landing's depth past flight 1's top: room for the full walk-on (the
# body stops at most 1.6 - 0.15 - 0.38 = 1.07 m past the edge, WALK-ON).
LANDING_DEPTH = 1.6


def staircase(landing_depth=LANDING_DEPTH):
    seg = lambda kind, s, e, w=None: SimpleNamespace(kind=kind, start_xyz=s, end_xyz=e, width_m=w)  # noqa: E731
    return SimpleNamespace(
        staircase_id="sc-1", label="South stairs", lower_floor=0, upper_floor=1,
        path=[seg("flight", *FLIGHT1), seg("landing", *LANDING, landing_depth), seg("flight", *FLIGHT2)],
        entry_pose=SimpleNamespace(x_m=-0.2, y_m=0.0, yaw_rad=0.0),
        # Upper floor's frame: somewhere else entirely, facing on along flight 2.
        exit_pose=SimpleNamespace(x_m=10.0, y_m=10.0, yaw_rad=math.pi),
    )


# The building's placements: the upper floor's frame puts exit_pose exactly
# at the top of flight 2 (facing on along it), so a descent anchors there.
PLACEMENTS = {1: Placement(-10.0, -8.8, 0.0, 3.6, "confirmed", "same_source")}


def plan(direction="up"):
    return plan_for_staircase(SimpleNamespace(direction=direction, speedRatio=30), staircase(), PLACEMENTS)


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
        self.turn_gain = 1.0           # multiply the turn (0: a robot that will not turn)
        self.posture = "upright"
        self.stale = False
        self.obstacle = lambda t: False
        self.events = []               # (time, fn), run once when the clock passes
        self.log = []                  # (t, on_stairs, vx, vyaw)
        self.upper_pose = upper_pose   # what the localiser says on the upper floor
        self.pitch_fn = None           # degrees from the world, replacing 30 / 0
        self.track = []                # (x, y, vx, vyaw) per step
        # Odometry height: the flights' rise where the robot stands on one,
        # held off them (2026-12-13: stuck = the height not changing).
        self.z = self.flight_z() or (3.6 if (x, y) == (0.0, 1.2) else 0.0)
        self.z_frozen = False          # the height stops changing (a robot that cannot climb)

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

    def flight_z(self):
        """Height on a flight under the robot, else None."""
        for (s, e) in (FLIGHT1, FLIGHT2):
            hx, hy = e[0] - s[0], e[1] - s[1]
            run = math.hypot(hx, hy)
            ux, uy = hx / run, hy / run
            along = (self.x - s[0]) * ux + (self.y - s[1]) * uy
            lateral = -(self.x - s[0]) * uy + (self.y - s[1]) * ux
            if 0.0 <= along <= run and abs(lateral) < 0.7:
                return s[2] + (e[2] - s[2]) * along / run
        return None

    def step(self, dt):
        vx, _vy, vyaw = self.v
        vyaw *= self.turn_gain
        self.yaw = math.atan2(math.sin(self.yaw + vyaw * dt), math.cos(self.yaw + vyaw * dt))
        speed = vx * self.scale * self.slow
        self.x += speed * math.cos(self.yaw) * dt
        self.y += speed * math.sin(self.yaw) * dt
        self.log.append((self.clock.t, self.on_flight_xy(), vx, vyaw))
        self.track.append((self.x, self.y, vx, vyaw))
        z = self.flight_z()
        if z is not None and not self.z_frozen:
            self.z = z

    def odometry(self):
        if self.stale:
            return Odometry(x=0, y=0, z=0, pitch=0, yaw=0, age_s=5.0)
        c, s = math.cos(ODOM_ROT), math.sin(ODOM_ROT)
        ox = ODOM_SHIFT[0] + c * self.x - s * self.y
        oy = ODOM_SHIFT[1] + s * self.x + c * self.y
        if self.pitch_fn is not None:
            pitch = self.pitch_fn(self) * DEG
        else:
            pitch = 30 * DEG if self.on_flight_xy() else 0.0
        return Odometry(x=ox, y=oy, z=self.z, pitch=pitch, yaw=self.yaw + ODOM_ROT, age_s=0.05)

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
    # RL (always) at the operator's ratio, put back after; walk past the top.
    assert rig.adapter.ratios == [10, 50]
    assert rig.adapter.states == ["rl", "walk"]
    assert rig.suspended == ["off", "on"]
    # Never turns in place or reverses on a flight.
    assert all(vx > 0 for vx, _ in flight_samples(rig))
    # One held sequence, re-issued only on a meaningful change: far fewer
    # sequences than ticks.
    ticks = len(rig.world.log)
    assert len(rig.adapter.streams) < ticks / 10, (len(rig.adapter.streams), ticks)
    assert all(gait == "rl" for _steps, gait in rig.adapter.streams)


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
    assert rig.adapter.states == ["rl", "emergency"]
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
    # 0.6 s into the walk, after the 1 s level baseline at the entry.
    rig.at(sc.BASELINE_S + 0.6, lambda: decisions.append(rig.controller.request_stop("estop")))
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert decisions[0].deferred is False
    assert stopped.value.where == "entry"
    # The caller (command_sender) sends `emergency`, not the controller.
    assert rig.adapter.states == ["rl"]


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
    assert rig.adapter.states == ["rl"]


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
        rig.world.slow = 0.3    # creeps (6 cm / 1.2 s), so neither "stuck" nor "no progress" fires first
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
    # The finishing deadline, or the flight's own watchdog (2026-12-12), whichever first.
    assert stopped.value.where == "flight" and ("deadline" in stopped.value.detail
                                                or "watchdog" in stopped.value.detail)
    # On a flight it holds standing, motors on: never `ready` there (spec 2026-12-12 s1).
    assert rig.adapter.states == ["rl", "balance_stand"]
    assert released[0].deferred and released[0].holding
    helps = [entry for entry in rig.voice.said if entry[1] == "stairs_help"]
    assert len(helps) >= 3 and all(ignore for _t, _k, ignore in helps)
    assert helps[1][0] - helps[0][0] == pytest.approx(30.0, abs=1.5)
    assert "safe_stopped" in rig.phases()


async def test_a_fall_on_a_flight_holds_standing():
    rig = Rig()

    def fall():
        rig.world.posture = "fallen"
        rig.at(rig.clock.t + 40.0, lambda: rig.controller.request_stop("stop_mission"))

    rig.at(6.0, fall)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and stopped.value.trigger == "stop_mission"
    # On a flight: stop and stand, never `ready` or `passive`.
    assert rig.adapter.states == ["rl", "balance_stand"]


async def test_lost_attitude_on_a_flight_holds_standing():
    rig = Rig()

    def lose():
        rig.world.stale = True
        rig.at(rig.clock.t + 5.0, lambda: rig.controller.request_stop("take_control"))

    rig.at(6.0, lose)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert "lost_attitude" in stopped.value.detail
    assert rig.adapter.states == ["rl", "balance_stand"]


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
    # Level ground at the top: the safe stop there is still `ready`, as before.
    assert rig.adapter.states == ["rl", "ready"]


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


# --- a second E-Stop (operator, 2026-12-10) -------------------------------------------------


async def test_a_second_estop_during_a_hold_holds_and_a_released_latch_starts_over():
    rig = Rig()
    out = {}

    def stuck():
        rig.world.slow = 0.12   # creeps, so the finishing deadline passes: a safe stop
        rig.controller.request_stop("low_battery")

    def when_stopped():
        if rig.controller._phase != "safe_stopped":
            rig.at(rig.clock.t + 0.5, when_stopped)
            return
        rig.estop = True
        out["first"] = rig.controller.request_stop("estop")
        out["deferred"] = rig.controller.estop_deferred
        out["published"] = rig.controller.state_dict()["estop_deferred"]
        rig.estop = False                            # Release E-Stop: nothing is owed any more
        out["after_release"] = rig.controller.estop_deferred
        rig.estop = True                             # a new first press
        out["again"] = rig.controller.request_stop("estop")
        out["deferred_again"] = rig.controller.estop_deferred
        out["cut"] = asyncio.ensure_future(rig.controller.hold_now())   # the second press
        rig.at(rig.clock.t + 35.0, lambda: rig.controller.request_stop("stop_mission"))

    rig.at(6.0, stuck)
    rig.at(6.5, when_stopped)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    await out["cut"]
    assert out["first"].deferred and out["first"].holding and out["deferred"] and out["published"]
    assert out["after_release"] is False
    assert out["again"].deferred and out["deferred_again"]
    # The hold's stand on the flight, the second press's stand again: never `emergency` or `ready`.
    assert rig.adapter.states == ["rl", "balance_stand", "balance_stand"]
    assert stopped.value.where == "flight" and stopped.value.trigger == "stop_mission"
    # It still calls for help after the second press, until the run is stopped.
    helps = [t for t, k, _i in rig.voice.said if k == "stairs_help"]
    assert len(helps) >= 2
    # Still standing on the flight: nothing automatic may lie it down or cut it there.
    assert rig.controller.left_on_flight
    assert rig.controller.state_refusal("passive") and rig.controller.state_refusal("ready")


async def test_no_estop_cuts_on_the_flight_and_nothing_drives_after_a_second_press():
    rig = Rig()
    out = {}

    def press():
        rig.estop = True
        out["first"] = rig.controller.request_stop("estop")

    def second():
        out["x"] = rig.world.x
        out["states_before"] = list(rig.adapter.states)
        out["cut"] = asyncio.ensure_future(rig.controller.hold_now())

    def after():
        out["streams"] = len(rig.adapter.streams)
        out["state"] = rig.controller.state_dict()
        rig.at(rig.clock.t + 20.0, lambda: rig.controller.request_stop("stop_mission"))

    rig.at(6.0, press)
    rig.at(7.0, second)
    rig.at(7.5, after)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    await out["cut"]
    assert out["first"].deferred and out["states_before"] == ["rl"]   # one press: no cut
    assert out["x"] < 2.7                                              # still on flight 1
    # The second press stops the walk and stands it: motors on, no `emergency`, no `ready`.
    assert rig.adapter.states == ["rl", "balance_stand"]
    assert rig.world.v == (0.0, 0.0, 0.0)
    assert len(rig.adapter.streams) == out["streams"]                  # nothing driven after it
    assert out["state"]["phase"] == "safe_stopped" and out["state"]["estop_deferred"] is False
    assert out["state"]["finishing_reason"].startswith("estop_hold")
    assert stopped.value.where == "flight" and "estop_hold" in stopped.value.detail
    # A third press is held too: it sends nothing.
    third = rig.controller.request_stop("estop")
    assert third.deferred and third.holding


# --- restart --------------------------------------------------------------------------------


async def test_after_a_restart_mid_flight_it_holds_standing_and_calls_until_someone_takes_control():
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
    assert rig.adapter.states == ["balance_stand"]     # standing on the flight, never `ready`
    assert any(k == "stairs_help" for _t, k, _i in rig.voice.said)
    assert rig.controller.request_stop("take_control").deferred is False
    for _ in range(3):
        await rig.controller._sleep(1.0)
    await asyncio.sleep(0)
    assert rig.controller.engaged is False
    assert rig.persisted[-1] is None


@pytest.mark.parametrize("saved, sent", [
    # Saved on a landing: level ground, the safe stop is `ready` as before.
    ({"segment_kind": "landing", "phase": "landing"}, ["ready"]),
    # Saved with no kind or phase it can read: counted on a flight, held standing.
    ({}, ["balance_stand"]),
])
async def test_after_a_restart_it_lies_down_only_where_it_was_saved_level(saved, sent):
    rig = Rig()
    rig.controller.recover_after_restart({"staircase_id": "sc-1", "direction": "up", **saved})
    for _ in range(5):
        await rig.controller._sleep(1.0)
    assert rig.adapter.states == sent
    rig.controller.request_stop("take_control")
    for _ in range(3):
        await rig.controller._sleep(1.0)


async def test_every_phase_change_is_persisted_with_the_segment():
    rig = Rig()
    await run(rig)
    states = [p for p in rig.persisted if p is not None]
    assert {s["staircase_id"] for s in states} == {"sc-1"}
    assert {s["segment_index"] for s in states} == {0, 1, 2}
    assert all(s["segment_count"] == 3 and s["direction"] == "up" for s in states)


def test_constants_follow_the_operator():
    assert sc.ENTRY_LEVEL_M == 0.3 and sc.LEVEL_PITCH_DEG == 4.0 and sc.LEVEL_HOLD_S == 0.5
    assert sc.CLEAR_TOP_M == 0.4 and sc.BASELINE_S == 1.0
    assert (StairsConfig().level_pitch_deg, StairsConfig().level_hold_s, StairsConfig().clear_top_m) == (4.0, 0.5, 0.4)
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
    assert rig.adapter.states == ["rl", "balance_stand"]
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
    assert order == [("switch", ["rl", "emergency"])]      # cut first, swap after
    assert rig.adapter.states == ["rl", "emergency"]       # nothing after its own emergency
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
    assert rig.adapter.states == ["rl", "emergency"]
    assert rig.voice.said == []


async def test_level_ground_where_a_flight_should_be_stops_before_turning():
    rig = Rig()
    rig.world.on_flight_xy = lambda: False   # flat floor: the wrong floor, or a misplaced entry
    rig.world.z_frozen = True                # ... whose height never changes (SHORT FLIGHTS' cue)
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


# --- the level rule against the robot's 2026-11-29 climb ------------------------------------
#
# Body pitch from /Odometry that day: flights 20..32 deg nose-up going up and
# -25..-35 going down; level floor -2.5 (a bias); the landing going down -3 to
# -4.5; going up, +13 while straddling the top (hind legs still on the stairs).

BIAS = -2.5
STRADDLE_M = 0.5                       # +13 deg for this far past a flight's top, going up
LANDING_DOWN = (-3.0, -4.5, -3.5, -4.2)  # one reading per 0.1 s past a flight's foot, going down
LANDING_DOWN_M = 2.0
CLEAR_M = 0.4                          # the walk-on default, literal: a changed default must fail here


def pitch_1129(direction, dip=None):
    """World pitch (deg) for a climb `direction`; `dip` = (along_from, along_to)
    on flight 1 where the body briefly reads level."""
    def pitch(world):
        t = world.clock.t
        for n, (s, e) in enumerate((FLIGHT1, FLIGHT2)):
            hx, hy = e[0] - s[0], e[1] - s[1]
            run = math.hypot(hx, hy)
            ux, uy = hx / run, hy / run
            along = (world.x - s[0]) * ux + (world.y - s[1]) * uy
            lateral = -(world.x - s[0]) * uy + (world.y - s[1]) * ux
            if abs(lateral) >= 0.7:
                continue
            if 0.0 <= along < run:
                if dip is not None and n == 0 and dip[0] <= along < dip[1]:
                    return BIAS
                return 26.0 + 6.0 * math.sin(3 * t) if direction == "up" else -30.0 + 5.0 * math.sin(3 * t)
            if direction == "up" and run <= along < run + STRADDLE_M:
                return 13.0
            if direction == "down" and -LANDING_DOWN_M < along < 0.0:
                return LANDING_DOWN[int(round(t / 0.1)) % len(LANDING_DOWN)]
        return BIAS + 0.3 * math.sin(5 * t)
    return pitch


def mark_phases(rig):
    """(phase, segment_index, x, y, t) at every persisted phase change."""
    marks = []
    persist = rig.controller._persist

    def recording(state):
        if state is not None:
            marks.append((state["phase"], state["segment_index"], rig.world.x, rig.world.y, rig.clock.t))
        persist(state)
    rig.controller._persist = recording
    return marks


def first(marks, phase):
    return next(m for m in marks if m[0] == phase)


def release_any_hold(rig):
    """A safe stop calls for help until released: release it, so a test
    whose climb goes wrong fails instead of waiting forever."""
    when(rig, lambda: rig.controller._phase == "safe_stopped",
         lambda: rig.controller.request_stop("take_control"))


async def test_up_with_the_bias_and_the_straddle_walks_on_before_turning_and_swapping():
    rig = Rig()
    rig.world.pitch_fn = pitch_1129("up")
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    assert rig.controller._baseline_deg == pytest.approx(BIAS, abs=0.4)
    # Flight 1 (+x, top at x=2.7): level only past the straddle -- and the
    # hind feet off the last step there (TOP-OUT STOP, 2026-12-13): it stops
    # where level is confirmed, no longer the 0.4 m walk-on further.
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert 2.7 + STRADDLE_M <= x_landing <= 2.7 + STRADDLE_M + 0.2
    # Flight 2 (-x, top at x=0): the same before the floor swap.
    _p, _i, x_exit, _y, _t = first(marks, "exiting")
    assert -(STRADDLE_M + 0.2) <= x_exit <= -STRADDLE_M
    assert [s[0] for s in rig.switched] == [1]
    # Nothing turned in place within the straddle or the walk-on.
    walked_on = [vx for x, y, vx, _vyaw in rig.world.track if 2.7 <= x < x_landing - 0.05 and abs(y) < 0.3]
    assert walked_on and all(vx > 0 for vx in walked_on)


async def test_down_with_the_bias_the_flickering_landing_ends_the_flight():
    rig = Rig("down")
    rig.world.pitch_fn = pitch_1129("down")
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig, "down")
    assert rig.controller._baseline_deg == pytest.approx(BIAS, abs=0.4)
    # Flight 2 down (+x, foot at x=2.7): ends on the landing, after the hold
    # and the walk-on, well before the flicker zone would run it out.
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert 2.7 + CLEAR_M - 0.05 <= x_landing <= 2.7 + 1.0
    assert [s[0] for s in rig.switched] == [0]


async def test_the_old_absolute_rule_no_longer_strands_the_robot_on_a_landing():
    # Baseline 0 (the old rule): -4.2 and -4.5 break every 4 deg hold on the
    # landing; before OFF THE TOP the flight never ended and it overran into a
    # safe stop. Off the flight's end, under CLIMB_PITCH_DEG is level enough.
    rig = Rig("down")
    rig.world.pitch_fn = pitch_1129("down")

    async def absolute():
        return 0.0
    rig.controller._capture_baseline = absolute
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig, "down")
    assert any(m[0] == "landing" for m in marks)


def wall_at(rig, x_wall):
    """Glass across flight 1's landing (2026-12-13, PICT): the body stops at
    x_wall however hard it is driven."""
    step = rig.world.step

    def walled(dt):
        step(dt)
        if abs(rig.world.y) < 0.6 and rig.world.x > x_wall:
            rig.world.x = x_wall
    rig.world.step = walled


def bobbing_landing(on_glass_deg=None, glass_from=None):
    """Up: pitch_1129, but flight 1's landing reads 2..7 deg above level at
    full stick (2026-12-13) -- past the 4 deg hold, under CLIMB_PITCH_DEG --
    and `on_glass_deg` from `glass_from` past the top (nose up against it)."""
    base = pitch_1129("up")

    def pitch(world):
        past = world.x - 2.7
        if abs(world.y) < 0.6 and 0.0 <= past < 1.5:
            if on_glass_deg is not None and past >= glass_from:
                return BIAS + on_glass_deg
            return BIAS + 4.5 + 2.5 * math.sin(7 * world.clock.t)
        return base(world)
    return pitch


async def test_a_landing_that_bobs_past_the_level_hold_ends_the_flight_before_the_glass():
    # 2026-12-13: at full stick off the top the body read 2..7 deg, the 4 deg
    # hold never held, and the robot walked into the glass 1.05 m past the end.
    rig = Rig()
    rig.world.pitch_fn = bobbing_landing()
    wall_at(rig, 2.7 + 1.05)
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert 2.7 + HIND_CLEAR_M <= x_landing <= 2.7 + 0.95
    # Off the top it walks at the landing's speed, not the climb's full stick.
    landing_vx = [vx for (x, y, vx, _w) in rig.world.track if abs(y) < 0.6 and 2.75 < x < 2.7 + 1.0 and vx > 0]
    assert landing_vx and max(landing_vx) <= rig.controller.config.vx * LANDING_SPEED_FACTOR + 1e-6


async def test_blocked_on_the_landing_stops_within_seconds_instead_of_pushing_on():
    # Nose-up against the glass never reads level enough: no progress for
    # LANDING_NO_PROGRESS_S with the tail clear of the step stops it there,
    # not 8 s of full stick into the wall. Reading 12 deg it was never seen
    # settled off the top (TOP-OUT SETTLED, 2026-12-14): held standing ON
    # the flight, never counted on level ground.
    rig = Rig()
    rig.world.pitch_fn = bobbing_landing(on_glass_deg=12.0, glass_from=0.2)
    wall_at(rig, 2.7 + 0.6)
    marks = mark_phases(rig)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "top_out_unconfirmed" in stopped.value.detail
    assert not any(m[0] == "landing" for m in marks)
    _p, _i, x_held, _y, t_held = first(marks, "safe_stopped")
    assert x_held == pytest.approx(2.7 + 0.6, abs=0.02)
    reached = next(t for (t, _on, _vx, _w), (x, y, _v, _ww) in zip(rig.world.log, rig.world.track, strict=False)
                   if x >= 2.7 + 0.6 - 1e-6 and abs(y) < 0.6)
    assert t_held - reached <= LANDING_NO_PROGRESS_S + 1.0
    assert "ready" not in rig.adapter.states


def level_landing(deg=0.3):
    """Up: pitch_1129, but flight 1's landing reads `deg` above level -- the
    RL gait's flat top-out (2026-12-14 16:32: 0.0-0.7 deg)."""
    base = pitch_1129("up")

    def pitch(world):
        past = world.x - 2.7
        if abs(world.y) < 0.6 and 0.0 <= past < 1.5:
            return BIAS + deg
        return base(world)
    return pitch


async def test_blocked_level_and_settled_short_of_the_tail_bound_counts_off_the_flight():
    # 2026-12-14 16:32 (PICT 2F-3F flight 2, RL): level and settled walking
    # off, then blocked 0.42 m past the end -- 1 cm short of HIND_CLEAR_M --
    # and held standing on the flight. Seen settled with the centre past
    # BLOCKED_CLEAR_M, the hind feet are off the step: on the landing.
    rig = Rig()
    rig.world.pitch_fn = level_landing()
    wall_at(rig, 2.7 + 0.42)
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    assert not any(m[0] == "safe_stopped" for m in marks)
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert x_landing == pytest.approx(2.7 + 0.42, abs=0.02)
    assert "ready" not in rig.adapter.states


async def test_blocked_level_but_nearer_the_edge_than_half_the_body_is_still_held_on_the_flight():
    # The same flat top-out, blocked 0.30 m past: the hind feet may still be
    # on the last step whatever the body reads -- held standing on the flight.
    rig = Rig()
    rig.world.pitch_fn = level_landing()
    wall_at(rig, 2.7 + 0.30)
    marks = mark_phases(rig)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "blocked coming off" in stopped.value.detail
    assert not any(m[0] == "landing" for m in marks)
    assert "ready" not in rig.adapter.states


async def test_a_level_dip_shorter_than_the_hold_does_not_end_the_flight():
    # Flight 1 reads level for 0.08 m (~0.4 s at 0.2 m/s) at 85 % of its run.
    # No walk-on here, so only the continuous hold stands between the dip and
    # a flight ended 0.4 m short of its top.
    rig = Rig()
    rig.controller.config = StairsConfig(enabled=True, clear_top_m=0.0)
    rig.world.pitch_fn = pitch_1129("up", dip=(2.30, 2.38))
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert x_landing >= 2.7 + STRADDLE_M - 0.05


async def test_an_estop_on_the_last_flight_cuts_only_after_the_walk_on():
    rig = Rig()
    rig.world.pitch_fn = pitch_1129("up")
    rig.estop = False
    cut_at = []
    set_state = rig.adapter.set_state

    async def recording(target):
        if target == "emergency":
            cut_at.append((rig.world.x, len(rig.switched)))
        await set_state(target)
    rig.adapter.set_state = recording

    def press():
        rig.estop = True
        rig.controller.request_stop("estop")

    when(rig, lambda: rig.controller._index == 2 and rig.controller.on_flight, press)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.trigger == "estop"
    [(x, switched_before)] = cut_at
    assert x <= -STRADDLE_M   # level past the straddle: hind legs off the top step (TOP-OUT STOP)
    assert switched_before == 0 and [s[0] for s in rig.switched] == [1]


async def test_no_attitude_at_the_entry_refuses_the_climb_with_nothing_sent():
    rig = Rig()
    reads = []
    fresh = rig.world.odometry

    def first_only():
        reads.append(1)
        odom = fresh()
        return odom if len(reads) == 1 else Odometry(odom.x, odom.y, 0.0, odom.pitch, odom.yaw, age_s=5.0)
    rig.controller._odometry = first_only
    with pytest.raises(RuntimeError, match="no level baseline"):
        await run(rig)
    assert rig.adapter.streams == [] and rig.adapter.states == [] and rig.adapter.ratios == []
    assert rig.controller.engaged is False and rig.persisted[-1] is None


async def test_an_entry_that_is_not_level_ground_refuses_the_climb():
    rig = Rig()
    rig.world.pitch_fn = lambda _w: 15.0     # standing on a step
    with pytest.raises(RuntimeError, match="not level ground"):
        await run(rig)
    assert rig.adapter.streams == [] and rig.adapter.states == []


async def test_a_stop_while_the_baseline_is_taken_is_a_stop_at_the_entry():
    rig = Rig()
    rig.at(0.4, lambda: rig.controller.request_stop("estop"))
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "entry"
    assert rig.adapter.streams == [] and rig.adapter.states == []


async def test_the_guard_after_a_release_reads_level_against_the_baseline():
    # Held on flight 1, then walked off onto floor that reads -4.5 (the bias
    # plus 2): level against the baseline, so the guard clears.
    rig = Rig()
    rig.world.pitch_fn = pitch_1129("up")

    def take():
        rig.world.slow = 0.12
        rig.controller.request_stop("take_control")

    rig.at(6.0, take)
    with pytest.raises(StairsStopped):
        await run(rig)
    assert rig.controller.left_on_flight
    rig.world.pitch_fn = lambda _w: -4.5
    rig.world.x += 1.0
    for _ in range(8):
        await rig.controller._sleep(0.1)
        _ = rig.controller.left_on_flight   # reading it runs the guard's level timer
    assert not rig.controller.left_on_flight


def straddle_by_time(seconds):
    """11-29 in time, not distance: +13 deg for `seconds` after the body
    first passes flight 1's top, then the biased level floor."""
    base = pitch_1129("up")
    top = {}

    def pitch(world):
        if world.x >= 2.7 and abs(world.y) < 0.7:
            top.setdefault("t", world.clock.t)
            if world.clock.t - top["t"] < seconds:
                return 13.0
        return base(world)
    return pitch


async def test_a_ten_second_straddle_at_flight_speed_overruns_into_a_safe_stop():
    # At 0.2 m/s, 10 s of +13 is 2 m past the top: past the landing's
    # window (1.07 m here, WALK-ON) long before run + 1.0 + the walk-on, so
    # it holds standing there and calls for help.
    rig = Rig()
    rig.world.pitch_fn = straddle_by_time(10.0)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "landing_limit" in stopped.value.detail
    # Held standing: nothing that cuts, lies or sits.
    assert "balance_stand" in rig.adapter.states
    assert not {"emergency", "passive", "ready", "stand_down"} & set(rig.adapter.states)


async def test_a_ten_second_straddle_while_creeping_finishes_and_walks_on():
    # The robot barely advancing while its hind legs climb the last steps.
    rig = Rig()
    rig.world.pitch_fn = straddle_by_time(10.0)

    def creep():
        if rig.world.x >= 2.7:
            rig.world.slow = 0.3
            rig.at(rig.clock.t + 10.0, lambda: setattr(rig.world, "slow", 1.0))
        else:
            rig.at(rig.clock.t + 0.1, creep)
    rig.at(1.0, creep)
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    _p, _i, x_landing, _y, t_landing = first(marks, "landing")
    # Level once the straddle ends (~0.6 m past the top): stopped there, the
    # hind feet long off the step (TOP-OUT STOP), not 0.4 m further on.
    assert 2.7 + 0.6 - 0.1 <= x_landing < 2.7 + 0.6 + CLEAR_M - 0.1


async def test_stuck_on_a_flight_stops_and_holds_standing():
    rig = Rig()

    def jam():
        if rig.controller.on_flight:
            rig.world.slow = 0.0
        else:
            rig.at(rig.clock.t + 0.2, jam)

    rig.at(2.0, jam)

    def release():
        if rig.controller._phase == "safe_stopped":
            rig.controller.request_stop("take_control")
        else:
            rig.at(rig.clock.t + 0.5, release)

    rig.at(3.0, release)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and stopped.value.detail.startswith("stuck")
    assert rig.adapter.states == ["rl", "balance_stand"]


# --- the flight drive: the operator's remote drive (2026-12-13, PICT 2F-3F) -----------------
# Replaced the 2026-12-12/13 trim tests (the yaw cap, flight_steer's slowing,
# the in-place/slowed straighten and its timeout): the controller drove that
# way on 12-13 and drifted 11-17 deg, stalled and shook; the operator's own
# climb held full stick and put the heading back with firm bursts.


def driving(rig):
    """(vx, vyaw) sent while the robot's feet are on a flight and it walks."""
    return [(vx, vyaw) for _t, on, vx, vyaw in rig.world.log if on and vx > 0.0]


def when_on_flight(rig, fn):
    when(rig, lambda: rig.controller.on_flight, fn, every=0.1)


async def test_on_a_flight_forward_is_steady_while_off_heading():
    rig = Rig()
    when_on_flight(rig, lambda: setattr(rig.world, "yaw", rig.world.yaw + math.radians(15.0)))
    await run(rig)
    sent = driving(rig)
    # Full speed the whole way, bursts or not: no slowing for heading error.
    assert sent and {round(vx, 6) for vx, _ in sent} == {0.64}
    assert any(vyaw != 0.0 for _, vyaw in sent)


async def test_a_flight_burst_is_all_or_nothing_in_both_directions():
    rig = Rig()
    when_on_flight(rig, lambda: setattr(rig.world, "yaw", rig.world.yaw + math.radians(12.0)))
    rig.at(14.0, lambda: setattr(rig.world, "yaw", rig.world.yaw - math.radians(16.0)))
    await run(rig)
    turns = {round(vyaw, 6) for _, vyaw in driving(rig)}
    # Nothing between 0 and the burst rate: no trims, no duty-cycled pulses.
    assert turns == {0.0, -0.6, 0.6}


def test_a_burst_starts_past_8_deg_and_holds_until_within_2():
    rig = Rig()
    c = rig.controller
    deg = math.radians

    def burst(off, lateral):
        rig.clock.t += 1.0          # a held reading: the filter has caught up
        return c._flight_burst(0, off, lateral)
    assert burst(deg(7.5), 0.0) == 0.0          # under 8: nothing at all
    assert burst(deg(8.5), 0.0) == -0.6         # left of the line: turn right, the whole burst
    assert burst(deg(4.0), 0.0) == -0.6         # held ...
    assert burst(deg(2.5), 0.0) == -0.6
    assert burst(deg(1.5), 0.0) == 0.0          # ... until within 2
    assert burst(deg(6.0), 0.0) == 0.0          # and not again under 8
    assert burst(deg(-9.0), 0.0) == 0.6         # the other way
    assert burst(deg(1.0), 0.0) == 0.0          # past the line: ended
    # Lateral: 0.2 m left of the axis, square to it -- the line steered for
    # bends 10 deg towards the axis: a burst right, held until 2 deg of the bend.
    assert burst(0.0, 0.2) == -0.6
    assert burst(deg(-8.5), 0.18) == 0.0
    assert burst(deg(-8.5), 0.1) == 0.0         # still bent until within 0.05 m
    assert c._lateral_bend == 1.0
    # Within 0.05 m: the bend is off and the line leans 30 deg/m x 0.04 m =
    # 1.2 deg towards the axis (CENTRE LINE, 2026-12-13), so -9.5 deg off
    # (10.7 from the line steered for) bursts back, where -8.5 did before.
    assert burst(deg(-9.5), 0.04) == 0.6        # on the axis: back to the flight's line
    assert c._lateral_bend == 0.0


def test_the_gaits_rock_does_not_fire_bursts_a_real_drift_does():
    # 2026-12-13: the raw heading swung +-8 deg with every step and 1.0 rad/s
    # bursts chased it left and right every half second (NATURAL WALK).
    rig = Rig()
    c = rig.controller
    deg = math.radians
    sent = []
    for k in range(60):                       # 6 s at 10 Hz, rocking +-9 deg at ~1.7 Hz
        rig.clock.t += 0.1
        sent.append(c._flight_burst(0, deg(9.0 * math.sin(k * 1.05)), 0.0))
    assert set(sent) == {0.0}
    for k in range(30):                       # a real 12 deg drift, rocking on top
        rig.clock.t += 0.1
        sent.append(c._flight_burst(0, deg(12.0 + 6.0 * math.sin(k * 1.05)), 0.0))
    assert -0.6 in sent[60:]


async def test_the_burst_rate_is_configured_and_signed_by_yaw_sign():
    from dataclasses import replace
    rig = Rig()
    rig.controller.config = replace(rig.controller.config, flight_burst_wz=0.8, yaw_sign=-1.0)
    rig.world.turn_gain = -1.0                # this robot turns clockwise for a positive command
    when_on_flight(rig, lambda: setattr(rig.world, "yaw", rig.world.yaw + math.radians(12.0)))
    await run(rig)
    sent = driving(rig)
    assert {round(-vyaw, 6) for _, vyaw in sent} == {0.0, 0.8}   # the robot turned back right
    assert rig.switched                                           # and climbed on


async def test_the_descent_holds_the_slower_constant():
    rig = Rig("down")
    await run(rig, "down")
    sent = driving(rig)
    assert sent and {round(vx, 6) for vx, _ in sent} == {sc.DESCEND_VX}
    assert rig.controller.config.descend_vx == pytest.approx(0.2)
    assert rig.switched


async def test_forty_degrees_off_the_line_stops_and_holds_standing():
    rig = Rig()
    when_on_flight(rig, lambda: setattr(rig.world, "yaw", rig.world.yaw + math.radians(41.0)))
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "deg off the flight" in stopped.value.detail
    assert rig.adapter.states == ["rl", "balance_stand"]


async def test_thirty_degrees_off_the_line_is_turned_back_not_stopped():
    rig = Rig()
    when_on_flight(rig, lambda: setattr(rig.world, "yaw", rig.world.yaw - math.radians(30.0)))
    await run(rig)
    assert rig.switched and rig.adapter.states == ["rl", "walk"]


async def test_no_height_change_on_the_flight_stops_even_while_moving():
    rig = Rig()
    when_on_flight(rig, lambda: setattr(rig.world, "z_frozen", True))
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "height unchanged" in stopped.value.detail
    assert rig.adapter.states == ["rl", "balance_stand"]


async def test_slow_but_rising_on_the_flight_is_not_stuck():
    # 3 cm along per 1.2 s: what the old along-the-line rule called stuck.
    rig = Rig()

    def slow():
        rig.world.slow = 0.15
        rig.at(rig.clock.t + 8.0, lambda: setattr(rig.world, "slow", 1.0))
    when_on_flight(rig, slow)
    await run(rig)
    assert rig.switched and rig.adapter.states == ["rl", "walk"]


async def test_a_stop_on_the_slower_descent_finishes_it_within_a_deadline_scaled_to_it():
    # The descent's watchdog and a finishing deadline expect the descent's
    # own speed (climb_speed_mps x descend_vx / vx), not the climb's.
    rig = Rig("down")
    seen = []
    when_on_flight(rig, lambda: seen.append(rig.controller.request_stop("low_battery")))
    with pytest.raises(StairsStopped) as stopped:
        await run(rig, "down")
    assert stopped.value.where == "landing" and stopped.value.trigger == "low_battery"
    assert seen[0].deferred and seen[0].deadline_s > 2.7 / 0.2 * 2   # longer than the climb's
    assert rig.controller._flight_speed_mps() == pytest.approx(0.2 * 0.2 / 0.64)


# --- 2026-12-13 21:44, PICT 2F-3F (hybrid): the landing behind the glass -------------------


async def test_off_the_top_it_stops_once_the_hind_feet_are_clear_short_of_the_glass():
    # TOP-OUT STOP. Off the top at along 3.31/3.30 the robot walked on at the
    # landing's speed to 0.61 m past the end and stopped there blocked, its
    # nose on the glass -- no room left for the landing's turn. Now: level,
    # and the centre HIND_CLEAR_M + TOP_OUT_MARGIN_M past the end -- stop.
    rig = Rig()
    rig.world.pitch_fn = bobbing_landing()
    wall_at(rig, 2.7 + 0.61)
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert 2.7 + HIND_CLEAR_M <= x_landing <= 2.7 + HIND_CLEAR_M + 0.05 + 0.08
    # Never reached the glass.
    assert max(x for x, y, _v, _w in rig.world.track if abs(y) < 0.6) < 2.7 + 0.61 - 0.03


async def test_a_top_out_that_ends_against_the_glass_is_recorded_for_the_landings_line_up():
    # The blocked stop stays the safety net -- and says so: where it ended,
    # blocked, and the odometry there, for the landing's line-up (FlightEnd).
    rig = Rig()
    rig.world.pitch_fn = bobbing_landing(on_glass_deg=12.0, glass_from=0.2)
    wall_at(rig, 2.7 + 0.35)
    seen = []
    when(rig, lambda: rig.controller._phase == "landing",
         lambda: seen.append(rig.controller.flight_end))
    release_any_hold(rig)
    with pytest.raises(StairsStopped):
        # Pressed 0.35 m past the end: the hind feet still on the step --
        # never a stop on level ground; held standing.
        await run(rig)
    assert not seen
    # Against the glass with the hind feet clear and the body seen settled
    # walking off the top (TOP-OUT SETTLED): a blocked stop on level ground.
    # (The glass between the hind-clear minimum and the bound; a long
    # walk-on so nothing else ends the flight first.)
    import dataclasses
    rig2 = Rig()
    rig2.controller.config = dataclasses.replace(rig2.controller.config, clear_top_m=1.0)
    rig2.world.pitch_fn = bobbing_landing()
    wall_at(rig2, 2.7 + 0.45)
    ends = []
    when(rig2, lambda: rig2.controller._phase == "landing", lambda: ends.append(rig2.controller.flight_end))
    release_any_hold(rig2)
    await run(rig2)
    [end] = ends[:1]
    assert end.segment == 0 and end.blocked and end.past_m == pytest.approx(0.45, abs=0.03)


async def test_going_down_the_walk_off_still_clears_the_hind_feet_and_stops_there():
    # The same rule at the foot of a descent: never short of the hind feet
    # off the last step, and no longer the 0.4 m walk-on beyond level.
    rig = Rig("down")
    rig.world.pitch_fn = pitch_1129("down")
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig, "down")
    _p, _i, x_landing, _y, _t = first(marks, "landing")
    assert 2.7 + HIND_CLEAR_M <= x_landing <= 2.7 + HIND_CLEAR_M + 0.05 + 0.1


async def test_a_line_up_walk_pressed_against_the_landings_side_stops_blocked_within_seconds():
    # BLOCKED: the line-up's 1.19 m walk met the landing's side after 1.23 m
    # and pushed there ~20 s until its deadline. Now: no 4 cm in 2 s while
    # commanded -- stopped, and a distinct "blocked" error.
    from stair_align import Straight
    rig = Rig()
    wall_at(rig, -0.2 + 0.5)
    t0 = rig.clock.t
    with pytest.raises(RuntimeError, match="blocked") as blocked:
        await rig.controller.run_primitives((Straight(1.19),))
    assert type(blocked.value).__name__ == "LineUpBlocked" and blocked.value.move == "forward"
    walk_s = 0.5 / (0.64 * sc.ALIGN_SPEED_FACTOR * rig.world.scale)
    assert rig.clock.t - t0 <= walk_s + sc.ALIGN_NO_PROGRESS_S + 1.0
    assert rig.world.v == (0.0, 0.0, 0.0)


async def test_a_line_up_turn_that_does_not_turn_stops_blocked_within_seconds():
    from stair_align import TurnInPlace
    rig = Rig()
    rig.world.turn_gain = 0.0
    t0 = rig.clock.t
    with pytest.raises(RuntimeError, match="blocked") as blocked:
        await rig.controller.run_primitives((TurnInPlace(math.radians(90.0), math.radians(90.0)),))
    assert blocked.value.move == "turn" and blocked.value.turn_sign == 1.0
    assert rig.clock.t - t0 <= sc.ALIGN_NO_PROGRESS_S + 1.0


async def test_a_flight_sliding_towards_the_rail_is_steered_back_towards_its_centre_line():
    # CENTRE LINE: flight 1 ran +0.10..+0.18 m left of its axis while the
    # heading rocked -9..+4 deg with the gait, steered on heading alone --
    # the lateral never reached the 0.15 m bend for long, and the operator
    # saw it bump the rail twice. Here: 0.10 m left, the body sliding a
    # further 1.5 cm/s towards the rail, the odometry's yaw rocking +-8 deg
    # with the gait. The old steering let it slide to 0.17 m; the lean
    # towards the centre line holds it near the middle.
    rig = Rig(y=0.10)
    step = rig.world.step

    def sliding(dt):
        step(dt)
        w = rig.world
        if 0.0 < w.x < 2.7 and abs(w.y) < 0.6 and w.v[0] > 0:
            w.y += 0.015 * dt
    rig.world.step = sliding
    straight = rig.world.odometry

    def rocking():
        o = straight()
        rock = math.radians(8.0) * math.sin(2 * math.pi * rig.clock.t / 0.8)
        return sc.Odometry(x=o.x, y=o.y, z=o.z, pitch=o.pitch, yaw=o.yaw + rock, age_s=o.age_s)
    rig.controller._odometry = rocking
    marks = mark_phases(rig)
    release_any_hold(rig)
    await run(rig)
    lateral = [y for x, y, _vx, _w in rig.world.track if 0.0 <= x <= 2.7 and abs(y) < 0.6]
    assert lateral and max(lateral) <= 0.11
    assert first(marks, "landing")


async def test_a_top_out_that_bobs_over_the_climb_pitch_stops_with_its_hind_feet_clear_not_at_the_glass():
    # TOP-OUT STOP, the 21:44 run: off the top the body bobbed over
    # CLIMB_PITCH_DEG now and then, so it never settled for LEVEL_HOLD_S,
    # the walk-on never began, and it walked on until the glass 0.61 m past
    # the end stopped it -- no room left to turn. dc3f84d stopped it at the
    # 0.48 m bound on one reading under CLIMB_PITCH_DEG and counted it level.
    # Now (TOP-OUT SETTLED, 2026-12-14) a body never seen settled is never
    # counted off the flight: it stops (here the glass, within seconds) and
    # holds standing on the flight -- never laid down.
    rig = Rig()
    base = pitch_1129("up")

    def pitch(world):
        past = world.x - 2.7
        if abs(world.y) < 0.6 and 0.0 <= past < 1.5:
            return BIAS + 5.0 + 6.0 * math.sin(7 * world.clock.t)
        return base(world)
    rig.world.pitch_fn = pitch
    wall_at(rig, 2.7 + 0.61)
    marks = mark_phases(rig)
    release_any_hold(rig)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    assert stopped.value.where == "flight" and "top_out_unconfirmed" in stopped.value.detail
    assert not any(m[0] == "landing" for m in marks)
    _p, _i, x_held, _y, _t = first(marks, "safe_stopped")
    assert 2.7 + HIND_CLEAR_M <= x_held <= 2.7 + 0.61 + 1e-6
    assert rig.adapter.states[-1] == "balance_stand" and "ready" not in rig.adapter.states


async def test_every_climb_is_rl_and_puts_the_robot_back_in_walk():
    # Stairs are always RL (0.0.50, operator's call 2026-12-14): no config,
    # step or run chooses another gait for a flight.
    assert not hasattr(sc.StairsConfig(), "gait")
    rig = Rig()
    await run(rig)
    assert rig.adapter.states == ["rl", "walk"]
    assert rig.adapter.streams and all(gait == "rl" for _steps, gait in rig.adapter.streams)


# --- RE-ANCHORING ON A LANDING (2026-12-14): descents, lost, long walks -------------------
# In the stairs simulator (tests/stairs_sim.py): the geometry frame is the
# lower floor's (the World's truth), the localiser answers in the active
# floor's frame (the UPPER one throughout a descent, until the switch).


def _sim_walk(make_config, direction="down", anchor="placement"):
    import stairs_sim as S
    if direction == "down":
        sim = S.Sim(make_config, "controller", start=S.top_of_flight_two(), level=S.LEVELS[2], floor=S.UPPER)
        the_plan = S.plan_down(anchor=anchor)
    else:
        sim = S.Sim(make_config, "controller", start=S.foot_of_flight_one())
        the_plan = S.plan_up(anchor=anchor)
    c = sim.controller
    c._plan, c._segs = the_plan, sc.segments_of(the_plan)
    c._anchor(the_plan, sim.world.odometry())
    return sim, c, the_plan


def _on_the_landing(sim):
    """Put the truth (and odometry with it, exactly) on PICT's landing."""
    import stairs_sim as S
    w = sim.world
    (_k, s, e) = S.PATH[1]
    w.set_map_pose(*(lambda p: p if w.floor == S.LOWER else sc.carry(p, w.top_anchor, S.EXIT))(
        ((s[0] + e[0]) / 2, (s[1] + e[1]) / 2, 0.3)))


def _believed_off(c, sim, dx=0.0, dy=0.0):
    """Shift what the controller believes by (dx, dy) in the geometry frame."""
    tx, ty, dyaw = c._t_odom
    c._t_odom = (tx + dx, ty + dy, dyaw)


def _err(c, sim):
    w = sim.world
    x, y, _ = c._geometry_pose(sim.world.odometry())
    return math.hypot(x - w.x, y - w.y)


def test_a_descent_takes_a_sound_map_fix_carried_through_its_anchor(make_config):
    # The localiser is in the UPPER floor's frame all the way down: its fix is
    # carried into the geometry (lower) frame through the descent's anchor,
    # never used as it stands.
    sim, c, _p = _sim_walk(make_config, "down")
    _on_the_landing(sim)
    _believed_off(c, sim, 0.3, -0.2)
    assert _err(c, sim) == pytest.approx(math.hypot(0.3, 0.2), abs=0.01)
    assert c._apply_fix(sim.world.odometry()) is True
    assert _err(c, sim) < 0.01


def test_a_descent_on_an_assumed_anchor_takes_no_map_fix(make_config):
    # No usable placement: the upper -> lower carry is a guess, and a fix
    # through it would be too.
    sim, c, the_plan = _sim_walk(make_config, "down", anchor="none")
    assert the_plan.anchor_source == "assumed"
    _on_the_landing(sim)
    before = c._t_odom
    assert c._apply_fix(sim.world.odometry()) is False
    assert c._t_odom == before


def test_no_map_fix_once_the_floor_is_not_the_one_the_fix_was_carried_from(make_config):
    import stairs_sim as S
    sim, c, _p = _sim_walk(make_config, "down")
    _on_the_landing(sim)
    _believed_off(c, sim, 0.3)
    sim.world.floor = S.LOWER          # the localiser is on another floor's map now
    assert c._apply_fix(sim.world.odometry()) is False


def test_the_fix_limit_grows_with_the_walk_since_the_last_anchor(make_config):
    # COEX 30 steps: a valid 0.52 m landing fix was refused at a flat 0.5 m.
    sim, c, _p = _sim_walk(make_config, "up")
    _believed_off(c, sim, 0.0, 0.52)
    assert c._apply_fix(sim.world.odometry()) is False     # nothing walked: 0.5 m stands
    w = sim.world
    for _ in range(50):                                      # ~10 m of odometry (in place: truth goes too)
        w.move(0.1, 0.0)
        c._fresh_odometry()
        w.move(-0.1, 0.0)
        c._fresh_odometry()
    _believed_off(c, sim, 0.0, 0.0)
    assert c.fix_limit_m() > 0.6
    assert c._apply_fix(w.odometry()) is True
    assert _err(c, sim) < 0.01
    # ...and the anchor restarts the count: a 0.52 m jump right after is refused again.
    _believed_off(c, sim, 0.0, 0.52)
    assert c._apply_fix(w.odometry()) is False


def test_standing_jitter_does_not_grow_the_fix_limit(make_config):
    sim, c, _p = _sim_walk(make_config, "up")
    w = sim.world
    for k in range(2000):                                    # a long hold, odometry jittering 2 cm
        w.ox += 0.02 if k % 2 else -0.02
        c._fresh_odometry()
    assert c.fix_limit_m() == sc.FIX_JUMP_LIMIT_M


def test_a_short_walk_keeps_the_base_fix_limit(make_config):
    # PICT's 12-step flights: nothing measured there asks for more than 0.5 m.
    sim, c, _p = _sim_walk(make_config, "up")
    w = sim.world
    for _ in range(25):                                      # ~5 m
        w.move(0.1, 0.0)
        c._fresh_odometry()
        w.move(-0.1, 0.0)
        c._fresh_odometry()
    assert 4.5 < c._walked_m < 5.5 and c.fix_limit_m() == sc.FIX_JUMP_LIMIT_M


def test_the_fix_limit_is_capped(make_config):
    sim, c, _p = _sim_walk(make_config, "up")
    w = sim.world
    for _ in range(250):                                     # ~50 m
        w.move(0.1, 0.0)
        c._fresh_odometry()
        w.move(-0.1, 0.0)
        c._fresh_odometry()
    _believed_off(c, sim, 0.0, sc.FIX_JUMP_MAX_M + 0.05)
    assert c._apply_fix(w.odometry()) is False


def test_a_fix_whose_heading_disagrees_with_dead_reckoning_is_refused(make_config):
    sim, c, _p = _sim_walk(make_config, "up")
    o = sim.world.odometry()
    x, y, yaw = c._geometry_pose(o)
    off = math.radians(sc.FIX_HEADING_LIMIT_DEG + 5)
    c._position = lambda: SimpleNamespace(x_m=x, y_m=y, heading_deg=math.degrees(yaw + off),
                                          quality="localized", freshness="live")
    assert c._apply_fix(o) is False


class _RecordingAligner:
    can_detect = True

    def __init__(self):
        self.calls = []

    def landing_space(self, plan, i):
        return "space"

    async def align(self, prior, **kw):
        frame = kw.get("detect_frame")
        self.calls.append((prior.direction, kw.get("detect"), frame() if callable(frame) else None))
        return SimpleNamespace(note=lambda label: label, standoff_m=0.5, source="map")


async def _landing_line_up(c, the_plan):
    c.aligner = _RecordingAligner()
    nxt = [s for s in c._segs if s.kind == "flight"][1]
    await c._align_landing(1, nxt)
    return c.aligner.calls


async def test_a_descents_landing_line_up_detects_in_the_odometry_frame(make_config):
    # The map frame on a descent is the UPPER floor's, not the geometry's:
    # the detector is asked in the odometry frame from the line-up's own pose.
    sim, c, the_plan = _sim_walk(make_config, "down")
    _on_the_landing(sim)
    [(direction, detect, frame)] = await _landing_line_up(c, the_plan)
    assert direction == "down" and detect is True
    name, here = frame
    assert name == "odom" and here == pytest.approx(c._geometry_pose(sim.world.odometry()), abs=1e-9)


async def test_lost_going_up_the_landing_line_up_detects_in_the_odometry_frame(make_config):
    sim, c, the_plan = _sim_walk(make_config, "up")
    c._position = lambda: SimpleNamespace(x_m=0, y_m=0, heading_deg=0, quality="lost", freshness="held")
    [(direction, detect, frame)] = await _landing_line_up(c, the_plan)
    assert direction == "up" and detect is True and frame[0] == "odom" and frame[1] is not None


async def test_localised_going_up_the_landing_line_up_detects_in_the_map_frame(make_config):
    sim, c, the_plan = _sim_walk(make_config, "up")
    [(direction, detect, frame)] = await _landing_line_up(c, the_plan)
    assert detect is True and frame is None


async def test_a_controller_descent_re_anchors_on_the_landing_from_the_drop_edge(make_config):
    # PICT walked down: the lower flight's drop edge is seen from the landing
    # (in the odometry frame) and the walk ends on the lower floor.
    import stairs_sim as S
    sim = S.Sim(make_config, "controller", start=S.top_of_flight_two(), level=S.LEVELS[2], floor=S.UPPER)
    task = sim.start(S.plan_down())
    # Real time, not a count of loop turns: the line-up's planning runs in a
    # thread, and a slow host (the Jetson) needs more turns for it.
    started = time.monotonic()
    while not task.done() and time.monotonic() - started < 120.0:
        await asyncio.sleep(0)
    assert task.done(), "the descent is still walking after 120 s of real time"
    task.result()
    assert sim.world.floor == S.LOWER and not sim.world.on_flight()
    assert any(frame == "odom" and det is not None and det["direction"] == "down" for frame, det in sim.link.answers)


async def test_a_line_up_turn_counts_no_progress_only_after_its_first_drive_has_started():
    # 2026-12-14 18:27-18:31, three look poses: each move's first drive
    # switched the robot into RL ("drive channel: joy (rl)"), which runs
    # inside that drive call, and the turn's 2 s no-progress clock was
    # already running -- "blocked -- the turn made under 3.0 deg in 2 s,
    # +32.1 deg still to go", every time, before the robot had moved.
    from stair_align import TurnInPlace, Straight
    rig = Rig()
    driver = rig.controller._driver
    real = driver.set_velocity
    switched = []

    async def switching_first(velocity, gait, *a, **kw):
        if not switched and any(abs(c) > 0 for c in velocity):
            switched.append(rig.clock.t)
            rig.clock.t += 3.0            # the gait switch: standing, nothing moves
        return await real(velocity, gait, *a, **kw)

    driver.set_velocity = switching_first
    await rig.controller.run_primitives((TurnInPlace(math.radians(30.0), math.radians(30.0)),))
    assert switched
    assert abs(math.degrees(rig.world.yaw) - 30.0) < 3.0

    rig2 = Rig()
    driver2 = rig2.controller._driver
    real2 = driver2.set_velocity
    switched2 = []

    async def switching_first2(velocity, gait, *a, **kw):
        if not switched2 and any(abs(c) > 0 for c in velocity):
            switched2.append(rig2.clock.t)
            rig2.clock.t += 3.0
        return await real2(velocity, gait, *a, **kw)

    driver2.set_velocity = switching_first2
    await rig2.controller.run_primitives((Straight(-0.40),))
    assert switched2
    assert rig2.world.x == pytest.approx(-0.2 - 0.40, abs=0.05)


# --- SHORT FLIGHTS (2026-12-16): the body walks the flight flat ------------------------


async def test_a_flight_the_body_walks_flat_ends_by_height_not_no_climb():
    """The RL gait can keep the body within a few degrees on a short flight:
    the height (odometry z) is then what says it climbed, and the flight ends
    on level ground and the run as usual (spec 2026-12-16 short flights)."""
    rig = Rig()
    rig.world.pitch_fn = lambda world: 3.0 if world.on_flight_xy() else 0.0
    await run(rig)
    assert rig.world.x < 0.0 and abs(rig.world.y - 1.2) < 0.25
    [(floor, _pose, _internal)] = rig.switched
    assert floor == 1


def test_height_moved_is_false_without_heights():
    assert sc._height_moved(SimpleNamespace(z=0.0), SimpleNamespace(z=0.09), sc.CLIMB_DZ_M)
    assert sc._height_moved(SimpleNamespace(z=0.0), SimpleNamespace(z=-0.09), sc.CLIMB_DZ_M)
    assert not sc._height_moved(SimpleNamespace(z=0.0), SimpleNamespace(z=0.05), sc.CLIMB_DZ_M)
    assert not sc._height_moved(SimpleNamespace(z=None), SimpleNamespace(z=1.0), sc.CLIMB_DZ_M)
    assert not sc._height_moved(SimpleNamespace(z=float("nan")), SimpleNamespace(z=1.0), sc.CLIMB_DZ_M)
    assert not sc._height_moved(None, SimpleNamespace(z=1.0), sc.CLIMB_DZ_M)
