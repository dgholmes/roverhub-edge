"""NavSupervisor: whether Nav2 may drive, and the loop that lets it.

The supervisor is the only thing between Nav2's /cmd_vel and the robot, so the
refusals are pinned one by one, and the loop's three promises with them: a
refusal stops the drive before anything else is awaited, a stale sample is a
stop and never a repeat, and a refusal that clears does not restart a goal on
its own -- a person sends a new one (`arm()`).

Real SafetyManager, real JoyDriver (over test_joy_driver's FakeLink), real
`main._LatestState`; the drive and the nav link are recording fakes. The loop
runs on the real event loop with a short period.
"""
import asyncio

import pytest

from drive_channel import DriveChannel
from joy_driver import JoyDriver
from main import _LatestState
from nav_link import CmdVel
from nav_supervisor import NAV_OWNER_PREFIX, NavSupervisor
from safety_manager import SafetyManager
from shared.schemas.robot_state import RobotPosition
from test_joy_driver import FakeLink as FakeJoyLink
from velocity_driver import VelocityDriver

PERIOD_S = 0.001
FORWARD = CmdVel(vx=0.3, vy=0.0, wz=0.1, captured_at=0.0)


class Clock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeNavLink:
    """NavLink's surface the supervisor reads: the latest sample, and cancel."""

    def __init__(self, log):
        self.last_cmd_vel = None
        self.cancels = 0
        self._log = log

    async def cancel_goal(self):
        self.cancels += 1
        self._log.append(("cancel",))
        return True


class FakeDrive:
    """DriveChannel's surface: records every call in the shared log."""

    mode = "joy"

    def __init__(self, log, on_set=None):
        self.sets = []
        self.stops = 0
        self._log = log
        self._on_set = on_set

    async def set_velocity(self, velocity, gait, *, speed_ratio=None, sdk_state=None):
        self.sets.append((tuple(velocity), gait, speed_ratio, sdk_state))
        self._log.append(("set", tuple(velocity)))
        if self._on_set is not None:
            self._on_set(len(self.sets))
        return True

    async def stop(self):
        self.stops += 1
        self._log.append(("stop",))


class FakePosition:
    def __init__(self, quality="localized"):
        self.quality = quality
        self.fault = None  # an exception to raise instead of answering

    def get_position(self):
        if self.fault is not None:
            raise self.fault
        return RobotPosition(
            x_m=1.0, y_m=2.0, heading_deg=0.0, provider="slam",
            quality=self.quality, freshness="live", updated_at="2026-11-10T00:00:00+00:00",
        )


class Battery:
    def __init__(self, percent=80.0):
        self.percent = percent

    def read(self):
        return self.percent


class StrictAdapter:
    """Raises on ANY attribute access, after noting it where a swallowed
    exception cannot hide it."""

    def __init__(self, touched):
        object.__setattr__(self, "_touched", touched)

    def __getattribute__(self, name):
        object.__getattribute__(self, "_touched").append(name)
        raise AssertionError(f"the adapter was touched: {name}")


def walking_state():
    state = _LatestState()
    state.update("walk", "MANUAL", "walk", "quad")
    return state


class Rig:
    def __init__(self, make_config, *, drive=None, link=None, joy=None, joy_link=None,
                 on_set=None, clock=None, **config):
        self.log: list = []
        self.clock = clock or Clock()
        self.safety = SafetyManager(make_config(**{
            "safety_min_battery_pct": 15.0, "safety_drive_floor_battery_pct": 5.0, **config,
        }))
        self.position = FakePosition()
        self.joy_link = joy_link or FakeJoyLink()
        self.touched: list = []
        self.joy = joy or JoyDriver(self.joy_link, StrictAdapter(self.touched), watchdog_timeout_s=1.0)
        self.state = walking_state()
        self.battery = Battery()
        self.link = link or FakeNavLink(self.log)
        self.drive = drive if drive is not None else FakeDrive(self.log, on_set)
        self.sup = NavSupervisor(
            self.link, self.drive, self.safety, self.position, self.joy, self.state,
            self.battery.read, cmd_vel_stale_ms=300, clock=self.clock, period_s=PERIOD_S,
        )

    def fresh(self, sample=FORWARD):
        self.link.last_cmd_vel = CmdVel(sample.vx, sample.vy, sample.wz, captured_at=self.clock())


@pytest.fixture
def rig(make_config):
    def _make(**kwargs):
        return Rig(make_config, **kwargs)
    return _make


async def wait_for(predicate, timeout=2.0):
    deadline = asyncio.get_running_loop().time() + timeout
    while not predicate():
        if asyncio.get_running_loop().time() > deadline:
            raise AssertionError("condition never became true")
        await asyncio.sleep(PERIOD_S)


class Running:
    """Runs sup.run() as a task for the body of an `async with`."""

    def __init__(self, sup):
        self.sup = sup
        self.stop_event = asyncio.Event()

    async def __aenter__(self):
        self.task = asyncio.create_task(self.sup.run(self.stop_event))
        return self

    async def __aexit__(self, *exc):
        self.stop_event.set()
        await asyncio.wait_for(self.task, timeout=2.0)


# --- may_drive: each refusal, in order ----------------------------------------


def test_may_drive_allows_a_healthy_robot(rig):
    assert rig().sup.may_drive() is None


def test_may_drive_refuses_while_estop_is_latched(rig):
    r = rig()
    r.safety.trigger_estop()
    assert r.sup.may_drive() == "estop"


def test_may_drive_refuses_when_an_operator_holds_control(rig):
    r = rig()
    r.safety.acquire_control("operator-dev")
    assert r.sup.may_drive() == "operator_has_control"


def test_may_drive_refuses_when_a_mission_holds_control(rig):
    r = rig()
    r.safety.acquire_control("mission:run-1")
    assert r.sup.may_drive() == "operator_has_control"


def test_may_drive_allows_its_own_nav_owner(rig):
    # control_owner == "nav:<goal_id>" is the supervisor's own hold, not a rival
    r = rig()
    r.safety.acquire_control(f"{NAV_OWNER_PREFIX}goal-7")
    assert r.sup.may_drive() is None


def test_may_drive_refuses_below_the_drive_floor(rig):
    r = rig()
    r.battery.percent = 4.0
    assert r.sup.may_drive() == "battery_critical"      # 4.0 pct, floor 5


def test_may_drive_allows_between_the_floor_and_the_new_work_threshold(rig):
    # Driving is the drive-home tier: 10% is under SAFETY_MIN_BATTERY_PCT (new
    # work) but over the floor. Refusing to START a goal there is Task 8's job.
    r = rig()
    r.battery.percent = 10.0
    assert r.sup.may_drive() is None


def test_may_drive_refuses_an_unknown_battery(rig):
    r = rig()
    r.battery.percent = None
    assert r.sup.may_drive() == "battery_unknown"


def test_may_drive_ignores_the_battery_when_gating_is_off(rig):
    # SAFETY_MIN_BATTERY_PCT=0 is the gRPC-only host's explicit opt-out.
    r = rig(safety_min_battery_pct=0.0)
    r.battery.percent = None
    assert r.sup.may_drive() is None


def test_may_drive_refuses_when_position_quality_is_lost(rig):
    r = rig()
    r.position.quality = "lost"
    assert r.sup.may_drive() == "localization_lost"


def test_may_drive_allows_an_estimated_position(rig):
    r = rig()
    r.position.quality = "estimated"
    assert r.sup.may_drive() is None


def test_may_drive_refuses_when_joy_is_unusable(rig):
    # unusable_reason returns "remote active" -> refuse; never fall back to grpc
    r = rig()
    r.joy_link.remote = True
    assert r.sup.may_drive() == "joy_unusable: remote active"


def test_may_drive_refuses_a_wheel_robot_through_joy(rig):
    r = rig()
    r.state.update("wheel_loco", "MANUAL", "wheel_loco", "wheel")
    assert r.sup.may_drive() == "joy_unusable: wheel robot"


def test_may_drive_reports_the_first_refusal_in_order(rig):
    r = rig()
    r.joy_link.remote = True
    r.position.quality = "lost"
    r.battery.percent = None
    r.safety.acquire_control("operator-dev")
    r.safety.trigger_estop()
    assert r.sup.may_drive() == "estop"
    r.safety.clear_estop()
    assert r.sup.may_drive() == "operator_has_control"
    r.safety.release_control()
    assert r.sup.may_drive() == "battery_unknown"
    r.battery.percent = 50.0
    assert r.sup.may_drive() == "localization_lost"
    r.position.quality = "localized"
    assert r.sup.may_drive() == "joy_unusable: remote active"


def test_construction_refuses_a_drive_channel_that_is_not_joy(make_config):
    # Under `auto` an unusable /joy falls back to gRPC silently; nav must not.
    r = Rig(make_config)
    for mode in ("auto", "grpc"):
        drive = FakeDrive([])
        drive.mode = mode
        with pytest.raises(ValueError, match="DRIVE_CHANNEL=joy"):
            NavSupervisor(r.link, drive, r.safety, r.position, r.joy, r.state, r.battery.read)


# --- run(): the loop ------------------------------------------------------------


async def test_run_drives_nothing_until_armed(rig):
    r = rig()
    r.fresh()
    async with Running(r.sup):
        await asyncio.sleep(20 * PERIOD_S)
    assert r.drive.sets == []


async def test_run_forwards_a_fresh_sample_at_full_ratio_in_walk(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 3)
    # speed_ratio=100: Nav2 commands absolute m/s; the operator's setting is not its.
    assert r.drive.sets[0] == ((0.3, 0.0, 0.1), "walk", 100, "walk")


async def test_run_stops_the_drive_within_one_tick_of_a_refusal(rig):
    # estop raised mid-loop -> drive.stop() awaited before any further set_velocity
    holder = {}

    def estop_on_third(count):
        if count == 3:
            holder["rig"].safety.trigger_estop()

    r = rig(on_set=estop_on_third)
    holder["rig"] = r
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: r.drive.stops >= 1)
        await asyncio.sleep(10 * PERIOD_S)
    assert len(r.drive.sets) == 3
    assert r.log[3] == ("stop",)
    assert r.sup.refusal == "estop"


async def test_run_cancels_the_goal_on_refusal(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.safety.acquire_control("operator-dev")
        await wait_for(lambda: r.link.cancels >= 1)
        await asyncio.sleep(10 * PERIOD_S)
    assert r.link.cancels == 1
    # The stop goes first: nothing may be awaited ahead of it.
    assert r.log.index(("stop",)) < r.log.index(("cancel",))


async def test_run_tells_the_operator_why_it_stopped(rig):
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.position.quality = "lost"
        await wait_for(lambda: reasons)
    assert reasons == ["localization_lost"]


async def test_run_stops_the_drive_when_cmd_vel_goes_stale(rig):
    # last sample 400 ms old, stale at 300 -> stop(), not a repeat of the sample
    clock = Clock(10.0)
    r = rig(clock=clock)
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        clock.t = 10.4
        await wait_for(lambda: r.drive.stops >= 1)
        sets_at_stop = len(r.drive.sets)
        await asyncio.sleep(20 * PERIOD_S)
    assert len(r.drive.sets) == sets_at_stop
    assert r.log[-1] == ("stop",)
    # Once, not every tick: repeated stops keep /joy's rest from finishing.
    assert r.drive.stops == 1
    # Staleness is a stop, not a refusal: the goal stands and fresh samples resume.
    assert r.link.cancels == 0 and r.sup.refusal is None


async def test_a_fresh_sample_after_staleness_drives_again(rig):
    clock = Clock(10.0)
    r = rig(clock=clock)
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        clock.t = 10.4
        await wait_for(lambda: r.drive.stops >= 1)
        sets_at_stop = len(r.drive.sets)
        r.fresh()
        await wait_for(lambda: len(r.drive.sets) > sets_at_stop)


async def test_run_drives_nothing_before_the_first_sample(rig):
    r = rig()
    r.sup.arm()
    async with Running(r.sup):
        await asyncio.sleep(20 * PERIOD_S)
    assert r.drive.sets == [] and r.drive.stops == 0


async def test_run_does_not_resume_on_its_own_after_a_refusal_clears(rig):
    # localisation coming back must not restart a cancelled goal
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.position.quality = "lost"
        await wait_for(lambda: r.link.cancels >= 1)
        sets_at_refusal = len(r.drive.sets)

        r.position.quality = "localized"
        assert r.sup.may_drive() is None
        for _ in range(20):
            r.fresh()
            await asyncio.sleep(PERIOD_S)
        assert len(r.drive.sets) == sets_at_refusal
        assert not r.sup.armed

        # A person sends a new goal: Task 8 calls arm() when NAV_GOTO is accepted.
        r.sup.arm()
        assert r.sup.refusal is None
        await wait_for(lambda: len(r.drive.sets) > sets_at_refusal)


async def test_disarm_stops_a_drive_in_progress(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.sup.disarm()
        await wait_for(lambda: r.drive.stops >= 1)
        sets_at_stop = len(r.drive.sets)
        await asyncio.sleep(10 * PERIOD_S)
    assert len(r.drive.sets) == sets_at_stop
    assert r.drive.stops == 1
    assert r.link.cancels == 0  # the caller ended the goal; nothing to cancel here


async def test_a_drive_that_raises_is_a_refusal(rig):
    class RaisingDrive(FakeDrive):
        async def set_velocity(self, velocity, gait, **kwargs):
            await super().set_velocity(velocity, gait, **kwargs)
            raise RuntimeError("DRIVE_CHANNEL=joy but /joy is unusable: robot not reading /joy")

    log: list = []
    r = rig(drive=RaisingDrive(log))
    r.log = log
    r.link._log = log
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: r.link.cancels >= 1)
        await asyncio.sleep(10 * PERIOD_S)
    assert len(r.drive.sets) == 1
    assert log == [("set", (0.3, 0.0, 0.1)), ("stop",), ("cancel",)]
    assert r.sup.refusal.startswith("drive_failed: ")


async def test_a_position_fault_mid_drive_stops_cancels_and_says_so(rig):
    # A get_position that raises is a localisation fault: fail closed, never
    # loop on with the robot holding Nav2's last setpoint.
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        r.position.fault = RuntimeError("amcl pose unreadable")
        await wait_for(lambda: reasons)
        sets_at_fault = len(r.drive.sets)
        assert r.log[sets_at_fault:] == [("stop",), ("cancel",)]
        assert reasons == ["supervisor_error: RuntimeError('amcl pose unreadable')"]
        assert r.sup.refusal == reasons[0] and not r.sup.armed

        # Fault cleared: still nothing until a person sends a new goal.
        r.position.fault = None
        for _ in range(20):
            r.fresh()
            await asyncio.sleep(PERIOD_S)
        assert len(r.drive.sets) == sets_at_fault
        r.sup.arm()
        await wait_for(lambda: len(r.drive.sets) > sets_at_fault)
    assert reasons == ["supervisor_error: RuntimeError('amcl pose unreadable')"]


async def test_a_stop_that_raises_still_cancels_the_goal_and_says_so(rig):
    class StopRaisingDrive(FakeDrive):
        async def stop(self):
            await super().stop()
            raise RuntimeError("joy stop failed")

    log: list = []
    r = rig(drive=StopRaisingDrive(log))
    r.log = log
    r.link._log = log
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup) as running:
        await wait_for(lambda: len(r.drive.sets) >= 1)
        sets_before = len(r.drive.sets)
        r.safety.trigger_estop()
        await wait_for(lambda: reasons)
        await asyncio.sleep(10 * PERIOD_S)
        assert not running.task.done()  # the loop survived the failed stop
    assert reasons == ["estop"]
    assert log[sets_before:] == [("stop",), ("cancel",)]
    assert len(r.drive.sets) == sets_before


async def test_run_stops_a_drive_in_progress_on_exit(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
    assert r.log[-1] == ("stop",)


async def test_run_never_calls_the_adapter(rig):
    # a strict fake adapter that raises on ANY attribute access; 50 ticks pass.
    # A gRPC call per tick stalls 3 s on a silent robot, with it still walking.
    # The real DriveChannel over the real JoyDriver and VelocityDriver, all on
    # the strict adapter, so nothing in the chain below the supervisor may
    # reach for it either -- with a refusal and a re-arm on the way.
    touched: list = []
    strict = StrictAdapter(touched)
    joy_link = FakeJoyLink()
    joy = JoyDriver(joy_link, strict, watchdog_timeout_s=1.0)
    drive = DriveChannel(VelocityDriver(strict, watchdog_timeout_s=1.0), joy, "joy", lambda: "quad")
    reads = {"n": 0}
    clock = Clock()

    class CountingLink(FakeNavLink):
        @property
        def last_cmd_vel(self):
            reads["n"] += 1
            return CmdVel(0.3, 0.0, 0.0, captured_at=clock())

        @last_cmd_vel.setter
        def last_cmd_vel(self, value):
            pass

    log: list = []
    r = rig(drive=drive, joy=joy, joy_link=joy_link, link=CountingLink(log), clock=clock)
    r.sup.arm()
    stop_event = asyncio.Event()
    joy_loop = asyncio.create_task(joy.run(stop_event))
    async with Running(r.sup):
        await wait_for(lambda: reads["n"] >= 25)
        assert drive.channel == "joy"
        r.safety.trigger_estop()
        await wait_for(lambda: r.link.cancels >= 1)
        r.safety.clear_estop()
        r.sup.arm()
        await wait_for(lambda: reads["n"] >= 50)
    stop_event.set()
    await joy_loop
    assert touched == []
    assert joy_link.frames  # it really drove
