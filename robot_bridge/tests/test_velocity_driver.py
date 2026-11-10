"""Continuous manual control (DRIVE).

The behaviour under test was measured, not guessed
(sdk_playground/velocity_continuity_experiment.py, quad/walk, 2026-08-12):
step boundaries inside one velocity sequence are free, every RPC boundary costs
a settle, an in-flight sequence cannot be preempted (only cancelled), and a
client-side cancel does stop the robot. So the driver must hold one long
sequence and re-issue only when the operator's velocity actually changes.

The safety-relevant asymmetry is that a key release RAMPS to a stop while
E-Stop CUTS motion, and both are pinned here.
"""
import asyncio

import pytest

from dobot_adapter import DobotAdapter, SdkExecutionError, velocity_steps_to_string
from fake_robot_client import FakeRobotClient
from velocity_driver import STOPPED, VelocityDriver


class FakeCall:
    def __init__(self):
        self.cancelled = False

    def cancel(self):
        self.cancelled = True


class FakeAdapter:
    """Records what the driver asked the SDK for, without needing the SDK."""

    def __init__(self):
        self.issued: list = []  # (steps, gait)
        self.calls: list = []

    async def open_velocity_stream(self, steps, gait):
        self.issued.append((list(steps), gait))
        call = FakeCall()
        self.calls.append(call)
        return call

    @property
    def last_steps(self):
        return self.issued[-1][0]


class ManualClock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def _driver(**kwargs):
    adapter = FakeAdapter()
    clock = ManualClock()
    kwargs.setdefault("step_s", 0.25)
    kwargs.setdefault("horizon_s", 4.0)
    kwargs.setdefault("failsafe_tail_s", 1.0)
    kwargs.setdefault("launch_ramp_s", 0.5)
    kwargs.setdefault("brake_s", 0.5)
    return VelocityDriver(adapter, clock=clock, **kwargs), adapter, clock


# --- step construction ------------------------------------------------------


def test_velocity_steps_to_string_matches_the_sdk_format():
    assert velocity_steps_to_string([(0.8, 0.0, 0.0, 0.25)]) == "0.8,0.0,0.0,0.25;"
    assert velocity_steps_to_string([]) == ""


def test_drive_steps_pack_the_whole_horizon_into_one_sequence():
    """One RPC carrying many steps is the entire mechanism."""
    driver, _, _ = _driver(horizon_s=4.0, step_s=0.25, failsafe_tail_s=1.0)
    steps = driver.drive_steps((0.8, 0.0, 0.0), ramp_in=False)
    assert len(steps) == 16 + 4
    assert steps[0] == (0.8, 0.0, 0.0, 0.25)


def test_drive_steps_end_at_a_standstill():
    """The tail is a dead-man's switch: nothing robot-side cancels an in-flight
    sequence, so if this process dies the motion itself must run down."""
    driver, _, _ = _driver()
    steps = driver.drive_steps((0.8, -0.4, 0.2), ramp_in=False)
    assert steps[-1][:3] == (pytest.approx(0.0), pytest.approx(0.0), pytest.approx(0.0))
    speeds = [s[0] for s in steps[16:]]
    assert speeds == sorted(speeds, reverse=True)


def test_drive_steps_ramp_in_from_a_standstill():
    """Commanding full velocity at a stationary robot makes it lurch."""
    driver, _, _ = _driver(launch_ramp_s=0.5, step_s=0.25)
    steps = driver.drive_steps((0.8, 0.0, 0.0), ramp_in=True)
    assert 0.0 < steps[0][0] < 0.8
    assert steps[1][0] > steps[0][0]
    assert steps[2][0] == pytest.approx(0.8)


def test_brake_steps_decay_to_zero():
    driver, _, _ = _driver(brake_s=0.5, step_s=0.25)
    steps = driver.brake_steps((0.8, 0.0, 0.0))
    assert [s[0] for s in steps] == [pytest.approx(0.4), pytest.approx(0.0)]


# --- setpoint behaviour -----------------------------------------------------


@pytest.mark.asyncio
async def test_first_setpoint_issues_one_sequence():
    driver, adapter, _ = _driver()
    assert await driver.set_velocity((0.8, 0.0, 0.0), "walk") is True
    assert driver.rpc_count == 1
    assert adapter.issued[0][1] == "walk"


@pytest.mark.asyncio
async def test_repeating_the_same_setpoint_issues_nothing():
    """THE fix. The frontend sent a fresh burst every 250 ms and paid a settle
    each time; a keepalive at the same velocity must cost nothing."""
    driver, _, _ = _driver()
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    for _ in range(50):
        assert await driver.set_velocity((0.8, 0.0, 0.0), "walk") is False
    assert driver.rpc_count == 1


@pytest.mark.asyncio
async def test_changing_setpoint_cancels_the_old_sequence_first():
    """A second concurrent request does not preempt (experiment F), so the
    in-flight sequence has to be cancelled rather than superseded."""
    driver, adapter, _ = _driver()
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    first = adapter.calls[0]
    await driver.set_velocity((0.0, 0.8, 0.0), "walk")
    assert first.cancelled is True
    assert driver.rpc_count == 2


@pytest.mark.asyncio
async def test_changing_gait_reissues_even_at_the_same_velocity():
    """The in-flight sequence belongs to the old gait's motion id."""
    driver, _, _ = _driver()
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    assert await driver.set_velocity((0.8, 0.0, 0.0), "flying_trot") is True
    assert driver.rpc_count == 2


@pytest.mark.asyncio
async def test_release_commands_a_braking_ramp():
    """Cancelling alone stops us commanding motion but leaves the robot to coast
    to rest, which reads as "it keeps going after I let go"."""
    driver, adapter, _ = _driver(brake_s=0.5)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    await driver.set_velocity(STOPPED, "walk")

    assert driver.rpc_count == 2
    speeds = [s[0] for s in adapter.last_steps]
    assert speeds == sorted(speeds, reverse=True)
    assert speeds[-1] == pytest.approx(0.0)
    assert driver.active is False


@pytest.mark.asyncio
async def test_release_without_braking_configured_just_cancels():
    driver, adapter, _ = _driver(brake_s=0.0)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    assert await driver.set_velocity(STOPPED, "walk") is False
    assert adapter.calls[0].cancelled is True
    assert driver.rpc_count == 1


@pytest.mark.asyncio
async def test_stop_from_standstill_does_nothing():
    driver, _, _ = _driver()
    assert await driver.set_velocity(STOPPED, "walk") is False
    assert driver.rpc_count == 0


# --- top-up -----------------------------------------------------------------


@pytest.mark.asyncio
async def test_top_up_is_a_noop_well_before_expiry():
    driver, _, clock = _driver(horizon_s=4.0)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(1.0)
    assert await driver.top_up() is False
    assert driver.rpc_count == 1


@pytest.mark.asyncio
async def test_top_up_reissues_before_the_tail_begins():
    driver, _, clock = _driver(horizon_s=4.0, launch_ramp_s=0.5)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(4.5)
    assert await driver.top_up() is True
    assert driver.rpc_count == 2


@pytest.mark.asyncio
async def test_top_up_does_not_ramp():
    """The robot is already at speed; ramping would command a slow-down the
    operator never asked for, every horizon."""
    driver, adapter, clock = _driver(horizon_s=4.0, launch_ramp_s=0.5)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(5.0)
    await driver.top_up()
    assert adapter.last_steps[0][0] == pytest.approx(0.8)


@pytest.mark.asyncio
async def test_top_up_does_nothing_when_idle():
    driver, _, _ = _driver()
    assert await driver.top_up() is False


# --- watchdog ---------------------------------------------------------------


@pytest.mark.asyncio
async def test_not_stale_while_setpoints_keep_arriving():
    driver, _, clock = _driver(watchdog_timeout_s=2.0)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(1.0)
    assert driver.stale() is False
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")  # keepalive
    clock.advance(1.5)
    assert driver.stale() is False


@pytest.mark.asyncio
async def test_stale_once_the_operator_goes_quiet():
    driver, _, clock = _driver(watchdog_timeout_s=2.0)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(2.5)
    assert driver.stale() is True


@pytest.mark.asyncio
async def test_a_stopped_robot_is_never_stale():
    """Nothing to protect against when no drive is held -- the watchdog must not
    issue brake sequences at an idle robot forever."""
    driver, _, clock = _driver(watchdog_timeout_s=2.0)
    clock.advance(60.0)
    assert driver.stale() is False


@pytest.mark.asyncio
async def test_watchdog_brake_stops_a_held_drive():
    driver, adapter, clock = _driver(watchdog_timeout_s=2.0, brake_s=0.5)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(2.5)
    await driver.brake("test")
    assert driver.active is False
    assert adapter.last_steps[-1][:3] == (
        pytest.approx(0.0), pytest.approx(0.0), pytest.approx(0.0),
    )


@pytest.mark.asyncio
async def test_watchdog_loop_brakes_a_stale_drive_then_exits():
    driver, _, clock = _driver(watchdog_timeout_s=0.0, brake_s=0.5)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    clock.advance(1.0)

    stop = asyncio.Event()
    task = asyncio.create_task(driver.run_watchdog(stop))
    await asyncio.sleep(0.05)
    stop.set()
    await asyncio.wait_for(task, timeout=2.0)
    assert driver.active is False


@pytest.mark.asyncio
async def test_watchdog_survives_an_adapter_failure():
    """A driver fault must not kill the bridge's task group."""
    driver, adapter, clock = _driver(watchdog_timeout_s=0.0)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")

    async def boom(*_args, **_kwargs):
        raise RuntimeError("robot unreachable")

    adapter.open_velocity_stream = boom
    clock.advance(5.0)

    stop = asyncio.Event()
    task = asyncio.create_task(driver.run_watchdog(stop))
    await asyncio.sleep(0.05)
    stop.set()
    await asyncio.wait_for(task, timeout=2.0)  # did not propagate


# --- E-Stop asymmetry -------------------------------------------------------


@pytest.mark.asyncio
async def test_stop_cuts_motion_without_a_braking_ramp():
    """E-Stop must not ramp: a ramp keeps the robot moving after an explicit stop
    request, which is exactly what a stop must not do. Contrast
    test_release_commands_a_braking_ramp."""
    driver, adapter, _ = _driver(brake_s=0.5)
    await driver.set_velocity((0.8, 0.0, 0.0), "walk")
    rpcs = driver.rpc_count

    await driver.stop()
    assert driver.rpc_count == rpcs  # no brake sequence issued
    assert adapter.calls[0].cancelled is True
    assert driver.active is False


# --- adapter shim -----------------------------------------------------------


@pytest.mark.asyncio
async def test_open_velocity_stream_sends_the_gait_specific_motion_id():
    """A wheel robot has no walk_velocity_seq; getting this wrong made every
    wheel drive burst fail silently before."""
    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="wheel"))
    await adapter.connect()
    client = adapter._client

    await adapter.open_velocity_stream([(0.4, 0.0, 0.0, 0.25)], "wheel_loco")
    assert client.stub.motion_ids == ["wheel_loco_velocity_seq"]
    assert client.stub.velocity_strings == ["0.4,0.0,0.0,0.25;"]


@pytest.mark.asyncio
async def test_open_velocity_stream_returns_a_cancellable_handle():
    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="quad"))
    await adapter.connect()

    call = await adapter.open_velocity_stream([(0.8, 0.0, 0.0, 0.25)], "walk")
    assert call.cancelled is False
    call.cancel()
    assert call.cancelled is True


@pytest.mark.asyncio
async def test_open_velocity_stream_rejects_an_unknown_gait():
    adapter = DobotAdapter(lambda: FakeRobotClient(robot_type="quad"))
    await adapter.connect()

    with pytest.raises(SdkExecutionError, match="no velocity motion"):
        await adapter.open_velocity_stream([(0.8, 0.0, 0.0, 0.25)], "moonwalk")



# --- stop() never queues behind a drive start (2026-11-10 audit follow-up) ----


class GatedAdapter(FakeAdapter):
    """open_velocity_stream parks until `gate` is set: a start whose open is
    stuck behind a full default executor."""

    def __init__(self):
        super().__init__()
        self.gate = asyncio.Event()
        self.entered = asyncio.Event()

    async def open_velocity_stream(self, steps, gait):
        self.entered.set()
        try:  # bounded, so a failing test fails rather than hangs
            await asyncio.wait_for(self.gate.wait(), 3.0)
        except asyncio.TimeoutError:
            pass
        return await super().open_velocity_stream(steps, gait)


def _gated_driver():
    adapter = GatedAdapter()
    driver = VelocityDriver(adapter, clock=ManualClock(), step_s=0.25, horizon_s=4.0,
                            failsafe_tail_s=1.0, launch_ramp_s=0.5, brake_s=0.5)
    return driver, adapter


async def test_stop_returns_while_a_drive_start_is_stuck_opening():
    driver, adapter = _gated_driver()
    start = asyncio.ensure_future(driver.set_velocity((0.3, 0.0, 0.0), "walk"))
    await asyncio.wait_for(adapter.entered.wait(), 1.0)

    await asyncio.wait_for(driver.stop(), 0.5)  # not behind the start's lock
    assert not driver.active

    adapter.gate.set()
    assert await asyncio.wait_for(start, 1.0) is False


async def test_a_stream_that_opens_after_a_stop_is_cancelled_not_left_walking():
    driver, adapter = _gated_driver()
    start = asyncio.ensure_future(driver.set_velocity((0.3, 0.0, 0.0), "walk"))
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    await driver.stop()
    adapter.gate.set()
    await asyncio.wait_for(start, 1.0)

    assert len(adapter.calls) == 1
    assert adapter.calls[0].cancelled is True
    assert all(call.cancelled for call in adapter.calls)  # no stream left open
    assert driver._call is None and not driver.active


async def test_a_stop_cuts_a_live_stream_while_a_course_change_is_stuck_opening():
    driver, adapter = _gated_driver()
    adapter.gate.set()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    first = adapter.calls[-1]
    adapter.gate.clear()
    adapter.entered.clear()
    change = asyncio.ensure_future(driver.set_velocity((0.5, 0.0, 0.0), "walk"))
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    assert first.cancelled  # the change cut the old one before opening

    await asyncio.wait_for(driver.stop(), 0.5)
    adapter.gate.set()
    assert await asyncio.wait_for(change, 1.0) is False
    assert all(call.cancelled for call in adapter.calls)
    assert not driver.active


async def test_a_setpoint_queued_before_a_stop_does_not_start_after_it():
    driver, adapter = _gated_driver()
    first = asyncio.ensure_future(driver.set_velocity((0.3, 0.0, 0.0), "walk"))
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    queued = asyncio.ensure_future(driver.set_velocity((0.4, 0.0, 0.0), "walk"))
    await asyncio.sleep(0)
    await driver.stop()
    adapter.gate.set()
    assert await asyncio.wait_for(first, 1.0) is False
    assert await asyncio.wait_for(queued, 1.0) is False
    assert len(adapter.calls) == 1 and adapter.calls[0].cancelled
    assert not driver.active


async def test_a_top_up_that_opens_after_a_stop_is_cancelled():
    driver, adapter = _gated_driver()
    adapter.gate.set()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    driver._clock.advance(10.0)  # past the horizon: due for a top-up
    adapter.gate.clear()
    adapter.entered.clear()
    top_up = asyncio.ensure_future(driver.top_up())
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    await asyncio.wait_for(driver.stop(), 0.5)
    adapter.gate.set()
    assert await asyncio.wait_for(top_up, 1.0) is False
    assert all(call.cancelled for call in adapter.calls)


async def test_a_new_drive_after_a_stop_starts_normally():
    driver, adapter, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.stop()
    assert await driver.set_velocity((0.3, 0.0, 0.0), "walk") is True
    assert driver.active and not adapter.calls[-1].cancelled
