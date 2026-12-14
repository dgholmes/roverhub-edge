"""DRIVE over /joy: velocities become stick frames, published at 22 Hz.

The driver is stepped with `tick()` against a manual clock, so every test is
deterministic and nothing sleeps. The safety-relevant behaviour pinned here:
every frame is one `joy_frame` could build, a stop rests for exactly 0.5 s and
then goes silent, and a live remote or a lost link silences the driver at once
-- rest frames would fight the remote, and a dead link has nobody reading.
"""
import asyncio
import logging
import math
from types import SimpleNamespace

import pytest

from dobot_adapter import SdkExecutionError
from joy_link import MAX_BACKLOG_BYTES, JoyLink
from joy_driver import EASE_S, JOY_HZ, REST_S, WALK_SWITCH_TIMEOUT_S, JoyDriver
from joy_mapping import (
    FORWARD_CURVE,
    REST_FRAME,
    STRAFE_CURVE,
    TURN_CURVE,
    is_safe_frame,
    nav_strafe_stick,
    stick_for,
)
from velocity_driver import STOPPED

PERIOD = 1.0 / JOY_HZ
REST_FRAMES = round(REST_S * JOY_HZ)  # 11


class FakeLink:
    def __init__(self, log=None):
        self.available = True
        self.readers = 1
        self.remote = False
        self.ok = True
        self.frames: list = []
        self.failures: list = []
        self._log = log if log is not None else []

    def fail(self, reason):
        self.failures.append(reason)
        self.ok = False
        self.available = False
        return False

    def remote_active(self):
        return self.remote

    def unavailable_reason(self):
        return None if self.ok else "fake link down"

    async def publish(self, axes, buttons):
        if not self.ok:
            return False
        self.frames.append((list(axes), list(buttons)))
        self._log.append(("frame", list(axes), list(buttons)))
        return True


class GatedLink(FakeLink):
    """Each publish waits for `gate`, then returns `ok` -- a frame in flight."""

    def __init__(self):
        super().__init__()
        self.gate = asyncio.Event()

    async def publish(self, axes, buttons):
        await self.gate.wait()
        return await super().publish(axes, buttons)


class RaisingLink(FakeLink):
    async def publish(self, axes, buttons):
        raise RuntimeError("child pipe exploded")


class HangingLink(FakeLink):
    """A publish that never returns -- a child whose stdin pipe has stalled."""

    async def publish(self, axes, buttons):
        await asyncio.Event().wait()


class FakeAdapter:
    def __init__(self, log=None, result=True):
        self.result = result
        self.calls: list = []
        self._log = log if log is not None else []

    async def try_set_state(self, target, timeout_s):
        self.calls.append((target, timeout_s))
        self._log.append(("set_state", target, timeout_s))
        return self.result


class ManualClock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


def _driver(link=None, adapter=None, watchdog_timeout_s=2.0):
    log: list = []
    link = link or FakeLink(log)
    adapter = adapter or FakeAdapter(log)
    clock = ManualClock()
    driver = JoyDriver(link, adapter, watchdog_timeout_s, clock=clock)
    return driver, link, adapter, clock, log


async def _ticks(driver, clock, n):
    for _ in range(n):
        await driver.tick()
        clock.advance(PERIOD)


def _is_rest(frame):
    return frame == (list(REST_FRAME[0]), list(REST_FRAME[1]))


# --- mapping ----------------------------------------------------------------


async def test_forward_request_maps_straight_through_the_curve():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.51, 0.0, 0.0), "walk", speed_ratio=80)
    await _ticks(driver, clock, 1)
    axes, _ = link.frames[-1]
    assert axes[1] == pytest.approx(stick_for(0.51, FORWARD_CURVE))
    assert axes[1] == pytest.approx(0.8)
    assert axes[0] == 0.0 and axes[3] == 0.0


async def test_the_speed_ratio_does_not_scale_the_stick():
    """The robot applies its own speed % to the stick, as it does for the
    remote; scaling here as well would apply it twice."""
    frames = []
    for ratio in (30, 80):
        driver, link, _, clock, _ = _driver()
        await driver.set_velocity((0.38, -0.27, 0.78), "walk", speed_ratio=ratio)
        await _ticks(driver, clock, 1)
        frames.append(link.frames[-1])
    assert frames[0] == frames[1]


async def test_full_stick_velocities_give_full_stick():
    """The console's held key sends each curve's top point: full forward and
    strafe, and the turn stick's measured ceiling of 0.8."""
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.64, 0.32, 1.04), "walk", speed_ratio=30)
    await _ticks(driver, clock, 1)
    axes, _ = link.frames[-1]
    assert axes[1] == pytest.approx(1.0)  # forward
    assert axes[3] == pytest.approx(1.0)  # strafe
    assert axes[0] == pytest.approx(0.8)  # turn

    await driver.set_velocity((-0.64, -0.32, -1.04), "walk", speed_ratio=30)
    await _ticks(driver, clock, 1)
    axes, _ = link.frames[-1]
    assert axes[1] == pytest.approx(-1.0)
    assert axes[3] == pytest.approx(-1.0)
    assert axes[0] == pytest.approx(-0.8)


async def test_no_ratio_means_the_velocity_is_used_as_is():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.38, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 1)
    assert link.frames[-1][0][1] == pytest.approx(0.6)


async def test_turn_and_strafe_land_on_axes_0_and_3_with_left_positive():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.0, 0.27, 0.78), "walk")
    await _ticks(driver, clock, 1)
    axes, _ = link.frames[-1]
    assert axes[0] == pytest.approx(stick_for(0.78, TURN_CURVE)) and axes[0] > 0
    assert axes[3] == pytest.approx(stick_for(0.27, STRAFE_CURVE)) and axes[3] > 0
    assert axes[1] == 0.0

    await driver.set_velocity((0.0, -0.27, -0.78), "walk")
    await _ticks(driver, clock, 1)
    axes, _ = link.frames[-1]
    assert axes[0] < 0 and axes[3] < 0


async def test_every_published_frame_is_safe():
    driver, link, _, clock, _ = _driver()
    for velocity in [(0.3, 0.0, 0.0), (5.0, -5.0, 9.0), (-0.64, 0.1, -1.04), STOPPED]:
        await driver.set_velocity(velocity, "walk", speed_ratio=100)
        await _ticks(driver, clock, 3)
    await _ticks(driver, clock, REST_FRAMES)
    assert link.frames
    assert all(is_safe_frame(axes, buttons) for axes, buttons in link.frames)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
async def test_non_finite_velocity_or_ratio_is_refused_and_publishes_nothing(bad):
    driver, link, adapter, clock, _ = _driver()
    with pytest.raises(SdkExecutionError):
        await driver.set_velocity((bad, 0.0, 0.0), "walk")
    with pytest.raises(SdkExecutionError):
        await driver.set_velocity((0.0, 0.0, bad), "walk", sdk_state="balance_stand")
    with pytest.raises(SdkExecutionError):
        await driver.set_velocity((0.3, 0.0, 0.0), "walk", speed_ratio=bad)
    await _ticks(driver, clock, 3)
    assert link.frames == []
    assert adapter.calls == []
    assert not driver.active


async def test_set_velocity_reports_whether_the_frame_changed():
    driver, _, _, _, _ = _driver()
    assert await driver.set_velocity(STOPPED, "walk") is False  # idle: no-op
    assert not driver.active
    assert await driver.set_velocity((0.3, 0.0, 0.0), "walk") is True
    assert await driver.set_velocity((0.3, 0.0, 0.0), "walk") is False  # keepalive
    assert await driver.set_velocity(STOPPED, "walk") is True
    assert await driver.set_velocity(STOPPED, "walk") is False


# --- walk switch ------------------------------------------------------------


async def test_balance_stand_switches_to_walk_before_the_first_stick():
    driver, link, adapter, clock, log = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="balance_stand")
    await _ticks(driver, clock, 2)
    assert adapter.calls == [("walk", WALK_SWITCH_TIMEOUT_S)]
    first_stick = next(i for i, e in enumerate(log) if e[0] == "frame" and not _is_rest(e[1:]))
    assert log.index(("set_state", "walk", 5.0)) < first_stick

    # Already moving on /joy: a new setpoint never re-triggers the switch.
    await driver.set_velocity((0.5, 0.0, 0.0), "walk", sdk_state="balance_stand")
    assert len(adapter.calls) == 1


async def test_balance_stand_switches_to_flying_trot_when_the_gait_is_trot():
    """A trot drive from balance_stand (DriveGait remembers trot through it)
    switches to flying_trot, never walk, before the first stick."""
    log: list = []
    driver, link, adapter, clock, _ = _driver(link=FakeLink(log), adapter=FakeAdapter(log))
    await driver.set_velocity((0.3, 0.0, 0.0), "flying_trot", sdk_state="balance_stand")
    await _ticks(driver, clock, 2)
    assert adapter.calls == [("flying_trot", WALK_SWITCH_TIMEOUT_S)]
    assert link.frames


async def test_already_in_flying_trot_needs_no_switch_and_sends_sticks():
    driver, link, adapter, clock, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "flying_trot", sdk_state="flying_trot")
    await _ticks(driver, clock, 2)
    assert adapter.calls == []
    assert link.frames
    assert driver.active


async def test_failed_trot_switch_names_the_gait():
    log: list = []
    driver, link, adapter, clock, _ = _driver(link=FakeLink(log), adapter=FakeAdapter(log, result=False))
    with pytest.raises(SdkExecutionError, match="could not switch balance_stand → flying_trot"):
        await driver.set_velocity((0.3, 0.0, 0.0), "flying_trot", sdk_state="balance_stand")
    assert link.frames == []


async def test_closed_loop_drives_the_nav_gaits_only():
    """Mission gait control (0.0.50; until then closed loop was walk only): Nav2
    drives trot, RL and wheel_loco too, never a gait outside JOY_NAV_GAITS."""
    driver, link, _, _, _ = _driver()
    assert await driver.set_velocity(
        (0.3, 0.0, 0.0), "flying_trot", sdk_state="flying_trot", closed_loop=True)
    other, *_ = _driver()
    with pytest.raises(SdkExecutionError, match="drift"):
        await other.set_velocity((0.3, 0.0, 0.0), "drift", sdk_state="drift", closed_loop=True)
    assert not other.active


async def test_already_in_walk_needs_no_switch():
    driver, _, adapter, _, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="walk")
    assert adapter.calls == []


async def test_failed_walk_switch_fails_the_drive_and_publishes_nothing():
    log: list = []
    driver, link, adapter, clock, _ = _driver(link=FakeLink(log), adapter=FakeAdapter(log, result=False))
    with pytest.raises(SdkExecutionError, match="could not switch balance_stand → walk"):
        await driver.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="balance_stand")
    await _ticks(driver, clock, 5)
    assert link.frames == []
    assert not driver.active


async def test_nothing_is_published_while_the_walk_switch_is_awaited():
    driver, link, adapter, clock, _ = _driver()
    gate = asyncio.Event()

    async def slow_switch(target, timeout_s):
        adapter.calls.append((target, timeout_s))
        await gate.wait()
        return True

    adapter.try_set_state = slow_switch
    # Resting after an earlier drive, so the switch is the only thing holding frames back.
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.set_velocity(STOPPED, "walk")
    published = len(link.frames)

    pending = asyncio.ensure_future(
        driver.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="balance_stand")
    )
    await asyncio.sleep(0)
    await _ticks(driver, clock, 3)
    assert len(link.frames) == published
    gate.set()
    await pending
    await _ticks(driver, clock, 1)
    assert not _is_rest(link.frames[-1])


async def test_stop_during_the_walk_switch_wins():
    driver, link, adapter, clock, _ = _driver()
    gate = asyncio.Event()

    async def slow_switch(target, timeout_s):
        await gate.wait()
        return True

    adapter.try_set_state = slow_switch
    pending = asyncio.ensure_future(
        driver.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="balance_stand")
    )
    await asyncio.sleep(0)
    await driver.stop()
    gate.set()
    assert await pending is False
    await _ticks(driver, clock, 3)
    assert link.frames == []
    assert not driver.active


# --- stopping ---------------------------------------------------------------


async def test_stop_rests_for_half_a_second_then_goes_silent():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 3)
    driving_frames = len(link.frames)

    await driver.stop()
    await _ticks(driver, clock, REST_FRAMES + 10)
    rest = link.frames[driving_frames:]
    assert REST_FRAMES == 11
    assert len(rest) == 11
    assert all(_is_rest(f) for f in rest)
    assert not driver.active


async def test_stop_from_idle_publishes_nothing():
    driver, link, _, clock, _ = _driver()
    await driver.stop()
    await _ticks(driver, clock, 3)
    assert link.frames == []


async def test_keepalive_loss_rests_then_goes_silent(caplog):
    driver, link, _, clock, _ = _driver(watchdog_timeout_s=1.0)
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    # A keepalive re-sending the same velocity counts as a refresh.
    await _ticks(driver, clock, 15)
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 22)
    assert all(not _is_rest(f) for f in link.frames)

    with caplog.at_level(logging.WARNING, logger="robot_bridge.joy_driver"):
        await _ticks(driver, clock, 5 + REST_FRAMES + 10)
    rest = [f for f in link.frames if _is_rest(f)]
    assert len(rest) == REST_FRAMES
    assert _is_rest(link.frames[-1])
    assert not driver.active
    assert any("joy watchdog resting" in r.getMessage() for r in caplog.records)


async def test_remote_switched_on_mid_drive_goes_silent_without_rest():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 3)
    link.remote = True
    await _ticks(driver, clock, REST_FRAMES + 5)
    assert len(link.frames) == 3
    assert not any(_is_rest(f) for f in link.frames)
    assert not driver.active


async def test_silenced_by_remote_says_why_the_driver_went_quiet():
    """DriveChannel latches only a drive the remote took over (final review I3)."""
    driver, link, _, clock, _ = _driver()
    assert driver.silenced_by_remote is False
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 1)
    link.remote = True
    await _ticks(driver, clock, 1)
    assert driver.silenced_by_remote is True

    link.remote = False
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")  # a new drive clears it
    assert driver.silenced_by_remote is False

    link.ok = False
    await _ticks(driver, clock, 1)
    assert not driver.active
    assert driver.silenced_by_remote is False


async def test_a_remote_during_the_rest_after_a_release_is_not_a_takeover():
    """The operator had already let go: nothing of theirs was overridden."""
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.set_velocity(STOPPED, "walk")
    await _ticks(driver, clock, 2)
    link.remote = True
    await _ticks(driver, clock, 1)
    assert not driver.active
    assert driver.silenced_by_remote is False


async def test_remote_switched_on_mid_rest_goes_silent_at_once():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 2)
    await driver.stop()
    await _ticks(driver, clock, 2)
    link.remote = True
    await _ticks(driver, clock, REST_FRAMES)
    assert len(link.frames) == 4
    assert not driver.active


async def test_link_lost_mid_drive_stops_publishing_and_driver_goes_inactive():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 3)
    link.ok = False
    await _ticks(driver, clock, 1)
    assert not driver.active
    link.ok = True
    await _ticks(driver, clock, 5)
    assert len(link.frames) == 3


async def test_a_publish_that_never_returns_counts_as_link_loss():
    driver, link, _, clock, _ = _driver(link=HangingLink())
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.tick()  # bounded at 2 / JOY_HZ, then gives up
    assert not driver.active


async def test_a_publish_that_raises_counts_as_link_loss():
    driver, _, _, clock, _ = _driver(link=RaisingLink())
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 1)
    assert not driver.active


async def test_a_backlogged_real_link_silences_the_driver():
    """The real JoyLink refuses once the child falls two frames behind."""

    class Transport:
        buffered = 0

        def get_write_buffer_size(self):
            return self.buffered

    class Stdin:
        transport = Transport()
        written: list = []

        def write(self, data):
            self.written.append(data)

        async def drain(self):
            pass

    class Stdout:
        def __init__(self):
            self.lines = [b'{"ready": true, "readers": 1}\n']

        async def readline(self):
            if self.lines:
                return self.lines.pop()
            await asyncio.Event().wait()

    class Proc:
        stdin = Stdin()
        stdout = Stdout()
        returncode = None

        def kill(self):
            pass

    proc = Proc()

    async def spawn():
        return proc

    link = JoyLink(spawn)
    await link.start()
    for _ in range(3):
        await asyncio.sleep(0)
    driver, _, _, clock, _ = _driver(link=link)
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 2)
    assert len(proc.stdin.written) == 2

    proc.stdin.transport.buffered = MAX_BACKLOG_BYTES + 1
    await _ticks(driver, clock, 3)
    assert len(proc.stdin.written) == 2
    assert not driver.active
    assert not driver.usable("walk", "quad", "walk")
    await link.close()


async def test_stop_during_an_in_flight_drive_publish_still_rests_eleven_frames():
    driver, link, _, clock, _ = _driver(link=GatedLink())
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    in_flight = asyncio.ensure_future(driver.tick())
    await asyncio.sleep(0)
    await driver.stop()
    link.gate.set()
    await in_flight
    clock.advance(PERIOD)
    await _ticks(driver, clock, REST_FRAMES + 5)
    assert not _is_rest(link.frames[0])
    assert len([f for f in link.frames[1:] if _is_rest(f)]) == REST_FRAMES
    assert len(link.frames) == 1 + REST_FRAMES


async def test_a_failed_rest_publish_does_not_silence_a_drive_started_meanwhile():
    driver, link, _, clock, _ = _driver(link=GatedLink())
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.stop()
    link.ok = False
    in_flight = asyncio.ensure_future(driver.tick())  # a rest frame, about to fail
    await asyncio.sleep(0)
    await driver.set_velocity((0.5, 0.0, 0.0), "walk")
    link.gate.set()
    await in_flight
    assert driver.active
    # The link really is down, so the next tick -- the drive's own -- finds out.
    await _ticks(driver, clock, 1)
    assert not driver.active


@pytest.mark.parametrize("ratio", [0, -10, 101, 1000])
async def test_speed_ratio_outside_0_to_100_is_refused_and_publishes_nothing(ratio):
    driver, link, _, clock, _ = _driver()
    with pytest.raises(SdkExecutionError):
        await driver.set_velocity((0.3, 0.0, 0.0), "walk", speed_ratio=ratio)
    await _ticks(driver, clock, 3)
    assert link.frames == []
    assert not driver.active


# --- usable -----------------------------------------------------------------


async def test_usable_needs_link_reader_quad_walk_and_no_remote():
    driver, link, _, _, _ = _driver()
    assert driver.usable("walk", "quad", "walk")
    assert driver.usable("walk", "quad", "balance_stand")

    # Run mode drives on /joy too, as the handheld remote does (LT+RT, sticks).
    assert driver.usable("flying_trot", "quad", "flying_trot")
    assert driver.usable("flying_trot", "quad", "balance_stand")
    # The gait must be the one the robot is in: never sticks on the wrong one.
    assert not driver.usable("flying_trot", "quad", "walk")
    assert not driver.usable("walk", "quad", "flying_trot")
    assert not driver.usable("wheel_loco", "quad", "wheel_loco")
    assert not driver.usable("walk", "wheel", "walk")
    assert not driver.usable("walk", None, "walk")

    link.available = False
    assert not driver.usable("walk", "quad", "walk")
    link.available = True

    link.readers = 0
    assert not driver.usable("walk", "quad", "walk")
    link.readers = 1

    link.remote = True
    assert not driver.usable("walk", "quad", "walk")


@pytest.mark.parametrize(
    "state", ["flying_trot", "flying_trot_velocity_seq", "stand_down", "ready", "wave", None])
async def test_usable_only_from_the_robots_own_walk_or_balance_stand(state):
    """The gait argument defaults to "walk" whatever the robot is doing; the
    robot's state is what /joy will actually drive (final review C1)."""
    driver, _, _, _, _ = _driver()
    assert not driver.usable("walk", "quad", state)
    assert driver.unusable_reason("walk", "quad", state) == (
        f"robot in {state or 'an unknown state'}"
    )


async def test_the_robots_rl_mode_is_driven_as_it_stands_but_never_closed_loop():
    # 2026-12-13: the operator put the robot in RL and every console DRIVE was
    # refused ("robot in rl"). The sticks mean the same there; no switch is sent.
    driver, link, adapter, clock, _ = _driver()
    assert driver.usable("walk", "quad", "rl")
    assert not driver.usable("flying_trot", "quad", "rl")
    assert await driver.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="rl")
    assert adapter.calls == []
    await _ticks(driver, clock, 3)
    assert link.frames and not _is_rest(link.frames[-1])
    # Nav2 (0.0.50) never drives an RL robot as "walk": a walk goal's first
    # stick switches it into walk, standing.
    driver2, _, adapter2, _, _ = _driver()
    assert await driver2.set_velocity((0.3, 0.0, 0.0), "walk", sdk_state="rl", closed_loop=True)
    assert adapter2.calls == [("walk", 5.0)]



# --- final review minors 2 and 3 ---------------------------------------------


def test_the_links_drain_bound_sits_inside_the_drivers_publish_bound():
    """Equal bounds meant the outer always fired first, so the link was never
    marked failed and the child never killed."""
    import joy_driver
    import joy_link
    assert joy_link.DRAIN_TIMEOUT_S < joy_driver.PUBLISH_TIMEOUT_S


async def test_an_outer_publish_timeout_fails_the_link():
    driver, link, _, clock, _ = _driver(link=HangingLink())
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.tick()
    assert not driver.active
    assert len(link.failures) == 1 and "publish" in link.failures[0]


async def test_an_outer_publish_timeout_kills_a_real_links_child():
    from test_joy_link import FakeProcess, make

    proc = FakeProcess()
    link, _ = await make(proc)
    proc.say({"ready": True, "readers": 1})
    for _ in range(5):
        await asyncio.sleep(0)
    assert link.available

    async def hang(axes, buttons):  # stuck somewhere the drain bound cannot see
        await asyncio.Event().wait()

    link.publish = hang
    driver, _, _, clock, _ = _driver(link=link)
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await driver.tick()

    assert not driver.active
    assert proc.killed
    assert not link.available
    assert "publish" in link.unavailable_reason()
    await link.close()


@pytest.mark.parametrize("velocity, ratio", [
    ((math.nan, 0.0, 0.0), None),
    ((0.3, 0.0, math.inf), None),
    ((0.3, 0.0, 0.0), 0),
    ((0.3, 0.0, 0.0), math.nan),
])
async def test_an_invalid_setpoint_mid_drive_rests_before_raising(velocity, ratio):
    """Raising alone left the previous stick held while driving."""
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.5, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 2)

    with pytest.raises(SdkExecutionError):
        await driver.set_velocity(velocity, "walk", speed_ratio=ratio)
    await _ticks(driver, clock, REST_FRAMES + 5)

    assert len(link.frames) == 2 + REST_FRAMES
    assert all(_is_rest(f) for f in link.frames[2:])
    assert not driver.active


def test_remote_active_is_the_links_word_and_never_publishes():
    """Nav watches the remote between its own ticks (Task 8): a plain read."""
    driver, link, _, _, log = _driver()
    assert driver.remote_active() is False
    link.remote = True
    assert driver.remote_active() is True
    assert log == []


# --- closed loop while Nav2 drives (joy_trim.py, 2026-11-11) -----------------


class Odom:
    """The measured body velocity a JoyDriver reads: settable, and countable."""

    def __init__(self, vx=0.0, wz=0.0, age_s=0.0, vy=0.0):
        self.value = SimpleNamespace(vx=vx, vy=vy, wz=wz, age_s=age_s)
        self.reads = 0
        self.fault = None

    def __call__(self):
        self.reads += 1
        if self.fault is not None:
            raise self.fault
        return self.value


def _loop_driver(odom=None, mode="nav"):
    link, adapter, clock = FakeLink(), FakeAdapter(), ManualClock()
    odom = odom if odom is not None else Odom()
    driver = JoyDriver(link, adapter, 2.0, clock=clock, measured_velocity=odom, closed_loop=mode)
    return driver, link, clock, odom


async def _nav_ticks(driver, clock, velocity, n):
    """`n` supervisor ticks: each forwards the setpoint closed loop, then the
    driver publishes once."""
    for _ in range(n):
        await driver.set_velocity(velocity, "walk", speed_ratio=100, closed_loop=True)
        await driver.tick()
        clock.advance(PERIOD)


async def test_a_nav_setpoint_is_trimmed_toward_the_speed_asked_for():
    """The robot turns at a fraction of what it was asked: the turn stick
    climbs above the curve's, and only the turn axis moves."""
    driver, link, clock, odom = _loop_driver(Odom(wz=0.03))
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 30)
    sticks = [axes[0] for axes, _ in link.frames]
    assert sticks[0] == pytest.approx(stick_for(0.1, TURN_CURVE))  # no trim yet
    assert sticks[-1] > sticks[0] + 0.05
    assert all(axes[1] == 0.0 and axes[3] == 0.0 for axes, _ in link.frames)
    assert all(is_safe_frame(*f) for f in link.frames)


async def test_manual_drive_stays_open_loop_whatever_the_measurement_says():
    """The operator closes that loop with their eyes: a DRIVE setpoint is the
    curve's stick, every time, and never reads the measurement."""
    driver, link, clock, odom = _loop_driver(Odom(vx=0.0, wz=0.0))
    for _ in range(30):
        await driver.set_velocity((0.3, 0.0, 0.1), "walk", speed_ratio=80)
        await driver.tick()
        clock.advance(PERIOD)
    open_loop = driver._frame_for((0.3, 0.0, 0.1))
    assert all(f == (list(open_loop[0]), list(open_loop[1])) for f in link.frames)
    assert odom.reads == 0


@pytest.mark.parametrize("mode, odom", [("off", Odom(wz=0.0)), ("nav", None)])
async def test_closed_loop_off_or_unmeasured_drives_nav_open_loop(mode, odom):
    link, clock = FakeLink(), ManualClock()
    driver = JoyDriver(link, FakeAdapter(), 2.0, clock=clock, measured_velocity=odom, closed_loop=mode)
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 30)
    assert {axes[0] for axes, _ in link.frames} == {stick_for(0.1, TURN_CURVE)}


def test_an_unknown_closed_loop_mode_is_refused():
    with pytest.raises(ValueError, match="JOY_CLOSED_LOOP"):
        JoyDriver(FakeLink(), FakeAdapter(), 2.0, measured_velocity=Odom(), closed_loop="on")


async def test_a_stale_measurement_never_trims():
    driver, link, clock, odom = _loop_driver(Odom(wz=0.0, age_s=0.31))
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 30)
    assert {axes[0] for axes, _ in link.frames} == {stick_for(0.1, TURN_CURVE)}


async def test_a_measurement_that_raises_is_open_loop_not_a_failed_drive():
    odom = Odom(wz=0.0)
    odom.fault = RuntimeError("relay child gone")
    driver, link, clock, _ = _loop_driver(odom)
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 5)
    assert driver.active and {axes[0] for axes, _ in link.frames} == {stick_for(0.1, TURN_CURVE)}


async def test_a_stop_rests_at_once_and_the_next_drive_starts_with_no_trim():
    """A collision monitor's zero, a cancel, keepalive loss: the very next
    frame is a rest frame, however large the trim had grown, and the drive
    after it starts from the curve again."""
    driver, link, clock, odom = _loop_driver(Odom(wz=0.0))
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 30)
    assert link.frames[-1][0][0] > stick_for(0.1, TURN_CURVE) + 0.05
    driving = len(link.frames)

    await driver.set_velocity(STOPPED, "walk", speed_ratio=100, closed_loop=True)
    await _ticks(driver, clock, REST_FRAMES + 3)
    assert len(link.frames) == driving + REST_FRAMES
    assert all(_is_rest(f) for f in link.frames[driving:])
    assert not driver.active

    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 1)
    assert link.frames[-1][0][0] == pytest.approx(stick_for(0.1, TURN_CURVE))


@pytest.mark.parametrize("how", ["stop", "watchdog", "remote"])
async def test_every_other_way_a_drive_ends_drops_the_trim(how):
    driver, link, clock, odom = _loop_driver(Odom(wz=0.0))
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 30)
    if how == "stop":
        await driver.stop()
    elif how == "watchdog":
        clock.advance(driver.watchdog_timeout_s + 0.1)
    else:
        link.remote = True
    await _ticks(driver, clock, REST_FRAMES + 3)
    assert not driver.active
    link.remote = False
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 1)
    assert link.frames[-1][0][0] == pytest.approx(stick_for(0.1, TURN_CURVE))


async def test_each_nav_goal_logs_its_tracking_once(caplog):
    driver, link, clock, odom = _loop_driver(Odom(wz=0.05))
    driver.begin_closed_loop_goal()
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 10)
    with caplog.at_level(logging.INFO, logger="robot_bridge.joy_driver"):
        driver.end_closed_loop_goal()
        driver.end_closed_loop_goal()  # a second disarm: nothing more to say
    lines = [r.getMessage() for r in caplog.records if "joy closed loop" in r.getMessage()]
    assert len(lines) == 1
    assert "turn mean |error| 0.050 rad/s over 10 ticks" in lines[0]
    assert "forward mean |error| not asked to move" in lines[0]


async def test_a_new_goal_starts_from_no_trim():
    driver, link, clock, odom = _loop_driver(Odom(wz=0.0))
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 30)
    driver.begin_closed_loop_goal()
    await _nav_ticks(driver, clock, (0.0, 0.0, 0.1), 1)
    assert link.frames[-1][0][0] == pytest.approx(stick_for(0.1, TURN_CURVE))


# --- Nav2's sideways: the measured per-side curves (2026-11-24) ---------------


@pytest.mark.parametrize("vy, stick", [(0.26, 0.6), (-0.155, -0.6), (0.03, 0.0), (-0.06, -0.5)])
async def test_a_nav_sidestep_goes_through_its_sides_measured_curve(vy, stick):
    driver, link, clock, _odom = _loop_driver(Odom(vy=vy))
    await _nav_ticks(driver, clock, (0.0, vy, 0.0), 3)
    assert all(axes[3] == pytest.approx(stick, abs=0.001) for axes, _ in link.frames)
    assert all(axes[0] == 0.0 and axes[1] == 0.0 for axes, _ in link.frames)
    assert all(is_safe_frame(*f) for f in link.frames)


@pytest.mark.parametrize("mode, odom", [("off", Odom()), ("nav", None)])
async def test_a_nav_sidestep_open_loop_still_uses_the_measured_curves(mode, odom):
    link, clock = FakeLink(), ManualClock()
    driver = JoyDriver(link, FakeAdapter(), 2.0, clock=clock, measured_velocity=odom, closed_loop=mode)
    await _nav_ticks(driver, clock, (0.0, -0.155, 0.0), 2)
    assert all(axes[3] == pytest.approx(-0.6) for axes, _ in link.frames)
    await _nav_ticks(driver, clock, (0.0, 0.03, 0.0), 2)                 # the dead band
    assert link.frames[-1][0][3] == 0.0


async def test_manual_sideways_keeps_the_console_curve():
    driver, link, _, clock, _ = _driver()
    await driver.set_velocity((0.0, 0.32, 0.0), "walk", speed_ratio=80)
    await _ticks(driver, clock, 1)
    assert link.frames[-1][0][3] == pytest.approx(1.0)
    await driver.set_velocity((0.0, 0.07, 0.0), "walk", speed_ratio=80)
    await _ticks(driver, clock, 1)
    assert link.frames[-1][0][3] == pytest.approx(stick_for(0.07, STRAFE_CURVE)) == pytest.approx(0.6)
    assert nav_strafe_stick(0.07) == 0.5                                  # Nav2's would differ


async def test_a_nav_goal_summary_reports_the_sideways_response(caplog):
    driver, link, clock, _odom = _loop_driver(Odom(vy=0.25))
    driver.begin_closed_loop_goal()
    await _nav_ticks(driver, clock, (0.0, 0.26, 0.0), 20)
    with caplog.at_level(logging.INFO, logger="robot_bridge.joy_driver"):
        driver.end_closed_loop_goal()
    (line,) = [r.getMessage() for r in caplog.records if "joy closed loop" in r.getMessage()]
    assert "sideways response: left stick 0.5-0.6 (mean 0.60, curve 0.26) -> 0.25 m/s (n " in line


async def _lapse_with_pitch(pitch_deg):
    import math as _m
    from joy_mapping import FORWARD_AXIS
    driver, link, _, clock, _ = _driver(watchdog_timeout_s=1.0)
    driver.pitch = (lambda: None) if pitch_deg is None else (lambda: _m.radians(pitch_deg))
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 20)            # held, then the console goes quiet
    held = link.frames[-1][0][FORWARD_AXIS]
    start = len(link.frames)
    await _ticks(driver, clock, round((1.0 + EASE_S) * JOY_HZ) + REST_FRAMES + 10)
    forward = [f[0][FORWARD_AXIS] for f in link.frames[start:]]
    return driver, held, forward


async def test_a_lapsed_drive_on_a_flight_eases_the_stick_to_rest(caplog):
    # 2026-12-13: the console's refresh lapsed 4 s on the way down and the
    # stick was centred at once -- a dead stop, feet on two steps, a fall.
    with caplog.at_level(logging.WARNING, logger="robot_bridge.joy_driver"):
        driver, held, forward = await _lapse_with_pitch(-25.0)
    rest = REST_FRAME[0][1]
    between = [v for v in forward if abs(v - rest) > 1e-9 and abs(v - held) > 1e-9]
    assert len(between) >= round(EASE_S * JOY_HZ) // 2               # a ramp, not a step
    assert all(abs(b - rest) <= abs(a - rest) + 1e-9 for a, b in zip(forward, forward[1:], strict=False))   # never back up
    assert abs(forward[-1] - rest) < 1e-9 and not driver.active
    assert any("easing to rest" in r.getMessage() for r in caplog.records)


@pytest.mark.parametrize("pitch", [2.0, None])
async def test_a_lapsed_drive_on_level_ground_or_with_no_imu_still_rests_at_once(pitch):
    _driver_, held, forward = await _lapse_with_pitch(pitch)
    rest = REST_FRAME[0][1]
    assert [v for v in forward if abs(v - rest) > 1e-9 and abs(v - held) > 1e-9] == []


async def test_a_fresh_drive_during_the_ease_takes_over():
    import math as _m
    driver, link, _, clock, _ = _driver(watchdog_timeout_s=1.0)
    driver.pitch = lambda: _m.radians(25.0)
    await driver.set_velocity((0.3, 0.0, 0.0), "walk")
    await _ticks(driver, clock, round(1.4 * JOY_HZ))      # stale and easing
    await driver.set_velocity((0.2, 0.0, 0.0), "walk")
    await _ticks(driver, clock, 3)
    assert driver.active and driver._ease_from is None


async def test_balance_stand_switches_to_rl_when_the_gait_is_rl():
    driver, link, adapter, clock, _ = _driver()
    assert await driver.set_velocity((0.3, 0.0, 0.0), "rl", sdk_state="balance_stand")
    assert adapter.calls == [("rl", WALK_SWITCH_TIMEOUT_S)]
    assert driver.usable("rl", "quad", "rl")


async def test_an_rl_drive_from_walk_switches_to_rl_first():
    # The stairs controller (always RL) after Nav2 walked the level leg in walk.
    driver, link, adapter, clock, _ = _driver()
    assert driver.usable("rl", "quad", "walk")
    assert await driver.set_velocity((0.3, 0.0, 0.0), "rl", sdk_state="walk")
    assert adapter.calls == [("rl", WALK_SWITCH_TIMEOUT_S)]
