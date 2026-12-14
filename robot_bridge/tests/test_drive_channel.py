"""DRIVE's router: /joy or gRPC, chosen once per drive.

The /joy side is the real JoyDriver over test_joy_driver's FakeLink, stepped by
hand; the gRPC side is a recording fake with VelocityDriver's `active`
semantics. Pinned here: the choice is made only when a drive starts (a drive
whose driver went quiet on its own -- remote, lost link, watchdog -- starts
again), the losing channel is stopped before the winner moves, and gRPC mode
never involves /joy at all.
"""
import asyncio
import logging

import pytest

from dobot_adapter import SdkExecutionError
from drive_channel import DriveChannel
from joy_driver import REST_S, JoyDriver
from joy_mapping import JOY_HZ
from test_joy_driver import FakeAdapter, FakeLink, ManualClock
from velocity_driver import STOPPED

PERIOD = 1.0 / JOY_HZ
REST_FRAMES = round(REST_S * JOY_HZ)

FORWARD = (0.4, 0.0, 0.0)


def UPRIGHT():
    """DriveChannel's `fallen` for every test not about falling."""
    return False


class FakeGrpc:
    """VelocityDriver's surface: active while a non-zero velocity is held."""

    def __init__(self, log=None):
        self.setpoints: list = []
        self.stops = 0
        self.velocity = STOPPED
        self._log = log if log is not None else []

    @property
    def active(self):
        return self.velocity != STOPPED

    async def set_velocity(self, velocity, gait, *, speed_ratio=None, sdk_state=None):
        self.setpoints.append((tuple(velocity), gait, speed_ratio, sdk_state))
        self._log.append(("grpc", tuple(velocity)))
        self.velocity = tuple(velocity)
        return True

    async def stop(self):
        self.stops += 1
        self._log.append(("grpc stop",))
        self.velocity = STOPPED

    async def run_watchdog(self, stop_event):
        await stop_event.wait()


class Untouchable:
    def __getattr__(self, name):
        raise AssertionError(f"grpc mode touched the joy driver ({name})")


def _channel(mode="auto", robot_type="quad", link=None, log=None):
    log = log if log is not None else []
    link = link or FakeLink(log)
    clock = ManualClock()
    joy = JoyDriver(link, FakeAdapter(log), 2.0, clock=clock)
    grpc = FakeGrpc(log)
    kind = {"value": robot_type}
    channel = DriveChannel(grpc, joy, mode, lambda: kind["value"], fallen=UPRIGHT)
    return channel, grpc, joy, link, clock, kind


async def _ticks(joy, clock, n):
    for _ in range(n):
        await joy.tick()
        clock.advance(PERIOD)


# --- the pick ---------------------------------------------------------------


async def test_grpc_mode_never_touches_joy():
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, Untouchable(), "grpc", lambda: "quad", fallen=UPRIGHT)

    await channel.set_velocity(FORWARD, "walk", speed_ratio=50, sdk_state="walk")
    await channel.set_velocity(STOPPED, "walk", sdk_state="walk")
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await channel.stop()

    assert grpc.setpoints[0] == (FORWARD, "walk", 50, "walk")
    assert len(grpc.setpoints) == 3
    assert grpc.stops == 1


async def test_auto_picks_joy_when_usable_and_grpc_when_not(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)
    assert channel.channel == "joy"
    assert len(link.frames) == 1
    assert grpc.setpoints == []
    assert "drive channel: joy" in caplog.text

    caplog.clear()
    channel, grpc, joy, link, clock, _ = _channel()
    link.readers = 0
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)
    assert channel.channel == "grpc"
    assert grpc.setpoints == [(FORWARD, "walk", None, "walk")]
    assert link.frames == []
    assert "drive channel: grpc (robot not reading /joy)" in caplog.text


async def test_auto_rechecks_at_each_drive_start_not_mid_drive():
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    link.readers = 0  # no longer usable -- but this drive has already started

    await channel.set_velocity((0.6, 0.0, 0.0), "walk", sdk_state="walk")
    await _ticks(joy, clock, 2)
    assert channel.channel == "joy"
    assert grpc.setpoints == []

    await channel.set_velocity(STOPPED, "walk", sdk_state="walk")
    await _ticks(joy, clock, REST_FRAMES)
    assert not joy.active
    frames = len(link.frames)

    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert channel.channel == "grpc"
    assert grpc.setpoints == [(FORWARD, "walk", None, "walk")]
    await _ticks(joy, clock, 3)
    assert len(link.frames) == frames


async def test_a_drive_the_remote_silenced_stays_off_until_the_key_is_released(caplog):
    """The browser's 1 Hz keepalive after the remote took over must not
    restart the drive on gRPC against the person holding the remote (final
    review I3). Only a zero setpoint -- the key released -- ends the latch;
    the next press after it is a new drive, judged afresh."""
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)

    link.remote = True
    await _ticks(joy, clock, 1)
    assert not joy.active
    frames = len(link.frames)

    for _ in range(3):  # the keepalive, and a changed velocity too
        assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is False
        assert await channel.set_velocity((0.6, 0.0, 0.0), "walk", sdk_state="walk") is False
        await _ticks(joy, clock, 3)
    assert grpc.setpoints == []
    assert len(link.frames) == frames
    assert channel.channel is None

    assert await channel.set_velocity(STOPPED, "walk", sdk_state="walk") is False  # key up
    assert grpc.setpoints == [] and len(link.frames) == frames

    # A new press: re-judged, and the remote is still live, so gRPC.
    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is True
    assert channel.channel == "grpc"
    assert grpc.setpoints == [(FORWARD, "walk", None, "walk")]
    assert "drive channel: grpc (remote active)" in caplog.text


async def test_after_the_key_release_a_quiet_remote_lets_joy_drive_again():
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    link.remote = True
    await _ticks(joy, clock, 1)
    await channel.set_velocity(STOPPED, "walk", sdk_state="walk")
    link.remote = False

    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert channel.channel == "joy"
    assert grpc.setpoints == []


async def test_a_stop_clears_a_latch_the_key_never_released():
    """E-Stop or Release ends the takeover: the first press after recovery
    is a new drive, not swallowed by the old latch (parked N1)."""
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    link.remote = True
    await _ticks(joy, clock, 1)
    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is False  # latched
    await channel.stop()
    link.remote = False

    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is True
    assert channel.channel == "joy"


async def test_a_stop_before_any_setpoint_saw_the_takeover_leaves_no_latch():
    """The takeover flag was never read when the stop came; it must not latch
    the first press after it (parked N1)."""
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    link.remote = True
    await _ticks(joy, clock, 1)
    await channel.stop()
    link.remote = False

    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is True
    assert channel.channel == "joy"


async def test_a_drive_silenced_by_a_lost_link_is_not_latched():
    """Only the remote's takeover latches; a lost link means nobody is reading
    /joy, and the keepalive moves the drive onto gRPC as before."""
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)
    link.ok = False
    link.available = False  # as the real JoyLink reads once it has failed
    await _ticks(joy, clock, 1)
    assert not joy.active

    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is True
    assert channel.channel == "grpc"


async def test_a_drive_rested_by_the_keepalive_watchdog_is_not_latched():
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, round(2.5 * JOY_HZ) + REST_FRAMES + 2)  # watchdog 2 s
    assert not joy.active

    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is True
    assert channel.channel == "joy"


async def test_joy_mode_fails_loudly_when_joy_is_unavailable():
    channel, grpc, joy, link, clock, _ = _channel(mode="joy")
    link.available = False
    link.ok = False

    with pytest.raises(SdkExecutionError, match="fake link down"):
        await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert grpc.setpoints == []
    assert not joy.active


async def test_joy_mode_drives_on_joy_when_usable():
    channel, grpc, joy, link, clock, _ = _channel(mode="joy")
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert channel.channel == "joy"
    assert grpc.setpoints == []


async def test_wheel_robot_always_drives_on_grpc_in_auto(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel(robot_type="wheel")
    await channel.set_velocity(FORWARD, "wheel_loco")
    await _ticks(joy, clock, 2)
    assert channel.channel == "grpc"
    assert link.frames == []
    assert "drive channel: grpc (wheel robot)" in caplog.text


async def test_gait_and_robot_state_that_disagree_drive_on_grpc_in_auto(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "flying_trot", sdk_state="walk")
    assert channel.channel == "grpc"
    assert "drive channel: grpc (robot in walk)" in caplog.text


async def test_robot_type_is_read_at_each_drive_start():
    """main only learns the type from the first state poll, so it is a callable."""
    channel, grpc, joy, link, clock, kind = _channel(robot_type=None)
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert channel.channel == "grpc"
    await channel.set_velocity(STOPPED, "walk", sdk_state="walk")

    kind["value"] = "quad"
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert channel.channel == "joy"


async def test_link_unavailable_reason_is_logged(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel()
    link.available = False
    link.ok = False
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert "drive channel: grpc (link unavailable: fake link down)" in caplog.text


async def test_speed_ratio_and_sdk_state_reach_the_joy_driver():
    log: list = []
    channel, grpc, joy, link, clock, _ = _channel(log=log)
    await channel.set_velocity(FORWARD, "walk", speed_ratio=50, sdk_state="balance_stand")
    assert ("set_state", "walk", 5.0) in log  # balance_stand -> walk before the stick
    assert joy.active


# --- switching and stopping -------------------------------------------------


async def test_switching_to_joy_stops_the_grpc_sequence_first():
    """A braking gRPC sequence still in flight must not overlap the sticks."""
    log: list = []
    channel, grpc, joy, link, clock, _ = _channel(log=log)
    link.readers = 0
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await channel.set_velocity(STOPPED, "walk", sdk_state="walk")  # brake, still decaying robot-side
    link.readers = 1

    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)
    assert channel.channel == "joy"
    stop_at = log.index(("grpc stop",))
    first_frame = next(i for i, entry in enumerate(log) if entry[0] == "frame")
    assert stop_at < first_frame


async def test_switching_to_grpc_stops_joy_first():
    log: list = []
    channel, grpc, joy, link, clock, _ = _channel(log=log)
    joy_stops = []
    real_stop = joy.stop

    async def recording_stop():
        joy_stops.append(len(grpc.setpoints))
        await real_stop()

    joy.stop = recording_stop
    link.readers = 0
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert joy_stops == [0]  # before gRPC got the setpoint


async def test_zero_velocity_with_no_active_channel_is_a_no_op():
    channel, grpc, joy, link, clock, _ = _channel()
    assert await channel.set_velocity(STOPPED, "walk", sdk_state="walk") is False
    await _ticks(joy, clock, 3)
    assert grpc.setpoints == [] and grpc.stops == 0
    assert link.frames == []
    assert channel.channel is None


async def test_stop_stops_both_channels():
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)
    stops = grpc.stops  # starting on /joy stopped gRPC once already

    await channel.stop()

    assert grpc.stops == stops + 1
    await _ticks(joy, clock, REST_FRAMES + 3)
    rest = [f for f in link.frames[1:]]
    assert len(rest) == REST_FRAMES  # rest, then silence
    assert not joy.active
    assert channel.channel is None


async def test_run_watchdog_stops_both_channels_before_its_loops_exit():
    stopped_before_exit = []

    class FakeJoy:
        active = False

        def usable(self, gait, robot_type, sdk_state):
            return True

        async def stop(self):
            self.stopped = True

        async def run(self, stop_event):
            await stop_event.wait()
            stopped_before_exit.append(("joy", getattr(self, "stopped", False)))

    class Grpc(FakeGrpc):
        async def run_watchdog(self, stop_event):
            await stop_event.wait()
            stopped_before_exit.append(("grpc", self.stops > 0))

    grpc = Grpc()
    channel = DriveChannel(grpc, FakeJoy(), "auto", lambda: "quad", fallen=UPRIGHT)
    drive_stop = asyncio.Event()
    task = asyncio.ensure_future(channel.run_watchdog(drive_stop))
    await asyncio.sleep(0)
    drive_stop.set()
    await asyncio.wait_for(task, timeout=1.0)

    assert sorted(stopped_before_exit) == [("grpc", True), ("joy", True)]


def test_rejects_an_unknown_mode_and_a_missing_joy_driver():
    with pytest.raises(ValueError, match="DRIVE_CHANNEL"):
        DriveChannel(FakeGrpc(), None, "jyo", lambda: "quad", fallen=UPRIGHT)
    with pytest.raises(ValueError, match="joy"):
        DriveChannel(FakeGrpc(), None, "auto", lambda: "quad", fallen=UPRIGHT)


# --- a stop always wins over a start in progress -----------------------------


class SlowStopGrpc(FakeGrpc):
    """The next stop() parks on `gate`: a brake RPC being cancelled."""

    def __init__(self, log=None):
        super().__init__(log)
        self.gate = asyncio.Event()
        self.park_next = False
        self.parked = asyncio.Event()

    async def stop(self):
        if self.park_next:
            self.park_next = False
            self.parked.set()
            await self.gate.wait()
        await super().stop()


class GatedAdapter(FakeAdapter):
    """try_set_state parks on `gate`: a slow balance_stand -> walk switch."""

    def __init__(self, log=None):
        super().__init__(log)
        self.gate = asyncio.Event()
        self.entered = asyncio.Event()

    async def try_set_state(self, target, timeout_s):
        self.entered.set()
        await self.gate.wait()
        return await super().try_set_state(target, timeout_s)


def _drive_frames(link):
    return [f for f in link.frames if f[0][0] or f[0][1] or f[0][3]]


async def test_a_stop_during_the_other_channels_stop_starts_no_drive():
    link = FakeLink()
    clock = ManualClock()
    joy = JoyDriver(link, FakeAdapter(), 2.0, clock=clock)
    grpc = SlowStopGrpc()
    channel = DriveChannel(grpc, joy, "auto", lambda: "quad", fallen=UPRIGHT)

    grpc.park_next = True
    start = asyncio.ensure_future(channel.set_velocity(FORWARD, "walk", sdk_state="walk"))
    await asyncio.wait_for(grpc.parked.wait(), 1.0)  # start is stopping gRPC
    await channel.stop()  # E-Stop / RELEASE_CONTROL lands here
    grpc.gate.set()

    assert await start is False
    await _ticks(joy, clock, 5)
    assert not joy.active
    assert link.frames == []
    assert channel.channel is None


async def test_a_stop_while_a_start_waits_behind_a_walk_switch_starts_no_drive():
    """A holds the router through a slow walk switch, B (the keepalive) queues
    behind it; the stop must end both, not let B start afresh."""
    link = FakeLink()
    clock = ManualClock()
    adapter = GatedAdapter()
    joy = JoyDriver(link, adapter, 2.0, clock=clock)
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, joy, "auto", lambda: "quad", fallen=UPRIGHT)

    first = asyncio.ensure_future(channel.set_velocity(FORWARD, "walk", sdk_state="balance_stand"))
    await asyncio.wait_for(adapter.entered.wait(), 1.0)
    keepalive = asyncio.ensure_future(channel.set_velocity(FORWARD, "walk", sdk_state="walk"))
    await asyncio.sleep(0)
    await channel.stop()
    adapter.gate.set()

    assert await first is False
    assert await keepalive is False
    await _ticks(joy, clock, 5)
    assert not joy.active
    assert _drive_frames(link) == []
    assert grpc.setpoints == []


async def test_a_setpoint_after_the_stop_starts_a_new_drive():
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await channel.stop()
    await _ticks(joy, clock, REST_FRAMES)
    assert await channel.set_velocity(FORWARD, "walk", sdk_state="walk") is True
    assert channel.channel == "joy"


async def test_wait_until_rested_is_bounded():
    class StuckJoy:
        active = True

        def unusable_reason(self, gait, robot_type, sdk_state):
            return None

    channel = DriveChannel(FakeGrpc(), StuckJoy(), "auto", lambda: "quad", fallen=UPRIGHT)
    await asyncio.wait_for(channel.wait_until_rested(timeout_s=0.05), 1.0)


# --- /joy only in the robot's real walk (final review C1) --------------------


async def test_auto_drives_grpc_when_the_robot_is_not_in_walk_whatever_the_gait(caplog):
    """The browser sends no gait, so safety_manager defaults every quad DRIVE
    to "walk"; after SET_GAIT flying_trot the gait argument still says walk.
    Only the robot's own state can tell /joy apart from walk curves on trot."""
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state="flying_trot")
    await _ticks(joy, clock, 3)
    assert channel.channel == "grpc"
    assert link.frames == []
    assert grpc.setpoints == [(FORWARD, "walk", None, "flying_trot")]
    assert "drive channel: grpc (robot in flying_trot)" in caplog.text


async def test_auto_drives_grpc_when_the_robot_state_is_unknown():
    channel, grpc, joy, link, clock, _ = _channel()
    await channel.set_velocity(FORWARD, "walk", sdk_state=None)
    assert channel.channel == "grpc"


async def test_joy_mode_drives_a_trotting_robot_on_joy(caplog):
    """Run mode on /joy, as the handheld remote and Dobot's app drive it. Over
    gRPC every key change cancelled the trot sequence and the robot dropped to
    balance_stand between sequences, so each turn hitched (rover-jetson
    2026-11-24); on /joy a key change is only a new stick value."""
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel(mode="joy")
    await channel.set_velocity(FORWARD, "flying_trot", speed_ratio=10, sdk_state="flying_trot")
    await _ticks(joy, clock, 3)
    assert channel.channel == "joy"
    assert grpc.setpoints == []
    assert len(link.frames) == 3
    assert "drive channel: joy" in caplog.text


async def test_auto_drives_a_trotting_robot_on_joy():
    for state in ("flying_trot", "balance_stand"):
        channel, grpc, joy, link, clock, _ = _channel()
        await channel.set_velocity(FORWARD, "flying_trot", sdk_state=state)
        assert channel.channel == "joy", state
        assert grpc.setpoints == []


async def test_a_trot_turn_change_stays_on_joy_with_no_new_start():
    log: list = []
    channel, grpc, joy, link, clock, _ = _channel(mode="joy", log=log)
    await channel.set_velocity(FORWARD, "flying_trot", sdk_state="flying_trot")
    await channel.set_velocity((0.3, 0.0, 0.5), "flying_trot", sdk_state="flying_trot")
    await _ticks(joy, clock, 2)
    assert channel.channel == "joy"
    assert grpc.setpoints == []
    assert not any(e[0] == "set_state" for e in log)


async def test_joy_mode_still_drives_wheel_loco_on_grpc(caplog):
    caplog.set_level(logging.INFO, logger="robot_bridge.drive_channel")
    channel, grpc, joy, link, clock, _ = _channel(mode="joy", robot_type="wheel")
    await channel.set_velocity(FORWARD, "wheel_loco", sdk_state="wheel_loco")
    assert channel.channel == "grpc"
    assert "drive channel: grpc (gait wheel_loco: /joy drives walk and flying_trot and rl only)" in caplog.text


async def test_joy_mode_names_the_robot_state_it_cannot_drive_in():
    """A walk drive on a robot that is not in walk -- what NavSupervisor sends
    (NAV_GAIT) -- still fails: nav must never fall back to gRPC."""
    channel, grpc, joy, link, clock, _ = _channel(mode="joy")
    with pytest.raises(SdkExecutionError, match="flying_trot"):
        await channel.set_velocity(FORWARD, "walk", sdk_state="flying_trot")
    assert grpc.setpoints == []
    assert not joy.active


async def test_auto_drives_joy_from_walk_and_from_balance_stand():
    for state in ("walk", "balance_stand"):
        channel, grpc, joy, link, clock, _ = _channel()
        await channel.set_velocity(FORWARD, "walk", sdk_state=state)
        assert channel.channel == "joy", state


def test_the_joy_driver_is_exposed_for_nav_and_absent_in_grpc_mode():
    """main hands the same JoyDriver to NavSupervisor (Task 8)."""
    channel, _, joy, _, _, _ = _channel("joy")
    assert channel.joy is joy
    grpc_only = DriveChannel(FakeGrpc([]), None, "grpc", lambda: "quad", fallen=UPRIGHT)
    assert grpc_only.joy is None



# --- a fallen robot stops driving (2026-11-10 audit) ---------------------------


class Posture:
    def __init__(self, value="unknown"):
        self.value = value

    def fallen(self):
        return self.value == "fallen"


async def test_a_fall_stops_a_drive_in_progress_from_the_channels_own_loop():
    posture = Posture("upright")
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, None, "grpc", lambda: "quad", fallen=posture.fallen)
    stop = asyncio.Event()
    task = asyncio.create_task(channel.run_watchdog(stop))
    try:
        await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
        await asyncio.sleep(3 * PERIOD)
        assert grpc.stops == 0 and channel.channel == "grpc"
        posture.value = "fallen"
        for _ in range(100):
            if grpc.stops:
                break
            await asyncio.sleep(PERIOD / 2)
        assert grpc.stops == 1
        assert channel.channel is None
        await asyncio.sleep(3 * PERIOD)
        assert grpc.stops == 1  # once per drive, not once per tick
    finally:
        stop.set()
        await asyncio.wait_for(task, 2.0)


async def test_a_fall_stops_a_joy_drive_too():
    posture = Posture("upright")
    channel, grpc, joy, link, clock, _ = _channel(mode="joy")
    channel._fallen = posture.fallen
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    await _ticks(joy, clock, 1)
    assert channel.channel == "joy"
    posture.value = "fallen"
    assert await channel.stop_if_fallen() is True
    assert channel.channel is None
    await _ticks(joy, clock, REST_FRAMES + 2)
    assert not joy.active


@pytest.mark.parametrize("value", ["unknown", "upright"])
async def test_an_unknown_or_upright_posture_never_stops_a_drive(value):
    # A gRPC-only host reads "unknown" forever and must drive exactly as before.
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, None, "grpc", lambda: "quad", fallen=Posture(value).fallen)
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert await channel.stop_if_fallen() is False
    assert grpc.stops == 0 and channel.channel == "grpc"


async def test_a_fallen_robot_with_no_drive_is_left_alone():
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, None, "grpc", lambda: "quad", fallen=Posture("fallen").fallen)
    assert await channel.stop_if_fallen() is False
    assert grpc.stops == 0


async def test_a_posture_check_that_raises_stops_the_drive():
    # Fail closed: a fault in the check is never "carry on".
    def broken():
        raise RuntimeError("detector gone")

    grpc = FakeGrpc()
    channel = DriveChannel(grpc, None, "grpc", lambda: "quad", fallen=broken)
    await channel.set_velocity(FORWARD, "walk", sdk_state="walk")
    assert await channel.stop_if_fallen() is True
    assert grpc.stops == 1


def test_the_fall_check_is_required():
    with pytest.raises(TypeError):
        DriveChannel(FakeGrpc(), None, "grpc", lambda: "quad")


# --- the closed-loop flag (joy_trim.py, 2026-11-11) ---------------------------


class RecordingJoy:
    """Records the keyword arguments each joy setpoint arrives with."""

    def __init__(self, inner):
        self.inner = inner
        self.kwargs: list = []

    def __getattr__(self, name):
        return getattr(self.inner, name)

    async def set_velocity(self, velocity, gait, **kwargs):
        self.kwargs.append(kwargs)
        return await self.inner.set_velocity(velocity, gait, **kwargs)


async def test_the_closed_loop_flag_reaches_joy_and_only_when_asked():
    log: list = []
    joy = RecordingJoy(JoyDriver(FakeLink(log), FakeAdapter(log), 2.0, clock=ManualClock()))
    channel = DriveChannel(FakeGrpc(log), joy, "joy", lambda: "quad", fallen=UPRIGHT)
    await channel.set_velocity(FORWARD, "walk", speed_ratio=100, sdk_state="walk", closed_loop=True)
    await channel.set_velocity(FORWARD, "walk", speed_ratio=80, sdk_state="walk")
    assert [k.get("closed_loop") for k in joy.kwargs] == [True, None]


async def test_a_closed_loop_setpoint_never_falls_back_to_grpc():
    """Mission gait control (0.0.50; until then it went through on gRPC as a
    manual one): Nav2's closed loop is /joy's alone, so with /joy unusable it
    fails loudly, even under auto."""
    channel, grpc, _joy, link, _clock, _kind = _channel("auto")
    link.readers = 0
    with pytest.raises(SdkExecutionError, match="Nav2 drives on /joy only"):
        await channel.set_velocity(FORWARD, "walk", speed_ratio=100, sdk_state="walk", closed_loop=True)
    assert grpc.setpoints == []


@pytest.mark.parametrize("mode", ["auto", "grpc", "joy"])
async def test_rl_is_driven_on_joy_whatever_the_channel_mode(mode):
    channel, grpc, joy, link, clock, _ = _channel(mode)
    if channel._joy is None:  # DRIVE_CHANNEL=grpc builds no /joy driver
        with pytest.raises(SdkExecutionError, match="no /joy channel"):
            await channel.set_velocity(FORWARD, "rl", sdk_state="rl")
        return
    await channel.set_velocity(FORWARD, "rl", sdk_state="rl")
    assert channel.channel == "joy" and grpc.setpoints == []


async def test_rl_never_falls_back_to_a_grpc_walk_sequence():
    channel, grpc, *_ = _channel()
    with pytest.raises(SdkExecutionError, match="RL is driven on /joy only"):
        await channel.set_velocity(FORWARD, "rl", sdk_state="stand_down")
    assert grpc.setpoints == []
