"""stairs_drive: the stairs controller drives through the bridge's own drive
channel (/joy or gRPC), as DRIVE and Nav2 do (spec 2026-12-12 section 2).

The /joy side is the real JoyDriver over test_joy_driver's FakeLink and the
real DriveChannel; the gRPC side is test_drive_channel's recording fake.
"""
import asyncio

import pytest

from drive_channel import DriveChannel
from joy_driver import JoyDriver
from joy_mapping import FORWARD_AXIS, STRAFE_AXIS, TURN_AXIS
from stairs_drive import ChannelStairsDrive
from stairs_step import StairsStopped
from test_drive_channel import UPRIGHT, FakeGrpc
from test_joy_driver import FakeAdapter, FakeLink, ManualClock
from velocity_driver import STOPPED


def rig(mode="joy", sdk_state="walk"):
    link = FakeLink()
    clock = ManualClock()
    joy = JoyDriver(link, FakeAdapter([]), 2.0, clock=clock)
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, joy, mode, lambda: "quad", fallen=UPRIGHT)
    state = {"sdk": sdk_state}
    drive = ChannelStairsDrive(channel, sdk_state=lambda: state["sdk"], robot_type=lambda: "quad")
    return drive, channel, joy, grpc, link, state


async def test_on_joy_the_forward_command_is_the_operators_stick_and_never_a_crab():
    drive, channel, joy, grpc, link, _ = rig("joy")
    await drive.set_velocity((0.64, 0.3, 0.0), "walk")     # a vy asked for is dropped
    await joy.tick()
    axes, buttons = link.frames[-1]
    assert channel.channel == "joy" and grpc.setpoints == []
    assert axes[FORWARD_AXIS] == pytest.approx(0.64, abs=1e-9)   # the stick held on 2026-11-29
    assert axes[STRAFE_AXIS] == 0.0 and axes[TURN_AXIS] == 0.0
    assert not any(buttons)


async def test_a_yaw_correction_goes_out_as_a_turn_stick_with_the_curves_floor():
    drive, _channel, joy, _grpc, link, _ = rig("joy")
    await drive.set_velocity((0.64, 0.0, 0.05), "walk")
    await joy.tick()
    axes, _ = link.frames[-1]
    # TURN_CURVE's dead-zone jump: the smallest correction /joy makes is stick 0.3.
    assert axes[TURN_AXIS] == pytest.approx(0.3) and axes[FORWARD_AXIS] == pytest.approx(0.64)
    await drive.set_velocity((0.64, 0.0, -0.05), "walk")
    await joy.tick()
    assert link.frames[-1][0][TURN_AXIS] == pytest.approx(-0.3)


async def test_the_same_command_again_is_a_keepalive_that_changes_nothing():
    drive, channel, joy, _grpc, link, _ = rig("joy")
    await drive.set_velocity((0.64, 0.0, 0.0), "walk")
    await joy.tick()
    first = link.frames[-1]
    for _ in range(30):
        assert await drive.set_velocity((0.64, 0.0, 0.0), "walk") is False
        await joy.tick()
    assert link.frames[-1] == first and channel.channel == "joy" and joy.active
    assert await drive.top_up() is False


async def test_stop_rests_the_sticks_at_once():
    drive, channel, joy, _grpc, link, _ = rig("joy")
    await drive.set_velocity((0.64, 0.0, 0.1), "walk")
    await joy.tick()
    await drive.stop()
    await joy.tick()
    axes, _ = link.frames[-1]
    assert axes[FORWARD_AXIS] == 0.0 and axes[TURN_AXIS] == 0.0
    assert joy.active and channel.channel is None   # resting frames, and the drive is over
    assert drive.lost() is None               # stopped by us: nothing lost


async def test_a_remote_taking_over_is_reported_lost_and_never_restarted_on_grpc():
    drive, channel, joy, grpc, link, _ = rig("auto")
    await drive.set_velocity((0.64, 0.0, 0.0), "walk")
    await joy.tick()
    assert channel.channel == "joy"
    link.remote = True
    await joy.tick()                          # the remote silences /joy
    assert "remote" in drive.lost()
    assert grpc.setpoints == []


async def test_on_grpc_the_number_goes_into_the_sequence_unchanged():
    drive, channel, _joy, grpc, _link, _ = rig("grpc")
    await drive.set_velocity((0.64, 0.2, 0.1), "walk")
    assert grpc.setpoints[-1][0] == (0.64, 0.0, 0.1)
    await drive.set_velocity(STOPPED, "walk")
    assert grpc.setpoints[-1][0] == STOPPED
    await drive.stop()
    assert grpc.stops >= 1


async def test_under_joy_a_robot_not_in_its_gait_fails_loudly_rather_than_falling_back():
    drive, _channel, _joy, grpc, _link, _ = rig("joy", sdk_state="ready")
    with pytest.raises(Exception, match="joy"):
        await drive.set_velocity((0.64, 0.0, 0.0), "walk")
    assert grpc.setpoints == []


# --- the real controller, climbing over the channel ------------------------------------------


class ChannelWorldDrive:
    """A DriveChannel stand-in that moves test_stairs_controller's world: what
    the controller holds is what the robot walks."""

    mode = "joy"

    def __init__(self, world):
        self.world = world
        self.channel = None
        self.setpoints = []
        self.stops = 0
        self.joy = None

    async def set_velocity(self, velocity, gait, *, sdk_state=None, **_kw):
        self.setpoints.append((tuple(velocity), gait, sdk_state))
        self.world.v = tuple(velocity)
        self.channel = None if tuple(velocity) == STOPPED else "joy"
        return True

    async def stop(self):
        self.stops += 1
        self.channel = None
        self.world.v = STOPPED


async def test_the_controller_climbs_through_the_bridge_drive_not_a_stream_of_its_own():
    from test_stairs_controller import Rig, run

    rig = Rig()
    drive = ChannelWorldDrive(rig.world)
    rig.controller._driver = ChannelStairsDrive(drive, sdk_state=lambda: rig.adapter.sdk_state,
                                                forward_is_stick=False)
    await run(rig)
    assert rig.adapter.streams == []                       # no gRPC stream of its own
    assert drive.setpoints and all(v[1] == 0.0 for v, _g, _s in drive.setpoints)   # never a crab
    assert all(gait == "walk" for _v, gait, _s in drive.setpoints)
    assert {s for _v, _g, s in drive.setpoints} == {"walk"}  # /joy is told the robot's own state
    assert [s[0] for s in rig.switched] == [1]


async def test_a_second_estop_holds_through_the_bridge_drive():
    from test_stairs_controller import Rig, run

    rig = Rig()
    drive = ChannelWorldDrive(rig.world)
    rig.controller._driver = ChannelStairsDrive(drive, sdk_state=lambda: rig.adapter.sdk_state,
                                                forward_is_stick=False)
    out = {}

    def press():
        rig.estop = True
        rig.controller.request_stop("estop")
        out["hold"] = asyncio.ensure_future(rig.controller.hold_now())
        rig.at(rig.clock.t + 5.0, lambda: rig.controller.request_stop("stop_mission"))

    rig.at(6.0, press)
    with pytest.raises(StairsStopped) as stopped:
        await run(rig)
    await out["hold"]
    assert stopped.value.where == "flight" and "estop_hold" in stopped.value.detail
    assert drive.stops >= 1 and rig.world.v == STOPPED
    assert rig.adapter.states == ["walk", "balance_stand"]


# --- the yaw trim on a flight (2026-12-12, task 3b) ---------------------------------------


def test_joy_reports_its_turn_floor_and_grpc_has_none():
    drive, *_ = rig("joy")
    command, effect = drive.yaw_floor(walking=True)
    assert command == pytest.approx(0.18)            # TURN_CURVE's first point: stick 0.3
    assert effect == pytest.approx(0.37, abs=0.01)   # what stick 0.3 turns walking (WALK_TURN_CURVE)
    assert drive.yaw_floor(walking=False) == (pytest.approx(0.18), pytest.approx(0.18))
    grpc_drive, *_ = rig("grpc")
    assert grpc_drive.yaw_floor() == (0.0, 0.0)


def _controller(driver):
    from stairs_controller import StairsConfig, StairsController
    from test_command_sender import _StubAdapter
    return StairsController(_StubAdapter(sdk_state="walk"), StairsConfig(enabled=True), odometry=lambda: None,
                            position=lambda: None, driver=driver)


@pytest.mark.parametrize("trim", [0.04, 0.1, -0.12, 0.15])
def test_a_trim_under_the_joy_floor_is_duty_cycled_to_its_mean(trim):
    """/joy cannot turn slower than ~0.37 rad/s walking: a trim under the
    0.15 rad/s cap goes out as 0 or one tick of the floor, so the MEAN
    turn rate is the trim, never 0.37 held."""
    drive, *_ = rig("joy")
    c = _controller(drive)
    command, effect = c._yaw_floor()
    sent = [c._duty_yaw(trim, command, effect) for _ in range(200)]
    assert set(sent) <= {0.0, command, -command}
    mean_effect = sum(effect if s > 0 else -effect if s < 0 else 0.0 for s in sent) / len(sent)
    assert mean_effect == pytest.approx(trim, abs=0.01)


def test_a_trim_inside_the_deadband_sends_no_turn():
    drive, *_ = rig("joy")
    c = _controller(drive)
    command, effect = c._yaw_floor()
    assert all(c._duty_yaw(0.015, command, effect) == 0.0 for _ in range(100))
