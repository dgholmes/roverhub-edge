"""Mission gait control, Task 4 (0.0.50): Nav2 walks a goal in the goal's gait.

A route leg names its gait (NavGotoParams.gait); a tapped goal names none and
walks in the gait the robot is in when Nav2 can drive it, else the robot
type's default. The walk switches standing before it starts (command_sender
_switch_for_walk), and a switch the robot refuses fails the goal -- it never
walks in another gait instead. In trot, RL and wheel_loco Nav2 never sends
sideways, its linear speed has its own cap, and commanded vs measured speed
is logged. Wheel robots: Nav2 drives wheel_loco over /joy too; manual DRIVE
on wheel keeps gRPC.
"""
import logging

import pytest

from drive_channel import DriveChannel
from joy_driver import JoyDriver
from joy_mapping import STRAFE_AXIS
from nav_link import CmdVel
from nav_supervisor import nav_goal_gait
from shared.schemas.commands import NavGotoParams
from test_command_sender import NAV_MAP, nav_rig
from test_drive_channel import FORWARD, UPRIGHT, FakeGrpc
from test_joy_driver import FakeAdapter, FakeLink, ManualClock, Odom
from test_nav_supervisor import Rig

GOAL = dict(x_m=1.5, y_m=-2.0, yaw_rad=None, map_id=NAV_MAP, floor_id="f1")


# --- which gait a goal walks in ------------------------------------------------


@pytest.mark.parametrize("gait,sdk_state,robot_type,expected", [
    ("rl", "walk", "quad", "rl"),               # the goal's own word wins
    (None, "rl", "quad", "rl"),                 # tap-to-walk: the robot's gait
    (None, "flying_trot", "quad", "flying_trot"),
    (None, "balance_stand", "quad", "walk"),    # not a nav gait: the default
    (None, None, "quad", "walk"),
    (None, "wheel_loco", "wheel", "wheel_loco"),
    (None, "drift", "wheel", "wheel_loco"),     # drift is no nav gait
    (None, None, None, "walk"),                 # unknown type: quad's table
])
def test_nav_goal_gait(gait, sdk_state, robot_type, expected):
    params = NavGotoParams(**GOAL, gait=gait)
    assert nav_goal_gait(params, sdk_state, robot_type) == expected


def _follow(rig):
    """The robot answers try_set_state, and telemetry reads it back."""
    original = rig.adapter.try_set_state

    async def try_set_state(target, timeout_s):
        ok = await original(target, timeout_s)
        if ok:
            rig.adapter._sdk_state = target
            rig.state.update(target, "MANUAL", target, rig.adapter.robot_type)
        return ok

    rig.adapter.try_set_state = try_set_state


def _switches(rig):
    return [entry[1] for entry in rig.log if entry[0] == "try_set_state"]


async def test_tap_to_walk_uses_current_gait(make_config):
    rig = await nav_rig(make_config, sdk_state="rl")
    cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.sup.gait == "rl"
    assert _switches(rig) == []


async def test_tap_to_walk_from_balance_stand_walks(make_config):
    rig = await nav_rig(make_config, sdk_state="balance_stand")
    cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.sup.gait == "walk"
    # balance_stand -> walk stays the drive's first-stick switch, as before.
    assert _switches(rig) == []


async def test_goal_switches_standing_first(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    _follow(rig)
    cmd = await rig.goto(gait="rl")
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert _switches(rig) == ["rl"]
    kinds = [entry[0] if entry[0] == "try_set_state" else next(iter(entry[1]))
             for entry in rig.log if entry[0] in ("try_set_state", "write")]
    assert kinds.index("try_set_state") < kinds.index("goal")
    assert rig.sup.gait == "rl"
    assert rig.drive.sets == []


async def test_failed_switch_fails_goal(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.adapter.try_set_state_answers = False
    cmd = await rig.goto(accept=False, gait="rl")
    assert cmd.current_stage == "execution_failed"
    assert "rl" in cmd.failure_reason and cmd.failure_reason.startswith("REJECTED_GAIT_SWITCH"), cmd.failure_reason
    assert rig.goals() == [] and rig.drive.sets == []
    assert not rig.sup.armed and rig.safety.control_owner is None


async def test_no_gait_switch_on_a_flight(make_config):
    rig = await nav_rig(make_config, sdk_state="walk")
    rig.sup.flight_lock = (0.0, 0.1)
    cmd = await rig.goto(accept=False, gait="rl")
    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith("REJECTED_GAIT_SWITCH"), cmd.failure_reason
    assert "flight" in cmd.failure_reason
    assert _switches(rig) == [] and rig.goals() == []


async def test_same_gait_no_switch(make_config):
    rig = await nav_rig(make_config, sdk_state="flying_trot")
    cmd = await rig.goto(gait="flying_trot")
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert _switches(rig) == []


# --- the stick: no sideways, a cap, a log --------------------------------------


@pytest.mark.parametrize("gait", ["flying_trot", "rl"])
async def test_closed_loop_trot_rl_no_sideways(gait):
    clock = ManualClock()
    driver = JoyDriver(FakeLink(), FakeAdapter(), 2.0, clock=clock, measured_velocity=Odom(vx=0.3))
    await driver.set_velocity((0.3, 0.2, 0.0), gait, speed_ratio=100, sdk_state=gait, closed_loop=True)
    assert driver._frame[0][STRAFE_AXIS] == 0.0
    # And open loop (JOY_CLOSED_LOOP=off) too.
    off = JoyDriver(FakeLink(), FakeAdapter(), 2.0, clock=clock, closed_loop="off")
    await off.set_velocity((0.3, 0.2, 0.0), gait, speed_ratio=100, sdk_state=gait, closed_loop=True)
    assert off._frame[0][STRAFE_AXIS] == 0.0


async def test_closed_loop_walk_keeps_its_strafe():
    driver = JoyDriver(FakeLink(), FakeAdapter(), 2.0, clock=ManualClock(), measured_velocity=Odom())
    await driver.set_velocity((0.3, 0.2, 0.0), "walk", speed_ratio=100, sdk_state="walk", closed_loop=True)
    assert driver._frame[0][STRAFE_AXIS] != 0.0


def _gait_rig(make_config, state=("rl", "quad"), caps=None):
    r = Rig(make_config)
    r.sup._gait_caps = dict(caps or {"flying_trot": 0.25, "rl": 0.2, "wheel_loco": 0.3})
    r.state.update(state[0], "MANUAL", state[0], state[1])
    r.state.mark_refreshed(r.clock())
    return r


async def test_trot_rl_speed_cap(make_config):
    r = _gait_rig(make_config)
    r.sup.arm(gait="rl")
    r.fresh(CmdVel(vx=0.4, vy=0.1, wz=0.2, captured_at=0.0))
    await r.sup.tick()
    (vx, vy, wz), gait, _ratio, _state = r.drive.sets[-1]
    assert gait == "rl"
    assert vx == pytest.approx(0.2) and vy == 0.0
    assert wz == pytest.approx(0.1)  # one factor for the curve, as every cap
    assert r.drive.closed_loops[-1] is True


async def test_walk_goal_is_not_capped_by_a_gait_limit(make_config):
    r = _gait_rig(make_config, state=("walk", "quad"))
    r.sup.arm(gait="walk")
    r.fresh(CmdVel(vx=0.4, vy=0.0, wz=0.2, captured_at=0.0))
    await r.sup.tick()
    (vx, _vy, _wz), gait, _ratio, _state = r.drive.sets[-1]
    assert gait == "walk" and vx == pytest.approx(0.4)


async def test_gait_cleared_by_disarm(make_config):
    r = _gait_rig(make_config)
    r.sup.arm(gait="rl")
    assert r.sup.gait == "rl"
    r.sup.disarm()
    assert r.sup.gait is None


async def test_commanded_vs_measured_logged(caplog):
    clock = ManualClock()
    driver = JoyDriver(FakeLink(), FakeAdapter(), 2.0, clock=clock, measured_velocity=Odom(vx=0.25, wz=0.05))
    with caplog.at_level(logging.INFO, logger="robot_bridge.joy_driver"):
        for _ in range(60):  # ~2.7 s at 22 Hz
            await driver.set_velocity((0.3, 0.0, 0.1), "rl", speed_ratio=100, sdk_state="rl", closed_loop=True)
            clock.advance(1.0 / 22)
    lines = [r.getMessage() for r in caplog.records if "commanded" in r.getMessage()]
    assert 2 <= len(lines) <= 3, lines
    assert "rl" in lines[0] and "measured" in lines[0]


async def test_walk_goal_logs_no_commanded_vs_measured(caplog):
    clock = ManualClock()
    driver = JoyDriver(FakeLink(), FakeAdapter(), 2.0, clock=clock, measured_velocity=Odom(vx=0.25))
    with caplog.at_level(logging.INFO, logger="robot_bridge.joy_driver"):
        for _ in range(30):
            await driver.set_velocity((0.3, 0.0, 0.1), "walk", speed_ratio=100, sdk_state="walk", closed_loop=True)
            clock.advance(1.0 / 22)
    assert not [r for r in caplog.records if "commanded" in r.getMessage()]


# --- wheel robots ---------------------------------------------------------------


def test_joy_closed_loop_usable_on_wheel_loco():
    driver = JoyDriver(FakeLink(), FakeAdapter(), 2.0)
    assert driver.unusable_reason("wheel_loco", "wheel", "wheel_loco", closed_loop=True) is None
    # Manual driving keeps refusing the wheel robot on /joy.
    assert driver.unusable_reason("wheel_loco", "wheel", "wheel_loco") is not None
    # Not a nav gait for its type.
    assert driver.unusable_reason("rl", "wheel", "wheel_loco", closed_loop=True) is not None
    assert driver.unusable_reason("wheel_loco", "quad", "walk", closed_loop=True) is not None
    assert driver.unusable_reason("walk", "wheel", "wheel_loco", closed_loop=True) is not None


async def test_wheel_nav_on_joy(make_config):
    r = _gait_rig(make_config, state=("wheel_loco", "wheel"))
    assert r.sup.may_drive() is None
    r.sup.arm()  # no gait named: the robot type's default
    assert r.sup.gait == "wheel_loco"
    r.fresh(CmdVel(vx=0.6, vy=0.2, wz=0.0, captured_at=0.0))
    await r.sup.tick()
    (vx, vy, _wz), gait, _ratio, _state = r.drive.sets[-1]
    assert gait == "wheel_loco" and vy == 0.0 and vx == pytest.approx(0.3)
    assert r.drive.closed_loops[-1] is True


async def test_wheel_nav_drive_channel_picks_joy():
    link, clock = FakeLink(), ManualClock()
    joy = JoyDriver(link, FakeAdapter(), 2.0, clock=clock, measured_velocity=Odom())
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, joy, "joy", lambda: "wheel", fallen=UPRIGHT)
    await channel.set_velocity(FORWARD, "wheel_loco", speed_ratio=100, sdk_state="wheel_loco", closed_loop=True)
    assert channel.channel == "joy" and grpc.setpoints == []
    assert joy._frame[0][STRAFE_AXIS] == 0.0


async def test_closed_loop_never_falls_back_to_grpc():
    link = FakeLink()
    link.readers = 0  # nobody reads /joy
    joy = JoyDriver(link, FakeAdapter(), 2.0, clock=ManualClock())
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, joy, "joy", lambda: "wheel", fallen=UPRIGHT)
    with pytest.raises(Exception, match="/joy"):
        await channel.set_velocity(FORWARD, "wheel_loco", sdk_state="wheel_loco", closed_loop=True)
    assert grpc.setpoints == []


async def test_manual_wheel_drive_unchanged():
    joy = JoyDriver(FakeLink(), FakeAdapter(), 2.0, clock=ManualClock())
    grpc = FakeGrpc()
    channel = DriveChannel(grpc, joy, "joy", lambda: "wheel", fallen=UPRIGHT)
    await channel.set_velocity(FORWARD, "wheel_loco", speed_ratio=50, sdk_state="wheel_loco")
    assert channel.channel == "grpc" and len(grpc.setpoints) == 1


async def test_wheel_in_drift_switches_to_wheel_loco_first(make_config):
    rig = await nav_rig(make_config, sdk_state="drift")
    rig.adapter.robot_type = "wheel"
    rig.state.update("drift", "MANUAL", "drift", "wheel")
    _follow(rig)
    cmd = await rig.goto()
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert _switches(rig) == ["wheel_loco"]
    assert rig.sup.gait == "wheel_loco"
