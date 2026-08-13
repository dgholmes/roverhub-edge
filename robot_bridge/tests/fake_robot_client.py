from __future__ import annotations

import threading
from dataclasses import dataclass, field
from typing import List, Tuple

# Per-robot-type state/gait/motion sets, mirroring the real SDK's
# VALID_STATES / VALID_WHEEL_STATES / VALID_GAITS / VALID_WHEEL_GAITS and the
# 12 motions a real miniQuadW reported on 2026-08-04.
#
# Hand-rolled rather than imported from dobot_quad so this fixture never
# touches the vendored SDK (only dobot_adapter.py may), and deliberately NOT
# imported from shared.schemas.robot_capabilities either: if that table is
# wrong, tests using this fake must still fail. An independent second opinion
# is the whole point of a fixture.
#
# Previously this was one flat set covering both types, which meant a test
# could dispatch `balance_stand` to a wheel robot and pass -- exactly the bug
# this change set exists to fix.
QUAD_STATES = {
    "passive", "ready", "stand_down", "balance_stand", "walk", "flying_trot",
    "rl", "choreo", "dance0", "wave", "jump", "backflip", "recovery",
}
WHEEL_STATES = {
    "passive", "ready", "stand_down", "wheel_loco", "drift", "climb", "handstand",
}
QUAD_GAITS = {"walk", "flying_trot"}
WHEEL_GAITS = {"wheel_loco"}
STATE_ALIASES = {"emergency": "passive"}

QUAD_MOTIONS = [
    "passive", "ready", "stand_down", "balance_stand", "walk", "flying_trot",
    "dance0", "wave", "jump", "backflip", "change_mode", "line_walk",
    "rotation", "walk_velocity_seq", "kill_robot",
]
# The exact 12 motion ids the real miniQuadW returned from get_motions().
WHEEL_MOTIONS = [
    "change_mode", "climb", "drift", "handstand", "kill_robot", "line_walk",
    "passive", "ready", "rotation", "stand_down", "wheel_loco",
    "wheel_loco_velocity_seq",
]


@dataclass
class FakeRobotState:
    pos_body: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    vel_body: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    acc_body: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    omega_body: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    ori_body: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    jpos_leg: List[float] = field(default_factory=lambda: [0.0] * 12)
    jvel_leg: List[float] = field(default_factory=lambda: [0.0] * 12)
    jtau_leg: List[float] = field(default_factory=lambda: [0.0] * 12)
    grf_left: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    grf_right: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class FakeStateResponse:
    success: bool
    current_state: str
    current_speed_ratio: int
    obstacle_avoidance_enabled: bool
    robot_state: FakeRobotState = field(default_factory=FakeRobotState)
    message: str = ""


@dataclass
class FakeExecResponse:
    success: bool
    current_state: str = ""
    message: str = ""


@dataclass
class FakeMotionsResponse:
    success: bool
    motion_ids: list
    message: str = ""


class FakeStreamingCall:
    """Stand-in for a gRPC streaming call handle, which is what makes a held
    velocity sequence interruptible.

    Iterating yields nothing and ends immediately: the real progress stream must
    be drained or gRPC applies flow control, but nothing reads the values, and a
    test must not block on a stream that never closes.
    """

    def __init__(self, request):
        self.request = request
        self.cancelled = False

    def __iter__(self):
        return iter(())

    def cancel(self):
        self.cancelled = True


class FakeGrpcStub:
    """Records ExecuteSequence requests and hands back cancellable calls."""

    def __init__(self):
        self.calls: list = []

    def ExecuteSequence(self, request):  # noqa: N802 - mirrors the generated stub
        call = FakeStreamingCall(request)
        self.calls.append(call)
        return call

    @property
    def velocity_strings(self) -> list:
        """The `velocity_sequence` parameter of every request, in order."""
        out = []
        for call in self.calls:
            for motion in call.request.sequence.motions:
                for param in motion.parameters:
                    if param.key == "velocity_sequence":
                        out.append(param.string_value)
        return out

    @property
    def motion_ids(self) -> list:
        return [m.motion_id for c in self.calls for m in c.request.sequence.motions]


class FakeRobotClient:
    """Test-only stand-in for dobot_quad.RobotClient's method surface used by
    dobot_adapter.py. Battery has no real SDK/DDS source this round (no BMS/
    DDS simulation exists) -- battery_percent is a static fixture value, not
    a simulated drain."""

    def __init__(self, robot_type: str = "quad", battery_percent: float = 87.5):
        if robot_type not in ("quad", "wheel"):
            raise ValueError("robot_type must be 'quad' or 'wheel'")
        self.robot_type = robot_type
        self.battery_percent = battery_percent
        self._state = "stand_down"
        self._speed_ratio = 50
        self._obstacle_avoidance = True
        self._pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._vel: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.safety_ready_called = False
        self.safety_ready_thread = None
        self.last_velocity_sequence = None
        self.last_line_walk = None
        self.last_rotate = None
        self.last_circle = None
        self.last_balance_call = None
        self.last_balance_sequence = None
        self.last_pose_call = None
        self._execution_failure: str | None = None
        self._executions_return_none = False
        # Continuous manual control (DRIVE) bypasses the velocity_sequence()
        # wrapper and drives stub.ExecuteSequence directly, because only the raw
        # call can be cancelled mid-sequence. See
        # dobot_adapter.open_velocity_stream.
        self.stub = FakeGrpcStub()

    def fail_executions(self, message: str) -> None:
        """Make every subsequent motion call report a robot-side failure.

        The real SDK's execute() returns its final SequenceProgress with
        success=False and a message when the robot refuses a motion -- it does
        NOT raise. A fake that can only ever return success=True cannot catch a
        bridge that forgets to check, which is exactly how a robot-reported
        failure came to be stamped execution_completed. See the 2026-08-12
        PRD-vs-SDK audit, finding F2.
        """
        self._execution_failure = message

    def swallow_executions(self) -> None:
        """Make every subsequent motion call return None.

        Mirrors the real execute()'s `except grpc.RpcError: return None` path --
        a transport failure mid-sequence is swallowed by the SDK and surfaces to
        the caller as an ordinary None return, indistinguishable from success
        unless the caller checks.
        """
        self._executions_return_none = True

    def _exec_result(self) -> "FakeExecResponse | None":
        if self._executions_return_none:
            return None
        if self._execution_failure is not None:
            return FakeExecResponse(
                success=False, current_state=self._state, message=self._execution_failure,
            )
        return FakeExecResponse(success=True, current_state=self._state)

    def enable_safety_ready(self) -> None:
        # Records the calling thread because the real SDK installs a SIGINT
        # handler here, and CPython only allows signal.signal() on the main
        # thread. Offloading this call to a worker killed the bridge at
        # startup, and the fake could not catch it until it recorded this.
        self.safety_ready_called = True
        self.safety_ready_thread = threading.current_thread()

    def is_quad_wheel(self) -> bool:
        return self.robot_type == "wheel"

    def get_current_state_name(self) -> str:
        return self._state

    def _states(self) -> set:
        return WHEEL_STATES if self.robot_type == "wheel" else QUAD_STATES

    def _gaits(self) -> set:
        return WHEEL_GAITS if self.robot_type == "wheel" else QUAD_GAITS

    def set_target_state(self, target_state: str, show_progress=True) -> FakeExecResponse:
        norm = STATE_ALIASES.get(target_state, target_state)
        if norm not in self._states():
            raise ValueError(f"state {norm!r} is not valid for {self.robot_type}")
        result = self._exec_result()
        if result is not None and not result.success:
            # A refused state switch leaves the robot where it was.
            return result
        self._state = norm
        return result

    def get_obstacle_avoidance(self) -> bool:
        return self._obstacle_avoidance

    def set_obstacle_avoidance(self, enable: bool) -> FakeExecResponse:
        self._obstacle_avoidance = bool(enable)
        return self._exec_result()

    def change_mode(self, show_progress=True):
        # Deliberately does NOT flip robot_type. change_mode() switches gait on
        # quad (walk <-> flying_trot) and leg configuration on wheel (parallel
        # <-> X). Robot type is physical hardware -- the SDK exposes
        # get_robot_type() and no setter RPC.
        self._state = "change_mode"
        return self._exec_result()

    def set_speed_ratio(self, ratio: int):
        self._speed_ratio = ratio
        return self._exec_result()

    def velocity_sequence(self, steps, gait="walk", speed_ratio=None, stand_down_after=True, show_progress=True):
        # The real SDK maps gait -> motion id (walk -> walk_velocity_seq,
        # wheel_loco -> wheel_loco_velocity_seq) and rejects a gait the
        # connected type can't perform. Enforcing that here is what makes the
        # "wheel drive silently sent walk" bug testable.
        if gait not in self._gaits():
            raise ValueError(f"gait {gait!r} is not valid for {self.robot_type}")
        self.last_velocity_sequence = {
            "steps": steps,
            "gait": gait,
            "speed_ratio": speed_ratio,
            "stand_down_after": stand_down_after,
        }
        return self._exec_result()

    def line_walk(self, direction, distance=3.0, show_progress=True):
        self.last_line_walk = {"direction": direction, "distance": distance}
        return self._exec_result()

    def rotate(self, direction="left", angle=90.0, show_progress=True):
        self.last_rotate = {"direction": direction, "angle": angle}
        return self._exec_result()

    def circle(self, direction="left", turns=1, show_progress=True):
        self.last_circle = {"direction": direction, "turns": turns}
        return self._exec_result()

    def balance_pitch(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("pitch", value, duration, mode)
        return self._exec_result()

    def balance_yaw(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("yaw", value, duration, mode)
        return self._exec_result()

    def balance_roll(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("roll", value, duration, mode)
        return self._exec_result()

    def balance_height(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("height", value, duration, mode)
        return self._exec_result()

    def balance_neutral(self, duration=0.5, show_progress=True):
        self.last_balance_call = ("neutral", 0.0, duration, "dynamic")
        return self._exec_result()

    def balance_sequence(self, motions, show_progress=True):
        self.last_balance_sequence = motions
        return self._exec_result()

    def dynamic_pose(self, duration=2.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, height_m=0.0, show_progress=True):
        self.last_pose_call = ("dynamic", duration, roll_deg, pitch_deg, yaw_deg, height_m)
        return self._exec_result()

    def static_pose(self, duration=2.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, height_m=0.0, show_progress=True):
        self.last_pose_call = ("static", duration, roll_deg, pitch_deg, yaw_deg, height_m)
        return self._exec_result()

    def get_motions(self):
        names = WHEEL_MOTIONS if self.robot_type == "wheel" else QUAD_MOTIONS
        return FakeMotionsResponse(success=True, motion_ids=list(names))

    def get_state(self) -> FakeStateResponse:
        return FakeStateResponse(
            success=True,
            current_state=self._state,
            current_speed_ratio=self._speed_ratio,
            obstacle_avoidance_enabled=self._obstacle_avoidance,
            robot_state=FakeRobotState(pos_body=self._pos, vel_body=self._vel),
        )

    def close(self) -> None:
        pass
