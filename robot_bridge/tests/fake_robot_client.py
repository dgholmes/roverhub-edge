from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from types import SimpleNamespace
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
    "rl", "gongxi", "dance0", "wave", "jump", "backflip", "recovery",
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


class FakeRpcCancelled(Exception):
    """What iterating a cancelled call raises. The real call raises
    grpc.RpcError with StatusCode.CANCELLED; the SDK's execute() catches that and
    returns None. Its own class here so this fixture needs no grpc import."""


class FakeRpcError(Exception):
    """What a unary RPC raises when the robot does not answer: the real one is
    grpc's _InactiveRpcError, carrying code() and details(). UNAVAILABLE is an
    unreachable robot (~3.07 s on hardware), DEADLINE_EXCEEDED a deadline;
    CANCELLED is what a call still open on a channel gets when it is closed."""

    def __init__(self, code_name: str = "UNAVAILABLE", details: str = "failed to connect to all addresses"):
        super().__init__(f"{code_name}: {details}")
        self._code = SimpleNamespace(name=code_name)
        self._details = details

    def code(self):
        return self._code

    def details(self):
        return self._details


# How long a held call waits for a cancel or release before giving up. A test
# that forgets to release must fail, not hang the suite.
HOLD_TIMEOUT_S = 5.0


class FakeStreamingCall:
    """Stand-in for a gRPC streaming call handle, which is what makes a motion
    interruptible.

    By default iterating yields nothing and ends immediately: the real progress
    stream must be drained or gRPC applies flow control, but a test must not
    block on a stream that never closes.

    While its stub is holding (`FakeGrpcStub.hold_motions()`), iteration instead
    blocks -- standing in for a motion the robot is still executing -- until
    `.cancel()` (then raises FakeRpcCancelled, as the real call raises CANCELLED)
    or the stub releases it.
    """

    def __init__(self, request, release=None):
        self.request = request
        self.cancelled = False
        self._release = release
        self._wake = threading.Event()

    def __iter__(self):
        if self._release is not None:
            give_up_at = time.monotonic() + HOLD_TIMEOUT_S
            while not (self.cancelled or self._release.is_set()):
                if time.monotonic() > give_up_at:
                    raise AssertionError("held fake motion was never cancelled or released")
                self._wake.wait(timeout=0.01)
        if self.cancelled:
            raise FakeRpcCancelled("CANCELLED")
        return iter(())

    def cancel(self):
        self.cancelled = True
        self._wake.set()


class FakeGrpcStub:
    """Records ExecuteSequence requests and hands back cancellable calls."""

    def __init__(self):
        self.calls: list = []
        self._release = None
        # Set each time a call is opened, so a test can wait for a motion to be
        # genuinely in flight before firing the E-Stop at it.
        self.started = threading.Event()

    def hold_motions(self) -> None:
        """Make every subsequently opened call block until cancelled or released."""
        self._release = threading.Event()

    def release_motions(self) -> None:
        if self._release is not None:
            self._release.set()
        self._release = None

    def ExecuteSequence(self, request):  # noqa: N802 - mirrors the generated stub
        call = FakeStreamingCall(request, release=self._release)
        self.calls.append(call)
        self.started.set()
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


class FakeVideoManager:
    """Stands in for the SDK's `robot.video` (VideoStreamManager). `open()` takes
    a CameraId value and blocks until the stream flows; here it returns at once,
    or raises whatever `fail_next` holds."""

    def __init__(self):
        self.opened: list[int] = []
        self.closed: list[int] = []
        self.fail_next: list[Exception] = []
        # Per-camera StreamState value; tests set "error" to simulate the SDK
        # giving up after the robot rebooted.
        self.states: dict[int, str] = {}

    def open(self, camera) -> str:
        if self.fail_next:
            raise self.fail_next.pop(0)
        self.opened.append(int(camera))
        self.states[int(camera)] = "ready"
        return f"rtsp://192.168.5.2:8554/camera{int(camera) + 1}"

    def close(self, camera) -> None:
        self.closed.append(int(camera))

    def holds(self, camera: int) -> int:
        """The SDK's reference count for `camera`: opens minus closes."""
        return self.opened.count(camera) - self.closed.count(camera)

    def get_stream_info(self, camera):
        state = self.states.get(int(camera), "stopped")
        return SimpleNamespace(state=SimpleNamespace(value=state))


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
        # True: like the firmware on our robots since 2026-10-16, which accepts
        # every transition out of `passive` and never makes it.
        self.passive_is_one_way = False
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
        # Leg-light calls, in order: ("set", r, g, b, brightness) or ("reset",).
        # The real SDK returns a bare bool for both and never raises.
        self.led_calls: list[tuple] = []
        self.leds_accepted = True
        self.video = FakeVideoManager()
        # The robot link (tracker 2-02). When set, every read (get_state,
        # get_current_state_name, get_motions) raises it -- the robot not
        # answering. While `_read_hold` is set, every read instead blocks until
        # released or until close(), which ends it CANCELLED as closing a real
        # channel does: a read stuck on a connection that died without a reset.
        self.read_error: Exception | None = None
        self._read_hold: threading.Event | None = None
        self.reads_held = 0
        self.closed = False

    def fail_reads(self, error: Exception | None = None) -> None:
        self.read_error = error if error is not None else FakeRpcError("UNAVAILABLE")

    def answer_reads(self) -> None:
        self.read_error = None

    def hold_reads(self) -> None:
        self._read_hold = threading.Event()

    def release_reads(self) -> None:
        if self._read_hold is not None:
            self._read_hold.set()
            self._read_hold = None

    def _before_read(self) -> None:
        hold = self._read_hold
        if hold is not None:
            self.reads_held += 1
            if not hold.wait(timeout=HOLD_TIMEOUT_S):
                raise AssertionError("held fake read was never released or closed")
            if self.closed:
                raise FakeRpcError("CANCELLED", "Channel closed!")
        if self.read_error is not None:
            raise self.read_error

    def set_all_legs_rgb(self, r, g, b, brightness=255, verbose=False) -> bool:
        self.led_calls.append(("set", r, g, b, brightness))
        return self.leds_accepted

    def reset_legs(self, legs=None, verbose=False) -> bool:
        self.led_calls.append(("reset",))
        return self.leds_accepted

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

    def _execute(self, motion_id: str, **params) -> "FakeExecResponse | None":
        """Mirrors the real `RobotClient.execute()`: open ONE ExecuteSequence
        stream through `self.stub`, iterate it to the end, and return None if it
        was cancelled.

        Every motion method below routes through here, and that is load-bearing:
        the adapter makes motions cancellable by intercepting `stub.ExecuteSequence`
        while the SDK wrapper runs, exactly as the real wrapper would call it. A
        fake whose motion methods never touched the stub could not catch an
        adapter that failed to.
        """
        motion = SimpleNamespace(
            motion_id=motion_id,
            parameters=[
                SimpleNamespace(key=k, value=v, string_value=v if isinstance(v, str) else "")
                for k, v in params.items()
            ],
        )
        request = SimpleNamespace(sequence=SimpleNamespace(motions=[motion]))
        call = self.stub.ExecuteSequence(request)
        try:
            for _ in call:
                pass
        except FakeRpcCancelled:
            return None
        return self._exec_result()

    def get_speed_ratio(self) -> int:
        return self._speed_ratio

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
        self._before_read()
        return self._state

    def _states(self) -> set:
        return WHEEL_STATES if self.robot_type == "wheel" else QUAD_STATES

    def _gaits(self) -> set:
        return WHEEL_GAITS if self.robot_type == "wheel" else QUAD_GAITS

    def set_target_state(self, target_state: str, show_progress=True) -> FakeExecResponse:
        norm = STATE_ALIASES.get(target_state, target_state)
        if norm not in self._states():
            raise ValueError(f"state {norm!r} is not valid for {self.robot_type}")
        if self.passive_is_one_way and self._state == "passive":
            # Current firmware (2026-10-26): accepted, never reached. Opens a
            # real stream so a test can hold it and see it cancelled.
            request = SimpleNamespace(sequence=SimpleNamespace(motions=[norm]))
            call = self.stub.ExecuteSequence(request)
            try:
                for _ in call:
                    pass
            except FakeRpcCancelled:
                return None
            return FakeExecResponse(
                success=False, current_state="passive",
                message=f"'{norm}' timed out (current state: PASSIVE)",
            )
        result = self._exec_result()
        if result is not None and not result.success:
            # A refused state switch leaves the robot where it was.
            return result
        self._state = norm
        return result

    def execute(self, *motions, loop=False, show_progress=True):
        """The SDK's generic one-shot sequence. The adapter uses it only for
        v1.3.0's atomic actions, which the robot runs and then returns to walk."""
        self.executed = getattr(self, "executed", []) + list(motions)
        result = self._exec_result()
        if result is None or result.success:
            self._state = "walk"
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
        return self._execute(f"{gait}_velocity_seq", steps=repr(steps))

    def line_walk(self, direction, distance=3.0, show_progress=True):
        self.last_line_walk = {"direction": direction, "distance": distance}
        return self._execute("line_walk", direction=direction, distance=distance)

    def rotate(self, direction="left", angle=90.0, show_progress=True):
        self.last_rotate = {"direction": direction, "angle": angle}
        return self._execute("rotation", direction=direction, angle=angle)

    def circle(self, direction="left", turns=1, show_progress=True):
        self.last_circle = {"direction": direction, "turns": turns}
        return self._execute("rotation", direction=direction, angle=turns * 360.0)

    def balance_pitch(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("pitch", value, duration, mode)
        return self._execute("balance_pitch", value=value, duration=duration, mode=mode)

    def balance_yaw(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("yaw", value, duration, mode)
        return self._execute("balance_yaw", value=value, duration=duration, mode=mode)

    def balance_roll(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("roll", value, duration, mode)
        return self._execute("balance_roll", value=value, duration=duration, mode=mode)

    def balance_height(self, value, duration=2.0, mode="dynamic", show_progress=True):
        self.last_balance_call = ("height", value, duration, mode)
        return self._execute("balance_height", value=value, duration=duration, mode=mode)

    def balance_neutral(self, duration=0.5, show_progress=True):
        self.last_balance_call = ("neutral", 0.0, duration, "dynamic")
        return self._execute("balance_neutral", value=0.0, duration=duration, mode="dynamic")

    def balance_sequence(self, motions, show_progress=True):
        self.last_balance_sequence = motions
        return self._execute("balance_sequence", steps=repr(motions))

    def dynamic_pose(self, duration=2.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, height_m=0.0, show_progress=True):
        self.last_pose_call = ("dynamic", duration, roll_deg, pitch_deg, yaw_deg, height_m)
        return self._execute("dynamic_pose", duration=duration, roll=roll_deg, pitch=pitch_deg, yaw=yaw_deg, height=height_m)

    def static_pose(self, duration=2.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, height_m=0.0, show_progress=True):
        self.last_pose_call = ("static", duration, roll_deg, pitch_deg, yaw_deg, height_m)
        return self._execute("static_pose", duration=duration, roll=roll_deg, pitch=pitch_deg, yaw=yaw_deg, height=height_m)

    def get_motions(self):
        self._before_read()
        names = WHEEL_MOTIONS if self.robot_type == "wheel" else QUAD_MOTIONS
        return FakeMotionsResponse(success=True, motion_ids=list(names))

    def get_state(self) -> FakeStateResponse:
        self._before_read()
        return FakeStateResponse(
            success=True,
            current_state=self._state,
            current_speed_ratio=self._speed_ratio,
            obstacle_avoidance_enabled=self._obstacle_avoidance,
            robot_state=FakeRobotState(pos_body=self._pos, vel_body=self._vel),
        )

    def close(self) -> None:
        # Closing a real channel ends every RPC still open on it (CANCELLED).
        self.closed = True
        hold = self._read_hold
        if hold is not None:
            hold.set()
