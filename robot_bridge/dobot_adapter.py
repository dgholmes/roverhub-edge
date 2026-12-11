from __future__ import annotations

import asyncio
import functools
import logging
import threading
import time
from array import array
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from typing import Callable, Optional

import estop_marks
from clock import utc_now
from config import BridgeConfig
from shared.schemas.low_level_telemetry import ImuState, MotorState
from shared.schemas.telemetry import TelemetrySnapshot

logger = logging.getLogger("robot_bridge.dobot_adapter")

ClientFactory = Callable[[], object]
# (link_up, reason): reason is None when up. Called on the event loop.
LinkListener = Callable[[bool, Optional[str]], None]

# gRPC status codes that mean "the robot did not answer", as opposed to "the
# robot answered no". Names, not grpc.StatusCode members: this module does not
# import grpc, and the fakes raise their own errors carrying the same names.
TRANSPORT_FAILURE_CODES = frozenset({"UNAVAILABLE", "DEADLINE_EXCEEDED"})

# The defaults the bridge's config also uses (config.py, tracker 2-02).
DEFAULT_LINK_FAILURES = 3
DEFAULT_READ_STUCK_S = 6.0
DEFAULT_CONNECT_TIMEOUT_S = 10.0


class RobotLinkDown(RuntimeError):
    """The bridge has no working gRPC link to the robot, and so refuses to
    send it anything -- at once, without the ~3.07 s an unanswered RPC costs.

    Raised by every adapter call that talks to the robot over gRPC while the
    link is down: before the first connect, and between `mark_link_down()` and
    a successful reconnect (robot_link.py). command_sender reads it as the
    robot being unreachable, so a command is refused REJECTED_NO_CONNECTION.
    A RuntimeError, as "connect() must be called first" always was."""

    def __init__(self, reason: str):
        super().__init__(f"robot link down: {reason}")
        self.reason = reason


def is_transport_failure(exc: BaseException) -> bool:
    """True when `exc` says the robot did not answer: a gRPC error whose
    code() is UNAVAILABLE or DEADLINE_EXCEEDED. Read by duck typing, so this
    module needs no grpc import."""
    code = getattr(exc, "code", None)
    if not callable(code):
        return False
    try:
        status = code()
    except Exception:
        return False
    return str(getattr(status, "name", status)) in TRANSPORT_FAILURE_CODES


def _describe(exc: BaseException) -> str:
    """One line for a gRPC error: its code and details, not the repr that
    _InactiveRpcError prints over several."""
    code = getattr(exc, "code", None)
    details = getattr(exc, "details", None)
    if callable(code):
        try:
            name = getattr(code(), "name", code())
            text = details() if callable(details) else ""
            return f"{name}: {text}" if text else str(name)
        except Exception:
            pass
    return f"{type(exc).__name__}: {exc}"


def _in_daemon_thread(fn) -> "asyncio.Future":
    """Run `fn` on a thread of its own and return a future for its result.

    For building the gRPC client, whose constructor asks the robot its state
    with no deadline. Not the default executor: a constructor that never
    returns would hold one of its workers for good, and the telemetry poll,
    heartbeat and every command share them. Not a pool at all: a pool joins
    its threads at exit, and one stuck thread would then hold the bridge's
    shutdown. A daemon thread is simply abandoned."""
    loop = asyncio.get_running_loop()
    future = loop.create_future()

    def _settle(result=None, error=None) -> None:
        if future.done():
            return
        if error is not None:
            future.set_exception(error)
        else:
            future.set_result(result)

    def _run() -> None:
        try:
            result = fn()
        except BaseException as exc:  # noqa: BLE001 -- handed to the awaiting coroutine
            try:
                loop.call_soon_threadsafe(_settle, None, exc)
            except RuntimeError:  # loop closed: nobody is waiting
                pass
            return
        try:
            loop.call_soon_threadsafe(_settle, result)
        except RuntimeError:
            pass

    threading.Thread(target=_run, name="robot-connect", daemon=True).start()
    return future


class SdkExecutionError(RuntimeError):
    """The SDK reported that a motion or mutation did not succeed.

    The SDK signals failure by RETURN VALUE, never by raising: `execute()`
    returns its final `SequenceProgress` with `success=False` and a `message`
    when the robot refuses a motion, and catches `grpc.RpcError` to return
    `None` when the transport fails mid-sequence. The unary setters
    (`set_speed_ratio`, `set_obstacle_avoidance`) likewise return a response
    carrying `success`.

    Discarding those return values -- which this adapter did on every path --
    made a robot-reported failure indistinguishable from success, so
    `command_sender` stamped `execution_completed` on motions that never
    happened. Converting them to an exception is what lets the existing
    `execution_failed` ACK path do its job. See the 2026-08-12 PRD-vs-SDK
    audit, finding F2, and the SDK's own `RobotClient._is_success`.
    """


class _MotionHandle:
    """One discrete motion command in flight: the SDK wrapper call running in a
    worker thread, and every ExecuteSequence stream it has opened.

    Created on the event loop BEFORE the worker thread starts, and registered at
    the same moment, so `cancel_motions()` can reach a motion even in the window
    where the thread has not yet opened its stream -- the interceptor then
    refuses to open one at all.
    """

    __slots__ = ("description", "calls", "cancelled", "cancel_reason")

    def __init__(self, description: str):
        self.description = description
        self.calls: list = []
        self.cancelled = False
        self.cancel_reason: Optional[str] = None


class _MotionTrackingStub:
    """Wraps the SDK client's gRPC stub so the streams a motion opens can be
    cancelled.

    WHY THIS SHAPE. The SDK's motion wrappers (`line_walk`, `rotate`,
    `balance_pitch`, `dynamic_pose`, ...) all end in `execute()`, which opens
    `self.stub.ExecuteSequence(req)` and iterates it to `is_final` without ever
    exposing the call object -- so nothing could cancel them, and E-Stop could
    not stop a running motion (2026-08-12 audit F3).

    `open_velocity_stream` solved that for DRIVE by rebuilding the request
    itself. Doing the same for nine more motions would mean re-implementing the
    SDK's per-motion clamping, yaw sign flip, leading `balance_stand` motion and
    speed-ratio save/restore -- a second copy that silently drifts on the next
    SDK bump. Intercepting the one call they all share instead keeps the SDK's
    own wrapper building the exact request it always has: the only thing that
    changes is that we keep a reference to the call it opened.

    Only streams opened while a `_MotionHandle` is current on THIS thread (see
    `DobotAdapter._run_in_motion_context`) are tracked. Everything else --
    `set_state` (including E-Stop's own transition), `change_mode`, DRIVE's
    `open_velocity_stream`, and every unary RPC via `__getattr__` -- passes
    straight through, untouched.
    """

    def __init__(self, stub, adapter: "DobotAdapter"):
        self._stub = stub
        self._adapter = adapter

    def __getattr__(self, name):
        return getattr(self._stub, name)

    def ExecuteSequence(self, request, *args, **kwargs):  # noqa: N802 - mirrors the stub
        handle = getattr(self._adapter._motion_context, "handle", None)
        if handle is None:
            return self._stub.ExecuteSequence(request, *args, **kwargs)
        # Under the lock so a concurrent cancel_motions() either sees this call
        # (and cancels it) or has already marked the handle (and we never open
        # it). Opening a unary-stream call does not block, so holding a lock
        # across it is cheap.
        with self._adapter._motion_lock:
            if handle.cancelled:
                # Not grpc.RpcError: the SDK's execute() would swallow that into
                # a None return. This must abort the wrapper outright.
                raise SdkExecutionError(
                    f"{handle.description}: cancelled by {handle.cancel_reason} "
                    "before it reached the robot"
                )
            call = self._stub.ExecuteSequence(request, *args, **kwargs)
            handle.calls.append(call)
        return call


# Gait -> the SDK motion that executes a velocity sequence in that gait. These
# are SDK motion-id strings, so they live inside the SDK boundary rather than in
# shared/schemas/robot_capabilities.py, which deals in RoverHub-level gait names
# (`velocity_gaits`). The SDK's own velocity_sequence() builds the same mapping
# internally; open_velocity_stream bypasses that wrapper and so needs it here.
# Keep the keys equal to robot_capabilities' velocity_gaits.
VELOCITY_MOTION_IDS = {
    "walk": "walk_velocity_seq",
    "flying_trot": "flying_trot_velocity_seq",
    "wheel_loco": "wheel_loco_velocity_seq",
}


def velocity_steps_to_string(steps) -> str:
    """`[(vx, vy, vyaw, duration), ...]` -> the SDK's `"vx,vy,vyaw,dur;..."` form.

    Mirrors the SDK's `RobotClient.make_velocity_string`, including its trailing
    `;` -- reimplemented rather than imported because open_velocity_stream builds
    its request without going through the wrapper at all.
    """
    if not steps:
        return ""
    return ";".join(f"{vx},{vy},{vyaw},{dur}" for vx, vy, vyaw, dur in steps) + ";"


# The robot publishes colour JPEGs from two pairs of cameras (low_level.md
# SS"topics", robot_outline.md): camera0 / camera1 are the PRIMARY front / rear
# cameras, camera2 / camera3 the colour outputs of the front / rear DEPTH
# modules. This comment used to call camera2/3 "front/back" outright, which
# hid that the primary cameras were never read (2026-10-26 audit, 4.3).
#
# Which pair VIDEO_SOURCE=dds reads is DDS_CAMERAS (config.py), and the default
# is still the depth pair because of cost. Measured on the Jetson 2026-10-29:
#   primary  camera0+1  ~56 fps each, ~150 KB frames  ->  ~55% of one core
#   depth    camera2+3  ~20 fps each,  ~36 KB frames  ->   ~5% of one core
# (the per-frame copy out of the binding, before stream_manager does anything).
# The primary pair is the sharper picture; a Pi may not keep up with it.
RGB_TOPIC_SETS = {
    "primary": {"front": "rt/camera/camera0/image_compressed", "back": "rt/camera/camera1/image_compressed"},
    "depth": {"front": "rt/camera/camera2/image_compressed", "back": "rt/camera/camera3/image_compressed"},
}
RGB_TOPICS = RGB_TOPIC_SETS["depth"]
DEPTH_TOPICS = {"front": "rt/camera/camera2/image_depth", "back": "rt/camera/camera3/image_depth"}
NUM_LOWER_MOTORS = 16

# Reader QoS for every topic this bridge subscribes to.
#
# All four consumers are latest-value-only -- stream_manager keeps a single-slot
# _FrameBuffer per camera, low_level_reader decimates to lower_state_publish_hz,
# and voice/depth have no consumer at all -- so any sample the reader queues
# behind the newest one is latency and memory that can never be spent. depth 1
# is also what low_level.md section 2.3 asks for ("Real-time sensor data: 1-5",
# "Image data: 1-5, large data, prioritize low latency") and what its FAQ
# prescribes for image packet loss.
#
# Stated explicitly on EVERY subscription, deliberately. Omitting it inherits
# default_reader_qos from the vendored dds_config.yaml, which sets
# history_depth: 10 -- twice that ceiling, on the two highest-volume topics we
# have. That file is vendored and read-only, so the depth cannot be corrected
# there; passing QoS here is the only fix that does not fork the SDK tree.
#
# low_level.md's E1/E4/E5/E6 examples show subscribeCompressedImage and
# subscribeLowerState taking only (topic, callback), which reads as though no
# override were available for them. It is: the binding's own signature is
# `subscribe*(self, topic_name: str, callback: function, qos: dict = {})` on all
# four, verified against dds_middleware_python 0.23.3 on the Jetson (the pin
# has shipped 0.25.11 since 2026-10-16; not re-checked against it).
LATEST_ONLY_READER_QOS = {
    "reliability": "best_effort",
    "history_kind": "keep_last",
    "history_depth": 1,
    "durability": "volatile",
}

# How long a cached DDS reading stays usable after the last rt/lower/state
# message. Generous: the topic publishes at hundreds of Hz, so anything past a
# second or two already means the link is gone rather than merely jittery.
DEFAULT_DDS_STALE_AFTER_S = 5.0

# Stop-class SDK calls get their own threads (2026-11-10 audit, section 5.1).
# Everything else offloads through asyncio.to_thread, i.e. the loop's default
# executor: min(32, cpu_count + 4) workers -- 8 on a 4-core Pi, 10 on a
# 6-core Orin Nano. With a robot that stops answering that pool fills: the
# telemetry poll and heartbeat each hold a worker 3.07 s per get_state(),
# every command holds one for its own state query (nothing serialises
# commands, and the console's DRIVE keepalive alone sends one a second), a
# discrete motion holds one for its whole length, and snapshot / clip / run-
# event HTTP holds one up to its 5-10 s timeout with the cloud down. An
# E-Stop's cancels and its `emergency` queued behind all of that. These calls
# never wait for a default worker: the cancels (cancel_motions, try_set_state's
# timeout, velocity_driver's drive cut) and set_state to STOP_CLASS_STATES.
# Four workers: a cancel is a non-blocking flag flip on a gRPC call, but an
# `emergency` to a robot that does not answer can itself hold one ~3 s, and an
# operator pressing E-Stop repeatedly must not fill this pool too.
STOP_EXECUTOR_WORKERS = 4
_STOP_EXECUTOR = ThreadPoolExecutor(max_workers=STOP_EXECUTOR_WORKERS, thread_name_prefix="robot-stop")

# set_state targets that are a stop, and so go through the stop executor.
# `emergency` is E-Stop's target (command_sender.ESTOP_TARGET_STATE).
STOP_CLASS_STATES = frozenset({"emergency"})


async def run_stop_call(fn, *args, **kwargs):
    """Run a stop-class SDK call on the stop executor, never the default one.
    Public so velocity_driver can cut its drive stream the same way."""
    loop = asyncio.get_running_loop()
    return await loop.run_in_executor(_STOP_EXECUTOR, functools.partial(fn, *args, **kwargs))

# Streaming-mode voice audio, per the vendored low_level.md "Streaming Mode"
# requirements and e7/e8's own constants: 24kHz, 16-bit, mono. 100ms chunks match
# what e7_voice_pub.py streams from a microphone.
VOICE_SAMPLE_RATE_HZ = 24_000
VOICE_SAMPLE_WIDTH_BYTES = 2
VOICE_CHUNK_MS = 100
VOICE_CHUNK_BYTES = int(VOICE_SAMPLE_RATE_HZ * VOICE_CHUNK_MS / 1000) * VOICE_SAMPLE_WIDTH_BYTES
# DDS entity discovery is a network handshake; publishing inside it loses the
# message (low_level.md states this explicitly).
VOICE_DISCOVERY_SETTLE_S = 1.5

# How long the SDK's own named wrapper waits after each state whose wait is not
# the default 2 s (robot_client.py's gongxi(), dance0(), wave(), jump(),
# recovery()). The stream ends when the robot ARRIVES in a gesture state; the
# gesture itself runs during this wait. Waiting only the default made
# `SET_STATE gongxi` ack ~9.5 s before the robot finished, so a program sent its
# next block into a robot mid-gesture (2026-10-26 audit, finding 4.2).
# test_dobot_adapter.py::test_state_settle_table_matches_vendored_sdk parses the
# vendored wrappers and fails if these drift. Mirrored in the frontend's
# commandDeadline.ts, whose ack deadline has to cover the same wait.
#   - dance0: the SDK's default duration. We send no duration, so the robot runs
#     its default routine; this is the wait the SDK's dance0() applies to it.
#   - wave is deliberately absent: it is a HELD gesture. The robot waves until
#     `wave` is sent again (confirmed on rover-pi 2026-10-29, and what the SDK's
#     wave() does: wave, wait, wave again). A LiveOps tap starts it and a second
#     tap stops it, as in Dobot's app, so the command only waits the default.
#   - choreo: v1.3.0's deprecated name for gongxi, still accepted by the robot.
# A newer state command, or an E-Stop, ends the wait early: see _settle.
STATE_SETTLE_S = {
    "gongxi": 11.5,
    "choreo": 11.5,
    "dance0": 126.5,
    "jump": 3.0,
    "recovery": 4.0,
}

# A stand-up chain's settle (set_state(settle_on_report=True): TAKE_CONTROL's
# and the mission executor's warm-up, and a walk's stand-up) ends once the
# robot reports the state it was sent, plus this margin, instead of waiting
# out the whole DEFAULT_STATE_SETTLE_S, which stays the upper bound (operator,
# 2026-12-10: Take control from lying down took 9 s, 4 of them settles). The
# state is read every SETTLE_REPORT_POLL_S. Never for STATE_SETTLE_S or
# ATOMIC_ACTION_SETTLE_S targets: those waits are a gesture's documented
# length, which the robot reporting the state says nothing about.
SETTLE_REPORTED_MARGIN_S = 0.3
SETTLE_REPORT_POLL_S = 0.1

# The SDK's ATOMIC_ACTION_POST_SLEEP_SECONDS: each v1.3.0 choreography move's
# length plus ~1 s. These are not FSM states -- set_target_state() rejects them
# -- so they are sent as a one-step sequence, the way the SDK's atomic_action()
# does, and the robot walks again by itself when the move ends. They arrive as
# SET_STATE targets because that is what the gesture menu sends.
ATOMIC_ACTION_SETTLE_S = {
    "twirl_jump": 2.0,
    "diag_step": 7.0,
    "hop_step": 4.0,
    "groove": 9.0,
    "bounce": 7.0,
    "body_wave": 9.0,
    "hip_circle": 9.0,
    "head_circle": 9.0,
}


def real_client_factory(config: BridgeConfig):
    """Constructs a real dobot_quad.RobotClient. The only place in
    robot_bridge/ that references the dobot_quad package by name -- see
    Global Constraints (SDK import boundary)."""
    from dobot_quad import RobotClient

    return RobotClient(config.robot_ip)


def dds_middleware_arg(config):
    """The argument to hand PyDDSMiddleware.

    The constructor is overloaded: a str is a YAML config path, an int is a bare
    domain id. Prefer the config path -- see BridgeConfig.dds_config_path for
    why the bare domain id silently delivers no samples.
    """
    return config.dds_config_path or config.dds_domain_id


def real_dds_middleware_factory(config):
    """Constructs a real dds_middleware_python.PyDDSMiddleware.

    Only reachable in production -- dds_middleware_python installs only on
    Linux/aarch64 or Linux/x86_64 from the vendored .whl, so this path is
    exercised on hardware, never by the fake in tests/fake_dds_middleware.py.
    """
    import dds_middleware_python as dds

    return dds.PyDDSMiddleware(dds_middleware_arg(config))


class _RealDdsMessages:
    """Lazily imports dds_middleware_python's message constructors -- only
    reachable in production."""

    @staticmethod
    def led_control():
        import dds_middleware_python as dds
        return dds.LEDControl()

    @staticmethod
    def leds_cmd():
        import dds_middleware_python as dds
        return dds.LedsCmd()

    @staticmethod
    def header():
        import dds_middleware_python as dds
        return dds.Header()

    @staticmethod
    def time():
        import dds_middleware_python as dds
        return dds.Time()

    @staticmethod
    def voice_cmd():
        import dds_middleware_python as dds
        return dds.VoiceCmd()

    @staticmethod
    def voice_priority_normal():
        """The real dds.VoicePriority.kNormal enum value (e7_voice_pub.py's
        usage for ordinary, non-urgent audio) -- exposed as its own factory
        method since the fake has no equivalent enum to construct against."""
        import dds_middleware_python as dds
        return dds.VoicePriority.kNormal


class DobotAdapter:
    """Sole SDK import boundary at runtime -- covers both the high-level
    gRPC client and the low-level DDS middleware (LED/voice)."""

    # Matches the vendored SDK's DEFAULT_STATE_POST_SLEEP_SECONDS. See
    # set_state() for why we have to apply it ourselves.
    DEFAULT_STATE_SETTLE_S = 2.0

    def __init__(
        self,
        client_factory: ClientFactory,
        dds_middleware_factory=None,
        dds_messages=_RealDdsMessages,
        state_settle_s: float = DEFAULT_STATE_SETTLE_S,
        sleep=asyncio.sleep,
        dds_stale_after_s: float = DEFAULT_DDS_STALE_AFTER_S,
        monotonic=time.monotonic,
        link_failures: int = DEFAULT_LINK_FAILURES,
        read_stuck_s: float = DEFAULT_READ_STUCK_S,
        connect_timeout_s: float = DEFAULT_CONNECT_TIMEOUT_S,
    ):
        self._state_settle_s = state_settle_s
        # The stairs guard (stairs_controller.StairsController.state_refusal,
        # 2026-12-10): while the robot is on a flight of stairs only `walk` and
        # `balance_stand` may be sent -- no automatic `ready` / `passive` /
        # `emergency` (idle power-down, cloud loss, a run's lie-down) may reach
        # a robot standing mid-stairs. Returns the refusal, or None. None here:
        # nothing is guarded.
        self.state_guard = None
        # Injected so tests exercise the real ordering without actually waiting.
        self._sleep = sleep
        self._dds_stale_after_s = dds_stale_after_s
        # monotonic, never wall clock: this measures an elapsed interval, and an
        # NTP step on an edge device that has just acquired the network would
        # otherwise age a perfectly fresh reading out (or hide a stale one).
        self._monotonic = monotonic
        self._client_factory = client_factory
        self._dds_middleware_factory = dds_middleware_factory
        self._dds_messages = dds_messages
        self._client = None
        self._robot_type: Optional[str] = None
        self._dds_middleware = None
        self._led_writer_created = False
        self._voice_writer_created = False
        # Monotonic id of the current playback. stop_speaking() bumps it, and
        # speak_pcm abandons its loop as soon as it sees its own id is stale.
        #
        # A counter rather than a boolean flag: a bare flag set by a stop that
        # arrives just after playback ended would still be set when the *next*
        # SPEAK starts, silently killing it. Comparing generations means a stop
        # can only ever cancel the playback that was running when it arrived.
        self._speak_generation = 0
        # Volume of the playback in progress, 0.0-1.0. Read per chunk, so
        # set_speak_volume() reaches a clip that is already playing.
        self._speak_volume = 1.0
        # How many speak_pcm calls are streaming right now (door prompts,
        # 0.0.43): `speaking` is the arbiter's "is anything playing" -- the
        # generation above only says something has ever played.
        self._speaking = 0
        # Set by subscribe_lower_state()'s callback once a real DDS BMS
        # reading has arrived -- None until then (no DDS connection yet, or
        # low-level not wired up on this host).
        self._latest_dds_battery_level: Optional[int] = None
        # The robot's last get_motions() answer. state_machine.is_active_motion
        # honours it so a gesture new firmware adds reads as a motion, not FAULT.
        # Kept on refresh failure: the robot's repertoire does not shrink because
        # one RPC timed out.
        self._reported_motions: frozenset[str] = frozenset()
        # When that reading arrived, so it can be aged out. Without this the
        # value latched forever: a DDS link that went silent kept serving its
        # last battery level and kept reporting dds_connected, indefinitely.
        # That is precisely the failure systemd cannot catch, because the
        # process never dies -- see the supervisor row in CLAUDE.md.
        self._latest_dds_battery_at: Optional[float] = None
        # Discrete motions currently in flight, so E-Stop / release-control can
        # cancel them. See _run_motion and cancel_motions.
        self._motion_lock = threading.Lock()
        self._active_motions: set = set()
        # Which _MotionHandle (if any) the current worker thread is running;
        # read by _MotionTrackingStub.
        self._motion_context = threading.local()
        # Bumped by every cancel_motions(). A caller that captured it before an
        # await can tell whether a stop request landed in between -- see
        # command_sender's dispatch check.
        self._motion_epoch = 0
        # One event per gesture wait in progress (see _settle). Setting them ends
        # those waits early.
        self._settle_wakes: set = set()
        # The robot link (tracker 2-02): see mark_link_down / reconnect and
        # robot_link.py. Down until the first connect succeeds.
        self._link_up = False
        self._link_down_reason = "not connected yet"
        self._link_down_at: Optional[float] = None
        self._link_listeners: list[LinkListener] = []
        self._link_failures = link_failures
        self._read_stuck_s = read_stuck_s
        self._connect_timeout_s = connect_timeout_s
        # Transport failures in a row from reads (get_state and friends), and
        # the last one's text; reset by any read the robot answers.
        self._read_failures = 0
        self._last_read_error: Optional[str] = None
        # Reads waiting on the robot right now: token -> monotonic start.
        self._reads_in_flight: dict = {}
        # One client build at a time (reconnect). A build that outlives its
        # timeout is kept, and the next try waits on it rather than starting
        # a second thread.
        self._connect_lock = asyncio.Lock()
        self._connect_future: Optional[asyncio.Future] = None
        self._last_connect_error: Optional[str] = None
        # Set by robot_link.py between tries ("next try in 4s").
        self.link_retry_note: Optional[str] = None


    async def _call(self, fn, *args, **kwargs):
        """Run a blocking dobot_quad call off the event loop.

        Every method on the SDK's RobotClient is synchronous gRPC -- unary calls
        for state, and a streamed ExecuteSequence for motions that blocks until
        the robot reports the sequence finished. Awaiting them inline froze the
        whole bridge whenever the robot stopped answering.

        Measured on real hardware: get_state() returns in ~0ms when the robot
        answers and blocks 3.07s when it does not (UNAVAILABLE by timeout, as
        opposed to an instant connection-refused). telemetry_reader polls at
        10Hz, so an unreachable robot held the loop ~97% of the time. Commands
        arrive on paho's thread and are queued with run_coroutine_threadsafe, so
        they simply never got scheduled -- every command sat at "Sending..."
        indefinitely while telemetry and heartbeat kept publishing and the
        bridge still reported itself online.

        Each caller (telemetry_reader, heartbeat, command_sender) already
        serialises its own calls by awaiting them, so offloading lets those three
        overlap each other without any one of them issuing concurrent RPCs. gRPC
        channels are thread-safe, so sharing one across the pool is fine.
        """
        return await asyncio.to_thread(fn, *args, **kwargs)

    async def _call_checked(self, description: str, fn, *args, **kwargs):
        """`_call`, plus the success check the SDK requires of every caller.

        Use for anything that commands the robot -- except a MOTION an E-Stop
        must be able to interrupt, which goes through `_run_motion` instead.
        State switches stay here deliberately: E-Stop's own `emergency`
        transition is one, and must never be cancelled by a later stop. Reads (`get_state`,
        `get_motions`, `get_current_state_name`) go through plain `_call` --
        they raise on transport failure rather than returning a success flag.
        """
        result = await self._call(fn, *args, **kwargs)
        self._require_success(description, result)
        return result

    async def _stop_call_checked(self, description: str, fn, *args, **kwargs):
        """`_call_checked` on the stop executor (see STOP_EXECUTOR_WORKERS)."""
        result = await run_stop_call(fn, *args, **kwargs)
        self._require_success(description, result)
        return result

    async def _run_motion(self, description: str, fn, *args, **kwargs):
        """`_call_checked` for a motion that E-Stop must be able to interrupt.

        Runs the SDK wrapper exactly as `_call_checked` would, but registered as
        an in-flight motion so `cancel_motions()` can cancel the ExecuteSequence
        stream it opens. A cancelled stream makes the SDK's `execute()` return
        None, which `_require_success` already treats as failure; this adds the
        reason, so the operator sees "cancelled by E-Stop" rather than a bare
        transport error.
        """
        self._require_connected()
        handle = _MotionHandle(description)
        with self._motion_lock:
            self._active_motions.add(handle)
        cancelled_message = (
            lambda: f"{description}: cancelled by {handle.cancel_reason} before the robot "
            "reported completion"
        )
        try:
            result = await self._call(self._run_in_motion_context, handle, fn, *args, **kwargs)
        except SdkExecutionError:
            raise
        except Exception as exc:
            # The real execute() swallows grpc.RpcError(CANCELLED) into None, but
            # anything else a cancelled stream raises is still a cancellation,
            # not a mysterious fault -- say so.
            if handle.cancelled:
                raise SdkExecutionError(cancelled_message()) from exc
            raise
        finally:
            with self._motion_lock:
                self._active_motions.discard(handle)
        if handle.cancelled and (result is None or not getattr(result, "success", False)):
            raise SdkExecutionError(cancelled_message())
        self._require_success(description, result)
        return result

    def _run_in_motion_context(self, handle: _MotionHandle, fn, *args, **kwargs):
        """Worker-thread body: mark this thread as running `handle`, so the
        streams the SDK wrapper opens are attributed to it."""
        self._motion_context.handle = handle
        try:
            return fn(*args, **kwargs)
        finally:
            # Executor threads are reused; never leak a handle into the next job.
            self._motion_context.handle = None

    @property
    def motion_epoch(self) -> int:
        return self._motion_epoch

    @property
    def motions_in_flight(self) -> int:
        with self._motion_lock:
            return len(self._active_motions)

    async def cancel_motions(self, reason: str) -> int:
        """Cancel every discrete motion in flight. Returns how many there were.

        Does NOT touch DRIVE's held velocity sequence -- velocity_driver owns
        that handle and cuts it with its own stop(). Callers stopping the robot
        need both; see command_sender.stop_all_motion.

        Cancelling the raw gRPC call is what stops the robot: measured on
        hardware for velocity sequences (velocity_continuity_experiment.py
        experiment E). For line_walk / rotation / balance / pose motions it is
        the same RPC and the same cancel, but the robot-side behaviour is NOT
        yet measured -- see the F3 hardware test.
        """
        with self._motion_lock:
            self._motion_epoch += 1
            handles = list(self._active_motions)
            calls = []
            for handle in handles:
                if not handle.cancelled:
                    handle.cancelled = True
                    handle.cancel_reason = reason
                calls.extend(handle.calls)
        # A gesture runs on the robot after its stream has ended, so there is no
        # call to cancel for it -- but its command must stop claiming to run.
        self._wake_settles()
        for call in calls:
            try:
                # Non-blocking on a gRPC call object; offloaded for consistency
                # with every other SDK touch (CLAUDE.md), as velocity_driver does
                # -- on the stop executor, so a full default pool cannot hold
                # back the cancel that frees it.
                await run_stop_call(call.cancel)
            except Exception:  # cancelling an already-finished call must never propagate
                pass
        return len(handles)

    @staticmethod
    def _require_success(description: str, result) -> None:
        """Mirrors the SDK's own `RobotClient._is_success`, which treats both a
        `None` return and `success=False` as failure."""
        if result is None:
            raise SdkExecutionError(
                f"{description}: the SDK returned no result -- it swallowed a "
                "transport error or the sequence was cancelled"
            )
        if not getattr(result, "success", False):
            message = getattr(result, "message", "") or "no reason given"
            raise SdkExecutionError(f"{description}: {message}")

    async def connect(self) -> None:
        """Build the gRPC client and bring the link up. Raises what building
        it raised (the real RobotClient's constructor asks the robot its state,
        so an unreachable robot raises UNAVAILABLE after ~3 s), or RobotLinkDown
        when it has not answered within connect_timeout_s. On failure the link
        stays down, with the failure as its reason; `reconnect()` tries again."""
        try:
            await self._connect_once(self._connect_timeout_s)
        except Exception as exc:
            self._last_connect_error = _describe(exc)
            raise

    async def reconnect(self, timeout_s: Optional[float] = None) -> bool:
        """One try at bringing a down link back up: a FRESH client, so a fresh
        gRPC channel and TCP connection, never the old one. True if the robot
        answered and the link is up (also when it already was). Never raises.

        Nothing is resumed: the link comes back with no motion in flight (every
        tracked one was cancelled when it went down), and the robot's state is
        whatever the next read says it is."""
        try:
            await self._connect_once(self._connect_timeout_s if timeout_s is None else timeout_s)
        except Exception as exc:
            self._last_connect_error = _describe(exc)
            return False
        return True

    async def _connect_once(self, timeout_s: float) -> None:
        async with self._connect_lock:
            if self._link_up:
                return
            future = self._connect_future
            if future is None or future.done():
                future = self._connect_future = _in_daemon_thread(self._build_client)
            try:
                client, robot_type = await asyncio.wait_for(asyncio.shield(future), timeout_s)
            except asyncio.TimeoutError:
                # The build is still running; the next try waits on it.
                raise RobotLinkDown(f"no answer from the robot within {timeout_s:g}s") from None
            except asyncio.CancelledError:
                raise
            except BaseException:
                self._connect_future = None
                raise
            self._connect_future = None
            try:
                self._prepare_client(client)
            except BaseException:
                self._close_client_in_background(client)
                raise
            self._bring_link_up(client, robot_type)

    def _build_client(self) -> tuple:
        """The robot-connect thread's work: build the client (which asks the
        robot its state) and read the robot type. Both talk to the robot, and
        neither may hold a default-executor worker: E-Stop's own reconnect try
        has to work with that pool full (STOP_EXECUTOR_WORKERS). Robot type is
        read on every connect: it is physical, but a bridge that started with
        the robot unreachable has never learned it."""
        client = self._client_factory()
        try:
            robot_type = "wheel" if client.is_quad_wheel() else "quad"
        except BaseException:
            try:
                client.close()
            except Exception:
                pass
            raise
        return client, robot_type

    def _prepare_client(self, client) -> None:
        # NOT offloaded via _call, deliberately. enable_safety_ready() installs a
        # SIGINT handler (robot_client.py: signal.signal(signal.SIGINT, ...)) so
        # Ctrl+C lies the robot down before exit, and CPython only permits
        # signal.signal() on the main thread -- calling it in a worker raises
        # "ValueError: signal only works in main thread of the main interpreter"
        # and the bridge dies at startup. It performs no network I/O either, so
        # there is nothing to offload. The event loop runs on the main thread,
        # so this holds on every reconnect too; each one re-installs the handler
        # for the new client (the old client's atexit hook stays registered but
        # does nothing unless its own handler fired).
        client.enable_safety_ready()
        # Route the client's own ExecuteSequence calls through the tracker so
        # discrete motions become cancellable. See _MotionTrackingStub.
        # (Guarded only for minimal test doubles that model no stub at all; the
        # real RobotClient always has one, created in its __init__.)
        stub = getattr(client, "stub", None)
        if stub is not None and not isinstance(stub, _MotionTrackingStub):
            client.stub = _MotionTrackingStub(stub, self)

    def _bring_link_up(self, client, robot_type: str) -> None:
        old = self._client
        self._client = client
        self._robot_type = robot_type
        self._read_failures = 0
        self._last_read_error = None
        self._reads_in_flight.clear()
        self._last_connect_error = None
        self.link_retry_note = None
        down_for = None if self._link_down_at is None else self._monotonic() - self._link_down_at
        self._link_up = True
        self._link_down_reason = ""
        self._link_down_at = None
        if down_for is None:
            logger.info("robot link up (%s)", robot_type)
        else:
            logger.warning("robot link up again after %.0fs down (%s); nothing resumed", down_for, robot_type)
        if old is not None and old is not client:
            self._close_client_in_background(old)
        self._notify_link(True, None)

    async def mark_link_down(self, reason: str) -> bool:
        """Mark the link down: from this moment every gRPC call but E-Stop's
        is refused RobotLinkDown, without asking the robot. Then every tracked
        motion in flight is cancelled and the old client closed -- which ends
        every RPC still open on its channel, so a read stuck on a dead
        connection gives its worker thread back. Returns False if the link was
        already down. Nothing is remembered to replay later."""
        if not self._link_up:
            return False
        self._link_up = False
        self._link_down_reason = reason
        self._link_down_at = self._monotonic()
        old = self._client
        self._client = None
        self._read_failures = 0
        self._reads_in_flight.clear()
        logger.warning("robot link down: %s -- refusing commands, reconnecting", reason)
        self._notify_link(False, reason)
        cancelled = await self.cancel_motions(f"robot link down ({reason})")
        if cancelled:
            logger.warning("robot link down: cancelled %d motion(s) in flight", cancelled)
        if old is not None:
            self._close_client_in_background(old)
        return True

    @property
    def link_up(self) -> bool:
        return self._link_up

    @property
    def link_down_reason(self) -> Optional[str]:
        """Why the link is down, with the last reconnect failure and when the
        next try is; None while it is up."""
        if self._link_up:
            return None
        parts = [self._link_down_reason]
        if self._last_connect_error:
            parts.append(f"last try: {self._last_connect_error}")
        if self.link_retry_note:
            parts.append(self.link_retry_note)
        return "; ".join(parts)

    @property
    def robot_type(self) -> Optional[str]:
        """"quad" / "wheel" once any connect has succeeded -- kept while the
        link is down, since it is the hardware -- else None."""
        return self._robot_type

    def add_link_listener(self, listener: LinkListener) -> None:
        self._link_listeners.append(listener)

    def _notify_link(self, up: bool, reason: Optional[str]) -> None:
        for listener in list(self._link_listeners):
            try:
                listener(up, reason)
            except Exception:
                logger.exception("robot link listener failed")

    def link_problem(self) -> Optional[str]:
        """Why the link should be marked down now, or None. robot_link.py asks
        every tick; the failure count is also acted on by the read that
        reaches it. A read that never returns is the case only this catches:
        nothing ever fails, the poll and the heartbeat simply stop."""
        if not self._link_up:
            return None
        if self._read_failures >= self._link_failures:
            return f"{self._read_failures} reads in a row failed ({self._last_read_error})"
        if self._reads_in_flight:
            age = self._monotonic() - min(self._reads_in_flight.values())
            if age > self._read_stuck_s:
                return f"a read has had no answer for {age:.1f}s"
        return None

    def _close_client_in_background(self, client) -> None:
        """close() ends the channel and every RPC open on it. On its own daemon
        thread: nothing waits for it, and nothing may hold the loop."""
        def _close() -> None:
            try:
                client.close()
            except Exception:
                logger.warning("closing the old robot client failed", exc_info=True)
        threading.Thread(target=_close, name="robot-close", daemon=True).start()

    async def _read(self, method: str, *args):
        """A read (get_state and friends) on the current client, counted for
        the link's health: a transport failure (UNAVAILABLE, DEADLINE_EXCEEDED)
        counts toward robot_link_failures, any answer resets the count, and a
        read waiting longer than robot_read_stuck_s is caught by link_problem().
        A read finishing on a client that has since been replaced counts for
        nothing."""
        self._require_connected()
        client = self._client
        token = object()
        self._reads_in_flight[token] = self._monotonic()
        try:
            result = await self._call(getattr(client, method), *args)
        except Exception as exc:
            if client is self._client and is_transport_failure(exc):
                self._read_failures += 1
                self._last_read_error = _describe(exc)
                if self._read_failures >= self._link_failures:
                    await self.mark_link_down(self.link_problem() or self._last_read_error)
            raise
        finally:
            self._reads_in_flight.pop(token, None)
        if client is self._client:
            self._read_failures = 0
        return result

    async def disconnect(self) -> None:
        if self._client is not None:
            self._client.close()
        self._client = None
        self._robot_type = None
        self._link_up = False
        self._link_down_reason = "disconnected"

    @property
    def dds_connected(self) -> bool:
        """True while rt/lower/state messages are still arriving via
        subscribe_lower_state() -- the vendored SDK has no separate DDS
        connection-status API, so "we received data recently" is the best
        available signal. False on gRPC-only hosts (low_level_enabled off),
        before the first message on a low-level-enabled host, and again once
        the last message is older than dds_stale_after_s.

        Recoverable in both directions: a link that comes back flips this
        straight to True on its next message, with no bridge restart."""
        return self._fresh_dds_battery_level() is not None

    def _fresh_dds_battery_level(self) -> Optional[int]:
        """The cached BMS reading, or None if nothing has arrived yet or the
        last one has aged out. Nothing may read the cached value directly --
        a stale battery reading is worse than no reading, because every
        consumer treats it as current: the UI renders it, and safety_manager
        gates commands on it."""
        if self._latest_dds_battery_at is None:
            return None
        if self._monotonic() - self._latest_dds_battery_at > self._dds_stale_after_s:
            return None
        return self._latest_dds_battery_level

    async def get_sdk_state(self) -> str:
        return (await self._read("get_current_state_name")).lower()

    async def get_robot_config(self) -> str:
        """The robot type. Known since the first connect, and kept while the
        link is down: it is the hardware."""
        if self._robot_type is None:
            self._require_connected()
        return self._robot_type

    async def set_state(self, target: str, *, settle_on_report: bool = False) -> None:
        """Switch FSM state, then wait for the robot to settle.

        `settle_on_report`: the stand-up chains' faster settle -- done once the
        robot reports `target` plus SETTLE_REPORTED_MARGIN_S, the full settle
        at most (see that constant). Off by default: every other caller keeps
        the SDK's fixed wait.

        The SDK's own state helpers (`ready()`, `wheel_loco()`,
        `balance_stand()`, ...) all route through `_set_state_with_delay(...,
        DEFAULT_STATE_POST_SLEEP_SECONDS)` and sleep 2s after a successful
        switch -- longer for gestures, see STATE_SETTLE_S. We call
        `set_target_state()` directly, which skips that.

        `execute()` does block until the server reports the sequence complete,
        so commands were never stacking -- but "state reached" is not "robot
        physically settled", and the vendor clearly budgets time for the
        difference. Without it a chained transition (TAKE_CONTROL's
        `ready` -> `wheel_loco`) commands the second switch the instant the
        first reports done, while the robot is still moving into it.

        `show_progress=False` because the SDK otherwise prints "Running...
        (Ctrl+C to stop)" plus a per-motion progress line to stdout -- which in
        a long-running daemon goes straight into the bridge log on every single
        state change.

        E-Stop's `emergency` is still attempted while the link is down: it
        first makes one reconnect try of its own, now rather than at the next
        backoff, and goes out if the robot answers. If it does not, this raises
        RobotLinkDown saying the robot did not get it; the bridge's latch, the
        cancels and the drive stop have happened by then regardless.
        """
        self._check_state_guard(target)
        if target in STOP_CLASS_STATES and not self._link_up:
            # Bounded as a whole: a supervisor try already in progress holds
            # the connect lock, and this must not wait out that try and then
            # one of its own.
            try:
                await asyncio.wait_for(self.reconnect(), self._connect_timeout_s)
            except asyncio.TimeoutError:
                pass
            if not self._link_up:
                raise RobotLinkDown(
                    f"{self.link_down_reason} -- `{target}` was NOT delivered to the robot "
                    "(the bridge's E-Stop latch is set)"
                )
        self._require_connected()
        # The robot is being told to do something else, so whatever gesture an
        # earlier command was waiting out is over -- tapping a held gesture
        # again to stop it is the common case.
        self._wake_settles()
        if target in ATOMIC_ACTION_SETTLE_S:
            await self._call_checked(
                f"atomic_action({target})", self._client.execute, target, show_progress=False,
            )
        else:
            # E-Stop's `emergency` never queues behind the default executor.
            stop_class = target in STOP_CLASS_STATES
            checked = self._stop_call_checked if stop_class else self._call_checked
            if stop_class:
                # On CLOCK_MONOTONIC, for scripts/estop_stop_time.py (estop_marks.py).
                estop_marks.mark(logger, estop_marks.SDK_EMERGENCY_SENT)
            try:
                await checked(
                    f"set_state({target})", self._client.set_target_state, target, show_progress=False,
                )
            except BaseException:
                if stop_class:
                    estop_marks.mark(logger, estop_marks.SDK_EMERGENCY_FAILED)
                raise
            if stop_class:
                estop_marks.mark(logger, estop_marks.SDK_EMERGENCY_RETURNED)
        await self._settle(target, settle_on_report=settle_on_report)

    def state_settle_s(self, target: str) -> float:
        """Seconds to wait after reaching `target`: STATE_SETTLE_S for gesture
        and recovery states, the default otherwise. 0 when settling is disabled
        (state_settle_s=0, as the tests construct it)."""
        if self._state_settle_s <= 0:
            return 0.0
        if target in ATOMIC_ACTION_SETTLE_S:
            return ATOMIC_ACTION_SETTLE_S[target]
        return STATE_SETTLE_S.get(target, self._state_settle_s)

    def _wake_settles(self) -> None:
        for wake in list(self._settle_wakes):
            wake.set()

    async def _settle(self, target: str, settle_on_report: bool = False) -> None:
        """Wait out `target`'s settle time, or until something ends it sooner.

        A gesture runs on the robot after its stream reports done, so this wait
        is the only thing that knows it is still going. It ends early when
        another state command is sent (the robot has moved on, and the command
        completes) or when cancel_motions() runs (an E-Stop or release: the
        command fails, since the gesture did not finish). With
        `settle_on_report`, for a target with no documented length, it also
        ends once the robot reports `target` (_reported).
        """
        settle_s = self.state_settle_s(target)
        if settle_s <= 0:
            return
        epoch = self._motion_epoch
        wake = asyncio.Event()
        self._settle_wakes.add(wake)
        sleeper = asyncio.ensure_future(self._sleep(settle_s))
        woken = asyncio.ensure_future(wake.wait())
        waits = {sleeper, woken}
        if settle_on_report and target not in STATE_SETTLE_S and target not in ATOMIC_ACTION_SETTLE_S:
            waits.add(asyncio.ensure_future(self._reported(target)))
        try:
            await asyncio.wait(waits, return_when=asyncio.FIRST_COMPLETED)
        finally:
            self._settle_wakes.discard(wake)
            for task in waits:
                task.cancel()
        if self._motion_epoch != epoch:
            raise SdkExecutionError(f"{target} interrupted by a stop request")

    def _check_state_guard(self, target: str) -> None:
        guard = self.state_guard
        if guard is None:
            return
        refusal = guard(target)
        if refusal:
            raise SdkExecutionError(refusal)

    async def _reported(self, target: str) -> None:
        """Returns SETTLE_REPORTED_MARGIN_S after the robot first reports
        `target`, read every SETTLE_REPORT_POLL_S off the event loop (_read).
        A read that fails is tried again; never returning leaves the settle's
        own bound to end the wait."""
        while True:
            try:
                state = await self.get_sdk_state()
            except Exception:  # noqa: BLE001 -- the settle's bound still ends the wait
                state = None
            if state == target:
                await self._sleep(SETTLE_REPORTED_MARGIN_S)
                return
            await self._sleep(SETTLE_REPORT_POLL_S)

    async def try_set_state(self, target: str, timeout_s: float) -> bool:
        """`set_state` that gives up after `timeout_s`, cancelling its stream.

        For a transition the robot may never make. Leaving `passive` is the case
        in point: the SDK's own recovery chain is `passive -> ready ->
        balance_stand` (v1.2.0 and v1.3.0 alike -- its tests say stand_up was
        "replaced by emergency + ready"), but on the firmware our robots run
        since 2026-10-16 the robot accepts `ready` from `passive` and never
        reaches it. A plain `set_state` then holds its worker thread until the
        robot gives up, and a stream left open like that could still complete
        later -- after someone has stood the robot up with the remote.

        So the call runs as a tracked motion (an E-Stop cancels it too), and on
        timeout its ExecuteSequence stream is cancelled rather than abandoned.
        Returns False on timeout; raises SdkExecutionError if the robot refuses.
        """
        self._check_state_guard(target)
        self._require_connected()
        description = f"set_state({target})"
        task = asyncio.ensure_future(self._run_motion(
            description, self._client.set_target_state, target, show_progress=False,
        ))
        done, _ = await asyncio.wait({task}, timeout=timeout_s)
        if not done:
            with self._motion_lock:
                handles = [h for h in self._active_motions if h.description == description]
                calls = [c for h in handles for c in h.calls]
                for h in handles:
                    h.cancelled = True
                    h.cancel_reason = f"no response within {timeout_s:g}s"
            for call in calls:
                try:
                    await run_stop_call(call.cancel)
                except Exception:
                    pass
            try:
                await task
            except Exception:
                pass
            return False
        task.result()
        await self._settle(target)
        return True

    async def enable_obstacle_avoidance(self, enabled: bool) -> None:
        self._require_connected()
        await self._call_checked(
            f"enable_obstacle_avoidance({enabled})", self._client.set_obstacle_avoidance, enabled,
        )

    async def change_mode(self) -> None:
        self._require_connected()
        # Deliberately does NOT refresh self._robot_type. change_mode()
        # switches gait on quad (walk <-> flying_trot) and leg configuration on
        # wheel (parallel <-> X); it cannot change the robot's type. Robot type
        # is physical hardware -- the SDK exposes get_robot_type() and no setter
        # RPC, as FootTypeSection.tsx already documents. The previous re-read
        # implied a type flip no SDK call can perform.
        await self._call_checked("change_mode", self._client.change_mode, show_progress=False)

    async def set_speed_ratio(self, ratio: int) -> None:
        self._require_connected()
        await self._call_checked(f"set_speed_ratio({ratio})", self._client.set_speed_ratio, ratio)

    async def send_velocity_sequence(self, steps, gait: str, speed_ratio: int) -> None:
        self._require_connected()
        await self._run_motion(
            f"velocity_sequence(gait={gait})", self._client.velocity_sequence, steps,
            gait=gait, speed_ratio=speed_ratio, stand_down_after=False, show_progress=False,
        )

    async def open_velocity_stream(self, steps, gait: str):
        """Start a velocity sequence and return a handle that can be CANCELLED.

        `send_velocity_sequence` above cannot serve continuous manual control:
        the SDK's `velocity_sequence()` blocks until the whole sequence finishes
        and never exposes the call object, so a long sequence held for smooth
        driving could not be preempted -- neither by the operator changing
        direction nor by E-Stop. Offloading it to a thread does not help; the
        thread is committed either way.

        So this drives `stub.ExecuteSequence` directly. That is a deliberate
        exception to using the wrapper, and it stays inside this file because
        this is the one SDK import boundary (CLAUDE.md). The returned object is
        the raw gRPC streaming call: `.cancel()` on it stops the robot, measured
        on real hardware (velocity_continuity_experiment.py experiment E).

        Returns the call handle rather than awaiting completion -- the caller
        (velocity_driver.py) decides when to cancel or replace it.
        """
        self._require_connected()
        motion_id = VELOCITY_MOTION_IDS.get(gait)
        if motion_id is None:
            raise SdkExecutionError(
                f"open_velocity_stream: no velocity motion for gait {gait!r} "
                f"(known: {sorted(VELOCITY_MOTION_IDS)})"
            )
        vel_string = velocity_steps_to_string(steps)

        def _start():
            from dobot_quad.proto import grpc_service_pb2 as pb

            sequence = pb.MotionSequence(sequence_id="drive")
            motion = sequence.motions.add(motion_id=motion_id)
            motion.parameters.add(key="velocity_sequence", string_value=vel_string)
            call = self._client.stub.ExecuteSequence(
                pb.ExecuteSequenceRequest(sequence=sequence, immediate_start=True)
            )
            # The progress stream must be consumed or gRPC applies flow control
            # and the call never settles. Nothing needs the values.
            def _drain():
                try:
                    for _ in call:
                        pass
                except Exception:
                    pass

            threading.Thread(target=_drain, daemon=True).start()
            return call

        return await self._call(_start)

    async def line_walk(self, direction: str, distance: float) -> None:
        self._require_connected()
        await self._run_motion(
            f"line_walk({direction}, {distance}m)", self._client.line_walk, direction, distance,
            show_progress=False,
        )

    async def rotate(self, direction: str, angle: float) -> None:
        self._require_connected()
        await self._run_motion(
            f"rotate({direction}, {angle}deg)", self._client.rotate, direction, angle,
            show_progress=False,
        )

    async def circle(self, direction: str, turns: int) -> None:
        self._require_connected()
        await self._run_motion(
            f"circle({direction}, {turns})", self._client.circle, direction, turns,
            show_progress=False,
        )

    async def balance_axis(self, axis: str, value: float, duration: float, mode: str) -> None:
        self._require_connected()
        method = getattr(self._client, f"balance_{axis}")
        await self._run_motion(
            f"balance_{axis}({value})", method, value, duration=duration, mode=mode,
            show_progress=False,
        )

    async def balance_neutral(self) -> None:
        self._require_connected()
        await self._run_motion(
            "balance_neutral", self._client.balance_neutral, show_progress=False,
        )

    async def balance_sequence(self, steps) -> None:
        self._require_connected()
        await self._run_motion(
            "balance_sequence", self._client.balance_sequence, steps, show_progress=False,
        )

    async def dynamic_pose(self, duration: float, roll_deg: float, pitch_deg: float, yaw_deg: float, height_m: float) -> None:
        self._require_connected()
        await self._run_motion(
            "dynamic_pose", self._client.dynamic_pose, duration, roll_deg=roll_deg,
            pitch_deg=pitch_deg, yaw_deg=yaw_deg, height_m=height_m, show_progress=False,
        )

    async def static_pose(self, duration: float, roll_deg: float, pitch_deg: float, yaw_deg: float, height_m: float) -> None:
        self._require_connected()
        await self._run_motion(
            "static_pose", self._client.static_pose, duration, roll_deg=roll_deg,
            pitch_deg=pitch_deg, yaw_deg=yaw_deg, height_m=height_m, show_progress=False,
        )

    async def get_motions(self) -> list:
        response = await self._read("get_motions")
        motions = getattr(response, "motions", None)
        if motions is not None:
            ids = [m.motion_id for m in motions]
        else:
            ids = list(getattr(response, "motion_ids", []))
        self._reported_motions = frozenset(ids)
        return ids

    @property
    def reported_motions(self) -> frozenset[str]:
        """Motion ids from the most recent successful get_motions(); empty until
        the first one."""
        return self._reported_motions

    # Our camera names -> the SDK's CameraId values (FRONT_RGB=0, REAR_RGB=1).
    # Passed as ints, which VideoStreamManager.open() coerces with CameraId(),
    # so nothing outside this file needs the SDK's enum.
    VIDEO_CAMERA_IDS = {"front": 0, "back": 1}

    async def open_video(self, camera: str) -> str:
        """Switches the robot's own H.264 RTSP stream for `camera` on and
        returns its address (SDK v1.3.0 `robot.video.open`).

        Blocks until data is really flowing, so it is offloaded; raises the SDK's
        VideoError if the robot's streaming service does not answer in time. Once
        open, the SDK's own supervisor thread restarts the stream if it drops.
        The SDK never pulls media itself -- go2rtc on this host does that.
        """
        self._require_connected()
        return await self._call(self._client.video.open, self.VIDEO_CAMERA_IDS[camera])

    async def close_video(self, camera: str) -> None:
        """Releases our hold on `camera`'s stream (SDK `robot.video.close`).

        The SDK reference-counts open(): every call adds a hold, and the stream
        is only released once each has been closed. It then stops the robot's
        stream only if nobody else -- Dobot's app, a player -- is watching.
        Offloaded: it probes the robot over HTTP to find that out.
        """
        self._require_connected()
        await self._call(self._client.video.close, self.VIDEO_CAMERA_IDS[camera])

    async def video_state(self, camera: str) -> str:
        """The SDK's view of `camera`'s stream: "stopped", "preparing", "ready",
        "recovering", "stopping" or "error" (its StreamState values). A local
        lookup, no network. "error" means the SDK's own recovery gave up -- its
        documented remedy is to call open() again."""
        self._require_connected()
        info = await self._call(self._client.video.get_stream_info, self.VIDEO_CAMERA_IDS[camera])
        return info.state.value

    async def set_leg_lights(self, r: int, g: int, b: int) -> None:
        """Colours all four leg lights over gRPC (SDK v1.3.0 `SetLeds`).

        Leg lights only: the SDK rejects FILL_FRONT/FILL_BACK here, so the
        fill lights stay on the DDS path in set_led. The SDK returns a bare bool
        (it catches the RpcError itself), so this checks it rather than
        _require_success, which expects a SequenceProgress.
        """
        self._require_connected()
        if not await self._call(self._client.set_all_legs_rgb, r, g, b, 255):
            raise SdkExecutionError(f"set_leg_lights({r},{g},{b}): robot rejected SetLeds")

    async def release_leg_lights(self) -> None:
        """Hands the leg lights back to the robot's own logic (`ResetLeds`)."""
        self._require_connected()
        if not await self._call(self._client.reset_legs):
            raise SdkExecutionError("release_leg_lights: robot rejected ResetLeds")

    async def set_led(self, pattern: dict) -> None:
        self._require_connected()
        middleware = self._get_dds_middleware()
        if not self._led_writer_created:
            middleware.createLedsCmdWriter("rt/leds/cmd", {
                "reliability": "reliable", "history_kind": "keep_last",
                "history_depth": 1, "durability": "volatile",
            })
            self._led_writer_created = True

        # `names` (a list) or `name` (a single light). The robot's front and rear
        # illumination lights are physically SEPARATE entries in low_level.md's
        # LED table -- `fill_light1` front, `fill_light3` rear, `fill_light2`
        # marked unavailable -- so lighting both needs two LEDControls. This
        # published a single-element list, which is why the Light button lit only
        # the front and the rear stayed dark.
        #
        # Both go in ONE LedsCmd, which is what its `leds` list is for (E3 builds
        # several). Two commands would mean two ACKs for one operator action and
        # the lights changing a visible beat apart.
        names = pattern.get("names") or [pattern["name"]]
        leds = []
        for name in names:
            led = self._dds_messages.led_control()
            led.name(name)
            led.mode(0)
            led.brightness(pattern.get("brightness", 255))
            led.r(pattern.get("r", 0))
            led.g(pattern.get("g", 0))
            led.b(pattern.get("b", 0))
            led.priority(pattern.get("priority", 0))
            leds.append(led)
        cmd = self._dds_messages.leds_cmd()
        cmd.leds(leds)
        middleware.publishLedsCmd(cmd)

    async def _ensure_voice_writer(self, middleware) -> None:
        """Creates the VoiceCmd writer once, then lets DDS discovery settle.

        The settle wait is mandatory, not defensive: entity discovery is a
        network handshake taking 100-1000ms, and the vendored low_level.md is
        explicit that publishing inside that window loses the message. Without
        it the first SPEAK after every bridge start was silently dropped -- a
        second, independent cause of "the audio didn't play" on top of the
        file-path problem described on speak_file below.

        Only paid once per bridge lifetime, on the first voice command.
        """
        if self._voice_writer_created:
            return
        middleware.createVoiceCmdWriter("rt/voice/cmd", {
            "reliability": "reliable", "history_kind": "keep_last",
            "history_depth": 5, "durability": "volatile",
        })
        self._voice_writer_created = True
        await self._sleep(VOICE_DISCOVERY_SETTLE_S)

    @staticmethod
    def scale_pcm_volume(pcm: bytes, volume: float) -> bytes:
        """Scales 16-bit PCM amplitude. volume 1.0 is unchanged, 0.0 is silence.

        Amplitude scaling is the only volume control available: VoiceCmd carries
        no volume field (its fields are header/priority/task_id/type/path/data/
        flag -- verified against the binding on hardware), the robot exposes no
        speaker-volume API, and gRPC has no audio RPC at all. Since we generate
        the samples, scaling them is exact and costs nothing at these sizes.

        Applied here at stream time rather than when the clip is uploaded, so
        changing the volume does not mean re-uploading and re-decoding the clip.
        speak_pcm applies it per chunk, so a change lands within ~100 ms.

        Values above 1.0 are permitted but clamped at the int16 bounds, so
        boosting a clip that is already near full scale will clip it rather than
        wrap it -- distortion is recoverable, wrapping is a full-amplitude
        screech.

        Pure Python rather than audioop.mul: audioop is deprecated in 3.11 and
        removed in 3.13, and one pass over ~72k samples per play is negligible.
        """
        if volume == 1.0:
            return pcm
        samples = array("h")
        # array('h') is native-endian. Every host this runs on (x86_64 and
        # aarch64 Linux) is little-endian, matching the S16_LE the robot wants.
        samples.frombytes(pcm[:len(pcm) - (len(pcm) % 2)])
        if volume <= 0.0:
            return bytes(len(samples) * 2)
        for i in range(len(samples)):
            scaled = int(samples[i] * volume)
            samples[i] = -32768 if scaled < -32768 else (32767 if scaled > 32767 else scaled)
        return samples.tobytes()

    @property
    def speak_volume(self) -> float:
        """The volume the last SPEAK / SET_SPEAK_VOLUME set (0.0-1.0): what
        the door-prompt lines play at (voice_lines.py)."""
        return self._speak_volume

    @property
    def speaking(self) -> bool:
        """True while any speak_pcm is streaming (door prompts, 0.0.43). A
        clip's tail may still be sounding for ~100 ms after this goes False."""
        return self._speaking > 0

    async def speak_pcm(self, pcm: bytes, volume: float = 1.0,
                        cancel: Optional[asyncio.Event] = None) -> int:
        """Streams raw PCM to the robot's speaker. Returns chunks published.

        `pcm` must be 24kHz/16-bit signed little-endian mono -- the format the
        vendored docs require for streaming mode. Clips are decoded to it in the
        browser, because neither edge device has ffmpeg and the browser already
        has a decoder for everything it accepts.

        Streaming mode rather than file mode because it carries the audio in the
        message and so needs no file on the robot's disk, which we have no way to
        put there (see speak_file). Confirmed audible on real hardware
        2026-08-12.

        Paced in real time with asyncio.sleep -- never time.sleep: this runs on
        the event loop, and a 3-second clip would otherwise hold it for the whole
        3 seconds, starving telemetry and every other command exactly as the
        un-offloaded gRPC calls used to.

        `cancel` (door prompts, 0.0.43): setting it stops THIS clip at its next
        chunk, with the same stream-end frame, and touches nothing shared -- so
        ending a door prompt never cuts a SPEAK step the way stop_speaking()
        would. A token already set plays nothing and returns 0.
        """
        if cancel is not None and cancel.is_set():
            return 0
        self._require_connected()
        middleware = self._get_dds_middleware()
        self._speaking += 1
        try:
            return await self._stream_pcm(middleware, pcm, volume, cancel)
        finally:
            self._speaking -= 1

    async def _stream_pcm(self, middleware, pcm: bytes, volume: float,
                          cancel: Optional[asyncio.Event]) -> int:
        await self._ensure_voice_writer(middleware)

        self._speak_volume = volume
        chunks = [
            pcm[i:i + VOICE_CHUNK_BYTES] for i in range(0, len(pcm), VOICE_CHUNK_BYTES)
        ]

        self._speak_generation += 1
        generation = self._speak_generation

        for index, chunk in enumerate(chunks):
            if generation != self._speak_generation or (cancel is not None and cancel.is_set()):
                # Stopped. Send an empty stream-end frame so the robot does not sit
                # waiting for the rest of a stream that is never coming, then stop.
                # Playback ends almost immediately because chunks are paced in real
                # time -- at most the ~100ms already in flight, rather than the
                # remainder of the clip.
                await self._publish_voice_stream_end(middleware)
                return index
            is_last = index == len(chunks) - 1
            voice = self._dds_messages.voice_cmd()
            voice.header(self._voice_header())
            voice.priority(self._dds_messages.voice_priority_normal())
            voice.task_id("roverhub")
            voice.type("streaming")
            voice.path("")
            # Scaled as it goes out rather than up front, so set_speak_volume()
            # changes the rest of a clip that is already playing.
            voice.data(list(self.scale_pcm_volume(chunk, self._speak_volume)))
            # The stream-end flag: without it the robot can hold the tail of the
            # audio waiting for more.
            voice.flag(is_last)
            middleware.publishVoiceCmd(voice)
            if not is_last:
                await self._sleep(VOICE_CHUNK_MS / 1000.0)
        return len(chunks)

    def set_speak_volume(self, volume: float) -> None:
        """Changes the volume of the playback in progress (0.0-1.0) from its
        next chunk. The next SPEAK sets its own volume, so this does not carry
        over. Touches no SDK call: it only changes how we scale our samples."""
        self._speak_volume = volume

    async def _publish_voice_stream_end(self, middleware) -> None:
        """An empty streaming frame with the stream-end flag set."""
        voice = self._dds_messages.voice_cmd()
        voice.header(self._voice_header())
        voice.priority(self._dds_messages.voice_priority_normal())
        voice.task_id("roverhub")
        voice.type("streaming")
        voice.path("")
        voice.data([])
        voice.flag(True)
        middleware.publishVoiceCmd(voice)

    async def stop_speaking(self) -> bool:
        """Cancels an in-flight speak_pcm. Returns whether anything was playing.

        Works because command_sender does not serialise commands -- each arrives as
        its own coroutine, so this runs while speak_pcm is awaiting between chunks.
        There is no stop command in the SDK's voice API (VoiceCmd carries only
        header/priority/task_id/type/path/data/flag), so stopping means declining
        to send the rest and telling the robot the stream has ended.
        """
        if not self._voice_writer_created:
            return False  # nothing has ever played; nothing to stop
        was_playing = self._speak_generation > 0
        self._speak_generation += 1
        middleware = self._get_dds_middleware()
        await self._publish_voice_stream_end(middleware)
        return was_playing

    async def speak_file(self, robot_path: str) -> None:
        """Plays a file that already exists **on the robot's own disk**.

        Not reachable from RoverHub today and deliberately kept anyway. It is the
        right mechanism for repeated site announcements -- one tiny message and
        the robot plays instantly from local storage, instead of re-streaming the
        same 144KB every time -- but it needs the clip to be on the robot, and
        there is no way to put it there: the SDK has no file-transfer API of any
        kind (7 gRPC RPCs as of v1.3.0, all motion/state/lights; the DDS surface is publishLedsCmd /
        publishLowerCmd / publishVoiceCmd / subscribe*), and we have no working
        SSH credentials for the robot. The vendor's docs simply assume you placed
        the file yourself.

        This is also what made E7 look broken: the 2026-08-04 test published
        `/root/test2.flac`, the SDK's example default, which nobody had ever put
        on that robot. Silence proved nothing about the speaker.

        When robot credentials exist, a clip library synced to the robot plus this
        call is the better path for anything played more than once.
        """
        self._require_connected()
        middleware = self._get_dds_middleware()
        await self._ensure_voice_writer(middleware)

        voice = self._dds_messages.voice_cmd()
        voice.header(self._voice_header())
        voice.priority(self._dds_messages.voice_priority_normal())
        voice.task_id("roverhub")
        voice.type("file")
        voice.path(robot_path)
        voice.data([])
        voice.flag(False)
        middleware.publishVoiceCmd(voice)

    def _voice_header(self):
        header = self._dds_messages.header()
        stamp = self._dds_messages.time()
        now = datetime.now(timezone.utc).timestamp()
        stamp.sec(int(now))
        stamp.nanosec(int((now - int(now)) * 1e9))
        header.stamp(stamp)
        header.frame_id("voice_cmd")
        return header

    async def subscribe_lower_state(self, on_state: Callable[[ImuState, list, int], None]) -> None:
        """Subscribes once to rt/lower/state -- E4 (IMU), E5 (16 motors), and
        E6 (BMS battery level) all read this exact same DDS topic/message,
        so one subscription serves all three. on_state is called with
        (imu, motors, battery_level) on every DDS callback firing; callers
        wanting a lower publish rate must decimate themselves (see
        low_level_reader.py) -- rt/lower/state publishes far faster than is
        useful over MQTT (E4/E5/E6's own sample code throttles console
        output to every 500ms). Also caches battery_level so
        get_telemetry_snapshot() can report real battery instead of the
        gRPC-only 0.0 fallback."""
        # DDS only, so not gated on the gRPC link: the bridge subscribes at
        # startup even when the robot's gRPC side has not answered yet.
        middleware = self._get_dds_middleware()

        def _callback(state) -> None:
            imu_raw = state.imu_state()
            imu = ImuState(
                quaternion=tuple(imu_raw.quaternion()),
                gyroscope=tuple(imu_raw.gyroscope()),
                accelerometer=tuple(imu_raw.accelerometer()),
                rpy=tuple(imu_raw.rpy()),
            )
            motor_states_raw = state.motor_state()
            motors = [
                MotorState(
                    mode=motor_states_raw[i].mode(),
                    q=motor_states_raw[i].q(),
                    dq=motor_states_raw[i].dq(),
                    ddq=motor_states_raw[i].ddq(),
                    tau_est=motor_states_raw[i].tau_est(),
                    q_raw=motor_states_raw[i].q_raw(),
                    dq_raw=motor_states_raw[i].dq_raw(),
                    ddq_raw=motor_states_raw[i].ddq_raw(),
                    motor_temp=motor_states_raw[i].motor_temp(),
                )
                for i in range(NUM_LOWER_MOTORS)
            ]
            battery_level = state.bms_state().battery_level()
            self._latest_dds_battery_level = battery_level
            self._latest_dds_battery_at = self._monotonic()
            on_state(imu, motors, battery_level)

        middleware.subscribeLowerState("rt/lower/state", _callback, LATEST_ONLY_READER_QOS)

    async def subscribe_rgb_frame(
        self, camera: str, on_frame: Callable[[bytes, str], None], camera_set: str = "depth",
    ) -> None:
        """camera: "front" or "back"; camera_set: "primary" or "depth" (see
        RGB_TOPIC_SETS). Frames arrive already JPEG-compressed by the robot's
        own camera stack (E1: Format: jpeg) -- on_frame receives the raw JPEG
        bytes as-is, no re-encoding needed, ready to relay directly (see
        stream_manager.py)."""
        # DDS only, so not gated on the gRPC link: the bridge subscribes at
        # startup even when the robot's gRPC side has not answered yet.
        middleware = self._get_dds_middleware()
        topic = RGB_TOPIC_SETS[camera_set][camera]

        def _callback(data) -> None:
            on_frame(bytes(data.data()), data.header().frame_id())

        middleware.subscribeCompressedImage(topic, _callback, LATEST_ONLY_READER_QOS)

    async def subscribe_depth_frame(self, camera: str, on_frame: Callable[[int, int, str, bytes], None]) -> None:
        """camera: "front" or "back" (DEPTH_TOPICS). on_frame receives
        (width, height, encoding, raw_bytes) -- encoding is "16UC1" per E2
        (16-bit depth values). Not started by default in main.py (no
        current consumer) -- available for the low-level playground and
        future features."""
        # DDS only, so not gated on the gRPC link: the bridge subscribes at
        # startup even when the robot's gRPC side has not answered yet.
        middleware = self._get_dds_middleware()
        topic = DEPTH_TOPICS[camera]

        def _callback(depth_msg) -> None:
            on_frame(depth_msg.width(), depth_msg.height(), depth_msg.encoding(), bytes(depth_msg.data()))

        # depth 1 rather than E2's 5. A 640x480 16UC1 frame is 614400 bytes, so
        # a depth of 5 is 3MB of queued frames we would only ever throw away.
        middleware.subscribeImage(topic, _callback, LATEST_ONLY_READER_QOS)

    async def subscribe_voice_state(self, on_audio: Callable[[bytes, float], None]) -> None:
        """rt/voice/state (E8 -- microphone capture). on_audio receives
        (pcm_bytes, angle_deg): 16-bit/24kHz/mono PCM and the DDS-reported
        sound-source direction. Not started by default in main.py (no
        current consumer) -- available for the low-level playground and
        future features."""
        # DDS only, so not gated on the gRPC link: the bridge subscribes at
        # startup even when the robot's gRPC side has not answered yet.
        middleware = self._get_dds_middleware()

        def _callback(voice_state_msg) -> None:
            on_audio(bytes(voice_state_msg.data_()), voice_state_msg.angle_())

        middleware.subscribeVoiceState("rt/voice/state", _callback, LATEST_ONLY_READER_QOS)

    async def get_telemetry_snapshot(self) -> TelemetrySnapshot:
        state = await self._read("get_state")
        return TelemetrySnapshot(
            # Normalize case here, at the sole SDK boundary -- the real SDK
            # returns state names uppercase (e.g. "WALK"), but every
            # downstream comparison (state_machine.py, command_sender.py's
            # RESET_ESTOP precondition) uses lowercase names matching the
            # docs and the fake test client. Found by running against a
            # physical robot for the first time.
            current_state=state.current_state.lower(),
            current_speed_ratio=state.current_speed_ratio,
            obstacle_avoidance_enabled=state.obstacle_avoidance_enabled,
            robot_type=self._robot_type,
            pos_body=tuple(state.robot_state.pos_body),
            vel_body=tuple(state.robot_state.vel_body),
            acc_body=tuple(state.robot_state.acc_body),
            omega_body=tuple(state.robot_state.omega_body),
            ori_body=tuple(state.robot_state.ori_body),
            jpos_leg=list(state.robot_state.jpos_leg),
            jvel_leg=list(state.robot_state.jvel_leg),
            jtau_leg=list(state.robot_state.jtau_leg),
            grf_left=tuple(state.robot_state.grf_left),
            grf_right=tuple(state.robot_state.grf_right),
            # Battery has no gRPC field at all -- it's only available via the
            # DDS BMS subscription (subscribe_lower_state(), E6). When
            # low-level is wired up (Jetson/Raspberry Pi with DDS middleware)
            # and at least one lower_state message has arrived,
            # _latest_dds_battery_level is real.
            #
            # Otherwise this is None -- "unknown", NOT 0.0. It used to fall back
            # to 0.0, which every consumer read as a flat battery: the UI showed
            # 0% and the safety gate rejected every command as
            # REJECTED_LOW_BATTERY on any gRPC-only host. The real
            # dobot_quad.RobotClient has no battery attribute; only
            # FakeRobotClient does, as a test convenience.
            # See docs/audit/2026-08-12-prd-vs-sdk-direction-audit.md F1.
            #
            # Reads through _fresh_dds_battery_level, so a DDS link that has
            # gone silent reverts to unknown rather than serving its last
            # reading forever.
            battery_percent=self._battery_percent(),
            captured_at=utc_now().isoformat(),
        )

    def battery_percent(self) -> Optional[float]:
        """The battery as of now: the DDS reading under its own age rule, no
        RPC. main's gate, nav and missions read this rather than the telemetry
        frame's copy, which a failed gRPC poll kept re-serving (2026-11-10
        audit follow-up)."""
        return self._battery_percent()

    def _battery_percent(self) -> Optional[float]:
        level = self._fresh_dds_battery_level()
        if level is not None:
            return float(level)
        # FakeRobotClient's test-only attribute; absent on the real client, so
        # this is None on any gRPC-only host -- "unknown", never 0.0.
        return getattr(self._client, "battery_percent", None)

    def _require_connected(self) -> None:
        """Refuse a gRPC call at once while the link is down (RobotLinkDown,
        a RuntimeError) -- never spend the ~3 s an unanswered RPC costs."""
        if self._client is None or not self._link_up:
            raise RobotLinkDown(self.link_down_reason or "DobotAdapter.connect() must be called first")

    def _get_dds_middleware(self):
        if self._dds_middleware is None:
            if self._dds_middleware_factory is None:
                raise RuntimeError(
                    "no dds_middleware_factory was provided -- pass "
                    "lambda: real_dds_middleware_factory(config), which supplies the "
                    "YAML config path PyDDSMiddleware needs (see dds_middleware_arg)"
                )
            self._dds_middleware = self._dds_middleware_factory()
        return self._dds_middleware
