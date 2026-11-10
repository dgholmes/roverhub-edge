"""E-Stop and release-control interrupt a discrete motion already in flight.

2026-08-12 PRD-vs-SDK audit, F3. Every discrete motion (LINE_WALK, ROTATE,
CIRCLE, VELOCITY_SEQUENCE, BALANCE_*, *_POSE) ends in the SDK's `execute()`,
which iterates one `ExecuteSequence` stream to `is_final` and never exposes the
call -- so nothing could cancel it, and an E-Stop arriving mid-motion opened a
SECOND concurrent stream beside it. DobotAdapter now intercepts that stream
(`_MotionTrackingStub`) so `cancel_motions()` can cancel it.

These drive the REAL CommandSender -> DobotAdapter chain against
FakeRobotClient, whose motion methods route through `stub.ExecuteSequence`
exactly as the real wrapper's `execute()` does. `stub.hold_motions()` makes
each opened stream block -- a motion the robot is still executing -- until it
is cancelled or released.
"""
from __future__ import annotations

import ast
import asyncio
import threading
from pathlib import Path

import pytest

from command_sender import CANCELLABLE_MOTION_TYPES, CommandSender
from dobot_adapter import DobotAdapter, SdkExecutionError
from fake_robot_client import FakeRobotClient
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from velocity_driver import VelocityDriver


# One representative, small-amplitude command per cancellable motion type.
MOTIONS = {
    "VELOCITY_SEQUENCE": {"steps": [[0.2, 0.0, 0.0, 1.0]], "gait": "walk"},
    "LINE_WALK": {"direction": "forward", "distance": 0.3},
    "ROTATE": {"direction": "left", "angle": 30.0},
    "CIRCLE": {"direction": "left", "turns": 1},
    "BALANCE_AXIS": {"axis": "pitch", "value": 5.0, "duration": 2.0, "mode": "dynamic"},
    "BALANCE_NEUTRAL": {},
    "BALANCE_SEQUENCE": {"steps": [["balance_pitch", 5.0, 1.0, "dynamic"]]},
    "DYNAMIC_POSE": {"duration": 2.0, "pitch_deg": 5.0},
    "STATIC_POSE": {"duration": 2.0, "pitch_deg": 5.0},
}


def test_every_cancellable_type_is_covered_here():
    assert set(MOTIONS) == set(CANCELLABLE_MOTION_TYPES)


def _command(command_type, params=None, command_id="cmd-1"):
    return Command(
        command_id=command_id, robot_id="robot-dev-01", type=command_type,
        label=command_type, params=params, initiated_by="operator-1",
    )


async def _wait_for(event: threading.Event, timeout: float = 5.0) -> None:
    assert await asyncio.to_thread(event.wait, timeout), "motion never opened its stream"


async def _rig(make_config, **sender_kwargs):
    client = FakeRobotClient()
    # settle 0: set_state would otherwise sleep 2s after every transition.
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    safety = SafetyManager(make_config())
    acks = []
    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0, **sender_kwargs,
    )
    return client, adapter, safety, sender, acks


def _final(acks, command_id):
    return [a for a in acks if a.command_id == command_id][-1]


@pytest.mark.asyncio
@pytest.mark.parametrize("motion_type", sorted(MOTIONS))
async def test_estop_cancels_a_motion_in_flight(make_config, motion_type):
    client, adapter, safety, sender, acks = await _rig(make_config)

    # Record, at the moment E-Stop's state change reaches the robot, whether the
    # motion's stream had already been cancelled. Cancel must come FIRST: the
    # whole point is that `emergency` is not a second concurrent stream.
    cancelled_at_estop_transition = []
    original_set_target_state = client.set_target_state

    def recording_set_target_state(target, show_progress=True):
        cancelled_at_estop_transition.append([c.cancelled for c in client.stub.calls])
        return original_set_target_state(target, show_progress=show_progress)

    client.set_target_state = recording_set_target_state

    client.stub.hold_motions()
    motion = asyncio.create_task(
        sender.handle_command(_command(motion_type, MOTIONS[motion_type], command_id="motion"))
    )
    await _wait_for(client.stub.started)
    assert adapter.motions_in_flight == 1

    await sender.handle_command(_command("ESTOP", command_id="estop"))
    await asyncio.wait_for(motion, timeout=5.0)

    # The motion's own stream was cancelled -- that is what stops the robot.
    assert len(client.stub.calls) == 1
    assert client.stub.calls[0].cancelled is True
    assert cancelled_at_estop_transition == [[True]]

    # The cancelled motion reports FAILURE, with the reason -- never success.
    motion_ack = _final(acks, "motion")
    assert motion_ack.current_stage == "execution_failed"
    assert "cancelled by E-Stop" in motion_ack.failure_reason
    assert "execution_completed" not in [s.stage for s in motion_ack.stages]

    # And the E-Stop itself went through to the robot as before.
    assert _final(acks, "estop").current_stage == "execution_completed"
    assert client.get_current_state_name() == "passive"
    assert safety.estop_active
    assert adapter.motions_in_flight == 0


@pytest.mark.asyncio
async def test_release_control_cancels_a_motion_in_flight(make_config):
    client, adapter, safety, sender, acks = await _rig(make_config)
    client.stub.hold_motions()
    motion = asyncio.create_task(
        sender.handle_command(_command("ROTATE", MOTIONS["ROTATE"], command_id="motion"))
    )
    await _wait_for(client.stub.started)

    await sender.handle_command(_command("RELEASE_CONTROL", command_id="release"))
    await asyncio.wait_for(motion, timeout=5.0)

    assert client.stub.calls[0].cancelled is True
    motion_ack = _final(acks, "motion")
    assert motion_ack.current_stage == "execution_failed"
    assert "cancelled by release of control" in motion_ack.failure_reason
    assert _final(acks, "release").current_stage == "execution_completed"
    # The fake robot reports `stand_down`, and since 2026-10-30 a release
    # leaves a robot that is lying down where it is (never stands it up).
    assert client.get_current_state_name() == "stand_down"


@pytest.mark.asyncio
async def test_a_held_motion_that_finishes_normally_still_succeeds(make_config):
    """The interception changes nothing for a motion nobody stops."""
    client, adapter, safety, sender, acks = await _rig(make_config)
    client.stub.hold_motions()
    motion = asyncio.create_task(
        sender.handle_command(_command("LINE_WALK", MOTIONS["LINE_WALK"], command_id="motion"))
    )
    await _wait_for(client.stub.started)

    client.stub.release_motions()
    await asyncio.wait_for(motion, timeout=5.0)

    assert _final(acks, "motion").current_stage == "execution_completed"
    assert client.stub.calls[0].cancelled is False
    assert client.last_line_walk == {"direction": "forward", "distance": 0.3}
    assert adapter.motions_in_flight == 0


@pytest.mark.asyncio
async def test_a_second_motion_does_not_preempt_the_first(make_config):
    """Unchanged rule: commands are not serialised, and a new motion does NOT
    cancel one already running. Only ESTOP and RELEASE_CONTROL cancel."""
    client, adapter, safety, sender, acks = await _rig(make_config)
    client.stub.hold_motions()
    first = asyncio.create_task(
        sender.handle_command(_command("ROTATE", MOTIONS["ROTATE"], command_id="first"))
    )
    await _wait_for(client.stub.started)
    client.stub.started.clear()
    second = asyncio.create_task(
        sender.handle_command(_command("LINE_WALK", MOTIONS["LINE_WALK"], command_id="second"))
    )
    await _wait_for(client.stub.started)
    assert adapter.motions_in_flight == 2
    assert [c.cancelled for c in client.stub.calls] == [False, False]

    client.stub.release_motions()
    await asyncio.wait_for(asyncio.gather(first, second), timeout=5.0)
    assert _final(acks, "first").current_stage == "execution_completed"
    assert _final(acks, "second").current_stage == "execution_completed"


@pytest.mark.asyncio
async def test_estop_cancels_every_motion_in_flight(make_config):
    client, adapter, safety, sender, acks = await _rig(make_config)
    client.stub.hold_motions()
    first = asyncio.create_task(
        sender.handle_command(_command("ROTATE", MOTIONS["ROTATE"], command_id="first"))
    )
    await _wait_for(client.stub.started)
    client.stub.started.clear()
    second = asyncio.create_task(
        sender.handle_command(_command("BALANCE_AXIS", MOTIONS["BALANCE_AXIS"], command_id="second"))
    )
    await _wait_for(client.stub.started)

    await sender.handle_command(_command("ESTOP", command_id="estop"))
    await asyncio.wait_for(asyncio.gather(first, second), timeout=5.0)

    assert [c.cancelled for c in client.stub.calls] == [True, True]
    assert _final(acks, "first").current_stage == "execution_failed"
    assert _final(acks, "second").current_stage == "execution_failed"


@pytest.mark.asyncio
async def test_estop_cuts_a_drive_and_a_discrete_motion_together(make_config):
    """DRIVE's held sequence is cancelled by velocity_driver, discrete motions by
    the adapter. An E-Stop must reach both."""
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    driver = VelocityDriver(adapter)
    safety = SafetyManager(make_config())
    acks = []
    sender = CommandSender(
        adapter, safety, acks.append, battery_percent_provider=lambda: 80.0,
        velocity_driver=driver,
    )

    await sender.handle_command(_command("DRIVE", {"vx": 0.2, "gait": "walk"}, command_id="drive"))
    drive_call = client.stub.calls[-1]
    client.stub.hold_motions()
    client.stub.started.clear()
    motion = asyncio.create_task(
        sender.handle_command(_command("BALANCE_AXIS", MOTIONS["BALANCE_AXIS"], command_id="motion"))
    )
    await _wait_for(client.stub.started)

    await sender.handle_command(_command("ESTOP", command_id="estop"))
    await asyncio.wait_for(motion, timeout=5.0)

    assert drive_call.cancelled is True
    assert client.stub.calls[-1].cancelled is True
    assert _final(acks, "motion").current_stage == "execution_failed"


@pytest.mark.asyncio
async def test_estop_does_not_cancel_the_drive_stream_through_the_adapter(make_config):
    """open_velocity_stream's call is velocity_driver's to cut, not the adapter
    registry's: untracked streams pass through the interceptor untouched."""
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()

    call = await adapter.open_velocity_stream([(0.2, 0.0, 0.0, 0.25)], "walk")
    assert await adapter.cancel_motions("E-Stop") == 0
    assert call.cancelled is False


@pytest.mark.asyncio
async def test_a_stop_before_the_stream_opens_prevents_it_opening_at_all(make_config):
    """The window between the adapter registering a motion and its worker thread
    opening the stream: a stop landing there must stop the stream being opened,
    not merely cancel it afterwards."""
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    gate = threading.Event()

    def slow_wrapper():
        gate.wait(5.0)
        return client.line_walk("forward", 0.3)

    motion = asyncio.create_task(adapter._run_motion("line_walk", slow_wrapper))
    while adapter.motions_in_flight == 0:
        await asyncio.sleep(0)

    assert await adapter.cancel_motions("E-Stop") == 1
    gate.set()

    with pytest.raises(SdkExecutionError, match="cancelled by E-Stop"):
        await asyncio.wait_for(motion, timeout=5.0)
    assert client.stub.calls == []


@pytest.mark.asyncio
async def test_a_stop_between_safety_approval_and_dispatch_prevents_dispatch(make_config):
    """CommandSender captures the adapter's motion epoch at safety approval. A
    stop that lands in the awaits between approval and the adapter call must
    stop the motion being sent at all."""
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    safety = SafetyManager(make_config())
    acks = []

    def on_ack(command):
        acks.append(command)
        if command.command_id == "motion" and command.current_stage == "sdk_sent":
            # Stands in for an E-Stop processed in that window.
            adapter._motion_epoch += 1

    sender = CommandSender(adapter, safety, on_ack, battery_percent_provider=lambda: 80.0)
    await sender.handle_command(_command("LINE_WALK", MOTIONS["LINE_WALK"], command_id="motion"))

    assert _final(acks, "motion").current_stage == "execution_failed"
    assert "cancelled by a stop request" in _final(acks, "motion").failure_reason
    assert client.stub.calls == []
    assert client.last_line_walk is None


@pytest.mark.asyncio
async def test_set_state_is_never_tracked_so_a_second_estop_cannot_cancel_the_first(make_config):
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    await adapter.set_state("balance_stand")
    assert adapter.motions_in_flight == 0


@pytest.mark.asyncio
async def test_worker_threads_do_not_leak_a_motion_context(make_config):
    """Executor threads are reused. A stream opened by a later, untracked call on
    the same thread must not be attributed to a motion that already ended."""
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    await adapter.line_walk("forward", 0.3)

    leaked = await asyncio.to_thread(lambda: getattr(adapter._motion_context, "handle", None))
    assert leaked is None


@pytest.mark.asyncio
async def test_reconnect_does_not_double_wrap_the_stub(make_config):
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    wrapped = client.stub
    await adapter.connect()
    assert client.stub is wrapped


# --- SDK drift tripwire -------------------------------------------------------
#
# The interceptor only works because every wrapped SDK method opens its stream
# via `self.stub.ExecuteSequence` inside `execute()`. If an SDK bump routes a
# motion around that -- a cached stub, a private channel, a new RPC -- E-Stop
# would silently stop being able to cancel it. Parsed, not imported, so this
# respects the one-SDK-import-boundary rule (same approach as
# shared/tests/test_robot_capabilities.py).

_SDK_CLIENT = (
    Path(__file__).resolve().parents[2]
    / "vendor/dobot_quad_sdk/high_level/python/dobot_quad/robot_client.py"
)

# The SDK methods DobotAdapter._run_motion wraps.
_WRAPPED_SDK_METHODS = [
    "velocity_sequence", "line_walk", "rotate", "circle",
    "balance_pitch", "balance_yaw", "balance_roll", "balance_height",
    "balance_neutral", "balance_sequence", "dynamic_pose", "static_pose",
]


def _sdk_methods() -> dict:
    tree = ast.parse(_SDK_CLIENT.read_text(encoding="utf-8"))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "RobotClient")
    return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


def _self_calls(fn: ast.FunctionDef) -> set:
    out = set()
    for node in ast.walk(fn):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and isinstance(node.func.value, ast.Name)
            and node.func.value.id == "self"
        ):
            out.add(node.func.attr)
    return out


def _reaches_execute(name: str, methods: dict, seen=None) -> bool:
    seen = seen or set()
    if name == "execute":
        return True
    if name in seen or name not in methods:
        return False
    seen.add(name)
    return any(_reaches_execute(callee, methods, seen) for callee in _self_calls(methods[name]))


@pytest.mark.skipif(not _SDK_CLIENT.exists(), reason="vendored SDK not checked out")
@pytest.mark.parametrize("method", _WRAPPED_SDK_METHODS)
def test_every_wrapped_sdk_motion_runs_through_execute(method):
    assert _reaches_execute(method, _sdk_methods()), (
        f"RobotClient.{method} no longer reaches execute(); DobotAdapter's "
        "interceptor may not see its stream, so E-Stop could not cancel it"
    )


@pytest.mark.skipif(not _SDK_CLIENT.exists(), reason="vendored SDK not checked out")
def test_execute_opens_its_stream_via_self_stub_and_nowhere_else():
    source = _SDK_CLIENT.read_text(encoding="utf-8")
    tree = ast.parse(source)
    opens = [
        node for node in ast.walk(tree)
        if isinstance(node, ast.Attribute) and node.attr == "ExecuteSequence"
    ]
    assert opens, "ExecuteSequence no longer referenced in the SDK client"
    for node in opens:
        assert ast.unparse(node.value) == "self.stub", (
            f"SDK opens ExecuteSequence via {ast.unparse(node.value)!r}, which "
            "DobotAdapter's _MotionTrackingStub does not intercept"
        )
    assert "ExecuteSequence" in ast.unparse(_sdk_methods()["execute"])


# --- leaving `passive` is bounded (Release E-Stop, 2026-10-28) ----------------


@pytest.mark.asyncio
async def test_try_set_state_cancels_a_transition_the_robot_never_makes():
    """Current firmware accepts `ready` from `passive` and never reaches it. The
    stream must be cancelled, not abandoned: left open, it could complete after
    the robot has been stood up with the remote and lie it back down."""
    client = FakeRobotClient()
    client._state = "passive"
    client.passive_is_one_way = True
    client.stub.hold_motions()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()

    reached = await adapter.try_set_state("ready", timeout_s=0.2)

    assert reached is False
    assert len(client.stub.calls) == 1
    assert client.stub.calls[0].cancelled is True
    assert adapter.motions_in_flight == 0
    assert client.get_current_state_name() == "passive"


@pytest.mark.asyncio
async def test_try_set_state_succeeds_when_the_robot_answers():
    client = FakeRobotClient()
    client._state = "passive"
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()

    assert await adapter.try_set_state("ready", timeout_s=2.0) is True
    assert client.get_current_state_name() == "ready"
    assert adapter.motions_in_flight == 0


# --- E-Stop cancels first, on its own threads (2026-11-10 audit, section 5.1) ---


async def _until(predicate, timeout: float = 5.0) -> None:
    """Poll on the loop, never through an executor: some of these tests fill
    the default one on purpose."""
    deadline = asyncio.get_running_loop().time() + timeout
    while not predicate():
        assert asyncio.get_running_loop().time() < deadline, "condition never became true"
        await asyncio.sleep(0.005)


@pytest.mark.asyncio
async def test_estop_cuts_motion_and_sends_emergency_while_a_state_query_is_stuck(make_config):
    """A state query blocks ~3 s on a robot that does not answer (UNAVAILABLE
    by timeout, measured). With another command's query stuck there, an
    E-Stop must still cut a LINE_WALK and a held DRIVE and reach the robot
    with `emergency` -- before that query returns, and without one of its own
    (2026-11-10 audit and its follow-up)."""
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    driver = VelocityDriver(adapter)
    sender = CommandSender(
        adapter, SafetyManager(make_config()), lambda _c: None,
        battery_percent_provider=lambda: 80.0, velocity_driver=driver,
    )
    await sender.handle_command(_command("DRIVE", {"vx": 0.2, "gait": "walk"}, command_id="drive"))
    drive_call = client.stub.calls[-1]
    client.stub.hold_motions()
    client.stub.started.clear()
    walk = asyncio.create_task(
        sender.handle_command(_command("LINE_WALK", MOTIONS["LINE_WALK"], command_id="walk")))
    await _until(client.stub.started.is_set)
    walk_call = client.stub.calls[-1]

    # From here the robot is slow to answer a state query; another command
    # is stuck in one.
    asked = []
    answer = threading.Event()
    real_state_name = client.get_current_state_name

    def slow_state_name():
        asked.append(True)
        answer.wait(5.0)
        return real_state_name()

    client.get_current_state_name = slow_state_name
    stuck = asyncio.create_task(
        sender.handle_command(_command("SET_OBSTACLE_AVOIDANCE", {"enabled": True}, command_id="other")))
    try:
        await _until(lambda: asked)
        done = await asyncio.wait_for(
            sender.handle_command(_command("ESTOP", command_id="estop")), timeout=2.0)
        # The other query is still stuck, and yet:
        assert not answer.is_set() and not stuck.done()
        assert walk_call.cancelled and drive_call.cancelled
        assert done.current_stage == "execution_completed"
        assert client._state == "passive"
        assert len(asked) == 1  # the E-Stop asked nothing itself
    finally:
        answer.set()
    await asyncio.wait_for(asyncio.gather(walk, stuck), timeout=5.0)


@pytest.fixture
async def saturated_default_executor():
    """The loop's default executor with every worker blocked, as a robot that
    stops answering leaves it: each get_state() holds a worker 3.07 s, and a
    discrete motion holds one for its whole length. Yields the blocker's
    release; released (and the pool shut down) afterwards."""
    from concurrent.futures import ThreadPoolExecutor

    loop = asyncio.get_running_loop()
    pool = ThreadPoolExecutor(max_workers=2)
    loop.set_default_executor(pool)
    release = threading.Event()
    blocked = [loop.run_in_executor(None, release.wait, 10.0) for _ in range(2)]
    yield release
    release.set()
    await asyncio.gather(*blocked)
    pool.shutdown(wait=True)


@pytest.mark.asyncio
async def test_cancel_motions_does_not_queue_behind_a_full_default_executor(saturated_default_executor):
    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    adapter._client = client  # connect() itself would need the full executor
    call = client.stub.ExecuteSequence(object())
    with adapter._motion_lock:
        from dobot_adapter import _MotionHandle
        handle = _MotionHandle("line_walk")
        handle.calls.append(call)
        adapter._active_motions.add(handle)

    assert await asyncio.wait_for(adapter.cancel_motions("E-Stop"), timeout=1.0) == 1
    assert call.cancelled is True


@pytest.mark.asyncio
async def test_the_emergency_transition_does_not_queue_behind_a_full_default_executor(saturated_default_executor):
    client = FakeRobotClient()
    client._state = "walk"
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    adapter._client = client

    await asyncio.wait_for(adapter.set_state("emergency"), timeout=1.0)
    assert client.get_current_state_name() == "passive"


@pytest.mark.asyncio
async def test_a_drive_stop_does_not_queue_behind_a_full_default_executor():
    """VelocityDriver.stop() is the E-Stop's drive cut; its cancel is a stop
    call too. The drive is opened before the executor fills."""
    from concurrent.futures import ThreadPoolExecutor

    client = FakeRobotClient()
    adapter = DobotAdapter(lambda: client, state_settle_s=0)
    await adapter.connect()
    driver = VelocityDriver(adapter)
    await driver.set_velocity((0.2, 0.0, 0.0), "walk")
    drive_call = client.stub.calls[-1]

    loop = asyncio.get_running_loop()
    pool = ThreadPoolExecutor(max_workers=2)
    loop.set_default_executor(pool)
    release = threading.Event()
    blocked = [loop.run_in_executor(None, release.wait, 10.0) for _ in range(2)]
    try:
        await asyncio.wait_for(driver.stop(), timeout=1.0)
        assert drive_call.cancelled is True
    finally:
        release.set()
        await asyncio.gather(*blocked)
        pool.shutdown(wait=True)


def test_the_stop_executor_is_its_own_small_pool():
    from concurrent.futures import ThreadPoolExecutor

    import dobot_adapter

    assert isinstance(dobot_adapter._STOP_EXECUTOR, ThreadPoolExecutor)
    assert dobot_adapter._STOP_EXECUTOR._max_workers == dobot_adapter.STOP_EXECUTOR_WORKERS
    assert dobot_adapter.STOP_CLASS_STATES == frozenset({"emergency"})
