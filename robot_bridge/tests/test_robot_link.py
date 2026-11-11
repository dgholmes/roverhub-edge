"""The robot link without a restart (tracker 2-02): a run of failed or stuck
reads marks it down, every command but E-Stop is then refused at once, the
supervisor brings it back with a fresh client and backoff, and nothing that
was in flight is replayed. Also: the bridge can start with the robot
unreachable."""
import asyncio
import threading

import pytest

from command_sender import CommandSender
from dobot_adapter import DobotAdapter, RobotLinkDown, is_transport_failure
from fake_dds_middleware import FakePyDDSMiddleware
from fake_robot_client import FakeRobotClient, FakeRpcError
from robot_link import RobotLinkSupervisor
from safety_manager import SafetyManager
from shared.schemas.commands import Command
from velocity_driver import VelocityDriver


async def until(predicate, timeout=2.0):
    async def poll():
        while not predicate():
            await asyncio.sleep(0.001)
    await asyncio.wait_for(poll(), timeout)


class Robot:
    """The far end of the cable. Each connect builds a fresh FakeRobotClient,
    as RobotClient(addr) builds a fresh channel; while unreachable, building
    one raises UNAVAILABLE, as RobotClient's own get_state() does."""

    def __init__(self, reachable=True):
        self.reachable = reachable
        self.clients: list[FakeRobotClient] = []
        self.builds = 0

    def __call__(self):
        self.builds += 1
        if not self.reachable:
            raise FakeRpcError("UNAVAILABLE", "failed to connect to all addresses")
        client = FakeRobotClient()
        client._state = "balance_stand"
        self.clients.append(client)
        return client

    @property
    def client(self) -> FakeRobotClient:
        return self.clients[-1]


def make_adapter(robot, **kwargs):
    kwargs.setdefault("state_settle_s", 0)
    adapter = DobotAdapter(robot, **kwargs)
    changes = []
    adapter.add_link_listener(lambda up, reason: changes.append((up, reason)))
    return adapter, changes


def command(command_type, params=None):
    return Command(command_id=f"cmd-{command_type}", robot_id="robot-dev-01", type=command_type,
                   label=command_type, params=params, initiated_by="operator-1")


def sender_for(adapter, make_config, acks):
    return CommandSender(adapter, SafetyManager(make_config()), acks.append,
                         battery_percent_provider=lambda: 80.0)


async def drop_link(adapter, robot, failures=3):
    """The robot stops answering: `failures` polls fail UNAVAILABLE."""
    robot.client.fail_reads()
    for _ in range(failures):
        with pytest.raises(FakeRpcError):
            await adapter.get_telemetry_snapshot()


# --- detection -----------------------------------------------------------------


def test_only_unavailable_and_deadline_exceeded_are_transport_failures():
    assert is_transport_failure(FakeRpcError("UNAVAILABLE"))
    assert is_transport_failure(FakeRpcError("DEADLINE_EXCEEDED"))
    assert not is_transport_failure(FakeRpcError("INVALID_ARGUMENT"))
    assert not is_transport_failure(RuntimeError("no code at all"))


async def test_a_run_of_unavailable_reads_marks_the_link_down_and_closes_the_old_client():
    robot = Robot()
    adapter, changes = make_adapter(robot)
    await adapter.connect()
    old = robot.client

    await drop_link(adapter, robot, failures=2)
    assert adapter.link_up is True  # two in a row is not yet a dead link
    with pytest.raises(FakeRpcError):
        await adapter.get_sdk_state()  # any read counts, not only the poll

    assert adapter.link_up is False
    assert changes[1:] == [(False, changes[-1][1])] and "UNAVAILABLE" in changes[-1][1]
    await until(lambda: old.closed)
    # From now on nothing reaches the robot: refused at once, not after ~3 s.
    old.answer_reads()
    with pytest.raises(RobotLinkDown, match="robot link down: 3 reads in a row failed"):
        await adapter.get_telemetry_snapshot()


async def test_one_answer_resets_the_count_and_a_robot_saying_no_is_not_a_dead_link():
    robot = Robot()
    adapter, _ = make_adapter(robot)
    await adapter.connect()
    await drop_link(adapter, robot, failures=2)
    robot.client.answer_reads()
    await adapter.get_telemetry_snapshot()
    await drop_link(adapter, robot, failures=2)
    robot.client.fail_reads(FakeRpcError("INVALID_ARGUMENT", "bad request"))
    for _ in range(5):
        with pytest.raises(FakeRpcError):
            await adapter.get_sdk_state()
    assert adapter.link_up is True


async def test_a_stuck_read_marks_the_link_down_and_closing_the_channel_frees_it():
    """A TCP path that died without a reset: the read never fails, it never
    returns. The supervisor catches it by age, and closing the old client ends
    the RPC (CANCELLED), so its worker thread comes back."""
    robot = Robot()
    adapter, changes = make_adapter(robot, read_stuck_s=0.05)
    await adapter.connect()
    robot.reachable = False  # and no new connection gets through either
    robot.client.hold_reads()
    stuck = asyncio.ensure_future(adapter.get_telemetry_snapshot())
    await until(lambda: robot.client.reads_held == 1)

    supervisor = RobotLinkSupervisor(adapter, backoff_min_s=0.01, backoff_max_s=0.02,
                                     connect_timeout_s=1.0, poll_s=0.01)
    stop = asyncio.Event()
    task = asyncio.create_task(supervisor.run(stop))
    await until(lambda: not adapter.link_up)
    assert "no answer for" in changes[-1][1]
    with pytest.raises(FakeRpcError, match="CANCELLED"):
        await asyncio.wait_for(stuck, 1.0)
    stop.set()
    await asyncio.wait_for(task, 1.0)


# --- while down --------------------------------------------------------------------


async def test_while_down_commands_are_refused_no_connection_at_once(make_config):
    robot = Robot()
    adapter, _ = make_adapter(robot)
    await adapter.connect()
    acks = []
    sender = sender_for(adapter, make_config, acks)
    await drop_link(adapter, robot)
    builds = robot.builds

    result = await asyncio.wait_for(sender.handle_command(
        command("LINE_WALK", {"direction": "forward", "distance": 1.0})), 0.5)

    assert result.current_stage == "execution_failed"
    assert result.failure_reason == "REJECTED_NO_CONNECTION"
    assert robot.builds == builds  # a refusal asks nobody, and builds nothing
    assert robot.client.last_line_walk is None


async def test_a_motion_in_flight_when_the_link_drops_is_cancelled_not_kept(make_config):
    robot = Robot()
    adapter, _ = make_adapter(robot)
    await adapter.connect()
    acks = []
    sender = sender_for(adapter, make_config, acks)
    robot.client.stub.hold_motions()
    walk = asyncio.ensure_future(sender.handle_command(
        command("LINE_WALK", {"direction": "forward", "distance": 1.0})))
    await asyncio.to_thread(robot.client.stub.started.wait, 1.0)

    await drop_link(adapter, robot)

    result = await asyncio.wait_for(walk, 2.0)
    assert result.current_stage == "execution_failed"
    assert "cancelled by robot link down" in result.failure_reason
    assert robot.client.stub.calls[-1].cancelled is True


async def test_estop_while_down_still_tries_and_says_the_robot_did_not_get_it(make_config):
    robot = Robot()
    adapter, _ = make_adapter(robot)
    await adapter.connect()
    acks = []
    sender = sender_for(adapter, make_config, acks)
    await drop_link(adapter, robot)
    robot.reachable = False
    builds = robot.builds

    result = await asyncio.wait_for(sender.handle_command(command("ESTOP")), 2.0)

    assert robot.builds == builds + 1  # one try of its own, now
    assert sender._safety.estop_active is True  # the bridge's latch, regardless
    assert result.current_stage == "execution_failed"
    assert "NOT delivered to the robot" in result.failure_reason
    # And the latch then refuses the rest, as an E-Stop always does.
    walk = await sender.handle_command(command("LINE_WALK", {"direction": "forward", "distance": 1.0}))
    assert walk.failure_reason == "REJECTED_ESTOP"


async def test_estop_while_down_reaches_a_robot_that_is_back(make_config):
    robot = Robot()
    adapter, changes = make_adapter(robot)
    await adapter.connect()
    acks = []
    sender = sender_for(adapter, make_config, acks)
    await drop_link(adapter, robot)

    result = await asyncio.wait_for(sender.handle_command(command("ESTOP")), 2.0)

    assert result.current_stage == "execution_completed"
    assert len(robot.clients) == 2 and adapter.link_up is True
    assert robot.client.get_current_state_name() == "passive"  # `emergency` on the NEW client
    assert changes[-1] == (True, None)


# --- coming back -----------------------------------------------------------------


async def test_the_supervisor_brings_the_link_back_with_backoff_and_replays_nothing(make_config):
    robot = Robot()
    adapter, changes = make_adapter(robot)
    await adapter.connect()
    driver = VelocityDriver(adapter)
    await driver.set_velocity((0.2, 0.0, 0.0), "walk")
    first = robot.client
    assert len(first.stub.calls) == 1  # a drive held on the old channel

    builds = []
    original = robot.__call__

    class Flaky:
        """Unreachable for the first two tries after the drop."""
        def __call__(self):
            builds.append(1)
            if len(builds) <= 2:
                robot.builds += 1
                raise FakeRpcError("UNAVAILABLE")
            return original()

    adapter._client_factory = Flaky()
    supervisor = RobotLinkSupervisor(adapter, backoff_min_s=0.01, backoff_max_s=0.02,
                                     connect_timeout_s=1.0, poll_s=0.01)
    # main's listener stops the drive when the link goes down (make_robot_link_listener).
    adapter.add_link_listener(lambda up, reason: None if up else asyncio.ensure_future(driver.stop()))
    stop = asyncio.Event()
    task = asyncio.create_task(supervisor.run(stop))

    await drop_link(adapter, robot)
    await until(lambda: adapter.link_up)

    assert len(builds) == 3 and supervisor.failures == 0
    assert [up for up, _ in changes] == [True, False, True]
    second = robot.client
    assert second is not first
    # Nothing replayed: no stream opened on the new client, and the held drive
    # is over -- a top-up has nothing to re-issue.
    assert second.stub.calls == []
    assert await driver.top_up() is False
    assert second.stub.calls == []
    assert first.stub.calls[0].cancelled is True
    # The robot's state is read fresh from the new client.
    second._state = "stand_down"
    assert await adapter.get_sdk_state() == "stand_down"
    stop.set()
    await asyncio.wait_for(task, 1.0)


async def test_backoff_doubles_to_the_cap():
    supervisor = RobotLinkSupervisor(object(), backoff_min_s=1.0, backoff_max_s=10.0, connect_timeout_s=1.0)
    assert [supervisor.backoff_s(n) for n in (1, 2, 3, 4, 5, 9)] == [1.0, 2.0, 4.0, 8.0, 10.0, 10.0]


async def test_a_connect_that_never_answers_times_out_and_the_next_try_waits_on_the_same_one():
    release = threading.Event()
    built = []

    def factory():
        built.append(1)
        release.wait(5.0)
        return FakeRobotClient()

    adapter, _ = make_adapter(factory)
    assert await adapter.reconnect(0.05) is False
    assert "no answer from the robot within 0.05s" in adapter.link_down_reason
    assert await adapter.reconnect(0.05) is False
    assert len(built) == 1  # no second thread stuck behind the first
    release.set()
    assert await adapter.reconnect(1.0) is True
    assert len(built) == 1 and adapter.link_up is True


# --- starting with the robot unreachable --------------------------------------


async def test_the_bridge_can_start_with_the_robot_unreachable_and_connect_later():
    robot = Robot(reachable=False)
    adapter, changes = make_adapter(
        robot, dds_middleware_factory=lambda: FakePyDDSMiddleware(0))

    with pytest.raises(FakeRpcError):
        await adapter.connect()
    assert adapter.link_up is False and adapter.robot_type is None
    assert "UNAVAILABLE" in adapter.link_down_reason
    with pytest.raises(RobotLinkDown):
        await adapter.get_robot_config()
    # DDS is not gated on gRPC: main subscribes at startup either way.
    await adapter.subscribe_lower_state(lambda imu, motors, battery: None)

    supervisor = RobotLinkSupervisor(adapter, backoff_min_s=0.01, backoff_max_s=0.02,
                                     connect_timeout_s=1.0, poll_s=0.01)
    stop = asyncio.Event()
    task = asyncio.create_task(supervisor.run(stop))
    await until(lambda: supervisor.failures >= 2)
    assert adapter.link_retry_note is not None and "next try in" in adapter.link_down_reason
    robot.reachable = True
    await until(lambda: adapter.link_up)

    assert changes == [(True, None)]
    assert adapter.robot_type == "quad" and await adapter.get_robot_config() == "quad"
    assert robot.client.safety_ready_called is True  # the SIGINT lie-down, for the new client
    assert robot.client.safety_ready_thread is threading.main_thread()
    stop.set()
    await asyncio.wait_for(task, 1.0)


async def test_robot_type_is_kept_while_the_link_is_down():
    robot = Robot()
    adapter, _ = make_adapter(robot)
    await adapter.connect()
    await drop_link(adapter, robot)
    assert adapter.robot_type == "quad" and await adapter.get_robot_config() == "quad"
