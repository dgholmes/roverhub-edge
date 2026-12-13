"""main's wiring for reconnecting without a restart (tracker 2-02): what a robot
link change does, the broker reconnect's republish, and the start that no
longer needs the robot."""
import asyncio
import inspect

import main
from main import _LatestState, describe_robot_link, make_robot_link_listener


def _source():
    return inspect.getsource(main.run)


class _Adapter:
    def __init__(self, up=True, robot_type="quad", reason=None):
        self.link_up = up
        self.robot_type = robot_type
        self.link_down_reason = reason


class _Drive:
    def __init__(self):
        self.stops = 0

    async def stop(self):
        self.stops += 1


class _Legs:
    robot_type = None


def _listener(adapter):
    state, legs, drive = _LatestState(), _Legs(), _Drive()
    log = []

    async def heartbeat():
        log.append("heartbeat")

    on_change = make_robot_link_listener(
        adapter, state, legs, lambda: log.append("registration"), drive, heartbeat,
        lambda: log.append("status"))
    return on_change, state, legs, drive, log


async def test_link_down_stops_the_drive_and_says_so_at_once():
    on_change, state, legs, drive, log = _listener(_Adapter(up=False, reason="3 reads in a row failed"))
    state.sdk_connected = True
    on_change(False, "3 reads in a row failed")
    await asyncio.sleep(0)
    await asyncio.sleep(0)
    assert drive.stops == 1  # nothing held that a top-up could replay later
    assert state.sdk_connected is False  # the mission executor's guards read this
    assert log == ["status", "heartbeat"]
    assert "registration" not in log


async def test_link_up_learns_the_robot_type_and_registers_and_resumes_nothing():
    adapter = _Adapter(up=True, robot_type="wheel")
    on_change, state, legs, drive, log = _listener(adapter)
    on_change(True, None)
    await asyncio.sleep(0)
    assert legs.robot_type == "wheel"
    assert state.sdk_connected is True
    assert drive.stops == 0
    assert log == ["registration", "status", "heartbeat"]


def test_describe_robot_link_for_systemd_status():
    assert describe_robot_link(_Adapter(up=True, robot_type="quad")) == "robot link up (quad)"
    assert describe_robot_link(_Adapter(up=False, reason="not connected yet")) == (
        "robot link DOWN (not connected yet)")


def test_the_bridge_starts_with_the_robot_unreachable():
    source = _source()
    connect_at = source.index("await adapter.connect()")
    # Caught, logged, and the start goes on to the broker.
    assert source.rfind("try:", 0, connect_at) > source.rfind("\n\n", 0, connect_at)
    assert source.index("except Exception:", connect_at) < source.index("connection.connect()")
    # The registration waits for a known robot type.
    assert "if adapter.robot_type is not None:" in source
    assert "await adapter.get_robot_config()" not in source


def test_the_supervisor_runs_in_the_gather_and_both_listeners_are_wired():
    source = _source()
    gather = source[source.index("await asyncio.gather("):source.index("finally:")]
    assert "robot_link.run(drive_stop)" in gather
    assert "adapter.add_link_listener(make_robot_link_listener(" in source
    assert "connection.add_connect_listener(lambda: loop.call_soon_threadsafe(on_cloud_connected))" in source
    assert "cloud_connected_provider=lambda: connection.cloud_connected" in source
    # READY no longer waits for the robot, and says what the link is -- and,
    # since the connection modes (roverhub-mode), the broker and busy parts.
    assert "notifier.ready(last_status[0])" in source
    status_line = source[source.index("def status_line()"):source.index("def set_status()")]
    assert 'f"running: {describe_robot_link(adapter)}' in status_line
    assert "describe_connection(connection.cloud_connected, broker_host," in status_line
    assert "refresh_status(set_status, drive_stop)" in gather


def test_heartbeat_ticks_republish_only_while_the_broker_is_connected():
    """QoS 1 publishes made during an outage queue in paho and all go out on
    reconnect; the reconnect republishes registration and state itself."""
    source = _source()
    on_heartbeat = source[source.index("async def on_heartbeat("):source.index("def on_cloud_connected(")]
    guard_at = on_heartbeat.index("if connection.cloud_connected:")
    assert guard_at < on_heartbeat.index("publish_registration()") < on_heartbeat.index(
        "connection.publish_heartbeat(payload)")
    on_connected = source[source.index("def on_cloud_connected("):]
    on_connected = on_connected[:on_connected.index("\n\n")]
    assert "publish_registration()" in on_connected and "publish_state()" in on_connected
