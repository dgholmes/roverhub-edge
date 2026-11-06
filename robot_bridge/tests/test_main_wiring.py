"""main.py's wiring of the mission executor (spec 2026-10-29 sections 6.2,
6.4, 6.7, 7.4).

main.run() needs a robot and a broker, so the pieces it wires are extracted as
helpers and tested here against the real CommandSender, SafetyManager and
MissionExecutor (test_mission_integration.Bridge), with only the robot stubbed.
"""
import asyncio
import importlib

import main
from main import (
    BRIDGE_BOOT_ID,
    _LatestBattery,
    _LatestState,
    build_robot_view,
    build_state_update,
    make_executor_change_handler,
    make_idle_mission_active,
    make_idle_release,
    make_idle_while_down,
    make_reporter_factory,
    publish_state_if_known,
    shutdown_missions,
)
from run_reporter import RunReporter
from test_mission_integration import OPERATOR, OWNER, RUN, Bridge, settle, walk

NOW = "2026-10-29T00:00:00+00:00"


def _state(abstract_state="STAND"):
    s = _LatestState()
    if abstract_state is not None:
        s.update("balance_stand", abstract_state, "walk", "quad")
    return s


def _update(config, latest_state, bridge):
    return build_state_update(
        config, latest_state, "upright", bridge.safety.control_owner,
        bridge.executor.active_run, BRIDGE_BOOT_ID, NOW,
    )


class _Connection:
    def __init__(self):
        self.states = []
        self.run_events = []

    def publish_state(self, update):
        self.states.append(update)

    def publish_run_event(self, event):
        self.run_events.append(event)


# --- StateUpdate (section 7.4) ------------------------------------------------


async def test_state_update_carries_owner_active_run_and_boot_id(make_config):
    config = make_config()
    b = Bridge(make_config)
    await b.start(walk("a"))

    update = _update(config, _state(), b)

    assert update.control_owner == OWNER
    assert update.active_run is not None and update.active_run.run_id == RUN
    assert update.active_run.status == "running"
    assert update.bridge_boot_id == BRIDGE_BOOT_ID
    assert update.abstract_state == "STAND" and update.sdk_state == "balance_stand"
    assert update.posture == "upright" and update.updated_at == NOW
    assert update.leg_config == "unknown"
    assert update.robot_id == config.robot_id and update.site_id == config.site_id


def test_state_update_carries_leg_config(make_config):
    update = build_state_update(
        make_config(), _state(), "upright", None, None, BRIDGE_BOOT_ID, NOW, "x",
    )
    assert update.leg_config == "x"


async def test_state_update_with_no_run_and_no_owner(make_config):
    b = Bridge(make_config)
    update = _update(make_config(), _state(), b)
    assert update.control_owner is None and update.active_run is None
    assert update.bridge_boot_id == BRIDGE_BOOT_ID


def test_boot_id_is_random_hex_and_stable_for_the_process():
    assert len(BRIDGE_BOOT_ID) == 32
    int(BRIDGE_BOOT_ID, 16)
    # One per process: reconnects and later lookups see the same id.
    assert importlib.import_module("main").BRIDGE_BOOT_ID == BRIDGE_BOOT_ID


def test_publish_state_waits_for_a_first_real_state():
    conn = _Connection()
    built = []
    assert publish_state_if_known(conn, _state(None), lambda: built.append(1)) is False
    assert conn.states == [] and built == []
    assert publish_state_if_known(conn, _state(), lambda: "update") is True
    assert conn.states == ["update"]


async def test_executor_changes_republish_state(make_config):
    """The executor's on_change, wired as main.py wires it, republishes the
    retained state, so a browser sees active_run and the owner change."""
    config = make_config()
    conn = _Connection()
    latest = _state()
    b = Bridge(make_config)
    b.executor._on_change = lambda: publish_state_if_known(
        conn, latest, lambda: _update(config, latest, b))

    await b.start(walk("a"))
    assert conn.states, "starting a run must publish state"
    assert conn.states[-1].active_run.status == "running"
    assert conn.states[-1].control_owner == OWNER

    await b.send("TAKE_CONTROL", OPERATOR)
    assert conn.states[-1].active_run.status == "paused"
    assert conn.states[-1].control_owner == OPERATOR

    await b.send("STOP_MISSION", OPERATOR, {"run_id": RUN})
    await b.executor.wait_idle()
    assert conn.states[-1].active_run is None


# --- RobotView (section 6.2 conditions) ---------------------------------------


def test_robot_view_reads_the_bridges_own_state():
    latest = _state("MANUAL")
    latest.obstacle_avoidance = True
    latest.sdk_connected = True
    battery = _LatestBattery()
    battery.update(42.0)

    view = build_robot_view(latest, battery, "fallen")

    assert view.sdk_connected is True
    assert view.abstract_state == "MANUAL" and view.sdk_state == "balance_stand"
    assert view.posture == "fallen"
    assert view.battery_percent == 42.0
    assert view.obstacle_avoidance is True


def test_robot_view_before_anything_is_known_is_never_fine():
    """An unknown reading is never "fine": nothing heard yet reads as
    disconnected, with battery and avoidance unknown."""
    view = build_robot_view(_LatestState(), _LatestBattery(), "unknown")
    assert view.sdk_connected is False
    assert view.abstract_state is None and view.sdk_state is None
    assert view.battery_percent is None and view.obstacle_avoidance is None
    assert view.posture == "unknown"


# --- Idle power-down (section 6.4) --------------------------------------------


async def test_idle_release_while_paused_ends_the_run_powered_down(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    await b.send("TAKE_CONTROL", OPERATOR)
    assert b.executor.active_run.status == "paused"

    make_idle_release(b.safety, b.executor)()
    await settle()
    await b.executor.wait_idle()

    assert b.safety.control_owner is None
    assert b.executor.active_run is None
    assert b.ended() == ("aborted", "poweredDown")


async def test_idle_release_never_releases_a_missions_own_hold(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    assert b.safety.control_owner == OWNER

    make_idle_release(b.safety, b.executor)()
    await settle()

    assert b.safety.control_owner == OWNER
    assert b.executor.active_run is not None and b.executor.executing
    assert "run_ended" not in b.kinds()


async def test_idle_release_with_no_run_just_releases(make_config):
    b = Bridge(make_config)
    b.safety.acquire_control(OPERATOR)
    make_idle_release(b.safety, b.executor)()
    assert b.safety.control_owner is None


async def test_idle_is_suspended_while_executing_or_while_a_mission_holds_control(make_config):
    b = Bridge(make_config)
    active = make_idle_mission_active(b.safety, b.executor)
    assert active() is False

    await b.start(walk("a"))
    assert active() is True

    await b.send("TAKE_CONTROL", OPERATOR)
    assert active() is False  # paused: the operator is driving, the timer applies

    # Belt and braces: a mission's hold suspends it even if `executing` lags.
    b.safety.acquire_control("mission:other")
    assert active() is True


async def test_a_stale_mission_hold_with_no_run_does_not_suspend_idle(make_config):
    """Otherwise a mission hold left behind with no run would keep idle
    suspended forever, and the robot would never be lowered."""
    b = Bridge(make_config)
    b.safety.acquire_control("mission:gone")
    assert b.executor.active_run is None
    assert make_idle_mission_active(b.safety, b.executor)() is False


# --- Reporter factory and shutdown --------------------------------------------


async def test_reporter_factory_publishes_live_and_uploads_to_the_cloud_api(make_config, monkeypatch):
    config = make_config(cloud_api_key="k-1")
    conn = _Connection()
    uploads = []
    monkeypatch.setattr(main, "post_run_events",
                        lambda url, rid, evs, api_key="": uploads.append((url, rid, [e.kind for e in evs], api_key)))

    reporter = make_reporter_factory(config, conn, lambda: NOW)("r9")
    assert isinstance(reporter, RunReporter)
    reporter.emit("run_started")
    assert [e.kind for e in conn.run_events] == ["run_started"]
    assert conn.run_events[0].at == NOW
    assert await reporter.flush_once() is True
    assert uploads == [(config.cloud_api_url, "r9", ["run_started"], "k-1")]


async def test_shutdown_ends_an_active_run_as_bridge_restarted_without_waiting_for_the_cloud(make_config):
    """A run active at shutdown is ended failed/bridgeRestarted, and shutdown
    does not wait on the flush loop, which with the cloud down never ends."""
    b = Bridge(make_config)

    def upload_fails(rid, evs):
        raise OSError("cloud unreachable")

    b.executor._reporter_factory = lambda run_id: RunReporter(
        run_id, b.events.append, upload_fails, lambda: NOW)
    await b.start(walk("a"))

    await asyncio.wait_for(shutdown_missions(b.executor, timeout_s=1.0), timeout=3.0)

    assert b.ended() == ("failed", "bridgeRestarted")
    assert b.executor.active_run is None
    assert b.safety.control_owner is None


async def test_shutdown_ends_a_paused_run_too(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    await b.send("TAKE_CONTROL", OPERATOR)

    await asyncio.wait_for(shutdown_missions(b.executor, timeout_s=1.0), timeout=3.0)

    assert b.ended() == ("failed", "bridgeRestarted")
    # The operator's hold is theirs; shutdown does not take it.
    assert b.safety.control_owner == OPERATOR


async def test_shutdown_with_no_run_is_a_no_op(make_config):
    b = Bridge(make_config)
    await asyncio.wait_for(shutdown_missions(b.executor, timeout_s=1.0), timeout=3.0)
    assert b.events == []


async def test_a_deadman_release_then_idle_power_down_ends_the_run_powered_down(make_config):
    """Final review C2 / spec 6.4: a release without resume_run leaves the run
    paused with nobody holding control; idle power-down then ends it."""
    b = Bridge(make_config)
    await b.start(walk("a"), walk("b"))
    await b.send("TAKE_CONTROL", OPERATOR)
    await b.send("RELEASE_CONTROL", OPERATOR)  # the console's 60 s deadman
    assert b.executor.active_run.status == "paused"
    assert b.safety.control_owner is None
    # Paused with no owner: the idle timer applies.
    assert make_idle_mission_active(b.safety, b.executor)() is False

    make_idle_release(b.safety, b.executor)()
    await settle()
    await b.executor.wait_idle()

    assert b.ended() == ("aborted", "poweredDown")
    assert b.executor.active_run is None
    assert len(b.adapter.line_walk_calls) == 1


async def test_idle_with_the_robot_already_down_ends_a_paused_run(make_config):
    """A wheel robot's release goes to `ready`: idle then finds it already
    down and powers nothing down, but a paused run must still end
    poweredDown, and the operator's hold (if any) is left alone."""
    b = Bridge(make_config)
    await b.start(walk("a"))
    await b.send("TAKE_CONTROL", OPERATOR)

    make_idle_while_down(b.executor)()
    await settle()
    await b.executor.wait_idle()

    assert b.ended() == ("aborted", "poweredDown")
    assert b.safety.control_owner == OPERATOR


async def test_idle_while_down_leaves_a_running_run_alone(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    make_idle_while_down(b.executor)()
    await settle()
    assert b.executor.executing and "run_ended" not in b.kinds()
    b.adapter.finish_walk()
    await b.executor.wait_idle()


# --- Final review M6: control_owner is published whenever it changes ---------


async def test_take_and_release_control_publish_state_at_once(make_config):
    """Spec 7.4: control_owner is published whenever it changes, not on the
    next 5 s heartbeat. Wired as main.py wires it."""
    config = make_config()
    conn = _Connection()
    latest = _state()
    b = Bridge(make_config)
    publish = lambda: publish_state_if_known(conn, latest, lambda: _update(config, latest, b))
    b.safety.on_control_change = publish
    b.executor._on_change = publish

    await b.send("TAKE_CONTROL", OPERATOR)
    assert conn.states and conn.states[-1].control_owner == OPERATOR

    await b.send("RELEASE_CONTROL", OPERATOR)
    assert conn.states[-1].control_owner is None

    await b.start(walk("a"))
    assert conn.states[-1].control_owner == OWNER
    await b.send("TAKE_CONTROL", OPERATOR)
    assert conn.states[-1].control_owner == OPERATOR
    assert conn.states[-1].active_run.status == "paused"
    await b.send("RELEASE_CONTROL", OPERATOR, {"resume_run": True})
    await settle()
    assert conn.states[-1].control_owner == OWNER
    assert conn.states[-1].active_run.status == "running"
    b.adapter.finish_walk()
    await b.executor.wait_idle()
    await settle()
    assert conn.states[-1].control_owner is None and conn.states[-1].active_run is None


def test_main_wires_control_changes_to_the_state_publish():
    """main.run() hands SafetyManager the same publish the executor uses."""
    import inspect
    source = inspect.getsource(main.run)
    assert "safety.on_control_change = publish_state" in source


# --- AUTO_MISSION for the whole of a run (2026-10-30) -------------------------


class _Lights:
    def __init__(self):
        self.seen = []

    def update(self, abstract_state):
        self.seen.append(abstract_state)


async def test_a_run_starting_pausing_and_ending_republishes_the_recomputed_abstract_state(make_config):
    """Wired as main.run() wires it: the robot stays standing in balance_stand
    throughout, so only the executor's on_change can move the abstract state."""
    from telemetry_reader import TelemetryReader
    from test_telemetry_reader import _StubAdapter, _snapshot

    config = make_config()
    conn = _Connection()
    latest = _LatestState()
    lights = _Lights()
    b = Bridge(make_config)

    reader = TelemetryReader(
        _StubAdapter([_snapshot(current_state="balance_stand")]), config, lambda f: None,
        on_state_change=None, mission_active_provider=lambda: b.executor.executing,
    )
    await reader.poll_once()
    # What the poll loop would have published before any run.
    latest.update(*reader.refresh_abstract_state())
    assert latest.abstract_state == "STAND"

    def publish():
        publish_state_if_known(conn, latest, lambda: _update(config, latest, b))

    b.executor._on_change = make_executor_change_handler(lambda: reader, latest, lights, publish)

    await b.start(walk("a"))
    assert conn.states[-1].abstract_state == "AUTO_MISSION"
    assert lights.seen[-1] == "AUTO_MISSION"

    await b.send("TAKE_CONTROL", OPERATOR)  # pauses the run
    assert conn.states[-1].abstract_state == "STAND"

    await b.send("STOP_MISSION", OPERATOR, {"run_id": RUN})
    await b.executor.wait_idle()
    assert conn.states[-1].abstract_state == "STAND"
    assert conn.states[-1].active_run is None


# --- DRIVE channel (/joy or gRPC) --------------------------------------------


def _recording_spawner(spawned):
    def spawn_joy_publisher(python, cyclonedds_home, domain_id):
        spawned.append((python, cyclonedds_home, domain_id))

        async def spawn():
            raise RuntimeError("no child in tests")

        return spawn

    return spawn_joy_publisher


async def test_grpc_channel_spawns_no_joy_publisher(make_config, monkeypatch):
    spawned = []
    monkeypatch.setattr(main, "spawn_joy_publisher", _recording_spawner(spawned))

    drive, link = await main.build_drive_channel(
        make_config(drive_channel="grpc"), object(), lambda: "quad")

    assert spawned == [] and link is None
    assert drive.mode == "grpc"


async def test_auto_channel_builds_the_joy_publisher_with_this_python(make_config, monkeypatch):
    import sys
    spawned = []
    monkeypatch.setattr(main, "spawn_joy_publisher", _recording_spawner(spawned))

    drive, link = await main.build_drive_channel(
        make_config(drive_channel="auto", joy_cyclonedds_home="/opt/dds", dds_domain_id=4), object(), lambda: "quad")

    assert spawned == [(sys.executable, "/opt/dds", 4)]
    assert drive.mode == "auto"
    # Unstarted: run() starts it inside the try that closes it.
    assert link.unavailable_reason() == "joy publisher not started"
    await link.start()
    assert link.unavailable_reason().startswith("joy publisher failed to start")
    await link.close()


def test_main_hands_the_drive_channel_to_the_sender_and_closes_the_link():
    import inspect
    source = inspect.getsource(main.run)
    assert "velocity_driver=drive" in source
    assert "drive.run_watchdog(drive_stop)" in source
    assert "await close_drive(drive, joy_link)" in source
    # The child is spawned only inside the try whose finally closes it.
    gather_at = source.index("await asyncio.gather(")
    assert source.rfind("try:", 0, gather_at) < source.index("await joy_link.start()") < gather_at


async def test_close_drive_lets_the_rest_frames_out_before_killing_the_child():
    order = []

    class Drive:
        async def stop(self):
            order.append("stop")

        async def wait_until_rested(self):
            await asyncio.sleep(0)
            order.append("rested")

    class Link:
        async def close(self):
            order.append("close")

    await main.close_drive(Drive(), Link())
    assert order == ["stop", "rested", "close"]


async def test_close_drive_closes_the_link_even_if_stopping_fails():
    closed = []

    class Drive:
        async def stop(self):
            raise RuntimeError("boom")

    class Link:
        async def close(self):
            closed.append(True)

    await main.close_drive(Drive(), Link())
    assert closed == [True]
