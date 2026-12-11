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
    assert view.state_age_s is None  # never refreshed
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
        make_config(drive_channel="grpc"), object(), lambda: "quad", lambda: False)

    assert spawned == [] and link is None
    assert drive.mode == "grpc"


async def test_auto_channel_builds_the_joy_publisher_with_this_python(make_config, monkeypatch):
    import sys
    spawned = []
    monkeypatch.setattr(main, "spawn_joy_publisher", _recording_spawner(spawned))

    drive, link = await main.build_drive_channel(
        make_config(drive_channel="auto", joy_cyclonedds_home="/opt/dds", dds_domain_id=4), object(), lambda: "quad",
        lambda: False)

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


# --- Tap-to-walk (Task 8): nav behind NAV_ENABLED ------------------------------


def _nav_spawner(spawned):
    def spawn_nav_relay(python, domain_id, max_speed_mps, scan_hz, idle_relocalise, walk_check):
        spawned.append((python, domain_id, max_speed_mps, scan_hz, idle_relocalise, walk_check))

        async def spawn():
            raise RuntimeError("no child in tests")

        return spawn

    return spawn_nav_relay


def test_nav_disabled_builds_no_nav_link(make_config, monkeypatch):
    """An un-updated device: nothing spawned, and dead reckoning stays."""
    spawned = []
    monkeypatch.setattr(main, "spawn_nav_relay", _nav_spawner(spawned))
    assert main.build_nav_link(make_config()) == (None, None)
    assert spawned == []
    assert isinstance(main.build_position_provider(None), main.DeadReckoningPositionProvider)


def test_nav_enabled_off_joy_spawns_nothing_and_says_why(make_config, monkeypatch):
    """Under auto an unusable /joy would fall back to gRPC silently: nav fails
    loudly instead -- every goal refused with this reason, the bridge still up."""
    spawned = []
    monkeypatch.setattr(main, "spawn_nav_relay", _nav_spawner(spawned))
    link, reason = main.build_nav_link(make_config(nav_enabled=True, drive_channel="auto"))
    assert link is None and spawned == []
    assert "DRIVE_CHANNEL=joy" in reason and "'auto'" in reason


async def test_nav_enabled_wires_one_clock_through_link_supervisor_and_position(make_config, monkeypatch):
    import time

    from drive_channel import DriveChannel
    from joy_driver import JoyDriver
    from nav_goals import NavGoalController
    from position_provider import AmclPositionProvider
    from test_joy_driver import FakeAdapter, FakeLink
    from velocity_driver import VelocityDriver

    spawned = []
    monkeypatch.setattr(main, "spawn_nav_relay", _nav_spawner(spawned))
    config = make_config(nav_enabled=True, drive_channel="joy", nav_python="/usr/bin/python3",
                         dds_domain_id=3, nav_max_speed_mps=0.4, nav_cmd_vel_stale_ms=250,
                         nav_silent_goal_s=50.0, nav_scan_stale_ms=750, nav_scan_hz=1.5)
    link, reason = main.build_nav_link(config)
    # NAV_SCAN_HZ reaches the child, which alone decides whether to send scans;
    # idle re-localising and the walk check are on unless NAV_IDLE_RELOCALISE /
    # NAV_WALK_CHECK turn them off.
    assert reason is None and spawned == [("/usr/bin/python3", 3, 0.4, 1.5, True, True)]
    assert link._clock is main.NAV_CLOCK is time.monotonic

    position = main.build_position_provider(link)
    assert isinstance(position, AmclPositionProvider)
    assert position._clock is main.NAV_CLOCK  # monotonic, like PoseSample.captured_at

    joy = JoyDriver(FakeLink(), FakeAdapter([]), 2.0)
    drive = DriveChannel(VelocityDriver(object()), joy, "joy", lambda: "quad", fallen=lambda: False)
    from safety_manager import SafetyManager
    safety = SafetyManager(config)
    latest = _LatestState()
    battery = _LatestBattery()
    seen = []
    gate = main.build_zone_gate("", config.nav_map_id, config.nav_zone_margin_m)
    nav = main.build_nav_controller(config, link, drive, safety, position, latest, battery.read, seen.append,
                                    zone_gate=gate)

    assert isinstance(nav, NavGoalController)
    sup = nav.supervisor
    assert sup._zone_check.__self__ is gate and sup._zone_check.__func__ is type(gate).check
    assert sup._clock is main.NAV_CLOCK
    assert sup._joy is joy and sup._drive is drive and sup._state is latest
    assert sup._battery == battery.read and sup._position is position and sup._safety is safety
    assert sup._stale_s == 0.25
    assert sup._scan_stale_s == 0.75  # NAV_SCAN_STALE_MS reaches the gate
    assert nav._clock is main.NAV_CLOCK and nav._silent_goal_s == 50.0
    assert nav._resume_wait_s == 15.0  # NAV_RESUME_WAIT_S's default
    await link.close()


def test_a_walk_check_stop_is_resent_through_the_senders_nav_goto_path():
    """run() wires the resend after the sender exists (nav_goals RE-CHECKING
    THE POSITION); without nav there is nothing to wire."""
    class _Nav:
        on_resume = None
        on_auto_resolve = None

    class _Sender:
        async def resend_nav_goal(self, goal_id, goal, initiated_by, *, robot_id=""):
            return robot_id

        async def auto_resolve_nav(self, goal_id, option_id, initiated_by, *, robot_id=""):
            return robot_id

    nav, sender = _Nav(), _Sender()
    main.attach_nav_resume(nav, sender, "robot-7")
    assert nav.on_resume.func == sender.resend_nav_goal
    assert nav.on_resume.keywords == {"robot_id": "robot-7"}
    # a stuck walk's "auto" answer goes the same way (0.0.27)
    assert nav.on_auto_resolve.func == sender.auto_resolve_nav
    assert nav.on_auto_resolve.keywords == {"robot_id": "robot-7"}
    main.attach_nav_resume(None, sender, "robot-7")  # nav off: a no-op
    import inspect
    source = inspect.getsource(main.run)
    assert "attach_nav_resume(nav, sender, config.robot_id)" in source


async def test_nav_idle_relocalise_off_reaches_the_child(make_config, monkeypatch):
    spawned = []
    monkeypatch.setattr(main, "spawn_nav_relay", _nav_spawner(spawned))
    config = make_config(nav_enabled=True, drive_channel="joy", nav_idle_relocalise=False)
    link, reason = main.build_nav_link(config)
    assert reason is None and spawned[0][4] is False and spawned[0][5] is True
    await link.close()


async def test_nav_walk_check_off_reaches_the_child_and_the_supervisor(make_config, monkeypatch):
    spawned = []
    monkeypatch.setattr(main, "spawn_nav_relay", _nav_spawner(spawned))
    config = make_config(nav_enabled=True, drive_channel="joy", nav_walk_check=False)
    link, reason = main.build_nav_link(config)
    assert reason is None and spawned[0][5] is False
    await link.close()
    import inspect
    assert "walk_check=config.nav_walk_check" in inspect.getsource(main.build_nav_controller)


def test_main_builds_one_zone_gate_from_config_and_hands_it_to_both(make_config):
    """The supervisor (walking) and the sender (NAV_GOTO's goal point) judge
    the same zones: one gate, built only when nav is, from NAV_ZONES_FILE,
    NAV_MAP_ID and NAV_ZONE_MARGIN_M."""
    import inspect
    source = inspect.getsource(main.run)
    build = "zone_gate = build_zone_gate(config.nav_zones_file, config.nav_map_id, config.nav_zone_margin_m)"
    assert source.count(build) == 1
    # Only inside the nav block: with nav off nothing is built or logged.
    assert source.index("if nav_link is not None:") < source.index(build) < source.index("nav = build_nav_controller(")
    assert "zone_gate = None" in source
    assert "zone_gate=zone_gate" in source[source.index("nav = build_nav_controller("):source.index("sender = CommandSender(")]
    sender_call = source[source.index("sender = CommandSender("):]
    assert "nav_zone_gate=zone_gate" in sender_call[:sender_call.index(")\n")]


def test_build_nav_controller_requires_the_zone_gate(make_config):
    import inspect
    parameter = inspect.signature(main.build_nav_controller).parameters["zone_gate"]
    assert parameter.default is inspect.Parameter.empty


def test_state_update_carries_the_nav_goal_from_latest_state(make_config):
    """The backend replaces nav_goal on every /state, so every publish --
    the heartbeat republish included -- must carry the current one."""
    from shared.schemas.robot_state import NavGoalStatus

    latest = _state()
    assert build_state_update(make_config(), latest, "upright", None, None, BRIDGE_BOOT_ID, NOW).nav_goal is None
    latest.nav_goal = NavGoalStatus(goal_id="g1", x_m=1.0, y_m=2.0, map_id="m", state="aborted",
                                    reason="nav2_aborted", updated_at=NOW)
    update = build_state_update(make_config(), latest, "upright", None, None, BRIDGE_BOOT_ID, NOW)
    assert update.nav_goal == latest.nav_goal


def test_nav_status_changes_land_on_latest_state_and_publish():
    from shared.schemas.robot_state import NavGoalStatus

    latest = _state()
    published = []
    on_status = main.make_nav_status_handler(latest, lambda: published.append(latest.nav_goal))
    status = NavGoalStatus(goal_id="g1", x_m=1.0, y_m=2.0, map_id="m", state="active", updated_at=NOW)
    on_status(status)
    assert latest.nav_goal == status and published == [status]


async def test_idle_is_suspended_while_a_nav_goal_walks(make_config):
    """Idle power-down would lie the robot down and release nav's hold mid-walk."""

    class Nav:
        active = False

    b = Bridge(make_config)
    nav = Nav()
    active = make_idle_mission_active(b.safety, b.executor, nav)
    assert active() is False
    nav.active = True
    assert active() is True


def test_main_wires_nav_into_the_sender_and_closes_it_first():
    import inspect
    source = inspect.getsource(main.run)
    assert "nav_link, nav_off_reason = build_nav_link(config)" in source
    assert "position = build_position_provider(nav_link)" in source
    assert "nav=nav" in source and "nav_unavailable_reason=nav_off_reason" in source
    assert "position_provider=position" in source
    assert "make_idle_mission_active(safety, executor, nav)" in source
    gather_at = source.index("await asyncio.gather(")
    # The child is started INSIDE the gather (final review M4), which is inside
    # the try whose finally closes it -- never awaited ahead of the heartbeat.
    assert "await nav_link.start()" not in source
    nav_at = source.index("*nav_coroutines(nav, nav_link, drive_stop)")
    assert source.rfind("try:", 0, gather_at) < gather_at < nav_at
    # The goal is cancelled before the drive is rested and the /joy child closed.
    assert source.index("await close_nav(nav, nav_link)") < source.index("await close_drive(drive, joy_link)")


async def test_close_nav_ends_the_goal_then_closes_the_child():
    order = []

    class Nav:
        async def stop(self, state, reason):
            order.append(("stop", state, reason))

    class Link:
        async def close(self):
            order.append(("close",))

    await main.close_nav(Nav(), Link())
    assert order == [("stop", "canceled", "bridge_stopping"), ("close",)]
    await main.close_nav(None, None)  # nav off: nothing to do


async def test_close_nav_closes_the_child_even_if_stopping_fails():
    closed = []

    class Nav:
        async def stop(self, state, reason):
            raise RuntimeError("boom")

    class Link:
        async def close(self):
            closed.append(True)

    await main.close_nav(Nav(), Link())
    assert closed == [True]


# --- final review M4: the relay child starts inside the gather -----------------


async def test_a_slow_nav_child_start_does_not_hold_up_the_bridges_loops():
    """nav_link.start() can wait READY_TIMEOUT_S (15 s). Until the gather begins
    there is no heartbeat, no telemetry and no drive watchdog, while commands
    are already arriving -- so the start is one of the gathered coroutines."""
    from main import nav_coroutines

    started, release = asyncio.Event(), asyncio.Event()
    ran = []

    class Link:
        async def start(self):
            started.set()
            await release.wait()
            ran.append("link ready")

    class Supervisor:
        async def run(self, stop):
            ran.append("supervisor")
            await stop.wait()

    class Nav:
        supervisor = Supervisor()

        async def run(self, stop):
            ran.append("nav check")
            await stop.wait()

    stop = asyncio.Event()

    async def heartbeat():
        await started.wait()
        ran.append("heartbeat")
        release.set()
        stop.set()

    await asyncio.wait_for(asyncio.gather(heartbeat(), *nav_coroutines(Nav(), Link(), stop)), 1.0)
    # The heartbeat and both nav loops ran while the child was still coming up.
    assert ran.index("heartbeat") < ran.index("link ready")
    assert {"supervisor", "nav check"} <= set(ran[:ran.index("link ready")])


def test_nav_coroutines_with_nav_off_is_empty():
    from main import nav_coroutines

    assert nav_coroutines(None, None, asyncio.Event()) == []


# ---- the bridge's position on the wire (2026-11-10) --------------------------


def _telemetry_frame():
    from shared.schemas.telemetry import TelemetryFrame

    zero = (0.0, 0.0, 0.0)
    return TelemetryFrame(
        robot_id="rover-jetson", site_id="site-dev", robot_type="quad",
        pos_body=(-0.95, -3.60, 0.43), vel_body=zero, acc_body=zero, omega_body=zero, ori_body=zero,
        jpos_leg=[0.0] * 12, jvel_leg=[0.0] * 12, jtau_leg=[0.0] * 12, grf_left=zero, grf_right=zero,
        speed_ratio=50, battery_percent=80.0, obstacle_avoidance_enabled=True,
        grpc_freshness="live", captured_at="2026-11-10T08:00:00Z",
    )


class _FixedProvider:
    def __init__(self, position):
        self.position = position

    def get_position(self):
        return self.position


def test_with_position_puts_the_providers_answer_on_the_frame():
    """Until 2026-11-10 AMCL's map pose never left the bridge: the console drew
    raw pos_body as dead_reckoning and tap-to-walk refused every goal."""
    from shared.schemas.robot_state import RobotPosition

    pos = RobotPosition(
        x_m=-0.94, y_m=-3.70, heading_deg=66.3, provider="slam", quality="localized",
        accuracy_m=0.47, freshness="live", updated_at="2026-11-10T08:00:00Z",
    )
    frame = main.with_position(_telemetry_frame(), _FixedProvider(pos))
    assert frame.position == pos
    assert frame.pos_body == (-0.95, -3.60, 0.43)  # raw odometry untouched


def test_with_position_never_costs_the_frame():
    """It runs on the unguarded 10 Hz telemetry path: a provider that raises
    must not stop telemetry, only leave the position off."""

    class Broken:
        def get_position(self):
            raise RuntimeError("boom")

    frame = main.with_position(_telemetry_frame(), Broken())
    assert frame.position is None
    assert frame.robot_id == "rover-jetson"



# --- _LatestState's age (2026-11-10 audit) -----------------------------------


def test_robot_view_carries_the_states_age(monkeypatch):
    clock = {"t": 50.0}
    monkeypatch.setattr(main, "NAV_CLOCK", lambda: clock["t"])
    latest = _state("MANUAL")
    latest.mark_refreshed(50.0)
    assert build_robot_view(latest, _LatestBattery(), "upright").state_age_s == 0.0
    clock["t"] = 51.5
    assert build_robot_view(latest, _LatestBattery(), "upright").state_age_s == 1.5


def test_a_live_battery_source_is_never_overwritten_by_a_polled_frame():
    """Audit follow-up: the battery is DDS, read through the adapter's own
    5 s age rule. Taken from each telemetry frame, a failed gRPC poll kept
    re-serving the last snapshot's value, so the run's batteryUnknown rule
    could never fire while gRPC was down. With a source, frames cannot touch it."""
    live = {"pct": 61.0}
    battery = _LatestBattery(lambda: live["pct"])
    battery.update(80.0)  # what a (possibly frozen) frame carries
    assert battery.read() == 61.0
    live["pct"] = None  # the DDS reading aged out
    battery.update(80.0)
    assert battery.read() is None


def test_a_new_latest_state_has_never_been_refreshed():
    assert _LatestState().refreshed_at is None


async def test_build_drive_channel_hands_the_fall_check_to_the_channel(make_config):
    drive, _link = await main.build_drive_channel(
        make_config(drive_channel="grpc"), object(), lambda: "quad", lambda: True)
    assert drive._fallen() is True


import pytest  # noqa: E402


# --- route missions (0.0.16): a blocked run, ended by idle ---------------------


class _BlockedExecutor:
    """The executor surface idle reads: a run paused as blocked, or not."""

    def __init__(self, paused_for):
        from shared.schemas.bridge_status import ActiveRun
        self.active_run = ActiveRun(run_id="r1", status="paused", started_at="t", paused_for=paused_for)
        self.aborts = []

    def abort(self, reason):
        self.aborts.append(reason)


@pytest.mark.parametrize("paused_for, reason", [
    ("blocked", "blocked"), ("operator", "poweredDown"), (None, "poweredDown"),
])
def test_idle_ends_a_blocked_run_blocked_and_any_other_pause_powered_down(make_config, paused_for, reason):
    from safety_manager import SafetyManager
    safety = SafetyManager(make_config())
    executor = _BlockedExecutor(paused_for)
    make_idle_release(safety, executor)()
    assert executor.aborts == [reason]
    executor = _BlockedExecutor(paused_for)
    make_idle_while_down(executor)()
    assert executor.aborts == [reason]


def test_idle_ends_estop_pause_with_reason_estop(make_config):
    """An E-Stopped run nobody resumes still ends `estop`, as it did before
    E-Stop paused runs (2026-11-26). Idle counts from the ESTOP, and ends it
    under the latch too (2026-12-10; IdleMonitor calls on_idle_while_down)."""
    from safety_manager import SafetyManager
    safety = SafetyManager(make_config())
    executor = _BlockedExecutor("estop")
    make_idle_release(safety, executor)()
    assert executor.aborts == ["estop"]
    executor = _BlockedExecutor("estop")
    make_idle_while_down(executor)()
    assert executor.aborts == ["estop"]


# --- the /joy closed loop's measurement (joy_trim.py, 2026-11-11) ---------------


async def test_build_drive_channel_hands_the_measured_speed_to_joy(make_config, monkeypatch):
    spawned = []
    monkeypatch.setattr(main, "spawn_joy_publisher", _recording_spawner(spawned))

    def measured():
        return None

    drive, _link = await main.build_drive_channel(
        make_config(drive_channel="joy"), object(), lambda: "quad", lambda: False, measured)
    assert drive.joy._measured is measured and drive.joy._loop is not None


async def test_closed_loop_off_or_nav_off_leaves_joy_open_loop(make_config, monkeypatch):
    monkeypatch.setattr(main, "spawn_joy_publisher", _recording_spawner([]))
    off, _ = await main.build_drive_channel(
        make_config(drive_channel="joy", joy_closed_loop="off"), object(), lambda: "quad",
        lambda: False, lambda: None)
    no_nav, _ = await main.build_drive_channel(
        make_config(drive_channel="joy"), object(), lambda: "quad", lambda: False)
    assert off.joy._loop is None and no_nav.joy._loop is None


# --- Low-level DDS with the robot off (2026-11-12) -----------------------------


async def test_retry_until_started_keeps_trying_with_backoff_then_stops():
    """With the robot off, PyDDSMiddleware cannot create its participant: the
    start is retried, 5 s doubling to 30 s, and the retry ends once it works."""
    waits, calls = [], []

    async def sleep(seconds):
        waits.append(seconds)

    async def start():
        calls.append(1)
        if len(calls) < 4:
            raise RuntimeError("Could not create DomainParticipant")

    await main.retry_until_started(start, "low-level DDS", sleep=sleep)
    assert len(calls) == 4
    assert waits == [5.0, 10.0, 20.0, 30.0]


def test_a_failed_low_level_start_is_retried_in_the_gather_not_raised():
    import inspect
    source = inspect.getsource(main.run)
    assert "await start_low_level()" in source
    assert "low_level_retry = retry_until_started(start_low_level" in source
    assert "*([low_level_retry] if low_level_retry is not None else [])" in source


def test_the_lidar_calibration_asks_the_mission_run_not_just_control():
    """2026-11-24: a paused run holds no control for a moment after an
    operator releases, and auto moved the lidar mount under it. run() hands
    the calibration a run_active that reads `executor` when called -- the
    executor is built after the calibration, and `executor` starts None."""
    import inspect
    source = inspect.getsource(main.run)
    call = source[source.index("calibration = build_lidar_calibration("):]
    call = call[:call.index("\n    )\n")]
    assert "run_active=lambda: mission_run_exists(executor)" in call
    assert source.index("executor: MissionExecutor | None = None") < source.index(
        "calibration = build_lidar_calibration(")
