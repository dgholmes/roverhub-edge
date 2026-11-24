from datetime import datetime, timezone

import pytest

from telemetry_reader import TelemetryReader
from shared.schemas.telemetry import TelemetrySnapshot


class _StubAdapter:
    def __init__(self, snapshots, reported_motions=frozenset()):
        self._snapshots = list(snapshots)
        self.reported_motions = frozenset(reported_motions)

    async def get_telemetry_snapshot(self):
        item = self._snapshots.pop(0)
        if isinstance(item, Exception):
            raise item
        return item


def _snapshot(captured_at="2026-07-20T00:00:00Z", current_state="stand_down", robot_type="quad"):
    return TelemetrySnapshot(
        current_state=current_state, current_speed_ratio=0,
        obstacle_avoidance_enabled=True, robot_type=robot_type,
        pos_body=(0.0, 0.0, 0.0), vel_body=(0.0, 0.0, 0.0),
        acc_body=(0.0, 0.0, 0.0), omega_body=(0.0, 0.0, 0.0), ori_body=(0.0, 0.0, 0.0),
        jpos_leg=[0.0] * 12, jvel_leg=[0.0] * 12, jtau_leg=[0.0] * 12,
        grf_left=(0.0, 0.0, 0.0), grf_right=(0.0, 0.0, 0.0),
        battery_percent=80.0, captured_at=captured_at,
    )


@pytest.mark.asyncio
async def test_first_successful_poll_is_live(make_config):
    frames = []
    adapter = _StubAdapter([_snapshot()])
    clock_ticks = iter([datetime(2026, 7, 20, 0, 0, 0, tzinfo=timezone.utc)])
    reader = TelemetryReader(adapter, make_config(), frames.append, clock=lambda: next(clock_ticks))

    await reader.poll_once()

    assert len(frames) == 1
    assert frames[0].grpc_freshness == "live"


@pytest.mark.asyncio
async def test_failed_poll_after_success_reports_stale_once_past_threshold(make_config):
    frames = []
    adapter = _StubAdapter([_snapshot(), RuntimeError("gRPC timeout")])
    clock_ticks = iter([
        datetime(2026, 7, 20, 0, 0, 0, tzinfo=timezone.utc),
        datetime(2026, 7, 20, 0, 0, 5, tzinfo=timezone.utc),
    ])
    reader = TelemetryReader(
        adapter, make_config(stale_telemetry_threshold_s=3.0), frames.append,
        clock=lambda: next(clock_ticks),
    )

    await reader.poll_once()
    await reader.poll_once()

    assert len(frames) == 2
    assert frames[1].grpc_freshness == "stale"
    assert frames[1].pos_body == (0.0, 0.0, 0.0)


@pytest.mark.asyncio
async def test_no_frame_emitted_before_first_successful_poll(make_config):
    frames = []
    adapter = _StubAdapter([RuntimeError("never connected")])
    reader = TelemetryReader(
        adapter, make_config(), frames.append,
        clock=lambda: datetime.now(timezone.utc),
    )

    await reader.poll_once()

    assert frames == []


@pytest.mark.asyncio
async def test_on_state_change_fires_when_abstract_state_changes(make_config):
    state_changes = []

    async def on_frame(frame):
        pass

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        state_changes.append((sdk_state, abstract_state))

    adapter = _StubAdapter([
        _snapshot(current_state="stand_down"),
        _snapshot(current_state="balance_stand"),
    ])
    clock_ticks = iter([
        datetime(2026, 7, 20, 0, 0, 0, tzinfo=timezone.utc),
        datetime(2026, 7, 20, 0, 0, 1, tzinfo=timezone.utc),
    ])
    reader = TelemetryReader(
        adapter, make_config(), on_frame,
        clock=lambda: next(clock_ticks),
        on_state_change=on_state_change,
    )

    await reader.poll_once()
    await reader.poll_once()

    assert state_changes == [("stand_down", "PASSIVE"), ("balance_stand", "STAND")]


@pytest.mark.asyncio
async def test_on_state_change_does_not_fire_when_state_is_unchanged(make_config):
    state_changes = []

    async def on_frame(frame):
        pass

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        state_changes.append((sdk_state, abstract_state))

    adapter = _StubAdapter([_snapshot(), _snapshot()])
    clock_ticks = iter([
        datetime(2026, 7, 20, 0, 0, 0, tzinfo=timezone.utc),
        datetime(2026, 7, 20, 0, 0, 1, tzinfo=timezone.utc),
    ])
    reader = TelemetryReader(
        adapter, make_config(), on_frame,
        clock=lambda: next(clock_ticks),
        on_state_change=on_state_change,
    )

    await reader.poll_once()
    await reader.poll_once()

    assert len(state_changes) == 1


@pytest.mark.asyncio
async def test_poll_once_propagates_full_body_and_joint_telemetry(make_config):
    """Regression test: pos_body/vel_body were the only fields telemetry_reader
    copied from the snapshot into the published frame, even after get_state()
    started returning acc_body/omega_body/ori_body/jpos_leg/jvel_leg/jtau_leg/
    grf_left/grf_right -- those fields were silently dropped at this hop."""
    frames = []
    snapshot = TelemetrySnapshot(
        current_state="walk", current_speed_ratio=50,
        obstacle_avoidance_enabled=True, robot_type="quad",
        pos_body=(1.0, 2.0, 0.0), vel_body=(0.5, 0.0, 0.0),
        acc_body=(0.1, 0.0, 0.0), omega_body=(0.0, 0.0, 0.2), ori_body=(0.0, 0.01, 0.0),
        jpos_leg=[0.1] * 12, jvel_leg=[0.2] * 12, jtau_leg=[0.3] * 12,
        grf_left=(1.0, 2.0, 3.0), grf_right=(4.0, 5.0, 6.0),
        battery_percent=80.0, captured_at="2026-07-23T00:00:00Z",
    )
    adapter = _StubAdapter([snapshot])
    reader = TelemetryReader(adapter, make_config(), frames.append, clock=lambda: datetime.now(timezone.utc))

    await reader.poll_once()

    frame = frames[0]
    assert frame.acc_body == (0.1, 0.0, 0.0)
    assert frame.omega_body == (0.0, 0.0, 0.2)
    assert frame.ori_body == (0.0, 0.01, 0.0)
    assert frame.jpos_leg == [0.1] * 12
    assert frame.jvel_leg == [0.2] * 12
    assert frame.jtau_leg == [0.3] * 12
    assert frame.grf_left == (1.0, 2.0, 3.0)
    assert frame.grf_right == (4.0, 5.0, 6.0)


@pytest.mark.asyncio
async def test_estop_active_reports_e_stop_instead_of_fault(make_config):
    state_changes = []

    async def on_frame(frame):
        pass

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        state_changes.append((sdk_state, abstract_state))

    adapter = _StubAdapter([_snapshot(current_state="passive")])
    reader = TelemetryReader(
        adapter, make_config(), on_frame,
        clock=lambda: datetime.now(timezone.utc),
        on_state_change=on_state_change,
        estop_active_provider=lambda: True,
    )

    await reader.poll_once()

    assert state_changes == [("passive", "E_STOP")]


@pytest.mark.asyncio
async def test_state_change_reports_gait_and_robot_type_for_wheel(make_config):
    """gait is published on /state, derived from sdk_state -- the frontend had
    no source for it at all and hardcoded 'walk', which no wheel robot can
    perform."""
    calls = []

    async def on_frame(frame):
        pass

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        calls.append((sdk_state, abstract_state, gait, robot_type))

    adapter = _StubAdapter([_snapshot(current_state="wheel_loco", robot_type="wheel")])
    reader = TelemetryReader(
        adapter, make_config(), on_frame,
        clock=lambda: datetime.now(timezone.utc),
        on_state_change=on_state_change,
    )

    await reader.poll_once()

    assert calls == [("wheel_loco", "ASSISTED", "wheel_loco", "wheel")]


@pytest.mark.asyncio
async def test_state_change_reports_wheel_default_gait_while_sitting(make_config):
    """A sitting wheel robot has no active gait; it must still report a
    wheel-performable one so the first drive burst carries a valid gait."""
    calls = []

    async def on_frame(frame):
        pass

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        calls.append((sdk_state, abstract_state, gait, robot_type))

    adapter = _StubAdapter([_snapshot(current_state="stand_down", robot_type="wheel")])
    reader = TelemetryReader(
        adapter, make_config(), on_frame,
        clock=lambda: datetime.now(timezone.utc),
        on_state_change=on_state_change,
    )

    await reader.poll_once()

    assert calls == [("stand_down", "PASSIVE", "wheel_loco", "wheel")]


@pytest.mark.asyncio
async def test_repeated_poll_failures_log_once_not_every_poll(make_config, caplog):
    """A powered-off robot fails every poll. At telemetry_poll_hz (10Hz) the
    old `logger.exception` per failure emitted ten full gRPC tracebacks a
    second, burying everything else in the journal."""
    failures = [RuntimeError("UNAVAILABLE: failed to connect") for _ in range(50)]
    adapter = _StubAdapter(failures)
    reader = TelemetryReader(
        adapter, make_config(telemetry_poll_hz=10), lambda f: None,
        clock=lambda: datetime.now(timezone.utc),
    )

    with caplog.at_level("INFO", logger="robot_bridge.telemetry_reader"):
        for _ in range(50):
            await reader.poll_once()

    records = [r for r in caplog.records if r.name == "robot_bridge.telemetry_reader"]
    # One traceback for the first failure, and nothing else before the 300th
    # (30s at 10Hz) consecutive failure.
    assert len(records) == 1
    assert records[0].exc_info is not None


@pytest.mark.asyncio
async def test_a_periodic_summary_line_is_emitted_during_a_long_outage(make_config, caplog):
    adapter = _StubAdapter([RuntimeError("boom") for _ in range(25)])
    # poll_hz=1 -> summary every 30 consecutive failures... use a low rate so
    # the threshold is reachable in a short test.
    reader = TelemetryReader(
        adapter, make_config(telemetry_poll_hz=1), lambda f: None,
        clock=lambda: datetime.now(timezone.utc),
    )
    reader._failure_log_every = 10  # keep the test fast and explicit

    with caplog.at_level("INFO", logger="robot_bridge.telemetry_reader"):
        for _ in range(25):
            await reader.poll_once()

    records = [r for r in caplog.records if r.name == "robot_bridge.telemetry_reader"]
    # First failure (traceback) + summaries at the 10th and 20th.
    assert len(records) == 3
    assert "still failing (10 consecutive)" in records[1].getMessage()
    assert "still failing (20 consecutive)" in records[2].getMessage()


@pytest.mark.asyncio
async def test_recovery_is_logged_and_resets_the_counter(make_config, caplog):
    adapter = _StubAdapter([
        RuntimeError("boom"), RuntimeError("boom"), _snapshot(), RuntimeError("boom"),
    ])
    reader = TelemetryReader(
        adapter, make_config(), lambda f: None, clock=lambda: datetime.now(timezone.utc),
    )

    with caplog.at_level("INFO", logger="robot_bridge.telemetry_reader"):
        for _ in range(4):
            await reader.poll_once()

    messages = [r.getMessage() for r in caplog.records if r.name == "robot_bridge.telemetry_reader"]
    assert any("recovered after 2 consecutive failures" in m for m in messages)
    # The post-recovery failure is a fresh outage, so it gets its own traceback.
    assert sum(1 for r in caplog.records if r.exc_info is not None) == 2


@pytest.mark.asyncio
async def test_motion_new_firmware_added_reads_as_manual_not_fault(make_config, caplog):
    """A motion the robot reports in get_motions() but the static set has never
    heard of is a motion, not a fault -- and the journal says so, once."""
    calls = []

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        calls.append((sdk_state, abstract_state))

    adapter = _StubAdapter(
        [_snapshot(current_state="moonwalk"), _snapshot(current_state="moonwalk")],
        reported_motions={"walk", "moonwalk"},
    )
    reader = TelemetryReader(
        adapter, make_config(), lambda f: None,
        clock=lambda: datetime.now(timezone.utc),
        on_state_change=on_state_change,
    )

    with caplog.at_level("WARNING", logger="robot_bridge.telemetry_reader"):
        await reader.poll_once()
        await reader.poll_once()

    assert calls == [("moonwalk", "ASSISTED")]
    warnings = [r for r in caplog.records if "moonwalk" in r.getMessage()]
    assert len(warnings) == 1


@pytest.mark.asyncio
async def test_unreported_unknown_state_is_still_fault(make_config):
    calls = []

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        calls.append(abstract_state)

    adapter = _StubAdapter([_snapshot(current_state="moonwalk")], reported_motions={"walk"})
    reader = TelemetryReader(
        adapter, make_config(), lambda f: None,
        clock=lambda: datetime.now(timezone.utc),
        on_state_change=on_state_change,
    )

    await reader.poll_once()

    assert calls == ["FAULT"]


@pytest.mark.asyncio
async def test_no_unlisted_motion_warning_for_known_down_states(make_config, caplog):
    """get_motions() reports `ready` too; it is a down state, not a new motion."""
    async def on_state_change(*_):
        pass

    adapter = _StubAdapter([_snapshot(current_state="ready")], reported_motions={"ready", "walk"})
    reader = TelemetryReader(
        adapter, make_config(), lambda f: None,
        clock=lambda: datetime.now(timezone.utc),
        on_state_change=on_state_change,
    )

    with caplog.at_level("WARNING", logger="robot_bridge.telemetry_reader"):
        await reader.poll_once()

    assert not [r for r in caplog.records if "get_motions" in r.getMessage()]


async def _states_for(make_config, sdk_states, obstacle_avoidance=False):
    changes = []

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        changes.append((sdk_state, abstract_state))

    snapshots = []
    for s in sdk_states:
        snap = _snapshot(current_state=s)
        snapshots.append(snap.model_copy(update={"obstacle_avoidance_enabled": obstacle_avoidance}))
    reader = TelemetryReader(
        _StubAdapter(snapshots), make_config(), lambda f: None,
        clock=lambda: datetime(2026, 10, 29, tzinfo=timezone.utc),
        on_state_change=on_state_change,
    )
    for _ in sdk_states:
        await reader.poll_once()
    return changes


@pytest.mark.asyncio
async def test_sdk_state_change_within_one_abstract_state_is_published(make_config):
    # walk -> wave -> walk is MANUAL throughout. Publishing only abstract changes
    # left the console showing "wave" after the robot had finished (2026-10-29).
    changes = await _states_for(make_config, ["walk", "wave", "walk"])
    assert [s for s, _ in changes] == ["walk", "wave", "walk"]


@pytest.mark.asyncio
async def test_gesture_from_stand_stays_stand(make_config):
    # A wave from a standing robot is not manual control.
    changes = await _states_for(make_config, ["balance_stand", "wave", "balance_stand"])
    assert changes == [("balance_stand", "STAND"), ("wave", "STAND"), ("balance_stand", "STAND")]


@pytest.mark.asyncio
async def test_gesture_under_manual_control_stays_manual(make_config):
    changes = await _states_for(make_config, ["walk", "groove", "walk"])
    assert changes == [("walk", "MANUAL"), ("groove", "MANUAL"), ("walk", "MANUAL")]


@pytest.mark.asyncio
async def test_non_gesture_motion_is_still_manual(make_config):
    changes = await _states_for(make_config, ["balance_stand", "line_walk"])
    assert changes[-1] == ("line_walk", "MANUAL")


@pytest.mark.asyncio
async def test_abstract_state_is_auto_mission_while_executing_and_walking(make_config):
    """A walking robot reads AUTO_MISSION while the mission executor drives it,
    and MANUAL/ASSISTED again once it is not (a paused run is an operator
    driving)."""
    executing = {"value": True}
    states = []

    async def on_frame(frame):
        pass

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        states.append(abstract_state)

    adapter = _StubAdapter([_snapshot(current_state="walk"), _snapshot(current_state="walk")])
    reader = TelemetryReader(
        adapter, make_config(), on_frame, on_state_change=on_state_change,
        mission_active_provider=lambda: executing["value"],
    )
    await reader.poll_once()
    executing["value"] = False
    await reader.poll_once()

    # _snapshot reports obstacle avoidance on, so the operator's state is ASSISTED.
    assert states == ["AUTO_MISSION", "ASSISTED"]


async def _poll_with_mission(make_config, sdk_states, flips):
    """Polls once per sdk state; flips[i] is the executing flag for poll i."""
    executing = {"value": False}
    changes = []

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        changes.append((sdk_state, abstract_state))

    adapter = _StubAdapter([_snapshot(current_state=s) for s in sdk_states])
    reader = TelemetryReader(
        adapter, make_config(), lambda f: None, on_state_change=on_state_change,
        mission_active_provider=lambda: executing["value"],
    )
    for flag in flips:
        executing["value"] = flag
        await reader.poll_once()
    return reader, executing, changes


@pytest.mark.asyncio
async def test_standing_robot_in_a_running_mission_is_auto_mission_across_polls(make_config):
    # No flapping between AUTO_MISSION and STAND/ASSISTED while it runs.
    _, _, changes = await _poll_with_mission(
        make_config, ["balance_stand", "walk", "ready", "balance_stand"], [True] * 4)
    assert {a for _, a in changes} == {"AUTO_MISSION"}


@pytest.mark.asyncio
async def test_refresh_after_the_run_flag_flips_recomputes_without_an_sdk_change(make_config):
    reader, executing, changes = await _poll_with_mission(make_config, ["balance_stand"], [False])
    assert changes == [("balance_stand", "STAND")]

    executing["value"] = True
    assert reader.refresh_abstract_state() == ("balance_stand", "AUTO_MISSION", "walk", "quad")
    assert reader.refresh_abstract_state() is None  # nothing new

    executing["value"] = False
    assert reader.refresh_abstract_state() == ("balance_stand", "STAND", "walk", "quad")


@pytest.mark.asyncio
async def test_a_gesture_across_a_run_end_does_not_keep_the_missions_state(make_config):
    reader, executing, changes = await _poll_with_mission(
        make_config, ["balance_stand", "wave"], [True, True])
    assert changes[-1] == ("wave", "AUTO_MISSION")
    executing["value"] = False
    assert reader.refresh_abstract_state()[1] == "ASSISTED"



# --- the poll's own success, for _LatestState's age (2026-11-10 audit) --------


@pytest.mark.asyncio
async def test_on_poll_success_fires_only_when_the_robot_answered(make_config):
    """A failed poll reuses the last snapshot and still emits a frame; only a
    poll the robot answered may say the bridge's picture of it is current."""
    successes = []
    adapter = _StubAdapter([_snapshot(), RuntimeError("gRPC timeout"), _snapshot()])
    reader = TelemetryReader(
        adapter, make_config(), lambda f: None, clock=lambda: datetime.now(timezone.utc),
        on_poll_success=lambda: successes.append(len(successes)),
    )

    await reader.poll_once()
    assert successes == [0]
    await reader.poll_once()
    assert successes == [0]
    await reader.poll_once()
    assert successes == [0, 1]


@pytest.mark.asyncio
async def test_published_gait_stays_trot_between_trot_drives(make_config):
    """After a trot drive the robot stands in balance_stand. The console's gait
    picker reads the published gait, and DRIVE (sharing the same DriveGait)
    drives in it: both must still say flying_trot, until the robot lies down
    (2026-11-24)."""
    from state_machine import DriveGait

    calls = []

    async def on_state_change(sdk_state, abstract_state, gait, robot_type):
        calls.append((sdk_state, gait))

    states = ["walk", "flying_trot", "balance_stand", "flying_trot", "stand_down", "balance_stand"]
    drive_gait = DriveGait()
    reader = TelemetryReader(
        _StubAdapter([_snapshot(current_state=s) for s in states]), make_config(), lambda f: None,
        clock=lambda: datetime(2026, 11, 24, tzinfo=timezone.utc),
        on_state_change=on_state_change, drive_gait=drive_gait,
    )
    for _ in states:
        await reader.poll_once()

    assert calls == [
        ("walk", "walk"), ("flying_trot", "flying_trot"), ("balance_stand", "flying_trot"),
        ("flying_trot", "flying_trot"), ("stand_down", "walk"), ("balance_stand", "walk"),
    ]
    assert drive_gait.current("quad") == "walk"
