import pytest

from heartbeat import HeartbeatSender
from shared.schemas.telemetry import TelemetrySnapshot


class _StubAdapter:
    def __init__(self, sdk_state="balance_stand", battery_percent=80.0, raise_on_state=False, dds_connected=False):
        self._sdk_state = sdk_state
        self._battery_percent = battery_percent
        self._raise_on_state = raise_on_state
        self.dds_connected = dds_connected

    async def get_sdk_state(self):
        if self._raise_on_state:
            raise RuntimeError("not connected")
        return self._sdk_state

    async def get_telemetry_snapshot(self):
        return TelemetrySnapshot(
            current_state=self._sdk_state, current_speed_ratio=0,
            obstacle_avoidance_enabled=True, robot_type="quad",
            pos_body=(0.0, 0.0, 0.0), vel_body=(0.0, 0.0, 0.0),
            acc_body=(0.0, 0.0, 0.0), omega_body=(0.0, 0.0, 0.0), ori_body=(0.0, 0.0, 0.0),
            jpos_leg=[0.0] * 12, jvel_leg=[0.0] * 12, jtau_leg=[0.0] * 12,
            grf_left=(0.0, 0.0, 0.0), grf_right=(0.0, 0.0, 0.0),
            battery_percent=self._battery_percent, captured_at="2026-07-20T00:00:00Z",
        )

    async def get_motions(self):
        if self._raise_on_state:
            raise RuntimeError("not connected")
        return ["walk", "dance", "wave"]


@pytest.mark.asyncio
async def test_send_once_reports_connected_and_battery(make_config):
    payloads = []
    sender = HeartbeatSender(_StubAdapter(battery_percent=63.0), make_config(), payloads.append)

    await sender.send_once()

    assert len(payloads) == 1
    assert payloads[0].sdk_connected is True
    assert payloads[0].battery_pct == 63.0
    assert payloads[0].bridge_id == "bridge-dev-01"


@pytest.mark.asyncio
async def test_send_once_reports_disconnected_when_adapter_raises(make_config):
    """battery_pct is None, not 0.0. An unreachable robot tells us nothing about
    its battery, and reporting 0.0 is the same flat-battery lie audit F1 removed
    from the telemetry path -- it reads as a genuine reading to the UI and to
    safety_manager."""
    payloads = []
    sender = HeartbeatSender(_StubAdapter(raise_on_state=True), make_config(), payloads.append)

    await sender.send_once()

    assert payloads[0].sdk_connected is False
    assert payloads[0].battery_pct is None


@pytest.mark.asyncio
async def test_send_once_reports_unknown_battery_as_none(make_config):
    """The crash that took the Jetson's bridge down on 2026-08-13.

    snapshot.battery_percent is None whenever no DDS BMS reading is available --
    on a gRPC-only host, before the first rt/lower/state message, or once the
    cached reading has aged out. heartbeat.py passes it straight into
    HeartbeatPayload, whose battery_pct was still a required float, so the first
    heartbeat raised ValidationError and killed the whole bridge five seconds
    after startup. The robot was connected and healthy; only the battery was
    unknown."""
    payloads = []
    sender = HeartbeatSender(_StubAdapter(battery_percent=None), make_config(), payloads.append)

    await sender.send_once()

    assert payloads[0].sdk_connected is True
    assert payloads[0].battery_pct is None


@pytest.mark.asyncio
async def test_send_once_includes_available_motions(make_config):
    payloads = []
    sender = HeartbeatSender(_StubAdapter(), make_config(), payloads.append)

    await sender.send_once()

    assert payloads[0].available_motions == ["walk", "dance", "wave"]


@pytest.mark.asyncio
async def test_send_once_reports_empty_motions_when_adapter_raises(make_config):
    payloads = []
    sender = HeartbeatSender(_StubAdapter(raise_on_state=True), make_config(), payloads.append)

    await sender.send_once()

    assert payloads[0].available_motions == []


@pytest.mark.asyncio
async def test_send_once_reports_dds_connected_from_adapter(make_config):
    """Regression test: dds_connected was previously always hardcoded False
    (no DDS integration existed); now that adapter.dds_connected is real
    (subscribe_lower_state() sets it once a real message arrives), the
    heartbeat must forward it rather than hardcoding either value itself."""
    payloads = []
    sender = HeartbeatSender(_StubAdapter(dds_connected=True), make_config(), payloads.append)

    await sender.send_once()

    assert payloads[0].dds_connected is True


@pytest.mark.asyncio
async def test_send_once_reports_dds_disconnected_by_default(make_config):
    payloads = []
    sender = HeartbeatSender(_StubAdapter(), make_config(), payloads.append)

    await sender.send_once()

    assert payloads[0].dds_connected is False


@pytest.mark.asyncio
async def test_repeated_heartbeat_failures_log_once(make_config, caplog):
    """A powered-off robot fails every heartbeat. logger.exception per tick wrote
    a full gRPC traceback every heartbeat_interval_s -- roughly 1MB of journal
    per hour of downtime, observed for real during a 49-minute outage."""

    class _FailingAdapter:
        dds_connected = False

        async def get_sdk_state(self):
            raise RuntimeError("UNAVAILABLE: connection refused")

        async def get_telemetry_snapshot(self):
            raise RuntimeError("UNAVAILABLE: connection refused")

        async def get_motions(self):
            return []

    sent = []
    sender = HeartbeatSender(_FailingAdapter(), make_config(), lambda p: sent.append(p))

    with caplog.at_level("INFO", logger="robot_bridge.heartbeat"):
        for _ in range(11):
            await sender.send_once()

    records = [r for r in caplog.records if r.name == "robot_bridge.heartbeat"]
    assert len(records) == 1
    assert records[0].exc_info is not None
    # Every tick still reports sdk_connected=False -- only the logging is throttled.
    assert len(sent) == 11
    assert all(p.sdk_connected is False for p in sent)


@pytest.mark.asyncio
async def test_heartbeat_logs_recovery_with_failure_count(make_config, caplog):
    adapter = _StubAdapter(sdk_state="wheel_loco", raise_on_state=True)
    sender = HeartbeatSender(adapter, make_config(), lambda p: None)

    with caplog.at_level("INFO", logger="robot_bridge.heartbeat"):
        await sender.send_once()
        await sender.send_once()
        adapter._raise_on_state = False
        await sender.send_once()

    messages = [r.getMessage() for r in caplog.records if r.name == "robot_bridge.heartbeat"]
    assert any("reachable again after 2 consecutive failures" in m for m in messages)


@pytest.mark.asyncio
async def test_heartbeat_carries_host_metrics(make_config):
    payloads = []
    sender = HeartbeatSender(
        _StubAdapter(), make_config(), payloads.append,
        host_metrics_provider=lambda: {"cpu_percent": 12.5, "soc_temp_c": None},
    )

    await sender.send_once()

    assert payloads[0].host_metrics.cpu_percent == 12.5
    assert payloads[0].host_metrics.soc_temp_c is None


@pytest.mark.asyncio
async def test_heartbeat_without_a_metrics_provider_reports_none(make_config):
    payloads = []
    await HeartbeatSender(_StubAdapter(), make_config(), payloads.append).send_once()
    assert payloads[0].host_metrics is None


@pytest.mark.asyncio
async def test_a_failing_metrics_provider_does_not_cost_the_heartbeat(make_config):
    """A missing heartbeat is how the cloud decides the bridge is gone; a host
    metrics bug must cost the metrics, never the heartbeat."""
    def broken():
        raise OSError("/proc vanished")

    payloads = []
    sender = HeartbeatSender(_StubAdapter(), make_config(), payloads.append,
                             host_metrics_provider=broken)

    await sender.send_once()

    assert len(payloads) == 1
    assert payloads[0].host_metrics is None
    assert payloads[0].sdk_connected is True


@pytest.mark.asyncio
async def test_heartbeat_reports_mission_active(make_config):
    payloads = []
    active = {"value": True}
    sender = HeartbeatSender(
        _StubAdapter(), make_config(), payloads.append,
        mission_active_provider=lambda: active["value"],
    )
    await sender.send_once()
    active["value"] = False
    await sender.send_once()
    assert [p.mission_active for p in payloads] == [True, False]


@pytest.mark.asyncio
async def test_heartbeat_mission_active_defaults_to_false(make_config):
    payloads = []
    await HeartbeatSender(_StubAdapter(), make_config(), payloads.append).send_once()
    assert payloads[0].mission_active is False


# --- honest link flags (tracker 2-01 / 2-02) -------------------------------------


@pytest.mark.asyncio
async def test_cloud_connected_is_whatever_the_connection_says_not_a_constant(make_config):
    payloads = []
    connected = [True]
    sender = HeartbeatSender(_StubAdapter(), make_config(), payloads.append,
                             cloud_connected_provider=lambda: connected[0])
    await sender.send_once()
    connected[0] = False
    await sender.send_once()
    assert [p.cloud_connected for p in payloads] == [True, False]


@pytest.mark.asyncio
async def test_a_robot_link_marked_down_reports_sdk_disconnected(make_config):
    from dobot_adapter import RobotLinkDown

    class _Down(_StubAdapter):
        async def get_sdk_state(self):
            raise RobotLinkDown("3 reads in a row failed")

    payloads = []
    await HeartbeatSender(_Down(), make_config(), payloads.append).send_once()
    assert payloads[0].sdk_connected is False and payloads[0].battery_pct is None
