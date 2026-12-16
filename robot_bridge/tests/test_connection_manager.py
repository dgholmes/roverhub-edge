import json

from connection_manager import ConnectionManager
from shared.schemas.telemetry import TelemetryFrame
from shared.schemas.bridge_status import HeartbeatPayload, StateUpdate
from shared.schemas.commands import Command
from shared.schemas.low_level_telemetry import ImuState, LowerStateFrame, MotorState


class _FakeMqttClient:
    def __init__(self):
        self.connected_to = None
        self.published = []
        self.subscriptions = []
        self.loop_started = False
        self.on_message = None
        self.on_connect = None
        self.on_disconnect = None
        self.keepalive = None
        self.reconnect_delay = None
        # (topic, payload, qos, retain) the next CONNECT would carry, and the
        # one each connect() actually carried.
        self.will = None
        self.will_at_connect = []
        # Every call in order, for the will-before-connect and
        # offline-before-disconnect checks.
        self.calls = []

    def connect(self, host, port, keepalive=60):
        self.connected_to = (host, port)
        self.keepalive = keepalive
        self.calls.append("connect")
        self.will_at_connect.append(self.will)

    def will_set(self, topic, payload=None, qos=0, retain=False):
        self.will = (topic, payload, qos, retain)
        self.calls.append("will_set")

    def reconnect_delay_set(self, min_delay=1, max_delay=120):
        self.reconnect_delay = (min_delay, max_delay)

    # What paho's network thread does on a CONNACK and on a drop.
    def broker_accepts(self, rc=0):
        self.on_connect(self, None, {}, rc)

    def broker_drops(self, rc=7):
        self.on_disconnect(self, None, rc)

    def loop_start(self):
        self.loop_started = True

    def loop_stop(self):
        self.loop_started = False
        self.calls.append("loop_stop")

    def disconnect(self):
        self.connected_to = None
        self.calls.append("disconnect")

    def publish(self, topic, payload, qos=0, retain=False):
        self.published.append((topic, payload, qos, retain))
        self.calls.append(("publish", topic))

    def subscribe(self, topic, qos=0):
        self.subscriptions.append((topic, qos))


def test_connect_parses_broker_url_and_starts_loop(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(
        make_config(cloud_mqtt_url="mqtt://broker.local:1883"), lambda: fake,
    )
    manager.connect()
    assert fake.connected_to == ("broker.local", 1883)
    assert fake.loop_started is True


# --- reconnecting (tracker 2-02) ---------------------------------------------


def test_connect_sets_the_keepalive_and_the_reconnect_backoff(make_config):
    """paho's defaults are a 60 s keepalive (a dead path noticed in ~2 min) and
    a 120 s reconnect cap; both come from config instead."""
    fake = _FakeMqttClient()
    ConnectionManager(make_config(mqtt_keepalive_s=20, reconnect_backoff_min_s=2.0,
                                  reconnect_backoff_max_s=30.0), lambda: fake).connect()
    assert fake.keepalive == 20
    assert fake.reconnect_delay == (2.0, 30.0)


def test_cloud_connected_is_true_only_from_connack_to_drop(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.connect()
    assert manager.cloud_connected is False  # the socket is open; the broker has not said yes
    fake.broker_accepts()
    assert manager.cloud_connected is True
    fake.broker_drops()
    assert manager.cloud_connected is False
    fake.broker_accepts(rc=5)  # refused: not authorised
    assert manager.cloud_connected is False
    fake.broker_accepts()
    assert manager.cloud_connected is True


def test_a_broker_drop_then_reconnect_resubscribes_and_calls_the_listeners(make_config):
    """The whole reconnect: the subscription comes back on the new session, and
    main's listener (which republishes the retained registration and state) runs
    after it, on every connect -- the first one included."""
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    order = []
    manager.add_connect_listener(lambda: order.append(("listener", len(fake.subscriptions))))
    manager.connect()
    manager.subscribe_commands(lambda payload: None)
    fake.broker_accepts()
    fake.broker_drops()
    fake.subscriptions.clear()  # the broker forgot them with the session
    fake.broker_accepts()

    assert fake.subscriptions == [("roverhub/site-x/robot-x/commands", 1)]
    assert order == [("listener", 2), ("listener", 1)]  # each after its resubscribe


def test_a_listener_or_handler_that_raises_never_reaches_paho(make_config):
    """paho re-raises a callback's exception out of its network loop, which
    ends the thread and every reconnect after it, while the process lives on."""
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    calls = []

    def bad_listener():
        raise RuntimeError("boom")

    manager.add_connect_listener(bad_listener)
    manager.add_connect_listener(lambda: calls.append("second"))
    manager.subscribe_commands(lambda payload: 1 / 0)
    fake.broker_accepts()  # does not raise
    assert calls == ["second"]  # one listener failing does not stop the next

    class _Message:
        payload = b"{}"

    fake.on_message(fake, None, _Message())  # does not raise
    fake.broker_drops()  # nor does this


def test_the_real_client_is_built_to_survive_a_raising_callback():
    from connection_manager import real_mqtt_client_factory

    client = real_mqtt_client_factory()
    assert client.suppress_exceptions is True


def test_publish_registration_uses_admin_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(
        make_config(bridge_id="bridge-x", site_id="site-x", robot_id="robot-x"), lambda: fake,
    )
    manager.publish_registration("wheel")
    topic, payload, qos, retain = fake.published[0]
    assert topic == "roverhub/admin/bridge-x/register"
    assert qos == 1
    assert json.loads(payload)["robot_type"] == "wheel"


def test_publish_registration_is_retained(make_config):
    """Regression test: a live backend was found with a permanently empty
    robot registry despite telemetry/heartbeat flowing normally, because
    registration was a one-shot, non-retained message and the registry only
    ever creates a record from registration (mark_seen()/update_state()
    only update an existing one). A late-subscribing backend must still
    receive registration via MQTT's retained-message mechanism."""
    fake = _FakeMqttClient()
    manager = ConnectionManager(
        make_config(bridge_id="bridge-x", site_id="site-x", robot_id="robot-x"), lambda: fake,
    )
    manager.publish_registration("quad")
    _, _, _, retain = fake.published[0]
    assert retain is True


def test_registration_payload_matches_the_bridge_registration_schema(make_config):
    """The bridge builds this as a dict (so it imports nothing newer than shared
    0.0.8); this keeps the dict honest against the formal model."""
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad", host={"hostname": "jetson", "booted_at": None})

    registration = BridgeRegistration.model_validate_json(fake.published[0][1])
    assert registration.host.hostname == "jetson"
    assert registration.host.booted_at is None


def test_registration_without_host_sends_null(make_config):
    fake = _FakeMqttClient()
    ConnectionManager(make_config(), lambda: fake).publish_registration("quad")
    assert json.loads(fake.published[0][1])["host"] is None


def test_publish_telemetry_uses_site_robot_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(
        make_config(site_id="site-x", robot_id="robot-x"), lambda: fake,
    )
    frame = TelemetryFrame(
        robot_id="robot-x", site_id="site-x", robot_type="quad",
        pos_body=(0.0, 0.0, 0.0), vel_body=(0.0, 0.0, 0.0),
        acc_body=(0.0, 0.0, 0.0), omega_body=(0.0, 0.0, 0.0), ori_body=(0.0, 0.0, 0.0),
        jpos_leg=[0.0] * 12, jvel_leg=[0.0] * 12, jtau_leg=[0.0] * 12,
        grf_left=(0.0, 0.0, 0.0), grf_right=(0.0, 0.0, 0.0),
        speed_ratio=0, battery_percent=80.0, obstacle_avoidance_enabled=True,
        grpc_freshness="live", captured_at="2026-07-20T00:00:00Z",
    )
    manager.publish_telemetry(frame)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/telemetry"
    assert qos == 0


def test_publish_state_uses_site_robot_state_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    update = StateUpdate(
        robot_id="robot-x", site_id="site-x", abstract_state="STAND",
        sdk_state="balance_stand", gait="walk", robot_type="quad",
        updated_at="2026-07-20T00:00:00Z",
    )
    manager.publish_state(update)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/state"
    assert qos == 1
    assert json.loads(payload)["abstract_state"] == "STAND"


def test_publish_state_is_retained(make_config):
    """Regression test: a live symptom (frontend showing 'Standing' even
    though the robot was actually at stand_down/passive) traced to state
    only being published on change, non-retained -- a frontend that
    connects/reloads while the robot's state hasn't changed recently (or
    ever, while sitting still) would otherwise never learn the real
    current state and would sit on its own hardcoded default forever."""
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    update = StateUpdate(
        robot_id="robot-x", site_id="site-x", abstract_state="PASSIVE",
        sdk_state="stand_down", gait="walk", robot_type="quad",
        updated_at="2026-07-20T00:00:00Z",
    )
    manager.publish_state(update)
    _, _, _, retain = fake.published[-1]
    assert retain is True


def test_publish_heartbeat_uses_site_robot_heartbeat_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    payload_obj = HeartbeatPayload(
        bridge_id="bridge-x", robot_id="robot-x", site_id="site-x",
        timestamp="2026-07-20T00:00:00Z", sdk_connected=True, dds_connected=False,
        cloud_connected=True, battery_pct=80.0, mission_active=False,
    )
    manager.publish_heartbeat(payload_obj)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/heartbeat"
    assert qos == 0


def test_publish_lower_state_uses_site_robot_lower_state_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    frame = LowerStateFrame(
        robot_id="robot-x", site_id="site-x",
        imu=ImuState(quaternion=(1, 0, 0, 0), gyroscope=(0, 0, 0), accelerometer=(0, 0, 9.8), rpy=(0, 0, 0)),
        motors=[MotorState(mode=4, q=0, dq=0, ddq=0, tau_est=0, q_raw=0, dq_raw=0, ddq_raw=0, motor_temp=30) for _ in range(16)],
        battery_level=80,
        captured_at="2026-07-24T00:00:00Z",
    )
    manager.publish_lower_state(frame)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/lower_state"
    assert qos == 0
    assert json.loads(payload)["battery_level"] == 80


def test_subscribe_commands_subscribes_to_commands_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    manager.subscribe_commands(lambda payload: None)
    assert ("roverhub/site-x/robot-x/commands", 1) in fake.subscriptions


def test_subscribe_commands_forwards_incoming_payload(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    received = []
    manager.subscribe_commands(received.append)

    class _FakeMessage:
        payload = b'{"type": "ESTOP"}'

    fake.on_message(fake, None, _FakeMessage())

    assert received == [b'{"type": "ESTOP"}']


def test_publish_ack_uses_site_robot_ack_topic(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    command = Command(
        command_id="cmd-1", robot_id="robot-x", type="ESTOP", label="E-Stop",
        current_stage="execution_completed", initiated_by="operator-1",
    )
    manager.publish_ack(command)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/ack"
    assert qos == 1
    assert json.loads(payload)["command_id"] == "cmd-1"


def test_subscribe_commands_resubscribes_on_reconnect(make_config):
    """paho uses clean_session=True, so the broker drops the subscription on
    every disconnect and paho's auto-reconnect does not restore it. A single
    broker blip therefore left the bridge publishing telemetry/heartbeat
    perfectly -- reporting itself online -- while silently never receiving
    another command."""
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)

    manager.subscribe_commands(lambda payload: None)
    assert fake.subscriptions == [("roverhub/site-x/robot-x/commands", 1)]

    # Simulate paho's reconnect callback.
    fake.on_connect(fake, None, {}, 0)

    assert fake.subscriptions == [
        ("roverhub/site-x/robot-x/commands", 1),
        ("roverhub/site-x/robot-x/commands", 1),
    ]


def test_failed_connect_does_not_subscribe(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.subscribe_commands(lambda payload: None)
    fake.subscriptions.clear()

    fake.on_connect(fake, None, {}, 5)  # rc=5: not authorised

    assert fake.subscriptions == []


def test_publish_run_event_uses_run_topic_qos1_not_retained(make_config):
    from shared.schemas.runs import RunEvent

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    manager.publish_run_event(
        RunEvent(run_id="r1", seq=0, at="2026-10-29T00:00:00Z", kind="run_started")
    )
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/run"
    assert qos == 1
    assert retain is False
    assert json.loads(payload)["run_id"] == "r1"


import pytest  # noqa: E402


# --- route missions (0.0.16): the map nav is localised on -----------------------


@pytest.mark.parametrize("config, expected", [
    (dict(nav_enabled=True, nav_map_id="map-office"), "map-office"),
    (dict(nav_enabled=False, nav_map_id="map-office"), None),
    (dict(nav_enabled=True, nav_map_id=""), None),
])
def test_registration_carries_nav_map_id_only_while_nav_runs(make_config, config, expected):
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    ConnectionManager(make_config(**config), lambda: fake).publish_registration("quad")
    payload = json.loads(fake.published[0][1])
    assert payload["nav_map_id"] == expected
    assert BridgeRegistration.model_validate(payload).nav_map_id == expected


@pytest.mark.parametrize("nav_enabled, expected", [(True, "ab" * 32), (False, None)])
def test_registration_carries_the_map_hash_main_set_only_while_nav_runs(make_config, nav_enabled, expected):
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    connection = ConnectionManager(make_config(nav_enabled=nav_enabled, nav_map_id="map-office"), lambda: fake)
    connection.nav_map_hash = "ab" * 32
    connection.publish_registration("quad")
    payload = json.loads(fake.published[0][1])
    assert payload["nav_map_hash"] == expected
    assert BridgeRegistration.model_validate(payload).nav_map_hash == expected


@pytest.mark.parametrize("config, expected", [
    (dict(video_source="rtsp", video_stabilise=("back", "front")), ["back", "front"]),
    (dict(video_source="rtsp", video_stabilise=()), []),
    # Stabilisation is a go2rtc stream: without the rtsp path there is none.
    (dict(video_source="dds", video_stabilise=("front",)), []),
])
def test_registration_lists_stabilised_cameras_only_on_the_rtsp_path(make_config, config, expected):
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    ConnectionManager(make_config(**config), lambda: fake).publish_registration("quad")
    payload = json.loads(fake.published[0][1])
    assert payload["stabilised_cameras"] == expected
    assert sorted(BridgeRegistration.model_validate(payload).stabilised_cameras) == sorted(expected)


# --- the video base URL (0.0.37) -----------------------------------------------
# The address the console reaches this device's video relay on, taken from the
# socket the bridge already uses to reach the broker: never the robot-link
# subnet, and no interface name needed.


def test_builds_url_from_ipv4_sockname():
    from connection_manager import video_base_url_from_sockname

    assert video_base_url_from_sockname(("10.0.12.101", 54321), 8090) == "http://10.0.12.101:8090"


def test_brackets_an_ipv6_sockname():
    from connection_manager import video_base_url_from_sockname

    assert video_base_url_from_sockname(("2001:db8::1", 54321, 0, 0), 8090) == "http://[2001:db8::1]:8090"


@pytest.mark.parametrize("host", ["127.0.0.1", "::1", "0.0.0.0", "::"])
def test_returns_none_for_loopback_and_unspecified_addresses(host):
    from connection_manager import video_base_url_from_sockname

    assert video_base_url_from_sockname((host, 54321), 8090) is None


def test_returns_none_for_an_unusable_sockname():
    from connection_manager import video_base_url_from_sockname

    assert video_base_url_from_sockname((), 8090) is None
    assert video_base_url_from_sockname(("", 0), 8090) is None


@pytest.mark.parametrize("sockname", [
    ("fe80::1%wlan0", 54321, 0, 0),  # a zone id is not valid in a URL
    ("fe80::1%2", 54321, 0, 0),
    ("fe80::1", 54321, 0, 0),        # link-local: scoped to the edge's own link
    ("169.254.3.4", 54321),          # IPv4 link-local: a failed DHCP
    ("not-an-ip", 1),
])
def test_returns_none_for_an_address_the_console_cannot_reach(sockname):
    from connection_manager import video_base_url_from_sockname

    assert video_base_url_from_sockname(sockname, 8090) is None


class _FakeSocket:
    def __init__(self, sockname):
        self.sockname = sockname

    def getsockname(self):
        return self.sockname


class _SocketedMqttClient(_FakeMqttClient):
    """paho's Client.socket(): the connected socket, None before a connect."""

    def __init__(self, sockname=None, error=None):
        super().__init__()
        self.sockname = sockname
        self.error = error

    def socket(self):
        if self.error is not None:
            raise self.error
        return _FakeSocket(self.sockname)


def test_registration_carries_the_video_base_url(make_config):
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _SocketedMqttClient(sockname=("10.0.12.101", 54321))
    ConnectionManager(make_config(video_stream_port=8090), lambda: fake).publish_registration("quad")
    published = json.loads(fake.published[0][1])
    assert published["video_base_url"] == "http://10.0.12.101:8090"
    assert BridgeRegistration.model_validate(published).video_base_url == "http://10.0.12.101:8090"


def test_registration_uses_the_configured_video_port(make_config):
    fake = _SocketedMqttClient(sockname=("10.0.12.4", 40000))
    ConnectionManager(make_config(video_stream_port=9090), lambda: fake).publish_registration("quad")
    assert json.loads(fake.published[0][1])["video_base_url"] == "http://10.0.12.4:9090"


def test_registration_reports_none_when_the_socket_cannot_be_read(make_config, caplog):
    fake = _SocketedMqttClient(error=OSError("not connected"))
    manager = ConnectionManager(make_config(), lambda: fake)
    with caplog.at_level("WARNING", logger="robot_bridge.connection_manager"):
        manager.publish_registration("quad")
        manager.publish_registration("quad")  # main republishes every heartbeat
    for _, payload, _, _ in fake.published:
        assert json.loads(payload)["video_base_url"] is None
    # Logged once, not on every heartbeat's republish.
    warnings = [r for r in caplog.records if "video base URL" in r.getMessage()]
    assert len(warnings) == 1


def test_registration_reports_none_before_the_socket_exists(make_config):
    fake = _SocketedMqttClient()
    fake.socket = lambda: None  # paho before the first connect
    ConnectionManager(make_config(), lambda: fake).publish_registration("quad")
    assert json.loads(fake.published[0][1])["video_base_url"] is None


def test_registration_rederives_the_url_on_every_publish(make_config):
    """A reconnect on a new DHCP lease corrects itself: nothing is cached."""
    fake = _SocketedMqttClient(sockname=("10.0.12.22", 1))
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    fake.sockname = ("10.0.12.4", 2)
    manager.publish_registration("quad")
    urls = [json.loads(p[1])["video_base_url"] for p in fake.published]
    assert urls == ["http://10.0.12.22:8090", "http://10.0.12.4:8090"]


def test_registration_warns_again_after_the_socket_recovers_and_fails_anew(make_config, caplog):
    fake = _SocketedMqttClient(error=OSError("down"))
    manager = ConnectionManager(make_config(), lambda: fake)
    with caplog.at_level("WARNING", logger="robot_bridge.connection_manager"):
        manager.publish_registration("quad")
        fake.error, fake.sockname = None, ("10.0.12.4", 2)
        manager.publish_registration("quad")
        fake.error = OSError("down again")
        manager.publish_registration("quad")
    warnings = [r for r in caplog.records if "video base URL" in r.getMessage()]
    assert len(warnings) == 2


# The registration is retained: a republish during a reconnect gap must not
# overwrite a good address with None, so the last good one is reused.


def _published_urls(fake):
    return [json.loads(p[1])["video_base_url"] for p in fake.published]


@pytest.mark.parametrize("break_socket", [
    lambda fake: setattr(fake, "error", OSError("reconnecting")),
    lambda fake: setattr(fake, "socket", lambda: None),
])
def test_registration_keeps_the_last_good_url_through_a_socket_gap(make_config, break_socket):
    fake = _SocketedMqttClient(sockname=("10.0.12.101", 54321))
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    break_socket(fake)
    manager.publish_registration("quad")
    assert _published_urls(fake) == ["http://10.0.12.101:8090", "http://10.0.12.101:8090"]


def test_registration_replaces_the_last_good_url_when_the_lease_moves(make_config):
    fake = _SocketedMqttClient(sockname=("10.0.12.101", 54321))
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    fake.sockname = ("10.0.12.77", 54321)
    manager.publish_registration("quad")
    fake.error = OSError("reconnecting")
    manager.publish_registration("quad")
    assert _published_urls(fake) == [
        "http://10.0.12.101:8090", "http://10.0.12.77:8090", "http://10.0.12.77:8090",
    ]


def test_registration_reports_none_with_no_prior_good_read(make_config):
    fake = _SocketedMqttClient(sockname=("fe80::1%wlan0", 54321, 0, 0))
    ConnectionManager(make_config(), lambda: fake).publish_registration("quad")
    assert _published_urls(fake) == [None]


def test_registration_keeps_the_last_good_url_over_a_link_local_read(make_config):
    fake = _SocketedMqttClient(sockname=("10.0.12.101", 54321))
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    fake.sockname = ("169.254.3.4", 54321)
    manager.publish_registration("quad")
    assert _published_urls(fake) == ["http://10.0.12.101:8090", "http://10.0.12.101:8090"]


def test_registration_reuse_is_warned_once_and_says_so(make_config, caplog):
    fake = _SocketedMqttClient(sockname=("10.0.12.101", 54321))
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    fake.error = OSError("reconnecting")
    with caplog.at_level("WARNING", logger="robot_bridge.connection_manager"):
        manager.publish_registration("quad")
        manager.publish_registration("quad")
    warnings = [r.getMessage() for r in caplog.records if "video base URL" in r.getMessage()]
    assert len(warnings) == 1
    assert "previous" in warnings[0]


def test_publish_scan_is_qos0_and_not_retained_on_the_scan_topic(make_config):
    from shared.schemas.scan import ScanFrame, SensorPose

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    frame = ScanFrame(robot_id="robot-dev-01", site_id="site-dev", map_id="map-office",
                      captured_at="2026-11-11T05:00:00+00:00",
                      sensor_pose=SensorPose(x_m=1.0, y_m=2.0, yaw_rad=0.5), points=[(1.0, 2.0)])
    manager.publish_scan(frame)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-dev/robot-dev-01/scan"
    assert qos == 0 and retain is False
    assert ScanFrame.model_validate_json(payload) == frame



# --- the last will (tracker 2-01) ----------------------------------------------


def _hb(**over):
    return HeartbeatPayload(**{
        "bridge_id": "bridge-x", "robot_id": "robot-x", "site_id": "site-x",
        "timestamp": "2026-11-11T00:00:00+00:00", "sdk_connected": True, "dds_connected": True,
        "cloud_connected": True, "battery_pct": 71.0, "mission_active": True, **over})


def _x_manager(make_config, fake):
    return ConnectionManager(make_config(bridge_id="bridge-x", site_id="site-x", robot_id="robot-x"),
                             lambda: fake)


def test_the_will_is_set_before_the_first_connect_retained_on_the_heartbeat_topic(make_config):
    """The broker publishes it when the bridge vanishes without a DISCONNECT.
    The heartbeat topic is the liveness topic the architecture doc already
    defines; no new path."""
    fake = _FakeMqttClient()
    _x_manager(make_config, fake).connect()
    assert fake.calls.index("will_set") < fake.calls.index("connect")
    topic, payload, qos, retain = fake.will_at_connect[0]
    assert topic == "roverhub/site-x/robot-x/heartbeat"
    assert qos == 1 and retain is True
    data = json.loads(payload)
    assert data["status"] == "offline"
    # Still a valid heartbeat for every reader that parses one, claiming nothing.
    hb = HeartbeatPayload.model_validate(data)
    assert (hb.robot_id, hb.site_id, hb.bridge_id) == ("robot-x", "site-x", "bridge-x")
    assert hb.cloud_connected is False and hb.sdk_connected is False and hb.dds_connected is False
    assert hb.battery_pct is None  # unknown, never a flat 0
    assert hb.mission_active is False


def test_every_connect_publishes_online_retained_over_the_will_and_rearms_it(make_config):
    fake = _FakeMqttClient()
    manager = _x_manager(make_config, fake)
    manager.connect()
    fake.broker_accepts()
    online = [p for p in fake.published if p[0] == "roverhub/site-x/robot-x/heartbeat"]
    assert len(online) == 1
    _, payload, qos, retain = online[0]
    assert qos == 1 and retain is True
    data = json.loads(payload)
    assert data["status"] == "online" and data["cloud_connected"] is True
    HeartbeatPayload.model_validate(data)
    # Re-armed after the CONNACK, for the next CONNECT paho dials.
    assert fake.calls.count("will_set") == 2
    assert json.loads(fake.will[1])["status"] == "offline"

    fake.published.clear()
    fake.broker_drops()
    assert fake.published == []  # nothing while down: the broker sends the will
    fake.broker_accepts()
    again = [p for p in fake.published if p[0] == "roverhub/site-x/robot-x/heartbeat"]
    assert len(again) == 1 and json.loads(again[0][1])["status"] == "online"


def test_the_online_message_after_a_reconnect_repeats_the_last_heartbeat(make_config):
    """Until main's fresh heartbeat lands, the console reads the readings it
    last had -- stamped now and connected -- rather than a blank."""
    fake = _FakeMqttClient()
    manager = _x_manager(make_config, fake)
    manager.connect()
    fake.broker_accepts()
    manager.publish_heartbeat(_hb(cloud_connected=False))
    fake.broker_drops()
    fake.published.clear()
    fake.broker_accepts()
    data = json.loads(fake.published[0][1])
    assert data["battery_pct"] == 71.0 and data["mission_active"] is True and data["sdk_connected"] is True
    assert data["cloud_connected"] is True and data["status"] == "online"
    assert data["timestamp"] != "2026-11-11T00:00:00+00:00"


def test_a_refused_connect_publishes_no_online(make_config):
    fake = _FakeMqttClient()
    _x_manager(make_config, fake).connect()
    fake.broker_accepts(rc=5)
    assert fake.published == []


def test_every_heartbeat_is_retained_and_marked_online(make_config):
    """So a will that lands late (a half-open connection taken over) is put
    right by the next tick, and a console subscribing late reads the latest."""
    fake = _FakeMqttClient()
    manager = _x_manager(make_config, fake)
    manager.publish_heartbeat(_hb())
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/heartbeat"
    assert qos == 0 and retain is True
    data = json.loads(payload)
    assert data["status"] == "online"
    assert HeartbeatPayload.model_validate(data) == _hb()


def test_a_clean_disconnect_publishes_offline_itself_first(make_config):
    """The broker sends no will after a DISCONNECT."""
    fake = _FakeMqttClient()
    manager = _x_manager(make_config, fake)
    manager.connect()
    fake.broker_accepts()
    fake.calls.clear()
    manager.disconnect()
    assert fake.calls == [("publish", "roverhub/site-x/robot-x/heartbeat"), "disconnect", "loop_stop"]
    _, payload, qos, retain = fake.published[-1]
    assert json.loads(payload)["status"] == "offline" and qos == 1 and retain is True


def test_disconnected_for_is_none_while_up_and_counts_from_the_drop(make_config):
    fake = _FakeMqttClient()
    manager = _x_manager(make_config, fake)
    manager.connect()
    assert manager.disconnected_for() is None  # never connected: nothing lost
    fake.broker_accepts()
    assert manager.disconnected_for() is None
    fake.broker_drops()
    down = manager.disconnected_for()
    assert down is not None and 0.0 <= down < 1.0
    fake.broker_accepts(rc=5)  # a refused reconnect: still down
    assert manager.disconnected_for() is not None
    fake.broker_accepts()
    assert manager.disconnected_for() is None


# --- the robot's log (log_feed.py, 0.0.22) ----------------------------------------


class _TopicMessage:
    def __init__(self, topic, payload):
        self.topic = topic
        self.payload = payload


def test_log_requests_are_subscribed_qos1_and_resubscribed_on_reconnect(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    manager.subscribe_commands(lambda payload: None)
    manager.subscribe_log_requests(lambda payload: None)
    assert ("roverhub/site-x/robot-x/logs/request", 1) in fake.subscriptions
    fake.subscriptions.clear()
    fake.broker_accepts()
    assert sorted(fake.subscriptions) == [("roverhub/site-x/robot-x/commands", 1),
                                          ("roverhub/site-x/robot-x/logs/request", 1)]


def test_messages_are_routed_by_topic_and_commands_stay_the_default(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    commands, requests = [], []
    manager.subscribe_commands(commands.append)
    manager.subscribe_log_requests(requests.append)
    fake.on_message(fake, None, _TopicMessage("roverhub/site-x/robot-x/logs/request", b"req"))
    fake.on_message(fake, None, _TopicMessage("roverhub/site-x/robot-x/commands", b"cmd"))
    assert requests == [b"req"] and commands == [b"cmd"]


def test_a_log_request_handler_that_raises_never_reaches_paho(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    commands = []
    manager.subscribe_log_requests(lambda payload: 1 / 0)
    manager.subscribe_commands(commands.append)
    fake.on_message(fake, None, _TopicMessage("roverhub/site-x/robot-x/logs/request", b"x"))  # no raise
    fake.on_message(fake, None, _TopicMessage("roverhub/site-x/robot-x/commands", b"cmd"))
    assert commands == [b"cmd"]


def test_publish_logs_is_qos0_and_not_retained_on_the_logs_topic(make_config):
    from shared.schemas.logs import LogBatch, LogLine

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(site_id="site-x", robot_id="robot-x"), lambda: fake)
    batch = LogBatch(robot_id="robot-x", site_id="site-x", request_id="r1", done=True,
                     lines=[LogLine(at="2026-11-13T09:00:00.000+09:00", source="bridge", level="warn",
                                    logger="robot_bridge.x", message="hello")])
    manager.publish_logs(batch)
    topic, payload, qos, retain = fake.published[-1]
    assert topic == "roverhub/site-x/robot-x/logs"
    assert qos == 0 and retain is False
    assert LogBatch.model_validate_json(payload) == batch


# --- a dead network thread (rover-jetson, 2026-11-29 12:36) ----------------
#
# A Wi-Fi blip made recv() raise OSError 113 "No route to host". paho 1.6
# catches only ConnectionError there, so the error ended its network thread:
# no on_disconnect, no reconnect, commands gone until a restart by hand.

import errno
import threading

import paho.mqtt.client as paho

from connection_manager import _socket_errors_are_connection_lost, real_mqtt_client_factory


class _BrokenSocket:
    def __init__(self, exc):
        self.exc = exc

    def recv(self, bufsize):
        raise self.exc

    def send(self, buf):
        raise self.exc

    def close(self):
        pass


def _client_on(sock):
    client = _socket_errors_are_connection_lost(paho.Client)()
    client._sock = sock
    return client


def test_the_real_factory_builds_the_hardened_client():
    assert isinstance(real_mqtt_client_factory(), paho.Client)
    assert type(real_mqtt_client_factory())._sock_recv is not paho.Client._sock_recv


def test_unpatched_paho_still_lets_no_route_to_host_escape():
    """The bug itself: if paho ever handles this, the wrapper can go."""
    client = paho.Client()
    client._sock = _BrokenSocket(OSError(errno.EHOSTUNREACH, "No route to host"))
    try:
        client._packet_read()
    except OSError as err:
        assert err.errno == errno.EHOSTUNREACH
    else:
        raise AssertionError("paho now handles EHOSTUNREACH; _socket_errors_are_connection_lost is redundant")


def test_no_route_to_host_on_read_is_a_lost_connection():
    client = _client_on(_BrokenSocket(OSError(errno.EHOSTUNREACH, "No route to host")))
    assert client._packet_read() == paho.MQTT_ERR_CONN_LOST


def test_network_unreachable_and_timeout_on_read_are_lost_connections():
    for code in (errno.ENETUNREACH, errno.ETIMEDOUT):
        client = _client_on(_BrokenSocket(OSError(code, "x")))
        assert client._packet_read() == paho.MQTT_ERR_CONN_LOST


def test_no_route_to_host_on_write_is_a_lost_connection():
    client = _client_on(_BrokenSocket(OSError(errno.EHOSTUNREACH, "No route to host")))
    client._out_packet.append({"command": paho.PINGREQ, "mid": 0, "qos": 0, "pos": 0,
                               "to_process": 2, "packet": b"\xc0\x00", "info": None})
    assert client._packet_write() == paho.MQTT_ERR_CONN_LOST


def test_would_block_still_means_try_again():
    client = _client_on(_BrokenSocket(BlockingIOError()))
    assert client._packet_read() == paho.MQTT_ERR_AGAIN


def _dead_thread():
    t = threading.Thread(target=lambda: None)
    t.start()
    t.join()
    return t


def test_a_dead_network_thread_is_restarted_and_counts_as_a_drop(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.connect()
    fake.broker_accepts()
    fake._thread = _dead_thread()
    fake.loop_started = False

    assert manager.revive_network_loop() is True
    assert fake.loop_started is True
    assert fake._thread is None  # cleared so paho's loop_start accepts a new one
    assert manager.cloud_connected is False
    assert manager.disconnected_for() is not None  # cloud_loss.py times from here


def test_a_live_network_thread_is_left_alone(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.connect()
    fake.broker_accepts()
    stop = threading.Event()
    fake._thread = threading.Thread(target=stop.wait)
    fake._thread.start()
    try:
        assert manager.revive_network_loop() is False
        assert manager.cloud_connected is True
    finally:
        stop.set()


def test_a_thread_stopped_by_disconnect_is_not_revived(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.connect()
    fake.broker_accepts()
    manager.disconnect()
    fake._thread = _dead_thread()
    assert manager.revive_network_loop() is False
    assert fake.loop_started is False


class _StubBroker:
    """Accepts TCP connections and answers each CONNECT with a CONNACK."""

    def __init__(self):
        import socket
        self._srv = socket.socket()
        self._srv.bind(("127.0.0.1", 0))
        self._srv.listen()
        self.port = self._srv.getsockname()[1]
        self.accepted = 0
        self._conns = []
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        while True:
            try:
                conn, _ = self._srv.accept()
            except OSError:
                return
            self.accepted += 1
            self._conns.append(conn)
            threading.Thread(target=self._answer, args=(conn,), daemon=True).start()

    def _answer(self, conn):
        try:
            while True:
                data = conn.recv(4096)
                if not data:
                    return
                if data[0] >> 4 == 1:  # CONNECT
                    conn.sendall(b"\x20\x02\x00\x00")
        except OSError:
            return

    def poke(self):
        """A PINGRESP on the newest connection, so the client has to read."""
        self._conns[-1].sendall(bytes([0xD0, 0x00]))

    def close(self):
        self._srv.close()
        for c in self._conns:
            c.close()


class _FailOnceSocket:
    """The live socket, until recv raises No route to host once."""

    def __init__(self, sock):
        self._sock = sock
        self._failed = False

    def recv(self, bufsize):
        if not self._failed:
            self._failed = True
            raise OSError(errno.EHOSTUNREACH, "No route to host")
        return self._sock.recv(bufsize)

    def __getattr__(self, name):
        return getattr(self._sock, name)


def test_a_real_client_reconnects_after_no_route_to_host():
    import time as _time
    broker = _StubBroker()
    client = real_mqtt_client_factory()
    client.reconnect_delay_set(min_delay=0.05, max_delay=0.2)
    connacks = []
    client.on_connect = lambda *a: connacks.append(a[3])
    try:
        client.connect("127.0.0.1", broker.port, keepalive=60)
        client.loop_start()
        deadline = _time.monotonic() + 5
        while not connacks and _time.monotonic() < deadline:
            _time.sleep(0.01)
        assert connacks == [0]
        client._sock = _FailOnceSocket(client._sock)
        broker.poke()
        deadline = _time.monotonic() + 5
        while len(connacks) < 2 and _time.monotonic() < deadline:
            _time.sleep(0.01)
        assert client._thread is not None and client._thread.is_alive()
        assert len(connacks) == 2 and broker.accepted == 2
    finally:
        client.disconnect()
        client.loop_stop()
        broker.close()


# --- network report (0.0.51) --------------------------------------------------

_NETWORK_REPORT = {
    "in_use": "wifi", "via_tunnel": False,
    "wifi": {"ssid": "lab", "signal_pct": 71, "band_ghz": 5.0},
    "lte": None, "measured_at": "2026-12-14T03:00:00Z",
}


def test_registration_carries_network(make_config):
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.network_source = lambda: dict(_NETWORK_REPORT)
    manager.publish_registration("quad")
    published = json.loads(fake.published[0][1])
    assert published["network"] == _NETWORK_REPORT
    assert BridgeRegistration.model_validate(published).network.in_use == "wifi"


def test_registration_network_defaults_to_none(make_config):
    fake = _FakeMqttClient()
    ConnectionManager(make_config(), lambda: fake).publish_registration("quad")
    assert json.loads(fake.published[0][1])["network"] is None


def test_registration_network_source_raising_is_none(make_config):
    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)

    def boom():
        raise RuntimeError("nmcli exploded")

    manager.network_source = boom
    manager.publish_registration("quad")
    assert len(fake.published) == 1
    assert json.loads(fake.published[0][1])["network"] is None


def test_broker_local_addr_is_the_socket_host(make_config):
    fake = _SocketedMqttClient(sockname=("10.0.12.101", 54321))
    assert ConnectionManager(make_config(), lambda: fake).broker_local_addr() == "10.0.12.101"


def test_broker_local_addr_is_none_when_not_connected(make_config):
    fake = _SocketedMqttClient(error=OSError("not connected"))
    assert ConnectionManager(make_config(), lambda: fake).broker_local_addr() is None
    fake2 = _FakeMqttClient()
    fake2.socket = lambda: None
    assert ConnectionManager(make_config(), lambda: fake2).broker_local_addr() is None


def test_registration_carries_survey_queue_auto_only_when_set(make_config):
    """0.0.60: a bridge with a survey queue says whether it processes by
    itself; one without (no survey controller) leaves the key out."""
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    assert "survey_queue_auto" not in json.loads(fake.published[0][1])
    manager.survey_queue_auto = False
    manager.publish_registration("quad")
    payload = json.loads(fake.published[1][1])
    assert payload["survey_queue_auto"] is False
    assert BridgeRegistration.model_validate(payload).survey_queue_auto is False


def test_registration_carries_survey_queue_blocked_only_when_set(make_config):
    """0.0.60: why the queue is waiting rides in the registration; None (not
    blocked, or no queue) leaves the key out."""
    from shared.schemas.bridge_status import BridgeRegistration

    fake = _FakeMqttClient()
    manager = ConnectionManager(make_config(), lambda: fake)
    manager.publish_registration("quad")
    assert "survey_queue_blocked" not in json.loads(fake.published[0][1])
    manager.survey_queue_blocked = "walking"
    manager.publish_registration("quad")
    payload = json.loads(fake.published[1][1])
    assert payload["survey_queue_blocked"] == "walking"
    assert BridgeRegistration.model_validate(payload).survey_queue_blocked == "walking"
