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

    def connect(self, host, port):
        self.connected_to = (host, port)

    def loop_start(self):
        self.loop_started = True

    def loop_stop(self):
        self.loop_started = False

    def disconnect(self):
        self.connected_to = None

    def publish(self, topic, payload, qos=0, retain=False):
        self.published.append((topic, payload, qos, retain))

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
