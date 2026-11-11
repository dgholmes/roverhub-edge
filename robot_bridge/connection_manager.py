from __future__ import annotations

import json
import logging
from typing import Callable, Optional, Tuple

from config import BridgeConfig
from shared.schemas.bridge_status import HeartbeatPayload, StateUpdate
from shared.schemas.commands import Command
from shared.schemas.low_level_telemetry import LowerStateFrame
from shared.schemas.runs import RunEvent
from shared.schemas.scan import ScanFrame
from shared.schemas.telemetry import TelemetryFrame
from shared.schemas.version import SCHEMA_VERSION

logger = logging.getLogger("robot_bridge.connection_manager")

MqttClientFactory = Callable[[], object]


def real_mqtt_client_factory():
    import paho.mqtt.client as mqtt

    return mqtt.Client()


class ConnectionManager:
    """Wraps the outbound MQTT connection from the bridge to the cloud
    broker. The bridge always connects outbound -- the cloud never dials
    in (see docs/02-system-architecture.md)."""

    def __init__(self, config: BridgeConfig, mqtt_client_factory: MqttClientFactory):
        self._config = config
        self._client = mqtt_client_factory()

    def connect(self) -> None:
        host, port = self._parse_broker_url(self._config.cloud_mqtt_url)
        key = getattr(self._config, "cloud_api_key", "")
        if key:
            # The cloud broker's sign-in (cloud_auth.py): username robot_id,
            # password this robot's device key.
            self._client.username_pw_set(self._config.robot_id, key)
        self._client.connect(host, port)
        self._client.loop_start()

    def disconnect(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def publish_registration(self, robot_type: str, host: Optional[dict] = None) -> None:
        # Retained so a backend that starts (or restarts) after this
        # bridge already sent its registration still receives it -- the
        # in-memory RobotRegistry only ever *creates* a record from this
        # message (mark_seen()/update_state() only update an existing
        # one), so a non-retained, one-shot registration was silently
        # invisible to any late subscriber even while telemetry/heartbeat
        # kept flowing normally. main.py also re-publishes this on every
        # heartbeat tick as a second, retain-independent self-heal in case
        # the broker itself doesn't persist retained messages across a
        # restart (this project's mosquitto.conf sets persistence false).
        #
        # schema_version is the wire-contract handshake. shared/schemas/ is
        # its own repo (github.com/dgholmes/roverhub-shared) since 2026-08-11, but
        # it is still provisioned per-device: cloned on some, scp'd on older ones
        # with no git at all. So an edge device can silently end up on a different
        # schema revision than the cloud -- which surfaces as missing/None fields
        # rather than an error. Announcing it here lets the backend detect that on
        # connect and say so, instead of quietly producing bad data. See
        # shared/schemas/version.py.
        #
        # The payload is shared.schemas.bridge_status.BridgeRegistration, but
        # built as a dict on purpose: importing that class (new at 0.0.9) would
        # make this module fail at import on a device whose shared/ lags. `host`
        # is EdgeHostInfo as a dict (host_info.py), or None when not collected.
        topic = f"roverhub/admin/{self._config.bridge_id}/register"
        payload = {
            "bridge_id": self._config.bridge_id,
            "site_id": self._config.site_id,
            "robot_id": self._config.robot_id,
            "robot_type": robot_type,
            "schema_version": SCHEMA_VERSION,
            "host": host,
            # The map nav is localised on (0.0.16): lets the backend refuse a
            # route on another map before START_MISSION. None without nav.
            "nav_map_id": (self._config.nav_map_id or None) if self._config.nav_enabled else None,
        }
        self._client.publish(topic, json.dumps(payload), qos=1, retain=True)

    def publish_telemetry(self, frame: TelemetryFrame) -> None:
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/telemetry"
        self._client.publish(topic, frame.model_dump_json(), qos=0)

    def publish_state(self, update: StateUpdate) -> None:
        # Retained for the same reason as publish_registration above:
        # this is only published on change (telemetry_reader.py's
        # compute_abstract_state comparison), so a frontend that connects
        # or reloads while the robot's state hasn't changed recently would
        # otherwise never learn the real current state and would sit on
        # its own hardcoded 'STAND' default indefinitely -- live-reported
        # as "UI shows Standing even though the robot is at stand_down/
        # passive."
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/state"
        self._client.publish(topic, update.model_dump_json(), qos=1, retain=True)

    def publish_heartbeat(self, payload: HeartbeatPayload) -> None:
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/heartbeat"
        self._client.publish(topic, payload.model_dump_json(), qos=0)

    def publish_lower_state(self, frame: LowerStateFrame) -> None:
        # Only ever published when low_level_enabled is on (DDS wired up on
        # a Jetson/Raspberry Pi) -- see low_level_reader.py. qos=0 like
        # telemetry: this is decimated but still relatively high-frequency
        # (IMU/motor state), not worth guaranteed delivery.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/lower_state"
        self._client.publish(topic, frame.model_dump_json(), qos=0)

    def subscribe_commands(self, on_command: Callable[[bytes], None]) -> None:
        """Subscribe to the command topic, and re-subscribe on every reconnect.

        paho is created with clean_session=True (the default), so the broker
        discards this subscription whenever the connection drops. paho's
        automatic reconnect restores the *connection* but not the
        subscriptions -- they only come back if re-issued from on_connect.

        Without that, a single broker blip left the bridge in a state where it
        still published telemetry, heartbeat and registration perfectly (so it
        reported itself online) but silently received no commands ever again.
        That is indistinguishable, from the operator's side, from the event-loop
        starvation bug in dobot_adapter._call: every command just sits at
        "Sending..." forever.
        """
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/commands"
        self._client.on_message = lambda client, userdata, message: on_command(message.payload)

        def _on_connect(client, userdata, flags, rc, *args) -> None:
            if rc != 0:
                logger.error("MQTT connect failed (rc=%s); commands will not arrive", rc)
                return
            client.subscribe(topic, qos=1)
            logger.info("subscribed to %s", topic)

        def _on_disconnect(client, userdata, rc, *args) -> None:
            # rc != 0 is an unexpected drop. Logged because the bridge stays
            # outwardly healthy through one, so there is otherwise no trace.
            if rc != 0:
                logger.warning("MQTT connection lost (rc=%s); will resubscribe on reconnect", rc)

        self._client.on_connect = _on_connect
        self._client.on_disconnect = _on_disconnect
        self._client.subscribe(topic, qos=1)

    def publish_ack(self, command: Command) -> None:
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/ack"
        self._client.publish(topic, command.model_dump_json(), qos=1)

    def publish_run_event(self, event: RunEvent) -> None:
        # Not retained: a run event is a moment, and the cloud's HTTP upload is
        # the durable copy. qos 1 so a live viewer does not miss a step.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/run"
        self._client.publish(topic, event.model_dump_json(), qos=1, retain=False)

    def publish_scan(self, frame: ScanFrame) -> None:
        # The lidar in the map frame (scan_feed.py), about twice a second.
        # qos 0 like telemetry, and never retained: a frame is out of date
        # half a second later, and a viewer arriving late wants the next one.
        topic = f"roverhub/{self._config.site_id}/{self._config.robot_id}/scan"
        self._client.publish(topic, frame.model_dump_json(), qos=0, retain=False)


    @staticmethod
    def _parse_broker_url(url: str) -> Tuple[str, int]:
        without_scheme = url.split("://", 1)[-1]
        host, _, port = without_scheme.partition(":")
        return host, int(port) if port else 1883
