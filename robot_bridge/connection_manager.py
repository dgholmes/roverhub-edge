from __future__ import annotations

import json
import logging
import threading
import time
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

    client = mqtt.Client()
    # paho re-raises an exception from a callback out of its network loop by
    # default, which ends the loop thread -- and with it every reconnect, for
    # good, while the process stays up. Our callbacks catch their own; this is
    # the second line, and enable_logger is where paho then says so.
    client.suppress_exceptions = True
    client.enable_logger(logging.getLogger("robot_bridge.paho"))
    return client


ConnectListener = Callable[[], None]


class ConnectionManager:
    """Wraps the outbound MQTT connection from the bridge to the cloud
    broker. The bridge always connects outbound -- the cloud never dials
    in (see docs/02-system-architecture.md).

    RECONNECTING (tracker 2-02)
    ---------------------------
    paho's loop_start() thread reconnects on its own after a drop: it waits
    reconnect_delay_set's delay (RECONNECT_BACKOFF_MIN_S, doubling up to
    RECONNECT_BACKOFF_MAX_S, reset by a successful CONNACK) and dials again,
    forever. What it does not restore is everything else:

      * Subscriptions. The client is clean_session=True (paho's default), so
        the broker forgets them with the session; only on_connect re-issues
        them. This class keeps the list and re-subscribes on every connect.
      * Retained registration and state. They stay on the broker across OUR
        drop, but not across a broker restart (mosquitto.conf has persistence
        false), and a state change during the outage never reached anyone.
        Connect listeners (main) send both again on every connect.
      * Publishes made while down. QoS 1 ones (state, acks, run events,
        registration) wait in paho's queue and go out after the reconnect, in
        order; QoS 0 ones (telemetry, heartbeat, lower_state, scan) are
        dropped. Nothing here replays a command: a command that arrives is
        executed once, when it arrives.

    A drop is noticed when the socket errors or, for a path that silently
    stops carrying anything, when a keepalive ping (MQTT_KEEPALIVE_S) goes
    unanswered -- within about twice the keepalive. `cloud_connected` is the
    honest answer in between: True only from a CONNACK to the next drop.
    """

    def __init__(self, config: BridgeConfig, mqtt_client_factory: MqttClientFactory):
        self._config = config
        self._client = mqtt_client_factory()
        # Set and cleared on paho's thread, read anywhere: a bool is enough.
        self._connected = False
        self._lock = threading.Lock()
        # topic -> qos, re-subscribed on every connect.
        self._subscriptions: dict[str, int] = {}
        self._connect_listeners: list[ConnectListener] = []
        self._connects = 0
        self._dropped_at: Optional[float] = None
        # Installed before connect(), so the first CONNACK goes through the
        # same path as every later one.
        self._client.on_connect = self._on_connect
        self._client.on_disconnect = self._on_disconnect

    @property
    def cloud_connected(self) -> bool:
        """True between a successful CONNACK and the next drop -- never
        assumed. What the heartbeat reports as cloud_connected."""
        return self._connected

    def add_connect_listener(self, listener: ConnectListener) -> None:
        """Called after every successful connect, the first included, once the
        subscriptions have been re-issued. Runs on paho's network thread: it
        must not block, and should hand real work to the event loop."""
        self._connect_listeners.append(listener)

    def connect(self) -> None:
        host, port = self._parse_broker_url(self._config.cloud_mqtt_url)
        key = getattr(self._config, "cloud_api_key", "")
        if key:
            # The cloud broker's sign-in (cloud_auth.py): username robot_id,
            # password this robot's device key.
            self._client.username_pw_set(self._config.robot_id, key)
        self._client.reconnect_delay_set(
            min_delay=self._config.reconnect_backoff_min_s,
            max_delay=self._config.reconnect_backoff_max_s,
        )
        # Synchronous on purpose: a broker that refuses at startup still ends
        # the start (systemd retries it). From here on paho's own thread
        # reconnects.
        self._client.connect(host, port, keepalive=self._config.mqtt_keepalive_s)
        self._client.loop_start()

    def disconnect(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def _on_connect(self, client, userdata, flags, rc, *args) -> None:
        """paho's thread, on every CONNACK. Never raises (see
        real_mqtt_client_factory)."""
        try:
            if rc != 0:
                # Refused (5: not authorised -- a wrong CLOUD_API_KEY). paho
                # keeps retrying with backoff; nothing is subscribed meanwhile.
                self._connected = False
                logger.error("MQTT connect refused (rc=%s); commands will not arrive, retrying", rc)
                return
            with self._lock:
                self._connected = True
                self._connects += 1
                first = self._connects == 1
                down_for = None if self._dropped_at is None else time.monotonic() - self._dropped_at
                self._dropped_at = None
                subscriptions = list(self._subscriptions.items())
            for topic, qos in subscriptions:
                client.subscribe(topic, qos=qos)
                logger.info("subscribed to %s", topic)
            if first:
                logger.info("MQTT connected")
            else:
                logger.warning("MQTT reconnected%s; resubscribed and republishing registration and state",
                               "" if down_for is None else f" after {down_for:.0f}s")
        except Exception:
            logger.exception("MQTT on_connect failed")
            return
        for listener in list(self._connect_listeners):
            try:
                listener()
            except Exception:
                logger.exception("MQTT connect listener failed")

    def _on_disconnect(self, client, userdata, rc, *args) -> None:
        try:
            with self._lock:
                self._connected = False
                if self._dropped_at is None:
                    self._dropped_at = time.monotonic()
            # rc != 0 is an unexpected drop. Logged because the bridge stays
            # outwardly healthy through one, so there is otherwise no trace.
            if rc != 0:
                logger.warning("MQTT connection lost (rc=%s); reconnecting with backoff", rc)
        except Exception:
            logger.exception("MQTT on_disconnect failed")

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

        def _on_message(client, userdata, message) -> None:
            # Never raises: an exception here would end paho's loop thread.
            try:
                on_command(message.payload)
            except Exception:
                logger.exception("command handler failed for a message on %s", topic)

        self._client.on_message = _on_message
        with self._lock:
            self._subscriptions[topic] = 1
        # Now as well as on every connect: the first CONNACK may already have
        # come and gone. A second SUBSCRIBE to the same topic is harmless.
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
