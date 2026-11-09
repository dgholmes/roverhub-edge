"""MQTT out: perception status (retained) and incidents.

Topics (docs/02-system-architecture.md):
  roverhub/{site}/{robot}/perception/status  QoS 1, retained -- PerceptionStatus
  roverhub/{site}/{robot}/incidents          QoS 1           -- Incident
Signs in to the broker like robot_bridge does (username robot_id, password the
device key) when CLOUD_API_KEY is set. A last will marks perception
"unavailable", so a crashed service doesn't leave a retained "live" behind.

The will's `at` is when the CURRENT broker session began, not when the
service died: MQTT fixes a will's payload at connect time, and the broker
publishes it unchanged. It is refreshed before every reconnect, so it is
never older than the session it belongs to. Read a will's `at` as "last
connected", not "died at".
"""
from __future__ import annotations

import logging
from datetime import datetime, timezone
from typing import Callable, Tuple

from config import PerceptionConfig
from shared.schemas.detection import Incident, PerceptionStatus

log = logging.getLogger(__name__)


def real_mqtt_client_factory():
    import paho.mqtt.client as mqtt

    return mqtt.Client()


def _broker(url: str) -> Tuple[str, int]:
    rest = url.split("://", 1)[-1]
    host, _, port = rest.partition(":")
    return host or "localhost", int(port or 1883)


class PerceptionPublisher:
    def __init__(self, config: PerceptionConfig, client_factory: Callable[[], object] = real_mqtt_client_factory):
        self.config = config
        self._client = client_factory()
        base = f"roverhub/{config.site_id}/{config.robot_id}"
        self.status_topic = f"{base}/perception/status"
        self.incident_topic = f"{base}/incidents"

    def connect(self) -> None:
        cfg = self.config
        if cfg.cloud_api_key:
            self._client.username_pw_set(cfg.robot_id, cfg.cloud_api_key)
        self._set_will()
        # paho reuses the will on reconnect: refresh its time first.
        self._client.on_disconnect = lambda client, userdata, rc: self._set_will()
        host, port = _broker(cfg.cloud_mqtt_url)
        # Asynchronous: with the cloud away, perception still starts, detects
        # and keeps evidence; paho queues QoS 1 messages and reconnects
        # (review I5).
        self._client.connect_async(host, port)
        self._client.loop_start()

    def _set_will(self) -> None:
        cfg = self.config
        gone = PerceptionStatus(robot_id=cfg.robot_id, site_id=cfg.site_id,
                                at=datetime.now(timezone.utc).isoformat(), camera=cfg.camera,
                                source_state="unavailable", detectors=[])
        self._client.will_set(self.status_topic, gone.model_dump_json(), qos=1, retain=True)

    def disconnect(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def publish_status(self, status: PerceptionStatus) -> None:
        self._client.publish(self.status_topic, status.model_dump_json(), qos=1, retain=True)

    def publish_incident(self, incident: Incident) -> None:
        log.info("incident %s: %s", incident.incident_id, incident.message)
        self._client.publish(self.incident_topic, incident.model_dump_json(), qos=1, retain=False)
