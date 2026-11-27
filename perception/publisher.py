"""MQTT out: perception status (retained) and incidents.

Topics (docs/02-system-architecture.md):
  roverhub/{site}/{robot}/perception/status  QoS 1, retained -- PerceptionStatus
  roverhub/{site}/{robot}/incidents          QoS 1           -- Incident
  roverhub/{site}/{robot}/perception/people  QoS 0           -- PeopleFrame (0.0.38)
The people topic is not retained and best effort: a frame is worth nothing a
tenth of a second later, so a lost one is never re-sent, and publish_people
only hands it to paho (which sends it on its own thread), never waiting on the
broker -- the inference loop calls it.
Signs in to the broker with config.mqtt_username / config.device_key: its own
identity when PERCEPTION_DEVICE_KEY is set, otherwise the bridge's (username
robot_id, password CLOUD_API_KEY), and not at all when neither is set. A last
will marks perception "unavailable", so a crashed service doesn't leave a
retained "live" behind.

The will's `at` is when the CURRENT broker session began, not when the
service died: MQTT fixes a will's payload at connect time, and the broker
publishes it unchanged. It is refreshed before every reconnect, so it is
never older than the session it belongs to. Read a will's `at` as "last
connected", not "died at".

Incidents and the spool (spool.py): alerts.py writes each incident to the
spool before publishing it. When the broker acknowledges it (on_publish, QoS 1
PUBACK) it is removed. drain() publishes whatever is still spooled and not
already handed to paho -- at start-up, and after every reconnect -- oldest
first, unchanged, so an incident keeps its original opened_at. An incident id
is handed to paho at most once per process: paho itself re-sends what it holds
after a reconnect, so draining it again would send it twice.
"""
from __future__ import annotations

import logging
import threading
from collections import deque
from datetime import datetime, timezone
from typing import Callable, Deque, Dict, Optional, Set, Tuple

from config import PerceptionConfig
from shared.schemas.detection import Incident, PeopleFrame, PerceptionStatus

log = logging.getLogger(__name__)

# Topic suffixes under roverhub/{site}/{robot}/ (docs/02-system-architecture.md).
STATUS_TOPIC_SUFFIX = "perception/status"
PEOPLE_TOPIC_SUFFIX = "perception/people"
INCIDENT_TOPIC_SUFFIX = "incidents"

# paho's MQTT_ERR_SUCCESS and MQTT_ERR_NO_CONN: for QoS 1 both mean "paho has
# it and will deliver it", the second once the broker is back.
_HANDED_OVER = (0, 4)

# refresh(incident, spooled_jpeg) -> incident, applied to a spooled incident
# before it is re-published (evidence.EvidenceStore.complete).
Refresh = Callable[[Incident, Optional[bytes]], Incident]


def real_mqtt_client_factory():
    import paho.mqtt.client as mqtt

    return mqtt.Client()


def _broker(url: str) -> Tuple[str, int]:
    rest = url.split("://", 1)[-1]
    host, _, port = rest.partition(":")
    return host or "localhost", int(port or 1883)


class PerceptionPublisher:
    def __init__(self, config: PerceptionConfig, client_factory: Callable[[], object] = real_mqtt_client_factory,
                 spool=None, refresh: Optional[Refresh] = None):
        self.config = config
        self._client = client_factory()
        base = f"roverhub/{config.site_id}/{config.robot_id}"
        self.status_topic = f"{base}/{STATUS_TOPIC_SUFFIX}"
        self.people_topic = f"{base}/{PEOPLE_TOPIC_SUFFIX}"
        self.incident_topic = f"{base}/{INCIDENT_TOPIC_SUFFIX}"
        self.spool = spool
        self.refresh = refresh
        self._lock = threading.Lock()
        self._inflight: Dict[int, str] = {}      # mid -> incident_id, awaiting PUBACK
        self._handed: Set[str] = set()           # incident ids paho holds or is sending
        # PUBACKs that beat publish() returning their mid (status acks land
        # here too, harmlessly). Bounded: mids recycle only after 65535.
        self._early_acks: Deque[int] = deque(maxlen=256)
        self._drain_wanted = threading.Event()
        self._drain_lock = threading.Lock()

    def connect(self) -> None:
        cfg = self.config
        if cfg.device_key:
            self._client.username_pw_set(cfg.mqtt_username, cfg.device_key)
        self._set_will()
        # paho reuses the will on reconnect: refresh its time first.
        self._client.on_disconnect = lambda client, userdata, rc: self._set_will()
        self._client.on_connect = self._on_connect
        self._client.on_publish = self._on_publish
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

    def publish_people(self, frame: PeopleFrame) -> None:
        """QoS 0, not retained. paho queues it and returns; with the broker
        away it is dropped (MQTT_ERR_NO_CONN), which is right for a live feed."""
        self._client.publish(self.people_topic, frame.model_dump_json(), qos=0, retain=False)

    def publish_incident(self, incident: Incident) -> None:
        log.info("incident %s: %s", incident.incident_id, incident.message)
        self._publish_tracked(incident)

    # --- delivery tracking -------------------------------------------------

    def _publish_tracked(self, incident: Incident) -> bool:
        """Hand an incident to paho unless it already has it. True if handed."""
        iid = incident.incident_id
        with self._lock:
            if iid in self._handed:
                return False
            self._handed.add(iid)
        try:
            info = self._client.publish(self.incident_topic, incident.model_dump_json(), qos=1, retain=False)
        except Exception:
            with self._lock:
                self._handed.discard(iid)
            raise
        mid = getattr(info, "mid", None)
        rc = getattr(info, "rc", 0)
        if rc not in _HANDED_OVER:
            with self._lock:
                self._handed.discard(iid)
            log.warning("incident %s not queued by the MQTT client (rc=%s); it stays spooled", iid, rc)
            return False
        if mid is None:
            return True
        with self._lock:
            acked = mid in self._early_acks
            if acked:
                self._early_acks.remove(mid)
            else:
                self._inflight[mid] = iid
        if acked:
            self._confirmed(iid)
        return True

    def _on_publish(self, client, userdata, mid) -> None:
        with self._lock:
            iid = self._inflight.pop(mid, None)
            if iid is None:
                self._early_acks.append(mid)
                return
        self._confirmed(iid)

    def _confirmed(self, incident_id: str) -> None:
        with self._lock:
            self._handed.discard(incident_id)
        if self.spool is not None:
            try:
                self.spool.remove(incident_id)
            except Exception:
                log.exception("could not remove delivered incident %s from the spool", incident_id)

    # --- draining the spool ------------------------------------------------

    def _on_connect(self, client, userdata, flags, rc) -> None:
        if rc == 0:
            self.request_drain()

    def request_drain(self) -> None:
        self._drain_wanted.set()

    def drain(self) -> int:
        """Publish every spooled incident paho does not already hold, oldest
        first. Returns how many were handed over. Synchronous (refresh may do
        HTTP): call it from the drainer thread, never paho's."""
        if self.spool is None:
            return 0
        sent = 0
        with self._drain_lock:
            for entry in self.spool.pending():
                with self._lock:
                    if entry.incident_id in self._handed:
                        continue
                incident = entry.incident
                if self.refresh is not None:
                    try:
                        incident = self.refresh(incident, self.spool.image(entry))
                    except Exception:
                        log.exception("could not refresh spooled incident %s; sending it as spooled",
                                      entry.incident_id)
                try:
                    if self._publish_tracked(incident):
                        sent += 1
                        log.info("re-sent spooled incident %s (opened %s)", incident.incident_id,
                                 incident.opened_at)
                except Exception:
                    log.exception("could not re-send spooled incident %s", entry.incident_id)
        return sent

    def run_drainer(self, stop: threading.Event, every_s: float = 300.0) -> None:
        """Drain when asked (start-up, reconnect) and every `every_s` anyway."""
        while not stop.is_set():
            self._drain_wanted.wait(every_s)
            if stop.is_set():
                return
            self._drain_wanted.clear()
            try:
                self.drain()
            except Exception:
                log.exception("draining the incident spool failed")
