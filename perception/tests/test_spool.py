"""The incident spool: an alert raised while the cloud is away survives a
restart and goes out once, oldest first, with its original timestamp."""
import json
import threading
from types import SimpleNamespace

from config import PerceptionConfig
from publisher import PerceptionPublisher
from shared.schemas.detection import Detection, Incident
from spool import IncidentSpool


def incident(n=1, opened_at="2026-11-09T00:00:00+00:00", pending=True):
    d = Detection(label="person", confidence=0.9, bbox=(0, 0, 0.1, 0.1), camera="front", model="m")
    return Incident(incident_id=f"rover-jetson-{n:012x}", robot_id="rover-jetson", site_id="site-a",
                    rule_id="builtin.fall_alert", label="fallen_person", severity="critical",
                    opened_at=opened_at, camera="front", detections=[d],
                    evidence_pending=pending, message="m")


class OfflineClient:
    """paho as seen by the publisher: publish() assigns a mid and queues while
    disconnected; on_publish(mid) fires only when the broker acknowledges."""

    def __init__(self):
        self.published, self.on_publish, self.on_connect, self.on_disconnect = [], None, None, None
        self._mid = 0
        self._lock = threading.Lock()

    def username_pw_set(self, user, pw):
        pass

    def will_set(self, *a, **k):
        pass

    def connect_async(self, host, port):
        pass

    def loop_start(self):
        pass

    def loop_stop(self):
        pass

    def disconnect(self):
        pass

    def publish(self, topic, payload=None, qos=0, retain=False):
        with self._lock:
            self._mid += 1
            mid = self._mid
        self.published.append((mid, topic, payload))
        return SimpleNamespace(mid=mid, rc=4)   # MQTT_ERR_NO_CONN: queued for later

    def incidents(self):
        return [(mid, json.loads(p)) for mid, t, p in self.published if t.endswith("/incidents")]

    def broker_acks_everything(self):
        for mid, _ in self.incidents():
            self.on_publish(self, None, mid)

    def reconnects(self):
        self.on_connect(self, None, {}, 0)


def cfg():
    return PerceptionConfig.from_env({"CLOUD_MQTT_URL": "mqtt://10.0.0.5:1884", "SITE_ID": "site-a",
                                      "ROBOT_ID": "rover-jetson"})


def publisher(spool, client, refresh=None):
    pub = PerceptionPublisher(cfg(), lambda: client, spool=spool, refresh=refresh)
    pub.connect()
    return pub


# --- the restart scenario --------------------------------------------------------

def test_offline_incident_survives_restart_and_is_published_once_with_its_timestamp(tmp_path):
    spool_dir = tmp_path / "spool"
    original = incident(1, opened_at="2026-11-09T03:04:05.678000+00:00")

    # Process 1: the alert is spooled, handed to paho, never acknowledged.
    before = OfflineClient()
    spool = IncidentSpool(str(spool_dir))
    pub = publisher(spool, before)
    spool.put(original, b"\xff\xd8jpeg\xff\xd9")
    pub.publish_incident(original)
    assert len(before.incidents()) == 1
    # ...and the process dies: paho's in-memory queue goes with it.

    # Process 2: start-up drains the spool, the broker comes back.
    after = OfflineClient()
    spool2 = IncidentSpool(str(spool_dir))
    pub2 = publisher(spool2, after)
    assert pub2.drain() == 1
    after.reconnects()          # on_connect asks for a drain: nothing new may go out
    assert pub2.drain() == 0
    after.broker_acks_everything()

    [(_, sent)] = after.incidents()
    assert sent["incident_id"] == original.incident_id
    assert sent["opened_at"] == "2026-11-09T03:04:05.678000+00:00"
    assert spool2.pending() == []           # confirmed, so removed
    assert pub2.drain() == 0                 # and never sent again


def test_acknowledged_incident_leaves_the_spool(tmp_path):
    client = OfflineClient()
    spool = IncidentSpool(str(tmp_path))
    pub = publisher(spool, client)
    inc = incident(2)
    spool.put(inc, None)
    pub.publish_incident(inc)
    assert [e.incident_id for e in spool.pending()] == [inc.incident_id]
    client.broker_acks_everything()
    assert spool.pending() == []


def test_ack_that_arrives_before_publish_returns_still_clears_the_spool(tmp_path):
    """paho can deliver PUBACK on its network thread before publish() has
    returned the mid to us."""
    spool = IncidentSpool(str(tmp_path))

    class FastBroker(OfflineClient):
        def publish(self, topic, payload=None, qos=0, retain=False):
            info = super().publish(topic, payload, qos, retain)
            self.on_publish(self, None, info.mid)
            return info

    pub = publisher(spool, FastBroker())
    inc = incident(3)
    spool.put(inc, None)
    pub.publish_incident(inc)
    assert spool.pending() == []


def test_reconnect_drains_what_was_never_handed_to_paho(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    client = OfflineClient()
    pub = publisher(spool, client)
    spool.put(incident(4), None)             # spooled, but publish raised before paho took it
    client.reconnects()
    assert pub.drain() == 1
    assert len(client.incidents()) == 1


def test_drain_is_oldest_first(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    for n in (5, 6, 7):
        spool.put(incident(n), None)
    client = OfflineClient()
    publisher(spool, client).drain()
    assert [i["incident_id"][-1] for _, i in client.incidents()] == ["5", "6", "7"]


def test_drain_lets_refresh_attach_evidence_uploaded_since(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    spool.put(incident(8, pending=True), b"\xff\xd8x\xff\xd9")
    seen = []

    def refresh(inc, jpeg):
        seen.append(jpeg)
        return inc.model_copy(update={"evidence_snapshot_ids": ["snap-8"], "evidence_pending": False})

    client = OfflineClient()
    publisher(spool, client, refresh=refresh).drain()
    [(_, sent)] = client.incidents()
    assert sent["evidence_snapshot_ids"] == ["snap-8"] and sent["evidence_pending"] is False
    assert seen == [b"\xff\xd8x\xff\xd9"]


def test_a_failing_refresh_still_publishes_the_incident(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    spool.put(incident(9), None)

    def refresh(inc, jpeg):
        raise OSError("cloud away")

    client = OfflineClient()
    publisher(spool, client, refresh=refresh).drain()
    assert len(client.incidents()) == 1


# --- the spool itself ------------------------------------------------------------

def test_bound_by_count_keeps_the_newest(tmp_path):
    spool = IncidentSpool(str(tmp_path), max_entries=3, max_bytes=10**9)
    for n in range(1, 6):
        spool.put(incident(n), b"x" * 10)
    assert [e.incident_id[-1] for e in spool.pending()] == ["3", "4", "5"]
    assert len(list(tmp_path.glob("*.jpg"))) == 3


def test_bound_by_bytes_keeps_the_newest(tmp_path):
    spool = IncidentSpool(str(tmp_path), max_entries=100, max_bytes=5000)
    for n in range(1, 6):
        spool.put(incident(n), b"x" * 2000)
    kept = spool.pending()
    assert [e.incident_id[-1] for e in kept] == ["4", "5"]
    assert sum(f.stat().st_size for f in tmp_path.iterdir() if f.is_file()) <= 5000


def test_a_single_oversized_entry_is_still_kept(tmp_path):
    spool = IncidentSpool(str(tmp_path), max_entries=10, max_bytes=100)
    spool.put(incident(1), b"x" * 1000)
    assert [e.incident_id[-1] for e in spool.pending()] == ["1"]


def test_corrupt_entry_is_moved_aside_and_skipped(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    spool.put(incident(1), b"img")
    spool.put(incident(2), None)
    [first, second] = sorted(tmp_path.glob("*.json"))
    first.write_text("{not json", encoding="utf-8")
    (tmp_path / "00000000000000000001-garbage.json").write_text('{"incident_id": 3}', encoding="utf-8")

    client = OfflineClient()
    assert publisher(IncidentSpool(str(tmp_path)), client).drain() == 1
    assert [i["incident_id"][-1] for _, i in client.incidents()] == ["2"]
    aside = sorted(p.name for p in (tmp_path / "corrupt").iterdir())
    assert first.name in aside and first.with_suffix(".jpg").name in aside
    assert "00000000000000000001-garbage.json" in aside


def test_leftover_temp_files_are_ignored(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    (tmp_path / "00000000000000000001-rover-jetson-x.json.tmp").write_text("{", encoding="utf-8")
    spool.put(incident(1), None)
    assert [e.incident_id[-1] for e in IncidentSpool(str(tmp_path)).pending()] == ["1"]
    assert not list(tmp_path.glob("*.tmp"))


def test_writes_are_atomic_replace(tmp_path, monkeypatch):
    """A crash between writing and renaming leaves no half entry behind."""
    import os

    import spool as spool_mod
    spool = IncidentSpool(str(tmp_path))

    def crash(src, dst):
        raise OSError("power cut")

    monkeypatch.setattr(spool_mod.os, "replace", crash)
    try:
        spool.put(incident(1), b"img")
    except OSError:
        pass
    monkeypatch.setattr(spool_mod.os, "replace", os.replace)
    assert IncidentSpool(str(tmp_path)).pending() == []


def test_image_is_kept_beside_the_incident(tmp_path):
    spool = IncidentSpool(str(tmp_path))
    spool.put(incident(1), b"\xff\xd8abc\xff\xd9")
    [entry] = spool.pending()
    assert spool.image(entry) == b"\xff\xd8abc\xff\xd9"
    assert entry.incident.opened_at == "2026-11-09T00:00:00+00:00"


def test_unsafe_incident_id_is_refused(tmp_path):
    import pytest

    spool = IncidentSpool(str(tmp_path))
    bad = incident(1).model_copy(update={"incident_id": "../escape"})
    with pytest.raises(ValueError):
        spool.put(bad, None)
