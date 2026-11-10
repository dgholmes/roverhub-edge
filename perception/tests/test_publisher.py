import json

from config import PerceptionConfig
from publisher import PerceptionPublisher
from shared.schemas.detection import Detection, Incident, PerceptionStatus


class FakeClient:
    def __init__(self):
        self.published, self.calls, self.will = [], [], None

    def username_pw_set(self, user, pw):
        self.calls.append(("auth", user, pw))

    def will_set(self, topic, payload=None, qos=0, retain=False):
        self.will = (topic, payload, qos, retain)

    def connect(self, host, port):
        # review I5: a blocking connect stops perception starting while the
        # cloud is away; it must queue and retry instead.
        raise AssertionError("must not block on the broker: use connect_async")

    def connect_async(self, host, port):
        self.calls.append(("connect", host, port))

    def loop_start(self):
        self.calls.append(("loop_start",))

    def loop_stop(self):
        pass

    def disconnect(self):
        pass

    def publish(self, topic, payload=None, qos=0, retain=False):
        self.published.append((topic, payload, qos, retain))


def cfg(**extra):
    return PerceptionConfig.from_env({"CLOUD_MQTT_URL": "mqtt://10.0.0.5:1884", "SITE_ID": "site-a",
                                      "ROBOT_ID": "rover-jetson", **extra})


def status():
    return PerceptionStatus(robot_id="rover-jetson", site_id="site-a", at="2026-11-09T00:00:00Z",
                            camera="front", source_state="live", fps=9.8, detectors=[])


def incident():
    d = Detection(label="person", confidence=0.9, bbox=(0, 0, 0.1, 0.1), camera="front", model="m")
    return Incident(incident_id="rover-jetson-abc", robot_id="rover-jetson", site_id="site-a",
                    rule_id="builtin.fall_alert", label="fallen_person", severity="critical",
                    opened_at="2026-11-09T00:00:00Z", camera="front", detections=[d], message="m")


def test_publisher_topics_and_retain():
    client = FakeClient()
    pub = PerceptionPublisher(cfg(), lambda: client)
    pub.connect()
    pub.publish_status(status())
    pub.publish_incident(incident())
    assert ("connect", "10.0.0.5", 1884) in client.calls
    topics = [(t, q, r) for t, _, q, r in client.published]
    assert topics == [("roverhub/site-a/rover-jetson/perception/status", 1, True),
                      ("roverhub/site-a/rover-jetson/incidents", 1, False)]
    assert json.loads(client.published[1][1])["incident_id"] == "rover-jetson-abc"


def test_publisher_signs_in_with_the_device_key():
    client = FakeClient()
    PerceptionPublisher(cfg(CLOUD_API_KEY="k123"), lambda: client).connect()
    assert ("auth", "rover-jetson", "k123") in client.calls


def test_no_key_no_sign_in():
    client = FakeClient()
    PerceptionPublisher(cfg(), lambda: client).connect()
    assert not any(c[0] == "auth" for c in client.calls)


def test_last_will_marks_perception_unavailable():
    client = FakeClient()
    PerceptionPublisher(cfg(), lambda: client).connect()
    topic, payload, qos, retain = client.will
    assert topic == "roverhub/site-a/rover-jetson/perception/status" and qos == 1 and retain is True
    st = PerceptionStatus.model_validate_json(payload)
    assert st.source_state == "unavailable" and st.detectors == []
