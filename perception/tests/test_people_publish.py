"""People on the console's video (schema 0.0.38): processed frames' people go
out as a PeopleFrame on roverhub/{site}/{robot}/perception/people, QoS 0, not
retained, at most PERCEPTION_PEOPLE_PUBLISH_HZ, also when nobody is seen."""
import json

import pytest

from fall import FallClassifier
from pipeline import Pipeline
from publisher import PEOPLE_TOPIC_SUFFIX, PerceptionPublisher
from shared.schemas.detection import PeopleFrame
from tests.test_pipeline import Clock, FakeAlert, FakeDetector, FakePose, FakePublisher, FakeSource, cfg, person
from tests.test_publisher import FakeClient
from tests.test_publisher import cfg as pub_cfg
from tracking import IouTracker


def _pipeline(clock, script=None, selected=None, publisher=None, fps=30.0, **env):
    pub = publisher or FakePublisher()
    p = Pipeline(cfg(**env), FakeSource(clock, fps=fps), FakeDetector(clock, script=script), FakePose(),
                 IouTracker(), FallClassifier(), FakeAlert(pub), blurrer=None, publisher=pub, clock=clock,
                 selected=selected)
    return p, pub


def _run(p, clock, seconds):
    end = clock.t + seconds
    while clock.t < end:
        p.step()


def test_each_processed_frame_goes_out_at_the_default_10_hz_with_track_ids():
    clock = Clock()
    p, pub = _pipeline(clock, script=lambda ts: person())
    _run(p, clock, 2.0)
    assert 19 <= len(pub.people) <= 21
    frame = pub.people[-1]
    assert isinstance(frame, PeopleFrame)
    assert (frame.robot_id, frame.site_id, frame.camera) == ("r", "s", "front")
    (one,) = frame.people
    assert one.label == "person" and one.track_id == "t1" and len(one.bbox) == 4
    assert frame.at.endswith("+00:00")


def test_rate_limited_below_the_frame_rate():
    clock = Clock()
    p, pub = _pipeline(clock, script=lambda ts: person(), PERCEPTION_PEOPLE_PUBLISH_HZ="4",
                       PERCEPTION_TARGET_FPS="20")
    _run(p, clock, 3.0)
    assert 11 <= len(pub.people) <= 13


def test_never_faster_than_the_rate_even_with_frames_faster():
    clock = Clock()
    p, pub = _pipeline(clock, script=lambda ts: person(), PERCEPTION_PEOPLE_PUBLISH_HZ="10",
                       PERCEPTION_TARGET_FPS="30")
    _run(p, clock, 3.0)
    assert 29 <= len(pub.people) <= 31
    stamps = [PeopleFrame.model_validate(f).at for f in pub.people]
    assert len(set(stamps)) == len(stamps)


def test_nobody_seen_is_still_published_empty():
    clock = Clock()
    p, pub = _pipeline(clock)
    _run(p, clock, 0.5)
    assert pub.people and all(f.people == [] for f in pub.people)


def test_tracked_with_fall_detection_switched_off():
    clock = Clock()
    p, pub = _pipeline(clock, script=lambda ts: person(), selected=["base.person"])
    _run(p, clock, 0.5)
    assert pub.people[-1].people[0].track_id == "t1"


def test_zero_is_off():
    clock = Clock()
    p, pub = _pipeline(clock, script=lambda ts: person(), PERCEPTION_PEOPLE_PUBLISH_HZ="0")
    _run(p, clock, 1.0)
    assert pub.people == []


def test_nothing_without_frames():
    clock = Clock()
    pub = FakePublisher()
    p = Pipeline(cfg(), FakeSource(clock, gaps=((0, 1e9),)), FakeDetector(clock), FakePose(), IouTracker(),
                 FallClassifier(), FakeAlert(pub), blurrer=None, publisher=pub, clock=clock)
    _run(p, clock, 3.0)
    assert pub.people == []


def test_a_failing_publish_never_stops_perception():
    class Broken(FakePublisher):
        def publish_people(self, frame):
            raise RuntimeError("broker gone")

    clock = Clock()
    p, pub = _pipeline(clock, script=lambda ts: person(), publisher=Broken())
    _run(p, clock, 0.5)
    assert pub.statuses                                   # still running


@pytest.mark.parametrize("raw,expected", [("", 10.0), ("0", 0.0), ("2.5", 2.5)])
def test_config(raw, expected):
    assert cfg(PERCEPTION_PEOPLE_PUBLISH_HZ=raw).people_publish_hz == expected


@pytest.mark.parametrize("raw", ["-1", "fast", "inf"])
def test_config_refuses_nonsense(raw):
    with pytest.raises(ValueError, match="PERCEPTION_PEOPLE_PUBLISH_HZ"):
        cfg(PERCEPTION_PEOPLE_PUBLISH_HZ=raw)


def test_publisher_topic_qos0_not_retained():
    client = FakeClient()
    pub = PerceptionPublisher(pub_cfg(), client_factory=lambda: client)
    frame = PeopleFrame(robot_id="rover-jetson", site_id="site-a", camera="front",
                        at="2026-11-27T00:00:00+00:00", people=[])
    pub.publish_people(frame)
    topic, payload, qos, retain = client.published[-1]
    assert PEOPLE_TOPIC_SUFFIX == "perception/people"
    assert topic == "roverhub/site-a/rover-jetson/perception/people"
    assert (qos, retain) == (0, False)
    assert PeopleFrame.model_validate(json.loads(payload)) == frame
