"""Greeter mode's people feed (people_feed.py, 0.0.36): every processed
frame's tracked people go to the bridge on loopback UDP -- also a frame with
nobody in it, and also with base.fall switched off (the tracker then runs for
the feed alone)."""
import json

from people_feed import PeopleFeed, encode
from tests.test_pipeline import Clock, FakeDetector, FakePose, FakePublisher, FakeAlert, FakeSource, cfg, person
from pipeline import Pipeline
from fall import FallClassifier
from tracking import IouTracker


class FakeSocket:
    def __init__(self, fail=False):
        self.sent, self.fail = [], fail

    def sendto(self, data, address):
        if self.fail:
            raise ConnectionRefusedError("nobody listening")
        self.sent.append((json.loads(data), address))

    def close(self):
        pass


def _pipeline(clock, feed, script=None, selected=None):
    pub = FakePublisher()
    p = Pipeline(cfg(), FakeSource(clock), FakeDetector(clock, script=script), FakePose(), IouTracker(),
                 FallClassifier(), FakeAlert(pub), blurrer=None, publisher=pub, clock=clock,
                 selected=selected, people_feed=feed)
    return p


def _run(p, clock, seconds):
    end = clock.t + seconds
    while clock.t < end:
        p.step()


def test_each_processed_frame_is_sent_with_track_ids():
    clock = Clock()
    sock = FakeSocket()
    feed = PeopleFeed(47811, sock=sock)
    p = _pipeline(clock, feed, script=lambda ts: person())
    _run(p, clock, 1.0)
    assert 9 <= len(sock.sent) <= 11
    message, address = sock.sent[-1]
    assert address == ("127.0.0.1", 47811)
    assert message["v"] == 1 and message["source"] == feed.source and message["camera"] == "front"
    (one,) = message["people"]
    assert one["track_id"] == "t1" and len(one["bbox"]) == 4


def test_nobody_seen_is_still_sent():
    clock = Clock()
    sock = FakeSocket()
    p = _pipeline(clock, PeopleFeed(sock=sock))
    _run(p, clock, 0.5)
    assert sock.sent and all(m["people"] == [] for m, _ in sock.sent)


def test_tracked_with_fall_detection_switched_off():
    clock = Clock()
    sock = FakeSocket()
    p = _pipeline(clock, PeopleFeed(sock=sock), script=lambda ts: person(),
                  selected=["base.person", "base.pose"])
    _run(p, clock, 0.5)
    assert sock.sent[-1][0]["people"][0]["track_id"] == "t1"


def test_nobody_listening_never_stops_perception():
    clock = Clock()
    p = _pipeline(clock, PeopleFeed(sock=FakeSocket(fail=True)), script=lambda ts: person())
    _run(p, clock, 0.5)                     # no exception


def test_without_a_feed_nothing_changes():
    clock = Clock()
    p = _pipeline(clock, None, script=lambda ts: person())
    _run(p, clock, 0.5)


def test_encode_keeps_keypoints_and_caps_people():
    det = person().model_copy(update={"track_id": "t4", "keypoints": [(0.1, 0.2, 0.9)] * 17})
    message = json.loads(encode("s", 1.5, "front", [det] * 40))
    assert len(message["people"]) == 16
    assert message["people"][0]["keypoints"][0] == [0.1, 0.2, 0.9]


def test_the_port_is_configurable_and_zero_is_off():
    assert cfg().people_feed_port == 47811
    assert cfg(PERCEPTION_PEOPLE_FEED_PORT="0").people_feed_port == 0
    assert cfg(PERCEPTION_PEOPLE_FEED_PORT="50000").people_feed_port == 50000
    import pytest

    with pytest.raises(ValueError):
        cfg(PERCEPTION_PEOPLE_FEED_PORT="70000")
