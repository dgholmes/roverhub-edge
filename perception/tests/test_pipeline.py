"""Pipeline behaviour with fakes for every component and a fake clock."""
import numpy as np

from config import PerceptionConfig
from fall import FallClassifier
from frames import Frame
from pipeline import Pipeline
from shared.schemas.detection import Detection
from tracking import IouTracker


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeSource:
    """Offers a fresh frame every 1/fps of fake time; `gaps` are [start, end)
    windows with no frames (read() then times out after timeout_s)."""

    def __init__(self, clock, fps=30.0, gaps=(), stale_s=0.0):
        self.clock, self.dt, self.gaps, self.stale_s = clock, 1.0 / fps, gaps, stale_s

    def read(self, timeout_s):
        if any(a <= self.clock.t < b for a, b in self.gaps):
            self.clock.t += timeout_s
            return None
        self.clock.t += self.dt
        return Frame(np.zeros((36, 64, 3), np.uint8), "front", self.clock.t - self.stale_s)

    def close(self):
        pass


def person(bbox=(0.4, 0.3, 0.05, 0.4)):
    return Detection(label="person", confidence=0.9, bbox=bbox, camera="front", model="m", detector_id="p")


class FakeDetector:
    def __init__(self, clock, latency_s=0.0, script=None):
        self.clock, self.latency_s, self.script, self.calls = clock, latency_s, script, 0

    def detect(self, frame):
        self.calls += 1
        self.clock.t += self.latency_s
        return [self.script(frame.ts)] if self.script else []


class FakePose:
    def estimate(self, frame, people):
        return people


class FakeAlert:
    def __init__(self, publisher):
        self.publisher = publisher

    def handle(self, events, frame, people, blurrer):
        out = [e for e in events]
        for e in out:
            self.publisher.incidents.append(e)
        return out


class FakePublisher:
    def __init__(self):
        self.statuses, self.incidents, self.people = [], [], []

    def publish_status(self, s):
        self.statuses.append(s)

    def publish_people(self, frame):
        self.people.append(frame)

    def publish_incident(self, i):
        self.incidents.append(i)


class Spy:
    def __init__(self, inner):
        self.inner, self.resets = inner, 0

    def update(self, *a, **k):
        return self.inner.update(*a, **k)

    def reset(self):
        self.resets += 1
        self.inner.reset()


def cfg(**env):
    return PerceptionConfig.from_env({"CLOUD_MQTT_URL": "mqtt://h:1884", "SITE_ID": "s", "ROBOT_ID": "r", **env})


def build(clock, source=None, detector=None, tracker=None, fall=None, **env):
    pub = FakePublisher()
    p = Pipeline(cfg(**env), source or FakeSource(clock), detector or FakeDetector(clock), FakePose(),
                 tracker or IouTracker(), fall or FallClassifier(), FakeAlert(pub), blurrer=None,
                 publisher=pub, clock=clock)
    return p, pub


def run_for(p, clock, seconds):
    end = clock.t + seconds
    while clock.t < end:
        p.step()


def test_paces_to_target_fps():
    clock = Clock()
    det = FakeDetector(clock)
    p, _ = build(clock, detector=det)
    run_for(p, clock, 3.0)
    assert 29 <= det.calls <= 31


def test_drops_stale_frames():
    clock = Clock()
    det = FakeDetector(clock)
    p, _ = build(clock, source=FakeSource(clock, stale_s=2.0), detector=det)
    run_for(p, clock, 1.0)
    assert det.calls == 0


def test_source_failure_marks_unavailable_and_recovers():
    clock = Clock(1000.0)
    tracker, fall = Spy(IouTracker()), Spy(FallClassifier())
    src = FakeSource(clock, gaps=[(1001.0, 1007.0)])
    p, pub = build(clock, source=src, tracker=tracker, fall=fall)
    run_for(p, clock, 10.0)
    states = [s.source_state for s in pub.statuses]
    assert "unavailable" in states
    assert states[states.index("unavailable"):].count("live") >= 1
    gone = next(s for s in pub.statuses if s.source_state == "unavailable")
    assert all(d.status == "unavailable" and d.reason for d in gone.detectors)
    # The last frame arrived just before 1001.0: unavailable within 5 s of it,
    # and not before the 4 s threshold.
    assert 1004.9 <= p.last_unavailable_at <= 1006.0
    assert tracker.resets == 1 and fall.resets == 1


def test_status_degraded_when_slow():
    clock = Clock()
    p, _ = build(clock, detector=FakeDetector(clock, latency_s=0.15))
    run_for(p, clock, 5.0)
    st = p.status()
    by_id = {d.detector_id: d for d in st.detectors}
    assert set(by_id) == {"base.person", "base.pose", "base.fall"}
    assert by_id["base.person"].status == "degraded"
    assert by_id["base.person"].fps < 8.0
    assert by_id["base.fall"].kind == "derived"


def test_status_running_when_fast_and_published_periodically():
    clock = Clock()
    p, pub = build(clock)
    run_for(p, clock, 11.0)
    st = p.status()
    assert st.source_state == "live"
    assert all(d.status == "running" for d in st.detectors)
    assert st.fps is not None and 9.0 <= st.fps <= 11.0
    assert len(pub.statuses) >= 2          # every status_interval_s (5 s)


def test_end_to_end_with_fakes_publishes_incident():
    clock = Clock(1000.0)
    up = (0.4, 0.3, 0.05, 0.4)      # tall box: upright
    down = (0.38, 0.55, 0.2, 0.1)   # wide box: down; overlaps enough to keep the track

    def script(ts):
        return person(up if ts < 1001.0 else down)

    p, pub = build(clock, detector=FakeDetector(clock, script=script))
    run_for(p, clock, 4.5)
    assert [e.label for e in pub.incidents] == ["fallen_person"]
