"""Regression tests for the review's minor findings (2026-11-09)."""
import os
import time
from pathlib import Path

import numpy as np
import pytest

from config import PerceptionConfig
from fall import FallClassifier
from frames import Frame
from pipeline import Pipeline
from publisher import PerceptionPublisher
from tests.test_pipeline import Clock, FakeDetector, FakePose, FakePublisher, FakeSource, cfg
from tools.seed_env import seed
from tracking import IouTracker


class _Alert:
    def handle(self, *a):
        return []


def _pipeline(clock, source, fall=None):
    pub = FakePublisher()
    p = Pipeline(cfg(), source, FakeDetector(clock), FakePose(), IouTracker(), fall or FallClassifier(),
                 _Alert(), blurrer=None, publisher=pub, clock=clock)
    return p, pub


# --- unavailable is reported within 5 s of the last frame ---------------------

def test_unavailable_within_five_seconds():
    clock = Clock(1000.0)
    p, _ = _pipeline(clock, FakeSource(clock, gaps=[(1001.0, 1010.0)]))
    while clock.t < 1009.0:
        p.step()
    assert p.last_unavailable_at is not None
    assert p.last_unavailable_at - 1001.0 <= 5.0


# --- no "live" before the first frame ------------------------------------------

def test_status_is_not_live_before_the_first_frame():
    clock = Clock(1000.0)
    p, pub = _pipeline(clock, FakeSource(clock, gaps=[(0.0, 9999.0)]))
    p.step()
    assert pub.statuses and pub.statuses[0].source_state == "unavailable"
    assert "waiting" in pub.statuses[0].detectors[0].reason


def test_first_frame_is_not_a_recovery():
    class Spy(IouTracker):
        resets = 0

        def reset(self):
            Spy.resets += 1
            super().reset()

    clock = Clock(1000.0)
    pub = FakePublisher()
    p = Pipeline(cfg(), FakeSource(clock), FakeDetector(clock), FakePose(), Spy(), FallClassifier(),
                 _Alert(), blurrer=None, publisher=pub, clock=clock)
    p.step()
    assert Spy.resets == 0
    assert pub.statuses[-1].source_state == "live"


# --- a finished file source does not spin a core -------------------------------

def test_file_source_at_end_waits_for_the_timeout(fixture_video):
    pytest.importorskip("cv2")
    from frames import FileFrameSource

    src = FileFrameSource(str(fixture_video), camera="front")
    while src.read(0.0) is not None:
        pass
    t0 = time.monotonic()
    assert src.read(0.3) is None
    assert time.monotonic() - t0 >= 0.25
    src.close()


# --- the fall classifier uses the real frame shape ------------------------------

def test_pipeline_gives_the_fall_classifier_the_frame_aspect():
    class Source(FakeSource):
        def read(self, timeout_s):
            f = super().read(timeout_s)
            return f and Frame(np.zeros((30, 40, 3), np.uint8), f.camera, f.ts)   # 4:3

    clock = Clock(1000.0)
    fall = FallClassifier()
    p, _ = _pipeline(clock, Source(clock), fall=fall)
    p.step()
    assert fall.frame_aspect == pytest.approx(4 / 3)


# --- the last will is refreshed on every reconnect ------------------------------

def test_last_will_is_refreshed_on_reconnect():
    from tests.test_publisher import FakeClient

    client = FakeClient()
    pub = PerceptionPublisher(cfg(), lambda: client)
    pub.connect()
    first = client.will
    time.sleep(0.01)
    client.on_disconnect(client, None, 1)       # paho calls this before reconnecting
    assert client.will[0] == first[0] and client.will[1] != first[1]


# --- .env seeding from robot_bridge/.env ----------------------------------------

EXAMPLE = """# header
CLOUD_MQTT_URL=mqtt://10.0.12.x:1884
SITE_ID=site-dev
ROBOT_ID=rover-jetson
# CLOUD_API_URL=http://10.0.12.x:8000   # default: the MQTT host
# CLOUD_API_KEY=                        # device key
# PERCEPTION_TARGET_FPS=10
"""


def test_seed_copies_values_verbatim_including_special_characters():
    bridge = ('CLOUD_MQTT_URL="mqtt://10.0.12.7:1884"   # the broker\n'
              "SITE_ID=site-a\nROBOT_ID='rover-jetson'\n"
              "CLOUD_API_KEY=a&b|c\\d#e\n"
              "UNRELATED=1\n")
    out = seed(bridge, EXAMPLE)
    assert "CLOUD_MQTT_URL=mqtt://10.0.12.7:1884\n" in out
    assert "SITE_ID=site-a\n" in out
    assert "ROBOT_ID=rover-jetson\n" in out
    assert "CLOUD_API_KEY=a&b|c\\d#e\n" in out          # '#' without a space is part of the value
    assert "UNRELATED" not in out
    assert "# PERCEPTION_TARGET_FPS=10\n" in out         # untouched
    assert "# CLOUD_API_URL=" in out                      # not in the bridge's file: stays commented


def test_seed_cli_writes_a_private_file(tmp_path):
    from tools import seed_env

    (tmp_path / "bridge.env").write_text("ROBOT_ID=r\nCLOUD_API_KEY=k\n", encoding="utf-8")
    (tmp_path / "example").write_text(EXAMPLE, encoding="utf-8")
    out = tmp_path / ".env"
    seed_env.main([str(tmp_path / "bridge.env"), str(tmp_path / "example"), str(out)])
    assert "CLOUD_API_KEY=k" in out.read_text(encoding="utf-8")
    if os.name == "posix":
        assert (out.stat().st_mode & 0o777) == 0o600


# --- evidence: re-send pending uploads, prune old ones --------------------------

def _store(tmp_path, uploader):
    from evidence import EvidenceStore
    return EvidenceStore(str(tmp_path), "http://c", "r", uploader=uploader, upload_wait_s=2.0)


def test_failed_upload_is_marked_pending_and_retried(tmp_path):
    pytest.importorskip("cv2")
    calls = []

    def flaky(*a, **k):
        calls.append(1)
        if len(calls) == 1:
            raise OSError("cloud away")
        return "snap-late"

    store = _store(tmp_path, flaky)
    sid, _ = store.save("r-1", np.zeros((8, 8, 3), np.uint8), "front", "2026-11-09T00:00:00Z")
    assert sid is None and (tmp_path / "r-1" / "pending").exists()
    assert store.retry_pending() == 1
    assert not (tmp_path / "r-1" / "pending").exists()
    assert (tmp_path / "r-1" / "snapshot_id").read_text() == "snap-late"
    assert store.retry_pending() == 0


def test_prune_drops_the_oldest_beyond_age_and_size(tmp_path):
    pytest.importorskip("cv2")
    store = _store(tmp_path, lambda *a, **k: "s")
    for i in range(4):
        store.save(f"r-{i}", np.random.randint(0, 255, (64, 64, 3), np.uint8), "front", "t")
        old = time.time() - (4 - i) * 86400
        os.utime(tmp_path / f"r-{i}", (old, old))
    removed = store.prune(max_age_s=3.5 * 86400, max_bytes=10**9)
    assert removed == 1 and not (tmp_path / "r-0").exists()
    one = sum(f.stat().st_size for f in (tmp_path / "r-3").iterdir())
    store.prune(max_age_s=10**9, max_bytes=one)
    assert sorted(p.name for p in Path(tmp_path).iterdir()) == ["r-3"]


def test_config_has_retention_settings():
    c = PerceptionConfig.from_env({"CLOUD_MQTT_URL": "mqtt://h", "SITE_ID": "s", "ROBOT_ID": "r",
                                   "PERCEPTION_EVIDENCE_MAX_DAYS": "7", "PERCEPTION_EVIDENCE_MAX_MB": "200"})
    assert c.evidence_max_days == 7 and c.evidence_max_mb == 200
