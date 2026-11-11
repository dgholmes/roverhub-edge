"""The device key reaches the cloud on every REST call and the broker login,
and nothing is sent while it is unset (sign-in off)."""
import urllib.error
import urllib.request

import pytest

from audio_clips import AudioClipError, fetch_clip_pcm
from cloud_auth import auth_headers
from config import BridgeConfig
from connection_manager import ConnectionManager
from run_reporter import post_run_events
from snapshots import SnapshotError, upload_snapshot

CLIP = "robot-a-b7f17c68-3988-45ae-99f0-3727ff029ea1.pcm"


class _Resp:
    def __init__(self, body=b"{}"):
        self._body = body

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def read(self, *a):
        return self._body


@pytest.fixture
def captured(monkeypatch):
    seen = {}

    def fake_urlopen(request, timeout):
        seen["headers"] = {k.lower(): v for k, v in request.header_items()}
        return _Resp(seen.get("body", b'{"snapshot_id": "s-1"}'))

    monkeypatch.setattr(urllib.request, "urlopen", fake_urlopen)
    return seen


def test_no_key_means_no_header():
    assert auth_headers("") == {}
    assert auth_headers("k") == {"Authorization": "Bearer k"}


def test_snapshot_upload_sends_the_key(captured):
    upload_snapshot("http://cloud:8000", "rover-a", b"jpeg", api_key="k-1")
    assert captured["headers"]["authorization"] == "Bearer k-1"


def test_snapshot_upload_without_a_key_sends_no_header(captured):
    upload_snapshot("http://cloud:8000", "rover-a", b"jpeg")
    assert "authorization" not in captured["headers"]


def test_run_events_send_the_key(captured):
    post_run_events("http://cloud:8000", "run-1", [], api_key="k-1")
    assert captured["headers"]["authorization"] == "Bearer k-1"


def test_clip_fetch_sends_the_key(captured, tmp_path):
    captured["body"] = b"\x00\x01"
    fetch_clip_pcm("http://cloud:8000", CLIP, cache_dir=str(tmp_path), api_key="k-1")
    assert captured["headers"]["authorization"] == "Bearer k-1"


def _refuse(code):
    def fail(request, timeout):
        url = getattr(request, "full_url", request)
        raise urllib.error.HTTPError(url, code, "no", {}, None)
    return fail


def test_a_refused_key_says_what_to_fix(monkeypatch, tmp_path):
    monkeypatch.setattr(urllib.request, "urlopen", _refuse(403))
    with pytest.raises(SnapshotError, match="CLOUD_API_KEY"):
        upload_snapshot("http://cloud:8000", "rover-a", b"jpeg", api_key="wrong")
    monkeypatch.setattr(urllib.request, "urlopen", _refuse(401))
    with pytest.raises(AudioClipError, match="CLOUD_API_KEY"):
        fetch_clip_pcm("http://cloud:8000", CLIP, cache_dir=str(tmp_path))


class _Mqtt:
    def __init__(self):
        self.credentials = None

    def username_pw_set(self, username, password):
        self.credentials = (username, password)

    def connect(self, host, port, keepalive=60):
        pass

    def reconnect_delay_set(self, min_delay=1, max_delay=120):
        pass

    def will_set(self, topic, payload=None, qos=0, retain=False):
        pass

    def loop_start(self):
        pass


def test_the_broker_login_is_robot_id_and_key(make_config):
    fake = _Mqtt()
    ConnectionManager(make_config(robot_id="rover-a", cloud_api_key="k-1"), lambda: fake).connect()
    assert fake.credentials == ("rover-a", "k-1")


def test_no_key_means_an_anonymous_broker_login(make_config):
    fake = _Mqtt()
    ConnectionManager(make_config(), lambda: fake).connect()
    assert fake.credentials is None


def test_the_key_comes_from_cloud_api_key(monkeypatch):
    monkeypatch.setenv("CLOUD_API_KEY", "  k-1 ")
    assert BridgeConfig.from_env().cloud_api_key == "k-1"
