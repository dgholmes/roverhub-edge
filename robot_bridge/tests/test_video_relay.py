import asyncio
import urllib.error
import urllib.request

import pytest

from dobot_adapter import DobotAdapter
from fake_robot_client import FakeRobotClient
from snapshots import SnapshotError
from video_relay import Go2rtcFrameSource, VideoStreamKeeper, WebRtcSignalProxy

OFFER = b"v=0\r\no=- 1 2 IN IP4 127.0.0.1\r\ns=-\r\n"
ANSWER = b"v=0\r\no=go2rtc 1 2 IN IP4 10.0.12.4\r\ns=-\r\n"


async def _connected(client):
    adapter = DobotAdapter(lambda: client)
    await adapter.connect()
    return adapter


@pytest.mark.asyncio
async def test_adapter_opens_robot_streams_by_camera_id():
    client = FakeRobotClient()
    adapter = await _connected(client)

    assert await adapter.open_video("front") == "rtsp://192.168.5.2:8554/camera1"
    assert await adapter.open_video("back") == "rtsp://192.168.5.2:8554/camera2"
    assert client.video.opened == [0, 1]


@pytest.mark.asyncio
async def test_keeper_retries_a_camera_until_it_opens():
    client = FakeRobotClient()
    client.video.fail_next = [RuntimeError("streaming service not up")]
    keeper = VideoStreamKeeper(await _connected(client))

    await keeper.check_once()   # front fails, back opens
    await keeper.check_once()   # front retried

    assert set(keeper.opened) == {"front", "back"}
    assert client.video.opened == [1, 0]


@pytest.mark.asyncio
async def test_keeper_reopens_a_stream_the_sdk_gave_up_on():
    """2026-10-23: both robots were powered off overnight. On boot the SDK's own
    recovery retried before the robot's streaming service was back, ended in
    ERROR, and every camera stayed dark because nothing called open() again."""
    client = FakeRobotClient()
    keeper = VideoStreamKeeper(await _connected(client))
    await keeper.check_once()
    client.video.states[0] = "error"

    await keeper.check_once()

    assert client.video.opened == [0, 1, 0]
    assert client.video.states[0] == "ready"
    # The old hold was released first, so the count stays at one per camera
    # however many times the robot reboots (2026-10-26 audit 4.5).
    assert client.video.holds(0) == 1


@pytest.mark.asyncio
async def test_keeper_releases_its_streams_when_it_stops():
    client = FakeRobotClient()
    keeper = VideoStreamKeeper(await _connected(client))
    await keeper.check_once()

    await keeper.close_all()

    assert client.video.holds(0) == 0
    assert client.video.holds(1) == 0
    assert keeper.opened == {}


@pytest.mark.asyncio
async def test_keeper_leaves_streams_the_sdk_is_still_recovering():
    client = FakeRobotClient()
    keeper = VideoStreamKeeper(await _connected(client))
    await keeper.check_once()
    client.video.states[0] = "recovering"
    client.video.states[1] = "ready"

    await keeper.check_once()

    assert client.video.opened == [0, 1]


@pytest.mark.asyncio
async def test_keeper_keeps_checking_forever():
    client = FakeRobotClient()
    sleeps = []

    async def sleep(seconds):
        sleeps.append(seconds)
        if len(sleeps) == 3:
            raise asyncio.CancelledError

    keeper = VideoStreamKeeper(await _connected(client), check_s=7, sleep=sleep)
    with pytest.raises(asyncio.CancelledError):
        await keeper.run_forever()

    assert sleeps == [7, 7, 7]


def test_proxy_forwards_offer_to_go2rtc_stream():
    calls = []

    def post(url, body, content_type, timeout):
        calls.append((url, body, content_type))
        return 201, ANSWER

    proxy = WebRtcSignalProxy("http://127.0.0.1:1984/", post=post)

    assert proxy.answer("front", OFFER) == (200, ANSWER)
    assert calls == [("http://127.0.0.1:1984/api/webrtc?src=front", OFFER, "application/sdp")]


def test_proxy_only_serves_known_cameras_and_real_offers():
    proxy = WebRtcSignalProxy("http://127.0.0.1:1984", post=lambda *a: pytest.fail("must not reach go2rtc"))

    assert proxy.answer("exec:rm -rf /", OFFER)[0] == 404
    assert proxy.answer("front", b"not sdp")[0] == 400
    assert proxy.answer("front", b"")[0] == 400


def _recording_proxy(**kwargs):
    calls = []

    def post(url, body, content_type, timeout):
        calls.append(url)
        return 201, ANSWER

    return WebRtcSignalProxy("http://127.0.0.1:1984", post=post, **kwargs), calls


def test_proxy_sends_a_stabilised_camera_to_its_steady_stream():
    proxy, calls = _recording_proxy(stabilised=("front",))

    assert proxy.answer("front", OFFER) == (200, ANSWER)
    assert proxy.answer("back", OFFER) == (200, ANSWER)
    assert calls == [
        "http://127.0.0.1:1984/api/webrtc?src=front_steady",
        "http://127.0.0.1:1984/api/webrtc?src=back",
    ]


def test_proxy_gives_the_raw_stream_when_the_viewer_asks():
    proxy, calls = _recording_proxy(stabilised=("front", "back"))

    proxy.answer("front", OFFER, raw=True)
    proxy.answer("back", OFFER, raw=False)
    assert calls == [
        "http://127.0.0.1:1984/api/webrtc?src=front",
        "http://127.0.0.1:1984/api/webrtc?src=back_steady",
    ]


def test_proxy_accepts_and_ignores_raw_for_an_unstabilised_camera():
    proxy, calls = _recording_proxy()

    assert proxy.answer("front", OFFER, raw=True) == (200, ANSWER)
    assert calls == ["http://127.0.0.1:1984/api/webrtc?src=front"]


def test_proxy_never_routes_an_unknown_camera_even_if_named_stabilised():
    proxy, calls = _recording_proxy(stabilised=("front", "left"))

    assert proxy.answer("left", OFFER)[0] == 404
    assert calls == []


def test_proxy_reads_raw_from_the_query_over_http():
    proxy, calls = _recording_proxy(stabilised=("front",), host="127.0.0.1", port=0)
    proxy.start()
    try:
        base = f"http://127.0.0.1:{proxy.port}"
        for query in ("", "?raw=1", "?raw=0", "?raw=true&x=1"):
            request = urllib.request.Request(
                f"{base}/video/front/webrtc{query}", data=OFFER, method="POST",
                headers={"Content-Type": "text/plain"},
            )
            with urllib.request.urlopen(request, timeout=5) as response:
                assert response.status == 200
    finally:
        proxy.stop()

    assert [c.rsplit("=", 1)[1] for c in calls] == ["front_steady", "front", "front_steady", "front"]


def test_proxy_reports_unreachable_go2rtc_as_502():
    def post(*_):
        raise urllib.error.URLError("connection refused")

    assert WebRtcSignalProxy("http://127.0.0.1:1984", post=post).answer("back", OFFER)[0] == 502


def test_proxy_serves_offers_over_http_with_cors():
    proxy = WebRtcSignalProxy("http://127.0.0.1:1984", host="127.0.0.1", port=0, post=lambda *a: (201, ANSWER))
    proxy.start()
    try:
        base = f"http://127.0.0.1:{proxy.port}"
        request = urllib.request.Request(
            f"{base}/video/front/webrtc", data=OFFER, method="POST", headers={"Content-Type": "text/plain"},
        )
        with urllib.request.urlopen(request, timeout=5) as response:
            assert response.status == 200
            assert response.headers["Access-Control-Allow-Origin"] == "*"
            assert response.read() == ANSWER

        with pytest.raises(urllib.error.HTTPError) as missing:
            urllib.request.urlopen(urllib.request.Request(f"{base}/api/streams", data=b"x", method="POST"), timeout=5)
        assert missing.value.code == 404
    finally:
        proxy.stop()


def test_frame_source_returns_go2rtc_jpeg():
    jpeg = b"\xff\xd8\xff\xe0rest-of-jpeg"
    urls = []

    def get(url, timeout):
        urls.append(url)
        return 200, jpeg

    frame, captured_at = Go2rtcFrameSource("http://127.0.0.1:1984", get=get).latest_frame_with_time("back")

    assert frame == jpeg
    assert captured_at is not None
    assert urls == ["http://127.0.0.1:1984/api/frame.jpeg?src=back"]


def test_frame_source_names_the_cause_when_go2rtc_has_no_frame():
    source = Go2rtcFrameSource("http://127.0.0.1:1984", get=lambda *a: (500, b"exec: ffmpeg: not found"))

    with pytest.raises(SnapshotError, match="ffmpeg"):
        source.latest_frame_with_time("front")


def test_frame_source_names_the_cause_when_go2rtc_is_down():
    def get(*_):
        raise urllib.error.URLError("connection refused")

    with pytest.raises(SnapshotError, match="roverhub-go2rtc"):
        Go2rtcFrameSource("http://127.0.0.1:1984", get=get).latest_frame_with_time("front")
