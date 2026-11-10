import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from frames import (  # noqa: E402
    FileFrameSource, MjpegFrameSource, RtspFrameSource,
    build_gst_pipeline, open_frame_source, split_mjpeg,
)


def _jpeg(color) -> bytes:
    img = np.full((8, 8, 3), color, np.uint8)
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    return buf.tobytes()


def test_gst_pipeline_hw():
    p = build_gst_pipeline("rtsp://127.0.0.1:8554/front", hw_decode=True)
    assert "rtspsrc location=rtsp://127.0.0.1:8554/front" in p
    assert "nvv4l2decoder" in p
    assert "appsink drop=true max-buffers=1" in p


def test_gst_pipeline_sw():
    p = build_gst_pipeline("rtsp://127.0.0.1:8554/front", hw_decode=False)
    assert "avdec_h264" in p
    assert "nvv4l2decoder" not in p
    assert "appsink drop=true max-buffers=1" in p


def test_split_mjpeg_two_frames_and_remainder():
    a, b, c = _jpeg((0, 0, 255)), _jpeg((0, 255, 0)), _jpeg((255, 0, 0))
    # Multipart boundaries and headers between frames are ignored.
    buf = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + a + b"\r\n--frame\r\n\r\n" + b + c[: len(c) // 2]
    frames, rest = split_mjpeg(buf)
    assert frames == [a, b]
    assert rest.startswith(b"\xff\xd8")
    frames2, rest2 = split_mjpeg(rest + c[len(c) // 2:])
    assert frames2 == [c]
    assert rest2 == b""


def test_split_mjpeg_drops_junk_before_first_soi():
    a = _jpeg((9, 9, 9))
    frames, rest = split_mjpeg(b"garbage" + a)
    assert frames == [a]
    assert rest == b""


def test_file_source_yields_frames_then_none(fixture_video):
    src = FileFrameSource(str(fixture_video), camera="front")
    try:
        n = 0
        while True:
            f = src.read(1.0)
            if f is None:
                break
            assert f.image.shape == (360, 640, 3)
            assert f.camera == "front"
            assert f.ts > 0
            n += 1
        assert n >= 25
        assert src.read(0.1) is None  # past the end: None, never raises
    finally:
        src.close()


def test_open_frame_source_dispatches_by_scheme(fixture_video):
    for url, cls in [("rtsp://127.0.0.1:1/x", RtspFrameSource),
                     ("http://127.0.0.1:1/video/front", MjpegFrameSource)]:
        src = open_frame_source(url, camera="front")
        try:
            assert isinstance(src, cls)
        finally:
            src.close()
    src = open_frame_source(str(fixture_video), camera="front")
    try:
        assert isinstance(src, FileFrameSource)
    finally:
        src.close()


def test_unreachable_mjpeg_returns_none_without_raising():
    src = MjpegFrameSource("http://127.0.0.1:1/video/front", camera="front")
    try:
        assert src.read(0.3) is None
    finally:
        src.close()
