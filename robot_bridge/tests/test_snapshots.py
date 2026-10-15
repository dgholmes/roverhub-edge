"""Capturing a camera frame and handing it to the cloud.

A snapshot is the newest JPEG frame stream_manager already holds for a camera --
encoded by the robot's own camera stack, relayed untouched. No SDK capability is
involved beyond the DDS subscription that already feeds the video relay.
"""
from __future__ import annotations

import pytest

from snapshots import SnapshotError, capture_snapshot


class _FakeStreamManager:
    """Stands in for stream_manager's latest-frame buffers."""

    def __init__(self, frames=None):
        self._frames = frames or {}

    def latest_frame(self, camera: str):
        return self._frames.get(camera)


def _uploader(recorder, snapshot_id="robot-dev-01-aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee.jpg"):
    def upload(jpeg: bytes, metadata: dict) -> str:
        recorder.append(jpeg)
        return snapshot_id
    return upload


def test_capture_uploads_the_latest_frame_and_returns_its_id():
    uploaded = []
    streams = _FakeStreamManager({"front": b"\xff\xd8front-jpeg"})

    result = capture_snapshot(streams, _uploader(uploaded), "front")

    assert uploaded == [b"\xff\xd8front-jpeg"]
    assert result["snapshot_id"].endswith(".jpg")
    assert result["camera"] == "front"


def test_capture_reads_the_camera_it_was_asked_for():
    uploaded = []
    streams = _FakeStreamManager({"front": b"front", "back": b"back"})

    capture_snapshot(streams, _uploader(uploaded), "back")

    assert uploaded == [b"back"]


def test_capture_fails_clearly_when_no_frame_has_arrived_yet():
    """A camera that has produced nothing is the ordinary state on a bridge whose
    DDS link is down or whose low-level features are off. Failing with a reason
    lets the ack say why, instead of uploading zero bytes and calling it a photo.
    """
    streams = _FakeStreamManager({})

    with pytest.raises(SnapshotError) as excinfo:
        capture_snapshot(streams, _uploader([]), "front")

    assert "front" in str(excinfo.value)


def test_capture_rejects_an_unknown_camera():
    streams = _FakeStreamManager({"front": b"front"})

    with pytest.raises(SnapshotError):
        capture_snapshot(streams, _uploader([]), "sideways")


def test_capture_fails_when_the_frame_is_empty():
    """An empty buffer is not a capture. Uploading it would store a 0-byte file
    the operator's client would render as a broken image."""
    streams = _FakeStreamManager({"front": b""})

    with pytest.raises(SnapshotError):
        capture_snapshot(streams, _uploader([]), "front")


# --- Metadata (camera, captured_at, position) -------------------------------

import json  # noqa: E402
import threading  # noqa: E402
from datetime import datetime, timezone  # noqa: E402
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer  # noqa: E402

from shared.schemas.robot_state import RobotPosition  # noqa: E402
from snapshots import upload_snapshot  # noqa: E402
from stream_manager import StreamManager  # noqa: E402

_FIXED_NOW = datetime(2026, 10, 15, 1, 2, 3, tzinfo=timezone.utc)


class _TimedStreamManager(_FakeStreamManager):
    def __init__(self, frames, received_at):
        super().__init__(frames)
        self._received_at = received_at

    def latest_frame_with_time(self, camera):
        jpeg = self._frames.get(camera)
        return (jpeg, self._received_at) if jpeg is not None else (None, None)


def _recording_uploader(calls):
    def upload(jpeg, metadata):
        calls.append(metadata)
        return "robot-dev-01-aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee.jpg"
    return upload


def _position(quality="estimated"):
    return RobotPosition(
        x_m=1.5, y_m=-2.0, z_m=0.3, heading_deg=90.0,
        provider="dead_reckoning", quality=quality, accuracy_m=None,
        freshness="live", updated_at="2026-10-15T01:02:03Z",
    )


def test_capture_reports_camera_frame_time_and_position():
    calls = []
    received = datetime(2026, 10, 15, 0, 0, 1, tzinfo=timezone.utc)
    streams = _TimedStreamManager({"back": b"jpeg"}, received)

    capture_snapshot(streams, _recording_uploader(calls), "back",
                     position_source=_position, clock=lambda: _FIXED_NOW)

    metadata = calls[0]
    assert metadata["camera"] == "back"
    # The frame's receive time, not the moment the command ran.
    assert metadata["captured_at"] == "2026-10-15T00:00:01Z"
    # Provider and quality travel with the coordinates, so dead reckoning is
    # never mistaken for a surveyed position.
    assert metadata["position"]["provider"] == "dead_reckoning"
    assert metadata["position"]["quality"] == "estimated"
    assert metadata["position"]["x_m"] == 1.5


def test_capture_falls_back_to_capture_time_without_a_frame_stamp():
    calls = []
    capture_snapshot(_FakeStreamManager({"front": b"jpeg"}), _recording_uploader(calls),
                     "front", clock=lambda: _FIXED_NOW)

    assert calls[0]["captured_at"] == "2026-10-15T01:02:03Z"
    assert calls[0]["position"] is None


def test_a_failing_position_source_does_not_cost_the_snapshot():
    def broken():
        raise RuntimeError("provider exploded")

    calls = []
    result = capture_snapshot(_FakeStreamManager({"front": b"jpeg"}),
                              _recording_uploader(calls), "front", position_source=broken)

    assert result["camera"] == "front"
    assert calls[0]["position"] is None


def test_stream_manager_stamps_frames_on_receipt():
    manager = StreamManager(port=0)
    before = datetime.now(timezone.utc)
    manager.frame_handler("front")(b"jpeg", "frame-1")

    jpeg, received_at = manager.latest_frame_with_time("front")

    assert jpeg == b"jpeg"
    assert received_at is not None and received_at >= before
    assert manager.latest_frame_with_time("back") == (None, None)


class _CapturingHandler(BaseHTTPRequestHandler):
    captured = {}

    def do_POST(self):  # noqa: N802 -- http.server's naming
        length = int(self.headers["Content-Length"])
        _CapturingHandler.captured = {
            "path": self.path,
            "content_type": self.headers["Content-Type"],
            "body": self.rfile.read(length),
        }
        body = json.dumps({"snapshot_id": "robot-x-id.jpg", "size_bytes": 4}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def _parse_multipart(content_type, body):
    """Minimal parser over the stdlib email package -- enough to prove the body
    is well-formed multipart a real server would split into these fields."""
    from email.parser import BytesParser
    from email.policy import HTTP

    message = BytesParser(policy=HTTP).parsebytes(
        f"Content-Type: {content_type}\r\n\r\n".encode() + body
    )
    return {part.get_param("name", header="content-disposition"): part.get_payload(decode=True)
            for part in message.iter_parts()}


def test_upload_sends_metadata_as_form_fields_and_omits_nulls():
    server = ThreadingHTTPServer(("127.0.0.1", 0), _CapturingHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        snapshot_id = upload_snapshot(
            f"http://127.0.0.1:{server.server_address[1]}", "robot-x", b"\xff\xd8jp",
            {"camera": "front", "captured_at": "2026-10-15T00:00:01Z",
             "position": {"x_m": 1.0, "quality": "estimated"}, "unset": None},
        )
    finally:
        server.shutdown()
        server.server_close()

    assert snapshot_id == "robot-x-id.jpg"
    captured = _CapturingHandler.captured
    assert captured["path"] == "/robots/robot-x/snapshots"
    parts = _parse_multipart(captured["content_type"], captured["body"])
    assert parts["file"] == b"\xff\xd8jp"
    assert parts["camera"] == b"front"
    assert parts["captured_at"] == b"2026-10-15T00:00:01Z"
    assert json.loads(parts["position"]) == {"x_m": 1.0, "quality": "estimated"}
    assert "unset" not in parts
