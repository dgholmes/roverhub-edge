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
    def upload(jpeg: bytes) -> str:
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
