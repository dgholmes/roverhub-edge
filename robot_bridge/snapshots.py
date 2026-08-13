"""Capturing a camera frame and uploading it to the cloud for SNAPSHOT.

Why there is nothing robot-facing here: the snapshot is a frame the bridge
already has. `dobot_adapter.subscribe_rgb_frame()` receives `CompressedImage`
samples on `rt/camera/camera{2,3}/image_compressed` (E1), already JPEG-encoded by
the robot's camera stack, and `stream_manager` keeps the newest one per camera to
serve the MJPEG relay. SNAPSHOT reads that buffer. There is no SDK "take photo"
call to make -- the vendored high-level API is five motion/state RPCs -- and none
is needed.

The bytes then go to the cloud over HTTP, edge-initiated, which is the same
direction of travel audio clips use in reverse and keeps "the cloud never reaches
inbound to the edge" true.

⚠️ This captures the *operational* view, not a full-resolution photo. Dobot
confirmed 2026-08-13 that the camera is 1080p but the live stream is adaptively
downscaled by network conditions, and that full-pixel stills are written to the
robot's own disk only from firmware v130 -- retrievable by their app, and by
nothing we have (no file-transfer API in the SDK, no robot credentials). A true
full-res capture is a v130-era feature and a different mechanism entirely.

Uses urllib from the stdlib rather than adding a dependency, matching
audio_clips.py: one small POST with no auth.
"""
from __future__ import annotations

import logging
import urllib.error
import urllib.request
import uuid
from typing import Callable

logger = logging.getLogger("robot_bridge.snapshots")

# Mirrors dobot_adapter's RGB_TOPICS keys -- the only cameras the robot exposes.
# Validated here so a typo'd param fails with a reason rather than silently
# reading an empty buffer and reporting "no frame yet".
CAMERAS = ("front", "back")

# The backend rejects anything larger; refuse locally too rather than pushing a
# body we know will be turned away.
MAX_SNAPSHOT_BYTES = 4 * 1024 * 1024


class SnapshotError(RuntimeError):
    """The capture could not be produced or stored. Raised so command_sender
    stamps `execution_failed` with a reason, instead of reporting a completed
    snapshot the operator can never open."""


def capture_snapshot(stream_manager, upload: Callable[[bytes], str], camera: str) -> dict:
    """Reads the newest frame for `camera` and uploads it.

    Returns the `Command.result` payload: `{"snapshot_id", "camera"}`.

    Blocking -- `upload` performs HTTP -- so callers on the event loop must
    offload it (see command_sender's use of asyncio.to_thread).
    """
    if camera not in CAMERAS:
        raise SnapshotError(f"unknown camera {camera!r}; expected one of {', '.join(CAMERAS)}")

    jpeg = stream_manager.latest_frame(camera)
    if not jpeg:
        # The ordinary causes are worth naming: this is what an operator sees
        # when DDS is down or low-level features were never enabled.
        raise SnapshotError(
            f"no frame has arrived from the {camera} camera yet -- check that "
            "LOW_LEVEL_DDS_ENABLED is on and the wired DDS link to the robot is up"
        )
    if len(jpeg) > MAX_SNAPSHOT_BYTES:
        raise SnapshotError(
            f"{camera} frame is {len(jpeg)} bytes, over the {MAX_SNAPSHOT_BYTES}-byte limit"
        )

    snapshot_id = upload(jpeg)
    logger.info("captured %s snapshot (%d bytes) as %s", camera, len(jpeg), snapshot_id)
    return {"snapshot_id": snapshot_id, "camera": camera}


def upload_snapshot(cloud_api_url: str, robot_id: str, jpeg: bytes, timeout_s: float = 10.0) -> str:
    """POSTs the frame to the cloud and returns the id it assigned.

    Builds the multipart body by hand: the payload is one part with a known
    content type, and requests/aiohttp would be a new dependency on an edge
    device for something this small.
    """
    if not cloud_api_url:
        raise SnapshotError(
            "no cloud API URL configured; set CLOUD_API_URL so snapshots have somewhere to go"
        )

    boundary = uuid.uuid4().hex
    body = b"".join([
        f"--{boundary}\r\n".encode(),
        b'Content-Disposition: form-data; name="file"; filename="snapshot.jpg"\r\n',
        b"Content-Type: image/jpeg\r\n\r\n",
        jpeg,
        f"\r\n--{boundary}--\r\n".encode(),
    ])
    url = f"{cloud_api_url.rstrip('/')}/robots/{robot_id}/snapshots"
    request = urllib.request.Request(
        url, data=body,
        headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
        method="POST",
    )

    try:
        with urllib.request.urlopen(request, timeout=timeout_s) as response:
            import json
            payload = json.loads(response.read())
    except urllib.error.HTTPError as exc:
        raise SnapshotError(f"cloud returned {exc.code} storing the snapshot") from exc
    except (urllib.error.URLError, OSError, ValueError) as exc:
        raise SnapshotError(f"could not reach the cloud at {cloud_api_url}: {exc}") from exc

    snapshot_id = payload.get("snapshot_id")
    if not snapshot_id:
        raise SnapshotError("cloud accepted the snapshot but returned no snapshot_id")
    return snapshot_id
