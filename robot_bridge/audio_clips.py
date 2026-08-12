"""Fetches an operator-uploaded audio clip from the cloud backend.

Why the bridge fetches at all: the clip is uploaded to the *cloud's* filesystem,
and the robot's `VoiceCmd(type="file")` resolves paths against the **robot's**
own disk ("Audio files must exist on the robot host, not on the development
machine!" -- vendored low_level.md). Three machines, and a filesystem path is
only meaningful on the first, which is why uploaded clips silently never played:
the bytes never left the backend host.

Streaming mode fixes that by carrying PCM in the message itself, but the bridge
has to get hold of those bytes first. It fetches them over HTTP here -- an
edge-initiated outbound request, consistent with "the cloud never reaches inbound
to the edge".

Clips arrive already decoded to the robot's required 24kHz/16-bit/mono PCM,
because neither edge device has ffmpeg (verified 2026-08-12) and the browser
already has a decoder for every format it accepts. See
roverhub-frontend/src/lib/audioPcm.ts.

Uses urllib from the stdlib rather than adding a dependency: this is one GET of a
small file with no auth (the backend has none at this stage).
"""
from __future__ import annotations

import logging
import re
import urllib.error
import urllib.request

logger = logging.getLogger("robot_bridge.audio_clips")

# Mirrors the backend's CLIP_ID_RE. Validated here too so a malformed id fails
# with a clear local error instead of being pasted into a URL -- and so a clip_id
# can never smuggle in a path segment or query that redirects the request.
CLIP_ID_RE = re.compile(
    r"^[A-Za-z0-9_-]+-[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}\.[A-Za-z0-9]{1,5}$"
)

# A clip is bounded by the backend's own 10MB upload cap; refuse anything larger
# than that here rather than reading an unbounded body into memory on a device
# with 4-8GB of RAM.
MAX_CLIP_BYTES = 10 * 1024 * 1024


class AudioClipError(RuntimeError):
    """The clip could not be fetched. Raised so the command fails visibly with a
    reason rather than publishing silence to the robot."""


def fetch_clip_pcm(cloud_api_url: str, clip_id: str, timeout_s: float = 10.0) -> bytes:
    """GETs the clip's raw bytes. Blocking -- callers on the event loop must
    offload it (see DobotAdapter._call's rationale)."""
    if not CLIP_ID_RE.match(clip_id or ""):
        raise AudioClipError(f"invalid clip_id {clip_id!r}")

    url = f"{cloud_api_url.rstrip('/')}/audio-clips/{clip_id}"
    try:
        with urllib.request.urlopen(url, timeout=timeout_s) as response:
            data = response.read(MAX_CLIP_BYTES + 1)
    except urllib.error.HTTPError as exc:
        raise AudioClipError(
            f"cloud returned {exc.code} for clip {clip_id}; it may have been lost on a "
            f"backend restart (clips are not persisted across one)"
        ) from exc
    except (urllib.error.URLError, OSError) as exc:
        raise AudioClipError(
            f"could not reach the cloud at {cloud_api_url} to fetch clip {clip_id}: {exc}"
        ) from exc

    if len(data) > MAX_CLIP_BYTES:
        raise AudioClipError(f"clip {clip_id} exceeds {MAX_CLIP_BYTES} bytes")
    if not data:
        raise AudioClipError(f"clip {clip_id} is empty")
    return data
