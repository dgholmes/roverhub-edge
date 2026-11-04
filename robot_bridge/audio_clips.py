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
import os
import re
import tempfile
import urllib.error
import urllib.request
from typing import Optional

from cloud_auth import auth_headers, describe_refusal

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

# Clips are cached on the edge device so repeated announcements are fetched once
# and then play from local disk -- see fetch_clip_pcm's docstring.
DEFAULT_CACHE_DIR = "~/roverhub/audio-cache"
# Bounded so a long-lived device cannot fill a small SD card or eMMC with clips.
MAX_CACHE_BYTES = 100 * 1024 * 1024


class AudioClipError(RuntimeError):
    """The clip could not be fetched. Raised so the command fails visibly with a
    reason rather than publishing silence to the robot."""


def _cache_path(cache_dir: str, clip_id: str) -> str:
    return os.path.join(os.path.expanduser(cache_dir), clip_id)


def _prune_cache(cache_dir: str, max_bytes: int) -> None:
    """Keeps the cache under max_bytes by deleting least-recently-modified clips.

    Unbounded caching on a device with a small SD card or eMMC would eventually
    fill the disk and take the bridge down with it, so this is a real constraint
    rather than tidiness. mtime rather than atime because many filesystems mount
    with relatime/noatime and atime cannot be relied on.
    """
    root = os.path.expanduser(cache_dir)
    try:
        entries = []
        total = 0
        for name in os.listdir(root):
            path = os.path.join(root, name)
            if not os.path.isfile(path):
                continue
            stat = os.stat(path)
            entries.append((stat.st_mtime, stat.st_size, path))
            total += stat.st_size
        if total <= max_bytes:
            return
        for _mtime, size, path in sorted(entries):
            os.remove(path)
            total -= size
            logger.info("pruned cached clip %s to stay under %d bytes", path, max_bytes)
            if total <= max_bytes:
                return
    except OSError as exc:
        # A cache that cannot be pruned must not stop audio from playing.
        logger.warning("could not prune the audio clip cache at %s: %s", root, exc)


def fetch_clip_pcm(
    cloud_api_url: str,
    clip_id: str,
    timeout_s: float = 10.0,
    cache_dir: Optional[str] = DEFAULT_CACHE_DIR,
    max_cache_bytes: int = MAX_CACHE_BYTES,
    api_key: str = "",
) -> bytes:
    """Returns the clip's PCM, from the edge device's own cache when possible.

    Blocking -- callers on the event loop must offload it (see DobotAdapter._call).

    Clips are cached on the edge device because the realistic use is repeated site
    announcements: the same handful of clips played over and over. Re-downloading
    each time wastes the cloud uplink for no benefit, and it makes playback depend
    on the cloud being reachable at the moment someone presses play. Cached, a
    clip plays from local disk indefinitely -- including through a cloud outage,
    and across bridge restarts and reboots.

    This is as close as we can get to the ideal of storing clips on the *robot*
    and playing them by path: the robot has no file-transfer API of any kind and
    we have no credentials for its filesystem (see dobot_adapter.speak_file), so
    the edge device is the nearest place we control. The audio still streams over
    DDS for each play, but it no longer crosses the internet.
    """
    if not CLIP_ID_RE.match(clip_id or ""):
        raise AudioClipError(f"invalid clip_id {clip_id!r}")

    cached = _cache_path(cache_dir, clip_id) if cache_dir else None
    if cached and os.path.isfile(cached):
        try:
            with open(cached, "rb") as handle:
                data = handle.read()
            if data:
                # Refresh mtime so repeatedly-played clips outlive one-offs when
                # the cache is pruned.
                os.utime(cached, None)
                logger.debug("serving clip %s from the edge cache", clip_id)
                return data
            logger.warning("cached clip %s was empty; refetching", clip_id)
        except OSError as exc:
            logger.warning("could not read cached clip %s (%s); refetching", clip_id, exc)

    url = f"{cloud_api_url.rstrip('/')}/audio-clips/{clip_id}"
    try:
        # A bare URL when there is no key, exactly as before sign-in existed.
        target = urllib.request.Request(url, headers=auth_headers(api_key)) if api_key else url
        with urllib.request.urlopen(target, timeout=timeout_s) as response:
            data = response.read(MAX_CLIP_BYTES + 1)
    except urllib.error.HTTPError as exc:
        if describe_refusal(exc.code):
            raise AudioClipError(f"could not fetch clip {clip_id}: {describe_refusal(exc.code)}") from exc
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

    if cached:
        _store_in_cache(cached, data, cache_dir, max_cache_bytes)
    return data


def _store_in_cache(cached_path: str, data: bytes, cache_dir: str, max_cache_bytes: int) -> None:
    """Writes the clip to the cache. Never raises: a cache that cannot be written
    must degrade to re-downloading, not break playback."""
    try:
        root = os.path.dirname(cached_path)
        os.makedirs(root, exist_ok=True)
        # Write to a temp file in the same directory and rename: an interrupted
        # write (power loss on an edge device is routine) must not leave a
        # truncated clip that then plays as noise on every subsequent request.
        # rename within one filesystem is atomic.
        handle, tmp_path = tempfile.mkstemp(dir=root, prefix=".partial-")
        try:
            with os.fdopen(handle, "wb") as f:
                f.write(data)
            os.replace(tmp_path, cached_path)
        except BaseException:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
            raise
        _prune_cache(cache_dir, max_cache_bytes)
    except OSError as exc:
        logger.warning("could not cache clip at %s: %s", cached_path, exc)
