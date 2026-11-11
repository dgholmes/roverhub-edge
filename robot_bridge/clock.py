"""Wall-clock time for everything the bridge stamps, anchored to the backend.

WHY THIS EXISTS. The Jetson has no RTC battery. After a power cut it boots
with the time systemd-timesyncd last saved, and only NTP corrects it -- on
2026-11-10 that took 70 s, during which the system clock was 37 min slow.
Every heartbeat, telemetry frame, ack stage and run event the bridge sent in
that window carried a timestamp 37 min in the past, so the console judged the
bridge silent while it was up and publishing, and any record made then would
be filed 37 min early.

So the bridge asks the backend for the time (GET /healthz, which is public)
and stamps from that instead. Two details matter:

  * After a sync, time advances on the MONOTONIC clock, not the system clock.
    NTP steps the system clock forward once it syncs; an offset added to the
    system clock would then double the correction and stamp everything 37 min
    in the future. Monotonic time is immune to that step.
  * Before the first successful sync, and whenever the backend is unreachable
    at startup, this is just the system clock -- never worse than before.

It deliberately does NOT set the device's system clock: that needs root, and
NTP fixes the system clock a minute later anyway. Only the timestamps the
bridge sends need to be right from the first second.

The robot's own DDS header stamps (dobot_adapter._voice_header) stay on the
system clock: they go to the robot, not the cloud.
"""

from __future__ import annotations

import asyncio
import json
import logging
import time
import urllib.request
from datetime import datetime, timezone
from email.utils import parsedate_to_datetime
from typing import Any, Awaitable, Callable, Optional, Tuple

logger = logging.getLogger(__name__)

# (url) -> (parsed JSON body or None, Date header or None). Raises on failure.
Fetch = Callable[[str], Tuple[Optional[dict], Optional[str]]]

RETRY_S = 5.0
RESYNC_S = 600.0
FETCH_TIMEOUT_S = 3.0
# A sync whose round trip is slower than this is too uncertain to anchor to.
MAX_RTT_S = 2.0
# Offsets larger than this are worth one log line.
LOG_OFFSET_ABOVE_S = 1.0


def server_time_s(body: Optional[dict], date_header: Optional[str]) -> Optional[float]:
    """The backend's time in epoch seconds: /healthz's `server_time_ms` when
    the backend has it, otherwise the HTTP Date header (1 s resolution, which
    every uvicorn response carries -- so an older backend still works)."""
    if isinstance(body, dict):
        ms = body.get("server_time_ms")
        if isinstance(ms, (int, float)) and not isinstance(ms, bool):
            return ms / 1000.0
    if date_header:
        try:
            return parsedate_to_datetime(date_header).timestamp()
        except (TypeError, ValueError, IndexError):
            return None
    return None


def http_fetch(url: str) -> Tuple[Optional[dict], Optional[str]]:
    with urllib.request.urlopen(url, timeout=FETCH_TIMEOUT_S) as response:
        date_header = response.headers.get("Date")
        raw = response.read()
    try:
        body: Any = json.loads(raw)
    except ValueError:
        body = None
    return (body if isinstance(body, dict) else None), date_header


class AnchoredClock:
    def __init__(
        self,
        wall: Callable[[], float] = time.time,
        mono: Callable[[], float] = time.monotonic,
    ) -> None:
        self._wall = wall
        self._mono = mono
        self._anchor_server_s: Optional[float] = None
        self._anchor_mono_s: float = 0.0

    @property
    def synced(self) -> bool:
        """Whether now() is the backend's time (to within half a round trip,
        at most MAX_RTT_S / 2) rather than this host's system clock. Command
        expiry (command_intake.py) is enforced only while this is true."""
        return self._anchor_server_s is not None

    @property
    def offset_s(self) -> Optional[float]:
        """Backend time minus system time, in seconds; None before a sync."""
        if self._anchor_server_s is None:
            return None
        return self._now_s() - self._wall()

    def _now_s(self) -> float:
        if self._anchor_server_s is None:
            return self._wall()
        return self._anchor_server_s + (self._mono() - self._anchor_mono_s)

    def now(self) -> datetime:
        return datetime.fromtimestamp(self._now_s(), tz=timezone.utc)

    def from_system(self, system_s: float) -> datetime:
        """A time this host's SYSTEM clock gave -- time.time(), or a ROS stamp
        made here, such as a /scan's -- moved onto the anchored clock.

        It is shifted by the current offset, which is right for a reading
        taken moments ago: an NTP step moves the system clock and the offset
        together. Before a sync it is the system time unchanged, like now().
        Raises OverflowError, OSError or ValueError for a time no datetime
        can hold."""
        return datetime.fromtimestamp(system_s + (self.offset_s or 0.0), tz=timezone.utc)

    def anchor(self, server_s: float, rtt_s: float, at_mono_s: Optional[float] = None) -> None:
        """Record that the backend read `server_s` half a round trip before
        `at_mono_s` (default: now)."""
        self._anchor_server_s = server_s + rtt_s / 2.0
        self._anchor_mono_s = self._mono() if at_mono_s is None else at_mono_s

    def sync_once(self, api_url: str, fetch: Fetch = http_fetch) -> bool:
        url = api_url.rstrip("/") + "/healthz"
        sent = self._mono()
        try:
            body, date_header = fetch(url)
        except Exception as exc:  # noqa: BLE001 -- any failure just means "not this time"
            logger.debug("clock: sync with %s failed: %s", url, exc)
            return False
        received = self._mono()
        rtt = received - sent
        server_s = server_time_s(body, date_header)
        if server_s is None or rtt > MAX_RTT_S:
            logger.debug("clock: unusable answer from %s (rtt %.2fs)", url, rtt)
            return False
        first = self._anchor_server_s is None
        self.anchor(server_s, rtt, at_mono_s=received)
        offset = self.offset_s or 0.0
        if first or abs(offset) > LOG_OFFSET_ABOVE_S:
            logger.info("clock: synced with backend, system clock is off by %+.1f s", offset)
        return True

    async def run(
        self,
        api_url: str,
        fetch: Fetch = http_fetch,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
        retry_s: float = RETRY_S,
        resync_s: float = RESYNC_S,
    ) -> None:
        """Sync now, retry every `retry_s` until the first success, then
        re-sync every `resync_s` to cancel monotonic drift."""
        while True:
            ok = await asyncio.to_thread(self.sync_once, api_url, fetch)
            synced = ok or self._anchor_server_s is not None
            await sleep(resync_s if synced else retry_s)


CLOCK = AnchoredClock()


def utc_now() -> datetime:
    """Use this, not datetime.now(timezone.utc), for any time the bridge sends."""
    return CLOCK.now()


def utc_from_system(system_s: float) -> datetime:
    """Use this for a time another process stamped from this host's system
    clock (the Nav2 relay's scan feed): see AnchoredClock.from_system."""
    return CLOCK.from_system(system_s)


def clock_synced() -> bool:
    """Whether utc_now() is the backend's time yet: AnchoredClock.synced."""
    return CLOCK.synced
