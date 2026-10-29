"""Reports one mission run's events to the cloud, live and durably.

Why this exists: a run executes on the bridge with no browser involved, so the
bridge itself must tell the world what happened. Each RunEvent goes two ways.
It is published on the MQTT `.../run` topic at once, so a LiveOps page can
follow the run live; and it is queued and uploaded over HTTP, which is what the
cloud's run record is built from. MQTT is the fast path and HTTP the one that
counts, so a failed upload keeps the events and retries rather than dropping
them: a run on a site with flaky uplink must still arrive complete.

The queue is bounded. Past `max_queue`, the oldest step_* event is dropped,
because a per-step trail is the cheapest thing to lose. Lifecycle events
(run_started, paused, resumed, run_ended, alert) are never dropped: they say
whether the run happened, how it ended and why, and a run record without its
run_ended would stay "running" forever. One `alert` per overflow streak states
how many step events were lost, so the gap is visible rather than silent.

Uses urllib from the stdlib, like snapshots.py: one small POST, no auth.
"""
from __future__ import annotations

import asyncio
import json
import logging
import urllib.request
from typing import Callable, List, Optional

from shared.schemas.runs import RunEvent, RunEventKind

logger = logging.getLogger("robot_bridge.run_reporter")

_STEP_KINDS = {"step_started", "step_done", "step_failed", "step_skipped"}


def post_run_events(
    cloud_api_url: str, run_id: str, events: List[RunEvent], timeout_s: float = 5.0
) -> None:
    """POSTs `{"events": [...]}` to the cloud. Raises on any failure (HTTP error,
    unreachable cloud, timeout) so the caller keeps the events queued."""
    url = f"{cloud_api_url.rstrip('/')}/runs/{run_id}/events"
    body = json.dumps({"events": [e.model_dump(mode="json") for e in events]}).encode("utf-8")
    request = urllib.request.Request(
        url, data=body, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(request, timeout=timeout_s) as response:
        response.read()


class RunReporter:
    def __init__(
        self,
        run_id: str,
        publish: Callable[[RunEvent], None],
        upload: Callable[[str, List[RunEvent]], None],
        clock_iso: Callable[[], str],
        max_queue: int = 500,
    ) -> None:
        self._run_id = run_id
        self._publish = publish
        self._upload = upload
        self._clock_iso = clock_iso
        self._max_queue = max_queue
        self._seq = 0
        self._queue: List[RunEvent] = []
        # The alert recording the current overflow streak, and how many step
        # events it has lost. Reset once the queue is successfully flushed.
        self._gap_alert: Optional[RunEvent] = None
        self._dropped = 0

    @property
    def pending(self) -> int:
        return len(self._queue)

    def _make(self, kind: RunEventKind, **fields) -> RunEvent:
        event = RunEvent(
            run_id=self._run_id, seq=self._seq, at=self._clock_iso(), kind=kind, **fields
        )
        self._seq += 1
        return event

    def emit(
        self,
        kind: RunEventKind,
        *,
        block_id: Optional[str] = None,
        message: Optional[str] = None,
        result=None,
        reason: Optional[str] = None,
        snapshot_id: Optional[str] = None,
    ) -> RunEvent:
        event = self._make(
            kind, block_id=block_id, message=message, result=result,
            reason=reason, snapshot_id=snapshot_id,
        )
        self._deliver(event)
        self._enqueue(event)
        return event

    def _deliver(self, event: RunEvent) -> None:
        # The live feed is best effort; the queued upload is what must succeed.
        try:
            self._publish(event)
        except Exception:
            logger.warning("could not publish run event %s live", event.seq, exc_info=True)

    def _enqueue(self, event: RunEvent) -> None:
        self._queue.append(event)
        if len(self._queue) <= self._max_queue:
            return
        victim = next((i for i, e in enumerate(self._queue) if e.kind in _STEP_KINDS), None)
        if victim is None:
            # Only lifecycle events left: keep them all, even past the limit.
            return
        del self._queue[victim]
        self._dropped += 1
        message = f"{self._dropped} step events dropped while the cloud was unreachable"
        if self._gap_alert is None:
            self._gap_alert = self._make("alert", message=message)
            self._deliver(self._gap_alert)
            self._queue.append(self._gap_alert)
        else:
            # Same streak: update the queued alert rather than adding another.
            self._gap_alert.message = message

    async def flush_once(self) -> bool:
        if not self._queue:
            return True
        batch = list(self._queue)
        try:
            await asyncio.to_thread(self._upload, self._run_id, batch)
        except Exception as exc:
            logger.warning("run %s upload failed (%d queued): %s", self._run_id, len(batch), exc)
            return False
        # Events emitted while the upload was in flight stay queued.
        del self._queue[: len(batch)]
        if not self._queue:
            self._gap_alert = None
            self._dropped = 0
        return True

    async def flush_forever(self, stop: asyncio.Event, interval_s: float = 2.0) -> None:
        while not stop.is_set():
            await self.flush_once()
            try:
                await asyncio.wait_for(stop.wait(), timeout=interval_s)
            except asyncio.TimeoutError:
                pass
        await self.flush_once()
