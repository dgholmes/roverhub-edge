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
import urllib.error
import urllib.request
from typing import Callable, List, Optional

from cloud_auth import auth_headers

from shared.schemas.runs import RunEvent, RunEventKind

logger = logging.getLogger("robot_bridge.run_reporter")

_STEP_KINDS = {"step_started", "step_done", "step_failed", "step_skipped"}

# HTTP statuses that mean the cloud will never take this run's events: it does
# not know the run (404) or refuses it outright (422). Retrying those forever
# kept a flush loop alive for the life of the bridge (final review I3). Every
# other failure -- 5xx, a timeout, the cloud unreachable -- is retried.
_GIVE_UP_STATUSES = frozenset({404, 422})


def post_run_events(
    cloud_api_url: str, run_id: str, events: List[RunEvent], timeout_s: float = 5.0,
    api_key: str = "",
) -> None:
    """POSTs `{"events": [...]}` to the cloud. Raises on any failure (HTTP error,
    unreachable cloud, timeout) so the caller keeps the events queued."""
    url = f"{cloud_api_url.rstrip('/')}/runs/{run_id}/events"
    body = json.dumps({"events": [e.model_dump(mode="json") for e in events]}).encode("utf-8")
    request = urllib.request.Request(
        url, data=body, headers={"Content-Type": "application/json", **auth_headers(api_key)},
        method="POST",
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
        seq_start: int = 0,
        part: int = 1,
        robot_id: Optional[str] = None,
    ) -> None:
        self._run_id = run_id
        # Battery return (0.0.46): a run continued after a swap is a new PART
        # of the same run, its events numbered on from `seq_start` (the
        # backend sends one more than the highest it stored: it keeps the
        # first copy per seq, so part 2 starting at 0 would be dropped as
        # duplicates). Every event carries its part and robot.
        self._part = part
        self._robot_id = robot_id
        self._publish = publish
        self._upload = upload
        self._clock_iso = clock_iso
        self._max_queue = max_queue
        self._seq = seq_start
        self._queue: List[RunEvent] = []
        # The alert recording the current overflow streak, and how many step
        # events it has lost. It is only ever mutated while still queued and
        # not part of an in-flight upload; otherwise a fresh alert is emitted,
        # because the backend keeps the first copy it receives per seq.
        self._gap_alert: Optional[RunEvent] = None
        self._dropped = 0
        # Seqs of the batch currently being uploaded.
        self._in_flight: set = set()
        # Set when the cloud answered 404/422: nothing more is queued or sent.
        self._abandoned = False

    @property
    def abandoned(self) -> bool:
        return self._abandoned

    @property
    def pending(self) -> int:
        return len(self._queue)

    def start_part(self, part: int, seq_start: int, robot_id: Optional[str] = None) -> None:
        """Number this reporter's events as part `part`, from `seq_start`.
        Before the first event only (the executor calls it as it makes the
        reporter); `robot_id` None keeps the one it was made with."""
        self._part = part
        self._seq = seq_start
        if robot_id is not None:
            self._robot_id = robot_id

    @property
    def part(self) -> int:
        return self._part

    @property
    def next_seq(self) -> int:
        return self._seq

    def _make(self, kind: RunEventKind, **fields) -> RunEvent:
        event = RunEvent(
            run_id=self._run_id, seq=self._seq, at=self._clock_iso(), kind=kind,
            part=self._part, robot_id=self._robot_id or None, **fields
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
        waypoint_id: Optional[str] = None,
        position=None,
        actor: Optional[str] = None,
        checkpoint=None,
        battery_pct: Optional[float] = None,
        estimate=None,
    ) -> RunEvent:
        # waypoint_id / position (route legs) and actor (who resumed a blocked
        # run) since 0.0.16; RunEvent has carried all three since it existed.
        # checkpoint / battery_pct / estimate: battery return (0.0.46).
        extra = {}
        if checkpoint is not None:
            extra["checkpoint"] = checkpoint
        if battery_pct is not None:
            extra["battery_pct"] = battery_pct
        if estimate is not None:
            extra["estimate"] = estimate
        event = self._make(
            kind, block_id=block_id, message=message, result=result,
            reason=reason, snapshot_id=snapshot_id,
            waypoint_id=waypoint_id, position=position, actor=actor, **extra,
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
        if self._abandoned:
            return
        self._queue.append(event)
        if len(self._queue) <= self._max_queue:
            return
        victim = next((i for i, e in enumerate(self._queue) if e.kind in _STEP_KINDS), None)
        if victim is None:
            # Only lifecycle events left: keep them all, even past the limit.
            return
        del self._queue[victim]
        alert = self._gap_alert
        editable = (
            alert is not None
            and alert.seq not in self._in_flight
            and any(e is alert for e in self._queue)
        )
        if editable:
            self._dropped += 1
            alert.message = self._gap_message()
        else:
            # No alert yet, or the last one is already sent (or being sent):
            # start a new streak with a new seq so the count still arrives.
            self._dropped = 1
            self._gap_alert = self._make("alert", message=self._gap_message())
            self._deliver(self._gap_alert)
            self._queue.append(self._gap_alert)

    def _gap_message(self) -> str:
        return f"{self._dropped} step events dropped while the cloud was unreachable"

    async def flush_once(self) -> bool:
        if self._abandoned:
            return False
        if not self._queue:
            return True
        batch = list(self._queue)
        sent = {e.seq for e in batch}
        self._in_flight = sent
        try:
            await asyncio.to_thread(self._upload, self._run_id, batch)
        except urllib.error.HTTPError as exc:
            if exc.code in _GIVE_UP_STATUSES:
                logger.warning(
                    "run %s: the cloud refused its events with HTTP %d; dropping %d queued "
                    "event(s) and no longer uploading this run (they were still published live)",
                    self._run_id, exc.code, len(self._queue))
                self._abandoned = True
                self._queue = []
                self._gap_alert = None
                return False
            logger.warning("run %s upload failed (%d queued): %s", self._run_id, len(batch), exc)
            return False
        except Exception as exc:
            logger.warning("run %s upload failed (%d queued): %s", self._run_id, len(batch), exc)
            return False
        finally:
            self._in_flight = set()
        # Remove by seq, not by position: while the upload was in flight emit()
        # may have evicted events from the front, which would shift a slice and
        # delete an unsent event (e.g. run_ended).
        self._queue = [e for e in self._queue if e.seq not in sent]
        return True

    async def flush_forever(self, stop: asyncio.Event, interval_s: float = 2.0) -> None:
        """Flushes every `interval_s` until `stop` is set, then keeps trying
        until nothing is pending. run_ended must reach the cloud even if the
        link comes back after the run is over, so it does not give up --
        except on HTTP 404/422, which mean the cloud will never accept this
        run: then it returns at once, whether or not the run has ended."""
        while True:
            await self.flush_once()
            if self._abandoned:
                return
            if stop.is_set():
                if not self._queue:
                    return
                await asyncio.sleep(interval_s)
                continue
            try:
                await asyncio.wait_for(stop.wait(), timeout=interval_s)
            except asyncio.TimeoutError:
                pass
