"""The perception loop: frame -> people -> pose -> tracks -> fall -> incident.

step() does one iteration and never queues: frames arrive newest-first from
the source, are skipped to hold target_fps, and are dropped when more than
1 s old (a stalled pipeline must not alert on the past). The source is
"unavailable" after 5 s without a frame; on recovery the tracker and fall
classifier are reset, so nothing seen before the gap can fire after it.

Until the first frame arrives the source is "unavailable" ("waiting for
the camera"), never "live"; that first frame is not a recovery.

One clock throughout, wall time by default: Frame.ts is time.time() at decode,
and the stale check compares against it.
"""
from __future__ import annotations

import logging
import threading
import time
from collections import deque
from datetime import datetime, timezone
from typing import Callable, Deque, List, Optional

from shared.schemas.detection import DetectorInfo, PerceptionStatus

log = logging.getLogger(__name__)

READ_TIMEOUT_S = 1.0
STALE_FRAME_S = 1.0
# 4 s plus at most one 1 s read timeout: "unavailable" goes out within 5 s of
# the last frame.
UNAVAILABLE_AFTER_S = 4.0
DEGRADED_BELOW = 0.8          # of target_fps
WINDOW = 100                  # frames in the rolling fps / latency window
# A frame up to this fraction of a period early still counts as on time. The
# source now arrives at about target_fps (frames.build_gst_pipeline drops the
# rest), so a frame landing a few ms before _next_due must not be skipped --
# that would halve the rate. The rate still never exceeds target_fps on
# average: _next_due advances a whole period per frame processed.
PACE_SLACK = 0.25


class Pipeline:
    def __init__(self, config, source, detector, pose, tracker, fall, alert, blurrer, publisher,
                 clock: Callable[[], float] = time.time) -> None:
        self.config = config
        self.source, self.detector, self.pose = source, detector, pose
        self.tracker, self.fall, self.alert = tracker, fall, alert
        self.blurrer, self.publisher, self.clock = blurrer, publisher, clock
        self.period = 1.0 / config.target_fps
        now = clock()
        self._next_due = now
        self._last_frame_at = now
        self._last_status_at: Optional[float] = None
        self.source_state = "unavailable"
        self._seen_frame = False
        self.last_unavailable_at: Optional[float] = None
        self._processed: Deque[float] = deque(maxlen=WINDOW)
        self.latency_ms: Deque[float] = deque(maxlen=WINDOW)

    # --- one iteration ---------------------------------------------------

    def step(self) -> None:
        frame = self.source.read(READ_TIMEOUT_S)
        now = self.clock()
        if frame is None:
            if self.source_state == "live" and now - self._last_frame_at >= UNAVAILABLE_AFTER_S:
                self._set_source("unavailable", now)
            self._maybe_status(now)
            return

        self._last_frame_at = now
        if not self._seen_frame:
            self._seen_frame = True
            # The fall rules measure angles in pixels: use the real frame shape.
            h, w = frame.image.shape[:2]
            if h and hasattr(self.fall, "frame_aspect"):
                self.fall.frame_aspect = w / h
            self._set_source("live", now)
        elif self.source_state == "unavailable":
            # Back after a gap: forget who was where, so stale state can't fire.
            self.tracker.reset()
            self.fall.reset()
            self._next_due = now
            self._set_source("live", now)

        if now - frame.ts > STALE_FRAME_S or now < self._next_due - PACE_SLACK * self.period:
            self._maybe_status(now)
            return
        # Hold the rate without bursting to catch up after a slow frame.
        self._next_due = max(self._next_due + self.period, now)

        started = self.clock()
        if hasattr(self.detector, "detect_all"):
            everyone = self.detector.detect_all(frame)
            people = [d for d in everyone if d.confidence >= self.detector.threshold]
            unsure = [d for d in everyone if d.confidence < self.detector.threshold]
        else:
            people, unsure = self.detector.detect(frame), []
        people = self.pose.estimate(frame, people) if people else people
        tracks = self.tracker.update(people, now=frame.ts)
        events = self.fall.update(tracks, now=frame.ts)
        if events:
            # Redact everyone seen, including people too uncertain to track.
            self.alert.handle(events, frame, [t.detection for t in tracks] + unsure, self.blurrer)
        done = self.clock()
        self.latency_ms.append((done - started) * 1000.0)
        self._processed.append(done)
        self._maybe_status(done)

    def run(self, stop: threading.Event) -> None:
        while not stop.is_set():
            try:
                self.step()
            except Exception:
                log.exception("perception step failed; continuing")
                stop.wait(1.0)

    # --- status ----------------------------------------------------------

    def _set_source(self, state: str, now: float) -> None:
        log.warning("camera source is now %s", state)
        self.source_state = state
        if state == "unavailable":
            self.last_unavailable_at = now
        self._publish_status(now)

    def _maybe_status(self, now: float) -> None:
        if self._last_status_at is None or now - self._last_status_at >= self.config.status_interval_s:
            self._publish_status(now)

    def _publish_status(self, now: float) -> None:
        self._last_status_at = now
        try:
            self.publisher.publish_status(self.status())
        except Exception:
            log.exception("could not publish perception status")

    def fps(self) -> Optional[float]:
        if len(self._processed) < 2:
            return None
        span = self._processed[-1] - self._processed[0]
        return (len(self._processed) - 1) / span if span > 0 else None

    def status(self, reason: Optional[str] = None) -> PerceptionStatus:
        cfg = self.config
        fps = self.fps()
        if self.source_state == "unavailable" or reason:
            waiting = "waiting for the camera" if not self._seen_frame else "camera stream unavailable"
            state, why = "unavailable", reason or waiting
        elif fps is not None and fps < DEGRADED_BELOW * cfg.target_fps:
            state, why = "degraded", f"{fps:.1f} fps, below {DEGRADED_BELOW:.0%} of {cfg.target_fps:g}"
        else:
            state, why = "running", None
        live_fps = None if state == "unavailable" else fps

        def info(detector_id: str, kind: str, version: str, labels: List[str]) -> DetectorInfo:
            return DetectorInfo(detector_id=detector_id, kind=kind, version=version, labels=labels,
                                status=state, fps=live_fps, reason=why)

        return PerceptionStatus(
            robot_id=cfg.robot_id, site_id=cfg.site_id,
            at=datetime.fromtimestamp(self.clock(), tz=timezone.utc).isoformat(),
            camera=cfg.camera, source_state="unavailable" if state == "unavailable" else "live",
            fps=live_fps,
            detectors=[
                info("base.person", "model", cfg.detector_model, ["person"]),
                info("base.pose", "model", cfg.pose_model, ["person"]),
                info("base.fall", "derived", "fall.py", ["fallen_person", "person_lying"]),
            ],
        )
