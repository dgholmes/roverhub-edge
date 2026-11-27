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

`selected` (detection_switch.Switch.detectors) is the detectors to run; None
is all of them. One left out does no work -- no pose without base.pose, no
tracking, fall rules or incidents without base.fall -- and its status says
"switched off", never "running". off_status() is the status of a service
with detection off altogether (main.wait_while_off).

`people_feed` (people_feed.PeopleFeed, Greeter mode, 0.0.36): when given,
every processed frame's tracked people go to the bridge on this device --
including a frame with nobody in it. The tracker then runs whether or not
base.fall does, so the people carry track ids.

People on the console's video (0.0.38): with config.people_publish_hz > 0
(PERCEPTION_PEOPLE_PUBLISH_HZ, default 10), processed frames' people go to
the publisher as a PeopleFrame (publisher.publish_people, QoS 0), at most that
often -- paced like the frames themselves -- and also when nobody is seen, so
the console clears its boxes. Never while detection is off: then no pipeline
runs. The tracker runs for it too, so the people carry track ids.

Every status also carries the operator's setting (0.0.31): `enabled`,
`selected` (the chosen detectors with what they need, in DETECTORS order) and
`off_reason` ("switched_off" / "survey", None while it runs).
"""
from __future__ import annotations

import logging
import threading
import time
from collections import deque
from datetime import datetime, timezone
from typing import Callable, Deque, List, Optional

from detection_switch import OFF_BY_OPERATOR
from shared.schemas.detection import PEOPLE_FRAME_MAX, DetectorInfo, PeopleFrame, PerceptionStatus

log = logging.getLogger(__name__)

READ_TIMEOUT_S = 1.0
STALE_FRAME_S = 1.0
# 4 s plus at most one 1 s read timeout: "unavailable" goes out within 5 s of
# the last frame.
UNAVAILABLE_AFTER_S = 4.0
DEGRADED_BELOW = 0.8          # of target_fps
WINDOW = 100                  # frames in the rolling fps / latency window

# Every detector a status lists, in order: id, kind, the config field (or the
# literal) that is its version, labels. detection_switch.ALL_DETECTORS is the
# same ids (tests/test_detection_switch.py keeps the two equal).
DETECTORS = (
    ("base.person", "model", "detector_model", ["person"]),
    ("base.pose", "model", "pose_model", ["person"]),
    ("base.fall", "derived", "fall.py", ["fallen_person", "person_lying"]),
)


def in_order(detectors) -> List[str]:
    """`detectors` (None = all of them) in the order a status lists them."""
    return [detector_id for detector_id, *_ in DETECTORS if detectors is None or detector_id in detectors]


def build_status(config, state: str, why: Optional[str], fps: Optional[float], now: float,
                 selected=None, switch=None) -> PerceptionStatus:
    """The PerceptionStatus for detectors in `state`. A detector not in
    `selected` (None = all) is "unavailable", switched off, whatever the rest
    are doing.

    The status's own enabled / selected / off_reason (0.0.31) are the
    operator's setting as perception read it: `switch` (a detection_switch.
    Switch) when given, else what is running -- on, with `selected`."""
    if switch is None:
        enabled, chosen, off_reason = True, in_order(selected), None
    else:
        enabled, chosen, off_reason = switch.enabled, in_order(switch.detectors), switch.off_reason
    live_fps = None if state == "unavailable" else fps

    def info(detector_id: str, kind: str, version: str, labels: List[str]) -> DetectorInfo:
        if selected is not None and detector_id not in selected:
            return DetectorInfo(detector_id=detector_id, kind=kind, version=version, labels=labels,
                                status="unavailable", fps=None, reason=OFF_BY_OPERATOR)
        return DetectorInfo(detector_id=detector_id, kind=kind, version=version, labels=labels,
                            status=state, fps=live_fps, reason=why)

    return PerceptionStatus(
        robot_id=config.robot_id, site_id=config.site_id,
        at=datetime.fromtimestamp(now, tz=timezone.utc).isoformat(),
        camera=config.camera, source_state="unavailable" if state == "unavailable" else "live",
        fps=live_fps,
        detectors=[info(detector_id, kind, getattr(config, version, version), labels)
                   for detector_id, kind, version, labels in DETECTORS],
        enabled=enabled, selected=chosen, off_reason=off_reason,
    )


def off_status(config, switch, now: float) -> PerceptionStatus:
    """Detection is off (`switch`, a detection_switch.Switch that is not on):
    nothing is running, and no camera is being read. Each detector's reason
    is the switch's (detection_switch.OFF_*); the status carries the setting."""
    return build_status(config, "unavailable", switch.reason, None, now, switch=switch)


class Pipeline:
    def __init__(self, config, source, detector, pose, tracker, fall, alert, blurrer, publisher,
                 clock: Callable[[], float] = time.time, selected=None, people_feed=None) -> None:
        self.config = config
        self.people_feed = people_feed
        self.selected = selected
        self._pose_on = pose is not None and (selected is None or "base.pose" in selected)
        self._fall_on = selected is None or "base.fall" in selected
        self.source, self.detector, self.pose = source, detector, pose
        self.tracker, self.fall, self.alert = tracker, fall, alert
        self.blurrer, self.publisher, self.clock = blurrer, publisher, clock
        self.period = 1.0 / config.target_fps
        people_hz = getattr(config, "people_publish_hz", 0.0) or 0.0
        self._people_period = 1.0 / people_hz if people_hz > 0 else None
        self._people_due: Optional[float] = None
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

        if now - frame.ts > STALE_FRAME_S or now < self._next_due:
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
        if people and self._pose_on:
            people = self.pose.estimate(frame, people)
        tracked = None
        if self._fall_on or self.people_feed is not None or self._people_period is not None:
            tracks = self.tracker.update(people, now=frame.ts)
            tracked = [t.detection for t in tracks]
            if self.people_feed is not None:
                try:
                    self.people_feed.send(frame.ts, frame.camera, tracked)
                except Exception:
                    log.exception("people feed failed; continuing")
        self._maybe_publish_people(frame, people if tracked is None else tracked, now)
        if self._fall_on:
            events = self.fall.update(tracks, now=frame.ts)
            if events:
                # Redact everyone seen, including people too uncertain to track.
                self.alert.handle(events, frame, [t.detection for t in tracks] + unsure, self.blurrer)
        done = self.clock()
        self.latency_ms.append((done - started) * 1000.0)
        self._processed.append(done)
        self._maybe_status(done)

    def _maybe_publish_people(self, frame, people, now: float) -> None:
        """A PeopleFrame for this frame, unless it is not yet due. Paced on
        the processing clock exactly as step() paces frames, so at a rate of
        target_fps every processed frame goes out, and never bursting to
        catch up after a gap."""
        period = self._people_period
        if period is None:
            return
        if self._people_due is not None and now < self._people_due:
            return
        self._people_due = now + period if self._people_due is None else max(self._people_due + period, now)
        try:
            self.publisher.publish_people(PeopleFrame(
                robot_id=self.config.robot_id, site_id=self.config.site_id, camera=frame.camera,
                at=datetime.fromtimestamp(frame.ts, tz=timezone.utc).isoformat(),
                people=list(people)[:PEOPLE_FRAME_MAX]))
        except Exception:
            log.exception("could not publish the people frame; continuing")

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

    def status(self, reason: Optional[str] = None, switch=None) -> PerceptionStatus:
        """`reason` makes every running detector "unavailable" with it (the
        final status). `switch`: the setting the status reports, when it is no
        longer the one this pipeline runs (main: a switch-exit)."""
        cfg = self.config
        fps = self.fps()
        if self.source_state == "unavailable" or reason:
            waiting = "waiting for the camera" if not self._seen_frame else "camera stream unavailable"
            state, why = "unavailable", reason or waiting
        elif fps is not None and fps < DEGRADED_BELOW * cfg.target_fps:
            state, why = "degraded", f"{fps:.1f} fps, below {DEGRADED_BELOW:.0%} of {cfg.target_fps:g}"
        else:
            state, why = "running", None
        return build_status(cfg, state, why, fps, self.clock(), self.selected, switch=switch)
