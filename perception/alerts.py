"""The built-in fall alert: FallEvents -> Incidents with blurred evidence.

Phase 1 has no rule engine (phase 3); this is the one hard-coded rule,
`builtin.fall_alert`. Severity: fallen_person -> critical, person_lying ->
warning. An event is suppressed when the same label already fired within the
cooldown for the same track OR for any box overlapping it (IoU >= 0.3) -- the
second condition is what stops a re-tracked person (new id after an
occlusion) from raising a second incident.
"""
from __future__ import annotations

import logging
import uuid
from dataclasses import dataclass
from typing import Callable, List

from blur import FaceBlurrer, redact
from detectors.person import iso_ts
from evidence import EvidenceStore, annotate
from fall import FallEvent
from frames import Frame
from shared.schemas.detection import Detection, Incident
from tracking import Box, iou

log = logging.getLogger(__name__)

RULE_ID = "builtin.fall_alert"
SEVERITY = {"fallen_person": "critical", "person_lying": "warning"}
WORDING = {"fallen_person": "Fallen person detected", "person_lying": "Person lying down"}


@dataclass
class _Fired:
    label: str
    track_id: str
    bbox: Box
    at: float


class BuiltinFallAlert:
    def __init__(self, site_id: str, robot_id: str, camera: str, evidence: EvidenceStore,
                 publish: Callable[[Incident], None], cooldown_s: float = 300.0,
                 spatial_iou: float = 0.3) -> None:
        self.site_id, self.robot_id, self.camera = site_id, robot_id, camera
        self.evidence = evidence
        self.publish = publish
        self.cooldown_s = cooldown_s
        self.spatial_iou = spatial_iou
        self._fired: List[_Fired] = []

    def _suppressed(self, e: FallEvent) -> bool:
        for f in self._fired:
            if f.label != e.label or e.at - f.at >= self.cooldown_s:
                continue
            if f.track_id == e.track_id or iou(f.bbox, e.detection.bbox) >= self.spatial_iou:
                return True
        return False

    def handle(self, events: List[FallEvent], frame: Frame, people: List[Detection],
               blurrer: FaceBlurrer) -> List[Incident]:
        if events:  # forget anything whose cooldown has run out
            now = events[0].at
            self._fired = [f for f in self._fired if now - f.at < self.cooldown_s]
        incidents: List[Incident] = []
        for e in events:
            if self._suppressed(e):
                log.info("suppressed %s for %s (cooldown)", e.label, e.track_id)
                continue
            self._fired.append(_Fired(e.label, e.track_id, e.detection.bbox, e.at))
            incident_id = f"{self.robot_id}-{uuid.uuid4().hex[:12]}"
            opened_at = iso_ts(frame.ts)
            # Redact FIRST, then draw on the redacted copy: no raw pixels reach disk.
            image = annotate(redact(frame.image, people, blurrer), [e.detection])
            snapshot_id, _ = self.evidence.save(incident_id, image, frame.camera, opened_at)
            incident = Incident(
                incident_id=incident_id, robot_id=self.robot_id, site_id=self.site_id,
                rule_id=RULE_ID, label=e.label, severity=SEVERITY[e.label], opened_at=opened_at,
                camera=self.camera, detections=[e.detection],
                evidence_snapshot_ids=[snapshot_id] if snapshot_id else [],
                evidence_pending=snapshot_id is None,
                message=f"{WORDING[e.label]} — {self.camera} camera ({e.detection.confidence:.0%})",
            )
            try:
                self.publish(incident)
            except Exception:
                log.exception("could not publish incident %s", incident_id)
            incidents.append(incident)
        return incidents
