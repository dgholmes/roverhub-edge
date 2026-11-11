"""The built-in fall alert: FallEvents -> Incidents with blurred evidence.

Phase 1 has no rule engine (phase 3); this is the one hard-coded rule,
`builtin.fall_alert`. Severity: fallen_person -> critical, person_lying ->
warning. Both labels are one family: an event is suppressed when ANY fall
incident fired within the cooldown for the same track, or for a box that
overlaps it or sits within about one box of it. Re-tracking after an
occlusion gives the same fallen person a new id that has never been upright,
so it reads as person_lying; the robot moving shifts their box. Neither may
raise a second incident (review I1).

`people` passed to handle() is every detected person to redact, including
low-confidence ones below the alert threshold (review I8).
"""
from __future__ import annotations

import logging
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, List, Optional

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
                 spatial_iou: float = 0.3, spool=None) -> None:
        self.site_id, self.robot_id, self.camera = site_id, robot_id, camera
        self.evidence = evidence
        self.publish = publish
        self.cooldown_s = cooldown_s
        self.spatial_iou = spatial_iou
        # spool.IncidentSpool: each incident goes to disk before it is
        # published, so a restart while offline does not lose it.
        self.spool = spool
        self._fired: List[_Fired] = []

    def _spool(self, incident: Incident, evidence_path: Optional[str]) -> None:
        if self.spool is None:
            return
        try:
            jpeg = Path(evidence_path).read_bytes() if evidence_path else None
            self.spool.put(incident, jpeg)
        except Exception:
            # Publishing still goes ahead; only the restart-safety is lost.
            log.exception("could not spool incident %s; publishing it without a durable copy",
                          incident.incident_id)

    @staticmethod
    def _near(a: Box, b: Box) -> bool:
        """Within about one box of each other: |dx| of centres <= 1.5x the
        wider box, |dy| <= half the taller. Generous sideways, because the
        robot turning shifts the person's box sideways."""
        dx = abs((a[0] + a[2] / 2) - (b[0] + b[2] / 2))
        dy = abs((a[1] + a[3] / 2) - (b[1] + b[3] / 2))
        return dx <= 1.5 * max(a[2], b[2]) and dy <= 0.5 * max(a[3], b[3])

    def _suppressed(self, e: FallEvent) -> bool:
        for f in self._fired:
            if e.at - f.at >= self.cooldown_s:
                continue
            if (f.track_id == e.track_id or iou(f.bbox, e.detection.bbox) >= self.spatial_iou
                    or self._near(f.bbox, e.detection.bbox)):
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
            incident_id = f"{self.robot_id}-{uuid.uuid4().hex[:12]}"
            opened_at = iso_ts(frame.ts)
            # Redact FIRST, then draw on the redacted copy: no raw pixels reach disk.
            image = annotate(redact(frame.image, people, blurrer), [e.detection])
            evidence_path = None
            try:
                snapshot_id, evidence_path = self.evidence.save(incident_id, image, frame.camera, opened_at)
            except Exception:
                # A full disk must not cost the alert itself (review I3).
                log.exception("could not save evidence for %s; publishing without it", incident_id)
                snapshot_id = None
            incident = Incident(
                incident_id=incident_id, robot_id=self.robot_id, site_id=self.site_id,
                rule_id=RULE_ID, label=e.label, severity=SEVERITY[e.label], opened_at=opened_at,
                camera=self.camera, detections=[e.detection],
                evidence_snapshot_ids=[snapshot_id] if snapshot_id else [],
                evidence_pending=snapshot_id is None,
                message=f"{WORDING[e.label]} — {self.camera} camera ({e.detection.confidence:.0%})",
            )
            self._spool(incident, evidence_path)
            try:
                self.publish(incident)
            except Exception:
                log.exception("could not publish incident %s", incident_id)
            # Cooldown starts once the incident was raised, not before (review I3).
            self._fired.append(_Fired(e.label, e.track_id, e.detection.bbox, e.at))
            incidents.append(incident)
        return incidents
