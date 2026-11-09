"""Fall / lying detection from tracked poses.

Per frame, each tracked person is "upright", "down" or "unknown"
(classify_posture). Over time, per track (FallClassifier):
  - down continuously for PERSIST_S fires ONE event:
      fallen_person -- the track was upright within FALL_TRANSITION_S before
                       it went down (a fast transition);
      person_lying  -- otherwise, including a person first seen already down.
  - it fires again only after the person has been upright for RECOVER_S.
  - "unknown" frames (no confident torso, no usable box) neither confirm nor
    reset "down", so a few occluded frames don't restart the clock.
A crouch that comes back up inside PERSIST_S never fires.

A fall changes the box from tall to wide so fast that the tracker may give
the person a new id. So "upright just before" also counts any OTHER track
that was upright within FALL_TRANSITION_S at an overlapping box; without
that, a real fall would be reported as the milder person_lying.

The constants are starting values; the phase 1 gate tunes them on recorded
footage and records the final numbers here and in docs/perception/phase1-gate.md.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Literal, Optional, Sequence, Tuple

from shared.schemas.detection import Detection
from tracking import Box, Track, iou

KP_MIN_CONF = 0.3
DOWN_TORSO_ANGLE_DEG = 40.0
DOWN_BBOX_ASPECT = 1.3
FALL_TRANSITION_S = 2.0
PERSIST_S = 2.0
RECOVER_S = 3.0
# Per-track state is kept this long after the track was last seen, then dropped.
TRACK_FORGET_S = 5.0
# Unseen for longer than this, a track's "down"/"upright" runs restart: PERSIST_S
# must be time actually observed down, not a dip, a gap and one more frame
# (review I2). 1 s, not less: lying people are the hardest to keep detected.
MAX_UNSEEN_S = 1.0
# A horizontal torso is only "down" if the legs are not hanging well below the
# hips -- otherwise it is someone bent over at the waist (review I2). In units
# of the torso's own length.
LEGS_BELOW_HIPS = 0.5

Posture = Literal["upright", "down", "unknown"]
FallLabel = Literal["fallen_person", "person_lying"]

_L_SHOULDER, _R_SHOULDER, _L_HIP, _R_HIP = 5, 6, 11, 12
_LEGS = (13, 14, 15, 16)  # knees, ankles


def _midpoint(kp: Sequence[Sequence[float]], a: int, b: int) -> Optional[Tuple[float, float]]:
    """Mean of whichever of the two joints is confident; None if neither is.
    One side is enough: seen side-on, the far shoulder and hip are hidden."""
    pts = [kp[i] for i in (a, b) if kp[i][2] >= KP_MIN_CONF]
    if not pts:
        return None
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def classify_posture(keypoints, bbox: Tuple[float, float, float, float],
                     frame_aspect: float) -> Posture:
    """`keypoints` and `bbox` are normalised to the frame; `frame_aspect` is
    width/height, used to measure angles and box shapes in pixels."""
    if keypoints is not None and len(keypoints) >= 17:
        shoulders = _midpoint(keypoints, _L_SHOULDER, _R_SHOULDER)
        hips = _midpoint(keypoints, _L_HIP, _R_HIP)
        if shoulders is not None and hips is not None:
            dx = (hips[0] - shoulders[0]) * frame_aspect
            dy = hips[1] - shoulders[1]
            if dx != 0 or dy != 0:
                angle = math.degrees(math.atan2(abs(dy), abs(dx)))
                if angle > DOWN_TORSO_ANGLE_DEG:
                    return "upright"
                torso = math.hypot(dx, dy)
                drops = [keypoints[i][1] - hips[1] for i in _LEGS if keypoints[i][2] >= KP_MIN_CONF]
                if drops and max(drops) > LEGS_BELOW_HIPS * torso:
                    return "upright"   # bent over at the waist, standing on its legs
                return "down"
    _, _, w, h = bbox
    if w <= 0 or h <= 0:
        return "unknown"
    return "down" if (w * frame_aspect) / h >= DOWN_BBOX_ASPECT else "upright"


@dataclass(frozen=True)
class FallEvent:
    track_id: str
    label: FallLabel
    detection: Detection
    at: float


@dataclass
class _TrackState:
    last_seen: float
    last_upright: Optional[float] = None   # last time seen upright
    last_upright_bbox: Optional[Box] = None
    upright_since: Optional[float] = None  # start of the current upright run
    down_since: Optional[float] = None     # start of the current down run
    fired: bool = False                    # an event is out and not yet recovered


class FallClassifier:
    def __init__(self, frame_aspect: float = 16 / 9) -> None:
        self.frame_aspect = frame_aspect
        self._state: Dict[str, _TrackState] = {}

    def reset(self) -> None:
        """Forget every track, e.g. after the camera feed was lost."""
        self._state = {}

    def _upright_nearby(self, track_id: str, bbox: Box, down_since: float) -> bool:
        for tid, s in self._state.items():
            if tid == track_id or s.last_upright is None or s.last_upright_bbox is None:
                continue
            if 0 <= down_since - s.last_upright <= FALL_TRANSITION_S and iou(s.last_upright_bbox, bbox) > 0:
                return True
        return False

    def update(self, tracks: List[Track], now: float) -> List[FallEvent]:
        self._state = {tid: s for tid, s in self._state.items()
                       if now - s.last_seen <= TRACK_FORGET_S}
        events: List[FallEvent] = []
        for tr in tracks:
            s = self._state.setdefault(tr.track_id, _TrackState(last_seen=now))
            if now - s.last_seen > MAX_UNSEEN_S:
                s.down_since = None
                s.upright_since = None
            s.last_seen = now
            d = tr.detection
            posture = classify_posture(d.keypoints, d.bbox, self.frame_aspect)

            if posture == "upright":
                s.down_since = None
                if s.upright_since is None:
                    s.upright_since = now
                s.last_upright = now
                s.last_upright_bbox = d.bbox
                if s.fired and now - s.upright_since >= RECOVER_S:
                    s.fired = False
            elif posture == "down":
                s.upright_since = None
                if s.down_since is None:
                    s.down_since = now
                if not s.fired and now - s.down_since >= PERSIST_S:
                    fast = ((s.last_upright is not None
                             and s.down_since - s.last_upright <= FALL_TRANSITION_S)
                            or self._upright_nearby(tr.track_id, d.bbox, s.down_since))
                    events.append(FallEvent(tr.track_id, "fallen_person" if fast else "person_lying",
                                            d, now))
                    s.fired = True
            # "unknown": no change.
        return events
