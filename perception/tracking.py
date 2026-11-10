"""Greedy IoU tracker: enough to give one person one id across frames.

Matching is per frame, highest IoU first. A track survives `max_missed_s`
without a match (a brief occlusion keeps its id) and is dropped after that.
update() returns only the tracks matched or created in this frame.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Tuple

from shared.schemas.detection import Detection

Box = Tuple[float, float, float, float]


def iou(a: Box, b: Box) -> float:
    ax0, ay0, aw, ah = a
    bx0, by0, bw, bh = b
    ix = max(0.0, min(ax0 + aw, bx0 + bw) - max(ax0, bx0))
    iy = max(0.0, min(ay0 + ah, by0 + bh) - max(ay0, by0))
    inter = ix * iy
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


@dataclass
class Track:
    track_id: str
    detection: Detection
    first_seen: float
    last_seen: float


class IouTracker:
    def __init__(self, iou_match: float = 0.3, max_missed_s: float = 1.5) -> None:
        self.iou_match = iou_match
        self.max_missed_s = max_missed_s
        self._tracks: Dict[str, Track] = {}
        self._counter = 0

    def reset(self) -> None:
        """Drop every track (ids keep counting up, so none is ever reused)."""
        self._tracks = {}

    def update(self, detections: List[Detection], now: float) -> List[Track]:
        self._tracks = {tid: t for tid, t in self._tracks.items()
                        if now - t.last_seen <= self.max_missed_s}

        pairs = sorted(
            ((iou(t.detection.bbox, d.bbox), tid, j)
             for tid, t in self._tracks.items() for j, d in enumerate(detections)),
            reverse=True,
        )
        assigned: Dict[int, str] = {}
        used_tracks = set()
        for score, tid, j in pairs:
            if score < self.iou_match:
                break
            if tid in used_tracks or j in assigned:
                continue
            assigned[j] = tid
            used_tracks.add(tid)

        current: List[Track] = []
        for j, det in enumerate(detections):
            tid = assigned.get(j)
            if tid is None:
                self._counter += 1
                tid = f"t{self._counter}"
                track = Track(tid, det, first_seen=now, last_seen=now)
                self._tracks[tid] = track
            else:
                track = self._tracks[tid]
                track.last_seen = now
            track.detection = det.model_copy(update={"track_id": tid})
            current.append(track)
        return current
