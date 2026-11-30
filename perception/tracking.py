"""Greedy IoU tracker: enough to give one person one id across frames.

Matching is per frame, highest IoU first. A box the IoU step leaves
unmatched then goes to the nearest unmatched track whose box has its centre
and its bottom edge (the feet) within `near_match` of the frame of this one:
the same person whose box jumped -- an arm raised over the head, a turn,
half of them cut off by the frame -- rather than a new one. The top edge is
left out on purpose: raising an arm moves it, the feet do not.

A track survives `max_missed_s` without a match (a turn away, someone
walking in front) and is dropped after that. update() returns only the
tracks matched or created in this frame.

Why (rover-jetson, 2026-11-30): with IoU alone and 1.5 s, one person
standing at the robot got a new id every few seconds, and Greeter mode
greeted them again every cooldown as somebody new.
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


def _feet_gap(a: Box, b: Box) -> float:
    """How far apart two boxes stand: the larger of the gap between their
    horizontal centres and the gap between their bottom edges, in frame
    fractions."""
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    return max(abs((ax + aw / 2) - (bx + bw / 2)), abs((ay + ah) - (by + bh)))


@dataclass
class Track:
    track_id: str
    detection: Detection
    first_seen: float
    last_seen: float


class IouTracker:
    def __init__(self, iou_match: float = 0.3, max_missed_s: float = 4.0, near_match: float = 0.12) -> None:
        self.iou_match = iou_match
        self.max_missed_s = max_missed_s
        self.near_match = near_match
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

        # The same person whose box jumped: nearest first, centre and feet.
        near = []
        for tid, t in self._tracks.items():
            if tid in used_tracks:
                continue
            for j, d in enumerate(detections):
                if j in assigned:
                    continue
                gap = _feet_gap(t.detection.bbox, d.bbox)
                if gap <= self.near_match:
                    near.append((gap, tid, j))
        for _gap, tid, j in sorted(near):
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
