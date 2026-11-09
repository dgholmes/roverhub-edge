"""Face redaction, fail-closed. Nothing may leave the Jetson unredacted.

redact() is the ONLY function evidence code may call. It blurs the union of
  - every face YuNet finds, and
  - every detected person's head regions: the top quarter of an upright
    person's box or both ends of a lying one, ALWAYS, plus a box around the
    nose/eye/ear keypoints when they are confident (head_regions).
So a person facing away, too small for the face detector, or seen on a host
where YuNet cannot load (the Jetson's OpenCV 4.5.4 predates
cv2.FaceDetectorYN) still has their head blurred. A face YuNet finds that the
person detector missed is blurred too.
"""
from __future__ import annotations

import logging
from typing import List, Optional, Sequence, Tuple

import numpy as np

from shared.schemas.detection import Detection

log = logging.getLogger(__name__)

Box = Tuple[int, int, int, int]  # x0, y0, x1, y1 in pixels

HEAD_KP_MIN_CONF = 0.2
HEAD_KP = (0, 1, 2, 3, 4)       # nose, eyes, ears (COCO-17)
HEAD_PAD = 0.6                  # of the head keypoints' larger span, each side
HEAD_MIN_FRACTION = 0.5         # a keypoint head box is at least this x the person width
HEAD_BOX_FRACTION = 0.25        # top of the person box when keypoints are unusable
BLUR_PAD = 0.2
PIXELATE_GRID = 8               # each region becomes 8x8 cells, then is smoothed
FACE_SCORE_THRESHOLD = 0.6


def _keypoint_box(det: Detection, fw: int, fh: int) -> Optional[Box]:
    """A box around the confident nose/eye/ear keypoints, padded, and never
    smaller than half the person's width: one visible ear, or nose and eyes
    nearly in a line, must still cover a whole face (review C1)."""
    kp = det.keypoints
    if kp is None or len(kp) < 5:
        return None
    pts = [(kp[i][0] * fw, kp[i][1] * fh) for i in HEAD_KP if kp[i][2] >= HEAD_KP_MIN_CONF]
    if not pts:
        return None
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    half = max(span / 2.0 + HEAD_PAD * span, HEAD_MIN_FRACTION * det.bbox[2] * fw / 2.0, 1.0)
    cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
    return (int(round(cx - half)), int(round(cy - half)), int(round(cx + half)), int(round(cy + half)))


def _box_fallback(det: Detection, fw: int, fh: int) -> List[Box]:
    """Where the head must be, from the person box alone. Upright (taller
    than wide): the top quarter. Lying (wider than tall): the head is at one
    end at full height, and we cannot tell which, so both end thirds."""
    x, y, w, h = det.bbox
    x0, y0, pw, ph = x * fw, y * fh, w * fw, h * fh
    if pw > ph:
        end = pw / 3.0
        return [(int(round(x0)), int(round(y0)), int(round(x0 + end)), int(round(y0 + ph))),
                (int(round(x0 + pw - end)), int(round(y0)), int(round(x0 + pw)), int(round(y0 + ph)))]
    return [(int(round(x0)), int(round(y0)), int(round(x0 + pw)), int(round(y0 + HEAD_BOX_FRACTION * ph)))]


def head_regions(det: Detection, frame_wh: Tuple[int, int]) -> List[Box]:
    """Every region that may hold this person's head: the box-based fallback
    ALWAYS, plus the keypoint box when head keypoints are confident.
    Keypoints can be confidently wrong, so they add to the fallback, never
    replace it."""
    fw, fh = frame_wh
    boxes = _box_fallback(det, fw, fh)
    kp_box = _keypoint_box(det, fw, fh)
    if kp_box is not None:
        boxes.append(kp_box)
    return boxes


class FaceBlurrer:
    def __init__(self, yunet_path: Optional[str]) -> None:
        self._detector = None
        self._size: Optional[Tuple[int, int]] = None
        if not yunet_path:
            log.warning("face detector: no model configured; blurring head regions only")
            return
        try:
            import cv2

            self._detector = cv2.FaceDetectorYN.create(yunet_path, "", (320, 320),
                                                       score_threshold=FACE_SCORE_THRESHOLD)
        except Exception as exc:  # missing file, or an OpenCV without FaceDetectorYN
            log.warning("face detector unavailable (%s); blurring head regions only", exc)
            self._detector = None

    @property
    def available(self) -> bool:
        return self._detector is not None

    def faces(self, image: np.ndarray) -> List[Box]:
        if self._detector is None:
            return []
        h, w = image.shape[:2]
        try:
            if self._size != (w, h):
                self._detector.setInputSize((w, h))
                self._size = (w, h)
            _, found = self._detector.detect(image)
        except Exception as exc:
            log.warning("face detection failed (%s); blurring head regions only", exc)
            return []
        if found is None:
            return []
        return [(int(f[0]), int(f[1]), int(f[0] + f[2]), int(f[1] + f[3])) for f in found]


def blur_regions(image: np.ndarray, boxes: Sequence[Box]) -> np.ndarray:
    """A copy of `image` with every box (padded 20%, clipped) pixelated to an
    8x8 grid and smoothed. The input is never modified."""
    import cv2

    out = image.copy()
    fh, fw = out.shape[:2]
    for x0, y0, x1, y1 in boxes:
        px, py = BLUR_PAD * (x1 - x0), BLUR_PAD * (y1 - y0)
        a0, b0 = max(0, int(x0 - px)), max(0, int(y0 - py))
        a1, b1 = min(fw, int(np.ceil(x1 + px))), min(fh, int(np.ceil(y1 + py)))
        if a1 - a0 < 1 or b1 - b0 < 1:
            continue
        region = out[b0:b1, a0:a1]
        small = cv2.resize(region, (min(PIXELATE_GRID, a1 - a0), min(PIXELATE_GRID, b1 - b0)),
                           interpolation=cv2.INTER_AREA)
        coarse = cv2.resize(small, (a1 - a0, b1 - b0), interpolation=cv2.INTER_NEAREST)
        k = max(3, (min(a1 - a0, b1 - b0) // 4) | 1)
        out[b0:b1, a0:a1] = cv2.GaussianBlur(coarse, (k, k), 0)
    return out


def redact(image: np.ndarray, people: List[Detection], blurrer: FaceBlurrer) -> np.ndarray:
    h, w = image.shape[:2]
    boxes = blurrer.faces(image)
    for p in people:
        boxes.extend(head_regions(p, (w, h)))
    return blur_regions(image, boxes)
