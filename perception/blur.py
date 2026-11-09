"""Face redaction, fail-closed. Nothing may leave the Jetson unredacted.

redact() is the ONLY function evidence code may call. It blurs the union of
  - every face YuNet finds, and
  - every detected person's head region: from nose/eye/ear keypoints when they
    are confident, else the top 25% of the person's box.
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
HEAD_BOX_FRACTION = 0.25        # top of the person box when keypoints are unusable
BLUR_PAD = 0.2
PIXELATE_GRID = 8               # each region becomes 8x8 cells, then is smoothed
FACE_SCORE_THRESHOLD = 0.6


def head_region(det: Detection, frame_wh: Tuple[int, int]) -> Box:
    fw, fh = frame_wh
    kp = det.keypoints
    if kp is not None and len(kp) >= 5:
        pts = [(kp[i][0] * fw, kp[i][1] * fh) for i in HEAD_KP if kp[i][2] >= HEAD_KP_MIN_CONF]
        if pts:
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            # Pad by the larger span on both axes: nose and eyes are nearly in
            # a line, so padding the short axis by its own span would leave
            # most of the face outside the box.
            pad = HEAD_PAD * max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
            return (int(round(min(xs) - pad)), int(round(min(ys) - pad)),
                    int(round(max(xs) + pad)), int(round(max(ys) + pad)))
    x, y, w, h = det.bbox
    x0, y0 = x * fw, y * fh
    return (int(round(x0)), int(round(y0)),
            int(round(x0 + w * fw)), int(round(y0 + HEAD_BOX_FRACTION * h * fh)))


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
    boxes = blurrer.faces(image) + [head_region(p, (w, h)) for p in people]
    return blur_regions(image, boxes)
