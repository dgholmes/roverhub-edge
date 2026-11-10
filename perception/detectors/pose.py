"""Top-down pose: ViTPose+-S on each person crop, batched into one call.

Pre/post-processing per docs/perception/phase0-jetson-budget.md section 1.2:
centre on the box, widen the short side to 192:256, pad x1.25, affine-warp to
192x256, RGB, /255, ImageNet mean/std, NCHW. Heatmaps are [N,17,64,48], a
quarter of the crop; each keypoint is the argmax refined a quarter pixel toward
the higher neighbour (the classic SimpleBaseline refinement; the HF processor's
DARK refinement is sub-pixel finer and not needed for torso angles).
"""
from __future__ import annotations

from typing import List, Optional, Tuple

import numpy as np

from frames import Frame
from shared.schemas.detection import Detection

CROP_H, CROP_W = 256, 192
PADDING = 1.25
_MEAN = np.array([0.485, 0.456, 0.406], np.float32)
_STD = np.array([0.229, 0.224, 0.225], np.float32)


def crop_for_pose(image: np.ndarray, bbox_px: Tuple[float, float, float, float],
                  out_hw: Tuple[int, int] = (CROP_H, CROP_W),
                  padding: float = PADDING) -> Tuple[np.ndarray, np.ndarray]:
    """The person crop and its 2x3 affine mapping crop pixels -> image pixels."""
    import cv2

    out_h, out_w = out_hw
    x, y, w, h = bbox_px
    cx, cy = x + w / 2.0, y + h / 2.0
    aspect = out_w / out_h
    if w > h * aspect:
        h = w / aspect
    else:
        w = h * aspect
    w, h = w * padding, h * padding
    sx, sy = w / out_w, h / out_h
    # The box centre sits at crop pixel ((W-1)/2, (H-1)/2), the pixel-centre
    # convention the HF processor uses (measured: this halves the difference
    # from its crop versus centring at W/2).
    m = np.array([[sx, 0.0, cx - sx * (out_w - 1) / 2.0],
                  [0.0, sy, cy - sy * (out_h - 1) / 2.0]], np.float64)
    crop = cv2.warpAffine(image, m, (out_w, out_h),
                          flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0))
    return crop, m


def heatmaps_to_keypoints(heatmaps: np.ndarray) -> np.ndarray:
    """[17,H,W] -> [17,3]: (x, y) in heatmap pixels, confidence = peak value."""
    k, h, w = heatmaps.shape
    flat = heatmaps.reshape(k, -1)
    idx = flat.argmax(axis=1)
    out = np.zeros((k, 3), np.float32)
    for j in range(k):
        py, px = divmod(int(idx[j]), w)
        hm = heatmaps[j]
        fx, fy = float(px), float(py)
        if 0 < px < w - 1:
            fx += 0.25 * float(np.sign(hm[py, px + 1] - hm[py, px - 1]))
        if 0 < py < h - 1:
            fy += 0.25 * float(np.sign(hm[py + 1, px] - hm[py - 1, px]))
        out[j] = (fx, fy, float(flat[j, idx[j]]))
    return out


def _normalise(crop_bgr: np.ndarray) -> np.ndarray:
    rgb = crop_bgr[:, :, ::-1].astype(np.float32) / 255.0
    return ((rgb - _MEAN) / _STD).transpose(2, 0, 1)


class PoseEstimator:
    def __init__(self, model, max_people: int = 4) -> None:
        self.model = model
        self.max_people = max_people

    def estimate(self, frame: Frame, people: List[Detection]) -> List[Detection]:
        if not people:
            return []
        fh, fw = frame.image.shape[:2]
        boxes_px = [(d.bbox[0] * fw, d.bbox[1] * fh, d.bbox[2] * fw, d.bbox[3] * fh) for d in people]
        # The largest boxes are the nearest people, and the ones whose pose is
        # readable; the engine's batch profile tops out at 4.
        order = sorted(range(len(people)), key=lambda i: boxes_px[i][2] * boxes_px[i][3], reverse=True)
        chosen = order[: self.max_people]

        crops, affines = [], []
        for i in chosen:
            crop, m = crop_for_pose(frame.image, boxes_px[i])
            crops.append(_normalise(crop))
            affines.append(m)
        heatmaps = self.model.run({self.model.input_name: np.stack(crops).astype(np.float32)})["heatmaps"]

        keypoints: List[Optional[List[Tuple[float, float, float]]]] = [None] * len(people)
        for n, i in enumerate(chosen):
            hm = heatmaps[n]
            kp = heatmaps_to_keypoints(hm)
            scale_x, scale_y = CROP_W / hm.shape[2], CROP_H / hm.shape[1]
            m = affines[n]
            pts = []
            for x, y, conf in kp:
                u, v = x * scale_x, y * scale_y
                ix = m[0, 0] * u + m[0, 1] * v + m[0, 2]
                iy = m[1, 0] * u + m[1, 1] * v + m[1, 2]
                pts.append((float(ix / fw), float(iy / fh), float(conf)))
            keypoints[i] = pts

        return [d if kp is None else d.model_copy(update={"keypoints": kp})
                for d, kp in zip(people, keypoints, strict=True)]
