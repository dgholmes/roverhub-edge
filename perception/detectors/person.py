"""Person detector: D-FINE-S (or RT-DETR-R18, same contract) via OnnxModel.

Pre/post-processing follows docs/perception/phase0-jetson-budget.md section
1.1, which was read off the models' own HF image processors:
  input  -- RGB, plain stretch to 640x640 (aspect NOT preserved, no padding),
            /255, no mean/std, NCHW float32;
  output -- logits [1,Q,80] scored with sigmoid (focal loss, no background
            class), pred_boxes [1,Q,4] as normalised (cx, cy, w, h).
Because the resize is a stretch, a box normalised to the 640x640 input is
already normalised to the original frame.
"""
from __future__ import annotations

import logging
from datetime import datetime, timezone
from typing import List, Tuple

import numpy as np

from frames import Frame
from shared.schemas.detection import Detection

log = logging.getLogger(__name__)

COCO_PERSON = 0
INPUT_SIZE = 640

Box = Tuple[float, float, float, float]


def preprocess_detr(image_bgr: np.ndarray, size: int = INPUT_SIZE) -> np.ndarray:
    import cv2

    resized = cv2.resize(image_bgr, (size, size), interpolation=cv2.INTER_LINEAR)
    rgb = resized[:, :, ::-1].astype(np.float32) / 255.0
    return np.ascontiguousarray(rgb.transpose(2, 0, 1)[None])


def decode_detr(logits: np.ndarray, boxes: np.ndarray, threshold: float,
                class_id: int) -> List[Tuple[float, Box]]:
    """(score, (x, y, w, h)) for `class_id` above `threshold`, best first.

    Boxes stay normalised to the model input; (cx, cy, w, h) becomes top-left
    (x, y, w, h), the Detection.bbox convention.
    """
    scores = 1.0 / (1.0 + np.exp(-logits[0, :, class_id].astype(np.float64)))
    keep = np.nonzero(scores >= threshold)[0]
    out: List[Tuple[float, Box]] = []
    for q in keep[np.argsort(-scores[keep], kind="stable")]:
        cx, cy, w, h = (float(v) for v in boxes[0, q])
        out.append((float(scores[q]), (cx - w / 2, cy - h / 2, w, h)))
    return out


def _clip(box: Box) -> Box:
    x, y, w, h = box
    x0, y0 = min(max(x, 0.0), 1.0), min(max(y, 0.0), 1.0)
    x1, y1 = min(max(x + w, 0.0), 1.0), min(max(y + h, 0.0), 1.0)
    return (x0, y0, x1 - x0, y1 - y0)


def iso_ts(ts: float) -> str:
    return datetime.fromtimestamp(ts, tz=timezone.utc).isoformat()


class PersonDetector:
    def __init__(self, model, detector_id: str, threshold: float = 0.5,
                 redact_threshold: float = 0.2, gpu_preprocess=None) -> None:
        self.model = model
        self.detector_id = detector_id
        self.threshold = threshold
        # Lower than `threshold`: a half-seen bystander too uncertain to track
        # is still certain enough to blur (review I8).
        self.redact_threshold = min(redact_threshold, threshold)
        self.model_name = getattr(model, "name", detector_id)
        # gpu_preprocess.GpuDetrPreprocessor, or None for preprocess_detr on
        # the CPU. It is dropped for good on its first failure: the CPU path
        # gives the same input, so perception carries on rather than failing
        # every frame.
        self.gpu_preprocess = gpu_preprocess

    def detect(self, frame: Frame) -> List[Detection]:
        """People confident enough to track and alert on."""
        return [d for d in self.detect_all(frame) if d.confidence >= self.threshold]

    def _infer(self, image: np.ndarray) -> dict:
        if self.gpu_preprocess is not None:
            try:
                return self.model.run_device(self.gpu_preprocess(image))
            except Exception:
                log.exception("GPU preprocessing failed; preprocessing on the CPU from now on")
                self.gpu_preprocess = None
        return self.model.run({self.model.input_name: preprocess_detr(image)})

    def detect_all(self, frame: Frame) -> List[Detection]:
        """Every person at or above redact_threshold, best first: the list
        evidence redaction must cover."""
        outs = self._infer(frame.image)
        found = decode_detr(outs["logits"], outs["pred_boxes"], self.redact_threshold, COCO_PERSON)
        ts = iso_ts(frame.ts)
        dets = []
        for score, box in found:
            box = _clip(box)
            if box[2] <= 0 or box[3] <= 0:
                continue
            dets.append(Detection(
                label="person", confidence=min(score, 1.0), bbox=box, camera=frame.camera,
                model=self.model_name, detector_id=self.detector_id, frame_ts=ts,
            ))
        return dets
