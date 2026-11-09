from datetime import datetime

import numpy as np
import pytest

from detectors.person import PersonDetector, decode_detr, preprocess_detr
from frames import Frame


class FakeModel:
    """Stands in for OnnxModel: records feeds, returns canned outputs."""

    input_name = "pixel_values"
    provider = "CPUExecutionProvider"

    def __init__(self, outputs):
        self.outputs = outputs
        self.feeds = []

    def run(self, feeds):
        self.feeds.append(feeds)
        return self.outputs


def _logit(p):
    return float(np.log(p / (1 - p)))


def test_preprocess_stretches_rgb_unit_range_nchw():
    # Phase 0 (phase0-jetson-budget.md 1.1): plain 640x640 stretch, RGB, /255, no mean/std.
    img = np.zeros((360, 640, 3), np.uint8)
    img[..., 0] = 255  # blue in BGR
    x = preprocess_detr(img, 640)
    assert x.shape == (1, 3, 640, 640)
    assert x.dtype == np.float32
    assert x[0, 2].min() == pytest.approx(1.0)   # blue lands in channel 2 (RGB)
    assert x[0, 0].max() == pytest.approx(0.0)


def test_decode_detr_thresholds_and_sorts():
    logits = np.full((1, 3, 80), -10.0, np.float32)
    logits[0, :, 0] = [3.0, -3.0, 1.0]
    boxes = np.array([[[0.5, 0.5, 0.2, 0.2], [0.1, 0.1, 0.1, 0.1], [0.3, 0.3, 0.2, 0.4]]], np.float32)
    got = decode_detr(logits, boxes, threshold=0.5, class_id=0)
    assert len(got) == 2
    assert got[0][0] == pytest.approx(0.9526, abs=1e-4)
    assert got[0][1] == pytest.approx((0.4, 0.4, 0.2, 0.2))
    assert got[1][0] == pytest.approx(0.7311, abs=1e-4)
    assert got[1][1] == pytest.approx((0.2, 0.1, 0.2, 0.4))


def test_decode_detr_ignores_other_classes():
    logits = np.full((1, 2, 80), -10.0, np.float32)
    logits[0, 0, 2] = 5.0  # a car
    boxes = np.full((1, 2, 4), 0.5, np.float32)
    assert decode_detr(logits, boxes, threshold=0.5, class_id=0) == []


def test_person_bbox_maps_back_to_frame():
    # A stretch resize scales x and y independently, so a box normalised to the
    # 640x640 input is the same box normalised to the original frame.
    logits = np.full((1, 300, 80), -10.0, np.float32)
    logits[0, 0, 0] = _logit(0.9)
    boxes = np.zeros((1, 300, 4), np.float32)
    boxes[0, 0] = [0.5, 0.5, 0.25, 0.25]
    model = FakeModel({"logits": logits, "pred_boxes": boxes})
    det = PersonDetector(model, detector_id="person-dfine-s", threshold=0.5)
    frame = Frame(image=np.zeros((360, 640, 3), np.uint8), camera="front", ts=1_700_000_000.0)

    out = det.detect(frame)

    assert len(out) == 1
    d = out[0]
    assert d.bbox == pytest.approx((0.375, 0.375, 0.25, 0.25), abs=1e-3)
    assert d.label == "person"
    assert d.confidence == pytest.approx(0.9, abs=1e-4)
    assert d.detector_id == "person-dfine-s"
    assert d.camera == "front"
    assert datetime.fromisoformat(d.frame_ts).timestamp() == pytest.approx(frame.ts)
    assert model.feeds[0]["pixel_values"].shape == (1, 3, 640, 640)


def test_person_bbox_is_clipped_to_frame():
    logits = np.full((1, 1, 80), -10.0, np.float32)
    logits[0, 0, 0] = 4.0
    boxes = np.array([[[0.95, 0.5, 0.3, 0.2]]], np.float32)  # spills past the right edge
    det = PersonDetector(FakeModel({"logits": logits, "pred_boxes": boxes}), detector_id="p")
    d = det.detect(Frame(image=np.zeros((360, 640, 3), np.uint8), camera="front", ts=1.0))[0]
    x, y, w, h = d.bbox
    assert x + w <= 1.0 + 1e-6
    assert x == pytest.approx(0.8)
