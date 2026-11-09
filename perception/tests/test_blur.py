from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")

from blur import FaceBlurrer, blur_regions, head_regions, redact  # noqa: E402
from shared.schemas.detection import Detection  # noqa: E402

MODELS = Path(__file__).resolve().parents[1] / "models"


def checker(h=360, w=640, cell=4):
    yy, xx = np.mgrid[0:h, 0:w]
    v = (((yy // cell) + (xx // cell)) % 2 * 255).astype(np.uint8)
    return np.dstack([v, v, v])


def person(bbox, keypoints=None):
    return Detection(label="person", confidence=0.9, bbox=bbox, camera="front", model="m",
                     detector_id="p", keypoints=keypoints)


def var(img, box):
    x0, y0, x1, y1 = box
    return float(img[y0:y1, x0:x1].astype(np.float32).var())


def test_blur_regions_returns_copy():
    img = checker()
    before = img.copy()
    out = blur_regions(img, [(100, 100, 200, 200)])
    assert out is not img
    np.testing.assert_array_equal(img, before)


def test_blurred_region_loses_detail():
    img = checker()
    out = blur_regions(img, [(100, 100, 200, 200)])
    assert var(out, (100, 100, 200, 200)) < 0.1 * var(img, (100, 100, 200, 200))
    # Well outside the box (beyond its 20% padding) nothing changed.
    np.testing.assert_array_equal(out[300:, 400:], img[300:, 400:])


def test_blur_clips_boxes_at_the_edge():
    img = checker()
    out = blur_regions(img, [(-50, -50, 30, 30), (620, 340, 700, 400)])
    assert out.shape == img.shape
    assert var(out, (0, 0, 30, 30)) < 0.1 * var(img, (0, 0, 30, 30))


def test_person_without_detected_face_gets_head_blurred():
    # Review Focus 2: no face model, no keypoints -> the head is still blurred.
    img = checker()
    p = person((0.25, 0.2, 0.25, 0.6))   # px: x 160..320, y 72..288
    out = redact(img, [p], FaceBlurrer(None))
    head = (160, 72, 320, 72 + int(0.25 * 216))
    assert var(out, head) < 0.1 * var(img, head)
    legs = (170, 240, 310, 285)
    np.testing.assert_array_equal(out[legs[1]:legs[3], legs[0]:legs[2]], img[legs[1]:legs[3], legs[0]:legs[2]])


def test_head_region_from_keypoints():
    kp = [(0.0, 0.0, 0.0)] * 17
    kp[0] = (300 / 640, 100 / 360, 0.9)   # nose
    kp[1] = (310 / 640, 92 / 360, 0.9)    # left eye
    kp[2] = (290 / 640, 92 / 360, 0.9)    # right eye
    det = person((0.4, 0.2, 0.2, 0.7), keypoints=kp)
    kp_box = head_regions(det, (640, 360))[-1]   # the keypoint box comes last
    x0, y0, x1, y1 = kp_box
    assert x0 < 290 and x1 > 310 and y0 < 92 and y1 > 100
    # Square, and at least half the 128 px person width.
    assert x1 - x0 == y1 - y0 >= 64


def test_head_region_ignores_low_confidence_keypoints():
    kp = [(0.5, 0.5, 0.1)] * 17   # everything below 0.2
    det = person((0.25, 0.2, 0.25, 0.6), keypoints=kp)
    assert head_regions(det, (640, 360)) == [(160, 72, 320, 126)]


def test_missing_model_yields_no_faces_without_raising(tmp_path):
    assert FaceBlurrer(str(tmp_path / "nope.onnx")).faces(checker()) == []
    assert FaceBlurrer(None).faces(checker()) == []


def test_redact_with_no_people_and_no_faces_is_an_unchanged_copy():
    img = checker()
    out = redact(img, [], FaceBlurrer(None))
    assert out is not img
    np.testing.assert_array_equal(out, img)


@pytest.mark.skipif(not (MODELS / "face_detection_yunet_2023mar.onnx").exists(),
                    reason="YuNet model not exported")
def test_real_yunet_loads_and_runs():
    fb = FaceBlurrer(str(MODELS / "face_detection_yunet_2023mar.onnx"))
    assert fb.faces(checker()) == []   # no faces in a checkerboard, and no exception
