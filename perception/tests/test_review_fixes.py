"""Regression tests for the whole-branch review (2026-11-09): C1 and I1-I8.

Each test reproduces a finding; see the SDD ledger's "Final: fixed" lines.
"""
import threading
import time
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from alerts import BuiltinFallAlert  # noqa: E402
from blur import FaceBlurrer, head_regions, redact  # noqa: E402
from detectors.person import PersonDetector  # noqa: E402
from evidence import EvidenceStore  # noqa: E402
from fall import FallClassifier, FallEvent, classify_posture  # noqa: E402
from frames import Frame, build_gst_pipeline  # noqa: E402
from runtime import select_providers  # noqa: E402
from shared.schemas.detection import Detection  # noqa: E402
from tests.test_fall import ASPECT, DOWN, UP, kps, run, steps  # noqa: E402

BOX = (0.25, 0.2, 0.25, 0.6)


def checker(h=360, w=640, cell=4):
    yy, xx = np.mgrid[0:h, 0:w]
    v = (((yy // cell) + (xx // cell)) % 2 * 255).astype(np.uint8)
    return np.dstack([v, v, v])


def var(img, box):
    x0, y0, x1, y1 = box
    return float(img[y0:y1, x0:x1].astype(np.float32).var())


def person(bbox, keypoints=None, conf=0.9, track_id=None):
    return Detection(label="person", confidence=conf, bbox=bbox, camera="front", model="m",
                     detector_id="p", keypoints=keypoints, track_id=track_id)


# --- C1: head blurring must not fail open ------------------------------------

def test_one_head_keypoint_still_gives_a_face_sized_box():
    kp = [(0.0, 0.0, 0.0)] * 17
    kp[3] = (960 / 1280, 324 / 720, 0.9)                     # one ear only
    det = person((0.70, 0.40, 0.10, 0.50), keypoints=kp)     # 128 px wide person
    sizes = [(x1 - x0, y1 - y0) for x0, y0, x1, y1 in head_regions(det, (1280, 720))]
    assert any(w >= 64 and h >= 64 for w, h in sizes)        # >= half the person width


def test_close_keypoints_cover_the_whole_face():
    kp = [(0.0, 0.0, 0.0)] * 17
    kp[0] = (300 / 640, 100 / 360, 0.9)
    kp[1] = (310 / 640, 92 / 360, 0.9)
    kp[2] = (290 / 640, 92 / 360, 0.9)
    det = person((0.4, 0.2, 0.2, 0.7), keypoints=kp)         # 128 px wide in 640x360
    boxes = head_regions(det, (640, 360))
    # chin ~25 px below the nose, forehead ~20 px above the eyes
    assert any(x0 <= 290 and x1 >= 310 and y0 <= 72 and y1 >= 125 for x0, y0, x1, y1 in boxes)


def test_lying_person_without_keypoints_has_both_ends_blurred():
    img = checker()
    p = person((0.2, 0.4, 0.5, 0.3))   # px x 128..448, y 144..252: wide, so lying
    out = redact(img, [p], FaceBlurrer(None))
    for box in ((130, 150, 200, 245), (380, 150, 445, 245)):
        assert var(out, box) < 0.1 * var(img, box)


def test_keypoint_box_is_unioned_with_the_fallback():
    # Keypoints can be confidently wrong; the box-based fallback is always blurred too.
    kp = [(0.0, 0.0, 0.0)] * 17
    kp[0] = (0.5, 0.9, 0.9)   # a "nose" far below the head
    det = person(BOX, keypoints=kp)
    assert (160, 72, 320, 126) in head_regions(det, (640, 360))


# --- I2: bending over is not a fall; gaps restart the clock -------------------

def _legs(pts, offsets):
    hip_x, hip_y = pts[11][0], pts[11][1]
    for i, (dx, dy) in offsets.items():
        pts[i] = (hip_x + dx, hip_y + dy, 0.9)
    return pts


def test_bent_over_at_the_waist_is_upright():
    pts = _legs(kps(5), {13: (0, 0.15), 14: (0, 0.15), 15: (0, 0.3), 16: (0, 0.3)})
    assert classify_posture(pts, (0.4, 0.2, 0.2, 0.55), ASPECT) == "upright"


def test_lying_with_legs_level_is_down():
    pts = _legs(kps(5), {13: (0.05, 0.01), 14: (0.05, 0.01), 15: (0.1, 0.01), 16: (0.1, 0.01)})
    assert classify_posture(pts, (0.3, 0.5, 0.3, 0.1), ASPECT) == "down"


def test_unseen_gap_restarts_the_down_clock():
    fc = FallClassifier()
    events = run(fc, steps(0.0, 1.0, UP) + steps(1.1, 1.5, DOWN))
    # Not seen from 1.5 to 2.6 (missed detections), then two down frames: the
    # clock restarts at 2.6, so 3.6 is only 1 s of observed "down".
    events += run(fc, [(2.6, DOWN), (3.6, DOWN)])
    assert events == []


# --- I1, I3, I4, I8: the alert -----------------------------------------------

def _event(label="fallen_person", track_id="t1", bbox=BOX, at=10.0):
    return FallEvent(track_id=track_id, label=label, detection=person(bbox, track_id=track_id), at=at)


def _frame(ts=1_700_000_010.0):
    return Frame(image=checker(), camera="front", ts=ts)


def _alert(tmp_path, **store_kw):
    published = []
    store = EvidenceStore(str(tmp_path), "http://cloud:8000", "rover-jetson",
                          uploader=store_kw.pop("uploader", lambda *a, **k: "snap-1"), **store_kw)
    return BuiltinFallAlert("site-a", "rover-jetson", "front", store, published.append), published


def test_lying_after_fallen_for_the_same_person_is_suppressed(tmp_path):
    alert, published = _alert(tmp_path)
    alert.handle([_event("fallen_person", "t1", at=10.0)], _frame(10.0), [person(BOX)], FaceBlurrer(None))
    alert.handle([_event("person_lying", "t9", at=30.0)], _frame(30.0), [person(BOX)], FaceBlurrer(None))
    assert [i.label for i in published] == ["fallen_person"]


def test_nearby_but_not_overlapping_after_robot_motion_is_suppressed(tmp_path):
    alert, published = _alert(tmp_path)
    alert.handle([_event(at=10.0)], _frame(10.0), [person(BOX)], FaceBlurrer(None))
    shifted = (0.52, 0.2, 0.25, 0.6)   # moved right by just over one box width
    alert.handle([_event(track_id="t5", bbox=shifted, at=20.0)], _frame(20.0), [person(shifted)], FaceBlurrer(None))
    assert len(published) == 1


def test_far_away_person_is_a_separate_incident(tmp_path):
    alert, published = _alert(tmp_path)
    alert.handle([_event(at=10.0)], _frame(10.0), [person(BOX)], FaceBlurrer(None))
    far = (0.8, 0.7, 0.15, 0.25)
    alert.handle([_event(track_id="t5", bbox=far, at=20.0)], _frame(20.0), [person(far)], FaceBlurrer(None))
    assert len(published) == 2


def test_failed_local_save_still_publishes_and_does_not_silence(tmp_path):
    published = []

    class BrokenStore:
        def save(self, *a, **k):
            raise OSError("disk full")

    alert = BuiltinFallAlert("site-a", "rover-jetson", "front", BrokenStore(), published.append)
    alert.handle([_event(at=10.0)], _frame(10.0), [person(BOX)], FaceBlurrer(None))
    assert len(published) == 1
    assert published[0].evidence_pending is True and published[0].evidence_snapshot_ids == []


def test_slow_upload_does_not_hold_the_incident(tmp_path):
    release = threading.Event()

    def slow(*a, **k):
        release.wait(5)
        return "late"

    alert, published = _alert(tmp_path, uploader=slow, upload_wait_s=0.2)
    t0 = time.monotonic()
    alert.handle([_event()], _frame(), [person(BOX)], FaceBlurrer(None))
    elapsed = time.monotonic() - t0
    release.set()
    assert elapsed < 1.0
    assert published[0].evidence_pending is True


def test_low_confidence_bystander_is_blurred_in_evidence(tmp_path):
    alert, _ = _alert(tmp_path)
    bystander = person((0.7, 0.2, 0.15, 0.6), conf=0.3)   # px x 448..544, y 72..288
    alert.handle([_event()], _frame(), [person(BOX), bystander], FaceBlurrer(None))
    saved = cv2.imread(str(next(Path(tmp_path).rglob("evidence.jpg"))))
    head = (slice(80, 120), slice(455, 535))
    assert saved[head].astype(np.float32).var() < 0.1 * checker()[head].astype(np.float32).var()


def test_pipeline_hands_low_confidence_people_to_redaction():
    # The I8 bug lived here: only tracked (>= 0.5) people reached redact().
    from pipeline import Pipeline
    from tests.test_pipeline import Clock, FakePose, FakePublisher, FakeSource, cfg

    clock = Clock(1000.0)
    sure = person((0.4, 0.3, 0.05, 0.4), conf=0.9)
    unsure = person((0.8, 0.3, 0.05, 0.4), conf=0.3)

    class Detector:
        threshold = 0.5

        def detect(self, frame):
            return [sure]

        def detect_all(self, frame):
            return [sure, unsure]

    class AlwaysFires:
        def update(self, tracks, now):
            return [FallEvent(tracks[0].track_id, "fallen_person", tracks[0].detection, now)] if tracks else []

        def reset(self):
            pass

    handed = []

    class Alert:
        def handle(self, events, frame, people, blurrer):
            handed.append([round(p.confidence, 1) for p in people])
            return []

    from tracking import IouTracker
    p = Pipeline(cfg(), FakeSource(clock), Detector(), FakePose(), IouTracker(), AlwaysFires(), Alert(),
                 blurrer=None, publisher=FakePublisher(), clock=clock)
    p.step()
    assert handed and 0.3 in handed[0]


def test_detect_all_includes_low_confidence_for_redaction():
    def logit(p):
        return float(np.log(p / (1 - p)))

    class Model:
        input_name, name = "pixel_values", "m"

        def run(self, feeds):
            logits = np.full((1, 2, 80), -10.0, np.float32)
            logits[0, 0, 0], logits[0, 1, 0] = logit(0.9), logit(0.3)
            boxes = np.array([[[0.3, 0.5, 0.1, 0.4], [0.7, 0.5, 0.1, 0.4]]], np.float32)
            return {"logits": logits, "pred_boxes": boxes}

    det = PersonDetector(Model(), "p", threshold=0.5, redact_threshold=0.2)
    f = Frame(image=np.zeros((360, 640, 3), np.uint8), camera="front", ts=1.0)
    assert [round(d.confidence, 1) for d in det.detect_all(f)] == [0.9, 0.3]
    assert [round(d.confidence, 1) for d in det.detect(f)] == [0.9]


# --- I6, I7: the Jetson's camera and engine settings -------------------------

def test_gst_pipeline_times_out_a_silent_stream():
    p = build_gst_pipeline("rtsp://127.0.0.1:8554/front", hw_decode=True)
    assert "protocols=tcp" in p and "tcp-timeout=3000000" in p


def test_trt_profile_is_passed_for_dynamic_batch(tmp_path):
    got = select_providers(["TensorrtExecutionProvider", "CPUExecutionProvider"], str(tmp_path),
                           trt_profile=("pixel_values", (1, 3, 256, 192), (2, 3, 256, 192), (4, 3, 256, 192)))
    opts = got[0][1]
    assert opts["trt_profile_min_shapes"] == "pixel_values:1x3x256x192"
    assert opts["trt_profile_opt_shapes"] == "pixel_values:2x3x256x192"
    assert opts["trt_profile_max_shapes"] == "pixel_values:4x3x256x192"
