from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from alerts import BuiltinFallAlert  # noqa: E402
from blur import FaceBlurrer  # noqa: E402
from evidence import EvidenceStore  # noqa: E402
from fall import FallEvent  # noqa: E402
from frames import Frame  # noqa: E402
from shared.schemas.detection import Detection  # noqa: E402

BOX = (0.25, 0.2, 0.25, 0.6)   # px x 160..320, y 72..288 on 640x360


def checker(h=360, w=640, cell=4):
    yy, xx = np.mgrid[0:h, 0:w]
    v = (((yy // cell) + (xx // cell)) % 2 * 255).astype(np.uint8)
    return np.dstack([v, v, v])


def det(track_id="t1", bbox=BOX, conf=0.87):
    return Detection(label="person", confidence=conf, bbox=bbox, camera="front", model="m",
                     detector_id="p", track_id=track_id)


def event(label="fallen_person", track_id="t1", bbox=BOX, at=10.0):
    return FallEvent(track_id=track_id, label=label, detection=det(track_id, bbox), at=at)


def make(tmp_path, uploader=None):
    published = []
    store = EvidenceStore(str(tmp_path), "http://cloud:8000", "rover-jetson",
                          uploader=uploader or (lambda *a, **k: "snap-1"))
    alert = BuiltinFallAlert("site-a", "rover-jetson", "front", store, published.append)
    return alert, published


def frame(ts=1_700_000_010.0, image=None):
    return Frame(image=checker() if image is None else image, camera="front", ts=ts)


def test_evidence_never_writes_unredacted(tmp_path):
    alert, _ = make(tmp_path)
    [inc] = alert.handle([event()], frame(), [det()], FaceBlurrer(None))
    saved = cv2.imread(str(next(Path(tmp_path).rglob("evidence.jpg"))))
    head = (slice(80, 120), slice(170, 310))   # inside the top quarter of the box
    before = checker()[head].astype(np.float32).var()
    assert saved[head].astype(np.float32).var() < 0.1 * before
    assert inc.evidence_snapshot_ids == ["snap-1"] and inc.evidence_pending is False


def test_upload_failure_still_publishes_incident(tmp_path):
    def boom(*a, **k):
        raise OSError("cloud unreachable")

    alert, published = make(tmp_path, uploader=boom)
    alert.handle([event()], frame(), [det()], FaceBlurrer(None))
    assert len(published) == 1
    inc = published[0]
    assert inc.evidence_snapshot_ids == []
    assert inc.evidence_pending is True
    assert (Path(tmp_path) / inc.incident_id / "evidence.jpg").exists()


def test_fallen_is_critical_lying_is_warning(tmp_path):
    alert, published = make(tmp_path)
    alert.handle([event("fallen_person", "t1")], frame(), [det("t1")], FaceBlurrer(None))
    far = (0.7, 0.5, 0.25, 0.2)
    alert.handle([event("person_lying", "t2", far)], frame(), [det("t2", far)], FaceBlurrer(None))
    assert [(i.label, i.severity) for i in published] == [("fallen_person", "critical"),
                                                         ("person_lying", "warning")]
    inc = published[0]
    assert inc.rule_id == "builtin.fall_alert"
    assert inc.incident_id.startswith("rover-jetson-") and len(inc.incident_id) == len("rover-jetson-") + 12
    assert inc.site_id == "site-a" and inc.robot_id == "rover-jetson" and inc.camera == "front"
    assert inc.state == "open"
    assert inc.message == "Fallen person detected — front camera (87%)"
    assert inc.opened_at.startswith("2023-11-14T22:13:30")
    assert inc.detections[0].track_id == "t1"


def test_retracked_same_person_is_suppressed(tmp_path):
    alert, published = make(tmp_path)
    alert.handle([event(track_id="t1", at=10.0)], frame(10.0), [det("t1")], FaceBlurrer(None))
    moved = (0.27, 0.22, 0.25, 0.6)   # IoU with BOX ~0.75
    alert.handle([event(track_id="t7", bbox=moved, at=40.0)], frame(40.0), [det("t7", moved)], FaceBlurrer(None))
    assert len(published) == 1


def test_cooldown_expires(tmp_path):
    alert, published = make(tmp_path)
    alert.handle([event(at=10.0)], frame(10.0), [det()], FaceBlurrer(None))
    alert.handle([event(at=311.0)], frame(311.0), [det()], FaceBlurrer(None))
    assert len(published) == 2


def test_other_label_is_not_suppressed(tmp_path):
    alert, published = make(tmp_path)
    alert.handle([event("fallen_person", at=10.0)], frame(10.0), [det()], FaceBlurrer(None))
    alert.handle([event("person_lying", at=20.0)], frame(20.0), [det()], FaceBlurrer(None))
    assert len(published) == 2
