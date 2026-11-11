import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from evidence import EvidenceStore, annotate, upload_jpeg  # noqa: E402
from shared.schemas.detection import Detection  # noqa: E402


def _det():
    return Detection(label="person", confidence=0.87, bbox=(0.25, 0.2, 0.25, 0.6), camera="front",
                     model="m", detector_id="p", track_id="t1")


def test_annotate_returns_a_copy_with_boxes():
    img = np.zeros((360, 640, 3), np.uint8)
    out = annotate(img, [_det()])
    assert out is not img and img.sum() == 0
    assert out.sum() > 0
    assert out[72, 160:320].any()   # the top edge of the box is drawn


def test_save_writes_jpeg_and_returns_snapshot_id(tmp_path):
    calls = []

    def uploader(url, robot_id, jpeg, camera, captured_at, api_key="", incident_id=""):
        calls.append((url, robot_id, jpeg[:2], camera, captured_at, api_key, incident_id))
        return "snap-1"

    store = EvidenceStore(str(tmp_path), "http://cloud:8000", "rover-jetson", uploader=uploader, api_key="k")
    sid, path = store.save("rover-jetson-abc123", np.zeros((36, 64, 3), np.uint8), "front", "2026-11-09T00:00:00Z")
    assert sid == "snap-1"
    assert path.endswith("evidence.jpg")
    assert (tmp_path / "rover-jetson-abc123" / "evidence.jpg").read_bytes()[:2] == b"\xff\xd8"
    # The incident id travels with the upload, so the backend can tie the two.
    assert calls == [("http://cloud:8000", "rover-jetson", b"\xff\xd8", "front", "2026-11-09T00:00:00Z", "k",
                      "rover-jetson-abc123")]


def test_save_survives_upload_failure(tmp_path):
    def boom(*a, **k):
        raise OSError("cloud unreachable")

    store = EvidenceStore(str(tmp_path), "http://cloud:8000", "r", uploader=boom)
    sid, path = store.save("r-1", np.zeros((36, 64, 3), np.uint8), "front", "t")
    assert sid is None
    assert (tmp_path / "r-1" / "evidence.jpg").exists()


def test_save_refuses_path_tricks(tmp_path):
    store = EvidenceStore(str(tmp_path), "http://c", "r", uploader=lambda *a, **k: "x")
    with pytest.raises(ValueError):
        store.save("../escape", np.zeros((8, 8, 3), np.uint8), "front", "t")


class _Recorder(BaseHTTPRequestHandler):
    seen = {}

    def do_POST(self):  # noqa: N802
        body = self.rfile.read(int(self.headers["Content-Length"]))
        _Recorder.seen = {"path": self.path, "ctype": self.headers["Content-Type"],
                          "auth": self.headers.get("Authorization"), "body": body}
        out = json.dumps({"snapshot_id": "x"}).encode()
        self.send_response(201)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(out)))
        self.end_headers()
        self.wfile.write(out)

    def log_message(self, *a):
        pass


def test_upload_jpeg_multipart_fields():
    srv = HTTPServer(("127.0.0.1", 0), _Recorder)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        url = f"http://127.0.0.1:{srv.server_address[1]}"
        sid = upload_jpeg(url, "rover-jetson", b"\xff\xd8JPEG\xff\xd9", "front", "2026-11-09T00:00:00Z",
                          api_key="secret", incident_id="rover-jetson-abc123")
    finally:
        srv.shutdown()
    assert sid == "x"
    seen = _Recorder.seen
    assert seen["path"] == "/robots/rover-jetson/snapshots"
    assert seen["ctype"].startswith("multipart/form-data; boundary=")
    assert seen["auth"] == "Bearer secret"
    body = seen["body"]
    assert b'name="camera"\r\n\r\nfront\r\n' in body
    assert b'name="captured_at"\r\n\r\n2026-11-09T00:00:00Z\r\n' in body
    assert b'name="incident_id"\r\n\r\nrover-jetson-abc123\r\n' in body
    assert b'name="file"; filename="evidence.jpg"\r\nContent-Type: image/jpeg\r\n\r\n\xff\xd8JPEG\xff\xd9' in body


def test_upload_without_an_incident_sends_no_incident_field():
    srv = HTTPServer(("127.0.0.1", 0), _Recorder)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        upload_jpeg(f"http://127.0.0.1:{srv.server_address[1]}", "r", b"\xff\xd8x\xff\xd9", "front", "t")
    finally:
        srv.shutdown()
    assert b'name="incident_id"' not in _Recorder.seen["body"]


def test_retried_upload_carries_the_incident_id(tmp_path):
    ids = []

    def flaky(*a, incident_id="", **k):
        ids.append(incident_id)
        if len(ids) == 1:
            raise OSError("cloud away")
        return "snap-2"

    store = EvidenceStore(str(tmp_path), "http://c", "r", uploader=flaky, upload_wait_s=2.0)
    store.save("r-abc", np.zeros((8, 8, 3), np.uint8), "front", "2026-11-09T00:00:00Z")
    assert store.retry_pending() == 1
    assert ids == ["r-abc", "r-abc"]


def _incident(incident_id, pending=True):
    from shared.schemas.detection import Incident
    return Incident(incident_id=incident_id, robot_id="r", site_id="s", rule_id="builtin.fall_alert",
                    label="fallen_person", severity="critical", opened_at="2026-11-09T00:00:00+00:00",
                    camera="front", detections=[_det()], evidence_pending=pending, message="m")


def test_an_incident_is_uploaded_once_however_it_is_reached(tmp_path):
    calls = []
    store = EvidenceStore(str(tmp_path), "http://c", "r",
                          uploader=lambda *a, **k: calls.append(k["incident_id"]) or "snap-3")
    store.save("r-abc", np.zeros((8, 8, 3), np.uint8), "front", "t")
    store.retry_pending()
    assert store.complete(_incident("r-abc")).evidence_snapshot_ids == ["snap-3"]
    assert calls == ["r-abc"]


def test_complete_attaches_evidence_uploaded_since(tmp_path):
    outcomes = [OSError("away"), "snap-late"]

    def uploader(*a, **k):
        out = outcomes.pop(0)
        if isinstance(out, Exception):
            raise out
        return out

    store = EvidenceStore(str(tmp_path), "http://c", "r", uploader=uploader, upload_wait_s=2.0)
    store.save("r-x1", np.zeros((8, 8, 3), np.uint8), "front", "2026-11-09T00:00:00+00:00")
    done = store.complete(_incident("r-x1"))
    assert done.evidence_snapshot_ids == ["snap-late"] and done.evidence_pending is False


def test_complete_uploads_the_spooled_copy_when_the_folder_was_pruned(tmp_path):
    seen = []
    store = EvidenceStore(str(tmp_path), "http://c", "r",
                          uploader=lambda url, rid, jpeg, *a, **k: seen.append((jpeg, k["incident_id"])) or "s9")
    done = store.complete(_incident("r-gone"), spooled_jpeg=b"\xff\xd8spooled\xff\xd9")
    assert done.evidence_snapshot_ids == ["s9"]
    assert seen == [(b"\xff\xd8spooled\xff\xd9", "r-gone")]


def test_complete_leaves_an_incident_with_evidence_alone(tmp_path):
    store = EvidenceStore(str(tmp_path), "http://c", "r", uploader=lambda *a, **k: "never")
    inc = _incident("r-done", pending=False).model_copy(update={"evidence_snapshot_ids": ["s1"]})
    assert store.complete(inc) is inc


def test_complete_with_no_image_anywhere_stays_pending(tmp_path):
    store = EvidenceStore(str(tmp_path), "http://c", "r", uploader=lambda *a, **k: "never")
    assert store.complete(_incident("r-none")).evidence_pending is True


def test_alert_upload_carries_the_incident_id_and_the_incident_names_the_evidence(tmp_path):
    from alerts import BuiltinFallAlert
    from blur import FaceBlurrer
    from fall import FallEvent
    from frames import Frame

    uploads, published = [], []
    store = EvidenceStore(str(tmp_path), "http://c", "rover-jetson",
                          uploader=lambda *a, **k: uploads.append(k["incident_id"]) or "snap-7")
    alert = BuiltinFallAlert("site-a", "rover-jetson", "front", store, published.append)
    ev = FallEvent(track_id="t1", label="fallen_person", detection=_det(), at=10.0)
    alert.handle([ev], Frame(image=np.zeros((360, 640, 3), np.uint8), camera="front", ts=1_700_000_010.0),
                 [_det()], FaceBlurrer(None))
    [inc] = published
    assert uploads == [inc.incident_id]                  # the evidence names its incident
    assert inc.evidence_snapshot_ids == ["snap-7"]       # the incident names its evidence


def test_alert_spools_the_incident_with_its_image_before_publishing(tmp_path):
    from alerts import BuiltinFallAlert
    from blur import FaceBlurrer
    from fall import FallEvent
    from frames import Frame
    from spool import IncidentSpool

    spool = IncidentSpool(str(tmp_path / "spool"))
    seen_at_publish = []
    store = EvidenceStore(str(tmp_path / "ev"), "http://c", "rover-jetson", uploader=lambda *a, **k: "s")
    alert = BuiltinFallAlert("site-a", "rover-jetson", "front", store,
                             lambda inc: seen_at_publish.append([e.incident_id for e in spool.pending()]),
                             spool=spool)
    ev = FallEvent(track_id="t1", label="fallen_person", detection=_det(), at=10.0)
    [inc] = alert.handle([ev], Frame(image=np.zeros((36, 64, 3), np.uint8), camera="front", ts=1.0),
                         [_det()], FaceBlurrer(None))
    assert seen_at_publish == [[inc.incident_id]]        # on disk before the publish was attempted
    [entry] = spool.pending()
    assert spool.image(entry)[:2] == b"\xff\xd8"
