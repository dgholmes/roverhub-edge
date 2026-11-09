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

    def uploader(url, robot_id, jpeg, camera, captured_at, api_key=""):
        calls.append((url, robot_id, jpeg[:2], camera, captured_at, api_key))
        return "snap-1"

    store = EvidenceStore(str(tmp_path), "http://cloud:8000", "rover-jetson", uploader=uploader, api_key="k")
    sid, path = store.save("rover-jetson-abc123", np.zeros((36, 64, 3), np.uint8), "front", "2026-11-09T00:00:00Z")
    assert sid == "snap-1"
    assert path.endswith("evidence.jpg")
    assert (tmp_path / "rover-jetson-abc123" / "evidence.jpg").read_bytes()[:2] == b"\xff\xd8"
    assert calls == [("http://cloud:8000", "rover-jetson", b"\xff\xd8", "front", "2026-11-09T00:00:00Z", "k")]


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
                          api_key="secret")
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
    assert b'name="file"; filename="evidence.jpg"\r\nContent-Type: image/jpeg\r\n\r\n\xff\xd8JPEG\xff\xd9' in body
