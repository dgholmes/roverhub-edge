"""A stand-in for roverhub-backend's map endpoints (and the survey replay's
PUTs), on a real HTTP port.

It does what the real survey job does to the frames, and no more: fits the
uploaded cloud's floor plane, LEVELS it with the same rotation (recorded in
survey.json as maps/survey.py records it), rotates the track with it, and
stores a grid whose origin and size come from the levelled cloud. The grid is
all unknown -- the real one's content is the backend's business; what the
device must get right is the frame and the size, and those are checked here
(PUT planning refuses a PGM of the wrong size, as the real one does).
"""
from __future__ import annotations

import json
import math
import re
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np

from survey_pipeline.map_prep import load

RESOLUTION = 0.05


def parse_multipart(content_type: str, body: bytes) -> dict:
    boundary = re.search(r"boundary=([^;]+)", content_type).group(1).encode()
    parts = {}
    for chunk in body.split(b"--" + boundary):
        if not chunk.strip() or chunk.strip() == b"--":
            continue
        head, _, data = chunk.lstrip(b"\r\n").partition(b"\r\n\r\n")
        name = re.search(rb'name="([^"]+)"', head).group(1).decode()
        filename = re.search(rb'filename="([^"]*)"', head)
        parts[name] = {"data": data[:-2] if data.endswith(b"\r\n") else data,
                       "filename": filename.group(1).decode() if filename else None}
    return parts


class FakeBackend:
    def __init__(self, api_key: str = ""):
        self.api_key = api_key
        self.maps = {}           # map_id -> {"site_map", "files": {floor: {kind: bytes}}}
        self.jobs = {}
        self.requests = []       # (method, path)
        self.uploads = []        # the multipart fields/filenames of each POST /map-surveys
        self.planning_puts = []
        self.moved_puts = []
        self.fail_survey_job = None
        self.refuse_fields = set()     # an older backend's 400 for a field it does not know
        self.job_result_extra = {}     # merged into a survey job's result (e.g. "flatten", "warnings")
        self.polls_before_done = 1
        # The survey replay (roverhub-backend surveys/router.py): records by
        # survey id, takes and their files by (survey id, take id), and each
        # file PUT's declared Content-Length. The order rule is the real one's:
        # a take before its record, or a file before its take, is 404.
        self.surveys = {"records": {}, "takes": {}, "files": {}, "lengths": {}}
        self.survey_robot = None       # a device key's robot: a record naming another is 403
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), self._handler())
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    @property
    def url(self) -> str:
        return "http://127.0.0.1:{}".format(self.server.server_address[1])

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.server.shutdown()
        self.server.server_close()

    # --- what the real survey job does to the frames ----------------------

    def make_map(self, map_id: str, site_id: str, name: str, floor: int, cloud_bytes: bytes,
                 cloud_name: str, track_bytes: bytes, moved: dict):
        mods = load()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "cloud.pcd"
            path.write_bytes(cloud_bytes)
            xyz = mods["pf"].read_xyz(path)
        plane = mods["pg"].fit_floor_plane(xyz)
        R = mods["sb"].level_rotation(plane["a"], plane["b"])
        angle = math.degrees(math.atan(math.hypot(plane["a"], plane["b"])))
        levelled = xyz @ R.T
        rows = [line.split(",") for line in track_bytes.decode().splitlines()[1:] if line]
        track = np.array([[float(v) for v in row] for row in rows])
        track[:, 1:4] = track[:, 1:4] @ R.T
        lo = np.floor(levelled[:, :2].min(axis=0) / RESOLUTION) * RESOLUTION
        hi = levelled[:, :2].max(axis=0)
        cols, nrows = (int(v) for v in np.ceil((hi - lo) / RESOLUTION) + 1)
        grid = b"P5\n%d %d\n255\n" % (cols, nrows) + bytes([205]) * (cols * nrows)
        floor_doc = {"index": floor, "floor_z_m": round(float(np.percentile(levelled[:, 2], 5)), 3),
                     "resolution_m": RESOLUTION, "origin_xy_m": [round(float(lo[0]), 4), round(float(lo[1]), 4)],
                     "size_cells": [cols, nrows], "free_cells": 0, "occupied_cells": 0,
                     "unknown_cells": cols * nrows, "planning": None}
        survey = {"source": {"cloud": cloud_name, "points": int(len(xyz))},
                  "levelling": {"rotated": True, "angle_deg": angle, "rotation": R.tolist()}}
        files = {"grid": grid, "survey": json.dumps(survey).encode(),
                 "track": ("t,x,y,z\n" + "".join("%.3f,%.4f,%.4f,%.4f\n" % tuple(r) for r in track)).encode()}
        if moved:
            files["moved"] = moved["moved"]
            files["moved_cloud"] = moved["moved_cloud"]
        self.maps[map_id] = {"site_map": {"map_id": map_id, "site_id": site_id, "name": name,
                                          "status": "draft", "floors": [floor_doc], "zones": []},
                             "files": {floor: files}, "rotation": R}
        return {"map_id": map_id, "version": 1, "levelled": True, "levelled_deg": round(angle, 3),
                "track_frame": "raw", "moved_blobs": len(json.loads(moved["moved"])["blobs"]) if moved else None,
                "quality": {"passed": True}}

    # --- HTTP -------------------------------------------------------------

    def _handler(self):
        backend = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _send(self, status, payload=None, raw=None, ctype="application/json"):
                body = raw if raw is not None else json.dumps(payload).encode()
                self.send_response(status)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _body(self):
                return self.rfile.read(int(self.headers.get("Content-Length", "0")))

            def _authorised(self):
                if backend.api_key and self.headers.get("Authorization") != "Bearer " + backend.api_key:
                    self._send(401, {"detail": "sign in to continue"})
                    return False
                return True

            def do_GET(self):
                url = urlparse(self.path)
                backend.requests.append(("GET", url.path))
                if not self._authorised():
                    return
                m = re.fullmatch(r"/map-jobs/([^/]+)", url.path)
                if m:
                    job = backend.jobs.get(m.group(1))
                    if job is None:
                        return self._send(404, {"detail": "job not found"})
                    job["polls"] += 1
                    if job["polls"] > backend.polls_before_done:
                        job["status"] = job["final"]
                    return self._send(200, {k: v for k, v in job.items() if k not in ("final", "polls")})
                m = re.fullmatch(r"/maps/([^/]+)", url.path)
                if m:
                    entry = backend.maps.get(m.group(1))
                    return self._send(200, entry["site_map"]) if entry else self._send(404, {"detail": "map not found"})
                m = re.fullmatch(r"/maps/([^/]+)/floors/(\d+)/(\w+)", url.path)
                if m:
                    entry = backend.maps.get(m.group(1))
                    data = entry and entry["files"].get(int(m.group(2)), {}).get(m.group(3))
                    if data is None:
                        return self._send(404, {"detail": "no such file"})
                    return self._send(200, raw=data, ctype="application/octet-stream")
                self._send(404, {"detail": "not found"})

            def do_POST(self):
                url = urlparse(self.path)
                backend.requests.append(("POST", url.path))
                if not self._authorised():
                    return
                if url.path != "/map-surveys":
                    return self._send(404, {"detail": "not found"})
                parts = parse_multipart(self.headers["Content-Type"], self._body())
                fields = {k: v["data"].decode() for k, v in parts.items() if v["filename"] is None}
                backend.uploads.append({"fields": fields,
                                        "files": {k: v["filename"] for k, v in parts.items() if v["filename"]}})
                for name in fields:
                    if name in backend.refuse_fields:
                        return self._send(400, {"detail": "%r is not part of a survey upload" % name})
                moved = None
                if "moved" in parts:
                    moved = {"moved": parts["moved"]["data"], "moved_cloud": parts["moved_cloud"]["data"]}
                job_id = "job-%d" % (len(backend.jobs) + 1)
                if backend.fail_survey_job:
                    final, result, error = "failed", None, backend.fail_survey_job
                else:
                    result = backend.make_map(fields["map_id"], fields["site_id"], fields["name"],
                                              int(fields.get("floor", 0)), parts["cloud"]["data"],
                                              parts["cloud"]["filename"], parts["track"]["data"], moved)
                    result.update(backend.job_result_extra)
                    final, error = "succeeded", None
                backend.jobs[job_id] = {"job_id": job_id, "kind": "survey", "map_id": fields["map_id"],
                                        "status": "running", "stage": "levelling", "result": result,
                                        "error": error, "final": final, "polls": 0}
                self._send(202, {k: v for k, v in backend.jobs[job_id].items() if k not in ("final", "polls")})

            def do_PUT(self):
                url = urlparse(self.path)
                backend.requests.append(("PUT", url.path))
                if not self._authorised():
                    return
                if url.path.startswith("/surveys/"):
                    return self._put_survey(url.path)
                m = re.fullmatch(r"/maps/([^/]+)/floors/(\d+)/(planning|moved)", url.path)
                entry = m and backend.maps.get(m.group(1))
                if not entry:
                    return self._send(404, {"detail": "map not found"})
                floor = int(m.group(2))
                body = self._body()
                if m.group(3) == "planning":
                    head = re.match(rb"P5\s+(\d+)\s+(\d+)\s+255\s", body)
                    size = entry["site_map"]["floors"][0]["size_cells"]
                    if not head or [int(head.group(1)), int(head.group(2))] != size:
                        return self._send(400, {"detail": "not a P5 PGM of the floor's size"})
                    backend.planning_puts.append(body)
                    entry["files"][floor]["planning"] = body
                    return self._send(200, entry["site_map"])
                frame = parse_qs(url.query).get("frame", ["map"])[0]
                parts = parse_multipart(self.headers["Content-Type"], body)
                doc = json.loads(parts["moved"]["data"])
                old = json.loads(entry["files"][floor].get("moved", b'{"blobs": []}'))
                backend.moved_puts.append({"frame": frame, "doc": doc,
                                           "cloud": parts.get("moved_cloud", {}).get("data")})
                new_ids = {b["id"] for b in doc["blobs"]}
                old_ids = {b["id"] for b in old["blobs"]}
                self._send(200, {"version": 2, "blobs": len(doc["blobs"]),
                                 "dropped": sorted(old_ids - new_ids), "added": sorted(new_ids - old_ids),
                                 "moved_cloud_replaced": "moved_cloud" in parts})

            def _put_survey(self, path):
                surveys = backend.surveys
                body = self._body()
                m = re.fullmatch(r"/surveys/([^/]+)", path)
                if m:
                    record = json.loads(body)
                    if record.get("survey_id") != m.group(1):
                        return self._send(400, {"detail": "body survey_id does not match the path"})
                    if backend.survey_robot and record.get("robot_id") != backend.survey_robot:
                        return self._send(403, {"detail": "this device key belongs to "
                                                          + backend.survey_robot})
                    surveys["records"][m.group(1)] = record
                    return self._send(200, record)
                m = re.fullmatch(r"/surveys/([^/]+)/takes/([^/]+)", path)
                if m:
                    take = json.loads(body)
                    if (take.get("survey_id"), take.get("take_id")) != m.groups():
                        return self._send(400, {"detail": "body survey_id or take_id does not "
                                                          "match the path"})
                    if m.group(1) not in surveys["records"]:
                        return self._send(404, {"detail": "survey not found"})
                    surveys["takes"][m.groups()] = take
                    return self._send(200, take)
                m = re.fullmatch(r"/surveys/([^/]+)/takes/([^/]+)/files/([^/]+)", path)
                if m:
                    key = (m.group(1), m.group(2))
                    if m.group(3) not in ("paths.json", "segments.json", "cloud.bin"):
                        return self._send(400, {"detail": "not a take file"})
                    if m.group(1) not in surveys["records"]:
                        return self._send(404, {"detail": "survey not found"})
                    if key not in surveys["takes"]:
                        return self._send(404, {"detail": "take not found"})
                    surveys["files"].setdefault(key, {})[m.group(3)] = body
                    surveys["lengths"][key + (m.group(3),)] = self.headers.get("Content-Length")
                    return self._send(200, {"name": m.group(3), "size_bytes": len(body)})
                self._send(404, {"detail": "not found"})

        return Handler
