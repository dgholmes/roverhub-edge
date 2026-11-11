"""Evidence images: saved on the Jetson, uploaded through the snapshot endpoint.

Callers pass an image that has ALREADY been through blur.redact(); this module
never sees a raw frame. The upload reuses the backend's existing
POST /robots/{id}/snapshots (the same endpoint and multipart shape as
robot_bridge/snapshots.py -- copied, not imported, since perception never
imports the bridge), so evidence appears in the console's snapshot library.
An upload that fails is logged and reported as "no snapshot id"; the local
copy is kept so it can be re-sent later. Uploads run on a worker thread and
save() waits at most upload_wait_s for one (review I4): a silent network must
not stall the frame loop, so a slow upload is reported as pending and still
completes -- the evidence lands in the snapshot library late.

Each incident folder holds evidence.jpg plus either `snapshot_id` (uploaded)
or `pending` (not yet). retry_pending() re-sends the pending ones; prune()
deletes the oldest folders beyond an age or a total size.

Every upload carries its incident's id as the multipart field `incident_id`,
so the backend can tie the image to the incident even when the incident went
out first with `evidence_pending` (a slow or failed upload). The backend of
2026-11-11 does not read the field yet; FastAPI ignores form fields a route
does not declare, so sending it is harmless until it does. An incident is
uploaded at most once: _upload() holds a lock and returns the recorded
snapshot id when there already is one.
"""
from __future__ import annotations

import json
import logging
import os
import re
import shutil
import threading
import time
import urllib.error
import urllib.request
import uuid
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import TimeoutError as FutureTimeout
from pathlib import Path
from typing import Callable, Optional, Sequence, Tuple

import numpy as np

from shared.schemas.detection import Detection, Incident

log = logging.getLogger(__name__)

JPEG_QUALITY = 85
_SAFE_ID = re.compile(r"^[A-Za-z0-9._-]+$")


def annotate(image: np.ndarray, detections: Sequence[Detection]) -> np.ndarray:
    """A copy with each detection's box and label drawn."""
    import cv2

    out = image.copy()
    h, w = out.shape[:2]
    for d in detections:
        x, y, bw, bh = d.bbox
        p0 = (int(round(x * w)), int(round(y * h)))
        p1 = (int(round((x + bw) * w)), int(round((y + bh) * h)))
        cv2.rectangle(out, p0, p1, (40, 40, 230), 2)
        text = f"{d.label} {d.confidence:.0%}" + (f" {d.track_id}" if d.track_id else "")
        cv2.putText(out, text, (p0[0], max(14, p0[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (40, 40, 230), 2, cv2.LINE_AA)
    return out


def _field(boundary: str, name: str, value: str) -> bytes:
    return (f"--{boundary}\r\nContent-Disposition: form-data; name=\"{name}\"\r\n\r\n"
            f"{value}\r\n").encode("utf-8")


def upload_jpeg(cloud_api_url: str, robot_id: str, jpeg: bytes, camera: str, captured_at: str,
                timeout_s: float = 5.0, api_key: str = "", incident_id: str = "") -> str:
    """Multipart POST to /robots/{robot_id}/snapshots; returns the snapshot_id.
    `incident_id`, when given, is sent as its own form field."""
    boundary = uuid.uuid4().hex
    body = (_field(boundary, "camera", camera) + _field(boundary, "captured_at", captured_at)
            + (_field(boundary, "incident_id", incident_id) if incident_id else b"")
            + (f"--{boundary}\r\nContent-Disposition: form-data; name=\"file\"; "
               f"filename=\"evidence.jpg\"\r\nContent-Type: image/jpeg\r\n\r\n").encode("utf-8")
            + jpeg + f"\r\n--{boundary}--\r\n".encode("utf-8"))
    headers = {"Content-Type": f"multipart/form-data; boundary={boundary}"}
    if api_key:
        headers["Authorization"] = f"Bearer {api_key}"
    req = urllib.request.Request(f"{cloud_api_url.rstrip('/')}/robots/{robot_id}/snapshots",
                                 data=body, headers=headers, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        hint = {401: " (set PERCEPTION_DEVICE_KEY, or CLOUD_API_KEY, to this robot's key)",
                403: " (the key does not belong to this robot, or the backend does not accept it here)"
                }.get(exc.code, "")
        raise OSError(f"snapshot upload refused: HTTP {exc.code}{hint}") from exc
    snapshot_id = payload.get("snapshot_id")
    if not snapshot_id:
        raise OSError(f"snapshot upload returned no snapshot_id: {payload!r}")
    return str(snapshot_id)


class EvidenceStore:
    def __init__(self, evidence_dir: str, cloud_api_url: str, robot_id: str,
                 uploader: Callable[..., str] = upload_jpeg, api_key: str = "",
                 upload_wait_s: float = 1.0) -> None:
        self.evidence_dir = Path(evidence_dir)
        self.cloud_api_url = cloud_api_url
        self.robot_id = robot_id
        self.uploader = uploader
        self.api_key = api_key
        self.upload_wait_s = upload_wait_s
        self._uploads = ThreadPoolExecutor(max_workers=1, thread_name_prefix="evidence-upload")
        self._upload_lock = threading.Lock()

    def save(self, incident_id: str, redacted: np.ndarray, camera: str,
             captured_at: str) -> Tuple[Optional[str], str]:
        import cv2

        if not _SAFE_ID.match(incident_id):
            raise ValueError(f"unsafe incident id for a path: {incident_id!r}")
        ok, buf = cv2.imencode(".jpg", redacted, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if not ok:
            raise ValueError("could not encode evidence JPEG")
        jpeg = buf.tobytes()
        folder = self.evidence_dir / incident_id
        os.makedirs(folder, exist_ok=True)
        path = folder / "evidence.jpg"
        path.write_bytes(jpeg)
        (folder / "pending").write_text(captured_at + "\n" + camera, encoding="utf-8")
        future = self._uploads.submit(self._upload, incident_id, path, jpeg, camera, captured_at)
        try:
            snapshot_id = future.result(timeout=self.upload_wait_s)
        except FutureTimeout:
            log.warning("evidence upload for %s still running; incident goes out as pending", incident_id)
            snapshot_id = None
        return snapshot_id, str(path)

    def _upload(self, incident_id: str, path: Path, jpeg: bytes, camera: str,
                captured_at: str) -> Optional[str]:
        # One at a time, and never twice: the save() worker, retry_pending()
        # and complete() can all reach the same incident.
        with self._upload_lock:
            done = self._recorded(incident_id)
            if done:
                return done
            try:
                snapshot_id = self.uploader(self.cloud_api_url, self.robot_id, jpeg, camera, captured_at,
                                            api_key=self.api_key, incident_id=incident_id)
            except Exception as exc:
                log.warning("evidence upload for %s failed, kept locally at %s: %s", incident_id, path, exc)
                return None
            log.info("evidence for %s uploaded as %s", incident_id, snapshot_id)
            (path.parent / "snapshot_id").write_text(snapshot_id, encoding="utf-8")
            (path.parent / "pending").unlink(missing_ok=True)
            return snapshot_id

    def _recorded(self, incident_id: str) -> Optional[str]:
        try:
            return (self.evidence_dir / incident_id / "snapshot_id").read_text(encoding="utf-8").strip() or None
        except OSError:
            return None

    def complete(self, incident: Incident, spooled_jpeg: Optional[bytes] = None) -> Incident:
        """The incident with its evidence attached, for re-sending a spooled
        one (publisher.drain): if its evidence was still pending, use the
        snapshot id uploaded since, or upload now -- from the evidence folder,
        or from the spool's copy when the folder was pruned. Synchronous."""
        if not incident.evidence_pending or not _SAFE_ID.match(incident.incident_id):
            return incident
        iid = incident.incident_id
        snapshot_id = self._recorded(iid)
        if snapshot_id is None:
            path = self.evidence_dir / iid / "evidence.jpg"
            if not path.exists() and spooled_jpeg:
                os.makedirs(path.parent, exist_ok=True)
                path.write_bytes(spooled_jpeg)
                (path.parent / "pending").write_text(f"{incident.opened_at}\n{incident.camera}",
                                                     encoding="utf-8")
            if path.exists():
                snapshot_id = self._upload(iid, path, path.read_bytes(), incident.camera, incident.opened_at)
        if snapshot_id is None:
            return incident
        return incident.model_copy(update={"evidence_snapshot_ids": [snapshot_id], "evidence_pending": False})

    def retry_pending(self) -> int:
        """Upload every incident still marked pending; returns how many went up.
        Synchronous -- call it off the frame loop (main.py's maintenance thread)."""
        sent = 0
        if not self.evidence_dir.is_dir():
            return 0
        for marker in sorted(self.evidence_dir.glob("*/pending")):
            folder = marker.parent
            jpeg_path = folder / "evidence.jpg"
            if not jpeg_path.exists():
                continue
            try:
                captured_at, _, camera = marker.read_text(encoding="utf-8").partition("\n")
            except OSError:
                continue
            if self._upload(folder.name, jpeg_path, jpeg_path.read_bytes(), camera or "front", captured_at):
                sent += 1
        return sent

    def prune(self, max_age_s: float, max_bytes: float) -> int:
        """Delete incident folders older than max_age_s, then the oldest until
        the total is within max_bytes (0 disables a limit). Returns how many."""
        if not self.evidence_dir.is_dir():
            return 0
        folders = sorted((p for p in self.evidence_dir.iterdir() if p.is_dir()), key=lambda p: p.stat().st_mtime)
        now, removed = time.time(), 0
        sizes = {p: sum(f.stat().st_size for f in p.iterdir() if f.is_file()) for p in folders}
        total = sum(sizes.values())
        for p in folders:
            too_old = max_age_s > 0 and now - p.stat().st_mtime > max_age_s
            too_big = max_bytes > 0 and total > max_bytes
            if not (too_old or too_big):
                continue
            shutil.rmtree(p, ignore_errors=True)
            total -= sizes[p]
            removed += 1
        if removed:
            log.info("pruned %d evidence folder(s)", removed)
        return removed
