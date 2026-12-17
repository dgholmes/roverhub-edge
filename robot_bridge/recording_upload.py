"""Copy each survey's raw recording to the server, and fetch it back (2026-12-10).

Why: retention deleted the 11-29 PictSquare 2F survey's lidar bag, and with it
any chance of processing that survey again. Since 2026-12-10 retention deletes
a recording only once the server holds a checked copy
(survey_pipeline/retention.py), and this module is what makes that copy.

WHAT IS COPIED: retention.copy_files -- every non-empty file under bag/ and
cameras/, and map.pcd -- at its path relative to the survey directory, to
the backend's /surveys/{survey_id}/recording routes (roverhub-backend
surveys/):

  PUT /surveys/{id}/recording/manifest       {"robot_id", "files": [{path, size, sha256}]}
                                             -> the status: per file `received`, `complete`
  PUT /surveys/{id}/recording/files/{path}   one chunk, Content-Range: bytes a-b/total
                                             409 wrong_offset {"received": n}: resume from n
                                             422 sha256_mismatch: that file starts again
  GET /surveys/{id}/recording                the status (404: no copy)
  GET /surveys/{id}/recording/files/{path}   a complete file, Range-able (fetch back)

HOW (RecordingUploader.run, one task in main's gather):
  * a pass looks at every survey directory, newest first, whose recording is
    here and not yet copied (no RECORDING_COPIED, or one whose files or sizes
    no longer match what is on disk -- that stale marker is removed first);
  * per survey: sha256 of each file, in a worker thread, cached in
    <survey>/pipeline/recording_upload.json by size + mtime, so a file is
    hashed once; PUT the manifest; then each file the server does not have
    whole, in CHUNK_BYTES (8 MiB) chunks from the server's `received` -- so an
    upload cut off anywhere (the bridge restarted, the network dropped, the
    robot went to do a mission) goes on from where the server got to;
  * when the server's status says complete, with every path, size and
    sha256 equal to the manifest and the files on disk unchanged since they
    were hashed, <survey>/RECORDING_COPIED is written (atomically: server URL,
    completed_at, verified_at, files with sha256). Nothing else writes it but
    a verified fetch back (below), which is the same proof the other way round;
  * the server copy can be deleted (DELETE /surveys/{id}/recording), so every
    pass first asks the server again about every marker (GET status):
    confirmed, `verified_at` is refreshed; 404, incomplete or different, the
    marker is removed and the recording is copied again. Retention frees a
    recording only while `verified_at` is younger than
    RECORDING_VERIFY_MAX_AGE_S (3600), so a marker nobody could check for an
    hour licenses nothing;
  * a pass runs at start (after INITIAL_DELAY_S), every RESCAN_EVERY_S
    (10 min), and when main pokes it (a survey's processing ended, done or
    failed). Any error ends the pass and the next one waits a back-off
    (BACKOFF_MIN_S doubling to BACKOFF_MAX_S); a backend that is down just
    means the copy happens later.

PAUSED while a survey is starting, recording, saving, processing or uploading,
and while a mission run is active (`paused`, main's): it must not compete with
the lidar recording or the robot's uplink. A pass checks before every survey
and a watcher checks every PAUSE_POLL_S while a file is going up; the worker
stops before its next chunk (or hash block). E-Stop does not matter to it.
RECORDING_UPLOAD_MBPS (megabits a second, 0 = no cap) spaces the chunks out.
RECORDING_UPLOAD=false turns the uploader off (nothing is copied, so
retention never frees a recording).

NEVER OVER LTE (2026-12-17, the operator's call): a recording is gigabytes,
and the robot's LTE plan is not for that. `copy_blocked` (main hands it
UplinkGate.blocked) holds while the device's uplink (network_status,
NetworkReport.in_use) is anything but wifi or wired -- lte, hotspot and
unknown all wait -- so a file going up stops between chunks when the robot
moves onto LTE and goes on from the server's `received` once WiFi is back.
Only the BYTES wait: each pass still re-checks every copy already on the
server (reverify_marker: one GET /surveys/{id}/recording per recording, no
request body), so `verified_at` stays fresh and retention can still free
them on LTE. RECORDING_UPLOAD_OVER_LTE=true allows every uplink. The wait is
logged once per change (the registration carries no upload status to put it
in).

THE SURVEY QUEUE (0.0.60): while automatic processing is on, a recording
that is queued waits for its processing -- process first, upload second
(spec 6.4); the poke when processing ends copies it. While auto is off (the
operator paused it, or a restart did) a queued recording may wait a long
time, so it is copied then, as a backup. A recording being processed is
never copied.

Every disk read and every HTTP call runs in a worker thread; the event loop
only decides when.

FETCH BACK (fetch_recording; survey_controller's REPROCESS_SURVEY): a survey
whose bag is gone but whose server copy is complete is fetched into
<survey>/pipeline/recording_fetch/ (where no bag search looks) in Range
requests of CHUNK_BYTES, each file
sha256-checked (a mismatch fetches it once more from 0), and only when every
file is whole and checked are they moved into place -- the .mcap files last,
since a bag/*.mcap is what has_recording looks for. A fetch cut off keeps
what it fetched, and the next one goes on from there. Files already on the
robot are left as they are. Then RECORDING_COPIED is written when what is on
the robot now equals the server's copy.

Stdlib only (urllib, like snapshots.py and survey_pipeline/backend.py).
"""
from __future__ import annotations

import asyncio
import hashlib
import json
import logging
import os
import shutil
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

from clock import utc_now
from cloud_auth import auth_headers, describe_refusal

logger = logging.getLogger("robot_bridge.recording_upload")

MIB = 1024 * 1024
CHUNK_BYTES = 8 * MIB
HASH_BLOCK = 1 * MIB
RESCAN_EVERY_S = 600.0
INITIAL_DELAY_S = 60.0
BACKOFF_MIN_S = 30.0
BACKOFF_MAX_S = 600.0
PAUSE_POLL_S = 1.0
# A survey the server refuses (no record of it, another robot's, a bad
# manifest) is tried again after this; a server whose disk is full (507)
# after at least DISK_FULL_BACKOFF_S.
SKIP_SURVEY_S = 3600.0
DISK_FULL_BACKOFF_S = 3600.0
CACHE_NAME = "recording_upload.json"
FETCH_DIR = "pipeline/recording_fetch"
# A 409 wrong_offset more often than this in one file is a server that does
# not keep what it receives: stop and try later.
MAX_OFFSET_RESYNCS = 8

Transport = Callable[[str, str, Dict[str, str], Optional[bytes], float, int], Tuple[int, bytes]]

_retention_module = None


def _retention():
    """survey_pipeline.retention, appended to sys.path as recordings.py does."""
    global _retention_module
    if _retention_module is None:
        edge_root = str(Path(__file__).resolve().parent.parent)
        if edge_root not in sys.path:
            sys.path.append(edge_root)
        from survey_pipeline import retention  # type: ignore[import-not-found]

        _retention_module = retention
    return _retention_module


# ---- errors ------------------------------------------------------------------------------

class RecordingError(Exception):
    """An upload or fetch that cannot go on now; the message is plain words."""


class Unreachable(RecordingError):
    """The server could not be reached (or timed out)."""


class HttpError(RecordingError):
    def __init__(self, status: int, code: Optional[str], doc: Any, message: str) -> None:
        super().__init__(message)
        self.status = status
        self.code = code
        self.doc = doc


class WrongOffset(HttpError):
    def __init__(self, received: int, doc: Any) -> None:
        super().__init__(409, "wrong_offset", doc, f"the server has {received} bytes of this file")
        self.received = received


class Sha256Mismatch(HttpError):
    def __init__(self, doc: Any) -> None:
        super().__init__(422, "sha256_mismatch", doc, "the server's sha256 of the file did not match")


class Halted(RecordingError):
    """Paused or stopped between chunks: not a failure."""


# ---- HTTP ---------------------------------------------------------------------------------

def urllib_transport(method: str, url: str, headers: Dict[str, str], body: Optional[bytes],
                     timeout: float, max_bytes: int) -> Tuple[int, bytes]:
    """(status, body) for any HTTP answer; Unreachable when there is none.
    Reads at most `max_bytes` + 1 of the body."""
    request = urllib.request.Request(url, data=body, method=method, headers=headers)
    try:
        with urllib.request.urlopen(request, timeout=timeout) as answer:
            return answer.status, answer.read(max_bytes + 1)
    except urllib.error.HTTPError as error:
        try:
            data = error.read(64 * 1024)
        except OSError:
            data = b""
        return error.code, data
    except (urllib.error.URLError, OSError, ValueError) as error:
        raise Unreachable(f"could not reach the server: {getattr(error, 'reason', error)}") from None


def _doc(body: bytes) -> Any:
    try:
        return json.loads(body.decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
        return None


def _code_of(doc: Any) -> Tuple[Optional[str], Any]:
    """The error's code and its dict, from {"detail": {"code"...}} or {"code"...}."""
    if isinstance(doc, dict):
        detail = doc.get("detail")
        if isinstance(detail, dict) and "code" in detail:
            return str(detail.get("code")), detail
        if "code" in doc:
            return str(doc.get("code")), doc
    return None, doc


class RecordingClient:
    """The backend's recording routes, with the bridge's device key."""

    def __init__(self, base_url: str, api_key: str = "", transport: Optional[Transport] = None,
                 timeout_s: float = 60.0) -> None:
        self.base = (base_url or "").rstrip("/")
        self.api_key = api_key
        self.transport = transport or urllib_transport
        self.timeout_s = timeout_s

    def _path(self, survey_id: str, tail: str = "") -> str:
        return "/surveys/" + urllib.parse.quote(survey_id, safe="") + "/recording" + tail

    def _call(self, method: str, path: str, body: Optional[bytes] = None,
              headers: Optional[Dict[str, str]] = None, max_bytes: int = MIB) -> Tuple[int, bytes]:
        if not self.base:
            raise Unreachable("no cloud address (CLOUD_API_URL)")
        all_headers = {"Accept": "application/json", **auth_headers(self.api_key), **(headers or {})}
        status, data = self.transport(method, self.base + path, all_headers, body, self.timeout_s, max_bytes)
        return status, data

    def _fail(self, method: str, path: str, status: int, data: bytes) -> HttpError:
        doc = _doc(data)
        code, detail = _code_of(doc)
        said = _server_says(doc)
        if status == 403 and said:
            # The server's own words: a 403 is not always the key (a survey
            # recorded at another site is refused the same way).
            reason = said[:300]
        else:
            reason = describe_refusal(status) or (str(detail)[:300] if detail is not None
                                                   else data[:300].decode("utf-8", "replace"))
        return HttpError(status, code, doc, f"the server answered {status} to {method} {path}: {reason}")

    def put_manifest(self, survey_id: str, robot_id: str, files: List[dict],
                     about: Optional[Dict[str, str]] = None) -> dict:
        """`about`: the survey's name, started_at and floor_label, so a
        backend that has no record of this survey yet can make one."""
        path = self._path(survey_id, "/manifest")
        body = json.dumps({**(about or {}), "robot_id": robot_id, "files": files}).encode("utf-8")
        status, data = self._call("PUT", path, body, {"Content-Type": "application/json"})
        if status != 200:
            raise self._fail("PUT", path, status, data)
        doc = _doc(data)
        if not isinstance(doc, dict):
            raise RecordingError(f"the server's answer to PUT {path} is not JSON")
        return doc

    def put_chunk(self, survey_id: str, rel: str, start: int, data: bytes, total: int) -> dict:
        path = self._path(survey_id, "/files/" + urllib.parse.quote(rel, safe="/"))
        end = start + len(data) - 1
        status, answer = self._call("PUT", path, data, {
            "Content-Type": "application/octet-stream",
            "Content-Range": f"bytes {start}-{end}/{total}"})
        if status == 200:
            doc = _doc(answer)
            if not isinstance(doc, dict):
                raise RecordingError(f"the server's answer to PUT {path} is not JSON")
            return doc
        doc = _doc(answer)
        code, detail = _code_of(doc)
        if status == 409 and code == "wrong_offset" and isinstance(detail, dict):
            received = detail.get("received")
            if detail.get("complete") is True and received == total:
                # The server already has all of it (an answer lost earlier).
                return {"path": rel, "received": total, "complete": True}
            if type(received) is int and 0 <= received <= total:
                raise WrongOffset(received, doc)
        if status == 422 and code == "sha256_mismatch":
            raise Sha256Mismatch(doc)
        raise self._fail("PUT", path, status, answer)

    def status(self, survey_id: str) -> Optional[dict]:
        """The server's copy of the recording, or None when it has none (404)."""
        path = self._path(survey_id)
        status, data = self._call("GET", path)
        if status == 404:
            return None
        if status != 200:
            raise self._fail("GET", path, status, data)
        doc = _doc(data)
        if not isinstance(doc, dict):
            raise RecordingError(f"the server's answer to GET {path} is not JSON")
        return doc

    def get_range(self, survey_id: str, rel: str, start: int, end: int, size: int) -> bytes:
        """Bytes start..end (inclusive) of a complete file of `size` bytes."""
        path = self._path(survey_id, "/files/" + urllib.parse.quote(rel, safe="/"))
        want = end - start + 1
        status, data = self._call("GET", path, headers={"Range": f"bytes={start}-{end}",
                                                        "Accept": "application/octet-stream"},
                                  max_bytes=want)
        if status == 206 or (status == 200 and start == 0 and size == want):
            if len(data) != want:
                raise RecordingError(f"the server sent {len(data)} bytes of {rel} for {want} asked")
            return data
        if status == 200:
            raise RecordingError(f"the server ignored the range asked for {rel}")
        raise self._fail("GET", path, status, data)


def _server_says(doc: Any) -> Optional[str]:
    """FastAPI's {"detail": "<text>"}, when the detail is plain text."""
    if isinstance(doc, dict) and isinstance(doc.get("detail"), str):
        return doc["detail"]
    return None


def _other_site(exc: HttpError) -> bool:
    """The server's 403 for a survey recorded at another site than the one
    this robot is at now (auth/deps.py device_may_use_site: "... at site X,
    not site Y"). It is about that survey, not the key: on 2026-12-15 one
    survey from site-dev held every COEX recording back for a day."""
    said = _server_says(exc.doc) or ""
    return exc.status == 403 and ", not site " in said


def _survey_refusal(exc: HttpError) -> bool:
    """A 4xx about this survey's upload rather than about this device or the
    server as a whole (401/403 key, 408/429 busy are the server's), or a 403
    for a survey recorded at another site."""
    if _other_site(exc):
        return True
    return 400 <= exc.status < 500 and exc.status not in (401, 403, 408, 429)


# ---- hashing and the marker ---------------------------------------------------------------

def _stat_key(path: Path) -> Tuple[int, int]:
    st = path.stat()
    return st.st_size, st.st_mtime_ns


def sha256_file(path: Path, halt: Optional[threading.Event] = None) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        while True:
            if halt is not None and halt.is_set():
                raise Halted("paused")
            block = handle.read(HASH_BLOCK)
            if not block:
                return digest.hexdigest()
            digest.update(block)


def _atomic_write_json(path: Path, doc: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(doc, handle, indent=2)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)
    try:
        fd = os.open(str(path.parent), os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def file_hashes(survey: Path, files: Dict[str, Path], halt: Optional[threading.Event] = None,
                fresh: Tuple[str, ...] = ()) -> Dict[str, dict]:
    """{rel: {"size", "mtime_ns", "sha256"}} for `files`, from
    pipeline/recording_upload.json where size and mtime still match (`fresh`:
    hash these again regardless). Blocking: call it in a worker thread."""
    cache_path = Path(survey) / "pipeline" / CACHE_NAME
    try:
        cached = json.loads(cache_path.read_text(encoding="utf-8")).get("files", {})
        if not isinstance(cached, dict):
            cached = {}
    except (OSError, ValueError, AttributeError):
        cached = {}
    out: Dict[str, dict] = {}
    changed = False
    for rel, path in files.items():
        size, mtime_ns = _stat_key(path)
        hit = cached.get(rel)
        if (rel not in fresh and isinstance(hit, dict) and hit.get("size") == size
                and hit.get("mtime_ns") == mtime_ns and isinstance(hit.get("sha256"), str)):
            out[rel] = hit
            continue
        sha = sha256_file(path, halt)
        if _stat_key(path) != (size, mtime_ns):
            raise RecordingError(f"{rel} changed while it was being hashed")
        out[rel] = {"size": size, "mtime_ns": mtime_ns, "sha256": sha}
        changed = True
    if changed or set(cached) != set(out):
        try:
            _atomic_write_json(cache_path, {"files": out})
        except OSError as exc:
            logger.warning("recording upload: could not write %s: %s", cache_path, exc)
    return out


def marker_matches_disk(survey: Path, files: Dict[str, Path]) -> bool:
    """RECORDING_COPIED lists every one of these files, with these sizes.

    It may list more (0.0.62): a recording whose camera video was deleted on
    the robot after it was copied (DELETE_SURVEY_CAMERAS) keeps its marker --
    the server still holds those files, and a complete original is never
    dropped by the server -- so it is not copied again. A file here that the
    marker does not list, or at another size, still means "copy again"."""
    copied = _retention().read_copied(survey)
    if not copied or not files or not set(files) <= set(copied):
        return False
    try:
        return all(copied[rel][0] == path.stat().st_size for rel, path in files.items())
    except OSError:
        return False


def write_marker(survey: Path, server: str, manifest: List[dict], now: Optional[float] = None) -> None:
    """RECORDING_COPIED, just confirmed by the server (`verified_at`, epoch s)."""
    _atomic_write_json(Path(survey) / _retention().COPIED_FILE, {
        "server": server,
        "survey_id": Path(survey).name,
        "completed_at": utc_now().isoformat(),
        "verified_at": time.time() if now is None else now,
        "files": [{"path": f["path"], "size": f["size"], "sha256": f["sha256"]} for f in manifest],
    })


def survey_about(survey: Path) -> Dict[str, str]:
    """survey.json's name, started_at and floor_label, where they are strings."""
    try:
        doc = json.loads((Path(survey) / "survey.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    if not isinstance(doc, dict):
        return {}
    return {k: doc[k] for k in ("name", "started_at", "floor_label") if isinstance(doc.get(k), str) and doc[k]}


def reverify_marker(client: "RecordingClient", survey: Path, now: Optional[float] = None) -> str:
    """Ask the server whether it still holds the copy RECORDING_COPIED
    describes (the copy can be deleted on the server). Confirmed: the
    marker's `verified_at` is refreshed ("verified"). 404, incomplete or any
    file different: the marker is removed, so the recording is copied again
    and retention may not free it ("removed"). No marker: "none". A server
    that cannot be asked raises (the marker is left to age; retention honours
    it only while `verified_at` is recent). Blocking: a worker thread."""
    retention = _retention()
    survey = Path(survey)
    copied = retention.read_copied(survey)
    if not copied:
        return "none"
    status = client.status(survey.name)
    path = survey / retention.COPIED_FILE
    if retention.server_confirms_marker(status, copied):
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return "none"
        doc["verified_at"] = time.time() if now is None else now
        _atomic_write_json(path, doc)
        return "verified"
    path.unlink(missing_ok=True)
    logger.warning("recording upload: the server no longer holds a complete copy of %s's recording (%s); "
                   "it will be copied again", survey.name, "none" if status is None else "incomplete or different")
    return "removed"


def server_confirms(status: Optional[dict], manifest: List[dict]) -> bool:
    """The server's status says complete, with every one of the manifest's
    files complete with the same size and sha256 (it may hold more)."""
    if not isinstance(status, dict) or status.get("complete") is not True:
        return False
    files = status.get("files")
    if not isinstance(files, list):
        return False
    by_path = {f.get("path"): f for f in files if isinstance(f, dict)}
    # The server may hold more than the manifest (0.0.62): since 2026-12-16 a
    # complete original is never dropped by a smaller manifest, so a robot that
    # deleted camera video before finishing the copy sends fewer files and the
    # server keeps the complete ones it had. Only the manifest's files make the
    # marker, so only they must be complete and equal.
    if not {f["path"] for f in manifest} <= set(by_path) or len(by_path) != len(files):
        return False
    for entry in manifest:
        theirs = by_path[entry["path"]]
        if (theirs.get("complete") is not True or theirs.get("size") != entry["size"]
                or str(theirs.get("sha256", "")).lower() != entry["sha256"].lower()):
            return False
    return True


# ---- one survey up -----------------------------------------------------------------------

class SurveyUpload:
    """Copy one survey's recording; blocking (a worker thread). `halt` stops
    it between chunks. `run()` -> "copied" | "nothing"; raises Halted when
    stopped, RecordingError on anything else."""

    def __init__(self, client: RecordingClient, survey: Path, robot_id: str, halt: threading.Event,
                 rate_mbps: float = 0.0, clock: Callable[[], float] = time.monotonic) -> None:
        self.client = client
        self.survey = Path(survey)
        self.robot_id = robot_id
        self.halt = halt
        self.rate_mbps = max(0.0, float(rate_mbps or 0.0))
        self.clock = clock
        self.sent_bytes = 0

    def run(self) -> str:
        retention = _retention()
        files = retention.copy_files(self.survey)
        if not files:
            return "nothing"
        if marker_matches_disk(self.survey, files):
            return "copied"
        # A marker that no longer describes the recording vouches for nothing.
        (self.survey / retention.COPIED_FILE).unlink(missing_ok=True)
        hashes = file_hashes(self.survey, files, self.halt)
        manifest = [{"path": rel, "size": hashes[rel]["size"], "sha256": hashes[rel]["sha256"]}
                    for rel in sorted(files)]
        status = self.client.put_manifest(self.survey.name, self.robot_id, manifest, survey_about(self.survey))
        theirs = {f.get("path"): f for f in status.get("files", []) if isinstance(f, dict)}
        for entry in manifest:
            mine = theirs.get(entry["path"]) or {}
            if mine.get("complete") is True and mine.get("sha256") == entry["sha256"]:
                continue
            received = mine.get("received")
            start = received if type(received) is int and 0 <= received < entry["size"] else 0
            self._send(entry, files[entry["path"]], hashes[entry["path"]], start)
        final = self.client.status(self.survey.name)
        if not server_confirms(final, manifest):
            raise RecordingError("the server did not confirm a complete copy with the same sha256")
        for entry in manifest:
            h = hashes[entry["path"]]
            if _stat_key(files[entry["path"]]) != (h["size"], h["mtime_ns"]):
                raise RecordingError(f"{entry['path']} changed while it was being copied")
        write_marker(self.survey, self.client.base, manifest)
        return "copied"

    def _send(self, entry: dict, path: Path, hashed: dict, offset: int) -> None:
        rel, size = entry["path"], entry["size"]
        resyncs = mismatches = 0
        while True:
            if self.halt.is_set():
                raise Halted("paused")
            if _stat_key(path) != (hashed["size"], hashed["mtime_ns"]):
                raise RecordingError(f"{rel} changed while it was being copied")
            if offset >= size:
                raise RecordingError(f"the server has all of {rel} but does not call it complete")
            began = self.clock()
            with open(path, "rb") as handle:
                handle.seek(offset)
                data = handle.read(min(CHUNK_BYTES, size - offset))
            try:
                answer = self.client.put_chunk(self.survey.name, rel, offset, data, size)
            except WrongOffset as exc:
                resyncs += 1
                if resyncs > MAX_OFFSET_RESYNCS:
                    raise RecordingError(f"the server keeps moving where {rel} resumes") from None
                offset = exc.received
                continue
            except Sha256Mismatch:
                mismatches += 1
                again = sha256_file(path, self.halt)
                if again != entry["sha256"]:
                    # The file is not what was hashed: hash it again next pass.
                    file_hashes(self.survey, {rel: path}, fresh=(rel,))
                    raise RecordingError(f"{rel} changed since it was hashed") from None
                if mismatches >= 2:
                    raise RecordingError(f"the server's sha256 of {rel} did not match twice") from None
                logger.warning("recording upload %s: the server's sha256 of %s did not match; sending it again",
                               self.survey.name, rel)
                offset = 0
                continue
            self.sent_bytes += len(data)
            if answer.get("complete") is True:
                return
            received = answer.get("received")
            offset = received if type(received) is int and received > offset else offset + len(data)
            self._throttle(len(data), began)

    def _throttle(self, nbytes: int, began: float) -> None:
        if self.rate_mbps <= 0:
            return
        wait = nbytes * 8 / (self.rate_mbps * 1e6) - (self.clock() - began)
        if wait > 0 and self.halt.wait(wait):
            raise Halted("paused")


# ---- the uploader --------------------------------------------------------------------------

def _waiting_to_process(survey: Path, queue_auto: bool = True) -> bool:
    """The survey's copy waits for the survey queue (0.0.60,
    pipeline/queue.json): always while it is `processing`, and while it is
    `queued` only when automatic processing is on (`queue_auto`) -- process
    first, upload second (spec 6.4). With auto off a queued recording may
    wait for days, so it is copied meanwhile. Read directly (no robot_bridge
    import); a missing or unreadable file means not waiting, so it is copied
    as before."""
    try:
        raw = json.loads((Path(survey) / "pipeline" / "queue.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    if not isinstance(raw, dict):
        return False
    state = raw.get("state")
    return state == "processing" or (state == "queued" and queue_auto)


# The uplinks a recording is copied over (NetworkReport.in_use). Anything
# else -- lte, hotspot, unknown -- waits unless RECORDING_UPLOAD_OVER_LTE.
COPY_UPLINKS = ("wifi", "wired")


def uplink_wait_reason(report: Optional[dict], over_lte: bool = False) -> Optional[str]:
    """Why a copy must wait for the uplink, in plain words, or None when it
    may go: the uplink is wifi or wired, or `over_lte` allows any. No report
    yet (the first network read has not finished) counts as unknown."""
    if over_lte:
        return None
    kind = report.get("in_use") if isinstance(report, dict) else None
    if kind in COPY_UPLINKS:
        return None
    if kind == "lte":
        return "the robot is on LTE"
    if kind == "hotspot":
        return "the robot is on a hotspot"
    return "the robot's uplink is unknown"


class UplinkGate:
    """`blocked()` is True while recordings must not be copied over this
    uplink (uplink_wait_reason). Logs the reason once per change -- the wait
    is never silent -- and `reason` keeps it for anyone who asks. Called
    from the event loop and from the uploader's worker threads; it only
    reads the cached report."""

    def __init__(self, report: Callable[[], Optional[dict]], over_lte: bool = False) -> None:
        self._report = report
        self.over_lte = bool(over_lte)
        self.reason: Optional[str] = None
        self._said: Optional[str] = None
        self._lock = threading.Lock()

    def blocked(self) -> bool:
        try:
            report = self._report()
        except Exception:  # noqa: BLE001 -- an unreadable report is unknown
            report = None
        reason = uplink_wait_reason(report, self.over_lte)
        with self._lock:
            self.reason = reason
            if reason != self._said:
                self._said = reason
                if reason is None:
                    logger.info("recording upload: the uplink allows copying again")
                else:
                    logger.info("recording upload: waiting -- %s; recordings are copied only over WiFi "
                                "or wired (RECORDING_UPLOAD_OVER_LTE=true allows any uplink)", reason)
        return reason is not None


class RecordingUploader:
    """Copies every survey's recording to the server, in the background (module doc)."""

    def __init__(self, root: Path, client: RecordingClient, robot_id: str,
                 paused: Callable[[], bool], active: Callable[[], Optional[str]] = lambda: None,
                 rate_mbps: float = 0.0, interval_s: float = RESCAN_EVERY_S,
                 initial_delay_s: float = INITIAL_DELAY_S, backoff_min_s: float = BACKOFF_MIN_S,
                 backoff_max_s: float = BACKOFF_MAX_S, pause_poll_s: float = PAUSE_POLL_S,
                 on_copied: Optional[Callable[[str], None]] = None,
                 skip_survey_s: float = SKIP_SURVEY_S, disk_full_backoff_s: float = DISK_FULL_BACKOFF_S,
                 clock: Callable[[], float] = time.monotonic,
                 queue_auto: Callable[[], bool] = lambda: True,
                 copy_blocked: Callable[[], bool] = lambda: False) -> None:
        self.root = Path(root)
        # The uplink says no file bytes (UplinkGate.blocked: LTE, a hotspot,
        # unknown). Unlike `paused`, it holds only the copying: the re-check
        # of copies already on the server (one metadata GET each, no body)
        # goes on, so retention can still free them.
        self.copy_blocked = copy_blocked
        # Is the survey queue processing by itself (QueueSetting.auto)? Read
        # in a worker thread on every pass; any error reads as on (the default).
        self.queue_auto = queue_auto
        self.client = client
        self.robot_id = robot_id
        self.paused = paused
        self.active = active
        self.rate_mbps = rate_mbps
        self.interval_s = interval_s
        self.initial_delay_s = initial_delay_s
        self.backoff_min_s = backoff_min_s
        self.backoff_max_s = backoff_max_s
        self.pause_poll_s = pause_poll_s
        self.on_copied = on_copied
        self.skip_survey_s = skip_survey_s
        self.disk_full_backoff_s = disk_full_backoff_s
        self.clock = clock
        self._skip_until: Dict[str, float] = {}
        self._wake = asyncio.Event()
        self._backoff = 0.0
        self.last_error: Optional[str] = None
        self._uploading = 0

    @property
    def busy(self) -> bool:
        """A recording is being hashed or copied right now. False between
        files and while paused. (The survey queue does not wait for it: the
        copy pauses itself while a run goes.)"""
        return self._uploading > 0

    def _queue_auto(self) -> bool:
        try:
            return bool(self.queue_auto())
        except Exception:  # noqa: BLE001 -- a missing or broken setting means the default, on
            return True

    def poke(self) -> None:
        """Look again now (from the event loop's thread)."""
        self._wake.set()

    def _candidates(self) -> List[Path]:
        """Survey directories whose recording is here and not yet copied,
        newest first. Walks the disk: a worker thread."""
        retention = _retention()
        if not self.root.is_dir():
            return []
        now = time.time()
        auto = self._queue_auto()
        out = []
        for survey in self.root.iterdir():
            try:
                if not retention.is_survey_dir(survey):
                    continue
                marker = survey / "pipeline" / retention.RUNNING_FILE
                try:
                    if now - marker.stat().st_mtime < retention.RUNNING_STALE_S:
                        continue
                except OSError:
                    pass
                if _waiting_to_process(survey, auto):
                    continue
                files = retention.copy_files(survey)
                if files and not marker_matches_disk(survey, files):
                    out.append((retention._when(survey), survey))
            except OSError:
                continue
        return [s for _, s in sorted(out, key=lambda pair: pair[0], reverse=True)]

    def _reverify_all(self) -> Dict[str, str]:
        """reverify_marker for every survey whose recording is still here.
        Raises when the server cannot be asked (the pass backs off)."""
        retention = _retention()
        out: Dict[str, str] = {}
        if not self.root.is_dir():
            return out
        for survey in sorted(self.root.iterdir()):
            try:
                if not retention.is_survey_dir(survey) or not (survey / retention.COPIED_FILE).exists():
                    continue
                if not retention.copy_files(survey):
                    continue
            except OSError:
                continue
            try:
                out[survey.name] = reverify_marker(self.client, survey)
            except HttpError as exc:
                if not _other_site(exc):
                    raise
                # Copied while the robot was at another site: this site's key
                # may not ask about it. The marker is left to age, as when the
                # server cannot be asked, and the rest of the pass goes on.
                out[survey.name] = "other_site"
        return out

    def _copy_blocked(self) -> bool:
        try:
            return bool(self.copy_blocked())
        except Exception:  # noqa: BLE001 -- unsure about the uplink means no bytes
            return True

    def _held(self, survey: Path) -> bool:
        return bool(self.paused()) or self._copy_blocked() or self.active() == survey.name

    async def _watch(self, survey: Path, halt: threading.Event, stop: asyncio.Event) -> None:
        while not halt.is_set():
            if stop.is_set() or self._held(survey):
                halt.set()
                return
            await asyncio.sleep(self.pause_poll_s)

    async def upload_one(self, survey: Path, stop: asyncio.Event) -> str:
        """One survey; "copied", "nothing" or "halted". Raises RecordingError."""
        halt = threading.Event()
        watcher = asyncio.ensure_future(self._watch(survey, halt, stop))
        job = SurveyUpload(self.client, survey, self.robot_id, halt, self.rate_mbps)
        self._uploading += 1
        try:
            result = await asyncio.to_thread(job.run)
        except Halted:
            return "halted"
        except asyncio.CancelledError:
            halt.set()
            raise
        finally:
            self._uploading -= 1
            halt.set()
            watcher.cancel()
        if result == "copied" and job.sent_bytes:
            logger.info("recording upload: %s copied to the server (%.1f MB sent)", survey.name,
                        job.sent_bytes / 1e6)
        if result == "copied" and self.on_copied is not None:
            self.on_copied(survey.name)
        return result

    async def pass_once(self, stop: asyncio.Event) -> Dict[str, str]:
        """Every survey that needs copying, newest first, until paused or
        stopped. Raises RecordingError on the first failure (the caller backs off)."""
        done: Dict[str, str] = {}
        # Every marker asked of the server again first: a copy deleted there
        # must neither let retention free the recording nor stop its copy.
        await asyncio.to_thread(self._reverify_all)
        if self._copy_blocked():
            # Re-checked on any link; the bytes wait for WiFi or wired.
            return done
        for survey in await asyncio.to_thread(self._candidates):
            if stop.is_set() or self.paused() or self._copy_blocked():
                break
            if self.active() == survey.name or self._skip_until.get(survey.name, 0.0) > self.clock():
                continue
            try:
                result = await self.upload_one(survey, stop)
            except Unreachable:
                raise
            except RecordingError as exc:
                if isinstance(exc, HttpError) and not _survey_refusal(exc):
                    raise
                # This survey, not the server: a backend with no record of it
                # (404 no_survey), another robot's record (400), a manifest it
                # refuses, a file that changed or failed its sha256 twice.
                # Not retried in a loop: again after SKIP_SURVEY_S.
                self._skip_until[survey.name] = self.clock() + self.skip_survey_s
                logger.warning("recording upload: %s skipped for %.0f min: %s", survey.name,
                               self.skip_survey_s / 60, exc)
                done[survey.name] = "skipped"
                continue
            done[survey.name] = result
            if result == "halted":
                break
        return done

    async def _sleep(self, stop: asyncio.Event, seconds: float, wake: bool = True) -> None:
        if seconds <= 0 or stop.is_set():
            return
        waiters = [asyncio.ensure_future(stop.wait())]
        if wake:
            waiters.append(asyncio.ensure_future(self._wake.wait()))
        try:
            await asyncio.wait(waiters, timeout=seconds, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for waiter in waiters:
                waiter.cancel()

    async def run(self, stop: asyncio.Event) -> None:
        await self._sleep(stop, self.initial_delay_s, wake=False)
        while not stop.is_set():
            if self.paused():
                await self._sleep(stop, self.pause_poll_s, wake=False)
                continue
            self._wake.clear()
            try:
                await self.pass_once(stop)
            except RecordingError as exc:
                self._backoff = min(self.backoff_max_s, max(self.backoff_min_s, self._backoff * 2))
                if isinstance(exc, HttpError) and exc.status == 507:
                    # The server's disk is full: nothing will fit for a while.
                    self._backoff = max(self._backoff, self.disk_full_backoff_s)
                self.last_error = str(exc)
                logger.warning("recording upload: %s -- trying again in %.0f s", exc, self._backoff)
                await self._sleep(stop, self._backoff, wake=False)
                continue
            except Exception:  # noqa: BLE001 -- the uploader must keep going
                self._backoff = min(self.backoff_max_s, max(self.backoff_min_s, self._backoff * 2))
                logger.exception("recording upload: a pass failed -- trying again in %.0f s", self._backoff)
                await self._sleep(stop, self._backoff, wake=False)
                continue
            self._backoff = 0.0
            self.last_error = None
            if self.paused():
                continue
            if self._copy_blocked():
                await self._wait_for_uplink(stop)
                continue
            await self._sleep(stop, self.interval_s)

    async def _wait_for_uplink(self, stop: asyncio.Event) -> None:
        """Until the uplink allows copying again (then a pass at once) or
        `interval_s` passes (then a pass re-checks the copies again)."""
        deadline = self.clock() + self.interval_s
        while not stop.is_set() and self._copy_blocked() and self.clock() < deadline:
            await self._sleep(stop, self.pause_poll_s, wake=False)


# ---- fetch back --------------------------------------------------------------------------

def _server_files(status: dict) -> List[dict]:
    retention = _retention()
    if not isinstance(status, dict) or status.get("complete") is not True:
        raise RecordingError("the server has no complete copy of this recording")
    files = status.get("files")
    if not isinstance(files, list) or not files:
        raise RecordingError("the server's copy lists no files")
    out = []
    for f in files:
        if not isinstance(f, dict):
            raise RecordingError("the server's copy has a malformed file entry")
        rel, size, sha = f.get("path"), f.get("size"), f.get("sha256")
        if (not isinstance(rel, str) or not retention.copy_path_ok(rel) or type(size) is not int
                or size < 0 or not isinstance(sha, str) or len(sha) != 64):
            raise RecordingError(f"the server's copy has a file this robot will not write: {rel!r}")
        out.append({"path": rel, "size": size, "sha256": sha.lower()})
    return out


def bytes_to_fetch(survey: Path, status: dict) -> int:
    """How many more bytes a fetch of `status` into `survey` needs on disk
    (files not yet here, less what the staging area already holds)."""
    survey = Path(survey)
    need = 0
    for f in _server_files(status):
        if (survey / f["path"]).exists():
            continue
        part = survey / FETCH_DIR / f["path"]
        try:
            have = min(part.stat().st_size, f["size"])
        except OSError:
            have = 0
        need += f["size"] - have
    return need


def fetch_recording(client: RecordingClient, survey: Path, status: dict,
                    progress: Optional[Callable[[int, int], None]] = None,
                    halt: Optional[threading.Event] = None) -> int:
    """Fetch the server's copy of the recording into `survey` (module doc,
    FETCH BACK). Returns the bytes fetched. Blocking: a worker thread."""
    survey = Path(survey)
    halt = halt or threading.Event()
    files = _server_files(status)
    staging = survey / FETCH_DIR
    wanted = [f for f in files if not (survey / f["path"]).exists()]
    total = sum(f["size"] for f in wanted)
    done = 0
    fetched = 0
    for f in wanted:
        part = staging / f["path"]
        part.parent.mkdir(parents=True, exist_ok=True)
        for attempt in range(2):
            have = part.stat().st_size if part.exists() else 0
            if have > f["size"]:
                part.unlink()
                have = 0
            if progress:
                progress(done + have, total)
            with open(part, "ab") as out:
                while have < f["size"]:
                    if halt.is_set():
                        raise Halted("stopped")
                    end = min(have + CHUNK_BYTES, f["size"]) - 1
                    data = client.get_range(survey.name, f["path"], have, end, f["size"])
                    out.write(data)
                    have += len(data)
                    fetched += len(data)
                    if progress:
                        progress(done + have, total)
                out.flush()
                os.fsync(out.fileno())
            if sha256_file(part, halt) == f["sha256"]:
                break
            logger.warning("recording fetch %s: %s did not match the server's sha256%s", survey.name,
                           f["path"], "; fetching it again" if attempt == 0 else "")
            part.unlink()
        else:
            raise RecordingError(f"{f['path']} fetched from the server twice did not match its sha256")
        done += f["size"]
    # Every file whole and checked: into place, the bags' .mcap files last.
    for f in sorted(wanted, key=lambda item: item["path"].endswith(".mcap")):
        final = survey / f["path"]
        final.parent.mkdir(parents=True, exist_ok=True)
        os.replace(staging / f["path"], final)
    shutil.rmtree(staging, ignore_errors=True)
    # What is on the robot now is the server's copy: say so, so retention
    # may free it again (only if it is exactly that).
    local = _retention().copy_files(survey)
    by_path = {f["path"]: f for f in files if f["size"] > 0}
    if set(local) == set(by_path):
        hashes = file_hashes(survey, local, halt)
        if all(hashes[rel]["sha256"] == by_path[rel]["sha256"] and hashes[rel]["size"] == by_path[rel]["size"]
               for rel in local):
            write_marker(survey, client.base, [by_path[rel] for rel in sorted(local)])
    return fetched


class RecordingFetcher:
    """What the survey controller needs to process a recording the robot no
    longer has: is there a complete server copy, how much disk it needs, and
    the fetch itself (blocking; in a worker thread)."""

    def __init__(self, client: RecordingClient) -> None:
        self.client = client

    async def server_copy(self, survey_id: str) -> Optional[dict]:
        status = await asyncio.to_thread(self.client.status, survey_id)
        if not isinstance(status, dict) or status.get("complete") is not True:
            return None
        return status

    def bytes_needed(self, survey: Path, status: dict) -> int:
        return bytes_to_fetch(survey, status)

    def fetch(self, survey: Path, status: dict, progress: Callable[[int, int], None],
              halt: threading.Event) -> int:
        return fetch_recording(self.client, survey, status, progress, halt)


def build_recording_upload(config, survey_root: Path, paused: Callable[[], bool],
                           active: Callable[[], Optional[str]],
                           queue_auto: Callable[[], bool] = lambda: True,
                           copy_blocked: Callable[[], bool] = lambda: False):
    """(uploader or None, fetcher) for this bridge. The fetcher exists even
    with RECORDING_UPLOAD off: fetching back is the operator asking."""
    client = RecordingClient(config.cloud_api_url, config.cloud_api_key)
    fetcher = RecordingFetcher(client)
    if not getattr(config, "recording_upload", True):
        logger.warning("RECORDING_UPLOAD is off: survey recordings are not copied to the server, "
                       "so retention will never free one")
        return None, fetcher
    uploader = RecordingUploader(Path(survey_root), client, config.robot_id, paused, active,
                                 rate_mbps=getattr(config, "recording_upload_mbps", 0.0),
                                 queue_auto=queue_auto, copy_blocked=copy_blocked)
    return uploader, fetcher


__all__ = ["CHUNK_BYTES", "FETCH_DIR", "HttpError", "RecordingClient", "RecordingError", "RecordingFetcher",
           "RecordingUploader", "SurveyUpload", "Unreachable", "UplinkGate", "build_recording_upload",
           "bytes_to_fetch", "uplink_wait_reason",
           "fetch_recording", "file_hashes", "server_confirms", "urllib_transport", "write_marker"]
