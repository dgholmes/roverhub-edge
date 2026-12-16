"""The cloud's map endpoints, as the survey pipeline uses them (stdlib only).

    POST /map-surveys                       the draft: cloud + track (+ moved layer)
    GET  /map-jobs/{job_id}                 the server's survey job, polled
    GET  /maps/{map_id}                     the stored SiteMap (floors, zones)
    GET  /maps/{map_id}/floors/{i}/{kind}   survey.json (the levelling), grid, track
    PUT  /maps/{map_id}/floors/{i}/planning the planning grid (raw PGM body)
    PUT  /maps/{map_id}/floors/{i}/moved    a re-run's moved list + points (multipart,
                                            ?frame=survey: the server levels them)
    POST /maps/{map_id}/floors/{i}/merges   a survey to ADD to the floor (raw cloud,
                                            track, moved layer, seed, gravity) -> 202
                                            {job, merge_id}; the job is the server's fit
    GET  .../merges/pending                 the floor's PendingMerge (404: none), its
                                            canvas in X-Origin-XY-M / X-Size-Cells /
                                            X-Resolution-M
    PUT  .../merges/{merge_id}/planning     the robot's planning grid of the survey's
                                            footprint, stamped with the fit it was built for

roverhub-backend/maps/router.py documents each. The device authenticates as
the bridge does (robot_bridge/cloud_auth.py): CLOUD_API_KEY as a Bearer token,
nothing when sign-in is off. urllib, like snapshots.py and audio_clips.py: the
bridge's venv has no requests/httpx, and nothing here needs more.

The survey upload is streamed from disk with its length declared up front: the
cloud is tens of MB and is never held in memory whole.
"""
from __future__ import annotations

import json
import os
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path
from typing import Callable, Dict, Iterator, List, Optional, Sequence, Tuple

_CHUNK = 256 * 1024
# Connection failures (not HTTP errors) are retried this many times in all.
ATTEMPTS = 3
RETRY_WAIT_S = 3.0


# What a failed map job could not do, by its kind (roverhub-backend maps/jobs.py).
JOB_FAILED_WHAT = {"survey": "make a map from the survey",
                   "merge_fit": "fit the survey onto the map",
                   "merge_apply": "add the survey to the map"}


class BackendError(RuntimeError):
    def __init__(self, message: str, status: Optional[int] = None,
                 detail: Optional[str] = None):
        super().__init__(message)
        self.status = status
        # The server's own sentence for an HTTP error (its `detail`), when it gave one.
        self.detail = detail


def describe_refusal(status: int, detail: str) -> str:
    """The server's own reason for a 401/403, with what to do about it."""
    if status == 401:
        return ("{} -- the cloud wants this robot's device key: set CLOUD_API_KEY to its entry "
                "in the backend's DEVICE_KEYS".format(detail or "no device key"))
    if status == 403 and "does not know which site" in detail:
        return "{} -- try again once the bridge has registered with the cloud".format(detail)
    if status == 403:
        return "{} -- check CLOUD_API_KEY and SITE_ID".format(detail or "refused")
    return detail


def parse_canvas(headers: Dict[str, str]) -> Optional[dict]:
    """The merge canvas from GET .../merges/pending's headers (X-Origin-XY-M
    "x,y", X-Size-Cells "cols,rows", X-Resolution-M), or None when any is
    missing or unreadable."""
    lower = {str(k).lower(): v for k, v in (headers or {}).items()}
    try:
        ox, oy = (float(v) for v in lower["x-origin-xy-m"].split(","))
        cols, rows = (int(v) for v in lower["x-size-cells"].split(","))
        resolution = float(lower["x-resolution-m"])
    except (KeyError, ValueError, AttributeError):
        return None
    if cols <= 0 or rows <= 0 or not resolution > 0:
        return None
    return {"origin_xy_m": [ox, oy], "size_cells": [cols, rows], "resolution_m": resolution}


def _detail(body: bytes) -> str:
    try:
        detail = json.loads(body.decode("utf-8")).get("detail")
    except (ValueError, AttributeError):
        return body.decode("utf-8", "replace")[:300]
    if isinstance(detail, dict):
        return str(detail.get("message") or detail)
    return str(detail)


class Multipart:
    """A multipart/form-data body streamed from text fields and files on disk."""

    def __init__(self, fields: Dict[str, str], files: Sequence[Tuple[str, Path, str, str]]):
        self.boundary = "roverhub-" + uuid.uuid4().hex
        self.parts: List[object] = []
        for name, value in fields.items():
            self.parts.append(self._head(name) + b"\r\n" + str(value).encode("utf-8") + b"\r\n")
        for name, path, filename, content_type in files:
            self.parts.append(self._head(name, filename, content_type) + b"\r\n")
            self.parts.append(Path(path))
            self.parts.append(b"\r\n")
        self.parts.append("--{}--\r\n".format(self.boundary).encode("ascii"))

    def _head(self, name: str, filename: Optional[str] = None, content_type: Optional[str] = None
              ) -> bytes:
        line = 'Content-Disposition: form-data; name="{}"'.format(name)
        if filename is not None:
            line += '; filename="{}"'.format(filename.replace('"', ""))
        head = "--{}\r\n{}\r\n".format(self.boundary, line)
        if content_type:
            head += "Content-Type: {}\r\n".format(content_type)
        return head.encode("utf-8")

    @property
    def content_type(self) -> str:
        return "multipart/form-data; boundary=" + self.boundary

    def __len__(self) -> int:
        return sum(os.path.getsize(p) if isinstance(p, Path) else len(p) for p in self.parts)

    def chunks(self, sent: Optional[Callable[[int], None]] = None) -> Iterator[bytes]:
        for part in self.parts:
            if isinstance(part, Path):
                with open(part, "rb") as handle:
                    while True:
                        chunk = handle.read(_CHUNK)
                        if not chunk:
                            break
                        if sent:
                            sent(len(chunk))
                        yield chunk
            else:
                if sent:
                    sent(len(part))
                yield part


class BackendClient:
    def __init__(self, base_url: str, api_key: str = "", timeout_s: float = 60.0,
                 upload_timeout_s: float = 900.0, sleep: Callable[[float], None] = time.sleep):
        if not base_url:
            raise BackendError("no cloud address: set CLOUD_API_URL (or CLOUD_MQTT_URL)")
        self.base = base_url.rstrip("/")
        self.api_key = api_key
        self.timeout_s = timeout_s
        self.upload_timeout_s = upload_timeout_s
        self.sleep = sleep

    # --- plumbing ---------------------------------------------------------

    def _headers(self, extra: Optional[Dict[str, str]] = None) -> Dict[str, str]:
        headers = {"Accept": "application/json"}
        if self.api_key:
            headers["Authorization"] = "Bearer " + self.api_key
        headers.update(extra or {})
        return headers

    def _url(self, path: str, query: Optional[Dict[str, str]] = None) -> str:
        url = self.base + path
        if query:
            url += "?" + urllib.parse.urlencode(query)
        return url

    def request(self, method: str, path: str, body=None, headers: Optional[Dict[str, str]] = None,
                timeout: Optional[float] = None, query: Optional[Dict[str, str]] = None,
                attempts: int = ATTEMPTS) -> Tuple[int, bytes]:
        """(status, body) of a 2xx answer. Raises BackendError for anything else:
        an HTTP error at once (with the server's detail), a connection failure
        after `attempts` tries. `body` may be bytes or a zero-argument callable
        returning a fresh iterable (for a retry)."""
        status, data, _ = self.request_with_headers(method, path, body, headers, timeout, query,
                                                    attempts)
        return status, data

    def request_with_headers(self, method: str, path: str, body=None,
                             headers: Optional[Dict[str, str]] = None,
                             timeout: Optional[float] = None,
                             query: Optional[Dict[str, str]] = None,
                             attempts: int = ATTEMPTS) -> Tuple[int, bytes, Dict[str, str]]:
        """request(), with the answer's headers (names as the server sent them)."""
        url = self._url(path, query)
        last: Optional[Exception] = None
        for attempt in range(attempts):
            data = body() if callable(body) else body
            request = urllib.request.Request(url, data=data, method=method,
                                             headers=self._headers(headers))
            try:
                with urllib.request.urlopen(request, timeout=timeout or self.timeout_s) as answer:
                    return answer.status, answer.read(), dict(answer.headers.items())
            except urllib.error.HTTPError as error:
                detail = _detail(error.read())
                reason = describe_refusal(error.code, detail)
                raise BackendError("the cloud answered {} to {} {}: {}".format(
                    error.code, method, path, reason), error.code, detail or None) from None
            except (urllib.error.URLError, OSError) as error:
                last = error
                if attempt + 1 < attempts:
                    self.sleep(RETRY_WAIT_S * (attempt + 1))
        reason = getattr(last, "reason", last)
        raise BackendError("could not reach the cloud at {}: {}".format(self.base, reason))

    def get_json(self, path: str):
        _, body = self.request("GET", path)
        return json.loads(body.decode("utf-8"))

    # --- the map endpoints ------------------------------------------------

    def post_survey(self, fields: Dict[str, str], files: Sequence[Tuple[str, Path, str, str]],
                    sent: Optional[Callable[[int, int], None]] = None) -> dict:
        """POST /map-surveys; the job record (202). `sent(bytes_so_far, total)`."""
        form = Multipart(fields, files)
        total = len(form)
        so_far = [0]

        def tick(n: int) -> None:
            so_far[0] += n
            if sent:
                sent(so_far[0], total)

        def fresh():
            so_far[0] = 0
            return form.chunks(tick)

        _, body = self.request("POST", "/map-surveys", body=fresh,
                               headers={"Content-Type": form.content_type,
                                        "Content-Length": str(total)},
                               timeout=self.upload_timeout_s)
        return json.loads(body.decode("utf-8"))

    def _multipart_post(self, path: str, fields: Dict[str, str],
                        files: Sequence[Tuple[str, Path, str, str]],
                        sent: Optional[Callable[[int, int], None]] = None) -> dict:
        form = Multipart(fields, files)
        total = len(form)
        so_far = [0]

        def tick(n: int) -> None:
            so_far[0] += n
            if sent:
                sent(so_far[0], total)

        def fresh():
            so_far[0] = 0
            return form.chunks(tick)

        _, body = self.request("POST", path, body=fresh,
                               headers={"Content-Type": form.content_type,
                                        "Content-Length": str(total)},
                               timeout=self.upload_timeout_s)
        return json.loads(body.decode("utf-8"))

    # --- adding a survey to a floor (0.0.57) ----------------------------------
    #
    # roverhub-backend maps/merge_routes.py. The upload carries only the merge's
    # own fields (survey_id, kind, seed, seed_radius_m, g_new_raw, g_base_raw,
    # parent_survey_id, lidar_mount): any other is refused (400).

    def _merges(self, map_id: str, floor: int) -> str:
        return "/maps/{}/floors/{}/merges".format(urllib.parse.quote(map_id, safe=""), int(floor))

    def post_merge(self, map_id: str, floor: int, fields: Dict[str, str],
                   files: Sequence[Tuple[str, Path, str, str]],
                   sent: Optional[Callable[[int, int], None]] = None) -> dict:
        """POST .../merges, streamed like post_survey: {"job": {...}, "merge_id"} (202).
        The job is the server's fit (`merge_fit`); poll it with wait_job."""
        return self._multipart_post(self._merges(map_id, floor), fields, files, sent)

    def get_pending_merge(self, map_id: str, floor: int) -> Optional[dict]:
        """The floor's PendingMerge, or None (404: no survey is waiting). Its
        `canvas` -- added here, from the answer's headers -- is the canvas Apply
        will use: {"origin_xy_m": [x, y], "size_cells": [cols, rows],
        "resolution_m": r}, or None when the server sent none (a refused fit
        has no canvas)."""
        try:
            _, body, headers = self.request_with_headers("GET", self._merges(map_id, floor) + "/pending")
        except BackendError as error:
            if error.status == 404:
                return None
            raise
        pending = json.loads(body.decode("utf-8"))
        pending["canvas"] = parse_canvas(headers)
        return pending

    def put_merge_planning(self, map_id: str, floor: int, merge_id: str, pgm: bytes, *,
                           origin_xy_m: Sequence[float], resolution_m: float,
                           T_map_survey: Sequence[float]) -> dict:
        """PUT .../merges/{merge_id}/planning: the PGM, where it sits (its
        min-corner origin, on the floor's cells, and its cell size) and the
        fit it was built for -- the pending merge's T_map_survey, 16 row-major
        numbers sent exactly as read (repr round-trips a float), since the
        server compares them to 1e-9. 422: cells past the canvas; 409: another
        fit, or the merge is stale or replaced; 404: no such merge."""
        stamp = ",".join(repr(float(v)) for v in T_map_survey)
        _, body = self.request(
            "PUT", "{}/{}/planning".format(self._merges(map_id, floor),
                                           urllib.parse.quote(merge_id, safe="")),
            body=pgm, headers={"Content-Type": "image/x-portable-graymap"},
            query={"origin_x_m": repr(float(origin_xy_m[0])), "origin_y_m": repr(float(origin_xy_m[1])),
                   "resolution_m": repr(float(resolution_m)), "T_map_survey": stamp})
        return json.loads(body.decode("utf-8"))

    def get_job(self, job_id: str) -> dict:
        return self.get_json("/map-jobs/" + urllib.parse.quote(job_id, safe=""))

    def wait_job(self, job_id: str, timeout_s: float, poll_s: float = 2.0,
                 on_update: Optional[Callable[[dict], None]] = None,
                 clock: Callable[[], float] = time.monotonic) -> dict:
        """Poll until the job succeeds (its record) or fails (BackendError
        carrying the job's own error)."""
        deadline = clock() + timeout_s
        while True:
            job = self.get_job(job_id)
            if on_update:
                on_update(job)
            status = job.get("status")
            if status == "succeeded":
                return job
            if status == "failed":
                raise BackendError("the cloud could not {}: {}".format(
                    JOB_FAILED_WHAT.get(job.get("kind"), JOB_FAILED_WHAT["survey"]),
                    job.get("error") or "no reason given"))
            if clock() > deadline:
                raise BackendError("the cloud's {} job {} did not finish in {:.0f} min "
                                   "(last stage: {})".format(job.get("kind") or "survey", job_id,
                                                             timeout_s / 60,
                                                             job.get("stage") or job.get("status")))
            self.sleep(poll_s)

    def get_map(self, map_id: str) -> Optional[dict]:
        try:
            return self.get_json("/maps/" + urllib.parse.quote(map_id, safe=""))
        except BackendError as error:
            if error.status == 404:
                return None
            raise

    def get_artifact(self, map_id: str, floor: int, kind: str) -> bytes:
        _, body = self.request("GET", "/maps/{}/floors/{}/{}".format(
            urllib.parse.quote(map_id, safe=""), int(floor), kind))
        return body

    def put_planning(self, map_id: str, floor: int, pgm: bytes) -> dict:
        _, body = self.request("PUT", "/maps/{}/floors/{}/planning".format(
            urllib.parse.quote(map_id, safe=""), int(floor)), body=pgm,
            headers={"Content-Type": "image/x-portable-graymap"})
        return json.loads(body.decode("utf-8"))

    def put_moved(self, map_id: str, floor: int, moved_json: Path, moved_pcd: Path,
                  frame: str = "survey") -> dict:
        """PUT .../moved as multipart: the moved list and its points, which
        REPLACE the floor's moved.pcd. frame=survey: both are in the frame of
        the cloud sent with the survey, and the server carries them through the
        levelling it gave that survey (survey.json) -- the device never
        re-implements the rotation."""
        form = Multipart({}, [("moved", Path(moved_json), "moved.json", "application/json"),
                              ("moved_cloud", Path(moved_pcd), "moved.pcd", "application/octet-stream")])
        _, body = self.request("PUT", "/maps/{}/floors/{}/moved".format(
            urllib.parse.quote(map_id, safe=""), int(floor)), body=lambda: form.chunks(),
            headers={"Content-Type": form.content_type, "Content-Length": str(len(form))},
            query={"frame": frame})
        return json.loads(body.decode("utf-8"))

    # --- the survey replay endpoints ----------------------------------------
    #
    # roverhub-backend/surveys/router.py. Order matters there: the record
    # first, then a take, then the take's files -- a take for a survey with no
    # record, or a file for a take nobody declared, is 404.

    def _put_json(self, path: str, doc: dict) -> dict:
        data = json.dumps(doc, allow_nan=False).encode("utf-8")
        _, body = self.request("PUT", path, body=data,
                               headers={"Content-Type": "application/json"})
        return json.loads(body.decode("utf-8"))

    def put_survey(self, record: dict) -> dict:
        """PUT /surveys/{survey_id}: the SurveyRecord. The backend holds a
        device key to its own robot and site: record's robot_id and site_id
        must be this device's ROBOT_ID and SITE_ID."""
        return self._put_json("/surveys/" + urllib.parse.quote(record["survey_id"], safe=""),
                              record)

    def put_take(self, survey_id: str, take: dict) -> dict:
        """PUT /surveys/{survey_id}/takes/{take_id}: the ReplayTake (take.json)."""
        return self._put_json("/surveys/{}/takes/{}".format(
            urllib.parse.quote(survey_id, safe=""), urllib.parse.quote(take["take_id"], safe="")),
            take)

    def put_take_file(self, survey_id: str, take_id: str, name: str, path: Path) -> dict:
        """PUT .../takes/{take_id}/files/{name}: the file's raw bytes, streamed
        from disk with its length declared up front (paths.json runs to MB)."""
        path = Path(path)

        def chunks() -> Iterator[bytes]:
            with open(path, "rb") as handle:
                while True:
                    chunk = handle.read(_CHUNK)
                    if not chunk:
                        return
                    yield chunk

        _, body = self.request("PUT", "/surveys/{}/takes/{}/files/{}".format(
            urllib.parse.quote(survey_id, safe=""), urllib.parse.quote(take_id, safe=""),
            urllib.parse.quote(name, safe="")), body=chunks,
            headers={"Content-Type": "application/json" if name.endswith(".json")
                     else "application/octet-stream",
                     "Content-Length": str(os.path.getsize(path))},
            timeout=self.upload_timeout_s)
        return json.loads(body.decode("utf-8"))
