"""The mission run log: a trace of every mission run, written by the bridge.

WHY
---
Until 2026-11-27 a run could only be analysed by hand: copy the rosbag a
hand-started recorder wrote, convert it, plot it. The recorder did not survive
a reboot, and runs were lost. Everything the analysis needed is something this
process already holds -- AMCL's pose, Nav2's ask, what the supervisor sent,
foot odometry, the controller, the plan, the walk score, the log lines -- so
the bridge writes it down itself, for every run, with nobody starting anything
(spec docs/superpowers/specs/2026-11-27-mission-run-log-design.md section 1).

WHAT IT WRITES
--------------
`<runs dir>/<run_id>/`, the files named in shared/schemas/run_trace.py:

    samples.csv  one row per 1/RUN_TRACE_HZ, header TRACE_COLUMNS; flushed ~1 s
    plans.jsonl  one TracePlan each time Nav2's plan changes
    legs.jsonl   one TraceLeg per nav goal (NavSupervisor.on_walk_score)
    log.txt      INFO+ lines from the nav/joy/mission loggers during the run
    meta.json    TraceMeta, rewritten at start, when video starts, at the end
    video/run_<camera>.mp4   run_video.py, when VIDEO_SOURCE=rtsp
    uploaded     marker: every file reached the cloud (or `abandoned`: the
                 cloud said it never will, HTTP 404/422)

The runs dir is BRIDGE_STATE_DIR/runs, else bridge_state's default dir + runs.

HOW IT KNOWS ABOUT RUNS
-----------------------
main.py wraps the RunReporter's publish callable: `run_started` begins a trace
and `run_ended` ends it. mission_executor.py is not touched.

WHAT IT MAY NOT DO
------------------
Slow or stop a walk. Sampling reads attributes only -- no await on nav, no
I/O beyond appending to open files -- and every fault is logged once per run
and swallowed. The files are written as the run goes, so a bridge restart
keeps what was recorded: on the next start recover_pending() marks the folder
`cut_short` and uploads it. Uploads retry with backoff while the cloud is
unreachable or refuses (an older backend without `trace/` answers 400), and
give up only on 404/422 like run_reporter. Retention: the last
KEEP_UPLOADED_RUNS uploaded folders are kept; a folder not yet uploaded is
deleted only when the disk falls under MIN_FREE_BYTES, oldest first, loudly.
"""
from __future__ import annotations

import asyncio
import csv
import json
import logging
import os
import re
import shutil
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from bridge_state import default_state_dir
from clock import utc_now
from cloud_auth import auth_headers

from shared.schemas.run_trace import (
    LEGS_FILE,
    LOG_FILE,
    META_FILE,
    PLANS_FILE,
    SAMPLES_FILE,
    TRACE_COLUMNS,
    TRACE_DIR,
    TRACE_FILES,
    TraceLeg,
    TraceMeta,
    TracePlan,
    run_video_name,
)

logger = logging.getLogger("robot_bridge.run_trace")

UPLOADED_MARKER = "uploaded"
ABANDONED_MARKER = "abandoned"
KEEP_UPLOADED_RUNS = 20
MIN_FREE_BYTES = 2 * 1024 ** 3
FLUSH_S = 1.0
# A pose older than this is "not known" in the trace (position_provider's
# "lost": 3x its 1 s stale limit).
POSE_STALE_S = 3.0
# Foot odometry older than this is "not known".
MEAS_STALE_S = 1.0
UPLOAD_BACKOFF_MIN_S = 5.0
UPLOAD_BACKOFF_MAX_S = 600.0
UPLOAD_TIMEOUT_S = 60.0
_GIVE_UP_STATUSES = frozenset({404, 422})
# The loggers whose lines go into log.txt (after "robot_bridge.").
LOG_PREFIXES = ("nav_", "joy_", "tight_spot", "mission_executor", "program_runner", "command_sender")
_RUN_ID_RE = re.compile(r"^(?!\.)[A-Za-z0-9_.-]{1,128}\Z")

StateSnapshot = Callable[[], Tuple[Optional[str], Optional[str], bool]]
# upload(run_id, rel path in the run store e.g. "trace/samples.csv", local path)
Uploader = Callable[[str, str, Path], None]


def default_runs_dir(bridge_state_dir: str) -> Path:
    base = Path(bridge_state_dir).expanduser() if bridge_state_dir else default_state_dir()
    return base / "runs"


def put_run_file(cloud_api_url: str, api_key: str, run_id: str, rel: str, path: Path,
                 timeout_s: float = UPLOAD_TIMEOUT_S) -> None:
    """PUTs one file to the run store, streamed from disk. Raises on any
    failure (HTTPError, URLError, OSError) so the caller keeps it queued."""
    if not cloud_api_url:
        raise urllib.error.URLError("no CLOUD_API_URL configured")
    url = f"{cloud_api_url.rstrip('/')}/runs/{run_id}/files/{rel}"
    size = path.stat().st_size
    with open(path, "rb") as body:
        request = urllib.request.Request(
            url, data=body, method="PUT",
            headers={"Content-Type": "application/octet-stream", "Content-Length": str(size),
                     **auth_headers(api_key)},
        )
        with urllib.request.urlopen(request, timeout=timeout_s) as response:
            response.read()


def _iso(dt) -> str:
    return dt.isoformat().replace("+00:00", "Z")


def _num(value, fmt: str = "{:.3f}") -> str:
    try:
        if value is None:
            return ""
        f = float(value)
        if f != f or f in (float("inf"), float("-inf")):
            return ""
        return fmt.format(f)
    except (TypeError, ValueError):
        return ""


def _write_json_atomic(path: Path, data: dict) -> None:
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, separators=(",", ":"))
    os.replace(tmp, path)


class _RunLogHandler(logging.Handler):
    """INFO+ lines from LOG_PREFIXES loggers, as `t\\tLEVEL\\tlogger\\tmessage`."""

    def __init__(self, fh, t_of: Callable[[], float]) -> None:
        super().__init__(logging.INFO)
        self._fh = fh
        self._t_of = t_of
        self.failed = False

    def _wanted(self, name: str) -> bool:
        if not name.startswith("robot_bridge."):
            return False
        short = name[len("robot_bridge."):]
        return short.startswith(LOG_PREFIXES)

    def emit(self, record: logging.LogRecord) -> None:
        if self.failed or not self._wanted(record.name):
            return
        try:
            message = record.getMessage()
            if record.exc_info and record.exc_info[1] is not None:
                message += f" | {record.exc_info[0].__name__}: {record.exc_info[1]}"
            message = message.replace("\r", "").replace("\n", " | ")
            self._fh.write(f"{self._t_of():.2f}\t{record.levelname}\t{record.name}\t{message}\n")
        except Exception:  # noqa: BLE001 -- a log line must never raise into its caller
            self.failed = True

    def flush(self) -> None:
        self.acquire()
        try:
            self._fh.flush()
        except Exception:  # noqa: BLE001
            pass
        finally:
            self.release()


class _ActiveRun:
    def __init__(self, run_id: str, folder: Path, meta: TraceMeta, t0: float) -> None:
        self.run_id = run_id
        self.folder = folder
        self.meta = meta
        self.t0 = t0
        self.samples_fh = None
        self.csv = None
        self.plans_fh = None
        self.legs_fh = None
        self.log_fh = None
        self.log_handler: Optional[_RunLogHandler] = None
        self.last_flush = t0
        self.last_plan_obj = None
        self.last_plan_key = None
        self.fwd_dropped_seen: Optional[int] = None
        self.faults = 0
        self.video_started: Dict[str, str] = {}

    def close_files(self) -> None:
        if self.log_handler is not None:
            logging.getLogger("robot_bridge").removeHandler(self.log_handler)
            self.log_handler = None
        for fh in (self.samples_fh, self.plans_fh, self.legs_fh, self.log_fh):
            if fh is not None:
                try:
                    fh.close()
                except Exception:  # noqa: BLE001
                    pass
        self.samples_fh = self.plans_fh = self.legs_fh = self.log_fh = None
        self.csv = None


class _Pending:
    """A finished folder waiting for the cloud."""

    def __init__(self, run_id: str, folder: Path) -> None:
        self.run_id = run_id
        self.folder = folder
        self.done: set = set()
        self.next_try = 0.0
        self.backoff = UPLOAD_BACKOFF_MIN_S
        self.failures = 0


class RunTracer:
    def __init__(self, config, link, supervisor, joy, state_snapshot: StateSnapshot,
                 uploader: Uploader, clock: Callable[[], float] = time.monotonic, *,
                 runs_dir: Optional[Path] = None, video=None, boot_id: Optional[str] = None,
                 wall_clock: Callable[[], object] = utc_now,
                 free_bytes: Optional[Callable[[Path], int]] = None) -> None:
        self._config = config
        self._link = link
        self._supervisor = supervisor
        self._joy = joy
        self._state = state_snapshot
        self._upload = uploader
        self._clock = clock
        self._wall = wall_clock
        self._video = video
        self._boot_id = boot_id
        self._hz = float(getattr(config, "run_trace_hz", 5.0))
        self.runs_dir = Path(runs_dir) if runs_dir is not None else default_runs_dir(
            getattr(config, "bridge_state_dir", ""))
        self._free_bytes = free_bytes or (lambda p: shutil.disk_usage(p).free)
        self._active: Optional[_ActiveRun] = None
        # Ended runs whose video still has to be stopped and meta finished.
        self._finishing: List[Tuple[_ActiveRun, Optional[str]]] = []
        self._pending: Dict[str, _Pending] = {}
        self._wake: Optional[asyncio.Event] = None
        if supervisor is not None:
            supervisor.on_walk_score = self._on_walk_score

    # -- runs starting and ending -----------------------------------------

    @property
    def active_run_id(self) -> Optional[str]:
        return self._active.run_id if self._active is not None else None

    @property
    def pending_run_ids(self) -> List[str]:
        return list(self._pending)

    def on_event(self, event) -> None:
        """Every RunEvent the reporter publishes. Never raises."""
        try:
            kind = getattr(event, "kind", None)
            if kind == "run_started":
                self._begin(event)
            elif kind == "run_ended":
                if self._active is not None and self._active.run_id == event.run_id:
                    self._end(event.at)
        except Exception:  # noqa: BLE001 -- the run must never notice the tracer
            logger.exception("run trace: handling %s failed", getattr(event, "kind", "?"))

    def _begin(self, event) -> None:
        run_id = event.run_id
        if not _RUN_ID_RE.match(run_id or ""):
            logger.warning("run trace: run id %r is not a safe folder name; not tracing it", run_id)
            return
        if self._active is not None:
            logger.warning("run trace: run %s started while %s was still traced; ending that one",
                           run_id, self._active.run_id)
            self._end(None)
        folder = self.runs_dir / run_id
        folder.mkdir(parents=True, exist_ok=True)
        meta = TraceMeta(
            run_id=run_id, robot_id=getattr(self._config, "robot_id", "") or "",
            site_id=getattr(self._config, "site_id", None) or None,
            map_id=getattr(self._config, "nav_map_id", None) or None,
            bridge_boot_id=self._boot_id, started_at=event.at, sample_hz=self._hz,
        )
        run = _ActiveRun(run_id, folder, meta, self._clock())
        try:
            run.samples_fh = open(folder / SAMPLES_FILE, "w", encoding="utf-8", newline="")
            run.csv = csv.writer(run.samples_fh, lineterminator="\n")
            run.csv.writerow(TRACE_COLUMNS)
            run.plans_fh = open(folder / PLANS_FILE, "w", encoding="utf-8")
            run.legs_fh = open(folder / LEGS_FILE, "w", encoding="utf-8")
            run.log_fh = open(folder / LOG_FILE, "w", encoding="utf-8")
            _write_json_atomic(folder / META_FILE, meta.model_dump(mode="json"))
        except Exception:
            run.close_files()
            raise
        run.log_handler = _RunLogHandler(run.log_fh, lambda: self._clock() - run.t0)
        logging.getLogger("robot_bridge").addHandler(run.log_handler)
        self._active = run
        logger.info("run trace: recording run %s in %s", run_id, folder)
        if self._video is not None:
            try:
                self._video.start(folder, run_id)
            except Exception:  # noqa: BLE001
                logger.exception("run trace: the run video could not start")

    def _end(self, ended_at: Optional[str]) -> None:
        run, self._active = self._active, None
        if run is None:
            return
        run.close_files()
        run.meta.ended_at = ended_at
        self._write_meta(run)
        self._finishing.append((run, ended_at))
        if self._wake is not None:
            self._wake.set()

    def _write_meta(self, run: _ActiveRun) -> None:
        try:
            _write_json_atomic(run.folder / META_FILE, run.meta.model_dump(mode="json"))
        except Exception:  # noqa: BLE001
            logger.exception("run trace: writing meta.json for %s failed", run.run_id)

    # -- sampling -----------------------------------------------------------

    def _fault(self, run: _ActiveRun, what: str) -> None:
        run.faults += 1
        if run.faults == 1:
            logger.exception("run trace: %s failed (logged once per run; the run is unaffected)", what)

    def sample(self) -> None:
        """One row, plus a plan line if Nav2's plan changed. Never raises."""
        run = self._active
        if run is None or run.csv is None:
            return
        try:
            now = self._clock()
            row = self._row(run, now)
            run.csv.writerow(row)
            run.meta.samples += 1
            self._plan(run, now)
            self._video_meta(run)
            if now - run.last_flush >= FLUSH_S:
                run.last_flush = now
                self.flush()
        except Exception:  # noqa: BLE001
            self._fault(run, "sampling")

    def _row(self, run: _ActiveRun, now: float) -> list:
        link, sup = self._link, self._supervisor
        t = now - run.t0
        row = {name: "" for name in TRACE_COLUMNS}
        row["t"] = f"{t:.2f}"
        try:
            row["at"] = _iso(self._wall())
        except Exception:  # noqa: BLE001
            self._fault(run, "the wall clock")
        if link is not None:
            try:
                pose = link.last_pose
                if pose is not None and now - pose.captured_at <= POSE_STALE_S:
                    row["x"], row["y"], row["yaw"] = _num(pose.x_m), _num(pose.y_m), _num(pose.yaw_rad)
                    row["cov_xy"] = _num(pose.cov_xy, "{:.5f}")
            except Exception:  # noqa: BLE001
                self._fault(run, "the pose")
            try:
                ask = link.last_cmd_vel
                stale_s = getattr(sup, "cmd_vel_stale_s", 0.3) if sup is not None else 0.3
                if ask is not None and now - ask.captured_at <= stale_s:
                    row["ask_vx"], row["ask_vy"], row["ask_wz"] = _num(ask.vx), _num(ask.vy), _num(ask.wz)
            except Exception:  # noqa: BLE001
                self._fault(run, "Nav2's ask")
            try:
                meas = link.body_velocity(now)
                if meas is not None and meas.age_s <= MEAS_STALE_S:
                    row["meas_vx"], row["meas_vy"], row["meas_wz"] = _num(meas.vx), _num(meas.vy), _num(meas.wz)
            except Exception:  # noqa: BLE001
                self._fault(run, "foot odometry")
            try:
                controller = link.last_controller
                row["controller"] = controller.name if controller is not None else ""
                row["goal_id"] = str(int(link.goal_seq or 0))
                row["goal_state"] = link.goal_state or ""
            except Exception:  # noqa: BLE001
                self._fault(run, "the goal")
        else:
            row["goal_id"] = "0"
        if sup is not None:
            try:
                sent = sup.last_sent
                if sent is not None:
                    row["sent_vx"], row["sent_vy"], row["sent_wz"] = (_num(v) for v in sent)
            except Exception:  # noqa: BLE001
                self._fault(run, "the sent velocity")
        try:
            state, owner, estop = self._state()
            row["state"] = state or ""
            row["control_owner"] = owner or ""
            row["estop"] = "1" if estop else "0"
        except Exception:  # noqa: BLE001
            self._fault(run, "the robot state")
        if self._joy is not None:
            try:
                total = int(self._joy.forward_dropped_total)
                seen = run.fwd_dropped_seen
                row["fwd_dropped"] = str(max(0, total - seen)) if seen is not None else "0"
                run.fwd_dropped_seen = total
            except Exception:  # noqa: BLE001
                self._fault(run, "the dropped forward asks")
        return [row[name] for name in TRACE_COLUMNS]

    def _plan(self, run: _ActiveRun, now: float) -> None:
        link = self._link
        if link is None or run.plans_fh is None:
            return
        path = link.last_nav_path
        if path is None or path is run.last_plan_obj:
            return
        run.last_plan_obj = path
        points = [(round(float(x), 3), round(float(y), 3)) for x, y in path.points]
        key = (path.goal, bool(path.planning_failed), tuple(points))
        if key == run.last_plan_key:
            return
        run.last_plan_key = key
        plan = TracePlan(t=round(now - run.t0, 2), goal_id=str(path.goal),
                         failed=bool(path.planning_failed), points=points)
        run.plans_fh.write(plan.model_dump_json() + "\n")

    def _video_meta(self, run: _ActiveRun) -> None:
        if self._video is None:
            return
        started = self._video.started_at()
        if started != run.video_started:
            run.video_started = dict(started)
            run.meta.video_started_at = dict(started)
            self._write_meta(run)

    def _on_walk_score(self, score) -> None:
        """NavSupervisor's per-goal walk score, as a legs.jsonl line. Never raises."""
        run = self._active
        if run is None or run.legs_fh is None:
            return
        try:
            t_end = self._clock() - run.t0
            fields = score.as_dict()
            link = self._link
            leg = TraceLeg(
                t_start=round(max(0.0, t_end - float(fields.get("duration_s") or 0.0)), 2),
                t_end=round(t_end, 2),
                goal_id=str(link.goal_seq) if link is not None else None,
                outcome=(link.goal_state if link is not None else None),
                line=score.line(), **fields,
            )
            run.legs_fh.write(leg.model_dump_json() + "\n")
            run.legs_fh.flush()
        except Exception:  # noqa: BLE001
            self._fault(run, "writing a leg")

    def flush(self) -> None:
        run = self._active
        if run is None:
            return
        for fh in (run.samples_fh, run.plans_fh):
            if fh is not None:
                try:
                    fh.flush()
                except Exception:  # noqa: BLE001
                    self._fault(run, "flushing")
        if run.log_handler is not None:
            run.log_handler.flush()

    # -- finishing, uploading, keeping --------------------------------------

    async def _finish(self, run: _ActiveRun, ended_at: Optional[str]) -> None:
        if self._video is not None:
            try:
                result = await asyncio.to_thread(self._video.stop)
            except Exception as exc:  # noqa: BLE001
                logger.exception("run trace: stopping the run video failed")
                result = {cam: {"started_at": None, "note": f"stopping failed: {exc}"}
                          for cam in getattr(self._video, "cameras", ())}
            for camera, info in (result or {}).items():
                if info.get("started_at"):
                    run.meta.video_started_at[camera] = info["started_at"]
                if info.get("note"):
                    run.meta.video_notes[camera] = info["note"]
            self._write_meta(run)
        self._queue(run.run_id, run.folder)
        logger.info("run trace: run %s recorded (%d samples), queued for upload",
                    run.run_id, run.meta.samples)

    def _queue(self, run_id: str, folder: Path) -> None:
        if run_id not in self._pending:
            self._pending[run_id] = _Pending(run_id, folder)
        if self._wake is not None:
            self._wake.set()

    def _files(self, folder: Path) -> List[Tuple[str, Path]]:
        out = [(f"{TRACE_DIR}/{name}", folder / name) for name in TRACE_FILES if (folder / name).is_file()]
        video_dir = folder / "video"
        if video_dir.is_dir():
            for camera in ("front", "back"):
                path = video_dir / run_video_name(camera)
                if path.is_file() and path.stat().st_size > 0:
                    out.append((f"video/{path.name}", path))
        return out

    async def upload_once(self, item: _Pending) -> bool:
        """Tries every file not yet sent. True when the folder is finished
        with (all sent, or the cloud refused the run for good)."""
        for rel, path in self._files(item.folder):
            if rel in item.done:
                continue
            try:
                await asyncio.to_thread(self._upload, item.run_id, rel, path)
            except urllib.error.HTTPError as exc:
                if exc.code in _GIVE_UP_STATUSES:
                    logger.warning("run trace: the cloud refused run %s with HTTP %d; keeping it on "
                                   "this device and no longer uploading it", item.run_id, exc.code)
                    self._mark(item.folder, ABANDONED_MARKER, f"HTTP {exc.code} on {rel}\n")
                    return True
                if exc.code == 413:
                    logger.warning("run trace: %s of run %s is over the cloud's size limit; skipped",
                                   rel, item.run_id)
                    item.done.add(rel)
                    continue
                self._failed(item, f"{rel}: HTTP {exc.code}")
                return False
            except Exception as exc:  # noqa: BLE001 -- unreachable, timeout, disk: retried
                self._failed(item, f"{rel}: {exc}")
                return False
            item.done.add(rel)
        self._mark(item.folder, UPLOADED_MARKER, _iso(self._wall()) + "\n")
        logger.info("run trace: run %s uploaded (%d files)", item.run_id, len(item.done))
        return True

    def _failed(self, item: _Pending, why: str) -> None:
        item.failures += 1
        item.next_try = self._clock() + item.backoff
        (logger.warning if item.failures in (1, 5) or item.failures % 20 == 0 else logger.debug)(
            "run trace: upload of run %s failed (%d so far, next try in %.0f s, kept on disk): %s",
            item.run_id, item.failures, item.backoff, why)
        item.backoff = min(item.backoff * 2, UPLOAD_BACKOFF_MAX_S)

    @staticmethod
    def _mark(folder: Path, name: str, text: str) -> None:
        try:
            (folder / name).write_text(text, encoding="utf-8")
        except Exception:  # noqa: BLE001
            logger.exception("run trace: could not write %s in %s", name, folder)

    async def upload_due(self) -> None:
        now = self._clock()
        for run_id, item in list(self._pending.items()):
            if item.next_try > now:
                continue
            if await self.upload_once(item):
                self._pending.pop(run_id, None)
                await asyncio.to_thread(self.prune)

    def _folders(self) -> List[Path]:
        try:
            return [p for p in self.runs_dir.iterdir() if p.is_dir() and not p.name.startswith(".")]
        except FileNotFoundError:
            return []

    def prune(self) -> None:
        """Keep the last KEEP_UPLOADED_RUNS finished folders; delete one not
        uploaded only under MIN_FREE_BYTES free, oldest first. Never raises."""
        try:
            active = self.active_run_id
            done, waiting = [], []
            for folder in self._folders():
                if folder.name == active:
                    continue
                marker = next((folder / m for m in (UPLOADED_MARKER, ABANDONED_MARKER)
                               if (folder / m).exists()), None)
                if marker is not None:
                    done.append((marker.stat().st_mtime, folder))
                else:
                    waiting.append(folder)
            done.sort()
            for _, folder in done[:max(0, len(done) - KEEP_UPLOADED_RUNS)]:
                shutil.rmtree(folder, ignore_errors=True)
            if not waiting:
                return
            waiting.sort(key=lambda p: p.stat().st_mtime)
            while waiting and self._free_bytes(self.runs_dir) < MIN_FREE_BYTES:
                victim = waiting.pop(0)
                logger.warning("run trace: under %d GB free; deleting run %s's log before it was "
                               "uploaded", MIN_FREE_BYTES // 1024 ** 3, victim.name)
                shutil.rmtree(victim, ignore_errors=True)
                self._pending.pop(victim.name, None)
        except Exception:  # noqa: BLE001
            logger.exception("run trace: pruning old run logs failed")

    def _recover_folder(self, folder: Path) -> bool:
        """Finalise one folder left by an earlier bridge. True to upload it."""
        meta_path = folder / META_FILE
        try:
            meta = TraceMeta.model_validate_json(meta_path.read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001
            logger.warning("run trace: %s has no readable meta.json; uploading what is there", folder.name)
            return True
        if meta.ended_at is None and not meta.cut_short:
            meta.cut_short = True
            try:
                with open(folder / SAMPLES_FILE, encoding="utf-8") as fh:
                    meta.samples = max(0, sum(1 for _ in fh) - 1)
            except OSError:
                pass
            if self._video is not None:
                remux = getattr(self._video, "finish_file", None)
                for camera in ("front", "back"):
                    path = folder / "video" / run_video_name(camera)
                    if remux is not None and path.is_file() and path.stat().st_size > 0:
                        note = remux(path)
                        if note:
                            meta.video_notes[camera] = note
            _write_json_atomic(meta_path, meta.model_dump(mode="json"))
            logger.warning("run trace: run %s was cut short by a bridge restart; its %d samples are "
                           "kept and uploaded", folder.name, meta.samples)
        return True

    async def recover_pending(self) -> None:
        """Queue every folder an earlier bridge left without `uploaded`,
        marking a run it never ended `cut_short`. Never raises."""
        try:
            folders = await asyncio.to_thread(self._folders)
            for folder in folders:
                if folder.name == self.active_run_id or folder.name in self._pending:
                    continue
                if (folder / UPLOADED_MARKER).exists() or (folder / ABANDONED_MARKER).exists():
                    continue
                if await asyncio.to_thread(self._recover_folder, folder):
                    self._queue(folder.name, folder)
            if self._pending:
                logger.info("run trace: %d earlier run log(s) waiting for upload: %s",
                            len(self._pending), ", ".join(self._pending))
            await asyncio.to_thread(self.prune)
        except Exception:  # noqa: BLE001
            logger.exception("run trace: recovering earlier run logs failed")

    # -- the loop -------------------------------------------------------------

    async def run(self, stop_event: asyncio.Event) -> None:
        """Recover, then sample at RUN_TRACE_HZ while a run is active and
        upload finished folders, until `stop_event`. Never raises."""
        self._wake = asyncio.Event()
        await self.recover_pending()
        period = 1.0 / self._hz
        next_upload = 0.0
        while not stop_event.is_set():
            try:
                self.sample()
                while self._finishing:
                    run, ended_at = self._finishing.pop(0)
                    await self._finish(run, ended_at)
                now = self._clock()
                if self._pending and (now >= next_upload or self._wake.is_set()):
                    self._wake.clear()
                    if self._active is None:
                        # Never compete with a run for the uplink or the disk.
                        await self.upload_due()
                    next_upload = now + 1.0
            except Exception:  # noqa: BLE001
                logger.exception("run trace loop failed; carrying on")
            try:
                await asyncio.wait_for(stop_event.wait(), timeout=period)
            except asyncio.TimeoutError:
                pass

    async def close(self) -> None:
        """The bridge is stopping: flush and close an active run's files
        (recover_pending finishes it on the next start) and stop the video
        copy without remuxing. Never raises."""
        try:
            run, self._active = self._active, None
            if run is not None:
                run.close_files()
                self._write_meta(run)
            if self._video is not None and getattr(self._video, "recording", False):
                stop_raw = getattr(self._video, "stop_without_remux", None)
                if stop_raw is not None:
                    await asyncio.to_thread(stop_raw)
        except Exception:  # noqa: BLE001
            logger.exception("run trace: closing failed")
