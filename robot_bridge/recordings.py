"""Survey recordings on this device, for the console (schema 0.0.29).

Until 0.0.29 the only way to see what a robot still held in <SURVEY_ROOT>, keep
a recording for good, or free its disk was SSH. Now:

  * the registration carries `recordings` (BridgeRegistration.recordings:
    newest first, at most MAX_KEPT_RECORDINGS) and `disk_free_gb`, from
    `scan` and `disk_free_gb` here. RecordingsWatcher re-scans every
    RESCAN_EVERY_S and whenever main pokes it (a survey or recording command
    finished, the survey's state changed), off the event loop, and
    re-publishes the registration only when the answer changed;
  * SET_SURVEY_KEEP writes or removes the survey's KEEP file, which the
    pipeline's retention (survey_pipeline/retention.py) already honours;
  * DELETE_SURVEY_RECORDING removes the RECORDING -- bag/, cameras/ (and any
    *_cameras/), map.pcd and pipeline/rebuild/ -- and keeps the RESULTS
    (the rest of pipeline/) and survey.json, so the survey stays listed, with
    has_bag false. The map in the cloud is untouched. Refused
    REJECTED_SURVEY_ACTIVE for the survey being started, recorded, saved or
    processed (the controller's, or another process's: a fresh
    pipeline/.running), with nothing removed.

What a survey directory is, how old a survey is, how big a path is and what
counts as the recording are retention's rules, used from there, not copied;
whether the lidar bag is still here is survey_controller.has_recording's, the
rule REPROCESS_SURVEY refuses by. Everything here is stdlib (survey_pipeline's
package import pulls in neither numpy nor the map tools; the bridge already
imports it for the pipeline).

A survey listed as a "recording" may have no bag any more: retention or a
delete took it, and its results remain. That is what has_bag says, and why the
backend refuses REPROCESS_SURVEY for a survey listed without one.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import shutil
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, List, Optional, Tuple

from survey_controller import SurveyRejected, _disk_free_gb, has_recording, plain_survey_id

logger = logging.getLogger("robot_bridge.recordings")

# shared/schemas/bridge_status.MAX_KEPT_RECORDINGS (0.0.29), not imported: a
# device whose shared/ lags must still start.
MAX_KEPT_RECORDINGS = 20
# How often the watcher looks again without being poked.
RESCAN_EVERY_S = 30.0

_retention_module = None


def _retention():
    """survey_pipeline.retention -- appended to sys.path, as
    survey_controller.load_survey_pipeline does, so nothing in it can shadow
    a bridge module."""
    global _retention_module
    if _retention_module is None:
        edge_root = str(Path(__file__).resolve().parent.parent)
        if edge_root not in sys.path:
            sys.path.append(edge_root)
        from survey_pipeline import retention  # type: ignore[import-not-found]

        _retention_module = retention
    return _retention_module


def _running(survey: Path, now: Optional[float] = None) -> bool:
    """A pipeline run holds this survey now (retention's own marker, as
    retention reads it): the bridge's, or the CLI's."""
    retention = _retention()
    now = time.time() if now is None else now
    try:
        return now - (survey / "pipeline" / retention.RUNNING_FILE).stat().st_mtime < retention.RUNNING_STALE_S
    except OSError:
        return False


def _has_cameras(survey: Path) -> bool:
    return (survey / "cameras").exists() or any(p.is_dir() for p in survey.glob("*_cameras"))


def _survey_doc(survey: Path) -> dict:
    """survey.json as a dict; {} when it is missing, unreadable or not an object."""
    try:
        doc = json.loads((survey / "survey.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return doc if isinstance(doc, dict) else {}


def _started_at(doc: dict, when: float) -> str:
    started = doc.get("started_at")
    if isinstance(started, str) and started:
        return started
    return datetime.fromtimestamp(when, tz=timezone.utc).isoformat()


# KeptRecording.name is capped at 80 characters (StartSurveyParams.name's cap).
_MAX_NAME_CHARS = 80


def _name(doc: dict) -> Optional[str]:
    """The survey's name as the operator gave it (survey.json `name`), or None."""
    name = doc.get("name")
    if isinstance(name, str) and name.strip():
        return name.strip()[:_MAX_NAME_CHARS]
    return None


def _duration_s(doc: dict) -> Optional[float]:
    """How long the survey recorded (survey.json `elapsed_s`, written at Stop),
    or None: not written (a survey cut short by a restart), or not a sane
    number -- one bad survey.json must not make the whole registration
    invalid."""
    value = doc.get("elapsed_s")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    if math.isnan(value) or math.isinf(value) or value < 0:
        return None
    return value


def _when(survey: Path) -> float:
    try:
        return _retention()._when(survey)
    except OSError:
        return 0.0


# KeptRecording.error is capped at 300 characters.
_MAX_ERROR_CHARS = 300


def _queue_state(root: Path, survey_id: str) -> Tuple[str, Optional[str], Optional[str], Optional[str]]:
    """(state, queued_at, map_id, error) from the survey's queue file;
    ("none", None, None, None) when there is none or it cannot be read."""
    from survey_queue import QueueStore

    entry = QueueStore(root).read(survey_id)
    if entry is None:
        return "none", None, None, None
    error = entry.error[:_MAX_ERROR_CHARS] if isinstance(entry.error, str) else None
    return entry.state, entry.queued_at, entry.map_id, error


def _queue_positions(root: Path) -> dict:
    """{survey_id: 1-based place} for every queued recording, in the order
    the queue runner takes them (QueueStore.waiting: moved-to-front first,
    then oldest)."""
    from survey_queue import QueueStore

    return {e.survey_id: i for i, e in enumerate(QueueStore(root).waiting(), start=1)}


def scan(root: Path, active: Optional[str] = None, limit: int = MAX_KEPT_RECORDINGS) -> List[dict]:
    """The surveys under `root`, newest first, at most `limit`, each as
    KeptRecording's fields. `active`: the survey the controller is starting,
    recording, saving or processing (marked `processing`). Walks the disk:
    call it off the event loop.

    0.0.60's waiting list: `name` and `duration_s` from survey.json, and
    `queue_position` (1-based, the runner's order) for a queued recording.
    Each is None when unknown."""
    root = Path(root)
    if not root.is_dir():
        return []
    retention = _retention()
    positions = _queue_positions(root)
    now = time.time()
    dated = sorted(((_when(p), p.name, p) for p in root.iterdir() if retention.is_survey_dir(p)), reverse=True)
    # Recordings in the processing queue are always listed (the console must
    # see what is waiting); the rest fill what is left of `limit`, newest first.
    held = [d for d in dated if _queue_state(root, d[1])[0] in ("queued", "processing")][:limit]
    chosen = {d[1] for d in held}
    rest = [d for d in dated if d[1] not in chosen][:max(0, limit - len(held))]
    out: List[dict] = []
    for when, name, survey in sorted(held + rest, reverse=True):
        try:
            queue_state, queued_at, map_id, error = _queue_state(root, name)
            doc = _survey_doc(survey)
            out.append({
                "survey_id": name,
                "bytes": int(retention._size(survey)),
                "has_bag": has_recording(survey),
                "has_cameras": _has_cameras(survey),
                "keep": (survey / retention.KEEP_FILE).exists(),
                "processing": name == active or _running(survey, now),
                "started_at": _started_at(doc, when),
                "queue_state": queue_state,
                "queued_at": queued_at,
                "map_id": map_id,
                "error": error,
                "name": _name(doc),
                "duration_s": _duration_s(doc),
                "queue_position": positions.get(name) if queue_state == "queued" else None,
            })
        except OSError:
            # Gone mid-scan (retention ran): the next scan has the truth.
            continue
    return out


def disk_free_gb(root: Path) -> float:
    """Free space where recordings are kept, in GB (the nearest existing
    parent's filesystem while `root` does not exist yet)."""
    return float(_disk_free_gb(Path(root)))


def _survey_dir(root: Path, survey_id: str) -> Path:
    if not plain_survey_id(survey_id):
        raise SurveyRejected("REJECTED_INVALID_PARAMS",
                             f"survey_id {survey_id!r} is not a plain name (letters, digits, '_', '.', '-')")
    sdir = Path(root) / survey_id
    if not sdir.is_dir():
        raise SurveyRejected("REJECTED_SURVEY_UNKNOWN", f"this robot has no survey {survey_id!r}")
    return sdir


def set_keep(root: Path, survey_id: str, keep: bool) -> None:
    """Write (keep) or remove the survey's KEEP file; either is idempotent.
    The survey directory is fsynced after, so the change survives a power cut
    (retention reads KEEP to decide what it may delete)."""
    import site_choice  # its fsync_directory: one copy of it

    sdir = _survey_dir(root, survey_id)
    marker = sdir / _retention().KEEP_FILE
    if keep:
        marker.touch(exist_ok=True)
    else:
        marker.unlink(missing_ok=True)
    site_choice.fsync_directory(str(sdir))


def recording_parts(survey: Path) -> List[Path]:
    """What DELETE_SURVEY_RECORDING removes from `survey`: retention's
    recording, plus map.pcd and pipeline/rebuild/ whole -- and a window's
    pipeline/rebuild-<start>-<end>/ (tail recovery) the same -- even before the
    slim copy exists, since the operator asked for exactly this. A window's
    pipeline/window-<start>-<end>/ (its kept cloud and track, for the merge's
    planning grid) is a result, and stays."""
    parts = set(_retention().recording_paths(survey))
    parts |= {p for p in (survey / "pipeline").glob("rebuild-*") if p.is_dir()}
    parts |= {survey / "bag", survey / "cameras", survey / "map.pcd", survey / "pipeline" / "rebuild",
              # a fetch back from the server cut off (recording_upload.FETCH_DIR)
              survey / "pipeline" / "recording_fetch"}
    present = [p for p in parts if p.exists() or p.is_symlink()]
    # pipeline/rebuild/map.pcd goes with pipeline/rebuild/: never both.
    return sorted(p for p in present if not any(other in p.parents for other in present))


def delete_recording(root: Path, survey_id: str, active: Optional[str] = None) -> int:
    """Remove the survey's recording, keep its results and survey.json, and
    return the bytes freed (0 when there was nothing left to remove). Refused
    for `active` and for a survey a pipeline run holds, before anything is
    touched. Walks and deletes on disk: call it off the event loop."""
    sdir = _survey_dir(root, survey_id)
    if survey_id == active or _running(sdir):
        raise SurveyRejected("REJECTED_SURVEY_ACTIVE",
                             f"survey {survey_id!r} is being recorded or processed -- its recording "
                             "can be deleted once that is done")
    size = _retention()._size
    freed = 0
    failed: List[str] = []
    for part in recording_parts(sdir):
        before = 0 if part.is_symlink() else size(part)
        try:
            if part.is_dir() and not part.is_symlink():
                shutil.rmtree(part)
            else:
                part.unlink()
        except OSError as exc:
            logger.error("recordings: could not delete %s: %s", part, exc)
            failed.append(part.name)
        left = size(part) if part.exists() and not part.is_symlink() else 0
        freed += max(0, before - left)
    if failed:
        raise OSError(f"could not delete all of survey {survey_id!r}'s recording ({', '.join(failed)}); "
                      f"{freed} bytes were freed")
    return freed


class RecordingsWatcher:
    """Keeps the registration's `recordings` and `disk_free_gb` current:
    scans at start, every `interval_s`, and on `poke()`, each scan in a
    worker thread; calls `on_change(recordings, disk_free_gb)` on the event
    loop only when the answer differs from the last one. Free disk is
    rounded to 0.1 GB, so the bytes a log writes do not re-publish."""

    def __init__(self, root: Path, active: Callable[[], Optional[str]],
                 on_change: Callable[[List[dict], Optional[float]], None],
                 interval_s: float = RESCAN_EVERY_S,
                 disk_free: Callable[[Path], float] = disk_free_gb) -> None:
        self._root = Path(root)
        self._active = active
        self._on_change = on_change
        self._interval_s = interval_s
        self._disk_free = disk_free
        self._wake = asyncio.Event()
        self._last: Optional[Tuple[List[dict], Optional[float]]] = None

    def poke(self) -> None:
        """Look again now (on the event loop's thread)."""
        self._wake.set()

    def _scan(self, active: Optional[str]) -> Tuple[List[dict], Optional[float]]:
        found = scan(self._root, active)
        try:
            free: Optional[float] = round(max(0.0, float(self._disk_free(self._root))), 1)
        except (OSError, ValueError, TypeError):
            free = None
        return found, free

    async def scan_once(self) -> bool:
        """One scan; True when it changed the answer (and on_change ran)."""
        answer = await asyncio.to_thread(self._scan, self._active())
        if answer == self._last:
            return False
        self._last = answer
        self._on_change(*answer)
        return True

    async def run(self, stop: asyncio.Event) -> None:
        while not stop.is_set():
            self._wake.clear()
            try:
                await self.scan_once()
            except Exception:  # noqa: BLE001 -- the watcher must keep going
                logger.exception("recordings: scanning %s failed", self._root)
            stopped = asyncio.ensure_future(stop.wait())
            woken = asyncio.ensure_future(self._wake.wait())
            try:
                await asyncio.wait({stopped, woken}, timeout=self._interval_s,
                                   return_when=asyncio.FIRST_COMPLETED)
            finally:
                for waiter in (stopped, woken):
                    waiter.cancel()


__all__ = ["MAX_KEPT_RECORDINGS", "RESCAN_EVERY_S", "RecordingsWatcher", "delete_recording", "disk_free_gb",
           "recording_parts", "scan", "set_keep"]
