"""How long a survey's files stay on the robot.

A survey leaves two kinds of files in `<SURVEY_ROOT>/<survey_id>/`:

  the RECORDING   bag/ (the lidar bag: ~3 MB/s, so ~1.1 GB for a 6-minute
                  survey), cameras/ (the optional camera bag: ~455 MB/min more),
                  FAST-LIO2's map.pcd, and the rebuilt one
                  (pipeline/rebuild/map.pcd, rebuild.py). Needed to redo the
                  whole run.
  the RESULTS     pipeline/: the cloud as x,y,z, the path, the moved list and
                  counts.npz (~40-60 MB together). Enough to re-run FIND_MOVING
                  at another sensitivity, which only re-judges the counts.

THE RULE CHANGED AGAIN ON 2026-12-16 (operator): NOTHING DELETES ORIGINALS
AUTOMATICALLY. Every survey is an asset. After a processed survey the pipeline
only checks the disk (disk_check): below SURVEY_MIN_FREE_KEEP_GB (40) free it
warns, in the survey's result, and deletes nothing. The deletion below is run
only by a person: `python -m survey_pipeline retention --delete` (without
--delete it reports what could be freed) or the console's Delete recording.
The survey controller's SURVEY_MIN_FREE_GB still refuses a new survey when
the disk is truly full.

What follows is the rule `--delete` applies (from 2026-12-10).

THE RULE CHANGED ON 2026-12-10 (operator). Until then the robot kept the
recordings of the newest 5 surveys within 30 GB and deleted the rest, copy or
no copy -- and so deleted the 11-29 PictSquare 2F survey's lidar bag, which
then could never be processed again. Now a recording is copied to the server
first (robot_bridge/recording_upload.py), and the rule, applied after every
processed survey (and by `python -m survey_pipeline retention`), is:

  1. a recording is deleted ONLY when the survey holds RECORDING_COPIED -- the
     uploader writes it once the server confirmed every file complete with
     the same sha256 -- whose `verified_at` is less than
     RECORDING_VERIFY_MAX_AGE_S (3600) old, and every recording file still
     on the robot is listed in it with the same size. The server copy can be
     deleted (DELETE /surveys/{id}/recording), so the marker alone proves
     nothing for long: the uploader asks the server again every rescan (10
     min) and refreshes `verified_at`, or removes the marker when the server
     no longer has the copy (and copies it again). Just before deleting,
     retention asks the server itself when it can (`verify`, the pipeline's
     cloud client); a server that does not confirm, or cannot be asked,
     keeps the recording. Then only the files the marker lists are deleted
     (plus the rebuilt pipeline/rebuild/*.pcd, made from the bag);
  2. and only while the disk's free space is below SURVEY_MIN_FREE_KEEP_GB
     (40): oldest first, stopping as soon as enough is free;
  3. results are kept for the newest SURVEY_KEEP_RESULTS (20) surveys; an
     older survey's directory goes entirely -- but only once nothing of its
     recording is left in it.

A recording with no verified copy on the server is never deleted by
retention, however full the disk (the survey controller's SURVEY_MIN_FREE_GB
refuses a new survey instead). SURVEY_KEEP_RECORDINGS and SURVEY_KEEP_GB are
read and ignored, with one warning (config.py).

Never touched: the survey being processed (the caller protects it), a survey
whose run is in progress (pipeline/.running, younger than RUNNING_STALE_S), a
survey holding a KEEP file (`touch ~/surveys/<id>/KEEP` to keep one for good),
and anything in SURVEY_ROOT that is not a survey directory.

Newest is by the survey directory's own record of when it ran: survey.json's
`started_at` when the controller wrote one, else the mtime of the
directory's bag (else its map).
"""
from __future__ import annotations

import json
import os
import re
import shutil
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Set, Tuple

RUNNING_FILE = ".running"
KEEP_FILE = "KEEP"
# Written by robot_bridge/recording_upload.py once the server holds a
# complete, sha256-checked copy of the recording.
COPIED_FILE = "RECORDING_COPIED"
# How old the marker's last server check (`verified_at`) may be.
VERIFY_MAX_AGE_S = 3600.0
# A verified_at this far in the future (a clock that was wrong) still counts.
VERIFY_CLOCK_SLACK_S = 300.0
RUNNING_STALE_S = 6 * 3600
RECORDING_NAMES = ("bag", "cameras")
# The files of a recording that go to the server (the backend's own rule:
# relative, these characters only, under bag/ or cameras/, or map.pcd).
COPY_DIRS = ("bag", "cameras")
COPY_TOP_FILES = ("map.pcd",)
COPY_PATH_RE = re.compile(r"[A-Za-z0-9_./-]+")


def _size(path: Path) -> int:
    if path.is_file():
        return path.stat().st_size
    total = 0
    for base, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(base, name))
            except OSError:
                pass
    return total


def is_survey_dir(path: Path) -> bool:
    if not path.is_dir() or path.name.startswith("."):
        return False
    return any((path / name).exists() for name in ("bag", "pipeline", "map.pcd", "survey.json"))


def recording_paths(survey: Path) -> List[Path]:
    """Everything of the recording (DELETE_SURVEY_RECORDING's base list)."""
    out = [survey / name for name in RECORDING_NAMES if (survey / name).exists()]
    out += [p for p in survey.glob("*_cameras") if p.is_dir()]
    if (survey / "pipeline" / "cloud.pcd").is_file():
        out += [p for p in survey.glob("*.pcd") if p.is_file()]
        # pipeline/rebuild/ and a window's pipeline/rebuild-<start>-<end>/ alike
        out += [p for p in (survey / "pipeline").glob("rebuild*/*.pcd") if p.is_file()]
    return out


def recording_present(survey: Path) -> bool:
    """Anything of the raw recording still here: bag/, cameras/, a
    *_cameras/ directory or a top-level *.pcd. (pipeline/rebuild*/*.pcd is
    made from the bag, so it does not count.)"""
    if any((survey / name).exists() for name in RECORDING_NAMES):
        return True
    if any(p.is_dir() for p in survey.glob("*_cameras")):
        return True
    return any(p.is_file() for p in survey.glob("*.pcd"))


def copy_path_ok(rel: str) -> bool:
    """A recording file's path as the server takes it."""
    if not COPY_PATH_RE.fullmatch(rel) or rel.startswith("/"):
        return False
    if any(part in ("", ".", "..") for part in rel.split("/")):
        return False
    return rel in COPY_TOP_FILES or rel.split("/", 1)[0] in COPY_DIRS and "/" in rel


def copy_files(survey: Path) -> Dict[str, Path]:
    """The recording's files that are copied to the server, by their path
    relative to the survey: regular, non-empty files under bag/ and cameras/,
    and map.pcd. Symlinks, empty files and names the server would refuse are
    left out -- and so are never deleted by retention either."""
    survey = Path(survey)
    out: Dict[str, Path] = {}
    for name in COPY_TOP_FILES:
        path = survey / name
        if path.is_file() and not path.is_symlink() and path.stat().st_size > 0:
            out[name] = path
    for name in COPY_DIRS:
        base = survey / name
        if not base.is_dir() or base.is_symlink():
            continue
        for root, dirs, files in os.walk(base):
            dirs[:] = sorted(d for d in dirs if not os.path.islink(os.path.join(root, d)))
            for fname in sorted(files):
                path = Path(root) / fname
                if path.is_symlink() or not path.is_file():
                    continue
                rel = path.relative_to(survey).as_posix()
                try:
                    if path.stat().st_size <= 0 or not copy_path_ok(rel):
                        continue
                except OSError:
                    continue
                out[rel] = path
    return out


def read_copied(survey: Path, max_age_s: Optional[float] = None,
                now: Optional[float] = None) -> Optional[Dict[str, Tuple[int, str]]]:
    """RECORDING_COPIED's files as {path: (size, sha256)}, or None when there
    is no marker or it cannot be read -- or, with `max_age_s`, when its
    `verified_at` is missing or older than that."""
    try:
        doc = json.loads((Path(survey) / COPIED_FILE).read_text(encoding="utf-8"))
        if max_age_s is not None:
            verified = doc.get("verified_at")
            if type(verified) not in (int, float):
                return None
            age = (time.time() if now is None else now) - float(verified)
            if not -VERIFY_CLOCK_SLACK_S <= age < float(max_age_s):
                return None
        files = doc["files"]
        out: Dict[str, Tuple[int, str]] = {}
        for entry in files:
            path, size, sha = entry["path"], entry["size"], entry["sha256"]
            if not isinstance(path, str) or type(size) is not int or not isinstance(sha, str) or not sha:
                return None
            out[path] = (size, sha)
        return out
    except (OSError, ValueError, KeyError, TypeError):
        return None


def copied_files_to_delete(survey: Path, max_age_s: float = VERIFY_MAX_AGE_S,
                           now: Optional[float] = None) -> Optional[Dict[str, Path]]:
    """The files retention may delete from `survey`: every recording file
    still here, when RECORDING_COPIED, verified with the server less than
    `max_age_s` ago, lists each one with the same size; else None (no marker,
    an unreadable or stale one, or a file it does not vouch for)."""
    copied = read_copied(survey, max_age_s, now)
    if not copied:
        return None
    present = copy_files(survey)
    for rel, path in present.items():
        listed = copied.get(rel)
        try:
            if listed is None or listed[0] != path.stat().st_size:
                return None
        except OSError:
            return None
    return present


def _when(survey: Path) -> float:
    try:
        started = json.loads((survey / "survey.json").read_text(encoding="utf-8")).get("started_at")
        if started:
            return datetime.fromisoformat(str(started).replace("Z", "+00:00")).timestamp()
    except (OSError, ValueError, AttributeError):
        pass
    # Not the directory's own mtime: processing it (pipeline/) or a KEEP file
    # changes that, and would make an old survey look new.
    for name in ("bag", "map.pcd", "pipeline"):
        if (survey / name).exists():
            return (survey / name).stat().st_mtime
    return survey.stat().st_mtime


# Written by the bridge's survey queue (robot_bridge/survey_queue.py). Read here
# as plain JSON, because this package must not import robot_bridge.
QUEUE_FILE = "pipeline/queue.json"
QUEUE_HOLDING_STATES = ("queued", "processing")


def _queued(survey: Path) -> bool:
    """The survey waits to be processed or is being processed: its recording is
    still needed. A missing or unreadable queue file holds nothing."""
    try:
        state = json.loads((survey / QUEUE_FILE).read_text(encoding="utf-8")).get("state")
    except (OSError, ValueError, AttributeError):
        return False
    return state in QUEUE_HOLDING_STATES


def _held(survey: Path, now: float) -> bool:
    if (survey / KEEP_FILE).exists() or _queued(survey):
        return True
    marker = survey / "pipeline" / RUNNING_FILE
    try:
        return now - marker.stat().st_mtime < RUNNING_STALE_S
    except OSError:
        return False


def _derived(survey: Path) -> List[Path]:
    """What goes with a deleted recording because it is made from it."""
    return [p for p in (survey / "pipeline").glob("rebuild*/*.pcd") if p.is_file()]


def disk_free_bytes(root: Path) -> int:
    return int(shutil.disk_usage(str(root)).free)


GIB = 1024 ** 3


def disk_check(root: Path, config, free_bytes: Optional[Callable[[Path], int]] = None) -> dict:
    """The robot's survey disk against `config.min_free_keep_bytes`: {"free_gb",
    "threshold_gb", "low", "could_free_gb" (copied recordings a person could
    delete with `retention --delete`), "message"}. Reads only."""
    root = Path(root)
    free = (free_bytes or disk_free_bytes)(root if root.is_dir() else root.parent)
    threshold = int(config.min_free_keep_bytes)
    low = free < threshold
    could = 0
    if low and root.is_dir():
        could = sum(a["bytes"] for a in plan(root, config.keep_results, threshold, free,
                                             verify_max_age_s=float(getattr(
                                                 config, "recording_verify_max_age_s", VERIFY_MAX_AGE_S)))
                    if a["what"] == "recording")
    out = {"free_gb": round(free / GIB, 1), "threshold_gb": round(threshold / GIB, 1), "low": low,
           "could_free_gb": round(could / GIB, 1), "message": ""}
    if low:
        out["message"] = (
            "the robot's disk is low: {:.1f} GB free, under {:.0f} GB. Nothing was deleted -- surveys are "
            "kept. {}Free space by hand (Delete recording on a survey copied to the cloud, or "
            "`python -m survey_pipeline retention --delete`), or add storage".format(
                out["free_gb"], out["threshold_gb"],
                "{:.1f} GB of recordings already have a checked copy on the cloud. ".format(out["could_free_gb"])
                if could else ""))
    return out


def plan(root: Path, keep_results: int, min_free_keep_bytes: int, free_bytes: int,
         protect: Iterable[Path] = (), now: Optional[float] = None,
         verify_max_age_s: float = VERIFY_MAX_AGE_S) -> List[dict]:
    """What `apply` would delete: [{"survey", "what": "recording" | "survey", "bytes"}].
    `free_bytes`: the disk's free space now."""
    root = Path(root)
    if not root.is_dir():
        return []
    now = time.time() if now is None else now
    protected: Set[Path] = {Path(p).resolve() for p in protect}
    surveys = sorted((p for p in root.iterdir() if is_survey_dir(p)), key=_when, reverse=True)
    actions: List[dict] = []

    def held(survey: Path) -> bool:
        return survey.resolve() in protected or _held(survey, now)

    # 1-2: copied recordings, oldest first, only while the disk is short.
    free = int(free_bytes)
    for survey in reversed(surveys):
        if free >= min_free_keep_bytes:
            break
        if held(survey):
            continue
        files = copied_files_to_delete(survey, verify_max_age_s, now)
        if not files:
            continue
        size = sum(p.stat().st_size for p in files.values()) + sum(p.stat().st_size for p in _derived(survey))
        actions.append({"survey": survey.name, "what": "recording", "bytes": size})
        free += size
    # 3: old results, only where nothing of the recording is left.
    for index, survey in enumerate(surveys):
        if index >= keep_results and not held(survey) and not recording_present(survey):
            actions.append({"survey": survey.name, "what": "survey", "bytes": _size(survey)})
    return actions


def _prune_empty_dirs(base: Path) -> None:
    if not base.is_dir() or base.is_symlink():
        return
    for root, dirs, _files in os.walk(base, topdown=False):
        for d in dirs:
            try:
                os.rmdir(os.path.join(root, d))
            except OSError:
                pass
    try:
        base.rmdir()
    except OSError:
        pass


Verifier = Callable[[str, Dict[str, Tuple[int, str]]], bool]


def delete_copied_recording(survey: Path, max_age_s: float = VERIFY_MAX_AGE_S,
                            verify: Optional[Verifier] = None) -> int:
    """Delete the recording files RECORDING_COPIED vouches for (checked again
    here, just before -- and with `verify`, asked of the server too), and the
    rebuilt map made from them. Returns the bytes removed; 0 and nothing
    removed when the copy no longer vouches for it."""
    files = copied_files_to_delete(survey, max_age_s)
    if not files:
        return 0
    if verify is not None:
        copied = read_copied(survey)
        try:
            confirmed = bool(copied) and verify(Path(survey).name, copied)
        except Exception:  # noqa: BLE001 -- a server that cannot be asked keeps the recording
            confirmed = False
        if not confirmed:
            return 0
    freed = 0
    for path in list(files.values()) + _derived(survey):
        try:
            size = path.stat().st_size
            path.unlink()
            freed += size
        except OSError:
            pass
    for name in COPY_DIRS:
        _prune_empty_dirs(Path(survey) / name)
    return freed


def apply(root: Path, config, protect: Iterable[Path] = (), dry_run: bool = False,
          free_bytes: Optional[Callable[[Path], int]] = None, verify: Optional[Verifier] = None) -> List[dict]:
    """Prune by `config` (keep_results, min_free_keep_bytes,
    recording_verify_max_age_s); returns what was (or, dry, would be)
    deleted. `verify(survey_id, marker files)`: the server's own word, asked
    just before a recording is deleted (server_verifier)."""
    root = Path(root)
    if not root.is_dir():
        return []
    free = (free_bytes or disk_free_bytes)(root)
    max_age = float(getattr(config, "recording_verify_max_age_s", VERIFY_MAX_AGE_S))
    actions = plan(root, config.keep_results, config.min_free_keep_bytes, free, protect,
                   verify_max_age_s=max_age)
    if dry_run:
        return actions
    done: List[dict] = []
    for action in actions:
        survey = root / action["survey"]
        if action["what"] == "survey":
            # Checked again: a recording that appeared since must not go.
            if recording_present(survey):
                continue
            shutil.rmtree(survey, ignore_errors=True)
            done.append(action)
        else:
            freed = delete_copied_recording(survey, max_age, verify)
            if freed:
                done.append(dict(action, bytes=freed))
    return done


def server_confirms_marker(status, copied: Dict[str, Tuple[int, str]]) -> bool:
    """GET /surveys/{id}/recording's answer says complete, with every one of the
    marker's files, each complete with the same size and sha256."""
    if not isinstance(status, dict) or status.get("complete") is not True:
        return False
    files = status.get("files")
    if not isinstance(files, list) or not copied:
        return False
    theirs = {f.get("path"): f for f in files if isinstance(f, dict)}
    # The server may hold more than the marker lists: since 2026-12-16 it keeps
    # complete files a robot stopped listing (an original is never deleted).
    if not set(copied) <= set(theirs) or len(theirs) != len(files):
        return False
    return all(theirs[p].get("complete") is True and theirs[p].get("size") == size
               and str(theirs[p].get("sha256", "")).lower() == sha.lower()
               for p, (size, sha) in copied.items())


def server_verifier(config) -> Optional[Verifier]:
    """`verify` for apply, from the pipeline's cloud settings: asks
    GET /surveys/{id}/recording once (no retries). None without a cloud
    address (then the marker's age is the rule)."""
    url = getattr(config, "cloud_api_url", "")
    if not url:
        return None
    from .backend import BackendClient, BackendError
    import urllib.parse

    client = BackendClient(url, getattr(config, "cloud_api_key", ""), timeout_s=30.0)

    def verify(survey_id: str, copied: Dict[str, Tuple[int, str]]) -> bool:
        try:
            _, body = client.request("GET", "/surveys/{}/recording".format(
                urllib.parse.quote(survey_id, safe="")), attempts=1)
        except BackendError:
            return False
        try:
            status = json.loads(body.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            return False
        return server_confirms_marker(status, copied)

    return verify


class Running:
    """pipeline/.running while a run is in progress, so a concurrent prune
    (another survey's run, or the CLI) leaves this survey alone."""

    def __init__(self, survey_dir: Path):
        self.path = Path(survey_dir) / "pipeline" / RUNNING_FILE

    def __enter__(self) -> "Running":
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(str(os.getpid()), encoding="ascii")
        return self

    def __exit__(self, *exc) -> None:
        self.path.unlink(missing_ok=True)
