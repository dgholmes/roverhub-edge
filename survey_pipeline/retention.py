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

The rule, applied after every processed survey (and by `python -m
survey_pipeline retention`):

  1. recordings are kept for the newest SURVEY_KEEP_RECORDINGS (5) surveys;
  2. and only while all kept recordings together fit in SURVEY_KEEP_GB (30):
     over it, the oldest recordings go first, down to the newest one;
  3. results are kept for the newest SURVEY_KEEP_RESULTS (20) surveys; an
     older survey's directory goes entirely.

Never touched: the survey being processed (the caller protects it), a survey
whose run is in progress (pipeline/.running, younger than RUNNING_STALE_S), a
survey holding a KEEP file (`touch ~/surveys/<id>/KEEP` to keep one for good),
and anything in SURVEY_ROOT that is not a survey directory. A recording whose
results were never made (a failed run) is still a recording: rules 1-2 apply.
Results are not counted against the 30 GB.

Newest is by the survey directory's own record of when it ran: survey.json's
`started_at` when the controller wrote one, else the mtime of the
directory's bag (else its map).
"""
from __future__ import annotations

import json
import os
import shutil
import time
from datetime import datetime
from pathlib import Path
from typing import Iterable, List, Optional, Set

RUNNING_FILE = ".running"
KEEP_FILE = "KEEP"
RUNNING_STALE_S = 6 * 3600
RECORDING_NAMES = ("bag", "cameras")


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
    out = [survey / name for name in RECORDING_NAMES if (survey / name).exists()]
    out += [p for p in survey.glob("*_cameras") if p.is_dir()]
    # FAST-LIO2's own files -- the live one and the rebuilt one -- go with the
    # recording once the slim copy exists. The rebuild's /Odometry (a few MB)
    # and rebuild.json stay with the results.
    if (survey / "pipeline" / "cloud.pcd").is_file():
        out += [p for p in survey.glob("*.pcd") if p.is_file()]
        out += [p for p in (survey / "pipeline" / "rebuild").glob("*.pcd") if p.is_file()]
    return out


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


def _held(survey: Path, now: float) -> bool:
    if (survey / KEEP_FILE).exists():
        return True
    marker = survey / "pipeline" / RUNNING_FILE
    try:
        return now - marker.stat().st_mtime < RUNNING_STALE_S
    except OSError:
        return False


def plan(root: Path, keep_recordings: int, max_recording_bytes: int, keep_results: int,
         protect: Iterable[Path] = (), now: Optional[float] = None) -> List[dict]:
    """What `apply` would delete: [{"survey", "what": "recording" | "survey", "bytes"}]."""
    root = Path(root)
    if not root.is_dir():
        return []
    now = time.time() if now is None else now
    protected: Set[Path] = {Path(p).resolve() for p in protect}
    surveys = sorted((p for p in root.iterdir() if is_survey_dir(p)), key=_when, reverse=True)
    actions: List[dict] = []

    def held(survey: Path) -> bool:
        return survey.resolve() in protected or _held(survey, now)

    gone: Set[Path] = set()
    for index, survey in enumerate(surveys):
        if index >= keep_results and not held(survey):
            actions.append({"survey": survey.name, "what": "survey", "bytes": _size(survey)})
            gone.add(survey)
    kept_recordings = []
    for index, survey in enumerate(surveys):
        if survey in gone:
            continue
        paths = recording_paths(survey)
        if not paths:
            continue
        size = sum(_size(p) for p in paths)
        if index >= keep_recordings and not held(survey):
            actions.append({"survey": survey.name, "what": "recording", "bytes": size})
        else:
            kept_recordings.append((survey, size))
    total = sum(size for _, size in kept_recordings)
    # Oldest first, never the newest recording, never a held one.
    for survey, size in reversed(kept_recordings[1:]):
        if total <= max_recording_bytes:
            break
        if held(survey):
            continue
        actions.append({"survey": survey.name, "what": "recording", "bytes": size})
        total -= size
    return actions


def apply(root: Path, config, protect: Iterable[Path] = (), dry_run: bool = False) -> List[dict]:
    """Prune by `config` (keep_recordings, max_recording_bytes, keep_results);
    returns what was (or, dry, would be) deleted."""
    actions = plan(root, config.keep_recordings, config.max_recording_bytes, config.keep_results,
                   protect)
    if dry_run:
        return actions
    for action in actions:
        survey = Path(root) / action["survey"]
        if action["what"] == "survey":
            shutil.rmtree(survey, ignore_errors=True)
        else:
            for path in recording_paths(survey):
                if path.is_dir():
                    shutil.rmtree(path, ignore_errors=True)
                else:
                    path.unlink(missing_ok=True)
    return actions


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
