"""Which recording the pipeline's steps read: the map and path made live, or rebuilt.

A survey folder holds two candidate sources for steps 2-4 (track, cloud,
moved) of pipeline.py:

  live      <survey>/map.pcd, the live FAST-LIO2's /map_save at Stop & save,
            and the /Odometry it published, recorded in <survey>/bag/;
  rebuild   <survey>/pipeline/rebuild/map.pcd and the /Odometry bag in
            <survey>/pipeline/rebuild/odometry/, from FAST-LIO2 re-run on
            the same bag after the recorders stopped (rebuild.py).

and a third, used ONLY when asked for by name (`process --source loopclosed`):

  loopclosed  <survey>/pipeline/loopclosed/map.pcd and its /Odometry in
            pipeline/loopclosed/odometry/: the live or rebuilt path with its
            drift taken out by loop closure (loop_closure.py, `loop-close`),
            and the map redrawn from the bag along it. Never the default
            (yet): asked for and not there, or refused, is an error, never a
            quiet fallback.

`rebuild.json` beside them says which one to use: `"used": "rebuild"` only
when the rebuild kept up with the bag. Anything else -- no record, the
rebuild turned off, fell behind, failed, or its files gone -- is the live
map and path, exactly as before the rebuild existed. The live files are never
changed by the rebuild, so they stay the fallback and the reference.

A WINDOW of the bag (tail recovery, 2026-12-15) is rebuilt into its own
pipeline/rebuild-<start>-<end|end>/ (window_name), with its own rebuild.json:
the parent's pipeline/rebuild/ is never touched, and `choose` still reads it.

Numpy-free, like everything the bridge imports (rebuild.py runs in the
bridge; pipeline.py, which uses this too, runs in the child).
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

from . import mcap_lite
from .common import PipelineError

WORK = "pipeline"
REBUILD = "rebuild"
RECORD = "rebuild.json"
REBUILD_MAP = "map.pcd"
REBUILD_ODOMETRY = "odometry"
LIVE = "live"
REBUILT = "rebuild"
LOOPCLOSED = "loopclosed"
LOOP_RECORD = "loopclosed.json"
LOOPCLOSED_MAP = "map.pcd"
LOOPCLOSED_ODOMETRY = "odometry"


def work_dir(survey_dir: Path) -> Path:
    return Path(survey_dir) / WORK


Window = Optional[Tuple[Optional[float], Optional[float]]]


def format_seconds(value: float) -> str:
    return ("%.3f" % float(value)).rstrip("0").rstrip(".") or "0"


def window_name(window: Window) -> str:
    """The folder of a rebuild: `rebuild` for the whole bag, else
    `rebuild-<start>-<end|end>` (seconds from the bag's start, e.g.
    rebuild-2960.5-end). Tasks that read a window's outputs use this name."""
    return REBUILD if window is None else "{}-{}".format(REBUILD, window_label(window))


def window_label(window: Window) -> str:
    """`<start>-<end|end>` in seconds from the bag's start, e.g. 2960.5-end."""
    start, end = window if window is not None else (None, None)
    return "{}-{}".format(format_seconds(start or 0.0), "end" if end is None else format_seconds(end))


def rebuild_dir(survey_dir: Path, window: Window = None) -> Path:
    """pipeline/rebuild/, or a window's own pipeline/rebuild-<start>-<end|end>/
    (tail recovery: a window's rebuild never touches the parent's)."""
    return work_dir(survey_dir) / window_name(window)


def record_path(survey_dir: Path, window: Window = None) -> Path:
    return rebuild_dir(survey_dir, window) / RECORD


def read_record(survey_dir: Path, window: Window = None) -> Optional[dict]:
    """pipeline/rebuild/rebuild.json (or the window's), or None (none, or unreadable)."""
    try:
        data = json.loads(record_path(survey_dir, window).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def write_record(survey_dir: Path, record: dict, window: Window = None) -> None:
    path = record_path(survey_dir, window)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(record, indent=2, default=str) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def loopclosed_dir(survey_dir: Path) -> Path:
    return work_dir(survey_dir) / LOOPCLOSED


def loop_record_path(survey_dir: Path) -> Path:
    return loopclosed_dir(survey_dir) / LOOP_RECORD


def read_loop_record(survey_dir: Path) -> Optional[dict]:
    """pipeline/loopclosed/loopclosed.json, or None (none, or unreadable)."""
    try:
        data = json.loads(loop_record_path(survey_dir).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def write_loop_record(survey_dir: Path, record: dict) -> None:
    path = loop_record_path(survey_dir)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(record, indent=2, default=str) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def loopclosed_odometry_file(survey_dir: Path) -> Optional[Path]:
    """The loop-closed /Odometry .mcap, when there is exactly one."""
    try:
        files = mcap_lite.bag_files(loopclosed_dir(survey_dir) / LOOPCLOSED_ODOMETRY)
    except mcap_lite.McapError:
        return None
    return files[0] if len(files) == 1 else None


def _choose_loopclosed(survey_dir: Path) -> "Sources":
    """The loop-closed map and path, or a PipelineError saying why not."""
    record = read_loop_record(survey_dir)
    if record is None:
        raise PipelineError("there is no loop-closed map of {}: run `python -m survey_pipeline "
                            "loop-close {}` first".format(survey_dir.name, survey_dir))
    if record.get("used") != LOOPCLOSED:
        raise PipelineError("the loop closure of {} was refused: {}".format(
            survey_dir.name, record.get("why") or "no reason recorded"))
    rmap = loopclosed_dir(survey_dir) / str(record.get("map") or LOOPCLOSED_MAP)
    odom = loopclosed_odometry_file(survey_dir)
    if not rmap.is_file() or rmap.stat().st_size == 0 or odom is None:
        raise PipelineError("the loop-closed map or path of {} is missing: run `python -m "
                            "survey_pipeline loop-close {} --fresh`".format(survey_dir.name,
                                                                            survey_dir))
    return Sources(LOOPCLOSED, rmap, odom, str(record.get("why") or "loops closed"))


def find_lidar_bag(survey_dir: Path) -> Tuple[Path, Path]:
    """(bag directory, its one .mcap file): the survey's lidar recording."""
    survey_dir = Path(survey_dir)
    candidates: List[Path] = []
    if (survey_dir / "bag").exists():
        candidates = [survey_dir / "bag"]
    else:
        for path in sorted(survey_dir.rglob("*.mcap")):
            rel = path.relative_to(survey_dir).parts
            if rel[0] in (WORK, "cameras") or "cameras" in path.parent.name:
                continue
            candidates.append(path.parent if path.parent != survey_dir else path)
        candidates = sorted(set(candidates))
    if not candidates:
        raise PipelineError("the survey's lidar recording (bag/) is missing from {}"
                            .format(survey_dir))
    if len(candidates) > 1:
        raise PipelineError("more than one lidar recording in {}: {}".format(
            survey_dir, ", ".join(str(c.relative_to(survey_dir)) for c in candidates)))
    try:
        files = mcap_lite.bag_files(candidates[0])
    except mcap_lite.McapError as error:
        raise PipelineError(str(error)) from None
    if len(files) != 1:
        raise PipelineError("the lidar recording is split into {} files; record it as one "
                            "(no --max-bag-size)".format(len(files)))
    return candidates[0], files[0]


def find_live_map(survey_dir: Path) -> Path:
    """FAST-LIO2's map from the survey itself (/map_save at Stop & save)."""
    survey_dir = Path(survey_dir)
    named = survey_dir / "map.pcd"
    if named.is_file():
        found = [named]
    else:
        found = sorted(p for p in survey_dir.glob("*.pcd") if p.is_file())
    if not found:
        raise PipelineError("FAST-LIO2's map is missing from {}. It is written only by "
                            "/map_save while FAST-LIO2 is still running -- stopping it saves "
                            "nothing (guide 12 sec. 5)".format(survey_dir))
    if len(found) > 1:
        raise PipelineError("more than one map in {}: {}".format(
            survey_dir, ", ".join(p.name for p in found)))
    if found[0].stat().st_size == 0:
        raise PipelineError("FAST-LIO2's map {} is empty: publish.map_en must stay true "
                            "while surveying (guide 12 sec. 5)".format(found[0].name))
    return found[0]


def rebuilt_odometry_file(survey_dir: Path, window: Window = None) -> Optional[Path]:
    """The rebuild's /Odometry .mcap, when there is exactly one."""
    folder = rebuild_dir(survey_dir, window) / REBUILD_ODOMETRY
    try:
        files = mcap_lite.bag_files(folder)
    except mcap_lite.McapError:
        return None
    return files[0] if len(files) == 1 else None


@dataclass(frozen=True)
class Sources:
    """What steps 2-4 read. `source` is "rebuild", "live" or "loopclosed";
    `why` in plain words."""
    source: str
    map_file: Path
    odometry_file: Path
    why: str


def choose(survey_dir: Path, bag_file: Path, prefer: Optional[str] = None) -> Sources:
    """The rebuild's map and path when rebuild.json says the rebuild kept up
    and both files are there; else the live ones. `prefer="live"` forces the
    live ones (the CLI's --no-rebuild); `prefer="loopclosed"` the loop-closed
    ones, or a PipelineError -- the only way they are ever used."""
    survey_dir = Path(survey_dir)
    if prefer == LOOPCLOSED:
        return _choose_loopclosed(survey_dir)
    record = read_record(survey_dir)
    if prefer == LIVE:
        why = "the live map was asked for"
    elif record is None:
        why = "no rebuild was made"
    elif record.get("used") != REBUILT:
        why = str(record.get("why") or "the rebuild was not used")
    else:
        rmap = rebuild_dir(survey_dir) / str(record.get("map") or REBUILD_MAP)
        odom = rebuilt_odometry_file(survey_dir)
        if not rmap.is_file() or rmap.stat().st_size == 0:
            why = "the rebuilt map is missing"
        elif odom is None:
            why = "the rebuilt path is missing"
        else:
            return Sources(REBUILT, rmap, odom, str(record.get("why") or "the rebuild kept up"))
    return Sources(LIVE, find_live_map(survey_dir), Path(bag_file), why)
