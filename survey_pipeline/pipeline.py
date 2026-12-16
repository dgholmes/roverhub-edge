"""The post-survey pipeline's steps. Synchronous: this runs in its own process
(runner.py starts it), or in the hand-run CLI.

process (after Stop & save; the map was saved with /map_save and the recorders
stopped by then -- see fastlio.py):

  0. (before this process starts, in the bridge: rebuild.py) FAST-LIO2 is run
     again on the survey's own bag, in its own ROS domain at normal priority,
     and pipeline/rebuild/rebuild.json says whether it kept up. Steps 2-4 then
     read ONE source (sources.py): the rebuild's map.pcd and /Odometry when it
     kept up, else the live map.pcd and the bag's live /Odometry exactly as
     before, with a warning in the result. The live map is never changed;
  1. check the recording: the bag (with /livox/lidar and /Odometry) and the
     chosen map are there; when both a rebuild and the live run exist, how
     their paths compare goes into rebuild.json (diagnostic only);
  2. the path the robot walked, from the chosen /Odometry (survey_bag.py, no
     ROS), thinned as scripts/survey/export_track.py thins it -> track.csv;
     and that path against the robot's legs (legs_check.py) -> legs_check.json,
     the rebuild's own comparison when it made one, else made here. Where they
     disagree goes into the warnings, with when and where (track.csv's time
     and frame), so the operator knows which part of the map to check;
     then the survey replay (replay.py): the live take judged against the
     robot's leg odometry -> pipeline/replay/original/, PUT to the backend's
     /surveys (record, take, files); when the map is the rebuild's, the
     rebuilt path too, as take rerun-<stamp>, which the record names the
     map's take (map_take_id). Its failure is only ever a warning;
  3. the map, re-written as plain x,y,z float32 (a third of FAST-LIO2's file,
     which carries normals) -> cloud.pcd;
  4. what moved (moving.py over the vendored transient_filter.py) ->
     moved.json + moved.pcd, and counts.npz so FIND_MOVING can re-judge later
     without the bag. A failure here costs the moved list, not the map.
     Skip for now (SKIP_MOVING_SEARCH, 0.0.29): pipeline/skip_moving, written
     by the bridge, is checked before the search, every
     moving.MOVING_SKIP_POLL_SCANS scans of it and once more after it; when
     present the map goes on without a moved list, details.moving "skipped"
     -- not a warning: someone chose it, and FIND_MOVING can search later.
     A skipped search is never cached: a run with the flag gone searches;
  5. upload: POST /map-surveys with the cloud, the track and the moved layer,
     all in the survey's RAW frame (track_frame=raw), and the floor's name
     (floor_label) when there is one, and whether the floor is flat
     (floor_shape, 0.0.55) when the operator said. THE SERVER LEVELS IT
     (maps/survey.py), rotating the track and the moved layer with the cloud --
     and, for a floor said to be flat, first takes the lidar's height drift
     out (its refusal comes back as a warning); then poll the job.
     A run again from the console (REPROCESS_SURVEY, params["reprocess"])
     always uploads again, to the map and floor it is given;
  6. the planning grid, in the map's levelled frame, built EXACTLY on the grid
     the server stored: its survey.json gives the rotation it applied (and the
     flattening before it, for a floor said to be flat), and the same is
     applied here to the full cloud; the stored grid, floor
     and track are fetched. planning_grid.py (vendored) builds it from the FULL
     cloud -- moved things stay obstacles until someone removes them in the map
     editor, whose cloud edits re-rasterise the grid under them. Then PUT
     .../planning. A refused grid (the path is split, say) is a warning: the
     draft map exists, and the editor's brush can make one. The same levelled
     cloud (localisation_cloud.levelled_cloud, the one levelling on the
     device) is also kept for the 3-D cloud localiser, thinned and cut as it
     keeps a map: pipeline/localisation_cloud.pcd and .json (2026-12-03). Not
     kept is a warning, never a failure;
  7. check the disk and warn when it is low (retention.disk_check); nothing is deleted.

Why the server levels, not the device: the backend already levels every survey
upload and records the rotation it applied; levelling here too would make the
server's fit run again on a nearly-level cloud, and any residual over 0.1 deg
would rotate it a second time -- by an amount the device would not know. One
levelling, done once, and read back, keeps every layer in the same frame by
construction.

Steps 2-4 are cached in pipeline/ against the inputs' size and mtime -- and
which source they came from, so a rebuild that appears (or a --no-rebuild
re-run) redoes them -- so a re-run after a failed upload (`python -m
survey_pipeline process DIR`) goes straight to the upload.

find-moving (FIND_MOVING): re-judge the kept counts (or the bag, if the counts
are gone) at another sensitivity and PUT the list and its points to
.../moved?frame=survey, in the raw frame: the server levels them exactly as it
levelled the survey, and the points replace the floor's moved.pcd. Only a floor
made from THIS survey is touched (its survey.json names the survey's cloud).
"""
from __future__ import annotations

import importlib.util
import json
import math
import os
import shutil
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

from . import legs_check, mcap_lite, sources
from .backend import BackendClient, BackendError
from .common import (FIND_MOVING_PLAN, MERGE_PLAN, MERGE_PLANNING_PLAN, PROCESS_PLAN,
                     SKIP_MOVING_FILE, STAGE_CHECKING, STAGE_CLOUD, STAGE_MERGE_FIT,
                     STAGE_MERGE_PLANNING, STAGE_MERGE_SEED, STAGE_MOVING, STAGE_PLANNING,
                     STAGE_REJUDGE, STAGE_REPLAY, STAGE_SERVER, STAGE_TIDY, STAGE_TRACK,
                     STAGE_UPLOAD, STAGE_UPLOAD_MOVED, STAGE_UPLOAD_PLANNING, PipelineError,
                     PipelineRefused, PipelineResult, Progress, Report)
from .config import PipelineConfig
from .map_prep import load
from . import localisation_cloud
from . import moving
from . import replay
from . import retention

EDGE_ROOT = Path(__file__).resolve().parent.parent
EXPORT_TRACK = EDGE_ROOT / "scripts" / "survey" / "export_track.py"
WORK = "pipeline"
TRACK_EVERY_M = 0.05
# The backend's limits on what rides with a survey (roverhub-backend maps/store.py,
# maps/cloud_edit.py). Over them the moved layer is left out rather than the
# whole upload refused.
MAX_MOVED_BYTES = 4 * 1024 * 1024
MAX_MOVED_CLOUD_BYTES = 8 * 1024 * 1024
MAX_MOVED_BLOBS = 10_000
LIDAR_TOPIC = "/livox/lidar"
ODOM_TOPIC = "/Odometry"
# A merge (0.0.57): which pipeline folder holds each merge's cloud and track,
# so REPROCESS_SURVEY {survey_id, merge_id} rebuilds its planning grid from them.
MERGES_FILE = "merges.json"
REJECTED_MERGE_WINDOW = "REJECTED_MERGE_WINDOW"
WINDOW_NEEDS_MERGE = "a window is only rebuilt to add it onto a map"
MERGE_NOTE_MAX = 300            # SurveyStatus.merge_note
# The planning grid of a merge covers the survey's own points and path, this
# much around them, cut to the canvas Apply will use.
FOOTPRINT_MARGIN_M = 1.0
# The --like structure of a merge's grid: the survey's own returns in the
# localisation map's band (pcd_to_floorgrid.py --obstacle-band 1.2,2.0, and
# planning_grid.py's --structure-band / --structure-min-hits defaults).
STRUCTURE_BAND_M = (1.2, 2.0)
STRUCTURE_MIN_HITS = 6


def _mmss(seconds: float) -> str:
    return "{} min".format(int(seconds // 60)) if seconds >= 120 else "{:.0f} s".format(seconds)


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _log(text: str) -> None:
    print(text, file=sys.stderr, flush=True)


def _slug(text: str) -> str:
    import re
    return re.sub(r"[^a-z0-9]+", "-", str(text).lower()).strip("-") or "map"


def new_map_id(name: str, survey_id: str) -> str:
    """A map id for a NEW map: the name, and the survey, so two surveys of
    "Office" never replace each other (the backend's own default, map-<name>,
    would)."""
    return "map-{}-{}".format(_slug(name)[:40].strip("-"), _slug(survey_id)[:40].strip("-"))[:128]


def _tool(step: str, call):
    """Run a vendored tool's function; its SystemExit(message) becomes a
    PipelineError naming the step."""
    try:
        return call()
    except SystemExit as stop:
        if stop.code in (None, 0):
            return 0
        if isinstance(stop.code, int):
            return stop.code
        raise PipelineError("{}: {}".format(step, stop.code)) from None


def export_track_module():
    """roverhub-edge/scripts/survey/export_track.py, the one definition of how
    a survey path is thinned and written. It imports ROS only inside
    read_odometry(), which is not used here."""
    spec = importlib.util.spec_from_file_location("survey_export_track", EXPORT_TRACK)
    if spec is None or spec.loader is None:
        raise PipelineError("scripts/survey/export_track.py is missing from this checkout")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# --------------------------------------------------------------------------
# the survey directory
# --------------------------------------------------------------------------

def window_of(params: dict) -> sources.Window:
    """REPROCESS_SURVEY's window (seconds from the bag's start), or None."""
    start, end = params.get("window_start_s"), params.get("window_end_s")
    if start is None and end is None:
        return None
    return (float(start or 0.0), None if end is None else float(end))


def window_work(survey_dir: Path, window: sources.Window) -> Path:
    """Where a window's steps 2-4 keep their results: pipeline/window-<start>-<end|end>/,
    never pipeline/ itself (the parent's track, cloud and moved list stay for
    FIND_MOVING and for the tail's seed) and never the window's rebuild folder
    (DELETE_SURVEY_RECORDING removes that, and the merge's planning grid can be
    built again from these after it)."""
    return Path(survey_dir) / WORK / "window-{}".format(sources.window_label(window))


class Inputs:
    """The survey's bag, and the map and /Odometry steps 2-4 read: the
    rebuild's when it kept up, else the live ones (sources.choose).
    `prefer="live"` forces the live ones. A `window` (tail recovery) reads
    only that window's rebuild -- never the live map, which is the whole
    survey's -- and keeps its results in window_work()."""

    def __init__(self, survey_dir: Path, prefer: Optional[str] = None,
                 window: sources.Window = None):
        self.dir = Path(survey_dir)
        if not self.dir.is_dir():
            raise PipelineError("there is no survey recording at {}".format(self.dir))
        self.bag_dir, self.bag_file = sources.find_lidar_bag(self.dir)
        self.window = window
        if window is not None:
            self._window(window)
            return
        chosen = sources.choose(self.dir, self.bag_file, prefer)
        self.source = chosen.source
        self.source_why = chosen.why
        self.map_file = chosen.map_file
        self.odometry_file = chosen.odometry_file
        self.work = self.dir / WORK

    def _window(self, window) -> None:
        name = sources.window_name(window)
        record = sources.read_record(self.dir, window)
        map_file = sources.rebuild_dir(self.dir, window) / sources.REBUILD_MAP
        odometry = sources.rebuilt_odometry_file(self.dir, window)
        why = None
        if record is None:
            why = "it has not been rebuilt (no pipeline/{}/rebuild.json)".format(name)
        elif record.get("stopped") or record.get("used") != sources.REBUILT:
            why = str(record.get("stopped") or record.get("why") or "its rebuild was not used")
        elif not map_file.is_file() or map_file.stat().st_size == 0 or odometry is None:
            why = "its rebuilt map or path is missing from pipeline/{}/".format(name)
        if why is not None:
            raise PipelineError("the window {} of the recording cannot be added to the map: {}"
                                .format(sources.window_label(window), why))
        self.source = sources.REBUILT
        self.source_why = "the window {}'s own rebuild".format(sources.window_label(window))
        self.map_file = map_file
        self.odometry_file = odometry
        self.work = window_work(self.dir, window)

    def fingerprint(self) -> Dict[str, object]:
        """What steps 2-4's cache is good for. The live source keeps the
        fingerprint it always had (a retry after a failed upload still skips
        the search); the rebuild adds its source and its /Odometry, so a
        change of source redoes the steps."""
        out: Dict[str, object] = {}
        for key, path in (("bag", self.bag_file), ("map", self.map_file)):
            st = path.stat()
            out[key] = [path.name, st.st_size, int(st.st_mtime)]
        if self.source != sources.LIVE:
            st = self.odometry_file.stat()
            out["source"] = self.source
            out["odometry"] = [self.odometry_file.name, st.st_size, int(st.st_mtime)]
        return out


def _check_legs(inputs: "Inputs", record: Optional[dict], state: dict,
                result: PipelineResult) -> None:
    """pipeline/legs_check.json for the path steps 2-4 use, its summary in the
    result, and a warning where the path and the legs disagree."""
    out = inputs.work / "legs_check.json"
    data = None
    legs = (record or {}).get("legs") or {}
    if legs:
        if inputs.source == sources.REBUILT:
            name = legs.get("file") if record.get("used") == sources.REBUILT else None
        elif inputs.source == sources.LIVE:
            name = "legs-live.json" if legs.get("live") else None
        else:
            name = None     # the loop-closed path: checked here, against its own poses
        if name:
            data = legs_check.load(sources.rebuild_dir(inputs.dir, inputs.window) / name)
    if data is None and state.get("legs") and out.is_file():
        data = legs_check.load(out)
    if data is None:
        try:
            check = legs_check.check_files(
                inputs.bag_file, None if inputs.source == sources.LIVE else inputs.odometry_file,
                inputs.source)
        except (OSError, mcap_lite.McapError, ValueError) as error:
            check = legs_check.unavailable("the check could not run: {}".format(error),
                                           inputs.source)
        data = check.to_json()
    data["source"] = inputs.source
    _write_json(out, data)
    check = legs_check.from_json(data)
    state["legs"] = {"available": check.available, "agrees": check.agrees,
                     "flagged_s": check.flagged_s}
    _write_json(inputs.work / "state.json", state)
    result.details["legs_check"] = check.summary()
    # A live fallback's warning (rebuild.json) already carries the legs' part.
    already = (inputs.source == sources.LIVE and (record or {}).get("used") == sources.LIVE
               and (record or {}).get("legs_warning"))
    if not already:
        what = {sources.REBUILT: "the rebuilt map's path",
                sources.LOOPCLOSED: "the loop-closed map's path"}.get(inputs.source,
                                                                      "the map's path")
        if inputs.window is not None:
            what = "the window's path"
        warning = legs_check.describe(check, what)
        if warning:
            result.warnings.append(warning)
    if check.available:
        _log("survey {}: path vs legs: {}".format(
            result.survey_id, "agrees (median {:.2f} m per 2 s)".format(check.median_m)
            if check.agrees else "DISAGREES for {:.0f} s".format(check.flagged_s)))


def _read_json(path: Path) -> Optional[dict]:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _write_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, default=float) + "\n", encoding="utf-8")
    os.replace(tmp, path)


# --------------------------------------------------------------------------
# process
# --------------------------------------------------------------------------

def run_process(survey_dir: Path, params: dict, config: PipelineConfig,
                report: Optional[Report] = None, fresh: bool = False,
                client: Optional[BackendClient] = None,
                source: Optional[str] = None) -> PipelineResult:
    """The whole post-survey run. Never raises for an expected failure: the
    result's `error` says what went wrong, and the recording is kept.
    `fresh` redoes every step but keeps pipeline/rebuild/ (the rebuild is the
    bridge's, rebuild.py), pipeline/loopclosed/ (`loop-close`'s, made
    elsewhere) and the log; `source="live"` uses the live map and
    path even where a rebuild kept up."""
    merge_id = params.get("merge_id")
    merging = bool(params.get("merge")) or bool(merge_id)
    window = window_of(params)
    progress = Progress(MERGE_PLANNING_PLAN if merge_id else MERGE_PLAN if merging else PROCESS_PLAN,
                        report)
    survey_id = params.get("survey_id") or Path(survey_dir).name
    result = PipelineResult(survey_id=survey_id)
    started = time.time()
    work = Path(survey_dir) / WORK
    try:
        if window is not None and not merging:
            raise PipelineRefused(REJECTED_MERGE_WINDOW, WINDOW_NEEDS_MERGE)
        if not Path(survey_dir).is_dir():
            raise PipelineError("there is no survey recording at {}".format(survey_dir))
        if fresh and not merge_id:
            _clear_work(work, window_work(survey_dir, window) if window is not None else None)
        with retention.Running(survey_dir):
            if merge_id:
                _merge_planning_only(Path(survey_dir), params, config, progress, result, client,
                                     window)
            else:
                _process(Path(survey_dir), params, config, progress, result, client, source,
                         window)
    except PipelineError as error:
        result.error = str(error)
    except BackendError as error:
        result.error = "{}. The recording is kept on the robot; run `python -m survey_pipeline " \
                       "process {}` to try again".format(error, survey_dir)
    except MemoryError:
        result.error = "the robot ran out of memory processing the survey; the recording is kept"
    result.details["seconds"] = round(time.time() - started, 1)
    if work.is_dir():
        _write_json(work / "result.json", {**result.to_json(), "finished_at": _now()})
    return result


def _clear_work(work: Path, window_dir: Optional[Path]) -> None:
    """`fresh`: redo steps 2-4. A window's run clears its own folder only; any
    other clears pipeline/ but the rebuilds (the bridge's, rebuild.py), the
    loop-closed map (`loop-close`'s, made elsewhere), the windows' results, the
    merge record and the log."""
    if window_dir is not None:
        if window_dir.exists():
            shutil.rmtree(window_dir)
        return
    if not work.exists():
        return
    for item in work.iterdir():
        if (item.name.startswith(sources.REBUILD) or item.name.startswith("window-")
                or item.name in (sources.LOOPCLOSED, "pipeline.log", MERGES_FILE)):
            continue
        if item.is_dir():
            shutil.rmtree(item)
        else:
            item.unlink()


def _process(survey_dir: Path, params: dict, config: PipelineConfig, progress: Progress,
             result: PipelineResult, client: Optional[BackendClient],
             source: Optional[str] = None, window: sources.Window = None) -> None:
    mods = load()
    progress(STAGE_CHECKING)
    merging = bool(params.get("merge"))
    inputs = Inputs(survey_dir, prefer=source, window=window)
    work = inputs.work
    work.mkdir(parents=True, exist_ok=True)
    state = _read_json(work / "state.json") or {}
    fingerprint = inputs.fingerprint()
    if state.get("inputs") != fingerprint:
        state = {"inputs": fingerprint}
    survey_id = result.survey_id
    _log("survey {}: bag {} ({:.0f} MB), map {} ({:.0f} MB), path {} -- the {} source: {}".format(
        survey_id, inputs.bag_file, inputs.bag_file.stat().st_size / 1e6, inputs.map_file,
        inputs.map_file.stat().st_size / 1e6, inputs.odometry_file, inputs.source,
        inputs.source_why))
    result.details["map_source"] = {"source": inputs.source, "why": inputs.source_why}
    record = sources.read_record(survey_dir, window)
    if record is not None:
        result.details["rebuild"] = {k: record.get(k) for k in (
            "used", "kept_up", "rate", "poses", "scans", "wall_s") if k in record}
        if record.get("warning") and inputs.source == sources.LIVE and source != sources.LIVE:
            result.warnings.append(str(record["warning"]))
        if record.get("cut") and inputs.source == sources.REBUILT:
            # THE BREAK (rebuild.py): the map is the recording up to it.
            result.details["cut"] = record["cut"]
            result.warnings.append(legs_check.describe_break(record["cut"], kept=True))
    if inputs.source == sources.LOOPCLOSED:
        loops = sources.read_loop_record(survey_dir) or {}
        result.details["loop_closure"] = {k: loops.get(k) for k in (
            "why", "base", "loops", "correction", "height_mismatch", "residuals") if k in loops}
        if (loops.get("base") or {}).get("cut"):
            # Closed on a rebuild that stopped short of a break: so is this map.
            result.details["cut"] = loops["base"]["cut"]
            result.warnings.append(legs_check.describe_break(loops["base"]["cut"], kept=True))

    # 2. the path walked
    progress(STAGE_TRACK)
    sb = mods["sb"]
    traj = _tool("reading the recording's path",
                 lambda: sb.read_trajectory(inputs.odometry_file))
    if isinstance(traj, int):
        if inputs.source == sources.LIVE:
            raise PipelineError("the recording has no path from FAST-LIO2 (fewer than two "
                                "/Odometry messages): was FAST-LIO2 running during the survey?")
        raise PipelineError("the {} path has fewer than two poses ({}); run `python -m "
                            "survey_pipeline process {} --no-rebuild` to use the live one".format(
                                "loop-closed" if inputs.source == sources.LOOPCLOSED
                                else "rebuilt", inputs.odometry_file, survey_dir))
    if window is None:
        _compare_paths(inputs, traj, sb)
    track_path = work / "track.csv"
    if not (state.get("track") and track_path.is_file()):
        export = export_track_module()
        samples = np.column_stack([(traj.stamps - traj.stamps[0]) / 1e9, traj.positions])
        kept = export.thin(samples, TRACK_EVERY_M)
        export.write_csv(track_path, kept)
        steps = np.hypot(*np.diff(kept[:, 1:3], axis=0).T) if len(kept) > 1 else np.zeros(0)
        state["track"] = {"poses": int(len(samples)), "kept": int(len(kept)),
                          "walked_m": round(float(steps[steps <= 1.0].sum()), 2),
                          "seconds": round(float(samples[-1, 0]), 1),
                          "jumps": int((steps > 1.0).sum())}
        _write_json(work / "state.json", state)
    result.details["track"] = state["track"]
    _check_legs(inputs, record, state, result)

    # 2b. the survey replay: the live take judged against the legs, uploaded
    # now so the console has it even when the map fails -- and, when the map is
    # the rebuild's, the rebuilt path beside it as the map's take. Never fails
    # the run.
    progress(STAGE_REPLAY)
    if window is None:
        _replay_stage(survey_dir, params, config, client, result, inputs, record)
    else:
        # A window's path goes up as a take of its own, on the survey's time
        # axis; the record's map take is never touched.
        _window_take_stage(survey_dir, params, config, client, result, window)

    # 2c. a path that ran away (legs_check.find_break): its map holds scans
    # drawn kilometres from the building, which no later step can use -- the
    # floor search wanted 1.75 TiB and the cloud refused the 400 MB sent for a
    # "floor tilted 69.4 deg" (2026-12-15). The rebuild stops short of a break
    # in the live path, so this is the live fallback, or a rebuild from before
    # it did. After the replay on purpose: Watch replay shows where it broke.
    broke = legs_check.find_break(
        [(int(s), tuple(map(float, p))) for s, p in zip(traj.stamps, traj.positions, strict=True)],
        legs_check.from_json(_read_json(work / "legs_check.json") or {"available": False, "why": ""}))
    if broke is not None:
        result.details["break"] = broke
        _log("survey {}: the {} path broke {} in; nothing is uploaded".format(
            survey_id, inputs.source, broke["at"]))
        if window is not None:
            # A window (tail recovery) is judged on its own path, whose clock
            # starts at the window's start: its rebuild broke again, and the
            # whole-survey advice (rebuild --fresh) is not the way out.
            raise PipelineError(
                "the window {}'s own path broke {} into the window (it left at {:.0f} m/s), so "
                "nothing was uploaded from it: move its start past that place, or walk the "
                "ground there again".format(sources.window_label(window), broke["at"],
                                            broke["speed_mps"]))
        raise PipelineError(
            "{}. The recording is kept on the robot, and its first {} are good: run `python -m "
            "survey_pipeline rebuild {} --fresh` and then `process` to map that part".format(
                legs_check.describe_break(broke, kept=False), _mmss(broke["cut_s"]), survey_dir))

    # 3. the map as x,y,z
    progress(STAGE_CLOUD)
    cloud_path = work / "cloud.pcd"
    raw = _tool("reading FAST-LIO2's map", lambda: mods["pf"].read_xyz(inputs.map_file))
    if isinstance(raw, int) or len(raw) == 0:
        raise PipelineError("FAST-LIO2's map {} holds no points".format(inputs.map_file.name))
    if not (state.get("cloud") and cloud_path.is_file()):
        mods["tf"].write_pcd(cloud_path, raw)
        state["cloud"] = {"points": int(len(raw))}
        _write_json(work / "state.json", state)
    result.details["cloud_points"] = int(len(raw))

    # 4. what moved
    progress(STAGE_MOVING)
    moved_ok = _find_moving_first_time(inputs, raw, traj, state, progress, result)

    if merging:
        # 5-6 for a merge: the floor's merges route, the server's fit, and the
        # planning grid of the survey's own footprint (spec sec. 7 and 9).
        _merge(survey_dir, params, config, progress, result, client, inputs, raw, cloud_path,
               track_path, moved_ok)
        del raw
        _tidy(survey_dir, config, progress, result)
        return

    # 5. upload, and the server's job. A run again from the console
    # (REPROCESS_SURVEY: params["reprocess"]) uploads to the map and floor it
    # is given -- None is a new map, not the one the last run cached -- and
    # always sends the survey again, never the last run's job.
    again = bool(params.get("reprocess"))
    map_id = (params.get("map_id") or (None if again else state.get("map_id"))
              or new_map_id(params["name"], survey_id))
    state["map_id"] = map_id
    _write_json(work / "state.json", state)
    client = client or BackendClient(config.cloud_api_url, config.cloud_api_key,
                                     config.http_timeout_s, config.upload_timeout_s)
    floor = int(params.get("floor_index", 0))
    job = None if again else state.get("job")
    if job and job.get("map_id") == map_id:
        try:
            job = client.get_job(job["job_id"])
        except BackendError:
            job = None
        if job and job.get("status") == "failed":
            job = None
    else:
        job = None
    if job is None:
        progress(STAGE_UPLOAD)
        # A cheap call first: a wrong key or an unregistered robot is refused
        # here with the server's reason, not as a connection reset halfway
        # through tens of MB (a server may answer 401 before reading the body).
        client.get_map(map_id)
        # survey_id: the backend keeps it in the job's detail, so the console can
        # offer "Find moving things again" for the map this survey made.
        fields = {"site_id": config.site_id, "name": params["name"], "map_id": map_id,
                  "floor": str(floor), "track_frame": "raw", "survey_id": survey_id}
        # The floor's name, e.g. "2F" (0.0.29): the backend stores it as the
        # floor's label. Only when there is one, as an older backend refuses it.
        label = params.get("floor_label")
        if isinstance(label, str) and label.strip():
            fields["floor_label"] = label.strip()[:40]
        # Is the floor flat (0.0.55)? "flat" has the server take the lidar's
        # height drift out; "uneven" keeps real ramps. Not said: not sent.
        shape = params.get("floor_shape")
        if shape in FLOOR_SHAPES:
            fields["floor_shape"] = shape
        files = [("cloud", cloud_path, "{}.pcd".format(survey_id), "application/octet-stream"),
                 ("track", track_path, "{}-track.csv".format(survey_id), "text/csv")]
        if moved_ok:
            files += [("moved", work / "moved.json", "moved.json", "application/json"),
                      ("moved_cloud", work / "moved.pcd", "moved.pcd", "application/octet-stream")]

        def post(form_fields):
            return client.post_survey(form_fields, files, sent=lambda done, total: progress(
                STAGE_UPLOAD, done / max(total, 1)))
        job = _post_dropping_unknown(post, fields, result)
        state["job"] = {"job_id": job["job_id"], "map_id": map_id, "posted_at": _now()}
        _write_json(work / "state.json", state)
    progress(STAGE_SERVER)
    waited = time.monotonic()
    job = client.wait_job(
        job["job_id"], config.job_timeout_s, config.job_poll_s,
        on_update=lambda j: progress(STAGE_SERVER, min((time.monotonic() - waited) / 120.0, 0.95)))
    made = (job.get("result") or {})
    result.map_id = made.get("map_id") or map_id
    result.details["server"] = {k: made.get(k) for k in (
        "version", "levelled", "levelled_deg", "track_frame", "tilt_after_deg", "size_cells",
        "moved_blobs", "floor_shape", "flatten")}
    # What the server has to say about the map it made, e.g. that a floor said
    # to be flat could not be flattened (and why).
    result.warnings.extend(w for w in (made.get("warnings") or []) if isinstance(w, str) and w)
    quality = made.get("quality")
    if isinstance(quality, dict):
        result.details["quality"] = {k: quality.get(k) for k in ("passed", "failed") if k in quality}
    if moved_ok:
        result.moved_spots = made.get("moved_blobs")
        if result.moved_spots is None:
            result.moved_spots = state.get("moved", {}).get("spots")

    # 6. the planning grid
    progress(STAGE_PLANNING)
    try:
        result.planning = _planning(client, result.map_id, floor, raw, work, config, progress,
                                    result.warnings)
    except (PipelineError, BackendError) as error:
        result.planning = False
        result.warnings.append("no planning grid was made ({}); the draft map is there, and "
                               "the map editor can draw one".format(error))
    del raw

    # 7. the disk: checked, never tidied (_tidy below).
    _tidy(survey_dir, config, progress, result)


def _tidy(survey_dir: Path, config: PipelineConfig, progress: Progress,
          result: PipelineResult) -> None:
    """The disk: checked, never tidied. Since 2026-12-16 (operator) nothing
    deletes a survey's originals automatically; a disk short of space is an
    alert (retention.disk_check), and freeing it is a person's decision."""
    progress(STAGE_TIDY)
    try:
        disk = retention.disk_check(config.survey_root, config)
        result.details["disk"] = disk
        if disk["low"]:
            result.warnings.append(disk["message"])
    except OSError as error:
        result.warnings.append("could not check the robot's disk: {}".format(error))
    progress(STAGE_TIDY, 1.0)


# Fields a survey upload may carry that an older backend refuses (400 naming
# the field), with what the run says when it sends the survey without one.
OPTIONAL_UPLOAD_FIELDS = {
    "survey_id": "the cloud does not record which survey made this map yet (an older "
                 "backend); Find moving things again may not be offered for it",
    "floor_label": "the cloud does not take a floor's name with a survey yet (an older "
                   "backend), so the floor's name was not set: rename the floor in the map",
    "floor_shape": "the cloud does not take a floor's shape with a survey yet (an older "
                   "backend), so a floor said to be flat was not flattened",
}
# StartSurveyParams.floor_shape's values (shared/schemas/survey.py FloorShape, 0.0.55).
FLOOR_SHAPES = ("flat", "uneven")


def _post_dropping_unknown(post, fields: Dict[str, str], result: PipelineResult) -> dict:
    """POST the survey. A backend from before a field was a survey field
    refuses any field it does not know (400 naming it). Send the survey again
    without that field then, if it is one of OPTIONAL_UPLOAD_FIELDS: the map
    is made the same, without what the field adds, and the result says so."""
    fields = dict(fields)
    while True:
        try:
            return post(fields)
        except BackendError as error:
            dropped = next((name for name in OPTIONAL_UPLOAD_FIELDS
                            if name in fields and name in str(error)), None)
            if error.status != 400 or dropped is None:
                raise
            result.warnings.append(OPTIONAL_UPLOAD_FIELDS[dropped])
            del fields[dropped]


def _replay_stage(survey_dir: Path, params: dict, config: PipelineConfig,
                  client: Optional[BackendClient], result: PipelineResult,
                  inputs: Optional[Inputs] = None, rebuild_record: Optional[dict] = None) -> None:
    """The original take, built and written to pipeline/replay/original/
    (kept for a `replay-files` backfill whatever happens next), then the
    survey's record, the take and its files PUT to the backend. It NEVER
    raises: whatever goes wrong -- no cloud address, a refusal, a malformed
    bag the readers trip over -- becomes one warning, and the run goes on
    exactly as it would without this stage. Its own client, so the map's is
    still made where step 5 has always made it.

    When the map is the rebuild's (`inputs.source` "rebuild"), the rebuilt
    path goes up too, as take "rerun-<the rebuild's start>" (source "replay",
    at the rebuild's rate), placed in the original's frame like an import --
    and the record is PUT again naming it the map's take (map_take_id,
    0.0.29), so the console judges the path the map was made from. If that
    take cannot be made, the record names none (so the original) and the run
    says so in a warning of its own."""
    try:
        contents = replay.survey_contents(survey_dir)
        take = replay.original_take(survey_dir, result.survey_id, _now, contents=contents)
        notes: List[str] = []
        record = replay.survey_record(survey_dir, params, config, warnings=notes, take=take)
        for note in notes:
            _log("survey replay: " + note)
        client = client or BackendClient(config.cloud_api_url, config.cloud_api_key,
                                         config.http_timeout_s, config.upload_timeout_s)
        replay.upload(client, record, take)
    except (ValueError, OSError, BackendError, MemoryError) as error:
        result.warnings.append("the survey replay could not be prepared: {}".format(error))
        return
    except (Exception, SystemExit) as error:  # noqa: BLE001 -- the replay never costs the map
        import traceback
        traceback.print_exc(file=sys.stderr)
        result.warnings.append("the survey replay could not be prepared: {}: {}".format(
            type(error).__name__, error))
        return
    if inputs is None or inputs.source != sources.REBUILT:
        return
    what = "the rebuilt path could not be added to the survey replay (its verdict is the live take's)"
    rebuild_record = rebuild_record or {}
    try:
        take_id = replay.rerun_take_id(rebuild_record.get("started_at"), _now)
        rerun = replay.rebuild_take(survey_dir, result.survey_id, inputs.odometry_file, take_id,
                                    rebuild_record.get("rate"), _now, contents=contents)
        replay.upload(client, record, rerun, replace_record=False)
        client.put_survey({**record, "map_take_id": take_id})
        _log("survey replay: the rebuilt path is take {}, the map's take".format(take_id))
    except (ValueError, OSError, BackendError, MemoryError) as error:
        result.warnings.append("{}: {}".format(what, error))
    except (Exception, SystemExit) as error:  # noqa: BLE001 -- the replay never costs the map
        import traceback
        traceback.print_exc(file=sys.stderr)
        result.warnings.append("{}: {}: {}".format(what, type(error).__name__, error))


def _window_take_stage(survey_dir: Path, params: dict, config: PipelineConfig,
                       client: Optional[BackendClient], result: PipelineResult,
                       window) -> None:
    """A tail window's take (replay.window_take): the window's rebuilt path on
    the survey's time axis, judged against the legs, PUT to the backend's
    /surveys whether its legs check flagged it or not -- the console compares
    its first_bad_s with the parent's divergence. The survey's record is only
    PUT when the backend has none (never replacing its map take). Never
    raises: a failure is one warning."""
    what = "the window's path could not be added to the survey replay"
    try:
        odometry = sources.rebuilt_odometry_file(survey_dir, window)
        if odometry is None:
            raise ValueError("the window has no rebuilt path")
        bag_start = (sources.read_record(survey_dir, window) or {}).get("bag_start_ns")
        take = replay.window_take(survey_dir, result.survey_id, odometry, window, _now,
                                  bag_start_ns=bag_start)
        notes: List[str] = []
        record = replay.survey_record(survey_dir, params, config, warnings=notes)
        client = client or BackendClient(config.cloud_api_url, config.cloud_api_key,
                                         config.http_timeout_s, config.upload_timeout_s)
        replay.upload(client, record, take, replace_record=False)
    except (ValueError, OSError, BackendError, MemoryError) as error:
        result.warnings.append("{}: {}".format(what, error))
        return
    except (Exception, SystemExit) as error:  # noqa: BLE001 -- the replay never costs the run
        import traceback
        traceback.print_exc(file=sys.stderr)
        result.warnings.append("{}: {}: {}".format(what, type(error).__name__, error))
        return
    result.details["window_take"] = {
        "take_id": take.take["take_id"], "kind": take.take["kind"],
        "window_start_s": take.take["window_start_s"], "first_bad_s": take.take["first_bad_s"],
        "path_t0_bag_s": take.take["path_t0_bag_s"]}
    _log("survey {}: the window's path is take {} (from {:.1f} s on the survey's axis)".format(
        result.survey_id, take.take["take_id"], take.take["window_start_s"]))


def run_window_take(survey_dir: Path, params: dict, config: PipelineConfig,
                    client: Optional[BackendClient] = None) -> PipelineResult:
    """A window the legs check flagged (runner.py): nothing goes onto the map,
    but its take still reaches the survey store. Never raises; done always."""
    result = PipelineResult(survey_id=params.get("survey_id") or Path(survey_dir).name,
                            map_id=params.get("map_id"))
    window = window_of(params)
    if window is None:
        result.warnings.append("no window was given for the window's take")
        return result
    _window_take_stage(Path(survey_dir), params, config, client, result, window)
    return result


def path_stats(traj) -> Dict[str, object]:
    """Path length, largest step and height range of a FAST-LIO2 path: the
    three numbers that showed the 2026-11-18 live run going wrong (5.7 km,
    64 m steps, 1.9 km of height) and its replay not (largest step 7 cm)."""
    positions = np.asarray(traj.positions, dtype=np.float64)
    steps = (np.linalg.norm(np.diff(positions, axis=0), axis=1) if len(positions) > 1
             else np.zeros(0))
    return {"poses": int(len(positions)),
            "seconds": round(float((traj.stamps[-1] - traj.stamps[0]) / 1e9), 1),
            "path_m": round(float(steps.sum()), 2),
            "largest_step_m": round(float(steps.max()) if len(steps) else 0.0, 3),
            "z_range_m": round(float(np.ptp(positions[:, 2])) if len(positions) else 0.0, 3)}


def _compare_paths(inputs: Inputs, traj, sb) -> None:
    """Diagnostic only: the rebuild's path beside the live run's, written
    into rebuild.json once. Never fails the run."""
    record = sources.read_record(inputs.dir)
    if record is None or "comparison" in record:
        return
    rebuilt_file = sources.rebuilt_odometry_file(inputs.dir)
    if rebuilt_file is None:
        return
    comparison: Dict[str, object] = {}
    for name, path in (("rebuild", rebuilt_file), ("live", inputs.bag_file)):
        try:
            other = traj if path == inputs.odometry_file else sb.read_trajectory(path)
            comparison[name] = path_stats(other)
        except SystemExit as stop:
            comparison[name] = {"error": str(stop.code)}
        except Exception as error:  # noqa: BLE001 -- diagnostic only
            comparison[name] = {"error": str(error)}
    record["comparison"] = comparison
    try:
        sources.write_record(inputs.dir, record)
    except OSError as error:
        _log("rebuild.json not updated: {}".format(error))
    for name in ("rebuild", "live"):
        stats = comparison.get(name) or {}
        if "error" in stats:
            _log("path, {}: {}".format(name, stats["error"]))
        else:
            _log("path, {}: {} poses, {} m long, largest step {} m, height range {} m".format(
                name, stats["poses"], stats["path_m"], stats["largest_step_m"],
                stats["z_range_m"]))


def _find_moving_first_time(inputs: Inputs, cloud, traj, state: dict, progress: Progress,
                            result: PipelineResult) -> bool:
    work = inputs.work
    flag = work / SKIP_MOVING_FILE

    def skip_asked() -> bool:
        return flag.exists()

    # The flag first, even over a finished search kept from a run before: the
    # bridge acked the skip, so this run sends no moved list.
    if skip_asked():
        return _moving_skipped(work, state, result)
    if (state.get("moved") and not state["moved"].get("skipped")
            and (work / "moved.json").is_file() and (work / "moved.pcd").is_file()):
        return bool(state["moved"].get("uploadable"))
    try:
        expected = mcap_lite.metadata_counts(inputs.bag_dir).get(LIDAR_TOPIC)
        counts, tally = moving.count(inputs.bag_file, cloud,
                                     lambda f: progress(STAGE_MOVING, f),
                                     expected_scans=expected, traj=traj, should_stop=skip_asked)
        moving.save_counts(counts, work / "counts.npz", tally, inputs.bag_file.name)
        found = moving.judge(counts, cloud, moving.DEFAULT_SENSITIVITY, {"scans": tally})
        moving.write_outputs(found, work, cloud)
        try:
            moving.write_preview(found, cloud, work / "moved.png")
        except Exception as error:  # a preview is never worth the run
            _log("preview not written: {}".format(error))
    except moving.Skipped:
        return _moving_skipped(work, state, result)
    except SystemExit as stop:
        result.warnings.append("the search for things that moved stopped: {}".format(stop.code))
        return False
    except Exception as error:  # noqa: BLE001 -- it costs the moved list, never the map
        import traceback
        traceback.print_exc(file=sys.stderr)
        result.warnings.append("the search for things that moved could not run ({}); the map "
                               "goes without a moved list".format(error))
        return False
    if skip_asked():
        # Asked while the verdict was being written: the bridge has said
        # "skipped", so it is. counts.npz stays, so FIND_MOVING is quick.
        return _moving_skipped(work, state, result)
    if not found.accepted:
        result.warnings.append(found.reason)
        state["moved"] = {"spots": None, "uploadable": False, "reason": found.reason}
        _write_json(work / "state.json", state)
        return False
    uploadable = True
    if (found.spots > MAX_MOVED_BLOBS or (work / "moved.json").stat().st_size > MAX_MOVED_BYTES
            or (work / "moved.pcd").stat().st_size > MAX_MOVED_CLOUD_BYTES):
        uploadable = False
        result.warnings.append("the moved list is too large to send ({} spots, {:,} points): "
                               "the map goes without it; look at the survey for a crowd or a "
                               "mis-registered pass".format(found.spots, len(found.moved_points)))
    state["moved"] = {"spots": found.spots, "points": int(len(found.moved_points)),
                      "uploadable": uploadable, "scans": tally}
    _write_json(work / "state.json", state)
    result.moved_spots = found.spots if uploadable else None
    return uploadable


def _moving_skipped(work: Path, state: dict, result: PipelineResult) -> bool:
    """Skip for now: no moved list goes up, and the result says so without a
    warning. Recorded as skipped, which the cache never reuses."""
    _log("survey {}: the search for things that moved was skipped".format(result.survey_id))
    state["moved"] = {"spots": None, "uploadable": False, "skipped": True}
    _write_json(work / "state.json", state)
    result.details["moving"] = "skipped"
    result.moved_spots = None
    return False


def _write_like(work: Path, floor: dict, grid: bytes) -> Path:
    (work / "grid.pgm").write_bytes(grid)
    yaml = work / "like.yaml"
    yaml.write_text(
        "image: grid.pgm\n"
        "resolution: {}\n".format(float(floor["resolution_m"]))
        + "origin: [{}, {}, 0.0]\n".format(float(floor["origin_xy_m"][0]), float(floor["origin_xy_m"][1]))
        + "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", encoding="utf-8")
    return yaml


def _planning(client: BackendClient, map_id: str, floor_index: int, raw: "np.ndarray",
              work: Path, config: PipelineConfig, progress: Progress,
              warnings: Optional[List[str]] = None) -> bool:
    """The planning grid on the stored grid's cells; True when it was stored.
    Also keeps the 3-D localisation cloud (localisation_cloud.py) from the same
    levelled cloud; a failure there goes into `warnings`."""
    mods = load()
    site_map = client.get_map(map_id)
    if site_map is None:
        raise PipelineError("the cloud has no map {}".format(map_id))
    floor = next((f for f in site_map.get("floors", []) if f.get("index") == floor_index), None)
    if floor is None:
        raise PipelineError("map {} has no floor {}".format(map_id, floor_index))
    survey_doc = json.loads(client.get_artifact(map_id, floor_index, "survey").decode("utf-8"))
    levelled, rotation, angle = localisation_cloud.levelled_cloud(raw, survey_doc)
    progress(STAGE_PLANNING, 0.15)
    out = work / "planning"
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    like = _write_like(out, floor, client.get_artifact(map_id, floor_index, "grid"))
    (out / "track.csv").write_bytes(client.get_artifact(map_id, floor_index, "track"))
    # Only this floor (planning_grid.py reads floors[0] as the --like grid's), and
    # the map's zones.
    _write_json(out / "map.json", {"map_id": map_id, "floors": [floor],
                                   "zones": site_map.get("zones", [])})
    mods["tf"].write_pcd(out / "levelled.pcd", levelled)
    # The 3-D localiser's map (localisation_cloud.py): the same levelled cloud,
    # thinned and cut as the localiser keeps it, beside the survey's other
    # results. Its failure costs the cloud localiser this map, never the grid.
    try:
        kept = localisation_cloud.keep(work, levelled, rotation, angle, map_id, floor_index,
                                       mods["tf"].write_pcd, "survey pipeline step 6")
        _log("localisation cloud kept: {:,} points, floor at {:.2f} m".format(
            kept["points"], kept["floor_z_m"]))
    except (PipelineError, ValueError, OSError, MemoryError) as error:
        if warnings is not None:
            warnings.append("the 3-D localisation cloud was not kept ({}); "
                            "scripts/make_localisation_cloud.py can make it later".format(error))
    del levelled
    progress(STAGE_PLANNING, 0.35)
    options = config.planning
    argv = [str(out / "levelled.pcd"), str(out / "track.csv"), "--like", str(like),
            "--map-json", str(out / "map.json"), "--out", str(out), "--name", "floor{}".format(floor_index),
            "--free", "walked", "--corridor", str(options.corridor_m), "--swept", str(options.swept_m),
            "--min-hits", str(options.min_hits),
            "--min-obstacle-area", str(options.min_obstacle_area_m2),
            "--min-path-coverage", str(options.min_path_coverage)]
    _log("planning_grid.py " + " ".join(argv))
    code = _tool("building the planning grid", lambda: mods["pg"].main(argv))
    (out / "levelled.pcd").unlink(missing_ok=True)
    stats = _read_json(out / "floor{}_planning.json".format(floor_index)) or {}
    pgm = out / "floor{}_planning.pgm".format(floor_index)
    if code != 0 or not pgm.is_file():
        because = ", ".join(stats.get("rejected_because") or []) or "exit {}".format(code)
        raise PipelineError("planning_grid.py refused it: {}".format({
            "path_coverage": "the walked path is not one connected free area "
                             "(coverage {:.0%})".format(stats.get("path_coverage") or 0),
            "cloud_not_level": "the map is still tilted after levelling",
        }.get(because, because)))
    progress(STAGE_UPLOAD_PLANNING)
    client.put_planning(map_id, floor_index, pgm.read_bytes())
    progress(STAGE_UPLOAD_PLANNING, 1.0)
    _log("planning grid stored for {} floor {} (levelled {:.2f} deg on the server)".format(
        map_id, floor_index, angle))
    return True


# --------------------------------------------------------------------------
# a merge: adding the survey to a map floor (0.0.57)
# --------------------------------------------------------------------------
#
# docs/superpowers/specs/2026-12-15-add-survey-to-map-design.md sec. 7 and 9.
# Steps 1-4 as for any survey (a tail: on its window's rebuild); then
#   5. the seed (sec. 2) and the gravity vectors (sec. 3), and the upload to
#      POST .../merges -- the cloud, track and moved layer in the survey's RAW
#      frame: the server levels the survey by fitting it (the levelling in a
#      floor's survey.json is never applied here);
#   5b. the server's fit (job merge_fit). A refused fit ends the run DONE with
#      the server's sentence (merge_note): the recording is fine, and a pin
#      from the console may fit it;
#   6. the planning grid of the survey's own footprint in the map frame, from
#      the pending merge's T_map_survey (a full 4x4) on the merge's canvas,
#      PUT to .../merges/{id}/planning stamped with that fit. A grid the
#      server will not take (the merge was discarded, replaced, refitted, or
#      the grid passes the canvas) is a warning, never a failed run: Apply
#      still works, with the server's cloud-only planning cells.
# The 3-D localisation cloud on the robot is not changed by a merge.

def _merge_note(result: PipelineResult, text: str, warn: bool = True) -> None:
    """The run's merge sentence (SurveyStatus.merge_note), and a warning."""
    text = str(text).strip()
    if len(text) > MERGE_NOTE_MAX:
        text = text[:MERGE_NOTE_MAX - 3].rstrip() + "..."
    result.merge_note = text
    if warn:
        result.warnings.append(text)


def _record_merge(survey_dir: Path, merge_id: str, work: Path, map_id: str, floor: int,
                  kind: str, window: sources.Window) -> None:
    path = Path(survey_dir) / WORK / MERGES_FILE
    doc = _read_json(path) or {}
    doc[merge_id] = {"work": str(Path(work).relative_to(survey_dir)), "map_id": map_id,
                     "floor_index": floor, "kind": kind,
                     "window": None if window is None else list(window), "posted_at": _now()}
    _write_json(path, doc)


def _survey_doc(client: BackendClient, map_id: str, floor: int) -> Optional[dict]:
    """The target floor's survey.json, or None (none, or unreadable)."""
    try:
        doc = json.loads(client.get_artifact(map_id, floor, "survey").decode("utf-8"))
    except (BackendError, ValueError, UnicodeDecodeError):
        return None
    return doc if isinstance(doc, dict) else None


def _names_survey(survey_doc: Optional[dict], survey_id: str) -> bool:
    """Was the floor built from this survey? (its survey.json says so)"""
    doc = survey_doc or {}
    named = (doc.get("survey") or {}).get("survey_id") if isinstance(doc.get("survey"), dict) else None
    cloud = (doc.get("source") or {}).get("cloud") if isinstance(doc.get("source"), dict) else None
    return named == survey_id or cloud == "{}.pcd".format(survey_id)


def _given_seed(survey_dir: Path, params: dict, window=None) -> Optional[dict]:
    """A seed someone gave: params' (a pin from the console, or START_SURVEY's
    located pose passed on by the bridge), else -- for a rescan only -- the
    one the bridge kept in the survey's survey.json ("seed" or "merge_seed").
    survey.json's seed is where the robot stood when the SURVEY began; a
    tail window starts somewhere else, so it takes only a pin, else the
    parent-track seed."""
    seed = params.get("seed")
    if seed is None and window is None:
        meta = _read_json(Path(survey_dir) / "survey.json") or {}
        seed = meta.get("seed") or meta.get("merge_seed")
    if seed is None:
        return None
    if hasattr(seed, "model_dump"):
        seed = seed.model_dump(mode="json")
    if isinstance(seed, str):
        seed = json.loads(seed)
    if not isinstance(seed, dict):
        raise PipelineError("the merge's seed is not a pose")
    return seed


def _lidar_mount_field(survey_dir: Path, params: dict) -> Optional[str]:
    """The upload's `lidar_mount` (JSON {x_m, y_m, yaw_deg}): the mount the
    bridge used -- params' (REPROCESS_SURVEY, the mount in use now), else the
    one kept in survey.json when the merge's seed was located. A MergeSeed is
    the lidar's pose; the server turns a console pin (base_link) into it with
    this. None when neither has a well-formed one (nothing is sent)."""
    mount = params.get("lidar_mount")
    if mount is None:
        mount = (_read_json(Path(survey_dir) / "survey.json") or {}).get("lidar_mount")
    if not isinstance(mount, dict):
        return None
    try:
        values = {key: float(mount[key]) for key in ("x_m", "y_m", "yaw_deg")}
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in values.values()):
        return None
    return json.dumps(values)


def _first_parent_pose(survey_dir: Path, bag_file: Path, recording) -> tuple:
    """(the parent path's poses, its first pose's stamp ns): the path the
    parent's track.csv came from -- the rebuild's when it kept up, else the
    live one."""
    parent = sources.choose(survey_dir, bag_file)
    if parent.source == sources.LIVE:
        poses = list(recording.live)
    else:
        poses = legs_check.read_odometry(parent.odometry_file)
    if not poses:
        raise PipelineError("the parent survey's path has no poses")
    poses.sort(key=lambda p: p[0])
    return poses, poses[0][0]


def _window_t0(survey_dir: Path, inputs: Inputs, window, recording) -> float:
    """The window's start -- seconds from the bag's start, the clock of
    `ros2 bag play --start-offset` -- on the lidar-header (recording) clock
    merge_seed counts on: the inverse of rebuild.window_from_header_clock,
    with the bag's start the window's rebuild recorded."""
    record = sources.read_record(survey_dir, window) or {}
    bag_start = record.get("bag_start_ns")
    if bag_start is None:
        from .rebuild import window_scans
        bag_start = window_scans(inputs.bag_file, None)[1]
    if bag_start is None:
        raise PipelineError("the recording has no messages to place the window on")
    return (int(bag_start) + float(window[0]) * 1e9 - float(recording.clock_offset_s) * 1e9
            - int(recording.epoch_ns)) / 1e9


def _tail_seed(survey_dir: Path, inputs: Inputs, window, map_id: str, floor: int,
               survey_doc: Optional[dict], recording, survey_id: str) -> tuple:
    """(seed dict, search radius, t0 on the recording clock) for a tail: the
    parent track's pose at the last good time, in the floor's frame
    (merge_seed.parent_track_seed). Only on a floor built from this survey."""
    from . import merge_seed

    if not _names_survey(survey_doc, survey_id):
        raise PipelineError("floor {} of map {} was not built from survey {}, so the tail has no "
                            "seed from its parent's path; place it on the map by hand (a pin) and "
                            "fit it again".format(floor, map_id, survey_id))
    parent_work = Path(survey_dir) / WORK
    track_csv = parent_work / "track.csv"
    if not track_csv.is_file():
        raise PipelineError("the parent survey's path (pipeline/track.csv) is not on this robot, so "
                            "the tail has no seed; process the survey first, or place the tail by "
                            "hand (a pin)")
    parent_track = _tool("reading the parent's path", lambda: load()["pg"].read_track(track_csv))
    check_doc = legs_check.load(parent_work / "legs_check.json")
    check = legs_check.from_json(check_doc) if check_doc else None
    t0 = _window_t0(survey_dir, inputs, window, recording)
    poses, first = _first_parent_pose(survey_dir, inputs.bag_file, recording)
    # track.csv's t is 0 at the parent path's first pose (Check.path_t0 is not
    # kept in legs_check.json, so it is measured again here).
    path_t0 = (int(first) - int(recording.epoch_ns)) / 1e9
    t0_path = t0 - path_t0
    # The last good time before t0: the loss this window follows (a flag
    # earlier in the recording, since recovered from, is not it).
    t_good = merge_seed.t_good_s(parent_track, check, before_s=t0_path)
    if t_good is None or t_good > t0_path:
        # No loss before the window (or none at all): the parent's pose at t0 is the seed.
        t_good = t0_path
    # A parent path that stops before t0 -- a rebuild stopped short of a break
    # in the live path (rebuild.py THE BREAK) ends at its cut, so its track
    # holds neither the break nor a flag -- is last known at its end: the seed
    # is taken there, and the walk and the turn from there to t0 are added
    # (the pose is never read past the track's end as if the robot stood).
    t_good = min(t_good, float(np.asarray(parent_track, dtype=np.float64)[-1, 0]))
    walked =merge_seed.walked_m(recording, t_good, t0, path_t0)
    seed, radius = merge_seed.parent_track_seed(
        parent_track, t_good, None, walked, map_id=map_id, floor_index=floor,
        survey_doc=survey_doc, recording=recording, t0_s=t0, path_t0_s=path_t0, poses=poses)
    _log("survey {}: tail seed from the parent's path at {:.1f} s (t0 {:.1f} s, walked {:.1f} m "
         "between): ({:.2f}, {:.2f}) m, {:.0f} deg, search radius {:.1f} m".format(
             survey_id, t_good, t0, walked, seed.x_m, seed.y_m, seed.yaw_deg, radius))
    return seed.model_dump(mode="json"), radius, t0


def _merge_fields(survey_dir: Path, params: dict, config: PipelineConfig, client: BackendClient,
                  inputs: Inputs, map_id: str, floor: int, survey_id: str,
                  result: PipelineResult) -> Dict[str, str]:
    """The merge upload's text fields: survey_id, kind, seed (+ its search
    radius for a tail), g_new_raw and, when the floor's base survey is known,
    g_base_raw with parent_survey_id (spec sec. 3)."""
    from . import merge_seed

    window = inputs.window
    kind = "tail" if window is not None else "rescan"
    fields: Dict[str, str] = {"survey_id": survey_id, "kind": kind}
    try:
        recording = legs_check.read_recording(inputs.bag_file)
    except (OSError, mcap_lite.McapError, ValueError) as error:
        raise PipelineError("the recording could not be read for the merge's gravity: {}"
                            .format(error)) from None
    survey_doc = _survey_doc(client, map_id, floor)
    seed = _given_seed(survey_dir, params, window)
    t0 = None
    if window is not None and seed is None:
        seed, radius, t0 = _tail_seed(survey_dir, inputs, window, map_id, floor, survey_doc,
                                      recording, survey_id)
        fields["seed_radius_m"] = repr(round(float(radius), 3))
    if seed is None:
        raise PipelineError("the merge has no seed (where the robot stood on map {} floor {} when "
                            "the survey began); place it on the map by hand and fit it again"
                            .format(map_id, floor))
    if seed.get("map_id") != map_id or int(seed.get("floor_index", -1)) != floor:
        raise PipelineError("the merge's seed is on map {} floor {}, not map {} floor {}".format(
            seed.get("map_id"), seed.get("floor_index"), map_id, floor))
    fields["seed"] = json.dumps(seed, allow_nan=False)
    mount = _lidar_mount_field(survey_dir, params)
    if mount is not None:
        fields["lidar_mount"] = mount
    result.details["merge"] = {"kind": kind, "seed_source": seed.get("source")}
    # Gravity, raw lidar frame, pointing up while still.
    try:
        if window is not None:
            if t0 is None:
                t0 = _window_t0(survey_dir, inputs, window, recording)
            g_new = merge_seed.window_gravity(inputs.bag_file, t0, epoch_ns=recording.epoch_ns)
        else:
            g_new = merge_seed.base_gravity(inputs.bag_file, recording)
    except ValueError as error:
        raise PipelineError("the merge needs the survey's still IMU reading: {}".format(error)) \
            from None
    fields["g_new_raw"] = json.dumps([float(v) for v in g_new])
    base, parent = _base_gravity(config, inputs, recording, survey_doc, survey_id, window)
    if base is not None:
        fields["g_base_raw"] = json.dumps([float(v) for v in base])
        fields["parent_survey_id"] = parent
    result.details["merge"]["base_gravity"] = parent
    return fields


def _base_gravity(config: PipelineConfig, inputs: Inputs, recording, survey_doc: Optional[dict],
                  survey_id: str, window) -> tuple:
    """(the floor's base survey gravity, raw, and that survey's id), or
    (None, None): a tail's own bag; a rescan's base survey when the floor's
    survey.json names one this robot still has. Otherwise none is sent, and
    the server uses the floor's map_gravity, or the map's up."""
    from . import merge_seed

    try:
        if window is not None:
            return merge_seed.base_gravity(inputs.bag_file, recording), survey_id
        named = ((survey_doc or {}).get("survey") or {}).get("survey_id")
        if not isinstance(named, str) or not named or named == survey_id:
            return None, None
        try:
            base_dir = config.survey_dir_for(named)
            _, base_bag = sources.find_lidar_bag(base_dir)
        except (ValueError, PipelineError):
            _log("merge: the floor's base survey {} is not on this robot; no base gravity".format(named))
            return None, None
        return merge_seed.base_gravity(base_bag), named
    except (ValueError, OSError, mcap_lite.McapError) as error:
        _log("merge: no base gravity ({})".format(error))
        return None, None


def _merge(survey_dir: Path, params: dict, config: PipelineConfig, progress: Progress,
           result: PipelineResult, client: Optional[BackendClient], inputs: Inputs, raw,
           cloud_path: Path, track_path: Path, moved_ok: bool) -> None:
    survey_id = result.survey_id
    map_id = params.get("map_id")
    if not map_id:
        raise PipelineError("a merge needs the map it adds the survey to")
    floor = int(params.get("floor_index", 0))
    result.map_id = map_id
    client = client or BackendClient(config.cloud_api_url, config.cloud_api_key,
                                     config.http_timeout_s, config.upload_timeout_s)
    progress(STAGE_MERGE_SEED)
    if client.get_map(map_id) is None:
        raise PipelineError("the cloud has no map {} to add the survey to".format(map_id))
    fields = _merge_fields(survey_dir, params, config, client, inputs, map_id, floor, survey_id,
                           result)
    progress(STAGE_UPLOAD)
    files = [("cloud", cloud_path, "{}.pcd".format(survey_id), "application/octet-stream"),
             ("track", track_path, "{}-track.csv".format(survey_id), "text/csv")]
    if moved_ok:
        files += [("moved", inputs.work / "moved.json", "moved.json", "application/json"),
                  ("moved_cloud", inputs.work / "moved.pcd", "moved.pcd", "application/octet-stream")]
    answer = client.post_merge(map_id, floor, fields, files, sent=lambda done, total: progress(
        STAGE_UPLOAD, done / max(total, 1)))
    merge_id = str(answer["merge_id"])
    job = answer.get("job") or {}
    result.merge_id = merge_id
    _record_merge(survey_dir, merge_id, inputs.work, map_id, floor, fields["kind"], inputs.window)
    _log("survey {}: uploaded to map {} floor {} as merge {} (job {})".format(
        survey_id, map_id, floor, merge_id, job.get("job_id")))
    progress(STAGE_MERGE_FIT)
    waited = time.monotonic()
    job = client.wait_job(
        job["job_id"], config.job_timeout_s, config.job_poll_s,
        on_update=lambda j: progress(STAGE_MERGE_FIT, min((time.monotonic() - waited) / 120.0, 0.95)))
    made = job.get("result") or {}
    result.details.setdefault("merge", {})["merge_id"] = merge_id
    if made.get("outcome") == "replaced":
        _merge_note(result, "a newer survey replaced this one on map {} floor {} while it was being "
                            "fitted; nothing is waiting from this run".format(map_id, floor))
        result.planning = False
        return
    if made.get("refusal"):
        # Not a failed run: the recording is fine, and the console can place it by hand.
        result.details["merge"]["refusal"] = made["refusal"]
        _merge_note(result, made["refusal"], warn=False)
        result.planning = False
        _log("survey {}: the fit was refused: {}".format(survey_id, made["refusal"]))
        return
    track = _tool("reading the survey's path", lambda: load()["pg"].read_track(track_path))
    _merge_grid(client, map_id, floor, merge_id, raw, track, inputs.work, config, progress, result)


def _merge_planning_only(survey_dir: Path, params: dict, config: PipelineConfig,
                         progress: Progress, result: PipelineResult,
                         client: Optional[BackendClient], window: sources.Window) -> None:
    """REPROCESS_SURVEY {survey_id, merge_id}: only step 6, for the pending
    merge's CURRENT fit (a refit moved it), from the cloud and track the
    merge's run kept -- the recording itself is not needed."""
    progress(STAGE_CHECKING)
    merge_id = str(params["merge_id"])
    entry = (_read_json(survey_dir / WORK / MERGES_FILE) or {}).get(merge_id)
    if not isinstance(entry, dict) or not entry.get("work") or not entry.get("map_id"):
        raise PipelineError("merge {} was not posted from survey {} on this robot, so its planning "
                            "grid cannot be built here".format(merge_id, result.survey_id))
    map_id = str(entry["map_id"])
    floor = int(entry.get("floor_index") or 0)
    kept = entry.get("window")
    kept = None if kept is None else (float(kept[0] or 0.0), None if kept[1] is None else float(kept[1]))
    asked = []
    if params.get("map_id") and str(params["map_id"]) != map_id:
        asked.append("map {} (it is on map {})".format(params["map_id"], map_id))
    if params.get("floor_index") is not None and int(params["floor_index"]) != floor:
        asked.append("floor {} (it is on floor {})".format(params["floor_index"], floor))
    if window is not None and window != kept:
        asked.append("window {} (it was made from {})".format(
            sources.window_name(window), "the whole survey" if kept is None else sources.window_name(kept)))
    if asked:
        raise PipelineError("merge {} does not match what was asked: {}".format(
            merge_id, "; ".join(asked)))
    work = survey_dir / entry["work"]
    cloud_path, track_path = work / "cloud.pcd", work / "track.csv"
    if not (cloud_path.is_file() and track_path.is_file()):
        raise PipelineError("survey {}'s cloud and path for merge {} are not kept on this robot "
                            "({}), so its planning grid cannot be built here".format(
                                result.survey_id, merge_id, work))
    mods = load()
    raw = _tool("reading the survey's map", lambda: mods["pf"].read_xyz(cloud_path))
    track = _tool("reading the survey's path", lambda: mods["pg"].read_track(track_path))
    result.map_id = map_id
    result.merge_id = merge_id
    client = client or BackendClient(config.cloud_api_url, config.cloud_api_key,
                                     config.http_timeout_s, config.upload_timeout_s)
    _merge_grid(client, map_id, floor, merge_id, raw, track, work, config, progress, result)


def _merge_grid(client: BackendClient, map_id: str, floor: int, merge_id: str, raw, track,
                work: Path, config: PipelineConfig, progress: Progress,
                result: PipelineResult) -> None:
    """Step 6 for a merge: the pending merge's fit and canvas, the grid, the
    PUT. Every way the server can turn it down is a note, never an error."""
    progress(STAGE_MERGE_PLANNING)
    # Any answer the server gives -- or none -- is a note: the merge posted
    # and fitted, and Apply uses the server's planning cells without this.
    try:
        pending = client.get_pending_merge(map_id, floor)
    except BackendError as error:
        result.planning = False
        _merge_note(result, "no planning grid was made for the merge: the cloud could not be asked for "
                            "the fit ({})".format(getattr(error, "detail", None) or error))
        return
    fit = (pending or {}).get("fit") or {}
    problem = None
    if pending is None:
        problem = "no survey is waiting to be added to the floor any more (it was applied, " \
                  "discarded or expired)"
    elif pending.get("merge_id") != merge_id:
        problem = "a newer survey replaced this one on the floor"
    elif pending.get("state") == "refused":
        problem = fit.get("refusal") or "the fit was refused"
    elif pending.get("state") != "ready":
        problem = {"stale": "the floor's map changed since the survey was fitted; fit it again",
                   "fitting": "the survey is being fitted again; build the grid once it is done"
                   }.get(pending.get("state"), "the merge is {}".format(pending.get("state")))
    elif len(fit.get("T_map_survey") or []) != 16:
        problem = "the server sent no fit"
    elif pending.get("canvas") is None:
        problem = "the server sent no canvas for the merge"
    if problem is not None:
        result.planning = False
        _merge_note(result, "no planning grid was made for the merge: {}".format(problem))
        return
    try:
        site_map = client.get_map(map_id) or {}
    except BackendError as error:
        result.planning = False
        _merge_note(result, "no planning grid was made for the merge: the cloud could not be asked for "
                            "the map ({})".format(getattr(error, "detail", None) or error))
        return
    floor_doc = next((f for f in site_map.get("floors", []) if f.get("index") == floor), {})
    try:
        pgm, origin, resolution = _planning_merge(raw, track, fit["T_map_survey"], pending["canvas"],
                                                  floor_doc, work, config, progress, floor)
    except PipelineError as error:
        result.planning = False
        _merge_note(result, "no planning grid was made for the merge ({}); Apply uses the "
                            "server's planning cells there".format(error))
        return
    progress(STAGE_UPLOAD_PLANNING)
    try:
        client.put_merge_planning(map_id, floor, merge_id, pgm, origin_xy_m=origin,
                                  resolution_m=resolution, T_map_survey=fit["T_map_survey"])
    except BackendError as error:
        # Discarded or replaced (404/409), refitted (409), a grid past the
        # canvas (422), or any other answer or none at all (spec sec. 7: a
        # merge that posted and fitted never fails on the planning step).
        # The merge is still the server's to apply.
        result.planning = False
        _merge_note(result, "the planning grid was not stored with the merge: {}".format(
            getattr(error, "detail", None) or error))
        return
    result.planning = True
    progress(STAGE_UPLOAD_PLANNING, 1.0)
    _log("merge {}: planning grid stored for map {} floor {} ({} x {} cells from {})".format(
        merge_id, map_id, floor, *_pgm_size(pgm), origin))


def _pgm_size(pgm: bytes) -> tuple:
    parts = pgm.split(maxsplit=3)
    return int(parts[1]), int(parts[2])


def _planning_merge(raw, track, T_map_survey, canvas: dict, floor_doc: dict, work: Path,
                    config: PipelineConfig, progress: Progress, floor_index: int) -> tuple:
    """(PGM bytes, origin [x, y], resolution): the planning grid of the survey's
    own footprint in the MAP frame. The raw cloud and the raw track go through
    the fit's full 4x4 (x_map = R x_raw + t) -- never a survey.json levelling
    -- and planning_grid.py (vendored, unchanged) builds the grid on a frame
    that is the survey's points and path plus FOOTPRINT_MARGIN_M, on the
    canvas's cells and cut to the canvas (a grid with cells past it is
    refused). Its --like structure is the survey's own returns in the
    localisation band; zones are not burned in (the server never burns them
    into a stored planning grid)."""
    mods = load()
    pg = mods["pg"]
    T = np.asarray(T_map_survey, dtype=np.float64).reshape(4, 4)
    if not np.all(np.isfinite(T)):
        raise PipelineError("the fit's transform is not finite")
    R, t = T[:3, :3], T[:3, 3]
    cloud = np.asarray(raw, dtype=np.float64).reshape(-1, 3) @ R.T + t
    path = np.array(track, dtype=np.float64)
    path[:, 1:4] = path[:, 1:4] @ R.T + t
    res = float(canvas["resolution_m"])
    origin = np.asarray(canvas["origin_xy_m"], dtype=np.float64)
    size = np.asarray(canvas["size_cells"], dtype=np.int64)
    lo = np.minimum(cloud[:, :2].min(axis=0), path[:, 1:3].min(axis=0)) - FOOTPRINT_MARGIN_M
    hi = np.maximum(cloud[:, :2].max(axis=0), path[:, 1:3].max(axis=0)) + FOOTPRINT_MARGIN_M
    first = np.clip(np.floor((lo - origin) / res).astype(np.int64), 0, size)
    last = np.clip(np.ceil((hi - origin) / res).astype(np.int64), 0, size)
    if np.any(last <= first):
        raise PipelineError("the survey does not lie on the merge's canvas")
    width, height = (int(v) for v in last - first)
    corner = [float(origin[0] + first[0] * res), float(origin[1] + first[1] * res)]
    frame = pg.Frame(res, (corner[0], corner[1]), width, height)
    progress(STAGE_MERGE_PLANNING, 0.2)
    floor_z = floor_doc.get("floor_z_m")
    if floor_z is None:
        floor_z = float(mods["pf"].find_ground(cloud, 0.5, 10.0))
    floor_z = float(floor_z)
    height_above = cloud[:, 2] - floor_z
    band = cloud[(height_above >= STRUCTURE_BAND_M[0]) & (height_above <= STRUCTURE_BAND_M[1])]
    rows, cols, inside = frame.cells(band[:, :2])
    hits = np.bincount(rows[inside] * width + cols[inside],
                       minlength=width * height).reshape(height, width)
    like = np.where(hits >= STRUCTURE_MIN_HITS, 0, 205).astype(np.uint8)
    out = work / "planning-merge"
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    like_doc = {"resolution_m": res, "origin_xy_m": corner}
    like_yaml = _write_like(out, like_doc, b"P5\n%d %d\n255\n" % (width, height) + like.tobytes())
    _write_track(out / "track.csv", path)
    _write_json(out / "map.json", {"map_id": None, "zones": [], "floors": [{
        "index": floor_index, "floor_z_m": floor_z, "resolution_m": res, "origin_xy_m": corner,
        "size_cells": [width, height]}]})
    mods["tf"].write_pcd(out / "survey-in-map.pcd", cloud)
    del cloud
    progress(STAGE_MERGE_PLANNING, 0.4)
    options = config.planning
    name = "floor{}".format(floor_index)
    argv = [str(out / "survey-in-map.pcd"), str(out / "track.csv"), "--like", str(like_yaml),
            "--map-json", str(out / "map.json"), "--out", str(out), "--name", name,
            "--free", "walked", "--corridor", str(options.corridor_m), "--swept", str(options.swept_m),
            "--min-hits", str(options.min_hits),
            "--min-obstacle-area", str(options.min_obstacle_area_m2),
            "--min-path-coverage", str(options.min_path_coverage)]
    _log("planning_grid.py (merge) " + " ".join(argv))
    code = _tool("building the merge's planning grid", lambda: pg.main(argv))
    (out / "survey-in-map.pcd").unlink(missing_ok=True)
    stats = _read_json(out / "{}_planning.json".format(name)) or {}
    pgm = out / "{}_planning.pgm".format(name)
    if code != 0 or not pgm.is_file():
        because = ", ".join(stats.get("rejected_because") or []) or "exit {}".format(code)
        raise PipelineError("planning_grid.py refused it: {}".format({
            "path_coverage": "the walked path is not one connected free area "
                             "(coverage {:.0%})".format(stats.get("path_coverage") or 0),
            "cloud_not_level": "the survey is still tilted in the map's frame",
        }.get(because, because)))
    return pgm.read_bytes(), corner, res


def _write_track(path: Path, track) -> None:
    path.write_text("t,x,y,z\n" + "".join("{:.3f},{:.4f},{:.4f},{:.4f}\n".format(*row)
                                         for row in np.asarray(track)), encoding="utf-8")


# --------------------------------------------------------------------------
# find-moving
# --------------------------------------------------------------------------

def run_find_moving(params: dict, config: PipelineConfig, report: Optional[Report] = None,
                    client: Optional[BackendClient] = None) -> PipelineResult:
    progress = Progress(FIND_MOVING_PLAN, report)
    result = PipelineResult(survey_id=params.get("survey_id"), map_id=params.get("map_id"))
    started = time.time()
    try:
        _find_moving(params, config, progress, result, client)
    except ValueError as error:   # a survey id that is not a plain name
        result.error = str(error)
    except PipelineError as error:
        result.error = str(error)
    except BackendError as error:
        result.error = str(error)
    except MemoryError:
        result.error = "the robot ran out of memory looking for things that moved"
    result.details["seconds"] = round(time.time() - started, 1)
    return result


def _find_moving(params: dict, config: PipelineConfig, progress: Progress,
                 result: PipelineResult, client: Optional[BackendClient]) -> None:
    mods = load()
    progress(STAGE_CHECKING)
    survey_id = params["survey_id"]
    map_id = params["map_id"]
    floor = int(params.get("floor_index", 0))
    sensitivity = float(params.get("sensitivity", moving.DEFAULT_SENSITIVITY))
    survey_dir = config.survey_dir_for(survey_id)
    work = survey_dir / WORK
    cloud_path = work / "cloud.pcd"
    if not cloud_path.is_file():
        raise PipelineError("survey {} is no longer kept on this robot (or was never processed "
                            "here), so it cannot be searched again".format(survey_id))
    with retention.Running(survey_dir):
        _find_moving_in(survey_id, map_id, floor, sensitivity, survey_dir, work, cloud_path,
                        config, progress, result, client, mods)


def _find_moving_in(survey_id, map_id, floor, sensitivity, survey_dir, work, cloud_path, config,
                    progress, result, client, mods) -> None:
    client = client or BackendClient(config.cloud_api_url, config.cloud_api_key,
                                     config.http_timeout_s, config.upload_timeout_s)
    # The map floor must still be the one this survey made: a re-survey of the
    # floor replaces its cloud, and this layer would land on someone else's map.
    survey_doc = json.loads(client.get_artifact(map_id, floor, "survey").decode("utf-8"))
    source = (survey_doc.get("source") or {}).get("cloud")
    if source != "{}.pcd".format(survey_id):
        raise PipelineError("floor {} of map {} was not made from survey {} (it was made from "
                            "{}), so its moved list cannot be redone from this recording".format(
                                floor, map_id, survey_id, source or "an upload"))
    progress(STAGE_CLOUD)
    cloud = _tool("reading the survey's map", lambda: mods["pf"].read_xyz(cloud_path))
    progress(STAGE_REJUDGE)
    counts_path = work / "counts.npz"
    if counts_path.is_file():
        counts, meta = moving.load_counts(counts_path)
        progress(STAGE_REJUDGE, 0.3)
    else:
        try:
            inputs = Inputs(survey_dir)
        except PipelineError:
            raise PipelineError("survey {}'s recording and its saved counts are both gone; it "
                                "cannot be searched again".format(survey_id)) from None
        expected = mcap_lite.metadata_counts(inputs.bag_dir).get(LIDAR_TOPIC)
        # The same path the map was made with: the rebuild's when it was used.
        traj = _tool("reading the recording's path",
                     lambda: mods["sb"].read_trajectory(inputs.odometry_file))
        if isinstance(traj, int):
            raise PipelineError("survey {}'s path is gone; it cannot be searched again"
                                .format(survey_id))
        counts, tally = moving.count(inputs.bag_file, cloud,
                                     lambda f: progress(STAGE_REJUDGE, 0.9 * f),
                                     expected_scans=expected, traj=traj)
        moving.save_counts(counts, counts_path, tally, inputs.bag_file.name)
        meta = {"scans": tally}
    found = moving.judge(counts, cloud, sensitivity, meta)
    if not found.accepted:
        raise PipelineError(found.reason)
    out = work / "find_moving" / "s{:.2f}".format(sensitivity)
    moving.write_outputs(found, out, cloud)
    if (found.spots > MAX_MOVED_BLOBS or (out / "moved.json").stat().st_size > MAX_MOVED_BYTES
            or (out / "moved.pcd").stat().st_size > MAX_MOVED_CLOUD_BYTES):
        raise PipelineError("at sensitivity {:.2f} the moved list is too large to send ({} spots, "
                            "{:,} points); try a lower sensitivity".format(
                                sensitivity, found.spots, len(found.moved_points)))
    progress(STAGE_UPLOAD_MOVED)
    # Raw frame, like the survey upload: the server levels both as it levelled
    # that survey. The points replace the floor's moved.pcd, so the map
    # editor's Remove works on every new spot.
    answer = client.put_moved(map_id, floor, out / "moved.json", out / "moved.pcd", frame="survey")
    result.moved_spots = found.spots
    result.details.update({"sensitivity": sensitivity, "version": answer.get("version"),
                           "dropped": len(answer.get("dropped") or []),
                           "added": len(answer.get("added") or []),
                           "moved_cloud_replaced": answer.get("moved_cloud_replaced")})
    progress(STAGE_UPLOAD_MOVED, 1.0)
