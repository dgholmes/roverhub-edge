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
from .common import (FIND_MOVING_PLAN, PROCESS_PLAN, SKIP_MOVING_FILE, STAGE_CHECKING, STAGE_CLOUD,
                     STAGE_MOVING, STAGE_PLANNING, STAGE_REJUDGE, STAGE_REPLAY, STAGE_SERVER,
                     STAGE_TIDY, STAGE_TRACK, STAGE_UPLOAD, STAGE_UPLOAD_MOVED,
                     STAGE_UPLOAD_PLANNING, PipelineError, PipelineResult, Progress, Report)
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

class Inputs:
    """The survey's bag, and the map and /Odometry steps 2-4 read: the
    rebuild's when it kept up, else the live ones (sources.choose).
    `prefer="live"` forces the live ones."""

    def __init__(self, survey_dir: Path, prefer: Optional[str] = None):
        self.dir = Path(survey_dir)
        if not self.dir.is_dir():
            raise PipelineError("there is no survey recording at {}".format(self.dir))
        self.bag_dir, self.bag_file = sources.find_lidar_bag(self.dir)
        chosen = sources.choose(self.dir, self.bag_file, prefer)
        self.source = chosen.source
        self.source_why = chosen.why
        self.map_file = chosen.map_file
        self.odometry_file = chosen.odometry_file
        self.work = self.dir / WORK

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
            data = legs_check.load(sources.rebuild_dir(inputs.dir) / name)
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
    progress = Progress(PROCESS_PLAN, report)
    survey_id = params.get("survey_id") or Path(survey_dir).name
    result = PipelineResult(survey_id=survey_id)
    started = time.time()
    work = Path(survey_dir) / WORK
    try:
        if not Path(survey_dir).is_dir():
            raise PipelineError("there is no survey recording at {}".format(survey_dir))
        if fresh and work.exists():
            for item in work.iterdir():
                if item.name in (sources.REBUILD, sources.LOOPCLOSED, "pipeline.log"):
                    continue
                if item.is_dir():
                    shutil.rmtree(item)
                else:
                    item.unlink()
        with retention.Running(survey_dir):
            _process(Path(survey_dir), params, config, progress, result, client, source)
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


def _process(survey_dir: Path, params: dict, config: PipelineConfig, progress: Progress,
             result: PipelineResult, client: Optional[BackendClient],
             source: Optional[str] = None) -> None:
    mods = load()
    progress(STAGE_CHECKING)
    inputs = Inputs(survey_dir, prefer=source)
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
    record = sources.read_record(survey_dir)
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
    _replay_stage(survey_dir, params, config, client, result, inputs, record)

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

    # 7. the disk: checked, never tidied. Since 2026-12-16 (operator) nothing
    # deletes a survey's originals automatically; a disk short of space is an
    # alert (retention.disk_check), and freeing it is a person's decision.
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
