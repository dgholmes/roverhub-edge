"""The bridge's entry points: run the pipeline in its own process, await the result.

    result = await process_survey(survey_dir, params, report, config=cfg)
    result = await find_moving(params, report, config=cfg)

Why a separate process, not a thread: the moving-object search is minutes of
numpy in Python loops (see guide 17 for the Jetson's numbers). In a thread it
would hold the GIL between numpy calls and starve the bridge's event loop --
the loop that carries E-Stop, drive and telemetry. In its own process, at a
lower priority (`nice`), the bridge keeps its cores; and a numpy MemoryError or
a crash costs the survey run, never the bridge. Cancelling the awaiting task
stops the process.

The child (`python -m survey_pipeline _child`) reads its job -- command,
directory, params, config including the device key -- as one JSON line on
stdin, so the key never appears in `ps`. It writes one JSON event per line on
stdout:

    {"type": "progress", "stage": "finding things that moved", "progress": 0.31}
    {"type": "result", "result": {...PipelineResult...}}

and its log (everything the vendored tools print) to
`<survey_dir>/pipeline/pipeline.log` (`find_moving.log` for FIND_MOVING).

Before the child, process_survey rebuilds the map from the recording
(rebuild.py: FAST-LIO2 re-run on the survey's bag), HERE, in the bridge's
process and at its priority -- never inside the child, whose `nice` its
children would inherit. The rebuild takes the first REBUILD_SHARE of the
run's 0..1; the child's own 0..1 is scaled into the rest. When the rebuild
did not keep up, the child's stages carry a note saying the live map is in
use, and the result a warning (written by the child from rebuild.json).
"""
from __future__ import annotations

import asyncio
import dataclasses
import inspect
import json
import logging
import os
from pathlib import Path
from typing import Any, Optional

from . import rebuild as rebuild_module
from . import sources
from .common import REBUILD_SHARE, STAGE_REBUILD, PipelineRefused, PipelineResult, Report
from .retention import RUNNING_FILE
from .config import PipelineConfig

logger = logging.getLogger("survey_pipeline")

EDGE_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_TIMEOUT_S = 3 * 3600.0
STOP_GRACE_S = 5.0


def _plain(params: Any) -> dict:
    if hasattr(params, "model_dump"):
        return params.model_dump(mode="json")
    return dict(params)


async def _call_report(report: Optional[Report], stage: str, progress: float) -> None:
    if report is None:
        return
    try:
        outcome = report(stage, progress)
        if inspect.isawaitable(outcome):
            await outcome
    except Exception:  # a broken progress callback must not end the run
        logger.exception("survey pipeline: the progress callback failed")


async def _run(job: dict, config: PipelineConfig, report: Optional[Report], log_path: Optional[Path],
               timeout_s: float) -> PipelineResult:
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(p for p in (str(EDGE_ROOT), env.get("PYTHONPATH", "")) if p)
    # Leave cores for the bridge and Nav2: numpy's own thread pools stay small.
    for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
        env.setdefault(name, "2")
    log = None
    if log_path is not None:
        try:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log = open(log_path, "ab")
        except OSError:
            log = None
    try:
        process = await asyncio.create_subprocess_exec(
            config.python, "-m", "survey_pipeline", "_child",
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
            stderr=log if log is not None else asyncio.subprocess.DEVNULL,
            cwd=str(EDGE_ROOT), env=env)
    except OSError as error:
        if log is not None:
            log.close()
        return PipelineResult(survey_id=job["params"].get("survey_id"),
                              error="could not start the survey pipeline ({})".format(error))
    result: Optional[PipelineResult] = None

    async def pump() -> None:
        nonlocal result
        assert process.stdin is not None and process.stdout is not None
        try:
            process.stdin.write((json.dumps({**job, "config": config.to_json()}) + "\n").encode("utf-8"))
            await process.stdin.drain()
            process.stdin.close()
        except (BrokenPipeError, ConnectionResetError):
            pass    # it died at start-up; its exit code and log say why
        while True:
            line = await process.stdout.readline()
            if not line:
                break
            try:
                event = json.loads(line.decode("utf-8"))
            except ValueError:
                continue
            if event.get("type") == "progress":
                await _call_report(report, str(event.get("stage")), float(event.get("progress", 0.0)))
            elif event.get("type") == "result":
                result = PipelineResult.from_json(event.get("result") or {})
        await process.wait()

    try:
        await asyncio.wait_for(pump(), timeout_s)
    except asyncio.TimeoutError:
        await _stop(process)
        return PipelineResult(survey_id=job["params"].get("survey_id"),
                              error="the survey pipeline did not finish in {:.0f} min and was "
                                    "stopped; the recording is kept".format(timeout_s / 60))
    except asyncio.CancelledError:
        await _stop(process)
        _clear_running(job)
        raise
    finally:
        if log is not None:
            log.close()
    if result is None:
        where = " (see {})".format(log_path) if log_path is not None else ""
        return PipelineResult(survey_id=job["params"].get("survey_id"),
                              error="the survey pipeline stopped unexpectedly, exit {}{}".format(
                                  process.returncode, where))
    return result


def _clear_running(job: dict) -> None:
    """A child stopped by a cancel (a new survey taking over, 0.0.60) is
    SIGTERMed and never runs its own `with retention.Running` exit, so its
    pipeline/.running would hold the recording from retention for
    RUNNING_STALE_S (6 h). The child is gone by now: the marker is its, and
    is removed here. Best effort."""
    survey_dir = job.get("survey_dir")
    if not survey_dir:
        return
    try:
        (Path(survey_dir) / "pipeline" / RUNNING_FILE).unlink()
    except FileNotFoundError:
        pass
    except OSError:
        logger.exception("survey pipeline: could not remove the stopped run's %s", RUNNING_FILE)


async def _stop(process) -> None:
    if process.returncode is not None:
        return
    try:
        process.terminate()
        await asyncio.wait_for(process.wait(), STOP_GRACE_S)
    except ProcessLookupError:
        return
    except asyncio.TimeoutError:
        process.kill()
        await process.wait()


async def process_survey(survey_dir, params, report: Optional[Report] = None, *,
                         config: Optional[PipelineConfig] = None, fresh: bool = False,
                         timeout_s: float = DEFAULT_TIMEOUT_S,
                         rebuilder=None, rebuild: Optional[bool] = None,
                         reprocess: bool = False, rebuild_watch=None,
                         window=None, rebuild_enabled: Optional[bool] = None,
                         rebuild_rate: Optional[float] = None,
                         rebuild_retry: Optional[bool] = None) -> PipelineResult:
    """After Stop & save (the map already saved with fastlio.save_fastlio_map
    and the recorders stopped): rebuild the map from the recording (unless
    SURVEY_REBUILD=0), then make the draft map from `survey_dir` and upload
    it. `params` is the survey's StartSurveyParams (name, floor_index, map_id,
    survey_id, floor_label). `report(stage, progress)` gets plain-words
    stages and the whole run's 0..1. Never raises for a failed run: see
    PipelineResult.error. Cancelling it stops the rebuild's processes or the
    child, whichever runs. `rebuilder` replaces rebuild.rebuild_survey (tests).

    REPROCESS_SURVEY (0.0.29) runs it again with `reprocess=True`: the run
    uploads again, to `params`' map and floor -- a None map_id is a new map,
    never the one the last run cached. `rebuild=True` ("Rebuild from
    recording") runs the rebuild fresh first, even on a device with
    SURVEY_REBUILD=0: someone asked for it. `rebuild` False or None is the
    rebuild as after Stop & save (a finished one is reused). `rebuild_watch`
    (a rebuild.RebuildWatch, 0.0.53) hears the rebuild's attempts as they go:
    the bridge's preview map and numbers.

    `window` = (start, end), seconds from the bag's start (end None = to the
    end), rebuilds only that part of the recording (rebuild.py, A WINDOW),
    turning the rebuild on as `rebuild=True` does. A window the bag cannot
    give raises PipelineRefused (REJECTED_MERGE_WINDOW) before anything runs.
    A window whose path the legs flag ends done with the check's numbers in
    `details["rebuild"]` and nothing uploaded; one that was not rebuilt ends
    with an error. Neither ever falls back to the live map.

    `rebuild_enabled` (0.0.60) is the survey's own switch,
    StartSurveyParams.rebuild, kept in survey.json: False skips the rebuild
    for this run (a quick re-scan on the live map), True runs it even on a
    device with SURVEY_REBUILD=0 (a finished one is still reused), None
    leaves the device's setting. `rebuild=True` wins over it: someone asked
    for a fresh rebuild of this recording.

    `rebuild_rate` (0.0.63) is the survey's chosen speed as ros2 bag play's
    --rate for the first pass (StartSurveyParams.rebuild_speed: 1.0 "full",
    0.5 "half"), and `rebuild_retry` whether a pass that falls behind runs once
    more at half of it (False for "full" and "half", True for "full_then_half").
    None leaves the device's SURVEY_REBUILD_RATE and its retry. A rebuild
    already finished is reused at whatever speed it ran: only a fresh one
    ("Rebuild from recording") runs at a new speed."""
    config = config or PipelineConfig.from_env()
    survey_dir = Path(survey_dir)
    plain = _plain(params)
    if reprocess:
        plain["reprocess"] = True
    if window is None and (plain.get("window_start_s") is not None
                           or plain.get("window_end_s") is not None):
        window = (plain.get("window_start_s"), plain.get("window_end_s"))
    if window is not None:
        if not (plain.get("merge") or plain.get("merge_id")):
            # Refused before anything runs: a window's map is never a map of its own.
            raise PipelineRefused("REJECTED_MERGE_WINDOW",
                                  "a window is only rebuilt to add it onto a map")
        # The child reads the window's own rebuild and keeps its own results.
        window = (float(window[0] or 0.0), None if window[1] is None else float(window[1]))
        plain["window_start_s"], plain["window_end_s"] = window
    if plain.get("merge_id"):
        # Only the merge's planning grid, from the kept cloud and track: no
        # rebuild, whatever the window or SURVEY_REBUILD say.
        config = dataclasses.replace(config, rebuild=dataclasses.replace(config.rebuild, enabled=False))
        window_rebuild = None
    else:
        window_rebuild = window
    if (rebuild or window_rebuild is not None) and not plain.get("merge_id"):
        config = dataclasses.replace(config, rebuild=dataclasses.replace(config.rebuild, enabled=True))
    if (rebuild_enabled is not None and not rebuild and window_rebuild is None
            and not plain.get("merge_id") and bool(rebuild_enabled) != bool(config.rebuild.enabled)):
        # The survey's own switch (0.0.60), only where nothing above decided.
        config = dataclasses.replace(config, rebuild=dataclasses.replace(config.rebuild,
                                                                         enabled=bool(rebuild_enabled)))
    if rebuild_rate is not None or rebuild_retry is not None:
        # The survey's chosen speed (0.0.63); RebuildOptions checks the range.
        speed = {}
        if rebuild_rate is not None:
            speed["rate"] = float(rebuild_rate)
        if rebuild_retry is not None:
            speed["retry"] = bool(rebuild_retry)
        config = dataclasses.replace(config, rebuild=dataclasses.replace(config.rebuild, **speed))
    share, note = 0.0, None
    if config.rebuild.enabled and survey_dir.is_dir():
        share = REBUILD_SHARE

        async def rebuild_report(stage: str, fraction: float) -> None:
            await _call_report(report, stage, round(share * float(fraction), 4))

        extra: dict = {"watch": rebuild_watch} if rebuild_watch is not None else {}
        if window_rebuild is not None:
            extra["window"] = window_rebuild
        try:
            outcome = await (rebuilder or rebuild_module.rebuild_survey)(
                survey_dir, plain, config, rebuild_report, fresh=bool(fresh or rebuild), **extra)
            note = outcome.note
        except (asyncio.CancelledError, PipelineRefused):
            raise
        except Exception as error:  # noqa: BLE001 -- the live map is the fallback; never the run
            if window_rebuild is not None:
                logger.exception("survey pipeline: the window's rebuild failed; nothing is uploaded")
                return _window_result(plain, window, None, "the window's rebuild failed: {}".format(error))
            logger.exception("survey pipeline: the rebuild failed; the live map is used")
            note = "with the live map: the rebuild failed"
        else:
            if window_rebuild is not None and (outcome.stop or outcome.used != sources.REBUILT):
                await _call_report(report, "{} (nothing uploaded)".format(STAGE_REBUILD),
                                   1.0)
                stopped = _window_result(plain, window, outcome,
                                         outcome.stop or "the window was not rebuilt")
                if outcome.used == sources.REBUILT:
                    # Flagged by the legs: nothing goes onto the map, but the
                    # window's take still reaches the survey store, so the
                    # console can compare where it went wrong with the parent.
                    take = await _run({"command": "window-take", "survey_dir": str(survey_dir),
                                       "params": plain}, config, None,
                                      survey_dir / "pipeline" / "pipeline.log", timeout_s)
                    stopped.warnings.extend(take.warnings)
                    if take.error:
                        stopped.warnings.append("the window's path was not added to the survey "
                                                "replay: {}".format(take.error))
                    if "window_take" in take.details:
                        stopped.details["window_take"] = take.details["window_take"]
                return stopped
    elif window_rebuild is not None:
        return _window_result(plain, window, None, "the survey folder {} is missing".format(survey_dir))

    async def child_report(stage: str, progress: float) -> None:
        text = "{} ({})".format(stage, note) if note else stage
        await _call_report(report, text, round(share + (1.0 - share) * float(progress), 4))

    job = {"command": "process", "survey_dir": str(survey_dir), "params": plain,
           "fresh": bool(fresh)}
    log_path = survey_dir / "pipeline" / "pipeline.log" if survey_dir.is_dir() else None
    return await _run(job, config, child_report if report is not None else None, log_path,
                      timeout_s)


def _window_result(plain: dict, window, outcome, why: str) -> PipelineResult:
    """A window that stops before the upload (rebuild.py, A WINDOW): done with
    the legs check's numbers when its path was flagged, else an error."""
    record = outcome.record if outcome is not None else {}
    flagged = outcome is not None and outcome.used == sources.REBUILT
    details = {"rebuild": {
        "window": [float(window[0] or 0.0), None if window[1] is None else float(window[1])],
        "dir": sources.window_name(window), "uploaded": False,
        "legs": ((record.get("legs") or {}).get("used")), "attempts": record.get("attempts") or []}}
    # A flagged window ends done with nothing uploaded: its reason is the
    # run's merge_note, so SurveyStatus says why nothing is waiting.
    return PipelineResult(survey_id=plain.get("survey_id"), map_id=plain.get("map_id"),
                          error=None if flagged else why, warnings=[why] if flagged else [],
                          details=details, merge_note=why[:300] if flagged else None)


async def stop_rebuild(survey_dir, *, config: Optional[PipelineConfig] = None) -> list:
    """Stop what a rebuild of `survey_dir` left running (a bridge restarted
    mid-rebuild): by its own pids and its own node name only. The pids
    signalled; never raises."""
    try:
        return await rebuild_module.stop_leftovers(Path(survey_dir))
    except Exception:  # noqa: BLE001 -- cleanup must never stop a bridge starting
        logger.exception("survey pipeline: stopping a previous rebuild failed")
        return []


async def rebuild_running(survey_dir) -> bool:
    """Is anything of a rebuild of `survey_dir` still running? A process
    whose command line names this survey's rebuild node (`rebuild_lio_<id>`,
    the FAST-LIO2 and anything started with it), or a pid in its
    pipeline/rebuild/pids.json still carrying its marker. The comm name
    cannot tell: a rebuild's FAST-LIO2 is `fastlio_mapping`, like a live
    survey's. A new survey taking over a processing run (0.0.60) waits for
    this to be False. False where there is no /proc or /proc cannot be read; a
    broken rebuild module raises."""
    def look() -> bool:
        system = rebuild_module.System()
        node = rebuild_module.node_name(Path(survey_dir).name)
        if rebuild_module.node_pids(system, node):
            return True
        try:
            doc = json.loads((rebuild_module.sources.rebuild_dir(Path(survey_dir))
                              / rebuild_module.PIDS_FILE).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return False
        for entry in (doc or {}).get("processes", []):
            try:
                pid = int(entry["pid"])
            except (KeyError, TypeError, ValueError):
                continue
            if system.alive(pid) and rebuild_module.matches(
                    system.cmdline(pid), str(entry.get("marker") or ""), bool(entry.get("word"))):
                return True
        return False

    # Only the host's own failures are swallowed: an AttributeError or
    # ImportError (a rename in rebuild.py) must surface, never silently turn
    # the takeover's wait into "nothing runs".
    try:
        return await asyncio.to_thread(look)
    except OSError:
        logger.exception("survey pipeline: looking for a running rebuild failed")
        return False


async def find_moving(params, report: Optional[Report] = None, *,
                      config: Optional[PipelineConfig] = None,
                      timeout_s: float = DEFAULT_TIMEOUT_S) -> PipelineResult:
    """FIND_MOVING: re-judge a kept survey at `params.sensitivity` and replace
    the map floor's moved list. Seconds when the survey's counts are kept,
    minutes when only the bag is."""
    config = config or PipelineConfig.from_env()
    plain = _plain(params)
    try:
        survey_dir = config.survey_dir_for(plain.get("survey_id", ""))
    except ValueError as error:
        return PipelineResult(survey_id=plain.get("survey_id"), map_id=plain.get("map_id"),
                              error=str(error))
    log_path = survey_dir / "pipeline" / "find_moving.log" if survey_dir.is_dir() else None
    return await _run({"command": "find-moving", "params": plain}, config, report, log_path,
                      timeout_s)
