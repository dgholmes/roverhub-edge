"""Run the post-survey pipeline by hand, on the robot (guide 17).

    python -m survey_pipeline process ~/surveys/<id> [--name "Office"] [--floor 0]
                                                     [--map-id MAP] [--fresh] [--no-rebuild]
    python -m survey_pipeline rebuild ~/surveys/<id> [--rate 1.0] [--fresh] [--stop]
    python -m survey_pipeline loop-close ~/surveys/<id> [--fresh] [--min-gap 15] [--radius 3]
    python -m survey_pipeline process ~/surveys/<id> --source loopclosed [...]
    python -m survey_pipeline find-moving <id> --map-id MAP [--floor 0] [--sensitivity 0.5]
    python -m survey_pipeline retention [--delete]   (reports only, unless --delete)
    python -m survey_pipeline save-map ~/surveys/<id>/map.pcd
    python -m survey_pipeline replay-files ~/surveys/<id> [--no-upload]
    python -m survey_pipeline replay-files ~/surveys/<id> --import /tmp/rp_A --label "A stock 1x"
                                           [--preset stock] [--window START,DURATION] [--rate 1]
                                           [--no-upload]

`replay-files` builds a survey's replay take and uploads it (the survey's
record, then the take, then its files): without --import, the original take
(the backfill for surveys from before the pipeline did it); with --import, a
replay run by hand, from the bag it recorded /Odometry into. --window is where
that replay started in the survey and how long it ran, in seconds (leave the
duration out for "to the end"). --no-upload writes the files only, to
<survey>/pipeline/replay/<take_id>/.

`process` first rebuilds the map from the recording (rebuild.py), as the
console's Stop & save does, unless that was already done for this bag
(pipeline/rebuild/rebuild.json) or --no-rebuild says to use the live map.
`rebuild` does only that step; `rebuild --stop` stops what a rebuild of that
survey left running.

`loop-close` takes FAST-LIO2's drift out of the survey's path where the walk
came back through the same place, and redraws the map along the corrected
path (loop_closure.py; edge guide 29). It needs small_gicp and gtsam
(survey_pipeline/requirements-loopclose.txt), which the robot does not have:
run it on a laptop or server with a copy of the survey folder. Nothing uses
its result unless `process --source loopclosed` asks for it.

From roverhub-edge/ (or with it on PYTHONPATH), with the bridge's venv python.
The cloud address, device key, site and robot come from the environment, then
the robot's live connection-mode file (robot_bridge/mode-dev.env or
mode-cloud.env, per /etc/roverhub/mode), then robot_bridge/.env, each only for
what the ones before it do not set -- the same values the bridge uses. Progress goes to stderr, the result (JSON) to stdout;
the exit code is 0 on success, 1 on failure.

`_child` is the bridge's entry (runner.py), not for hand use.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import traceback
from dataclasses import replace
from pathlib import Path
from typing import List, Optional, Tuple

from .common import PipelineResult
from .config import PipelineConfig

EDGE_ROOT = Path(__file__).resolve().parent.parent
BRIDGE_ENV = EDGE_ROOT / "robot_bridge" / ".env"


def load_env_file(path: Path) -> None:
    """KEY=VALUE lines into os.environ, never over a variable already set."""
    if not path.is_file():
        return
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, value = line.partition("=")
        key = key.strip().removeprefix("export ").strip()
        value = value.split(" #", 1)[0].strip().strip("\"'")
        if key and key not in os.environ:
            os.environ[key] = value


def live_mode_env_file(bridge_dir: Path, mode_file: Optional[Path] = None) -> Optional[Path]:
    """The robot's live connection-mode file, robot_bridge/mode-dev.env or
    mode-cloud.env, as scripts/mode_env.sh picks it for the bridge: the word in
    ${ROVERHUB_MODE_FILE:-/etc/roverhub/mode}, dev when there is none. None when
    the device has no such file (no mode yet: everything is in .env) or the
    word is not dev/cloud."""
    if mode_file is None:
        mode_file = Path(os.environ.get("ROVERHUB_MODE_FILE") or "/etc/roverhub/mode")
    try:
        lines = mode_file.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        lines = []
    mode = "".join(lines[0].split()) if lines else ""
    mode = mode or "dev"
    if mode not in ("dev", "cloud"):
        return None
    path = bridge_dir / "mode-{}.env".format(mode)
    return path if path.is_file() else None


def load_backend_env(env_file: Path, bridge_dir: Optional[Path] = None,
                     mode_file: Optional[Path] = None) -> List[Path]:
    """The backend settings (CLOUD_API_URL / CLOUD_MQTT_URL, CLOUD_API_KEY...)
    the bridge would use, in its order: the environment first, then the live
    connection-mode file, then env_file (robot_bridge/.env). No file overrides
    a variable already set. Returns the files read, in order."""
    bridge_dir = BRIDGE_ENV.parent if bridge_dir is None else bridge_dir
    files = [p for p in (live_mode_env_file(bridge_dir, mode_file), env_file) if p is not None]
    for path in files:
        load_env_file(path)
    return files


def _child() -> int:
    events = sys.stdout
    sys.stdout = sys.stderr          # the vendored tools print; keep stdout for events
    from .pipeline import run_find_moving, run_process

    def emit(event: dict) -> None:
        events.write(json.dumps(event, default=str) + "\n")
        events.flush()

    try:
        job = json.loads(sys.stdin.readline())
        config = PipelineConfig.from_json(job["config"])
        if config.nice and hasattr(os, "nice"):
            try:
                os.nice(config.nice)
            except OSError:
                pass

        def report(stage: str, progress: float) -> None:
            emit({"type": "progress", "stage": stage, "progress": progress})

        if job["command"] == "process":
            result = run_process(Path(job["survey_dir"]), job["params"], config, report,
                                 fresh=bool(job.get("fresh")), source=job.get("source"))
        elif job["command"] == "find-moving":
            result = run_find_moving(job["params"], config, report)
        elif job["command"] == "window-take":
            from .pipeline import run_window_take
            result = run_window_take(Path(job["survey_dir"]), job["params"], config)
        else:
            raise ValueError("unknown command {!r}".format(job["command"]))
    except Exception as error:  # noqa: BLE001 -- the bridge gets a reason, not a dead pipe
        traceback.print_exc(file=sys.stderr)
        result = PipelineResult(error="the survey pipeline failed: {}".format(error))
    emit({"type": "result", "result": result.to_json()})
    return 0


def _print_progress(stage: str, progress: float) -> None:
    print("[{:4.0%}] {}".format(progress, stage), file=sys.stderr, flush=True)


async def _print_rebuild_progress(stage: str, fraction: float) -> None:
    print("[rebuild {:4.0%}] {}".format(fraction, stage), file=sys.stderr, flush=True)


def _rebuild(survey_dir: Path, params: dict, config: PipelineConfig, fresh: bool) -> dict:
    from .rebuild import rebuild_survey
    outcome = asyncio.run(rebuild_survey(survey_dir, params, config, _print_rebuild_progress,
                                         fresh=fresh))
    if outcome.warning:
        print("WARNING: " + outcome.warning, file=sys.stderr)
    return outcome.record


def _stop_at(text: str) -> float:
    """--stop-at: seconds into the recording, as M:SS, H:MM:SS or plain seconds."""
    import argparse
    try:
        parts = [float(part) for part in str(text).split(":")]
    except ValueError:
        raise argparse.ArgumentTypeError("give the time as M:SS or seconds, not %r" % (text,)) from None
    if not 1 <= len(parts) <= 3 or any(part < 0 for part in parts):
        raise argparse.ArgumentTypeError("give the time as M:SS or seconds, not %r" % (text,))
    seconds = 0.0
    for part in parts:
        seconds = seconds * 60 + part
    return seconds


def _params_from_dir(survey_dir: Path) -> dict:
    """The controller's survey.json, when it wrote one (StartSurveyParams fields)."""
    try:
        doc = json.loads((survey_dir / "survey.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    params = doc.get("params", doc) if isinstance(doc, dict) else {}
    return {k: params[k] for k in ("survey_id", "name", "floor_index", "map_id", "floor_shape") if k in params}


def _window(text: Optional[str]) -> Tuple[float, Optional[float]]:
    """--window START,DURATION as (start, duration or None for "to the end").
    The ranges are import_take's to check."""
    if text is None:
        return 0.0, None
    parts = text.split(",")
    try:
        if len(parts) > 2:
            raise ValueError
        start = float(parts[0])
        duration = float(parts[1]) if len(parts) == 2 and parts[1].strip() else None
    except ValueError:
        raise ValueError("--window is START,DURATION in seconds (the duration may be left out: "
                         "to the end), got {!r}".format(text)) from None
    return start, duration


def _replay_files(args, config: PipelineConfig) -> int:
    """`replay-files`: 0 on success; 1 with "FAILED: ..." on stderr for any
    failure at all, never a traceback (an unanticipated one names its type)."""
    from .backend import BackendError

    notes: List[str] = []
    try:
        survey_id, files = _replay_files_in(args, config, notes)
    except (ValueError, OSError, BackendError, MemoryError) as error:
        print("FAILED: {}".format(error), file=sys.stderr)
        return 1
    except (Exception, SystemExit) as error:  # noqa: BLE001 -- the brief's contract: FAILED, exit 1
        print("FAILED: {}: {}".format(type(error).__name__, error), file=sys.stderr)
        return 1
    take = files.take
    print(json.dumps({"survey_id": survey_id, "take_id": take["take_id"],
                      "directory": str(files.directory), "uploaded": not args.no_upload,
                      **{k: take.get(k) for k in ("poses", "kept_up", "first_bad_s",
                                                  "late_segments", "has_legs", "fit")}},
                     indent=2))
    for warning in list(take.get("warnings") or []) + notes:
        print("WARNING: " + warning, file=sys.stderr)
    return 0


def _replay_files_in(args, config: PipelineConfig, notes: List[str]):
    from datetime import datetime, timezone

    from . import replay
    from .backend import BackendClient

    def now() -> str:
        return datetime.now(timezone.utc).isoformat()

    survey_dir = args.survey_dir.expanduser()
    if not survey_dir.is_dir():
        raise ValueError("there is no survey recording at {}".format(survey_dir))
    # The record's params, exactly as `process` reads them: survey.json first.
    params = _params_from_dir(survey_dir)
    survey_id = args.survey_id or params.get("survey_id") or survey_dir.name
    params["survey_id"] = survey_id
    if args.import_bag is None:
        extra = [flag for flag, value in (("--label", args.label), ("--preset", args.preset),
                                          ("--window", args.window), ("--rate", args.rate))
                 if value is not None]
        if extra:
            raise ValueError("{} only go with --import".format(", ".join(extra)))
        files = replay.original_take(survey_dir, survey_id, now)
    else:
        if not args.label:
            raise ValueError("--import needs a --label to name the take")
        start, duration = _window(args.window)
        files = replay.import_take(survey_dir, survey_id, args.import_bag.expanduser(),
                                   args.label, args.preset, start, duration, args.rate, now)
    if not args.no_upload:
        original = files.take["take_id"] == replay.ORIGINAL
        record = replay.survey_record(survey_dir, params, config, warnings=notes,
                                      take=files if original else None)
        client = BackendClient(config.cloud_api_url, config.cloud_api_key,
                               config.http_timeout_s, config.upload_timeout_s)
        # A backfill (re)writes the record; an import keeps the backend's own,
        # and makes one only when there is none (replay.upload).
        replay.upload(client, record, files, replace_record=original)
    return survey_id, files


def _loop_close(args) -> int:
    """`loop-close`: the record on stdout; 0 when loops were closed, 1 with
    "FAILED: why" when refused or impossible."""
    from .common import PipelineError
    from .loop_closure import Options, loop_close

    overrides = {key: value for key, value in (
        ("min_gap_m", args.min_gap), ("radius_m", args.radius), ("keyframe_m", args.keyframe),
        ("max_height_change_m", args.max_height_change), ("min_overlap", args.min_overlap),
        ("max_rmse_m", args.max_rmse)) if value is not None}
    try:
        record = loop_close(args.survey_dir.expanduser(), Options(**overrides), fresh=args.fresh)
    except PipelineError as error:
        print("FAILED: {}".format(error), file=sys.stderr)
        return 1
    print(json.dumps({k: v for k, v in record.items() if k != "loop_list"}, indent=2, default=str))
    if record.get("used") != "loopclosed":
        print("FAILED: {}".format(record.get("why")), file=sys.stderr)
        return 1
    return 0


def main(argv: Optional[list] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["_child"]:
        return _child()
    parser = argparse.ArgumentParser(prog="python -m survey_pipeline", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--env-file", type=Path, default=BRIDGE_ENV,
                        help="KEY=VALUE file for settings the environment lacks "
                             "(default robot_bridge/.env)")
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("process", help="make the draft map from a survey and upload it")
    p.add_argument("survey_dir", type=Path)
    p.add_argument("--name", help="the map's name (default: survey.json's, else the directory's)")
    p.add_argument("--survey-id", help="default: survey.json's, else the directory's name")
    p.add_argument("--floor", type=int, help="floor index (default 0)")
    p.add_argument("--map-id", help="replace this map's floor (default: a new map)")
    p.add_argument("--stop-at", type=_stop_at, metavar="M:SS",
                   help="rebuild only the walk up to this time into the recording, e.g. just "
                        "before the robot took the stairs to another storey (a new rebuild)")
    p.add_argument("--fresh", action="store_true",
                   help="redo everything, the rebuild too, ignoring the cached steps in pipeline/")
    p.add_argument("--no-rebuild", action="store_true",
                   help="use the map and path FAST-LIO2 made live during the survey, not a "
                        "rebuild from the recording")
    p.add_argument("--source", choices=["loopclosed"],
                   help="use the loop-closed map and path (made by `loop-close` first)")
    lc = sub.add_parser("loop-close", help="take the drift out of a survey's path by loop "
                                           "closure and redraw its map (needs small_gicp, gtsam)")
    lc.add_argument("survey_dir", type=Path)
    lc.add_argument("--fresh", action="store_true", help="redo it even if it was done already")
    lc.add_argument("--min-gap", type=float, help="metres of walking between two visits of a "
                                                  "place before they count as a revisit (15)")
    lc.add_argument("--radius", type=float, help="levelled distance (m) to try a revisit (3)")
    lc.add_argument("--keyframe", type=float, help="a keyframe every this many metres (1)")
    lc.add_argument("--max-height-change", type=float,
                    help="a revisit moving height more than this (m) is another floor (3)")
    lc.add_argument("--min-overlap", type=float,
                    help="share of a revisit's points that must land within 0.25 m (0.5)")
    lc.add_argument("--max-rmse", type=float,
                    help="largest point-to-plane RMSE (m) of a revisit kept as a loop (0.06)")
    b = sub.add_parser("rebuild", help="rebuild the map from the recording (FAST-LIO2 on the bag)")
    b.add_argument("survey_dir", type=Path)
    b.add_argument("--rate", type=float, help="ros2 bag play --rate (default SURVEY_REBUILD_RATE, 1.0)")
    b.add_argument("--fresh", action="store_true", help="rebuild even if it was done already")
    b.add_argument("--stop-at", type=_stop_at, metavar="M:SS",
                   help="rebuild only the walk up to this time into the recording")
    b.add_argument("--stop", action="store_true",
                   help="only stop what a rebuild of this survey left running")
    f = sub.add_parser("find-moving", help="search a kept survey again and replace the moved list")
    f.add_argument("survey_id")
    f.add_argument("--map-id", required=True)
    f.add_argument("--floor", type=int, default=0)
    f.add_argument("--sensitivity", type=float, default=0.5,
                   help="0 = only the clearest cases, 1 = anything with some evidence (default 0.5)")
    r = sub.add_parser("retention", help="report the disk and what could be freed by hand")
    r.add_argument("--dry-run", action="store_true", help="only say what would go (the default)")
    r.add_argument("--delete", action="store_true",
                   help="really delete copied recordings and old results (an operator's decision: "
                        "nothing deletes originals automatically since 2026-12-16)")
    s = sub.add_parser("save-map", help="call FAST-LIO2's /map_save and wait for the file")
    s.add_argument("pcd", type=Path, help="FAST-LIO2's map_file_path")
    s.add_argument("--timeout", type=float, default=60.0)
    x = sub.add_parser("replay-files", help="build a survey's replay take and upload it")
    x.add_argument("survey_dir", type=Path)
    x.add_argument("--survey-id", help="default: survey.json's, else the directory's name")
    x.add_argument("--import", dest="import_bag", type=Path, metavar="ODOMETRY_BAG",
                   help="a hand-run replay's recording (/Odometry): its bag directory or .mcap")
    x.add_argument("--label", help="the imported take's name (it makes the take id manual-<label>)")
    x.add_argument("--preset", help="the FAST-LIO2 preset the replay ran with")
    x.add_argument("--window", metavar="START,DURATION",
                   help="where in the survey the replay started, and for how long (s)")
    x.add_argument("--rate", type=float, help="the replay's playback rate (0.1-2.0)")
    x.add_argument("--no-upload", action="store_true", help="write the files only")
    args = parser.parse_args(argv)
    load_backend_env(args.env_file)
    config = PipelineConfig.from_env()

    if args.command == "replay-files":
        return _replay_files(args, config)

    if args.command == "loop-close":
        return _loop_close(args)

    if args.command == "process":
        from .pipeline import run_process
        if args.source and args.no_rebuild:
            parser.error("--source and --no-rebuild do not go together")
        survey_dir = args.survey_dir.expanduser()
        params = _params_from_dir(survey_dir)
        params.setdefault("survey_id", survey_dir.name)
        params.setdefault("name", survey_dir.name)
        for key, value in (("survey_id", args.survey_id), ("name", args.name),
                           ("floor_index", args.floor), ("map_id", args.map_id),
                           ("stop_at_s", args.stop_at)):
            if value is not None:
                params[key] = value
        if not args.no_rebuild and not args.source and config.rebuild.enabled:
            _rebuild(survey_dir, params, config, args.fresh)
        result = run_process(survey_dir, params, config, _print_progress, fresh=args.fresh,
                             source="live" if args.no_rebuild else args.source)
    elif args.command == "find-moving":
        from .pipeline import run_find_moving
        if not 0.0 <= args.sensitivity <= 1.0:
            parser.error("--sensitivity is between 0 and 1")
        result = run_find_moving({"survey_id": args.survey_id, "map_id": args.map_id,
                                  "floor_index": args.floor, "sensitivity": args.sensitivity},
                                 config, _print_progress)
    elif args.command == "rebuild":
        survey_dir = args.survey_dir.expanduser()
        if args.stop:
            from .rebuild import stop_leftovers
            stopped = asyncio.run(stop_leftovers(survey_dir))
            print(json.dumps({"stopped": stopped}))
            return 0
        if args.rate is not None:
            config = replace(config, rebuild=replace(config.rebuild, rate=args.rate, enabled=True))
        else:
            config = replace(config, rebuild=replace(config.rebuild, enabled=True))
        params = _params_from_dir(survey_dir)
        params.setdefault("survey_id", survey_dir.name)
        if args.stop_at is not None:
            params["stop_at_s"] = args.stop_at
        record = _rebuild(survey_dir, params, config, args.fresh)
        print(json.dumps(record, indent=2, default=str))
        return 0 if record.get("used") == "rebuild" else 1
    elif args.command == "retention":
        from . import retention
        dry = args.dry_run or not args.delete
        actions = retention.apply(config.survey_root, config, dry_run=dry,
                                  verify=retention.server_verifier(config))
        print(json.dumps({"root": str(config.survey_root), "dry_run": dry,
                          "disk": retention.disk_check(config.survey_root, config),
                          "actions": actions}, indent=2))
        return 0
    else:
        from .common import PipelineError
        from .fastlio import save_fastlio_map
        try:
            size = asyncio.run(save_fastlio_map(args.pcd.expanduser(), timeout_s=args.timeout))
        except PipelineError as error:
            print("FAILED: {}".format(error), file=sys.stderr)
            return 1
        print("saved {} ({:,} bytes)".format(args.pcd, size))
        return 0
    print(json.dumps(result.to_json(), indent=2, default=str))
    for warning in result.warnings:
        print("WARNING: " + warning, file=sys.stderr)
    if result.error:
        print("FAILED: " + result.error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
