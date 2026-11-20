"""Run the post-survey pipeline by hand, on the robot (guide 17).

    python -m survey_pipeline process ~/surveys/<id> [--name "Office"] [--floor 0]
                                                     [--map-id MAP] [--fresh] [--no-rebuild]
    python -m survey_pipeline rebuild ~/surveys/<id> [--rate 1.0] [--fresh] [--stop]
    python -m survey_pipeline find-moving <id> --map-id MAP [--floor 0] [--sensitivity 0.5]
    python -m survey_pipeline retention [--dry-run]
    python -m survey_pipeline save-map ~/surveys/<id>/map.pcd

`process` first rebuilds the map from the recording (rebuild.py), as the
console's Stop & save does, unless that was already done for this bag
(pipeline/rebuild/rebuild.json) or --no-rebuild says to use the live map.
`rebuild` does only that step; `rebuild --stop` stops what a rebuild of that
survey left running.

From roverhub-edge/ (or with it on PYTHONPATH), with the bridge's venv python.
The cloud address, device key, site and robot come from the environment, and
from robot_bridge/.env for anything the environment does not set -- the same
values the bridge uses. Progress goes to stderr, the result (JSON) to stdout;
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
from typing import Optional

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


def _params_from_dir(survey_dir: Path) -> dict:
    """The controller's survey.json, when it wrote one (StartSurveyParams fields)."""
    try:
        doc = json.loads((survey_dir / "survey.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    params = doc.get("params", doc) if isinstance(doc, dict) else {}
    return {k: params[k] for k in ("survey_id", "name", "floor_index", "map_id") if k in params}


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
    p.add_argument("--fresh", action="store_true",
                   help="redo everything, the rebuild too, ignoring the cached steps in pipeline/")
    p.add_argument("--no-rebuild", action="store_true",
                   help="use the map and path FAST-LIO2 made live during the survey, not a "
                        "rebuild from the recording")
    b = sub.add_parser("rebuild", help="rebuild the map from the recording (FAST-LIO2 on the bag)")
    b.add_argument("survey_dir", type=Path)
    b.add_argument("--rate", type=float, help="ros2 bag play --rate (default SURVEY_REBUILD_RATE, 1.0)")
    b.add_argument("--fresh", action="store_true", help="rebuild even if it was done already")
    b.add_argument("--stop", action="store_true",
                   help="only stop what a rebuild of this survey left running")
    f = sub.add_parser("find-moving", help="search a kept survey again and replace the moved list")
    f.add_argument("survey_id")
    f.add_argument("--map-id", required=True)
    f.add_argument("--floor", type=int, default=0)
    f.add_argument("--sensitivity", type=float, default=0.5,
                   help="0 = only the clearest cases, 1 = anything with some evidence (default 0.5)")
    r = sub.add_parser("retention", help="prune old survey recordings now")
    r.add_argument("--dry-run", action="store_true", help="only say what would go")
    s = sub.add_parser("save-map", help="call FAST-LIO2's /map_save and wait for the file")
    s.add_argument("pcd", type=Path, help="FAST-LIO2's map_file_path")
    s.add_argument("--timeout", type=float, default=60.0)
    args = parser.parse_args(argv)
    load_env_file(args.env_file)
    config = PipelineConfig.from_env()

    if args.command == "process":
        from .pipeline import run_process
        survey_dir = args.survey_dir.expanduser()
        params = _params_from_dir(survey_dir)
        params.setdefault("survey_id", survey_dir.name)
        params.setdefault("name", survey_dir.name)
        for key, value in (("survey_id", args.survey_id), ("name", args.name),
                           ("floor_index", args.floor), ("map_id", args.map_id)):
            if value is not None:
                params[key] = value
        if not args.no_rebuild and config.rebuild.enabled:
            _rebuild(survey_dir, params, config, args.fresh)
        result = run_process(survey_dir, params, config, _print_progress, fresh=args.fresh,
                             source="live" if args.no_rebuild else None)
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
        record = _rebuild(survey_dir, params, config, args.fresh)
        print(json.dumps(record, indent=2, default=str))
        return 0 if record.get("used") == "rebuild" else 1
    elif args.command == "retention":
        from . import retention
        actions = retention.apply(config.survey_root, config, dry_run=args.dry_run)
        print(json.dumps({"root": str(config.survey_root), "dry_run": args.dry_run,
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
