#!/usr/bin/env python3
"""Make the 3-D localisation cloud for a survey processed before step 6 kept one.

    python3 ~/roverhub/roverhub-edge/scripts/make_localisation_cloud.py ~/surveys/<id>
        [--floor 0] [--map-id MAP] [--survey-json FILE] [--grid MAP.yaml]

Since 2026-12-03 the survey pipeline's step 6 writes <survey>/pipeline/
localisation_cloud.pcd and .json itself (survey_pipeline/localisation_cloud.py).
This makes the same two files for a survey processed earlier, from what the
pipeline left: pipeline/cloud.pcd (the map in the survey's RAW frame) and the
levelling the server recorded in the floor's survey.json. The levelling, the
thinning and the cut are the pipeline's own functions, not a copy.

  * survey.json comes from the backend, as `python -m survey_pipeline` reaches
    it (CLOUD_API_URL / CLOUD_MQTT_URL, CLOUD_API_KEY from the environment,
    then the live connection-mode file -- robot_bridge/mode-dev.env or
    mode-cloud.env, per /etc/roverhub/mode -- then robot_bridge/.env), for the map in pipeline/state.json (--map-id
    overrides) and --floor (default 0). --survey-json FILE reads it from a
    file instead, and needs no backend.
  * BEFORE anything is written, the frame is checked: the levelled cloud's
    1.2-2.0 m slice is laid on the localisation grid this device navigates on
    (nav_map.json's map_yaml, else NAV_MAP_YAML in ~/.config/roverhub/nav.env,
    as scripts/nav_service.sh resolves it; --grid overrides), and the x / y /
    yaw correction that fits it best is searched (+-0.3 m, +-2 deg). Over
    5 cm or 0.5 deg, or under 80 % of the slice on the grid's walls, nothing
    is written and the exit status is 1: a localisation cloud in another
    frame than the grids would put the robot where the planner is not.
    There is no override.

Exit status: 0 written, 1 refused or failed (the reason on stderr), 2 usage.

Any Python 3.10 with numpy (the Jetson's /usr/bin/python3, numpy 1.21, is
enough: no ROS is needed, so not ros2_python.sh).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

EDGE_ROOT = Path(__file__).resolve().parent.parent
if str(EDGE_ROOT) not in sys.path:
    sys.path.insert(0, str(EDGE_ROOT))

from survey_pipeline import localisation_cloud as lc  # noqa: E402
from survey_pipeline.common import PipelineError  # noqa: E402

BRIDGE_ENV = EDGE_ROOT / "robot_bridge" / ".env"


def _fail(text: str) -> int:
    print("make_localisation_cloud: REFUSED: " + text, file=sys.stderr)
    return 1


def _survey_doc(args, map_id: Optional[str], floor: int) -> dict:
    if args.survey_json is not None:
        return json.loads(Path(args.survey_json).expanduser().read_text(encoding="utf-8"))
    if not map_id:
        raise PipelineError("no map id: pipeline/state.json names none; pass --map-id, or "
                            "--survey-json with the floor's survey.json")
    from survey_pipeline.__main__ import load_backend_env
    from survey_pipeline.backend import BackendClient
    from survey_pipeline.config import PipelineConfig
    load_backend_env(Path(args.env_file))
    config = PipelineConfig.from_env()
    client = BackendClient(config.cloud_api_url, config.cloud_api_key,
                           config.http_timeout_s, config.upload_timeout_s)
    return json.loads(client.get_artifact(map_id, floor, "survey").decode("utf-8"))


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("survey_dir", type=Path, help="the survey, e.g. ~/surveys/<id>")
    parser.add_argument("--floor", type=int, default=0, help="floor index (default 0)")
    parser.add_argument("--map-id", help="default: pipeline/state.json's")
    parser.add_argument("--survey-json", type=Path,
                        help="the floor's survey.json, instead of asking the backend")
    parser.add_argument("--grid", type=Path,
                        help="the localisation grid's yaml to check the frame against "
                             "(default: the one the nav stack loads)")
    parser.add_argument("--env-file", type=Path, default=BRIDGE_ENV,
                        help="KEY=VALUE file for backend settings neither the environment "
                             "nor the live mode file sets (default robot_bridge/.env)")
    args = parser.parse_args(argv)

    from survey_pipeline.map_prep import load
    mods = load()
    work = args.survey_dir.expanduser() / "pipeline"
    cloud_path = work / "cloud.pcd"
    if not cloud_path.is_file():
        return _fail("no {}: this survey was never processed here, or its results were tidied "
                     "away".format(cloud_path))
    try:
        state = json.loads((work / "state.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        state = {}
    map_id = args.map_id or (state.get("map_id") if isinstance(state, dict) else None)

    try:
        if args.grid is not None:
            grid_src = lc.DeviceGrid(args.grid.expanduser(), "--grid")
        else:
            grid_src = lc.device_grid()
        if grid_src.map_id and map_id and (grid_src.map_id, grid_src.floor_index) != (map_id, args.floor):
            return _fail("this device navigates on map {} floor {} ({}), but this survey made map "
                         "{} floor {}: the frames cannot be compared. Pass --grid with that map's "
                         "localisation yaml".format(grid_src.map_id, grid_src.floor_index,
                                                    grid_src.source, map_id, args.floor))
        grid = lc.read_grid(grid_src.yaml_path)
    except ValueError as error:
        return _fail("{} -- pass --grid <localisation map .yaml>".format(error))

    try:
        survey_doc = _survey_doc(args, map_id, args.floor)
        raw = lc_read(mods, cloud_path)
        levelled, rotation, angle = lc.levelled_cloud(raw, survey_doc)
        del raw
        points, floor_z = lc.localisation_points(levelled)
    except (PipelineError, ValueError, OSError) as error:
        return _fail(str(error))
    except Exception as error:  # noqa: BLE001 -- the backend's errors, a vendored tool's exit
        return _fail("{}: {}".format(type(error).__name__, error))

    check = lc.frame_check(levelled, floor_z, grid)
    del levelled
    print("grid      {} ({})".format(grid_src.yaml_path, grid_src.source))
    print("levelling {:.3f} deg (survey.json{})".format(
        angle, "" if rotation is not None else ": not rotated"))
    print("floor     {:.3f} m; {:,} points kept".format(floor_z, len(points)))
    print("frame     best fit moved {:.3f} m (x {:+.3f}, y {:+.3f}), turned {:+.2f} deg; "
          "{:.1%} of the {:g}-{:g} m slice on the grid's walls ({:.1%} as it is, {} cells)".format(
              check.offset_norm_m, check.offset_m[0], check.offset_m[1], check.yaw_deg,
              check.overlap, lc.CHECK_BAND_M[0], lc.CHECK_BAND_M[1], check.overlap_as_is,
              check.cells))
    if not check.ok:
        return _fail(check.reason or "the frame check failed")
    extra = {"source": str(cloud_path),
             "frame_check": dict(check.to_json(), grid=str(grid_src.yaml_path),
                                 grid_source=grid_src.source,
                                 limits={"offset_m": lc.MAX_OFFSET_M, "yaw_deg": lc.MAX_YAW_DEG,
                                         "overlap": lc.MIN_OVERLAP})}
    try:
        meta = lc.write(work, points, floor_z, rotation, angle, map_id, args.floor,
                        mods["tf"].write_pcd, "scripts/make_localisation_cloud.py", extra)
    except OSError as error:
        return _fail("could not write the cloud: {}".format(error))
    print("wrote     {} ({:,} points, sha256 {}) and {}".format(
        work / lc.CLOUD_FILE, meta["points"], meta["sha256"][:12], lc.META_FILE))
    return 0


def lc_read(mods, path: Path):
    """The pipeline's PCD reader; its SystemExit (an unreadable file) as ValueError."""
    try:
        return mods["pf"].read_xyz(path)
    except SystemExit as stop:
        raise ValueError("{}: {}".format(path, stop.code)) from None


if __name__ == "__main__":
    raise SystemExit(main())
