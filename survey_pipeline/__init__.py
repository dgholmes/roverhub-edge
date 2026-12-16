"""What the robot does with a survey recording after Stop & save.

The bridge's survey controller (robot_bridge/survey_controller.py) calls:

    from survey_pipeline import (PipelineConfig, find_moving, process_survey,
                                 save_fastlio_map, state_for_stage)

    await save_fastlio_map(survey_dir / "map.pcd")   # while FAST-LIO2 still runs
    ... stop the recorders and FAST-LIO2 ...
    result = await process_survey(survey_dir, start_params, report, config=cfg)
    # result.map_id, result.moved_spots, result.error, result.warnings
    # (process_survey first rebuilds the map from the bag -- rebuild.py)

    await stop_rebuild(survey_dir)    # after a bridge restart mid-rebuild

    result = await find_moving(find_moving_params, report, config=cfg)   # FIND_MOVING

`report(stage, progress)`: `stage` in plain words, `progress` the whole run's
0..1; `state_for_stage(stage)` is "processing" or "uploading".

The heavy work runs in a child process (runner.py says why). Guide 17,
"After the survey", is the operator's side of it; pipeline.py has the steps.

Importing this package imports neither numpy nor the vendored map tools: the
bridge only pays for them in the child.
"""
from .common import (PipelineError, PipelineResult, side_for_stage, state_for_stage)
from .config import PipelineConfig, PlanningOptions, RebuildOptions, survey_dir_for
from .fastlio import save_fastlio_map
from .rebuild import RebuildWatch
from .runner import find_moving, process_survey, rebuild_running, stop_rebuild

__all__ = ["PipelineConfig", "PipelineError", "PipelineResult", "PlanningOptions",
           "RebuildOptions", "RebuildWatch", "find_moving", "process_survey", "rebuild_running", "save_fastlio_map",
           "side_for_stage", "state_for_stage", "stop_rebuild", "survey_dir_for"]
