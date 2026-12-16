"""The pipeline's result, its error, and its stages in plain words.

`report(stage, progress)` is called with one of the STAGE_* strings below
(they are what the console shows under the survey's state) and the WHOLE
run's progress, 0..1 -- not the stage's own. `state_for_stage()` says which
SurveyState ("processing" or "uploading") a stage belongs to, so the survey
controller can publish the right one.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Callable, Dict, List, Optional

Report = Callable[[str, float], None]

# Before the child's steps, in the bridge (rebuild.py): FAST-LIO2 re-run on the
# survey's own bag. Not in PROCESS_PLAN -- runner.py gives it the first
# REBUILD_SHARE of the run and scales the child's 0..1 into the rest.
STAGE_REBUILD = "rebuilding the map from the recording"
STAGE_REBUILD_AGAIN = "rebuilding the map again, at half speed"
STAGE_REBUILD_SAVE = "saving the rebuilt map"
STAGE_LEGS_CHECK = "checking the rebuilt path against the legs"
STAGE_BREAK_CHECK = "checking that the survey's own path holds together"
REBUILD_SHARE = 0.5

# process_survey, in order, with where each starts in the whole run's 0..1.
STAGE_CHECKING = "checking the recording"
STAGE_TRACK = "reading the path the robot walked"
STAGE_REPLAY = "preparing the survey replay"
STAGE_CLOUD = "reading the map"
STAGE_MOVING = "finding things that moved"
STAGE_UPLOAD = "uploading the map"
STAGE_SERVER = "levelling and checking the map in the cloud"
STAGE_PLANNING = "building where the robot can walk"
STAGE_UPLOAD_PLANNING = "uploading where the robot can walk"
STAGE_TIDY = "tidying old recordings"
# A merge (adding the survey to a map floor, 2026-12-15 spec sec. 7 and 9):
# the seed and gravity, the server's fit, then the planning grid of the
# survey's own footprint in the map frame.
STAGE_MERGE_SEED = "working out where the survey starts on the map"
STAGE_MERGE_FIT = "fitting onto the map"
STAGE_MERGE_PLANNING = "building the planning grid for the merge"
# find_moving
STAGE_REJUDGE = "looking again for things that moved"
STAGE_UPLOAD_MOVED = "uploading the moved list"

PROCESS_PLAN = (
    (STAGE_CHECKING, 0.00), (STAGE_TRACK, 0.02), (STAGE_REPLAY, 0.03), (STAGE_CLOUD, 0.05),
    (STAGE_MOVING, 0.08),
    (STAGE_UPLOAD, 0.70), (STAGE_SERVER, 0.80), (STAGE_PLANNING, 0.88),
    (STAGE_UPLOAD_PLANNING, 0.96), (STAGE_TIDY, 0.99),
)
# A merge's run: steps 1-4 as PROCESS_PLAN, then the upload to the floor's
# merges route, the server's fit and the robot's planning grid.
MERGE_PLAN = (
    (STAGE_CHECKING, 0.00), (STAGE_TRACK, 0.02), (STAGE_REPLAY, 0.03), (STAGE_CLOUD, 0.05),
    (STAGE_MOVING, 0.08), (STAGE_MERGE_SEED, 0.66),
    (STAGE_UPLOAD, 0.70), (STAGE_MERGE_FIT, 0.80), (STAGE_MERGE_PLANNING, 0.88),
    (STAGE_UPLOAD_PLANNING, 0.96), (STAGE_TIDY, 0.99),
)
# REPROCESS_SURVEY with a merge_id: the planning grid again, for the pending
# merge's current fit (a refit moved it), from the kept cloud and track.
MERGE_PLANNING_PLAN = (
    (STAGE_CHECKING, 0.00), (STAGE_MERGE_PLANNING, 0.05), (STAGE_UPLOAD_PLANNING, 0.90),
)
# The gravity prior is read from a window's first GRAVITY_WINDOW_S, the robot
# standing still (spec sec. 3). Here, not in merge_seed.py, so the bridge's
# rebuild.py can check a window's length without importing numpy.
GRAVITY_WINDOW_S = 2.0
# Skip for now (SKIP_MOVING_SEARCH, 0.0.29): the bridge writes this file in the
# survey's pipeline/ while STAGE_MOVING runs, and the search stops cleanly
# (moving.count polls it); the map is uploaded without a moved list. The
# console shows Skip for now only while the stage is STAGE_MOVING -- a console
# test reads that string, so it does not change.
SKIP_MOVING_FILE = "skip_moving"

FIND_MOVING_PLAN = (
    (STAGE_CHECKING, 0.00), (STAGE_CLOUD, 0.05), (STAGE_REJUDGE, 0.15),
    (STAGE_UPLOAD_MOVED, 0.85),
)

_STATES: Dict[str, str] = {
    STAGE_UPLOAD: "uploading", STAGE_SERVER: "uploading", STAGE_UPLOAD_PLANNING: "uploading",
    STAGE_UPLOAD_MOVED: "uploading", STAGE_MERGE_FIT: "uploading",
}


# Where a stage runs (0.0.53, SurveyStatus.stage_side): everything on the
# robot, but the backend levelling and checking the uploaded map. An upload is
# the robot sending, so it counts as the robot's.
SERVER_STAGES = (STAGE_SERVER, STAGE_MERGE_FIT)


def side_for_stage(stage: str) -> str:
    """"server" for a stage the backend does (a note in brackets after it
    still counts), else "robot"."""
    for name in SERVER_STAGES:
        if stage == name or stage.startswith(name + " "):
            return "server"
    return "robot"


def state_for_stage(stage: str) -> str:
    """The SurveyState a stage belongs to: "uploading" while the cloud is
    involved, else "processing". A stage may carry a note after it in
    brackets (runner.py adds one when the live map is used): "uploading the
    map (with the live map: ...)" is still uploading."""
    stage = str(stage)
    for known, state in _STATES.items():
        if stage == known or stage.startswith(known + " ("):
            return state
    return "processing"


class Progress:
    """Maps (stage, fraction of that stage) onto the whole run's 0..1, never
    going backwards, and forwards it to `report` -- on every new stage, and
    within a stage only when it has moved by STEP (an upload ticks every
    256 kB; the console needs a few hundred updates a run, not thousands)."""

    STEP = 0.005

    def __init__(self, plan, report: Optional[Report]):
        self.starts = {stage: start for stage, start in plan}
        ends = [start for _, start in plan[1:]] + [1.0]
        self.ends = {stage: end for (stage, _), end in zip(plan, ends, strict=True)}
        self.report = report
        self.last = 0.0
        self._sent: Optional[tuple] = None

    def __call__(self, stage: str, fraction: float = 0.0) -> None:
        start, end = self.starts[stage], self.ends[stage]
        value = start + (end - start) * min(max(float(fraction), 0.0), 1.0)
        self.last = max(self.last, value)
        if self.report is None:
            return
        if (self._sent is not None and self._sent[0] == stage and self.last < 1.0
                and self.last - self._sent[1] < self.STEP):
            return
        self._sent = (stage, self.last)
        self.report(stage, round(self.last, 4))


class PipelineError(RuntimeError):
    """A step failed in a way the operator should be told about, in plain words."""


class PipelineRefused(PipelineError):
    """Refused before anything started: '<CODE>: <plain words>', the shape of
    the bridge's survey_controller.SurveyRejected (which the pipeline cannot
    import), so the bridge can hand `code` and `sentence` straight on.
    Not a failed run: callers that fall back on a PipelineError re-raise it."""

    def __init__(self, code: str, sentence: str) -> None:
        super().__init__("{}: {}".format(code, sentence))
        self.code = code
        self.sentence = sentence


@dataclass
class PipelineResult:
    """What a run made. `error` is None on success; then `map_id` is the draft
    map (process_survey) or the map whose moved list was replaced
    (find_moving), and `moved_spots` how many moved spots its list holds
    (None when the search could not run). `warnings` are things worth telling
    the operator that did not stop the run (no planning grid, no moved list)."""

    map_id: Optional[str] = None
    moved_spots: Optional[int] = None
    error: Optional[str] = None
    warnings: List[str] = field(default_factory=list)
    survey_id: Optional[str] = None
    planning: Optional[bool] = None
    details: dict = field(default_factory=dict)
    # A merge (0.0.57): the pending merge the run made or rebuilt the grid for,
    # and the sentence the console shows with it -- a refused fit's reason, or
    # why the planning grid did not reach the server (SurveyStatus.merge_note).
    # The run still ends done (`error` None) in both cases.
    merge_id: Optional[str] = None
    merge_note: Optional[str] = None

    @property
    def ok(self) -> bool:
        return self.error is None

    def to_json(self) -> dict:
        return asdict(self)

    @classmethod
    def from_json(cls, data: dict) -> "PipelineResult":
        known = {k: data[k] for k in cls.__dataclass_fields__ if k in data}
        return cls(**known)
