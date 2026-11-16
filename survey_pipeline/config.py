"""Settings for the post-survey pipeline, and where a survey's files live.

The bridge builds a `PipelineConfig` from its own config (cloud URL, device
key, site and robot) and passes it in; `PipelineConfig.from_env()` reads the
same variables the bridge's .env sets, for the hand-run CLI and as the default.

A survey's directory is `<SURVEY_ROOT>/<survey_id>/` (survey_dir_for). The
survey controller records into it; this package reads it, writes its own work
into `<survey_dir>/pipeline/`, and prunes old ones (retention.py):

    <survey_id>/
      bag/              the lidar bag: rosbag2 directory (metadata.yaml + *.mcap)
                        with /livox/lidar and /Odometry, as scripts/survey/start.sh
                        records it
      map.pcd           FAST-LIO2's map, written by /map_save (guide 12 sec. 5) --
                        any single *.pcd at the top level is accepted too
      cameras/          the optional camera bag (never read here)
      survey.json       optional: the controller's own record
      KEEP              optional: never prune this survey
      pipeline/         this package's work and results (layout.py)
"""
from __future__ import annotations

import os
import re
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

SURVEY_ID_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")
GIB = 1024 ** 3


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name, "").strip()
    return float(raw) if raw else default


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name, "").strip()
    return int(raw) if raw else default


def default_cloud_api_url(mqtt_url: str) -> str:
    """robot_bridge/config.py's rule: http://<broker host>:8000."""
    host = mqtt_url.split("://", 1)[-1].split(":", 1)[0] or "localhost"
    return "http://{}:8000".format(host)


@dataclass(frozen=True)
class PlanningOptions:
    """planning_grid.py options for the automatic planning grid.

    `walked` mode always: the robot's own path is the only evidence a new
    survey has. Boundary mode needs a geofence drawn in THIS survey's frame,
    and a fresh survey has none; on a re-survey the kept zones were drawn on
    the previous survey's frame, so they are passed in (no-go and stairs make
    cells occupied, which is the safe side) but never trusted to make space
    free. `corridor_m` 1.5 is what the office map was deployed with
    (2026-11-10); despeckling is off because the moved layer, reviewed in the
    map editor, now does that job on evidence instead of size."""
    corridor_m: float = 1.5
    swept_m: float = 0.25
    min_hits: int = 3
    min_obstacle_area_m2: float = 0.0
    min_path_coverage: float = 0.95


@dataclass(frozen=True)
class PipelineConfig:
    cloud_api_url: str
    site_id: str
    robot_id: str
    cloud_api_key: str = ""
    survey_root: Path = field(default_factory=lambda: Path.home() / "surveys")
    # Retention (retention.py): the recordings (bag/, cameras/) of the newest
    # `keep_recordings` surveys, while they fit in `max_recording_bytes`; the
    # small results (pipeline/: cloud, counts, moved layer -- enough to re-run
    # FIND_MOVING) of the newest `keep_results`. Older survey dirs go.
    keep_recordings: int = 5
    max_recording_bytes: int = 30 * GIB
    keep_results: int = 20
    # The interpreter for the pipeline's own process. The bridge's venv python
    # has numpy, which is all it needs.
    python: str = field(default_factory=lambda: sys.executable)
    # The child runs at this niceness so the bridge and Nav2 keep their cores.
    nice: int = 10
    http_timeout_s: float = 60.0
    upload_timeout_s: float = 900.0
    # The server's survey job: levelling, the grid, the quality report.
    job_timeout_s: float = 1800.0
    job_poll_s: float = 2.0
    planning: PlanningOptions = field(default_factory=PlanningOptions)

    def survey_dir_for(self, survey_id: str) -> Path:
        return survey_dir_for(self.survey_root, survey_id)

    @classmethod
    def from_env(cls, **overrides) -> "PipelineConfig":
        """CLOUD_API_URL (else http://<CLOUD_MQTT_URL host>:8000), CLOUD_API_KEY,
        SITE_ID, ROBOT_ID -- the bridge's own names -- plus SURVEY_ROOT,
        SURVEY_KEEP_RECORDINGS, SURVEY_KEEP_GB, SURVEY_KEEP_RESULTS,
        SURVEY_PLANNING_CORRIDOR_M, SURVEY_PLANNING_MIN_OBSTACLE_AREA."""
        url = os.environ.get("CLOUD_API_URL", "").strip() or default_cloud_api_url(
            os.environ.get("CLOUD_MQTT_URL", "mqtt://localhost:1883"))
        root = os.environ.get("SURVEY_ROOT", "").strip()
        values = dict(
            cloud_api_url=url,
            cloud_api_key=os.environ.get("CLOUD_API_KEY", "").strip(),
            site_id=os.environ.get("SITE_ID", "site-dev"),
            robot_id=os.environ.get("ROBOT_ID", "robot-dev-01"),
            survey_root=Path(os.path.expanduser(root)) if root else Path.home() / "surveys",
            keep_recordings=_env_int("SURVEY_KEEP_RECORDINGS", 5),
            max_recording_bytes=int(_env_float("SURVEY_KEEP_GB", 30.0) * GIB),
            keep_results=_env_int("SURVEY_KEEP_RESULTS", 20),
            planning=PlanningOptions(
                corridor_m=_env_float("SURVEY_PLANNING_CORRIDOR_M", 1.5),
                min_obstacle_area_m2=_env_float("SURVEY_PLANNING_MIN_OBSTACLE_AREA", 0.0)),
        )
        values.update(overrides)
        return cls(**values)

    def to_json(self) -> dict:
        out = asdict(self)
        out["survey_root"] = str(self.survey_root)
        return out

    @classmethod
    def from_json(cls, data: dict) -> "PipelineConfig":
        data = dict(data)
        data["survey_root"] = Path(data["survey_root"])
        data["planning"] = PlanningOptions(**data.get("planning", {}))
        return cls(**data)


def survey_dir_for(root: Path, survey_id: str) -> Path:
    """`root / survey_id`, refusing an id that could leave `root`."""
    if not isinstance(survey_id, str) or not SURVEY_ID_RE.fullmatch(survey_id) or ".." in survey_id:
        raise ValueError("survey id {!r} is not a plain name (letters, digits, '_', '.', '-')"
                         .format(survey_id))
    return Path(root) / survey_id

