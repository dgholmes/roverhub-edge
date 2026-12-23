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
      pipeline/         this package's work and results
        rebuild/        the map and path rebuilt from bag/ after Stop & save
                        (rebuild.py): map.pcd, odometry/ (a bag of /Odometry),
                        rebuild.json saying which map the steps used and why
"""
from __future__ import annotations

import logging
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


# Retired by the retention rule of 2026-12-10 (retention.py): still read, so a
# device .env that sets them is not a surprise, and ignored.
RETIRED_RETENTION_ENV = ("SURVEY_KEEP_RECORDINGS", "SURVEY_KEEP_GB")
_retired_warned = [False]


def _warn_retired_retention_env() -> None:
    set_names = [n for n in RETIRED_RETENTION_ENV if os.environ.get(n, "").strip()]
    if set_names and not _retired_warned[0]:
        _retired_warned[0] = True
        logging.getLogger("survey_pipeline").warning(
            "%s %s ignored since 2026-12-10: a recording is deleted only once the server holds "
            "a checked copy, and only while the disk has less than SURVEY_MIN_FREE_KEEP_GB free "
            "(retention.py)", ", ".join(set_names), "is" if len(set_names) == 1 else "are")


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


def _env_bool(name: str, default: bool) -> bool:
    raw = os.environ.get(name, "").strip().lower()
    if not raw:
        return default
    return raw not in ("0", "false", "no", "off")


# The FAST-LIO2 config scripts/survey/start.sh runs the live survey with
# (tests/test_rebuild.py checks the two agree). `~` is the device user's home.
FASTLIO_PARAMS_FILE = "~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml"


@dataclass(frozen=True)
class RebuildOptions:
    """The map rebuilt from the recording after Stop & save (rebuild.py).

    `rate` is ros2 bag play's --rate; the one retry runs at half of it, unless
    `retry` is off (a survey that chose one pass, 0.0.63). The
    rebuild is used when FAST-LIO2 published a pose for at least
    `kept_up_ratio` of the bag's lidar scans. `domain_id` is the ROS domain it
    runs in, alone (ROS_LOCALHOST_ONLY=1): NOT 77, which the hand replays on
    rover-jetson use. Each attempt may take `timeout_factor` x the bag's
    length / rate, plus `timeout_margin_s`. `legs_check` compares each
    rebuilt path with the robot's leg odometry (legs_check.py): an attempt
    that disagrees counts as failed, like one that fell behind."""
    enabled: bool = True
    rate: float = 1.0
    domain_id: int = 78
    kept_up_ratio: float = 0.99
    timeout_factor: float = 1.5
    timeout_margin_s: float = 180.0
    params_file: str = FASTLIO_PARAMS_FILE
    legs_check: bool = True
    # The rebuild's preview map (0.0.53): the bridge watches the replay with
    # survey_map.py and shows the map being remade. SURVEY_REBUILD_PREVIEW=0
    # turns it off -- e.g. to compare kept-up ratios with and without it.
    preview: bool = True
    # 0.0.63: run a pass that fell behind once more at half the rate. Off for a
    # survey that chose a single pass ("full" or "half"); never from .env.
    retry: bool = True
    # Stop a first pass that can no longer keep up and go straight to the
    # slower one (rebuild.EarlyStop). Off: the pass plays to its end and its
    # record only notes when it would have been stopped (`would_stop_early`),
    # so real surveys can show whether the live count agrees with the final
    # one before this is trusted. SURVEY_REBUILD_EARLY_STOP=1 turns it on.
    early_stop: bool = False

    def __post_init__(self) -> None:
        if not 0.05 <= float(self.rate) <= 4.0:
            raise ValueError("SURVEY_REBUILD_RATE must be between 0.05 and 4 (got {})"
                             .format(self.rate))
        if not 0 <= int(self.domain_id) <= 232:
            raise ValueError("SURVEY_REBUILD_DOMAIN_ID must be a ROS domain, 0..232 (got {})"
                             .format(self.domain_id))
        if not 0.0 < float(self.kept_up_ratio) <= 1.0:
            raise ValueError("SURVEY_REBUILD_KEPT_UP must be above 0 and at most 1 (got {})"
                             .format(self.kept_up_ratio))
        if float(self.timeout_factor) < 1.0 or float(self.timeout_margin_s) < 0:
            raise ValueError("SURVEY_REBUILD_TIMEOUT_FACTOR must be at least 1 and "
                             "SURVEY_REBUILD_TIMEOUT_MARGIN_S at least 0")

    def attempt_timeout_s(self, bag_seconds: float, rate: float) -> float:
        """How long one attempt at `rate` may take, for a bag `bag_seconds` long."""
        return (float(self.timeout_factor) * max(float(bag_seconds), 0.0) / float(rate)
                + float(self.timeout_margin_s))


@dataclass(frozen=True)
class PipelineConfig:
    cloud_api_url: str
    site_id: str
    robot_id: str
    cloud_api_key: str = ""
    survey_root: Path = field(default_factory=lambda: Path.home() / "surveys")
    # Retention (retention.py, rule of 2026-12-10): a recording goes only once
    # the server holds a checked copy (RECORDING_COPIED), oldest first, and
    # only while the disk has less than `min_free_keep_bytes` free; the small
    # results (pipeline/: cloud, counts, moved layer -- enough to re-run
    # FIND_MOVING) of the newest `keep_results`. Older survey dirs go once
    # their recording is gone.
    min_free_keep_bytes: int = 40 * GIB
    # ... and only while RECORDING_COPIED's last server check is younger than this.
    recording_verify_max_age_s: float = 3600.0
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
    rebuild: RebuildOptions = field(default_factory=RebuildOptions)

    def survey_dir_for(self, survey_id: str) -> Path:
        return survey_dir_for(self.survey_root, survey_id)

    @classmethod
    def from_env(cls, **overrides) -> "PipelineConfig":
        """CLOUD_API_URL (else http://<CLOUD_MQTT_URL host>:8000), CLOUD_API_KEY,
        SITE_ID, ROBOT_ID -- the bridge's own names -- plus SURVEY_ROOT,
        SURVEY_MIN_FREE_KEEP_GB (40), RECORDING_VERIFY_MAX_AGE_S (3600), SURVEY_KEEP_RESULTS (20) -- SURVEY_KEEP_RECORDINGS
        and SURVEY_KEEP_GB are read and ignored, with one warning --
        SURVEY_PLANNING_CORRIDOR_M, SURVEY_PLANNING_MIN_OBSTACLE_AREA, and the
        rebuild's SURVEY_REBUILD (on), SURVEY_REBUILD_RATE (1.0),
        SURVEY_REBUILD_DOMAIN_ID (78), SURVEY_REBUILD_KEPT_UP (0.99),
        SURVEY_REBUILD_TIMEOUT_FACTOR (1.5), SURVEY_REBUILD_TIMEOUT_MARGIN_S (180),
        SURVEY_LEGS_CHECK (on), SURVEY_REBUILD_PREVIEW (on)."""
        _warn_retired_retention_env()
        url = os.environ.get("CLOUD_API_URL", "").strip() or default_cloud_api_url(
            os.environ.get("CLOUD_MQTT_URL", "mqtt://localhost:1883"))
        root = os.environ.get("SURVEY_ROOT", "").strip()
        values = dict(
            cloud_api_url=url,
            cloud_api_key=os.environ.get("CLOUD_API_KEY", "").strip(),
            site_id=os.environ.get("SITE_ID", "site-dev"),
            robot_id=os.environ.get("ROBOT_ID", "robot-dev-01"),
            survey_root=Path(os.path.expanduser(root)) if root else Path.home() / "surveys",
            min_free_keep_bytes=int(_env_float("SURVEY_MIN_FREE_KEEP_GB", 40.0) * GIB),
            recording_verify_max_age_s=_env_float("RECORDING_VERIFY_MAX_AGE_S", 3600.0),
            keep_results=_env_int("SURVEY_KEEP_RESULTS", 20),
            planning=PlanningOptions(
                corridor_m=_env_float("SURVEY_PLANNING_CORRIDOR_M", 1.5),
                min_obstacle_area_m2=_env_float("SURVEY_PLANNING_MIN_OBSTACLE_AREA", 0.0)),
            rebuild=RebuildOptions(
                enabled=_env_bool("SURVEY_REBUILD", True),
                rate=_env_float("SURVEY_REBUILD_RATE", 1.0),
                domain_id=_env_int("SURVEY_REBUILD_DOMAIN_ID", 78),
                kept_up_ratio=_env_float("SURVEY_REBUILD_KEPT_UP", 0.99),
                timeout_factor=_env_float("SURVEY_REBUILD_TIMEOUT_FACTOR", 1.5),
                timeout_margin_s=_env_float("SURVEY_REBUILD_TIMEOUT_MARGIN_S", 180.0),
                legs_check=_env_bool("SURVEY_LEGS_CHECK", True),
                preview=_env_bool("SURVEY_REBUILD_PREVIEW", True),
                early_stop=_env_bool("SURVEY_REBUILD_EARLY_STOP", False)),
        )
        values.update(overrides)
        return cls(**values)

    def to_json(self) -> dict:
        out = asdict(self)
        out["survey_root"] = str(self.survey_root)
        return out

    @classmethod
    def from_json(cls, data: dict) -> "PipelineConfig":
        # Only the fields this version has (the retired retention limits of
        # a config written by an older bridge are dropped).
        known = set(cls.__dataclass_fields__)
        data = {k: v for k, v in data.items() if k in known}
        data["survey_root"] = Path(data["survey_root"])
        data["planning"] = PlanningOptions(**data.get("planning", {}))
        data["rebuild"] = RebuildOptions(**data.get("rebuild", {}))
        return cls(**data)


def survey_dir_for(root: Path, survey_id: str) -> Path:
    """`root / survey_id`, refusing an id that could leave `root`."""
    if not isinstance(survey_id, str) or not SURVEY_ID_RE.fullmatch(survey_id) or ".." in survey_id:
        raise ValueError("survey id {!r} is not a plain name (letters, digits, '_', '.', '-')"
                         .format(survey_id))
    return Path(root) / survey_id

