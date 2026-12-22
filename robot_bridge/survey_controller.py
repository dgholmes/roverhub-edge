"""Surveying a site from the console (schema 0.0.23): START_SURVEY, STOP_SURVEY, FIND_MOVING,
and REPROCESS_SURVEY and SKIP_MOVING_SEARCH (0.0.29).

Until 2026-11-16 a survey meant SSH to the device and scripts/survey/start.sh
by hand. This runs the same scripts for the console, with the map growing live
while the operator drives, and hands the result to the post-survey pipeline.

WHAT HAPPENS
------------
START_SURVEY (ack once the start is under way; the rest is on survey/status):
  starting   the pause file is written, so the nav stack (nav_service.sh) lets
             go of the lidar; once no lidar driver or FAST-LIO2 runs,
             scripts/survey/start.sh starts the driver, the bag and FAST-LIO2
             (cameras only if StartSurveyParams.cameras asks: off by default)
             and the live map child (survey_map.py) starts
  recording  the operator drives with the ordinary controls; survey/map every
             ~2 s, survey/status every second
STOP_SURVEY save (ack once the stop is under way):
  saving     /map_save, then the recorders stop (stop.sh); the pause file is
             removed, so nav comes back by itself
  processing the post-survey pipeline (survey_pipeline.process_survey). First
             "rebuilding the map from the recording (n of m min)": FAST-LIO2
             re-run on the survey's own bag (survey_pipeline/rebuild.py), in
             ROS domain SURVEY_REBUILD_DOMAIN_ID (78) on this host only, at
             the bridge's own priority, about the survey's length at
             SURVEY_REBUILD_RATE 1.0 -- with nav already back. If it kept up
             (poses >= 99 % of scans, one retry at half the rate) its map and
             path are the ones used; if not, the live map and path, as
             before, and the later stages say "(with the live map: ...)"
             and the result carries the warning. SURVEY_REBUILD=0 skips it.
             While the rebuild runs, its map is shown as it is remade
             (0.0.53, RebuildPreview below): survey_map.py --rebuild watches
             the replay in the rebuild's domain, niced, and its frames go out
             on survey/map as source "rebuild" about every 10 s; its pose
             count against the scans played goes into SurveyStatus.rebuild,
             with each attempt's exact numbers once it ends.
             SURVEY_REBUILD_PREVIEW=0 turns the map off.
  uploading  find what moved, build the planning grid, upload a draft map
  done       with the draft's map_id and how many moved spots it found
STOP_SURVEY discard: the recorders stop without saving, the survey's folder
  is deleted, the pause file removed: `discarded`.
Anything that goes wrong: `failed` with the reason in plain words, the
  recorders stopped, the pause file removed. A recording that exists is kept.
FIND_MOVING: the pipeline's find_moving on a kept survey, reported the same
  way (processing -> done | failed), for that survey's id. Unlike the others
  its ack waits for the end, and carries {"map_id", "moved_spots"} or
  {"error"} (command_sender).
REPROCESS_SURVEY ("Process again"; with `rebuild`, "Rebuild from recording"):
  the processing after Stop & save, run again on a recording still on the
  robot, with the command's floor, floor name and map for this run only
  (survey.json is left as the survey asked; pipeline/params.json records
  what the run used). `rebuild` re-runs the rebuild from the bag, fresh;
  without it a finished rebuild is reused, as after Stop & save. Reported
  processing -> uploading -> done | failed; its ack waits for the end, like
  FIND_MOVING's, within commands.REPROCESS_SURVEY_BUDGET_S.
  A recording no longer on the robot (retention or a delete took its bag)
  is fetched back first when the server holds a complete copy
  (recording_upload.py, 2026-12-10): the run's first stage is FETCH_STAGE,
  "fetching the recording from the server (n of m GB)", Range-resumable and
  sha256-checked, refused REJECTED_DISK_FULL with less than its size plus
  SURVEY_MIN_FREE_GB free. With no server copy: REJECTED_SURVEY_NO_RECORDING.
SKIP_MOVING_SEARCH ("Skip for now", while the stage is MOVING_STAGE): writes
  pipeline/skip_moving in the survey being processed (after Stop & save, or
  REPROCESS_SURVEY -- never FIND_MOVING, which is someone asking for the
  search). The pipeline's child polls it, stops the search and uploads the
  map without a moved list. Ack at once: {"skipped": true}, or, once the
  search's stage has passed, {"skipped": false, "why": "already finished"}
  with nothing written. Nothing processing, or another survey processing:
  REJECTED_SURVEY_NOT_PROCESSING (the survey may well exist, so not
  _UNKNOWN). The flag lives only as long as its run: removed when a run
  starts and when it ends, however it ends, so Process again searches again
  and a hand-run CLI retry is never skipped by a leftover. Allowed under
  the E-Stop latch, like STOP_SURVEY: it moves nothing.

THE PROCESSING QUEUE (0.0.60, survey_queue.py; spec
docs/superpowers/specs/2026-12-16-survey-processing-queue-design.md). The
robot does at most one of: recording a survey, processing one.
  * STOP_SURVEY save with process "later": saving as above, then `done` with
    no map and `queued` set; the recording waits in
    <survey>/pipeline/queue.json, with survey.json's floor, map, floor shape
    and rebuild switch, for the queue runner (process_queued) or Process now.
    Without the field (an older console) it processes at once, as before.
  * Every run after Stop & save, and every queue run, keeps queue.json's
    state truthful: processing, then processed (with the map) or failed
    (with why). REPROCESS_SURVEY and FIND_MOVING leave the queue alone.
  * START_SURVEY while a run after Stop & save or a queue run processes
    TAKES IT OVER: the new survey's own checks first, then that recording is
    queued again, its run cancelled and waited for (the pipeline child, the
    rebuild's processes by node name and pids) for up to TAKEOVER_WAIT_S --
    past that, REJECTED_SURVEY_BUSY with the recording still queued -- and
    then the normal start. A rebuild still running is lost; a finished one
    is reused by the next run. The ack carries {"took_over": "<id>"}. During
    REPROCESS_SURVEY, its fetch, or FIND_MOVING, START_SURVEY is still
    REJECTED_SURVEY_BUSY.
  * A bridge restart that finds such a run interrupted puts it back in line
    (`interrupted` + 1 in queue.json; on_interrupted_run hears it, so the
    runner can pause auto) and publishes `idle`; its second interruption
    fails it. Any other recording the queue still calls processing is
    treated the same way.
  * StartSurveyParams.rebuild False skips the rebuild for that survey, True
    runs it on a device with SURVEY_REBUILD=0 (survey.json "rebuild").

WHAT IT REFUSES (command_sender asks, safety_manager refuses the rest)
  * a second survey, or FIND_MOVING, while one is starting, recording or being
    processed (REJECTED_SURVEY_BUSY); REPROCESS_SURVEY then is
    REJECTED_SURVEY_ACTIVE, and for a survey this robot never had
    REJECTED_SURVEY_UNKNOWN, or whose bag is gone with no complete copy on
    the server REJECTED_SURVEY_NO_RECORDING;
  * a survey id already used on this device (REJECTED_SURVEY_EXISTS), or one
    that is not a plain name (REJECTED_INVALID_PARAMS: letters, digits, _ . -,
    starting with a letter or digit -- it names a folder);
  * a disk with less than SURVEY_MIN_FREE_GB free (REJECTED_DISK_FULL);
  * adding to a map floor (0.0.57, below): a robot that does not run that
    floor of that map at the console's version (REJECTED_MERGE_MAP_MISMATCH),
    or cannot locate itself on it (REJECTED_MERGE_NOT_PLACED); a REPROCESS
    window the pipeline cannot rebuild, or one without a merge
    (REJECTED_MERGE_WINDOW, the pipeline's PipelineRefused, handed on as
    the command's refusal). command_sender refuses merge params on a
    shared/ older than 0.0.57 (REJECTED_SURVEY_UNAVAILABLE: it would drop
    them and replace the floor) and a merge start while the robot moves
    (REJECTED_ROBOT_MOVING).
While the lidar is the survey's (`lidar_held`: starting, recording, saving),
safety_manager refuses NAV_GOTO, START_MISSION, RESET_POSITION and RESUME
with REJECTED_SURVEY_ACTIVE. DRIVE and the manual controls work as always.
E-Stop does not touch the survey: the operator decides to save or discard.

ADDING TO A MAP FLOOR (0.0.57; the root repo's docs/superpowers/specs/
2026-12-15-add-survey-to-map-design.md sections 1, 2, 9). START_SURVEY with
`merge` (and map_id, floor_index, map_hash):
  * at once, refused REJECTED_MERGE_MAP_MISMATCH unless the robot runs map_id,
    on floor_index (a robot on another floor of it changes floor first), and
    that floor's content hash -- not the bundle's -- equals map_hash; a floor
    with no hash on the robot is refused too. Refused REJECTED_MERGE_NOT_PLACED
    with no nav link or no known lidar mount;
  * then, in `starting` ("Placing the robot on the map"), BEFORE the pause file:
    NavLink.find(hint = AMCL's last pose or None, whole_map=True,
    floor=floor_index). Only "placed" with the whole map not disagreeing
    stands. Under the cloud localiser (NAV_LOCALISER=cloud: the finder answers
    "unavailable" there) it is the node's own 3-D locate within 3 m of its
    last pose instead -- Set position's path, NavLink.set_initial_pose --
    accepted only `matched`; the node's rival-ratio refusal ("ambiguous")
    stands in for the whole-map check, and with no last pose the robot is
    not placed (the node has no whole-map search). Anything else (no answer,
    refused, dropped, unavailable, unmatched, a link error) ends the start `failed`,
    "REJECTED_MERGE_NOT_PLACED: <the spec's sentence>", with nothing paused
    or started. The finder's pose is base_link's; the seed is the LIDAR's
    (lidar_mount.scan_from_base with the mount in use), MergeSeed source
    "located", z None, kept in survey.json as `seed` with `merge` and
    `map_hash` (survey_pipeline.pipeline._given_seed reads it for a rescan);
  * DRIVE (not a zero DRIVE) is refused REJECTED_SURVEY_ACTIVE from the start
    until the recorder runs (`drive_blocked`, safety_manager). The find moves
    nothing, so E-Stop has nothing of it to cancel and is never gated;
    STOP_SURVEY cancels the locate.
REPROCESS_SURVEY with `merge` hands the pipeline a dict: the run's params plus
merge, merge_id, window_start_s, window_end_s and seed (a pin -- base_link's
pose as the operator placed it -- converted to the lidar's like the located
seed). `rebuild` False reuses a finished window's rebuild.

AI DETECTION IS OFF FOR THE WHOLE SURVEY (2026-11-25). Perception holds about
2.6 GB, a third of an Orin Nano's memory, and FAST-LIO2 is what it competes
with. So in every busy state -- starting to uploading, the rebuild's FAST-LIO2
and a later Process again / FIND_MOVING included -- a second pause file exists
(DETECTION_PAUSE_FILE, default ~/.local/state/roverhub/detection.pause, with
this boot's id like the nav stack's). perception/detection_switch.py reads it:
the service stops, exits, and waits without its models until the file is
gone, then comes back as the operator had it set. Nothing waits for
perception to stop (start.sh takes ~20 s to reach FAST-LIO2; perception looks
every 2 s). A hold that cannot be written is logged and never fails the
survey. On a device with no perception the file is written and read by nobody.

GUARDS while recording: past SURVEY_MAX_DURATION_S the survey is stopped and
saved by itself, and processed as after Stop & save. Near a full disk (0.0.62)
it is stopped and saved too, but NOT processed there and then -- processing
needs room the disk no longer has, and used to end the survey `failed`. It is
saved and queued (the queue waits for disk), ending `done` with no map and
`stopped_for` "disk_full". "Near full" is the disk reserve (disk_reserve_gb):
half of SURVEY_MIN_FREE_GB, at least DISK_RESERVE_FLOOR_GB, plus a minute of
recording at the survey's own measured rate, so the stop and the map save
still fit. Every status while recording carries the free space and that
reserve, for the console's "minutes left". Bag finalisation on a disk this
full is not hardware-verified.

A BRIDGE RESTART MID-SURVEY never leaves the lidar held. The survey in
progress is kept in BRIDGE_STATE_DIR/survey-active.json; a bridge that starts
and finds it stops whatever is left of the recorders (stop.sh --no-save; the
bridge's own unit usually took them down already: KillMode=control-group),
keeps the recording, removes the pause file and publishes `failed` saying so.
The same happens on a clean shutdown (close()). A bridge that stopped while
the map was being processed also stops what the rebuild left running
(survey_pipeline.stop_rebuild: its own pids and its own node name, never
`pkill`); a cancelled run stops them on its way out.

WHERE THINGS ARE: one folder per survey, <SURVEY_ROOT>/<survey id>/ (default
~/surveys), in the layout the post-survey pipeline reads (survey_pipeline/
config.py) -- start.sh records there when SURVEY_OUT is set:
  bag/          the lidar bag (/livox/lidar /livox/imu /foot_odom/data /Odometry /path)
  cameras/      the optional camera bag (only with cameras on)
  map.pcd       FAST-LIO2's map, from /map_save at Stop & save
  survey.json   what was asked: survey_id, name, floor_index, map_id, cameras,
                floor_label, floor_shape (0.0.55), robot_id, site_id, stamp,
                started_at, stopped_at, elapsed_s
  logs/         the run's driver / FAST-LIO2 / bag logs
  pipeline/     the pipeline's own work (survey_pipeline)

The schema (shared/schemas/survey.py, 0.0.23) is loaded lazily, as log_feed
does: a device whose shared/ is older runs without surveys (one warning).
"""
from __future__ import annotations

import asyncio
import inspect
import json
import math
import logging
import os
import re
import shutil
import signal
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Awaitable, Callable, Dict, List, Optional

from clock import utc_now

logger = logging.getLogger("robot_bridge.survey_controller")

LIDAR_HELD_STATES = frozenset({"starting", "recording", "saving"})
BUSY_STATES = frozenset({"starting", "recording", "saving", "processing", "uploading"})
# AI detection is held off (module doc): the lidar-held states for the live
# FAST-LIO2, processing for the rebuild's, uploading so it is one stretch.
DETECTION_HELD_STATES = BUSY_STATES

SURVEY_SCRIPTS = ("env.sh", "start.sh", "stop.sh", "status.sh", "camera_bag.sh")
STATUS_EVERY_S = 1.0
# The disk reserve (0.0.62): never below this, plus DISK_RESERVE_LEAD_MIN of
# recording at the measured rate (the time a stop and the map save take).
DISK_RESERVE_FLOOR_GB = 1.0
DISK_RESERVE_LEAD_MIN = 1.0
# The rate is measured only after this much recording.
DISK_RATE_AFTER_S = 30.0
# The survey's health (0.0.56, survey_health.py) arrives on the map child's
# 1 s stats line; none for this long and it is "unknown" (stale), never left
# reading "ok". A broken survey stays broken: the child may have died of it.
HEALTH_STALE_S = 5.0
# start.sh waits up to 20 s for /livox/lidar, plus the camera recorder's settle.
START_TIMEOUT_S = 60.0
def _rebuild_wanted(params) -> bool:
    """Whether this survey's map will be rebuilt from its recording: its own
    switch (StartSurveyParams.rebuild, 0.0.60) when said, else the device's
    SURVEY_REBUILD, read as survey_pipeline.config reads it (on unless
    0/false/no/off)."""
    switch = getattr(params, "rebuild", None)
    if switch is not None:
        return bool(switch)
    raw = os.environ.get("SURVEY_REBUILD", "").strip().lower()
    return raw not in ("0", "false", "no", "off")


# What ScriptRunner.stop answers when stop.sh found no map file (its exit 3).
NO_LIVE_MAP = "FAST-LIO2 did not save the map (no map file after /map_save)"
# stop.sh: /map_save (timeout 60) plus ~15 s of stopping.
STOP_TIMEOUT_S = 120.0
MAP_CHILD_CLOSE_S = 3.0
# The longest line the bridge reads from survey_map.py. A map line carries a
# PNG of up to MAX_SURVEY_MAP_PNG_B64 (600 000) characters plus up to 1000
# path points, so asyncio's default of 64 KiB is far too short: on rover-jetson
# on 2026-12-15 the map outgrew it mid-survey and the live map and its stats
# stopped for good. 4 MiB leaves room for both several times over.
MAP_CHILD_LINE_LIMIT = 4 * 1024 * 1024
LIDAR_PROCESSES = ("livox_ros_drive", "fastlio_mapping")
# Skip for now (0.0.29): survey_pipeline.common's STAGE_MOVING and
# SKIP_MOVING_FILE, repeated here because the bridge imports survey_pipeline
# only lazily (tests/test_survey_skip.py checks they agree). The console
# shows Skip for now on exactly this stage text: do not change it.
MOVING_STAGE = "finding things that moved"
# REPROCESS_SURVEY on a recording fetched back from the server
# (recording_upload.py): the run's first stage, "(n of m GB)" after it.
FETCH_STAGE = "fetching the recording from the server"
SKIP_MOVING_FILE = "skip_moving"
# The rebuild's preview map (0.0.53; RebuildPreview). Its child runs niced:
# the preview must never be why a rebuild falls behind.
REBUILD_PREVIEW_NICE = 10
# Before a live pose count is compared with the scans played: FAST-LIO2's own
# lag and the player's start-up, in seconds of wall time.
REBUILD_LAG_ALLOWANCE_S = 5.0
# Keeping up is judged once this much of the recording has played (before
# that, a few scans' lag is a large share), and only on a count heard recently.
REBUILD_JUDGE_AFTER_S = 120.0
REBUILD_STATS_STALE_S = 10.0
REBUILD_RMW = "rmw_cyclonedds_cpp"
# Adding a survey to a map floor (0.0.57): the refusal codes and the sentence
# the spec gives a start that could not locate the robot (section 2).
MERGE_MAP_MISMATCH = "REJECTED_MERGE_MAP_MISMATCH"
MERGE_NOT_PLACED = "REJECTED_MERGE_NOT_PLACED"
MERGE_NOT_PLACED_SENTENCE = ("the robot could not place itself on this map; move to ground the map has, "
                             "or set its position (LiveOps › Set position) and start again")
MERGE_LOCATE_STAGE = "Placing the robot on the map"
# The REPROCESS_SURVEY params a merge passes to the pipeline as they came
# (survey_pipeline.runner.process_survey / pipeline.run_process read them).
MERGE_REPROCESS_KEYS = ("merge", "merge_id", "window_start_s", "window_end_s")


def _mount_doc(mount) -> dict:
    """A mount (x, y, yaw rad) as the upload's `lidar_mount`: {x_m, y_m, yaw_deg}."""
    return {"x_m": float(mount[0]), "y_m": float(mount[1]), "yaw_deg": math.degrees(float(mount[2]))}
# A refusal the pipeline's child reports as its result's error.
REFUSAL_RE = re.compile(r"^(REJECTED_[A-Z_]+): (.+)$", re.S)
# The processing queue (0.0.60, survey_queue.py). A new survey takes over a
# processing run only when it was started by Stop & save or by the queue:
# REPROCESS_SURVEY (one-off params, an ack that waits for its end), its fetch
# from the server and FIND_MOVING are someone asking for that run, and stay
# refused REJECTED_SURVEY_BUSY (spec 6.2).
TAKEOVER_RUN_KINDS = frozenset({"after_stop", "queue"})
# How long a takeover waits for the run it cancelled to be fully gone (the
# pipeline child, the rebuild's FAST-LIO2, recorder and player) before it
# refuses the new survey. The rebuild's own stop gives each process a few
# seconds' grace and then kills it, so this is room to spare.
TAKEOVER_WAIT_S = 30.0
# survey.json's fields a queued recording is processed with later: what the
# survey asked (spec 6.1), so the run is the one Stop & save would have made.
QUEUE_PARAM_KEYS = ("survey_id", "name", "floor_index", "map_id", "floor_label", "floor_shape",
                    "cameras", "rebuild", "rebuild_speed")
# The rebuild's speeds (StartSurveyParams.rebuild_speed, 0.0.63): ros2 bag
# play's --rate for the first pass, and whether one that falls behind runs once
# more at half of it. shared's REBUILD_SPEED_PLANS when it has it.
REBUILD_SPEED_PLANS = {
    "full": {"rate": 1.0, "retry": False},
    "half": {"rate": 0.5, "retry": False},
    "full_then_half": {"rate": 1.0, "retry": True},
}
QUEUE_ERROR_MAX = 300


class SurveyRejected(Exception):
    """Refused before anything started: '<CODE>: <plain words>'."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code = code


class SurveyFailed(Exception):
    """A step failed after the start; the message is for the operator."""


def load_survey_schema():
    """shared.schemas.survey, or None on a device whose shared/ predates 0.0.23."""
    try:
        from shared.schemas import survey
    except ImportError:
        return None
    return survey


def load_survey_pipeline():
    """Edge C's survey_pipeline package (roverhub-edge/survey_pipeline), or None
    when it is not on this device. Appended to sys.path, so nothing in it can
    shadow a bridge module."""
    edge_root = str(Path(__file__).resolve().parent.parent)
    if edge_root not in sys.path:
        sys.path.append(edge_root)
    try:
        import survey_pipeline  # type: ignore[import-not-found]
    except ImportError:
        return None
    if not hasattr(survey_pipeline, "process_survey"):
        return None
    return survey_pipeline


class PipelineAdapter:
    """survey_pipeline with this bridge's PipelineConfig (cloud, device key,
    site, robot, SURVEY_ROOT) handed to every call."""

    def __init__(self, module, config) -> None:
        self._module = module
        self._config = config

    async def process_survey(self, survey_dir, params, report, **again):
        """`again`: REPROCESS_SURVEY's `rebuild` and `reprocess` keywords, the
        rebuild's `rebuild_watch`, and the survey's own rebuild switch
        `rebuild_enabled` (0.0.60) and its chosen speed `rebuild_rate` and
        `rebuild_retry` (0.0.63) (survey_pipeline.runner.process_survey)."""
        return await self._module.process_survey(survey_dir, params, report, config=self._config, **again)

    @property
    def rebuild_domain_id(self) -> Optional[int]:
        rebuild = getattr(self._config, "rebuild", None)
        return int(rebuild.domain_id) if rebuild is not None else None

    def side_for_stage(self, stage: str) -> str:
        side = getattr(self._module, "side_for_stage", None)
        return side(stage) if side is not None else "robot"

    async def find_moving(self, params, report):
        return await self._module.find_moving(params, report, config=self._config)

    async def stop_rebuild(self, survey_dir) -> list:
        stop = getattr(self._module, "stop_rebuild", None)
        if stop is None:
            return []
        return await stop(survey_dir, config=self._config)

    async def rebuild_running(self, survey_dir) -> bool:
        """Anything of a rebuild of `survey_dir` still running (by its node
        name and pids, never the comm name). False on an older
        survey_pipeline that cannot tell."""
        look = getattr(self._module, "rebuild_running", None)
        if look is None:
            return False
        return bool(await look(survey_dir))

    def state_for_stage(self, stage: str) -> str:
        return self._module.state_for_stage(stage)


def build_pipeline(config, survey_root: Path):
    """The post-survey pipeline for this bridge, or None when survey_pipeline
    is not on this device (or will not configure)."""
    module = load_survey_pipeline()
    if module is None:
        return None
    try:
        pipeline_config = module.PipelineConfig.from_env(
            cloud_api_url=config.cloud_api_url, cloud_api_key=config.cloud_api_key,
            site_id=config.site_id, robot_id=config.robot_id, survey_root=Path(survey_root))
    except Exception:  # noqa: BLE001 -- the bridge runs without it
        logger.exception("survey_pipeline could not be configured; saved surveys will not be made into maps")
        return None
    return PipelineAdapter(module, pipeline_config)


def safe_name(survey_id: str) -> str:
    """The survey id with only letters, digits, _ and - (the scripts' stamp)."""
    return re.sub(r"[^A-Za-z0-9_-]", "_", survey_id)[:64] or "survey"


# A survey id names its folder: survey_pipeline.config.SURVEY_ID_RE's rule.
SURVEY_ID_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")


def plain_survey_id(survey_id: str) -> bool:
    return bool(SURVEY_ID_RE.fullmatch(survey_id)) and ".." not in survey_id


def has_recording(survey_dir: Path) -> bool:
    """The survey's lidar bag is still here (retention deletes bag/ first):
    bag/ holding an .mcap, or, for a survey recorded by hand, an .mcap
    anywhere in it but pipeline/ and the camera recordings -- where
    survey_pipeline.sources.find_lidar_bag looks."""
    survey_dir = Path(survey_dir)
    bag = survey_dir / "bag"
    if bag.exists():
        return bag.is_file() or any(bag.glob("*.mcap"))
    for path in survey_dir.rglob("*.mcap"):
        rel = path.relative_to(survey_dir).parts
        if rel[0] in ("pipeline", "cameras") or "cameras" in path.parent.name:
            continue
        return True
    return False


def _read_survey_json(survey_dir: Path) -> Dict[str, Any]:
    """survey.json as a dict; {} when there is none (a survey recorded by
    hand) or it cannot be read."""
    try:
        doc = json.loads((Path(survey_dir) / "survey.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return doc if isinstance(doc, dict) else {}


def read_boot_id() -> str:
    try:
        return Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return ""


def running_process_names() -> List[str]:
    """Every process name (comm) on this host; empty where there is no /proc."""
    names = []
    try:
        entries = os.listdir("/proc")
    except OSError:
        return names
    for entry in entries:
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/comm", encoding="utf-8", errors="replace") as f:
                names.append(f.read().strip())
        except OSError:
            continue
    return names


def _remove_skip_flag(survey_dir: Path) -> None:
    """Best effort: pipeline/skip_moving gone (Skip for now, 0.0.29)."""
    try:
        (Path(survey_dir) / "pipeline" / SKIP_MOVING_FILE).unlink()
    except FileNotFoundError:
        pass
    except OSError:
        logger.exception("survey: could not remove %s", Path(survey_dir) / "pipeline" / SKIP_MOVING_FILE)


def _atomic_write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


# ---- the nav stack's pause file -----------------------------------------------------

class NavPause:
    """The pause file nav_service.sh watches (its header, "Lending the lidar to
    a survey"): present, the nav stack stops its driver and waits; gone, it
    takes the lidar back. Carries this boot's id, so a reboot mid-survey never
    keeps nav off."""

    def __init__(self, path: Path, boot_id: Callable[[], str] = read_boot_id) -> None:
        self.path = Path(path)
        self._boot_id = boot_id

    @property
    def engaged(self) -> bool:
        return self.path.exists()

    def engage(self, survey_id: str) -> None:
        _atomic_write(self.path, f"boot_id={self._boot_id()}\nsurvey_id={survey_id}\nat={utc_now().isoformat()}\n")

    def release(self) -> None:
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass


# ---- the scripts --------------------------------------------------------------------

@dataclass
class SurveyOutputs:
    lidar_bag: Path
    camera_bag: Path
    map_pcd: Path


def outputs_in(survey_dir: Path) -> SurveyOutputs:
    """Where start.sh records with SURVEY_OUT set (survey_pipeline's layout)."""
    survey_dir = Path(survey_dir)
    return SurveyOutputs(lidar_bag=survey_dir / "bag", camera_bag=survey_dir / "cameras",
                         map_pcd=survey_dir / "map.pcd")


class ScriptRunner:
    """scripts/survey/{start,stop}.sh, run the way the README says: copied into
    a run folder (SURVEY_RUN_DIR) that holds their pid files and logs, with
    SURVEY_STAMP naming the run and SURVEY_OUT the survey's folder."""

    def __init__(self, scripts_dir: Path, run_dir: Path) -> None:
        self.scripts_dir = Path(scripts_dir)
        self.run_dir = Path(run_dir)

    def _env(self, stamp: str, out: Optional[Path] = None) -> Dict[str, str]:
        env = dict(os.environ)
        env["SURVEY_RUN_DIR"] = str(self.run_dir)
        env["SURVEY_STAMP"] = stamp
        if out is not None:
            env["SURVEY_OUT"] = str(out)
        for name in ("D", "CAM_BAG_OUT"):
            env.pop(name, None)
        return env

    def _prepare(self) -> None:
        self.run_dir.mkdir(parents=True, exist_ok=True)
        for name in SURVEY_SCRIPTS:
            src = self.scripts_dir / name
            if not src.exists():
                raise SurveyFailed(f"the survey scripts are missing on this device ({src})")
            shutil.copyfile(src, self.run_dir / name)

    async def _run(self, args: List[str], stamp: str, timeout_s: float, out_dir: Optional[Path] = None) -> tuple:
        """(exit status, output) of one script. Its output goes to a file, not
        a pipe: start.sh leaves the recorders running in the background, and
        anything among them (the ros2 daemon) holding a pipe open would make
        "the script ended" wait for them. Its own session, so a start that is
        cancelled or hangs is killed with everything it started."""
        name = Path(args[0]).name
        log = self.run_dir / f"{name}.out"
        with open(log, "wb") as out:
            proc = await asyncio.create_subprocess_exec(
                "bash", *args, stdin=asyncio.subprocess.DEVNULL, stdout=out, stderr=out,
                env=self._env(stamp, out_dir), cwd=str(self.run_dir), start_new_session=True,
            )
        try:
            await asyncio.wait_for(proc.wait(), timeout_s)
        except (asyncio.TimeoutError, asyncio.CancelledError):
            _kill_group(proc)
            raise
        text = log.read_text(encoding="utf-8", errors="replace") if log.exists() else ""
        for line in text.splitlines():
            logger.info("survey %s: %s", name, line)
        return proc.returncode, text

    async def start(self, stamp: str, cameras: str, survey_dir: Path) -> None:
        self._prepare()
        try:
            rc, out = await self._run([str(self.run_dir / "start.sh"), "--cameras", cameras], stamp,
                                      START_TIMEOUT_S, survey_dir)
        except asyncio.TimeoutError:
            raise SurveyFailed(f"the lidar driver and FAST-LIO2 did not start within {START_TIMEOUT_S:g} s") from None
        if rc != 0:
            last = next((ln for ln in reversed(out.splitlines()) if ln.strip()), f"exit status {rc}")
            raise SurveyFailed(f"the survey could not start: {last.strip()}")

    async def stop(self, stamp: str, save: bool) -> Optional[str]:
        """Stop the recorders; with save, /map_save first. Returns None, or why
        the map was not saved (the recorders are then stopped anyway)."""
        if not (self.run_dir / "stop.sh").exists():
            self._prepare()
        args = [str(self.run_dir / "stop.sh")] + ([] if save else ["--no-save"])
        try:
            rc, out = await self._run(args, stamp, STOP_TIMEOUT_S)
        except asyncio.TimeoutError:
            rc, out = -1, f"stop.sh did not finish within {STOP_TIMEOUT_S:g} s"
        if save and rc == 3:
            await self.stop(stamp, save=False)
            return NO_LIVE_MAP
        if rc != 0:
            if save:
                await self.stop(stamp, save=False)
            return f"stopping the recorders failed: {out.strip().splitlines()[-1] if out.strip() else rc}"
        return None

    def logs_into(self, dest: Path) -> None:
        dest.mkdir(parents=True, exist_ok=True)
        for name in ("driver.log", "bag.log", "fastlio.log", "cam_bag.log"):
            src = self.run_dir / name
            if src.exists():
                try:
                    shutil.copyfile(src, dest / name)
                except OSError:
                    pass


def _kill_group(proc) -> None:
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError, AttributeError, OSError):
        if proc.returncode is None:
            try:
                proc.kill()
            except (ProcessLookupError, OSError):
                pass


def dir_size_mb(*paths: Path) -> Optional[float]:
    total, found = 0, False
    for path in paths:
        if not path.exists():
            continue
        found = True
        for root, _dirs, files in os.walk(path):
            for name in files:
                try:
                    total += os.path.getsize(os.path.join(root, name))
                except OSError:
                    pass
    return round(total / 1e6, 1) if found else None


# ---- the live map child ---------------------------------------------------------------

class MapChild:
    """survey_map.py as a child process: its `map` and `stats` lines go to the
    callbacks; anything wrong with it only costs the live map, never the
    recording."""

    def __init__(self, spawn: Callable[[], Awaitable[Any]], on_map: Callable[[dict], None],
                 on_stats: Callable[[dict], None]) -> None:
        self._spawn = spawn
        self._on_map = on_map
        self._on_stats = on_stats
        self._proc = None
        self._reader: Optional[asyncio.Task] = None

    async def start(self) -> None:
        try:
            self._proc = await self._spawn()
        except Exception as exc:  # noqa: BLE001 -- the survey records without it
            logger.warning("survey: the live map could not start (%s); recording without it", exc)
            return
        self._reader = asyncio.ensure_future(self._read())

    @property
    def running(self) -> bool:
        """It started (its reader is going)."""
        return self._proc is not None and self._reader is not None

    async def _read(self) -> None:
        proc = self._proc
        warned = 0
        too_long = 0
        while True:
            try:
                raw = await proc.stdout.readline()
            except ValueError as exc:
                # A line over the stream's limit. asyncio has already dropped
                # it, so the next readline() starts afresh (a remainder that
                # follows fails json.loads below and is skipped). Before
                # 2026-12-15 this ended the reader and every later line.
                too_long += 1
                if too_long <= 3:
                    logger.warning("survey map: a line longer than the reader's limit was skipped (%s)", exc)
                continue
            if not raw:
                break
            try:
                obj = json.loads(raw)
            except ValueError:
                continue
            if not isinstance(obj, dict):
                continue
            try:
                if "map" in obj:
                    self._on_map(obj["map"])
                elif "stats" in obj:
                    self._on_stats(obj["stats"])
                elif "error" in obj and warned < 10:
                    warned += 1
                    logger.warning("survey map: %s", obj["error"])
            except Exception:  # noqa: BLE001 -- one bad line must not end the reader
                logger.exception("survey map: a line could not be used")
        if proc.returncode not in (None, 0):
            logger.warning("survey map child exited with %s", proc.returncode)

    async def close(self) -> None:
        proc, self._proc = self._proc, None
        if proc is None:
            return
        try:
            if proc.stdin is not None:
                proc.stdin.close()
            try:
                await asyncio.wait_for(proc.wait(), MAP_CHILD_CLOSE_S)
            except asyncio.TimeoutError:
                proc.terminate()
                try:
                    await asyncio.wait_for(proc.wait(), MAP_CHILD_CLOSE_S)
                except asyncio.TimeoutError:
                    proc.kill()
        except (ProcessLookupError, OSError):
            pass
        if self._reader is not None:
            self._reader.cancel()
            self._reader = None


# Where scripts/setup_dds_env.sh writes the robot-link CycloneDDS config, in
# the order scripts/survey/env.sh looks for it.
SURVEY_DDS_FILES = ("~/.config/roverhub/cyclonedds.xml", "/etc/roverhub/cyclonedds.xml")


def survey_dds_uri(files: tuple = SURVEY_DDS_FILES) -> Optional[str]:
    """CYCLONEDDS_URI for the survey's processes, exactly as env.sh picks it:
    the first readable robot-link config, or None (default discovery)."""
    for f in files:
        path = os.path.expanduser(f)
        if os.access(path, os.R_OK):
            return f"file://{path}"
    return None


def spawn_map_child(python: str) -> Callable[[], Awaitable[Any]]:
    """survey_map.py under `python` (SURVEY_PYTHON: one that can import rclpy
    and numpy, scripts/ros2_python.sh on a device). The child runs on the
    survey's own DDS settings, which are scripts/survey/env.sh's: the
    robot-link config file when one exists (survey_dds_uri), else Cyclone's
    default discovery. Until 2026-11-19 both dropped the file; on rover-jetson
    that day the default found nothing and every survey failed to start."""
    here = os.path.dirname(os.path.abspath(__file__))

    async def spawn():
        env = dict(os.environ)
        env.pop("CYCLONEDDS_URI", None)
        uri = survey_dds_uri()
        if uri is not None:
            env["CYCLONEDDS_URI"] = uri
        return await asyncio.create_subprocess_exec(
            python, os.path.join(here, "survey_map.py"),
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, cwd=here, env=env,
            limit=MAP_CHILD_LINE_LIMIT,
        )

    return spawn


def rebuild_map_env(domain_id: int, base: Optional[Dict[str, str]] = None) -> Dict[str, str]:
    """The environment of the rebuild's preview child: the rebuild's own ROS
    domain, this host only, no robot-link DDS config -- survey_pipeline.
    rebuild.ros_env's rule. Miss any one and it hears nothing, silently."""
    env = dict(os.environ if base is None else base)
    env.pop("CYCLONEDDS_URI", None)
    env["ROS_DOMAIN_ID"] = str(int(domain_id))
    env["ROS_LOCALHOST_ONLY"] = "1"
    env["RMW_IMPLEMENTATION"] = REBUILD_RMW
    return env


def _nice_child() -> None:  # pragma: no cover -- runs in the forked child
    try:
        os.nice(REBUILD_PREVIEW_NICE)
    except OSError:
        pass


def spawn_rebuild_map_child(python: str) -> Callable[[int], Callable[[], Awaitable[Any]]]:
    """survey_map.py --rebuild under `python`, in the rebuild's ROS domain
    (rebuild_map_env) and niced by REBUILD_PREVIEW_NICE; the factory takes
    the domain id, which the pipeline's config holds."""
    here = os.path.dirname(os.path.abspath(__file__))

    def for_domain(domain_id: int) -> Callable[[], Awaitable[Any]]:
        async def spawn():
            return await asyncio.create_subprocess_exec(
                python, os.path.join(here, "survey_map.py"), "--rebuild",
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, cwd=here,
                env=rebuild_map_env(domain_id), limit=MAP_CHILD_LINE_LIMIT,
                preexec_fn=_nice_child if hasattr(os, "nice") else None,
            )
        return spawn

    return for_domain


class RebuildPreview:
    """The rebuild's watch (survey_pipeline.rebuild.RebuildWatch, duck-typed:
    the bridge imports survey_pipeline only lazily). Owns the preview child
    for each attempt and keeps SurveyStatus.rebuild: the attempts so far, the
    running one's live pose count against the scans played, each finished
    one's exact numbers, and which map was used.

    The live estimate is anchored at the first pose the child hears, not at
    the player's spawn: the player's and the child's start-ups would
    otherwise count against the pass. From there, the poses heard since are
    compared with the scans played since (less REBUILD_LAG_ALLOWANCE_S for
    FAST-LIO2's own lag), judged after REBUILD_JUDGE_AFTER_S of the recording
    and only on a count heard in the last REBUILD_STATS_STALE_S. No pose heard
    yet (a child that hears nothing, the preview off) shows no numbers and no
    verdict -- never "0 of n, falling behind"."""

    def __init__(self, controller: "SurveyController",
                 spawner: Optional[Callable[[int], Callable[[], Awaitable[Any]]]],
                 domain_id: Optional[int]) -> None:
        self._c = controller
        self._spawner = spawner
        self._domain_id = domain_id
        self._child: Optional[MapChild] = None
        self._attempt: Optional[int] = None
        self.scans = 0
        self.bag_s = 0.0
        self.kept_up_ratio = 0.99
        self.attempts: List[Dict[str, Any]] = []
        self.used: Optional[str] = None
        self._played_s = 0.0
        self._poses = 0
        self._stats_at: Optional[float] = None
        # (poses, seconds played) when the first pose was heard.
        self._anchor: Optional[tuple] = None
        # Set when a new survey took over the run this preview belongs to
        # (0.0.60): whatever the dying run still hears is not shown.
        self.orphaned = False

    # -- RebuildWatch --
    async def attempt_started(self, info: dict) -> bool:
        await self._close_child()
        self.scans = max(0, int(info.get("scans") or 0))
        self.bag_s = max(0.0, float(info.get("bag_seconds") or 0.0))
        self.kept_up_ratio = float(info.get("kept_up_ratio") or self.kept_up_ratio)
        self._attempt = int(info["attempt"])
        self._played_s, self._poses, self._stats_at, self._anchor = 0.0, 0, None, None
        self.attempts = [a for a in self.attempts if a["attempt"] != self._attempt]
        self.attempts.append({"attempt": self._attempt, "rate": float(info.get("rate") or 1.0),
                              "poses": 0, "scans": 0, "running": True, "kept_up": None})
        watching = False
        domain = info.get("domain_id", self._domain_id)
        if info.get("preview", True) and self._spawner is not None and domain is not None:
            child = MapChild(self._spawner(int(domain)), self._on_map, self._on_stats)
            await child.start()
            if child.running:
                self._child, watching = child, True
        self._show()
        return watching

    async def attempt_progress(self, attempt: int, played_s: float) -> None:
        if attempt != self._attempt:
            return
        self._played_s = max(0.0, float(played_s))
        self._refresh_running()
        self._show()

    async def attempt_ended(self, attempt: int) -> None:
        await self._close_child()

    async def attempt_counts(self, attempt: int):
        """(poses, scans played) once the live count is judged (fresh, and
        REBUILD_JUDGE_AFTER_S in); None before. The rebuild may stop a first
        pass early on it (survey_pipeline.rebuild.EarlyStop)."""
        if attempt != self._attempt:
            return None
        self._refresh_running()
        running = next((a for a in self.attempts if a["running"] and a["attempt"] == attempt), None)
        if running is None or running["kept_up"] is None:
            return None
        return running["poses"], running["scans"]

    async def attempt_finished(self, record: dict) -> None:
        number = int(record.get("attempt") or 0)
        self._attempt = None if number == self._attempt else self._attempt
        self.attempts = [a for a in self.attempts if a["attempt"] != number]
        self.attempts.append(self._finished(record))
        self.attempts.sort(key=lambda a: a["attempt"])
        self._show()

    async def finished(self, record: dict) -> None:
        await self._close_child()
        self._attempt = None
        if record.get("scans") is not None:
            self.scans = max(0, int(record.get("scans") or 0))
        if record.get("bag_seconds") is not None:
            self.bag_s = max(0.0, float(record.get("bag_seconds") or 0.0))
        if record.get("kept_up_ratio") is not None:
            self.kept_up_ratio = float(record["kept_up_ratio"])
        recorded = [self._finished(a) for a in record.get("attempts") or [] if a.get("attempt")]
        if recorded:
            self.attempts = sorted(recorded, key=lambda a: a["attempt"])
        used = record.get("used")
        self.used = used if used in ("rebuild", "live") else None
        self._show()

    async def close(self) -> None:
        await self._close_child()

    # -- the child --
    def _on_map(self, body: dict) -> None:
        if self._attempt is None or self.orphaned:
            return
        self._c._publish_rebuild_map(body, self._attempt)

    def _on_stats(self, stats: dict) -> None:
        count = stats.get("odometry_count")
        if self._attempt is None or not isinstance(count, int) or count <= 0:
            return
        if self._anchor is None:
            self._anchor = (count, self._played_s)
        self._poses = count
        self._stats_at = self._c._clock()
        self._refresh_running()
        self._show()

    async def _close_child(self) -> None:
        child, self._child = self._child, None
        if child is not None:
            await child.close()

    # -- the numbers --
    @staticmethod
    def _finished(record: dict) -> Dict[str, Any]:
        problem = record.get("problem")
        return {"attempt": int(record["attempt"]), "rate": float(record.get("rate") or 1.0),
                "poses": max(0, int(record.get("poses") or 0)), "scans": max(0, int(record.get("scans") or 0)),
                "running": False, "kept_up": bool(record.get("kept_up")),
                "problem": str(problem)[:300] if problem else None}

    def _refresh_running(self) -> None:
        running = next((a for a in self.attempts if a["running"] and a["attempt"] == self._attempt), None)
        if running is None:
            return
        if self._anchor is None or self._stats_at is None or self.bag_s <= 0 or self.scans <= 0:
            # No pose heard (the preview off, not started, or hearing nothing):
            # no numbers, never "0 of n".
            running.update(poses=0, scans=0, kept_up=None)
            return
        poses0, played0 = self._anchor
        scan_hz = self.scans / self.bag_s
        allowance_s = REBUILD_LAG_ALLOWANCE_S * running["rate"]
        since_s = min(self._played_s, self.bag_s) - played0
        expected = int(max(0.0, since_s - allowance_s) * scan_hz)
        fresh = self._c._clock() - self._stats_at <= REBUILD_STATS_STALE_S
        judged = since_s >= REBUILD_JUDGE_AFTER_S and expected > 0 and fresh
        running.update(poses=self._poses, scans=min(self.scans, poses0 + expected),
                       kept_up=(self._poses - poses0 >= self.kept_up_ratio * expected) if judged else None)

    def status_value(self, schema):
        """SurveyStatus.rebuild, or None before anything is known."""
        if not self.attempts and self.used is None:
            return None
        return schema.SurveyRebuild(scans=self.scans, bag_s=round(self.bag_s, 1),
                                    kept_up_ratio=self.kept_up_ratio,
                                    attempts=[schema.SurveyRebuildAttempt(**a) for a in self.attempts],
                                    used=self.used)

    def _show(self) -> None:
        if not self.orphaned:
            self._c._show_rebuild(self)


def _accepts(fn, name: str) -> bool:
    """Does `fn` take keyword `name` (or **kwargs)? Tests' stand-in pipelines
    may not."""
    try:
        params = inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False
    return name in params or any(p.kind is inspect.Parameter.VAR_KEYWORD for p in params.values())


# ---- the controller -------------------------------------------------------------------

class SurveyController:
    def __init__(
        self,
        schema,
        robot_id: str,
        site_id: str,
        runner,
        nav_pause: NavPause,
        survey_root: Path,
        state_file: Path,
        publish_status: Callable[[Any], None],
        publish_map: Callable[[Any], None],
        map_spawner: Optional[Callable[[], Awaitable[Any]]] = None,
        pipeline=None,
        lidar_processes: Callable[[], List[str]] = running_process_names,
        disk_free_gb: Optional[Callable[[Path], float]] = None,
        max_duration_s: float = 3600.0,
        min_free_gb: float = 2.0,
        yield_timeout_s: float = 45.0,
        poll_s: float = 0.5,
        clock: Callable[[], float] = time.monotonic,
        detection_pause: Optional[NavPause] = None,
        recording_fetcher=None,
        rebuild_map_spawner: Optional[Callable[[int], Callable[[], Awaitable[Any]]]] = None,
        nav_link=None,
        nav_map: Optional[Callable[[], Optional[dict]]] = None,
        lidar_mount: Optional[Callable[[], Any]] = None,
        queue=None,
        on_interrupted_run: Optional[Callable[[str], None]] = None,
        takeover_wait_s: float = TAKEOVER_WAIT_S,
    ) -> None:
        self._schema = schema
        self.robot_id = robot_id
        self.site_id = site_id
        self._runner = runner
        self._pause = nav_pause
        # The hold perception reads (module doc: AI DETECTION IS OFF ...).
        self._detection_pause = detection_pause
        self._detection_held = False
        # The server's copy of a recording this robot no longer has
        # (recording_upload.RecordingFetcher): REPROCESS_SURVEY fetches it
        # back. None: such a survey is refused REJECTED_SURVEY_NO_RECORDING.
        self._recording_fetcher = recording_fetcher
        self._root = Path(survey_root)
        self._state_file = Path(state_file)
        self._publish_status = publish_status
        self._publish_map = publish_map
        self._map_spawner = map_spawner
        # The rebuild's preview child, per ROS domain (0.0.53; RebuildPreview).
        self._rebuild_map_spawner = rebuild_map_spawner
        self._pipeline = pipeline
        self._lidar_processes = lidar_processes
        self._disk_free_gb = disk_free_gb or _disk_free_gb
        self._max_duration_s = max_duration_s
        self._min_free_gb = min_free_gb
        self._yield_timeout_s = yield_timeout_s
        self._poll_s = poll_s
        self._clock = clock
        self._status = schema.SurveyStatus(robot_id=robot_id, site_id=site_id, state="idle",
                                           updated_at=utc_now().isoformat())
        self._params = None
        self._stamp: Optional[str] = None
        self._started_mono: Optional[float] = None
        self._health_at: Optional[float] = None
        self._health_warned = False
        self._task: Optional[asyncio.Task] = None
        self._map_child: Optional[MapChild] = None
        self._map_seq = 0
        self._stop_requested: Optional[bool] = None  # None, or save?
        self._stop_later = False  # with save: leave it queued (0.0.60)?
        # Called with the survey id once a survey is recording: the robot is
        # about to be driven with nothing localising it, so main clears the
        # saved position (pose_memory.invalidate). Never allowed to fail it.
        self.on_recording: Optional[Callable[[str], None]] = None
        # Adding a survey to a map floor (0.0.57, ADDING TO A MAP FLOOR in the
        # module doc). main sets these once the nav link, the sender and the
        # lidar calibration exist: `nav_link` locates the robot (NavLink.find),
        # `nav_map()` says what it runs -- {"map_id", "floor_index",
        # "floor_hashes": {str(floor): content hash}} -- and `lidar_mount()` is
        # the lidar's (x m, y m, yaw rad) in base_link, or None.
        self.nav_link = nav_link
        self.nav_map = nav_map
        self.lidar_mount = lidar_mount
        self._seed: Optional[dict] = None          # the located seed, for survey.json
        self._seed_mount: Optional[dict] = None    # the lidar mount that converted it, for survey.json
        self._merge_starting = False               # from the locate until the recorder runs
        self._refusal: Optional[tuple] = None       # a pipeline refusal of this run: (code, sentence)
        self._lock = asyncio.Lock()
        # The post-survey processing running now (Skip for now applies to it),
        # and where its search is: "before", "searching" or "finished".
        self._processing_dir: Optional[Path] = None
        self._moving_phase = "before"
        # 0.0.53: does this device's shared/ know the rebuild's fields?
        fields = getattr(schema.SurveyStatus, "model_fields", {})
        self._rebuild_fields = "rebuild" in fields and hasattr(schema, "SurveyRebuild")
        self._side_field = "stage_side" in fields
        # The processing queue (0.0.60): survey_queue.QueueStore, or None (no
        # queue: Stop & save "later" processes at once, and nothing is taken
        # over). Called only from the event loop's thread -- it is not locked.
        self._queue = queue
        # Told the survey id of a run a restart interrupted and put back in
        # line (the queue runner pauses auto on it, spec 6.4). Never allowed
        # to fail recover().
        self._on_interrupted_run = on_interrupted_run
        self._takeover_wait_s = takeover_wait_s
        # What started the processing that runs now (or ran last):
        # "after_stop", "queue", "reprocess" or "find_moving". Only the first
        # two can be taken over by a new survey.
        self._run_kind: Optional[str] = None
        self._queue_fields = "queued" in fields and "from_queue" in fields
        # 0.0.62: the disk's free space and reserve on every status, and why a
        # survey stopped itself.
        self._disk_fields = {"disk_free_gb", "disk_reserve_gb", "stopped_for"} <= set(fields)
        self._stopped_for: Optional[str] = None
        # The processing run that is current: _process's token, its rebuild
        # preview. A run a takeover cancelled is no longer current, and while
        # it unwinds nothing it does may touch the controller's state.
        self._run_token: Optional[object] = None
        self._run_preview: Optional[RebuildPreview] = None
        # A taken-over run that did not stop within the takeover's bound (or
        # whose start() was itself cancelled mid-wait): this task waits for it
        # and its rebuild to be gone, holding the status at `processing`
        # ("stopping") until then, so the controller never looks free while
        # anything of it runs.
        self._unwinding: Optional[asyncio.Task] = None

    # -- what others read --
    @property
    def status(self):
        return self._status

    @property
    def state(self) -> str:
        return self._status.state

    @property
    def lidar_held(self) -> bool:
        """The survey has the lidar: NAV_GOTO, START_MISSION, RESET_POSITION
        and RESUME are refused (safety_manager)."""
        return self._status.state in LIDAR_HELD_STATES

    @property
    def busy(self) -> bool:
        return self._status.state in BUSY_STATES or self.unwinding

    @property
    def idle(self) -> bool:
        """Nothing started, recorded, saved or processed now, and nothing
        of a taken-over run still stopping: the queue runner may start a
        queued recording."""
        return not self.busy

    def takeover_allowed(self) -> bool:
        """Would a START_SURVEY now take over the processing run (spec
        3.2)? Only a run after Stop & save or from the queue, while it
        processes or uploads, and only with a queue to put it back in."""
        return (self._queue is not None and self._status.state in ("processing", "uploading")
                and self._run_kind in TAKEOVER_RUN_KINDS and not self.unwinding
                # A survey added to a map (0.0.57) is never put back in the queue,
                # which would process it later as a plain new map.
                and not getattr(self._params, "merge", False))

    @property
    def unwinding(self) -> bool:
        """A taken-over run is still stopping (its status stays busy)."""
        return self._unwinding is not None and not self._unwinding.done()

    @property
    def drive_blocked(self) -> bool:
        """A merge start is locating the robot or starting the recorder: DRIVE
        is refused (safety_manager.survey_drive_source) until the recorder
        runs, so the located pose is where the recording starts."""
        return self._merge_starting

    @property
    def survey_root(self) -> Path:
        """<SURVEY_ROOT>: where every survey's folder is (recordings.py scans it)."""
        return self._root

    def active_survey_id(self) -> Optional[str]:
        """The survey being started, recorded, saved or processed (FIND_MOVING
        and REPROCESS_SURVEY included), else None: its recording may not be
        deleted, and the registration lists it as `processing`."""
        return self._status.survey_id if self.busy else None

    def survey_dir(self, survey_id: str) -> Path:
        """<SURVEY_ROOT>/<survey id> -- survey_pipeline.config.survey_dir_for's rule."""
        if not plain_survey_id(survey_id):
            raise SurveyRejected("REJECTED_INVALID_PARAMS",
                                 f"survey_id {survey_id!r} is not a plain name (letters, digits, '_', '.', '-')")
        return self._root / survey_id

    # -- status --
    def _set(self, **changes) -> None:
        if self._started_mono is not None and self._status.state in ("starting", "recording"):
            changes.setdefault("elapsed_s", max(0.0, self._clock() - self._started_mono))
        changes["updated_at"] = utc_now().isoformat()
        self._status = self._status.model_copy(update=changes)
        self._publish()

    def _hold_detection(self, release: bool = False) -> None:
        """Keep the detection hold in step with the state: there in every
        DETECTION_HELD_STATES state, gone otherwise; `release` removes it
        whatever this controller believes (a restart, a failed shutdown).
        Written once per survey, not per status. Never raises: detection is
        not worth a survey."""
        hold = self._detection_pause
        if hold is None:
            return
        want = self._status.state in DETECTION_HELD_STATES and not release
        if want == self._detection_held and not release:
            return
        self._detection_held = want
        try:
            if want:
                hold.engage(self._status.survey_id or "")
                logger.info("survey: AI detection is held off until the survey is done (%s)", hold.path)
            else:
                hold.release()
        except OSError:
            logger.exception("survey: could not %s the AI detection hold %s -- detection %s",
                             "write" if want else "remove", hold.path,
                             "keeps running beside the survey" if want else "may stay off: remove the file")

    def _publish(self) -> None:
        # Every state change is published, however the status was set: the
        # one place that sees them all.
        self._hold_detection()
        try:
            flags = self._acceptance_fields()
            if flags:
                self._status = self._status.model_copy(update=flags)
            status = self._schema.SurveyStatus.model_validate(self._status.model_dump())
            self._publish_status(status)
        except Exception:  # noqa: BLE001 -- a status must never break the survey
            logger.exception("survey: publishing the status failed")

    def _acceptance_fields(self) -> Dict[str, Any]:
        """What the bridge will accept now, for the console (0.0.60, I2):
        `can_take_over` -- would a START_SURVEY take over this run
        (takeover_allowed; False outside processing/uploading) -- and
        `merge` -- the survey being started, recorded or saved is added to a
        map, so its Stop & save processes now, never later. Gated on state,
        because _params outlives the run. Nothing on a shared/ without them."""
        fields = getattr(self._schema.SurveyStatus, "model_fields", {})
        out: Dict[str, Any] = {}
        if "can_take_over" in fields:
            out["can_take_over"] = bool(self.takeover_allowed())
        if "merge" in fields:
            out["merge"] = (self._status.state in ("starting", "recording", "saving")
                            and bool(getattr(self._params, "merge", False)))
        return out

    def publish_current(self) -> None:
        """survey/status as it stands (at start, and on every broker connect)."""
        self._publish()

    # -- the active-survey record (restart cleanup) --
    def _remember(self) -> None:
        params = self._params
        record = {
            "survey_id": params.survey_id, "name": params.name, "stamp": self._stamp,
            "survey_dir": str(self._root / params.survey_id),
            "state": self._status.state, "cameras": params.cameras,
            "started_at": self._status.started_at,
            # 0.0.60: a restart re-queues an interrupted run only when it was
            # one the queue owns (after Stop & save, or the queue's own).
            "run_kind": self._run_kind if self._status.state in ("processing", "uploading") else None,
        }
        try:
            _atomic_write(self._state_file, json.dumps(record))
        except OSError:
            logger.exception("survey: could not write %s", self._state_file)

    def _forget(self) -> None:
        try:
            self._state_file.unlink()
        except FileNotFoundError:
            pass
        except OSError:
            logger.exception("survey: could not remove %s", self._state_file)

    async def recover(self) -> None:
        """At bridge start, before any command: a survey the previous bridge
        left is ended -- recorders stopped, recording kept, pause removed,
        `failed` published. With none, the idle status is published once.

        With the processing queue (0.0.60, spec 6.4): a run after Stop & save
        or from the queue that the restart interrupted goes back in line
        instead (`queued`, one more `interrupted` in queue.json), the
        on_interrupted_run hook hears its id, and the status is `idle`. Its
        second interruption fails it. Any other recording the queue still
        calls `processing` (a crash before survey-active.json was written, a
        clean shutdown, which removes it) is treated the same way, so nothing
        holds a recording for ever."""
        try:
            record = json.loads(self._state_file.read_text(encoding="utf-8"))
        except FileNotFoundError:
            record = None
        except (OSError, ValueError):
            logger.exception("survey: %s is unreadable; treating it as an interrupted survey", self._state_file)
            record = {}
        if record is None:
            if self._pause.engaged:
                logger.warning("survey: removing a pause file no survey owns (%s)", self._pause.path)
            self._pause.release()
            self._requeue_orphans(skip=None)
            self._hold_detection(release=True)
            self._publish()
            return
        stamp = record.get("stamp")
        kept = record.get("survey_dir")
        was = record.get("state", "recording")
        sid = record.get("survey_id") if isinstance(record.get("survey_id"), str) else None
        logger.error("survey %s was %s when the bridge stopped; ending it", record.get("survey_id"), was)
        if stamp and was in LIDAR_HELD_STATES:
            try:
                await self._runner.stop(stamp, save=False)
            except Exception:  # noqa: BLE001 -- the pause must still go
                logger.exception("survey: stopping the previous recorders failed")
        if kept and was in ("processing", "uploading"):
            # The map was being rebuilt from the recording, perhaps: its
            # FAST-LIO2, recorder and player are stopped by their own pids and
            # node name (the unit's cgroup usually took them down already).
            stop = getattr(self._pipeline, "stop_rebuild", None)
            if stop is not None:
                try:
                    await stop(Path(kept))
                except Exception:  # noqa: BLE001 -- never stop the bridge starting
                    logger.exception("survey: stopping the previous rebuild failed")
        requeued = None
        if was in ("processing", "uploading") and record.get("run_kind") not in ("reprocess", "find_moving"):
            # A `queued` entry counts too when the record says the queue owned
            # the run: a power cut between the entry being written and the
            # run marking it (or mid-takeover) must not skip the guard.
            requeued = self._interrupt(sid, queued_too=record.get("run_kind") in TAKEOVER_RUN_KINDS)
        self._pause.release()
        self._forget()
        self._requeue_orphans(skip=sid)
        if requeued is not None and requeued.state == "queued":
            logger.warning("survey %s: processing was interrupted by the restart; it is queued again "
                           "(interrupted %d time(s))", sid, requeued.interrupted)
            self._status = self._schema.SurveyStatus(robot_id=self.robot_id, site_id=self.site_id,
                                                     state="idle", updated_at=utc_now().isoformat())
            self._hold_detection(release=True)
            self._publish()
            return
        where = f" -- the recording is kept ({kept})" if kept else ""
        reason = ("the bridge restarted while the map was being processed" if was in ("processing", "uploading")
                  else "the bridge restarted during the survey")
        if requeued is not None:
            reason = f"the bridge restarted while the map was being processed, and {requeued.error}"
        self._status = self._schema.SurveyStatus(
            robot_id=self.robot_id, site_id=self.site_id, state="failed",
            survey_id=record.get("survey_id"), name=record.get("name"),
            started_at=record.get("started_at"), cameras=record.get("cameras") or "off",
            error=reason + where, updated_at=utc_now().isoformat())
        self._hold_detection(release=True)
        self._publish()

    # -- the processing queue (0.0.60) --
    def _queue_call(self, method: str, *args, **kw):
        """QueueStore.<method>(...), never raising: the queue file is
        bookkeeping, and a disk that will not take it must not cost a survey
        or a map. None when there is no queue or the call failed."""
        if self._queue is None:
            return None
        try:
            return getattr(self._queue, method)(*args, **kw)
        except (OSError, ValueError, TypeError):
            # TypeError: a queue file whose fields have the wrong types (a hand
            # edit) -- QueueStore.read refuses those, this is belt and braces.
            logger.exception("survey queue: %s%r failed", method, args)
            return None

    def _queue_params(self, sdir: Path) -> Dict[str, Any]:
        """What a queued recording will be processed with: survey.json's
        fields (QUEUE_PARAM_KEYS), as the survey asked."""
        doc = _read_survey_json(sdir)
        params = {k: doc[k] for k in QUEUE_PARAM_KEYS if k in doc}
        params.setdefault("survey_id", Path(sdir).name)
        return params

    def _interrupt(self, survey_id: Optional[str], queued_too: bool = False):
        """A restart found `survey_id` mid-processing: count it, and put
        it back in line unless that was its second time (then it is
        `failed`). Only for an entry the queue calls `processing`. Returns
        the entry, or None when the queue does not own this run."""
        if self._queue is None or not survey_id or not plain_survey_id(survey_id):
            return None
        entry = self._queue_call("read", survey_id)
        if entry is None or entry.state not in (("processing", "queued") if queued_too else ("processing",)):
            return None
        entry = self._queue_call("interrupted", survey_id)
        if entry is None:
            return None
        if entry.state != "failed":
            self._queue_call("mark", survey_id, "queued")
            entry.state = "queued"
            if self._on_interrupted_run is not None:
                try:
                    self._on_interrupted_run(survey_id)
                except Exception:  # noqa: BLE001 -- never stop the bridge starting
                    logger.exception("survey: the interrupted-run hook failed")
        else:
            logger.error("survey %s: %s; it is marked failed", survey_id, entry.error)
        return entry

    def _requeue_orphans(self, skip: Optional[str]) -> None:
        """Every other recording the queue still calls `processing`: none
        can be, at bridge start, so each was interrupted."""
        if self._queue is None:
            return
        try:
            names = sorted(d.name for d in self._root.iterdir() if d.is_dir())
        except OSError:
            return
        for name in names:
            if name == skip or not plain_survey_id(name):
                continue
            entry = self._queue_call("read", name)
            if entry is not None and entry.state == "processing":
                logger.warning("survey %s: the queue says processing, but nothing is; counting it as "
                               "interrupted", name)
                self._interrupt(name)

    async def _take_over(self, old_id: str) -> None:
        """A new survey takes over the processing of `old_id` (spec 6.4):
        its recording back in line first, then the run cancelled and waited
        for -- the pipeline child (runner.py stops it on the way out) and the
        rebuild's processes (stop_rebuild, then their node name and pids
        gone) -- within the takeover's bound. Past it: REJECTED_SURVEY_BUSY,
        the recording still queued. However this ends, the controller is left
        not busy: on success the start that called it sets the new survey's
        status, otherwise `idle` is published."""
        old_dir = self._root / old_id
        loop = asyncio.get_running_loop()
        deadline = loop.time() + self._takeover_wait_s
        # Nothing awaited before the cancel: the run must not finish (and
        # mark itself processed) between "queued again" and its cancel.
        if self._queue_call("enqueue", old_id, self._queue_params(old_dir)) is None:
            # The recording could not be put back in line (a disk that will
            # not take the file): cutting the run now would lose its place
            # for good. Refused, and the run goes on untouched (M4).
            raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                 f"survey {old_id!r} is being processed and could not be put back in "
                                 "the queue -- its processing goes on; stop it first or try again")
        task, ok = self._task, False
        # The cancelled run is no longer current: its late reports, its
        # preview and its own `finally` leave the controller alone.
        self._run_token = None
        if self._run_preview is not None:
            self._run_preview.orphaned = True
            self._run_preview = None
        try:
            if task is not None and not task.done():
                task.cancel()
                done, _ = await asyncio.wait({task}, timeout=max(0.0, deadline - loop.time()))
                if not done:
                    raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                         f"the processing of survey {old_id!r} did not stop in "
                                         f"{self._takeover_wait_s:g} s -- it is queued again; try again")
            stop = getattr(self._pipeline, "stop_rebuild", None)
            if stop is not None:
                try:
                    await asyncio.wait_for(stop(old_dir), max(0.1, deadline - loop.time()))
                except asyncio.TimeoutError:
                    pass
                except Exception:  # noqa: BLE001 -- the check below decides
                    logger.exception("survey: stopping the rebuild of %s failed", old_id)
            look = getattr(self._pipeline, "rebuild_running", None)
            while look is not None and await look(old_dir):
                if loop.time() >= deadline:
                    raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                         f"the processing of survey {old_id!r} did not stop: its rebuild "
                                         f"still runs after {self._takeover_wait_s:g} s -- it is queued "
                                         "again; try again")
                await asyncio.sleep(self._poll_s)
            ok = True
        finally:
            self._processing_dir = None
            self._task = None
            self._run_kind = None
            if not ok:
                # Refused, or start() itself was cancelled mid-wait: the old
                # run (or its rebuild) may still be alive. Never look free
                # while it is: the status stays `processing`, saying it is
                # stopping, until _finish_unwinding sees it all gone.
                self._set(state="processing", stage="Stopping the processing for a new survey",
                          progress=None)
                self._unwinding = asyncio.ensure_future(self._finish_unwinding(task, old_dir))
        logger.info("survey %s: processing stopped and queued again, for a new survey", old_id)

    async def _finish_unwinding(self, task: Optional[asyncio.Task], old_dir: Path) -> None:
        """After a takeover that could not wait it out: wait for the
        cancelled run, stop its rebuild again, and wait for the rebuild's
        processes to be gone; then publish `idle` (the recording is already
        queued). Never raises."""
        me = asyncio.current_task()
        try:
            if task is not None and not task.done():
                await asyncio.wait({task})
            stop = getattr(self._pipeline, "stop_rebuild", None)
            if stop is not None:
                try:
                    await stop(old_dir)
                except Exception:  # noqa: BLE001
                    logger.exception("survey: stopping the rebuild of %s failed", old_dir.name)
            look = getattr(self._pipeline, "rebuild_running", None)
            while look is not None:
                try:
                    if not await look(old_dir):
                        break
                except Exception:  # noqa: BLE001 -- a broken probe must not hold the robot for ever
                    logger.exception("survey: looking for the rebuild of %s failed", old_dir.name)
                    break
                await asyncio.sleep(self._poll_s)
        finally:
            if self._unwinding is me or self._unwinding is None:
                self._unwinding = None
                self._forget()
                self._status = self._schema.SurveyStatus(robot_id=self.robot_id, site_id=self.site_id,
                                                         state="idle", updated_at=utc_now().isoformat())
                self._publish()
                logger.info("survey %s: the taken-over processing has stopped", old_dir.name)

    async def process_queued(self, survey_id: str) -> None:
        """Process a queued recording (the queue runner, or Process now):
        the processing after Stop & save, with the params kept in its queue
        entry (survey.json's where the entry has none). Returns once the run
        has started; survey/status follows it with `from_queue` set, and the
        entry ends `processed` (with the map) or `failed` (with why). A new
        survey may take it over. Refused (SurveyRejected) while anything is
        busy, without the pipeline, or when the recording is gone."""
        async with self._lock:
            if self.busy:
                raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                     f"survey {self._status.survey_id!r} is {self.state} -- try again "
                                     "when it is done")
            if self._pipeline is None:
                raise SurveyRejected("REJECTED_PIPELINE_UNAVAILABLE",
                                     "the post-survey pipeline is not installed on this robot")
            sdir = self.survey_dir(survey_id)
            if not await asyncio.to_thread(has_recording, sdir):
                raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING",
                                     f"the recording of survey {survey_id!r} is no longer on the robot, "
                                     "so it cannot be processed")
            doc = await asyncio.to_thread(_read_survey_json, sdir)
            if doc.get("merge"):
                # The queue keeps only QUEUE_PARAM_KEYS, so a merge processed
                # from it would replace the floor. Failed, so it is not tried again.
                why = ("this survey was added to a map, so it is not processed from the queue -- "
                       "use Process again on it")
                self._queue_call("mark", survey_id, "failed", error=why)
                raise SurveyRejected("REJECTED_SURVEY_MERGE_NOT_QUEUED", why)
            entry = self._queue_call("read", survey_id)
            run = self._queued_params(survey_id, doc, getattr(entry, "params", None) or {}, sdir)
            self._params = run
            self._stamp = doc.get("stamp") if isinstance(doc.get("stamp"), str) else None
            self._stop_requested = None
            self._started_mono = None
            self._run_kind = "queue"
            started_at = doc.get("started_at") if isinstance(doc.get("started_at"), str) else None
            extra = {"from_queue": True} if self._queue_fields else {}
            self._status = self._schema.SurveyStatus(
                robot_id=self.robot_id, site_id=self.site_id, state="processing",
                survey_id=run.survey_id, name=run.name, cameras=run.cameras, started_at=started_at,
                stage="Preparing the map", progress=0.0, updated_at=utc_now().isoformat(), **extra)
            # The entry says processing before survey-active.json names this
            # run, so a power cut anywhere from here on counts (spec 6.4).
            self._queue_call("mark", survey_id, "processing")
            self._remember()
            self._publish()
            logger.info("survey %s: processing from the queue", survey_id)
            self._task = asyncio.ensure_future(self._process(sdir, run))

    def _queued_params(self, survey_id: str, doc: dict, kept: dict, sdir: Path):
        """The StartSurveyParams a queued run hands the pipeline: survey.json's
        fields, then the queue entry's over them, only those this shared/
        knows. REJECTED_INVALID_PARAMS if they will not make params."""
        fields = self._schema.StartSurveyParams.model_fields
        merged = {**{k: doc[k] for k in QUEUE_PARAM_KEYS if k in doc}, **(kept or {})}
        values = {k: v for k, v in merged.items() if k in fields and v is not None}
        values["survey_id"] = survey_id
        name = values.get("name")
        values["name"] = (name if isinstance(name, str) and name.strip() else sdir.name)[:80]
        try:
            return self._schema.StartSurveyParams(**values)
        except Exception as exc:  # noqa: BLE001 -- pydantic's ValidationError
            raise SurveyRejected("REJECTED_INVALID_PARAMS",
                                 f"the queued params of survey {survey_id!r} are not valid: {exc}") from None

    # -- START_SURVEY --
    async def start(self, params, by: Optional[str] = None) -> Optional[dict]:
        """Checks, then the start runs in the background; returns once it is
        under way: None, or {"took_over": "<survey id>"} when it took over a
        processing run (0.0.60, spec 3.2 and 6.4) -- that recording is queued
        again and its run fully stopped before this survey takes the lidar.
        The new survey's own checks come first, so a refused start costs the
        processing run nothing."""
        async with self._lock:
            took_over = None
            if self.busy:
                if params.survey_id == self._status.survey_id and self.state in ("starting", "recording"):
                    return None  # the same start again: it is already under way
                if self.unwinding:
                    raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                         f"the processing of survey {self._status.survey_id!r} is still "
                                         "stopping -- try again in a moment")
                if not self.takeover_allowed():
                    raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                         f"survey {self._status.survey_id!r} is {self.state} -- stop it first")
                took_over = self._status.survey_id
            sdir = self.survey_dir(params.survey_id)
            if sdir.exists():
                raise SurveyRejected("REJECTED_SURVEY_EXISTS",
                                     f"survey {params.survey_id!r} was already recorded on this robot")
            try:
                free = self._disk_free_gb(self._root)
            except OSError:
                free = None
            if free is not None and free < self._min_free_gb:
                raise SurveyRejected("REJECTED_DISK_FULL",
                                     f"only {free:.1f} GB free on the robot's computer; a survey needs "
                                     f"{self._min_free_gb:g} GB")
            merge = bool(getattr(params, "merge", False))
            if merge:
                self._check_merge_start(params)
            if took_over is not None:
                logger.info("survey %s: taking over the processing of %s for %s", params.survey_id,
                            took_over, by or "unknown")
                await self._take_over(took_over)
            self._merge_starting = merge
            self._seed = None
            self._seed_mount = None
            self._params = params
            self._run_kind = None
            self._stop_later = False
            self._stopped_for = None
            self._stamp = time.strftime("%Y%m%d_%H%M") + "_" + safe_name(params.survey_id)[:24]
            self._stop_requested = None
            self._started_mono = None
            self._health_at = None
            self._map_seq = 0
            self._status = self._schema.SurveyStatus(
                robot_id=self.robot_id, site_id=self.site_id, state="starting",
                survey_id=params.survey_id, name=params.name, cameras=params.cameras,
                stage=MERGE_LOCATE_STAGE if merge else "Taking the lidar from navigation",
                updated_at=utc_now().isoformat())
            self._remember()
            self._publish()
            logger.info("survey %s (%s) starting for %s, cameras %s", params.survey_id, params.name,
                        by or "unknown", params.cameras)
            self._task = asyncio.ensure_future(self._start_flow())
            return {"took_over": took_over} if took_over is not None else None

    def _check_merge_start(self, params) -> None:
        """A merge start's refusals before anything starts (spec section 2): the
        robot must run this floor of this map, at the console's version of it
        (REJECTED_MERGE_MAP_MISMATCH), and must be able to locate itself and
        say where its lidar is (REJECTED_MERGE_NOT_PLACED). A hash missing on
        the robot's side refuses too: the seed is only meaningful on the very
        floor the console fits against."""
        try:
            facts = self.nav_map() if self.nav_map is not None else None
        except Exception:  # noqa: BLE001 -- unknown is not a match
            logger.exception("survey: reading the map this robot runs failed")
            facts = None
        facts = facts or {}
        have, floor = facts.get("map_id"), facts.get("floor_index")
        if have != params.map_id:
            raise SurveyRejected(MERGE_MAP_MISMATCH,
                                 (f"this robot runs map {have!r}, not {params.map_id!r}" if have
                                  else f"this robot runs no map, not {params.map_id!r}")
                                 + " -- use \"Use this map\" first, then add the survey")
        if floor != params.floor_index:   # None (not known) fails closed
            raise SurveyRejected(MERGE_MAP_MISMATCH,
                                 (f"the robot is on floor {floor} of map {params.map_id!r}, not floor "
                                  f"{params.floor_index} -- change floor first") if floor is not None else
                                 (f"which floor of map {params.map_id!r} the robot runs is not known -- "
                                  "change floor (or use the map) again, then add the survey"))
        held = (facts.get("floor_hashes") or {}).get(str(params.floor_index))
        if not held:
            raise SurveyRejected(MERGE_MAP_MISMATCH,
                                 f"the robot's copy of floor {params.floor_index} of map {params.map_id!r} "
                                 "could not be checked (it has no map hash) -- send the map to the robot again")
        if held != params.map_hash:
            raise SurveyRejected(MERGE_MAP_MISMATCH,
                                 f"the robot has version {held[:8]} of floor {params.floor_index} of map "
                                 f"{params.map_id!r}, the console version {params.map_hash[:8]} -- send the "
                                 "map to the robot again, or reload the map in the console")
        if self.nav_link is None:
            raise SurveyRejected(MERGE_NOT_PLACED, "this robot has no nav stack to place itself with, so "
                                                   "the survey cannot be added to a map")
        if self._mount() is None:
            raise SurveyRejected(MERGE_NOT_PLACED, "where the lidar sits on the robot is not known, so "
                                                   "where the survey starts on the map cannot be worked out")

    def _mount(self):
        """The lidar's (x, y, yaw rad) in base_link, or None."""
        from lidar_mount import mount_or_none

        try:
            return mount_or_none(self.lidar_mount()) if self.lidar_mount is not None else None
        except Exception:  # noqa: BLE001
            logger.exception("survey: reading the lidar mount failed")
            return None

    def _lidar_pose(self, base, mount) -> tuple:
        from lidar_mount import scan_from_base

        return scan_from_base(base, mount)

    async def _locate(self, params) -> dict:
        """Locate the robot on the whole map with the 3-D finder (spec section
        2) and return the located seed: the LIDAR's pose (the new FAST-LIO2
        frame's origin), from the finder's base_link pose. SurveyFailed
        ("REJECTED_MERGE_NOT_PLACED: ...") when it is not placed. The finder
        moves nothing, so there is nothing for an E-Stop to cancel; a
        STOP_SURVEY cancels this task."""
        link = self.nav_link
        last = getattr(link, "last_pose", None)
        hint = (last.x_m, last.y_m, last.yaw_rad) if last is not None else None
        if getattr(link, "localiser_mode", None) == "cloud":
            base, fit, why = await self._locate_with_cloud_localiser(link, hint, params)
        else:
            base, fit, why = await self._locate_with_finder(link, hint, params)
        mount = self._mount()
        if base is None or mount is None:
            logger.warning("survey %s: not placed on map %s floor %d (%s)", params.survey_id, params.map_id,
                           params.floor_index, why if base is None else "no lidar mount")
            raise SurveyFailed(f"{MERGE_NOT_PLACED}: {MERGE_NOT_PLACED_SENTENCE}")
        x, y, yaw = self._lidar_pose(base, mount)
        self._seed_mount = _mount_doc(mount)
        seed = self._schema.MergeSeed(
            source="located", x_m=x, y_m=y, z_m=None, yaw_deg=math.degrees(yaw), map_id=params.map_id,
            floor_index=params.floor_index, map_hash=params.map_hash, stamp=utc_now().isoformat())
        logger.info("survey %s: placed on map %s floor %d, base_link (%.2f, %.2f, %.0f deg), lidar (%.2f, "
                    "%.2f, %.0f deg), fit %s", params.survey_id, params.map_id, params.floor_index,
                    base[0], base[1], math.degrees(base[2]), x, y, math.degrees(yaw), fit)
        return seed.model_dump(mode="json")

    async def _locate_with_finder(self, link, hint, params) -> tuple:
        """Under AMCL: the 3-D finder (NavLink.find) near the hint, then the
        whole map -- the whole map alone with no hint. Only "placed" with the
        whole map not disagreeing stands. (base_link pose or None, fit, why)."""
        try:
            result = await link.find(hint, whole_map=True, floor=params.floor_index)
        except Exception as exc:  # noqa: BLE001 -- NavLinkError, or anything: not placed
            return None, None, f"the locate could not be sent: {exc}"
        if (result is None or getattr(result, "outcome", None) != "placed"
                or getattr(result, "whole_map", None) == "disagrees" or result.pose is None):
            why = ("no answer" if result is None else
                   f"finder {result.outcome} {result.reason or ''}, whole map {result.whole_map}")
            return None, None, why
        return tuple(result.pose), result.fit, None

    async def _locate_with_cloud_localiser(self, link, hint, params) -> tuple:
        """Under the cloud localiser (NAV_LOCALISER=cloud) the finder answers
        "unavailable / cloud_localiser": the node finds the robot itself. So
        the locate is the node's own fresh 3-D locate from a hint -- what Set
        position does there (NavLink.set_initial_pose; the relay's
        CloudPlacer), searching within 3 m of the node's last pose.
        Only a `matched` answer stands, at the pose the node found
        (base_link's). There is no whole-map agreement here: the node's own
        rival-ratio refusal ("ambiguous") stands in for it. The node has no
        whole-map search, so with no last pose the robot is not placed (the
        sentence asks for Set position). Counted as a placement by NavLink
        itself (`placements`), exactly as Set position is; nothing more.
        (base_link pose or None, fit, why)."""
        if hint is None:
            return None, None, "the cloud localiser has no pose to search from (no whole-map search)"
        try:
            placed = await link.set_initial_pose(*hint)
        except Exception as exc:  # noqa: BLE001 -- NavLinkError, or anything: not placed
            return None, None, f"the locate could not be sent: {exc}"
        if placed is None or not getattr(placed, "matched", False):
            why = ("no answer" if placed is None else
                   f"cloud localiser did not match ({placed.reason or 'no reason'})")
            return None, None, why
        return (placed.x_m, placed.y_m, placed.yaw_rad), placed.fit, None

    async def _start_flow(self) -> None:
        params, stamp = self._params, self._stamp
        try:
            if self._merge_starting:
                try:
                    self._seed = await self._locate(params)
                except SurveyFailed as exc:
                    await self._end_start(str(exc), failed=True, started=False)
                    return
                if self._stop_requested is not None:
                    await self._end_start("stopped before recording began", started=False)
                    return
                self._set(stage="Taking the lidar from navigation")
            self._pause.engage(params.survey_id)
            await self._wait_for_lidar()
            if self._stop_requested is not None:
                raise asyncio.CancelledError
            self._set(stage="Starting the lidar and FAST-LIO2")
            sdir = self.survey_dir(params.survey_id)
            sdir.mkdir(parents=True, exist_ok=True)
            await self._runner.start(stamp, params.cameras, sdir)
            self._merge_starting = False
            self._started_mono = self._clock()
            self._set(state="recording", started_at=utc_now().isoformat(), stage=None, elapsed_s=0.0)
            self._remember()
            self._write_metadata()
            if self.on_recording is not None:
                try:
                    self.on_recording(params.survey_id)
                except Exception:  # noqa: BLE001
                    logger.exception("survey: the on-recording hook failed")
            if self._map_spawner is not None:
                self._map_child = MapChild(self._map_spawner, self._on_map, self._on_stats)
                await self._map_child.start()
            logger.info("survey %s recording (%s)", params.survey_id, stamp)
        except asyncio.CancelledError:
            await self._end_start("stopped before recording began",
                                  started=not self._merge_starting or self._pause.engaged)
            return
        except SurveyFailed as exc:
            await self._end_start(str(exc), failed=True)
            return
        except Exception as exc:  # noqa: BLE001 -- reported, never left holding the lidar
            logger.exception("survey start failed")
            # A recorder is stopped only when the start got as far as the pause.
            await self._end_start(f"the survey could not start: {exc}", failed=True,
                                  started=self._pause.engaged)
            return
        if self._stop_requested is not None:
            self._task = asyncio.ensure_future(self._stop_flow(self._stop_requested, self._stop_later))

    async def _wait_for_lidar(self) -> None:
        deadline = self._clock() + self._yield_timeout_s
        while True:
            holders = sorted({n for n in self._lidar_processes() if n in LIDAR_PROCESSES})
            if not holders:
                return
            if self._stop_requested is not None:
                return
            if self._clock() >= deadline:
                raise SurveyFailed(
                    f"the lidar is still in use ({', '.join(holders)}) after {self._yield_timeout_s:g} s: "
                    "the nav stack did not let go of it. If it was started by hand (nav_up.sh), stop it "
                    "with scripts/nav_down.sh; if a survey was started over SSH, stop it with its stop.sh")
            await asyncio.sleep(self._poll_s)

    async def _end_start(self, reason: str, failed: bool = False, started: bool = True) -> None:
        """A start that did not reach recording: stop what it started, give
        the lidar back, and say why. `started` False: nothing was (a merge
        start's locate failed or was stopped), so no recorder is stopped."""
        stamp = self._stamp
        self._merge_starting = False
        child, self._map_child = self._map_child, None
        if child is not None:
            await child.close()
        if started:
            try:
                await self._runner.stop(stamp, save=False)
            except Exception:  # noqa: BLE001
                logger.exception("survey: cleaning up after the start failed")
        self._pause.release()
        self._delete_survey()
        self._forget()
        if failed:
            logger.error("survey %s failed to start: %s", self._params.survey_id, reason)
            self._set(state="failed", stage=None, error=reason)
        else:
            self._set(state="discarded", stage=None)

    # -- STOP_SURVEY --
    async def stop(self, params, by: Optional[str] = None) -> Optional[dict]:
        """Save or discard; returns once the stop is under way. A stop for a
        survey that is not active is a no-op (a late repeat); for another
        survey than the active one it is refused.

        Returns None, or -- when a save with process "later" will be
        processed now instead (0.0.60, I2) -- {"processing": "now", "why":
        <plain words>}, for the ack's result: a survey added to a map is
        never queued, and a bridge without a queue has nowhere to put it."""
        async with self._lock:
            active = self._status.survey_id
            if not self.busy:
                return
            if self.state in ("processing", "uploading") and active == params.survey_id:
                return
            if active != params.survey_id:
                raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                     f"survey {params.survey_id!r} is not the one recording ({active!r})")
            if self.state == "saving" or self._stop_requested is not None:
                return
            logger.info("survey %s: %s requested by %s", active, "save" if params.save else "discard",
                        by or "unknown")
            self._stop_requested = bool(params.save)
            # 0.0.60: Stop & save "later" leaves the recording queued.
            self._stop_later = bool(params.save) and getattr(params, "process", "now") == "later"
            downgraded = None
            if self._stop_later and getattr(self._params, "merge", False):
                downgraded = {"processing": "now",
                              "why": "this survey is added to a map, so it is processed now -- a survey "
                                     "added to a map is never queued"}
            elif self._stop_later and self._queue is None:
                downgraded = {"processing": "now",
                              "why": "this robot has no processing queue, so the survey is processed now"}
            if self.state == "starting":
                # The start flow sees it and ends without recording.
                if self._task is not None and not self._task.done():
                    self._task.cancel()
                return None
            self._task = asyncio.ensure_future(self._stop_flow(bool(params.save), self._stop_later))
            return downgraded

    async def _stop_flow(self, save: bool, later: bool = False) -> None:
        params, stamp = self._params, self._stamp
        recorded = self._clock() - self._started_mono if self._started_mono is not None else 0.0
        stopped = {"stopped_for": self._stopped_for} if self._disk_fields and self._stopped_for else {}
        self._set(state="saving", stage="Saving the map" if save else "Stopping the recording",
                  elapsed_s=max(0.0, recorded), **self._side("robot"), **stopped)
        self._remember()
        child, self._map_child = self._map_child, None
        if child is not None:
            await child.close()
        try:
            problem = await self._runner.stop(stamp, save)
        except Exception as exc:  # noqa: BLE001
            logger.exception("survey: stopping the recorders failed")
            problem = f"stopping the recorders failed: {exc}"
        self._pause.release()
        sdir = self.survey_dir(params.survey_id)
        try:
            self._runner.logs_into(sdir / "logs")
        except Exception:  # noqa: BLE001
            logger.exception("survey: copying the logs failed")
        if not save:
            self._delete_survey()
            self._forget()
            self._set(state="discarded", stage=None)
            logger.info("survey %s discarded", params.survey_id)
            return
        self._write_metadata(stopped=True)
        if problem == NO_LIVE_MAP and self._pipeline is not None and _rebuild_wanted(params):
            # The live map is only the fallback: the rebuild makes its own from
            # the recording, which is whole. Until 2026-12-22 this ended the
            # survey `failed`, and those are the very surveys the rebuild is
            # for (live FAST-LIO2 starved or dead). If the rebuild does not
            # keep up either, the pipeline fails saying the live map is missing.
            logger.warning("survey %s: %s -- carrying on: the map is rebuilt from the recording",
                           params.survey_id, problem)
            problem = None
        if problem is not None:
            self._forget()
            self._set(state="failed", stage=None,
                      error=f"{problem} -- the recording is kept ({sdir})")
            return
        if later and getattr(params, "merge", False):
            # A survey added to a map (0.0.57) is never queued: the queue keeps
            # only QUEUE_PARAM_KEYS, so later it would be processed as a plain
            # new map. It is processed now, as before the queue.
            logger.info("survey %s: added to a map, so processed now rather than later", params.survey_id)
            later = False
        if later and self._queue is not None:
            # Saved, waiting to be processed (spec 6.3): `done` with no map and
            # `queued` set; the queue runner processes it when the robot is idle.
            entry = self._queue_call("enqueue", params.survey_id, self._queue_params(sdir))
            if entry is not None:
                self._forget()
                extra = {"queued": True} if self._queue_fields else {}
                self._set(state="done", stage=None, progress=None, map_id=None, **extra,
                          **self._side(None))
                logger.info("survey %s saved and queued for processing", params.survey_id)
                return
            logger.error("survey %s: the queue could not take it; processing it now", params.survey_id)
        elif later and self._stopped_for == "disk_full":
            # No queue to wait in, and no room to process: saved, kept, and
            # left for Process again once space is freed (0.0.62) -- never
            # processed into a certain failure on a full disk.
            self._forget()
            self._set(state="done", stage=None, progress=None, map_id=None, **self._side(None))
            logger.warning("survey %s: stopped on a nearly full disk and saved; process it again once "
                           "space is freed", params.survey_id)
            return
        elif later:
            logger.warning("survey %s: Stop & save later, but this bridge has no queue; processing now",
                           params.survey_id)
        # A survey added to a map (0.0.57) is never a queue run: entered in the
        # queue, a restart would put it back in line, and the queue would then
        # process it without its merge, as a plain new map of the floor.
        self._run_kind = None if getattr(params, "merge", False) else "after_stop"
        await self._process(sdir, params)

    async def _process(self, sdir: Path, params, rebuild: bool = False, reprocess: bool = False,
                       given: Optional[dict] = None) -> None:
        """The post-survey pipeline on `sdir`, after Stop & save -- or again
        (REPROCESS_SURVEY: `reprocess`, and `rebuild` for a fresh rebuild).
        `given`: what the pipeline is handed instead of `params` (a merge's
        window, seed and merge id, which StartSurveyParams has no room for).
        A refusal from the pipeline (survey_pipeline.common.PipelineRefused,
        raised or as its child's error) ends the run `failed` and is kept in
        `_refusal`, so REPROCESS_SURVEY refuses with it."""
        pipeline = self._pipeline
        if pipeline is None:
            self._forget()
            self._set(state="failed", stage=None,
                      error=f"the map was saved but the post-survey pipeline is not installed on this robot "
                            f"-- the recording and the map are kept ({sdir})")
            return
        # The queue's list stays truthful (0.0.60): a run after Stop & save is
        # entered as it starts, and a queue run marked; REPROCESS_SURVEY and
        # FIND_MOVING leave the queue alone. Before _remember, so a restart
        # that finds this run finds its entry `processing` too.
        queued_run = self._queue is not None and self._run_kind in TAKEOVER_RUN_KINDS
        if queued_run:
            if self._run_kind == "after_stop":
                self._queue_call("enqueue", params.survey_id, self._queue_params(sdir))
            self._queue_call("mark", params.survey_id, "processing")
        self._set(state="processing", stage="Preparing the map", progress=0.0,
                  **self._rebuild_cleared(), **self._side("robot"), **self._merge_fields(None))
        self._remember()
        # A skip belongs to the run it was pressed in: this one searches, and
        # its own skip is removed when it ends (below), so it can never
        # silently skip a hand-run CLI retry or a later run.
        _remove_skip_flag(sdir)
        self._processing_dir, self._moving_phase = sdir, "before"
        token = object()
        self._run_token = token
        watch = {}
        preview = None
        if self._rebuild_fields and _accepts(pipeline.process_survey, "rebuild_watch"):
            preview = RebuildPreview(self, self._rebuild_map_spawner,
                                     getattr(pipeline, "rebuild_domain_id", None))
            watch = {"rebuild_watch": preview}
        self._run_preview = preview
        # The survey's own rebuild switch (StartSurveyParams.rebuild, 0.0.60):
        # passed only when said, to a pipeline that takes it.
        switch = getattr(params, "rebuild", None)
        if switch is not None and _accepts(pipeline.process_survey, "rebuild_enabled"):
            watch["rebuild_enabled"] = bool(switch)
        # Its chosen speed (StartSurveyParams.rebuild_speed, 0.0.63): the same.
        plan = self._rebuild_plan(getattr(params, "rebuild_speed", None))
        if (plan is not None and _accepts(pipeline.process_survey, "rebuild_rate")
                and _accepts(pipeline.process_survey, "rebuild_retry")):
            watch["rebuild_rate"], watch["rebuild_retry"] = plan
        handed = given if given is not None else params
        try:
            if reprocess:
                result = await pipeline.process_survey(sdir, handed, self._reporter(token),
                                                       rebuild=rebuild, reprocess=True, **watch)
            else:
                result = await pipeline.process_survey(sdir, handed, self._reporter(token), **watch)
        except Exception as exc:  # noqa: BLE001
            code, sentence = getattr(exc, "code", None), getattr(exc, "sentence", None)
            if isinstance(code, str) and code.startswith("REJECTED_") and isinstance(sentence, str):
                logger.warning("survey %s: the pipeline refused: %s", params.survey_id, exc)
                self._refusal = (code, sentence)
                error = f"{code}: {sentence}"
            else:
                logger.exception("survey: the post-survey pipeline failed")
                error = f"the post-survey pipeline failed: {exc}"
            result = None
        else:
            error = getattr(result, "error", None)
            refused = REFUSAL_RE.match(error) if isinstance(error, str) else None
            if refused:
                self._refusal = (refused.group(1), refused.group(2))
        finally:
            current = self._run_token is token
            if current:
                self._processing_dir = None
                self._run_preview = None
            _remove_skip_flag(sdir)
            if preview is not None:
                await preview.close()
        if self._run_token is not token:
            # Taken over, and it finished anyway rather than stopping: its
            # recording is queued again and a newer survey owns the status.
            logger.info("survey %s: a taken-over run ended; its result is not used", params.survey_id)
            return
        self._run_token = None
        self._forget()
        # A REPROCESS_SURVEY settles the recording's queue entry (I3), so the
        # list says what is true: a success makes a queued, failed or
        # processed entry `processed` with the new map (the queue does not run
        # it again, and an old failure stops showing); a failure marks only a
        # queued or failed entry failed -- a map made earlier still stands. A
        # recording with no entry (from before the queue) gets none.
        reprocess_state = (getattr(self._queue_call("read", params.survey_id), "state", None)
                           if self._queue is not None and self._run_kind == "reprocess" else None)
        for warning in (getattr(result, "warnings", None) or []):
            logger.warning("survey %s: %s", params.survey_id, warning)
        if error or result is None or not getattr(result, "map_id", None):
            why = error or "the post-survey pipeline made no map"
            if queued_run or reprocess_state in ("queued", "failed"):
                self._queue_call("mark", params.survey_id, "failed", error=str(why)[:QUEUE_ERROR_MAX])
            self._set(state="failed", stage=None, progress=None, error=why,
                      **self._rebuild_cleared(), **self._side(None))
            return
        if queued_run or reprocess_state in ("queued", "failed", "processed"):
            self._queue_call("mark", params.survey_id, "processed", map_id=result.map_id)
        self._set(state="done", stage=None, progress=1.0, map_id=result.map_id,
                  moved_spots=getattr(result, "moved_spots", None),
                  **self._rebuild_cleared(), **self._side(None), **self._merge_fields(result))
        if getattr(result, "merge_id", None):
            logger.info("survey %s done: merge %s on map %s%s", params.survey_id, result.merge_id,
                        result.map_id, f" ({result.merge_note})" if getattr(result, "merge_note", None)
                        else "")
        else:
            logger.info("survey %s done: draft map %s", params.survey_id, result.map_id)

    def _merge_fields(self, result) -> Dict[str, Any]:
        """SurveyStatus.merge_id / merge_note (0.0.57) from a run's result --
        None for a run that made no merge, so an ordinary run never shows an
        earlier run's merge. Nothing on a schema older than 0.0.57."""
        fields = getattr(self._schema.SurveyStatus, "model_fields", {})
        if "merge_id" not in fields:
            return {}
        note = getattr(result, "merge_note", None) if result is not None else None
        return {"merge_id": getattr(result, "merge_id", None) if result is not None else None,
                "merge_note": note[:300] if isinstance(note, str) else None}

    def _reporter(self, token: Optional[object] = None) -> Callable[[str, float], None]:
        """The pipeline's report(stage, progress): safe from any thread.
        With `token` (a _process run), a report from a run that is no longer
        current (taken over) is dropped."""
        loop = asyncio.get_running_loop()

        def apply(stage: str, progress: float) -> None:
            if self.state not in ("processing", "uploading"):
                return
            if token is not None and self._run_token is not token:
                return
            try:
                p = min(1.0, max(0.0, float(progress)))
            except (TypeError, ValueError):
                p = None
            state = _state_for_stage(self._pipeline, str(stage))
            self._note_moving(str(stage), state)
            self._set(state=state, stage=str(stage)[:200], progress=p,
                      **self._side(_side_for_stage(self._pipeline, str(stage))))

        def report(stage: str, progress: float) -> None:
            try:
                running = asyncio.get_running_loop()
            except RuntimeError:
                running = None
            if running is loop:
                apply(stage, progress)
            else:
                loop.call_soon_threadsafe(apply, stage, progress)

        return report

    def _note_moving(self, stage: str, state: str) -> None:
        """Where the processing's search is, from the stage it reports: the
        search's own stage (a note in brackets after it, runner.py's "(with
        the live map: ...)", still counts), then any other stage after it --
        or an upload -- means it has finished."""
        if self._processing_dir is None:
            return
        if stage == MOVING_STAGE or stage.startswith(MOVING_STAGE + " ("):
            self._moving_phase = "searching"
        elif self._moving_phase == "searching" or state == "uploading":
            self._moving_phase = "finished"

    # -- SKIP_MOVING_SEARCH --
    async def skip_moving(self, params, by: Optional[str] = None) -> dict:
        """Skip for now: write pipeline/skip_moving for the survey being
        processed, which the pipeline's search polls. Returns the ack's
        result at once: {"skipped": True}, or {"skipped": False, "why":
        "already finished"} once the search is over (nothing is written).
        Refused REJECTED_SURVEY_NOT_PROCESSING when no post-survey processing
        runs, or another survey's does."""
        sdir = self._processing_dir
        current = self._status.survey_id
        if sdir is None or not self.busy:
            raise SurveyRejected("REJECTED_SURVEY_NOT_PROCESSING",
                                 "no survey is being processed on this robot, so there is no search to skip")
        if params.survey_id != current:
            raise SurveyRejected("REJECTED_SURVEY_NOT_PROCESSING",
                                 f"survey {params.survey_id!r} is not being processed (survey {current!r} is)")
        if self._moving_phase == "finished":
            logger.info("survey %s: skip asked by %s after the search finished", current, by or "unknown")
            return {"skipped": False, "why": "already finished"}
        flag = sdir / "pipeline" / SKIP_MOVING_FILE
        body = json.dumps({"requested_by": by, "requested_at": utc_now().isoformat()})
        try:
            await asyncio.to_thread(_atomic_write, flag, body)
        except OSError as exc:
            raise SurveyFailed(f"could not ask the search to stop: {exc}") from exc
        logger.info("survey %s: the search for things that moved skipped by %s", current, by or "unknown")
        return {"skipped": True}

    # -- FIND_MOVING --
    async def find_moving(self, params, by: Optional[str] = None) -> dict:
        """Refused at once (SurveyRejected) or run to its end; returns the
        ack's result: {"survey_id", "map_id", "moved_spots"} or {"survey_id", "error"}.
        survey/status follows it as it goes. The search is a task of its own:
        a command that stops waiting does not stop it."""
        await self._begin_find_moving(params, by)
        task = self._task
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError:
            if task.cancelled():
                return {"survey_id": params.survey_id, "error": "the search was stopped"}
            raise
        status = self._status
        if status.state == "done":
            return {"survey_id": params.survey_id, "map_id": status.map_id, "moved_spots": status.moved_spots}
        return {"survey_id": params.survey_id, "error": status.error or "finding what moved failed"}

    async def _begin_find_moving(self, params, by: Optional[str]) -> None:
        async with self._lock:
            if self.busy:
                raise SurveyRejected("REJECTED_SURVEY_BUSY",
                                     f"survey {self._status.survey_id!r} is {self.state} -- try again when it is done")
            pipeline = self._pipeline
            if pipeline is None or not hasattr(pipeline, "find_moving"):
                raise SurveyRejected("REJECTED_PIPELINE_UNAVAILABLE",
                                     "the post-survey pipeline is not installed on this robot")
            sdir = self.survey_dir(params.survey_id)
            if not (sdir / "survey.json").exists():
                raise SurveyRejected("REJECTED_SURVEY_NOT_FOUND",
                                     f"this robot has no recording of survey {params.survey_id!r} any more")
            name = None
            try:
                name = json.loads((sdir / "survey.json").read_text(encoding="utf-8")).get("name")
            except (OSError, ValueError):
                pass
            self._params = None
            self._started_mono = None
            self._run_kind = "find_moving"
            self._status = self._schema.SurveyStatus(
                robot_id=self.robot_id, site_id=self.site_id, state="processing",
                survey_id=params.survey_id, name=name, map_id=params.map_id,
                stage="Finding what moved", progress=0.0, updated_at=utc_now().isoformat())
            self._publish()
            logger.info("survey %s: finding what moved again (sensitivity %.2f) for %s",
                        params.survey_id, params.sensitivity, by or "unknown")
            self._task = asyncio.ensure_future(self._find_moving_flow(params))

    async def _find_moving_flow(self, params) -> None:
        try:
            result = await self._pipeline.find_moving(params, self._reporter())
            error = getattr(result, "error", None)
        except Exception as exc:  # noqa: BLE001
            logger.exception("survey: finding what moved failed")
            result, error = None, f"finding what moved failed: {exc}"
        if error or result is None:
            self._set(state="failed", stage=None, progress=None, error=error or "finding what moved gave nothing")
            return
        self._set(state="done", stage=None, progress=1.0,
                  map_id=getattr(result, "map_id", None) or params.map_id,
                  moved_spots=getattr(result, "moved_spots", None))

    # -- REPROCESS_SURVEY --
    async def reprocess(self, params, by: Optional[str] = None) -> dict:
        """"Process again" (and, with params.rebuild, "Rebuild from
        recording"): the processing that follows Stop & save, run again on a
        recording still on this robot, with params' floor, floor name and map
        for this run only (survey.json is left as the survey asked;
        pipeline/params.json says what this run used). Refused at once
        (SurveyRejected) or run to its end, like FIND_MOVING; returns the
        ack's result: {"survey_id", "map_id", "moved_spots"} or
        {"survey_id", "error"}. survey/status follows it as after Stop & save.
        The run is a task of its own: a command that stops waiting does not
        stop it."""
        await self._begin_reprocess(params, by)
        task = self._task
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError:
            if task.cancelled():
                return {"survey_id": params.survey_id, "error": "the processing was stopped"}
            raise
        if self._refusal is not None:
            code, sentence = self._refusal
            raise SurveyRejected(code, sentence)
        status = self._status
        if status.state == "done":
            answer = {"survey_id": params.survey_id, "map_id": status.map_id,
                      "moved_spots": status.moved_spots}
            if getattr(status, "merge_id", None):
                answer.update(merge_id=status.merge_id, merge_note=status.merge_note)
            return answer
        return {"survey_id": params.survey_id, "error": status.error or "the processing failed"}

    async def _begin_reprocess(self, params, by: Optional[str]) -> None:
        async with self._lock:
            if self.busy:
                raise SurveyRejected("REJECTED_SURVEY_ACTIVE",
                                     f"survey {self._status.survey_id!r} is {self.state} -- try again "
                                     "when it is done")
            pipeline = self._pipeline
            if pipeline is None:
                raise SurveyRejected("REJECTED_PIPELINE_UNAVAILABLE",
                                     "the post-survey pipeline is not installed on this robot")
            sdir = self.survey_dir(params.survey_id)
            self._refusal = None
            self._seed = None
            self._seed_mount = None
            given = self._merge_pipeline_params(params)
            # A recording that is no longer here may be on the server
            # (recording_upload.py): fetched back first, as part of this run.
            present = await asyncio.to_thread(self._recording_here, params, sdir)
            server_copy = None if present else await self._server_copy_or_refuse(params, sdir)
            # The disk work -- the recording's rglob, survey.json, the
            # params.json write -- in one worker thread, off the loop (final
            # review M5). Under the lock, so nothing starts meanwhile.
            doc, run, given = await asyncio.to_thread(self._prepare_reprocess, params, sdir, by,
                                                      server_copy is None, given)
            self._params = run
            self._stamp = doc.get("stamp") if isinstance(doc.get("stamp"), str) else None
            self._stop_requested = None
            self._started_mono = None
            self._run_kind = "reprocess"
            started_at = doc.get("started_at") if isinstance(doc.get("started_at"), str) else None
            self._status = self._schema.SurveyStatus(
                robot_id=self.robot_id, site_id=self.site_id, state="processing",
                survey_id=run.survey_id, name=run.name, cameras=run.cameras, started_at=started_at,
                stage="Preparing the map", progress=0.0, updated_at=utc_now().isoformat())
            self._remember()
            self._publish()
            logger.info("survey %s: processing again for %s (floor %d%s, %s%s)", run.survey_id,
                        by or "unknown", run.floor_index,
                        f" {run.floor_label!r}" if run.floor_label else "",
                        f"map {run.map_id}" if run.map_id else "a new map",
                        ", rebuilt from the recording first" if params.rebuild else "")
            if given is not None:
                logger.info("survey %s: added to map %s floor %d%s%s%s", run.survey_id, run.map_id,
                            run.floor_index,
                            f", window {given['window_start_s']}-{given['window_end_s']} s"
                            if given.get("window_start_s") is not None or given.get("window_end_s") is not None
                            else "",
                            f", merge {given['merge_id']}" if given.get("merge_id") else "",
                            f", seed from {given['seed']['source']}" if given.get("seed") else "")
            if server_copy is not None:
                self._task = asyncio.ensure_future(
                    self._fetch_then_process(sdir, run, server_copy, rebuild=bool(params.rebuild),
                                             given=given))
            else:
                self._task = asyncio.ensure_future(
                    self._process(sdir, run, rebuild=bool(params.rebuild), reprocess=True, given=given))

    def _rebuild_plan(self, speed) -> Optional[tuple]:
        """(first pass's --rate, retry at half) for a chosen rebuild speed
        (0.0.63), or None to leave the device's SURVEY_REBUILD_RATE and its
        retry (no speed, or one unknown)."""
        plans = getattr(self._schema, "REBUILD_SPEED_PLANS", None) or REBUILD_SPEED_PLANS
        plan = plans.get(speed) if isinstance(speed, str) else None
        return (float(plan["rate"]), bool(plan["retry"])) if plan is not None else None

    def _merge_pipeline_params(self, params) -> Optional[dict]:
        """REPROCESS_SURVEY's merge fields (0.0.57) for the pipeline, or None for
        an ordinary Process again. A pin is base_link's pose as the operator
        placed the robot's marker; it is converted to the lidar's like the
        located seed. With no known mount it is refused
        (REJECTED_MERGE_NOT_PLACED), never passed unconverted. Any other seed
        is passed as it came."""
        if not getattr(params, "merge", False):
            return None
        given = {key: getattr(params, key, None) for key in MERGE_REPROCESS_KEYS}
        seed = params.seed.model_dump(mode="json") if getattr(params, "seed", None) is not None else None
        mount = self._mount()
        if mount is not None:
            # The mount in use rides with the upload (`lidar_mount`): the
            # server converts a console pin from base_link with it on a refit.
            given["lidar_mount"] = _mount_doc(mount)
        if seed is not None and seed.get("source") == "pin":
            if mount is None:
                raise SurveyRejected(MERGE_NOT_PLACED, "where the lidar sits on the robot is not known, so the "
                                                       "pin cannot be turned into where the survey starts")
            x, y, yaw = self._lidar_pose((seed["x_m"], seed["y_m"], math.radians(seed["yaw_deg"])), mount)
            seed.update(x_m=x, y_m=y, yaw_deg=math.degrees(yaw))
        given["seed"] = seed
        return given

    def _recording_here(self, params, sdir: Path) -> bool:
        """In a worker thread: the survey exists (else REJECTED_SURVEY_UNKNOWN)
        -- and is its lidar recording still on the robot?"""
        if not sdir.is_dir():
            raise SurveyRejected("REJECTED_SURVEY_UNKNOWN",
                                 f"this robot has no survey {params.survey_id!r}")
        return has_recording(sdir)

    async def _server_copy_or_refuse(self, params, sdir: Path) -> dict:
        """The server's complete copy of the recording that is no longer here,
        with room for it on the disk; else SurveyRejected (NO_RECORDING, or
        DISK_FULL)."""
        gone = (f"the recording of survey {params.survey_id!r} is no longer on the robot "
                "(old recordings are deleted to free the disk)")
        fetcher = self._recording_fetcher
        if fetcher is None:
            raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING", gone + ", so it cannot be processed again")
        try:
            status = await fetcher.server_copy(params.survey_id)
        except Exception as exc:  # noqa: BLE001 -- any failure to ask is a refusal
            raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING",
                                 f"{gone}, and the server could not be asked for its copy ({exc})") from None
        if not status:
            raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING",
                                 f"{gone}, and the server has no complete copy of it, so it cannot be "
                                 "processed again")
        try:
            need = await asyncio.to_thread(fetcher.bytes_needed, sdir, status)
        except Exception as exc:  # noqa: BLE001
            raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING",
                                 f"{gone}, and the server's copy cannot be fetched ({exc})") from None
        try:
            free = await asyncio.to_thread(self._disk_free_gb, self._root)
        except OSError:
            free = None
        if free is not None and free < need / 1e9 + self._min_free_gb:
            raise SurveyRejected("REJECTED_DISK_FULL",
                                 f"only {free:.1f} GB free on the robot's computer; fetching the recording "
                                 f"back from the server needs {need / 1e9:.1f} GB plus {self._min_free_gb:g} GB")
        return status

    async def _fetch_then_process(self, sdir: Path, params, server_copy: dict, rebuild: bool,
                                  given: Optional[dict] = None) -> None:
        """REPROCESS_SURVEY on a recording fetched back from the server: the
        fetch, reported as this run's first stage, then the processing."""
        fetcher = self._recording_fetcher
        loop = asyncio.get_running_loop()
        halt = threading.Event()

        def shown(done: int, total: int) -> None:
            if self.state != "processing":
                return
            self._set(stage=f"{FETCH_STAGE} ({done / 1e9:.1f} of {total / 1e9:.1f} GB)",
                      progress=(done / total) if total else 1.0)

        def progress(done: int, total: int) -> None:
            loop.call_soon_threadsafe(shown, done, total)

        self._set(stage=FETCH_STAGE, progress=0.0)
        try:
            fetched = await asyncio.to_thread(fetcher.fetch, sdir, server_copy, progress, halt)
        except asyncio.CancelledError:
            halt.set()
            raise
        except Exception as exc:  # noqa: BLE001
            logger.exception("survey %s: fetching the recording from the server failed", params.survey_id)
            self._forget()
            self._set(state="failed", stage=None, progress=None,
                      error=f"could not fetch the recording from the server: {exc} -- what was fetched is "
                            "kept, and Process again goes on from there")
            return
        logger.info("survey %s: recording fetched back from the server (%.1f MB)", params.survey_id,
                    fetched / 1e6)
        if not await asyncio.to_thread(has_recording, sdir):
            self._forget()
            self._set(state="failed", stage=None, progress=None,
                      error="the server's copy of the recording has no lidar bag (bag/*.mcap)")
            return
        await self._process(sdir, params, rebuild=rebuild, reprocess=True, given=given)

    def _prepare_reprocess(self, params, sdir: Path, by: Optional[str], check_recording: bool = True,
                           merge: Optional[dict] = None):
        """REPROCESS_SURVEY's checks and its params.json, in a worker thread:
        (survey.json's doc, the run's StartSurveyParams, and with `merge` --
        _merge_pipeline_params' fields -- the dict the pipeline is given:
        the run's params plus those; else None). Raises
        SurveyRejected for a survey that is not there or (`check_recording`)
        has no recording."""
        if not sdir.is_dir():
            raise SurveyRejected("REJECTED_SURVEY_UNKNOWN",
                                 f"this robot has no survey {params.survey_id!r}")
        if check_recording and not has_recording(sdir):
            raise SurveyRejected("REJECTED_SURVEY_NO_RECORDING",
                                 f"the recording of survey {params.survey_id!r} is no longer on the "
                                 "robot (old recordings are deleted to free the disk), so it cannot "
                                 "be processed again")
        doc = _read_survey_json(sdir)
        run = self._reprocess_params(params, doc, sdir)
        given = {**run.model_dump(mode="json"), **merge} if merge is not None else None
        try:
            _atomic_write(sdir / "pipeline" / "params.json", json.dumps({
                **(given if given is not None else run.model_dump(mode="json")), "rebuild": bool(params.rebuild),
                "requested_by": by, "requested_at": utc_now().isoformat()}, indent=2))
        except OSError:
            logger.exception("survey: could not write %s", sdir / "pipeline" / "params.json")
        return doc, run, given

    def _reprocess_params(self, params, doc: dict, sdir: Path):
        """The StartSurveyParams this run hands the pipeline: the survey's own
        name and cameras, the command's floor, floor name and map. A floor name
        the command leaves out is the survey's, when it is the same floor of
        the same map; a name for another floor would be wrong."""
        name = doc.get("name") if isinstance(doc.get("name"), str) and doc.get("name").strip() else sdir.name
        cameras = doc.get("cameras") if doc.get("cameras") in ("off", "front", "front+depth") else "off"
        label = params.floor_label
        if label is None and doc.get("floor_index") == params.floor_index and doc.get("map_id") == params.map_id:
            kept = doc.get("floor_label")
            label = kept if isinstance(kept, str) and 0 < len(kept) <= 40 else None
        # The floor's shape (0.0.55) is the survey's own: the floor is as flat as
        # it was. Only on a shared/ that knows the field.
        shape = doc.get("floor_shape") if doc.get("floor_shape") in ("flat", "uneven") else None
        fields = self._schema.StartSurveyParams.model_fields
        extra = {"floor_shape": shape} if shape is not None and "floor_shape" in fields else {}
        # The rebuild's speed (0.0.63): the command's, else the survey's own.
        speed = getattr(params, "rebuild_speed", None)
        if speed is None:
            speed = doc.get("rebuild_speed")
        if speed in REBUILD_SPEED_PLANS and "rebuild_speed" in fields:
            extra["rebuild_speed"] = speed
        return self._schema.StartSurveyParams(
            survey_id=params.survey_id, name=name[:80], floor_index=params.floor_index,
            map_id=params.map_id, cameras=cameras, floor_label=label, **extra)

    # -- SET_SURVEY_KEEP and DELETE_SURVEY_RECORDING (0.0.29, recordings.py) --
    async def set_survey_keep(self, params, by: Optional[str] = None) -> dict:
        """Write or remove the survey's KEEP file (retention leaves a kept
        survey alone). Allowed for the active survey too: it moves nothing.
        Returns the ack's result {"survey_id", "keep"}."""
        import recordings  # imports this module: not at the top

        await asyncio.to_thread(recordings.set_keep, self._root, params.survey_id, bool(params.keep))
        logger.info("survey %s: %s by %s", params.survey_id, "kept for good" if params.keep else "no longer kept",
                    by or "unknown")
        return {"survey_id": params.survey_id, "keep": bool(params.keep)}

    async def delete_recording(self, params, by: Optional[str] = None) -> dict:
        """Delete the survey's recording, keeping its results and survey.json.
        Under the controller's lock, so no start or reprocess begins on a
        recording half deleted; refused REJECTED_SURVEY_ACTIVE for the active
        survey. Returns the ack's result {"survey_id", "bytes_freed"}."""
        import recordings  # imports this module: not at the top

        allow = bool(getattr(params, "allow_uncopied", False))
        async with self._lock:
            freed = await asyncio.to_thread(recordings.delete_recording, self._root, params.survey_id,
                                            self.active_survey_id(), allow)
        logger.info("survey %s: recording deleted by %s (%.1f MB freed%s)", params.survey_id, by or "unknown",
                    freed / 1e6, ", not on the server: confirmed" if allow else "")
        return {"survey_id": params.survey_id, "bytes_freed": freed}

    async def delete_cameras(self, params, by: Optional[str] = None) -> dict:
        """DELETE_SURVEY_CAMERAS (0.0.62): only the camera video goes; the
        lidar bag stays, so the survey can still be processed. Refused like
        delete_recording. Returns {"survey_id", "bytes_freed"}."""
        import recordings  # imports this module: not at the top

        allow = bool(getattr(params, "allow_uncopied", False))
        async with self._lock:
            freed = await asyncio.to_thread(recordings.delete_cameras, self._root, params.survey_id,
                                            self.active_survey_id(), allow)
        logger.info("survey %s: camera video deleted by %s (%.1f MB freed%s)", params.survey_id, by or "unknown",
                    freed / 1e6, ", not on the server: confirmed" if allow else "")
        return {"survey_id": params.survey_id, "bytes_freed": freed}

    # -- the rebuild's preview (0.0.53) --
    def _side(self, side: Optional[str]) -> dict:
        return {"stage_side": side} if self._side_field else {}

    def _rebuild_cleared(self) -> dict:
        return {"rebuild": None} if self._rebuild_fields else {}

    def _show_rebuild(self, preview: RebuildPreview) -> None:
        """SurveyStatus.rebuild from the preview; published by the 1 Hz tick."""
        if not self._rebuild_fields or self.state not in ("processing", "uploading"):
            return
        try:
            value = preview.status_value(self._schema)
        except Exception:  # noqa: BLE001 -- numbers never end a run
            logger.exception("survey: the rebuild's numbers could not be shown")
            return
        self._status = self._status.model_copy(update={"rebuild": value})

    def _publish_rebuild_map(self, body: dict, attempt: int) -> None:
        if self.state != "processing" or not self._status.survey_id:
            return
        extra = {"source": "rebuild", "attempt": attempt} \
            if "source" in getattr(self._schema.SurveyMapFrame, "model_fields", {}) else {}
        # Numbered from the clock: a console drops a frame numbered below the
        # last one it has of the survey, and after a bridge restart the count
        # would start again at 0, behind the live map's.
        self._map_seq = max(self._map_seq, int(time.time() * 10))
        try:
            frame = self._schema.SurveyMapFrame(
                robot_id=self.robot_id, site_id=self.site_id, survey_id=self._status.survey_id,
                seq=self._map_seq, captured_at=utc_now().isoformat(), **body, **extra)
        except Exception:  # noqa: BLE001 -- one bad frame costs only that frame
            logger.exception("survey: a rebuild map frame was refused")
            return
        self._map_seq += 1
        self._publish_map(frame)

    # -- the live map --
    def _on_map(self, body: dict) -> None:
        if self.state != "recording":
            return
        frame = self._schema.SurveyMapFrame(
            robot_id=self.robot_id, site_id=self.site_id, survey_id=self._status.survey_id,
            seq=self._map_seq, captured_at=utc_now().isoformat(), **body)
        self._map_seq += 1
        self._publish_map(frame)

    def _on_stats(self, stats: dict) -> None:
        if self.state != "recording":
            return
        drift = stats.get("drift")
        update = {
            "lidar_hz": _non_negative(stats.get("lidar_hz")),
            "odometry_hz": _non_negative(stats.get("odometry_hz")),
            "covered_m2": _non_negative(stats.get("covered_m2")) or 0.0,
            "path_length_m": _non_negative(stats.get("path_length_m")) or 0.0,
            "drift": drift if drift in ("good", "watch", "bad", "unknown") else "unknown",
        }
        health = self._health_from(stats)
        if health is not None:
            update["health"] = health
            self._health_at = self._clock()
        # Not published here: the 1 Hz tick carries it.
        self._status = self._status.model_copy(update=update)

    def _health_from(self, stats: dict):
        """The stats line's `health` as a SurveyHealth on the survey's clock,
        with the bridge's words; None when there is none or it is not valid
        (the rest of the line is used regardless)."""
        model = getattr(self._schema, "SurveyHealth", None)
        body = stats.get("health")
        if model is None or not isinstance(body, dict) or self._started_mono is None:
            return None
        try:
            import survey_health  # stdlib and survey_pipeline only
            elapsed = max(0.0, self._clock() - self._started_mono)
            child_now = float(stats.get("health_clock_s", elapsed))
            body = survey_health.shift_times(body, elapsed - child_now)
            body["message"] = survey_health.describe(body)
            return model.model_validate(body)
        except Exception as exc:  # noqa: BLE001 -- a bad health line costs only the health
            if not self._health_warned:
                self._health_warned = True
                logger.warning("survey: the map child's health could not be used (%s)", exc)
            return None

    def _health_tick(self) -> None:
        """No health for HEALTH_STALE_S: "unknown", not the last "ok"."""
        health = getattr(self._status, "health", None)       # None too on a shared/ older than 0.0.56
        if health is None or health.level == "broken" or self._health_at is None:
            return
        if self._clock() - self._health_at <= HEALTH_STALE_S or health.reason == "stale":
            return
        import survey_health
        stale = health.model_copy(update={"level": "unknown", "reason": "stale"})
        stale = stale.model_copy(update={"message": survey_health.describe(stale.model_dump())})
        self._status = self._status.model_copy(update={"health": stale})

    # -- the 1 Hz tick and the guards --
    async def run(self, stop: asyncio.Event) -> None:
        while not stop.is_set():
            try:
                await asyncio.wait_for(stop.wait(), STATUS_EVERY_S)
            except asyncio.TimeoutError:
                pass
            if stop.is_set():
                return
            try:
                self._tick()
            except Exception:  # noqa: BLE001 -- the tick must keep going
                logger.exception("survey tick failed")

    def _tick(self) -> None:
        if self.state in ("starting", "saving", "processing", "uploading"):
            self._set()
            return
        if self.state != "recording":
            return
        try:
            self._health_tick()
        except Exception:  # noqa: BLE001 -- the health check must never cost the time limit or the disk guard
            logger.exception("survey: the health tick failed")
        outputs = outputs_in(self.survey_dir(self._status.survey_id))
        bag_mb = dir_size_mb(outputs.lidar_bag, outputs.camera_bag)
        try:
            free: Optional[float] = float(self._disk_free_gb(self._root))
        except (OSError, ValueError, TypeError):
            free = None
        reserve = self.disk_reserve_gb(bag_mb, self._status.elapsed_s)
        disk = ({"disk_free_gb": round(max(0.0, free), 2) if free is not None else None,
                 "disk_reserve_gb": round(reserve, 2)} if self._disk_fields else {})
        self._set(bag_mb=bag_mb, **disk)
        if self._stop_requested is not None:
            return
        elapsed = self._status.elapsed_s
        reason = None
        later = False
        if elapsed >= self._max_duration_s:
            reason = f"the survey reached its time limit ({self._max_duration_s / 60:g} min)"
            self._stopped_for = "time_limit"
        elif free is not None and free < reserve:
            reason = (f"the robot's disk is nearly full ({free:.1f} GB free, {reserve:.1f} GB kept for "
                      "saving); the recording is saved and queued for processing once space is freed")
            self._stopped_for = "disk_full"
            later = True
        if reason is not None:
            logger.warning("survey %s: %s; stopping and saving", self._status.survey_id, reason)
            self._stop_requested = True
            self._task = asyncio.ensure_future(self._stop_flow(True, later))

    @property
    def min_free_gb(self) -> float:
        """SURVEY_MIN_FREE_GB: a new survey is refused below it."""
        return self._min_free_gb

    def disk_reserve_gb(self, bag_mb: Optional[float] = None, elapsed_s: float = 0.0) -> float:
        """The free space at which a recording survey stops and saves itself:
        half of SURVEY_MIN_FREE_GB (the rule before 0.0.62), at least
        DISK_RESERVE_FLOOR_GB, plus a minute at the survey's measured rate
        once it has recorded DISK_RATE_AFTER_S. Without a rate, the base."""
        base = max(DISK_RESERVE_FLOOR_GB, self._min_free_gb / 2)
        if bag_mb is None or elapsed_s < DISK_RATE_AFTER_S or bag_mb <= 0:
            return base
        gb_per_min = bag_mb / 1000.0 / (elapsed_s / 60.0)
        return base + gb_per_min * DISK_RESERVE_LEAD_MIN

    # -- shutdown --
    async def close(self) -> None:
        """The bridge is stopping: never leave the lidar held. A survey still
        recording is ended `failed` (its recording kept), a pipeline run is
        abandoned (`failed`); never raises."""
        try:
            unwinding = self._unwinding
            if unwinding is not None and not unwinding.done():
                unwinding.cancel()
                await asyncio.wait({unwinding}, timeout=STOP_TIMEOUT_S)
            # A clean stop is a deploy or a reboot someone asked for, not a
            # power cut: a run the queue owns goes back in line WITHOUT
            # counting an interruption (only an unclean stop counts).
            requeue = (self._status.survey_id
                       if self._queue is not None and self._status.state in ("processing", "uploading")
                       and self._run_kind in TAKEOVER_RUN_KINDS else None)
            task = self._task
            if task is not None and not task.done():
                task.cancel()
                await asyncio.wait({task}, timeout=STOP_TIMEOUT_S)
            if requeue is not None and getattr(self._queue_call("read", requeue), "state", None) in (
                    "processing", "queued"):
                self._queue_call("mark", requeue, "queued")
                self._forget()
                self._status = self._schema.SurveyStatus(robot_id=self.robot_id, site_id=self.site_id,
                                                         state="idle", updated_at=utc_now().isoformat())
                self._publish()
                logger.info("survey %s: the bridge is stopping; its processing is queued again", requeue)
                return
            if self.lidar_held:
                child, self._map_child = self._map_child, None
                if child is not None:
                    await child.close()
                if self._stamp:
                    try:
                        await self._runner.stop(self._stamp, save=False)
                    except Exception:  # noqa: BLE001
                        logger.exception("survey: stopping the recorders at shutdown failed")
                self._pause.release()
                self._forget()
                self._set(state="failed", stage=None,
                          error="the bridge stopped during the survey -- the recording is kept"
                                + (f" ({self._root / self._params.survey_id})" if self._params else ""))
            elif self.busy:
                self._forget()
                self._set(state="failed", stage=None, progress=None,
                          error="the bridge stopped while the map was being processed")
        except Exception:  # noqa: BLE001
            logger.exception("survey: shutdown cleanup failed")
            self._pause.release()
            self._hold_detection(release=True)

    # -- files --
    def _write_metadata(self, stopped: bool = False) -> None:
        params = self._params
        if params is None or self._stamp is None:
            return
        sdir = self.survey_dir(params.survey_id)
        path = sdir / "survey.json"
        try:
            existing = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
        except (OSError, ValueError):
            existing = {}
        record = {
            **existing,
            "survey_id": params.survey_id, "name": params.name, "floor_index": params.floor_index,
            "map_id": params.map_id, "cameras": params.cameras,
            # 0.0.29: the floor's name, so "Process again" can keep it.
            "floor_label": getattr(params, "floor_label", None),
            # 0.0.55: is the floor flat? "Process again" keeps it too.
            "floor_shape": getattr(params, "floor_shape", None),
            # 0.0.60: the survey's own rebuild switch (None: the device's
            # SURVEY_REBUILD), so a queued run later honours it too.
            "rebuild": getattr(params, "rebuild", None),
            # 0.0.63: the rebuild's speed (None: the device's SURVEY_REBUILD_RATE),
            # so "Process again" and a queued run rebuild at it too.
            "rebuild_speed": getattr(params, "rebuild_speed", None),
            "robot_id": self.robot_id, "site_id": self.site_id,
            "stamp": self._stamp, "started_at": self._status.started_at,
        }
        if getattr(params, "merge", False):
            # 0.0.57: added to map_id's floor, at the version the console saw;
            # `seed` is where the robot was located when it began, read by
            # survey_pipeline.pipeline._given_seed for the merge's fit.
            record["merge"] = True
            record["map_hash"] = getattr(params, "map_hash", None)
        if self._seed is not None:
            record["seed"] = self._seed
        if self._seed_mount is not None:
            # The mount that made the seed the lidar's pose: the merge upload
            # sends it (survey_pipeline.pipeline._lidar_mount_field).
            record["lidar_mount"] = self._seed_mount
        if stopped:
            record["stopped_at"] = utc_now().isoformat()
            record["elapsed_s"] = round(self._status.elapsed_s, 1)
        try:
            _atomic_write(path, json.dumps(record, indent=2))
        except OSError:
            logger.exception("survey: could not write %s", path)

    def _delete_survey(self) -> None:
        """A discarded survey's folder -- this survey's, and only under the root."""
        params = self._params
        if params is None or not plain_survey_id(params.survey_id):
            return
        shutil.rmtree(self._root / params.survey_id, ignore_errors=True)


def _state_for_stage(pipeline, stage: str) -> str:
    judge = getattr(pipeline, "state_for_stage", None)
    if judge is not None:
        try:
            state = judge(stage)
        except Exception:  # noqa: BLE001
            state = None
        if state in ("processing", "uploading"):
            return state
    return "uploading" if "upload" in stage.lower() else "processing"


def _side_for_stage(pipeline, stage: str) -> str:
    judge = getattr(pipeline, "side_for_stage", None)
    if judge is not None:
        try:
            side = judge(stage)
        except Exception:  # noqa: BLE001
            side = None
        if side in ("robot", "server"):
            return side
    return "robot"


def _non_negative(value) -> Optional[float]:
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v if v >= 0 and v == v and v != float("inf") else None


def _disk_free_gb(path: Path) -> float:
    probe = Path(path)
    while not probe.exists() and probe.parent != probe:
        probe = probe.parent
    return shutil.disk_usage(probe).free / 1e9


def build_survey_controller(config, publish_status, publish_map, **overrides) -> Optional[SurveyController]:
    """The bridge's controller, or None (one warning) when shared/ predates
    0.0.23. Paths and limits from BridgeConfig."""
    schema = load_survey_schema()
    if schema is None:
        logger.warning("shared/schemas has no survey.py (older than schema 0.0.23): surveys from the console are off")
        return None
    from bridge_state import default_state_dir

    state_dir = Path(config.bridge_state_dir) if config.bridge_state_dir else default_state_dir()
    edge_root = Path(__file__).resolve().parent.parent
    root = Path(config.survey_root) if config.survey_root else Path.home() / "surveys"
    pipeline = overrides.pop("pipeline", None) if "pipeline" in overrides else build_pipeline(config, root)
    if pipeline is None:
        logger.warning("survey_pipeline is not on this device: a saved survey is kept but not made into a map")
    kwargs = dict(
        schema=schema, robot_id=config.robot_id, site_id=config.site_id,
        runner=ScriptRunner(Path(config.survey_scripts_dir or edge_root / "scripts" / "survey"),
                            state_dir / "survey-run"),
        nav_pause=NavPause(Path(config.nav_pause_file) if config.nav_pause_file
                           else Path.home() / ".local" / "state" / "roverhub" / "nav.pause"),
        survey_root=root,
        state_file=state_dir / "survey-active.json",
        publish_status=publish_status, publish_map=publish_map,
        map_spawner=spawn_map_child(config.survey_python),
        rebuild_map_spawner=spawn_rebuild_map_child(config.survey_python),
        pipeline=pipeline,
        max_duration_s=config.survey_max_duration_s, min_free_gb=config.survey_min_free_gb,
        yield_timeout_s=config.survey_nav_yield_timeout_s,
        detection_pause=NavPause(Path(config.detection_pause_file) if config.detection_pause_file
                                 else Path.home() / ".local" / "state" / "roverhub" / "detection.pause"),
    )
    kwargs.update(overrides)
    return SurveyController(**kwargs)


__all__ = [
    "BUSY_STATES", "DETECTION_HELD_STATES", "LIDAR_HELD_STATES", "MapChild", "NavPause", "PipelineAdapter", "ScriptRunner",
    "SurveyController", "SurveyFailed", "SurveyRejected", "build_pipeline", "build_survey_controller",
    "RebuildPreview", "has_recording", "load_survey_pipeline", "load_survey_schema", "outputs_in",
    "plain_survey_id", "rebuild_map_env", "safe_name", "spawn_map_child", "spawn_rebuild_map_child",
]
