"""Rebuild a survey's map from its own recording, after Stop & save.

WHY. On rover-jetson on 2026-11-19, survey-20261118-222656-f936 drifted
badly: from minute 16 the live FAST-LIO2 computed 5.7 km of path, 1.9 km of
height range and steps of up to 64 m. Its own bag (/livox/lidar and
/livox/imu), replayed through FAST-LIO2 with the stock config and nothing else
running, stayed on track for all 22 minutes: largest step 7 cm. The bag was
clean; the live run was starved (the cameras were recording 16 GB beside it).
Until now the map the pipeline used was the LIVE FAST-LIO2's (/map_save at
Stop & save) and its path the bag's LIVE /Odometry, so a starved live run
ruined the map even though the recording under it was fine.

WHAT. After the recorders stop and before pipeline.py's steps, FAST-LIO2 runs
again on the survey's bag, alone:

  * in its own ROS domain (SURVEY_REBUILD_DOMAIN_ID, default 78 -- not 77,
    which the hand replays use), ROS_LOCALHOST_ONLY=1, CYCLONEDDS_URI unset,
    so nothing it publishes reaches Nav2, the bridge or another replay, and
    its /map_save is its own;
  * under the node name `rebuild_lio_<survey id>`, with the config file
    scripts/survey/start.sh uses, `map_file_path` in pipeline/rebuild/ and
    `publish.map_en` left as that file has it (true: guide 12 sec. 5 -- off,
    /map_save writes an empty map) plus `publish.dense_publish_en:=true`,
    exactly as start.sh runs it;
  * its /Odometry recorded to pipeline/rebuild/odometry/ (mcap);
  * the bag played with `ros2 bag play --topics /livox/lidar /livox/imu
    --rate SURVEY_REBUILD_RATE` (1.0), then /map_save in that domain, judged
    by the file (fastlio.save_fastlio_map).

AGREES WITH THE LEGS? Keeping up is not enough: on 2026-11-18 and 11-19 the
live FAST-LIO2 kept up and still slid metres along a corridor while the robot
stood still. Each attempt that kept up is compared with the robot's leg
odometry, recorded in the same bag (legs_check.py). One that disagrees is set
aside (map-attempt1.pcd, odometry-attempt1/) and the rebuild runs once more at
half the rate; the attempt with fewer seconds of disagreement is used, and
whatever disagreement is left goes into the warning, with when and where.
legs-<attempt>.json and legs-live.json hold the comparisons (the live one for
the record: it is what the map would have been). SURVEY_LEGS_CHECK=0 turns
the check off; a bag without /foot_odom/data skips it.

KEPT UP? `ros2 bag play` never waits for its subscriber, so a FAST-LIO2 that
falls behind drops scans silently. The rebuild counts its poses against the
bag's /livox/lidar scans (metadata.yaml, else mcap_lite). At least
SURVEY_REBUILD_KEPT_UP (99 %) is kept up -- measured: 13,549 poses for
13,554 scans at rate 1.0, at 25 W with Nav2 running. Otherwise it runs once
more at half the rate; if that falls behind too, or anything fails, the
pipeline uses the live map and live /Odometry exactly as before, and the
result carries a warning in plain words. The live files are never touched.

PRIORITY. These processes are started HERE, by the bridge-side runner, so they
run at the bridge's priority (nice 0, the unit sets no Nice=). The pipeline's
own child sets `os.nice(config.nice)` (10) on ITSELF at start
(`__main__._child`), so anything it spawned would inherit nice 10 -- and a
starved FAST-LIO2 is the very bug being fixed. Each attempt's rebuild.json
records the niceness /proc reports for each process.

NAV STAYS UP. The pause file is released at Stop & save, before this runs, so
Nav2 comes back while the rebuild replays. Holding the pause instead would
keep the robot without navigation for the whole rebuild (about the survey's
length), and gain little: the rebuild never touches the lidar, rate 1.0 kept
up with Nav2 running when measured, and the kept-up check plus the slower
retry catch a run that did not. scripts/nav_service.sh ignores a FAST-LIO2
whose command line names `__node:=rebuild_lio_` when it decides whether a
survey still holds the lidar; an older nav_service.sh waits for the rebuild to
end instead, which is safe, just slower.

STOPPING. Every process starts in its own session (process group), and its
pid, with a marker from its own command line, goes to
pipeline/rebuild/pids.json. Stopping signals those groups, after checking
/proc/<pid>/cmdline still carries the marker (a pid can be reused), and any
process whose command line names THIS rebuild's node name as a word (`grep
-aw`). Never `pkill -x fastlio_mapping` or `pkill -f`: a live survey or a hand
replay may be running. A cancelled task stops them on the way out; a bridge
that restarts mid-rebuild finds the survey in survey-active.json and calls
`stop_leftovers()` (the bridge's unit, KillMode=control-group, normally took
them down already; a bridge run by hand did not).

HOW LONG. About the survey's length at rate 1.0 (twice that more if it has to
retry), before the steps guide 17 times.

WATCHING IT (0.0.53). An hour or two with only "(32 of 60 min)" to look at
is how a bad survey went unnoticed on 2026-12-15. `rebuild_survey(watch=...)`
takes a RebuildWatch (the bridge's: survey_controller.RebuildPreview) and
tells it each attempt's start, its play position every poll, its record when
it ends, and the whole rebuild's record. The bridge starts its preview map
(survey_map.py --rebuild, in this domain) at `attempt_started`, before the
player, and stops it at `attempt_ended`, which runs however the attempt ends.
That child is the one process here that runs NICED (10, set by the bridge):
the preview must never be why a rebuild falls behind. Each attempt's record
says whether a preview watched it (`preview`), so a miss can be attributed;
SURVEY_REBUILD_PREVIEW=0 turns it off. A watch that fails never ends a
rebuild.

A WINDOW (tail recovery, 2026-12-15 spec sec. 9). `rebuild_survey(window=
(start, end))` rebuilds only part of the bag: COEX's FAST-LIO2 diverged at
49:40, and the tail after it is fitted onto the first part's map floor. The
window is in SECONDS FROM THE BAG'S START -- the clock `ros2 bag play
--start-offset` counts on, whose zero is the bag's earliest message on any
topic -- not the lidar-header clock merge_seed's t0 is on
(window_from_header_clock converts). `end` None is the bag's end. Then:

  * check_window refuses a window the bag cannot give (REJECTED_MERGE_WINDOW,
    PipelineRefused) before anything is spawned;
  * the player gets `--start-offset <start>`; with an end, the runner stops
    it after (end - start) / rate of wall time (plus WINDOW_END_GRACE_S), and
    that is a finished play;
  * everything goes to the window's own folder (sources.window_name): the
    parent's pipeline/rebuild/ and its rebuild.json are never touched;
  * keeping up counts the WINDOW's scans (window_scans), not the bag's;
  * the attempts, the slower retry and the legs check are the whole bag's,
    on the window's own path (FAST-LIO2 starts cold at the window's start);
  * a window is never "the live map": the live map is the whole survey's,
    the very one that went wrong. One that did not keep up, failed, or whose
    path the legs flag ends with RebuildOutcome.stop set, and runner.py
    uploads nothing (the spec: the tail's legs check runs before upload).
"""
from __future__ import annotations

import asyncio
import dataclasses
import json
import logging
import math
import os
import re
import shlex
import shutil
import signal
import struct
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Awaitable, Callable, Dict, List, Optional, Tuple

from . import legs_check, mcap_lite, retention, sources
from .common import (GRAVITY_WINDOW_S, PipelineError, PipelineRefused, STAGE_BREAK_CHECK,
                     STAGE_LEGS_CHECK, STAGE_REBUILD, STAGE_REBUILD_AGAIN, STAGE_REBUILD_SAVE)
from .config import PipelineConfig, RebuildOptions
from .fastlio import ENV_SCRIPT, save_fastlio_map

logger = logging.getLogger("survey_pipeline.rebuild")

LIDAR_TOPIC = "/livox/lidar"
IMU_TOPIC = "/livox/imu"
ODOM_TOPIC = "/Odometry"
NODE_PREFIX = "rebuild_lio_"
PIDS_FILE = "pids.json"
RMW = "rmw_cyclonedds_cpp"

# The recorder subscribes to /Odometry once it discovers FAST-LIO2's
# publisher; playing before then loses the first poses. rosbag2 (Humble) logs
# this line when it has; without it, play starts after RECORDER_READY_S anyway.
RECORDER_READY_TEXT = "Subscribed to topic"
RECORDER_READY_S = 20.0
RECORDER_MIN_WAIT_S = 2.0
# After the last scan is played: FAST-LIO2 finishes what it has queued.
SETTLE_AFTER_PLAY_S = 3.0
POLL_S = 1.0
MAP_SAVE_TIMEOUT_S = 60.0
# The player first, then the recorder (SIGINT: only a clean stop writes the
# mcap footer and metadata.yaml), then FAST-LIO2; SIGKILL whatever is left.
PLAYER_STOP_S = 3.0
RECORDER_STOP_S = 10.0
FASTLIO_STOP_S = 5.0
LEFTOVER_STOP_S = 5.0
# Attempt 1 fills this much of the rebuild's progress; a retry the rest.
FIRST_ATTEMPT_SHARE = 0.9
CUT_START_SLACK_S = 5.0
# A window with an end: the player is stopped this much wall time after
# (end - start) / rate, for `ros2 bag play`'s own start-up (a play cut short
# loses scans the keep-up check counts; a few scans past the end cost nothing).
WINDOW_END_GRACE_S = 2.0
REJECTED_MERGE_WINDOW = "REJECTED_MERGE_WINDOW"

Window = Optional[Tuple[float, Optional[float]]]
# The operator's stop (params["stop_at_s"]) must leave at least this much
# walking to make a map of.
MIN_STOP_AT_S = 30.0

ProgressFn = Callable[[str, float], Awaitable[None]]


class RebuildWatch:
    """What a rebuild tells whoever watches it (WATCHING IT). Every method is
    a no-op here; the bridge overrides them. None of them may fail a rebuild
    (only attempt_counts can have a first pass stopped early, EarlyStop):
    `_tell_watch` logs and swallows what they raise."""

    async def attempt_started(self, info: dict) -> bool:
        """An attempt's FAST-LIO2 and recorder are up and the player is next.
        `info`: attempt, rate, scans, bag_seconds, domain_id, kept_up_ratio,
        preview (SURVEY_REBUILD_PREVIEW). True when a preview now watches it."""
        return False

    async def attempt_progress(self, attempt: int, played_s: float) -> None:
        """Seconds of the recording played so far (every poll)."""

    async def attempt_ended(self, attempt: int) -> None:
        """The attempt's processes are being stopped, however it ended."""

    async def attempt_counts(self, attempt: int) -> Optional[Tuple[int, int]]:
        """(poses heard, scans played) of the running attempt, from a count
        that is fresh and old enough to judge; None when there is none (no
        preview, too early, a stale count). Only an early stop reads it."""
        return None

    async def attempt_finished(self, record: dict) -> None:
        """The attempt's record (rebuild.json's `attempts` entry)."""

    async def finished(self, record: dict) -> None:
        """The whole rebuild's record (rebuild.json), fresh or reused."""


# STOPPING A PASS EARLY. A first pass that has already missed more scans than
# the whole recording may miss cannot keep up however the rest goes, and
# playing it to the end only delays the slower pass. EARLY_STOP_MARGIN times
# the scans it may miss must be missing (a lag FAST-LIO2 could still work off
# is not a miss), for EARLY_STOP_HOLD_S, and not shrinking. Only the watch's
# live count can say so (RebuildWatch.attempt_counts); without one (the
# preview off, or the rebuild run by hand), a pass runs to its end as before.
# kept_up_ratio itself is not touched. And only while at least
# EARLY_STOP_MIN_LEFT_S of playing is left: less is not worth a stop.
#
# The live count is NOT the count a pass is judged on at its end: its poses
# are what the niced preview child heard, not what the recorder wrote, and its
# scans are play time x the average scan rate. Whether the two agree is not
# measured, so the stop is off unless RebuildOptions.early_stop
# (SURVEY_REBUILD_EARLY_STOP): the pass plays on and its record notes
# `would_stop_early` with the counts, to compare with its final ratio.
EARLY_STOP_MARGIN = 2.0
EARLY_STOP_HOLD_S = 30.0
EARLY_STOP_MIN_LEFT_S = 300.0


def beyond_recovery(poses: int, expected: int, scans: int, ratio: float,
                    margin: float = EARLY_STOP_MARGIN) -> bool:
    """True when `expected - poses` scans are missing so far and that is more
    than `margin` times what all `scans` may miss at `ratio`."""
    if scans <= 0:
        return False
    return (int(expected) - int(poses)) > margin * (1.0 - float(ratio)) * int(scans)


class EarlyStop:
    """Whether a running pass should be stopped: `update` with the watch's
    (poses, expected) and the time, True once it has been beyond recovery for
    EARLY_STOP_HOLD_S without the gap shrinking."""

    def __init__(self, scans: int, ratio: float) -> None:
        self.scans, self.ratio = int(scans), float(ratio)
        self._since: Optional[float] = None
        self._missing = 0
        self.last: Optional[Tuple[int, int]] = None

    def update(self, counts: Optional[Tuple[int, int]], now: float) -> bool:
        if not counts or not beyond_recovery(counts[0], counts[1], self.scans, self.ratio):
            self._since = None
            return False
        self.last = (int(counts[0]), int(counts[1]))
        missing = self.last[1] - self.last[0]
        if self._since is None or missing < self._missing:
            # First seen behind, or catching up: the hold starts again.
            self._since, self._missing = now, missing
            return False
        return now - self._since >= EARLY_STOP_HOLD_S


async def _tell_watch(watch: Optional[RebuildWatch], name: str, *args: Any) -> Any:
    if watch is None:
        return None
    try:
        return await getattr(watch, name)(*args)
    except asyncio.CancelledError:
        raise
    except Exception:  # noqa: BLE001 -- a preview never ends a rebuild
        logger.exception("survey rebuild: the watch's %s failed", name)
        return None


def _now() -> str:
    return datetime.now(timezone.utc).isoformat()


def node_name(survey_id: str) -> str:
    """THIS survey's rebuild node: a ROS node name (letters, digits, _)."""
    return NODE_PREFIX + (re.sub(r"[^A-Za-z0-9_]", "_", str(survey_id))[:64] or "survey")


def ros_env(base: Optional[Dict[str, str]], domain_id: int) -> Dict[str, str]:
    """The environment every rebuild process runs in: its own domain, this
    host only, no robot-link DDS config."""
    env = dict(os.environ if base is None else base)
    env.pop("CYCLONEDDS_URI", None)
    env["ROS_DOMAIN_ID"] = str(int(domain_id))
    env["ROS_LOCALHOST_ONLY"] = "1"
    env["RMW_IMPLEMENTATION"] = RMW
    return env


def prelude(domain_id: int) -> str:
    """Re-asserted after env.sh is sourced, so nothing it (or a future edit of
    it) sets can move the rebuild into another domain."""
    return ("export ROS_DOMAIN_ID={} ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION={}; "
            "unset CYCLONEDDS_URI; ".format(int(domain_id), RMW))


def _fmt_rate(rate: float) -> str:
    return "{:g}".format(float(rate))


@dataclass(frozen=True)
class Plan:
    """The commands of one rebuild. Every one runs as `bash -c '. env.sh;
    <prelude> exec <command>'`: ROS sourced the way the survey scripts source
    it, then exec, so the pid the bridge holds IS the ROS process. No `nice`
    anywhere."""
    survey_id: str
    survey_dir: Path
    bag_dir: Path
    bag_file: Path
    domain_id: int
    params_file: str
    env_script: Path = ENV_SCRIPT
    # (start, end) seconds from the bag's start; end None = to the end (A WINDOW).
    window: Window = None
    # A window with an end: the last header stamp (ns) a pose of the window may
    # carry -- keeping up counts only those, so the poses FAST-LIO2 makes in
    # the WINDOW_END_GRACE_S after the end cannot inflate it (window_cutoff_ns).
    poses_until_ns: Optional[int] = None

    @property
    def node(self) -> str:
        return node_name(self.survey_id)

    @property
    def out(self) -> Path:
        return sources.rebuild_dir(self.survey_dir, self.window)

    def play_wall_s(self, rate: float) -> Optional[float]:
        """With a window's end: the wall seconds after which the runner stops
        the player. None: the player ends by itself, at the bag's end."""
        if self.window is None or self.window[1] is None:
            return None
        return (float(self.window[1]) - float(self.window[0])) / float(rate) + WINDOW_END_GRACE_S

    @property
    def map_file(self) -> Path:
        return self.out / sources.REBUILD_MAP

    @property
    def odometry_dir(self) -> Path:
        return self.out / sources.REBUILD_ODOMETRY

    def fastlio(self) -> List[str]:
        return ["ros2", "run", "fast_lio", "fastlio_mapping", "--ros-args",
                "-r", "__node:={}".format(self.node),
                "--params-file", os.path.expanduser(self.params_file),
                "-p", "map_file_path:={}".format(self.map_file),
                "-p", "publish.dense_publish_en:=true"]

    def recorder(self) -> List[str]:
        return ["ros2", "bag", "record", "-s", "mcap", ODOM_TOPIC, "-o", str(self.odometry_dir)]

    def player(self, rate: float) -> List[str]:
        # The bag directory when rosbag2 finished it (metadata.yaml); else
        # the .mcap itself, which needs the storage named.
        if (self.bag_dir / "metadata.yaml").is_file():
            source = [str(self.bag_dir)]
        else:
            source = [str(self.bag_file), "-s", "mcap"]
        offset = ["--start-offset", sources.format_seconds(self.window[0])] if self.window else []
        return ["ros2", "bag", "play", *source, "--topics", LIDAR_TOPIC, IMU_TOPIC,
                "--rate", _fmt_rate(rate), *offset]

    def wrap(self, argv: List[str]) -> List[str]:
        line = ". {} >/dev/null 2>&1; {}exec {}".format(
            shlex.quote(str(self.env_script)), prelude(self.domain_id),
            " ".join(shlex.quote(a) for a in argv))
        return ["bash", "-c", line]

    def markers(self) -> Dict[str, Tuple[str, bool]]:
        """role -> (text its command line carries, match as a whole word?).
        The player's names the bag directory, or the .mcap inside it."""
        return {"fastlio": (self.node, True), "recorder": (str(self.odometry_dir), False),
                "player": (str(self.bag_dir), False)}


# --------------------------------------------------------------------------
# processes: spawning, signalling, finding ours
# --------------------------------------------------------------------------

class System:
    """The OS calls the rebuild makes; tests replace it with a fake."""

    async def spawn(self, argv: List[str], env: Dict[str, str], log_path: Path):
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with open(log_path, "ab") as log:
            return await asyncio.create_subprocess_exec(
                *argv, stdin=asyncio.subprocess.DEVNULL, stdout=log,
                stderr=asyncio.subprocess.STDOUT, env=env, start_new_session=True)

    def signal(self, pid: int, sig: int, group: bool = True) -> bool:
        """`sig` to the process group led by `pid` (each rebuild process
        leads its own), else to the process; False when it is gone."""
        if group and hasattr(os, "killpg"):
            try:
                os.killpg(pid, sig)
                return True
            except (ProcessLookupError, PermissionError):
                pass
            except OSError:
                pass
        try:
            os.kill(pid, sig)
            return True
        except (ProcessLookupError, PermissionError, OSError):
            return False

    def alive(self, pid: int) -> bool:
        try:
            os.kill(pid, 0)
        except (ProcessLookupError, OSError):
            return False
        return True

    def cmdline(self, pid: int) -> Optional[bytes]:
        try:
            with open("/proc/{}/cmdline".format(pid), "rb") as handle:
                return handle.read()
        except OSError:
            return None

    def pids(self) -> List[int]:
        try:
            return [int(e) for e in os.listdir("/proc") if e.isdigit()]
        except OSError:
            return []

    def niceness(self, pid: int) -> Optional[int]:
        """Field 19 of /proc/<pid>/stat; None where there is no /proc."""
        try:
            with open("/proc/{}/stat".format(pid), "rb") as handle:
                text = handle.read().decode("ascii", "replace")
            return int(text[text.rindex(")") + 2:].split()[16])
        except (OSError, ValueError, IndexError):
            return None


def _sig(name: str) -> int:
    return int(getattr(signal, name, signal.SIGTERM))


def matches(cmdline: Optional[bytes], marker: str, word: bool) -> bool:
    """Does a /proc cmdline carry `marker` -- as a whole word (`grep -aw`)
    for a node name, anywhere for a path?"""
    if not cmdline or not marker:
        return False
    text = cmdline.replace(b"\x00", b" ").decode("utf-8", "replace")
    if not word:
        return marker in text
    return re.search(r"(?<![A-Za-z0-9_]){}(?![A-Za-z0-9_])".format(re.escape(marker)), text) is not None


def node_pids(system: System, node: str) -> List[int]:
    """Every process whose command line names `node` as a word, but this one."""
    own = os.getpid()
    return [pid for pid in system.pids()
            if pid != own and matches(system.cmdline(pid), node, word=True)]


def _write_pids(out: Path, node: str, procs: Dict[str, Any], markers: Dict[str, Tuple[str, bool]]
                ) -> None:
    entries = [{"role": role, "pid": proc.pid, "marker": markers[role][0], "word": markers[role][1]}
               for role, proc in procs.items()]
    path = out / PIDS_FILE
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"node": node, "processes": entries}, indent=2), encoding="utf-8")
    os.replace(tmp, path)


async def stop_leftovers(survey_dir: Path, system: Optional[System] = None,
                         grace_s: float = LEFTOVER_STOP_S,
                         clock: Callable[[], float] = time.monotonic) -> List[int]:
    """Stop whatever a previous rebuild of THIS survey left running (a bridge
    that died mid-rebuild): the pids in pipeline/rebuild/pids.json whose
    command line still carries their marker, and any process naming this
    survey's rebuild node. Returns the pids signalled. Never raises.
    A window's rebuild (pipeline/rebuild-*/pids.json) is found the same way."""
    system = system or System()
    work = sources.work_dir(survey_dir)
    pid_files = [sources.rebuild_dir(survey_dir) / PIDS_FILE]
    try:
        pid_files += sorted(work.glob(sources.REBUILD + "-*/" + PIDS_FILE))
    except OSError:
        pass
    docs = []
    for path in pid_files:
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if isinstance(doc, dict):
            docs.append(doc)
    node = next((d.get("node") for d in docs if d.get("node")), None) or node_name(Path(survey_dir).name)
    ours: Dict[int, Tuple[str, bool]] = {}
    for entry in [e for d in docs for e in (d.get("processes") or [])]:
        try:
            pid = int(entry["pid"])
        except (KeyError, TypeError, ValueError):
            continue
        marker = (str(entry.get("marker") or ""), bool(entry.get("word")))
        if matches(system.cmdline(pid), *marker):
            ours[pid] = marker
    for pid in node_pids(system, node):
        ours.setdefault(pid, (node, True))
    if ours:
        logger.warning("survey rebuild: stopping %d process(es) a previous rebuild of %s left "
                       "running: %s", len(ours), Path(survey_dir).name, sorted(ours))
        for pid in ours:
            system.signal(pid, _sig("SIGINT"))
        deadline = clock() + grace_s
        while clock() < deadline and any(system.alive(p) for p in ours):
            await asyncio.sleep(0.2)
        for pid, marker in ours.items():
            # Only one still carrying what made it ours: never a reused pid.
            if system.alive(pid) and matches(system.cmdline(pid), *marker):
                system.signal(pid, _sig("SIGKILL"))
    for path in pid_files:
        try:
            path.unlink()
        except OSError:
            pass
    return sorted(ours)


async def _wait(proc, seconds: float) -> bool:
    """True once `proc` has exited, within `seconds`."""
    if proc.returncode is not None:
        return True
    try:
        await asyncio.wait_for(proc.wait(), seconds)
    except asyncio.TimeoutError:
        return False
    return True


async def _stop_all(procs: Dict[str, Any], system: System, node: str) -> None:
    """Player, recorder, FAST-LIO2, in that order, by their own pids; then
    anything still naming this node."""
    for role, sig, grace in (("player", "SIGINT", PLAYER_STOP_S),
                             ("recorder", "SIGINT", RECORDER_STOP_S),
                             ("fastlio", "SIGINT", FASTLIO_STOP_S)):
        proc = procs.get(role)
        if proc is None or proc.returncode is not None:
            continue
        system.signal(proc.pid, _sig(sig))
        if not await _wait(proc, grace):
            system.signal(proc.pid, _sig("SIGKILL"))
            await _wait(proc, 2.0)
    # `ros2 run` forwards the signal to fastlio_mapping and waits for it; one
    # that outlived its wrapper still names the node.
    for pid in node_pids(system, node):
        system.signal(pid, _sig("SIGKILL"), group=False)


# --------------------------------------------------------------------------
# counting
# --------------------------------------------------------------------------

async def bag_span(bag_dir: Path, bag_file: Path, survey_dir: Path) -> Tuple[int, float]:
    """(lidar scans, seconds) of the survey's bag: metadata.yaml when rosbag2
    wrote it, else read from the file (in a thread)."""
    scans = mcap_lite.metadata_counts(bag_dir).get(LIDAR_TOPIC)
    seconds = mcap_lite.metadata_duration_s(bag_dir)
    if scans is None or seconds is None:
        n, first, last = await asyncio.to_thread(mcap_lite.count_messages, bag_file, LIDAR_TOPIC)
        scans = n if scans is None else scans
        if seconds is None and first is not None and last is not None:
            seconds = (last - first) / 1e9
    if not seconds:
        try:
            doc = json.loads((Path(survey_dir) / "survey.json").read_text(encoding="utf-8"))
            seconds = float(doc.get("elapsed_s") or 0.0)
        except (OSError, ValueError, TypeError, AttributeError):
            seconds = 0.0
    return int(scans or 0), float(seconds or 0.0)


def check_window(bag_s: float, window: Window) -> None:
    """Refuse (PipelineRefused, REJECTED_MERGE_WINDOW) a window the bag cannot
    give: one starting before 0 or at/after the bag's end, ending at or before
    its start, or shorter than the gravity window plus a second (the gravity
    prior is read from the window's first GRAVITY_WINDOW_S, robot still).
    `bag_s` and the window are seconds from the bag's start; end None = the
    bag's end. Review Focus 3: called before anything is spawned."""
    if window is None:
        return
    start = float(window[0] or 0.0)
    end = None if window[1] is None else float(window[1])
    bag_s = float(bag_s)
    shortest = GRAVITY_WINDOW_S + 1.0

    def refuse(sentence: str) -> None:
        raise PipelineRefused(REJECTED_MERGE_WINDOW, sentence)

    if not all(map(_finite, (start, bag_s) + (() if end is None else (end,)))):
        refuse("the window's times are not numbers")
    if start < 0:
        refuse("the window starts before the recording ({:.1f} s)".format(start))
    if start >= bag_s:
        refuse("the window starts at {:.1f} s, but the recording is only {:.1f} s long".format(
            start, bag_s))
    if end is not None and end <= start:
        refuse("the window ends ({:.1f} s) before it starts ({:.1f} s)".format(end, start))
    length = min(end, bag_s) - start if end is not None else bag_s - start
    if length < shortest:
        refuse("the window is {:.1f} s long; it needs at least {:.0f} s (the robot standing still "
               "for {:.0f} s at its start, and more to rebuild)".format(length, shortest,
                                                                        GRAVITY_WINDOW_S))


def _finite(value: float) -> bool:
    return value == value and value not in (float("inf"), float("-inf"))


def window_scans(bag_file: Path, window: Window) -> Tuple[int, Optional[int]]:
    """(/livox/lidar scans the window plays, the bag's start in ns), by reading
    the file. The bag starts at its earliest message on ANY topic
    (mcap_lite.bag_start_ns, the one definition); a scan is in the window by its receive time
    (log_time), which is what the player schedules on. Blocking: call it in a
    thread."""
    scans, first, _cutoff = scan_window(bag_file, window)
    return scans, first


# A pose of the window's last scan is stamped at that scan's END, about one
# scan period after its header: half a period (10 Hz) of room past the cutoff.
POSE_CUTOFF_SLACK_NS = 50_000_000


def scan_window(bag_file: Path, window: Window) -> Tuple[int, Optional[int], Optional[int]]:
    """window_scans' two numbers and the window's pose cutoff: the header stamp
    (ns) of the first scan received at or after the window's end, plus
    POSE_CUTOFF_SLACK_NS -- FAST-LIO2 stamps a pose on the header clock, and no
    pose of a scan inside the window is stamped later. None without an end, or
    when no scan lies past it (or its header cannot be read). Blocking."""
    times: List[Tuple[int, bytes]] = []
    # The bag's start has ONE definition (mcap_lite.bag_start_ns), shared with
    # the original take's path_t0_bag_s, so a window the console gives in bag
    # seconds is cut where the console meant.
    first = mcap_lite.bag_start_ns(bag_file)
    with open(bag_file, "rb") as handle:
        for _schema, _channel, message in mcap_lite.Reader(handle).iter_messages(topics=[LIDAR_TOPIC]):
            times.append((message.log_time, message.data[:16]))
    if first is None or window is None:
        return len(times), first, None
    lo = first + int(round(float(window[0] or 0.0) * 1e9))
    hi = None if window[1] is None else first + int(round(float(window[1]) * 1e9))
    scans = sum(1 for t, _ in times if t >= lo and (hi is None or t < hi))
    cutoff = None
    if hi is not None:
        later = [(t, head) for t, head in times if t >= hi]
        if later:
            try:
                cutoff = legs_check.header_stamp(bytes(min(later)[1])) + POSE_CUTOFF_SLACK_NS
            except (ValueError, struct.error):
                cutoff = None
    return scans, first, cutoff


def window_from_header_clock(t_s: float, epoch_ns: int, clock_offset_s: float,
                             bag_start_ns: int) -> float:
    """A time on the lidar-header (recording) clock -- merge_seed's t0: seconds
    since Recording.epoch_ns, the first lidar header -- as seconds from the
    bag's start, the window's clock. A header is received `clock_offset_s`
    after its stamp (Recording.clock_offset_s); `bag_start_ns` is window_scans'
    second value."""
    return (int(epoch_ns) + float(t_s) * 1e9 + float(clock_offset_s) * 1e9 - int(bag_start_ns)) / 1e9


def _poses_until(odometry_dir: Path, until_ns: int) -> int:
    """/Odometry messages stamped at or before `until_ns` (header clock). One
    whose stamp cannot be read is counted: it cannot be shown to lie past the
    end, and a recording of unreadable poses is judged as before. Blocking."""
    total = 0
    for path in mcap_lite.bag_files(odometry_dir):
        with open(path, "rb") as handle:
            for _s, _c, message in mcap_lite.Reader(handle).iter_messages(topics=[ODOM_TOPIC]):
                try:
                    stamp = legs_check.header_stamp(bytes(message.data[:16]))
                except (ValueError, struct.error):
                    total += 1
                    continue
                total += stamp <= until_ns
    return total


async def count_poses(odometry_dir: Path, until_ns: Optional[int] = None) -> int:
    """The rebuild's /Odometry messages: metadata.yaml (written when the
    recorder stopped cleanly), else read from the .mcap (in a thread).
    `until_ns` (a window with an end, Plan.poses_until_ns): only those stamped
    at or before it, read from the .mcap."""
    if until_ns is not None:
        try:
            return await asyncio.to_thread(_poses_until, odometry_dir, int(until_ns))
        except (OSError, mcap_lite.McapError):
            return 0
    counted = mcap_lite.metadata_counts(odometry_dir).get(ODOM_TOPIC)
    if counted is not None:
        return int(counted)
    try:
        files = mcap_lite.bag_files(odometry_dir)
    except mcap_lite.McapError:
        return 0
    total = 0
    for path in files:
        try:
            n, _, _ = await asyncio.to_thread(mcap_lite.count_messages, path, ODOM_TOPIC)
        except (OSError, mcap_lite.McapError):
            continue
        total += n
    return total


# --------------------------------------------------------------------------
# one attempt
# --------------------------------------------------------------------------

async def _recorder_ready(log_path: Path, procs: Dict[str, Any], clock, wait_s: float) -> None:
    start = clock()
    while clock() - start < wait_s:
        if any(p.returncode is not None for p in procs.values()):
            return
        if clock() - start >= RECORDER_MIN_WAIT_S:
            try:
                if RECORDER_READY_TEXT in log_path.read_text(encoding="utf-8", errors="replace"):
                    return
            except OSError:
                pass
        await asyncio.sleep(0.2)


def _clear(path: Path) -> None:
    if path.is_dir():
        shutil.rmtree(path, ignore_errors=True)
    elif path.exists():
        path.unlink()


async def run_attempt(plan: Plan, options: RebuildOptions, rate: float, number: int, scans: int,
                      bag_seconds: float, report: ProgressFn, system: System,
                      env: Optional[Dict[str, str]] = None,
                      clock: Callable[[], float] = time.monotonic,
                      recorder_wait_s: float = RECORDER_READY_S,
                      settle_s: float = SETTLE_AFTER_PLAY_S,
                      save=save_fastlio_map, poll_s: float = POLL_S,
                      watch: Optional[RebuildWatch] = None,
                      stop_at_s: Optional[float] = None) -> dict:
    """One replay at `rate`; of the recording's first `stop_at_s` seconds only
    when that is given (THE BREAK: the player is stopped there, `scans` and
    `bag_seconds` are that part's). Returns its record: rate, poses, scans, ratio,
    kept_up, wall_s, problem (None, or what went wrong), `retry` (it ran to
    the end, or ran out of time, but fell behind: a slower run may keep up)
    and `preview` (a preview map watched it)."""
    out = plan.out
    out.mkdir(parents=True, exist_ok=True)
    _clear(plan.map_file)
    _clear(plan.odometry_dir)
    renv = ros_env(env, plan.domain_id)
    started = clock()
    timeout_s = options.attempt_timeout_s(bag_seconds, rate)
    stage = STAGE_REBUILD if number == 1 else STAGE_REBUILD_AGAIN
    lo, hi = (0.0, FIRST_ATTEMPT_SHARE) if number == 1 else (FIRST_ATTEMPT_SHARE, 1.0)
    record: Dict[str, Any] = {"attempt": number, "rate": float(rate), "scans": scans, "poses": 0,
                              "ratio": 0.0, "kept_up": False, "problem": None, "retry": False,
                              "preview": False, "timeout_s": round(timeout_s, 1), "started_at": _now()}
    procs: Dict[str, Any] = {}
    markers = plan.markers()
    logs = {role: out / "{}-{}.log".format(role, number) for role in ("fastlio", "recorder", "player")}
    problem: Optional[str] = None
    retry = False
    cut_here = False
    if stop_at_s is not None:
        record["stop_at_s"] = round(float(stop_at_s), 1)
    try:
        procs["fastlio"] = await system.spawn(plan.wrap(plan.fastlio()), renv, logs["fastlio"])
        procs["recorder"] = await system.spawn(plan.wrap(plan.recorder()), renv, logs["recorder"])
        _write_pids(out, plan.node, procs, markers)
        await _recorder_ready(logs["recorder"], procs, clock, recorder_wait_s)
        if procs["fastlio"].returncode is not None:
            problem = "FAST-LIO2 did not start (exit {}; see {})".format(
                procs["fastlio"].returncode, logs["fastlio"])
        elif procs["recorder"].returncode is not None:
            problem = "the /Odometry recorder did not start (exit {}; see {})".format(
                procs["recorder"].returncode, logs["recorder"])
        else:
            # Before the player: the preview levels its map from the first IMU samples.
            record["preview"] = bool(await _tell_watch(watch, "attempt_started", {
                "attempt": number, "rate": float(rate), "scans": scans,
                "bag_seconds": float(bag_seconds), "domain_id": plan.domain_id,
                "kept_up_ratio": float(options.kept_up_ratio), "preview": bool(options.preview)}))
            procs["player"] = await system.spawn(plan.wrap(plan.player(rate)), renv, logs["player"])
            _write_pids(out, plan.node, procs, markers)
            record["nice"] = {role: system.niceness(p.pid) for role, p in procs.items()}
            played_from = clock()
            play_wall_s = plan.play_wall_s(rate)
            stopped_at_end = False
            # Only a first pass with a slower one to follow, over the whole
            # recording, may be stopped early.
            early = (EarlyStop(scans, options.kept_up_ratio)
                     if options.retry and number == 1 and stop_at_s is None
                     and play_wall_s is None else None)
            total_min = max(bag_seconds / 60.0, 0.0)
            await report("{} (0 of {:.0f} min)".format(stage, total_min), lo)
            while True:
                wait_s = poll_s
                if play_wall_s is not None:
                    left = play_wall_s - (clock() - played_from)
                    if left <= 0:
                        # The window's end: stop the player; the play is finished.
                        system.signal(procs["player"].pid, _sig("SIGINT"))
                        if not await _wait(procs["player"], PLAYER_STOP_S):
                            system.signal(procs["player"].pid, _sig("SIGKILL"))
                            await _wait(procs["player"], 2.0)
                        stopped_at_end = True
                        break
                    wait_s = min(poll_s, left)
                if await _wait(procs["player"], wait_s):
                    break
                if procs["fastlio"].returncode is not None:
                    problem = "FAST-LIO2 stopped during the rebuild (exit {}; see {})".format(
                        procs["fastlio"].returncode, logs["fastlio"])
                    break
                elapsed = clock() - played_from
                if stop_at_s is not None and elapsed * rate >= stop_at_s:
                    # The clock started before the player had opened the bag,
                    # so this stops a little early: the safe side of a break.
                    system.signal(procs["player"].pid, _sig("SIGINT"))
                    if not await _wait(procs["player"], PLAYER_STOP_S):
                        system.signal(procs["player"].pid, _sig("SIGKILL"))
                        await _wait(procs["player"], 2.0)
                    cut_here = True
                    break
                if clock() - started > timeout_s:
                    problem = "the rebuild did not finish in {:.0f} min".format(timeout_s / 60)
                    retry = True
                    break
                played = min(elapsed * rate, bag_seconds) if bag_seconds > 0 else 0.0
                fraction = played / bag_seconds if bag_seconds > 0 else 0.0
                await _tell_watch(watch, "attempt_progress", number, played)
                await report("{} ({:.0f} of {:.0f} min)".format(stage, played / 60.0, total_min),
                             lo + (hi - lo) * min(fraction, 1.0))
                left_s = (bag_seconds - played) / rate if bag_seconds > 0 else 0.0
                if (early is not None and left_s >= EARLY_STOP_MIN_LEFT_S and early.update(
                        await _tell_watch(watch, "attempt_counts", number), clock())):
                    heard, expected = early.last
                    if not options.early_stop:
                        # Noted once, and the pass plays on.
                        record["would_stop_early"] = {
                            "poses": heard, "scans": expected, "played_s": round(played, 1)}
                        early = None
                        continue
                    system.signal(procs["player"].pid, _sig("SIGINT"))
                    if not await _wait(procs["player"], PLAYER_STOP_S):
                        system.signal(procs["player"].pid, _sig("SIGKILL"))
                        await _wait(procs["player"], 2.0)
                    problem = ("the rebuild fell too far behind to keep up ({:,} poses for {:,} "
                               "scans after {:.0f} min); stopped early".format(
                                   heard, expected, played / 60.0))
                    retry = True
                    record["stopped_early"] = True
                    break
            if (problem is None and not cut_here and not stopped_at_end
                    and procs["player"].returncode not in (0, None)):
                problem = "ros2 bag play failed (exit {}; see {})".format(
                    procs["player"].returncode, logs["player"])
            if problem is None:
                await asyncio.sleep(settle_s)
                if procs["fastlio"].returncode is not None:
                    problem = "FAST-LIO2 stopped at the end of the rebuild (exit {}; see {})".format(
                        procs["fastlio"].returncode, logs["fastlio"])
            if problem is None:
                await report(STAGE_REBUILD_SAVE, hi)
                try:
                    record["map_bytes"] = await save(
                        plan.map_file, timeout_s=MAP_SAVE_TIMEOUT_S, env_script=plan.env_script,
                        prelude=prelude(plan.domain_id), env=renv)
                except PipelineError as error:
                    problem = "the rebuilt map was not saved: {}".format(error)
    finally:
        if record["preview"]:
            await _tell_watch(watch, "attempt_ended", number)
        await _stop_all(procs, system, plan.node)
        try:
            (out / PIDS_FILE).unlink()
        except OSError:
            pass
    poses = await count_poses(plan.odometry_dir, plan.poses_until_ns)
    ratio = poses / scans if scans > 0 else 0.0
    kept_up = problem is None and ratio >= options.kept_up_ratio
    if problem is None and not kept_up:
        retry = True
    record.update({"poses": poses, "ratio": round(ratio, 4), "kept_up": kept_up,
                   "problem": problem, "retry": retry and not kept_up,
                   "wall_s": round(clock() - started, 1), "finished_at": _now()})
    await _tell_watch(watch, "attempt_finished", dict(record))
    return record


# --------------------------------------------------------------------------
# the whole stage
# --------------------------------------------------------------------------

# --------------------------------------------------------------------------
# the legs
# --------------------------------------------------------------------------

def _legs_line(check: "legs_check.Check") -> str:
    if not check.available:
        return "not checked ({})".format(check.why)
    if check.agrees:
        return "agrees (median {:.2f} m, worst {:.2f} m per {:.0f} s; leg scale {:.3f})".format(
            check.median_m, check.max_m, legs_check.WINDOW_S, check.scale)
    return "DISAGREES for {:.0f} s in {} place(s), by up to {:.1f} m".format(
        check.flagged_s, len(check.stretches), max(s["max_m"] for s in check.stretches))


def _choose_attempt(attempts: List[dict]) -> dict:
    """The attempt to use: of those that kept up, the one that disagrees with
    the legs for the fewest seconds (the later on a tie); else the last."""
    kept = [a for a in attempts if a.get("kept_up")]
    if not kept:
        return attempts[-1]

    def flagged(a: dict) -> float:
        legs = a.get("legs") or {}
        return float(legs.get("flagged_s") or 0.0) if legs.get("available") else 0.0
    return min(kept, key=lambda a: (flagged(a), -int(a["attempt"])))


class _Legs:
    """The legs check across a rebuild's attempts: reads the bag once."""

    def __init__(self, bag_file: Path, plan: Plan, enabled: bool = True):
        self.bag_file, self.plan, self.enabled = Path(bag_file), plan, enabled
        self.recording: Optional[legs_check.Recording] = None
        self.read_error: Optional[str] = None
        self.checks: Dict[int, legs_check.Check] = {}
        self.live: Optional[legs_check.Check] = None

    async def live_break(self) -> Optional[Dict[str, Any]]:
        """Where the LIVE path ran away (legs_check.find_break), or None. Read
        before the first attempt: what broke FAST-LIO2 live is in the recording
        and breaks the replay at the same place (2026-12-15: both left the
        building 49:30 in), so the replay stops short of it. Needs no legs;
        with them, the break is put where the two first disagreed."""
        recording = await self._recording()
        if recording is None or len(recording.live) < 2:
            return None
        if self.enabled and recording.legs is not None:
            self.live = await asyncio.to_thread(legs_check.compare, recording.live, recording, "live")
        return await asyncio.to_thread(legs_check.find_break, recording.live, self.live)

    async def _recording(self) -> Optional[legs_check.Recording]:
        if self.recording is None and self.read_error is None:
            try:
                self.recording = await asyncio.to_thread(legs_check.read_recording, self.bag_file)
            except (OSError, mcap_lite.McapError, ValueError) as error:
                self.read_error = "the legs could not be read from the recording: {}".format(error)
        return self.recording

    def _off(self) -> Optional[legs_check.Check]:
        if not self.enabled:
            return legs_check.unavailable("the legs check is turned off (SURVEY_LEGS_CHECK=0)")
        return None

    async def check_attempt(self, number: int) -> legs_check.Check:
        off = self._off()
        if off is not None:
            return off
        recording = await self._recording()
        if recording is None:
            return legs_check.unavailable(self.read_error or "no recording")
        try:
            poses = await asyncio.to_thread(legs_check.read_odometry, self.plan.odometry_dir)
        except (OSError, mcap_lite.McapError) as error:
            return legs_check.unavailable("the rebuilt path could not be read: {}".format(error))
        check = legs_check.compare(poses, recording, "rebuild attempt {}".format(number))
        self.checks[number] = check
        legs_check.save(self.plan.out / "legs-{}.json".format(number), check)
        return check

    def _aside(self, number: int) -> Tuple[Path, Path]:
        return (self.plan.out / "map-attempt{}.pcd".format(number),
                self.plan.out / "{}-attempt{}".format(sources.REBUILD_ODOMETRY, number))

    def stash(self, number: int) -> None:
        """Keep attempt `number`'s map and path aside: the next attempt clears them."""
        map_aside, odom_aside = self._aside(number)
        for src, dst in ((self.plan.map_file, map_aside), (self.plan.odometry_dir, odom_aside)):
            _clear(dst)
            if src.exists():
                os.replace(src, dst)

    def restore(self, number: int) -> None:
        """Put attempt `number`'s map and path back where sources.py reads them."""
        map_aside, odom_aside = self._aside(number)
        for src, dst in ((map_aside, self.plan.map_file), (odom_aside, self.plan.odometry_dir)):
            if src.exists():
                _clear(dst)
                os.replace(src, dst)

    def discard_aside(self) -> None:
        for number in (1, 2):
            for path in self._aside(number):
                _clear(path)

    async def finish(self, record: dict, used: Optional[dict]) -> None:
        """record["legs"] for the path the pipeline will use (`used`, an
        attempt; None = the live one), the live path's for comparison, and
        record["legs_warning"]."""
        self.discard_aside()
        off = self._off()
        if off is not None:
            record["legs"] = {"used": off.summary(), "file": None, "live": None}
            record["legs_warning"] = None
            return
        recording = await self._recording()
        live = None
        if recording is not None and recording.legs is not None and len(recording.live) >= 2:
            live = self.live or await asyncio.to_thread(
                legs_check.compare, recording.live, recording, "live")
            legs_check.save(self.plan.out / "legs-live.json", live)
        if used is not None:
            chosen = self.checks.get(int(used["attempt"]))
            name = "legs-{}.json".format(used["attempt"])
            what = "the rebuilt map's path"
        else:
            chosen, name, what = live, "legs-live.json", "the live map's path"
        if chosen is None:
            chosen = legs_check.unavailable(
                self.read_error or (recording.why_not if recording is not None else None)
                or "not checked")
        record["legs"] = {"used": chosen.summary(), "file": name if chosen.available else None,
                          "live": live.summary() if live is not None else None}
        record["legs_warning"] = legs_check.describe(chosen, what)
        if record["legs_warning"]:
            _log_line(self.plan.survey_dir, "WARNING (legs): " + record["legs_warning"])


@dataclass
class RebuildOutcome:
    """`used` is "rebuild" or "live". `warning` is for the operator (a
    fallback); `note` is the short form runner.py adds to the later stages'
    text. `record` is rebuild.json. `stop` (a window only, A WINDOW): why
    nothing may be uploaded from it, in plain words; None = go on."""
    used: str
    warning: Optional[str]
    note: Optional[str]
    record: dict
    stop: Optional[str] = None


def _bag_fingerprint(bag_file: Path) -> List[Any]:
    st = Path(bag_file).stat()
    return [Path(bag_file).name, st.st_size, int(st.st_mtime)]


def _log_line(survey_dir: Path, text: str) -> None:
    logger.info("survey rebuild %s: %s", Path(survey_dir).name, text)
    path = sources.work_dir(survey_dir) / "pipeline.log"
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "a", encoding="utf-8") as log:
            log.write("[rebuild {}] {}\n".format(_now(), text))
    except OSError:
        pass


def _outcome(record: dict) -> RebuildOutcome:
    return RebuildOutcome(used=record.get("used", sources.LIVE), warning=record.get("warning"),
                          note=record.get("note"), record=record, stop=record.get("stopped"))


def _why_behind(attempt: dict, threshold: float) -> str:
    return ("FAST-LIO2 replaying the recording at rate {} made {:,} poses for {:,} scans "
            "({:.1%}; it must reach {:.0%})".format(_fmt_rate(attempt["rate"]), attempt["poses"],
                                                     attempt["scans"], attempt["ratio"], threshold))


def _window_stop(window: Window, why: str) -> str:
    return ("the window {} of the recording was not rebuilt ({}), so nothing was uploaded; the "
            "live map is the whole survey's and is never used for a window".format(
                sources.window_label(window), why))


def _window_verdict(record: dict, window: Window) -> None:
    """A window's warning and `stopped` (A WINDOW): never the live map, and a
    path the legs flag is not uploaded (spec sec. 9: the tail may diverge
    again at the same spot)."""
    if record["used"] != sources.REBUILT:
        record["stopped"] = record["warning"] = _window_stop(window, record["why"])
        return
    legs = (record.get("legs") or {}).get("used") or {}
    if legs.get("available") and not legs.get("agrees"):
        record["stopped"] = record["warning"] = (
            "{}. Nothing was uploaded from this window: move its start past that place, or walk "
            "the ground there again".format(record.get("legs_warning") or
                                            "The window's path disagrees with the legs"))
    else:
        record["stopped"] = None
        record["warning"] = record.get("legs_warning")


def _nice_now() -> Optional[int]:
    try:
        return os.nice(0) if hasattr(os, "nice") else None
    except OSError:
        return None


def operator_stop_s(params: Optional[dict]) -> Optional[float]:
    """The operator's "rebuild only up to here" (params["stop_at_s"], seconds into
    the recording), or None. Refuses nonsense rather than guessing."""
    value = (params or {}).get("stop_at_s")
    if value is None:
        return None
    try:
        stop = float(value)
    except (TypeError, ValueError):
        raise PipelineError("stop_at_s must be seconds into the recording, not {!r}".format(value)) from None
    if not (math.isfinite(stop) and stop >= MIN_STOP_AT_S):
        raise PipelineError("stop_at_s must be at least {:.0f} s into the recording".format(MIN_STOP_AT_S))
    return round(stop, 1)


async def rebuild_survey(survey_dir: Path, params: Optional[dict], config: PipelineConfig,
                         report: Optional[ProgressFn] = None, *, fresh: bool = False,
                         system: Optional[System] = None, env: Optional[Dict[str, str]] = None,
                         clock: Callable[[], float] = time.monotonic,
                         recorder_wait_s: float = RECORDER_READY_S,
                         settle_s: float = SETTLE_AFTER_PLAY_S,
                         save=save_fastlio_map, poll_s: float = POLL_S,
                         watch: Optional[RebuildWatch] = None,
                         window: Window = None) -> RebuildOutcome:
    """Rebuild `survey_dir`'s map and path from its bag, decide whether the
    pipeline uses them, and write pipeline/rebuild/rebuild.json. Never raises
    for a failed rebuild: the outcome is the live map then, with a warning.
    `report(stage, fraction)` gets the rebuild's own 0..1 (async); `watch`
    hears each attempt as it goes (WATCHING IT).

    `window` = (start, end): seconds from the BAG'S START (the clock of
    `ros2 bag play --start-offset`, not the lidar-header clock; see A WINDOW
    and window_from_header_clock), end None = to the end. It is rebuilt into
    its own folder and record, even with SURVEY_REBUILD=0 (it was asked for),
    and raises PipelineRefused (REJECTED_MERGE_WINDOW) before anything starts
    for a window the bag cannot give. A window never falls back to the live
    map: see RebuildOutcome.stop."""
    survey_dir = Path(survey_dir)
    options = config.rebuild
    system = system or System()
    params = dict(params or {})
    survey_id = str(params.get("survey_id") or survey_dir.name)
    if window is not None:
        window = (float(window[0] or 0.0), None if window[1] is None else float(window[1]))

    async def tell(stage: str, fraction: float) -> None:
        if report is None:
            return
        try:
            await report(stage, max(0.0, min(1.0, fraction)))
        except Exception:  # noqa: BLE001 -- progress never ends a rebuild
            logger.exception("survey rebuild: the progress callback failed")

    record: Dict[str, Any] = {"survey_id": survey_id, "node": node_name(survey_id),
                              "domain_id": int(options.domain_id), "localhost_only": True,
                              "params_file": options.params_file,
                              "kept_up_ratio": float(options.kept_up_ratio),
                              "started_at": _now(), "bridge_nice": _nice_now(), "attempts": []}
    if window is not None:
        record["window"] = list(window)

    def write(rec: dict) -> None:
        sources.write_record(survey_dir, rec, window)

    if not options.enabled and window is None:
        record.update({"used": sources.LIVE, "disabled": True, "finished_at": _now(),
                       "why": "rebuilding the map is turned off (SURVEY_REBUILD=0)",
                       "warning": None, "note": None})
        write(record)
        return _outcome(record)
    try:
        bag_dir, bag_file = sources.find_lidar_bag(survey_dir)
    except PipelineError as error:
        record.update({"used": sources.LIVE, "finished_at": _now(), "why": str(error),
                       "warning": None, "note": None})
        if window is not None:
            record["stopped"] = record["warning"] = _window_stop(window, str(error))
        write(record)
        return _outcome(record)
    span: Optional[Tuple[int, float]] = None
    if window is not None:
        # Review Focus 3: refused before anything is spawned or written.
        span = await bag_span(bag_dir, bag_file, survey_dir)
        check_window(span[1], window)
    fingerprint = _bag_fingerprint(bag_file)
    previous = sources.read_record(survey_dir, window)
    stop_asked = operator_stop_s(params)
    if stop_asked is not None and window is not None:
        # stop_at_s counts from the recording's start, a window's scans from its own.
        raise PipelineError("stop_at_s cannot be combined with a window")
    if (not fresh and previous and previous.get("finished_at") and not previous.get("disabled")
            and previous.get("bag") == fingerprint
            and (previous.get("stopped_before") or {}).get("stop_at_s") == stop_asked):
        _log_line(survey_dir, "already done ({}): {}".format(previous.get("used"), previous.get("why")))
        await _tell_watch(watch, "finished", dict(previous))
        return _outcome(previous)
    record["bag"] = fingerprint
    await stop_leftovers(survey_dir, system)
    if fresh:
        _clear(sources.rebuild_dir(survey_dir, window))
    plan = Plan(survey_id=survey_id, survey_dir=survey_dir, bag_dir=bag_dir, bag_file=bag_file,
                domain_id=int(options.domain_id), params_file=options.params_file, window=window)
    started = clock()
    with retention.Running(survey_dir):
        try:
            await tell(STAGE_REBUILD, 0.0)
            scans, seconds = span or await bag_span(bag_dir, bag_file, survey_dir)
            what = "the recording"
            if window is not None:
                # Keeping up is judged on the window's own scans (spec sec. 9).
                record.update({"recording_scans": scans, "recording_seconds": round(seconds, 1)})
                scans, bag_start, cutoff = await asyncio.to_thread(scan_window, bag_file, window)
                seconds = (min(window[1], seconds) if window[1] is not None else seconds) - window[0]
                record["bag_start_ns"] = bag_start
                record["poses_until_ns"] = cutoff
                plan = dataclasses.replace(plan, poses_until_ns=cutoff)
                what = "the window {} of the recording".format(sources.window_label(window))
            record.update({"scans": scans, "bag_seconds": round(seconds, 1)})
            _log_line(survey_dir, "FAST-LIO2 on {} of {} ({:,} scans, {:.1f} min) as {} in ROS domain "
                      "{} (localhost only)".format(what, bag_file, scans, seconds / 60, plan.node,
                                                   plan.domain_id))
            if scans <= 0:
                raise PipelineError("{} has no lidar scans to rebuild from".format(what))
            rate = float(options.rate)
            legs = _Legs(bag_file, plan, enabled=options.legs_check)
            # A WINDOW is not cut at the live path's break: the live path is the
            # whole survey's (the one that went wrong), its break times count
            # from the survey's start, and a tail window is the recovery from
            # that break -- it is judged on its own path (_window_verdict).
            cut = None
            if window is None:
                await tell(STAGE_BREAK_CHECK, 0.0)
                cut = await legs.live_break()
            stop_at_s: Optional[float] = None
            if stop_asked is not None and (cut is None or stop_asked < float(cut["cut_s"])):
                # THE OPERATOR'S STOP (2026-12-16): replay only the walk before
                # this moment, e.g. just before the robot took the stairs to
                # another storey -- the floor is mapped alone, and the stairs
                # stay in the recording (and its own path) to place the floors.
                # Not a break: nothing went wrong, so no break warning.
                cut = None
                if stop_asked < seconds:
                    stop_at_s = stop_asked
                    whole = scans
                    scans = max(int(scans * max(stop_at_s - CUT_START_SLACK_S, 1.0) / seconds), 1)
                    record["stopped_before"] = {"stop_at_s": stop_asked, "at": legs_check._mmss(stop_asked),
                                                "whole_scans": whole,
                                                "whole_seconds": round(seconds, 1)}
                    record.update({"scans": scans, "bag_seconds": round(stop_at_s, 1)})
                    seconds = stop_at_s
                    _log_line(survey_dir, "rebuilding only the first {} of the survey, as asked "
                              "({:,} of {:,} scans)".format(legs_check._mmss(stop_at_s), scans, whole))
                else:
                    record["stopped_before"] = {"stop_at_s": stop_asked, "at": legs_check._mmss(stop_asked),
                                                "note": "after the recording's end: all of it"}
            if cut is not None and seconds > 0:
                # THE BREAK: replay only what came before it. The expected
                # scans leave out CUT_START_SLACK_S, which the player spends
                # opening the bag while the clock that stops it already runs.
                stop_at_s = float(cut["cut_s"])
                whole = scans
                scans = max(int(scans * max(stop_at_s - CUT_START_SLACK_S, 1.0) / seconds), 1)
                record["cut"] = dict(cut, whole_scans=whole, whole_seconds=round(seconds, 1))
                record.update({"scans": scans, "bag_seconds": round(stop_at_s, 1)})
                seconds = stop_at_s
                _log_line(survey_dir, "the live path broke {} into the survey ({:.0f} m/s and "
                          "never back): rebuilding only the first {:.1f} min ({:,} of {:,} "
                          "scans)".format(cut["at"], cut["speed_mps"], stop_at_s / 60, scans, whole))
            # One pass, or a second at half the rate (RebuildOptions.retry; a
            # survey that chose a single pass, 0.0.63, runs only the first).
            for number in ((1, 2) if options.retry else (1,)):
                attempt = await run_attempt(plan, options, rate, number, scans, seconds, tell, system,
                                            env=env, clock=clock, recorder_wait_s=recorder_wait_s,
                                            settle_s=settle_s, save=save, poll_s=poll_s, watch=watch,
                                            stop_at_s=stop_at_s)
                record["attempts"].append(attempt)
                _log_line(survey_dir, "attempt {} at rate {}: {:,} poses for {:,} scans ({:.1%}), "
                          "{}, {:.0f} s{}".format(
                              number, _fmt_rate(rate), attempt["poses"], scans, attempt["ratio"],
                              "kept up" if attempt["kept_up"] else "did NOT keep up",
                              attempt["wall_s"],
                              "; " + attempt["problem"] if attempt["problem"] else ""))
                slipped = False
                if attempt["kept_up"]:
                    await tell(STAGE_LEGS_CHECK, FIRST_ATTEMPT_SHARE if number == 1 else 1.0)
                    check = await legs.check_attempt(number)
                    attempt["legs"] = check.summary()
                    slipped = check.available and not check.agrees
                    _log_line(survey_dir, "attempt {} against the legs: {}".format(
                        number, _legs_line(check)))
                if number == 2:
                    break
                if slipped:
                    if not options.retry:
                        # A single pass: nothing follows to clear this map, and
                        # set aside it would be deleted at the end (finish ->
                        # discard_aside) while rebuild.json still says "used:
                        # rebuild" -- the pipeline then fell back to the live
                        # map without saying so, the whole replay wasted.
                        break
                    # A slide in the rebuild: keep this attempt aside, try once more slower.
                    legs.stash(number)
                elif attempt["kept_up"] or not attempt["retry"]:
                    break
                rate = rate / 2.0
            last = _choose_attempt(record["attempts"])
            if last is not record["attempts"][-1]:
                legs.restore(last["attempt"])
            record.update({"rate": last["rate"], "poses": last["poses"], "kept_up": last["kept_up"]})
            if last["kept_up"]:
                record.update({"used": sources.REBUILT, "map": sources.REBUILD_MAP,
                               "odometry": sources.REBUILD_ODOMETRY, "warning": None, "note": None,
                               "used_attempt": last["attempt"],
                               "why": "FAST-LIO2 replaying the recording kept up: {:,} poses for "
                                      "{:,} scans ({:.1%}) at rate {}".format(
                                          last["poses"], scans, last["ratio"],
                                          _fmt_rate(last["rate"]))})
                await legs.finish(record, last)
            else:
                why = last["problem"] or _why_behind(last, options.kept_up_ratio)
                behind = last["problem"] is None or last["retry"]
                record.update({"used": sources.LIVE, "why": why,
                               "note": "with the live map: the rebuild {}".format(
                                   "could not keep up" if behind else "failed")})
                await legs.finish(record, None)
        except asyncio.CancelledError:
            record.update({"used": sources.LIVE, "cancelled": True, "warning": None, "note": None,
                           "why": "the rebuild was stopped before it finished"})
            record["wall_s"] = round(clock() - started, 1)
            write(record)
            _log_line(survey_dir, "stopped before it finished")
            raise
        except Exception as error:  # noqa: BLE001 -- the live map is the fallback
            logger.exception("survey rebuild failed")
            record.update({"used": sources.LIVE, "why": "the rebuild failed: {}".format(error),
                           "note": "with the live map: the rebuild failed"})
        if window is not None:
            _window_verdict(record, window)
        elif record["used"] == sources.LIVE:
            record["warning"] = (
                "the map was not rebuilt from the recording ({}), so it is the map FAST-LIO2 made "
                "live during the survey. If the robot was overloaded then, that map can be doubled "
                "or bent: check it before you activate it".format(record["why"]))
            if record.get("legs_warning"):
                record["warning"] += ". " + record["legs_warning"]
        elif record.get("legs_warning"):
            record["warning"] = record["legs_warning"]
        if record.get("cut") and record["used"] == sources.REBUILT:
            broke = legs_check.describe_break(record["cut"], kept=True)
            record["warning"] = broke + (". " + record["warning"] if record.get("warning") else "")
        record["wall_s"] = round(clock() - started, 1)
        record["finished_at"] = _now()
        write(record)
    if window is not None:
        _log_line(survey_dir, "window {}: {}".format(
            sources.window_name(window), "STOPPED, nothing to upload" if record.get("stopped")
            else "rebuilt"))
    else:
        _log_line(survey_dir, "uses the {} map: {}".format(record["used"], record["why"]))
    if record.get("warning"):
        _log_line(survey_dir, "WARNING: " + record["warning"])
    await _tell_watch(watch, "finished", dict(record))
    await tell(STAGE_REBUILD, 1.0)
    return _outcome(record)
