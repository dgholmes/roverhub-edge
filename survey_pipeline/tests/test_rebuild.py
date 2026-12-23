"""rebuild.py: FAST-LIO2 re-run on the survey's bag after Stop & save -- with fakes.

No ROS here. A FakeSystem stands in for the processes: it records every command
and environment, plays the bag in a few milliseconds, writes the /Odometry bag
the recorder would write when it is stopped (with as many poses as the test
asks for), and a fake /map_save writes a real PCD. What a real FAST-LIO2 does
with the bag is not tested here; guide 17 says how to check it on the robot.
"""
from __future__ import annotations

import asyncio
import json
import re
import signal
from pathlib import Path
from typing import Dict, List, Optional

import pytest

from bagkit import write_mcap, write_metadata, write_pcd
from fake_backend import FakeBackend
from survey_pipeline import mcap_lite, retention, sources
from survey_pipeline.common import (REBUILD_SHARE, STAGE_REBUILD, STAGE_REBUILD_AGAIN,
                                    STAGE_UPLOAD, PipelineError, state_for_stage)
from survey_pipeline.config import FASTLIO_PARAMS_FILE, PipelineConfig, RebuildOptions
from survey_pipeline import rebuild
from survey_pipeline.pipeline import run_process
from survey_pipeline.runner import process_survey, stop_rebuild

EDGE = Path(__file__).resolve().parents[2]
PARAMS = {"survey_id": "srv-test", "name": "Test office", "floor_index": 0, "map_id": None}
SIGINT = int(signal.SIGINT)


# --------------------------------------------------------------------------
# fakes
# --------------------------------------------------------------------------

class FakeProc:
    def __init__(self, pid: int, role: str, argv: List[str], env: Dict[str, str]):
        self.pid, self.role, self.argv, self.env = pid, role, argv, env
        self.returncode: Optional[int] = None
        self._done = asyncio.Event()

    async def wait(self):
        await self._done.wait()
        return self.returncode

    def exit(self, code: int = 0) -> None:
        if self.returncode is None:
            self.returncode = code
            self._done.set()


class FakeSystem(rebuild.System):
    """`poses`: per attempt, how many poses the recorder ends up with (an int,
    or a fraction of the scans). `play_s`: how long the player runs (None:
    forever). `fastlio_exit`: FAST-LIO2's exit code at start (None: it runs).
    `others`: {pid: cmdline} of processes that are NOT this rebuild's."""

    def __init__(self, survey=None, poses=(1.0,), play_s: Optional[float] = 0.02,
                 fastlio_exit: Optional[int] = None, others: Optional[Dict[int, bytes]] = None,
                 scans: int = 120):
        self.survey = survey
        self.poses = list(poses)
        self.play_s = play_s
        self.fastlio_exit = fastlio_exit
        self.others = dict(others or {})
        self.scans = scans
        self.spawned: List[FakeProc] = []
        self.signals: List[tuple] = []
        self.next_pid = 5000
        self.attempt = 0

    def by_pid(self, pid):
        return next((p for p in self.spawned if p.pid == pid), None)

    async def spawn(self, argv, env, log_path):
        line = argv[2]
        role = ("fastlio" if "fastlio_mapping" in line else
                "recorder" if "bag record" in line else "player")
        self.next_pid += 1
        proc = FakeProc(self.next_pid, role, argv, env)
        self.spawned.append(proc)
        log_path.parent.mkdir(parents=True, exist_ok=True)
        if role == "recorder":
            self.attempt += 1
            proc.odometry_dir = Path(re.search(r"-o (\S+)", line).group(1).strip("'"))
            log_path.write_text("[INFO] [rosbag2_recorder]: Subscribed to topic '/Odometry'\n")
        elif role == "fastlio" and self.fastlio_exit is not None:
            proc.exit(self.fastlio_exit)
        elif role == "player" and self.play_s is not None:
            asyncio.get_running_loop().call_later(self.play_s, proc.exit, 0)
        return proc

    def _write_odometry(self, proc: FakeProc) -> None:
        wanted = self.poses[min(self.attempt, len(self.poses)) - 1]
        n = int(round(wanted * self.scans)) if isinstance(wanted, float) else int(wanted)
        proc.odometry_dir.mkdir(parents=True, exist_ok=True)
        if self.survey is not None:
            from bagkit import odometry_cdr
            poses = (self.survey.poses * (n // len(self.survey.poses) + 1))[:n]
            messages = [("/Odometry", "nav_msgs/msg/Odometry", stamp + 1, odometry_cdr(stamp, pos, q))
                        for stamp, pos, q in poses]
        else:
            messages = [("/Odometry", "nav_msgs/msg/Odometry", 1000 + i, b"\x00\x01\x00\x00")
                        for i in range(n)]
        write_mcap(proc.odometry_dir / "odometry_0.mcap", messages)
        write_metadata(proc.odometry_dir, {"/Odometry": n})

    def signal(self, pid, sig, group=True):
        self.signals.append((pid, int(sig), group))
        proc = self.by_pid(pid)
        if proc is not None and proc.returncode is None:
            if proc.role == "recorder":
                self._write_odometry(proc)
            proc.exit(0 if sig == SIGINT else -9)
            return True
        if pid in self.others:
            self.others.pop(pid)
            return True
        return False

    def alive(self, pid):
        proc = self.by_pid(pid)
        return (proc is not None and proc.returncode is None) or pid in self.others

    def cmdline(self, pid):
        proc = self.by_pid(pid)
        if proc is not None and proc.returncode is None:
            return "\x00".join(["python3", "/opt/ros/humble/bin/ros2"] + proc.argv[2].split()).encode()
        return self.others.get(pid)

    def pids(self):
        return [p.pid for p in self.spawned if p.returncode is None] + list(self.others)

    def niceness(self, pid):
        return 0


class FakeSave:
    """/map_save: writes `survey`'s map (every 3rd scan, so it differs from the
    live map's every 2nd) and returns its size; or fails."""

    def __init__(self, survey=None, error: Optional[str] = None):
        self.survey, self.error, self.calls = survey, error, []

    async def __call__(self, pcd_path, timeout_s, env_script, prelude, env):
        self.calls.append({"path": Path(pcd_path), "prelude": prelude, "env": env})
        if self.error:
            raise PipelineError(self.error)
        if self.survey is not None:
            write_pcd(Path(pcd_path), self.survey.map_cloud(3))
        else:
            Path(pcd_path).write_bytes(b"PCD")
        return Path(pcd_path).stat().st_size


def _config(root, **rebuild_kw):
    return PipelineConfig(cloud_api_url="http://127.0.0.1:9", site_id="s", robot_id="r",
                          survey_root=root, nice=0, job_poll_s=0.01, http_timeout_s=10.0,
                          rebuild=RebuildOptions(**rebuild_kw))


def _rebuild(survey_dir, config, system, save=None, report=None, params=None, **kw):
    seen = []

    async def default_report(stage, fraction):
        seen.append((stage, fraction))

    outcome = asyncio.run(rebuild.rebuild_survey(
        survey_dir, dict(PARAMS, **(params or {})), config, report or default_report, system=system,
        save=save or FakeSave(), env={"PATH": "/usr/bin", "CYCLONEDDS_URI": "file:///robot.xml",
                                      "ROS_DOMAIN_ID": "0"},
        recorder_wait_s=0.0, settle_s=0.0, poll_s=0.005, **kw))
    return outcome, seen


@pytest.fixture
def survey(survey_root, recorded):
    return survey_root / "srv-test", recorded[1]


# --------------------------------------------------------------------------
# the commands and their environment
# --------------------------------------------------------------------------

def test_the_commands_run_in_their_own_domain_under_this_surveys_node_name(survey):
    sdir, _ = survey
    system = FakeSystem()
    save = FakeSave()
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, save)
    assert outcome.used == "rebuild"
    fastlio, recorder, player = system.spawned
    assert [p.role for p in system.spawned] == ["fastlio", "recorder", "player"]
    for proc in system.spawned:
        assert proc.argv[:2] == ["bash", "-c"]
        line = proc.argv[2]
        # ROS sourced as the survey scripts do, then the domain re-asserted, then exec
        assert line.startswith(". ") and "scripts/survey/env.sh" in line.replace("\\", "/")
        assert ("export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; "
                "unset CYCLONEDDS_URI; exec ros2 ") in line
        assert "nice" not in line and "ionice" not in line
        env = proc.env
        assert env["ROS_DOMAIN_ID"] == "78" and env["ROS_LOCALHOST_ONLY"] == "1"
        assert env["RMW_IMPLEMENTATION"] == "rmw_cyclonedds_cpp" and "CYCLONEDDS_URI" not in env
        assert env["PATH"] == "/usr/bin"
    out = (sdir / "pipeline" / "rebuild").as_posix()
    line = fastlio.argv[2].replace("\\", "/")
    assert "ros2 run fast_lio fastlio_mapping --ros-args -r __node:=rebuild_lio_srv_test " in line
    assert "--params-file " in line and "livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml" in line
    assert "map_file_path:={}/map.pcd".format(out) in line
    assert "-p publish.dense_publish_en:=true" in line and "map_en:=false" not in line
    assert re.search(r"ros2 bag record -s mcap /Odometry -o \S*{}/odometry".format(re.escape(out)),
                     recorder.argv[2].replace("\\", "/"))
    assert re.search(r"ros2 bag play \S*srv-test/bag'? --topics /livox/lidar /livox/imu --rate 1$",
                     player.argv[2].replace("\\", "/"))
    # /map_save in the same domain
    (call,) = save.calls
    assert call["path"] == sdir / "pipeline" / "rebuild" / "map.pcd"
    assert "export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1" in call["prelude"]
    assert call["env"]["ROS_DOMAIN_ID"] == "78" and "CYCLONEDDS_URI" not in call["env"]


def test_the_domain_and_rate_come_from_the_config(survey):
    sdir, _ = survey
    system = FakeSystem()
    _rebuild(sdir, _config(sdir.parent, domain_id=91, rate=0.8), system)
    assert all(p.env["ROS_DOMAIN_ID"] == "91" for p in system.spawned)
    assert system.spawned[2].argv[2].endswith("--rate 0.8")


def test_the_params_file_is_the_one_start_sh_runs_the_survey_with():
    start = (EDGE / "scripts" / "survey" / "start.sh").read_text(encoding="utf-8")
    assert "--params-file " + FASTLIO_PARAMS_FILE in start
    assert "-p publish.dense_publish_en:=true" in start
    assert RebuildOptions().domain_id == 78 and RebuildOptions().domain_id != 77


def test_a_bag_without_metadata_is_played_as_its_mcap(survey):
    sdir, _ = survey
    (sdir / "bag" / "metadata.yaml").unlink()
    plan = rebuild.Plan("srv-test", sdir, sdir / "bag", sdir / "bag" / "bag_0.mcap", 78,
                        FASTLIO_PARAMS_FILE)
    argv = plan.player(0.5)
    assert argv[3:6] == [str(sdir / "bag" / "bag_0.mcap"), "-s", "mcap"] and argv[-1] == "0.5"


def test_node_names_are_ros_names():
    assert rebuild.node_name("survey-20261118-222656-f936") == "rebuild_lio_survey_20261118_222656_f936"
    assert rebuild.node_name("a.b") == "rebuild_lio_a_b"


def test_the_config_reads_its_settings_and_refuses_nonsense(monkeypatch):
    for name, value in (("SURVEY_REBUILD", "0"), ("SURVEY_REBUILD_RATE", "0.5"),
                        ("SURVEY_REBUILD_DOMAIN_ID", "80"), ("SURVEY_REBUILD_KEPT_UP", "0.95"),
                        ("SURVEY_REBUILD_TIMEOUT_FACTOR", "2"),
                        ("SURVEY_REBUILD_TIMEOUT_MARGIN_S", "60")):
        monkeypatch.setenv(name, value)
    options = PipelineConfig.from_env().rebuild
    assert (options.enabled, options.rate, options.domain_id, options.kept_up_ratio,
            options.timeout_factor, options.timeout_margin_s) == (False, 0.5, 80, 0.95, 2.0, 60.0)
    config = PipelineConfig.from_env()
    assert PipelineConfig.from_json(json.loads(json.dumps(config.to_json()))) == config
    assert options.attempt_timeout_s(600, 0.5) == 2.0 * 600 / 0.5 + 60
    monkeypatch.delenv("SURVEY_REBUILD")
    assert PipelineConfig.from_env().rebuild.enabled is True
    for bad in (dict(rate=0), dict(domain_id=-1), dict(kept_up_ratio=1.5), dict(timeout_factor=0.5)):
        with pytest.raises(ValueError):
            RebuildOptions(**bad)


def test_an_older_config_json_without_the_rebuild_gets_the_defaults(tmp_path):
    data = _config(tmp_path).to_json()
    data.pop("rebuild")
    assert PipelineConfig.from_json(data).rebuild == RebuildOptions()


# --------------------------------------------------------------------------
# kept up, retry, fallback
# --------------------------------------------------------------------------

def test_kept_up_means_the_rebuild_is_used_and_rebuild_json_says_why(survey):
    sdir, _ = survey
    system = FakeSystem(poses=(119,))         # 119 of 120 scans: 99.2 %
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system)
    assert outcome.used == "rebuild" and outcome.warning is None and outcome.note is None
    record = json.loads((sdir / "pipeline" / "rebuild" / "rebuild.json").read_text())
    assert record["used"] == "rebuild" and record["kept_up"] is True
    assert (record["rate"], record["poses"], record["scans"]) == (1.0, 119, 120)
    assert record["map"] == "map.pcd" and record["odometry"] == "odometry"
    assert "kept up" in record["why"] and "119 poses for 120 scans" in record["why"]
    assert record["node"] == "rebuild_lio_srv_test" and record["domain_id"] == 78
    assert record["localhost_only"] is True and record["kept_up_ratio"] == 0.99
    assert record["wall_s"] >= 0 and record["finished_at"] and record["bag_seconds"] == 11.9
    (attempt,) = record["attempts"]
    assert attempt["kept_up"] and attempt["problem"] is None and attempt["ratio"] == 0.9917
    assert attempt["nice"] == {"fastlio": 0, "recorder": 0, "player": 0}
    assert not (sdir / "pipeline" / "rebuild" / "pids.json").exists()
    assert not (sdir / "pipeline" / retention.RUNNING_FILE).exists()
    # every process was stopped by its own pid: recorder with SIGINT (a clean mcap)
    recorder = system.spawned[1]
    assert (recorder.pid, SIGINT, True) in system.signals
    assert all(p.returncode is not None for p in system.spawned)
    assert "uses the rebuild map" in (sdir / "pipeline" / "pipeline.log").read_text()


def test_behind_once_retries_at_half_the_rate(survey):
    sdir, _ = survey
    system = FakeSystem(poses=(0.9, 1.0))
    outcome, seen = _rebuild(sdir, _config(sdir.parent), system)
    assert outcome.used == "rebuild"
    players = [p for p in system.spawned if p.role == "player"]
    assert [p.argv[2].rsplit(" ", 1)[1] for p in players] == ["1", "0.5"]
    record = outcome.record
    assert [a["rate"] for a in record["attempts"]] == [1.0, 0.5]
    assert [a["kept_up"] for a in record["attempts"]] == [False, True]
    assert record["attempts"][0]["retry"] is True and record["rate"] == 0.5
    assert any(stage.startswith(STAGE_REBUILD_AGAIN) for stage, _ in seen)


def test_a_single_pass_that_falls_behind_is_not_run_again(survey):
    """retry off (a survey that chose "full" or "half", 0.0.63): one pass, and
    behind it leaves the live map with the usual warning."""
    sdir, _ = survey
    system = FakeSystem(poses=(0.9, 1.0))
    outcome, seen = _rebuild(sdir, _config(sdir.parent, rate=0.5, retry=False), system)
    assert outcome.used == "live" and "could not keep up" in outcome.note
    players = [p for p in system.spawned if p.role == "player"]
    assert [p.argv[2].rsplit(" ", 1)[1] for p in players] == ["0.5"]
    assert [a["rate"] for a in outcome.record["attempts"]] == [0.5]
    assert not any(stage.startswith(STAGE_REBUILD_AGAIN) for stage, _ in seen)


def test_a_single_pass_that_keeps_up_is_used(survey):
    sdir, _ = survey
    system = FakeSystem(poses=(1.0,))
    outcome, _ = _rebuild(sdir, _config(sdir.parent, retry=False), system)
    assert outcome.used == "rebuild" and len(outcome.record["attempts"]) == 1


def test_behind_twice_falls_back_to_the_live_map_with_a_warning(survey):
    sdir, _ = survey
    system = FakeSystem(poses=(0.9, 0.95))
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system)
    assert outcome.used == "live"
    assert "could not keep up" in outcome.note
    assert "not rebuilt from the recording" in outcome.warning
    assert "FAST-LIO2 made live during the survey" in outcome.warning
    assert "114 poses for 120 scans (95.0%; it must reach 99%)" in outcome.warning
    record = json.loads(sources.record_path(sdir).read_text())
    assert record["used"] == "live" and record["kept_up"] is False and len(record["attempts"]) == 2
    assert "WARNING" in (sdir / "pipeline" / "pipeline.log").read_text()
    # the live map is untouched
    assert (sdir / "map.pcd").stat().st_size > 0


def test_a_fastlio_that_does_not_start_falls_back_without_a_retry(survey):
    sdir, _ = survey
    system = FakeSystem(fastlio_exit=1)
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system)
    assert outcome.used == "live" and "the rebuild failed" in outcome.note
    (attempt,) = outcome.record["attempts"]
    assert "FAST-LIO2 did not start" in attempt["problem"] and attempt["retry"] is False
    assert not any(p.role == "player" for p in system.spawned)


def test_a_map_that_was_not_saved_falls_back(survey):
    sdir, _ = survey
    outcome, _ = _rebuild(sdir, _config(sdir.parent), FakeSystem(),
                          save=FakeSave(error="FAST-LIO2 wrote an empty map"))
    assert outcome.used == "live"
    assert "the rebuilt map was not saved: FAST-LIO2 wrote an empty map" in outcome.warning


def test_running_out_of_time_retries_then_falls_back(survey):
    sdir, _ = survey
    ticks = iter(range(0, 10**6, 100))
    system = FakeSystem(play_s=None)          # the player never ends
    outcome, _ = _rebuild(sdir, _config(sdir.parent, timeout_factor=1.0, timeout_margin_s=0.0),
                          system, clock=lambda: float(next(ticks)))
    assert outcome.used == "live"
    assert [a["rate"] for a in outcome.record["attempts"]] == [1.0, 0.5]
    assert all("did not finish" in a["problem"] for a in outcome.record["attempts"])
    assert all(p.returncode is not None for p in system.spawned)


def test_turned_off_writes_a_record_and_uses_the_live_map(survey):
    sdir, _ = survey
    system = FakeSystem()
    outcome, _ = _rebuild(sdir, _config(sdir.parent, enabled=False), system)
    assert outcome.used == "live" and outcome.warning is None and system.spawned == []
    assert "turned off" in outcome.record["why"]


def test_a_finished_rebuild_is_not_run_again_unless_fresh(survey):
    sdir, _ = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem())
    again = FakeSystem()
    outcome, _ = _rebuild(sdir, _config(sdir.parent), again)
    assert outcome.used == "rebuild" and again.spawned == []
    fresh = FakeSystem()
    _rebuild(sdir, _config(sdir.parent), fresh, fresh=True)
    assert len(fresh.spawned) == 3


# --------------------------------------------------------------------------
# progress
# --------------------------------------------------------------------------

def test_progress_comes_from_the_bag_time_played(survey):
    sdir, _ = survey
    system = FakeSystem(play_s=0.2)
    _, seen = _rebuild(sdir, _config(sdir.parent), system)
    stages = [s for s, _ in seen]
    assert stages[0] == STAGE_REBUILD and seen[-1] == (STAGE_REBUILD, 1.0)
    played = [s for s in stages if re.fullmatch(re.escape(STAGE_REBUILD) + r" \(\d+ of 0 min\)", s)]
    assert played, stages
    values = [f for _, f in seen]
    assert values == sorted(values)
    assert all(state_for_stage(s) == "processing" for s in stages)


def test_process_survey_gives_the_rebuild_the_first_half_and_notes_a_fallback(survey_root, config_for):
    seen = []

    async def report(stage, progress):
        seen.append((stage, progress))

    async def fake_rebuild(survey_dir, params, config, report_fn, fresh=False):
        await report_fn(STAGE_REBUILD + " (1 of 2 min)", 0.5)
        return rebuild.RebuildOutcome("live", "a warning", "with the live map: the rebuild could "
                                      "not keep up", {})

    with FakeBackend() as backend:
        config = config_for(backend.url, rebuild=RebuildOptions())
        result = asyncio.run(process_survey(survey_root / "srv-test", PARAMS, report,
                                            config=config, rebuilder=fake_rebuild))
    assert result.error is None, result.error
    assert seen[0] == (STAGE_REBUILD + " (1 of 2 min)", 0.25)
    rest = seen[1:]
    assert all(p >= REBUILD_SHARE for _, p in rest) and rest[-1][1] == 1.0
    assert all(s.endswith("(with the live map: the rebuild could not keep up)") for s, _ in rest)
    values = [p for _, p in seen]
    assert values == sorted(values)
    uploads = [s for s, _ in rest if s.startswith(STAGE_UPLOAD)]
    assert uploads and all(state_for_stage(s) == "uploading" for s in uploads)


# --------------------------------------------------------------------------
# stopping: only this rebuild's processes
# --------------------------------------------------------------------------

LIVE_FASTLIO = b"/home/rover/livox_ws/install/fast_lio/lib/fast_lio/fastlio_mapping\x00--ros-args"
REPLAY_77 = b"fastlio_mapping\x00--ros-args\x00-r\x00__node:=rp_lio_a\x00"
OTHER_SURVEY = b"fastlio_mapping\x00--ros-args\x00-r\x00__node:=rebuild_lio_srv_test_2\x00"


def test_cancelling_stops_its_own_processes_and_nothing_else(survey):
    sdir, _ = survey
    others = {7001: LIVE_FASTLIO, 7002: REPLAY_77, 7003: OTHER_SURVEY}
    system = FakeSystem(play_s=None, others=others)

    async def go():
        task = asyncio.ensure_future(rebuild.rebuild_survey(
            sdir, dict(PARAMS), _config(sdir.parent), None, system=system, save=FakeSave(),
            recorder_wait_s=0.0, settle_s=0.0, poll_s=0.005))
        while not any(p.role == "player" for p in system.spawned):
            await asyncio.sleep(0.005)
        assert json.loads((sources.rebuild_dir(sdir) / "pids.json").read_text())["node"] \
            == "rebuild_lio_srv_test"
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(go())
    signalled = {pid for pid, _, _ in system.signals}
    assert signalled == {p.pid for p in system.spawned}
    assert set(others) == set(system.others)            # none of them was touched
    assert all(p.returncode is not None for p in system.spawned)
    record = json.loads(sources.record_path(sdir).read_text())
    assert record["cancelled"] is True and record["used"] == "live" and "finished_at" not in record
    assert not (sources.rebuild_dir(sdir) / "pids.json").exists()


def test_leftovers_are_stopped_by_pid_and_node_name_only(survey):
    """A bridge that died mid-rebuild: its pids.json is still there."""
    sdir, _ = survey
    out = sources.rebuild_dir(sdir)
    out.mkdir(parents=True)
    (out / "pids.json").write_text(json.dumps({"node": "rebuild_lio_srv_test", "processes": [
        {"role": "recorder", "pid": 8001, "marker": str(out / "odometry"), "word": False},
        {"role": "player", "pid": 8002, "marker": str(sdir / "bag"), "word": False},
        {"role": "fastlio", "pid": 8003, "marker": "rebuild_lio_srv_test", "word": True},
    ]}))
    others = {
        8001: ("python3\x00ros2\x00bag\x00record\x00-o\x00" + str(out / "odometry")).encode(),
        8002: b"vim\x00notes.txt",                     # pid reused by something else
        8004: b"fastlio_mapping\x00-r\x00__node:=rebuild_lio_srv_test\x00",  # its child
        7001: LIVE_FASTLIO, 7002: REPLAY_77, 7003: OTHER_SURVEY,
    }
    system = FakeSystem(others=others)
    stopped = asyncio.run(rebuild.stop_leftovers(sdir, system, grace_s=0.0))
    assert stopped == [8001, 8004]
    assert {pid for pid, _, _ in system.signals} == {8001, 8004}
    assert set(system.others) == {8002, 7001, 7002, 7003}
    assert not (out / "pids.json").exists()


def test_the_bridges_stop_rebuild_never_raises(tmp_path):
    assert asyncio.run(stop_rebuild(tmp_path / "nothing-here")) == []


@pytest.mark.parametrize("cmdline, marker, word, expect", [
    (b"x\x00__node:=rebuild_lio_a\x00", "rebuild_lio_a", True, True),
    (b"x\x00__node:=rebuild_lio_a_b\x00", "rebuild_lio_a", True, False),
    (b"x\x00__node:=rebuild_lio_ab", "rebuild_lio_a", True, False),
    (b"ros2\x00bag\x00play\x00/s/srv/bag\x00--rate", "/s/srv/bag", False, True),
    (None, "rebuild_lio_a", True, False),
    (b"anything", "", False, False),
])
def test_matching_a_command_line(cmdline, marker, word, expect):
    assert rebuild.matches(cmdline, marker, word) is expect


# --------------------------------------------------------------------------
# the pipeline's steps use the rebuild, or the live run
# --------------------------------------------------------------------------

def test_the_pipeline_uses_the_rebuild_and_redoes_its_cache_when_the_source_changes(survey):
    sdir, synthetic = survey
    outcome, _ = _rebuild(sdir, _config(sdir.parent), FakeSystem(survey=synthetic),
                          save=FakeSave(survey=synthetic))
    assert outcome.used == "rebuild"
    live_before = (sdir / "map.pcd").read_bytes()
    with FakeBackend() as backend:
        config = _config(sdir.parent, enabled=False)
        config = PipelineConfig(**{**config.__dict__, "cloud_api_url": backend.url})
        result = run_process(sdir, dict(PARAMS), config)
        assert result.error is None, result.error
        assert result.details["map_source"]["source"] == "rebuild"
        assert result.details["cloud_points"] == len(synthetic.map_cloud(3))
        assert not result.warnings
        state = json.loads((sdir / "pipeline" / "state.json").read_text())
        assert state["inputs"]["source"] == "rebuild" and state["inputs"]["odometry"][0] == "odometry_0.mcap"
        record = json.loads(sources.record_path(sdir).read_text())
        for name in ("rebuild", "live"):
            stats = record["comparison"][name]
            assert stats["poses"] == 120 and stats["path_m"] > 15 and stats["largest_step_m"] < 0.2
            assert set(stats) == {"poses", "seconds", "path_m", "largest_step_m", "z_range_m"}
        counts = sdir / "pipeline" / "counts.npz"
        stamp = counts.stat().st_mtime_ns
        # the same run again: the cache holds
        again = run_process(sdir, dict(PARAMS, map_id=result.map_id), config)
        assert again.error is None and counts.stat().st_mtime_ns == stamp
        # the live map instead (--no-rebuild): steps 2-4 are redone from it
        live = run_process(sdir, dict(PARAMS, map_id=result.map_id), config, source="live")
        assert live.error is None, live.error
        assert live.details["map_source"]["source"] == "live"
        assert live.details["cloud_points"] == len(synthetic.map_cloud(2))
        assert counts.stat().st_mtime_ns != stamp
        assert "source" not in json.loads((sdir / "pipeline" / "state.json").read_text())["inputs"]
    assert (sdir / "map.pcd").read_bytes() == live_before


def test_after_a_fallback_the_pipeline_uses_the_live_map_and_warns(survey, config_for):
    sdir, synthetic = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem(survey=synthetic, poses=(0.5, 0.5)),
             save=FakeSave(survey=synthetic))
    with FakeBackend() as backend:
        result = run_process(sdir, dict(PARAMS), config_for(backend.url))
    assert result.error is None, result.error
    assert result.details["map_source"]["source"] == "live"
    assert result.details["cloud_points"] == len(synthetic.map_cloud(2))
    assert any("not rebuilt from the recording" in w for w in result.warnings)
    assert result.details["rebuild"]["used"] == "live"
    saved = json.loads((sdir / "pipeline" / "result.json").read_text())
    assert any("not rebuilt from the recording" in w for w in saved["warnings"])


def test_a_rebuild_whose_files_are_gone_is_the_live_map(survey):
    sdir, synthetic = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem(survey=synthetic), save=FakeSave(survey=synthetic))
    (sources.rebuild_dir(sdir) / "map.pcd").unlink()
    chosen = sources.choose(sdir, sdir / "bag" / "bag_0.mcap")
    assert chosen.source == "live" and "missing" in chosen.why


def test_fresh_keeps_the_rebuild(survey, config_for):
    sdir, synthetic = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem(survey=synthetic), save=FakeSave(survey=synthetic))
    (sdir / "pipeline" / "stale.txt").write_text("x")
    with FakeBackend() as backend:
        result = run_process(sdir, dict(PARAMS), config_for(backend.url), fresh=True)
    assert result.error is None and result.details["map_source"]["source"] == "rebuild"
    assert not (sdir / "pipeline" / "stale.txt").exists()
    assert sources.record_path(sdir).is_file()


def test_find_moving_without_counts_recounts_on_the_rebuilt_path(survey, config_for):
    sdir, synthetic = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem(survey=synthetic), save=FakeSave(survey=synthetic))
    from survey_pipeline import moving
    from survey_pipeline.pipeline import run_find_moving
    with FakeBackend() as backend:
        config = config_for(backend.url)
        made = run_process(sdir, dict(PARAMS), config)
        assert made.error is None
        (sdir / "pipeline" / "counts.npz").unlink()
        used = []
        original = moving.count

        def spy(bag_file, cloud, progress, expected_scans=None, params=None, traj=None):
            used.append(traj)
            return original(bag_file, cloud, progress, expected_scans=expected_scans, params=params,
                            traj=traj)

        moving.count = spy
        try:
            result = run_find_moving({"survey_id": "srv-test", "map_id": made.map_id,
                                      "sensitivity": 0.5}, config)
        finally:
            moving.count = original
    assert result.error is None, result.error
    (traj,) = used
    assert traj is not None and len(traj.stamps) == 120


def test_retention_counts_the_rebuilt_map_as_recording(survey):
    sdir, _ = survey
    (sdir / "pipeline" / "rebuild").mkdir(parents=True)
    (sdir / "pipeline" / "rebuild" / "map.pcd").write_bytes(b"m")
    (sdir / "pipeline" / "rebuild" / "odometry").mkdir()
    assert sdir / "pipeline" / "rebuild" / "map.pcd" not in retention.recording_paths(sdir)
    (sdir / "pipeline" / "cloud.pcd").write_bytes(b"c")
    paths = retention.recording_paths(sdir)
    assert sdir / "pipeline" / "rebuild" / "map.pcd" in paths
    assert sdir / "pipeline" / "rebuild" / "odometry" not in paths


# --------------------------------------------------------------------------
# reading the bag's length
# --------------------------------------------------------------------------

def test_metadata_duration_and_counts(tmp_path):
    bag = tmp_path / "bag"
    bag.mkdir()
    (bag / "metadata.yaml").write_text(
        "rosbag2_bagfile_information:\n  version: 5\n  storage_identifier: mcap\n"
        "  duration:\n    nanoseconds: 1320500000000\n  starting_time:\n"
        "    nanoseconds_since_epoch: 1794215441000000000\n  message_count: 3\n")
    assert mcap_lite.metadata_duration_s(bag) == 1320.5
    assert mcap_lite.metadata_duration_s(tmp_path) is None


def test_bag_span_falls_back_to_reading_the_file(survey):
    sdir, _ = survey
    scans, seconds = asyncio.run(rebuild.bag_span(sdir / "bag", sdir / "bag" / "bag_0.mcap", sdir))
    assert (scans, seconds) == (120, 11.9)
    (sdir / "bag" / "metadata.yaml").unlink()
    scans, seconds = asyncio.run(rebuild.bag_span(sdir / "bag", sdir / "bag" / "bag_0.mcap", sdir))
    assert (scans, seconds) == (120, 11.9)


def test_a_survey_without_a_bag_is_the_live_map(tmp_path):
    sdir = tmp_path / "srv-x"
    sdir.mkdir()
    outcome, _ = _rebuild(sdir, _config(tmp_path), FakeSystem())
    assert outcome.used == "live" and "lidar recording" in outcome.record["why"]


# --------------------------------------------------------------------------
# watching it (0.0.53): the bridge's preview map and numbers
# --------------------------------------------------------------------------

class RecordingWatch(rebuild.RebuildWatch):
    """Records what it hears, and which processes were up at attempt_started."""

    def __init__(self, system, watching=True, fail=None):
        self.system, self.watching, self.fail = system, watching, fail
        self.heard: List[tuple] = []

    async def _hear(self, name, *args):
        self.heard.append((name,) + args)
        if self.fail == name:
            raise RuntimeError("the preview broke")

    async def attempt_started(self, info):
        up = [p.role for p in self.system.spawned if p.returncode is None]
        await self._hear("attempt_started", info, up)
        return self.watching

    async def attempt_progress(self, attempt, played_s):
        await self._hear("attempt_progress", attempt, played_s)

    async def attempt_ended(self, attempt):
        await self._hear("attempt_ended", attempt)

    async def attempt_finished(self, record):
        await self._hear("attempt_finished", record)

    async def finished(self, record):
        await self._hear("finished", record)


def _names(watch):
    return [h[0] for h in watch.heard if h[0] != "attempt_progress"]


def test_a_watch_hears_each_attempt_before_the_player_starts(survey):
    sdir, _ = survey
    system = FakeSystem(poses=(0.9, 1.0), play_s=0.05)
    watch = RecordingWatch(system)
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, watch=watch)
    assert outcome.used == "rebuild"
    assert _names(watch) == ["attempt_started", "attempt_ended", "attempt_finished",
                             "attempt_started", "attempt_ended", "attempt_finished", "finished"]
    first, second = [h for h in watch.heard if h[0] == "attempt_started"]
    # FAST-LIO2 and the recorder are up, the player is not: the preview levels from the first IMU.
    assert first[2] == ["fastlio", "recorder"] and second[2] == ["fastlio", "recorder"]
    info = first[1]
    assert (info["attempt"], info["rate"], info["domain_id"], info["kept_up_ratio"], info["preview"]) == \
        (1, 1.0, 78, 0.99, True)
    assert second[1]["attempt"] == 2 and second[1]["rate"] == 0.5
    assert info["scans"] == outcome.record["scans"] and info["bag_seconds"] == outcome.record["bag_seconds"]
    finished = [h[1] for h in watch.heard if h[0] == "attempt_finished"]
    assert [(a["attempt"], a["kept_up"]) for a in finished] == [(1, False), (2, True)]
    assert all(a["preview"] for a in outcome.record["attempts"])
    assert watch.heard[-1][1]["used"] == "rebuild"
    # progress: the attempt and seconds of the recording played
    progress = [h for h in watch.heard if h[0] == "attempt_progress"]
    assert progress and all(h[1] in (1, 2) and h[2] >= 0 for h in progress)


def test_without_a_preview_the_record_says_so_and_attempt_ended_is_not_called(survey):
    sdir, _ = survey
    system = FakeSystem()
    watch = RecordingWatch(system, watching=False)
    outcome, _ = _rebuild(sdir, _config(sdir.parent, preview=False), system, watch=watch)
    assert outcome.used == "rebuild"
    assert watch.heard[0][1]["preview"] is False
    assert "attempt_ended" not in _names(watch)
    assert outcome.record["attempts"][0]["preview"] is False


@pytest.mark.parametrize("fails", ["attempt_started", "attempt_progress", "attempt_ended",
                                   "attempt_finished", "finished"])
def test_a_watch_that_fails_never_ends_the_rebuild(survey, fails, caplog):
    sdir, _ = survey
    system = FakeSystem(play_s=0.05)
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, watch=RecordingWatch(system, fail=fails))
    assert outcome.used == "rebuild" and outcome.record["kept_up"] is True
    assert "the watch's" in caplog.text


def test_a_reused_rebuild_tells_the_watch_its_record(survey):
    sdir, _ = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem())
    system = FakeSystem()
    watch = RecordingWatch(system)
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, watch=watch)
    assert system.spawned == []
    assert _names(watch) == ["finished"] and watch.heard[0][1]["used"] == outcome.used


def test_process_survey_hands_the_watch_to_the_rebuild(survey_root, config_for):
    got = {}

    async def fake_rebuild(survey_dir, params, cfg, report_fn, fresh=False, watch=None):
        got["watch"] = watch
        return rebuild.RebuildOutcome(used="rebuild", warning=None, note=None, record={})

    marker = rebuild.RebuildWatch()
    with FakeBackend() as backend:
        config = config_for(backend.url, rebuild=RebuildOptions())
        asyncio.run(process_survey(survey_root / "srv-test", PARAMS, None, config=config,
                                   rebuilder=fake_rebuild, rebuild_watch=marker))
    assert got["watch"] is marker


def test_the_preview_switch_and_the_server_stage():
    from survey_pipeline.common import STAGE_SERVER, STAGE_MOVING, side_for_stage
    assert RebuildOptions().preview is True
    assert side_for_stage(STAGE_SERVER) == "server"
    assert side_for_stage(STAGE_SERVER + " (with the live map: the rebuild failed)") == "server"
    assert side_for_stage(STAGE_MOVING) == "robot" and side_for_stage(STAGE_UPLOAD) == "robot"
    assert side_for_stage(STAGE_REBUILD + " (3 of 60 min)") == "robot"


def test_survey_rebuild_preview_env(monkeypatch):
    monkeypatch.setenv("SURVEY_REBUILD_PREVIEW", "0")
    assert PipelineConfig.from_env().rebuild.preview is False


# --------------------------------------------------------------------------
# the operator's stop: map one storey, leave the stairs out (2026-12-16)
# --------------------------------------------------------------------------

def test_a_stop_rebuilds_only_the_walk_before_it_and_is_not_a_break(survey, monkeypatch):
    monkeypatch.setattr(rebuild, "MIN_STOP_AT_S", 1.0)    # the test bag is 12 s
    sdir, _ = survey
    system = FakeSystem()
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, params={"stop_at_s": 6.0})
    record = json.loads((sdir / "pipeline" / "rebuild" / "rebuild.json").read_text())
    assert record["stopped_before"]["stop_at_s"] == 6.0 and record["stopped_before"]["at"] == "0:06"
    assert record["stopped_before"]["whole_scans"] == 120 and record["scans"] < 120
    assert record["bag_seconds"] == 6.0 and "cut" not in record
    assert record["attempts"][0]["stop_at_s"] == 6.0
    assert outcome.warning is None
    assert "as asked" in (sdir / "pipeline" / "pipeline.log").read_text()


def test_a_changed_stop_rebuilds_again_and_the_same_stop_does_not(survey, monkeypatch):
    monkeypatch.setattr(rebuild, "MIN_STOP_AT_S", 1.0)    # the test bag is 12 s
    sdir, _ = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem())
    stopped = FakeSystem()
    _rebuild(sdir, _config(sdir.parent), stopped, params={"stop_at_s": 6.0})
    assert len(stopped.spawned) == 3
    same = FakeSystem()
    _rebuild(sdir, _config(sdir.parent), same, params={"stop_at_s": 6.0})
    assert same.spawned == []


def test_a_stop_past_the_end_keeps_it_all_and_nonsense_is_refused(survey):
    sdir, _ = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem(), params={"stop_at_s": 3600})
    record = json.loads((sdir / "pipeline" / "rebuild" / "rebuild.json").read_text())
    assert record["scans"] == 120 and "all of it" in record["stopped_before"]["note"]
    for bad in ("soon", -5, 1.0, float("nan")):
        with pytest.raises(PipelineError):
            rebuild.operator_stop_s({"stop_at_s": bad})
    assert rebuild.operator_stop_s({}) is None


@pytest.mark.parametrize("text,seconds", [("22:15", 1335.0), ("1335", 1335.0), ("1:02:03", 3723.0)])
def test_the_cli_reads_stop_times(text, seconds):
    from survey_pipeline.__main__ import _stop_at
    assert _stop_at(text) == seconds


# --------------------------------------------------------------------------
# a first pass that can no longer keep up is stopped early
# --------------------------------------------------------------------------

def test_a_pass_is_beyond_recovery_only_past_the_scans_it_may_miss():
    # 36,000 scans at 99 %: 360 may be missed; the margin doubles that.
    assert not rebuild.beyond_recovery(9000, 9360, 36000, 0.99)
    assert not rebuild.beyond_recovery(9000, 9720, 36000, 0.99)
    assert rebuild.beyond_recovery(9000, 9721, 36000, 0.99)
    assert not rebuild.beyond_recovery(9000, 9000, 0, 0.99)


def test_early_stop_waits_for_the_lag_to_hold():
    stop = rebuild.EarlyStop(scans=36000, ratio=0.99)
    assert not stop.update((9000, 10000), now=100.0)            # first seen behind
    assert not stop.update((9200, 10200), now=100.0 + rebuild.EARLY_STOP_HOLD_S - 1)
    assert stop.update((9400, 10400), now=100.0 + rebuild.EARLY_STOP_HOLD_S)


def test_early_stop_spares_a_pass_that_is_catching_up():
    stop = rebuild.EarlyStop(scans=36000, ratio=0.99)
    assert not stop.update((9000, 10000), now=0.0)
    assert not stop.update((9900, 10700), now=rebuild.EARLY_STOP_HOLD_S)   # 800 missing, was 1000
    assert not stop.update((10000, 10100), now=2 * rebuild.EARLY_STOP_HOLD_S)  # recovered
    assert not stop.update((10000, 11000), now=2 * rebuild.EARLY_STOP_HOLD_S + 1)  # behind anew


def test_early_stop_needs_a_count():
    stop = rebuild.EarlyStop(scans=36000, ratio=0.99)
    assert not stop.update((9000, 10000), now=0.0)
    assert not stop.update(None, now=rebuild.EARLY_STOP_HOLD_S)      # no fresh count: start over
    assert not stop.update((9000, 10000), now=rebuild.EARLY_STOP_HOLD_S + 1)


@pytest.fixture
def long_enough(monkeypatch):
    """The test recording is seconds long: let a stop be worth it anyway."""
    monkeypatch.setattr(rebuild, "EARLY_STOP_MIN_LEFT_S", 0.0)


class BehindWatch(rebuild.RebuildWatch):
    """A watch whose live count says the pass is far behind."""

    def __init__(self, counts=(10, 100)):
        self.counts, self.asked = counts, []

    async def attempt_counts(self, attempt):
        self.asked.append(attempt)
        return self.counts


def test_a_first_pass_beyond_recovery_is_stopped_early_and_run_slower(survey, long_enough):
    sdir, _ = survey
    ticks = iter(range(0, 10**7, 20))
    system = FakeSystem(play_s=None)          # the player never ends by itself
    watch = BehindWatch()
    outcome, _ = _rebuild(sdir, _config(sdir.parent, timeout_factor=1.0, timeout_margin_s=5000.0,
                                        early_stop=True),
                          system, clock=lambda: float(next(ticks)), watch=watch)
    first, second = outcome.record["attempts"]
    assert "stopped early" in first["problem"] and first["retry"] is True
    assert first["stopped_early"] is True
    assert [a["rate"] for a in outcome.record["attempts"]] == [1.0, 0.5]
    # the slower pass is the last one: it is never stopped early
    assert "did not finish" in second["problem"] and not second.get("stopped_early")
    assert set(watch.asked) == {1}
    player = [p for p in system.spawned if p.role == "player"][0]
    assert (player.pid, SIGINT, True) in system.signals


def test_switched_off_a_pass_beyond_recovery_plays_on_and_is_noted(survey, long_enough):
    """The default: nothing is stopped, and the record keeps the live count to
    compare with the pass's final ratio."""
    sdir, _ = survey
    ticks = iter(range(0, 10**7, 20))
    system = FakeSystem(play_s=None)
    outcome, _ = _rebuild(sdir, _config(sdir.parent, timeout_factor=1.0, timeout_margin_s=5000.0),
                          system, clock=lambda: float(next(ticks)), watch=BehindWatch())
    first = outcome.record["attempts"][0]
    assert "did not finish" in first["problem"] and not first.get("stopped_early")
    assert first["would_stop_early"]["poses"] == 10 and first["would_stop_early"]["scans"] == 100
    assert RebuildOptions().early_stop is False


def test_a_pass_with_little_left_to_play_is_not_stopped(survey):
    sdir, _ = survey
    ticks = iter(range(0, 10**7, 20))
    watch = BehindWatch()
    outcome, _ = _rebuild(sdir, _config(sdir.parent, timeout_factor=1.0, timeout_margin_s=5000.0,
                                        early_stop=True),
                          FakeSystem(play_s=None), clock=lambda: float(next(ticks)), watch=watch)
    first = outcome.record["attempts"][0]
    assert "did not finish" in first["problem"] and not first.get("stopped_early")
    assert watch.asked == []


def test_a_single_pass_is_never_stopped_early(survey):
    sdir, _ = survey
    watch = BehindWatch()
    outcome, _ = _rebuild(sdir, _config(sdir.parent, rate=0.5, retry=False, early_stop=True),
                          FakeSystem(poses=(1.0,)), watch=watch)
    assert outcome.used == "rebuild" and watch.asked == []
    assert not outcome.record["attempts"][0].get("stopped_early")


def test_a_watch_with_no_count_stops_nothing(survey):
    sdir, _ = survey
    outcome, _ = _rebuild(sdir, _config(sdir.parent), FakeSystem(poses=(1.0,)),
                          watch=rebuild.RebuildWatch())
    assert outcome.used == "rebuild" and len(outcome.record["attempts"]) == 1
