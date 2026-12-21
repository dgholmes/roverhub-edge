"""rebuild.py with a window: FAST-LIO2 re-run on part of a survey's bag (tail
recovery, docs/superpowers/specs/2026-12-15-add-survey-to-map-design.md sec. 9).

The window is in seconds from the bag's start (the clock `ros2 bag play
--start-offset` uses). Same fakes as test_rebuild.py: no ROS here.
"""
from __future__ import annotations

import asyncio
import functools
import json
from pathlib import Path

import pytest

from bagkit import write_mcap, write_metadata
from fake_backend import FakeBackend
from survey_pipeline import legs_check, rebuild, sources
from survey_pipeline.common import PipelineRefused
from survey_pipeline.config import RebuildOptions
from survey_pipeline.runner import process_survey
from test_rebuild import PARAMS, SIGINT, FakeSave, FakeSystem, _config, _rebuild

ENV = {"PATH": "/usr/bin", "ROS_DOMAIN_ID": "0"}
# A window is only ever rebuilt to add it onto a map (runner.process_survey refuses otherwise).
MERGE_PARAMS = dict(PARAMS, merge=True, map_id="map-office")


@pytest.fixture
def survey(survey_root, recorded):
    return survey_root / "srv-test", recorded[1]


def _flagged(*_args, **_kw):
    return legs_check.Check(
        available=True, why="checked against 99 leg poses", source="rebuild", windows=40,
        median_m=0.4, p99_m=12.0, max_m=31.5, flagged_s=42.0,
        stretches=[{"kind": "slip", "start_s": 3.0, "end_s": 45.0, "seconds": 42.0,
                    "clock": "02:46:40", "at": [1.0, 2.0], "to": [30.0, 2.0], "max_m": 31.5,
                    "lio_m": 40.0, "legs_m": 8.0}])


# --------------------------------------------------------------------------
# the player
# --------------------------------------------------------------------------

def test_player_has_start_offset(survey):
    sdir, _ = survey
    bag_dir, bag_file = sources.find_lidar_bag(sdir)
    plan = rebuild.Plan(survey_id="srv-test", survey_dir=sdir, bag_dir=bag_dir, bag_file=bag_file,
                        domain_id=78, params_file="x.yaml", window=(5.0, 9.0))
    argv = plan.player(0.5)
    assert argv[argv.index("--start-offset") + 1] == "5"
    assert argv[argv.index("--rate") + 1] == "0.5"
    whole = rebuild.Plan(survey_id="srv-test", survey_dir=sdir, bag_dir=bag_dir, bag_file=bag_file,
                         domain_id=78, params_file="x.yaml")
    assert "--start-offset" not in whole.player(1.0)

    # A window with an end: the runner stops the player after (end - start) / rate
    # of wall time, and that is a finished play, not a failed one.
    ticks = iter(x * 0.25 for x in range(10**6))
    system = FakeSystem(play_s=None, poses=(500,))        # the player never ends by itself
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, window=(5.0, 9.0),
                          clock=lambda: next(ticks))
    (player,) = [p for p in system.spawned if p.role == "player"]
    assert "--start-offset 5" in player.argv[2]
    assert (player.pid, SIGINT, True) in system.signals
    (attempt,) = outcome.record["attempts"]
    assert attempt["problem"] is None and attempt["kept_up"]
    assert outcome.used == "rebuild" and outcome.record["bag_seconds"] == 4.0
    assert outcome.record["window"] == [5.0, 9.0]


# --------------------------------------------------------------------------
# outputs
# --------------------------------------------------------------------------

def test_window_outputs_do_not_touch_parent_rebuild(survey):
    sdir, _ = survey
    _rebuild(sdir, _config(sdir.parent), FakeSystem())
    parent = sources.rebuild_dir(sdir)
    parent_record = (parent / "rebuild.json").read_bytes()
    parent_map = (parent / "map.pcd").read_bytes()
    parent_odom = sorted(p.name for p in (parent / "odometry").iterdir())

    # Not the parent's finished record (same bag): the window runs; `fresh`
    # clears the window's own folder only.
    for fresh in (False, True):
        system = FakeSystem(poses=(500,))
        outcome, _ = _rebuild(sdir, _config(sdir.parent), system, window=(5.0, None), fresh=fresh)
        assert len(system.spawned) == 3 and outcome.used == "rebuild"

    out = sdir / "pipeline" / "rebuild-5-end"
    assert sources.rebuild_dir(sdir, (5.0, None)) == out
    assert sources.rebuild_dir(sdir, (2960.5, 3000.0)).name == "rebuild-2960.5-3000"
    assert (out / "map.pcd").is_file() and sources.rebuilt_odometry_file(sdir, (5.0, None))
    record = json.loads((out / "rebuild.json").read_text())
    assert record["window"] == [5.0, None] and record["used"] == "rebuild"
    assert sources.read_record(sdir, (5.0, None))["window"] == [5.0, None]
    # the parent is exactly as it was, and the pipeline still reads it
    assert (parent / "rebuild.json").read_bytes() == parent_record
    assert (parent / "map.pcd").read_bytes() == parent_map
    assert sorted(p.name for p in (parent / "odometry").iterdir()) == parent_odom
    assert "window" not in sources.read_record(sdir)
    assert sources.choose(sdir, sources.find_lidar_bag(sdir)[1]).map_file == parent / "map.pcd"

    # a reused window is the window's own record
    again = FakeSystem()
    outcome, _ = _rebuild(sdir, _config(sdir.parent), again, window=(5.0, None))
    assert again.spawned == [] and outcome.record["window"] == [5.0, None]


# --------------------------------------------------------------------------
# keeping up: the window's own scans
# --------------------------------------------------------------------------

def _long_bag(root: Path) -> Path:
    """36,141 lidar scans at 10 Hz, the bag's first message an IMU sample 0.5 s
    before the first scan (the bag starts there, not at the first scan)."""
    sdir = root / "srv-long"
    (sdir / "bag").mkdir(parents=True)
    t0 = 1_765_000_000_000_000_000
    messages = [("/livox/imu", "sensor_msgs/msg/Imu", t0, b"\x00\x01\x00\x00")]
    messages += [("/livox/lidar", "livox_ros_driver2/msg/CustomMsg", t0 + 500_000_000 + i * 100_000_000,
                  b"\x00\x01\x00\x00") for i in range(36_141)]
    write_mcap(sdir / "bag" / "bag_0.mcap", messages)
    write_metadata(sdir / "bag", {"/livox/lidar": 36_141, "/livox/imu": 1})
    return sdir


def test_keep_up_counts_window_scans_only(tmp_path):
    sdir = _long_bag(tmp_path)
    bag_file = sdir / "bag" / "bag_0.mcap"
    # scans 29,600 .. 36,140 lie at or after 2,960.5 s from the bag's start
    assert rebuild.window_scans(bag_file, (2960.5, None)) == (6_541, 1_765_000_000_000_000_000)
    system = FakeSystem(poses=(6_500,))
    outcome, _ = _rebuild(sdir, _config(tmp_path), system, window=(2960.5, None))
    (attempt,) = outcome.record["attempts"]
    assert (attempt["scans"], attempt["poses"], attempt["ratio"]) == (6_541, 6_500, 0.9937)
    assert attempt["kept_up"] and outcome.used == "rebuild"
    assert outcome.record["recording_scans"] == 36_141 and outcome.record["scans"] == 6_541
    # the whole bag's count would have said 18 % -- far behind
    assert 6_500 / 36_141 < 0.2


def test_window_from_header_clock():
    # t0 = 2,980 s on the lidar-header clock (0 at the first header); headers
    # are received 0.25 s after their stamp; the bag starts 0.5 s before the
    # first header's receive time.
    epoch = 1_765_000_000_000_000_000
    start = rebuild.window_from_header_clock(2980.0, epoch_ns=epoch, clock_offset_s=0.25,
                                             bag_start_ns=epoch + 250_000_000 - 500_000_000)
    assert start == pytest.approx(2980.5)


# --------------------------------------------------------------------------
# the legs check stops a window before the upload
# --------------------------------------------------------------------------

def test_flagged_window_legs_check_stops_before_upload(survey, config_for, monkeypatch):
    sdir, _ = survey
    monkeypatch.setattr(rebuild.legs_check, "compare", _flagged)
    rebuilder = functools.partial(rebuild.rebuild_survey, system=FakeSystem(poses=(500, 500)),
                                  save=FakeSave(), env=ENV, recorder_wait_s=0.0, settle_s=0.0,
                                  poll_s=0.005)
    with FakeBackend() as backend:
        result = asyncio.run(process_survey(sdir, MERGE_PARAMS, None, rebuilder=rebuilder,
                                            config=config_for(backend.url, rebuild=RebuildOptions()),
                                            window=(5.0, None)))
    # done (not failed), with the check's numbers, and nothing sent
    assert result.error is None
    assert backend.uploads == [] and not any(m == "POST" for m, _ in backend.requests)
    legs = result.details["rebuild"]["legs"]
    assert legs["available"] and not legs["agrees"]
    assert (legs["flagged_s"], legs["max_m"]) == (42.0, 31.5)
    assert result.details["rebuild"]["uploaded"] is False
    assert result.details["rebuild"]["window"] == [5.0, None]
    assert result.warnings and "Nothing was uploaded" in result.warnings[0]
    record = sources.read_record(sdir, (5.0, None))
    assert record["stopped"] and record["used"] == "rebuild"
    assert not (sdir / "pipeline" / "rebuild" / "rebuild.json").exists()


def test_a_window_that_was_not_rebuilt_never_falls_back_to_the_live_map(survey, config_for):
    sdir, _ = survey
    rebuilder = functools.partial(rebuild.rebuild_survey, system=FakeSystem(poses=(0.5, 0.5)),
                                  save=FakeSave(), env=ENV, recorder_wait_s=0.0, settle_s=0.0,
                                  poll_s=0.005)
    with FakeBackend() as backend:
        result = asyncio.run(process_survey(sdir, MERGE_PARAMS, None, rebuilder=rebuilder,
                                            config=config_for(backend.url, rebuild=RebuildOptions()),
                                            window=(5.0, None)))
    assert result.error and "was not rebuilt" in result.error
    assert backend.uploads == []


# --------------------------------------------------------------------------
# Review Focus 3: a window the bag cannot give is refused before anything spawns
# --------------------------------------------------------------------------

def test_window_past_end_refused(survey):
    sdir, _ = survey
    for window in ((11.9, None), (30.0, 40.0), (5.0, 5.0), (6.0, 4.0), (-1.0, None)):
        with pytest.raises(PipelineRefused) as refused:
            rebuild.check_window(11.9, window)
        assert refused.value.code == "REJECTED_MERGE_WINDOW"
        assert str(refused.value).startswith("REJECTED_MERGE_WINDOW: ")
    rebuild.check_window(11.9, (5.0, None))
    system = FakeSystem()
    with pytest.raises(PipelineRefused):
        _rebuild(sdir, _config(sdir.parent), system, window=(12.0, None))
    assert system.spawned == []
    assert not sources.rebuild_dir(sdir, (12.0, None)).exists()


def test_window_too_short_refused(survey, config_for):
    sdir, _ = survey
    from survey_pipeline.merge_seed import GRAVITY_WINDOW_S
    with pytest.raises(PipelineRefused) as refused:
        rebuild.check_window(11.9, (5.0, 5.0 + GRAVITY_WINDOW_S + 0.5))
    assert refused.value.code == "REJECTED_MERGE_WINDOW"
    with pytest.raises(PipelineRefused):
        rebuild.check_window(11.9, (11.9 - GRAVITY_WINDOW_S - 0.5, None))   # to the end, too short
    rebuild.check_window(11.9, (5.0, 5.0 + GRAVITY_WINDOW_S + 1.0))
    # process_survey hands the refusal on to the bridge: it is not a failed rebuild
    system = FakeSystem()
    rebuilder = functools.partial(rebuild.rebuild_survey, system=system, save=FakeSave(), env=ENV,
                                  recorder_wait_s=0.0, settle_s=0.0, poll_s=0.005)
    with FakeBackend() as backend:
        with pytest.raises(PipelineRefused):
            asyncio.run(process_survey(sdir, MERGE_PARAMS, None, rebuilder=rebuilder,
                                       config=config_for(backend.url, rebuild=RebuildOptions()),
                                       window=(10.0, None)))
        assert backend.requests == []
    assert system.spawned == []


def test_the_preview_hears_the_windows_scans_and_length(survey):
    from test_rebuild import RecordingWatch
    sdir, _ = survey
    system = FakeSystem(poses=(500,))
    watch = RecordingWatch(system)
    outcome, _ = _rebuild(sdir, _config(sdir.parent), system, window=(5.0, None), watch=watch)
    info = next(h[1] for h in watch.heard if h[0] == "attempt_started")
    assert info["scans"] == outcome.record["scans"] < outcome.record["recording_scans"]
    assert info["bag_seconds"] == pytest.approx(outcome.record["recording_seconds"] - 5.0)
    assert outcome.record["attempts"][0]["preview"] is True
    assert watch.heard[-1][0] == "finished" and watch.heard[-1][1]["window"] == [5.0, None]


# --------------------------------------------------------------------------
# a window's take reaches the survey store, flagged or not
# --------------------------------------------------------------------------

def test_a_flagged_window_uploads_its_take_on_the_survey_axis_and_no_map(survey, config_for,
                                                                       monkeypatch):
    sdir, synthetic = survey
    monkeypatch.setattr(rebuild.legs_check, "compare", _flagged)
    rebuilder = functools.partial(rebuild.rebuild_survey,
                                  system=FakeSystem(survey=synthetic, poses=(1.0, 1.0)),
                                  save=FakeSave(), env=ENV, recorder_wait_s=0.0, settle_s=0.0,
                                  poll_s=0.005)
    with FakeBackend() as backend:
        result = asyncio.run(process_survey(sdir, MERGE_PARAMS, None, rebuilder=rebuilder,
                                            config=config_for(backend.url, rebuild=RebuildOptions()),
                                            window=(5.0, None)))
        surveys = backend.surveys
    assert result.error is None and result.details["rebuild"]["uploaded"] is False
    # no map: nothing posted
    assert backend.uploads == [] and not any(m == "POST" for m, _ in backend.requests)
    # the take, on the survey store's own axis
    key = ("srv-test", "manual-tail-5-end")
    # as the backend's put_take keeps it: validated as ReplayTake
    from shared.schemas.survey_replay import ReplayTake
    take = ReplayTake.model_validate(surveys["takes"][key]).model_dump(mode="json")
    assert take["kind"] == "tail"
    offset = take["path_t0_bag_s"]
    assert offset is not None and 0.0 <= offset < 2.0
    assert take["window_start_s"] == pytest.approx(5.0 - offset, abs=1e-6)
    assert take["source"] == "replay" and "segments.json" in surveys["files"][key]
    assert result.details["window_take"]["take_id"] == "manual-tail-5-end"
    assert result.details["window_take"]["path_t0_bag_s"] == offset
    # the parent's record, made here only because the store had none
    assert surveys["records"]["srv-test"]["survey_id"] == "srv-test"


def test_the_original_take_publishes_the_offset_to_the_bag(survey, config_for):
    """path_t0_bag_s: seconds from the bag's start to the survey axis's zero
    (the original take's first FAST-LIO2 pose), so the console can give a
    window's start in bag seconds."""
    from survey_pipeline import mcap_lite
    from survey_pipeline.pipeline import run_process
    sdir, _ = survey
    with FakeBackend() as backend:
        result = run_process(sdir, PARAMS, config_for(backend.url), None)
        from shared.schemas.survey_replay import ReplayTake
        original = ReplayTake.model_validate(backend.surveys["takes"][("srv-test", "original")])
    assert result.error is None, result.error
    assert original.kind is None and "path_t0_bag_s" not in " ".join(original.warnings)
    bag_file = sources.find_lidar_bag(sdir)[1]
    first_log, first_pose, lags = None, None, []
    with open(bag_file, "rb") as handle:
        for _s, channel, message in mcap_lite.Reader(handle).iter_messages():
            first_log = message.log_time if first_log is None else min(first_log, message.log_time)
            if channel.topic == "/livox/lidar":
                lags.append(message.log_time - legs_check.header_stamp(message.data[:16]))
            if channel.topic == "/Odometry":
                stamp = legs_check.header_stamp(message.data[:16])
                first_pose = stamp if first_pose is None else min(first_pose, stamp)
    lag = sorted(lags[::10])[len(lags[::10]) // 2]
    # the same bag start the rebuild cuts a window on, so store_s + offset is
    # the window's own clock
    assert rebuild.window_scans(bag_file, (5.0, None))[1] == first_log
    assert original.path_t0_bag_s == pytest.approx((first_pose + lag - first_log) / 1e9, abs=2e-3)


def test_an_unknown_bag_clock_is_said_never_mixed(survey, monkeypatch):
    """Without path_t0_bag_s a take says so in its warnings, and a window's
    take is refused rather than given bag seconds as axis seconds."""
    from survey_pipeline import replay
    sdir, _ = survey
    monkeypatch.setattr(replay, "bag_clock", lambda *_a, **_kw: (None, None))
    original = replay.original_take(sdir, "srv-test", lambda: "T")
    assert original.take["path_t0_bag_s"] is None and replay.NO_BAG_CLOCK in original.take["warnings"]
    bag_file = sources.find_lidar_bag(sdir)[1]
    with pytest.raises(ValueError, match="path_t0_bag_s"):
        replay.window_take(sdir, "srv-test", bag_file, (5.0, None), lambda: "T")


def test_the_bag_clock_reads_only_the_bags_head(survey, monkeypatch):
    """bag_clock stops after LAG_SCANS lidar headers: a survey bag is gigabytes."""
    from survey_pipeline import replay
    sdir, _ = survey
    bag_file = sources.find_lidar_bag(sdir)[1]
    full_start, full_lag = replay.bag_clock(bag_file)
    assert full_start == rebuild.window_scans(bag_file, (5.0, None))[1] and full_lag is not None
    monkeypatch.setattr(replay, "LAG_SCANS", 3)
    seen = []
    real = replay.mcap_lite.make_reader

    def counting(handle):
        reader = real(handle)
        inner = reader.iter_messages

        def iter_messages(topics=None):
            for item in inner(topics):
                seen.append(item[1].topic)
                yield item
        reader.iter_messages = iter_messages
        return reader
    monkeypatch.setattr(replay.mcap_lite, "make_reader", counting)
    assert replay.bag_clock(bag_file, start_ns=full_start)[0] == full_start
    assert seen == ["/livox/lidar"] * 3


def test_offset_and_window_cut_share_one_bag_start(survey, config_for):
    """The console gives a window as axis_s + the ORIGINAL take's
    path_t0_bag_s; the rebuild cuts it from the bag's start. Both use ONE
    definition (the earliest message, the summary's Statistics) -- never
    metadata.yaml's starting_time, here written a second early and wrong."""
    from bagkit import add_statistics
    from survey_pipeline import mcap_lite, replay
    from survey_pipeline.pipeline import run_process
    sdir, _ = survey
    bag_dir, bag_file = sources.find_lidar_bag(sdir)
    lidar = []                                   # (log_time, header) of every scan
    first_log = None
    with open(bag_file, "rb") as handle:
        for _s, channel, message in mcap_lite.Reader(handle).iter_messages():
            first_log = message.log_time if first_log is None else min(first_log, message.log_time)
            if channel.topic == "/livox/lidar":
                lidar.append((message.log_time, legs_check.header_stamp(message.data[:16])))
    add_statistics(bag_file, first_log)
    meta = bag_dir / "metadata.yaml"
    text = meta.read_text() if meta.exists() else "rosbag2_bagfile_information:\n"
    meta.write_text(text + "  starting_time:\n    nanoseconds_since_epoch: {}\n"
                    .format(first_log - 1_000_000_000))
    assert replay._metadata_times(bag_file)[0] == first_log - 1_000_000_000   # the decoy is read
    assert mcap_lite.statistics_start_time(bag_file) == first_log
    assert replay.bag_clock(bag_file)[0] == rebuild.window_scans(bag_file, None)[1] == first_log

    with FakeBackend() as backend:
        result = run_process(sdir, PARAMS, config_for(backend.url), None)
        original = backend.surveys["takes"][("srv-test", "original")]
    assert result.error is None, result.error
    offset = original["path_t0_bag_s"]
    paths = json.loads(backend.surveys["files"][("srv-test", "original")]["paths.json"])
    axis_zero_ns = None
    with open(bag_file, "rb") as handle:
        for _s, _channel, message in mcap_lite.Reader(handle).iter_messages(topics=["/Odometry"]):
            stamp = legs_check.header_stamp(message.data[:16])
            axis_zero_ns = stamp if axis_zero_ns is None else min(axis_zero_ns, stamp)
    assert paths["take"][0][0] == 0.0
    # Pick a scan well inside the bag; its time on the survey's axis, given the
    # console's way, must start the window exactly at that scan.
    k = len(lidar) // 2
    axis_s = (lidar[k][1] - axis_zero_ns) / 1e9
    start_bag = axis_s + offset - 0.002            # 2 ms of rounding room; scans are 100 ms apart
    scans, start, _ = rebuild.scan_window(bag_file, (start_bag, None))
    assert start == first_log
    assert scans == len(lidar) - k


# --------------------------------------------------------------------------
# the live path's break (stop at a broken lidar path) and a window
# --------------------------------------------------------------------------

def test_a_window_is_not_cut_at_the_live_paths_break(survey, monkeypatch):
    """The whole bag stops replaying at the live path's break; a tail window,
    the recovery from that break, is never cut there (its times count from the
    survey's start, not the window's) -- it is judged on its own path."""
    sdir, _ = survey
    asked = []

    async def broke(self):
        asked.append(self.plan.window)
        return {"at_s": 40.0, "at": "40 s", "cut_s": 30.0, "speed_mps": 41.0, "of_s": 60.0}

    monkeypatch.setattr(rebuild._Legs, "live_break", broke)
    whole, _ = _rebuild(sdir, _config(sdir.parent), FakeSystem())
    assert whole.record["cut"]["cut_s"] == 30.0
    assert whole.record["attempts"][0]["stop_at_s"] == 30.0

    outcome, _ = _rebuild(sdir, _config(sdir.parent), FakeSystem(poses=(500,)), window=(5.0, None))
    assert asked == [None]
    assert "cut" not in outcome.record
    assert all("stop_at_s" not in a for a in outcome.record["attempts"])
    assert outcome.used == "rebuild" and outcome.stop is None


def test_an_operator_stop_cannot_be_combined_with_a_window(survey):
    """stop_at_s counts from the recording's start and a window's scans from its own,
    so the two together are refused before anything is spawned."""
    sdir, _ = survey
    system = FakeSystem()
    with pytest.raises(rebuild.PipelineError, match="cannot be combined"):
        _rebuild(sdir, _config(sdir.parent), system, window=(5.0, 9.0), params={"stop_at_s": 60.0})
    assert not system.spawned
