"""legs_check.py: a survey's FAST-LIO2 path against the robot's legs.

A synthetic survey: the robot stands, walks one corridor, turns, walks
another, stands. FAST-LIO2's path is in camera_init (the IMU's own frame at
start, pitched 19 deg nose-down like rover-jetson's mount); the legs are in
their own odometry frame, turned and scaled 0.88, stamped on a robot clock
5000 s away, and received on the lidar's clock plus 0.12 s -- as the real bags
are. Then the two ways the real surveys went wrong are put in: a slide while
standing (2026-11-18/19) and a corridor read 12 % long (the drift a loop-free
mall corridor would show).
"""
from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import numpy as np
import pytest

from bagkit import (T0_NS, _cdr_string, custom_msg_cdr, odometry_cdr, quat_from_matrix, write_mcap,
                    write_metadata, write_pcd)
from survey_pipeline import legs_check as lc
from survey_pipeline import sources
from survey_pipeline.common import PipelineResult
from survey_pipeline import pipeline

PITCH = math.radians(19.0)
DURATION = 150.0
SPEED = 0.6
RECEIVE_LAG_NS = 120_000_000
ROBOT_CLOCK_NS = 5000 * 10**9
LEG_YAW = 0.7
LEG_SCALE = 0.88


def ry(a):
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def rz(a):
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def true_pose(t):
    """(x, y, heading): stand 10 s, 30 s along x, turn left in place 10 s,
    60 s along y, stand."""
    if t < 10:
        return 0.0, 0.0, 0.0
    if t < 40:
        return SPEED * (t - 10), 0.0, 0.0
    x = SPEED * 30
    if t < 50:
        return x, 0.0, (t - 40) / 10 * math.pi / 2
    if t < 110:
        return x, SPEED * (t - 50), math.pi / 2
    return x, SPEED * 60, math.pi / 2


def no_change(t, x, y):
    return x, y


def slide(t, x, y):
    """Standing at the end of the second corridor, 120-130 s, the lidar
    odometry slides 6 m back along it and stays there."""
    if t < 120:
        return x, y
    return x, y - 6.0 * min((t - 120) / 10, 1.0)


def long_corridor(t, x, y):
    """The first corridor (10-40 s, along x) read 12 % long: 0.14 m per 2 s, under
    the slip threshold, 2.2 m over the corridor."""
    return x + 0.12 * SPEED * min(max(t - 10, 0), 30), y


def imu_cdr(stamp, acc):
    body = bytearray(struct.pack("<iI", stamp // 10**9, stamp % 10**9))
    body += _cdr_string("livox_frame")
    while len(body) % 8:
        body.append(0)
    body += struct.pack("<4d", 0, 0, 0, 1) + bytes(9 * 8)
    body += struct.pack("<3d", 0, 0, 0) + bytes(9 * 8)
    body += struct.pack("<3d", *acc) + bytes(9 * 8)
    return b"\x00\x01\x00\x00" + bytes(body)


def lio_poses(error=no_change, duration=DURATION):
    """FAST-LIO2's /Odometry: header stamps on the lidar clock, camera_init frame."""
    start = ry(PITCH)                     # the IMU at start, in the level world
    out = []
    for i in range(int(duration * 10)):
        t = i / 10
        x, y, h = true_pose(t)
        x, y = error(t, x, y)
        world = np.array([x, y, 0.3])
        pos = start.T @ world
        rot = start.T @ rz(h) @ ry(PITCH)
        out.append((T0_NS + i * 100_000_000, tuple(pos), quat_from_matrix(rot)))
    return out


def survey_messages(live_error=no_change, legs=True, duration=DURATION):
    msgs = []
    up_in_imu = ry(PITCH).T @ np.array([0, 0, 1.0])
    for i in range(int(duration * 200)):
        stamp = T0_NS + i * 5_000_000
        if i < 400:
            msgs.append((stamp + RECEIVE_LAG_NS, "/livox/imu", "sensor_msgs/msg/Imu",
                         imu_cdr(stamp, tuple(up_in_imu))))
        if i % 20 == 0:
            msgs.append((stamp + RECEIVE_LAG_NS, "/livox/lidar", "livox_ros_driver2/msg/CustomMsg",
                         custom_msg_cdr(stamp, np.zeros((0, 3)))))
        if legs and i % 4 == 0:               # 50 Hz
            t = i / 200
            x, y, h = true_pose(t)
            c, s = math.cos(LEG_YAW), math.sin(LEG_YAW)
            lx, ly = LEG_SCALE * (c * x - s * y) + 3.0, LEG_SCALE * (s * x + c * y) - 1.0
            msgs.append((stamp + RECEIVE_LAG_NS, "/foot_odom/data", "nav_msgs/msg/Odometry",
                         odometry_cdr(stamp + ROBOT_CLOCK_NS, (lx, ly, 0.35),
                                      quat_from_matrix(rz(h + LEG_YAW)))))
    for stamp, pos, q in lio_poses(live_error, duration):
        msgs.append((stamp + 20_000_000, "/Odometry", "nav_msgs/msg/Odometry",
                     odometry_cdr(stamp, pos, q)))
    msgs.sort(key=lambda m: m[0])
    return [(topic, kind, t, data) for t, topic, kind, data in msgs]


def write_survey(root: Path, name="srv-legs", live_error=no_change, legs=True) -> Path:
    sdir = root / name
    bag = sdir / "bag"
    bag.mkdir(parents=True)
    messages = survey_messages(live_error, legs)
    write_mcap(bag / "bag_0.mcap", messages)
    counts = {}
    for topic, *_ in messages:
        counts[topic] = counts.get(topic, 0) + 1
    write_metadata(bag, counts)
    write_pcd(sdir / "map.pcd", np.random.default_rng(0).uniform(-5, 5, (500, 3)))
    return sdir


def check(tmp_path, live_error=no_change, legs=True):
    sdir = write_survey(tmp_path, live_error=live_error, legs=legs)
    return lc.check_files(sdir / "bag" / "bag_0.mcap", source="live")


# --------------------------------------------------------------------------
# the check
# --------------------------------------------------------------------------

def test_a_path_that_matches_the_legs_agrees(tmp_path):
    c = check(tmp_path)
    assert c.available and c.agrees and c.stretches == []
    # gravity found the 19 deg mount; the legs went onto the lidar clock by the receive lag
    assert c.levelled and c.clock_offset_s == pytest.approx(0.12, abs=1e-3)
    assert c.scale_fitted and c.scale == pytest.approx(LEG_SCALE, abs=0.01)
    assert c.median_m < 0.02 and c.max_m < 0.1
    assert c.windows == pytest.approx(DURATION - 2, abs=2)
    assert lc.describe(c) is None
    t, lio_m, legs_m, diff = c.series[20]
    assert lio_m == pytest.approx(2 * SPEED, abs=0.05) and legs_m == pytest.approx(2 * SPEED, abs=0.05)


def test_a_slide_while_standing_is_one_stretch_with_when_and_where(tmp_path):
    c = check(tmp_path, live_error=slide)
    assert c.available and not c.agrees
    (s,) = c.stretches
    assert s["kind"] == "slip"
    assert 117 <= s["start_s"] <= 120 and 130 <= s["end_s"] <= 133
    assert s["max_m"] == pytest.approx(1.2, abs=0.15)         # 6 m over 10 s, per 2 s
    assert s["legs_m"] < 0.2 and s["lio_m"] > 4
    # where: track.csv's frame (camera_init, unlevelled), at the end of the second corridor
    start = ry(PITCH).T @ np.array([SPEED * 30, SPEED * 60, 0.3])
    assert s["at"] == pytest.approx([start[0], start[1]], abs=0.15)
    text = lc.describe(c)
    assert "slipped" in text and "from 1:5" in text and "up to 1.2 m" in text
    assert text.endswith("Check the map there before you activate it")


def test_a_corridor_read_long_is_drift_not_a_slip(tmp_path):
    c = check(tmp_path, live_error=long_corridor)
    assert not c.agrees
    kinds = {s["kind"] for s in c.stretches}
    assert kinds == {"drift"}, c.stretches
    worst = max(c.stretches, key=lambda s: s["max_m"])
    assert worst["percent"] == pytest.approx(12, abs=3)
    assert worst["start_s"] < 40 and worst["end_s"] > 10
    text = lc.describe(c)
    assert "longer than the legs walked" in text and "stretched" in text


def test_the_scale_is_fitted_from_where_both_walked(tmp_path):
    c = check(tmp_path, live_error=slide)
    assert c.scale_fitted and c.scale == pytest.approx(LEG_SCALE, abs=0.01)


def test_without_legs_the_check_says_why_and_warns_nothing(tmp_path):
    c = check(tmp_path, legs=False)
    assert not c.available and not c.agrees
    assert "/foot_odom/data" in c.why
    assert lc.describe(c) is None


def test_a_check_survives_its_json(tmp_path):
    c = check(tmp_path, live_error=slide)
    lc.save(tmp_path / "legs.json", c)
    back = lc.from_json(lc.load(tmp_path / "legs.json"))
    assert back.stretches == c.stretches and back.scale == c.scale and back.agrees is False
    assert lc.describe(back) == lc.describe(c)
    assert json.loads((tmp_path / "legs.json").read_text())["agrees"] is False


def test_levelling_and_headings_by_hand():
    L = lc.level_from_up(tuple(ry(PITCH).T @ np.array([0, 0, 1.0])))
    up = lc._apply(L, tuple(ry(PITCH).T @ np.array([0, 0, 1.0])))
    assert up == pytest.approx((0, 0, 1), abs=1e-9)
    assert lc.level_from_up((0, 0, 2)) == lc.IDENTITY
    assert lc._unwrap([3.1, -3.1, -3.0]) == pytest.approx([3.1, 2 * math.pi - 3.1, 2 * math.pi - 3.0])


# --------------------------------------------------------------------------
# in the pipeline
# --------------------------------------------------------------------------

def test_the_pipeline_checks_the_live_path_itself_when_there_is_no_rebuild(tmp_path):
    sdir = write_survey(tmp_path, live_error=slide)
    inputs = pipeline.Inputs(sdir)
    inputs.work.mkdir(parents=True, exist_ok=True)
    result = PipelineResult(survey_id="srv-legs")
    state = {}
    pipeline._check_legs(inputs, None, state, result)
    data = json.loads((inputs.work / "legs_check.json").read_text())
    assert data["source"] == "live" and data["agrees"] is False and len(data["series"]) > 100
    assert result.details["legs_check"]["agrees"] is False
    assert "series" not in result.details["legs_check"]
    (warning,) = result.warnings
    assert "the map's path" in warning.lower() and "slipped" in warning
    assert state["legs"] == {"available": True, "agrees": False,
                             "flagged_s": data["flagged_s"]}


def test_the_pipeline_uses_the_rebuilds_own_comparison(tmp_path):
    sdir = write_survey(tmp_path)
    out = sources.rebuild_dir(sdir)
    (out / "odometry").mkdir(parents=True)
    write_mcap(out / "odometry" / "odometry_0.mcap",
               [("/Odometry", "nav_msgs/msg/Odometry", s, odometry_cdr(s, p, q))
                for s, p, q in lio_poses(slide)])
    write_pcd(out / "map.pcd", np.zeros((10, 3)))
    saved = lc.check_files(sdir / "bag" / "bag_0.mcap", out / "odometry", "rebuild attempt 2")
    lc.save(out / "legs-2.json", saved)
    record = {"used": "rebuild", "map": "map.pcd", "odometry": "odometry", "why": "kept up",
              "legs": {"file": "legs-2.json", "used": saved.summary(), "live": None}}
    sources.write_record(sdir, record)
    inputs = pipeline.Inputs(sdir)
    assert inputs.source == "rebuild"
    inputs.work.mkdir(parents=True, exist_ok=True)
    result = PipelineResult(survey_id="srv-legs")
    pipeline._check_legs(inputs, record, {}, result)
    data = json.loads((inputs.work / "legs_check.json").read_text())
    assert data["source"] == "rebuild" and data["stretches"] == json.loads(
        json.dumps(saved.stretches))
    (warning,) = result.warnings
    assert warning.startswith("The rebuilt map's path and the robot's legs disagree")


def test_a_rebuild_that_kept_up_needs_no_live_map(tmp_path):
    # Stop & save with no live map.pcd (FAST-LIO2 dead at /map_save) goes on
    # to processing (survey_controller NO_LIVE_MAP): the pipeline's inputs
    # must then come from the rebuild without looking for the live map.
    sdir = write_survey(tmp_path)
    out = sources.rebuild_dir(sdir)
    out.mkdir(parents=True, exist_ok=True)
    write_pcd(out / "map.pcd", np.zeros((10, 3)))
    poses = lio_poses()
    odom = out / "odometry"
    odom.mkdir()
    write_mcap(odom / "odometry_0.mcap", [("/Odometry", "nav_msgs/msg/Odometry", s + 1, odometry_cdr(s, p, q))
                                          for s, p, q in poses])
    write_metadata(odom, {"/Odometry": len(poses)})
    sources.write_record(sdir, {"used": "rebuild", "map": "map.pcd", "odometry": "odometry", "why": "kept up"})
    (sdir / "map.pcd").unlink()
    inputs = pipeline.Inputs(sdir)
    assert inputs.source == "rebuild" and inputs.map_file == out / "map.pcd"
    # ... and with no rebuild to use, the error names the live map (the recording is kept)
    sources.write_record(sdir, {"used": "live", "why": "the rebuild could not keep up"})
    with pytest.raises(Exception, match="map_save"):
        pipeline.Inputs(sdir)


# --------------------------------------------------------------------------
# as the rebuild's acceptance test
# --------------------------------------------------------------------------

from test_rebuild import SIGINT, FakeSystem, _config, _rebuild  # noqa: E402

SCANS = int(DURATION * 10)


class PathSystem(FakeSystem):
    """FakeSystem whose recorder writes a given FAST-LIO2 path per attempt."""

    def __init__(self, paths, **kw):
        super().__init__(scans=SCANS, **kw)
        self.paths = paths

    def _write_odometry(self, proc):
        poses = self.paths[min(self.attempt, len(self.paths)) - 1]
        wanted = self.poses[min(self.attempt, len(self.poses)) - 1]
        n = int(round(wanted * self.scans)) if isinstance(wanted, float) else int(wanted)
        proc.odometry_dir.mkdir(parents=True, exist_ok=True)
        write_mcap(proc.odometry_dir / "odometry_0.mcap",
                   [("/Odometry", "nav_msgs/msg/Odometry", s + 1, odometry_cdr(s, p, q))
                    for s, p, q in poses[:n]])
        write_metadata(proc.odometry_dir, {"/Odometry": n})


def _record(sdir):
    return json.loads(sources.record_path(sdir).read_text())


def test_a_rebuild_that_agrees_is_used_and_the_live_slide_is_on_record(tmp_path):
    sdir = write_survey(tmp_path, live_error=slide)
    system = PathSystem([lio_poses()])
    outcome, seen = _rebuild(sdir, _config(tmp_path), system)
    assert outcome.used == "rebuild" and outcome.warning is None
    record = _record(sdir)
    assert len(record["attempts"]) == 1 and record["used_attempt"] == 1
    assert record["attempts"][0]["legs"]["agrees"] is True
    assert record["legs"]["file"] == "legs-1.json" and record["legs"]["used"]["agrees"] is True
    assert record["legs"]["live"]["agrees"] is False          # what the live map would have been
    assert (sources.rebuild_dir(sdir) / "legs-live.json").is_file()
    assert any(stage.startswith("checking the rebuilt path") for stage, _ in seen)
    log = (sdir / "pipeline" / "pipeline.log").read_text()
    assert "attempt 1 against the legs: agrees" in log


def test_a_rebuild_that_slides_is_run_again_slower_and_the_clean_one_used(tmp_path):
    sdir = write_survey(tmp_path, live_error=slide)
    system = PathSystem([lio_poses(slide), lio_poses()])
    outcome, _ = _rebuild(sdir, _config(tmp_path), system)
    record = _record(sdir)
    assert [a["rate"] for a in record["attempts"]] == [1.0, 0.5]
    assert [a["legs"]["agrees"] for a in record["attempts"]] == [False, True]
    assert outcome.used == "rebuild" and record["used_attempt"] == 2 and outcome.warning is None
    out = sources.rebuild_dir(sdir)
    assert not (out / "map-attempt1.pcd").exists() and not (out / "odometry-attempt1").exists()
    assert "DISAGREES for 1" in (sdir / "pipeline" / "pipeline.log").read_text()


def test_when_both_slide_the_lesser_is_used_with_a_warning(tmp_path):
    sdir = write_survey(tmp_path)
    worse = lambda t, x, y: long_corridor(t, *slide(t, x, y))  # noqa: E731
    system = PathSystem([lio_poses(slide), lio_poses(worse)])
    outcome, _ = _rebuild(sdir, _config(tmp_path), system)
    record = _record(sdir)
    first, second = record["attempts"]
    assert first["legs"]["flagged_s"] < second["legs"]["flagged_s"]
    assert outcome.used == "rebuild" and record["used_attempt"] == 1
    # attempt 1's path is back where the pipeline reads it
    restored = lc.check_files(sdir / "bag" / "bag_0.mcap", sources.rebuilt_odometry_file(sdir))
    assert restored.flagged_s == first["legs"]["flagged_s"]
    assert record["legs"]["file"] == "legs-1.json"
    assert outcome.warning.startswith("The rebuilt map's path and the robot's legs disagree")


def test_a_single_pass_that_slides_keeps_its_map(tmp_path):
    # RebuildOptions.retry False (the survey chose one pass, 0.0.63): the
    # attempt used to be set aside for a second pass that never ran, then
    # deleted, with rebuild.json still saying "used: rebuild".
    sdir = write_survey(tmp_path)
    system = PathSystem([lio_poses(slide)])
    outcome, _ = _rebuild(sdir, _config(tmp_path, retry=False), system)
    record = _record(sdir)
    assert len(record["attempts"]) == 1
    assert outcome.used == "rebuild" and record["used_attempt"] == 1
    assert sources.rebuilt_odometry_file(sdir).is_file()            # where the pipeline reads it
    assert (sources.rebuild_dir(sdir) / sources.REBUILD_MAP).is_file()
    assert outcome.warning.startswith("The rebuilt map's path and the robot's legs disagree")


def test_the_rebuild_itself_needs_no_live_map(tmp_path):
    sdir = write_survey(tmp_path)
    (sdir / "map.pcd").unlink()                    # FAST-LIO2 saved nothing at Stop & save
    outcome, _ = _rebuild(sdir, _config(tmp_path), PathSystem([lio_poses()]))
    assert outcome.used == "rebuild" and _record(sdir)["used_attempt"] == 1
    inputs = pipeline.Inputs(sdir)
    assert inputs.source == "rebuild" and inputs.map_file.is_file()


def test_turned_off_the_first_attempt_that_kept_up_is_used(tmp_path):
    sdir = write_survey(tmp_path)
    system = PathSystem([lio_poses(slide)])
    outcome, _ = _rebuild(sdir, _config(tmp_path, legs_check=False), system)
    record = _record(sdir)
    assert outcome.used == "rebuild" and len(record["attempts"]) == 1 and outcome.warning is None
    assert record["legs"]["used"]["available"] is False
    assert "SURVEY_LEGS_CHECK=0" in record["legs"]["used"]["why"]


def test_a_live_fallback_warns_about_the_live_slide_too(tmp_path):
    sdir = write_survey(tmp_path, live_error=slide)
    system = PathSystem([lio_poses()], poses=(0.5, 0.5))
    outcome, _ = _rebuild(sdir, _config(tmp_path), system)
    record = _record(sdir)
    assert outcome.used == "live" and record["legs"]["file"] == "legs-live.json"
    assert "not rebuilt from the recording" in outcome.warning
    assert "The live map's path and the robot's legs disagree" in outcome.warning
    # and the pipeline does not say it twice
    inputs = pipeline.Inputs(sdir)
    inputs.work.mkdir(parents=True, exist_ok=True)
    result = PipelineResult(survey_id="srv-legs")
    pipeline._check_legs(inputs, record, {}, result)
    assert result.warnings == [] and result.details["legs_check"]["agrees"] is False


def test_a_bag_without_legs_changes_nothing(tmp_path):
    sdir = write_survey(tmp_path, legs=False)
    system = PathSystem([lio_poses(slide)])
    outcome, _ = _rebuild(sdir, _config(tmp_path), system)
    record = _record(sdir)
    assert outcome.used == "rebuild" and len(record["attempts"]) == 1 and outcome.warning is None
    assert record["legs"]["used"]["available"] is False and record["legs"]["live"] is None


# --------------------------------------------------------------------------
# a path that breaks and never comes back (2026-12-15, COEX)
# --------------------------------------------------------------------------
# 49:30 into a 60 min survey FAST-LIO2's path left the building and was 600 km
# away by the end. The rebuild replayed all 60 minutes twice (3 h), the cloud
# then refused the map for a "floor tilted 69.4 deg", and the first 49 minutes
# -- which were good -- were thrown away with the rest.

def runaway(t, x, y):
    """From 100 s the path accelerates away: 10 m/s after one second, 500 m/s at the end."""
    if t < 100:
        return x, y
    return x + 5.0 * (t - 100) ** 2, y


class FastClock:
    """A clock that runs `step` seconds every time it is read."""

    def __init__(self, step=5.0):
        self.now, self.step = 0.0, step

    def __call__(self):
        self.now += self.step
        return self.now


def test_a_path_that_runs_away_is_a_break_with_when_it_began(tmp_path):
    sdir = write_survey(tmp_path, live_error=runaway)
    recording = lc.read_recording(sdir / "bag" / "bag_0.mcap")
    live = lc.compare(recording.live, recording, "live")
    found = lc.find_break(recording.live, live)
    assert found is not None
    assert 97.0 <= found["at_s"] <= 101.0                    # where the legs first disagreed
    assert found["cut_s"] == pytest.approx(found["at_s"] - lc.BREAK_MARGIN_S)
    assert found["speed_mps"] > lc.BREAK_SPEED_MPS
    assert "1:3" in found["at"] or "1:4" in found["at"]      # mm:ss into the survey


def test_without_the_legs_the_break_is_put_earlier_to_be_safe(tmp_path):
    found = lc.find_break(lio_poses(runaway))
    assert found is not None
    assert found["at_s"] <= 100.0 and found["cut_s"] <= 90.0


def test_a_slide_or_a_clean_path_is_not_a_break():
    assert lc.find_break(lio_poses()) is None
    assert lc.find_break(lio_poses(slide)) is None           # 6 m in 10 s: the map is doubled, not gone
    assert lc.find_break([]) is None


def test_the_rebuild_stops_at_the_break_and_says_what_is_missing(tmp_path):
    sdir = write_survey(tmp_path, live_error=runaway)
    recording = lc.read_recording(sdir / "bag" / "bag_0.mcap")
    cut = lc.find_break(recording.live, lc.compare(recording.live, recording, "live"))["cut_s"]
    good = lio_poses()[:int(cut * 10)]
    system = PathSystem([good], play_s=None)                 # the player would run to the end
    outcome, _ = _rebuild(sdir, _config(tmp_path), system, clock=FastClock())
    record = _record(sdir)
    assert record["cut"]["cut_s"] == pytest.approx(cut)
    assert len(record["attempts"]) == 1
    attempt = record["attempts"][0]
    assert attempt["scans"] == pytest.approx(SCANS * cut / DURATION, abs=60)   # only what was played
    assert attempt["kept_up"] is True and attempt["problem"] is None
    player = next(p for p in system.spawned if p.role == "player")
    assert (player.pid, SIGINT, True) in system.signals      # stopped, not left to play the rest
    assert outcome.used == "rebuild"
    assert "broke" in outcome.warning and "survey the rest again" in outcome.warning.lower()
    assert record["legs"]["used"]["agrees"] is True
    log = (sdir / "pipeline" / "pipeline.log").read_text()
    assert "broke" in log and "only the first" in log


def test_a_broken_path_never_reaches_the_upload(tmp_path):
    """No rebuild (it is off, or it failed): the live map holds the runaway's
    points, kilometres away. Say so; do not send it."""
    from fake_backend import FakeBackend
    from survey_pipeline.config import PipelineConfig, RebuildOptions
    sdir = write_survey(tmp_path, live_error=runaway)
    with FakeBackend() as backend:
        config = PipelineConfig(cloud_api_url=backend.url, site_id="s", robot_id="r",
                                survey_root=tmp_path, nice=0, job_poll_s=0.01,
                                http_timeout_s=10.0, rebuild=RebuildOptions(enabled=False))
        result = pipeline.run_process(sdir, {"survey_id": "srv-legs", "name": "Hall",
                                             "floor_index": 0, "map_id": None}, config)
        assert not backend.uploads
    assert result.map_id is None
    assert "lidar tracking broke" in result.error and "1:" in result.error
    assert "tilted" not in result.error
