"""Loop closure (loop_closure.py): a drifted walk that comes back through the
same places is redrawn as one floor.

The tests in the first half are numpy only and run in the bridge's venv (and
CI). The end-to-end ones need small_gicp and gtsam, which the bridge's venv
does not have: they are skipped there, and run in a venv that has them
(survey_pipeline/requirements-loopclose.txt).
"""
from __future__ import annotations

import json
import shutil

import numpy as np
import pytest

from bagkit import SCAN_NS, T0_NS, make_survey, pitch, walk
from fake_backend import FakeBackend
from survey_pipeline import legs_check, loop_closure, mcap_lite, sources
from survey_pipeline.common import PipelineError
from survey_pipeline.map_prep import load
from survey_pipeline.pipeline import run_process

# A drift FAST-LIO2 could make: 8 cm/s of rise and 0.25 deg/s of pitch. On the
# synthetic 12 s walk the return leg ends ~1.2 m above where it started.
DRIFT = dict(drift_z_m_per_s=0.08, drift_pitch_deg_per_s=0.25)
# The synthetic room is 12 m long: a revisit is anything 4 m of path apart.
SMALL = dict(min_gap_m=4.0)


def _pose(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


# --------------------------------------------------------------------------
# numpy only
# --------------------------------------------------------------------------

def test_keyframes_are_taken_every_metre_and_every_turn():
    positions = np.array([[0.1 * i, 0.0, 0.0] for i in range(31)])
    quats = np.tile([0.0, 0.0, 0.0, 1.0], (31, 1))
    picked = loop_closure.select_keyframes(positions, quats, every_m=1.0, every_deg=15.0)
    assert picked[0] == 0 and picked[-1] == 30
    assert np.allclose(np.diff(picked[:-1]), 10)
    # Turning on the spot: a keyframe per 15 deg, though nothing moved.
    yaw = np.radians(np.arange(0, 91, 5))
    turning = np.stack([np.zeros_like(yaw), np.zeros_like(yaw), np.sin(yaw / 2), np.cos(yaw / 2)], 1)
    picked = loop_closure.select_keyframes(np.zeros((len(yaw), 3)), turning, 1.0, 15.0)
    assert len(picked) == 7


def test_candidates_are_revisits_in_levelled_xy_whatever_the_height():
    # Out along x and back, the return 2 m higher (drift) -- and the frame pitched.
    out = np.array([[x, 0.0, 0.0] for x in np.arange(0, 10.5, 1.0)])
    back = np.array([[x, 0.2, 2.0] for x in np.arange(10, -0.5, -1.0)])
    P = pitch(4.0)
    positions = np.concatenate([out, back]) @ P.T
    up = P @ np.array([0.0, 0.0, 1.0])
    pairs = loop_closure.find_candidates(positions, up, min_gap_m=4.0, radius_m=1.0)
    assert pairs, "no revisit found"
    for i, j in pairs:
        assert i < 11 <= j
        assert abs(out[i, 0] - back[j - 11, 0]) < 1e-6
    # The turn itself is not a revisit (under min_gap_m of path apart).
    assert all(back[j - 11, 0] <= 8.0 for _, j in pairs)
    # Walked out only: nothing comes back.
    assert loop_closure.find_candidates(out @ P.T, up, min_gap_m=4.0, radius_m=1.0) == []


def test_a_trajectory_takes_its_keyframes_corrections_between_them():
    stamps = np.arange(5) * SCAN_NS
    positions = np.array([[float(i), 0.0, 0.0] for i in range(5)])
    quats = np.tile([0.0, 0.0, 0.0, 1.0], (5, 1))
    kf = np.array([0, 4])
    orig = [_pose(np.eye(3), positions[0]), _pose(np.eye(3), positions[4])]
    same_p, same_q = loop_closure.correct_trajectory(stamps, positions, quats, kf, orig, orig)
    assert np.allclose(same_p, positions) and np.allclose(np.abs(same_q[:, 3]), 1.0)
    # The last keyframe lifted 1 m: the poses between rise in proportion.
    opt = [orig[0], _pose(np.eye(3), positions[4] + [0, 0, 1.0])]
    new_p, _ = loop_closure.correct_trajectory(stamps, positions, quats, kf, orig, opt)
    assert np.allclose(new_p[:, 2], [0, 0.25, 0.5, 0.75, 1.0])
    assert np.allclose(new_p[:, :2], positions[:, :2])


def test_the_corrected_path_is_an_odometry_bag_the_pipeline_reads(tmp_path):
    stamps = T0_NS + np.arange(4) * SCAN_NS
    positions = np.array([[1.0, 2.0, 3.0], [1.5, 2.0, 3.0], [2.0, 2.5, 3.1], [2.5, 2.5, 3.2]])
    quats = np.array([[0, 0, 0, 1], [0, 0, 0.1, 0.995], [0, 0.05, 0, 0.9987], [0, 0, 0, 1]], float)
    folder = tmp_path / "odometry"
    loop_closure.write_odometry_bag(folder, stamps, positions, quats)
    (path,) = mcap_lite.bag_files(folder)
    assert mcap_lite.metadata_counts(folder) == {"/Odometry": 4}
    poses = legs_check.read_odometry(path)
    assert [p[0] for p in poses] == list(stamps)
    assert np.allclose([p[1] for p in poses], positions)
    norm = quats / np.linalg.norm(quats, axis=1, keepdims=True)
    assert np.allclose([p[2] for p in poses], norm)
    traj = load()["sb"].read_trajectory(path)
    assert np.allclose(traj.positions, positions)


def _fake_loopclosed(survey_dir, survey):
    """What a successful `loop-close` leaves: the clean path and a map."""
    folder = sources.loopclosed_dir(survey_dir)
    folder.mkdir(parents=True)
    stamps = np.array([s for s, _, _ in survey.clean_poses])
    loop_closure.write_odometry_bag(folder / sources.LOOPCLOSED_ODOMETRY, stamps,
                                    np.array([p for _, p, _ in survey.clean_poses]),
                                    np.array([q for _, _, q in survey.clean_poses]))
    shutil.copy(survey_dir / "map.pcd", folder / sources.LOOPCLOSED_MAP)
    sources.write_loop_record(survey_dir, {"used": sources.LOOPCLOSED, "why": "2 loops closed",
                                           "map": sources.LOOPCLOSED_MAP, "loops": {"accepted": 2}})


def test_the_loop_closed_map_is_used_only_when_asked_for(survey_root, recorded):
    survey_dir = survey_root / "srv-test"
    _, bag_file = sources.find_lidar_bag(survey_dir)
    with pytest.raises(PipelineError, match="loop-close"):
        sources.choose(survey_dir, bag_file, prefer=sources.LOOPCLOSED)
    _fake_loopclosed(survey_dir, recorded[1])
    # Never the default: plain `process` keeps the live (or rebuilt) map.
    assert sources.choose(survey_dir, bag_file).source == sources.LIVE
    chosen = sources.choose(survey_dir, bag_file, prefer=sources.LOOPCLOSED)
    assert chosen.source == sources.LOOPCLOSED
    assert chosen.map_file == sources.loopclosed_dir(survey_dir) / "map.pcd"
    # A refused loop closure is never used, even when asked for.
    sources.write_loop_record(survey_dir, {"used": None, "why": "no place was walked twice"})
    with pytest.raises(PipelineError, match="no place was walked twice"):
        sources.choose(survey_dir, bag_file, prefer=sources.LOOPCLOSED)


def test_process_with_the_loop_closed_source_uploads_its_map(survey_root, recorded, config_for):
    survey_dir = survey_root / "srv-test"
    _fake_loopclosed(survey_dir, recorded[1])
    with FakeBackend() as backend:
        result = run_process(survey_dir, {"survey_id": "srv-test", "name": "Office"},
                             config_for(backend.url), source=sources.LOOPCLOSED)
    assert result.error is None, result.error
    assert result.details["map_source"]["source"] == sources.LOOPCLOSED
    assert result.details["loop_closure"]["loops"] == {"accepted": 2}
    assert result.details["legs_check"]["source"] == sources.LOOPCLOSED
    (upload,) = backend.uploads
    assert upload["fields"]["track_frame"] == "raw"
    work = survey_dir / "pipeline"
    assert json.loads((work / "state.json").read_text())["inputs"]["source"] == sources.LOOPCLOSED


def test_a_fresh_process_keeps_the_loop_closed_map(survey_root, recorded, config_for):
    survey_dir = survey_root / "srv-test"
    _fake_loopclosed(survey_dir, recorded[1])
    with FakeBackend() as backend:
        for _ in range(2):
            result = run_process(survey_dir, {"survey_id": "srv-test", "name": "Office"},
                                 config_for(backend.url), fresh=True, source=sources.LOOPCLOSED)
            assert result.error is None, result.error
    assert sources.read_loop_record(survey_dir)["used"] == sources.LOOPCLOSED


def test_a_keyframe_held_for_minutes_stays_bounded(recorded, monkeypatch):
    """Standing still adds scans to one keyframe: they are voxelised as they
    come, and the keyframe ends up the same as if voxelised once."""
    survey_dir, _ = recorded
    _, bag_file = sources.find_lidar_bag(survey_dir)
    sb = load()["sb"]
    traj = sb.read_trajectory(bag_file)
    kf = np.array([0, len(traj.stamps) - 1])     # two keyframes: ~60 scans each
    poses = [loop_closure.pose_matrix(traj.positions[k], traj.quats[k]) for k in kf]
    once = loop_closure.keyframe_clouds(bag_file, traj, sb, kf, poses, 0.2)
    monkeypatch.setattr(loop_closure, "KEYFRAME_FLUSH_POINTS", 30_000)
    bounded = loop_closure.keyframe_clouds(bag_file, traj, sb, kf, poses, 0.2)

    def voxels(cloud):
        return {tuple(v) for v in np.floor(cloud / 0.2).astype(np.int64)}
    for a, b in zip(once, bounded, strict=True):
        assert len(a) > 1000
        assert len(voxels(a) ^ voxels(b)) < 0.02 * len(a)


def test_without_the_libraries_it_says_what_to_install(monkeypatch):
    import builtins
    real_import = builtins.__import__

    def no_gicp(name, *args, **kwargs):
        if name in ("small_gicp", "gtsam"):
            raise ImportError("No module named " + name)
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_gicp)
    with pytest.raises(PipelineError, match="requirements-loopclose.txt"):
        loop_closure.backends()


# --------------------------------------------------------------------------
# end to end, with small_gicp and gtsam
# --------------------------------------------------------------------------

def _need_libraries():
    pytest.importorskip("small_gicp")
    pytest.importorskip("gtsam")


def _floor_spread(cloud_raw, survey, x=(3.5, 8.5)):
    """5th-95th percentile height of the floor under the middle of the walk,
    in the true (levelled) frame: one floor is a few cm, two floors a metre."""
    true = cloud_raw @ survey.P      # raw = P @ true, so true = P.T @ raw
    inside = (true[:, 0] > x[0]) & (true[:, 0] < x[1]) & (true[:, 1] > 0.8) & (true[:, 1] < 2.2)
    z = true[inside, 2]
    assert len(z) > 200
    return float(np.percentile(z, 95) - np.percentile(z, 5))


def test_a_drifted_out_and_back_walk_comes_out_with_one_floor(tmp_path):
    _need_libraries()
    survey_dir, survey = make_survey(tmp_path, "srv-drift", people=False, rays=6000, **DRIFT)
    pf = load()["pf"]
    before = _floor_spread(pf.read_xyz(survey_dir / "map.pcd"), survey)
    assert before > 0.5, "the test's drift is too small to show two floors"

    record = loop_closure.loop_close(survey_dir, loop_closure.Options(**SMALL))

    assert record["used"] == sources.LOOPCLOSED, record["why"]
    assert record["loops"]["accepted"] >= 3
    assert record["height_mismatch"]["before_max_m"] > 0.4
    assert record["height_mismatch"]["after_max_m"] < 0.1
    assert record["residuals"]["after"]["max_m"] < 0.1
    after = _floor_spread(pf.read_xyz(sources.loopclosed_dir(survey_dir) / "map.pcd"), survey)
    assert after < 0.12, (before, after)
    # The path is the one walked: every pose within 10 cm of the true one.
    odom = sources.loopclosed_odometry_file(survey_dir)
    traj = load()["sb"].read_trajectory(odom)
    clean = np.array([p for _, p, _ in survey.clean_poses])
    assert np.abs(traj.positions - clean).max() < 0.10
    # The record is what `process --source loopclosed` reads.
    _, bag_file = sources.find_lidar_bag(survey_dir)
    assert sources.choose(survey_dir, bag_file, prefer=sources.LOOPCLOSED).odometry_file == odom


def test_a_walk_that_never_comes_back_is_refused(tmp_path):
    _need_libraries()
    path = walk(1.0, 11.0, 1.5, 60)
    survey_dir, _ = make_survey(tmp_path, "srv-out", people=False, rays=6000, path_xy=path,
                                **DRIFT)
    record = loop_closure.loop_close(survey_dir, loop_closure.Options(**SMALL))
    assert record["used"] is None
    assert "came back" in record["why"]
    assert not (sources.loopclosed_dir(survey_dir) / "map.pcd").exists()
    _, bag_file = sources.find_lidar_bag(survey_dir)
    with pytest.raises(PipelineError):
        sources.choose(survey_dir, bag_file, prefer=sources.LOOPCLOSED)


def test_a_place_that_does_not_match_is_not_a_loop(tmp_path):
    """A revisit whose scans disagree (here: a different room on the way back,
    as another floor at the same place would be) closes no loop."""
    _need_libraries()
    survey_dir, survey = make_survey(tmp_path, "srv-other", people=False, rays=6000, **DRIFT)
    # Rewrite the return leg's scans as if from a room 2.5 times as wide, 1.5 m up.
    from bagkit import Box, directions, room_walls, trace
    rng = np.random.default_rng(5)
    other = [Box(b.lo * [1, 2.5, 1], b.hi * [1, 2.5, 1]) for b in room_walls()]
    half = len(survey.scans) // 2
    for i in range(half, len(survey.scans)):
        x, y = survey.path_xy[i]
        origin = np.array([x, y + 3.0, 0.45 + 1.5])
        ends = trace(origin, directions(rng, 6000), other)
        stamp, _, _ = survey.scans[i]
        survey.scans[i] = (stamp, ends - origin, ends @ survey.P.T)
    shutil.rmtree(survey_dir)
    survey.write(survey_dir)
    # 6 m of walking apart: every revisit's submap is all from the other room.
    record = loop_closure.loop_close(survey_dir, loop_closure.Options(min_gap_m=6.0))
    assert record["used"] is None, record["loop_list"]
    assert record["loops"]["accepted"] == 0
    assert record["loops"]["tried"] > 0


def test_metres_of_height_drift_are_closed_where_the_walk_came_back(tmp_path):
    """COEX-sized drift: the robot walks off (past x = 8.5 m), drifts 2 m up and
    1.5 deg in pitch while away, and comes back. Real drift is centimetres per
    10 m of walking, so a keyframe's own scans are crisp; this keeps them so
    (all of the drift happens while away) and still leaves metres between the
    two visits of every place."""
    _need_libraries()
    survey_dir, survey = make_survey(tmp_path, "srv-metres", people=False, rays=6000,
                                     drift_z_m_per_s=2.0 / 2.8, drift_pitch_deg_per_s=1.5 / 2.8,
                                     drift_window_s=(4.6, 7.4))
    record = loop_closure.loop_close(survey_dir, loop_closure.Options(**SMALL))
    assert record["used"] == sources.LOOPCLOSED, record["why"]
    assert record["height_mismatch"]["before_max_m"] > 1.5
    assert record["height_mismatch"]["after_max_m"] < 0.1
    # Where the walk came back (x under 7 m, both ways), the path is the one walked;
    # the far end was walked once, and keeps a share of the drift.
    traj = load()["sb"].read_trajectory(sources.loopclosed_odometry_file(survey_dir))
    clean = np.array([p for _, p, _ in survey.clean_poses])
    revisited = np.r_[0:36, 84:120]
    assert np.abs(traj.positions[revisited] - clean[revisited]).max() < 0.10
    # The scans taken where the walk came back draw one floor. (The far end,
    # walked once, keeps its share of the drift; its grazing floor returns reach
    # 20 m and land on this floor too -- a limit of closing loops, not a fault.)
    sb = load()["sb"]
    bag = sources.find_lidar_bag(survey_dir)[1]
    for path, wanted in ((sb.read_trajectory(bag), "two"), (traj, "one")):
        clouds = [world for k, (_t, world) in enumerate(loop_closure._scans(bag, path, sb))
                  if k in set(revisited)]
        spread = _floor_spread(np.concatenate(clouds), survey, (1.0, 7.0))
        assert spread > 1.0 if wanted == "two" else spread < 0.10, (wanted, spread)


def test_the_command_closes_the_loops_or_says_why_not(tmp_path):
    _need_libraries()
    from survey_pipeline.__main__ import main
    survey_dir, _ = make_survey(tmp_path, "srv-cli", people=False, rays=6000, **DRIFT)
    assert main(["loop-close", str(survey_dir), "--min-gap", "4"]) == 0
    record = sources.read_loop_record(survey_dir)
    assert record["used"] == sources.LOOPCLOSED
    assert record["inputs"]["options"]["min_gap_m"] == 4.0
    # Done already: the second run is the record, unchanged.
    assert loop_closure.loop_close(survey_dir, loop_closure.Options(min_gap_m=4.0)) == record
    # Refused: exit 1.
    out_dir, _ = make_survey(tmp_path, "srv-cli-out", people=False, rays=6000,
                             path_xy=walk(1.0, 11.0, 1.5, 60))
    assert main(["loop-close", str(out_dir), "--min-gap", "4"]) == 1


def test_process_maps_the_redrawn_cloud(tmp_path, config_for):
    """The redrawn map (one point per 0.1 m) is what the rest of the pipeline
    gets: floor, moved search, planning grid."""
    _need_libraries()
    survey_dir, _ = make_survey(tmp_path, "srv-map", people=True, rays=6000, **DRIFT)
    assert loop_closure.loop_close(survey_dir, loop_closure.Options(**SMALL))["used"]
    with FakeBackend() as backend:
        result = run_process(survey_dir, {"survey_id": "srv-map", "name": "Office"},
                             config_for(backend.url, survey_root=tmp_path),
                             source=sources.LOOPCLOSED)
    assert result.error is None, result.error
    assert result.details["map_source"]["source"] == sources.LOOPCLOSED
    assert result.planning is True, result.warnings
    assert not [w for w in result.warnings if "legs" not in w], result.warnings
