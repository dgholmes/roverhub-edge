"""Starting without an operator placing the robot (pose_memory.py, audit
fix-plan 1-4-03): the pose saved while the lidar vouches for it, put back
through Set position's own path when AMCL comes up with none, and never
trusted without the lidar.

Three layers, all without ROS: the relay child's Localiser over the recorded
office scans (a restore is matched exactly like a placement, and publishes
nothing without evidence), NavLink over a fake process (the request and the
verdicts), and PoseMemory over a fake link (when it saves and restores).
"""
import asyncio
import json
import logging
import math
import pathlib
from types import SimpleNamespace

import numpy as np
import pytest

import bridge_state
import lidar_mount
import pose_memory
import scan_locate
from bridge_state import StateWriter, write_state_file
from config import BridgeConfig
from nav_link import LocalisationVerdict, NavLinkError, PlacedPose, PoseSample, WalkCheckSample
from nav_relay_process import (
    MATCHED_COV,
    OPERATOR_COV,
    initial_pose_result_line,
    locate_result_line,
    parse_command_line,
)
from pose_memory import (
    RESTORE_NO_POSE_S,
    RESTORE_RETRY_S,
    RESTORE_SCAN_STEADY_S,
    SAVE_MIN_INTERVAL_S,
    SAVE_REFRESH_S,
    PoseMemory,
    SavedPose,
    build_pose_memory,
    decide_restore,
    load_saved,
    pose_path,
)
from test_nav_link import make, settle
from test_nav_relay_localise import FIXTURES, IDENTITY, MOUNT, _near, _pose, _Rig

HASH = "a" * 64
MAP = "map-office"
ROBOT = "robot-dev-01"
H = 3600.0


# ---- the relay child: a restore is placed like Set position -------------------------


@pytest.fixture(scope="module")
def office():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    lmap = scan_locate.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]),
                                        grid["origin_xy"])
    cases = json.loads((FIXTURES / "office_survey2_scans.json").read_text(encoding="utf-8"))["cases"]
    return lmap, cases


def _ring():
    """A scan that fits nowhere in the office: a round room 0.8 m across."""
    angles = np.linspace(0.0, 2.0 * math.pi, 200, endpoint=False)
    return 0.8 * np.stack([np.cos(angles), np.sin(angles)], axis=1)


def _restore(rig, pose, rid=9):
    rig.localiser.place({"x": pose[0], "y": pose[1], "yaw": pose[2], "id": rid, "restore": True})


def test_the_restore_flag_crosses_the_protocol_and_nothing_else_does():
    assert parse_command_line('{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5, "id": 4, "restore": true}}') == {
        "initial_pose": {"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 4, "restore": True}}
    # false, or absent, is an ordinary placement -- the line it always was
    for line in ('{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5, "id": 4, "restore": false}}',
                 '{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5, "id": 4}}'):
        assert parse_command_line(line) == {"initial_pose": {"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 4}}
    assert isinstance(parse_command_line('{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5, "restore": 1}}'), str)


@pytest.mark.parametrize("mount", [IDENTITY, MOUNT])
def test_a_restore_runs_set_positions_lidar_match_and_snaps_to_it(office, mount):
    """The saved pose 1.8 m and 75 deg off: the scan places the robot where it
    is -- as base_link, through the lidar's mount, like Set position."""
    lmap, cases = office
    case = cases[0]
    # The recorded cases' truth is the scan frame's (test_nav_relay_localise).
    truth = lidar_mount.base_from_scan(_pose(case["truth"]), mount)
    rig = _Rig(lmap, case["points"], used=4, mount=mount)
    _restore(rig, _pose(case["believed"]))
    (pose, cov), = rig.published
    assert cov == MATCHED_COV and _near(pose, truth)
    body = rig.lines[-1]["initial_pose_result"]
    assert (body["id"], body["matched"], body["reason"], body["scans"]) == (9, True, None, 4)
    assert "published" not in body


def test_a_restore_the_scan_does_not_confirm_keeps_the_saved_pose_with_modest_variance(office):
    lmap, _ = office
    saved = (1.0, -1.0, 0.3)
    rig = _Rig(lmap, _ring())
    _restore(rig, saved)
    assert rig.published == [(saved, OPERATOR_COV)]
    body = rig.lines[-1]["initial_pose_result"]
    assert body["matched"] is False and body["reason"] in ("poor_fit", "ambiguous")
    assert "published" not in body


def test_then_the_pre_walk_check_from_that_restored_pose_says_lost(office):
    """What makes the bridge refuse the walk (command_sender's
    REJECTED_NOT_LOCALISED on "lost"): the restored pose is AMCL's pose, and
    the check matches the scan against it like any other."""
    lmap, _ = office
    saved = (1.0, -1.0, 0.3)
    rig = _Rig(lmap, _ring(), believed=saved)
    _restore(rig, saved)
    rig.localiser.check({"id": 10})
    body = rig.lines[-1]["locate_result"]
    assert body["outcome"] == "lost"
    assert rig.published == [(saved, OPERATOR_COV)]   # the check published nothing more


def test_a_restored_pose_metres_from_the_truth_is_caught_by_the_check(office):
    """The robot moved while off: the scan is the truth's, AMCL holds the old pose."""
    lmap, cases = office
    case = cases[1]   # believed 1.3 m / 4 deg off the truth
    rig = _Rig(lmap, case["points"], believed=_pose(case["believed"]))
    rig.localiser.check({"id": 3})
    body = rig.lines[-1]["locate_result"]
    # Never "ok": either the scan clearly says where it is, or nothing fits.
    assert body["outcome"] in ("reseeded", "lost")
    if body["outcome"] == "reseeded":
        assert _near((body["x"], body["y"], body["yaw"]), _pose(case["truth"]))


def test_a_restore_without_a_scan_publishes_nothing(office):
    lmap, _ = office
    rig = _Rig(lmap, None)
    _restore(rig, (1.0, 2.0, 0.5))
    assert rig.published == []
    assert rig.lines == [initial_pose_result_line(9, False, "no_scan", (1.0, 2.0, 0.5), None, 0,
                                                  published=False)]
    assert rig.lines[0]["initial_pose_result"]["published"] is False


def test_a_restore_with_too_few_points_publishes_nothing(office):
    lmap, cases = office
    rig = _Rig(lmap, cases[0]["points"][:5])
    _restore(rig, (1.0, 2.0, 0.5))
    assert rig.published == []
    body = rig.lines[-1]["initial_pose_result"]
    assert (body["reason"], body["published"]) == ("no_scan", False)


def test_a_restore_without_a_map_publishes_nothing(office):
    _, cases = office
    rig = _Rig(None, cases[0]["points"])
    _restore(rig, (1.0, 2.0, 0.5))
    assert rig.published == []
    body = rig.lines[-1]["initial_pose_result"]
    assert (body["reason"], body["published"]) == ("no_map", False)


def test_a_restore_without_the_lidars_transform_publishes_nothing(office):
    lmap, cases = office
    rig = _Rig(lmap, cases[0]["points"], mount=None)
    _restore(rig, (1.0, 2.0, 0.5))
    assert rig.published == []
    assert "restoring nothing" in rig.lines[0]["error"]
    body = rig.lines[-1]["initial_pose_result"]
    assert (body["reason"], body["published"]) == ("unavailable", False)


def test_a_matcher_fault_restores_nothing():
    from nav_relay_process import Localiser

    class Broken:
        @staticmethod
        def decide_placement(*_):
            raise RuntimeError("boom")

    lines, published = [], []
    localiser = Localiser(Broken, lambda: None, lambda: None, lambda: None,
                          lambda pose, cov: published.append((tuple(pose), cov)),
                          lambda: False, lambda pose: True, lines.append)
    localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "restore": True})
    assert published == []
    assert lines[-1]["initial_pose_result"]["published"] is False


def test_an_operators_placement_without_a_scan_still_publishes_as_before(office):
    lmap, _ = office
    rig = _Rig(lmap, None)
    rig.localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 1})
    assert rig.published == [((1.0, 2.0, 0.5), OPERATOR_COV)]
    assert "published" not in rig.lines[-1]["initial_pose_result"]


# ---- NavLink: the request and the verdicts ----------------------------------------------


async def test_restore_pose_sends_a_marked_initial_pose_the_child_parses():
    link, proc = await make()
    task = asyncio.ensure_future(link.restore_pose(1.0, 2.0, 0.5))
    await settle()
    request = proc.sent()[-1]["initial_pose"]
    assert request["restore"] is True
    assert parse_command_line(json.dumps({"initial_pose": request}))["initial_pose"]["restore"] is True
    proc.say(initial_pose_result_line(request["id"], True, None, (1.1, 2.0, 0.5), 0.8))
    placed = await task
    assert placed == PlacedPose(True, None, 1.1, 2.0, 0.5, 0.8)
    assert link.placements == 0   # a restore is not somebody setting the position
    assert link.last_localisation.good and "restored" in link.last_localisation.what


async def test_a_restore_that_published_nothing_reads_so_and_judges_nothing():
    link, proc = await make()
    task = asyncio.ensure_future(link.restore_pose(1.0, 2.0, 0.5))
    await settle()
    request = proc.sent()[-1]["initial_pose"]
    proc.say(initial_pose_result_line(request["id"], False, "no_scan", (1.0, 2.0, 0.5), None,
                                      published=False))
    placed = await task
    assert placed.published is False and placed.reason == "no_scan"
    assert link.last_localisation is None


@pytest.mark.parametrize("body", [
    {"matched": False, "reason": "no_scan", "published": "no"},
    {"matched": True, "reason": None, "published": False},   # a match is always published
])
async def test_a_malformed_published_field_is_skipped(body):
    link, proc = await make()
    link._result_timeout_s = 0.05   # the skipped answer leaves the waiter to time out
    task = asyncio.ensure_future(link.restore_pose(1.0, 2.0, 0.5))
    await settle()
    request = proc.sent()[-1]["initial_pose"]
    proc.raw((json.dumps({"initial_pose_result": {
        "id": request["id"], "x": 1.0, "y": 2.0, "yaw": 0.5, "fit": None, **body}}) + "\n").encode())
    assert await task is None
    assert link.last_localisation is None


async def test_an_operators_placement_is_counted_and_judged():
    link, proc = await make()
    task = asyncio.ensure_future(link.set_initial_pose(1.0, 2.0, 0.5))
    await settle()
    assert link.placements == 1   # counted as it is sent
    request = proc.sent()[-1]["initial_pose"]
    assert "restore" not in request
    proc.say(initial_pose_result_line(request["id"], False, "poor_fit", (1.0, 2.0, 0.5), 0.2))
    await task
    assert link.last_localisation.good is False
    assert "placement" in link.last_localisation.what and "poor_fit" in link.last_localisation.what


@pytest.mark.parametrize("outcome,good", [("ok", True), ("reseeded", True), ("lost", False),
                                          ("unavailable", None)])
async def test_a_pre_walk_check_leaves_its_verdict(outcome, good):
    link, proc = await make()
    task = asyncio.ensure_future(link.check_localisation())
    await settle()
    rid = proc.sent()[-1]["locate_check"]["id"]
    pose = None if outcome == "unavailable" else (1.0, 2.0, 0.5)
    proc.say(locate_result_line(rid, outcome, "poor_fit" if outcome == "lost" else None, pose, pose, 0.6))
    await task
    if good is None:
        assert link.last_localisation is None   # a check that could not run judged nothing
    else:
        assert link.last_localisation.good is good


@pytest.mark.parametrize("outcome,good", [("reseeded", True), ("lost", False), ("dropped", None)])
async def test_an_idle_check_leaves_its_verdict(outcome, good):
    link, proc = await make()
    pose = {"x": 1.0, "y": 2.0, "yaw": 0.5} if outcome != "lost" else {"x": None, "y": None, "yaw": None}
    proc.say({"idle_relocalise": {"outcome": outcome, "reason": "poor_fit" if outcome == "lost" else None,
                                  "moved_m": 0.3 if outcome != "lost" else None,
                                  "turned_deg": 1.0 if outcome != "lost" else None,
                                  "fit": 0.7, "fit_before": 0.4, "oks": 0, "scans": 3, **pose}})
    await settle()
    if good is None:
        assert link.last_localisation is None
    else:
        assert link.last_localisation.good is good


# ---- PoseMemory over a fake link -----------------------------------------------------


class FakeLink:
    def __init__(self):
        self.available = True
        self.last_pose = None
        self.last_localisation = None
        self.last_walk_check = None
        self.placements = 0
        self.scan_age = 0.1
        self.restored = []
        self.answer = lambda x, y, yaw: PlacedPose(True, None, x, y, yaw, 0.85)

    def scan_age_s(self, source, now=None):
        assert source == "lidar"
        return self.scan_age

    async def restore_pose(self, x, y, yaw):
        self.restored.append((x, y, yaw))
        answer = self.answer(x, y, yaw)
        if isinstance(answer, Exception):
            raise answer
        return answer

    def pose(self, x, y, yaw, at, cov_xy=0.05):
        self.last_pose = PoseSample(x, y, yaw, cov_xy, 0.01, at)


class FakeWriter:
    def __init__(self):
        self.submitted = []
        self.closed = False

    def submit(self, data):
        self.submitted.append(data)

    def close(self, timeout_s=2.0):
        self.closed = True
        return True


class Wall:
    def __init__(self, t=1_800_000_000.0):
        self.t = t

    def __call__(self):
        return self.t


def _memory(tmp_path, link=None, *, saved=None, map_hash=HASH, restore=True, max_age_h=72.0,
            synced=True, wall=None, goal_active=False, writer=None):
    path = tmp_path / "last-pose.json"
    if saved is not None:
        write_state_file(path, saved)
    link = link or FakeLink()
    wall = wall or Wall()
    memory = PoseMemory(link, path, robot_id=ROBOT, map_id=MAP, map_hash=map_hash,
                        map_problem=None if map_hash else "NAV_ENV_FILE unreadable",
                        restore=restore, max_age_s=max_age_h * H, goal_active=lambda: goal_active,
                        clock=lambda: 0.0, wall=wall, synced=lambda: synced,
                        writer=writer if writer is not None else FakeWriter())
    return memory, link, wall


def _record(x=1.0, y=2.0, yaw=0.5, saved_at=1_800_000_000.0 - 3600.0, **over):
    data = {"version": 1, "robot_id": ROBOT, "map_id": MAP, "map_hash": HASH, "x": x, "y": y, "yaw": yaw,
            "cov_xy": 0.04, "saved_at": saved_at}
    data.update(over)
    return data


# -- saving


def test_a_localised_pose_is_saved_with_its_map_and_time(tmp_path):
    memory, link, wall = _memory(tmp_path)
    link.pose(1.0, 2.0, 0.5, at=100.0)
    assert memory.save_tick(100.2)
    data, = memory._writer.submitted
    assert (data["x"], data["y"], data["yaw"], data["map_id"], data["map_hash"], data["robot_id"]) == (
        1.0, 2.0, 0.5, MAP, HASH, ROBOT)
    assert data["saved_at"] == wall.t and data["version"] == 1


def test_saves_are_throttled_and_only_for_a_change_worth_keeping(tmp_path):
    memory, link, wall = _memory(tmp_path)
    link.pose(0.0, 0.0, 0.0, at=100.0)
    assert memory.save_tick(100.0)
    link.pose(1.0, 0.0, 0.0, at=102.0)             # moved 1 m, but 2 s after the last write
    assert not memory.save_tick(102.0)
    link.pose(1.0, 0.0, 0.0, at=100.0 + SAVE_MIN_INTERVAL_S)
    assert memory.save_tick(100.0 + SAVE_MIN_INTERVAL_S)
    link.pose(1.05, 0.0, math.radians(3.0), at=120.0)   # 5 cm and 3 deg: noise
    assert not memory.save_tick(120.0)
    link.pose(1.05, 0.0, math.radians(6.0), at=130.0)   # turned 6 deg
    assert memory.save_tick(130.0)
    assert len(memory._writer.submitted) == 3


def test_a_robot_that_stands_still_is_saved_again_now_and_then(tmp_path):
    memory, link, wall = _memory(tmp_path)
    link.pose(0.0, 0.0, 0.0, at=100.0)
    assert memory.save_tick(100.0)
    wall.t += SAVE_REFRESH_S - 1
    link.pose(0.0, 0.0, 0.0, at=700.0)
    assert not memory.save_tick(700.0)
    wall.t += 2
    assert memory.save_tick(700.0)
    assert memory._writer.submitted[-1]["saved_at"] == wall.t


def test_the_pose_loaded_from_this_map_is_not_rewritten_for_nothing(tmp_path):
    wall = Wall()
    memory, link, _ = _memory(tmp_path, saved=_record(saved_at=wall.t - 60), wall=wall)
    link.pose(1.0, 2.0, 0.5, at=100.0)
    assert not memory.save_tick(100.0)


@pytest.mark.parametrize("why", ["stale", "uncertain", "lidar_against", "no_map_hash", "walk_offset"])
def test_a_pose_nobody_vouches_for_is_not_saved(tmp_path, why):
    memory, link, _ = _memory(tmp_path, map_hash=None if why == "no_map_hash" else HASH,
                              goal_active=why == "walk_offset")
    link.pose(1.0, 2.0, 0.5, at=100.0, cov_xy=0.5 if why == "uncertain" else 0.05)
    now = 102.0 if why == "stale" else 100.0
    if why == "lidar_against":
        link.last_localisation = LocalisationVerdict(False, "the pre-walk check found it lost", 99.0)
    if why == "walk_offset":
        link.last_walk_check = WalkCheckSample(
            goal=1, outcome="checked", reason=None, fit=0.8, best_fit=0.9, score=0.5, best_score=0.7,
            offset_m=0.6, offset_deg=2.0, jump_m=None, jump_deg=None, jump_s=None, scan_age_s=0.1,
            captured_at=99.0, pose_from="stamped")
    assert not memory.save_tick(now)
    assert memory._writer.submitted == []


def test_the_lidar_agreeing_again_lets_saves_resume(tmp_path):
    memory, link, _ = _memory(tmp_path)
    link.pose(1.0, 2.0, 0.5, at=100.0)
    link.last_localisation = LocalisationVerdict(False, "an idle check found it lost", 99.0)
    assert not memory.save_tick(100.0)
    link.last_localisation = LocalisationVerdict(True, "the pre-walk check corrected it", 100.0)
    assert memory.save_tick(100.0)


def test_close_saves_the_last_pose_whatever_the_throttle_and_waits_for_the_disk(tmp_path):
    memory, link, _ = _memory(tmp_path)
    link.pose(0.0, 0.0, 0.0, at=100.0)
    memory.save_tick(100.0)
    link.pose(0.5, 0.0, 0.0, at=101.0)
    memory._clock = lambda: 101.0
    memory.close()
    assert memory._writer.submitted[-1]["x"] == 0.5 and memory._writer.closed


def test_the_file_is_written_atomically_by_bridge_states_writer(tmp_path):
    path = tmp_path / "state" / "last-pose.json"
    link = FakeLink()
    memory = PoseMemory(link, path, robot_id=ROBOT, map_id=MAP, map_hash=HASH, clock=lambda: 100.0,
                        wall=Wall(), synced=lambda: True)
    link.pose(1.0, 2.0, 0.5, at=100.0)
    memory.save_tick(100.0)
    memory.close()
    assert load_saved(path) == SavedPose(1.0, 2.0, 0.5, Wall().t, MAP, HASH, ROBOT, floor_index=0)
    assert sorted(p.name for p in path.parent.iterdir()) == ["last-pose.json"]   # no temp file left


def test_a_write_that_fails_halfway_leaves_the_old_pose_whole(tmp_path, monkeypatch, caplog):
    path = tmp_path / "last-pose.json"
    write_state_file(path, _record())
    before = path.read_bytes()

    def broken_replace(src, dst):
        raise OSError("power cut")

    monkeypatch.setattr(bridge_state.os, "replace", broken_replace)
    writer = StateWriter(path, forgets="the robot's position")
    writer.submit(_record(x=9.0))
    writer.close()
    assert path.read_bytes() == before
    assert sorted(p.name for p in tmp_path.iterdir()) == ["last-pose.json"]
    assert "the robot's position" in caplog.text


# -- the saved file


@pytest.mark.parametrize("content", [
    b"{not json", b"[1, 2]", json.dumps(_record(version=2)).encode(),
    json.dumps(_record(x="1.0")).encode(), json.dumps(_record(x=float("nan"))).encode(),
    json.dumps({k: v for k, v in _record().items() if k != "map_hash"}).encode(),
])
def test_a_corrupt_file_is_ignored_with_a_warning(tmp_path, caplog, content):
    path = tmp_path / "last-pose.json"
    path.write_bytes(content)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.pose_memory"):
        assert load_saved(path) is None
    assert "ignoring the saved robot position" in caplog.text


def test_no_file_is_simply_nothing_saved(tmp_path, caplog):
    with caplog.at_level(logging.WARNING):
        assert load_saved(tmp_path / "last-pose.json") is None
    assert caplog.text == ""


def test_the_file_sits_beside_the_bridge_state(tmp_path):
    assert pose_path(str(tmp_path)) == tmp_path / "last-pose.json"
    assert pose_path(str(tmp_path)).parent == bridge_state.state_path(str(tmp_path)).parent


# -- the decision


def _decide(saved, **over):
    args = dict(robot_id=ROBOT, map_id=MAP, map_hash=HASH, map_problem=None, now_wall=1_800_000_000.0,
                max_age_s=72 * H, synced=True)
    args.update(over)
    return decide_restore(saved, **args)


SAVED = SavedPose(1.0, 2.0, 0.5, 1_800_000_000.0 - 2 * H, MAP, HASH, ROBOT)


def test_a_fresh_pose_on_the_same_map_files_is_restored():
    assert _decide(SAVED).pose == SAVED


@pytest.mark.parametrize("over,why", [
    (dict(map_hash="b" * 64), "map files changed"),
    (dict(map_hash=None, map_problem="no NAV_MAP_YAML"), "no map hash"),
    (dict(map_id="map-other"), "saved on map"),
    (dict(robot_id="robot-other"), "saved by robot"),
    (dict(now_wall=SAVED.saved_at + 73 * H), "NAV_RESTORE_POSE_MAX_AGE_H"),
    (dict(max_age_s=1 * H), "NAV_RESTORE_POSE_MAX_AGE_H"),
    (dict(now_wall=SAVED.saved_at - 600), "in the future"),
])
def test_anything_else_is_not(over, why):
    decision = _decide(SAVED, **over)
    assert decision.pose is None and why in decision.why and not decision.wait


def test_a_clock_that_has_not_synced_yet_is_waited_for():
    """The Jetson boots in the past until the backend's time arrives."""
    decision = _decide(SAVED, now_wall=SAVED.saved_at - 2220, synced=False)
    assert decision.pose is None and decision.wait


def test_nothing_saved_is_nothing_restored():
    assert _decide(None).pose is None


# -- when a restore happens


def _tick_until(memory, start, seconds, step=1.0):
    """restore_due every `step` s; the first pose it hands back, and when."""
    t = start
    while t <= start + seconds:
        pose = memory.restore_due(t)
        if pose is not None:
            return pose, t
        t += step
    return None, None


async def test_amcl_with_no_pose_and_a_steady_scan_gets_the_saved_one(tmp_path, caplog):
    memory, link, wall = _memory(tmp_path, saved=_record())
    pose, at = _tick_until(memory, 0.0, 30.0)
    assert pose == SavedPose(1.0, 2.0, 0.5, wall.t - H, MAP, HASH, ROBOT)
    # 5 s with no pose, then the (already fresh) scan held for 3 s.
    assert at == RESTORE_NO_POSE_S + RESTORE_SCAN_STEADY_S
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        await memory.restore(pose, at)
    assert link.restored == [(1.0, 2.0, 0.5)]
    assert "restored the robot's position from" in caplog.text and "confirmed by the lidar" in caplog.text
    for t in range(int(at) + 1, int(at) + 60):   # AMCL takes it and reports on: once per episode
        link.pose(1.0, 2.0, 0.5, at=float(t))
        assert memory.restore_due(float(t)) is None


async def test_a_correction_is_logged_with_how_far_it_moved(tmp_path, caplog):
    memory, link, _ = _memory(tmp_path, saved=_record())
    link.answer = lambda x, y, yaw: PlacedPose(True, None, x + 2.0, y, yaw, 0.81)
    pose, at = _tick_until(memory, 0.0, 30.0)
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        await memory.restore(pose, at)
    assert "corrected by the lidar, 2.00 m" in caplog.text


async def test_an_unconfirmed_restore_says_so_loudly(tmp_path, caplog):
    memory, link, _ = _memory(tmp_path, saved=_record())
    link.answer = lambda x, y, yaw: PlacedPose(False, "poor_fit", x, y, yaw, 0.21)
    pose, at = _tick_until(memory, 0.0, 30.0)
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        await memory.restore(pose, at)
    warning, = [r for r in caplog.records if r.levelno == logging.WARNING]
    assert "NOT confirmed by the lidar (poor_fit" in warning.getMessage()
    assert "pre-walk check will refuse a walk" in warning.getMessage()


def test_amcl_that_already_has_a_pose_is_left_alone(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    for t in range(0, 30):
        link.pose(5.0, 5.0, 0.0, at=float(t))
        assert memory.restore_due(float(t)) is None


def test_nothing_is_restored_once_somebody_has_set_the_position(tmp_path, caplog):
    memory, link, _ = _memory(tmp_path, saved=_record())
    assert memory.restore_due(0.0) is None
    link.placements += 1   # Set position, while AMCL still had nothing
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        pose, _ = _tick_until(memory, 1.0, 30.0)
    assert pose is None and "somebody set its position" in caplog.text


def test_without_a_lidar_scan_nothing_is_restored_and_the_log_says_why(tmp_path, caplog):
    memory, link, _ = _memory(tmp_path, saved=_record())
    link.scan_age = None
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        pose, _ = _tick_until(memory, 0.0, 30.0)
    assert pose is None
    said = [r.getMessage() for r in caplog.records if "no lidar scan" in r.getMessage()]
    assert len(said) == 1   # once, not every second
    # The lidar comes up: a scan fresh for RESTORE_SCAN_STEADY_S, then the pose.
    link.scan_age = 0.2
    pose, at = _tick_until(memory, 31.0, 10.0)
    assert pose is not None and at >= 31.0 + RESTORE_SCAN_STEADY_S


def test_a_lidar_that_has_only_just_come_back_gets_time_to_show_amcls_pose(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    link.scan_age = 5.0
    assert _tick_until(memory, 0.0, 10.0)[0] is None
    link.scan_age = 0.1
    assert memory.restore_due(11.0) is None
    link.pose(3.0, 3.0, 0.0, at=12.0)   # AMCL resumes on the lidar's first scans
    assert memory.restore_due(12.0) is None
    assert _tick_until(memory, 13.0, 4.0)[0] is None


def test_not_while_a_goal_walks(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record(), goal_active=True)
    assert _tick_until(memory, 0.0, 30.0)[0] is None


def test_not_when_turned_off(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record(), restore=False)
    assert _tick_until(memory, 0.0, 30.0)[0] is None


@pytest.mark.parametrize("saved", [
    _record(map_hash="b" * 64), _record(saved_at=1_800_000_000.0 - 80 * H), _record(map_id="map-old")])
def test_not_for_other_map_files_or_an_old_pose(tmp_path, saved, caplog):
    memory, link, _ = _memory(tmp_path, saved=saved)
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        assert _tick_until(memory, 0.0, 30.0)[0] is None
    assert "not restoring the robot's saved position" in caplog.text
    assert link.restored == []


def test_a_corrupt_file_restores_nothing(tmp_path, caplog):
    path = tmp_path / "last-pose.json"
    path.write_bytes(b"\x00\x01garbage")
    with caplog.at_level(logging.WARNING, logger="robot_bridge.pose_memory"):
        memory, link, _ = _memory(tmp_path)
    assert "ignoring the saved robot position" in caplog.text
    assert _tick_until(memory, 0.0, 30.0)[0] is None


def test_an_unsynced_clock_is_waited_out(tmp_path):
    wall = Wall(1_800_000_000.0 - 2 * H)   # booted 2 h in the past
    memory, link, _ = _memory(tmp_path, saved=_record(saved_at=1_800_000_000.0 - 600), wall=wall,
                              synced=False)
    assert _tick_until(memory, 0.0, 30.0)[0] is None
    wall.t = 1_800_000_000.0   # NTP / the backend's time arrives
    memory._synced = lambda: True
    assert memory.restore_due(31.0) is not None


async def test_a_restore_with_nothing_to_match_against_is_tried_again(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    link.answer = lambda x, y, yaw: PlacedPose(False, "no_map", x, y, yaw, None, published=False)
    pose, at = _tick_until(memory, 0.0, 30.0)
    await memory.restore(pose, at)
    assert memory.restore_due(at + 1.0) is None
    link.answer = lambda x, y, yaw: PlacedPose(True, None, x, y, yaw, 0.9)
    again, at2 = _tick_until(memory, at + 1.0, RESTORE_RETRY_S + 2.0)
    assert again == pose and at2 >= at + RESTORE_RETRY_S
    await memory.restore(again, at2)
    assert len(link.restored) == 2 and memory.restores == 1


async def test_a_relay_that_cannot_take_it_is_tried_again(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    link.answer = lambda x, y, yaw: NavLinkError("nav relay not ready yet")
    pose, at = _tick_until(memory, 0.0, 30.0)
    await memory.restore(pose, at)
    assert _tick_until(memory, at + 1.0, RESTORE_RETRY_S + 2.0)[0] is not None


async def test_amcl_losing_its_pose_again_later_is_a_new_episode(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    pose, at = _tick_until(memory, 0.0, 30.0)
    await memory.restore(pose, at)
    link.pose(1.0, 2.0, 0.5, at=at + 1)    # AMCL took it
    assert memory.restore_due(at + 1) is None
    # The nav stack restarts: AMCL has nothing again.
    assert _tick_until(memory, at + 2, 30.0)[0] is not None


def test_a_nav_restart_later_restores_the_newest_save_not_the_file_read_at_start(tmp_path):
    memory, link, wall = _memory(tmp_path, saved=_record(x=1.0))
    link.pose(7.0, 8.0, 0.25, at=100.0)   # localised, somewhere else since
    assert memory.save_tick(100.0)
    # The nav stack restarts: AMCL has nothing again.
    pose, _ = _tick_until(memory, 106.0, 30.0)
    assert (pose.x_m, pose.y_m, pose.yaw_rad) == (7.0, 8.0, 0.25)


async def test_a_restore_amcl_never_took_is_sent_again(tmp_path, caplog):
    """/initialpose is not latched: an AMCL still coming up after a reboot
    never hears the first one."""
    memory, link, _ = _memory(tmp_path, saved=_record())
    pose, at = _tick_until(memory, 0.0, 30.0)
    await memory.restore(pose, at)
    assert _tick_until(memory, at + 1.0, pose_memory.RESTORE_TAKE_S - 2.0)[0] is None
    with caplog.at_level(logging.WARNING, logger="robot_bridge.pose_memory"):
        again, at2 = _tick_until(memory, at + pose_memory.RESTORE_TAKE_S - 1.0, 5.0)
    assert again == pose and at2 >= at + pose_memory.RESTORE_TAKE_S
    assert "AMCL has reported no position" in caplog.text


async def test_the_loop_saves_and_restores_and_stops(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    times = iter(range(0, 1000))
    memory._clock = lambda: float(next(times))
    stop = asyncio.Event()
    pose_memory_tick = pose_memory.TICK_S
    pose_memory.TICK_S = 0.0
    try:
        task = asyncio.ensure_future(memory.run(stop))
        for _ in range(200):
            await asyncio.sleep(0)
            if link.restored:
                break
        stop.set()
        await asyncio.wait_for(task, 1.0)
    finally:
        pose_memory.TICK_S = pose_memory_tick
    assert link.restored == [(1.0, 2.0, 0.5)]


# ---- through the real NavLink and CommandSender -----------------------------------------


async def test_a_restored_pose_the_scan_disagrees_with_never_walks(make_config, tmp_path):
    """End to end on the bridge: the restore goes out marked, comes back
    unconfirmed, no pose is saved from it, and the first NAV_GOTO's pre-walk
    check -- which runs on it like on any pose -- refuses the walk."""
    from test_command_sender import nav_rig

    rig = await nav_rig(make_config)
    rig.place_answer = lambda r: {"matched": False, "reason": "poor_fit", "x": r["x"], "y": r["y"],
                                  "yaw": r["yaw"], "fit": 0.2}
    memory = PoseMemory(rig.link, tmp_path / "last-pose.json", robot_id=ROBOT, map_id=MAP, map_hash=HASH,
                        wall=Wall(), synced=lambda: True, writer=FakeWriter())
    await memory.restore(SavedPose(1.0, 2.0, 0.5, Wall().t - H, MAP, HASH, ROBOT))
    sent, = rig.initial_poses()
    assert sent["restore"] is True and (sent["x"], sent["y"], sent["yaw"]) == (1.0, 2.0, 0.5)
    assert rig.link.last_localisation.good is False and rig.link.placements == 0

    # AMCL now reports the restored pose: not saved, the lidar never vouched.
    rig.proc.say({"pose": {"x": 1.0, "y": 2.0, "yaw": 0.5, "cov_xy": 0.05, "cov_yaw": 0.02, "t": 0.0}})
    await settle()
    assert not memory.save_tick(rig.link.last_pose.captured_at)

    rig.check_answer = lambda r: {"outcome": "lost", "reason": "poor_fit", "x": 1.0, "y": 2.0, "yaw": 0.5,
                                  "from": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "fit": 0.2, "settled": False}
    cmd = await rig.goto(accept=False)
    assert rig.checks(), "the pre-walk check ran on the restored pose"
    assert cmd.failure_reason.startswith("REJECTED_NOT_LOCALISED: the lidar scan does not match the map")
    assert rig.goals() == []


async def test_a_confirmed_restore_walks_and_saves_again(make_config, tmp_path):
    from test_command_sender import nav_rig

    rig = await nav_rig(make_config)
    rig.place_answer = lambda r: {"matched": True, "reason": None, "x": r["x"] + 0.05, "y": r["y"],
                                  "yaw": r["yaw"], "fit": 0.86}
    memory = PoseMemory(rig.link, tmp_path / "last-pose.json", robot_id=ROBOT, map_id=MAP, map_hash=HASH,
                        wall=Wall(), synced=lambda: True, writer=FakeWriter())
    await memory.restore(SavedPose(1.0, 2.0, 0.5, Wall().t - H, MAP, HASH, ROBOT))
    assert rig.link.last_localisation.good
    rig.proc.say({"pose": {"x": 1.05, "y": 2.0, "yaw": 0.5, "cov_xy": 0.02, "cov_yaw": 0.01, "t": 0.0}})
    await settle()
    assert memory.save_tick(rig.link.last_pose.captured_at)
    cmd = await rig.goto()
    assert rig.checks() and cmd.current_stage == "execution_completed"


# ---- config and wiring -------------------------------------------------------------------


def test_the_config_defaults_and_its_limits(make_config, monkeypatch):
    config = make_config()
    assert config.nav_restore_pose is True and config.nav_restore_pose_max_age_h == 72.0
    for bad in (0, -1.0, float("nan"), float("inf"), 721.0, "72"):
        with pytest.raises(ValueError, match="NAV_RESTORE_POSE_MAX_AGE_H"):
            make_config(nav_restore_pose_max_age_h=bad)
    monkeypatch.setenv("NAV_RESTORE_POSE", "False")
    monkeypatch.setenv("NAV_RESTORE_POSE_MAX_AGE_H", "24")
    env = BridgeConfig.from_env()
    assert env.nav_restore_pose is False and env.nav_restore_pose_max_age_h == 24.0
    monkeypatch.setenv("NAV_RESTORE_POSE", "flase")   # a typo keeps it on
    assert BridgeConfig.from_env().nav_restore_pose is True


def test_build_pose_memory_follows_nav_and_the_state_dir(make_config, tmp_path):
    config = make_config(nav_map_id=MAP, bridge_state_dir=str(tmp_path), nav_restore_pose_max_age_h=24.0)
    device = SimpleNamespace(hash=HASH, problem=None)
    assert build_pose_memory(config, None, device, lambda: False) is None
    assert build_pose_memory(make_config(), FakeLink(), device, lambda: False) is None   # no map named
    memory = build_pose_memory(config, FakeLink(), device, lambda: False)
    assert memory.path == tmp_path / "last-pose.json"
    assert memory._max_age_s == 24 * H and memory._map_hash == HASH


def test_main_runs_it_and_saves_on_the_way_out():
    source = (pathlib.Path(__file__).resolve().parent.parent / "main.py").read_text(encoding="utf-8")
    assert "pose_memory.run(drive_stop)" in source
    run_end = source.index("await shutdown_missions(executor)")
    assert source.index("pose_memory.close", run_end) < source.index("await close_nav(nav, nav_link)", run_end)


def test_env_example_documents_both_settings():
    text = (pathlib.Path(__file__).resolve().parent.parent / ".env.example").read_text(encoding="utf-8")
    assert "#NAV_RESTORE_POSE=true" in text and "#NAV_RESTORE_POSE_MAX_AGE_H=72" in text



# -- a survey clears it (2026-11-16)


def test_a_survey_clears_the_saved_pose_so_nothing_is_restored_when_nav_returns(tmp_path, caplog):
    memory, link, wall = _memory(tmp_path, saved=_record())
    assert memory.saved is not None
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        memory.invalidate("survey sv-1")
    record, = memory._writer.submitted
    assert record["invalidated"] == "survey sv-1" and "x" not in record
    assert "cleared the robot's saved position (survey sv-1)" in caplog.text
    # Nav comes back after the survey: AMCL has no pose, the scan is steady.
    pose, _ = _tick_until(memory, 0.0, 60.0)
    assert pose is None and link.restored == []


def test_a_cleared_file_restores_nothing_after_a_bridge_restart_either(tmp_path, caplog):
    path = tmp_path / "last-pose.json"
    writer = StateWriter(path)
    memory, _, _ = _memory(tmp_path, saved=_record(), writer=writer)
    memory.invalidate("survey sv-1")
    assert writer.close()
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        assert pose_memory.load_saved(path) is None
    assert "it was cleared at" in caplog.text
    assert not [r for r in caplog.records if r.levelno >= logging.WARNING]
    again = PoseMemory(FakeLink(), path, robot_id=ROBOT, map_id=MAP, map_hash=HASH, clock=lambda: 0.0,
                       wall=Wall(), synced=lambda: True, writer=FakeWriter())
    assert _tick_until(again, 0.0, 60.0) == (None, None)


def test_after_a_survey_only_a_new_placement_lets_saves_resume(tmp_path):
    memory, link, _ = _memory(tmp_path)
    link.placements = 3
    memory.invalidate("survey sv-1")
    memory._writer.submitted.clear()
    # AMCL's pre-survey pose, still fresh while Nav2 is being stopped, and vouched for.
    link.pose(1.0, 2.0, 0.5, at=100.0)
    link.last_localisation = LocalisationVerdict(True, "an idle correction", 99.0)
    assert not memory.save_tick(100.0)
    assert not memory.save_tick(200.0, force=True)          # not even on shutdown
    # After the survey the operator sets the position; the lidar confirms it.
    link.placements = 4
    link.pose(7.0, -1.0, 1.2, at=300.0)
    link.last_localisation = LocalisationVerdict(True, "a matched placement", 299.0)
    assert memory.save_tick(300.0)
    data, = memory._writer.submitted
    assert (data["x"], data["y"]) == (7.0, -1.0)
    assert memory.saved is not None and memory.saved.x_m == 7.0


# -- Send to robot replaces the map (0.0.26)


def test_a_new_localisation_grid_clears_the_saved_pose_and_saves_under_the_new_hash(tmp_path):
    new_hash = "cd" * 32
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.map_changed(new_hash, None, relocalise=True)
    record, = memory._writer.submitted
    assert record["invalidated"] == "the robot's map was replaced"
    assert memory.saved is None
    memory._writer.submitted.clear()
    link.placements += 1                     # the operator sets the position again
    link.pose(3.0, 4.0, 0.1, at=100.0)
    assert memory.save_tick(100.0)
    assert memory._writer.submitted[0]["map_hash"] == new_hash


def test_a_new_planning_grid_keeps_the_pose_and_saves_it_again_at_once_under_the_new_hash(tmp_path):
    new_hash = "cd" * 32
    memory, link, _ = _memory(tmp_path)
    link.pose(1.0, 2.0, 0.5, at=100.0)
    assert memory.save_tick(100.0)
    memory.map_changed(new_hash, None, relocalise=False)
    # same pose, moments later: saved again because the hash moved on
    assert memory.save_tick(100.1)
    assert memory._writer.submitted[-1]["map_hash"] == new_hash
    assert not any("invalidated" in r for r in memory._writer.submitted)


# ---- when it cannot: the 3-D finder (cloud_find.py, 2026-12-10) -----------------------


class WantRecorder:
    def __init__(self):
        self.wants = []

    def want(self, source, hint, why, now=None):
        self.wants.append((source, hint, why))


async def test_an_unconfirmed_restore_asks_the_3d_finder_near_the_saved_pose(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.finder = finder = WantRecorder()
    link.answer = lambda x, y, yaw: PlacedPose(False, "poor_fit", x, y, yaw, 0.21)
    pose, at = _tick_until(memory, 0.0, 30.0)
    await memory.restore(pose, at)
    assert [(s, h) for s, h, _ in finder.wants] == [("restore", (1.0, 2.0, 0.5))]


@pytest.mark.parametrize("answer", [
    lambda x, y, yaw: PlacedPose(True, None, x, y, yaw, 0.85),          # confirmed
    lambda x, y, yaw: PlacedPose(True, None, x + 2.0, y, yaw, 0.81),    # corrected
])
async def test_a_restore_the_lidar_vouched_for_asks_nothing(tmp_path, answer):
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.finder = finder = WantRecorder()
    link.answer = answer
    pose, at = _tick_until(memory, 0.0, 30.0)
    await memory.restore(pose, at)
    assert finder.wants == []


@pytest.mark.parametrize("saved", [None, "another_map", "too_old"])
def test_no_usable_saved_pose_asks_for_the_whole_map(tmp_path, saved):
    record = {None: None, "another_map": _record(map_id="map-other"),
              "too_old": _record(saved_at=1_800_000_000.0 - 100 * H)}[saved]
    memory, link, _ = _memory(tmp_path, saved=record)
    memory.finder = finder = WantRecorder()
    assert _tick_until(memory, 0.0, 60.0) == (None, None)
    assert len(finder.wants) == 1 and finder.wants[0][:2] == ("no_saved_pose", None)


def test_a_cleared_pose_asks_for_the_whole_map(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.finder = finder = WantRecorder()
    memory.invalidate("survey sv-1")
    assert _tick_until(memory, 0.0, 60.0) == (None, None)
    assert [w[:2] for w in finder.wants] == [("no_saved_pose", None)]


def test_an_operator_placement_meanwhile_asks_nothing(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=None)
    memory.finder = finder = WantRecorder()
    memory.restore_due(0.0)
    link.placements += 1
    assert _tick_until(memory, 1.0, 60.0) == (None, None)
    assert finder.wants == []


# ---- a map edit that keeps the frame keeps the pose (2026-12-10, operator) ---------------
#
# rover-jetson 2026-12-10: a Clean 3D save at 14:52 sent a new localisation grid
# in the same frame; the saved pose was cleared, the Jetson rebooted at 15:41
# and nothing could place the robot. Only a moved frame or another map clears
# it now.

NEW_HASH = "c" * 64


def test_a_content_only_change_keeps_the_saved_pose_rekeyed_and_marked(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.map_changed(NEW_HASH, None, relocalise=True, frame_moved=False)
    record, = memory._writer.submitted
    assert "invalidated" not in record
    assert (record["x"], record["y"], record["yaw"], record["map_id"], record["map_hash"]) == (
        1.0, 2.0, 0.5, MAP, NEW_HASH)
    assert record["kept_from_map_hash"] == HASH and record["confirm"]
    # its own time: a kept pose is no newer for being kept
    assert record["saved_at"] == _record()["saved_at"]
    assert memory.saved is not None and memory.saved.map_hash == NEW_HASH and memory.saved.confirm
    # the file it wrote loads back as the same pose, and a restart restores it
    write_state_file(tmp_path / "kept.json", record)
    loaded = load_saved(tmp_path / "kept.json")
    assert loaded == memory.saved
    (tmp_path / "restart").mkdir()
    again, _, _ = _memory(tmp_path / "restart", saved=record, map_hash=NEW_HASH)
    pose, _ = _tick_until(again, 0.0, 30.0)
    assert pose is not None and (pose.x_m, pose.y_m, pose.map_hash) == (1.0, 2.0, NEW_HASH)


def test_a_planning_or_zones_change_keeps_the_pose_rekeyed_without_a_mark(tmp_path):
    memory, _, _ = _memory(tmp_path, saved=_record())
    memory.map_changed(NEW_HASH, None, relocalise=False, frame_moved=False)
    record, = memory._writer.submitted
    assert record["map_hash"] == NEW_HASH and "confirm" not in record and "invalidated" not in record


@pytest.mark.parametrize("frame_moved", [True, None])
def test_a_moved_frame_still_clears_the_pose(tmp_path, frame_moved):
    """None: a caller that does not say (the default) -- as before 2026-12-10."""
    memory, _, _ = _memory(tmp_path, saved=_record())
    if frame_moved is None:
        memory.map_changed(NEW_HASH, None, relocalise=True)
    else:
        memory.map_changed(NEW_HASH, None, relocalise=True, frame_moved=frame_moved)
    record, = memory._writer.submitted
    assert record["invalidated"] == "the robot's map was replaced"
    assert memory.saved is None


def test_another_map_id_still_clears_the_pose_even_with_the_same_frame(tmp_path):
    memory, _, _ = _memory(tmp_path, saved=_record())
    memory.map_switched("map-other", NEW_HASH, None, frame_moved=False)
    record, = memory._writer.submitted
    assert "switched" in record["invalidated"] and memory.saved is None


def test_the_same_map_used_again_in_the_same_frame_keeps_the_pose(tmp_path):
    memory, _, _ = _memory(tmp_path, saved=_record())
    memory.map_switched(MAP, NEW_HASH, None, frame_moved=False)
    record, = memory._writer.submitted
    assert record["map_hash"] == NEW_HASH and record["confirm"] and "invalidated" not in record
    memory._writer.submitted.clear()
    memory.map_switched(MAP, "d" * 64, None)                 # frame moved (the default)
    assert memory._writer.submitted[-1]["invalidated"] and memory.saved is None


def test_a_cleared_pose_stays_cleared_across_a_content_only_change(tmp_path):
    """A survey cleared it: an edit afterwards has nothing to keep, and the
    survey's rule (no save until an operator placement) still holds."""
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.invalidate("survey sv-1")
    memory._writer.submitted.clear()
    memory.map_changed(NEW_HASH, None, relocalise=True, frame_moved=False)
    assert memory._writer.submitted == [] and memory.saved is None
    link.pose(3.0, 4.0, 0.1, at=100.0)
    assert not memory.save_tick(100.0)


async def test_a_kept_pose_still_goes_through_the_lidar_match_and_unconfirmed_asks_the_finder(tmp_path, caplog):
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.map_changed(NEW_HASH, None, relocalise=True, frame_moved=False)
    memory.finder = finder = WantRecorder()
    link.answer = lambda x, y, yaw: PlacedPose(False, "poor_fit", x, y, yaw, 0.2)
    pose, at = _tick_until(memory, 0.0, 30.0)
    assert pose is not None and pose.confirm
    with caplog.at_level(logging.INFO, logger="robot_bridge.pose_memory"):
        await memory.restore(pose, at)
    # handed to the relay's lidar match like any restore, never placed blindly
    assert link.restored == [(1.0, 2.0, 0.5)]
    assert "kept across a map change" in caplog.text and "NOT confirmed by the lidar" in caplog.text
    assert [(s, h) for s, h, _ in finder.wants] == [("restore", (1.0, 2.0, 0.5))]
    # nothing saved back while the lidar is against it
    link.last_localisation = LocalisationVerdict(False, "an unconfirmed restore", at)
    link.pose(1.0, 2.0, 0.5, at=at + 10.0)
    assert not memory.save_tick(at + 10.0)


def test_the_next_pose_the_lidar_vouches_for_drops_the_mark(tmp_path):
    memory, link, _ = _memory(tmp_path, saved=_record())
    memory.map_changed(NEW_HASH, None, relocalise=True, frame_moved=False)
    memory._writer.submitted.clear()
    link.last_localisation = LocalisationVerdict(True, "a matched placement", 99.0)
    link.pose(1.0, 2.0, 0.5, at=100.0)
    assert memory.save_tick(100.0)
    record, = memory._writer.submitted
    assert record["map_hash"] == NEW_HASH and "confirm" not in record
    assert memory.saved.confirm is None


def test_a_pose_saved_on_older_files_is_not_made_restorable_by_a_later_edit(tmp_path):
    """Saved on version A, the device already on B (not restorable): an edit
    B -> C in the same frame must not re-key it to C."""
    memory, _, _ = _memory(tmp_path, saved=_record(map_hash="e" * 64))
    memory.map_changed(NEW_HASH, None, relocalise=True, frame_moved=False)
    assert memory._writer.submitted == []
    assert memory.saved is not None and memory.saved.map_hash == "e" * 64


# ---- floors (0.0.45, SET_FLOOR) ---------------------------------------------------------------


def test_nothing_is_saved_on_a_new_floor_until_the_3d_map_confirms_it(tmp_path):
    """A floor swap's own /initialpose matched in 2-D is not the lidar's word
    on a floor: nothing is saved until floor_settled(True), and after an
    unconfirmed swap nothing until a person places the robot again."""
    from nav_link import LocalisationVerdict

    clock = [10.0]
    memory, link, _ = _memory(tmp_path)
    memory._clock = lambda: clock[0]
    memory.floor_switched(1, HASH, None)
    clock[0] = 11.0
    link.pose(1.0, 1.0, 0.0, at=11.0)
    link.last_localisation = LocalisationVerdict(True, "a matched placement", 11.0, "placement")
    assert memory._candidate(11.0) is None                      # held until the swap is settled
    memory.floor_settled(False)
    assert memory._candidate(11.0) is None                      # not confirmed: wait for a placement
    link.placements += 1
    assert memory._candidate(11.0) is not None


def test_a_confirmed_swap_saves_from_the_next_good_verdict(tmp_path):
    from nav_link import LocalisationVerdict

    clock = [10.0]
    memory, link, _ = _memory(tmp_path)
    memory._clock = lambda: clock[0]
    memory.floor_switched(1, HASH, None)
    memory.floor_settled(True)
    link.pose(1.0, 1.0, 0.0, at=11.0)
    link.last_localisation = LocalisationVerdict(True, "the 3-D map", 11.0, "finder")
    assert memory._candidate(11.0) is not None
