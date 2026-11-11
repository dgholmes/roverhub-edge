"""The relay child's localising half (2026-11-11), without ROS.

The Localiser is the whole of Set position's match and the pre-walk check
minus rclpy, so it runs here over the recorded office scans with the real
scan_locate; main() only wires it to rclpy, and that wiring is pinned by
reading the source, as test_nav_relay_process does for the rest of main().
"""
import json
import math
import pathlib
import threading

import numpy as np
import pytest

import nav_relay_process
import scan_locate
from nav_relay_process import (
    MATCHED_COV,
    OPERATOR_COV,
    JobQueue,
    Localiser,
    initial_pose_result_line,
    locate_result_line,
    parse_command_line,
    poses_agree,
)

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"


# ---- the protocol ------------------------------------------------------------


def test_parse_initial_pose_carries_the_bridges_request_id():
    assert parse_command_line('{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5, "id": 4}}') == {
        "initial_pose": {"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 4}
    }
    assert isinstance(parse_command_line('{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5, "id": -1}}'), str)


@pytest.mark.parametrize("bad", [
    '{"locate_check": {}}', '{"locate_check": {"id": true}}', '{"locate_check": {"id": 1.5}}',
    '{"locate_check": true}', '{"locate_check": {"id": -2}}',
])
def test_parse_locate_check_needs_a_natural_number_id(bad):
    assert parse_command_line('{"locate_check": {"id": 3}}') == {"locate_check": {"id": 3}}
    assert isinstance(parse_command_line(bad), str)


def test_result_lines_are_plain_json():
    placed = initial_pose_result_line(2, True, None, (1.0, 2.0, 0.5), 0.8)
    assert json.loads(json.dumps(placed)) == {"initial_pose_result": {
        "id": 2, "matched": True, "reason": None, "x": 1.0, "y": 2.0, "yaw": 0.5, "fit": 0.8}}
    checked = locate_result_line(3, "unavailable", "no_pose", None, None, None)
    assert json.loads(json.dumps(checked)) == {"locate_result": {
        "id": 3, "outcome": "unavailable", "reason": "no_pose", "x": None, "y": None, "yaw": None,
        "from": None, "fit": None, "settled": False}}


def test_poses_agree_within_the_settle_tolerance():
    assert poses_agree((1.0, 1.0, math.pi), (1.1, 1.05, -math.pi + 0.05))
    assert not poses_agree((1.0, 1.0, 0.0), (1.2, 1.0, 0.0))
    assert not poses_agree((1.0, 1.0, 0.0), (1.0, 1.0, math.radians(6.0)))


def test_the_matched_covariance_is_tight_and_the_operators_is_not():
    assert MATCHED_COV == (0.02, 0.02, 0.01)
    assert all(m < o for m, o in zip(MATCHED_COV, OPERATOR_COV, strict=True))


# ---- the Localiser over the recorded scans ----------------------------------------


@pytest.fixture(scope="module")
def office():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    lmap = scan_locate.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]),
                                        grid["origin_xy"])
    cases = json.loads((FIXTURES / "office_survey2_scans.json").read_text(encoding="utf-8"))["cases"]
    return lmap, cases


def _pose(p):
    return (p["x"], p["y"], math.radians(p["yaw_deg"]))


def _near(pose, truth, metres=0.10, degrees=3.0):
    dist, dyaw = scan_locate.pose_gap(pose, truth)
    return dist <= metres and dyaw <= math.radians(degrees)


class _Rig:
    """The Localiser over fakes: what it publishes, what it says."""

    def __init__(self, lmap, points, believed=None, goal_active=False, settles=True):
        self.published = []
        self.lines = []
        self.settle_asked = []
        self.localiser = Localiser(
            scan_locate, lambda: points, lambda: lmap, lambda: believed,
            lambda pose, cov: self.published.append((tuple(pose), cov)),
            lambda: goal_active,
            lambda pose: self.settle_asked.append(tuple(pose)) or settles,
            self.lines.append)


def test_set_position_publishes_the_match_with_a_tight_covariance(office):
    lmap, cases = office
    case = cases[0]   # dragged 1.8 m and 75 deg off
    rig = _Rig(lmap, case["points"])
    operator = _pose(case["believed"])
    rig.localiser.place({"x": operator[0], "y": operator[1], "yaw": operator[2], "id": 7})
    (pose, cov), = rig.published
    assert cov == MATCHED_COV and _near(pose, _pose(case["truth"]))
    line, = rig.lines
    body = line["initial_pose_result"]
    assert (body["id"], body["matched"], body["reason"]) == (7, True, None)
    assert (body["x"], body["y"], body["yaw"]) == pose
    assert body["fit"] >= scan_locate.MIN_FIT


def test_set_position_without_a_scan_publishes_the_operators_pose_as_before(office):
    lmap, _ = office
    rig = _Rig(lmap, None)
    rig.localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 1})
    assert rig.published == [((1.0, 2.0, 0.5), OPERATOR_COV)]
    assert rig.lines == [initial_pose_result_line(1, False, "no_scan", (1.0, 2.0, 0.5), None)]


def test_set_position_without_a_map_publishes_the_operators_pose(office):
    _, cases = office
    rig = _Rig(None, cases[0]["points"])
    rig.localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 1})
    assert rig.published == [((1.0, 2.0, 0.5), OPERATOR_COV)]
    assert rig.lines[0]["initial_pose_result"]["reason"] == "no_map"


def test_a_matcher_fault_still_places_the_operators_pose():
    class Broken:
        @staticmethod
        def decide_placement(*_):
            raise RuntimeError("boom")

    lines, published = [], []
    localiser = Localiser(Broken, lambda: None, lambda: None, lambda: None,
                          lambda pose, cov: published.append((tuple(pose), cov)),
                          lambda: False, lambda pose: True, lines.append)
    localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5})
    assert published == [((1.0, 2.0, 0.5), OPERATOR_COV)]
    assert "scan match failed" in lines[0]["error"]
    assert lines[1] == initial_pose_result_line(None, False, "unavailable", (1.0, 2.0, 0.5), None)


@pytest.mark.parametrize("index", [0, 1, 2])
def test_the_check_reseeds_amcls_wrong_pose_and_waits_for_tf(office, index):
    lmap, cases = office
    case = cases[index]
    believed, truth = _pose(case["believed"]), _pose(case["truth"])
    rig = _Rig(lmap, case["points"], believed=believed)
    rig.localiser.check({"id": 5})
    (pose, cov), = rig.published
    assert cov == MATCHED_COV and _near(pose, truth)
    assert rig.settle_asked == [pose]
    body = rig.lines[-1]["locate_result"]
    assert (body["id"], body["outcome"], body["settled"]) == (5, "reseeded", True)
    assert (body["x"], body["y"], body["yaw"]) == pose
    assert body["from"] == {"x": believed[0], "y": believed[1], "yaw": believed[2]}


def test_the_check_of_a_right_pose_publishes_nothing(office):
    lmap, cases = office
    truth = _pose(cases[1]["truth"])
    rig = _Rig(lmap, cases[1]["points"], believed=truth)
    rig.localiser.check({"id": 1})
    assert rig.published == []
    assert rig.lines[-1]["locate_result"]["outcome"] == "ok"


def test_a_lost_robot_publishes_nothing(office):
    lmap, _ = office
    angles = np.linspace(0.0, 2.0 * math.pi, 200, endpoint=False)
    ring = 0.8 * np.stack([np.cos(angles), np.sin(angles)], axis=1)
    rig = _Rig(lmap, ring, believed=(1.0, -1.0, 0.0))
    rig.localiser.check({"id": 2})
    assert rig.published == []
    body = rig.lines[-1]["locate_result"]
    # Corners of the office half-fit a ring in places, none clearly: either
    # reason is a refusal, and that is what is pinned.
    assert body["outcome"] == "lost" and body["reason"] in ("poor_fit", "ambiguous")


def test_the_check_never_reseeds_under_a_walking_goal(office):
    """The backstop at the one place that can publish: the bridge never asks
    while a goal walks, and if it ever did, AMCL's pose is not moved."""
    lmap, cases = office
    rig = _Rig(lmap, cases[0]["points"], believed=_pose(cases[0]["believed"]), goal_active=True)
    rig.localiser.check({"id": 3})
    assert rig.published == [] and rig.settle_asked == []
    body = rig.lines[-1]["locate_result"]
    assert (body["outcome"], body["reason"]) == ("unavailable", "goal_active")


def test_the_check_without_an_amcl_pose_is_unavailable(office):
    lmap, cases = office
    rig = _Rig(lmap, cases[0]["points"], believed=None)
    rig.localiser.check({"id": 4})
    assert rig.published == []
    assert rig.lines == [locate_result_line(4, "unavailable", "no_pose", None, None, None)]


def test_a_reseed_tf_never_shows_is_still_answered(office):
    lmap, cases = office
    rig = _Rig(lmap, cases[2]["points"], believed=_pose(cases[2]["believed"]), settles=False)
    rig.localiser.check({"id": 6})
    body = rig.lines[-1]["locate_result"]
    assert (body["outcome"], body["settled"]) == ("reseeded", False)


def test_the_job_queue_runs_jobs_in_order_and_survives_a_failure():
    lines, done = [], []
    finished = threading.Event()
    queue = JobQueue(lines.append)
    queue.start()
    queue.submit("first", done.append, 1)
    queue.submit("broken", lambda: 1 / 0)
    queue.submit("second", done.append, 2)
    queue.submit("last", finished.set)
    assert finished.wait(2.0)
    queue.stop()
    assert done == [1, 2]
    assert len(lines) == 1 and "broken failed" in lines[0]["error"]


# ---- main()'s wiring, which needs ROS to run ------------------------------------


def _main_body():
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    return source[source.index("def main() -> int:"):]


def test_the_child_matches_against_map_servers_map_not_the_planning_grid():
    """The planning grid is free only along the walked corridor and would
    match nothing; /map is published once, so it is read transient local."""
    body = _main_body()
    assert 'create_subscription(OccupancyGrid, "/map", on_map, map_qos)' in body
    assert "DurabilityPolicy.TRANSIENT_LOCAL" in body[body.index("map_qos = "):]
    assert '"/planning_map"' not in body


def test_matching_runs_on_the_worker_never_on_stdin_or_the_executor():
    """A match takes seconds on the Jetson: on the stdin thread it would hold
    up a cancel, on the executor's it would hold up /cmd_vel."""
    body = _main_body()
    assert 'worker.submit("initial_pose", localiser.place' in body
    assert 'worker.submit("locate_check", localiser.check' in body
    on_map = body[body.index("def on_map("):body.index("map_qos = ")]
    assert 'worker.submit("map", build_locate_map' in on_map
    assert "localiser.place(" not in body and "localiser.check(" not in body


def test_the_scan_is_still_taken_raw_and_only_deserialised_on_demand():
    body = _main_body()
    assert "raw=True" in body
    newest = body[body.index("def newest_scan()"):body.index("def current_locate_map")]
    assert "deserialize_message(newest[0], LaserScan)" in newest
    assert "SCAN_MAX_AGE_S" in newest
    # The idle tick reads only the arrival time, twice a second: no deserialising.
    arrived = newest[newest.index("def newest_scan_arrived"):]
    assert "deserialize_message" not in arrived
