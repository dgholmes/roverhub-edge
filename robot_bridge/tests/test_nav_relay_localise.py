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

import lidar_mount
import nav_relay_process
import scan_locate
from nav_relay_process import (
    COMBINE_MIN_STILL_S,
    MATCHED_COV,
    OPERATOR_COV,
    SCAN_MAX_AGE_S,
    SCAN_RING_S,
    JobQueue,
    Localiser,
    ScanRing,
    ScanSet,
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
        "id": 2, "matched": True, "reason": None, "x": 1.0, "y": 2.0, "yaw": 0.5, "fit": 0.8,
        "scans": 0}}
    checked = locate_result_line(3, "unavailable", "no_pose", None, None, None)
    assert json.loads(json.dumps(checked)) == {"locate_result": {
        "id": 3, "outcome": "unavailable", "reason": "no_pose", "x": None, "y": None, "yaw": None,
        "from": None, "fit": None, "settled": False, "scans": 0}}
    assert initial_pose_result_line(2, True, None, (1.0, 2.0, 0.5), 0.8, 7)["initial_pose_result"]["scans"] == 7
    assert locate_result_line(3, "ok", None, (1.0, 2.0, 0.5), None, 0.8, scans=4)["locate_result"]["scans"] == 4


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


# The lidar at base_link: the frame the recorded scans' poses were found in,
# so the cases' "truth" is base_link's too and every older test reads as it did.
IDENTITY = (0.0, 0.0, 0.0)
# nav.launch.py's base_link -> livox_level, measured 2026-11-13.
MOUNT = (0.234, 0.015, 0.0)


class _Rig:
    """The Localiser over fakes: what it publishes, what it says. `used` is
    how many scans the fake ScanSet says its points came from; `mount` where
    TF says the scan's frame sits in base_link (None: TF cannot say)."""

    def __init__(self, lmap, points, believed=None, goal_active=False, settles=True, used=1,
                 mount=IDENTITY):
        self.published = []
        self.lines = []
        self.settle_asked = []
        scan = None if points is None else ScanSet(points, 0.0, used, mount)
        self.localiser = Localiser(
            scan_locate, lambda: scan, lambda: lmap, lambda: believed,
            lambda pose, cov: self.published.append((tuple(pose), cov)),
            lambda: goal_active,
            lambda pose: self.settle_asked.append(tuple(pose)) or settles,
            self.lines.append)


def test_set_position_publishes_the_match_with_a_tight_covariance(office):
    lmap, cases = office
    case = cases[0]   # dragged 1.8 m and 75 deg off
    rig = _Rig(lmap, case["points"], used=6)
    operator = _pose(case["believed"])
    rig.localiser.place({"x": operator[0], "y": operator[1], "yaw": operator[2], "id": 7})
    (pose, cov), = rig.published
    assert cov == MATCHED_COV and _near(pose, _pose(case["truth"]))
    line, = rig.lines
    body = line["initial_pose_result"]
    assert (body["id"], body["matched"], body["reason"], body["scans"]) == (7, True, None, 6)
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
    rig = _Rig(lmap, case["points"], believed=believed, used=3)
    rig.localiser.check({"id": 5})
    (pose, cov), = rig.published
    assert cov == MATCHED_COV and _near(pose, truth)
    assert rig.settle_asked == [pose]
    body = rig.lines[-1]["locate_result"]
    assert (body["id"], body["outcome"], body["settled"], body["scans"]) == (5, "reseeded", True, 3)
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
    # place_pose / check_pose pick AMCL's Localiser or the CloudPlacer when
    # the job runs (THE CLOUD LOCALISER); both run on the worker.
    assert 'worker.submit("initial_pose", place_pose' in body
    assert 'worker.submit("locate_check", check_pose' in body
    assert "(cloud_placer if localiser_watch.is_cloud() else localiser).place(request)" in body
    assert "(cloud_placer if localiser_watch.is_cloud() else localiser).check(request)" in body
    on_map = body[body.index("def on_map("):body.index("map_qos = ")]
    assert 'worker.submit("map", build_locate_map' in on_map
    stdin = body[body.index("for raw in sys.stdin:"):]
    assert ".place(" not in stdin and ".check(" not in stdin


def test_the_scan_is_still_taken_raw_and_only_deserialised_on_demand():
    body = _main_body()
    assert "raw=True" in body
    on_scan = body[body.index("def on_scan_from("):body.index("def on_scan_tick(")]
    assert "scan_ring.add(raw, arrived)" in on_scan and "deserialize_message" not in on_scan
    combine = body[body.index("def scan_set("):body.index("def newest_scan_arrived")]
    assert "deserialize_message(raw, LaserScan)" in combine
    assert "scan_ring.pick(since, time.monotonic())" in combine
    assert "scan_locate.combine_scans(scans)" in combine
    # The idle tick reads only the arrival time, twice a second: no deserialising.
    arrived = body[body.index("def newest_scan_arrived"):body.index("def current_locate_map")]
    assert "deserialize_message" not in arrived


def test_every_check_matches_the_scans_combined_since_the_robot_stopped():
    """COMBINING SCANS: the placement and the pre-walk check read the still
    spell now; the idle re-check passes the spell it was submitted in."""
    body = _main_body()
    since_stopped = body[body.index("def scan_since_stopped("):body.index("def newest_scan_arrived")]
    assert "scan_set(still.since(time.monotonic()))" in since_stopped
    assert "Localiser(scan_locate, scan_since_stopped," in body
    assert "scan_locate, scan_set, newest_scan_arrived," in body


def test_each_scans_pose_is_odometrys_at_its_own_stamp():
    """odom, never map: a reseed between two scans jumps map -> odom and
    would read as the robot moving. At the stamp, never the latest."""
    body = _main_body()
    pose = body[body.index("def scan_pose_in_odom("):body.index("def scan_set(")]
    assert "lookup_transform(ODOM_FRAME, frame_id, stamp," in pose
    assert "Time()" not in pose
    assert nav_relay_process.ODOM_FRAME == "odom"


# ---- which scans a check combines (COMBINING SCANS) ------------------------------


def _ring(*arrivals):
    ring = ScanRing()
    for t in arrivals:
        ring.add(f"scan@{t}", t)
    return ring


def _picked(ring, since, now):
    return [arrived for _, arrived in ring.pick(since, now)]


def test_the_ring_keeps_the_last_two_seconds_and_no_more_than_its_cap():
    ring = _ring(*[100.0 + 0.1 * i for i in range(31)])     # 100.0 .. 103.0 at 10 Hz
    kept = _picked(ring, 0.0, 103.0)
    assert kept[-1] == pytest.approx(103.0) and len(kept) >= 20
    assert all(103.0 - t <= SCAN_RING_S + 1e-9 for t in kept)
    crowded = ScanRing(keep_s=10.0, most=5)
    for i in range(9):
        crowded.add(i, 100.0 + 0.01 * i)
    assert len(crowded.pick(0.0, 100.1)) == 5


def test_a_robot_still_for_a_while_combines_every_scan_since_it_stopped():
    ring = _ring(100.0, 100.2, 100.4, 100.6, 100.8, 101.0)
    # Stopped at 100.3: the scans that arrived before were taken moving.
    assert _picked(ring, 100.3, 101.05) == [100.4, 100.6, 100.8, 101.0]


@pytest.mark.parametrize("since,why", [
    (None, "not known to be still"),
    (101.0 - COMBINE_MIN_STILL_S / 2, "stopped less than a scan period ago"),
    (101.02, "the newest scan was taken before it stopped"),
])
def test_otherwise_the_newest_scan_alone_as_before(since, why):
    ring = _ring(100.6, 100.8, 101.0)
    assert _picked(ring, since, 101.05) == [101.0], why


def test_no_fresh_scan_is_no_scan():
    assert ScanRing().pick(100.0, 101.0) == []
    ring = _ring(100.0, 100.2)
    assert ring.pick(None, 100.2 + SCAN_MAX_AGE_S + 0.01) == []
    assert ring.pick(99.0, 100.2 + SCAN_MAX_AGE_S + 0.01) == []


def test_a_placement_and_a_check_say_how_many_scans_they_matched(office):
    lmap, cases = office
    rig = _Rig(lmap, cases[2]["points"], believed=_pose(cases[2]["truth"]), used=11)
    rig.localiser.check({"id": 8})
    assert rig.lines[-1]["locate_result"]["scans"] == 11
    lonely = _Rig(lmap, None)
    lonely.localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 9})
    assert lonely.lines[-1]["initial_pose_result"]["scans"] == 0


# ---- the lidar's mount (THE LIDAR'S MOUNT, 2026-11-13) ------------------------------
#
# The recorded scans' "truth" is the pose of the SCAN frame that fits the map.
# With the lidar 0.234 m ahead of base_link, the base_link pose to publish is
# that composed with the mount's inverse, and AMCL's believed pose (base_link)
# must be moved into the scan frame before it is judged.


def _base(scan_pose, mount=MOUNT):
    return lidar_mount.base_from_scan(scan_pose, mount)


def test_set_position_publishes_base_link_where_the_scan_frame_matched(office):
    lmap, cases = office
    case = cases[0]
    rig = _Rig(lmap, case["points"], mount=MOUNT)
    operator = _pose(case["believed"])
    rig.localiser.place({"x": operator[0], "y": operator[1], "yaw": operator[2], "id": 7})
    (pose, cov), = rig.published
    truth_scan = _pose(case["truth"])
    assert cov == MATCHED_COV
    assert _near(pose, _base(truth_scan), metres=0.10)
    # ...and not the scan frame's own pose, which is the mount's length away.
    assert scan_locate.pose_gap(pose, truth_scan)[0] > 0.2
    body = rig.lines[-1]["initial_pose_result"]
    assert body["matched"] is True and (body["x"], body["y"], body["yaw"]) == pose


def test_set_position_searches_from_the_scan_frame_the_operators_pose_implies(office):
    """The operator drags base_link: the search's hint is where that puts the
    lidar, and an unmatched placement publishes the operator's own pose."""
    lmap, cases = office
    asked = []

    class Recording:
        @staticmethod
        def decide_placement(lmap_, points, hint):
            asked.append(hint)
            return scan_locate.Placement(False, "ambiguous", hint, 0.4)

    published = []
    scan = ScanSet(cases[0]["points"], 0.0, 1, MOUNT)
    localiser = Localiser(Recording, lambda: scan, lambda: lmap, lambda: None,
                          lambda pose, cov: published.append((tuple(pose), cov)),
                          lambda: False, lambda pose: True, [].append)
    localiser.place({"x": 1.0, "y": 2.0, "yaw": math.pi / 2, "id": 1})
    assert asked == [pytest.approx((1.0 - 0.015, 2.0 + 0.234, math.pi / 2))]
    assert published == [((1.0, 2.0, math.pi / 2), OPERATOR_COV)]


@pytest.mark.parametrize("index", [0, 1, 2])
def test_the_check_reseeds_base_link_where_the_scan_frame_fits(office, index):
    lmap, cases = office
    case = cases[index]
    believed = _base(_pose(case["believed"]))
    truth = _base(_pose(case["truth"]))
    rig = _Rig(lmap, case["points"], believed=believed, mount=MOUNT)
    rig.localiser.check({"id": 5})
    (pose, cov), = rig.published
    assert cov == MATCHED_COV and _near(pose, truth)
    assert rig.settle_asked == [pose]   # TF is waited on for base_link's pose
    body = rig.lines[-1]["locate_result"]
    assert body["outcome"] == "reseeded" and (body["x"], body["y"], body["yaw"]) == pose
    assert body["from"] == {"x": believed[0], "y": believed[1], "yaw": believed[2]}


def test_amcls_right_base_link_pose_is_ok_and_not_moved_by_the_mount(office):
    """The bug this fixes: AMCL right about base_link, its pose read as the
    scan's, is 0.23 m off the scan's fit -- past OK_DIST_M -- and was
    'corrected' by that much. Converted, it is left alone."""
    lmap, cases = office
    for case in cases:
        truth = _base(_pose(case["truth"]))
        rig = _Rig(lmap, case["points"], believed=truth, mount=MOUNT)
        rig.localiser.check({"id": 1})
        assert rig.published == [], case["name"]
        body = rig.lines[-1]["locate_result"]
        assert body["outcome"] == "ok" and (body["x"], body["y"], body["yaw"]) == truth


def test_the_old_way_would_have_moved_a_right_pose_by_the_mount(office):
    """The same right base_link pose handed to the matcher as the scan's (the
    identity mount, what the relay did before) is 'corrected' by ~0.23 m."""
    lmap, cases = office
    case = cases[1]
    truth = _base(_pose(case["truth"]))
    rig = _Rig(lmap, case["points"], believed=truth, mount=IDENTITY)
    rig.localiser.check({"id": 1})
    (pose, _), = rig.published
    assert scan_locate.pose_gap(pose, truth)[0] == pytest.approx(math.hypot(*MOUNT[:2]), abs=0.05)


def test_after_a_turn_on_the_spot_the_lidar_is_the_chord_away_and_the_check_still_agrees(office):
    """Turned 180 deg in place, the lidar has moved 2 d sin(90 deg) = 0.47 m:
    a scan pose read as base_link's would be that far off. Through the mount
    the check of the robot's own (turned) pose is ok."""
    lmap, cases = office
    case = cases[1]
    truth_scan = _pose(case["truth"])
    truth_base = _base(truth_scan)
    # The same spot, the robot facing the other way: the lidar is the chord
    # from where it was, and the scan seen there is the recorded one turned.
    turned_base = (truth_base[0], truth_base[1], truth_base[2] + math.pi)
    turned_lidar = lidar_mount.scan_from_base(turned_base, MOUNT)
    chord = scan_locate.pose_gap(truth_scan, turned_lidar)[0]
    assert chord == pytest.approx(2 * math.hypot(*MOUNT[:2]), abs=1e-9)
    # The scan from the turned lidar, made from the recorded one: the same
    # points in the map, seen from turned_lidar's frame.
    points = scan_locate.to_frame(case["points"], truth_scan, turned_lidar)
    rig = _Rig(lmap, points, believed=turned_base, mount=MOUNT)
    rig.localiser.check({"id": 2})
    assert rig.published == [] and rig.lines[-1]["locate_result"]["outcome"] == "ok"


def test_without_the_lidars_transform_nothing_is_matched_or_published(office):
    lmap, cases = office
    case = cases[0]
    rig = _Rig(lmap, case["points"], believed=_pose(case["believed"]), mount=None)
    rig.localiser.check({"id": 3})
    assert rig.published == [] and rig.settle_asked == []
    body = rig.lines[-1]["locate_result"]
    assert (body["outcome"], body["reason"]) == ("unavailable", lidar_mount.MOUNT_MISSING)

    rig = _Rig(lmap, case["points"], mount=None)
    rig.localiser.place({"x": 1.0, "y": 2.0, "yaw": 0.5, "id": 4})
    # Set position still places the robot -- where the operator said, unmatched.
    assert rig.published == [((1.0, 2.0, 0.5), OPERATOR_COV)]
    assert lidar_mount.MOUNT_MISSING in rig.lines[0]["error"]
    assert rig.lines[1] == initial_pose_result_line(4, False, "unavailable", (1.0, 2.0, 0.5), None, 1)


def test_the_mount_is_read_from_tf_for_the_newest_scans_frame():
    body = _main_body()
    mount = body[body.index("def mount_of("):body.index("def scan_pose_in_odom(")]
    assert "lookup_transform(BASE_FRAME, frame_id, Time())" in mount
    assert "return None" in mount   # never a default
    combine = body[body.index("def scan_set("):body.index("def scan_since_stopped")]
    assert "ScanSet(combined.points, entries[-1][1], combined.used, mount_of(frame))" in combine
