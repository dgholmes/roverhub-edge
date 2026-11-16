"""The relay child's walk check (2026-11-11), without ROS.

While the child holds a goal it matches the newest scan against the map round
AMCL's pose once a second and reports what it found as a `walk_check` line;
the bridge judges (test_nav_supervisor_walk.py). WalkMonitor is that minus
rclpy, so it runs here over fakes and the recorded office scans; main()'s
wiring is pinned by reading the source, as test_nav_relay_idle does. Every
line it writes is also read back through NavLink's own parser, so the two
halves of the protocol cannot drift apart unnoticed.
"""
import json
import math
import pathlib

import numpy as np
import pytest

import lidar_mount
import nav_relay_process
import scan_locate
from nav_link import _walk_check
from nav_relay_process import (
    WALK_CHECK_HZ,
    WALK_CHECK_MAX_WZ,
    WALK_LATEST_MAX_SKEW_S,
    WALK_ODOM_MAX_AGE_S,
    WALK_OUTCOMES,
    WALK_REASONS,
    WALK_RESEED_GRACE_S,
    WalkMonitor,
    WalkScan,
    compose,
    map_odom_jump,
    pose_at_scan,
    walk_check_line,
)

FIXTURES = pathlib.Path(__file__).resolve().parent / "fixtures"
# Where TF says the scan's frame sits in base_link. The identity reads every
# older test as before; THE LIDAR'S MOUNT tests below set the measured one.
IDENTITY = (0.0, 0.0, 0.0)
MOUNT = (0.234, 0.015, 0.0)


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


class FakeLocate:
    """scan_locate's walk_check, answering what a test sets."""

    def __init__(self, result="default"):
        self.result = result
        self.calls = []

    def walk_check(self, lmap, points, pose):
        self.calls.append((lmap, points, pose))
        if self.result == "default":
            return scan_locate.WalkCheck(0.8, 0.7, pose, 0.8, 0.7, 0.0, 0.0)
        return self.result


class Rig:
    def __init__(self, locate=None):
        self.clock = Clock()
        self.locate = locate or FakeLocate()
        self.goal = (1, 7)  # (token, goal id)
        self.scan = WalkScan(np.zeros((100, 2)), self.clock.t - 0.1, (1.0, 2.0, 0.3), mount=IDENTITY)
        self.map = object()
        self.map_odom = (0.0, 0.0, 0.0)
        self.base = (2.0, 0.0, 0.0)
        self.wz = None  # (wz, t)
        self.initial_pose_at = None
        self.lines = []
        self.submitted = []
        self.busy = False
        self.monitor = WalkMonitor(
            self.locate, lambda: self.goal, lambda: self.scan, lambda: self.map,
            lambda: self.map_odom, lambda: self.base, lambda: self.wz, lambda: self.initial_pose_at,
            self.lines.append, clock=self.clock)

    def submit_if_idle(self, name, fn, *args):
        if self.busy:
            return False
        self.submitted.append((name, fn, args))
        return True

    def run(self):
        """One tick and the job it submitted, as the worker would run it."""
        why = self.monitor.tick(self.submit_if_idle)
        if why is None:
            _, fn, args = self.submitted.pop()
            fn(*args)
        return why

    def body(self, index=-1):
        return self.lines[index]["walk_check"]


@pytest.fixture
def rig():
    return Rig()


# ---- the arithmetic ------------------------------------------------------------------


def test_compose_places_a_child_pose_in_its_parent():
    x, y, yaw = compose((1.0, 2.0, math.pi / 2), (1.0, 0.0, 0.1))
    assert (x, y, yaw) == pytest.approx((1.0, 3.0, math.pi / 2 + 0.1))


def test_no_change_in_map_odom_is_no_jump_however_far_odometry_moved():
    assert map_odom_jump((1.0, 1.0, 0.5), (1.0, 1.0, 0.5), (30.0, -4.0, 2.0)) == pytest.approx((0.0, 0.0))


def test_a_shift_of_map_odom_is_the_jump():
    metres, degrees = map_odom_jump((0.0, 0.0, 0.0), (0.3, -0.4, 0.0), (5.0, 5.0, 1.0))
    assert (metres, degrees) == pytest.approx((0.5, 0.0))


def test_a_turn_of_map_odom_moves_the_robot_by_its_lever_arm():
    """AMCL turning the odom frame 10 deg about the map's origin moves a robot
    standing 3 m out by 2 * 3 * sin(5 deg)."""
    metres, degrees = map_odom_jump((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(10.0)), (3.0, 0.0, 0.0))
    assert metres == pytest.approx(2 * 3 * math.sin(math.radians(5.0)))
    assert degrees == pytest.approx(10.0)


def test_the_jumps_turn_is_wrapped():
    _, degrees = map_odom_jump((0.0, 0.0, math.radians(179.0)), (0.0, 0.0, math.radians(-179.0)),
                               (0.0, 0.0, 0.0))
    assert degrees == pytest.approx(2.0)


# ---- the line ------------------------------------------------------------------------


def test_a_checked_line_round_trips_through_the_bridges_parser():
    result = scan_locate.WalkCheck(0.81234, 0.7, (1.0, 2.0, 0.0), 0.9, 0.8, 0.123456, 1.23456)
    line = json.loads(json.dumps(walk_check_line(7, "checked", None, result, (0.05, 1.5, 1.0), 0.12, 55.0,
                                                 "latest")))
    body = line["walk_check"]
    assert body == {"goal": 7, "outcome": "checked", "reason": None, "fit": 0.812, "best_fit": 0.9,
                    "score": 0.7, "best_score": 0.8, "offset_m": 0.123, "offset_deg": 1.23,
                    "jump_m": 0.05, "jump_deg": 1.5, "jump_s": 1.0, "scan_age_s": 0.12,
                    "pose_from": "latest", "t": 55.0}
    sample = _walk_check(body, 3.0)
    assert (sample.goal, sample.outcome, sample.fit, sample.offset_m, sample.jump_m) == (7, "checked", 0.812, 0.123, 0.05)


@pytest.mark.parametrize("outcome,reason", [("skipped", r) for r in ("turning", "reseeded")]
                         + [("unavailable", r) for r in ("no_map", "no_scan", "no_pose", "few_points",
                                                          "no_lidar_tf")])
def test_every_other_line_round_trips_without_match_numbers(outcome, reason):
    body = json.loads(json.dumps(walk_check_line(2, outcome, reason)))["walk_check"]
    assert all(body[name] is None for name in ("fit", "best_fit", "score", "best_score", "offset_m",
                                                "offset_deg", "jump_m", "jump_deg", "jump_s"))
    sample = _walk_check(body, 0.0)
    assert (sample.outcome, sample.reason) == (outcome, reason)


def test_the_outcomes_and_reasons_are_the_protocols():
    assert WALK_OUTCOMES == ("checked", "skipped", "unavailable")
    assert set(WALK_REASONS) == {"turning", "reseeded", "no_map", "no_scan", "no_pose", "few_points",
                                 "no_lidar_tf"}


# ---- when it runs ---------------------------------------------------------------------


def test_no_goal_no_check(rig):
    rig.goal = None
    assert rig.run() == "no_goal"
    assert rig.submitted == [] and rig.lines == []


def test_a_busy_worker_skips_the_tick_rather_than_queue(rig):
    rig.busy = True
    assert rig.monitor.tick(rig.submit_if_idle) == "busy"
    assert rig.submitted == []


def test_a_held_goal_is_checked_and_the_line_names_it(rig):
    assert rig.run() is None
    body = rig.body()
    assert (body["goal"], body["outcome"], body["reason"]) == (7, "checked", None)
    assert body["fit"] == 0.8 and body["offset_m"] == 0.0
    assert body["pose_from"] == "stamped"
    assert body["scan_age_s"] == pytest.approx(0.1)
    assert body["t"] == rig.clock.t


def test_the_scan_is_matched_at_amcls_pose_of_its_frame_at_its_stamp(rig):
    rig.run()
    lmap, points, pose = rig.locate.calls[-1]
    assert lmap is rig.map and points is rig.scan.points and pose == (1.0, 2.0, 0.3)


def test_a_goal_that_ended_or_was_replaced_before_the_worker_ran_says_nothing(rig):
    rig.monitor.tick(rig.submit_if_idle)
    _, fn, args = rig.submitted.pop()
    rig.goal = (2, 8)
    fn(*args)
    rig.goal = None
    rig.monitor.tick(rig.submit_if_idle)
    assert rig.lines == [] and rig.locate.calls == []


@pytest.mark.parametrize("missing,reason", [("map", "no_map"), ("scan", "no_scan")])
def test_no_map_or_no_fresh_scan_is_unavailable(rig, missing, reason):
    setattr(rig, missing, None)
    rig.run()
    assert (rig.body()["outcome"], rig.body()["reason"]) == ("unavailable", reason)


def test_no_transform_at_the_scans_stamp_is_unavailable_never_the_latest(rig):
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.2, None)
    rig.run()
    body = rig.body()
    assert (body["outcome"], body["reason"], body["pose_from"]) == ("unavailable", "no_pose", None)
    assert body["scan_age_s"] == pytest.approx(0.2)
    assert rig.locate.calls == []


def test_too_few_points_is_unavailable(rig):
    rig.locate.result = None
    rig.run()
    assert (rig.body()["outcome"], rig.body()["reason"]) == ("unavailable", "few_points")


def test_turning_fast_is_skipped_not_judged(rig):
    rig.wz = (-(WALK_CHECK_MAX_WZ + 0.01), rig.clock.t - 0.05)
    rig.run()
    assert (rig.body()["outcome"], rig.body()["reason"]) == ("skipped", "turning")
    assert rig.locate.calls == []


def test_turning_slowly_or_an_old_odom_report_is_checked(rig):
    rig.wz = (WALK_CHECK_MAX_WZ, rig.clock.t)
    rig.run()
    rig.wz = (5.0, rig.clock.t - WALK_ODOM_MAX_AGE_S - 0.01)  # says nothing about now
    rig.run()
    assert [line["walk_check"]["outcome"] for line in rig.lines] == ["checked", "checked"]


# ---- the jump -------------------------------------------------------------------------


def test_the_first_check_of_a_goal_has_no_jump_and_the_next_measures_from_it(rig):
    rig.run()
    assert rig.body()["jump_m"] is None
    rig.clock.t += 1.0
    rig.map_odom = (0.4, 0.0, 0.0)
    rig.run()
    body = rig.body()
    assert (body["jump_m"], body["jump_deg"], body["jump_s"]) == pytest.approx((0.4, 0.0, 1.0))
    rig.clock.t += 1.0
    rig.run()  # measured from the previous check, not the first
    assert rig.body()["jump_m"] == pytest.approx(0.0)


def test_odometry_alone_is_no_jump(rig):
    rig.run()
    rig.clock.t += 1.0
    rig.base = (4.0, 1.0, 1.0)  # the robot walked; AMCL's correction did not move
    rig.run()
    assert rig.body()["jump_m"] == pytest.approx(0.0)


def test_a_new_goal_starts_its_own_reference(rig):
    rig.run()
    rig.goal = (2, 8)
    rig.map_odom = (5.0, 5.0, 1.0)
    rig.clock.t += 1.0
    rig.run()
    assert (rig.body()["goal"], rig.body()["jump_m"]) == (8, None)


def test_the_jump_is_reported_on_a_skipped_check_too(rig):
    rig.run()
    rig.clock.t += 1.0
    rig.map_odom = (0.0, 0.5, 0.0)
    rig.wz = (1.0, rig.clock.t)
    rig.run()
    assert (rig.body()["outcome"], rig.body()["jump_m"]) == ("skipped", pytest.approx(0.5))


def test_no_map_odom_or_no_base_is_no_jump(rig):
    rig.run()
    rig.clock.t += 1.0
    rig.base = None
    rig.map_odom = (1.0, 0.0, 0.0)
    rig.run()
    assert rig.body()["jump_m"] is None


def test_after_an_initial_pose_nothing_is_judged_until_the_grace_ends(rig):
    """AMCL applies a reseed published just before the walk -- the pre-walk
    check's, or the idle check's -- after it has begun: that must not read as
    a jump, nor the old pose as an offset."""
    rig.run()
    rig.clock.t += 1.0
    rig.initial_pose_at = rig.clock.t - 0.5
    rig.map_odom = (1.5, 0.0, 0.0)
    rig.run()
    body = rig.body()
    assert (body["outcome"], body["reason"], body["jump_m"]) == ("skipped", "reseeded", None)
    assert rig.locate.calls[1:] == []
    rig.clock.t = rig.initial_pose_at + WALK_RESEED_GRACE_S + 0.01
    rig.run()
    body = rig.body()
    # Measured from the pose AMCL took during the grace, not from before it.
    assert (body["outcome"], body["jump_m"]) == ("checked", pytest.approx(0.0))


# ---- over the recorded office scans -------------------------------------------------


@pytest.fixture(scope="module")
def office():
    grid = np.load(FIXTURES / "office_survey2_structure.npz")
    lmap = scan_locate.build_locate_map(grid["occupied"].astype(bool), float(grid["resolution"]),
                                        grid["origin_xy"])
    case = json.loads((FIXTURES / "office_survey2_scans.json").read_text(encoding="utf-8"))["cases"][1]
    truth = (case["truth"]["x"], case["truth"]["y"], math.radians(case["truth"]["yaw_deg"]))
    return lmap, scan_locate.combine_scans([(np.array(case["points"]), None)]).points, truth


def test_a_real_scan_at_its_true_pose_and_half_a_metre_off(office):
    lmap, points, truth = office
    rig = Rig(locate=scan_locate)
    rig.map = lmap
    rig.scan = WalkScan(points, rig.clock.t - 0.1, truth, mount=IDENTITY)
    rig.run()
    good = rig.body()
    rig.scan = WalkScan(points, rig.clock.t - 0.1, (truth[0] + 0.5, truth[1], truth[2]), mount=IDENTITY)
    rig.run()
    bad = rig.body()
    assert good["fit"] >= 0.85 and good["offset_m"] <= 0.05
    assert bad["fit"] < 0.4 and bad["offset_m"] == pytest.approx(0.5, abs=0.05)
    assert bad["best_score"] > 1.3 * bad["score"]


# ---- main()'s wiring, which needs ROS to run ------------------------------------------


def _main_body():
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    return source[source.index("def main() -> int:"):]


def test_the_check_exists_only_when_turned_on_and_ticks_in_its_own_group():
    body = _main_body()
    timer = body[body.index("if walk_check:"):]
    timer = timer[:timer.index("def on_map(")]
    assert "node.create_timer(1.0 / WALK_CHECK_HZ, on_walk_tick" in timer
    assert "callback_group=MutuallyExclusiveCallbackGroup()" in timer
    assert WALK_CHECK_HZ == 1.0


def test_the_tick_only_submits_into_an_idle_worker():
    body = _main_body()
    tick = body[body.index("def on_walk_tick"):body.index("if walk_check:")]
    assert "walk_monitor.tick(worker.submit_if_idle)" in tick
    assert "except Exception" in tick  # an exception out of a timer would end the spin


def test_the_scan_is_placed_at_its_stamp_and_the_goal_is_recorded_with_its_id():
    body = _main_body()
    scan = body[body.index("def newest_walk_scan"):body.index("def latest_pose")]
    assert "lookup_transform(MAP_FRAME, frame, stamp," in scan
    assert "lookup_transform(MAP_FRAME, frame, Time())" in scan
    # The latest only through pose_at_scan, which bounds its skew.
    assert "pose, source = pose_at_scan(at_stamp, latest, stamp.nanoseconds * 1e-9)" in scan
    assert "WalkScan(points, newest[1], pose, source, mount_of(frame))" in scan
    assert "combine_scans([(points, None)])" in scan
    send = body[body.index("def send_goal"):body.index("def cancel_goal")]
    assert send.index("supersede_previous_goal") < send.index('state["walk_goal"] = (token, gid)')
    publish = body[body.index("def publish_initial_pose"):]
    publish = publish[:publish.index("# --- localising")]
    assert 'state["initial_pose_at"] = time.monotonic()' in publish


def test_the_walk_check_publishes_nothing():
    """It only reports: the one publisher in the file is /initialpose, and the
    walk monitor is never handed it."""
    body = _main_body()
    monitor = body[body.index("walk_monitor = WalkMonitor("):body.index("walk_failed = ")]
    assert "publish" not in monitor


def test_the_flag_turns_it_off():
    from nav_relay_process import parse_args
    assert parse_args(["--max-speed", "0.5"])[4] is True
    assert parse_args(["--max-speed", "0.5", "--no-walk-check"])[4] is False
    assert parse_args(["--max-speed", "0.5", "--no-walk-check"])[3] is True


# ---- the pose when TF cannot give it at the scan's stamp -----------------------------

POSE = (1.0, 2.0, 0.3)
LATEST = (1.05, 2.0, 0.31)


def test_the_pose_at_the_scans_stamp_comes_first():
    asked = []
    assert pose_at_scan(lambda: POSE, lambda: asked.append(1), 50.0) == (POSE, "stamped")
    assert asked == []  # the latest is never even looked up


@pytest.mark.parametrize("skew", [0.0, 0.1, -0.1, WALK_LATEST_MAX_SKEW_S, -WALK_LATEST_MAX_SKEW_S])
def test_the_latest_transform_stands_in_within_the_skew(skew):
    assert pose_at_scan(lambda: None, lambda: (LATEST, 50.0 + skew), 50.0) == (LATEST, "latest")


@pytest.mark.parametrize("skew", [WALK_LATEST_MAX_SKEW_S + 0.01, -(WALK_LATEST_MAX_SKEW_S + 0.01), 3.0])
def test_a_latest_transform_from_another_moment_is_no_pose(skew):
    assert pose_at_scan(lambda: None, lambda: (LATEST, 50.0 + skew), 50.0) == (None, None)


def test_neither_is_no_pose():
    assert pose_at_scan(lambda: None, lambda: None, 50.0) == (None, None)


def test_an_unstamped_scan_cannot_borrow_the_latest():
    """Stamp 0 has no moment; the latest is 1.7e9 s from it."""
    assert pose_at_scan(lambda: None, lambda: (LATEST, 1.7e9), 0.0) == (None, None)
    assert pose_at_scan(lambda: None, lambda: (LATEST, float("nan")), 50.0) == (None, None)


def test_the_skew_costs_well_under_the_bridges_offset_limits():
    """The robot's motion over the skew, at the speed ceiling (0.5 m/s, 0.64
    at most) and the fastest turn still checked, against the 0.3 m / 8 deg
    the bridge stops at."""
    from nav_supervisor import WALK_MAX_OFFSET_DEG, WALK_MAX_OFFSET_M
    assert WALK_LATEST_MAX_SKEW_S == 0.15
    assert 0.5 * WALK_LATEST_MAX_SKEW_S <= 0.075 <= WALK_MAX_OFFSET_M / 4
    assert 0.64 * WALK_LATEST_MAX_SKEW_S < WALK_MAX_OFFSET_M / 3
    assert math.degrees(WALK_CHECK_MAX_WZ * WALK_LATEST_MAX_SKEW_S) <= 3.01 < WALK_MAX_OFFSET_DEG / 2


def test_a_check_at_the_latest_transform_is_made_and_says_so(rig):
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.1, LATEST, "latest", IDENTITY)
    rig.run()
    body = rig.body()
    assert (body["outcome"], body["pose_from"]) == ("checked", "latest")
    assert rig.locate.calls[-1][2] == LATEST


def test_a_scan_with_no_pose_has_no_source():
    assert WalkScan(np.zeros((1, 2)), 0.0, None, "latest").source is None


# ---- the lidar's mount (THE LIDAR'S MOUNT, 2026-11-13) ------------------------------


def test_without_the_lidars_transform_the_offset_is_not_measured(rig):
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.1, (1.0, 2.0, 0.3), mount=None)
    rig.run()
    body = rig.body()
    assert (body["outcome"], body["reason"]) == ("unavailable", lidar_mount.MOUNT_MISSING)
    assert rig.locate.calls == []
    assert _walk_check(body, 0.0).reason == lidar_mount.MOUNT_MISSING  # the bridge reads it


def test_the_scan_is_still_matched_at_the_scan_frames_own_pose(rig):
    """map <- scan frame comes from TF, which applies the mount already: it
    is matched as it is, never converted again."""
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.1, (1.0, 2.0, 0.3), mount=MOUNT)
    rig.run()
    assert rig.locate.calls[-1][2] == (1.0, 2.0, 0.3)


@pytest.mark.parametrize("turn_deg", [8.0, 16.0])
def test_the_offset_is_base_links_a_turn_about_the_lidar_moves_it_by_the_chord(turn_deg):
    """The best fit is the scan frame turned in place: the lidar has not
    moved, base_link has, by 2 d sin(theta/2). That is the offset reported."""
    scan_pose = (1.0, 2.0, 0.3)
    turn = math.radians(turn_deg)
    best = (1.0, 2.0, 0.3 + turn)
    locate = FakeLocate(scan_locate.WalkCheck(0.5, 0.4, best, 0.9, 0.8, 0.0, turn_deg))
    rig = Rig(locate=locate)
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.1, scan_pose, mount=MOUNT)
    rig.run()
    body = rig.body()
    chord = 2 * math.hypot(*MOUNT[:2]) * math.sin(turn / 2)
    assert body["outcome"] == "checked"
    assert body["offset_m"] == pytest.approx(chord, abs=1e-3)
    assert body["offset_deg"] == pytest.approx(turn_deg, abs=1e-2)
    assert body["fit"] == 0.5 and body["best_fit"] == 0.9


def test_a_shift_without_a_turn_is_the_same_offset_in_either_frame():
    scan_pose = (1.0, 2.0, 0.3)
    best = (1.3, 2.4, 0.3)
    locate = FakeLocate(scan_locate.WalkCheck(0.5, 0.4, best, 0.9, 0.8, 0.5, 0.0))
    rig = Rig(locate=locate)
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.1, scan_pose, mount=MOUNT)
    rig.run()
    assert rig.body()["offset_m"] == pytest.approx(0.5, abs=1e-3)


def test_nothing_better_nearby_is_no_offset_whatever_the_mount():
    rig = Rig()
    rig.scan = WalkScan(np.zeros((100, 2)), rig.clock.t - 0.1, (1.0, 2.0, 0.3), mount=MOUNT)
    rig.run()
    assert rig.body()["offset_m"] == 0.0


def test_a_real_scan_at_base_links_true_pose_through_the_measured_mount(office):
    lmap, points, truth = office
    rig = Rig(locate=scan_locate)
    rig.map = lmap
    rig.scan = WalkScan(points, rig.clock.t - 0.1, truth, mount=MOUNT)
    rig.run()
    good = rig.body()
    assert good["fit"] >= 0.85 and good["offset_m"] <= 0.05
