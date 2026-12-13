"""The Nav2 relay child: only its pure parts run here.

rclpy exists only on the edge devices, so what is pinned is the line protocol
(a malformed line must never kill the child mid-goal), the velocity clamp, the
quaternion and covariance arithmetic, and that importing the module pulls in
neither ROS 2 nor either Dobot SDK. The ROS half needs Nav2 and the robot.
"""
import ast
import io
import json
import math
import pathlib
import subprocess
import sys
import threading

import pytest

import nav_relay_process
from nav_relay_process import (
    GoalTracker,
    clamp_cmd_vel,
    goal_state_for_status,
    goal_state_line,
    goal_yaw,
    parse_command_line,
    pose_from_transform,
    pose_report,
    quaternion_to_yaw,
    SCAN_TOPICS,
    claim_accepted_goal,
    scan_report,
    supersede_previous_goal,
    tf_pose_report,
    transform_is_fresh,
    yaw_to_quaternion,
)

# ---- parse_command_line --------------------------------------------------


def test_parse_command_line_rejects_unknown_keys():
    assert isinstance(parse_command_line('{"fly": true}'), str)


def test_parse_command_line_rejects_malformed_json():
    assert isinstance(parse_command_line("{nope"), str)


def test_parse_command_line_rejects_a_non_object():
    assert isinstance(parse_command_line("[1, 2]"), str)
    assert isinstance(parse_command_line("3"), str)


def test_parse_command_line_rejects_more_than_one_command_per_line():
    assert isinstance(parse_command_line('{"cancel": true, "goal": {"x": 1, "y": 2}}'), str)


def test_parse_goal_requires_finite_coordinates():
    assert isinstance(parse_command_line('{"goal": {"x": "NaN", "y": 1}}'), str)
    assert isinstance(parse_command_line('{"goal": {"x": NaN, "y": 1}}'), str)
    assert isinstance(parse_command_line('{"goal": {"x": Infinity, "y": 1}}'), str)
    assert isinstance(parse_command_line('{"goal": {"x": true, "y": 1}}'), str)
    assert isinstance(parse_command_line('{"goal": {"x": 1}}'), str)


def test_parse_goal_accepts_a_null_yaw():
    assert parse_command_line('{"goal": {"x": 1.0, "y": 2.0, "yaw": null}}')["goal"]["yaw"] is None


def test_parse_goal_treats_a_missing_yaw_as_null():
    assert parse_command_line('{"goal": {"x": 1.0, "y": 2.0}}')["goal"]["yaw"] is None


def test_parse_goal_rejects_a_non_finite_yaw():
    assert isinstance(parse_command_line('{"goal": {"x": 1, "y": 2, "yaw": "up"}}'), str)
    assert isinstance(parse_command_line('{"goal": {"x": 1, "y": 2, "yaw": NaN}}'), str)


def test_parse_goal_returns_floats():
    goal = parse_command_line('{"goal": {"x": 1, "y": 2, "yaw": 3}}')["goal"]
    assert goal == {"x": 1.0, "y": 2.0, "yaw": 3.0}
    assert all(isinstance(v, float) for v in goal.values())


def test_parse_goal_carries_the_bridges_goal_id():
    goal = parse_command_line('{"goal": {"x": 1, "y": 2, "yaw": null, "id": 7}}')["goal"]
    assert goal == {"x": 1.0, "y": 2.0, "yaw": None, "id": 7}


@pytest.mark.parametrize("bad", ['"7"', "true", "1.5", "-1", "null"])
def test_parse_goal_refuses_an_id_that_is_not_a_natural_number(bad):
    assert isinstance(parse_command_line('{"goal": {"x": 1, "y": 2, "id": %s}}' % bad), str)


def test_goal_state_lines_echo_the_goal_id():
    """The parent counts a word only for the goal it last sent (Task 8): a
    terminal word for an earlier goal still in the pipe must be attributable."""
    assert goal_state_line("succeeded", 3) == {"goal_state": "succeeded", "goal": 3}
    assert goal_state_line("rejected", None) == {"goal_state": "rejected"}


def test_parse_cancel_must_be_true():
    assert parse_command_line('{"cancel": true}') == {"cancel": True}
    assert isinstance(parse_command_line('{"cancel": false}'), str)
    assert isinstance(parse_command_line('{"cancel": 1}'), str)


def test_parse_initial_pose_requires_a_yaw():
    assert parse_command_line('{"initial_pose": {"x": 1, "y": 2, "yaw": 0.5}}') == {
        "initial_pose": {"x": 1.0, "y": 2.0, "yaw": 0.5}
    }
    assert isinstance(parse_command_line('{"initial_pose": {"x": 1, "y": 2, "yaw": null}}'), str)
    assert isinstance(parse_command_line('{"initial_pose": {"x": 1, "y": 2}}'), str)


def test_parse_command_line_refuses_an_integer_too_large_for_a_float():
    assert isinstance(parse_command_line('{"goal": {"x": %s, "y": 1}}' % ("9" * 400)), str)
    assert isinstance(parse_command_line('{"initial_pose": {"x": 1, "y": 1, "yaw": %s}}' % ("9" * 400)), str)


def test_parse_command_line_refuses_absurdly_deep_nesting():
    assert isinstance(parse_command_line("[" * 100000), str)
    assert isinstance(parse_command_line('{"goal": ' + "[" * 100000), str)


# ---- clamp_cmd_vel -------------------------------------------------------


def test_clamp_scales_the_vector_rather_than_each_axis():
    # (3.0, 4.0, 0.0) at max 1.0 -> magnitude 1.0, direction preserved.
    # Clamping axes independently turns a diagonal into a different heading.
    vx, vy, _ = clamp_cmd_vel(3.0, 4.0, 0.0, 1.0)
    assert round((vx**2 + vy**2) ** 0.5, 6) == 1.0
    assert round(vy / vx, 6) == round(4.0 / 3.0, 6)


def test_clamp_leaves_yaw_alone():
    # yaw is rad/s and is not part of the linear magnitude
    assert clamp_cmd_vel(3.0, 4.0, 2.5, 1.0)[2] == 2.5
    assert clamp_cmd_vel(0.0, 0.0, -2.5, 0.1)[2] == -2.5


def test_clamp_passes_through_a_vector_within_the_limit():
    assert clamp_cmd_vel(0.3, -0.4, 0.2, 0.5) == (0.3, -0.4, 0.2)


def test_clamp_a_non_finite_axis_becomes_zero():
    assert clamp_cmd_vel(float("nan"), 0.2, float("inf"), 0.5) == (0.0, 0.2, 0.0)


def test_clamp_with_no_speed_allowance_stops_the_linear_axes():
    assert clamp_cmd_vel(0.3, 0.4, 0.1, 0.0) == (0.0, 0.0, 0.1)


# ---- quaternion and pose arithmetic --------------------------------------


@pytest.mark.parametrize("yaw", [0.0, 0.5, math.pi / 2, -2.0, math.pi - 0.01])
def test_yaw_round_trips_through_a_quaternion(yaw):
    _, _, z, w = yaw_to_quaternion(yaw)
    assert quaternion_to_yaw(0.0, 0.0, z, w) == pytest.approx(yaw)


def test_yaw_quaternion_is_unit_length_about_z():
    x, y, z, w = yaw_to_quaternion(1.234)
    assert (x, y) == (0.0, 0.0)
    assert z * z + w * w == pytest.approx(1.0)


def test_pose_report_takes_the_larger_xy_variance_and_the_yaw_variance():
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.04, 0.09, 0.2
    report = pose_report(1.0, 2.0, 0.0, 0.0, 0.0, 1.0, cov, t=7.5)
    assert report == {
        "x": 1.0,
        "y": 2.0,
        "yaw": pytest.approx(0.0),
        "cov_xy": 0.09,
        "cov_yaw": 0.2,
        "t": 7.5,
    }


def test_pose_report_cov_xy_uses_the_x_variance_when_it_is_larger():
    cov = [0.0] * 36
    cov[0], cov[7] = 0.5, 0.1
    assert pose_report(0, 0, 0, 0, 0, 1, cov, t=0.0)["cov_xy"] == 0.5


# ---- the TF pose (final review C1) -----------------------------------------
#
# AMCL publishes /amcl_pose only after the robot moves update_min_d / _a, so a
# standing robot would get one pose and read "lost" 3 s later. The child also
# reports map -> base_link from TF at TF_POSE_HZ while that transform is fresh,
# with the covariance of the last /amcl_pose.


@pytest.mark.parametrize("yaw", [0.0, 0.7, math.pi / 2, -2.5, math.pi - 0.01])
def test_pose_from_transform_extracts_x_y_and_yaw(yaw):
    q = yaw_to_quaternion(yaw)
    x, y, got = pose_from_transform((1.5, -2.25, 0.3), q)
    assert (x, y) == (1.5, -2.25)
    assert got == pytest.approx(yaw)


def test_pose_from_transform_ignores_z_and_returns_floats():
    x, y, yaw = pose_from_transform((1, 2, 99), (0, 0, 0, 1))
    assert (x, y, yaw) == (1.0, 2.0, 0.0)
    assert all(type(v) is float for v in (x, y, yaw))


def test_a_transform_stamped_just_now_is_fresh():
    assert transform_is_fresh(100.0, 100.0)
    assert transform_is_fresh(99.6, 100.0)


def test_a_transform_older_than_the_limit_is_stale():
    # The robot's odom (odom_tf) or AMCL's map -> odom has stopped: the
    # transform's latest common time stops advancing.
    assert not transform_is_fresh(99.4, 100.0)
    assert not transform_is_fresh(0.0, 100.0)   # an all-static chain stamps 0


def test_a_transform_stamped_far_in_the_future_is_not_fresh():
    # Clocks that disagree are not evidence AMCL is alive.
    assert transform_is_fresh(100.4, 100.0)
    assert not transform_is_fresh(101.0, 100.0)


def test_a_non_finite_stamp_or_clock_is_not_fresh():
    assert not transform_is_fresh(math.nan, 100.0)
    assert not transform_is_fresh(100.0, math.inf)


def test_tf_pose_report_carries_the_last_amcl_covariance():
    report = tf_pose_report((1.0, 2.0, 0.0), yaw_to_quaternion(0.5), stamp_s=50.0, now_s=50.1,
                            covariance=(0.04, 0.02), t=7.0)
    assert report == {"x": 1.0, "y": 2.0, "yaw": pytest.approx(0.5),
                      "cov_xy": 0.04, "cov_yaw": 0.02, "t": 7.0}


def test_tf_pose_report_is_silent_before_amcl_has_vouched_for_any_pose():
    # map -> base_link can exist before any /amcl_pose; "localized" is AMCL's
    # word, and a pose it has never vouched for must not earn it.
    assert tf_pose_report((1.0, 2.0, 0.0), (0, 0, 0, 1), 50.0, 50.0, covariance=None, t=0.0) is None


def test_tf_pose_report_is_silent_on_a_stale_transform():
    assert tf_pose_report((1.0, 2.0, 0.0), (0, 0, 0, 1), 49.0, 50.0, covariance=(0.04, 0.02), t=0.0) is None


def test_tf_pose_report_is_silent_on_a_non_finite_transform():
    assert tf_pose_report((math.nan, 2.0, 0.0), (0, 0, 0, 1), 50.0, 50.0, (0.04, 0.02), 0.0) is None


def test_the_child_reports_the_tf_pose_on_a_timer():
    """The ROS half cannot run here; pin that main() wires a TF listener and a
    timer at TF_POSE_HZ that looks up map -> base_link, and that it still
    subscribes to /amcl_pose for the covariance."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    assert "TransformListener(" in source
    assert "create_timer(1.0 / TF_POSE_HZ" in source
    assert "lookup_transform(MAP_FRAME, BASE_FRAME" in source
    assert '"/amcl_pose"' in source
    assert nav_relay_process.TF_POSE_HZ >= 5.0
    assert nav_relay_process.BASE_FRAME == "base_link"


# ---- goal_yaw ------------------------------------------------------------


def test_goal_yaw_keeps_an_explicit_yaw():
    assert goal_yaw(1.2, 5.0, 5.0, (0.0, 0.0)) == 1.2


def test_a_null_goal_yaw_faces_the_direction_of_travel():
    assert goal_yaw(None, 0.0, 3.0, (0.0, 0.0)) == pytest.approx(math.pi / 2)
    assert goal_yaw(None, -2.0, 1.0, (-1.0, 1.0)) == pytest.approx(math.pi)
    assert goal_yaw(None, 4.0, 3.0, (1.0, 1.0)) == pytest.approx(math.atan2(2.0, 3.0))


def test_a_null_goal_yaw_with_no_pose_yet_falls_back_to_zero():
    assert goal_yaw(None, 3.0, 4.0, None) == 0.0


def test_a_null_goal_yaw_on_the_robot_itself_falls_back_to_zero():
    # atan2(0, 0) is 0 anyway, but the intent is pinned: no direction, no turn.
    assert goal_yaw(None, 1.0, 1.0, (1.0, 1.0)) == 0.0


# ---- scan freshness --------------------------------------------------------


def test_the_scan_sources_are_the_lidar_scan_and_the_robots_two():
    # The names the bridge gates on, in the order it checks them.
    assert SCAN_TOPICS == {"lidar": "/scan", "front": "/front_scan_now", "back": "/back_scan_now"}
    assert list(SCAN_TOPICS) == ["lidar", "front", "back"]


def test_scan_report_gives_each_sources_age_since_its_last_arrival():
    report = scan_report({"lidar": 99.9, "front": 99.5, "back": 98.0}, now=100.0)
    assert report == {
        "lidar": pytest.approx(0.1), "front": pytest.approx(0.5), "back": pytest.approx(2.0), "t": 100.0,
    }


def test_scan_report_says_null_for_a_source_never_heard():
    assert scan_report({"front": 99.0}, now=100.0) == {
        "lidar": None, "front": pytest.approx(1.0), "back": None, "t": 100.0,
    }
    assert scan_report({}, now=5.0) == {"lidar": None, "front": None, "back": None, "t": 5.0}


def test_scan_report_names_only_the_known_sources():
    report = scan_report({"lidar": 1.0, "front": 1.0, "back": 1.0, "rear_left": 1.0}, now=1.0)
    assert set(report) == {"lidar", "front", "back", "t"}


def test_scan_report_says_null_rather_than_a_non_finite_age():
    # A NaN age must never reach the bridge as a number it could compare.
    report = scan_report({"lidar": math.nan, "front": math.inf, "back": 1.0}, now=2.0)
    assert report["lidar"] is None and report["front"] is None
    assert report["back"] == pytest.approx(1.0)


def test_scan_report_lines_are_plain_json():
    line = json.dumps({"scans": scan_report({"lidar": 1.0}, now=1.25)})
    assert json.loads(line) == {"scans": {"lidar": 0.25, "front": None, "back": None, "t": 1.25}}


def test_the_child_reports_scan_ages_on_a_timer():
    """The ROS half cannot run here: pin that main() subscribes to every scan
    source with the sensor-data QoS, undeserialised, and reports their ages on
    a timer at SCAN_REPORT_HZ."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    main_body = source[source.index("def main() -> int:"):]
    assert "qos_profile_sensor_data" in main_body
    assert "raw=True" in main_body
    assert "for name, topic in SCAN_TOPICS.items()" in main_body
    assert "create_timer(1.0 / SCAN_REPORT_HZ" in main_body
    assert '_emit({"scans": scan_report(' in main_body
    assert nav_relay_process.SCAN_REPORT_HZ == 20.0


# ---- goal status mapping and the tracker ---------------------------------


@pytest.mark.parametrize(
    "status,state",
    [(4, "succeeded"), (5, "canceled"), (6, "aborted")],
)
def test_terminal_goal_statuses_map_to_wire_states(status, state):
    assert goal_state_for_status(status) == state


@pytest.mark.parametrize("status", [0, 1, 2, 3, 7, 99])
def test_a_non_terminal_or_unknown_status_is_aborted_not_silent(status):
    # Whatever a result callback reports, the parent must hear a terminal word.
    assert goal_state_for_status(status) == "aborted"


def test_a_superseded_goal_is_no_longer_current():
    tracker = GoalTracker()
    first = tracker.begin()
    assert tracker.is_current(first)
    second = tracker.begin()
    assert not tracker.is_current(first)
    assert tracker.is_current(second)


def test_finishing_a_goal_leaves_nothing_current():
    tracker = GoalTracker()
    token = tracker.begin()
    tracker.end(token)
    assert not tracker.is_current(token)
    assert tracker.active() is None


def test_ending_a_stale_token_does_not_end_the_current_goal():
    tracker = GoalTracker()
    old = tracker.begin()
    new = tracker.begin()
    tracker.end(old)
    assert tracker.is_current(new)
    assert tracker.active() == new


def test_cancel_before_the_goal_is_accepted_is_remembered():
    tracker = GoalTracker()
    token = tracker.begin()
    tracker.request_cancel()
    assert tracker.cancel_requested(token)
    # a goal begun afterwards starts clean
    assert not tracker.cancel_requested(tracker.begin())


# ---- a new goal line ends the previous goal (final review M2) ---------------


class _FakeHandle:
    def __init__(self):
        self.cancels = 0

    def cancel_goal_async(self):
        self.cancels += 1


def test_a_new_goal_cancels_the_previous_active_handle():
    """Otherwise a replacement Nav2 rejects, or that never reaches Nav2, leaves
    the old goal walking in Nav2 with no handle the parent can cancel."""
    tracker = GoalTracker()
    old = tracker.begin()
    handle = _FakeHandle()
    state = {"handle": handle}
    token = supersede_previous_goal(tracker, state, threading.Lock())
    assert handle.cancels == 1
    assert state["handle"] is None
    assert tracker.is_current(token) and not tracker.is_current(old)


def test_a_new_goal_with_no_previous_handle_cancels_nothing():
    tracker = GoalTracker()
    state = {"handle": None}
    token = supersede_previous_goal(tracker, state, threading.Lock())
    assert tracker.is_current(token) and state["handle"] is None


def test_a_previous_goal_still_in_flight_is_superseded_too():
    # Not yet accepted, so there is no handle to cancel: its token stops being
    # current, and on_goal_response cancels it the moment Nav2 accepts it --
    # even if the new goal then never reaches Nav2.
    tracker = GoalTracker()
    in_flight = tracker.begin()
    supersede_previous_goal(tracker, {"handle": None}, threading.Lock())
    assert not tracker.is_current(in_flight)


class _RecordingLock:
    """A lock that remembers whether it is held, so a test can ask a tracker
    call whether it ran inside the critical section."""

    def __init__(self):
        self.held = False

    def __enter__(self):
        assert not self.held, "not re-entrant"
        self.held = True
        return self

    def __exit__(self, *exc):
        self.held = False
        return False


class _LockCheckingTracker(GoalTracker):
    def __init__(self, lock):
        super().__init__()
        self.lock = lock
        self.begun_under_lock = None
        self.checked_under_lock = []

    def begin(self):
        self.begun_under_lock = self.lock.held
        return super().begin()

    def is_current(self, token):
        self.checked_under_lock.append(self.lock.held)
        return super().is_current(token)


def test_supersede_takes_the_token_and_the_handle_in_one_critical_section():
    """Final review M2 residual: begin() outside the lock let a goal accepted
    between it and the handle pop store its handle AFTER the pop -- current in
    Nav2, untracked here, unreachable by NAV_CANCEL or E-Stop's cancel."""
    lock = _RecordingLock()
    tracker = _LockCheckingTracker(lock)
    supersede_previous_goal(tracker, {"handle": None}, lock)
    assert tracker.begun_under_lock is True


def test_an_accepted_current_goal_is_claimed_under_the_lock():
    lock = _RecordingLock()
    tracker = _LockCheckingTracker(lock)
    token = tracker.begin()
    state = {"handle": None}
    handle = _FakeHandle()
    assert claim_accepted_goal(tracker, state, lock, token, handle) is True
    assert state["handle"] is handle
    assert tracker.checked_under_lock == [True]
    assert handle.cancels == 0


def test_an_accepted_goal_superseded_in_flight_is_cancelled_not_stored():
    lock = _RecordingLock()
    tracker = _LockCheckingTracker(lock)
    stale = tracker.begin()
    supersede_previous_goal(tracker, {"handle": None}, lock)
    state = {"handle": None}
    handle = _FakeHandle()
    assert claim_accepted_goal(tracker, state, lock, stale, handle) is False
    assert state["handle"] is None
    assert handle.cancels == 1


def test_the_transform_listener_is_held_for_the_life_of_main():
    """Humble's TransformListener unregisters its /tf subscriptions in __del__:
    an unnamed one stays alive only by the node's reference to its callback,
    and if that ever went, the TF pose would stop and every robot read lost."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    main_body = source[source.index("def main() -> int:"):]
    assert "tf_listener = TransformListener(" in main_body


def test_send_goal_supersedes_before_it_waits_for_the_server():
    """The ROS half cannot run here: pin that send_goal ends the previous goal
    first, so a server that is down (the goal rejected without being sent)
    cannot leave the old one running."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    body = source[source.index("    def send_goal(goal: dict)"):source.index("    def cancel_goal()")]
    assert body.index("supersede_previous_goal(") < body.index("wait_for_server(")
    assert "tracker.begin()" not in body


# ---- emit ----------------------------------------------------------------


def test_emit_writes_whole_lines_under_contention(monkeypatch):
    out = io.StringIO()
    monkeypatch.setattr(nav_relay_process.sys, "stdout", out)

    def spam(n):
        for i in range(200):
            nav_relay_process._emit({"cmd_vel": {"vx": float(n), "vy": 0.0, "wz": 0.0, "t": float(i)}})

    threads = [threading.Thread(target=spam, args=(n,)) for n in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    lines = out.getvalue().splitlines()
    assert len(lines) == 800
    assert all("cmd_vel" in json.loads(line) for line in lines)


# ---- structural guarantees ----------------------------------------------


def test_importing_the_module_does_not_import_ros_or_the_sdk():
    # A fresh interpreter: other tests in the suite install fake SDK modules.
    code = (
        "import sys, nav_relay_process; "
        "bad = [m for m in ('rclpy', 'geometry_msgs', 'nav2_msgs', 'nav_msgs', 'sensor_msgs', 'tf2_ros', "
        "'dobot_quad', 'dds_middleware_python', 'numpy', 'scan_locate') if m in sys.modules]; "
        "sys.exit(1 if bad else 0)"
    )
    here = pathlib.Path(nav_relay_process.__file__).parent
    result = subprocess.run([sys.executable, "-c", code], cwd=here, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


def test_the_child_has_no_robot_bound_publisher():
    """The publishers this file may create are /initialpose and, since
    2026-11-24, /controller_selector (a std_msgs/String naming which of Nav2's
    controllers the tree walks with -- it moves nothing itself).

    Stopping the robot is the parent's job through DriveChannel; a velocity or
    /joy publisher here would be the second control path the plan exists to avoid.
    """
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    tree = ast.parse(source)
    publishers = [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "create_publisher"
    ]
    def named(arg):
        return arg.value if isinstance(arg, ast.Constant) else arg.id
    assert {(named(p.args[0]), named(p.args[1])) for p in publishers} == {
        ("PoseWithCovarianceStamped", "/initialpose"),
        ("String", "CONTROLLER_SELECTOR_TOPIC"),
        # 2026-12-07: the tree's skip flag (tight_spot.SKIP_WAIT_TOPIC), read
        # only by its IsBatteryLow condition; it moves nothing either.
        ("BatteryState", "SKIP_WAIT_TOPIC"),
        # 2026-12-10: requests to the 3-D finder (nav_stack cloud_finder_node),
        # which only searches the survey's cloud; it moves nothing either.
        ("String", "FINDER_REQUEST_TOPIC"),
        # Multi-floor (0.0.45): which floor's cloud the cloud localiser runs
        # on (FLOOR_SELECT_TOPIC); it moves nothing either.
        ("String", "FLOOR_SELECT_TOPIC"),
    }
    assert len(publishers) == 5
    assert nav_relay_process.CONTROLLER_SELECTOR_TOPIC == "/controller_selector"
    assert nav_relay_process.SKIP_WAIT_TOPIC == "/nav_recovery/skip_wait"
    assert nav_relay_process.FINDER_REQUEST_TOPIC == "/cloud_finder/request"
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(a.name.split(".")[0] for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module.split(".")[0])
    assert not imported & {"dobot_quad", "dds_middleware_python", "cyclonedds"}
    # No robot-bound topic is even named as a string the code could publish to.
    code_strings = {
        n.value
        for n in ast.walk(tree)
        if isinstance(n, ast.Constant) and isinstance(n.value, str) and n.value.startswith(("/", "rt/"))
    }
    assert not code_strings & {"/joy", "rt/joy", "/planner/vel_cmd", "rt/planner/vel_cmd"}


# --- the scan feed (THE SCAN FEED in the module doc) ---------------------------

from nav_relay_process import SCAN_FEED_HZ, SCAN_FEED_MAX_POINTS, parse_args, scan_feed_line  # noqa: E402

IDENTITY = (0.0, 0.0, 0.0, 1.0)


def _yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _feed(ranges, translation=(0.0, 0.0, 0.0), rotation=IDENTITY, t=1_794_300_000.5,
          angle_min=0.0, angle_increment=math.pi / 2, range_min=0.1, range_max=30.0, **kwargs):
    return scan_feed_line(ranges, angle_min, angle_increment, range_min, range_max,
                          translation, rotation, t, **kwargs)


def test_a_known_transform_puts_a_known_range_on_the_right_map_point():
    """The lidar at (2, 1) facing +y (yaw 90 deg): a 3 m return straight
    ahead (bin 0) is 3 m up the map's y axis from it, and one 1 m to its left
    (bin 1, +90 deg) is 1 m along the map's -x."""
    line = _feed([3.0, 1.0], translation=(2.0, 1.0, 0.4), rotation=_yaw_q(math.pi / 2))
    body = line["scan"]
    assert body["points"] == [[2.0, 4.0], [1.0, 1.0]]
    assert body["pose"] == [2.0, 1.0, round(math.pi / 2, 4)]
    assert body["t"] == 1_794_300_000.5
    json.dumps(line)  # one stdout line, as written


def test_the_full_rotation_is_applied_not_just_its_yaw():
    """A frame rolled 180 deg about x mirrors y: what the scan calls left is
    the map's right. Taking only the yaw would put it on the wrong side."""
    rolled = (1.0, 0.0, 0.0, 0.0)
    body = _feed([2.0, 2.0], rotation=rolled)["scan"]
    assert body["points"] == [[2.0, 0.0], [0.0, -2.0]]


def test_points_are_rounded_to_the_centimetre():
    body = _feed([1.23456], angle_increment=0.0, translation=(0.004, -0.006, 0.0))["scan"]
    assert body["points"] == [[1.24, -0.01]]


@pytest.mark.parametrize("bad", [float("inf"), float("-inf"), float("nan"), 0.05, 31.0])
def test_ranges_that_are_not_finite_or_out_of_range_are_dropped(bad):
    # cloud_to_scan writes inf for an empty bin; range_min/max bound the rest.
    body = _feed([1.0, bad, 2.0, bad], angle_increment=0.1)["scan"]
    assert len(body["points"]) == 2
    assert all(math.isfinite(v) for point in body["points"] for v in point)


def test_a_scan_with_no_valid_range_still_says_where_the_lidar_is():
    body = _feed([float("inf")] * 4, translation=(1.0, 2.0, 0.0))["scan"]
    assert body["points"] == [] and body["pose"][:2] == [1.0, 2.0]


@pytest.mark.parametrize("bins", [181, 360, 720, 1440, 1000])
def test_the_point_count_is_capped_by_keeping_every_kth_valid_bin(bins):
    ranges = [5.0] * bins
    body = _feed(ranges, angle_min=-math.pi, angle_increment=2 * math.pi / bins)["scan"]
    assert 0 < len(body["points"]) <= SCAN_FEED_MAX_POINTS
    # Evenly thinned: the kept points still go all the way round the room.
    angles = sorted(math.atan2(y, x) for x, y in body["points"])
    assert angles[0] < -3.0 and angles[-1] > 2.9


def test_thinning_counts_valid_bins_only():
    """Every other bin empty: 360 valid of 720 thin to every 2nd valid one,
    never to every 4th bin of the raw scan."""
    ranges = [4.0 if i % 2 == 0 else float("inf") for i in range(720)]
    body = _feed(ranges, angle_increment=2 * math.pi / 720)["scan"]
    assert len(body["points"]) == 180


def test_a_scan_under_the_cap_is_sent_whole():
    body = _feed([2.0] * 100, angle_increment=0.01)["scan"]
    assert len(body["points"]) == 100


def test_the_feeds_cap_fits_the_wire_schemas():
    from shared.schemas.scan import MAX_SCAN_POINTS
    assert SCAN_FEED_MAX_POINTS <= MAX_SCAN_POINTS


@pytest.mark.parametrize("translation,rotation,t", [
    ((float("nan"), 0.0, 0.0), IDENTITY, 1.0),
    ((0.0, float("inf"), 0.0), IDENTITY, 1.0),
    ((0.0, 0.0, 0.0), (0.0, 0.0, float("nan"), 1.0), 1.0),
    ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 1.0),
    ((0.0, 0.0, 0.0), IDENTITY, float("nan")),
])
def test_a_transform_or_stamp_that_is_not_finite_sends_nothing(translation, rotation, t):
    assert _feed([1.0], translation=translation, rotation=rotation, t=t) is None


def test_an_unnormalised_rotation_is_normalised():
    body = _feed([3.0], rotation=tuple(2.0 * v for v in _yaw_q(math.pi)))["scan"]
    assert body["points"] == [[-3.0, 0.0]]


def test_the_scan_feed_rate_comes_from_the_command_line():
    assert parse_args(["--max-speed", "0.5"]) == (0, 0.5, SCAN_FEED_HZ, True, True)
    assert parse_args(["--domain", "3", "--max-speed", "0.4", "--scan-hz", "1.5"]) == (3, 0.4, 1.5, True, True)


def test_idle_relocalising_is_turned_off_only_by_its_flag():
    assert parse_args(["--max-speed", "0.5", "--no-idle-relocalise"])[3] is False
    assert parse_args(["--max-speed", "0.5", "--scan-hz", "0"])[3] is True


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf"])
def test_a_scan_rate_that_is_not_a_positive_number_turns_the_feed_off(value):
    assert parse_args(["--max-speed", "0.5", "--scan-hz", value])[2] == 0.0


def test_the_scan_feed_runs_in_its_own_callback_group():
    """Everything else is in the node's default, mutually exclusive group, so
    a feed tick there would hold up /cmd_vel. Pinned in the source, since the
    ROS half cannot run here."""
    source = pathlib.Path(nav_relay_process.__file__).read_text()
    timer = source[source.index("node.create_timer(1.0 / scan_hz"):]
    assert "callback_group=MutuallyExclusiveCallbackGroup()" in timer[:timer.index(")\n") + 60]


def test_scan_arrivals_and_their_age_report_run_outside_the_default_group():
    """2026-11-24: queued behind /cmd_vel, the TF ticks and goal handling in
    the default group, a /back_scan_now arrival was timestamped late, and a
    forward walk stopped `scan_stale: back`. Each source's subscription and
    the report timer get a group of their own (a fresh one per source: the
    call sits inside the loop). Pinned in the source, since the ROS half
    cannot run here."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    loop = source[source.index("for name, topic in SCAN_TOPICS.items():"):]
    subscribe = loop[:loop.index("node.create_timer(1.0 / SCAN_REPORT_HZ")]
    assert "on_scan_from(name)" in subscribe
    assert "callback_group=MutuallyExclusiveCallbackGroup()" in subscribe
    report = loop[loop.index("node.create_timer(1.0 / SCAN_REPORT_HZ"):]
    report = report[:report.index(")\n") + 1]
    assert "on_scan_tick" in report
    assert "callback_group=MutuallyExclusiveCallbackGroup()" in report


def test_a_scan_arrival_is_timestamped_before_anything_else():
    """The arrival time is the callback's first statement, taken before the
    shared state lock, so waiting for the lock never ages a scan."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    body = source[source.index("def on_scan(raw) -> None:"):]
    assert body.split("\n")[1].strip() == "arrived = time.monotonic()"


# --- the measured speed (THE MEASURED SPEED in the module doc) ---------------------

from nav_relay_process import ODOM_REPORT_HZ, OdomAverager  # noqa: E402


def test_the_first_twist_is_reported_at_once():
    avg = OdomAverager()
    assert avg.add(0.3, 0.0, 0.1, now=10.0) == {
        "odom": {"vx": 0.3, "vy": 0.0, "wz": 0.1, "n": 1, "t": 10.0}}


def test_twists_between_reports_are_averaged_into_the_next():
    avg = OdomAverager(hz=20.0)
    avg.add(0.0, 0.0, 0.0, now=0.0)
    assert avg.add(0.2, 0.0, 0.1, now=0.02) is None  # sooner than 1/20 s
    line = avg.add(0.4, 0.02, 0.3, now=0.05)
    assert line["odom"]["n"] == 2
    assert (line["odom"]["vx"], line["odom"]["vy"], line["odom"]["wz"]) == pytest.approx((0.3, 0.01, 0.2))


def test_reports_come_at_the_report_rate_from_a_44_hz_topic():
    avg = OdomAverager()
    lines = [avg.add(0.1, 0.0, 0.0, now=i / 44.0) for i in range(440)]
    sent = [line for line in lines if line is not None]
    # 10 s of /odom: about ODOM_REPORT_HZ reports a second, each two samples.
    assert len(sent) == pytest.approx(10 * ODOM_REPORT_HZ, abs=12)
    assert sum(line["odom"]["n"] for line in sent) <= 440


@pytest.mark.parametrize("bad", [(float("nan"), 0.0, 0.0), (0.0, float("inf"), 0.0), (0.0, 0.0, float("-inf"))])
def test_a_non_finite_twist_is_dropped_not_averaged(bad):
    avg = OdomAverager(hz=20.0)
    avg.add(0.0, 0.0, 0.0, now=0.0)
    assert avg.add(*bad, now=0.1) is None
    line = avg.add(0.2, 0.0, 0.1, now=0.11)
    assert line["odom"]["n"] == 1 and line["odom"]["vx"] == 0.2
    assert all(math.isfinite(line["odom"][k]) for k in ("vx", "vy", "wz"))


def test_the_child_subscribes_to_odom_and_still_publishes_nothing_new():
    """The measured speed is a subscription: the one publisher is still
    /initialpose (test_the_child_has_no_robot_bound_publisher pins that)."""
    source = pathlib.Path(nav_relay_process.__file__).read_text(encoding="utf-8")
    assert nav_relay_process.ODOM_TOPIC == "/odom"
    assert "create_subscription(Odometry, ODOM_TOPIC, on_odom" in source
