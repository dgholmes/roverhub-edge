"""Nav2's velocity limits must respect the robot's joystick floors and ceilings.

Nav2 does not drive the robot. Its /cmd_vel is turned into /joy stick values by
`robot_bridge/joy_mapping.stick_for`, and that function JUMPS any smaller
non-zero request up to the first point on the curve: a controller asking for
0.02 m/s silently gets 0.07, and one asking for 0.05 rad/s gets 0.18. So a Nav2
limit below a floor is not a slow setting, it is a wrong one, and the fastest
the robot can ever go is the top of its curve.

These tests read nav2_quad.yaml and the curves themselves, so re-measuring a
curve (Task 3) or editing a limit fails here rather than on the floor.

joy_mapping has no imports (no rclpy, no SDK), so it is loaded by path; the
first test fails if that ever stops being true.
"""
import importlib.util
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
JOY_MAPPING = NAV_STACK.parent / "robot_bridge" / "joy_mapping.py"
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"


def _load_joy_mapping():
    spec = importlib.util.spec_from_file_location("joy_mapping_under_test", JOY_MAPPING)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


joy = _load_joy_mapping()
FORWARD_FLOOR = joy.FORWARD_CURVE[0][1]
FORWARD_TOP = joy.FORWARD_CURVE[-1][1]
TURN_FLOOR = joy.TURN_CURVE[0][1]
TURN_TOP = joy.TURN_CURVE[-1][1]


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def rpp(params):
    return params["controller_server"]["ros__parameters"]["FollowPath"]


def test_joy_mapping_is_importable_without_ros_or_the_sdk():
    # If joy_mapping ever grows an import, loading it by path stops being a safe
    # way to read it. Fail here with the reason rather than inside rclpy.
    source = JOY_MAPPING.read_text(encoding="utf-8")
    imports = [ln for ln in source.splitlines() if ln.startswith(("import ", "from "))]
    assert imports == [], imports


def test_the_curves_have_the_shape_these_tests_assume():
    assert FORWARD_FLOOR > 0 and TURN_FLOOR > 0
    assert FORWARD_TOP > FORWARD_FLOOR and TURN_TOP > TURN_FLOOR


def test_rpp_approach_speed_is_at_or_above_the_forward_floor(params):
    # The 0.2 m/s terminal approach cap exists because stopping takes ~740 ms.
    # Below the floor it would be a lie: stick_for would run the robot at 0.07.
    assert rpp(params)["min_approach_linear_velocity"] >= FORWARD_FLOOR


def test_rpp_regulated_slowdown_never_asks_below_the_forward_floor(params):
    # Curvature and cost regulation scale speed down to this value and no
    # further; it is the lowest forward speed RPP requests while moving.
    assert rpp(params)["regulated_linear_scaling_min_speed"] >= FORWARD_FLOOR


def test_rpp_rotate_in_place_speed_is_at_or_above_the_turn_floor(params):
    p = rpp(params)
    if not p.get("use_rotate_to_heading", False):
        pytest.skip("rotate-to-heading is off")
    assert p["rotate_to_heading_angular_vel"] >= TURN_FLOOR


def test_rpp_cruise_speed_does_not_exceed_the_end_of_the_forward_curve(params):
    assert rpp(params)["desired_linear_vel"] <= FORWARD_TOP


def test_rpp_approach_speed_does_not_exceed_cruise(params):
    p = rpp(params)
    assert p["min_approach_linear_velocity"] <= p["desired_linear_vel"]


def test_velocity_smoother_ceilings_are_within_the_curves(params):
    top = params["velocity_smoother"]["ros__parameters"]["max_velocity"]
    assert top[0] <= FORWARD_TOP        # linear x
    assert top[2] <= TURN_TOP           # angular z


def test_velocity_smoother_allows_no_strafe(params):
    # Strafe has its own curve and floor (0.7 stick) that no Nav2 motion model
    # accounts for; a non-zero vy would arrive as a lurch sideways.
    sm = params["velocity_smoother"]["ros__parameters"]
    assert sm["max_velocity"][1] == 0.0 and sm["min_velocity"][1] == 0.0


def test_recovery_spin_speeds_are_within_the_turn_curve(params):
    b = params["behavior_server"]["ros__parameters"]
    assert b["min_rotational_vel"] >= TURN_FLOOR
    assert b["max_rotational_vel"] <= TURN_TOP


def test_amcl_is_seeded_by_the_operator_not_by_the_config(params):
    # NavGoalLayer's set-initial-pose mode places the robot. A configured pose
    # would silently put it wherever it was last time.
    assert params["amcl"]["ros__parameters"]["set_initial_pose"] is False


def test_amcl_uses_the_likelihood_field_model(params):
    # The beam model needs a ray-cast map and fails on a one-pass survey's
    # unknown space; the likelihood field only asks "is this endpoint near a
    # wall", which is what the structure map can answer.
    assert params["amcl"]["ros__parameters"]["laser_model_type"] == "likelihood_field"


def test_amcl_motion_noise_is_the_measured_one_not_nav2s_default(params):
    # Nav2's 0.2s lost the robot at every on-the-spot turn; replaying the
    # recorded drive, these held it to 0.11 m / 1.1 deg (2026-11-11). Back at
    # 0.2 the filter smears every turn into a ring again.
    amcl = params["amcl"]["ros__parameters"]
    assert (amcl["alpha1"], amcl["alpha2"], amcl["alpha3"], amcl["alpha4"]) == (0.005, 0.005, 0.02, 0.005)


def test_recovery_behaviours_check_an_odom_pose_against_the_odom_costmap(params):
    # Humble's behaviours (nav2_behaviors 1.1.x) have no local_frame: they read
    # the robot's pose in `global_frame` and check it against the LOCAL costmap
    # (local_costmap/costmap_raw). With global_frame: map every Spin failed
    # "Pose Goes Off Grid" (2026-11-11). Both must name the local costmap's frame.
    b = params["behavior_server"]["ros__parameters"]
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"]
    assert local == "odom"
    assert b["global_frame"] == local
    assert b["local_frame"] == local


# -- smoothing what reaches the robot (2026-11-23) ------------------------------
# MPPI samples its command afresh every 50 ms, so its yaw rate and speed jitter
# tick to tick; the robot answers with ~0.3 s of lag and a dead zone, and the
# Pictlab walks weaved (30-51 deg of heading change per metre even after the
# bridge's walking dead band) with the speed hunting. The velocity smoother
# sits BEFORE the collision monitor, so how fast it lets the command change
# limits the jitter without delaying any slowdown or stop the monitor makes.

def test_the_turn_rate_cannot_flip_within_a_few_strides(params):
    sm = params["velocity_smoother"]["ros__parameters"]
    # A full swing from +0.18 to -0.18 rad/s (the turn floor, either way)
    # takes at least ~0.4 s: longer than the robot's response lag.
    assert sm["max_accel"][2] <= 1.0 and -sm["max_decel"][2] <= 1.0
    assert 2 * TURN_FLOOR / sm["max_accel"][2] >= 0.36
    # but a turn in place still reaches 0.5 rad/s within a second.
    assert sm["max_accel"][2] >= 0.5


def test_speeding_up_is_gentle_but_slowing_down_is_not(params):
    sm = params["velocity_smoother"]["ros__parameters"]
    assert sm["max_accel"][0] <= 0.5
    # Slowing stays at least as quick as speeding up was before: the
    # controller's own stops are not delayed (the monitor's never pass here).
    assert -sm["max_decel"][0] >= 1.0
