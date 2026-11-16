"""odom_tf must give Nav2 a planar pose it can use, and an /odom it can read.

Two defects these pin (2026-11-10, before the first supervised walk):

  * Nav2 measured the robot's speed as zero, always. controller_server had no
    odom_topic and listened on /odom, which nobody published; bt_navigator and
    velocity_smoother named /foot_odom/data but read it RELIABLE against the
    robot's BEST_EFFORT writer, which never matches. odom_tf now republishes a
    reliable, host-stamped /odom and every Nav2 server reads that.
  * TF carried the foot odometry's height, roll and pitch. A drifting height
    moves base_link up or down against the costmaps' height band and silently
    drops obstacle observations out of it. TF now carries x, y and yaw only.

And one correction (2026-11-16): the foot odometry under-counts distance by
~9-10 % against FAST-LIO2 (1.104 and 1.091 on the 2026-11-09 survey bags)
while its turns are right, so odom_tf scales every translation step and the
linear twist by distance_scale (nav.launch.py odom_distance_scale, 1.10), never
the heading, and 1.0 is the old behaviour exactly.

The pose arithmetic is pure Python (no rclpy), so it is checked here off-robot.
"""
import ast
import math
import random
import re
import sys
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"
ODOM_TF = NAV_STACK / "nav_stack" / "odom_tf.py"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SCRIPTS = NAV_STACK.parent / "scripts"

sys.path.insert(0, str(NAV_STACK))

from nav_stack.odom_tf import (  # noqa: E402
    DEFAULTS,
    DISTANCE_SCALE_MAX,
    DISTANCE_SCALE_MIN,
    ScaledOdometry,
    distance_scale_problem,
    outputs_for,
    planar_pose,
    planar_twist,
    yaw_quaternion,
)

ROBOT_ODOM = "/foot_odom/data"

# Every Nav2 Humble server in this stack that declares an `odom_topic`
# parameter. smoother_server, planner_server, behavior_server, waypoint_follower
# and collision_monitor take none.
NAV2_ODOM_READERS = ("controller_server", "bt_navigator", "velocity_smoother")


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def quat_from_rpy(roll, pitch, yaw):
    """ZYX (yaw, then pitch, then roll) -- the ROS convention."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        sr * cp * cy - cr * sp * sy,   # x
        cr * sp * cy + sr * cp * sy,   # y
        cr * cp * sy - sr * sp * cy,   # z
        cr * cp * cy + sr * sp * sy,   # w
    )


def _walk(tree, path=()):
    if isinstance(tree, dict):
        for k, v in tree.items():
            yield from _walk(v, path + (k,))
    elif isinstance(tree, list):
        for i, v in enumerate(tree):
            yield from _walk(v, path + (i,))
    else:
        yield path, tree


# ---- the pose: x, y and heading only ----------------------------------------

def test_a_pitched_and_rolled_pose_keeps_its_heading_and_loses_the_tilt():
    yaw = 0.7
    x, y, out_yaw = planar_pose(1.0, -2.0, *quat_from_rpy(0.12, -0.09, yaw))
    assert (x, y) == (1.0, -2.0)
    assert out_yaw == pytest.approx(yaw, abs=1e-9)
    qx, qy, qz, qw = yaw_quaternion(out_yaw)
    # Roll and pitch are gone: a yaw-only quaternion has no x or y part.
    assert qx == 0.0 and qy == 0.0
    assert qz == pytest.approx(math.sin(yaw / 2)) and qw == pytest.approx(math.cos(yaw / 2))


@pytest.mark.parametrize("yaw", [0.0, 1.0, -1.0, 3.0, -3.0, math.pi / 2])
def test_heading_survives_the_round_trip_through_the_yaw_quaternion(yaw):
    _, _, out = planar_pose(0.0, 0.0, *yaw_quaternion(yaw))
    assert out == pytest.approx(yaw, abs=1e-9)


def test_a_non_unit_quaternion_gives_the_same_heading():
    # The heading formula is not scale-invariant; a robot that publishes an
    # un-normalised quaternion must not get a skewed heading.
    q = quat_from_rpy(0.05, 0.1, 2.2)
    _, _, out = planar_pose(0.0, 0.0, *(3.0 * c for c in q))
    assert out == pytest.approx(2.2, abs=1e-9)


def test_planar_pose_has_no_height_to_carry():
    # The signature takes no z at all: there is nothing to copy into TF.
    assert len(planar_pose(1.0, 2.0, 0.0, 0.0, 0.0, 1.0)) == 3


@pytest.mark.parametrize("bad", [
    (math.nan, 0.0, 0.0, 0.0, 0.0, 1.0),
    (0.0, math.inf, 0.0, 0.0, 0.0, 1.0),
    (0.0, 0.0, 0.0, 0.0, math.nan, 1.0),
    (0.0, 0.0, 0.0, 0.0, 0.0, -math.inf),
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),       # the zero quaternion is no rotation at all
])
def test_a_pose_that_is_not_a_pose_is_refused(bad):
    assert planar_pose(*bad) is None


def test_twist_keeps_forward_sideways_and_yaw_rate_only():
    assert planar_twist(0.4, 0.01, -0.3) == (0.4, 0.01, -0.3)


@pytest.mark.parametrize("bad", [(math.nan, 0.0, 0.0), (0.0, math.inf, 0.0), (0.0, 0.0, -math.inf)])
def test_a_non_finite_twist_is_refused(bad):
    # RPP scales its lookahead by the measured speed; a NaN there is a NaN
    # lookahead, not a slow one.
    assert planar_twist(*bad) is None


# ---- what goes out for each sample ------------------------------------------
# The TF depends on the pose ONLY. Before /odom existed this node never read the
# twist and the TF worked on the robot; nobody has looked at what the robot puts
# in the twist. If it is NaN, a TF tied to it would stop, localisation would
# read as lost, and nothing would walk -- over a field the TF never needed.

GOOD_POSE = (1.0, 2.0, 0.3)
GOOD_TWIST = (0.2, 0.0, 0.1)


def test_a_good_pose_and_twist_publish_both():
    assert outputs_for(GOOD_POSE, GOOD_TWIST) == (True, True)


def test_a_bad_twist_still_publishes_the_transform_but_not_odom():
    send_tf, send_odom = outputs_for(GOOD_POSE, None)
    assert send_tf is True
    assert send_odom is False


@pytest.mark.parametrize("twist", [GOOD_TWIST, None])
def test_a_bad_pose_publishes_nothing(twist):
    assert outputs_for(None, twist) == (False, False)


def test_a_real_nan_twist_takes_the_odom_only_path():
    pose = planar_pose(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    assert outputs_for(pose, planar_twist(math.nan, 0.0, 0.0)) == (True, False)


# ---- /odom: one reliable, host-stamped odometry for every Nav2 server -------

def test_odom_tf_reads_the_robot_and_writes_odom_by_default():
    assert DEFAULTS["odom_in_topic"] == ROBOT_ODOM
    assert DEFAULTS["odom_out_topic"] == "/odom"


def test_odom_tf_publishes_odom_reliably():
    # A RELIABLE writer matches both RELIABLE and BEST_EFFORT readers; Nav2's
    # odometry subscribers are RELIABLE. This reads the declared QoS off the
    # source, since rclpy is not importable here.
    source = ODOM_TF.read_text(encoding="utf-8")
    assert "ReliabilityPolicy.RELIABLE" in source
    assert "ReliabilityPolicy.BEST_EFFORT" in source   # the robot-side reader


def test_the_yaml_pins_odom_tf_in_and_out(params):
    p = params["odom_tf"]["ros__parameters"]
    assert p["odom_in_topic"] == ROBOT_ODOM
    assert p["odom_out_topic"] == "/odom"


@pytest.mark.parametrize("server", NAV2_ODOM_READERS)
def test_every_nav2_odometry_reader_names_odom(params, server):
    assert params[server]["ros__parameters"]["odom_topic"] == params["odom_tf"]["ros__parameters"]["odom_out_topic"]


def test_no_server_other_than_odom_tf_names_an_odom_topic_but_odom(params):
    for path, value in _walk(params):
        if path and path[-1] == "odom_topic":
            assert value == "/odom", path


def test_the_robots_odometry_is_read_only_by_odom_tf(params):
    # Anything else reading /foot_odom/data reads it RELIABLE (no match, zero
    # speed forever) and on the robot's clock (not this host's).
    hits = [path for path, value in _walk(params) if value == ROBOT_ODOM]
    assert hits == [("odom_tf", "ros__parameters", "odom_in_topic")]


# ---- the distance scale -------------------------------------------------------

def _walk_path(n=400, seed=3):
    """A planar path: forward steps in the body frame with turns, as foot
    odometry reports it (pose after each step)."""
    rng = random.Random(seed)
    x, y, yaw = 3.0, -1.5, 0.4          # not at the origin: odometry rarely is
    out = [(x, y, yaw)]
    for _ in range(n):
        yaw += rng.uniform(-0.2, 0.2)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        d, side = rng.uniform(0.0, 0.03), rng.uniform(-0.005, 0.005)
        x += d * math.cos(yaw) - side * math.sin(yaw)
        y += d * math.sin(yaw) + side * math.cos(yaw)
        out.append((x, y, yaw))
    return out


def test_the_node_alone_changes_nothing_and_the_launch_passes_the_measured_scale():
    assert DEFAULTS["distance_scale"] == 1.0
    assert _launch_default("odom_distance_scale") == "1.10"


def test_scale_one_is_the_old_behaviour_exactly():
    s = ScaledOdometry(1.0)
    for pose in _walk_path():
        assert s.pose(*pose) == pose          # bit for bit
    assert s.twist(0.3127, -0.011, 0.42) == (0.3127, -0.011, 0.42)


def test_the_first_pose_goes_out_unchanged():
    s = ScaledOdometry(1.10)
    assert s.pose(3.0, -1.5, 0.4) == (3.0, -1.5, 0.4)


def test_every_step_is_the_raw_step_scaled_and_heading_is_untouched():
    path = _walk_path()
    s = ScaledOdometry(1.10)
    out = [s.pose(*p) for p in path]
    for (a, b), (oa, ob) in zip(zip(path, path[1:], strict=False),
                                zip(out, out[1:], strict=False), strict=True):
        assert ob[0] - oa[0] == pytest.approx(1.10 * (b[0] - a[0]), abs=1e-12)
        assert ob[1] - oa[1] == pytest.approx(1.10 * (b[1] - a[1]), abs=1e-12)
        assert ob[2] == b[2]                  # heading: passed through, not computed


def test_it_is_the_sum_of_scaled_steps_whatever_samples_were_skipped():
    """Integrating scaled odom-frame steps sample by sample gives the same pose
    as the node, which may see only every fourth sample (decimation) or lose
    some (refused poses)."""
    path = _walk_path()
    x, y = path[0][0], path[0][1]
    for a, b in zip(path, path[1:], strict=False):
        x += 1.10 * (b[0] - a[0])
        y += 1.10 * (b[1] - a[1])
    s = ScaledOdometry(1.10)
    s.pose(*path[0])
    for p in path[1::4]:
        s.pose(*p)
    assert s.pose(*path[-1])[:2] == pytest.approx((x, y), abs=1e-9)


def test_a_straight_walk_is_ten_percent_longer_and_a_turn_on_the_spot_is_not_changed():
    s = ScaledOdometry(1.10)
    s.pose(1.0, 1.0, 0.5)
    x, y, yaw = s.pose(1.0 + 3.0 * math.cos(0.5), 1.0 + 3.0 * math.sin(0.5), 0.5)
    assert math.hypot(x - 1.0, y - 1.0) == pytest.approx(3.3)
    x2, y2, yaw2 = s.pose(1.0 + 3.0 * math.cos(0.5), 1.0 + 3.0 * math.sin(0.5), 2.0)
    assert (x2, y2) == (x, y) and yaw2 == 2.0


def test_the_twist_scales_linear_speed_only():
    assert ScaledOdometry(1.10).twist(0.3, -0.02, 0.5) == pytest.approx((0.33, -0.022, 0.5))
    assert ScaledOdometry(1.10).twist(0.3, -0.02, 0.5)[2] == 0.5


@pytest.mark.parametrize("ok", [0.8, 1.0, 1.10, "1.10", 1.25])
def test_a_scale_in_range_is_accepted(ok):
    assert distance_scale_problem(ok) is None
    ScaledOdometry(float(ok))


@pytest.mark.parametrize("bad", [0.79, 1.26, 110, 0.0, -1.1, math.nan, math.inf, "1,10", None])
def test_a_scale_out_of_range_is_refused_never_clamped(bad):
    assert distance_scale_problem(bad)
    with pytest.raises((ValueError, TypeError)):
        ScaledOdometry(bad)


# ---- where the scale comes from -----------------------------------------------

def _launch_tree():
    return ast.parse(LAUNCH.read_text(encoding="utf-8"))


def _launch_default(name):
    for call in ast.walk(_launch_tree()):
        if (isinstance(call, ast.Call) and getattr(call.func, "id", None) == "DeclareLaunchArgument"
                and ast.literal_eval(call.args[0]) == name):
            return ast.literal_eval(next(k.value for k in call.keywords if k.arg == "default_value"))
    raise AssertionError(name)


def test_the_launch_default_is_in_range_and_the_one_measured():
    assert distance_scale_problem(_launch_default("odom_distance_scale")) is None
    # the fit: x1.104 and x1.091 (2026-11-13)
    assert 1.09 <= float(_launch_default("odom_distance_scale")) <= 1.105


def test_odom_tf_gets_its_scale_from_the_launch_argument():
    (node,) = [c for c in ast.walk(_launch_tree())
               if isinstance(c, ast.Call) and getattr(c.func, "id", None) == "Node"
               and any(k.arg == "executable" and isinstance(k.value, ast.Constant)
                       and k.value.value == "odom_tf" for k in c.keywords)]
    params = next(k.value for k in node.keywords if k.arg == "parameters")
    (d,) = [e for e in params.elts if isinstance(e, ast.Dict)]
    assert [ast.literal_eval(k) for k in d.keys] == ["distance_scale"]
    configs = {ast.literal_eval(c.args[0]) for c in ast.walk(d.values[0])
               if isinstance(c, ast.Call) and getattr(c.func, "id", None) == "LaunchConfiguration"}
    assert configs == {"odom_distance_scale"}


def test_the_yaml_does_not_set_the_scale_a_second_time(params):
    assert "distance_scale" not in params["odom_tf"]["ros__parameters"]


@pytest.mark.parametrize("script", ["nav_service.sh", "nav_up.sh"])
def test_the_device_scripts_check_the_same_range(script):
    text = (SCRIPTS / script).read_text(encoding="utf-8")
    lo = re.search(r"^ODOM_SCALE_MIN=([0-9.]+)$", text, re.M)
    hi = re.search(r"^ODOM_SCALE_MAX=([0-9.]+)$", text, re.M)
    assert lo and hi, script
    assert (float(lo.group(1)), float(hi.group(1))) == (DISTANCE_SCALE_MIN, DISTANCE_SCALE_MAX)
