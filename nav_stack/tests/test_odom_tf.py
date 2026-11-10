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

The pose arithmetic is pure Python (no rclpy), so it is checked here off-robot.
"""
import math
import sys
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"
ODOM_TF = NAV_STACK / "nav_stack" / "odom_tf.py"

sys.path.insert(0, str(NAV_STACK))

from nav_stack.odom_tf import (  # noqa: E402
    DEFAULTS,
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
