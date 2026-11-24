"""controller_server's parameter files, layered the way ROS layers them.

On 2026-11-23 the Pictlab run showed controller_server running Regulated Pure
Pursuit although the launch logged "controller MPPI", and its local costmap
without low_obstacle_layer although the obstacle cloud was on. The node loaded
[nav2_quad.yaml, obstacle overlay, MPPI overlay, reverse_params], and with
reverse off reverse_params was nav2_quad.yaml AGAIN: loaded last, it put back
every value the two overlays had changed. An "off" switch must repeat the file
before it (idempotent), never the base file.

These tests merge the real YAML files in launch order -- later files win key
by key, a list replaces a list whole -- and check what the node ends up with,
for every combination of the three switches.
"""
import itertools
from pathlib import Path

import pytest
import yaml

from nav_stack.launch_checks import controller_server_overlays

NAV_STACK = Path(__file__).resolve().parents[1]
BASE = str(NAV_STACK / "config" / "nav2_quad.yaml")
OBSTACLE = str(NAV_STACK / "config" / "obstacle_cloud.yaml")
MPPI = str(NAV_STACK / "config" / "controller_mppi.yaml")
REVERSE = str(NAV_STACK / "config" / "reverse.yaml")
STRAFE = str(NAV_STACK / "config" / "strafe.yaml")


def _merge(a, b):
    if isinstance(a, dict) and isinstance(b, dict):
        out = dict(a)
        for k, v in b.items():
            out[k] = _merge(a[k], v) if k in a else v
        return out
    return b


def _layered(files):
    tree = {}
    for f in files:
        tree = _merge(tree, yaml.safe_load(Path(f).read_text(encoding="utf-8")) or {})
    return tree


def _controller_server_files(obstacle_on, ctrl, reverse_on, strafe_on=False):
    obstacle = OBSTACLE if obstacle_on else BASE
    controller, strafe, last = controller_server_overlays(obstacle, ctrl, MPPI, reverse_on, REVERSE,
                                                          strafe_on, STRAFE)
    return [BASE, obstacle, controller, strafe, last]


# strafe:=true is refused without MPPI and without the obstacle cloud
# (launch_checks.strafe_problem), so only those combinations are layered.
SWITCHES = [(o, c, r, s) for o, c, r, s in itertools.product([True, False], ["mppi", "rpp"],
                                                             [True, False], [True, False])
            if not s or (c == "mppi" and o)]


@pytest.mark.parametrize("obstacle_on,ctrl,reverse_on,strafe_on", SWITCHES)
def test_every_switch_reaches_controller_server(obstacle_on, ctrl, reverse_on, strafe_on):
    tree = _layered(_controller_server_files(obstacle_on, ctrl, reverse_on, strafe_on))
    plugin = tree["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]
    expect = "nav2_mppi_controller::MPPIController" if ctrl == "mppi" else \
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    assert plugin == expect
    layers = tree["local_costmap"]["local_costmap"]["ros__parameters"]["plugins"]
    assert ("low_obstacle_layer" in layers) is obstacle_on
    if reverse_on:
        rev = yaml.safe_load(Path(REVERSE).read_text(encoding="utf-8"))
        for key, value in rev.get("controller_server", {}).get("ros__parameters", {}).get("FollowPath", {}).items():
            assert tree["controller_server"]["ros__parameters"]["FollowPath"][key] == value
    follow = tree["controller_server"]["ros__parameters"]["FollowPath"]
    if ctrl == "mppi":
        # Strafe on is Omni; off, nothing after the MPPI overlay may undo its
        # DiffDrive -- and with both on, reverse.yaml last must not undo Omni.
        assert follow["motion_model"] == ("Omni" if strafe_on else "DiffDrive")
        assert follow["vy_max"] == (0.25 if strafe_on else 0.0)
        assert follow["vx_min"] == (-0.12 if reverse_on else 0.0)


def test_the_pictlab_case_mppi_with_the_obstacle_cloud_and_no_reverse():
    files = _controller_server_files(True, "mppi", False)
    assert BASE not in files[2:], "an off switch must never reload the base file"
    tree = _layered(files)
    assert tree["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] == \
        "nav2_mppi_controller::MPPIController"


def test_the_launch_uses_the_helper_for_controller_server():
    source = (NAV_STACK / "launch" / "nav.launch.py").read_text(encoding="utf-8")
    assert "controller_server_overlays(" in source
    flat = " ".join(source.split())
    assert ("parameters=[params, obstacle_params, controller_params, "
            "controller_strafe_params, controller_last_params]") in flat
