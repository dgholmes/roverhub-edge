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


def _controller_server_files(obstacle_on, ctrl, reverse_on):
    obstacle = OBSTACLE if obstacle_on else BASE
    controller, last = controller_server_overlays(obstacle, ctrl, MPPI, reverse_on, REVERSE)
    return [BASE, obstacle, controller, last]


@pytest.mark.parametrize("obstacle_on,ctrl,reverse_on",
                         list(itertools.product([True, False], ["mppi", "rpp"], [True, False])))
def test_every_switch_reaches_controller_server(obstacle_on, ctrl, reverse_on):
    tree = _layered(_controller_server_files(obstacle_on, ctrl, reverse_on))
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


def test_the_pictlab_case_mppi_with_the_obstacle_cloud_and_no_reverse():
    files = _controller_server_files(True, "mppi", False)
    assert files[-1] != BASE, "an off switch must never reload the base file last"
    tree = _layered(files)
    assert tree["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] == \
        "nav2_mppi_controller::MPPIController"


def test_the_launch_uses_the_helper_for_controller_server():
    source = (NAV_STACK / "launch" / "nav.launch.py").read_text(encoding="utf-8")
    assert "controller_server_overlays(" in source
    assert "parameters=[params, obstacle_params, controller_params, controller_last_params]" in source
