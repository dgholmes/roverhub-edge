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
for every combination of the four switches.

Since 2026-11-24 reverse and strafe configure a second controller,
FollowPathTight, whose base is rendered from controller_mppi.yaml at launch
(nav_stack/tight_controller.py); FollowPath must come out forwards-only
(DiffDrive, vx_min 0, vy_max 0) whatever the switches. The 19:34 Pictlab run
that day, with both moves in the one controller, crabbed on 33-68 % of every
leg.
"""
import itertools
from pathlib import Path

import pytest
import yaml

from nav_stack.launch_checks import controller_server_overlays
from nav_stack.tight_controller import (NORMAL, SHIM_KEYS, SHIM_PLUGIN, TIGHT,
                                        write_tight_base)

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


@pytest.fixture(scope="module")
def tight_dir(tmp_path_factory):
    return tmp_path_factory.mktemp("nav_cache")


def _controller_server_files(obstacle_on, ctrl, reverse_on, strafe_on, cache):
    obstacle = OBSTACLE if obstacle_on else BASE
    rendered = []

    def tight_base():
        rendered.append(write_tight_base(MPPI, cache))
        return rendered[-1]

    controller, tight, strafe, last = controller_server_overlays(
        obstacle, ctrl, MPPI, reverse_on, REVERSE, strafe_on, STRAFE, tight_base=tight_base)
    # Rendered exactly when there is a tight controller to have.
    assert bool(rendered) is (reverse_on or strafe_on)
    return [BASE, obstacle, controller, tight, strafe, last]


# reverse:=true and strafe:=true are refused without MPPI, and strafe:=true
# without the obstacle cloud (launch_checks.reverse_problem, strafe_problem),
# so only those combinations are layered.
SWITCHES = [(o, c, r, s) for o, c, r, s in itertools.product([True, False], ["mppi", "rpp"],
                                                             [True, False], [True, False])
            if (not s or (c == "mppi" and o)) and (not r or c == "mppi")]


def _cs(tree):
    return tree["controller_server"]["ros__parameters"]


def _mppi():
    return _cs(yaml.safe_load(Path(MPPI).read_text(encoding="utf-8")))[NORMAL]


@pytest.mark.parametrize("obstacle_on,ctrl,reverse_on,strafe_on", SWITCHES)
def test_every_switch_reaches_controller_server(obstacle_on, ctrl, reverse_on, strafe_on,
                                                tight_dir):
    tree = _layered(_controller_server_files(obstacle_on, ctrl, reverse_on, strafe_on, tight_dir))
    plugin = _cs(tree)[NORMAL]["plugin"]
    expect = SHIM_PLUGIN if ctrl == "mppi" else \
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    assert plugin == expect
    layers = tree["local_costmap"]["local_costmap"]["ros__parameters"]["plugins"]
    assert ("low_obstacle_layer" in layers) is obstacle_on
    has_tight = reverse_on or strafe_on
    assert _cs(tree)["controller_plugins"] == ([NORMAL, TIGHT] if has_tight else [NORMAL])
    assert (TIGHT in _cs(tree)) is has_tight
    if ctrl != "mppi":
        return
    # FollowPath: forwards and turning ONLY, whatever the switches -- exactly
    # controller_mppi.yaml's. (It also carries nav2_quad.yaml's RPP keys,
    # which MPPI never reads; FollowPathTight is copied from controller_mppi
    # alone, so it does not.)
    mppi = _mppi()
    follow = _cs(tree)[NORMAL]
    assert {k: follow[k] for k in mppi} == mppi
    assert follow["motion_model"] == "DiffDrive"
    assert follow["vx_min"] == 0.0 and follow["vy_max"] == 0.0
    if not has_tight:
        return
    tight = _cs(tree)[TIGHT]
    # Strafe on is Omni; off, nothing after the base may make it Omni -- and
    # with both on, reverse.yaml last must not undo Omni.
    assert tight["motion_model"] == ("Omni" if strafe_on else "DiffDrive")
    assert tight["vy_max"] == (0.25 if strafe_on else 0.0)
    assert tight["vy_std"] == (0.06 if strafe_on else mppi["vy_std"])
    # Reverse last (2026-11-25): its penalty four times FollowPath's.
    weight = mppi["PreferForwardCritic"]["cost_weight"]
    assert tight["PreferForwardCritic"]["cost_weight"] == (20.0 if reverse_on else weight)
    assert tight["PathAngleCritic"]["max_angle_to_furthest"] == \
        (0.46 if strafe_on else mppi["PathAngleCritic"]["max_angle_to_furthest"])
    assert tight["vx_min"] == (-0.12 if reverse_on else 0.0)
    # Everything else is FollowPath's MPPI: the two differ only in the moves.
    # FollowPathTight is MPPI alone -- no turn-first shim (2026-11-25).
    assert tight["plugin"] == mppi["primary_controller"]
    assert set(tight) == (set(mppi) - set(SHIM_KEYS)) | {"plugin"}
    changed = {k for k in tight if k != "plugin" and tight[k] != mppi[k]}
    expect_changed = (({"motion_model", "vy_max", "vy_std", "PathAngleCritic"} if strafe_on
                       else set()) | ({"vx_min", "PreferForwardCritic"} if reverse_on else set()))
    assert changed == expect_changed


def test_the_pictlab_case_mppi_with_the_obstacle_cloud_and_no_reverse(tight_dir):
    files = _controller_server_files(True, "mppi", False, False, tight_dir)
    assert BASE not in files[2:], "an off switch must never reload the base file"
    tree = _layered(files)
    assert _cs(tree)[NORMAL]["plugin"] == SHIM_PLUGIN
    assert _cs(tree)[NORMAL]["primary_controller"] == "nav2_mppi_controller::MPPIController"


def test_the_1934_pictlab_case_both_moves_on_leaves_followpath_forwards(tight_dir):
    """2026-11-24 19:34: reverse and strafe on in the one controller, and
    every walk crabbed and backed. Now FollowPath is the forward walker and
    the moves are FollowPathTight's alone."""
    files = _controller_server_files(True, "mppi", True, True, tight_dir)
    assert BASE not in files[2:]
    tree = _layered(files)
    assert _cs(tree)[NORMAL]["motion_model"] == "DiffDrive"
    assert _cs(tree)[NORMAL]["vx_min"] == 0.0
    assert _cs(tree)[TIGHT]["motion_model"] == "Omni"
    assert _cs(tree)[TIGHT]["vx_min"] == -0.12


def test_reverse_or_strafe_without_mppi_is_refused_by_the_helper_too():
    for rev, side in ((True, False), (False, True)):
        with pytest.raises(ValueError):
            controller_server_overlays(BASE, "rpp", MPPI, rev, REVERSE, side, STRAFE,
                                       tight_base=lambda: "never")


def test_the_launch_uses_the_helper_for_controller_server():
    source = (NAV_STACK / "launch" / "nav.launch.py").read_text(encoding="utf-8")
    assert "controller_server_overlays(" in source
    assert "write_tight_base(mppi, _cache_dir())" in source
    flat = " ".join(source.split())
    assert ("parameters=[params, obstacle_params, controller_params, "
            "controller_tight_params, controller_strafe_params, "
            "controller_last_params]") in flat
