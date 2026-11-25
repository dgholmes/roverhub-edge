"""The controller (MPPI, 2026-11-19) and reverse overlays, without ROS.

config/controller_mppi.yaml is loaded on top of nav2_quad.yaml by default
(controller:=mppi); controller:=rpp leaves nav2_quad.yaml's Regulated Pure
Pursuit. config/reverse.yaml is loaded last only with reverse:=true, and since
2026-11-24 it sets the tight-space controller FollowPathTight's vx_min, never
FollowPath's (nav_stack/tight_controller.py). Every limit is checked against
the same joy curves and zone arithmetic RPP's are (tests/test_nav_limits.py,
tests/test_footprint_and_zones.py).
"""
import ast
import importlib.util
from pathlib import Path

import pytest
import yaml

from nav_stack.launch_checks import controller_choice, reverse_enabled, reverse_problem
from nav_stack.tight_controller import TIGHT

NAV_STACK = Path(__file__).resolve().parents[1]
BASE = NAV_STACK / "config" / "nav2_quad.yaml"
MPPI = NAV_STACK / "config" / "controller_mppi.yaml"
REVERSE = NAV_STACK / "config" / "reverse.yaml"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SETUP = NAV_STACK / "setup.py"
JOY_MAPPING = NAV_STACK.parent / "robot_bridge" / "joy_mapping.py"

_spec = importlib.util.spec_from_file_location("joy_mapping_for_overlays", JOY_MAPPING)
joy = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(joy)
FORWARD_FLOOR, FORWARD_TOP = joy.FORWARD_CURVE[0][1], joy.FORWARD_CURVE[-1][1]
TURN_FLOOR, TURN_TOP = joy.TURN_CURVE[0][1], joy.TURN_CURVE[-1][1]


def _y(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _cs(tree):
    return tree["controller_server"]["ros__parameters"]


@pytest.fixture(scope="module")
def mppi():
    return _cs(_y(MPPI))["FollowPath"]


# ---- the switches ---------------------------------------------------------------------------

@pytest.mark.parametrize("value,expect", [("mppi", "mppi"), ("MPPI", "mppi"), (" rpp ", "rpp")])
def test_controller_choice(value, expect):
    assert controller_choice(value) == expect


@pytest.mark.parametrize("value", ["", "dwb", "mpc", "true"])
def test_an_unknown_controller_is_refused(value):
    with pytest.raises(ValueError):
        controller_choice(value)


@pytest.mark.parametrize("value,expect", [("true", True), ("1", True), ("FALSE", False), ("0", False)])
def test_reverse_switch(value, expect):
    assert reverse_enabled(value) is expect


@pytest.mark.parametrize("value", ["", "yes", "auto", "on"])
def test_a_vague_reverse_is_refused(value):
    with pytest.raises(ValueError):
        reverse_enabled(value)


def test_reverse_needs_mppi():
    # Reverse is a setting of the MPPI tight-space controller (2026-11-24);
    # RPP never backs up, so "reverse ON" under it would be a lie.
    assert reverse_problem(False, "rpp") is None
    assert reverse_problem(True, "mppi") is None
    assert "controller:=mppi" in reverse_problem(True, "rpp")


def test_the_launch_refuses_reverse_without_mppi_before_any_node():
    source = " ".join(LAUNCH.read_text(encoding="utf-8").split())
    assert "reverse_problem(rev, ctrl) or strafe_problem(side, ctrl, cloud)" in source


def _launch_defaults():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    out = {}
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "DeclareLaunchArgument":
            kw = {k.arg: k.value for k in call.keywords}
            out[ast.literal_eval(call.args[0])] = ast.literal_eval(kw["default_value"]) \
                if "default_value" in kw else None
    return out


def test_the_defaults_are_mppi_and_no_reverse():
    d = _launch_defaults()
    assert d["controller"] == "mppi"
    assert d["reverse"] == "false"


def test_the_overlays_reach_the_right_nodes_last():
    source = LAUNCH.read_text(encoding="utf-8")
    flat = " ".join(source.split())
    assert ("parameters=[params, obstacle_params, controller_params, "
            "controller_tight_params, controller_strafe_params, "
            "controller_last_params]") in flat
    assert "parameters=[params, strafe_params, reverse_params]" in flat   # velocity_smoother
    assert "_controller_params" in source and "controller_mppi.yaml" in source
    assert "reverse.yaml" in source


def test_the_overlays_are_installed():
    source = SETUP.read_text(encoding="utf-8")
    assert '"config/controller_mppi.yaml"' in source and '"config/reverse.yaml"' in source


# ---- MPPI's limits --------------------------------------------------------------------------

def test_it_is_mppi_with_a_diff_drive_model(mppi):
    assert mppi["plugin"] == "nav2_mppi_controller::MPPIController"
    assert mppi["motion_model"] == "DiffDrive"
    assert mppi["vy_max"] == 0.0


def test_the_model_step_is_the_control_period(mppi):
    assert mppi["model_dt"] == pytest.approx(1.0 / _cs(_y(MPPI))["controller_frequency"])
    # Look far enough ahead to see past the stopping distance at cruise.
    assert mppi["time_steps"] * mppi["model_dt"] >= 1.5


def test_cruise_and_turn_stay_within_the_curves_and_the_zones(mppi):
    rpp = _cs(_y(BASE))["FollowPath"]
    assert mppi["vx_max"] <= FORWARD_TOP
    # The collision monitor's zones were sized for RPP's cruise
    # (test_footprint_and_zones.py): MPPI may not walk faster.
    assert mppi["vx_max"] <= rpp["desired_linear_vel"]
    assert mppi["wz_max"] <= TURN_TOP


def test_no_reverse_without_the_overlay(mppi):
    assert mppi["vx_min"] == 0.0


def test_obstacles_are_scored_on_the_body_not_a_circle(mppi):
    assert "CostCritic" in mppi["critics"]
    assert mppi["CostCritic"]["consider_footprint"] is True


def test_it_prefers_forwards_and_does_not_use_the_deadband_critic(mppi):
    assert "PreferForwardCritic" in mppi["critics"]
    # VelocityDeadbandCritic also penalises zero: it would make the robot turn
    # constantly on a straight line.
    assert "VelocityDeadbandCritic" not in mppi["critics"]


def test_every_listed_critic_is_configured_and_enabled(mppi):
    for name in mppi["critics"]:
        assert mppi[name]["enabled"] is True, name


# ---- reverse --------------------------------------------------------------------------------

def test_reverse_is_the_tight_controllers_alone():
    # 2026-11-24 19:34, Pictlab: with vx_min -0.12 in the one controller MPPI
    # asked for 17 s of reverse in a walk with nothing tight in it.
    assert set(_cs(_y(REVERSE))) == {TIGHT}


def test_reverse_is_slow_but_not_below_the_joy_floor():
    vx_min = _cs(_y(REVERSE))[TIGHT]["vx_min"]
    assert -0.15 <= vx_min < 0
    assert abs(vx_min) >= FORWARD_FLOOR        # or stick_for lifts it anyway
    # The worst measured stop (0.891 s, forwards) coasts it less than the
    # 1.2 s the collision monitor's approach polygon looks ahead covers.
    assert abs(vx_min) * 0.891 < 0.15


def test_the_smoother_lets_exactly_that_reverse_through_and_nothing_else():
    rev = _y(REVERSE)
    base_sm = _y(BASE)["velocity_smoother"]["ros__parameters"]
    new_min = rev["velocity_smoother"]["ros__parameters"]["min_velocity"]
    assert new_min[0] == _cs(rev)[TIGHT]["vx_min"]
    # A list replaces the base's whole: y and z must be the base's.
    assert new_min[1:] == base_sm["min_velocity"][1:]
    # And the overlay touches nothing else.
    assert set(rev) == {"controller_server", "velocity_smoother"}
    assert set(rev["velocity_smoother"]["ros__parameters"]) == {"min_velocity"}
    assert set(_cs(rev)) == {TIGHT}
    assert set(_cs(rev)[TIGHT]) == {"vx_min", "PreferForwardCritic"}
    assert set(_cs(rev)[TIGHT]["PreferForwardCritic"]) == {"cost_weight"}


def test_reverse_is_the_tight_controllers_last_resort(mppi):
    """2026-11-25 11:15 Pictlab: 20 % of /cmd_vel was reverse (~43 s). The
    user's ranking inside a tight spot is forwards > turn > sideways >
    reverse, reverse last because the rear is blind (the lidar, ~20 deg
    nose-down, points its lowest beam 13 deg UP behind). So the tight
    controller charges reverse 4x what FollowPath's (never-used) weight
    does, and FollowPath's own weight is untouched."""
    tight = _cs(_y(REVERSE))[TIGHT]["PreferForwardCritic"]["cost_weight"]
    assert tight == 20.0
    assert mppi["PreferForwardCritic"]["cost_weight"] == 5.0
    assert tight >= 4 * mppi["PreferForwardCritic"]["cost_weight"]
    # The weight only reaches a critic that is in the list and enabled.
    assert "PreferForwardCritic" in mppi["critics"]
    assert mppi["PreferForwardCritic"]["enabled"] is True
