"""Sideways steps (strafe, 2026-11-24), without ROS.

config/strafe.yaml is loaded only with strafe:=true (NAV_STRAFE=true): MPPI's
Omni model with vy up to 0.25 m/s, the velocity smoother's y limits, and
/obstacle_cloud as a third collision-monitor source -- the only one that sees
beside the body. It combines with reverse:=true through
config/reverse_strafe.yaml, the smoother's combined floor, because a list in a
later parameter file replaces the earlier list whole. Every number is checked
against the sideways measurement of 2026-11-24 (rover-jetson, 80 % ratio:
docs/research-notes/_inbox/2026-11-24-sideways-curve-both-sides-80pct.log) and
the zone arithmetic the forward limits are held to
(tests/test_footprint_and_zones.py, tests/test_speed_cap.py).

Since 2026-11-24 (evening) its controller settings are the tight-space
controller FollowPathTight's, never FollowPath's: the 19:34 Pictlab run, with
them in the one controller, crabbed on 33-68 % of every leg
(nav_stack/tight_controller.py). test_controller_param_order.py checks that
FollowPath comes out DiffDrive in every combination.
"""
import ast
import itertools
import math
from pathlib import Path

import pytest
import yaml

from nav_stack.launch_checks import (controller_server_overlays, smoother_overlays,
                                     strafe_enabled, strafe_problem)
from nav_stack.tight_controller import TIGHT

NAV_STACK = Path(__file__).resolve().parents[1]
BASE = NAV_STACK / "config" / "nav2_quad.yaml"
OBSTACLE = NAV_STACK / "config" / "obstacle_cloud.yaml"
MPPI = NAV_STACK / "config" / "controller_mppi.yaml"
REVERSE = NAV_STACK / "config" / "reverse.yaml"
STRAFE = NAV_STACK / "config" / "strafe.yaml"
BOTH = NAV_STACK / "config" / "reverse_strafe.yaml"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SETUP = NAV_STACK / "setup.py"
README = NAV_STACK / "README.md"
GUIDE = NAV_STACK.parent / "docs" / "guides" / "15-nav2-localisation-and-tap-to-walk.md"

# Measured 2026-11-24, rover-jetson, 80 % (the ratio Nav2 walks at): steady
# sideways speed per stick, and the stop after letting go.
LEFT = {0.50: 0.090, 0.55: 0.187, 0.60: 0.261, 0.65: 0.278, 0.70: 0.320,
        0.80: 0.372, 0.90: 0.424, 1.00: 0.480}
RIGHT = {0.50: 0.087, 0.55: 0.106, 0.60: 0.155, 0.65: 0.185, 0.70: 0.245,
         0.80: 0.312, 0.90: 0.383, 1.00: 0.436}
WORST_SIDEWAYS_STOP_S = 0.78          # left 0.42-0.78 s, right 0.60-0.77 s
MONITOR_LATENCY_S = 0.25              # the allowance the forward stop was given


def _y(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8")) or {}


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
        tree = _merge(tree, _y(f))
    return tree


def _ros(tree, node):
    return tree[node]["ros__parameters"]


@pytest.fixture(scope="module")
def strafe():
    return _y(STRAFE)


@pytest.fixture(scope="module")
def follow(strafe):
    """strafe.yaml's controller settings -- FollowPathTight's (2026-11-24)."""
    return _ros(strafe, "controller_server")[TIGHT]


# ---- the switch ----------------------------------------------------------------------------

@pytest.mark.parametrize("value,expect", [("true", True), ("1", True), ("FALSE", False), (" 0 ", False)])
def test_strafe_switch(value, expect):
    assert strafe_enabled(value) is expect


@pytest.mark.parametrize("value", ["", "yes", "auto", "on", "omni"])
def test_a_vague_strafe_is_refused(value):
    with pytest.raises(ValueError):
        strafe_enabled(value)


def test_strafe_needs_mppi_and_the_obstacle_cloud():
    assert strafe_problem(False, "rpp", False) is None          # off: nothing to check
    assert strafe_problem(True, "mppi", True) is None
    assert "controller:=mppi" in strafe_problem(True, "rpp", True)
    assert "obstacle cloud" in strafe_problem(True, "mppi", False)


def _launch_defaults():
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    out = {}
    for call in ast.walk(tree):
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "DeclareLaunchArgument":
            kw = {k.arg: k.value for k in call.keywords}
            out[ast.literal_eval(call.args[0])] = (ast.literal_eval(kw["default_value"])
                                                   if "default_value" in kw else None)
    return out


def test_strafe_is_off_by_default():
    assert _launch_defaults()["strafe"] == "false"


def test_the_launch_refuses_before_any_node_and_logs_the_answer():
    source = " ".join(LAUNCH.read_text(encoding="utf-8").split())
    assert "strafe_problem(side, ctrl, cloud)" in source
    assert '"nav.launch.py: strafe "' in source
    assert "ON -- sideways up to 0.25 m/s" in source and "OFF -- Nav2 never steps" in source
    # Every node that takes the overlay, and in which place.
    assert ("parameters=[params, obstacle_params, controller_params, "
            "controller_tight_params, controller_strafe_params, "
            "controller_last_params]") in source                               # controller_server
    assert "parameters=[params, strafe_params, reverse_params]" in source       # velocity_smoother
    assert 'name="collision_monitor", output="screen", parameters=[params, strafe_params])' in source


def test_the_overlays_are_installed():
    source = SETUP.read_text(encoding="utf-8")
    assert '"config/strafe.yaml"' in source and '"config/reverse_strafe.yaml"' in source


# ---- which file each node loads --------------------------------------------------------------

def test_controller_server_overlays_repeat_the_file_before_when_off():
    def t():
        return "t"

    assert controller_server_overlays("obs", "mppi", "m", False, "r", False, "s", tight_base=t) \
        == ("m", "m", "m", "m")
    assert controller_server_overlays("obs", "mppi", "m", False, "r", True, "s", tight_base=t) \
        == ("m", "t", "s", "s")
    assert controller_server_overlays("obs", "mppi", "m", True, "r", True, "s", tight_base=t) \
        == ("m", "t", "s", "r")
    assert controller_server_overlays("obs", "mppi", "m", True, "r", False, "s", tight_base=t) \
        == ("m", "t", "t", "r")
    # RPP, both off: the obstacle file repeats, and nothing is rendered.
    assert controller_server_overlays("obs", "rpp", "m", False, "r", False, "s") \
        == ("obs", "obs", "obs", "obs")


def test_the_tight_base_is_rendered_only_when_needed():
    calls = []

    def t():
        calls.append(1)
        return "t"

    controller_server_overlays("obs", "mppi", "m", False, "r", False, "s", tight_base=t)
    assert calls == []
    with pytest.raises(ValueError):          # on, but nothing to render it
        controller_server_overlays("obs", "mppi", "m", True, "r", False, "s")


def test_smoother_overlays():
    assert smoother_overlays("b", False, "r", False, "s", "rs") == ("b", "b")
    assert smoother_overlays("b", True, "r", False, "s", "rs") == ("b", "r")
    assert smoother_overlays("b", False, "r", True, "s", "rs") == ("s", "s")
    assert smoother_overlays("b", True, "r", True, "s", "rs") == ("s", "rs")


def _smoother(reverse_on, strafe_on):
    first, last = smoother_overlays(str(BASE), reverse_on, str(REVERSE), strafe_on, str(STRAFE),
                                    str(BOTH))
    return _ros(_layered([BASE, first, last]), "velocity_smoother")


def _monitor(strafe_on):
    first, _last = smoother_overlays(str(BASE), False, str(REVERSE), strafe_on, str(STRAFE),
                                     str(BOTH))
    return _ros(_layered([BASE, first]), "collision_monitor")


@pytest.mark.parametrize("reverse_on,strafe_on", list(itertools.product([False, True], repeat=2)))
def test_the_smoother_lets_through_exactly_what_is_switched_on(reverse_on, strafe_on, follow):
    sm = _smoother(reverse_on, strafe_on)
    base = _ros(_y(BASE), "velocity_smoother")
    vy = follow["vy_max"] if strafe_on else 0.0
    vx_min = _ros(_y(REVERSE), "controller_server")[TIGHT]["vx_min"] if reverse_on else 0.0
    assert sm["max_velocity"] == [base["max_velocity"][0], vy, base["max_velocity"][2]]
    assert sm["min_velocity"] == [vx_min, -vy, base["min_velocity"][2]]
    # x and theta of the rates are always the base's; y is non-zero only with strafe.
    for key in ("max_accel", "max_decel"):
        assert sm[key][0] == base[key][0] and sm[key][2] == base[key][2], key
        assert (sm[key][1] != 0.0) is strafe_on, key


def test_the_combined_floor_is_reverse_x_strafe_y_base_theta():
    both = _ros(_y(BOTH), "velocity_smoother")["min_velocity"]
    assert both == [_ros(_y(REVERSE), "velocity_smoother")["min_velocity"][0],
                    _ros(_y(STRAFE), "velocity_smoother")["min_velocity"][1],
                    _ros(_y(BASE), "velocity_smoother")["min_velocity"][2]]
    # And it holds nothing else: only the smoother's floor.
    assert set(_y(BOTH)) == {"velocity_smoother"}
    assert set(_ros(_y(BOTH), "velocity_smoother")) == {"min_velocity"}


@pytest.mark.parametrize("strafe_on", [False, True])
def test_the_side_source_exists_only_with_strafe(strafe_on):
    cm = _monitor(strafe_on)
    assert cm["observation_sources"] == (["front", "back", "side"] if strafe_on else ["front", "back"])
    # The scans are untouched either way.
    base = _ros(_y(BASE), "collision_monitor")
    assert cm["front"] == base["front"] and cm["back"] == base["back"]
    assert cm["polygons"] == base["polygons"]
    assert cm["footprint_approach"] == base["footprint_approach"]


# ---- strafe.yaml itself ----------------------------------------------------------------------

def test_strafe_touches_only_these_keys(strafe):
    assert set(strafe) == {"controller_server", "velocity_smoother", "collision_monitor"}
    # The tight-space controller only: FollowPath is never Omni (2026-11-24).
    assert set(_ros(strafe, "controller_server")) == {TIGHT}
    assert set(_ros(strafe, "controller_server")[TIGHT]) == {
        "motion_model", "vy_max", "vy_std", "PathAngleCritic"}
    assert set(_ros(strafe, "controller_server")[TIGHT]["PathAngleCritic"]) == {
        "max_angle_to_furthest"}
    assert set(_ros(strafe, "velocity_smoother")) == {
        "max_velocity", "min_velocity", "max_accel", "max_decel"}
    assert set(_ros(strafe, "collision_monitor")) == {"observation_sources", "side"}


def test_it_is_omni_with_a_symmetric_vy(follow):
    assert follow["motion_model"] == "Omni"
    # Humble 1.1.20 has no vy_min (ControlConstraints has one `vy`, clamped
    # to +-vy_max): a vy_min here would be read by nothing.
    assert "vy_min" not in follow
    assert 0.0 < follow["vy_max"] <= 0.25
    assert 0.0 < follow["vy_std"] < _ros(_y(MPPI), "controller_server")["FollowPath"]["vy_std"]


def test_sideways_is_sampled_less_than_turning(follow):
    """2026-11-25 11:15 Pictlab: 33 % of /cmd_vel sideways with the tight
    controller on. Inside a tight spot the ranking is turn first, a short
    sideways step next: sideways is sampled over a smaller share of its range
    than turning is, so a sidestep happens where the costs ask for it, not as
    drift. 0.06 (was 0.1, which matched turning's 40 %)."""
    mppi = _ros(_y(MPPI), "controller_server")["FollowPath"]
    assert follow["vy_std"] == 0.06
    assert follow["vy_std"] / follow["vy_max"] < mppi["wz_std"] / mppi["wz_max"]
    # The leftover noise must sit under the bridge's sideways drop (0.06 m/s),
    # not above it, or straight legs would get stray 0.09 m/s floor steps.
    assert follow["vy_std"] <= 0.06


def test_vy_max_is_a_speed_both_sides_really_walk(follow):
    vy = follow["vy_max"]
    assert vy <= max(LEFT.values()) and vy <= max(RIGHT.values())
    # and above both floors, or every ask would be the floor stick
    assert vy > max(LEFT[0.50], RIGHT[0.50])


def test_the_speed_cap_leaves_sideways_above_the_floor(follow):
    cap = _ros(_y(BASE), "speed_cap")["speed_limit_percent"] / 100.0
    # MPPI's setSpeedLimit scales vy_max with vx_max (Humble 1.1.20).
    assert follow["vy_max"] * cap >= max(LEFT[0.50], RIGHT[0.50])


def test_the_approach_covers_the_worst_sideways_stop(follow):
    approach = _ros(_y(BASE), "collision_monitor")["footprint_approach"]
    horizon = approach["time_before_collision"]
    # The same inequality the forward stop is held to ...
    assert WORST_SIDEWAYS_STOP_S + MONITOR_LATENCY_S <= horizon
    # ... so at vy_max the coast is inside what the approach looks ahead,
    # with no pre-slowing (forwards at 0.5 m/s it is not: hence the speed cap).
    assert follow["vy_max"] * WORST_SIDEWAYS_STOP_S < follow["vy_max"] * horizon


def test_the_route_is_faced_beyond_the_steepest_half_sideways_diagonal(follow):
    mppi = _ros(_y(MPPI), "controller_server")["FollowPath"]
    angle = follow["PathAngleCritic"]["max_angle_to_furthest"]
    assert angle == pytest.approx(math.atan(follow["vy_max"] / mppi["vx_max"]), abs=0.01)
    assert angle < mppi["PathAngleCritic"]["max_angle_to_furthest"]


def test_no_critic_that_trades_turning_for_crabbing(follow):
    critics = _ros(_y(MPPI), "controller_server")["FollowPath"]["critics"]
    # strafe.yaml does not replace the list ...
    assert "critics" not in follow
    # ... and the list has no TwirlingCritic, which scores |wz| and would make
    # an Omni robot crab instead of turning to face the route.
    assert "TwirlingCritic" not in critics
    assert "PathAngleCritic" in critics and "PreferForwardCritic" in critics


def test_the_side_source_reads_the_obstacle_cloud_and_keeps_its_whole_band(strafe):
    side = _ros(strafe, "collision_monitor")["side"]
    assert side["type"] == "pointcloud" and side["enabled"] is True
    cloud = _ros(_y(OBSTACLE), "cloud_to_scan")
    assert side["topic"] == cloud["obstacle_topic"]
    # In base_link the band is (lo - H) .. (hi - H); Humble's defaults
    # (0.05 / 0.5) would drop both ends of it. The window must hold the band
    # for any base_link_height a launch could render (0 .. 1 m).
    for h in (0.0, cloud["base_link_height"], 1.0):
        assert side["min_height"] <= cloud["obstacle_lo"] - h
        assert side["max_height"] >= cloud["obstacle_hi"] - h


def test_the_smoother_rates_match_forwards(strafe):
    sm = _ros(strafe, "velocity_smoother")
    base = _ros(_y(BASE), "velocity_smoother")
    assert sm["max_accel"][1] == base["max_accel"][0]     # jitter smoothed as forwards
    assert sm["max_decel"][1] == base["max_decel"][0]     # stops not delayed
    # A swing from one side's 0.09 floor to the other's is slower than the
    # robot's ~0.3 s lag, as the turn rate was chosen to be.
    assert 2 * max(LEFT[0.50], RIGHT[0.50]) / sm["max_accel"][1] > 0.3


# ---- the docs say what the code does ---------------------------------------------------------

def test_readme_and_guide_name_the_switch():
    readme = README.read_text(encoding="utf-8")
    assert "strafe:=true" in readme and "NAV_STRAFE" in readme and "reverse_strafe.yaml" in readme
    guide = GUIDE.read_text(encoding="utf-8")
    assert "### 7.7 Sideways steps (2026-11-24)" in guide
    assert "NAV_STRAFE=true" in guide
