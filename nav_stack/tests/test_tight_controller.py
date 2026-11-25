"""The tight-space controller FollowPathTight (2026-11-24), without ROS.

On the 19:34 Pictlab run of 2026-11-24 (rover-jetson, NAV_REVERSE and
NAV_STRAFE on in the one controller) MPPI used sideways and reverse to cruise:
a sideways ask on 33-68 % of every leg, 17 s of reverse with nothing tight in
the way, a ±0.2 m snake in the corridor. So the moves went to a second
controller the bridge selects in tight spots. These tests pin the base it is
rendered from, the contract with the bridge, and that the docs say so.
How each switch combination layers is test_controller_param_order.py.
"""
from pathlib import Path

import pytest
import yaml

from nav_stack.tight_controller import (NORMAL, RENDERED_NAME, SELECTOR_TOPIC, SHIM_KEYS,
                                        SHIM_PLUGIN, TIGHT, render_tight_base, tight_wanted,
                                        write_tight_base)

NAV_STACK = Path(__file__).resolve().parents[1]
# joy_mapping.TURN_CURVE[0]: the slowest turn the robot really makes (rad/s).
TURN_FLOOR = 0.18
BASE = NAV_STACK / "config" / "nav2_quad.yaml"
MPPI = NAV_STACK / "config" / "controller_mppi.yaml"
README = NAV_STACK / "README.md"
GUIDE = NAV_STACK.parent / "docs" / "guides" / "15-nav2-localisation-and-tap-to-walk.md"
ENV_EXAMPLE = NAV_STACK.parent / "deploy" / "nav.env.example"


def _y(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def _cs(tree):
    return tree["controller_server"]["ros__parameters"]


def test_the_contract_with_the_bridge():
    # robot_bridge publishes these exact strings on this topic, and names
    # TIGHT as controller_id in its stuck-recovery FollowPath goals.
    assert (NORMAL, TIGHT, SELECTOR_TOPIC) == ("FollowPath", "FollowPathTight",
                                               "/controller_selector")


@pytest.mark.parametrize("rev,side,want", [(False, False, False), (True, False, True),
                                           (False, True, True), (True, True, True)])
def test_tight_exists_only_with_a_move_to_give_it(rev, side, want):
    assert tight_wanted(rev, side) is want


def test_the_base_is_followpath_copied_and_both_named():
    rendered = render_tight_base(_y(MPPI))
    cs = _cs(rendered)
    assert set(rendered) == {"controller_server"}
    assert set(cs) == {"controller_plugins", TIGHT}
    assert cs["controller_plugins"] == [NORMAL, TIGHT]
    follow = _cs(_y(MPPI))[NORMAL]
    # FollowPath is the turn-first shim in front of MPPI (2026-11-25); the
    # tight controller is that MPPI alone, every MPPI key copied.
    assert cs[TIGHT]["plugin"] == follow["primary_controller"] == \
        "nav2_mppi_controller::MPPIController"
    assert {k: v for k, v in cs[TIGHT].items() if k != "plugin"} == \
        {k: v for k, v in follow.items() if k != "plugin" and k not in SHIM_KEYS}
    # A copy, not the same object: the overlays edit one, not both.
    assert cs[TIGHT] is not follow


def test_followpath_turns_first_then_walks():
    """2026-11-25: yaw to the route, then walk straight -- the rotation shim."""
    follow = _cs(_y(MPPI))[NORMAL]
    assert follow["plugin"] == SHIM_PLUGIN
    assert follow["primary_controller"] == "nav2_mppi_controller::MPPIController"
    # Turn on the spot when the route is more than 34 deg off; stop turning
    # within 11 deg, so the walk starts facing the route.
    assert follow["angular_disengage_threshold"] < follow["angular_dist_threshold"] <= 0.6
    # A turn the robot really makes, no faster than MPPI may turn.
    assert TURN_FLOOR <= follow["rotate_to_heading_angular_vel"] <= follow["wz_max"]
    # Set here, not inherited from RPP's keys of the same name in nav2_quad.yaml.
    for key in ("rotate_to_heading_angular_vel", "max_angular_accel"):
        assert key in follow
    assert follow["simulate_ahead_time"] > 0   # checks the turn's sweep for collisions
    assert set(SHIM_KEYS) <= set(follow)


def test_a_shim_tight_controller_without_mppi_is_refused():
    shim_rpp = {"controller_server": {"ros__parameters": {NORMAL: {
        "plugin": SHIM_PLUGIN,
        "primary_controller": "nav2_regulated_pure_pursuit_controller::"
                              "RegulatedPurePursuitController"}}}}
    with pytest.raises(ValueError):
        render_tight_base(shim_rpp)


def test_the_base_list_keeps_followpath_first_and_replaces_the_one_plugin():
    # nav2_quad.yaml lists only FollowPath; a list in a later file replaces it
    # whole, so the rendered one must name FollowPath itself.
    assert _cs(_y(BASE))["controller_plugins"] == [NORMAL]
    assert _cs(render_tight_base(_y(MPPI)))["controller_plugins"][0] == NORMAL


def test_a_tight_rpp_is_refused():
    rpp = {"controller_server": {"ros__parameters": {NORMAL: _cs(_y(BASE))[NORMAL]}}}
    with pytest.raises(ValueError):
        render_tight_base(rpp)
    with pytest.raises(ValueError):
        render_tight_base({})


def test_write_puts_it_in_the_cache_and_it_reads_back(tmp_path):
    out = write_tight_base(MPPI, tmp_path / "cache")
    assert Path(out) == tmp_path / "cache" / RENDERED_NAME
    text = Path(out).read_text(encoding="utf-8")
    assert text.startswith("# GENERATED")
    assert yaml.safe_load(text) == render_tight_base(_y(MPPI))


def test_the_launch_logs_which_controllers_run():
    source = " ".join((NAV_STACK / "launch" / "nav.launch.py").read_text(encoding="utf-8").split())
    assert '"nav.launch.py: controllers "' in source
    assert '"FollowPath only"' in source
    assert "chosen by the bridge on {SELECTOR_TOPIC}" in source


def test_the_docs_say_the_moves_are_the_tight_controllers():
    for path in (README, GUIDE):
        text = path.read_text(encoding="utf-8")
        assert TIGHT in text and SELECTOR_TOPIC in text, path.name
        assert "TRANSIENT_LOCAL" in text, path.name
        # The measurement that made one controller for everything a bad idea.
        assert "33-68 %" in text or "33–68 %" in text, path.name
    env = ENV_EXAMPLE.read_text(encoding="utf-8")
    assert TIGHT in env
