"""The collision monitor must be the last word on /cmd_vel.

The bridge's nav relay subscribes to /cmd_vel and whatever arrives there drives
the robot. Nav2's stock bringup ends the chain at the velocity smoother, so
nothing between the planner and the robot could stop for a person stepping in.
nav.launch.py therefore launches the Nav2 servers itself, and these tests pin
the topology.

The launch file cannot be executed off the robot (it imports launch_ros and
ament_index_python), so this reads it as a syntax tree: no ROS, and nothing
imported from it. That makes it a check on the DECLARED chain, not proof that it
launches.
"""
import ast
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"


def _literal(node):
    try:
        return ast.literal_eval(node)
    except (ValueError, TypeError):
        return None


def _nodes():
    """Every `Node(...)` in the launch file as {keyword: literal value}."""
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    found = []
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call):
            continue
        func = call.func
        name = func.id if isinstance(func, ast.Name) else getattr(func, "attr", None)
        if name == "Node":
            found.append({kw.arg: _literal(kw.value) for kw in call.keywords if kw.arg})
    return found


def _by_executable(executable):
    return [n for n in _nodes() if n.get("executable") == executable]


def _remaps(node):
    return [tuple(r) for r in (node.get("remappings") or [])]


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def test_collision_monitor_is_launched():
    monitors = _by_executable("collision_monitor")
    assert len(monitors) == 1
    assert monitors[0]["package"] == "nav2_collision_monitor"
    assert monitors[0]["name"] == "collision_monitor"


def test_no_node_is_remapped_onto_cmd_vel():
    # Anything remapped onto plain `cmd_vel` -- the smoother's output in Nav2's
    # stock bringup -- would bypass the monitor. The monitor itself publishes
    # /cmd_vel through its cmd_vel_out_topic parameter, not a remap.
    for node in _nodes():
        for _src, dst in _remaps(node):
            assert dst.lstrip("/") != "cmd_vel", node.get("name")


def test_smoother_output_feeds_the_monitor(params):
    (smoother,) = _by_executable("velocity_smoother")
    # Unremapped, the smoother publishes `cmd_vel_smoothed` -- what the monitor reads.
    assert not any(src == "cmd_vel_smoothed" for src, _ in _remaps(smoother))
    cm = params["collision_monitor"]["ros__parameters"]
    assert cm["cmd_vel_in_topic"].lstrip("/") == "cmd_vel_smoothed"
    assert cm["cmd_vel_out_topic"].lstrip("/") == "cmd_vel"


def test_every_velocity_source_goes_through_the_smoother():
    # The controller always, and the recovery behaviours too: Humble's
    # behavior_server publishes a bare `cmd_vel`, which left unremapped would
    # put spin/backup straight on /cmd_vel past both smoother and monitor.
    for executable in ("controller_server", "behavior_server"):
        (node,) = _by_executable(executable)
        assert ("cmd_vel", "cmd_vel_nav") in _remaps(node), executable
    (smoother,) = _by_executable("velocity_smoother")
    assert ("cmd_vel", "cmd_vel_nav") in _remaps(smoother)


def test_collision_monitor_is_under_a_lifecycle_manager():
    # collision_monitor is a lifecycle node: launched alone it never activates
    # and publishes nothing, so the robot could not move at all.
    managers = _by_executable("lifecycle_manager")
    managed = [name for m in managers
               for p in (m.get("parameters") or []) if isinstance(p, dict)
               for name in p.get("node_names", [])]
    assert "collision_monitor" in managed


def test_monitor_sources_and_frames_match_the_robots_scans(params):
    cm = params["collision_monitor"]["ros__parameters"]
    assert cm["observation_sources"] == ["front", "back"]
    assert cm["front"]["topic"] == "/front_scan_now"  # re-stamped: scan_restamp.py
    assert cm["back"]["topic"] == "/back_scan_now"
    assert cm["base_frame_id"] == "base_link"      # base_footprint is a static child of it
    # The body, projected along the commanded motion: the local costmap
    # publishes it, and the monitor (lifecycle-managed in this same launch)
    # reads it. No stop rectangle since 2026-11-12.
    assert cm["footprint_approach"]["action_type"] == "approach"
    assert cm["footprint_approach"]["footprint_topic"] == "/local_costmap/published_footprint"
    assert "stop_zone" not in cm
    # Humble spells the trigger `max_points` (act when MORE than this many
    # points are inside); later releases spell it `min_points` (AT LEAST this
    # many). Both are set, and must describe the same threshold.
    for zone in cm["polygons"]:
        assert cm[zone]["max_points"] + 1 == cm[zone]["min_points"], zone


def test_the_scan_converter_is_respawned():
    """cloud_to_scan exits when its input goes silent (its participant went
    deaf on 2026-11-10 and only a new process recovered); the launch must
    bring it back or AMCL stays blind."""
    (node,) = _by_executable("cloud_to_scan")
    assert node.get("respawn") is True
    assert 0 < node.get("respawn_delay", 0) <= 2.0


def test_the_robots_scans_are_re_stamped_before_anything_uses_them(params):
    """On 2026-11-10 the robot's scans arrived ~7 s in the Jetson's future and
    the collision monitor failed every transform lookup, holding the robot
    still. Every consumer reads scan_restamp's copies, never the raw topics."""
    (node,) = _by_executable("scan_restamp")
    assert node.get("respawn") is True
    raw = {"/front_scan", "/back_scan"}
    for section in ("local_costmap", "global_costmap"):
        layers = params[section][section]["ros__parameters"]
        for layer in layers.values():
            if isinstance(layer, dict) and "observation_sources" in layer:
                for src in layer["observation_sources"].split():
                    assert layer[src]["topic"] not in raw, (section, src)


def test_restamped_topic_names():
    import sys
    sys.path.insert(0, str(LAUNCH.parents[1]))
    from nav_stack.scan_restamp import restamped_topic
    assert restamped_topic("/front_scan") == "/front_scan_now"
    assert restamped_topic("/back_scan/") == "/back_scan_now"
