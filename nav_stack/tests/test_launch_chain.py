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
            node = {kw.arg: _literal(kw.value) for kw in call.keywords if kw.arg}
            # The launch condition, as source: its name in the launch file
            # (`amcl_chosen`), or None for a node that always starts.
            node["condition"] = next((ast.unparse(kw.value) for kw in call.keywords
                                      if kw.arg == "condition"), None)
            found.append(node)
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


# ---- the localiser: amcl or cloud (2026-12-03) -------------------------------------
#
# localiser:=amcl must start exactly what it did before the switch existed;
# localiser:=cloud swaps AMCL for cloud_localiser_node and nothing else.

import sys  # noqa: E402

sys.path.insert(0, str(NAV_STACK))
from nav_stack.launch_checks import localiser_choice, localiser_problem  # noqa: E402

TREE = ast.parse(LAUNCH.read_text(encoding="utf-8"))
CONDITIONS = {"amcl_chosen": "LaunchConfigurationEquals('localiser', 'amcl')",
              "cloud_chosen": "LaunchConfigurationEquals('localiser', 'cloud')"}


def _conditions():
    """name -> source for the condition variables generate_launch_description assigns."""
    return {n.targets[0].id: ast.unparse(n.value) for n in ast.walk(TREE)
            if isinstance(n, ast.Assign) and len(n.targets) == 1
            and isinstance(n.targets[0], ast.Name) and n.targets[0].id in CONDITIONS}


def _started(localiser):
    """The Node()s that start with localiser:=<localiser>, nav2 aside (the
    GroupAction's IfCondition is not a localiser condition)."""
    want = {None, f"{localiser}_chosen"}
    return [n for n in _nodes() if n["condition"] in want]


def _localisation_managers(localiser):
    return [n for n in _started(localiser) if n.get("name") == "lifecycle_manager_localization"]


def test_the_localiser_conditions_compare_the_settled_argument():
    assert _conditions() == CONDITIONS


def test_amcl_starts_exactly_the_stack_as_it_was():
    started = _started("amcl")
    (amcl,) = [n for n in started if n.get("executable") == "amcl"]
    # Byte for byte the keywords it had before the switch, plus its condition.
    assert {k: v for k, v in amcl.items() if k != "parameters"} == {
        "package": "nav2_amcl", "executable": "amcl", "name": "amcl", "output": "screen",
        "condition": "amcl_chosen"}
    (manager,) = _localisation_managers("amcl")
    assert manager["parameters"] == [{"autostart": True, "node_names": ["map_server", "amcl"]}]
    assert not [n for n in started if n.get("executable") == "cloud_localiser_node"]
    (map_server,) = [n for n in started if n.get("name") == "map_server"]
    assert map_server["condition"] is None


def test_cloud_swaps_amcl_for_the_cloud_localiser_and_nothing_else():
    amcl, cloud = _started("amcl"), _started("cloud")
    assert not [n for n in cloud if n.get("executable") == "amcl"]
    (node,) = [n for n in cloud if n.get("executable") == "cloud_localiser_node"]
    assert (node["package"], node["name"], node["output"]) == ("nav_stack", "cloud_localiser", "screen")
    assert node["respawn"] is True and node["respawn_delay"] == 2.0
    (manager,) = _localisation_managers("cloud")
    assert manager["parameters"] == [{"autostart": True, "node_names": ["map_server"]}]
    # Every other node is the same in both: cloud_to_scan, map_server, TF, Nav2.
    rest = lambda nodes: sorted(str(n.get("name")) for n in nodes if n["condition"] is None)
    assert rest(amcl) == rest(cloud)
    assert {"cloud_to_scan", "map_server", "odom_tf", "collision_monitor"} <= set(rest(cloud))


def test_the_cloud_localiser_is_given_its_cloud_the_planning_grid_and_the_frames():
    (call,) = [c for c in ast.walk(TREE) if isinstance(c, ast.Call)
               and any(kw.arg == "executable" and _literal(kw.value) == "cloud_localiser_node"
                       for kw in c.keywords)]
    (params,) = [kw.value for kw in call.keywords if kw.arg == "parameters"]
    (d,) = params.elts
    got = {k.value: ast.unparse(v) for k, v in zip(d.keys, d.values, strict=True)}
    assert got == {
        "cloud_pcd": "ParameterValue(LaunchConfiguration('cloud_pcd'), value_type=str)",
        "planning_yaml": "ParameterValue(LaunchConfiguration('planning_map'), value_type=str)",
        "base_frame": "'base_link'", "odom_frame": "'odom'", "map_frame": "'map'",
        "lidar_frame": "'livox_level'",
        # FLOORS (0.0.45): every floor's cloud beside the map, swapped in place.
        "floor_dir": "ParameterValue(LaunchConfiguration('floor_dir'), value_type=str)",
        "map_id": "ParameterValue(LaunchConfiguration('floor_map_id'), value_type=str)",
        "floor": "ParameterValue(LaunchConfiguration('floor_index'), value_type=int)",}


def test_the_localiser_arguments_default_to_amcl_and_no_cloud():
    decls = {ast.literal_eval(c.args[0]): c for c in ast.walk(TREE) if isinstance(c, ast.Call)
             and getattr(c.func, "id", None) == "DeclareLaunchArgument"}
    default = lambda name: next(ast.unparse(kw.value) for kw in decls[name].keywords
                                if kw.arg == "default_value")
    assert default("localiser") == "'amcl'"
    assert default("cloud_pcd") == "''"


def test_the_localiser_is_settled_before_any_node():
    body = next(c for c in ast.walk(TREE) if isinstance(c, ast.Call)
                and getattr(c.func, "id", None) == "LaunchDescription").args[0].elts
    names = [getattr(e.func, "id", None) for e in body]
    first_node = min(i for i, k in enumerate(names) if k in ("Node", "GroupAction"))
    checks = [i for i, e in enumerate(body) if names[i] == "OpaqueFunction"
              and "_choose_localiser" in ast.unparse(e)]
    assert checks and checks[0] < first_node
    fn = next(n for n in ast.walk(TREE) if isinstance(n, ast.FunctionDef) and n.name == "_choose_localiser")
    src = ast.unparse(fn)
    assert "localiser_choice" in src and "localiser_problem" in src
    assert "SetLaunchConfiguration('localiser', choice)" in src
    assert any(isinstance(n, ast.Raise) for n in ast.walk(fn))


@pytest.mark.parametrize("value, want", [("amcl", "amcl"), ("cloud", "cloud"), (" Cloud ", "cloud"),
                                         ("AMCL", "amcl")])
def test_localiser_choice_accepts_the_two(value, want):
    assert localiser_choice(value) == want


@pytest.mark.parametrize("value", ["", "ndt", "cloud3d", "amcl,cloud"])
def test_localiser_choice_refuses_anything_else(value):
    with pytest.raises(ValueError, match="use amcl or cloud"):
        localiser_choice(value)


def test_cloud_without_its_cloud_is_refused_and_says_how_to_make_one():
    problem = localiser_problem("cloud", "  ", isfile=lambda p: True)
    assert problem and "cloud_pcd:=" in problem and "make_localisation_cloud.py" in problem
    problem = localiser_problem("cloud", "/no/such.pcd", isfile=lambda p: False)
    assert problem and "/no/such.pcd" in problem
    assert localiser_problem("cloud", "/a.pcd", isfile=lambda p: True) is None
    # AMCL needs no cloud, and never looks for one.
    assert localiser_problem("amcl", "", isfile=lambda p: 1 / 0) is None


# ---- the 3-D finder beside AMCL (2026-12-10) -----------------------------------------
#
# "2D tracks, 3D finds": cloud_finder_node starts beside AMCL when the map has
# a localisation cloud, never under the cloud localiser, and an empty
# finder_pcd is the stack exactly as before.

from nav_stack.launch_checks import finder_choice  # noqa: E402


def _finder_call():
    (call,) = [c for c in ast.walk(TREE) if isinstance(c, ast.Call)
               and any(kw.arg == "executable" and _literal(kw.value) == "cloud_finder_node"
                       for kw in c.keywords)]
    return call


def test_the_finder_condition_compares_the_settled_argument():
    got = {n.targets[0].id: ast.unparse(n.value) for n in ast.walk(TREE)
           if isinstance(n, ast.Assign) and len(n.targets) == 1
           and isinstance(n.targets[0], ast.Name) and n.targets[0].id == "finder_chosen"}
    assert got == {"finder_chosen": "LaunchConfigurationEquals('finder', 'true')"}


def test_the_finder_node_is_one_respawned_node_under_its_own_condition():
    (node,) = [n for n in _nodes() if n.get("executable") == "cloud_finder_node"]
    assert (node["package"], node["name"], node["output"]) == ("nav_stack", "cloud_finder", "screen")
    assert node["condition"] == "finder_chosen"
    assert node["respawn"] is True
    # Neither localiser's set changes: it is beside them, not one of them.
    assert node not in _started("amcl") and node not in _started("cloud")


def test_the_finder_is_given_its_cloud_the_planning_grid_and_the_frames():
    (params,) = [kw.value for kw in _finder_call().keywords if kw.arg == "parameters"]
    (d,) = params.elts
    got = {k.value: ast.unparse(v) for k, v in zip(d.keys, d.values, strict=True)}
    assert got == {
        "cloud_pcd": "ParameterValue(LaunchConfiguration('finder_pcd'), value_type=str)",
        # the cloud localiser's planning_yaml too: one prepared-map cache for both
        "planning_yaml": "ParameterValue(LaunchConfiguration('planning_map'), value_type=str)",
        "base_frame": "'base_link'", "odom_frame": "'odom'", "lidar_frame": "'livox_level'",
        # FLOORS (0.0.45): every floor's cloud beside the map, swapped in place.
        "floor_dir": "ParameterValue(LaunchConfiguration('floor_dir'), value_type=str)",
        "map_id": "ParameterValue(LaunchConfiguration('floor_map_id'), value_type=str)",
        "floor": "ParameterValue(LaunchConfiguration('floor_index'), value_type=int)",}


def test_the_floor_arguments_default_to_one_cloud():
    decls = {ast.literal_eval(c.args[0]): c for c in ast.walk(TREE) if isinstance(c, ast.Call)
             and getattr(c.func, "id", None) == "DeclareLaunchArgument"}
    default = lambda name: next(ast.unparse(kw.value) for kw in decls[name].keywords
                                if kw.arg == "default_value")
    assert (default("floor_dir"), default("floor_map_id"), default("floor_index")) == ("''", "''", "'0'")


def test_finder_pcd_defaults_to_none():
    decls = {ast.literal_eval(c.args[0]): c for c in ast.walk(TREE) if isinstance(c, ast.Call)
             and getattr(c.func, "id", None) == "DeclareLaunchArgument"}
    assert next(ast.unparse(kw.value) for kw in decls["finder_pcd"].keywords
                if kw.arg == "default_value") == "''"


def test_the_finder_is_settled_after_the_localiser_and_before_any_node():
    body = next(c for c in ast.walk(TREE) if isinstance(c, ast.Call)
                and getattr(c.func, "id", None) == "LaunchDescription").args[0].elts
    names = [getattr(e.func, "id", None) for e in body]
    first_node = min(i for i, k in enumerate(names) if k in ("Node", "GroupAction"))
    opaque = [ast.unparse(e) for i, e in enumerate(body) if names[i] == "OpaqueFunction"]
    order = [k for k, src in enumerate(opaque) if "_choose_localiser" in src or "_choose_finder" in src]
    assert len(order) == 2 and "_choose_localiser" in opaque[order[0]] and "_choose_finder" in opaque[order[1]]
    assert [i for i, e in enumerate(body) if names[i] == "OpaqueFunction"
            and "_choose_finder" in ast.unparse(e)][0] < first_node
    fn = next(n for n in ast.walk(TREE) if isinstance(n, ast.FunctionDef) and n.name == "_choose_finder")
    src = ast.unparse(fn)
    assert "finder_choice" in src and "SetLaunchConfiguration('finder'" in src
    assert not any(isinstance(n, ast.Raise) for n in ast.walk(fn))   # never refuses a launch


def test_finder_choice_starts_it_only_beside_amcl_with_a_cloud():
    on, why = finder_choice("amcl", " /s/localisation_cloud.pcd ", isfile=lambda p: p == "/s/localisation_cloud.pcd")
    assert on and "/s/localisation_cloud.pcd" in why
    on, why = finder_choice("cloud", "/s/localisation_cloud.pcd", isfile=lambda p: True)
    assert not on and "localiser:=cloud" in why
    on, why = finder_choice("amcl", "", isfile=lambda p: 1 / 0)
    assert not on and "as before" in why
    on, why = finder_choice("amcl", "/gone.pcd", isfile=lambda p: False)
    assert not on and "/gone.pcd" in why
