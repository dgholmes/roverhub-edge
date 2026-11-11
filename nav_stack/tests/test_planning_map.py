"""The planner plans on the PLANNING GRID; AMCL localises on the survey map.

The office survey map is 97.7 % unknown (free cells in 3,690 patches, the
largest 4.9 m^2), so with allow_unknown false the planner can plan nothing on
it. The planning grid (tools/map_prep in the root repo) shares its frame,
origin, size and resolution, but marks free only the corridor the robot itself
walked during the survey, and occupied everything seen 0.05-0.9 m above the
floor, the structure above, no-go zones and everything outside the geofence.

So there are two map servers: `map_server` on /map for AMCL, unchanged, and
`planning_map_server` on /planning_map for the global costmap. With nav2:=true
and no planning map the launch must FAIL, never quietly plan on the
localisation map.

Like test_launch_chain.py this reads nav.launch.py as a syntax tree (it imports
launch_ros, which is not installed here). The fail-loud rule itself is a pure
function in nav_stack/launch_checks.py, so it is executed, not just read.
"""
import ast
import sys
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"

sys.path.insert(0, str(NAV_STACK))

from nav_stack.launch_checks import planning_map_problem  # noqa: E402

TREE = ast.parse(LAUNCH.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def _call_name(call):
    func = call.func
    return func.id if isinstance(func, ast.Name) else getattr(func, "attr", None)


def _calls(name):
    return [c for c in ast.walk(TREE) if isinstance(c, ast.Call) and _call_name(c) == name]


def _kw(call, key):
    for kw in call.keywords:
        if kw.arg == key:
            return kw.value
    return None


def _assigned():
    """name -> source of its value, for plain `name = ...` assignments."""
    out = {}
    for node in ast.walk(TREE):
        if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                and isinstance(node.targets[0], ast.Name):
            out[node.targets[0].id] = ast.unparse(node.value)
    return out


def _node(name):
    found = [c for c in _calls("Node")
             if isinstance(_kw(c, "name"), ast.Constant) and _kw(c, "name").value == name]
    assert len(found) == 1, name
    return found[0]


def _param_overrides(call):
    """Every dict literal in a Node's `parameters`, as key -> resolved source."""
    names = _assigned()
    out = {}
    value = _kw(call, "parameters")
    for elt in getattr(value, "elts", []):
        if isinstance(elt, ast.Dict):
            for k, v in zip(elt.keys, elt.values, strict=True):
                src = ast.unparse(v)
                out[k.value] = names.get(src, src)
    return out


def _navigation_lifecycle_list():
    for call in _calls("Node"):
        if ast.unparse(_kw(call, "name")) == "'lifecycle_manager_navigation'":
            (d,) = [e for e in _kw(call, "parameters").elts if isinstance(e, ast.Dict)]
            return ast.literal_eval(d)["node_names"]
    raise AssertionError("no lifecycle_manager_navigation")


def _localisation_lifecycle_list():
    for call in _calls("Node"):
        if ast.unparse(_kw(call, "name")) == "'lifecycle_manager_localization'":
            (d,) = [e for e in _kw(call, "parameters").elts if isinstance(e, ast.Dict)]
            return ast.literal_eval(d)["node_names"]
    raise AssertionError("no lifecycle_manager_localization")


# ---- the second map server ---------------------------------------------------

def test_the_planning_map_server_is_a_map_server_reading_the_planning_map():
    node = _node("planning_map_server")
    assert ast.literal_eval(_kw(node, "package")) == "nav2_map_server"
    assert ast.literal_eval(_kw(node, "executable")) == "map_server"
    # The planning map as served: the grid itself, or with the obstacle cloud
    # on its unknown-as-occupied copy (tests/test_global_live_layer.py).
    assert _param_overrides(node)["yaml_filename"] == "LaunchConfiguration('planning_map_served')"
    (serve,) = [f for f in ast.walk(TREE)
                if isinstance(f, ast.FunctionDef) and f.name == "_serve_planning_map"]
    src = ast.unparse(serve)
    assert "LaunchConfiguration('planning_map').perform(context)" in src
    assert "SetLaunchConfiguration('planning_map_served'" in src


def test_the_planning_map_server_publishes_planning_map(params):
    p = params["planning_map_server"]["ros__parameters"]
    assert p["topic_name"] == "planning_map"
    assert p["frame_id"] == "map"     # same frame as the localisation map


def test_the_planning_map_server_starts_before_the_planner():
    names = _navigation_lifecycle_list()
    assert "planning_map_server" in names
    assert names.index("planning_map_server") < names.index("planner_server")


def test_the_planning_map_server_is_only_launched_with_nav2():
    # It sits in the nav2 GroupAction, so nav2:=false neither needs nor starts it.
    groups = _calls("GroupAction")
    assert len(groups) == 1
    inside = [c for c in ast.walk(groups[0]) if isinstance(c, ast.Call) and _call_name(c) == "Node"]
    assert _node("planning_map_server") in inside


def test_the_global_costmap_plans_on_the_planning_map(params):
    gc = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert gc["static_layer"]["map_topic"] == "/planning_map"
    # Costmap-level too: which of the two a given Humble build reads is
    # uncertain, and both pointing at /planning_map removes the question.
    assert gc["map_topic"] == "/planning_map"
    assert gc["static_layer"]["map_subscribe_transient_local"] is True


def test_amcl_and_its_map_server_stay_on_map(params):
    node = _node("map_server")
    assert _param_overrides(node)["yaml_filename"] == "LaunchConfiguration('map')"
    assert params["map_server"]["ros__parameters"].get("topic_name", "map") == "map"
    assert params["amcl"]["ros__parameters"].get("map_topic", "map").lstrip("/") == "map"
    assert _localisation_lifecycle_list() == ["map_server", "amcl"]


def test_nothing_else_publishes_planning_map(params):
    publishers = [section for section, body in params.items()
                  if isinstance(body, dict)
                  and body.get("ros__parameters", {}).get("topic_name", "").lstrip("/") == "planning_map"]
    assert publishers == ["planning_map_server"]
    for call in _calls("Node"):
        remaps = _kw(call, "remappings")
        for pair in (ast.literal_eval(remaps) if remaps is not None else []):
            assert pair[1].lstrip("/") != "planning_map", ast.unparse(_kw(call, "name"))


# ---- nav2:=true with no planning map fails loudly ----------------------------

def test_planning_map_is_declared_with_no_usable_default():
    (decl,) = [c for c in _calls("DeclareLaunchArgument")
               if ast.literal_eval(c.args[0]) == "planning_map"]
    # Empty, never the localisation map: the check below refuses it under nav2.
    assert ast.literal_eval(_kw(decl, "default_value")) == ""


def test_the_launch_checks_the_planning_map_before_starting_any_node():
    body = None
    for call in _calls("LaunchDescription"):
        body = call.args[0].elts
    kinds = [_call_name(e) for e in body]
    first_node = min(i for i, k in enumerate(kinds) if k in ("Node", "GroupAction"))
    checks = [i for i, e in enumerate(body)
              if _call_name(e) == "OpaqueFunction" and "planning_map" in ast.unparse(e)]
    assert checks and checks[0] < first_node
    assert "planning_map_problem" in LAUNCH.read_text(encoding="utf-8")


@pytest.mark.parametrize("nav2", ["true", "True", "1"])
def test_nav2_without_a_planning_map_is_refused_and_names_the_tool(nav2):
    problem = planning_map_problem(nav2, "", isfile=lambda p: True)
    assert problem and "planning_grid.py" in problem and "planning_map:=" in problem


def test_nav2_with_a_missing_planning_map_file_is_refused():
    problem = planning_map_problem("true", "/no/such.yaml", isfile=lambda p: False)
    assert problem and "/no/such.yaml" in problem


def test_an_unrecognised_nav2_value_still_requires_a_planning_map():
    # Fail safe: only an explicit false lets the planning map be absent.
    assert planning_map_problem("yes", "", isfile=lambda p: True)


@pytest.mark.parametrize("nav2", ["false", "False", "0"])
def test_localisation_only_needs_no_planning_map(nav2):
    assert planning_map_problem(nav2, "", isfile=lambda p: False) is None


def test_nav2_with_a_planning_map_is_accepted():
    assert planning_map_problem("true", "/maps/plan.yaml", isfile=lambda p: True) is None
