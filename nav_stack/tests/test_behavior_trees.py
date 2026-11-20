"""No recovery may drive the robot backwards (final review M3).

Reverse has never been measured on this robot, the rear costmap is fed only by
/back_scan (3.5 m, 74 degrees), and the stopping distance is most of a metre.
Nav2's stock behaviour trees end their recovery round-robin with BackUp, so
dropping the `backup` plugin alone is not enough: bt_navigator must load trees
that never ask for it, and the velocity smoother must refuse a negative x.

The launch file cannot be executed off the robot, so it is read as a syntax
tree, as test_launch_chain.py does.
"""
import ast
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SETUP = NAV_STACK / "setup.py"
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"
BT_DIR = NAV_STACK / "behavior_trees"
TREES = {
    "default_nav_to_pose_bt_xml": "navigate_to_pose_no_backup.xml",
    "default_nav_through_poses_bt_xml": "navigate_through_poses_no_backup.xml",
}
# BT action nodes that are served by behavior_server, and the plugin each needs.
BEHAVIOR_NODES = {"Spin": "spin", "BackUp": "backup", "Wait": "wait", "DriveOnHeading": "drive_on_heading"}


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def _tags(path):
    return {el.tag for el in ET.parse(path).iter()}


@pytest.mark.parametrize("name", sorted(TREES.values()))
def test_the_trees_exist_and_never_back_up(name):
    tags = _tags(BT_DIR / name)
    assert "BehaviorTree" in tags
    assert "BackUp" not in tags
    # DriveOnHeading can drive backwards too, and is not served here.
    assert "DriveOnHeading" not in tags


@pytest.mark.parametrize("name", sorted(TREES.values()))
def test_every_behavior_the_trees_call_is_a_loaded_plugin(name, params):
    # A tree calling a behavior with no server fails to load at bt_navigator's
    # activation, and Nav2 would never come up.
    plugins = set(params["behavior_server"]["ros__parameters"]["behavior_plugins"])
    for tag in _tags(BT_DIR / name) & set(BEHAVIOR_NODES):
        assert BEHAVIOR_NODES[tag] in plugins, tag


@pytest.mark.parametrize("name", sorted(TREES.values()))
def test_the_trees_use_the_configured_planner_and_controller(name, params):
    planners = set(params["planner_server"]["ros__parameters"]["planner_plugins"])
    controllers = set(params["controller_server"]["ros__parameters"]["controller_plugins"])
    for el in ET.parse(BT_DIR / name).iter():
        if "planner_id" in el.attrib:
            assert el.attrib["planner_id"] in planners
        if "controller_id" in el.attrib:
            assert el.attrib["controller_id"] in controllers


def test_the_backup_behavior_is_not_loaded(params):
    b = params["behavior_server"]["ros__parameters"]
    assert "backup" not in b["behavior_plugins"]
    assert "backup" not in b
    assert not any(isinstance(v, dict) and v.get("plugin") == "nav2_behaviors/BackUp" for v in b.values())


def test_the_velocity_smoother_never_commands_reverse(params):
    sm = params["velocity_smoother"]["ros__parameters"]
    assert sm["min_velocity"][0] == 0.0


def _bt_navigator_parameter_keys():
    """Keys of the dict literals in bt_navigator's `parameters=[...]`."""
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    for call in ast.walk(tree):
        if not (isinstance(call, ast.Call) and getattr(call.func, "id", None) == "Node"):
            continue
        kws = {kw.arg: kw.value for kw in call.keywords}
        if getattr(kws.get("executable"), "value", None) != "bt_navigator":
            continue
        keys = {}
        for item in getattr(kws.get("parameters"), "elts", []):
            if isinstance(item, ast.Dict):
                for k, v in zip(item.keys, item.values, strict=True):
                    keys[k.value] = ast.unparse(v)
        return keys
    raise AssertionError("bt_navigator is not launched")


def test_bt_navigator_is_given_both_backup_free_trees():
    keys = _bt_navigator_parameter_keys()
    for param in TREES:
        assert param in keys, param
    source = LAUNCH.read_text(encoding="utf-8")
    for filename in TREES.values():
        assert filename in source


def test_the_trees_are_installed():
    source = SETUP.read_text(encoding="utf-8")
    assert '"/behavior_trees"' in source
    for filename in TREES.values():
        assert f"behavior_trees/{filename}" in source


# ---- 2026-11-19: plan once, keep the route, smooth it, no spin -----------------------------
#
# Morning: the stock 1 Hz replan handed one walk 38 new paths, and 9 of 9 spin
# recoveries failed. Afternoon: replanning only when IsPathValid failed still
# replanned about once a second (27 and 39 plans in 36 s and 49 s walks) --
# this Humble build's check counts inscribed cost as blocked along the whole
# path, and the office aisles keep live marks within 0.21 m of it. Now the
# tree plans once per goal and again only after following fails.

TO_POSE = BT_DIR / TREES["default_nav_to_pose_bt_xml"]

# Every tag the trees may use, as BehaviorTree.CPP v3 and Nav2 Humble 1.1.20
# (rover-jetson's bt_navigator default plugin list, read 2026-11-19) know them.
# A misspelt node fails bt_navigator at activation and Nav2 never comes up.
KNOWN_TAGS = {
    "root", "BehaviorTree", "RecoveryNode", "PipelineSequence", "RateController", "Fallback",
    "ReactiveSequence", "ReactiveFallback", "Sequence", "Inverter", "ForceSuccess", "RoundRobin",
    "GoalUpdatedController", "GlobalUpdatedGoal", "GoalUpdated", "ComputePathToPose",
    "ComputePathThroughPoses", "RemovePassedGoals", "SmoothPath", "FollowPath",
    "ClearEntireCostmap", "Wait",
}


def _parents(root):
    return {child: parent for parent in root.iter() for child in parent}


def _ancestors(el, parent):
    while el in parent:
        el = parent[el]
        yield el


@pytest.mark.parametrize("name", sorted(TREES.values()))
def test_the_trees_use_only_known_nodes_and_never_spin(name):
    tags = _tags(BT_DIR / name)
    assert tags <= KNOWN_TAGS, tags - KNOWN_TAGS
    assert "Spin" not in tags


def test_spin_is_not_loaded(params):
    b = params["behavior_server"]["ros__parameters"]
    assert b["behavior_plugins"] == ["wait"]
    assert "spin" not in b


def test_the_route_is_planned_once_per_goal_and_after_a_failure_only():
    root = ET.parse(TO_POSE).getroot()
    parent = _parents(root)
    (compute,) = root.iter("ComputePathToPose")
    above = [a.tag for a in _ancestors(compute, parent)]
    # GoalUpdatedController ticks its child for a new goal, and again when
    # the pipeline restarts after a failure; never on a timer.
    assert "GoalUpdatedController" in above
    assert "RateController" not in above
    assert above.index("GoalUpdatedController") < above.index("PipelineSequence")
    tags = _tags(TO_POSE)
    # Neither of the checks that replanned every second.
    assert "IsPathValid" not in tags
    assert "PathExpiringTimer" not in tags
    # FollowPath follows the pipeline's {path}, with no retry of its own: a
    # failure goes straight to recovery and a new plan.
    (follow,) = root.iter("FollowPath")
    assert parent[follow].tag == "PipelineSequence"
    assert follow.attrib["path"] == compute.attrib["path"] == "{path}"


def test_every_new_path_is_smoothed_and_a_smoother_failure_is_not_a_plan_failure(params):
    root = ET.parse(TO_POSE).getroot()
    parent = _parents(root)
    (smooth,) = root.iter("SmoothPath")
    assert parent[smooth].tag == "ForceSuccess"
    seq = parent[parent[smooth]]
    assert [c.tag for c in seq] == ["ComputePathToPose", "ForceSuccess"]
    assert smooth.attrib["unsmoothed_path"] == smooth.attrib["smoothed_path"] == "{path}"
    sm = params["smoother_server"]["ros__parameters"]
    assert smooth.attrib["smoother_id"] in sm["smoother_plugins"]
    assert sm[smooth.attrib["smoother_id"]]["plugin"] == "nav2_smoother::SimpleSmoother"
    assert sm["costmap_topic"] == "global_costmap/costmap_raw"
    assert float(smooth.attrib["max_smoothing_duration"]) <= 1.0


def test_the_smoother_server_is_launched_and_managed():
    source = LAUNCH.read_text(encoding="utf-8")
    assert 'executable="smoother_server"' in source
    assert '"smoother_server",' in source   # in the lifecycle manager's node_names


def test_recovery_waits_for_marks_to_expire_and_clears_nothing():
    from nav_stack.obstacle_overlay import MARK_LIFETIME_S

    root = ET.parse(TO_POSE).getroot()
    recovery = root.find(".//ReactiveFallback[@name='RecoveryFallback']")
    assert [c.tag for c in recovery] == ["GoalUpdated", "Wait"]
    assert float(recovery[1].attrib["wait_duration"]) == MARK_LIFETIME_S["local_costmap"]
    # Only a failed PLAN clears (the global costmap, once); a clear in the
    # follow path would erase the obstacle the robot just stopped for.
    clears = list(root.iter("ClearEntireCostmap"))
    assert [c.attrib["service_name"] for c in clears] == \
        ["global_costmap/clear_entirely_global_costmap"]
    parent = _parents(root)
    assert parent[clears[0]].attrib.get("name") == "ComputePathToPose"
