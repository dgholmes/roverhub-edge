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
    root = ET.parse(BT_DIR / name).getroot()
    # FollowPath's controller comes from the ControllerSelector (2026-11-24):
    # its default is the controller every stack has.
    selected = {sel.attrib["selected_controller"]: sel.attrib["default_controller"]
                for sel in root.iter("ControllerSelector")}
    for el in root.iter():
        if "planner_id" in el.attrib:
            assert el.attrib["planner_id"] in planners
        if "controller_id" in el.attrib:
            cid = selected.get(el.attrib["controller_id"], el.attrib["controller_id"])
            assert cid in controllers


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
    # nav2_controller_selector_bt_node: in bt_navigator's default
    # plugin_lib_names on rover-jetson (ros2 param get, 2026-11-24), and
    # /opt/ros/humble/lib/libnav2_controller_selector_bt_node.so is installed.
    "ControllerSelector",
    # nav2_goal_updater_node_bt_node (2026-11-25): also in Humble 1.1.20's
    # default plugin_lib_names (bt_navigator.cpp at tag 1.1.20), which
    # nav2_quad.yaml does not override.
    "GoalUpdater",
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


# ---- 2026-11-24: the controller is chosen live, by the bridge ------------------------------
#
# The 19:34 Pictlab run that day, with reverse and strafe in the one
# controller, crabbed on 33-68 % of every leg and backed for 17 s with nothing
# tight in the way. Now FollowPath walks forwards and FollowPathTight (loaded
# only with reverse or strafe on) has the moves; the bridge switches between
# them on /controller_selector while a goal runs (nav_stack/tight_controller.py).

def _selector_and_follow(root):
    (selector,) = root.iter("ControllerSelector")
    (follow,) = root.iter("FollowPath")
    return selector, follow


@pytest.mark.parametrize("name", sorted(TREES.values()))
def test_followpath_takes_its_controller_from_the_selector(name):
    from nav_stack.tight_controller import NORMAL, SELECTOR_TOPIC

    root = ET.parse(BT_DIR / name).getroot()
    selector, follow = _selector_and_follow(root)
    # The contract with the bridge: this topic, and with no message ever
    # received the forward controller -- which every stack loads, so the tree
    # works with nothing publishing.
    assert selector.attrib["topic_name"] == SELECTOR_TOPIC == "/controller_selector"
    assert selector.attrib["default_controller"] == NORMAL == "FollowPath"
    key = selector.attrib["selected_controller"]
    assert key.startswith("{") and key.endswith("}")
    assert follow.attrib["controller_id"] == key


@pytest.mark.parametrize("name", sorted(TREES.values()))
def test_the_selector_is_ticked_on_every_cycle_while_followpath_runs(name):
    """Humble's FollowPath switches controller only when its controller_id
    input changes while it runs (on_wait_for_result -> a new goal, which the
    controller server takes as a preemption). That input changes only when
    the selector is ticked, so the selector must sit in the PipelineSequence
    BEFORE the branch holding FollowPath: the pipeline re-ticks earlier
    children every cycle; a RecoveryNode or Sequence would not."""
    root = ET.parse(BT_DIR / name).getroot()
    parent = _parents(root)
    selector, follow = _selector_and_follow(root)
    pipeline = parent[selector]
    assert pipeline.tag == "PipelineSequence"
    children = list(pipeline)
    branch = follow
    while parent[branch] is not pipeline:
        branch = parent[branch]
    assert children.index(selector) < children.index(branch)
    # Between them nothing that could hold the tick back.
    assert children.index(branch) == children.index(selector) + 1


def test_bt_navigator_loads_the_selector_node(params):
    """nav2_quad.yaml does not set bt_navigator's plugin_lib_names, so Humble
    1.1.20's default list applies, which has nav2_controller_selector_bt_node
    (bt_navigator.cpp at tag 1.1.20; read live on rover-jetson 2026-11-24).
    Setting the list REPLACES the default: if it is ever set, it must name
    the selector, or bt_navigator fails to load the trees at activation."""
    bt = params["bt_navigator"]["ros__parameters"]
    if "plugin_lib_names" in bt:
        assert "nav2_controller_selector_bt_node" in bt["plugin_lib_names"]


# ---- 2026-11-25: re-plan when a REAL obstacle blocks the route ahead -----------------------
#
# The 11:15 Pictlab run (rover-jetson, edge a14690b): the obstacles the robot
# ended nose-to-nose with were on the global costmap 6-40 s earlier, 1.5-2.5 m
# away, but the tree plans once per goal -- in 49 of 108 snapshots the route
# ahead ran through a blocked cell for 10-23 s before a replan. The bridge's
# relay now checks the route against LETHAL cells (robot_bridge/route_check.py)
# and re-sends the active goal, freshly stamped, on /goal_update; GoalUpdater
# writes it into {goal}, and GoalUpdatedController replans from where the
# robot stands.

def test_a_goal_update_from_the_bridge_replans_from_where_the_robot_stands():
    root = ET.parse(TO_POSE).getroot()
    parent = _parents(root)
    (updater,) = root.iter("GoalUpdater")
    (controller,) = root.iter("GoalUpdatedController")
    # GoalUpdater wraps the controller directly, and both read and write the
    # one {goal}: a newer-stamped update replaces it, and the controller sees
    # the change on the same tick.
    assert list(updater) == [controller]
    assert updater.attrib == {"input_goal": "{goal}", "output_goal": "{goal}"}
    (compute,) = root.iter("ComputePathToPose")
    assert compute.attrib["goal"] == "{goal}"
    # In the PipelineSequence's first place, as the controller was: re-ticked
    # every cycle while FollowPath runs, so an update lands mid-walk.
    pipeline = parent[updater]
    assert pipeline.tag == "PipelineSequence"
    assert list(pipeline).index(updater) == 0
    # Still no periodic replan and no IsPathValid (item 1 of the tree's comment).
    above = [a.tag for a in _ancestors(compute, parent)]
    assert above[:4] == ["Sequence", "RecoveryNode", "GoalUpdatedController", "GoalUpdater"]
    assert "RateController" not in above


def test_the_update_topic_is_humbles_default_goal_update(params):
    """GoalUpdater reads its topic from the ROS parameter goal_updater_topic,
    default "goal_update" -> /goal_update, the topic robot_bridge's nav relay
    publishes on. Setting it anywhere would silently disconnect the two."""
    bt = params["bt_navigator"]["ros__parameters"]
    assert "goal_updater_topic" not in bt
    # Nor in the launch file's own parameters for bt_navigator.
    assert "goal_updater_topic" not in _bt_navigator_parameter_keys()
    # GoalUpdater has no topic port in Humble 1.1.20, only input_goal and
    # output_goal (an unknown attribute fails the tree at activation).
    for name in TREES.values():
        for el in ET.parse(BT_DIR / name).getroot().iter("GoalUpdater"):
            assert set(el.attrib) == {"input_goal", "output_goal"}


def test_bt_navigator_loads_the_goal_updater_node(params):
    bt = params["bt_navigator"]["ros__parameters"]
    if "plugin_lib_names" in bt:
        assert "nav2_goal_updater_node_bt_node" in bt["plugin_lib_names"]


def test_the_through_poses_tree_has_no_goal_updater():
    # Missions send one NavigateToPose per leg; the bridge's update is a
    # NavigateToPose goal, and Humble's GoalUpdater cannot update {goals}.
    through = BT_DIR / TREES["default_nav_through_poses_bt_xml"]
    assert "GoalUpdater" not in _tags(through)
    assert "NavigateToPose per leg" in through.read_text(encoding="utf-8")


def test_the_tree_documents_the_stamp_rule():
    # GoalUpdater keeps its last message forever: a new goal must be stamped
    # newer than any update, or the old update would replace it.
    text = TO_POSE.read_text(encoding="utf-8")
    assert "THE STAMP RULE" in text
    assert "STRICTLY NEWER" in text
    assert "/goal_update" in text


def test_guide_15_describes_the_reroute_and_its_stamp_rule():
    guide = (NAV_STACK.parent / "docs" / "guides"
             / "15-nav2-localisation-and-tap-to-walk.md").read_text(encoding="utf-8")
    assert "### 7.8 Re-route early, tight mode only when tight, reverse last (2026-11-25)" in guide
    assert "/goal_update" in guide and "strictly newer" in guide
    assert "asking for a new route" in guide
