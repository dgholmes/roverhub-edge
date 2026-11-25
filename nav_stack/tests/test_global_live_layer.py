"""The global costmap's live layers: the planner routes round what it sees live.

nav2_quad.yaml alone gives the global costmap only the planning grid, so a box
in an aisle is found by the local costmap, RPP and the collision monitor, which
stop for it, and the goal fails for lack of progress. With the obstacle cloud
on (the default under Nav2) config/obstacle_cloud.yaml adds two live layers
between the grid and inflation, and the planner's 1 Hz replan bends the path round.

What these pin, none of which needs ROS 2:

  * the layers, their order and their sources; the low band's heights and
    ranges match the local costmap's and obstacle_cloud.yaml's arithmetic,
    including the floor-visibility limit;
  * every live layer combines by maximum, and the planning grid reaches the
    costmap with no unknown cell (planning_map_to_serve) -- together the
    reason a clearing ray can no longer make never-walked space plannable;
  * the behaviour tree replans while it follows, so a new path replaces the
    old one rather than the goal aborting.

The configuration is read the way the nodes get it: nav2_quad.yaml, then the
overlay as nav.launch.py renders it (obstacle_overlay.render_overlay).
"""
import ast
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV_STACK))

from nav_stack.cloud_to_scan import (  # noqa: E402
    band_in_level_frame,
    floor_visible_from,
    lidar_height_above_floor,
)
from nav_stack.launch_checks import planning_map_to_serve  # noqa: E402
from nav_stack.obstacle_overlay import render_overlay  # noqa: E402

BASE = NAV_STACK / "config" / "nav2_quad.yaml"
OVERLAY = NAV_STACK / "config" / "obstacle_cloud.yaml"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
BT_TO_POSE = NAV_STACK / "behavior_trees" / "navigate_to_pose_no_backup.xml"

BAND_ABOVE_FLOOR = (0.05, 0.9)
LIVE_LAYERS = ("scan_obstacle_layer", "low_obstacle_layer")
MAX = 1                           # combination_method: maximum


def _yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _launch_tree():
    return ast.parse(LAUNCH.read_text(encoding="utf-8"))


def _launch_default(name):
    for call in ast.walk(_launch_tree()):
        if (isinstance(call, ast.Call) and getattr(call.func, "id", None) == "DeclareLaunchArgument"
                and ast.literal_eval(call.args[0]) == name):
            return ast.literal_eval(next(k.value for k in call.keywords if k.arg == "default_value"))
    raise AssertionError(name)


def _merge(a, b):
    """Nested dict merge, later wins, lists replaced whole (rcl's rule)."""
    out = dict(a)
    for k, v in b.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


@pytest.fixture(scope="module")
def lidar_z():
    return float(_launch_default("lidar_z"))


@pytest.fixture(scope="module")
def effective(lidar_z):
    base = _yaml(BASE)
    lidar_xy = (float(_launch_default("lidar_x")), float(_launch_default("lidar_y")))
    return _merge(base, render_overlay(base, _yaml(OVERLAY), lidar_z, lidar_xy=lidar_xy))


def _costmap(params, name):
    return params[name][name]["ros__parameters"]


@pytest.fixture(scope="module")
def glob(effective):
    return _costmap(effective, "global_costmap")


@pytest.fixture(scope="module")
def local(effective):
    return _costmap(effective, "local_costmap")


@pytest.fixture(scope="module")
def cloud(effective):
    return effective["cloud_to_scan"]["ros__parameters"]


# ---- the layers ------------------------------------------------------------------

def test_the_live_layers_sit_between_the_grid_and_inflation(glob):
    assert glob["plugins"] == ["static_layer", *LIVE_LAYERS, "inflation_layer"]
    assert glob["static_layer"]["map_topic"] == "/planning_map"


def test_the_low_layer_is_a_voxel_layer_on_the_obstacle_cloud(glob, cloud):
    layer = glob["low_obstacle_layer"]
    assert layer["plugin"] == "nav2_costmap_2d::VoxelLayer"
    assert layer["observation_sources"].split() == ["low"]
    assert layer["low"]["topic"] == cloud["obstacle_topic"] == "/obstacle_cloud"
    assert layer["low"]["data_type"] == "PointCloud2"
    assert layer["low"]["marking"] is True and layer["low"]["clearing"] is True


def test_the_scan_layer_reads_the_robots_restamped_scans_as_the_local_costmap_does(glob, local):
    layer = glob["scan_obstacle_layer"]
    assert layer["plugin"] == "nav2_costmap_2d::ObstacleLayer"
    assert layer["observation_sources"].split() == ["front", "back"]
    for src in ("front", "back"):
        same = {k: v for k, v in layer[src].items() if k != "inf_is_valid"}
        assert same == local["obstacle_layer"][src], src
        assert layer[src]["topic"].endswith("_now")      # scan_restamp's copies
        assert layer[src]["marking"] is True and layer[src]["clearing"] is True


def test_the_torso_height_scan_stays_out_of_the_global_costmap(glob):
    for name in LIVE_LAYERS:
        layer = glob[name]
        topics = {layer[s]["topic"] for s in layer["observation_sources"].split()}
        assert "/scan" not in topics, name


def test_the_global_low_layer_is_the_local_one(glob, local):
    """Same column, same heights, same ranges: the planner holds exactly what
    the controller holds, in a frame (map) where base_link is at z = 0 just as
    in odom."""
    assert glob["low_obstacle_layer"] == local["low_obstacle_layer"]


def test_every_live_layer_can_only_add_cost(glob):
    # maximum: a layer's FREE never lowers a grid cell that holds a cost. Any
    # other combination (0, overwrite) would let a clearing ray erase the grid.
    for name in LIVE_LAYERS:
        assert glob[name]["combination_method"] == MAX, name
        assert glob[name]["enabled"] is True
        assert glob[name]["footprint_clearing_enabled"] is True


# ---- heights and ranges ----------------------------------------------------------

def test_the_low_band_is_the_requirement_above_the_floor_in_map(glob, cloud):
    h = cloud["base_link_height"]
    layer = glob["low_obstacle_layer"]
    assert layer["origin_z"] == pytest.approx(-h)              # the floor, in map
    for d in (layer, layer["low"]):
        assert (d["min_obstacle_height"] + h, d["max_obstacle_height"] + h) == \
            pytest.approx(BAND_ABOVE_FLOOR)


def test_the_voxel_column_holds_the_band_and_the_lidar(glob, lidar_z):
    layer = glob["low_obstacle_layer"]
    bottom = layer["origin_z"]
    top = bottom + layer["z_voxels"] * layer["z_resolution"]
    assert bottom <= layer["min_obstacle_height"] and layer["max_obstacle_height"] <= top
    assert bottom < lidar_z < top


def test_the_low_source_takes_every_published_point_and_no_floor(effective, glob, cloud, lidar_z):
    floor = effective["cloud_to_scan"]["ros__parameters"]
    h = cloud["base_link_height"]
    level = band_in_level_frame(cloud["obstacle_lo"], cloud["obstacle_hi"], h, lidar_z)
    farthest = math.hypot(cloud["obstacle_range_max"], max(abs(z) for z in level))
    floor_at = floor_visible_from(lidar_height_above_floor(h, lidar_z),
                                  floor["floor_slope_x"], floor["floor_slope_y"])
    low = glob["low_obstacle_layer"]["low"]
    for key in ("obstacle_max_range", "raytrace_max_range"):
        assert low[key] >= farthest, key
        # A 3-D range under the floor distance bounds the horizontal one too,
        # so no floor return could be marked even if the node's cut moved.
        assert low[key] < floor_at, key


def test_the_scan_sources_windows_hold_their_frame(glob):
    # planar scans in base_footprint: every point at z = 0 in map
    layer = glob["scan_obstacle_layer"]
    assert layer["min_obstacle_height"] <= 0.0 <= layer["max_obstacle_height"]
    for src in ("front", "back"):
        s = layer[src]
        assert layer["min_obstacle_height"] <= s["min_obstacle_height"] <= 0.0
        assert 0.0 <= s["max_obstacle_height"] <= layer["max_obstacle_height"]


def test_the_plan_after_a_stop_sees_what_stopped_the_robot(glob):
    # Since 2026-11-19 the tree plans again only after following fails, and
    # first waits (RecoveryFallback's Wait). The global costmap must update
    # at least twice in that wait, so the new plan goes round the thing RPP
    # stopped for instead of straight through it again.
    wait = float(ET.parse(BT_TO_POSE).find(".//ReactiveFallback[@name='RecoveryFallback']/Wait")
                 .attrib["wait_duration"])
    assert glob["update_frequency"] * wait >= 2
    assert glob["update_frequency"] <= 5.0         # CPU: a planning-grid-sized map


# ---- the planning grid has no unknown cell for a layer to free ---------------------

def test_the_planner_still_refuses_unknown_and_the_costmap_still_tracks_it(effective, glob):
    assert effective["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] is False
    assert glob["track_unknown_space"] is True


@pytest.mark.parametrize("oc", ["auto", "true", "1"])
def test_with_live_layers_the_grid_is_served_with_unknown_as_occupied(oc):
    calls = []
    served = planning_map_to_serve("true", oc, " /maps/plan.yaml ",
                                   lambda p: calls.append(p) or "/cache/plan.unknown-occupied.yaml")
    assert served == "/cache/plan.unknown-occupied.yaml"
    assert calls == ["/maps/plan.yaml"]


@pytest.mark.parametrize("nav2, oc", [("true", "false"), ("true", "0"), ("false", "auto"),
                                      ("false", "true")])
def test_without_live_layers_the_grid_is_served_as_it_is(nav2, oc):
    def never(_):
        raise AssertionError("converted without live layers")
    assert planning_map_to_serve(nav2, oc, "/maps/plan.yaml", never) == "/maps/plan.yaml"


def test_a_bad_obstacle_cloud_value_is_refused_here_too():
    with pytest.raises(ValueError):
        planning_map_to_serve("true", "maybe", "/maps/plan.yaml", lambda p: p)


def test_the_launch_serves_the_grid_after_the_checks_and_before_any_node():
    (desc,) = [c for c in ast.walk(_launch_tree()) if isinstance(c, ast.Call)
               and getattr(c.func, "id", None) == "LaunchDescription"]
    order = []
    for e in desc.args[0].elts:
        if not isinstance(e, ast.Call):
            continue
        fn = next((k.value for k in e.keywords if k.arg == "function"), None)
        order.append(fn.id if isinstance(fn, ast.Name) else getattr(e.func, "id", None))
    first_node = min(i for i, k in enumerate(order) if k in ("Node", "GroupAction"))
    serve = order.index("_serve_planning_map")
    assert order.index("_require_planning_map") < serve < first_node
    assert order.index("_obstacle_cloud_params") < serve


# ---- the behaviour tree replans round it -------------------------------------------

def _children(el):
    return list(el)


def test_a_new_plan_after_a_stop_replaces_the_old_one():
    """The planner sits behind a GoalUpdatedController in the PipelineSequence
    (2026-11-19): it plans for a new goal, and again whenever the pipeline
    restarts after FollowPath failed -- never while the route is being
    followed (the 1 Hz replan this test used to pin swapped routes and made
    RPP turn on the spot). Both share {path}, so the new plan is what
    FollowPath follows next. Between them since 2026-11-24 the
    ControllerSelector, which picks FollowPath's controller and plans
    nothing. Since 2026-11-25 a GoalUpdater wraps the controller: the bridge
    re-sends the active goal on /goal_update when a new obstacle blocks the
    route ahead, which also replans (test_behavior_trees.py)."""
    root = ET.parse(BT_TO_POSE).getroot()
    (pipeline,) = root.iter("PipelineSequence")
    first, selector, follow = _children(pipeline)
    assert first.tag == "GoalUpdater"
    assert [c.tag for c in first] == ["GoalUpdatedController"]
    (plan,) = first.iter("ComputePathToPose")
    assert selector.tag == "ControllerSelector"
    assert follow.tag == "FollowPath"
    assert plan.attrib["path"] == follow.attrib["path"] == "{path}"


def test_a_failed_plan_or_follow_is_retried_not_the_end_of_the_goal():
    root = ET.parse(BT_TO_POSE).getroot()
    retries = {el.attrib["name"]: int(el.attrib["number_of_retries"])
               for el in root.iter("RecoveryNode")}
    # A failed follow fails the pipeline: NavigateRecovery waits and restarts
    # it, which plans again from where the robot stands.
    assert retries["ComputePathToPose"] >= 1
    assert retries["NavigateRecovery"] >= 1
    # A plan that fails because a stale live mark blocks the only way through
    # clears the global costmap -- every live mark goes, the grid is re-applied.
    services = {el.attrib["service_name"] for el in root.iter("ClearEntireCostmap")}
    assert "global_costmap/clear_entirely_global_costmap" in services


def test_a_scan_beam_that_hit_nothing_clears_the_global_layer_only(glob, local):
    # 2026-11-24: the robot's scans report no return as +inf; with
    # inf_is_valid false those beams cleared nothing, and stale marks held the
    # straight lane to Pictlab's WP1 shut (a 14.9 m plan for 4.2 m).
    for src in ("front", "back"):
        g = glob["scan_obstacle_layer"][src]
        assert g["inf_is_valid"] is True, src
        # clears to range_max (3.5) without marking there
        assert g["obstacle_max_range"] < g["raytrace_max_range"] <= 3.5, src
        # the local costmap, which decides stopping, is unchanged
        assert local["obstacle_layer"][src].get("inf_is_valid", False) is False, src
