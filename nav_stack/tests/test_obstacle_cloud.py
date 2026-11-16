"""The obstacle cloud: a live 0.05-0.9 m band, ON by default whenever Nav2 runs.

What these pin, none of which needs ROS 2:

  * OFF changes nothing. obstacle_cloud:=false loads nav2_quad.yaml a second
    time instead of the overlay, so the effective parameters are exactly
    nav2_quad.yaml's; the node's own default is off too. The launch default is
    `auto`: on with nav2, off without.
  * ON adds one separate voxel layer to the local costmap that marks AND
    clears, before inflation. (The global costmap's live layers are pinned in
    tests/test_global_live_layer.py.)
  * The height arithmetic. The node cuts the band in livox_level (origin at the
    lidar); the costmap compares heights in odom (origin at base_link, z = 0,
    odom_tf.py). Both must describe 0.05-0.9 m above the floor, from one
    placeholder (base_link_height) and one launch argument (lidar_z) -- and
    base_link_height is the ONLY place to change: the costmaps' derived
    heights are rendered from it at launch (obstacle_overlay.py), never
    written in the overlay.
  * The slicer itself: band, range, one point per voxel, a hard cap.

Every number is read from config/obstacle_cloud.yaml (as the launch renders
it), nav2_quad.yaml and the launch file's syntax tree, never written twice
here except the requirement itself (0.05-0.9 m) and the one measured height
(lidar 0.445 m, from the office survey's track, 2026-11-11).
"""
import ast
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV_STACK))

from nav_stack.cloud_to_scan import (  # noqa: E402
    FLOAT32,
    OBSTACLE_PARAMS,
    XYZ_POINT_STEP,
    band_in_level_frame,
    band_in_odom,
    cloud_to_scan,
    floor_visible_from,
    level_points,
    level_rotation,
    lidar_height_above_floor,
    obstacle_config_problem,
    obstacle_points,
    xyz_from_pointcloud2,
    xyz_pointcloud2_data,
)
from nav_stack.launch_checks import obstacle_cloud_enabled  # noqa: E402
from nav_stack.obstacle_overlay import (  # noqa: E402
    DERIVED_LAYER_KEYS,
    DERIVED_SOURCE_KEYS,
    cloud_layers,
    render_overlay,
    write_rendered_overlay,
)

BASE = NAV_STACK / "config" / "nav2_quad.yaml"
OVERLAY = NAV_STACK / "config" / "obstacle_cloud.yaml"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"
SETUP = NAV_STACK / "setup.py"

# The requirement, and the one measured height the placeholders must agree with.
BAND_ABOVE_FLOOR = (0.05, 0.9)
# From the office survey's FAST-LIO2 track against the fitted floor plane,
# 2026-11-11: 0.445 m on average over 134 m of walking (0.59 m at the start).
# Not yet tape-measured. Was 0.75 ("about 0.75 m standing"), which put the
# floor inside the band.
LIDAR_HEIGHT_STANDING = 0.445
LIDAR_HEIGHT_TOLERANCE = 0.05
# The footprint's circumscribed radius from base_link: the 0.76 x 0.372 m body
# (Dobot's spec; nav2_quad.yaml's footprint since 2026-11-12, was 0.65 x 0.35).
CIRCUMSCRIBED = math.hypot(0.38, 0.186)
# How far inside the floor-visible distance (configured height, walking tilt)
# the band's range must stop. Only the FALLBACK -- a cloud with no fitted
# floor -- relies on it; 0.25 m is ~1.5 deg of extra nose-down pitch at a
# 0.45 m lidar. (It was 0.5 m when the range was the only defence.)
FLOOR_MARGIN = 0.25
VOXEL_LAYER_MAX_Z_VOXELS = 16    # VoxelLayer packs a column into one uint32


def _yaml(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _flatten(tree, prefix=""):
    """{dotted.parameter: value}, the way rcl reads a params file: nested
    maps become dotted names, lists are values (and replace, never merge)."""
    out = {}
    for key, value in tree.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            out.update(_flatten(value, name + "."))
        else:
            out[name] = value
    return out


def _effective(*files):
    """Several params files (paths or already-loaded dicts) loaded in order,
    later values winning -- what `parameters=[a, b]` in a launch file gives a
    node."""
    merged = {}
    for f in files:
        merged.update(_flatten(f if isinstance(f, dict) else _yaml(f)))
    return merged


def _rendered(lidar_z=None):
    """The overlay as nav.launch.py renders it before any node starts."""
    if lidar_z is None:
        lidar_z = float(_launch_defaults()["lidar_z"])
    return render_overlay(_yaml(BASE), _yaml(OVERLAY), lidar_z)


def _section(flat, prefix):
    return {k[len(prefix):]: v for k, v in flat.items() if k.startswith(prefix)}


LOCAL = "local_costmap.local_costmap.ros__parameters."
GLOBAL = "global_costmap.global_costmap.ros__parameters."
C2S = "cloud_to_scan.ros__parameters."


def _launch_tree():
    return ast.parse(LAUNCH.read_text(encoding="utf-8"))


def _calls(tree, name):
    for call in ast.walk(tree):
        if isinstance(call, ast.Call):
            f = call.func
            if (f.id if isinstance(f, ast.Name) else getattr(f, "attr", None)) == name:
                yield call


def _kw(call, arg):
    return next((k.value for k in call.keywords if k.arg == arg), None)


def _launch_defaults():
    out = {}
    for call in _calls(_launch_tree(), "DeclareLaunchArgument"):
        name = ast.literal_eval(call.args[0])
        default = _kw(call, "default_value")
        out[name] = None if default is None else ast.literal_eval(default)
    return out


def _node(executable):
    (node,) = [c for c in _calls(_launch_tree(), "Node")
               if isinstance(_kw(c, "executable"), ast.Constant)
               and _kw(c, "executable").value == executable]
    return node


def _launch_configs_in(node_ast):
    return {ast.literal_eval(c.args[0]) for c in _calls(node_ast, "LaunchConfiguration")}


@pytest.fixture(scope="module")
def on():
    return _effective(BASE, _rendered())


@pytest.fixture(scope="module")
def heights(on):
    h = float(on[C2S + "base_link_height"])
    lidar_z = float(_launch_defaults()["lidar_z"])
    lo, hi = float(on[C2S + "obstacle_lo"]), float(on[C2S + "obstacle_hi"])
    return SimpleNamespace(h=h, lidar_z=lidar_z, lo=lo, hi=hi,
                           odom=band_in_odom(lo, hi, h),
                           level=band_in_level_frame(lo, hi, h, lidar_z))


# ---- OFF is today's stack ---------------------------------------------------

def test_the_launch_argument_defaults_to_auto_which_is_on_with_nav2():
    assert _launch_defaults()["obstacle_cloud"] == "auto"
    assert obstacle_cloud_enabled("auto", "true") is True
    assert obstacle_cloud_enabled(" AUTO ", "1") is True
    # without Nav2 nothing reads it
    assert obstacle_cloud_enabled("auto", "false") is False
    assert obstacle_cloud_enabled("auto", "0") is False


def test_the_node_defaults_to_off():
    assert OBSTACLE_PARAMS["obstacle_cloud"] is False
    assert not _yaml(BASE)["cloud_to_scan"]["ros__parameters"].get("obstacle_cloud", False)


def test_off_loads_the_base_file_again_so_nothing_changes():
    for off in ("false", "False", " 0 "):
        for nav2 in ("true", "false"):
            assert obstacle_cloud_enabled(off, nav2) is False
    assert _effective(BASE, BASE) == _effective(BASE)
    src = LAUNCH.read_text(encoding="utf-8")
    assert '"obstacle_cloud_params", base)' in src


def test_the_base_file_alone_has_no_low_layer():
    local = _section(_effective(BASE), LOCAL)
    assert local["plugins"] == ["obstacle_layer", "inflation_layer"]
    assert not any(k.startswith("low_obstacle_layer.") for k in local)


@pytest.mark.parametrize("value", ["true", "TRUE", "1"])
def test_true_forces_it_on_even_without_nav2(value):
    assert obstacle_cloud_enabled(value, "true") is True
    assert obstacle_cloud_enabled(value, "false") is True


@pytest.mark.parametrize("value", ["", "yes", "ture", "on", "2", "automatic"])
def test_anything_else_refuses_the_launch(value):
    with pytest.raises(ValueError, match="obstacle_cloud"):
        obstacle_cloud_enabled(value, "true")


def test_on_loads_the_rendered_overlay_written_to_disk(tmp_path):
    path = write_rendered_overlay(BASE, OVERLAY, 0.25, tmp_path)
    assert Path(path).parent == tmp_path.resolve()
    assert _yaml(Path(path)) == _rendered(0.25)


# ---- ON adds exactly one layer, locally -------------------------------------

def test_on_adds_a_voxel_layer_before_inflation(on):
    local = _section(on, LOCAL)
    assert local["plugins"] == ["obstacle_layer", "low_obstacle_layer", "inflation_layer"]
    assert local["low_obstacle_layer.plugin"] == "nav2_costmap_2d::VoxelLayer"
    assert local["low_obstacle_layer.enabled"] is True


def test_the_source_marks_and_clears_from_the_nodes_topic(on):
    layer = _section(on, LOCAL + "low_obstacle_layer.")
    assert layer["observation_sources"].split() == ["low"]
    assert layer["low.topic"] == on[C2S + "obstacle_topic"] == "/obstacle_cloud"
    assert layer["low.data_type"] == "PointCloud2"
    assert layer["low.marking"] is True
    assert layer["low.clearing"] is True


def test_on_leaves_every_existing_local_parameter_alone(on):
    base = _section(_effective(BASE), LOCAL)
    local = _section(on, LOCAL)
    for key, value in base.items():
        if key != "plugins":
            assert local[key] == value, key


def test_off_leaves_the_global_costmap_without_a_live_obstacle_layer():
    glob = _section(_effective(BASE), GLOBAL)
    assert glob["plugins"] == ["static_layer", "inflation_layer"]
    plugins = {v for k, v in glob.items() if k.endswith(".plugin")}
    assert not plugins & {"nav2_costmap_2d::ObstacleLayer", "nav2_costmap_2d::VoxelLayer"}


def test_on_leaves_every_existing_global_parameter_alone_but_the_list_and_rate(on):
    base = _section(_effective(BASE), GLOBAL)
    glob = _section(on, GLOBAL)
    for key, value in base.items():
        if key not in ("plugins", "update_frequency"):
            assert glob[key] == value, key


def test_on_leaves_the_existing_scan_source_amcl_and_monitor_alone(on):
    base = _effective(BASE)
    for prefix in (LOCAL + "obstacle_layer.", "amcl.", "collision_monitor.",
                   "planning_map_server.", C2S):
        before = _section(base, prefix)
        after = _section(on, prefix)
        if prefix == C2S:   # the overlay only ADDS the obstacle parameters
            assert {k: after[k] for k in before} == before
            assert set(after) - set(before) <= set(OBSTACLE_PARAMS)
        else:
            assert after == before, prefix


def test_the_overlay_touches_nothing_else():
    assert set(_yaml(OVERLAY)) == {"cloud_to_scan", "local_costmap", "global_costmap"}


# ---- base_link_height is the one place to change ------------------------------

def test_the_overlay_never_writes_a_derived_height():
    overlay = _yaml(OVERLAY)
    layers = list(cloud_layers(overlay, "/obstacle_cloud"))
    assert {c for c, *_ in layers} == {"local_costmap", "global_costmap"}
    for costmap, name, layer, src in layers:
        for key in DERIVED_LAYER_KEYS:
            assert key not in layer, f"{costmap}.{name}.{key}"
        for key in DERIVED_SOURCE_KEYS:
            assert key not in layer[src], f"{costmap}.{name}.{src}.{key}"


def test_a_derived_height_written_in_the_overlay_refuses_the_launch():
    overlay = _yaml(OVERLAY)
    overlay["global_costmap"]["global_costmap"]["ros__parameters"][
        "low_obstacle_layer"]["origin_z"] = -0.5
    with pytest.raises(ValueError, match="base_link_height"):
        render_overlay(_yaml(BASE), overlay, 0.25)


@pytest.mark.parametrize("h", [0.15, 0.20, 0.30])
def test_changing_base_link_height_alone_moves_every_costmap_band(h):
    overlay = _yaml(OVERLAY)
    overlay["cloud_to_scan"]["ros__parameters"]["base_link_height"] = h
    lidar_z = LIDAR_HEIGHT_STANDING - h          # what the launch would be given
    rendered = render_overlay(_yaml(BASE), overlay, lidar_z)
    for _c, _n, layer, src in cloud_layers(rendered, "/obstacle_cloud"):
        assert layer["origin_z"] == pytest.approx(-h)
        for d in (layer, layer[src]):
            assert d["min_obstacle_height"] + h == pytest.approx(BAND_ABOVE_FLOOR[0])
            assert d["max_obstacle_height"] + h == pytest.approx(BAND_ABOVE_FLOOR[1])


@pytest.mark.parametrize("h, lidar_z", [(1.2, 0.25),     # column top 0.24: lidar outside
                                        (0.5, 0.60),     # lidar above the column
                                        (math.nan, 0.25)])
def test_a_height_pair_no_costmap_could_use_refuses_the_launch(h, lidar_z):
    overlay = _yaml(OVERLAY)
    overlay["cloud_to_scan"]["ros__parameters"]["base_link_height"] = h
    with pytest.raises(ValueError):
        render_overlay(_yaml(BASE), overlay, lidar_z)


def test_a_source_short_of_the_farthest_point_refuses_the_launch():
    overlay = _yaml(OVERLAY)
    overlay["local_costmap"]["local_costmap"]["ros__parameters"][
        "low_obstacle_layer"]["low"]["raytrace_max_range"] = 1.5
    with pytest.raises(ValueError, match="farthest"):
        render_overlay(_yaml(BASE), overlay, 0.25)


# ---- the height arithmetic ---------------------------------------------------

def test_the_band_is_the_requirement(heights):
    assert (heights.lo, heights.hi) == BAND_ABOVE_FLOOR


def test_the_costmap_band_is_the_band_in_odom(on, heights):
    layer = _section(on, LOCAL + "low_obstacle_layer.")
    lo, hi = heights.odom
    for prefix in ("", "low."):
        assert layer[prefix + "min_obstacle_height"] == pytest.approx(lo)
        assert layer[prefix + "max_obstacle_height"] == pytest.approx(hi)
    # ...which is 0.05-0.9 m above a floor at z = -base_link_height
    assert (lo + heights.h, hi + heights.h) == pytest.approx(BAND_ABOVE_FLOOR)


def test_the_node_band_lands_on_the_same_heights_after_the_tf(heights):
    # livox_level -> base_link adds lidar_z (static TF, no rotation);
    # base_link -> odom adds 0 (odom_tf is planar). So level z + lidar_z = odom z.
    lvl_lo, lvl_hi = heights.level
    assert (lvl_lo + heights.lidar_z, lvl_hi + heights.lidar_z) == pytest.approx(heights.odom)
    # and from the lidar: the floor is at -(H + lidar_z) in the level frame
    lidar = lidar_height_above_floor(heights.h, heights.lidar_z)
    assert (lvl_lo + lidar, lvl_hi + lidar) == pytest.approx(BAND_ABOVE_FLOOR)


def test_the_placeholders_agree_with_the_measured_lidar_height(heights):
    """base_link_height + lidar_z is the lidar's height above the floor; the
    only measured number is the survey track's 0.445 m. Changing one
    placeholder without the other moves the configured floor -- the fallback
    when no floor is fitted -- so this fails instead."""
    assert lidar_height_above_floor(heights.h, heights.lidar_z) == pytest.approx(
        LIDAR_HEIGHT_STANDING, abs=LIDAR_HEIGHT_TOLERANCE)


def test_the_voxel_column_holds_the_band_and_the_lidar(on, heights):
    layer = _section(on, LOCAL + "low_obstacle_layer.")
    bottom = layer["origin_z"]
    top = bottom + layer["z_voxels"] * layer["z_resolution"]
    assert layer["z_voxels"] <= VOXEL_LAYER_MAX_Z_VOXELS
    assert bottom == pytest.approx(-heights.h)     # the floor, in odom
    lo, hi = heights.odom
    assert bottom <= lo and hi <= top
    # The sensor origin (the lidar, at lidar_z in odom) must be inside the
    # column, or VoxelLayer cannot raytrace and nothing is ever cleared.
    assert bottom < heights.lidar_z < top


def test_the_costmap_reaches_every_point_the_node_publishes(on, heights):
    layer = _section(on, LOCAL + "low_obstacle_layer.")
    farthest = math.hypot(on[C2S + "obstacle_range_max"],
                          max(abs(z) for z in heights.level))
    # The costmap's ranges are 3-D distances from the sensor origin.
    assert layer["low.obstacle_max_range"] >= farthest
    assert layer["low.raytrace_max_range"] >= farthest


def test_the_band_stops_well_short_of_the_floor(on, heights):
    base = _yaml(BASE)["cloud_to_scan"]["ros__parameters"]
    floor_at = floor_visible_from(lidar_height_above_floor(heights.h, heights.lidar_z),
                                  base["floor_slope_x"], base["floor_slope_y"])
    assert on[C2S + "obstacle_range_max"] <= floor_at - FLOOR_MARGIN


@pytest.mark.xfail(strict=True, reason=(
    "Since the lidar's MEASURED mount (2026-11-13: 0.234 m ahead of base_link) a circle "
    "round the lidar cannot keep the whole body out: the tail corners are 0.65 m from the "
    "lidar, beyond obstacle_range_min 0.45, while the nose is only 0.15 m ahead of it. "
    "Raising range_min to 0.66 would blind ~0.5 m ahead of the nose. The fix is a body crop "
    "in base_link, a change of its own. Until then, whatever the lidar sees of the body "
    "behind it (unmeasured: behind, its lowest beam is ~2 deg down, about the lidar's own "
    "height) is marked inside the footprint -- with the placeholder 0, 0 it was marked just "
    "behind the tail instead."))
def test_the_band_starts_outside_the_robot(on):
    defaults = _launch_defaults()
    offset = math.hypot(float(defaults["lidar_x"]), float(defaults["lidar_y"]))
    assert on[C2S + "obstacle_range_min"] >= CIRCUMSCRIBED + offset


def test_one_point_per_costmap_cell(on):
    assert on[C2S + "obstacle_cell"] == on[LOCAL + "resolution"]


def test_the_shipped_configuration_is_accepted(on):
    cfg = {k[len(C2S):]: v for k, v in on.items() if k.startswith(C2S)}
    cfg["lidar_z"] = float(_launch_defaults()["lidar_z"])
    assert obstacle_config_problem(cfg) is None


# ---- the launch file ---------------------------------------------------------

def test_the_lidar_pose_is_launch_arguments_with_todays_defaults():
    """x and y measured 2026-11-13 (localiser/fit_lidar_offset.py), z still
    the placeholder."""
    d = _launch_defaults()
    assert (d["lidar_x"], d["lidar_y"], d["lidar_z"]) == ("0.234", "0.015", "0.25")
    tfs = [c for c in _calls(_launch_tree(), "Node")
           if isinstance(_kw(c, "name"), ast.Constant)
           and _kw(c, "name").value == "base_to_livox_level"]
    (tf,) = tfs
    assert _launch_configs_in(_kw(tf, "arguments")) == {"lidar_x", "lidar_y", "lidar_z"}


def test_only_the_scan_node_and_the_two_costmap_hosts_load_the_overlay():
    tree = _launch_tree()
    assigned = [n for n in ast.walk(tree) if isinstance(n, ast.Assign)
                and any(isinstance(t, ast.Name) and t.id == "obstacle_params" for t in n.targets)]
    (assign,) = assigned
    assert _launch_configs_in(assign.value) == {"obstacle_cloud_params"}
    loaders = set()
    for call in _calls(tree, "Node"):
        params = _kw(call, "parameters")
        if params is not None and any(isinstance(n, ast.Name) and n.id == "obstacle_params"
                                      for n in ast.walk(params)):
            loaders.add(_kw(call, "executable").value)
    # controller_server hosts the local costmap, planner_server the global one
    assert loaders == {"cloud_to_scan", "controller_server", "planner_server"}


def test_the_scan_node_gets_lidar_z_from_the_launch():
    params = _kw(_node("cloud_to_scan"), "parameters")
    dicts = [d for d in params.elts if isinstance(d, ast.Dict)]
    (d,) = dicts
    keys = [ast.literal_eval(k) for k in d.keys]
    assert keys == ["lidar_z"]
    assert _launch_configs_in(d.values[0]) == {"lidar_z"}


def test_the_overlay_is_chosen_before_any_node_starts():
    tree = _launch_tree()
    (desc,) = list(_calls(tree, "LaunchDescription"))
    entries = desc.args[0].elts
    kinds = [(_kw(e, "function").id if isinstance(e, ast.Call) and _kw(e, "function") is not None
              else getattr(e.func, "id", None) if isinstance(e, ast.Call) else None)
             for e in entries]
    first_node = kinds.index("Node")
    assert "_obstacle_cloud_params" in kinds[:first_node]


def test_setup_installs_the_overlay():
    assert '"config/obstacle_cloud.yaml"' in SETUP.read_text(encoding="utf-8")


# ---- the node's configuration check -----------------------------------------

def _cfg(**over):
    cfg = dict(OBSTACLE_PARAMS, frame_id="livox_level", base_link_height=0.5, lidar_z=0.25)
    cfg.update(over)
    return cfg


def test_config_needs_a_level_frame():
    assert "frame_id" in obstacle_config_problem(_cfg(frame_id=""))


@pytest.mark.parametrize("name", ["base_link_height", "lidar_z"])
def test_config_needs_both_heights(name):
    assert name in obstacle_config_problem(_cfg(**{name: math.nan}))


def test_the_node_defaults_refuse_until_heights_are_given():
    assert obstacle_config_problem(dict(OBSTACLE_PARAMS, frame_id="livox_level"))


def test_config_refuses_bad_slicer_arguments():
    assert obstacle_config_problem(_cfg(obstacle_cell=0.0))
    assert obstacle_config_problem(_cfg(obstacle_range_min=3.0, obstacle_range_max=2.0))
    assert obstacle_config_problem(_cfg(obstacle_max_points=0))
    assert obstacle_config_problem(_cfg(obstacle_lo=0.9, obstacle_hi=0.05))


# ---- the slicer ----------------------------------------------------------------

LO, HI = -0.70, 0.15          # the shipped band, in livox_level


def _slice(points, **kw):
    kw.setdefault("z_lo", LO)
    kw.setdefault("z_hi", HI)
    kw.setdefault("range_min", 0.45)
    kw.setdefault("range_max", 2.5)
    kw.setdefault("cell", 0.05)
    kw.setdefault("max_points", 3000)
    return obstacle_points(np.asarray(points, dtype=float).reshape(-1, 3), **kw)


def test_points_in_the_band_are_kept():
    out = _slice([[1.0, 0.0, -0.5]])
    assert out.shape == (1, 3) and out.dtype == np.float32
    assert out[0] == pytest.approx([1.0, 0.0, -0.5])


def test_the_band_edges_are_inclusive():
    assert len(_slice([[1.0, 0.0, LO], [1.0, 0.5, HI]])) == 2


@pytest.mark.parametrize("z", [LO - 0.01, HI + 0.01, -0.75, 0.6])
def test_points_above_or_below_the_band_are_dropped(z):
    assert len(_slice([[1.0, 0.0, z]])) == 0


def test_points_inside_range_min_are_dropped():
    # the robot's own body and legs
    assert len(_slice([[0.3, 0.2, -0.3]])) == 0          # 0.36 m out


def test_points_beyond_range_max_are_dropped():
    assert len(_slice([[2.0, 1.6, -0.3]])) == 0          # 2.56 m out


def test_one_point_per_voxel():
    out = _slice([[1.001, 0.001, -0.301], [1.002, 0.002, -0.302], [1.2, 0.0, -0.3]])
    assert len(out) == 2
    assert out[0] == pytest.approx([1.001, 0.001, -0.301])   # the first one wins


def test_the_cap_is_hard_and_spread_evenly():
    xs = np.linspace(0.5, 2.4, 400)
    pts = np.column_stack([xs, np.zeros_like(xs), np.full_like(xs, -0.3)])
    out = _slice(pts, cell=0.001, max_points=50)
    assert len(out) == 50
    assert out[0, 0] == pytest.approx(0.5) and out[-1, 0] == pytest.approx(2.4)


def test_empty_in_empty_out():
    assert _slice(np.zeros((0, 3))).shape == (0, 3)
    assert _slice([[1.0, 0.0, 5.0]]).shape == (0, 3)


@pytest.mark.parametrize("bad", [dict(z_lo=0.2, z_hi=0.1), dict(range_min=-0.1),
                                 dict(range_min=3.0), dict(cell=0.0), dict(max_points=0)])
def test_bad_arguments_raise(bad):
    with pytest.raises(ValueError):
        _slice([[1.0, 0.0, -0.3]], **bad)


def test_negative_coordinates_do_not_collide_in_the_voxel_key():
    pts = [[-1.0, -1.0, -0.3], [1.0, 1.0, -0.3], [-1.0, 1.0, -0.3], [1.0, -1.0, -0.3]]
    assert len(_slice(pts)) == 4


def test_level_points_then_scan_equals_the_scan_alone():
    rng = np.random.default_rng(7)
    pts = rng.uniform(-6, 6, size=(5000, 3))
    pts[::97] = np.nan
    pts[::89, 1] = np.inf
    rot = level_rotation(0.1035, 0.0)
    kw = dict(band_lo=0.6, band_hi=1.4, bins=360, range_max=40.0, range_min=0.3)
    assert (cloud_to_scan(level_points(pts, rot), rotation=None, **kw)
            == cloud_to_scan(pts, rotation=rot, **kw))


def test_level_points_drops_non_finite_rows():
    out = level_points([[1.0, 0.0, 0.0], [np.nan, 0.0, 0.0], [0.0, np.inf, 0.0]], None)
    assert out.shape == (1, 3)


def test_the_published_buffer_reads_back():
    pts = np.array([[1.0, -2.0, 0.125], [0.5, 0.25, -0.5]], dtype=np.float32)
    data = xyz_pointcloud2_data(pts)
    assert len(data) == XYZ_POINT_STEP * len(pts)
    fields = [SimpleNamespace(name=n, offset=4 * i, datatype=FLOAT32) for i, n in enumerate("xyz")]
    back = xyz_from_pointcloud2(fields, data, XYZ_POINT_STEP, len(pts), False)
    assert back == pytest.approx(pts.astype(float))


# ---- where the floor comes into view -----------------------------------------

def test_a_level_lidar_sees_the_floor_from_about_six_metres():
    assert floor_visible_from(0.75, 0.0) == pytest.approx(0.75 / math.tan(math.radians(7)))


def test_the_measured_tilt_brings_the_floor_to_about_three_metres():
    # 0.1035 is atan -> 5.9 deg nose-down: lowest beam 12.9 deg below level
    assert floor_visible_from(0.75, 0.1035) == pytest.approx(3.27, abs=0.05)


def test_at_the_surveyed_lidar_height_the_floor_is_under_two_metres_ahead():
    # 0.445 m (survey track, 2026-11-11) with the walking tilt: 1.94 m. The old
    # 2.5 m range reached past it -- every floor return there an obstacle.
    assert floor_visible_from(0.445, 0.1035) == pytest.approx(1.94, abs=0.02)
    assert floor_visible_from(0.445, 0.1035) < 2.5


def test_a_steeper_mount_brings_the_floor_closer():
    assert floor_visible_from(0.75, 0.2) < floor_visible_from(0.75, 0.1035)


def test_sideways_tilt_counts_too():
    assert floor_visible_from(0.75, 0.0, 0.1035) == pytest.approx(floor_visible_from(0.75, 0.1035))


def test_a_lidar_on_the_floor_never_sees_it():
    assert floor_visible_from(0.0, 0.1) == math.inf
