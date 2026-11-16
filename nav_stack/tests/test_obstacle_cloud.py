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
  * The slicer itself: band, range, the robot's body, one point per voxel, a
    hard cap.
  * The body crop (2026-11-16): a box in base_link -- the local costmap's
    footprint, rendered, never written twice -- padded and moved into the
    lidar's frame by the launch's lidar_x/_y, so it follows the mount.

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
    BODY_KEYS,
    FLOAT32,
    OBSTACLE_PARAMS,
    XYZ_POINT_STEP,
    band_in_level_frame,
    band_in_odom,
    cloud_to_scan,
    body_box_in_level_frame,
    floor_visible_from,
    level_points,
    level_rotation,
    lidar_height_above_floor,
    obstacle_cloud_from,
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
    cloud_settings,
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


def _mount():
    """(lidar_x, lidar_y) as the launch passes them by default."""
    d = _launch_defaults()
    return float(d["lidar_x"]), float(d["lidar_y"])


def _rendered(lidar_z=None, overlay=None, lidar_xy=None):
    """The overlay as nav.launch.py renders it before any node starts."""
    if lidar_z is None:
        lidar_z = float(_launch_defaults()["lidar_z"])
    return render_overlay(_yaml(BASE), overlay if overlay is not None else _yaml(OVERLAY),
                          lidar_z, lidar_xy=lidar_xy or _mount())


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
    path = write_rendered_overlay(BASE, OVERLAY, 0.25, tmp_path, lidar_xy=_mount())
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
        _rendered(0.25, overlay)


@pytest.mark.parametrize("h", [0.15, 0.20, 0.30])
def test_changing_base_link_height_alone_moves_every_costmap_band(h):
    overlay = _yaml(OVERLAY)
    overlay["cloud_to_scan"]["ros__parameters"]["base_link_height"] = h
    lidar_z = LIDAR_HEIGHT_STANDING - h          # what the launch would be given
    rendered = _rendered(lidar_z, overlay)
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
        _rendered(lidar_z, overlay)


def test_a_source_short_of_the_farthest_point_refuses_the_launch():
    overlay = _yaml(OVERLAY)
    overlay["local_costmap"]["local_costmap"]["ros__parameters"][
        "low_obstacle_layer"]["low"]["raytrace_max_range"] = 1.5
    with pytest.raises(ValueError, match="farthest"):
        _rendered(0.25, overlay)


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


# ---- the robot's own body ----------------------------------------------------
# A circle round the lidar cannot keep the body out since the mount was
# measured (2026-11-13: the lidar 0.234 m ahead of base_link). The body is
# cropped as a box in base_link instead: the local costmap's footprint, padded.

def _footprint_box():
    """The local footprint's bounding box, read here independently of the code
    under test (Nav2 takes the footprint as a string of [x, y] pairs)."""
    params = _yaml(BASE)["local_costmap"]["local_costmap"]["ros__parameters"]
    fp = ast.literal_eval(params["footprint"])
    xs, ys = [p[0] for p in fp], [p[1] for p in fp]
    return min(xs), max(xs), min(ys), max(ys)


def _node_cfg(lidar_xy=None, **over):
    """cloud_to_scan's parameters as it runs with the shipped files: the
    rendered overlay over nav2_quad.yaml, plus the launch's lidar_x/_y/_z."""
    lidar_xy = lidar_xy or _mount()
    cfg = cloud_settings(_yaml(BASE), _rendered(lidar_xy=lidar_xy))
    cfg["lidar_x"], cfg["lidar_y"] = lidar_xy
    cfg["lidar_z"] = float(_launch_defaults()["lidar_z"])
    cfg.update(over)
    return cfg


def _base_link_to_level(points, cfg):
    """Points given as (x, y) in base_link and height above the floor, in
    livox_level: minus the mount, with the floor at -(lidar height)."""
    pts = np.asarray(points, dtype=float)
    lidar_h = lidar_height_above_floor(float(cfg["base_link_height"]), float(cfg["lidar_z"]))
    return np.column_stack([pts[:, 0] - float(cfg["lidar_x"]),
                            pts[:, 1] - float(cfg["lidar_y"]),
                            pts[:, 2] - lidar_h])


def _body_grid(x_lo, x_hi, y_lo, y_hi, step=0.02):
    """Points filling a base_link box, edges included, at heights through the band."""
    xs = np.append(np.arange(x_lo, x_hi, step), x_hi)
    ys = np.append(np.arange(y_lo, y_hi, step), y_hi)
    hs = np.array([0.06, 0.2, 0.45, 0.7, 0.88])
    return np.array(np.meshgrid(xs, ys, hs)).reshape(3, -1).T


def test_the_body_box_is_the_local_footprint(on):
    assert tuple(on[C2S + k] for k in BODY_KEYS) == pytest.approx(_footprint_box())
    # the global costmap's footprint is the same body (test_footprint_and_zones)
    base = _yaml(BASE)
    assert ast.literal_eval(base["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"]) \
        == ast.literal_eval(base["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])


def test_the_overlay_never_writes_the_body_box():
    assert not set(BODY_KEYS) & set(_yaml(OVERLAY)["cloud_to_scan"]["ros__parameters"])


def test_a_body_key_written_in_the_overlay_refuses_the_launch():
    overlay = _yaml(OVERLAY)
    overlay["cloud_to_scan"]["ros__parameters"]["body_x_min"] = -0.5
    with pytest.raises(ValueError, match="footprint"):
        _rendered(0.25, overlay)


def test_a_changed_footprint_moves_the_crop_with_no_other_edit():
    base = _yaml(BASE)
    base["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"] = \
        "[[0.5, 0.25], [0.5, -0.2], [-0.45, -0.2], [-0.45, 0.25]]"
    rendered = render_overlay(base, _yaml(OVERLAY), 0.25, lidar_xy=_mount())
    c2s = rendered["cloud_to_scan"]["ros__parameters"]
    assert tuple(c2s[k] for k in BODY_KEYS) == (-0.45, 0.5, -0.2, 0.25)


def test_no_point_of_the_body_reaches_the_costmaps():
    """The robot's whole outline, padded, at every height in the band: nothing
    published. With the old 0.45 m circle round the measured mount the tail
    was published, inside the footprint (this replaces that xfail)."""
    cfg = _node_cfg(floor_estimate=False)
    pad = float(cfg["body_padding"])
    x0, x1, y0, y1 = _footprint_box()
    body = _body_grid(x0 - pad, x1 + pad, y0 - pad, y1 + pad)
    low, _ = obstacle_cloud_from(_base_link_to_level(body, cfg), cfg)
    assert len(low) == 0
    # the tail really is beyond any circle that leaves the nose's view open
    tail = math.hypot(x0 - float(cfg["lidar_x"]), y1 - float(cfg["lidar_y"]))
    assert tail > 0.6 > float(cfg["obstacle_range_min"])


@pytest.mark.parametrize("side", ["ahead", "behind", "left", "right"])
def test_just_outside_the_padded_body_is_seen(side):
    cfg = _node_cfg(floor_estimate=False)
    pad = float(cfg["body_padding"]) + 0.02
    x0, x1, y0, y1 = _footprint_box()
    xy = {"ahead": (x1 + pad, 0.0), "behind": (x0 - pad, 0.0),
          "left": (0.0, y1 + pad), "right": (0.0, y0 - pad)}[side]
    low, _ = obstacle_cloud_from(_base_link_to_level([[*xy, 0.3]], cfg), cfg)
    assert len(low) == 1


def test_the_nose_sees_closer_than_the_old_circle_allowed():
    # 0.25 m ahead of the nose is 0.40 m from the measured lidar: dropped by
    # the old 0.45 m circle, an obstacle now.
    cfg = _node_cfg(floor_estimate=False)
    pt = _base_link_to_level([[_footprint_box()[1] + 0.25, 0.0, 0.3]], cfg)
    assert math.hypot(*pt[0, :2]) < 0.45
    assert len(obstacle_cloud_from(pt, cfg)[0]) == 1


@pytest.mark.parametrize("lidar_xy", [(0.0, 0.0), (-0.12, 0.05), (0.40, -0.03)])
def test_the_crop_follows_the_configured_mount(lidar_xy):
    """A remounted lidar (the backpack): the same body, wherever the lidar is."""
    cfg = _node_cfg(lidar_xy=lidar_xy, floor_estimate=False)
    pad = float(cfg["body_padding"])
    x0, x1, y0, y1 = _footprint_box()
    body = _body_grid(x0 - pad, x1 + pad, y0 - pad, y1 + pad, step=0.04)
    assert len(obstacle_cloud_from(_base_link_to_level(body, cfg), cfg)[0]) == 0
    # 0.2 m out: beyond the 0.15 m housing circle even with the lidar at the nose
    outside = [[x1 + pad + 0.2, 0.0, 0.3], [x0 - pad - 0.2, 0.0, 0.3]]
    assert len(obstacle_cloud_from(_base_link_to_level(outside, cfg), cfg)[0]) == 2


def test_the_box_in_the_level_frame_is_the_padded_footprint_minus_the_mount():
    cfg = _node_cfg(lidar_xy=(0.234, 0.015))
    pad = float(cfg["body_padding"])
    x0, x1, y0, y1 = _footprint_box()
    assert body_box_in_level_frame(cfg) == pytest.approx(
        (x0 - pad - 0.234, x1 + pad - 0.234, y0 - pad - 0.015, y1 + pad - 0.015))


def test_the_housing_circle_is_small_and_inside_the_padded_body(on):
    r = on[C2S + "obstacle_range_min"]
    assert 0.0 < r <= 0.2
    x_lo, x_hi, y_lo, y_hi = body_box_in_level_frame(_node_cfg())
    assert x_lo <= -r and r <= x_hi and y_lo <= -r and r <= y_hi


def test_one_point_per_costmap_cell(on):
    assert on[C2S + "obstacle_cell"] == on[LOCAL + "resolution"]


def test_the_shipped_configuration_is_accepted(on):
    cfg = {k[len(C2S):]: v for k, v in on.items() if k.startswith(C2S)}
    cfg["lidar_x"], cfg["lidar_y"] = _mount()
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
    # lidar_mount_tf since 2026-11-16: these are its fallback without a mount
    # file (nav_stack/live_mount.py), exactly what the static publisher had.
    assert _kw(tf, "executable").value == "lidar_mount_tf"
    assert _launch_configs_in(_kw(tf, "parameters")) == {"lidar_x", "lidar_y", "lidar_z"}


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


def test_the_scan_node_gets_the_mount_from_the_launch():
    """lidar_x/_y/_z reach cloud_to_scan from the same launch arguments the
    static base_link -> livox_level transform is built from: the band's
    heights and the body crop cannot disagree with the TF tree."""
    params = _kw(_node("cloud_to_scan"), "parameters")
    dicts = [d for d in params.elts if isinstance(d, ast.Dict)]
    (d,) = dicts
    keys = [ast.literal_eval(k) for k in d.keys]
    assert keys == ["lidar_x", "lidar_y", "lidar_z"]
    for key, value in zip(keys, d.values, strict=True):
        assert _launch_configs_in(value) == {key}


def test_the_overlay_is_rendered_with_the_launchs_mount():
    src = LAUNCH.read_text(encoding="utf-8")
    fn = src[src.index("def _obstacle_cloud_params"):src.index("def _serve_planning_map")]
    assert '"lidar_x", "lidar_y", "lidar_z"' in fn
    assert "lidar_xy=(lidar_x, lidar_y)" in fn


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
    cfg = dict(OBSTACLE_PARAMS, frame_id="livox_level", base_link_height=0.5,
               lidar_x=0.234, lidar_y=0.015, lidar_z=0.25,
               body_x_min=-0.38, body_x_max=0.38, body_y_min=-0.186, body_y_max=0.186)
    cfg.update(over)
    return cfg


def test_config_needs_a_level_frame():
    assert "frame_id" in obstacle_config_problem(_cfg(frame_id=""))


@pytest.mark.parametrize("name", ["base_link_height", "lidar_x", "lidar_y", "lidar_z", *BODY_KEYS])
def test_config_needs_the_heights_the_mount_and_the_body(name):
    assert name in obstacle_config_problem(_cfg(**{name: math.nan}))


@pytest.mark.parametrize("over", [dict(body_x_min=0.1), dict(body_x_max=-0.1),
                                  dict(body_y_min=0.0), dict(body_x_min=0.38, body_x_max=-0.38),
                                  dict(body_padding=-0.01), dict(body_padding=0.6)])
def test_config_refuses_a_body_box_that_is_not_one(over):
    assert obstacle_config_problem(_cfg(**over))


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
    # the lidar's housing (the body is the box, below)
    assert len(_slice([[0.3, 0.2, -0.3]])) == 0          # 0.36 m out


def test_points_inside_the_body_box_are_dropped_and_its_edges_too():
    box = (-0.6, 0.2, -0.25, 0.2)
    inside = [[-0.55, 0.0, -0.3], [-0.6, 0.2, -0.3], [0.2, -0.25, -0.3]]
    outside = [[0.7, 0.0, -0.3], [-0.65, 0.0, -0.3], [0.0, 0.3, -0.3]]
    out = _slice(inside + outside, range_min=0.0, body=box)
    assert sorted(map(tuple, out.astype(float).round(3).tolist())) == sorted(map(tuple, outside))


def test_no_body_box_crops_nothing():
    assert len(_slice([[-0.55, 0.0, -0.3]], range_min=0.0)) == 1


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
