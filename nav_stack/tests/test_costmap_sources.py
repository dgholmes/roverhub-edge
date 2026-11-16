"""Every costmap observation source must say which heights it keeps.

In Nav2 Humble an observation source's `min_obstacle_height` and
`max_obstacle_height` BOTH default to 0.0, and points outside that window --
compared in the costmap's global frame -- are dropped before they mark or
clear anything. The stock Nav2 params files set `max_obstacle_height: 2.0` on
their scan source for exactly that reason. nav2_quad.yaml set neither, so
/scan, whose points arrive at the lidar's height above base_link (z = lidar_z
in odom, since odom_tf is planar), was most likely dropped entirely and the
local costmap saw only the robot's two narrow scans. Found by reading the
configuration on 2026-11-11, not on the device; nav_check.sh reads the live
value.

Standalone on purpose: it reads only nav2_quad.yaml and the launch file's
static transforms (as a syntax tree), so it can move between branches alone.
"""
import ast
from pathlib import Path

import pytest
import yaml

NAV_STACK = Path(__file__).resolve().parents[1]
PARAMS = NAV_STACK / "config" / "nav2_quad.yaml"
LAUNCH = NAV_STACK / "launch" / "nav.launch.py"

# Which frame each source's points are stamped in. A new source must be added
# here, with the frame its publisher uses, or the test below fails.
SOURCE_FRAMES = {
    "/front_scan_now": "base_footprint",   # the robot's own scans, re-stamped
    "/back_scan_now": "base_footprint",
    "/scan": "livox_level",                 # cloud_to_scan's frame_id
}


def _costmap_layers(params):
    """(costmap, layer name, layer dict) for every layer with sources."""
    for name, section in params.items():
        if not isinstance(section, dict) or name not in section:
            continue
        inner = section[name].get("ros__parameters", {}) if isinstance(section[name], dict) else {}
        if "plugins" not in inner:
            continue
        for layer_name in inner["plugins"]:
            layer = inner.get(layer_name, {})
            if "observation_sources" in layer:
                yield name, layer_name, layer


def _launch_literal_default(tree, arg_name):
    for call in ast.walk(tree):
        if (isinstance(call, ast.Call) and getattr(call.func, "id", None) == "DeclareLaunchArgument"
                and call.args and isinstance(call.args[0], ast.Constant)
                and call.args[0].value == arg_name):
            for kw in call.keywords:
                if kw.arg == "default_value":
                    return float(ast.literal_eval(kw.value))
    raise AssertionError(f"launch argument {arg_name!r} has no default")


def _value(tree, node):
    """A static-transform argument: a literal, or a launch argument's default."""
    if isinstance(node, ast.Constant):
        return float(node.value)
    if (isinstance(node, ast.Call) and getattr(node.func, "id", None) == "LaunchConfiguration"):
        return _launch_literal_default(tree, ast.literal_eval(node.args[0]))
    raise AssertionError(f"cannot read a static transform argument: {ast.dump(node)}")


def _mount_tf_height(tree, kw):
    """lidar_mount_tf's base_link -> livox_level z: its lidar_z parameter (a
    launch argument's default). That is what it publishes without a mount
    file; with one, the file's z (nav_stack/live_mount.py)."""
    for d in kw["parameters"].elts:
        if isinstance(d, ast.Dict):
            for k, v in zip(d.keys, d.values, strict=True):
                if ast.literal_eval(k) == "lidar_z":
                    call = v.args[0] if getattr(v.func, "id", None) == "ParameterValue" else v
                    return _value(tree, call)
    raise AssertionError("lidar_mount_tf has no lidar_z parameter")


def frame_heights():
    """{child frame: z above base_link} from every base_link static transform
    in the launch file, in either argument style (--z flags or positional),
    and from lidar_mount_tf, which publishes base_link -> livox_level."""
    tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
    out = {"base_link": 0.0}
    for call in ast.walk(tree):
        if not (isinstance(call, ast.Call) and getattr(call.func, "id", None) == "Node"):
            continue
        kw = {k.arg: k.value for k in call.keywords}
        exe = kw.get("executable")
        if isinstance(exe, ast.Constant) and exe.value == "lidar_mount_tf":
            out["livox_level"] = _mount_tf_height(tree, kw)
            continue
        if not (isinstance(exe, ast.Constant) and exe.value == "static_transform_publisher"):
            continue
        args = kw["arguments"].elts
        flat = [a.value if isinstance(a, ast.Constant) else a for a in args]
        if "--z" in flat:
            parent = flat[flat.index("--frame-id") + 1]
            child = flat[flat.index("--child-frame-id") + 1]
            z = _value(tree, args[flat.index("--z") + 1])
        else:   # x y z yaw pitch roll parent child
            parent, child = flat[6], flat[7]
            z = _value(tree, args[2])
        assert parent == "base_link", (parent, child)
        out[child] = z
    return out


@pytest.fixture(scope="module")
def params():
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def heights():
    return frame_heights()


def test_the_launch_places_both_source_frames(heights):
    assert heights["base_footprint"] == 0.0
    assert 0.0 < heights["livox_level"] < 2.0


def test_there_are_sources_to_check(params):
    sources = [(c, layer_name, s) for c, layer_name, layer in _costmap_layers(params)
               for s in layer["observation_sources"].split()]
    assert ("local_costmap", "obstacle_layer", "lidar") in sources


def test_every_source_sets_both_limits_around_where_its_points_arrive(params, heights):
    for costmap, layer_name, layer in _costmap_layers(params):
        for src in layer["observation_sources"].split():
            s = layer[src]
            where = f"{costmap}.{layer_name}.{src}"
            assert "min_obstacle_height" in s and "max_obstacle_height" in s, where
            lo, hi = float(s["min_obstacle_height"]), float(s["max_obstacle_height"])
            assert lo < hi, where
            assert s["topic"] in SOURCE_FRAMES, f"{where}: add {s['topic']} to SOURCE_FRAMES"
            z = heights[SOURCE_FRAMES[s["topic"]]]
            assert lo <= z <= hi, f"{where}: points arrive at z={z}, window {lo}..{hi}"


def test_the_window_survives_the_lidar_moving(params, heights):
    """The lidar height is a placeholder and the final case will move it: the
    scan source must not silently fall out of its own window when it does."""
    for _c, _l, layer in _costmap_layers(params):
        for src in layer["observation_sources"].split():
            s = layer[src]
            z = heights[SOURCE_FRAMES[s["topic"]]]
            assert float(s["min_obstacle_height"]) <= z - 0.5
            assert float(s["max_obstacle_height"]) >= z + 0.5


def test_the_layer_level_limits_do_not_cut_the_sources(params, heights):
    """ObstacleLayer filters again at the layer (max default 2.0, and a min of
    0.0 where the layer declares one): set them so they never cut a source."""
    for _c, _l, layer in _costmap_layers(params):
        lo = float(layer.get("min_obstacle_height", 0.0))
        hi = float(layer.get("max_obstacle_height", 2.0))
        for src in layer["observation_sources"].split():
            s = layer[src]
            assert lo <= float(s["min_obstacle_height"]) and float(s["max_obstacle_height"]) <= hi
