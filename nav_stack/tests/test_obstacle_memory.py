"""Obstacle memory (2026-11-19): marks from the obstacle cloud EXPIRE.

On 2026-11-19, standing still, 55 % of the survey-free floor within 2 m of the
robot was lethal in the global costmap: VoxelLayer clears a mark only when a
ray passes through it, and the cloud carries only the band, never the floor.
obstacle_memory:=decay (the default when the package is installed) renders
each /obstacle_cloud layer as the spatio-temporal voxel layer instead, with
marks that expire. These pin that rendering, the mode switch, and the launch
argument -- all without ROS.
"""
import ast

import pytest

from nav_stack.launch_checks import STVL_APT, obstacle_memory_mode
from nav_stack.obstacle_overlay import (MARK_LIFETIME_S, STVL_PLUGIN, VOXEL_LAYER, cloud_layers,
                                        render_overlay, write_rendered_overlay)
from test_obstacle_cloud import (BASE, LAUNCH, OVERLAY, _launch_defaults, _mount, _yaml)

TOPIC = "/obstacle_cloud"
COSTMAPS = ("local_costmap", "global_costmap")


def _render(memory):
    return render_overlay(_yaml(BASE), _yaml(OVERLAY), float(_launch_defaults()["lidar_z"]),
                          lidar_xy=_mount(), memory=memory)


def _params(tree, costmap):
    return tree[costmap][costmap]["ros__parameters"]


def _cloud_layer_names(tree):
    return {(c, n) for c, n, _, _ in cloud_layers(tree, TOPIC)}


# ---- the mode switch ------------------------------------------------------------------------


@pytest.mark.parametrize("value,installed,expect", [
    ("auto", True, "decay"), ("AUTO", True, "decay"), ("decay", True, "decay"),
    ("voxel", True, "voxel"), ("voxel", False, "voxel"), ("auto", False, "voxel"),
])
def test_the_mode(value, installed, expect):
    assert obstacle_memory_mode(value, installed)[0] == expect


def test_auto_without_the_package_warns_and_says_how_to_install():
    mode, warning = obstacle_memory_mode("auto", False)
    assert mode == "voxel"
    assert "NEVER EXPIRE" in warning and STVL_APT in warning


def test_no_warning_when_chosen_on_purpose():
    assert obstacle_memory_mode("voxel", False)[1] is None
    assert obstacle_memory_mode("auto", True)[1] is None


@pytest.mark.parametrize("value", ["", "stvl", "true", "decays"])
def test_anything_else_is_refused(value):
    with pytest.raises(ValueError, match="auto, decay or voxel"):
        obstacle_memory_mode(value, True)


def test_decay_asked_for_without_the_package_refuses_the_launch():
    with pytest.raises(ValueError, match=STVL_APT):
        obstacle_memory_mode("decay", False)


def test_the_launch_declares_it_with_auto_as_default():
    assert _launch_defaults()["obstacle_memory"] == "auto"
    source = LAUNCH.read_text(encoding="utf-8")
    assert "obstacle_memory_mode(" in source and "memory=memory" in source
    # The package check must not raise when it is missing.
    tree = ast.parse(source)
    (fn,) = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_stvl_installed"]
    assert "PackageNotFoundError" in ast.unparse(fn)


# ---- the rendering --------------------------------------------------------------------------


def test_voxel_mode_is_the_overlay_as_it_was():
    assert _render("voxel") == render_overlay(_yaml(BASE), _yaml(OVERLAY),
                                              float(_launch_defaults()["lidar_z"]),
                                              lidar_xy=_mount())
    for costmap in COSTMAPS:
        assert _params(_render("voxel"), costmap)["low_obstacle_layer"]["plugin"] == VOXEL_LAYER


@pytest.mark.parametrize("costmap", COSTMAPS)
def test_decay_mode_turns_every_cloud_layer_into_a_decaying_one(costmap):
    voxel = _params(_render("voxel"), costmap)
    decay = _params(_render("decay"), costmap)
    assert voxel["plugins"] == decay["plugins"]          # same layers, same order
    for name in voxel["plugins"]:
        if name != "low_obstacle_layer":
            assert decay.get(name) == voxel.get(name), name  # the others untouched
    layer, before = decay["low_obstacle_layer"], voxel["low_obstacle_layer"]
    assert layer["plugin"] == STVL_PLUGIN
    assert layer["voxel_decay"] == MARK_LIFETIME_S[costmap]
    assert layer["decay_model"] == 0                      # linear: expires
    assert layer["voxel_decay"] > 0                       # -1 would expire at once
    assert layer["combination_method"] == 1               # can only add cost
    assert layer["update_footprint_enabled"] is True
    src = layer[layer["observation_sources"]]
    old = before[before["observation_sources"]]
    assert src["topic"] == TOPIC
    # The band and the reach are the voxel layer's, rendered from base_link_height.
    assert src["min_obstacle_height"] == old["min_obstacle_height"]
    assert src["max_obstacle_height"] == old["max_obstacle_height"]
    assert src["obstacle_range"] == old["obstacle_max_range"]
    # Time alone forgets: no frustum clearing (it would erase a low box the
    # lidar cannot see beside the nose), and each cloud is used once, so a
    # silent topic cannot refresh old marks for ever.
    assert src["marking"] is True and src["clearing"] is False
    assert src["clear_after_reading"] is True
    assert src["filter"] == "passthrough"
    # No VoxelLayer-only key survives (z_voxels, origin_z ... mean nothing to it).
    assert "z_voxels" not in layer and "origin_z" not in layer


def test_local_marks_outlive_the_approach_to_a_box_the_lidar_loses():
    # A low box leaves the lidar's view ~0.45 m before the nose reaches it
    # (19.4 deg mount); at the 0.2 m/s RPP slows to near obstacles that is
    # ~2.3 s. The local mark must outlast it.
    assert MARK_LIFETIME_S["local_costmap"] >= 0.45 / 0.2 * 2
    # The planner forgets faster than a person needs to walk past.
    assert MARK_LIFETIME_S["global_costmap"] <= 15.0


def test_bad_memory_is_refused():
    with pytest.raises(ValueError):
        _render("forever")


def test_the_written_file_says_which_memory(tmp_path):
    path = write_rendered_overlay(BASE, OVERLAY, 0.25, tmp_path, lidar_xy=_mount(), memory="decay")
    text = open(path, encoding="utf-8").read()
    assert "# obstacle memory: decay" in text and STVL_PLUGIN in text
