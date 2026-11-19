"""Render config/obstacle_cloud.yaml into the parameter file the nodes load.

WHY THIS EXISTS
---------------
Every height in the obstacle band follows from ONE unmeasured number,
`base_link_height` (cloud_to_scan, config/obstacle_cloud.yaml), plus the
launch argument `lidar_z`. Each costmap layer that reads /obstacle_cloud needs
three more numbers derived from it -- the voxel column's floor (`origin_z`)
and the height window (`min/max_obstacle_height`, on the layer and on the
source) -- and there are two such layers, local and global. Writing those six
numbers per layer by hand meant measuring the robot once and editing a dozen
places; missing one slides that costmap's band into the floor (phantom
obstacles) or above a box (missed obstacle), silently.

So the overlay does NOT contain them -- a test refuses it if it does -- and
nav.launch.py calls render_overlay() before any node starts. It fills them in
from base_link_height, checks that the voxel column holds both the band and
the lidar (a sensor origin outside the column cannot raytrace, so nothing would
ever clear) and that each source reaches the farthest point the node
publishes, and writes the result for cloud_to_scan, controller_server (local
costmap) and planner_server (global costmap) to load after nav2_quad.yaml.

The arithmetic (both costmaps compare heights in a frame where base_link is at
z = 0: odom for the local one, map for the global one -- odom_tf's odom ->
base_link and AMCL's map -> odom are both planar):

    floor            z = -base_link_height             -> origin_z
    band             z = obstacle_lo/hi - base_link_height
                                                       -> min/max_obstacle_height

The robot's BODY is rendered too (2026-11-16). cloud_to_scan crops the body
out of the obstacle cloud with a box in base_link (body_x_min/_max,
body_y_min/_max: cloud_to_scan.body_box_in_level_frame says why a box and not
a circle round the lidar). That box is the bounding box of the local costmap's
`footprint` in nav2_quad.yaml -- the polygon RPP's collision check and the
collision monitor use -- so the footprint is the ONE place the body is
written; an overlay that writes a body key refuses the launch, like a height.
The padding (body_padding) is the overlay's own.

Pure Python, no ROS: tests/test_obstacle_cloud.py and
tests/test_global_live_layer.py render the shipped files with it.
"""
from __future__ import annotations

import copy
import math
import os
from pathlib import Path
from typing import Iterator

import yaml

from nav_stack.cloud_to_scan import (BODY_KEYS, OBSTACLE_PARAMS, band_in_level_frame,
                                     band_in_odom, obstacle_config_problem)

# Filled in here, never written in the overlay.
DERIVED_LAYER_KEYS = ("origin_z", "min_obstacle_height", "max_obstacle_height")
DERIVED_SOURCE_KEYS = ("min_obstacle_height", "max_obstacle_height")
# cloud_to_scan's body box, from the local costmap's footprint.
DERIVED_CLOUD_KEYS = BODY_KEYS
FOOTPRINT_COSTMAP = "local_costmap"
VOXEL_LAYER = "nav2_costmap_2d::VoxelLayer"
VOXEL_LAYER_MAX_Z_VOXELS = 16    # VoxelLayer packs a column into one uint32
RENDERED_NAME = "obstacle_cloud.rendered.yaml"

# ---- obstacle memory: marks that expire (2026-11-19) -------------------------------------------
#
# The overlay writes each /obstacle_cloud layer as a VoxelLayer. A VoxelLayer
# clears a mark only when a ray passes THROUGH it to a point beyond, and the
# cloud carries only the 0.05-0.9 m band -- never the floor -- so over open
# floor nothing ever clears. On 2026-11-19, standing still, 55 % of the
# survey-free cells within 2 m of the robot were lethal in the global costmap
# (ghost_check.py); every walk detoured round, stopped for and spun at them.
#
# memory="decay" renders the same layer as the spatio-temporal voxel layer
# instead: every mark carries the time it was last seen, and expires
# MARK_LIFETIME_S later unless the lidar sees it again (decay_model 0,
# linear). It does NOT clear by raytracing (clearing: false, no frustum): the
# lidar cannot see a low box once the nose is close (its lowest beam), and a
# frustum would erase exactly that box. Time alone forgets it.
#
#   local   5 s: a low box lost from view near the nose stays marked while the
#           robot covers ~1 m at the 0.2 m/s it slows to near obstacles; the
#           front scan and the collision monitor see it after that.
#   global 10 s: long enough to plan round something just seen, short enough
#           that a person who walked past, or a smear from a turn, is out of
#           every plan within a few strides.
#
# clear_after_reading: true is load-bearing. With it off, the last cloud is
# re-applied on every costmap update, so if /obstacle_cloud stops the marks it
# holds are refreshed for ever -- and never expire.
STVL_PLUGIN = "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer"
MARK_LIFETIME_S = {"local_costmap": 5.0, "global_costmap": 10.0}
# Cubic voxels: the costmaps' resolution, and cloud_to_scan's obstacle_cell.
STVL_VOXEL_SIZE = 0.05
MEMORY_MODES = ("voxel", "decay")


def _r(x: float) -> float:
    return round(float(x), 6)


def cloud_settings(base: dict, overlay: dict) -> dict:
    """cloud_to_scan's obstacle parameters as the node will see them: its
    defaults, then nav2_quad.yaml, then the overlay."""
    cfg = dict(OBSTACLE_PARAMS)
    for tree in (base, overlay):
        cfg.update((tree.get("cloud_to_scan") or {}).get("ros__parameters") or {})
    return cfg


def footprint_box(base: dict, overlay: dict) -> dict:
    """{body_x_min, body_x_max, body_y_min, body_y_max}: the bounding box, in
    base_link, of the local costmap's `footprint` (the overlay's if it set
    one, else nav2_quad.yaml's). Nav2 takes the footprint as a string holding
    a list of [x, y] pairs. Raises ValueError when there is none to read."""
    fp = None
    for tree in (base, overlay):
        params = ((tree.get(FOOTPRINT_COSTMAP) or {}).get(FOOTPRINT_COSTMAP) or {})             .get("ros__parameters") or {}
        if "footprint" in params:
            fp = params["footprint"]
    if fp is None:
        raise ValueError(f"{FOOTPRINT_COSTMAP} has no footprint: the obstacle cloud's body "
                         "crop is the footprint's bounding box")
    pts = yaml.safe_load(fp) if isinstance(fp, str) else fp
    try:
        xs = [float(p[0]) for p in pts]
        ys = [float(p[1]) for p in pts]
    except (TypeError, ValueError, IndexError):
        raise ValueError(f"{FOOTPRINT_COSTMAP}.footprint is not a list of [x, y]: {fp!r}") from None
    if len(xs) < 3:
        raise ValueError(f"{FOOTPRINT_COSTMAP}.footprint needs at least 3 points: {fp!r}")
    return {"body_x_min": _r(min(xs)), "body_x_max": _r(max(xs)),
            "body_y_min": _r(min(ys)), "body_y_max": _r(max(ys))}


def cloud_layers(tree: dict, topic: str) -> Iterator[tuple[str, str, dict, str]]:
    """(costmap, layer name, layer, source name) for every VoxelLayer source
    in `tree` that reads `topic`."""
    for costmap, section in tree.items():
        params = ((section or {}).get(costmap) or {}).get("ros__parameters") \
            if isinstance(section, dict) else None
        if not isinstance(params, dict):
            continue
        for layer_name in params.get("plugins", []):
            layer = params.get(layer_name)
            if not isinstance(layer, dict) or layer.get("plugin") != VOXEL_LAYER:
                continue
            for src in str(layer.get("observation_sources", "")).split():
                if (layer.get(src) or {}).get("topic") == topic:
                    yield costmap, layer_name, layer, src


def decaying_layer(layer: dict, src: str, costmap: str) -> dict:
    """The rendered VoxelLayer `layer` (its heights already filled in) as a
    spatio-temporal voxel layer reading the same source: same band, same
    range, same footprint clearing, and marks that expire after
    MARK_LIFETIME_S[costmap]. See "obstacle memory" above."""
    if costmap not in MARK_LIFETIME_S:
        raise ValueError(f"{costmap}: no mark lifetime for this costmap")
    s = layer[src]
    return {
        "plugin": STVL_PLUGIN,
        "enabled": bool(layer.get("enabled", True)),
        "voxel_decay": MARK_LIFETIME_S[costmap],
        "decay_model": 0,
        "voxel_size": STVL_VOXEL_SIZE,
        "mark_threshold": int(layer.get("mark_threshold", 0)),
        "combination_method": int(layer.get("combination_method", 1)),
        "update_footprint_enabled": bool(layer.get("footprint_clearing_enabled", True)),
        "publish_voxel_map": bool(layer.get("publish_voxel_map", False)),
        "transform_tolerance": 0.2,
        "mapping_mode": False,
        "observation_sources": src,
        src: {
            "topic": s["topic"],
            "data_type": s.get("data_type", "PointCloud2"),
            "marking": True,
            "clearing": False,
            "obstacle_range": float(s["obstacle_max_range"]),
            "min_obstacle_height": s["min_obstacle_height"],
            "max_obstacle_height": s["max_obstacle_height"],
            "expected_update_rate": float(s.get("expected_update_rate", 0.0)),
            "observation_persistence": float(s.get("observation_persistence", 0.0)),
            "inf_is_valid": bool(s.get("inf_is_valid", False)),
            "filter": "passthrough",
            "voxel_min_points": 0,
            "clear_after_reading": True,
        },
    }


def render_overlay(base: dict, overlay: dict, lidar_z: float, *,
                   lidar_xy: tuple[float, float], memory: str = "voxel") -> dict:
    """The overlay with every derived height, and the body box, filled in.
    `lidar_z` and `lidar_xy` are the launch's lidar_z and (lidar_x, lidar_y):
    the mount the static base_link -> livox_level transform is built from.
    They are checked here and handed to cloud_to_scan by the launch, never
    written into the file. `memory` is "voxel" (the layers as written) or
    "decay" (each /obstacle_cloud layer turned into decaying_layer()). Raises
    ValueError on a configuration no costmap could use correctly."""
    if memory not in MEMORY_MODES:
        raise ValueError(f"memory must be one of {MEMORY_MODES}, not {memory!r}")
    stray = [k for k in DERIVED_CLOUD_KEYS
             if k in ((overlay.get("cloud_to_scan") or {}).get("ros__parameters") or {})]
    if stray:
        raise ValueError(f"cloud_to_scan sets {', '.join(stray)}: the body box is the local "
                         "costmap's footprint, filled in at launch -- change the footprint")
    body = footprint_box(base, overlay)
    cfg = cloud_settings(base, overlay)
    cfg.update(body)
    cfg["lidar_x"], cfg["lidar_y"] = (float(v) for v in lidar_xy)
    cfg["lidar_z"] = float(lidar_z)
    problem = obstacle_config_problem(cfg)
    if problem:
        raise ValueError(f"obstacle cloud: {problem}")
    h = float(cfg["base_link_height"])
    lo, hi = float(cfg["obstacle_lo"]), float(cfg["obstacle_hi"])
    z_lo, z_hi = band_in_odom(lo, hi, h)
    level = band_in_level_frame(lo, hi, h, float(lidar_z))
    farthest = math.hypot(float(cfg["obstacle_range_max"]), max(abs(z) for z in level))

    out = copy.deepcopy(overlay)
    out.setdefault("cloud_to_scan", {}).setdefault("ros__parameters", {}).update(body)
    found = 0
    rendered_layers = []
    for costmap, name, layer, src in cloud_layers(out, cfg["obstacle_topic"]):
        where = f"{costmap}.{name}"
        stray = [k for k in DERIVED_LAYER_KEYS if k in layer] + \
                [f"{src}.{k}" for k in DERIVED_SOURCE_KEYS if k in layer[src]]
        if stray:
            raise ValueError(f"{where} sets {', '.join(stray)}: these follow from "
                             "base_link_height and are filled in at launch -- set only that")
        bottom = -h
        top = bottom + int(layer["z_voxels"]) * float(layer["z_resolution"])
        if int(layer["z_voxels"]) > VOXEL_LAYER_MAX_Z_VOXELS:
            raise ValueError(f"{where}: z_voxels {layer['z_voxels']} > {VOXEL_LAYER_MAX_Z_VOXELS}")
        if not (bottom <= z_lo and z_hi <= top):
            raise ValueError(f"{where}: the voxel column {bottom:.3f}..{top:.3f} does not hold "
                             f"the band {z_lo:.3f}..{z_hi:.3f}")
        if not bottom < float(lidar_z) < top:
            raise ValueError(f"{where}: the lidar (z {lidar_z}) is outside the voxel column "
                             f"{bottom:.3f}..{top:.3f}, so it could never clear anything")
        for key in ("obstacle_max_range", "raytrace_max_range"):
            if float(layer[src][key]) < farthest:
                raise ValueError(f"{where}.{src}.{key} {layer[src][key]} is short of the "
                                 f"farthest point published, {farthest:.2f} m")
        layer["origin_z"] = _r(bottom)
        layer["min_obstacle_height"] = _r(z_lo)
        layer["max_obstacle_height"] = _r(z_hi)
        layer[src]["min_obstacle_height"] = _r(z_lo)
        layer[src]["max_obstacle_height"] = _r(z_hi)
        rendered_layers.append((costmap, name, src))
        found += 1
    if not found:
        raise ValueError(f"no VoxelLayer reads {cfg['obstacle_topic']}: nothing to render")
    if memory == "decay":
        # After the loop: cloud_layers() walks the tree being rewritten.
        for costmap, name, src in rendered_layers:
            params = out[costmap][costmap]["ros__parameters"]
            params[name] = decaying_layer(params[name], src, costmap)
    return out


def write_rendered_overlay(base_path: str | os.PathLike, overlay_path: str | os.PathLike,
                           lidar_z: float, out_dir: str | os.PathLike, *,
                           lidar_xy: tuple[float, float], memory: str = "voxel") -> str:
    """Render the overlay and write it; returns the path for the nodes to load."""
    base = yaml.safe_load(Path(base_path).read_text(encoding="utf-8"))
    overlay = yaml.safe_load(Path(overlay_path).read_text(encoding="utf-8"))
    rendered = render_overlay(base, overlay, lidar_z, lidar_xy=lidar_xy, memory=memory)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    path = (out / RENDERED_NAME).resolve()
    text = (f"# {Path(overlay_path).resolve()} rendered by nav_stack obstacle_overlay.py\n"
            f"# with lidar_x/_y/_z {float(lidar_xy[0])}, {float(lidar_xy[1])}, {float(lidar_z)} "
            f"and the body box from {FOOTPRINT_COSTMAP}.footprint.\n"
            f"# obstacle memory: {memory}\n"
            f"# Regenerated at every launch; edit the source.\n"
            + yaml.safe_dump(rendered, sort_keys=False))
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)
    return str(path)
