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


def render_overlay(base: dict, overlay: dict, lidar_z: float, *,
                   lidar_xy: tuple[float, float]) -> dict:
    """The overlay with every derived height, and the body box, filled in.
    `lidar_z` and `lidar_xy` are the launch's lidar_z and (lidar_x, lidar_y):
    the mount the static base_link -> livox_level transform is built from.
    They are checked here and handed to cloud_to_scan by the launch, never
    written into the file. Raises ValueError on a configuration no costmap
    could use correctly."""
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
        found += 1
    if not found:
        raise ValueError(f"no VoxelLayer reads {cfg['obstacle_topic']}: nothing to render")
    return out


def write_rendered_overlay(base_path: str | os.PathLike, overlay_path: str | os.PathLike,
                           lidar_z: float, out_dir: str | os.PathLike, *,
                           lidar_xy: tuple[float, float]) -> str:
    """Render the overlay and write it; returns the path for the nodes to load."""
    base = yaml.safe_load(Path(base_path).read_text(encoding="utf-8"))
    overlay = yaml.safe_load(Path(overlay_path).read_text(encoding="utf-8"))
    rendered = render_overlay(base, overlay, lidar_z, lidar_xy=lidar_xy)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    path = (out / RENDERED_NAME).resolve()
    text = (f"# {Path(overlay_path).resolve()} rendered by nav_stack obstacle_overlay.py\n"
            f"# with lidar_x/_y/_z {float(lidar_xy[0])}, {float(lidar_xy[1])}, {float(lidar_z)} "
            f"and the body box from {FOOTPRINT_COSTMAP}.footprint.\n"
            f"# Regenerated at every launch; edit the source.\n"
            + yaml.safe_dump(rendered, sort_keys=False))
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)
    return str(path)
