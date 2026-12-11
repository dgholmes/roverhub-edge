"""Which 3-D cloud belongs to which floor (multi-floor maps, schema 0.0.45),
for the cloud localiser and the 3-D finder. No ROS.

The bridge keeps every floor of the robot's map in one directory
(robot_bridge/map_sync.py FLOORS):

    <floor_dir>/floor<N>_localisation.yaml         the floor's grid
    <floor_dir>/floor<N>_planning.yaml             its planning grid, if any
    <floor_dir>/floor<N>_localisation_cloud.pcd    its 3-D cloud, if any
    <floor_dir>/floor<N>_localisation_cloud.json   {"map_id", "floor_index", ...}

A cloud is floor N's only when its .json says so (the rule scripts/
nav_service.sh applies at start): a cloud with no record, or another map's or
floor's, is never used. The nodes take `floor_dir`, `map_id` and `floor` (the
one they start on) as parameters; with no `floor_dir` they run on their one
`cloud_pcd`, exactly as before floors.

SELECTING A FLOOR (the cloud localiser). /cloud_localiser/floor, std_msgs/
String, RELIABLE + VOLATILE: {"map_id": str, "floor": n}, sent by the bridge's
nav relay on SET_FLOOR (robot_bridge/floor_switch.py). Another map's is
ignored; the node loads floor n's prepared map and starts over on it, and its
status names the floor it runs on from then.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from typing import Dict, Optional

FLOOR_SELECT_TOPIC = "/cloud_localiser/floor"


@dataclass(frozen=True)
class FloorCloud:
    floor: int
    pcd: str
    planning_yaml: Optional[str]


def _recorded_as(pcd: str, map_id: str, floor: int) -> bool:
    try:
        with open(pcd[:-4] + ".json", encoding="utf-8") as handle:
            doc = json.load(handle)
    except (OSError, ValueError):
        return False
    return isinstance(doc, dict) and doc.get("map_id") == map_id and doc.get("floor_index") == floor


def floor_cloud(floor_dir: str, map_id: str, floor: int) -> Optional[FloorCloud]:
    """Floor `floor`'s cloud in `floor_dir`, or None when it has none this
    map's record vouches for."""
    if not floor_dir or not map_id or type(floor) is not int or floor < 0:
        return None
    pcd = os.path.join(floor_dir, "floor{}_localisation_cloud.pcd".format(floor))
    if not os.path.isfile(pcd) or not _recorded_as(pcd, map_id, floor):
        return None
    planning = os.path.join(floor_dir, "floor{}_planning.yaml".format(floor))
    return FloorCloud(floor, pcd, planning if os.path.isfile(planning) else None)


def floor_clouds(floor_dir: str, map_id: str) -> Dict[int, FloorCloud]:
    """Every floor in `floor_dir` with a cloud of its own, by index."""
    out: Dict[int, FloorCloud] = {}
    try:
        names = os.listdir(floor_dir) if floor_dir else []
    except OSError:
        return out
    for name in names:
        if not (name.startswith("floor") and name.endswith("_localisation_cloud.pcd")):
            continue
        digits = name[len("floor"):-len("_localisation_cloud.pcd")]
        if not digits.isdigit():
            continue
        found = floor_cloud(floor_dir, map_id, int(digits))
        if found is not None:
            out[found.floor] = found
    return out


def parse_floor_select(data, map_id: str) -> "int | str":
    """A /cloud_localiser/floor message: the floor to run on, or why it is
    ignored (not this map's, malformed)."""
    try:
        obj = json.loads(data)
    except (TypeError, ValueError):
        return "not JSON"
    if not isinstance(obj, dict):
        return "not an object"
    if obj.get("map_id") != map_id:
        return "map {!r}'s, not {!r}'s".format(obj.get("map_id"), map_id)
    floor = obj.get("floor")
    if type(floor) is not int or floor < 0:
        return "floor must be a floor index"
    return floor


# --- stairwell columns (2026-12-12) ---------------------------------------------------
# Each floor's cloud stops ~4 m above its floor (cloud_localiser.MAP_Z_BAND), so
# the 2F cloud ends just under 3F's floor: on the top half of the last flight
# the lidar sees the stairwell and 3F above that cut, and in a simulation of
# PICT's SW staircase (synthetic Mid-360 frames from the 2F+3F clouds, the
# body pitched 30 deg on the flights) the localiser lost the robot 0.3 m
# below the top, before the floor swap. So a floor's map also holds, round
# every staircase that joins it to a PLACED neighbour, the neighbour's points
# inside the staircase's box + COLUMN_MARGIN_M, moved into this floor's frame
# through the two placements -- everything the robot sees from the flights and
# from either end. Those points sit outside the floor's band, so the map gets
# a column (CloudMap.tall) saying they belong to it there.
#
# Inputs, all beside the clouds (robot_bridge/floors.py THE FILES):
#   building.json     {"floors": [{"index", "placement": {dx_m, dy_m, dz_m, dyaw_deg} | null}]}
#   staircases.json   {"staircases": [{"lower_floor", "upper_floor", "path": [{start_xyz, end_xyz}]}]}
#   floor<N>_localisation_cloud.json   its "floor_z_m"
# Floor 0 with no placement is the identity; any other floor without one is not
# placed and is never joined (as floors.py rules).

COLUMN_MARGIN_M = 1.5
BUILDING_FILE = "building.json"
STAIRCASES_FILE = "staircases.json"


def _read_json(path: str):
    try:
        with open(path, encoding="utf-8") as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return None


def _placements(floor_dir: str, map_id: str) -> Dict[int, tuple]:
    doc = _read_json(os.path.join(floor_dir, BUILDING_FILE))
    out: Dict[int, tuple] = {}
    if not isinstance(doc, dict) or doc.get("map_id") not in (None, map_id):
        return out
    for f in doc.get("floors") or []:
        if not isinstance(f, dict) or type(f.get("index")) is not int:
            continue
        p = f.get("placement")
        if p is None:
            if f["index"] == 0:
                out[0] = (0.0, 0.0, 0.0, 0.0)
            continue
        try:
            # floors.placement_problem's rule: confirmed, or same_source;
            # an older record without a status counts as confirmed.
            status, method = p.get("status"), p.get("method")
            if status is not None and status != "confirmed" and method != "same_source":
                continue
            if status == "stale":
                continue
            out[f["index"]] = (float(p["dx_m"]), float(p["dy_m"]), float(p.get("dz_m") or 0.0),
                               math.radians(float(p.get("dyaw_deg") or 0.0)))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def _floor_z(pcd: str) -> Optional[float]:
    doc = _read_json(pcd[:-4] + ".json")
    try:
        return float(doc["floor_z_m"])
    except (KeyError, TypeError, ValueError):
        return None


def _to_floor(points, src: tuple, dst: tuple):
    """(N, 3) points from floor `src`'s frame to `dst`'s, through the building."""
    import numpy as np
    c, s = math.cos(src[3]), math.sin(src[3])
    b = np.column_stack([c * points[:, 0] - s * points[:, 1] + src[0],
                         s * points[:, 0] + c * points[:, 1] + src[1], points[:, 2] + src[2]])
    b -= np.array(dst[:3])
    c, s = math.cos(-dst[3]), math.sin(-dst[3])
    return np.column_stack([c * b[:, 0] - s * b[:, 1], s * b[:, 0] + c * b[:, 1], b[:, 2]])


def stairwell_extension(floor_dir: str, map_id: str, floor: int, read_xyz,
                        band=(-0.3, 4.0), margin_m: float = COLUMN_MARGIN_M, why: Optional[list] = None):
    """(points (N, 3), columns (K, 6), key str) to add to floor `floor`'s map
    (see above), or None when no staircase joins it to a placed floor that has
    a cloud. `read_xyz(pcd)` reads a cloud; `band` is the localiser's
    MAP_Z_BAND; `key` changes whenever the inputs do (the map cache's key).
    `why`, given, collects the reason for each staircase left out, and for a
    None: a column missing near the top of a flight loses the robot there."""
    why = why if why is not None else []
    import hashlib
    import numpy as np
    if not floor_dir or type(floor) is not int:
        return None
    stairs = _read_json(os.path.join(floor_dir, STAIRCASES_FILE))
    if not isinstance(stairs, dict) or stairs.get("map_id") not in (None, map_id):
        why.append("no {} of this map".format(STAIRCASES_FILE))
        return None
    placements = _placements(floor_dir, map_id)
    here = floor_cloud(floor_dir, map_id, floor)
    if here is None or floor not in placements:
        why.append("this floor has no cloud" if here is None else "this floor is not placed")
        return None
    fz_here = _floor_z(here.pcd)
    clouds: Dict[int, object] = {}
    pts_out, cols, key = [], [], hashlib.sha256()
    for sc in stairs.get("staircases") or []:
        try:
            lower, upper = int(sc["lower_floor"]), int(sc["upper_floor"])
            xy = np.array([v[:2] for seg in sc["path"] for v in (seg["start_xyz"], seg["end_xyz"])], dtype=float)
        except (KeyError, TypeError, ValueError, IndexError):
            why.append("a staircase without floors or a path")
            continue
        if floor not in (lower, upper) or len(xy) == 0:
            continue
        other = upper if floor == lower else lower
        theirs = floor_cloud(floor_dir, map_id, other)
        if theirs is None or other not in placements or lower not in placements:
            why.append("{}: floor {} {}".format(sc.get("staircase_id"), other,
                                               "has no cloud" if theirs is None else "is not placed"))
            continue
        fz_other = _floor_z(theirs.pcd)
        if fz_here is None or fz_other is None:
            why.append("{}: no floor_z_m in a cloud's record".format(sc.get("staircase_id")))
            continue
        # The staircase's box (its path is in the LOWER floor's frame), in ours.
        lo, hi = xy.min(axis=0) - margin_m, xy.max(axis=0) + margin_m
        corners = np.array([[lo[0], lo[1], 0], [lo[0], hi[1], 0], [hi[0], lo[1], 0], [hi[0], hi[1], 0]])
        if floor != lower:
            corners = _to_floor(corners, placements[lower], placements[floor])
        b0, b1 = corners[:, :2].min(axis=0), corners[:, :2].max(axis=0)
        if other not in clouds:
            clouds[other] = np.asarray(read_xyz(theirs.pcd), dtype=np.float64).reshape(-1, 3)
        moved = _to_floor(clouds[other], placements[other], placements[floor])
        # Where the other floor's floor sits above ours, in our frame's heights.
        step = (fz_other + placements[other][2] - placements[floor][2]) - fz_here
        rel = moved[:, 2] - fz_here
        inside = np.all((moved[:, :2] >= b0) & (moved[:, :2] <= b1), axis=1)
        outside_band = (rel > band[1]) | (rel < band[0])
        pts_out.append(moved[inside & outside_band])
        zlo, zhi = (band[0], step + band[1]) if step > 0 else (step + band[0], band[1])
        cols.append((b0[0], b0[1], b1[0], b1[1], zlo, zhi))
        key.update(json.dumps([sc.get("staircase_id"), other, placements[other], placements[floor],
                               round(margin_m, 3), list(band)], sort_keys=True).encode())
        with open(theirs.pcd, "rb") as handle:
            key.update(hashlib.sha256(handle.read()).digest())
    if not cols:
        return None
    return np.concatenate(pts_out), np.array(cols, dtype=np.float64), key.hexdigest()[:16]


def carry_height(floor_dir: str, map_id: str, src: Optional[int], dst: int, lidar_z: Optional[float]) -> Optional[float]:
    """A lidar height in floor `src`'s frame, in floor `dst`'s (their
    placements' dz), or None when either floor is not placed or it is unknown."""
    if lidar_z is None or src is None or type(src) is not int:
        return None
    placements = _placements(floor_dir, map_id)
    if src not in placements or dst not in placements:
        return None
    return float(lidar_z) + placements[src][2] - placements[dst][2]
