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
