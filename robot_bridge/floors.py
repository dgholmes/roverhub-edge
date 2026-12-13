"""The floors of a multi-floor map on this device (schema 0.0.45, spec
2026-12-10 "Multi-floor maps and stair missions" sections 5 and 8).

WHY
---
Until 0.0.45 a device held ONE floor of its map: "Use this map" downloaded the
chosen floor and restarted the nav stack on it. A robot that climbs stairs
must hold every floor and swap in place (SET_FLOOR, floor_switch.py). This
module is the floors' plain facts, with no I/O beyond reading and writing the
small records beside the maps, and nothing that needs the 0.0.45 schema: a
device whose shared/ is older imports it unchanged.

THE FILES (MAPS_ROOT/<map_id>/, written by map_sync.py)
---------
    floor<i>_localisation.{pgm,yaml}   per floor held (AMCL's grid)
    floor<i>_planning.{pgm,yaml}       per floor held, when it has one
    floor<i>_localisation_cloud.{pcd,json}   per floor, when the cloud has one
    zones.json        every floor's zones, each naming its `floor`
    staircases.json   SiteMap.staircases (nav_zones.py reads it)
    building.json     {"version": 1, "map_id", "building_hash": str | null,
                       "floors": [{"index", "label", "content_hash",
                                   "placement": {...} | null}]}

A floor is HELD when its localisation yaml is there; the active one is the
console's choice (nav_map_choice.py), which SET_FLOOR moves.

THE HASH PER FLOOR
------------------
A floor's content hash (shared/schemas/map_hash.py) covers that floor's grids
and only ITS zones (spec 5.2): zones.json carries every floor's, so the edge
filters them before hashing. A zone without `floor` is floor 0, so a
single-floor map hashes exactly as it always did (test_floors.py pins that).

PLACEMENTS (spec 5.1)
---------------------
`MapFloor.placement` says where a floor's frame sits in the building frame,
which is floor 0's: (dx_m, dy_m, dyaw_deg) -- dz_m too, unused here, because
every floor is levelled. Floor 0 with no placement is the identity; any other
floor with none is NOT PLACED, and no pose is ever carried into or out of it.
A pose on floor `src` maps onto floor `dst` as T_dst^-1 . T_src.
"""
from __future__ import annotations

import inspect
import json
import logging
import math
import os
import re
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Mapping, Optional, Tuple

logger = logging.getLogger("robot_bridge.floors")

BUILDING_FILE = "building.json"
BUILDING_FILE_VERSION = 1
STAIRCASES_FILE = "staircases.json"
STAIRCASES_FILE_VERSION = 1
_FLOOR_YAML_RE = re.compile(r"floor(\d+)_localisation\.yaml")

# Placement statuses a derived pose may be carried through without more
# said: "confirmed". "stale" (matched against grids that changed since, spec
# 5.1) never is. "proposed" is, exactly when the placement came with the
# floor's own survey ("same_source": one survey walked both floors, so the
# frames are one) -- the backend's rule for a route that climbs, which is
# shared's maps.placement_problem; usable_for_pose applies that very function
# when shared/ has it (0.0.45), and the same rule written out when it does not.
USABLE_PLACEMENT_STATUSES = frozenset({"confirmed"})


class FloorError(ValueError):
    """A floor fact that cannot be used. The message starts with its
    REJECTED_ code when it is a command's refusal."""


# --- zones per floor ---------------------------------------------------------------


def zone_floor(zone: Any) -> int:
    """The floor a zone (a MapZone model or a zones.json dict) is on; absent
    or null is 0."""
    value = zone.get("floor") if isinstance(zone, Mapping) else getattr(zone, "floor", 0)
    if value is None:
        return 0
    if type(value) is not int or value < 0:
        raise FloorError(f"zone {zone.get('zone_id') if isinstance(zone, Mapping) else zone!r} has floor "
                         f"{value!r}, not a floor index")
    return value


def zones_on_floor(zones: Iterable[Any], floor_index: int) -> List[Any]:
    return [zone for zone in zones if zone_floor(zone) == floor_index]


def _shared_takes_floor() -> Optional[str]:
    """The keyword shared's hash_device_files takes a floor by, when a newer
    shared/ filters zones itself; None otherwise."""
    try:
        from shared.schemas.map_hash import hash_device_files
    except ImportError:
        return None
    try:
        params = inspect.signature(hash_device_files).parameters
    except (TypeError, ValueError):
        return None
    for name in ("floor_index", "floor"):
        if name in params:
            return name
    return None


def floor_content_hash(map_id: str, map_yaml: str, planning_yaml: Optional[str], zones_file: str,
                       floor_index: int) -> str:
    """The content hash of one floor's files on this device: its grids and
    only its zones (THE HASH PER FLOOR). Raises shared's MapHashError (a
    ValueError) or ImportError on a shared/ older than 0.0.20."""
    from shared.schemas import map_hash as mh

    keyword = _shared_takes_floor()
    if keyword is not None:
        return mh.hash_device_files(map_id, map_yaml, planning_yaml, zones_file, **{keyword: floor_index})
    localisation = mh.grid_entry_from_yaml(map_yaml)
    planning = mh.grid_entry_from_yaml(planning_yaml) if planning_yaml else None
    _, zones = mh.zones_from_file(zones_file)
    try:
        mine = zones_on_floor(zones, floor_index)
    except FloorError as exc:
        raise mh.MapHashError(str(exc)) from None
    return mh.content_hash(map_id, localisation, planning, mh.zone_entries(mine))


def floor_index_of(floor_id) -> Optional[int]:
    """A goal's floor_id as a MapFloor.index (0.0.45: the console and the
    backend send str(index)), or None when it does not name one (an older
    console's free-form id)."""
    if isinstance(floor_id, int) and not isinstance(floor_id, bool):
        return floor_id if floor_id >= 0 else None
    if isinstance(floor_id, str) and floor_id.isdigit():
        return int(floor_id)
    return None


# --- the floors held -----------------------------------------------------------------


def floor_paths(map_dir: str, floor_index: int) -> Tuple[str, str]:
    """(localisation yaml, planning yaml) of a floor in a map directory."""
    stem = os.path.join(map_dir, f"floor{int(floor_index)}_")
    return stem + "localisation.yaml", stem + "planning.yaml"


def held_floors(map_dir: Optional[str]) -> List[int]:
    """The floors whose localisation yaml is in `map_dir`, ascending. [] for
    no directory, or one that cannot be read."""
    if not map_dir:
        return []
    try:
        names = os.listdir(map_dir)
    except OSError:
        return []
    out = []
    for name in names:
        match = _FLOOR_YAML_RE.fullmatch(name)
        if match:
            out.append(int(match.group(1)))
    return sorted(out)


def floor_hashes(map_id: str, map_dir: Optional[str], zones_file: str,
                 active: Optional[Tuple[int, Optional[str]]] = None) -> Dict[str, str]:
    """{str(floor): content hash} for every floor held in `map_dir` that
    hashes (a floor whose files cannot be hashed is not reported: it is not
    usable). `active` (floor, its hash), when the active floor's files are
    not under `map_dir` (a device set up by hand) or were hashed already.
    Never raises. Blocking."""
    out: Dict[str, str] = {}
    for index in held_floors(map_dir):
        loc, planning = floor_paths(map_dir, index)
        try:
            out[str(index)] = floor_content_hash(map_id, loc, planning if os.path.isfile(planning) else None,
                                                 zones_file, index)
        except Exception as exc:  # noqa: BLE001 -- a floor that cannot be hashed is simply not held
            logger.warning("floor %d of map %s cannot be hashed, so it is not reported as held: %s", index,
                           map_id, exc)
    if active is not None:
        index, value = active
        if value:
            out[str(index)] = value
        else:
            out.pop(str(index), None)
    return out


# --- placements --------------------------------------------------------------------------


@dataclass(frozen=True)
class Placement:
    """Where a floor's frame sits in the building frame (floor 0's)."""

    dx_m: float
    dy_m: float
    dyaw_deg: float
    dz_m: float = 0.0
    status: Optional[str] = None
    method: Optional[str] = None

    @staticmethod
    def identity() -> "Placement":
        return Placement(0.0, 0.0, 0.0, 0.0, "confirmed")


def _number(value, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise FloorError(f"placement {name} {value!r} is not a finite number")
    return float(value)


def parse_placement(raw: Any) -> Optional[Placement]:
    """A FloorPlacement (dict or model) as a Placement, None for None."""
    if raw is None:
        return None
    get = raw.get if isinstance(raw, Mapping) else (lambda key, default=None: getattr(raw, key, default))
    status = get("status")
    method = get("method")
    return Placement(_number(get("dx_m", 0.0), "dx_m"), _number(get("dy_m", 0.0), "dy_m"),
                     _number(get("dyaw_deg", 0.0), "dyaw_deg"), _number(get("dz_m", 0.0) or 0.0, "dz_m"),
                     status if isinstance(status, str) else None, method if isinstance(method, str) else None)


def placement_of(floor_index: int, raw: Any) -> Optional[Placement]:
    """A floor's placement, floor 0's None being the identity (spec 5.1)."""
    placement = parse_placement(raw)
    if placement is None and floor_index == 0:
        return Placement.identity()
    return placement


def floor_to_floor(src: Placement, dst: Placement, x: float, y: float, yaw: float) -> Tuple[float, float, float]:
    """A pose (x, y, yaw radians) in floor `src`'s frame, in floor `dst`'s:
    T_dst^-1 . T_src (PLACEMENTS)."""
    a = math.radians(src.dyaw_deg)
    bx = src.dx_m + math.cos(a) * x - math.sin(a) * y
    by = src.dy_m + math.sin(a) * x + math.cos(a) * y
    b = math.radians(dst.dyaw_deg)
    rx, ry = bx - dst.dx_m, by - dst.dy_m
    out_x = math.cos(b) * rx + math.sin(b) * ry
    out_y = -math.sin(b) * rx + math.cos(b) * ry
    out_yaw = math.atan2(math.sin(yaw + a - b), math.cos(yaw + a - b))
    return out_x, out_y, out_yaw


def placement_problem(floor_index: int, placement: Optional[Placement]) -> Optional[str]:
    """None, "unplaced", "stale" or "proposed": shared's maps.placement_problem
    (the backend's rule), or the same rule here on a shared/ without it. A
    Placement whose status is not known (an older building.json) is judged
    as confirmed, as before."""
    if placement is not None and placement.status is None:
        return None
    try:
        from shared.schemas.maps import placement_problem as shared_rule
    except ImportError:
        shared_rule = None
    if shared_rule is not None:
        if floor_index == 0 and placement is not None and placement.status == "confirmed":
            return None
        return shared_rule(floor_index, placement)
    if placement is None:
        return None if floor_index == 0 else "unplaced"
    if placement.status == "stale":
        return "stale"
    if placement.status not in USABLE_PLACEMENT_STATUSES and placement.method != "same_source":
        return "proposed"
    return None


def usable_for_pose(floor_index: int, placement: Optional[Placement]) -> Optional[str]:
    """Why a pose may not be carried through this floor's placement, or None
    (placement_problem: the backend's rule)."""
    problem = placement_problem(floor_index, placement)
    if problem is None:
        return None
    if problem == "unplaced":
        return (f"REJECTED_FLOOR_NOT_PLACED: floor {floor_index} is not placed in the building -- give the "
                "robot's position on it, or place the floor in Map > Floors first")
    why = "stale" if problem == "stale" else "proposed, not from the floor's own survey"
    return (f"REJECTED_FLOOR_NOT_PLACED: floor {floor_index}'s placement is {why}, not confirmed -- confirm "
            "it in Map > Floors, or give the robot's position on the new floor")


# --- building.json and staircases.json -------------------------------------------------


def building_document(map_id: str, site_map: Mapping[str, Any]) -> dict:
    """building.json's content from the cloud's SiteMap dict (spec 8.1). The
    building hash is the cloud's own value, kept verbatim (None when it sends
    none)."""
    floors = []
    for floor in site_map.get("floors") or []:
        floors.append({"index": floor.get("index"), "label": floor.get("label"),
                       "content_hash": floor.get("content_hash"), "placement": floor.get("placement")})
    value = site_map.get("building_hash")
    return {"version": BUILDING_FILE_VERSION, "map_id": map_id,
            "building_hash": value if isinstance(value, str) else None, "floors": floors}


def staircases_document(map_id: str, site_map: Mapping[str, Any]) -> dict:
    return {"version": STAIRCASES_FILE_VERSION, "map_id": map_id,
            "staircases": list(site_map.get("staircases") or [])}


def encode(doc: dict) -> bytes:
    return (json.dumps(doc, indent=2, sort_keys=True) + "\n").encode("utf-8")


@dataclass(frozen=True)
class Building:
    """building.json as read: the cloud's building hash and, per floor, its
    content hash and placement (floor 0's None already the identity)."""

    map_id: str
    building_hash: Optional[str]
    content_hashes: Dict[int, Optional[str]]
    placements: Dict[int, Optional[Placement]]


def active_placements() -> Optional[Dict[int, Optional[Placement]]]:
    """The placements of the map the console chose for this device
    (nav_map_choice + its building.json), or None: no choice, no record, or
    one that cannot be read (logged). Stairs descents anchor on them."""
    try:
        import nav_map_choice
        choice = nav_map_choice.read()
    except Exception as exc:  # noqa: BLE001
        logger.warning("floors: the map choice cannot be read (%s)", exc)
        return None
    if choice is None:
        return None
    try:
        building = read_building(os.path.dirname(choice.map_yaml), choice.map_id)
    except FloorError as exc:
        logger.warning("floors: %s", exc)
        return None
    return dict(building.placements) if building is not None else None


def read_building(map_dir: str, map_id: str) -> Optional[Building]:
    """building.json beside the maps, or None when there is none. Raises
    FloorError for one that cannot be used."""
    path = os.path.join(map_dir, BUILDING_FILE)
    try:
        with open(path, "rb") as handle:
            doc = json.loads(handle.read().decode("utf-8"))
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as exc:
        raise FloorError(f"cannot read {path}: {exc}") from None
    if not isinstance(doc, dict) or doc.get("version") != BUILDING_FILE_VERSION:
        raise FloorError(f"{path} is not a building record this bridge reads")
    if doc.get("map_id") != map_id:
        raise FloorError(f"{path} is map {doc.get('map_id')!r}'s, not {map_id!r}'s")
    hashes: Dict[int, Optional[str]] = {}
    placements: Dict[int, Optional[Placement]] = {}
    for floor in doc.get("floors") or []:
        if not isinstance(floor, dict) or type(floor.get("index")) is not int:
            raise FloorError(f"{path} has a floor without an index")
        index = floor["index"]
        hashes[index] = floor.get("content_hash") if isinstance(floor.get("content_hash"), str) else None
        placements[index] = placement_of(index, floor.get("placement"))
    value = doc.get("building_hash")
    return Building(map_id, value if isinstance(value, str) else None, hashes, placements)
