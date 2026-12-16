"""Send to robot: make this device's map files the console's map (SYNC_MAP, schema 0.0.26).

WHY
---
Nav2 plans on a planning grid, AMCL localises on a localisation grid, and the
bridge enforces a zones file -- all three copied to the device by hand
(guide 15 §3/§3.1). The console edits the map in Missions > Maps, and nothing
sent those edits to the robot: the backend's planning grid moved on, the
device kept planning on the copy made before. The bridge already hashes the
files its nav stack loaded (map_integrity.py) and refuses a goal planned on
another version; this module lets the console make the two equal.

WHAT IT DOES (one SYNC_MAP, MapSync.run)
-----------------------------------------
  1. Downloads the floor from the backend with the bridge's device key
     (CLOUD_API_KEY, cloud_auth.py), as snapshots and run events reach it:
     GET /maps/{id} (the floor's resolution and origin, and the zones),
     GET /maps/{id}/floors/{i}/planning and .../grid (the two PGMs).
  2. Builds the files in a staging directory beside the targets, in exactly
     the formats the device already has: each PGM as a plain 8-bit P5; each
     yaml a copy of the yaml the device has, every line kept (mode,
     thresholds, negate, image...) and only `resolution:` / `origin:`
     rewritten, and only when they differ; zones.json as
     tools/map_prep/planning_grid.py writes it ({"version": 1, "map_id",
     "zones": [{"zone_id", "kind", "label", "polygon", "stairs"?}]}).
  3. Hashes the staged files with map_hash.hash_device_files. Not equal to
     the hash the console sent: fails, nothing touched.
  4. Replaces only the parts whose own hash changed (the localisation grid,
     the planning grid, the zones -- map_hash's per-part entries), and within
     a part only the files whose bytes differ. Each replaced file is first
     copied next to itself as `<name>.bak-<UTC stamp>` (the newest
     BACKUPS_KEPT kept), then the new one is renamed over it atomically.
     The paths are the ones the device already uses -- NAV_MAP_YAML and
     NAV_PLANNING_YAML from the nav stack's env file, each yaml's own
     `image:`, and NAV_ZONES_FILE -- with symlinks followed, so a link stays a
     link. The env files are never changed.
  5. Makes them live without restarting anything: the zones are reloaded in
     place (nav_zones.NavZoneGate.reload, the gate every nav check holds);
     the planning grid is reloaded by the nav relay child
     (nav_relay_process.py LOADING A MAP: served with unknown as occupied
     when the obstacle cloud is on, as nav.launch.py serves it) and, only if
     the localisation grid changed, AMCL's map too -- which makes AMCL start
     over, so the result says `relocalise` and the robot needs Set position.
     Then the device's map hash is recomputed from the real files and must
     equal the console's; it is published with the next registration.
  6. Any failure after a file was replaced: every replaced file is put back
     from its backup (or removed, if it did not exist), the parts that were
     touched are reloaded the same way, the hash is recomputed and published,
     and the command fails with the reason. A restore that itself fails leaves
     the zone gate refusing every goal (fail closed) until a later sync or a
     restart says otherwise.

Every step is logged. Nothing here moves the robot. Refusals before anything
happens (nav off, another map, a walk or a mission running, E-Stop) are the
command sender's (command_sender._sync_map) and the safety gate's; while a
sync runs the gate refuses everything that walks on the map
(safety_manager.MAP_SYNC_LOCKED_COMMAND_TYPES).

USE THIS MAP (USE_NAV_MAP, 0.0.29, MapSync.begin_use)
----------------------------------------------------
Makes another map -- or a first map, on a device that has never had one --
the one this device navigates on. It shares `active` with SYNC_MAP, so the
two never run together and the gate refuses every walk meanwhile. It differs
from a sync in four ways:

  1. the map may be any map, not NAV_MAP_ID's, and NAV_MAP_ID may be empty;
  2. the files are built into MAPS_ROOT/<map_id>/ (~/maps/<map_id>/):
     floor<i>_localisation.{pgm,yaml}, floor<i>_planning.{pgm,yaml} and
     zones.json -- never edited from the old map's files. A yaml already
     there (this map used before) is edited as a sync edits; one that is not
     is written whole (nav2_yaml_text). The staged files must hash to the
     console's version before anything is written, as in a sync;
  3. the choice is recorded in ~/.local/state/roverhub/nav_map.json
     (nav_map_choice.py), which the bridge (config.py) and nav_service.sh read
     over their env files -- neither env file is edited;
  4. the nav stack is restarted the way guide 15 does without sudo: SIGINT to
     roverhub-nav.service's MainPID (the unit has Restart=always), through
     NavServiceSystem so tests never signal anything. Then the bridge switches
     its own map id, hash and zone gate in-process (`on_switch`), and the ack
     says `relocalise`: AMCL starts with no pose on the new map.

Before anything is downloaded it is refused REJECTED_NAV_NOT_INSTALLED when
the unit is not installed or nav_ws is not built, and REJECTED_NAV_NOT_RUNNING
when the unit has no main process (failed or stopped: without sudo nothing
here can start it). A failure before the restart puts back every file it
replaced and the previous choice; once the signal is sent the choice stands
(it is what the stack loads). The restart counts only as a new MainPID with
the unit active, still the same process NAV_RESTART_STABLE_S later; a stack
that does not come back so within NAV_RESTART_WAIT_S fails the command
REJECTED_NAV_NOT_RUNNING and leaves the zone gate refusing every goal. When
that slow restart is the only problem (the zones loaded, the files hash to the
console's version), the bridge keeps watching the unit by the same rule for up
to NAV_RECOVERY_WAIT_S (`_recover_after_slow_restart`): once it is back, and
the bridge still runs that map and the gate still refuses for exactly that
reason, the zones are reloaded and goals are accepted again -- no bridge
restart (rover-jetson 2026-12-09: the old stack took 3.5 min to stop). Zones
that did not load or a hash that differs stay refused until a restart, as
before. The choice write and the SIGINT run together in one worker thread,
shielded, and a cancellation waits for them before deciding whether to undo;
only the download and the build are under PREPARE_BUDGET_S, never the
install. A PID of 1 or below is never signalled (signalable).

THE FRAME (2026-12-10, operator)
--------------------------------
`relocalise` says AMCL's map was reloaded, and AMCL starts over on it. Whether
the robot's saved position (pose_memory.py) still means anything is another
question: it does whenever the map FRAME stayed put, which every map edit
does (Clean 3D, a grid or planning edit, zones). So each sync and each Use
this map of the map already running also says `frame_moved`: the localisation
grid's width, height, resolution or origin differ (map_hash's grid entry
without its pixels -- `grid_frame`), or a side cannot be read. The saved pose
is cleared only then (or for another map id); otherwise it is kept, re-keyed
to the new hash, for the lidar to confirm. The ack's words are unchanged.

THE LOCALISATION CLOUD (2026-12-10, "2D tracks, 3D finds")
---------------------------------------------------------
A map made from an external scan has no survey on the device, so the 3-D
finder (nav_stack/cloud_finder_node.py) had no cloud to search. The backend
now keeps one per scan floor (its maps/localisation_cloud.py: the cleaned scan
points in the map frame, thinned as survey_pipeline/localisation_cloud.py
thins a survey's) and serves it as the floor's artifacts
`localisation_cloud_meta` (the .json, as survey_pipeline writes it: map_id,
floor_index, levelling, floor_z_m, points, voxel_m, z_band_m, sha256 ...) and
`localisation_cloud` (the .pcd, x y z float32, binary). After a sync, and
inside a Use this map before the nav stack restarts, `sync_cloud` fetches the
record; when its sha256 is not the one already beside the map it downloads the
.pcd, checks the sha256 and writes both next to the localisation grid:

    <map dir>/floor<i>_localisation_cloud.pcd   (pcd first, then the json)
    <map dir>/floor<i>_localisation_cloud.json

-- `<map dir>` the directory of the localisation yaml (~/maps/<map_id>/ for a
map chosen from the console) -- and removes the finder's .npz caches of the old
one. nav_service.sh prefers that cloud for the finder. The cloud is not part of
the map hash, never decides `relocalise` or `frame_moved`, and never fails a
command: a backend without it (404), a robot survey's map (the device keeps
its own under ~/surveys), a download that fails or a record that does not name
this map and floor leave everything exactly as before, logged. A sync fetches
it in the background after its ack (`cloud_task`); a finder that is already
running loads a replaced cloud at its next request, one that is not starts at
the next nav start (Use this map restarts it).

Stdlib only (urllib, like snapshots.py and audio_clips.py), and no numpy: the
bridge never imports it. map_hash is imported lazily, like map_integrity does.
"""
from __future__ import annotations

import asyncio
import glob
import hashlib
import json
import logging
import os
import re
import shutil
import signal
import tempfile
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from clock import utc_now
from cloud_auth import auth_headers, describe_refusal
from map_integrity import DEFAULT_NAV_ENV_FILE, DeviceMapHash, device_map_hash, read_nav_env_with_choice

logger = logging.getLogger("robot_bridge.map_sync")

# The order parts are reported in, and the result's words for them
# (shared.schemas.commands.SyncMapPart).
PARTS = ("planning", "localisation", "zones")
ZONES_FILE_VERSION = 1
# Backups kept per replaced file, newest first.
BACKUPS_KEPT = 3
# One download. A floor's grid is a few MB. The device's map budget sets it
# (map_budget.py: RAM / 16 within 64 MiB .. 1 GiB, MAP_MAX_DOWNLOAD_BYTES in
# .env); 64 MiB is what a host that cannot read its RAM gets.
MAX_DOWNLOAD_BYTES = 64 * 1024 * 1024
HTTP_TIMEOUT_S = 30.0
# The whole sync ends inside the schema's SYNC_MAP_BUDGET_S (240 s), which the
# command sender adds to its ack wait. Before any file is touched -- reading
# the device's files, the three downloads, building and hashing -- it may take
# PREPARE_BUDGET_S, and is simply abandoned past it (nothing to restore).
# After that only map reloads wait on anything: at most two forward and two
# restoring, each bounded by nav_link.LOAD_MAP_TIMEOUT_S (30 s). 90 + 4 x 30 =
# 210 s, leaving room for the file copies and the hashes.
PREPARE_BUDGET_S = 90.0


class MapSyncError(Exception):
    """The sync failed. The message is the command's failure reason."""


class MapSyncBusy(MapSyncError):
    """Another sync is running."""


class MapSyncRefused(MapSyncError):
    """A failure whose message starts with its REJECTED_ code and is the
    command's failure reason as it is: refused before anything was downloaded
    or written, or (REJECTED_NAV_NOT_RUNNING) a nav stack that did not come
    back after the switch."""


# --- the cloud ----------------------------------------------------------------


def http_fetch(cloud_api_url: str, api_key: str = "", timeout_s: float = HTTP_TIMEOUT_S,
               max_bytes: int = MAX_DOWNLOAD_BYTES) -> Callable[[str], bytes]:
    """A blocking GET of `path` on the cloud, with the device key: what the
    sync downloads with. Raises MapSyncError with a readable reason."""
    base = cloud_api_url.rstrip("/")

    def fetch(path: str) -> bytes:
        if not base:
            raise MapSyncError("no cloud address on this bridge (CLOUD_API_URL)")
        url = base + path
        request = urllib.request.Request(url, headers={"Accept": "*/*", **auth_headers(api_key)})
        try:
            with urllib.request.urlopen(request, timeout=timeout_s) as response:
                data = response.read(max_bytes + 1)
        except urllib.error.HTTPError as exc:
            why = describe_refusal(exc.code) or f"the cloud answered {exc.code}"
            raise MapSyncError(f"could not download {path}: {why}") from None
        except (urllib.error.URLError, OSError, ValueError) as exc:
            raise MapSyncError(f"could not reach the cloud at {base} for {path}: "
                               f"{getattr(exc, 'reason', exc)}") from None
        if len(data) > max_bytes:
            raise MapSyncError(f"{path} is larger than {max_bytes} bytes; refusing it")
        return data

    return fetch


def grid_too_large(floor: dict, budget: Optional[dict]) -> Optional[str]:
    """Why floor `floor` (a MapFloor dict) is too large for this device, or
    None. Checked on the cloud's figures before anything is downloaded."""
    if not budget:
        return None
    limit = budget.get("max_grid_cells")
    size = floor.get("size_cells")
    if not isinstance(limit, int) or not isinstance(size, list) or len(size) != 2:
        return None
    try:
        cells = int(size[0]) * int(size[1])
    except (TypeError, ValueError):
        return None
    if cells <= limit:
        return None
    return (f"floor {floor.get('index')} is {size[0]} x {size[1]} = {cells:,} cells, more than this device "
            f"holds ({limit:,} cells, its map budget); use a coarser grid or raise MAP_BUDGET_GRID_CELLS "
            f"after measuring the device")


# --- the device's files ---------------------------------------------------------


@dataclass(frozen=True)
class NavFiles:
    """The files this device's nav runs on, symlinks followed: what a sync
    replaces. `planning_*` None when the nav stack has no planning grid."""

    map_yaml: str
    map_pgm: str
    planning_yaml: Optional[str]
    planning_pgm: Optional[str]
    zones_file: str
    # The nav stack's own settings (its env file), for serving the planning
    # grid as its launch does. Normalised the way scripts/nav_service.sh does.
    nav2: str = "true"
    obstacle_cloud: str = "auto"

    def paths(self) -> List[str]:
        return [p for p in (self.map_yaml, self.map_pgm, self.planning_yaml, self.planning_pgm,
                            self.zones_file) if p is not None]


def _real(path: str) -> str:
    return os.path.realpath(os.path.expanduser(path))


def _image_of(yaml_path: str) -> str:
    from shared.schemas.map_hash import MapHashError, read_nav2_yaml

    try:
        image, _, _ = read_nav2_yaml(yaml_path)
    except MapHashError as exc:
        raise MapSyncError(f"cannot read the map yaml this robot loads: {exc}") from None
    return _real(image)


def _nav2_setting(value: str) -> str:
    """nav_service.sh's reading of NAV_NAV2: true|1|yes, false|0|no; empty is true."""
    word = (value or "true").strip().lower()
    if word in ("true", "1", "yes"):
        return "true"
    if word in ("false", "0", "no"):
        return "false"
    raise MapSyncError(f"NAV_NAV2 in the nav stack's env file is {value!r}, not true or false")


def resolve_nav_files(zones_file: str, nav_env_file: str = "") -> NavFiles:
    """The files to replace, read the way map_integrity hashes them. Raises
    MapSyncError when the device is not set up to have them replaced."""
    if not zones_file:
        raise MapSyncError("NAV_ZONES_FILE is not set on this bridge")
    env_file = os.path.expanduser(nav_env_file or DEFAULT_NAV_ENV_FILE)
    try:
        # The console's map choice (nav_map_choice.py) over nav.env's maps,
        # as nav_service.sh reads them.
        env = read_nav_env_with_choice(env_file)
    except (OSError, ValueError) as exc:
        raise MapSyncError(f"cannot read the nav stack's env file {env_file} or the map choice: {exc}") from None
    if not env.get("NAV_MAP_YAML"):
        raise MapSyncError(f"{env_file} sets no NAV_MAP_YAML")
    map_yaml = _real(env["NAV_MAP_YAML"])
    if not os.path.isfile(map_yaml):
        raise MapSyncError(f"there is no localisation map at {map_yaml} (NAV_MAP_YAML) -- copy one by "
                           "hand first (guide 15, section 3)")
    planning_yaml = _real(env["NAV_PLANNING_YAML"]) if env.get("NAV_PLANNING_YAML") else None
    if planning_yaml is not None and not os.path.isfile(planning_yaml):
        raise MapSyncError(f"there is no planning grid at {planning_yaml} (NAV_PLANNING_YAML) -- copy one "
                           "by hand first (guide 15, section 3.1)")
    files = NavFiles(
        map_yaml=map_yaml, map_pgm=_image_of(map_yaml),
        planning_yaml=planning_yaml, planning_pgm=_image_of(planning_yaml) if planning_yaml else None,
        zones_file=_real(zones_file),
        nav2=_nav2_setting(env.get("NAV_NAV2", "")),
        obstacle_cloud=(env.get("NAV_OBSTACLE_CLOUD") or "auto").strip().lower(),
    )
    paths = files.paths()
    if len(set(paths)) != len(paths):
        raise MapSyncError("two of this robot's map files are the same file ({}); refusing to replace "
                           "them".format(", ".join(paths)))
    return files


# --- building the new files -----------------------------------------------------


def canonical_pgm(data: bytes, where: str) -> bytes:
    """The PGM as a plain 8-bit P5 with no comment, pixels byte for byte (the
    hash covers only the pixels; map_server and unknown_as_occupied read it)."""
    from shared.schemas.map_hash import MapHashError, pgm_pixels

    try:
        width, height, pixels = pgm_pixels(data, where)
    except MapHashError as exc:
        raise MapSyncError(f"the cloud's {where} is not a usable grid: {exc}") from None
    return b"P5\n%d %d\n255\n" % (width, height) + pixels


def _yaml_number(value: float) -> str:
    """A float as a yaml number that reads back as exactly `value`. repr's
    shortest form, unless it is an exponent (YAML 1.1 readers such as PyYAML
    read `1e-05` as text)."""
    value = float(value) + 0.0
    text = repr(value)
    if "e" in text or "E" in text:
        text = format(value, ".17f").rstrip("0")
        if text.endswith("."):
            text += "0"
    return text


_KEY_LINE = re.compile(r"^(\s*)(resolution|origin|image)\s*:(.*?)(\r?\n)?$")


def _key_lines(text: str) -> Tuple[List[str], Dict[str, int]]:
    lines = text.splitlines(keepends=True)
    where: Dict[str, int] = {}
    for number, line in enumerate(lines):
        match = _KEY_LINE.match(line)
        if match:
            key = match.group(2)
            if key in where:
                raise MapSyncError(f"the map yaml names {key} twice; refusing to edit it")
            where[key] = number
    for key in ("image", "resolution", "origin"):
        if key not in where:
            raise MapSyncError(f"the map yaml has no {key} line")
    return lines, where


def _set_line(lines: List[str], number: int, key: str, value: str) -> None:
    match = _KEY_LINE.match(lines[number])
    assert match is not None
    lines[number] = f"{match.group(1)}{key}: {value}{match.group(4) or ''}"


def edit_nav2_yaml(text: str, resolution: float, origin_xy: Tuple[float, float]) -> str:
    """`text` (a Nav2 map yaml the device has) with `resolution` and the
    origin's x, y set, every other line untouched -- the origin's yaw is kept
    as written. A line whose value is already that number is left as it is."""
    lines, where = _key_lines(text)
    current_res = lines[where["resolution"]].split(":", 1)[1].split("#", 1)[0].strip()
    try:
        same_res = float(current_res) == float(resolution)
    except ValueError:
        same_res = False
    if not same_res:
        _set_line(lines, where["resolution"], "resolution", _yaml_number(resolution))
    current_origin = lines[where["origin"]].split(":", 1)[1].split("#", 1)[0].strip().strip("[] ")
    parts = [part.strip() for part in current_origin.split(",")]
    if len(parts) != 3:
        raise MapSyncError("the map yaml's origin is not [x, y, yaw]")
    try:
        same_origin = (float(parts[0]), float(parts[1])) == (float(origin_xy[0]), float(origin_xy[1]))
    except ValueError:
        same_origin = False
    if not same_origin:
        _set_line(lines, where["origin"], "origin",
                  f"[{_yaml_number(origin_xy[0])}, {_yaml_number(origin_xy[1])}, {parts[2]}]")
    return "".join(lines)


def with_image(text: str, image_path: str) -> str:
    """`text` with its image line naming `image_path` (the staged copy that
    is hashed: the hash reads the pixels the image line names)."""
    lines, where = _key_lines(text)
    _set_line(lines, where["image"], "image", image_path)
    return "".join(lines)


# A Nav2 map yaml written whole, for "Use this map" (USE_NAV_MAP) on a device
# that has no yaml of its own to edit (spec 2026-11-20 section 4.4, "Any
# robot, any map"). Trinary, as every map in this system is read.
#
# free_thresh is 0.196, NOT the 0.25 the spec and the task brief name: the
# backend's grids mark unknown cells 205, which map_server reads as
# occ = (255 - 205) / 255 = 0.196, and a cell is free when occ < free_thresh.
# At 0.25 every unknown cell would load as FREE -- the planner would plan
# through space nobody has seen, and unknown_as_occupied.py (which turns
# unknown into lethal for the planning grid) would find none to turn. 0.196 is
# what the pipeline writes (pipeline.py, map_prep/pcd_to_floorgrid.py) and
# what the backend counts with (maps/store.py FREE_THRESH), so 205 stays
# unknown. The content hash does not cover the thresholds either way.
NAV2_OCCUPIED_THRESH = 0.65
NAV2_FREE_THRESH = 0.196


def nav2_yaml_text(image_path: str, resolution: float, origin_xy: Tuple[float, float]) -> str:
    """A complete Nav2 map yaml naming `image_path`."""
    lines = [
        f"image: {image_path}",
        "mode: trinary",
        f"resolution: {_yaml_number(resolution)}",
        f"origin: [{_yaml_number(origin_xy[0])}, {_yaml_number(origin_xy[1])}, 0.0]",
        "negate: 0",
        f"occupied_thresh: {NAV2_OCCUPIED_THRESH}",
        f"free_thresh: {NAV2_FREE_THRESH}",
    ]
    return "".join(line + "\n" for line in lines)


def zones_document(map_id: str, zones: List[dict]) -> bytes:
    """zones.json, as tools/map_prep/planning_grid.py writes it, from the
    backend's MapZone dicts. Labels are kept (the hash leaves them out)."""
    out = []
    for zone in zones:
        entry = {"zone_id": zone.get("zone_id"), "kind": zone.get("kind"), "label": zone.get("label"),
                 "polygon": [[float(p[0]), float(p[1])] for p in (zone.get("polygon") or [])]}
        if zone.get("kind") == "stairs":
            stairs = zone.get("stairs") or {}
            entry["stairs"] = {
                "bottom_xy_m": stairs.get("bottom_xy_m"), "top_xy_m": stairs.get("top_xy_m"),
                "length_m": stairs.get("length_m"), "lower_floor": stairs.get("lower_floor"),
                "upper_floor": stairs.get("upper_floor"),
            }
            if stairs.get("nav_crossing") is True:
                # 0.0.59: only when on, so every other zones.json is byte for
                # byte what it was (and hashes as the console's does).
                entry["stairs"].update(nav_crossing=True, rise_m=stairs.get("rise_m"),
                                       steps=stairs.get("steps"))
        floor = zone.get("floor")
        if isinstance(floor, int) and not isinstance(floor, bool) and floor != 0:
            # FLOORS (0.0.45): only when not floor 0, so a single-floor map's
            # zones.json is byte for byte what it was.
            entry["floor"] = floor
        out.append(entry)
    doc = {"version": ZONES_FILE_VERSION, "map_id": map_id, "zones": out}
    return (json.dumps(doc, indent=2) + "\n").encode("utf-8")


@dataclass
class Plan:
    """What a sync writes: target path -> new bytes, per part, for the parts
    that changed. `staged_hash` is the staged files' content hash.
    `frame_moved`: the localisation grid changed and its frame with it
    (THE FRAME); False when it did not change or only its pixels did."""

    staged_hash: str
    changed: List[str]
    writes: Dict[str, Dict[str, bytes]] = field(default_factory=dict)
    frame_moved: bool = False
    # building.json and staircases.json (FLOORS): written after the files
    # verify, outside the hash. Path -> bytes.
    extras: Dict[str, bytes] = field(default_factory=dict)


# map_hash's grid entry, less its pixels: what places the grid in the map frame.
FRAME_KEYS = ("width", "height", "resolution_m", "origin_xy_m")


def grid_frame(entry) -> Optional[tuple]:
    """The frame of a map_hash grid entry (FRAME_KEYS), or None when there is
    no entry or it could not be read ("unreadable")."""
    if not isinstance(entry, dict) or any(key not in entry for key in FRAME_KEYS):
        return None
    return tuple(tuple(entry[key]) if isinstance(entry[key], list) else entry[key] for key in FRAME_KEYS)


def frame_moved(before, after) -> bool:
    """Whether two map_hash grid entries put their grids in different frames
    (THE FRAME). A side that cannot be read counts as moved: never keep a
    saved pose on a guess."""
    old, new = grid_frame(before), grid_frame(after)
    return old is None or new is None or old != new


def yaml_grid_entry(yaml_path: Optional[str]):
    """map_hash's grid entry of the grid a Nav2 yaml names, or None when it
    cannot be read. Blocking."""
    from shared.schemas.map_hash import MapHashError, grid_entry_from_yaml

    if not yaml_path:
        return None
    try:
        return grid_entry_from_yaml(yaml_path)
    except (MapHashError, OSError, ValueError, TypeError):
        return None


def _read(path: str) -> Optional[bytes]:
    try:
        with open(path, "rb") as handle:
            return handle.read()
    except OSError:
        return None


def _part_entry(kind: str, path: Optional[str], map_id: str):
    """map_hash's entry for one part of the files at `path` (None: no such
    part), or the string "unreadable" when they cannot be hashed. The zones'
    entry is every floor's, with the floor each zone is on (FLOORS): moving a
    zone to another floor changes the file."""
    from shared.schemas.map_hash import MapHashError, grid_entry_from_yaml, zone_entries, zones_from_file

    from floors import zone_floor

    if path is None:
        return None
    try:
        if kind == "zones":
            file_map, zones = zones_from_file(path)
            floors = sorted((str(zone.get("zone_id")), zone_floor(zone)) for zone in zones if isinstance(zone, dict))
            return (file_map == map_id, zone_entries(zones), floors)
        return grid_entry_from_yaml(path)
    except (MapHashError, OSError, ValueError, TypeError) as exc:
        logger.info("map sync: this robot's current %s cannot be hashed (%s); it will be replaced", kind, exc)
        return "unreadable"


def build_plan(files: NavFiles, map_id: str, site_map: dict, floor_index: int,
               grid_pgm: bytes, planning_pgm: Optional[bytes], staging_dir: str, new_yaml: bool = False) -> Plan:
    """Stage the new files in `staging_dir`, hash them, and say what changed.
    Raises MapSyncError naming the problem; touches nothing outside the
    staging directory. `new_yaml` (USE_NAV_MAP): a yaml that does not exist
    yet is written whole (nav2_yaml_text) instead of being an error. The
    staged hash is floor `floor_index`'s: its grids and only its zones
    (floors.floor_content_hash), while zones.json carries every floor's."""
    from shared.schemas.map_hash import MapHashError

    from floors import floor_content_hash

    floor = next((f for f in site_map.get("floors") or [] if f.get("index") == floor_index), None)
    if floor is None:
        raise MapSyncError(f"map {map_id!r} has no floor {floor_index}")
    resolution, origin = floor.get("resolution_m"), floor.get("origin_xy_m")
    if not isinstance(resolution, (int, float)) or not isinstance(origin, list) or len(origin) != 2:
        raise MapSyncError(f"map {map_id!r} floor {floor_index} has no usable resolution and origin")

    def stage(name: str, data: bytes) -> str:
        path = os.path.join(staging_dir, name)
        with open(path, "wb") as handle:
            handle.write(data)
        return path

    def read_text(path: str) -> str:
        data = _read(path)
        if data is None:
            raise MapSyncError(f"cannot read {path}")
        return data.decode("utf-8")

    final: Dict[str, Dict[str, bytes]] = {}
    staged_yaml: Dict[str, Optional[str]] = {}
    grids = [("localisation", files.map_yaml, files.map_pgm, grid_pgm)]
    if files.planning_yaml is not None:
        grids.append(("planning", files.planning_yaml, files.planning_pgm, planning_pgm))
    for kind, yaml_path, pgm_path, data in grids:
        pgm = canonical_pgm(data, f"{kind} grid")
        origin_xy = (float(origin[0]), float(origin[1]))
        if new_yaml and not os.path.exists(yaml_path):
            text = nav2_yaml_text(pgm_path, float(resolution), origin_xy)
        else:
            text = edit_nav2_yaml(read_text(yaml_path), float(resolution), origin_xy)
        staged_pgm = stage(f"{kind}.pgm", pgm)
        # The hashed yaml names the staged pixels; the one installed keeps
        # the device's own image line. They differ in that line only.
        staged_yaml[kind] = stage(f"{kind}.yaml", with_image(text, staged_pgm).encode("utf-8"))
        final[kind] = {pgm_path: pgm, yaml_path: text.encode("utf-8")}
    zones = zones_document(map_id, site_map.get("zones") or [])
    staged_zones = stage("zones.json", zones)
    final["zones"] = {files.zones_file: zones}

    # The bridge's own reading of the zones, before anything is replaced: a
    # file it would refuse must never reach the device.
    from nav_zones import NavZonesError, load_zones

    try:
        load_zones(staged_zones)
    except (NavZonesError, OSError) as exc:
        raise MapSyncError(f"the map's zones would not load on this robot: {exc}") from None

    try:
        staged_hash = floor_content_hash(map_id, staged_yaml["localisation"], staged_yaml.get("planning"),
                                         staged_zones, floor_index)
    except MapHashError as exc:
        raise MapSyncError(f"the files built from the cloud's map cannot be hashed: {exc}") from None

    staged_paths = {"localisation": staged_yaml["localisation"], "planning": staged_yaml.get("planning"),
                    "zones": staged_zones}
    current_paths = {"localisation": files.map_yaml, "planning": files.planning_yaml, "zones": files.zones_file}
    changed = []
    writes: Dict[str, Dict[str, bytes]] = {}
    moved = False
    for kind in PARTS:
        if kind not in final:
            continue
        current_entry = _part_entry(kind, current_paths[kind], map_id)
        staged_entry = _part_entry(kind, staged_paths[kind], map_id)
        if current_entry == staged_entry:
            continue
        changed.append(kind)
        if kind == "localisation":
            moved = frame_moved(current_entry, staged_entry)
        # Within a part, only the files whose bytes differ.
        writes[kind] = {path: data for path, data in final[kind].items() if _read(path) != data}
    return Plan(staged_hash, changed, writes, moved)


# --- the building (FLOORS) -------------------------------------------------------


def building_hash_of(site_map: dict) -> Optional[str]:
    """shared's building hash of the cloud's map (placements and staircases),
    or None on a shared/ older than 0.0.45. Raises MapSyncError when the map
    cannot be hashed."""
    try:
        from shared.schemas.map_hash import MapHashError, building_hash
    except ImportError:
        return None
    try:
        return building_hash(site_map)
    except (MapHashError, TypeError, ValueError) as exc:
        raise MapSyncError(f"the map's floor placements or staircases cannot be read: {exc}") from None


def building_files(map_id: str, site_map: dict, map_dir: str) -> Dict[str, bytes]:
    """building.json and staircases.json for `map_dir` (floors.py THE FILES).
    The building hash is the cloud's when it sends one, else computed here;
    both, and different, is a map that changed under the download: refused.
    A single-floor map with no staircases writes neither (returns {}) unless
    they are there already, so its directory is exactly as before 0.0.45."""
    from floors import BUILDING_FILE, STAIRCASES_FILE, building_document, encode, staircases_document

    paths = (os.path.join(map_dir, BUILDING_FILE), os.path.join(map_dir, STAIRCASES_FILE))
    single = len(site_map.get("floors") or []) <= 1 and not site_map.get("staircases")
    if single and not any(os.path.exists(path) for path in paths):
        return {}
    doc = building_document(map_id, site_map)
    computed = building_hash_of(site_map)
    sent = doc["building_hash"]
    if sent is not None and computed is not None and sent != computed:
        raise MapSyncError(f"the cloud's building record says version {sent[:12]}, but its placements and "
                           f"staircases hash to {computed[:12]} -- reload Maps and send it again")
    doc["building_hash"] = sent or computed
    return {paths[0]: encode(doc), paths[1]: encode(staircases_document(map_id, site_map))}


def write_building_files(extras: Dict[str, bytes]) -> None:
    """Write building.json and staircases.json, each atomically, when they
    differ. Raises OSError. Blocking."""
    for path, data in sorted(extras.items()):
        if _read(path) != data:
            _install_atomically(path, data)
            logger.info("map sync: wrote %s", path)


# --- the localisation cloud (THE LOCALISATION CLOUD) -------------------------------

CLOUD_KIND = "localisation_cloud"
CLOUD_META_KIND = "localisation_cloud_meta"
# A Use this map waits this long for the cloud before restarting the nav stack
# without it (USE_NAV_MAP_BUDGET_S is 300 s: prepare 90, restart 90 + 5).
CLOUD_BUDGET_S = 45.0
_SHA256_RE = re.compile(r"[0-9a-f]{64}")


def cloud_paths(map_dir: str, floor_index: int) -> Tuple[str, str]:
    """(pcd, json) of a floor's localisation cloud beside its map files."""
    stem = os.path.join(map_dir, f"floor{int(floor_index)}_localisation_cloud")
    return stem + ".pcd", stem + ".json"


def _read_json_file(path: str) -> Optional[dict]:
    data = _read(path)
    if data is None:
        return None
    try:
        doc = json.loads(data.decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
        return None
    return doc if isinstance(doc, dict) else None


def check_cloud_meta(doc: object, map_id: str, floor_index: int) -> str:
    """The record's sha256, or MapSyncError saying why the record cannot be
    used: it must name this map and floor, as nav_service.sh's cloud_of_map
    checks before it uses one."""
    if not isinstance(doc, dict):
        raise MapSyncError("the localisation cloud's record is not an object")
    if doc.get("map_id") != map_id or doc.get("floor_index") != floor_index:
        raise MapSyncError(f"the localisation cloud's record names map {doc.get('map_id')!r} floor "
                           f"{doc.get('floor_index')!r}, not {map_id!r} floor {floor_index}")
    sha = doc.get("sha256")
    if not isinstance(sha, str) or not _SHA256_RE.fullmatch(sha):
        raise MapSyncError("the localisation cloud's record has no sha256")
    return sha


def write_cloud(map_dir: str, floor_index: int, pcd: bytes, meta: dict) -> str:
    """Write the cloud and its record beside the map (pcd first, then the
    json, each to a temporary name renamed into place, so nav_service.sh never
    sees a record without its cloud), then remove the finder's caches of any
    older cloud there. Returns the pcd's path. Blocking."""
    os.makedirs(map_dir, exist_ok=True)
    pcd_path, meta_path = cloud_paths(map_dir, floor_index)
    _install_atomically(pcd_path, pcd)
    _install_atomically(meta_path, (json.dumps(meta, indent=2) + "\n").encode("utf-8"))
    # cloud_localiser_node.cache_path_for: <stem>.<key>.localiser.npz, the key
    # the cloud's and the planning grid's sha256. A new cloud never uses an old
    # one; the next request builds its own.
    stem = os.path.splitext(os.path.basename(pcd_path))[0]
    for old in glob.glob(os.path.join(glob.escape(map_dir), glob.escape(stem) + ".*.localiser.npz")):
        try:
            os.remove(old)
        except OSError as exc:
            logger.warning("map sync: could not remove the old finder cache %s: %s", old, exc)
    return pcd_path


def _install_atomically(path: str, data: bytes) -> None:
    tmp = path + ".tmp"
    _fsync_write(tmp, data)
    os.replace(tmp, path)


# --- replacing them -------------------------------------------------------------


def _stamp() -> str:
    return utc_now().strftime("%Y%m%dT%H%M%S.%fZ")


def _fsync_write(path: str, data: bytes) -> None:
    with open(path, "wb") as handle:
        handle.write(data)
        handle.flush()
        os.fsync(handle.fileno())


@dataclass
class Replaced:
    path: str
    backup: Optional[str]   # None: the file did not exist before


def install(path: str, data: bytes, stamp: str) -> Replaced:
    """Back `path` up beside itself, then rename the new bytes over it. The
    file is either the old one or the new one at every moment."""
    directory, name = os.path.split(path)
    tmp = os.path.join(directory, f".{name}.sync-{stamp}.tmp")
    backup = None
    try:
        _fsync_write(tmp, data)
        if os.path.exists(path):
            backup = f"{path}.bak-{stamp}"
            shutil.copy2(path, backup)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    return Replaced(path, backup)


def restore(replaced: Replaced, stamp: str) -> None:
    """Put back what `install` replaced. Raises OSError if it cannot."""
    if replaced.backup is None:
        os.remove(replaced.path)
        return
    directory, name = os.path.split(replaced.path)
    tmp = os.path.join(directory, f".{name}.restore-{stamp}.tmp")
    shutil.copy2(replaced.backup, tmp)
    os.replace(tmp, replaced.path)


def prune_backups(path: str, keep: int = BACKUPS_KEPT) -> None:
    """Keep the newest `keep` backups of `path`. Never raises."""
    try:
        backups = sorted(glob.glob(glob.escape(path) + ".bak-*"), reverse=True)
        for old in backups[keep:]:
            os.remove(old)
    except OSError as exc:
        logger.warning("map sync: could not prune old backups of %s: %s", path, exc)


# --- the nav stack's service (USE_NAV_MAP) ----------------------------------------

NAV_UNIT = "roverhub-nav.service"
# What nav_service.sh sources before anything starts (guide 15 section 2).
NAV_WS_SETUP = "~/roverhub/nav_ws/install/setup.bash"
# Where "Use this map" builds each map's files: <root>/<map_id>/.
DEFAULT_MAPS_ROOT = "~/maps"
# After the SIGINT: the script stops both children in order (ros2 launch
# escalates within 15 s), exits, and systemd starts it again after RestartSec
# (10 s). A new MainPID within this long is the restart seen.
NAV_RESTART_WAIT_S = 90.0
NAV_RESTART_POLL_S = 1.0
# ...and is still the same process, the unit still active, this long after it
# is first seen: a stack that exits at once on a bad map shows a new PID too.
NAV_RESTART_STABLE_S = 5.0
# A stack slower than NAV_RESTART_WAIT_S fails the command, but is watched for
# this much longer; when it comes back the zone gate's refusal is lifted.
NAV_RECOVERY_WAIT_S = 600.0
SYSTEMCTL_TIMEOUT_S = 10.0


def signalable(pid) -> bool:
    """Whether `pid` may be signalled: a real process other than init. 0 is
    "no main process"; 1 is init, and -1 would signal every process we own."""
    return isinstance(pid, int) and not isinstance(pid, bool) and pid > 1


def sigint_nav_unit(system: "NavServiceSystem", why: str) -> int:
    """The no-sudo restart of the nav unit (guide 15): read its MainPID and
    send it SIGINT; nav_service.sh stops both children and exits, and
    Restart=always starts it again on the files as they are now. Returns the
    PID signalled, or 0 when the unit has no main process (stopped, or between
    a stop and its restart: it reads the new files when it starts). Raises
    OSError / ValueError when nothing was signalled. `why` starts every log
    line ("use map", "move to site"). Blocking: call it in a worker thread."""
    pid = system.main_pid()
    if pid == 0:
        logger.info("%s: %s has no main process (stopped, or between a stop and its restart); it reads the new "
                    "files when it starts", why, system.unit)
        return 0
    if not signalable(pid):
        raise ValueError(f"{system.unit}'s MainPID is {pid}, which is never signalled")
    try:
        system.signal(pid, signal.SIGINT)
        logger.info("%s: SIGINT sent to %s (MainPID %d) to restart it on the new files", why, system.unit, pid)
    except ProcessLookupError:
        logger.info("%s: %s (MainPID %d) had already exited; systemd restarts it", why, system.unit, pid)
    return pid


class NavServiceSystem:
    """The OS calls USE_NAV_MAP makes about roverhub-nav.service (cf.
    survey_pipeline/rebuild.py System); tests replace it with a fake, so no
    test runs systemctl or signals anything."""

    def __init__(self, unit: str = NAV_UNIT, nav_ws_setup: str = NAV_WS_SETUP) -> None:
        self.unit = unit
        self.nav_ws_setup = nav_ws_setup

    def _show(self, prop: str) -> Optional[str]:
        import subprocess

        try:
            done = subprocess.run(["systemctl", "show", "-p", prop, "--value", self.unit],
                                  capture_output=True, text=True, timeout=SYSTEMCTL_TIMEOUT_S)
        except (OSError, subprocess.SubprocessError) as exc:
            logger.warning("systemctl show %s %s failed: %s", prop, self.unit, exc)
            return None
        if done.returncode != 0:
            return None
        return done.stdout.strip()

    def installed(self) -> Optional[str]:
        """None when the nav stack can be restarted onto a map here, else why not."""
        state = self._show("LoadState")
        if state != "loaded":
            return (f"{self.unit} is not installed on this device ({state or 'systemctl did not answer'}) -- "
                    "install the nav stack (provisioning, guide 18; install_nav_service.sh)")
        setup = os.path.expanduser(self.nav_ws_setup)
        if not os.path.isfile(setup):
            return f"nav_ws is not built on this device (no {setup}) -- guide 15 section 2"
        return None

    def main_pid(self) -> int:
        """The unit's main process, or 0: not running (stopped, failed, or
        between a stop and Restart=always's start)."""
        value = self._show("MainPID")
        try:
            return int(value or 0)
        except ValueError:
            return 0

    def active_state(self) -> Optional[str]:
        """systemd's ActiveState for the unit (active, activating, failed...),
        or None when systemctl did not answer."""
        return self._show("ActiveState")

    def signal(self, pid: int, sig: int) -> None:
        """Raises ProcessLookupError when it is gone, PermissionError when it
        is not ours, ValueError for a PID that is never signalled."""
        if not signalable(pid):
            raise ValueError(f"refusing to signal PID {pid!r}")
        os.kill(pid, sig)


# --- the sync -------------------------------------------------------------------


class MapSync:
    """One device's "Send to robot". `run` does a whole sync and returns the
    ack's result; `active` is True from `begin` until it ends.

    `fetch(path) -> bytes` downloads from the cloud (http_fetch); `link` is
    the NavLink (load_map); `zone_gate` the bridge's NavZoneGate; and
    `on_hash(DeviceMapHash, relocalise, frame_moved)` is told the device's
    new hash after every sync that touched anything, successful or restored
    (THE FRAME); `on_switch(map_id, zones_file, DeviceMapHash, frame_moved=)`
    after a Use this map."""

    def __init__(self, *, map_id: str, zones_file: str, nav_env_file: str, fetch: Callable[[str], bytes],
                 link, zone_gate, on_hash: Callable[[DeviceMapHash, bool, bool], None],
                 on_switch: Optional[Callable[..., None]] = None,
                 system: Optional[NavServiceSystem] = None, maps_root: str = "",
                 budget: Optional[dict] = None, on_floors: Optional[Callable[[], None]] = None) -> None:
        self._map_id = map_id
        # Told (no arguments) whenever the floors this device holds, or their
        # building record, may have changed (FLOORS): main recomputes
        # nav_floor_hashes and building_hash and registers again.
        self._on_floors = on_floors
        # map_budget.py's dict, or None: no limit beyond the download cap.
        self._budget = budget
        self._zones_file = zones_file
        self._nav_env_file = nav_env_file
        self._fetch = fetch
        self._link = link
        self._zone_gate = zone_gate
        self._on_hash = on_hash
        # USE_NAV_MAP: told (map_id, zones_file, the new DeviceMapHash) once
        # the bridge has switched, so main can move everything else that names
        # the map (the command sender, the registration, the saved pose, the
        # scan feed). Then the restart seam, and where maps are built. The
        # choice file is nav_map_choice's own path (NAV_MAP_CHOICE_FILE or
        # ~/.local/state/roverhub/nav_map.json) -- the one map_integrity,
        # config.py and nav_service.sh read, never a second one.
        self._on_switch = on_switch
        self._system = system if system is not None else NavServiceSystem()
        self._maps_root = maps_root or DEFAULT_MAPS_ROOT
        self.active = False
        # The watcher a slow nav restart leaves (_recover_after_slow_restart),
        # or None. Cancelled by the next "Use this map" once its signal has
        # gone; asyncio.run cancels it when the bridge stops.
        self._recovery: Optional["asyncio.Task"] = None
        # The localisation cloud a sync fetches after its ack (THE
        # LOCALISATION CLOUD), or None. Tests await it.
        self.cloud_task: Optional["asyncio.Task"] = None

    @property
    def map_id(self) -> str:
        return self._map_id

    def begin(self, map_hash: str, floor_index: int) -> "asyncio.Task":
        """Start a sync now -- `active` is set before this returns, so nothing
        that walks on the map can start meanwhile -- and return its task.
        Raises MapSyncBusy while one is running."""
        if self.active:
            raise MapSyncBusy("REJECTED_MAP_SYNC_BUSY: a map is already being sent to this robot")
        self.active = True
        task = asyncio.ensure_future(self._run_and_clear(map_hash, floor_index))
        task.add_done_callback(_log_unretrieved)
        return task

    async def _run_and_clear(self, map_hash: str, floor_index: int) -> dict:
        try:
            return await self.run(map_hash, floor_index)
        finally:
            self.active = False

    async def _get_json(self, path: str) -> dict:
        data = await asyncio.to_thread(self._fetch, path)
        try:
            doc = json.loads(data.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            raise MapSyncError(f"the cloud's answer to {path} is not JSON") from None
        if not isinstance(doc, dict):
            raise MapSyncError(f"the cloud's answer to {path} is not an object")
        return doc

    async def run(self, map_hash: str, floor_index: int) -> dict:
        map_id = self._map_id
        logger.info("map sync: sending map %s floor %d version %s to this robot", map_id, floor_index,
                    map_hash[:12])
        active = await asyncio.to_thread(self._active_floor)
        if active is not None and floor_index != active:
            # FLOORS: another floor this device holds -- its files only, no
            # map server reloaded (the nav stack does not run on it).
            return await self._run_held_floor(map_hash, floor_index, active)
        try:
            files, plan = await asyncio.wait_for(self._prepare(map_hash, floor_index), PREPARE_BUDGET_S)
        except asyncio.TimeoutError:
            raise MapSyncError(f"getting the map ready took longer than {PREPARE_BUDGET_S:g}s (is the cloud slow "
                               "or unreachable?); nothing was changed") from None
        if not plan.changed:
            device = await asyncio.to_thread(device_map_hash, map_id, self._zones_file, self._nav_env_file)
            self._tell(device, False, frame_moved=False)
            # A placement or a staircase changes no floor's hash (FLOORS).
            await self._write_extras(plan)
            self._cloud_after(map_id, floor_index, os.path.dirname(files.map_yaml))
            return {"map_hash": map_hash, "changed": [], "relocalise": False}

        # 4-6. Replace, make live, verify; restore on any failure.
        result = await self._apply(files, plan, map_hash)
        await self._write_extras(plan)
        self._cloud_after(map_id, floor_index, os.path.dirname(files.map_yaml))
        return result

    def _active_floor(self) -> Optional[int]:
        """The floor the nav stack runs on: the choice's, or None on a device
        with no choice for this map (its env file names the maps, and a sync
        goes to them whatever floor it names, as before floors). Blocking."""
        import nav_map_choice

        try:
            choice = nav_map_choice.read()
        except (OSError, ValueError) as exc:
            raise MapSyncError(f"cannot read the map choice: {exc}") from None
        if choice is None or choice.map_id != self._map_id:
            return None
        return choice.floor_index

    async def _write_extras(self, plan: "Plan") -> None:
        """building.json and staircases.json, after the files verified. A
        failure is logged, never the sync's: a stale building record makes
        SET_FLOOR refuse (floor_switch.py), which is the safe side."""
        if plan.extras:
            try:
                await asyncio.to_thread(write_building_files, plan.extras)
                reload = getattr(self._zone_gate, "reload_staircases", None)
                if reload is not None:
                    reload(self._zones_file, self._map_id)
            except OSError as exc:
                logger.error("map sync: could not write the building record (%s); floor swaps are refused until "
                             "the map is sent again", exc)
        self._floors_changed()

    def _floors_changed(self) -> None:
        if self._on_floors is None:
            return
        try:
            self._on_floors()
        except Exception:  # noqa: BLE001 -- telling must not undo a sync
            logger.exception("map sync: telling the bridge the floors changed failed")

    async def _run_held_floor(self, map_hash: str, floor_index: int, active: int) -> dict:
        """SYNC_MAP of a floor this device holds but does not run on (FLOORS):
        the same build, hash check, backups and restore as a sync of the
        active floor, but no map server is reloaded and nothing is
        relocalised. zones.json carries every floor's zones, so the zone gate
        reloads them (it keeps enforcing the active floor) and, when the
        active floor's own zones changed, its new hash is told as a sync
        would. Refused REJECTED_FLOOR_NOT_HELD for a floor not held here."""
        from floors import floor_content_hash, floor_paths

        map_id = self._map_id
        active_files = await asyncio.to_thread(resolve_nav_files, self._zones_file, self._nav_env_file)
        map_dir = os.path.dirname(active_files.map_yaml)
        loc, planning_yaml = floor_paths(map_dir, floor_index)
        if not await asyncio.to_thread(os.path.isfile, loc):
            raise MapSyncRefused(
                f"REJECTED_FLOOR_NOT_HELD: this robot holds no floor {floor_index} of map {map_id!r} (it runs "
                f"floor {active}) -- use \"Use this map\" to send it every floor")
        has_planning_file = await asyncio.to_thread(os.path.isfile, planning_yaml)
        files = NavFiles(
            map_yaml=loc, map_pgm=await asyncio.to_thread(_image_of, loc),
            planning_yaml=planning_yaml if has_planning_file else None,
            planning_pgm=(await asyncio.to_thread(_image_of, planning_yaml)) if has_planning_file else None,
            zones_file=active_files.zones_file, nav2=active_files.nav2,
            obstacle_cloud=active_files.obstacle_cloud)

        async def prepare() -> "Plan":
            site_map, has_planning = await self._floor_doc(map_id, floor_index, map_hash)
            if files.planning_yaml is not None and not has_planning:
                raise MapSyncError(f"map {map_id!r} floor {floor_index} has no planning grid, and this robot "
                                   "holds one for it -- make it in Missions > Maps first")
            if files.planning_yaml is None and has_planning:
                raise MapSyncError(f"this robot holds floor {floor_index} without a planning grid -- use \"Use "
                                   "this map\" to send every floor again")
            grid, planning = await self._grids(map_id, floor_index, has_planning, site_map)
            staging = await asyncio.to_thread(tempfile.mkdtemp, prefix=".map-sync-", dir=map_dir)
            try:
                built = await asyncio.to_thread(build_plan, files, map_id, site_map, floor_index, grid, planning,
                                                staging)
            finally:
                shutil.rmtree(staging, ignore_errors=True)
            if built.staged_hash != map_hash:
                raise MapSyncError(
                    f"the files built from the cloud's map hash to {built.staged_hash[:12]}, not the version the "
                    f"console sent ({map_hash[:12]}); nothing was changed")
            built.extras = await asyncio.to_thread(building_files, map_id, site_map,
                                                   os.path.dirname(active_files.zones_file))
            return built

        try:
            plan = await asyncio.wait_for(prepare(), PREPARE_BUDGET_S)
        except asyncio.TimeoutError:
            raise MapSyncError(f"getting the map ready took longer than {PREPARE_BUDGET_S:g}s (is the cloud slow "
                               "or unreachable?); nothing was changed") from None
        before = await asyncio.to_thread(device_map_hash, map_id, self._zones_file, self._nav_env_file)

        def verify() -> Optional[str]:
            try:
                got = floor_content_hash(map_id, files.map_yaml, files.planning_yaml, files.zones_file,
                                         floor_index)
            except Exception as exc:  # noqa: BLE001
                return f"floor {floor_index} cannot be hashed after the swap ({exc})"
            return None if got == map_hash else f"floor {floor_index} hashes to {got[:12]}, not {map_hash[:12]}"

        if plan.changed:
            await self._apply(files, plan, map_hash, live=False, verify=verify, before=before)
        await self._write_extras(plan)
        self._cloud_after(map_id, floor_index, map_dir)
        logger.info("map sync: floor %d of map %s (not the one this robot runs, floor %d) is version %s (%s)",
                    floor_index, map_id, active, map_hash[:12], ", ".join(plan.changed) or "unchanged")
        return {"map_hash": map_hash, "changed": list(plan.changed), "relocalise": False}

    def _cloud_after(self, map_id: str, floor_index: int, map_dir: str) -> None:
        """Fetch the localisation cloud in the background, after the ack (THE
        LOCALISATION CLOUD). Never raises."""
        try:
            task = asyncio.ensure_future(self.sync_cloud(map_id, floor_index, map_dir))
            task.add_done_callback(_log_unretrieved)
            self.cloud_task = task
        except Exception:  # noqa: BLE001 -- the sync is done; the cloud is a nicety
            logger.exception("map sync: could not start fetching the localisation cloud")

    async def sync_cloud(self, map_id: str, floor_index: int, map_dir: str) -> str:
        """Make `map_dir`'s localisation cloud for this floor the cloud's (THE
        LOCALISATION CLOUD). Returns "updated", "current" or "none" (no cloud
        to have, or it could not be had -- logged). Never raises."""
        quoted = urllib.parse.quote(map_id, safe="")
        base = f"/maps/{quoted}/floors/{int(floor_index)}/"
        try:
            try:
                raw = await asyncio.to_thread(self._fetch, base + CLOUD_META_KIND)
            except MapSyncError as exc:
                logger.info("map sync: no localisation cloud for map %s floor %d from the cloud (%s); the 3-D "
                            "finder uses what this device already has", map_id, floor_index, exc)
                return "none"
            try:
                meta = json.loads(raw.decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                raise MapSyncError("the localisation cloud's record is not JSON") from None
            sha = check_cloud_meta(meta, map_id, floor_index)
            pcd_path, meta_path = cloud_paths(map_dir, floor_index)
            have = await asyncio.to_thread(_read_json_file, meta_path)
            if have is not None and have.get("sha256") == sha and os.path.isfile(pcd_path):
                logger.info("map sync: the localisation cloud of map %s floor %d is current (%s)", map_id,
                            floor_index, sha[:12])
                return "current"
            pcd = await asyncio.to_thread(self._fetch, base + CLOUD_KIND)
            got = hashlib.sha256(pcd).hexdigest()
            if got != sha:
                raise MapSyncError(f"the downloaded localisation cloud hashes to {got[:12]}, its record says "
                                   f"{sha[:12]}")
            if b"\nDATA binary" not in pcd[:4096] and b"\nDATA ascii" not in pcd[:4096]:
                raise MapSyncError("the downloaded localisation cloud is not an uncompressed PCD")
            meta = {**meta, "downloaded_at": utc_now().isoformat(), "downloaded_by": "robot_bridge/map_sync.py"}
            path = await asyncio.to_thread(write_cloud, map_dir, floor_index, pcd, meta)
            logger.info("map sync: wrote map %s floor %d's localisation cloud to %s (%s points, %.1f MB, %s); the "
                        "3-D finder uses it from the next nav start", map_id, floor_index, path,
                        meta.get("points", "?"), len(pcd) / 1e6, sha[:12])
            return "updated"
        except MapSyncError as exc:
            logger.warning("map sync: the localisation cloud of map %s floor %d was not updated: %s", map_id,
                           floor_index, exc)
        except Exception:  # noqa: BLE001 -- never fails the map it came with
            logger.exception("map sync: fetching the localisation cloud of map %s floor %d failed", map_id,
                             floor_index)
        return "none"

    async def _prepare(self, map_hash: str, floor_index: int) -> "Tuple[NavFiles, Plan]":
        """Steps 1-3: read the device's files, download, build and hash.
        Touches nothing outside its staging directory, so abandoning it at
        PREPARE_BUDGET_S is safe."""
        map_id = self._map_id
        files = await asyncio.to_thread(resolve_nav_files, self._zones_file, self._nav_env_file)
        logger.info("map sync: this robot's files: localisation %s (%s), planning %s (%s), zones %s; "
                    "nav2 %s, obstacle cloud %s", files.map_yaml, files.map_pgm, files.planning_yaml,
                    files.planning_pgm, files.zones_file, files.nav2, files.obstacle_cloud)

        # 1. Download.
        site_map, has_planning = await self._floor_doc(map_id, floor_index, map_hash)
        if files.planning_yaml is not None and not has_planning:
            raise MapSyncError(f"map {map_id!r} floor {floor_index} has no planning grid, and this robot "
                               "plans on one -- make it in Missions > Maps first")
        if files.planning_yaml is None and has_planning:
            raise MapSyncError("this robot's nav stack has no planning grid (NAV_PLANNING_YAML is not set in "
                               "its env file), so it cannot run this map's -- set one up by hand first "
                               "(guide 15, section 3.1)")
        grid, planning = await self._grids(map_id, floor_index, has_planning, site_map)

        # 2-3. Build beside the targets, and check the hash.
        staging = await asyncio.to_thread(
            tempfile.mkdtemp, prefix=".map-sync-", dir=os.path.dirname(files.map_yaml))
        try:
            plan = await asyncio.to_thread(build_plan, files, map_id, site_map, floor_index, grid, planning,
                                           staging)
        finally:
            shutil.rmtree(staging, ignore_errors=True)
        if plan.staged_hash != map_hash:
            raise MapSyncError(
                f"the files built from the cloud's map hash to {plan.staged_hash[:12]}, not the version the "
                f"console sent ({map_hash[:12]}); nothing was changed")
        plan.extras = await asyncio.to_thread(building_files, map_id, site_map,
                                              os.path.dirname(files.zones_file))
        logger.info("map sync: the built files hash to %s, as asked; changed: %s", map_hash[:12],
                    ", ".join(plan.changed) or "nothing")
        return files, plan

    async def _floor_doc(self, map_id: str, floor_index: int, map_hash: str) -> "Tuple[dict, bool]":
        """GET /maps/{id}: the map, checked to be the one and the version the
        console sent. Returns (site_map, whether the floor has a planning grid)."""
        quoted = urllib.parse.quote(map_id, safe="")
        site_map = await self._get_json(f"/maps/{quoted}")
        if site_map.get("map_id") != map_id:
            raise MapSyncError(f"the cloud answered with map {site_map.get('map_id')!r}, not {map_id!r}")
        floor = next((f for f in site_map.get("floors") or [] if f.get("index") == floor_index), None)
        if floor is None:
            raise MapSyncError(f"map {map_id!r} has no floor {floor_index} in the cloud")
        too_large = grid_too_large(floor, self._budget)
        if too_large is not None:
            raise MapSyncRefused(f"REJECTED_MAP_TOO_LARGE: {too_large}")
        cloud_hash = floor.get("content_hash")
        if cloud_hash is not None and cloud_hash != map_hash:
            raise MapSyncError(
                f"the map changed since the console sent it: the cloud's floor {floor_index} is version "
                f"{cloud_hash[:12]}, the console asked for {map_hash[:12]} -- reload Maps and send it again")
        return site_map, floor.get("planning") is not None

    async def _grids(self, map_id: str, floor_index: int, has_planning: bool,
                     site_map: dict) -> "Tuple[bytes, Optional[bytes]]":
        """The floor's localisation grid and (when it has one) planning grid."""
        quoted = urllib.parse.quote(map_id, safe="")
        grid = await asyncio.to_thread(self._fetch, f"/maps/{quoted}/floors/{floor_index}/grid")
        planning = (await asyncio.to_thread(self._fetch, f"/maps/{quoted}/floors/{floor_index}/planning")
                    if has_planning else None)
        logger.info("map sync: downloaded map %s floor %d (grid %d bytes, planning %s bytes, %d zones)", map_id,
                    floor_index, len(grid), "no" if planning is None else len(planning),
                    len(site_map.get("zones") or []))
        return grid, planning

    async def _apply(self, files: NavFiles, plan: Plan, map_hash: str, live: bool = True,
                     verify: Optional[Callable[[], Optional[str]]] = None,
                     before: Optional[DeviceMapHash] = None) -> dict:
        """Steps 4-6. `live` False (FLOORS: a floor held but not run on): no
        map server is reloaded, only the zones (every floor's are in one
        file); `verify()` says why the files are wrong, or None, in place of
        the device hash check; and the active floor's hash is told only when
        it moved from `before`."""
        stamp = _stamp()
        replaced: Dict[str, List[Replaced]] = {}
        loaded: List[str] = []
        try:
            for kind in PARTS:
                # Pixels before the yaml that names them.
                for path, data in sorted(plan.writes.get(kind, {}).items(), key=lambda kv: kv[0].endswith(".yaml")):
                    done = await asyncio.to_thread(install, path, data, stamp)
                    replaced.setdefault(kind, []).append(done)
                    logger.info("map sync: replaced %s (backup %s)", path, done.backup or "none: it is new")
            await self._activate(files, [part for part in plan.changed if live or part == "zones"], loaded)
            device = await asyncio.to_thread(device_map_hash, self._map_id, self._zones_file, self._nav_env_file)
            if live and device.hash != map_hash:
                raise MapSyncError(
                    f"after the swap this robot hashes to {device.hash[:12] if device.hash else 'nothing'} "
                    f"({device.problem or 'different files'}), not {map_hash[:12]}")
            if not live and verify is not None:
                problem = await asyncio.to_thread(verify)
                if problem is not None:
                    raise MapSyncError(f"after the swap {problem}")
        except asyncio.CancelledError:
            # Only the bridge shutting down cancels a sync (the command's
            # timeout cannot: it is shielded). Put the files back at once,
            # without awaiting anything: the nav stack loads them at its
            # next start, and the bridge hashes them at its own.
            self._restore_files_now(replaced, stamp)
            raise
        except Exception as exc:  # noqa: BLE001 -- every failure restores
            reason = exc if isinstance(exc, MapSyncError) else f"{type(exc).__name__}: {exc}"
            if not isinstance(exc, MapSyncError):
                logger.exception("map sync failed")
            raise MapSyncError(await self._restore(files, replaced, loaded, stamp, str(reason),
                                                   frame_moved=plan.frame_moved)) from None
        finally:
            for items in replaced.values():
                for item in items:
                    await asyncio.to_thread(prune_backups, item.path)
        if not live:
            if before is None or device.hash != before.hash:
                self._tell(device, False, frame_moved=False)
            return {"map_hash": map_hash, "changed": list(plan.changed), "relocalise": False}
        relocalise = "localisation" in plan.changed
        self._tell(device, relocalise, frame_moved=plan.frame_moved)
        logger.info("map sync: done -- this robot now runs map %s version %s (%s)%s", self._map_id,
                    map_hash[:12], ", ".join(plan.changed),
                    ("; the localisation grid's frame moved: its position must be set again" if plan.frame_moved
                     else "; the localisation grid's frame is unchanged: its saved position is kept for the "
                          "lidar to confirm") if relocalise else "")
        return {"map_hash": map_hash, "changed": list(plan.changed), "relocalise": relocalise}

    async def _activate(self, files: NavFiles, parts: List[str], loaded: List[str]) -> None:
        """Make `parts` live. Appends each part to `loaded` BEFORE it is
        tried, so a restore reloads one that failed half-way too."""
        if "zones" in parts:
            loaded.append("zones")
            problem = self._zone_gate.reload(files.zones_file, self._map_id)
            if problem is not None:
                raise MapSyncError(f"the new zones did not load: {problem}")
            logger.info("map sync: zones reloaded")
        if "planning" in parts:
            if files.nav2 != "true":
                logger.info("map sync: the nav stack runs without Nav2 (NAV_NAV2=false); nothing serves the "
                            "planning grid, it is used from the next start")
            else:
                loaded.append("planning")
                await self._load("planning", files.planning_yaml, files)
        if "localisation" in parts:
            loaded.append("localisation")
            await self._load("localisation", files.map_yaml, files)

    async def _load(self, kind: str, yaml_path: str, files: NavFiles) -> None:
        from nav_link import NavLinkError

        if self._link is None:
            raise MapSyncError(f"the nav relay is not running, so the {kind} map cannot be reloaded")
        try:
            answer = await self._link.load_map(kind, yaml_path, nav2=files.nav2,
                                               obstacle_cloud=files.obstacle_cloud)
        except NavLinkError as exc:
            raise MapSyncError(f"the {kind} map could not be reloaded: {exc}") from None
        if not answer.ok:
            raise MapSyncError(f"the {kind} map could not be reloaded: {answer.reason}")
        logger.info("map sync: %s map reloaded from %s%s", kind, answer.url,
                    "" if answer.converted is None else f" ({answer.converted} unknown cells served as occupied)")

    @staticmethod
    def _restore_files_now(replaced: Dict[str, List[Replaced]], stamp: str) -> None:
        for item in reversed([item for items in replaced.values() for item in items]):
            try:
                restore(item, stamp)
                logger.warning("map sync cancelled: restored %s", item.path)
            except OSError as exc:
                logger.error("map sync cancelled: could not restore %s: %s", item.path, exc)

    async def _restore(self, files: NavFiles, replaced: Dict[str, List[Replaced]], loaded: List[str],
                       stamp: str, reason: str, frame_moved: bool = True) -> str:
        """Put every replaced file back, reload what had been touched, publish
        the hash. Returns the command's failure reason. `frame_moved` is the
        plan's: AMCL ran on that frame meanwhile if its grid was reloaded."""
        if not replaced:
            logger.warning("map sync failed before any file was replaced: %s", reason)
            return f"{reason}; nothing was changed"
        logger.warning("map sync failed after replacing files, restoring them: %s", reason)
        problems = []
        # Newest first: each yaml is put back before the pixels it names.
        for item in reversed([item for items in replaced.values() for item in items]):
            try:
                await asyncio.to_thread(restore, item, stamp)
                logger.info("map sync: restored %s", item.path)
            except OSError as exc:
                problems.append(f"{item.path}: {exc}")
                logger.error("map sync: could not restore %s: %s", item.path, exc)
        relocalise = False
        # Reload what was made live, or tried: the old files are on disk again.
        for kind in PARTS:
            if kind not in loaded:
                continue
            try:
                if kind == "zones":
                    problem = self._zone_gate.reload(files.zones_file, self._map_id)
                    if problem is not None:
                        raise MapSyncError(problem)
                else:
                    await self._load(kind, files.planning_yaml if kind == "planning" else files.map_yaml, files)
                    relocalise = relocalise or kind == "localisation"
            except Exception as exc:  # noqa: BLE001 -- keep restoring the rest
                problems.append(f"reloading the {kind} map: {exc}")
                logger.error("map sync: reloading the restored %s failed: %s", kind, exc)
        if problems:
            # Fail closed: until a sync succeeds or the bridge restarts, no
            # goal starts on files nobody can vouch for.
            refuse = getattr(self._zone_gate, "refuse_all", None)
            if refuse is not None:
                refuse("the map files could not be restored after a failed Send to robot ("
                       + "; ".join(problems) + ") -- restart the nav stack and the bridge")
        device = await asyncio.to_thread(device_map_hash, self._map_id, self._zones_file, self._nav_env_file)
        self._tell(device, relocalise, frame_moved=frame_moved)
        words = f"{reason}; the previous map was restored"
        if problems:
            words = f"{reason}; restoring the previous map failed too ({'; '.join(problems)}) -- nav goals are " \
                    "refused until the nav stack and the bridge are restarted"
        elif relocalise:
            words += " -- set the robot's position again"
        return words

    # -- "Use this map" (USE_NAV_MAP, 0.0.29) ----------------------------------

    def begin_use(self, map_id: str, floor_index: int, map_hash: str) -> "asyncio.Task":
        """Start USE_NAV_MAP now (`active` set before this returns, as begin
        does) and return its task. Raises MapSyncBusy while a sync or another
        USE_NAV_MAP runs."""
        if self.active:
            raise MapSyncBusy("REJECTED_MAP_SYNC_BUSY: a map is already being sent to this robot")
        self.active = True
        task = asyncio.ensure_future(self._use_and_clear(map_id, floor_index, map_hash))
        task.add_done_callback(_log_unretrieved)
        return task

    async def _use_and_clear(self, map_id: str, floor_index: int, map_hash: str) -> dict:
        try:
            return await self.use_map(map_id, floor_index, map_hash)
        finally:
            self.active = False

    def _target_files(self, map_id: str, floor_index: int, planning: bool, nav2: str) -> NavFiles:
        directory = _real(os.path.join(self._maps_root, map_id))
        stem = os.path.join(directory, f"floor{floor_index}_")
        return NavFiles(
            map_yaml=stem + "localisation.yaml", map_pgm=stem + "localisation.pgm",
            planning_yaml=stem + "planning.yaml" if planning else None,
            planning_pgm=stem + "planning.pgm" if planning else None,
            zones_file=os.path.join(directory, "zones.json"), nav2=nav2)

    def _nav2(self) -> str:
        """nav.env's NAV_NAV2 (no file -- a device that never had a map: true)."""
        from map_integrity import read_nav_env

        env_file = os.path.expanduser(self._nav_env_file or DEFAULT_NAV_ENV_FILE)
        try:
            env = read_nav_env(env_file)
        except FileNotFoundError:
            env = {}
        except (OSError, ValueError) as exc:
            raise MapSyncError(f"cannot read the nav stack's env file {env_file}: {exc}") from None
        return _nav2_setting(env.get("NAV_NAV2", ""))

    async def _build_new_map(self, map_id: str, floor_index: int, map_hash: str):
        """Download the floor and build it for MAPS_ROOT/<map_id>/ in a
        staging directory outside it, and check the hash; then every other
        floor of the map the same way (FLOORS, _build_other_floors). Touches
        nothing on the device, so abandoning it at PREPARE_BUDGET_S is safe.
        Returns (files, plan, [(floor, files, plan)], {floor: why skipped})."""
        nav2 = await asyncio.to_thread(self._nav2)
        site_map, has_planning = await self._floor_doc(map_id, floor_index, map_hash)
        if nav2 == "true" and not has_planning:
            raise MapSyncError(f"map {map_id!r} floor {floor_index} has no planning grid, and this robot's nav "
                               "stack plans (NAV_NAV2=true) -- make it in Missions > Maps first; nothing was "
                               "changed")
        grid, planning = await self._grids(map_id, floor_index, has_planning, site_map)
        files = self._target_files(map_id, floor_index, has_planning, nav2)
        # Staged outside the maps directory: a version that fails its hash
        # leaves no trace on the device, not even its directory.
        staging = await asyncio.to_thread(tempfile.mkdtemp, prefix=".use-map-")
        try:
            plan = await asyncio.to_thread(build_plan, files, map_id, site_map, floor_index, grid, planning,
                                           staging, True)
        finally:
            shutil.rmtree(staging, ignore_errors=True)
        if plan.staged_hash != map_hash:
            raise MapSyncError(
                f"the files built from the cloud's map hash to {plan.staged_hash[:12]}, not the version the "
                f"console sent ({map_hash[:12]}); nothing was changed")
        plan.extras = await asyncio.to_thread(building_files, map_id, site_map, os.path.dirname(files.zones_file))
        others, skipped = await self._build_other_floors(map_id, site_map, floor_index, nav2)
        return files, plan, others, skipped

    async def _build_other_floors(self, map_id: str, site_map: dict, chosen: int, nav2: str):
        """Every floor of the map but the chosen one (FLOORS, spec 8.1),
        built and checked against the cloud's own version of it
        (MapFloor.content_hash). A floor that cannot be had -- too large for
        this device, no planning grid where the nav stack plans, no version
        from the cloud, a download or a hash that fails -- is SKIPPED, said
        in the log and the ack, and not held: SET_FLOOR to it is refused. The
        chosen floor alone decides whether the command succeeds."""
        others: List[Tuple[int, NavFiles, Plan]] = []
        skipped: Dict[int, str] = {}
        floors = sorted((f for f in site_map.get("floors") or []
                         if isinstance(f, dict) and type(f.get("index")) is int and f.get("index") != chosen),
                        key=lambda f: f["index"])
        for floor in floors:
            index = floor["index"]
            try:
                too_large = grid_too_large(floor, self._budget)
                if too_large is not None:
                    raise MapSyncError(too_large)
                has_planning = floor.get("planning") is not None
                if nav2 == "true" and not has_planning:
                    raise MapSyncError("it has no planning grid, and this robot's nav stack plans")
                expected = floor.get("content_hash")
                if not isinstance(expected, str):
                    raise MapSyncError("the cloud gives no version for it, so it cannot be checked")
                grid, planning = await self._grids(map_id, index, has_planning, site_map)
                files = self._target_files(map_id, index, has_planning, nav2)
                staging = await asyncio.to_thread(tempfile.mkdtemp, prefix=".use-map-")
                try:
                    plan = await asyncio.to_thread(build_plan, files, map_id, site_map, index, grid, planning,
                                                   staging, True)
                finally:
                    shutil.rmtree(staging, ignore_errors=True)
                if plan.staged_hash != expected:
                    raise MapSyncError(f"its files hash to {plan.staged_hash[:12]}, not the cloud's version "
                                       f"{expected[:12]}")
                others.append((index, files, plan))
            except MapSyncError as exc:
                skipped[index] = str(exc)
                logger.warning("use map: floor %d of map %s is not sent to this robot: %s", index, map_id, exc)
        return others, skipped

    async def install_new_map(self, map_id: str, floor_index: int, map_hash: str):
        """Download and build the floor (_build_new_map, bounded by
        PREPARE_BUDGET_S), then install its files into MAPS_ROOT/<map_id>/
        (backups beside them). Returns (NavMapChoice, the installed files'
        Replaced list, the stamp) -- the choice is not written here. Nothing
        is written when the built files do not hash to `map_hash`.

        Only the download and the build are under the budget: a timeout that
        landed during the install would cancel it between a file and its
        restore. The install is a few local writes, and is never abandoned.

        FLOORS: every other floor that could be had is installed with it,
        and building.json / staircases.json beside them; the fourth item
        returned is {"held": [floors], "skipped": {floor: why}}."""
        from nav_map_choice import NavMapChoice

        try:
            files, plan, others, skipped = await asyncio.wait_for(
                self._build_new_map(map_id, floor_index, map_hash), PREPARE_BUDGET_S)
        except asyncio.TimeoutError:
            raise MapSyncError(f"getting the map ready took longer than {PREPARE_BUDGET_S:g}s (is the cloud slow "
                               "or unreachable?); nothing was changed") from None
        stamp = _stamp()
        replaced: List[Replaced] = []
        writes: Dict[str, Dict[str, bytes]] = {}
        for each in [plan] + [other for _, _, other in others]:
            for kind, items in each.writes.items():
                writes.setdefault(kind, {}).update(items)
        try:
            await asyncio.to_thread(os.makedirs, os.path.dirname(files.map_yaml), exist_ok=True)
            for kind in PARTS:
                # Pixels before the yaml that names them.
                for path, data in sorted(writes.get(kind, {}).items(), key=lambda kv: kv[0].endswith(".yaml")):
                    replaced.append(await asyncio.to_thread(install, path, data, stamp))
                    logger.info("use map: wrote %s", path)
            for path, data in sorted(plan.extras.items()):
                if await asyncio.to_thread(_read, path) != data:
                    replaced.append(await asyncio.to_thread(install, path, data, stamp))
                    logger.info("use map: wrote %s", path)
        except BaseException as exc:
            # Only the bridge shutting down can cancel this (the command's
            # timeout cannot: the task is shielded). Put back at once.
            self._restore_files_now({"use": replaced}, stamp)
            if isinstance(exc, Exception):
                raise MapSyncError(f"writing the map's files failed ({exc}); nothing was changed") from None
            raise
        finally:
            for item in replaced:
                await asyncio.to_thread(prune_backups, item.path)
        choice = NavMapChoice(map_id=map_id, floor_index=floor_index, map_yaml=files.map_yaml,
                              planning_yaml=files.planning_yaml, zones_file=files.zones_file)
        held = sorted([floor_index] + [index for index, _, _ in others])
        return choice, replaced, stamp, {"held": held, "skipped": skipped}

    def _commit_and_restart(self, choice) -> int:
        """In a worker thread, all of it, so nothing on the loop can land
        between the steps: write the choice, read the unit's MainPID and send
        it SIGINT. Returns the PID signalled, or 0 when the unit was between a
        stop and its restart (it starts on the new choice by itself). Raises
        OSError / ValueError when nothing was signalled; the choice may have
        been written by then, and the caller puts it back."""
        import nav_map_choice

        nav_map_choice.write(choice)
        logger.info("use map: recorded the choice in %s", nav_map_choice.choice_path())
        # Reads the MainPID again: it may have restarted since the check
        # before the build.
        return sigint_nav_unit(self._system, "use map")

    def restart_nav_for_move(self) -> Optional[int]:
        """"Move to site" (SET_SITE): once the map choice is removed and the
        site written, restart the nav unit the way "Use this map" does, so
        Nav2 loads what the restarted bridge will read -- nav.env's map, which
        the bridge also uses at .env's site, or, at any other site, nav.env's
        map under a bridge that has no map and refuses every goal (config.py).
        Without this Nav2 kept the old site's chosen map (final review I2).

        A signal that cannot be sent leaves Nav2 on the old site's map, so
        it writes the hold (nav_map_choice, fix round 2): the restarted bridge
        has no map until "Use this map". Otherwise -- restarted, not running,
        not installed: nothing runs a wrong map -- any old hold is lifted.

        Blocking (systemctl, files): call it in a worker thread. Never raises
        -- the move has happened by now and must not be failed by its nav
        stack: returns the PID signalled, 0 for a unit with no main process
        (it reads the new files when it starts), or None when it was not
        restarted (not installed, or the signal could not be sent), logged."""
        import nav_map_choice

        system = self._system
        problem = system.installed()
        pid: Optional[int] = None
        if problem is not None:
            logger.warning("move to site: the nav stack is not restarted: %s", problem)
        else:
            try:
                pid = sigint_nav_unit(system, "move to site")
            except (OSError, ValueError) as exc:
                reason = (f"the nav stack ({system.unit}) could not be restarted when the robot moved site ({exc}), "
                          "so it may still run the old site's map -- use \"Use this map\" in Missions > Maps to "
                          "load a map on the robot")
                try:
                    nav_map_choice.hold(reason)
                except OSError as hold_exc:
                    logger.critical("move to site: %s; and the hold could not be written to %s (%s), so the "
                                    "restarted bridge may accept goals on a map Nav2 is not running -- on the "
                                    "device: sudo systemctl restart %s", reason, nav_map_choice.hold_path(),
                                    hold_exc, system.unit)
                    return None
                logger.error("move to site: %s. The restarted bridge has no map and refuses every walk and Set "
                             "position until then (hold: %s); or on the device: sudo systemctl restart %s, then "
                             "delete the hold file", reason, nav_map_choice.hold_path(), system.unit)
                return None
        try:
            nav_map_choice.release_hold()
        except OSError as exc:
            logger.error("move to site: could not remove the map hold %s (%s); the bridge will start with no map",
                         nav_map_choice.hold_path(), exc)
        return pid

    async def use_map(self, map_id: str, floor_index: int, map_hash: str) -> dict:
        """One whole USE_NAV_MAP (module doc, USE THIS MAP); returns the
        ack's result. Raises MapSyncRefused / MapSyncError with the reason."""
        import nav_map_choice

        system = self._system
        problem = await asyncio.to_thread(system.installed)
        if problem is not None:
            raise MapSyncRefused(f"REJECTED_NAV_NOT_INSTALLED: {problem}")
        pid = await asyncio.to_thread(system.main_pid)
        if not signalable(pid):
            raise MapSyncRefused(
                f"REJECTED_NAV_NOT_RUNNING: the nav stack's service ({system.unit}) is not running "
                f"(MainPID {pid}), and the bridge cannot start it without sudo -- on the device: "
                f"sudo systemctl restart {system.unit}, then try again")
        logger.info("use map: making map %s floor %d version %s this robot's map (it runs %s)", map_id,
                    floor_index, map_hash[:12], self._map_id or "no map")
        # The same map again (THE FRAME): its grid as the nav stack runs it
        # now, to tell whether the frame moved. Another map always moves it.
        before = await asyncio.to_thread(self._running_grid) if map_id == self._map_id else None
        choice, replaced, stamp, floors = await self.install_new_map(map_id, floor_index, map_hash)
        # Before the restart, so nav_service.sh finds the map's own clouds for
        # the 3-D finder when it starts (THE LOCALISATION CLOUD): the chosen
        # floor's first, then every other floor held (FLOORS), all inside
        # CLOUD_BUDGET_S.

        async def clouds() -> None:
            for index in [floor_index] + [i for i in floors["held"] if i != floor_index]:
                await self.sync_cloud(map_id, index, os.path.dirname(choice.map_yaml))

        try:
            await asyncio.wait_for(clouds(), CLOUD_BUDGET_S)
        except asyncio.TimeoutError:
            logger.warning("use map: the localisation clouds took longer than %gs; going on without the rest (the "
                           "3-D finder uses whatever this device already has)", CLOUD_BUDGET_S)
        previous = await asyncio.to_thread(nav_map_choice.read_bytes)

        def undo(why: str) -> str:
            """Put the files and the previous choice back (nothing restarted)."""
            self._restore_files_now({"use": replaced}, stamp)
            try:
                nav_map_choice.put_back(previous)
            except OSError as exc:
                logger.error("use map: could not put the previous map choice back: %s", exc)
                return (f"{why}; putting the previous map choice back failed too ({exc}) -- check "
                        f"{nav_map_choice.choice_path()}")
            return f"{why}; nothing was changed"

        # Shielded, and waited for to its end even when this task is
        # cancelled: the undo below must never run beside a write of the
        # choice or after the SIGINT has gone.
        job = asyncio.ensure_future(asyncio.to_thread(self._commit_and_restart, choice))
        try:
            pid = await asyncio.shield(job)
        except asyncio.CancelledError:
            if job.cancelled():
                raise
            try:
                await asyncio.wait({job})
            finally:
                if job.done() and not job.cancelled() and job.exception() is not None:
                    undo("the bridge is stopping")
            raise
        except Exception as exc:  # noqa: BLE001 -- nothing was signalled: put everything back
            raise MapSyncError(undo(f"the nav stack could not be restarted onto the new map ({exc})")) from None
        switched_at = asyncio.get_running_loop().time()
        # An earlier switch's watcher must never lift a refusal from here on:
        # this switch decides the gate now. cancel() is enough -- the watcher's
        # check-and-reload has no await, so it cannot run after this line.
        self._stop_recovery()

        # From here the choice stands: it is what the stack loads now. So a
        # hold a failed site move left (nav_map_choice) is lifted: Nav2 and the
        # bridge read the same choice from here on.
        try:
            await asyncio.to_thread(nav_map_choice.release_hold)
        except OSError as exc:
            logger.error("use map: could not remove the map hold %s (%s); the bridge will start with no map -- "
                         "delete it on the device", nav_map_choice.hold_path(), exc)
        device = await asyncio.to_thread(device_map_hash, map_id, choice.zones_file, self._nav_env_file)
        moved = True if before is None else frame_moved(before, await asyncio.to_thread(yaml_grid_entry,
                                                                                         choice.map_yaml))
        self._map_id, self._zones_file = map_id, choice.zones_file
        set_floor = getattr(self._zone_gate, "set_floor", None)
        if set_floor is not None:
            set_floor(floor_index)     # the chosen floor's zones (FLOORS); reload keeps it
        zone_problem = self._zone_gate.reload(choice.zones_file, map_id)
        try:
            if self._on_switch is not None:
                self._on_switch(map_id, choice.zones_file, device, frame_moved=moved)
        except Exception:  # noqa: BLE001 -- the switch has happened; telling must not undo it
            logger.exception("use map: telling the bridge about the new map failed")
        problems = []
        if zone_problem is not None:
            problems.append(f"its zones did not load: {zone_problem}")
        if device.hash != map_hash:
            problems.append(f"it hashes to {device.hash[:12] if device.hash else 'nothing'} "
                            f"({device.problem or 'different files'}), not {map_hash[:12]}")
        new_pid = await self._await_restart(pid)
        if new_pid is None:
            problems.insert(0, f"the nav stack did not come back within {NAV_RESTART_WAIT_S:g}s (a new main "
                               f"process, active, still the same {NAV_RESTART_STABLE_S:g}s later -- journalctl -u "
                               f"{system.unit})")
        if problems:
            reason = "; ".join(problems)
            # Only slow: the files and zones are right, so the bridge recovers
            # by itself once the stack is back (_recover_after_slow_restart).
            only_slow = new_pid is None and len(problems) == 1
            refusal = (f"this robot was switched to map {map_id!r} but {reason} -- "
                       + ("nav goals are refused until the nav stack is back" if only_slow
                          else "restart the nav stack and the bridge"))
            refuse = getattr(self._zone_gate, "refuse_all", None)
            if refuse is not None:
                refuse(refusal)
                if only_slow:
                    self._start_recovery(map_id, choice.zones_file, pid, refusal, switched_at)
            words = (f"this robot now runs map {map_id!r}, but {reason}; nav goals are refused until "
                     + ("the nav stack is back" if only_slow else "that is put right"))
            if new_pid is None:
                raise MapSyncRefused(f"REJECTED_NAV_NOT_RUNNING: {words}")
            raise MapSyncError(words)
        logger.info("use map: done -- this robot runs map %s floor %d version %s; nav restarted (MainPID %d); "
                    "its position must be set; floors held: %s", map_id, floor_index, map_hash[:12], new_pid,
                    ", ".join(str(i) for i in floors["held"]))
        self._floors_changed()
        result = {"map_id": map_id, "floor_index": floor_index, "map_hash": map_hash, "relocalise": True}
        if len(floors["held"]) > 1 or floors["skipped"]:
            # FLOORS: only for a map with more than one floor, so a
            # single-floor ack is exactly as before.
            result["floors_held"] = floors["held"]
            if floors["skipped"]:
                result["floors_skipped"] = {str(i): why for i, why in sorted(floors["skipped"].items())}
        return result

    async def _await_restart(self, old_pid: int, wait_s: Optional[float] = None) -> Optional[int]:
        """The unit's new MainPID once it has really come back: a main
        process that is not `old_pid`, the unit `active`, and the same
        process, still active, NAV_RESTART_STABLE_S later (a stack that dies
        at once -- a bad map, a crash loop -- shows a new PID too). None after
        `wait_s` (default NAV_RESTART_WAIT_S)."""
        system = self._system
        loop = asyncio.get_running_loop()
        deadline = loop.time() + (NAV_RESTART_WAIT_S if wait_s is None else wait_s)
        while True:
            pid = await asyncio.to_thread(system.main_pid)
            if signalable(pid) and pid != old_pid and await asyncio.to_thread(system.active_state) == "active":
                await asyncio.sleep(NAV_RESTART_STABLE_S)
                same = await asyncio.to_thread(system.main_pid)
                if same == pid and await asyncio.to_thread(system.active_state) == "active":
                    return pid
                logger.warning("use map: %s's new main process %d did not stay up (now %d)", system.unit, pid,
                               same)
            if loop.time() >= deadline:
                return None
            await asyncio.sleep(NAV_RESTART_POLL_S)

    def _start_recovery(self, map_id: str, zones_file: str, old_pid: int, refusal: str,
                        switched_at: float) -> None:
        self._stop_recovery()
        task = asyncio.ensure_future(
            self._recover_after_slow_restart(map_id, zones_file, old_pid, refusal, switched_at))
        task.add_done_callback(_log_recovery_failure)
        self._recovery = task

    def _stop_recovery(self) -> None:
        task, self._recovery = self._recovery, None
        if task is not None and not task.done():
            task.cancel()

    async def _recover_after_slow_restart(self, map_id: str, zones_file: str, old_pid: int, refusal: str,
                                          switched_at: float) -> None:
        """After a "Use this map" whose only problem was a nav stack slower
        than NAV_RESTART_WAIT_S: keep watching the unit by _await_restart's
        rule for NAV_RECOVERY_WAIT_S more. Once it is back, lift the gate's
        refusal by reloading the zones -- but only while the bridge still runs
        `map_id` from `zones_file` and the gate still refuses with exactly
        `refusal`, so a refusal set for any other reason is never cleared. A
        reload that fails leaves the gate refusing with the reload's reason.

        Nothing is republished: the switch (on_switch) already told the
        console the new map and hash and made the robot not localised, and
        the stack that came back is the one that loads them -- the robot's
        position must be set, as after any switch."""
        logger.warning("use map: still watching %s for up to %gs; nav goals are accepted again once it is back",
                       self._system.unit, NAV_RECOVERY_WAIT_S)
        new_pid = await self._await_restart(old_pid, NAV_RECOVERY_WAIT_S)
        loop = asyncio.get_running_loop()
        if new_pid is None:
            # 2026-12-13, rover-jetson: the stack failed (a map with no
            # cloud) and the operator restarted it with sudo 22 min after the
            # switch -- 11 min after this watcher had given up -- so every
            # walk stayed refused until the bridge was restarted. It never
            # gives up now: it says so once, then watches until the stack is
            # back or another Use this map replaces it (_stop_recovery).
            logger.error("use map: the nav stack (%s) has still not come back %.0fs after the switch to map %s; "
                         "nav goals stay refused until it is back -- on the device: sudo systemctl restart %s "
                         "(journalctl -u %s); still watching",
                         self._system.unit, loop.time() - switched_at, map_id, self._system.unit,
                         self._system.unit)
            while new_pid is None:
                new_pid = await self._await_restart(old_pid, NAV_RECOVERY_WAIT_S)
        # No await from here: nothing can change the map or the gate between
        # these checks and the reload.
        if self._map_id != map_id or self._zones_file != zones_file:
            logger.info("use map: the nav stack came back (MainPID %d), but this robot has moved to map %s since; "
                        "the zone gate is left as it is", new_pid, self._map_id or "none")
            return
        if getattr(self._zone_gate, "problem", None) != refusal:
            logger.info("use map: the nav stack came back (MainPID %d), but the zone gate's state changed since "
                        "the switch; it is left as it is", new_pid)
            return
        problem = self._zone_gate.reload(zones_file, map_id)
        if problem is not None:
            logger.error("use map: the nav stack came back (MainPID %d), but map %s's zones did not load (%s); "
                         "every nav goal stays refused", new_pid, map_id, problem)
            return
        logger.info("use map: the nav stack came back (MainPID %d) %.0fs after the switch; nav goals are accepted "
                    "again; set the robot's position", new_pid, loop.time() - switched_at)

    def _running_grid(self):
        """map_hash's entry of the localisation grid the nav stack runs now
        (the choice's, else nav.env's), or None. Blocking."""
        try:
            files = resolve_nav_files(self._zones_file, self._nav_env_file)
        except MapSyncError:
            return None
        return yaml_grid_entry(files.map_yaml)

    def _tell(self, device: DeviceMapHash, relocalise: bool, frame_moved: bool = True) -> None:
        try:
            self._on_hash(device, relocalise, frame_moved)
        except Exception:  # noqa: BLE001 -- publishing must not undo a sync
            logger.exception("map sync: publishing the new map hash failed")


def read_floor_facts(map_id: str, zones_file: str, device) -> "tuple[int | None, dict, str | None]":
    """(active floor, every held floor's hash, the building record's hash)
    for the registration and /state (multi-floor, 0.0.45). Blocking: it
    hashes files. A floor whose files cannot be hashed is left out."""
    import os

    from floors import FloorError, read_building
    from map_integrity import device_floor_hashes

    if getattr(device, "map_yaml", None) is None:
        return None, {}, None
    hashes = device_floor_hashes(map_id, zones_file, device)
    try:
        building = read_building(os.path.dirname(device.map_yaml), map_id)
    except FloorError as exc:
        logger.warning("the building record cannot be read: %s", exc)
        building = None
    return getattr(device, "floor_index", 0), hashes, (building.building_hash if building is not None else None)


def build_map_sync(config, link, zone_gate, on_hash: Callable[[DeviceMapHash, bool, bool], None],
                   on_switch: Optional[Callable[..., None]] = None,
                   on_floors: Optional[Callable[[], None]] = None) -> Optional[MapSync]:
    """The device's MapSync, or None: with nav off (no relay link, no zone
    gate), and on a device whose shared/ predates SYNC_MAP (0.0.26), where
    SYNC_MAP is then refused as unknown before it gets here."""
    if not config.nav_enabled or link is None or zone_gate is None:
        return None
    from shared.schemas import commands as schema

    if not hasattr(schema, "SyncMapParams"):
        logger.info("Send to robot is off: this device's shared/ is older than 0.0.26")
        return None
    from map_budget import device_budget

    budget = device_budget()
    return MapSync(
        map_id=config.nav_map_id, zones_file=config.nav_zones_file, nav_env_file=config.nav_env_file,
        fetch=http_fetch(config.cloud_api_url, config.cloud_api_key, max_bytes=budget["max_download_bytes"]),
        link=link, zone_gate=zone_gate, on_hash=on_hash, on_switch=on_switch, budget=budget,
        on_floors=on_floors,
    )


def _log_unretrieved(task: "asyncio.Task") -> None:
    """A sync whose command timed out still runs to its end (it is shielded);
    its outcome is logged here rather than lost."""
    if task.cancelled():
        return
    exc = task.exception()
    if exc is not None:
        logger.info("map sync ended: %s", exc)


def _log_recovery_failure(task: "asyncio.Task") -> None:
    """The slow-restart watcher is never awaited; an error in it is logged
    here rather than lost (the gate then keeps refusing: fail closed)."""
    if task.cancelled():
        return
    exc = task.exception()
    if exc is not None:
        logger.error("use map: watching for the nav stack failed (%r); nav goals stay refused until the bridge "
                     "restarts", exc)
