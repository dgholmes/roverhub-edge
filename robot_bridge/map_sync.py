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

Stdlib only (urllib, like snapshots.py and audio_clips.py), and no numpy: the
bridge never imports it. map_hash is imported lazily, like map_integrity does.
"""
from __future__ import annotations

import asyncio
import glob
import json
import logging
import os
import re
import shutil
import tempfile
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from clock import utc_now
from cloud_auth import auth_headers, describe_refusal
from map_integrity import DEFAULT_NAV_ENV_FILE, DeviceMapHash, device_map_hash, read_nav_env

logger = logging.getLogger("robot_bridge.map_sync")

# The order parts are reported in, and the result's words for them
# (shared.schemas.commands.SyncMapPart).
PARTS = ("planning", "localisation", "zones")
ZONES_FILE_VERSION = 1
# Backups kept per replaced file, newest first.
BACKUPS_KEPT = 3
# One download. A floor's grid is a few MB; anything this size is not a map.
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
        env = read_nav_env(env_file)
    except (OSError, ValueError) as exc:
        raise MapSyncError(f"cannot read the nav stack's env file {env_file}: {exc}") from None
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
        out.append(entry)
    doc = {"version": ZONES_FILE_VERSION, "map_id": map_id, "zones": out}
    return (json.dumps(doc, indent=2) + "\n").encode("utf-8")


@dataclass
class Plan:
    """What a sync writes: target path -> new bytes, per part, for the parts
    that changed. `staged_hash` is the staged files' content hash."""

    staged_hash: str
    changed: List[str]
    writes: Dict[str, Dict[str, bytes]] = field(default_factory=dict)


def _read(path: str) -> Optional[bytes]:
    try:
        with open(path, "rb") as handle:
            return handle.read()
    except OSError:
        return None


def _part_entry(kind: str, path: Optional[str], map_id: str):
    """map_hash's entry for one part of the files at `path` (None: no such
    part), or the string "unreadable" when they cannot be hashed."""
    from shared.schemas.map_hash import MapHashError, grid_entry_from_yaml, zone_entries, zones_from_file

    if path is None:
        return None
    try:
        if kind == "zones":
            file_map, zones = zones_from_file(path)
            return (file_map == map_id, zone_entries(zones))
        return grid_entry_from_yaml(path)
    except (MapHashError, OSError, ValueError, TypeError) as exc:
        logger.info("map sync: this robot's current %s cannot be hashed (%s); it will be replaced", kind, exc)
        return "unreadable"


def build_plan(files: NavFiles, map_id: str, site_map: dict, floor_index: int,
               grid_pgm: bytes, planning_pgm: Optional[bytes], staging_dir: str) -> Plan:
    """Stage the new files in `staging_dir`, hash them, and say what changed.
    Raises MapSyncError naming the problem; touches nothing outside the
    staging directory."""
    from shared.schemas.map_hash import MapHashError, hash_device_files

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
        text = edit_nav2_yaml(read_text(yaml_path), float(resolution), (float(origin[0]), float(origin[1])))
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
        staged_hash = hash_device_files(map_id, staged_yaml["localisation"], staged_yaml.get("planning"),
                                        staged_zones)
    except MapHashError as exc:
        raise MapSyncError(f"the files built from the cloud's map cannot be hashed: {exc}") from None

    staged_paths = {"localisation": staged_yaml["localisation"], "planning": staged_yaml.get("planning"),
                    "zones": staged_zones}
    current_paths = {"localisation": files.map_yaml, "planning": files.planning_yaml, "zones": files.zones_file}
    changed = []
    writes: Dict[str, Dict[str, bytes]] = {}
    for kind in PARTS:
        if kind not in final:
            continue
        if _part_entry(kind, current_paths[kind], map_id) == _part_entry(kind, staged_paths[kind], map_id):
            continue
        changed.append(kind)
        # Within a part, only the files whose bytes differ.
        writes[kind] = {path: data for path, data in final[kind].items() if _read(path) != data}
    return Plan(staged_hash, changed, writes)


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


# --- the sync -------------------------------------------------------------------


class MapSync:
    """One device's "Send to robot". `run` does a whole sync and returns the
    ack's result; `active` is True from `begin` until it ends.

    `fetch(path) -> bytes` downloads from the cloud (http_fetch); `link` is
    the NavLink (load_map); `zone_gate` the bridge's NavZoneGate; and
    `on_hash(DeviceMapHash, relocalise)` is told the device's new hash after
    every sync that touched anything, successful or restored."""

    def __init__(self, *, map_id: str, zones_file: str, nav_env_file: str, fetch: Callable[[str], bytes],
                 link, zone_gate, on_hash: Callable[[DeviceMapHash, bool], None]) -> None:
        self._map_id = map_id
        self._zones_file = zones_file
        self._nav_env_file = nav_env_file
        self._fetch = fetch
        self._link = link
        self._zone_gate = zone_gate
        self._on_hash = on_hash
        self.active = False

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
        try:
            files, plan = await asyncio.wait_for(self._prepare(map_hash, floor_index), PREPARE_BUDGET_S)
        except asyncio.TimeoutError:
            raise MapSyncError(f"getting the map ready took longer than {PREPARE_BUDGET_S:g}s (is the cloud slow "
                               "or unreachable?); nothing was changed") from None
        if not plan.changed:
            device = await asyncio.to_thread(device_map_hash, map_id, self._zones_file, self._nav_env_file)
            self._tell(device, False)
            return {"map_hash": map_hash, "changed": [], "relocalise": False}

        # 4-6. Replace, make live, verify; restore on any failure.
        return await self._apply(files, plan, map_hash)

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
        quoted = urllib.parse.quote(map_id, safe="")
        site_map = await self._get_json(f"/maps/{quoted}")
        if site_map.get("map_id") != map_id:
            raise MapSyncError(f"the cloud answered with map {site_map.get('map_id')!r}, not {map_id!r}")
        floor = next((f for f in site_map.get("floors") or [] if f.get("index") == floor_index), None)
        if floor is None:
            raise MapSyncError(f"map {map_id!r} has no floor {floor_index} in the cloud")
        cloud_hash = floor.get("content_hash")
        if cloud_hash is not None and cloud_hash != map_hash:
            raise MapSyncError(
                f"the map changed since the console sent it: the cloud's floor {floor_index} is version "
                f"{cloud_hash[:12]}, the console asked for {map_hash[:12]} -- reload Maps and send it again")
        has_planning = floor.get("planning") is not None
        if files.planning_yaml is not None and not has_planning:
            raise MapSyncError(f"map {map_id!r} floor {floor_index} has no planning grid, and this robot "
                               "plans on one -- make it in Missions > Maps first")
        if files.planning_yaml is None and has_planning:
            raise MapSyncError("this robot's nav stack has no planning grid (NAV_PLANNING_YAML is not set in "
                               "its env file), so it cannot run this map's -- set one up by hand first "
                               "(guide 15, section 3.1)")
        grid = await asyncio.to_thread(self._fetch, f"/maps/{quoted}/floors/{floor_index}/grid")
        planning = (await asyncio.to_thread(self._fetch, f"/maps/{quoted}/floors/{floor_index}/planning")
                    if has_planning else None)
        logger.info("map sync: downloaded the floor (grid %d bytes, planning %s bytes, %d zones)", len(grid),
                    "no" if planning is None else len(planning), len(site_map.get("zones") or []))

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
        logger.info("map sync: the built files hash to %s, as asked; changed: %s", map_hash[:12],
                    ", ".join(plan.changed) or "nothing")
        return files, plan

    async def _apply(self, files: NavFiles, plan: Plan, map_hash: str) -> dict:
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
            await self._activate(files, plan.changed, loaded)
            device = await asyncio.to_thread(device_map_hash, self._map_id, self._zones_file, self._nav_env_file)
            if device.hash != map_hash:
                raise MapSyncError(
                    f"after the swap this robot hashes to {device.hash[:12] if device.hash else 'nothing'} "
                    f"({device.problem or 'different files'}), not {map_hash[:12]}")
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
            raise MapSyncError(await self._restore(files, replaced, loaded, stamp, str(reason))) from None
        finally:
            for items in replaced.values():
                for item in items:
                    await asyncio.to_thread(prune_backups, item.path)
        relocalise = "localisation" in plan.changed
        self._tell(device, relocalise)
        logger.info("map sync: done -- this robot now runs map %s version %s (%s)%s", self._map_id,
                    map_hash[:12], ", ".join(plan.changed),
                    "; its position must be set again" if relocalise else "")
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
                       stamp: str, reason: str) -> str:
        """Put every replaced file back, reload what had been touched, publish
        the hash. Returns the command's failure reason."""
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
        self._tell(device, relocalise)
        words = f"{reason}; the previous map was restored"
        if problems:
            words = f"{reason}; restoring the previous map failed too ({'; '.join(problems)}) -- nav goals are " \
                    "refused until the nav stack and the bridge are restarted"
        elif relocalise:
            words += " -- set the robot's position again"
        return words

    def _tell(self, device: DeviceMapHash, relocalise: bool) -> None:
        try:
            self._on_hash(device, relocalise)
        except Exception:  # noqa: BLE001 -- publishing must not undo a sync
            logger.exception("map sync: publishing the new map hash failed")


def build_map_sync(config, link, zone_gate, on_hash: Callable[[DeviceMapHash, bool], None]) -> Optional[MapSync]:
    """The device's MapSync, or None: with nav off (no relay link, no zone
    gate), and on a device whose shared/ predates SYNC_MAP (0.0.26), where
    SYNC_MAP is then refused as unknown before it gets here."""
    if not config.nav_enabled or link is None or zone_gate is None:
        return None
    from shared.schemas import commands as schema

    if not hasattr(schema, "SyncMapParams"):
        logger.info("Send to robot is off: this device's shared/ is older than 0.0.26")
        return None
    return MapSync(
        map_id=config.nav_map_id, zones_file=config.nav_zones_file, nav_env_file=config.nav_env_file,
        fetch=http_fetch(config.cloud_api_url, config.cloud_api_key), link=link, zone_gate=zone_gate,
        on_hash=on_hash,
    )


def _log_unretrieved(task: "asyncio.Task") -> None:
    """A sync whose command timed out still runs to its end (it is shielded);
    its outcome is logged here rather than lost."""
    if task.cancelled():
        return
    exc = task.exception()
    if exc is not None:
        logger.info("map sync ended: %s", exc)
