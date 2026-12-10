"""Does this robot run the map the console shows? (tracker 1-5-01 / 1-5-09)

The operator copies a map to the device by hand (guide 15 §3/§3.1): the
localisation grid and the planning grid the nav stack loads (named by its env
file, ~/.config/roverhub/nav.env), and the zones.json the bridge enforces
(NAV_ZONES_FILE). Nothing tied those files to the map the console plans on, so
a device could enforce last week's zones while the console showed this week's.

At start the bridge hashes those files exactly as the backend hashes a stored
floor (shared/schemas/map_hash.py) -- `device_map_hash` -- and publishes the
result in its registration (`nav_map_hash`). Every NAV_GOTO, RESET_POSITION
and route leg carries the hash the console planned against (`map_hash`), and
`map_hash_refusal` refuses one that differs.

A missing hash on either side is today's behaviour plus a warning, so nothing
breaks before both sides are updated: a console older than 0.0.20 (or a map
stored before it) sends none, and a device whose files cannot be hashed has
none -- the warning says why.

The files are hashed once, at start, which is when the bridge loads the zones
and close to when the nav stack loads its maps. After copying new files,
restart both (guide 15 §3.1 step 4 says so already); a hash taken before the
copy would otherwise vouch for files no longer on disk. "Send to robot"
(map_sync.py, SYNC_MAP, 0.0.26) replaces the files from the console instead,
reloads them in place and hashes them again, so it needs no restart.

FLOORS (0.0.45). zones.json may carry every floor's zones; a floor's hash
covers only its own (floors.floor_content_hash), so the hash here is the
ACTIVE floor's -- the console's choice (nav_map_choice.py, which SET_FLOOR
moves), floor 0 without one. A file with no `floor` on any zone hashes
exactly as before. `nav_floor_hashes` (floors.floor_hashes) has every floor
the device holds.

Never raises, and imports map_hash lazily: a device whose shared/ predates
0.0.20 reports "no hash" instead of failing at import.
"""
from __future__ import annotations

import logging
import os
from dataclasses import dataclass
from typing import Dict, Optional

logger = logging.getLogger("robot_bridge.map_integrity")

# Where scripts/nav_service.sh reads the nav stack's maps from (its own default,
# and deploy/nav.env.example's). The bridge reads the same file, so it hashes
# what the stack was told to load rather than a second list that could disagree.
DEFAULT_NAV_ENV_FILE = "~/.config/roverhub/nav.env"

MISMATCH_CODE = "REJECTED_NAV_MAP_HASH_MISMATCH"


@dataclass(frozen=True)
class DeviceMapHash:
    """The device's map hash, or None with `problem` saying why."""

    hash: Optional[str]
    problem: Optional[str] = None
    map_yaml: Optional[str] = None
    planning_yaml: Optional[str] = None
    zones_file: Optional[str] = None
    # The floor hashed (FLOORS): the choice's, 0 without one.
    floor_index: int = 0


def read_nav_env(path: str) -> Dict[str, str]:
    """KEY=value lines, read the way scripts/nav_service.sh reads them: comments
    and blank lines skipped, a trailing CR and one pair of quotes stripped, a
    leading ~/ expanded. Nothing is evaluated. Raises OSError or ValueError."""
    values: Dict[str, str] = {}
    with open(path, encoding="utf-8") as handle:
        for number, line in enumerate(handle, start=1):
            line = line.rstrip("\n").rstrip("\r")
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            key, separator, value = line.strip().partition("=")
            if not separator or not key.replace("_", "").isalnum() or key[0].isdigit():
                raise ValueError(f"line {number} is not KEY=value")
            if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
                value = value[1:-1]
            if value.startswith("~/"):
                value = os.path.expanduser(value)
            values[key] = value
    return values


def read_nav_env_with_choice(nav_env_file: str = "") -> Dict[str, str]:
    """nav.env as nav_service.sh reads it, with the console's map choice
    (nav_map_choice.py, "Use this map") laid over it: when there is a choice,
    its map_yaml and planning_yaml replace NAV_MAP_YAML and NAV_PLANNING_YAML
    (a choice with no planning grid removes NAV_PLANNING_YAML), and a missing
    env file is no error -- a device that has never had a map has none. Raises
    OSError or ValueError (nav_map_choice.NavMapChoiceError for a broken
    choice file)."""
    import nav_map_choice

    env_file = os.path.expanduser(nav_env_file or DEFAULT_NAV_ENV_FILE)
    choice = nav_map_choice.read()
    if choice is None:
        return read_nav_env(env_file)
    try:
        env = read_nav_env(env_file)
    except FileNotFoundError:
        env = {}
    env["NAV_MAP_YAML"] = choice.map_yaml
    if choice.planning_yaml:
        env["NAV_PLANNING_YAML"] = choice.planning_yaml
    else:
        env.pop("NAV_PLANNING_YAML", None)
    return env


def device_map_hash(map_id: str, zones_file: str, nav_env_file: str = "") -> DeviceMapHash:
    """Hash the files this device's nav runs on. Never raises."""
    if not map_id:
        return DeviceMapHash(None, "NAV_MAP_ID is not set")
    if not zones_file:
        return DeviceMapHash(None, "NAV_ZONES_FILE is not set")
    try:
        from shared.schemas.map_hash import MapHashError
    except ImportError:
        return DeviceMapHash(None, "this device's shared/ is older than 0.0.20 and cannot hash a map",
                             zones_file=zones_file)
    env_file = os.path.expanduser(nav_env_file or DEFAULT_NAV_ENV_FILE)
    try:
        env = read_nav_env_with_choice(env_file)
        floor = chosen_floor(map_id)
    except (OSError, ValueError) as exc:
        return DeviceMapHash(None, f"cannot read the nav stack's env file {env_file} or the map choice: {exc}",
                             zones_file=zones_file)
    map_yaml = env.get("NAV_MAP_YAML") or None
    planning_yaml = env.get("NAV_PLANNING_YAML") or None
    if map_yaml is None:
        return DeviceMapHash(None, f"{env_file} sets no NAV_MAP_YAML", None, planning_yaml, zones_file, floor)
    try:
        from floors import floor_content_hash

        value = floor_content_hash(map_id, map_yaml, planning_yaml, zones_file, floor)
    except MapHashError as exc:
        return DeviceMapHash(None, str(exc), map_yaml, planning_yaml, zones_file, floor)
    except Exception as exc:  # a start-up check must never stop the bridge
        logger.exception("hashing the map files failed")
        return DeviceMapHash(None, f"hashing the map files failed: {exc}", map_yaml, planning_yaml, zones_file,
                             floor)
    return DeviceMapHash(value, None, map_yaml, planning_yaml, zones_file, floor)


def chosen_floor(map_id: str) -> int:
    """The active floor (FLOORS): the console's choice when it names
    `map_id`, else 0. Raises nav_map_choice.NavMapChoiceError (a ValueError)
    for a choice file that cannot be read."""
    import nav_map_choice

    choice = nav_map_choice.read()
    if choice is None or choice.map_id != map_id:
        return 0
    return choice.floor_index


def device_floor_hashes(map_id: str, zones_file: str, active: Optional[DeviceMapHash]) -> Dict[str, str]:
    """{str(floor): hash} for every floor this device holds (FLOORS): the
    floors beside the active floor's localisation yaml, with the active
    floor's own hash (`active`) over its entry. Never raises. Blocking."""
    from floors import floor_hashes

    if not map_id or active is None:
        return {}
    map_dir = os.path.dirname(active.map_yaml) if active.map_yaml else None
    try:
        return floor_hashes(map_id, map_dir, zones_file, (active.floor_index, active.hash))
    except Exception:  # noqa: BLE001 -- never stops the bridge
        logger.exception("hashing the floors held failed")
        return {str(active.floor_index): active.hash} if active.hash else {}


def describe(device: Optional[DeviceMapHash]) -> str:
    """One log line about the device's hash."""
    if device is None:
        return "map hash: not computed"
    if device.hash is None:
        return f"map hash: none ({device.problem}) -- walks are not checked against the console's map version"
    return (f"map hash: {device.hash} (localisation {device.map_yaml}, planning "
            f"{device.planning_yaml or 'none'}, zones {device.zones_file})")


def _short(value: str) -> str:
    return value[:12]


def map_hash_refusal(device: Optional[DeviceMapHash], command_hash: Optional[str], map_id: str,
                     what: str = "the point") -> Optional[str]:
    """"<CODE>: <why>" when the command was planned on another version of the
    map than the files this device runs, else None. A hash missing on either
    side is accepted, with a warning naming which side and why."""
    device_hash = device.hash if device is not None else None
    if command_hash is None:
        if device_hash is not None:
            logger.warning(
                "%s on map %r carries no map hash (a console older than 0.0.20, or a map stored before it); "
                "accepted without checking it against this device's map files (%s)",
                what, map_id, _short(device_hash))
        return None
    if device_hash is None:
        problem = device.problem if device is not None else "not computed"
        logger.warning(
            "%s was planned on version %s of map %r, but this device has no map hash (%s); "
            "accepted without checking", what, _short(command_hash), map_id, problem)
        return None
    if command_hash == device_hash:
        return None
    return (f"{MISMATCH_CODE}: {what} was planned on version {_short(command_hash)} of map {map_id!r}, "
            f"but this robot runs version {_short(device_hash)} -- its map files or zones.json differ from "
            "the console's. Copy them to the robot again (guide 15, section 3.1) and restart its nav stack and "
            "bridge, or reload the map in the console")
