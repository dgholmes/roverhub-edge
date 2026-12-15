"""Which map this device navigates on, chosen from the console ("Use this map",
USE_NAV_MAP, schema 0.0.29).

WHY
---
Until 0.0.29 a device's map was named twice by hand: NAV_MAP_ID and
NAV_ZONES_FILE in the bridge's .env, the localisation and planning yamls in the
nav stack's nav.env (guide 15 §3). Changing maps meant editing both and
restarting both, over ssh. USE_NAV_MAP builds the floor's files into
~/maps/<map_id>/ (map_sync.py) and records the choice HERE, in one small JSON
file that both readers prefer over their env files:

  - the bridge (config.py, at start): `map_id` over NAV_MAP_ID, `zones_file`
    over NAV_ZONES_FILE; and map_integrity / map_sync read `map_yaml` and
    `planning_yaml` over nav.env's NAV_MAP_YAML / NAV_PLANNING_YAML, so the
    hash is taken of the files the stack loads;
  - scripts/nav_service.sh, at every start: `map_yaml` / `planning_yaml` over
    nav.env's.

Neither env file is ever edited. Deleting this file goes back to them.

    {"map_id": "map-office", "floor_index": 0,
     "map_yaml": "/home/rover/maps/map-office/floor0_localisation.yaml",
     "planning_yaml": "/home/rover/maps/map-office/floor0_planning.yaml",
     "zones_file": "/home/rover/maps/map-office/zones.json"}

`planning_yaml` is null for a floor with no planning grid (only allowed where
the nav stack runs without Nav2, NAV_NAV2=false).

The path is ~/.local/state/roverhub/nav_map.json, or NAV_MAP_CHOICE_FILE when
set (in the bridge's environment AND the nav unit's: they must agree, like
NAV_PAUSE_FILE). A file that exists but cannot be read is an error, never "no
choice": falling back to the env files would put the bridge and the stack on
different maps.

THE HOLD (fix round 2)
----------------------
"Move to site" restarts the nav unit so Nav2 loads what the restarted bridge
reads. When that restart cannot be sent (the signal refused), Nav2 keeps the
old site's map, and at .env's site the restarted bridge would accept goals on
.env's map under it. So the move writes a hold, nav_map.hold beside the
choice file: while it exists -- even unreadable -- config.py gives the bridge
no map (every goal and Set position refused), whatever the choice or .env
say. "Use this map" lifts it once its own restart has been sent, because Nav2
and the bridge then read the same choice. Written and removed with fsync.

Stdlib only.
"""
from __future__ import annotations

import json
import os
import re
import tempfile
from dataclasses import asdict, dataclass
from typing import Optional

STATE_FILE = "~/.local/state/roverhub/nav_map.json"
ENV_VAR = "NAV_MAP_CHOICE_FILE"

# The backend's MAP_ID_RE (roverhub-backend/maps/store.py): a map id is also a
# directory name here (~/maps/<map_id>/), so nothing else is accepted -- no
# "/", no "..", no leading dot.
MAP_ID_RE = re.compile(r"[A-Za-z0-9](?:[A-Za-z0-9_.-]{0,126}[A-Za-z0-9_-])?")


class NavMapChoiceError(ValueError):
    """The choice file exists but cannot be used. The message says why."""


@dataclass(frozen=True)
class NavMapChoice:
    map_id: str
    floor_index: int
    map_yaml: str
    planning_yaml: Optional[str]
    zones_file: str


def plain_map_id(map_id) -> bool:
    return isinstance(map_id, str) and bool(MAP_ID_RE.fullmatch(map_id))


def choice_path(path: Optional[str] = None) -> str:
    """`path`, else $NAV_MAP_CHOICE_FILE, else STATE_FILE; ~ expanded."""
    return os.path.expanduser(path or os.environ.get(ENV_VAR, "").strip() or STATE_FILE)


def _text(doc: dict, key: str, where: str, optional: bool = False) -> Optional[str]:
    value = doc.get(key)
    if value is None and optional:
        return None
    if not isinstance(value, str) or not value.strip():
        raise NavMapChoiceError(f"{where}: {key} is not a path")
    return value


def read(path: Optional[str] = None) -> Optional[NavMapChoice]:
    """The choice, or None when there is no file. Raises NavMapChoiceError
    for a file that exists but is not a usable choice."""
    where = choice_path(path)
    try:
        with open(where, "rb") as handle:
            raw = handle.read()
    except FileNotFoundError:
        return None
    except OSError as exc:  # a directory there, no permission, an I/O error
        raise NavMapChoiceError(f"cannot read {where}: {exc.strerror or exc}") from None
    try:
        # UnicodeDecodeError is a ValueError: garbage bytes are "not JSON"
        # (final review I1 -- uncaught, it crash-looped the bridge).
        doc = json.loads(raw.decode("utf-8"))
    except ValueError:
        raise NavMapChoiceError(f"{where} is not JSON") from None
    if not isinstance(doc, dict):
        raise NavMapChoiceError(f"{where} is not a JSON object")
    if not plain_map_id(doc.get("map_id")):
        raise NavMapChoiceError(f"{where}: map_id {doc.get('map_id')!r} is not a map id")
    floor = doc.get("floor_index")
    if type(floor) is not int or floor < 0:
        raise NavMapChoiceError(f"{where}: floor_index {floor!r} is not a floor number")
    return NavMapChoice(
        map_id=doc["map_id"], floor_index=floor,
        map_yaml=_text(doc, "map_yaml", where),
        planning_yaml=_text(doc, "planning_yaml", where, optional=True),
        zones_file=_text(doc, "zones_file", where),
    )


def hold_path() -> str:
    """nav_map.hold, beside the choice file (so NAV_MAP_CHOICE_FILE moves both)."""
    return os.path.join(os.path.dirname(choice_path()) or ".", "nav_map.hold")


def held() -> Optional[str]:
    """Why the bridge must run with no map (the hold, module doc), or None.
    A hold that exists but cannot be read still holds: failing closed is the
    point of it. Never raises."""
    where = hold_path()
    if not os.path.lexists(where):
        return None
    try:
        with open(where, "rb") as handle:
            text = handle.read().decode("utf-8", errors="replace").strip()
    except OSError as exc:
        return f"the hold file {where} exists but cannot be read ({exc.strerror or exc})"
    return text or f"the hold file {where} exists"


def hold(reason: str) -> None:
    """Write the hold atomically, fsynced. Raises OSError."""
    _replace(hold_path(), (reason.strip() + "\n").encode("utf-8"))


def release_hold() -> None:
    """Remove the hold, fsynced; nothing to do without one. Raises OSError."""
    where = hold_path()
    try:
        os.remove(where)
    except FileNotFoundError:
        return
    _fsync_directory(os.path.dirname(where) or ".")


def env_maps_off_path() -> str:
    """nav_map.elsewhere, beside the choice file: present while the robot is
    at a site other than .env's SITE_ID (THE ENV MAPS AFTER A MOVE)."""
    return os.path.join(os.path.dirname(choice_path()) or ".", "nav_map.elsewhere")


def env_maps_off() -> Optional[str]:
    """Why the env files' maps do not apply here, or None when they do.

    THE ENV MAPS AFTER A MOVE (2026-12-16). nav.env's maps (and .env's
    NAV_MAP_ID) are .env's site's. config.py already gives the bridge no map
    at another site, but nav_service.sh cannot see the site, and with no
    choice it fell back to nav.env's: at COEX, rover-jetson's cloud localiser
    searched the office's cloud for an hour. So "Move to site" writes this
    marker away from .env's site and removes it back there; with it and no
    choice, nav_service.sh runs no map and waits for "Use this map". Like the
    hold, one that exists but cannot be read still says off. Never raises."""
    where = env_maps_off_path()
    if not os.path.lexists(where):
        return None
    try:
        with open(where, "rb") as handle:
            text = handle.read().decode("utf-8", errors="replace").strip()
    except OSError as exc:
        return f"the marker {where} exists but cannot be read ({exc.strerror or exc})"
    return text or f"the marker {where} exists"


def set_env_maps_off(reason: Optional[str]) -> None:
    """Write the marker with `reason` (fsynced), or remove it for None.
    Raises OSError."""
    where = env_maps_off_path()
    if reason is not None:
        _replace(where, (reason.strip() + "\n").encode("utf-8"))
        return
    try:
        os.remove(where)
    except FileNotFoundError:
        return
    _fsync_directory(os.path.dirname(where) or ".")


def read_bytes(path: Optional[str] = None) -> Optional[bytes]:
    """The file's bytes exactly, or None when there is none: what a failed
    switch puts back (a broken file is put back broken, not removed)."""
    try:
        with open(choice_path(path), "rb") as handle:
            return handle.read()
    except FileNotFoundError:
        return None


def _replace(where: str, data: bytes) -> None:
    directory = os.path.dirname(where) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".nav_map.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, where)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    _fsync_directory(directory)


def _fsync_directory(directory: str) -> None:
    """The rename or removal survives a power cut before the restart that
    follows it (the Jetson's abrupt restarts are power cuts): site_choice's
    helper, one copy of it."""
    import site_choice

    site_choice.fsync_directory(directory)


def write(choice: NavMapChoice, path: Optional[str] = None) -> None:
    """Write the choice atomically: the file is the old one or the new one at
    every moment. Raises OSError, or NavMapChoiceError for a choice that
    read() would refuse."""
    if not plain_map_id(choice.map_id):
        raise NavMapChoiceError(f"map_id {choice.map_id!r} is not a map id")
    data = (json.dumps(asdict(choice), indent=2) + "\n").encode("utf-8")
    _replace(choice_path(path), data)


def put_back(previous: Optional[bytes], path: Optional[str] = None) -> None:
    """Restore what read_bytes() returned: those bytes, or no file at all,
    fsynced in the directory like write(). Raises OSError."""
    where = choice_path(path)
    if previous is None:
        try:
            os.remove(where)
        except FileNotFoundError:
            return
        _fsync_directory(os.path.dirname(where) or ".")
        return
    _replace(where, previous)
