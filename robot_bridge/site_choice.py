"""Which site this robot belongs to, chosen from the console ("Move to site",
SET_SITE, schema 0.0.29).

WHY
---
Until 0.0.29 a robot's site was SITE_ID in the bridge's .env, changed by hand
over ssh. SET_SITE records the console's choice HERE, and the bridge reads it
at start over SITE_ID (config.py), so every topic it writes moves to
roverhub/<site>/<robot>/... after the restart SET_SITE ends with. .env is never
edited; deleting this file goes back to it.

    {"site_id": "site-b"}

.env's NAV_MAP_ID / NAV_ZONES_FILE name a map at .env's site, so at another
site they are not used (config.py): the robot arrives with no map, and "Use
this map" gives it one there (nav_map_choice.py, which SET_SITE clears).

The path is ~/.local/state/roverhub/site.json, or SITE_CHOICE_FILE when set.
A file that exists but cannot be read -- unreadable, not UTF-8, not JSON, not
a site id -- raises SiteChoiceError and nothing else; config.py then falls
back to SITE_ID, loudly. The bridge must still start and be reachable
somewhere to be moved again: an exception escaping here would crash-loop it
forever under Restart=always.

perception/site_choice.py reads the same file the same way (perception may
not import the bridge).

Stdlib only.
"""
from __future__ import annotations

import json
import os
import re
import tempfile
from typing import Optional

STATE_FILE = "~/.local/state/roverhub/site.json"
ENV_VAR = "SITE_CHOICE_FILE"

# shared/schemas/commands.py SITE_ID_PATTERN: a site id is a topic level, so
# no "/", no wildcards, no whitespace.
SITE_ID_RE = re.compile(r"[A-Za-z0-9_.-]{1,64}")


class SiteChoiceError(ValueError):
    """The choice file exists but cannot be used, or a site id is not one."""


def plain_site_id(site_id) -> bool:
    return isinstance(site_id, str) and bool(SITE_ID_RE.fullmatch(site_id))


def choice_path(path: Optional[str] = None) -> str:
    """`path`, else $SITE_CHOICE_FILE, else STATE_FILE; ~ expanded."""
    return os.path.expanduser(path or os.environ.get(ENV_VAR, "").strip() or STATE_FILE)


def read(path: Optional[str] = None) -> Optional[str]:
    """The chosen site id, or None when there is no file. Raises
    SiteChoiceError for a file that exists but is not a usable choice."""
    where = choice_path(path)
    try:
        with open(where, "rb") as handle:
            raw = handle.read()
    except FileNotFoundError:
        return None
    except OSError as exc:
        raise SiteChoiceError(f"cannot read {where}: {exc.strerror or exc}") from None
    try:
        # UnicodeDecodeError is a ValueError: garbage bytes are "not JSON".
        doc = json.loads(raw.decode("utf-8"))
    except ValueError:
        raise SiteChoiceError(f"{where} is not JSON") from None
    if not isinstance(doc, dict):
        raise SiteChoiceError(f"{where} is not a JSON object")
    if not plain_site_id(doc.get("site_id")):
        raise SiteChoiceError(f"{where}: site_id {doc.get('site_id')!r} is not a site id")
    return doc["site_id"]


def write(site_id: str, path: Optional[str] = None) -> None:
    """Write the choice atomically: the file is the old one or the new one at
    every moment. Raises OSError, or SiteChoiceError for a site id read()
    would refuse."""
    if not plain_site_id(site_id):
        raise SiteChoiceError(f"site_id {site_id!r} is not a site id")
    where = choice_path(path)
    directory = os.path.dirname(where) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".site.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write((json.dumps({"site_id": site_id}) + "\n").encode("utf-8"))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, where)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    fsync_directory(directory)


def fsync_directory(directory: str) -> None:
    """Make a rename or a removal in `directory` survive a power cut (the
    Jetson's abrupt restarts are power cuts). Best effort: a platform that
    cannot open a directory (Windows) is skipped."""
    try:
        fd = os.open(directory or ".", os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)
