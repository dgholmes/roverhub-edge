"""Which site this robot belongs to, as chosen from the console ("Move to
site", SET_SITE, schema 0.0.29) -- read here so perception follows the robot.

The bridge writes ~/.local/state/roverhub/site.json ({"site_id": "..."}, or
SITE_CHOICE_FILE) and reads it over SITE_ID (robot_bridge/site_choice.py).
Perception runs as the same user and reads the same file the same way over
its own .env's SITE_ID, at start (config.py) and every SITE_CHECK_INTERVAL_S
while it runs (main.watch_site): when the robot moves, perception ends and
Restart=always starts it again under the new site.

Perception may not import the bridge (tests/test_isolation.py), so this is a
small copy of the reader. Stdlib only. Never raises: a file that cannot be
used is logged and read as no choice, so perception keeps .env's SITE_ID
exactly as the bridge does.
"""
from __future__ import annotations

import json
import logging
import os
import re
from typing import Mapping, Optional

STATE_FILE = "~/.local/state/roverhub/site.json"
ENV_VAR = "SITE_CHOICE_FILE"
# shared/schemas/commands.py SITE_ID_PATTERN.
SITE_ID_RE = re.compile(r"[A-Za-z0-9_.-]{1,64}")

log = logging.getLogger("perception.site_choice")


def choice_path(env: Optional[Mapping[str, str]] = None) -> str:
    env = os.environ if env is None else env
    return os.path.expanduser((env.get(ENV_VAR) or "").strip() or STATE_FILE)


def read(env: Optional[Mapping[str, str]] = None) -> Optional[str]:
    """The chosen site id, or None (no file, or one that cannot be used)."""
    where = choice_path(env)
    try:
        with open(where, "rb") as handle:
            raw = handle.read()
    except FileNotFoundError:
        return None
    except OSError as exc:
        log.error("cannot read the site choice %s (%s): using SITE_ID from .env", where, exc)
        return None
    try:
        doc = json.loads(raw.decode("utf-8"))
    except ValueError:
        log.error("the site choice %s is not JSON: using SITE_ID from .env", where)
        return None
    site = doc.get("site_id") if isinstance(doc, dict) else None
    if not isinstance(site, str) or not SITE_ID_RE.fullmatch(site):
        log.error("the site choice %s names no usable site: using SITE_ID from .env", where)
        return None
    return site


def site_for(env: Mapping[str, str], env_site_id: str) -> str:
    """The site perception runs at: the console's choice over .env's."""
    return read(env) or env_site_id
