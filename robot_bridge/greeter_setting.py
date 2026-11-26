"""The operator's Greeter mode setting, kept on the device (SET_GREETER,
schema 0.0.36; spec 2026-11-26-greet-and-greeter-mode-design.md).

SET_GREETER carries the whole setting (shared.schemas.greeter.
SetGreeterParams) and it replaces the one here, the way SET_DETECTION
replaces detection.json (detection_setting.py): written atomically, so the
file is the old setting or the new one at every moment, never half of one.

A restart never turns Greeter mode on by itself. The bridge reads this file
at start; only a stored `"enabled": true` -- which only an operator's
SET_GREETER writes -- turns it on. A missing, unreadable or invalid file is
"off" (load() says why, and the bridge logs it).

The greeting itself is a speech clip from the backend's audio-clips store.
It is kept here too (clip_path), so a robot whose cloud link is down still
says it: Greeter mode must work without the cloud (the spec's "the bridge is
the safety authority and must work with the cloud link down").

Paths: ~/.local/state/roverhub/greeter.json and greeter-clips/<clip_id>.pcm
beside it, or GREETER_SETTING_FILE (BridgeConfig.greeter_setting_file).

Stdlib only; the schema is passed in by the caller.
"""
from __future__ import annotations

import json
import os
import re
import tempfile
from typing import Optional, Tuple

from site_choice import fsync_directory

SETTING_FILE = "~/.local/state/roverhub/greeter.json"
ENV_VAR = "GREETER_SETTING_FILE"
CLIPS_DIR = "greeter-clips"

# shared.schemas.greeter.CLIP_ID_PATTERN, minus a leading dot, so a clip id
# can never name a hidden file or a parent directory here.
_SAFE_CLIP_ID = re.compile(r"^[A-Za-z0-9_-][A-Za-z0-9_.-]{0,127}$")


def setting_path(path: Optional[str] = None) -> str:
    """`path` (BridgeConfig.greeter_setting_file), else $GREETER_SETTING_FILE,
    else SETTING_FILE; ~ expanded."""
    return os.path.expanduser((path or "").strip() or os.environ.get(ENV_VAR, "").strip() or SETTING_FILE)


def _atomic_write(where: str, data: bytes, prefix: str) -> None:
    directory = os.path.dirname(where) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=prefix, suffix=".tmp", dir=directory)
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
    fsync_directory(directory)


def write(setting: dict, path: Optional[str] = None) -> str:
    """Write the whole setting (a SetGreeterParams' model_dump()) atomically
    and return where. Raises OSError; nothing is left behind but the old file."""
    where = setting_path(path)
    _atomic_write(where, (json.dumps(setting, sort_keys=True) + "\n").encode("utf-8"), ".greeter.")
    return where


def load(model, path: Optional[str] = None) -> Tuple[Optional[object], Optional[str]]:
    """(setting, problem). The stored setting validated as `model`
    (SetGreeterParams), or (None, None) when there is no file, or (None, why)
    when it cannot be read or is not a valid setting -- which the caller treats
    as off. Never raises."""
    where = setting_path(path)
    try:
        with open(where, encoding="utf-8") as handle:
            raw = json.load(handle)
    except FileNotFoundError:
        return None, None
    except (OSError, ValueError) as exc:
        return None, f"{where} could not be read ({exc}); Greeter mode stays off"
    try:
        return model.model_validate(raw), None
    except Exception as exc:  # noqa: BLE001 -- pydantic's ValidationError, or a model gone wrong
        return None, f"{where} is not a valid Greeter setting ({exc}); Greeter mode stays off"


def safe_clip_id(clip_id: str) -> bool:
    return bool(_SAFE_CLIP_ID.match(clip_id or ""))


def clip_path(clip_id: str, path: Optional[str] = None) -> str:
    """Where the greeting's PCM is kept. Raises ValueError for a clip id that
    could name anything but a plain file in the clips directory."""
    if not safe_clip_id(clip_id):
        raise ValueError(f"clip id {clip_id!r} is not a plain clip id")
    return os.path.join(os.path.dirname(setting_path(path)) or ".", CLIPS_DIR, f"{clip_id}.pcm")


def write_clip(clip_id: str, pcm: bytes, path: Optional[str] = None) -> str:
    where = clip_path(clip_id, path)
    _atomic_write(where, pcm, ".clip.")
    return where


def read_clip(clip_id: str, path: Optional[str] = None) -> Optional[bytes]:
    """The kept PCM, or None when it is not here (or the id is not plain)."""
    try:
        with open(clip_path(clip_id, path), "rb") as handle:
            return handle.read()
    except (OSError, ValueError):
        return None
