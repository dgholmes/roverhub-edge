"""The operator's AI detection setting, written for perception (SET_DETECTION,
schema 0.0.31).

Perception is its own unit and may not import the bridge, so the bridge does
not switch it: SET_DETECTION records the console's choice HERE, and
perception/detection_switch.py reads it every 2 s and stops, starts or
restarts itself to match (guide 14 section 8).

    {"enabled": false}
    {"enabled": true, "detectors": ["base.fall"]}

`detectors` is written only when the command named some; left out, perception
runs all of them. Each SET_DETECTION replaces the whole file: a setting is
never merged with the one before it. A survey's hold (detection.pause,
survey_controller.py) is a different file and is never touched here.

The path is ~/.local/state/roverhub/detection.json, or DETECTION_SETTING_FILE
when set (the bridge's .env, and perception's, must agree). Editing the file
by hand still works and is the fallback when the console cannot reach the
robot.

Stdlib only.
"""
from __future__ import annotations

import json
import os
import tempfile
from typing import List, Optional

from site_choice import fsync_directory

SETTING_FILE = "~/.local/state/roverhub/detection.json"
ENV_VAR = "DETECTION_SETTING_FILE"


def setting_path(path: Optional[str] = None) -> str:
    """`path` (BridgeConfig.detection_setting_file), else $DETECTION_SETTING_FILE,
    else SETTING_FILE; ~ expanded."""
    return os.path.expanduser((path or "").strip() or os.environ.get(ENV_VAR, "").strip() or SETTING_FILE)


def content(enabled: bool, detectors: Optional[List[str]]) -> dict:
    """What the file holds for this setting."""
    doc: dict = {"enabled": bool(enabled)}
    if detectors is not None:
        doc["detectors"] = list(detectors)
    return doc


def write(enabled: bool, detectors: Optional[List[str]], path: Optional[str] = None) -> str:
    """Write the setting atomically -- the file is the old setting or the new
    one at every moment, never half of one -- and return where. Raises
    OSError; nothing is left behind but the old file."""
    where = setting_path(path)
    directory = os.path.dirname(where) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".detection.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write((json.dumps(content(enabled, detectors)) + "\n").encode("utf-8"))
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
    return where
