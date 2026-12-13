"""This bridge's own staircases (spec 2026-12-10 section 8.1: `staircases.json`
next to the map's zones, written when the map is sent to the robot). A Stairs
step naming a `staircaseId` is walked from this file, never from the step.

Read-only, and duck-typed against shared/schemas' `Staircase` (0.0.45): the
file holds either a list of staircases or {"staircases": [...]}, each one
{staircase_id, label, lower_floor, upper_floor, path: [{kind, start_xyz,
end_xyz, ...}], entry_pose: {x_m, y_m, yaw_rad}, exit_pose: {...}}. When the
installed shared/ has `Staircase`, each entry is validated with it; otherwise
it is read as plain attributes, so a device whose shared/ predates 0.0.45
still imports this. Re-read when the file changes (the map was sent again).
"""
from __future__ import annotations

import json
import logging
import os
from types import SimpleNamespace
from typing import Any, Dict, Optional, Tuple

logger = logging.getLogger("robot_bridge.staircases")

FILE_NAME = "staircases.json"


def _ns(value: Any) -> Any:
    if isinstance(value, dict):
        return SimpleNamespace(**{k: _ns(v) for k, v in value.items()})
    if isinstance(value, list):
        return [_ns(v) for v in value]
    return value


def _parse(entry: dict) -> Any:
    try:
        from shared.schemas import maps as _maps  # noqa: PLC0415 -- optional, 0.0.45
        model = getattr(_maps, "Staircase", None)
    except Exception:  # noqa: BLE001
        model = None
    if model is not None:
        return model.model_validate(entry)
    staircase = _ns(entry)
    if not getattr(staircase, "staircase_id", None) or not getattr(staircase, "path", None):
        raise ValueError("a staircase needs staircase_id and path")
    return staircase


class StaircaseFile:
    def __init__(self, path: str) -> None:
        self.path = path
        self._stamp: Optional[Tuple[float, int]] = None
        self._by_id: Dict[str, Any] = {}

    def _load(self) -> None:
        try:
            st = os.stat(self.path)
        except OSError:
            self._stamp, self._by_id = None, {}
            return
        stamp = (st.st_mtime, st.st_size)
        if stamp == self._stamp:
            return
        self._stamp = stamp
        self._by_id = {}
        try:
            with open(self.path, encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError) as exc:
            logger.error("staircases: %s cannot be read (%s); no Stairs step can use it", self.path, exc)
            return
        entries = data.get("staircases", []) if isinstance(data, dict) else data
        for entry in entries if isinstance(entries, list) else []:
            try:
                staircase = _parse(entry)
            except Exception as exc:  # noqa: BLE001 -- one bad staircase never hides the rest
                logger.error("staircases: an entry in %s is not a staircase (%s); skipped", self.path, exc)
                continue
            self._by_id[staircase.staircase_id] = staircase

    def lookup(self, staircase_id: str) -> Optional[Any]:
        self._load()
        return self._by_id.get(staircase_id)


def parse_staircases(entries: Any) -> Dict[str, Any]:
    """START_MISSION's `staircases` (the SiteMap.staircases entries the route
    uses, sent by the backend with the run) by id. Raises ValueError on a
    malformed list or entry: a run is not started on a staircase it cannot read."""
    if entries is None:
        return {}
    if not isinstance(entries, list):
        raise ValueError("staircases is not a list")
    by_id: Dict[str, Any] = {}
    for i, entry in enumerate(entries):
        if not isinstance(entry, dict):
            raise ValueError(f"staircases[{i}] is not an object")
        try:
            staircase = _parse(entry)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"staircases[{i}] is not a staircase: {exc}") from None
        by_id[staircase.staircase_id] = staircase
    return by_id


def staircase_file_for(zones_file: Optional[str]) -> Optional[StaircaseFile]:
    """The staircases file beside the map's zones file, or None without one."""
    if not zones_file:
        return None
    return StaircaseFile(os.path.join(os.path.dirname(os.path.abspath(zones_file)), FILE_NAME))


__all__ = ["FILE_NAME", "StaircaseFile", "parse_staircases", "staircase_file_for"]
