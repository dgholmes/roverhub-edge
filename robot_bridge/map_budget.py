"""How much map this edge device can hold (build plan B, schema 0.0.41).

Reported in the registration as EdgeHostInfo.map_budget, so the backend serves
the robot only the cloud tiles that fit and the console can say why a map is
too large for it. map_sync holds its own downloads and grids to the same
figures, so the robot refuses what the cloud should not have sent.

The figures come from rules on the device's RAM, which are STARTING VALUES,
to be measured on rover-jetson and corrected (the localiser README's style):

    max_cloud_points    0.75 M points per GiB of RAM  (Orin Nano 8 GB: ~5.7 M)
    max_grid_cells      3.1 M cells per GiB of RAM    (Orin Nano 8 GB: ~23.6 M)
    max_download_bytes  RAM / 16, within 64 MiB .. 1 GiB, and never more than a
                        quarter of the free disk

Each can be set outright in .env, which wins and marks the budget "env":

    MAP_BUDGET_CLOUD_POINTS, MAP_BUDGET_GRID_CELLS, MAP_MAX_DOWNLOAD_BYTES

Plain dicts, no shared/ import: a device whose shared/ lags the bridge must
still start (host_info.py's rule). An older backend drops the field.
"""
from __future__ import annotations

import logging
import os
import shutil
from typing import Mapping, Optional

logger = logging.getLogger("robot_bridge.map_budget")

GIB = 1024 ** 3
MIB = 1024 ** 2
POINTS_PER_GIB = 750_000
CELLS_PER_GIB = 3_100_000
MIN_DOWNLOAD_BYTES = 64 * MIB
MAX_DOWNLOAD_BYTES = 1 * GIB
# A host that cannot read its RAM (no /proc): today's fixed figures, so it
# behaves exactly as before budgets existed.
FALLBACK = {"max_cloud_points": 2_000_000, "max_grid_cells": 25_000_000,
            "max_download_bytes": 64 * MIB}

ENV_KEYS = {"max_cloud_points": "MAP_BUDGET_CLOUD_POINTS", "max_grid_cells": "MAP_BUDGET_GRID_CELLS",
            "max_download_bytes": "MAP_MAX_DOWNLOAD_BYTES"}


def _env_int(env: Mapping[str, str], key: str) -> Optional[int]:
    raw = (env.get(key) or "").strip().replace("_", "")
    if not raw:
        return None
    try:
        value = int(raw)
    except ValueError:
        logger.warning("%s=%r is not a whole number; ignoring it", key, raw)
        return None
    if value < 0:
        logger.warning("%s=%d is negative; ignoring it", key, value)
        return None
    return value


def ram_total_bytes(proc_root: str = "/proc") -> Optional[int]:
    try:
        with open(os.path.join(proc_root, "meminfo"), encoding="utf-8") as handle:
            for line in handle:
                if line.startswith("MemTotal:"):
                    return int(line.split()[1]) * 1024
    except (OSError, ValueError, IndexError):
        return None
    return None


def disk_free_bytes(path: str) -> Optional[int]:
    try:
        return int(shutil.disk_usage(path).free)
    except OSError:
        return None


def derive(ram_total: Optional[int], disk_free: Optional[int],
           env: Optional[Mapping[str, str]] = None) -> dict:
    """MapBudget as a dict, from RAM and free disk (bytes, None = unreadable)
    and the overrides in `env` (os.environ by default)."""
    env = os.environ if env is None else env
    if ram_total:
        gib = ram_total / GIB
        budget = {"max_cloud_points": int(POINTS_PER_GIB * gib),
                  "max_grid_cells": int(CELLS_PER_GIB * gib),
                  "max_download_bytes": int(min(MAX_DOWNLOAD_BYTES, max(MIN_DOWNLOAD_BYTES, ram_total // 16)))}
    else:
        budget = dict(FALLBACK)
    if disk_free is not None:
        budget["max_download_bytes"] = int(min(budget["max_download_bytes"], max(disk_free // 4, 0)))
    source = "rules"
    for field, key in ENV_KEYS.items():
        value = _env_int(env, key)
        if value is not None:
            budget[field] = value
            source = "env"
    return {"ram_total_mb": None if ram_total is None else int(ram_total // MIB),
            "disk_free_mb": None if disk_free is None else int(disk_free // MIB),
            **budget, "source": source}


def device_budget(proc_root: str = "/proc", disk_path: Optional[str] = None,
                  env: Optional[Mapping[str, str]] = None) -> dict:
    """This device's budget. `disk_path`: where maps are kept (~/maps)."""
    disk = disk_path or os.path.expanduser("~")
    return derive(ram_total_bytes(proc_root), disk_free_bytes(disk), env)
