"""What the edge device itself looks like: identity at startup, health per heartbeat.

The console's Fleet > Edge device tab has rows for hostname, OS, bridge version,
up-since, CPU/memory/temperature and disk free. Nothing robot-facing is involved
-- this is the Jetson or Pi describing itself -- so it reads the host directly
and never touches dobot_adapter.

Wire shape: `EdgeHostInfo` (registration `host`) and `EdgeHostMetrics`
(heartbeat `host_metrics`) in shared/schemas/bridge_status.py. This module
deliberately returns plain dicts and imports neither class. A device whose
`shared/` lags the bridge must still start: `connection_manager` puts the dict
straight into the registration JSON, and a pre-0.0.9 `HeartbeatPayload` silently
ignores the unknown `host_metrics` kwarg. Importing the classes here would turn
that lag into an import-time crash loop, as 0.0.7 and 0.0.8 did.

No psutil: it is not a dependency, and everything needed is a few lines of
/proc and /sys on both target boards. Every field degrades to None
independently when unreadable -- a Windows dev box has no /proc, a container may
have no git, and a reading the bridge cannot make must never be reported as 0.

All of it is cheap, non-blocking file reads except `git describe`, which runs
once at startup and is cached.
"""
from __future__ import annotations

import logging
import os
import platform
import shutil
import socket
import subprocess
import threading
from datetime import datetime, timezone
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from clock import utc_now

logger = logging.getLogger("robot_bridge.host_info")

# The roverhub-edge checkout this module runs from: the repo `git describe`
# should describe, and the filesystem whose free space matters to the bridge.
_REPO_DIR = str(Path(__file__).resolve().parent.parent)

# Thermal zones report millidegrees. Anything outside this band is a disabled or
# unpopulated sensor (Jetson zones have been seen reading -40000 or 100000+),
# not a real reading.
_PLAUSIBLE_TEMP_C = (-40.0, 150.0)

# On a Jetson, tj-thermal is the junction temperature -- the max over the SoC
# sensors, and the one the board's own throttling acts on. Preferred outright
# when present.
_JUNCTION_ZONE = "tj-thermal"
_SOC_ZONE_HINTS = ("cpu", "soc", "tj")

GitRunner = Callable[[str], Optional[str]]


def _iso(value: datetime) -> str:
    return value.astimezone(timezone.utc).isoformat().replace("+00:00", "Z")


def _read_text(path: str) -> Optional[str]:
    try:
        with open(path, encoding="utf-8", errors="replace") as handle:
            return handle.read()
    # TypeError: on the Jetson Orin Nano the cv*-thermal zones refuse reads,
    # and Python's text layer reports that as "can't concat NoneType to
    # bytes" rather than OSError (measured 2026-10-15). Any unreadable file is
    # simply not reported.
    except (OSError, TypeError, ValueError):
        return None


def _git_describe(repo_dir: str) -> Optional[str]:
    try:
        completed = subprocess.run(
            ["git", "-C", repo_dir, "describe", "--always", "--dirty", "--tags"],
            capture_output=True, text=True, timeout=3,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        # The usual cause on a device is git's safe.directory check when the
        # service user differs from the checkout's owner. Not fatal.
        return None
    return completed.stdout.strip() or None


class HostInfoCollector:
    """Reads host facts. Roots are injectable so tests can point at a fake
    /proc and /sys, which is also what makes this testable on Windows."""

    def __init__(
        self,
        proc_root: str = "/proc",
        sys_root: str = "/sys",
        etc_root: str = "/etc",
        repo_dir: str = _REPO_DIR,
        git_runner: GitRunner = _git_describe,
        clock: Callable[[], datetime] = lambda: utc_now(),
        bridge_version_override: Optional[str] = None,
    ):
        self._proc = proc_root
        self._sys = sys_root
        self._etc = etc_root
        self._repo_dir = repo_dir
        self._git_runner = git_runner
        self._started_at = clock()
        # BRIDGE_VERSION wins over git: a host deployed from an archive rather
        # than a clone has no .git to describe.
        self._version_override = (
            bridge_version_override if bridge_version_override is not None
            else os.environ.get("BRIDGE_VERSION") or None
        )
        self._static: Optional[Dict[str, Optional[str]]] = None
        self._lock = threading.Lock()
        self._prev_cpu: Optional[Tuple[int, int]] = None

    # -- static -----------------------------------------------------------

    def static_info(self) -> Dict[str, Optional[str]]:
        """EdgeHostInfo as a dict. Computed once and cached: registration is
        re-published on every heartbeat tick, and none of this changes while
        the process lives."""
        if self._static is None:
            self._static = {
                "hostname": self._safe(socket.gethostname),
                "os": self._os_name(),
                "kernel": self._safe(platform.release),
                "arch": self._safe(platform.machine),
                "device_model": self._device_model(),
                "bridge_version": self._version_override or self._safe(
                    lambda: self._git_runner(self._repo_dir)
                ),
                "booted_at": self._booted_at(),
                "bridge_started_at": _iso(self._started_at),
                # 0.0.41: how much map this device holds (map_budget.py). Taken
                # once, like the rest; free disk is as it was at start-up.
                "map_budget": self._map_budget(),
            }
        return dict(self._static)

    def _map_budget(self) -> Optional[dict]:
        try:
            from map_budget import derive, disk_free_bytes, ram_total_bytes

            return derive(ram_total_bytes(self._proc), disk_free_bytes(self._repo_dir))
        except Exception:  # noqa: BLE001 -- a budget it cannot work out is "not reported"
            logger.exception("could not work out this device's map budget")
            return None

    @staticmethod
    def _safe(fn) -> Optional[str]:
        try:
            value = fn()
        except Exception:
            return None
        return value or None

    def _os_name(self) -> Optional[str]:
        text = _read_text(os.path.join(self._etc, "os-release"))
        if text:
            for line in text.splitlines():
                if line.startswith("PRETTY_NAME="):
                    value = line.split("=", 1)[1].strip().strip('"').strip("'")
                    if value:
                        return value
        return self._safe(platform.platform)

    def _device_model(self) -> Optional[str]:
        # The device-tree string is NUL-terminated.
        text = _read_text(os.path.join(self._proc, "device-tree", "model"))
        if text is None:
            return None
        return text.replace("\x00", "").strip() or None

    def _booted_at(self) -> Optional[str]:
        text = _read_text(os.path.join(self._proc, "stat"))
        if not text:
            return None
        for line in text.splitlines():
            if line.startswith("btime "):
                try:
                    return _iso(datetime.fromtimestamp(int(line.split()[1]), tz=timezone.utc))
                except (ValueError, IndexError, OverflowError, OSError):
                    return None
        return None

    # -- per heartbeat ------------------------------------------------------

    def sample_metrics(self) -> Dict[str, Optional[float]]:
        """EdgeHostMetrics as a dict. Each field independently None when
        unreadable."""
        memory_percent, memory_total = self._memory()
        disk_free, disk_total = self._disk()
        return {
            "cpu_percent": self._cpu_percent(),
            "memory_percent": memory_percent,
            "memory_total_bytes": memory_total,
            "soc_temp_c": self._soc_temp_c(),
            "disk_free_bytes": disk_free,
            "disk_total_bytes": disk_total,
        }

    def _cpu_times(self) -> Optional[Tuple[int, int]]:
        """(busy, total) jiffies from the aggregate `cpu` line of /proc/stat."""
        text = _read_text(os.path.join(self._proc, "stat"))
        if not text:
            return None
        first = text.splitlines()[0].split()
        if not first or first[0] != "cpu":
            return None
        try:
            # user nice system idle iowait irq softirq steal. guest/guest_nice
            # are already counted inside user/nice, so summing them double-counts.
            fields = [int(v) for v in first[1:9]]
        except ValueError:
            return None
        if len(fields) < 4:
            return None
        total = sum(fields)
        idle = fields[3] + (fields[4] if len(fields) > 4 else 0)
        return total - idle, total

    def _cpu_percent(self) -> Optional[float]:
        current = self._cpu_times()
        with self._lock:
            previous, self._prev_cpu = self._prev_cpu, current
        if current is None or previous is None:
            return None  # first sample has nothing to difference against
        busy = current[0] - previous[0]
        total = current[1] - previous[1]
        if total <= 0:
            return None
        return round(max(0.0, min(100.0, 100.0 * busy / total)), 1)

    def _memory(self) -> Tuple[Optional[float], Optional[int]]:
        text = _read_text(os.path.join(self._proc, "meminfo"))
        if not text:
            return None, None
        values: Dict[str, int] = {}
        for line in text.splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0] in ("MemTotal:", "MemAvailable:"):
                try:
                    values[parts[0]] = int(parts[1]) * 1024  # reported in kB
                except ValueError:
                    pass
        total = values.get("MemTotal:")
        available = values.get("MemAvailable:")
        if not total:
            return None, None
        if available is None:
            return None, total
        return round(100.0 * (total - available) / total, 1), total

    def _soc_temp_c(self) -> Optional[float]:
        base = os.path.join(self._sys, "class", "thermal")
        try:
            names = sorted(n for n in os.listdir(base) if n.startswith("thermal_zone"))
        except OSError:
            return None
        zones: List[Tuple[str, float]] = []
        for name in names:
            raw = _read_text(os.path.join(base, name, "temp"))
            if raw is None:
                continue  # some Jetson zones refuse reads (EINVAL) when idle
            try:
                celsius = int(raw.strip()) / 1000.0
            except ValueError:
                continue
            if not (_PLAUSIBLE_TEMP_C[0] <= celsius <= _PLAUSIBLE_TEMP_C[1]):
                continue
            zone_type = (_read_text(os.path.join(base, name, "type")) or "").strip().lower()
            zones.append((zone_type, celsius))
        if not zones:
            return None
        for zone_type, celsius in zones:
            if zone_type == _JUNCTION_ZONE:
                return round(celsius, 1)
        soc = [c for t, c in zones if any(h in t for h in _SOC_ZONE_HINTS)]
        return round(max(soc or [c for _, c in zones]), 1)

    def _disk(self) -> Tuple[Optional[int], Optional[int]]:
        try:
            usage = shutil.disk_usage(self._repo_dir)
        except OSError:
            return None, None
        return int(usage.free), int(usage.total)
