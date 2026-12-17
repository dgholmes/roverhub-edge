"""What fills this device's disk, for the console's Storage view (schema 0.0.62).

The registration's `storage` (BridgeRegistration.storage, DeviceStorage) says:

  * the disk's size and free space (the survey folder's filesystem);
  * EVERY survey under SURVEY_ROOT -- not only the newest 20 the registration
    lists -- split into what the server holds a verified copy of (safe to
    delete now) and what it does not, by recordings.copy_info, which is
    retention's own rule;
  * the device's other large folders (STORAGE_FOLDERS), each with a kind the
    console colours by: old_tests and logs can go, system stays;
  * how fast a survey fills the disk (RecordingRates), from the recordings
    still here, falling back to what COEX measured on rover-jetson;
  * the survey controller's two limits: a survey is refused below
    SURVEY_MIN_FREE_GB, and a running one stops and saves itself below its
    reserve (survey_controller.disk_reserve_gb).

The folders are walked as the bridge's own user, never with sudo, and only
every FOLDER_SCAN_EVERY_S (/usr holds hundreds of thousands of files): a folder
it cannot read all of is reported `partial` (its size a lower bound). Nothing
here deletes anything: only the survey folder is the bridge's to delete in
(recordings.py), and the rest is shown so an operator knows what to free over
SSH. Sizes are rounded to ROUND_BYTES, so a growing log does not re-send the
retained registration every scan.

One exception, by the operator's decision (2026-12-17): a folder of kind
old_tests under the bridge user's home (~/bags by default) is `deletable`. Its
largest top-level entries are listed, and DELETE_STORAGE_ENTRY removes one of
them (`delete_entry`): a plain name at the top of that folder only, never a
link, never one changed in the last ENTRY_BUSY_S (a recorder may still be
writing it), never one holding the survey folder. Nothing in those folders is
ever copied to the server, so a delete is final; the console says so and asks
for the name first.

Blocking (it walks the disk): call `report` off the event loop.
"""
from __future__ import annotations

import logging
import os
import shutil
import stat as _stat
import statistics
import time
from pathlib import Path
from typing import Callable, Iterable, List, Optional, Tuple

logger = logging.getLogger("robot_bridge.device_storage")

# What COEX measured on rover-jetson (2026-12-16, a 16-minute survey): the
# fallback when no recording on the device can say.
FALLBACK_LIDAR_GB_PER_MIN = 0.26
FALLBACK_CAMERA_GB_PER_MIN = 0.88
# A recording shorter than this says little about a rate.
MIN_RATE_DURATION_S = 60.0
# Sizes are rounded to this many bytes (100 MB).
ROUND_BYTES = 100_000_000
# How often the other folders are walked again.
FOLDER_SCAN_EVERY_S = 1800.0
# shared/schemas/bridge_status.MAX_STORAGE_FOLDERS, not imported: a device
# whose shared/ lags must still start.
MAX_STORAGE_FOLDERS = 12
FOLDER_KINDS = ("old_tests", "logs", "system", "other")
# shared/schemas/bridge_status.MAX_STORAGE_ENTRIES.
MAX_STORAGE_ENTRIES = 50
# An entry changed this recently is refused: it may still be being written.
ENTRY_BUSY_S = 600.0
# The only kind whose entries the console may delete, and only under home.
DELETABLE_KINDS = ("old_tests",)


class StorageRejected(Exception):
    """A refused DELETE_STORAGE_ENTRY; str() is "REJECTED_...: why"."""

# (key, kind, path) -- `~` is the bridge user's home. A missing folder is left out.
DEFAULT_FOLDERS: Tuple[Tuple[str, str, str], ...] = (
    ("bags", "old_tests", "~/bags"),
    ("ros_logs", "logs", "~/.ros/log"),
    ("var_log", "logs", "/var/log"),
    ("system", "system", "/usr"),
)


def parse_folders(text: Optional[str]) -> List[Tuple[str, str, str]]:
    """STORAGE_FOLDERS: `key:kind:path` entries, comma-separated; empty or unset
    means DEFAULT_FOLDERS. A malformed entry is skipped with a warning."""
    if not text or not text.strip():
        return list(DEFAULT_FOLDERS)
    out: List[Tuple[str, str, str]] = []
    for entry in text.split(","):
        parts = entry.strip().split(":", 2)
        if len(parts) != 3 or parts[1] not in FOLDER_KINDS or not parts[0] or not parts[2]:
            logger.warning("STORAGE_FOLDERS: %r is not key:kind:path with kind one of %s; skipped",
                           entry, "/".join(FOLDER_KINDS))
            continue
        out.append((parts[0][:40], parts[1], parts[2]))
    return out[:MAX_STORAGE_FOLDERS]


def _round(n: int) -> int:
    return int(round(n / ROUND_BYTES)) * ROUND_BYTES


def walk_size(path: Path) -> Tuple[int, bool]:
    """(bytes, partial) of everything under `path`, not following links and
    staying on its filesystem; partial when a directory could not be read."""
    partial = False

    def failed(_exc: OSError) -> None:
        nonlocal partial
        partial = True

    try:
        dev = path.stat().st_dev
    except OSError:
        return 0, True
    total = 0
    for base, dirs, files in os.walk(path, onerror=failed):
        kept = []
        for d in dirs:
            try:
                if os.lstat(os.path.join(base, d)).st_dev == dev:
                    kept.append(d)
            except OSError:
                partial = True
        dirs[:] = kept
        for name in files:
            try:
                st = os.lstat(os.path.join(base, name))
            except OSError:
                partial = True
                continue
            total += st.st_size
    return total, partial


def _newest_mtime(path: Path) -> float:
    """The newest mtime of `path` and anything under it, not following links."""
    newest = os.lstat(path).st_mtime
    if path.is_dir() and not path.is_symlink():
        for base, dirs, files in os.walk(path):
            for name in dirs + files:
                try:
                    newest = max(newest, os.lstat(os.path.join(base, name)).st_mtime)
                except OSError:
                    pass
    return newest


def _entry_size(path: Path, walk: Callable[[Path], Tuple[int, bool]]) -> int:
    if path.is_dir() and not path.is_symlink():
        return walk(path)[0]
    return os.lstat(path).st_size


def plain_entry_name(name: str) -> bool:
    """A name that can only be an entry at the top of its folder."""
    return (bool(name) and name not in (".", "..") and not name.startswith(".")
            and "/" not in name and "\\" not in name and "\0" not in name)


def _iso_minute(ts: float) -> str:
    from datetime import datetime, timezone

    return datetime.fromtimestamp(ts, tz=timezone.utc).replace(second=0, microsecond=0).isoformat()


def rates(recs: Iterable[dict]) -> dict:
    """RecordingRates from recordings (KeptRecording dicts): the median of
    lidar_bytes / duration over those with a bag, and of camera_bytes /
    duration over those that recorded cameras, in GB a minute; each falls back
    to the COEX figure when no recording can say."""
    lidar: List[float] = []
    camera: List[float] = []
    for r in recs:
        duration = r.get("duration_s")
        if not isinstance(duration, (int, float)) or duration < MIN_RATE_DURATION_S:
            continue
        minutes = duration / 60.0
        if r.get("has_bag") and isinstance(r.get("lidar_bytes"), int) and r["lidar_bytes"] > 0:
            lidar.append(r["lidar_bytes"] / 1e9 / minutes)
        if (r.get("cameras") not in (None, "off") and isinstance(r.get("camera_bytes"), int)
                and r["camera_bytes"] > 0):
            camera.append(r["camera_bytes"] / 1e9 / minutes)
    return {
        "lidar_gb_per_min": round(statistics.median(lidar), 3) if lidar else FALLBACK_LIDAR_GB_PER_MIN,
        "camera_gb_per_min": round(statistics.median(camera), 3) if camera else FALLBACK_CAMERA_GB_PER_MIN,
        "samples": max(len(lidar), len(camera)),
    }


class StorageReporter:
    """Builds DeviceStorage as a dict. `scan_all(root)` lists every survey as
    KeptRecording dicts (recordings.scan with no limit); the folders are walked
    at most every `folder_every_s`."""

    def __init__(self, root: Path, folders: List[Tuple[str, str, str]],
                 min_free_gb: Optional[float], reserve_gb: Optional[float],
                 scan_all: Callable[[Path], List[dict]],
                 folder_every_s: float = FOLDER_SCAN_EVERY_S,
                 clock: Callable[[], float] = time.monotonic,
                 disk_usage: Callable[[Path], Tuple[int, int, int]] = shutil.disk_usage,
                 walk: Callable[[Path], Tuple[int, bool]] = walk_size,
                 home: Optional[Path] = None,
                 wall_clock: Callable[[], float] = time.time) -> None:
        self._root = Path(root)
        self._folders = folders
        self._min_free_gb = min_free_gb
        self._reserve_gb = reserve_gb
        self._scan_all = scan_all
        self._folder_every_s = folder_every_s
        self._clock = clock
        self._disk_usage = disk_usage
        self._walk = walk
        self._home = home
        self._wall_clock = wall_clock
        self._folder_cache: Optional[List[dict]] = None
        self._folder_at = 0.0

    def refresh_folders(self) -> None:
        """Walk the folders again at the next report (after a delete)."""
        self._folder_cache = None

    def _home_real(self) -> Optional[Path]:
        try:
            return (self._home or Path.home()).resolve()
        except (OSError, RuntimeError):
            return None

    def _deletable_path(self, kind: str, real: Path) -> bool:
        """Old tests under the bridge user's home, not holding the survey folder."""
        home = self._home_real()
        if kind not in DELETABLE_KINDS or home is None or home not in real.parents:
            return False
        root = self._root.resolve() if self._root.exists() else self._root
        return not (real == root or real in root.parents or root in real.parents)

    def _entries(self, real: Path) -> List[dict]:
        out: List[dict] = []
        try:
            children = list(os.scandir(real))
        except OSError:
            return out
        for child in children:
            if not plain_entry_name(child.name) or child.is_symlink():
                continue
            p = Path(child.path)
            try:
                out.append({"name": child.name[:255], "bytes": int(_entry_size(p, self._walk)),
                            "is_dir": child.is_dir(follow_symlinks=False),
                            "modified_at": _iso_minute(_newest_mtime(p))})
            except OSError:
                continue
        out.sort(key=lambda e: (-e["bytes"], e["name"]))
        return out[:MAX_STORAGE_ENTRIES]

    def delete_entry(self, folder_key: str, name: str) -> int:
        """DELETE_STORAGE_ENTRY: remove `name` at the top of the deletable
        folder `folder_key`. Returns the bytes freed. Blocking: a worker thread."""
        if not plain_entry_name(name):
            raise StorageRejected(f"REJECTED_INVALID_PARAMS: {name!r} is not a plain entry name")
        found = next(((kind, raw) for key, kind, raw in self._folders if key == folder_key), None)
        if found is None:
            raise StorageRejected(f"REJECTED_STORAGE_UNKNOWN: no folder {folder_key!r} on this device")
        kind, raw = found
        try:
            real = Path(os.path.expanduser(raw)).resolve()
        except OSError as exc:
            raise StorageRejected(f"REJECTED_STORAGE_UNKNOWN: {raw} cannot be read ({exc})") from exc
        if not real.is_dir() or not self._deletable_path(kind, real):
            raise StorageRejected(f"REJECTED_STORAGE_UNKNOWN: {raw} is not a folder the console may delete in")
        target = real / name
        try:
            st = os.lstat(target)
        except FileNotFoundError:
            raise StorageRejected(f"REJECTED_STORAGE_UNKNOWN: {name!r} is no longer in {raw}") from None
        except OSError as exc:
            raise StorageRejected(f"REJECTED_STORAGE_DELETE_FAILED: {name!r} cannot be read ({exc})") from exc
        if _stat.S_ISLNK(st.st_mode):
            raise StorageRejected(f"REJECTED_INVALID_PARAMS: {name!r} is a link; remove it over SSH")
        if target.parent != real:
            raise StorageRejected(f"REJECTED_INVALID_PARAMS: {name!r} is not at the top of {raw}")
        age = self._wall_clock() - _newest_mtime(target)
        if age < ENTRY_BUSY_S:
            raise StorageRejected(f"REJECTED_STORAGE_ENTRY_BUSY: {name!r} changed {int(max(0, age))} s ago; "
                                  "it may still be being written -- try again in 10 minutes")
        freed = _entry_size(target, self._walk)
        try:
            if _stat.S_ISDIR(st.st_mode):
                shutil.rmtree(target)
            else:
                os.unlink(target)
        except OSError as exc:
            raise StorageRejected(f"REJECTED_STORAGE_DELETE_FAILED: {name!r} could not all be deleted "
                                  f"({exc}); what remains is listed") from exc
        finally:
            self.refresh_folders()
        logger.warning("storage: deleted %s (%d bytes) from %s", name, freed, raw)
        return int(freed)

    def _disk_root(self) -> Path:
        p = self._root
        while not p.exists() and p.parent != p:
            p = p.parent
        return p

    def _folders_now(self) -> List[dict]:
        """The folders as measured (raw sizes, cached), each with `holds_surveys`
        when the survey folder is inside it."""
        now = self._clock()
        if self._folder_cache is not None and now - self._folder_at < self._folder_every_s:
            return self._folder_cache
        out: List[dict] = []
        root = self._root.resolve() if self._root.exists() else self._root
        for key, kind, raw in self._folders:
            path = Path(os.path.expanduser(raw))
            if not path.is_dir():
                continue
            try:
                real = path.resolve()
            except OSError:
                continue
            if real == root or root in real.parents:
                continue  # inside the survey folder: the surveys are counted on their own
            size, partial = self._walk(real)
            deletable = self._deletable_path(kind, real)
            out.append({"key": key, "path": str(path)[:200], "bytes": size, "kind": kind, "partial": partial,
                        "holds_surveys": real in root.parents, "deletable": deletable,
                        "entries": self._entries(real) if deletable else []})
        self._folder_cache = out
        self._folder_at = now
        return out

    def report(self) -> Optional[dict]:
        try:
            total, _used, free = self._disk_usage(self._disk_root())
        except OSError:
            logger.warning("storage: the disk under %s could not be measured", self._root)
            return None
        recs = self._scan_all(self._root) if self._root.is_dir() else []
        copied = not_copied = everything = 0
        for r in recs:
            everything += int(r.get("bytes") or 0)
            # What deleting the recording frees (the results stay).
            held = int(r.get("camera_bytes") or 0) + int(r.get("lidar_bytes") or 0)
            if r.get("copy_state") == "verified":
                copied += held
            else:
                not_copied += held
        try:
            measured = self._folders_now()
        except Exception:  # noqa: BLE001 -- the folders never cost the report
            logger.exception("storage: measuring the folders failed")
            measured = []
        folders = [{"key": f["key"], "path": f["path"], "kind": f["kind"], "partial": f["partial"],
                    "deletable": f.get("deletable", False),
                    # Rounded like the folders, so a bag being written does not re-send the registration.
                    "entries": [{**e, "bytes": _round(e["bytes"])} for e in f.get("entries", [])],
                    # A folder holding the survey folder (a home directory) does not count the surveys twice.
                    "bytes": _round(max(0, f["bytes"] - everything) if f["holds_surveys"] else f["bytes"])}
                   for f in measured]
        return {
            "measured_at": _hour_stamp(),
            "total_bytes": int(total),
            "free_bytes": _round(int(free)),
            "surveys_count": len(recs),
            "surveys_bytes": _round(everything),
            "surveys_copied_bytes": _round(copied),
            "surveys_not_copied_bytes": _round(not_copied),
            "folders": folders[:MAX_STORAGE_FOLDERS],
            "rates": rates(recs),
            "min_free_gb": self._min_free_gb,
            "reserve_gb": self._reserve_gb,
        }


def _hour_stamp() -> str:
    """When the folders were measured, to the hour: a stamp that changed every
    scan would re-send the retained registration every 30 s."""
    from clock import utc_now  # the bridge's one clock (clock.py)

    return utc_now().replace(minute=0, second=0, microsecond=0).isoformat()


__all__ = ["DEFAULT_FOLDERS", "ENTRY_BUSY_S", "MAX_STORAGE_ENTRIES", "StorageRejected", "plain_entry_name", "FALLBACK_CAMERA_GB_PER_MIN", "FALLBACK_LIDAR_GB_PER_MIN", "FOLDER_SCAN_EVERY_S",
           "ROUND_BYTES", "StorageReporter", "parse_folders", "rates", "walk_size"]
