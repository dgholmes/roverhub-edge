"""Incidents on disk until the broker has them, so a restart while offline
loses nothing.

paho keeps QoS 1 messages in memory while the broker is away and re-sends them
on reconnect, but a process that restarts in the meantime takes that queue
with it. So each incident is written here BEFORE it is published (alerts.py)
and removed only when the broker acknowledges it (publisher.py, on_publish).
What is still here at start-up, or after a reconnect, is published again,
oldest first, exactly as it was spooled -- same incident_id, same opened_at.

One entry is `<seq>-<incident_id>.json` (the Incident) plus, when there was
evidence, `<seq>-<incident_id>.jpg` (the blurred evidence image: this module
never sees a raw frame). `seq` is the spool time in nanoseconds, so a name
sort is oldest first. Every file is written to `.tmp` and renamed, and the
image goes first, so an entry exists only once its JSON has landed whole.

Bounded, newest wins: past `max_entries` or `max_bytes` the oldest entries are
deleted (the newest is always kept, even alone over the byte limit). An entry
that cannot be read is moved to `corrupt/` and skipped, never raised.
"""
from __future__ import annotations

import logging
import os
import re
import shutil
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

from pydantic import ValidationError

from shared.schemas.detection import Incident

log = logging.getLogger(__name__)

_SAFE_ID = re.compile(r"^[A-Za-z0-9._-]+$")
_NAME = re.compile(r"^(\d{20})-([A-Za-z0-9._-]+)\.json$")
CORRUPT_DIR = "corrupt"


@dataclass(frozen=True)
class SpoolEntry:
    stem: str            # "<seq>-<incident_id>"
    incident: Incident

    @property
    def incident_id(self) -> str:
        return self.incident.incident_id


class IncidentSpool:
    def __init__(self, directory: str, max_entries: int = 200, max_bytes: float = 100 * 1024 * 1024) -> None:
        self.dir = Path(directory)
        self.max_entries = max(1, int(max_entries))
        self.max_bytes = max_bytes
        self._lock = threading.Lock()
        self._last_seq = 0
        os.makedirs(self.dir, exist_ok=True)

    # --- writing ---------------------------------------------------------

    def put(self, incident: Incident, jpeg: Optional[bytes]) -> None:
        if not _SAFE_ID.match(incident.incident_id):
            raise ValueError(f"unsafe incident id for a path: {incident.incident_id!r}")
        with self._lock:
            seq = max(time.time_ns(), self._last_seq + 1)
            self._last_seq = seq
            stem = f"{seq:020d}-{incident.incident_id}"
            if jpeg:
                self._write(self.dir / f"{stem}.jpg", jpeg)
            self._write(self.dir / f"{stem}.json", incident.model_dump_json().encode("utf-8"))
            self._enforce_bounds()

    @staticmethod
    def _write(path: Path, data: bytes) -> None:
        tmp = path.with_name(path.name + ".tmp")
        try:
            with open(tmp, "wb") as fh:
                fh.write(data)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp, path)
        except BaseException:
            tmp.unlink(missing_ok=True)
            raise

    def remove(self, incident_id: str) -> None:
        with self._lock:
            for path in self.dir.glob(f"*-{incident_id}.*"):
                m = _NAME.match(path.with_suffix(".json").name)
                if m and m.group(2) == incident_id:
                    path.unlink(missing_ok=True)

    # --- reading ---------------------------------------------------------

    def pending(self) -> List[SpoolEntry]:
        """Every readable entry, oldest first. Corrupt ones are set aside."""
        with self._lock:
            return self._scan()

    def image(self, entry: SpoolEntry) -> Optional[bytes]:
        try:
            return (self.dir / f"{entry.stem}.jpg").read_bytes()
        except OSError:
            return None

    # --- internals (lock held) --------------------------------------------

    def _scan(self) -> List[SpoolEntry]:
        entries: List[SpoolEntry] = []
        stems = set()
        for path in sorted(self.dir.iterdir()):
            if not path.is_file():
                continue
            if path.name.endswith(".tmp"):
                # A write that never got renamed: the process died mid-write.
                path.unlink(missing_ok=True)
                continue
            if path.suffix != ".json":
                continue
            m = _NAME.match(path.name)
            try:
                if m is None:
                    raise ValueError("not a spool entry name")
                incident = Incident.model_validate_json(path.read_bytes())
                if incident.incident_id != m.group(2):
                    raise ValueError("incident_id does not match the file name")
            except (OSError, ValueError, ValidationError) as exc:
                self._set_aside(path, exc)
                continue
            entries.append(SpoolEntry(stem=path.stem, incident=incident))
            stems.add(path.stem)
        # An image whose JSON never landed belongs to no entry.
        for path in self.dir.glob("*.jpg"):
            if path.stem not in stems:
                path.unlink(missing_ok=True)
        return entries

    def _set_aside(self, path: Path, why: Exception) -> None:
        aside = self.dir / CORRUPT_DIR
        log.warning("spool entry %s is unreadable (%s); moved to %s", path.name, why, aside)
        try:
            os.makedirs(aside, exist_ok=True)
            for f in (path, path.with_suffix(".jpg")):
                if f.exists():
                    shutil.move(str(f), str(aside / f.name))
        except OSError:
            log.exception("could not move %s aside; deleting it", path.name)
            path.unlink(missing_ok=True)

    def _size(self, entry: SpoolEntry) -> int:
        total = 0
        for suffix in (".json", ".jpg"):
            try:
                total += (self.dir / f"{entry.stem}{suffix}").stat().st_size
            except OSError:
                pass
        return total

    def _enforce_bounds(self) -> None:
        entries = self._scan()
        sizes = [self._size(e) for e in entries]
        total = sum(sizes)
        dropped = 0
        while len(entries) - dropped > 1 and (
                len(entries) - dropped > self.max_entries
                or (self.max_bytes > 0 and total > self.max_bytes)):
            oldest = entries[dropped]
            for suffix in (".json", ".jpg"):
                (self.dir / f"{oldest.stem}{suffix}").unlink(missing_ok=True)
            total -= sizes[dropped]
            dropped += 1
            log.warning("incident spool full: dropped the oldest unsent incident %s", oldest.incident_id)
