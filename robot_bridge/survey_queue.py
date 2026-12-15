"""The survey processing queue: what waits to be processed, and whether the
bridge starts it on its own.

A survey recording is only a bag on the robot's disk until the map pipeline has
turned it into a map. This module remembers, per recording, where it stands in
that line, so the answer survives a bridge restart and the console can say
"queued, 2nd" instead of guessing (spec sections 6.1 and 6.4).

Two small stores live here:

- ``QueueStore`` keeps one file per recording,
  ``<survey_root>/<survey_id>/pipeline/queue.json``, next to the pipeline's own
  output. One file per recording (not one queue file) means a half-written
  update can only ever damage the recording it was about, and deleting a
  recording deletes its queue entry with it.
- ``QueueSetting`` keeps the one switch for the whole bridge: does it process
  queued recordings by itself ("auto")? It lives in the bridge's state
  directory, ``survey-queue.json``, with the reason when auto was paused, so
  the console can show why nothing is starting.

State values are the ones in ``shared.schemas.survey.QueueState``
(``queued | processing | processed | failed | none``); the store keeps them as
plain strings so an older shared/ never stops the bridge from starting.

Every write goes to a temporary file in the same directory and is moved into
place with ``os.replace``, so a power cut leaves the old file or the new one,
never half of each. A file that cannot be read (power cut before this
approach, a hand edit) reads as "no entry": the recording is then treated as
not queued rather than the bridge crashing on it.

The runner that actually starts processing is a separate class added to this
module later; it uses only the store and the setting below.
"""

from __future__ import annotations

import json
import logging
import os
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from clock import utc_now

logger = logging.getLogger(__name__)

# Relative to a recording's directory.
QUEUE_FILE = "pipeline/queue.json"

# A restart that finds processing half done counts as one interruption. The
# second one means the recording itself is probably what takes the bridge down
# (out of memory, say), so it is failed instead of tried a third time.
MAX_INTERRUPTIONS = 2
INTERRUPTED_TWICE = "processing was interrupted twice by a restart"


# A survey id names its folder: the same rule as survey_controller's
# plain_survey_id, repeated here so this module stands alone.
_SURVEY_ID_RE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")


def _check_id(survey_id: str) -> None:
    if not (_SURVEY_ID_RE.fullmatch(survey_id) and ".." not in survey_id):
        raise ValueError(f"not a plain survey id: {survey_id!r}")


def _atomic_write(path: Path, text: str) -> None:
    """The temp file is flushed to disk before it replaces the old one, so a
    power cut leaves the old file or the new one, never an empty new one."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


@dataclass
class QueueEntry:
    survey_id: str
    state: str
    queued_at: Optional[str]
    front: bool = False
    interrupted: int = 0
    map_id: Optional[str] = None
    error: Optional[str] = None
    params: Dict[str, Any] = field(default_factory=dict)


class QueueStore:
    """Per-recording queue files under the survey root."""

    def __init__(self, root: Path, clock: Callable[[], Any] = utc_now) -> None:
        self._root = Path(root)
        self._clock = clock

    def _path(self, survey_id: str) -> Path:
        return self._root / survey_id / QUEUE_FILE

    def _now(self) -> str:
        return self._clock().isoformat()

    def read(self, survey_id: str) -> Optional[QueueEntry]:
        try:
            raw = json.loads(self._path(survey_id).read_text(encoding="utf-8"))
            known = {k: raw[k] for k in QueueEntry.__dataclass_fields__ if k in raw}
            known["survey_id"] = survey_id
            return QueueEntry(**known)
        except (OSError, ValueError, TypeError, KeyError):
            return None

    def write(self, entry: QueueEntry) -> None:
        _check_id(entry.survey_id)
        _atomic_write(self._path(entry.survey_id), json.dumps(asdict(entry)))

    def enqueue(self, survey_id: str, params: dict) -> QueueEntry:
        """Put a recording in line. One already in line keeps its place."""
        _check_id(survey_id)
        entry = self.read(survey_id)
        if entry is None:
            entry = QueueEntry(survey_id, "queued", self._now(), params=dict(params))
        else:
            if entry.state in ("failed", "processed", "none"):
                # A retry after a failure (or a run again after a finished one)
                # starts with a fresh interruption budget.
                entry.interrupted = 0
            entry.state = "queued"
            entry.params = dict(params)
            entry.error = None
            if not entry.queued_at:
                entry.queued_at = self._now()
        self.write(entry)
        return entry

    def mark(self, survey_id: str, state: str, *, map_id: Optional[str] = None,
             error: Optional[str] = None) -> None:
        _check_id(survey_id)
        entry = self.read(survey_id) or QueueEntry(survey_id, state, self._now())
        entry.state = state
        if map_id is not None:
            entry.map_id = map_id
        entry.error = error
        if state != "queued":
            entry.front = False
        self.write(entry)

    def interrupted(self, survey_id: str) -> QueueEntry:
        """Count one restart that found this recording mid-processing."""
        _check_id(survey_id)
        entry = self.read(survey_id) or QueueEntry(survey_id, "processing", self._now())
        entry.interrupted += 1
        if entry.interrupted >= MAX_INTERRUPTIONS:
            entry.state = "failed"
            entry.error = INTERRUPTED_TWICE
            entry.front = False
        self.write(entry)
        return entry

    def move_to_front(self, survey_id: str) -> int:
        """Run this one next. Returns its 1-based place in line (1 unless an
        earlier recording was also moved to the front)."""
        _check_id(survey_id)
        entry = self.read(survey_id)
        if entry is not None:
            entry.front = True
            if not entry.queued_at:
                entry.queued_at = self._now()
            self.write(entry)
        order = [e.survey_id for e in self.waiting()]
        return order.index(survey_id) + 1 if survey_id in order else 0

    def waiting(self) -> List[QueueEntry]:
        """Queued recordings in the order they will run: moved-to-front first,
        then oldest first."""
        found: List[QueueEntry] = []
        try:
            dirs = [d for d in self._root.iterdir() if d.is_dir()]
        except OSError:
            return []
        for d in dirs:
            entry = self.read(d.name)
            if entry is not None and entry.state == "queued":
                found.append(entry)
        found.sort(key=lambda e: (not e.front, e.queued_at or "", e.survey_id))
        return found


class QueueSetting:
    """Whether the bridge starts queued recordings by itself, kept across
    restarts in ``<state_dir>/survey-queue.json``. ``default`` applies until
    someone sets it."""

    def __init__(self, state_dir: Path, default: bool) -> None:
        self._path = Path(state_dir) / "survey-queue.json"
        self._default = default

    def _load(self) -> Dict[str, Any]:
        try:
            raw = json.loads(self._path.read_text(encoding="utf-8"))
            return raw if isinstance(raw, dict) else {}
        except (OSError, ValueError):
            return {}

    @property
    def auto(self) -> bool:
        value = self._load().get("auto")
        return value if isinstance(value, bool) else self._default

    @property
    def paused_reason(self) -> Optional[str]:
        reason = self._load().get("paused_reason")
        return reason if isinstance(reason, str) else None

    def set(self, auto: bool, reason: Optional[str]) -> None:
        _atomic_write(self._path, json.dumps({"auto": auto, "paused_reason": reason}))
