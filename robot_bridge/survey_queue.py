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

``QueueRunner`` is what actually starts processing. It uses only the store,
the setting and the controller's ``process_queued``; see its docstring for
when it starts a recording and what holds it back.
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import re
import time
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


# QueueEntry's fields and the types queue.json may hold them in. `int` is
# checked with type(...) is int, so a bool (an int to isinstance) is refused.
_FIELD_TYPES: Dict[str, tuple] = {
    "state": (str,), "queued_at": (str, type(None)), "front": (bool,), "interrupted": (int,),
    "map_id": (str, type(None)), "error": (str, type(None)), "params": (dict,),
}


def _entry_types_ok(fields: Dict[str, Any]) -> bool:
    if "state" not in fields:
        return False
    for name, value in fields.items():
        allowed = _FIELD_TYPES.get(name)
        if allowed is None:
            continue
        if int in allowed and type(value) is not int:
            return False
        if int not in allowed and not isinstance(value, allowed):
            return False
    return True


class QueueStore:
    """Per-recording queue files under the survey root."""

    def __init__(self, root: Path, clock: Callable[[], Any] = utc_now) -> None:
        self._root = Path(root)
        self._clock = clock

    @property
    def root(self) -> Path:
        """The survey root: each recording is a folder under it."""
        return self._root

    def _path(self, survey_id: str) -> Path:
        return self._root / survey_id / QUEUE_FILE

    def _now(self) -> str:
        return self._clock().isoformat()

    def read(self, survey_id: str) -> Optional[QueueEntry]:
        """The recording's entry, or None: no file, or one that cannot be
        trusted. Every field is type-checked, so a hand edit or a stray
        writer ({"interrupted": "1"}) reads as no entry here rather than
        raising later in arithmetic -- a wrong queue.json must never stop
        the bridge from starting."""
        try:
            raw = json.loads(self._path(survey_id).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        if not isinstance(raw, dict):
            return None
        known = {k: raw[k] for k in QueueEntry.__dataclass_fields__ if k in raw}
        known["survey_id"] = survey_id
        if not _entry_types_ok(known):
            logger.warning("survey queue: %s's queue file has a wrong-typed field; ignoring it", survey_id)
            return None
        try:
            return QueueEntry(**known)
        except TypeError:
            # A required field missing ({"state": "queued"} with no queued_at):
            # as corrupt, so enqueue writes a whole entry over it.
            logger.warning("survey queue: %s's queue file is missing a field; ignoring it", survey_id)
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


# ---- the runner ------------------------------------------------------------------------------

# How often the runner looks again by itself; poke() looks at once.
POLL_S = 5.0
# What a recording whose bag went missing is failed with.
RECORDING_GONE = "the recording is gone"
# QueueSetting's paused_reason values the runner writes.
PAUSED_BY_RESTART = "restart"
PAUSED_BY_OPERATOR = "operator"
# What a Process now does not wait for: a low battery. main's blockers() lists
# it last, so that answer means nothing else applies. (A copy to the server
# holds neither auto nor Process now: the uploader pauses by itself while the
# controller is busy, which is what makes "process first, upload second" true.)
PROCESS_NOW_IGNORES = ("battery",)

# The states in which the survey itself has the robot: a recording is being
# started, made or saved. Processing or uploading is a run (the runner's own,
# or after Stop & save, or a REPROCESS) and is not "surveying".
_SURVEYING_STATES = ("starting", "recording", "saving")


def _rejected(code: str, message: str) -> Exception:
    # survey_controller's own exception, so command_sender turns a refusal
    # into a REJECTED_* ack the way it does for every survey command.
    from survey_controller import SurveyRejected

    return SurveyRejected(code, message)


def _has_recording(survey_dir: Path) -> bool:
    from survey_controller import has_recording

    return has_recording(survey_dir)


def bag_bytes(survey_dir: Path) -> int:
    """The size of a recording's lidar bag (bag/, a file or a folder), 0 when
    it cannot be read. A few files: cheap enough for the event loop."""
    bag = Path(survey_dir) / "bag"
    try:
        if bag.is_file():
            return bag.stat().st_size
        total = 0
        for path in bag.rglob("*"):
            try:
                if path.is_file():
                    total += path.stat().st_size
            except OSError:
                continue
        return total
    except OSError:
        return 0


def disk_short(free_gb: Optional[float], min_free_gb: float, bag_size_bytes: int) -> bool:
    """Too little room to process a recording: less free than
    SURVEY_MIN_FREE_GB plus the rebuild's working space, about 10 % of the
    bag (spec 6.4: the rebuilt map is about 7 % of the bag). An unknown free
    figure holds nothing back -- the pipeline's own disk checks still apply."""
    if free_gb is None:
        return False
    return free_gb < min_free_gb + 0.10 * bag_size_bytes / 1e9


class QueueRunner:
    """Starts queued recordings when the robot is idle (spec 6.4).

    WHEN IT STARTS ONE. Every POLL_S seconds, and at once on poke(), tick()
    looks at the queue. It starts the next recording (QueueStore.waiting's
    order: moved-to-front first, then oldest) when all of these hold:

    - auto is on (QueueSetting), or a Process now for that recording is
      pending;
    - the survey controller is idle -- nothing is being started, recorded,
      saved or processed, and no taken-over run is still stopping;
    - ``blockers()`` names nothing: no mission run, no nav goal, battery not
      under SAFETY_MIN_BATTERY_PCT, room on the disk (main builds it; the
      first that applies is the reason). A recording copy to the server does
      not hold it: the uploader pauses by itself while a run goes;
    - all of the above have held for ``idle_s`` (SURVEY_QUEUE_IDLE_S) without
      a break, so the runner does not start between two commands of an
      operator who is about to survey again. Any break -- a blocker, the
      controller busy, auto off, a command a person sent (note_activity) --
      starts the wait again. A new runner (a bridge start) starts with a
      full wait too.

    PROCESS NOW (process_now) moves a recording to the front and marks it
    pending in memory. A pending recording skips the idle wait, starts while
    auto is off, and ignores a low battery (the operator asked for it). It
    still waits for a survey, a mission, a walk and the disk,
    and for a run already going: "a Process now for another
    recording waits for the current run". Pending lives only in memory on
    purpose: the front flag is on disk, but a bridge that restarted after a
    power cut must not start that recording again by itself.

    ``blockers()`` returns one reason. For Process now to ignore only the
    battery, main lists "battery" LAST: that answer then means nothing else
    holds the start. Uploads hold nothing: the uploader pauses between
    chunks while the controller is busy, so a run that starts mid-copy has
    the computer to itself -- process first, upload second (spec 6.4).

    A RECORDING THAT CANNOT START. process_queued's refusals are sorted so a
    bad head never blocks the line or is retried every 5 s:
    REJECTED_SURVEY_NO_RECORDING (the bag is gone) and REJECTED_INVALID_PARAMS
    mark it failed, and the next is tried in the same tick;
    REJECTED_SURVEY_BUSY and anything else end the tick. A recording whose
    whole folder went is not marked at all -- writing its queue file would
    bring the folder back. No exception ends run(): it is logged and the next
    poll tries again.

    WHAT THE CONSOLE SEES. ``blocked_reason`` is why nothing is starting:
    None (going, or waiting out the idle time), "paused" (the operator),
    "restarted" (auto paused itself after a run was cut short; Resume clears
    it), "surveying", "mission", "walking", "battery" or "disk". It never
    says "uploading" any more (the literal stays in shared only for
    compatibility). ``on_change`` is
    called when it, auto, or a recording's queue state changed here, never on
    an unchanged tick: main re-publishes the retained registration from it.

    Call everything from the event loop's thread (QueueStore's rule).
    """

    def __init__(self, controller, store: QueueStore, setting: QueueSetting,
                 blockers: Callable[[], Optional[str]], idle_s: float,
                 clock: Callable[[], float] = time.monotonic,
                 on_change: Callable[[], None] = lambda: None, poll_s: float = POLL_S) -> None:
        self._controller = controller
        self._store = store
        self._setting = setting
        self._blockers = blockers
        self._idle_s = float(idle_s)
        self._clock = clock
        self._on_change = on_change
        self.poll_s = poll_s
        self._wake = asyncio.Event()
        self._lock = asyncio.Lock()
        self._pending: List[str] = []
        self._refusal: Optional[Exception] = None
        self._idle_since: Optional[float] = clock()
        self._blocked: Optional[str] = None if setting.auto else self._paused_word()
        self._seen = (setting.auto, self._blocked)

    # -- what the console sees --
    def _paused_word(self) -> str:
        """Why auto is off, as SurveyQueueBlock says it: "restarted" when a
        bridge start paused it (on_interrupted_run), "paused" otherwise."""
        try:
            restart = self._setting.paused_reason == PAUSED_BY_RESTART
        except Exception:  # noqa: BLE001 -- the reason is only words
            restart = False
        return "restarted" if restart else "paused"

    @property
    def blocked_reason(self) -> Optional[str]:
        return self._blocked

    @property
    def auto(self) -> bool:
        return self._setting.auto

    def _changed(self, force: bool = False) -> None:
        now = (self._setting.auto, self._blocked)
        if not force and now == self._seen:
            return
        self._seen = now
        try:
            self._on_change()
        except Exception:  # noqa: BLE001 -- a publish problem must not stop the queue
            logger.exception("survey queue: publishing a change failed")

    def _block(self, reason: Optional[str]) -> None:
        if reason is not None:
            self._idle_since = None
        self._blocked = reason
        self._changed()

    def note_activity(self) -> None:
        """A person sent the robot a command: start the idle wait again, so
        the queue never starts a run between two commands of an operator who
        is driving or about to survey again (I4). Only the wait -- a run
        already going is not stopped, and a pending Process now (which skips
        the wait) is not delayed. main calls it from its command path,
        except for the queue's own PROCESS_SURVEY_NOW and SET_SURVEY_QUEUE,
        which would otherwise defeat themselves. Event loop thread only."""
        if self._idle_since is not None:
            self._idle_since = self._clock()

    # -- the loop --
    def poke(self) -> None:
        """Look again now."""
        self._wake.set()

    async def run(self, stop: Optional[asyncio.Event] = None) -> None:
        stop = stop or asyncio.Event()
        while not stop.is_set():
            self._wake.clear()
            try:
                await self.tick()
            except asyncio.CancelledError:
                raise
            except Exception:  # noqa: BLE001 -- the runner must keep going
                logger.exception("survey queue: a check failed -- trying again in %.0f s", self.poll_s)
            stopped = asyncio.ensure_future(stop.wait())
            woken = asyncio.ensure_future(self._wake.wait())
            try:
                await asyncio.wait({stopped, woken}, timeout=self.poll_s, return_when=asyncio.FIRST_COMPLETED)
            finally:
                for waiter in (stopped, woken):
                    waiter.cancel()

    async def tick(self) -> None:
        async with self._lock:
            await self._tick()

    def _controller_reason(self) -> Optional[str]:
        """Why the controller holds the queue, or None when it is idle. The
        runner's own run (or any processing) holds it without a reason."""
        if self._controller.idle:
            return None
        state = getattr(self._controller, "state", None)
        return "surveying" if state in _SURVEYING_STATES else ""

    async def _tick(self) -> None:
        held = self._controller_reason()
        if held is not None:
            self._block(held or None)
            self._idle_since = None
            return
        waiting = self._store.waiting()
        ids = {e.survey_id for e in waiting}
        self._pending = [s for s in self._pending if s in ids]
        auto = self._setting.auto
        if not auto and not self._pending:
            self._block(self._paused_word())
            return
        while waiting:
            if self._pending:
                head = next(e for e in waiting if e.survey_id in self._pending)
            else:
                head = waiting[0]
            pending = head.survey_id in self._pending
            reason = self._blockers()
            if reason is not None and not (pending and reason in PROCESS_NOW_IGNORES):
                self._block(reason)
                return
            if not pending:
                now = self._clock()
                if self._idle_since is None:
                    self._idle_since = now
                if now - self._idle_since < self._idle_s:
                    self._block(None)
                    return
            outcome = await self._start(head.survey_id)
            if outcome != "skip":
                return
            waiting = [e for e in waiting if e.survey_id != head.survey_id]
            self._pending = [s for s in self._pending if s != head.survey_id]
            if not auto and not self._pending:
                self._block(self._paused_word())
                return
        self._block(None if auto else self._paused_word())

    async def _start(self, survey_id: str) -> str:
        """process_queued: "started", "skip" (failed it; try the next),
        "refused" (not now and not soon -- no pipeline, say; end the tick) or
        "stop" (busy; end the tick)."""
        try:
            await self._controller.process_queued(survey_id)
        except Exception as exc:  # noqa: BLE001 -- sorted by its code below
            self._refusal = exc
            code = getattr(exc, "code", None)
            if code in ("REJECTED_SURVEY_NO_RECORDING", "REJECTED_INVALID_PARAMS"):
                error = RECORDING_GONE if code == "REJECTED_SURVEY_NO_RECORDING" else str(exc)[:300]
                self._fail(survey_id, error)
                return "skip"
            if code != "REJECTED_SURVEY_BUSY":
                logger.warning("survey queue: %s did not start: %s", survey_id, exc)
                # A Process now is not retried every poll (it skips the wait):
                # the operator heard the refusal in the ack.
                self._pending = [s for s in self._pending if s != survey_id]
                self._idle_since = None
                return "refused"
            self._idle_since = None
            return "stop"
        logger.info("survey queue: processing %s", survey_id)
        self._pending = [s for s in self._pending if s != survey_id]
        self._idle_since = None
        self._blocked = None
        self._changed(force=True)
        return "started"

    def _fail(self, survey_id: str, error: str) -> None:
        if not (self._store.root / survey_id).is_dir():
            # The whole folder went: writing the queue file would make it again.
            logger.warning("survey queue: %s is gone from the disk", survey_id)
            return
        try:
            self._store.mark(survey_id, "failed", error=error)
        except (OSError, ValueError) as exc:
            logger.warning("survey queue: could not mark %s failed: %s", survey_id, exc)
            return
        logger.warning("survey queue: %s failed: %s", survey_id, error)
        self._changed(force=True)

    # -- commands (Task 6 wires them) --
    async def process_now(self, survey_id: str) -> dict:
        """PROCESS_SURVEY_NOW: move the recording to the front and start it if
        the robot is free. {"queued_position": n, "started": bool}; n is 0
        once it has started (or is already the one processing). Refused
        REJECTED_SURVEY_UNKNOWN (no such recording) or
        REJECTED_SURVEY_NO_RECORDING (its bag is gone)."""
        try:
            _check_id(survey_id)
        except ValueError:
            raise _rejected("REJECTED_SURVEY_UNKNOWN", f"there is no survey {survey_id!r} on this robot") from None
        sdir = self._store.root / survey_id
        if not sdir.is_dir():
            raise _rejected("REJECTED_SURVEY_UNKNOWN", f"there is no survey {survey_id!r} on this robot")
        if not await asyncio.to_thread(_has_recording, sdir):
            raise _rejected("REJECTED_SURVEY_NO_RECORDING",
                            f"the recording of survey {survey_id!r} is no longer on the robot, "
                            "so it cannot be processed")
        async with self._lock:
            if self._controller.busy and self._controller.active_survey_id() == survey_id:
                return {"queued_position": 0, "started": False}
            entry = self._store.read(survey_id)
            if entry is None or entry.state != "queued":
                # Keep the params it was queued with (enqueue replaces them).
                self._store.enqueue(survey_id, entry.params if entry is not None else {})
            position = self._store.move_to_front(survey_id)
            if survey_id not in self._pending:
                self._pending.insert(0, survey_id)
            self._changed(force=True)
            if self._controller_reason() is not None:
                self._block(self._controller_reason() or None)
                return {"queued_position": position, "started": False}
            reason = self._blockers()
            if reason is not None and reason not in PROCESS_NOW_IGNORES:
                self._block(reason)
                return {"queued_position": position, "started": False}
            outcome = await self._start(survey_id)
            if outcome == "started":
                return {"queued_position": 0, "started": True}
            if outcome in ("skip", "refused"):
                # Failed (skip) or not startable (refused): the ack says why,
                # with the controller's code.
                refusal = self._refusal
                raise _rejected(getattr(refusal, "code", None) or "REJECTED_SURVEY_NO_RECORDING",
                                str(refusal).split(": ", 1)[-1] or "it cannot be processed")
            return {"queued_position": position, "started": False}

    def set_auto(self, auto: bool) -> dict:
        """SET_SURVEY_QUEUE: pause or resume processing by itself, kept across
        restarts. Resuming clears the reason it was paused."""
        auto = bool(auto)
        self._setting.set(auto, None if auto else PAUSED_BY_OPERATOR)
        self._idle_since = self._clock() if auto else None
        if not auto and not self._pending:
            self._blocked = self._paused_word()
        elif self._blocked in ("paused", "restarted"):
            self._blocked = None
        self._changed(force=True)
        self.poke()
        return {"auto": auto}

    def on_interrupted_run(self, survey_id: str) -> None:
        """The controller's hook: a bridge start found a run cut short (spec
        6.4). Auto is paused, saying why, so a recording that takes the
        device down is not tried again and again; the operator resumes it or
        presses Process now."""
        logger.warning("survey queue: processing of %s was interrupted by a restart -- automatic "
                       "processing is paused until it is resumed", survey_id)
        self._setting.set(False, PAUSED_BY_RESTART)
        self._idle_since = None
        if not self._pending:
            self._blocked = self._paused_word()
        self._changed(force=True)
