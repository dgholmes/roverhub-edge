"""The robot's log in the console (Systems > Logs): the device journal, published.

WHY THIS EXISTS. Before this, the only way to read why a robot stopped was to
SSH to its edge device and run journalctl. The two services the operator cares
about already write everything to the journal -- roverhub-bridge.service (this
process) and roverhub-nav.service (Nav2 and the lidar) -- so this reads it
back with `journalctl -o json` and sends it to roverhub/{site}/{robot}/logs
(shared.schemas.logs, schema 0.0.22). Nothing is stored in the cloud: history
is this device's own journal.

TWO PATHS.
  * Live: one long-running `journalctl -f` follower. Its lines are gathered
    for about a second and published as LogBatches with request_id None, QoS 0,
    not retained. A follower that dies is restarted with backoff, from the
    cursor it reached, so a restart loses nothing.
  * History: a LogRequest on .../logs/request (from the backend) runs one
    `journalctl --since ... --until now`, and the answer goes out as LogBatches
    carrying the request's id, the last one done=True. A journal that cannot be
    read answers with a single done batch whose `error` says why.

WHAT IS SENT, BY RULE (the console filters further; it cannot widen):
  * bridge: every line at info and above. Python's default log format
    ("WARNING:robot_bridge.nav_goals:...") gives the level and the logger; a
    line with no prefix (a traceback arrives one journal entry per line) takes
    the level of the line before it, and a line starting "Traceback" is an
    error, as is the rest of that traceback.
  * nav: warnings and errors only ("[planner_server-12] [WARN] [stamp] [node]:
    ..."; FATAL is an error, a line with no level bracket is info and so not
    sent). Its info lines are ~150 a minute of costmap chatter.
  * systemd's own lines about either unit ("Started", "Main process exited",
    "Failed with result" ...), logger "systemd", at the level they imply --
    for nav too, since a nav crash and restart is worth seeing.
  * Debug lines never.
  * Identical consecutive lines from one source fold into one with `repeat` >
    1 (nav's "AMCL cannot publish a pose" was 5,056 of 5,104 nav warnings in
    six hours). In history, a folded line is one line with `at` the first and
    `last_at` the last. On the live stream a line goes out at once, and its
    repeats that follow are held and sent as one further line carrying their
    count -- when a different line arrives, or every FOLD_FLUSH_S, so a line
    repeating for hours still shows its count. A console that wants one row
    merges a repeat line into the identical row before it.

IT MUST NEVER FEED ITSELF. The bridge's own log is one of the two units read
here, so anything this module logs at info or above on the hot path -- per
batch, per line, per request -- would come back through the follower, be
published, and log again. Per-batch and per-request logging is debug only;
the warnings are rare and rate-limited (a follower that keeps dying, a
malformed request).

NOT AN IMPORT-TIME SCHEMA DEPENDENCY. shared.schemas.logs is new at 0.0.22.
This module imports nothing from it at import time; main loads it through
load_log_schema(), and a device whose shared/ is older runs the bridge
without the feed and says so once, rather than crash-looping under
Restart=always.
"""
from __future__ import annotations

import asyncio
import json
import logging
import re
import shutil
import time
from collections import deque
from dataclasses import dataclass, replace
from datetime import datetime, timedelta, timezone, tzinfo
from typing import Any, Awaitable, Callable, Deque, Dict, Iterable, List, Optional, Sequence, Tuple

logger = logging.getLogger("robot_bridge.log_feed")

# The units read, and the source each one is.
BRIDGE_UNIT = "roverhub-bridge.service"
NAV_UNIT = "roverhub-nav.service"
UNIT_SOURCES: Dict[str, str] = {BRIDGE_UNIT: "bridge", NAV_UNIT: "nav"}
SOURCE_UNITS: Dict[str, str] = {source: unit for unit, source in UNIT_SOURCES.items()}

# Mirrors of shared.schemas.logs (a test holds them equal), so the pure
# functions below need no schema import.
MAX_LOG_MESSAGE_CHARS = 2000
MAX_LOG_BATCH_LINES = 200
MAX_LOG_HISTORY_HOURS = 24
MAX_LOG_HISTORY_LINES = 5000

# Live lines are gathered this long before a batch goes out.
LIVE_BATCH_INTERVAL_S = 1.0
# A live line's held repeats go out at least this often.
FOLD_FLUSH_S = 30.0
# More live lines than this in one interval are dropped (the newest kept) and
# replaced by one line saying how many: a runaway must not flood the uplink.
MAX_LIVE_LINES_PER_INTERVAL = 5 * MAX_LOG_BATCH_LINES
# The follower's restart backoff, and how long it must stay up to reset it.
FOLLOW_BACKOFF_MIN_S = 1.0
FOLLOW_BACKOFF_MAX_S = 60.0
FOLLOW_HEALTHY_S = 60.0
# A follower that keeps dying is warned about at most this often.
FOLLOW_WARN_EVERY_S = 300.0
# One history read may take this long before it is abandoned.
HISTORY_TIMEOUT_S = 60.0
# At most this many history reads at once; further requests wait their turn.
MAX_CONCURRENT_REQUESTS = 2
# The longest journal line asyncio's reader accepts (journald's own LineMax is
# 48K; a byte-array MESSAGE in JSON can be several times that).
STREAM_LIMIT_BYTES = 1024 * 1024
# A history read yields to the event loop this often (lines).
YIELD_EVERY_LINES = 500

# The journal fields read. __CURSOR and __REALTIME_TIMESTAMP come regardless.
OUTPUT_FIELDS = "MESSAGE,PRIORITY,_SYSTEMD_UNIT,UNIT,COREDUMP_UNIT,OBJECT_SYSTEMD_UNIT"

# The errors the console shows instead of an empty log. Plain English.
ERROR_NO_JOURNAL = "The journal is not available on this host (journalctl was not found), so there is no log to show."
ERROR_FEED_OFF = "This robot's log feed is turned off (LOG_FEED_ENABLED=false on its edge device)."
ERROR_BAD_SINCE = "The request's start time is not a valid ISO 8601 time."
ERROR_TIMEOUT = (f"Reading the robot's journal took longer than {HISTORY_TIMEOUT_S:.0f} s and was stopped; "
                 "try a shorter time range.")


def error_journal_failed(detail: str) -> str:
    detail = (detail or "").strip().splitlines()
    first = detail[0][:300] if detail else "no reason given"
    return f"The robot's journal could not be read: {first}"


# --- parsing: one journal record -> one line --------------------------------------


@dataclass(frozen=True)
class Line:
    """One log line before it becomes a shared.schemas.logs.LogLine: times in
    microseconds since the epoch, so folding and sorting compare integers."""

    at_us: int
    source: str
    level: str
    logger: Optional[str]
    message: str
    repeat: int = 1
    last_us: Optional[int] = None

    @property
    def key(self) -> Tuple[str, Optional[str], str]:
        return (self.level, self.logger, self.message)


_ANSI = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
# Python logging's default format: LEVEL:logger:message.
_PY_LINE = re.compile(r"^(DEBUG|INFO|WARNING|WARN|ERROR|CRITICAL|FATAL):([^:\s]+):(.*)$", re.DOTALL)
_PY_LEVELS = {"DEBUG": "debug", "INFO": "info", "WARNING": "warn", "WARN": "warn",
              "ERROR": "error", "CRITICAL": "error", "FATAL": "error"}
# ROS 2's console format, with the launch process prefix when it is there:
# "[planner_server-12] [INFO] [1794561757.42] [global_costmap.global_costmap]: msg"
# and launch's own "[ERROR] [amcl-3]: process has died ...".
_ROS_LINE = re.compile(
    r"^(?:\[(?P<proc>[^\]]+)\]\s+)?\[(?P<level>DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s+"
    r"(?:\[(?P<stamp>\d+(?:\.\d+)?)\]\s+)?\[(?P<node>[^\]]*)\]:\s?(?P<msg>.*)$",
    re.DOTALL,
)
_ROS_LEVELS = {"DEBUG": "debug", "INFO": "info", "WARN": "warn", "WARNING": "warn",
               "ERROR": "error", "FATAL": "error"}


def _field_text(value: Any) -> Optional[str]:
    """A journal JSON field as text. journalctl writes a field that is not
    printable UTF-8 as an array of byte values, and one set more than once as
    an array of strings."""
    if value is None:
        return None
    if isinstance(value, str):
        return value
    if isinstance(value, list):
        if all(isinstance(v, int) for v in value):
            try:
                return bytes(value).decode("utf-8", "replace")
            except ValueError:
                return None
        if value and isinstance(value[0], str):
            return value[0]
        return None
    return str(value)


def cap_message(message: str, limit: int = MAX_LOG_MESSAGE_CHARS) -> str:
    """At most `limit` characters; a cut message ends in an ellipsis."""
    if len(message) <= limit:
        return message
    return message[: limit - 1] + "…"


def systemd_level(message: str, priority: Optional[int]) -> str:
    """The level systemd's own line about a unit implies. A crash and its
    restart are the point; a clean start or stop is info."""
    text = message.lower()
    if ("failed with result" in text or "watchdog timeout" in text or "start request repeated" in text
            or "failed to start" in text or "dumped core" in text):
        return "error"
    if "main process exited" in text:
        if "status=0/success" in text or "status=2/int" in text or "status=15/term" in text:
            return "info"
        return "warn"
    if "scheduled restart job" in text or "killing process" in text or "timed out" in text:
        return "warn"
    if priority is not None and priority <= 3:
        return "error"
    if priority == 4:
        return "warn"
    return "info"


class RecordParser:
    """journal record (a dict from `journalctl -o json`) -> Line or None.

    Keeps, per source, the level a line with no prefix inherits (a traceback's
    lines after its first carry none). One parser per stream: the live
    follower and each history read have their own."""

    def __init__(self) -> None:
        self._continuation: Dict[str, str] = {}

    def parse(self, record: Dict[str, Any]) -> Optional[Line]:
        try:
            at_us = int(_field_text(record.get("__REALTIME_TIMESTAMP")) or "")
        except ValueError:
            return None
        message = _field_text(record.get("MESSAGE"))
        if message is None:
            return None
        message = _ANSI.sub("", message).rstrip("\r\n")
        try:
            priority: Optional[int] = int(_field_text(record.get("PRIORITY")) or "")
        except ValueError:
            priority = None

        own_unit = _field_text(record.get("_SYSTEMD_UNIT"))
        from_systemd = own_unit not in UNIT_SOURCES
        if not from_systemd:
            source = UNIT_SOURCES[own_unit]
            if source == "bridge":
                level, name, text = self._bridge(message)
            else:
                level, name, text = _nav(message)
        else:
            # systemd (PID 1) about one of our units, or a core dump of one.
            about = None
            for key in ("UNIT", "COREDUMP_UNIT", "OBJECT_SYSTEMD_UNIT"):
                unit = _field_text(record.get(key))
                if unit in UNIT_SOURCES:
                    about = unit
                    break
            if about is None:
                return None
            source = UNIT_SOURCES[about]
            level, name, text = systemd_level(message, priority), "systemd", message

        if level == "debug":
            return None
        # nav: warnings and errors only -- but systemd's lines about it always.
        if source == "nav" and not from_systemd and level not in ("warn", "error"):
            return None
        return Line(at_us=at_us, source=source, level=level, logger=name, message=cap_message(text))

    def _bridge(self, message: str) -> Tuple[str, Optional[str], str]:
        match = _PY_LINE.match(message)
        if match:
            level = _PY_LEVELS[match.group(1)]
            self._continuation["bridge"] = level
            return level, match.group(2), match.group(3)
        # A child the bridge runs (the Nav2 relay) may log in ROS's format.
        ros = _ROS_LINE.match(message)
        if ros:
            level = _ROS_LEVELS[ros.group("level")]
            self._continuation["bridge"] = level
            return level, ros.group("node") or None, ros.group("msg")
        if message.startswith("Traceback"):
            # The rest of this traceback is an error too, whatever came before.
            self._continuation["bridge"] = "error"
            return "error", None, message
        return self._continuation.get("bridge", "info"), None, message


def _nav(message: str) -> Tuple[str, Optional[str], str]:
    match = _ROS_LINE.match(message)
    if not match:
        return "info", None, message  # launch's and the scripts' unbracketed lines
    return _ROS_LEVELS[match.group("level")], match.group("node") or None, match.group("msg")


def parse_json_line(raw: bytes) -> Optional[Dict[str, Any]]:
    try:
        record = json.loads(raw)
    except (ValueError, UnicodeDecodeError):
        return None
    return record if isinstance(record, dict) else None


_NAV_RECORD = re.compile(rb'"_SYSTEMD_UNIT"\s*:\s*"roverhub-nav\.service"')


def nav_chatter(raw: bytes) -> bool:
    """A nav info or debug line, recognised without parsing its JSON: most of
    a day's nav journal, which a history read must skip cheaply."""
    return (b"] [INFO] [" in raw or b"] [DEBUG] [" in raw) and _NAV_RECORD.search(raw) is not None


# --- folding --------------------------------------------------------------------


class Folder:
    """Folding for a history read, streaming: identical consecutive lines of
    one source become one line with `repeat`, `at` the first and `last_at` the
    last. Sources fold independently, so nav repeating between two bridge
    lines still folds. Each folded line goes to `emit` once a different line
    of its source arrives, or at finish()."""

    def __init__(self, emit: Callable[[Line], None]) -> None:
        self._emit = emit
        self._pending: Dict[str, Line] = {}

    def push(self, line: Line) -> None:
        held = self._pending.get(line.source)
        if held is not None and held.key == line.key:
            self._pending[line.source] = replace(held, repeat=held.repeat + line.repeat,
                                                 last_us=line.last_us or line.at_us)
            return
        if held is not None:
            self._emit(held)
        self._pending[line.source] = line

    def finish(self) -> None:
        for held in self._pending.values():
            self._emit(held)
        self._pending.clear()


def fold(lines: Iterable[Line]) -> List[Line]:
    """Folder over a whole list; the result in order of each folded line's
    first occurrence."""
    out: List[Line] = []
    folder = Folder(out.append)
    for line in lines:
        folder.push(line)
    folder.finish()
    out.sort(key=lambda line: line.at_us)
    return out


class LiveFolder:
    """The live stream's folding, one source: a line goes out at once; its
    identical successors are held and go out as one line carrying their count
    when a different line arrives, or once they have been held FOLD_FLUSH_S."""

    def __init__(self, flush_after_s: float = FOLD_FLUSH_S) -> None:
        self._flush_after_us = int(flush_after_s * 1_000_000)
        self._last_key: Optional[Tuple[str, Optional[str], str]] = None
        self._held: Optional[Line] = None
        self._held_since_us: Optional[int] = None

    def push(self, line: Line, now_us: int) -> List[Line]:
        if self._last_key == line.key:
            if self._held is None:
                self._held = line
                self._held_since_us = now_us
            else:
                self._held = replace(self._held, repeat=self._held.repeat + 1, last_us=line.at_us)
            return []
        out = self._release()
        self._last_key = line.key
        out.append(line)
        return out

    def tick(self, now_us: int) -> List[Line]:
        if self._held is not None and self._held_since_us is not None \
                and now_us - self._held_since_us >= self._flush_after_us:
            return self._release()
        return []

    def _release(self) -> List[Line]:
        held, self._held, self._held_since_us = self._held, None, None
        if held is None:
            return []
        if held.repeat == 1 and held.last_us is None:
            return [held]
        return [replace(held, last_us=held.last_us or held.at_us)]


# --- limits and times -------------------------------------------------------------


def keep_newest(lines: Sequence[Line], limit: int = MAX_LOG_HISTORY_LINES) -> Tuple[List[Line], bool]:
    """At most `limit` lines, the newest kept; and whether any were dropped."""
    if len(lines) <= limit:
        return list(lines), False
    return list(lines[-limit:]), True


def chunk(lines: Sequence[Any], size: int = MAX_LOG_BATCH_LINES) -> List[List[Any]]:
    return [list(lines[i:i + size]) for i in range(0, len(lines), size)]


def parse_since(since: str) -> Optional[datetime]:
    """An ISO 8601 time (a trailing Z accepted; no offset read as UTC), or None."""
    text = since.strip()
    if text.endswith(("Z", "z")):
        text = text[:-1] + "+00:00"
    try:
        value = datetime.fromisoformat(text)
    except ValueError:
        return None
    if value.tzinfo is None:
        value = value.replace(tzinfo=timezone.utc)
    return value


def clamp_since(since: datetime, now: datetime, hours: float = MAX_LOG_HISTORY_HOURS) -> datetime:
    """No further back than `hours` before now."""
    earliest = now - timedelta(hours=hours)
    return since if since >= earliest else earliest


def iso_at(us: int, tz: Optional[tzinfo] = None) -> str:
    """Microseconds since the epoch -> ISO 8601 with milliseconds and the
    device's offset (tz None: the host's local zone)."""
    moment = datetime.fromtimestamp(us // 1_000_000, tz=timezone.utc).replace(microsecond=us % 1_000_000)
    return moment.astimezone(tz).isoformat(timespec="milliseconds")


def to_wire(line: Line, tz: Optional[tzinfo] = None) -> Dict[str, Any]:
    """The LogLine fields for one line."""
    return {
        "at": iso_at(line.at_us, tz), "source": line.source, "level": line.level,
        "logger": line.logger, "message": line.message, "repeat": line.repeat,
        "last_at": iso_at(line.last_us, tz) if line.last_us is not None else None,
    }


# --- journalctl -------------------------------------------------------------------


def unit_args(sources: Iterable[str]) -> List[str]:
    args: List[str] = []
    for source in ("bridge", "nav"):
        if source in sources:
            args += ["-u", SOURCE_UNITS[source]]
    return args


def follow_args(cursor: Optional[str]) -> List[str]:
    start = [f"--after-cursor={cursor}"] if cursor else ["-n", "0"]
    return ["journalctl", "-o", "json", f"--output-fields={OUTPUT_FIELDS}", "--no-pager", "-f",
            *start, *unit_args(("bridge", "nav"))]


def history_args(since_us: int, sources: Iterable[str]) -> List[str]:
    return ["journalctl", "-o", "json", f"--output-fields={OUTPUT_FIELDS}", "--no-pager",
            f"--since=@{since_us // 1_000_000}", "--until=now", *unit_args(sources)]


Spawn = Callable[[List[str]], Awaitable[Any]]


async def spawn_journalctl(args: List[str]):
    """The real subprocess: stdout and stderr piped, no stdin."""
    return await asyncio.create_subprocess_exec(
        *args, stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE, limit=STREAM_LIMIT_BYTES,
    )


async def _readline(stream) -> Optional[bytes]:
    """The next line, or None at the end. A line over the reader's limit is
    skipped (asyncio has already discarded it), not fatal."""
    while True:
        try:
            return (await stream.readline()) or None
        except ValueError:
            continue


async def _end(proc, grace_s: float = 0.0) -> None:
    """Stop a journalctl still running -- after `grace_s` for it to exit by
    itself -- and reap it. Never raises."""
    if grace_s > 0 and proc.returncode is None:
        try:
            await asyncio.wait_for(proc.wait(), timeout=grace_s)
        except Exception:  # noqa: BLE001 -- killed below
            pass
    try:
        if proc.returncode is None:
            proc.kill()
    except (ProcessLookupError, OSError):
        pass
    try:
        await asyncio.wait_for(proc.wait(), timeout=5.0)
    except Exception:  # noqa: BLE001 -- nothing more to do on the way out
        pass


async def read_history(
    spawn: Spawn, since_us: int, sources: Sequence[str],
    limit: int = MAX_LOG_HISTORY_LINES, timeout_s: float = HISTORY_TIMEOUT_S,
) -> Tuple[List[Line], bool, Optional[str]]:
    """Read the journal since `since_us` for `sources`, parse and fold it.
    Returns (lines, truncated, error); error is set, and lines empty, when
    the journal could not be read."""
    try:
        proc = await spawn(history_args(since_us, sources))
    except FileNotFoundError:
        return [], False, ERROR_NO_JOURNAL
    except OSError as exc:
        return [], False, error_journal_failed(str(exc))

    parser = RecordParser()
    wanted = set(sources)
    # Folded as they come, and only the newest `limit` + 1 kept, so a day of
    # journal never sits in memory at once.
    kept: Deque[Line] = deque(maxlen=limit + 1)
    folder = Folder(kept.append)
    stderr_task = asyncio.ensure_future(proc.stderr.read())

    async def consume() -> None:
        count = 0
        while True:
            raw = await _readline(proc.stdout)
            if raw is None:
                return
            count += 1
            if count % YIELD_EVERY_LINES == 0:
                await asyncio.sleep(0)
            if nav_chatter(raw):
                continue
            record = parse_json_line(raw)
            if record is None:
                continue
            line = parser.parse(record)
            if line is None or line.source not in wanted or line.at_us < since_us:
                continue
            folder.push(line)

    try:
        await asyncio.wait_for(consume(), timeout=timeout_s)
    except asyncio.TimeoutError:
        await _end(proc)
        stderr_task.cancel()
        return [], False, ERROR_TIMEOUT
    returncode = await proc.wait()
    try:
        stderr = (await stderr_task).decode("utf-8", "replace")
    except Exception:  # noqa: BLE001 -- only the error text
        stderr = ""
    if returncode != 0:
        return [], False, error_journal_failed(stderr or f"journalctl exited with code {returncode}")
    folder.finish()
    # Released in order of each line's END, so the deque may hold one fewer
    # than the newest `limit` by start; sorting and cutting is exact enough.
    ordered = sorted(kept, key=lambda line: line.at_us)
    lines, truncated = keep_newest(ordered, limit)
    return lines, truncated, None


# --- the feed -------------------------------------------------------------------


def load_log_schema():
    """shared.schemas.logs, or None on a device whose shared/ predates 0.0.22."""
    try:
        from shared.schemas import logs
    except ImportError:
        return None
    return logs


class LogFeed:
    """The live stream and the answers to LogRequests (see the module
    docstring). `publish` is ConnectionManager.publish_logs; `schema` is
    shared.schemas.logs. `spawn` and `which` are the subprocess and the
    journalctl lookup, replaced in tests."""

    def __init__(
        self, robot_id: str, site_id: str, publish: Callable[[Any], None], schema,
        *, enabled: bool = True, spawn: Spawn = spawn_journalctl,
        which: Callable[[str], Optional[str]] = shutil.which,
        clock: Callable[[], float] = time.time, monotonic: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep, tz: Optional[tzinfo] = None,
        batch_interval_s: float = LIVE_BATCH_INTERVAL_S,
        offset: Callable[[], float] = lambda: 0.0,
    ) -> None:
        self._robot_id = robot_id
        self._site_id = site_id
        self._publish = publish
        self._schema = schema
        self._enabled = enabled
        self._spawn = spawn
        self._clock = clock
        self._monotonic = monotonic
        self._sleep = sleep
        self._tz = tz
        # Real time minus this host's system clock, in seconds (clock.py's
        # offset_s; 0 before a sync). journald stamps lines with the system
        # clock, which on a Jetson without an RTC boots at 1970 (2026-12-02,
        # Douzone booth: every log request failed with "--since= must be
        # before --until="). Everything inside the feed -- journal stamps,
        # folding, `since` -- stays on the system clock; the console's
        # `since` is moved onto it on the way in, and each line's times onto
        # real time on the way out (_send).
        self._offset = offset
        self._batch_interval_s = batch_interval_s
        self.journal_available = which("journalctl") is not None
        if enabled and not self.journal_available:
            logger.warning("journalctl not found on this host: the robot log feed is off, "
                           "and log requests are answered with an error")
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._parser = RecordParser()
        self._folders: Dict[str, LiveFolder] = {"bridge": LiveFolder(), "nav": LiveFolder()}
        self._outbox: List[Line] = []
        self._cursor: Optional[str] = None
        self._follower = None
        self._requests = asyncio.Semaphore(MAX_CONCURRENT_REQUESTS)
        self._answers: set = set()
        self._follow_warned_at: Optional[float] = None
        self._closed = False

    @property
    def live(self) -> bool:
        return self._enabled and self.journal_available

    def bind_loop(self, loop: asyncio.AbstractEventLoop) -> None:
        """The loop requests are answered on (they arrive on paho's thread)."""
        self._loop = loop

    # --- requests (paho's thread -> the loop) ---

    def on_request_bytes(self, payload: bytes) -> None:
        """A message on .../logs/request. Never raises (paho's thread). A
        malformed request is logged and not answered: with no valid request id
        there is nobody to answer."""
        try:
            request = self._schema.LogRequest.model_validate_json(payload)
        except Exception as exc:  # noqa: BLE001 -- any bad payload is the same case
            logger.warning("dropping a malformed log request (%s): %r", type(exc).__name__, payload[:200])
            return
        loop = self._loop
        if loop is None:
            logger.warning("log request %s arrived before the feed started; not answered", request.request_id)
            return
        logger.debug("log request %s since %s for %s", request.request_id, request.since, request.sources)
        future = asyncio.run_coroutine_threadsafe(self.answer(request), loop)
        future.add_done_callback(self._answer_done)

    @staticmethod
    def _answer_done(future) -> None:
        if not future.cancelled() and future.exception() is not None:
            logger.error("answering a log request failed: %r", future.exception())

    async def answer(self, request) -> None:
        """Read the journal for one request and publish the answer batches,
        the last done=True; a failure is one done batch with `error`."""
        if not self._enabled:
            self._publish_answer(request.request_id, [], False, ERROR_FEED_OFF)
            return
        if not self.journal_available:
            self._publish_answer(request.request_id, [], False, ERROR_NO_JOURNAL)
            return
        since = parse_since(request.since)
        if since is None:
            self._publish_answer(request.request_id, [], False, ERROR_BAD_SINCE)
            return
        offset_us = self._offset_us()
        now = datetime.fromtimestamp(self._clock() + offset_us / 1_000_000, tz=timezone.utc)
        since = clamp_since(since, now)
        since_us = int(since.timestamp() * 1_000_000) - offset_us   # onto the host's clock
        async with self._requests:
            lines, truncated, error = await read_history(self._spawn, since_us, request.sources)
        self._publish_answer(request.request_id, lines, truncated, error)
        logger.debug("log request %s answered: %d lines%s", request.request_id, len(lines),
                     f", error: {error}" if error else "")

    def _publish_answer(self, request_id: str, lines: Sequence[Line], truncated: bool,
                        error: Optional[str]) -> None:
        batches = chunk(lines) or [[]]
        for i, part in enumerate(batches):
            last = i == len(batches) - 1
            self._send(part, request_id=request_id, done=last, truncated=truncated,
                       error=error if last else None)

    def _offset_us(self) -> int:
        try:
            return int(round((self._offset() or 0.0) * 1_000_000))
        except Exception:  # noqa: BLE001 -- a bad offset reads as none, never a dead feed
            return 0

    def _send(self, lines: Sequence[Line], **fields) -> None:
        offset_us = self._offset_us()
        if offset_us:
            lines = [replace(line, at_us=line.at_us + offset_us,
                             last_us=None if line.last_us is None else line.last_us + offset_us)
                     for line in lines]
        batch = self._schema.LogBatch(
            robot_id=self._robot_id, site_id=self._site_id,
            lines=[self._schema.LogLine(**to_wire(line, self._tz)) for line in lines], **fields,
        )
        try:
            self._publish(batch)
        except Exception as exc:  # noqa: BLE001 -- a log must never cost the bridge
            logger.debug("publishing a log batch failed: %r", exc)

    # --- the live stream ---

    def ingest(self, raw: bytes) -> None:
        """One line from the follower."""
        record = parse_json_line(raw)
        if record is None:
            return
        cursor = _field_text(record.get("__CURSOR"))
        if cursor:
            self._cursor = cursor
        line = self._parser.parse(record)
        if line is None:
            return
        self._outbox += self._folders[line.source].push(line, self._now_us())

    def flush_live(self) -> None:
        """Publish what the follower gathered since the last flush, and any
        held repeats that are due. Debug-logged only (module docstring)."""
        now_us = self._now_us()
        for folder in self._folders.values():
            self._outbox += folder.tick(now_us)
        if not self._outbox:
            return
        lines = sorted(self._outbox, key=lambda line: line.at_us)
        self._outbox = []
        if len(lines) > MAX_LIVE_LINES_PER_INTERVAL:
            dropped = len(lines) - (MAX_LIVE_LINES_PER_INTERVAL - 1)
            lines = lines[-(MAX_LIVE_LINES_PER_INTERVAL - 1):]
            lines.insert(0, Line(at_us=lines[0].at_us, source="bridge", level="warn",
                                 logger="robot_bridge.log_feed",
                                 message=f"{dropped} log lines were not sent: more than "
                                         f"{MAX_LIVE_LINES_PER_INTERVAL} arrived in one second"))
        for part in chunk(lines):
            self._send(part, request_id=None, done=False, truncated=False, error=None)
        logger.debug("log feed: %d live lines published", len(lines))

    def _now_us(self) -> int:
        return int(self._clock() * 1_000_000)

    async def run(self, stop: asyncio.Event) -> None:
        """The follower and the 1 s publisher, until `stop` or cancellation.
        Returns at once when there is no live feed."""
        if self._loop is None:
            self._loop = asyncio.get_running_loop()
        if not self.live:
            return
        await asyncio.gather(self._follow(stop), self._publish_loop(stop))

    async def _publish_loop(self, stop: asyncio.Event) -> None:
        while not (stop.is_set() or self._closed):
            await self._sleep(self._batch_interval_s)
            try:
                self.flush_live()
            except Exception as exc:  # noqa: BLE001 -- a log must never cost the bridge
                logger.debug("log feed flush failed: %r", exc)

    async def _follow(self, stop: asyncio.Event) -> None:
        backoff = FOLLOW_BACKOFF_MIN_S
        while not (stop.is_set() or self._closed):
            started = self._monotonic()
            why = await self._follow_once()
            if stop.is_set() or self._closed:
                return
            if self._monotonic() - started >= FOLLOW_HEALTHY_S:
                backoff = FOLLOW_BACKOFF_MIN_S
            self._warn_follow(f"the journal follower ended ({why}); restarting in {backoff:.0f} s")
            await self._sleep(backoff)
            backoff = min(backoff * 2, FOLLOW_BACKOFF_MAX_S)

    async def _follow_once(self) -> str:
        """Run one follower until it ends; returns why it ended."""
        try:
            proc = await self._spawn(follow_args(self._cursor))
        except OSError as exc:
            return f"could not start journalctl: {exc}"
        self._follower = proc
        ended = False
        resumed_from = self._cursor
        read_any = False
        try:
            while True:
                raw = await _readline(proc.stdout)
                if raw is None:
                    break
                read_any = True
                try:
                    self.ingest(raw)
                except Exception as exc:  # noqa: BLE001 -- one bad line must not end the feed
                    logger.debug("log feed: a journal line could not be read: %r", exc)
            ended = True
        finally:
            self._follower = None
            # Its output ended: give it a moment to exit with its own code.
            # Cancelled or closed: kill it now.
            await _end(proc, grace_s=2.0 if ended and not self._closed else 0.0)
        if ended and resumed_from is not None and not read_any and proc.returncode != 0:
            # A cursor journalctl cannot seek to (its journal file rotated
            # away) fails every start; the next one starts from now instead.
            self._cursor = None
        return f"exit code {proc.returncode}"

    def _warn_follow(self, message: str) -> None:
        now = self._monotonic()
        if self._follow_warned_at is not None and now - self._follow_warned_at < FOLLOW_WARN_EVERY_S:
            logger.debug(message)
            return
        self._follow_warned_at = now
        logger.warning(message)

    async def close(self) -> None:
        """Stop the feed and kill the follower if it is running. Never raises."""
        self._closed = True
        proc = self._follower
        if proc is not None:
            await _end(proc)


def build_log_feed(config, publish: Callable[[Any], None], **kwargs) -> Optional[LogFeed]:
    """The feed for this bridge, or None when shared/ is older than 0.0.22 (one
    warning; the bridge runs without it). With LOG_FEED_ENABLED=false the feed
    exists but only answers requests, saying it is off."""
    schema = load_log_schema()
    if schema is None:
        logger.warning("shared/schemas has no logs.py (older than schema 0.0.22): the robot log feed is off")
        return None
    return LogFeed(config.robot_id, config.site_id, publish, schema,
                   enabled=config.log_feed_enabled, **kwargs)


__all__ = [
    "Folder", "LogFeed", "Line", "LiveFolder", "RecordParser", "build_log_feed", "chunk", "clamp_since",
    "fold", "follow_args", "history_args", "iso_at", "keep_newest", "load_log_schema",
    "parse_since", "read_history", "systemd_level", "to_wire",
]
