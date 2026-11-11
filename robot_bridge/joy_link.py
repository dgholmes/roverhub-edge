"""The bridge's handle on the /joy publisher child (joy_publisher_process.py).

Anything wrong with the child -- it never said ready, its stdout closed, it
exited, a write to it failed -- reads as unavailable, so the caller falls back
to gRPC rather than driving into a pipe nobody is reading.

Each child is given up on for good, but the link is not: `down_reason()` says
when the child is gone, and `restart()` starts a fresh one in its place
(child_supervisor.py, tracker 2-07). The fresh child's start rest is what
stops a robot that may still hold the dead child's last stick.
"""
import asyncio
import contextlib
import json
import logging
import os
import time
from typing import Any, Awaitable, Callable, Optional

from joy_mapping import JOY_HZ
from joy_publisher_process import STALE_FRAME_S  # its pure half: no cyclonedds at import

logger = logging.getLogger("robot_bridge.joy_link")

ProcessLike = Any  # .stdin.write/drain/transport, .stdout.readline, .returncode, .kill()

# A drive frame is ~150 B of JSON. `drain()` only blocks once the pipe's buffer
# passes its high-water mark (~64 KiB), so a stuck child would otherwise queue
# hundreds of frames -- and a stop's rest frames would reach the robot behind
# tens of seconds of stale sticks. Two frames of backlog means the child has
# missed a period; that is "not keeping up", and the link is done.
MAX_BACKLOG_BYTES = 400
# Strictly inside JoyDriver's bound on a whole publish (2 periods), so a stalled
# drain is caught here -- failing the link and killing the child -- rather than
# by the outer timeout. (Equal bounds let the outer always fire first; JoyDriver
# now also calls fail() when it does.)
DRAIN_TIMEOUT_S = 1.5 / JOY_HZ
# How long reap() waits for a killed child to be gone.
REAP_TIMEOUT_S = 2.0


class JoyLink:
    def __init__(
        self,
        spawn: Callable[[], Awaitable[ProcessLike]],
        clock: Callable[[], float] = time.monotonic,
        foreign_window_s: float = 1.0,
    ) -> None:
        self._spawn = spawn
        self._clock = clock
        self._foreign_window_s = foreign_window_s
        self._proc: Optional[ProcessLike] = None
        self._task: Optional[asyncio.Task] = None
        self._started = False
        self._closed = False
        self._ready = False
        self._stdout_closed = False
        self._failure: Optional[str] = None
        self._last_foreign: Optional[float] = None
        self._skipped_lines = 0
        self.readers = 0
        # Set by ChildSupervisor while a dead child waits for its restart, and
        # appended to every unavailable reason, so a refused DRIVE says when
        # /joy is coming back. None otherwise.
        self.restart_note: Optional[str] = None
        # Fresh children started by restart().
        self.restarts = 0
        # Times the child's watchdog had to rest the robot: this bridge stopped
        # feeding it mid-drive. Any trip at all is a bridge stall worth finding.
        # A trip with the remote live is not counted: JoyDriver goes silent on
        # purpose when the remote takes over, and the child publishes nothing.
        self.watchdog_trips = 0

    @property
    def available(self) -> bool:
        return self.unavailable_reason() is None

    def unavailable_reason(self) -> Optional[str]:
        reason = self._unavailable_reason()
        if reason is not None and self.restart_note:
            return f"{reason} -- {self.restart_note}"
        return reason

    def _unavailable_reason(self) -> Optional[str]:
        if self._failure:
            return self._failure
        if self._proc is None:
            return "joy publisher not started"
        if self._stdout_closed:
            return f"joy publisher exited (code {self._proc.returncode})"
        if self._proc.returncode is not None:
            return f"joy publisher exited (code {self._proc.returncode})"
        if not self._ready:
            return "joy publisher not ready yet"
        return None

    def remote_active(self) -> bool:
        if self._last_foreign is None:
            return False
        return self._clock() - self._last_foreign <= self._foreign_window_s

    @property
    def closed(self) -> bool:
        return self._closed

    def down_reason(self) -> Optional[str]:
        """Why the child is gone and wants restarting, or None while it runs,
        is still coming up, was never started, or the link is closed."""
        if self._closed or not self._started:
            return None
        if self._failure:
            return self._failure
        if self._proc is None:
            return None  # the spawn is still in flight
        if self._stdout_closed or self._proc.returncode is not None:
            return f"joy publisher exited (code {self._proc.returncode})"
        return None

    async def reap(self, timeout_s: float = REAP_TIMEOUT_S) -> Optional[int]:
        """Make sure the child is gone -- killed if it lingers -- and return its
        exit code (None if it could not be seen to exit). Never raises."""
        proc = self._proc
        if proc is None:
            return None
        if proc.returncode is None:
            with contextlib.suppress(ProcessLookupError):
                proc.kill()
        wait = getattr(proc, "wait", None)
        if wait is not None and proc.returncode is None:
            with contextlib.suppress(Exception):  # a timeout included: the code stays None
                await asyncio.wait_for(wait(), timeout=timeout_s)
        return proc.returncode

    async def restart(self) -> None:
        """Replace a dead child with a fresh one. Never raises; a fresh child
        that fails reads as down again. A no-op once closed."""
        if self._closed:
            return
        await self.reap()
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
        if self._closed:
            return
        self._proc = None
        self._started = False
        self._ready = False
        self._stdout_closed = False
        self._failure = None
        self._last_foreign = None
        self._skipped_lines = 0
        self.readers = 0
        self.restarts += 1
        await self.start()

    async def start(self) -> None:
        if self._started or self._closed:
            return
        self._started = True
        try:
            self._proc = await self._spawn()
        except Exception as exc:
            self._failure = f"joy publisher failed to start: {exc}"
            logger.warning(self._failure)
            return
        if self._closed:  # closed while it spawned
            with contextlib.suppress(ProcessLookupError):
                self._proc.kill()
            return
        self._task = asyncio.create_task(self._read_stdout())

    async def publish(self, axes: list[float], buttons: list[int]) -> bool:
        if not self.available:
            return False
        stdin = self._proc.stdin
        backlog = stdin.transport.get_write_buffer_size()
        if backlog > MAX_BACKLOG_BYTES:
            return self._fail(f"joy publisher not keeping up ({backlog} B unwritten)")
        line = json.dumps({"axes": axes, "buttons": buttons}) + "\n"
        try:
            stdin.write(line.encode())
            await asyncio.wait_for(stdin.drain(), timeout=DRAIN_TIMEOUT_S)
        except asyncio.TimeoutError:
            return self._fail(f"joy publisher not keeping up (drain >{DRAIN_TIMEOUT_S:.3f}s)")
        except (BrokenPipeError, ConnectionResetError, OSError) as exc:
            return self._fail(f"joy publisher write failed: {exc!r}")
        return True

    def fail(self, reason: str) -> bool:
        """Give up on the child from outside -- JoyDriver, when a whole publish
        outran its bound. Same as an internal failure: sticky, and kills it."""
        return self._fail(reason)

    def _fail(self, reason: str) -> bool:
        """Sticky, and kills the child: whatever is still in the pipe must never
        reach the robot after we have given up on it (no rest would follow)."""
        self._failure = reason
        logger.warning(reason)
        if self._proc is not None and self._proc.returncode is None:
            try:
                self._proc.kill()
            except ProcessLookupError:
                pass
        return False

    async def close(self) -> None:
        self._closed = True
        self.restart_note = None
        if self._proc is not None and self._proc.returncode is None:
            try:
                self._proc.kill()
            except ProcessLookupError:
                pass
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
        if self._failure is None:
            self._failure = "joy publisher closed"

    async def _read_stdout(self) -> None:
        try:
            while True:
                raw = await self._proc.stdout.readline()
                if not raw:
                    self._stdout_closed = True
                    logger.warning("joy publisher stdout closed (exit code %s)", self._proc.returncode)
                    return
                self._handle(raw)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self._failure = f"joy publisher stdout failed: {exc!r}"
            logger.warning(self._failure)

    def _handle(self, raw) -> None:
        try:
            msg = json.loads(raw)
        except ValueError:  # includes undecodable bytes; stdout is written from two threads
            msg = None
        if not isinstance(msg, dict):
            self._skipped_lines += 1
            logger.debug("skipping unparseable joy publisher line (%d so far)", self._skipped_lines)
            return
        if msg.get("ready"):
            self._ready = True
        if isinstance(msg.get("readers"), int):
            self.readers = msg["readers"]
        if msg.get("foreign"):
            self._last_foreign = self._clock()
        if "rejected" in msg:
            logger.warning("joy publisher rejected a frame: %s", msg["rejected"])
        # Reports only: neither says anything about whether the child is usable.
        if "watchdog" in msg:
            if msg["watchdog"] == "remote":
                # The expected end of a drive the remote took over: JoyDriver
                # stops feeding at once, with no rest frames, and the child
                # sees the remote and publishes nothing either.
                logger.info("joy publisher watchdog: the remote is live, nothing published")
            else:
                self.watchdog_trips += 1
                logger.warning(
                    "joy publisher watchdog tripped (%s, trip %d): the bridge stalled "
                    ">%.0f ms mid-drive, so the child rested the robot",
                    msg["watchdog"], self.watchdog_trips, STALE_FRAME_S * 1000,
                )
        if "start_rest" in msg:
            logger.info("joy publisher start rest: %s rest frames published", msg["start_rest"])


def spawn_joy_publisher(
    python: str, cyclonedds_home: str, domain_id: int = 0,
) -> Callable[[], Awaitable[ProcessLike]]:
    """The real spawner: the child gets its own CycloneDDS, everything else
    inherited, and joins the bridge's DDS domain (DDS_DOMAIN_ID)."""
    bridge_dir = os.path.dirname(os.path.abspath(__file__))

    async def spawn() -> ProcessLike:
        env = dict(os.environ)
        env["CYCLONEDDS_HOME"] = cyclonedds_home
        existing = env.get("LD_LIBRARY_PATH")
        lib = os.path.join(cyclonedds_home, "lib")
        env["LD_LIBRARY_PATH"] = f"{lib}:{existing}" if existing else lib
        return await asyncio.create_subprocess_exec(
            python,
            os.path.join(bridge_dir, "joy_publisher_process.py"),
            "--domain",
            str(int(domain_id)),
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            env=env,
            cwd=bridge_dir,
        )

    return spawn
