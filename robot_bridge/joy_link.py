"""The bridge's handle on the /joy publisher child (joy_publisher_process.py).

Anything wrong with the child -- it never said ready, its stdout closed, it
exited, a write to it failed -- reads as unavailable, so the caller falls back
to gRPC rather than driving into a pipe nobody is reading.
"""
import asyncio
import json
import logging
import os
import time
from typing import Any, Awaitable, Callable, Optional

logger = logging.getLogger("robot_bridge.joy_link")

ProcessLike = Any  # .stdin.write/drain, .stdout.readline, .returncode, .kill()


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
        self._ready = False
        self._stdout_closed = False
        self._failure: Optional[str] = None
        self._last_foreign: Optional[float] = None
        self._skipped_lines = 0
        self.readers = 0

    @property
    def available(self) -> bool:
        return self.unavailable_reason() is None

    def unavailable_reason(self) -> Optional[str]:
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

    async def start(self) -> None:
        if self._started:
            return
        self._started = True
        try:
            self._proc = await self._spawn()
        except Exception as exc:
            self._failure = f"joy publisher failed to start: {exc}"
            logger.warning(self._failure)
            return
        self._task = asyncio.create_task(self._read_stdout())

    async def publish(self, axes: list[float], buttons: list[int]) -> bool:
        if not self.available:
            return False
        line = json.dumps({"axes": axes, "buttons": buttons}) + "\n"
        try:
            self._proc.stdin.write(line.encode())
            await self._proc.stdin.drain()
        except (BrokenPipeError, ConnectionResetError, OSError) as exc:
            self._failure = f"joy publisher write failed: {exc!r}"
            logger.warning(self._failure)
            return False
        return True

    async def close(self) -> None:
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


def spawn_joy_publisher(python: str, cyclonedds_home: str) -> Callable[[], Awaitable[ProcessLike]]:
    """The real spawner: the child gets its own CycloneDDS, everything else inherited."""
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
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            env=env,
            cwd=bridge_dir,
        )

    return spawn
