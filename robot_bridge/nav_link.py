"""The bridge's handle on the Nav2 relay child (nav_relay_process.py).

The child is a ROS 2 subscriber and action client and publishes nothing the
robot reads. This side keeps the latest of what it reports -- `last_cmd_vel`,
`last_pose`, `last_scans`, `goal_state` -- and writes goals, cancels and initial poses to it.
It never drives: NavSupervisor reads `last_cmd_vel` and alone decides whether
it reaches DriveChannel.

Like JoyLink, anything wrong with the child -- it never said ready, its stdout
closed, it exited, a write to it failed -- reads as unavailable, with a reason.
A child that dies mid-goal stops sending cmd_vel, and NavSupervisor's stale
rule stops the drive; nothing here has to.

Goals are numbered. `send_goal` returns the number and the child echoes it on
every goal_state line, so a word about an earlier goal -- already in the pipe
when the next goal was sent -- is dropped rather than read as the new goal's
outcome (Task 8; the gap the Task 5 review found). `on_goal_state(seq, word)`
hears only the latest goal's words.

`captured_at` on a sample is this process's clock when the line was read, not
the child's `t`. The two are both time.monotonic() and agree on Linux, but the
stale rule asks how long since the bridge last heard Nav2, and receipt time
answers that without trusting another process's clock.

Scan ages (`last_scans`, `scan_age_s`) work the same way: the child says how
old each scan was when it wrote the line, and this side adds the time since it
read it. So a child that stops reporting -- hung, dead, or its stdout stuck --
makes every scan read older by the second, and the supervisor's scan rule
refuses as if the scans themselves had stopped. Nothing here has to notice.
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import time
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Optional

from nav_relay_process import CANCEL_WAIT_S, SCAN_TOPICS

logger = logging.getLogger("robot_bridge.nav_link")

ProcessLike = Any  # .stdin.write/drain/close, .stdout.readline, .returncode, .wait(), .terminate(), .kill()

# rclpy init, the action client and the subscriptions on a Jetson: seconds, not
# tens of them. A child that has said nothing by then is not coming up.
READY_TIMEOUT_S = 15.0
# Goals and cancels are a few lines a minute; a drain that takes this long
# means the child has stopped reading its stdin.
WRITE_TIMEOUT_S = 1.0
# On EOF the child cancels its goal and waits up to CANCEL_WAIT_S for Nav2 to
# confirm before it exits; give it that, plus a little, before terminating.
CLOSE_WAIT_S = CANCEL_WAIT_S + 1.0
TERMINATE_WAIT_S = 1.0

GOAL_STATES = frozenset({"accepted", "succeeded", "aborted", "canceled", "rejected"})

# The scan sources the child reports, in the order the supervisor checks them.
SCAN_SOURCES: tuple[str, ...] = tuple(SCAN_TOPICS)


class NavLinkError(RuntimeError):
    """A goal or an initial pose could not be handed to the child."""


@dataclass(frozen=True)
class PoseSample:
    """One pose from the relay child, in the map frame: an /amcl_pose, or
    map -> base_link from TF while AMCL is alive (nav_relay_process.py, C1)."""

    x_m: float
    y_m: float
    yaw_rad: float
    cov_xy: float
    cov_yaw: float
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class CmdVel:
    """One /cmd_vel sample, already clamped to the child's --max-speed."""

    vx: float
    vy: float
    wz: float
    captured_at: float  # monotonic, this process's clock


@dataclass(frozen=True)
class ScanReport:
    """The child's latest `scans` line: each SCAN_SOURCES source's age in
    seconds when the child wrote it, None for one it has never heard."""

    ages: dict[str, Optional[float]]
    captured_at: float  # monotonic, this process's clock


def _finite(value) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:  # an integer too large for a float: malformed, not fatal
        return False


def _scan_ages(obj) -> Optional[dict[str, Optional[float]]]:
    """The known sources' ages, or None if the line is malformed.

    An age is a finite number >= 0, or null. A known source left out reads as
    never heard; a name the child did not mean (`t` among them) is ignored.
    """
    if not isinstance(obj, dict):
        return None
    ages: dict[str, Optional[float]] = {}
    for source in SCAN_SOURCES:
        age = obj.get(source)
        if age is None:
            ages[source] = None
        elif _finite(age) and age >= 0:
            ages[source] = float(age)
        else:
            return None
    return ages


def _fields(obj, names: tuple[str, ...]) -> Optional[tuple[float, ...]]:
    """The named fields as floats, or None if any is missing or not finite."""
    if not isinstance(obj, dict):
        return None
    values = tuple(obj.get(name) for name in names)
    if not all(_finite(v) for v in values):
        return None
    return tuple(float(v) for v in values)


class NavLink:
    def __init__(
        self,
        spawn: Callable[[], Awaitable[ProcessLike]],
        clock: Callable[[], float] = time.monotonic,
        ready_timeout_s: float = READY_TIMEOUT_S,
    ) -> None:
        self._spawn = spawn
        self._clock = clock
        self._ready_timeout_s = ready_timeout_s
        self._proc: Optional[ProcessLike] = None
        self._task: Optional[asyncio.Task] = None
        self._ready = asyncio.Event()
        self._write_lock = asyncio.Lock()
        self._started = False
        self._closed = False
        self._stdout_closed = False
        self._failure: Optional[str] = None
        self._skipped_lines = 0
        self.last_cmd_vel: Optional[CmdVel] = None
        self.last_pose: Optional[PoseSample] = None
        # None until the child's first `scans` line: every scan reads unheard.
        self.last_scans: Optional[ScanReport] = None
        # The number of the latest goal sent (0: none yet). The child echoes
        # it, and a goal_state line naming any other number is dropped.
        self.goal_seq = 0
        # The child's word on the latest goal; None from send_goal until it
        # answers about that goal.
        self.goal_state: Optional[str] = None
        # Called on the loop thread with (goal_seq, word) for each word about
        # the latest goal. A failure in it never affects the link.
        self.on_goal_state: Optional[Callable[[int, str], None]] = None

    @property
    def available(self) -> bool:
        return self.unavailable_reason() is None

    def unavailable_reason(self) -> Optional[str]:
        if self._failure:
            return self._failure
        if self._proc is None:
            return "nav relay not started"
        if self._stdout_closed or self._proc.returncode is not None:
            return f"nav relay exited (code {self._proc.returncode})"
        if not self._ready.is_set():
            return "nav relay not ready yet"
        return None

    def scan_age_s(self, source: str, now: Optional[float] = None) -> Optional[float]:
        """How old `source`'s latest scan is at `now` (this process's clock;
        default: now), in seconds: the age the child reported plus the time
        since that report was read. None when no report has arrived yet or the
        child has never heard that source. No I/O."""
        report = self.last_scans
        if report is None:
            return None
        age = report.ages.get(source)
        if age is None:
            return None
        now = self._clock() if now is None else now
        elapsed = now - report.captured_at
        if not math.isfinite(elapsed):
            # A broken clock reading says nothing about the scan: infinitely
            # old, so the gate refuses.
            return math.inf
        # A `now` from before the report must not make a scan look fresher
        # than the child said it was.
        return age + max(0.0, elapsed)

    async def start(self) -> None:
        """Spawn the child and wait for its `{"ready": true}`. Never raises:
        a child that fails to spawn, dies or stays silent leaves the link
        unavailable with the reason."""
        if self._started:
            return
        self._started = True
        try:
            self._proc = await self._spawn()
        except Exception as exc:
            self._failure = f"nav relay failed to start: {exc}"
            logger.warning(self._failure)
            return
        self._task = asyncio.create_task(self._read_stdout())
        ready = asyncio.create_task(self._ready.wait())
        await asyncio.wait({ready, self._task}, timeout=self._ready_timeout_s,
                           return_when=asyncio.FIRST_COMPLETED)
        ready.cancel()
        await asyncio.gather(ready, return_exceptions=True)
        if self._ready.is_set():
            return
        if self._task.done():  # stdout closed or failed: the child is gone
            logger.warning("nav relay did not come up: %s", self.unavailable_reason())
            return
        self._fail(f"nav relay not ready within {self._ready_timeout_s:g}s")

    async def send_goal(self, x: float, y: float, yaw: Optional[float]) -> int:
        """NavigateToPose to (x, y) in the map frame; a None yaw faces the
        direction of travel. Returns the goal's number. Raises NavLinkError if
        it cannot be handed over.

        Everything before the write is synchronous, so from the moment this is
        called no word about an earlier goal counts, and no /cmd_vel sample
        that steered toward it can be forwarded under this one."""
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal_state = None
        self.last_cmd_vel = None
        await self._send({"goal": {"x": x, "y": y, "yaw": yaw, "id": seq}})
        return seq

    async def set_initial_pose(self, x: float, y: float, yaw: float) -> None:
        """Seed AMCL. Raises NavLinkError if it cannot be handed over."""
        await self._send({"initial_pose": {"x": x, "y": y, "yaw": yaw}})

    async def cancel_goal(self) -> bool:
        """Ask the child to cancel the active goal. Never raises: it is called
        on the stop path, after the drive is already stopped. False when it
        could not be sent."""
        try:
            await self._send({"cancel": True})
        except NavLinkError as exc:
            logger.warning("nav goal cancel not sent: %s", exc)
            return False
        return True

    async def close(self) -> None:
        """Cancel any goal, then end the child: EOF first (it cancels again and
        exits cleanly), terminate if it lingers, kill if that fails. Never
        raises, safe twice."""
        if self._closed:
            return
        self._closed = True
        proc = self._proc
        if proc is not None and proc.returncode is None:
            if self.available:
                await self.cancel_goal()
            try:
                proc.stdin.close()
            except Exception:  # noqa: BLE001 -- closing a dead pipe
                pass
            if not await self._wait_exit(proc, CLOSE_WAIT_S):
                self._signal(proc, "terminate")
                if not await self._wait_exit(proc, TERMINATE_WAIT_S):
                    self._signal(proc, "kill")
        if self._task is not None:
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)
            self._task = None
        if self._failure is None:
            self._failure = "nav relay closed"

    # -- internals -------------------------------------------------------

    async def _send(self, obj: dict) -> None:
        reason = self.unavailable_reason()
        if reason is not None:
            raise NavLinkError(reason)
        line = (json.dumps(obj) + "\n").encode()
        stdin = self._proc.stdin
        async with self._write_lock:
            try:
                stdin.write(line)
                await asyncio.wait_for(stdin.drain(), timeout=WRITE_TIMEOUT_S)
            except asyncio.TimeoutError:
                reason = self._fail(f"nav relay not reading (drain >{WRITE_TIMEOUT_S:g}s)")
                raise NavLinkError(reason) from None
            except (BrokenPipeError, ConnectionResetError, OSError) as exc:
                raise NavLinkError(self._fail(f"nav relay write failed: {exc!r}")) from exc

    def _fail(self, reason: str) -> str:
        """Sticky, and kills the child: a child we have given up on must not
        keep a goal running behind our back."""
        self._failure = reason
        logger.warning(reason)
        if self._proc is not None and self._proc.returncode is None:
            self._signal(self._proc, "kill")
        return reason

    @staticmethod
    def _signal(proc: ProcessLike, how: str) -> None:
        try:
            getattr(proc, how)()
        except ProcessLookupError:
            pass

    @staticmethod
    async def _wait_exit(proc: ProcessLike, timeout_s: float) -> bool:
        try:
            await asyncio.wait_for(proc.wait(), timeout=timeout_s)
        except asyncio.TimeoutError:
            return False
        return True

    async def _read_stdout(self) -> None:
        try:
            while True:
                raw = await self._proc.stdout.readline()
                if not raw:
                    self._stdout_closed = True
                    logger.warning("nav relay stdout closed (exit code %s)", self._proc.returncode)
                    return
                self._handle(raw)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            # _fail, not just the reason: a child we can no longer hear must
            # not keep a goal running behind our back.
            self._fail(f"nav relay stdout failed: {exc!r}")

    def _skip(self, raw) -> None:
        self._skipped_lines += 1
        # Warn once, then quietly count: a child gone wrong at 20 Hz must not
        # flood the journal.
        log = logger.warning if self._skipped_lines == 1 else logger.debug
        log("skipping malformed nav relay line (%d so far): %r", self._skipped_lines, raw[:200])

    def _handle(self, raw) -> None:
        try:
            msg = json.loads(raw)
        except ValueError:  # includes undecodable bytes
            msg = None
        if not isinstance(msg, dict):
            self._skip(raw)
            return
        if msg.get("ready") is True:
            self._ready.set()
        elif "cmd_vel" in msg:
            values = _fields(msg["cmd_vel"], ("vx", "vy", "wz"))
            if values is None:
                self._skip(raw)
                return
            self.last_cmd_vel = CmdVel(*values, captured_at=self._clock())
        elif "pose" in msg:
            values = _fields(msg["pose"], ("x", "y", "yaw", "cov_xy", "cov_yaw"))
            if values is None:
                self._skip(raw)
                return
            self.last_pose = PoseSample(*values, captured_at=self._clock())
        elif "scans" in msg:
            ages = _scan_ages(msg["scans"])
            if ages is None:
                # Skipped, not cleared: the last good report keeps ageing, so
                # a child that only ever writes garbage still reads as stale.
                self._skip(raw)
                return
            self.last_scans = ScanReport(ages=ages, captured_at=self._clock())
        elif "goal_state" in msg:
            word = msg["goal_state"]
            if word not in GOAL_STATES:
                self._skip(raw)
                return
            seq = msg.get("goal")
            if type(seq) is not int or seq != self.goal_seq:
                logger.info("nav goal %s for goal %r ignored: the latest goal is %d",
                            word, seq, self.goal_seq)
                return
            self.goal_state = word
            logger.info("nav goal %d %s", seq, word)
            listener = self.on_goal_state
            if listener is not None:
                try:
                    listener(seq, word)
                except Exception:
                    logger.exception("nav goal_state listener failed")
        elif "error" in msg:
            logger.warning("nav relay: %s", msg["error"])
        else:
            self._skip(raw)


def spawn_nav_relay(
    python: str, domain_id: int, max_speed_mps: float,
) -> Callable[[], Awaitable[ProcessLike]]:
    """The real spawner. The child inherits the bridge's environment, and
    `python` (NAV_PYTHON) must be one that can import rclpy: on a device,
    scripts/ros2_python.sh, which loads ROS 2 for the child alone."""
    bridge_dir = os.path.dirname(os.path.abspath(__file__))

    async def spawn() -> ProcessLike:
        return await asyncio.create_subprocess_exec(
            python,
            os.path.join(bridge_dir, "nav_relay_process.py"),
            "--domain",
            str(int(domain_id)),
            "--max-speed",
            str(float(max_speed_mps)),
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            cwd=bridge_dir,
        )

    return spawn
