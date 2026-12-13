"""What the bridge must not forget across a restart: the E-Stop latch and who
holds control (tracker 2-05) -- and, since 2026-11-18 (schema 0.0.27), what the
robot does when a walk gets stuck (`nav_stuck_policy`).

WHY
---
systemd restarts a crashed bridge within seconds (Restart=always). Both of these
lived only in SafetyManager's memory, so before 2026-11-11 the new process came
up unlatched and with nobody in control: a crash silently released an E-Stop an
operator had pressed, and let any tab take the robot from the operator who was
driving it. Now SafetyManager reports every change here, the change is written
to a small file, and run() reads it back before the bridge accepts a command.

THE RULES ON RESTORE
--------------------
  * No file: first boot. Unlatched, nobody in control.
  * A file that cannot be read, does not parse, or names another robot:
    LATCHED, nobody in control, and an ERROR in the log. Nothing says what the
    operator last did, and the two mistakes are not alike: a latch that should
    not be there costs one Release E-Stop, a latch that is lost lets a robot
    somebody stopped be driven again.
  * A latched E-Stop is restored latched however old it is. Only RESET_ESTOP
    clears it; restoring sends the robot nothing.
  * A control owner is restored only when it is an operator and the last
    command the bridge saw is younger than idle power-down's window
    (the idle timeout in use -- SET_IDLE_TIMEOUT's, else IDLE_PASSIVE_TIMEOUT_S
    -- or OWNER_RESTORE_FALLBACK_S while idle is off).
      - Never `mission:<run_id>`: no run survives a restart. The executor's run
        lives in memory, and the backend fails a running run bridgeRestarted
        when the boot id changes, so the run behind that hold has ended.
      - Never `nav:<goal_id>`: the goal ended with the process (the supervisor
        is disarmed, and nothing re-sends it).
      - Why idle's window: idle power-down is the rule that hands an absent
        operator's robot back, and it counts from the last command. A hold
        older than that would have been released had the bridge stayed up; a
        younger one is restored with its age, and main primes IdleMonitor with
        the same age, so it is released exactly when it would have been.
        Anything longer would outlive the rule. Nothing stricter is needed: an
        operator's hold locks nobody out, since RELEASE_CONTROL skips the owner
        check for it.
    Ages use the wall clock, which is the one that survives a reboot; an age
    that is negative (the clock went back -- an edge device without an RTC
    boots in the past) or too large is not restored.

WRITES
------
Atomic -- a temp file in the same directory, fsync, rename over the old one,
fsync the directory -- so a power cut leaves the old file or the new one, never
half of either. And off the event loop: the E-Stop latch is set at the top of
handle_command, before the robot is told anything, and an SD card's fsync can
take a noticeable fraction of a second. So the latch is set in memory at once
and the write follows on a writer thread, a few milliseconds later; a crash
inside that window restores the state before it. Snapshots coalesce: the
thread always writes the newest.

THE STUCK POLICY (0.0.27)
-------------------------
"ask" | "auto" | "stop" (nav_goals WHEN A WALK GETS STUCK), set by
SET_NAV_STUCK_POLICY and reported on /state. Stored in the same file, an extra
key a bridge older than 0.0.27 ignores (STATE_VERSION is unchanged). Missing
-- first boot, an older file -- is "ask"; a value that is not one of the three
is "ask" too, with a warning: unlike the latch, no value of it is unsafe, so it
never makes the file unusable.

Command activity (each well-formed command, the same events IdleMonitor counts)
moves `last_command_at`, but is written at most every ACTIVITY_PERSIST_S while
someone holds control, and never while nobody does: a restored hold may then be
judged up to that much older than it is, which only ever releases it early.
"""
from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Callable, Optional

from safety_manager import NAV_OWNER_PREFIX
from shared.schemas.commands import MISSION_OWNER_PREFIX

if TYPE_CHECKING:
    from config import BridgeConfig
    from safety_manager import SafetyManager

logger = logging.getLogger("robot_bridge.bridge_state")

STATE_FILE_NAME = "bridge-state.json"
STATE_VERSION = 1

# How long a restored operator hold may be idle when IDLE_PASSIVE_TIMEOUT_S is 0
# (idle off): idle's own default, so turning idle off does not make a hold from
# last week come back.
OWNER_RESTORE_FALLBACK_S = 300.0

# Command activity is written at most this often while someone holds control.
ACTIVITY_PERSIST_S = 30.0

# How long shutdown waits for the last write.
FLUSH_TIMEOUT_S = 2.0

NAV_STUCK_POLICIES = ("ask", "auto", "stop")
DEFAULT_NAV_STUCK_POLICY = "ask"


def restore_nav_stuck_policy(data: Optional[dict]) -> tuple[str, Optional[str]]:
    """(the policy to start with, a problem to warn about or None)."""
    if not isinstance(data, dict) or data.get("nav_stuck_policy") is None:
        return DEFAULT_NAV_STUCK_POLICY, None
    value = data["nav_stuck_policy"]
    if value in NAV_STUCK_POLICIES:
        return value, None
    return DEFAULT_NAV_STUCK_POLICY, f"nav_stuck_policy is {value!r}, not one of {', '.join(NAV_STUCK_POLICIES)}"


def restore_stairs_state(data: Optional[dict]) -> tuple[Optional[dict], Optional[str]]:
    """THE STAIRS STATE (2026-12-10): the staircase the robot was on when the
    previous bridge stopped -- {staircase_id, direction, segment_index, phase,
    ...} -- or None. An extra key like the stuck policy: a bad value is
    dropped with a warning and never makes the file unusable. A bridge that
    finds one does not resume the climb: it safe-stops (`ready`) and calls for
    help (stairs_controller.recover_after_restart)."""
    if not isinstance(data, dict) or data.get("stairs_state") is None:
        return None, None
    value = data["stairs_state"]
    if isinstance(value, dict) and isinstance(value.get("staircase_id"), str) and value.get("phase"):
        return dict(value), None
    return None, f"stairs_state is {value!r}, not a staircase position"


class StateFileError(Exception):
    """The state file exists but cannot be used."""


def default_state_dir() -> Path:
    """$XDG_STATE_HOME/roverhub, else ~/.local/state/roverhub."""
    xdg = os.environ.get("XDG_STATE_HOME", "").strip()
    base = Path(xdg) if xdg else Path.home() / ".local" / "state"
    return base / "roverhub"


def state_path(state_dir: str) -> Path:
    directory = Path(state_dir).expanduser() if state_dir else default_state_dir()
    return directory / STATE_FILE_NAME


def read_state_file(path: Path) -> Optional[dict]:
    """The file's contents, or None when there is no file. Raises
    StateFileError for anything else that goes wrong."""
    try:
        raw = path.read_bytes()
    except FileNotFoundError:
        return None
    except OSError as exc:
        raise StateFileError(f"cannot read {path}: {exc}") from exc
    try:
        data = json.loads(raw)
    except ValueError as exc:  # includes undecodable bytes
        raise StateFileError(f"{path} is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise StateFileError(f"{path} does not hold an object")
    return data


def write_state_file(path: Path, data: dict) -> None:
    """Atomically replace `path` with `data`. Raises OSError."""
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    payload = (json.dumps(data, indent=1, sort_keys=True) + "\n").encode()
    try:
        with open(tmp, "wb") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, path)
    except BaseException:
        try:
            tmp.unlink()
        except OSError:
            pass
        raise
    _fsync_dir(path.parent)


def _fsync_dir(directory: Path) -> None:
    """Make the rename itself durable. POSIX only: Windows cannot open a
    directory, and there a dev machine is all that runs this."""
    if os.name != "posix":
        return
    fd = os.open(directory, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


@dataclass(frozen=True)
class RestoredState:
    """What the bridge starts with. `owner_idle_s` is how long before this
    start the last command arrived, when an owner was restored (main primes
    IdleMonitor with it). `rewrite` is whether the file must be written back
    (it was unusable, or something in it was dropped). `unusable` is the
    fail-safe case: latched because the file could not be trusted."""

    estop_latched: bool
    control_owner: Optional[str]
    owner_idle_s: Optional[float]
    last_command_at: Optional[float]
    summary: str
    rewrite: bool
    unusable: bool = False


def _owner_window_s(idle_passive_timeout_s: float) -> float:
    return idle_passive_timeout_s if idle_passive_timeout_s > 0 else OWNER_RESTORE_FALLBACK_S


def _is_automation(owner: str) -> bool:
    return owner.startswith((MISSION_OWNER_PREFIX, NAV_OWNER_PREFIX))


def decide_restore(
    data: Optional[dict], error: Optional[str], robot_id: str, now: float, idle_passive_timeout_s: float,
) -> RestoredState:
    """The rules above, as a pure function of what was read. `data` None with
    no `error` is first boot."""
    if error is not None:
        return RestoredState(True, None, None, None, error, rewrite=True, unusable=True)
    if data is None:
        return RestoredState(False, None, None, None, "no state file (first boot)", rewrite=True)
    latched = data.get("estop_latched")
    owner = data.get("control_owner")
    seen = data.get("last_command_at")
    problem = None
    if data.get("version") != STATE_VERSION:
        problem = f"version {data.get('version')!r}, expected {STATE_VERSION}"
    elif data.get("robot_id") != robot_id:
        problem = f"written for robot {data.get('robot_id')!r}, this is {robot_id!r}"
    elif type(latched) is not bool:
        problem = f"estop_latched is {latched!r}"
    elif owner is not None and (not isinstance(owner, str) or not owner):
        problem = f"control_owner is {owner!r}"
    elif seen is not None and (type(seen) not in (int, float) or not math.isfinite(seen)):
        problem = f"last_command_at is {seen!r}"
    if problem is not None:
        return RestoredState(True, None, None, None, problem, rewrite=True, unusable=True)

    latch_text = "E-Stop LATCHED" if latched else "E-Stop not latched"
    if owner is None:
        return RestoredState(latched, None, None, None, f"{latch_text}, nobody in control", rewrite=False)
    if _is_automation(owner):
        return RestoredState(latched, None, None, None,
                             f"{latch_text}; control held by {owner} dropped -- it ended with the "
                             "previous bridge", rewrite=True)
    window = _owner_window_s(idle_passive_timeout_s)
    age = None if seen is None else now - seen
    if age is None or not 0 <= age <= window:
        why = "no command time" if age is None else (
            "the clock went back" if age < 0 else f"idle {age:.0f}s, past idle power-down's {window:.0f}s")
        return RestoredState(latched, None, None, None,
                             f"{latch_text}; control held by {owner} dropped ({why})", rewrite=True)
    return RestoredState(latched, owner, age, seen,
                         f"{latch_text}; control restored to {owner} (last command {age:.0f}s ago, "
                         f"released after {window:.0f}s idle as before)", rewrite=False)


class StateWriter:
    """Writes the newest snapshot on a daemon thread, so no caller on the event
    loop ever waits on the disk. Failures are logged, never raised: the state
    in memory is the authority, the file only its memory across a restart."""

    def __init__(self, path: Path, write: Callable[[Path, dict], None] = write_state_file, *,
                 forgets: str = "the E-Stop latch or the control owner") -> None:
        # `forgets`: what a restart loses when writing fails, for the log
        # (pose_memory.py reuses this writer for the robot's saved pose).
        self.path = path
        self._write = write
        self._forgets = forgets
        self._cond = threading.Condition()
        self._pending: Optional[dict] = None
        self._busy = False
        self._closed = False
        self._thread: Optional[threading.Thread] = None
        self._failures = 0

    def submit(self, data: dict) -> None:
        with self._cond:
            if self._closed:
                return
            self._pending = data
            if self._thread is None:
                self._thread = threading.Thread(target=self._run, name="bridge-state-writer", daemon=True)
                self._thread.start()
            self._cond.notify_all()

    def flush(self, timeout_s: float = FLUSH_TIMEOUT_S) -> bool:
        """Wait, bounded, until everything submitted is on disk (or failed)."""
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._pending is not None or self._busy:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return False
                self._cond.wait(remaining)
        return True

    def close(self, timeout_s: float = FLUSH_TIMEOUT_S) -> bool:
        done = self.flush(timeout_s)
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        return done

    def _run(self) -> None:
        while True:
            with self._cond:
                while self._pending is None and not self._closed:
                    self._cond.wait()
                if self._pending is None:
                    return
                data, self._pending = self._pending, None
                self._busy = True
            try:
                self._write(self.path, data)
                if self._failures:
                    logger.info("bridge state written again after %d failed write(s)", self._failures)
                    self._failures = 0
            except Exception:
                self._failures += 1
                # Once, then quietly: a full or read-only disk fails every write.
                if self._failures == 1:
                    logger.exception("could not write the bridge state to %s -- a restart will not "
                                     "remember %s", self.path, self._forgets)
            finally:
                with self._cond:
                    self._busy = False
                    self._cond.notify_all()


class BridgeStatePersister:
    """SafetyManager's `on_persist` and main's per-command hook: turns the
    latch, the owner and the last command time into snapshots for the writer."""

    def __init__(
        self, safety: "SafetyManager", writer: StateWriter, robot_id: str, boot_id: str, *,
        last_command_at: Optional[float] = None, clock: Callable[[], float] = time.time,
        activity_persist_s: float = ACTIVITY_PERSIST_S, nav_stuck_policy: str = DEFAULT_NAV_STUCK_POLICY,
    ) -> None:
        self._nav_stuck_policy = nav_stuck_policy
        # Called after SET_NAV_STUCK_POLICY changed it (main: publish /state).
        self.on_policy_change: Optional[Callable[[], None]] = None
        self._safety = safety
        self._writer = writer
        self._robot_id = robot_id
        self._boot_id = boot_id
        self._clock = clock
        self._activity_persist_s = activity_persist_s
        self._last_command_at = last_command_at
        self._persisted_command_at = last_command_at
        # Where on a staircase the robot is (stairs_controller), or None.
        self._stairs_state: Optional[dict] = None
        # What the previous bridge left (open_bridge_state), for main.
        self.restored_stairs: Optional[dict] = None

    def snapshot(self) -> dict:
        now = self._clock()
        return {
            "version": STATE_VERSION,
            "robot_id": self._robot_id,
            "estop_latched": self._safety.estop_active,
            "control_owner": self._safety.control_owner,
            "last_command_at": self._last_command_at,
            "written_at": now,
            "bridge_boot_id": self._boot_id,
            "nav_stuck_policy": self._nav_stuck_policy,
            "stairs_state": self._stairs_state,
        }

    @property
    def policy(self) -> str:
        """What the robot does when a walk gets stuck (THE STUCK POLICY)."""
        return self._nav_stuck_policy

    def set_policy(self, policy: str) -> None:
        """SET_NAV_STUCK_POLICY. Raises ValueError for anything but the three."""
        if policy not in NAV_STUCK_POLICIES:
            raise ValueError(f"no such stuck policy: {policy!r}")
        changed = policy != self._nav_stuck_policy
        self._nav_stuck_policy = policy
        self.save()
        if changed:
            logger.info("when a walk gets stuck the robot will now %s", {
                "ask": "ask", "auto": "decide by itself", "stop": "stop"}[policy])
        listener = self.on_policy_change
        if listener is not None:
            try:
                listener()
            except Exception:
                logger.exception("stuck policy listener failed")

    def set_stairs_state(self, state: Optional[dict]) -> None:
        """The stairs controller's phase changes (None: off the stairs).
        Written at once: a power cut mid-flight must find it."""
        if state == self._stairs_state:
            return
        self._stairs_state = None if state is None else dict(state)
        self.save()

    def save(self) -> None:
        """Never raises: SafetyManager calls it on the E-Stop path."""
        try:
            self._persisted_command_at = self._last_command_at
            self._writer.submit(self.snapshot())
        except Exception:
            logger.exception("could not queue the bridge state for writing")

    def on_safety_change(self) -> None:
        """The latch or the owner changed. A hold just taken counts as a
        command now, whatever the activity rule last wrote."""
        if self._safety.control_owner is not None and self._last_command_at is None:
            self._last_command_at = self._clock()
        self.save()

    def note_command(self) -> None:
        """A well-formed command arrived (main's intake, next to IdleMonitor's
        record_command). Written only while someone holds control, and then at
        most every ACTIVITY_PERSIST_S."""
        now = self._clock()
        self._last_command_at = now
        if self._safety.control_owner is None:
            return
        last = self._persisted_command_at
        if last is None or not now - last < self._activity_persist_s:
            self.save()

    def close(self, timeout_s: float = FLUSH_TIMEOUT_S) -> bool:
        return self._writer.close(timeout_s)


def open_bridge_state(
    config: "BridgeConfig", safety: "SafetyManager", boot_id: str, *,
    clock: Callable[[], float] = time.time, writer: Optional[StateWriter] = None,
    idle_passive_timeout_s: Optional[float] = None,
) -> tuple[RestoredState, BridgeStatePersister]:
    """Read the state file, apply it to `safety`, and wire `safety` to persist
    every later change. Call before anything can deliver a command.
    `idle_passive_timeout_s` is the idle timeout in use (main: idle_setting.
    IdleTimeout.seconds -- an operator's SET_IDLE_TIMEOUT overrides .env since
    0.0.47); None falls back to config.idle_passive_timeout_s, the .env value."""
    path = writer.path if writer is not None else state_path(config.bridge_state_dir)
    writer = writer if writer is not None else StateWriter(path)
    data, error = None, None
    try:
        data = read_state_file(path)
    except StateFileError as exc:
        error = str(exc)
    idle_s = config.idle_passive_timeout_s if idle_passive_timeout_s is None else idle_passive_timeout_s
    restored = decide_restore(data, error, config.robot_id, clock(), idle_s)
    if restored.unusable:
        logger.error(
            "BRIDGE STATE UNREADABLE (%s: %s) -- starting with the E-Stop LATCHED as a precaution. "
            "An operator must Release E-Stop before the robot can be commanded.", path, restored.summary)
    elif restored.estop_latched:
        logger.warning("bridge state restored from %s: %s -- Release E-Stop to command the robot",
                       path, restored.summary)
    else:
        logger.info("bridge state restored from %s: %s", path, restored.summary)
    safety.restore(restored.estop_latched, restored.control_owner)
    policy, problem = restore_nav_stuck_policy(data)
    if problem is not None:
        logger.warning("bridge state: %s -- asking when a walk gets stuck", problem)
    persister = BridgeStatePersister(
        safety, writer, config.robot_id, boot_id, last_command_at=restored.last_command_at, clock=clock,
        nav_stuck_policy=policy)
    stairs, stairs_problem = restore_stairs_state(data)
    if stairs_problem is not None:
        logger.warning("bridge state: %s -- dropped", stairs_problem)
    if stairs is not None:
        logger.error("bridge state: the previous bridge stopped with the robot on staircase %s "
                     "(segment %s, %s) -- the climb is NOT resumed", stairs.get("staircase_id"),
                     stairs.get("segment_index"), stairs.get("phase"))
        # Kept until the controller lets go (it writes None then).
        persister._stairs_state = stairs
    persister.restored_stairs = stairs
    safety.on_persist = persister.on_safety_change
    if restored.rewrite or problem is not None:
        persister.save()
    return restored, persister
