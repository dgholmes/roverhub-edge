"""The robot's idle safe stop, set from the console (SET_IDLE_TIMEOUT, schema
0.0.47) and kept on the device.

WHAT IT IS
----------
IdleMonitor (idle_monitor.py) sends the robot to its safe-stop state (a slow
lie-down, motors on) and releases control after this many seconds with no
command and no mission; it also ends a mission run left paused. 0 is never.
Until 0.0.47 only IDLE_PASSIVE_TIMEOUT_S in the device's .env set it, and the
idle lie-down was suspected of tipping a robot over on 2026-12-11, so the
operator now chooses it per robot from Fleet, Never included.

PRECEDENCE
----------
A value stored here (only an operator's SET_IDLE_TIMEOUT writes one) overrides
.env; .env stays the default for a device never set from the console. A file
that is missing is "not set". One that cannot be read, or holds anything but
0 or IDLE_TIMEOUT_MIN_S..IDLE_TIMEOUT_MAX_S, is "not set" too, with a warning:
the bridge then runs on .env, as it did before 0.0.47 -- never on a guess.

LIVE VALUE
----------
IdleTimeout is the one value the bridge uses. main builds it before
open_bridge_state, which sizes a restored operator hold's window by it
(bridge_state._owner_window_s), and hands the same object to IdleMonitor, which
reads it on every tick; /state reports it (StateUpdate.idle_timeout_s). A
SET_IDLE_TIMEOUT is written here first and applied after, so a failed write
fails the command and leaves the robot on the old value.

Paths: ~/.local/state/roverhub/idle.json, or IDLE_SETTING_FILE
(BridgeConfig.idle_setting_file). Written atomically, like greeter_setting.py.
"""
from __future__ import annotations

import json
import logging
import os
import tempfile
from typing import Callable, List, Optional, Tuple

from site_choice import fsync_directory

logger = logging.getLogger("robot_bridge.idle_setting")

SETTING_FILE = "~/.local/state/roverhub/idle.json"
ENV_VAR = "IDLE_SETTING_FILE"

# shared.schemas.commands' IDLE_TIMEOUT_* (0.0.47), repeated so a device whose
# shared/ is older still reads a stored file the same way.
try:
    from shared.schemas.commands import IDLE_TIMEOUT_MAX_S, IDLE_TIMEOUT_MIN_S, IDLE_TIMEOUT_NEVER
except ImportError:  # shared/ older than 0.0.47
    IDLE_TIMEOUT_NEVER, IDLE_TIMEOUT_MIN_S, IDLE_TIMEOUT_MAX_S = 0, 60, 7200


def valid_timeout(value: object) -> bool:
    """0 (never) or IDLE_TIMEOUT_MIN_S..IDLE_TIMEOUT_MAX_S, as a plain int
    (a bool is not one: false would read as never)."""
    return (type(value) is int
            and (value == IDLE_TIMEOUT_NEVER or IDLE_TIMEOUT_MIN_S <= value <= IDLE_TIMEOUT_MAX_S))


def setting_path(path: Optional[str] = None) -> str:
    """`path` (BridgeConfig.idle_setting_file), else $IDLE_SETTING_FILE, else
    SETTING_FILE; ~ expanded."""
    return os.path.expanduser((path or "").strip() or os.environ.get(ENV_VAR, "").strip() or SETTING_FILE)


def write(timeout_s: int, path: Optional[str] = None) -> str:
    """Write {"timeout_s": timeout_s} atomically and return where. Raises
    ValueError for a value that is not valid_timeout(), OSError when it cannot
    be written; nothing is left behind but the old file."""
    if not valid_timeout(timeout_s):
        raise ValueError(f"idle timeout {timeout_s!r} is not 0 or {IDLE_TIMEOUT_MIN_S}..{IDLE_TIMEOUT_MAX_S}")
    where = setting_path(path)
    directory = os.path.dirname(where) or "."
    os.makedirs(directory, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".idle.", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write((json.dumps({"timeout_s": timeout_s}) + "\n").encode("utf-8"))
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp, where)
    except BaseException:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise
    fsync_directory(directory)
    return where


def load(path: Optional[str] = None) -> Tuple[Optional[int], Optional[str]]:
    """(timeout_s, problem): the stored value, or (None, None) when nothing is
    stored, or (None, why) when the file cannot be used -- which the caller
    treats as not set (.env applies). Never raises."""
    where = setting_path(path)
    try:
        with open(where, encoding="utf-8") as handle:
            raw = json.load(handle)
    except FileNotFoundError:
        return None, None
    except (OSError, ValueError) as exc:
        return None, f"{where} could not be read ({exc})"
    value = raw.get("timeout_s") if isinstance(raw, dict) else None
    if not valid_timeout(value):
        return None, (f"{where} holds no valid idle timeout ({value!r}; 0 or "
                      f"{IDLE_TIMEOUT_MIN_S}..{IDLE_TIMEOUT_MAX_S})")
    return value, None


class IdleTimeout:
    """The idle timeout the bridge uses now, in seconds (0 = never), and where
    it came from: "console" (stored by SET_IDLE_TIMEOUT) or "env"."""

    def __init__(self, env_default_s: float, stored_s: Optional[int] = None):
        self._env_default_s = float(env_default_s)
        self._seconds = float(stored_s) if stored_s is not None else self._env_default_s
        self._source = "console" if stored_s is not None else "env"
        self._listeners: List[Callable[[float], None]] = []

    @property
    def seconds(self) -> float:
        return self._seconds

    @property
    def source(self) -> str:
        return self._source

    def reported(self) -> int:
        """StateUpdate.idle_timeout_s: whole seconds, never negative (.env may
        hold a negative or fractional number; anything <= 0 is off)."""
        return max(0, int(round(self._seconds)))

    def set(self, seconds: int) -> None:
        """An operator's SET_IDLE_TIMEOUT, already written to the file."""
        self._seconds = float(seconds)
        self._source = "console"
        for listener in list(self._listeners):
            try:
                listener(self._seconds)
            except Exception:
                logger.exception("idle timeout listener failed")

    def add_listener(self, listener: Callable[[float], None]) -> None:
        self._listeners.append(listener)

    def describe(self) -> str:
        what = "never" if self._seconds <= 0 else f"{self._seconds:.0f}s"
        return f"idle safe stop {what} ({'set from the console' if self._source == 'console' else '.env'})"


def open_idle_timeout(env_default_s: float, path: Optional[str] = None) -> IdleTimeout:
    """The stored value if there is a usable one, else .env's; logs which."""
    stored, problem = load(path)
    if problem is not None:
        logger.warning("idle setting: %s -- using IDLE_PASSIVE_TIMEOUT_S from .env (%gs)", problem, env_default_s)
    return IdleTimeout(env_default_s, stored)
