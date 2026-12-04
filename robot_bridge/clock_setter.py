"""Setting this device's SYSTEM clock from the backend's time (schema 0.0.40).

WHY. The Jetson has no RTC battery. After a power cut it boots with the time
systemd-timesyncd last saved, and at a site with no internet NTP never
corrects it: at the Douzone booth on 2026-12-02 it ran 21.6 h behind all day.
The bridge's own stamps were already right (clock.AnchoredClock), but
journald, ROS 2, Nav2 and AMCL all run on the system clock -- the robot's log
could not be read, and anything that compares a ROS stamp with real time was
a day out.

HOW. The bridge already knows the backend's time (CLOCK.offset_s). With
CAP_SYS_TIME (the unit's AmbientCapabilities, deploy/roverhub-bridge.service)
it steps CLOCK_REALTIME to it directly: no sudo, no polkit, and NTP stays on,
so a device that does reach the internet still syncs to real time and the
offset here stays near zero. (Turning NTP off instead would stop timesyncd
restoring its saved time at boot, and a device without an RTC battery would
then boot in 1970.)

Nav2 and AMCL run on the system clock and a step under them breaks their TF
buffers, so a step is taken only while the robot is idle (no mission run, no
walk, no survey or map change), and the nav stack is restarted after it.

Two ways in:
  * automatically, when the offset is over AUTO_STEP_ABOVE_S -- the after-a-
    power-cut case. Small drift is left alone, because the nav restart costs
    the robot its place on the map;
  * the console's "Sync clock" button (SYNC_CLOCK), for any offset over
    MANUAL_STEP_ABOVE_S.
"""

from __future__ import annotations

import asyncio
import json
import logging
import os
import time
from pathlib import Path
from typing import Awaitable, Callable, Optional

from clock import utc_now

logger = logging.getLogger(__name__)

CAP_SYS_TIME = 25
# The power-cut case only: a day, an hour, a minute. Anything smaller is
# drift, and not worth the robot's place on the map.
AUTO_STEP_ABOVE_S = 30.0
# The button: anything a person would notice.
MANUAL_STEP_ABOVE_S = 0.5
# Above this the nav stack is restarted after a step.
NAV_RESTART_ABOVE_S = 1.0
CHECK_EVERY_S = 30.0
# Vouching for the clock to the nav stack (2026-12-04). Offline, NTP never
# syncs, and scripts/nav_service.sh held the lidar back for its whole
# 120 s wait on every restart. While the system clock is within VOUCH_WITHIN_S
# of the backend's time, this file is refreshed every VOUCH_EVERY_S; the
# script counts one refreshed in the last 60 s as a synchronised clock. Off
# by more, or the backend unknown, and the file is removed.
VOUCH_WITHIN_S = NAV_RESTART_ABOVE_S
VOUCH_EVERY_S = 5.0


def default_vouch_path() -> Path:
    """NAV_CLOCK_OK_FILE, else $XDG_STATE_HOME/roverhub/clock.ok, else
    ~/.local/state/roverhub/clock.ok -- nav_service.sh's default."""
    env = os.environ.get("NAV_CLOCK_OK_FILE", "").strip()
    if env:
        return Path(env).expanduser()
    xdg = os.environ.get("XDG_STATE_HOME", "").strip()
    return (Path(xdg) if xdg else Path.home() / ".local" / "state") / "roverhub" / "clock.ok"

NO_CAPABILITY = ("this bridge may not set the clock: its unit lacks AmbientCapabilities=CAP_SYS_TIME "
                 "(run scripts/install_clock_sync.sh on the device once)")


def has_cap_sys_time(status_path: str = "/proc/self/status") -> bool:
    """Whether this process's EFFECTIVE capabilities include CAP_SYS_TIME."""
    try:
        with open(status_path) as fh:
            for line in fh:
                if line.startswith("CapEff:"):
                    return bool(int(line.split()[1], 16) >> CAP_SYS_TIME & 1)
    except (OSError, ValueError, IndexError):
        return False
    return False


def set_realtime(epoch_s: float) -> None:
    """Step CLOCK_REALTIME. Raises PermissionError without CAP_SYS_TIME."""
    time.clock_settime(time.CLOCK_REALTIME, epoch_s)


class ClockRefused(Exception):
    """A step that was not taken. The message starts with a REJECTED_ code."""


class ClockKeeper:
    def __init__(
        self,
        offset: Callable[[], Optional[float]],
        busy: Callable[[], Optional[str]],
        restart_nav: Optional[Callable[[str], Awaitable[None]]] = None,
        can_set: Callable[[], bool] = has_cap_sys_time,
        set_clock: Callable[[float], None] = set_realtime,
        wall: Callable[[], float] = time.time,
        now_iso: Callable[[], str] = lambda: utc_now().isoformat(),
        vouch_path: Optional[Path] = None,
    ) -> None:
        """`offset`: backend time minus system time, None before a sync
        (CLOCK.offset_s). `busy`: why the robot may not have its clock stepped
        now, or None when it may. `restart_nav`: restart the nav stack after a
        step, or None when this device has none. `vouch_path`: the file that
        tells the nav stack the clock is right (`vouch`), or None for none."""
        self._offset = offset
        self._busy = busy
        self._restart_nav = restart_nav
        self._can_set = can_set
        self._set_clock = set_clock
        self._wall = wall
        self._now_iso = now_iso
        self._lock = asyncio.Lock()
        self.last_set_at: Optional[str] = None
        self.last_step_s: Optional[float] = None
        self._problem: Optional[str] = None
        self._vouch_path = vouch_path

    def vouch(self) -> bool:
        """Refresh the vouch file when the clock is within VOUCH_WITHIN_S of
        the backend's, remove it otherwise. Returns whether it vouched."""
        path = self._vouch_path
        if path is None:
            return False
        offset = self._offset()
        good = offset is not None and abs(offset) <= VOUCH_WITHIN_S
        try:
            if good:
                path.parent.mkdir(parents=True, exist_ok=True)
                tmp = path.with_name(path.name + ".tmp")
                tmp.write_text(json.dumps({"offset_s": round(offset, 3), "at": self._now_iso()}) + "\n")
                os.replace(tmp, path)
            else:
                path.unlink(missing_ok=True)
        except OSError as exc:
            logger.warning("clock: could not update %s: %s", path, exc)
            return False
        return good

    async def run_vouch(self, sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
                        every_s: float = VOUCH_EVERY_S) -> None:
        """`vouch` every `every_s`, from the start."""
        while True:
            self.vouch()
            await sleep(every_s)

    def status(self) -> dict:
        """HeartbeatPayload.clock, as a dict (an older shared/ ignores it)."""
        can = self._can_set()
        offset = self._offset()
        return {
            "offset_s": None if offset is None else round(offset, 3),
            "can_set": can,
            "problem": NO_CAPABILITY if not can else self._problem,
            "last_set_at": self.last_set_at,
            "last_step_s": self.last_step_s,
        }

    async def sync(self, above_s: float = MANUAL_STEP_ABOVE_S, why: str = "sync clock") -> dict:
        """Step the system clock to the backend's when it is off by more than
        `above_s`. Returns what was done; raises ClockRefused when it may not."""
        async with self._lock:
            offset = self._offset()
            if offset is None:
                raise ClockRefused("REJECTED_CLOCK_UNKNOWN: the bridge has not reached the backend yet, "
                                   "so it does not know the right time")
            if abs(offset) <= above_s:
                return {"stepped": False, "offset_s": round(offset, 3)}
            if not self._can_set():
                raise ClockRefused(f"REJECTED_CLOCK_NOT_PERMITTED: {NO_CAPABILITY}")
            reason = self._busy()
            if reason:
                raise ClockRefused(f"REJECTED_ROBOT_BUSY: {reason} -- the nav stack restarts after a clock "
                                   "step, so wait until it is done")
            try:
                # Read the offset and the wall clock together, at the last
                # moment: both move between here and the call by microseconds.
                offset = self._offset() or 0.0
                await asyncio.to_thread(self._set_clock, self._wall() + offset)
            except OSError as exc:
                self._problem = f"setting the clock failed: {exc}"
                raise ClockRefused(f"REJECTED_CLOCK_NOT_PERMITTED: {self._problem}") from None
            self._problem = None
            self.last_step_s = round(offset, 3)
            self.last_set_at = self._now_iso()
            logger.warning("%s: system clock stepped by %+.1f s to the backend's time", why, offset)
            self.vouch()
            nav_restarted = False
            if self._restart_nav is not None and abs(offset) > NAV_RESTART_ABOVE_S:
                try:
                    await self._restart_nav(why)
                    nav_restarted = True
                except Exception:  # noqa: BLE001 -- the step stands; say what did not happen
                    logger.exception("%s: the nav stack could not be restarted after the clock step", why)
            return {"stepped": True, "step_s": self.last_step_s, "nav_restarted": nav_restarted}

    async def run(self, sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
                  every_s: float = CHECK_EVERY_S) -> None:
        """The automatic case: step when the offset is over AUTO_STEP_ABOVE_S
        and the robot is idle. Waits quietly when it may not."""
        told = False
        while True:
            await sleep(every_s)
            offset = self._offset()
            if offset is None or abs(offset) <= AUTO_STEP_ABOVE_S:
                continue
            if not self._can_set():
                if not told:
                    logger.warning("clock: system clock is off by %+.0f s and %s", offset, NO_CAPABILITY)
                    told = True
                continue
            try:
                await self.sync(above_s=AUTO_STEP_ABOVE_S, why="clock: automatic sync")
            except ClockRefused as exc:
                logger.info("clock: not stepped yet: %s", exc)
