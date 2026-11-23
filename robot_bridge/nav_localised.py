"""Whether nav is localised on its map now: BridgeRegistration.nav_localised
(schema 0.0.29), the map checklist's "robot placed" row.

A stale "placed" is worse than none: the console would show green for a robot
AMCL no longer knows the position of. So the value is True only after a
placement the lidar vouched for, and goes False on anything that may have
lost the pose:

  True    a RESET_POSITION whose locate outcome is `confirmed` or `corrected`
          on the map the robot still runs (command_sender);
  False   at start (AMCL starts with no pose, and a pose pose_memory puts
          back is not a placement anyone vouched for);
          a RESET_POSITION the lidar could not confirm;
          "Use this map" (USE_NAV_MAP: a new map, AMCL restarted);
          the nav stack restarting for any reason -- the unit's MainPID seen
          to change (a crash, a clock-jump restart, a restart by hand or by
          USE_NAV_MAP), polled every NAV_SERVICE_POLL_S (`watch`);
          a survey taking the lidar, and a survey ending -- giving it back
          (nav_service.sh stops and restarts the driver and the stack inside
          the same main process, so the MainPID does not show it).

None without nav: the registration then says nothing either way.

Stdlib only.
"""
from __future__ import annotations

import asyncio
import logging
from typing import Callable, Optional

logger = logging.getLogger("robot_bridge.nav_localised")

# How often the nav unit's MainPID is read (one `systemctl show`).
NAV_SERVICE_POLL_S = 5.0

# survey_controller.LIDAR_HELD_STATES, copied so this module imports nothing
# that needs a recent shared/ (tests keep the two equal).
SURVEY_LIDAR_HELD_STATES = frozenset({"starting", "recording", "saving"})


class NavLocalised:
    """The value and every rule above. `on_change(value)` is called (on the
    loop) whenever it changes; main stores it in the registration and sends
    that again."""

    def __init__(self, enabled: bool, on_change: Callable[[Optional[bool]], None]) -> None:
        self.value: Optional[bool] = False if enabled else None
        self._on_change = on_change
        self._survey_held = False
        self._pid: Optional[int] = None

    def set(self, localised: bool, why: str = "") -> None:
        if self.value is None or self.value == bool(localised):
            return
        self.value = bool(localised)
        logger.info("nav is %s localised%s", "now" if self.value else "no longer", f" ({why})" if why else "")
        try:
            self._on_change(self.value)
        except Exception:  # noqa: BLE001 -- telling must never break the caller
            logger.exception("publishing nav_localised failed")

    def survey_state(self, state: str) -> None:
        """Each survey/status state: taking the lidar and giving it back both
        restart the nav stack's localisation."""
        held = state in SURVEY_LIDAR_HELD_STATES
        if held != self._survey_held:
            self._survey_held = held
            self.set(False, "a survey took the lidar" if held else "a survey ended and gave the lidar back")

    def nav_service_pid(self, pid: int) -> None:
        """One reading of the nav unit's MainPID (0: no main process)."""
        if self._pid is not None and pid != self._pid:
            self.set(False, f"the nav stack restarted (main process {self._pid} -> {pid or 'none'})")
        self._pid = pid

    async def watch(self, system, stop: asyncio.Event, poll_s: Optional[float] = None) -> None:
        """Read the nav unit's MainPID every `poll_s` until `stop`. Nothing on
        a device where the unit is not installed (logged once)."""
        problem = await asyncio.to_thread(system.installed)
        if problem is not None:
            logger.info("not watching the nav stack for restarts: %s", problem)
            return
        interval = NAV_SERVICE_POLL_S if poll_s is None else poll_s
        while not stop.is_set():
            try:
                self.nav_service_pid(await asyncio.to_thread(system.main_pid))
            except Exception:  # noqa: BLE001 -- a watcher must not end the bridge
                logger.exception("reading the nav stack's main process failed")
            try:
                await asyncio.wait_for(stop.wait(), timeout=interval)
            except asyncio.TimeoutError:
                pass
