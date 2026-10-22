from __future__ import annotations

import asyncio
import logging
from typing import Optional

from dobot_adapter import DobotAdapter

logger = logging.getLogger("robot_bridge.status_lights")

# Abstract states that take over the leg lights. Everything else hands them back
# to the robot's own logic rather than painting a "normal" colour of ours, so
# the robot's built-in indications (charging, low battery, ...) still show
# whenever nothing is wrong.
STATUS_COLOURS: dict[str, tuple[int, int, int]] = {
    "E_STOP": (255, 0, 0),
    "FAULT": (255, 140, 0),
}

_UNSET = object()


class StatusLights:
    """Shows E-Stop and FAULT on the robot's leg lights.

    Best effort and never in the way: `update()` only records the wanted colour
    and returns, and a single worker task applies the latest one. So a slow or
    failing LED RPC cannot delay the state publish (or E-Stop) that triggered it,
    and a burst of transitions collapses to the last one instead of replaying
    stale colours in whatever order the tasks happened to run.
    """

    def __init__(self, adapter: DobotAdapter, enabled: bool = True):
        self._adapter = adapter
        self._enabled = enabled
        self._wanted: Optional[tuple[int, int, int]] = None
        self._has_wanted = False
        # What the robot was last successfully told. _UNSET until the first
        # success, so the first state always applies -- which also clears any
        # red left on the legs by a bridge that died mid-E-Stop.
        self._applied: object = _UNSET
        self._worker: Optional[asyncio.Task] = None
        self._failures = 0

    def update(self, abstract_state: str) -> None:
        if not self._enabled:
            return
        self._wanted = STATUS_COLOURS.get(abstract_state)
        self._has_wanted = True
        if self._worker is None or self._worker.done():
            self._worker = asyncio.get_running_loop().create_task(self._drain())

    async def _drain(self) -> None:
        while self._has_wanted and self._wanted != self._applied:
            wanted = self._wanted
            try:
                if wanted is None:
                    await self._adapter.release_leg_lights()
                else:
                    await self._adapter.set_leg_lights(*wanted)
            except Exception as exc:
                # Not retried in a loop: an LED that will not light is not worth
                # hammering the robot for. The next state change tries again.
                self._failures += 1
                if self._failures == 1:
                    logger.warning("status lights: could not set leg lights: %s", exc)
                else:
                    logger.debug("status lights: still failing (%d): %s", self._failures, exc)
                return
            self._applied = wanted
            self._failures = 0

    async def wait_idle(self) -> None:
        """Tests only: wait for the worker to finish."""
        if self._worker is not None:
            await self._worker
