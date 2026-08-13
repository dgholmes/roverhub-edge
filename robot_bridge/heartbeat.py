from __future__ import annotations

import asyncio
import inspect
import logging
from datetime import datetime, timezone
from typing import Awaitable, Callable

from config import BridgeConfig
from dobot_adapter import DobotAdapter
from shared.schemas.bridge_status import HeartbeatPayload

logger = logging.getLogger("robot_bridge.heartbeat")

HeartbeatHandler = Callable[[HeartbeatPayload], Awaitable[None]]

# One summary line per ~minute of continuous failure at the default 5s
# heartbeat interval.
_FAILURE_LOG_EVERY = 12


class HeartbeatSender:
    """Periodically reports bridge + connection health to the cloud on the
    heartbeat topic (docs/04-edge-bridge.md SS3.10). dds_connected reflects
    adapter.dds_connected -- real once low_level_enabled is on and at least
    one rt/lower/state message has arrived; always False on gRPC-only
    hosts, since there's nothing else that would ever set it."""

    def __init__(self, adapter: DobotAdapter, config: BridgeConfig, on_heartbeat: HeartbeatHandler):
        self._adapter = adapter
        self._config = config
        self._on_heartbeat = on_heartbeat
        self._running = False
        self._consecutive_failures = 0

    async def run_forever(self) -> None:
        self._running = True
        while self._running:
            await self.send_once()
            await asyncio.sleep(self._config.heartbeat_interval_s)

    def stop(self) -> None:
        self._running = False

    async def send_once(self) -> None:
        try:
            await self._adapter.get_sdk_state()
            snapshot = await self._adapter.get_telemetry_snapshot()
            sdk_connected = True
            battery_pct = snapshot.battery_percent
            if self._consecutive_failures:
                logger.info(
                    "heartbeat: robot reachable again after %d consecutive failures",
                    self._consecutive_failures,
                )
                self._consecutive_failures = 0
        except Exception as exc:
            # Log the outage once, not once per tick. A powered-off robot fails
            # every heartbeat, and `logger.exception` here wrote a full gRPC
            # traceback every heartbeat_interval_s -- roughly 1MB of journal per
            # hour of downtime, which is what buried the useful lines during a
            # real 49-minute outage. Same treatment as telemetry_reader's poll
            # loop; the first failure keeps its traceback because that's the
            # diagnostic one.
            self._consecutive_failures += 1
            if self._consecutive_failures == 1:
                logger.exception("heartbeat: adapter call failed, reporting sdk_connected=False")
            elif self._consecutive_failures % _FAILURE_LOG_EVERY == 0:
                logger.warning(
                    "heartbeat: robot still unreachable (%d consecutive): %s",
                    self._consecutive_failures, exc,
                )
            sdk_connected = False
            # None, not 0.0. An unreachable robot tells us nothing about its
            # battery, and a fabricated zero is indistinguishable from a real
            # flat battery to the UI and to safety_manager -- the same lie audit
            # F1 removed from the telemetry path.
            battery_pct = None

        try:
            available_motions = await self._adapter.get_motions()
        except Exception:
            available_motions = []

        payload = HeartbeatPayload(
            bridge_id=self._config.bridge_id,
            robot_id=self._config.robot_id,
            site_id=self._config.site_id,
            timestamp=datetime.now(timezone.utc).isoformat(),
            sdk_connected=sdk_connected,
            dds_connected=self._adapter.dds_connected,
            cloud_connected=True,
            battery_pct=battery_pct,
            mission_active=False,
            available_motions=available_motions,
        )
        result = self._on_heartbeat(payload)
        if inspect.isawaitable(result):
            await result
