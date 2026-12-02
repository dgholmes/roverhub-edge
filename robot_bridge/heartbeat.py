from __future__ import annotations

import asyncio
import inspect
import logging
from typing import Awaitable, Callable, Optional

from clock import utc_now
from config import BridgeConfig
from dobot_adapter import DobotAdapter, RobotLinkDown
from shared.schemas.bridge_status import HeartbeatPayload

logger = logging.getLogger("robot_bridge.heartbeat")

HeartbeatHandler = Callable[[HeartbeatPayload], Awaitable[None]]
# Returns an EdgeHostMetrics-shaped dict (host_info.HostInfoCollector.
# sample_metrics). A dict, not the model, so this module needs no shared/
# symbol newer than 0.0.8 -- see host_info.py.
HostMetricsProvider = Callable[[], Optional[dict]]

# One summary line per ~minute of continuous failure at the default 5s
# heartbeat interval.
_FAILURE_LOG_EVERY = 12


class HeartbeatSender:
    """Periodically reports bridge + connection health to the cloud on the
    heartbeat topic (docs/04-edge-bridge.md SS3.10). dds_connected reflects
    adapter.dds_connected -- real once low_level_enabled is on and at least
    one rt/lower/state message has arrived; always False on gRPC-only
    hosts, since there's nothing else that would ever set it."""

    def __init__(
        self,
        adapter: DobotAdapter,
        config: BridgeConfig,
        on_heartbeat: HeartbeatHandler,
        host_metrics_provider: Optional[HostMetricsProvider] = None,
        # True while the mission executor drives the robot (main.py wires it to
        # MissionExecutor.executing). Paused runs report False.
        mission_active_provider: Callable[[], bool] = lambda: False,
        # Whether the broker connection is up right now (main wires it to
        # ConnectionManager.cloud_connected). It used to be a hardcoded True.
        # A heartbeat built while it is False is dropped by paho (QoS 0), so
        # the cloud never reads False here; the honest value is for everything
        # on this side that reads the payload, and for the first heartbeat
        # after a reconnect, which must not claim the link never went away.
        cloud_connected_provider: Callable[[], bool] = lambda: True,
        # The device's system clock (clock_setter.ClockKeeper.status, 0.0.40).
        clock_provider: Optional[Callable[[], dict]] = None,
    ):
        self._adapter = adapter
        self._config = config
        self._on_heartbeat = on_heartbeat
        self._host_metrics_provider = host_metrics_provider
        self._mission_active_provider = mission_active_provider
        self._cloud_connected_provider = cloud_connected_provider
        self._clock_provider = clock_provider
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
            if self._consecutive_failures == 1 and isinstance(exc, RobotLinkDown):
                # robot_link.py already logged why; a traceback adds nothing.
                logger.warning("heartbeat: %s; reporting sdk_connected=False", exc)
            elif self._consecutive_failures == 1:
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

        host_metrics = await self._sample_host_metrics()

        # host_metrics goes in as a dict. Against shared >= 0.0.9 it validates
        # into EdgeHostMetrics; against an older shared/ it is an unknown kwarg
        # that pydantic ignores, so a lagging device loses only this field.
        payload = HeartbeatPayload(
            bridge_id=self._config.bridge_id,
            robot_id=self._config.robot_id,
            site_id=self._config.site_id,
            timestamp=utc_now().isoformat(),
            sdk_connected=sdk_connected,
            dds_connected=self._adapter.dds_connected,
            cloud_connected=bool(self._cloud_connected_provider()),
            battery_pct=battery_pct,
            mission_active=self._mission_active_provider(),
            available_motions=available_motions,
            host_metrics=host_metrics,
            clock=self._clock_status(),
        )
        result = self._on_heartbeat(payload)
        if inspect.isawaitable(result):
            await result

    def _clock_status(self) -> Optional[dict]:
        """Never raises, like host metrics. A dict: against a shared/ older
        than 0.0.40 it is an unknown kwarg pydantic ignores."""
        if self._clock_provider is None:
            return None
        try:
            return self._clock_provider()
        except Exception:
            logger.warning("heartbeat: clock status failed", exc_info=True)
            return None

    async def _sample_host_metrics(self) -> Optional[dict]:
        """Never raises: a host-metrics failure costs that field, not the
        heartbeat -- a missing heartbeat is how the cloud decides the bridge is
        gone. Offloaded because it reads files, even though they are /proc."""
        if self._host_metrics_provider is None:
            return None
        try:
            return await asyncio.to_thread(self._host_metrics_provider)
        except Exception:
            logger.warning("heartbeat: host metrics sampling failed", exc_info=True)
            return None
