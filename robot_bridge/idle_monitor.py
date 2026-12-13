from __future__ import annotations

import asyncio
import logging
import time
import uuid
from typing import Callable, Optional

from clock import utc_now
from config import BridgeConfig
from dobot_adapter import DobotAdapter
from idle_setting import IdleTimeout
from shared.schemas.events import TimelineEvent
from shared.schemas.robot_capabilities import capabilities_for
from state_machine import PASSIVE_SDK_STATES

logger = logging.getLogger("robot_bridge.idle_monitor")

Clock = Callable[[], float]
EventHandler = Callable[[TimelineEvent], None]

CHECK_INTERVAL_S = 5.0


class IdleMonitor:
    """Lowers the robot after a period with no operator commands.

    Lives on the bridge rather than in the browser so it still fires when the
    operator closes the tab or the uplink drops -- precisely when an unattended,
    energised robot matters most. The cloud cannot be relied on for a safety
    behaviour (CLAUDE.md: the edge bridge is the sole authority for safety
    interlocks).

    Targets `ready` (缓慢趴下, a slow controlled lie-down), so the robot lowers
    itself rather than dropping from wherever it happens to be standing, and
    stops there with the motors still energised. It used to go on to `passive`
    (被动模式, motors off); that is the robot's E-Stop state, and the SDK cannot
    bring a robot back out of it (safety_manager.PASSIVE_LOCKED_COMMAND_TYPES),
    so an idle robot was being stranded until someone fetched the remote.

    Fires at most once per idle period; `record_command()` re-arms it.

    How long is `timeout` (idle_setting.IdleTimeout), read on every tick: the
    operator's SET_IDLE_TIMEOUT, else IDLE_PASSIVE_TIMEOUT_S from .env. Without
    one it is the config's value, fixed. 0 is never.
    """

    def __init__(
        self,
        adapter: DobotAdapter,
        config: BridgeConfig,
        clock: Clock = time.monotonic,
        on_event: Optional[EventHandler] = None,
        estop_active_provider: Callable[[], bool] = lambda: False,
        mission_active_provider: Callable[[], bool] = lambda: False,
        on_release_control: Callable[[], None] = lambda: None,
        on_idle_while_down: Callable[[], None] = lambda: None,
        timeout: Optional[IdleTimeout] = None,
    ):
        self._adapter = adapter
        self._config = config
        self._timeout = timeout if timeout is not None else IdleTimeout(config.idle_passive_timeout_s)
        self._clock = clock
        self._on_event = on_event
        self._estop_active_provider = estop_active_provider
        self._mission_active_provider = mission_active_provider
        self._on_release_control = on_release_control
        # Called once when the timeout elapses with the robot already down, so
        # nothing is powered down and control is not released. A mission run
        # left paused (a release without resume_run, e.g. the console's
        # deadman) still has to end then: on a wheel robot that release lands
        # in `ready`, so the power-down branch below never runs (final review
        # C2, spec 6.4).
        self._on_idle_while_down = on_idle_while_down
        self._last_command_at = clock()
        self._fired = False
        self._running = False

    def record_command(self) -> None:
        """Called for every inbound command. Re-arms the timer."""
        self._last_command_at = self._clock()
        self._fired = False

    @property
    def timeout_s(self) -> float:
        return self._timeout.seconds

    def set_timeout_s(self, seconds: int) -> None:
        """SET_IDLE_TIMEOUT, applied at once. Re-arms the idle clock: counting
        from the change, a shorter time never fires on the next tick because
        the robot had already been idle longer than it."""
        self._timeout.set(seconds)
        self.record_command()

    def prime(self, idle_for_s: float) -> None:
        """Start as if the last command arrived `idle_for_s` ago. A restarted
        bridge that restored an operator's hold (bridge_state.py) calls it, so
        idle power-down releases that hold when it would have released it had
        the bridge never stopped -- never later."""
        self._last_command_at = self._clock() - max(0.0, idle_for_s)
        self._fired = False

    async def check_once(self) -> bool:
        """Returns True only if this call actually powered the robot down."""
        timeout = self._timeout.seconds
        if timeout <= 0:
            return False
        # A running mission owns the robot's motion and must not be interrupted
        # by an idle timer. It also counts as activity: mission steps never pass
        # through record_command(), so without re-arming here a run longer than
        # the timeout would end with the robot lowered within one check of
        # finishing (spec 6.5: it is left where the program left it). Idle
        # therefore counts from when mission activity ends.
        if self._mission_active_provider():
            self.record_command()
            return False
        if self._fired:
            return False
        if self._clock() - self._last_command_at < timeout:
            return False
        # E-Stop has already halted the robot and `passive` is E-Stop's own SDK
        # target, so the robot is never touched here. But a mission run the
        # E-Stop paused still has to end once idle has elapsed (2026-12-10):
        # before, idle did nothing at all under the latch, so a run E-Stopped
        # with nobody there to press Release -- a scheduled, unattended one --
        # stayed paused for good (its running-time cap counts running time
        # only), held the robot busy for every later patrol, and its
        # occurrence never got an outcome. Ending a paused run never moves the
        # robot (MissionExecutor.abort); idle counts from the ESTOP itself,
        # which is a command. Once per idle period, as below.
        if self._estop_active_provider():
            self._fired = True
            try:
                self._on_idle_while_down()
            except Exception:
                logger.exception("idle-while-down handler failed under the E-Stop latch")
            return False

        try:
            sdk_state = await self._adapter.get_sdk_state()
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            logger.exception("idle check could not read robot state; skipping this tick")
            return False

        # Already down. Mark fired so this doesn't re-check every tick, but
        # don't emit an event -- nothing happened.
        if sdk_state in PASSIVE_SDK_STATES:
            self._fired = True
            try:
                self._on_idle_while_down()
            except Exception:
                logger.exception("idle-while-down handler failed")
            return False

        caps = capabilities_for(robot_type)
        try:
            await self._adapter.set_state(caps.safe_stop_state)
        except Exception:
            logger.exception("idle power-down failed")
            return False

        self._fired = True
        # Hand teleop authority back. Ownership is enforced edge-side now
        # (safety_manager.control_owner), so an operator who simply closed the
        # browser tab would otherwise hold the robot locked indefinitely -- the
        # robot would be de-energised AND uncommandable by anyone else.
        # See docs/audit/2026-08-12-prd-vs-sdk-direction-audit.md F5.
        self._on_release_control()
        logger.info("idle power-down after %.0fs without a command", timeout)
        if self._on_event is not None:
            # Surfaced on the operator timeline rather than done silently -- a
            # robot that de-energised itself must be explicable after the fact.
            self._on_event(TimelineEvent(
                event_id=str(uuid.uuid4()),
                source="edge",
                severity="warning",
                message=(
                    f"Idle for {int(timeout)}s - robot lowered and motors "
                    "de-energised automatically."
                ),
                ts=utc_now().isoformat(),
            ))
        return True

    async def run_forever(self) -> None:
        self._running = True
        while self._running:
            await self.check_once()
            await asyncio.sleep(CHECK_INTERVAL_S)

    def stop(self) -> None:
        self._running = False
