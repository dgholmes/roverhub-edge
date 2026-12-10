from __future__ import annotations

import asyncio
import inspect
import logging
from datetime import datetime
from typing import Awaitable, Callable, Optional

from clock import utc_now
from config import BridgeConfig
from dobot_adapter import DobotAdapter, RobotLinkDown
from shared.schemas.telemetry import TelemetryFrame, TelemetrySnapshot
from state_machine import (
    GESTURE_SDK_STATES, DriveGait, compute_abstract_state, is_listed_sdk_state,
)

logger = logging.getLogger("robot_bridge.telemetry_reader")

FrameHandler = Callable[[TelemetryFrame], Awaitable[None]]
# (sdk_state, abstract_state, gait, robot_type)
StateChangeHandler = Callable[[str, str, str, str], Awaitable[None]]
Clock = Callable[[], datetime]


def _default_clock() -> datetime:
    return utc_now()


class TelemetryReader:
    """Polls dobot_adapter at config.telemetry_poll_hz, classifies gRPC
    freshness, emits TelemetryFrame objects to on_frame, and (if
    on_state_change is provided) derives the abstract state from the same
    poll and reports it whenever it changes. If a poll fails, the last
    known snapshot is reused and freshness degrades based on elapsed time
    -- no frame is emitted until the first success."""

    def __init__(
        self,
        adapter: DobotAdapter,
        config: BridgeConfig,
        on_frame: FrameHandler,
        clock: Clock = _default_clock,
        on_state_change: Optional[StateChangeHandler] = None,
        estop_active_provider: Callable[[], bool] = lambda: False,
        # True while the mission executor drives the robot (not while a run is
        # paused: then an operator is driving). A walking robot then reads
        # AUTO_MISSION rather than MANUAL/ASSISTED.
        mission_active_provider: Callable[[], bool] = lambda: False,
        # Called once per poll the robot actually answered, after its frame and
        # state change are handled. A failed poll still emits a frame from the
        # last snapshot, so this is the only signal that the picture is current
        # (main stamps _LatestState with it; nav refuses a stale one).
        on_poll_success: Optional[Callable[[], None]] = None,
        # The published gait (state_machine.DriveGait). main.py passes the one
        # CommandSender resolves DRIVE with, so the console's gait picker shows
        # the gait the next drive will use.
        drive_gait: Optional[DriveGait] = None,
    ):
        self._adapter = adapter
        self._drive_gait = drive_gait if drive_gait is not None else DriveGait()
        self._config = config
        self._on_frame = on_frame
        self._clock = clock
        self._on_state_change = on_state_change
        self._estop_active_provider = estop_active_provider
        self._mission_active_provider = mission_active_provider
        self._on_poll_success = on_poll_success
        self._last_snapshot: Optional[TelemetrySnapshot] = None
        self._last_received_at: Optional[float] = None
        self._last_abstract_state: Optional[str] = None
        self._last_sdk_state: Optional[str] = None
        self._last_mission_active = False
        self._warned_unlisted_motions: set[str] = set()
        self._running = False
        self._consecutive_poll_failures = 0
        # Roughly one summary line per 30s of continuous failure at the default
        # 10Hz poll rate -- frequent enough to show the outage is ongoing,
        # sparse enough not to flood the journal.
        self._failure_log_every = max(1, int(config.telemetry_poll_hz * 30))

    async def run_forever(self) -> None:
        self._running = True
        period_s = 1.0 / self._config.telemetry_poll_hz
        while self._running:
            await self.poll_once()
            await asyncio.sleep(period_s)

    def stop(self) -> None:
        self._running = False

    @property
    def last_snapshot(self) -> Optional[TelemetrySnapshot]:
        """The newest poll's snapshot (the stairs controller's odometry)."""
        return self._last_snapshot

    async def poll_once(self) -> None:
        now_ts = self._clock().timestamp()
        answered = False
        try:
            self._last_snapshot = await self._adapter.get_telemetry_snapshot()
            self._last_received_at = now_ts
            self._note_poll_success()
            answered = True
        except Exception as exc:
            self._note_poll_failure(exc)

        if self._last_snapshot is None:
            return

        frame = TelemetryFrame(
            robot_id=self._config.robot_id,
            site_id=self._config.site_id,
            robot_type=self._last_snapshot.robot_type,
            pos_body=self._last_snapshot.pos_body,
            vel_body=self._last_snapshot.vel_body,
            acc_body=self._last_snapshot.acc_body,
            omega_body=self._last_snapshot.omega_body,
            ori_body=self._last_snapshot.ori_body,
            jpos_leg=self._last_snapshot.jpos_leg,
            jvel_leg=self._last_snapshot.jvel_leg,
            jtau_leg=self._last_snapshot.jtau_leg,
            grf_left=self._last_snapshot.grf_left,
            grf_right=self._last_snapshot.grf_right,
            speed_ratio=self._last_snapshot.current_speed_ratio,
            battery_percent=self._last_snapshot.battery_percent,
            obstacle_avoidance_enabled=self._last_snapshot.obstacle_avoidance_enabled,
            grpc_freshness=self._classify_freshness(now_ts),
            captured_at=self._last_snapshot.captured_at,
        )
        result = self._on_frame(frame)
        if inspect.isawaitable(result):
            await result

        if self._on_state_change is not None:
            reported_motions = self._adapter.reported_motions
            self._warn_if_unlisted_motion(self._last_snapshot.current_state, reported_motions)
            changed = self.refresh_abstract_state()
            if changed is not None:
                await self._on_state_change(*changed)

        if answered and self._on_poll_success is not None:
            self._on_poll_success()

    def refresh_abstract_state(self) -> Optional[tuple[str, str, str, str]]:
        """Recompute the abstract state from the latest SDK snapshot and the
        bridge-local context, and record it as published. Returns the
        on_state_change arguments if sdk or abstract state changed, else None.

        Synchronous so the mission executor's on_change can call it the moment a
        run starts, pauses, resumes or ends: the abstract state depends on
        `mission_active`, and the SDK state does not change when that does, so
        waiting for the next sdk_state change left the console showing the
        previous run state (ASSISTED/STAND during a run, 2026-10-30). The poll
        loop uses this same path, so the two can never disagree and flap.
        """
        snapshot = self._last_snapshot
        if snapshot is None:
            return None
        sdk_state = snapshot.current_state
        mission_active = self._mission_active_provider()
        abstract_state = compute_abstract_state(
            sdk_state=sdk_state,
            estop_active=self._estop_active_provider(),
            obstacle_avoidance_enabled=snapshot.obstacle_avoidance_enabled,
            mission_active=mission_active,
            reported_motions=self._adapter.reported_motions,
        )
        # A gesture keeps the abstract state it started from -- see
        # state_machine.GESTURE_SDK_STATES. E-Stop and FAULT still win. Not
        # across a mission start/pause/end: the state it started from belongs
        # to the other side of that change.
        if (
            sdk_state in GESTURE_SDK_STATES
            and abstract_state not in ("E_STOP", "FAULT")
            and self._last_abstract_state not in (None, "E_STOP", "FAULT")
            and mission_active == self._last_mission_active
        ):
            abstract_state = self._last_abstract_state
        self._last_mission_active = mission_active
        # Published when EITHER changes. Only the abstract state used to
        # count, so walk -> wave -> walk (all MANUAL) never reached the
        # console: it kept showing the gesture after the robot had finished,
        # the gesture card never closed, and its Stop re-sent the gesture
        # and started it again (2026-10-29).
        if abstract_state == self._last_abstract_state and sdk_state == self._last_sdk_state:
            return None
        self._last_abstract_state = abstract_state
        self._last_sdk_state = sdk_state
        return (
            sdk_state, abstract_state,
            self._drive_gait.observe(sdk_state, snapshot.robot_type), snapshot.robot_type,
        )

    def _warn_if_unlisted_motion(self, sdk_state: str, reported_motions: frozenset[str]) -> None:
        """Say so, once per state, when a motion is only recognised because the
        robot reported it. It is handled correctly either way; the warning is how
        a firmware update that added motions becomes visible in the journal."""
        if (
            sdk_state in reported_motions
            and not is_listed_sdk_state(sdk_state)
            and sdk_state not in self._warned_unlisted_motions
        ):
            self._warned_unlisted_motions.add(sdk_state)
            logger.warning(
                "sdk_state %r is not in ACTIVE_MOTION_SDK_STATES but the robot reports it "
                "in get_motions(); treating it as an active motion. Firmware has likely "
                "added it -- add it to state_machine.py.", sdk_state,
            )

    def _note_poll_failure(self, exc: Exception) -> None:
        """Log a polling outage once, not once per poll.

        A powered-off robot fails every poll, and at telemetry_poll_hz (10Hz by
        default) `logger.exception` here emitted ten full gRPC tracebacks per
        second -- enough to bury every other line in the journal and churn the
        disk during any extended outage. The first failure carries the full
        traceback (that's the diagnostic one); subsequent consecutive failures
        are counted and reported periodically as a single line.
        """
        self._consecutive_poll_failures += 1
        if self._consecutive_poll_failures == 1 and isinstance(exc, RobotLinkDown):
            # Refused without asking the robot (robot_link.py logged why). The
            # poll goes on at its rate; each one is free until the link is up.
            logger.warning("telemetry poll: %s; reusing last known snapshot if any", exc)
            return
        if self._consecutive_poll_failures == 1:
            logger.exception("telemetry poll failed; reusing last known snapshot if any")
            return
        if self._consecutive_poll_failures % self._failure_log_every == 0:
            logger.warning(
                "telemetry poll still failing (%d consecutive): %s",
                self._consecutive_poll_failures, exc,
            )

    def _note_poll_success(self) -> None:
        if self._consecutive_poll_failures:
            logger.info(
                "telemetry poll recovered after %d consecutive failures",
                self._consecutive_poll_failures,
            )
            self._consecutive_poll_failures = 0

    def _classify_freshness(self, now_ts: float) -> str:
        if self._last_received_at is None:
            return "missing"
        age = now_ts - self._last_received_at
        return "live" if age <= self._config.stale_telemetry_threshold_s else "stale"
