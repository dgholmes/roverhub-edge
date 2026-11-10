"""Position reporting with a swappable estimator.

The bridge reports `pos_body`, which integrates from robot power-on. That is
the `odom` frame. Missions, zones and dock coordinates live in a per-site `map`
frame that must survive a power cycle, and `MapOdomTransform` relates the two.

Swapping what *estimates* that transform -- an operator reset today, SLAM at
R1, GPS at R2 -- is the entire dead-reckoning -> SLAM migration, which is why
this module exists before mission_executor.py
(docs/09-ros2-slam-nav2-plan.md S5.2).

Spec: docs/superpowers/specs/2026-09-15-position-seam-and-mission-contracts-design.md
"""
from __future__ import annotations

import logging
import math
from datetime import datetime, timedelta, timezone
from typing import Any, Callable, Optional, Protocol, Tuple, runtime_checkable

from shared.schemas.maps import MapOdomTransform
from shared.schemas.robot_state import (
    PositionProviderKind,
    PositionQuality,
    RobotPosition,
)
from shared.schemas.telemetry import TelemetryFrame

logger = logging.getLogger("robot_bridge.position_provider")

Clock = Callable[[], datetime]


def _default_clock() -> datetime:
    return datetime.now(timezone.utc)


def compose_map_pose(
    transform: Optional[MapOdomTransform],
    x_m: float,
    y_m: float,
    heading_deg: float,
) -> Tuple[float, float, float]:
    """Apply `map <- odom` to an odom-frame pose.

    A None transform means identity -- map and odom coincide. Representing
    "unset" as None rather than a zeroed MapOdomTransform avoids fabricating a
    `set_by` and a `set_at` for a transform nobody established.

    Rotation is applied to the odom translation first, then the offset is
    added. The reverse order gives a different (wrong) result whenever both are
    non-zero.
    """
    if transform is None:
        return x_m, y_m, heading_deg % 360.0

    radians = math.radians(transform.dyaw_deg)
    cos_r, sin_r = math.cos(radians), math.sin(radians)
    return (
        transform.dx_m + x_m * cos_r - y_m * sin_r,
        transform.dy_m + x_m * sin_r + y_m * cos_r,
        (heading_deg + transform.dyaw_deg) % 360.0,
    )


@runtime_checkable
class PositionProvider(Protocol):
    """docs/04-edge-bridge.md §7. `get_source()` in that document is named
    `get_provider()` here, matching the wire field it reports.

    `@runtime_checkable` so `isinstance(x, PositionProvider)` can verify a
    concrete class still implements every method here -- nothing else would
    catch a renamed or dropped method, since no mypy runs anywhere in this
    project. That only checks method *presence*, not signatures, which is
    exactly the drift worth catching.

    `update()` is the method every implementation must have but the original
    version of this Protocol omitted, even though it is the one `main.py`
    actually calls on every telemetry frame. Its call site,
    `TelemetryReader`'s `on_frame` handler, is unguarded -- it does not catch
    exceptions from the handler it invokes, and it runs on the 10 Hz
    telemetry poll. So every implementation of `update()`, including any
    future `SlamPositionProvider`, MUST NOT block and MUST NOT raise: a raise
    here kills the telemetry task while the rest of the bridge (and its
    heartbeat) keeps running, which is a much more confusing failure than a
    stopped bridge.
    """

    def get_position(self) -> RobotPosition: ...
    def get_provider(self) -> PositionProviderKind: ...
    def update(self, frame: TelemetryFrame) -> None: ...
    def set_map_origin(self, transform: MapOdomTransform) -> None: ...
    def reset_origin(self) -> None: ...


class DeadReckoningPositionProvider:
    """MVP implementation: `pos_body` through the map<-odom transform.

    It is **fed** frames via update() from main.py's existing on_frame handler
    and never polls dobot_adapter itself. Polling would double the gRPC load on
    a path where every SDK call is synchronous and blocking it once already
    made every command hang at "Sending..." (see CLAUDE.md on offloading via
    DobotAdapter._call).

    get_position() does no I/O, so safety_manager and command_sender can call
    it without awaiting.
    """

    def __init__(self, clock: Clock = _default_clock):
        self._clock = clock
        self._transform: Optional[MapOdomTransform] = None
        self._last_frame: Optional[TelemetryFrame] = None

    def update(self, frame: TelemetryFrame) -> None:
        self._last_frame = frame

    def get_provider(self) -> PositionProviderKind:
        return "dead_reckoning"

    def get_position(self) -> RobotPosition:
        if self._last_frame is None:
            # quality="lost", NOT self._quality() ("estimated"). `quality`
            # exists so an untrustworthy provider can say so -- and a
            # never-initialised provider reporting a fabricated (0, 0, 0deg)
            # origin as "estimated" is exactly the case that matters most:
            # a gate that reads `quality` would wrongly accept it. "lost" is
            # not a fourth state; before the first frame and after losing
            # lock both mean "don't trust this", so they share the value.
            return RobotPosition(
                x_m=0.0, y_m=0.0, z_m=0.0, heading_deg=0.0,
                provider="dead_reckoning", quality="lost",
                accuracy_m=None, freshness="missing",
                updated_at=self._clock().isoformat(),
            )

        frame = self._last_frame
        x_m, y_m, heading_deg = compose_map_pose(
            self._transform,
            frame.pos_body[0], frame.pos_body[1],
            self._heading_deg(frame),
        )
        return RobotPosition(
            x_m=x_m, y_m=y_m, z_m=frame.pos_body[2], heading_deg=heading_deg,
            provider="dead_reckoning", quality=self._quality(),
            # Never fabricated: no covariance from the SDK, and drift has never
            # been characterised.
            accuracy_m=None,
            freshness=frame.grpc_freshness,
            updated_at=frame.captured_at,
        )

    def set_map_origin(self, transform: MapOdomTransform) -> None:
        self._transform = transform

    def place(self, x_m: float, y_m: float, heading_deg: float) -> bool:
        """The robot is standing at (x_m, y_m), facing heading_deg, on the map:
        RESET_POSITION on a bridge without nav (Task 8).

        Sets the map<-odom transform that sends the current odom pose there, so
        every later frame moves from that point. False, changing nothing, when
        no frame has arrived: there is no odom pose to anchor, and the
        transform would place a fictional one.
        """
        if self._last_frame is None:
            return False
        frame = self._last_frame
        dyaw_deg = (heading_deg - self._heading_deg(frame)) % 360.0
        radians = math.radians(dyaw_deg)
        cos_r, sin_r = math.cos(radians), math.sin(radians)
        ox, oy = frame.pos_body[0], frame.pos_body[1]
        self._transform = MapOdomTransform(
            dx_m=x_m - (ox * cos_r - oy * sin_r),
            dy_m=y_m - (ox * sin_r + oy * cos_r),
            dyaw_deg=dyaw_deg,
            set_by="operator",
            set_at=self._clock().isoformat(),
        )
        return True

    def reset_origin(self) -> None:
        """Make the current pose read as map-frame (0, 0, 0°).

        A no-op if no frame has arrived: there is no current pose to anchor to,
        and inventing one would silently place the robot at a fictional origin.
        """
        if self._last_frame is None:
            return

        frame = self._last_frame
        dyaw_deg = (-self._heading_deg(frame)) % 360.0
        radians = math.radians(dyaw_deg)
        cos_r, sin_r = math.cos(radians), math.sin(radians)
        x_m, y_m = frame.pos_body[0], frame.pos_body[1]
        self._transform = MapOdomTransform(
            dx_m=-(x_m * cos_r - y_m * sin_r),
            dy_m=-(x_m * sin_r + y_m * cos_r),
            dyaw_deg=dyaw_deg,
            set_by="operator",
            set_at=self._clock().isoformat(),
        )

    def _quality(self) -> PositionQuality:
        # Dead reckoning is never "localized": it has no absolute reference and
        # its error grows without bound. A SLAM provider is what earns that.
        return "estimated"

    @staticmethod
    def _heading_deg(frame: TelemetryFrame) -> float:
        # ori_body is (roll, pitch, yaw) in radians -- PRD §17.2.
        return math.degrees(frame.ori_body[2]) % 360.0


class AmclPositionProvider:
    """The pose Nav2 navigates on, reported as the console's position.

    `source` is `lambda: nav_link.last_pose` -- a plain attribute read, so this
    does no I/O and cannot block. It is pulled on every `update()` (the 10 Hz
    telemetry frame) and again in `get_position()`, so a consumer that asks
    between frames still sees a current age.

    **Frame.** AMCL's pose is already in the `map` frame. It is reported as-is:
    passing it through `compose_map_pose` would apply `map <- odom` to a pose
    that is not in odom. `set_map_origin()` and `reset_origin()` are therefore
    no-ops for the pose -- an operator re-places the robot by seeding AMCL's
    initial pose (NavLink.set_initial_pose), which is what moves this estimate.

    **Quality has two inputs and both must agree for "localized".**
      - age: a sample no older than `stale_after_s`;
      - confidence: `cov_xy` (m^2) at or under `cov_xy_limit`. A fresh pose AMCL
        has no confidence in is exactly the "driving on a bad pose" case, and
        age alone cannot see it.
    "estimated" is a fresh-but-uncertain sample, or one aged between
    `stale_after_s` and 3x that. "lost" is older than 3x, or never sampled --
    the signal NavSupervisor stops the drive on.

    Like every PositionProvider, `update()` must not block and must not raise:
    it runs on the unguarded telemetry handler. A source that raises, or a
    sample with a non-finite field, is ignored and the previous good sample
    simply keeps ageing toward "lost".
    """

    LOST_AFTER_STALE_MULTIPLE = 3.0

    def __init__(
        self,
        clock: Callable[[], float],
        source: Callable[[], Any],
        stale_after_s: float = 1.0,
        cov_xy_limit: float = 0.25,
        wall_clock: Clock = _default_clock,
    ) -> None:
        # `clock` is monotonic seconds, the same clock PoseSample.captured_at
        # is stamped with (time.monotonic). `wall_clock` only stamps
        # `updated_at` on the wire.
        self._clock = clock
        self._wall_clock = wall_clock
        self._source = source
        self._stale_after_s = stale_after_s
        self._cov_xy_limit = cov_xy_limit
        self._sample: Any = None
        self._failures = 0

    def update(self, frame: TelemetryFrame) -> None:
        self._pull()

    def get_provider(self) -> PositionProviderKind:
        return "slam"

    def get_position(self) -> RobotPosition:
        self._pull()
        sample = self._sample
        wall_now = self._wall_clock()
        if sample is None:
            return RobotPosition(
                x_m=0.0, y_m=0.0, z_m=0.0, heading_deg=0.0,
                provider="slam", quality="lost",
                accuracy_m=None, freshness="missing",
                updated_at=wall_now.isoformat(),
            )
        try:
            age_s = max(0.0, self._clock() - sample.captured_at)
        except Exception:  # noqa: BLE001 -- a bad clock must not break telemetry
            age_s = math.inf
        quality = self._quality(sample, age_s)
        return RobotPosition(
            x_m=sample.x_m, y_m=sample.y_m, z_m=0.0,
            heading_deg=math.degrees(sample.yaw_rad) % 360.0,
            provider="slam", quality=quality,
            accuracy_m=None if quality == "lost" else math.sqrt(max(0.0, sample.cov_xy)),
            freshness="live" if age_s <= self._stale_after_s else "stale",
            updated_at=(wall_now - timedelta(seconds=age_s)).isoformat()
            if math.isfinite(age_s) else wall_now.isoformat(),
        )

    def set_map_origin(self, transform: MapOdomTransform) -> None:
        """No-op: AMCL's pose is already in the map frame. See the class doc."""

    def reset_origin(self) -> None:
        """No-op: AMCL's pose is already in the map frame. See the class doc."""

    def _quality(self, sample: Any, age_s: float) -> PositionQuality:
        if age_s > self.LOST_AFTER_STALE_MULTIPLE * self._stale_after_s:
            return "lost"
        if age_s > self._stale_after_s or sample.cov_xy > self._cov_xy_limit:
            return "estimated"
        return "localized"

    def _pull(self) -> None:
        try:
            sample = self._source()
            if sample is not None and self._well_formed(sample):
                self._sample = sample
            elif sample is not None:
                self._note_failure(f"malformed pose sample: {sample!r}")
        except Exception as exc:  # noqa: BLE001 -- must never raise on the telemetry path
            self._note_failure(f"pose source failed: {exc!r}")

    @staticmethod
    def _well_formed(sample: Any) -> bool:
        try:
            return all(
                type(v) in (int, float) and math.isfinite(v)
                for v in (sample.x_m, sample.y_m, sample.yaw_rad,
                          sample.cov_xy, sample.cov_yaw, sample.captured_at)
            )
        except Exception:  # noqa: BLE001 -- anything unreadable is malformed
            return False

    def _note_failure(self, message: str) -> None:
        # Warn on the first and then every 100th: at 10 Hz a broken source
        # must not flood the journal.
        self._failures += 1
        if self._failures == 1 or self._failures % 100 == 0:
            logger.warning("%s (%d so far)", message[:200], self._failures)
