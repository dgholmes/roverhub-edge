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

import math
from datetime import datetime, timezone
from typing import Callable, Optional, Protocol, Tuple, runtime_checkable

from shared.schemas.maps import MapOdomTransform
from shared.schemas.robot_state import (
    PositionProviderKind,
    PositionQuality,
    RobotPosition,
)
from shared.schemas.telemetry import TelemetryFrame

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
