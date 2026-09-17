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
from typing import Callable, Optional, Protocol, Tuple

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
