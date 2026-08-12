from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from config import BridgeConfig
from shared.schemas.commands import QUAD_ONLY_COMMAND_TYPES
from shared.schemas.robot_capabilities import capabilities_for

# Commands whose params carry a gait that must be resolved and validated
# against the connected robot type.
GAIT_BEARING_COMMAND_TYPES = {"VELOCITY_SEQUENCE", "SET_GAIT"}


@dataclass
class SafetyCheckResult:
    approved: bool
    rejection_code: Optional[str] = None
    clamped_speed_ratio: Optional[int] = None
    # The gait command_sender should actually send. Resolved from robot_type
    # when the client omitted one, rather than defaulting to "walk" -- which a
    # wheel robot cannot perform at all (its only velocity gait is wheel_loco),
    # so the previous default silently broke every wheel drive command.
    resolved_gait: Optional[str] = None


class SafetyManager:
    """Pre-flight gate for commands, and owner of the E-Stop flag. Covers
    the full wired command surface -- see
    shared.schemas.commands.WIRED_COMMAND_TYPES."""

    def __init__(self, config: BridgeConfig):
        self._config = config
        self._estop_active = False

    @property
    def estop_active(self) -> bool:
        return self._estop_active

    def trigger_estop(self) -> None:
        self._estop_active = True

    def clear_estop(self) -> None:
        self._estop_active = False

    def check(
        self,
        command_type: str,
        sdk_connected: bool,
        battery_percent: float,
        robot_type: Optional[str] = None,
        speed_ratio: Optional[int] = None,
        state: Optional[str] = None,
        gait: Optional[str] = None,
    ) -> SafetyCheckResult:
        # Always allowed, whatever the robot's state: an E-Stop must never be
        # refused, and neither must silencing the robot. STOP_SPEAK moves nothing
        # and consumes no meaningful power, so gating it behind the battery
        # threshold or the E-Stop latch would mean an operator cannot stop a
        # blaring announcement precisely when things have gone wrong.
        if command_type in ("ESTOP", "STOP_SPEAK"):
            return SafetyCheckResult(approved=True)

        if self._estop_active and command_type != "RESET_ESTOP":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_ESTOP")

        if command_type in ("TAKE_CONTROL", "RELEASE_CONTROL"):
            return SafetyCheckResult(approved=True)

        if command_type in QUAD_ONLY_COMMAND_TYPES and robot_type == "wheel":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_UNSUPPORTED_ON_WHEEL")

        caps = capabilities_for(robot_type)

        # Validate, never select. SET_STATE's target is chosen by the frontend
        # (PostureButtons / QuickActionsMenu); the edge's job is to refuse a
        # state the connected hardware doesn't have rather than relay it for
        # the SDK to fail on with a less useful error.
        if state is not None and state not in caps.valid_states:
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_STATE_UNSUPPORTED")

        resolved_gait = None
        if command_type in GAIT_BEARING_COMMAND_TYPES:
            resolved_gait = gait if gait is not None else caps.default_gait
            if resolved_gait not in caps.velocity_gaits:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_GAIT_UNSUPPORTED")

        if not sdk_connected:
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_NO_CONNECTION")

        if battery_percent < self._config.safety_min_battery_pct:
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_LOW_BATTERY")

        clamped = None
        if speed_ratio is not None:
            clamped = min(speed_ratio, self._config.safety_max_speed_ratio)

        return SafetyCheckResult(
            approved=True, clamped_speed_ratio=clamped, resolved_gait=resolved_gait,
        )
