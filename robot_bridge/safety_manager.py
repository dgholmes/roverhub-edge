from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Callable, Optional

from config import BridgeConfig
from shared.schemas.commands import (
    MISSION_OWNER_PREFIX,
    MISSION_SHARED_COMMAND_TYPES,
    QUAD_ONLY_COMMAND_TYPES,
    WIRED_COMMAND_TYPES,
)
from shared.schemas.robot_capabilities import capabilities_for

logger = logging.getLogger("robot_bridge.safety_manager")

# Commands whose params carry a gait that must be resolved and validated
# against the connected robot type.
# DRIVE is here for the same reason VELOCITY_SEQUENCE is: it names a gait, and
# the gait must be resolved and validated against the connected hardware rather
# than relayed. A wheel robot has no `walk_velocity_seq`, so trusting the
# browser's gait is how every wheel drive burst came to fail silently.
GAIT_BEARING_COMMAND_TYPES = {"VELOCITY_SEQUENCE", "SET_GAIT", "DRIVE"}

# `passive` is the robot's own E-Stop state, not a resting posture, on the
# firmware both robots run. Measured 2026-10-26 on both devices, three times
# each: once a robot is in `passive`, every state transition the SDK asks for
# -- `ready`, `stand_down`, `balance_stand`, even `passive` again -- is accepted
# and then times out on the robot ("'ready' timed out (current state: PASSIVE)"
# is the robot's own message), and only the handheld remote brings it back.
# So nothing but ESTOP may send the robot there, and while it is there every
# command that needs a state transition is refused at once with a reason,
# instead of each one hanging for the whole command budget. Commands that move
# nothing (lights, speech, snapshots, obstacle avoidance, speed ratio) still
# work in `passive` and stay allowed; RESET_ESTOP and RELEASE_CONTROL handle
# `passive` themselves in command_sender.
PASSIVE_LOCKED_COMMAND_TYPES = {
    "TAKE_CONTROL", "START_MISSION", "SET_STATE", "SET_GAIT", "CHANGE_MODE", "VELOCITY_SEQUENCE", "DRIVE",
    "LINE_WALK", "ROTATE", "CIRCLE",
    "BALANCE_AXIS", "BALANCE_NEUTRAL", "BALANCE_SEQUENCE", "DYNAMIC_POSE", "STATIC_POSE",
}

# What a mission program may never send (Task 8 review, 2026-10-29). A
# program's steps arrive over an API with no auth, so without this a program
# could carry the control plane: RESET_ESTOP from automation would run
# Release E-Stop's `passive` re-assert and wake a robot the handheld remote had
# just stopped, and TAKE_CONTROL would pause its own run and wedge it. ESTOP is
# here because it targets `passive`, which no automation may reach; DRIVE
# because it is a held setpoint whose keepalive a program cannot provide.
# Starting and stopping runs, and handing control over, belong to people.
# command_sender refuses such a program at START_MISSION; check() refuses the
# step again in case one gets past that.
MISSION_FORBIDDEN_STEP_TYPES = frozenset({
    "ESTOP", "RESET_ESTOP", "TAKE_CONTROL", "RELEASE_CONTROL",
    "START_MISSION", "STOP_MISSION", "DRIVE",
})


def mission_step_allowed(command_type: str) -> bool:
    """Whether a mission program may send this command type: wired (the
    bridge handles it) and not part of the control plane."""
    return command_type in WIRED_COMMAND_TYPES and command_type not in MISSION_FORBIDDEN_STEP_TYPES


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
        self._control_owner: Optional[str] = None
        # Called (on the loop thread) whenever control_owner changes, so the
        # retained /state carries the new owner at once rather than on the
        # next heartbeat (spec 2026-10-29 section 7.4; final review M6). main
        # wires it to the state publish. A failure in it never affects the hold.
        self.on_control_change: Optional[Callable[[], None]] = None

    @property
    def estop_active(self) -> bool:
        return self._estop_active

    def trigger_estop(self) -> None:
        self._estop_active = True

    def clear_estop(self) -> None:
        self._estop_active = False

    @property
    def control_owner(self) -> Optional[str]:
        """Who currently holds teleop authority, or None if nobody has claimed it.

        Ownership was previously tracked only in the browser
        (`ManualControlOverlay` / `realDataProvider`), which meant it was not an
        interlock at all: a second browser tab, or anything else able to publish
        to the broker's command topic, could drive a robot another operator was
        holding. The bridge is the sole safety authority, so it has to own this.
        See docs/audit/2026-08-12-prd-vs-sdk-direction-audit.md F5.

        This works without auth: `initiated_by` is a synthetic operator id today
        (`operator-dev`), and single-owner enforcement is still meaningful with
        one. It is NOT an authorization mechanism -- it stops accidental
        double-driving, not a determined actor, until RBAC exists.
        """
        return self._control_owner

    def acquire_control(self, operator: Optional[str]) -> None:
        self._set_owner(operator)

    def release_control(self) -> None:
        self._set_owner(None)

    def _set_owner(self, owner: Optional[str]) -> None:
        if owner == self._control_owner:
            return
        self._control_owner = owner
        listener = self.on_control_change
        if listener is not None:
            try:
                listener()
            except Exception:
                logger.exception("control-owner change listener failed")

    @property
    def mission_holds_control(self) -> bool:
        """True while a mission program, not an operator, owns control."""
        owner = self._control_owner
        return owner is not None and owner.startswith(MISSION_OWNER_PREFIX)

    def check(
        self,
        command_type: str,
        sdk_connected: bool,
        battery_percent: Optional[float],
        robot_type: Optional[str] = None,
        speed_ratio: Optional[int] = None,
        state: Optional[str] = None,
        gait: Optional[str] = None,
        initiated_by: Optional[str] = None,
        sdk_state: Optional[str] = None,
    ) -> SafetyCheckResult:
        # First, before any exemption below: ESTOP's and STOP_MISSION's
        # always-approve, RESET_ESTOP's pass through the latch and the battery
        # gate, and the mission owner's own pass through the owner check are all
        # for people. A mission sending any of the control plane is refused
        # here whatever else is true (MISSION_FORBIDDEN_STEP_TYPES) -- except
        # ESTOP. initiated_by is unauthenticated, so refusing an E-Stop that
        # claims to come from a mission would let a spoofed label block a stop.
        # A program still cannot carry one: START_MISSION's program check
        # (mission_step_allowed) refuses ESTOP as a step.
        if (
            command_type != "ESTOP"
            and initiated_by is not None
            and initiated_by.startswith(MISSION_OWNER_PREFIX)
            and not mission_step_allowed(command_type)
        ):
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_NOT_ALLOWED_IN_MISSION")

        # Always allowed, whatever the robot's state: an E-Stop must never be
        # refused, and neither must silencing the robot. STOP_SPEAK moves nothing
        # and consumes no meaningful power, so gating it behind the battery
        # threshold or the E-Stop latch would mean an operator cannot stop a
        # blaring announcement precisely when things have gone wrong.
        # STOP_MISSION joins them: ending a run must work under any owner and
        # under the E-Stop latch, or a mission could not be called off.
        if command_type in ("ESTOP", "STOP_SPEAK", "SET_SPEAK_VOLUME", "STOP_MISSION"):
            return SafetyCheckResult(approved=True)

        if self._estop_active and command_type != "RESET_ESTOP":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_ESTOP")

        # Enforced only once someone has actually claimed control, so a bridge
        # nobody is teleoperating stays commandable -- posture buttons, idle
        # power-down and one-off commands all keep working as before.
        # TAKE_CONTROL is included: control must not be stealable from whoever
        # holds it. RELEASE_CONTROL used to be exempt so a stuck session could
        # always be handed back; that is now true only for an operator's hold.
        #
        # Missions (spec 2026-10-29 section 6.3). A mission holds control as
        # "mission:<run_id>". An operator may take control from it -- that is how
        # a run is paused -- but a mission can never take it from an operator
        # (its TAKE_CONTROL fails the ordinary owner check below). While a
        # mission drives, RELEASE_CONTROL is refused: a stray release from
        # another tab would end the mission's hold mid-run, and the run is
        # ended by STOP_MISSION or by the operator taking control instead. The
        # commands that move nothing (MISSION_SHARED_COMMAND_TYPES) skip the
        # owner check so lights, speech and snapshots keep working.
        if self._control_owner is not None:
            if self.mission_holds_control:
                if command_type == "RELEASE_CONTROL":
                    return SafetyCheckResult(
                        approved=False, rejection_code="REJECTED_MISSION_HOLDS_CONTROL")
                # Only an operator may take over from a mission. Another
                # mission, or an anonymous caller, must not: command_sender
                # would hand them the hold (or set the owner to None and
                # switch the interlock off).
                operator_takeover = (
                    command_type == "TAKE_CONTROL"
                    and initiated_by is not None
                    and not initiated_by.startswith(MISSION_OWNER_PREFIX)
                )
                skip_owner_check = (
                    operator_takeover or command_type in MISSION_SHARED_COMMAND_TYPES
                )
            else:
                skip_owner_check = command_type == "RELEASE_CONTROL"
            if not skip_owner_check and initiated_by != self._control_owner:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_NOT_CONTROL_OWNER")

        # See PASSIVE_LOCKED_COMMAND_TYPES. ESTOP was approved above: it is the
        # one command that may put the robot into `passive`.
        if state == "passive":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_PASSIVE_IS_ESTOP")
        if sdk_state == "passive" and command_type in PASSIVE_LOCKED_COMMAND_TYPES:
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_ROBOT_IN_PASSIVE")

        if command_type in ("TAKE_CONTROL", "RELEASE_CONTROL"):
            return SafetyCheckResult(approved=True)

        if command_type in QUAD_ONLY_COMMAND_TYPES and robot_type == "wheel":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_UNSUPPORTED_ON_WHEEL")

        caps = capabilities_for(robot_type)

        # Validate, never select. SET_STATE's target is chosen by the frontend
        # (PostureButtons / QuickActionsMenu); the edge's job is to refuse a
        # state the connected hardware doesn't have rather than relay it for
        # the SDK to fail on with a less useful error.
        # Atomic actions (groove, twirl_jump, ...) also arrive as SET_STATE
        # targets; the adapter routes them. getattr: a device whose shared/ is
        # older than the bridge should refuse them, not crash on every SET_STATE.
        atomic_actions = getattr(caps, "atomic_actions", frozenset())
        if state is not None and state not in caps.valid_states and state not in atomic_actions:
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_STATE_UNSUPPORTED")

        resolved_gait = None
        if command_type in GAIT_BEARING_COMMAND_TYPES:
            resolved_gait = gait if gait is not None else caps.default_gait
            if resolved_gait not in caps.velocity_gaits:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_GAIT_UNSUPPORTED")

        if not sdk_connected:
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_NO_CONNECTION")

        # A threshold of 0 is the explicit opt-out from battery gating, and the
        # only correct setting for a gRPC-only deployment: gRPC exposes no
        # battery field at all, so there is nothing to gate on. Any threshold
        # above 0 asserts "I have a real reading and I want it enforced", which
        # makes an absent reading a rejection rather than a silent pass.
        #
        # Previously battery_percent was a plain float that fell back to 0.0
        # when unknown, so a gRPC-only host rejected EVERY command as
        # REJECTED_LOW_BATTERY -- and the deployed Jetson worked around that by
        # setting the threshold to 0, which also defeated the gate for real DDS
        # readings. Splitting the two cases is what lets a real threshold be
        # restored. See docs/audit/2026-08-12-prd-vs-sdk-direction-audit.md F1.
        # RESET_ESTOP is exempt. Measured on the Pi 2026-10-16: the E-Stop was
        # accepted (exempt at the top of this method) and the release was then
        # refused REJECTED_BATTERY_UNKNOWN, so E_STOP became a one-way trip on
        # exactly the hosts the F1 split exists to support. Releasing the latch
        # commands `passive` -- it expends no energy a threshold should guard,
        # and a robot that is both E-Stopped and flat is the one an operator
        # most needs to be able to stand down and recover.
        if self._config.safety_min_battery_pct > 0 and command_type != "RESET_ESTOP":
            if battery_percent is None:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_BATTERY_UNKNOWN")
            if battery_percent < self._config.safety_min_battery_pct:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_LOW_BATTERY")

        clamped = None
        if speed_ratio is not None:
            clamped = min(speed_ratio, self._config.safety_max_speed_ratio)

        return SafetyCheckResult(
            approved=True, clamped_speed_ratio=clamped, resolved_gait=resolved_gait,
        )
