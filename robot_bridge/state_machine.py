from __future__ import annotations

from typing import Optional

from shared.schemas.robot_capabilities import capabilities_for

# Empty, deliberately kept rather than deleted: the fall-through at the end of
# compute_abstract_state still catches genuinely unrecognised states, and the
# next SDK state that truly means "broken" has an obvious home here.
#
# `recovery` used to live here, described as "a genuine fault state". It is not
# -- it is the robot performing its get-up routine, an operator-commanded motion
# like any other. That single classification made a fallen robot unrecoverable
# from the console: recovery -> FAULT, and commandPolicy.ts blocks every command
# in FAULT, so the one moment Get Up was needed was the moment the UI sealed.
FAULT_SDK_STATES: set[str] = set()

# Down / not mission-ready. All three mean the robot is on the ground:
# `stand_down` (趴下) and `ready` (缓慢趴下 -- a slow lie-down / safe stop) leave
# the motors energised, while `passive` (被动模式) de-energises them. The
# 9-state abstract model can't distinguish those and doesn't need to; sdk_state
# carries the detail for display.
#
# `ready` was previously mapped to STAND and `passive` wasn't mapped at all (it
# fell through to the FAULT default). The `ready` error came from
# docs/03-sdk-integration.md SS7.2 describing it as "controller active, wheels
# down" -- the vendored SDK says 缓慢趴下（安全停止）. That single mistake made
# LiveOps' Stand button tell wheel robots to lie down.
PASSIVE_SDK_STATES = {"stand_down", "ready", "passive"}

# Upright + controller active, holding position. Quad only: wheel mode has no
# equivalent, because its upright state `wheel_loco` is also its drive state
# and so lives in WALK_SDK_STATES below.
#
# `stand_up` is the robot getting up -- between stand_down and walk on every
# SET_GAIT flying_trot from walk, and on a Stand from lying. It was in no set,
# so it fell through to FAULT for ~2.5 s and the console blocked most controls
# mid gait switch (rover-jetson, 2026-11-24). STAND rather than an active
# motion: nobody is driving it, and MANUAL would flash "manual control".
STAND_SDK_STATES = {"balance_stand", "stand_up"}

WALK_SDK_STATES = {"walk", "flying_trot", "wheel_loco"}

# Every other real SDK state that means "the robot is actively carrying out
# an operator-commanded motion" -- canned gestures (quick actions), fine
# movement (line_walk/rotate/circle -> "rotation"), balance-axis nudges,
# pose commands, and quad/wheel mode-switching. Sourced from
# dobot_adapter.get_motions()'s real response (confirmed via a live
# heartbeat's available_motions list), not guessed. Since 2026-10-22 it is a
# floor rather than the whole answer: the robot's live get_motions() list is
# also honoured (see is_active_motion), so a motion new firmware adds no longer
# needs adding here to stay out of FAULT -- but keep adding them when seen, so
# the bridge is right before its first get_motions() too. Treated identically
# to WALK_SDK_STATES below: MANUAL/ASSISTED (or AUTO_MISSION/RETURNING/
# DOCKING if a mission is driving it), never FAULT.
# `kill_robot` is deliberately NOT included: it is never dispatched by this
# build at all (see shared.schemas.commands.WIRED_COMMAND_TYPES) and reaching
# it would indicate the controller terminated, which is correctly still FAULT.
ACTIVE_MOTION_SDK_STATES = {
    # Both `choreo` and `gongxi` are here on purpose. v1.3.0 renamed the state,
    # but firmware reports BOTH names in get_motions() and the SDK still accepts
    # the old one, so either may come back as current_state. An unrecognised
    # state falls through to FAULT, so dropping `choreo` on the rename would have
    # made a perfectly healthy robot read as faulty.
    "backflip", "balance_height", "balance_neutral", "balance_pitch", "balance_roll",
    "balance_yaw", "change_mode", "choreo", "gongxi", "dance0", "dynamic_pose",
    "flying_trot_velocity_seq", "jump", "line_walk", "recovery", "rl", "rl_velocity_seq",
    "rotation", "static_pose", "walk_velocity_seq", "wave",
    # Wheel-only, confirmed present on real miniQuadW hardware 2026-08-04 via
    # get_motions(). wheel_loco_velocity_seq is the state a wheel robot enters
    # while executing a velocity sequence, so omitting it made every drive
    # burst read as FAULT -- which commandPolicy.ts turned into "all commands
    # blocked", locking the operator out mid-drive.
    "climb", "drift", "handstand", "wheel_loco_velocity_seq",
    # Gesture motions the robot gained in a firmware update, found 2026-10-16 by
    # diffing robot-dev-02's live get_motions() (36 motions) against this set.
    # Nothing warns when the ROBOT's firmware changes -- check_sdk_update.sh
    # watches the SDK, not the robot -- so these arrived silently and sat here
    # as a trap: QuickActionsMenu is driven from available_motions, so the UI
    # offered all nine, and running one reported a state we did not recognise,
    # which fell through to FAULT and blocked almost every control.
    "body_wave", "bounce", "diag_step", "groove",
    "head_circle", "hip_circle", "hop_step", "twirl_jump",
}

# One-tap gestures from the Quick Actions menu. While the robot performs one,
# the abstract state stays what it was before (see TelemetryReader): a wave from
# a standing robot is not the operator taking manual control, and reporting it
# as MANUAL made the console show "manual control" and offer Release for a
# robot nobody had taken (2026-10-29). Wheel drift/climb/handstand are left out:
# they are driving modes the robot stays in, not gestures it finishes.
GESTURE_SDK_STATES = {
    "wave", "gongxi", "choreo", "dance0", "jump", "backflip",
    "body_wave", "bounce", "diag_step", "groove",
    "head_circle", "hip_circle", "hop_step", "twirl_jump",
}

# Where a greeting may start (GREET, Greeter mode; greet.py): upright and
# holding position, on a quad. `stand_up` is the robot still getting up, every
# *_velocity_seq is a drive in progress, and `wheel_loco` is a wheel robot's,
# which has no `wave`.
GREET_STANDING_SDK_STATES = frozenset({"balance_stand", "walk", "flying_trot"})

# Motions the robot may report in get_motions() that must still read as FAULT.
# Checked before `reported_motions`, so a firmware that lists one cannot launder
# it into an ordinary active motion.
NEVER_ACTIVE_SDK_STATES = {"kill_robot"}


def is_listed_sdk_state(sdk_state: str) -> bool:
    """True if this module classifies sdk_state without help from the robot's
    get_motions() list. get_motions() also reports the down and stand states
    (`ready`, `passive`, `balance_stand`, ...), so "reported but not in
    ACTIVE_MOTION_SDK_STATES" alone is not news."""
    return any(sdk_state in group for group in (
        FAULT_SDK_STATES, PASSIVE_SDK_STATES, STAND_SDK_STATES, WALK_SDK_STATES,
        ACTIVE_MOTION_SDK_STATES, NEVER_ACTIVE_SDK_STATES,
    ))


def is_active_motion(sdk_state: str, reported_motions: frozenset[str] = frozenset()) -> bool:
    """True if sdk_state is a motion the robot can legitimately be performing.

    ACTIVE_MOTION_SDK_STATES alone is a list frozen at whatever we last typed,
    and the robot's firmware adds motions without telling us -- which is how
    nine gestures became a FAULT trap on 2026-10-16. `reported_motions` is the
    robot's own get_motions() answer (the same list QuickActionsMenu offers), so
    the UI can no longer offer a motion the state machine will call a fault. The
    static set stays as the fallback for before the first get_motions() lands.
    """
    if sdk_state in NEVER_ACTIVE_SDK_STATES:
        return False
    return (
        sdk_state in WALK_SDK_STATES
        or sdk_state in ACTIVE_MOTION_SDK_STATES
        or sdk_state in reported_motions
    )


def compute_abstract_state(
    sdk_state: str,
    estop_active: bool,
    obstacle_avoidance_enabled: bool,
    mission_active: bool = False,
    mission_phase: Optional[str] = None,
    reported_motions: frozenset[str] = frozenset(),
) -> str:
    """Maps SDK state + bridge-local context onto the 9-state RoverHub
    abstract state machine (docs/04-edge-bridge.md SS4)."""

    if estop_active:
        return "E_STOP"
    if sdk_state in FAULT_SDK_STATES:
        return "FAULT"
    # `passive` is the robot's own E-Stop and ends a run, so it is PASSIVE even
    # under a mission. Checked before the mission rule below.
    if sdk_state == "passive":
        return "PASSIVE"
    known = (
        sdk_state in PASSIVE_SDK_STATES
        or sdk_state in STAND_SDK_STATES
        or is_active_motion(sdk_state, reported_motions)
    )
    if mission_active and known:
        # While a mission executes the robot is in AUTO_MISSION whatever its
        # posture: a program stands up, lies down (`ready`/`stand_down`) and
        # performs gestures, and the SDK state only says which. Judging posture
        # first showed STAND/ASSISTED through most of a run (2026-10-30). An
        # unrecognised state still falls through to FAULT below.
        if mission_phase == "returning":
            return "RETURNING"
        if mission_phase == "docking":
            return "DOCKING"
        return "AUTO_MISSION"
    if sdk_state in PASSIVE_SDK_STATES:
        return "PASSIVE"
    if sdk_state in STAND_SDK_STATES:
        return "STAND"
    if is_active_motion(sdk_state, reported_motions):
        if obstacle_avoidance_enabled:
            return "ASSISTED"
        return "MANUAL"
    return "FAULT"


# sdk_state -> the gait it represents. Velocity-sequence states are the
# *_velocity_seq form of their gait; plain gait states map to themselves.
_GAIT_BY_SDK_STATE = {
    "walk": "walk",
    "walk_velocity_seq": "walk",
    "flying_trot": "flying_trot",
    "flying_trot_velocity_seq": "flying_trot",
    "wheel_loco": "wheel_loco",
    "wheel_loco_velocity_seq": "wheel_loco",
    # RL (0.0.48): the robot's RL walking mode, picked from the console's gait
    # buttons and driven on /joy only (RobotCapabilities.drive_gaits).
    "rl": "rl",
    "rl_velocity_seq": "rl",
}


def selectable_gaits(robot_type: Optional[str]) -> frozenset:
    """The gaits an operator picks in manual control: the velocity gaits plus
    rl on quad. getattr: a device whose shared/ predates 0.0.48 keeps the
    velocity gaits rather than crash."""
    caps = capabilities_for(robot_type)
    return getattr(caps, "selectable_gaits", caps.velocity_gaits)


def gait_for_sdk_state(sdk_state: Optional[str], robot_type: Optional[str]) -> str:
    """The robot's current gait, or the gait a drive command would use when it
    isn't moving.

    Never returns a gait the connected type can't perform. The frontend
    previously had no source for this at all and hardcoded 'walk', which no
    wheel robot supports -- so every wheel drive burst carried an impossible
    gait (see command_sender.VELOCITY_SEQUENCE).
    """
    caps = capabilities_for(robot_type)
    gait = _GAIT_BY_SDK_STATE.get(sdk_state, caps.default_gait)
    return gait if gait in selectable_gaits(robot_type) else caps.default_gait


class DriveGait:
    """The gait the robot drives in: what DRIVE uses when it names none (the
    browser never names one), and what the bridge publishes as the robot's gait
    -- the console's gait picker. main.py shares one between TelemetryReader
    and CommandSender so the two can never disagree.

    Read off the current state alone (gait_for_sdk_state), trot did not survive
    a drive. A velocity change cancels the held sequence and opens a new one,
    and in between the robot reads balance_stand -- so the next setpoint and
    the brake went out as walk and the trot stopped (pressing e/q to turn,
    rover-jetson 2026-11-24). A trot sequence also ends in balance_stand, so
    the next drive walked. So the gait is remembered:

      * a gait state (walk, flying_trot, wheel_loco or their *_velocity_seq
        forms) sets it -- SET_GAIT, the handheld remote or a /joy drive;
      * lying down (stand_down, ready, passive) forgets it -- the next stand
        walks, as it always did;
      * anything else (balance_stand, stand_up, a gesture, an unknown state)
        keeps it.
    """

    def __init__(self) -> None:
        self._gait: Optional[str] = None

    def observe(self, sdk_state: Optional[str], robot_type: Optional[str]) -> str:
        """Take in the robot's state; return the gait it now drives in."""
        gait = _GAIT_BY_SDK_STATE.get(sdk_state) if sdk_state is not None else None
        if gait is not None:
            self._gait = gait
        elif sdk_state in PASSIVE_SDK_STATES:
            self._gait = None
        return self.current(robot_type)

    def current(self, robot_type: Optional[str]) -> str:
        """Never a gait the connected type cannot perform."""
        caps = capabilities_for(robot_type)
        return self._gait if self._gait in selectable_gaits(robot_type) else caps.default_gait
