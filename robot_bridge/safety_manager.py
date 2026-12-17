from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Callable, Literal, Optional, Tuple

from config import BridgeConfig
from shared.schemas.commands import (
    MISSION_OWNER_PREFIX,
    MISSION_SHARED_COMMAND_TYPES,
    QUAD_ONLY_COMMAND_TYPES,
    WIRED_COMMAND_TYPES,
)
from shared.schemas.robot_capabilities import RobotCapabilities, capabilities_for
from state_machine import (
    GESTURE_SDK_STATES,
    GREET_STANDING_SDK_STATES,
    PASSIVE_SDK_STATES,
    gait_for_sdk_state,
    selectable_gaits,
)

logger = logging.getLogger("robot_bridge.safety_manager")

# Commands whose params carry a gait that must be resolved and validated
# against the connected robot type.
# DRIVE is here for the same reason VELOCITY_SEQUENCE is: it names a gait, and
# the gait must be resolved and validated against the connected hardware rather
# than relayed. A wheel robot has no `walk_velocity_seq`, so trusting the
# browser's gait is how every wheel drive burst came to fail silently.
GAIT_BEARING_COMMAND_TYPES = {"VELOCITY_SEQUENCE", "SET_GAIT", "DRIVE"}

# A DRIVE that names no gait -- the browser's never does -- drives in the gait
# the robot is in (state_machine.gait_for_sdk_state: flying_trot and
# flying_trot_velocity_seq are trot, anything that is not a gait is the type's
# default). Defaulting it to "walk" undid the operator's SET_GAIT: on 2026-11-24
# rover-jetson (DRIVE_CHANNEL=joy) refused every DRIVE after Flying trot with
# "/joy is unusable: robot in flying_trot", and over gRPC the same default
# would have opened walk_velocity_seq on a trotting robot. VELOCITY_SEQUENCE
# and SET_GAIT keep the type's default: a sequence is a discrete motion, and
# SET_GAIT's gait is its target.
GAIT_FOLLOWS_ROBOT_COMMAND_TYPES = {"DRIVE"}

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
    # RESUME (0.0.16) restarts a blocked run, which stands the robot up first.
    "TAKE_CONTROL", "START_MISSION", "NAV_GOTO", "RESUME",
    # Return home (0.0.33) walks on NAV_GOTO's path.
    "RETURN",
    # Answering a stuck walk with a route or a retry walks it (0.0.27).
    "NAV_RESOLVE",
    "SET_STATE", "SET_GAIT", "CHANGE_MODE", "VELOCITY_SEQUENCE", "DRIVE",
    "LINE_WALK", "ROTATE", "CIRCLE",
    "BALANCE_AXIS", "BALANCE_NEUTRAL", "BALANCE_SEQUENCE", "DYNAMIC_POSE", "STATIC_POSE",
    # A greeting (0.0.36) waves and may dance.
    "GREET",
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
#
# NAV_GOTO, NAV_CANCEL and RESET_POSITION joined 2026-11-10 (tap-to-walk): a
# nav goal outlives the command that starts it -- its ack completes when Nav2
# accepts it -- and the executor has no notion of a step that keeps running
# after it returns, so a program could neither wait for the walk nor stop it.
# Placing the robot moves where every later goal lands. Until the executor
# learns about runs that outlive a step, all three belong to people.
#
# RESUME joined 2026-11-11 (0.0.16): it restarts a blocked run, which belongs
# to a person. And since then a route's walk is a NavStep, which the executor
# sends as the mission's own NAV_GOTO: a program still may not carry a
# CommandStep(NAV_GOTO) (it would not wait for the walk), but the gate lets the
# mission's own NAV_GOTO through -- MISSION_FORBIDDEN_COMMAND_TYPES below.
#
# The survey and calibration commands joined 2026-11-16 (0.0.23): a survey
# takes the lidar from the nav stack and is driven by a person, and the lidar's
# mount and the map's moved layer are a person's settings.
MISSION_FORBIDDEN_STEP_TYPES = frozenset({
    "ESTOP", "RESET_ESTOP", "TAKE_CONTROL", "RELEASE_CONTROL",
    "START_MISSION", "STOP_MISSION", "DRIVE",
    # A run's gait override (0.0.50) is a person's call about the run, never
    # one of its steps.
    "SET_RUN_GAIT",
    "NAV_GOTO", "NAV_CANCEL", "RESET_POSITION", "RESUME",
    "START_SURVEY", "STOP_SURVEY", "FIND_MOVING", "SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE",
    # Replacing the robot's map (0.0.26) is a person's decision, and is refused
    # while a run is active anyway.
    "SYNC_MAP",
    # A stuck walk's answer and the robot's stuck setting (0.0.27) are a
    # person's -- except the NAV_RESOLVE the bridge sends for a stuck leg itself
    # ("auto"), let through by MISSION_FORBIDDEN_COMMAND_TYPES below.
    "NAV_RESOLVE", "SET_NAV_STUCK_POLICY",
    # Processing a survey again (0.0.29) is a person's decision about a map,
    # and keeping or deleting a recording one about the robot's disk.
    "REPROCESS_SURVEY", "SET_SURVEY_KEEP", "DELETE_SURVEY_RECORDING",
    # Deleting only a recording's camera video (0.0.62), likewise.
    "DELETE_SURVEY_CAMERAS",
    # Deleting an old test recording from ~/bags (0.0.62), likewise.
    "DELETE_STORAGE_ENTRY",
    # Skipping the search for things that moved (0.0.29) is a person's call
    # about a map, like processing it again.
    "SKIP_MOVING_SEARCH",
    # The survey processing queue (0.0.60): taking a recording first and
    # switching auto-processing are a person's decisions about the robot's CPU.
    "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE",
    # Changing which map the robot runs (0.0.29) restarts its nav stack: a
    # person's decision, and refused while a run is active anyway.
    "USE_NAV_MAP",
    # Moving the robot to another site (0.0.29) restarts the bridge: the same.
    "SET_SITE",
    # Return home (0.0.33) is a person's, like a tapped goal: a program may
    # never carry one. The one RETURN a mission sends is the bridge's own
    # battery-return walk (0.0.46), which the gate lets through below and
    # command_sender lets through only while that run is walking home.
    "RETURN",
    # Greeting (0.0.36): no greeting runs during a mission (spec non-goal,
    # v1), and Greeter mode is a supervisor's setting, never a program's.
    "GREET", "SET_GREETER",
    # Setting the device clock (0.0.40) restarts the nav stack: a person's.
    "SYNC_CLOCK",
    # Changing floor (0.0.45) moves where every later goal lands, like
    # RESET_POSITION. A stairs step changes floor through the bridge's own
    # floor_switch API, never as a command.
    "SET_FLOOR",
    # The idle safe stop (0.0.47) is a supervisor's setting for the robot,
    # like Greeter mode's: never a program's.
    "SET_IDLE_TIMEOUT",
    # Switching the connection mode (0.0.49) restarts the bridge onto another
    # broker, like SET_SITE: a person's, and refused while a run exists.
    "SET_CONNECTION_MODE",
    # Saved WiFi (0.0.52): the device's networks are a person's setting, and
    # a switch drops the link -- never a program's.
    "SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI",
})

# What the gate refuses from a mission: everything a program may not carry,
# except the NAV_GOTO a NavStep is sent as (route missions, 0.0.16), the
# NAV_RESOLVE a stuck leg takes its other way with (0.0.27, always "auto"),
# and the RETURN of a battery return (0.0.46): the executor's own walk home,
# never a program step (START_MISSION refuses a RETURN step by
# MISSION_FORBIDDEN_STEP_TYPES, and command_sender refuses a mission's RETURN
# unless its run is walking home for its battery).
MISSION_FORBIDDEN_COMMAND_TYPES = MISSION_FORBIDDEN_STEP_TYPES - {"NAV_GOTO", "NAV_RESOLVE", "RETURN"}

# A nav goal holds control as f"nav:{goal_id}" while it walks (nav_goals.py).
# Never sent on the wire: it is the bridge's own label for its own hold.
NAV_OWNER_PREFIX = "nav:"

# What anyone may send while a nav goal holds control, beyond what moves
# nothing (MISSION_SHARED_COMMAND_TYPES). NAV_GOTO replaces the goal walking;
# RESET_POSITION reaches command_sender, which refuses it with a reason while a
# goal runs (moving the robot's believed position would silently redirect the
# walk); RELEASE_CONTROL ends the goal. NAV_CANCEL and ESTOP are approved
# before any of this. An operator's TAKE_CONTROL is handled separately: the
# person wins (Review Focus #4). NAV_RESOLVE (0.0.27) answers a stuck walk,
# and like NAV_GOTO anyone may send it -- the gates that follow, and the
# supervisor's, still apply to a route or a retry.
# RETURN (0.0.33, Return home) replaces a walking goal as NAV_GOTO does.
NAV_SHARED_COMMAND_TYPES = frozenset({"NAV_GOTO", "NAV_RESOLVE", "RESET_POSITION", "RELEASE_CONTROL",
                                      "RETURN"})

# While a survey has the lidar (survey_controller.lidar_held: starting,
# recording, saving) the nav stack has none: it has yielded the lidar
# (nav_service.sh), so AMCL is not running and nothing can walk or be placed on
# a map. Refused REJECTED_SURVEY_ACTIVE, ahead of every check but the E-Stop
# latch, so the operator reads why. DRIVE and the manual controls are not here:
# a survey is driven by hand.
SURVEY_LOCKED_COMMAND_TYPES = frozenset({"NAV_GOTO", "NAV_RESOLVE", "START_MISSION", "RESET_POSITION", "RESUME",
                                         # Return home walks like NAV_GOTO (0.0.33).
                                         "RETURN",
                                         # No map server runs to reload (0.0.26).
                                         "SYNC_MAP",
                                         # Nor a nav stack to restart (0.0.29).
                                         "USE_NAV_MAP",
                                         # Nor a bridge to restart: the survey
                                         # would end half-recorded (0.0.29).
                                         "SET_SITE",
                                         # Nor map servers to swap (0.0.45).
                                         "SET_FLOOR",
                                         # Nor a bridge to restart onto
                                         # another broker (0.0.49).
                                         "SET_CONNECTION_MODE"})

# While a map is being sent to the robot (map_sync.py, SYNC_MAP, 0.0.26) its
# map files are being replaced and reloaded, so nothing may start that walks
# on the map, places the robot on it, or takes the lidar from the nav stack.
# Refused REJECTED_MAP_SYNCING, right after the E-Stop latch. The manual
# controls stay: driving by hand does not use the map.
# USE_NAV_MAP (0.0.29) holds the same lock while it builds a map and restarts
# the nav stack; processing a survey again (REPROCESS_SURVEY) is locked out
# too, so a rebuild never starts beside a nav restart or a half-replaced map.
# So is moving the robot to another site (SET_SITE): the bridge restarts, and
# would leave the map half-replaced.
MAP_SYNC_LOCKED_COMMAND_TYPES = frozenset({"NAV_GOTO", "NAV_RESOLVE", "START_MISSION", "RESET_POSITION", "RESUME",
                                           "START_SURVEY", "REPROCESS_SURVEY", "SET_SITE",
                                           # Return home walks like NAV_GOTO (0.0.33).
                                           "RETURN",
                                           # Changing floor reloads the map servers (0.0.45).
                                           "SET_FLOOR",
                                           # A mode switch restarts the bridge (0.0.49).
                                           "SET_CONNECTION_MODE"})

# Settings that move nothing and need neither the robot nor its battery:
# finding what moved in a survey (the device's CPU, not the robot), and the
# lidar's mount and calibration mode. Not owner-gated -- a person driving does
# not hold the map's settings -- but refused under the E-Stop latch like
# everything else. A new mount is refused REJECTED_ROBOT_MOVING unless the
# robot stands still with nothing running: no nav goal, no mission, no survey
# holding the lidar, no drive in progress and no measured motion
# (`moving_source`). Moving the lidar's transform moves AMCL's pose under a
# walk, and the scan under a survey. Idle is enough: nobody need hold control.
# SET_CALIBRATION_MODE stays allowed throughout -- the calibration gates "auto"
# itself (lidar_calibration.auto_blocked).
# SYNC_MAP (0.0.26) is one too: it replaces files on the device and moves
# nothing. Its own refusals -- a walk or a run active, another map -- are
# command_sender's, which names them.
# SET_NAV_STUCK_POLICY (0.0.27): what the robot does when a walk gets stuck,
# stored on the bridge; it moves nothing.
# REPROCESS_SURVEY (0.0.29) is one too: it re-runs the post-survey processing
# on the device's CPU -- the rebuild in its own ROS domain, never the robot's
# lidar or legs. Its refusals (a survey active, the recording gone) are the
# survey controller's.
# SET_SURVEY_KEEP and DELETE_SURVEY_RECORDING (0.0.29) too: a file in the
# survey's folder, or its recording gone from the device's disk. Delete's
# refusals (the survey active, an unknown id) are recordings.py's.
# DELETE_SURVEY_CAMERAS (0.0.62) too: only the camera video goes, with the
# same refusals, plus REJECTED_NOT_ON_SERVER (recordings.py).
# DELETE_STORAGE_ENTRY (0.0.62) too: an old test recording in ~/bags goes
# from the device's disk. Its refusals are device_storage.delete_entry's.
# USE_NAV_MAP (0.0.29) too: it writes map files and restarts the nav stack,
# and moves nothing -- manual driving does not use the map. Its refusals (a
# walk, a run, a survey, nav not installed or not running) are command_sender's
# and map_sync's, which name them.
# SKIP_MOVING_SEARCH (0.0.29) too: a flag file in the survey being processed,
# which stops the device's search early. It starts nothing, so a map being
# sent to the robot does not lock it out (not MAP_SYNC_LOCKED). Its refusal
# (nothing processing) is the survey controller's.
# PROCESS_SURVEY_NOW and SET_SURVEY_QUEUE (0.0.60) too: they start or allow the
# device's own CPU work on a recording and move nothing. Their refusals (an
# unknown id, a survey recording or processing) are the queue's.
# SET_SITE (0.0.29) too: it writes the site choice and restarts the bridge,
# and moves nothing. Its refusals (a walk, a run, a survey) are
# command_sender's, which name them.
# SET_DETECTION (0.0.31) too: it writes the operator's AI detection setting,
# which perception -- its own unit -- reads. It moves nothing and needs
# neither the robot nor its battery, so it is accepted from anyone, while a
# mission runs (MISSION_SHARED_COMMAND_TYPES; and a program may carry it), while
# a survey holds the lidar (the survey's hold keeps detection off regardless),
# in passive, fallen, and at any battery. Under the E-Stop latch it is refused
# like every setting here: that is the convention, not a judgement about
# detection.
SETTING_COMMAND_TYPES = frozenset({"FIND_MOVING", "SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE", "SYNC_MAP",
                                   "SET_NAV_STUCK_POLICY", "REPROCESS_SURVEY", "SET_SURVEY_KEEP",
                                   "DELETE_SURVEY_RECORDING", "DELETE_SURVEY_CAMERAS", "DELETE_STORAGE_ENTRY",
                                   "USE_NAV_MAP", "SKIP_MOVING_SEARCH",
                                   "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE",
                                   "SET_SITE", "SET_DETECTION",
                                   # Greeter mode's setting (0.0.36): a file on
                                   # the device and the watcher's rules. It
                                   # moves nothing itself. Turning it OFF is
                                   # approved even under the E-Stop latch
                                   # (check()): switching off an autonomous
                                   # behaviour must never be refused.
                                   "SET_GREETER",
                                   # Setting the device clock (0.0.40): the
                                   # system clock, not the robot. The handler
                                   # refuses it while anything is under way.
                                   "SYNC_CLOCK",
                                   # The idle safe stop (0.0.47): how long
                                   # with no command before the bridge lies
                                   # the robot down. A file on the device and
                                   # IdleMonitor's timer; it moves nothing, so
                                   # from anyone and at any battery. Under the
                                   # E-Stop latch it is refused like every
                                   # setting here (the convention).
                                   "SET_IDLE_TIMEOUT",
                                   # The connection mode (0.0.49): roverhub-mode
                                   # switches the device's broker and restarts
                                   # the bridge; it moves nothing. Not
                                   # owner-gated: taking control first would
                                   # make the robot busy, and the switch would
                                   # refuse itself. The handler refuses it
                                   # unless the robot is idle.
                                   "SET_CONNECTION_MODE",
                                   # Saved WiFi (0.0.52): the root helper
                                   # changes NetworkManager's profiles; it
                                   # moves nothing. Saving and forgetting are
                                   # allowed while busy; the handler refuses
                                   # SWITCH_WIFI unless the robot is idle.
                                   "SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI"})


# --- Battery tiers (operator ruling 2026-10-30) --------------------------------
# The battery gate guards NEW work. It never stands between an operator and
# making the robot safe. Until 2026-10-30 everything but a handful of
# silence/stop commands was refused under SAFETY_MIN_BATTERY_PCT, so a robot
# that dipped under 15% in the field could not be taken over, driven back, sat
# or safe-stopped -- only E-Stopped, which drops it into `passive` wherever it
# stands. Three tiers instead, by command type (and SET_STATE target):
#
# 1. Always allowed, at any reading, unknown included: E-Stop and its release,
#    ending a run, silencing the robot, handing control back, lights, snapshots,
#    speech, and SET_STATE to the robot type's sit or safe-stop target
#    (`stand_down` / `ready`). Also SET_STATE to the gesture the robot is
#    performing right now: re-sending a held gesture is how it is stopped
#    (`wave` waits for a second `wave`), so it is a stop, not new work
#    (review 2026-10-30). Each one either makes the robot safer or moves
#    nothing. Never `passive`: that is refused REJECTED_PASSIVE_IS_ESTOP
#    before the battery is looked at. RELEASE_CONTROL is only tier 1 because
#    command_sender never stands a low robot up on release (release_lies_down).
# 2. Drive-home, allowed down to SAFETY_DRIVE_FLOOR_BATTERY_PCT: taking control,
#    driving, gait/speed/avoidance, and SET_STATE to the stand target or a
#    velocity gait -- what an operator needs to walk a low robot back. Below
#    the floor they are refused REJECTED_BATTERY_CRITICAL: a robot that may
#    collapse mid-step is safer lying down where it is. With no reading at all
#    they are refused REJECTED_BATTERY_UNKNOWN, which the console words as
#    "unknown" rather than "critically low" (ruling 2026-10-30).
# 3. New work, refused below SAFETY_MIN_BATTERY_PCT (REJECTED_LOW_BATTERY) and
#    on an unknown reading (REJECTED_BATTERY_UNKNOWN), as before: starting a
#    mission, distance moves, velocity sequences, mode change, balance/pose,
#    and every other SET_STATE target (gestures, atomic actions).
#
# Every tier still meets every other gate first: the E-Stop latch, the owner
# check, the passive locks, unsupported states and gaits. A mission's steps
# meet the same tiers; a run that crosses the threshold ends itself
# (mission_executor, `lowBattery`). SAFETY_MIN_BATTERY_PCT=0 turns all of this
# off, as it always has (a gRPC-only host has no reading to gate on).
# NAV_CANCEL ends a walk and RESET_POSITION moves nothing (it seeds the
# localiser), so both are tier 1. NAV_GOTO is new work and falls through to
# tier 3 like every type not listed here. RETURN (Return home) is drive-home
# since 0.0.46 (battery return, spec 2026-12-10 §C.4): the walk home for a
# battery swap must still go below 15 %, down to the floor, and an operator's
# Return home is the same walk -- the 2026-11-26 call "Return home has
# NAV_GOTO's battery tier" reversed, as it anticipated.
# STOP_SURVEY ends a recording and the settings move nothing (0.0.23):
# tier 1. START_SURVEY is new work (tier 3).
BATTERY_ALWAYS_COMMAND_TYPES = frozenset({
    "ESTOP", "RESET_ESTOP", "STOP_SPEAK", "SET_SPEAK_VOLUME", "STOP_MISSION",
    # Storing a run's gait override moves nothing (0.0.50); the walk that
    # applies it meets its own tier.
    "SET_RUN_GAIT",
    "RELEASE_CONTROL", "LED_SIGNAL", "SNAPSHOT", "SPEAK",
    "NAV_CANCEL", "RESET_POSITION",
    # Changing floor (0.0.45) moves nothing: it re-seeds the localiser.
    "SET_FLOOR",
    "STOP_SURVEY", "FIND_MOVING", "SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE",
    "SYNC_MAP", "SET_NAV_STUCK_POLICY", "REPROCESS_SURVEY", "SET_SURVEY_KEEP", "DELETE_SURVEY_RECORDING",
    "DELETE_SURVEY_CAMERAS", "DELETE_STORAGE_ENTRY",
    "USE_NAV_MAP", "SKIP_MOVING_SEARCH", "SET_SITE",
    # The survey queue's two commands (0.0.60) move nothing.
    "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE",
    # Switching AI detection (0.0.31) is a file perception reads.
    "SET_DETECTION",
    # Greeter mode's setting (0.0.36) moves nothing.
    "SET_GREETER",
    # Nor does setting the device clock (0.0.40).
    "SYNC_CLOCK",
    # Nor does switching the connection mode (0.0.49).
    "SET_CONNECTION_MODE",
    # Nor does saving, forgetting or switching a WiFi network (0.0.52).
    "SAVE_WIFI", "FORGET_WIFI", "SWITCH_WIFI",
})
BATTERY_DRIVE_HOME_COMMAND_TYPES = frozenset({
    "TAKE_CONTROL", "DRIVE", "SET_GAIT", "SET_SPEED_RATIO", "SET_OBSTACLE_AVOIDANCE",
    "RETURN",
})

BatteryTier = Literal["always", "drive_home", "new_work"]


# A fallen robot is not walked, nor its legs worked (2026-11-10 audit and its
# follow-up). Like PASSIVE_LOCKED_COMMAND_TYPES, a set of what is refused
# rather than of what is allowed, so everything an operator needs to recover
# the robot stays available: ESTOP, RESET_ESTOP, RELEASE_CONTROL,
# STOP_MISSION, NAV_CANCEL, TAKE_CONTROL, and every SET_STATE (standing a
# fallen robot back up, `recovery` included, is a state command). Locked:
#   - the walks: DRIVE and VELOCITY_SEQUENCE unless every velocity is zero
#     (the key let go -- drive_is_stop / velocity_sequence_is_stop), LINE_WALK,
#     ROTATE, CIRCLE;
#   - balance and pose: the vendored SDK's wrappers (robot_client.py
#     _balance_motion, balance_sequence, _pose_motion) all lead their sequence
#     with a `balance_stand` motion and then move the body on the legs, so on
#     a robot lying on its side they command the legs into a stand.
# NAV_GOTO is refused by the nav supervisor (`robot_fallen`) and START_MISSION
# by the executor (REJECTED_ROBOT_FALLEN). "fallen" is posture_detector's
# committed answer, already debounced by its sustain window; "unknown" is
# never fallen.
FALLEN_LOCKED_COMMAND_TYPES = frozenset({
    "DRIVE", "VELOCITY_SEQUENCE", "LINE_WALK", "ROTATE", "CIRCLE",
    "BALANCE_AXIS", "BALANCE_NEUTRAL", "BALANCE_SEQUENCE", "DYNAMIC_POSE", "STATIC_POSE",
    # Switches the leg configuration (parallel <-> X): it moves the legs.
    "CHANGE_MODE",
    # A greeting (0.0.36) waves and may dance.
    "GREET",
})


def velocity_sequence_is_stop(params: Optional[dict]) -> bool:
    """A VELOCITY_SEQUENCE whose every step's vx, vy and vyaw read as zero.
    Steps are (vx, vy, vyaw, duration). Missing or malformed steps, and
    anything unreadable, NaN included, are not a stop (fail closed)."""
    if params is None:
        return False
    steps = params.get("steps")
    if not isinstance(steps, (list, tuple)):
        return False
    try:
        return all(
            isinstance(step, (list, tuple)) and len(step) >= 3
            and all(float(component) == 0.0 for component in step[:3])
            for step in steps
        )
    except (TypeError, ValueError):
        return False


def blind_motion(command_type: str, params: Optional[dict]) -> bool:
    """Whether a program step walks the robot somewhere without looking
    (route missions, 0.0.16; route_checks refuses it on a nav bridge):
    LINE_WALK, CIRCLE, and a VELOCITY_SEQUENCE with any step's vx or vy not
    zero. Unreadable steps count as walking (fail closed). ROTATE, and a
    sequence that only turns, stay on the spot."""
    if command_type in ("LINE_WALK", "CIRCLE"):
        return True
    if command_type != "VELOCITY_SEQUENCE":
        return False
    steps = (params or {}).get("steps")
    if not isinstance(steps, (list, tuple)):
        return True
    try:
        return not all(
            isinstance(step, (list, tuple)) and len(step) >= 2
            and float(step[0]) == 0.0 and float(step[1]) == 0.0
            for step in steps
        )
    except (TypeError, ValueError):
        return True


def _fall_exempt(command_type: str, params: Optional[dict]) -> bool:
    """A locked command that does not move anything after all."""
    if command_type == "DRIVE":
        return drive_is_stop(params)
    if command_type == "VELOCITY_SEQUENCE":
        return velocity_sequence_is_stop(params)
    return False


def drive_is_stop(params: Optional[dict]) -> bool:
    """A DRIVE whose vx, vy and vyaw all read as zero (absent counts as zero,
    as command_sender reads them). No params at all (a caller that gave the
    gate none) and anything unreadable, NaN included, is not a stop: the fall
    rule fails closed."""
    if params is None:
        return False
    try:
        return all(float(params.get(axis, 0.0)) == 0.0 for axis in ("vx", "vy", "vyaw"))
    except (TypeError, ValueError):
        return False


def battery_tier(
    command_type: str, state: Optional[str], caps: RobotCapabilities,
    sdk_state: Optional[str] = None,
) -> BatteryTier:
    """Which battery tier a command falls in (see above). SET_STATE is judged
    by its target, read from the connected robot type's capability table, and
    by the robot's current state (re-sending a running gesture stops it)."""
    if command_type in BATTERY_ALWAYS_COMMAND_TYPES:
        return "always"
    if command_type in BATTERY_DRIVE_HOME_COMMAND_TYPES:
        return "drive_home"
    if command_type == "SET_STATE" and state is not None and state != caps.passive_state:
        if state in (caps.sit_state, caps.safe_stop_state):
            return "always"
        if state == sdk_state and state in GESTURE_SDK_STATES:
            return "always"
        if state == caps.stand_state or state in getattr(caps, "selectable_gaits", caps.velocity_gaits):
            return "drive_home"
    return "new_work"


def greet_rejection(sdk_state: Optional[str], robot_type: Optional[str], params: Optional[dict],
                    caps: RobotCapabilities) -> Optional[str]:
    """Why a GREET may not start from here, or None (spec 2026-11-26): a wheel
    robot has no `wave`; a robot lying down (`stand_down`, `ready`, `passive`)
    is not stood up by a greeting; anything but holding a stand -- getting up,
    driving, mid-gesture, unknown -- is not standing; and a dance the robot
    does not have is refused rather than relayed."""
    if robot_type == "wheel" or "wave" not in caps.valid_states:
        return "REJECTED_UNSUPPORTED_ON_WHEEL"
    if sdk_state in PASSIVE_SDK_STATES:
        return "REJECTED_ROBOT_LYING_DOWN"
    if sdk_state not in GREET_STANDING_SDK_STATES:
        return "REJECTED_NOT_STANDING"
    dance = (params or {}).get("dance")
    if dance is not None and dance not in caps.valid_states and dance not in getattr(
            caps, "atomic_actions", frozenset()):
        return "REJECTED_STATE_UNSUPPORTED"
    return None


def mission_step_allowed(command_type: str) -> bool:
    """Whether a mission program may carry this command type as a step: wired
    (the bridge handles it) and not part of the control plane."""
    return command_type in WIRED_COMMAND_TYPES and command_type not in MISSION_FORBIDDEN_STEP_TYPES


def mission_command_allowed(command_type: str) -> bool:
    """Whether the gate accepts this command type from a mission: a program
    step, or the NAV_GOTO a route's NavStep is sent as."""
    return command_type in WIRED_COMMAND_TYPES and command_type not in MISSION_FORBIDDEN_COMMAND_TYPES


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
        # (owner, goal command id) of a staircase walk finishing a deferred
        # E-Stop, or None. See begin_stairs_finish.
        self._stairs_finish: Optional[Tuple[str, Optional[str]]] = None
        self._control_owner: Optional[str] = None
        # Called (on the loop thread) whenever control_owner changes, so the
        # retained /state carries the new owner at once rather than on the
        # next heartbeat (spec 2026-10-29 section 7.4; final review M6). main
        # wires it to the state publish. A failure in it never affects the hold.
        self.on_control_change: Optional[Callable[[], None]] = None
        # The robot's posture ("upright" | "fallen" | "unknown"), for the fall
        # rule here and the nav supervisor's. main wires it to posture_detector;
        # until then it reads "unknown", the detector's own starting value --
        # and a gRPC-only host's forever -- which is never fallen.
        self.posture_source: Callable[[], str] = lambda: "unknown"
        # Called (on the loop thread) after the E-Stop latch or the control
        # owner changes, so a restarted bridge can restore both
        # (bridge_state.py, tracker 2-05). It only queues a write, and a
        # failure in it never affects the latch or the hold.
        self.on_persist: Optional[Callable[[], None]] = None
        # Whether a survey has the lidar (survey_controller.lidar_held). main
        # wires it; until then -- and on a bridge without surveys -- False.
        self.survey_source: Callable[[], bool] = lambda: False
        # Whether a survey being added to a map floor (0.0.57) is locating the
        # robot or starting its recorder (survey_controller.drive_blocked):
        # DRIVE is refused then, so the located pose is where the recording
        # starts. main wires it; until then False.
        self.survey_drive_source: Callable[[], bool] = lambda: False
        # Why the robot is moving now (a drive in progress, measured motion),
        # or None. main wires it (make_robot_moving); until then None.
        self.moving_source: Callable[[], Optional[str]] = lambda: None
        # Whether a map is being sent to the robot (map_sync.MapSync.active,
        # 0.0.26). main wires it; until then -- and with nav off -- False.
        self.map_sync_source: Callable[[], bool] = lambda: False

    def _map_sync_active(self) -> bool:
        try:
            return bool(self.map_sync_source())
        except Exception:  # noqa: BLE001 -- fail closed: the map may be half-replaced
            logger.exception("map sync source failed; treating a map sync as active")
            return True

    def _survey_active(self) -> bool:
        try:
            return bool(self.survey_source())
        except Exception:  # noqa: BLE001 -- fail closed: a survey may hold the lidar
            logger.exception("survey source failed; treating a survey as active")
            return True

    def _survey_drive_blocked(self) -> bool:
        try:
            return bool(self.survey_drive_source())
        except Exception:  # noqa: BLE001 -- fail closed: the robot may be being located
            logger.exception("survey drive source failed; treating DRIVE as blocked")
            return True

    def _mount_change_blocked(self) -> Optional[str]:
        """Why the lidar's mount may not change now (SETTING_COMMAND_TYPES),
        or None. A source that fails counts as moving."""
        if self.nav_holds_control:
            return "a nav goal is walking"
        if self.mission_holds_control:
            return "a mission is running"
        if self._survey_active():
            return "a survey is recording"
        try:
            return self.moving_source()
        except Exception:  # noqa: BLE001 -- fail closed
            logger.exception("moving source failed; treating the robot as moving")
            return "unknown"

    @property
    def robot_fallen(self) -> bool:
        return self.posture_source() == "fallen"

    @property
    def estop_active(self) -> bool:
        return self._estop_active

    def trigger_estop(self) -> None:
        if self._estop_active:
            return
        self._estop_active = True
        self._persist()

    def clear_estop(self) -> None:
        # Release E-Stop: nothing is owed to the latch any more, so no
        # staircase finish is exempt from it either.
        self._stairs_finish = None
        if not self._estop_active:
            return
        self._estop_active = False
        self._persist()

    def restore(self, estop_latched: bool, control_owner: Optional[str]) -> None:
        """Start from what the previous bridge left (bridge_state.py), before
        any command is accepted. Calls no listener: nothing changed, and nothing
        is listening yet. A staircase finish is never restored."""
        self._estop_active = bool(estop_latched)
        self._control_owner = control_owner
        self._stairs_finish = None

    # --- a deferred E-Stop finishing a flight (spec 2026-12-12 section 1) -----------
    #
    # An E-Stop on a flight is latched at once, but the robot walks STRAIGHT ON
    # to the next level ground before `emergency` (never cut on a flight). With
    # STAIRS_MODE=nav2 that walk is Nav2 goals, which the latch refuses. So the
    # Nav2 stairs walk -- and nothing else -- registers here while it finishes:
    # its run's owner, and the command id of the one goal it is about to send.
    # Exactly that NAV_GOTO passes the latch in check(), and the nav supervisor
    # lets a goal armed under that owner drive (stairs_finish_drives). Set only
    # while latched, cleared when the walk ends however it ends, by Release
    # E-Stop, and never restored after a restart.

    @property
    def stairs_finish_owner(self) -> Optional[str]:
        finish = self._stairs_finish
        return finish[0] if finish is not None else None

    def begin_stairs_finish(self, owner: str) -> None:
        """The Nav2 stairs walk owes a deferred E-Stop and finishes as
        `owner` (its run's hold). Only under the latch."""
        if self._estop_active and owner:
            self._stairs_finish = (owner, None)

    def admit_stairs_finish_goal(self, command_id: str) -> None:
        """The next finishing goal's NAV_GOTO command id (one at a time)."""
        if self._stairs_finish is not None:
            self._stairs_finish = (self._stairs_finish[0], command_id)

    def end_stairs_finish(self) -> None:
        self._stairs_finish = None

    def stairs_finish_admits(self, command_type: str, initiated_by: Optional[str],
                             command_id: Optional[str]) -> bool:
        """Whether this command is the finishing staircase walk's own goal,
        which the E-Stop latch lets through. NAV_GOTO only, from the
        registered owner, with the registered command id."""
        finish = self._stairs_finish
        return (self._estop_active and finish is not None and command_type == "NAV_GOTO"
                and initiated_by is not None and initiated_by == finish[0]
                and command_id is not None and command_id == finish[1])

    def stairs_finish_drives(self, owner: Optional[str]) -> bool:
        """Whether a nav goal armed under `owner` may keep driving under the
        latch: it is the finishing staircase walk's."""
        finish = self._stairs_finish
        return self._estop_active and finish is not None and owner is not None and owner == finish[0]

    def _persist(self) -> None:
        persist = self.on_persist
        if persist is not None:
            try:
                persist()
            except Exception:
                logger.exception("persisting the E-Stop latch / control owner failed")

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
        self._persist()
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

    @property
    def nav_holds_control(self) -> bool:
        """True while a nav goal, not an operator, owns control."""
        owner = self._control_owner
        return owner is not None and owner.startswith(NAV_OWNER_PREFIX)

    def battery_rejection(self, tier: BatteryTier, battery_percent: Optional[float]) -> Optional[str]:
        """The rejection code the battery gate gives a command in `tier`, or None.

        A threshold of 0 is the explicit opt-out from battery gating, and the
        only correct setting for a gRPC-only deployment: gRPC exposes no
        battery field at all, so there is nothing to gate on. Any threshold
        above 0 asserts "I have a real reading and I want it enforced", which
        makes an absent reading a rejection rather than a silent pass -- for
        new work and the drive-home commands alike, never for tier 1.

        Previously battery_percent was a plain float that fell back to 0.0
        when unknown, so a gRPC-only host rejected EVERY command as
        REJECTED_LOW_BATTERY -- and the deployed Jetson worked around that by
        setting the threshold to 0, which also defeated the gate for real DDS
        readings. Splitting the two cases is what lets a real threshold be
        restored. See docs/audit/2026-08-12-prd-vs-sdk-direction-audit.md F1.

        RESET_ESTOP is tier 1. Measured on the Pi 2026-10-16: the E-Stop was
        accepted and the release was then refused REJECTED_BATTERY_UNKNOWN, so
        E_STOP became a one-way trip on exactly the hosts the F1 split exists
        to support. Releasing the latch brings the robot to `ready` at most --
        lying down, never standing -- and a robot that is both E-Stopped and
        flat is the one an operator most needs to recover. The same reasoning,
        generalised, is the whole of tier 1 (operator ruling 2026-10-30): the
        gate guards new work, never making the robot safe.
        """
        threshold = self._config.safety_min_battery_pct
        if threshold <= 0 or tier == "always":
            return None
        if tier == "drive_home":
            floor = self._config.safety_drive_floor_battery_pct
            if floor <= 0:
                return None
            # Unknown is not "critically low": the console says which it is.
            if battery_percent is None:
                return "REJECTED_BATTERY_UNKNOWN"
            if battery_percent < floor:
                return "REJECTED_BATTERY_CRITICAL"
            return None
        if battery_percent is None:
            return "REJECTED_BATTERY_UNKNOWN"
        if battery_percent < threshold:
            return "REJECTED_LOW_BATTERY"
        return None

    @property
    def min_battery_pct(self) -> float:
        """SAFETY_MIN_BATTERY_PCT: 0 means no battery gating (and so no
        battery return, 0.0.46)."""
        return self._config.safety_min_battery_pct

    def release_lies_down(self, battery_percent: Optional[float]) -> bool:
        """Whether RELEASE_CONTROL must send the safe-stop state rather than
        stand the robot up (review ruling 2026-10-30): battery gating is on and
        the reading is below the drive floor, or missing. Release is battery
        tier 1 -- it must always work -- so it may never be a way to stand a
        robot up that the battery could not carry (the console's 60 s
        auto-release included)."""
        if self._config.safety_min_battery_pct <= 0:
            return False
        if battery_percent is None:
            return True
        return battery_percent < self._config.safety_drive_floor_battery_pct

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
        params: Optional[dict] = None,
        resume_drives_home: bool = False,
        command_id: Optional[str] = None,
    ) -> SafetyCheckResult:
        """`resume_drives_home` (0.0.46): this RESUME continues a run's walk
        home for its battery after an E-Stop, so it is judged as drive-home
        work, as the walk itself is; any other RESUME stays new work."""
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
            and not mission_command_allowed(command_type)
        ):
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_NOT_ALLOWED_IN_MISSION")

        # Always allowed, whatever the robot's state: an E-Stop must never be
        # refused, and neither must silencing the robot. STOP_SPEAK moves nothing
        # and consumes no meaningful power, so gating it behind the battery
        # threshold or the E-Stop latch would mean an operator cannot stop a
        # blaring announcement precisely when things have gone wrong.
        # STOP_MISSION joins them: ending a run must work under any owner and
        # under the E-Stop latch, or a mission could not be called off.
        # NAV_CANCEL too, for the same reason (tap-to-walk, 2026-11-10):
        # stopping a walk must never be harder than starting one -- no owner,
        # no battery, not even the latch (E-Stop has already cancelled the
        # goal; a cancel then is a harmless no-op).
        # STOP_SURVEY too (0.0.23): ending a recording -- saving it or not --
        # must work from anyone, under the latch (E-Stop does not stop a
        # survey; the operator decides what becomes of it) and at any battery.
        # SKIP_MOVING_SEARCH too (0.0.29, ruling 2026-11-23): it moves nothing
        # and only stops the device's own CPU work, so the latch is no reason
        # to make the operator wait out the search.
        # SET_RUN_GAIT too (0.0.50): it only stores the run's gait override,
        # from any operator like STOP_MISSION; the executor applies it to a
        # walking run only, never under the latch (the walk that applies it
        # meets this gate as the mission's own NAV_GOTO).
        # PROCESS_SURVEY_NOW and SET_SURVEY_QUEUE too (0.0.60): they move
        # nothing, and the latch is no reason to refuse CPU work on a recording.
        if command_type in ("ESTOP", "STOP_SPEAK", "SET_SPEAK_VOLUME", "STOP_MISSION", "NAV_CANCEL",
                            "STOP_SURVEY", "SKIP_MOVING_SEARCH", "SET_RUN_GAIT",
                            "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE"):
            return SafetyCheckResult(approved=True)
        # Answering a stuck walk with "cancel" (0.0.27) is NAV_CANCEL by
        # another name: it only ends the walk. A route or a retry walks, and
        # meets every gate below like NAV_GOTO.
        if command_type == "NAV_RESOLVE" and isinstance(params, dict) and params.get("choice") == "cancel":
            return SafetyCheckResult(approved=True)
        # Turning Greeter mode off (0.0.36) only ever stops an autonomous
        # behaviour near people: from anyone, under the latch, at any battery.
        # Only a literal False -- anything else is a setting, checked below.
        if command_type == "SET_GREETER" and isinstance(params, dict) and params.get("enabled") is False:
            return SafetyCheckResult(approved=True)

        if (self._estop_active and command_type != "RESET_ESTOP"
                and not self.stairs_finish_admits(command_type, initiated_by, command_id)):
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_ESTOP")

        # See MAP_SYNC_LOCKED_COMMAND_TYPES.
        if command_type in MAP_SYNC_LOCKED_COMMAND_TYPES and self._map_sync_active():
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_MAP_SYNCING")

        # See SURVEY_LOCKED_COMMAND_TYPES.
        if command_type in SURVEY_LOCKED_COMMAND_TYPES and self._survey_active():
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_SURVEY_ACTIVE")
        # A merge start (0.0.57) locates the robot, then starts recording from
        # there: a drive in between would move the start away from the located
        # pose. Refused until the recorder runs (seconds); letting go of a key
        # (a zero DRIVE) never is. E-Stop was approved above.
        if (command_type == "DRIVE" and not drive_is_stop(params) and self._survey_drive_blocked()):
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_SURVEY_ACTIVE")

        # See SETTING_COMMAND_TYPES.
        if command_type in SETTING_COMMAND_TYPES:
            if command_type == "SET_LIDAR_MOUNT" and self._mount_change_blocked() is not None:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_ROBOT_MOVING")
            return SafetyCheckResult(approved=True)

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
            elif self.nav_holds_control:
                # A nav goal is automation acting for whoever tapped the map,
                # and anyone may end it. An operator taking control wins: the
                # goal is cancelled and DRIVE takes the channel (Review Focus
                # #4; command_sender does the cancelling). Never a mission or
                # another nav label: only a person takes over.
                operator_takeover = (
                    command_type == "TAKE_CONTROL"
                    and initiated_by is not None
                    and not initiated_by.startswith((MISSION_OWNER_PREFIX, NAV_OWNER_PREFIX))
                )
                skip_owner_check = (
                    operator_takeover
                    or command_type in NAV_SHARED_COMMAND_TYPES
                    or command_type in MISSION_SHARED_COMMAND_TYPES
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
        # See FALLEN_LOCKED_COMMAND_TYPES. `params` is the command's own (a
        # caller that passes none is read as moving).
        if (
            command_type in FALLEN_LOCKED_COMMAND_TYPES
            and self.robot_fallen
            and not _fall_exempt(command_type, params)
        ):
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_ROBOT_FALLEN")

        caps = capabilities_for(robot_type)

        # TAKE_CONTROL skips the connection check below, but not the battery:
        # it stands the robot up (command_sender.warm_up), so it is a
        # drive-home command, refused under the floor.
        if command_type == "TAKE_CONTROL":
            rejection = self.battery_rejection(battery_tier(command_type, state, caps), battery_percent)
            if rejection is not None:
                return SafetyCheckResult(approved=False, rejection_code=rejection)

        if command_type in ("TAKE_CONTROL", "RELEASE_CONTROL"):
            return SafetyCheckResult(approved=True)

        if command_type in QUAD_ONLY_COMMAND_TYPES and robot_type == "wheel":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_UNSUPPORTED_ON_WHEEL")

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
            if gait is not None:
                resolved_gait = gait
            elif command_type in GAIT_FOLLOWS_ROBOT_COMMAND_TYPES:
                resolved_gait = gait_for_sdk_state(sdk_state, robot_type)
            else:
                resolved_gait = caps.default_gait
            # SET_GAIT and DRIVE take the operator's gaits, rl included (driven
            # on /joy only); a VELOCITY_SEQUENCE is the SDK's, which refuses rl.
            allowed = caps.velocity_gaits if command_type == "VELOCITY_SEQUENCE" else selectable_gaits(robot_type)
            if resolved_gait not in allowed:
                return SafetyCheckResult(approved=False, rejection_code="REJECTED_GAIT_UNSUPPORTED")

        # A survey is the lidar's, not the robot's: it starts with the robot's
        # link down (and is then driven once it is back).
        if not sdk_connected and command_type != "START_SURVEY":
            return SafetyCheckResult(approved=False, rejection_code="REJECTED_NO_CONNECTION")

        # A greeting (0.0.36) starts only from a standing robot that has the
        # moves it is asked for. Lying down and not standing are told apart,
        # so the console can say which.
        if command_type == "GREET":
            rejection = greet_rejection(sdk_state, robot_type, params, caps)
            if rejection is not None:
                return SafetyCheckResult(approved=False, rejection_code=rejection)

        # The battery tiers (see BATTERY_ALWAYS_COMMAND_TYPES above).
        tier = battery_tier(command_type, state, caps, sdk_state)
        if command_type == "RESUME" and resume_drives_home:
            tier = "drive_home"
        rejection = self.battery_rejection(tier, battery_percent)
        if rejection is not None:
            return SafetyCheckResult(approved=False, rejection_code=rejection)

        clamped = None
        if speed_ratio is not None:
            clamped = min(speed_ratio, self._config.safety_max_speed_ratio)

        return SafetyCheckResult(
            approved=True, clamped_speed_ratio=clamped, resolved_gait=resolved_gait,
        )
