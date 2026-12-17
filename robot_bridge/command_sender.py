from __future__ import annotations

import asyncio
import logging
import math
import os
import time
from datetime import datetime
from typing import Callable, List, Optional

from pydantic import TypeAdapter, ValidationError

from clock import utc_now
import estop_marks
from dobot_adapter import ATOMIC_ACTION_SETTLE_S, STATE_SETTLE_S, DobotAdapter, SdkExecutionError
from greet import (
    GREET_ENDED_BY_STATE_COMMAND,
    GREET_ENDED_BY_STOP,
    GREET_REFUSED_WHILE_GREETING,
    ClipStore,
    GreetCancelled,
    GreetRoutine,
)
from greet import IN_PROGRESS as GREETING_IN_PROGRESS
from greeter import GREETER_INITIATOR, SETTINGS_ONLY_COMMANDS
from floors import floor_index_of
from map_integrity import map_hash_refusal
from mission_executor import MissionRejected
from nav_doors import parse_doors
from joy_driver import WALK_SWITCH_TIMEOUT_S
from nav_link import CLEAR_COSTMAPS_TIMEOUT_S, NavLinkError, PlacedPose
from nav_supervisor import nav_goal_gait
from nav_zones import goal_zone_rejection
from program_runner import UnknownStepKind, iter_steps
from robot_network import WIFI_COMMAND_TYPES  # saved WiFi (0.0.52); shared with command_intake
from route_checks import start_problem
from safety_manager import NAV_OWNER_PREFIX, SafetyManager, mission_step_allowed
from shared.schemas.commands import (
    MISSION_OWNER_PREFIX,
    Command,
    CommandStageEvent,
    NavGotoParams,
    ResetPositionParams,
    ResumeParams,
    SetRunGaitParams,
)
from shared.schemas import commands as _commands_schema
from shared.schemas import runs as _runs_schema
from shared.schemas.missions import CommandStep, ProgramStep
from shared.schemas.robot_capabilities import capabilities_for
from voice_lines import VoiceLines
from state_machine import GREET_STANDING_SDK_STATES, PASSIVE_SDK_STATES, DriveGait, selectable_gaits

logger = logging.getLogger("robot_bridge.command_sender")

AckHandler = Callable[[Command], None]
BatteryProvider = Callable[[], float]

ESTOP_TARGET_STATE = "emergency"

# Grace margin added on top of a command's own expected motion duration before
# it is declared timed out. Deliberately generous: distance-based moves
# (LINE_WALK/ROTATE/CIRCLE) declare no duration we can budget for, and a 3m walk
# at a low speed_ratio takes a while. Overridden from BridgeConfig.cmd_timeout_s.
DEFAULT_CMD_TIMEOUT_S = 30.0

# What the operator is told when a command cannot proceed because the robot is
# in `passive` -- its E-Stop state, which the SDK cannot leave on current
# firmware (safety_manager.PASSIVE_LOCKED_COMMAND_TYPES).
PASSIVE_NEEDS_REMOTE = (
    "the robot is in passive (its E-Stop state) and cannot be re-energised over the SDK "
    "-- restore it from the handheld remote, then stand it up"
)

# How long Release E-Stop waits for each step out of `passive` before giving
# up. The robot is already lying down, so every working step is quick (~2 s
# measured 2026-10-28); a step it is not going to make never arrives at all
# (see try_set_state).
PASSIVE_WAKE_TIMEOUT_S = 10.0

# Set position's match is "confirmed" when it lands this close to where the
# operator put the robot: a drag by eye is good to a few tens of centimetres
# and degrees, so a match inside that agrees with the operator. Further away
# it is "corrected" -- the 2026-11-11 placement that left AMCL 1.8 m and 75 deg
# off is the case it exists for. Either way the robot is placed at the match.
CONFIRM_DIST_M = 0.25
CONFIRM_YAW_DEG = 10.0

# A nav goal waiting for its position after a walk-check stop
# (nav_goals RE-CHECKING THE POSITION) ends, canceled with this reason, the
# moment one of these commands is received -- before any await, so its resend
# cannot slip in while the command asks the robot anything. ESTOP ends it with
# its own synchronous halt. The reasons are the ones each command already
# ends a walking goal with.
RECHECK_ENDED_BY = {
    "NAV_CANCEL": "operator",
    "NAV_GOTO": "superseded",
    # Return home (0.0.33) replaces the waiting goal as a NAV_GOTO does.
    "RETURN": "superseded",
    "START_MISSION": "superseded",
    "TAKE_CONTROL": "operator_took_control",
    "RELEASE_CONTROL": "release_control",
}


# stop_all_motion's reasons as the stairs controller's triggers (section 7).
STAIRS_TRIGGER_FOR_REASON = {
    "E-Stop": "estop",
    "operator took control": "take_control",
    "release of control": "take_control",
    # Only a person's stop ends a safe-stop hold: an operator's Stop mission
    # or a take-over. The running-time cap and anything unnamed are faults:
    # finish to level ground, or hold and keep calling.
    "Stop mission": "stop_mission",
    "time limit": "fault",
    "low battery": "low_battery",
    "battery unknown": "battery_unknown",
    "unreachable": "fault",
    "fallen": "fault",
    # Cloud loss has no effect on a climb: it applies once on level ground.
    "cloud lost": "pause",
}


def stairs_trigger_for(reason: str) -> str:
    return STAIRS_TRIGGER_FOR_REASON.get(reason, "fault")


def _no_ack(_command: Command) -> None:
    """The ack handler of a resent nav goal: its NAV_GOTO was acked once."""


def _wrap_deg(angle_deg: float) -> float:
    """Degrees wrapped to (-180, 180]."""
    wrapped = math.degrees(math.atan2(math.sin(math.radians(angle_deg)), math.cos(math.radians(angle_deg))))
    return 180.0 if wrapped <= -180.0 else wrapped


# Set position's 3-D check (_place_with_cloud): it ends within this long of
# the command's start -- the 2-D match, the find, and RESEED_SETTLE_S for TF --
# inside the console's 15 s ack deadline for RESET_POSITION
# (commandDeadline.ts). With less than PLACE_FIND_MIN_S left it is skipped.
PLACE_FIND_BUDGET_S = 11.0
PLACE_FIND_MIN_S = 2.5


def placement_result(x_m: float, y_m: float, heading_deg: float, placed: Optional[PlacedPose]) -> dict:
    """RESET_POSITION's ack `result` with nav on: where the robot was placed,
    and whether the lidar agreed. The console reads exactly these keys.

      confirmed    the scan's match is within CONFIRM_DIST_M / CONFIRM_YAW_DEG
                   of the operator's pose; placed at the match
      corrected    the match is further away; placed at the match
      unconfirmed  placed where the operator said; `reason` says why
                   ("no_scan", "no_map", "poor_fit", "ambiguous", or
                   "unavailable" when the relay gave no answer)

    Positions in cm, angles to a tenth of a degree, wrapped to (-180, 180];
    `turned_deg` is signed (match minus operator).
    """
    if placed is None or not placed.matched:
        return {"locate": {
            "outcome": "unconfirmed",
            "reason": "unavailable" if placed is None else placed.reason,
            "x_m": round(x_m, 2), "y_m": round(y_m, 2),
            "heading_deg": round(_wrap_deg(heading_deg), 1),
            "moved_m": 0.0, "turned_deg": 0.0,
            "fit": None if placed is None or placed.fit is None else round(placed.fit, 2),
        }}
    match_deg = math.degrees(placed.yaw_rad)
    moved = math.hypot(placed.x_m - x_m, placed.y_m - y_m)
    turned = _wrap_deg(match_deg - heading_deg)
    close = moved <= CONFIRM_DIST_M and abs(turned) <= CONFIRM_YAW_DEG
    return {"locate": {
        "outcome": "confirmed" if close else "corrected",
        "reason": None,
        "x_m": round(placed.x_m, 2), "y_m": round(placed.y_m, 2),
        "heading_deg": round(_wrap_deg(match_deg), 1),
        "moved_m": round(moved, 2), "turned_deg": round(turned, 1),
        "fit": None if placed.fit is None else round(placed.fit, 2),
    }}


# START_MISSION's steps arrive as JSON. Validated here, at the edge's own
# boundary, so a malformed program fails its start with a reason instead of
# failing somewhere mid-run (spec 2026-10-29 section 6.6).
_PROGRAM_STEPS = TypeAdapter(List[ProgramStep])


def _validated(model, params: Optional[dict], numeric: tuple):
    """`params` as `model`, validated at the edge's own boundary: the backend
    validates leniently and publishes the raw dict. A number sent as a string
    ("1.5") is read as the number; a bool is refused outright -- pydantic would
    read True as 1.0, a coordinate nobody meant. Raises SdkExecutionError
    ("REJECTED_INVALID_PARAMS: ...") naming the first problem."""
    params = params or {}
    for name in numeric:
        if isinstance(params.get(name), bool):
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: {name} must be a number, not {params[name]!r}")
    try:
        return model.model_validate(params)
    except ValidationError as exc:
        first = exc.errors()[0]
        where = ".".join(str(part) for part in first["loc"]) or "params"
        raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: {where}: {first['msg']}") from None


def _recently_pending(record) -> bool:
    """Whether a WifiChangeRecord / ModeSwitchRecord dict says a switch is
    still under way: `requested` or `switching`, at most
    WIFI_CHANGE_PENDING_S old. A record without a readable time is not."""
    if not isinstance(record, dict) or record.get("outcome") not in ("requested", "switching"):
        return False
    at = record.get("at")
    if isinstance(at, str):
        try:
            # Python 3.10 (the devices) reads no "Z" suffix.
            at = datetime.fromisoformat(at[:-1] + "+00:00" if at.endswith("Z") else at)
        except ValueError:
            return False
    if not isinstance(at, datetime) or at.tzinfo is None:
        return False
    age = (utc_now() - at).total_seconds()
    return 0 <= age < WIFI_CHANGE_PENDING_S


def _forbidden_step(steps: List[ProgramStep]) -> Optional[CommandStep]:
    """The first command step, at any depth, that a mission may not send
    (safety_manager.MISSION_FORBIDDEN_STEP_TYPES, or not wired), or None.
    Looks inside every step kind (iter_steps raises on one it does not know)."""
    return next((step for step in iter_steps(steps)
                 if isinstance(step, CommandStep) and not mission_step_allowed(step.type)), None)

# Index of the duration element in each command type's step tuples.
# VELOCITY_SEQUENCE steps are (vx, vy, vyaw, duration); BALANCE_SEQUENCE steps
# are (motion_id, value, duration, mode) -- see the SDK's velocity_sequence()
# and balance_sequence().
_STEP_DURATION_INDEX = {"VELOCITY_SEQUENCE": 3, "BALANCE_SEQUENCE": 2}

# Discrete motions that run through DobotAdapter._run_motion and can therefore
# be cancelled mid-flight by ESTOP / RELEASE_CONTROL (2026-08-12 audit F3).
# DRIVE is cancellable too, but through velocity_driver rather than this path.
CANCELLABLE_MOTION_TYPES = frozenset({
    "VELOCITY_SEQUENCE", "LINE_WALK", "ROTATE", "CIRCLE", "BALANCE_AXIS",
    "BALANCE_NEUTRAL", "BALANCE_SEQUENCE", "DYNAMIC_POSE", "STATIC_POSE",
})


# FIND_MOVING's ack completes when the search ends, carrying its result
# (moved_spots, or the error): the console follows the stages on survey/status
# meanwhile. Seconds when the survey's counts are kept, minutes when only the
# bag is; this bounds the WAIT, never the search (survey/status still ends it).
FIND_MOVING_BUDGET_S = 3600.0

# SYNC_MAP's wait beyond the cmd_timeout_s grace: the schema's
# SYNC_MAP_BUDGET_S (240 s), which map_sync keeps every sync inside (its
# downloads and its map reloads are each bounded), so the ack is never
# `timed_out` while the robot is still finishing. The sync is also shielded
# from the command's timeout: one that somehow outlives the wait still
# finishes, or restores the old files, by itself.
MAP_SYNC_BUDGET_S = float(getattr(_commands_schema, "SYNC_MAP_BUDGET_S", 240.0))

# USE_NAV_MAP's wait beyond the cmd_timeout_s grace: the schema's
# USE_NAV_MAP_BUDGET_S (300 s, 0.0.29) -- the downloads, building the files and
# the nav stack's restart, each bounded inside it by map_sync. Shielded like a
# sync: a wait that ends never cuts a switch half-way.
USE_NAV_MAP_BUDGET_S = float(getattr(_commands_schema, "USE_NAV_MAP_BUDGET_S", 300.0))

# RESET_POSITION outcomes that say the lidar vouched for the placement: the
# robot counts as localised on its map (BridgeRegistration.nav_localised).
LOCALISED_OUTCOMES = frozenset({"confirmed", "corrected"})

# REPROCESS_SURVEY's ack completes when the processing ends, like
# FIND_MOVING's: the schema's REPROCESS_SURVEY_BUDGET_S (3600 s, 0.0.29). It
# bounds the WAIT, never the run -- the processing is shielded from the
# command's timeout and ends on survey/status by itself.
REPROCESS_SURVEY_BUDGET_S = float(getattr(_commands_schema, "REPROCESS_SURVEY_BUDGET_S", 3600.0))


# START_SURVEY's wait beyond the cmd_timeout_s grace (0.0.60): a new survey
# may take over a queued recording's processing run, and the takeover waits up
# to survey_controller.TAKEOVER_WAIT_S (30 s) for that run to be fully gone,
# then the survey itself needs a few seconds to start. So the command's
# budget is cmd_timeout_s + 45 s (75 s by default) rather than the bare 30 s,
# which would time the command out while the takeover was still working.
SURVEY_TAKEOVER_WAIT_S = 45.0


def expected_duration_s(command: Command) -> float:
    """How long this command's own motion should take, from what it declares.

    The timeout budget is this PLUS `cmd_timeout_s`, so `cmd_timeout_s` is a
    grace margin rather than an absolute cap. Without that distinction a 30s
    velocity sequence would be killed by a 10s timeout while running perfectly,
    which is a worse failure than the hang the timeout exists to catch: the
    operator would see `timed_out` on a robot that is visibly moving, and might
    reasonably re-issue the command.

    Returns 0.0 for commands that declare no duration. Distance-based moves
    (LINE_WALK, ROTATE, CIRCLE) fall in that bucket -- the SDK reports no
    expected duration and we have no verified speed model to derive one, so they
    get the bare grace margin. That is why the margin's default is generous.
    """
    params = command.params or {}
    if command.type == "FIND_MOVING":
        return FIND_MOVING_BUDGET_S
    if command.type == "REPROCESS_SURVEY":
        return REPROCESS_SURVEY_BUDGET_S
    if command.type == "START_SURVEY":
        return SURVEY_TAKEOVER_WAIT_S
    if command.type == "SYNC_MAP":
        return MAP_SYNC_BUDGET_S
    if command.type == "USE_NAV_MAP":
        return USE_NAV_MAP_BUDGET_S
    if command.type == "SET_FLOOR":
        # floor_switch.SET_FLOOR_BUDGET_S: the swap and its relocalise.
        return SET_FLOOR_BUDGET_S
    if command.type == "NAV_RESOLVE" and params.get("choice") == "retry":
        # The costmaps are cleared before the goal is sent again.
        return CLEAR_COSTMAPS_TIMEOUT_S
    if command.type == "GREET":
        return greet_budget_s(params)
    if command.type == "SET_STATE":
        # A gesture runs during the adapter's post-transition wait, which can
        # far outlast the grace margin (dance0: 126.5 s).
        state = params.get("state", "")
        return ATOMIC_ACTION_SETTLE_S.get(state, STATE_SETTLE_S.get(state, 0.0))
    step_index = _STEP_DURATION_INDEX.get(command.type)
    if step_index is not None:
        return float(sum(step[step_index] for step in params.get("steps", [])))
    duration = params.get("duration")
    return float(duration) if duration is not None else 0.0


def _volume_fraction(params: dict) -> float:
    """SPEAK / SET_SPEAK_VOLUME's `volume`, 0-100 from the UI, as 0.0-1.0.
    Clamped rather than trusted: this is the edge's own validation boundary, and
    a value above 100 would clip the audio while a negative one would invert
    every sample. Missing or unreadable means full volume."""
    volume_pct = params.get("volume", 100)
    try:
        volume_pct = float(volume_pct)
    except (TypeError, ValueError):
        volume_pct = 100.0
    return max(0.0, min(100.0, volume_pct)) / 100.0


# SET_FLOOR (0.0.45): the swap's own budget (floor_switch.py); the command's
# timeout is this plus the grace margin.
SET_FLOOR_BUDGET_S = 15.0


def _chosen_floor(map_id: str) -> Optional[int]:
    """The floor "Use this map" chose, when it chose `map_id`; else None (no
    choice, another map's, or a choice that cannot be read -- map_sync then
    refuses on its own reading of the same file)."""
    import nav_map_choice

    try:
        choice = nav_map_choice.read()
    except (OSError, ValueError):  # NavMapChoiceError is a ValueError
        return None
    if choice is None or choice.map_id != map_id:
        return None
    return choice.floor_index


# "Move to site" (SET_SITE): refused REJECTED_SITE_MOVING from the moment its
# files start moving until the bridge has restarted -- or, if the move fails,
# until it has failed (final review M1). New work only: E-Stop and everything
# that stops or releases the robot are never in here.
# Checked three times: at entry, again at dispatch beside the motion epoch
# (a command can be past the entry gate, awaiting the robot, when a move
# starts), and at the top of _execute (wait_for runs it as a task, so a move
# can start in between) -- and _set_site checks it itself (fix round 2).
SITE_MOVE_LOCKED_COMMAND_TYPES = frozenset({
    "SET_SITE", "USE_NAV_MAP", "SYNC_MAP", "START_SURVEY", "REPROCESS_SURVEY", "DELETE_SURVEY_RECORDING",
    "DELETE_SURVEY_CAMERAS", "SET_SURVEY_KEEP", "START_MISSION", "TAKE_CONTROL", "FIND_MOVING", "NAV_GOTO", "RESET_POSITION",
    # The survey queue (0.0.60): taking a recording first is new work; the
    # setting follows SET_SURVEY_KEEP.
    "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE",
    "SET_LIDAR_MOUNT", "RETURN",
    "SET_FLOOR",
    # The connection mode switch restarts the bridge too (0.0.49).
    "SET_CONNECTION_MODE",
})
# A WiFi switch or a connection mode switch recorded `requested`/`switching`
# this recently is still under way (roverhub-net's own PENDING_S).
WIFI_CHANGE_PENDING_S = 120.0
SITE_MOVING_REFUSAL = ("REJECTED_SITE_MOVING: the robot is moving to another site and its bridge is restarting "
                       "-- try again once it is back online there")

# RETURN (Return home, 0.0.33) while a mission run exists, running or paused
# (designer's call 9). NAV_GOTO is stopped by a running run only because the
# mission holds control; a paused run -- an E-Stop pause lets go of that hold
# -- is guarded only in the console. RETURN gets the check on the bridge
# (whether NAV_GOTO should too is a follow-up). After an E-Stop the choice is
# Resume, or Stop mission then Return home.
RETURN_RUN_ACTIVE_REFUSAL = ("REJECTED_RUN_ACTIVE: a mission run is active on this robot "
                             "-- resume it, or stop it, before returning home")

# ReturnParams (0.0.33). getattr: a device whose shared/ is older refuses
# RETURN with a reason rather than failing to import.
_ReturnParams = getattr(_commands_schema, "ReturnParams", None)

# START_MISSION's battery-return keys (0.0.46, runs.StartMissionPartParams).
# getattr: a device whose shared/ is older runs every mission as before.
_StartMissionPartParams = getattr(_runs_schema, "StartMissionPartParams", None)

# A mission's RETURN that is not its battery return (0.0.46): a program may
# never carry one, and the gate lets the executor's own through.
MISSION_RETURN_REFUSAL = "REJECTED_NOT_ALLOWED_IN_MISSION"

# What an old shared/ refusal says to do about it.
UPDATE_SHARED_0_0_29 = "update the device's shared/ to 0.0.29 with update_edge.sh"
UPDATE_SHARED_0_0_60 = "update the device's shared/ to 0.0.60 with update_edge.sh"

# Adding a survey to a map floor (0.0.57). An older shared/ has no `merge` on
# StartSurveyParams / ReprocessSurveyParams, and pydantic drops unknown fields:
# such a bridge would REPLACE the floor the operator asked to add to. So these
# raw params, sent to a schema without `merge`, are refused.
MERGE_PARAM_NAMES = ("merge", "map_hash", "merge_id", "window_start_s", "window_end_s", "seed")


def _survey_schema():
    """shared.schemas.survey (present: the controller was built on it)."""
    from shared.schemas import survey
    return survey


def _merge_asked_of_old_schema(model, params: dict) -> bool:
    # `merge` counts when true (false is the default an old schema honours);
    # the others whenever present, so window_start_s=0.0 counts.
    asked = bool(params.get("merge")) or any(params.get(name) is not None
                                             for name in MERGE_PARAM_NAMES if name != "merge")
    return asked and "merge" not in getattr(model, "model_fields", {})

# The Greet button and Greeter mode (0.0.36, greet.py / greeter.py). getattr
# and a guarded import: a device whose shared/ is older still starts, and
# refuses both with what to do about it.
try:
    from shared.schemas import greeter as _greeter_schema
except ImportError:  # shared/ older than 0.0.36
    _greeter_schema = None
_GreetParams = getattr(_greeter_schema, "GreetParams", None)
_SetGreeterParams = getattr(_greeter_schema, "SetGreeterParams", None)
UPDATE_SHARED_0_0_36 = ("REJECTED_GREETER_UNAVAILABLE: this robot's shared/ is older than 0.0.36 -- "
                        "update the device's shared/ with update_edge.sh")

# A GREET while a mission run exists, running or paused (spec non-goal, v1:
# no greeting during a run). Ahead of the gate, like RETURN's, so a running
# run reads as itself rather than as its hold.
GREET_RUN_ACTIVE_REFUSAL = ("REJECTED_RUN_ACTIVE: a mission run is active on this robot "
                            "-- no greeting during a run")

# What the operator reads when the gate refuses a GREET: the gate's code, then
# why, in the "CODE: message" form the console already reads.
GREET_REFUSAL_MESSAGES = {
    "REJECTED_ESTOP": "the E-Stop is latched -- release it first",
    "REJECTED_ROBOT_IN_PASSIVE": "the robot is in passive (its E-Stop state)",
    "REJECTED_ROBOT_LYING_DOWN": "the robot is lying down -- stand it up first (a greeting never does)",
    "REJECTED_NOT_STANDING": "the robot is not standing still -- greet once it stands",
    "REJECTED_ROBOT_FALLEN": "the robot has fallen",
    "REJECTED_NOT_CONTROL_OWNER": "someone else has control of the robot",
    "REJECTED_LOW_BATTERY": "the battery is below the line for new work",
    "REJECTED_BATTERY_UNKNOWN": "the battery level is unknown",
    "REJECTED_UNSUPPORTED_ON_WHEEL": "a wheel robot cannot wave",
    "REJECTED_STATE_UNSUPPORTED": "this robot does not have that dance",
    "REJECTED_NO_CONNECTION": "the robot is not answering",
    "REJECTED_NOT_ALLOWED_IN_MISSION": "a mission may not greet",
}


def greet_budget_s(params: dict) -> float:
    """GREET's own motion time (expected_duration_s): the wave, the wave's
    end, the dance's settle and the stand afterwards, each with the
    adapter's default settle. The speech streams alongside."""
    try:
        wave_s = float(params.get("wave_seconds", 3.0))
    except (TypeError, ValueError):
        wave_s = 3.0
    dance = params.get("dance")
    dance_s = ATOMIC_ACTION_SETTLE_S.get(dance, STATE_SETTLE_S.get(dance, 2.0)) if dance else 0.0
    return max(0.0, wave_s) + dance_s + 3 * DobotAdapter.DEFAULT_STATE_SETTLE_S


def _move_site_files(site_id: str, restart_nav: Optional[Callable[[], object]] = None) -> None:
    """SET_SITE's files: the map choice removed, then the site choice written;
    on a failed write the map choice is put back as it was. Raises OSError
    (or site_choice.SiteChoiceError). Then, once both are on disk,
    `restart_nav` (MapSync.restart_nav_for_move): Nav2 must load what the
    restarted bridge reads (final review I2). Its failure is logged, never
    raised -- the move has happened."""
    import nav_map_choice
    import site_choice

    previous = nav_map_choice.read_bytes()
    # Both fsync their directory (the removal survives a power cut before the
    # restart, like the write).
    nav_map_choice.put_back(None)
    try:
        site_choice.write(site_id)
    except BaseException:
        try:
            nav_map_choice.put_back(previous)
        except OSError:
            logger.exception("could not put the map choice back in %s", nav_map_choice.choice_path())
        raise
    # The nav stack's env maps are .env's site's (nav_map_choice, THE ENV MAPS
    # AFTER A MOVE): off away from it, on again back there. Before the nav
    # restart, so the restarted stack reads it. Logged, never raised: the move
    # has happened.
    env_site_id = os.environ.get("SITE_ID", "site-dev")
    reason = None if site_id == env_site_id else (
        f"moved to site {site_id}: the maps in nav.env and NAV_MAP_ID in .env are site {env_site_id}'s, "
        f"so none is used here until \"Use this map\" chooses one")
    try:
        nav_map_choice.set_env_maps_off(reason)
    except OSError:
        logger.exception("moving to site %s: could not %s %s -- the nav stack may start on site %s's maps "
                         "until \"Use this map\"", site_id, "write" if reason else "remove",
                         nav_map_choice.env_maps_off_path(), env_site_id)
    if restart_nav is None:
        logger.warning("moving to site %s: nav is off on this bridge, so its nav stack is not restarted -- if "
                       "roverhub-nav runs here, restart it so it drops the old site's map", site_id)
        return
    try:
        restart_nav()
    except Exception:  # noqa: BLE001 -- never fail a move that has happened
        logger.exception("moving to site %s: restarting the nav stack failed", site_id)


class CommandSender:
    """Executes commands against dobot_adapter, gated by safety_manager,
    emitting ACK stage updates via on_ack. Covers the full wired command
    surface -- see shared.schemas.commands.WIRED_COMMAND_TYPES. Only one
    command executes at a time (docs/04-edge-bridge.md SS3.5 -- this
    build has no queueing since nothing yet issues overlapping commands)."""

    def __init__(
        self,
        adapter: DobotAdapter,
        safety: SafetyManager,
        on_ack: AckHandler,
        battery_percent_provider: BatteryProvider,
        clip_fetcher: Optional[Callable[[str], bytes]] = None,
        cmd_timeout_s: float = DEFAULT_CMD_TIMEOUT_S,
        velocity_driver=None,
        snapshot_capturer: Optional[Callable[[str], dict]] = None,
        nav=None,
        nav_unavailable_reason: Optional[str] = None,
        nav_map_id: Optional[str] = None,
        position_provider=None,
        nav_zone_gate=None,
        nav_locate_check: bool = True,
        nav_speed_ratio: Optional[int] = None,
        nav_map_hash=None,
        survey=None,
        survey_queue=None,
        survey_unavailable_reason: Optional[str] = None,
        calibration=None,
        map_sync=None,
        nav_stuck_policy=None,
        recordings_changed: Optional[Callable[[], None]] = None,
        storage_entries=None,
        nav_localised_changed: Optional[Callable[[bool], None]] = None,
        site_id: Optional[str] = None,
        restart_bridge: Optional[Callable[[str], None]] = None,
        drive_gait: Optional[DriveGait] = None,
        detection_setting_file: Optional[str] = None,
        greeter_setting_file: Optional[str] = None,
        greeter=None,
        clock_keeper=None,
        stairs=None,
        idle_setting_file: Optional[str] = None,
        idle_timeout_changed: Optional[Callable[[int], None]] = None,
        connection_mode=None,
        connection_mode_requested: Optional[Callable[[], None]] = None,
        robot_network=None,
        network_report: Optional[Callable[[], Optional[dict]]] = None,
        network_changed: Optional[Callable[[], None]] = None,
    ):
        # Saved WiFi (SAVE_WIFI / FORGET_WIFI / SWITCH_WIFI, 0.0.52;
        # robot_network.RobotNetwork): what asks the root helper roverhub-net
        # for a change; the latest NetworkReport (network_status.report),
        # for which network is in use and in range; and main's hook that
        # reads the network again and re-publishes the registration once a
        # change is asked for. None refuses all three
        # REJECTED_WIFI_UNAVAILABLE.
        self._robot_network = robot_network
        self._network_report = network_report
        self._network_changed = network_changed
        # The full params of a WiFi command being handled, by command_id:
        # command.params itself carries only params_for_ack's allow-list, so
        # no stage event (each publishes the whole command) carries the
        # sealed password. Dropped when the command ends.
        self._wifi_params: dict = {}
        # The robot's connection mode (SET_CONNECTION_MODE, 0.0.49;
        # connection_mode.ConnectionMode): what asks roverhub-mode for a
        # switch, and main's hook that sends the registration again once one
        # is scheduled -- so the console the robot is leaving keeps, retained,
        # where it went. None refuses SET_CONNECTION_MODE
        # REJECTED_MODE_SWITCH_UNAVAILABLE.
        self._connection_mode = connection_mode
        self._connection_mode_requested = connection_mode_requested
        # The idle safe stop (SET_IDLE_TIMEOUT, 0.0.47; idle_setting.py): where
        # it is kept, and main's hook that applies it to the running
        # IdleMonitor and publishes /state. None refuses SET_IDLE_TIMEOUT
        # REJECTED_IDLE_TIMEOUT_UNAVAILABLE: a value nobody applies is a lie.
        self._idle_setting_file = idle_setting_file
        self._idle_timeout_changed = idle_timeout_changed
        # The stairs controller (stairs_controller.StairsController, 2026-12-10),
        # or None (STAIRS_ENABLED off): asked before any stop on a staircase.
        self._stairs = stairs
        # The ESTOP whose motor cut the stairs controller deferred (its
        # command_id): QoS 1 may deliver it twice, and a redelivery is not
        # the operator's second press.
        self._stairs_deferred_estop_id: Optional[str] = None
        # This bridge's staircases (staircases.StaircaseFile.lookup), for
        # START_MISSION's check of a Stairs step naming a staircaseId.
        self.staircase_lookup = None
        # The staircases the current run's route uses, as START_MISSION carried
        # them (params `staircases`, the backend's contract); read before the
        # file. Replaced by each START_MISSION.
        self._run_staircases: dict = {}
        self.run_building_hash: Optional[str] = None
        # {str(floor): content hash} of every floor this device holds
        # (main: the registration's nav_floor_hashes), for START_MISSION's
        # check of a leg on a floor the robot is not on yet (a route that
        # climbs, 0.0.45). None: only the active floor's legs can be checked.
        self.floor_hashes: Optional[Callable[[], dict]] = None
        # The greeting (GREET, 0.0.36; greet.py): one at a time, ended by the
        # commands greet.GREET_ENDED_BY_* name. Its clip is kept on the device
        # (greeter_setting.py), so Greeter mode still speaks with the cloud down.
        self._greeter_setting_file = greeter_setting_file
        # Setting the device's system clock (clock_setter.ClockKeeper, 0.0.40):
        # SYNC_CLOCK. None and SYNC_CLOCK is refused REJECTED_CLOCK_UNAVAILABLE.
        self._clock_keeper = clock_keeper
        self._clips = ClipStore(clip_fetcher, greeter_setting_file)
        # The door prompts' lines (0.0.43, voice_lines.py): a run's clips,
        # else the built-ins. Shared with the nav controller, which speaks them.
        self.voice_lines = VoiceLines(
            adapter, clip_fetcher, estop_active=lambda: safety.estop_active,
            volume=lambda: getattr(adapter, "speak_volume", 1.0))
        self.greeting = GreetRoutine(adapter, self._clips, estop_active=lambda: safety.estop_active)
        # Bumped by every command that ends a greeting, so a GREET approved a
        # moment before one never starts after it (checked at dispatch).
        self._greet_generation = 0
        # Greeter mode's watcher (greeter.Greeter): SET_GREETER applies the new
        # setting to it. None: the setting is only written.
        self._greeter = greeter
        # Where SET_DETECTION (0.0.31) writes the operator's AI detection
        # setting for perception (detection_setting.py). None or empty:
        # $DETECTION_SETTING_FILE, else ~/.local/state/roverhub/detection.json.
        self._detection_setting_file = detection_setting_file
        # The gait a DRIVE that names none drives in (state_machine.DriveGait).
        # main.py shares it with TelemetryReader, which publishes it.
        self._drive_gait = drive_gait if drive_gait is not None else DriveGait()
        # "Move to site" (SET_SITE, 0.0.29): the site this bridge runs at, and
        # the seam that ends the process once the move's ack is out, so
        # systemd (Restart=always) starts it again under the new site (main:
        # SiteRestart.request). None refuses SET_SITE: a bridge that cannot
        # restart itself would write the choice and stay where it is.
        self._site_id = site_id
        self._restart_bridge = restart_bridge
        # The SET_SITE file move in flight (_set_site), shielded from the
        # command's timeout so it never stops half-way; a timeout then waits
        # for it, unbounded (_settle_site_move), so the ack agrees with the files.
        self._site_move: Optional[asyncio.Future] = None
        # Set when a SET_SITE starts moving its files, and only cleared when
        # the move fails: SITE_MOVE_LOCKED_COMMAND_TYPES are refused
        # REJECTED_SITE_MOVING until the bridge restarts (final review M1).
        self._site_moving = False
        # Told whether the nav stack is localised on its map (0.0.29,
        # BridgeRegistration.nav_localised): True after a RESET_POSITION the
        # lidar confirmed or corrected, False after one it could not, and
        # False after "Use this map" (set_nav_map). main stores it and sends
        # the registration again. None: nothing to tell.
        self._nav_localised_changed = nav_localised_changed
        # Raised by every map switch (set_nav_map): a placement that started
        # on the old map never marks the robot localised on the new one.
        self._nav_map_epoch = 0
        # Called (on the loop) once a survey or recording command has finished,
        # refused or not: main's RecordingsWatcher looks at the disk again, so
        # the registration's `recordings` follows a Keep or a Delete at once
        # (0.0.29). None: nothing to tell.
        self._recordings_changed = recordings_changed
        # Robot storage (0.0.62): device_storage.StorageReporter, whose
        # delete_entry is DELETE_STORAGE_ENTRY's; None: refused unavailable.
        self._storage_entries = storage_entries
        # What the robot does when a walk gets stuck (0.0.27): an object with
        # `policy` and `set_policy(policy)` (main: the bridge state, which
        # stores it). None with nav off, and SET_NAV_STUCK_POLICY is then
        # refused REJECTED_NAV_DISABLED.
        self._nav_stuck_policy = nav_stuck_policy
        # "Send to robot" (map_sync.MapSync, 0.0.26): SYNC_MAP. None with nav
        # off, and SYNC_MAP is then refused REJECTED_NAV_DISABLED.
        self._map_sync = map_sync
        # Surveying from the console (survey_controller.SurveyController,
        # 0.0.23): START_SURVEY / STOP_SURVEY / FIND_MOVING go to it. None on a
        # device whose shared/ predates 0.0.23, and those are refused
        # REJECTED_SURVEY_UNAVAILABLE naming `survey_unavailable_reason`.
        self._survey = survey
        # The processing queue's runner (survey_queue.QueueRunner), or a
        # zero-argument callable returning it: main builds it after this
        # sender, so it is read late. None: no queue on this bridge.
        self._survey_queue = survey_queue
        self._survey_unavailable_reason = survey_unavailable_reason
        # The lidar's mount and calibration mode (lidar_calibration.
        # LidarCalibration, 0.0.23): SET_LIDAR_MOUNT / SET_CALIBRATION_MODE.
        # None refuses both REJECTED_CALIBRATION_UNAVAILABLE.
        self._calibration = calibration
        # The content hash of the map files this device's nav runs on
        # (map_integrity.DeviceMapHash, computed at start). Every NAV_GOTO,
        # RESET_POSITION and route leg planned on another version of the map
        # is refused; a hash missing on either side is accepted with a warning.
        self._nav_map_hash = nav_map_hash
        # NAV_LOCATE_CHECK: before every walk, the lidar scan is matched
        # against the map where AMCL believes the robot is (_localisation_gate).
        # Off only for a site whose map cannot support it, deliberately.
        self._nav_locate_check = nav_locate_check
        # NAV_SPEED_RATIO: the robot's speed % for a walk, set as it starts.
        # Nav2's sticks reach the robot over /joy, which the robot scales by
        # its own speed % -- the one manual DRIVE leaves at the operator's tier.
        # None leaves it alone.
        self._nav_speed_ratio = nav_speed_ratio
        # Tap-to-walk (nav_goals.NavGoalController). None while NAV_ENABLED is
        # off -- an un-updated device -- and then NAV_GOTO / NAV_CANCEL are
        # refused with a reason; `nav_unavailable_reason` says why when nav is
        # on but could not be built (it needs DRIVE_CHANNEL=joy).
        self._nav = nav
        if nav is not None and hasattr(nav, "set_voice"):
            nav.set_voice(self.voice_lines)
        self._nav_unavailable_reason = nav_unavailable_reason
        # The 3-D finder (cloud_find.CloudFinder), when this device has one:
        # Set position the 2-D match could not confirm is searched for on the
        # survey's cloud near the operator's pose. Set by main; None as before.
        self.cloud_finder = None
        # floor_switch.FloorSwitcher, or None (nav off): SET_FLOOR's swap,
        # wired by main like the cloud finder (multi-floor, 0.0.45).
        self.floor_switcher = None
        # The map this host is localised on (NAV_MAP_ID). Every NAV_GOTO and
        # RESET_POSITION names the map it was picked on, and is refused when
        # it differs; with nav on and none configured, both are refused.
        self._nav_map_id = nav_map_id or None
        # The map's no-go zones and boundary (nav_zones.NavZoneGate), checked
        # against each NAV_GOTO's point; None with nav on refuses every goal.
        self._nav_zone_gate = nav_zone_gate
        # RESET_POSITION without nav places this provider's estimate (dead
        # reckoning's map<-odom transform). Optional, like the others.
        self._position_provider = position_provider
        # TAKE_CONTROLs in flight. Between ending a nav goal and claiming
        # control nobody owns the robot; a NAV_GOTO in that window would walk
        # off under the operator, so it is refused while this is non-zero.
        self._takeovers = 0
        # NAV_CANCELs so far. A walk standing the robot up first has no goal
        # yet for NAV_CANCEL to end, so it watches this instead (WALK STANDS
        # UP, _stand_up_for_walk).
        self._nav_cancels = 0
        # Takes a camera name, returns the Command.result payload. Injected for
        # the same reason clip_fetcher is: it does HTTP, and neither the HTTP
        # dependency nor stream_manager belongs in this module's import surface.
        # None on a gRPC-only host, where SNAPSHOT is rejected with a reason
        # rather than silently doing nothing.
        self._snapshot_capturer = snapshot_capturer
        # Owns the in-flight velocity sequence for continuous manual control
        # (DRIVE). Optional so existing tests and any deployment that never
        # sends DRIVE construct this unchanged; DRIVE is rejected without it
        # rather than silently doing nothing.
        self._velocity_driver = velocity_driver
        # Injected rather than called directly so tests need no HTTP server, and
        # so the HTTP dependency stays out of this module's import surface.
        self._clip_fetcher = clip_fetcher
        self._adapter = adapter
        self._safety = safety
        self._on_ack = on_ack
        self._battery_percent_provider = battery_percent_provider
        self._cmd_timeout_s = cmd_timeout_s
        # The mission executor (spec 2026-10-29 section 6). Attached after
        # construction because it is built over this sender (BridgeExecutorHost
        # sends every step back through handle_command). None until then, and
        # START_MISSION / STOP_MISSION fail with a reason rather than no-op.
        self._mission_executor = None
        # run_id -> the operator who held control when they started it
        # (_hand_own_control_to_the_run); given back when the run ends.
        self._control_back_to: dict = {}

    def attach_mission_executor(self, executor) -> None:
        self._mission_executor = executor
        # A door wait's lines in the run's log (0.0.43).
        if self._nav is not None and hasattr(executor, "door_event"):
            self._nav.on_door_event = executor.door_event

    def attach_greeter(self, greeter) -> None:
        self._greeter = greeter

    def attach_stairs(self, stairs, staircase_lookup=None) -> None:
        """The stairs controller: E-Stop, take-overs and every stop ask it first
        while it walks a staircase (spec 2026-12-10 section 7)."""
        self._stairs = stairs
        if staircase_lookup is not None:
            self.staircase_lookup = staircase_lookup

    def lookup_staircase(self, staircase_id: str):
        """A Stairs step's staircase: the one START_MISSION carried, else this
        bridge's staircases.json (staircase_lookup), else None."""
        staircase = self._run_staircases.get(staircase_id)
        if staircase is None and self.staircase_lookup is not None:
            staircase = self.staircase_lookup(staircase_id)
        return staircase

    def stairs_on_flight(self) -> bool:
        """The robot is on a flight of stairs (moving, finishing or holding),
        or was left standing on one when a hold was released."""
        stairs = self._stairs
        return stairs is not None and (stairs.on_flight or bool(getattr(stairs, "left_on_flight", False)))

    async def _stairs_settle(self, trigger: str) -> bool:
        """A stop while a staircase is being walked: on a flight the controller
        finishes to level ground first (or safe-stops). True when the robot is
        on level ground and the controller has let go; False when it is
        holding on a flight -- the caller then sends the robot nothing."""
        stairs = self._stairs
        if stairs is None or not stairs.engaged:
            return True
        return await stairs.stop_and_settle(trigger)

    def attach_avoidance_hold(self, hold) -> None:
        """nav_avoidance.AvoidanceHold: an operator's SET_OBSTACLE_AVOIDANCE
        is theirs, so the hold stops owing a restore."""
        self._avoidance_hold = hold

    def _end_greeting(self, reason: str, end_gesture: bool = False) -> None:
        """Synchronously: no further step of a greeting reaches the robot."""
        self._greet_generation += 1
        self.greeting.cancel(reason, end_gesture=end_gesture)

    @property
    def nav_map_id(self) -> Optional[str]:
        """The map this device runs (NAV_MAP_ID / Use this map), or None."""
        return self._nav_map_id

    @property
    def nav_floor_index(self) -> Optional[int]:
        """The floor of it the nav stack runs now, or None when not known."""
        floor = getattr(self._nav_map_hash, "floor_index", None)
        return floor if isinstance(floor, int) and not isinstance(floor, bool) else None

    def set_nav_map(self, map_id: str, nav_map_hash) -> None:
        """Use this map switched this device to `map_id` (map_sync.py,
        USE_NAV_MAP): every later NAV_GOTO, RESET_POSITION, route leg and
        SYNC_MAP names it, and is checked against its hash. AMCL restarted
        with no pose, so the robot is not localised until it is placed."""
        self._nav_map_id = map_id or None
        self._nav_map_hash = nav_map_hash
        self._nav_map_epoch += 1
        self._tell_nav_localised(False)

    def _tell_nav_localised(self, localised: bool) -> None:
        if self._nav_localised_changed is None:
            return
        try:
            self._nav_localised_changed(localised)
        except Exception:  # noqa: BLE001 -- never fail the command over it
            logger.exception("telling whether the robot is localised failed")

    def set_nav_map_hash(self, nav_map_hash) -> None:
        """The device's map hash after "Send to robot" replaced its files
        (map_integrity.DeviceMapHash): every later NAV_GOTO, RESET_POSITION and
        route leg is checked against it."""
        self._nav_map_hash = nav_map_hash

    def _mission_run_exists(self) -> bool:
        """A mission run exists, running or paused, or a start is warming up
        (MissionExecutor.has_run)."""
        executor = self._mission_executor
        if executor is None:
            return False
        return bool(getattr(executor, "has_run", False)) or executor.active_run is not None

    def _mission_walks_home(self, initiated_by: Optional[str]) -> bool:
        """`initiated_by` is a mission run walking home for its battery
        (MissionExecutor.walks_home, 0.0.46): its RETURN is the bridge's own."""
        executor = self._mission_executor
        walks_home = getattr(executor, "walks_home", None) if executor is not None else None
        return bool(walks_home is not None and initiated_by and walks_home(initiated_by))

    def _resume_drives_home(self, command: Command) -> bool:
        """RESUME of a run whose walk home for its battery an E-Stop paused
        (0.0.46): the drive-home battery tier, not new work."""
        if command.type != "RESUME":
            return False
        executor = self._mission_executor
        ask = getattr(executor, "resume_drives_home", None) if executor is not None else None
        run_id = (command.params or {}).get("run_id")
        return bool(ask is not None and isinstance(run_id, str) and ask(run_id))

    def _mission_nav_purpose(self, initiated_by: Optional[str], default: str) -> str:
        """The NavGoalStatus.purpose of a mission's own goal (0.0.46):
        "battery_return" on its walk home, "approach" on a continued part's
        walk back; `default` for everything else."""
        executor = self._mission_executor
        ask = getattr(executor, "nav_purpose", None) if executor is not None else None
        purpose = ask(initiated_by) if ask is not None and initiated_by else None
        return purpose or default

    def _mission_walk_gait(self, initiated_by: Optional[str]) -> Optional[str]:
        """The gait a mission's own goal that names none walks in (0.0.50):
        its battery-return walk home (RETURN carries no gait), or a NAV_GOTO
        from an older backend -- the run's level gait (MissionExecutor.walk_gait:
        the operator's override, else the plan's current gait). None for
        everything that is not a mission's."""
        if not initiated_by or not initiated_by.startswith(MISSION_OWNER_PREFIX):
            return None
        executor = self._mission_executor
        ask = getattr(executor, "walk_gait", None) if executor is not None else None
        return ask(initiated_by) if ask is not None else None

    async def _set_run_gait(self, params: dict, robot_type: Optional[str]) -> None:
        """SET_RUN_GAIT: the level gait checked against this robot type
        (RobotCapabilities.nav_gaits) before the executor stores it; a refusal
        stores nothing. There is no stairs gait to set: stairs are always RL."""
        change = _validated(SetRunGaitParams, params, ())
        if robot_type is None:
            try:
                robot_type = await self._adapter.get_robot_config()
            except Exception:  # noqa: BLE001 -- the hardware type is known from the first connect
                robot_type = None
        caps = capabilities_for(robot_type)
        if change.level is not None and change.level not in caps.nav_gaits:
            raise SdkExecutionError(
                f"REJECTED_GAIT_NOT_FOR_ROBOT: a {robot_type or 'quad'} robot does not walk a route in "
                f"{change.level}")
        try:
            self._require_mission_executor().set_run_gait(change)
        except MissionRejected as rejected:
            raise SdkExecutionError(f"{rejected.code}: {rejected.message}") from rejected

    async def stop_walk(self, reason: str) -> None:
        """End the walk under way, the robot left standing (a mission's level
        gait change, 0.0.50): as NAV_CANCEL -- a walk still standing up or
        switching gait ends too -- with `reason` on the goal's status."""
        self._nav_cancels += 1
        if self._nav is not None:
            await self._nav.stop("canceled", reason)

    def _mission_lying_down(self) -> bool:
        executor = self._mission_executor
        return executor is not None and bool(getattr(executor, "lying_down", False))

    def _mission_step_may_dispatch(self, command: Command) -> bool:
        """For a mission step (initiated_by `mission:<run_id>`): whether its
        run is still active, and neither paused nor stopped. Anything else is
        always True here; the safety gate has already judged it."""
        initiated_by = command.initiated_by
        if not (initiated_by and initiated_by.startswith(MISSION_OWNER_PREFIX)):
            return True
        # ESTOP is never refused, whatever it claims to come from (a mission
        # program cannot carry one; START_MISSION refuses it).
        if command.type == "ESTOP":
            return True
        executor = self._mission_executor
        # The command itself (0.0.46): on the walk home only the walk's own
        # goal may pass. An executor from before it takes the owner alone.
        try:
            return executor is not None and executor.step_may_dispatch(initiated_by, command)
        except TypeError:
            return executor is not None and executor.step_may_dispatch(initiated_by)

    async def handle_command(self, command: Command, on_ack: Optional[AckHandler] = None) -> Command:
        """Run one command through the safety gate to the robot, and return it
        with its final stage (and failure_reason / result) filled in.

        `on_ack` replaces the constructor's handler for this call only. Mission
        steps pass a no-op, so the run's internal commands never reach the ack
        topic; they read their outcome off the returned command instead.

        A WiFi command's params are cut to an allow-list before its first
        stage event goes out (robot_network.params_for_ack): every ack
        publishes the whole command, and SAVE_WIFI's sealed password must
        reach the root helper's stdin and nothing else."""
        if command.type not in WIFI_COMMAND_TYPES:
            return await self._handle_command(command, on_ack)
        from robot_network import params_for_ack

        self._wifi_params[command.command_id] = command.params
        command.params = params_for_ack(command.params)
        try:
            return await self._handle_command(command, on_ack)
        finally:
            self._wifi_params.pop(command.command_id, None)

    async def _handle_command(self, command: Command, on_ack: Optional[AckHandler] = None) -> Command:
        ack = on_ack if on_ack is not None else self._on_ack
        # Someone is using the robot: Greeter mode holds off for a while
        # (greeter.OPERATOR_QUIET_S), whether or not they took control. Not
        # its own greetings, and not a settings-only command (Greeter mode
        # itself, AI detection, ...: greeter.SETTINGS_ONLY_COMMANDS).
        if (self._greeter is not None and command.initiated_by != GREETER_INITIATOR
                and command.type not in SETTINGS_ONLY_COMMANDS):
            if command.type == "RELEASE_CONTROL":
                # Releasing control is the operator saying they are done:
                # greeting may start again at once (greeter.operator_done).
                self._greeter.operator_done()
            else:
                self._greeter.operator_activity()
        # A nav goal waiting for its position is ended by any command that
        # overrides it, here, synchronously (RECHECK_ENDED_BY) -- except the
        # resend of that goal itself.
        ended_by = RECHECK_ENDED_BY.get(command.type)
        if (ended_by is not None and self._nav is not None and self._nav.rechecking
                and not self._nav.is_resend(command.command_id)):
            self._nav.end_recheck(ended_by)
        # E-Stop acts before it asks the robot anything (Review Focus #3, fix
        # round 2). get_sdk_state below is a gRPC round trip that blocks ~3 s
        # when the robot does not answer, and /joy is DDS, independent of
        # gRPC: a nav goal left armed through that wait would keep walking.
        # So, synchronously, before any await: latch the E-Stop (every later
        # command is refused; ESTOP is approved under the latch and the branch
        # below latches again, a no-op) and disarm nav. Then the motion cancel
        # and the drive stop. Everything else stays where it was: the branch
        # below still cancels motions, stops the drive, sends `emergency`, and
        # only then cancels the Nav2 goal, using the tail started here.
        estop_nav_tail = None
        # On a flight of stairs an E-Stop is latched at once but does not cut
        # the motors: the stairs walk finishes straight on to level ground and
        # sends `emergency` there, or holds standing on the flight (spec
        # 2026-12-12 section 1). Asked here, synchronously, right after the latch.
        estop_deferral = None
        # A SECOND E-Stop while the first is deferred on the flight stops the
        # walk and holds the robot standing there, motors ON (spec 2026-12-12
        # section 1: never cut the motors on a flight; it cut them from
        # 2026-12-10 until the fall of 2026-12-11). Asked before this press
        # latches (a first E-Stop released meanwhile leaves nothing deferred),
        # and never for a redelivery of the deferring one.
        stairs_hold_now = False
        stairs_hold_error: Optional[BaseException] = None
        if command.type == "ESTOP":
            estop_marks.mark(logger, estop_marks.HANDLED, command.command_id)
            stairs_hold_now = (self._stairs is not None and bool(getattr(self._stairs, "estop_deferred", False))
                               and command.command_id != self._stairs_deferred_estop_id)
            self._safety.trigger_estop()
            if self._stairs is not None and not stairs_hold_now:
                decision = self._stairs.request_stop("estop")
                if decision.deferred:
                    estop_deferral = decision
                    self._stairs_deferred_estop_id = command.command_id
                    logger.warning("E-Stop on a flight of stairs: latched; the motors are cut on level "
                                   "ground (deadline %s s); a second E-Stop stops and holds it standing",
                                   decision.deadline_s)
            # A greeting sends nothing more: `emergency` ends the gesture.
            self._end_greeting("E-Stop")
            # Nor a door-prompt line (0.0.43): one can still be playing after
            # its leg ended -- a "thank you" -- with no goal active to stop it.
            self.voice_lines.stop()
            # With the latch set this early, a mission step dispatched while
            # the robot is slow to answer is refused REJECTED_ESTOP; pausing
            # the run first makes that refusal a step to redo, never a failed
            # one, as the branch below intends (pause_for_estop is
            # idempotent, so its second call is a no-op). An E-Stop pauses a
            # run since 0.0.33 (2026-11-26); until then it ended it `estop`.
            if self._mission_executor is not None:
                self._mission_executor.pause_for_estop()
            # Deferred with a staircase being walked (spec 2026-12-12 s1): the
            # walk carries on straight to level ground and the motor cut waits
            # there -- with STAIRS_MODE=nav2 that walk IS the nav goal, so it
            # is not halted here. Every other E-Stop halts it as before.
            if self._nav is not None and not (estop_deferral is not None and self._stairs.engaged):
                estop_nav_tail = self._nav.halt("canceled", "estop", cancel=False)
        if command.type in GREET_ENDED_BY_STOP:
            # Stop: the greeting ends, and ends its own gesture (greet.py).
            self._end_greeting("Stop", end_gesture=True)
        self._advance(command, "cloud_received", ack)
        self._advance(command, "cloud_validated", ack)
        if self._site_moving and command.type in SITE_MOVE_LOCKED_COMMAND_TYPES:
            command.failure_reason = SITE_MOVING_REFUSAL
            self._advance(command, "execution_failed", ack)
            return command
        if self.greeting.active and command.type in GREET_REFUSED_WHILE_GREETING:
            # Two things commanding the legs at once is never safe: Stop or
            # Take control ends the greeting first (greet.py).
            command.failure_reason = GREETING_IN_PROGRESS
            self._advance(command, "execution_failed", ack)
            return command
        if command.type == "GREET" and self._mission_run_exists():
            command.failure_reason = GREET_RUN_ACTIVE_REFUSAL
            self._advance(command, "execution_failed", ack)
            return command
        if (command.type == "RETURN" and command.initiated_by
                and command.initiated_by.startswith(MISSION_OWNER_PREFIX)
                and not self._mission_walks_home(command.initiated_by)):
            # The gate lets a mission's RETURN through for its battery return
            # (0.0.46) only; any other is refused as a program's step would be.
            command.failure_reason = MISSION_RETURN_REFUSAL
            self._advance(command, "execution_failed", ack)
            return command
        if (command.type == "RETURN" and self._mission_run_exists()
                and not self._mission_walks_home(command.initiated_by)):
            # Ahead of the gate, so a running run reads as itself rather than
            # as its hold (REJECTED_NOT_CONTROL_OWNER). Checked again at the
            # hand-over (_nav_goto's may_start), past the awaits below.
            command.failure_reason = RETURN_RUN_ACTIVE_REFUSAL
            self._advance(command, "execution_failed", ack)
            return command
        if command.type == "ESTOP":
            # Every motion cut that needs no answer from the robot, before it is
            # asked anything: tracked motions first (a LINE_WALK kept walking
            # ~3 s behind get_sdk_state -- 2026-11-10 audit), then the drive,
            # then a stairs stream on level ground. On a flight too: only the
            # `emergency` is deferred, and the stairs stream is not cut here
            # (cut() leaves a flight to the controller); an operator's DRIVE
            # or LINE_WALK after a released hold is cut like any other.
            if stairs_hold_now:
                # The second press: stop the walk and stand, first. Never
                # `emergency` on the flight.
                try:
                    await self._stairs.hold_now()
                except Exception as exc:  # noqa: BLE001 -- retried in the branch below
                    stairs_hold_error = exc
                    logger.exception("the second E-Stop's hold on the stairs failed; retrying")
            # Deferred with a staircase being walked: the walk goes on through
            # the bridge's drive channel to level ground, so the drive is not
            # stopped here (stairs_drive.py, stairs_nav2.py). Every other
            # E-Stop -- a released hold's included -- cuts it as before.
            finishing_stairs = (estop_deferral is not None and self._stairs is not None
                                and self._stairs.engaged)
            cuts = (lambda: self._adapter.cancel_motions("E-Stop"), self._stop_drive, self._cut_stairs)
            if finishing_stairs:
                cuts = (lambda: self._adapter.cancel_motions("E-Stop"), self._cut_stairs)
            for cut in cuts:
                try:
                    await cut()
                except Exception:
                    # Never in the way of the E-Stop itself: the branch cuts
                    # both again and sends `emergency` regardless.
                    logger.exception("early motion stop for E-Stop failed; continuing")
            estop_marks.mark(logger, estop_marks.EARLY_CUTS_DONE, command.command_id)

        try:
            # Not for ESTOP: check() approves it before reading either value
            # and its branch never reads the state, so `emergency` must not
            # wait on a query that blocks ~3 s when the robot does not answer.
            sdk_state: Optional[str] = (
                None if command.type == "ESTOP" else await self._adapter.get_sdk_state())
            sdk_connected = True
        except Exception:
            sdk_state = None
            sdk_connected = False

        try:
            robot_type = await self._adapter.get_robot_config()
        except Exception:
            robot_type = None

        command_params = command.params or {}
        # SET_SPEED_RATIO carries its value under "ratio"; VELOCITY_SEQUENCE
        # under "speed_ratio". Check both so safety clamping applies to either.
        requested_speed_ratio = command_params.get("speed_ratio", command_params.get("ratio"))

        gait = command_params.get("gait")
        if sdk_connected:
            drive_gait = self._drive_gait.observe(sdk_state, robot_type)
            if command.type == "DRIVE" and gait is None:
                # The remembered gait, not one read off this instant's state:
                # mid-drive the robot reads balance_stand between sequences
                # (state_machine.DriveGait). safety_manager still validates it.
                gait = drive_gait

        check = self._safety.check(
            command_type=command.type,
            sdk_connected=sdk_connected,
            battery_percent=self._battery_percent_provider(),
            robot_type=robot_type,
            speed_ratio=requested_speed_ratio,
            state=command_params.get("state"),
            gait=gait,
            initiated_by=command.initiated_by,
            sdk_state=sdk_state,
            params=command_params,
            resume_drives_home=self._resume_drives_home(command),
            command_id=command.command_id,
        )
        if not check.approved:
            command.failure_reason = check.rejection_code
            if command.type == "GREET" and check.rejection_code in GREET_REFUSAL_MESSAGES:
                command.failure_reason = f"{check.rejection_code}: {GREET_REFUSAL_MESSAGES[check.rejection_code]}"
            self._advance(command, "execution_failed", ack)
            return command
        # A take-over that ends a greeting sends the whole stand-up chain: a
        # gesture of the greeting may be on its way to the robot and not yet
        # read back, so the state read now says nothing (warm_up_chain).
        full_warm_up = command.type == "TAKE_CONTROL" and self.greeting.active
        if command.type in GREET_ENDED_BY_STATE_COMMAND:
            # Approved, and about to send a state of its own, which ends the
            # gesture: the greeting sends nothing more (greet.py). Here, with no
            # await since the approval, never for a refused command -- that
            # would leave the robot waving with nothing to end it.
            self._end_greeting(command.type.lower().replace("_", " "))
        greet_generation = self._greet_generation
        if command.type == "TAKE_CONTROL" and self._mission_lying_down():
            # A run is laying the robot down for its battery (low or unknown).
            # Taking over now would pause a run that is already ending and
            # stand the robot back up mid-lie-down; once it is down the run
            # releases control and TAKE_CONTROL works again (review 2026-10-30).
            command.failure_reason = "REJECTED_ROBOT_LYING_DOWN"
            self._advance(command, "execution_failed", ack)
            return command
        if not self._mission_step_may_dispatch(command):
            # A mission step's pre-check above awaits the robot. A Stop
            # mission, a take-over or the time cap can land in that window,
            # and each one raises the adapter's motion epoch BEFORE this step
            # captures it below -- and during a take-over's warm-up the owner
            # is still mission:<id>, so the gate above approves. The executor
            # flips its run's gate (stopped / paused) before it cuts motion, so
            # asking it here, with no await between this and the epoch capture,
            # closes that window (final review C1).
            command.failure_reason = "REJECTED_NOT_CONTROL_OWNER"
            self._advance(command, "execution_failed", ack)
            return command
        if self._site_moving and command.type in SITE_MOVE_LOCKED_COMMAND_TYPES:
            # Past the entry gate before the move started (the awaits above):
            # a TAKE_CONTROL here would stand the robot up mid-move.
            command.failure_reason = SITE_MOVING_REFUSAL
            self._advance(command, "execution_failed", ack)
            return command
        # Captured in the same synchronous step as the safety approval. An E-Stop
        # or release-control that lands between here and the adapter call (there
        # are awaits in between) bumps the adapter's epoch; _execute then refuses
        # to dispatch a motion the stop request was meant to prevent. Without
        # this, a LINE_WALK approved a moment before an E-Stop could open its
        # stream just AFTER the E-Stop had cancelled everything in flight.
        dispatch_epoch = self._adapter.motion_epoch

        self._advance(command, "bridge_received", ack)
        self._advance(command, "local_safety_check", ack)

        # Stamped BEFORE the call, because that is when they happen. The SDK's
        # execute() blocks until the robot reports the sequence finished, so
        # stamping these afterwards gave all four post-safety stages the same
        # timestamp, describing a dispatch that had already completed: the
        # operator's toast jumped straight from "checking" to "done", and the
        # motion's elapsed time was unrecoverable. With these two up front,
        # execution_completed - execution_started is the real motion duration,
        # and a mid-motion failure leaves a trail ending at execution_started.
        #
        # `robot_acknowledged` is deliberately NOT stamped here: the SDK's
        # wrapper API surfaces no earlier observation point than the final
        # SequenceProgress, so there is no honest moment for it before the call
        # returns. See the 2026-08-12 PRD-vs-SDK audit, F6.
        self._advance(command, "sdk_sent", ack)
        self._advance(command, "execution_started", ack)

        budget_s = self._cmd_timeout_s + expected_duration_s(command)
        if command.type in ("TAKE_CONTROL", "STOP_MISSION") and self._stairs is not None:
            # Either may wait for the robot to finish a flight first.
            budget_s += self._stairs.budget_s()
        try:
            await asyncio.wait_for(
                self._execute(
                    command, sdk_state, check.clamped_speed_ratio, robot_type, check.resolved_gait,
                    dispatch_epoch=dispatch_epoch, estop_nav_tail=estop_nav_tail,
                    greet_generation=greet_generation, full_warm_up=full_warm_up,
                    estop_deferral=estop_deferral, stairs_hold_now=stairs_hold_now,
                    stairs_hold_error=stairs_hold_error,
                ),
                timeout=budget_s,
            )
        except asyncio.TimeoutError:
            if command.type == "SET_SITE" and self._site_move is not None:
                # The move's worker thread cannot be cancelled, so the wait
                # ending says nothing about the files: wait for the move itself
                # (two small local files) and ack what actually happened -- a
                # timed_out ack would withdraw the backend's grant at the new
                # site while the robot went there anyway.
                failure = await self._settle_site_move(command)
                if failure is None:
                    self._advance(command, "execution_completed", ack)
                    self._restart_for_site(command)
                else:
                    command.failure_reason = failure
                    self._advance(command, "execution_failed", ack)
                return command
            # ⚠️ This bounds the COMMAND, not the ROBOT. Cancelling the coroutine
            # does not stop the underlying SDK call: it is running in a worker
            # thread via asyncio.to_thread, and Python cannot cancel a thread.
            # The gRPC stream stays open and the robot keeps executing whatever
            # it was told to do. Reporting `timed_out` here means "we stopped
            # waiting", never "the robot stopped".
            #
            # Deliberately NOT cancelling the motion here. Distance moves declare
            # no duration, so the budget is a bare grace margin, and a slow but
            # healthy 3m walk could outlive it; cutting it would turn "the bridge
            # stopped waiting" into "the bridge stopped the robot" without anyone
            # asking. The motion stays registered with the adapter until its
            # thread ends, so an E-Stop still cancels it (audit F3).
            command.failure_reason = (
                f"no response from the robot within {budget_s:g}s "
                "(the motion may still be running -- E-Stop will cancel it)"
            )
            logger.error(
                "command %s (%s) timed out after %gs; the SDK call is still running "
                "in its worker thread", command.command_id, command.type, budget_s,
            )
            self._advance(command, "timed_out", ack)
            return command
        except Exception as exc:
            command.failure_reason = str(exc)
            self._advance(command, "execution_failed", ack)
            return command

        self._advance(command, "execution_completed", ack)
        if command.type == "SET_SITE":
            # After the ack, never before: the console must hear `restarting`
            # before the bridge goes. _set_site has written the choice.
            self._restart_for_site(command)
        return command

    def _restart_for_site(self, command: Command) -> None:
        if self._restart_bridge is not None:
            self._restart_bridge((command.params or {}).get("site_id", ""))

    async def _settle_site_move(self, command: Command) -> Optional[str]:
        """A SET_SITE whose wait ran out while its file move ran: wait for the
        move, without a bound, and say how it ended. None when the site choice
        is written (command.result set: the robot IS moving, so the ack says
        `restarting` and the bridge restarts); otherwise the failure, with the
        map choice put back and no site choice written (_move_site_files)."""
        move, self._site_move = self._site_move, None
        try:
            # Shielded: a shutdown cancelling this wait must not cancel the move.
            await asyncio.shield(move)
        except Exception as exc:  # noqa: BLE001 -- the move's own failure, said in the ack
            self._site_moving = False
            return f"moving the robot failed: {exc}"
        site = (command.params or {}).get("site_id", "")
        command.result = {"site_id": site, "restarting": True}
        return None

    async def _execute(
        self, command: Command, sdk_state: Optional[str], clamped_speed_ratio: Optional[int],
        robot_type: Optional[str], resolved_gait: Optional[str] = None,
        dispatch_epoch: Optional[int] = None, estop_nav_tail: Optional[asyncio.Task] = None,
        greet_generation: Optional[int] = None, full_warm_up: bool = False,
        estop_deferral=None, stairs_hold_now: bool = False,
        stairs_hold_error: Optional[BaseException] = None,
    ) -> None:
        params = command.params or {}
        if self._site_moving and command.type in SITE_MOVE_LOCKED_COMMAND_TYPES:
            # wait_for runs this as a task: a SET_SITE can start its move in
            # the turn between dispatch and here. Synchronous from here to
            # TAKE_CONTROL's _takeovers, which SET_SITE refuses on.
            raise SdkExecutionError(SITE_MOVING_REFUSAL)
        if not self._mission_step_may_dispatch(command):
            # Again, synchronously before the first robot call: wait_for runs
            # this coroutine as a task, so a pause or a stop can land between
            # the gate and here, and the epoch check below covers only the
            # cancellable motions (a SET_STATE step would otherwise go out).
            raise SdkExecutionError(
                f"{command.type} was cancelled: its mission run was paused or stopped "
                "before it reached the robot"
            )
        if (
            command.type in CANCELLABLE_MOTION_TYPES
            and dispatch_epoch is not None
            and dispatch_epoch != self._adapter.motion_epoch
        ):
            # Synchronous from here to the adapter's own registration, so there
            # is no further gap for a stop request to fall into.
            raise SdkExecutionError(
                f"{command.type} was cancelled by a stop request before it reached the robot"
            )
        # Per-type FSM targets come from the capability table rather than a
        # local constant. `balance_stand` used to be hardcoded here as
        # RECOVERY_TARGET_STATE, which isn't a wheel state at all -- so
        # RELEASE_CONTROL and RESET_ESTOP both failed outright on wheel robots.
        caps = capabilities_for(robot_type)
        if command.type == "ESTOP":
            self._safety.trigger_estop()
            # Pause the run BEFORE cutting its motion (0.0.33, 2026-11-26;
            # until then the run was ended here, spec 2026-10-29 section 6.5).
            # The other way round, the cancelled step reaches the runner while
            # the run is still live and is read as a failed step
            # (commandFailed). Paused first, the step is redone once someone
            # presses Resume after Release E-Stop. Release E-Stop itself never
            # resumes a run: only RESUME, or Take control then Release &
            # resume, does (mission_executor.pause_for_estop).
            executor = self._mission_executor
            if executor is not None:
                executor.pause_for_estop()
            # BEFORE the state change, and without a braking ramp. A held DRIVE
            # sequence, or a LINE_WALK / ROTATE / balance / pose still executing,
            # is committed motion the robot will otherwise run to its end; left
            # in flight, the `emergency` transition below would open a SECOND
            # concurrent stream next to it, and what the robot does with two is
            # unknown (2026-08-12 audit F3). Cancelling first means the stop is
            # the only thing the robot is being told. No ramp: that is the
            # difference between an E-Stop and a key release.
            # A nav goal is ended first, synchronously -- disarmed, so not one
            # more /cmd_vel sample is forwarded -- and its drive is stopped
            # with every other motion below. That is what stops a walk: Nav2's
            # /cmd_vel reaches the robot only through the nav relay and this
            # bridge's supervisor (nav_stack/README.md; on rover-jetson
            # `ros2 topic info -v /cmd_vel` lists collision_monitor and
            # roverhub_nav_relay and nothing else, 2026-12-10), so from the
            # disarm at `handled` nothing Nav2 computes moves the robot.
            # (stop_all_motion's own nav halt is then a no-op.) The halt
            # normally happened already, before handle_command asked the robot
            # anything; its tail is carried here. A goal registered since then
            # is halted now.
            #
            # The Nav2 goal cancel itself is a pipe write to the relay child,
            # which a wedged child can hold for WRITE_TIMEOUT_S: `emergency`
            # never waits on it, and it never goes before `emergency`. It is
            # started just before set_state and first runs at set_state's
            # first await, which is after the `emergency` call was handed to
            # the stop executor -- so it goes out within milliseconds of the
            # emergency instead of after set_state's 2 s settle (until
            # 2026-12-10 it waited for that: nav2_cancel_done at +2.28 s on
            # rover-jetson, 20:21:42). Awaited in the finally, so it still
            # happens if anything before it raised (fix round 1, Task 8).
            if estop_deferral is None and self._stairs is not None and not stairs_hold_now:
                # Asked again: the robot may have stepped onto a flight since.
                # (Before the halt below since 2026-12-12: a staircase walk
                # finishing to level ground is a nav goal under nav2.)
                decision = self._stairs.request_stop("estop")
                if decision.deferred:
                    estop_deferral = decision
                    self._stairs_deferred_estop_id = command.command_id
            # Deferred with a staircase being walked: its walk to level ground
            # is not halted, and its Nav2 goal not cancelled (spec 2026-12-12
            # s1). The stairs walk sends `emergency` there itself.
            finishing_stairs = (estop_deferral is not None and self._stairs is not None
                                and self._stairs.engaged)
            nav_tails = [estop_nav_tail]
            if self._nav is not None and not finishing_stairs:
                nav_tails.append(self._nav.halt("canceled", "estop", cancel=False))
            nav_tails = [tail for tail in nav_tails if tail is not None]
            nav2_cancel: Optional[asyncio.Future] = None
            try:
                if stairs_hold_now:
                    # The second press: the walk was stopped and the robot
                    # stands on the flight, motors on (above). Retried here if
                    # that failed, raising if it fails again. Never
                    # `emergency` on a flight. The latch stays; the ack says so.
                    self._stairs_deferred_estop_id = None
                    if stairs_hold_error is not None:
                        await self._stairs.hold_now()
                    command.result = {"held_on_flight": True}
                elif estop_deferral is not None:
                    # On a flight: latched (above), the motor cut is the stairs
                    # controller's, on level ground. The ack says so.
                    command.result = estop_deferral.result()
                    if self._stairs is not None and not self._stairs.engaged:
                        # Left standing on a flight after a hold was released:
                        # whatever the person started is cut; only the
                        # `emergency` is not sent there.
                        await self.stop_all_motion("E-Stop", nav_reason="estop")
                else:
                    await self.stop_all_motion("E-Stop", nav_reason="estop")
                    if self._nav is not None:
                        nav2_cancel = asyncio.ensure_future(self._estop_nav2_cancel(command.command_id))
                    await self._adapter.set_state(ESTOP_TARGET_STATE)
            finally:
                if self._nav is not None:
                    for tail in nav_tails:
                        await tail
                    if nav2_cancel is None and not finishing_stairs:
                        nav2_cancel = asyncio.ensure_future(self._estop_nav2_cancel(command.command_id))
                    if nav2_cancel is not None:
                        await nav2_cancel
        elif command.type == "RESET_ESTOP":
            # Release clears the bridge's latch and, from `passive`, brings the
            # motors back to `ready` (lying down, energised). It never stands
            # the robot up: releasing an E-Stop and making the robot move are
            # separate decisions, and Stand / Take control do the second from
            # `ready` in one press (operator's call, 2026-10-28). Until then it
            # stood a quad up to `balance_stand`, as it had since July. From
            # any other state the robot is left exactly where it is.
            #
            # Release is available from every state. It used to refuse unless
            # sdk_state was exactly `passive`, but an E-Stop pressed while the
            # robot was unreachable never lands there (it came back in `ready`
            # on 2026-10-22), and with every other command refused under the
            # latch the robot was locked out until the bridge restarted.
            #
            # From `passive`: acknowledge first, then `ready`. The robot
            # latches its own E-Stop. Entering `passive` from another state
            # locks it: `ready` is accepted and never reached (the 2026-10-26
            # "passive is one-way" finding, and Release at 17:28:53 on
            # 2026-10-28, which waited 10 s for nothing). Sending `passive`
            # AGAIN while already in it clears that lock -- found 2026-10-28 on
            # rover-pi, three times out of three, and not elapsed time: still
            # locked 17 s after the first E-Stop, free 6 s after the second.
            # Re-asserting `passive` on a de-energised robot moves nothing.
            #
            # Each step is bounded, so a robot that will not wake fails within
            # seconds with what the operator has to do. The latch is the
            # bridge's own and is cleared first, so it never waits on the robot.
            self._safety.clear_estop()
            if self._stairs is not None:
                # A deferred E-Stop is no longer owed: the console stops
                # offering the second press.
                self._stairs.publish_state()
            if sdk_state == "passive":
                for step in (caps.passive_state, caps.safe_stop_state):
                    if not await self._adapter.try_set_state(step, PASSIVE_WAKE_TIMEOUT_S):
                        raise SdkExecutionError(
                            f"no response to `{step}` within "
                            f"{PASSIVE_WAKE_TIMEOUT_S:g}s -- {PASSIVE_NEEDS_REMOTE}"
                        )
        elif command.type == "SET_OBSTACLE_AVOIDANCE":
            enabled = bool(params.get("enabled", True))
            await self._adapter.enable_obstacle_avoidance(enabled)
            hold = getattr(self, "_avoidance_hold", None)
            if hold is not None:
                hold.operator_set(enabled)
        elif command.type == "TAKE_CONTROL":
            # A person can always take a robot away from automation (spec
            # 2026-10-29 section 6.3): a run in progress is paused first, which
            # cancels its in-flight step (to be redone on release) before the
            # warm-up below stands the robot up for the operator.
            # Unconditionally, not only while a run is executing: a run still
            # in its start warm-up is not `executing` yet, and the executor
            # refuses that start only if it sees the take-over. With nothing
            # running it is a no-op.
            executor = self._mission_executor
            run_paused = False
            if self._mission_lying_down():
                # Again here: the lie-down can begin after the check in
                # handle_command, across its awaits.
                raise SdkExecutionError(
                    "REJECTED_ROBOT_LYING_DOWN: the robot is lying down for its battery")
            self._takeovers += 1
            try:
                # On a staircase the robot finishes to level ground first, or
                # a safe stop's hold ends here (the person takes it over).
                await self._stairs_settle("take_control")
                if executor is not None:
                    await executor.pause_for_operator(command.initiated_by)
                    active = executor.active_run
                    run_paused = active is not None and active.status == "paused"
                # A nav goal walking is cancelled, not paused: the person wins
                # (Review Focus #4). Here, in the handler, with the drive stop
                # and the cancel awaited -- not left to the supervisor's next
                # tick, which a walk switch can block for seconds.
                if self._nav is not None:
                    await self._nav.stop("canceled", "operator_took_control")
                # A drive held from another tab of the same operator is cut
                # before the stand-up chain, as for SET_STATE below.
                await self._stop_drive()
                # Read again, after the stops above: the warm-up sends only the
                # steps the robot is not already past (warm_up_chain), so a
                # walking robot is taken at once rather than stood into
                # balance_stand and set walking again (>= 4 s; 2026-12-09). A
                # read that fails sends the whole chain, as before, and so
                # does a take-over that ended a greeting (full_warm_up).
                current = None
                if not full_warm_up:
                    try:
                        current = await self._adapter.get_sdk_state()
                    except Exception:
                        current = None
                try:
                    await self.warm_up(robot_type, current)
                except BaseException:
                    # The run paused for an operator who never got control, so
                    # nobody will release to resume it: end it rather than leave
                    # it paused forever with the mission's hold still on the robot.
                    if run_paused:
                        executor.abort("controlLost")
                    raise
                # Claimed only after the warm-up chain succeeds -- a failed
                # bring-up must not leave the robot locked to an operator who never
                # actually got control of it.
                self._safety.acquire_control(command.initiated_by)
            finally:
                self._takeovers -= 1
        elif command.type == "RELEASE_CONTROL":
            # Mirrors TAKE_CONTROL: abstract_state is derived purely from
            # sdk_state (state_machine.compute_abstract_state), which keeps
            # reporting MANUAL/ASSISTED for as long as sdk_state stays in
            # WALK_SDK_STATES -- this was previously a no-op, so the robot
            # never actually left "walk" and the frontend's abstract_state
            # never left MANUAL/ASSISTED. That kept ManualControlOverlay
            # mounted forever, and its own auto-release timer kept re-firing
            # RELEASE_CONTROL every timeout period indefinitely. Explicitly
            # transitioning back to balance_stand (STAND) is what actually
            # ends manual control from the robot's perspective. Quad returns to
            # balance_stand and stays standing; wheel has no upright-idle state,
            # so it safely lowers via `ready`.
            # Drop the held DRIVE sequence -- and any discrete motion still
            # executing -- first: the robot is leaving manual control, so a
            # sequence still in flight would keep driving it through (and past)
            # the transition out.
            await self.stop_all_motion("release of control", nav_reason="release_control")
            # A robot in `passive` cannot be moved over the SDK; the release
            # itself must still go through so nobody is left holding it.
            # A robot lying down (`ready`, `stand_down`) is left lying down:
            # releasing is handing control back, not standing up (review
            # ruling 2026-10-30). And a standing robot whose battery is below
            # the drive floor, or unknown, lies down in its safe-stop state
            # rather than holding a stand it may not be able to carry --
            # release is battery tier 1, so it must never stand a low robot up.
            if sdk_state in PASSIVE_SDK_STATES:
                pass
            elif self._safety.release_lies_down(self._battery_percent_provider()):
                await self._adapter.set_state(caps.safe_stop_state)
            else:
                await self._adapter.set_state(self._recovery_state(caps, robot_type))
            self._safety.release_control()
            # A run paused by a take-over resumes (section 6.4), redoing the
            # step the take-over interrupted, ONLY when this release asks for
            # it with `params.resume_run is True` and comes from the operator
            # who paused it (the executor checks who). Any other release --
            # the console's 60 s deadman auto-release sends no flag -- hands
            # control back and leaves the run paused; idle power-down then
            # ends it poweredDown (ruling 2026-10-29, final review C2). While a
            # mission is driving, RELEASE_CONTROL never gets this far:
            # safety_manager refuses it REJECTED_MISSION_HOLDS_CONTROL.
            if self._mission_executor is not None and params.get("resume_run") is True:
                self._mission_executor.resume_after_release(command.initiated_by)
        elif command.type == "START_MISSION":
            await self._start_mission(params, starter=command.initiated_by)
        elif command.type == "STOP_MISSION":
            # From any operator, in any state, under the E-Stop latch too
            # (safety_manager approves it unconditionally): ending a run must
            # always work. An unknown or already-ended run_id is a no-op.
            run_id = params.get("run_id")
            if not run_id:
                raise SdkExecutionError("STOP_MISSION carries no run_id")
            await self._require_mission_executor().stop(str(run_id))
        elif command.type == "SET_RUN_GAIT":
            # The run's gait override (0.0.50): from any operator, like
            # STOP_MISSION, under the latch too -- storing it moves nothing;
            # the executor applies it only to a run that walks, never under
            # the E-Stop. A run_id that is not the active run is refused.
            await self._set_run_gait(params, robot_type)
        elif command.type == "RESUME":
            # Retry a run the robot paused as blocked (0.0.16), or resume one
            # an E-Stop paused (0.0.33); refused unless it is, and nobody
            # holds the robot. The gate has already refused it under the
            # latch and in `passive`; a refusal never ends the run.
            resume = _validated(ResumeParams, params, ())
            try:
                await self._require_mission_executor().resume_paused(resume.run_id, command.initiated_by)
            except MissionRejected as rejected:
                raise SdkExecutionError(f"{rejected.code}: {rejected.message}") from rejected
        elif command.type == "NAV_GOTO":
            # A continued part's walk back is "approach" (0.0.46).
            await self._nav_goto(params, command.command_id, dispatch_epoch, command.initiated_by,
                                 purpose=self._mission_nav_purpose(command.initiated_by, "goto"),
                                 robot_type=robot_type)
        elif command.type == "RETURN":
            # Return home (0.0.33): NAV_GOTO's path with the floor's home as
            # the goal, reported with purpose "return" -- "battery_return"
            # when it is a mission's walk home for its battery (0.0.46).
            await self._nav_goto(params, command.command_id, dispatch_epoch, command.initiated_by,
                                 purpose=self._mission_nav_purpose(command.initiated_by, "return"),
                                 robot_type=robot_type)
        elif command.type == "NAV_CANCEL":
            await self._nav_cancel()
        elif command.type == "NAV_RESOLVE":
            await self._nav_resolve(params, dispatch_epoch)
        elif command.type == "SET_NAV_STUCK_POLICY":
            command.result = self._set_nav_stuck_policy(params)
        elif command.type == "RESET_POSITION":
            # With nav, what the lidar made of the placement (placement_result);
            # without it, no result at all, as before.
            result = await self._reset_position(params)
            if result is not None:
                command.result = result
        elif command.type == "SET_STATE":
            # A held drive is cut first, here and for SET_GAIT / CHANGE_MODE:
            # its channel was picked once, when it started, so a /joy stick
            # would otherwise be held straight through a gesture, Sit, Safe
            # stop, a gait or a leg change (final review I2).
            await self._stop_drive()
            await self._adapter.set_state(params["state"])
        elif command.type == "SET_GAIT":
            # Gait names double as SDK target-state names (walk/flying_trot on
            # quad, wheel_loco on wheel), so set_target_state() performs the FSM
            # transition. safety_manager has already validated the gait against
            # the connected type and resolved a default if the client omitted
            # one, so this can never reach the SDK with an impossible gait.
            await self._stop_drive()
            await self._adapter.set_state(resolved_gait)
        elif command.type == "CHANGE_MODE":
            await self._stop_drive()
            await self._adapter.change_mode()
        elif command.type == "SET_SPEED_RATIO":
            await self._adapter.set_speed_ratio(clamped_speed_ratio if clamped_speed_ratio is not None else params["ratio"])
        elif command.type == "VELOCITY_SEQUENCE":
            speed_ratio = clamped_speed_ratio if clamped_speed_ratio is not None else params.get("speed_ratio")
            # resolved_gait, never params["gait"]: the old default of "walk"
            # mapped to SDK motion walk_velocity_seq, which a wheel robot does
            # not have -- so every wheel drive burst failed silently and manual
            # control looked dead.
            await self._adapter.send_velocity_sequence(params["steps"], resolved_gait, speed_ratio)
        elif command.type == "DRIVE":
            # A held setpoint, not a motion: "drive at this until told otherwise".
            # The driver keeps ONE long sequence in flight and re-issues it only
            # when this velocity actually changes, because every RPC boundary
            # costs a settle while step boundaries inside a sequence are free
            # (measured -- see velocity_driver.py). The old path sent a fresh
            # bounded burst per operator tick and stalled ~half of all samples.
            if self._velocity_driver is None:
                raise SdkExecutionError(
                    "DRIVE received but this bridge has no velocity driver configured"
                )
            if clamped_speed_ratio is not None:
                await self._adapter.set_speed_ratio(clamped_speed_ratio)
            velocity = (
                float(params.get("vx", 0.0)),
                float(params.get("vy", 0.0)),
                float(params.get("vyaw", 0.0)),
            )
            # DRIVE is not a CANCELLABLE_MOTION_TYPE, so the check at the top
            # does not cover it -- and set_speed_ratio above can take seconds
            # on a slow robot. An E-Stop or RELEASE_CONTROL landing in that gap
            # has already stopped the drive channel, so a drive started now
            # would outlive it. No await between this and the driver capturing
            # its own stop generation (final review I1).
            if dispatch_epoch is not None and dispatch_epoch != self._adapter.motion_epoch:
                raise SdkExecutionError(
                    "DRIVE was cancelled by a stop request before it reached the robot"
                )
            # The ratio and state matter only on /joy (drive_channel.py). The
            # ratio is the robot's own speed %, already set above with
            # set_speed_ratio; /joy no longer scales by it, only refuses a bad
            # one. The state decides whether /joy may drive at all (walk, or
            # balance_stand switched to walk before the first stick).
            await self._velocity_driver.set_velocity(
                velocity, resolved_gait, speed_ratio=clamped_speed_ratio, sdk_state=sdk_state,
            )
        elif command.type == "LINE_WALK":
            await self._adapter.line_walk(params["direction"], params.get("distance", 1.0))
        elif command.type == "ROTATE":
            await self._adapter.rotate(params["direction"], params.get("angle", 90.0))
        elif command.type == "CIRCLE":
            await self._adapter.circle(params.get("direction", "left"), params.get("turns", 1))
        elif command.type == "BALANCE_AXIS":
            await self._adapter.balance_axis(params["axis"], params["value"], params.get("duration", 2.0), params.get("mode", "dynamic"))
        elif command.type == "BALANCE_NEUTRAL":
            await self._adapter.balance_neutral()
        elif command.type == "BALANCE_SEQUENCE":
            await self._adapter.balance_sequence(params["steps"])
        elif command.type == "DYNAMIC_POSE":
            await self._adapter.dynamic_pose(
                params.get("duration", 2.0), params.get("roll_deg", 0.0),
                params.get("pitch_deg", 0.0), params.get("yaw_deg", 0.0), params.get("height_m", 0.0),
            )
        elif command.type == "STATIC_POSE":
            await self._adapter.static_pose(
                params.get("duration", 2.0), params.get("roll_deg", 0.0),
                params.get("pitch_deg", 0.0), params.get("yaw_deg", 0.0), params.get("height_m", 0.0),
            )
        elif command.type == "LED_SIGNAL":
            await self._adapter.set_led(params)
        elif command.type == "SNAPSHOT":
            # No robot call at all: the frame is already in stream_manager's
            # buffer, put there by the same DDS subscription that feeds the video
            # relay. See snapshots.py for why that is the whole capture.
            if self._snapshot_capturer is None:
                raise RuntimeError(
                    "snapshots are unavailable on this bridge -- they need the camera "
                    "DDS subscription, so set LOW_LEVEL_DDS_ENABLED=true and restart"
                )
            camera = params.get("camera") or "front"
            # Offloaded: the capturer POSTs the frame to the cloud, and a blocking
            # HTTP call on the event loop would stall telemetry and every other
            # command exactly as the un-offloaded SDK calls used to.
            command.result = await asyncio.to_thread(self._snapshot_capturer, camera)
        elif command.type == "STOP_SPEAK":
            # Deliberately not gated on anything: stopping audio is always safe,
            # and an operator hitting stop must not be told the robot is in the
            # wrong state to be quiet.
            await self._adapter.stop_speaking()
        elif command.type == "SPEAK":
            # Streaming mode, not file mode. `file_path` used to be forwarded
            # straight to the robot, but that path pointed at the *cloud's* disk
            # while the robot resolves VoiceCmd(type="file") against its OWN --
            # so the bytes never left the backend host and nothing ever played,
            # while the command still reported success. The bridge now fetches
            # the clip and streams the PCM, which needs no file on the robot.
            clip_id = params.get("clip_id")
            if not clip_id:
                raise RuntimeError(
                    "SPEAK requires clip_id. A bare file_path cannot work: it names a "
                    "file on the cloud backend, which neither this bridge nor the robot "
                    "can read (see audio_clips.py)."
                )
            if self._clip_fetcher is None:
                raise RuntimeError("no audio clip fetcher configured on this bridge")
            # Blocking HTTP GET -- offloaded for the same reason every SDK call is.
            pcm = await asyncio.to_thread(self._clip_fetcher, clip_id)
            await self._adapter.speak_pcm(pcm, volume=_volume_fraction(params))
        elif command.type == "SET_SPEAK_VOLUME":
            # Ungated like STOP_SPEAK, and for the same reason: it can only make
            # the robot quieter than the clip, and turning a blaring announcement
            # down must work whatever state the robot is in.
            self._adapter.set_speak_volume(_volume_fraction(params))
        elif command.type in ("START_SURVEY", "STOP_SURVEY", "FIND_MOVING", "REPROCESS_SURVEY",
                              "SET_SURVEY_KEEP", "DELETE_SURVEY_RECORDING", "SKIP_MOVING_SEARCH",
                              "PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE", "DELETE_SURVEY_CAMERAS"):
            # Nothing here moves the robot: the survey is the lidar's, driven by
            # hand with the ordinary controls. START/STOP ack once their work is
            # under way, FIND_MOVING and REPROCESS_SURVEY when it ends; how it
            # goes is on survey/status (survey_controller.py). Keep and Delete
            # recording (0.0.29) change the survey's files (recordings.py).
            # Skip for now (SKIP_MOVING_SEARCH, 0.0.29) acks at once: the
            # search stops on its own next poll. PROCESS_SURVEY_NOW and
            # SET_SURVEY_QUEUE (0.0.60) are the processing queue's
            # (survey_queue.QueueRunner) and ack at once too.
            try:
                await self._survey_command(command, params)
            finally:
                self._tell_recordings_changed()
        elif command.type == "DELETE_STORAGE_ENTRY":
            # Robot storage (0.0.62): one old test recording at the top of a
            # deletable folder (~/bags), by the operator's typed confirmation.
            # Moves nothing; the refusals are device_storage.delete_entry's.
            try:
                command.result = await self._delete_storage_entry(params)
            finally:
                self._tell_recordings_changed()
        elif command.type in ("SET_LIDAR_MOUNT", "SET_CALIBRATION_MODE"):
            result = await self._calibration_command(command.type, params, command.initiated_by)
            if result is not None:
                command.result = result
        elif command.type == "SYNC_MAP":
            command.result = await self._sync_map(params)
        elif command.type == "USE_NAV_MAP":
            command.result = await self._use_nav_map(params)
        elif command.type == "SET_FLOOR":
            command.result = await self._set_floor(params)
        elif command.type == "SET_SITE":
            command.result = await self._set_site(params)
        elif command.type == "SET_DETECTION":
            command.result = await self._set_detection(params)
        elif command.type == "GREET":
            command.result = await self._greet(params, sdk_state, caps, dispatch_epoch, greet_generation)
        elif command.type == "SET_GREETER":
            command.result = await self._set_greeter(params)
        elif command.type == "SYNC_CLOCK":
            command.result = await self._sync_clock()
        elif command.type == "SET_IDLE_TIMEOUT":
            command.result = await self._set_idle_timeout(params)
        elif command.type == "SET_CONNECTION_MODE":
            command.result = await self._set_connection_mode(params)
        elif command.type in WIFI_COMMAND_TYPES:
            # The full params, sealed password included (handle_command).
            command.result = await self._wifi_command(command, self._wifi_params.get(command.command_id, params))
        else:
            raise RuntimeError(f"unsupported command type for this build: {command.type}")

    # -- surveying and the lidar's calibration (0.0.23) ----------------------

    async def _delete_storage_entry(self, params: dict) -> dict:
        from shared.schemas import bridge_status as _bridge_status_schema
        from device_storage import StorageRejected

        model = getattr(_bridge_status_schema, "DeleteStorageEntryParams", None)
        if model is None:
            raise SdkExecutionError("REJECTED_STORAGE_UNAVAILABLE: this robot's shared/ is older than deleting "
                                    "old test recordings (schema 0.0.62) -- update it with update_edge.sh")
        if self._storage_entries is None:
            raise SdkExecutionError("REJECTED_STORAGE_UNAVAILABLE: this bridge does not report its storage")
        valid = _validated(model, params, ())
        try:
            freed = await asyncio.to_thread(self._storage_entries.delete_entry, valid.folder_key, valid.name)
        except StorageRejected as exc:
            raise SdkExecutionError(str(exc)) from exc
        return {"folder_key": valid.folder_key, "name": valid.name, "bytes_freed": freed}

    async def _survey_command(self, command: Command, params: dict) -> None:
        kind, by = command.type, command.initiated_by
        if self._survey is None:
            raise SdkExecutionError(
                "REJECTED_SURVEY_UNAVAILABLE: "
                + (self._survey_unavailable_reason or "surveys from the console are not available on this bridge"))
        schema = _survey_schema()
        from survey_controller import SurveyRejected

        model = {"START_SURVEY": getattr(schema, "StartSurveyParams", None),
                 "REPROCESS_SURVEY": getattr(schema, "ReprocessSurveyParams", None)}.get(kind)
        if model is not None and isinstance(params, dict) and _merge_asked_of_old_schema(model, params):
            raise SdkExecutionError(
                "REJECTED_SURVEY_UNAVAILABLE: this robot's software is older than adding a survey to a map "
                "(schema 0.0.57) -- update the device's shared/ to 0.0.57 with update_edge.sh")
        try:
            if kind == "START_SURVEY":
                start = _validated(schema.StartSurveyParams, params, ("floor_index",))
                if getattr(start, "merge", False):
                    # The robot is located where it stands, then records from
                    # there (0.0.57): it must be standing still.
                    try:
                        moving = self._safety.moving_source()
                    except Exception:  # noqa: BLE001 -- fail closed
                        logger.exception("moving source failed; treating the robot as moving")
                        moving = "unknown"
                    if moving:
                        raise SdkExecutionError(
                            f"REJECTED_ROBOT_MOVING: the robot is moving ({moving}) -- stop it, so it can "
                            "be placed on the map, then add the survey")
                # The survey takes the lidar from the nav stack, so nothing that
                # walks on the map may be running (safety_manager then refuses
                # them for as long as the survey has the lidar).
                executor = self._mission_executor
                if executor is not None and executor.active_run is not None:
                    raise SdkExecutionError(
                        "REJECTED_RUN_ACTIVE: a mission run is active -- stop it before starting a survey")
                if self._nav is not None and (self._nav.active or self._takeovers):
                    raise SdkExecutionError(
                        "REJECTED_NAV_GOAL_ACTIVE: the robot is walking to a point -- cancel it before "
                        "starting a survey")
                # A takeover of a queued processing run (0.0.60) comes back as
                # {"took_over": survey_id}: the ack says which one was cut.
                took = await self._survey.start(start, by)
                if isinstance(took, dict):
                    command.result = took
            elif kind == "STOP_SURVEY":
                # A "later" the bridge processes now anyway (a survey added to
                # a map, 0.0.60) comes back as {"processing": "now", "why"}.
                stopped = await self._survey.stop(_validated(schema.StopSurveyParams, params, ()), by)
                if isinstance(stopped, dict):
                    command.result = stopped
            elif kind in ("SET_SURVEY_KEEP", "DELETE_SURVEY_RECORDING", "DELETE_SURVEY_CAMERAS"):
                # A recording kept on the robot (0.0.29): its KEEP file, or the
                # recording itself gone with its results kept -- or, from
                # 0.0.62, only its camera video. The ack's result is
                # {"survey_id", "keep"} or {"survey_id", "bytes_freed"}.
                # DeleteRecordingParams (0.0.62) carries allow_uncopied; a
                # device whose shared/ lags reads the old SurveyIdParams, and
                # then deletes only what the server holds a verified copy of.
                keep = kind == "SET_SURVEY_KEEP"
                if keep:
                    model = getattr(schema, "SetSurveyKeepParams", None)
                elif kind == "DELETE_SURVEY_CAMERAS":
                    model = getattr(schema, "DeleteRecordingParams", None)
                else:
                    model = getattr(schema, "DeleteRecordingParams", None) or getattr(schema, "SurveyIdParams", None)
                handler = getattr(self._survey, {"SET_SURVEY_KEEP": "set_survey_keep",
                                                 "DELETE_SURVEY_RECORDING": "delete_recording",
                                                 "DELETE_SURVEY_CAMERAS": "delete_cameras"}[kind], None)
                if model is None or handler is None:
                    if kind == "DELETE_SURVEY_CAMERAS":
                        raise SdkExecutionError("REJECTED_SURVEY_UNAVAILABLE: this robot's software is older "
                                                "than deleting only the camera video (schema 0.0.62) -- "
                                                "update the device's shared/ to 0.0.62 with update_edge.sh")
                    raise SdkExecutionError("REJECTED_SURVEY_UNAVAILABLE: this robot's software is older "
                                            "than keeping or deleting a recording (schema 0.0.29) -- "
                                            f"{UPDATE_SHARED_0_0_29}")
                command.result = await handler(_validated(model, params, ()), by)
            elif kind in ("PROCESS_SURVEY_NOW", "SET_SURVEY_QUEUE"):
                # The processing queue (0.0.60). Results: {"queued_position",
                # "started"} or {"auto"}. The runner is handed over late
                # (main builds it after this sender), hence the callable.
                now = kind == "PROCESS_SURVEY_NOW"
                model = getattr(schema, "ProcessSurveyNowParams" if now else "SetSurveyQueueParams", None)
                queue = self._survey_queue() if callable(self._survey_queue) else self._survey_queue
                if model is None or queue is None:
                    raise SdkExecutionError("REJECTED_SURVEY_UNAVAILABLE: this robot's software is older "
                                            "than the survey processing queue (schema 0.0.60) -- "
                                            f"{UPDATE_SHARED_0_0_60}")
                valid = _validated(model, params, ())
                command.result = (await queue.process_now(valid.survey_id) if now
                                  else queue.set_auto(valid.auto))
            elif kind == "SKIP_MOVING_SEARCH":
                # "Skip for now" (0.0.29): the ack's result is {"skipped": true},
                # or {"skipped": false, "why": "already finished"} -- a skip
                # that came too late changes nothing and is not a failure.
                model = getattr(schema, "SurveyIdParams", None)
                if model is None or not hasattr(self._survey, "skip_moving"):
                    raise SdkExecutionError("REJECTED_SURVEY_UNAVAILABLE: this robot's software is older "
                                            "than skipping the search for things that moved (schema 0.0.29) -- "
                                            f"{UPDATE_SHARED_0_0_29}")
                command.result = await self._survey.skip_moving(_validated(model, params, ()), by)
            elif kind == "REPROCESS_SURVEY":
                # "Process again" / "Rebuild from recording" (0.0.29): returns
                # once the processing has ended, {"map_id", "moved_spots"} or
                # {"error"} -- the ack's result either way.
                model = getattr(schema, "ReprocessSurveyParams", None)
                if model is None or not hasattr(self._survey, "reprocess"):
                    raise SdkExecutionError("REJECTED_SURVEY_UNAVAILABLE: this robot's software is older "
                                            "than processing a survey again (schema 0.0.29) -- "
                                            f"{UPDATE_SHARED_0_0_29}")
                result = await self._survey.reprocess(_validated(model, params, ("floor_index",)), by)
                if isinstance(result, dict):
                    command.result = result
                    if result.get("error"):
                        raise SdkExecutionError(f"processing the survey again failed: {result['error']}")
            else:
                # Returns once the search has ended: {"map_id", "moved_spots"}
                # or {"error"} -- the ack's result either way.
                result = await self._survey.find_moving(
                    _validated(schema.FindMovingParams, params, ("floor_index", "sensitivity")), by)
                if isinstance(result, dict):
                    command.result = result
                    if result.get("error"):
                        raise SdkExecutionError(f"finding what moved failed: {result['error']}")
        except SurveyRejected as rejected:
            raise SdkExecutionError(str(rejected)) from rejected

    def _tell_recordings_changed(self) -> None:
        if self._recordings_changed is None:
            return
        try:
            self._recordings_changed()
        except Exception:  # noqa: BLE001 -- never fail the command over it
            logger.exception("telling the recordings watcher failed")

    async def _calibration_command(self, kind: str, params: dict, by: Optional[str]) -> Optional[dict]:
        """SET_LIDAR_MOUNT / SET_CALIBRATION_MODE: handed to the calibration,
        whose new LidarMountStatus is the ack's result (it is also published,
        retained, on sensors/lidar_mount)."""
        if self._calibration is None:
            raise SdkExecutionError(
                "REJECTED_CALIBRATION_UNAVAILABLE: the lidar calibration is not running on this bridge")
        from shared.schemas import sensors

        if kind == "SET_LIDAR_MOUNT":
            mount = (params or {}).get("mount")
            if isinstance(mount, dict):
                for name, value in mount.items():
                    if isinstance(value, bool):
                        raise SdkExecutionError(
                            f"REJECTED_INVALID_PARAMS: mount.{name} must be a number, not {value!r}")
            status = await self._calibration.set_mount(_validated(sensors.SetLidarMountParams, params, ()), by)
        else:
            status = await self._calibration.set_mode(_validated(sensors.SetCalibrationModeParams, params, ()), by)
        dump = getattr(status, "model_dump", None)
        return dump(mode="json") if dump is not None else None

    # -- "Send to robot" (0.0.26) --------------------------------------------

    async def _sync_map(self, params: dict) -> dict:
        """SYNC_MAP: replace this device's map files with the console's floor
        (map_sync.py). Refused, with nothing touched, when nav is off, when the
        map is not the one this robot is set up for, while a nav goal or a
        mission run is active, and under E-Stop (the safety gate refuses that
        first; checked again here, after its awaits). Returns the ack's result:
        {"map_hash", "changed", "relocalise"}."""
        if self._map_sync is None:
            raise SdkExecutionError(
                "REJECTED_NAV_DISABLED: nav is not on on this robot (NAV_ENABLED is not true), so it has no "
                "map to replace")
        from shared.schemas import commands as schema

        model = getattr(schema, "SyncMapParams", None)
        if model is None:  # map_sync is built only on 0.0.26, but never trust that here
            raise SdkExecutionError("REJECTED_MAP_SYNC_UNAVAILABLE: this robot's shared/ is older than 0.0.26")
        request = _validated(model, params, ("floor_index",))
        if self._nav_map_id is None:
            raise SdkExecutionError(
                "REJECTED_NAV_NO_MAP: this robot has no NAV_MAP_ID, so it is not set up for any map")
        if request.map_id != self._nav_map_id:
            raise SdkExecutionError(
                f"REJECTED_NAV_MAP_MISMATCH: this robot is set up for map {self._nav_map_id!r}, not "
                f"{request.map_id!r} -- its NAV_MAP_ID names the map it runs")
        # Another floor of this map (multi-floor, 0.0.45): map_sync updates
        # that floor's own files when the device holds it, and refuses
        # REJECTED_FLOOR_NOT_HELD otherwise -- never this floor's files.
        # Synchronous from here to begin().
        if self._site_moving:
            # A move started during the await above (fix round 3): _execute's
            # check came before it.
            raise SdkExecutionError(SITE_MOVING_REFUSAL)
        if self._safety.estop_active:
            raise SdkExecutionError("REJECTED_ESTOP: the robot is in E-Stop -- release it before sending a map")
        executor = self._mission_executor
        if executor is not None and executor.active_run is not None:
            raise SdkExecutionError(
                "REJECTED_RUN_ACTIVE: a mission run is active -- stop it before sending a map")
        nav = self._nav
        if nav is not None and (nav.active or nav.rechecking or self._takeovers):
            raise SdkExecutionError(
                "REJECTED_NAV_GOAL_ACTIVE: the robot is walking to a point -- cancel it before sending a map")
        from map_sync import MapSyncError

        try:
            # Synchronous up to here: from begin() on, the gate refuses every
            # walk (MAP_SYNC_LOCKED_COMMAND_TYPES) until the sync ends.
            task = self._map_sync.begin(request.map_hash, request.floor_index)
        except MapSyncError as exc:
            raise SdkExecutionError(str(exc)) from None
        try:
            # Shielded: the command's own timeout stops the wait, never the
            # sync -- a sync cut half-way would leave half-replaced files.
            return await asyncio.shield(task)
        except MapSyncError as exc:
            raise SdkExecutionError(f"sending the map failed: {exc}") from None

    # -- changing floor (SET_FLOOR, 0.0.45) -----------------------------------

    def floor_busy_reason(self, internal: bool) -> Optional[str]:
        """Why the floor may not be changed now, or None: floor_switch's
        `busy`. `internal` (the bridge's own swap, a stairs step) skips the
        run check only -- the run is the one changing floor."""
        if self._site_moving:
            return SITE_MOVING_REFUSAL
        if self._safety.estop_active and not internal:
            # Not for the bridge's own swap: a stairs step whose E-Stop was
            # deferred to the top has cut the motors there, and the swap that
            # follows moves nothing -- it makes the device's floor the robot's.
            return "REJECTED_ESTOP: the robot is in E-Stop -- release it before changing floor"
        if not internal and self._mission_run_exists():
            return "REJECTED_RUN_ACTIVE: a mission run is active -- stop it before changing floor"
        nav = self._nav
        if nav is not None and (nav.active or nav.rechecking or self._takeovers):
            return "REJECTED_NAV_GOAL_ACTIVE: the robot is walking to a point -- cancel it before changing floor"
        survey = self._survey
        if survey is not None and (getattr(survey, "busy", False) or getattr(survey, "lidar_held", False)):
            return "REJECTED_SURVEY_ACTIVE: a survey is recording or being processed -- wait until it is done"
        return None

    async def _set_floor(self, params: dict) -> dict:
        """SET_FLOOR: make another floor of this robot's map the active one,
        in place (floor_switch.FloorSwitcher.switch_floor). Returns the ack's
        result; every refusal and failure is the switcher's, named."""
        switcher = self.floor_switcher
        if switcher is None:
            raise SdkExecutionError(
                "REJECTED_NAV_DISABLED: nav is not on on this robot (NAV_ENABLED is not true), so it has no "
                "floors to change between")
        from shared.schemas import commands as schema

        model = getattr(schema, "SetFloorParams", None)
        if model is None:
            raise SdkExecutionError("REJECTED_FLOOR_UNAVAILABLE: this robot's shared/ is older than 0.0.45")
        request = _validated(model, params, ("floor_index",))
        if self._nav_map_id is None or request.map_id != self._nav_map_id:
            raise SdkExecutionError(
                f"REJECTED_NAV_MAP_MISMATCH: this robot runs map {self._nav_map_id!r}, not {request.map_id!r}")
        pose = None if request.pose is None else (request.pose.x_m, request.pose.y_m, request.pose.yaw_rad)
        from floor_switch import FloorSwitchError

        try:
            return await switcher.switch_floor(request.floor_index, pose, internal=False)
        except FloorSwitchError as exc:
            raise SdkExecutionError(str(exc)) from None

    # -- "Use this map" (0.0.29) ---------------------------------------------

    async def _use_nav_map(self, params: dict) -> dict:
        """USE_NAV_MAP: make another map (or a first one) this device's, and
        restart its nav stack on it (map_sync.MapSync.begin_use). Refused,
        with nothing downloaded or written, unless the robot is idle: nav off,
        E-Stop (the gate refuses it first; checked again here, after its
        awaits), a mission run, a walk or its re-check or a take-over, a survey
        recording or processing, or another map being sent or used. The nav
        stack's own refusals (not installed, not running) are map_sync's,
        before it downloads anything. Returns the ack's result:
        {"map_id", "floor_index", "map_hash", "relocalise": true}."""
        sync = self._map_sync
        if sync is None or not hasattr(sync, "begin_use"):
            raise SdkExecutionError(
                "REJECTED_NAV_DISABLED: nav is not on on this robot (NAV_ENABLED is not true, or its nav relay "
                "cannot run), so it has no map to change")
        from shared.schemas import commands as schema

        model = getattr(schema, "UseNavMapParams", None)
        if model is None:
            raise SdkExecutionError(
                f"REJECTED_MAP_SYNC_UNAVAILABLE: this robot's shared/ is older than 0.0.29 -- {UPDATE_SHARED_0_0_29}")
        request = _validated(model, params, ("floor_index",))
        from nav_map_choice import plain_map_id

        if not plain_map_id(request.map_id):
            # It becomes a directory name (~/maps/<map_id>/).
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: map_id: {request.map_id!r} is not a map id")
        if self._safety.estop_active:
            raise SdkExecutionError("REJECTED_ESTOP: the robot is in E-Stop -- release it before changing its map")
        executor = self._mission_executor
        if executor is not None and executor.active_run is not None:
            raise SdkExecutionError(
                "REJECTED_RUN_ACTIVE: a mission run is active -- stop it before changing the robot's map")
        nav = self._nav
        if nav is not None and (nav.active or nav.rechecking or self._takeovers):
            raise SdkExecutionError(
                "REJECTED_NAV_GOAL_ACTIVE: the robot is walking to a point -- cancel it before changing its map")
        survey = self._survey
        if survey is not None and (getattr(survey, "busy", False) or getattr(survey, "lidar_held", False)):
            raise SdkExecutionError(
                "REJECTED_SURVEY_ACTIVE: a survey is recording or being processed -- wait until it is done "
                "before changing the robot's map")
        from map_sync import MapSyncError, MapSyncRefused

        try:
            # Synchronous from the checks to here: from begin_use() on the gate
            # refuses every walk, placement and survey start, and a second
            # USE_NAV_MAP or SYNC_MAP, until it ends.
            task = sync.begin_use(request.map_id, request.floor_index, request.map_hash)
        except MapSyncError as exc:
            raise SdkExecutionError(str(exc)) from None
        try:
            # Shielded: the command's own timeout stops the wait, never the
            # switch -- one cut half-way would leave the files, the choice and
            # the nav stack disagreeing.
            return await asyncio.shield(task)
        except MapSyncRefused as exc:
            raise SdkExecutionError(str(exc)) from None
        except MapSyncError as exc:
            raise SdkExecutionError(f"using the map failed: {exc}") from None

    # -- the device's system clock (0.0.40) ----------------------------------

    def clock_busy_reason(self) -> Optional[str]:
        """Why the system clock may not be stepped now, or None. A step
        restarts the nav stack (clock_setter.py), so anything that uses it --
        a run, a walk, a survey, a map change -- must be over first."""
        executor = self._mission_executor
        if executor is not None and executor.active_run is not None:
            return "a mission run is active"
        nav = self._nav
        if nav is not None and (nav.active or nav.rechecking or self._takeovers):
            return "the robot is walking to a point"
        survey = self._survey
        if survey is not None and (getattr(survey, "busy", False) or getattr(survey, "lidar_held", False)):
            return "a survey is recording or being processed"
        sync = self._map_sync
        if sync is not None and getattr(sync, "active", False):
            return "the robot's map is being changed"
        return None

    async def _sync_clock(self) -> dict:
        keeper = self._clock_keeper
        if keeper is None:
            raise SdkExecutionError("REJECTED_CLOCK_UNAVAILABLE: this bridge cannot set the device's clock")
        from clock_setter import ClockRefused

        try:
            return await keeper.sync()
        except ClockRefused as exc:
            raise SdkExecutionError(str(exc)) from None

    # -- AI detection (0.0.31) -----------------------------------------------

    async def _set_detection(self, params: dict) -> dict:
        """SET_DETECTION: the operator's whole AI detection setting, written
        atomically for perception (detection_setting.py), which switches
        itself to match. Moves nothing and asks the robot nothing. Returns the
        ack's result: {"enabled": bool, "detectors": [ids] | None}."""
        try:
            from shared.schemas import detection as schema
        except ImportError:
            schema = None
        # getattr: a device whose shared/ is older than 0.0.31 still starts,
        # and refuses this with what to do about it.
        model = getattr(schema, "SetDetectionParams", None)
        if model is None:
            raise SdkExecutionError(
                "REJECTED_DETECTION_UNAVAILABLE: this robot's shared/ is older than 0.0.31 -- update the "
                "device's shared/ with update_edge.sh")
        setting = _validated(model, params, ())
        detectors = None if setting.detectors is None else list(setting.detectors)
        import detection_setting

        try:
            # Offloaded: it fsyncs, and the loop carries telemetry and E-Stop.
            await asyncio.to_thread(detection_setting.write, setting.enabled, detectors,
                                    self._detection_setting_file)
        except OSError as exc:
            raise SdkExecutionError(f"writing the AI detection setting failed: {exc}") from None
        logger.info("AI detection set %s%s", "on" if setting.enabled else "off",
                    "" if detectors is None else " with " + ", ".join(detectors))
        return {"enabled": setting.enabled, "detectors": detectors}

    # -- the Greet button and Greeter mode (0.0.36) -----------------------------

    async def _greet(self, params: dict, sdk_state: Optional[str], caps, dispatch_epoch: Optional[int],
                     greet_generation: Optional[int]) -> dict:
        """GREET: wave, speak and maybe dance, then stand as before
        (greet.GreetRoutine). The gate has checked the robot stands, nobody
        else holds it, no E-Stop and the battery; the mission check ran ahead
        of it."""
        if _GreetParams is None:
            raise SdkExecutionError(UPDATE_SHARED_0_0_36)
        greet = _validated(_GreetParams, params, ("wave_seconds", "volume"))
        # The stand the robot was in, to go back to; the type's stand state if
        # the robot was read as something else (the gate refuses that anyway).
        restore = sdk_state if sdk_state in GREET_STANDING_SDK_STATES else caps.stand_state
        # A held drive from the same operator's other tab is cut first, as
        # SET_STATE does.
        await self._stop_drive()
        # Synchronously from here into the routine (run() creates its task
        # before its first await): a command that ended greetings, or a stop
        # request, since this GREET was approved means it never starts.
        if greet_generation is not None and greet_generation != self._greet_generation:
            raise GreetCancelled("GREET was cancelled by a later command before it reached the robot")
        if dispatch_epoch is not None and dispatch_epoch != self._adapter.motion_epoch:
            raise GreetCancelled("GREET was cancelled by a stop request before it reached the robot")
        return await self.greeting.run(greet.clip_id, greet.dance, greet.wave_seconds, greet.volume, restore)

    async def _set_greeter(self, params: dict) -> dict:
        """SET_GREETER: the whole Greeter setting, kept on the device
        (greeter_setting.py) and handed to the watcher. Moves nothing. With
        Greeter mode on, its greeting is kept on the device first, so a clip
        that cannot be had is refused now rather than missing later. Returns
        the ack's result: the Greeter status (GreeterStatus)."""
        if _SetGreeterParams is None:
            raise SdkExecutionError(UPDATE_SHARED_0_0_36)
        setting = _validated(_SetGreeterParams, params, (
            "trigger_distance_m", "facing_distance_m", "dance_min_distance_m", "cooldown_s", "min_battery_pct"))
        if setting.clip_id:
            try:
                await self._clips.get(setting.clip_id)
            except SdkExecutionError as exc:
                if setting.enabled:
                    raise SdkExecutionError(f"REJECTED_CLIP_UNAVAILABLE: {exc}") from None
                logger.warning("Greeter setting stored without its greeting on the device: %s", exc)
        import greeter_setting

        try:
            # Offloaded: it fsyncs, and the loop carries telemetry and E-Stop.
            await asyncio.to_thread(greeter_setting.write, setting.model_dump(mode="json"),
                                    self._greeter_setting_file)
        except OSError as exc:
            raise SdkExecutionError(f"writing the Greeter setting failed: {exc}") from None
        logger.warning("Greeter mode set %s (greeting %s, dance %s, trigger %.1f m, facing %.1f m, cooldown %gs)",
                       "ON" if setting.enabled else "off", setting.clip_id or "none", setting.dance or "none",
                       setting.trigger_distance_m, setting.facing_distance_m, setting.cooldown_s)
        if self._greeter is not None:
            self._greeter.apply(setting)
            return self._greeter.status().model_dump(mode="json")
        return {"enabled": setting.enabled, "phase": "off" if not setting.enabled else "blocked",
                "blocked_reason": None if not setting.enabled else "no_watcher",
                "setting": setting.model_dump(mode="json")}

    async def _set_idle_timeout(self, params: dict) -> dict:
        """SET_IDLE_TIMEOUT (0.0.47): the robot's idle safe stop, kept on the
        device (idle_setting.py) and applied to the running IdleMonitor at
        once, which re-arms its clock. Written first: a failed write fails the
        command and the robot keeps the old value. Moves nothing. Returns
        {"timeout_s": ...}, the value now in use."""
        model = getattr(_commands_schema, "SetIdleTimeoutParams", None)
        if model is None:
            raise SdkExecutionError(
                "REJECTED_IDLE_TIMEOUT_UNAVAILABLE: this robot's shared/ is older than 0.0.47 -- "
                "update the device's shared/ with update_edge.sh")
        if self._idle_timeout_changed is None:
            raise SdkExecutionError("REJECTED_IDLE_TIMEOUT_UNAVAILABLE: this bridge runs no idle monitor")
        timeout_s = _validated(model, params, ("timeout_s",)).timeout_s
        import idle_setting

        try:
            # Offloaded: it fsyncs, and the loop carries telemetry and E-Stop.
            await asyncio.to_thread(idle_setting.write, timeout_s, self._idle_setting_file)
        except (OSError, ValueError) as exc:
            raise SdkExecutionError(f"writing the idle setting failed: {exc}") from None
        self._idle_timeout_changed(timeout_s)
        logger.warning("idle safe stop set to %s from the console",
                       "never" if timeout_s == 0 else f"{timeout_s}s")
        return {"timeout_s": timeout_s}

    # -- "Move to site" (0.0.29) ---------------------------------------------

    def connection_mode_busy_reason(self, doing: str = "switching the robot's connection mode") -> Optional[str]:
        """Why the connection mode may not be switched now, or None. The
        switch restarts the bridge onto another broker, so the robot must be
        idle, as for a site move (_set_site): no E-Stop latch, no mission run
        (running or paused), no walk or take-over, nobody holding control --
        the sender included -- no survey and no map being sent. SWITCH_WIFI
        (0.0.52) asks the same, with its own `doing` in the words."""
        tail = f" before {doing}"
        if self._site_moving:
            return SITE_MOVING_REFUSAL
        if self._safety.estop_active:
            return "REJECTED_ESTOP: the robot is in E-Stop -- release it" + tail
        if self._mission_run_exists():
            return "REJECTED_RUN_ACTIVE: a mission run is active -- stop it" + tail
        nav = self._nav
        if self._takeovers or (nav is not None and (nav.active or nav.rechecking)):
            return "REJECTED_NAV_GOAL_ACTIVE: the robot is walking to a point -- cancel it" + tail
        owner = self._safety.control_owner
        if owner is not None:
            return f"REJECTED_CONTROL_HELD: {owner} has control -- release it" + tail
        survey = self._survey
        if survey is not None and (getattr(survey, "busy", False) or getattr(survey, "lidar_held", False)):
            return "REJECTED_SURVEY_ACTIVE: a survey is recording or being processed -- wait until it is done" + tail
        sync = self._map_sync
        if sync is not None and getattr(sync, "active", False):
            return "REJECTED_MAP_SYNCING: a map is being sent to the robot -- wait until it is done" + tail
        return None

    async def _set_connection_mode(self, params: dict) -> dict:
        """SET_CONNECTION_MODE (0.0.49): ask the device's roverhub-mode to
        switch to cloud or dev. Refused, with nothing asked, unless the robot
        is idle (connection_mode_busy_reason) and the switch is installed
        for this bridge. roverhub-mode `request` checks again, records
        `requested` and schedules the switch 5 s later in its own unit -- the
        switch restarts this bridge, so it cannot be a child of it. Completed
        means scheduled, never switched: the outcome reaches the console in
        BridgeRegistration.connection_mode.last_switch. Returns
        {"mode", "switching": true, "message"}."""
        model = getattr(_commands_schema, "SetConnectionModeParams", None)
        if model is None:
            raise SdkExecutionError(
                "REJECTED_MODE_SWITCH_UNAVAILABLE: this robot's shared/ is older than 0.0.49 -- "
                "update the device's shared/ with update_edge.sh")
        mode = _validated(model, params, ("mode",)).mode
        switch = self._connection_mode
        if switch is None:
            raise SdkExecutionError("REJECTED_MODE_SWITCH_UNAVAILABLE: this bridge cannot switch its connection mode")
        current = switch.mode()
        if current is None:
            raise SdkExecutionError(
                "REJECTED_MODE_SWITCH_UNAVAILABLE: this device is not set up for connection modes -- on the "
                "device, run scripts/install_cloud_mode.sh (guide 27)")
        if current == mode:
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: the robot is already in {mode} mode")
        if not switch.console_switch:
            raise SdkExecutionError(
                "REJECTED_MODE_SWITCH_UNAVAILABLE: the console's switch is not installed on this device -- "
                "re-run scripts/install_cloud_mode.sh there, then restart the bridge (guide 27)")
        # A WiFi switch under way (0.0.52) would race this one: both move the
        # robot's link. Read off the loop before the busy check, so from the
        # busy check to the request below there is still no await.
        net = self._robot_network
        wifi_last = await asyncio.to_thread(net.last_change) if net is not None else None
        busy = self.connection_mode_busy_reason()
        if busy is not None:
            raise SdkExecutionError(busy)
        if _recently_pending(wifi_last):
            raise SdkExecutionError(
                "REJECTED_WIFI_CHANGE_PENDING: a WiFi switch is under way -- wait until it is done before "
                "switching the robot's connection mode")
        from connection_mode import ModeSwitchRefused

        try:
            message = await switch.request(mode)
        except ModeSwitchRefused as exc:
            raise SdkExecutionError(f"REJECTED_MODE_SWITCH_REFUSED: {exc}") from None
        if self._connection_mode_requested is not None:
            try:
                self._connection_mode_requested()
            except Exception:  # noqa: BLE001 -- the switch is scheduled either way
                logger.exception("publishing the registration after a mode switch request failed")
        return {"mode": mode, "switching": True, "message": message}

    # -- Saved WiFi (0.0.52) ---------------------------------------------------

    async def _wifi_command(self, command: Command, params: Optional[dict]) -> dict:
        """SAVE_WIFI, FORGET_WIFI, SWITCH_WIFI: checked here, then asked of
        the root helper (robot_network.RobotNetwork.request), whose own
        refusal code passes through. Nothing of `params` is logged, and no
        refusal echoes the sealed password. `initiated_by` comes from the
        command (the server sets it), never from params."""
        from robot_network import NOT_SET_UP, WifiRefused

        names = {"SAVE_WIFI": "SaveWifiParams", "FORGET_WIFI": "ForgetWifiParams",
                 "SWITCH_WIFI": "SwitchWifiParams"}
        model = getattr(_commands_schema, names[command.type], None)
        if model is None:
            raise SdkExecutionError(
                "REJECTED_WIFI_UNAVAILABLE: this robot's shared/ is older than 0.0.52 -- "
                "update the device's shared/ with update_edge.sh")
        request = _validated(model, params, ())
        net = self._robot_network
        if net is None or not getattr(net, "console_wifi", False):
            raise SdkExecutionError(f"REJECTED_WIFI_UNAVAILABLE: {NOT_SET_UP}")
        by = command.initiated_by if command.initiated_by and command.initiated_by != "unknown" else None
        try:
            if command.type == "SAVE_WIFI":
                result = await self._save_wifi(net, request, command.robot_id, by)
            elif command.type == "FORGET_WIFI":
                result = await self._forget_wifi(net, request, by)
            else:
                result = await self._switch_wifi(net, request, by)
        except WifiRefused as exc:
            raise SdkExecutionError(str(exc)) from None
        if self._network_changed is not None:
            try:
                self._network_changed()
            except Exception:  # noqa: BLE001 -- the change is asked for either way
                logger.exception("reading the network again after a WiFi change failed")
        return result

    async def _save_wifi(self, net, request, robot_id: str, by: Optional[str]) -> dict:
        """Saving moves nothing and activates nothing: allowed while busy. A
        password sealed to a key this robot no longer holds is refused here,
        before the helper (which checks again, by opening it)."""
        op = {"op": "add", "ssid": request.ssid, "security": request.security, "hidden": request.hidden,
              "robot_id": robot_id, "initiated_by": by}
        if request.sealed is not None:
            key = await asyncio.to_thread(net.wifi_key)
            if key is None:
                raise SdkExecutionError(
                    "REJECTED_WIFI_UNAVAILABLE: this robot has no WiFi key to open a password with -- "
                    "guide 28 §2")
            if key["kid"] != request.sealed.kid:
                raise SdkExecutionError(
                    "REJECTED_WIFI_KEY_CHANGED: the password was sealed to a key this robot no longer holds "
                    "-- reload the console and add the network again")
            op["sealed"] = request.sealed.model_dump()
        await net.request(op)
        logger.warning("WiFi network %r saved from the console by %s", request.ssid, by or "unknown")
        return {"saved": request.ssid}

    def _latest_network(self) -> Optional[dict]:
        source = self._network_report
        try:
            report = source() if source is not None else None
        except Exception:  # noqa: BLE001
            report = None
        return report if isinstance(report, dict) else None

    @staticmethod
    def _saved_entry(report: Optional[dict], ssid: str) -> Optional[dict]:
        for entry in (report or {}).get("saved_wifi") or ():
            if isinstance(entry, dict) and entry.get("ssid") == ssid:
                return entry
        return None

    async def _forget_wifi(self, net, request, by: Optional[str]) -> dict:
        """Never the network in use: forgetting it would drop the link the
        console reaches the robot on. Allowed while busy otherwise."""
        report = self._latest_network()
        entry = self._saved_entry(report, request.ssid)
        connected = ((report or {}).get("wifi") or {}).get("ssid")
        if (entry is not None and entry.get("in_use")) or connected == request.ssid:
            raise SdkExecutionError(
                f"REJECTED_WIFI_IN_USE: the robot is using {request.ssid!r} now -- switch it to another "
                "network first")
        await net.request({"op": "remove", "ssid": request.ssid, "initiated_by": by})
        logger.warning("WiFi network %r forgotten from the console by %s", request.ssid, by or "unknown")
        return {"forgotten": request.ssid}

    def _mode_switch_pending(self) -> bool:
        switch = self._connection_mode
        if switch is None:
            return False
        try:
            last = (switch.report() or {}).get("last_switch")
        except Exception:  # noqa: BLE001
            return False
        return _recently_pending(last)

    @staticmethod
    async def _in_range_now(net, ssid: str) -> bool:
        """Whether a fresh helper scan sees `ssid`. False when the helper
        cannot scan (unavailable, refused, or an odd reply): then the
        report's answer, not in range, stands."""
        from robot_network import WifiRefused

        try:
            reply = await net.request({"op": "scan"})
        except WifiRefused:
            return False
        networks = reply.get("networks") if isinstance(reply, dict) else None
        if not isinstance(networks, list):
            return False
        return any(isinstance(n, dict) and n.get("ssid") == ssid for n in networks)

    async def _switch_wifi(self, net, request, by: Optional[str]) -> dict:
        """Only from an idle robot (connection_mode_busy_reason: the link
        drops for 10-30 s), only to a saved network in range, and never while
        a WiFi change or a connection mode switch is under way. The helper
        schedules the change 5 s later in its own unit, so this ack gets out
        first; the outcome reaches the console in wifi_last_change."""
        # The file reads first: from the busy check to the helper's request
        # there is no await, so nothing can take the robot in between.
        mode_pending = await asyncio.to_thread(self._mode_switch_pending)
        wifi_last = await asyncio.to_thread(net.last_change)
        busy = self.connection_mode_busy_reason("switching the robot's WiFi")
        if busy is not None:
            raise SdkExecutionError(busy)
        if mode_pending:
            raise SdkExecutionError(
                "REJECTED_WIFI_CHANGE_PENDING: the robot's connection mode is being switched -- wait until it "
                "is done")
        if _recently_pending(wifi_last):
            raise SdkExecutionError(
                "REJECTED_WIFI_CHANGE_PENDING: a WiFi switch is under way -- wait until it is done")
        report = self._latest_network()
        if report is None or report.get("saved_wifi") is None:
            raise SdkExecutionError(
                "REJECTED_WIFI_NOT_IN_RANGE: the robot has not reported which networks are in range yet -- "
                "try again in a few seconds")
        entry = self._saved_entry(report, request.ssid)
        if entry is None:
            raise SdkExecutionError(f"REJECTED_WIFI_NOT_SAVED: {request.ssid!r} is not saved on this robot")
        if entry.get("in_use"):
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: the robot is already on {request.ssid!r}")
        if not entry.get("in_range"):
            # The report's range is the last 10 s read of a scan NetworkManager
            # ran by itself, which can be minutes old. Ask for one fresh scan
            # (the helper caps it at 12 s) and decide from that. Only names,
            # signal and security come back; nothing of it is logged or acked.
            if not await self._in_range_now(net, request.ssid):
                raise SdkExecutionError(
                    f"REJECTED_WIFI_NOT_IN_RANGE: {request.ssid!r} is not in range of the robot")
            # The scan awaited: check again, with no await from the busy
            # check to the request (the file read goes first, off the loop).
            mode_pending = await asyncio.to_thread(self._mode_switch_pending)
            busy = self.connection_mode_busy_reason("switching the robot's WiFi")
            if busy is not None:
                raise SdkExecutionError(busy)
            if mode_pending:
                raise SdkExecutionError(
                    "REJECTED_WIFI_CHANGE_PENDING: the robot's connection mode is being switched -- wait until "
                    "it is done")
        await net.request({"op": "switch", "ssid": request.ssid, "initiated_by": by})
        logger.warning("WiFi switch to %r requested from the console by %s", request.ssid, by or "unknown")
        return {"switching": True, "ssid": request.ssid}

    async def _set_site(self, params: dict) -> dict:
        """SET_SITE: move this robot to another site of the organisation.
        Refused, with nothing written, unless the robot is idle -- E-Stop
        (the gate refuses it first; checked again here), a mission run, a walk
        or its re-check or a take-over, a survey recording or processing, a
        map being sent or used -- or when this bridge cannot restart itself.
        Then: the map choice is removed (a map belongs to one site; put back
        if the site cannot be written), the site choice written
        (site_choice.py, read at start over SITE_ID), the nav unit restarted
        so Nav2 loads what the restarted bridge reads (MapSync.
        restart_nav_for_move; skipped, logged, when it cannot be), and
        handle_command asks for the restart once the ack is out. From the
        move's start, SITE_MOVE_LOCKED_COMMAND_TYPES are refused
        REJECTED_SITE_MOVING until the bridge has gone (or the move failed).
        Returns the ack's result: {"site_id", "restarting": true}."""
        from shared.schemas import commands as schema

        model = getattr(schema, "SetSiteParams", None)
        if model is None:
            raise SdkExecutionError(
                f"REJECTED_SITE_MOVE_UNAVAILABLE: this robot's shared/ is older than 0.0.29 -- {UPDATE_SHARED_0_0_29}")
        request = _validated(model, params, ())
        import site_choice

        # Synchronous from here to setting _site_moving below: two SET_SITEs
        # both past the gates (each awaited the robot) must not both move.
        if self._site_moving or self._site_move is not None:
            raise SdkExecutionError(SITE_MOVING_REFUSAL)
        if not site_choice.plain_site_id(request.site_id):
            # It becomes a topic level.
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: site_id: {request.site_id!r} is not a site id")
        if self._site_id is not None and request.site_id == self._site_id:
            raise SdkExecutionError(f"REJECTED_INVALID_PARAMS: the robot is already at site {request.site_id}")
        if self._restart_bridge is None:
            raise SdkExecutionError("REJECTED_SITE_MOVE_UNAVAILABLE: this bridge cannot restart itself (it is not "
                                    "run by systemd), so it cannot move to another site -- run it as the "
                                    "roverhub-bridge service (guide 06), or change SITE_ID in its .env and "
                                    "restart it by hand")
        if self._safety.estop_active:
            raise SdkExecutionError("REJECTED_ESTOP: the robot is in E-Stop -- release it before moving it "
                                    "to another site")
        executor = self._mission_executor
        if executor is not None and executor.active_run is not None:
            raise SdkExecutionError(
                "REJECTED_RUN_ACTIVE: a mission run is active -- stop it before moving the robot to another site")
        nav = self._nav
        if self._takeovers or (nav is not None and (nav.active or nav.rechecking)):
            raise SdkExecutionError(
                "REJECTED_NAV_GOAL_ACTIVE: the robot is walking to a point -- cancel it before moving the robot "
                "to another site")
        owner = self._safety.control_owner
        if owner is not None:
            # A person driving (or just holding the robot): the restart would
            # drop their control mid-drive (ruling, Task 7b fix round 1).
            raise SdkExecutionError(
                f"REJECTED_CONTROL_HELD: {owner} has control -- release it before moving the robot to another site")
        survey = self._survey
        if survey is not None and (getattr(survey, "busy", False) or getattr(survey, "lidar_held", False)):
            raise SdkExecutionError(
                "REJECTED_SURVEY_ACTIVE: a survey is recording or being processed -- wait until it is done "
                "before moving the robot to another site")
        sync = self._map_sync
        if sync is not None and getattr(sync, "active", False):
            raise SdkExecutionError(
                "REJECTED_MAP_SYNCING: a map is being sent to the robot -- wait until it is done before moving "
                "the robot to another site")
        import nav_map_choice

        # Shielded, like a map switch: the command's timeout stops the wait,
        # never the move (a cut one would leave the map choice gone and the
        # site unwritten); handle_command then settles it (_settle_site_move).
        # From here until the bridge has restarted, new work is refused
        # (SITE_MOVE_LOCKED_COMMAND_TYPES); set with no await since the checks.
        self._site_moving = True
        restart_nav = getattr(sync, "restart_nav_for_move", None) if sync is not None else None
        move = asyncio.ensure_future(asyncio.to_thread(_move_site_files, request.site_id, restart_nav))
        self._site_move = move
        try:
            await asyncio.shield(move)
        except (OSError, ValueError) as exc:
            self._site_move = None
            self._site_moving = False
            raise SdkExecutionError(f"moving the robot failed: {exc}") from None
        except Exception:
            # Anything else failed it too (never a CancelledError, which is
            # the command's timeout: _settle_site_move then waits for the move).
            self._site_move = None
            self._site_moving = False
            raise
        self._site_move = None
        logger.warning("moving to site %s: the site choice is written, the map choice cleared (%s) and the nav "
                       "stack restarted; the bridge restarts once the ack is out", request.site_id,
                       nav_map_choice.choice_path())
        return {"site_id": request.site_id, "restarting": True}

    @staticmethod
    def warm_up_chain(robot_type: Optional[str], sdk_state: Optional[str] = None) -> tuple:
        """The states warm_up sends, in order. With `sdk_state` (TAKE_CONTROL's
        alone, read just before), the steps the robot is already past are
        left out: already in one of its velocity gaits (walk or flying_trot on
        quad, wheel_loco on wheel) -> nothing, and the operator's gait is
        kept; at the stand state -> only the gait. Each step sent costs its
        transition plus DEFAULT_STATE_SETTLE_S (2 s), and re-sending
        balance_stand to a walking robot stopped it into a stand first
        (operator, 2026-12-09). Any other state, or None (unknown, or the
        mission executor's warm-up), gets the whole chain as before."""
        caps = capabilities_for(robot_type)
        if robot_type == "wheel":
            # wheel_loco is wheel mode's equivalent of balance_stand, and is
            # simultaneously its drive state -- there is no separate gait to
            # engage afterwards.
            chain = (caps.stand_state,)
        else:
            chain = (caps.stand_state, caps.default_gait)
        if sdk_state is None:
            return chain
        if sdk_state in caps.velocity_gaits or sdk_state == chain[-1]:
            return ()
        if sdk_state in selectable_gaits(robot_type):
            # The robot's RL walking mode (0.0.48): the operator chose it and
            # /joy drives it; the chain would put the robot back in walk.
            return ()
        if sdk_state in chain:
            return chain[chain.index(sdk_state) + 1:]
        return chain

    async def warm_up(self, robot_type: Optional[str], sdk_state: Optional[str] = None) -> None:
        """Stand the robot up ready to drive: TAKE_CONTROL's chain, shared with
        the mission executor's start and resume (BridgeExecutorHost.warm_up).
        `sdk_state` skips the steps the robot is already past
        (warm_up_chain); only TAKE_CONTROL passes it -- a mission's start and
        resume always send the whole chain, because a route leg needs `walk`
        and a robot trotting under an operator must not keep flying_trot.

        commandPolicy.ts allows TAKE_CONTROL from STAND (balance_stand)
        or PASSIVE (stand_down) -- the operator shouldn't have to
        separately click Stand first. For quad robots this runs the
        SDK's own documented warm-up chain (balance_stand() then
        walk(), high_level.md E9) so it works the same whether
        starting from stand_down or already standing (a redundant
        balance_stand call when already standing is harmless).
        Without the walk() step, abstract_state would flip to
        MANUAL/ASSISTED but the SDK itself would stay at balance_stand,
        so every subsequent VELOCITY_SEQUENCE burst would have nothing
        to move from. Wheel robots have no equivalent balance stage in
        their FSM (docs/03-sdk-integration.md SS7.2's wheeled state
        list has no balance_stand) -- wheel_loco is the direct target.
        The chain never starts from `passive`: safety_manager refuses
        TAKE_CONTROL while the robot is in it, because the SDK cannot
        bring a robot out of `passive` (PASSIVE_NEEDS_REMOTE). This used
        to insert `ready` first for that case; that step hung for the
        whole command budget every time it ran (2026-10-26).
        """
        chain = self.warm_up_chain(robot_type, sdk_state)
        if not chain and self._safety.estop_active:
            # Nothing to send, but an E-Stop that landed since the gate still
            # ends the take-over: nobody is handed a stopped robot.
            raise SdkExecutionError("REJECTED_ESTOP: E-Stop was pressed before control was taken")
        for target in chain:
            # An E-Stop that lands mid-chain must end it: nothing serialises
            # commands, so without this a mission start's (or resume's)
            # warm-up went on to `walk` after the E-Stop's `emergency`
            # (Task 8 review, 2026-10-29). A set_state already in flight is
            # untracked by cancel_motions and still lands; this stops the next.
            if self._safety.estop_active:
                raise SdkExecutionError(
                    f"REJECTED_ESTOP: E-Stop was pressed during the stand-up; `{target}` not sent"
                )
            await self._adapter.set_state(target, settle_on_report=True)

    def _require_mission_executor(self):
        if self._mission_executor is None:
            raise RuntimeError(
                "mission runs are not available on this bridge (no mission executor attached)"
            )
        return self._mission_executor

    async def _start_mission(self, params: dict, starter: Optional[str] = None) -> None:
        """START_MISSION: validate the program, then hand it to the executor.

        Returns once the run is running, not when it ends: the command's ack
        means "started" (spec 2026-10-29 section 6.1), and the run's end
        arrives as a run event. A refusal is raised as "<CODE>: <message>" so
        the ack's failure_reason leads with a code the backend and the
        operator's client can recognise (runs/dispatch.py fails the run with
        it).
        """
        executor = self._require_mission_executor()
        run_id = params.get("run_id")
        if not isinstance(run_id, str) or not run_id:
            raise SdkExecutionError("REJECTED_INVALID_PROGRAM: START_MISSION carries no run_id")
        try:
            steps = _PROGRAM_STEPS.validate_python(params.get("steps"))
        except ValidationError as exc:
            first = exc.errors()[0]
            where = ".".join(str(part) for part in first["loc"]) or "steps"
            raise SdkExecutionError(
                f"REJECTED_INVALID_PROGRAM: the program's steps are not valid "
                f"({exc.error_count()} error(s); first at {where}: {first['msg']})"
            ) from None
        # The staircases the route climbs (0.0.45): carried with the run.
        try:
            from staircases import parse_staircases
            run_staircases = parse_staircases(params.get("staircases"))
        except ValueError as exc:
            raise SdkExecutionError(f"REJECTED_INVALID_PROGRAM: {exc}") from None
        self._run_staircases = run_staircases
        building_hash = params.get("building_hash")
        self.run_building_hash = building_hash if isinstance(building_hash, str) else None
        # Refused whole, before anything moves, rather than failing at the step:
        # a program that carries the control plane is not one to half-run.
        # safety_manager refuses the same steps again at the gate.
        try:
            forbidden = _forbidden_step(steps)
            # Route legs and blind walking (route_checks, 0.0.16); Stairs steps
            # (0.0.21): their zones, and whether this bridge can climb at all.
            robot_type = getattr(self._adapter, "robot_type", None)
            problem = start_problem(
                steps, self._nav, self._check_map, self._nav_zone_gate, self._require_nav,
                stairs_unsupported=lambda: executor.stairs_unsupported_reason(robot_type),
                staircase_lookup=self.lookup_staircase,
            )
        except UnknownStepKind as exc:
            raise SdkExecutionError(f"REJECTED_INVALID_PROGRAM: {exc}") from None
        if forbidden is not None:
            raise SdkExecutionError(
                f"REJECTED_INVALID_PROGRAM: a mission may not send {forbidden.type} "
                f"(block {forbidden.blockId})"
            )
        if problem is not None:
            raise SdkExecutionError(problem)
        max_duration_s = params.get("max_duration_s")
        if max_duration_s is not None:
            try:
                max_duration_s = float(max_duration_s)
            except (TypeError, ValueError):
                raise SdkExecutionError(
                    f"REJECTED_INVALID_PROGRAM: max_duration_s is not a number ({max_duration_s!r})"
                ) from None
        # Door prompts (0.0.43). Bad ones are logged and left out: the run
        # starts without them rather than not at all. Sent only when there are
        # any, so an executor from before them is called as it always was.
        extras = {}
        if params.get("doors") is not None:
            floor = await asyncio.to_thread(_chosen_floor, self._nav_map_id) if self._nav_map_id else None
            doors = parse_doors(params.get("doors"), floor)
            if doors:
                extras["doors"] = doors
        voice_lines = params.get("voice_lines")
        if isinstance(voice_lines, dict) and voice_lines:
            extras["voice_lines"] = voice_lines
        part = self._mission_part_params(params, steps, run_id)
        if part is not None:
            extras["part"] = part
        handed = await self._hand_own_control_to_the_run(starter)
        if handed:
            self._control_back_to[run_id] = starter
        try:
            await executor.start(run_id, steps, max_duration_s, **extras)
        except MissionRejected as rejected:
            self._control_back_to.pop(run_id, None)
            if handed and self._safety.control_owner is None:
                # Refused: the operator keeps the control they had.
                self._safety.acquire_control(starter)
            raise SdkExecutionError(f"{rejected.code}: {rejected.message}") from rejected

    async def _hand_own_control_to_the_run(self, starter: Optional[str]) -> bool:
        """The operator holding control starts a mission: their control goes to
        the run (operator's ruling 2026-12-11, "if I start a mission and I have
        control we just start the mission"). Their drive stops and the hold is
        let go without a posture change -- the run's own warm-up stands the
        robot. Control held by SOMEONE ELSE is never taken implicitly: the
        executor still refuses that REJECTED_CONTROL_HELD (section 6.6)."""
        if not starter or starter.startswith((MISSION_OWNER_PREFIX, NAV_OWNER_PREFIX)):
            return False
        if self._safety.control_owner != starter:
            return False
        logger.info("START_MISSION from %s, who holds control: handing it to the run", starter)
        await self.stop_all_motion("mission start by the operator in control", nav_reason="release_control")
        self._safety.release_control()
        return True

    def hand_control_back(self, run_id: str) -> None:
        """A run that took its starter's control has ended and let go of its
        own hold: control goes back to that operator, so they can drive at
        once (operator, 2026-12-13). Only if nobody has claimed it since; the
        robot's posture is left as the run left it."""
        starter = self._control_back_to.pop(run_id, None)
        if starter is None or self._safety.control_owner is not None:
            return
        logger.info("mission run %s ended: control back to %s, who started it holding it", run_id, starter)
        self._safety.acquire_control(starter)

    def _mission_part_params(self, params: dict, steps=(), run_id: str = ""):
        """START_MISSION's battery-return keys (runs.StartMissionPartParams,
        0.0.46), or None when they ask for nothing new -- a backend from
        before them, or a first part without battery return -- so the
        executor is called exactly as before. Invalid ones refuse the run."""
        if _StartMissionPartParams is None:
            return None
        try:
            part = _StartMissionPartParams.model_validate(params)
        except ValidationError as exc:
            first = exc.errors()[0]
            where = ".".join(str(p) for p in first["loc"]) or "params"
            raise SdkExecutionError(
                f"REJECTED_INVALID_PROGRAM: the run's part is not valid ({where}: {first['msg']})"
            ) from None
        if part.battery_return_on:
            off = self._battery_return_off_reason(part, steps)
            if off is not None:
                # Never a refusal: the run goes as it would without battery
                # return, which is what the backend asked for otherwise.
                logger.warning("run %s: battery return is off for this run: %s", run_id, off)
                part = part.model_copy(update={"battery": None})
        if part.part <= 1 and part.seq_start <= 0 and part.resume_from is None and not part.battery_return_on:
            return None
        if part.battery_return_on:
            # Home is walked to on this robot's map: the same frame and version
            # checks as Return home, before anything moves.
            self._check_map(part.home.map_id, part.home.map_hash, "home")
        return part

    def _battery_return_off_reason(self, part, steps) -> Optional[str]:
        """Why battery return cannot apply to this run (stage 1a), or None:
        no battery gating on this bridge, a route with stairs, or legs on a
        floor or map other than the battery home's (multi-floor, 0.0.45)."""
        if getattr(self._safety, "min_battery_pct", 0.0) <= 0:
            return "SAFETY_MIN_BATTERY_PCT is 0 on this bridge"
        if any(getattr(step, "kind", None) == "stairs" for step in steps):
            return "the route has stairs (stage 1a covers one floor)"
        home = part.home
        for step in steps:
            goal = getattr(step, "goal", None) if getattr(step, "kind", None) == "navigate" else None
            if goal is not None and (goal.map_id != home.map_id or str(goal.floor_id) != str(home.floor_id)):
                return (f"the route walks on floor {goal.floor_id} of {goal.map_id}; the battery home is on "
                        f"floor {home.floor_id} of {home.map_id}")
        return None

    # -- tap-to-walk (Task 8) ----------------------------------------------

    def _require_nav(self):
        if self._nav is not None:
            return self._nav
        if self._nav_unavailable_reason:
            raise SdkExecutionError(f"REJECTED_NAV_UNAVAILABLE: {self._nav_unavailable_reason}")
        raise SdkExecutionError(
            "REJECTED_NAV_DISABLED: tap-to-walk is off on this bridge (NAV_ENABLED is not true)")

    def _check_map(self, map_id: str, map_hash: Optional[str] = None, what: str = "the point",
                   floor_id: Optional[str] = None, any_floor: bool = False) -> None:
        """The plan's map check: a coordinate means something only in the frame
        it was picked in, and the console can hold a stale map after a
        re-survey. Then the version check (0.0.20): `map_hash` is the content
        hash the console planned against, refused when this device's map files
        hash differently (map_integrity)."""
        if self._nav_map_id is None:
            raise SdkExecutionError(
                "REJECTED_NAV_NO_MAP: this bridge has no NAV_MAP_ID, so it cannot tell which "
                "map it is localised on -- refusing rather than use an unknown frame")
        if map_id != self._nav_map_id:
            raise SdkExecutionError(
                f"REJECTED_NAV_MAP_MISMATCH: the point is on map {map_id!r} but this robot is "
                f"localised on {self._nav_map_id!r} -- reload the map in the console")
        # FLOORS (0.0.45): a point on another floor of this map than the one
        # the robot runs. A goal there would be walked in the wrong frame, so
        # it is refused; START_MISSION (`any_floor`) checks a later leg of a
        # climbing route against this device's copy of THAT floor instead.
        floor = floor_index_of(floor_id)
        active = getattr(self._nav_map_hash, "floor_index", None)
        device = self._nav_map_hash
        if floor is not None and active is not None and floor != active:
            if not any_floor:
                raise SdkExecutionError(
                    f"REJECTED_NAV_WRONG_FLOOR: {what} is on floor {floor} of map {map_id!r}, but this robot is "
                    f"on floor {active} -- change floor first (a Stairs step, or SET_FLOOR)")
            held = {}
            if self.floor_hashes is not None:
                try:
                    held = dict(self.floor_hashes() or {})
                except Exception:  # noqa: BLE001 -- unknown is not held
                    logger.exception("reading the floors this device holds failed")
            if str(floor) not in held:
                raise SdkExecutionError(
                    f"REJECTED_FLOOR_NOT_HELD: {what} is on floor {floor} of map {map_id!r}, which this robot "
                    "does not hold -- use \"Use this map\" to send it every floor")
            from map_integrity import DeviceMapHash

            device = DeviceMapHash(held[str(floor)], floor_index=floor)
        refusal = map_hash_refusal(device, map_hash, map_id, what)
        if refusal is not None:
            raise SdkExecutionError(refusal)

    async def _nav_goto(
        self, params: dict, goal_id: str, dispatch_epoch: Optional[int] = None,
        initiated_by: Optional[str] = None, purpose: str = "goto", robot_type: Optional[str] = None,
    ) -> None:
        """NAV_GOTO: walk to a map point. New work (battery tier 3, checked by
        the gate); refused if the supervisor would refuse it, so the remote,
        another operator holding control, localisation and /joy all count. Returns
        once Nav2 accepts the goal; the walk's outcome is StateUpdate.nav_goal.

        RETURN (`purpose="return"`, 0.0.33): the same walk to the pose its
        ReturnParams carry -- the floor's home, which the backend checked
        against the stored one -- with every check here, and refused
        REJECTED_RUN_ACTIVE while a mission run exists.

        Walk takes over (2026-12-09, both NAV_GOTO and RETURN): sent by the
        person who holds control, with no mission run (running or paused),
        the walk takes their hold instead of being refused
        "operator_has_control" (_walk_takes_over_from; nav_goals WALK TAKES
        OVER). Their held drive is cut first -- no state change, unlike
        Release, beyond the stand-up below for a robot they sat down -- and every check below and in nav.start runs
        while they still hold the robot, so a refused walk leaves it theirs
        (with the drive cut). An operator who drives again before the walk
        starts keeps control and the walk is refused.

        Walk stands up (2026-12-10, both NAV_GOTO and RETURN): a robot lying
        or sitting (`ready`, `stand_down`) is stood up first, with the walk's
        own warm-up chain, instead of being refused "joy_unusable: robot in
        ready" -- see _stand_up_for_walk for the order and what ends it."""
        nav = self._require_nav()
        if purpose in ("return", "battery_return"):
            if _ReturnParams is None:
                raise SdkExecutionError(
                    "REJECTED_INVALID_PARAMS: this device's shared/ predates RETURN -- update it to "
                    "0.0.33 with update_edge.sh")
            home = _validated(_ReturnParams, params, ("x_m", "y_m", "yaw_rad"))
            goal = NavGotoParams(x_m=home.x_m, y_m=home.y_m, yaw_rad=home.yaw_rad, map_id=home.map_id,
                                 floor_id=home.floor_id, map_hash=home.map_hash)
        else:
            goal = _validated(NavGotoParams, params, ("x_m", "y_m", "yaw_rad"))
        # getattr: a device whose shared/ predates 0.0.20 has no such field.
        self._check_map(goal.map_id, getattr(goal, "map_hash", None), "the goal", getattr(goal, "floor_id", None))
        zone_rejection = goal_zone_rejection(self._nav_zone_gate, goal.x_m, goal.y_m)
        if zone_rejection is not None:
            raise SdkExecutionError(zone_rejection)
        # A route leg's drawn path (0.0.42): every point meets the goal's own
        # zone check, so a line through a no-go zone or onto stairs is refused
        # here rather than walked. getattr: a shared/ older than 0.0.42 has no
        # such field, and the leg then plans freely as before.
        path = getattr(goal, "path", None) or None
        for x, y in path or ():
            zone_rejection = goal_zone_rejection(self._nav_zone_gate, x, y)
            if zone_rejection is not None:
                raise SdkExecutionError(f"{zone_rejection} (a point of the drawn path)")
        handover = self._walk_takes_over_from(initiated_by)
        if handover is not None:
            # The operator's held drive ends before the walk can drive, and
            # before the localisation check, which wants a robot standing
            # still. Only the drive: the robot stays in its gait.
            await self._stop_drive()
        # A route leg (0.0.16) runs under its mission's hold.
        mission = initiated_by if initiated_by and initiated_by.startswith(MISSION_OWNER_PREFIX) else None
        # After every refusal that needs no robot (params, map, zones, and --
        # at the gate -- the E-Stop latch, passive, owner, the battery's
        # new-work tier), and before the localisation check, which wants the
        # robot standing in its walking pose (WALK STANDS UP).
        cancels = self._nav_cancels
        # The gait the walk goes in (0.0.50): the goal's, a mission's own run
        # gait for a goal that names none, else the robot's when Nav2 drives
        # it, else the robot type's default (nav_goal_gait).
        gait = await self._walk_gait(goal, robot_type, initiated_by)
        stood_up = await self._stand_up_for_walk(
            nav, robot_type, mission or handover, dispatch_epoch, cancels, gait)
        if self._nav_locate_check:
            # Before may_start below, never after it: the check awaits the
            # relay child for up to seconds, and a stop (E-Stop, release, a
            # take-over) landing meanwhile moves the motion epoch or the
            # take-over count, which may_start then refuses on. Nothing it
            # does between here and the hand-over can be skipped by a stop.
            await self._localisation_gate(nav, handover)
        # Into the walk's gait, standing, before anything drives (0.0.50).
        await self._switch_for_walk(nav, gait, robot_type, dispatch_epoch, cancels)
        if self._nav_speed_ratio is not None:
            # The walk's own speed %, not whatever manual driving last set: on
            # 2026-11-11 the robot sat at 10 % from the console's slider, a
            # rotate-to-heading at 0.1 rad/s barely turned it, and every goal
            # ended "Failed to make progress". Before may_start, like the
            # check: a stop landing during this RPC still refuses the goal.
            await self._adapter.set_speed_ratio(self._nav_speed_ratio)

        def may_start() -> Optional[str]:
            if self._takeovers:
                return "REJECTED_NOT_CONTROL_OWNER: an operator is taking control"
            # A stop (E-Stop, release) that landed since the gate approved this.
            if dispatch_epoch is not None and dispatch_epoch != self._adapter.motion_epoch:
                return "REJECTED_NAV_CANCELLED: a stop request landed before the goal was sent"
            # A site move that started during the awaits above (fix round 3):
            # nav.active is still false then, so SET_SITE did not refuse.
            if self._site_moving:
                return SITE_MOVING_REFUSAL
            # A NAV_CANCEL sent while this walk stood the robot up, when it
            # had no goal yet to cancel: the robot stays standing.
            if stood_up and self._nav_cancels != cancels:
                return "REJECTED_NAV_CANCELLED: the walk was cancelled while the robot stood up"
            # A run started across the awaits above (its warm-up holds no
            # control yet, so nothing else here would see it).
            if purpose == "return" and self._mission_run_exists():
                return RETURN_RUN_ACTIVE_REFUSAL
            if handover is not None:
                # Across the awaits above: a run started (the person's hold
                # must not be passed on while one exists), or the person
                # drove again after their drive was cut.
                if self._mission_run_exists():
                    return "REJECTED_NAV_REFUSED: operator_has_control (a mission run exists)"
                if self._driving():
                    return ("REJECTED_NAV_CANCELLED: the robot was driven after the goal was sent "
                            "-- tap the goal again to hand control to the walk")
            return None

        # A route leg's top speed is
        # the goal's own max_speed_mps (0.0.18), validated above with the rest
        # of the params, for a leg (the step's maxSpeedMps) and a tapped goal
        # (the operator's Speed tier) alike; before 0.0.18 only a leg's was
        # used, raw. None walks at the stack's cruise. The relay child has
        # already clamped Nav2's linear speed to NAV_MAX_SPEED_MPS before the
        # supervisor applies this cap, so the smaller of the two always wins.
        # A drawn path is a route leg's only (the backend sets it from the
        # mission's segment); a tapped goal never carries one.
        await nav.start(goal_id, goal, may_start, owner=mission, speed_cap=goal.max_speed_mps,
                        initiated_by=initiated_by, purpose=purpose, gait=gait,
                        **({"path": path} if path else {}),
                        **({"takes_over_from": handover} if handover is not None else {}))

    async def _walk_gait(self, goal: NavGotoParams, robot_type: Optional[str],
                         initiated_by: Optional[str]) -> str:
        """nav_goal_gait for this goal, a mission's own run gait first for a
        mission goal that names none. The robot's state is read once; an
        unreadable one counts as no nav gait (the robot type's default)."""
        if getattr(goal, "gait", None) is None:
            run_gait = self._mission_walk_gait(initiated_by)
            if run_gait:
                return run_gait
            if initiated_by and initiated_by.startswith(MISSION_OWNER_PREFIX):
                # A mission's walk with no gait anywhere (an older backend's
                # leg, a walk home before any leg): the type's default, never
                # whatever gait someone left the robot in.
                return capabilities_for(robot_type).default_gait
        try:
            sdk_state = await self._adapter.get_sdk_state()
        except Exception:  # noqa: BLE001 -- unknown: the default gait
            sdk_state = None
        return nav_goal_gait(goal, sdk_state, robot_type)

    async def _switch_for_walk(
        self, nav, gait: str, robot_type: Optional[str], dispatch_epoch: Optional[int], cancels: int,
    ) -> None:
        """Put the robot into the walk's `gait` standing, before the goal is
        handed over (mission gait control, 0.0.50; spec section 7.2). Only from
        another of its type's nav gaits (a quad's walk / flying_trot / rl) or a
        wheel robot's drift: from the stand the drive's first stick switches,
        as it always has (JoyDriver), and every other state is left to the
        walk's own checks, which refuse it.

        Never on a flight of stairs -- Dobot has not said a gait change is safe
        there -- so a walk that would switch on one is refused, the robot left
        in its gait. A switch the robot does not make within
        WALK_SWITCH_TIMEOUT_S fails the walk (REJECTED_GAIT_SWITCH) and never
        walks it in another gait. Ended like the stand-up by an E-Stop, a stop
        that moved the motion epoch, a take-over or a NAV_CANCEL."""
        try:
            sdk_state = await self._adapter.get_sdk_state()
        except Exception:  # noqa: BLE001 -- unknown: the walk's own checks decide
            return
        if sdk_state == gait:
            return
        caps = capabilities_for(robot_type)
        switch_from = set(caps.nav_gaits) | ({"drift"} if robot_type == "wheel" else set())
        if sdk_state not in switch_from:
            return
        flight_lock = getattr(getattr(nav, "supervisor", None), "flight_lock", None)
        if self.stairs_on_flight() or flight_lock is not None:
            raise SdkExecutionError(
                f"REJECTED_GAIT_SWITCH: the robot is on a flight of stairs in {sdk_state}; a gait is never "
                f"changed there, so the walk in {gait} was not started")
        if self._safety.estop_active:
            raise SdkExecutionError(f"REJECTED_ESTOP: E-Stop was pressed before the switch into {gait}")
        if dispatch_epoch is not None and dispatch_epoch != self._adapter.motion_epoch:
            raise SdkExecutionError(
                f"REJECTED_NAV_CANCELLED: a stop request landed before the switch into {gait}")
        if self._takeovers:
            raise SdkExecutionError(
                f"REJECTED_NOT_CONTROL_OWNER: an operator is taking control; {gait} not sent")
        if self._nav_cancels != cancels:
            raise SdkExecutionError(f"REJECTED_NAV_CANCELLED: the walk was cancelled; {gait} not sent")
        logger.info("walk in %s: switching %s -> %s standing before the goal", gait, sdk_state, gait)
        try:
            switched = await self._adapter.try_set_state(gait, WALK_SWITCH_TIMEOUT_S)
        except SdkExecutionError as exc:
            raise SdkExecutionError(
                f"REJECTED_GAIT_SWITCH: the robot refused {sdk_state} -> {gait} ({exc}); the walk was "
                "not started") from exc
        if not switched:
            raise SdkExecutionError(
                f"REJECTED_GAIT_SWITCH: the robot did not switch {sdk_state} -> {gait} within "
                f"{WALK_SWITCH_TIMEOUT_S:g}s; the walk was not started")

    async def _stand_up_for_walk(
        self, nav, robot_type: Optional[str], owner: Optional[str], dispatch_epoch: Optional[int],
        cancels: int, gait: Optional[str] = None,
    ) -> bool:
        """WALK STANDS UP (operator, 2026-12-10: "if we ask the robot to go
        somewhere whilst it's lying down it asks to stand it first"). A quad
        robot lying or sitting -- its safe-stop or sit state, `ready` or
        `stand_down` -- is stood up for a NAV_GOTO or RETURN with the same
        chain TAKE_CONTROL uses from there (warm_up_chain: balance_stand, then
        walk). Returns True when it sent the chain, False when nothing was
        needed or it is not this method's to do.

        Only those two states. `passive` never gets here: the gate refuses
        NAV_GOTO and RETURN there (REJECTED_ROBOT_IN_PASSIVE) and under the
        E-Stop latch, and leaving `passive` is Release E-Stop's alone.
        Standing (balance_stand) needs nothing -- the walk's own start
        switches it into walk -- and every other state (a gesture, a trot,
        an unknown or unreadable one, any wheel robot) is left to the walk's
        own checks, which refuse it as before.

        The order is the point. Everything that would refuse the walk without
        the robot's help has refused it before the robot is moved: the gate
        (E-Stop, passive, owner, battery -- a walk is new work, so below
        SAFETY_MIN_BATTERY_PCT it is refused lying down, never stood up and
        then refused), the params, map and zones above, a run laying the robot
        down for its battery, and NavGoalController.stand_up_refusal (the
        relay child, control, fallen, a stale state, /joy and the remote). Then
        the chain, and after it the localisation check, which wants a standing
        robot. A stand-up that fails fails the walk with its reason, the robot
        left as that step left it.

        Ended between steps, like TAKE_CONTROL's warm-up, by an E-Stop; also by
        a stop that moved the motion epoch (release of control), a take-over,
        or a NAV_CANCEL -- this walk has no goal yet for it to cancel. A step
        already sent still lands (set_state is untracked); the robot is left
        standing, and may_start refuses the walk afterwards for the same
        reasons. It runs inside the walk's own command budget (cmd_timeout_s,
        30 s by default), as TAKE_CONTROL's chain does."""
        if robot_type != "quad":
            return False
        try:
            sdk_state = await self._adapter.get_sdk_state()
        except Exception:
            return False
        caps = capabilities_for(robot_type)
        if sdk_state not in (caps.safe_stop_state, caps.sit_state):
            return False
        if self._mission_lying_down():
            # A run is laying the robot down for its battery: as TAKE_CONTROL.
            raise SdkExecutionError("REJECTED_ROBOT_LYING_DOWN: the robot is lying down for its battery")
        if self._site_moving:
            raise SdkExecutionError(SITE_MOVING_REFUSAL)
        refusal = nav.stand_up_refusal(owner, gait)
        if refusal is not None:
            raise SdkExecutionError(refusal)
        for target in self.warm_up_chain(robot_type, sdk_state):
            if self._safety.estop_active:
                raise SdkExecutionError(
                    f"REJECTED_ESTOP: E-Stop was pressed during the stand-up; `{target}` not sent")
            if dispatch_epoch is not None and dispatch_epoch != self._adapter.motion_epoch:
                raise SdkExecutionError(
                    f"REJECTED_NAV_CANCELLED: a stop request landed during the stand-up; `{target}` not sent")
            if self._takeovers:
                raise SdkExecutionError(
                    f"REJECTED_NOT_CONTROL_OWNER: an operator is taking control; `{target}` not sent")
            if self._nav_cancels != cancels:
                raise SdkExecutionError(
                    f"REJECTED_NAV_CANCELLED: the walk was cancelled during the stand-up; `{target}` not sent")
            await self._adapter.set_state(target, settle_on_report=True)
        return True

    def _walk_takes_over_from(self, initiated_by: Optional[str]) -> Optional[str]:
        """The person a tap walk (NAV_GOTO, RETURN) takes control from, or
        None: only its sender, only while they hold control, only a person
        (not a `nav:` or `mission:` hold), and never while a mission run
        exists, running or paused -- a run paused by their take-over is
        resumed or stopped, not walked away from. nav.start checks the hold
        again at its synchronous checks."""
        holder = self._safety.control_owner
        if (holder is None or holder != initiated_by
                or holder.startswith((NAV_OWNER_PREFIX, MISSION_OWNER_PREFIX))):
            return None
        if self._mission_run_exists():
            return None
        return holder

    def _driving(self) -> bool:
        """A manual drive is held (DriveChannel.channel, or a bare
        VelocityDriver's `active`)."""
        driver = self._velocity_driver
        if driver is None:
            return False
        if hasattr(driver, "channel"):
            return driver.channel is not None
        return bool(getattr(driver, "active", False))

    async def resend_nav_goal(
        self, goal_id: str, goal: NavGotoParams, initiated_by: Optional[str], *, robot_id: str = "",
    ) -> Optional[str]:
        """NavGoalController.on_resume: send a tap goal stopped by the walk
        check once more, after the lidar confirmed or corrected the position
        (nav_goals RE-CHECKING THE POSITION). The same goal -- same id, point,
        map id and hash, speed -- as the same sender, through handle_command
        like any NAV_GOTO, so the safety gate, the map and hash check, the
        zones, the pre-walk check and start()'s own checks all apply again.
        Nothing reaches the ack topic: the console acked this goal once, and
        reads the walk off StateUpdate.nav_goal. Returns None once the goal
        walks again, else why not."""
        command = Command(
            command_id=goal_id, robot_id=robot_id, type="NAV_GOTO", label="NAV_GOTO (resumed)",
            params=goal.model_dump(mode="json"), initiated_by=initiated_by or "unknown",
        )
        result = await self.handle_command(command, on_ack=_no_ack)
        if result.current_stage == "execution_completed":
            return None
        return result.failure_reason or result.current_stage

    async def _localisation_gate(self, nav, handover: Optional[str] = None) -> None:
        """NAV_GOTO's pre-walk check (NAV_LOCATE_CHECK): the lidar scan must
        match the map where AMCL believes the robot is, or the walk is refused.

        A safety gate, not a nicety. No-go zones and the site boundary are
        enforced in the map frame, against AMCL's pose; a walk that starts
        from a wrong pose walks through them, and AMCL does not know when it
        is wrong -- on 2026-11-11 it sat 1.8 m and 75 deg off and reported
        itself localised. Foot odometry also creeps ~4 cm/min while the robot
        lies still, and the tight AMCL noise in nav2_quad.yaml (alpha1-4)
        recovers from that slowly. So the relay matches the newest scan
        against the map: "ok" walks, "reseeded" (a clear match elsewhere,
        already published to AMCL) walks from the corrected pose, and "lost"
        -- or a check that could not run -- is refused.

        Skipped, leaving nav.start to decide as before, when a goal is
        already walking (a replacement goal; AMCL's pose must never be moved
        under a walk, and that walk was checked when it started), when the
        relay child is down (start() refuses REJECTED_NAV_UNAVAILABLE with
        its reason), when the E-Stop is latched, or when someone other than
        nav holds or is taking control -- the robot may be moving under them
        (a reseed computed then would be from a scan and a pose taken at
        different moments), and start() refuses those anyway.

        A goal stopped by the walk check and waiting for its position reads
        active but is standing still: its resend is checked like a new goal.
        So is a goal held stuck (0.0.27): a route or a retry walks from where
        it stands, and is checked first. So is a walk taking over from the
        person holding control (`handover`): their drive has been cut, and
        the walk will start from this position.
        """
        if nav.active and not nav.rechecking and not nav.stuck:
            logger.info("localisation check skipped: a nav goal is walking, and this one replaces it")
            return
        owner = self._safety.control_owner
        # A mission holding control is checked like nobody holding it: a route
        # leg (0.0.16) is sent as a NAV_GOTO under its run's hold, between
        # legs the robot stands at its waypoint (programs cannot drive), and an
        # unattended leg is the walk this check matters for most.
        if (nav.link_unavailable_reason() is not None or self._safety.estop_active or self._takeovers
                or (owner is not None and owner != handover
                    and not owner.startswith((NAV_OWNER_PREFIX, MISSION_OWNER_PREFIX)))):
            return
        try:
            check = await nav.check_localisation()
        except NavLinkError as exc:
            raise SdkExecutionError(
                f"REJECTED_NOT_LOCALISED: the robot's position could not be checked against "
                f"the lidar ({exc}) -- refusing to walk from a position nobody has confirmed"
            ) from None
        if check.outcome == "ok":
            return
        if check.outcome == "reseeded":
            moved_m = turned_deg = float("nan")
            if check.pose is not None and check.previous is not None:
                moved_m = math.hypot(check.pose[0] - check.previous[0], check.pose[1] - check.previous[1])
                turned_deg = _wrap_deg(math.degrees(check.pose[2] - check.previous[2]))
            logger.info(
                "localisation check: the lidar placed the robot %.2f m and %.1f deg from where "
                "AMCL had it (fit %s); walking from the corrected pose%s", moved_m, turned_deg,
                "?" if check.fit is None else f"{check.fit:.2f}",
                "" if check.settled else " (TF had not shown it yet when the relay answered)")
            return
        if check.outcome == "lost":
            raise SdkExecutionError(
                "REJECTED_NOT_LOCALISED: the lidar scan does not match the map where the robot "
                "believes it is -- set its position again before walking")
        raise SdkExecutionError(
            f"REJECTED_NOT_LOCALISED: the robot's position could not be checked against the "
            f"lidar ({check.reason or check.outcome}) -- refusing to walk from a position "
            f"nobody has confirmed")

    # -- a stuck walk (0.0.27, nav_goals WHEN A WALK GETS STUCK) ---------------

    async def _nav_resolve(self, params: dict, dispatch_epoch: Optional[int] = None) -> None:
        """NAV_RESOLVE: answer a stuck walk. "cancel" ends it (the gate
        approves that like NAV_CANCEL). "route" and "retry" walk, so they meet
        what NAV_GOTO meets: the gate (owner, E-Stop, battery as new work,
        passive, survey, map sync), the map check, the zones (the option's
        end; every offered option was checked along its length when it was
        offered), the pre-walk localisation check, the walk's speed %, and the
        controller's own checks -- the supervisor's may_drive among them --
        with nothing awaited between those and the hand-over. A refusal leaves
        the walk stuck, so the operator can choose again."""
        nav = self._require_nav()
        model = getattr(_commands_schema, "NavResolveParams", None)
        if model is None:
            raise SdkExecutionError("REJECTED_NAV_RESOLVE_UNAVAILABLE: this robot's shared/ is older than 0.0.27")
        answer = _validated(model, params, ())
        option_id = answer.option_id if answer.choice == "route" else None
        refused = nav.stuck_option(answer.goal_id, option_id)
        if refused is not None:
            raise SdkExecutionError(refused)
        if answer.choice == "cancel":
            await nav.resolve(answer.goal_id, "cancel")
            return
        status = nav.status
        self._check_map(status.map_id, None, "the walk")
        if option_id is not None:
            option = status.stuck.option(option_id)
            zone_rejection = goal_zone_rejection(self._nav_zone_gate, option.end[0], option.end[1])
            if zone_rejection is not None:
                raise SdkExecutionError(zone_rejection)
        if self._nav_locate_check:
            await self._localisation_gate(nav)
        if self._nav_speed_ratio is not None:
            await self._adapter.set_speed_ratio(self._nav_speed_ratio)

        def may_start() -> Optional[str]:
            if self._takeovers:
                return "REJECTED_NOT_CONTROL_OWNER: an operator is taking control"
            if dispatch_epoch is not None and dispatch_epoch != self._adapter.motion_epoch:
                return "REJECTED_NAV_CANCELLED: a stop request landed before the walk was sent"
            return None

        await nav.resolve(answer.goal_id, answer.choice, option_id, may_start)

    async def auto_resolve_nav(
        self, goal_id: str, option_id: str, initiated_by: Optional[str], *, robot_id: str = "",
    ) -> Optional[str]:
        """NavGoalController.on_auto_resolve: the "auto" policy's choice, sent
        as a NAV_RESOLVE from whoever started the walk (a leg: its mission),
        through handle_command, so every gate applies. Nothing reaches the ack
        topic: the walk is on StateUpdate.nav_goal. Returns None once it walks,
        else why not."""
        command = Command(
            command_id=f"{goal_id}-auto-{option_id}", robot_id=robot_id, type="NAV_RESOLVE",
            label="NAV_RESOLVE (auto)", params={"goal_id": goal_id, "choice": "route", "option_id": option_id},
            initiated_by=initiated_by or "unknown",
        )
        result = await self.handle_command(command, on_ack=_no_ack)
        if result.current_stage == "execution_completed":
            return None
        return result.failure_reason or result.current_stage

    def _set_nav_stuck_policy(self, params: dict) -> dict:
        """SET_NAV_STUCK_POLICY: stored on the bridge, reported on /state."""
        if self._nav_stuck_policy is None:
            raise SdkExecutionError(
                "REJECTED_NAV_DISABLED: tap-to-walk is off on this bridge (NAV_ENABLED is not true)")
        model = getattr(_commands_schema, "SetNavStuckPolicyParams", None)
        if model is None:
            raise SdkExecutionError("REJECTED_NAV_RESOLVE_UNAVAILABLE: this robot's shared/ is older than 0.0.27")
        policy = _validated(model, params, ()).policy
        self._nav_stuck_policy.set_policy(policy)
        return {"policy": policy}

    async def _nav_cancel(self) -> None:
        """NAV_CANCEL: never needs ownership -- stopping is never harder than
        moving (the gate approves it unconditionally)."""
        nav = self._require_nav()
        # Also ends a walk still standing the robot up (_stand_up_for_walk).
        self._nav_cancels += 1
        await nav.cancel()

    async def _reset_position(self, params: dict) -> Optional[dict]:
        """RESET_POSITION: the operator says where the robot stands on the map.

        With nav: AMCL is seeded (NavLink.set_initial_pose) after the map
        check, and refused while a goal walks. The relay matches the lidar
        scan from the operator's pose and seeds the match when it is clear;
        the returned ack result (placement_result) says which. Without nav: dead reckoning's
        map<-odom transform is set so the current odom pose reads as the given
        point (DeadReckoningPositionProvider.place) -- checked against
        NAV_MAP_ID only when one is configured, since dead reckoning has no
        map of its own. Ownership is the gate's: an operator holding control
        may place the robot, and anyone may while nobody holds it."""
        place = _validated(ResetPositionParams, params, ("x_m", "y_m", "heading_deg"))
        place_hash = getattr(place, "map_hash", None)  # None on shared/ before 0.0.20
        if self._nav is not None:
            self._check_map(place.map_id, place_hash, "the position")
            epoch = self._nav_map_epoch
            started = time.monotonic()
            placed = await self._nav.set_initial_pose(place.x_m, place.y_m, place.heading_deg)
            placed = await self._place_with_cloud(place, placed, started)
            result = placement_result(place.x_m, place.y_m, place.heading_deg, placed)
            # Localised (0.0.29) only when the lidar vouched for it, on the map
            # this robot still runs: a switch meanwhile restarted AMCL.
            if epoch == self._nav_map_epoch:
                self._tell_nav_localised(result["locate"]["outcome"] in LOCALISED_OUTCOMES)
            return result
        if self._nav_unavailable_reason:
            raise SdkExecutionError(f"REJECTED_NAV_UNAVAILABLE: {self._nav_unavailable_reason}")
        if self._nav_map_id is not None:
            self._check_map(place.map_id, place_hash, "the position")
        placer = getattr(self._position_provider, "place", None)
        if placer is None:
            raise SdkExecutionError(
                "REJECTED_POSITION_UNAVAILABLE: this bridge has no position estimate that can be placed")
        if not placer(place.x_m, place.y_m, place.heading_deg):
            raise SdkExecutionError(
                "REJECTED_NO_ODOMETRY: no odometry has arrived from the robot yet, so there is "
                "no pose to place -- try again once telemetry is flowing")

    async def _place_with_cloud(self, place, placed: Optional[PlacedPose], started: float) -> Optional[PlacedPose]:
        """Set position the 2-D match could not confirm (published, not
        matched): the 3-D finder searches within cloud_find.PLACE_RADIUS_M of
        the operator's pose, in what is left of PLACE_FIND_BUDGET_S. Its
        accepted answer -- already published to AMCL by the relay -- becomes
        the placement, so the ack says confirmed or corrected; otherwise the
        2-D answer is reported exactly as before. A confirmed or corrected 2-D
        match is never searched again."""
        finder = self.cloud_finder
        if finder is None or placed is None or placed.matched or not placed.published:
            return placed
        wait_s = PLACE_FIND_BUDGET_S - (time.monotonic() - started)
        if wait_s < PLACE_FIND_MIN_S:
            logger.info("Set position: no time left to check it on the 3-D map (%.1f s)", wait_s)
            return placed
        found = await finder.place_near(place.x_m, place.y_m, math.radians(place.heading_deg),
                                        wait_s=wait_s)
        if found is None or not found.placed:
            return placed
        x, y, yaw = found.pose
        return PlacedPose(matched=True, reason=None, x_m=x, y_m=y, yaw_rad=yaw, fit=found.fit)

    async def stop_all_motion(self, reason: str, nav_reason: Optional[str] = None) -> None:
        """Cut every motion in flight: discrete ones (via the adapter), the
        held DRIVE sequence (via velocity_driver) and a nav goal (its drive
        stopped and its Nav2 goal cancelled, as `canceled` / `nav_reason`).
        Used by ESTOP and RELEASE_CONTROL, and by the mission executor
        (BridgeExecutorHost) to pause, stop or time out a run.

        Only those. A new motion arriving while another runs is NOT
        preempted -- each command is its own coroutine and nothing serialises
        them, as before this change; altering that is a separate decision.

        Never raises out of the adapter cancel: a failure there is logged and
        the stop carries on, because ESTOP's own transition to `emergency` must
        happen regardless. (It is a flag flip plus a non-blocking call.cancel(),
        so it should not fail; this is the belt to that brace.)
        """
        # A staircase first: on a flight the robot finishes to level ground (or
        # safe-stops there) before anything is cut; on level ground its stream
        # is cut with the rest (spec 2026-12-10 section 7).
        if self._stairs is not None and self._stairs.engaged:
            await self._stairs_settle(stairs_trigger_for(reason))
        # The nav goal's bookkeeping first, before any await: the supervisor
        # is disarmed here, so no /cmd_vel sample can follow the stop.
        nav_tail = self._nav.halt("canceled", nav_reason or reason) if self._nav is not None else None
        try:
            try:
                await self._adapter.cancel_motions(reason)
            except Exception:
                logger.exception("cancelling in-flight motions for %s failed; continuing", reason)
            await self._stop_drive()
        finally:
            if nav_tail is not None:
                await nav_tail

    async def _cut_stairs(self) -> None:
        """Cut a stairs stream now -- only ever on level ground (cut() itself
        leaves a flight to the controller)."""
        if self._stairs is not None:
            await self._stairs.cut()

    async def _estop_nav2_cancel(self, command_id: str) -> None:
        """E-Stop's Nav2 goal cancel: always, goal or no goal (final review
        M2), as NAV_CANCEL does -- the child can hold a Nav2 goal this side has
        already let go of. Never raises."""
        try:
            await self._nav.cancel_nav2_goal()
        except Exception:  # noqa: BLE001 -- cancel_nav2_goal never raises; belt and braces
            logger.exception("E-Stop's Nav2 goal cancel failed")
        estop_marks.mark(logger, estop_marks.NAV2_CANCEL_DONE, command_id)

    async def _stop_drive(self) -> None:
        """Cut any held DRIVE sequence immediately, with no braking ramp.

        Tolerant of there being no driver configured, so a bridge that never
        wired one still takes the E-Stop and release-control paths unchanged.
        """
        if self._velocity_driver is not None:
            await self._velocity_driver.stop()

    @staticmethod
    def _recovery_state(caps, robot_type: Optional[str]) -> str:
        """Where the robot goes when the operator hands control back, or clears
        an E-Stop.

        Quad returns to `balance_stand` and remains standing. Wheel mode has no
        upright-idle state -- `wheel_loco` is simultaneously its upright state
        and its drive state -- so returning there would leave the robot still
        under manual control. It instead lowers safely via `ready`.
        """
        return caps.safe_stop_state if robot_type == "wheel" else caps.stand_state

    def _advance(self, command: Command, stage: str, ack: AckHandler) -> None:
        command.current_stage = stage
        command.stages.append(CommandStageEvent(stage=stage, at=utc_now().isoformat()))
        ack(command)
