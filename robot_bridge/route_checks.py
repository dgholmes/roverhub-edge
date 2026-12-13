"""What START_MISSION checks about a program's walking before anything moves
(route missions on the nav path, 0.0.16).

Kept out of command_sender so its START_MISSION handler stays one call. Pure
apart from reading the nav controller's and supervisor's current answers; it
never touches the adapter.

Two rules:

  * On a bridge that runs nav, a program may not walk blind: LINE_WALK, CIRCLE
    and a VELOCITY_SEQUENCE that moves sideways or forwards are refused
    (REJECTED_BLIND_MOTION). The lidar cannot see a drop, so the zone gate is
    the only protection there is, and a blind walk skips it. ROTATE and a
    sequence that only turns stay allowed: they do not leave the spot. An
    operator's own LINE_WALK is not a program, and stays allowed.
  * A program with route legs (NavStep) needs nav running and ready, every
    goal on this bridge's map and clear of its zones, and a robot nav could
    drive now -- so a robot that has lost its position, fallen or gone quiet is
    refused up front rather than at its first leg. The supervisor's control
    and /joy answers are left out: nobody holds control yet (the executor
    refuses a held robot itself), and the start's warm-up is what brings the
    robot into walk.

And for a program with Stairs steps (0.0.21): every step's zone must be one of
this bridge's own stairs zones (REJECTED_STAIRS_ZONE_UNKNOWN), and this bridge
must be able to walk a flight at all (REJECTED_STAIRS_NOT_SUPPORTED -- today
never, the SDK has no stair motion; stairs_step.py). Refused before anything
moves rather than at the step, after the run has walked somewhere. The legs,
the battery and the entry landing are the step's own checks: they can change
during the run.
"""
from __future__ import annotations

from typing import Callable, List, Optional

import stairs_step
from floors import floor_index_of

from nav_zones import goal_zone_rejection
from program_runner import iter_steps
from safety_manager import blind_motion
from shared.schemas.missions import CommandStep, NavStep, ProgramStep

# may_drive() answers START_MISSION leaves to someone else (see above).
_NOT_FOR_START = ("operator_has_control", "joy_unusable: ")
_REMOTE = "joy_unusable: remote active"


def start_problem(
    steps: List[ProgramStep],
    nav,
    check_map: Callable[..., None],
    zone_gate,
    require_nav: Callable[[], object],
    stairs_unsupported: Optional[Callable[[], Optional[str]]] = None,
    staircase_lookup: Optional[Callable[[str], object]] = None,
) -> Optional[str]:
    """The "<CODE>: <why>" START_MISSION must be refused with, or None.

    `nav` is the NavGoalController or None; `check_map` and `require_nav` are
    the sender's own NAV_GOTO checks (they raise SdkExecutionError), so a leg
    meets exactly what a tapped goal does. `stairs_unsupported()` says why this
    bridge cannot walk a flight (None: it can); without it, it cannot. Raises
    UnknownStepKind (via iter_steps) for a kind this bridge cannot run."""
    every = list(iter_steps(steps))
    problem = _stairs_problem(every, zone_gate, stairs_unsupported, staircase_lookup)
    if problem is not None:
        return problem
    if nav is not None:
        for step in every:
            if isinstance(step, CommandStep) and blind_motion(step.type, step.params):
                return (f"REJECTED_BLIND_MOTION: {step.type} (block {step.blockId}) walks without "
                        "looking on a robot that navigates -- use a route leg instead")
    legs = [step for step in every if isinstance(step, NavStep)]
    if not legs:
        return None
    nav = require_nav()
    unavailable = nav.unavailable_reason()
    if unavailable is not None:
        return f"REJECTED_NAV_UNAVAILABLE: {unavailable}"
    for leg in legs:
        # The map, then its version (0.0.20; getattr for a shared/ before it):
        # a leg planned on other map files is refused before anything moves.
        # A leg on another floor (a route that climbs, 0.0.45) meets that
        # floor's map version and that floor's zones, not the active floor's.
        floor_id = getattr(leg.goal, "floor_id", None)
        floor = floor_index_of(floor_id)
        if floor is None:
            check_map(leg.goal.map_id, getattr(leg.goal, "map_hash", None), f"waypoint {leg.waypointId}")
        else:
            check_map(leg.goal.map_id, getattr(leg.goal, "map_hash", None), f"waypoint {leg.waypointId}",
                      floor_id, any_floor=True)
        rejection = goal_zone_rejection(zone_gate, leg.goal.x_m, leg.goal.y_m, floor=floor)
        if rejection is not None:
            return f"{rejection} (waypoint {leg.waypointId})"
    refusal = nav.supervisor.may_drive()
    if refusal is not None and (refusal == _REMOTE or not refusal.startswith(_NOT_FOR_START)):
        return f"REJECTED_NAV_REFUSED: {refusal}"
    return None


def _stairs_problem(every, zone_gate, stairs_unsupported, staircase_lookup=None) -> Optional[str]:
    flights = [step for step in every if getattr(step, "kind", None) == "stairs"]
    if not flights:
        return None
    for flight in flights:
        staircase_id = getattr(flight, "staircaseId", None)
        if staircase_id:
            # A whole staircase (0.0.45): this bridge's own staircases file.
            if staircase_lookup is None or staircase_lookup(staircase_id) is None:
                return (f"{stairs_step.REJECTED_STAIRS_ZONE_UNKNOWN}: staircase {staircase_id!r} "
                        f"(block {flight.blockId}): this robot does not hold it -- send the map to "
                        "the robot again")
            continue
        if zone_gate is None:
            return (f"{stairs_step.REJECTED_STAIRS_ZONE_UNKNOWN}: this bridge has no zones file, so it "
                    f"cannot know where the stairs {flight.zoneId!r} are (block {flight.blockId})")
        if zone_gate.stairs_zone(flight.zoneId) is None:
            why = (f"its zones are not loaded ({zone_gate.problem})" if zone_gate.problem is not None
                   else "its zones file has no stairs zone with that id")
            return (f"{stairs_step.REJECTED_STAIRS_ZONE_UNKNOWN}: {flight.zoneId!r} (block {flight.blockId}): "
                    f"{why} -- copy the map's zones.json to the robot again")
    reason = stairs_unsupported() if stairs_unsupported is not None else stairs_step.STAIRS_NOT_SUPPORTED_BY_SDK
    if reason is not None:
        return (f"{stairs_step.REJECTED_STAIRS_NOT_SUPPORTED}: this robot cannot climb stairs yet "
                f"({reason}) -- remove the Stairs step (block {flights[0].blockId})")
    return None
