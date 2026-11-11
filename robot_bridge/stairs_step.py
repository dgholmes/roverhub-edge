"""The Stairs mission step (schema 0.0.21): everything the bridge checks before
a flight of stairs, and the one place a flight would be walked.

Hand-off: docs/superpowers/specs/2026-11-06-stairs-climbing-handoff.md.

WHAT THE SDK OFFERS (vendored dobot_quad_sdk v1.3.0, read 2026-11-12)
----------------------------------------------------------------------
No stair primitive for a point-foot quad. The quad's states (VALID_STATES,
docs/docs/api/high_level.md §2.5.1) have no stairs mode; the only motion that
covers ground is line_walk / velocity_sequence (3 m per call since v1.0.6). The
wheel robot has a `climb` state (high_level/python/dobot_quad/robot_client.py
`climb()`, VALID_WHEEL_STATES), which the API reference does not even list and
nobody has measured; both of our robots are point-foot. So nothing here walks a
flight: `NoStairsTraversal` refuses every one as `stairs_not_supported_by_sdk`,
and that class is the hook a real traversal replaces (`StairsTraversal`). Do
not fill it with a guessed motion -- a climb needs a deliberate, tethered
hardware session first (hand-off "Each part needs a hardware test").

THE STEP, IN ORDER (`run_stairs`)
--------------------------------
Nothing moves until every check that can fail without moving has passed:

  1. the zone is one of this bridge's stairs zones (nav_zones, its own file --
     never the step's word);                              stairs_zone_unknown
  2. the battery allows new work (SafetyManager.battery_rejection, tier
     "new_work", as any new work);                low_battery / battery_unknown
  3. the legs read `normal` or `x`. On `unknown` the step is refused: a toggle
     on an unknown configuration is a coin flip.            leg_config_unknown
  4. the robot is localised (quality "localized", freshness "live") and stands
     at the entry landing, facing the flight, within ENTRY_TOLERANCE_M and
     ENTRY_HEADING_TOLERANCE_DEG;             not_localised / not_at_stairs_entry
  5. this bridge can walk a flight at all (the traversal hook). Checked last
     among the still checks and BEFORE any leg switch, so a flight that will be
     refused never switches the legs first.          stairs_not_supported_by_sdk
Then the steps that move, each through the mission's own command path (so the
safety gate, the owner check and E-Stop apply to them like any step):
  6. legs `x`: stand (balance_stand, where the switch was measured) if not
     already, CHANGE_MODE once, and wait up to LEG_SWITCH_TIMEOUT_S for the
     detector to read `normal`; otherwise the step fails and the run does not
     go on to the stairs.                  leg_switch_failed / leg_config_unchanged
     Then check 4 again: the switch lies down and stands up in place.
  7. walk the flight (the hook).

A take-over or a stop at any point ends the attempt "cancelled"; the runner
redoes the whole step after a resume, which re-reads the legs -- so a resumed
step switches only on a fresh `x` reading, never on what it decided before.
E-Stop is the runner's to see (the latch), and a CHANGE_MODE already sent is
not cancellable (dobot_adapter tracks motions, not change_mode); the wait for
the detector wakes on the stop.

Imports nothing from shared.schemas, so a device whose shared/ predates 0.0.21
still imports the bridge (it just never sees a Stairs step).
"""
from __future__ import annotations

import asyncio
import logging
import math
import time
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, Dict, NamedTuple, Optional, Protocol, Tuple

logger = logging.getLogger("robot_bridge.stairs_step")

# --- reasons ---------------------------------------------------------------------
#
# The step's own reason (snake_case, like a route leg's), logged on the step, and
# what the run ends with (camelCase, as the console's runReasons.ts words it).

STAIRS_NOT_SUPPORTED_BY_SDK = "stairs_not_supported_by_sdk"
STAIRS_ZONE_UNKNOWN = "stairs_zone_unknown"
LEG_CONFIG_UNKNOWN = "leg_config_unknown"
LEG_CONFIG_UNCHANGED = "leg_config_unchanged"
LEG_SWITCH_FAILED = "leg_switch_failed"
NOT_LOCALISED = "not_localised"
NOT_AT_STAIRS_ENTRY = "not_at_stairs_entry"
LOW_BATTERY = "low_battery"
BATTERY_UNKNOWN = "battery_unknown"
STAIRS_FAILED = "stairs_failed"

# step reason -> (run result, run end reason). Battery aborts, as a low battery
# ends any run; the rest fail the run. An unknown reason fails it commandFailed.
STAIRS_RUN_END: Dict[str, Tuple[str, str]] = {
    STAIRS_NOT_SUPPORTED_BY_SDK: ("failed", "stairsNotSupported"),
    STAIRS_ZONE_UNKNOWN: ("failed", "stairsZoneUnknown"),
    LEG_CONFIG_UNKNOWN: ("failed", "legConfigUnknown"),
    LEG_CONFIG_UNCHANGED: ("failed", "legConfigUnchanged"),
    # Standing or CHANGE_MODE itself failed (the gate refused it, the SDK
    # said no): a command failed, the legs were never shown not to move.
    LEG_SWITCH_FAILED: ("failed", "commandFailed"),
    NOT_LOCALISED: ("failed", "notLocalised"),
    NOT_AT_STAIRS_ENTRY: ("failed", "notAtStairsEntry"),
    LOW_BATTERY: ("aborted", "lowBattery"),
    BATTERY_UNKNOWN: ("aborted", "batteryUnknown"),
    STAIRS_FAILED: ("failed", "commandFailed"),
}
_DEFAULT_RUN_END = ("failed", "commandFailed")

# What START_MISSION refuses a program with, before anything moves.
REJECTED_STAIRS_ZONE_UNKNOWN = "REJECTED_STAIRS_ZONE_UNKNOWN"
REJECTED_STAIRS_NOT_SUPPORTED = "REJECTED_STAIRS_NOT_SUPPORTED"

# The safety gate's battery codes, as this step's reasons.
_BATTERY_REASON = {
    "REJECTED_LOW_BATTERY": LOW_BATTERY,
    "REJECTED_BATTERY_CRITICAL": LOW_BATTERY,
    "REJECTED_BATTERY_UNKNOWN": BATTERY_UNKNOWN,
}


def stairs_run_end(reason: Optional[str]) -> Tuple[str, str]:
    """(run result, run end reason) for a step that did not finish. The text
    before a ":" picks the row ("stairs_failed: <sdk error>" -> stairs_failed)."""
    key = (reason or "").split(":", 1)[0].strip()
    return STAIRS_RUN_END.get(key, _DEFAULT_RUN_END)


# --- tolerances ------------------------------------------------------------------

# How close to the entry landing, and how square to the flight, the robot must
# stand. Tighter than a route leg's 0.5 m: a straight walk up a flight from
# 0.3 m to one side already meets the banister on a narrow stair. Policy, not
# measurement -- revisit with the first tethered climb.
ENTRY_TOLERANCE_M = 0.3
ENTRY_HEADING_TOLERANCE_DEG = 10.0
# Hand-off item 5: a switch takes ~6 s on rover-pi; no reading after 10 s is a
# failed switch, and the run does not go on to the stairs.
LEG_SWITCH_TIMEOUT_S = 10.0
LEG_POLL_S = 0.25
# Where a switch was measured to work from (hand-off: "works from balance_stand").
SWITCH_FROM_STATE = "balance_stand"


# --- the plan --------------------------------------------------------------------


@dataclass(frozen=True)
class StairsPlan:
    """One flight as the bridge will walk it, from its own zones file."""

    zone_id: str
    zone_name: str
    direction: str  # "up" | "down"
    entry_xy: Tuple[float, float]
    # Which way the robot faces to walk it, anticlockwise from map +x.
    heading_rad: float
    length_m: float
    speed_ratio: int
    lower_floor: Optional[int]
    upper_floor: Optional[int]


def plan_for(step: Any, zone: Any) -> StairsPlan:
    """The plan for `step` over `zone` (a nav_zones.Zone with `stairs`)."""
    s = zone.stairs
    up = step.direction == "up"
    heading = s.ascent_heading_rad if up else math.atan2(-math.sin(s.ascent_heading_rad),
                                                         -math.cos(s.ascent_heading_rad))
    return StairsPlan(
        zone_id=zone.zone_id, zone_name=zone.name, direction=step.direction,
        entry_xy=s.bottom if up else s.top, heading_rad=heading,
        length_m=s.walk_length_m, speed_ratio=int(step.speedRatio),
        lower_floor=s.lower_floor, upper_floor=s.upper_floor,
    )


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def entry_problem(plan: StairsPlan, position: Any) -> Optional[str]:
    """None when `position` (a RobotPosition) is a live, localised fix at the
    plan's entry landing, facing the flight; else the reason, with what was
    measured after a ":"."""
    if position is None:
        return f"{NOT_LOCALISED}: no position"
    quality = getattr(position, "quality", None)
    freshness = getattr(position, "freshness", None)
    if quality != "localized" or freshness != "live":
        return f"{NOT_LOCALISED}: position is {quality}/{freshness}"
    values = [getattr(position, name, None) for name in ("x_m", "y_m", "heading_deg")]
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
        return f"{NOT_LOCALISED}: position is not a finite pose"
    x, y, heading_deg = values
    off_m = math.hypot(x - plan.entry_xy[0], y - plan.entry_xy[1])
    off_deg = abs(_wrap_deg(heading_deg - math.degrees(plan.heading_rad)))
    if off_m > ENTRY_TOLERANCE_M or off_deg > ENTRY_HEADING_TOLERANCE_DEG:
        return (f"{NOT_AT_STAIRS_ENTRY}: {off_m:.2f} m and {off_deg:.0f} deg from the "
                f"{'bottom' if plan.direction == 'up' else 'top'} landing of {plan.zone_name}")
    return None


# --- the hook --------------------------------------------------------------------


class StairsTraversal(Protocol):
    """How this bridge walks a flight. The one hook a real stair motion fills."""

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        """None when this robot type can walk a flight, else the reason."""
        ...

    async def traverse(self, plan: StairsPlan) -> None:
        """Walk the flight, legs already normal and the robot at the entry.
        Must go through the adapter's TRACKED motions (dobot_adapter
        _run_motion) so E-Stop and a take-over cancel it; split anything over
        the SDK's 3 m per call; restore the speed % it changed. Raises on
        failure (SdkExecutionError)."""
        ...


class NoStairsTraversal:
    """The SDK has no stair motion for a point-foot robot (module docstring), so
    every flight is refused. Replace this, not run_stairs, when one exists."""

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        return STAIRS_NOT_SUPPORTED_BY_SDK

    async def traverse(self, plan: StairsPlan) -> None:
        raise RuntimeError(STAIRS_NOT_SUPPORTED_BY_SDK)


# --- the step --------------------------------------------------------------------


class StairsOutcome(NamedTuple):
    # "done": walked. "refused": a check failed before anything moved.
    # "failed": something that moved went wrong. "cancelled": a stop or a
    # take-over ended the attempt (the runner decides which).
    outcome: str
    reason: Optional[str] = None


SendFn = Callable[[str, dict, str], Awaitable[Any]]  # -> SendResult (.outcome)


async def run_stairs(
    step: Any,
    *,
    zone_lookup: Callable[[str], Any],
    robot: Callable[[], Any],
    position: Callable[[], Any],
    battery_rejection: Callable[[Optional[float]], Optional[str]],
    send: SendFn,
    may_continue: Callable[[], bool],
    traversal: StairsTraversal,
    robot_type: Optional[str],
    sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    clock: Callable[[], float] = time.monotonic,
) -> StairsOutcome:
    """One attempt at a Stairs step, in the order the module docstring gives.

    `send(type, params, label)` sends a command as the mission (the executor's
    run_step); `may_continue()` is False once the run is paused, stopped or
    E-Stopped."""
    zone = zone_lookup(step.zoneId)
    if zone is None or getattr(zone, "stairs", None) is None:
        return StairsOutcome("refused", f"{STAIRS_ZONE_UNKNOWN}: {step.zoneId}")
    plan = plan_for(step, zone)

    view = robot()
    rejection = battery_rejection(view.battery_percent if view is not None else None)
    if rejection is not None:
        return StairsOutcome("refused", _BATTERY_REASON.get(rejection.split(":", 1)[0], LOW_BATTERY))

    legs = getattr(view, "leg_config", "unknown") if view is not None else "unknown"
    if legs not in ("normal", "x"):
        # Never toggle blind.
        return StairsOutcome("refused", LEG_CONFIG_UNKNOWN)

    problem = entry_problem(plan, position())
    if problem is not None:
        return StairsOutcome("refused", problem)

    unsupported = traversal.unsupported_reason(robot_type)
    if unsupported is not None:
        logger.info("stairs step %s refused: %s", getattr(step, "blockId", "?"), unsupported)
        return StairsOutcome("refused", unsupported)

    if legs == "x":
        switched = await _switch_to_normal(robot, send, may_continue, sleep, clock)
        if switched is not None:
            return switched
        problem = entry_problem(plan, position())
        if problem is not None:
            return StairsOutcome("refused", problem)

    if not may_continue():
        return StairsOutcome("cancelled")
    try:
        await traversal.traverse(plan)
    except asyncio.CancelledError:
        raise
    except Exception as exc:  # noqa: BLE001 -- the run reports it; never a success
        if not may_continue():
            return StairsOutcome("cancelled")
        logger.warning("stairs step %s failed: %s", getattr(step, "blockId", "?"), exc)
        return StairsOutcome("failed", f"{STAIRS_FAILED}: {exc}")
    return StairsOutcome("done")


async def _switch_to_normal(robot, send: SendFn, may_continue, sleep, clock) -> Optional[StairsOutcome]:
    """Legs read `x`: stand if needed, CHANGE_MODE once, and wait for the
    detector to read `normal`. None when it does; else the outcome."""
    view = robot()
    if getattr(view, "sdk_state", None) != SWITCH_FROM_STATE:
        r = await send("SET_STATE", {"state": SWITCH_FROM_STATE}, "Stand to switch the legs")
        if getattr(r, "outcome", None) != "completed":
            return StairsOutcome("cancelled") if not may_continue() else StairsOutcome(
                "failed", f"{LEG_SWITCH_FAILED}: standing first ended {getattr(r, 'outcome', r)}")
    if not may_continue():
        return StairsOutcome("cancelled")
    r = await send("CHANGE_MODE", {}, "Switch the legs to normal")
    if getattr(r, "outcome", None) != "completed":
        return StairsOutcome("cancelled") if not may_continue() else StairsOutcome(
            "failed", f"{LEG_SWITCH_FAILED}: CHANGE_MODE ended {getattr(r, 'outcome', r)}")
    deadline = clock() + LEG_SWITCH_TIMEOUT_S
    while True:
        if not may_continue():
            return StairsOutcome("cancelled")
        view = robot()
        legs = getattr(view, "leg_config", "unknown") if view is not None else "unknown"
        if legs == "normal":
            return None
        if clock() >= deadline:
            # Never toggled again: a second toggle on a reading that did not
            # move is as blind as the first would be on "unknown".
            return StairsOutcome("failed", f"{LEG_CONFIG_UNCHANGED}: legs read {legs} "
                                           f"{LEG_SWITCH_TIMEOUT_S:g} s after the switch")
        await sleep(LEG_POLL_S)
