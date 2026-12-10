"""Where a route run is, as a checkpoint it can be continued from (0.0.46).

Spec: docs/superpowers/specs/2026-12-10-battery-return-and-resume-design.md
§C.3, and the plan's §1.4 "route cursor rule". A route compiles (backend
missions/route_steps.py) to a flat list: per waypoint an optional
`wp:<id>:gait`, the leg `wp:<id>:go`, then its actions `wp:<id>:a<k>` (a held
quick action adds `wp:<id>:a<k>:hold` and `:stop`). A checkpoint names the
first step not yet finished, REWOUND TO ITS GROUP HEAD -- an interrupted leg
is redone with its gait change, an interrupted held action from its start --
and where the robot must stand to do it:

  * a leg (its gait step or the leg itself): the leg's START waypoint (the
    previous leg's goal) when the line matters -- the leg has a drawn path, or
    sets a gait -- else none (walk straight to the goal from anywhere); the
    first leg never has one;
  * an action: its waypoint's goal, heading as given.

Routes are always placeable and carry nothing. Programs (nested blocks,
relative motions) are stage 1b: `is_route` keeps battery return to routes.
Pure.
"""
from __future__ import annotations

import re
from typing import List, Optional

from shared.schemas.missions import NavStep, ProgramStep
from shared.schemas.runs import CheckpointPose, CursorFrame, ProgramCursor, RunCheckpoint

# A waypoint's action, per command step, when the before-leg estimate adds up
# its actions' time (plan E4; the spec's flat 20 s, a call).
ACTION_COMMAND_S = 20.0

_HELD_PART = re.compile(r"^(?P<head>.+:a\d+):(hold|stop)$")
_ROUTE_KINDS = frozenset({"navigate", "command", "wait"})


def is_route(steps: List[ProgramStep]) -> bool:
    """A flat list of legs, commands and waits, with at least one leg and a
    waypoint on every leg: what the backend compiles a route to."""
    legs = 0
    for step in steps:
        kind = getattr(step, "kind", None)
        if kind not in _ROUTE_KINDS:
            return False
        if kind == "navigate":
            if not getattr(step, "waypointId", None):
                return False
            legs += 1
    return legs > 0


def index_of(steps: List[ProgramStep], block_id: Optional[str]) -> Optional[int]:
    if block_id is None:
        return None
    for i, step in enumerate(steps):
        if step.blockId == block_id:
            return i
    return None


def group_head(steps: List[ProgramStep], block_id: str) -> str:
    """`block_id` rewound to the head of its group (see the module doc)."""
    i = index_of(steps, block_id)
    if i is None:
        return block_id
    step = steps[i]
    if isinstance(step, NavStep) and i > 0:
        before = steps[i - 1]
        if before.blockId == f"wp:{step.waypointId}:gait":
            return before.blockId
        return block_id
    held = _HELD_PART.match(block_id)
    if held is not None and index_of(steps, held.group("head")) is not None:
        return held.group("head")
    return block_id


def _leg_of(steps: List[ProgramStep], block_id: str) -> Optional[int]:
    """The index of the leg whose group `block_id` heads (its gait or its
    own step), or None for an action."""
    i = index_of(steps, block_id)
    if i is None:
        return None
    if isinstance(steps[i], NavStep):
        return i
    if i + 1 < len(steps) and isinstance(steps[i + 1], NavStep) and block_id == f"wp:{steps[i + 1].waypointId}:gait":
        return i + 1
    return None


def _waypoint_leg(steps: List[ProgramStep], index: int) -> Optional[int]:
    """The leg an action at `index` belongs to: the nearest leg before it."""
    for j in range(index, -1, -1):
        if isinstance(steps[j], NavStep):
            return j
    return None


def _previous_leg(steps: List[ProgramStep], leg: int) -> Optional[int]:
    for j in range(leg - 1, -1, -1):
        if isinstance(steps[j], NavStep):
            return j
    return None


def _pose(step: NavStep) -> CheckpointPose:
    goal = step.goal
    try:
        floor_index = max(0, int(goal.floor_id))
    except (TypeError, ValueError):
        floor_index = 0
    return CheckpointPose(map_id=goal.map_id, floor_index=floor_index, x_m=goal.x_m, y_m=goal.y_m,
                          yaw_rad=goal.yaw_rad)


def checkpoint_for(
    steps: List[ProgramStep], block_id: str, *, seq: int, at: str, part: int, reason: str,
    battery_pct: Optional[float] = None,
) -> Optional[RunCheckpoint]:
    """The checkpoint for "the first unfinished step is `block_id`", or None
    when `block_id` is not one of the top-level steps."""
    head = group_head(steps, block_id)
    i = index_of(steps, head)
    if i is None:
        return None
    leg = _leg_of(steps, head)
    pose: Optional[CheckpointPose] = None
    if leg is not None:
        nav = steps[leg]
        gait = head != nav.blockId
        previous = _previous_leg(steps, leg)
        if previous is not None and (gait or getattr(nav.goal, "path", None)):
            pose = _pose(steps[previous])
        waypoint = nav
    else:
        at_leg = _waypoint_leg(steps, i)
        waypoint = steps[at_leg] if at_leg is not None else None
        if waypoint is not None:
            pose = _pose(waypoint)
    label = waypoint.label if waypoint is not None else steps[i].label
    return RunCheckpoint(
        seq=seq, at=at, part=part, reason=reason,
        cursor=ProgramCursor(frames=[CursorFrame(block_id=head)]),
        label=label, block_id=head,
        waypoint_id=waypoint.waypointId if waypoint is not None else None,
        pose=pose, placeable=True, battery_pct=battery_pct,
    )


def action_seconds(steps: List[ProgramStep], leg_index: int) -> float:
    """The time of a leg's waypoint actions: every wait's seconds plus
    ACTION_COMMAND_S per command, up to the next leg's group."""
    nav = steps[leg_index]
    prefix = f"wp:{nav.waypointId}:a"
    total = 0.0
    for step in steps[leg_index + 1:]:
        if isinstance(step, NavStep) or not step.blockId.startswith(prefix):
            break
        if step.kind == "wait":
            total += float(step.seconds)
        else:
            total += ACTION_COMMAND_S
    return total


def is_leg_group(steps: List[ProgramStep], block_id: str) -> bool:
    """`block_id` heads a leg's group (its gait step or the leg itself), not
    a waypoint's actions."""
    return _leg_of(steps, group_head(steps, block_id)) is not None


def legs_from(steps: List[ProgramStep], index: int) -> List[int]:
    """Indices of the legs at or after `index`."""
    return [j for j in range(index, len(steps)) if isinstance(steps[j], NavStep)]


def leg_group_head(steps: List[ProgramStep], leg_index: int) -> str:
    """Where to start a part that begins with leg `leg_index`: its gait step
    when it has one."""
    return group_head(steps, steps[leg_index].blockId)


__all__ = ["ACTION_COMMAND_S", "action_seconds", "checkpoint_for", "group_head", "index_of", "is_leg_group", "is_route",
           "leg_group_head", "legs_from"]
