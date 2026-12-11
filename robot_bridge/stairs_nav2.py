"""Walking a staircase with ordinary Nav2 goals (STAIRS_MODE=nav2, 2026-12-11).

WHY. On 2026-12-11 the stairs controller (stairs_controller.py, its own gRPC
velocity stream) never moved the legs on rover-jetson, whose drive channel is
/joy (DRIVE_CHANNEL=joy). Nav2 walks fine there, and the robot had walked down
the same stairs the day before with one go-to-point. The operator's call: walk
the stairs the way mission legs walk, with Nav2 goals. The controller is still
here as STAIRS_MODE=controller.

WHAT IT DOES. The plan's staircase path (stairs_step.StairsPlan.path: flights
and landings in travel order, in the LOWER floor's frame) becomes a list of
goals ON THE CENTRE LINE, walked one at a time, each through the mission's own
leg path (BridgeExecutorHost._walk_leg: NAV_GOTO through the sender's gate, map
and zone checks, the supervisor, the leg's time cap and arrival tolerance):

  * STEP_OFF_M before the first flight's start (level ground at the foot, or
    at the top going down), facing along the flight -- lines the robot up on
    the centre line with every foot still on level ground;
  * every GOAL_SPACING_M (about 1 m) along each flight, the last at its end,
    each facing along the flight, so it walks straight and stays centred;
  * on each landing, STEP_OFF_M straight on past the flight it came off, then
    STEP_OFF_M in front of the next flight facing it, so every turn happens
    with the whole body on the landing (a short straight landing: its middle);
  * STAIRS_CLEAR_TOP_M past the last flight's end along it, on level ground,
    and never less than STEP_OFF_M.

  Why off the edges (2026-12-12): the first version put the align goal ON the
  first riser and the landing goal ON the next flight's first riser, so the
  robot turned with its feet on the stairs; and on PICT's 2F-3F map the
  landing goal sat 0.11 m from the wall's end, inside the robot's footprint
  (Nav2 refuses such a goal), so flight 2 could never start.

Every goal is built from the plan's own segment endpoints: none can be off the
centre line. Every one is checked against the zone gate (and the line between
them sampled every ZONE_STEP_M) before the first is sent, so a staircase under
a stairs or no-go zone is refused at the entry, never at the first riser.

FLOORS. Going up, Nav2 stays on the lower floor's map for the whole walk (the
flights lie in its grid); on level ground past the top the active floor is
switched to the upper floor through the same internal SET_FLOOR path the
controller uses (floor_switch.FloorSwitcher.switch_floor, internal=True, with
the robot's own pose as `source_pose`), then one last goal walks to the
staircase's exit_pose, which is in the upper floor's frame. Going down the
flights are in the LOWER floor's grid too, so the floor is switched to the
lower floor FIRST, standing on level ground at the top, and the descent is
walked on the lower floor's map. A failed switch fails the step before
anything moves down (unverified on hardware: the 3-D confirmation of the lower
floor from the top of the stairs).

GOALS. Each must end succeeded within GOAL_TOLERANCE_M (or end stalled within
it: a heading goal never "settles" in the leg path). Anything else fails the
step with the goal and its reason. A stop (E-Stop, Stop mission, a take-over,
the battery) cancels the active goal through the sender's own stop path, as it
does a leg; this ends with StairsStopped: "entry" before the robot left the
entry, else "flight" or "landing" by where the goal was taking it -- both end
the run rather than redo a step whose entry the robot has left.

LIVE OBSTACLES OFF (2026-12-11). Facing up a flight the risers sit 0.15-0.9 m
above the floor 0.2-1 m ahead: the costmaps' live layers mark them lethal and
Nav2 refuses the goal or stops at the foot, and the collision monitor slows to
a stop at the first riser. So before the first goal the live obstacle layers
of both costmaps are switched off and the collision monitor bypassed
(`link.stairs_obstacles(False)`, nav_relay_process STAIRS OBSTACLES), then
both costmaps are cleared; ALWAYS switched back on and cleared again when the
walk ends, however it ends (and before the exit goal on the upper floor, which
is level ground). If they cannot be switched off, nothing moves. The static
planning grid is the backend's to open over the staircase.

HELD THROUGHOUT. Dobot's own obstacle avoidance stays OFF for the whole walk
(`pin_avoidance`: nav_avoidance.AvoidanceHold.pin -- the supervisor's per-goal
on_walk(False) would otherwise turn it back on between goals, and with it on
the robot refuses to step towards a riser). A goal that gets stuck stops
rather than taking a detour route off the centre line (`nav.stuck_policy_override`).

WHAT IT DOES NOT DO (unlike the controller): it does not defer an E-Stop on a
flight to level ground -- an E-Stop on the stairs cuts the motors there, as it
does on any walk; it does not persist where it is across a bridge restart.

Imports nothing from shared.schemas (the host builds the NavStep).
"""
from __future__ import annotations

import inspect
import logging
import math
from dataclasses import dataclass
from typing import Any, Awaitable, Callable, List, Optional, Tuple

from stairs_step import ENTRY_TOLERANCE_M, STAIRS_NOT_SUPPORTED_BY_SDK, StairsPlan, StairsStopped

logger = logging.getLogger("robot_bridge.stairs_nav2")

# About every metre along a flight (operator, 2026-12-11).
GOAL_SPACING_M = 1.0
# Turn points sit this far off a flight's end (its first or last riser): the
# body is 0.76 x 0.37 m, so turning in place sweeps 0.42 m round its centre.
STEP_OFF_M = 0.55
# Past the last flight: at least the same, on level ground. STAIRS_CLEAR_TOP_M
# (0.4 m, the operator's) is the controller's walk-on from where the pitch
# reads level, the hind legs already near the top; here the distance runs
# from the top riser's edge, so it never goes below STEP_OFF_M.
CLEAR_M = STEP_OFF_M
# A goal counts as reached within this of its point (NavStep's own minimum).
GOAL_TOLERANCE_M = 0.3
# Each goal's time cap: at least this, or 3x its length at the stairs speed + 10 s.
GOAL_MIN_S = 30.0
# The zone pre-check samples the walked line this often.
ZONE_STEP_M = 0.25
# A walk that ended on a flight keeps the robot "on the flight" (nothing may
# lie it down) until its live position is this far from every flight's centre
# line, or past either end.
LEFT_ON_FLIGHT_M = 1.0
# A failed switch of the obstacle layers back on is tried this many times.
RESTORE_TRIES = 2
# Ends a goal that stalled, if the robot stands within GOAL_TOLERANCE_M.
STALL_REASONS = frozenset({"leg_timeout", "nav2_aborted", "no_progress", "no_route", "reached_nearest"})


@dataclass(frozen=True)
class StairsGoal:
    """One goal of the walk, in the frame of floor `floor` (None: the active one)."""

    x: float
    y: float
    yaw: float
    floor: Optional[int]
    label: str
    # "align" (the first flight's start), "flight", "landing", "clear" (past
    # the last flight, level), "exit" (exit_pose on the upper floor).
    kind: str
    tolerance_m: float = GOAL_TOLERANCE_M
    max_s: float = GOAL_MIN_S
    max_speed_mps: Optional[float] = None


WalkFn = Callable[[StairsGoal], Awaitable[Any]]  # -> LegResult (outcome, reason, position)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _segments(plan: StairsPlan) -> List[Tuple[str, Tuple[float, float], Tuple[float, float]]]:
    """(kind, start_xy, end_xy) in travel order; a zone's single flight becomes one."""
    if plan.path:
        return [(str(kind), (float(s[0]), float(s[1])), (float(e[0]), float(e[1]))) for kind, s, e in plan.path]
    sx, sy = plan.entry_xy
    return [("flight", (sx, sy), (sx + plan.length_m * math.cos(plan.heading_rad),
                                  sy + plan.length_m * math.sin(plan.heading_rad)))]


def _heading(start, end) -> float:
    return math.atan2(end[1] - start[1], end[0] - start[0])


def centreline_goals(plan: StairsPlan, spacing_m: float = GOAL_SPACING_M, clear_m: float = CLEAR_M,
                     floor: Optional[int] = None, step_off_m: float = STEP_OFF_M) -> List[StairsGoal]:
    """The walk's goals on the staircase's centre line, in travel order, in
    the frame of the plan's path (the lower floor's, for a staircase). See the
    module docstring. Raises ValueError on a plan with no flight or a
    degenerate segment."""
    segs = _segments(plan)
    if not any(kind == "flight" for kind, _s, _e in segs):
        raise ValueError("the staircase has no flight")
    if not (spacing_m > 0):
        raise ValueError("goal spacing must be positive")
    goals: List[StairsGoal] = []
    flights = [i for i, (kind, _s, _e) in enumerate(segs) if kind == "flight"]
    first, last = flights[0], flights[-1]

    def off(point, heading, d):
        return point[0] + d * math.cos(heading), point[1] + d * math.sin(heading)

    for i, (kind, s, e) in enumerate(segs):
        run = math.hypot(e[0] - s[0], e[1] - s[1])
        if not math.isfinite(run) or run < 1e-3:
            raise ValueError(f"segment {i + 1} ({kind}) has no length")
        h = _heading(s, e)
        if kind == "flight":
            n_flight = flights.index(i) + 1
            if i == first and (not segs[:i]):
                ax, ay = off(s, h, -step_off_m)
                goals.append(StairsGoal(ax, ay, h, floor, f"Stairs: line up on flight {n_flight}", "align"))
            n = max(1, math.ceil(run / spacing_m - 1e-9))
            for k in range(1, n + 1):
                f = k / n
                goals.append(StairsGoal(s[0] + (e[0] - s[0]) * f, s[1] + (e[1] - s[1]) * f, h, floor,
                                        f"Stairs: flight {n_flight}, {k}/{n}", "flight"))
        else:
            before = segs[i - 1] if i > 0 and segs[i - 1][0] == "flight" else None
            nxt_i = next((j for j in range(i + 1, len(segs)) if segs[j][0] == "flight"), None)
            nxt = segs[nxt_i] if nxt_i is not None else None
            if nxt is None:
                goals.append(StairsGoal(e[0], e[1], h, floor, f"Stairs: landing {i + 1}", "landing"))
                continue
            h_next = _heading(nxt[1], nxt[2])
            n_next = flights.index(nxt_i) + 1
            line_up = off(nxt[1], h_next, -step_off_m)
            if before is None:
                goals.append(StairsGoal(line_up[0], line_up[1], h_next, floor,
                                        f"Stairs: line up on flight {n_next}", "landing"))
                continue
            h_before = _heading(before[1], before[2])
            step_off = off(s, h_before, step_off_m)
            ahead = ((line_up[0] - step_off[0]) * math.cos(h_before)
                     + (line_up[1] - step_off[1]) * math.sin(h_before))
            straight = abs(_wrap(h_next - h_before)) < math.radians(45.0)
            if straight and ahead <= 0.0:
                # A landing too short to stand on whole: walk through its middle.
                goals.append(StairsGoal((s[0] + e[0]) / 2, (s[1] + e[1]) / 2, h_next, floor,
                                        f"Stairs: landing {i + 1}", "landing"))
                continue
            goals.append(StairsGoal(step_off[0], step_off[1], h_before, floor,
                                    f"Stairs: onto landing {i + 1}", "landing"))
            goals.append(StairsGoal(line_up[0], line_up[1], h_next, floor,
                                    f"Stairs: line up on flight {n_next}", "landing"))
    _kind, ls, le = segs[last]
    h = _heading(ls, le)
    if last == len(segs) - 1 and clear_m > 0:
        goals.append(StairsGoal(le[0] + clear_m * math.cos(h), le[1] + clear_m * math.sin(h), h, floor,
                                "Stairs: off the last flight", "clear"))
    return goals


def _carry(pose: Tuple[float, float, float], src: Tuple[float, float, float],
           dst: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """`pose`'s offset from anchor `src`, re-applied at anchor `dst` (another frame)."""
    dx, dy = pose[0] - src[0], pose[1] - src[1]
    c, s = math.cos(-src[2]), math.sin(-src[2])
    fx, fy = c * dx - s * dy, s * dx + c * dy
    c2, s2 = math.cos(dst[2]), math.sin(dst[2])
    return (dst[0] + c2 * fx - s2 * fy, dst[1] + s2 * fx + c2 * fy, _wrap(dst[2] + _wrap(pose[2] - src[2])))


class Nav2StairsTraversal:
    """stairs_step.StairsTraversal over Nav2 goals (module docstring).

    `walk` is bound per attempt by the host (run_stairs passes it, with
    `may_continue`), because a goal must be sent as the run's owner."""

    wants_walk = True

    def __init__(
        self,
        *,
        position: Callable[[], Any],
        switch_floor: Optional[Callable[..., Any]] = None,
        active_floor: Optional[Callable[[], Optional[int]]] = None,
        zone_check: Optional[Callable[..., Optional[str]]] = None,
        pin_avoidance: Optional[Callable[[bool], None]] = None,
        nav: Any = None,
        link: Any = None,
        enabled: bool = True,
        spacing_m: float = GOAL_SPACING_M,
        clear_m: float = CLEAR_M,
        speed_mps: Optional[float] = None,
    ) -> None:
        self._position = position
        self._switch_floor = switch_floor
        self._active_floor = active_floor
        self._zone_check = zone_check
        self._pin_avoidance = pin_avoidance
        self._nav = nav
        # NavLink: stairs_obstacles(on) and clear_costmaps(), each None or why not.
        self._link = link
        self._obstacles_off = False
        self._obstacles_tried = False
        self.enabled = enabled
        self.spacing_m = spacing_m
        self.clear_m = max(clear_m, STEP_OFF_M) if clear_m > 0 else clear_m
        self.speed_mps = speed_mps
        self._engaged = False
        self._on_flight = False
        # Flights (start, end) of a walk that ENDED with the robot on one.
        self._left_flights: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
        self.phase: Optional[str] = None

    # --- what the host and the sender read --------------------------------------

    @property
    def engaged(self) -> bool:
        return self._engaged

    @property
    def on_flight(self) -> bool:
        """The robot was last sent onto (or is on) a flight, or a walk ended
        with it there and it has not been seen off every flight since
        (left_on_flight): nothing may lie it down."""
        return self._on_flight or self.left_on_flight

    @property
    def left_on_flight(self) -> bool:
        if not self._left_flights:
            return False
        here = self._pose()
        if here is None:
            return True     # unknown is not "off the stairs"
        for s, e in self._left_flights:
            dx, dy = e[0] - s[0], e[1] - s[1]
            run = math.hypot(dx, dy)
            if run <= 0:
                continue
            along = ((here[0] - s[0]) * dx + (here[1] - s[1]) * dy) / run
            across = abs((here[1] - s[1]) * dx - (here[0] - s[0]) * dy) / run
            if -0.3 <= along <= run + 0.3 and across <= LEFT_ON_FLIGHT_M:
                return True
        self._left_flights = []
        return False

    def unsupported_reason(self, robot_type: Optional[str]) -> Optional[str]:
        if not self.enabled:
            return STAIRS_NOT_SUPPORTED_BY_SDK
        if robot_type != "quad":
            # Wheel: unmeasured. Unknown: cannot tell it is point-foot.
            return STAIRS_NOT_SUPPORTED_BY_SDK
        return None

    # --- the walk -----------------------------------------------------------------

    def plan_goals(self, plan: StairsPlan) -> List[StairsGoal]:
        """Every goal of `plan`, in order, with its floor, time cap and speed.
        The exit_pose goal (going up a staircase) is last, on the upper floor."""
        staircase = bool(plan.path)
        floor = plan.lower_floor if staircase else None
        goals = centreline_goals(plan, self.spacing_m, self.clear_m, floor)
        if staircase and plan.direction == "up" and plan.exit_pose is not None and self._needs_switch(plan):
            ex, ey, eyaw = plan.exit_pose
            goals.append(StairsGoal(ex, ey, eyaw, plan.upper_floor, "Stairs: exit at the top", "exit"))
        out = []
        prev: Optional[Tuple[float, float]] = None
        for g in goals:
            d = math.hypot(g.x - prev[0], g.y - prev[1]) if prev is not None and g.kind != "exit" else 1.5
            speed = self.speed_mps
            budget = max(GOAL_MIN_S, 3.0 * d / speed + 10.0) if speed else GOAL_MIN_S
            out.append(StairsGoal(g.x, g.y, g.yaw, g.floor, g.label, g.kind, GOAL_TOLERANCE_M, budget, speed))
            prev = (g.x, g.y)
        return out

    @staticmethod
    def _needs_switch(plan: StairsPlan) -> bool:
        return bool(plan.path) and plan.start_floor is not None and plan.end_floor is not None \
            and plan.start_floor != plan.end_floor

    def _floor_now(self) -> Optional[int]:
        if self._active_floor is None:
            return None
        try:
            floor = self._active_floor()
        except Exception:  # noqa: BLE001 -- unknown
            return None
        return floor if isinstance(floor, int) and not isinstance(floor, bool) else None

    def _zone_problem(self, goals: List[StairsGoal], start: Optional[Tuple[float, float]]) -> Optional[str]:
        """The first zone refusal along the goals (and the lines between
        them, on one floor), or None. No zone check wired: None."""
        if self._zone_check is None:
            return None
        prev = start
        prev_floor = goals[0].floor if goals else None
        for g in goals:
            points = [(g.x, g.y)]
            if prev is not None and g.floor == prev_floor and g.kind != "exit":
                d = math.hypot(g.x - prev[0], g.y - prev[1])
                n = int(d // ZONE_STEP_M)
                points = [(prev[0] + (g.x - prev[0]) * k / (n + 1), prev[1] + (g.y - prev[1]) * k / (n + 1))
                          for k in range(1, n + 1)] + points
            for x, y in points:
                try:
                    reason = (self._zone_check(x, y, floor=g.floor) if g.floor is not None
                              else self._zone_check(x, y))
                except Exception as exc:  # noqa: BLE001 -- a check that cannot run refuses
                    reason = f"zone check failed: {exc}"
                if reason is not None:
                    return f"{g.label} at ({x:.2f}, {y:.2f}): {reason}"
            prev, prev_floor = (g.x, g.y), g.floor
        return None

    def _pose(self) -> Optional[Tuple[float, float, float]]:
        """The robot's live, localised pose (x, y, yaw rad), or None."""
        try:
            p = self._position()
        except Exception:  # noqa: BLE001
            return None
        if p is None or getattr(p, "quality", None) != "localized" or getattr(p, "freshness", None) != "live":
            return None
        values = [getattr(p, n, None) for n in ("x_m", "y_m", "heading_deg")]
        if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
            return None
        return (float(values[0]), float(values[1]), math.radians(float(values[2])))

    async def _switch(self, floor: int, pose, source_pose) -> None:
        kwargs = {"internal": True}
        if source_pose is not None and _takes(self._switch_floor, "source_pose"):
            kwargs["source_pose"] = source_pose
        logger.warning("stairs (nav2): switching the active floor to %s (pose %s, source pose %s)",
                       floor, pose, source_pose)
        try:
            ok = self._switch_floor(floor, pose, **kwargs)
            if inspect.isawaitable(ok):
                ok = await ok
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"floor_switch_failed: floor {floor}: {exc}") from exc
        if ok is False:
            raise RuntimeError(f"floor_switch_failed: floor {floor}: the switch said no")

    async def _obstacles(self, on: bool) -> Optional[str]:
        """Live obstacle layers + collision monitor to `on`, then clear both
        costmaps. None, or why not. No link: nothing to switch (None)."""
        if self._link is None:
            return None
        try:
            why = await self._link.stairs_obstacles(on)
        except Exception as exc:  # noqa: BLE001 -- NavLinkError: the relay is away
            why = f"{exc}"
        if why is None:
            self._obstacles_off = not on
        try:
            cleared = await self._link.clear_costmaps()
        except Exception as exc:  # noqa: BLE001
            cleared = f"{exc}"
        if why is None and cleared is not None:
            why = f"costmaps not cleared: {cleared}"
        return why

    async def _obstacles_back_on(self) -> Optional[str]:
        # Only after an attempt to switch them off (which may have half done it).
        if self._link is None or not self._obstacles_tried:
            return None
        why = None
        for _ in range(RESTORE_TRIES):
            why = await self._obstacles(True)
            if why is None:
                break
        if why is not None:
            # Left "tried": the finally tries again.
            logger.error("stairs (nav2): putting the costmaps' live obstacle layers and the collision monitor "
                         "back on FAILED: %s -- restart the nav relay (it restores them at start)", why)
            return why
        self._obstacles_tried = False
        logger.warning("stairs (nav2): live obstacle layers and the collision monitor back on")
        return None

    async def traverse(self, plan: StairsPlan, *, walk: Optional[WalkFn] = None,
                       may_continue: Callable[[], bool] = lambda: True) -> None:
        if walk is None:
            raise RuntimeError("the nav2 stairs walk needs the host's leg path (no walker bound)")
        if self._engaged:
            raise RuntimeError("a staircase is already being walked")
        needs_switch = self._needs_switch(plan)
        available = getattr(self._switch_floor, "available", None)
        if needs_switch and (self._switch_floor is None or (callable(available) and not available())):
            raise RuntimeError("this bridge cannot switch floor (SET_FLOOR is not available)")
        floor_now = self._floor_now()
        if floor_now is not None and plan.start_floor is not None and plan.path and floor_now != plan.start_floor:
            raise RuntimeError(f"the robot is on floor {floor_now}, not this staircase's start floor "
                               f"{plan.start_floor}")
        try:
            goals = self.plan_goals(plan)
        except ValueError as exc:
            raise RuntimeError(f"the staircase cannot be walked: {exc}") from None
        down_switch_first = needs_switch and plan.direction == "down"
        if down_switch_first and plan.entry_in_geometry is None:
            raise RuntimeError("the descent has no top-of-flight pose in the lower floor's frame")
        start_xy = None if down_switch_first else plan.entry_xy
        problem = self._zone_problem(goals, start_xy)
        if problem is not None:
            raise RuntimeError(f"a stairs goal is refused by the zones: {problem}")
        logger.warning("stairs (nav2): %s %s in %d goals on the centre line%s", plan.direction, plan.zone_name,
                       len(goals), " (floor switch first)" if down_switch_first else
                       (" (floor switch at the top)" if needs_switch else ""))

        self._engaged = True
        self._on_flight = False
        self._left_flights = []
        self.phase = "entering"
        pinned = False
        previous_override = getattr(self._nav, "stuck_policy_override", None) if self._nav is not None else None
        # The 2-D walk check (nav_supervisor.WalkLocalisationGate) matches the
        # level lidar scan against the flat floor map: on a flight the body
        # pitches and the scan sees risers, so it stops the walk as
        # `localization_lost` while the 3-D localiser is fine (rover-jetson,
        # 2026-12-11 23:43: "the scan fits 0.32 m / 1 deg" on flight 1, cloud
        # fit 0.95). Off for the staircase only; restored however it ends.
        gate = getattr(getattr(self._nav, "_supervisor", None), "walk_gate", None)
        gate_was = getattr(gate, "enabled", None)
        sent_any = False
        completed = False
        try:
            if self._pin_avoidance is not None:
                try:
                    self._pin_avoidance(True)
                    pinned = True
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): holding Dobot's obstacle avoidance off failed")
            if self._nav is not None:
                try:
                    self._nav.stuck_policy_override = "stop"
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): setting the stuck policy failed")
            if gate is not None and gate_was:
                gate.enabled = False
                logger.warning("stairs (nav2): the 2-D walk check is off for the staircase")

            if self._link is not None:
                # Before anything moves (and before the descent's floor
                # switch): a refusal here leaves the robot where it stands.
                self._obstacles_tried = True
                why = await self._obstacles(False)
                if why is not None:
                    raise RuntimeError(f"the costmaps' live obstacle layers could not be switched off: {why}")
                logger.warning("stairs (nav2): live obstacle layers OFF and the collision monitor bypassed, "
                               "costmaps cleared, for %s", plan.zone_name)
                if not may_continue():
                    raise StairsStopped("stop", "entry", "stopped while switching the obstacle layers off")

            if down_switch_first:
                if not may_continue():
                    raise StairsStopped("stop", "entry", "stopped before the floor switch")
                here = self._pose()
                guess = (_carry(here, (plan.entry_xy[0], plan.entry_xy[1], plan.heading_rad), plan.entry_in_geometry)
                         if here is not None else None)
                self.phase = "switching floor"
                await self._switch(plan.end_floor, guess, here)
                if self._link is not None:
                    # Marks from the upper floor's frame must not stand in the lower's.
                    try:
                        why = await self._link.clear_costmaps()
                    except Exception as exc:  # noqa: BLE001
                        why = f"{exc}"
                    if why is not None:
                        raise RuntimeError(f"costmaps not cleared after the floor switch: {why}")

            for i, goal in enumerate(goals):
                if not may_continue():
                    raise StairsStopped("stop", self._where(goal, sent_any, plan), f"before {goal.label}")
                if goal.kind == "exit" and needs_switch:
                    # Level ground past the top: the floor follows the robot.
                    if not may_continue():
                        raise StairsStopped("stop", "landing", "before the floor switch at the top")
                    here = self._pose()
                    last = next(((k, s, e) for k, s, e in reversed(_segments(plan)) if k == "flight"))
                    top = (last[2][0], last[2][1], _heading(last[1], last[2]))
                    guess = _carry(here, top, plan.exit_pose) if here is not None and plan.exit_pose else None
                    self.phase = "switching floor"
                    self._on_flight = False
                    await self._switch(plan.end_floor, guess, here)
                    # Level ground on the upper floor: obstacles back on
                    # for the exit goal.
                    why = await self._obstacles_back_on()
                    if why is not None:
                        raise RuntimeError(f"on the upper floor, but the live obstacle layers could not be put "
                                           f"back on: {why}")
                    if not may_continue():
                        raise StairsStopped("stop", "landing", "stopped after the floor switch at the top")
                self.phase = goal.kind
                if goal.kind == "flight":
                    self._on_flight = True
                logger.info("stairs (nav2): goal %d/%d %s -> (%.2f, %.2f) heading %.0f deg, floor %s",
                            i + 1, len(goals), goal.label, goal.x, goal.y, math.degrees(goal.yaw), goal.floor)
                where_if_stopped = self._where(goal, sent_any, plan)
                sent_any = True
                result = await walk(goal)
                outcome = getattr(result, "outcome", None) if not isinstance(result, tuple) else result[0]
                reason = getattr(result, "reason", None) if not isinstance(result, tuple) else result[1]
                position = (result[2] if isinstance(result, tuple) and len(result) > 2
                            else getattr(result, "position", None))
                if outcome == "arrived":
                    pass
                elif not may_continue():
                    raise StairsStopped("stop", where_if_stopped, f"{goal.label}: {reason}")
                elif (reason or "").split(":", 1)[0] in STALL_REASONS and self._within(position, goal):
                    logger.info("stairs (nav2): %s ended %s but within %.2f m: reached", goal.label, reason,
                                goal.tolerance_m)
                else:
                    raise RuntimeError(f"goal {i + 1}/{len(goals)} ({goal.label}) ended {reason or outcome}")
                if goal.kind in ("landing", "clear", "exit", "align"):
                    self._on_flight = False
            self.phase = "done"
            completed = True
        finally:
            restore_failed = None
            try:
                restore_failed = await self._obstacles_back_on()
            except BaseException as exc:  # noqa: BLE001 -- the rest of the cleanup must still run
                logger.exception("stairs (nav2): putting the obstacle layers back on raised")
                restore_failed = repr(exc)
            if self._on_flight:
                self._left_flights = [(s, e) for k, s, e in _segments(plan) if k == "flight"]
            if gate is not None and gate_was:
                gate.enabled = gate_was
                logger.warning("stairs (nav2): the 2-D walk check is back on")
            if self._nav is not None:
                try:
                    self._nav.stuck_policy_override = previous_override
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): restoring the stuck policy failed")
            if pinned:
                try:
                    self._pin_avoidance(False)
                except Exception:  # noqa: BLE001
                    logger.exception("stairs (nav2): releasing the obstacle-avoidance hold failed")
            self._engaged = False
            self._on_flight = False
            self.phase = None
        if completed and restore_failed is not None:
            # Walked, but every later goal would run blind: never a success.
            raise RuntimeError(f"the live obstacle layers could not be put back on: {restore_failed}")

    def _where(self, goal: StairsGoal, sent_any: bool, plan: StairsPlan) -> str:
        """Where a stop while walking towards `goal` leaves the robot (StairsStopped.where)."""
        if not sent_any:
            return "entry"
        if goal.kind == "align":
            here = self._pose()
            if here is not None and math.hypot(here[0] - plan.entry_xy[0],
                                               here[1] - plan.entry_xy[1]) <= ENTRY_TOLERANCE_M:
                return "entry"
            return "landing"
        if goal.kind == "flight" or self._on_flight:
            return "flight"
        return "landing"

    @staticmethod
    def _within(position, goal: StairsGoal) -> bool:
        if position is None or getattr(position, "quality", "lost") == "lost":
            return False
        x, y = getattr(position, "x_m", None), getattr(position, "y_m", None)
        if type(x) not in (int, float) or type(y) not in (int, float) or not (math.isfinite(x) and math.isfinite(y)):
            return False
        return math.hypot(x - goal.x, y - goal.y) <= goal.tolerance_m


def _takes(fn: Any, name: str) -> bool:
    try:
        return name in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


def build_nav2_stairs(config, *, position, switch_floor, active_floor, zone_check, pin_avoidance,
                      nav, link=None) -> Optional[Nav2StairsTraversal]:
    """The nav2 stairs walk, or None with STAIRS_ENABLED off."""
    if not getattr(config, "stairs_enabled", False):
        return None
    speed = getattr(config, "stairs_climb_speed_mps", None)
    traversal = Nav2StairsTraversal(
        position=lambda: position.get_position() if position is not None else None,
        switch_floor=switch_floor, active_floor=active_floor, zone_check=zone_check,
        pin_avoidance=pin_avoidance, nav=nav, link=link, enabled=True,
        clear_m=getattr(config, "stairs_clear_top_m", CLEAR_M), speed_mps=speed,
    )
    logger.warning("STAIRS_ENABLED with STAIRS_MODE=nav2: staircases are walked with Nav2 goals on the centre "
                   "line every %.1f m, capped at %s m/s (STAIRS_CLIMB_SPEED_MPS), %.2f m past the end",
                   traversal.spacing_m, speed, traversal.clear_m)
    return traversal


def choose_stairs(config, *, controller: Callable[[], Any], nav2: Callable[[], Any]) -> Tuple[Any, Any]:
    """(stairs controller, nav2 traversal) by STAIRS_MODE: exactly one builder
    is called, and the other is None. Either is None with STAIRS_ENABLED off."""
    if getattr(config, "stairs_mode", "nav2") == "controller":
        return controller(), None
    return None, nav2()


__all__ = ["Nav2StairsTraversal", "StairsGoal", "build_nav2_stairs", "centreline_goals", "choose_stairs"]
