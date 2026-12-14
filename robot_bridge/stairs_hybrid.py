"""STAIRS_MODE=hybrid (the default from 2026-12-12): Nav2 on level ground,
the stairs controller on every flight (spec 2026-12-12 section 2).

WHAT EACH DOES. Nav2 goals (stairs_nav2.Nav2StairsTraversal, whose walk this
is) take the robot to the foot of the staircase, across every landing and off
the top -- the parts where a planner and the costmaps help. Before every flight
the robot is lined up with it (stairs_alignment; the line-up's turns and
straights run as the controller's own level-ground primitives, never Nav2's
loose 0.35 rad yaw tolerance). Each flight is then walked by the controller
(stairs_controller.traverse(only_segment=...)): one straight walk up or down
the centre line, its yaw a capped trim, until the pitch reads level on the
ground past it. The floor switch at the top (or first, at the top going down)
is the nav2 walk's.

FALLBACKS -- decided ONLY on level ground, never once a foot is on a flight,
never with a stop or an E-Stop pending, each one reported in
StairsState.fallbacks and logged:

  * the controller cannot START a flight (stairs_controller.CannotStartFlight:
    no fresh odometry, no level baseline, no live pose, the speed or gait
    refused, the drive unusable, or a drive that sends and does not move the
    robot in NO_PROGRESS_S at the foot) -> that flight is walked with the nav2
    walk's own centre-line goals: the same level gate at its end, the same
    deferred E-Stop and the same yaw lock. "No climb" (level all the way: the
    wrong stairs) is NOT a fallback: it fails the step. Nor is a flight onto
    a turning landing that Nav2's step-off cannot stop on (WALK-ON): refused
    there, on level ground at its foot.
  * Nav2 cannot reach a level goal (the approach, the exit; a landing's
    line-up is never a Nav2 goal with an aligner): refused, no route, stalled
    outside its tolerance -> the controller's primitives take the robot there:
    turn in place to face it, walk straight, turn to the goal's heading (no
    crab) -- ONLY if every sweep fits the free space (Nav2StairsTraversal.
    _level_space: the landing's, or the goal floor's planning grid with the
    flights masked). Otherwise refused, standing on level ground; never blind.

WHO ANSWERS THE SENDER. While the controller walks a flight, every call of
the sender's protocol (request_stop, estop_deferred, hold_now, stop_and_settle,
budget_s, state_refusal, on_flight ...) is the controller's; otherwise the
nav2 walk's. The adapter's state guard is this object's: either walker's
refusal refuses. A hold on a flight stands (balance_stand), from either.

NOT LOCALISED (2026-12-13, PICT 2F-3F: the map localiser lost the robot
mid-flight and never found it on the landing; the line-up's moves, handed to
Nav2, were refused REJECTED_NOT_LOCALISED). While `localised()` says False
(nav_localised: the localiser's own word), or there is no live localised
pose: no move is ever handed to Nav2 -- a line-up move that fails is
re-planned with the controller's own primitives within the line-up's tries,
then refused standing on the level landing; a flight the controller cannot
start is refused there too -- and a landing's line-up plans on odometry from
where the last flight ended (StairsController.pose_from_flight_end), never on
the map pose. A top-out that ended against the landing's far side
(FlightEnd.blocked) plans the turn inside the depth it measured
(stairs_alignment.landing_depth_cut), whatever the map says.

LIVE SCAN (2026-12-14). Lost on a landing, the line-up also sees what the
lidar sees: the nav relay's local scan (/scan in the odom frame, sent whether
localised or not; `local_scan`, NavLink.local_scan) cuts the landing's free
space before it plans (stairs_alignment.live_scan_space), so a wall or glass
the scan sees is not walked into, and the turn is planned inside it. Only a
scan that arrived after the line-up began (the robot standing) and is no
older than LOCAL_SCAN_MAX_AGE_S is used, waited for up to LOCAL_SCAN_WAIT_S;
none, a stale one, or no source wired: the landing as before, said once
(until a fresh scan is used again). The cut never frees anything.

RESTART. The walk persists where it is (the hybrid's own state between
flights, the controller's on one); after a restart the controller's
recover_after_restart holds a robot saved on a flight standing and calls for
help, and nothing resumes the climb.
"""
from __future__ import annotations

import logging
import math
from typing import Any, Callable, List, Optional

from stairs_alignment import (LOCAL_SCAN_MAX_AGE_S, LOCAL_SCAN_POLL_S, LOCAL_SCAN_WAIT_S, AlignmentRefused,
                               AlignmentStopped, LineUpBlocked, LineUpMoveFailed, carry, landing_depth_cut,
                               landing_room_m, live_scan_space, local_scan_in_frame, plan_flights, plan_masks,
                               primitives_to, scan_ahead_m)
from stairs_controller import STAIRS_GAIT, CannotStartFlight, StopDecision
from stairs_nav2 import STALL_REASONS, Nav2StairsTraversal, StairsGoal, _heading, _segments
from stairs_step import StairsPlan, StairsStopped

logger = logging.getLogger("robot_bridge.stairs_hybrid")

# A level goal Nav2 could not reach falls back to the controller on these
# reasons only -- the words the leg path really ends with (mission_executor
# _walk_leg: the relay's status.reason, the supervisor's words after
# "REJECTED_NAV_REFUSED: ", leg_timeout, off_target). A cancel, a stop, a
# zone or map refusal (every other REJECTED_NAV_*) never falls back.
LEVEL_FALLBACK_REASONS = frozenset(STALL_REASONS | {"unreachable", "nav2_rejected", "off_target",
                                                    "goal_rejected", "planner_failed", "no_path"})


class HybridStairsTraversal(Nav2StairsTraversal):
    """Nav2 on level ground, the controller on the flights (module docstring)."""

    def __init__(self, *, controller: Any, localised: Optional[Callable[[], Optional[bool]]] = None,
                 local_scan: Optional[Callable[[], Any]] = None, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.controller = controller
        self._sub_active = False
        # nav_localised's value (True / False / None: no nav): NOT LOCALISED.
        self._localised = localised
        self._landing_depth: Optional[float] = None
        _init_live_scan(self, local_scan)

    # --- NOT LOCALISED --------------------------------------------------------------

    def _lost(self) -> bool:
        """The map localiser has lost the robot (it says so, or there is no
        live localised pose): Nav2 goals would be refused."""
        try:
            said = self._localised() if callable(self._localised) else None
        except Exception:  # noqa: BLE001 -- unknown is not lost
            logger.exception("stairs (hybrid): reading whether nav is localised failed")
            said = None
        return said is False or Nav2StairsTraversal._pose(self) is None

    def _alignment_pose(self):
        """Where a line-up plans from: lost, odometry from where the last
        flight ended (in this walk), else the live localised pose."""
        c = self.controller
        if c is not None and self._lost():
            here = c.pose_from_flight_end(self._plan) if callable(getattr(c, "pose_from_flight_end", None)) else None
            if here is not None:
                return here
        return self._pose()

    def _detect_frame(self):
        """DETECTING WHILE LOST (stairs_alignment): lost, the detector looks
        in the odometry frame from the pose the line-up plans on -- odometry
        from where the last flight ended, or None when there is none (nothing
        is asked: the held map pose never places the flight); else the map."""
        if not self._lost():
            return None
        c = self.controller
        here = c.pose_from_flight_end(self._plan) if c is not None and callable(
            getattr(c, "pose_from_flight_end", None)) else None
        return ("odom", here)

    # --- LIVE SCAN -----------------------------------------------------------------

    async def _fresh_local_scan(self, landing: int) -> Any:
        """The newest local scan that arrived after this call (the robot is
        standing on the landing) and is no older than LOCAL_SCAN_MAX_AGE_S,
        waited for up to LOCAL_SCAN_WAIT_S; None (said once) without one."""
        source = getattr(self, "_local_scan", None)
        why = "no local scan is wired (no nav relay)"
        if callable(source):
            start = self._clock()
            while True:
                elapsed = self._clock() - start
                try:
                    got = source()
                except Exception:  # noqa: BLE001 -- no scan: the landing as before
                    logger.exception("stairs (hybrid): reading the local scan failed")
                    got = None
                if got is not None:
                    sample, age = got
                    if age <= LOCAL_SCAN_MAX_AGE_S and age <= elapsed + 1e-6:
                        self._local_scan_warned = False
                        return sample
                    why = f"the newest local scan is {age:.2f} s old"
                else:
                    why = "the nav relay has sent no local scan"
                if elapsed >= LOCAL_SCAN_WAIT_S:
                    break
                await self._sleep(LOCAL_SCAN_POLL_S)
        if not getattr(self, "_local_scan_warned", False):
            self._local_scan_warned = True
            logger.warning("stairs (hybrid): landing %d: %s -- lining up on the map's landing and odometry alone, "
                           "no live lidar (said once until a fresh scan is used)", landing + 1, why)
        return None

    def _cut_by_live_scan(self, plan: StairsPlan, landing: int, space: Any) -> Any:
        """The landing's space cut by the line-up's local scan (LIVE SCAN)."""
        sample = getattr(self, "_line_up_scan", None)
        if sample is None or space is None or isinstance(space, str):
            return space
        here = self._alignment_pose()
        if here is None:
            return space
        points, lidar = local_scan_in_frame(sample, here)
        cut, used, blocked = live_scan_space(space, points, lidar, here, plan_masks(plan))
        logger.warning("stairs (hybrid): landing %d: the live lidar (%d of %d points) blocks %d cells the map "
                       "called free -- lining up inside what it sees", landing + 1, used, len(points), blocked)
        self._scan_cut = (space, cut, scan_ahead_m(sample))
        return cut

    def _scan_refusal_note(self, plan: StairsPlan, flight_seg: int) -> str:
        """Why the landing the live scan left is too small, in numbers: the
        wall ahead of the nose, the room left behind the next flight's edge
        on its centre line (and the map's), and what the body needs."""
        got = self._scan_cut
        prior = next((p for k, p in plan_flights(plan) if k == flight_seg), None)
        if got is None or prior is None:
            return ""
        from stair_align import BODY_LENGTH_M, MIN_STANDOFF_M   # numpy, lazily (stairs_alignment)
        before, cut, ahead = got
        room, room_map = landing_room_m(cut, prior), landing_room_m(before, prior)
        need = MIN_STANDOFF_M + BODY_LENGTH_M / 2 + 0.02
        parts = []
        if ahead is not None:
            parts.append(f"it sees a wall {ahead:.2f} m ahead of the nose")
        if room is not None:
            parts.append(f"that leaves {room:.2f} m deep behind {prior.label}'s edge on its centre line"
                         + (f" (the map's landing: {room_map:.2f} m)" if room_map is not None else ""))
        parts.append(f"the body needs {need:.2f} m there ({MIN_STANDOFF_M:.2f} m standoff + half its length + "
                     "margin)")
        if room is not None and room >= need:
            parts.append("so the depth is enough -- what does not fit is the reason before the dashes")
        elif room is not None:
            parts.append(f"so the landing is {need - room:.2f} m too shallow for any line-up")
        return ": " + "; ".join(parts)

    # --- which walker answers -------------------------------------------------------

    def _sub(self) -> Any:
        c = self.controller
        return c if c is not None and getattr(c, "engaged", False) else None

    @property
    def engaged(self) -> bool:
        return self._engaged or self._sub() is not None

    @property
    def on_flight(self) -> bool:
        sub = self._sub()
        if sub is not None:
            return bool(sub.on_flight)
        return self._on_flight or self.left_on_flight

    @property
    def left_on_flight(self) -> bool:
        c = self.controller
        return bool(Nav2StairsTraversal.left_on_flight.fget(self)) or bool(
            c is not None and getattr(c, "left_on_flight", False))

    @property
    def estop_deferred(self) -> bool:
        sub = self._sub()
        if sub is not None:
            return bool(sub.estop_deferred)
        return bool(Nav2StairsTraversal.estop_deferred.fget(self))

    @property
    def held_on_flight(self) -> bool:
        sub = self._sub()
        if sub is not None:
            return bool(getattr(sub, "held_on_flight", False))
        return self._held_by_estop

    def request_stop(self, trigger: str) -> StopDecision:
        sub = self._sub()
        if sub is not None:
            if trigger in ("take_control", "stop_mission") and self._release_pending is None and self._engaged:
                self._release_pending = trigger
            return sub.request_stop(trigger)
        if not self._engaged and self.controller is not None and getattr(self.controller, "left_on_flight", False):
            return self.controller.request_stop(trigger)
        return super().request_stop(trigger)

    async def hold_now(self) -> None:
        sub = self._sub()
        if sub is not None:
            await sub.hold_now()
            return
        await super().hold_now()

    async def cut_motors_now(self) -> None:
        await self.hold_now()

    async def cut(self) -> None:
        sub = self._sub()
        if sub is not None:
            await sub.cut()

    async def stop_and_settle(self, trigger: str, timeout_s: Optional[float] = None) -> bool:
        sub = self._sub()
        if sub is not None:
            return await sub.stop_and_settle(trigger, timeout_s)
        return await super().stop_and_settle(trigger, timeout_s)

    def budget_s(self) -> float:
        sub = self._sub()
        if sub is not None:
            return float(sub.budget_s())
        return super().budget_s()

    def publish_state(self) -> None:
        sub = self._sub()
        if sub is not None:
            sub.publish_state()
            return
        super().publish_state()

    def state_refusal(self, target: str) -> Optional[str]:
        c = self.controller
        if c is not None:
            why = c.state_refusal(target)
            if why is not None:
                return why
        return super().state_refusal(target)

    def state_dict(self) -> Optional[dict]:
        sub = self._sub()
        if sub is not None:
            d = sub.state_dict()
            if d is not None:
                d = dict(d)
                d["walker"] = "controller"
                d["fallbacks"] = list(self.fallbacks)
                d["alignment"] = self.alignment_note or d.get("alignment")
            return d
        return super().state_dict()

    def _walker_now(self) -> str:
        return "nav2"

    def _fallback(self, line: str) -> None:
        logger.error("STAIRS (hybrid) FALLBACK: %s", line)
        self.fallbacks.append(line)
        self._changed()

    # --- the flights -----------------------------------------------------------------

    def _landing_arrive_m(self):
        """The controller walks the flights (its walk-on), Nav2 a fallback
        flight (its step-off): every landing must line up from either. A
        landing the controller cannot stop on refuses the staircase; one only
        Nav2's step-off cannot stop on leaves that flight without its Nav2
        fallback (_walk_flight_segment)."""
        c = self.controller
        base = super()._landing_arrive_m()

        def arrivals(window):
            own = c.landing_arrivals(window) if c is not None else ()
            if isinstance(own, str):
                return own
            nav = base(window)
            return tuple(own) + (() if isinstance(nav, str) else tuple(nav))
        return arrivals

    async def _walk_flight_segment(self, plan: StairsPlan, goals: List[StairsGoal], roles: List[str], i: int,
                                   may_continue: Callable[[], bool]) -> Optional[int]:
        """The controller walks the flight starting at goals[i]; returns the
        goal to go on from (past the flight's goals and its step-off). On a
        CannotStartFlight: None (walked with Nav2 goals, reported)."""
        c = self.controller
        if c is None or self._deferred_estop:
            return None
        if not may_continue():
            raise StairsStopped("stop", self._where(goals[i], True, plan), f"before {goals[i].label}")
        seg = goals[i].segment
        segs = _segments(plan)
        n_flight = sum(1 for k, _s, _e in segs[:seg + 1] if k == "flight")
        start_pose = self._start_pose_for(plan, seg)
        standoff = self._aligned_standoff(plan, seg)
        self._sub_active = True
        self.phase = "flight"
        try:
            # STAIRS_GAIT (rl, 0.0.50) on this flight and after it: the
            # landing's Nav2 goals walk in it too (_with_gait), so the flight's
            # level gait is RL as well -- no switch between a staircase's parts.
            await c.traverse(plan, only_segment=seg, fallback_ok=True, start_pose=start_pose, standoff_m=standoff,
                             level_gait=STAIRS_GAIT)
        except CannotStartFlight as exc:
            if not may_continue() or self._deferred_estop or c.on_flight:
                # Never decided with a stop pending or off level ground.
                raise StairsStopped("stop", self._where(goals[i], True, plan), str(exc)) from None
            if self._lost():
                # NOT LOCALISED: Nav2 goals would only be refused. Level
                # ground at the foot: refused there, standing.
                raise RuntimeError(f"flight {n_flight}: refused -- the controller could not start ({exc}), and the "
                                   "robot is not localised on the map, so a Nav2 walk would be refused too; standing "
                                   "on level ground") from None
            window = getattr(self, "_windows", {}).get(seg + 1)
            why = self._step_off_for(window) if window is not None else None
            if isinstance(why, str):
                # Nav2's step-off cannot stop on the landing this flight leads
                # to: no fallback. Still on level ground at the foot.
                raise RuntimeError(f"flight {n_flight}: the controller could not start ({exc}), and a Nav2 walk "
                                   f"cannot stop on the landing after it: {why}") from None
            self._fallback(f"flight {n_flight}: the controller could not start ({exc}) -- walked with Nav2 goals")
            return None
        except StairsStopped as stopped:
            end = getattr(c, "flight_end", None)
            if (stopped.where == "landing" and not c.on_flight and end is not None and end.plan is plan
                    and end.segment == seg):
                # The controller finished this flight onto the landing past
                # it: a walk that could go on from there (RESUME ON A
                # LANDING). Stopped before getting onto it, the landing
                # marked before it still stands.
                self._mark_landing(goals, roles, self._past_flight(goals, roles, i, seg))
            last = not any(k == "flight" for k, _s, _e in segs[seg + 1:])
            if (last and stopped.where != "flight" and self._needs_switch(plan) and plan.direction == "up"
                    and not c.on_flight):
                # Stopped (an E-Stop cut, a Stop mission, a take-over) on level
                # ground past the top: the robot IS on the end floor, so the
                # floor follows it -- nav, zones and the saved pose left on the
                # start floor would put every later goal in the wrong frame.
                # The swap moves nothing.
                why = await self._switch_after_estop(plan)
                raise StairsStopped(stopped.trigger, "landing", stopped.detail + (
                    "; floor switched" if why is None else
                    f"; floor NOT switched ({why}) -- the robot is on floor {plan.end_floor}: set its floor and "
                    "position (SET_FLOOR with its position) before it walks")) from None
            raise
        finally:
            self._sub_active = False
            self._aligned = None
            self._on_flight = False
            self._changed()
        return self._past_flight(goals, roles, i, seg)

    @staticmethod
    def _past_flight(goals: List[StairsGoal], roles: List[str], i: int, seg: int) -> int:
        """The goal after the flight starting at goals[i] and its step-off."""
        j = i
        while j < len(goals) and goals[j].kind == "flight" and goals[j].segment == seg:
            j += 1
        if j < len(goals) and roles[j] == "step_off":
            j += 1
        return j

    def _aligned_standoff(self, plan: StairsPlan, seg: int) -> Optional[float]:
        """The standoff the line-up before this flight chose (the controller's
        entry and climb checks start from it), or None. The line-up is the
        last one (cleared after every flight), in whichever frame it ran --
        the top of a descent lines up in the upper floor's -- and the
        standoff is a distance, the same in both."""
        aligned = self._aligned
        if aligned is None:
            return None
        return getattr(aligned[0], "standoff_m", None)

    def _start_pose_for(self, plan: StairsPlan, seg: int):
        """Where the robot stands in the plan's frame: relative to the edge it
        was just lined up on (a detected edge moves the centre line with it),
        else the live pose (lost: odometry, NOT LOCALISED)."""
        here = self._alignment_pose()
        if here is None:
            return None
        aligned = self._aligned
        if aligned is None:
            return here
        result, prior = aligned
        s, e = _segments(plan)[seg][1:]
        face = _heading(s, e)
        if math.hypot(prior.edge_xy[0] - s[0], prior.edge_xy[1] - s[1]) > 1e-6:
            return here
        return carry(here, result.target, (s[0], s[1], face))

    # --- level ground ----------------------------------------------------------------

    async def _execute_alignment(self, prims, walk, may_continue: Callable[[], bool]) -> None:
        c = self.controller
        if c is None:
            await super()._execute_alignment(prims, walk, may_continue)
            return
        try:
            # On level ground at a flight's foot: the line-up drives in
            # STAIRS_GAIT (switched into standing if the robot is in
            # another), so the flight starts in it with no switch.
            await c.drive_in(STAIRS_GAIT)
            await c.run_primitives(prims, should_stop=lambda: None if may_continue() else "stop")
        except LineUpBlocked:
            # BLOCKED: something in the way, not a dead drive -- the line-up
            # re-plans from where the robot stands (stairs_alignment).
            raise
        except RuntimeError as exc:
            # Level ground, the controller's drive would not move the robot
            # (refused, or no turn in TURN_TIMEOUT_S): the line-up's moves as
            # Nav2 goals instead -- the loop's re-check still decides.
            if not may_continue() or self._deferred_estop:
                raise AlignmentStopped("stop") from None
            if self._lost():
                # NOT LOCALISED: Nav2 goals would only be refused. A move
                # that ended short is re-planned with the controller's own
                # primitives (the line-up's tries); anything else refuses,
                # standing on level ground.
                if isinstance(exc, LineUpMoveFailed):
                    raise
                raise AlignmentRefused(f"line-up: the controller's drive failed ({exc}), and the robot is not "
                                       "localised on the map, so Nav2 goals would be refused -- standing on level "
                                       "ground") from None
            self._fallback(f"line-up: the controller's drive did not move the robot ({exc}) -- its moves as Nav2 "
                           "goals")
            await super()._execute_alignment(prims, walk, may_continue)

    def _landing_line_up_space(self, plan: StairsPlan, landing: int):
        """The landing's space for its line-up: cut to the depth the top-out
        measured when it ended against the far side (NOT LOCALISED)."""
        space = super()._landing_line_up_space(plan, landing)
        if self._lost():
            space = self._cut_by_live_scan(plan, landing, space)
        c = self.controller
        end = getattr(c, "flight_end", None) if c is not None else None
        if end is None or not end.blocked or end.plan is not plan or end.segment != landing - 1:
            return space
        here = self._alignment_pose()
        if here is None:
            return space
        space, depth = landing_depth_cut(plan, landing, space, here)
        if depth is not None:
            self._landing_depth = depth
            logger.warning("stairs (hybrid): landing %d measured %.2f m deep past the flight's top (the robot "
                           "stopped against its far side) -- lining up inside that", landing + 1, depth)
        return space

    async def _align_on_level(self, plan: StairsPlan, flight_seg: int, walk, may_continue: Callable[[], bool],
                              landing: Optional[int]) -> None:
        self._landing_depth = None
        self._line_up_scan = None
        self._scan_cut = None
        if landing is not None and self._lost():
            # LIVE SCAN: a scan taken standing here, before the space is built.
            self._line_up_scan = await self._fresh_local_scan(landing)
        try:
            await super()._align_on_level(plan, flight_seg, walk, may_continue, landing)
        except RuntimeError as exc:
            seen = self._line_up_scan is not None and landing is not None
            if seen:
                exc = RuntimeError(f"{exc} -- in the free space the live lidar left on landing {landing + 1}"
                                   + self._scan_refusal_note(plan, flight_seg))
            if self._landing_depth is None or landing is None:
                if seen:
                    raise exc from None
                raise
            raise RuntimeError(f"{exc} -- landing {landing + 1} measured {self._landing_depth:.2f} m deep where "
                               "the robot stopped against its far side") from None
        finally:
            self._landing_depth = None
            self._line_up_scan = None
            self._scan_cut = None

    async def _level_goal_fallback(self, goal: StairsGoal, reason: Optional[str],
                                   may_continue: Callable[[], bool]) -> bool:
        c = self.controller
        base = (reason or "").split(":", 1)[0]
        if (c is None or base not in LEVEL_FALLBACK_REASONS or self._deferred_estop or self._on_flight
                or not may_continue()):
            return False
        here = self._pose()
        if here is None:
            return False
        # Never blind (2026-12-12): every sweep -- the turn to face the goal,
        # the straight, the final turn -- checked against the free space of
        # where the robot is. Not inside it: refused, and the robot stays
        # standing where Nav2 left it, on level ground.
        space = self._level_space(self._plan, goal) if self._plan is not None else "no plan"
        if isinstance(space, str) or space is None:
            self._fallback(f"{goal.label}: Nav2 ended {reason}, and the controller's walk is refused: {space}")
            return False
        prims = primitives_to(here, (goal.x, goal.y, goal.yaw), space)
        if prims is None:
            self._fallback(f"{goal.label}: Nav2 ended {reason}, and the controller's turn-and-straight walk to it "
                           "does not fit the free space -- refused, standing on level ground")
            return False
        self._fallback(f"{goal.label}: Nav2 ended {reason} -- reached with the controller's turn and straight walk")
        try:
            await c.drive_in(STAIRS_GAIT)
            await c.run_primitives(prims, should_stop=lambda: None if may_continue() else "stop")
        except AlignmentStopped:
            raise StairsStopped("stop", "entry" if goal.kind == "align" else "landing",
                                f"stopped walking to {goal.label}") from None
        except RuntimeError as exc:
            raise RuntimeError(f"{goal.label}: Nav2 ended {reason}, and the controller's walk failed: {exc}") from None
        return True


def _init_live_scan(walk: HybridStairsTraversal, local_scan: Optional[Callable[[], Any]]) -> None:
    """LIVE SCAN's state, for __init__ and build_hybrid_stairs (which skips it)."""
    walk._local_scan = local_scan
    walk._line_up_scan = None
    walk._local_scan_warned = False
    # (the space before the cut, after it, the wall ahead of the nose) for a
    # refusal's numbers, while a landing's line-up runs.
    walk._scan_cut = None


def build_hybrid_stairs(config, *, controller, adapter=None, persist=None, localised=None, local_scan=None,
                        **nav2_kwargs) -> Optional[HybridStairsTraversal]:
    """The hybrid walk over `controller` (stairs_wiring.build_stairs_controller),
    or None with STAIRS_ENABLED off. Its state guard replaces both walkers'.
    `localised`: nav_localised's value (NOT LOCALISED). `local_scan`: the nav
    relay's newest local scan with its age, or None (NavLink.local_scan;
    stairs_wiring.local_scan_source) -- LIVE SCAN."""
    from stairs_nav2 import build_nav2_stairs
    if not getattr(config, "stairs_enabled", False) or controller is None:
        return None
    plain = build_nav2_stairs(config, adapter=adapter, **nav2_kwargs)
    if plain is None:
        return None
    hybrid = HybridStairsTraversal.__new__(HybridStairsTraversal)
    hybrid.__dict__.update(plain.__dict__)
    hybrid.controller = controller
    hybrid._sub_active = False
    hybrid._persist = persist
    hybrid._localised = localised
    hybrid._landing_depth = None
    _init_live_scan(hybrid, local_scan)
    # One voice for both walkers' help calls (the executor prefetches into it).
    hybrid._voice = getattr(controller, "voice", None) or getattr(hybrid, "_voice", None)
    if adapter is not None:
        adapter.state_guard = hybrid.state_refusal
    logger.warning("STAIRS_MODE=hybrid: Nav2 goals on level ground, the stairs controller on every flight, a line-up "
                   "before each; fallbacks only on level ground")
    return hybrid


__all__ = ["HybridStairsTraversal", "LEVEL_FALLBACK_REASONS", "build_hybrid_stairs"]
