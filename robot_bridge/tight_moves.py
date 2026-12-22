"""Sideways and backward steps: only to get out of a tight spot (2026-12-07).

Both come from Nav2's tight-space controller, FollowPathTight (tight_spot.py),
the only one allowed a sideways (NAV_STRAFE) or backward (NAV_REVERSE) speed.
The bridge decides what of them reaches the robot.

SIDEWAYS. On at the booth, 2026-12-04, MPPI walked crabwise -- "the sideways
steps looked drunk" -- and NAV_STRAFE went off. Off, the robot wedged in a
0.50-0.64 m gap in the office on 2026-12-07 15:57 and walked 0.0 m on four
goals, where one sidestep would have freed it. So a sideways ask goes through
only as a sidestep out of a wedge, never as a way of walking:
  * the tight controller is walking (the relay's latest `controller` line);
  * the robot is not walking forward: |vx| under tight_spot.TIGHT_WALKING_MPS,
    the same "not walking" that put it in the tight controller;
  * at most SIDESTEP_BUDGET_S of sideways per tight spot (counted while it is
    sent; a new tight spot -- the controller back to normal and tight again --
    gets a new budget). At the measured 0.09-0.25 m/s that is 0.27-0.75 m: a
    body width and more, enough to clear a corner, too little to crab down a
    corridor.
Anything else is sent with vy 0: forward and turning as asked.

BACKWARD. With NAV_REVERSE on since 2026-11-24, the tight controller asks for
reverse of 0.003-0.12 m/s, mostly under 0.05. The robot does not step
backwards that slowly: across every trace, stick 0.3 backwards (what joy_trim
sent for 0.055-0.09) moved it in a third of samples at -0.009 m/s mean, while
stick ~0.4 moved it every time at 0.21-0.23 m/s. So a backward ask is either
the robot's real backward step, REVERSE_STEP_MPS, or nothing:
  * the tight controller is walking;
  * the ask is a real one: at least REVERSE_ASK_MIN_MPS backwards, held for
    REVERSE_PERSIST_S -- MPPI dithering round zero is not a request to back up;
  * the rear is clear: the relay's latest `rear` line, fresh within
    REAR_FRESH_S, says no lethal cell of the local costmap lies in the box
    behind the body (tight_spot.REAR_CLEAR_M). Stopping from backwards 0.30 m/s
    took 0.62-1.15 s and 0.11-0.17 m (2026-11-24, supervised); from 0.22 less.
    The box re-reads every decide tick (0.2 s, 0.044 m at the step);
  * a leg speed cap, if any, allows the step.
Otherwise a backward ask is held at 0: it would not have moved the robot,
and now the trace says so. What the rear box cannot see is said in
tight_spot.REAR_CLEAR_M.

Pure Python, no ROS: nav_supervisor feeds it each tick.
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

from tight_spot import TIGHT_WALKING_MPS

SIDESTEP_BUDGET_S = 3.0
REVERSE_STEP_MPS = 0.22
REVERSE_ASK_MIN_MPS = 0.02
REVERSE_PERSIST_S = 0.5
REAR_FRESH_S = 1.0


class TightMoves:
    """filter() each tick's (vx, vy) after the caps; counts for the goal's line."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """A new goal."""
        self._was_tight = False
        self._sidestep_used_s = 0.0
        self._reverse_since: Optional[float] = None
        self._last_t: Optional[float] = None
        self.sidesteps = 0
        self.sideways_held = 0
        self.reverse_steps = 0
        self.reverse_held = 0

    def filter(self, vx: float, vy: float, now: float, tight: bool,
               rear_clear: bool, leg_cap: Optional[float] = None) -> "tuple[float, float]":
        """(vx, vy) to send. `tight`: the tight controller walks now.
        `rear_clear`: a fresh `rear` line said clear (the caller checks age)."""
        dt = 0.0 if self._last_t is None else max(0.0, min(now - self._last_t, 0.5))
        self._last_t = now
        if tight and not self._was_tight:
            self._sidestep_used_s = 0.0   # a new tight spot, a new budget
        self._was_tight = tight

        if vy != 0.0:
            if tight and abs(vx) < TIGHT_WALKING_MPS and self._sidestep_used_s < SIDESTEP_BUDGET_S:
                self._sidestep_used_s += dt
                self.sidesteps += 1
            else:
                vy = 0.0
                self.sideways_held += 1

        if vx < 0.0:
            if -vx >= REVERSE_ASK_MIN_MPS:
                if self._reverse_since is None:
                    self._reverse_since = now
            else:
                self._reverse_since = None
            held_long = self._reverse_since is not None and now - self._reverse_since >= REVERSE_PERSIST_S
            cap_ok = leg_cap is None or leg_cap >= REVERSE_STEP_MPS
            if tight and held_long and rear_clear and cap_ok:
                vx = -REVERSE_STEP_MPS
                self.reverse_steps += 1
            else:
                vx = 0.0
                self.reverse_held += 1
        else:
            self._reverse_since = None
        return vx, vy

    def summary(self) -> Optional[str]:
        if not (self.sidesteps or self.sideways_held or self.reverse_steps or self.reverse_held):
            return None
        return (f"sidestep sent on {self.sidesteps} ticks, sideways held at 0 on {self.sideways_held}; "
                f"backward step ({REVERSE_STEP_MPS} m/s) on {self.reverse_steps} ticks, "
                f"backward ask held at 0 on {self.reverse_held}")


# -- stepping out when the steering finds no move (2026-12-07) --------------------------
#
# MPPI reports "Optimizer fail to compute path" when every move it samples
# touches something, and Nav2's tree then waits 5 s before planning again
# (tight_spot.py, "when the steering finds no move"). Boxed in, nothing in
# that wait changes: the office walk of 2026-12-07 17:21 failed 5 times in a
# row 0.21 m from a desk, 21.6 s without a command. So, boxed in:
#   * rear clear: one backward step of ESCAPE_S at REVERSE_STEP_MPS, then ask
#     the relay to skip the wait, so the plan starts from the new spot;
#   * rear not clear: skip the wait at once (MPPI starts again fresh, and the
#     tree's six rounds then end the goal for the bridge's stuck handling
#     rather than after 30 s of standing).
# With room to turn the wait stays: then the likeliest cause is a person in
# front, and the wait is there for them.
# ESCAPE_S: 0.6 s at 0.22 m/s is ~0.13 m, plus the measured 0.11-0.17 m coast
# from a faster backward step, 0.30 m: inside REAR_CLEAR_M (0.35 m). The rear
# is re-read every tick and the step stops the moment it is not clear.
ESCAPE_S = 0.6
# A failure older than this when first seen (one from before the goal, or a
# tick that came late) is not acted on.
FAILURE_FRESH_S = 1.0
# THE QUICK RETRY (2026-12-22; OFF unless NAV_QUICK_RETRY=true -- a policy
# to try, not a defect fixed; with it off a failure with room to turn keeps
# the 5 s wait, as before). With room to turn, ONE failure used to cost
# the tree's whole 5 s wait: in the 17:45 mission 38 s of 102 s with a goal
# was standing still, 7 of the 11 stops a single failure followed by ~4.5 s
# of nothing. Nav2's own default tree retries a failed follow at once -- after
# clearing the local costmap, which this tree does not do -- and waits only
# when that fails too; this retries without the clear, QUICK_RETRY_S after the
# failure: the measured stop (0.74-0.89 s) plus a local costmap update or two
# (5 Hz), so the plan starts from a robot that stands and a map that has seen
# where it stopped. A failure within REPEAT_S of the one before is the real
# thing -- a person, a box -- and keeps the full wait, as before.
QUICK_RETRY_S = 1.5
REPEAT_S = 10.0
# Never two skips closer than this. On 2026-12-22 16:55:08 the robot was boxed
# in with something behind: seven failures in 0.7 s, every wait skipped, the
# tree's six rounds gone and the goal failed in under a second (17:48:04 the
# same). A skip that changed nothing is not asked for again: the next
# failure inside the gap gets the wait.
SKIP_GAP_S = 2.0
# The backward step never starts while Nav2's ask is still falling: a failure
# at 0.3-0.5 m/s is followed by up to 0.5 s of the velocity smoother ramping
# down (longer for a turn), and a -0.22 m/s step sent into that would be a
# reversal on a robot still walking forward. The step starts on the first
# tick with no moving ask (the same "quiet" that "steering again" needs) AND
# the robot measured standing, with the rear clear at THAT moment. A zero ask
# is not a stop: at 45.9 s of the 17:45 mission the ask was 0.000 and the
# robot still measured 0.454 m/s. Standing is the foot odometry, fresh, under
# STEP_STILL_MPS / STEP_STILL_RADPS (parked it reads within ~0.01 m/s); a
# missing or stale measurement is a robot still moving. A robot not quiet and
# standing after STEP_WAIT_S gets no step, only the skip: the ask's tail (up
# to 0.5 s) and the measured stop (0.74-0.89 s) fit in it with room.
STEP_WAIT_S = 2.0
STEP_STILL_MPS = 0.05
STEP_STILL_RADPS = 0.1


def standing_still(velocity, stale_s: float) -> bool:
    """Whether a measured body velocity (NavLink.body_velocity: vx, vy, wz,
    age_s; None when never reported) says the robot stands, now."""
    if velocity is None or not velocity.age_s <= stale_s:
        return False
    return (abs(velocity.vx) < STEP_STILL_MPS and abs(velocity.vy) < STEP_STILL_MPS
            and abs(velocity.wz) < STEP_STILL_RADPS)


class Escape:
    """What to do after a steering failure: a backward step and/or a skip.

    update() is called every supervisor tick with the link's latest
    SteeringFailureReport (None before any). It returns (vx, skip): vx is
    the backward step to send this tick or None (drive as usual), skip says
    to ask the relay to cut the wait short now."""

    def __init__(self, quick_retry: bool = False) -> None:
        self._quick_retry = quick_retry
        self._handled_at: Optional[float] = None
        self._until: Optional[float] = None
        self._failure_at: Optional[float] = None
        # Kept across goals: a new goal from the same spot is the same spot.
        self._last_failure_at: Optional[float] = None
        self._last_skip_at: Optional[float] = None
        self.reset()

    def reset(self) -> None:
        """A new goal: no step in progress, counters zeroed. A failure already
        reported is not acted on again."""
        self._until = None
        self._step_due: Optional[float] = None      # a step waiting for Nav2's ask to go quiet
        self._retry_at: Optional[float] = None
        self._quiet = False
        self.failures = 0           # steering failures seen this goal
        self.with_room = 0          # ... with room to turn, a repeat: the wait kept
        self.quick = 0              # ... with room to turn, the first: retried quickly
        self.steps = 0              # backward steps out
        self.no_step = 0            # steps not taken: never quiet and standing in time
        self.skips = 0              # waits skipped
        self.kept = 0               # skips not asked: too soon after the last
        self.cut_short = 0          # steps stopped early: rear not clear / Nav2 back

    @property
    def stepping(self) -> bool:
        return self._until is not None

    def update(self, report, now: float, rear_clear: bool,
               nav_resumed_at: Optional[float] = None, standing: bool = True) -> Tuple[Optional[float], bool]:
        """`standing`: the robot is measured standing still (standing_still);
        a step waiting to start waits for it.
        `nav_resumed_at`: when Nav2's latest fresh MOVING velocity sample
        was captured, if any (None: nothing fresh, or a zero). Nav2 is
        steering again when one is newer than the failure AND it had gone
        quiet in between. Without the second half the velocity smoother's
        falling tail counted: it ramps the last ask down for up to 0.5 s
        after the abort (max_decel 1.0, longer for a turn), so a failure at
        walking speed always "resumed" -- 2026-12-22 16:57, six steps out,
        five cut short on the first tick, one wait skipped. The step itself
        waits for that quiet before it starts (STEP_WAIT_S)."""
        skip = False
        if (report is not None and report.captured_at != self._handled_at
                and now - report.captured_at > FAILURE_FRESH_S):
            self._handled_at = report.captured_at          # old news: not ours
        if report is not None and report.captured_at != self._handled_at:
            self._handled_at = report.captured_at
            self.failures += 1
            repeat = (self._last_failure_at is not None
                      and report.captured_at - self._last_failure_at < REPEAT_S)
            self._last_failure_at = report.captured_at
            self._retry_at = None
            idle = self._until is None and self._step_due is None
            if idle:
                self._failure_at, self._quiet = report.captured_at, False
            if not report.boxed_in:
                if repeat or not self._quick_retry:
                    self.with_room += 1
                elif idle:
                    self._retry_at = report.captured_at + QUICK_RETRY_S
            elif rear_clear and idle:
                self._step_due = report.captured_at
            elif idle:
                skip = True
        if nav_resumed_at is None:
            self._quiet = True
        resumed = (self._quiet and nav_resumed_at is not None and self._failure_at is not None
                   and nav_resumed_at > self._failure_at)
        if self._step_due is not None:
            if resumed:
                self._step_due = None                # Nav2 is steering again: nothing to do
            elif self._quiet and standing:
                self._step_due = None
                if rear_clear:
                    self._until = now + ESCAPE_S
                    self.steps += 1
                else:
                    skip = True                      # the rear closed while it slowed
            elif now - self._step_due > STEP_WAIT_S:
                self._step_due = None
                self.no_step += 1
                skip = True
        if self._retry_at is not None:
            if resumed:
                self._retry_at = None
            elif now >= self._retry_at:
                self._retry_at = None
                self.quick += 1
                skip = True
        if self._until is not None:
            if now < self._until and rear_clear and not resumed:
                return -REVERSE_STEP_MPS, self._ask(skip, now)
            if now < self._until:
                self.cut_short += 1
            self._until = None
            skip = not resumed
        return None, self._ask(skip, now)

    def _ask(self, skip: bool, now: float) -> bool:
        """The skip, unless one was asked less than SKIP_GAP_S ago."""
        if not skip:
            return False
        if self._last_skip_at is not None and now - self._last_skip_at < SKIP_GAP_S:
            self.kept += 1
            return False
        self._last_skip_at = now
        self.skips += 1
        return True

    def summary(self) -> Optional[str]:
        if not self.failures:
            return None
        return (f"steering found no move {self.failures} time(s): {self.steps} backward step(s) "
                f"out ({self.cut_short} cut short, {self.no_step} not taken), {self.skips} wait(s) skipped "
                f"({self.quick} a quick retry with room to turn, {self.kept} not asked so soon "
                f"after the last), {self.with_room} with room to turn (waited)")


# -- turnarounds: turn on the spot at the robot's pace, not MPPI's (2026-12-08) ------
#
# At a leg that starts facing away from its route, MPPI turned the robot on
# the spot at 0.06-0.15 rad/s -- though wz_max allowed 1.0 and the speed cap
# 0.4-0.5 -- and broke the turn with forward nudges of 0.1-0.17 m/s, each of
# which stopped it (a turn while walking is not lifted, joy_trim). The office
# walk of 2026-12-08 11:33 spent 24 s of 180 turning on the spot, 34-45 % of
# the turnaround legs; a 180 deg turn took 12-15 s. Its TwirlingCritic, there
# to stop the walk weaving, penalises turning rate, so a lazy turn wins.
#
# So at a TURNAROUND the bridge turns the robot itself, at SPIN_RADPS, with
# no forward speed, and hands back to MPPI for the last SPIN_EXIT_RAD:
#   * the forward controller is walking (in a tight spot the tight one does
#     what it must, slowly);
#   * Nav2 asks for a turn on the spot: |vx| under SPIN_ASK_MAX_VX, |wz| at
#     least SPIN_ASK_MIN_WZ;
#   * the route ahead (Nav2's plan, PATH_LOOKAHEAD_M along from the point
#     nearest the robot, at least PATH_MIN_AHEAD_M away) is SPIN_ENTER_RAD or
#     more off the heading, and Nav2 turns the short way to it -- or either
#     way when it is behind (SPIN_EITHER_WAY_RAD), where MPPI may have a
#     reason to go round the long way;
#   * there is TURN ROOM: nothing lethal in the local costmap within
#     tight_spot.TURN_ROOM_RADIUS_M, fresh within REAR_FRESH_S. Then the turn
#     cannot touch anything at any speed, and that is what replaces MPPI's
#     own check of the slower turn.
# It holds through MPPI's forward nudges, while Nav2 still turns the same way
# (|wz| at least SPIN_KEEP_MIN_WZ) and asks under SPIN_WALK_VX forward. Any
# of: the room closing, the tight controller, Nav2 stopping (a zero ask: the
# collision monitor, an abort), Nav2 turning the other way, or the route
# within SPIN_EXIT_RAD (or passed) -- hands straight back.
# SPIN_RADPS: TURN_CURVE has the robot at 0.27 rad/s on stick 0.4 and 0.63 on
# 0.5, nothing measured in between; 0.6 is the fast one, 180 deg in ~5 s.
# The ~0.3 s turn lag at 0.6 rad/s is ~10 deg, inside SPIN_EXIT_RAD.
SPIN_RADPS = 0.6
SPIN_ENTER_RAD = math.radians(60.0)
SPIN_EXIT_RAD = math.radians(25.0)
SPIN_EITHER_WAY_RAD = math.radians(135.0)
SPIN_ASK_MAX_VX = 0.05
SPIN_ASK_MIN_WZ = 0.05
SPIN_KEEP_MIN_WZ = 0.02
SPIN_WALK_VX = 0.25
PATH_LOOKAHEAD_M = 0.6
# Ticks further apart than this are separate declined spells.
DECLINE_GAP_S = 0.5
PATH_MIN_AHEAD_M = 0.4


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def path_heading_error(points, x: float, y: float, yaw: float,
                       lookahead_m: float = PATH_LOOKAHEAD_M,
                       min_ahead_m: float = PATH_MIN_AHEAD_M) -> Optional[float]:
    """The signed angle (rad, left positive) from heading `yaw` to the route
    ahead: the point `lookahead_m` along `points` from the one nearest (x, y).
    None when the route ahead is under `min_ahead_m` away (near its end) or
    there is no route."""
    pts = list(points or ())
    if len(pts) < 2:
        return None
    near = min(range(len(pts)), key=lambda i: (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2)
    target, walked = pts[near], 0.0
    for i in range(near + 1, len(pts)):
        walked += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        target = pts[i]
        if walked >= lookahead_m:
            break
    if math.hypot(target[0] - x, target[1] - y) < min_ahead_m:
        return None
    return _wrap(math.atan2(target[1] - y, target[0] - x) - yaw)


def _sign(v: float) -> int:
    return (v > 0) - (v < 0)


class Turnaround:
    """update() each tick with Nav2's ask, the route's heading error (None:
    unknown), the turn room and the controller; returns the turn rate to send
    with no linear speed, or None to drive as asked. Counts for the goal's
    line."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._sign = 0
        self._last_at: Optional[float] = None
        self.turns = 0
        self.seconds = 0.0
        # Declined turnarounds (2026-12-08, leg 4 of the 15:21 walk: Nav2
        # turned 175 degrees at 0.1-0.17 rad/s for 11 s and nothing said why
        # the bridge did not take over). Seconds per reason, for the goal's
        # line, so every site's case can be read from the log.
        self.declined: dict = {}
        self._declined_at: Optional[float] = None

    @property
    def turning(self) -> bool:
        return self._sign != 0

    def _remaining(self, error: float) -> float:
        """How far there is still to turn the way we turn, 0..2pi."""
        return (self._sign * error) % (2.0 * math.pi)

    def stop(self) -> None:
        self._sign = 0
        self._last_at = None

    def update(self, vx: float, wz: float, error: Optional[float], turn_room: bool,
               tight: bool, now: float) -> Optional[float]:
        if tight or not turn_room or error is None:
            if (self._sign == 0 and abs(vx) < SPIN_ASK_MAX_VX and abs(wz) >= SPIN_ASK_MIN_WZ
                    and (error is None or abs(error) >= SPIN_ENTER_RAD)):
                self._decline("tight controller" if tight else "no room to turn" if not turn_room
                              else "route ahead unknown", now)
            else:
                self._declined_at = None
            self.stop()
            return None
        self._declined_at = None
        if self._sign == 0:
            sign = _sign(wz)
            if not (abs(vx) < SPIN_ASK_MAX_VX and abs(wz) >= SPIN_ASK_MIN_WZ
                    and abs(error) >= SPIN_ENTER_RAD):
                return None
            if sign != _sign(error) and abs(error) < SPIN_EITHER_WAY_RAD:
                return None
            self._sign = sign
            self.turns += 1
        else:
            remaining = self._remaining(error)
            if (_sign(wz) != self._sign or abs(wz) < SPIN_KEEP_MIN_WZ or vx >= SPIN_WALK_VX
                    or remaining < SPIN_EXIT_RAD or remaining > 2.0 * math.pi - SPIN_EXIT_RAD):
                self.stop()
                return None
        if self._last_at is not None:
            self.seconds += now - self._last_at
        self._last_at = now
        return self._sign * SPIN_RADPS

    def _decline(self, reason: str, now: float) -> None:
        if self._declined_at is not None and 0.0 < now - self._declined_at <= DECLINE_GAP_S:
            self.declined[reason] = self.declined.get(reason, 0.0) + now - self._declined_at
        else:
            self.declined.setdefault(reason, 0.0)
        self._declined_at = now

    def summary(self) -> Optional[str]:
        parts = []
        if self.turns:
            parts.append(f"turned round on the spot at {SPIN_RADPS:.2f} rad/s {self.turns} time(s), "
                         f"{self.seconds:.1f} s")
        if self.declined:
            why = ", ".join(f"{reason} {secs:.1f} s" for reason, secs in
                            sorted(self.declined.items(), key=lambda kv: -kv[1]))
            parts.append(f"left Nav2 turning on the spot by itself: {why}")
        return "; ".join(parts) if parts else None
