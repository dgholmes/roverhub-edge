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


class Escape:
    """What to do after a steering failure: a backward step and/or a skip.

    update() is called every supervisor tick with the link's latest
    SteeringFailureReport (None before any). It returns (vx, skip): vx is
    the backward step to send this tick or None (drive as usual), skip says
    to ask the relay to cut the wait short now."""

    def __init__(self) -> None:
        self._handled_at: Optional[float] = None
        self._until: Optional[float] = None
        self._failure_at: Optional[float] = None
        self.reset()

    def reset(self) -> None:
        """A new goal: no step in progress, counters zeroed. A failure already
        reported is not acted on again."""
        self._until = None
        self.failures = 0           # steering failures seen this goal
        self.with_room = 0          # ... with room to turn: the wait kept
        self.steps = 0              # backward steps out
        self.skips = 0              # waits skipped
        self.cut_short = 0          # steps stopped early: rear not clear / Nav2 back

    @property
    def stepping(self) -> bool:
        return self._until is not None

    def update(self, report, now: float, rear_clear: bool,
               nav_resumed_at: Optional[float] = None) -> Tuple[Optional[float], bool]:
        """`nav_resumed_at`: when Nav2's latest fresh velocity sample was
        captured, if any; one newer than the failure means it is steering
        again and the step gives way."""
        skip = False
        if (report is not None and report.captured_at != self._handled_at
                and now - report.captured_at > FAILURE_FRESH_S):
            self._handled_at = report.captured_at          # old news: not ours
        if report is not None and report.captured_at != self._handled_at:
            self._handled_at = report.captured_at
            self.failures += 1
            if not report.boxed_in:
                self.with_room += 1
            elif rear_clear and self._until is None:
                self._until, self._failure_at = now + ESCAPE_S, report.captured_at
                self.steps += 1
            elif self._until is None:
                skip = True
        if self._until is not None:
            resumed = nav_resumed_at is not None and nav_resumed_at > self._failure_at
            if now < self._until and rear_clear and not resumed:
                return -REVERSE_STEP_MPS, skip
            if now < self._until:
                self.cut_short += 1
            self._until = None
            skip = not resumed
        if skip:
            self.skips += 1
        return None, skip

    def summary(self) -> Optional[str]:
        if not self.failures:
            return None
        return (f"steering found no move {self.failures} time(s): {self.steps} backward step(s) "
                f"out ({self.cut_short} cut short), {self.skips} wait(s) skipped, "
                f"{self.with_room} with room to turn (waited)")
