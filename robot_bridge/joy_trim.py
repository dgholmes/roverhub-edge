"""Closed-loop trim on /joy while Nav2 drives: the curve's stick, nudged until
the robot's own odometry shows the speed Nav2 asked for.

WHY
---
JoyDriver turns a velocity into stick deflection through the open-loop curves
in joy_mapping, measured on 2026-10-30 at about the robot's 80 % speed setting.
A person with the remote closes that loop with their eyes; Nav2 cannot. Measured
on rover-jetson, 2026-11-11: the curves have a dead zone (forward below stick
0.3 gives nothing useful, 0.3 -> 0.07 m/s; turn 0.3 -> 0.18 rad/s), so a
rotate-to-heading at 0.1 rad/s got the floor's 0.18, and with the robot's speed
% elsewhere the same stick gave far less -- the real speed differed from the
asked one in both directions and nothing measured it. So while Nav2 drives,
each axis it uses (forward vx, turn wz; vy stays 0 under Nav2) gets a trim
learnt from the robot's foot odometry. Manual DRIVE never comes here: the
operator closes that loop.

THE LAW, per axis, once per NavSupervisor tick (JOY_HZ)
--------------------------------------------------------
    target 0          stick 0 and the trim reset: nothing here can move an axis
                      that was asked to stand still. A full stop never reaches
                      this module at all -- JoyDriver rests on STOPPED first.
    sign change       the trim reset: a trim learnt turning left says nothing
                      about turning right.
    fresh measurement trim += RATE / max(|target|, floor speed) * (target - measured) * dt
                      bounded |trim| <= TRIM_CAP, and clamped so the stick stays
                      between the curve's floor and top: the trim can never
                      wind up where the stick cannot follow (the anti-windup).
    held back         the trim at its cap pushing on, and the robot still under
                      HELD_FRACTION of the target for HELD_S: something it cannot
                      overcome holds it. The trim decays (TRIM_DECAY_S) and stops
                      integrating until the robot moves again.
    stale / missing   frozen for TRIM_HOLD_S, then decays (TRIM_DECAY_S): never
                      an integrator running on old data.
    stick             sign * clamp(|curve stick + trim|, curve floor, curve top)

The target is the command JoyDriver was handed: Nav2's /cmd_vel after its
collision monitor, after the relay child's --max-speed clamp and after the
supervisor's speed cap -- what actually goes to the robot, never Nav2's
unclamped wish. A collision monitor that zeroes the command makes the target 0,
so a robot it holds back never winds the trim up.

Why the error is divided by the target. A fixed gain fast enough to pull a weak
plant (0.15 x the curve) up to 0.1 rad/s in ~1.5 s rings on TURN_CURVE's steep
0.4 -> 0.5 stretch (0.27 -> 0.63 rad/s) at the curve's own speed: in simulation
with a 0.3 s lag plus 0.1 s delay, a gain of 2.5 stick per rad/s per second
left the trim swinging 0.08 stick (~0.3 rad/s) at a 0.5 rad/s target after 4 s.
Relative error gives slow targets a high gain -- where the dead zone lives and
where the nominal plant sits clamped at the floor anyway -- and fast targets a
low one: the same simulation settles every target 0.3..0.8 rad/s to under
0.01 stick, and the weak plant to within 20 % in ~1.4 s. The floor speed stops
a tiny target from making the gain unbounded.

Why the stick never goes under the curve's floor. Below it the robot does
nothing useful (measured 2026-10-30), so a trim that took the stick there would
stop the robot, the error would push it back, and the loop would hunt between
standing and the floor's speed. An asked speed under the floor's gets the floor,
as it did open loop: 0.18 rad/s, 0.07 m/s.

Pure functions and plain state, no I/O and no clock: JoyDriver passes dt and
the measurement, so all of it is testable without ROS or a robot.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from joy_mapping import FORWARD_CURVE, TURN_CURVE, stick_for

# -- limits and gains (2026-11-11; to be tuned on the robot) -----------------

# The most stick a trim may add or take away. 0.3 is the curves' own floor, so
# even a full negative trim can at most centre an axis, never reverse it (and
# the floor clamp below stops it short of that).
TRIM_CAP = 0.3

# How fast the trim moves, in stick per second at 100 % relative error. Turn is
# set by the acceptance case: a 0.1 rad/s turn on a robot doing 0.15 x the curve
# reaches 20 % of target in ~1.4 s. Forward is slower (no acceptance case, and a
# body moving forward has the most to bump into); start here and tune.
TURN_TRIM_RATE = 0.45
FORWARD_TRIM_RATE = 0.3

# A measurement older than this is not the robot's speed now: the loop goes
# open (trim frozen, then decayed). /odom arrives at ~44 Hz and the relay
# child reports it at ODOM_REPORT_HZ, so 0.3 s is several missed reports.
MEASUREMENT_STALE_S = 0.3

# How long a trim is held unchanged when the measurement goes stale, before it
# starts to decay: a dropout of a report or two should not throw away a trim
# that was right a moment ago.
TRIM_HOLD_S = 0.5

# The time constant a trim decays toward 0 with -- after TRIM_HOLD_S stale, or
# while the robot is held back. One second: a few strides.
TRIM_DECAY_S = 1.0

# "Held back": the trim pinned at its cap (or the stick at the curve's top) and
# still pushing, while the robot does under HELD_FRACTION of the target, for
# HELD_S. Measured speed, not error alone, tells "cannot overcome" (not moving)
# from "needs more than the cap" (moving, short): the second keeps its trim.
HELD_S = 1.5
HELD_FRACTION = 0.25

# The longest step the integrator takes. JoyDriver passes the time since the
# last closed-loop frame; a tick delayed by a walk switch or a busy loop must
# not integrate seconds of error at once.
MAX_STEP_S = 0.2

# -- turning while walking (2026-11-23) --------------------------------------
# While Nav2 walks the robot forward, its controller corrects heading with
# small yaw rates that change sign every few ticks. Lifting each one to the
# turn floor (stick 0.3 = 0.18 rad/s) and trimming against odometry's yaw
# rate -- mostly the gait's own sway while walking -- turned every correction
# into a full turn and walked straight routes as a zigzag (Pictlab, 48-87 deg
# of heading change per metre; turn error 0.39-0.43 rad/s, trim pinned at the
# cap). So while walking a turn under WALK_TURN_ON_RADPS is no turn, a turn
# once started holds until under WALK_TURN_OFF_RADPS (so a request hovering at
# the threshold does not flicker), and a walking turn is the curve's open-loop
# stick, untrimmed. On is half the floor's speed: a request closer to 0 than
# to what the robot would do is 0. A turn in place keeps the floor and trim.
WALK_TURN_ON_RADPS = 0.09
WALK_TURN_OFF_RADPS = 0.05

# -- the last centimetres before an obstacle (2026-11-23) ---------------------
# While Nav2 drives, a forward request under this is no step at all, instead
# of being lifted to the 0.07 m/s floor. It replaces the collision monitor's
# touch_zone stop box, which froze the robot -- turning included -- nose to a
# pillar at a Pictlab waypoint until an operator took over (nav2_quad.yaml).
# The monitor's approach asks for gap / time_before_collision (1.2 s), so the
# robot stops stepping with the body still 0.055 x 1.2 = 0.066 m short of the
# obstacle, more than its worst coast from the floor speed, 0.07 m/s x 0.891 s
# = 0.062 m (nav_stack/tests/test_footprint_and_zones.py pins this). The cost:
# a request of 0.055-0.07 is still lifted to the floor, and one under it is
# dropped wherever it comes from -- the slow zone's x0.4 makes that any ask
# under 0.14 m/s there; the summary counts the ticks so a walk shows it.
NAV_FORWARD_MIN_MPS = 0.055
# ...and once stopped, stepping starts again only at the floor's own speed.
# In the slow zone MPPI's ~0.1-0.15 m/s asks land either side of 0.055 after
# the x0.4, and without this the speed flicked between 0 and the floor every
# few ticks (Pictlab, 2026-11-23: up to 113 dropped ticks in one walk). A stop
# from the approach is unchanged: it ends stepping under the minimum.
NAV_FORWARD_RESUME_MPS = 0.07


@dataclass(frozen=True)
class Measured:
    """The robot's body velocity as measured, and how old it is."""

    vx: float
    wz: float
    age_s: float


def fresh(measured) -> Optional[Measured]:
    """`measured` (anything with vx, wz and age_s) if it is fit to close a loop
    on now, else None: missing, older than MEASUREMENT_STALE_S, dated in the
    future, or not finite."""
    if measured is None:
        return None
    try:
        vx, wz, age = float(measured.vx), float(measured.wz), float(measured.age_s)
    except (AttributeError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (vx, wz, age)):
        return None
    if not 0.0 <= age <= MEASUREMENT_STALE_S:
        return None
    return Measured(vx, wz, age)


# Float slack for "at the cap" and "at the top": a trim clamped to the top
# lands there only to rounding.
_EPS = 1e-9


def _sign(x: float) -> int:
    return (x > 0) - (x < 0)


class AxisTrim:
    """One axis's trim and the state its rules need."""

    def __init__(self, name: str, curve: tuple[tuple[float, float], ...], rate: float) -> None:
        self.name = name
        self.curve = curve
        self.rate = rate
        self.floor_stick, self.floor_speed = curve[0]
        self.top_stick = curve[-1][0]
        self.reset()

    def reset(self) -> None:
        self.trim = 0.0
        self.sign = 0
        self.held = False
        self.held_for = 0.0
        self.stale_for = 0.0

    def _decay(self, dt: float) -> None:
        self.trim *= math.exp(-dt / TRIM_DECAY_S)

    def step(self, target: float, measured: Optional[float], dt: float) -> float:
        """The stick for `target` this tick, `measured` None when there is no
        fresh measurement. `dt` is seconds since the previous step (bounded)."""
        sign = _sign(target)
        if sign == 0:
            self.reset()
            return 0.0
        if sign != self.sign:
            self.reset()
            self.sign = sign
        dt = min(max(dt, 0.0), MAX_STEP_S)
        base = stick_for(target, self.curve)

        # The trims that keep the stick within [floor, top] for this target.
        low, high = sorted((sign * self.floor_stick - base, sign * self.top_stick - base))
        if measured is None:
            self.held_for = 0.0
            self.stale_for += dt
            if self.stale_for > TRIM_HOLD_S:
                self._decay(dt)
        else:
            self.stale_for = 0.0
            error = target - measured
            pushing = error * sign > 0          # the robot is short of the target
            magnitude = sign * (base + self.trim)
            moving = measured * sign >= HELD_FRACTION * abs(target)
            pinned = pushing and self.trim * sign > 0 and (
                abs(self.trim) >= TRIM_CAP - _EPS or magnitude >= self.top_stick - _EPS)
            if self.held and moving:
                self.held = False
            if pinned and not moving:
                self.held_for += dt
                if self.held_for >= HELD_S:
                    self.held = True
            else:
                self.held_for = 0.0
            if self.held:
                self._decay(dt)
            else:
                gain = self.rate / max(abs(target), self.floor_speed)
                trim = self.trim + gain * error * dt
                # Anti-windup: past the curve's top more stick does nothing,
                # and under its floor less stick stops the robot, so the trim
                # is clamped where the stick has to stop, not just at the cap.
                self.trim = max(-TRIM_CAP, low, min(TRIM_CAP, high, trim))

        magnitude = min(max(sign * (base + self.trim), self.floor_stick), self.top_stick)
        return sign * magnitude


class _AxisStats:
    def __init__(self) -> None:
        self.error_sum = 0.0
        self.samples = 0
        self.max_trim = 0.0


class ClosedLoop:
    """Both axes Nav2 drives, and the per-goal tracking numbers.

    `sticks()` is one tick. `reset()` drops the trims (a rest, a stop, a lost
    link); `end_goal()` drops everything and returns the goal's summary line."""

    def __init__(self) -> None:
        self.forward = AxisTrim("forward", FORWARD_CURVE, FORWARD_TRIM_RATE)
        self.turn = AxisTrim("turn", TURN_CURVE, TURN_TRIM_RATE)
        # The sign of the turn under way while walking, 0 for none.
        self._walk_turn_sign = 0
        # Whether the last tick stepped forward (see NAV_FORWARD_RESUME_MPS).
        self._stepping = False
        self._new_stats()

    def _new_stats(self) -> None:
        self._stats = {"forward": _AxisStats(), "turn": _AxisStats()}
        self._ticks = 0
        self._stale_ticks = 0
        self._walk_turn_held = 0
        self._forward_dropped = 0

    def reset(self) -> None:
        self.forward.reset()
        self.turn.reset()
        self._walk_turn_sign = 0
        self._stepping = False

    def _walking_turn(self, wz: float) -> float:
        """The turn stick while walking forward: hysteresis on |wz|, the
        curve's open-loop stick, no trim (see WALK_TURN_ON_RADPS)."""
        self.turn.reset()
        sign = (wz > 0) - (wz < 0)
        if self._walk_turn_sign and sign == self._walk_turn_sign and abs(wz) >= WALK_TURN_OFF_RADPS:
            pass                                   # carrying on with a turn
        elif abs(wz) >= WALK_TURN_ON_RADPS:
            self._walk_turn_sign = sign            # starting one (or reversing)
        else:
            self._walk_turn_sign = 0
            self._walk_turn_held += 1
            return 0.0
        return stick_for(wz, TURN_CURVE)

    def sticks(self, vx: float, wz: float, measured: Optional[Measured], dt: float) -> tuple[float, float]:
        """(forward stick, turn stick) for target (vx, wz)."""
        self._ticks += 1
        if measured is None:
            self._stale_ticks += 1
        # Stepping stops under NAV_FORWARD_MIN_MPS and starts again only at
        # NAV_FORWARD_RESUME_MPS: no flicker for an ask hovering between.
        needed = NAV_FORWARD_MIN_MPS if self._stepping else NAV_FORWARD_RESUME_MPS
        if 0.0 < abs(vx) < needed:
            vx = 0.0
            self._forward_dropped += 1
        self._stepping = vx != 0.0
        forward = self.forward.step(vx, None if measured is None else measured.vx, dt)
        walking = vx != 0.0
        if walking:
            turn = self._walking_turn(wz)
            turn_target = wz if turn != 0.0 else 0.0
        else:
            self._walk_turn_sign = 0
            turn = self.turn.step(wz, None if measured is None else measured.wz, dt)
            turn_target = wz
        for axis, target, got in ((self.forward, vx, None if measured is None else measured.vx),
                                  (self.turn, turn_target, None if measured is None else measured.wz)):
            stats = self._stats[axis.name]
            stats.max_trim = max(stats.max_trim, abs(axis.trim))
            # Only while the axis is asked to move: a forward error during an
            # in-place turn is gait sway, not tracking.
            if got is not None and target != 0.0:
                stats.error_sum += abs(target - got)
                stats.samples += 1
        return forward, turn

    def end_goal(self) -> Optional[str]:
        """Reset everything; the goal's summary, or None if the loop never ran."""
        summary = self.summary() if self._ticks else None
        self.reset()
        self._new_stats()
        return summary

    def summary(self) -> str:
        parts = []
        for name, unit in (("forward", "m/s"), ("turn", "rad/s")):
            stats = self._stats[name]
            mean = (f"{stats.error_sum / stats.samples:.3f} {unit} over {stats.samples} ticks"
                    if stats.samples else "not asked to move")
            parts.append(f"{name} mean |error| {mean}, max |trim| {stats.max_trim:.2f}")
        parts.append(f"turn held at 0 while walking on {self._walk_turn_held} ticks")
        parts.append(f"forward under {NAV_FORWARD_MIN_MPS} m/s dropped on {self._forward_dropped} ticks")
        return (f"{'; '.join(parts)}; measurement stale on {self._stale_ticks} of "
                f"{self._ticks} ticks")
