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
each axis it uses (forward vx, turn wz) gets a trim learnt from the robot's
foot odometry. Sideways (vy, MPPI's Omni mode; 0 under DiffDrive) is not
trimmed: JoyDriver sends joy_mapping.nav_strafe_stick, the per-side curves
measured 2026-11-24, and this module only reports how the robot answered (see
"sideways" below). Manual DRIVE never comes here: the operator closes that
loop.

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
as it did open loop: 0.18 rad/s, 0.07 m/s. A turn while walking forward is
none of this: open loop, proportional, no floor (see "turning while walking").

Pure functions and plain state, no I/O and no clock: JoyDriver passes dt and
the measurement, so all of it is testable without ROS or a robot.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

from joy_mapping import (
    FORWARD_CURVE,
    REVERSE_STEP_STICK,
    STRAFE_LEFT_CURVE,
    STRAFE_RIGHT_CURVE,
    TURN_CURVE,
    WALK_TURN_CURVE,
    WALK_TURN_ONSET_STICK,
    nav_strafe_stick,
    speed_on,
    stick_for,
)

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

# -- turning while walking (2026-11-23, 2026-11-24) ---------------------------
# While Nav2 walks the robot forward, its controller corrects heading with
# small yaw rates. 2026-11-23: lifting each to the in-place floor and trimming
# against odometry's yaw rate (mostly gait sway while walking) zigzagged
# straight routes, so the trim went and a hysteresis (on 0.09, off 0.05 rad/s)
# came in -- still lifting every turn it let through to stick 0.3. 2026-11-24,
# a rosbag of the Pictlab mission: walking, stick 0.3 turns the robot 0.37
# rad/s, not the 0.18 it does in place, so Nav2's 0.14 became 0.36-0.41 --
# ~2.5x the ask -- and MPPI corrected back and forth at 0.28 Hz (36-102 deg of
# heading change per metre). So a walking turn is proportional: under
# WALK_TURN_DEADBAND_RADPS no turn, under WALK_TURN_CURVE's first speed the
# stick scales linearly to 0 (no lift), above it the curve; open loop, no trim.
# What sticks under 0.3 do walking is unmeasured (the bridge never sent one),
# so each goal's summary reports the response by stick band, measured
# WALK_TURN_LAG_S after the stick -- that is how the low end gets calibrated.
# A turn in place keeps TURN_CURVE, its floor and its trim.
WALK_TURN_DEADBAND_RADPS = 0.03
# Stick -> /odom yaw rate while walking, measured on the same rosbag.
WALK_TURN_LAG_S = 0.15
# The |stick| bands the summary reports, as (low, high); high None = no top.
WALK_TURN_BANDS = ((0.02, 0.1), (0.1, 0.2), (0.2, 0.3), (0.3, 0.4), (0.4, None))
# How much stick history is kept to pair a measurement with its stick.
_STICK_HISTORY_S = 1.0

# -- sideways (2026-11-24) -----------------------------------------------------
# Nav2's vy (MPPI's Omni mode) goes to the robot through the per-side curves
# measured 2026-11-24 at 80 % (joy_mapping.STRAFE_LEFT_CURVE /
# STRAFE_RIGHT_CURVE) -- steady speeds, from the last 1 s of 2 s holds of one
# stick. Whether they hold for a walk, where MPPI changes vy every tick and
# mixes it with forward and turn, is unmeasured, so each goal's summary reports
# the sideways response per side by stick band: the mean measured vy (foot
# odometry, signed so moving the way the stick asked is positive) against the
# curve's speed for the sticks sent. Not trimmed: no walk has shown it needs
# one, and right differs from left by up to 43 % -- a per-side curve, not a
# loop, is the fix that matches what was measured.
# The stick -> measured lag is WALK_TURN_LAG_S's, measured for yaw only (the
# same /joy -> foot odometry path); unmeasured for sideways.
SIDEWAYS_LAG_S = WALK_TURN_LAG_S
# The |stick| bands the summary reports, as (low, high); high None = no top.
# Nav2's strafe stick is 0 or 0.5-1.0 (nav_strafe_stick), so nothing under 0.5.
SIDEWAYS_BANDS = ((0.5, 0.6), (0.6, 0.7), (0.7, 0.8), (0.8, 0.9), (0.9, None))
_SIDES = (("left", STRAFE_LEFT_CURVE), ("right", STRAFE_RIGHT_CURVE))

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
# dropped wherever it comes from; the summary counts the ticks so a walk shows
# it. Until 2026-11-24 the collision monitor's slow zone multiplied every ask
# by 0.4 AFTER the controller, which put any ask under 0.14 m/s under this
# drop: in a Pictlab corridor MPPI asked ~0.1 m/s for 25 s, 397 of 556 ticks
# were dropped, and the robot stood until Nav2 reported no progress. The slow
# zone is now a speed CAP MPPI plans under (nav_stack/speed_cap.py: vx_max
# 0.5 -> 0.2 m/s while something is in the body's path), so its asks reach
# here unscaled and a ~0.1 m/s creep steps.
NAV_FORWARD_MIN_MPS = 0.055
# ...and once stopped, stepping starts again only at the floor's own speed.
# In the old slow zone MPPI's ~0.1-0.15 m/s asks landed either side of 0.055
# after the x0.4, and without this the speed flicked between 0 and the floor
# every few ticks (Pictlab, 2026-11-23: up to 113 dropped ticks in one walk).
# Under the cap that no longer happens to a steady ask, but MPPI can still ask
# anywhere in 0..0.2 m/s. A stop from the approach is unchanged: it ends
# stepping under the minimum.
NAV_FORWARD_RESUME_MPS = 0.07

# A backward ask at least this fast goes out as REVERSE_STEP_STICK; under it,
# nothing. tight_moves.REVERSE_STEP_MPS (0.22) is what it sends; the margin
# keeps rounding from dropping it.
REVERSE_STEP_MIN_MPS = 0.2

# -- small turns in place (2026-12-04) ----------------------------------------
# Standing still, the slowest turn the robot makes is TURN_CURVE's floor, 0.18
# rad/s, and every ask under it used to be lifted to it. Near a goal MPPI asks
# for small heading corrections -- and with its forward ask under
# NAV_FORWARD_MIN_MPS dropped, they arrive as turns in place -- so a 0.05 rad/s
# nudge became 0.18 (3.6x), MPPI corrected back, and the robot twitched on the
# spot. The booth, 2026-12-04, goal 36: 12.6 s of 38 turning in place, the
# forward ask dropped on 444 of 799 ticks, then the operator cancelled it.
# So a turn in place goes to the achievable speed NEAREST the ask: under half
# the floor that is standing still. Nothing here is site-specific -- both
# thresholds come from the robot's own measured curve, and move with it.
#   on   |wz| >= floor / 2                     a turn: the floor or the curve
#   off  a turn already going keeps going down to floor / 3 (no flicker)
#   held a smaller ask is 0 -- unless the SAME sign persists SMALL_TURN_PERSIST_S:
#        MPPI aligning slowly and steadily to the goal's yaw must still get
#        there; a twitch changes sign long before that.
IN_PLACE_TURN_ON_RADPS = TURN_CURVE[0][1] / 2
IN_PLACE_TURN_OFF_RADPS = TURN_CURVE[0][1] / 3
SMALL_TURN_PERSIST_S = 1.0


@dataclass(frozen=True)
class Measured:
    """The robot's body velocity as measured, and how old it is. `vy` (+ =
    left) is None when the measurement has none fit to report: it feeds only
    the sideways response, never a trim."""

    vx: float
    wz: float
    age_s: float
    vy: Optional[float] = None


def fresh(measured) -> Optional[Measured]:
    """`measured` (anything with vx, wz and age_s) if it is fit to close a loop
    on now, else None: missing, older than MEASUREMENT_STALE_S, dated in the
    future, or not finite. A missing or broken vy only leaves vy None: the
    loops close on vx and wz, and vy is only reported."""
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
    try:
        vy: Optional[float] = float(measured.vy)
    except (AttributeError, TypeError, ValueError):
        vy = None
    if vy is not None and not math.isfinite(vy):
        vy = None
    return Measured(vx, wz, age, vy)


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


def walk_turn_stick(wz: float) -> float:
    """The open-loop turn stick for `wz` while walking forward (see
    WALK_TURN_DEADBAND_RADPS): 0 in the deadband; under WALK_TURN_CURVE's
    first speed, linear from WALK_TURN_ONSET_STICK (where the robot starts
    to turn) at 0 rad/s to the curve's first stick -- the inverse of the
    measured response, so no ask is lost below the onset and none is lifted
    to a speed it did not ask for; the curve above it."""
    mag = abs(wz)
    if mag < WALK_TURN_DEADBAND_RADPS:
        return 0.0
    floor_stick, floor_speed = WALK_TURN_CURVE[0]
    if mag < floor_speed:
        frac = mag / floor_speed
        return _sign(wz) * (WALK_TURN_ONSET_STICK + (floor_stick - WALK_TURN_ONSET_STICK) * frac)
    return stick_for(wz, WALK_TURN_CURVE)


def _band_label(low: float, high: Optional[float]) -> str:
    return f"{low:g}+" if high is None else f"{low:g}-{high:g}"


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
        # Whether the last tick stepped forward (see NAV_FORWARD_RESUME_MPS).
        self._stepping = False
        self._reset_in_place()
        # The time since the last reset (the sum of the dts) and the sticks
        # sent in it, [(time, turn stick, walking forward, strafe stick)], to
        # pair a measured yaw rate or sideways speed with the stick a lag
        # before it.
        self._clock = 0.0
        self._history: deque[tuple[float, float, bool, float]] = deque()
        # Forward asks dropped under NAV_FORWARD_MIN_MPS since this loop was
        # made: never reset, so the run log can difference it per sample
        # (run_trace.py `fwd_dropped`). The per-goal count is _forward_dropped.
        self.forward_dropped_total = 0
        self._new_stats()

    def _new_stats(self) -> None:
        self._stats = {"forward": _AxisStats(), "turn": _AxisStats()}
        self._ticks = 0
        self._stale_ticks = 0
        self._walk_turn_held = 0
        self._small_turn_held = 0
        self._forward_dropped = 0
        # Per WALK_TURN_BANDS: [sum of |stick|, sum of measured wz * sign(stick), n].
        self._walk_response = [[0.0, 0.0, 0] for _ in WALK_TURN_BANDS]
        # Per side (_SIDES), per SIDEWAYS_BANDS: [sum of |stick|, sum of the
        # curve's speed for it, sum of measured vy * sign(stick), n].
        self._sideways_response = {
            side: [[0.0, 0.0, 0.0, 0] for _ in SIDEWAYS_BANDS] for side, _curve in _SIDES}

    def reset(self) -> None:
        self.forward.reset()
        self.turn.reset()
        self._stepping = False
        self._reset_in_place()
        # The dt after a reset is 0 (JoyDriver restarts its clock), so the
        # history's times no longer line up with the next tick's.
        self._clock = 0.0
        self._history.clear()

    def _reset_in_place(self) -> None:
        # The sign of the turn in place going on (0: none), and the sign and
        # age of a small ask being held (see SMALL_TURN_PERSIST_S).
        self._turning_sign = 0
        self._small_sign = 0
        self._small_for = 0.0

    def _in_place_turn(self, wz: float, dt: float) -> float:
        """The turn-in-place target for Nav2's `wz`: `wz` itself, or 0 for a
        small ask nearer standing still than the floor's speed (see
        IN_PLACE_TURN_ON_RADPS)."""
        sign, mag = _sign(wz), abs(wz)
        if sign == 0:
            self._reset_in_place()
            return 0.0
        if mag >= IN_PLACE_TURN_ON_RADPS or (sign == self._turning_sign and mag >= IN_PLACE_TURN_OFF_RADPS):
            self._turning_sign, self._small_sign, self._small_for = sign, 0, 0.0
            return wz
        if sign == self._small_sign:
            self._small_for += max(dt, 0.0)
        else:
            self._small_sign, self._small_for = sign, max(dt, 0.0)
        if self._small_for >= SMALL_TURN_PERSIST_S:
            self._turning_sign = sign
            return wz
        self._turning_sign = 0
        self._small_turn_held += 1
        return 0.0

    def _walking_turn(self, wz: float) -> float:
        """The turn stick while walking forward: walk_turn_stick, open loop,
        no trim."""
        self.turn.reset()
        self._reset_in_place()
        stick = walk_turn_stick(wz)
        if stick == 0.0:
            self._walk_turn_held += 1
        return stick

    def _sent_at(self, when: float) -> Optional[tuple[float, bool, float]]:
        """(turn stick, walking forward, strafe stick) of the frame in force at
        `when`, or None if the history does not reach back that far."""
        found = None
        for t, turn, walking, strafe in self._history:
            if t > when:
                break
            found = (turn, walking, strafe)
        return found

    def _record_walk_response(self, measured: Measured) -> None:
        """Pair a measured yaw rate with the walking turn stick sent
        WALK_TURN_LAG_S before the robot was measured, by |stick| band."""
        sent = self._sent_at(self._clock - measured.age_s - WALK_TURN_LAG_S)
        if sent is None:
            return
        stick, walking, _strafe = sent
        if not walking:
            return
        mag = abs(stick)
        for (low, high), acc in zip(WALK_TURN_BANDS, self._walk_response, strict=True):
            if mag >= low and (high is None or mag < high):
                acc[0] += mag
                acc[1] += measured.wz * _sign(stick)
                acc[2] += 1
                return

    def _record_sideways_response(self, measured: Measured) -> None:
        """Pair a measured sideways speed with the strafe stick sent
        SIDEWAYS_LAG_S before the robot was measured, by side and |stick|
        band."""
        if measured.vy is None:
            return
        sent = self._sent_at(self._clock - measured.age_s - SIDEWAYS_LAG_S)
        if sent is None:
            return
        strafe = sent[2]
        if strafe == 0.0:
            return
        side, curve = _SIDES[0] if strafe > 0 else _SIDES[1]
        mag = abs(strafe)
        for (low, high), acc in zip(SIDEWAYS_BANDS, self._sideways_response[side], strict=True):
            if mag >= low and (high is None or mag < high):
                acc[0] += mag
                acc[1] += speed_on(mag, curve)
                acc[2] += measured.vy * _sign(strafe)
                acc[3] += 1
                return

    def sticks(self, vx: float, wz: float, measured: Optional[Measured], dt: float,
               vy: float = 0.0) -> tuple[float, float]:
        """(forward stick, turn stick) for target (vx, wz). `vy` is the
        sideways target: its stick is JoyDriver's (nav_strafe_stick), but a
        sidestep is walking for the turn stick and is reported here."""
        self._ticks += 1
        self._clock += max(dt, 0.0)
        if measured is None:
            self._stale_ticks += 1
        # Stepping stops under NAV_FORWARD_MIN_MPS and starts again only at
        # NAV_FORWARD_RESUME_MPS: no flicker for an ask hovering between.
        needed = NAV_FORWARD_MIN_MPS if self._stepping else NAV_FORWARD_RESUME_MPS
        if 0.0 < abs(vx) < needed:
            vx = 0.0
            self._forward_dropped += 1
            self.forward_dropped_total += 1
        self._stepping = vx != 0.0
        if vx < 0.0:
            # Backwards is one step, the robot's slowest real one, open loop:
            # a trim would take it under the stick where the robot steps at
            # all (joy_mapping.REVERSE_STEP_STICK). tight_moves sends only
            # that step or nothing; a smaller ask reaching here is nothing.
            self.forward.reset()
            forward = -REVERSE_STEP_STICK if -vx >= REVERSE_STEP_MIN_MPS else 0.0
        else:
            forward = self.forward.step(vx, None if measured is None else measured.vx, dt)
        strafe = nav_strafe_stick(vy)
        walking = vx != 0.0
        # A sidestep is walking too, for the turn stick (2026-11-24): MPPI's
        # Omni mode corrects heading with small yaw rates while it steps
        # sideways, and the in-place path would lift each to TURN_CURVE's
        # floor and trim it against the gait's yaw sway -- the 2026-11-23
        # zigzag. How the robot turns while stepping sideways is unmeasured;
        # WALK_TURN_CURVE (measured walking forward) asks for less turn than
        # the in-place floor would, never more. Only forward walking feeds the
        # walking turn response, which calibrates that curve.
        if walking or strafe != 0.0:
            turn = self._walking_turn(wz)
            turn_target = wz if turn != 0.0 else 0.0
            if measured is not None and walking:
                self._record_walk_response(measured)
        else:
            wz = self._in_place_turn(wz, dt)
            turn = self.turn.step(wz, None if measured is None else measured.wz, dt)
            turn_target = wz
        if measured is not None:
            self._record_sideways_response(measured)
        self._history.append((self._clock, turn, walking, strafe))
        while len(self._history) > 1 and self._history[1][0] <= self._clock - _STICK_HISTORY_S:
            self._history.popleft()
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
        parts.append(f"small turn in place (under {IN_PLACE_TURN_ON_RADPS:.2f} rad/s) held at 0 "
                     f"on {self._small_turn_held} ticks")
        parts.append(f"forward under {NAV_FORWARD_MIN_MPS} m/s dropped on {self._forward_dropped} ticks")
        parts.append(f"measurement stale on {self._stale_ticks} of {self._ticks} ticks")
        parts.append(self.walk_response())
        parts.append(self.sideways_response())
        return "; ".join(parts)

    def walk_response(self) -> str:
        """The walking turn response this goal, by |stick| band: the mean yaw
        rate measured WALK_TURN_LAG_S after a stick in the band, signed so that
        turning the way the stick asked is positive. Bands never sent are left
        out."""
        bands = []
        for (low, high), (stick_sum, wz_sum, n) in zip(WALK_TURN_BANDS, self._walk_response, strict=True):
            if n:
                bands.append(f"stick {_band_label(low, high)} (mean {stick_sum / n:.2f}) -> "
                             f"{wz_sum / n:.2f} rad/s (n {n})")
        return "walking turn response: " + (", ".join(bands) if bands else "none measured")

    def sideways_response(self) -> str:
        """The sideways response this goal, per side and |stick| band: the
        mean sideways speed measured SIDEWAYS_LAG_S after a strafe stick in
        the band, signed so that moving the way the stick asked is positive,
        against the mean speed the side's curve gives for those sticks. Bands
        never sent are left out; "none measured" when no strafe was sent (or
        nothing measured it)."""
        bands = []
        for side, _curve in _SIDES:
            for (low, high), (stick_sum, curve_sum, vy_sum, n) in zip(
                    SIDEWAYS_BANDS, self._sideways_response[side], strict=True):
                if n:
                    bands.append(f"{side} stick {_band_label(low, high)} (mean {stick_sum / n:.2f}, "
                                 f"curve {curve_sum / n:.2f}) -> {vy_sum / n:.2f} m/s (n {n})")
        return "sideways response: " + (", ".join(bands) if bands else "none measured")
