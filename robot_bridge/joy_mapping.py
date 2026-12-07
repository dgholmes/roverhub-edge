"""Stick <-> speed mapping and the one safe /joy frame.

The robot's handheld remote publishes sensor_msgs/Joy on /joy; the bridge's
joy child process does the same. Frames are 8 axes and 11 buttons.

Axes we ever set:
    axes[0]  turn    (+ = left)
    axes[1]  forward (+) / back (-)
    axes[3]  strafe  (+ = left)

Everything else is fixed: axes 2 and 5 (the triggers) rest at +1.0, every other
axis is 0 and every button is 0. That matters because the remote's combos are
read off this same topic -- LB+B is emergency stop, RT+right is a jump, and so
on -- so a stray button or half-pressed trigger fires one on a real robot.
`joy_frame` is the only place a frame is built and `is_safe_frame` is the check
the child re-runs before publishing.

The curves are (stick, speed) pairs from 1 s peak measurements on 2026-10-30.
They are provisional, to be replaced by Task 6's calibration. The robot has a
dead zone, so each curve has a floor: a tiny request jumps to the first stick
rather than doing nothing. The turn stick never goes above 0.8 (higher is
unmeasured). STRAFE_CURVE's floor moved from 0.7 to 0.5 on 2026-11-24 so the
slow end can be measured: see the comment on STRAFE_CURVE. Nav2's sideways goes
through the measured per-side curves instead (STRAFE_LEFT_CURVE,
STRAFE_RIGHT_CURVE, `nav_strafe_stick`).
"""

JOY_HZ = 22.0  # the handheld remote's publish rate, and ours
JOY_AXES = 8
JOY_BUTTONS = 11
TURN_AXIS = 0
FORWARD_AXIS = 1
STRAFE_AXIS = 3
TRIGGER_AXES = (2, 5)

# (stick, speed) ascending. Forward m/s, turn rad/s, strafe m/s.
FORWARD_CURVE = ((0.3, 0.07), (0.4, 0.09), (0.5, 0.31), (0.6, 0.38), (0.8, 0.51), (1.0, 0.64))
TURN_CURVE = ((0.3, 0.18), (0.4, 0.27), (0.5, 0.63), (0.6, 0.78), (0.8, 1.04))
# The turn stick while walking forward turns the robot faster than the same
# stick in place. Measured from a rosbag of the Pictlab mission, 2026-11-24
# 10:36 on rover-jetson: walking 0.2-0.5 m/s, steady sticks, /odom yaw rate
# 0.15 s after the stick -- 0.30 -> 0.37 rad/s (n 135), 0.35 -> 0.46, 0.40 ->
# 0.49, 0.45 -> 0.63. The top two points are TURN_CURVE's, unmeasured while
# walking.
# The low end, measured 2026-12-07 on rover-jetson from the bridge's own
# per-goal walking turn response (two office missions and the walks between,
# ~2,800 samples): stick 0.02-0.1 (mean 0.06) -> -0.015 rad/s, 0.1-0.2 (mean
# 0.14) -> -0.002, 0.2-0.3 (mean 0.24) -> 0.16, 0.3-0.4 (mean 0.32) -> 0.37.
# So walking, a turn stick under ~0.15 turns the robot not at all, and the
# 0.24 point is the curve's first. Until then joy_trim scaled every ask under
# 0.37 rad/s linearly from stick 0, so a 0.15 rad/s correction went out as
# stick 0.12 and did nothing: the robot drifted up to 0.5 m off its plan
# until the error grew a turn it could do. joy_trim now starts that scale at
# WALK_TURN_ONSET_STICK (see walk_turn_stick).
WALK_TURN_CURVE = ((0.24, 0.16), (0.30, 0.37), (0.35, 0.46), (0.40, 0.49), (0.45, 0.63), (0.6, 0.78),
                   (0.8, 1.04))
# Backwards, the robot's slowest real step (2026-12-07, every trace on
# rover-jetson): stick 0.3 backwards moved it in a third of samples at
# -0.009 m/s mean; stick ~0.4 every time, at 0.21-0.23 m/s. Nav2's backward
# asks go out only as this step (tight_moves.py decides when), open loop.
REVERSE_STEP_STICK = 0.4
# The walking turn stick at which the robot starts to turn: the 0.1-0.2 band
# (mean 0.14) gave no turn, the 0.2-0.3 band (mean 0.24) 0.16 rad/s. Above
# it the response is taken as linear up to WALK_TURN_CURVE's first point.
WALK_TURN_ONSET_STICK = 0.15
# Sideways. From 0.7 up, the 2026-10-30 points, kept so the console's full
# stick (FULL_STICK_STRAFE_MPS 0.32) still reaches 1.0. They are NOT the robot's
# speeds at Nav2's 80 %: the 2026-11-24 sweep measured 0.7 -> 0.30 / 0.25 m/s
# (left / right) up to 1.0 -> 0.49 / 0.42, right 11-19 % weaker
# (docs/research-notes/_inbox/2026-11-24-sideways-sweep-80pct.log). Below 0.7,
# added 2026-11-24, the vy values are LOOKUP KEYS for the console's slow-end
# sweep (src/liveops/strafeSweep.ts) -- 0.025 / 0.05 / 0.07 / 0.085 m/s reach
# sticks 0.5 / 0.55 / 0.6 / 0.65 exactly -- not measured speeds. So this curve
# is manual DRIVE's, and the console's, and nothing else's: since 2026-11-24
# Nav2's sideways goes through the measured per-side curves below.
STRAFE_CURVE = ((0.5, 0.025), (0.55, 0.05), (0.6, 0.07), (0.65, 0.085), (0.7, 0.10), (0.9, 0.27), (1.0, 0.32))
# Sideways, per side, as the robot actually does it -- for Nav2's vy (MPPI's
# Omni mode; DiffDrive sends vy 0). Measured 2026-11-24 on rover-jetson, two
# supervised console sweeps: steady sideways speed from odometry over the last
# 1 s of 2 s holds (docs/research-notes/_inbox/
# 2026-11-24-sideways-curve-both-sides-80pct.log). Valid at speed ratio 80 only
# -- NAV_SPEED_RATIO's default (config.nav_speed_ratio), the % command_sender
# sets on the robot as a walk starts; the robot scales the stick by its own %,
# so a device set to another NAV_SPEED_RATIO walks sideways off these curves.
# The two sides differ: right is 3 % weaker at 0.5, 41-43 % weaker at 0.55-0.6
# and ~9 % weaker at the top. Both start at stick 0.5 (~0.09 m/s, slow enough
# to edge through a gap); below 0.5 is unmeasured (at another ratio, earlier,
# 0.5 did nothing), so 0.5 is the floor.
STRAFE_LEFT_CURVE = (
    (0.50, 0.090), (0.55, 0.187), (0.60, 0.261), (0.65, 0.278),
    (0.70, 0.320), (0.80, 0.372), (0.90, 0.424), (1.00, 0.480),
)
STRAFE_RIGHT_CURVE = (
    (0.50, 0.087), (0.55, 0.106), (0.60, 0.155), (0.65, 0.185),
    (0.70, 0.245), (0.80, 0.312), (0.90, 0.383), (1.00, 0.436),
)
# A Nav2 vy under this is no sidestep at all. Half the curves' 0.09 m/s floor:
# MPPI's sampled trajectories leave a few cm/s of vy noise on a forward walk,
# and lifting every such wobble to the floor stick would sidestep the robot at
# 0.09 m/s each time -- several times the ask, in either direction. Between
# this and the floor speed the ask is lifted to the floor stick (the dead-zone
# jump, as stick_for does); above the top speed it saturates at stick 1.0.
# 0.06, not half the floor (0.045), since 2026-11-24: the stop-short rule the
# forward drop is held to (drop x 1.2 s >= floor x worst stop) needs >= 0.059
# sideways -- 0.06 x 1.2 = 0.072 m >= 0.09 x 0.78 = 0.070 m (strafe.yaml).
NAV_STRAFE_MIN_MPS = 0.06


def stick_for(speed: float, curve: tuple[tuple[float, float], ...]) -> float:
    """Signed stick deflection that produces `speed` on `curve`.

    0 is exactly 0. Anything at or below the first point's speed gets the first
    stick (the dead-zone jump); above the last point it saturates at the last
    stick.
    """
    if speed == 0.0:
        return 0.0
    sign = 1.0 if speed > 0 else -1.0
    mag = abs(speed)
    if mag <= curve[0][1]:
        return sign * curve[0][0]
    for (s0, v0), (s1, v1) in zip(curve, curve[1:], strict=False):
        if mag <= v1:
            return sign * (s0 + (s1 - s0) * (mag - v0) / (v1 - v0))
    return sign * curve[-1][0]


def nav_strafe_stick(vy: float) -> float:
    """Signed strafe stick (+ = left) for a sideways speed Nav2 asked for, on
    the measured curve for that side: 0 under NAV_STRAFE_MIN_MPS (and for
    anything not a number), the floor stick 0.5 from there up to the side's
    floor speed, saturating at 1.0 above its top speed."""
    # No imports in this module (nav_stack's tests load it by path): NaN fails
    # vy == vy, and +-inf fails abs(vy) < inf.
    if not (vy == vy and abs(vy) < float("inf")) or abs(vy) < NAV_STRAFE_MIN_MPS:
        return 0.0
    return stick_for(vy, STRAFE_LEFT_CURVE if vy > 0 else STRAFE_RIGHT_CURVE)


def speed_on(stick: float, curve: tuple[tuple[float, float], ...]) -> float:
    """The speed `curve` gives for |stick| (the inverse of stick_for, unsigned):
    the floor's speed at or under the floor stick, the top's at or over the
    top. For reporting what a stick was expected to do."""
    mag = abs(stick)
    if mag <= curve[0][0]:
        return curve[0][1]
    for (s0, v0), (s1, v1) in zip(curve, curve[1:], strict=False):
        if mag <= s1:
            return v0 + (v1 - v0) * (mag - s0) / (s1 - s0)
    return curve[-1][1]


def _clamp(x: float) -> float:
    return max(-1.0, min(1.0, x))


def joy_frame(turn: float, forward: float, strafe: float) -> tuple[list[float], list[int]]:
    """The only constructor of /joy frames. Inputs are stick values."""
    axes = [0.0] * JOY_AXES
    for t in TRIGGER_AXES:
        axes[t] = 1.0
    axes[TURN_AXIS] = _clamp(turn)
    axes[FORWARD_AXIS] = _clamp(forward)
    axes[STRAFE_AXIS] = _clamp(strafe)
    return axes, [0] * JOY_BUTTONS


def is_safe_frame(axes: list[float], buttons: list[int]) -> bool:
    """True only for a frame `joy_frame` could have produced."""
    if len(axes) != JOY_AXES or len(buttons) != JOY_BUTTONS:
        return False
    if any(b != 0 for b in buttons):
        return False
    for i, a in enumerate(axes):
        if i in TRIGGER_AXES:
            if a != 1.0:
                return False
        elif i not in (TURN_AXIS, FORWARD_AXIS, STRAFE_AXIS):
            if a != 0.0:
                return False
        elif not -1.0 <= a <= 1.0:
            return False
    return True


REST_FRAME = joy_frame(0.0, 0.0, 0.0)
