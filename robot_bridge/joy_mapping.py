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
slow end can be measured: see the comment on STRAFE_CURVE.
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
# walking. Under 0.3 is unmeasured too: the bridge had never sent it walking.
# joy_trim scales linearly to 0 below the first point instead of lifting.
WALK_TURN_CURVE = ((0.30, 0.37), (0.35, 0.46), (0.40, 0.49), (0.45, 0.63), (0.6, 0.78), (0.8, 1.04))
# Sideways. From 0.7 up, the 2026-10-30 points, kept so the console's full
# stick (FULL_STICK_STRAFE_MPS 0.32) still reaches 1.0. They are NOT the robot's
# speeds at Nav2's 80 %: the 2026-11-24 sweep measured 0.7 -> 0.30 / 0.25 m/s
# (left / right) up to 1.0 -> 0.49 / 0.42, right 11-19 % weaker
# (docs/research-notes/_inbox/2026-11-24-sideways-sweep-80pct.log). Below 0.7,
# added 2026-11-24, the vy values are LOOKUP KEYS for the console's slow-end
# sweep (src/liveops/strafeSweep.ts) -- 0.025 / 0.05 / 0.07 / 0.085 m/s reach
# sticks 0.5 / 0.55 / 0.6 / 0.65 exactly -- not measured speeds. Nav2 sends no
# sideways (vy 0, DiffDrive), so nothing else reaches below 0.7. Replace the
# whole curve, per side, once the slow end is measured.
STRAFE_CURVE = ((0.5, 0.025), (0.55, 0.05), (0.6, 0.07), (0.65, 0.085), (0.7, 0.10), (0.9, 0.27), (1.0, 0.32))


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
