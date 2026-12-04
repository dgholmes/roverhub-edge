"""Small turns in place go to the nearest speed the robot can do (2026-12-04).

The booth, goal 36: near the goal MPPI's small heading corrections arrived as
turns in place (its forward ask dropped under NAV_FORWARD_MIN_MPS), each was
lifted to the turn curve's 0.18 rad/s floor, and the robot twitched on the
spot until the operator cancelled. joy_trim.IN_PLACE_TURN_ON_RADPS explains.
"""
import pytest

from joy_mapping import JOY_HZ, TURN_CURVE
from joy_trim import (IN_PLACE_TURN_OFF_RADPS, IN_PLACE_TURN_ON_RADPS, NAV_FORWARD_MIN_MPS,
                      SMALL_TURN_PERSIST_S, ClosedLoop, Measured)

DT = 1.0 / JOY_HZ
FLOOR_STICK, FLOOR_SPEED = TURN_CURVE[0]


def _still():
    return Measured(vx=0.0, wz=0.0, age_s=0.0)


def test_the_thresholds_come_from_the_robots_own_curve():
    assert IN_PLACE_TURN_ON_RADPS == pytest.approx(FLOOR_SPEED / 2)
    assert IN_PLACE_TURN_OFF_RADPS == pytest.approx(FLOOR_SPEED / 3)
    assert IN_PLACE_TURN_OFF_RADPS < IN_PLACE_TURN_ON_RADPS < FLOOR_SPEED


def test_a_twitch_of_small_alternating_asks_never_turns_the_robot():
    loop = ClosedLoop()
    n = round(10 * JOY_HZ)
    for i in range(n):
        wz = 0.05 if (i // 5) % 2 == 0 else -0.05        # MPPI dithering at the goal
        _, turn = loop.sticks(0.0, wz, _still(), DT)
        assert turn == 0.0
    assert f"held at 0 on {n} ticks" in loop.summary()


def test_a_dropped_creep_with_a_small_turn_stands_still():
    # The goal-36 case: the forward ask under the minimum is dropped, so the
    # tick is a turn in place -- and a small turn with it is no turn.
    loop = ClosedLoop()
    _, turn = loop.sticks(NAV_FORWARD_MIN_MPS / 2, 0.06, _still(), DT)
    assert turn == 0.0


def test_a_real_turn_in_place_is_unchanged():
    loop = ClosedLoop()
    _, turn = loop.sticks(0.0, IN_PLACE_TURN_ON_RADPS, None, DT)
    assert turn == FLOOR_STICK
    _, turn = loop.sticks(0.0, -0.5, None, DT)
    assert turn < 0


def test_a_turn_going_on_keeps_going_down_to_the_off_threshold():
    loop = ClosedLoop()
    assert loop.sticks(0.0, 0.3, None, DT)[1] > 0
    assert loop.sticks(0.0, (IN_PLACE_TURN_ON_RADPS + IN_PLACE_TURN_OFF_RADPS) / 2, None, DT)[1] == FLOOR_STICK
    assert loop.sticks(0.0, IN_PLACE_TURN_OFF_RADPS * 0.9, None, DT)[1] == 0.0
    # ...and the other way is a new turn, held like any small ask.
    loop.sticks(0.0, 0.3, None, DT)
    assert loop.sticks(0.0, -IN_PLACE_TURN_OFF_RADPS * 1.1, None, DT)[1] == 0.0


def test_a_steady_small_ask_turns_after_it_persists():
    # MPPI aligning slowly and steadily to the goal's yaw must get there.
    loop = ClosedLoop()
    ticks = round(SMALL_TURN_PERSIST_S * JOY_HZ)
    sticks = [loop.sticks(0.0, 0.05, _still(), DT)[1] for _ in range(ticks + 2)]
    assert sticks[0] == 0.0 and sticks[ticks - 2] == 0.0
    assert sticks[-1] >= FLOOR_STICK                     # the floor, trimmed up: it is not turning


def test_a_stop_or_a_walk_forgets_a_held_ask():
    loop = ClosedLoop()
    ticks = round(SMALL_TURN_PERSIST_S * JOY_HZ)
    for _ in range(ticks - 2):
        loop.sticks(0.0, 0.05, _still(), DT)
    loop.sticks(0.0, 0.0, _still(), DT)                 # a tick of no turn
    assert loop.sticks(0.0, 0.05, _still(), DT)[1] == 0.0
    for _ in range(ticks - 2):
        loop.sticks(0.0, 0.05, _still(), DT)
    loop.sticks(0.3, 0.05, Measured(vx=0.3, wz=0.0, age_s=0.0), DT)   # walking
    assert loop.sticks(0.0, 0.05, _still(), DT)[1] == 0.0
