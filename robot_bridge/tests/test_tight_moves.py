"""Sideways and backward steps only to get out of a tight spot (2026-12-07):
tight_moves.TightMoves, the rear box, the `rear` line, and the supervisor and
joy_trim ends of it."""
import math

import pytest

import nav_relay_process as relay
from joy_mapping import REVERSE_STEP_STICK
from joy_trim import ClosedLoop
from nav_link import CmdVel, ControllerReport, RearReport
from test_nav_link import Clock, make, settle
from test_nav_supervisor import rig  # noqa: F401 -- the fixture
from tight_moves import (REAR_FRESH_S, REVERSE_ASK_MIN_MPS, REVERSE_PERSIST_S, REVERSE_STEP_MPS,
                         SIDESTEP_BUDGET_S, TightMoves)
from tight_spot import (FOLLOW_PATH, FOLLOW_PATH_TIGHT, LETHAL, REAR_BOX, REAR_CLEAR_M,
                        TIGHT_WALKING_MPS, LocalGrid, rear_line)

DT = 0.05


def _run(m, vx, vy, seconds, t0=0.0, tight=True, rear=True, cap=None):
    out, t = None, t0
    for _ in range(int(round(seconds / DT)) + 1):
        out = m.filter(vx, vy, t, tight, rear, cap)
        t += DT
    return out, t


# --- sideways ------------------------------------------------------------------------


def test_a_sidestep_in_a_tight_spot_goes_through():
    m = TightMoves()
    assert m.filter(0.0, 0.15, 0.0, True, False) == (0.0, 0.15)


def test_sideways_while_walking_forward_is_crabbing_and_held():
    m = TightMoves()
    assert m.filter(TIGHT_WALKING_MPS, 0.15, 0.0, True, False) == (TIGHT_WALKING_MPS, 0.0)
    assert m.filter(0.3, -0.1, 0.1, True, False) == (0.3, 0.0)


def test_sideways_outside_the_tight_controller_is_held():
    m = TightMoves()
    assert m.filter(0.0, 0.15, 0.0, False, True) == (0.0, 0.0)


def test_the_sidestep_budget_runs_out_and_a_new_tight_spot_renews_it():
    m = TightMoves()
    (_, vy), t = _run(m, 0.0, 0.15, SIDESTEP_BUDGET_S - 0.1)
    assert vy == 0.15
    (_, vy), t = _run(m, 0.0, 0.15, 0.5, t0=t)
    assert vy == 0.0                                          # spent: no crab down a corridor
    m.filter(0.3, 0.0, t, False, True)                        # back to the normal controller
    assert m.filter(0.0, 0.15, t + DT, True, True) == (0.0, 0.15)


# --- backward ------------------------------------------------------------------------


def test_a_held_backward_ask_with_a_clear_rear_is_the_real_step():
    m = TightMoves()
    (vx, _), t = _run(m, -0.05, 0.0, REVERSE_PERSIST_S - 0.1)
    assert vx == 0.0                                          # not held long enough yet
    (vx, _), _ = _run(m, -0.05, 0.0, 0.2, t0=t)
    assert vx == -REVERSE_STEP_MPS


@pytest.mark.parametrize("tight, rear, cap", [
    (False, True, None),       # the normal controller never backs up
    (True, False, None),       # something behind, or no fresh answer
    (True, True, 0.15),        # a leg cap under the step
])
def test_otherwise_a_backward_ask_is_held_at_zero(tight, rear, cap):
    m = TightMoves()
    (vx, _), _ = _run(m, -0.05, 0.0, 2.0, tight=tight, rear=rear, cap=cap)
    assert vx == 0.0
    assert m.reverse_held > 0 and m.reverse_steps == 0


def test_dither_round_zero_is_not_a_request_to_back_up():
    m = TightMoves()
    t = 0.0
    for i in range(60):                                       # 3 s of -0.01 .. +0.01
        vx, _ = m.filter(-0.01 if i % 2 else 0.01, 0.0, t, True, True)
        assert vx in (0.0, 0.01)
        t += DT
    assert REVERSE_ASK_MIN_MPS > 0.01


def test_a_forward_ask_restarts_the_backward_clock():
    m = TightMoves()
    _, t = _run(m, -0.05, 0.0, 0.4)
    m.filter(0.1, 0.0, t, True, True)
    (vx, _), _ = _run(m, -0.05, 0.0, 0.3, t0=t + DT)
    assert vx == 0.0


def test_the_summary_counts_both():
    m = TightMoves()
    assert m.summary() is None
    _run(m, -0.05, 0.12, 1.0)
    line = m.summary()
    assert "sidestep sent on" in line and "backward step (0.22 m/s) on" in line


# --- the rear box and the relay's `rear` line ------------------------------------------


def _grid(lethal_cells, res=0.05, size=60):
    data = [0] * (size * size)
    for col, row in lethal_cells:
        data[row * size + col] = LETHAL
    # origin so the grid's centre is (0, 0)
    return LocalGrid(data, size, size, res, (-size * res / 2, -size * res / 2, 0.0))


def _cell_at(x, y, res=0.05, size=60):
    return int((x + size * res / 2) / res), int((y + size * res / 2) / res)


def test_the_rear_box_is_behind_the_tail():
    x0, x1, y0, y1 = REAR_BOX
    assert x1 == pytest.approx(-0.38) and x0 == pytest.approx(-0.38 - REAR_CLEAR_M)
    assert y1 == pytest.approx(0.186 + 0.05) and y0 == -y1


def test_lethal_behind_is_seen_and_ahead_or_beside_is_not():
    behind = _grid([_cell_at(-0.55, 0.0)])
    assert behind.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)
    ahead = _grid([_cell_at(0.55, 0.0)])
    assert not ahead.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)
    beside = _grid([_cell_at(-0.55, 0.5)])
    assert not beside.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)


def test_the_rear_box_turns_with_the_body():
    # Facing +y, "behind" is -y.
    g = _grid([_cell_at(0.0, -0.55)])
    assert g.lethal_in_box(0.0, 0.0, math.pi / 2, REAR_BOX)
    assert not g.lethal_in_box(0.0, 0.0, 0.0, REAR_BOX)


def test_the_rear_line():
    assert rear_line(True) == {"rear": {"clear": True}}
    assert relay.REAR_BOX == REAR_BOX


async def test_the_link_keeps_the_latest_rear_line():
    link, proc = await make(clock=Clock(3.0))
    assert link.last_rear is None
    proc.say({"rear": {"clear": True}})
    await settle()
    assert link.last_rear == RearReport(True, 3.0)
    proc.say({"rear": {"clear": "yes"}})                     # malformed: skipped
    await settle()
    assert link.last_rear == RearReport(True, 3.0)


# --- the supervisor and joy_trim ends ----------------------------------------------------


async def _tick(r, vx, vy=0.0, wz=0.0):
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=vx, vy=vy, wz=wz, captured_at=r.clock())
    await r.sup.tick()
    return r.drive.sets[-1][0]


def _tight(r, tight=True):
    r.link.last_controller = ControllerReport(FOLLOW_PATH_TIGHT if tight else FOLLOW_PATH, True, None, r.clock())


async def test_the_supervisor_holds_sideways_outside_a_tight_spot(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))
    _tight(r, False)
    assert await _tick(r, 0.0, 0.15) == (0.0, 0.0, 0.0)
    _tight(r, True)
    assert await _tick(r, 0.0, 0.15) == (0.0, 0.15, 0.0)


async def test_the_supervisor_steps_back_only_with_a_clear_rear(rig):  # noqa: F811
    r = rig()
    r.sup.arm(goal_xy=(10.0, 2.0))
    _tight(r)
    for _ in range(int(REVERSE_PERSIST_S / 0.1) + 2):
        r.link.last_rear = RearReport(False, r.clock())
        vx, _, _ = await _tick(r, -0.05)
        assert vx == 0.0
        r.clock.t += 0.1
    r.link.last_rear = RearReport(True, r.clock())
    vx, _, _ = await _tick(r, -0.05)
    assert vx == -REVERSE_STEP_MPS
    r.clock.t += REAR_FRESH_S + 0.1                          # the clear answer goes old
    vx, _, _ = await _tick(r, -0.05)
    assert vx == 0.0


def test_joy_trim_sends_the_backward_step_open_loop():
    loop = ClosedLoop()
    for _ in range(40):
        forward, _ = loop.sticks(-REVERSE_STEP_MPS, 0.0, None, DT)
        assert forward == -REVERSE_STEP_STICK
    assert loop.forward.trim == 0.0
    forward, _ = loop.sticks(-0.1, 0.0, None, DT)            # anything less is no step
    assert forward == 0.0
