"""NavGoalController for route missions (0.0.16): a goal run under the
mission's own hold, and waiting for a goal's end.

The tap-to-walk behaviour of the controller is pinned in test_command_sender.py
(its `_NavRig`); this file reuses that rig and covers only what a mission leg
adds: `start(..., owner=, speed_cap=)` neither takes nor releases a hold, and
`wait_for_end()` resolves on every way a goal can end.
"""
import asyncio

import pytest

from dobot_adapter import SdkExecutionError
from shared.schemas.commands import NavGotoParams
from test_command_sender import NAV_MAP, _nav_settle, nav_rig

OWNER = "mission:run-1"


def _goal(x=1.5, y=-2.0):
    return NavGotoParams(x_m=x, y_m=y, yaw_rad=None, map_id=NAV_MAP, floor_id="f1")


async def _start_leg(rig, goal_id="leg-1", owner=OWNER, speed_cap=None, accept=True):
    before = len(rig.goals())
    task = asyncio.ensure_future(rig.nav.start(goal_id, _goal(), owner=owner, speed_cap=speed_cap))
    await rig.until_goal_sent(before + 1, task)
    if accept and not task.done():
        await rig.answer("accepted")
    await task
    return task


async def test_a_mission_leg_runs_under_the_missions_hold_and_never_takes_or_releases_one(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control(OWNER)
    await _start_leg(rig, speed_cap=0.3)

    assert rig.safety.control_owner == OWNER
    assert rig.sup.armed and rig.sup.owner == OWNER and rig.sup.speed_cap == 0.3
    assert rig.nav.active and rig.nav.owner == OWNER

    await rig.answer("succeeded")
    await rig.nav._drain_tails()
    # The leg ended, the mission still holds the robot for its next step.
    assert rig.safety.control_owner == OWNER
    assert not rig.sup.armed


async def test_a_leg_is_refused_unless_its_owner_holds_control(make_config):
    rig = await nav_rig(make_config)
    with pytest.raises(SdkExecutionError, match="^REJECTED_NOT_CONTROL_OWNER"):
        await rig.nav.start("leg-1", _goal(), owner=OWNER)
    rig.safety.acquire_control("operator-1")
    with pytest.raises(SdkExecutionError, match="^REJECTED_NOT_CONTROL_OWNER"):
        await rig.nav.start("leg-1", _goal(), owner=OWNER)
    assert rig.goals() == [] and rig.safety.control_owner == "operator-1"


async def test_a_leg_cut_by_a_take_over_leaves_the_operators_hold_alone(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control(OWNER)
    await _start_leg(rig)
    tail = rig.nav.halt("canceled", "operator took control")
    rig.safety.acquire_control("operator-2")  # the take-over's claim, mid-tail
    await tail
    assert rig.safety.control_owner == "operator-2"


async def test_a_tap_goal_still_takes_and_releases_its_own_hold(make_config):
    rig = await nav_rig(make_config)
    await rig.goto()
    assert rig.safety.control_owner == "nav:goal-1"
    await rig.answer("succeeded")
    await rig.nav._drain_tails()
    assert rig.safety.control_owner is None


@pytest.mark.parametrize("word, state, reason", [
    ("succeeded", "succeeded", None),
    ("aborted", "aborted", "nav2_aborted"),
    ("canceled", "canceled", "nav2_canceled"),
])
async def test_wait_for_end_resolves_on_nav2s_own_end(make_config, word, state, reason):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control(OWNER)
    await _start_leg(rig)
    waiting = asyncio.ensure_future(rig.nav.wait_for_end("leg-1"))
    await _nav_settle()
    assert not waiting.done()
    await rig.answer(word)
    status = await asyncio.wait_for(waiting, 1.0)
    assert (status.goal_id, status.state, status.reason) == ("leg-1", state, reason)


async def test_wait_for_end_resolves_on_a_halt_and_a_supervisor_refusal(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control(OWNER)
    await _start_leg(rig)
    waiting = asyncio.ensure_future(rig.nav.wait_for_end("leg-1"))
    rig.nav.halt("canceled", "estop")
    assert (await asyncio.wait_for(waiting, 1.0)).reason == "estop"

    await rig.nav._drain_tails()
    await _start_leg(rig, goal_id="leg-2")
    waiting = asyncio.ensure_future(rig.nav.wait_for_end("leg-2"))
    rig.position.quality = "lost"
    await rig.sup.tick()
    status = await asyncio.wait_for(waiting, 1.0)
    assert (status.state, status.reason) == ("refused", "localization_lost")


async def test_wait_for_end_after_the_end_returns_at_once(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control(OWNER)
    await _start_leg(rig)
    await rig.answer("aborted")
    status = await asyncio.wait_for(rig.nav.wait_for_end("leg-1"), 1.0)
    assert status.reason == "nav2_aborted"


async def test_wait_for_end_resolves_when_the_goal_is_superseded(make_config):
    rig = await nav_rig(make_config)
    rig.safety.acquire_control(OWNER)
    await _start_leg(rig)
    waiting = asyncio.ensure_future(rig.nav.wait_for_end("leg-1"))
    await _start_leg(rig, goal_id="leg-2")
    status = await asyncio.wait_for(waiting, 1.0)
    assert (status.goal_id, status.state, status.reason) == ("leg-1", "canceled", "superseded")


async def test_wait_for_end_of_a_goal_that_never_started_says_so(make_config):
    rig = await nav_rig(make_config)
    with pytest.raises(LookupError):
        await rig.nav.wait_for_end("never")


async def test_draining_returns_while_a_finished_tail_awaits_its_done_callback(make_config):
    """A finished tail stays in `_tails` until its done-callback runs on the
    next loop pass, and gather() over finished tasks does not yield on CPython
    3.13: draining by the set itself spun the event loop forever in that
    window (found 2026-11-11, a leg started right after a halt)."""
    rig = await nav_rig(make_config)

    async def done():
        return None

    finished = asyncio.ensure_future(done())
    await _nav_settle()
    rig.nav._tails.add(finished)  # its discard callback has not run
    await asyncio.wait_for(rig.nav._drain_tails(), 1.0)


async def test_a_walk_check_that_loses_the_map_ends_the_goal_like_any_refusal(make_config):
    """The relay's walk_check lines, read by the real NavLink, judged by the
    supervisor's gate: the goal ends refused with the gate's reason, the
    drive stopped, Nav2 told to cancel, and the walk's own hold released --
    the same end as every other supervisor refusal."""
    from nav_relay_process import walk_check_line
    from scan_locate import WalkCheck

    rig = await nav_rig(make_config)
    await rig.goto()
    assert rig.sup.armed and rig.safety.control_owner == "nav:goal-1"
    poor = WalkCheck(0.27, 0.2, (1.0, 2.0, 0.0), 0.3, 0.21, 0.1, 1.0)
    for at in range(3):
        rig.proc.say(walk_check_line(rig.link.goal_seq, "checked", None, poor, None, 0.1, float(at),
                                     "stamped"))
    await _nav_settle()
    await rig.sup.tick()
    await rig.nav._drain_tails()
    status = rig.nav.status
    assert status.state == "refused"
    assert status.reason.startswith("localization_lost: scan no longer matches the map (fit 0.27")
    assert not rig.sup.armed and rig.safety.control_owner is None
    assert {"cancel": True} in rig.proc.sent()
