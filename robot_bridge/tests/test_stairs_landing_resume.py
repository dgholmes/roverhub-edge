"""RESUME ON A LANDING (stairs_step, 2026-12-14): a Stairs step that stops on
a landing mid-staircase pauses, and goes on from there -- in the stairs
simulator (tests/stairs_sim.py), every STAIRS_MODE, up and down.

What happened on PICT 2F<->3F at 18:32:47: a hybrid descent walked flight 1
down to the mid landing, the line-up for flight 2 refused goal_does_not_fit,
the run ended and the operator had to carry the robot down. Here the line-up
on the landing refuses once (the walker's own seam, as the aligner refused
there): the walk ends with StairsLandingStop -- standing on level ground on
the landing, nothing cut, laid down or sat -- the operator moves it 0.3 m,
and the walk goes on from its resume: the second flight, the lower (or upper)
floor, no flight walked twice and no floor switched twice.
"""
from __future__ import annotations

import asyncio
import math
import time

import pytest

import stairs_sim as S
from stairs_step import StairsLandingStop, landing_pause_reason

MODES = ("hybrid", "controller", "nav2")
WALL_LIMIT_S = 120.0
REFUSAL = "alignment refused: flight 2: goal_does_not_fit: the body does not fit (sim)"


def _sim(make_config, mode, down):
    if down:
        return S.Sim(make_config, mode, start=S.top_of_flight_two(), level=S.LEVELS[2], floor=S.UPPER)
    return S.Sim(make_config, mode, start=S.foot_of_flight_one())


def _refuse_the_landing_line_up_once(sim):
    """The walker's landing line-up refuses the first time (as the aligner
    refused on 2026-12-14), and lines up normally after."""
    refused = []
    if sim.mode == "controller":
        original = sim.controller._align_landing

        async def align_landing(landing, nxt):
            if not refused:
                refused.append((landing, round(sim.world.level, 3), sim.world.on_flight()))
                raise RuntimeError(REFUSAL)
            return await original(landing, nxt)
        sim.controller._align_landing = align_landing
    else:
        original = sim.walk_obj._align_on_level

        async def align_on_level(plan, flight_seg, walk, may_continue, landing):
            if landing is not None and not refused:
                refused.append((landing, round(sim.world.level, 3), sim.world.on_flight()))
                raise RuntimeError(REFUSAL)
            return await original(plan, flight_seg, walk, may_continue, landing)
        sim.walk_obj._align_on_level = align_on_level
    return refused


async def _run(sim, coro, limit_s=900.0):
    task = asyncio.ensure_future(coro)
    started = time.monotonic()
    while not task.done():
        await asyncio.sleep(0)
        if time.monotonic() - started > WALL_LIMIT_S:
            task.print_stack()
            task.cancel()
            raise AssertionError(f"the walk is stuck: {WALL_LIMIT_S:g} s of real time")
        if sim.world.t > limit_s:
            task.cancel()
            raise AssertionError(f"still walking at t={sim.world.t:.0f} s")
    return task


def _traverse(sim, plan, resume=None):
    extra = {} if resume is None else {"resume": resume}
    if sim.mode == "controller":
        return sim.walk_obj.traverse(plan, **extra)
    return sim.walk_obj.traverse(plan, walk=sim.nav2, may_continue=sim.may_continue, **extra)


def _nudge(sim, metres):
    """The operator takes control and walks it `metres` on (truth and odometry)."""
    sim.world.move(metres, 0.0)


@pytest.mark.parametrize("down", [False, True], ids=["up", "down"])
@pytest.mark.parametrize("mode", MODES)
async def test_a_refused_landing_line_up_pauses_on_the_landing_and_goes_on_from_there(make_config, mode, down):
    sim = _sim(make_config, mode, down)
    refused = _refuse_the_landing_line_up_once(sim)
    plan = S.plan_down() if down else S.plan_up()
    first = await _run(sim, _traverse(sim, plan))
    with pytest.raises(StairsLandingStop) as stop:
        first.result()
    token = stop.value.resume
    w = sim.world
    # Standing on the landing's level ground, one flight walked, nothing cut.
    assert refused and refused[0][2] is False
    assert abs(w.level - S.LEVELS[1]) < 1e-6 and not w.on_flight()
    assert not sim.sender.stairs_on_flight()
    sim.never_cut_on_a_flight()
    assert not any(s in ("ready", "stand_down", "passive", "emergency") for s in sim.adapter.set_state_calls)
    assert token.landing == 2 and token.flight_segment == 2 and token.walker is sim.walk_obj
    assert landing_pause_reason(stop.value).startswith("stairs: landing 2: line-up refused: flight 2: "
                                                       "goal_does_not_fit")
    switches = [c[0] for c in sim.switcher.calls]
    assert switches == ([S.LOWER] if down and mode != "controller" else [])

    # The operator nudges it 0.3 m along the landing, then Resume.
    _nudge(sim, 0.3)
    assert not w.on_flight()
    second = await _run(sim, _traverse(sim, token.plan, token))
    second.result()
    assert w.floor == (S.LOWER if down else S.UPPER)
    assert abs(w.level - (S.LEVELS[0] if down else S.LEVELS[2])) < 1e-6 and not w.on_flight()
    sim.never_cut_on_a_flight()
    sim.stayed_inside()
    # The floor switched once, whenever its walker switches it.
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER if down else S.UPPER]
    print(mode, "down" if down else "up", "resumed from landing", token.landing, "at t =", round(w.t, 1))


@pytest.mark.parametrize("mode", MODES)
async def test_a_second_refusal_on_the_resumed_landing_pauses_again(make_config, mode):
    """Going on from a landing whose line-up refuses again: paused again,
    the same landing, still standing on it -- never ended, never the entry check."""
    sim = _sim(make_config, mode, down=False)
    plan = S.plan_up()
    _refuse_the_landing_line_up_once(sim)
    first = await _run(sim, _traverse(sim, plan))
    with pytest.raises(StairsLandingStop) as stop:
        first.result()
    _refuse_the_landing_line_up_once(sim)   # and once more, on the resume
    token = stop.value.resume
    second = await _run(sim, _traverse(sim, token.plan, token))
    with pytest.raises(StairsLandingStop) as again:
        second.result()
    assert again.value.resume.landing == 2
    assert abs(sim.world.level - S.LEVELS[1]) < 1e-6 and not sim.world.on_flight()
    sim.never_cut_on_a_flight()


@pytest.mark.parametrize("mode", MODES)
async def test_a_stop_on_the_landing_is_a_landing_stop_too(make_config, mode):
    """Stop requested while the robot stands on the landing (a take-over):
    the walk stops there and can go on from it."""
    sim = _sim(make_config, mode, down=False)
    plan = S.plan_up()
    task = asyncio.ensure_future(_traverse(sim, plan))
    started = time.monotonic()
    while not (sim.world.level == S.LEVELS[1] and not sim.world.on_flight()
               and math.hypot(sim.world.x - S.PATH[0][2][0], sim.world.y - S.PATH[0][2][1]) > 0.5):
        assert not task.done(), task.exception()
        await asyncio.sleep(0)
        assert time.monotonic() - started < WALL_LIMIT_S
    sim.stopped = True
    await sim.sender.stop_all_motion("operator took control")
    await _run(sim, asyncio.wait([task]))
    if isinstance(task.exception(), StairsLandingStop):
        assert task.exception().resume.landing == 2
    else:
        # Too late on the landing to stop before flight 2: it finished the
        # staircase or held on flight 2 -- never a landing stop off the landing.
        assert sim.world.level != S.LEVELS[1] or sim.world.on_flight()
    sim.never_cut_on_a_flight()


# --- the run: paused on the landing, resumed (the real executor, a fake walker) --------------

from shared.schemas.commands import Command  # noqa: E402
from stairs_step import StairsResume  # noqa: E402


class LandingTraversal:
    """Walks flight 1, stops on landing 2 `refusals` times (the line-up
    refused), then goes on from the landing: records every resume."""

    def __init__(self, refusals=1):
        self.refusals = refusals
        self.calls = []                 # (plan, resume)
        self.go = None                  # set: the first attempt waits for it
        self.started = asyncio.Event()

    def unsupported_reason(self, robot_type):
        return None

    async def traverse(self, plan, resume=None):
        self.calls.append((plan, resume))
        self.started.set()
        if self.go is not None and resume is None:
            await self.go.wait()
        if self.refusals > 0:
            self.refusals -= 1
            token = resume or StairsResume(plan=plan, flight_segment=2, landing=2, state={"goal_index": 3},
                                           walker=self)
            raise StairsLandingStop("refused", REFUSAL, token)


WAIT = {"kind": "wait", "blockId": "w", "label": "Wait", "seconds": 0.01}


async def _send(b, kind, who="operator-2", params=None):
    done = await b.rig.sender.handle_command(Command(
        command_id=f"{kind}-{len(b.events)}-{who}", robot_id="robot-dev-01", type=kind, label=kind.lower(),
        initiated_by=who, params=params or {}))
    from test_stairs_missions import settle
    await settle()
    return done


async def _landing_bridge(make_config, trav):
    from test_stairs_missions import STAIRS, bridge
    b = await bridge(make_config, trav)
    started = await b.start([STAIRS, WAIT])
    assert started.current_stage == "execution_completed", started.failure_reason
    return b


def _lay_downs(b):
    return [s for s in b.rig.adapter.set_state_calls if s in ("ready", "stand_down", "passive", "emergency")]


async def test_a_landing_stop_pauses_the_run_blocked_and_resume_goes_on_from_the_landing(make_config):
    trav = LandingTraversal()
    b = await _landing_bridge(make_config, trav)
    run = b.executor.active_run
    assert (run.status, run.paused_for) == ("paused", "blocked")
    assert run.pause_reason.startswith("stairs: landing 2: line-up refused: flight 2: goal_does_not_fit")
    assert _lay_downs(b) == []          # handed back standing
    assert b.rig.safety.control_owner is None
    first_plan = trav.calls[0][0]

    resume = await _send(b, "RESUME", params={"run_id": "r1"})
    assert resume.current_stage == "execution_completed", resume.failure_reason
    assert await b.ended() == ("completed", None)
    # Went on from the landing with the same plan; never walked from the entry again.
    assert len(trav.calls) == 2 and trav.calls[1][1] is not None
    assert trav.calls[1][1].plan is first_plan and trav.calls[1][1].landing == 2
    assert _lay_downs(b) == [] or _lay_downs(b)[-1] == "ready"   # only the run's own end, off the stairs


async def test_a_take_over_on_the_landing_then_release_and_resume_goes_on_from_the_landing(make_config):
    trav = LandingTraversal()
    b = await _landing_bridge(make_config, trav)
    assert b.executor.active_run.paused_for == "blocked"
    take = await _send(b, "TAKE_CONTROL", "operator-3")
    assert take.current_stage == "execution_completed", take.failure_reason
    # (The operator drives it 0.3 m along the landing here.)
    release = await _send(b, "RELEASE_CONTROL", "operator-3", {"resume_run": True})
    assert release.current_stage == "execution_completed", release.failure_reason
    assert await b.ended() == ("completed", None)
    assert [r is not None for _p, r in trav.calls] == [False, True]


async def test_a_take_over_during_the_step_that_then_stops_on_the_landing_resumes_from_it(make_config):
    """The take-over paused the run first (the walker stopped on the landing
    for it): no blocked pause on top; its Release & resume goes on from there."""
    trav = LandingTraversal()
    trav.go = asyncio.Event()
    from test_stairs_missions import STAIRS, bridge
    b = await bridge(make_config, trav)
    await b.start([STAIRS, WAIT])
    await asyncio.wait_for(trav.started.wait(), 3)
    await _send(b, "TAKE_CONTROL", "operator-3")
    trav.go.set()
    from test_stairs_missions import settle
    await settle()
    run = b.executor.active_run
    assert run.status == "paused" and run.paused_for != "blocked"
    await _send(b, "RELEASE_CONTROL", "operator-3", {"resume_run": True})
    assert await b.ended() == ("completed", None)
    assert [r is not None for _p, r in trav.calls] == [False, True]


async def test_refused_again_on_resume_pauses_again_and_stop_mission_ends_the_run(make_config):
    trav = LandingTraversal(refusals=2)
    b = await _landing_bridge(make_config, trav)
    await _send(b, "RESUME", params={"run_id": "r1"})
    run = b.executor.active_run
    assert (run.status, run.paused_for) == ("paused", "blocked")
    assert run.pause_reason.startswith("stairs: landing 2: ")
    stop = await _send(b, "STOP_MISSION", params={"run_id": "r1"})
    assert stop.current_stage == "execution_completed", stop.failure_reason
    result, _reason = await b.ended()
    assert result in ("stopped", "aborted", "cancelled")
    assert len(trav.calls) == 2
    assert not [k for k, _r in b.step_reasons() if k == "step_completed"]


async def test_a_landing_pause_with_the_link_down_lies_down_30_s_later_and_stays_paused(make_config):
    from cloud_loss import NAV_REASON, CloudLossPolicy
    from test_cloud_loss import Link, at

    trav = LandingTraversal()
    trav.go = asyncio.Event()
    from test_stairs_missions import STAIRS, bridge
    b = await bridge(make_config, trav)
    link = Link()
    p = CloudLossPolicy(enabled=True, grace_s=10.0, safe_stop_s=30.0, disconnected_for=link,
                        safety=b.rig.safety, executor=b.executor, nav=b.rig.nav,
                        stop_all_motion=b.rig.sender.stop_all_motion, adapter=b.rig.adapter,
                        finish_step=True, step_max_s=300.0, stairs_on_flight=b.rig.sender.stairs_on_flight)
    await b.start([STAIRS, WAIT])
    await asyncio.wait_for(trav.started.wait(), 3)
    b.rig.adapter.set_state_calls.clear()
    await at(p, link, 5.0)
    await at(p, link, 12.0)                 # past the grace: the step in flight goes on
    assert b.executor.active_run.status == "running" and _lay_downs(b) == []
    trav.go.set()                           # ...to the landing, where the line-up refuses
    from test_stairs_missions import settle
    await settle()
    run = b.executor.active_run
    assert (run.status, run.paused_for) == ("paused", "blocked")
    assert run.pause_reason.startswith("stairs: landing 2: ")   # the landing's reason, not the link's
    await at(p, link, 20.0)                 # the pause, seen: the count starts
    await at(p, link, 49.0)
    assert _lay_downs(b) == []
    await at(p, link, 50.0)                 # 30 s after the pause: the safe stop, on level ground
    assert _lay_downs(b) == ["ready"]
    link.down = None
    await p.check_once()
    await settle()
    assert b.executor.active_run.status == "paused"     # never auto-resumed
    resume = await _send(b, "RESUME", params={"run_id": "r1"})
    assert resume.current_stage == "execution_completed", resume.failure_reason
    assert await b.ended() == ("completed", None)
    assert [r is not None for _p, r in trav.calls] == [False, True]
    assert NAV_REASON  # (the link's reason is the cap's; a landing pause keeps its own)
