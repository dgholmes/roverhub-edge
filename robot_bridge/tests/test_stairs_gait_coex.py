"""Mission gait control (0.0.50) on the COEX-style staircases: every
staircase is walked in RL (always -- no gait is passed, none can be), up and
down, in every stairs mode, with the run's level gait flying_trot on the far
side.

Pins what the sims written for walk do not: every velocity sent while a foot
is on a flight is RL, every Nav2 goal of the staircase is RL, nothing but RL
or the hold's stand is ever sent with a foot on a flight, and the level gait
is applied only after the staircase, standing on level ground.
"""
from __future__ import annotations

import pytest

import stairs_sim as S
from test_stairs_coex import (assert_safe_and_arrived, cases, coex, generalised_sim, make_sim,  # noqa: F401 -- autouse fixture
                              one_flight, plan, walk, watch)

ALLOWED_ON_FLIGHT = {"rl", "balance_stand"}


def walk_in_rl(sim):
    """sim.start, with the level gait flying_trot (the staircase's gait is
    not passed: it is always RL);
    records the gait of every velocity sent on a flight and of every goal."""
    on_flight_gaits = []
    goal_gaits = []
    level_switches = []

    set_velocity = sim.drive.set_velocity

    async def recording_velocity(velocity, gait):
        if sim.world.on_flight() and any(abs(v) > 1e-9 for v in velocity):
            on_flight_gaits.append(gait)
        return await set_velocity(velocity, gait)
    sim.drive.set_velocity = recording_velocity

    nav2_call = sim.nav2.__call__

    class RecordingNav2:
        def __getattr__(self, name):
            return getattr(sim.nav2, name)

        async def __call__(self, goal):
            goal_gaits.append(getattr(goal, "gait", None))
            return await nav2_call(goal)
    sim.nav2 = RecordingNav2()

    set_state = sim.adapter.set_state

    async def recording_state(target, **settle):
        if target == "flying_trot":
            level_switches.append(sim.world.on_flight())
        return await set_state(target, **settle)
    sim.adapter.set_state = recording_state

    def start(the_plan):
        import asyncio
        if sim.mode == "controller":
            return asyncio.ensure_future(sim.walk_obj.traverse(the_plan, level_gait="flying_trot"))
        return asyncio.ensure_future(sim.walk_obj.traverse(the_plan, walk=sim.nav2, may_continue=sim.may_continue,
                                                           level_gait="flying_trot"))
    sim.start = start
    return on_flight_gaits, goal_gaits, level_switches


def assert_rl_throughout(sim, on_flight_gaits, goal_gaits, level_switches):
    states = set(sim.adapter.states_on_flight)
    assert states <= ALLOWED_ON_FLIGHT, f"sent {states - ALLOWED_ON_FLIGHT} with a foot on a flight"
    assert set(on_flight_gaits) <= {"rl"}, f"drove a flight in {set(on_flight_gaits)}"
    assert set(goal_gaits) <= {"rl"}, f"a staircase goal in {set(goal_gaits)}"
    # The exit into the level gait happened (states_on_flight above proves it
    # was not on a flight; level_switches sees only the controller's calls).
    assert sim.adapter.set_state_calls[-1:] == ["flying_trot"], sim.adapter.set_state_calls
    assert not any(level_switches), "switched to the level gait with a foot on a flight"
    # Not vacuous: the flights were driven (controller, hybrid) or walked as goals (nav2).
    assert on_flight_gaits or goal_gaits, "nothing recorded on the staircase"
    if sim.mode == "nav2":
        assert goal_gaits, "no Nav2 goal recorded"
    else:
        assert on_flight_gaits, "no velocity recorded on a flight"


WELLS = [coex(24, 2.0, 24), one_flight(28)]


@pytest.mark.parametrize("mode,well", cases(WELLS))
async def test_up_in_rl(make_config, mode, well):
    sim = make_sim(make_config, mode, well, hard_walls=True)
    seen = watch(sim)
    recorded = walk_in_rl(sim)
    task = await walk(sim, plan(well, "up"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=False, n_flights=2 if well.name.startswith("COEX") else 1)
    assert_rl_throughout(sim, *recorded)


@pytest.mark.parametrize("mode,well", cases(WELLS))
async def test_down_in_rl(make_config, mode, well):
    sim = make_sim(make_config, mode, well, down=True, hard_walls=True)
    seen = watch(sim)
    recorded = walk_in_rl(sim)
    task = await walk(sim, plan(well, "down"))
    task.result()
    assert_safe_and_arrived(sim, seen, down=True, n_flights=2 if well.name.startswith("COEX") else 1)
    assert [c[0] for c in sim.switcher.calls] == [S.LOWER]
    assert_rl_throughout(sim, *recorded)
