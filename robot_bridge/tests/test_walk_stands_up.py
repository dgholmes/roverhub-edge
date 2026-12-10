"""WALK STANDS UP (2026-12-10): a NAV_GOTO or RETURN sent to a robot lying or
sitting stands it up first (command_sender._stand_up_for_walk), with
TAKE_CONTROL's chain, after every refusal that needs no robot and before the
pre-walk localisation check. Over test_command_sender's nav rig: real NavLink
over a fake child, real NavSupervisor, NavGoalController and SafetyManager."""

import asyncio

import pytest

from test_command_sender import (
    HOME,
    _nav_settle,
    _return,
    nav_rig,
)

from dobot_adapter import SdkExecutionError

CHAIN = ["balance_stand", "walk"]


def _follow_state(rig, on_set=None):
    """The robot answers each set_state, and telemetry reads it back: the
    adapter's state and the supervisor's state view both move. `on_set(target)`
    runs after the switch lands, as the robot settles (where a stop would
    arrive in real life). Records each switch with its settle_on_report."""
    original = rig.adapter.set_state
    rig.settles = []

    async def set_state(target, **settle):
        rig.settles.append((target, settle.get("settle_on_report", False)))
        await original(target)
        rig.adapter._sdk_state = target
        rig.state.update(target, "STAND", "walk", "quad")
        if on_set is not None:
            await on_set(target)

    rig.adapter.set_state = set_state


async def lying_rig(make_config, sdk_state="ready", on_set=None, **kwargs):
    rig = await nav_rig(make_config, sdk_state=sdk_state, **kwargs)
    _follow_state(rig, on_set)
    return rig


@pytest.mark.parametrize("lying", ["ready", "stand_down"])
async def test_a_walk_stands_a_lying_robot_up_then_sends_the_goal(make_config, lying):
    rig = await lying_rig(make_config, sdk_state=lying)
    cmd = await rig.goto()

    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.adapter.set_state_calls == CHAIN
    assert len(rig.goals()) == 1
    # The order: the chain, then the localisation check (a standing robot),
    # then the goal.
    kinds = [entry[0] if entry[0] == "set_state" else next(iter(entry[1]))
             for entry in rig.log if entry[0] in ("set_state", "write")]
    assert kinds.index("locate_check") > max(i for i, k in enumerate(kinds) if k == "set_state")
    assert kinds.index("goal") > kinds.index("locate_check")
    assert rig.safety.control_owner == "nav:goal-1" and rig.sup.armed


@pytest.mark.parametrize("standing", ["balance_stand", "walk"])
async def test_a_standing_robot_is_not_stood_up_again(make_config, standing):
    rig = await lying_rig(make_config, sdk_state=standing)
    cmd = await rig.goto()

    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.adapter.set_state_calls == []
    assert len(rig.goals()) == 1


async def test_return_stands_a_lying_robot_up_too(make_config):
    rig = await lying_rig(make_config)
    cmd = await _return(rig)

    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.adapter.set_state_calls == CHAIN
    assert rig.goals() == [{"x": HOME["x_m"], "y": HOME["y_m"], "yaw": HOME["yaw_rad"], "id": 1}]
    assert rig.nav.status.purpose == "return"


# --- a walk that would be refused never stands the robot up ---------------------


async def test_a_walk_refused_for_the_battery_leaves_the_robot_lying(make_config):
    """A walk is new work: below 15 % it is refused at the gate, with the robot
    still lying down -- standing is drive-home work, but this is a walk."""
    rig = await lying_rig(make_config, battery=10.0)
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason == "REJECTED_LOW_BATTERY"
    assert rig.adapter.set_state_calls == [] and rig.goals() == []


async def test_a_return_refused_for_the_battery_leaves_the_robot_lying(make_config):
    # Return home is drive-home work (0.0.46): refused under the drive floor.
    rig = await lying_rig(make_config, battery=4.0)
    cmd = await _return(rig, accept=False)

    assert cmd.failure_reason == "REJECTED_BATTERY_CRITICAL"
    assert rig.adapter.set_state_calls == []


@pytest.mark.parametrize("setup,reason", [
    (lambda r: setattr(r.joy_link, "remote", True), "REJECTED_NAV_REFUSED: joy_unusable: remote active"),
    (lambda r: setattr(r.safety, "posture_source", lambda: "fallen"), "REJECTED_NAV_REFUSED: robot_fallen"),
    (lambda r: r.proc.die(1), "REJECTED_NAV_UNAVAILABLE: nav relay exited"),
])
async def test_a_walk_the_nav_stack_would_refuse_leaves_the_robot_lying(make_config, setup, reason):
    rig = await lying_rig(make_config)
    setup(rig)
    await _nav_settle()
    cmd = await rig.goto(accept=False)

    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith(reason), cmd.failure_reason
    assert rig.adapter.set_state_calls == [] and rig.goals() == []


async def test_a_walk_with_the_wrong_map_leaves_the_robot_lying(make_config):
    rig = await lying_rig(make_config)
    cmd = await rig.goto(accept=False, map_id="map-old")

    assert cmd.failure_reason.startswith("REJECTED_NAV_MAP_MISMATCH: ")
    assert rig.adapter.set_state_calls == []


async def test_a_passive_robot_is_never_stood_up_for_a_walk(make_config):
    """`passive` is the latched E-Stop: the gate refuses the walk there, and
    nothing here may try to leave it."""
    rig = await lying_rig(make_config, sdk_state="passive")
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason == "REJECTED_ROBOT_IN_PASSIVE"
    assert rig.adapter.set_state_calls == [] and rig.goals() == []


async def test_a_walk_under_the_estop_latch_is_refused_lying(make_config):
    rig = await lying_rig(make_config)
    rig.safety.trigger_estop()
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason == "REJECTED_ESTOP"
    assert rig.adapter.set_state_calls == []


# --- what ends a stand-up ---------------------------------------------------------


async def test_an_estop_during_the_stand_up_ends_the_walk(make_config):
    holder = {}

    async def estop_after_balance_stand(target):
        if target == "balance_stand" and "estop" not in holder:
            holder["estop"] = asyncio.ensure_future(holder["rig"].send("ESTOP", command_id="stop-1"))
            await _nav_settle()

    rig = await lying_rig(make_config, on_set=estop_after_balance_stand)
    holder["rig"] = rig
    cmd = await rig.goto(accept=False)
    await holder["estop"]

    assert cmd.current_stage == "execution_failed"
    assert cmd.failure_reason.startswith("REJECTED_ESTOP: E-Stop was pressed during the stand-up; `walk`")
    assert "walk" not in rig.adapter.set_state_calls
    assert rig.goals() == [] and rig.checks() == []
    assert rig.safety.control_owner is None and not rig.sup.armed


async def test_a_nav_cancel_during_the_stand_up_ends_the_walk(make_config):
    holder = {}

    async def cancel_after_balance_stand(target):
        if target == "balance_stand" and "cancel" not in holder:
            holder["cancel"] = await holder["rig"].send("NAV_CANCEL", command_id="cancel-1")

    rig = await lying_rig(make_config, on_set=cancel_after_balance_stand)
    holder["rig"] = rig
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason.startswith("REJECTED_NAV_CANCELLED: the walk was cancelled during the stand-up")
    # Left as the step left it: standing, not walking, and no goal.
    assert rig.adapter.set_state_calls == ["balance_stand"]
    assert rig.goals() == []


async def test_a_nav_cancel_on_the_last_step_still_ends_the_walk(make_config):
    """A cancel landing while `walk` itself settles: the chain is done, so the
    hand-over refuses it instead."""
    holder = {}

    async def cancel_after_walk(target):
        if target == "walk" and "cancel" not in holder:
            holder["cancel"] = await holder["rig"].send("NAV_CANCEL", command_id="cancel-1")

    rig = await lying_rig(make_config, on_set=cancel_after_walk)
    holder["rig"] = rig
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason == "REJECTED_NAV_CANCELLED: the walk was cancelled while the robot stood up"
    assert rig.adapter.set_state_calls == CHAIN and rig.goals() == []


async def test_a_release_of_control_during_the_stand_up_ends_the_walk(make_config):
    """RELEASE_CONTROL cuts every motion, which moves the motion epoch.

    The release is sent ONCE. Its own handler sends `balance_stand` (the
    recovery state) through the same set_state hook, so an unguarded hook
    re-sent a release from inside every release, without end: on Python 3.13
    the chain stopped at the recursion limit (wait_for runs its coroutine
    inline), on 3.10 every level is a new task under wait_for and the test
    hung forever on the Jetson (2026-12-10). The bridge itself never re-enters
    like that."""
    holder = {"releases": []}

    async def release_after_balance_stand(target):
        if target == "balance_stand" and not holder["releases"]:
            holder["releases"].append(None)
            holder["releases"][0] = await holder["rig"].send("RELEASE_CONTROL", command_id="release-1")

    rig = await lying_rig(make_config, on_set=release_after_balance_stand)
    holder["rig"] = rig
    cmd = await rig.goto(accept=False)

    assert cmd.failure_reason.startswith("REJECTED_NAV_CANCELLED: a stop request landed during the stand-up")
    assert rig.goals() == []
    # The release itself went through, sending its recovery state once, and the
    # walk's `walk` step was never sent.
    [release] = holder["releases"]
    assert release.current_stage == "execution_completed", release.failure_reason
    assert rig.adapter.set_state_calls == ["balance_stand", "balance_stand"]


async def test_a_stand_up_that_fails_fails_the_walk_with_its_reason(make_config):
    rig = await lying_rig(make_config)
    original = rig.adapter.set_state

    async def refuse_walk(target, **_settle):
        if target == "walk":
            raise SdkExecutionError("'walk' timed out (current state: BALANCE_STAND)")
        await original(target)

    rig.adapter.set_state = refuse_walk
    cmd = await rig.goto(accept=False)

    assert cmd.current_stage == "execution_failed"
    assert "'walk' timed out" in cmd.failure_reason
    assert rig.adapter.set_state_calls == ["balance_stand"]
    assert rig.goals() == [] and rig.checks() == []


async def test_an_unreadable_state_is_left_to_the_walk_checks(make_config):
    """The gate read the state; the stand-up's own read fails: no stand-up,
    and the walk's /joy rule judges the state view (lying: refused)."""
    rig = await lying_rig(make_config)
    reads = []
    original = rig.adapter.get_sdk_state

    async def second_read_fails():
        reads.append(1)
        if len(reads) > 1:
            raise RuntimeError("not connected")
        return await original()

    rig.adapter.get_sdk_state = second_read_fails
    cmd = await rig.goto(accept=False)

    assert rig.adapter.set_state_calls == []
    assert cmd.failure_reason == "REJECTED_NAV_REFUSED: joy_unusable: robot in ready"


async def test_both_stand_up_chains_settle_on_the_reported_state(make_config):
    """A walk's stand-up and TAKE_CONTROL's warm-up ask the adapter for the
    faster settle (dobot_adapter.SETTLE_REPORTED_MARGIN_S)."""
    rig = await lying_rig(make_config)
    await rig.goto()
    assert rig.settles == [("balance_stand", True), ("walk", True)]

    rig = await lying_rig(make_config)
    cmd = await rig.send("TAKE_CONTROL")
    assert cmd.current_stage == "execution_completed", cmd.failure_reason
    assert rig.settles == [("balance_stand", True), ("walk", True)]
