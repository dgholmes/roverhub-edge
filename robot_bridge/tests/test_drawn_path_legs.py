"""A route leg that follows a drawn path (schema 0.0.42), end to end on fakes.

The leg's goal carries `path`: the bridge walks [where the robot stands,
*path, the waypoint] with FollowPath (the relay's `follow` line) instead of a
planned NavigateToPose (`goal`). If the drawn line is blocked the same attempt
falls back to a planned walk to the waypoint; a stop, a refusal or a safety
ending never does. Wired as test_route_missions wires it: real CommandSender,
SafetyManager, NavGoalController, NavSupervisor, MissionExecutor and
BridgeExecutorHost over test_nav_link's FakeProcess.
"""
import asyncio
import math
from types import SimpleNamespace
from typing import List

import pytest

from mission_executor import FOLLOW_FALLBACK_REASONS
from nav_goals import DRAWN_OPTION_ID, drawn_route, walk_end_xy
from test_command_sender import _zone_gate, nav_rig
from test_route_missions import OWNER, POINTS, RouteBridge, nav_step, settle

PATH = [[1.0, 1.0], [2.0, 1.0]]  # between wp-1 (1, 0) and wp-2 (3, 0)


def drawn_leg(waypoint="wp-2", path=PATH, yaw_rad=None, **kw):
    step = nav_step(waypoint, **kw)
    step["goal"]["path"] = path
    step["goal"]["yaw_rad"] = yaw_rad
    return step


class Nav2:
    """Answers each walk the bridge sends -- a planned `goal` or a drawn
    `follow` -- from a script, in order. A word succeeds, aborts, cancels;
    on success the position moves to the walk's end. Past the script every
    walk succeeds."""

    def __init__(self, rig, script: List[str]):
        self.rig = rig
        self.script = list(script)
        self.handled = 0
        self._task = asyncio.ensure_future(self._run())

    def walks(self):
        return [entry for entry in self.rig.proc.sent() if "goal" in entry or "follow" in entry]

    async def _run(self):
        while True:
            walks = self.walks()
            if len(walks) > self.handled:
                walk = walks[self.handled]
                self.handled += 1
                seq = self.rig.link.goal_seq
                self.rig.proc.say({"goal_state": "accepted", "goal": seq})
                await settle(10)
                word = self.script.pop(0) if self.script else "succeeded"
                if word == "succeeded":
                    if "goal" in walk:
                        end = (walk["goal"]["x"], walk["goal"]["y"])
                    else:
                        end = tuple(walk["follow"]["points"][-1])
                    self.rig.position.x_m, self.rig.position.y_m = end
                self.rig.proc.say({"goal_state": word, "goal": seq})
            await asyncio.sleep(0)

    def close(self):
        self._task.cancel()


async def bridge(make_config, **rig_kw):
    rig = await nav_rig(make_config, **rig_kw)
    rig.position.x_m, rig.position.y_m = 1.0, 0.0  # standing at wp-1
    return RouteBridge(rig)


def kinds_of(walks):
    return ["follow" if "follow" in w else "goal" for w in walks]


async def test_a_leg_with_a_drawn_path_follows_it_and_never_plans(make_config):
    b = await bridge(make_config)
    nav2 = Nav2(b.rig, [])
    # The relay's pose report: where AMCL has the robot, at wp-1.
    b.rig.proc.say({"pose": {"x": 1.0, "y": 0.0, "yaw": 0.0, "cov_xy": 0.04, "cov_yaw": 0.01, "t": 1.0}})
    await settle()
    try:
        assert (await b.start([drawn_leg(yaw_rad=0.5)])).current_stage == "execution_completed"
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("completed", None)
    walks = nav2.walks()
    assert kinds_of(walks) == ["follow"]
    follow = walks[0]["follow"]
    # From where the robot stood, through the drawn points, to the waypoint,
    # ending facing the waypoint's own heading.
    assert follow["points"] == [[1.0, 0.0], [1.0, 1.0], [2.0, 1.0], [3.0, 0.0]]
    assert follow["yaw"] == 0.5
    assert ("arrived", "wp-2") in b.kinds()
    assert b.rig.safety.control_owner is None


async def test_a_blocked_drawn_path_falls_back_to_a_planned_walk_in_the_same_attempt(make_config, caplog):
    b = await bridge(make_config)
    nav2 = Nav2(b.rig, ["aborted", "succeeded"])
    try:
        await b.start([drawn_leg()])
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("completed", None)
    walks = nav2.walks()
    assert kinds_of(walks) == ["follow", "goal"]
    assert (walks[1]["goal"]["x"], walks[1]["goal"]["y"]) == POINTS["wp-2"]
    # One attempt: no retry alert between the two walks.
    assert [e for e in b.events if e.kind == "alert"] == []
    assert "drawn path was blocked (nav2_aborted)" in caplog.text


async def test_each_retry_tries_the_drawn_path_again_then_blocks(make_config):
    b = await bridge(make_config)
    nav2 = Nav2(b.rig, ["aborted"] * 4)
    try:
        await b.start([drawn_leg(retries=1)])
        await b.until(lambda: b.executor.active_run is not None
                      and b.executor.active_run.paused_for == "blocked")
    finally:
        nav2.close()
    assert kinds_of(nav2.walks()) == ["follow", "goal", "follow", "goal"]
    assert b.executor.active_run.pause_reason == "nav2_aborted"


async def test_a_cancelled_follow_never_falls_back(make_config):
    b = await bridge(make_config)
    nav2 = Nav2(b.rig, ["canceled"])
    try:
        await b.start([drawn_leg(retries=0)])
        await b.until(lambda: b.executor.active_run is not None
                      and b.executor.active_run.paused_for == "blocked")
    finally:
        nav2.close()
    assert kinds_of(nav2.walks()) == ["follow"]
    assert b.executor.active_run.pause_reason == "nav2_canceled"


async def test_an_estop_during_a_follow_pauses_without_a_fallback(make_config):
    b = await bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start([drawn_leg()])
        await b.until(lambda: len(nav2.walks()) == 1 and b.rig.sup.armed)
        estop = await b.send("ESTOP", "operator-1")
        assert estop.current_stage == "execution_completed", estop.failure_reason
        await b.until(lambda: b.executor.active_run is not None
                      and b.executor.active_run.paused_for == "estop")
        await settle(200)
    finally:
        nav2.close()
    assert kinds_of(nav2.walks()) == ["follow"]


async def test_a_drawn_point_in_a_no_go_zone_refuses_the_leg(make_config):
    gate = _zone_gate(("z1", "no_go", "Server room", [(1.8, 0.8), (2.2, 0.8), (2.2, 1.2), (1.8, 1.2)]))
    b = await bridge(make_config, zone_gate=gate)
    nav2 = Nav2(b.rig, [])
    try:
        await b.start([drawn_leg()])
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("aborted", "navGoalForbidden")
    assert nav2.walks() == []
    assert b.rig.safety.control_owner != OWNER


async def test_a_leg_without_a_path_plans_as_before(make_config):
    b = await bridge(make_config)
    nav2 = Nav2(b.rig, [])
    try:
        await b.start([drawn_leg(path=None), drawn_leg("wp-3", path=[])])
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("completed", None)
    assert kinds_of(nav2.walks()) == ["goal", "goal"]


# -- the pure pieces ---------------------------------------------------------------

GOAL = SimpleNamespace(x_m=3.0, y_m=0.0)


def test_drawn_route_runs_from_the_robot_through_the_path_to_the_goal():
    route = drawn_route((1.0, 0.0), PATH, GOAL)
    assert route.option_id == DRAWN_OPTION_ID
    assert route.points == ((1.0, 0.0), (1.0, 1.0), (2.0, 1.0), (3.0, 0.0))
    assert route.length_m == pytest.approx(2.0 + math.sqrt(2.0))
    assert walk_end_xy(GOAL, route) == (3.0, 0.0)


def test_drawn_route_without_a_position_starts_at_the_first_point_and_drops_repeats():
    assert drawn_route(None, [[1.0, 1.0], [1.0, 1.0]], GOAL).points == ((1.0, 1.0), (3.0, 0.0))


@pytest.mark.parametrize("path", [None, [], [[float("nan"), 0.0]], [["x", 1.0]], [[3.0, 0.0]]])
def test_drawn_route_is_none_for_nothing_to_follow(path):
    start = None if path == [[3.0, 0.0]] else (1.0, 0.0)
    assert drawn_route(start, path, GOAL) is None


def test_the_fallback_reasons_are_leg_reasons_the_runner_knows():
    from program_runner import LEG_DISPOSITION
    assert FOLLOW_FALLBACK_REASONS <= set(LEG_DISPOSITION)
    # Never a stop or a safety ending.
    assert not FOLLOW_FALLBACK_REASONS & {"nav2_canceled", "estop", "operator_took_control", "leg_timeout",
                                         "localization_lost", "REJECTED_NOT_LOCALISED"}
