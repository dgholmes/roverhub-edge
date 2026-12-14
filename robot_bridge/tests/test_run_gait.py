"""Mission gait control, Task 6 (0.0.50): the run's gait override
(SET_RUN_GAIT, level ground only), applied to the legs a run walks. Stairs
are always RL: no stairs gait is set, stored, published or handed down.

Against test_mission_executor's FakeHost (no CommandSender, no SDK): the leg's
gait is what reaches host.navigate in step.goal.gait; the switch itself is
command_sender's (_switch_for_walk, test_nav_gait.py). The command's own path
through command_sender and the safety gate is at the end.
"""
import asyncio

import pytest

from mission_executor import MissionRejected
from run_gait import RunGait, trim_path
from shared.schemas.commands import NavGotoParams, SetRunGaitParams
from shared.schemas.missions import NavStep, StairsStep
from test_mission_executor import OWNER, RUN, FakeHost, Harness, cmd, settle


class GaitHost(FakeHost):
    def __init__(self):
        super().__init__()
        self.leg_gaits = []          # (waypoint, gait) per navigate()
        self.leg_paths = []          # the goal's path per navigate()
        self.leg_max_s = []
        self.stopped_legs = []       # stop_leg() reasons
        self.stairs_kwargs = []      # what host.stairs() was given

    async def navigate(self, step, owner):
        self.leg_gaits.append((step.waypointId, step.goal.gait))
        self.leg_paths.append(step.goal.path)
        self.leg_max_s.append(step.maxSeconds)
        return await super().navigate(step, owner)

    async def stop_leg(self, reason):
        self.stopped_legs.append(reason)
        for label, fut in list(self._pending):
            if label.startswith("leg:") and not fut.done():
                fut.set_result(("failed", reason, None))
                self._pending.remove((label, fut))

    async def stairs(self, step, owner, may_continue, level_gait=None, pending_level_gait=None):
        self.stairs_kwargs.append({"level_gait": level_gait, "pending": pending_level_gait})
        return await super().stairs(step, owner, may_continue)


def gait_harness():
    h = Harness()
    h.host = GaitHost()
    h.ex._host = h.host
    return h


def leg(waypoint, gait=None, path=None, max_s=60.0, retries=2):
    goal = NavGotoParams(x_m=1.0, y_m=2.0, yaw_rad=None, map_id="map-1", floor_id="0", gait=gait,
                         path=path)
    return NavStep(kind="navigate", blockId=f"wp:{waypoint}:go", label=waypoint, waypointId=waypoint,
                   goal=goal, maxSeconds=max_s, retries=retries)


def stairs(block="st"):
    return StairsStep(kind="stairs", blockId=block, label="Stairs", zoneId="s1", direction="up")


def set_gait(h, run_id=RUN, **kw):
    h.ex.set_run_gait(SetRunGaitParams(run_id=run_id, **kw))


async def finish_leg(h, waypoint, answer=("arrived", None, None)):
    h.host.finish(f"leg:{waypoint}", answer)
    await settle()


# --- RunGait and trim_path --------------------------------------------------------


def test_run_gait_precedence():
    g = RunGait()
    assert g.level_for("walk") == "walk" and g.level_for(None) is None
    g.set("flying_trot", False)
    assert g.level_for("walk") == "flying_trot"
    g.set(None, True)
    assert g.level_override is None and g.level_for("walk") == "walk"
    # No stairs override exists any more: stairs are always RL.
    assert not hasattr(g, "stairs_override") and not hasattr(g, "stairs_for")


def test_trim_path():
    trimmed = trim_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], (1.9, 0.5))
    assert trimmed[0] == pytest.approx((2.0, 0.5)) and trimmed[1:] == [(2.0, 2.0)]
    # Before the first point: the whole path.
    assert trim_path([(0.0, 0.0), (2.0, 0.0)], (-1.0, 0.0)) == [(0.0, 0.0), (2.0, 0.0)]
    # Past the end: just the end.
    assert trim_path([(0.0, 0.0), (2.0, 0.0)], (5.0, 1.0)) == [(2.0, 0.0)]


# --- precedence on the legs -------------------------------------------------------


async def test_override_beats_step():
    h = gait_harness()
    h.host.blocking.update({"a", "wp-2"})
    await h.ex.start(RUN, [leg("wp-1", gait="walk"), cmd("a"), leg("wp-2", gait="walk")], None)
    await settle()
    set_gait(h, level="rl")   # during the action: stored for the next leg
    h.host.finish("a")
    await settle()
    assert h.host.leg_gaits == [("wp-1", "walk"), ("wp-2", "rl")]
    assert h.host.stopped_legs == []
    await finish_leg(h, "wp-2")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_back_to_plan_clears_the_override():
    h = gait_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), leg("wp-1", gait="flying_trot")], None)
    await settle()
    set_gait(h, level="rl")
    assert h.ex.active_run.gait_override == "rl"
    set_gait(h, back_to_plan=True)
    assert h.ex.active_run.gait_override is None
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.host.leg_gaits == [("wp-1", "flying_trot")]


async def test_mid_leg_change_reissues_not_retry():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", gait="walk", retries=0)], None)
    await settle()
    set_gait(h, level="rl")
    await settle()
    assert h.host.stopped_legs == ["gait_change"]
    assert h.host.leg_gaits == [("wp-1", "walk"), ("wp-1", "rl")]
    run = h.ex.active_run
    assert run.status == "running" and run.paused_for is None
    # Not a retry, not a failure, not a pause: the runner never saw it.
    assert not [e for e in h.events if e.kind in ("step_retry", "step_failed", "paused", "step_skipped")]
    # The re-issue keeps the leg's own deadline (what is left of it).
    assert h.host.leg_max_s[1] <= h.host.leg_max_s[0]
    await finish_leg(h, "wp-1")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    assert h.ended() == ("completed", None)


async def test_two_quick_changes_one_switch_to_latest():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", gait="walk")], None)
    await settle()
    set_gait(h, level="rl")
    set_gait(h, level="flying_trot")
    await settle()
    assert h.host.stopped_legs == ["gait_change"]
    assert h.host.leg_gaits == [("wp-1", "walk"), ("wp-1", "flying_trot")]
    await finish_leg(h, "wp-1")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_a_change_to_the_gait_already_walked_reissues_nothing():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", gait="rl")], None)
    await settle()
    set_gait(h, level="rl")
    await settle()
    assert h.host.stopped_legs == [] and len(h.host.leg_gaits) == 1
    await finish_leg(h, "wp-1")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_a_drawn_path_is_reissued_trimmed():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    h.host.position_xy = lambda: (1.9, 0.5)
    await h.ex.start(RUN, [leg("wp-1", gait="walk", path=[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])], None)
    await settle()
    set_gait(h, level="rl")
    await settle()
    first, second = h.host.leg_paths
    assert first == [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
    assert second[0] == pytest.approx((2.0, 0.5)) and second[1:] == [(2.0, 2.0)]
    await finish_leg(h, "wp-1")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_change_on_flight_deferred():
    h = gait_harness()
    h.host.blocking.add("wp-2")
    await h.ex.start(RUN, [leg("wp-1", gait="walk"), stairs(), leg("wp-2", gait="walk")], None)
    await settle()
    assert h.ex.active_run.step_kind == "stairs"
    set_gait(h, level="flying_trot")
    run = h.ex.active_run
    assert run.gait_pending == "flying_trot"
    assert h.host.stopped_legs == []
    # The controller reads the run's wish at the next level ground.
    assert h.host.stairs_kwargs[0]["pending"]() == "flying_trot"
    h.host.finish("stairs:st", ("done", None))
    await settle()
    assert h.ex.active_run.gait_pending is None
    assert h.host.leg_gaits[-1] == ("wp-2", "flying_trot")
    await finish_leg(h, "wp-2")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_back_to_plan_on_stairs_is_pending_too():
    """back_to_plan made on a staircase: the plan's level gait is what the
    exit puts the robot in, at the floor past the staircase."""
    h = gait_harness()
    h.host.blocking.update({"a", "wp-2"})
    await h.ex.start(RUN, [leg("wp-1", gait="walk"), cmd("a"), stairs(), leg("wp-2", gait="walk")], None)
    await settle()
    set_gait(h, level="flying_trot")          # during the action, before the staircase
    h.host.finish("a")
    await settle()
    assert h.ex.active_run.step_kind == "stairs"
    assert h.host.stairs_kwargs[0]["level_gait"] == "flying_trot"
    set_gait(h, back_to_plan=True)
    assert h.ex.active_run.gait_pending == "walk"
    assert h.host.stairs_kwargs[0]["pending"]() == "walk"
    assert h.host.stopped_legs == []
    h.host.finish("stairs:st", ("done", None))
    await settle()
    assert h.ex.active_run.gait_pending is None
    assert h.host.leg_gaits[-1] == ("wp-2", "walk")
    await finish_leg(h, "wp-2")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_stairs_get_the_level_gait_of_the_last_leg_and_no_stairs_gait():
    h = gait_harness()
    await h.ex.start(RUN, [leg("wp-1", gait="flying_trot"), stairs()], None)
    await settle()
    kw = h.host.stairs_kwargs[0]
    assert kw["level_gait"] == "flying_trot" and "gait" not in kw
    h.host.finish("stairs:st", ("done", None))
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_estop_stores_not_applies():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", gait="walk")], None)
    await settle()
    await h.estop()
    set_gait(h, level="rl")
    await settle()
    assert h.host.stopped_legs == [] and len(h.host.leg_gaits) == 1
    assert h.ex.active_run.gait_override == "rl"
    h.release_estop()
    await h.ex.resume_paused(RUN, "operator-9")
    await settle()
    # The redone leg walks in the override.
    assert h.host.leg_gaits[-1] == ("wp-1", "rl")
    await finish_leg(h, "wp-1")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_operator_pause_stores_not_applies():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", gait="walk")], None)
    await settle()
    await h.take_control("operator-1")
    set_gait(h, level="rl")
    await settle()
    assert h.host.stopped_legs == []
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_stale_run_id_refused():
    h = gait_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), leg("wp-1")], None)
    await settle()
    with pytest.raises(MissionRejected) as err:
        set_gait(h, run_id="old-run", level="rl")
    assert err.value.code == "REJECTED_RUN_UNKNOWN"
    assert h.ex.active_run.gait_override is None
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
    with pytest.raises(MissionRejected):
        set_gait(h, level="rl")   # no run at all


async def test_program_run_level_refused():
    h = gait_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), stairs()], None)
    await settle()
    with pytest.raises(MissionRejected) as err:
        set_gait(h, level="rl")
    assert "a program has no walking legs" in err.value.message
    assert h.ex.active_run.gait_override is None
    set_gait(h, back_to_plan=True)   # nothing to clear, nothing refused
    assert h.ex.active_run.gait_override is None
    await h.ex.stop(RUN)
    await h.ex.wait_idle()


async def test_walk_gait_is_the_plans_level_with_the_override_winning():
    """walk_gait(owner): the gait of a walk the bridge builds itself (the walk
    home, RETURN) -- the plan's current level gait, the override first."""
    h = gait_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [leg("wp-1", gait="flying_trot"), cmd("a")], None)
    await settle()
    assert h.ex.walk_gait(OWNER) == "flying_trot"
    assert h.ex.walk_gait("operator-1") is None
    set_gait(h, level="rl")
    assert h.ex.walk_gait(OWNER) == "rl"
    h.host.finish("a")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


def test_approach_takes_the_next_legs_gait():
    from types import SimpleNamespace

    from mission_executor import _approach_step
    pose = SimpleNamespace(x_m=1.0, y_m=1.0, yaw_rad=0.0, map_id="map-1", floor_index=0)
    cp = SimpleNamespace(pose=pose, block_id="wp:wp-2:go", waypoint_id="wp-2", label="wp-2")
    steps = [leg("wp-1", gait="walk"), cmd("a"), leg("wp-2", gait="rl"), leg("wp-3", gait="flying_trot")]
    assert _approach_step(cp, steps).goal.gait == "rl"
    cp2 = SimpleNamespace(pose=pose, block_id="a", waypoint_id="wp-1", label="a")
    assert _approach_step(cp2, steps).goal.gait == "rl"   # the leg it walks back into


async def test_active_run_fields_published():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    changes = h.changes
    await h.ex.start(RUN, [leg("wp-1", gait="flying_trot"), stairs()], None)
    await settle()
    run = h.ex.active_run
    assert (run.planned_gait, run.gait_override, run.gait_pending) == ("flying_trot", None, None)
    # The stairs gait fields are gone from the wire (0.0.50).
    assert not {"planned_stairs_gait", "stairs_gait_override"} & set(run.model_dump())
    before = h.changes
    set_gait(h, level="rl")
    assert h.changes > before and h.ex.active_run.gait_override == "rl"
    assert changes <= h.changes
    await finish_leg(h, "wp-1")
    assert not {"planned_stairs_gait", "stairs_gait_override"} & set(h.ex.active_run.model_dump())
    h.host.finish("stairs:st", ("done", None))
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)


async def test_continued_part_keeps_override():
    h = gait_harness()
    h.host.blocking.add("a")
    await h.ex.start(RUN, [cmd("a"), leg("wp-1")], None)
    await settle()
    set_gait(h, level="rl")
    await h.ex.stop(RUN)
    await h.ex.wait_idle()
    carried = h.ex._carried_gait_for(RUN, 2)
    assert carried.level_override == "rl"
    assert h.ex._carried_gait_for(RUN, 1).level_override is None   # a first part starts clean
    assert h.ex._carried_gait_for("r2", 2).level_override is None  # another run's


# --- through the bridge: CommandSender, SafetyManager, the executor ----------------
from test_mission_integration import Bridge, walk  # noqa: E402


async def test_set_run_gait_from_any_operator_is_stored(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    assert b.executor.active_run is not None
    states = list(b.adapter.set_state_calls)
    ack = await b.send("SET_RUN_GAIT", initiated_by="operator-elsewhere",
                       params={"run_id": RUN, "back_to_plan": True})
    assert ack.current_stage == "execution_completed", ack.failure_reason
    assert b.executor.active_run.gait_override is None
    # Stored, never a state change from here.
    assert b.adapter.set_state_calls == states
    await b.send("STOP_MISSION", params={"run_id": RUN})
    await b.executor.wait_idle()


async def test_set_run_gait_refusals(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    level = await b.send("SET_RUN_GAIT", params={"run_id": RUN, "level": "rl"})
    assert "a program has no walking legs" in (level.failure_reason or "")
    stale = await b.send("SET_RUN_GAIT", params={"run_id": "old", "back_to_plan": True})
    assert (stale.failure_reason or "").startswith("REJECTED_RUN_UNKNOWN")
    bad = await b.send("SET_RUN_GAIT", params={"run_id": RUN})
    assert (bad.failure_reason or "").startswith("REJECTED_INVALID_PARAMS")
    # An older console's stairs-only change names no level gait: refused, nothing stored.
    old = await b.send("SET_RUN_GAIT", params={"run_id": RUN, "stairs": "walk"})
    assert (old.failure_reason or "").startswith("REJECTED_INVALID_PARAMS")
    # A program may never carry it as a step.
    own = await b.send("SET_RUN_GAIT", initiated_by=OWNER, params={"run_id": RUN, "back_to_plan": True})
    assert own.failure_reason and "REJECTED_NOT_ALLOWED_IN_MISSION" in own.failure_reason
    assert b.executor.active_run.gait_override is None
    await b.send("STOP_MISSION", params={"run_id": RUN})
    await b.executor.wait_idle()


async def test_set_run_gait_passes_the_estop_latch(make_config):
    b = Bridge(make_config)
    await b.start(walk("a"))
    await b.send("ESTOP")
    states = list(b.adapter.set_state_calls)
    ack = await b.send("SET_RUN_GAIT", params={"run_id": RUN, "back_to_plan": True})
    assert ack.current_stage == "execution_completed", ack.failure_reason
    assert b.executor.active_run.gait_override is None
    assert b.adapter.set_state_calls == states
    await b.send("STOP_MISSION", params={"run_id": RUN})
    await b.executor.wait_idle()


async def test_set_run_gait_is_checked_against_the_robot_type(make_config):
    b = Bridge(make_config)
    b.adapter.robot_type = "wheel"
    await b.start(walk("a"))
    level = await b.send("SET_RUN_GAIT", params={"run_id": RUN, "level": "rl"})
    assert (level.failure_reason or "").startswith("REJECTED_GAIT_NOT_FOR_ROBOT")
    trot = await b.send("SET_RUN_GAIT", params={"run_id": RUN, "level": "flying_trot"})
    assert (trot.failure_reason or "").startswith("REJECTED_GAIT_NOT_FOR_ROBOT")
    await b.send("STOP_MISSION", params={"run_id": RUN})
    await b.executor.wait_idle()


async def test_a_mission_walk_naming_no_gait_takes_the_types_default(make_config):
    """An older backend's leg, or a walk home before any leg: never whatever
    gait the robot was left in."""
    b = Bridge(make_config)
    b.adapter._sdk_state = "flying_trot"
    goal = NavGotoParams(x_m=1.0, y_m=0.0, map_id="m", floor_id="0")
    assert await b.sender._walk_gait(goal, "quad", OWNER) == "walk"
    assert await b.sender._walk_gait(goal, "wheel", OWNER) == "wheel_loco"
    # A tapped goal keeps the gait the robot is in.
    assert await b.sender._walk_gait(goal, "quad", "operator-dev") == "flying_trot"


async def test_stop_walk_ends_a_walk_still_standing_up(make_config):
    b = Bridge(make_config)
    before = b.sender._nav_cancels
    await b.sender.stop_walk("gait_change")
    assert b.sender._nav_cancels == before + 1


def test_the_host_points_the_stairs_controller_at_the_runs_level_gait():
    from types import SimpleNamespace

    from mission_executor import BridgeExecutorHost
    controller = SimpleNamespace(pending_level_gait=lambda: None)
    hybrid = SimpleNamespace(controller=controller, unsupported_reason=lambda _t: None)
    host = BridgeExecutorHost(None, None, lambda: None, None, stairs_traversal=hybrid)
    host._set_pending_level_gait(lambda: "rl")
    assert controller.pending_level_gait() == "rl"
    host._set_pending_level_gait(None)
    assert controller.pending_level_gait() is None


async def test_a_stairs_goal_never_takes_the_runs_level_gait():
    """The host's leg path for a staircase's Nav2 goals: always RL, whatever
    the goal names (or none) -- never the run's level gait, which
    command_sender would give a goal naming none, and never walk."""
    from types import SimpleNamespace

    from mission_executor import BridgeExecutorHost
    host = BridgeExecutorHost(SimpleNamespace(nav_map_id="m", nav_floor_index=0), None, lambda: None, None)
    sent = []

    async def walk_leg(step, owner, **_kw):
        sent.append(step.goal.gait)
        return ("arrived", None, None)
    host._walk_leg = walk_leg
    goal = SimpleNamespace(x=0.0, y=0.0, yaw=0.0, floor=0, label="g", tolerance_m=0.3, max_s=30.0,
                           max_speed_mps=None, command_id=None, gait=None)
    await host._stairs_walk(goal, OWNER)
    for other in ("rl", "walk", "flying_trot"):
        goal.gait = other
        await host._stairs_walk(goal, OWNER)
    assert sent == ["rl", "rl", "rl", "rl"]


async def test_a_change_and_back_before_the_leg_wakes_reissues_nothing():
    h = gait_harness()
    h.host.blocking.add("wp-1")
    await h.ex.start(RUN, [leg("wp-1", gait="walk")], None)
    await settle()
    set_gait(h, level="rl")
    set_gait(h, back_to_plan=True)
    await settle()
    assert h.host.stopped_legs == [] and len(h.host.leg_gaits) == 1
    # A later change on the same leg is still seen.
    set_gait(h, level="flying_trot")
    await settle()
    assert h.host.stopped_legs == ["gait_change"]
    assert h.host.leg_gaits[-1] == ("wp-1", "flying_trot")
    await finish_leg(h, "wp-1")
    await asyncio.wait_for(h.ex.wait_idle(), 2.0)
