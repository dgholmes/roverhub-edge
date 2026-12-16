"""Route missions on the nav path, end to end on fakes (0.0.16).

Real CommandSender, SafetyManager, NavGoalController, NavSupervisor,
MissionExecutor and BridgeExecutorHost, wired as main.py wires them; the Nav2
relay child is test_nav_link's FakeProcess and the robot test_command_sender's
stub (via its `_NavRig`). A small scripted "Nav2" answers each goal the bridge
sends -- accepted, then a terminal word -- and moves the position the bridge
reads to the goal when it says succeeded, as the robot walking there would.

What this proves that the unit tests cannot: that a NavStep really reaches the
robot through the one nav path under the mission's own hold, and that retry,
the blocked pause and its hand-back, RESUME, Take control / Release & resume
and E-Stop line up across the five modules.
"""
import asyncio
from typing import List, Optional

import pytest

from mission_executor import BridgeExecutorHost, MissionExecutor
from program_runner import RobotView
from run_reporter import RunReporter
from shared.schemas.commands import Command
from test_command_sender import NAV_MAP, nav_rig

RUN = "r1"
OWNER = f"mission:{RUN}"
POINTS = {"wp-1": (1.0, 0.0), "wp-2": (3.0, 0.0), "wp-3": (3.0, 2.0)}


def nav_step(waypoint: str, **kw) -> dict:
    x, y = POINTS[waypoint]
    return {"kind": "navigate", "blockId": f"wp:{waypoint}:go", "label": waypoint,
            "waypointId": waypoint, "retryWaitS": 0.0, "maxSeconds": 30.0,
            "goal": {"x_m": x, "y_m": y, "yaw_rad": None, "map_id": NAV_MAP, "floor_id": "0"}, **kw}


def snapshot(waypoint: str) -> dict:
    return {"kind": "command", "blockId": f"wp:{waypoint}:a0", "label": "Photo", "type": "SNAPSHOT",
            "params": {"camera": "front"}}


async def settle(n: int = 60) -> None:
    for _ in range(n):
        await asyncio.sleep(0)


class Nav2:
    """Answers each goal the bridge sends, from a script, in order: a word
    ("succeeded", "aborted") or "hold" (accepted, then nothing until the test
    acts). Past the script's end every goal succeeds."""

    def __init__(self, rig, script: List[str]):
        self.rig = rig
        self.script = list(script)
        self.handled = 0
        self.held: Optional[int] = None
        self._task = asyncio.ensure_future(self._run())

    async def _run(self):
        while True:
            goals = self.rig.goals()
            if len(goals) > self.handled:
                goal = goals[self.handled]
                self.handled += 1
                seq = self.rig.link.goal_seq
                self.rig.proc.say({"goal_state": "accepted", "goal": seq})
                await settle(10)
                word = self.script.pop(0) if self.script else "succeeded"
                if word == "hold":
                    self.held = seq
                    continue
                if word == "succeeded":
                    self.rig.position.x_m, self.rig.position.y_m = goal["x"], goal["y"]
                self.rig.proc.say({"goal_state": word, "goal": seq})
            await asyncio.sleep(0)

    def close(self):
        self._task.cancel()


class RouteBridge:
    def __init__(self, rig):
        self.rig = rig
        self.events = []
        self.states = []
        self.snapshots = []

        def capture(camera):
            self.snapshots.append(camera)
            return {"snapshot_id": f"snap-{len(self.snapshots)}", "camera": camera}

        rig.sender._snapshot_capturer = capture

        # What the executor's watch reads; a test changes it to end a run.
        self.view = dict(posture="upright", state_age_s=0.0)

        def robot_view():
            return RobotView(sdk_connected=True, abstract_state="STAND", sdk_state="balance_stand",
                             battery_percent=rig.battery, obstacle_avoidance=False, **self.view)

        self.host = BridgeExecutorHost(rig.sender, rig.safety, robot_view, rig.adapter,
                                       robot_id="robot-dev-01", nav=rig.nav, position=rig.position)
        self.executor = MissionExecutor(
            self.host,
            lambda run_id: RunReporter(run_id, self.events.append, lambda rid, evs: None,
                                       lambda: "2026-11-11T00:00:00Z"),
            on_change=self._on_change,
        )
        rig.sender.attach_mission_executor(self.executor)

    def _on_change(self):
        active = self.executor.active_run
        self.states.append(None if active is None else active.model_copy())

    async def send(self, type_, who, params=None, command_id=None) -> Command:
        command = Command(command_id=command_id or f"c-{type_}-{len(self.events)}", robot_id="robot-dev-01",
                          type=type_, label=type_, params=params, initiated_by=who)
        done = await self.rig.sender.handle_command(command)
        await settle()
        return done

    async def start(self, steps):
        return await self.send("START_MISSION", "operator-1",
                               {"run_id": RUN, "steps": steps, "max_duration_s": None})

    async def until(self, predicate, timeout=3.0):
        deadline = asyncio.get_running_loop().time() + timeout
        while not predicate():
            assert asyncio.get_running_loop().time() < deadline, [(e.kind, e.reason, e.message) for e in self.events]
            await asyncio.sleep(0.001)

    def kinds(self):
        return [(e.kind, e.waypoint_id) for e in self.events]

    def ended(self):
        ends = [e for e in self.events if e.kind == "run_ended"]
        return (ends[0].result, ends[0].reason) if ends else None


async def route_bridge(make_config):
    rig = await nav_rig(make_config)
    rig.position.x_m, rig.position.y_m = 0.0, 0.0
    return RouteBridge(rig)


ROUTE = [nav_step("wp-1"), nav_step("wp-2"), snapshot("wp-2"), nav_step("wp-3")]


async def test_a_three_leg_route_with_a_retried_leg_and_a_photo(make_config):
    b = await route_bridge(make_config)
    nav2 = Nav2(b.rig, ["succeeded", "aborted", "aborted", "succeeded"])
    try:
        assert (await b.start(ROUTE)).current_stage == "execution_completed"
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()

    assert b.ended() == ("completed", None)
    assert [(g["x"], g["y"]) for g in b.rig.goals()] == [
        POINTS["wp-1"], POINTS["wp-2"], POINTS["wp-2"], POINTS["wp-2"], POINTS["wp-3"]]
    assert b.snapshots == ["front"]
    assert b.kinds() == [
        ("run_started", None),
        ("step_started", "wp-1"), ("step_done", "wp-1"), ("arrived", "wp-1"),
        ("step_started", "wp-2"), ("alert", "wp-2"), ("alert", "wp-2"),
        ("step_done", "wp-2"), ("arrived", "wp-2"),
        ("step_started", "wp-2"), ("step_done", "wp-2"),   # the photo, at wp-2
        ("step_started", "wp-3"), ("step_done", "wp-3"), ("arrived", "wp-3"),
        ("run_ended", None),
    ]
    alerts = [e.reason for e in b.events if e.kind == "alert"]
    assert alerts == ["nav2_aborted", "nav2_aborted"]
    arrived = [e for e in b.events if e.kind == "arrived"]
    assert [(e.position.x_m, e.position.y_m) for e in arrived] == [
        POINTS["wp-1"], POINTS["wp-2"], POINTS["wp-3"]]
    # The mission held the robot throughout, and gave it back at the end.
    assert all(s is None or s.run_id == RUN for s in b.states)
    assert b.rig.safety.control_owner is None
    legs = [s for s in b.states if s is not None and s.step_kind == "navigate"]
    assert {s.waypoint_id for s in legs} == {"wp-1", "wp-2", "wp-3"}


async def test_a_leg_that_stays_blocked_pauses_hands_back_and_resumes_on_retry(make_config):
    b = await route_bridge(make_config)
    nav2 = Nav2(b.rig, ["succeeded", "aborted", "aborted", "aborted"])
    try:
        await b.start(ROUTE)
        await b.until(lambda: b.executor.active_run is not None
                      and b.executor.active_run.paused_for == "blocked"
                      and b.rig.safety.control_owner is None)
        active = b.executor.active_run
        assert (active.status, active.paused_for, active.pause_reason) == (
            "paused", "blocked", "nav2_aborted")
        assert (active.waypoint_id, active.step_kind) == ("wp-2", "navigate")
        # Handed back: standing (balance_stand), nobody holding it.
        assert b.rig.adapter.set_state_calls[-1] == "balance_stand"
        paused = [e for e in b.events if e.kind == "paused"]
        assert [(e.waypoint_id, e.reason) for e in paused] == [("wp-2", "nav2_aborted")]

        resume = await b.send("RESUME", "operator-2", {"run_id": RUN})
        assert resume.current_stage == "execution_completed", resume.failure_reason
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()

    assert b.ended() == ("completed", None)
    resumed = [e for e in b.events if e.kind == "resumed"]
    assert [(e.actor, e.waypoint_id) for e in resumed] == [("operator-2", "wp-2")]
    kinds = [k for k, _ in b.kinds()]
    assert kinds.index("paused") < kinds.index("resumed")
    assert ("arrived", "wp-2") in b.kinds() and ("arrived", "wp-3") in b.kinds()
    assert len(b.rig.goals()) == 6  # wp-1, wp-2 x3, the redo, wp-3


async def test_resume_is_refused_while_the_run_is_not_blocked(make_config):
    b = await route_bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start(ROUTE)
        await b.until(lambda: nav2.held is not None)
        refused = await b.send("RESUME", "operator-2", {"run_id": RUN})
        # The mission holds the robot mid-leg: the gate says so first.
        assert refused.failure_reason == "REJECTED_NOT_CONTROL_OWNER"
        await b.send("STOP_MISSION", "operator-2", {"run_id": RUN})
        await b.until(lambda: b.ended() is not None)
        refused = await b.send("RESUME", "operator-2", {"run_id": RUN})
        assert refused.failure_reason.startswith("REJECTED_NOT_BLOCKED")
        refused = await b.send("RESUME", "operator-2", {})
        assert refused.failure_reason.startswith("REJECTED_INVALID_PARAMS")
    finally:
        nav2.close()


async def test_take_control_mid_leg_pauses_and_release_and_resume_redoes_the_leg(make_config):
    b = await route_bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start(ROUTE)
        await b.until(lambda: nav2.held is not None)
        take = await b.send("TAKE_CONTROL", "operator-3")
        assert take.current_stage == "execution_completed", take.failure_reason
        active = b.executor.active_run
        assert (active.status, active.paused_for) == ("paused", "operator")
        assert b.rig.safety.control_owner == "operator-3"
        assert b.rig.nav.status.state == "canceled"   # the leg's goal was cut
        assert b.rig.nav.status.reason == "operator took control"

        release = await b.send("RELEASE_CONTROL", "operator-3", {"resume_run": True})
        assert release.current_stage == "execution_completed"
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()

    assert b.ended() == ("completed", None)
    assert [(g["x"], g["y"]) for g in b.rig.goals()][:2] == [POINTS["wp-1"], POINTS["wp-1"]]
    kinds = b.kinds()
    assert kinds.index(("paused", "wp-1")) < kinds.index(("resumed", "wp-1"))
    assert [e for e in b.events if e.kind == "alert"] == []  # a take-over is not a retry


async def test_an_estop_mid_leg_pauses_the_run_and_resume_redoes_the_leg(make_config):
    """E-Stop pauses the run (2026-11-26; until then it ended it `estop`).
    The leg's goal ends `estop` and is not retried; after Release E-Stop a
    Resume from any operator re-plans the same leg from where the robot
    stands, and the route carries on."""
    b = await route_bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start(ROUTE)
        await b.until(lambda: nav2.held is not None)
        estop = await b.send("ESTOP", "operator-4")
        assert estop.current_stage == "execution_completed"
        await settle(200)

        active = b.executor.active_run
        assert (active.status, active.paused_for, active.waypoint_id) == ("paused", "estop", "wp-1")
        assert b.rig.nav.status.reason == "estop"
        assert len(b.rig.goals()) == 1
        assert [e for e in b.events if e.kind == "alert"] == []
        assert [(e.kind, e.waypoint_id) for e in b.events if e.kind == "paused"] == [("paused", "wp-1")]
        assert b.rig.safety.control_owner is None
        refused = await b.send("RESUME", "operator-5", {"run_id": RUN})
        assert refused.failure_reason == "REJECTED_ESTOP"

        reset = await b.send("RESET_ESTOP", "operator-4")
        assert reset.current_stage == "execution_completed"
        resume = await b.send("RESUME", "operator-5", {"run_id": RUN})
        assert resume.current_stage == "execution_completed", resume.failure_reason
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()

    assert b.ended() == ("completed", None)
    assert [(g["x"], g["y"]) for g in b.rig.goals()][:2] == [POINTS["wp-1"], POINTS["wp-1"]]
    assert [(e.actor, e.waypoint_id) for e in b.events if e.kind == "resumed"] == [("operator-5", "wp-1")]
    assert ("arrived", "wp-3") in b.kinds()


@pytest.mark.parametrize("program, code", [
    # A program may not drive blind on a bridge that runs nav.
    ([{"kind": "command", "blockId": "w", "label": "w", "type": "LINE_WALK",
       "params": {"direction": "forward", "distance": 1.0}}], "REJECTED_BLIND_MOTION"),
    ([{"kind": "command", "blockId": "c", "label": "c", "type": "CIRCLE", "params": {}}],
     "REJECTED_BLIND_MOTION"),
    ([{"kind": "command", "blockId": "v", "label": "v", "type": "VELOCITY_SEQUENCE",
       "params": {"steps": [[0.0, 0.2, 0.0, 1.0]]}}], "REJECTED_BLIND_MOTION"),
    ([nav_step("wp-1", goal={"x_m": 1.0, "y_m": 0.0, "yaw_rad": None, "map_id": "map-other",
                             "floor_id": "0"})], "REJECTED_NAV_MAP_MISMATCH"),
    # A program CommandStep(NAV_GOTO), or RESUME, inside a repeat.
    ([{"kind": "repeat", "blockId": "r", "label": "r", "times": 2, "body": [
        {"kind": "command", "blockId": "n", "label": "n", "type": "NAV_GOTO", "params": {}}]}],
     "REJECTED_INVALID_PROGRAM"),
    ([{"kind": "repeat", "blockId": "r", "label": "r", "times": 2, "body": [
        {"kind": "command", "blockId": "n", "label": "n", "type": "RESUME", "params": {}}]}],
     "REJECTED_INVALID_PROGRAM"),
])
async def test_start_refuses_what_a_nav_bridge_must_not_run(make_config, program, code):
    b = await route_bridge(make_config)
    started = await b.start(program)
    assert started.failure_reason.startswith(code + ":"), started.failure_reason
    assert b.rig.goals() == [] and b.executor.active_run is None
    assert b.rig.safety.control_owner is None


async def test_start_allows_rotation_in_place_and_turning_on_the_spot(make_config):
    b = await route_bridge(make_config)
    program = [{"kind": "command", "blockId": "r", "label": "r", "type": "ROTATE",
                "params": {"direction": "left", "angle": 30.0}},
               {"kind": "command", "blockId": "v", "label": "v", "type": "VELOCITY_SEQUENCE",
                "params": {"steps": [[0.0, 0.0, 0.5, 1.0]]}}]
    started = await b.start(program)
    assert started.current_stage == "execution_completed", started.failure_reason
    await b.until(lambda: b.ended() is not None)


@pytest.mark.parametrize("setup, code", [
    (lambda rig: setattr(rig.position, "quality", "lost"), "REJECTED_NAV_REFUSED: localization_lost"),
    (lambda rig: rig.safety.__setattr__("posture_source", lambda: "fallen"),
     "REJECTED_NAV_REFUSED: robot_fallen"),
])
async def test_a_route_is_refused_up_front_when_the_robot_could_not_walk(make_config, setup, code):
    b = await route_bridge(make_config)
    setup(b.rig)
    started = await b.start(ROUTE)
    assert started.failure_reason.startswith(code), started.failure_reason
    assert b.rig.goals() == [] and b.executor.active_run is None


@pytest.mark.parametrize("end, reason", [
    (lambda b: b.view.update(state_age_s=9.0), "unreachable"),
    (lambda b: b.view.update(posture="fallen"), "fallen"),
    (lambda b: b.rig.__setattr__("battery", 5.0), "lowBattery"),
])
async def test_the_runs_watch_ends_it_mid_leg_and_cuts_the_legs_goal(make_config, end, reason):
    b = await route_bridge(make_config)
    b.executor._min_battery_pct = 15.0
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start(ROUTE)
        await b.until(lambda: nav2.held is not None)
        end(b)
        await b.until(lambda: b.ended() is not None, timeout=5.0)
    finally:
        nav2.close()
    assert b.ended() == ("aborted", reason)
    assert b.rig.nav.status.state == "canceled"   # stop_all_motion reached the goal
    assert len(b.rig.goals()) == 1 and not b.rig.sup.armed


async def test_stop_mission_mid_leg_cuts_the_goal(make_config):
    b = await route_bridge(make_config)
    nav2 = Nav2(b.rig, ["hold"])
    try:
        await b.start(ROUTE)
        await b.until(lambda: nav2.held is not None)
        await b.send("STOP_MISSION", "operator-2", {"run_id": RUN})
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("aborted", "stopped")
    assert (b.rig.nav.status.state, b.rig.nav.status.reason) == ("canceled", "Stop mission")
    assert b.rig.safety.control_owner is None


async def test_a_leg_refused_by_the_supervisor_pauses_with_the_supervisors_own_reason(make_config):
    """Lost after the first leg: each try at the second is refused before it
    reaches Nav2, and the blocked pause names the supervisor's reason, as a
    goal it ends mid-walk would -- not the NAV_GOTO's REJECTED_ wrapper."""
    b = await route_bridge(make_config)
    position = b.rig.position
    del position.quality  # from here a property: lost once the run is on its way to wp-2

    class LostOnTheSecondLeg(type(position)):
        @property
        def quality(self):
            active = b.executor.active_run
            return "lost" if active is not None and active.waypoint_id == "wp-2" else "localized"

    position.__class__ = LostOnTheSecondLeg
    nav2 = Nav2(b.rig, [])
    try:
        await b.start(ROUTE)
        await b.until(lambda: b.executor.active_run is not None
                      and b.executor.active_run.paused_for == "blocked")
    finally:
        nav2.close()
    active = b.executor.active_run
    assert (active.waypoint_id, active.pause_reason) == ("wp-2", "localization_lost")
    assert [e.reason for e in b.events if e.kind == "alert"] == ["localization_lost"] * 2
    assert len(b.rig.goals()) == 1  # nothing after wp-1 reached Nav2
    await b.send("STOP_MISSION", "operator-2", {"run_id": RUN})


async def test_a_leg_refused_not_localised_waits_for_the_idle_relocalisation_then_walks(make_config):
    """Pictlab 2026-11-24, end to end: the pre-walk check refuses the leg
    (REJECTED_NOT_LOCALISED), the run does not pause but waits with the robot
    standing and no goal held, the relay's idle re-localisation reseeds the
    pose, and the leg is retried at once -- its pre-walk check passing now."""
    from nav_relay_process import idle_relocalise_line
    from test_command_sender import _ok_check
    from test_nav_resume import _lost_check

    b = await route_bridge(make_config)
    answers = [_lost_check]
    b.rig.check_answer = lambda request: (answers.pop(0) if answers else _ok_check)(request)
    nav2 = Nav2(b.rig, [])

    async def keep_scans_fresh():
        # The relay keeps reporting its scans; the wait runs on real time here.
        while True:
            b.rig.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
            await asyncio.sleep(0.02)

    scans = asyncio.ensure_future(keep_scans_fresh())
    try:
        await b.start([nav_step("wp-1", retries=1)])
        await b.until(lambda: any(e.kind == "alert" and e.reason == "waiting_to_relocalise" for e in b.events))
        assert b.rig.goals() == []          # refused before anything reached Nav2
        assert b.executor.active_run.status == "running"
        # 0.0.58: the console is told what the robot stands still for.
        waiting = b.executor.active_run
        assert waiting.waiting_for == "position"
        assert waiting.waiting_reason.startswith("REJECTED_NOT_LOCALISED")
        assert waiting.waiting_until is not None
        assert not b.rig.nav.active          # no goal held: the idle check may run
        assert b.rig.safety.control_owner == OWNER
        b.rig.proc.say(idle_relocalise_line("reseeded", None, (0.0, 0.0, 0.0), (0.18, 0.0, 0.0), 0.93, 0.76, 0))
        await b.until(lambda: b.ended() is not None)
    finally:
        scans.cancel()
        nav2.close()
    assert b.ended() == ("completed", None)
    assert len(b.rig.goals()) == 1 and len(b.rig.checks()) == 2
    assert [e.reason for e in b.events if e.kind == "alert"] == ["waiting_to_relocalise"]
    assert not any(e.kind == "paused" for e in b.events)
    # The wait was published, then cleared once the position was confirmed.
    waits = [st.waiting_for for st in b.states if st is not None]
    assert "position" in waits and waits[-1] is None


async def test_take_control_while_a_leg_waits_for_its_position_pauses_the_run(make_config):
    b = await route_bridge(make_config)
    from test_nav_resume import _lost_check

    b.rig.check_answer = _lost_check
    nav2 = Nav2(b.rig, [])
    try:
        await b.start([nav_step("wp-1", retries=1)])
        await b.until(lambda: any(e.kind == "alert" and e.reason == "waiting_to_relocalise" for e in b.events))
        await b.send("TAKE_CONTROL", "operator-2")
        await b.until(lambda: b.executor.active_run is not None and b.executor.active_run.status == "paused")
        assert b.executor.active_run.paused_for == "operator"
        assert b.rig.safety.control_owner == "operator-2"
        # A pause ends the wait: a paused run is not "waiting for its position".
        assert b.executor.active_run.waiting_for is None
        assert b.executor.active_run.waiting_until is None
        await b.send("STOP_MISSION", "operator-2", {"run_id": RUN})
        await b.until(lambda: b.ended() is not None)
    finally:
        nav2.close()
    assert b.ended() == ("aborted", "stopped")
    assert b.rig.goals() == []


# =============================================================================
# Battery return (0.0.46): the walk home goes through the sender as the run's
# own RETURN (purpose "battery_return"), and the part ends suspended at home,
# lying down, released.
# =============================================================================

BATTERY_HOME = {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "map_id": NAV_MAP, "floor_id": "0"}


async def test_battery_return_walks_home_through_return_and_suspends(make_config, monkeypatch):
    import mission_executor
    monkeypatch.setattr(mission_executor, "WALK_CHECK_S", 0.4)
    monkeypatch.setattr(mission_executor, "HOME_PLAN_EVERY_S", 0.4)
    b = await route_bridge(make_config)
    b.executor._min_battery_pct = 15.0

    async def no_relay(goal, start=None):   # the relay not answering: straight lines
        return None

    b.host.plan_length = no_relay
    b.rig.battery = 95.0
    nav2 = Nav2(b.rig, ["hold", "succeeded"])

    async def keep_scans_fresh():   # the walk home's pre-walk check runs on real time
        while True:
            b.rig.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
            await asyncio.sleep(0.02)

    scans = asyncio.ensure_future(keep_scans_fresh())
    try:
        params = {"run_id": RUN, "steps": ROUTE, "max_duration_s": None, "home": BATTERY_HOME,
                  "battery": {"enabled": True, "arrive_min_pct": 90.0, "margin": 1.3}}
        started = await b.send("START_MISSION", "operator-1", params)
        assert started.current_stage == "execution_completed", started.failure_reason
        await b.until(lambda: nav2.held is not None)
        b.rig.position.x_m = 0.5
        b.rig.battery = 85.0          # under 90 - 3 with home 0.75 m away
        await b.until(lambda: b.ended() is not None, timeout=8.0)
    finally:
        scans.cancel()
        nav2.close()
    assert b.ended() == ("suspended", "batteryReturn")
    goals = b.rig.goals()
    assert (goals[-1]["x"], goals[-1]["y"]) == (0.0, 0.0)
    kinds = [k for k, _ in b.kinds()]
    assert "battery_return_started" in kinds and "battery_return_arrived" in kinds
    assert kinds.index("checkpoint") < kinds.index("battery_return_started")
    assert b.rig.safety.control_owner is None
    assert any(s is not None and s.phase == "battery_return" for s in b.states)
    assert any("ready" in str(c) for c in b.rig.adapter.call_log)   # lying down at home
    sent = [c for c in b.rig.adapter.call_log if "passive" in str(c)]
    assert sent == []


async def test_s1_on_the_walk_home_no_other_mission_command_reaches_the_robot(make_config, monkeypatch):
    """Review S1: a program step (here a photo, as one parked in its pre-check
    would be) sent as the mission while it walks home is refused like a
    paused run's; the walk home's own goal stays the only one."""
    import mission_executor
    monkeypatch.setattr(mission_executor, "WALK_CHECK_S", 0.4)
    monkeypatch.setattr(mission_executor, "HOME_PLAN_EVERY_S", 0.4)
    b = await route_bridge(make_config)
    b.executor._min_battery_pct = 15.0

    async def no_relay(goal, start=None):
        return None

    b.host.plan_length = no_relay
    b.rig.battery = 95.0
    nav2 = Nav2(b.rig, ["hold", "hold"])

    async def keep_scans_fresh():
        while True:
            b.rig.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
            await asyncio.sleep(0.02)

    scans = asyncio.ensure_future(keep_scans_fresh())
    try:
        params = {"run_id": RUN, "steps": ROUTE, "max_duration_s": None, "home": BATTERY_HOME,
                  "battery": {"enabled": True, "arrive_min_pct": 90.0, "margin": 1.3}}
        await b.send("START_MISSION", "operator-1", params)
        await b.until(lambda: nav2.held is not None)
        held = nav2.held
        b.rig.position.x_m = 0.5
        b.rig.battery = 85.0
        await b.until(lambda: nav2.held is not None and nav2.held != held, timeout=8.0)
        assert b.rig.nav.status.purpose == "battery_return"
        photo = await b.send("SNAPSHOT", OWNER, {"camera": "front"})
        assert photo.current_stage != "execution_completed"
        assert b.snapshots == []
        await b.send("STOP_MISSION", "operator-1", {"run_id": RUN})
        await b.until(lambda: b.ended() is not None)
    finally:
        scans.cancel()
        nav2.close()
    assert b.ended() == ("aborted", "stopped")
    assert b.rig.nav.status.state == "canceled"
