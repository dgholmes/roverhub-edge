"""Battery return (0.0.46, stage 1a: routes on one floor) in the mission
executor: the decision before a leg and while walking, the walk home, its
endings, crossing SAFETY_MIN_BATTERY_PCT, and a continued part.

Against tests/test_mission_executor.py's FakeHost and VirtualClock, extended
with what a battery return asks of the host (plan_length, position_xy,
walk_home, say). Path lengths are straight lines unless a test says
otherwise. Every wait is for a condition (`until`), never a scheduling order.

Numbers, with the default profile (0.6 %/min upright, 0.2 m/s, 60 s fixed):
a 10 m walk costs 1.1 %, 20 m 1.6 %, 30 m 2.1 %.
"""
import asyncio
import math

import pytest
from pydantic import TypeAdapter

from mission_executor import MissionExecutor, MissionRejected
from nav_link import PlanLength
from run_reporter import RunReporter
from shared.schemas.missions import ProgramStep
from shared.schemas.runs import StartMissionPartParams
from tests.test_mission_executor import FakeHost, VirtualClock, settle, view

RUN = "r1"
OWNER = f"mission:{RUN}"
MAP = "map-1"
STEPS = TypeAdapter(list[ProgramStep])
HOME = {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "map_id": MAP, "floor_id": "0"}


def leg(wp, x, y, path=None):
    return {"kind": "navigate", "blockId": f"wp:{wp}:go", "label": f"Waypoint {wp}", "waypointId": wp,
            "goal": {"x_m": x, "y_m": y, "yaw_rad": None, "map_id": MAP, "floor_id": "0", "path": path},
            "retries": 0}


def gait(wp):
    return {"kind": "command", "blockId": f"wp:{wp}:gait", "label": f"Waypoint {wp}", "type": "SET_STATE",
            "params": {"state": "flying_trot"}}


def photo(wp):
    return {"kind": "command", "blockId": f"wp:{wp}:a0", "label": "Photo", "type": "SNAPSHOT",
            "params": {"camera": "front"}}


# Home at the origin; out along x and back.
ROUTE = STEPS.validate_python([
    leg("1", 10.0, 0.0), photo("1"),
    leg("2", 20.0, 0.0), photo("2"),
    leg("3", 30.0, 0.0),
])


def part_params(**over):
    base = {"home": HOME, "battery": {"enabled": True, "arrive_min_pct": 20.0, "margin": 1.3}}
    base.update(over)
    return StartMissionPartParams.model_validate(base)


class BatteryHost(FakeHost):
    def __init__(self):
        super().__init__()
        self.pos = (0.0, 0.0)
        self.no_route = set()  # goals (x, y) with no path
        self.plan_down = False  # the relay not answering
        self.home_answers = []  # walk_home answers in order, then arrived
        self.home_walks = []
        self.home_ids = []
        self.home_blocking = False
        self._home_fut = None
        self.said = []
        self.on_arrive = {}  # waypoint id -> callable, run on arrival

    async def plan_length(self, goal, start=None):
        if self.plan_down:
            return None
        if tuple(goal) in self.no_route:
            return PlanLength(None, None, "no_route")
        sx, sy = start if start is not None else self.pos
        return PlanLength(math.hypot(goal[0] - sx, goal[1] - sy), "planner", None)

    def position_xy(self):
        return self.pos

    async def navigate(self, step, owner):
        answer = await super().navigate(step, owner)
        if answer[0] == "arrived":
            self.pos = (step.goal.x_m, step.goal.y_m)
            hook = self.on_arrive.get(step.waypointId)
            if hook is not None:
                hook()
        return answer

    async def walk_home(self, home, owner, max_s, command_id=None):
        self.home_walks.append(owner)
        self.home_ids.append(command_id)
        self.calls.append("walk_home")
        if self.home_blocking:
            self._home_fut = asyncio.get_running_loop().create_future()
            self._pending.append(("home", self._home_fut))
            answer = await self._home_fut
            answer = answer if isinstance(answer, tuple) else ("failed", answer, None)
        elif self.home_answers:
            answer = self.home_answers.pop(0)
        else:
            answer = ("arrived", None, None)
        if answer[0] == "arrived":
            self.pos = (home.x_m, home.y_m)
        return answer

    async def say(self, key):
        self.said.append(key)
        return True


class Rig:
    def __init__(self, battery=80.0, min_battery_pct=15.0):
        self.host = BatteryHost()
        self.host.view = view(battery_percent=battery)
        self.clock = VirtualClock()
        self.events = []
        self.changes = []

        def factory(run_id):
            return RunReporter(run_id, self.events.append, lambda rid, evs: None,
                               lambda: "2026-12-10T00:00:00Z", robot_id="robot-1")

        self.ex = MissionExecutor(
            self.host, factory, lambda: self.changes.append(self.ex.active_run),
            clock=self.clock, clock_iso=lambda: "2026-12-10T00:00:00Z", sleep=self.clock.sleep,
            min_battery_pct=min_battery_pct, drive_floor_battery_pct=5.0,
        )

    def battery(self, pct):
        self.host.view = view(battery_percent=pct)

    def kinds(self):
        return [e.kind for e in self.events]

    def of(self, kind):
        return [e for e in self.events if e.kind == kind]

    def ended(self):
        ends = self.of("run_ended")
        assert len(ends) == 1, self.kinds()
        return ends[0].result, ends[0].reason

    async def until(self, cond, steps=400, dt=0.5):
        """Advance virtual time until `cond()` holds."""
        for _ in range(steps):
            if cond():
                return
            await self.clock.advance(dt)
        assert cond(), self.kinds()

    async def start(self, steps=ROUTE, part=None):
        await self.ex.start(RUN, steps, None, part=part if part is not None else part_params())
        await settle()

    async def run_to_end(self):
        await self.until(lambda: "run_ended" in self.kinds())


# --- start (E2) ----------------------------------------------------------------
async def test_old_backend_params_run_as_today():
    """No part params: no checkpoints, no estimate; crossing 15 % aborts."""
    rig = Rig(battery=40.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(10.0)
    await rig.ex.start(RUN, ROUTE, None)
    await rig.run_to_end()
    assert rig.ended() == ("aborted", "lowBattery")
    assert rig.of("checkpoint") == [] and rig.host.home_walks == []
    assert rig.of("run_started")[0].part == 1 and rig.of("run_started")[0].seq == 0


async def test_battery_too_low_for_first_leg_is_refused():
    rig = Rig(battery=22.0)   # 10 m + 10 m home: 20 + 1.3 * 2.2 = 22.9 needed
    with pytest.raises(MissionRejected) as err:
        await rig.ex.start(RUN, ROUTE, None, part=part_params())
    assert err.value.code == "REJECTED_BATTERY_RETURN"
    assert err.value.message.startswith("22%")
    assert rig.host.warm_ups == 0 and rig.host.owner is None


async def test_part_two_without_a_program_cursor_is_invalid():
    rig = Rig()
    cp = {"seq": 3, "at": "t", "part": 1, "reason": "battery", "label": "x", "block_id": "nope",
          "cursor": {"frames": [{"block_id": "nope"}]}}
    with pytest.raises(MissionRejected) as err:
        await rig.ex.start(RUN, ROUTE, None, part=part_params(part=2, seq_start=9, resume_from=cp))
    assert err.value.code == "REJECTED_INVALID_PROGRAM"
    assert "stage 1b" in err.value.message
    assert rig.host.warm_ups == 0


def _checkpoint(block, pose=None, waypoint="2", label="Waypoint 2"):
    cp = {"seq": 5, "at": "t", "part": 1, "reason": "battery", "label": label, "block_id": block,
          "waypoint_id": waypoint, "cursor": {"frames": [{"block_id": block}]}}
    if pose is not None:
        cp["pose"] = {"map_id": MAP, "floor_index": 0, "x_m": pose[0], "y_m": pose[1], "yaw_rad": 0.0}
    return cp


async def test_unreachable_checkpoint_refused_before_standing():
    rig = Rig()
    rig.host.no_route = {(10.0, 0.0), (20.0, 0.0), (30.0, 0.0)}
    cp = _checkpoint("wp:2:go", pose=(10.0, 0.0))
    with pytest.raises(MissionRejected) as err:
        await rig.ex.start(RUN, ROUTE, None, part=part_params(part=2, seq_start=6, resume_from=cp))
    assert err.value.code == "REJECTED_CHECKPOINT_UNREACHABLE"
    assert rig.host.warm_ups == 0 and rig.host.owner is None


async def test_unreachable_checkpoint_skips_to_next_reachable_waypoint():
    rig = Rig()
    rig.host.no_route = {(10.0, 0.0), (20.0, 0.0)}
    cp = _checkpoint("wp:2:go", pose=(10.0, 0.0))
    await rig.start(part=part_params(part=2, seq_start=6, resume_from=cp))
    await rig.run_to_end()
    assert rig.ended() == ("completed", None)
    skipped = rig.of("task_skipped")
    assert [e.waypoint_id for e in skipped] == ["2"]
    assert [n[0] for n in rig.host.navigations] == ["3"]


# --- events (E3) ----------------------------------------------------------------
async def test_checkpoint_after_every_step_and_part_on_events():
    rig = Rig()
    await rig.start()
    await rig.run_to_end()
    assert rig.ended() == ("completed", None)
    cps = rig.of("checkpoint")
    assert [e.checkpoint.block_id for e in cps] == ["wp:1:a0", "wp:2:go", "wp:2:a0", "wp:3:go"]
    assert all(e.part == 1 and e.robot_id == "robot-1" for e in rig.events)
    assert cps[1].checkpoint.label == "Waypoint 2"


# --- before a leg (E4) ------------------------------------------------------------
async def test_returns_before_a_leg_it_cannot_afford():
    rig = Rig(battery=30.0)
    # At waypoint 1 the reading drops: leg 2 (10 m) + home from 2 (20 m)
    # needs 20 + 1.3 * 2.7 = 23.5.
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    await rig.start()
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturn")
    assert [n[0] for n in rig.host.navigations] == ["1"]          # leg 2 never started
    started = rig.of("battery_return_started")[0]
    assert started.battery_pct == 23.0 and started.estimate.decision == "return_now"
    cp = [e for e in rig.of("checkpoint") if e.checkpoint.reason == "battery"][-1]
    assert cp.checkpoint.block_id == "wp:2:go"
    assert rig.kinds().index("checkpoint") < rig.kinds().index("battery_return_started")
    assert rig.host.home_walks == [OWNER]


async def test_returns_while_walking_three_points_under():
    rig = Rig(battery=60.0)
    rig.host.blocking.add("2")
    await rig.start()
    await rig.until(lambda: ("2", OWNER) in rig.host.navigations)
    rig.host.pos = (20.0, 0.0)  # home is 20 m: 1.6 %, returns at 22.1, now under 19.1
    rig.battery(21.0)           # under 22.1 but not 3 points under: walks on
    await rig.clock.advance(12.0)
    assert rig.host.home_walks == []
    rig.battery(19.0)
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturn")
    assert rig.host.home_walks == [OWNER]
    await rig.until(lambda: "battery_swap" in rig.host.said)
    assert "battery_return" in rig.host.said


async def test_no_path_home_refuses_legs_away_from_home():
    rig = Rig(battery=80.0)
    # From waypoint 1 on, nothing reaches home: leg 2 leads further away.
    rig.host.on_arrive["1"] = lambda: rig.host.no_route.add((0.0, 0.0))
    await rig.start()
    await rig.until(lambda: rig.ex.active_run is not None and rig.ex.active_run.status == "paused")
    assert [n[0] for n in rig.host.navigations] == ["1"]
    assert rig.ex.active_run.paused_for == "blocked"
    assert rig.ex.active_run.pause_reason == "battery_no_path_home"


async def test_estimate_published_on_decision_change_and_throttled():
    rig = Rig(battery=80.0)
    rig.host.blocking.add("1")
    await rig.start()
    await rig.until(lambda: ("1", OWNER) in rig.host.navigations)
    first = rig.ex.active_run.battery
    assert first is not None and first.decision == "continue"
    published = [a.battery for a in rig.changes if a is not None and a.battery is not None]
    await rig.clock.advance(6.0)
    again = [a.battery for a in rig.changes if a is not None and a.battery is not None]
    assert len({id(b) for b in again}) == len({id(b) for b in published})   # no new one within 10 s
    await rig.clock.advance(15.0)
    later = [a.battery for a in rig.changes if a is not None and a.battery is not None]
    assert later[-1] is not first


async def test_battery_return_off_changes_nothing():
    rig = Rig(battery=40.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(10.0)
    off = part_params(battery={"enabled": False})
    await rig.start(part=off)
    await rig.run_to_end()
    assert rig.ended() == ("aborted", "lowBattery")
    assert rig.of("checkpoint") == [] and rig.host.home_walks == []
    assert all(a is None or a.battery is None for a in rig.changes)


# --- the walk home (E5) -----------------------------------------------------------
async def test_arrival_lies_down_releases_and_suspends():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    await rig.start()
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturn")
    assert rig.host.lie_downs == ["battery return: home"]
    assert rig.host.owner is None
    kinds = rig.kinds()
    assert kinds.index("battery_return_arrived") < kinds.index("run_ended")
    await rig.until(lambda: "battery_swap" in rig.host.said)
    assert rig.host.said.index("battery_swap") > rig.host.said.index("battery_return")


async def test_blocked_return_lies_down_and_suspends():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_answers = [("failed", "no_progress", None)] * 3
    await rig.start()
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturnBlocked")
    assert len(rig.host.home_walks) == 3
    assert rig.of("battery_return_failed")[0].reason == "batteryReturnBlocked"
    assert rig.host.lie_downs == ["battery return: batteryReturnBlocked"]
    assert rig.host.owner is None


async def test_below_floor_on_the_way_lies_down():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_blocking = True
    await rig.start()
    await rig.until(lambda: rig.host.home_walks)
    rig.battery(12.0)            # under 15: the walk home goes on
    await rig.clock.advance(3.0)
    assert "run_ended" not in rig.kinds()
    rig.battery(4.0)             # under the drive floor
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryCritical")
    assert rig.host.lie_downs == ["battery return: batteryCritical"]


async def test_take_control_during_return_suspends_taken_over():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_blocking = True
    await rig.start()
    await rig.until(lambda: rig.host.home_walks)
    await rig.ex.pause_for_operator("operator-dev")
    rig.host.owner = "operator-dev"
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "takenOver")
    assert rig.of("battery_return_failed")[0].reason == "takenOver"
    assert rig.host.lie_downs == []               # the person has the robot
    assert rig.host.owner == "operator-dev"


async def test_estop_during_return_resumes_the_return():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_blocking = True
    await rig.start()
    await rig.until(lambda: rig.host.home_walks)
    rig.host.estop = True
    rig.ex.pause_for_estop()
    await rig.host.stop_motion("E-Stop")
    await settle()
    assert rig.ex.active_run.paused_for == "estop" and rig.ex.active_run.phase == "battery_return"
    assert not rig.ex.step_may_dispatch(OWNER)       # nothing under the latch
    rig.host.estop = False
    rig.host.view = view(battery_percent=23.0, abstract_state="STAND", sdk_state="ready")
    rig.host.home_blocking = False
    await rig.ex.resume_paused(RUN, "operator-dev")
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturn")
    assert len(rig.host.home_walks) == 2
    assert [n[0] for n in rig.host.navigations] == ["1"]   # never the mission's leg


async def test_return_never_targets_passive():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    await rig.start()
    await rig.run_to_end()
    sent = [s for s in rig.host.steps if s[0] == "SET_STATE"]
    assert all("passive" not in str(s) for s in sent)
    assert all("passive" not in reason for reason in rig.host.lie_downs)


async def test_stop_mission_while_walking_home_cuts_the_walk():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_blocking = True
    await rig.start()
    await rig.until(lambda: rig.host.home_walks)
    stops = len(rig.host.stops)
    await rig.ex.stop(RUN)
    await rig.run_to_end()
    assert rig.ended()[1] == "stopped"
    assert len(rig.host.stops) > stops


# --- crossing 15 % (E6) -------------------------------------------------------------
async def test_crossing_15_walks_home_when_reachable():
    rig = Rig(battery=40.0)
    rig.host.blocking.add("2")
    await rig.start()
    await rig.until(lambda: ("2", OWNER) in rig.host.navigations)
    rig.host.pos = (12.0, 0.0)
    rig.battery(14.0)   # home 12 m: 1.2 %; 14 - 1.3 * 1.2 >= 5
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturn")
    assert rig.host.home_walks == [OWNER]


async def test_crossing_15_lies_down_when_not():
    rig = Rig(battery=40.0)
    rig.host.blocking.add("2")
    await rig.start()
    await rig.until(lambda: ("2", OWNER) in rig.host.navigations)
    rig.host.pos = (12.0, 0.0)
    rig.host.no_route = {(0.0, 0.0)}
    rig.battery(14.0)
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "lowBattery")
    assert rig.host.home_walks == []
    assert rig.host.lie_downs
    assert rig.of("checkpoint")[-1].checkpoint.reason == "lowBattery"


async def test_unknown_battery_suspends_with_checkpoint():
    rig = Rig(battery=40.0)
    rig.host.blocking.add("2")
    await rig.start()
    await rig.until(lambda: ("2", OWNER) in rig.host.navigations)
    rig.battery(None)
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryUnknown")
    assert rig.of("checkpoint")[-1].checkpoint.block_id == "wp:2:go"
    assert rig.host.home_walks == [] and rig.host.lie_downs


async def test_unknown_battery_without_battery_return_aborts_as_today():
    rig = Rig(battery=40.0)
    rig.host.blocking.add("2")
    await rig.ex.start(RUN, ROUTE, None)
    await settle()
    await rig.until(lambda: ("2", OWNER) in rig.host.navigations)
    rig.battery(None)
    await rig.run_to_end()
    assert rig.ended() == ("aborted", "batteryUnknown")
    assert rig.of("checkpoint") == []


# --- a continued part (E7) -----------------------------------------------------------
async def test_resume_walks_to_checkpoint_then_continues_from_cursor():
    rig = Rig()
    cp = _checkpoint("wp:3:go", pose=(20.0, 0.0), waypoint="3", label="Waypoint 3")
    await rig.start(part=part_params(part=2, seq_start=40, resume_from=cp))
    await rig.run_to_end()
    assert rig.ended() == ("completed", None)
    assert [n[0] for n in rig.host.navigations] == ["3", "3"]   # the walk back, then leg 3
    assert rig.kinds()[0] == "part_started" and "run_started" not in rig.kinds()
    assert rig.events[0].seq == 40 and all(e.part == 2 for e in rig.events)


async def test_resume_without_pose_continues_in_place():
    rig = Rig()
    cp = _checkpoint("wp:2:a0", waypoint="2")
    await rig.start(part=part_params(part=2, seq_start=10, resume_from=cp))
    await rig.run_to_end()
    assert rig.ended() == ("completed", None)
    assert [n[0] for n in rig.host.navigations] == ["3"]
    assert rig.host.steps[0][1] == "Photo"


async def test_failed_approach_skips_to_next_waypoint():
    """The walk back to an action's waypoint fails: its actions are skipped
    and the part goes on with the next leg that can be walked to."""
    rig = Rig()
    cp = _checkpoint("wp:2:a0", pose=(20.0, 0.0))
    rig.host.legs = [("failed", "no_progress", None)] * 3    # the walk back, tried 3 times
    await rig.start(part=part_params(part=2, seq_start=10, resume_from=cp))
    await rig.run_to_end()
    assert rig.ended() == ("completed", None)
    assert [e.waypoint_id for e in rig.of("task_skipped")] == ["2"]
    assert [n[0] for n in rig.host.navigations] == ["2", "2", "2", "3"]
    assert all(s[1] != "Photo" for s in rig.host.steps)


async def test_failed_approach_to_a_leg_start_walks_the_leg_from_where_it_stands():
    """A leg's checkpoint (its start pose, for a drawn path or a gait): when
    the walk back fails, the leg itself is walked from where the robot is."""
    rig = Rig()
    cp = _checkpoint("wp:2:go", pose=(10.0, 0.0))
    rig.host.legs = [("failed", "no_progress", None)] * 3
    await rig.start(part=part_params(part=2, seq_start=10, resume_from=cp))
    await rig.run_to_end()
    assert rig.ended() == ("completed", None)
    assert rig.of("task_skipped") == []
    assert [n[0] for n in rig.host.navigations][-2:] == ["2", "3"]


async def test_nothing_reachable_after_failed_approach_fails_the_part():
    rig = Rig()
    cp = _checkpoint("wp:3:go", pose=(20.0, 0.0), waypoint="3")
    rig.host.legs = [("failed", "no_progress", None)] * 3
    await rig.start(part=part_params(part=2, seq_start=10, resume_from=cp))
    rig.host.no_route = {(30.0, 0.0)}
    await rig.run_to_end()
    assert rig.ended() == ("failed", "checkpointUnreachable")


# --- review fixes (2026-12-10) -----------------------------------------------------
def _cmd(type_, command_id):
    from shared.schemas.commands import Command
    return Command(command_id=command_id, robot_id="robot-1", type=type_, label=type_, params={},
                   initiated_by=OWNER)


async def _walking_home(rig):
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_blocking = True
    await rig.start()
    await rig.until(lambda: rig.host.home_walks)


async def test_s1_only_the_walk_homes_own_goal_may_dispatch():
    rig = Rig(battery=30.0)
    await _walking_home(rig)
    home_id = rig.host.home_ids[-1]
    assert home_id
    ex = rig.ex
    assert ex.step_may_dispatch(OWNER, _cmd("RETURN", home_id))
    assert ex.step_may_dispatch(OWNER, _cmd("NAV_GOTO", home_id))          # the goal resumed
    assert ex.step_may_dispatch(OWNER, _cmd("NAV_RESOLVE", f"{home_id}-auto-o1"))
    assert not ex.step_may_dispatch(OWNER, _cmd("SNAPSHOT", "mission:r1-x"))
    assert not ex.step_may_dispatch(OWNER, _cmd("NAV_GOTO", "mission:r1-leg-1"))   # a drawn-path fallback
    assert not ex.step_may_dispatch(OWNER, _cmd("RETURN", "mission:r1-other"))
    assert not ex.step_may_dispatch(OWNER)                                  # no command: a program check


async def test_s2_stop_while_the_part_is_planned_refuses_the_start():
    rig = Rig()
    gate = asyncio.Event()
    real = rig.host.plan_length

    async def slow(goal, start=None):
        await gate.wait()
        return await real(goal, start)

    rig.host.plan_length = slow
    task = asyncio.ensure_future(rig.ex.start(RUN, ROUTE, None, part=part_params()))
    await settle()
    assert rig.ex.has_run
    await rig.ex.stop(RUN)
    gate.set()
    with pytest.raises(MissionRejected) as err:
        await task
    assert err.value.code == "REJECTED_STOPPED"
    assert rig.host.warm_ups == 0 and rig.host.owner is None and rig.ex.active_run is None


async def test_s2_take_control_while_the_part_is_planned_refuses_the_start():
    rig = Rig()
    gate = asyncio.Event()
    real = rig.host.plan_length

    async def slow(goal, start=None):
        await gate.wait()
        return await real(goal, start)

    rig.host.plan_length = slow
    task = asyncio.ensure_future(rig.ex.start(RUN, ROUTE, None, part=part_params()))
    await settle()
    await rig.ex.pause_for_operator("operator-dev")
    rig.host.owner = "operator-dev"
    gate.set()
    with pytest.raises(MissionRejected) as err:
        await task
    assert err.value.code == "REJECTED_CONTROL_HELD"
    assert rig.host.warm_ups == 0 and rig.host.owner == "operator-dev"


async def test_s3_resume_drives_home_only_for_a_walk_home_paused_by_estop():
    rig = Rig(battery=30.0)
    await _walking_home(rig)
    assert not rig.ex.resume_drives_home(RUN)          # walking, not paused
    rig.host.estop = True
    rig.ex.pause_for_estop()
    await settle()
    assert rig.ex.resume_drives_home(RUN)
    assert not rig.ex.resume_drives_home("other-run")


@pytest.mark.parametrize("reason", ["robot_fallen", "REJECTED_NOT_CONTROL_OWNER", "operator_has_control",
                                    "joy_unusable: remote active"])
async def test_s4_a_walk_home_ended_by_these_sends_no_motion(reason):
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_answers = [("failed", reason, None)]
    await rig.start()
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturnBlocked")
    assert rig.host.lie_downs == [] and len(rig.host.home_walks) == 1


async def test_s5_the_time_cap_cuts_the_walk_home():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    rig.host.home_blocking = True
    await rig.ex.start(RUN, ROUTE, 30.0, part=part_params())
    await rig.until(lambda: rig.host.home_walks)
    stops = list(rig.host.stops)
    await rig.run_to_end()
    assert rig.ended() == ("failed", "timeLimit")
    assert "time limit" in rig.host.stops[len(stops):]


async def test_s6_a_line_that_never_ends_loses_no_event():
    rig = Rig(battery=30.0)
    rig.host.on_arrive["1"] = lambda: rig.battery(23.0)
    never = asyncio.get_running_loop().create_future()

    async def say(key):
        rig.host.said.append(key)
        if key == "battery_swap":
            await never   # the battery is pulled mid-line
        return True

    rig.host.say = say
    await rig.start()
    await rig.run_to_end()
    assert rig.ended() == ("suspended", "batteryReturn")
    assert "battery_return_arrived" in rig.kinds()
    never.cancel()
