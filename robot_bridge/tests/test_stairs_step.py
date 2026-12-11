"""stairs_step: what a Stairs step checks before a flight, in what order, and
that nothing moves until every still check has passed (schema 0.0.21).

The SDK has no stair motion, so the real hook refuses every flight; the tests
that walk one inject a fake traversal to prove the order and the leg switch.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional

import pytest

from nav_zones import StairsLandings, Zone
from program_runner import RobotView, SendResult
from shared.schemas.missions import StairsStep
from shared.schemas.robot_state import RobotPosition
from stairs_step import (
    ENTRY_HEADING_TOLERANCE_DEG,
    ENTRY_TOLERANCE_M,
    LEG_SWITCH_TIMEOUT_S,
    STAIRS_RUN_END,
    NoStairsTraversal,
    entry_problem,
    plan_for,
    run_stairs,
    stairs_run_end,
)
import stairs_step

# A flight along +x: bottom landing at (0, 0), top at (3, 0), stairs between.
FLIGHT = Zone(zone_id="s1", kind="stairs", label="Main stairs",
              polygon=((0.5, -0.6), (2.5, -0.6), (2.5, 0.6), (0.5, 0.6)),
              stairs=StairsLandings(bottom=(0.0, 0.0), top=(3.0, 0.0), length_m=None,
                                    lower_floor=0, upper_floor=1))


def step(direction="up", zone_id="s1", speed=30) -> StairsStep:
    return StairsStep(kind="stairs", blockId="b-st", label="Stairs", zoneId=zone_id,
                      direction=direction, speedRatio=speed)


def pose(x=0.0, y=0.0, heading=0.0, quality="localized", freshness="live") -> RobotPosition:
    return RobotPosition(x_m=x, y_m=y, heading_deg=heading, provider="slam", quality=quality,
                         freshness=freshness, updated_at="2026-11-12T00:00:00+00:00")


def view(**over) -> RobotView:
    base = dict(sdk_connected=True, abstract_state="AUTO_MISSION", sdk_state="walk", posture="upright",
                battery_percent=80.0, obstacle_avoidance=False, state_age_s=0.0, leg_config="normal")
    base.update(over)
    return RobotView(**base)


class FakeTraversal:
    def __init__(self, supported=True, fail=None):
        self.supported = supported
        self.fail = fail
        self.walked = []

    def unsupported_reason(self, robot_type):
        return None if self.supported else "nope"

    async def traverse(self, plan):
        self.walked.append(plan)
        if self.fail is not None:
            raise self.fail


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    async def sleep(self, s):
        self.t += s


@dataclass
class Rig:
    """Everything run_stairs is given. `legs_after_switch` is what the detector
    reads once CHANGE_MODE has completed."""
    robot: RobotView = field(default_factory=view)
    position: Optional[RobotPosition] = field(default_factory=pose)
    battery: Optional[str] = None
    traversal: object = field(default_factory=FakeTraversal)
    legs_after_switch: str = "normal"
    results: dict = field(default_factory=dict)  # command type -> outcome
    sent: List[tuple] = field(default_factory=list)
    allowed: bool = True
    clock: Clock = field(default_factory=Clock)

    async def send(self, type_, params, label):
        self.sent.append((type_, params))
        outcome = self.results.get(type_, "completed")
        if type_ == "CHANGE_MODE" and outcome == "completed":
            self.robot = view(**{**self.robot.__dict__, "leg_config": self.legs_after_switch})
        if type_ == "SET_STATE" and outcome == "completed":
            self.robot = view(**{**self.robot.__dict__, "sdk_state": params["state"]})
        return SendResult(outcome)

    async def run(self, s=None, zones=None):
        zones = {"s1": FLIGHT} if zones is None else zones
        return await run_stairs(
            s or step(), zone_lookup=zones.get, robot=lambda: self.robot, position=lambda: self.position,
            battery_rejection=lambda pct: self.battery, send=self.send, may_continue=lambda: self.allowed,
            traversal=self.traversal, robot_type="quad", sleep=self.clock.sleep, clock=self.clock)


# --- the plan --------------------------------------------------------------------


def test_up_starts_at_the_bottom_facing_the_top_and_down_the_reverse():
    up, down = plan_for(step("up"), FLIGHT), plan_for(step("down"), FLIGHT)
    assert up.entry_xy == (0.0, 0.0) and up.heading_rad == pytest.approx(0.0)
    assert down.entry_xy == (3.0, 0.0) and abs(down.heading_rad) == pytest.approx(math.pi)
    assert up.length_m == pytest.approx(3.0) and up.speed_ratio == 30
    assert (up.lower_floor, up.upper_floor) == (0, 1)


@pytest.mark.parametrize("position, reason", [
    (None, "not_localised"),
    (pose(quality="estimated"), "not_localised"),
    (pose(quality="lost"), "not_localised"),
    (pose(freshness="stale"), "not_localised"),
    (pose(x=float("nan")), "not_localised"),
    (pose(x=ENTRY_TOLERANCE_M + 0.05), "not_at_stairs_entry"),
    (pose(heading=ENTRY_HEADING_TOLERANCE_DEG + 2), "not_at_stairs_entry"),
    (pose(heading=180.0), "not_at_stairs_entry"),      # facing away from the flight
])
def test_entry_is_a_live_localised_fix_at_the_landing_facing_the_flight(position, reason):
    problem = entry_problem(plan_for(step(), FLIGHT), position)
    assert problem is not None and problem.split(":", 1)[0] == reason


def test_entry_within_tolerance_passes_and_wraps_heading():
    plan = plan_for(step("down"), FLIGHT)
    assert entry_problem(plan, pose(x=3.1, y=-0.1, heading=-179.0)) is None
    assert entry_problem(plan_for(step(), FLIGHT), pose(x=0.2, heading=359.0)) is None


# --- the order: refusals before anything moves --------------------------------------


async def test_the_real_hook_refuses_every_flight_and_nothing_moves():
    rig = Rig(traversal=NoStairsTraversal(), robot=view(leg_config="x"))
    out = await rig.run()
    assert out == ("refused", "stairs_not_supported_by_sdk")
    # Legs read x, yet nothing was switched: a flight that will be refused
    # never moves the legs first.
    assert rig.sent == []


async def test_an_unknown_zone_is_refused():
    rig = Rig()
    assert (await rig.run(step(zone_id="nope"))).reason == "stairs_zone_unknown: nope"
    # A zone of another kind is not a flight either.
    no_go = Zone(zone_id="s1", kind="no_go", label="x", polygon=FLIGHT.polygon)
    assert (await rig.run(zones={"s1": no_go})).reason.startswith("stairs_zone_unknown")
    assert rig.sent == [] and rig.traversal.walked == []


@pytest.mark.parametrize("code, reason", [
    ("REJECTED_LOW_BATTERY", "low_battery"),
    ("REJECTED_BATTERY_CRITICAL", "low_battery"),
    ("REJECTED_BATTERY_UNKNOWN", "battery_unknown"),
])
async def test_the_battery_refuses_it_like_any_new_work(code, reason):
    rig = Rig(battery=code)
    assert await rig.run() == ("refused", reason)
    assert rig.sent == [] and rig.traversal.walked == []


async def test_unknown_legs_are_refused_and_never_toggled():
    rig = Rig(robot=view(leg_config="unknown"))
    assert await rig.run() == ("refused", "leg_config_unknown")
    assert rig.sent == [] and rig.traversal.walked == []


async def test_off_the_landing_is_refused_before_the_legs_switch():
    rig = Rig(robot=view(leg_config="x"), position=pose(x=1.0))
    out = await rig.run()
    assert out.outcome == "refused" and out.reason.startswith("not_at_stairs_entry")
    assert rig.sent == []


# --- the moving part, on a fake traversal ------------------------------------------


async def test_normal_legs_walk_the_flight_without_a_switch():
    rig = Rig()
    assert await rig.run() == ("done", None)
    assert rig.sent == []
    assert [p.zone_id for p in rig.traversal.walked] == ["s1"]


async def test_x_legs_stand_switch_once_and_wait_for_normal():
    rig = Rig(robot=view(leg_config="x", sdk_state="walk"))
    assert await rig.run() == ("done", None)
    assert rig.sent == [("SET_STATE", {"state": "balance_stand"}), ("CHANGE_MODE", {})]
    assert len(rig.traversal.walked) == 1


async def test_x_legs_already_standing_switch_without_standing_again():
    rig = Rig(robot=view(leg_config="x", sdk_state="balance_stand"))
    assert await rig.run() == ("done", None)
    assert rig.sent == [("CHANGE_MODE", {})]


@pytest.mark.parametrize("after", ["x", "unknown"])
async def test_a_switch_the_reading_never_confirms_fails_and_is_not_retried(after):
    rig = Rig(robot=view(leg_config="x", sdk_state="balance_stand"), legs_after_switch=after)
    out = await rig.run()
    assert out.outcome == "failed" and out.reason.startswith("leg_config_unchanged")
    assert rig.sent == [("CHANGE_MODE", {})]          # one toggle, never a second blind one
    assert rig.clock.t >= LEG_SWITCH_TIMEOUT_S
    assert rig.traversal.walked == []
    assert stairs_run_end(out.reason) == ("failed", "legConfigUnchanged")


async def test_a_refused_change_mode_fails_the_step():
    rig = Rig(robot=view(leg_config="x", sdk_state="balance_stand"), results={"CHANGE_MODE": "failed"})
    out = await rig.run()
    assert out.outcome == "failed" and out.reason.startswith("leg_switch_failed")
    assert rig.traversal.walked == []


async def test_a_stop_during_the_wait_cancels_the_attempt():
    rig = Rig(robot=view(leg_config="x", sdk_state="balance_stand"), legs_after_switch="unknown")

    original = rig.clock.sleep

    async def stop_then_sleep(s):
        rig.allowed = False
        await original(s)

    rig.clock.sleep = stop_then_sleep
    assert await rig.run() == ("cancelled", None)
    assert rig.traversal.walked == []


async def test_a_traversal_that_raises_fails_unless_a_stop_cut_it():
    rig = Rig(traversal=FakeTraversal(fail=RuntimeError("slipped")))
    out = await rig.run()
    assert out.outcome == "failed" and out.reason == "stairs_failed: slipped"
    cut = Rig(traversal=FakeTraversal(fail=RuntimeError("cancelled")))
    cut.traversal.traverse = _stopping(cut)
    assert await cut.run() == ("cancelled", None)


def _stopping(rig):
    async def traverse(plan):
        rig.allowed = False
        raise RuntimeError("cancelled by E-Stop")
    return traverse


# --- reasons ---------------------------------------------------------------------


def test_every_step_reason_has_a_run_end_and_battery_aborts():
    for name in ("STAIRS_NOT_SUPPORTED_BY_SDK", "STAIRS_ZONE_UNKNOWN", "LEG_CONFIG_UNKNOWN",
                 "LEG_CONFIG_UNCHANGED", "LEG_SWITCH_FAILED", "NOT_LOCALISED", "NOT_AT_STAIRS_ENTRY",
                 "LOW_BATTERY", "BATTERY_UNKNOWN", "STAIRS_FAILED"):
        assert getattr(stairs_step, name) in STAIRS_RUN_END, name
    assert stairs_run_end("stairs_not_supported_by_sdk") == ("failed", "stairsNotSupported")
    assert stairs_run_end("low_battery") == ("aborted", "lowBattery")
    assert stairs_run_end("not_at_stairs_entry: 1.00 m and 0 deg from ...") == ("failed", "notAtStairsEntry")
    assert stairs_run_end("something new") == ("failed", "commandFailed")
    assert stairs_run_end(None) == ("failed", "commandFailed")


def test_the_module_imports_nothing_from_shared():
    # A device whose shared/ predates 0.0.21 must still import the bridge.
    import ast
    import pathlib
    tree = ast.parse(pathlib.Path(stairs_step.__file__).read_text(encoding="utf-8"))
    modules = {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)}
    modules |= {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    assert not any(m and m.startswith("shared") for m in modules)


# --- facing the flight at the foot (2026-12-11) ------------------------------------


class TurningRig(Rig):
    """A ROTATE turns the robot by `gain` x the angle asked (+ = left)."""

    def __init__(self, gain=1.0, **kw):
        super().__init__(**kw)
        self.gain = gain

    async def send(self, type_, params, label):
        r = await super().send(type_, params, label)
        if type_ == "ROTATE" and r.outcome == "completed" and self.position is not None:
            turn = params["angle"] * (1 if params["direction"] == "left" else -1) * self.gain
            self.position = pose(self.position.x_m, self.position.y_m, self.position.heading_deg + turn)
        return r


async def test_at_the_foot_but_turned_away_it_turns_to_face_the_flight_and_climbs():
    rig = TurningRig(position=pose(x=0.25, heading=-17.0))    # rover-jetson, 2026-12-11 21:56
    out = await rig.run()
    assert rig.sent == [("ROTATE", {"direction": "left", "angle": 17.0})]
    assert out.outcome == "done" and len(rig.traversal.walked) == 1


async def test_turned_the_other_way_it_turns_right():
    rig = TurningRig(position=pose(heading=40.0))
    await rig.run()
    assert rig.sent[0] == ("ROTATE", {"direction": "right", "angle": 40.0})


async def test_a_turn_that_falls_short_is_tried_once_more_then_refused():
    rig = TurningRig(gain=0.0, position=pose(heading=-30.0))
    out = await rig.run()
    assert [s[0] for s in rig.sent] == ["ROTATE", "ROTATE"]
    assert out.outcome == "refused" and out.reason.startswith("not_at_stairs_entry")
    assert rig.traversal.walked == []


@pytest.mark.parametrize("position", [
    pose(x=ENTRY_TOLERANCE_M + 0.05, heading=-17.0),   # not at the entry: no turning there
    pose(heading=180.0),                                # facing away: not a small misalignment
    pose(heading=-17.0, quality="lost"),
])
async def test_it_turns_only_at_the_entry_facing_roughly_up_the_flight(position):
    rig = TurningRig(position=position)
    out = await rig.run()
    assert rig.sent == [] and out.outcome == "refused"


async def test_no_turning_when_this_robot_cannot_walk_a_flight():
    rig = TurningRig(position=pose(heading=-17.0), traversal=FakeTraversal(supported=False))
    out = await rig.run()
    assert rig.sent == [] and out.outcome == "refused"


async def test_a_turn_that_did_not_complete_fails_the_step_without_climbing():
    rig = TurningRig(position=pose(heading=-17.0), results={"ROTATE": "failed"})
    out = await rig.run()
    assert out.outcome == "failed" and out.reason.startswith("not_at_stairs_entry")
    assert rig.traversal.walked == []


# --- walked with Nav2: only a live fix near the entry (2026-12-11) --------------------


class WalkingTraversal(FakeTraversal):
    """A traversal Nav2 walks (stairs_nav2.Nav2StairsTraversal's shape)."""
    wants_walk = True

    async def traverse(self, plan, *, walk=None, may_continue=None):
        self.walked.append(plan)


@pytest.mark.parametrize("position", [
    pose(x=0.33, heading=4.0),          # rover-jetson 23:18: refused 3 cm outside 0.30 m
    pose(x=1.5, y=1.0, heading=140.0),  # near the foot, facing anywhere: Nav2 turns it
])
async def test_nav2_walk_needs_no_exact_entry_and_no_heading(position):
    rig = TurningRig(position=position, traversal=WalkingTraversal())
    out = await rig.run()
    assert out.outcome == "done" and len(rig.traversal.walked) == 1
    assert rig.sent == []               # no turn on the spot: the first goal faces the flight


@pytest.mark.parametrize("position", [
    pose(x=4.0),                        # too far: not this staircase's foot
    pose(quality="lost"),
    None,
])
async def test_nav2_walk_still_needs_a_live_fix_near_the_entry(position):
    rig = TurningRig(position=position, traversal=WalkingTraversal())
    out = await rig.run()
    assert out.outcome == "refused" and rig.traversal.walked == []
