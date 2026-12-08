"""Dobot's own obstacle avoidance off while Nav2 walks, and the slowdown with
people near (nav_avoidance.py, 2026-12-08)."""
import asyncio
import json

import pytest

from nav_avoidance import READBACK_S, AvoidanceHold, PeopleSlow, avoidance_path
from nav_link import CmdVel
from test_nav_supervisor import rig  # noqa: F401 -- the fixture


class Robot:
    def __init__(self, enabled=True, fail=0):
        self.enabled = enabled
        self.calls = []
        self.fail = fail

    async def set(self, enabled):
        if self.fail:
            self.fail -= 1
            raise RuntimeError("robot unreachable")
        self.calls.append(enabled)
        self.enabled = enabled

    def read(self):
        return self.enabled


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def _hold(robot, path=None, clock=None):
    return AvoidanceHold(robot.set, robot.read, path, clock=clock or Clock())


async def test_off_for_the_walk_and_back_on_after(tmp_path):
    robot, path = Robot(), tmp_path / "a.json"
    hold = _hold(robot, path)
    hold.walking(True)
    await hold.step()
    assert robot.calls == [False] and hold.owed
    assert json.loads(path.read_text()) == {"restore_owed": True}
    await hold.step()                                        # nothing more while walking
    assert robot.calls == [False]
    hold.walking(False)
    await hold.step()
    assert robot.calls == [False, True] and not hold.owed
    assert json.loads(path.read_text()) == {"restore_owed": False}


async def test_already_off_is_left_off():
    robot = Robot(enabled=False)
    hold = _hold(robot)
    hold.walking(True)
    await hold.step()
    hold.walking(False)
    await hold.step()
    assert robot.calls == []


async def test_unknown_is_treated_as_on():
    robot = Robot(enabled=None)
    hold = _hold(robot)
    hold.walking(True)
    await hold.step()
    hold.walking(False)
    await hold.step()
    assert robot.calls == [False, True]


async def test_a_restart_mid_walk_puts_it_back_on(tmp_path):
    path = tmp_path / "a.json"
    path.write_text(json.dumps({"restore_owed": True}))
    robot = Robot(enabled=False)
    hold = _hold(robot, path)
    assert hold.owed
    await hold.step()
    assert robot.calls == [True] and not hold.owed


async def test_an_unreadable_file_restores_to_be_safe(tmp_path):
    path = tmp_path / "a.json"
    path.write_text("not json")
    assert _hold(Robot(), path).owed


async def test_the_operators_choice_stands_until_the_next_walk():
    robot = Robot()
    hold = _hold(robot)
    hold.walking(True)
    await hold.step()
    hold.operator_set(False)                                 # they want it off
    hold.walking(False)
    await hold.step()
    assert robot.calls == [False]                            # not turned back on
    hold.walking(True)                                       # a new walk: ours again
    await hold.step()
    assert robot.calls == [False]                            # already off: nothing owed
    hold.walking(False)
    await hold.step()
    assert robot.calls == [False]


async def test_the_next_leg_right_after_trusts_its_own_switch_not_the_old_reading():
    clock = Clock()
    robot = Robot()
    stale = {"value": False}
    hold = AvoidanceHold(robot.set, lambda: stale["value"], None, clock=clock)
    stale["value"] = True
    hold.walking(True)
    await hold.step()                                        # off
    hold.walking(False)
    await hold.step()                                        # on again
    stale["value"] = False                                   # the poll still says off
    clock.t += READBACK_S / 2
    hold.walking(True)
    await hold.step()
    assert robot.calls == [False, True, False]               # switched off for this leg too
    clock.t += READBACK_S * 2                                # long after: the reading counts
    hold.walking(False)
    await hold.step()
    assert robot.calls == [False, True, False, True]


async def test_run_retries_a_failed_switch(monkeypatch):
    import nav_avoidance
    monkeypatch.setattr(nav_avoidance, "RETRY_S", 0.01)
    robot = Robot(fail=2)
    hold = _hold(robot)
    stop = asyncio.Event()
    task = asyncio.ensure_future(hold.run(stop))
    hold.walking(True)
    for _ in range(100):
        await asyncio.sleep(0.01)
        if robot.calls:
            break
    assert robot.calls == [False]
    hold.walking(False)
    for _ in range(100):
        await asyncio.sleep(0.01)
        if len(robot.calls) == 2:
            break
    assert robot.calls == [False, True]
    stop.set()
    await asyncio.wait_for(task, 1.0)


def test_the_file_lives_in_the_state_dir(tmp_path):
    assert avoidance_path(str(tmp_path)) == tmp_path / "dobot_avoidance.json"


# --- people near ---------------------------------------------------------------------------


def test_someone_near_slows_the_walk_and_it_holds_after():
    feed = {"d": [1.2]}
    slow = PeopleSlow(lambda: feed["d"], speed_mps=0.3, near_m=2.5, hold_s=2.0)
    assert slow.cap(0.0) == 0.3
    feed["d"] = []
    assert slow.cap(1.0) == 0.3                              # held
    assert slow.cap(2.5) is None
    assert "slowed to 0.30 m/s" in slow.summary() and "nearest 1.2 m" in slow.summary()


@pytest.mark.parametrize("distances,capped", [
    ([4.0], False),                                          # far
    ([4.0, 2.0], True),
    ([None], True),                                          # no estimate: near
    ([], False),
])
def test_who_counts_as_near(distances, capped):
    slow = PeopleSlow(lambda: distances, speed_mps=0.3, near_m=2.5)
    assert (slow.cap(0.0) is not None) is capped


def test_no_feed_is_no_slowdown_and_says_so():
    slow = PeopleSlow(lambda: None)
    assert slow.cap(0.0) is None
    assert "no people feed" in slow.summary()


def test_zero_speed_turns_it_off():
    slow = PeopleSlow(lambda: [0.5], speed_mps=0.0)
    assert slow.cap(0.0) is None and slow.summary() is None


def test_a_broken_feed_is_no_feed():
    def broken():
        raise ValueError("bad")
    assert PeopleSlow(broken).cap(0.0) is None


# --- the supervisor ----------------------------------------------------------------------


async def test_the_supervisor_tells_every_walk_start_and_end(rig):  # noqa: F811
    r = rig()
    seen = []
    r.sup.on_walk = seen.append
    r.sup.arm(goal_xy=(10.0, 2.0))
    r.sup.disarm()
    r.sup.arm(goal_xy=(10.0, 2.0))
    await r.sup._refuse("estop")
    assert seen == [True, False, True, False]


async def test_a_broken_walk_listener_never_affects_the_walk(rig):  # noqa: F811
    r = rig()

    def broken(active):
        raise RuntimeError("no")
    r.sup.on_walk = broken
    r.sup.arm(goal_xy=(10.0, 2.0))
    assert r.sup.armed


async def test_the_supervisor_caps_the_walk_with_people_near(rig):  # noqa: F811
    r = rig()
    near = {"d": [1.0]}
    r.sup.people = PeopleSlow(lambda: near["d"], speed_mps=0.3)
    r.sup.arm(goal_xy=(10.0, 2.0))
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=0.5, vy=0.0, wz=0.2, captured_at=r.clock())
    await r.sup.tick()
    vx, _, wz = r.drive.sets[-1][0]
    assert vx == pytest.approx(0.3) and wz == pytest.approx(0.12)   # one factor for all three
    near["d"] = []
    r.clock.t += 3.0
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=0.5, vy=0.0, wz=0.2, captured_at=r.clock())
    await r.sup.tick()
    assert r.drive.sets[-1][0][0] == pytest.approx(0.5)


@pytest.mark.parametrize("field,value", [("nav_people_speed_mps", 0.6), ("nav_people_speed_mps", -0.1),
                                         ("nav_people_near_m", 0.1)])
def test_the_settings_are_checked(make_config, field, value):
    with pytest.raises(ValueError):
        make_config(**{field: value})


def test_the_people_slowdown_is_off_by_default(make_config):
    assert make_config().nav_people_speed_mps == 0.0
