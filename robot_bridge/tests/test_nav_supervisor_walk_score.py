"""NavSupervisor feeds the walk scorecard and logs one line per goal, and the
scorecard can never change what the supervisor does. Same rig as
test_nav_supervisor.py."""
import logging

from nav_link import CmdVel, ControllerReport, NavPathSample
from tight_spot import FOLLOW_PATH_TIGHT
from test_nav_supervisor import rig  # noqa: F401 -- the fixture

LOGGER = "robot_bridge.nav_supervisor"


def plan(goal, points, failed=False):
    return NavPathSample(goal=goal, t=0.0, points=tuple(points), length_m=None,
                         planning_failed=failed)


def score_lines(caplog):
    return [r.getMessage() for r in caplog.records if "walk score" in r.getMessage()]


async def tick(r, vx=0.5, wz=0.0):
    r.state.mark_refreshed(r.clock())
    r.link.last_cmd_vel = CmdVel(vx=vx, vy=0.0, wz=wz, captured_at=r.clock())
    await r.sup.tick()


async def test_a_walk_logs_one_score_line(rig, caplog):  # noqa: F811
    r = rig()
    r.link.last_nav_path = plan(0, [(0.0, 0.0), (9.0, 9.0)])  # the goal before this one
    r.clock.t = 10.0
    r.sup.arm()
    r.link.last_nav_path = plan(1, [(1.0, 2.0), (5.0, 2.0)])
    for i in range(60):  # 6 s walking 0.5 m/s along x
        r.clock.t = 10.0 + i * 0.1
        r.position.x_m = 1.0 + 0.05 * i
        await tick(r)
    with caplog.at_level(logging.INFO, logger=LOGGER):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "first plan 4.0 m" in line
    assert "plans 1," in line          # the previous goal's plan is not counted
    assert "turning in place 0.0 s" in line
    # 1.0 -> 3.95 m, summed over 0.5 s samples: the last 0.2 m is not sampled yet.
    assert "walked 2.8 m" in line
    assert "6 s;" in line
    caplog.clear()
    with caplog.at_level(logging.INFO, logger=LOGGER):
        r.sup.disarm()                 # a second disarm logs nothing more
    assert not score_lines(caplog)


async def test_turning_in_place_is_counted(rig, caplog):  # noqa: F811
    r = rig()
    r.clock.t = 1.0
    r.sup.arm()
    for i in range(31):  # 3 s turning on the spot
        r.clock.t = 1.0 + i * 0.1
        await tick(r, vx=0.0, wz=0.5)
    with caplog.at_level(logging.INFO, logger=LOGGER):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "turning in place 3.0 s (100 %)" in line


async def test_a_failed_plan_is_not_a_plan(rig, caplog):  # noqa: F811
    r = rig()
    r.sup.arm()
    r.link.last_nav_path = plan(1, [(1.0, 2.0), (5.0, 2.0)])
    await tick(r, vx=0.2)
    r.link.last_nav_path = plan(1, [(1.0, 2.0), (5.0, 2.0)], failed=True)
    r.clock.t += 0.1
    await tick(r, vx=0.2)
    with caplog.at_level(logging.INFO, logger=LOGGER):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "plans 1," in line


async def test_a_refusal_ends_the_score_too(rig, caplog):  # noqa: F811
    r = rig()
    r.sup.arm()
    await tick(r, vx=0.3)
    r.position.quality = "lost"
    with caplog.at_level(logging.INFO, logger=LOGGER):
        await tick(r, vx=0.3)
    assert r.sup.refusal == "localization_lost"
    assert len(score_lines(caplog)) == 1


async def test_a_broken_scorecard_never_changes_the_drive(rig, monkeypatch):  # noqa: F811
    r = rig()

    def boom(*a, **k):
        raise RuntimeError("scorecard bug")

    for name in ("begin", "end", "add_pose", "add_command", "add_plan"):
        monkeypatch.setattr(r.sup._score, name, boom)
    r.sup.arm()
    await tick(r, vx=0.3, wz=0.1)
    assert r.drive.sets and r.drive.sets[-1][0] == (0.3, 0.0, 0.1)
    r.sup.disarm()  # does not raise
    assert not r.sup.armed


async def test_the_position_is_still_read_once_per_tick(rig):  # noqa: F811
    r = rig()
    r.sup.arm()
    before = r.position.calls
    await tick(r, vx=0.3)
    assert r.position.calls - before == 1


async def test_a_sidestep_that_turns_is_walking_not_turning_in_place(rig, caplog):  # noqa: F811
    # MPPI's Omni mode (2026-11-24): vx ~0, vy 0.2 m/s, correcting heading.
    r = rig()
    r.clock.t = 1.0
    r.sup.arm()
    for i in range(31):
        r.clock.t = 1.0 + i * 0.1
        r.state.mark_refreshed(r.clock())
        r.link.last_controller = ControllerReport(FOLLOW_PATH_TIGHT, True, None, r.clock())
        r.link.last_cmd_vel = CmdVel(vx=0.0, vy=0.2, wz=0.3, captured_at=r.clock())
        await r.sup.tick()
    assert r.drive.sets[-1][0] == (0.0, 0.2, 0.3)                        # sent unchanged
    with caplog.at_level(logging.INFO, logger=LOGGER):
        r.sup.disarm()
    (line,) = score_lines(caplog)
    assert "turning in place 0.0 s" in line
