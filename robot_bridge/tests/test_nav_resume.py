"""A tap goal stopped by the walk check re-checks its position and resumes
once (nav_goals.py RE-CHECKING THE POSITION; operator's ruling 2026-11-12).

On 2026-11-12 two goals into a desk cluster ended `localization_lost: ...`
and seconds later the relay's idle re-localisation corrected the pose by
0.26 m and 0.15 m: the goals were already over. Now the goal waits, still
reported `active`, for the lidar to confirm or correct the position, and is
then sent again through the NAV_GOTO path -- once.

The rig is test_command_sender's (real NavLink over a fake child, real
supervisor, controller, sender and safety manager) on a fake clock, with the
resend wired as main wires it.
"""
import asyncio
import logging

import pytest

from cloud_loss import CloudLossPolicy
from nav_goals import RECHECK_REASON_PREFIX, RESUME_CHECK_GAP_S, RESUME_STILL_S, RESUME_WAIT_S
from nav_relay_process import idle_relocalise_line, walk_check_line
from scan_locate import WalkCheck
from test_command_sender import NAV_MAP, _nav_settle, nav_rig
from test_nav_supervisor import Clock

T0 = 1000.0
POOR = WalkCheck(0.27, 0.2, (1.0, 2.0, 0.0), 0.3, 0.21, 0.1, 1.0)
WALK_LOST = "localization_lost: scan no longer matches the map"


def _lost_check(request):
    return {"outcome": "lost", "reason": "poor_fit", "x": None, "y": None, "yaw": None,
            "from": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "fit": 0.3, "settled": False}


def _reseeded_check(request):
    return {"outcome": "reseeded", "reason": None, "x": 0.3, "y": 0.4, "yaw": 0.0,
            "from": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "fit": 0.85, "settled": True}


async def _rig(make_config, wire=True, **kwargs):
    clock = Clock(T0)
    rig = await nav_rig(make_config, clock=clock, **kwargs)
    rig.clock = clock
    if wire:
        rig.nav.on_resume = rig.sender.resend_nav_goal
    return rig


async def _advance(rig, seconds, still=False):
    """Move the clock on. The scans stay fresh (the relay keeps reporting),
    and with `still` the relay reports the robot's odometry standing still."""
    rig.clock.t += seconds
    rig.proc.say({"scans": {"lidar": 0.0, "front": 0.0, "back": 0.0, "t": 0.0}})
    if still:
        rig.proc.say({"odom": {"vx": 0.0, "vy": 0.0, "wz": 0.0}})
    await _nav_settle()


async def _walk_stop(rig):
    """Three poor walk checks: the supervisor refuses the walk."""
    for at in range(3):
        rig.proc.say(walk_check_line(rig.link.goal_seq, "checked", None, POOR, None, 0.1, float(at),
                                     "stamped"))
    await _nav_settle()
    await rig.sup.tick()
    await _nav_settle()


async def _walking_then_stopped(rig):
    await rig.goto()
    assert rig.sup.armed
    await _advance(rig, 0.1)
    await _walk_stop(rig)


def _idle(rig, outcome="reseeded", moved=0.26):
    pose = (moved, 0.0, 0.0) if outcome == "reseeded" else None
    rig.proc.say(idle_relocalise_line(outcome, None if outcome == "reseeded" else "poor_fit",
                                      (0.0, 0.0, 0.0), pose, 0.8, 0.4, 0))


async def _until(predicate, what):
    for _ in range(500):
        if predicate():
            return
        await asyncio.sleep(0)
    raise AssertionError(f"never: {what}")


async def _resumed(rig, goals_before=1):
    """The resend reached the child; Nav2 accepts it; the resend returns."""
    await _until(lambda: len(rig.goals()) > goals_before or not rig.nav._resends, "the goal was resent")
    assert len(rig.goals()) == goals_before + 1, "the goal was not resent"
    await rig.answer("accepted")
    await _until(lambda: not rig.nav._resends, "the resend returned")


async def _no_resend(rig):
    await _until(lambda: not rig.nav._resends, "the resend returned")
    await _nav_settle()
    assert len(rig.goals()) == 1, rig.goals()


def _assert_waiting(rig):
    status = rig.nav.status
    assert rig.nav.rechecking and rig.nav.active
    assert status.state == "active"
    assert status.reason.startswith(RECHECK_REASON_PREFIX + WALK_LOST)
    assert rig.safety.control_owner == "nav:goal-1"
    assert not rig.sup.armed


# --- entering the wait ------------------------------------------------------------


async def test_a_walk_check_stop_waits_still_active_with_the_robot_stopped(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)

    _assert_waiting(rig)
    # The supervisor stopped the drive and cancelled the Nav2 goal, as for any refusal.
    assert {"cancel": True} in rig.proc.sent()
    # The console never saw it end: every status since the goal began is active.
    assert [s.state for s in rig.statuses] == ["active", "active"]
    assert rig.statuses[-1].goal_id == "goal-1"
    # Nav2's word on the cancelled goal is not this goal's end.
    await rig.answer("canceled")
    _assert_waiting(rig)


async def test_nothing_drives_the_robot_while_it_waits(make_config):
    from nav_link import CmdVel

    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    sets = list(rig.drive.sets)
    rig.link.last_cmd_vel = CmdVel(0.3, 0.0, 0.0, captured_at=rig.clock())
    for _ in range(3):
        await rig.sup.tick()
        await rig.nav.check_once()
    assert rig.drive.sets == sets
    _assert_waiting(rig)


# --- resuming ---------------------------------------------------------------------


async def test_resumes_once_after_the_idle_check_reseeds(make_config, caplog):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    acks = len(rig.acks)
    await _advance(rig, 3.0)
    _idle(rig, "reseeded", moved=0.26)
    await _nav_settle()
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_goals"):
        await rig.nav.check_once()
        await _resumed(rig)

    first, second = rig.goals()
    assert (first["x"], first["y"], first["yaw"]) == (second["x"], second["y"], second["yaw"])
    assert second["id"] == first["id"] + 1
    status = rig.nav.status
    assert (status.goal_id, status.state, status.reason) == ("goal-1", "active", None)
    assert not rig.nav.rechecking and rig.sup.armed
    assert rig.safety.control_owner == "nav:goal-1"
    # Every status the console saw was active: it never ended and came back.
    assert {s.state for s in rig.statuses} == {"active"}
    # The resend is not acked: the console acked this goal once.
    assert len(rig.acks) == acks
    # It went through the NAV_GOTO path: the pre-walk check ran again.
    assert len(rig.checks()) == 2
    assert any("resuming nav goal goal-1 after the lidar corrected the position by 0.26 m" in r.message
               for r in caplog.records if r.levelno == logging.INFO)


async def test_resumes_after_its_own_check_says_ok(make_config, caplog):
    """The relay never sends an idle "ok" (it only counts them), so once the
    robot has stood still the bridge asks the same question itself."""
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    checks = len(rig.checks())
    await _advance(rig, 0.2, still=True)
    await rig.nav.check_once()
    assert len(rig.checks()) == checks, "asked before the robot had stood still long enough"
    await _advance(rig, RESUME_STILL_S + 0.1, still=True)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_goals"):
        await rig.nav.check_once()  # asks
        await _nav_settle()
        assert len(rig.checks()) == checks + 1
        await rig.nav.check_once()  # reads the "ok" and resumes
        await _resumed(rig)
    assert rig.nav.status.state == "active" and rig.sup.armed
    assert any("corrected the position by 0.00 m" in r.message for r in caplog.records)


async def test_its_own_check_reseeding_counts_too(make_config, caplog):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.check_answer = _reseeded_check
    await _advance(rig, 0.1, still=True)
    await rig.nav.check_once()
    await _advance(rig, RESUME_STILL_S + 0.1, still=True)
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_goals"):
        await rig.nav.check_once()
        await _nav_settle()
        await rig.nav.check_once()
        await _resumed(rig)
    assert any("corrected the position by 0.50 m" in r.message for r in caplog.records)


async def test_a_lost_answer_keeps_it_waiting_and_a_later_ok_resumes_it(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.check_answer = _lost_check
    _idle(rig, "lost")
    await _advance(rig, 0.1, still=True)
    await rig.nav.check_once()
    await _advance(rig, RESUME_STILL_S + 0.1, still=True)
    await rig.nav.check_once()
    await _nav_settle()
    await rig.nav.check_once()
    _assert_waiting(rig)
    assert len(rig.goals()) == 1
    asked = len(rig.checks())
    # Not again straight away: a check costs the Jetson seconds.
    await _advance(rig, 0.5, still=True)
    await rig.nav.check_once()
    assert len(rig.checks()) == asked
    from test_command_sender import _ok_check
    rig.check_answer = _ok_check
    await _advance(rig, RESUME_CHECK_GAP_S, still=True)
    await rig.nav.check_once()
    await _nav_settle()
    await rig.nav.check_once()
    await _resumed(rig)
    assert rig.nav.status.state == "active" and rig.sup.armed


async def test_an_idle_correction_from_before_the_stop_does_not_count(make_config, caplog):
    rig = await _rig(make_config)
    await rig.goto()
    _idle(rig, "reseeded")   # read before the stop
    await _nav_settle()
    await _advance(rig, 0.1)
    await _walk_stop(rig)
    _assert_waiting(rig)
    await _advance(rig, 2.0)
    await rig.nav.check_once()
    _assert_waiting(rig)
    await _advance(rig, RESUME_WAIT_S)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_goals"):
        await rig.nav.check_once()
        await rig.nav._drain_tails()
    await _no_resend(rig)
    assert rig.nav.status.state == "refused"


async def test_no_resume_after_the_window_ends_it_as_before(make_config, caplog):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await _advance(rig, RESUME_WAIT_S - 0.5)
    await rig.nav.check_once()
    _assert_waiting(rig)
    await _advance(rig, 0.6)
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_goals"):
        await rig.nav.check_once()
        await rig.nav._drain_tails()
    status = rig.nav.status
    # Exactly the end it would have had at the stop: the walk check's own reason.
    assert status.state == "refused" and status.reason.startswith(WALK_LOST)
    assert not status.reason.startswith(RECHECK_REASON_PREFIX)
    assert not rig.nav.rechecking and rig.safety.control_owner is None
    assert any("re-check did not confirm" in r.message for r in caplog.records)
    # A correction arriving later changes nothing.
    _idle(rig, "reseeded")
    await _nav_settle()
    await rig.nav.check_once()
    await _no_resend(rig)


async def test_a_correction_after_the_window_closed_is_not_acted_on(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await _advance(rig, RESUME_WAIT_S + 1.0)
    await rig.nav.check_once()
    await rig.nav._drain_tails()
    _idle(rig, "reseeded")
    await _nav_settle()
    await rig.nav.check_once()
    await _no_resend(rig)


async def test_a_second_walk_check_stop_ends_the_resumed_goal(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await _advance(rig, 2.0)
    _idle(rig, "reseeded")
    await _nav_settle()
    await rig.nav.check_once()
    await _resumed(rig)
    assert rig.sup.armed

    await _advance(rig, 1.0)
    await _walk_stop(rig)
    await rig.nav._drain_tails()
    status = rig.nav.status
    assert status.state == "refused" and status.reason.startswith(WALK_LOST)
    assert not rig.nav.rechecking and rig.safety.control_owner is None
    _idle(rig, "reseeded")
    await _advance(rig, 1.0)
    await rig.nav.check_once()
    await _nav_settle()
    assert len(rig.goals()) == 2


async def test_a_resend_the_pre_walk_check_refuses_ends_it_with_the_original_reason(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.check_answer = _lost_check   # the resend's own pre-walk check
    await _advance(rig, 1.0)
    _idle(rig, "reseeded")
    await _nav_settle()
    await rig.nav.check_once()
    await _no_resend(rig)
    await rig.nav._drain_tails()
    status = rig.nav.status
    assert status.state == "refused" and status.reason.startswith(WALK_LOST)
    assert rig.safety.control_owner is None and not rig.nav.rechecking


# --- what ends the wait, with nothing resent ----------------------------------------


async def _correction_arrives(rig):
    """What would have resumed the goal, had the wait still been on."""
    await _advance(rig, 1.0, still=True)
    _idle(rig, "reseeded")
    await _nav_settle()
    await rig.nav.check_once()
    await _no_resend(rig)
    await rig.nav._drain_tails()
    assert not rig.nav.rechecking


@pytest.mark.parametrize("command_type, who, state, reason, owner", [
    ("NAV_CANCEL", "operator-1", "canceled", "operator", None),
    ("ESTOP", "operator-1", "canceled", "estop", None),
    ("RELEASE_CONTROL", "operator-1", "canceled", "release_control", None),
    ("TAKE_CONTROL", "operator-2", "canceled", "operator_took_control", "operator-2"),
])
async def test_an_overriding_command_ends_the_wait(make_config, command_type, who, state, reason, owner):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await rig.send(command_type, who=who, command_id="cmd-2")
    status = rig.nav.status
    assert (status.goal_id, status.state, status.reason) == ("goal-1", state, reason)
    await _correction_arrives(rig)
    assert rig.nav.status.state == state
    assert rig.safety.control_owner == owner


async def test_a_new_nav_goto_ends_the_wait_and_replaces_the_goal(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await _advance(rig, 0.5)
    await rig.goto("goal-2", x_m=3.0)
    ended = [s for s in rig.statuses if s.goal_id == "goal-1" and s.state != "active"]
    assert [(s.state, s.reason) for s in ended] == [("canceled", "superseded")]
    assert rig.nav.status.goal_id == "goal-2" and rig.nav.status.state == "active"
    assert [g["x"] for g in rig.goals()] == [1.5, 3.0]
    # The new goal was checked before it walked, like any goal from a standstill.
    assert len(rig.checks()) == 2
    _idle(rig, "reseeded")
    await _advance(rig, 1.0)
    await rig.nav.check_once()
    await _nav_settle()
    assert len(rig.goals()) == 2 and not rig.nav._resends


async def test_a_nav_goto_refused_at_the_gate_still_ends_the_wait(make_config):
    """The operator tapped somewhere else: the old goal must not walk on,
    whether or not the new one is allowed."""
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await rig.goto("goal-2", accept=False, map_id="map-old")
    assert (rig.nav.status.goal_id, rig.nav.status.state, rig.nav.status.reason) == (
        "goal-1", "canceled", "superseded")
    await _correction_arrives(rig)


async def test_start_mission_ends_the_wait(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    await rig.send("START_MISSION", params={"run_id": "run-1", "steps": []}, command_id="cmd-2")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "superseded")
    await _correction_arrives(rig)


async def test_a_mission_taking_the_hold_ends_the_wait(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.safety.acquire_control("mission:run-1")
    await rig.nav.check_once()
    await rig.nav._drain_tails()
    assert rig.nav.status.state == "refused" and rig.nav.status.reason.startswith(WALK_LOST)
    assert rig.safety.control_owner == "mission:run-1"   # never released from under it
    await _correction_arrives(rig)


async def test_the_cloud_loss_policy_ends_the_wait(make_config):
    class _NoRun:
        active_run = None

        def abort(self, reason):
            pass

    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    policy = CloudLossPolicy(
        enabled=True, grace_s=10.0, safe_stop_s=30.0, disconnected_for=lambda: 11.0,
        safety=rig.safety, executor=_NoRun(), nav=rig.nav, stop_all_motion=rig.sender.stop_all_motion,
        adapter=rig.adapter)
    await policy.check_once()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "cloud_lost")
    await _correction_arrives(rig)


async def test_the_robot_link_going_down_ends_the_wait(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.state._live_clock = lambda: T0 - 100.0   # the telemetry loop stopped getting answers
    await rig.nav.check_once()
    assert rig.nav.status.state == "refused" and rig.nav.status.reason.startswith(WALK_LOST)
    await _correction_arrives(rig)


async def test_the_nav_relay_dying_ends_the_wait(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.proc.die()
    await _nav_settle()
    await rig.nav.check_once()
    assert rig.nav.status.state == "refused" and rig.nav.status.reason.startswith("nav_link: ")
    assert not rig.nav.rechecking


async def test_the_nav_relay_restarting_ends_the_wait(make_config):
    """A restart that has already made the link look healthy again."""
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.link.restarts += 1
    await rig.nav.check_once()
    assert rig.nav.status.state == "refused" and rig.nav.status.reason.startswith(WALK_LOST)
    await _correction_arrives(rig)


async def test_the_remote_going_live_ends_the_wait(make_config):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    rig.joy_link.remote = True
    await rig.nav.check_once()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", "joy_unusable: remote active")
    rig.joy_link.remote = False
    await _correction_arrives(rig)


async def test_a_cancel_landing_while_the_resend_is_in_flight_wins(make_config, caplog):
    rig = await _rig(make_config)
    await _walking_then_stopped(rig)
    held = []
    rig.check_answer = lambda request: held.append(request) or None   # the pre-walk check is slow
    await _advance(rig, 1.0)
    _idle(rig, "reseeded")
    await _nav_settle()
    await rig.nav.check_once()
    await _until(lambda: held, "the resend's pre-walk check was asked")
    assert rig.nav.rechecking and rig.nav.is_resend("goal-1")

    await rig.send("NAV_CANCEL", command_id="cmd-2")
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator")
    from test_command_sender import _ok_check
    rig.proc.say({"locate_result": {"id": held[0]["id"], **_ok_check(held[0])}})
    with caplog.at_level(logging.WARNING, logger="robot_bridge.nav_goals"):
        await _no_resend(rig)
    # It got as far as start(), which refused it: the wait it resumed was over.
    assert any("REJECTED_NAV_CANCELLED: the goal's position re-check ended" in r.message
               for r in caplog.records)
    await rig.nav._drain_tails()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("canceled", "operator")
    assert rig.safety.control_owner is None and not rig.sup.armed


# --- what is not re-checked ---------------------------------------------------------


@pytest.mark.parametrize("setup, reason", [
    (lambda r: setattr(r.position, "quality", "lost"), "localization_lost"),   # AMCL's own, no walk check
    (lambda r: setattr(r, "battery", 3.0), "battery_critical"),
])
async def test_other_supervisor_refusals_end_the_goal_at_once(make_config, setup, reason):
    rig = await _rig(make_config)
    await rig.goto()
    setup(rig)
    await rig.sup.tick()
    await rig.nav._drain_tails()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("refused", reason)
    assert not rig.nav.rechecking and rig.safety.control_owner is None


async def test_a_nav2_abort_is_not_re_checked(make_config):
    # It is held stuck instead (0.0.27, nav_stuck.py); with the "stop" policy
    # it then ends as it always did.
    rig = await _rig(make_config)
    rig.nav.stuck_policy = lambda: "stop"
    await rig.goto()
    await rig.answer("aborted")
    await rig.nav._drain_tails()
    assert (rig.nav.status.state, rig.nav.status.reason) == ("aborted", "nav2_aborted")
    assert not rig.nav.rechecking


async def test_a_mission_leg_stopped_by_the_walk_check_is_left_to_its_runner(make_config):
    from shared.schemas.commands import NavGotoParams

    rig = await _rig(make_config)
    rig.safety.acquire_control("mission:run-1")
    goal = NavGotoParams(x_m=1.5, y_m=-2.0, yaw_rad=None, map_id=NAV_MAP, floor_id="f1")
    task = asyncio.ensure_future(rig.nav.start("leg-1", goal, owner="mission:run-1"))
    await rig.until_goal_sent(1, task)
    await rig.answer("accepted")
    await task
    await _walk_stop(rig)
    assert rig.nav.status.state == "refused" and rig.nav.status.reason.startswith(WALK_LOST)
    assert not rig.nav.rechecking


async def test_without_the_resend_wired_or_with_no_wait_it_ends_as_before(make_config):
    for rig in (await _rig(make_config, wire=False), await _rig(make_config)):
        if rig.nav.on_resume is not None:
            rig.nav._resume_wait_s = 0.0
        await _walking_then_stopped(rig)
        assert rig.nav.status.state == "refused" and rig.nav.status.reason.startswith(WALK_LOST)
        assert not rig.nav.rechecking


# --- Return home (0.0.33) -----------------------------------------------------------


async def test_a_return_home_resumes_as_a_return(make_config):
    """The resend goes out as a NAV_GOTO (resend_nav_goal), but it is the same
    goal: the console must keep reading "Returning home", not a tapped walk."""
    rig = await _rig(make_config)
    params = {"x_m": 1.5, "y_m": -2.0, "yaw_rad": 0.5, "map_id": NAV_MAP, "floor_id": "f1"}
    task = asyncio.ensure_future(rig.send("RETURN", "operator-1", params, "goal-1"))
    await rig.until_goal_sent(1, task)
    await rig.answer("accepted")
    assert (await task).current_stage == "execution_completed"
    assert rig.sup.armed and rig.nav.status.purpose == "return"
    await _advance(rig, 0.1)
    await _walk_stop(rig)
    _assert_waiting(rig)

    await _advance(rig, 3.0)
    _idle(rig, "reseeded", moved=0.26)
    await _nav_settle()
    await rig.nav.check_once()
    await _resumed(rig)

    assert rig.nav.status.state == "active" and rig.sup.armed
    assert {s.purpose for s in rig.statuses} == {"return"}
