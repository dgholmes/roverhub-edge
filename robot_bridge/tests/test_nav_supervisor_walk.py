"""NavSupervisor's walk check: stopping a walk whose lidar no longer agrees
with AMCL (tracker 1-4-04, 1-4-08).

WalkLocalisationGate's rules one by one, then the gate inside the real
supervisor loop (test_nav_supervisor's rig): a broken rule stops the drive
before anything else is awaited, cancels the goal and tells the operator --
the path every other refusal takes -- and nothing restarts the walk but a new
arm(). The thresholds themselves are set from the office scans in
test_walk_check.py.
"""
import asyncio
import logging

import pytest

from nav_link import WalkCheckSample
from nav_supervisor import (
    WALK_JUMP_DEG,
    WALK_JUMP_M,
    WALK_MIN_FIT,
    WALK_OFFSET_CHECKS,
    WALK_POOR_FIT_CHECKS,
    WALK_SILENT_S,
    WALK_UNAVAILABLE_CHECKS,
    WalkLocalisationGate,
    walk_check_failure,
)
from program_runner import leg_disposition
from test_nav_supervisor import Rig, Running, wait_for


def sample(at=0.0, outcome="checked", reason=None, fit=0.8, best_fit=None, score=0.7, best_score=None,
           offset_m=0.02, offset_deg=0.5, jump_m=0.01, jump_deg=0.2, jump_s=1.0, pose_from="stamped"):
    if outcome != "checked":
        fit = best_fit = score = best_score = offset_m = offset_deg = pose_from = None
    else:
        best_fit = fit if best_fit is None else best_fit
        best_score = score if best_score is None else best_score
    return WalkCheckSample(goal=1, outcome=outcome, reason=reason, fit=fit, best_fit=best_fit, score=score,
                           best_score=best_score, offset_m=offset_m, offset_deg=offset_deg, jump_m=jump_m,
                           jump_deg=jump_deg, jump_s=jump_s, scan_age_s=0.1, captured_at=at,
                           pose_from=pose_from)


def offset(at=0.0, metres=0.5, degrees=0.5, best_fit=0.85, score=0.35, best_score=0.7):
    """AMCL's pose fits 0.3; a clear match sits `metres` / `degrees` away."""
    return sample(at, fit=0.3, best_fit=best_fit, score=score, best_score=best_score,
                  offset_m=metres, offset_deg=degrees)


def poor(at=0.0, fit=0.31):
    """The scan fits nowhere near AMCL's pose, nor near it."""
    return sample(at, fit=fit, best_fit=fit + 0.02, score=0.2, best_score=0.21, offset_m=0.1)


@pytest.fixture
def rig(make_config):
    def _make(**kwargs):
        return Rig(make_config, **kwargs)
    return _make


@pytest.fixture
def gate():
    g = WalkLocalisationGate()
    g.begin()
    return g


# --- one check on its own -------------------------------------------------------------


def test_a_good_check_breaks_nothing():
    assert walk_check_failure(sample()) is None


def test_a_jump_beyond_either_limit_is_a_failure_whatever_the_outcome():
    assert walk_check_failure(sample(jump_m=WALK_JUMP_M + 0.01)) == "jump"
    assert walk_check_failure(sample(jump_deg=WALK_JUMP_DEG + 0.1)) == "jump"
    assert walk_check_failure(sample(outcome="skipped", reason="turning", jump_m=WALK_JUMP_M + 0.01)) == "jump"
    assert walk_check_failure(sample(jump_m=WALK_JUMP_M, jump_deg=WALK_JUMP_DEG)) is None


def test_a_clear_better_fit_elsewhere_is_an_offset():
    assert walk_check_failure(offset()) == "offset"
    assert walk_check_failure(offset(metres=0.05, degrees=9.0)) == "offset"


def test_an_offset_within_the_limits_is_not_one():
    assert walk_check_failure(offset(metres=0.3, degrees=8.0)) == "poor_fit"  # fit 0.3 still counts


@pytest.mark.parametrize("kwargs", [
    dict(score=0.6, best_score=0.65),   # a corridor: the best fit along it is no better
    dict(best_fit=0.45),                # the "better" fit is no match by itself either
])
def test_an_offset_that_is_not_clearly_better_or_not_a_match_is_not_one(kwargs):
    assert walk_check_failure(offset(**kwargs)) != "offset"


def test_a_fit_under_the_limit_is_poor():
    assert walk_check_failure(poor(fit=WALK_MIN_FIT - 0.01)) == "poor_fit"
    assert walk_check_failure(sample(fit=WALK_MIN_FIT)) is None


def test_skipped_and_unavailable_checks_judge_nothing_but_the_jump():
    assert walk_check_failure(sample(outcome="skipped", reason="turning")) is None
    assert walk_check_failure(sample(outcome="unavailable", reason="no_pose")) is None


# --- the gate: runs of checks ----------------------------------------------------------


def test_the_fit_must_stay_poor_for_three_checks(gate):
    assert WALK_POOR_FIT_CHECKS == 3
    gate.add(poor(0.0))
    gate.add(poor(1.0))
    assert gate.refusal(1.0) is None
    gate.add(poor(2.0, fit=0.31))
    assert gate.refusal(2.0) == "localization_lost: scan no longer matches the map (fit 0.31 for 3 s)"


def test_one_good_fit_breaks_the_poor_run(gate):
    for s in (poor(0.0), poor(1.0), sample(2.0), poor(3.0), poor(4.0)):
        gate.add(s)
    assert gate.refusal(5.0) is None


def test_skips_and_unavailable_checks_neither_count_nor_break_a_run(gate):
    gate.add(poor(0.0))
    gate.add(sample(1.0, outcome="skipped", reason="turning"))
    gate.add(poor(2.0))
    gate.add(sample(3.0, outcome="unavailable", reason="no_pose"))
    assert gate.refusal(3.0) is None
    gate.add(poor(4.0))
    assert gate.refusal(4.0).startswith("localization_lost: scan no longer matches the map")


def test_an_offset_must_hold_for_two_checks(gate):
    assert WALK_OFFSET_CHECKS == 2
    gate.add(offset(0.0))
    assert gate.refusal(0.0) is None
    gate.add(offset(1.0, metres=0.52, degrees=3.0))
    assert gate.refusal(1.0) == "localization_lost: the scan fits 0.52 m / 3 deg from where AMCL has the robot"


def test_an_offset_check_then_a_good_one_starts_again(gate):
    gate.add(offset(0.0))
    gate.add(sample(1.0))
    gate.add(offset(2.0))
    assert gate.refusal(2.0) is None


def test_one_jump_is_enough(gate):
    gate.add(sample(0.0, jump_m=0.62, jump_deg=4.0, jump_s=1.0))
    assert gate.refusal(0.0) == "localization_lost: position jumped 0.62 m / 4 deg in 1.0 s, more than odometry moved"


def test_a_check_that_cannot_run_five_times_in_a_row_stops_the_walk(gate):
    assert WALK_UNAVAILABLE_CHECKS == 5
    for at in range(4):
        gate.add(sample(float(at), outcome="unavailable", reason="no_pose"))
    gate.add(sample(4.0))  # one that ran
    for at in range(5, 9):
        gate.add(sample(float(at), outcome="unavailable", reason="no_pose"))
    assert gate.refusal(8.0) is None
    gate.add(sample(9.0, outcome="unavailable", reason="no_pose"))
    assert gate.refusal(9.0) == "localization_lost: the lidar check could not run (no_pose) for 5 checks"


def test_silence_after_the_first_check_stops_the_walk(gate):
    gate.add(sample(10.0))
    assert gate.refusal(10.0 + WALK_SILENT_S) is None
    assert gate.refusal(10.0 + WALK_SILENT_S + 0.5) == "localization_lost: no lidar check for 6 s"


def test_a_relay_that_never_sends_a_check_is_not_judged_by_silence(gate):
    """An older child, or one started with --no-walk-check."""
    assert gate.refusal(1000.0) is None


def test_a_refusal_is_latched_until_the_next_goal(gate):
    gate.add(sample(0.0, jump_m=1.0))
    reason = gate.refusal(0.0)
    gate.add(sample(1.0))
    assert gate.refusal(1.0) == reason
    gate.begin()
    assert gate.refusal(1.0) is None


def test_an_inactive_gate_ignores_everything():
    g = WalkLocalisationGate()
    g.add(sample(0.0, jump_m=5.0))
    assert g.refusal(100.0) is None and not g.active
    g.begin()
    g.end()
    g.add(sample(0.0, jump_m=5.0))
    assert g.refusal(100.0) is None


def test_turned_off_it_never_activates():
    g = WalkLocalisationGate(enabled=False)
    g.begin()
    for at in range(10):
        g.add(poor(float(at)))
    assert not g.active and g.refusal(100.0) is None


def test_each_goal_logs_what_its_checks_saw_once(gate, caplog):
    gate.add(sample(0.0, fit=0.7, offset_m=0.04, jump_m=0.03))
    gate.add(sample(1.0, outcome="skipped", reason="turning", jump_m=0.05, jump_deg=1.5))
    gate.add(sample(2.0, fit=0.55, offset_m=0.02, offset_deg=1.2, pose_from="latest"))
    with caplog.at_level(logging.INFO, logger="robot_bridge.nav_supervisor"):
        gate.end()
        gate.end()
    record, = [r for r in caplog.records if "walk check" in r.getMessage()]
    text = record.getMessage()
    assert "2 checked (pose at the scan's stamp 1, latest transform 1), 1 skipped, 0 unavailable" in text
    assert "fit min 0.55" in text and "0.04 m / 1.2 deg" in text and "0.05 m / 1.5 deg" in text


# --- inside the supervisor ---------------------------------------------------------------


def test_the_supervisor_hands_the_link_its_gate(rig):
    r = rig()
    assert r.link.on_walk_check == r.sup.walk_gate.add
    assert r.sup.walk_gate.enabled


def test_checks_before_arming_never_refuse_a_start(rig):
    r = rig()
    for at in range(10):
        r.link.on_walk_check(poor(float(at)))
    assert r.sup.may_drive() is None


async def test_a_walk_that_loses_the_map_stops_cancels_and_says_why(rig):
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 2)
        for at in range(3):
            r.link.on_walk_check(poor(float(at), fit=0.28))
        await wait_for(lambda: reasons)
        sets_at_refusal = len(r.drive.sets)
        # The stop first, then the cancel: the path every refusal takes.
        assert r.log[sets_at_refusal:] == [("stop",), ("cancel",)]
        # Good checks afterwards do not restart it: a person must.
        for at in range(3, 10):
            r.link.on_walk_check(sample(float(at)))
            r.fresh()
            await asyncio.sleep(0.002)
        assert len(r.drive.sets) == sets_at_refusal
    assert reasons == ["localization_lost: scan no longer matches the map (fit 0.28 for 3 s)"]
    assert r.sup.refusal == reasons[0] and not r.sup.armed
    assert r.link.cancels == 1


async def test_a_jump_mid_walk_stops_it_at_once(rig):
    r = rig()
    reasons = []
    r.sup.on_refusal = reasons.append
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.link.on_walk_check(sample(0.0, jump_m=0.8, jump_deg=2.0, jump_s=1.0))
        await wait_for(lambda: reasons)
    assert reasons == ["localization_lost: position jumped 0.80 m / 2 deg in 1.0 s, more than odometry moved"]


async def test_the_walk_check_comes_after_every_other_rule(rig):
    r = rig()
    r.fresh()
    r.sup.arm()
    r.link.on_walk_check(sample(0.0, jump_m=1.0))
    r.link.scan_ages["lidar"] = None
    assert r.sup.may_drive() == "scan_stale: lidar"
    r.link.scan_ages["lidar"] = 0.0
    assert r.sup.may_drive().startswith("localization_lost: position jumped")


async def test_a_new_goal_starts_with_a_clean_gate(rig):
    r = rig()
    r.sup.arm()
    r.link.on_walk_check(sample(0.0, jump_m=1.0))
    assert r.sup.may_drive() is not None
    r.sup.disarm()
    r.sup.arm()
    assert r.sup.may_drive() is None


async def test_disarming_or_another_refusal_ends_the_gate(rig):
    r = rig()
    r.sup.arm()
    r.sup.disarm()
    assert not r.sup.walk_gate.active
    r.fresh()
    r.sup.arm()
    async with Running(r.sup):
        await wait_for(lambda: len(r.drive.sets) >= 1)
        r.safety.trigger_estop()
        await wait_for(lambda: r.sup.refusal == "estop")
    assert not r.sup.walk_gate.active


async def test_turned_off_the_supervisor_walks_on(rig):
    r = rig()
    r.sup.walk_gate.enabled = False
    r.fresh()
    r.sup.arm()
    for at in range(10):
        r.link.on_walk_check(poor(float(at)))
        r.link.on_walk_check(sample(float(at), jump_m=2.0))
    assert r.sup.may_drive() is None


def test_construction_takes_the_setting(rig):
    r = rig()
    from nav_supervisor import NavSupervisor
    sup = NavSupervisor(r.link, r.drive, r.safety, r.position, r.joy, r.state, r.battery.read,
                        zone_check=r.zones.check, walk_check=False)
    assert not sup.walk_gate.enabled


@pytest.mark.parametrize("reason", [
    "localization_lost: scan no longer matches the map (fit 0.31 for 3 s)",
    "localization_lost: the scan fits 0.52 m / 3 deg from where AMCL has the robot",
    "localization_lost: position jumped 0.62 m / 4 deg in 1.0 s, more than odometry moved",
    "localization_lost: the lidar check could not run (no_pose) for 5 checks",
    "localization_lost: no lidar check for 6 s",
])
def test_a_route_leg_stopped_by_the_walk_check_is_treated_as_a_lost_pose(reason):
    """The family localization_lost already had: the leg is retried, through
    the pre-walk check that reseeds AMCL or refuses (program_runner)."""
    assert leg_disposition(reason) == leg_disposition("localization_lost")
    assert leg_disposition("REJECTED_NAV_REFUSED: " + reason) == leg_disposition("localization_lost")


def test_checks_at_the_latest_transform_are_judged_like_any_other(gate):
    gate.add(offset(0.0))
    gate.add(sample(1.0, fit=0.3, best_fit=0.85, score=0.35, best_score=0.7, offset_m=0.5,
                    pose_from="latest"))
    assert gate.refusal(1.0).startswith("localization_lost: the scan fits 0.50 m")


def test_no_pose_either_way_five_times_in_a_row_stops_the_walk(gate):
    """The child's "no_pose": neither TF at the scan's stamp nor a latest
    transform close enough to it."""
    for at in range(WALK_UNAVAILABLE_CHECKS):
        assert gate.refusal(float(at)) is None
        gate.add(sample(float(at), outcome="unavailable", reason="no_pose"))
    assert gate.refusal(5.0) == "localization_lost: the lidar check could not run (no_pose) for 5 checks"


# ---- the walk check pauses on a flight (2026-12-13) ----------------------------------

import math  # noqa: E402

from nav_supervisor import FLIGHT_ENTER_S, LEVEL_HOLD_S, WalkLocalisationGate  # noqa: E402


def tilted_gate():
    """A gate whose IMU pitch the test sets, in degrees."""
    pitch = {"deg": 0.0}
    g = WalkLocalisationGate(pitch=lambda: None if pitch["deg"] is None else math.radians(pitch["deg"]))
    g.begin()
    return g, pitch


def test_offsets_on_a_flight_do_not_stop_the_walk_and_the_landing_is_judged_afresh():
    """PICT 2026-12-13: goals stopped 0.44-0.55 m 'lost' as the robot tipped
    into the stairwell. On a flight nothing counts; level again, it judges."""
    g, pitch = tilted_gate()
    g.add(offset(0.0))                       # level: one offset, run of 1
    pitch["deg"] = -25.0                     # tipping down the flight
    assert g.refusal(0.1) is None
    assert g.refusal(0.1 + FLIGHT_ENTER_S) is None and g.tilt.on_flight
    t = 1.0
    for _ in range(20):                      # offsets, poor fits, silence: none count
        g.add(offset(t)); g.add(poor(t + 0.1))
        assert g.refusal(t + 0.2) is None
        t += 0.5
    assert g.refusal(t + 30.0) is None       # no silence rule on a flight
    t += 30.0
    pitch["deg"] = 1.0                       # the landing
    assert g.refusal(t) is None and g.tilt.on_flight
    assert g.refusal(t + LEVEL_HOLD_S) is None and not g.tilt.on_flight
    g.add(offset(t + 1.5))                   # the run started afresh: one is not enough
    assert g.refusal(t + 1.6) is None
    g.add(offset(t + 2.0))
    assert g.refusal(t + 2.1).startswith("localization_lost: the scan fits")


def test_a_short_tilt_does_not_pause_the_check():
    g, pitch = tilted_gate()
    pitch["deg"] = 15.0
    g.refusal(0.0)
    g.add(offset(FLIGHT_ENTER_S / 2))
    pitch["deg"] = 0.0
    g.add(offset(FLIGHT_ENTER_S))
    assert not g.tilt.on_flight
    assert g.refusal(FLIGHT_ENTER_S + 0.1).startswith("localization_lost")


def test_with_no_pitch_the_check_is_as_before():
    g, pitch = tilted_gate()
    pitch["deg"] = None
    g.add(offset(0.0)); g.add(offset(0.5))
    assert g.refusal(0.6).startswith("localization_lost")
    plain = WalkLocalisationGate()
    plain.begin()
    plain.add(offset(0.0)); plain.add(offset(0.5))
    assert plain.refusal(0.6).startswith("localization_lost")


def test_a_new_goal_starts_level():
    g, pitch = tilted_gate()
    pitch["deg"] = 20.0
    g.refusal(0.0); g.refusal(1.0)
    assert g.tilt.on_flight
    g.begin()
    assert not g.tilt.on_flight
