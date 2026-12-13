"""battery_watch.BatteryWatch: the run's battery picture and the §C.2
decision (spec 2026-12-10). Pure: a fake clock, no I/O."""
import pytest

from battery_watch import BatteryWatch
from shared.schemas.energy import DEFAULT_PROFILE, BatteryReturnSettings, EnergyProfile


class Clock:
    def __init__(self, t=1000.0):
        self.t = t

    def __call__(self):
        return self.t


def watch(clock=None, profile=None, **settings):
    return BatteryWatch(profile, BatteryReturnSettings(**settings), clock or Clock())


def test_the_spec_80_m_example_returns_at_25_to_30():
    w = watch()
    w.record(60.0, True)
    est = w.walking(80.0, "planner")
    assert 25.0 <= est.returns_at_pct <= 30.0
    assert est.path_home_m == 80.0 and est.path_source == "planner"
    assert est.decision == "continue" and est.pct == 60.0
    before = w.before_leg(0.0, 0.0, 80.0, "backend_grid")
    assert 25.0 <= before.returns_at_pct <= 30.0


def test_a_lying_reading_does_not_raise_the_decision_pct():
    clock = Clock()
    w = watch(clock)
    w.record(38.0, True)
    clock.t += 5
    w.record(41.0, False)   # the gauge recovers while lying
    clock.t += 5
    w.record(38.0, True)
    assert w.pct() == 38.0


def test_only_lying_readings_use_the_lowest_of_them():
    clock = Clock()
    w = watch(clock)
    w.record(41.0, False)
    w.record(40.0, False)
    assert w.pct() == 40.0


def test_readings_older_than_the_window_are_forgotten():
    clock = Clock()
    w = watch(clock)
    w.record(30.0, True)
    clock.t += 61
    w.record(50.0, True)
    assert w.pct() == 50.0


def test_an_unknown_reading_is_not_recorded():
    w = watch()
    w.record(None, True)
    assert w.pct() is None
    assert w.before_leg(10.0, 0.0, 10.0, "planner").decision == "unknown"


def test_k_stays_1_below_8_points_used():
    clock = Clock()
    w = watch(clock)
    w.record(80.0, True)
    clock.t += 1
    w.record(73.0, True)   # 7 points used
    clock.t += 61          # the 80 has left the window
    w.record(73.0, True)
    w.note_used(1.0)
    assert w.k == 1.0


def test_k_corrects_upward_only_once_8_points_are_used():
    clock = Clock()
    w = watch(clock)
    w.record(80.0, True)
    clock.t += 61
    w.record(68.0, True)   # 12 points used against 6 predicted
    w.note_used(6.0)
    assert w.k == 2.0
    w.note_used(24.0)      # better than predicted: never below 1
    assert w.k == 1.0


def test_k_scales_the_estimate():
    clock = Clock()
    w = watch(clock)
    w.record(80.0, True)
    clock.t += 61
    w.record(68.0, True)
    base = w.walking(80.0, "planner").home_cost_pct
    w.note_used(8.0)   # 12 / 8 = 1.5
    assert w.walking(80.0, "planner").home_cost_pct == pytest.approx(base * 1.5)
    assert w.walking(80.0, "planner").k == pytest.approx(1.5)


def test_no_path_home_is_unknown_with_source_none():
    w = watch()
    w.record(50.0, True)
    est = w.walking(None, "planner")
    assert (est.decision, est.path_source, est.home_cost_pct, est.returns_at_pct) == (
        "unknown", "none", None, None)
    before = w.before_leg(10.0, 0.0, None, "grid")
    assert (before.decision, before.path_source) == ("unknown", "none")


def test_before_leg_returns_when_the_leg_and_home_do_not_fit():
    w = watch()
    w.record(22.0, True)
    assert w.before_leg(40.0, 20.0, 80.0, "backend_grid").decision == "return_now"
    w2 = watch()
    w2.record(90.0, True)
    assert w2.before_leg(40.0, 20.0, 80.0, "backend_grid").decision == "continue"


def test_walking_returns_only_three_points_under():
    # home 80 m costs ~4.6 %, x1.3 = 6.0: return below 20 - 3 + 6 = 23.
    w = watch()
    w.record(23.5, True)
    assert w.walking(80.0, "planner").decision == "continue"
    w2 = watch()
    w2.record(22.5, True)
    assert w2.walking(80.0, "planner").decision == "return_now"


def test_a_profile_that_is_not_cautious_enough_is_replaced_by_the_defaults():
    rash = EnergyProfile(upright_pct_per_min=0.1, source="measured")
    assert watch(profile=rash).profile == DEFAULT_PROFILE
    careful = EnergyProfile(upright_pct_per_min=0.7, source="measured")
    assert watch(profile=careful).profile == careful
    assert watch(profile=None).profile == DEFAULT_PROFILE


def test_the_settings_reach_the_decision():
    w = watch(arrive_min_pct=40.0, margin=2.0)
    w.record(45.0, True)
    est = w.walking(80.0, "planner")
    assert est.returns_at_pct == pytest.approx(40.0 + 2.0 * est.home_cost_pct)
    assert est.decision == "return_now"
