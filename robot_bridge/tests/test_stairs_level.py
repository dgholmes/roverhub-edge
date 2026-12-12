"""stairs_level: the level baseline and the level watch both stairs walks share (spec 2026-12-12 s3)."""
import math

import pytest

from stairs_level import LevelWatch, NoLevelBaseline, Odometry, fresh_odometry, is_level, level_baseline

DEG = math.pi / 180.0


def odom(pitch_deg=0.0, x=0.0, y=0.0, age_s=0.05):
    return Odometry(x=x, y=y, z=0.0, pitch=pitch_deg * DEG, yaw=0.0, age_s=age_s)


def test_baseline_is_the_median_of_a_still_level_entry():
    baseline, spread = level_baseline([-2.4, -2.5, -2.6, -2.5, -2.5])
    assert baseline == pytest.approx(-2.5) and spread == pytest.approx(0.2)


@pytest.mark.parametrize("samples, why", [
    ([0.0] * 4, "4 fresh pitch readings"),
    ([9.0] * 6, "not level ground"),
    ([0.0, 5.0, 0.0, 0.0, 0.0], "not standing still"),
])
def test_no_baseline_refuses_with_the_reason(samples, why):
    with pytest.raises(NoLevelBaseline, match=why):
        level_baseline(samples)
    assert issubclass(NoLevelBaseline, RuntimeError)


def test_level_is_relative_to_the_baseline():
    assert is_level(odom(-6.0), -2.5)          # 3.5 deg off the baseline
    assert not is_level(odom(-6.0), 0.0)       # 6 deg off absolute 0
    assert not is_level(odom(2.0), -2.5)


def test_fresh_odometry_drops_stale_broken_and_non_finite_readings():
    assert fresh_odometry(lambda: odom(age_s=2.0)) is None
    assert fresh_odometry(lambda: None) is None
    assert fresh_odometry(lambda: odom(pitch_deg=float("nan"))) is None

    def broken():
        raise RuntimeError("poll failed")
    assert fresh_odometry(broken) is None
    assert fresh_odometry(lambda: odom()) is not None


def test_the_watch_needs_level_held_continuously_while_moving():
    watch = LevelWatch(0.0)
    # Standing still, level for 2 s: never passes.
    assert not any(watch.update(odom(0.0), t / 10) for t in range(20))
    watch.reset()
    # Moving 0.2 m/s and level: passes once 0.5 s is held.
    results = [watch.update(odom(0.0, x=0.02 * t), t / 10) for t in range(8)]
    assert results[:5] == [False] * 5 and results[5] is True


def test_a_reading_out_of_level_or_missing_restarts_the_hold():
    watch = LevelWatch(0.0)
    for t in range(4):
        watch.update(odom(0.0, x=0.02 * t), t / 10)
    assert not watch.update(odom(10.0, x=0.1), 0.4) and not watch.level
    for t in range(5, 9):
        assert not watch.update(odom(0.0, x=0.02 * t), t / 10)   # only 0.3 s since it came back
    assert not watch.update(None, 0.9)
    assert watch.since is None


def test_two_sided_level_needs_time_on_the_flight_and_a_deep_excursion_first():
    # Level and moving from the start (a robot that never got onto the
    # flight): never "level, done".
    watch = LevelWatch(0.0, min_flight_s=2.0, excursion_deg=10.0)
    assert not any(watch.update(odom(0.0, x=0.02 * t), t / 10) for t in range(40))
    # Pitched 15 deg for 1.5 s, then level: passes only once 2 s on the
    # flight AND 0.5 s level have both gone by.
    watch = LevelWatch(0.0, min_flight_s=2.0, excursion_deg=10.0)
    out = []
    for t in range(40):
        pitch = 15.0 if t < 15 else 0.0
        out.append(watch.update(odom(pitch, x=0.02 * t), t / 10))
    assert watch.deep_seen and out.index(True) == 20
    # Early level (pitched 0.5 s only): the 2 s on the flight still gate it.
    watch = LevelWatch(0.0, min_flight_s=2.0, excursion_deg=10.0)
    out = [watch.update(odom(15.0 if t < 5 else 0.0, x=0.02 * t), t / 10) for t in range(30)]
    assert out.index(True) == 20


def test_the_height_cue_must_agree_when_there_is_one():
    watch = LevelWatch(0.0)
    assert not any(watch.update(odom(0.0, x=0.02 * t), t / 10, height_off_m=0.15) for t in range(10))
    assert [watch.update(odom(0.0, x=0.02 * t), t / 10, height_off_m=0.05) for t in range(10, 16)][-1] is True
