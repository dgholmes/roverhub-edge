"""merge_seed.py: t_good, t0, the parent-track seed, gravity values and the
tail's default target floor. Synthetic tracks and a fake IMU bag; no robot."""
from __future__ import annotations

import math

import numpy as np
import pytest

from bagkit import T0_NS, imu_cdr, write_mcap
from survey_pipeline import legs_check as lc
from survey_pipeline import merge_seed as ms


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def straight_track(seconds=120, jump_at=None, jump_m=6.0):
    """t, x, y, z at 0.5 s: 0.2 m per sample along +x (0.4 m/s), z 0.3."""
    t = np.arange(0, seconds, 0.5)
    x = 0.2 * np.arange(len(t))
    if jump_at is not None:
        x = np.where(t > jump_at, x + jump_m, x)
    return np.column_stack([t, x, np.zeros_like(t), np.full_like(t, 0.3)])


def check_with(*starts, kind="slip"):
    return lc.Check(available=True, why="", stretches=[{"kind": kind, "start_s": s, "end_s": s + 5,
                                                        "seconds": 5.0} for s in starts])


def recording_with_legs(segments, hz=20.0):
    """segments: [(seconds, speed m/s)] along +x, from t = 0."""
    t, x, here, now = [], [], 0.0, 0.0
    for seconds, speed in segments:
        for _ in range(int(seconds * hz)):
            t.append(now)
            x.append(here)
            now += 1 / hz
            here += speed / hz
    t, x = list(t), list(x)
    legs = lc.Path2D(t, x, [0.0] * len(t), [0.0] * len(t))
    return lc.Recording(legs=legs, live=[], level=lc.IDENTITY, levelled=True, clock_offset_s=0.0,
                        epoch_ns=T0_NS)


def test_t_good_is_earliest_of_jump_and_legs_flag():
    track = straight_track(jump_at=90)          # the step 90.0 -> 90.5 jumps 6 m
    assert ms.t_good_s(track, check_with(70.0, 80.0)) == 70.0        # legs flag first
    assert ms.t_good_s(track, check_with(95.0)) == 90.0              # the jump first
    assert ms.t_good_s(track, None) == 90.0                          # no check: the jump alone
    assert ms.t_good_s(track, check_with(95.0, kind="drift")) == 90.0
    assert ms.t_good_s(straight_track(), check_with()) is None       # nothing lost


def test_t0_needs_two_still_seconds():
    # walks 0-10 s, stands 10-11.5 s (too short), walks to 20 s, stands from 20 s
    rec = recording_with_legs([(10, 0.4), (1.5, 0.0), (8.5, 0.4), (10, 0.0)])
    assert ms.choose_t0(rec, 5.0) == pytest.approx(20.0, abs=0.1)
    # still_s is the knob: 1 s accepts the short stand
    assert ms.choose_t0(rec, 5.0, still_s=1.0) == pytest.approx(10.0, abs=0.1)
    # a path clock offset: t_good 4 s on the path clock is 5 s on the recording's
    assert ms.choose_t0(rec, 4.0, path_t0_s=1.0) == pytest.approx(20.0, abs=0.1)
    # standing already at t_good: t0 is t_good itself
    assert ms.choose_t0(rec, 22.0) == pytest.approx(22.0, abs=0.1)


def test_t0_none_when_never_still():
    rec = recording_with_legs([(30, 0.4)])
    assert ms.choose_t0(rec, 0.0) is None
    # a stand that runs out of recording before 2 s is not still either
    assert ms.choose_t0(recording_with_legs([(10, 0.4), (1.5, 0.0)]), 0.0) is None
    no_legs = lc.Recording(legs=None, live=[], level=lc.IDENTITY, levelled=False,
                           clock_offset_s=0.0, epoch_ns=0)
    assert ms.choose_t0(no_legs, 0.0) is None


def test_seed_radius_grows_with_walked_distance_capped_5m():
    track = straight_track()
    for walked, want in ((0.0, 1.0), (2.5, 3.5), (4.0, 5.0), (40.0, 5.0)):
        seed, radius = ms.parent_track_seed(track, 60.0, None, walked, map_id="m", floor_index=0)
        assert radius == pytest.approx(want)
        assert seed.source == "parent_track"


def test_seed_goes_through_survey_rotation():
    track = straight_track()                    # raw: walking +x at z 0.3; at 60 s x = 24
    R = rz(90)
    seed, _ = ms.parent_track_seed(track, 60.0, R, 0.0, map_id="map-1", floor_index=2,
                                   stamp="2026-12-15T00:00:00+00:00")
    assert (seed.x_m, seed.y_m, seed.z_m) == pytest.approx((0.0, 24.0, 0.3), abs=1e-9)
    assert seed.yaw_deg == pytest.approx(90.0, abs=1e-6)          # walking +x raw is +y levelled
    assert (seed.map_id, seed.floor_index) == ("map-1", 2)
    unrotated, _ = ms.parent_track_seed(track, 60.0, None, 0.0, map_id="m", floor_index=0)
    assert (unrotated.x_m, unrotated.y_m, unrotated.yaw_deg) == pytest.approx((24.0, 0.0, 0.0), abs=1e-9)
    # the rotation as survey.json records it
    doc = {"levelling": {"rotated": True, "rotation": R.tolist(), "angle_deg": 1.0}}
    assert np.allclose(ms.survey_doc_rotation(doc), R)
    assert ms.survey_doc_rotation({"levelling": {"rotated": False}}) is None
    assert ms.survey_doc_rotation(None) is None


def test_window_gravity_from_fake_imu(tmp_path):
    # 0-5 s reads +g up along z; from 5 s on the mount is pitched: up is (0.5, 0, 0.866) g
    pitched = (4.905, 0.0, 8.495)
    messages = []
    for i in range(0, 200):                      # 20 Hz, 10 s
        t = i * 50_000_000
        acc = (0.0, 0.0, 9.81) if t < 5_000_000_000 else pitched
        messages.append(("/livox/imu", "sensor_msgs/msg/Imu", T0_NS + t + 1_000_000,
                         imu_cdr(T0_NS + t, acc)))
    bag = tmp_path / "bag.mcap"
    write_mcap(bag, messages)
    assert ms.window_gravity(bag, 6.0, epoch_ns=T0_NS) == pytest.approx(pitched, abs=1e-6)
    assert ms.window_gravity(bag, 1.0, epoch_ns=T0_NS) == pytest.approx((0, 0, 9.81), abs=1e-6)
    # no epoch: the first IMU reading is the clock's zero
    assert ms.window_gravity(bag, 6.0) == pytest.approx(pitched, abs=1e-6)
    # the parent's gravity is its first still seconds, raw
    assert ms.base_gravity(bag) == pytest.approx((0, 0, 9.81), abs=1e-6)
    with pytest.raises(ValueError):
        ms.window_gravity(bag, 60.0, epoch_ns=T0_NS)


def floor_doc(survey_id, band=None, dz=0.0):
    doc = {"survey": {"survey_id": survey_id}}
    if band is not None:
        doc["storey"] = {"z_band_m": band, "dz_m": dz}
    return doc


def test_tail_target_picks_storey_containing_t_good():
    site_map = {"map_id": "coex", "floors": [{"index": 0}, {"index": 1}, {"index": 2}]}
    docs = {0: floor_doc("first-49", [-0.2, 3.5]),
            1: floor_doc("first-49", [3.5, 7.0], dz=3.6),
            2: floor_doc("another", [-0.2, 3.5])}
    assert ms.tail_target_floor(site_map, "first-49", 1.0, docs) == 0
    assert ms.tail_target_floor(site_map, "first-49", 5.0, docs) == 1
    assert ms.tail_target_floor(site_map, "another", 1.0, docs) == 2
    assert ms.tail_target_floor(site_map, "first-49", 20.0, docs) is None     # no band holds it
    assert ms.tail_target_floor(site_map, "nobody", 1.0, docs) is None
    # the site map alone does not name surveys or bands
    assert ms.tail_target_floor(site_map, "first-49", 1.0) is None
    # a whole (unsplit) survey matches on the id; two such floors are ambiguous
    whole = {"floors": [{"index": 0}]}
    assert ms.tail_target_floor(whole, "s", 1.0, {0: floor_doc("s")}) == 0
    both = {"floors": [{"index": 0}, {"index": 1}]}
    assert ms.tail_target_floor(both, "s", 1.0, {0: floor_doc("s"), 1: floor_doc("s")}) is None
