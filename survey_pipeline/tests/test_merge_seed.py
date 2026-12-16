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


def test_t_good_is_the_last_good_time_before_t0():
    """E3: an early harmless flag (minute 5) and the real loss at 49:40: the
    tail's t_good is the loss nearest before t0, not the earliest flag."""
    track = straight_track(seconds=3100)
    loss = 49 * 60 + 40.0
    early_and_real = check_with(300.0, loss)
    assert ms.t_good_s(track, early_and_real) == 300.0                   # without t0: the earliest
    assert ms.t_good_s(track, early_and_real, before_s=loss + 10.0) == loss
    # the jump nearest before t0, past an early flag
    jumped = straight_track(seconds=3100, jump_at=loss)
    assert ms.t_good_s(jumped, check_with(300.0), before_s=loss + 10.0) == loss
    # one loss seen several ways (a slip, a drift right after it, a jump inside
    # them) is one flagged run: its start, not the latest flag inside it
    one_loss = lc.Check(available=True, why="", stretches=[
        {"kind": "slip", "start_s": 300.0, "end_s": 305.0, "seconds": 5.0},
        {"kind": "slip", "start_s": loss, "end_s": loss + 10.0, "seconds": 10.0},
        {"kind": "drift", "start_s": loss + 12.0, "end_s": loss + 30.0, "seconds": 18.0}])
    jumped_inside = straight_track(seconds=3100, jump_at=loss + 15.0)
    assert ms.t_good_s(jumped_inside, one_loss, before_s=loss + 50.0) == loss
    # nothing before t0: None (the caller seeds from t0 itself)
    assert ms.t_good_s(track, check_with(2000.0), before_s=1000.0) is None
    # the seed from it is at ~49:40 with a small search: the robot stood after the loss
    rec = recording_with_legs([(loss, 0.0), (30.0, 0.0)])
    t_good = ms.t_good_s(track, early_and_real, before_s=loss + 10.0)
    walked = ms.walked_m(rec, t_good, loss + 10.0)
    seed, radius = ms.parent_track_seed(track, t_good, None, walked, map_id="m", floor_index=0)
    assert seed.x_m == pytest.approx(0.4 * loss, abs=0.3)
    assert radius < 1.5


def test_t0_needs_two_still_seconds():
    # walks 0-10 s, stands 10-11.5 s (too short), walks to 20 s, stands from 20 s
    rec = recording_with_legs([(10, 0.4), (1.5, 0.0), (8.5, 0.4), (10, 0.0)])
    assert ms.choose_t0(rec, 5.0) == pytest.approx(20.0, abs=0.1)
    # still_s is the knob: 1 s accepts the short stand
    assert ms.choose_t0(rec, 5.0, still_s=1.0) == pytest.approx(10.0, abs=0.1)
    # a path clock offset that changes the answer: the long stand is 10-13 s
    long_stand = recording_with_legs([(10, 0.4), (3, 0.0), (7, 0.4), (10, 0.0)])
    assert ms.choose_t0(long_stand, 9.5) == pytest.approx(10.0, abs=0.1)
    assert ms.choose_t0(long_stand, 9.5, path_t0_s=1.5) == pytest.approx(11.0, abs=0.1)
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
    # the parent's first STILL seconds: walking reads (1, 0, 9.81) until 4.5 s; the legs stand from 5 s
    walking = []
    for i in range(0, 200):
        t = i * 50_000_000
        acc = (1.0, 0.0, 9.81) if t < 4_500_000_000 else pitched   # legs' still starts within 5 cm of 5 s
        walking.append(("/livox/imu", "sensor_msgs/msg/Imu", T0_NS + t + 1_000_000, imu_cdr(T0_NS + t, acc)))
    bag2 = tmp_path / "walking.mcap"
    write_mcap(bag2, walking)
    rec = recording_with_legs([(5, 0.4), (5, 0.0)])
    assert ms.base_gravity(bag2, rec) == pytest.approx(pitched, abs=1e-6)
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


def storey_doc(dz, band=(3.5, 7.0), **extra):
    return {"survey": {"survey_id": "p"}, "storey": {"z_band_m": list(band), "dz_m": dz}, **extra}


def test_seed_z_is_moved_down_by_the_storeys_dz():
    track = straight_track()
    doc = storey_doc(3.6)
    seed, _ = ms.parent_track_seed(track, 60.0, None, 0.0, map_id="m", floor_index=1, survey_doc=doc)
    assert seed.z_m == pytest.approx(0.3 - 3.6)                  # floor 1's frame is levelled less dz
    assert seed.x_m == pytest.approx(24.0)
    # the survey's own rotation comes from the document when none is given
    rot = {"levelling": {"rotated": True, "rotation": rz(90).tolist(), "angle_deg": 1.0}}
    seed, _ = ms.parent_track_seed(track, 60.0, None, 0.0, map_id="m", floor_index=0,
                                   survey_doc={**doc, **rot})
    assert (seed.x_m, seed.y_m) == pytest.approx((0.0, 24.0))


def test_seed_z_follows_a_flattened_floor():
    heights = [[0.5, 0.5], [0.5, 0.5]]
    flat = {"flatten": {"applied": True, "transform": {
        "rotation": np.eye(3).tolist(),
        "field": {"origin": [-100.0, -100.0], "cell_m": 400.0, "floor_z_m": 0.0, "heights": heights}}}}
    seed, _ = ms.parent_track_seed(straight_track(), 60.0, None, 0.0, map_id="m", floor_index=0,
                                   survey_doc=flat)
    assert seed.z_m == pytest.approx(0.3 - 0.5)           # moved down by the drift field, as the cloud was


def pose(t, yaw_deg, x=0.0):
    a = math.radians(yaw_deg) / 2
    return (T0_NS + int(t * 1e9), (x, 0.0, 0.3), (0.0, 0.0, math.sin(a), math.cos(a)))


def test_seed_yaw_is_pose_heading_plus_the_turn_before_t0():
    track = straight_track()
    # FAST-LIO2 faced 30 deg at t_good = 60 s, whatever way the robot was walking (+x raw)
    live = [pose(t, 30.0, x=0.2 * t) for t in range(0, 120)]
    # the legs: stand, then turn 90 deg in place between 60 and 62 s, then stand
    t = [i / 20 for i in range(0, 2400)]
    yaw = [0.0 if s < 60 else min((s - 60) / 2, 1.0) * math.pi / 2 for s in t]
    legs = lc.Path2D(t, [0.0] * len(t), [0.0] * len(t), yaw)
    rec = lc.Recording(legs=legs, live=live, level=lc.IDENTITY, levelled=True, clock_offset_s=0.0,
                       epoch_ns=T0_NS)
    seed, _ = ms.parent_track_seed(track, 60.0, None, 0.0, map_id="m", floor_index=0,
                                   recording=rec, t0_s=70.0)
    assert seed.yaw_deg == pytest.approx(120.0, abs=0.5)
    # no turn before t0: the heading alone
    seed, _ = ms.parent_track_seed(track, 60.0, None, 0.0, map_id="m", floor_index=0,
                                   recording=rec, t0_s=59.0)
    assert seed.yaw_deg == pytest.approx(30.0, abs=0.5)
    # the heading goes through the levelling rotation too
    seed, _ = ms.parent_track_seed(track, 60.0, rz(90), 0.0, map_id="m", floor_index=0,
                                   recording=rec, t0_s=59.0)
    assert seed.yaw_deg == pytest.approx(120.0, abs=0.5)


def test_tail_target_compares_levelled_z_less_the_track_height():
    site_map = {"floors": [{"index": 0}, {"index": 1}]}
    docs = {0: {**floor_doc("p", [-0.2, 3.5]), "storeys": {"track_height_m": 0.6}},
            1: {**floor_doc("p", [3.5, 7.0], dz=3.6), "storeys": {"track_height_m": 0.6}}}
    # the track rode 0.6 m over its floor: z 3.8 is a body at 3.2, storey 0
    assert ms.tail_target_floor(site_map, "p", 3.8, docs) == 0
    assert ms.tail_target_floor(site_map, "p", 4.2, docs) == 1
