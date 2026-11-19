"""replay.py's pure track maths: the fit of the legs to a take, lateness, and
the per-segment drift verdicts. Synthetic tracks only -- no bags here."""
from __future__ import annotations

import dataclasses
import math

import numpy as np
import pytest

from survey_pipeline.replay import (
    SEGMENT_S,
    THRESHOLDS,
    Rigid2D,
    Track,
    first_bad_s,
    fit_rigid_2d,
    fit_window,
    judge_segments,
    lateness_s,
    level_matrix,
    thin,
)

# A Jetson-clock stamp in late 2026, in ns.
T0 = 1_763_540_000 * 1_000_000_000

SEGMENT_KEYS = {
    "start_s", "end_s", "legs_m", "take_m", "ratio", "heading_diff_deg", "z_range_m",
    "max_step_m", "late_p50_s", "late_p95_s", "verdict", "late",
}


def straight(n, speed, hz=10, t0_ns=T0, yaw=0.0) -> Track:
    """n poses at hz, walking a straight line at speed (m/s) along yaw."""
    i = np.arange(n)
    stamp = t0_ns + np.round(i * 1e9 / hz).astype(np.int64)
    t = i / hz
    pos = np.stack([speed * t * math.cos(yaw), speed * t * math.sin(yaw), np.zeros(n)], axis=1)
    return Track(stamp, pos, np.full(n, yaw), stamp.copy())


def scaled(track: Track, k: float) -> Track:
    return Track(track.stamp_ns.copy(), track.pos * k, track.yaw.copy(), track.recv_ns.copy())


def runaway(track: Track, from_s: float, metres_per_s: float) -> Track:
    """The take leaves the legs from from_s on, at metres_per_s along x."""
    t = (track.stamp_ns - track.stamp_ns[0]) / 1e9
    pos = track.pos.copy()
    pos[:, 0] += np.clip(t - from_s, 0.0, None) * metres_per_s
    return Track(track.stamp_ns.copy(), pos, track.yaw.copy(), track.recv_ns.copy())


def turning(track: Track, deg_per_s: float) -> Track:
    """The take's heading turns at deg_per_s while its path does not."""
    t = (track.stamp_ns - track.stamp_ns[0]) / 1e9
    return Track(track.stamp_ns.copy(), track.pos.copy(), track.yaw + np.radians(deg_per_s * t),
                 track.recv_ns.copy())


# --- the brief's cases -------------------------------------------------------

def test_identical_paths_are_good():
    take = straight(600, 0.5)
    segs = judge_segments(take, take, None)
    assert {s["verdict"] for s in segs} == {"good"} and len(segs) == 3


def test_legs_reading_short_is_still_good():          # legs read ~0.88x (2026-11-11)
    take = straight(600, 0.5)
    legs = scaled(take, 0.88)
    assert {s["verdict"] for s in judge_segments(take, legs, None)} == {"good"}


def test_runaway_is_bad_from_its_segment():
    take = runaway(straight(1200, 0.5), from_s=65.0, metres_per_s=3.0)
    segs = judge_segments(take, straight(1200, 0.5), None)
    assert [s["verdict"] for s in segs][:3] == ["good", "good", "good"]
    assert first_bad_s(segs) == 60.0


def test_standing_and_no_data():
    still = straight(300, 0.0)
    assert {s["verdict"] for s in judge_segments(still, still, None)} == {"standing"}
    assert {s["verdict"] for s in judge_segments(straight(300, 0.5), None, None)} == {"no_data"}


def test_a_take_that_moves_while_the_legs_stand_is_bad_not_standing():   # ruling R5
    still = straight(600, 0.0)
    # FAST-LIO2 slides at 0.3 m/s in 3 cm steps while the robot stands: no step
    # rule fires, the ratio is not judged, and it must still not read "standing".
    slid = runaway(still, from_s=25.0, metres_per_s=0.3)
    assert [s["verdict"] for s in judge_segments(slid, still, None)] == ["standing", "bad", "bad"]
    climbed = Track(still.stamp_ns, still.pos.copy(), still.yaw, still.recv_ns)
    climbed.pos[200:, 2] = np.linspace(0.0, 1.2, 400)  # 0.6 m of z per segment
    assert [s["verdict"] for s in judge_segments(climbed, still, None)] == ["standing", "bad", "bad"]
    jumped = Track(still.stamp_ns, still.pos.copy(), still.yaw, still.recv_ns)
    jumped.pos[450, 1] += 1.2                          # one 1.2 m spike and straight back
    assert [s["verdict"] for s in judge_segments(jumped, still, None)] == ["standing", "standing", "bad"]
    # Small jitter while standing is still standing.
    rng = np.random.default_rng(0)
    jitter = Track(still.stamp_ns, still.pos + rng.normal(0, 0.01, still.pos.shape), still.yaw, still.recv_ns)
    assert {s["verdict"] for s in judge_segments(jitter, still, None)} == {"standing"}
    assert all(s["ratio"] is None for s in judge_segments(slid, still, None))


def test_heading_difference_flags_a_turn_legs_did_not_make():
    take = turning(straight(200, 0.5), deg_per_s=1.0)
    segs = judge_segments(take, straight(200, 0.5), None)
    assert segs[0]["verdict"] == "bad" and segs[0]["heading_diff_deg"] == pytest.approx(20.0, abs=0.5)


def test_fit_recovers_rotation_and_offset_without_scale():
    legs = straight(400, 0.5)
    take = Rigid2D(math.radians(30), 2.0, -1.0, 0.3, 0.0).apply(legs)
    fit = fit_rigid_2d(legs, take, legs.stamp_ns[0], fit_window(legs, legs.stamp_ns[0]))
    assert math.degrees(fit.yaw) == pytest.approx(30, abs=0.1) and fit.residual_m < 1e-6


def test_lateness_is_zero_for_a_steady_stream_and_catches_a_stall():
    stamp = T0 + np.arange(500) * 100_000_000
    recv = stamp + 5_000_000
    assert lateness_s(stamp, recv).max() < 1e-6
    recv[300:320] += 400_000_000
    assert lateness_s(stamp, recv)[310] == pytest.approx(0.4, abs=0.01)


def test_lateness_flags_a_late_segment():
    take = straight(600, 0.5)
    late = np.zeros(600)
    late[250:300] = 0.5
    segs = judge_segments(take, take, late)
    assert [s["late"] for s in segs] == [False, True, False] and segs[1]["late_p95_s"] == pytest.approx(0.5)


def test_short_survey():                               # Review Focus 5
    take = straight(120, 0.5)                          # 12 s
    segs = judge_segments(take, take, None)
    assert len(segs) == 1 and segs[0]["end_s"] == pytest.approx(11.9, abs=0.11)
    assert fit_window(take, take.stamp_ns[0]) == take.stamp_ns[-1]


# --- around the edges --------------------------------------------------------

def test_segments_carry_exactly_the_take_segment_fields():
    take = straight(600, 0.5)
    for legs, late in ((take, np.zeros(600)), (None, None), (straight(600, 0.0), None)):
        for s in judge_segments(take, legs, late):
            assert set(s) == SEGMENT_KEYS
            for k, v in s.items():
                if isinstance(v, float):
                    assert math.isfinite(v), k


def test_no_data_and_standing_leave_ratio_null():
    segs = judge_segments(straight(300, 0.5), None, None)
    assert all(s["ratio"] is None and s["heading_diff_deg"] is None and s["legs_m"] == 0.0 for s in segs)
    still = straight(300, 0.0)
    assert all(s["ratio"] is None for s in judge_segments(straight(300, 0.5), still, None))


def test_late_is_its_own_flag_and_does_not_change_the_verdict():
    take = straight(600, 0.5)
    segs = judge_segments(take, take, np.full(600, 1.0))
    assert all(s["late"] and s["verdict"] == "good" for s in segs)
    assert segs[0]["late_p50_s"] == pytest.approx(1.0)


def test_legs_that_stop_before_the_take_ends_are_no_data_there():
    take = straight(600, 0.5)
    legs = take.slice(take.stamp_ns[0], take.stamp_ns[0] + 30 * 10**9)
    assert [s["verdict"] for s in judge_segments(take, legs, None)] == ["good", "good", "no_data"]


def test_a_big_step_or_a_climb_is_bad():
    take = straight(600, 0.5)
    jumped = Track(take.stamp_ns, take.pos.copy(), take.yaw, take.recv_ns)
    jumped.pos[450:, 1] += 1.5                         # one 1.5 m step at 45 s
    assert [s["verdict"] for s in judge_segments(jumped, take, None)] == ["good", "good", "bad"]
    climbed = Track(take.stamp_ns, take.pos.copy(), take.yaw, take.recv_ns)
    climbed.pos[:, 2] = np.linspace(0, 1.8, 600)       # 0.6 m of z per segment
    assert {s["verdict"] for s in judge_segments(climbed, take, None)} == {"bad"}


def test_ratio_thresholds():
    take = straight(600, 0.5)
    verdict = lambda k: judge_segments(take, scaled(take, k), None)[0]["verdict"]
    assert verdict(1 / 1.2) == "good"
    assert verdict(1 / 1.5) == "watch"                 # take reads 1.5x the legs
    assert verdict(1 / 0.7) == "watch"
    assert verdict(1 / 2.5) == "bad"
    assert verdict(1 / 0.5) == "bad"


def test_heading_thresholds():
    legs = straight(200, 0.5)
    assert judge_segments(turning(legs, 0.2), legs, None)[0]["verdict"] == "good"     # ~4 deg
    assert judge_segments(turning(legs, 0.5), legs, None)[0]["verdict"] == "watch"    # ~10 deg


def test_heading_counts_full_turns_through_the_wrap():
    legs = straight(200, 0.5, yaw=math.radians(170))
    take = turning(legs, 1.0)
    take.yaw = (take.yaw + math.pi) % (2 * math.pi) - math.pi   # as a bag reports it
    assert take.yaw.min() < 0                                    # it did wrap
    segs = judge_segments(take, legs, None)
    assert segs[0]["heading_diff_deg"] == pytest.approx(19.9, abs=0.01)


def test_first_bad_s_is_none_without_a_bad_segment():
    take = straight(600, 0.5)
    assert first_bad_s(judge_segments(take, take, None)) is None
    assert first_bad_s([]) is None


def test_empty_take_has_no_segments():
    empty = Track(np.zeros(0, np.int64), np.zeros((0, 3)), np.zeros(0), np.zeros(0, np.int64))
    assert judge_segments(empty, None, None) == []


def test_thin_keeps_one_sample_per_bucket():
    legs = straight(2000, 0.5, hz=200)                  # 10 s at 200 Hz
    thinned = thin(legs, 10.0)
    assert len(thinned) == 100
    assert np.all(np.diff(thinned.stamp_ns) == 100_000_000)
    assert thinned.recv_ns[0] == legs.recv_ns[0]


def test_at_interpolates_position_and_unwrapped_yaw():
    track = Track(np.array([0, 10, 20], np.int64), np.array([[0, 0, 0], [1, 0, 0], [1, 2, 0]], float),
                  np.array([math.radians(170), math.radians(-170), math.radians(-150)]),
                  np.array([0, 10, 20], np.int64))
    pos, yaw = track.at(np.array([5, 15, 30]))
    assert pos.tolist() == [[0.5, 0, 0], [1, 1, 0], [1, 2, 0]]
    assert math.degrees(yaw[0]) == pytest.approx(180.0)
    assert math.degrees(yaw[2]) == pytest.approx(210.0)


def test_slice_is_inclusive_and_len_counts_samples():
    take = straight(100, 0.5)
    part = take.slice(take.stamp_ns[10], take.stamp_ns[20])
    assert len(part) == 11 and part.stamp_ns[0] == take.stamp_ns[10]


def test_level_matrix_takes_gravity_to_up():
    assert np.allclose(level_matrix(np.array([0.0, 0.0, 9.81])), np.eye(3))
    a = np.array([0.0, math.sin(math.radians(4)), math.cos(math.radians(4))]) * 9.81
    r = level_matrix(a)
    assert np.allclose(r @ (a / np.linalg.norm(a)), [0, 0, 1])
    assert np.allclose(r @ r.T, np.eye(3)) and np.linalg.det(r) == pytest.approx(1.0)
    flipped = level_matrix(np.array([0.0, 0.0, -9.81]))
    assert np.allclose(flipped @ [0, 0, -1], [0, 0, 1]) and np.linalg.det(flipped) == pytest.approx(1.0)


def test_fit_window_prefers_the_later_of_time_and_distance():
    slow = straight(1200, 0.05)                         # 3 m takes 60 s
    assert abs(fit_window(slow, slow.stamp_ns[0]) - slow.stamp_ns[600]) <= 100_000_000
    fast = straight(1200, 0.5)  # 3 m in 6 s; 30 s wins
    assert fit_window(fast, fast.stamp_ns[0]) == fast.stamp_ns[0] + 30 * 10**9


def test_fit_needs_two_pairs():
    legs = straight(100, 0.5)
    with pytest.raises(ValueError):
        fit_rigid_2d(legs, legs, legs.stamp_ns[0], legs.stamp_ns[0])


def test_fit_carries_z_and_apply_round_trips():
    legs = straight(400, 0.5, yaw=0.3)
    truth = Rigid2D(math.radians(-100), -4.0, 7.0, 0.3, 0.0)
    take = truth.apply(legs)
    fit = fit_rigid_2d(legs, take, legs.stamp_ns[0], legs.stamp_ns[-1])
    assert fit.tz == pytest.approx(0.3) and fit.tx == pytest.approx(-4.0) and fit.ty == pytest.approx(7.0)
    moved = fit.apply(legs)
    assert np.allclose(moved.pos, take.pos) and np.allclose(moved.yaw, take.yaw)


def test_thresholds_are_the_global_constraints():
    assert SEGMENT_S == 20.0
    assert THRESHOLDS.standing_m == 0.3 and THRESHOLDS.late_p95_s == 0.2
    with pytest.raises(dataclasses.FrozenInstanceError):
        THRESHOLDS.standing_m = 1.0


def test_lateness_works_for_a_replay_at_any_rate():
    stamp = T0 + np.arange(500) * 100_000_000          # bag time
    recv = T0 + 7 * 10**9 + np.arange(500) * 125_000_000   # played at 0.8x
    assert lateness_s(stamp, recv).max() < 1e-6


def test_an_unlevelled_take_skips_only_the_z_range_check():   # final review item 6
    # Unlevelled, a flat walk climbs in FAST-LIO2's tilted frame: z range alone
    # must not make it bad, but the step, ratio and heading checks still apply.
    take = straight(600, 0.5)
    climbed = Track(take.stamp_ns, take.pos.copy(), take.yaw, take.recv_ns)
    climbed.pos[:, 2] = np.linspace(0, 1.8, 600)       # 0.6 m of z per segment
    segs = judge_segments(climbed, take, None, check_z=False)
    assert {s["verdict"] for s in segs} == {"good"}
    assert segs[0]["z_range_m"] > THRESHOLDS.z_range_bad_m   # still reported
    still = straight(600, 0.0)
    risen = Track(still.stamp_ns, still.pos.copy(), still.yaw, still.recv_ns)
    risen.pos[:, 2] = np.linspace(0, 1.8, 600)
    assert {s["verdict"] for s in judge_segments(risen, still, None, check_z=False)} == {"standing"}
    jumped = Track(climbed.stamp_ns, climbed.pos.copy(), climbed.yaw, climbed.recv_ns)
    jumped.pos[450:, 1] += 1.5
    assert [s["verdict"] for s in judge_segments(jumped, take, None, check_z=False)] == [
        "good", "good", "bad"]
    assert judge_segments(scaled(climbed, 1.0), scaled(take, 1 / 2.5), None,
                          check_z=False)[0]["verdict"] == "bad"
