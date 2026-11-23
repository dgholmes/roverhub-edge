import math

import numpy as np
import pytest

from stabiliser import (
    MotionEstimator,
    StreamStabiliser,
    clamp_correction,
    jitter_stats,
    warp,
)
from conftest import H, W, shaken_frame

FPS = 15.0
BLANK = np.zeros((H, W, 3), np.uint8)


def _reference_lookahead(motion: np.ndarray, fps: float, cutoff_hz: float, lookahead: int) -> np.ndarray:
    """The prototype's batch smooth_lookahead, copied: the streaming version
    must give exactly these corrections (before clamping)."""
    path = np.cumsum(motion, axis=0)
    sigma = fps / (2.0 * math.pi * cutoff_hz)
    k = np.arange(-lookahead, lookahead + 1, dtype=float)
    w = np.exp(-0.5 * (k / sigma) ** 2)
    out = np.empty_like(path)
    n = len(path)
    for i in range(n):
        lo, hi = max(0, i - lookahead), min(n, i + lookahead + 1)
        ww = w[(lo - i) + lookahead:(hi - i) + lookahead]
        out[i] = (ww[:, None] * path[lo:hi]).sum(axis=0) / ww.sum()
    return out - path


def _reference_causal(motion: np.ndarray, fps: float, cutoff_hz: float) -> np.ndarray:
    path = np.cumsum(motion, axis=0)
    alpha = 1.0 - math.exp(-2.0 * math.pi * cutoff_hz / fps)
    out = np.empty_like(path)
    out[0] = path[0]
    for i in range(1, len(path)):
        out[i] = out[i - 1] + alpha * (path[i] - out[i - 1])
    return out - path


def _run(stab, frames):
    out = []
    for f in frames:
        out.extend(stab.push(f))
    out.extend(stab.flush())
    return out


# --- the estimator --------------------------------------------------------------


def test_estimator_recovers_a_known_shift_and_roll(base_image):
    est = MotionEstimator()
    assert est.step(shaken_frame(base_image, 0.0, 0.0, 0.0)) == (0.0, 0.0, 0.0)
    dx, dy, da = est.step(shaken_frame(base_image, 6.0, -4.0, math.radians(0.8)))
    assert dx == pytest.approx(6.0, abs=0.5)
    assert dy == pytest.approx(-4.0, abs=0.5)
    assert math.degrees(da) == pytest.approx(0.8, abs=0.1)
    assert est.failures == 0


def test_estimator_reports_no_motion_on_a_blank_frame_and_counts_it(base_image):
    est = MotionEstimator()
    est.step(BLANK)
    assert est.step(BLANK) == (0.0, 0.0, 0.0)
    assert est.failures == 1


def test_estimator_reset_forgets_the_previous_frame(base_image):
    est = MotionEstimator()
    est.step(shaken_frame(base_image, 0.0, 0.0, 0.0))
    est.reset()
    # A different size after a reset must not be compared with the old frame.
    assert est.step(np.zeros((240, 320, 3), np.uint8)) == (0.0, 0.0, 0.0)


# --- delay ----------------------------------------------------------------------


@pytest.mark.parametrize("lookahead", [1, 4, 8])
def test_lookahead_delays_output_by_exactly_lookahead_frames(scripted, lookahead):
    stab = StreamStabiliser(fps=FPS, lookahead=lookahead, estimator=scripted([]), warp_frames=False)
    emitted = []
    for i in range(30):
        got = stab.push(BLANK)
        emitted.extend(o.index for o in got)
        # After pushing frame i, exactly frames 0..i-lookahead are out.
        assert emitted == list(range(max(0, i - lookahead + 1)))
    assert stab.delay_frames == lookahead


def test_causal_mode_adds_no_delay(scripted):
    stab = StreamStabiliser(fps=FPS, lookahead=0, estimator=scripted([]), warp_frames=False)
    for i in range(10):
        assert [o.index for o in stab.push(BLANK)] == [i]
    assert stab.flush() == []
    assert stab.delay_frames == 0


@pytest.mark.parametrize("lookahead", [0, 4])
def test_flush_emits_every_frame_in_order(scripted, lookahead):
    stab = StreamStabiliser(fps=FPS, lookahead=lookahead, estimator=scripted([]), warp_frames=False)
    out = _run(stab, [BLANK] * 12)
    assert [o.index for o in out] == list(range(12))


def test_flush_of_fewer_frames_than_the_lookahead(scripted):
    stab = StreamStabiliser(fps=FPS, lookahead=4, estimator=scripted([]), warp_frames=False)
    assert stab.push(BLANK) == [] and stab.push(BLANK) == []
    assert [o.index for o in stab.flush()] == [0, 1]


# --- the smoothing matches the prototype ----------------------------------------


def _motions(n=60, seed=1):
    rng = np.random.default_rng(seed)
    t = np.arange(n) / FPS
    motion = np.stack([
        3.0 * np.sin(2 * np.pi * 2.5 * t) + rng.normal(0, 0.3, n),
        4.0 * np.sin(2 * np.pi * 1.4 * t),
        0.004 * np.sin(2 * np.pi * 3.0 * t),
    ], axis=1)
    motion[0] = 0.0
    return motion


@pytest.mark.parametrize("lookahead", [2, 4])
def test_streaming_lookahead_equals_the_prototypes_batch_smoother(scripted, lookahead):
    motion = _motions()
    stab = StreamStabiliser(fps=FPS, cutoff_hz=0.6, lookahead=lookahead, crop=0.4,
                            estimator=scripted(motion), warp_frames=False)
    got = np.array([o.correction for o in _run(stab, [BLANK] * len(motion))])
    np.testing.assert_allclose(got, _reference_lookahead(motion, FPS, 0.6, lookahead), atol=1e-9)


def test_streaming_causal_equals_the_prototypes_one_pole_filter(scripted):
    motion = _motions()
    stab = StreamStabiliser(fps=FPS, cutoff_hz=1.0, lookahead=0, crop=0.4,
                            estimator=scripted(motion), warp_frames=False)
    got = np.array([o.correction for o in _run(stab, [BLANK] * len(motion))])
    np.testing.assert_allclose(got, _reference_causal(motion, FPS, 1.0), atol=1e-9)


# --- clamping -------------------------------------------------------------------


def test_clamp_keeps_the_correction_inside_the_crop_margin():
    # 8 % of 640 x 360: the edge may move 25.6 px sideways and 14.4 px up/down.
    (dx, dy, da), hit = clamp_correction((40.0, -30.0, 0.01), 640, 360, 0.08)
    assert (dx, dy) == pytest.approx((25.6, -14.4))
    assert da == 0.01 and hit is True
    assert clamp_correction((3.0, -2.0, 0.0), 640, 360, 0.08) == ((3.0, -2.0, 0.0), False)


def test_stabiliser_clamps_and_counts(scripted):
    # One 100 px jolt: the smoothed path lags it by far more than the margin.
    motion = [(0, 0, 0)] * 5 + [(100.0, 0, 0)] + [(0, 0, 0)] * 5
    stab = StreamStabiliser(fps=FPS, lookahead=4, crop=0.08, estimator=scripted(motion), warp_frames=False)
    out = _run(stab, [BLANK] * len(motion))
    assert max(abs(o.correction[0]) for o in out) == pytest.approx(W * 0.08 / 2)
    assert stab.clamped == sum(o.clamped for o in out) > 0


# --- resets ---------------------------------------------------------------------


@pytest.mark.parametrize("lookahead", [0, 4])
def test_a_tracking_failure_streak_reanchors_the_path(scripted, lookahead):
    # Drift 5 px/frame, lose tracking for a second, then drift again. After the
    # streak the path starts again from where the camera is, so frames well past
    # the reset get the same corrections as a fresh start would.
    streak = int(FPS)
    motion = [(5.0, 0, 0)] * 20 + [None] * streak + [(0, 0, 0)] * 20
    stab = StreamStabiliser(fps=FPS, lookahead=lookahead, crop=0.4, estimator=scripted(motion),
                            warp_frames=False)
    out = _run(stab, [BLANK] * len(motion))
    assert stab.resets == 1
    assert len(out) == len(motion)
    # A still camera after the reset: no correction at all.
    tail = [o.correction for o in out[20 + streak + lookahead:-lookahead or None]]
    assert np.abs(np.array(tail)).max() < 1e-9


def test_a_short_failure_does_not_reset(scripted):
    motion = [(1.0, 0, 0)] * 5 + [None] * 3 + [(1.0, 0, 0)] * 5
    stab = StreamStabiliser(fps=FPS, lookahead=4, estimator=scripted(motion), warp_frames=False)
    _run(stab, [BLANK] * len(motion))
    assert stab.resets == 0


def test_a_resolution_change_flushes_then_starts_again(scripted):
    est = scripted([])
    stab = StreamStabiliser(fps=FPS, lookahead=4, estimator=est, warp_frames=False)
    small = np.zeros((240, 320, 3), np.uint8)
    out = []
    for _ in range(6):
        out.extend(stab.push(BLANK))
    assert [o.index for o in out] == [0, 1]
    got = stab.push(small)
    # Frames 2..5 (old size) come out at once, before the new size starts.
    assert [o.index for o in got] == [2, 3, 4, 5]
    assert all(o.frame.shape == BLANK.shape for o in got)
    assert est.resets == 1 and stab.resets == 1
    rest = stab.flush()
    assert [o.index for o in rest] == [6]
    assert rest[0].frame.shape == small.shape


# --- the real thing on synthetic shake -------------------------------------------


def _shake_left(frames_out):
    est = MotionEstimator()
    return jitter_stats(np.array([est.step(f) for f in frames_out]), FPS)


@pytest.mark.parametrize("lookahead, at_least", [(4, 0.60), (0, 0.50)])
def test_stabilised_output_has_much_less_shake(shaky_clip, lookahead, at_least):
    frames, _ = shaky_clip
    stab = StreamStabiliser(fps=FPS, cutoff_hz=0.6, lookahead=lookahead, crop=0.08)
    out = _run(stab, frames)
    assert len(out) == len(frames)
    raw = _shake_left(frames)
    left = _shake_left([o.frame for o in out])
    removed = 1.0 - left["shake_px_rms"] / raw["shake_px_rms"]
    assert removed >= at_least, (raw, left)
    assert left["shake_deg_rms"] < raw["shake_deg_rms"]
    assert stab.resets == 0


def test_warp_moves_the_picture_back_and_keeps_size(base_image):
    # A frame shifted by (+6, -4) and rolled +0.8 deg, warped by the opposite
    # correction, should line up with the unshaken frame (both zoomed by the crop).
    still = shaken_frame(base_image, 0.0, 0.0, 0.0)
    moved = shaken_frame(base_image, 6.0, -4.0, math.radians(0.8))
    fixed = warp(moved, -6.0, 4.0, -math.radians(0.8), 0.08)
    ref = warp(still, 0.0, 0.0, 0.0, 0.08)
    assert fixed.shape == moved.shape
    est = MotionEstimator()
    est.step(ref)
    dx, dy, da = est.step(fixed)
    assert abs(dx) < 0.5 and abs(dy) < 0.5 and abs(math.degrees(da)) < 0.1


def test_rejects_settings_that_cannot_work():
    with pytest.raises(ValueError):
        StreamStabiliser(fps=0)
    with pytest.raises(ValueError):
        StreamStabiliser(lookahead=-1)
    with pytest.raises(ValueError):
        StreamStabiliser(crop=0.6)
    with pytest.raises(ValueError):
        StreamStabiliser(cutoff_hz=0)
