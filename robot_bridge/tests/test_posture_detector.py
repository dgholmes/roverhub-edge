import pytest

from posture_detector import FALL_SUSTAIN_S, PostureDetector

UPRIGHT = (1.0, 0.0, 0.0, 0.0)        # up_z = +1
INVERTED = (0.0, 1.0, 0.0, 0.0)       # up_z = -1  (180 deg roll)
ON_SIDE = (0.70710678, 0.70710678, 0.0, 0.0)   # up_z = 0  (90 deg roll)


class FakeClock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t
    def advance(self, dt): self.t += dt


def feed(detector, quat, clock, seconds, step=0.2):
    """Feed one quaternion for `seconds` of simulated time."""
    changed = False
    elapsed = 0.0
    while elapsed < seconds:
        changed = detector.update(quat) or changed
        clock.advance(step)
        elapsed += step
    return changed


def test_posture_is_unknown_before_any_sample():
    assert PostureDetector(clock=FakeClock()).posture == "unknown"


def test_sustained_upright_becomes_upright():
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    assert feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5) is True
    assert d.posture == "upright"


def test_sustained_inverted_becomes_fallen():
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    assert feed(d, INVERTED, clock, FALL_SUSTAIN_S + 0.5) is True
    assert d.posture == "fallen"


def test_a_single_inverted_sample_does_not_latch():
    """A jump or a stumble must not read as a fall."""
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    d.update(INVERTED)
    clock.advance(0.2)
    d.update(UPRIGHT)
    assert d.posture == "upright"


def test_brief_inversion_shorter_than_sustain_does_not_latch():
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    feed(d, INVERTED, clock, FALL_SUSTAIN_S - 0.4)
    assert d.posture == "upright"


def test_hysteresis_band_does_not_flap():
    """On its side sits between the two thresholds; posture must hold."""
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    feed(d, ON_SIDE, clock, FALL_SUSTAIN_S * 3)
    assert d.posture == "upright"


def test_update_reports_change_only_once():
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    assert d.update(UPRIGHT) is False
