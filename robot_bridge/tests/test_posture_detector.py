import pytest

from posture_detector import FALL_SUSTAIN_S, PostureDetector

UPRIGHT = (1.0, 0.0, 0.0, 0.0)        # up_z = +1
INVERTED = (0.0, 1.0, 0.0, 0.0)       # up_z = -1  (180 deg roll)
ON_SIDE = (0.70710678, 0.70710678, 0.0, 0.0)   # up_z = 0  (90 deg roll)

# up_z = +0.450 -- a 63.3 deg lean, genuinely inside the (0.3, 0.6) hysteresis
# band. ON_SIDE is NOT in the band: at 90 deg its up_z is 0.0, which is below
# the enter threshold and correctly reads as fallen.
TILTED = (0.8514693, 0.5244044, 0.0, 0.0)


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
    """A lean genuinely inside the two thresholds; posture must hold."""
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    feed(d, TILTED, clock, FALL_SUSTAIN_S * 3)
    assert d.posture == "upright"


def test_on_its_side_is_fallen():
    """A robot on its side needs recovery just as much as one on its back.
    Spec 4.2: fallen covers both."""
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    assert feed(d, ON_SIDE, clock, FALL_SUSTAIN_S + 0.5) is True
    assert d.posture == "fallen"


def test_update_reports_change_only_once():
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    assert d.update(UPRIGHT) is False


def test_a_stale_candidate_from_an_earlier_stray_sample_is_not_reused():
    """A second stray sample must not commit instantly off the first one's clock.

    Regression guard for the candidate-abandonment branch in `update()` (the
    `if target == self._posture` reset). Without it, a settled posture's own
    samples stop clearing the pending candidate, so a stray INVERTED frame
    leaves `_candidate = "fallen"` with a timestamp that keeps ageing while the
    robot walks around perfectly upright. The next stray frame -- one frame,
    seconds later -- then finds `now - _candidate_since` already past
    `sustain_s` and latches `fallen` on the spot.

    Deleting those two reset lines leaves every other test in this file green,
    which is why this one exists: the surviving tests all feed a *continuous*
    run of the new posture, so they never exercise a candidate that goes stale
    across an intervening stretch of the old one.
    """
    clock = FakeClock()
    d = PostureDetector(clock=clock)
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S + 0.5)
    assert d.posture == "upright"

    # First stray frame: starts a "fallen" candidate.
    d.update(INVERTED)
    clock.advance(0.2)

    # A clean stretch of upright, comfortably longer than the sustain window.
    # Each of these samples must abandon the pending "fallen" candidate.
    feed(d, UPRIGHT, clock, FALL_SUSTAIN_S * 2)
    assert d.posture == "upright"

    # Second stray frame, in isolation. It may start a fresh candidate; it must
    # not inherit the first one's timestamp and commit immediately.
    assert d.update(INVERTED) is False
    assert d.posture == "upright"
