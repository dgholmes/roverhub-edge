from __future__ import annotations

import time
from typing import Callable, Optional, Sequence

# Plain strings rather than shared.schemas' LegConfig: a device whose shared/
# lags the bridge must degrade to "unknown", not fail at import (version.py,
# 0.0.12).

# rt/lower/state carries 16 motors, 4 per leg (abad, hip, knee, placeholder);
# legs 2 and 3 are the rear pair. change_mode() flips only the rear knees: the
# front legs read the same in both configurations.
REAR_KNEE_INDICES = (10, 14)

# Measured on rover-pi 2026-11-06 (docs/research-notes/_inbox/
# 2026-11-06-leg-config-rear-knee-flips-rover-pi.csv), rear knee in rad:
#   normal: standing ~ -2.40, lying -3.66
#   X:      standing ~ +0.05, lying +1.35
# A switch lies down, flips through the gap between the two ranges and stands
# again, taking ~6 s. Thresholds sit well inside the gap so walking's knee
# swing stays on its own side.
NORMAL_BELOW = -1.8
X_ABOVE = -0.6

# Motor mode 2 is "offline"; its q is not an angle.
_OFFLINE_MODE = 2

# How long a reading must hold before it is committed, as in posture_detector:
# a duration because the DDS callback rate is neither fixed nor documented.
LEG_SUSTAIN_S = 1.0


def _classify(motors: Sequence, robot_type: Optional[str]) -> str:
    # Only quad (point-foot) angles have been measured. A wheel robot's legs
    # carry wheels and different geometry; quad thresholds there would be a
    # guess reported as a fact.
    if robot_type != "quad" or len(motors) <= max(REAR_KNEE_INDICES):
        return "unknown"
    readings = []
    for i in REAR_KNEE_INDICES:
        motor = motors[i]
        if getattr(motor, "mode", None) == _OFFLINE_MODE:
            return "unknown"
        q = motor.q
        readings.append("normal" if q < NORMAL_BELOW else "x" if q > X_ABOVE else "unknown")
    return readings[0] if readings[0] == readings[1] else "unknown"


class LegConfigDetector:
    """Classifies rear knee angles into normal / x / unknown.

    Exists because the SDK's change_mode() is a blind toggle with no read-back.
    Pure and synchronous like PostureDetector, so it can run on the DDS
    callback thread. Starts at "unknown" and moves only when a classification
    -- including "unknown" itself, e.g. mid-switch -- has held for
    `sustain_s`. "unknown" must never be treated as normal: nothing may toggle
    the configuration on it, because a toggle on an unknown state is a coin
    flip.
    """

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        sustain_s: float = LEG_SUSTAIN_S,
    ) -> None:
        self._clock = clock
        self._sustain_s = sustain_s
        self._leg_config = "unknown"
        self._candidate: Optional[str] = None
        self._candidate_since: Optional[float] = None
        # Set once the bridge knows what it is connected to; None classifies
        # nothing.
        self.robot_type: Optional[str] = None

    @property
    def leg_config(self) -> str:
        return self._leg_config

    def update(self, motors: Sequence) -> bool:
        """Feed one rt/lower/state motor list. Returns True only on the sample
        that changes the reading, so callers publish on transition."""
        target = _classify(motors, self.robot_type)

        if target == self._leg_config:
            self._candidate = None
            self._candidate_since = None
            return False

        now = self._clock()
        if self._candidate != target:
            self._candidate = target
            self._candidate_since = now
            return False

        assert self._candidate_since is not None
        if now - self._candidate_since < self._sustain_s:
            return False

        self._leg_config = target
        self._candidate = None
        self._candidate_since = None
        return True
