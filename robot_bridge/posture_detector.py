from __future__ import annotations

import time
from typing import Callable, Optional, Tuple

from shared.schemas.bridge_status import Posture

# up_z is the world-frame Z component of the robot's own up-axis: +1 upright,
# 0 on its side, -1 fully inverted.
#
# Derived from the quaternion rather than from rpy because "upside down" sits
# exactly where Euler angles wrap: a roll threshold has to special-case the
# discontinuity at +/-180 deg, and gets it subtly wrong near the boundary. The
# quaternion form has no discontinuity anywhere.
# FALL_UP_Z_ENTER is negative, not the positive 0.3 a quick read of "below
# this, going down" might suggest: up_z=0 is merely on its side (90 deg
# tilt), which is a plausible resting/transient posture (mid-roll, leaning on
# something) and must still hold rather than latch as fallen. "Going down" is
# only confirmed once tilt passes just beyond horizontal, well on the way to
# fully inverted.
FALL_UP_Z_ENTER = -0.3  # below this, the robot is considered to be going down
FALL_UP_Z_EXIT = 0.6    # above this, it is considered upright again

# Hysteresis: between ENTER and EXIT the current posture is held. A robot
# resting against something at ~60 degrees, or lying on its side, would
# otherwise oscillate or latch as fallen prematurely.

# How long a posture must hold before it is committed. A duration rather than a
# frame count because the detector is fed from the raw DDS callback, whose rate
# is neither fixed nor documented -- a frame count would mean something
# different on every host.
FALL_SUSTAIN_S = 1.0


def _up_z(quaternion: Tuple[float, float, float, float]) -> float:
    """World-frame Z component of the body Z-axis, for quaternion (w, x, y, z)."""
    _w, x, y, _z = quaternion
    return 1.0 - 2.0 * (x * x + y * y)


class PostureDetector:
    """Classifies IMU quaternions into upright / fallen / unknown.

    Pure and synchronous: it holds no I/O and can be driven from whatever
    thread the DDS middleware invokes its callback on, exactly like
    LowLevelReader. Starts at "unknown" and stays there until a posture has
    held for `sustain_s` -- a host with no IMU never leaves it, which is
    deliberate. "unknown" must never be treated as a synonym for upright.
    """

    def __init__(
        self,
        clock: Callable[[], float] = time.monotonic,
        sustain_s: float = FALL_SUSTAIN_S,
    ) -> None:
        self._clock = clock
        self._sustain_s = sustain_s
        self._posture: Posture = "unknown"
        self._candidate: Optional[Posture] = None
        self._candidate_since: Optional[float] = None

    @property
    def posture(self) -> Posture:
        return self._posture

    def update(self, quaternion: Tuple[float, float, float, float]) -> bool:
        """Feed one IMU sample. Returns True only on the sample that changes
        posture, so callers can publish on transition rather than every frame."""
        up_z = _up_z(quaternion)

        if up_z < FALL_UP_Z_ENTER:
            target: Posture = "fallen"
        elif up_z > FALL_UP_Z_EXIT:
            target = "upright"
        else:
            # Inside the hysteresis band: hold, and abandon any pending change.
            self._candidate = None
            self._candidate_since = None
            return False

        if target == self._posture:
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

        self._posture = target
        self._candidate = None
        self._candidate_since = None
        return True
