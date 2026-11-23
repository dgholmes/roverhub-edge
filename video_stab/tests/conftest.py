"""Synthetic shaken frames, and a scripted estimator for the smoothing logic.

The shaken frames are a textured image moved by a KNOWN shift and roll per
frame, the way the prototype's synthetic test checked itself
(roverhub_v0/tools/video_stab): the estimator should read the motion back, and
the stabiliser should take most of it out.
"""
import math

import cv2
import numpy as np
import pytest

W, H = 640, 360


def _texture(width: int, height: int, seed: int = 0) -> np.ndarray:
    """Blurred noise plus some hard-edged shapes: plenty of corners to track."""
    rng = np.random.default_rng(seed)
    small = rng.integers(0, 255, size=(height // 8, width // 8, 3), dtype=np.uint8)
    img = cv2.resize(small, (width, height), interpolation=cv2.INTER_CUBIC)
    for _ in range(60):
        x, y = int(rng.integers(0, width - 40)), int(rng.integers(0, height - 40))
        colour = tuple(int(c) for c in rng.integers(0, 255, size=3))
        cv2.rectangle(img, (x, y), (x + int(rng.integers(8, 40)), y + int(rng.integers(8, 40))), colour, -1)
    return cv2.GaussianBlur(img, (3, 3), 0)


def shaken_frame(base: np.ndarray, dx: float, dy: float, roll: float,
                 width: int = W, height: int = H) -> np.ndarray:
    """`base` seen by a camera whose picture has moved by (dx, dy) px and rolled
    by `roll` radians about the centre -- in the sense MotionEstimator reports
    (atan2(m10, m00) of the content's transform)."""
    bh, bw = base.shape[:2]
    c, s = math.cos(roll), math.sin(roll)
    bcx, bcy = bw / 2.0, bh / 2.0
    # p_frame = R (p_base - base_centre) + frame_centre + (dx, dy)
    m = np.array([
        [c, -s, -c * bcx + s * bcy + width / 2.0 + dx],
        [s, c, -s * bcx - c * bcy + height / 2.0 + dy],
    ])
    return cv2.warpAffine(base, m, (width, height), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


@pytest.fixture(scope="session")
def base_image() -> np.ndarray:
    return _texture(W + 160, H + 120)


@pytest.fixture(scope="session")
def shaky_clip(base_image):
    """6 s at 15 fps of a gait-like shake: a 1.4 Hz bounce, a 2.5 Hz sway and a
    3 Hz roll -- the robot's measured bounce is 1.38 Hz. Returns (frames, path)
    where path[i] = (dx, dy, roll) of frame i."""
    fps = 15.0
    path = []
    frames = []
    for i in range(90):
        t = i / fps
        dx = 5.0 * math.sin(2 * math.pi * 2.5 * t)
        dy = 7.0 * math.sin(2 * math.pi * 1.4 * t + 0.5)
        roll = math.radians(0.5) * math.sin(2 * math.pi * 3.0 * t)
        path.append((dx, dy, roll))
        frames.append(shaken_frame(base_image, dx, dy, roll))
    return frames, np.array(path)


class ScriptedEstimator:
    """Stands in for MotionEstimator: returns scripted motions. None in the
    script is a tracking failure (counted, reported as no motion)."""

    def __init__(self, motions):
        self._motions = list(motions)
        self.failures = 0
        self.resets = 0

    def step(self, frame):
        m = self._motions.pop(0) if self._motions else (0.0, 0.0, 0.0)
        if m is None:
            self.failures += 1
            return 0.0, 0.0, 0.0
        return tuple(float(v) for v in m)

    def reset(self):
        self.resets += 1


@pytest.fixture
def scripted():
    return ScriptedEstimator
