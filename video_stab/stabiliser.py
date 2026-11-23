"""Live camera stabilisation, one frame at a time.

The robot has no gimbal, so its camera shakes with the gait. This is the
streaming form of the offline prototype in the root repo
(tools/video_stab/stabilise_clip.py, measured on a real walk 2026-11-18): the
same motion estimator, the same two smoothers and the same warp, but fed one
frame at a time and emitting each frame as soon as its smoothing window is
complete.

    stab = StreamStabiliser(fps=15, cutoff_hz=0.6, lookahead=4, crop=0.08)
    for frame in source:
        for out in stab.push(frame):     # 0 or 1 frames, `lookahead` behind
            sink(out.frame)
    for out in stab.flush():             # the last `lookahead` frames
        sink(out.frame)

Two smoothers, because a live feed cannot see the future:

  lookahead > 0   a Gaussian over frames i-N..i+N of the camera's path. Frame i
                  can only be shown once frame i+N has arrived, so this adds
                  exactly N frames of delay (4 at 15 fps = 267 ms, which removed
                  75 % of the shake on the real walk).
  lookahead = 0   a one-pole low-pass, run forwards only. No delay, but a
                  deliberate turn is followed late.

Runs on the Jetson's system python3 (3.10) with apt's OpenCV 4.5.4 and numpy:
nothing newer than those may be used here.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Deque, List, NamedTuple, Optional, Tuple

import cv2
import numpy as np

Motion = Tuple[float, float, float]


# --------------------------------------------------------------------------
# motion between two frames (as the prototype)
# --------------------------------------------------------------------------

class MotionEstimator:
    """Frame-to-frame motion (dx, dy in full-frame pixels, da in radians).

    Corners on the previous frame, tracked into this one with pyramidal
    Lucas-Kanade, then a similarity transform fitted with RANSAC so a person
    walking through the picture does not count as camera motion. A frame where
    tracking fails reports no motion rather than a wild guess.
    """

    def __init__(self, est_width: int = 480):
        self.est_width = est_width
        self.prev: Optional[np.ndarray] = None
        self.scale = 1.0
        self.failures = 0

    def reset(self) -> None:
        """Forget the previous frame: the next one starts a new path."""
        self.prev = None

    def _small_grey(self, frame: np.ndarray) -> np.ndarray:
        h, w = frame.shape[:2]
        self.scale = w / float(self.est_width)
        size = (self.est_width, int(round(h / self.scale)))
        grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        return cv2.resize(grey, size, interpolation=cv2.INTER_AREA)

    def step(self, frame: np.ndarray) -> Motion:
        cur = self._small_grey(frame)
        prev, self.prev = self.prev, cur
        if prev is None or prev.shape != cur.shape:
            return 0.0, 0.0, 0.0
        pts = cv2.goodFeaturesToTrack(prev, maxCorners=200, qualityLevel=0.01, minDistance=12, blockSize=3)
        if pts is None or len(pts) < 8:
            self.failures += 1
            return 0.0, 0.0, 0.0
        nxt, status, _ = cv2.calcOpticalFlowPyrLK(prev, cur, pts, None, winSize=(21, 21), maxLevel=3)
        good = status.reshape(-1) == 1
        if good.sum() < 8:
            self.failures += 1
            return 0.0, 0.0, 0.0
        m, _ = cv2.estimateAffinePartial2D(pts[good], nxt[good], method=cv2.RANSAC, ransacReprojThreshold=2.0)
        if m is None:
            self.failures += 1
            return 0.0, 0.0, 0.0
        # The shift of the picture's CENTRE, not of m's origin (the top-left
        # corner): about the corner, a 1 degree roll reads as ~13 px of shift at
        # 720p, and the correction would then fight the rotation with a slide.
        h, w = cur.shape
        cx, cy = w / 2.0, h / 2.0
        dx = (m[0, 0] * cx + m[0, 1] * cy + m[0, 2] - cx) * self.scale
        dy = (m[1, 0] * cx + m[1, 1] * cy + m[1, 2] - cy) * self.scale
        da = math.atan2(m[1, 0], m[0, 0])
        return float(dx), float(dy), float(da)


# --------------------------------------------------------------------------
# correcting a frame (as the prototype)
# --------------------------------------------------------------------------

def clamp_correction(correction: Motion, width: int, height: int, crop: float) -> Tuple[Motion, bool]:
    """A correction larger than the crop margin would show the frame's edge.
    Clamp it, and say so: frequent clamping means the margin is too small for
    this gait, not that the filter is wrong. Roll is not clamped, as in the
    prototype."""
    mx, my = width * crop / 2.0, height * crop / 2.0
    dx, dy, da = correction
    hit = abs(dx) > mx or abs(dy) > my
    return (min(max(dx, -mx), mx), min(max(dy, -my), my), da), hit


def warp(frame: np.ndarray, dx: float, dy: float, da: float, crop: float) -> np.ndarray:
    """Shift and rotate by the correction about the centre, then zoom in by the
    crop so the moved edge stays outside the picture."""
    h, w = frame.shape[:2]
    zoom = 1.0 / (1.0 - crop)
    # getRotationMatrix2D's positive angle is the opposite sense to the
    # atan2(m10, m00) the estimator measures (its m10 is -sin): negate, or the
    # correction doubles the roll instead of cancelling it.
    m = cv2.getRotationMatrix2D((w / 2.0, h / 2.0), -math.degrees(da), zoom)
    m[0, 2] += dx * zoom
    m[1, 2] += dy * zoom
    return cv2.warpAffine(frame, m, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


def jitter_stats(motion: np.ndarray, fps: float) -> dict:
    """RMS of the frame-to-frame motion after removing its slow part: the shake
    a viewer sees, independent of deliberate turns. (The prototype's measure.)"""
    k = max(3, int(fps // 2) | 1)
    kernel = np.ones(k) / k
    hf = np.stack([m - np.convolve(m, kernel, mode="same") for m in motion.T], axis=1)
    return {
        "shake_px_rms": float(np.sqrt((hf[:, 0] ** 2 + hf[:, 1] ** 2).mean())),
        "shake_deg_rms": float(np.degrees(np.sqrt((hf[:, 2] ** 2).mean()))),
    }


# --------------------------------------------------------------------------
# the streaming stabiliser
# --------------------------------------------------------------------------

class StabilisedFrame(NamedTuple):
    index: int              # position in the input, from 0
    frame: np.ndarray       # warped (or the input, with warp_frames=False)
    correction: Motion      # applied (dx px, dy px, da rad), after clamping
    clamped: bool


class StreamStabiliser:
    """Frames in, stabilised frames out, `lookahead` frames later.

    The camera's path is the running sum of the estimator's frame-to-frame
    motion. Only the window the smoother needs is kept (2*lookahead+1
    positions), so memory is constant however long the stream runs.

    The path is re-anchored -- the smoothed path snapped to where the camera is
    now, so the correction returns to zero -- after `reset_after_failures`
    consecutive tracking failures (default one second's worth). While tracking
    fails the estimator reports no motion, so the path no longer follows the
    camera; correcting against it would drift rather than steady.

    A change of frame size flushes the frames still waiting (at the old size)
    and starts a new path. flush() emits whatever is waiting, with the window
    truncated at the end exactly as the prototype's batch smoother does, and
    also starts a new path.
    """

    def __init__(self, fps: float = 15.0, cutoff_hz: float = 0.6, lookahead: int = 4, crop: float = 0.08,
                 est_width: int = 480, reset_after_failures: Optional[int] = None,
                 estimator=None, warp_frames: bool = True):
        if not (fps > 0 and math.isfinite(fps)):
            raise ValueError(f"fps must be positive, got {fps!r}")
        if not (cutoff_hz > 0 and math.isfinite(cutoff_hz)):
            raise ValueError(f"cutoff_hz must be positive, got {cutoff_hz!r}")
        if int(lookahead) != lookahead or lookahead < 0:
            raise ValueError(f"lookahead must be a whole number of frames >= 0, got {lookahead!r}")
        if not (0.0 <= crop < 0.5):
            raise ValueError(f"crop must be in [0, 0.5), got {crop!r}")
        self.fps = float(fps)
        self.cutoff_hz = float(cutoff_hz)
        self.lookahead = int(lookahead)
        self.crop = float(crop)
        self.warp_frames = warp_frames
        self.reset_after_failures = (int(reset_after_failures) if reset_after_failures
                                     else max(1, int(round(self.fps))))
        self._est = estimator if estimator is not None else MotionEstimator(est_width)
        # One-pole coefficient for the causal smoother.
        self._alpha = 1.0 - math.exp(-2.0 * math.pi * self.cutoff_hz / self.fps)
        # The Gaussian whose -3 dB point is cutoff_hz, over -lookahead..+lookahead.
        sigma = self.fps / (2.0 * math.pi * self.cutoff_hz)
        k = np.arange(-self.lookahead, self.lookahead + 1, dtype=float)
        self._weights = np.exp(-0.5 * (k / sigma) ** 2)

        self._next_index = 0
        self._size: Optional[Tuple[int, ...]] = None
        self._failure_streak = 0
        self._new_path()

        # Counters, for the stream's log.
        self.frames_in = 0
        self.frames_out = 0
        self.clamped = 0
        self.resets = 0

    @property
    def delay_frames(self) -> int:
        return self.lookahead

    # -- state ----------------------------------------------------------------

    def _new_path(self) -> None:
        self._pos = np.zeros(3)
        self._smooth: Optional[np.ndarray] = None            # causal state
        # (index, frame) still waiting for their future frames.
        self._pending: Deque[Tuple[int, np.ndarray]] = deque()
        # (index, path position) for the window the oldest pending frame needs.
        self._path: Deque[Tuple[int, np.ndarray]] = deque()

    def _reanchor(self) -> None:
        """Restart the path at zero where the camera is now, keeping the frames
        that are waiting: no burst of output, and the delay stays constant."""
        self._pos = np.zeros(3)
        self._path = deque((i, np.zeros(3)) for i, _ in self._path)
        if self._smooth is not None:
            self._smooth = np.zeros(3)
        self.resets += 1

    # -- frames ---------------------------------------------------------------

    def push(self, frame: np.ndarray) -> List[StabilisedFrame]:
        """Take the next frame; return the frames now ready (normally one, none
        while the lookahead fills, more after a size change)."""
        out: List[StabilisedFrame] = []
        size = tuple(frame.shape)
        if self._size is not None and size != self._size:
            out.extend(self.flush())
            self.resets += 1
        self._size = size

        failures_before = self._est.failures
        motion = self._est.step(frame)
        self._failure_streak = self._failure_streak + 1 if self._est.failures > failures_before else 0
        self._pos = self._pos + np.asarray(motion, dtype=float)
        index = self._next_index
        self._next_index += 1
        self.frames_in += 1

        if self._failure_streak >= self.reset_after_failures:
            self._failure_streak = 0
            self._path.append((index, self._pos.copy()))
            self._reanchor()
        else:
            self._path.append((index, self._pos.copy()))

        if self.lookahead == 0:
            if self._smooth is None:
                self._smooth = self._pos.copy()
            else:
                self._smooth = self._smooth + self._alpha * (self._pos - self._smooth)
            self._path.clear()
            out.append(self._emit(index, frame, self._smooth - self._pos))
            return out

        self._pending.append((index, frame))
        if len(self._pending) > self.lookahead:
            out.append(self._emit_oldest())
        return out

    def flush(self) -> List[StabilisedFrame]:
        """Emit every waiting frame, then start a new path (end of stream, or a
        size change)."""
        out = [self._emit_oldest() for _ in range(len(self._pending))]
        self._new_path()
        self._est.reset()
        self._failure_streak = 0
        self._size = None
        return out

    def _emit_oldest(self) -> StabilisedFrame:
        index, frame = self._pending.popleft()
        lo = index - self.lookahead
        total = np.zeros(3)
        weight = 0.0
        here = None
        for i, pos in self._path:
            if i < lo:
                continue
            if i > index + self.lookahead:
                break
            w = self._weights[i - index + self.lookahead]
            total += w * pos
            weight += w
            if i == index:
                here = pos
        assert here is not None  # the frame's own position is always kept
        # Drop what the next waiting frame will no longer need.
        while self._path and self._path[0][0] < index + 1 - self.lookahead:
            self._path.popleft()
        return self._emit(index, frame, total / weight - here)

    def _emit(self, index: int, frame: np.ndarray, correction: np.ndarray) -> StabilisedFrame:
        h, w = frame.shape[:2]
        (dx, dy, da), hit = clamp_correction(
            (float(correction[0]), float(correction[1]), float(correction[2])), w, h, self.crop)
        if hit:
            self.clamped += 1
        self.frames_out += 1
        shown = warp(frame, dx, dy, da, self.crop) if self.warp_frames else frame
        return StabilisedFrame(index, shown, (dx, dy, da), hit)
