"""Camera frame sources: RTSP (go2rtc restream), MJPEG (bridge relay), file.

Contract (plan Task 3): read(timeout_s) returns the newest Frame not yet
returned, or None on timeout -- never raises because a stream dropped. The
live sources reconnect on their own with 1 -> 10 s backoff, and keep a 1-slot
buffer so a slow consumer always gets the newest frame, never a backlog.
Raw frames exist only in memory here; nothing in this module writes to disk.
"""
from __future__ import annotations

import logging
import math
import platform
import threading
import time
import urllib.request
from dataclasses import dataclass
from typing import List, Optional, Protocol, Tuple

import numpy as np

log = logging.getLogger(__name__)

SOI, EOI = b"\xff\xd8", b"\xff\xd9"
_BACKOFF_MIN_S, _BACKOFF_MAX_S = 1.0, 10.0
_FFMPEG_TIMEOUT_MS = 3000
# An MJPEG remainder that grows past this without an EOI is corrupt; drop it.
_MJPEG_MAX_PENDING = 8 * 1024 * 1024


@dataclass(frozen=True)
class Frame:
    image: np.ndarray   # BGR, HxWx3 uint8
    camera: str
    ts: float           # time.time() at decode


class FrameSource(Protocol):
    def read(self, timeout_s: float) -> Optional[Frame]: ...
    def close(self) -> None: ...


def build_gst_pipeline(url: str, hw_decode: bool, max_fps: Optional[float] = None) -> str:
    """The RTSP pipeline. `max_fps` drops decoded frames above that rate
    BEFORE colour conversion and the copy into Python: the camera sends 15 fps
    and the pipeline uses target_fps (10), so a third of the frames used to be
    converted, copied and thrown away. On the Jetson the drop sits on the
    decoder's NVMM buffers, ahead of nvvidconv (measured 2026-11-19: 1.25 s ->
    0.93 s of CPU per 12 s of stream). H.264 itself is still decoded in full:
    every P-frame depends on the one before."""
    decode = "nvv4l2decoder" if hw_decode else "avdec_h264"
    rate = f" ! videorate drop-only=true max-rate={math.ceil(max_fps)}" if max_fps else ""
    convert = " ! nvvidconv" if hw_decode else ""
    # TCP with a 3 s timeout: a go2rtc session left open with nothing behind
    # it (robot rebooting, cable pulled) must error out so the source
    # reconnects, not block read() forever (review I6).
    return (f"rtspsrc location={url} protocols=tcp tcp-timeout=3000000 latency=0 "
            "drop-on-latency=true ! rtph264depay ! "
            f"h264parse ! {decode}{rate}{convert} ! video/x-raw,format=BGRx ! videoconvert ! "
            "video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false")


def split_mjpeg(buffer: bytes) -> Tuple[List[bytes], bytes]:
    """Complete JPEGs (SOI..EOI) in `buffer`, and the unconsumed remainder.

    Bytes before the first SOI (multipart boundaries, headers) are dropped. The
    remainder starts at the next incomplete SOI, or is a lone trailing 0xFF that
    may be the first half of one, or is empty.
    """
    frames: List[bytes] = []
    pos = 0
    while True:
        start = buffer.find(SOI, pos)
        if start < 0:
            return frames, (b"\xff" if buffer.endswith(b"\xff") else b"")
        end = buffer.find(EOI, start + 2)
        if end < 0:
            return frames, buffer[start:]
        frames.append(buffer[start:end + 2])
        pos = end + 2


class _Latest:
    """1-slot buffer: the producer overwrites, take() waits for something new."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._frame: Optional[Frame] = None
        self._seq = 0
        self._taken = 0

    def put(self, frame: Frame) -> None:
        with self._cond:
            self._frame = frame
            self._seq += 1
            self._cond.notify_all()

    def take(self, timeout_s: float) -> Optional[Frame]:
        with self._cond:
            if not self._cond.wait_for(lambda: self._seq > self._taken, timeout=max(0.0, timeout_s)):
                return None
            self._taken = self._seq
            return self._frame


class _ThreadedSource:
    """Runs self._run_once() on a thread until closed, backing off on failure."""

    def __init__(self, url: str, camera: str) -> None:
        self.url, self.camera = url, camera
        self._latest = _Latest()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name=f"frames-{camera}", daemon=True)
        self._thread.start()

    def read(self, timeout_s: float) -> Optional[Frame]:
        return self._latest.take(timeout_s)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2.0)

    def _emit(self, image: np.ndarray) -> None:
        self._latest.put(Frame(image=image, camera=self.camera, ts=time.time()))

    def _loop(self) -> None:
        backoff = _BACKOFF_MIN_S
        while not self._stop.is_set():
            got_frames = False
            try:
                got_frames = self._run_once()
            except Exception as exc:  # a dropped stream must never kill the thread
                log.warning("frame source %s failed: %s", self.url, exc)
            if self._stop.is_set():
                return
            backoff = _BACKOFF_MIN_S if got_frames else min(backoff * 2, _BACKOFF_MAX_S)
            self._stop.wait(backoff)

    def _run_once(self) -> bool:  # pragma: no cover - overridden
        raise NotImplementedError


class RtspFrameSource(_ThreadedSource):
    """GStreamer pipeline when this OpenCV has GStreamer (hardware decode on
    aarch64, i.e. the Jetson), else OpenCV's FFmpeg backend on the bare URL --
    the dev-machine path, since pip's opencv-python has no GStreamer.
    `max_fps` caps the GStreamer pipeline's rate (build_gst_pipeline); the
    FFmpeg path delivers every frame and the pipeline's pacing skips them."""

    def __init__(self, url: str, camera: str, max_fps: Optional[float] = None) -> None:
        self.max_fps = max_fps
        super().__init__(url, camera)

    def _run_once(self) -> bool:
        import cv2

        if _has_gstreamer(cv2):
            cap = cv2.VideoCapture(build_gst_pipeline(self.url, _is_aarch64(), self.max_fps),
                                   cv2.CAP_GSTREAMER)
        else:
            # FFmpeg's own default is 30 s; a dropped stream must surface well
            # inside the 5 s the pipeline has to report it unavailable.
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG, [
                cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, _FFMPEG_TIMEOUT_MS,
                cv2.CAP_PROP_READ_TIMEOUT_MSEC, _FFMPEG_TIMEOUT_MS,
            ])
        got = False
        try:
            if not cap.isOpened():
                log.warning("RTSP %s: could not open", self.url)
                return False
            while not self._stop.is_set():
                ok, image = cap.read()
                if not ok or image is None:
                    log.warning("RTSP %s: read failed, reconnecting", self.url)
                    return got
                got = True
                self._emit(image)
            return got
        finally:
            cap.release()


class MjpegFrameSource(_ThreadedSource):
    """multipart/x-mixed-replace JPEG stream (robot_bridge/stream_manager.py)."""

    def _run_once(self) -> bool:
        import cv2

        got = False
        pending = b""
        with urllib.request.urlopen(self.url, timeout=5.0) as resp:
            while not self._stop.is_set():
                chunk = resp.read1(65536)
                if not chunk:
                    return got
                jpegs, pending = split_mjpeg(pending + chunk)
                if len(pending) > _MJPEG_MAX_PENDING:
                    pending = b""
                if not jpegs:
                    continue
                # Only the newest complete frame is worth decoding.
                image = cv2.imdecode(np.frombuffer(jpegs[-1], np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    got = True
                    self._emit(image)
        return got


class FileFrameSource:
    """A video file, read synchronously: one frame per read(), None at the end.

    Not paced to the file's frame rate -- offline runs go as fast as the
    pipeline does, which is what a replay test wants.
    """

    def __init__(self, path: str, camera: str) -> None:
        import cv2

        self.path, self.camera = path, camera
        self._cap = cv2.VideoCapture(path)
        self._done = not self._cap.isOpened()

    def read(self, timeout_s: float) -> Optional[Frame]:
        if self._done:
            # Like a live source with nothing to give: wait out the timeout,
            # so a caller looping on read() does not spin a core at the end.
            time.sleep(max(0.0, timeout_s))
            return None
        ok, image = self._cap.read()
        if not ok or image is None:
            self._done = True
            return None
        return Frame(image=image, camera=self.camera, ts=time.time())

    def close(self) -> None:
        self._done = True
        self._cap.release()


def open_frame_source(url: str, camera: str, max_fps: Optional[float] = None) -> FrameSource:
    lower = url.lower()
    if lower.startswith("rtsp://"):
        return RtspFrameSource(url, camera, max_fps=max_fps)
    if lower.startswith(("http://", "https://")):
        return MjpegFrameSource(url, camera)
    return FileFrameSource(url, camera)


def _has_gstreamer(cv2) -> bool:
    for line in cv2.getBuildInformation().splitlines():
        if "GStreamer:" in line:
            return "YES" in line
    return False


def _is_aarch64() -> bool:
    return platform.machine().lower() in ("aarch64", "arm64")
