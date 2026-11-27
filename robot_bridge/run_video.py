"""The camera video for one mission run (the mission run log, spec 2026-11-27 section 2).

Only with VIDEO_SOURCE=rtsp: go2rtc on this host already pulls the robot's own
H.264 stream, and `GET {go2rtc}/api/stream.mp4?src=<camera>` hands it out as
fragmented MP4 -- remuxed, never re-encoded. This module copies those bytes to
`<run dir>/video/run_<camera>.mp4` in one worker thread per camera, so the
cost is a socket read and a file write (the Orin Nano has no hardware encoder,
and nothing here may compete with Nav2 for a core).

The first byte's wall-clock time is kept (`started_at`) so the run page can
line the video up with the trace's `t`. At stop, when `ffmpeg` is on the host,
the file is remuxed once with `-c copy -movflags +faststart` so a browser can
seek it; without ffmpeg the fragmented file is kept as it is.

Nothing here may cost the run anything: a camera that is down, go2rtc missing,
a write error or a failed remux ends that camera's recording with one log line
and a note (`stop()`), never an exception.
"""
from __future__ import annotations

import logging
import os
import shutil
import socket
import subprocess
import threading
import urllib.request
from pathlib import Path
from typing import Callable, Dict, Iterable, Optional

from clock import utc_now

logger = logging.getLogger("robot_bridge.run_video")

CAMERAS = ("front", "back")
CHUNK_BYTES = 64 * 1024
# Each blocking read returns within this, so a stalled camera still sees stop().
READ_TIMEOUT_S = 5.0
# The run store's limit for video/ (roverhub-backend runs/store.py, 2 GB).
MAX_VIDEO_BYTES = 2 * 1024 * 1024 * 1024
STOP_JOIN_S = 6.0
REMUX_TIMEOUT_S = 300.0


def video_name(camera: str) -> str:
    return f"run_{camera}.mp4"


def _iso_now() -> str:
    return utc_now().isoformat().replace("+00:00", "Z")


def _open_stream(url: str, timeout: float):
    return urllib.request.urlopen(url, timeout=timeout)


def _shutdown_socket(response) -> None:
    """Interrupt a read blocked on `response` from another thread. close()
    alone does not wake a thread sitting in recv(); shutdown() does."""
    try:
        sock = response.fp.raw._sock  # http.client.HTTPResponse -> SocketIO -> socket
        sock.shutdown(socket.SHUT_RDWR)
    except Exception:  # noqa: BLE001 -- best effort, any shape of response
        pass
    try:
        response.close()
    except Exception:  # noqa: BLE001
        pass


def remux_faststart(path: Path, ffmpeg_path: Optional[str], run=subprocess.run) -> Optional[str]:
    """Remux `path` in place with the moov atom first. Returns a note when
    ffmpeg failed, None otherwise. No ffmpeg is not a fault: the fragmented
    file plays as it is, it only seeks less well, so it gets no note."""
    if not ffmpeg_path:
        logger.info("run video %s: no ffmpeg on this host, kept as fragmented MP4", path.name)
        return None
    tmp = path.with_name(path.stem + ".faststart.mp4")
    cmd = [ffmpeg_path, "-y", "-loglevel", "error", "-i", str(path),
           "-c", "copy", "-movflags", "+faststart", str(tmp)]
    nice = shutil.which("nice") if os.name == "posix" else None
    if nice:
        cmd = [nice, "-n", "10", *cmd]
    try:
        result = run(cmd, capture_output=True, timeout=REMUX_TIMEOUT_S)
        if result.returncode != 0 or not tmp.exists() or tmp.stat().st_size == 0:
            err = (result.stderr or b"").decode("utf-8", "replace").strip().splitlines()
            raise RuntimeError(err[-1] if err else f"ffmpeg exited {result.returncode}")
        os.replace(tmp, path)
        return None
    except Exception as exc:  # noqa: BLE001 -- the original file is kept
        try:
            tmp.unlink()
        except OSError:
            pass
        logger.warning("run video %s: faststart remux failed, kept as recorded: %s", path.name, exc)
        return f"faststart remux failed: {exc}"


class _CameraCopy:
    def __init__(self, camera: str, url: str, path: Path, opener, max_bytes: int) -> None:
        self.camera = camera
        self.url = url
        self.path = path
        self._opener = opener
        self._max_bytes = max_bytes
        self.started_at: Optional[str] = None
        self.note: Optional[str] = None
        self.bytes = 0
        self._stop = threading.Event()
        self._response = None
        self._lock = threading.Lock()
        self.thread = threading.Thread(target=self._copy, name=f"run-video-{camera}", daemon=True)

    def _copy(self) -> None:
        try:
            response = self._opener(self.url, READ_TIMEOUT_S)
        except Exception as exc:  # noqa: BLE001
            self.note = f"could not open the {self.camera} stream from go2rtc: {exc}"
            logger.warning("run video: %s", self.note)
            return
        with self._lock:
            self._response = response
            stopping = self._stop.is_set()
        if stopping:
            _shutdown_socket(response)
            return
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.path, "wb") as out:
                while not self._stop.is_set():
                    try:
                        chunk = response.read(CHUNK_BYTES)
                    except (socket.timeout, TimeoutError):
                        continue  # a stalled camera; look at the stop flag again
                    if not chunk:
                        if not self._stop.is_set():
                            self.note = f"the {self.camera} stream ended before the run did"
                            logger.warning("run video: %s", self.note)
                        break
                    if self.started_at is None:
                        self.started_at = _iso_now()
                    out.write(chunk)
                    self.bytes += len(chunk)
                    if self.bytes >= self._max_bytes:
                        self.note = f"stopped at the {self._max_bytes} byte limit"
                        logger.warning("run video %s: %s", self.camera, self.note)
                        break
        except Exception as exc:  # noqa: BLE001 -- a read or write error ends this camera only
            if not self._stop.is_set():
                self.note = f"recording the {self.camera} camera failed: {exc}"
                logger.warning("run video: %s", self.note)
        finally:
            try:
                response.close()
            except Exception:  # noqa: BLE001
                pass

    def stop(self) -> None:
        self._stop.set()
        with self._lock:
            response = self._response
        if response is not None:
            _shutdown_socket(response)


class RunVideoRecorder:
    """One run's camera copies. start() never blocks; stop() joins the copy
    threads (bounded) and remuxes, so call it off the event loop."""

    def __init__(self, go2rtc_api_url: str, cameras: Iterable[str] = ("front",),
                 ffmpeg_path: Optional[str] = None, *,
                 opener: Callable[[str, float], object] = _open_stream,
                 remux: Callable[[Path, Optional[str]], Optional[str]] = remux_faststart,
                 max_bytes: int = MAX_VIDEO_BYTES) -> None:
        self._go2rtc = go2rtc_api_url.rstrip("/")
        self.cameras = tuple(c for c in cameras if c in CAMERAS)
        self._ffmpeg = ffmpeg_path
        self._opener = opener
        self._remux = remux
        self._max_bytes = max_bytes
        self._copies: Dict[str, _CameraCopy] = {}

    @property
    def recording(self) -> bool:
        return bool(self._copies)

    def start(self, run_dir, run_id: str) -> None:
        """Begin copying each camera into `run_dir/video/`. Never raises."""
        if self._copies:
            logger.warning("run video: a new run (%s) started before the last one stopped; stopping it", run_id)
            self.stop()
        for camera in self.cameras:
            try:
                url = f"{self._go2rtc}/api/stream.mp4?src={camera}"
                copy = _CameraCopy(camera, url, Path(run_dir) / "video" / video_name(camera),
                                   self._opener, self._max_bytes)
                self._copies[camera] = copy
                copy.thread.start()
            except Exception:  # noqa: BLE001
                logger.exception("run video: could not start the %s camera for run %s", camera, run_id)

    def started_at(self) -> Dict[str, str]:
        """camera -> UTC ISO time of the first byte, for the cameras that have one."""
        return {c: copy.started_at for c, copy in self._copies.items() if copy.started_at}

    def finish_file(self, path: Path) -> Optional[str]:
        """Remux a file an earlier bridge left (a run cut short by a
        restart). Returns a note on failure. Never raises."""
        try:
            return self._remux(Path(path), self._ffmpeg)
        except Exception as exc:  # noqa: BLE001
            return f"faststart remux failed: {exc}"

    def stop_without_remux(self) -> None:
        """The bridge is stopping: end the copies now, bounded, and leave the
        files as they are (the next start remuxes them). Never raises."""
        copies, self._copies = self._copies, {}
        for copy in copies.values():
            try:
                copy.stop()
            except Exception:  # noqa: BLE001
                pass
        for copy in copies.values():
            copy.thread.join(STOP_JOIN_S)

    def stop(self) -> Dict[str, dict]:
        """Stop every copy and finish the files. Returns camera ->
        {"started_at": iso or None, "note": str or None}. Never raises."""
        copies, self._copies = self._copies, {}
        for copy in copies.values():
            copy.stop()
        out: Dict[str, dict] = {}
        for camera, copy in copies.items():
            try:
                copy.thread.join(STOP_JOIN_S)
                note = copy.note
                if copy.thread.is_alive():
                    note = note or "the copy did not stop in time; the file may end mid-fragment"
                if copy.started_at is None:
                    note = note or f"no video arrived from the {camera} camera"
                    try:
                        if copy.path.exists() and copy.path.stat().st_size == 0:
                            copy.path.unlink()
                    except OSError:
                        pass
                elif copy.path.exists() and not copy.thread.is_alive():
                    remux_note = self._remux(copy.path, self._ffmpeg)
                    if remux_note:
                        note = f"{note}; {remux_note}" if note else remux_note
                out[camera] = {"started_at": copy.started_at, "note": note}
            except Exception as exc:  # noqa: BLE001
                logger.exception("run video: finishing the %s camera failed", camera)
                out[camera] = {"started_at": copy.started_at, "note": f"finishing failed: {exc}"}
        return out
