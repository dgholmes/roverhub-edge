from __future__ import annotations

import logging
import select
import socket
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Dict, Optional, Tuple

logger = logging.getLogger("robot_bridge.stream_manager")

MJPEG_BOUNDARY = "roverhubframe"
POLL_INTERVAL_S = 0.05  # retained for compatibility; superseded by FRAME_WAIT_TIMEOUT_S
# How long a streaming connection blocks waiting for a new frame before waking to
# re-check. Only affects how quickly a thread notices it has nothing to do -- new
# frames wake it immediately via the condition variable, so this is not a
# latency floor.
FRAME_WAIT_TIMEOUT_S = 1.0


def _peer_has_gone(sock) -> bool:
    """True when the client has closed its end.

    A half-closed TCP connection is invisible until you touch it, and this relay
    can go minutes without writing anything, so it needs to ask rather than wait
    to be told. `select` with a zero timeout reports the socket readable at EOF,
    and a zero-length peek confirms it -- peeking rather than reading so an
    actual (unexpected) request byte is left in the buffer instead of being
    swallowed.

    Never raises: any error here means the socket is unusable, which is the same
    conclusion as a clean EOF.
    """
    try:
        readable, _, _ = select.select([sock], [], [], 0)
        if not readable:
            return False
        return sock.recv(1, socket.MSG_PEEK) == b""
    except (OSError, ValueError):
        return True


class _FrameBuffer:
    """Thread-safe single-slot latest-frame holder. dobot_adapter's
    subscribe_rgb_frame() callback fires from a DDS-internal thread (the
    real dds_middleware_python's callback threading model isn't documented
    by the vendored SDK), while HTTP requests are served on
    ThreadingHTTPServer's own per-connection threads -- a lock protects the
    shared reference between them.

    Frames carry a monotonic sequence number so a streaming connection can tell
    a genuinely new frame from the one it already sent. Without it the relay
    polled every 50ms and re-sent whatever was in the slot, so a camera
    publishing slower than the poll rate had its frames transmitted several
    times over -- pure waste on the very link that is most likely to be
    constrained. Measured against the real robot: ~18fps camera vs a 20fps poll
    produced duplicates in ~10% of frames, and the ratio gets worse the slower
    the camera goes (a 5fps camera would be sent 4x over)."""

    def __init__(self):
        # A Condition rather than a bare Lock: streaming connections wait to be
        # woken by update() instead of polling, which removes the duplicate
        # sends and also drops per-frame latency to ~0 from up to POLL_INTERVAL_S.
        self._cond = threading.Condition()
        self._jpeg: Optional[bytes] = None
        # Wall-clock time this bridge received the frame off DDS. The SDK hands
        # the frame callback only (bytes, frame_id) -- no capture stamp -- so
        # this is the closest observable proxy for when the camera took it.
        self._received_at: Optional[datetime] = None
        self._seq = 0

    def update(self, jpeg_bytes: bytes) -> None:
        with self._cond:
            self._jpeg = jpeg_bytes
            self._received_at = datetime.now(timezone.utc)
            self._seq += 1
            self._cond.notify_all()

    def latest(self) -> Optional[bytes]:
        with self._cond:
            return self._jpeg

    def latest_with_time(self) -> Tuple[Optional[bytes], Optional[datetime]]:
        """Frame and its receive time read under one lock, so a frame arriving
        in between cannot pair one frame's bytes with another's timestamp."""
        with self._cond:
            return self._jpeg, self._received_at

    def sequence(self) -> int:
        with self._cond:
            return self._seq

    def wait_for_frame(self, last_seq: int, timeout: float) -> tuple[Optional[bytes], int]:
        """Blocks until a frame newer than `last_seq` is available, returning
        (jpeg, seq). On timeout returns the current (unchanged) pair, so the
        caller sees seq == last_seq and knows to keep waiting rather than
        re-transmitting."""
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout)
            return self._jpeg, self._seq


class StreamManager:
    """Dev/test video relay: serves the latest JPEG frame received from each
    camera's DDS subscription (dobot_adapter.subscribe_rgb_frame, E1) as an
    MJPEG (multipart/x-mixed-replace) HTTP stream at GET /video/{camera}.
    Frames arrive already JPEG-compressed by the robot's own camera stack --
    this never re-encodes, it's a byte-for-byte relay of whatever the SDK
    handed us.

    This serves a direct edge-to-browser HTTP connection, which only works
    when the browser can reach the edge device's IP directly (same LAN --
    e.g. a Jetson/Raspberry Pi wired to the robot and the dev machine on the
    same test network). This is NOT the production topology described in
    docs/02-system-architecture.md (edge never accepts inbound connections;
    the planned production path is GStreamer+NVENC+SRT -> MediaMTX ->
    browser WebRTC, R1 scope). Treat this as a local dev/test shortcut to get
    a real video feed working now, not the final production video pipeline.
    """

    def __init__(self, host: str = "0.0.0.0", port: int = 8090):
        self._host = host
        self._port = port
        self._buffers: Dict[str, _FrameBuffer] = {}
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        # Live streaming connections. Exposed because "did the relay reap the
        # client that walked away?" is otherwise only observable by counting
        # threads on the device, which is how this leak went unnoticed.
        self._active_streams = 0
        self._active_lock = threading.Lock()

    @property
    def active_streams(self) -> int:
        with self._active_lock:
            return self._active_streams

    def _stream_started(self) -> None:
        with self._active_lock:
            self._active_streams += 1

    def _stream_finished(self) -> None:
        with self._active_lock:
            self._active_streams -= 1

    def frame_handler(self, camera: str):
        """Returns a callback suitable for
        dobot_adapter.subscribe_rgb_frame(camera, <this>) -- updates the
        named camera's latest-frame buffer, creating it on first use so
        GET /video/{camera} starts returning 200s as soon as a subscription
        for that camera exists."""
        buffer = self._buffers.setdefault(camera, _FrameBuffer())

        def _on_frame(jpeg_bytes: bytes, frame_id: str) -> None:
            buffer.update(jpeg_bytes)

        return _on_frame

    def latest_frame(self, camera: str) -> Optional[bytes]:
        """The newest JPEG received for `camera`, or None if that camera has no
        buffer yet (never subscribed) or has produced no frame.

        Public because SNAPSHOT is a second consumer of the same buffer the MJPEG
        relay serves from -- a capture is the frame already in memory, so it
        needs no separate subscription, no second decode and no round trip to the
        robot. See robot_bridge/snapshots.py.
        """
        buffer = self._buffers.get(camera)
        return buffer.latest() if buffer is not None else None

    def latest_frame_with_time(self, camera: str) -> Tuple[Optional[bytes], Optional[datetime]]:
        """`latest_frame` plus when the bridge received that frame (UTC), or
        (None, None). The time is receipt off DDS, not a camera-side stamp --
        the SDK's frame callback carries none -- so it trails the true capture
        by the DDS transit time, normally milliseconds on the wired link."""
        buffer = self._buffers.get(camera)
        return buffer.latest_with_time() if buffer is not None else (None, None)

    @property
    def port(self) -> int:
        """Actual bound port -- differs from the constructor's `port` when
        constructed with port=0 (OS-assigned, used by tests)."""
        if self._server is not None:
            return self._server.server_address[1]
        return self._port

    def start(self) -> None:
        if self._server is not None:
            return
        manager = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args) -> None:
                pass  # BaseHTTPRequestHandler logs every request to stderr by default

            def handle_error(self, request, client_address) -> None:
                # socketserver's default handle_error prints a full traceback
                # to stderr for ANY exception, including a client simply
                # closing the connection mid-stream (expected and constant
                # for a long-lived MJPEG connection) -- only that specific,
                # already-handled case reaches here as a fallback (do_GET's
                # own try/except catches most of it); suppress the noise.
                pass

            def do_GET(self) -> None:
                parts = self.path.strip("/").split("/")
                if len(parts) != 2 or parts[0] != "video":
                    self.send_response(404)
                    self.end_headers()
                    return
                buffer = manager._buffers.get(parts[1])
                if buffer is None:
                    self.send_response(404)
                    self.end_headers()
                    return

                self.send_response(200)
                self.send_header("Age", "0")
                self.send_header("Cache-Control", "no-cache, private")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY}")
                self.end_headers()
                # Send each frame exactly once. A stalled camera therefore costs
                # no bandwidth at all rather than 20 copies a second of the same
                # image, and the browser keeps displaying the last frame it got
                # -- which is exactly what the UI wants to show anyway
                # ("Showing last received frame", docs/05-ui-ux.md §8).
                #
                # A client that goes away while no frames are arriving is only
                # noticed on the next write. ThreadingHTTPServer sets
                # daemon_threads, so such a thread never blocks shutdown, and in
                # normal operation frames arrive ~18fps so detection is prompt.
                last_seq = 0
                manager._stream_started()
                try:
                    while True:
                        jpeg, seq = buffer.wait_for_frame(last_seq, FRAME_WAIT_TIMEOUT_S)
                        if jpeg is None or seq == last_seq:
                            # Nothing new. Before going back to waiting, check the
                            # client is still there.
                            #
                            # This loop used to `continue` unconditionally, which
                            # meant a disconnect was only ever noticed by a failing
                            # write -- and writes only happen when frames arrive. A
                            # camera that has gone quiet (robot powered down, DDS
                            # link pulled) produces none, so every client that
                            # walked away stayed parked here forever, holding a
                            # ThreadingHTTPServer thread and its buffers. Measured
                            # on the Jetson after four days with no robot: 22 live
                            # threads and a CLOSE-WAIT socket never closed.
                            if _peer_has_gone(self.connection):
                                break
                            continue  # still connected, just nothing to send
                        last_seq = seq
                        self.wfile.write(f"--{MJPEG_BOUNDARY}\r\n".encode())
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass  # client navigated away / closed the connection
                finally:
                    manager._stream_finished()

        self._server = ThreadingHTTPServer((self._host, self._port), _Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()
        logger.info("stream_manager serving MJPEG video on http://%s:%s/video/{camera}", self._host, self.port)

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2)
            self._thread = None
